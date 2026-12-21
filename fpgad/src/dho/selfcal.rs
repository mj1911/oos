// Copyright (C) 2026 dekajoule
// SPDX-License-Identifier: GPL-2.0-or-later

//! `oos-fpgad selfcal`: the self-calibration on the unit (AFE over the GPIO SPI bus, gear ioctl, FPGA ADC
//! measure unit) through `oos_hal::dho::selfcal`. A new self-calibration option is read here.

#[cfg(target_os = "linux")]
use super::{bar_checked, c2h};
use super::{cal_dir, flag, opt};
#[cfg(target_os = "linux")]
use oos_hal::dho::{adc, boot::SysClock, bus::Bar1, lines::UnitLines};
use oos_hal::dho::afe;
#[cfg(target_os = "linux")]
use oos_hal::dho::seq::{self, Settings};

/// The unit behind the self-calibration: AFE over the GPIO SPI bus, gear ioctl, FPGA ADC measure unit.
#[cfg(target_os = "linux")]
struct UnitHw {
    bar: Bar1,
    afe: afe::GpioAfe,
    steps: usize,
    t0: std::time::Instant,
}

#[cfg(target_os = "linux")]
impl oos_hal::dho::selfcal::CalHw for UnitHw {
    fn apply(&mut self, ops: &[afe::Op]) {
        use afe::AfeBus;
        use oos_hal::dho::bus::Bus;
        for op in ops {
            match *op {
                afe::Op::Afe { ch, reg, val } => self.afe.write(ch, reg, val),
                afe::Op::Gear { ch, gear } => {
                    if let Err(e) = afe::set_gear(ch, gear) {
                        eprintln!("gear CH{} {}: {}", ch + 1, gear, e);
                    }
                }
                afe::Op::Adc(w) => {
                    std::thread::sleep(std::time::Duration::from_micros(100));
                    self.bar.wr(0x1034, w);
                    std::thread::sleep(std::time::Duration::from_micros(100));
                }
            }
        }
        self.steps += 1;
    }
    fn afe_read(&mut self, ch: usize, reg: u8) -> u16 {
        use afe::AfeBus;
        self.afe.read(ch, reg)
    }
    fn adc_mean(&mut self, _ch: usize) -> Option<f64> {
        // channel-only ADC mode: all 8 cores sample the channel [A: stock averages cores k and k+4]
        let m = oos_hal::dho::adc::measure(&mut self.bar, &mut |ms| {
            std::thread::sleep(std::time::Duration::from_millis(ms as u64))
        })?;
        Some(m.iter().sum::<f64>() / 8.0)
    }
    fn sleep_ms(&mut self, ms: u32) {
        std::thread::sleep(std::time::Duration::from_millis(ms as u64));
    }
    fn now_ms(&mut self) -> f64 {
        self.t0.elapsed().as_secs_f64() * 1000.0
    }
}

pub(super) fn selfcal(a: &[String]) -> Result<(), String> {
    use oos_hal::dho::selfcal as sc;
    let what = a.first().map(|s| s.as_str()).ok_or("selfcal entry|zero|vertical --ch N ...")?;
    let get = |k: &str| opt(a, k).cloned();
    let has = |k: &str| flag(a, k);
    let ch = get("--ch")
        .ok_or("--ch 1..4")?
        .parse::<usize>()
        .map_err(|e| e.to_string())?
        .checked_sub(1)
        .filter(|c| *c < 4)
        .ok_or("--ch 1..4")?;
    let var = get("--var").map_or(Ok(2), |v| v.parse::<usize>()).map_err(|e| e.to_string())?.min(3);
    let limit = get("--limit").map_or(Ok(usize::MAX), |v| v.parse::<usize>()).map_err(|e| e.to_string())?;
    let rigol = cal_dir();
    let sel = oos_hal::dho::calfile::selection(oos_hal::dho::calfile::OOS_CAL_DIR);
    let (sel, cal, cal_adc) = tables(sel, &rigol, &mut std::io::stderr())?;
    let block = cal.block(var, ch);
    let entries = sc::entries_of(&block);
    let tuples: Vec<[i32; 7]> = match get("--tuple") {
        Some(t) => {
            let v: Vec<i32> =
                t.split(',').map(|x| x.trim().parse::<i32>()).collect::<Result<_, _>>().map_err(|e| e.to_string())?;
            vec![v.try_into().map_err(|_| "--tuple needs 7 values")?]
        }
        None if what == "entry" => {
            vec![entries.iter().find(|e| e.g[0] == 0).ok_or("no IG 0 configuration in the table")?.g]
        }
        None => entries.iter().map(|e| e.g).take(limit).collect(),
    };
    println!(
        "selfcal {} CH{} block group {} ({} configurations in the table; inputs must be open)",
        what,
        ch + 1,
        var,
        entries.len()
    );
    if !has("--execute") {
        selfcal_dry(what, ch, &cal, &entries, &tuples);
        return Ok(());
    }
    #[cfg(target_os = "linux")]
    {
        let mut bar = bar_checked()?;
        let mut afe_bus = afe::GpioAfe::open().map_err(|e| format!("AFE GPIO: {}", e))?;
        // a full configuration of the channel first, so the AFE shadows match the unit (ADC mode = this channel only)
        let mut state = seq::State::handover(1, cal_adc.as_ref());
        let st = Settings { mask: 1 << ch, trig_src: ch as u32 + 1, afe: true, ..Settings::default() };
        let (steps, _) = state.configure(&st, Some(&cal), cal_adc.as_ref())?;
        let mut c2h = c2h()?;
        seq::execute(&steps, &mut bar, Some(&mut afe_bus), &mut c2h, |_| {})?;
        let x = &Job {
            args: a,
            what,
            ch,
            var,
            rigol: &rigol,
            sel: &sel,
            cal: &cal,
            block: &block,
            entries: &entries,
            tuples: &tuples,
        };
        if what == "adc" {
            return selfcal_adc(x, bar, afe_bus, &mut c2h, &mut state, cal_adc.as_ref());
        }
        if what == "all" {
            return selfcal_all(x, bar, afe_bus, &mut c2h, &mut state, cal_adc.as_ref());
        }
        selfcal_afe(x, bar, afe_bus, &state)
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = (tuples, block, sel, cal_adc);
        Err("selfcal --execute needs the unit (Linux)".into())
    }
}

/// The waits of `compare`, `all --fast` and `all --visit`: `Waits::TODAY` with each of --config-ms, --dac-ms,
/// --zero-ms, --bw-ms, --tau-ms, --tau1-ms given.
fn waits(a: &[String]) -> Result<oos_hal::dho::selfcal::Waits, String> {
    let mut w = oos_hal::dho::selfcal::Waits::TODAY;
    for (k, f) in [
        ("--config-ms", &mut w.config_ms),
        ("--dac-ms", &mut w.dac_ms),
        ("--zero-ms", &mut w.zero_ms),
        ("--bw-ms", &mut w.bw_ms),
    ] {
        if let Some(v) = opt(a, k) {
            *f = v.parse().map_err(|e| format!("{k}: {e}"))?;
        }
    }
    for (k, f) in [("--tau-ms", &mut w.tau_ms), ("--tau1-ms", &mut w.tau1_ms)] {
        if let Some(v) = opt(a, k) {
            *f = v.parse().map_err(|e| format!("{k}: {e}"))?;
        }
    }
    Ok(w)
}

/// The dry run: what `what` would measure on channel `ch` and the table's values, nothing written.
fn selfcal_dry(what: &str, ch: usize, cal: &afe::Cal, entries: &[oos_hal::dho::selfcal::Entry], tuples: &[[i32; 7]]) {
    use oos_hal::dho::selfcal as sc;
    match what {
        "curve" => println!("  per configuration: the DAC window every 500 codes, 2 s of settle after the switch, 7 DAC delays, 20 reads of noise: {} configurations", tuples.len()),
        "compare" => println!("  per configuration: the old entry, then the predicting one (table guess unless --no-table): {} configurations", tuples.len()),
        "bwsettle" => println!("  per configuration: 1 s at the first pass's filter, then each other pass's filter with --ms (1000) ms of reads: {} configurations", tuples.len()),
        "zero" => println!("  3 AFE configurations {:?}, binary searches against the AFE comparators (reg 0 bits 1..3); the offset DAC is switched off meanwhile; table now {:?}", sc::ZERO_CONFIGS, cal.zero_trims(ch)),
        _ => {
            for g in tuples {
                let e = entries.iter().find(|e| &e.g == g);
                println!("  {:?}: table scale {} nV/div, zero {}", g, e.map_or(f64::NAN, |e| e.scale), e.map_or(0, |e| e.zero));
            }
        }
    }
    eprintln!("oos-fpgad: dry run; add --execute (writes AFE registers and the offset DAC of CH{} only)", ch + 1);
}

/// The tables a self-calibration runs on (the front ends', the ADC's), both read from the folder of OOS's selection
/// `sel`, resolved once by the caller (else from `rigol`), with `sel`: a publication is based on it and refuses to
/// replace another one made meanwhile (`calfile::publish`), and the two tables never come from different sets. A
/// record that was not followed is said on `warn` first (`Selection::rejected`).
type Tables = (oos_hal::dho::calfile::Selection, afe::Cal, Option<oos_hal::dho::adc::CalAdc>);

fn tables(sel: oos_hal::dho::calfile::Selection, rigol: &str, warn: &mut dyn std::io::Write) -> Result<Tables, String> {
    if let Some(w) = sel.rejected() {
        let _ = writeln!(warn, "oos-fpgad: {w}");
    }
    let (cal, _) = afe::Cal::load_with(&sel.dir, rigol).map_err(|e| format!("{}: {}", rigol, e))?;
    let cal_adc = oos_hal::dho::adc::CalAdc::load_from(&sel.dir, rigol).ok();
    Ok((sel, cal, cal_adc))
}

/// What `selfcal` read from its options and the calibration files, for the runs on the unit.
#[cfg(target_os = "linux")]
struct Job<'a> {
    args: &'a [String],
    what: &'a str,
    ch: usize,
    var: usize,
    rigol: &'a str,
    /// the selection the tables were read from (`tables`): what a publication is based on
    sel: &'a oos_hal::dho::calfile::Selection,
    cal: &'a afe::Cal,
    block: &'a Vec<afe::Rec>,
    entries: &'a [oos_hal::dho::selfcal::Entry],
    tuples: &'a [[i32; 7]],
}

/// The self-calibration's unit in hal on the scope (`Bar1`, `GpioAfe`, the C2H file, `UnitLines`, `SysClock`; never
/// cancelled), handed to `run`; it lives until `run` returns, `bar` and `afe_bus` with it.
#[cfg(target_os = "linux")]
fn on_unit<T>(
    x: &Job,
    mut bar: Bar1,
    mut afe_bus: afe::GpioAfe,
    c2h: &mut std::fs::File,
    state: &mut seq::State,
    cal_adc: Option<&adc::CalAdc>,
    run: impl FnOnce(&mut oos_hal::dho::selfcal::Unit<Bar1, afe::GpioAfe, std::fs::File, UnitLines, SysClock>) -> T,
) -> T {
    let cancel = || false;
    let (mut lines, mut clock) = (UnitLines, SysClock::default());
    let mut unit = oos_hal::dho::selfcal::Unit {
        bar: &mut bar,
        afe: &mut afe_bus,
        c2h,
        lines: &mut lines,
        clock: &mut clock,
        state,
        cal: x.cal,
        cal_adc,
        cancel: &cancel,
        adc_new: None,
    };
    run(&mut unit)
}

/// `selfcal adc`: only the ADC core gains/offsets of the channel; --save publishes a new set in /oos/cal.
#[cfg(target_os = "linux")]
fn selfcal_adc(
    x: &Job,
    bar: Bar1,
    afe_bus: afe::GpioAfe,
    c2h: &mut std::fs::File,
    state: &mut seq::State,
    cal_adc: Option<&adc::CalAdc>,
) -> Result<(), String> {
    use oos_hal::dho::{calfile, selfcal as sc};
    let has = |k: &str| flag(x.args, k);
    let ch = x.ch;
    // only the ADC core gains/offsets of this channel (mode = the channel alone); --save writes /oos/cal
    let base = cal_adc.ok_or("no cal_adc.hex")?;
    on_unit(x, bar, afe_bus, c2h, state, Some(base), |unit| {
        let t0 = std::time::Instant::now();
        let new = sc::adc_cores(unit, base, &[ch], &mut |d, t, s| {
            println!("  {:6.1} s  {}/{}  {}", t0.elapsed().as_secs_f64(), d, t, s)
        })?;
        use oos_hal::dho::adc::CalAdc;
        let row = |c: &CalAdc, f: &dyn Fn(usize) -> usize| (0..8).map(|n| c.get16(f(n))).collect::<Vec<_>>();
        println!(
            "  gains   new {:?}  old {:?}",
            row(&new, &|n| CalAdc::gain_at(ch, n)),
            row(base, &|n| CalAdc::gain_at(ch, n))
        );
        println!(
            "  offsets new {:?}  old {:?}",
            row(&new, &|n| CalAdc::off_at(ch, n)),
            row(base, &|n| CalAdc::off_at(ch, n))
        );
        if has("--save") {
            let p = calfile::publish(
                calfile::OOS_CAL_DIR,
                x.rigol,
                &[("cal_adc.hex", new.payload())],
                calfile::now(),
                x.sel.selected,
            )
                .map_err(|e| e.to_string())?;
            println!("  published {}", p);
        }
        Ok(())
    })
}

/// `selfcal all`: the whole self-cal of the channel through hal (as System > Self-cal); --save publishes a new set in
/// /oos/cal.
#[cfg(target_os = "linux")]
fn selfcal_all(
    x: &Job,
    bar: Bar1,
    afe_bus: afe::GpioAfe,
    c2h: &mut std::fs::File,
    state: &mut seq::State,
    cal_adc: Option<&adc::CalAdc>,
) -> Result<(), String> {
    use oos_hal::dho::selfcal as sc;
    let has = |k: &str| flag(x.args, k);
    let (ch, cal, rigol) = (x.ch, x.cal, x.rigol);
    // the whole self-cal of this channel through hal (as System > Self-cal): [--adc] ADC cores first,
    // [--zero] AFE zero, the four vertical passes; --save writes /oos/cal
    on_unit(x, bar, afe_bus, c2h, state, cal_adc, |unit| {
        let adc_base = if has("--adc") { cal_adc } else { None };
        let t0 = std::time::Instant::now();
        let mut last = String::new();
        // (prototype) --all-ch: the four channels in one run and one publication; --fast: the predicting entry
        let chans: Vec<usize> = if has("--all-ch") { (0..4).collect() } else { vec![ch] };
        let mut show = |d: usize, t: usize, s: &str| {
            if s != last {
                println!("  {:6.1} s  {}/{}  {}", t0.elapsed().as_secs_f64(), d, t, s);
                last = s.to_string();
            }
        };
        // (prototype) --visit: the predicting entry, the four passes of a configuration in one visit
        let r = if has("--visit") {
            let w = waits(x.args)?;
            let short = has("--short");
            let (r, fell) = sc::run_all_visit(unit, cal, adc_base, &chans, has("--zero"), &w, short, &mut show)?;
            println!("  visit: {} of {} entries fell back to the search", fell, r.measured);
            let v = r.visit;
            println!("  short: {} of {} passes went on to the predicting entry", v.short_fell, v.short);
            println!("  reads per pass {:?}", v.reads);
            r
        } else if has("--fast") {
            let (r, fell) = sc::run_all_fast(unit, cal, adc_base, &chans, has("--zero"), &waits(x.args)?, &mut show)?;
            println!("  fast: {} of {} entries fell back to the search", fell, r.measured);
            r
        } else {
            sc::run_all_with(unit, cal, adc_base, &chans, has("--zero"), &mut show)?
        };
        println!(
            "  {} configurations, largest change {:.2} %, {:.1} s",
            r.measured,
            r.worst * 100.0,
            t0.elapsed().as_secs_f64()
        );
        // (prototype) every entry of the rebuilt blocks, for the comparison of two runs on the host
        for (var, c, nb) in &r.blocks {
            for e in sc::entries_of(nb) {
                println!("B {} {} {} {:.0} {}", var, c + 1, csv(&e.g), e.scale, e.zero);
            }
        }
        if has("--save") {
            println!("  published {}", sc::save(&r, rigol, x.sel.selected)?);
        }
        Ok(())
    })
}

/// `selfcal zero|probe|entry|vertical`: the AFE passes of the channel through `UnitHw`.
#[cfg(target_os = "linux")]
fn selfcal_afe(x: &Job, bar: Bar1, afe_bus: afe::GpioAfe, state: &seq::State) -> Result<(), String> {
    let (what, ch) = (x.what, x.ch);
    let mut a = state.afe[ch].clone();
    let mut hw = UnitHw { bar, afe: afe_bus, steps: 0, t0: std::time::Instant::now() };
    let t0 = std::time::Instant::now();
    match what {
        "zero" => selfcal_zero(x, &mut hw, &mut a, t0)?,
        "probe" => selfcal_probe(x, &mut hw, &mut a)?,
        "entry" | "vertical" => selfcal_vertical(x, &mut hw, &mut a, t0)?,
        "curve" => selfcal_curve(x, &mut hw, &mut a)?,
        "compare" => selfcal_compare(x, &mut hw, &mut a)?,
        "bwsettle" => selfcal_bwsettle(x, &mut hw, &mut a)?,
        _ => return Err("selfcal entry|zero|vertical|curve|compare|bwsettle".into()),
    }
    println!("  {} AFE write groups; re-run the normal set-up (oos-ui does) to leave the cal configuration", hw.steps);
    Ok(())
}

/// `selfcal zero`: the AFE zero trims against the table; --save publishes a new set in /oos/cal.
#[cfg(target_os = "linux")]
fn selfcal_zero(x: &Job, hw: &mut UnitHw, a: &mut afe::Afe, t0: std::time::Instant) -> Result<(), String> {
    use oos_hal::dho::{calfile, selfcal as sc};
    let has = |k: &str| flag(x.args, k);
    let (ch, cal, rigol) = (x.ch, x.cal, x.rigol);
    let z = sc::afe_zero(hw, a, cal.zero_trims(ch))?;
    println!("  r33 back to {:#06x} (efuse word {:#x})", a.reg(0x33), afe::EFUSE_BUF);
    println!("  new  {:?}\n  table {:?}  ({:.1} s)", z, cal.zero_trims(ch), t0.elapsed().as_secs_f64());
    if has("--save") {
        let (b, from) = calfile::current_in("cal_afe_zero.hex", &x.sel.dir, rigol).ok_or("no cal_afe_zero.hex")?;
        let p = sc::zero_payload(calfile::parse(&b).map_err(|e| format!("{:?}", e))?, ch, &z);
        let set =
            calfile::publish(calfile::OOS_CAL_DIR, rigol, &[("cal_afe_zero.hex", &p)], calfile::now(), x.sel.selected)
            .map_err(|e| e.to_string())?;
        println!("  published {} (base: {})", set, from);
    }
    Ok(())
}

/// `selfcal probe`: ADC means of the first configuration over the DAC window (diagnostic).
#[cfg(target_os = "linux")]
fn selfcal_probe(x: &Job, hw: &mut UnitHw, a: &mut afe::Afe) -> Result<(), String> {
    let (ch, cal, tuples) = (x.ch, x.cal, x.tuples);
    // diagnostic: ADC means of the first configuration over the DAC window
    use oos_hal::dho::selfcal::CalHw;
    let g = tuples[0];
    let mut o = Vec::new();
    a.set_tuple(&mut o, g);
    o.push(afe::Op::Gear { ch, gear: 1 });
    a.apply_zero_trims(&mut o, &cal.zero_trims(ch), g[0], g[1]);
    hw.apply(&o);
    hw.sleep_ms(1000);
    for code in [20000, 25000, 30000, 32000, 32768, 33500, 35000, 40000] {
        let mut o = Vec::new();
        a.set_dac(&mut o, code);
        hw.apply(&o);
        hw.sleep_ms(20);
        let m = oos_hal::dho::adc::measure(&mut hw.bar, &mut |ms| {
            std::thread::sleep(std::time::Duration::from_millis(ms as u64))
        });
        println!("  DAC {:5}: {:?}", code, m.map(|c| c.map(|x| x as u32)));
    }
    Ok(())
}

/// `selfcal entry|vertical`: the gain configurations against the table; vertical --save publishes a new set in
/// /oos/cal.
#[cfg(target_os = "linux")]
fn selfcal_vertical(x: &Job, hw: &mut UnitHw, a: &mut afe::Afe, t0: std::time::Instant) -> Result<(), String> {
    use oos_hal::dho::{calfile, selfcal as sc};
    let has = |k: &str| flag(x.args, k);
    let (what, ch, var, rigol) = (x.what, x.ch, x.var, x.rigol);
    let (cal, block, entries, tuples) = (x.cal, x.block, x.entries, x.tuples);
    let zt = cal.zero_trims(ch);
    let mut got = Vec::new();
    for g in tuples {
        let Some((e, st)) = sc::vertical_entry_timed(hw, a, cal, *g, &zt) else {
            println!("  {:?}: no result", g);
            continue;
        };
        if has("--timing") {
            println!(
                "T {} scale {:.0} zero {} settle {:.0} hi {:.0} lo {:.0} zero_ms {:.0} reads {} rounds {} cpd {:.1}",
                g.map(|x| x.to_string()).join(","),
                e.scale,
                e.zero,
                st.settle_ms,
                st.hi_ms,
                st.lo_ms,
                st.zero_ms,
                st.reads,
                st.rounds,
                e.scale / (cal.lsb(ch, g[0] as usize).abs() * 1e9)
            );
        }
        let t = entries.iter().find(|x| x.g == *g);
        println!(
            "  {:?}: scale {:.0} nV/div (table {:.0}, {:+.2} %), zero {} (table {})  t {:.0} s",
            g,
            e.scale,
            t.map_or(f64::NAN, |t| t.scale),
            t.map_or(f64::NAN, |t| (e.scale / t.scale - 1.0) * 100.0),
            e.zero,
            t.map_or(0, |t| t.zero),
            t0.elapsed().as_secs_f64()
        );
        got.push(e);
    }
    if what == "vertical" && has("--save") {
        if got.len() < entries.len() {
            return Err(format!("only {} of {} configurations measured: not saved", got.len(), entries.len()));
        }
        let keys: Vec<i64> = (0..801).map(|i| cal.key(i)).collect();
        let mut nb = block.clone();
        sc::rebuild_scales(&mut nb, &keys, &got);
        let (b, from) = calfile::current_in("cal_vertical.hex", &x.sel.dir, rigol).ok_or("no cal_vertical.hex")?;
        let p = sc::vertical_payload(calfile::parse(&b).map_err(|e| format!("{:?}", e))?, &[(var, ch, nb)])?;
        let set =
            calfile::publish(calfile::OOS_CAL_DIR, rigol, &[("cal_vertical.hex", &p)], calfile::now(), x.sel.selected)
            .map_err(|e| e.to_string())?;
        println!("  published {} block group {} CH{} (base: {})", set, var, ch + 1, from);
    }
    Ok(())
}

/// The tuple as the host scripts read it: seven numbers, commas between.
#[cfg(target_os = "linux")]
fn csv(g: &[i32; 7]) -> String {
    g.map(|x| x.to_string()).join(",")
}

/// `selfcal curve` (prototype): what each configuration's path does (`sc::record_curve`), as S, C, D and N lines.
#[cfg(target_os = "linux")]
fn selfcal_curve(x: &Job, hw: &mut UnitHw, a: &mut afe::Afe) -> Result<(), String> {
    use oos_hal::dho::selfcal as sc;
    let (ch, cal, entries) = (x.ch, x.cal, x.entries);
    let zt = cal.zero_trims(ch);
    // switched to from the configuration at the other end of the table
    let (first, last) = (entries.first().ok_or("empty table")?.g, entries.last().ok_or("empty table")?.g);
    for g in x.tuples {
        let guess = sc::guess_from_table(entries, *g, cal.lsb(ch, g[0] as usize)).ok_or("not in the table")?;
        let from = if *g == first { last } else { first };
        let Some(c) = sc::record_curve(hw, a, cal, *g, &zt, from, guess) else {
            println!("E {} no result", csv(g));
            continue;
        };
        let t = csv(g);
        for (code, m) in &c.stat {
            println!("S {t} {code} {m:.1}");
        }
        for (ms, m) in &c.settle {
            println!("C {t} {ms:.1} {m:.1}");
        }
        for (d, m) in &c.delays {
            println!("D {t} {d} {m:.1} step {} {}", c.step.0, c.step.1);
        }
        println!("N {t} {:.1} {:.2}", c.noise.0, c.noise.1);
    }
    Ok(())
}

/// `selfcal bwsettle` (prototype): what each bandwidth switch of a visit does (`sc::record_bw_settle`), one
/// W line (tuple, block group switched to, ms after the switch, mean) per read.
#[cfg(target_os = "linux")]
fn selfcal_bwsettle(x: &Job, hw: &mut UnitHw, a: &mut afe::Afe) -> Result<(), String> {
    use oos_hal::dho::selfcal as sc;
    let (ch, cal, entries) = (x.ch, x.cal, x.entries);
    let zt = cal.zero_trims(ch);
    let ms = opt(x.args, "--ms").map_or(Ok(1000.0), |v| v.parse::<f64>()).map_err(|e| format!("--ms: {e}"))?;
    for g in x.tuples {
        let guess = sc::guess_from_table(entries, *g, cal.lsb(ch, g[0] as usize)).ok_or("not in the table")?;
        let Some(s) = sc::record_bw_settle(hw, a, cal, *g, &zt, guess, ms) else {
            println!("E {} no result", csv(g));
            continue;
        };
        for (k, v) in s.iter().enumerate() {
            for (t, m) in v {
                println!("W {} {} {t:.1} {m:.1} slope {:.3}", csv(g), k + 1, guess.slope);
            }
        }
    }
    Ok(())
}

/// `selfcal compare` (prototype): the old entry and the predicting one of each configuration, one R line each.
#[cfg(target_os = "linux")]
fn selfcal_compare(x: &Job, hw: &mut UnitHw, a: &mut afe::Afe) -> Result<(), String> {
    use oos_hal::dho::selfcal::{self as sc, CalHw};
    let (ch, cal, entries) = (x.ch, x.cal, x.entries);
    let zt = cal.zero_trims(ch);
    let w = waits(x.args)?;
    let table = !flag(x.args, "--no-table");
    for g in x.tuples {
        let guess = if table { sc::guess_from_table(entries, *g, cal.lsb(ch, g[0] as usize)) } else { None };
        // the predicting entry first, right after the switch from the last configuration, so its short wait after
        // the switch is what is tried; the old one waits its full second anyway
        let t = hw.now_ms();
        let new = sc::vertical_entry_fast(hw, a, cal, *g, &zt, guess, &w);
        let new_ms = hw.now_ms() - t;
        let t = hw.now_ms();
        let old = sc::vertical_entry_timed(hw, a, cal, *g, &zt);
        let old_ms = hw.now_ms() - t;
        let (Some((o, os)), Some((n, ns))) = (old, new) else {
            println!("E {} old {} new {}", csv(g), old.is_some(), new.is_some());
            continue;
        };
        println!(
            "R {} old {:.0} {} {:.0} {} new {:.0} {} {:.0} {} fell_back {} dscale_pct {:.3} dzero {} dzero_div {:.4} why {}",
            csv(g),
            o.scale,
            o.zero,
            old_ms,
            os.reads,
            n.scale,
            n.zero,
            new_ms,
            ns.reads,
            ns.fell_back as u8,
            (n.scale / o.scale - 1.0) * 100.0,
            n.zero - o.zero,
            // DAC codes per division: the entry's scale over the LSB of its input-gain path
            (n.zero - o.zero) as f64 / (o.scale / (cal.lsb(ch, g[0] as usize).abs() * 1e9)),
            ns.why.unwrap_or("-")
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use oos_hal::dho::calfile::{self, Selected};

    /// `compare` takes today's waits unless an option names one.
    #[test]
    fn waits_default_to_today_and_take_each_option() {
        use oos_hal::dho::selfcal::Waits;
        let a = |s: &str| s.split_whitespace().map(String::from).collect::<Vec<_>>();
        assert_eq!(super::waits(&a("compare --ch 1")).unwrap(), Waits::TODAY);
        let w = super::waits(&a("compare --dac-ms 5 --zero-ms 50 --tau-ms 15 --tau1-ms 3")).unwrap();
        assert_eq!(w, Waits { config_ms: 1000, dac_ms: 5, zero_ms: 50, tau_ms: 15.0, tau1_ms: 3.0, bw_ms: 1000 });
        assert_eq!(super::waits(&a("all --bw-ms 20")).unwrap(), Waits { bw_ms: 20, ..Waits::TODAY });
        assert!(super::waits(&a("compare --tau-ms x")).is_err());
        assert!(super::waits(&a("compare --config-ms x")).is_err());
    }

    /// The tables come from the selection resolved before them: a publication between the resolution and the reads
    /// does not give AFE and ADC tables of different sets.
    #[test]
    fn the_tables_come_from_the_selection_resolved_once() {
        let root = std::env::temp_dir().join(format!("oos-fpgad-selfcal-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let (oos, rigol) = (root.join("oos"), root.join("rigol"));
        std::fs::create_dir_all(&oos).unwrap();
        let (oos, rigol) = (oos.to_str().unwrap(), rigol.to_str().unwrap());
        oos_hal::dho::madeup::write(rigol).unwrap();
        let first = [7u8; 0x738];
        calfile::publish(oos, rigol, &[("cal_adc.hex", &first)], calfile::now(), Selected::Legacy).unwrap();
        let sel = calfile::selection(oos);
        assert_eq!(sel.selected, Selected::Set(1));
        // another publication after the selection was resolved, before the tables are read
        let swapped = oos_hal::dho::madeup::payloads([1, 0, 2, 3]);
        let zero = &swapped.iter().find(|(n, _)| *n == "cal_afe_zero.hex").unwrap().1;
        let second = [9u8; 0x738];
        let new = [("cal_adc.hex", &second[..]), ("cal_afe_zero.hex", &zero[..])];
        calfile::publish(oos, rigol, &new, calfile::now(), Selected::Set(1)).unwrap();
        let mut said = Vec::new();
        let (sel, cal, adc) = super::tables(sel, rigol, &mut said).unwrap();
        assert_eq!((sel.selected, adc.unwrap().payload()), (Selected::Set(1), &first[..]));
        assert!(said.is_empty());
        let (now, cal2, adc2) = super::tables(calfile::selection(oos), rigol, &mut said).unwrap();
        assert_eq!((now.selected, adc2.unwrap().payload()), (Selected::Set(2), &second[..]));
        assert_ne!(cal.zero_trims(0), cal2.zero_trims(0), "the AFE table of set 1, not of set 2");
        // a selected set that is not complete is not followed, and selfcal says so before it reads the tables
        std::fs::remove_file(root.join("oos/set-0002/cal_adc.hex")).unwrap();
        let (sel, _, _) = super::tables(calfile::selection(oos), rigol, &mut said).unwrap();
        assert_eq!(sel.selected, Selected::Legacy);
        let said = String::from_utf8(said).unwrap();
        assert!(said.starts_with("oos-fpgad: calibration selection rejected: set-0002 not complete"), "{said}");
        assert!(said.ends_with("; using the earlier files\n"), "{said}");
        let _ = std::fs::remove_dir_all(&root);
    }
}
