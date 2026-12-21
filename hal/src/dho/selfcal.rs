// Copyright (C) 2026 dekajoule
// SPDX-License-Identifier: GPL-2.0-or-later

//! User self-calibration (docs/protocols/self-cal.md): AFE zero trims with the AFE's own comparators (section 3) and
//! the vertical calibration with the offset DAC as the reference against the ADC average (section 2), rebuilding the
//! 801-row scale table of a bandwidth block (2.5). The algorithms run against `CalHw`, so the
//! host tests drive them with a model of the AFE and ADC; on the unit `CalHw` applies the AFE ops over the GPIO SPI
//! bus and reads the FPGA ADC measure unit. Results are kept in memory; the caller decides whether they are written,
//! and only as a new set in OOS's own directory (`calfile::OOS_CAL_DIR`, `calfile::publish`).
//!
//! Deviations from the stock system [A]: the DAC search measures both window ends first and bisects on the sign of the error
//! (stock uses a fixed direction per input-gain path); the input mode is taken from the r07 shadow.

use crate::dho::afe::{Afe, Cal, Op, Rec};

/// What the calibration needs from the unit.
pub trait CalHw {
    /// AFE register writes and gear ioctls, in order.
    fn apply(&mut self, ops: &[Op]);
    /// AFE register read (reg 0 holds the comparator bits).
    fn afe_read(&mut self, ch: usize, reg: u8) -> u16;
    /// Mean ADC code of channel `ch` (65536 samples per core, the channel's two cores averaged).
    fn adc_mean(&mut self, ch: usize) -> Option<f64>;
    fn sleep_ms(&mut self, ms: u32);
    /// The user pressed Cancel.
    fn cancelled(&mut self) -> bool {
        false
    }
    /// The normal set-up of channel `ch` alone with bandwidth code `bw` (ADC mode "this channel only", AFE, filter and
    /// trims); returns the channel's AFE shadows.
    fn configure(&mut self, _ch: usize, _bw: u32) -> Result<Afe, String> {
        Err("configure not supported".into())
    }
    /// ADC SPI / FPGA writes built on the caller's ADC shadows (`f` returns the writes, `CalHw` applies them).
    fn adc_op(&mut self, _f: &mut dyn FnMut(&mut crate::dho::adc::Adc) -> Vec<crate::dho::adc::Wr>) {}
    /// Mean raw code of every measure slot (0x1044 per slot).
    fn adc_slots(&mut self) -> Option<[f64; 8]> {
        None
    }
    /// Use these ADC core trims for every later `configure` (after the ADC core calibration).
    fn use_cal_adc(&mut self, _c: crate::dho::adc::CalAdc) {}
    /// Milliseconds on a monotonic clock, for the timing of a calibration step (0 where there is none).
    fn now_ms(&mut self) -> f64 {
        0.0
    }
}

/// A `CalHw` that counts the ADC reads of another one.
struct Counting<'a> {
    hw: &'a mut dyn CalHw,
    reads: usize,
}

impl CalHw for Counting<'_> {
    fn apply(&mut self, ops: &[Op]) {
        self.hw.apply(ops)
    }
    fn afe_read(&mut self, ch: usize, reg: u8) -> u16 {
        self.hw.afe_read(ch, reg)
    }
    fn adc_mean(&mut self, ch: usize) -> Option<f64> {
        self.reads += 1;
        self.hw.adc_mean(ch)
    }
    fn sleep_ms(&mut self, ms: u32) {
        self.hw.sleep_ms(ms)
    }
    fn cancelled(&mut self) -> bool {
        self.hw.cancelled()
    }
    fn configure(&mut self, ch: usize, bw: u32) -> Result<Afe, String> {
        self.hw.configure(ch, bw)
    }
    fn adc_op(&mut self, f: &mut dyn FnMut(&mut crate::dho::adc::Adc) -> Vec<crate::dho::adc::Wr>) {
        self.hw.adc_op(f)
    }
    fn adc_slots(&mut self) -> Option<[f64; 8]> {
        self.hw.adc_slots()
    }
    fn use_cal_adc(&mut self, c: crate::dho::adc::CalAdc) {
        self.hw.use_cal_adc(c)
    }
    fn now_ms(&mut self) -> f64 {
        self.hw.now_ms()
    }
}

/// Where the time of one vertical entry went (prototype of the faster self-cal).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EntryStats {
    pub settle_ms: f64,
    pub hi_ms: f64,
    pub lo_ms: f64,
    pub zero_ms: f64,
    /// ADC reads (`adc_mean`) of the entry
    pub reads: usize,
    pub rounds: usize,
    /// the fast entry gave up and measured the old way
    pub fell_back: bool,
    /// the check the fast entry failed, where it fell back
    pub why: Option<&'static str>,
    /// the DAC codes of the reads the scale was taken from (ADC 55268, ADC 10268), where a predicting entry measured
    pub codes: Option<(i32, i32)>,
}

/// Bandwidth codes of the four vertical passes (filters S20M, 155 M, 315 M, (3, 3, 7)) -> block groups 0..3.
pub const PASS_BW: [u32; 4] =
    [crate::dho::afe::bw::S20M, crate::dho::afe::bw::M155, crate::dho::afe::bw::M315, crate::dho::afe::bw::M350];

/// Results of a self-calibration run (kept in memory until saved).
#[derive(Default)]
pub struct Results {
    /// new cal_adc payload (ADC core gains and offsets)
    pub adc: Option<crate::dho::adc::CalAdc>,
    pub zero: Vec<(usize, [i32; 20])>,
    pub blocks: Vec<(usize, usize, Vec<Rec>)>,
    /// largest relative change of a measured scale against the active table
    pub worst: f64,
    pub measured: usize,
    /// what the passes of a visit did (`run_all_visit`, prototype)
    pub visit: VisitStats,
}

/// The passes of a visit (`run_all_visit`, prototype).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VisitStats {
    /// passes tried on the short path, and those that went on to the predicting entry
    pub short: usize,
    pub short_fell: usize,
    /// ADC reads (`adc_mean`) of each pass
    pub reads: [usize; 4],
}

/// The whole user self-cal for `chans`: AFE zero (optional), then the four vertical passes per channel.
/// `progress(done, total, text)` after every step.
pub fn run_all(
    hw: &mut dyn CalHw,
    cal: &Cal,
    chans: &[usize],
    zero: bool,
    progress: &mut dyn FnMut(usize, usize, &str),
) -> Result<Results, String> {
    run_all_with(hw, cal, None, chans, zero, progress)
}

/// `run_all` with the ADC core calibration first when `adc` (the active cal_adc) is given (the vertical
/// levels depend on the core gains).
pub fn run_all_with(
    hw: &mut dyn CalHw,
    cal: &Cal,
    adc: Option<&crate::dho::adc::CalAdc>,
    chans: &[usize],
    zero: bool,
    progress: &mut dyn FnMut(usize, usize, &str),
) -> Result<Results, String> {
    run_all_inner(hw, cal, adc, chans, zero, None, progress).map(|(r, _)| r)
}

/// `run_all_with` with the predicting entry (`vertical_entry_fast`), the guess of each configuration from the pass's
/// block, and the waits `w` (prototype); also returns how many entries fell back to the old search.
pub fn run_all_fast(
    hw: &mut dyn CalHw,
    cal: &Cal,
    adc: Option<&crate::dho::adc::CalAdc>,
    chans: &[usize],
    zero: bool,
    w: &Waits,
    progress: &mut dyn FnMut(usize, usize, &str),
) -> Result<(Results, usize), String> {
    run_all_inner(hw, cal, adc, chans, zero, Some((w, Order::Passes)), progress)
}

/// `run_all_fast` that measures the four passes of a configuration in one visit (prototype): the gain configuration
/// is set once and waited for (`w.config_ms`); each pass then only switches the Hz filter (AFE reg 0x2e, the one
/// register the bandwidth changes), waits `w.bw_ms` and starts from the result of the pass before. `short`: passes
/// 2 and 3 read at the three codes of the pass before (`vertical_entry_short`).
pub fn run_all_visit(
    hw: &mut dyn CalHw,
    cal: &Cal,
    adc: Option<&crate::dho::adc::CalAdc>,
    chans: &[usize],
    zero: bool,
    w: &Waits,
    short: bool,
    progress: &mut dyn FnMut(usize, usize, &str),
) -> Result<(Results, usize), String> {
    run_all_inner(hw, cal, adc, chans, zero, Some((w, if short { Order::Short } else { Order::Visit })), progress)
}

/// The order of a predicting run: pass after pass (`run_all_fast`), the passes of a configuration in one visit, the
/// same with the short path in passes 2 and 3 (`run_all_visit`).
#[derive(Clone, Copy, PartialEq)]
enum Order {
    Passes,
    Visit,
    Short,
}

/// The loop of `run_all_with` (`fast`: `None`), `run_all_fast` and `run_all_visit` (`fast`: the waits and the order).
fn run_all_inner(
    hw: &mut dyn CalHw,
    cal: &Cal,
    adc: Option<&crate::dho::adc::CalAdc>,
    chans: &[usize],
    zero: bool,
    fast: Option<(&Waits, Order)>,
    progress: &mut dyn FnMut(usize, usize, &str),
) -> Result<(Results, usize), String> {
    let mut fell = 0;
    let mut adc_new = None;
    if let Some(base) = adc {
        let r = adc_cores(hw, base, chans, progress)?;
        // the vertical passes measure with the new trims
        hw.use_cal_adc(r.clone_payload());
        adc_new = Some(r);
    }
    let keys: Vec<i64> = (0..801).map(|i| cal.key(i)).collect();
    // the same configuration list for every pass (a table of 77); block group 3 is empty in factory files
    let list = |ch: usize| -> Vec<[i32; 7]> {
        let mut v: Vec<Entry> = Vec::new();
        for var in 0..4 {
            for e in entries_of(&cal.block(var, ch)) {
                if !v.iter().any(|x| x.g == e.g) {
                    v.push(e);
                }
            }
        }
        v.sort_by(|a, b| a.scale.total_cmp(&b.scale));
        v.into_iter().map(|e| e.g).collect()
    };
    let total: usize = chans.iter().map(|&ch| 4 * list(ch).len() + if zero { 3 } else { 0 }).sum();
    let mut done = 0;
    let mut r = Results::default();
    for &ch in chans {
        let mut zt = cal.zero_trims(ch);
        if zero {
            progress(done, total, &format!("CH{} AFE zero", ch + 1));
            let mut a = hw.configure(ch, PASS_BW[0])?;
            zt = afe_zero(hw, &mut a, zt)?;
            r.zero.push((ch, zt));
            done += 3;
        }
        if let Some((w, o)) = fast.filter(|f| f.1 != Order::Passes) {
            let mut c =
                Visit { done: &mut done, total, fell: &mut fell, short: o == Order::Short, progress: &mut *progress };
            visit_passes(hw, cal, ch, &zt, &list(ch), &keys, w, &mut r, &mut c)?;
            continue;
        }
        for (var, &bw) in PASS_BW.iter().enumerate() {
            let mut a = hw.configure(ch, bw)?;
            let block = cal.block(var, ch);
            let table = entries_of(&block);
            let tuples = list(ch);
            let mut got = Vec::new();
            for (k, g) in tuples.iter().enumerate() {
                if hw.cancelled() {
                    return Err("cancelled".into());
                }
                progress(
                    done,
                    total,
                    &format!("CH{} pass {} of 4, configuration {} of {}", ch + 1, var + 1, k + 1, tuples.len()),
                );
                let m = match fast {
                    None => vertical_entry(hw, &mut a, cal, *g, &zt),
                    Some((w, _)) => {
                        let guess = guess_from_table(&table, *g, cal.lsb(ch, g[0] as usize));
                        vertical_entry_fast(hw, &mut a, cal, *g, &zt, guess, w).map(|(e, st)| {
                            fell += st.fell_back as usize;
                            e
                        })
                    }
                }
                .ok_or_else(|| format!("CH{} {:?}: no measurement", ch + 1, g))?;
                if let Some(e) = table.iter().find(|e| e.g == *g) {
                    r.worst = r.worst.max((m.scale / e.scale - 1.0).abs());
                }
                got.push(m);
                done += 1;
            }
            let mut nb = block.clone();
            rebuild_scales(&mut nb, &keys, &got);
            r.blocks.push((var, ch, nb));
            r.measured += got.len();
        }
    }
    progress(total, total, "done");
    r.adc = adc_new;
    Ok((r, fell))
}

/// The counters `visit_passes` shares with its run.
struct Visit<'a> {
    done: &'a mut usize,
    total: usize,
    fell: &'a mut usize,
    /// passes 2 and 3 on the short path
    short: bool,
    progress: &'a mut dyn FnMut(usize, usize, &str),
}

/// The four passes of channel `ch`, each configuration of `tuples` visited once (`run_all_visit`).
fn visit_passes(
    hw: &mut dyn CalHw,
    cal: &Cal,
    ch: usize,
    zt: &[i32; 20],
    tuples: &[[i32; 7]],
    keys: &[i64],
    w: &Waits,
    r: &mut Results,
    c: &mut Visit,
) -> Result<(), String> {
    let mut a = hw.configure(ch, PASS_BW[0])?;
    let blocks: Vec<Vec<Rec>> = (0..PASS_BW.len()).map(|var| cal.block(var, ch)).collect();
    let tables: Vec<Vec<Entry>> = blocks.iter().map(|b| entries_of(b)).collect();
    // the passes after the first: the gain configuration stays, only the filter changes
    let wbw = Waits { config_ms: w.bw_ms, ..*w };
    let mut got: Vec<Vec<Entry>> = (0..PASS_BW.len()).map(|_| Vec::new()).collect();
    for (k, g) in tuples.iter().enumerate() {
        let lsb = cal.lsb(ch, g[0] as usize);
        // the codes the pass before read at: its zero and its two targets
        let mut before: Option<Before> = None;
        for (var, &bw) in PASS_BW.iter().enumerate() {
            if hw.cancelled() {
                return Err("cancelled".into());
            }
            (c.progress)(
                *c.done,
                c.total,
                &format!("CH{} configuration {} of {}, pass {} of 4", ch + 1, k + 1, tuples.len(), var + 1),
            );
            run(hw, &mut a, |a, o| a.hz_filter(o, crate::dho::afe::filter(bw, 0)));
            let guess = match var {
                0 => guess_from_table(&tables[0], *g, lsb),
                _ => got[var - 1]
                    .last()
                    .and_then(|e| guess_from_table(std::slice::from_ref(e), *g, lsb))
                    .or_else(|| guess_from_table(&tables[var], *g, lsb)),
            };
            let short = match before.filter(|_| c.short && SHORT_PASSES.contains(&var)) {
                Some(b) => {
                    r.visit.short += 1;
                    let s = vertical_entry_short(hw, &mut a, cal, *g, b, &wbw);
                    r.visit.reads[var] += s.as_ref().map_or_else(|f| f.1, |e| e.1.reads);
                    r.visit.short_fell += s.is_err() as usize;
                    s.ok()
                }
                None => None,
            };
            let (m, st) = match short {
                Some(e) => e,
                None => vertical_entry_fast(hw, &mut a, cal, *g, zt, guess, if var == 0 { w } else { &wbw })
                    .ok_or_else(|| format!("CH{} {:?}: no measurement", ch + 1, g))?,
            };
            if short.is_none() {
                r.visit.reads[var] += st.reads;
            }
            before = st.codes.map(|(hi, lo)| Before { zero: m.zero, hi, lo });
            *c.fell += st.fell_back as usize;
            if let Some(e) = tables[var].iter().find(|e| e.g == *g) {
                r.worst = r.worst.max((m.scale / e.scale - 1.0).abs());
            }
            got[var].push(m);
            *c.done += 1;
        }
    }
    for (var, block) in blocks.into_iter().enumerate() {
        let mut nb = block;
        rebuild_scales(&mut nb, keys, &got[var]);
        r.measured += got[var].len();
        r.blocks.push((var, ch, nb));
    }
    Ok(())
}

/// Publishes the results as OOS's new calibration set (`calfile::publish`, self-cal.md 7.3). The tables are edited
/// on the copies in use (the selected set, else the flat or the factory file) for the rows and channels not
/// calibrated; the files the run did not make complete the set unchanged. `based_on`: the selection the run's tables
/// were read from (`calfile::publish`).
pub fn save(
    r: &Results,
    rigol_dir: &str,
    based_on: crate::dho::calfile::Selected,
) -> Result<crate::dho::calfile::Published, String> {
    save_in(r, crate::dho::calfile::OOS_CAL_DIR, rigol_dir, based_on)
}

fn save_in(
    r: &Results,
    oos_dir: &str,
    rigol_dir: &str,
    based_on: crate::dho::calfile::Selected,
) -> Result<crate::dho::calfile::Published, String> {
    use crate::dho::calfile;
    let own = calfile::own_dir(oos_dir);
    let base = |n: &str| -> Result<Vec<u8>, String> {
        let (b, _) = calfile::current_in(n, &own, rigol_dir).ok_or(format!("no valid {}", n))?;
        Ok(calfile::parse(&b).map_err(|e| format!("{}: {:?}", n, e))?.to_vec())
    };
    let mut files = Vec::new();
    let stamp = calfile::now();
    if !r.blocks.is_empty() {
        let p = vertical_payload(&base("cal_vertical.hex")?, &r.blocks)?;
        files.push(("cal_vertical.hex", p));
    }
    if let Some(adc) = &r.adc {
        files.push(("cal_adc.hex", adc.payload().to_vec()));
    }
    if !r.zero.is_empty() {
        let mut p = base("cal_afe_zero.hex")?;
        for (ch, z) in &r.zero {
            p = zero_payload(&p, *ch, z);
        }
        files.push(("cal_afe_zero.hex", p));
    }
    let payloads: Vec<_> = files.iter().map(|(name, bytes)| (*name, bytes.as_slice())).collect();
    calfile::publish(oos_dir, rigol_dir, &payloads, stamp, based_on).map_err(|e| e.to_string())
}

// ---- ADC core gain & offset (self-cal.md 14) -------------------------------------------------------------------

/// Gain records calibrated and offset modes for a channel set (self-cal.md 14.7).
pub fn adc_plan(chans: &[usize]) -> (Vec<usize>, Vec<usize>) {
    let mut c: Vec<usize> = chans.iter().copied().filter(|&c| c < 4).collect();
    c.sort();
    c.dedup();
    let pair = |a: usize, b: usize| match (a, b) {
        (0, 1) => 4,
        (0, 2) => 5,
        (0, 3) => 6,
        (1, 2) => 7,
        (1, 3) => 8,
        _ => 9,
    };
    let mut modes = c.clone();
    for i in 0..c.len() {
        for j in i + 1..c.len() {
            modes.push(pair(c[i], c[j]));
        }
    }
    if c.len() == 4 {
        modes.push(10);
    }
    (c, modes)
}

/// Which measure slot shows core n (each core pushed to offset +1023 in turn; the slot that moves
/// by more than 7936 codes is its slot). The channel's DAC must centre the trace first.
pub fn core_order(hw: &mut dyn CalHw) -> Result<[usize; 8], String> {
    for n in 0..8 {
        hw.adc_op(&mut |a| a.core_offset(n, 0));
    }
    hw.sleep_ms(2);
    let base = hw.adc_slots().ok_or("ADC measure unit not answering")?;
    let mut order = [usize::MAX; 8];
    for (n, slot) in order.iter_mut().enumerate() {
        hw.adc_op(&mut |a| a.core_offset(n, 1023));
        hw.sleep_ms(2);
        let m = hw.adc_slots().ok_or("ADC measure unit not answering")?;
        for k in 0..8 {
            if (m[k] - base[k]).abs() > 7936.0 {
                *slot = k;
            }
        }
        hw.adc_op(&mut |a| a.core_offset(n, 0));
    }
    // every core must have exactly one slot of its own
    let mut seen = [false; 8];
    for &k in &order {
        if k > 7 || seen[k] {
            return Err(format!("ADC core order not found: {:?}", order));
        }
        seen[k] = true;
    }
    Ok(order)
}

fn slots_avg(hw: &mut dyn CalHw, n: usize) -> Option<[f64; 8]> {
    let mut acc = [0.0; 8];
    for _ in 0..n {
        let m = hw.adc_slots()?;
        for k in 0..8 {
            acc[k] += m[k] / n as f64;
        }
    }
    Some(acc)
}

/// Span per slot between the two DAC codes (10 averages each, 100 ms settle) and the mid-range.
fn spans(hw: &mut dyn CalHw, a: &mut Afe, hi: i32, lo: i32) -> Option<([f64; 8], f64)> {
    run(hw, a, |a, o| a.set_dac(o, hi));
    hw.sleep_ms(100);
    let h = slots_avg(hw, 10)?;
    run(hw, a, |a, o| a.set_dac(o, lo));
    hw.sleep_ms(100);
    let l = slots_avg(hw, 10)?;
    let s: [f64; 8] = std::array::from_fn(|k| h[k] - l[k]);
    let (mn, mx) = s.iter().fold((f64::MAX, f64::MIN), |(a, b), &x| (a.min(x), b.max(x)));
    Some((s, (mn + mx) / 2.0))
}

/// Rounds of the core offset loop (self-cal.md 14.6): the stock tool stops at 20, a damped loop needs a few more.
const OFFSET_ROUNDS: usize = 40;

/// The ADC core calibration (self-cal.md 14.5/14.6) on `base` (the active cal_adc payload): per channel of `chans`
/// the 8 core gains in single-channel mode, then the 8 core offsets of every ADC mode of the set. Needs every input
/// of the set disconnected. The fine gains (0x1058) are set to 0 and their payload fields cleared [A: OOS corrects
/// with the core gains only]. Returns the new payload.
pub fn adc_cores(
    hw: &mut dyn CalHw,
    base: &crate::dho::adc::CalAdc,
    chans: &[usize],
    progress: &mut dyn FnMut(usize, usize, &str),
) -> Result<crate::dho::adc::CalAdc, String> {
    use crate::dho::adc::CalAdc;
    const TUPLE: [i32; 7] = [0, 1, 1, 1, 0, 3, 0];
    let (gchans, modes) = adc_plan(chans);
    let mut cal = CalAdc::from_payload(base.payload().to_vec()).ok_or("bad cal_adc payload")?;
    let total = gchans.len() * 13 + modes.len();
    let mut done = 0;
    // every channel of the set at the cal tuple (the AFE keeps it while the ADC mode changes); offset DAC centred
    let mut afes: Vec<(usize, Afe)> = Vec::new();
    let mut centre = [32768i32; 4];
    for &c in &gchans {
        let mut a = hw.configure(c, crate::dho::afe::bw::S20M)?;
        run(hw, &mut a, |a, o| {
            a.set_tuple(o, TUPLE);
            o.push(Op::Gear { ch: c, gear: 1 });
            a.set_dac(o, 32768);
        });
        afes.push((c, a));
    }
    hw.sleep_ms(100);
    let mut order = None;
    for (idx, &c) in gchans.iter().enumerate() {
        if hw.cancelled() {
            return Err("cancelled".into());
        }
        progress(done, total, &format!("ADC cores: CH{} gain", c + 1));
        // single-channel mode c with the stored parameters, then all trims 0
        let mode_words = cal.clone_payload();
        hw.adc_op(&mut |a| a.channel_mode(&mode_words, c));
        for n in 0..8 {
            hw.adc_op(&mut |a| {
                let mut w = a.core_offset(n, 0);
                w.extend(a.core_gain(n, 0));
                w
            });
            cal.set16(CalAdc::gain_at(c, n), 0);
        }
        hw.adc_op(&mut |_| vec![crate::dho::adc::Wr { pre_us: 0, reg: 0x1058, val: 0, post_us: 0 }]);
        for k in 0..16 {
            cal.set32(CalAdc::fine_at(c, k.min(15)), 0);
        }
        let a = &mut afes[idx].1;
        let ord = match order {
            Some(ord) => ord,
            None => {
                let (cz, _) = dac_for(hw, a, 32768.0).ok_or("DAC search failed")?;
                run(hw, a, |a, o| a.set_dac(o, cz));
                hw.sleep_ms(20);
                let ord = core_order(hw)?;
                order = Some(ord);
                ord
            }
        };
        let (h, _) = dac_for(hw, a, ADC_HI).ok_or("DAC search failed")?;
        let (l, _) = dac_for(hw, a, ADC_LO).ok_or("DAC search failed")?;
        let (_, rf) = spans(hw, a, h, l).ok_or("ADC measure unit not answering")?;
        let mut g = [0i32; 8];
        let mut converged = false;
        for _round in 0..12 {
            if hw.cancelled() {
                return Err("cancelled".into());
            }
            for n in 0..8 {
                let gn = g[n];
                hw.adc_op(&mut |a| a.core_gain(n, gn));
            }
            let (s, _) = spans(hw, a, h, l).ok_or("ADC measure unit not answering")?;
            let mut corrected = 0;
            for n in 0..8 {
                let k = ord[n];
                if ((s[k] - rf) / 16.0).abs() > 2.0 {
                    g[n] = ((g[n] as f64 - 2048.0 * (s[k] - rf) / rf).trunc() as i32).clamp(-64, 63);
                    corrected += 1;
                }
            }
            done += 1;
            progress(done, total, &format!("ADC cores: CH{} gain, {} cores off", c + 1, corrected));
            if corrected == 0 {
                converged = true;
                break;
            }
        }
        if !converged {
            return Err(format!("ADC gain of CH{} did not converge in 12 rounds", c + 1));
        }
        for n in 0..8 {
            cal.set16(CalAdc::gain_at(c, n), g[n]);
        }
        let (cz, _) = dac_for(hw, a, 32768.0).ok_or("DAC search failed")?;
        centre[c] = cz;
        done = (idx + 1) * 13;
    }
    let ord = order.ok_or("no channel")?;
    for (_, a) in afes.iter_mut() {
        let cz = centre[a.ch];
        run(hw, a, |a, o| a.set_dac(o, cz));
    }
    hw.sleep_ms(50);
    for &m in &modes {
        if hw.cancelled() {
            return Err("cancelled".into());
        }
        progress(done, total, &format!("ADC cores: offsets of mode {}", m));
        let words = cal.clone_payload();
        hw.adc_op(&mut |a| a.channel_mode(&words, m));
        let o = core_offsets(hw, &ord, m)?;
        for n in 0..8 {
            cal.set16(CalAdc::off_at(m, n), o[n]);
        }
        done += 1;
    }
    progress(total, total, "ADC cores done");
    Ok(cal)
}

/// The offset loop of the ADC cores (self-cal.md 14.6) in ADC mode `m`, already set: the 8 core offsets that bring
/// every slot of the measure unit to 32768 (`ord`: the slot of each core).
fn core_offsets(hw: &mut dyn CalHw, ord: &[usize; 8], m: usize) -> Result<[i32; 8], String> {
    let mut o = [0i32; 8];
    let mut converged = false;
    // The offset registers of the cores are coupled (a step of one moves other slots too), so the response of the
    // slots to a step is about 0.6 ADC step far from the solution and up to 2 near it (unit 2026-12-13, mode 3 of a
    // DHO924S). A correction of the whole error then overshoots and the cores swing for ever; each core's step is
    // halved (to a quarter) every time its error changes sign, which ends the swing.
    let mut step = [1.0f64; 8];
    let mut last = [0.0f64; 8];
    for _ in 0..OFFSET_ROUNDS {
        for n in 0..8 {
            let on = o[n];
            hw.adc_op(&mut |a| a.core_offset(n, on));
        }
        let mean = hw.adc_slots().ok_or("ADC measure unit not answering")?;
        let mut corrected = 0;
        for n in 0..8 {
            let e = (mean[ord[n]] - 32768.0) / 16.0;
            if e.abs() > 1.5 {
                if e * last[n] < 0.0 {
                    step[n] = (step[n] * 0.5).max(0.25);
                }
                // full steps truncate as before; a damped step is at least one register step
                let d = if step[n] == 1.0 { e.trunc() } else { (step[n] * e).round().abs().max(1.0) * e.signum() };
                o[n] -= d as i32;
                corrected += 1;
            }
            last[n] = e;
        }
        if corrected == 0 {
            converged = true;
            break;
        }
        if o.iter().any(|x| !(-1024..=1023).contains(x)) {
            break;
        }
        hw.sleep_ms(50);
    }
    if !converged {
        return Err(format!("ADC offsets of mode {} did not converge: {:?}", m, o));
    }
    Ok(o)
}

/// `CalHw` on a unit: AFE over its front-end bus, the gears over its lines, the FPGA ADC measure unit, the normal set-up
/// through `seq` for `configure`, every wait on its clock. On the scope: `Bar1`, `GpioAfe`, the C2H file, `UnitLines`
/// and `SysClock`; a host run gives the simulated unit's (ADR 0053).
pub struct Unit<'a, B, A, R, L, C> {
    pub bar: &'a mut B,
    pub afe: &'a mut A,
    pub c2h: &'a mut R,
    pub lines: &'a mut L,
    pub clock: &'a mut C,
    pub state: &'a mut crate::dho::seq::State,
    pub cal: &'a Cal,
    pub cal_adc: Option<&'a crate::dho::adc::CalAdc>,
    pub cancel: &'a dyn Fn() -> bool,
    /// ADC trims of this run (after the ADC core calibration), used instead of `cal_adc`
    pub adc_new: Option<crate::dho::adc::CalAdc>,
}

impl<B, A, R, L, C> CalHw for Unit<'_, B, A, R, L, C>
where
    B: crate::dho::bus::Bus,
    A: crate::dho::afe::AfeBus,
    R: std::io::Read,
    L: crate::dho::lines::Lines,
    C: crate::dho::boot::Clock,
{
    fn apply(&mut self, ops: &[Op]) {
        for op in ops {
            match *op {
                Op::Afe { ch, reg, val } => self.afe.write(ch, reg, val),
                Op::Gear { ch, gear } => {
                    crate::dho::gpio::best_effort(self.lines.gear(ch, gear));
                }
                Op::Adc(w) => {
                    self.clock.sleep_us(100);
                    self.bar.wr(0x1034, w);
                    self.clock.sleep_us(100);
                }
            }
        }
    }
    fn afe_read(&mut self, ch: usize, reg: u8) -> u16 {
        self.afe.read(ch, reg)
    }
    fn adc_mean(&mut self, _ch: usize) -> Option<f64> {
        // channel-only ADC mode: all 8 cores sample the channel [A: stock averages cores k and k+4]
        let clock = &mut *self.clock;
        let m = crate::dho::adc::measure(self.bar, &mut |ms| clock.sleep_us(ms as u64 * 1000))?;
        Some(m.iter().sum::<f64>() / 8.0)
    }
    fn sleep_ms(&mut self, ms: u32) {
        self.clock.sleep_us(ms as u64 * 1000);
    }
    fn cancelled(&mut self) -> bool {
        (self.cancel)()
    }
    fn adc_op(&mut self, f: &mut dyn FnMut(&mut crate::dho::adc::Adc) -> Vec<crate::dho::adc::Wr>) {
        for w in f(&mut self.state.adc) {
            self.clock.sleep_us(w.pre_us as u64);
            self.bar.wr(w.reg, w.val);
            self.clock.sleep_us(w.post_us as u64);
        }
    }
    fn adc_slots(&mut self) -> Option<[f64; 8]> {
        let clock = &mut *self.clock;
        crate::dho::adc::measure(self.bar, &mut |ms| clock.sleep_us(ms as u64 * 1000))
    }
    fn use_cal_adc(&mut self, c: crate::dho::adc::CalAdc) {
        self.adc_new = Some(c);
    }
    fn configure(&mut self, ch: usize, bw: u32) -> Result<Afe, String> {
        let mut st =
            crate::dho::seq::Settings { mask: 1 << ch, trig_src: ch as u32 + 1, afe: true, ..Default::default() };
        st.ch[ch].bw = bw;
        let adc = self.adc_new.as_ref().or(self.cal_adc);
        let (steps, _) = self.state.configure(&st, Some(self.cal), adc)?;
        let mut dma = crate::dho::bus::DmaBuf::new();
        crate::dho::seq::execute_on(
            &steps,
            self.bar,
            Some(&mut *self.afe),
            self.c2h,
            self.lines,
            &mut dma,
            self.clock,
            |_| {},
            || false,
        )?;
        Ok(self.state.afe[ch].clone())
    }
}

/// The AFE bus of a `CalHw` (for reads interleaved with writes, as the efuse read needs).
struct CalBus<'a>(&'a mut dyn CalHw);

impl crate::dho::afe::AfeBus for CalBus<'_> {
    fn write(&mut self, ch: usize, reg: u8, val: u16) {
        self.0.apply(&[Op::Afe { ch, reg, val }]);
    }
    fn read(&mut self, ch: usize, reg: u8) -> u16 {
        self.0.afe_read(ch, reg)
    }
}

fn run(hw: &mut dyn CalHw, a: &mut Afe, f: impl FnOnce(&mut Afe, &mut Vec<Op>)) {
    let mut o = Vec::new();
    f(a, &mut o);
    hw.apply(&o);
}

/// The binary search of every zero trim (self-cal.md 3.2): index x in 0..=hi from `start`, `steps` halvings; the
/// comparator reads 1 -> the upper bound moves to x, 0 -> the lower bound moves to x. The last x is written once more.
pub fn search(
    hw: &mut dyn CalHw,
    a: &mut Afe,
    hi: i32,
    start: i32,
    steps: u32,
    write: &mut dyn FnMut(&mut Afe, &mut Vec<Op>, i32),
    bit: u32,
) -> i32 {
    let ch = a.ch;
    let (mut lo, mut up, mut x) = (0, hi, start);
    for _ in 0..steps {
        run(hw, a, |a, o| write(a, o, x));
        hw.sleep_ms(10);
        // majority of 5 comparator reads (one read is too few: on the unit the high-gain paths scattered by +-20 trim
        // codes between runs with single reads)
        let ones = (0..5).filter(|_| hw.afe_read(ch, 0) >> bit & 1 == 1).count();
        if ones >= 3 {
            up = x;
        } else {
            lo = x;
        }
        x = (lo + up) / 2;
    }
    run(hw, a, |a, o| write(a, o, x));
    x
}

/// First stage: sign-magnitude trim from the search index 0..2047.
pub fn first_code(x: i32) -> (i32, i32) {
    if x < 1024 {
        (1, 1023 - x)
    } else {
        (0, x - 1024)
    }
}

/// VGA: 9-bit trim from the search index 0..224 (gaps of 41 codes every 23 steps above 63).
pub fn vga_code(x: i32) -> i32 {
    if x <= 63 {
        x
    } else {
        x + 41 * (1 + (x - 64) / 23)
    }
}

/// SGA: index < 128 trims the first value (r27[14:8]) = 127 - x, else the second (r27[6:0]) =
/// x - 128; the other one stays.
pub fn pn_code(x: i32, p: i32, n: i32) -> (i32, i32) {
    if x < 128 {
        (127 - x, n)
    } else {
        (p, x - 128)
    }
}

/// MUX: the other way round (unit 2026-11-03: the SGA mapping drove every MUX search to
/// the rail): index < 128 trims the second value (r06[14:8]) = 127 - x, else the first (r06[6:0]) = x - 128.
pub fn mux_code(x: i32, a: i32, b: i32) -> (i32, i32) {
    if x < 128 {
        (a, 127 - x)
    } else {
        (x - 128, b)
    }
}

/// The three AFE configurations of the zero calibration (IG, VGA, ATT, SGA, SGAR, MUX, MUXR).
pub const ZERO_CONFIGS: [[i32; 7]; 3] = [[0, 0, 2, 0, 0, 3, 1], [0, 1, 2, 1, 0, 2, 1], [1, 2, 2, 3, 0, 3, 0]];

fn zero_first(hw: &mut dyn CalHw, a: &mut Afe, mode: u32) -> (i32, i32) {
    run(hw, a, |a, o| a.cz_self_check(o, mode, true));
    let bit = if mode == 0x4000 { 2 } else { 1 };
    let x = search(
        hw,
        a,
        2047,
        1023,
        14,
        &mut |a, o, x| {
            let (s, m) = first_code(x);
            a.cz_first(o, mode, s, m)
        },
        bit,
    );
    run(hw, a, |a, o| a.cz_self_check(o, mode, false));
    first_code(x)
}

fn zero_comparator(hw: &mut dyn CalHw, a: &mut Afe) {
    run(hw, a, |a, o| a.comp_self_check(o));
    search(hw, a, 127, 64, 7, &mut |a, o, x| a.comp_trim(o, x), 3);
}

fn zero_pn(hw: &mut dyn CalHw, a: &mut Afe, mux: bool) -> (i32, i32) {
    run(hw, a, |a, o| a.comp_input(o, mux));
    // P and N both start at 0 [A]: the first comparator decision picks the side, the other one stays 0, so the
    // result is (P, 0) or (0, N)
    let (mut p, mut n) = (0, 0);
    let code = |x: i32, p: i32, n: i32| if mux { mux_code(x, p, n) } else { pn_code(x, p, n) };
    let x = search(
        hw,
        a,
        255,
        127,
        8,
        &mut |a, o, x| {
            (p, n) = code(x, p, n);
            if mux {
                a.cz_mux(o, p, n)
            } else {
                a.cz_sga(o, p, n)
            }
        },
        3,
    );
    code(x, p, n)
}

/// AFE zero calibration of one channel (self-cal.md 3.1): the 20 ints of its `cal_afe_zero` record, starting from
/// `old` (slots a configuration does not reach keep their value). The item sets the buffer trim r33 for its
/// measurements; the chip's own word, the efuse word the init writes to r33, is read first and written back at its end,
/// also when it stops with an error, so the zero codes measured afterwards fit the chip's own state. It is read from
/// the efuse because nothing else holds it: the chip answers a read of r33 with a status pattern, and the shadows of a
/// running OOS (`seq::State::handover`) never had it.
pub fn afe_zero(hw: &mut dyn CalHw, a: &mut Afe, old: [i32; 20]) -> Result<[i32; 20], String> {
    let word = a.read_efuse(&mut CalBus(hw), crate::dho::afe::EFUSE_BUF);
    let z = afe_zero_passes(hw, a, old);
    run(hw, a, |a, o| a.buf_word(o, word));
    z
}

fn afe_zero_passes(hw: &mut dyn CalHw, a: &mut Afe, old: [i32; 20]) -> Result<[i32; 20], String> {
    let ch = a.ch;
    let mut z = old;
    run(hw, a, |a, o| {
        a.dac_enable(o, false);
        o.push(Op::Gear { ch, gear: 0 });
        a.cz_buf(o, 8, 8);
    });
    for cfg in ZERO_CONFIGS {
        if hw.cancelled() {
            return Err("cancelled".into());
        }
        run(hw, a, |a, o| a.set_tuple(o, cfg));
        hw.sleep_ms(1000);
        match a.input_mode() {
            0x4000 => {
                // VGA 25 (r29[9:8] = 0) fills z0..z6, VGA 2.5 fills z7..z13
                let base = if a.reg(0x29) >> 8 & 3 == 0 { 0 } else { 7 };
                let sel = base == 0;
                let (s, m) = zero_first(hw, a, 0x4000);
                (z[base], z[base + 1]) = (s, m);
                // VGA: the inverting first stage first, then the VGA trim
                let (s1, m1) = zero_first(hw, a, 0);
                (z[14], z[15]) = (s1, m1);
                run(hw, a, |a, o| {
                    a.cz_mode(o);
                    a.vga_output(o, sel);
                });
                let x = search(hw, a, 224, 112, 8, &mut |a, o, x| a.cz_vga(o, vga_code(x), sel), 1);
                z[base + 2] = vga_code(x);
                zero_comparator(hw, a);
                (z[base + 3], z[base + 4]) = zero_pn(hw, a, false);
                (z[base + 5], z[base + 6]) = zero_pn(hw, a, true);
            }
            0 => {
                (z[14], z[15]) = zero_first(hw, a, 0);
                zero_comparator(hw, a);
                (z[16], z[17]) = zero_pn(hw, a, false);
                (z[18], z[19]) = zero_pn(hw, a, true);
            }
            m => return Err(format!("CH{}: unexpected input mode {:#x}", ch + 1, m)),
        }
        hw.sleep_ms(1000);
    }
    run(hw, a, |a, o| {
        o.push(Op::Gear { ch, gear: 1 });
        a.dac_enable(o, true);
    });
    Ok(z)
}

/// ADC targets of the vertical calibration: +-3 divisions of 7500 codes around 32768, centre 32752.
pub const ADC_HI: f64 = 55268.0;
pub const ADC_LO: f64 = 10268.0;
pub const ADC_ZERO: f64 = 32752.0;

fn mean_stable(hw: &mut dyn CalHw, ch: usize) -> Option<f64> {
    // two consecutive means within 100 codes, 5 ms apart
    let mut prev = hw.adc_mean(ch)?;
    for _ in 0..10 {
        hw.sleep_ms(5);
        let m = hw.adc_mean(ch)?;
        if (m - prev).abs() <= 100.0 {
            return Some(m);
        }
        prev = m;
    }
    Some(prev)
}

/// The DAC code in 20000..40000 where the channel's ADC mean is within 16 codes of `target`
/// (bisection, 18 steps). Returns (code, mean).
pub fn dac_for(hw: &mut dyn CalHw, a: &mut Afe, target: f64) -> Option<(i32, f64)> {
    let ch = a.ch;
    let at = |hw: &mut dyn CalHw, a: &mut Afe, c: i32| -> Option<f64> {
        run(hw, a, |a, o| a.set_dac(o, c));
        // 5 ms is too short: on the unit the offset DAC still moved after 5 ms (2026-11-03): 30 ms
        hw.sleep_ms(30);
        mean_stable(hw, ch)
    };
    let (mut lo, mut hi) = (20000, 40000);
    let (flo, fhi) = (at(hw, a, lo)? - target, at(hw, a, hi)? - target);
    if flo.signum() == fhi.signum() {
        // the target is outside the window: the closer end
        return Some(if flo.abs() < fhi.abs() { (lo, flo + target) } else { (hi, fhi + target) });
    }
    let mut best = (lo, flo + target);
    for _ in 0..18 {
        let mid = (lo + hi) / 2;
        let f = at(hw, a, mid)? - target;
        best = (mid, f + target);
        if f.abs() <= 16.0 || hi - lo <= 1 {
            break;
        }
        if f.signum() == flo.signum() {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Some(best)
}

/// One gain configuration of the vertical calibration (self-cal.md 2.2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Entry {
    /// IG, VGA, ATT, SGA, SGAR, MUX, MUXR
    pub g: [i32; 7],
    /// measured scale, nV/div
    pub scale: f64,
    /// offset-DAC code that puts the trace at ADC 32752
    pub zero: i32,
}

/// Measures one configuration: (scale, zero) from the two DAC codes for +-3 divisions; IG 0 paths verify the zero
/// within 32448..33088 (up to 20 rounds, the last result is kept).
pub fn vertical_entry(
    hw: &mut dyn CalHw,
    a: &mut Afe,
    cal: &Cal,
    g: [i32; 7],
    zero_trims: &[i32; 20],
) -> Option<Entry> {
    vertical_entry_timed(hw, a, cal, g, zero_trims).map(|(e, _)| e)
}

/// `vertical_entry` with the time of each stage and the count of ADC reads.
pub fn vertical_entry_timed(
    hw: &mut dyn CalHw,
    a: &mut Afe,
    cal: &Cal,
    g: [i32; 7],
    zero_trims: &[i32; 20],
) -> Option<(Entry, EntryStats)> {
    let hw = &mut Counting { hw, reads: 0 };
    let mut st = EntryStats::default();
    let ch = a.ch;
    // the configuration exactly as normal operation sets it (incl. the bandwidth trims of the path) [A: with
    // the trims of the channel's current scale the unit showed up to 0.03 div of zero error]
    let t = hw.now_ms();
    run(hw, a, |a, o| a.set_config(o, cal, g, zero_trims));
    hw.sleep_ms(1000);
    st.settle_ms = hw.now_ms() - t;
    let lsb = cal.lsb(ch, g[0] as usize);
    let mut last = None;
    let debug = std::env::var("OOS_CAL_DEBUG").is_ok();
    for _ in 0..20 {
        st.rounds += 1;
        let t = hw.now_ms();
        let hi = dac_for(hw, a, ADC_HI);
        let t1 = hw.now_ms();
        let lo = dac_for(hw, a, ADC_LO);
        st.hi_ms += t1 - t;
        st.lo_ms += hw.now_ms() - t1;
        if debug {
            eprintln!("selfcal {:?}: hi {:?} lo {:?}", g, hi, lo);
        }
        let ((c_hi, a_hi), (c_lo, a_lo)) = (hi?, lo?);
        if (a_hi - a_lo).abs() < 1.0 {
            return None;
        }
        let cpd = (c_hi - c_lo) as f64 / ((a_hi - a_lo) / crate::dho::readout::CODES_PER_DIV);
        let scale = (lsb * cpd).abs() * 1e9;
        let mut zero = c_hi - ((a_hi - ADC_ZERO) * (c_hi - c_lo) as f64 / (a_hi - a_lo)).trunc() as i32;
        // refine the zero on every path: the line through the
        // +-3 division points missed the centre by up to 0.06 div on the inverting paths of the unit (2026-11-03)
        let slope = (a_hi - a_lo) / (c_hi - c_lo) as f64;
        let mut ok = false;
        let t = hw.now_ms();
        for _ in 0..4 {
            run(hw, a, |a, o| a.set_dac(o, zero));
            hw.sleep_ms(300);
            let m = mean_stable(hw, ch)?;
            if debug {
                eprintln!("selfcal {:?}: zero {} -> ADC {:.1}", g, zero, m);
            }
            // within 8 codes, or within 0.6 DAC steps where one step moves the ADC by more than that
            if (m - ADC_ZERO).abs() <= (0.6 * slope.abs()).max(8.0) || slope.abs() < 1e-6 {
                ok = true;
                break;
            }
            zero -= ((m - ADC_ZERO) / slope).round() as i32;
        }
        st.zero_ms += hw.now_ms() - t;
        last = Some(Entry { g, scale, zero });
        if ok {
            break;
        }
    }
    st.reads = hw.reads;
    last.map(|e| (e, st))
}

/// The waits of a vertical entry: after the configuration, after a DAC write, after a zero refinement step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Waits {
    pub config_ms: u32,
    pub dac_ms: u32,
    pub zero_ms: u32,
    /// the time constant of the offset DAC's step (ms; 0: the fixed waits above): after a step of n codes the entry
    /// waits tau * ln(n / 0.1), at least `dac_ms` (`zero_ms` in the zero refinement), at most 400 ms. The IG 0 paths
    /// settle with about 12-14 ms, IG 1..3 within a few ms (verified on the unit, DHO924S CH1, 2026-12-17)
    pub tau_ms: f64,
    /// the same for the IG 1..3 paths
    pub tau1_ms: f64,
    /// the wait after a bandwidth switch when the four passes of a configuration are measured in one visit
    /// (`run_all_visit`; the wait after the configuration itself is `config_ms`)
    pub bw_ms: u32,
}

impl Waits {
    /// The waits of `vertical_entry`.
    pub const TODAY: Waits =
        Waits { config_ms: 1000, dac_ms: 30, zero_ms: 300, tau_ms: 0.0, tau1_ms: 0.0, bw_ms: 1000 };

    /// The wait after a DAC step from code `from` to `to` on a path of input gain `ig`, at least `min` ms.
    pub fn after_step(&self, ig: i32, from: i32, to: i32, min: u32) -> u32 {
        let tau = if ig == 0 { self.tau_ms } else { self.tau1_ms };
        if tau <= 0.0 || to == from {
            return min;
        }
        let n = (to - from).abs() as f64;
        (tau * (n / 0.1).ln()).clamp(min as f64, 400.0).ceil() as u32
    }
}

/// What a configuration's line is expected to be: the DAC code for ADC 32752 and the ADC codes per DAC code (signed).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Guess {
    pub zero: i32,
    pub slope: f64,
}

/// ADC means outside this range are taken as clipped.
const UNCLIPPED: std::ops::RangeInclusive<f64> = 1000.0..=64535.0;
/// The DAC window of the searches.
const WINDOW: (i32, i32) = (20000, 40000);

fn clipped(m: f64) -> bool {
    !UNCLIPPED.contains(&m)
}

/// The guess of configuration `g` from a table of entries: its zero code, and its slope from the scale and the LSB of
/// its input-gain path, against the sign of `lsb`: the ADC code falls with the DAC code where the LSB is positive (the
/// IG 0 paths) and rises where it is negative (verified on the unit, DHO924S CH1, 2026-12-17).
pub fn guess_from_table(table: &[Entry], g: [i32; 7], lsb: f64) -> Option<Guess> {
    let e = table.iter().find(|e| e.g == g)?;
    if e.scale <= 0.0 || lsb == 0.0 {
        return None;
    }
    let cpd = e.scale / (lsb.abs() * 1e9);
    Some(Guess { zero: e.zero, slope: -crate::dho::readout::CODES_PER_DIV / cpd * lsb.signum() })
}

/// Least-squares line (slope, ADC at DAC 0) through the points that are not clipped; `None` without two such points at
/// different codes.
pub fn line_fit(points: &[(i32, f64)]) -> Option<(f64, f64)> {
    let p: Vec<(f64, f64)> = points.iter().filter(|(_, m)| !clipped(*m)).map(|&(c, m)| (c as f64, m)).collect();
    if p.len() < 2 {
        return None;
    }
    let n = p.len() as f64;
    let (mx, my) = (p.iter().map(|q| q.0).sum::<f64>() / n, p.iter().map(|q| q.1).sum::<f64>() / n);
    let sxx: f64 = p.iter().map(|q| (q.0 - mx).powi(2)).sum();
    if sxx == 0.0 {
        return None;
    }
    let slope = p.iter().map(|q| (q.0 - mx) * (q.1 - my)).sum::<f64>() / sxx;
    Some((slope, my - slope * mx))
}

/// `vertical_entry` that predicts the DAC codes from a line through two reads (started from `guess` when there is one)
/// instead of bisecting, with the waits `w`; where a check fails it measures the old way (`fell_back`).
pub fn vertical_entry_fast(
    hw: &mut dyn CalHw,
    a: &mut Afe,
    cal: &Cal,
    g: [i32; 7],
    zero_trims: &[i32; 20],
    guess: Option<Guess>,
    w: &Waits,
) -> Option<(Entry, EntryStats)> {
    let mut st = EntryStats { rounds: 1, ..EntryStats::default() };
    let got = {
        let hw = &mut Counting { hw: &mut *hw, reads: 0 };
        let r = fast_try(hw, a, cal, g, zero_trims, guess, w, &mut st);
        st.reads = hw.reads;
        r
    };
    let why = match got {
        Ok(e) => return Some((e, st)),
        Err(why) => why,
    };
    let (e, old) = vertical_entry_timed(hw, a, cal, g, zero_trims)?;
    st.fell_back = true;
    st.why = Some(why);
    st.settle_ms += old.settle_ms;
    st.hi_ms += old.hi_ms;
    st.lo_ms += old.lo_ms;
    st.zero_ms += old.zero_ms;
    st.reads += old.reads;
    st.rounds += old.rounds;
    Some((e, st))
}

/// The fast entry; the check it failed, where one fails.
fn fast_try(
    hw: &mut dyn CalHw,
    a: &mut Afe,
    cal: &Cal,
    g: [i32; 7],
    zero_trims: &[i32; 20],
    guess: Option<Guess>,
    w: &Waits,
    st: &mut EntryStats,
) -> Result<Entry, &'static str> {
    let ch = a.ch;
    let t = hw.now_ms();
    run(hw, a, |a, o| a.set_config(o, cal, g, zero_trims));
    hw.sleep_ms(w.config_ms);
    st.settle_ms = hw.now_ms() - t;
    let inside = |c: i32| c.clamp(WINDOW.0, WINDOW.1);
    let t = hw.now_ms();
    // which way the ADC moves with the DAC code: the guess's, else against the sign of the path's LSB (as
    // `guess_from_table`, verified on the unit)
    let sign = match guess {
        Some(gs) if gs.slope != 0.0 => gs.slope.signum(),
        _ => -cal.lsb(ch, g[0] as usize).signum(),
    };
    let mut pts = Vec::new();
    two_points(hw, a, w, g[0], guess, if sign == 0.0 { 1.0 } else { sign }, &mut pts)
        .ok_or("no two reads on the line")?;
    let (slope, b) = line_fit(&pts).ok_or("no line")?;
    if slope.abs() < 1e-6 {
        return Err("flat line");
    }
    let tol = (0.6 * slope.abs()).max(16.0);
    // the code for `target`: a read already near it, else the line's code, read, with up to three corrections; a code
    // at a window end stands for the closer end (as `dac_for`)
    let hit = |hw: &mut dyn CalHw, a: &mut Afe, pts: &mut Vec<(i32, f64)>, target: f64| -> Option<(i32, f64)> {
        let near = pts
            .iter()
            .filter(|p| (p.1 - target).abs() <= tol)
            .min_by(|x, y| (x.1 - target).abs().total_cmp(&(y.1 - target).abs()));
        if let Some(&p) = near {
            return Some(p);
        }
        let mut c = inside(((target - b) / slope).round() as i32);
        let mut m = probe(hw, a, w, g[0], pts, c)?;
        for _ in 0..3 {
            if (m - target).abs() <= tol || ((c == WINDOW.0 || c == WINDOW.1) && !clipped(m)) {
                return Some((c, m));
            }
            c = inside(c - ((m - target) / slope).round() as i32);
            m = probe(hw, a, w, g[0], pts, c)?;
        }
        ((m - target).abs() <= tol).then_some((c, m))
    };
    let (c_hi, a_hi) = hit(hw, a, &mut pts, ADC_HI).ok_or("ADC 55268 not reached")?;
    let t1 = hw.now_ms();
    st.hi_ms = t1 - t;
    let (c_lo, a_lo) = hit(hw, a, &mut pts, ADC_LO).ok_or("ADC 10268 not reached")?;
    st.lo_ms = hw.now_ms() - t1;
    if c_hi == c_lo || (a_hi - a_lo).abs() < 1.0 {
        return Err("the two targets at one code");
    }
    // the two final reads must lie on the line the probes gave
    let s2 = (a_hi - a_lo) / (c_hi - c_lo) as f64;
    if (s2 / slope - 1.0).abs() > 0.05 {
        return Err("the targets off the probes' line");
    }
    let scale = scale_of(cal, ch, g, (c_hi, a_hi), (c_lo, a_lo));
    let zero = c_hi - ((a_hi - ADC_ZERO) * (c_hi - c_lo) as f64 / (a_hi - a_lo)).trunc() as i32;
    let t = hw.now_ms();
    let zero = zero_steps(hw, a, w, g[0], s2, zero)?;
    st.zero_ms = hw.now_ms() - t;
    st.codes = Some((c_hi, c_lo));
    Ok(Entry { g, scale, zero })
}

/// The zero code from `zero` on, `s2` ADC codes per DAC code: up to 4 steps as `vertical_entry` (one noisy read, ~0.3
/// codes on the unit, can send a right zero one code off), each a step, a wait and a read.
fn zero_steps(
    hw: &mut dyn CalHw,
    a: &mut Afe,
    w: &Waits,
    ig: i32,
    s2: f64,
    mut zero: i32,
) -> Result<i32, &'static str> {
    for _ in 0..4 {
        let from = a.reg(0x28) as i32;
        run(hw, a, |a, o| a.set_dac(o, zero));
        hw.sleep_ms(w.after_step(ig, from, zero, w.zero_ms));
        let m = mean_stable(hw, a.ch).ok_or("no ADC read")?;
        if zero_ok(m, s2) {
            return Ok(zero);
        }
        zero -= ((m - ADC_ZERO) / s2).round() as i32;
    }
    Err("zero not reached in 4 steps")
}

/// A read at a zero code within max(0.6 |s2|, 8) ADC codes of 32752.
fn zero_ok(m: f64, s2: f64) -> bool {
    (m - ADC_ZERO).abs() <= (0.6 * s2.abs()).max(8.0)
}

/// The scale (nV per ADC code) of configuration `g` from its reads (code, mean) at the two targets.
fn scale_of(cal: &Cal, ch: usize, g: [i32; 7], hi: (i32, f64), lo: (i32, f64)) -> f64 {
    let cpd = (hi.0 - lo.0) as f64 / ((hi.1 - lo.1) / crate::dho::readout::CODES_PER_DIV);
    (cal.lsb(ch, g[0] as usize) * cpd).abs() * 1e9
}

/// The codes a pass read at, for the next pass of the same configuration: its zero and its two targets.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Before {
    pub zero: i32,
    pub hi: i32,
    pub lo: i32,
}

/// How far the short path's reads may be from their targets (ADC codes, 0.06 divisions; prototype): the scale is
/// taken from the means read, and the paths are straight within 13..53 codes over the DAC window (phase-1 curves,
/// verified on the unit, DHO924S CH1, 2026-12-17). Between the passes the filter moves the gain by about 0.15 % and the
/// zero by 3..7 DAC codes (verified on the unit, 2026-12-18): 26..35 ADC codes at the targets, more than the 16 of
/// the predicting entry.
const SHORT_BAND: f64 = 450.0;

/// The passes of a visit (0-based) that take the short path: the filters of block groups 1 and 2 settle within 45 ms
/// after the switch, the one of group 3 only after 67..342 ms (bwsettle, verified on the unit, DHO924S CH1,
/// 2026-12-18), longer than the bandwidth wait: pass 4 keeps the predicting entry.
const SHORT_PASSES: [usize; 2] = [1, 2];

/// The short path of a pass after the first in a visit (prototype): the configuration is set and only the filter
/// changed; after `w.config_ms` (the bandwidth wait) it reads at the three codes of the pass before, the one the DAC
/// holds first (no step), and takes the scale from the two target reads, when each read is within `SHORT_BAND` of
/// its target. The zero: the code of the pass before where its read is within the predicting entry's tolerance, else
/// the one the line through that read gives; on the IG 0 paths that one is confirmed with a step and a read as the
/// predicting entry's zero (without it 3 of 152 zeros were 2 codes off, verified on the unit, DHO924S CH1,
/// 2026-12-19). Its stats: `settle_ms` the bandwidth wait, `hi_ms` the three reads, `zero_ms` the confirmation.
/// `Err`: the check that failed, and the reads made.
pub fn vertical_entry_short(
    hw: &mut dyn CalHw,
    a: &mut Afe,
    cal: &Cal,
    g: [i32; 7],
    before: Before,
    w: &Waits,
) -> Result<(Entry, EntryStats), (&'static str, usize)> {
    let mut st = EntryStats { rounds: 1, ..EntryStats::default() };
    let hw = &mut Counting { hw: &mut *hw, reads: 0 };
    let r = short_try(hw, a, cal, g, before, w, &mut st);
    st.reads = hw.reads;
    match r {
        Ok(e) => {
            st.codes = Some((before.hi, before.lo));
            Ok((e, st))
        }
        Err(why) => Err((why, st.reads)),
    }
}

fn short_try(
    hw: &mut dyn CalHw,
    a: &mut Afe,
    cal: &Cal,
    g: [i32; 7],
    b: Before,
    w: &Waits,
    st: &mut EntryStats,
) -> Result<Entry, &'static str> {
    let t = hw.now_ms();
    hw.sleep_ms(w.config_ms);
    let t1 = hw.now_ms();
    st.settle_ms = t1 - t;
    let codes = [b.zero, b.hi, b.lo];
    let now = a.reg(0x28) as i32;
    let first = (0..3).min_by_key(|&i| (codes[i] - now).abs()).unwrap_or(0);
    let mut m = [0.0; 3];
    for i in std::iter::once(first).chain((0..3).filter(|&i| i != first)) {
        if a.reg(0x28) as i32 != codes[i] {
            let from = a.reg(0x28) as i32;
            run(hw, a, |a, o| a.set_dac(o, codes[i]));
            hw.sleep_ms(w.after_step(g[0], from, codes[i], w.dac_ms));
        }
        m[i] = mean_stable(hw, a.ch).ok_or("no ADC read")?;
    }
    let t = hw.now_ms();
    st.hi_ms = t - t1;
    let ([a_z, a_hi, a_lo], [z, c_hi, c_lo]) = (m, codes);
    let off = |m: f64, target: f64| (m - target).abs() > SHORT_BAND;
    if c_hi == c_lo || off(a_hi, ADC_HI) || off(a_lo, ADC_LO) || off(a_z, ADC_ZERO) {
        return Err("a read off its target");
    }
    let s2 = (a_hi - a_lo) / (c_hi - c_lo) as f64;
    let scale = scale_of(cal, a.ch, g, (c_hi, a_hi), (c_lo, a_lo));
    let zero = match z - ((a_z - ADC_ZERO) / s2).round() as i32 {
        _ if zero_ok(a_z, s2) => z,
        zero if g[0] == 0 => zero_steps(hw, a, w, g[0], s2, zero)?,
        zero => zero,
    };
    st.zero_ms = hw.now_ms() - t;
    Ok(Entry { g, scale, zero })
}

/// Sets the offset DAC to `c`, waits, reads the stable mean and keeps the point.
fn probe(hw: &mut dyn CalHw, a: &mut Afe, w: &Waits, ig: i32, pts: &mut Vec<(i32, f64)>, c: i32) -> Option<f64> {
    let (ch, from) = (a.ch, a.reg(0x28) as i32);
    run(hw, a, |a, o| a.set_dac(o, c));
    hw.sleep_ms(w.after_step(ig, from, c, w.dac_ms));
    let m = mean_stable(hw, ch)?;
    pts.push((c, m));
    Some(m)
}

/// Reads until two points at different codes are not clipped: first at the guess's codes for the two targets (else
/// at 30000); while every read clips, between the closest reads on opposite rails, else at the window end where the
/// ADC moves to the other rail (`sign`: how the ADC moves with the code; turned once); from one point
/// that is not clipped, a step of 200 codes toward the middle of the ADC range, halved after a read that clipped.
fn two_points(
    hw: &mut dyn CalHw,
    a: &mut Afe,
    w: &Waits,
    ig: i32,
    guess: Option<Guess>,
    mut sign: f64,
    pts: &mut Vec<(i32, f64)>,
) -> Option<()> {
    let inside = |c: i32| c.clamp(WINDOW.0, WINDOW.1);
    let low = |m: f64| m < *UNCLIPPED.start();
    match guess {
        Some(gs) if gs.slope.abs() > 1e-6 => {
            let at = |target: f64| inside(gs.zero + ((target - ADC_ZERO) / gs.slope).round() as i32);
            let (p, q) = (at(ADC_HI), at(ADC_LO));
            probe(hw, a, w, ig, pts, p)?;
            if q != p {
                probe(hw, a, w, ig, pts, q)?;
            }
        }
        _ => {
            probe(hw, a, w, ig, pts, 30000)?;
        }
    }
    let (mut step, mut turned) = (200, false);
    for _ in 0..20 {
        let fine: Vec<(i32, f64)> = pts.iter().filter(|p| !clipped(p.1)).copied().collect();
        if fine.iter().any(|p| p.0 != fine[0].0) {
            return Some(());
        }
        let next = if let Some(&(c0, m0)) = fine.last() {
            if pts.last().is_some_and(|p| clipped(p.1)) {
                step /= 2;
            }
            if step < 1 {
                return None;
            }
            let dir = if m0 < ADC_ZERO { sign } else { -sign } as i32;
            let c = inside(c0 + dir * step);
            if c == c0 {
                inside(c0 - dir * step)
            } else {
                c
            }
        } else {
            let pair = pts
                .iter()
                .flat_map(|x| pts.iter().map(move |y| (x, y)))
                .filter(|(x, y)| low(x.1) && !low(y.1))
                .min_by_key(|(x, y)| (x.0 - y.0).abs());
            if let Some((x, y)) = pair {
                if (x.0 - y.0).abs() <= 1 {
                    return None;
                }
                (x.0 + y.0) / 2
            } else {
                // one rail only: the ADC reaches the other one where the code moves with `sign` off the low rail
                let dir = if low(pts[0].1) { sign } else { -sign };
                let (far, edge) = if dir > 0.0 {
                    (pts.iter().map(|p| p.0).max()?, WINDOW.1)
                } else {
                    (pts.iter().map(|p| p.0).min()?, WINDOW.0)
                };
                if far == edge {
                    if turned {
                        return None;
                    }
                    (sign, turned) = (-sign, true);
                    continue;
                }
                edge
            }
        };
        probe(hw, a, w, ig, pts, next)?;
    }
    None
}

/// What a bandwidth switch does to configuration `g` (prototype measurement for `run_all_visit`): set at the first
/// pass's filter and `guess`'s zero code for 1 s, then each other pass's filter in turn, as a visit switches them;
/// after each switch (ms after it, mean) for `ms` ms.
pub fn record_bw_settle(
    hw: &mut dyn CalHw,
    a: &mut Afe,
    cal: &Cal,
    g: [i32; 7],
    zero_trims: &[i32; 20],
    guess: Guess,
    ms: f64,
) -> Option<Vec<Vec<(f64, f64)>>> {
    let ch = a.ch;
    run(hw, a, |a, o| a.hz_filter(o, crate::dho::afe::filter(PASS_BW[0], 0)));
    run(hw, a, |a, o| a.set_config(o, cal, g, zero_trims));
    run(hw, a, |a, o| a.set_dac(o, guess.zero));
    hw.sleep_ms(1000);
    let mut out = Vec::new();
    for &bw in &PASS_BW[1..] {
        let t = hw.now_ms();
        run(hw, a, |a, o| a.hz_filter(o, crate::dho::afe::filter(bw, 0)));
        let mut v = Vec::new();
        for _ in 0..1000 {
            let m = hw.adc_mean(ch)?;
            let at = hw.now_ms() - t;
            v.push((at, m));
            if at >= ms {
                break;
            }
        }
        out.push(v);
    }
    Some(out)
}

/// The delays after a DAC step at which `record_curve` reads once (ms).
pub const CURVE_DELAYS: [u32; 7] = [0, 5, 10, 20, 30, 50, 100];

/// What one configuration's path does on the unit (prototype measurement of the self-cal speed-up).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Curve {
    /// the stable mean every 500 codes of the DAC window
    pub stat: Vec<(i32, f64)>,
    /// (ms after the configuration was set, mean) at the table's zero code, for 2 s after switching from another one
    pub settle: Vec<(f64, f64)>,
    /// the DAC step of `delays`: from the code for ADC 10268 to the code for ADC 55268, as the search makes it
    pub step: (i32, i32),
    /// (delay, one mean read that long after the step), each delay its own step from the same start
    pub delays: Vec<(u32, f64)>,
    /// mean and standard deviation of 20 reads at the zero code
    pub noise: (f64, f64),
}

/// Records configuration `g`'s curve (`Curve`), switching to it from configuration `from`; `guess` (from the table)
/// gives the zero code and the step.
pub fn record_curve(
    hw: &mut dyn CalHw,
    a: &mut Afe,
    cal: &Cal,
    g: [i32; 7],
    zero_trims: &[i32; 20],
    from: [i32; 7],
    guess: Guess,
) -> Option<Curve> {
    let ch = a.ch;
    let mut c = Curve::default();
    let inside = |x: i32| x.clamp(WINDOW.0, WINDOW.1);
    // settle: from the other configuration, at this one's zero code
    run(hw, a, |a, o| a.set_config(o, cal, from, zero_trims));
    run(hw, a, |a, o| a.set_dac(o, guess.zero));
    hw.sleep_ms(1000);
    let t = hw.now_ms();
    run(hw, a, |a, o| a.set_config(o, cal, g, zero_trims));
    for _ in 0..400 {
        let m = hw.adc_mean(ch)?;
        let at = hw.now_ms() - t;
        c.settle.push((at, m));
        if at >= 2000.0 {
            break;
        }
    }
    for code in (WINDOW.0..=WINDOW.1).step_by(500) {
        run(hw, a, |a, o| a.set_dac(o, code));
        hw.sleep_ms(30);
        c.stat.push((code, mean_stable(hw, ch)?));
    }
    let at = |target: f64| inside(guess.zero + ((target - ADC_ZERO) / guess.slope).round() as i32);
    c.step = if guess.slope.abs() > 1e-6 { (at(ADC_LO), at(ADC_HI)) } else { (guess.zero - 1500, guess.zero + 1500) };
    for d in CURVE_DELAYS {
        run(hw, a, |a, o| a.set_dac(o, c.step.0));
        hw.sleep_ms(300);
        mean_stable(hw, ch)?;
        run(hw, a, |a, o| a.set_dac(o, c.step.1));
        hw.sleep_ms(d);
        c.delays.push((d, hw.adc_mean(ch)?));
    }
    run(hw, a, |a, o| a.set_dac(o, guess.zero));
    hw.sleep_ms(300);
    let n: Vec<f64> = (0..20).map(|_| hw.adc_mean(ch)).collect::<Option<_>>()?;
    let mean = n.iter().sum::<f64>() / 20.0;
    c.noise = (mean, (n.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / 19.0).sqrt());
    Some(c)
}

/// Every row takes the configuration with the smallest measured scale above the row's key; digital
/// gain = scale / key, zero = its DAC code. Rows without a candidate keep their record.
pub fn rebuild_scales(block: &mut [Rec], keys: &[i64], entries: &[Entry]) {
    for (i, r) in block.iter_mut().enumerate() {
        let k = keys[i] as f64;
        let Some(e) = entries.iter().filter(|e| e.scale > k).min_by(|a, b| a.scale.total_cmp(&b.scale)) else {
            continue;
        };
        r.key = keys[i];
        r.g[..7].copy_from_slice(&e.g);
        r.gain = e.scale / k;
        r.zero = e.zero;
    }
}

/// The configurations of a block as the factory table left them (tuple, scale = gain x key, zero), sorted by scale:
/// OOS takes the gain tuples from the unit's own file instead of shipping the vendor table.
pub fn entries_of(block: &[Rec]) -> Vec<Entry> {
    let mut v: Vec<Entry> = Vec::new();
    for r in block {
        let g: [i32; 7] = std::array::from_fn(|i| r.g[i]);
        if r.key == 0 || v.iter().any(|e| e.g == g) {
            continue;
        }
        v.push(Entry { g, scale: r.gain * r.key as f64, zero: r.zero });
    }
    v.sort_by(|a, b| a.scale.total_cmp(&b.scale));
    v
}

/// The 56-byte record layout of cal_vertical.hex.
pub fn rec_bytes(r: &Rec) -> [u8; 56] {
    let mut b = [0u8; 56];
    b[0..8].copy_from_slice(&r.key.to_le_bytes());
    for (k, g) in r.g.iter().enumerate() {
        b[8 + 4 * k..12 + 4 * k].copy_from_slice(&g.to_le_bytes());
    }
    b[40..48].copy_from_slice(&r.gain.to_le_bytes());
    b[48..52].copy_from_slice(&r.zero.to_le_bytes());
    b[52..56].copy_from_slice(&r.last.to_le_bytes());
    b
}

/// Replace complete cal_vertical blocks in a payload of whole groups. Keep each record's tail and skip absent groups
/// (the file's last group stands in for them, `afe::Cal::rec`).
pub fn vertical_payload(base: &[u8], blocks: &[(usize, usize, Vec<Rec>)]) -> Result<Vec<u8>, String> {
    const ROWS: usize = 801;
    const CHANNELS: usize = 4;
    let stride = crate::dho::afe::vertical_stride(base.len());
    let block_bytes = ROWS * stride;
    let group_bytes = CHANNELS * block_bytes;
    if base.is_empty() || !base.len().is_multiple_of(group_bytes) {
        return Err(format!("cal_vertical.hex: expected whole block groups, got {} payload bytes", base.len()));
    }
    let groups = base.len() / group_bytes;
    for (var, ch, recs) in blocks {
        if *var >= PASS_BW.len() || *ch >= CHANNELS {
            return Err(format!("cal_vertical.hex: invalid block group {var}, channel index {ch}"));
        }
        if recs.len() != ROWS {
            return Err(format!(
                "cal_vertical.hex: group {var}, CH{}: expected {ROWS} records, got {}",
                ch + 1,
                recs.len()
            ));
        }
    }
    let mut p = base.to_vec();
    for (var, ch, recs) in blocks {
        if *var >= groups {
            continue;
        }
        // The indices are bounded above, and the complete group lies inside the payload.
        let start = (var * CHANNELS + ch) * block_bytes;
        for (dst, r) in p[start..start + block_bytes].chunks_exact_mut(stride).zip(recs) {
            let bytes = rec_bytes(r);
            dst[..bytes.len()].copy_from_slice(&bytes);
        }
    }
    Ok(p)
}

/// cal_afe_zero payload (4 x 20 s32) with channel `ch` replaced.
pub fn zero_payload(base: &[u8], ch: usize, z: &[i32; 20]) -> Vec<u8> {
    let mut p = base.to_vec();
    for (k, v) in z.iter().enumerate() {
        let o = (ch * 20 + k) * 4;
        p[o..o + 4].copy_from_slice(&v.to_le_bytes());
    }
    p
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn incomplete_vertical_block_leaves_all_calibration_files_intact() {
        use crate::dho::calfile;
        use std::{collections::BTreeMap, fs, os::unix::fs::DirBuilderExt, path::PathBuf};

        struct TestDir(PathBuf);

        impl Drop for TestDir {
            fn drop(&mut self) {
                let _ = fs::remove_dir_all(&self.0);
            }
        }

        let path = std::env::temp_dir().join(format!("oos-selfcal-reject-{}", std::process::id()));
        fs::DirBuilder::new().mode(0o700).create(&path).unwrap();
        let dir = TestDir(path);
        for name in calfile::SET_FILES {
            fs::write(dir.0.join(name), crate::dho::madeup::file([0, 1, 2, 3], name)).unwrap();
        }
        let snapshot = || -> BTreeMap<_, _> {
            fs::read_dir(&dir.0)
                .unwrap()
                .map(|entry| {
                    let entry = entry.unwrap();
                    (entry.file_name(), fs::read(entry.path()).unwrap())
                })
                .collect()
        };
        let before = snapshot();
        let r = Rec { key: 5, g: [1; 8], gain: 2.0, zero: 3, last: 4 };
        let results = Results {
            adc: Some(crate::dho::adc::CalAdc::from_payload(vec![2; 0x738]).unwrap()),
            zero: vec![(0, [2; 20])],
            blocks: vec![(0, 1, vec![r; 800])],
            ..Results::default()
        };
        let path = dir.0.to_str().unwrap();
        let err = save_in(&results, path, path, calfile::Selected::Legacy).unwrap_err();
        assert_eq!(err, "cal_vertical.hex: group 0, CH2: expected 801 records, got 800");
        assert!(before == snapshot(), "a calibration file or sidecar changed");
    }

    /// The self-cal's results become one new set: the tables edited on the copies in use, the file the run did not
    /// make copied in; the flat files stay as they are.
    #[test]
    fn results_are_published_as_one_set() {
        use crate::dho::{calfile, madeup};
        use std::fs;
        let root = std::env::temp_dir().join(format!("oos-selfcal-set-{}", std::process::id()));
        let (oos, factory) = (root.join("oos"), root.join("factory"));
        fs::create_dir_all(&oos).unwrap();
        fs::create_dir_all(&factory).unwrap();
        for name in madeup::FILES {
            fs::write(factory.join(name), madeup::file([0, 1, 2, 3], name)).unwrap();
        }
        fs::write(oos.join("cal_afe_zero.hex"), madeup::file([1, 0, 2, 3], "cal_afe_zero.hex")).unwrap();
        let flat = fs::read(oos.join("cal_afe_zero.hex")).unwrap();
        let (o, f) = (oos.to_str().unwrap(), factory.to_str().unwrap());
        let base = madeup::afe_cal([0, 1, 2, 3]);
        let mut block: Vec<Rec> = base.block(1, 2);
        for r in &mut block {
            r.zero += 3;
        }
        let results = Results { zero: vec![(3, [7; 20])], blocks: vec![(1, 2, block.clone())], ..Results::default() };
        let p = save_in(&results, o, f, calfile::Selected::Legacy).unwrap();
        assert_eq!((p.set, p.new.clone()), (1, vec!["cal_afe_zero.hex", "cal_vertical.hex"]));
        assert_eq!(p.kept, vec![("cal_adc.hex", f.to_string())]);
        assert_eq!(calfile::selection(o).selected, calfile::Selected::Set(1));
        let read = |n: &str| calfile::current(n, o, f).unwrap();
        assert_eq!(read("cal_adc.hex").0, fs::read(factory.join("cal_adc.hex")).unwrap());
        // the zero table edited on OOS's flat copy, channel 4 only
        let zero = read("cal_afe_zero.hex").0;
        let want = zero_payload(calfile::parse(&flat).unwrap(), 3, &[7; 20]);
        assert_eq!((calfile::parse(&zero).unwrap(), read("cal_afe_zero.hex").1), (&want[..], p.dir.clone()));
        assert_eq!(fs::read(oos.join("cal_afe_zero.hex")).unwrap(), flat, "the flat file is never written");
        // the vertical table edited on the factory copy: the calibrated block new, every other block as it was
        let (cal, from) = crate::dho::afe::Cal::load_with(&calfile::own_dir(o), f).unwrap();
        assert!(from.contains(&("cal_vertical.hex".to_string(), p.dir.clone())));
        assert_eq!(cal.block(1, 2), block);
        assert_ne!(cal.block(1, 2), base.block(1, 2));
        for (var, ch) in [(0, 0), (1, 1), (1, 3), (3, 2)] {
            assert_eq!(cal.block(var, ch), base.block(var, ch), "group {var} CH{}", ch + 1);
        }
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn vertical_payload_rejects_bad_record_counts_even_in_absent_groups() {
        let base = vec![0; 4 * 801 * 56];
        let r = Rec { key: 5, g: [1; 8], gain: 2.0, zero: 3, last: 4 };
        for count in [0, 800, 802] {
            for var in [0, 3] {
                let err = vertical_payload(&base, &[(var, 1, vec![r; count])]).unwrap_err();
                assert!(err.contains(&format!("expected 801 records, got {count}")), "{err}");
            }
        }
    }

    #[test]
    fn vertical_payload_rejects_invalid_indices_and_partial_groups() {
        let base = vec![0; 16 * 801 * 56];
        let r = Rec { key: 5, g: [1; 8], gain: 2.0, zero: 3, last: 4 };
        for (var, ch) in [(0, 4), (4, 0), (usize::MAX, 0), (0, usize::MAX)] {
            let err = vertical_payload(&base, &[(var, ch, vec![r; 801])]).unwrap_err();
            assert!(err.contains("invalid block"), "{err}");
        }
        for len in [0, 4 * 801 * 64 - 1, 13 * 801 * 56, base.len() - 1] {
            let err = vertical_payload(&base[..len], &[(3, 0, vec![r; 801])]).unwrap_err();
            assert!(err.contains("expected whole block groups"), "{err}");
        }
    }

    #[test]
    fn vertical_payload_updates_only_the_selected_block_at_either_stride() {
        for (stride, groups) in [(56, 3), (64, 1)] {
            let block_bytes = 801 * stride;
            let base: Vec<u8> = (0..groups * 4 * block_bytes).map(|i| (i % 251) as u8).collect();
            let var = groups - 1;
            let recs: Vec<_> = (0..801).map(|key| Rec { key, g: [1; 8], gain: 2.0, zero: 3, last: 4 }).collect();
            let mut expected = base.clone();
            let start = (var * 4 + 2) * block_bytes;
            for (i, r) in recs.iter().enumerate() {
                let offset = start + i * stride;
                expected[offset..offset + 56].copy_from_slice(&rec_bytes(r));
            }
            let absent = vec![Rec { key: -1, ..recs[0] }; 801];
            assert!(vertical_payload(&base, &[(var, 2, recs), (3, 1, absent)]).unwrap() == expected);
        }
    }

    fn unit_cal() -> Option<(Cal, Vec<u8>)> {
        let dir = crate::dho::calfile::test_dir(true);
        let v = std::fs::read(format!("{}/cal_vertical.hex", dir)).ok()?;
        Some((Cal::load(&dir).ok()?, v))
    }

    /// A model of the AFE comparators and the ADC: every trim has a hidden threshold (the comparator reads 1 above
    /// it); the ADC mean is linear in the offset DAC code with a slope from the gain path.
    struct Model {
        regs: [u16; 0x40],
        last: u8,
        thr: std::collections::HashMap<u8, i32>,
        /// ADC = 32752 + slope * (dac - zero)
        slope: f64,
        zero: f64,
        writes: usize,
        /// `adc_mean` calls
        reads: usize,
        /// a bent path: adds bend * (dac - zero)^2 to the mean
        bend: f64,
        /// the fraction of the last DAC step the first read after a DAC write does not see yet
        lag: f64,
        prev_dac: f64,
        fresh: bool,
        /// a DAC that settles exponentially with this time constant (ms, 0: at once), on the model's clock
        tau: f64,
        /// the model's clock (ms): sleeps, and 10 ms per read (the measure unit)
        t: f64,
        /// the DAC code the path showed at the last DAC write, and when that was
        from_dac: f64,
        t_dac: f64,
        /// the first `zero_kicks` reads at the zero code are off by `kick` ADC codes (noise)
        zero_kicks: usize,
        kick: f64,
        /// every sleep (ms), and the Hz filter field of AFE reg 0x2e (the bandwidth) at every ADC read
        sleeps: Vec<u32>,
        filters: Vec<u16>,
        /// per pass (by the filter field of reg 0x2e): a factor on the slope and a shift of the zero (DAC codes)
        passes: [(f64, f64); 4],
        fields: Vec<u16>,
        /// the filter field of reg 0x2e at every write of the offset DAC (reg 0x28)
        dac_writes: Vec<u16>,
        /// every word written to r33, in order
        buf: Vec<u16>,
        /// the chip's efuse words by the word select r2b[6:4] (afe-spi.md init step 3); r33 starts at word 0x63's
        efuse: [u16; 8],
        /// `cancelled` answers true from this call on (0: never)
        cancel_from: usize,
        polls: usize,
    }

    impl Model {
        fn new(slope: f64, zero: f64) -> Model {
            let thr = [(0x23, 1500), (0x26, 600), (0x35, 70), (0x29, 70), (0x07, 40), (0x27, 180), (0x06, 30)]
                .into_iter()
                .collect();
            // distinct words, none of them 0 or the 0x88 the item sets: a read of the wrong word shows
            let efuse = [0x1101, 0x2202, 0x3303, 0x4404, 0x00a7, 0x0015, 0x6606, 0x7707];
            let mut regs = [0; 0x40];
            regs[0x33] = efuse[(crate::dho::afe::EFUSE_BUF as usize + 1) & 7];
            Model {
                regs,
                last: 0,
                thr,
                slope,
                zero,
                writes: 0,
                reads: 0,
                bend: 0.0,
                lag: 0.0,
                prev_dac: 0.0,
                fresh: false,
                tau: 0.0,
                t: 0.0,
                from_dac: 0.0,
                t_dac: 0.0,
                zero_kicks: 0,
                kick: 0.0,
                sleeps: Vec::new(),
                filters: Vec::new(),
                passes: [(1.0, 0.0); 4],
                fields: pass_filters(),
                dac_writes: Vec::new(),
                buf: Vec::new(),
                efuse,
                cancel_from: 0,
                polls: 0,
            }
        }
        /// The word the chip had at power-on in r33 (init step 4: `0x33 <- e63`).
        fn power_on_buf(&self) -> u16 {
            self.efuse[(crate::dho::afe::EFUSE_BUF as usize + 1) & 7]
        }

        /// The DAC code the path shows now: the code written, reached exponentially with `tau`.
        fn dac_now(&self) -> f64 {
            let to = self.regs[0x28] as f64;
            if self.tau <= 0.0 {
                return to;
            }
            to + (self.from_dac - to) * (-(self.t - self.t_dac) / self.tau).exp()
        }
        /// The search index the last trim write stands for.
        fn index(&self) -> i32 {
            let r = self.regs[self.last as usize] as i32;
            match self.last {
                0x23 | 0x26 => {
                    if r >> 10 & 1 == 1 {
                        1023 - (r & 0x3ff)
                    } else {
                        1024 + (r & 0x3ff)
                    }
                }
                0x35 => (0..=224).find(|&x| vga_code(x) == (r & 0x1ff)).unwrap_or(0),
                0x07 => r & 0x7f,
                // net offset of the P/N pair on the search index scale: 127 - P + N
                0x27 => 127 - (r >> 8 & 0x7f) + (r & 0x7f),
                0x06 => 127 - (r >> 8 & 0x7f) + (r & 0x7f),
                _ => 0,
            }
        }
    }

    impl CalHw for Model {
        fn apply(&mut self, ops: &[Op]) {
            for op in ops {
                if let Op::Afe { reg, val, .. } = *op {
                    if reg == 0x28 {
                        self.from_dac = self.dac_now();
                        self.t_dac = self.t;
                        self.prev_dac = self.regs[0x28] as f64;
                        self.fresh = true;
                        self.dac_writes.push(self.regs[0x2e] & FILTER_FIELD);
                    }
                    self.regs[reg as usize] = val;
                    if self.thr.contains_key(&reg) {
                        self.last = reg;
                    }
                    self.writes += 1;
                    if reg == 0x33 {
                        self.buf.push(val);
                    }
                }
            }
        }
        fn afe_read(&mut self, _ch: usize, reg: u8) -> u16 {
            // efuse read mode (r2b[9:8] set): bit 0 of reg 0 is bit r2b[3:0] of the word r2b[6:4] selects
            let r2b = self.regs[0x2b];
            if reg == 0 && r2b & 0x300 == 0x300 {
                return self.efuse[(r2b >> 4 & 7) as usize] >> (r2b & 0xf) & 1;
            }
            let above = self.thr.get(&self.last).is_some_and(|&t| self.index() > t);
            if above {
                0b1110
            } else {
                0
            }
        }
        fn adc_mean(&mut self, _ch: usize) -> Option<f64> {
            self.reads += 1;
            self.filters.push(self.regs[0x2e] & FILTER_FIELD);
            self.t += 10.0;
            let mut d = self.dac_now();
            if self.fresh {
                d -= self.lag * (d - self.prev_dac);
                self.fresh = false;
            }
            let field = self.regs[0x2e] & FILTER_FIELD;
            let (f, dz) = self.fields.iter().position(|&x| x == field).map_or((1.0, 0.0), |i| self.passes[i]);
            let x = d - (self.zero + dz);
            let mut k = 0.0;
            if x.abs() < 0.5 && self.zero_kicks > 0 {
                self.zero_kicks -= 1;
                k = self.kick;
            }
            Some((ADC_ZERO + f * self.slope * x + self.bend * x * x + k).clamp(0.0, 65535.0))
        }
        fn sleep_ms(&mut self, ms: u32) {
            self.t += ms as f64;
            self.sleeps.push(ms);
        }
        fn now_ms(&mut self) -> f64 {
            self.t
        }
        fn cancelled(&mut self) -> bool {
            self.polls += 1;
            self.cancel_from != 0 && self.polls >= self.cancel_from
        }
        fn configure(&mut self, ch: usize, _bw: u32) -> Result<Afe, String> {
            Ok(Afe::new(ch))
        }
    }

    #[test]
    fn code_maps() {
        assert_eq!(
            (first_code(0), first_code(1023), first_code(1024), first_code(2047)),
            ((1, 1023), (1, 0), (0, 0), (0, 1023))
        );
        assert_eq!((vga_code(63), vga_code(64), vga_code(86), vga_code(87), vga_code(224)), (63, 105, 127, 169, 511));
        assert_eq!(pn_code(0, 5, 6), (127, 6));
        assert_eq!(pn_code(200, 5, 6), (5, 72));
        assert_eq!((mux_code(99, 5, 6), mux_code(200, 5, 6)), ((5, 28), (72, 6)));
    }

    #[test]
    fn searches_find_the_comparator_thresholds() {
        let mut m = Model::new(1.0, 32768.0);
        let mut a = Afe::new(0);
        let x = search(&mut m, &mut a, 127, 64, 7, &mut |a, o, x| a.comp_trim(o, x), 3);
        assert!((x - 40).abs() <= 1, "comparator trim {}", x);
        // the full zero cal: every slot lands at its threshold (in trim units)
        let z = afe_zero(&mut m, &mut Afe::new(0), [0; 20]).unwrap();
        let (s, mg) = first_code(1500);
        assert!(z[0] == s && (z[1] - mg).abs() <= 1, "first {:?}", &z[..2]);
        let (s, mg) = first_code(600);
        assert!(z[14] == s && (z[15] - mg).abs() <= 1, "first inv {:?}", &z[14..16]);
        assert!((z[2] - vga_code(70)).abs() <= 1, "vga {}", z[2]);
        // SGA threshold 180 >= 128: (0, ~52); MUX threshold 30 < 128: (0, ~97) with the swapped MUX mapping
        assert!(z[3] == 0 && (z[4] - 52).abs() <= 1 && z[5] == 0 && (z[6] - 97).abs() <= 1, "sga/mux {:?}", &z[3..7]);
        assert_eq!(m.regs[0x28], 0, "the offset DAC is not touched");
    }

    /// The AFE shadows of channel `ch` as the live paths have them before the item (oos-ui's self-cal and `oos-fpgad
    /// selfcal`): `seq::State::handover`, then the channel's set-up (`Unit::configure`).
    fn handed_over(ch: usize) -> Afe {
        let cal = crate::dho::madeup::afe_cal([0, 1, 2, 3]);
        let mut state = crate::dho::seq::State::handover(1 << ch, None);
        let mut st =
            crate::dho::seq::Settings { mask: 1 << ch, trig_src: ch as u32 + 1, afe: true, ..Default::default() };
        st.ch[ch].bw = PASS_BW[0];
        state.configure(&st, Some(&cal), None).unwrap();
        let a = state.afe[ch].clone();
        // the shadow never holds the chip's word: why the item reads it from the efuse
        assert_eq!(a.reg(0x33), 0, "r33 shadow after a hand-over");
        a
    }

    // Breaks it catches: the item leaves the buffer trim at 0x88, so every zero code measured afterwards fits that
    // session only (the zero moved by 0.19 div from one start to the next); a restore only on success; a restore of
    // the 0x88 the item set, or of the shadow's word (0 after a hand-over), instead of the chip's power-on word; an
    // efuse read that leaves r2a/r2b off the set-up.
    #[test]
    fn afe_zero_writes_the_buffer_trim_word_back() {
        let mut m = Model::new(1.0, 32768.0);
        let word = m.power_on_buf();
        let mut a = handed_over(2);
        let (r2a, r2b) = (a.reg(0x2a), a.reg(0x2b));
        afe_zero(&mut m, &mut a, [0; 20]).unwrap();
        // 0x88 for the measurements, then the chip's own word, last of all writes to r33
        assert_eq!(m.buf, [0x88, word]);
        assert_eq!((m.regs[0x33], a.reg(0x33)), (word, word));
        // cancelled before the first configuration: after the efuse read the chip has the set-up's r2a/r2b again
        let mut again = Model::new(1.0, 32768.0);
        again.cancel_from = 1;
        let mut b = handed_over(2);
        afe_zero(&mut again, &mut b, [0; 20]).unwrap_err();
        assert_eq!((again.regs[0x2a], again.regs[0x2b]), (r2a, r2b));
    }

    #[test]
    fn afe_zero_writes_the_buffer_trim_word_back_when_it_stops() {
        // polled once per configuration: cancelled before the first, after the first, after the second
        for cancel_from in [1, 2, 3] {
            let mut m = Model::new(1.0, 32768.0);
            let word = m.power_on_buf();
            m.cancel_from = cancel_from;
            let mut a = handed_over(0);
            let err = afe_zero(&mut m, &mut a, [0; 20]).unwrap_err();
            assert_eq!(err, "cancelled");
            assert_eq!(m.buf, [0x88, word], "cancelled at poll {cancel_from}");
            assert_eq!((m.regs[0x33], a.reg(0x33)), (word, word));
        }
    }

    #[test]
    fn vertical_entry_measures_scale_and_zero() {
        let Some((cal, _)) = unit_cal() else { return };
        // IG 0 path with 7500 ADC codes per division = 300 DAC codes per division
        let mut m = Model::new(25.0, 31000.0);
        let mut a = Afe::new(0);
        let e = vertical_entry(&mut m, &mut a, &cal, [0, 1, 2, 1, 0, 2, 1], &cal.zero_trims(0)).unwrap();
        let want = (cal.lsb(0, 0) * 300.0).abs() * 1e9;
        assert!((e.scale / want - 1.0).abs() < 2e-3, "scale {} want {}", e.scale, want);
        assert!((e.zero - 31000).abs() <= 1, "zero {}", e.zero);
        // inverting path (negative slope) works the same
        let mut m = Model::new(-25.0, 33000.0);
        let e = vertical_entry(&mut m, &mut Afe::new(0), &cal, [1, 2, 2, 3, 0, 3, 0], &cal.zero_trims(0)).unwrap();
        assert!((e.zero - 33000).abs() <= 1, "inverting zero {}", e.zero);
    }

    #[test]
    fn timed_entry_gives_the_same_entry_and_counts_its_reads() {
        let Some((cal, _)) = unit_cal() else { return };
        let g = [0, 1, 2, 1, 0, 2, 1];
        let old =
            vertical_entry(&mut Model::new(25.0, 31000.0), &mut Afe::new(0), &cal, g, &cal.zero_trims(0)).unwrap();
        let mut m = Model::new(25.0, 31000.0);
        let (e, s) = vertical_entry_timed(&mut m, &mut Afe::new(0), &cal, g, &cal.zero_trims(0)).unwrap();
        assert_eq!(e, old);
        assert_eq!(s.reads, m.reads);
        assert!(s.reads >= 20 && s.rounds == 1 && !s.fell_back, "{:?}", s);
    }

    // bw_ms: a wait no other step of an entry makes, so the tests can count it
    const W: Waits = Waits { config_ms: 200, dac_ms: 5, zero_ms: 5, tau_ms: 15.0, tau1_ms: 3.0, bw_ms: 1 };
    const IG0: [i32; 7] = [0, 1, 2, 1, 0, 2, 1];
    const IG1: [i32; 7] = [1, 2, 2, 3, 0, 3, 0];

    fn model(slope: f64, zero: f64) -> Model {
        Model::new(slope, zero)
    }

    fn old_entry(m: Model, cal: &Cal, g: [i32; 7]) -> Option<Entry> {
        vertical_entry(&mut { m }, &mut Afe::new(0), cal, g, &cal.zero_trims(0))
    }

    fn fast_entry(m: &mut Model, cal: &Cal, g: [i32; 7], guess: Option<Guess>) -> Option<(Entry, EntryStats)> {
        vertical_entry_fast(m, &mut Afe::new(0), cal, g, &cal.zero_trims(0), guess, &W)
    }

    fn same(new: &Entry, old: &Entry) {
        assert!((new.zero - old.zero).abs() <= 1, "zero {} old {}", new.zero, old.zero);
        assert!((new.scale / old.scale - 1.0).abs() < 2e-3, "scale {} old {}", new.scale, old.scale);
    }

    #[test]
    fn fast_entry_matches_the_old_one_without_a_table() {
        let Some((cal, _)) = unit_cal() else { return };
        for (slope, zero, g) in [(-25.0, 31000.0, IG0), (25.0, 33000.0, IG1)] {
            let old = old_entry(model(slope, zero), &cal, g).unwrap();
            let (e, st) = fast_entry(&mut model(slope, zero), &cal, g, None).unwrap();
            same(&e, &old);
            // a point costs two reads (`mean_stable`); a clipped first read takes up to two more points
            assert!(!st.fell_back && st.reads <= 16, "{:?}", st);
        }
    }

    #[test]
    fn fast_entry_matches_with_a_good_table() {
        let Some((cal, _)) = unit_cal() else { return };
        for (slope, zero, g) in [(-25.0, 31000.0, IG0), (25.0, 33000.0, IG1)] {
            let old = old_entry(model(slope, zero), &cal, g).unwrap();
            let guess = Guess { zero: zero as i32, slope };
            let (e, st) = fast_entry(&mut model(slope, zero), &cal, g, Some(guess)).unwrap();
            same(&e, &old);
            assert!(!st.fell_back && st.reads <= 8 && st.why.is_none(), "{:?}", st);
        }
    }

    #[test]
    fn fast_entry_survives_a_wrong_guess() {
        let Some((cal, _)) = unit_cal() else { return };
        let old = old_entry(model(-25.0, 31000.0), &cal, IG0).unwrap();
        // the last one: both probes clip on one rail and the search starts the wrong way (2026-12-17, the table's
        // inverting paths against a model that rises everywhere)
        let wrong = [
            Guess { zero: 34000, slope: -17.5 },
            Guess { zero: 31000, slope: 25.0 },
            Guess { zero: 32875, slope: 41.0 },
        ];
        for guess in wrong {
            let (e, st) = fast_entry(&mut model(-25.0, 31000.0), &cal, IG0, Some(guess)).unwrap();
            same(&e, &old);
            assert!(!st.fell_back, "{:?} {:?}", guess, st);
        }
    }

    #[test]
    fn fast_entry_finds_a_steep_path_from_clipped_probes() {
        let Some((cal, _)) = unit_cal() else { return };
        let old = old_entry(model(-250.0, 30500.0), &cal, IG0).unwrap();
        let (e, _) = fast_entry(&mut model(-250.0, 30500.0), &cal, IG0, None).unwrap();
        assert!((e.zero - old.zero).abs() <= 1 && (e.zero - 30500).abs() <= 1, "zero {} old {}", e.zero, old.zero);
    }

    #[test]
    fn fast_entry_falls_back_on_a_bent_path() {
        let Some((cal, _)) = unit_cal() else { return };
        let bent = || {
            let mut m = model(-25.0, 31000.0);
            // 0.01 is too bent for the old search itself; 0.002 is 7 % off the line at the targets
            m.bend = 0.002;
            m
        };
        let old = old_entry(bent(), &cal, IG0).unwrap();
        let (e, st) = fast_entry(&mut bent(), &cal, IG0, None).unwrap();
        assert!(st.fell_back && st.why.is_some(), "{:?}", st);
        assert_eq!(e, old);
    }

    #[test]
    fn fast_entry_with_short_waits_on_a_slow_path_never_keeps_a_wrong_zero() {
        let Some((cal, _)) = unit_cal() else { return };
        let slow = || {
            let mut m = model(-25.0, 31000.0);
            m.lag = 0.5;
            m
        };
        let old = old_entry(slow(), &cal, IG0).unwrap();
        let (e, st) = fast_entry(&mut slow(), &cal, IG0, None).unwrap();
        assert!(st.fell_back || (e.zero - old.zero).abs() <= 1, "zero {} old {} {:?}", e.zero, old.zero, st);
    }

    #[test]
    fn fast_entry_waits_for_a_slow_dac() {
        let Some((cal, _)) = unit_cal() else { return };
        // an IG 0 path as configuration 0,1,2,1,0,2,0 on the unit (2026-12-17): slope -11.4, the DAC settles with
        // about 13 ms; short waits after a write, a good table
        let slow = || {
            let mut m = model(-11.4, 32820.0);
            m.tau = 13.0;
            m
        };
        let guess = Guess { zero: 32820, slope: -11.4 };
        let (e, st) = fast_entry(&mut slow(), &cal, IG0, Some(guess)).unwrap();
        let want = (cal.lsb(0, 0) * crate::dho::readout::CODES_PER_DIV / 11.4).abs() * 1e9;
        assert!(!st.fell_back, "{:?}", st);
        assert!((e.zero - 32820).abs() <= 1, "zero {} {:?}", e.zero, st);
        assert!((e.scale / want - 1.0).abs() < 2e-3, "scale {} want {} {:?}", e.scale, want, st);
    }

    #[test]
    fn fast_entry_refines_the_zero_through_a_noisy_read() {
        let Some((cal, _)) = unit_cal() else { return };
        // the first look at the zero is 0.7 codes off (the unit's noise is ~0.3 codes, 2026-12-17): the step it
        // takes lands one code away, the next one back
        let mut m = model(-25.0, 31000.0);
        (m.zero_kicks, m.kick) = (2, 0.7 * 25.0);
        let (e, st) = fast_entry(&mut m, &cal, IG0, Some(Guess { zero: 31000, slope: -25.0 })).unwrap();
        assert!(!st.fell_back, "{:?}", st);
        assert!((e.zero - 31000).abs() <= 1, "zero {}", e.zero);
    }

    #[test]
    fn fast_entry_keeps_the_closer_end_outside_the_window() {
        let Some((cal, _)) = unit_cal() else { return };
        // ADC 10268 lies at DAC 41248, outside 20000..40000
        let old = old_entry(model(-10.0, 39000.0), &cal, IG0);
        let new = fast_entry(&mut model(-10.0, 39000.0), &cal, IG0, None).map(|(e, _)| e);
        match (new, old) {
            (Some(n), Some(o)) => same(&n, &o),
            (n, o) => assert_eq!(n, o),
        }
    }

    fn on_line(slope: f64, zero: f64, c: i32) -> f64 {
        (ADC_ZERO + slope * (c as f64 - zero)).clamp(0.0, 65535.0)
    }

    #[test]
    fn a_curve_reads_the_window_the_settle_the_delays_and_the_noise() {
        let Some((cal, _)) = unit_cal() else { return };
        let mut m = model(25.0, 31000.0);
        let guess = Guess { zero: 31000, slope: 25.0 };
        let c = record_curve(&mut m, &mut Afe::new(0), &cal, IG0, &cal.zero_trims(0), IG1, guess).unwrap();
        assert_eq!(c.stat.len(), 41);
        assert_eq!((c.stat[0].0, c.stat[40].0), (20000, 40000));
        for &(code, mean) in &c.stat {
            assert_eq!(mean, on_line(25.0, 31000.0, code), "code {code}");
        }
        assert!(!c.settle.is_empty() && c.settle.windows(2).all(|w| w[0].0 <= w[1].0));
        assert_eq!(c.settle.last().unwrap().1, ADC_ZERO);
        // the step the search makes: from the code for ADC 10268 to the code for ADC 55268
        assert_eq!(c.step, (30101, 31901));
        assert_eq!(c.delays.iter().map(|d| d.0).collect::<Vec<_>>(), CURVE_DELAYS);
        assert!(c.delays.iter().all(|d| d.1 == on_line(25.0, 31000.0, 31901)), "{:?}", c.delays);
        assert_eq!(c.noise, (ADC_ZERO, 0.0));
    }

    #[test]
    fn a_curve_reads_once_after_each_delay() {
        let Some((cal, _)) = unit_cal() else { return };
        let mut m = model(25.0, 31000.0);
        m.lag = 0.5;
        let guess = Guess { zero: 31000, slope: 25.0 };
        let c = record_curve(&mut m, &mut Afe::new(0), &cal, IG0, &cal.zero_trims(0), IG1, guess).unwrap();
        // one read right after the step shows the lag; a stable mean would hide it
        let half = on_line(25.0, 31000.0, 31001);
        assert!(c.delays.iter().all(|d| (d.1 - half).abs() < 1.0), "{:?}", c.delays);
    }

    #[test]
    fn run_all_fast_gives_the_results_of_run_all() {
        let Some((cal, _)) = unit_cal() else { return };
        let old = run_all(&mut model(25.0, 31000.0), &cal, &[0], false, &mut |_, _, _| {}).unwrap();
        let (new, fell) =
            run_all_fast(&mut model(25.0, 31000.0), &cal, None, &[0], false, &W, &mut |_, _, _| {}).unwrap();
        assert_eq!((new.measured, fell), (old.measured, 0));
        assert_eq!(new.blocks.len(), old.blocks.len());
        for ((nv, nc, nb), (ov, oc, ob)) in new.blocks.iter().zip(&old.blocks) {
            assert_eq!((nv, nc), (ov, oc));
            let (ne, oe) = (entries_of(nb), entries_of(ob));
            assert_eq!(ne.len(), oe.len());
            for (n, o) in ne.iter().zip(&oe) {
                assert_eq!(n.g, o.g);
                same(n, o);
            }
        }
    }

    /// The Hz filter field of AFE reg 0x2e (`Afe::hz_filter`: bits 0..7 and 9..10).
    const FILTER_FIELD: u16 = 0x06ff;

    /// The filter fields of the four passes.
    fn pass_filters() -> Vec<u16> {
        PASS_BW
            .iter()
            .map(|&bw| {
                let mut o = Vec::new();
                Afe::new(0).hz_filter(&mut o, crate::dho::afe::filter(bw, 0));
                match o[..] {
                    [Op::Afe { val, .. }] => val & FILTER_FIELD,
                    _ => unreachable!(),
                }
            })
            .collect()
    }

    // Breaks it catches: a visit that measures another configuration or pass than the passes order would; a pass
    // measured without its filter; the gain configuration's wait paid in every pass instead of once per visit.
    #[test]
    fn a_visit_measures_every_pass_with_one_configuration_wait() {
        let Some((cal, _)) = unit_cal() else { return };
        let (old, _) = run_all_fast(&mut model(25.0, 31000.0), &cal, None, &[0], false, &W, &mut |_, _, _| {}).unwrap();
        let mut m = model(25.0, 31000.0);
        let (new, fell) = run_all_visit(&mut m, &cal, None, &[0], false, &W, false, &mut |_, _, _| {}).unwrap();
        assert_eq!((new.measured, fell), (old.measured, 0));
        assert_eq!(new.blocks.len(), old.blocks.len());
        for ((nv, nc, nb), (ov, oc, ob)) in new.blocks.iter().zip(&old.blocks) {
            assert_eq!((nv, nc), (ov, oc));
            let (ne, oe) = (entries_of(nb), entries_of(ob));
            assert_eq!(ne.len(), oe.len());
            for (n, o) in ne.iter().zip(&oe) {
                assert_eq!(n.g, o.g);
                same(n, o);
            }
        }
        let n = old.measured / PASS_BW.len();
        // one configuration wait per visit, a bandwidth wait for each of the three other passes
        let waits = |ms: u32| m.sleeps.iter().filter(|&&s| s == ms).count();
        assert_eq!((waits(W.config_ms), waits(W.bw_ms)), (n, 3 * n));
        // the reads of each visit see the four filters in the order of the passes
        let mut seen = m.filters.clone();
        seen.dedup();
        assert_eq!(seen.len(), 4 * n);
        assert!(seen.chunks(4).all(|c| c == pass_filters()), "{:?}", &seen[..8]);
    }

    // Breaks it catches: the passes after the first guessed from the table instead of from the pass just measured.
    #[test]
    fn a_visit_guesses_each_pass_from_the_one_before() {
        let Some((cal, _)) = unit_cal() else { return };
        // the model's zero is far from the table's: only the first pass of a visit starts from a wrong guess
        let mut old = model(25.0, 31000.0);
        run_all_fast(&mut old, &cal, None, &[0], false, &W, &mut |_, _, _| {}).unwrap();
        let mut new = model(25.0, 31000.0);
        run_all_visit(&mut new, &cal, None, &[0], false, &W, false, &mut |_, _, _| {}).unwrap();
        assert!(new.reads * 3 < old.reads * 2, "reads: visit {}, passes {}", new.reads, old.reads);
    }

    /// A visit of CH1 on `m`, the short path in passes 2..4 or not.
    fn visit(m: &mut Model, cal: &Cal, short: bool) -> Results {
        run_all_visit(m, cal, None, &[0], false, &W, short, &mut |_, _, _| {}).unwrap().0
    }

    fn same_blocks(new: &Results, old: &Results) {
        assert_eq!(new.blocks.len(), old.blocks.len());
        for ((nv, nc, nb), (ov, oc, ob)) in new.blocks.iter().zip(&old.blocks) {
            assert_eq!((nv, nc), (ov, oc));
            for (n, o) in entries_of(nb).iter().zip(&entries_of(ob)) {
                assert_eq!(n.g, o.g);
                same(n, o);
            }
        }
    }

    // Breaks it catches: a short pass that steps the DAC to the code it already holds, or reads more than its three
    // points; entries that differ from the predicting entry's; pass 4 on the short path.
    #[test]
    fn a_short_visit_gives_the_entries_of_a_visit_with_one_step_less() {
        let Some((cal, _)) = unit_cal() else { return };
        let (mut m0, mut m1) = (model(25.0, 31000.0), model(25.0, 31000.0));
        let (old, new) = (visit(&mut m0, &cal, false), visit(&mut m1, &cal, true));
        same_blocks(&new, &old);
        let n = new.measured / PASS_BW.len();
        assert_eq!((new.visit.short, new.visit.short_fell), (2 * n, 0));
        // two DAC steps in each short pass: the first read is at the code the pass before left
        assert!(
            [1, 2].iter().all(|&var| steps(&m1, var) == 2 * n),
            "{:?}",
            (1..4).map(|v| steps(&m1, v)).collect::<Vec<_>>()
        );
        assert!((1..4).all(|var| steps(&m0, var) >= 3 * n) && steps(&m1, 3) >= 3 * n);
        // three stable means of two reads each
        assert_eq!(new.visit.reads[1..3], [6 * n, 6 * n]);
    }

    /// The DAC writes of model `m` at the filter of pass `var`.
    fn steps(m: &Model, var: usize) -> usize {
        m.dac_writes.iter().filter(|&&f| f == pass_filters()[var]).count()
    }

    // Breaks it catches: a short pass that keeps reads the filter moved off the targets.
    #[test]
    fn a_short_pass_falls_back_where_the_filter_moves_the_gain() {
        let Some((cal, _)) = unit_cal() else { return };
        // 5 %: 1125 ADC codes at the targets
        let passes = [(1.0, 0.0), (1.05, 0.0), (0.95, 0.0), (1.06, 0.0)];
        let (mut m0, mut m1) = (model(25.0, 31000.0), model(25.0, 31000.0));
        (m0.passes, m1.passes) = (passes, passes);
        let (old, new) = (visit(&mut m0, &cal, false), visit(&mut m1, &cal, true));
        same_blocks(&new, &old);
        let n = new.measured / PASS_BW.len();
        assert_eq!((new.visit.short, new.visit.short_fell), (2 * n, 2 * n));
        let scale = |r: &Results, var: usize| entries_of(&r.blocks.iter().find(|b| b.0 == var).unwrap().2)[0].scale;
        assert!((scale(&new, 0) / scale(&new, 1) - 1.05).abs() < 2e-3);
    }

    // Breaks it catches: a short pass that keeps the zero of the pass before where the filter moved it, or that
    // takes a step to find it; reads near the targets not taken.
    #[test]
    fn a_short_pass_takes_the_zero_and_gain_the_filter_moved() {
        let Some((cal, _)) = unit_cal() else { return };
        // as between the passes on the unit: 0.1..0.2 % gain, a few DAC codes of zero (up to 170 ADC codes off)
        let passes = [(1.0, 0.0), (1.002, 5.0), (0.999, 2.0), (1.0015, -4.0)];
        let (mut m0, mut m1) = (model(25.0, 31000.0), model(25.0, 31000.0));
        (m0.passes, m1.passes) = (passes, passes);
        let (old, new) = (visit(&mut m0, &cal, false), visit(&mut m1, &cal, true));
        same_blocks(&new, &old);
        let n = new.measured / PASS_BW.len();
        assert_eq!((new.visit.short, new.visit.short_fell), (2 * n, 0));
        // where the zero moved, a step to the new one and a read on the IG 0 paths (2 codes off without it on the
        // unit, 2026-12-19), none on the others
        let mut list: Vec<[i32; 7]> = (0..4).flat_map(|var| entries_of(&cal.block(var, 0))).map(|e| e.g).collect();
        list.sort();
        list.dedup();
        assert_eq!(list.len(), n);
        let ig0 = list.iter().filter(|g| g[0] == 0).count();
        assert!(ig0 > 0 && ig0 < n);
        assert_eq!((steps(&m1, 1), steps(&m1, 2)), (2 * n + ig0, 2 * n + ig0));
        let zero = |var: usize| entries_of(&new.blocks.iter().find(|b| b.0 == var).unwrap().2)[0].zero;
        assert_eq!((zero(1) - zero(0), zero(2) - zero(0), zero(3) - zero(0)), (5, 2, -4));
    }

    // Breaks it catches: a short entry that keeps an IG 0 zero its confirmation did not reach, or confirms the zero
    // of an IG 1..3 path; its time not split into the wait, the reads and the confirmation.
    #[test]
    fn a_short_pass_gives_up_where_the_ig0_zero_does_not_settle() {
        let Some((cal, _)) = unit_cal() else { return };
        // the zero moved 5 codes since the pass before; every read at the new zero is 100 ADC codes off (4 codes)
        let b = Before { zero: 31000, hi: 31901, lo: 30101 };
        let kicked = || {
            let mut m = model(25.0, 31005.0);
            (m.zero_kicks, m.kick) = (1000, 100.0);
            m
        };
        let mut m = kicked();
        let r = vertical_entry_short(&mut m, &mut Afe::new(0), &cal, IG0, b, &W);
        assert_eq!(r.map(|_| ()), Err(("zero not reached in 4 steps", 3 * 2 + 4 * 2)));
        // the IG 1..3 paths keep the zero the line gives, unconfirmed
        let mut m = kicked();
        let (e, st) = vertical_entry_short(&mut m, &mut Afe::new(0), &cal, IG1, b, &W).unwrap();
        assert_eq!((e.zero, st.reads, st.codes), (31005, 6, Some((b.hi, b.lo))));
        assert_eq!((st.settle_ms, st.zero_ms), (W.config_ms as f64, 0.0));
        assert!(st.hi_ms > 0.0 && st.lo_ms == 0.0, "{:?}", st);
    }

    // Breaks it catches: a switch not recorded, a trace that stops before `ms`, the filters not those of the passes.
    #[test]
    fn a_bandwidth_settle_reads_after_each_switch() {
        let Some((cal, _)) = unit_cal() else { return };
        let mut m = model(25.0, 31000.0);
        let guess = Guess { zero: 31000, slope: 25.0 };
        let s = record_bw_settle(&mut m, &mut Afe::new(0), &cal, IG0, &cal.zero_trims(0), guess, 500.0).unwrap();
        assert_eq!(s.len(), PASS_BW.len() - 1);
        for v in &s {
            assert!(v.windows(2).all(|w| w[0].0 < w[1].0), "{:?}", v);
            assert!(v.last().unwrap().0 >= 500.0 && v.first().unwrap().0 <= 10.0);
            assert_eq!(v.last().unwrap().1, ADC_ZERO);
        }
        let mut seen = m.filters.clone();
        seen.dedup();
        assert_eq!(seen, pass_filters()[1..]);
    }

    /// A model that the user cancels after `after` ADC reads.
    struct Cancelled {
        m: Model,
        after: usize,
    }

    impl CalHw for Cancelled {
        fn apply(&mut self, ops: &[Op]) {
            self.m.apply(ops)
        }
        fn afe_read(&mut self, ch: usize, reg: u8) -> u16 {
            self.m.afe_read(ch, reg)
        }
        fn adc_mean(&mut self, ch: usize) -> Option<f64> {
            self.m.adc_mean(ch)
        }
        fn sleep_ms(&mut self, ms: u32) {
            self.m.sleep_ms(ms)
        }
        fn cancelled(&mut self) -> bool {
            self.m.reads >= self.after
        }
        fn configure(&mut self, ch: usize, bw: u32) -> Result<Afe, String> {
            self.m.configure(ch, bw)
        }
    }

    #[test]
    fn run_all_fast_stops_on_cancel() {
        let Some((cal, _)) = unit_cal() else { return };
        let mut hw = Cancelled { m: model(25.0, 31000.0), after: 100 };
        let r = run_all_fast(&mut hw, &cal, None, &[0], false, &W, &mut |_, _, _| {});
        assert_eq!(r.err(), Some("cancelled".to_string()));
        assert!(hw.m.reads < 200, "stopped soon after the cancel: {} reads", hw.m.reads);
    }

    // Breaks it catches: a visit (with or without the short path) that does not look at the cancel between passes.
    #[test]
    fn run_all_visit_stops_on_cancel() {
        let Some((cal, _)) = unit_cal() else { return };
        for short in [false, true] {
            let mut hw = Cancelled { m: model(25.0, 31000.0), after: 100 };
            let r = run_all_visit(&mut hw, &cal, None, &[0], false, &W, short, &mut |_, _, _| {});
            assert_eq!(r.err(), Some("cancelled".to_string()));
            assert!(hw.m.reads < 200, "stopped soon after the cancel: {} reads", hw.m.reads);
        }
    }

    #[test]
    fn the_wait_after_a_step_follows_the_path() {
        let w = Waits { config_ms: 300, dac_ms: 5, zero_ms: 5, tau_ms: 15.0, tau1_ms: 3.0, bw_ms: 0 };
        // IG 0: 15 * ln(4000 / 0.1) = 159 ms; IG 1..3: 3 * ln(40000) = 32 ms; no step: the minimum
        assert_eq!((w.after_step(0, 30000, 34000, 5), w.after_step(1, 30000, 34000, 5)), (159, 32));
        assert_eq!(w.after_step(2, 30000, 30000, 5), 5);
        assert_eq!(w.after_step(0, 20000, 40000, 5), 184);
        assert_eq!(Waits::TODAY.after_step(0, 20000, 40000, 30), 30);
    }

    #[test]
    fn line_fit_ignores_clipped_points() {
        let (s, b) = line_fit(&[(20000, 0.0), (30000, 30000.0), (31000, 31000.0), (40000, 65535.0)]).unwrap();
        assert!((s - 1.0).abs() < 1e-9 && b.abs() < 1e-6, "{} {}", s, b);
        assert_eq!(line_fit(&[(20000, 0.0), (30000, 30000.0)]), None);
    }

    #[test]
    fn guess_from_table_gives_the_table_slope_and_zero() {
        let Some((cal, _)) = unit_cal() else { return };
        let table = entries_of(&cal.block(2, 0));
        for e in &table {
            let lsb = cal.lsb(0, e.g[0] as usize);
            let gs = guess_from_table(&table, e.g, lsb).unwrap();
            assert_eq!(gs.zero, e.zero);
            // verified on the unit (DHO924S CH1, 2026-12-17, 10 configurations): the ADC code falls with the DAC
            // code on the IG 0 paths and rises on IG 1..3
            assert_eq!(gs.slope < 0.0, e.g[0] == 0, "{:?} lsb {}", e.g, lsb);
            let cpd = e.scale / (lsb.abs() * 1e9);
            assert!((gs.slope.abs() - crate::dho::readout::CODES_PER_DIV / cpd).abs() < 1e-9);
        }
        assert_eq!(guess_from_table(&table, [9, 9, 9, 9, 9, 9, 9], 1.0), None);
    }

    #[test]
    fn table_rebuild_reproduces_the_unit_file() {
        let Some((cal, _)) = unit_cal() else { return };
        let keys: Vec<i64> = (0..801).map(|i| cal.key(i)).collect();
        for var in 0..3 {
            for ch in 0..4 {
                let block = cal.block(var, ch);
                let entries = entries_of(&block);
                assert!(entries.len() >= 60, "block {}/{}: {} configurations", var, ch, entries.len());
                let mut fresh = vec![Rec { key: 0, g: [0; 8], gain: 0.0, zero: 0, last: 0 }; 801];
                rebuild_scales(&mut fresh, &keys, &entries);
                for i in 0..801 {
                    let (a, b) = (&fresh[i], &block[i]);
                    assert_eq!(
                        (a.key, &a.g[..7], a.zero),
                        (b.key, &b.g[..7], b.zero),
                        "block {}/{} row {}",
                        var,
                        ch,
                        i
                    );
                    assert!(
                        (a.gain - b.gain).abs() < 1e-9 * b.gain.max(1.0),
                        "block {}/{} row {}: {} vs {}",
                        var,
                        ch,
                        i,
                        a.gain,
                        b.gain
                    );
                }
            }
        }
    }

    #[test]
    fn run_all_covers_every_pass() {
        let Some((cal, _)) = unit_cal() else { return };
        let mut m = Model::new(25.0, 31000.0);
        let mut steps = 0;
        let r = run_all(&mut m, &cal, &[1], true, &mut |d, t, _| {
            assert!(d <= t);
            steps += 1;
        })
        .unwrap();
        assert_eq!((r.zero.len(), r.blocks.len()), (1, 4));
        assert!(r.measured >= 4 * 70, "{} configurations", r.measured);
        assert!(steps > r.measured);
        // the model has one DAC slope for every path: most rows take a measured configuration (zero 31000); the rows
        // above the largest measured scale keep their record
        for (var, ch, b) in &r.blocks {
            let fresh = b.iter().filter(|x| (x.zero - 31000).abs() <= 1).count();
            assert!(*ch == 1 && fresh > 500, "block {}: {} rows measured", var, fresh);
        }
    }

    /// Eight interleaved cores with gain and offset errors behind a permuted slot order; the ADC SPI words are decoded
    /// like the chip does (gain reg 0x15 + 8n 7-bit signed, 1/2048 per LSB; offset reg 0x14 + 8n 11-bit signed, one
    /// 12-bit LSB = 16 codes).
    struct Cores {
        dac: f64,
        order: [usize; 8],
        gain_err: [f64; 8],
        off_err: [f64; 8],
        g: [i32; 8],
        o: [i32; 8],
        adc: crate::dho::adc::Adc,
        /// ADC steps a slot moves per step of its own core's offset, and per step along the pattern `PAIR` (cores 0, 2,
        /// 4 and 7 move together: 0.6 and 1.6 make a response of 0.6 for most patterns and 2.2 for that one)
        own: f64,
        coupled: f64,
    }

    impl Cores {
        /// The pattern of cores that swung together on the unit (0 and 7 against 2 and 4), as a unit vector.
        const PAIR: [f64; 8] = [0.5, 0.0, -0.5, 0.0, -0.5, 0.0, 0.0, 0.5];
    }

    impl CalHw for Cores {
        fn apply(&mut self, ops: &[Op]) {
            for op in ops {
                if let Op::Afe { reg: 0x28, val, .. } = *op {
                    self.dac = val as f64;
                }
            }
        }
        fn afe_read(&mut self, _: usize, _: u8) -> u16 {
            0
        }
        fn adc_mean(&mut self, _: usize) -> Option<f64> {
            self.adc_slots().map(|m| m.iter().sum::<f64>() / 8.0)
        }
        fn sleep_ms(&mut self, _: u32) {}
        fn configure(&mut self, ch: usize, _: u32) -> Result<Afe, String> {
            Ok(Afe::new(ch))
        }
        fn adc_op(&mut self, f: &mut dyn FnMut(&mut crate::dho::adc::Adc) -> Vec<crate::dho::adc::Wr>) {
            for w in f(&mut self.adc) {
                if w.reg != 0x1034 {
                    continue;
                }
                let (addr, data) = ((w.val >> 16) & 0x7f, (w.val & 0xffff) as u16);
                if (0x14..0x54).contains(&addr) {
                    let n = ((addr - 0x14) / 8) as usize;
                    match (addr - 0x14) % 8 {
                        0 => self.o[n] = ((data << 5) as i16 >> 5) as i32,
                        1 => self.g[n] = (((data & 0x7f) << 9) as i16 >> 9) as i32,
                        _ => {}
                    }
                }
            }
        }
        fn adc_slots(&mut self) -> Option<[f64; 8]> {
            let mut m = [0.0; 8];
            for n in 0..8 {
                // 25 ADC codes per DAC code around 32760, per-core gain and offset
                let t: Vec<f64> = (0..8).map(|k| self.off_err[k] + self.o[k] as f64).collect();
                let along: f64 = (0..8).map(|k| Cores::PAIR[k] * t[k]).sum();
                let v = 32768.0
                    + (self.dac - 32760.0) * 25.0 * (1.0 + self.gain_err[n] + self.g[n] as f64 / 2048.0)
                    + 16.0 * (self.own * t[n] + self.coupled * Cores::PAIR[n] * along);
                m[self.order[n]] = v.clamp(0.0, 65520.0);
            }
            Some(m)
        }
    }

    #[test]
    fn adc_cores_converge_on_a_permuted_core_model() {
        let Some(cal) = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/../local/cal-full/cal_adc.hex"))
            .ok()
            .and_then(|d| crate::dho::adc::CalAdc::from_file_bytes(&d))
        else {
            return;
        };
        let mut hw = Cores {
            dac: 32768.0,
            order: [0, 2, 1, 3, 4, 6, 5, 7],
            gain_err: [0.004, -0.006, 0.010, 0.0, -0.012, 0.003, 0.007, -0.002],
            off_err: [9.0, -14.0, 30.0, -3.0, 0.0, 22.0, -40.0, 5.0],
            g: [0; 8],
            o: [0; 8],
            adc: crate::dho::adc::Adc::default(),
            own: 1.0,
            coupled: 0.0,
        };
        assert_eq!(core_order(&mut hw).unwrap(), [0, 2, 1, 3, 4, 6, 5, 7]);
        let out = adc_cores(&mut hw, &cal, &[1], &mut |_, _, _| {}).unwrap();
        // gains: every core's effective gain within 0.1 % of the others; offsets: within 1.5 LSB of mid-scale
        let eff: Vec<f64> = (0..8)
            .map(|n| hw.gain_err[n] + out.get16(crate::dho::adc::CalAdc::gain_at(1, n)) as f64 / 2048.0)
            .collect();
        let (mn, mx) = eff.iter().fold((f64::MAX, f64::MIN), |(a, b), &x| (a.min(x), b.max(x)));
        assert!(mx - mn < 0.002, "gain spread {:?}", eff);
        // offsets centre every core on absolute mid-scale (incl. the channel's rest error) within 1.5 LSB
        let m = hw.adc_slots().unwrap();
        assert!(m.iter().all(|x| (x - 32768.0).abs() <= 24.0), "slots {:?}", m);
        for n in 0..8 {
            assert_eq!(out.get16(crate::dho::adc::CalAdc::off_at(1, n)), hw.o[n]);
        }
        // the plan for one channel: gain record 1, offset mode 1; for all four: 4 gains, all 11 modes
        assert_eq!(adc_plan(&[1]), (vec![1], vec![1]));
        assert_eq!(adc_plan(&[0, 1, 2, 3]).1.len(), 11);
        assert_eq!(adc_plan(&[0, 2]).1, vec![0, 2, 5]);
    }

    /// The cores of a DHO924S in mode 3 are coupled: one register step moves its slot by 0.6 ADC step, but a set of them
    /// together by 2.2 (unit 2026-12-13, #897). A loop that corrects the whole error of each slot then overshoots by
    /// more than it corrected and the cores swing for ever (20 rounds, error +5 / -4 steps); it has to end within the
    /// rounds it has, at +-1.5 steps.
    #[test]
    fn adc_offsets_converge_when_the_cores_are_coupled() {
        let cal = crate::dho::adc::CalAdc::from_payload(vec![0; crate::dho::adc::PAYLOAD_LEN]).unwrap();
        for (own, coupled) in [(1.0, 0.0), (0.6, 1.6), (0.6, 1.9)] {
            let mut hw = Cores {
                dac: 32768.0,
                order: [0, 2, 1, 3, 4, 6, 5, 7],
                gain_err: [0.004, -0.006, 0.010, 0.0, -0.012, 0.003, 0.007, -0.002],
                off_err: [31.0, -46.0, -10.0, -11.0, 48.0, -9.0, 13.0, -24.0],
                g: [0; 8],
                o: [0; 8],
                adc: crate::dho::adc::Adc::default(),
                own,
                coupled,
            };
            let out = adc_cores(&mut hw, &cal, &[3], &mut |_, _, _| {})
                .unwrap_or_else(|e| panic!("own {own} coupled {coupled}: {e}"));
            let m = hw.adc_slots().unwrap();
            assert!(m.iter().all(|x| (x - 32768.0).abs() <= 24.0), "own {own} coupled {coupled}: slots {m:?}");
            for n in 0..8 {
                assert_eq!(out.get16(crate::dho::adc::CalAdc::off_at(3, n)), hw.o[n]);
            }
        }
    }

    #[test]
    fn payloads_round_trip() {
        let Some((cal, v)) = unit_cal() else { return };
        let base = crate::dho::calfile::parse(&v).unwrap();
        let b = cal.block(1, 2);
        assert_eq!(vertical_payload(base, &[(1, 2, b)]).unwrap(), base);
        let z = cal.zero_trims(3);
        let zb = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/../local/cal-full/cal_afe_zero.hex")).unwrap();
        let zp = crate::dho::calfile::parse(&zb).unwrap();
        assert_eq!(zero_payload(zp, 3, &z), zp);
    }
}
