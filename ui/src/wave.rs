// Copyright (C) 2026 dekajoule
// SPDX-License-Identifier: GPL-2.0-or-later

//! Waveform sources (demo generator, replay of a captured frame), phosphor (hit-count) maps, measurements.
//! The live FPGA source (oos-fpgad, Phase 4) will plug in as another `Source`.

use crate::board::{board, Board};
use crate::model::*;

/// A state shared with a thread of the board (`HwShared` of the acquisition thread, `LiveShared` of the read-out of
/// `--fpga-live`), locked: the board's one lock helper (`board::lock`), which panics when another holder panicked
/// while it held the lock.
pub(crate) use crate::board::lock as hw;

#[cfg(test)]
mod identity_tests;
mod levels;
mod lines;
mod record;
mod samples;

pub use levels::*;
pub use record::resample as resample_record;
pub use record::{
    avg_points, draw_record, drawn_as_record, edge_near, extremes, near_col, other_slope, places, sw_trig_level,
    to_record, trig_filtered, trig_mean, trig_near_only, trig_point_stands, trigger_point, trigger_point_in, Taken,
};
pub use samples::{Near, Samples};

pub use oos_hal::Rng;

/// One acquisition: samples per channel in volts at the probe tip, sample k at time t0 + k*dt relative to the trigger.
#[derive(Clone)]
pub struct Record {
    pub t0: f64,
    pub dt: f64,
    pub ch: [Vec<f32>; NCH],
    pub triggered: bool,
    /// roll/scan picture before the screen is complete (SINGLE waits for a complete one)
    pub partial: bool,
    /// hardware source: the frame behind the record and the sample range of the screen window, for measurements on
    /// every captured sample (shared, not copied; dropped for the history)
    pub raw: Option<Raw>,
    /// logic analyser lines D0..D15 of the same acquisition (LA on)
    pub la: Option<crate::logic::LaRec>,
    /// the points are min/max pairs (`to_record` peak detect: point 2j the minimum, 2j+1 the maximum of one span)
    pub pairs: bool,
    /// the acquisition's own samples are minimum and maximum in turn: taken in Peak detect below the full rate (at the
    /// full rate there is nothing to detect over). Kept with the record, so a later change of the mode does not
    /// change how it is read.
    pub peak: bool,
    /// the acquisition was taken in the software Average (`wave::avg_points`): a view of it point-samples its samples
    /// at any number a point, no min/max pairs. Kept with the record, so a later change of the mode does not change how
    /// it is drawn.
    pub point_sampled: bool,
    /// Provenance of the acquisition, retained in history after its native frame is dropped.
    pub input: SampleKind,
}

/// What a voltage vector represents. Only samples have a uniform time grid for FFT and phase fits.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum SampleKind {
    #[default]
    Raw,
    Envelope,
    Peak,
    HiRes,
}

impl SampleKind {
    pub fn timing_problem(self) -> Option<&'static str> {
        match self {
            Self::Envelope => Some("Min/max envelope has no sample timing"),
            Self::Peak => Some("Peak min/max has no sample timing"),
            Self::Raw | Self::HiRes => None,
        }
    }
}

impl Record {
    /// Whether the points of `ch` are minimum and maximum in turn (`pairs`, or the samples of `peak`): what reads levels
    /// in time (the decoders) takes the mean of each point and its neighbour (`trig::pair_means`).
    pub fn alternates(&self) -> bool {
        self.pairs || self.peak
    }
}

#[derive(Clone)]
pub struct Raw {
    pub frame: std::sync::Arc<crate::board::Frame>,
    pub i0: usize,
    pub i1: usize,
    /// time of sample i0 relative to the trigger (s)
    pub t0: f64,
    /// Native values already include the acquisition's coupling/filter/invert.
    /// A reconstructed display must not condition those samples a second time.
    pub conditioned: bool,
}

/// State of a hardware segmented recording as the UI sees it (`Source::seg_sync`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SegView {
    pub phase: crate::board::SegPhase,
    pub total: u32,
    pub recorded: u32,
    pub read: u32,
    /// frames of the read-back still in the queue
    pub queued: bool,
}

pub enum Source {
    Demo {
        t: f64,
    },
    Replay {
        words: Vec<u16>,
        xinc: f64,
        yinc: f64,
        yorg: f64,
        yref: f64,
    },
    /// frames from the read-out-only debug source of the board (`Board::live`)
    Live {
        shared: crate::board::LiveShared,
        seen: u64,
        words: Vec<u16>,
        xinc: f64,
        yinc: f64,
        yorg: f64,
        yref: f64,
    },
    /// acquisitions of the board (`Board::spawn`)
    Hw {
        shared: crate::board::HwShared,
        seen: u64,
    },
}

/// What the demo signals show: plain, or with features for the selected trigger type (runts / missing pulses on CH1,
/// composite video on CH2).
#[derive(Clone, Copy)]
pub struct DemoCfg {
    pub runts: bool,
    pub video: Option<oos_dsp::sim::VideoStd>,
    /// bus traffic for the decoder: I2C on CH3 (SDA) / CH4 (SCL), SPI on CH2 (CS) / CH3 (MOSI) / CH4 (CLK)
    pub bus: Option<Proto>,
    /// the generator looped back on these channels (`OOS_DEMO_LOOP`, host tests)
    pub gen: Option<DemoGen>,
}

/// The generator of the model as a demo signal.
#[derive(Clone, Copy)]
pub struct DemoGen {
    mask: u32,
    on: bool,
    wave: usize,
    freq: f64,
    ampl: f64,
    offset: f64,
    duty: f64,
    /// the cable is at the BNC, the demo signals at the probe tip
    probe: [f32; NCH],
}

impl DemoGen {
    fn of(m: &Model) -> Option<DemoGen> {
        static LOOP: std::sync::OnceLock<u32> = std::sync::OnceLock::new();
        let mask = *LOOP.get_or_init(|| std::env::var("OOS_DEMO_LOOP").ok().and_then(|v| v.parse().ok()).unwrap_or(0));
        (mask != 0).then_some(DemoGen {
            mask,
            on: m.afg_on,
            wave: m.afg_wave,
            freq: m.afg_freq,
            ampl: m.afg_ampl,
            offset: m.afg_offset,
            duty: m.afg_duty / 100.0,
            probe: std::array::from_fn(|c| m.ch[c].probe),
        })
    }

    fn v(&self, t: f64) -> f64 {
        if !self.on {
            return 0.0;
        }
        let ph = (t * self.freq).rem_euclid(1.0);
        let half = self.ampl / 2.0;
        self.offset
            + half
                * match self.wave {
                    0 => (2.0 * std::f64::consts::PI * ph).sin(),
                    1 | 3 => {
                        if ph < self.duty {
                            1.0
                        } else {
                            -1.0
                        }
                    }
                    2 => 1.0 - 4.0 * (ph - 0.5).abs(),
                    4 => {
                        ((t * 1e9) as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15).rotate_left(17) as f64 / u64::MAX as f64
                            * 2.0
                            - 1.0
                    }
                    5 => 0.0,
                    _ => board().arb_at(ph),
                }
    }
}

impl DemoCfg {
    pub fn of(m: &Model) -> DemoCfg {
        DemoCfg {
            runts: matches!(m.trig_type, TrigType::Runt | TrigType::Timeout),
            video: if m.trig_type == TrigType::Video { Some(m.video_std) } else { None },
            bus: if m.dec_on && m.dec_proto != Proto::UART { Some(m.dec_proto) } else { None },
            gen: DemoGen::of(m),
        }
    }
}

/// Demo bus traffic, repeated: I2C 400 kHz (write 0x50 [00 42], repeated start, read [4F 53] = "OS") every 200 us;
/// SPI mode 0, 2 MHz, words 9F/FF 00/1F 00/40 every 50 us.
fn demo_bus() -> &'static (oos_dsp::sim::Logic, oos_dsp::sim::Logic, [oos_dsp::sim::Logic; 4]) {
    use oos_dsp::sim::{i2c_logic, spi_logic, I2cXfer};
    static BUS: std::sync::OnceLock<(oos_dsp::sim::Logic, oos_dsp::sim::Logic, [oos_dsp::sim::Logic; 4])> =
        std::sync::OnceLock::new();
    BUS.get_or_init(|| {
        let (sda, scl) = i2c_logic(
            &[
                I2cXfer { addr: 0x50, read: false, data: vec![0x00, 0x42], repeated: false, stop: false },
                I2cXfer { addr: 0x50, read: true, data: vec![0x4f, 0x53], repeated: true, stop: true },
            ],
            400e3,
            0.0,
            3.3,
        );
        let spi = spi_logic(&[(0x9f, 0xff), (0x00, 0x1f), (0x00, 0x40)], 8, 0, 2e6, 0.0, 3.3);
        (sda, scl, spi)
    })
}

fn demo_signal(cfg: DemoCfg, ch: usize, t: f64) -> f64 {
    use std::f64::consts::PI;
    if let Some(g) = cfg.gen {
        // the cable is what the channel sees, nothing else
        return if g.mask & 1 << ch != 0 { g.v(t) * g.probe[ch] as f64 } else { 0.0 };
    }
    // a protocol module: its demo lines on the channels of its setup
    if let Some(Proto::Module(i)) = cfg.bus {
        if let Some(d) = crate::protocols::demo(i) {
            let s = crate::protocols::get(i).setup();
            if let Some(f) = (0..4).find(|&r| s.src[r] == Some(ch)).and_then(|r| d.lines[r].as_ref()) {
                return f(t.rem_euclid(d.period));
            }
        }
    }
    match ch {
        0 => {
            // probe compensation square, 1 kHz, 0..2.5 V, RC edges; with runts: every 5th pulse only 45 % high
            let k = (t * 1000.0).floor() as i64;
            let ph = (t * 1000.0).rem_euclid(1.0);
            let tau = 1.2e-6 * 1000.0; // in periods
            let h = if cfg.runts && k.rem_euclid(5) == 2 { 0.45 } else { 1.0 };
            if ph < 0.5 {
                2.5 * h * (1.0 - (-ph / tau).exp())
            } else {
                2.5 * h * (-(ph - 0.5) / tau).exp()
            }
        }
        1 => match cfg.video {
            Some(v) => oos_dsp::sim::video(v, t),
            None => {
                let w = 2.0 * PI * 10e3 * t;
                1.0 * w.sin() + 0.08 * (3.0 * w).sin()
            }
        },
        2 => {
            // UART 115200 8N1, 0 / 3.3 V, idle high, sending "OOS 0.1 " in a loop with one idle byte between strings
            const MSG: &[u8] = b"OOS 0.1 ";
            let bit = 1.0 / 115200.0;
            let nb = (t / bit).floor() as i64;
            let frame = nb.div_euclid(10);
            let pos = nb.rem_euclid(10);
            let k = frame.rem_euclid(MSG.len() as i64 + 1) as usize;
            let hi = if k == MSG.len() {
                true
            } else {
                match pos {
                    0 => false,
                    9 => true,
                    p => (MSG[k] >> (p - 1)) & 1 == 1,
                }
            };
            // finite edge rate: 150 ns transitions
            let within = (t / bit - nb as f64) * bit;
            let edge = (within / 150e-9).min(1.0);
            let v = if hi { 3.3 } else { 0.0 };
            let prev_hi = {
                let nb2 = nb - 1;
                let fr2 = nb2.div_euclid(10);
                let p2 = nb2.rem_euclid(10);
                let k2 = fr2.rem_euclid(MSG.len() as i64 + 1) as usize;
                if k2 == MSG.len() {
                    true
                } else {
                    match p2 {
                        0 => false,
                        9 => true,
                        p => (MSG[k2] >> (p - 1)) & 1 == 1,
                    }
                }
            };
            let pv = if prev_hi { 3.3 } else { 0.0 };
            pv + (v - pv) * edge
        }
        _ => {
            // PWM 20 kHz with slowly sweeping duty and ringing after the edges
            let f = 20e3;
            let duty = 0.5 + 0.3 * (2.0 * PI * 0.2 * t).sin();
            let ph = (t * f).rem_euclid(1.0);
            let hi = ph < duty;
            let since = if hi { ph } else { ph - duty } / f;
            let ring = 0.35 * (-since / 0.4e-6).exp() * (2.0 * PI * 8e6 * since).cos();
            if hi {
                3.3 + ring
            } else {
                -ring
            }
        }
    }
}

const NOISE: [f32; NCH] = {
    let base = [0.012, 0.006, 0.010, 0.015];
    let mut n = [0.0; NCH];
    let mut i = 0;
    while i < NCH {
        n[i] = base[i % 4];
        i += 1;
    }
    n
};

/// Demo logic lines at time t, bit n = Dn, matching the analog demo: D0-D7 an 8-bit counter at 100 kHz, D8 the UART
/// of CH3 ("OOS 0.1 ", 115200 baud), D9-D11 SPI (CS, CLK, MOSI; mode 0, 2 MHz), D12/D13 I2C (SCL, SDA; 400 kHz), D14
/// the 1 kHz square of CH1, D15 the 20 kHz PWM of CH4. Thresholds at half the logic level.
fn demo_la(t: f64) -> u16 {
    let plain = DemoCfg { runts: false, video: None, bus: None, gen: None };
    let (sda, scl, spi) = demo_bus();
    let mut w = (t * 100e3).floor().rem_euclid(256.0) as u16;
    let ts = t.rem_euclid(50e-6);
    let ti = t.rem_euclid(200e-6);
    for (n, v, thr) in [
        (8, demo_signal(plain, 2, t), 1.65),
        (9, spi[0].v(ts), 1.65),
        (10, spi[1].v(ts), 1.65),
        (11, spi[2].v(ts), 1.65),
        (12, scl.v(ti), 1.65),
        (13, sda.v(ti), 1.65),
        (14, demo_signal(plain, 0, t), 1.25),
        (15, demo_signal(plain, 3, t), 1.65),
    ] {
        if v > thr {
            w |= 1 << n;
        }
    }
    w
}

/// The record `Source::acquire` makes of a hardware frame: 3600 points across the screen.
pub fn hw_record(m: &Model, f: crate::board::Frame) -> Record {
    let window = m.time_per_div() as f64 * HDIV as f64;
    to_record(&std::sync::Arc::new(f), m, 3600, window, m.delay as f64 - window / 2.0)
}

impl Source {
    /// The hardware applies inversion, coupling and bandwidth itself; the other sources get them from `condition`.
    pub fn is_hw(&self) -> bool {
        matches!(self, Source::Hw { .. })
    }

    /// The made-up signals of the demo: the starting values of the trigger types are made for them.
    pub fn is_demo(&self) -> bool {
        matches!(self, Source::Demo { .. })
    }

    /// Queue one hardware force-trigger pulse; return whether this source accepted the request.
    pub fn force_hw(&self) -> bool {
        if let Source::Hw { shared, .. } = self {
            let mut state = hw(shared);
            state.force = true;
            #[cfg(test)]
            {
                state.force_requests += 1;
            }
            return true;
        }
        false
    }

    /// Stopped: the frames queued after the picture of the STOP are left out as an obsolete view, as RUN leaves them
    /// out (`board::Shared::discard_queue`); none of them is shown before it.
    pub fn hw_stopped(&self) {
        if let Source::Hw { shared, .. } = self {
            hw(shared).discard_queue(crate::board::pipe::Cause::ObsoleteView, crate::board::pipe::counters());
        }
    }

    /// Invalidate work already in flight when CLEAR discards the accepted capture.
    pub fn hw_clear(&self, m: &mut Model) {
        if let Source::Hw { shared, .. } = self {
            let mut g = hw(shared);
            m.hw_stamp = m.hw_stamp.wrapping_add(1);
            publish_hw(&mut g, m, Publish::Stamp);
            g.discard_queue(crate::board::pipe::Cause::ObsoleteView, crate::board::pipe::counters());
            g.stop_view = None;
            g.replay = None;
        }
    }

    /// Publish the acquisition identity and settings before releasing RUN, under the same lock as the hold.
    /// A changed request invalidates records already queued for the preceding settings. A release (RUN or SINGLE after
    /// a STOP) is a new acquisition even with the settings unchanged: it moves the stamp too, so a record of the run
    /// before that reaches the queue after it (the STOP's final read, a batch in flight) is not taken as one of it.
    pub fn hw_hold(
        &self,
        m: &mut Model,
        hold: bool,
        req: u64,
        needs_raw: bool,
        memory_hold: bool,
        publish: impl FnOnce(&Model),
    ) -> bool {
        if let Source::Hw { shared, .. } = self {
            let mut g = hw(shared);
            // The memory latch can hold a fresh source before its first acquisition request.
            if memory_hold {
                publish_afg(&mut g, m);
                (g.hold, g.final_req, g.needs_raw) = (true, req, needs_raw);
                return g.final_ack >= req && g.queue.is_empty();
            }
            let changed = request_moved(&g, m) || (g.want.is_some() && g.needs_raw != needs_raw);
            let released = g.hold && !hold;
            if (changed || released) && g.stamp == m.hw_stamp {
                m.hw_stamp = m.hw_stamp.wrapping_add(1);
            }
            if released || (!hold && g.stamp != m.hw_stamp) {
                g.discard_queue(crate::board::pipe::Cause::ObsoleteView, crate::board::pipe::counters());
            }
            publish_hw(&mut g, m, Publish::Request);
            if !hold {
                (g.stop_view, g.replay) = (None, None);
                publish(m);
            }
            g.needs_raw = needs_raw;
            (g.hold, g.final_req) = (hold, req);
            return g.final_ack >= req && g.queue.is_empty();
        }
        true
    }

    /// The settings of `m` are not those the hardware was last asked for, or `m` runs while the hardware is still held
    /// (a RUN the step has yet to take): the next step's `hw_hold` moves the stamp for them (a request of the raw read
    /// aside). False off the hardware and before the first request.
    pub fn hw_request_moved(&self, m: &Model) -> bool {
        match self {
            Source::Hw { shared, .. } => {
                let g = hw(shared);
                request_moved(&g, m) || (g.want.is_some() && g.hold && m.run == RunState::Run)
            }
            _ => false,
        }
    }

    pub fn name(&self) -> &'static str {
        match self {
            Source::Demo { .. } => "DEMO",
            Source::Replay { .. } => "REPLAY",
            Source::Live { .. } => "FPGA",
            Source::Hw { .. } => "HW",
        }
    }

    /// Signal of channel `ch` sampled n times from t0 with step dt (no trigger), used by auto set-up.
    pub fn probe(&self, ch: usize, t0: f64, dt: f64, n: usize) -> Vec<f32> {
        match self {
            Source::Demo { .. } => (0..n)
                .map(|k| {
                    demo_signal(DemoCfg { runts: false, video: None, bus: None, gen: None }, ch, t0 + k as f64 * dt)
                        as f32
                })
                .collect(),
            Source::Live { words, yinc, yorg, yref, xinc, .. } | Source::Replay { words, yinc, yorg, yref, xinc } => {
                if ch != 0 || words.is_empty() {
                    return vec![0.0; n];
                }
                (0..n)
                    .map(|k| {
                        let i = ((k as f64 * dt) / xinc) as usize % words.len();
                        ((words[i] as f64 - yorg - yref) * yinc) as f32
                    })
                    .collect()
            }
            Source::Hw { shared, .. } => {
                // the latest hardware record of the channel, wrapped around (auto set-up looks at levels and periods)
                let f = hw(shared).frame.clone();
                let v = &f.ch[ch];
                if v.is_empty() {
                    return vec![0.0; n];
                }
                (0..n).map(|k| v[((k as f64 * dt) / f.dt) as usize % v.len()]).collect()
            }
        }
    }

    /// Hardware source: hands the counter set-up the UI wants to the acquisition thread (None: off) and returns the
    /// latest reading; None off the hardware (the counter is then worked out from the records).
    pub fn hw_counter(&self, want: Option<crate::board::CounterWant>) -> Option<Option<crate::board::CounterRead>> {
        if let Source::Hw { shared, .. } = self {
            let mut g = hw(shared);
            g.counter_want = want;
            return Some(g.counter);
        }
        None
    }

    /// Hardware source: why the mask/zone unit is off for the current settings (`Shared::unit_blocked`).
    pub fn hw_unit_blocked(&self) -> Option<String> {
        if let Source::Hw { shared, .. } = self {
            return hw(shared).unit_blocked.clone();
        }
        None
    }

    /// Hardware source: the mask table last loaded (`Shared::mask_table`).
    pub fn hw_mask_table(&self) -> Option<std::sync::Arc<Vec<[u8; 4]>>> {
        if let Source::Hw { shared, .. } = self {
            return hw(shared).mask_table.clone();
        }
        None
    }

    /// Hardware source: hands the zone trigger the UI wants to the acquisition thread (None: off) and returns the latest
    /// reading; None off the hardware, and while the latest reading is of settings the UI has left
    /// (`Shared::readings_stamp`): the UI keeps the one it has.
    pub fn hw_zone(&self, want: Option<crate::board::ZoneWant>) -> Option<Option<crate::board::ZoneRead>> {
        if let Source::Hw { shared, .. } = self {
            let mut g = hw(shared);
            if g.zone_want != want {
                g.zone_want = want;
            }
            return (g.readings_stamp == g.stamp).then_some(g.zone);
        }
        None
    }

    /// Hardware source: hands the mask test the UI wants to the acquisition thread (None: off) and returns the latest
    /// counter reading, and whether it is of the current settings (`Shared::readings_stamp`); None off the hardware.
    /// A reading of settings the UI has left is still returned: the unit's counters are cumulative across a settings
    /// change, so it is the baseline the first current reading is compared with (`Ui::mask_hw_poll`).
    pub fn hw_mask(&self, want: Option<crate::board::MaskWant>) -> Option<(Option<crate::board::MaskRead>, bool)> {
        if let Source::Hw { shared, .. } = self {
            let mut g = hw(shared);
            if g.mask_want != want {
                g.mask_want = want;
            }
            return Some((g.mask, g.readings_stamp == g.stamp));
        }
        None
    }

    /// Hardware source: hands the DVM set-up the UI wants to the acquisition thread (None: off) and returns the latest
    /// reading; None off the hardware.
    pub fn hw_dvm(&self, want: Option<crate::board::DvmWant>) -> Option<Option<crate::board::DvmRead>> {
        if let Source::Hw { shared, .. } = self {
            let mut g = hw(shared);
            g.dvm_want = want;
            return Some(g.dvm);
        }
        None
    }

    /// Hardware source: asks for measure-unit levels (`Shared::levels_want`) and returns the latest answer; None for
    /// other sources.
    pub fn hw_levels(
        &self,
        want: Option<(u64, u64, u32)>,
    ) -> Option<Option<(u64, [Option<crate::board::ChLevels>; 4])>> {
        if let Source::Hw { shared, .. } = self {
            let mut g = hw(shared);
            g.levels_want = want;
            return Some(g.levels);
        }
        None
    }

    /// Hardware source: asks for one raw measure-unit run (`Shared::slots_want`) and returns the latest answer; None
    /// for other sources.
    pub fn hw_slots(&self, want: u64) -> Option<Option<crate::board::SlotDump>> {
        if let Source::Hw { shared, .. } = self {
            let mut g = hw(shared);
            g.slots_want = Some(want);
            return Some(g.slots);
        }
        None
    }

    /// Hardware source with `trig.hw_status = on`: the latest trigger status of a batch (`Shared::trig_fired`); None
    /// while it is of settings the UI has left (`Shared::readings_stamp`).
    pub fn hw_trig_fired(&self) -> Option<(u64, Option<bool>)> {
        if let Source::Hw { shared, .. } = self {
            let g = hw(shared);
            return g.trig_fired.filter(|_| g.readings_stamp == g.stamp);
        }
        None
    }

    /// Hardware source: FPGA version (0 = not reached) and the latest XADC reading (die degC, VCCINT V).
    pub fn hw_board(&self) -> Option<(u32, Option<(f32, f32)>)> {
        if let Source::Hw { shared, .. } = self {
            let g = hw(shared);
            return Some((g.fpga_version, g.xadc));
        }
        None
    }

    /// Sample rate and points per channel of the latest hardware frame (the model's numbers are the stock system's
    /// choice for Auto depth; the hardware source reads a shorter live record).
    pub fn hw_rate_depth(&self) -> Option<(f64, usize)> {
        if let Source::Hw { shared, .. } = self {
            let g = hw(shared);
            let n = g.frame.ch.iter().map(|c| c.len()).max().unwrap_or(0);
            if g.frame.seq > 0 && g.frame.acq.1 > 0 {
                return Some(g.frame.acq);
            }
            if g.frame.seq > 0 && g.frame.dt > 0.0 && n > 0 {
                return Some((1.0 / g.frame.dt, n));
            }
        }
        None
    }

    /// Applied acquisition depth, or the model preview before hardware accepts a frame.
    /// Returns None in Roll and Scan, even while the last accepted frame is still a fixed acquisition.
    /// A streaming frame has no applied acquisition depth; its buffer length is only a display window.
    pub fn applied_depth(&self, m: &Model) -> Option<u64> {
        if board().slow_mode(m) != crate::board::Slow::Off {
            return None;
        }
        if let Source::Hw { shared, .. } = self {
            let g = hw(shared);
            if g.frame.seq > 0 {
                return (g.frame.acq.1 > 0).then_some(g.frame.acq.1 as u64);
            }
        }
        Some(m.srate_depth().1)
    }

    /// Sample rate and depth as the top bar shows them: of the hardware when it runs, else the model's choice.
    pub fn rate_depth(&self, m: &Model) -> (f64, u64) {
        self.hw_rate_depth().map(|(r, n)| (r, n as u64)).unwrap_or_else(|| m.srate_depth())
    }

    /// Hardware segments: tells the thread the recording number and whether the acquisition runs; returns phase,
    /// segments asked for, recorded and read back, and whether frames are still queued. None without the hardware
    /// source.
    pub fn seg_sync(&self, run: u64, running: bool) -> Option<SegView> {
        let Source::Hw { shared, .. } = self else { return None };
        let mut g = hw(shared);
        (g.seg.run, g.seg.running) = (run, running);
        let current = g.seg.done_run == run;
        Some(SegView {
            phase: if current { g.seg.phase } else { crate::board::SegPhase::Idle },
            total: g.seg.total,
            recorded: g.seg.recorded,
            read: g.seg.read,
            queued: !g.queue.is_empty(),
        })
    }

    /// Hardware segments: the trigger times read back so far (seconds since the first trigger).
    pub fn seg_times(&self) -> Vec<Option<f64>> {
        match self {
            Source::Hw { shared, .. } => hw(shared).seg.times.clone(),
            _ => Vec::new(),
        }
    }

    /// Hardware segments: asks the thread to play segment `k`; `seg_shown` delivers it.
    pub fn seg_request(&self, k: u32) {
        if let Source::Hw { shared, .. } = self {
            let mut g = hw(shared);
            (g.seg.want, g.seg.shown) = (Some(k), None);
        }
    }

    /// Hardware segments: the segment asked for with `seg_request`, as a record for the screen.
    pub fn seg_shown(&self, m: &Model) -> Option<(u32, Record)> {
        let Source::Hw { shared, .. } = self else { return None };
        let (k, f) = hw(shared).seg.shown.take()?;
        let window = m.time_per_div() as f64 * HDIV as f64;
        Some((k, to_record(&std::sync::Arc::new(f), m, 3600, window, m.delay as f64 - window / 2.0)))
    }

    /// Hardware source in STOP: the view shown (time per div, delay; None: none to read for), and the frame the
    /// thread has read again from the stored record for it, if a new one came (`board::Shared::stop_view`). A frame
    /// read under another stamp (a settings change or a Clear meanwhile), or with no view shown, is dropped, its charge
    /// given back. One of the current stamp read for another view is left in `replay`: the screen may come back to
    /// that view before the thread's next pass (the thread has it as read), and the thread replaces it once it reads
    /// the view shown.
    pub fn hw_stop(&mut self, view: Option<(f64, f64)>) -> Option<crate::board::Frame> {
        if let Source::Hw { shared, .. } = self {
            let mut g = hw(shared);
            g.stop_view = view;
            let stamp = g.stamp;
            return match g.replay.take() {
                Some(r) if r.stamp == stamp && view == Some(r.view) => Some(r.into_frame()),
                Some(r) if r.stamp == stamp && view.is_some() => {
                    g.replay = Some(r);
                    None
                }
                _ => None,
            };
        }
        None
    }

    /// Hardware source: every frame of a batch decoded again (the record path, which takes them one by one).
    pub fn hw_take_all(&mut self) {
        if let Source::Hw { shared, .. } = self {
            hw(shared).take = 0;
        }
    }

    /// Hardware source: frames decoded and frames dropped unseen so far (`board::Shared`).
    pub fn hw_frames(&self) -> Option<(u64, u64)> {
        match self {
            Source::Hw { shared, .. } => shared.lock().ok().map(|g| (g.decoded, g.dropped + g.queue.full)),
            _ => None,
        }
    }

    /// Hardware source: the queued frames in flight (`board::Shared::queued`); 0 for the other sources.
    pub fn hw_queued(&self) -> u64 {
        match self {
            Source::Hw { shared, .. } => hw(shared).queued(),
            _ => 0,
        }
    }

    /// Hardware source: takes the queued frames but the newest one, oldest first and at most the queue's bound
    /// `board::QUEUE_MAX` (the fast display path draws them; the newest stays for `acquire`, which makes the full
    /// record for measurements, decoding and history). Those of settings the screen has left are dropped and counted
    /// as an obsolete view (`drain_queue`); none is left out for the screen's pace.
    pub fn drain_newest(&mut self) -> Vec<crate::board::Frame> {
        if let Source::Hw { shared, .. } = self {
            return drain_queue(&mut hw(shared), crate::board::QUEUE_MAX, crate::board::pipe::counters());
        }
        Vec::new()
    }

    /// One acquisition for the current settings, or None if Normal/Single mode found no trigger.
    pub fn acquire(&mut self, m: &Model, dt_wall: f64, rng: &mut Rng) -> Option<Record> {
        self.acquire_impl(m, dt_wall, rng, false)
    }

    /// Full-depth demo acquisition, called only by the bounded demo worker.
    pub(crate) fn acquire_full_demo(&mut self, m: &Model, dt_wall: f64, rng: &mut Rng) -> Option<Record> {
        self.acquire_impl(m, dt_wall, rng, true)
    }

    fn acquire_impl(&mut self, m: &Model, dt_wall: f64, rng: &mut Rng, full_demo: bool) -> Option<Record> {
        let tdiv = m.hw_time_per_div() as f64;
        let (window, n) = if full_demo && matches!(self, Source::Demo { .. }) {
            let (rate, points) = m.srate_depth();
            (points as f64 / rate, points as usize)
        } else {
            (tdiv * HDIV as f64, 3600usize)
        };
        let dt = window / n as f64;
        let t_first = m.delay as f64 - window / 2.0; // relative to the trigger
        let level = m.trig_level as f64;
        if let Source::Hw { shared, seen } = self {
            return acquire_hw(m, shared, seen);
        }
        if let Source::Live { shared, seen, words, xinc, yinc, yorg, yref } = self {
            let g = hw(shared);
            if g.0 == *seen || g.1.is_empty() {
                return None; // no new frame
            }
            *seen = g.0;
            *words = g.1.clone();
            drop(g);
            let mut tmp =
                Source::Replay { words: std::mem::take(words), xinc: *xinc, yinc: *yinc, yorg: *yorg, yref: *yref };
            let r = tmp.acquire(m, dt_wall, rng);
            if let Source::Replay { words: w, .. } = tmp {
                *words = w;
            }
            return r;
        }
        let g = ScreenGrid { window, n, dt, t_first, level };
        match self {
            Source::Demo { t } => acquire_demo(m, t, dt_wall, rng, &g),
            Source::Replay { words, xinc, yinc, yorg, yref } => {
                acquire_replay(m, &g, words, *xinc, *yinc, *yorg, *yref)
            }
            Source::Live { .. } | Source::Hw { .. } => None, // handled above
        }
    }
}

/// The screen grid of one acquisition: window, points, spacing, first time from the trigger, trigger level.
struct ScreenGrid {
    window: f64,
    n: usize,
    dt: f64,
    t_first: f64,
    level: f64,
}

/// The request of `m` differs from the one published last (`publish_hw`), the raw read aside: `Source::hw_hold` moves
/// the stamp for it, and `Source::hw_request_moved` tells a reader before that step.
fn request_moved(g: &crate::board::Shared, m: &Model) -> bool {
    g.want.is_some()
        && (g.want.as_ref() != Some(&board().want(m))
            || g.slow != board().slow_mode(m)
            || g.cores != m.cores
            || (0..gen_count()).any(|i| g.afg[i] != Some(board().gen(&m.gen_ch(i)))))
}

/// What `publish_hw` hands to the acquisition thread.
#[derive(Clone, Copy)]
enum Publish {
    /// The whole request of `m`: its settings with the stamp `Source::hw_hold` decided on.
    Request,
    /// Only the stamp CLEAR moved: the settings stay those `hw_hold` published last (a mixed-bus candidate is not `m`).
    Stamp,
}

/// The settings and identity that the hardware consumes as one request; the caller owns the shared lock. The one writer
/// of `Shared::want` and `Shared::stamp` (`identity_tests` holds the rest of `ui/src` to reading them):
/// `Source::hw_hold` decides whether a changed request moves the stamp and publishes it, the step's `acquire_hw`
/// publishes the request of `m` again, CLEAR only the stamp it moved.
fn publish_hw(g: &mut crate::board::Shared, m: &Model, what: Publish) {
    g.stamp = m.hw_stamp;
    if let Publish::Stamp = what {
        return;
    }
    g.want = Some(board().want(m));
    g.deep_raw = crate::deepmeas::want(m);
    g.slow = board().slow_mode(m);
    g.cores = m.cores;
    g.avg_clear = m.hw_avg_clear;
    publish_afg(g, m);
}

fn publish_afg(g: &mut crate::board::Shared, m: &Model) {
    for i in 0..gen_count() {
        g.afg[i] = Some(board().gen(&m.gen_ch(i)));
    }
}

/// A hardware acquisition: the newest frame of the board thread, or None.
fn acquire_hw(m: &Model, shared: &crate::board::HwShared, seen: &mut u64) -> Option<Record> {
    let mut g = hw(shared);
    publish_hw(&mut g, m, Publish::Request);
    (g.stop_view, g.replay) = (None, None);
    // Only records of this accepted request can become a capture.
    // SINGLE takes nothing from before the key press
    let fresh = g.pop_current(m.hw_stamp, crate::board::pipe::counters());
    let Some(f) = fresh else {
        // a SINGLE scan is complete and SINGLE was pressed again: next sweep
        if g.halted {
            g.halted = false;
            g.rearm = true;
        }
        return None;
    };
    *seen = f.seq;
    drop(g);
    Some(hw_record(m, f))
}

/// A demo acquisition at the wall time `t`, triggered in software; None when Normal/Single finds no trigger.
fn acquire_demo(m: &Model, t: &mut f64, dt_wall: f64, rng: &mut Rng, g: &ScreenGrid) -> Option<Record> {
    let ScreenGrid { window, n, dt, t_first, .. } = *g;
    *t += dt_wall;
    let start = *t + rng.uniform() * 1e-3;
    // software trigger (oos-dsp) on the noise-free signals of the channels the trigger reads, sampled finely
    // enough for the trigger's time condition and long enough to decide it
    let cfg = DemoCfg::of(m);
    let found = demo_trigger(m, cfg, start, window, dt);
    let (ttrig, triggered) = match found {
        Some(tt) => (tt, true),
        None => {
            if m.trig_mode != TrigMode::Auto {
                return None;
            }
            (start, false)
        }
    };
    // trigger jitter of a real ADC: +-0.3 sample
    let jitter = (rng.uniform() - 0.5) * 0.6 * dt.min(8e-10);
    let mut chs: [Vec<f32>; NCH] = Default::default();
    for c in 0..NCH {
        if !m.ch[c].on {
            continue;
        }
        let mut v = Vec::with_capacity(n);
        let noise =
            NOISE[c] * if m.acq == AcqMode::HiRes { 0.3 } else { 1.0 } * if cfg.gen.is_some() { 0.02 } else { 1.0 };
        let (bias, skew) = (m.ch[c].bias, m.ch[c].skew as f64);
        for k in 0..n {
            let tk = ttrig + jitter + t_first + k as f64 * dt;
            v.push(demo_signal(cfg, c, tk - skew) as f32 - bias + noise * rng.gauss());
        }
        chs[c] = v;
    }
    // the 16 logic lines over the same window, finer than the analog points (bus-style bands show)
    let la = m.la_on().then(|| {
        let nl = crate::logic::DEMO_SAMPLES;
        let dl = window / nl as f64;
        let words = (0..nl).map(|k| demo_la(ttrig + jitter + t_first + k as f64 * dl)).collect();
        crate::logic::LaRec { words: std::sync::Arc::new(words), t0: t_first, dt: dl }
    });
    Some(Record {
        t0: t_first,
        dt,
        ch: chs,
        triggered,
        partial: false,
        raw: None,
        la,
        pairs: false,
        peak: false,
        point_sampled: false,
        input: Default::default(),
    })
}

/// Where the demo signals from `start` trigger, in seconds; None when they do not.
fn demo_trigger(m: &Model, cfg: DemoCfg, start: f64, window: f64, dt: f64) -> Option<f64> {
    let used = m.trig_channels();
    let span = window * 1.5 + crate::trig::span(m);
    let mut dts = dt.min(crate::trig::feature(m)).max(1e-9);
    let mut ns = (span / dts).ceil() as usize;
    if ns > 400_000 {
        ns = 400_000;
        dts = span / ns as f64;
    }
    let ns = ns.max(64);
    let bufs: Vec<Vec<f32>> = (0..NCH)
        .map(|c| {
            if !used[c] {
                return Vec::new();
            }
            let sg = if m.ch[c].invert { -1.0 } else { 1.0 };
            let (bias, skew) = (m.ch[c].bias as f64, m.ch[c].skew as f64);
            (0..ns).map(|k| (sg * (demo_signal(cfg, c, start + k as f64 * dts - skew) - bias)) as f32).collect()
        })
        .collect();
    let hyst: [f32; NCH] = std::array::from_fn(|c| 0.1 * m.ch[c].volts_per_div());
    let inp = oos_dsp::trigger::Input { ch: std::array::from_fn(|c| &bufs[c][..]), dt: dts, hyst };
    // a pattern with D lines: 1 where the demo lines and the channels match; the same trigger type on this one
    // wave then gives the begin of the pattern, or its time condition for a duration trigger
    let la_pat = m.pat_on_la().then(|| demo_la_pattern(m, &bufs, start, dts, ns));
    match m.trig_line() {
        _ if la_pat.is_some() => la_pat.flatten(),
        // protocol trigger on LA lines: the decoder over the demo lines
        _ if m.bus_on_la() => {
            let lines: Vec<u16> = (0..ns).map(|k| demo_la(start + k as f64 * dts)).collect();
            crate::trig::points(m, &crate::trig::decode_la(m, &lines, dts).unwrap_or_default()).first().copied()
        }
        // LA line: 0 / 1 samples of the demo line, the same trigger on them at level 0.5
        Some(n) => {
            let line: Vec<f32> = (0..ns).map(|k| (demo_la(start + k as f64 * dts) >> n & 1) as f32).collect();
            let e: [f32; 0] = [];
            let inp = oos_dsp::trigger::Input {
                ch: std::array::from_fn(|c| if c == 0 { &line[..] } else { &e[..] }),
                dt: dts,
                hyst: [0.1; NCH],
            };
            let mut s = m.clone();
            (s.trig_la, s.trig_src, s.trig_level) = (None, 0, 0.5);
            oos_dsp::trigger::find_first(&s.trigger(), &inp, 0.0)
        }
        None => crate::trig::find_first(m, &inp, 0.0),
    }
    .map(|i| start + i * dts)
}

/// Where a pattern with D lines begins (or its duration condition holds) in the demo, in samples of `dts`.
fn demo_la_pattern(m: &Model, bufs: &[Vec<f32>], start: f64, dts: f64, ns: usize) -> Option<f64> {
    use oos_dsp::trigger::Trigger;
    let hit: Vec<f32> = (0..ns)
        .map(|k| {
            let w = demo_la(start + k as f64 * dts);
            let ch = (0..NCH).all(|c| match m.pat[c] {
                Bit::H => bufs[c].get(k).is_some_and(|&v| v > m.pat_levels[c]),
                Bit::L => bufs[c].get(k).is_some_and(|&v| v <= m.pat_levels[c]),
                _ => true,
            });
            (ch && crate::logic::pattern_is(w, &m.pat_la)) as u8 as f32
        })
        .collect();
    let e: [f32; 0] = [];
    let inp = oos_dsp::trigger::Input {
        ch: std::array::from_fn(|c| if c == 0 { &hit[..] } else { &e[..] }),
        dt: dts,
        hyst: [0.1; NCH],
    };
    let bits = std::array::from_fn(|i| if i == 0 { Bit::H } else { Bit::X });
    let t = match m.when() {
        Some(when) if m.trig_type == TrigType::Duration => Trigger::Duration { bits, levels: [0.5; NCH], when },
        _ => Trigger::Pattern { bits, levels: [0.5; NCH] },
    };
    oos_dsp::trigger::find_first(&t, &inp, 0.0)
}

/// A replay acquisition: the stored CH1 record, triggered in software and resampled onto the screen grid.
fn acquire_replay(
    m: &Model,
    g: &ScreenGrid,
    words: &[u16],
    xinc: f64,
    yinc: f64,
    yorg: f64,
    yref: f64,
) -> Option<Record> {
    let ScreenGrid { n, dt, t_first, level, .. } = *g;
    let mut volts: Vec<f32> = words.iter().map(|&w| ((w as f64 - yorg - yref) * yinc) as f32).collect();
    condition(m, 0, &mut volts, xinc);
    // software trigger (oos-dsp) on the stored samples; only CH1 is stored, other sources: edge on CH1
    let trig = if m.trig_channels().iter().enumerate().all(|(c, &u)| !u || c == 0) {
        m.trigger()
    } else {
        oos_dsp::trigger::Trigger::Edge { src: 0, slope: oos_dsp::trigger::Slope::Rising, level: level as f32 }
    };
    let e: [f32; 0] = [];
    let inp = oos_dsp::trigger::Input {
        ch: std::array::from_fn(|c| if c == 0 { &volts[..] } else { &e[..] }),
        dt: xinc,
        hyst: [0.1 * m.ch[0].volts_per_div(); NCH],
    };
    let ti = oos_dsp::trigger::find_first(&trig, &inp, 0.0);
    let triggered = ti.is_some();
    let ti = ti.unwrap_or(volts.len() as f64 / 2.0);
    // resample the stored record onto the screen grid (linear interpolation)
    let mut v = Vec::with_capacity(n);
    for k in 0..n {
        let ts = t_first + k as f64 * dt; // relative to trigger
        let x = ti + ts / xinc;
        if x < 0.0 || x >= (volts.len() - 1) as f64 {
            v.push(f32::NAN);
        } else {
            let i = x as usize;
            let f = (x - i as f64) as f32;
            v.push(volts[i] * (1.0 - f) + volts[i + 1] * f);
        }
    }
    let mut chs: [Vec<f32>; NCH] = Default::default();
    chs[0] = v;
    let mut native: [Vec<f32>; NCH] = Default::default();
    native[0] = volts;
    let basic = std::array::from_fn(|c| crate::board::BasicStats::of(&native[c]));
    let native_len = native[0].len();
    let frame = std::sync::Arc::new(crate::board::Frame {
        reread: false,
        origin: None,
        drawn: false,
        full_rate: false,
        range: Default::default(),
        seq: 1,
        dt: xinc,
        pre: ti.round().clamp(0.0, native_len.saturating_sub(1) as f64) as usize,
        ch: native,
        roll: false,
        envelope: false,
        scan: false,
        partial: false,
        acq: (1.0 / xinc, native_len),
        stamp: 0,
        captured: None,
        basic,
        la: None,
        fixed_ti: None,
        hw_avg: false,
    });
    let raw = Some(Raw { frame, i0: 0, i1: native_len, t0: -ti * xinc, conditioned: true });
    Some(Record {
        t0: t_first,
        dt,
        ch: chs,
        triggered,
        partial: false,
        raw,
        la: None,
        pairs: false,
        peak: false,
        point_sampled: false,
        input: Default::default(),
    })
}

/// Applies coupling, bandwidth limit and inversion to a record channel (display path).
pub fn condition(m: &Model, c: usize, v: &mut [f32], dt: f64) {
    let ch = &m.ch[c];
    match ch.coupling {
        Coupling::Gnd => v.iter_mut().for_each(|x| *x = 0.0),
        Coupling::Ac => {
            let finite: Vec<f32> = v.iter().copied().filter(|x| x.is_finite()).collect();
            if !finite.is_empty() {
                let mean = finite.iter().sum::<f32>() / finite.len() as f32;
                v.iter_mut().for_each(|x| *x -= mean);
            }
        }
        Coupling::Dc | Coupling::Dc50 => {}
    }
    if ch.bw == BW_20M {
        let a = (1.0 - (-2.0 * std::f64::consts::PI * 20e6 * dt).exp()) as f32;
        let mut y = v.first().copied().unwrap_or(0.0);
        for x in v.iter_mut() {
            if x.is_finite() {
                y += a * (*x - y);
                *x = y;
            }
        }
    }
    if ch.invert {
        v.iter_mut().for_each(|x| *x = -*x);
    }
}

/// What the picture needs before the first record of a screen step goes into it (`Phosphor::renew`). A step without
/// a record leaves the picture as it is, so the newest record is never faded before the next one comes (#441).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Renew {
    /// nothing: infinite persistence, or done for this step
    Keep,
    /// replaced: minimum persistence, or a setting changed
    Clear,
    /// timed persistence: multiplied by this factor, for the time since the last record
    Decay(f32),
}

/// Hit-count maps (one per channel) of the waveform area: the digital phosphor.
pub struct Phosphor {
    pub w: usize,
    pub h: usize,
    pub map: [Vec<u16>; NCH],
}

impl Phosphor {
    pub fn new(w: usize, h: usize) -> Phosphor {
        Phosphor { w, h, map: Default::default() }.init()
    }
    fn init(mut self) -> Phosphor {
        for c in 0..NCH {
            self.map[c] = vec![0; self.w * self.h];
        }
        self
    }
    pub fn clear(&mut self) {
        for m in self.map.iter_mut() {
            m.iter_mut().for_each(|x| *x = 0);
        }
    }
    /// Does what the picture needs before the first record of a screen step goes into it.
    pub fn renew(&mut self, r: Renew) {
        match r {
            Renew::Keep => {}
            Renew::Clear => self.clear(),
            Renew::Decay(f) => self.decay(f),
        }
    }

    /// Multiplies every count by f (0..1), rounded down. Only the blocks of a map that hold a count are changed
    /// (`oos_dsp::counts::decay_lit`, equal to the per-pixel reference): under timed persistence this runs on every
    /// step with a record, over the maps of every channel.
    pub fn decay(&mut self, f: f32) {
        let k = (f.clamp(0.0, 1.0) * 65536.0) as u32;
        for m in self.map.iter_mut() {
            oos_dsp::counts::decay_lit(m, k);
        }
    }

    /// Halves every count (non-zero counts stay >= 1, so rare hits survive): keeps the density ratios when the
    /// counts approach saturation under long persistence. Over the blocks that hold a count, as `decay`.
    pub fn halve(&mut self) {
        for m in self.map.iter_mut() {
            oos_dsp::counts::halve_lit(m);
        }
    }

    /// Highest sum of the maps of the channels in `on` at one pixel (colour grade).
    pub fn merged_max(&self, on: [bool; NCH]) -> u32 {
        let maps: Vec<&[u16]> = (0..NCH).filter(|&c| on[c]).map(|c| self.map[c].as_slice()).collect();
        match maps.len() {
            0 => 0,
            1 => maps[0].iter().copied().max().unwrap_or(0) as u32,
            _ => (0..self.w * self.h).map(|i| maps.iter().map(|m| m[i] as u32).sum::<u32>()).max().unwrap_or(0),
        }
    }

    /// Draws a record channel into the map: the segments between two samples add `w` to the pixels they cover, the
    /// connected segments in one column once (one span a column, as the dense path puts it), so the brightness follows
    /// how often the trace passes like on an analog/digital-phosphor screen. Display
    /// options: dots (`Model::dots`, one pixel per sample) and per-sample brightness weights 0..1 (Z input).
    /// `pairs` (`Record::pairs`): with dots, each min/max pair is one vertical span, since it stands for every sample
    /// between its extremes; two dots would drop the edges of a slow time base. Returns the rows it added to
    /// (`draw_trace`).
    #[allow(clippy::too_many_arguments)] // a record's parts as each caller holds them, not always a `Record`
    pub fn draw_ex(
        &mut self,
        c: usize,
        m: &Model,
        view: (f32, f32),
        rec_t0: f64,
        dt: f64,
        v: &[f32],
        w: u16,
        z: Option<&[f32]>,
        pairs: bool,
    ) -> std::ops::Range<usize> {
        let (pw, ph) = (self.w, self.h);
        draw_trace(&mut self.map[c], pw, ph, 0, &Trace { c, m, view, rec_t0, dt, v, w, z, pairs })
    }
}

/// The arguments of `Phosphor::draw_ex` (a channel's points and how to draw them) for `draw_trace` and `trace_columns`.
#[derive(Clone, Copy)]
pub struct Trace<'a> {
    pub c: usize,
    pub m: &'a Model,
    pub view: (f32, f32),
    pub rec_t0: f64,
    pub dt: f64,
    pub v: &'a [f32],
    pub w: u16,
    pub z: Option<&'a [f32]>,
    pub pairs: bool,
}

impl<'a> Trace<'a> {
    /// Channel `c` of `rec` at the time base of `m`, weight `FAST_WEIGHT` a point: how the fast path draws a screen
    /// record.
    pub fn record(c: usize, m: &'a Model, rec: &'a Record) -> Self {
        let (view, w) = ((m.time_per_div(), m.delay), crate::fastdraw::FAST_WEIGHT);
        Trace { c, m, view, rec_t0: rec.t0, dt: rec.dt, v: &rec.ch[c], w, z: None, pairs: rec.pairs }
    }
}

/// `Phosphor::draw_ex` on one band of one channel's map (`pw` x `ph`, row-major): `band` holds the rows `r_lo` ..
/// `r_lo + band.len() / pw` (the whole map: `r_lo` 0). Returns the rows of the map it added to, from the first to the
/// last (empty when none): the map is unchanged outside them (the drawers' dirty fold, `drawpipe::fold`).
pub fn draw_trace(band: &mut [u16], pw: usize, ph: usize, r_lo: usize, t: &Trace) -> std::ops::Range<usize> {
    let (b0, b1) = (r_lo as i32, (r_lo + band.len() / pw.max(1)).min(ph) as i32);
    let wi = pw as i32;
    let (mut lo, mut hi) = (i32::MAX, i32::MIN);
    trace_columns(pw, ph, t, (0, wi), |cx, r0, r1, w| {
        let (a, b) = (r0.max(b0), r1.min(b1 - 1));
        if a > b {
            return;
        }
        (lo, hi) = (lo.min(a), hi.max(b));
        if a == b {
            // a dot, or a flat piece of a line: one pixel
            let idx = ((a - b0) * wi + cx) as usize;
            band[idx] = band[idx].saturating_add(w);
            return;
        }
        for r in a..=b {
            let idx = ((r - b0) * wi + cx) as usize;
            band[idx] = band[idx].saturating_add(w);
        }
    });
    if lo > hi {
        0..0
    } else {
        lo as usize..hi as usize + 1
    }
}

/// What the point columns of `trace_columns` depend on: the record's time grid, the view and the width.
#[derive(Clone, Copy, PartialEq)]
struct XKey {
    t0: u64,
    dt: u64,
    view: (u32, u32),
    pw: usize,
    n: usize,
}

/// The point columns of `trace_columns` for one key: the columns, their floors, and where they never decrease the plan
/// of the lines of the view (`oos_dsp::lines`).
type Columns = (Option<XKey>, Vec<f32>, Vec<i32>, Option<oos_dsp::lines::Plan>);

thread_local! {
    static XS: std::cell::RefCell<Columns> = const { std::cell::RefCell::new((None, Vec::new(), Vec::new(), None)) };
}

/// The pixels of a trace on a `pw` x `ph` map, column by column: `put(column, first row, last row, weight)` for every
/// vertical span (rows within the map, first <= last), only for the columns `cols.0 .. cols.1`. Line segments from
/// point to point, or one pixel a point with `Model::dots`; `z` scales the weight per point (Z input). With `pairs`
/// (`v` holds min/max pairs) and dots, each pair is one span from its minimum to its maximum over the columns it
/// covers: two dots would lose the edges of a square at slow time bases.
pub fn trace_columns(pw: usize, ph: usize, t: &Trace, cols: (i32, i32), mut put: impl FnMut(i32, i32, i32, u16)) {
    let Trace { c, m, view, rec_t0, dt, v, w, z, pairs } = *t;
    let (wd, ht) = (pw as f32, ph as f32);
    let tdiv = view.0 as f64;
    let vdelay = view.1 as f64;
    let ppd_x = wd as f64 / HDIV as f64;
    let ch = &m.ch[c];
    let vpd = ch.volts_per_div();
    let ppd_y = ht / VDIV;
    let cy = ht / 2.0;
    let x_of = |k: usize| -> f32 { (((rec_t0 + k as f64 * dt - vdelay) / tdiv) * ppd_x + wd as f64 / 2.0) as f32 };
    let k_y = ppd_y / vpd;
    let y_of = |val: f32| -> f32 { cy - (val + ch.offset) * k_y };
    let hi = ph as i32;
    let (c_lo, c_hi) = (cols.0.max(0), cols.1.min(pw as i32));
    let w0 = w;
    let wt = |k: usize| match z {
        Some(z) => (w0 as f32 * z.get(k).copied().unwrap_or(0.0).clamp(0.0, 1.0)).round() as u16,
        None => w0,
    };
    if m.dots.yt() && pairs {
        for (j, p) in v.chunks(2).enumerate() {
            let (lo, hi_) = p
                .iter()
                .copied()
                .filter(|y| y.is_finite())
                .fold((f32::INFINITY, f32::NEG_INFINITY), |(a, b), y| (a.min(y), b.max(y)));
            if lo > hi_ {
                continue;
            }
            // the pair covers points 2j and 2j+1: every column it touches, from the minimum to the maximum
            let k = 2 * j;
            let (x0, x1) = (x_of(k).floor() as i32, x_of(k + p.len() - 1).floor() as i32);
            let (ya, yb) = (y_of(lo), y_of(hi_));
            let r0 = (ya.min(yb).round() as i32).max(0);
            let r1 = (ya.max(yb).round() as i32).min(hi - 1);
            if r0 <= r1 {
                for x in x0.max(c_lo)..=x1.min(c_hi - 1) {
                    put(x, r0, r1, wt(k));
                }
            }
        }
        return;
    }
    // the columns of the points: the same for every record of a view (the fast path draws hundreds a screen), so
    // they are worked out once per time grid and view, with the same expression (`x_of`), and kept per thread
    let key =
        XKey { t0: rec_t0.to_bits(), dt: dt.to_bits(), view: (view.0.to_bits(), view.1.to_bits()), pw, n: v.len() };
    XS.with(|xs| {
        let mut xs = xs.borrow_mut();
        let (k, xs, floors, plan) = &mut *xs;
        if *k != Some(key) {
            xs.clear();
            xs.extend((0..v.len()).map(x_of));
            floors.clear();
            floors.extend(xs.iter().map(|x| x.floor() as i32));
            let rising = xs.windows(2).all(|p| p[0] <= p[1]);
            *plan = rising.then(|| oos_dsp::lines::Plan::new(xs, floors));
            *k = Some(key);
        }
        // lines without the Z input: one rounding a column (`lines`), the same spans
        let rows = oos_dsp::lines::Rows { cy, offset: ch.offset, k_y };
        if let (false, true, Some(plan), true) = (m.dots.yt(), z.is_none(), plan.as_ref(), rows.plain()) {
            lines::trace_lines(plan, v, rows, (c_lo, c_hi), hi, w0, &mut put);
        } else {
            trace_points(xs, t, (c_lo, c_hi), hi, y_of, wt, &mut put);
        }
    });
}

/// The points of `trace_columns` (lines or dots, no pairs) at the columns `xs`.
fn trace_points(
    xs: &[f32],
    t: &Trace,
    (c_lo, c_hi): (i32, i32),
    hi: i32,
    y_of: impl Fn(f32) -> f32,
    wt: impl Fn(usize) -> u16,
    put: &mut impl FnMut(i32, i32, i32, u16),
) {
    let (m, v) = (t.m, t.v);
    let mut prev: Option<(f32, f32)> = None;
    // the spans of the connected segments in one column, put once as one span (`pending`): with 3600 points on a screen
    // 970 columns wide a column holds about four segments, and each added its weight, so a flat stretch came out four
    // times as bright as a vertical edge, which one segment crosses. The rows are the same: neighbouring segments share
    // their point, so their rounded spans touch, and the union is one span. A gap (a sample that is not a number) and
    // another weight (the Z input) put the span first.
    let mut pending: Option<(i32, i32, i32, u16)> = None;
    fn span(
        pending: &mut Option<(i32, i32, i32, u16)>,
        s: (i32, i32, i32, u16),
        put: &mut impl FnMut(i32, i32, i32, u16),
    ) {
        match *pending {
            Some((c, a, b, w)) if c == s.0 && w == s.3 => *pending = Some((c, a.min(s.1), b.max(s.2), w)),
            _ => {
                if let Some((c, a, b, w)) = pending.replace(s) {
                    put(c, a, b, w);
                }
            }
        }
    }
    for (k, &val) in v.iter().enumerate() {
        if !val.is_finite() {
            prev = None;
            if let Some((c, a, b, pw)) = pending.take() {
                put(c, a, b, pw);
            }
            continue;
        }
        let w = wt(k);
        let p = (xs[k], y_of(val));
        if m.dots.yt() {
            let (x, y) = (p.0.floor() as i32, p.1.round() as i32);
            if (c_lo..c_hi).contains(&x) && (0..hi).contains(&y) {
                put(x, y, y, w);
            }
            continue;
        }
        if let Some(q) = prev {
            // rasterize segment q -> p as vertical spans per column
            let (x0, y0, x1, y1) = if q.0 <= p.0 { (q.0, q.1, p.0, p.1) } else { (p.0, p.1, q.0, q.1) };
            let cx0 = x0.floor() as i32;
            let cx1 = x1.floor() as i32;
            if cx1 >= c_lo && cx0 < c_hi {
                // the reciprocal of the width only where the segment spans columns
                let inv = if cx0 == cx1 { 0.0 } else { 1.0 / (x1 - x0) };
                for cx in cx0.max(c_lo)..=cx1.min(c_hi - 1) {
                    let (ya, yb) = if cx0 == cx1 {
                        (y0, y1)
                    } else {
                        let ta = ((cx as f32 - x0) * inv).clamp(0.0, 1.0);
                        let tb = ((cx as f32 + 1.0 - x0) * inv).clamp(0.0, 1.0);
                        (y0 + (y1 - y0) * ta, y0 + (y1 - y0) * tb)
                    };
                    let (lo, hi_) = if ya < yb { (ya, yb) } else { (yb, ya) };
                    let r0 = (lo.round() as i32).max(0);
                    let r1 = (hi_.round() as i32).min(hi - 1);
                    if r0 <= r1 {
                        span(&mut pending, (cx, r0, r1, w), put);
                    }
                }
            }
        }
        prev = Some(p);
    }
    if let Some((c, a, b, pw)) = pending {
        put(c, a, b, pw);
    }
}

#[cfg(test)]
mod tests {
    /// One span a column (`trace_points`): a square of 3600 points is as bright on its vertical edge as on its flat
    /// parts, every lit pixel once the weight, the edge column lit over the whole step.
    #[test]
    fn a_column_of_connected_segments_is_one_span() {
        use crate::model::Model;
        let (w, h) = (970usize, 448usize);
        let m = Model { dots: Dots::Off, ..Model::default() };
        let v: Vec<f32> = (0..3600).map(|k| if k < 1800 { -1.0 } else { 1.0 }).collect();
        let window = m.time_per_div() as f64 * 10.0;
        let mut map = vec![0u16; w * h];
        let t = super::Trace {
            c: 0,
            m: &m,
            view: (m.time_per_div(), m.delay),
            rec_t0: -window / 2.0,
            dt: window / 3600.0,
            v: &v,
            w: 24,
            z: None,
            pairs: false,
        };
        super::draw_trace(&mut map, w, h, 0, &t);
        let over: Vec<(usize, usize, u16)> =
            (0..w * h).filter(|&i| map[i] > 24).map(|i| (i % w, i / w, map[i])).take(8).collect();
        assert!(over.is_empty(), "a pixel got the weight more than once: {over:?}");
        let lit = |x: usize| (0..h).filter(|&y| map[y * w + x] > 0).count();
        assert_eq!(lit(200), 1, "a flat column: one row");
        let edge = (0..w).map(lit).max().unwrap();
        assert!(edge >= 2 * h / 10, "the step from -1 to +1 V lights {edge} rows of its column");
    }

    /// The point columns kept per thread (`XS`) give the spans of a thread that never drew before, also after a record
    /// of another time grid, view or width changed them in between.
    #[test]
    fn kept_point_columns_give_the_spans_of_a_fresh_thread() {
        use crate::model::Model;
        let m = Model::default();
        let v: Vec<f32> = (0..3600).map(|k| 0.9 * (k as f32 / 97.0).sin()).collect();
        let spans = |pw: usize, t0: f64, dt: f64, view: (f32, f32)| {
            let t = super::Trace { c: 0, m: &m, view, rec_t0: t0, dt, v: &v, w: 24, z: None, pairs: false };
            let mut out = Vec::new();
            super::trace_columns(pw, 448, &t, (0, pw as i32), |x, a, b, w| out.push((x, a, b, w)));
            out
        };
        let cases = [
            (970, -25e-9, 50e-9 / 3600.0, (5e-9, 0.0)),
            (970, -25e-9 + 1e-12, 50e-9 / 3600.0, (5e-9, 0.0)),
            (970, -25e-9, 50e-9 / 3600.0, (5e-9, 1e-9)),
            (1024, -25e-9, 50e-9 / 3600.0, (5e-9, 0.0)),
            (970, -1e-6, 2e-6 / 3600.0, (2e-7, 0.0)),
        ];
        let fresh: Vec<_> = cases
            .iter()
            .map(|&(pw, t0, dt, view)| std::thread::scope(|s| s.spawn(|| spans(pw, t0, dt, view)).join().unwrap()))
            .collect();
        // here one after the other on one thread, twice, so each case finds the columns of another one kept
        for _ in 0..2 {
            for (&(pw, t0, dt, view), want) in cases.iter().zip(&fresh) {
                assert!(!want.is_empty());
                assert_eq!(&spans(pw, t0, dt, view), want, "width {pw}, t0 {t0}, view {view:?}");
            }
        }
    }

    #[test]
    fn autoset_summary_handles_native_fast_edges_and_slow_signal_with_fast_noise() {
        let count = 1_000_000;
        let fast: Vec<f32> = (0..count).map(|k| (k as f64 * std::f64::consts::TAU / 32.0).sin() as f32).collect();
        let summary = super::autoset_summary(&fast, 1e-9);
        assert!((summary.period / 32e-9 - 1.0).abs() < 0.01);
        let slow: Vec<f32> = (0..count)
            .map(|k| {
                ((k as f64 * std::f64::consts::TAU / 100_000.0).sin()
                    + 0.005 * (k as f64 * std::f64::consts::TAU / 32.0).sin()) as f32
            })
            .collect();
        let summary = super::autoset_summary(&slow, 1e-9);
        assert!((summary.period / 100e-6 - 1.0).abs() < 0.02, "period {}", summary.period);
        assert!(summary.vmax - summary.vmin > 1.9);
    }
    use super::*;

    // Break it catches: level 50 % on the extremes, which a spike or overshoot pulls off the middle of the swing
    #[test]
    fn mid_level_ignores_spikes_on_a_square_and_takes_the_extremes_of_a_sine() {
        let mut sq: Vec<f32> = (0..4000).map(|k| if (k / 500) % 2 == 0 { 0.0 } else { 5.0 }).collect();
        for k in [499, 1499, 2499] {
            sq[k + 1] = 9.0;
        }
        sq[1000] = -2.0;
        let s = stats(&sq, 1e-6);
        assert_eq!((s.vmax + s.vmin) / 2.0, 3.5);
        assert!((mid_level(&s) - 2.5).abs() < 0.1, "{}", mid_level(&s));
        let sine: Vec<f32> = (0..4000).map(|k| 1.0 + (k as f32 / 400.0 * std::f32::consts::TAU).sin()).collect();
        assert!((mid_level(&stats(&sine, 1e-6)) - 1.0).abs() < 0.01);
    }

    // Break it catches: noise reject chosen for a clean sine (its halves spread by the signal) or missed on a noisy square
    #[test]
    fn flat_noise_of_two_levels_only() {
        let mut x = 5u32;
        let mut r = || {
            x = x.wrapping_mul(1664525).wrapping_add(1013904223);
            (x >> 8) as f32 / (1 << 24) as f32 - 0.5
        };
        let sq: Vec<f32> = (0..4000).map(|k| if (k / 500) % 2 == 0 { 0.0 } else { 5.0 } + 1.2 * r()).collect();
        let s = flat_noise(&sq).unwrap();
        // uniform noise of sigma 0.35; the MAD estimate is exact for normal noise and reads 0.44 here
        assert!((0.3..0.5).contains(&s), "{}", s);
        let sine: Vec<f32> = (0..4000).map(|k| (k as f32 / 400.0 * std::f32::consts::TAU).sin()).collect();
        assert_eq!(flat_noise(&sine), None);
        assert_eq!(flat_noise(&[1.0; 100]), None);
    }

    #[test]
    fn shown_record_uses_its_own_interval_and_leaves_the_channels() {
        let sine: Vec<f32> = (0..2000).map(|k| (k as f32 / 200.0 * std::f32::consts::TAU).sin()).collect();
        let mut m = Model::default();
        let on = m.ch.each_ref().map(|c| c.on);
        let (trig, run) = ((m.trig_src, m.trig_level), m.run);
        let views = autoset_shown(&mut m, &[(&sine, 1e-7)]);
        let (vpd, off) = views[0].expect("level");
        assert!((vpd - 0.5).abs() < 1e-6, "v/div {}", vpd);
        assert!(off.abs() < 1e-3, "offset {}", off);
        assert!((m.time_per_div() - 10e-6).abs() < 1e-12, "s/div {}", m.time_per_div());
        assert_eq!(m.ch.each_ref().map(|c| c.on), on);
        assert_eq!((m.trig_src, m.trig_level), trig);
        assert_eq!(m.run, run);
        // the same samples a decade slower are a decade slower on screen
        let mut slow = Model::default();
        autoset_shown(&mut slow, &[(&sine, 1e-6)]);
        assert!((slow.time_per_div() - 100e-6).abs() < 1e-12, "s/div {}", slow.time_per_div());
        // two records share the screen; a flat one is not a band and does not move the time base
        let mut both = Model::default();
        let flat = vec![0.01f32; 2000];
        let views = autoset_shown(&mut both, &[(&sine, 1e-7), (&flat, 1e-7)]);
        assert!(views[1].is_none());
        assert!((views[0].unwrap().1).abs() < 1e-3);
        assert!((both.time_per_div() - 10e-6).abs() < 1e-12);
        let mut pair = Model::default();
        let views = autoset_shown(&mut pair, &[(&sine, 1e-7), (&sine, 1e-7)]);
        let (a, b) = (views[0].unwrap(), views[1].unwrap());
        assert!((a.0 - 1.0).abs() < 1e-6 && (b.0 - 1.0).abs() < 1e-6, "{:?} {:?}", a, b);
        assert!((a.1 - 2.0).abs() < 1e-3 && (b.1 + 2.0).abs() < 1e-3, "{:?} {:?}", a, b);
    }

    #[test]
    fn periodic_takes_a_sine_and_refuses_noise_and_dc() {
        let sine: Vec<f32> = (0..3600).map(|k| (k as f32 / 100.0 * std::f32::consts::TAU).sin()).collect();
        let p = periodic(&sine, 1e-6).unwrap();
        assert!((p - 100e-6).abs() < 3e-6, "{}", p);
        assert_eq!(periodic(&vec![0.5; 3600], 1e-6), None);
        // spikes at uneven distances, as on the generator cable
        let mut spikes = vec![0f32; 3600];
        for (k, i) in [40, 95, 700, 730, 2000, 3100].iter().enumerate() {
            spikes[*i] = 0.05 + k as f32 * 0.001;
            spikes[*i + 1] = 0.05;
        }
        assert_eq!(periodic(&spikes, 1e-6), None);
        // min/max pairs of a dense record around a slow sine
        let dense: Vec<f32> = (0..3600)
            .map(|k| ((k / 2) as f32 / 300.0 * std::f32::consts::TAU).sin() + if k % 2 == 0 { -0.1 } else { 0.1 })
            .collect();
        assert!((periodic(&dense, 1e-6).unwrap() - 600e-6).abs() < 10e-6);
    }

    /// Record value at time t (relative to the trigger).
    fn at(r: &Record, c: usize, t: f64) -> f32 {
        r.ch[c][((t - r.t0) / r.dt) as usize]
    }

    fn acquire_with(f: impl Fn(&mut Model)) -> Record {
        let mut m = Model::default();
        f(&mut m);
        let mut src = Source::Demo { t: 0.0 };
        let mut rng = Rng::new(1);
        for _ in 0..50 {
            if let Some(r) = src.acquire(&m, 0.0123, &mut rng) {
                if r.triggered {
                    return r;
                }
            }
        }
        panic!("never triggered");
    }

    #[test]
    fn runt_trigger_on_the_demo() {
        let r = acquire_with(|m| {
            m.trig_type = TrigType::Runt;
            (m.trig_src, m.trig_pol, m.trig_when, m.trig_level, m.trig_level2) = (0, Pol::Pos, WhenKind::Off, 2.0, 0.5);
        });
        // the runt (1.1 V) ends at the trigger point
        let before = at(&r, 0, -0.1e-3);
        let after = at(&r, 0, 0.1e-3);
        assert!(before > 0.8 && before < 1.4, "before {}", before);
        assert!(after.abs() < 0.2, "after {}", after);
    }

    #[test]
    fn timeout_trigger_on_the_demo() {
        let r = acquire_with(|m| {
            m.trig_type = TrigType::Timeout;
            (m.trig_src, m.slope, m.trig_t1, m.trig_level) = (0, Slope::Rise, 1.2e-3, 1.5);
        });
        // 1.2 ms after the last rising edge: the normal pulse fell at -0.7 ms, the runt starts at -0.2 ms
        assert!(at(&r, 0, -0.9e-3) > 2.0);
        let mid = at(&r, 0, 0.0);
        assert!(mid > 0.8 && mid < 1.4, "{}", mid);
    }

    // Break it catches: a picture aged otherwise than count by count (a factor rounded or clamped otherwise, a factor
    // of 1 or more that still changes the counts, a NaN factor not taken as 0, a map of a channel left out), or a
    // halving that drops a rare hit.
    #[test]
    fn the_picture_ages_as_count_by_count() {
        let m = Model { dots: Dots::Off, ..Model::default() };
        let mut ph = Phosphor::new(970, 448);
        let v: Vec<f32> = (0..3600).map(|k| (k as f32 * 0.01).sin() * 2.0).collect();
        let window = m.time_per_div() as f64 * 10.0;
        for (c, w) in [(0, 24), (1, 24 * 255), (3, 1)] {
            ph.draw_ex(c, &m, (m.time_per_div(), m.delay), -window / 2.0, window / 3600.0, &v, w, None, false);
        }
        for f in [1.0, 2.0, 0.999, 0.5, 0.3, 1e-3, 0.0, f32::NAN] {
            let mut want = ph.map.clone();
            let k = (f.clamp(0.0, 1.0) * 65536.0) as u32;
            want.iter_mut().for_each(|m| oos_dsp::counts::decay(m, k));
            ph.decay(f);
            assert!(ph.map == want, "decay by {f}");
            // what is left of the traces, halved
            want.iter_mut().for_each(|m| oos_dsp::counts::halve(m));
            ph.halve();
            assert!(ph.map == want, "halving after a decay by {f}");
        }
    }
}

/// `Source::drain_newest` on the shared state `g`, counting into `c`: frames of settings the screen has left are
/// dropped as an obsolete view; of the others but the newest it takes the oldest `max`, and the rest stays queued for
/// the next step (draw-pipeline plan, step 3b: draining never leaves an admitted record out as not taken).
fn drain_queue(g: &mut crate::board::Shared, max: usize, c: &crate::board::pipe::Counters) -> Vec<crate::board::Frame> {
    // the thread decodes no more than this of a batch (the record takes one more)
    g.take = max + 1;
    let stamp = g.stamp;
    // a re-read frame was never an acquisition of its own, the workers count a record they draw with its batch: they
    // leave uncounted (`Frame::queue_counts`)
    let stale = g.queue.iter().filter(|f| f.stamp != stamp && f.queue_counts()).count() as u64;
    g.queue.retain(|f| f.stamp == stamp);
    g.dropped += stale;
    c.exclude(crate::board::pipe::Cause::ObsoleteView, stale);
    let n = g.queue.len().saturating_sub(1).min(max);
    g.queue.drain(..n).collect()
}

#[cfg(test)]
mod request_tests {
    use super::*;

    /// The screen's drain counts what it leaves out under its cause (ADR 0088 decision 7): frames of settings it has
    /// left as an obsolete view. Frames beyond what it takes this step stay queued, oldest first, none left out as not
    /// taken (draw-pipeline plan, step 3b). Own counters, so no other test adds to them.
    #[test]
    fn the_drain_counts_stale_frames_and_keeps_the_overflow() {
        use crate::board::pipe::{Cause, Counters};
        let c = Counters::default();
        let mut g = crate::board::Shared { stamp: 2, ..Default::default() };
        let frame = |stamp, seq| crate::board::Frame { stamp, seq, ..Default::default() };
        // two frames of the settings before, then six of the current ones
        g.queue.extend([frame(1, 0), frame(1, 1)]);
        g.queue.extend((2..8).map(|s| frame(2, s)));
        // the screen takes 3 this step: the oldest 3 of the 5 current ones before the newest, 2 stay for the next
        let got = drain_queue(&mut g, 3, &c);
        assert_eq!((got.iter().map(|f| f.seq).collect::<Vec<_>>(), g.queue.len(), g.take), (vec![2, 3, 4], 3, 4));
        let (named, total) = c.by_cause();
        assert_eq!((named[Cause::ObsoleteView as usize], named[Cause::NotTaken as usize], total), (2, 0, 2));
        assert_eq!((g.dropped, c.read().2), (2, 2));
        let got = drain_queue(&mut g, 3, &c);
        assert_eq!((got.iter().map(|f| f.seq).collect::<Vec<_>>(), g.queue.len(), c.by_cause().1), (vec![5, 6], 1, 2));
    }

    /// A re-read frame (STOP's raw read of the newest frame) leaves the drain uncounted, stale or taken: it was never
    /// an acquisition of its own (a STOP held setting change can move the stamp past it).
    #[test]
    fn the_drain_never_counts_a_reread() {
        use crate::board::pipe::Counters;
        let c = Counters::default();
        let mut g = crate::board::Shared { stamp: 2, ..Default::default() };
        let frame = |stamp, reread| crate::board::Frame { stamp, reread, ..Default::default() };
        // a stale re-read, one current acquired frame: nothing is counted, the current frame stays as the newest
        g.queue.extend([frame(1, true), frame(2, false)]);
        assert!(drain_queue(&mut g, 3, &c).is_empty());
        assert_eq!((c.by_cause().1, g.dropped, g.queue.len()), (0, 0, 1));
        // a current re-read taken, the frames beyond the take left queued: none counted
        g.queue.clear();
        g.queue.extend([frame(2, true), frame(2, false), frame(2, false), frame(2, false)]);
        assert_eq!(drain_queue(&mut g, 1, &c).len(), 1);
        assert_eq!((c.by_cause().1, g.dropped, g.queue.len()), (0, 0, 3));
    }

    // Break it catches (draw-pipeline plan, step 2a): the drain counting a record the deposit workers count with their
    // batch (`Frame::drawn`) as an obsolete view.
    #[test]
    fn the_drain_never_counts_a_record_the_workers_draw() {
        use crate::board::pipe::Counters;
        let c = Counters::default();
        let mut g = crate::board::Shared { stamp: 2, ..Default::default() };
        let frame = |stamp| crate::board::Frame { stamp, drawn: true, ..Default::default() };
        g.queue.extend([frame(1), frame(2), frame(2), frame(2)]);
        // one stale, one taken, one left for the next step, the newest stays: none of them counted here
        let got = drain_queue(&mut g, 1, &c);
        assert_eq!((got.len(), g.queue.len(), c.by_cause().1, g.dropped), (1, 2, 0, 0));
    }

    #[test]
    fn run_publishes_identity_before_release_and_rejects_late_old_records() {
        let shared: crate::board::HwShared = Default::default();
        let mut source = Source::Hw { shared: shared.clone(), seen: 0 };
        let mut m = Model::default();
        source.hw_hold(&mut m, true, 1, false, false, |_| panic!("held request released drawing"));
        let old = m.hw_stamp;
        m.trig_level += 1.0;
        let mut published = false;
        source.hw_hold(&mut m, false, 1, false, false, |model| {
            assert!(shared.try_lock().is_err(), "publication must own the acquisition lock");
            assert_ne!(model.hw_stamp, old);
            published = true;
        });
        assert!(published);
        {
            let mut g = shared.lock().unwrap();
            assert!(!g.hold);
            assert_eq!(g.stamp, m.hw_stamp);
            assert_eq!(g.want, Some(board().want(&m)));
            // A batch that was decoding during publication arrives after the queue was cleared.
            g.queue.push_back(crate::board::Frame { stamp: old, ..Default::default() });
        }
        assert!(source.acquire(&m, 0.01, &mut Rng::new(1)).is_none());
        assert!(shared.lock().unwrap().queue.is_empty());
    }

    // Break it catches: a record the thread read again for the view of a STOP taken by the screen after it moved to
    // another view, or to another stamp (a held settings change, a Clear): the picture of the view before shown for the
    // new one. Or a record of the view shown withheld.
    #[test]
    fn a_replay_read_for_the_previous_view_is_not_shown() {
        let shared: crate::board::HwShared = Default::default();
        let mut source = Source::Hw { shared: shared.clone(), seen: 0 };
        let (before, now) = ((1e-3, 0.0), (1e-6, 0.0));
        let replay = |view, stamp, seq| {
            let k = crate::board::Kept::new(crate::board::Frame { seq, ..Default::default() }).unwrap();
            shared.lock().unwrap().replay = Some(crate::board::Replay::new(view, stamp, k));
        };
        shared.lock().unwrap().stamp = 4;
        replay(before, 4, 1);
        assert!(source.hw_stop(Some(now)).is_none(), "read for the view before");
        let left = shared.lock().unwrap().replay.as_ref().map(|r| (r.view, r.stamp));
        assert_eq!(left, Some((before, 4)), "left for the thread to replace");
        replay(now, 3, 2);
        assert!(source.hw_stop(Some(now)).is_none(), "read under the stamp before");
        replay(now, 4, 3);
        assert!(source.hw_stop(None).is_none(), "no view: nothing shown");
        replay(now, 4, 4);
        assert_eq!(source.hw_stop(Some(now)).map(|f| f.seq), Some(4), "the view and stamp shown");
    }

    // Break it catches: the trigger lamp, the mask counters or the zone reading of a batch read under settings the UI
    // has left taken as the current one after a settings change (a failure counted under the old mask stopping the
    // acquisition, the lamp of the old trigger); or a current reading withheld.
    #[test]
    fn readings_of_an_older_stamp_are_ignored() {
        let shared: crate::board::HwShared = Default::default();
        let source = Source::Hw { shared: shared.clone(), seen: 0 };
        let mut m = Model::default();
        source.hw_hold(&mut m, false, 1, false, false, |_| {});
        let old = m.hw_stamp;
        let readings = |g: &mut crate::board::Shared, stamp| {
            g.readings_stamp = stamp;
            g.trig_fired = Some((g.trig_fired.map_or(1, |x| x.0 + 1), Some(true)));
            g.mask = Some(crate::board::MaskRead { frames: 10, fails: 3, ..Default::default() });
            g.zone = Some(crate::board::ZoneRead { frames: 5, ..Default::default() });
        };
        readings(&mut shared.lock().unwrap(), old);
        assert_eq!(source.hw_trig_fired(), Some((1, Some(true))));
        assert_eq!(source.hw_mask(None).map(|(r, current)| (r.map(|r| r.fails), current)), Some((Some(3), true)));
        assert_eq!(source.hw_zone(None).flatten().map(|r| r.frames), Some(5));
        // a settings change: the readings of a batch still read under the old ones are not taken
        m.trig_level += 1.0;
        source.hw_hold(&mut m, false, 1, false, false, |_| {});
        assert_ne!(m.hw_stamp, old);
        readings(&mut shared.lock().unwrap(), old);
        assert_eq!((source.hw_trig_fired(), source.hw_zone(None)), (None, None));
        // the mask reading is handed on as the baseline for the next one, marked as not current
        assert_eq!(source.hw_mask(None).map(|(_, current)| current), Some(false));
        // the next batch's, of the new settings, are
        readings(&mut shared.lock().unwrap(), m.hw_stamp);
        assert_eq!(source.hw_trig_fired(), Some((3, Some(true))));
        assert_eq!(source.hw_mask(None).map(|(r, current)| (r.map(|r| r.fails), current)), Some((Some(3), true)));
        assert_eq!(source.hw_zone(None).flatten().map(|r| r.frames), Some(5));
    }
}
