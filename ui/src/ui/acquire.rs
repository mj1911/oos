// Copyright (C) 2026 dekajoule
// SPDX-License-Identifier: GPL-2.0-or-later

//! Acquisition per frame: `Ui::step` takes what the source delivered since the last frame under the run state (RUN,
//! SINGLE, STOP, segments), starts the measurements of the newest record in the background and keeps the trace
//! brightness and persistence maps; the fast path for the queued hardware frames (`Ui::fast_draw_all`), the record
//! shown after a STOP and the HDMI header line are here too. A new per-frame job goes into `Ui::step`; a part that
//! takes what its thread or its hardware probe has for it on each frame gets a line in `POLLS` (ADR 0061).

use super::*;
use crate::fastdraw::FAST_WEIGHT;

/// How long the parts of a frame took (ms): the `stats` line of the console reads them, and the fast path sizes its
/// share of a screen by them (`fast_budget`). The times of the frame loop are smoothed over the frames; those of the
/// GPU helper are its last frame as it reported it. ADR 0062.
#[derive(Default)]
pub(crate) struct FrameTimes {
    /// `Ui::step` as a whole (smoothed)
    pub step: f32,
    /// parts of `step` (smoothed): taking records from the source, drawing them into the phosphor maps
    pub acq: f32,
    pub draw: f32,
    /// drawing the screen and showing it (smoothed)
    pub render: f32,
    pub present: f32,
    /// System > Graphics = GPU: the helper's last panel frame, not smoothed: upload, draw, read back; None on the CPU
    pub gpu: Option<[f32; 6]>,
    /// the helper's time of the last panel frame and, while the GPU draws for a monitor, of the last monitor frame
    /// (not smoothed)
    pub gpu_screens: Option<(f32, Option<f32>)>,
    /// parts of `step` (smoothed): measurements, analysers and decoders, the second pane, the brightest pixels
    pub parts: [f32; 4],
}

/// The fast path for the queued hardware frames (`Ui::fast_draw_all`): its trigger statistics, how many frames it
/// takes in one screen, its times, and its buffers between screens. The `stat` line of the console and
/// `:SYSTem:STATe?` read them. ADR 0062.
pub(crate) struct FastPath {
    /// frames by where the edge of the set direction was: at the hardware trigger point; further away with an edge of
    /// the other direction at the point (the hardware fired on the wrong edge); further away with no edge at the point
    /// (the point is off); none found. And the offsets of the last kind in samples: sum, largest (`stat`, trigger.md 8)
    pub edges: [u64; 4],
    pub off: (f64, f64),
    /// frames that fit into the fast path's time budget at the pace of the last screens (`fast_take_next`, a
    /// presentation service input, not a limit on what it takes), its time in the last screens (ms, smoothed) and that
    /// of its two phases (placing, drawing; `:SYSTem:STATe?`)
    pub take: f32,
    pub t: f32,
    pub t_ab: (f32, f32),
    /// of the drawing: adding the collected frames to the maps (ms), frames a call (smoothed)
    pub t_fold: f32,
    pub n: f32,
    /// the merge's wait for a batch due in the step (ms, smoothed; `Pipe::await_due`), a part of `FrameTimes::step`
    pub wait: f32,
    /// the collected frames per channel, lines as differences (`fastdraw::diff_span`), dots as saturating pixels
    /// (`oos_dsp::columns::dot_span`); zero between screens
    pub(super) acc: [Vec<u16>; NCH],
}

impl Default for FastPath {
    fn default() -> FastPath {
        FastPath {
            edges: [0; 4],
            off: (0.0, 0.0),
            take: crate::board::QUEUE_MAX as f32,
            t: 0.0,
            t_ab: (0.0, 0.0),
            t_fold: 0.0,
            n: 0.0,
            wait: 0.0,
            acc: Default::default(),
        }
    }
}

/// The counts of the screen and the acquisition (ADR 0062), for the state line, System info, `stat` and the tests.
#[derive(Default)]
pub struct Counts {
    /// frames drawn (render.rs)
    pub frames: u64,
    /// records taken in, for the state line
    pub records: u64,
    /// frames drawn per second, measured by the main loop (main.rs)
    pub fps: f32,
    /// acquisitions per second (smoothed)
    pub wfm_rate: f32,
    /// every waveform acquired since the start (Clear resets it)
    pub wfm_total: u64,
    /// frames this screen counted used (`pipe::Counters::used`): those it drew or folded and the deposit workers'
    /// frames it merged; never a frame read again (`Frame::reread`) nor its copy of a record the workers draw
    /// (`Frame::drawn`)
    pub used: u64,
    /// what the picture of the last step showed (`:SYSTem:PIPeline:PICTures?`); None before the first step
    pub picture: Option<crate::stages::Picture>,
    /// the records the last step's picture added to `:SYSTem:PIPeline:PICTures?`: a new picture under minimum
    /// persistence, the records it grades with (`Grade::frames`); None for every other step
    pub picture_records: Option<u32>,
    /// that picture was on time (`stages::on_time`): its step's merge took no batch after the step it was meant for
    pub picture_on_time: bool,
    /// the waveform rate under the run state in the top bar (capture_rate.rs)
    pub capture: super::capture_rate::CaptureRate,
}

/// The kernels of the board (ADR 0083).
fn kernels() -> &'static oos_dsp::kernels::Kernels {
    use crate::board::Board;
    crate::board::board().kernels()
}

/// The native record `raw` (the frame behind a record) folded into the software average's native record `prev`, `n`
/// the native records in that average so far: blended at 1/n up to `count`, then 1/count, in place in its own frame.
/// It is what the measurements and `:WAVeform:DATA?` read in Average, as the stock firmware's measurements follow its
/// average (#671). A record of another layout (sample interval, min/max pairs, a channel's length: a new depth or
/// channel) starts the native average over from itself, as the screen average starts over at a new view; without
/// that it would be blended at 1/count from a single record.
fn fold_native(raw: &mut crate::wave::Raw, prev: Option<&crate::wave::Raw>, n: &mut u32, count: u32) {
    let same = |p: &crate::wave::Raw| {
        let (f, p) = (&raw.frame, &p.frame);
        f.dt == p.dt && !f.envelope && !p.envelope && f.ch.iter().zip(&p.ch).all(|(x, p)| x.len() == p.len())
    };
    match prev {
        Some(p) if *n > 0 && same(p) => {
            *n = n.saturating_add(1);
            average_native(raw, p, 1.0 / (*n).min(count.max(1)) as f32);
        }
        _ => *n = 1,
    }
}

/// The native record `raw` blended into `prev` (of the same layout, `fold_native`) at the weight `a`. The samples are
/// aligned at the trigger point the screen record is aligned at (`to_record`), to the nearest sample. The full-frame
/// summaries of a blended channel are dropped: the measurement worker counts them from the averaged samples.
fn average_native(raw: &mut crate::wave::Raw, prev: &crate::wave::Raw, a: f32) {
    // the trigger point of each, in samples of its frame (`Raw::t0` is the time of sample `i0`)
    let ti = |r: &crate::wave::Raw| r.i0 as f64 - r.t0 / r.frame.dt;
    let shift = (ti(raw) - ti(prev)).round() as isize;
    let average = kernels().average;
    let f = std::sync::Arc::make_mut(&mut raw.frame);
    for c in 0..NCH {
        let (x, p) = (&mut f.ch[c], &prev.frame.ch[c]);
        if x.is_empty() {
            continue;
        }
        // sample k of the record is sample k - shift of the average
        let n = x.len() as isize;
        let (lo, hi) = (shift.clamp(0, n), (n + shift).clamp(0, n));
        if lo < hi {
            average(&mut x[lo as usize..hi as usize], &p[(lo - shift) as usize..(hi - shift) as usize], a);
        }
        f.basic[c] = Default::default();
    }
}

/// What the step saw last (ADR 0062).
pub(super) struct Seen {
    /// the trigger level last seen and when it changed: the level line shows for `LEVEL_LINE_S` after a change (knob,
    /// touch, remote), so the level can be followed while it moves
    pub level: (f32, f32),
    pub level_changed: f64,
    /// time of the last record (UI clock), for the WAIT status
    pub rec_t: f64,
    /// smoothed time between two records (deep hardware records arrive about once per second)
    pub rec_iv: f64,
    /// The next accepted record follows a Force request and must not affect the usual record interval.
    pub forced: bool,
    /// timed persistence: the time since the picture last aged. It ages when the next record goes into it, by this
    /// time, not while it waits for one (#441)
    pub unaged: f64,
    /// the acquisition ran in the last frame
    pub running: bool,
    /// the analyser view the last frame had: a change of view analyses what is already there (a stopped record gets
    /// no new one)
    pub view: AView,
    /// the view the running picture was drawn at (`redraw_held`, #548, #578)
    pub drawn: HeldView,
    /// the software average: the view it runs at and the records in it since it started (`avg_next`)
    pub avg: (HeldView, u32),
    /// the native records in the software average's native record since it started (`fold_native`)
    pub avg_native: u32,
    /// the last step took live records (`step_live`): the first stopped step after it commits the whole batches of
    /// the view it stopped at (`commit_stopped`)
    pub live: bool,
}

/// The view a running picture was drawn at: time per division, delay, zoom on, zoom scale and zoom delay, and for each
/// channel whether it is on, its volts per division and offset. A change of any of them while the scope waits for a
/// trigger draws the held record again (`redraw_held`). Inversion and zero correction are not here: they are applied
/// when a record is taken, so drawing the held record again would show it as it was.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct HeldView {
    h: (f32, f32, bool, usize, f32),
    v: [(bool, f32, f32); NCH],
}

impl HeldView {
    fn of(m: &Model) -> Self {
        HeldView {
            h: (m.time_per_div(), m.delay, m.zoom, m.zscale, m.zdelay),
            v: std::array::from_fn(|c| {
                let ch = &m.ch[c];
                (ch.on, ch.volts_per_div(), ch.offset)
            }),
        }
    }

    /// Before the first picture: the first look is no change.
    fn none() -> Self {
        HeldView { h: (f32::NAN, 0.0, false, 0, 0.0), v: [(false, 0.0, 0.0); NCH] }
    }
}

impl Default for Seen {
    fn default() -> Self {
        // NaN: the first look at the level (start-up) is no change
        Seen {
            level: (f32::NAN, f32::NAN),
            level_changed: 0.0,
            rec_t: 0.0,
            rec_iv: 0.0,
            forced: false,
            unaged: 0.0,
            running: false,
            view: AView::Scope,
            drawn: HeldView::none(),
            avg: (HeldView::none(), 0),
            avg_native: 0,
            live: false,
        }
    }
}

/// A STOP of the hardware (docs/fork/stop-exact.md): the request for its final frame and the wait for it, and the
/// records shown after it (`stop_replay`). ADR 0062.
#[derive(Default)]
pub(super) struct Stop {
    #[cfg(any(target_os = "linux", test))]
    pub memory_run: bool,
    pub memory_hold: bool,
    /// the request number of the final frame, counted at every RUN (`OperationToken::Stop`)
    pub final_req: u64,
    /// waiting for the final frame: until when (`STOP_FINAL_WAIT`)
    pub final_until: Option<f64>,
    /// the software trigger of the record shown at the stop (s from the hardware trigger point), kept for the
    /// records read again
    pub ti_off: Option<f64>,
    /// The accepted capture, kept for RAW export, full-record measurements and RUN without a new trigger.
    /// A far raw view may replace `last[0]` for screen measurements; an envelope view is drawn from `pic`.
    pub raw: Option<Record>,
    pub pic: Option<Record>,
}

/// What a part runs on each frame to take what its thread or its probe has for it.
type Poll = fn(&mut Ui);

/// What the frame loop takes on each frame from the services and the hardware probes, after the clock has moved, in
/// this order (the order of the calls the list replaced). A new `*_poll` goes here, or into `POLLED_ELSEWHERE` with
/// the place it is called from; `every_poll_is_in_polls` names one that is in neither.
const POLLS: [(&str, Poll); 17] = [
    ("update_poll", Ui::update_poll),
    ("close_poll", Ui::close_poll),
    ("wlan_poll", Ui::wlan_poll),
    ("ntp_poll", Ui::ntp_poll),
    ("ssh_poll", Ui::ssh_poll),
    ("report_poll", Ui::report_poll),
    ("allow_poll", Ui::allow_poll),
    ("usb_poll", Ui::usb_poll),
    ("bt_poll", Ui::bt_poll),
    ("ch_hold_poll", Ui::ch_hold_poll),
    ("counter_poll", Ui::counter_poll),
    ("dvm_poll", Ui::dvm_poll),
    ("mask_hw_poll", Ui::mask_hw_poll),
    ("zone_hw_poll", Ui::zone_hw_poll),
    ("la_probe_poll", Ui::la_probe_poll),
    ("analysis_poll", Ui::analysis_poll),
    ("bw_poll", Ui::bw_poll),
];

/// The polls that are called from elsewhere on purpose, and why. The list only gets shorter (ADR 0061).
/// Whether the raw record `r` holds the whole acquisition: samples, not min/max pairs, and every point of the memory
/// (`Frame::acq`). A view read again from the memory then holds nothing it does not; a window of a deep record does not.
fn raw_whole(r: &Record) -> bool {
    r.raw.as_ref().is_some_and(|x| {
        let len = x.frame.ch.iter().map(Vec::len).max().unwrap_or(0);
        !x.frame.envelope && x.frame.dt > 0.0 && len > 0 && len >= x.frame.acq.1
    })
}

#[cfg(test)]
const POLLED_ELSEWHERE: [(&str, &str); 7] = [
    ("sim_poll", "step_polls, before relayout, and sim.rs while a SIM run is started"),
    ("eye_auto_poll", "step_polls, before relayout, and the eye page's own step"),
    ("sysinfo_poll", "step_guards, after auto_step"),
    ("cal_poll", "step_guards, after auto_step"),
    ("meas_poll", "step_meas_rows: the measurements of the newest record, before their rows are taken"),
    ("unit_blocked_poll", "mask_hw_poll asks it first"),
    ("seg_poll", "step_run_state, with whether the acquisition runs"),
];

/// What the acquisition of one step took: records, times, what the picture needs before the first of them (`Keep`
/// once done) and the newest raw deep record.
struct StepTake {
    got: usize,
    /// of `got`, the frames read once more from a record already acquired (`Frame::reread`): no use of their own
    reread: usize,
    /// of `got`, the frames folded into the Average and not drawn (`step_average_frames`): they count as acquired, not
    /// in the picture's grading
    folded: usize,
    /// of `folded`, the frames that are also in `reread`
    folded_reread: usize,
    ta: f32,
    td: f32,
    renew: Renew,
    deep_raw: bool,
    raw_rec: Option<Record>,
    /// a live-compression pair frame was shown before this step or came in it: the compression runs, and a raw frame
    /// is its batch's raw read (compress.rs)
    live_pairs: bool,
    /// the deposit workers held a batch they had not handed on when the step looked (`Pipe::busy`, before the merge)
    late: bool,
    /// records the screen took for its readers only, not in `got`: the deposit workers draw them with their batch and
    /// their merge brings them (`Frame::drawn`)
    tapped: usize,
    /// of `tapped`, the records the screen drew as the stand-in for their batch (`Ui::step_commit`): the step's merge
    /// brought no batch while the workers still drew theirs, under minimum persistence, on a picture of one map
    /// (`StepTake::stands_in`). Counted by the batch, not here
    stood_in: usize,
    /// nanoseconds from feeding the oldest batch the step merged to the merge (`Merged::oldest`)
    latency: Option<u64>,
    /// the earliest step a batch the step merged was meant for (`Merged::target`)
    target: Option<u64>,
}

impl StepTake {
    /// What the step's picture shows (`stages::Picture::of`): `fresh` when a newly acquired frame was drawn, not only
    /// folded into the Average or read again, or a record stood in for its batch; `late` when the workers still held
    /// a batch, or when newly acquired frames were only folded and wait for the next record to show in the picture.
    fn picture(&self) -> (bool, bool) {
        let drawn = self.got - self.folded;
        let fresh = drawn > self.reread - self.folded_reread || self.stood_in > 0;
        (fresh, self.late || (!fresh && self.folded > self.folded_reread))
    }

    /// The step took a record, drawn by the screen or by the workers.
    fn took(&self) -> bool {
        self.got + self.tapped > 0
    }

    /// Whether a record the workers draw stands in for its batch (`Ui::step_commit`): the step's merge brought no batch
    /// while the workers still draw theirs (`late`; nor in its wait for a batch due, `Pipe::await_due`), nothing
    /// renewed the picture yet this step, the picture is replaced by the next record (`minimum` persistence), the screen draws
    /// records from their frames (`frames`: the fast path, not the Average), and the picture has at most
    /// `STAND_IN_MAPS` maps (`maps`: the channels shown, twice with the zoom).
    fn stands_in(&self, minimum: bool, frames: bool, maps: usize) -> bool {
        self.late && self.renew == Renew::Clear && minimum && frames && maps <= STAND_IN_MAPS
    }
}

/// The maps a stand-in may redraw (`StepTake::stands_in`): one, a channel alone without the zoom. A stand-in clears and
/// redraws every map of the picture on the frame loop at the start of the step, and the merge a step later replaces
/// them all again; per channel shown. With four channels at 1 us/div that cost a quarter of the records a second on
/// the unit (DHO924S, 2026-12-08: 3,413 Dots / 2,891 Auto against 4,525 / 3,598 without the stand-in), with one channel
/// it brought the late steps of the gate views and of 1 ch 1 us below 1 % (from up to 17 %).
const STAND_IN_MAPS: usize = 1;

impl Ui {
    /// RSS containment also holds an empty source: it must not request its initial record while stopped.
    #[cfg(any(target_os = "linux", test))]
    pub(crate) fn memory_hold(&mut self, held: bool) {
        self.stop.memory_hold = held;
        if !held {
            return;
        }
        self.m.run = RunState::Stop;
        self.m.status = TrigStatus::Stop;
        if self.last.iter().all(Option::is_none) {
            self.cleared = true;
        }
    }

    /// STOP remains gated after RSS recovers until an explicit arm is accepted.
    #[cfg(any(target_os = "linux", test))]
    pub(crate) fn memory_held(&self) -> bool {
        self.stop.memory_hold
    }

    #[cfg(any(target_os = "linux", test))]
    pub(crate) fn memory_run_requested(&mut self) {
        self.stop.memory_run = true;
    }

    #[cfg(any(target_os = "linux", test))]
    pub(crate) fn take_memory_run(&mut self) -> bool {
        std::mem::take(&mut self.stop.memory_run)
    }

    /// One frame: the polls, the run state, the records of this step, their measurements and the trace brightness.
    pub fn step(&mut self, dt_wall: f64) {
        self.step_polls(dt_wall);
        self.sample_capture_rate();
        self.step_guards();
        self.m.pane_visible = self.pane_h() > 0;
        #[cfg(any(target_os = "linux", test))]
        if self.stop.memory_hold {
            self.memory_hold(true);
        }
        let (hw_seg, final_done) = self.step_run_state();
        // another mode, also one chosen while stopped: the next software average starts over. Before, it did only when
        // a record of another mode came, and Average, Normal and Average again in STOP blended the next record into the
        // old average (#701)
        if self.m.acq != AcqMode::Average {
            (self.seen.avg, self.seen.avg_native) = ((HeldView::none(), 0), 0);
        }
        let persist = PERSIST[self.m.persist].1;
        self.step_refresh(dt_wall);
        let live = self.m.n_on() > 0 || self.m.la_on();
        // a source started in STOP (replay) still shows its first record, unless the screen was cleared
        let (session, mut drew) = (self.record_mode(), (false, false, None, None));
        if !session
            && live
            && (self.m.run == RunState::Run
                || self.stop.final_until.is_some()
                || (self.last[0].is_none() && !self.cleared))
        {
            drew = self.step_live(dt_wall, persist, hw_seg);
            self.seen.live = true;
        } else if session {
            // a record session: no live step before it counts for a later stopped one. Nothing merges while it runs,
            // also with RUN on: the drawers get no view (no batch is admitted to them), and what they still hand on is
            // left out each step, so nothing waits in the set for the screen (review of #952)
            self.seen.live = false;
            if let Some(p) = crate::drawpipe::pipe() {
                p.set_view(None, 0, 0);
                p.discard(true, true);
            }
        } else {
            // stopped: what the thread queues or the drawers hand on after the STOP is never shown (RUN starts from new
            // frames): left out at once, so nothing stays in flight at rest (ADR 0088 decision 7); the whole batches of
            // the view stopped at are committed first
            self.src.hw_stopped();
            if let Some(p) = crate::drawpipe::pipe() {
                if std::mem::take(&mut self.seen.live) {
                    self.commit_stopped(p);
                }
                p.discard(true, true);
            }
            // the whole stored record for the view shown (read again by the thread, `stop_replay`), then redraw the
            // stored record with the current scale/offset
            self.step_stopped_redraw();
        }
        // what this step's picture shows and the records it holds (`:SYSTem:PIPeline:PICTures?`, ADR 0088 decision 7)
        self.count_picture(session, live && self.last[0].is_some(), persist, drew);
        if self.seen.view != self.m.view {
            self.seen.view = self.m.view;
            if self.m.view != AView::Scope {
                self.analyzer_update();
            }
        }
        self.step_meas_rows();
        // the final frame was taken (or did not come in time): stopped
        if self.stop.final_until.is_some_and(|t| final_done || self.now > t) {
            self.stop.final_until = None;
            if !final_done {
                self.toast("STOP was not confirmed by acquisition");
            }
            // only an answered request is a STOP in place: after the time limit a `*OPC?` waiting for it is cancelled
            // (-410), not told `1` about a record the thread did not confirm
            if self.m.run == RunState::Stop && final_done {
                self.scpi_finish_operation(OperationToken::Stop(self.stop.final_req));
            }
        }
        if self.m.run == RunState::Stop {
            if !self.record_mode() {
                self.m.status = TrigStatus::Stop;
            }
            self.counts.wfm_rate = 0.0;
        } else if !session && !live {
            // nothing on: the screen's acquisition step is skipped, no frame is shown, so the status of the last one
            // does not stand (#1185)
            self.m.status = TrigStatus::Wait;
        }
        self.step_grade();
    }

    /// The per-frame polls and ticks, and the wall time.
    fn step_polls(&mut self, dt_wall: f64) {
        // the deposit workers (drawpipe.rs) draw the hardware's batches; the other sources have no batches
        crate::drawpipe::set_enabled(self.src.is_hw());
        // System > Features: what is left out runs nothing
        self.features_enforce();
        self.poll_reference_measurements();
        self.poll_catalog_measurements();
        self.math_fit_tick();
        self.sim_poll();
        self.eye_auto_poll();
        self.relayout();
        self.now += dt_wall;
        self.workspace_hold_tick();
        for (_, poll) in POLLS {
            poll(self);
        }
        self.log_tick();
        self.m.clamp_offsets();
    }

    /// Trigger level changes, SINGLE arming, the channels of the platform and the sources that point at them.
    fn step_guards(&mut self) {
        if (self.m.trig_level, self.m.trig_level2) != self.seen.level {
            // the first look (start-up) is no change
            if !self.seen.level.0.is_nan() {
                self.seen.level_changed = self.now;
            }
            self.seen.level = (self.m.trig_level, self.m.trig_level2);
        }
        // SINGLE armed: from here on only what comes after the press counts
        let single = self.m.trig_mode == TrigMode::Single && self.m.run == RunState::Run;
        if single && !self.single_armed {
            self.m.hw_stamp += 1;
            self.hw_avg_restart();
        }
        self.single_armed = single;
        self.bus_candidate_guard_tick();
        // 2-channel models: CH3/CH4 stay off whatever switched them on (setups, autoset, demos, SCPI)
        if self.m.fit_platform() {
            self.mark_changed();
        }
        if let WaveId::Ch(c) = self.sources.a {
            if c >= n_ch() {
                self.sources.a = WaveId::Ch(0);
            }
        }
        if let WaveId::Ch(c) = self.sources.b {
            if c >= n_ch() {
                self.sources.b = WaveId::Ch(0);
            }
        }
        if self.ref_page.src >= n_ch() {
            self.ref_page.src = n_ch() - 1;
        }
        self.auto_step();
        self.sysinfo_poll();
        self.cal_poll();
    }

    /// RUN and STOP edges: segments, average restart, the final frame of a STOP; the segment switch and whether
    /// the final frame is taken.
    fn step_run_state(&mut self) -> (bool, bool) {
        // segmented recording: a new RUN/SINGLE starts a new set of segments
        let running = self.m.run == RunState::Run;
        let hw_seg = self.seg_hw_on();
        // RUN after STOP: the hardware average starts over (stock clears it on every state change)
        if running && !self.seen.running {
            self.hw_avg_restart();
            // the final-frame request of the next STOP, counted here so that a `*OPC?` taken with the STOP, before
            // this step sees it, waits for it (`OperationToken::Stop`)
            self.stop.final_req += 1;
            // Starting acquisition leaves playback, even if segmented recording was switched off. A record shown from
            // it keeps no raw frame: STOP before a record of this run has nothing of its own to read again.
            if self.history.pos.is_some() || self.seg.pos.is_some() {
                if let Some(shown) = self.last[0].as_mut() {
                    shown.raw = None;
                }
            }
            self.history.pos = None;
            (self.seg.pos, self.seg.view) = (None, None);
            self.seg.times.clear();
            if self.m.segments > 0 {
                self.seg.n = 0;
                self.history.recs.clear();
                if hw_seg {
                    self.seg.run += 1;
                }
            }
        }
        // STOP of a deep record on pairs with raw deep measurements: the hardware reads the newest frame raw and
        // stops arming; until it is here the records go on (docs/fork/stop-exact.md)
        if !running && self.seen.running {
            if self.stop_wants_final() {
                self.stop.final_until = Some(self.now + STOP_FINAL_WAIT);
            } else {
                self.scpi_finish_operation(OperationToken::Stop(self.stop.final_req));
            }
        }
        // held while stopped, unless the screen still waits for a first record (a source started in STOP, as the
        // record path below takes it); a Clear in STOP leaves the screen empty, not the thread free to arm
        let needs_raw = self.needs_raw();
        let hold = !running && (self.last[0].is_some() || self.cleared);
        let zoom = self.m.zoom.then(|| self.zoom_draw_model());
        let fast = self.fast_ok() && (self.m.acq != AcqMode::Average || self.average_full());
        let (w, h, zw, zh) = (self.ph.w, self.ph.h, self.phz.w, self.phz.h);
        let epoch = self.statistics_epoch();
        let mut candidate = self.mixed_bus_mode().then(|| self.mixed_bus_hardware_model());
        let request = candidate.as_mut().unwrap_or(&mut self.m);
        let final_done = self.src.hw_hold(request, hold, self.stop.final_req, needs_raw, self.stop.memory_hold, |m| {
            if let Some(p) = crate::drawpipe::pipe() {
                // a pipe started after a clear of the statistics (the source was not hardware) knows the epoch before
                // the view admits a batch
                p.set_statistics(epoch);
                p.set_view_zoom(fast.then_some(m), w, h, zoom.as_ref().map(|z| (z, zw, zh)));
            }
        });
        if let Some(candidate) = candidate {
            self.m.hw_stamp = candidate.hw_stamp;
        }
        self.seen.running = running;
        // the clock floors while the hardware runs (`clockfloor`, `perf.clocks`)
        if self.src.is_hw() {
            crate::clockfloor::running(running);
        }
        if hw_seg {
            self.seg_poll(running);
        }
        if !running {
            self.cancel_demo_acquisition();
        }
        (hw_seg, final_done)
    }

    /// Record mode plays or refreshes its reference; a STOP refreshes the captured view and its measurements.
    fn step_refresh(&mut self, dt_wall: f64) {
        if self.record_mode() {
            if self.m.run == RunState::Run {
                self.sim_play = true;
            }
            self.sim_tick(dt_wall);
            if self.m.run == RunState::Stop {
                self.refresh_stopped_reference();
            }
        }
        if self.m.run == RunState::Stop && !self.record_mode() {
            self.refresh_capture_view();
            self.refresh_stopped_measurements();
        }
    }

    /// The records of this step: the fast path, the record loop, the rates and the measurement of the newest. Returns
    /// a newly acquired frame drawn, the workers late, the merged batches' latency and earliest target (`Drew`).
    fn step_live(&mut self, dt_wall: f64, persist: f32, hw_seg: bool) -> super::picture::Drew {
        if self.m.run == RunState::Run {
            if let Some(capture) = self.stop.raw.take() {
                self.last[0] = Some(capture);
            }
            self.stop.ti_off = None;
            self.stop.pic = None;
        }
        // a changed setting while running: the picture is replaced when the next record is drawn, not at once. A step
        // without a record (a slow time base, a Normal sweep waiting for its trigger) kept an empty screen, and every
        // step of the trigger level looked like a trigger that had stopped working (#280). Kept until a record clears it
        let deferred = self.dirty_map && self.m.run == RunState::Run;
        if self.dirty_map && !deferred {
            self.ph.clear();
            self.phz.clear();
            self.dirty_map = false;
        }
        // minimum persistence: replace the picture when a new record arrives, not every frame (at large depths
        // the hardware delivers fewer records than frames, and clearing each frame made the trace flicker). Timed
        // persistence the same way: the picture ages when a record arrives, by the time since the last one. Aged
        // every frame, the newest record faded out before the next came, and the trace pulsed at slow time bases
        // and deep memory (#441); with a record every frame it is the same
        self.seen.unaged += dt_wall;
        let renew = if persist == 0.0 || deferred {
            Renew::Clear
        } else if persist > 0.0 {
            Renew::Decay((-self.seen.unaged / persist as f64).exp() as f32)
        } else {
            Renew::Keep
        };
        let fast = self.fast_ok();
        if !fast {
            self.src.hw_take_all();
        }
        let k = match self.m.trig_type {
            // fast path: it draws the queue on several cores, the record is the newest frame only (frames that
            // come in meanwhile wait for the next screen's fast path instead of a full record each, one by one)
            _ if fast => 1,
            // the hardware source delivers batches: draw up to 48 queued records per frame
            _ if matches!(self.src, Source::Hw { .. }) => 48,
            TrigType::Edge | TrigType::Pattern => 6,
            TrigType::Video => 1,
            _ => 2,
        };
        // the newest raw deep record of this step (deepmeas.rs): with one frame per batch (2 ms/div and up at
        // 10 M) the next pair frame is often queued behind it, which drew it on the fast path or replaced it as
        // the record, and the measurement stayed at the last one for good (unit 2026-11-13)
        let mut take = StepTake {
            got: 0,
            reread: 0,
            folded: 0,
            folded_reread: 0,
            ta: 0.0,
            td: 0.0,
            renew,
            deep_raw: crate::deepmeas::want(&self.m).is_some(),
            raw_rec: None,
            live_pairs: self.last[0]
                .as_ref()
                .and_then(|r| r.raw.as_ref())
                .is_some_and(|r| crate::compress::live(&r.frame)),
            late: false,
            latency: None,
            target: None,
            tapped: 0,
            stood_in: 0,
        };
        if !fast {
            if let Some(p) = crate::drawpipe::pipe() {
                // nothing merges or folds off the fast path: what the drawers still hand on is left out
                p.set_view(None, 0, 0);
                p.discard(true, true);
            }
        }
        // fast display path (fastdraw.rs): every queued frame but the newest straight into the phosphor map
        if fast {
            self.step_fast_frames(&mut take);
        }
        self.step_records(&mut take, k, dt_wall, hw_seg);
        // a record the workers draw drew nothing here: under a new view the held picture is drawn again, as when no
        // record came
        self.redraw_held(take.got + take.stood_in);
        if take.renew == Renew::Keep {
            self.seen.unaged = 0.0;
        }
        if deferred && take.renew == Renew::Keep {
            // the first record after the change was drawn on a cleared picture (`step_commit` and the fast path renew
            // the zoom picture with the main one)
            self.dirty_map = false;
        }
        self.step_rates(&take, dt_wall, persist);
        self.step_measure(&mut take);
        let (fresh, late) = take.picture();
        (fresh, late, take.latency, take.target)
    }

    /// A new time base, delay, zoom, vertical scale, offset or channel while running and no record came: the held
    /// record is drawn again at its own times and volts, as after a STOP. The picture of the old view stayed, and a
    /// 2 ms record taken at 0.2 ms/div filled the whole screen at 10 ms/div while the scope waited for a trigger
    /// (#548); a sine of ±1 V kept its height of two divisions at 0.5 V/div, and an offset moved the grid but not the
    /// trace (#578). A zoom switched without `dirty_map` counts too; a changed trigger level keeps the picture as it
    /// is (#280).
    fn redraw_held(&mut self, got: usize) {
        let view = HeldView::of(&self.m);
        if got > 0 || self.seen.drawn.h.0.is_nan() {
            self.seen.drawn = view;
            return;
        }
        if self.m.run != RunState::Run || view == self.seen.drawn {
            return;
        }
        self.seen.drawn = view;
        self.ph.clear();
        self.phz.clear();
        if let Some(rec) = self.last[0].clone() {
            // the zoom pane from the stored samples at its own window, as `step_commit` and the STOP redraw do
            let detail = self.captured_record_view(&rec, (tscales()[self.m.zscale], self.m.zdelay));
            let zw = self.z_weights(&rec);
            self.draw_channels(&rec, detail.as_deref(), zw.as_deref(), 24 * 6);
        }
    }

    /// Fast display path: the queued frames straight into the phosphor map, and the batch pipeline's merge.
    fn step_fast_frames(&mut self, take: &mut StepTake) {
        let t0 = std::time::Instant::now();
        // read before the merge: a batch fed later was not there when the step looked
        take.late = crate::drawpipe::pipe().is_some_and(|p| p.busy());
        let frames = self.src.drain_newest();
        // the newest raw deep record, also of a frame the workers draw (its readers are the screen's)
        let average = self.m.acq == AcqMode::Average;
        if let Some(f) = frames.iter().rev().find(|f| !average && take.deep_raw && crate::deepmeas::deep_raw_frame(f)) {
            take.raw_rec = Some(crate::wave::hw_record(&self.m, f.clone()));
        }
        // the live compression's raw read with a newer frame behind it: the record to measure (`step_measure`)
        take.live_pairs |= frames.iter().any(crate::compress::live);
        if let Some(f) = frames.iter().rev().find(|f| !average && take.live_pairs && crate::compress::live_raw(f)) {
            take.raw_rec = take.raw_rec.take().or_else(|| Some(crate::wave::hw_record(&self.m, f.clone())));
        }
        let frames = Self::own_frames(take, frames);
        if average {
            self.step_average_frames(take, frames, t0);
            return;
        }
        let zoom = self.m.zoom.then(|| self.zoom_draw_model());
        if !frames.is_empty() {
            let renew = std::mem::replace(&mut take.renew, Renew::Keep);
            self.ph.renew(renew);
            self.phz.renew(renew);
        }
        // the zoom picture from the same frames, on this thread: with the workers drawing the batches only the newest
        // frame of each comes here
        if let Some(zm) = &zoom {
            for f in &frames {
                crate::drawpipe::draw_frame(&mut self.phz, zm, f, None);
            }
        }
        let n = frames.len();
        take.reread += frames.iter().filter(|f| f.reread).count();
        if n > 0 && self.fast_draw_all(frames, fast_helpers()) > 0 {
            self.m.status = TrigStatus::Triggered;
        }
        take.got += n;
        let ms = t0.elapsed().as_secs_f32() * 1000.0;
        take.td += ms;
        self.fast.t += 0.05 * (ms - self.fast.t);
        if n > 0 && ms > 0.0 {
            // as many as would have filled the budget at this pace: with a fixed part in each screen's time
            // (starting the helpers) this settles where the time meets the budget. Down only when the budget
            // was exceeded, up only when the take was the limit: the hardware delivers in bursts, and a screen
            // with a few frames says nothing about how many fit
            self.fast.take = fast_take_next(self.fast.take, n, ms, self.fast_budget());
        }
        // batch mode: the other frames of the batches, drawn by the deposit workers (drawpipe.rs)
        if let Some(p) = crate::drawpipe::pipe() {
            // nothing new drawn yet while a batch due in this step is still drawn: the merge waits for it, asleep,
            // within the step's room (the rest of the step, drawing and showing the picture), and shows it now
            let t1 = std::time::Instant::now();
            if take.late && n == 0 {
                let own = (self.times.step - self.fast.wait).max(0.0) + self.times.render + self.times.present;
                p.await_due((own * 1e6) as u64);
            }
            self.fast.wait += 0.05 * (t1.elapsed().as_secs_f32() * 1000.0 - self.fast.wait);
            let t1 = std::time::Instant::now();
            let (w, h, zw, zh) = (self.ph.w, self.ph.h, self.phz.w, self.phz.h);
            // the statistics of batches fed before a clear of the statistics are left out (`drawpipe::stats_epoch`); the
            // epoch is set before the view, so a batch the new view admits never carries the old one
            p.set_statistics(self.statistics_epoch());
            p.set_view_zoom(Some(&self.m), w, h, zoom.as_ref().map(|z| (z, zw, zh)));
            let phz = zoom.is_some().then_some(&mut self.phz);
            let d = p.merge(&mut self.ph, phz, &mut take.renew, &mut self.fast.edges, &mut self.fast.off);
            // the Average's runs of before are folded by no step of this mode
            p.discard(false, true);
            if d.triggered > 0 {
                self.m.status = TrigStatus::Triggered;
            }
            take.got += d.frames as usize;
            take.latency = d.oldest.map(|t| t.elapsed().as_nanos().min(u64::MAX as u128) as u64);
            take.target = d.target;
            self.fold_merged(&d);
            take.td += t1.elapsed().as_secs_f32() * 1000.0;
        }
    }

    /// The first stopped step (the maintainer's decision for step 3c): the whole batches of the view stopped at that the
    /// screen has not merged yet are committed (`Pipe::commit_stopped`): used, their statistics folded, each batch
    /// accounted, without drawing them, as the stopped picture is the newest record's (`step_stopped_redraw`). A batch
    /// not whole yet is left out by a later stopped step, as one of another view.
    fn commit_stopped(&mut self, p: &crate::drawpipe::Pipe) {
        p.set_statistics(self.statistics_epoch());
        let d = p.commit_stopped(&mut self.fast.edges, &mut self.fast.off);
        self.fold_merged(&d);
        self.counts.used += d.frames;
        self.counts.wfm_total += d.frames;
        crate::board::pipe::Counters::add(&crate::board::pipe::counters().used, d.frames);
    }

    /// The software Average on the fast path (#582): the queued frames are not drawn but folded into the running
    /// average (`fold_average`), their screen records made on several cores; the newest frame comes as the record and
    /// is blended and drawn as before (`condition_record`, `draw_channels`). The picture then shows one averaged trace a
    /// screen, not each step of the average one over the other. The deposit workers take no batches: the average needs
    /// the frames in order.
    fn step_average_frames(&mut self, take: &mut StepTake, frames: Vec<crate::board::Frame>, t0: std::time::Instant) {
        // the deposit workers fold the other frames of the batches in runs (`drawpipe::average`)
        let runs = crate::drawpipe::pipe().map(|p| self.average_runs(p)).unwrap_or_default();
        let n = frames.len() + runs.iter().map(|r| r.frames).sum::<usize>();
        let rereads = frames.iter().filter(|f| f.reread).count();
        (take.reread, take.folded_reread) = (take.reread + rereads, take.folded_reread + rereads);
        if n > 0 && self.fold_average(frames, runs, fast_helpers()) > 0 {
            self.m.status = TrigStatus::Triggered;
        }
        (take.got, take.folded) = (take.got + n, take.folded + n);
        let ms = t0.elapsed().as_secs_f32() * 1000.0;
        take.td += ms;
        self.fast.t += 0.05 * (ms - self.fast.t);
        if n > 0 && ms > 0.0 {
            self.fast.take = fast_take_next(self.fast.take, n, ms, self.fast_budget());
        }
    }

    /// The deposit workers' runs of the software Average, and their view for the frames to come. A run is folded at
    /// 1/count, so while the average starts (a plain mean of its first `count` records, `avg_next`) the workers take
    /// no batches and the acquisition thread queues every frame for this loop, which folds each at 1/k
    /// (`fold_average`). Before, the workers' runs were left out while it started, and with fast drawing and Average
    /// 512 it took many more records than the count to fill (#701).
    pub(super) fn average_runs(&self, p: &crate::drawpipe::Pipe) -> Vec<crate::drawpipe::average::Run> {
        p.set_view(self.average_full().then_some(&self.m), self.ph.w, self.ph.h);
        // the Average merges no maps: sets drawn before it are left out
        p.discard(true, false);
        p.take_average()
    }

    fn average_full(&self) -> bool {
        let (view, n) = self.seen.avg;
        self.last[0].is_some() && view == HeldView::of(&self.m) && n >= self.m.avg_count.max(1)
    }

    /// `frames` folded, oldest first, into the running average the newest record is blended with (`last`), as
    /// `condition_record` blends each record; their screen records (`wave::hw_record`) made on `helpers` threads
    /// besides this one. Nothing to fold into before the first record. Returns the frames that counted as triggered.
    pub(super) fn fold_average(
        &mut self,
        frames: Vec<crate::board::Frame>,
        runs: Vec<crate::drawpipe::average::Run>,
        helpers: usize,
    ) -> usize {
        let m = &self.m;
        // a frame the FPGA averaged already (queued before a switch to the software average) is not averaged again,
        // as in `condition_record`
        let frames: Vec<_> = frames.into_iter().filter(|f| !f.hw_avg).map(std::sync::Arc::new).collect();
        let window = m.time_per_div() as f64 * HDIV as f64;
        let t_first = m.delay as f64 - window / 2.0;
        // each frame's screen record as `wave::hw_record` makes it, from the frame itself (no copy of it)
        let mut recs =
            crate::fastdraw::par_map(helpers, &frames, |f| crate::wave::to_record(f, m, 3600, window, t_first));
        // the records hold the only references to the frames, which are blended in place (`average_native`)
        let seqs: Vec<u64> = frames.iter().map(|f| f.seq).collect();
        drop(frames);
        let count = m.avg_count.max(1);
        let view = HeldView::of(m);
        let triggered = recs.iter().filter(|r| r.triggered).count() + runs.iter().map(|r| r.triggered).sum::<usize>();
        // after a Clear or before the first record the oldest queued record starts the average, and the others
        // and the workers' runs are blended into it in the frames' order, as on the record path
        let mut fold = recs.iter_mut().zip(seqs).map(|(r, s)| (s, r)).peekable();
        // a new average (a Clear, a new view, `avg_next`) starts from the oldest queued record; the workers' runs of
        // frames before it are older than the average and are left out, and so is a run without a record to start from
        let mut from = 0;
        if self.last[0].is_none() || self.seen.avg.0 != view {
            let Some((s, r)) = fold.next() else { return triggered };
            (self.last[0], from, self.seen.avg, self.seen.avg_native) = (Some(r.clone()), s + 1, (view, 1), 1);
        }
        let Some(avg) = self.last[0].as_mut() else { return 0 };
        let (n, native) = (&mut self.seen.avg.1, &mut self.seen.avg_native);
        let mut runs = runs.iter().filter(|r| r.seq >= from).peekable();
        loop {
            let run_first = match (runs.peek(), fold.peek()) {
                (Some(r), Some((s, _))) => r.seq < *s,
                (Some(_), None) => true,
                (None, Some(_)) => false,
                (None, None) => break,
            };
            if run_first {
                // a run is folded at 1/count: one taken while the average starts over (1/k) is left out; the workers
                // take no batches then (`average_runs`)
                let run = runs.next().expect("a run");
                if *n >= count {
                    run.apply(&mut avg.ch);
                }
                continue;
            }
            let (_, rec) = fold.next().expect("a record");
            *n = n.saturating_add(1);
            let a = 1.0 / (*n).min(count) as f32;
            for c in 0..NCH {
                if rec.ch[c].len() == avg.ch[c].len() {
                    for (p, &x) in avg.ch[c].iter_mut().zip(&rec.ch[c]) {
                        *p = if p.is_finite() { *p + (x - *p) * a } else { x };
                    }
                }
            }
            // the native record the same way; the workers' runs hold none, so it averages the frames folded here
            if let Some(mut raw) = rec.raw.take() {
                fold_native(&mut raw, avg.raw.as_ref(), native, count);
                avg.raw = Some(raw);
            }
        }
        triggered
    }

    /// Up to `k` records from the source, each through the zone and protocol triggers before it is kept.
    fn step_records(&mut self, take: &mut StepTake, k: usize, dt_wall: f64, hw_seg: bool) {
        let mut catalog_pending = false;
        for _ in 0..k {
            let t0 = std::time::Instant::now();
            let r = self.acquire_bus_candidate(dt_wall / k as f64);
            take.ta += t0.elapsed().as_secs_f32() * 1000.0;
            if r.is_none() && self.bus_candidate_waiting() {
                break;
            }
            // a hardware record the zone or protocol trigger refuses below is not yet counted, neither used nor left
            // out (ADR 0088 decision 7): a gap in the balance of `:SYSTem:PIPeline:COUNt?` (docs/scpi.md)
            // the zone trigger reads the extremes of each record, before the Average folds it (`wave::extremes`)
            let (m, zones) = (&self.m, self.m.zones.iter().any(|z| z.usable()));
            let refused = |rec: &Record| {
                zones && !crate::zone::pass(&m.zones, &crate::wave::extremes(rec, m)[..], rec.t0, rec.dt)
            };
            match r {
                Some(mut rec) if refused(&rec) => {
                    // zone trigger: not a qualifying record
                    let _ = &mut rec;
                    self.zone_trig.drops += 1;
                }
                // protocol trigger, Normal and Single: the hardware fires on every edge of the line, only the decoder
                // decides; Single waits on for the record that holds the event
                Some(rec)
                    if self.m.trig_type == TrigType::Bus
                        && !self.mixed_bus_mode()
                        && self.m.trig_mode != TrigMode::Auto
                        && !rec.triggered
                        && !rec.partial
                        && self.bus_can_match(&rec) =>
                {
                    self.m.status = TrigStatus::Wait;
                }
                Some(rec) => {
                    let reread = rec.raw.as_ref().is_some_and(|r| r.frame.reread);
                    // Snapshot the newest delivery before a final reread replaces its inputs.
                    if reread && catalog_pending {
                        self.start_catalog_statistics();
                    }
                    catalog_pending = !reread;
                    take.reread += usize::from(reread);
                    if self.step_commit(rec, take, hw_seg) {
                        break;
                    }
                }
                None => {}
            }
            if self.m.run == RunState::Stop && self.stop.final_until.is_none() {
                break;
            }
        }
        if catalog_pending {
            self.start_catalog_statistics();
        }
    }

    /// One record kept: conditioned, drawn, into the history, and the end of segments or SINGLE; true stops the
    /// loop.
    fn step_commit(&mut self, mut rec: Record, take: &mut StepTake, hw_seg: bool) -> bool {
        self.bus_candidate_committed();
        self.m.status = if rec.triggered { TrigStatus::Triggered } else { TrigStatus::Auto };
        self.condition_record(&mut rec);
        // the deposit workers draw this record with its batch (`Frame::drawn`): here it is the record for the other
        // readers, and their merge brings it into the picture
        let tapped = super::records::drawn_by_workers(Some(&rec)).is_some();
        // ... unless the step's merge brought no batch while the workers still draw theirs (`StepTake::late`) and the
        // picture is replaced by the next record (minimum persistence, nothing drawn yet this step): the screen draws
        // this copy as the stand-in for its batch, as the early-newest route did. The barrier shows a batch only
        // whole, so a step whose batch is a little late kept the last picture (unit 2026-12-08: up to 15 % late steps
        // once every view drew the newest inside its batch). The merge that brings the batch replaces the stand-in
        // (`Pipe::merge` swaps its maps in): the record is drawn into the picture of that step once, and counted by
        // the batch only (`StepTake::stood_in`). Not with several maps (`STAND_IN_MAPS`: it cost more records than the
        // late steps it saved), nor under the lock (`Pipe::locked`, #998: one record among a step's is the flicker).
        let maps = self.m.ch.iter().filter(|c| c.on).count() * if self.m.zoom { 2 } else { 1 };
        let minimum = PERSIST[self.m.persist].1 == 0.0 && !crate::drawpipe::pipe().is_some_and(|p| p.locked());
        let stand_in = tapped && take.stands_in(minimum, self.fast_ok() && self.m.acq != AcqMode::Average, maps);
        // the picture of this step is every frame of it (the fast path's and this record), cleared or aged once
        // before the first of them. Not for a record the workers draw: the merge that brings it renews the picture
        // (`Pipe::merge`), and until then the picture held stays, as on a step without a record
        if !tapped || stand_in {
            let renew = std::mem::replace(&mut take.renew, Renew::Keep);
            self.ph.renew(renew);
            self.phz.renew(renew);
        }
        let zv = (tscales()[self.m.zscale], self.m.zdelay);
        let detail = self.captured_record_view(&rec, zv);
        let t1 = std::time::Instant::now();
        let zw = self.z_weights(&rec);
        // the fast path draws the other frames of the picture from their samples (`draw_frame`): the
        // newest one the same way, or it adds other counts per pixel than they do (with dots 3600 record points
        // against a frame's samples) and the grading of the picture follows how many of each it holds:
        // the trace flickered with the batch sizes (docs/fork/flicker.md)
        // (in Average the record is the blended average, drawn as the record path draws it)
        let from_frame = self.fast_ok() && self.m.acq != AcqMode::Average;
        let frame = rec.raw.as_ref().filter(|_| from_frame).map(|r| r.frame.clone());
        if tapped && !stand_in {
            // their merge brings it (above)
        } else if let Some(f) = frame {
            // a stand-in's trigger statistics are counted with its batch
            let stats =
                (!stand_in).then_some(crate::drawpipe::Stats { edges: &mut self.fast.edges, off: &mut self.fast.off });
            crate::drawpipe::draw_frame(&mut self.ph, &self.m, &f, stats);
            if self.m.zoom {
                let zm = self.zoom_draw_model();
                crate::drawpipe::draw_frame(&mut self.phz, &zm, &f, None);
            }
        } else {
            self.draw_channels(&rec, detail.as_deref(), zw.as_deref(), 24);
        }
        take.td += t1.elapsed().as_secs_f32() * 1000.0;
        if self.history.recs.len() >= if hw_seg { HISTORY } else { HISTORY.max(self.seg_count()) } {
            self.history.recs.pop_front();
        }
        // a deep LA record is tens of MB: the history keeps the LA of short records only
        let la = rec.la.clone().filter(|l| l.words.len() <= HISTORY_LA_WORDS);
        self.history.recs.push_back(Record { raw: None, la, ..rec.clone() });
        self.history.pos = None;
        self.mask_test(&rec);
        if take.deep_raw && rec.raw.as_ref().is_some_and(|r| crate::deepmeas::deep_raw_frame(&r.frame)) {
            take.raw_rec = Some(rec.clone());
        }
        self.last[0] = Some(rec);
        self.cleared = false;
        if tapped {
            take.tapped += 1;
            take.stood_in += stand_in as usize;
        } else {
            take.got += 1;
        }
        self.counts.records += 1;
        if self.m.segments > 0 {
            self.seg.n += 1;
            // hardware segments end when the thread has read them all back (`seg_poll`)
            if !hw_seg && self.seg.n >= self.seg_count() {
                if self.m.trig_mode == TrigMode::Single {
                    self.scpi_finish_operation(OperationToken::Single(self.ops.single));
                }
                self.m.run = RunState::Stop;
                self.toast(&format!("{} segments recorded", self.seg.n));
                return true;
            }
        } else if self.m.trig_mode == TrigMode::Single && !self.last[0].as_ref().is_some_and(|r| r.partial) {
            self.scpi_finish_operation(OperationToken::Single(self.ops.single));
            self.m.run = RunState::Stop;
            return true;
        }
        false
    }

    /// The weight of the next record in the software average, None when it starts the average over: after a Clear,
    /// at a new time base, delay, zoom, vertical scale, offset or channel (`HeldView`), or in another mode before.
    /// The stock firmware starts over at each of these but the channel (not measured) and not at a new trigger level
    /// (DHO804, 2026-11-29). The k-th record since the start counts 1/k up to the count, a plain mean, as the stock
    /// starts; 1/count after. Before, the first record counted in full and faded at 1/count a record: at Average 128
    /// a record of the old view, or a frame of it still queued, stayed in the picture for seconds.
    fn avg_next(&mut self) -> Option<f32> {
        let view = HeldView::of(&self.m);
        let (seen, n) = &mut self.seen.avg;
        if self.last[0].is_none() || *seen != view {
            (*seen, *n) = (view, 1);
            return None;
        }
        *n = n.saturating_add(1);
        Some(1.0 / (*n).min(self.m.avg_count.max(1)) as f32)
    }

    /// The channel conditioning of a software source and the software average.
    fn condition_record(&mut self, rec: &mut Record) {
        for c in 0..NCH {
            if self.m.ch[c].on
                && !rec.ch[c].is_empty()
                && !self.src.is_hw()
                && !rec.raw.as_ref().is_some_and(|raw| raw.conditioned)
            {
                let dt = rec.dt;
                condition(&self.m, c, &mut rec.ch[c], dt);
            }
        }
        // the FPGA averaged the frame already: blending would average the average
        let hw_avg = rec.raw.as_ref().is_some_and(|r| r.frame.hw_avg);
        // another mode: nothing to blend, the average starts over at its next record (`step`)
        if self.m.acq != AcqMode::Average {
            return;
        }
        if hw_avg {
            // a whole average: a frame of the software average after it (a switch to it) is blended at 1/count
            self.seen.avg = (HeldView::of(&self.m), self.m.avg_count.max(1));
            self.seen.avg_native = self.m.avg_count.max(1);
        } else if let Some(a) = self.avg_next() {
            if let Some(prev) = &self.last[0] {
                let average = kernels().average;
                for c in 0..NCH {
                    if rec.ch[c].len() == prev.ch[c].len() {
                        average(&mut rec.ch[c], &prev.ch[c], a);
                    }
                }
                if let Some(raw) = rec.raw.as_mut() {
                    fold_native(raw, prev.raw.as_ref(), &mut self.seen.avg_native, self.m.avg_count);
                }
            }
        } else {
            self.seen.avg_native = 1;
        }
    }

    /// Trigger status, picture frames, record interval, timings and waveform rate of this step.
    fn step_rates(&mut self, take: &StepTake, dt_wall: f64, persist: f32) {
        // WAIT only when the whole frame brought nothing (the hardware source delivers a new record only every
        // few attempts; an empty attempt must not override TRIG'D)
        // at large depths the hardware delivers fewer records than frames: WAIT only after 0.5 s without one, or
        // 1.5 record lengths at slow time bases (a 1 s record at 100 ms/div comes once per second), or 2.5 usual
        // record intervals (a 125 M record takes ~1 s to read)
        let wait_after = 0.5f64.max(1.5 * HDIV as f64 * self.m.time_per_div() as f64).max(2.5 * self.seen.rec_iv);
        // `trig.hw_status = on`: the SCU says whether the TPU fired or the auto timeout forced the batch; it
        // overrides what the software refinement concluded (docs/fork/trigger-lockin.md)
        if take.took() {
            if let Some((_, Some(tpu))) = self.src.hw_trig_fired() {
                self.m.status = if tpu { TrigStatus::Triggered } else { TrigStatus::Auto };
            }
        }
        // minimum persistence shows the frames of this step alone: their number grades the picture (`picture_ref`)
        if persist != 0.0 {
            self.grade.frames = 0;
        } else if take.got + take.stood_in > take.folded {
            self.grade.frames = (take.got + take.stood_in - take.folded) as u32;
        }
        if take.took() {
            if !std::mem::take(&mut self.seen.forced) {
                let iv = (self.now - self.seen.rec_t).min(2.0);
                self.seen.rec_iv += 0.3 * (iv - self.seen.rec_iv);
            }
            self.seen.rec_t = self.now;
        } else if self.m.run == RunState::Run && self.now - self.seen.rec_t > wait_after {
            self.m.status = TrigStatus::Wait;
        }
        self.times.acq += 0.05 * (take.ta - self.times.acq);
        self.times.draw += 0.05 * (take.td - self.times.draw);
        let rate = take.got as f32 / dt_wall.max(1e-3) as f32;
        self.counts.wfm_rate += 0.1 * (rate - self.counts.wfm_rate);
        self.counts.wfm_total += take.got as u64;
        // a frame read once more is no new use (`Frame::reread`, ADR 0088 decision 7): the acquisition it shows was
        // counted once under its own outcome, used or left out, whether this screen saw it or not
        let used = (take.got - take.reread) as u64;
        self.counts.used += used;
        crate::board::pipe::Counters::add(&crate::board::pipe::counters().used, used);
    }

    /// The measurement of this step's record, now or in the background, and the analyser updates.
    fn step_measure(&mut self, take: &mut StepTake) {
        // deep record on min/max pairs while raw reads of its screen window come (deepmeas.rs): the
        // measurement stays that of the last raw record
        let shown = self.last[0].as_ref().and_then(|r| r.raw.as_ref()).map(|r| &*r.frame);
        let hold = crate::deepmeas::hold(&self.m, shown) || crate::compress::hold(&self.m, shown);
        if take.took() {
            let p0 = std::time::Instant::now();
            if hold {
                // the measurement shown stays that of the last raw deep record, or of this step's
                if let Some(r) = take.raw_rec.take() {
                    if self.meas_bg.worker.is_some() {
                        self.meas_bg.want = true;
                        self.meas_bg.want_epoch = self.statistics_epoch();
                        self.meas_bg.pending = Some((r, self.statistics_epoch()));
                    } else {
                        self.measure_rec(&r);
                        (self.meas_bg.new, self.meas_bg.drawn) = (true, super::records::drawn_by_workers(Some(&r)));
                    }
                }
            } else if self.meas_bg.worker.is_some() {
                // the result for the last record is still good when it comes after this one: `meas_bg.n` only
                // changes where a result out becomes wrong (a clear, measuring here at once); one from before a
                // statistics clear is shown but not counted (`Ui::statistics_epoch`)
                self.meas_bg.want = true;
                self.meas_bg.want_epoch = self.statistics_epoch();
                // Keep a raw record that held pairs can replace before the worker is free.
                self.meas_bg.pending = self
                    .retain_raw_for_measurement(shown, take.live_pairs)
                    .then(|| (self.last[0].clone().expect("raw record"), self.statistics_epoch()));
            } else {
                self.measure_last();
                let drawn = super::records::drawn_by_workers(self.last[0].as_ref());
                (self.meas_bg.new, self.meas_bg.drawn) = (true, drawn);
            }
            let p1 = std::time::Instant::now();
            self.analyzer_update_live();
            self.monitor_analyzer_update();
            self.protocol_watch();
            self.bode_update();
            let p2 = std::time::Instant::now();
            self.prof_add(0, p1 - p0);
            self.prof_add(1, p2 - p1);
        }
    }

    /// Stopped: the stored record for the view shown, redrawn with the current scale and offset.
    fn step_stopped_redraw(&mut self) {
        self.stop_replay();
        self.ph.clear();
        self.phz.clear();
        let zv = (tscales()[self.m.zscale], self.m.zdelay);
        let detail = self.captured_view(zv);
        // the view read again as pairs while the raw record of the STOP is the one measured: the pairs are drawn
        let shown = self.stop_picture().cloned().or_else(|| self.last[0].clone());
        if let Some(rec) = shown {
            let zw = self.z_weights(&rec);
            self.draw_channels(&rec, detail.as_deref(), zw.as_deref(), 24 * 6);
        }
    }

    /// The workers' statistics of a merge (`drawpipe::Merged`) into the Measure page's (`mstat_fold`): of a batch's
    /// newest record the rows its copy has not counted yet (`Tally`). Kept while the rows do not exist (after a
    /// reset), until the first measured record makes them (`step_meas_rows`).
    fn fold_merged(&mut self, d: &crate::drawpipe::Merged) {
        let tally = &mut self.meas_bg.tally;
        let mut folds = std::mem::take(&mut tally.waiting);
        crate::framestats::add_folds(&mut folds, &d.folds);
        for (seq, f) in &d.newest {
            let rows: crate::framestats::Folds =
                f.iter().filter(|x| x.1.n > 0 && tally.first(*seq, x.0)).cloned().collect();
            crate::framestats::add_folds(&mut folds, &rows);
        }
        if self.results.rows.len() < self.m.meas.len() {
            self.meas_bg.tally.waiting = folds;
        } else {
            self.mstat_fold(&folds);
        }
    }

    /// The rows of the newest measurement into the trends, the counter and the statistics. A record the deposit
    /// workers drew with its batch they measure too: each of its rows counts once, from its copy here or from their
    /// statistics, whichever comes first (`Tally`; ADR 0098: the screen's copy is the tap, no second contribution).
    fn step_meas_rows(&mut self) {
        // the measurements of the newest record (in the background: when they are done, also after a stop)
        self.meas_poll();
        if std::mem::take(&mut self.meas_bg.new) {
            let rows = self.meas_rows();
            self.trend_update(self.results.rows.is_empty(), &rows);
            self.results.rows.resize(rows.len(), MStat::default());
            self.counter_update();
            // the workers' statistics merged before the rows were there
            let waiting = std::mem::take(&mut self.meas_bg.tally.waiting);
            self.mstat_fold(&waiting);
            let drawn = self.meas_bg.drawn;
            for (i, row) in rows.iter().take(self.m.meas.len() + self.m.meas2.len()).enumerate() {
                let key = self.m.meas.get(i).and_then(|&(k, s)| s.ch().map(|c| (k, c)));
                // a row without a value claims nothing: the workers may have one
                let once = |t: &mut Tally| drawn.zip(key).is_none_or(|(seq, key)| t.first(seq, key));
                if row.v.is_finite() && once(&mut self.meas_bg.tally) {
                    self.results.rows[i].add(row.v);
                }
            }
        }
    }

    /// Pane tick, trace brightness references, halving of saturating maps and the end of a toast.
    fn step_grade(&mut self) {
        let p3 = std::time::Instant::now();
        self.pane_tick();
        let p4 = std::time::Instant::now();
        self.prof_add(2, p4 - p3);
        let p5 = std::time::Instant::now();
        // brightest pixel per channel: the trace brightness is graded relative to it
        // (follow upwards at once, downwards slowly: no flicker)
        let (full, fullz) = self.grade_refs();
        self.prof_add(3, p5.elapsed());
        // long or infinite persistence: halve the maps before the counts saturate (keeps the density ratios)
        if full {
            self.ph.halve();
            self.grade.vmax.iter_mut().for_each(|v| *v = (*v / 2).max(1));
            self.grade.vmax_cg = (self.grade.vmax_cg / 2).max(1);
        }
        if fullz {
            self.phz.halve();
            self.grade.vmaxz.iter_mut().for_each(|v| *v = (*v / 2).max(1));
            self.grade.vmaxz_cg = (self.grade.vmaxz_cg / 2).max(1);
        }
        if let Some((_, t)) = &self.toast {
            if self.now > *t {
                self.toast = None;
            }
        }
    }

    /// One line of settings for the HDMI workspace: channels, time base, trigger, state, rate.
    pub fn hdmi_header(&self) -> String {
        let m = &self.m;
        let mut parts: Vec<String> = (0..NCH)
            .filter(|&c| m.ch[c].on)
            .map(|c| format!("CH{} {}/div", c + 1, si_short(m.ch[c].volts_per_div() as f64, "V")))
            .collect();
        parts.push(format!("{}/div", si_short(m.time_per_div() as f64, "s")));
        if self.offline.on {
            let (name, sub) = self.ref_card_lines();
            parts.push(if sub == "empty" || sub.ends_with("pts") { name } else { format!("{} {}", name, sub) });
        } else {
            parts.push(match m.trig_line() {
                Some(n) => format!("Trig D{}", n),
                None => format!("Trig {} {}", self.trigger_source_label(), si_short(m.trig_level as f64, "V")),
            });
        }
        parts.push(self.run_caption().0.into());
        parts.push(format!("{:.0} wfm/s", self.counts.wfm_rate));
        parts.join("   \u{b7}   ")
    }

    /// Time of a screen the fast path may spend (ms): what a step of the frame clock leaves (`pacing::period_ms`: 33.3 ms
    /// on the timer, 30.8 ms on the flip clock of a 97.4 Hz panel) after the rest of the step, drawing and showing the
    /// screen, less about 2.3 ms of slack; from 5 ms to the period less about 5.3 ms. A step that ran over its period waited for
    /// the next vblank on the flip clock, a whole step lost (unit 2026-11-25: 23 instead of 32.5 pictures a second at
    /// 1 channel 10 us/div with the budget of the timer).
    pub(super) fn fast_budget(&self) -> f32 {
        Self::fast_budget_of(
            crate::pacing::period_ms(),
            self.times.step - self.fast.t,
            self.times.render + self.times.present,
        )
    }

    /// `fast_budget` for a period of `period` ms, the rest of the step `other` and drawing and showing `show` (ms).
    pub(super) fn fast_budget_of(period: f32, other: f32, show: f32) -> f32 {
        // the timer's numbers (31 ms, at most 28), less what the period is shorter
        let short = (crate::pacing::period_ms_of(None) - period).max(0.0);
        (31.0 - short - other.max(0.0) - show).clamp(5.0, (28.0 - short).max(5.0))
    }

    /// The channels of `rec` into the main picture and, with zoom, into the zoom picture; every point adds `w`.
    /// `detail` is the zoom window read from the capture memory, `zw` the Z input's weights of `rec`: a deskewed
    /// channel is drawn from its own view of the record, without them.
    fn draw_channels(&mut self, rec: &Record, detail: Option<&Record>, zw: Option<&[f32]>, w: u16) {
        let mainv = (self.m.time_per_div(), self.m.delay);
        let zv = (tscales()[self.m.zscale], self.m.zdelay);
        let zoom_model = self.zoom_display_model();
        for c in 0..NCH {
            if !self.m.ch[c].on || rec.ch[c].is_empty() || self.m.z_src == Some(c) {
                continue;
            }
            let shifted = self.deskew_channel_view(rec, c, mainv);
            let main = shifted.as_deref().unwrap_or(rec);
            let main_zw = if shifted.is_some() { None } else { zw };
            let t0 = main.t0 - self.m.deskew_ch[c];
            self.ph.draw_ex(c, &self.m, mainv, t0, main.dt, &main.ch[c], w, main_zw, main.pairs);
            if self.m.zoom {
                let shifted = self.deskew_channel_view(rec, c, zv);
                let z = shifted.as_deref().or(detail).unwrap_or(rec);
                let z_zw = if shifted.is_some() || detail.is_some() { None } else { zw };
                self.phz.draw_ex(c, &zoom_model, zv, z.t0 - self.m.deskew_ch[c], z.dt, &z.ch[c], w, z_zw, z.pairs);
            }
        }
    }

    /// STOP on the hardware: the thread acquires nothing and reads the stored record again for every view (time base,
    /// delay), as much of it as the view shows: zoomed out the whole record, zoomed in every sample of the part on
    /// screen. The trigger stays where the last record had it (software trigger included).
    fn stop_replay(&mut self) {
        let ok = self.src.is_hw()
            && board().slow_mode(&self.m) == crate::board::Slow::Off
            && !self.m.la_on()
            && self.m.segments == 0
            && self.history.pos.is_none()
            && self.last[0].as_ref().is_some_and(|r| r.raw.is_some());
        if !ok {
            self.src.hw_stop(None);
            self.stop.ti_off = None;
            (self.stop.raw, self.stop.pic) = (None, None);
            return;
        }
        // the software trigger of the record shown at the stop, as a time from the hardware trigger point
        if self.stop.ti_off.is_none() {
            // and that record itself when it is of samples: measured while the views come as pairs
            self.stop.raw = self.last[0].clone();
            self.stop.pic = None;
            self.stop.ti_off = self.last[0].as_ref().and_then(|r| r.raw.as_ref()).map(|raw| {
                let f = &raw.frame;
                let ti = raw.i0 as f64 - raw.t0 / f.dt;
                (ti - f.fixed_ti.unwrap_or(f.pre as f64)) * f.dt
            });
        }
        let view = (self.m.time_per_div() as f64, self.m.delay as f64);
        // the raw record of the STOP holds the whole acquisition: it stays the record shown, measured and read out,
        // drawn for every view from its own samples. Read again by the thread, the view was a record of its own (another
        // length and origin) that replaced it some 90 ms after the STOP, between two queries of a client (#24)
        let covered = self.stop.raw.as_ref().filter(|r| raw_whole(r));
        if let Some(rec) = covered.and_then(|r| self.captured_record_view(r, (view.0 as f32, view.1 as f32))) {
            // nothing to read: the thread stays held (and drops a view asked for before)
            self.src.hw_stop(None);
            if self.last[0]
                .as_ref()
                .and_then(|r| r.raw.as_ref())
                .map(|r| (std::sync::Arc::as_ptr(&r.frame), r.i0, r.i1))
                != rec.raw.as_ref().map(|r| (std::sync::Arc::as_ptr(&r.frame), r.i0, r.i1))
            {
                (self.last[0], self.stop.pic) = (Some(rec.as_ref().clone()), None);
                self.measure_last();
            }
            return;
        }
        let Some(mut f) = self.src.hw_stop(Some(view)) else { return };
        if let (Some(t), Some(off)) = (f.fixed_ti, self.stop.ti_off) {
            f.fixed_ti = Some(t + off / f.dt);
        }
        let (f, window) = (std::sync::Arc::new(f), view.0 * HDIV as f64);
        let t_first = view.1 - window / 2.0;
        // the view is of the held acquisition: read as it was taken (`Taken::of` the record of the STOP, as the views
        // of a whole record, `captured_record_view`), not by the mode now. A Peak capture keeps its pairs after a
        // switch to Normal in STOP, a Normal one gets none in Peak, an Average one keeps its point samples; an envelope
        // read keeps its pairs (`avg_points`). An acquisition at the full rate (`Frame::full_rate` of the record of the
        // STOP, not the channel set now) holds plain samples, also where its envelope record counted as Peak
        // (`frame_peak`). An envelope record of the STOP does not say whether it was taken in Average: there the mode
        // now decides the points, as before. Roll and scan do not come here (`ok`)
        let found = crate::wave::trigger_point(&f, &self.m, 3600, window, t_first);
        let now = crate::wave::Taken::now(&f, &self.m, found.is_some());
        let taken = match self.stop.raw.as_ref().or(self.last[0].as_ref()) {
            Some(c) => crate::wave::Taken {
                peak: c.peak && c.raw.as_ref().is_none_or(|r| !r.frame.full_rate),
                points: if !c.peak && c.raw.as_ref().is_some_and(|r| r.frame.envelope) {
                    now.points
                } else {
                    c.point_sampled && !f.envelope && !f.hw_avg
                },
                ..now
            },
            None => now,
        };
        let ti = found.unwrap_or(f.pre as f64);
        let rec = crate::wave::resample_record(&f, &self.m, 3600, window, t_first, ti, taken);
        // a view read as min/max pairs (zoomed out on a record above `LIVE_READ`: the whole record compressed) after a
        // STOP on a raw record (the final frame of a deep record): the pairs are drawn, the raw record stays the one
        // measured and read out; pairs hold no Mean, RMS or Std dev (A3 of the 2026-11-16 review). A view read raw (far
        // zoomed in) is the record shown and measured, as before
        match self.stop.raw.as_ref().filter(|_| rec.raw.as_ref().is_some_and(|r| r.frame.envelope)) {
            Some(raw) => (self.last[0], self.stop.pic) = (Some(raw.clone()), Some(rec)),
            None => (self.last[0], self.stop.pic) = (Some(rec), None),
        }
        // the record counted when it came in RUN: its values for the view, not a new one for the statistics, the trend
        // and the catalog (as `refresh_stopped_measurements`)
        self.measure_last();
    }

    /// STOP: the pair record to draw for the view (`Stop::pic`) while the raw record of the stop is the record shown.
    pub(super) fn stop_picture(&self) -> Option<&Record> {
        let frame = |r: Option<&Record>| r.and_then(|r| r.raw.as_ref()).map(|r| std::sync::Arc::as_ptr(&r.frame));
        let same = frame(self.last[0].as_ref()).is_some_and(|f| Some(f) == frame(self.stop.raw.as_ref()));
        self.stop.pic.as_ref().filter(|_| same)
    }

    /// The model the fast path draws a frame into the zoom picture with: the zoom's time base and delay as the main
    /// ones, and the zoom picture's vertical view (`zoom_display_model`), as the record path draws it (`draw_channels`).
    pub(super) fn zoom_draw_model(&self) -> Model {
        let mut z = self.zoom_display_model();
        (z.tscale, z.tfine, z.delay, z.zoom) = (self.m.zscale, 1.0, self.m.zdelay, false);
        z
    }

    /// The fast display path applies: hardware frames with a plain edge trigger and nothing that needs every record
    /// as a full record (averaging, a software mask test, zones, segments, XY or Z input). Channel coupling and
    /// bandwidth are already applied by the hardware, so they need no software conditioning here.
    /// Peak detect and High res frames are drawn from their screen records there (`wave::drawn_as_record`), on the
    /// deposit workers, instead of one by one in the frame loop (#582). With the zoom on, every frame is drawn into the
    /// zoom picture too (`zoom_draw_model`). Neither with a deskewed channel, whose record the record path shifts
    /// (`deskew_channel_view`). The software Average folds the frames into its average there and draws the newest
    /// (`step_average_frames`); the FPGA's average stays on the record path.
    pub(super) fn fast_ok(&self) -> bool {
        let m = &self.m;
        let deskewed = (0..NCH).any(|c| m.ch[c].on && m.deskew_ch[c] != 0.0);
        matches!(self.src, Source::Hw { .. })
            && m.trig_type == TrigType::Edge
            && (m.acq == AcqMode::Normal
                || (matches!(m.acq, AcqMode::Peak | AcqMode::HiRes) && !deskewed)
                || (m.acq == AcqMode::Average && !board().avg_hw(m)))
            && (!m.zoom || !deskewed)
            && m.trig_mode != TrigMode::Single
            && m.segments == 0
            && (!m.mask_on || self.mask_hw_active())
            && !self.xy
            && m.z_src.is_none()
            && (!m.zones.iter().any(|z| z.usable()) || self.zone_hw_active())
            && board().slow_mode(m) == crate::board::Slow::Off
    }

    /// The queued frames the screen draws or folds itself: those the deposit workers draw with their batch
    /// (`Frame::drawn`) leave the vector in place and only count in `take.tapped`.
    fn own_frames(take: &mut StepTake, mut frames: Vec<crate::board::Frame>) -> Vec<crate::board::Frame> {
        let n = frames.len();
        frames.retain(|f| !f.drawn);
        take.tapped += n - frames.len();
        frames
    }

    /// The fast path for the queued frames (every one but the newest): placed on several cores (trigger, columns or
    /// screen record, statistics of each frame), then the maps filled in bands, channel by band on several cores.
    /// `helpers`: threads beside the frame loop's (`fast_helpers`). Returns the frames that counted as triggered.
    pub(super) fn fast_draw_all(&mut self, frames: Vec<crate::board::Frame>, helpers: usize) -> usize {
        let frames: Vec<std::sync::Arc<crate::board::Frame>> = frames.into_iter().map(std::sync::Arc::new).collect();
        let (w, h) = (self.ph.w, self.ph.h);
        let m = &self.m;
        // the statistics of every frame for the voltage measurements, once the measurements of the record have set
        // up their rows
        let rows_ready = self.results.rows.len() == m.meas.len() + m.meas2.len();
        let fold: [bool; NCH] = std::array::from_fn(|c| {
            rows_ready
                && m.ch[c].on
                && m.meas.iter().any(|&(k, mc)| mc == WaveId::Ch(c) && crate::fastdraw::Fold::covers(k))
        });
        let t0 = std::time::Instant::now();
        let placed = crate::fastdraw::par_map(helpers, &frames, |f| fast_plan(m, w, h, f, fold));
        let t1 = std::time::Instant::now();
        let mut trig = 0;
        for (p, f) in placed.iter().zip(&frames) {
            trig += p.triggered as usize;
            if let FastPlan::Raw { class: Some(k), off, .. } = p.plan {
                self.fast.edges[k] += 1;
                if k == 2 {
                    self.fast.off = (self.fast.off.0 + off, self.fast.off.1.max(off));
                }
            }
            // as the deposit workers (`framestats::fold_frame`): nothing of live-compression pairs (the raw newest
            // frame of the batch counts), of other min/max pairs only what pairs give (Max, Min, Pk-pk)
            if rows_ready && !crate::compress::live(f) {
                for (i, &(k, src)) in self.m.meas.iter().enumerate() {
                    let Some(c) = src.ch() else { continue };
                    if f.envelope && crate::framestats::needs_samples(k) {
                        continue;
                    }
                    if let Some(v) = p.fold[c].and_then(|f| f.get(k)).filter(|v| v.is_finite()) {
                        self.results.rows[i].add(v);
                    }
                }
            }
        }
        // the maps: each channel's frames collected (`fast_deposit_t`: lines as differences, dots as pixels), in bands
        // of columns so one channel alone also spreads over the cores, then added to the map once
        let m = &self.m;
        let on: Vec<usize> = (0..NCH).filter(|&c| m.ch[c].on).collect();
        for &c in &on {
            if self.fast.acc[c].len() != w * (h + 1) {
                self.fast.acc[c] = vec![0; w * (h + 1)];
            }
        }
        let bands = if frames.len() < 2 || on.is_empty() { 1 } else { (helpers + 1).div_ceil(on.len()) };
        let band_cols = w.div_ceil(bands).max(1);
        // the frames collected as differences, folded before they could wrap; or, with a dense frame of dots in the
        // call, as saturating pixels in one go
        let groups = diff_groups(&placed);
        let pixels = groups.is_none();
        let groups = groups.unwrap_or_else(|| std::iter::once(0..placed.len()).collect());
        let mut t_fold = std::time::Duration::ZERO;
        for group in groups {
            let (frames, placed) = (&frames[group.clone()], &placed[group]);
            let mut jobs: Vec<(usize, usize, &mut [u16])> = Vec::new();
            for (c, acc) in self.fast.acc.iter_mut().enumerate() {
                if on.contains(&c) {
                    jobs.extend(
                        acc.chunks_mut(band_cols * (h + 1)).enumerate().map(|(b, band)| (c, b * band_cols, band)),
                    );
                }
            }
            crate::fastdraw::par_each(helpers, jobs, |(c, c_lo, band)| {
                for (f, p) in frames.iter().zip(placed) {
                    fast_deposit_t(m, (w, h), c, (&mut *band, c_lo), f, &p.plan, pixels);
                }
            });
            // the rows the frames touched, per channel: only those are added (a trace covers a part of the height)
            let rows: [(usize, usize); NCH] = std::array::from_fn(|c| {
                placed.iter().fold((usize::MAX, 0), |(a, b), p| {
                    let (x, y) = match &p.plan {
                        FastPlan::Raw { drawn: false, .. } => (usize::MAX, 0),
                        FastPlan::Raw { spans, .. } => spans[c].as_ref().map_or((0, h), crate::fastdraw::span_rows),
                        // a screen record: its points' rows (a segment between two points stays between them)
                        FastPlan::Rec(rec) => rec_rows(m, h, c, &rec.ch[c]),
                    };
                    (a.min(x), b.max(y))
                })
            });
            let t2 = std::time::Instant::now();
            let pairs: Vec<(usize, &mut Vec<u16>, &mut Vec<u16>)> = self
                .ph
                .map
                .iter_mut()
                .zip(self.fast.acc.iter_mut())
                .enumerate()
                .filter(|(c, _)| on.contains(c))
                .map(|(c, (a, b))| (c, a, b))
                .collect();
            crate::fastdraw::par_each(helpers, pairs, |(c, map, acc)| {
                let fold = if pixels { crate::fastdraw::fold_dots_t } else { crate::fastdraw::fold_t };
                fold(map, acc, w, h, band_cols, rows[c].0..rows[c].1)
            });
            t_fold += t2.elapsed();
        }
        let (a, b) = ((t1 - t0).as_secs_f32() * 1e3, t1.elapsed().as_secs_f32() * 1e3);
        self.fast.t_ab.0 += 0.05 * (a - self.fast.t_ab.0);
        self.fast.t_ab.1 += 0.05 * (b - self.fast.t_ab.1);
        self.fast.t_fold += 0.05 * (t_fold.as_secs_f32() * 1e3 - self.fast.t_fold);
        self.fast.n += 0.05 * (frames.len() as f32 - self.fast.n);
        trig
    }
}

/// The frames that fit into the fast path's next screen after drawing `n` frames in `ms` with `budget` ms
/// (`FastPath::take`).
pub(super) fn fast_take_next(take: f32, n: usize, ms: f32, budget: f32) -> f32 {
    let est = n as f32 * budget / ms;
    let limited = n >= (take as usize).clamp(4, crate::board::QUEUE_MAX);
    if ms > budget || (limited && est > take) {
        (take + 0.5 * (est - take)).clamp(4.0, crate::board::QUEUE_MAX as f32)
    } else {
        take
    }
}

/// What the fast display path does with one frame (`fast_plan`).
pub enum FastPlan {
    /// sparse views (fewer than 2 samples a column), envelopes, roll and scan: a screen record, drawn as a trace
    /// (made here, so the interpolation is spread over the frames, not the channels)
    Rec(crate::wave::Record),
    /// dense views: the raw samples with the trigger at sample `ti`; `class`: the `FastPath::edges` index (None: the
    /// source is an LA line), `off`: how far the edge was from the hardware point (class 2); per channel the columns'
    /// spans (None: dots, drawn sample by sample); `drawn` false: triggered on the other slope (#581), counted, not drawn
    Raw { ti: f64, class: Option<usize>, off: f64, spans: [Option<crate::fastdraw::Spans>; NCH], drawn: bool },
}

/// One frame placed by `fast_plan`: how to draw it, whether it counts as triggered (false if its trigger edge was not
/// found near the hardware trigger point), and per channel the voltage values of the statistics (where wanted).
pub struct FastFrame {
    pub plan: FastPlan,
    pub triggered: bool,
    pub fold: [Option<crate::fastdraw::Fold>; NCH],
    /// at most how many spans or dots of `FAST_WEIGHT` the frame puts on one column of a channel that is on (`Ui::
    /// fast_draw_all` folds the differences before their sum could wrap); None: no bound, the dots of a dense frame,
    /// which are collected as saturating pixels
    pub per_column: Option<usize>,
}

/// Helper threads of the fast path (`Ui::fast_draw_all`): none while the deposit workers have batches to draw, where
/// they keep the small cores busy: a helper there waited for a core, and the frame loop for the helper (issue #186);
/// the queue then holds only the newest frame of each batch, one or two a screen. Without batches to draw (batches of
/// one frame, at slow time bases) every frame comes through the queue, and the helpers draw them: the frame loop
/// alone took fewer of them a screen and left the others out (unit 2026-11-18).
pub(super) fn fast_helpers() -> usize {
    if crate::drawpipe::pipe().is_some_and(|p| p.busy()) {
        0
    } else {
        crate::fastdraw::helpers()
    }
}

/// Where channel `c` of a dense frame lands on the `w` x `h` map with the trigger at sample `ti`.
fn raw_map(m: &Model, w: usize, h: usize, c: usize, f: &crate::board::Frame, ti: f64) -> crate::fastdraw::Map {
    let x_per_sample = f.dt / m.time_per_div() as f64 * w as f64 / HDIV as f64;
    crate::drawpipe::screen_map(m, w, h, c, x_per_sample, ti)
}

/// One frame of the fast path placed on the screen (`w` x `h` map): the trigger, the columns of a dense frame or the
/// screen record of a sparse one, and the statistics of the channels in `fold`. Touches nothing but the frame, so the
/// frames of a batch are placed on several cores; this is where most of the work is.
pub fn fast_plan(
    m: &Model,
    w: usize,
    h: usize,
    f: &std::sync::Arc<crate::board::Frame>,
    fold: [bool; NCH],
) -> FastFrame {
    let tdiv = m.time_per_div() as f64;
    let window = tdiv * HDIV as f64;
    let t_first = m.delay as f64 - window / 2.0;
    let x_per_sample = f.dt / tdiv * w as f64 / HDIV as f64;
    if x_per_sample > 0.5 || f.envelope || f.roll || f.scan || crate::wave::drawn_as_record(f, m) {
        // the record's 3600 points: fewer thin out the picture of a fast signal (at 8 samples a period, two points a
        // column lit a fifth fewer pixels than 3600, and those a sixth fewer than a nearly continuous curve)
        let rec = crate::wave::to_record(f, m, FAST_POINTS, window, t_first);
        // the statistics on the screen record, as the measurements of a sparse record; none of a frame drawn as its
        // record, as on the workers (`framestats::fold_frame`): its measurements come from the record path
        let counts = !crate::wave::drawn_as_record(f, m);
        let fold =
            std::array::from_fn(|c| (counts && fold[c] && m.ch[c].on).then(|| crate::fastdraw::Fold::of(&rec.ch[c])));
        let triggered = rec.triggered;
        let per_column = Some(record_per_column(w));
        return FastFrame { plan: FastPlan::Rec(rec), triggered, fold, per_column };
    }
    let src = &f.ch[m.trig_src];
    let col = (1.0 / x_per_sample).floor().clamp(1.0, 256.0) as usize;
    // the full search of `fastdraw::edge_smooth` (the workers take `oos_dsp::edges::near::edge_smooth_near`)
    let t = crate::drawpipe::refine_edge(m, f, col, |s| crate::fastdraw::edge_smooth(src, f.pre, s, |_| true));
    let (class, off) = t.class.map_or((None, 0.0), |(k, d)| (Some(k), d));
    // triggered on the other slope (#581): nothing drawn, as on the workers (`drawpipe::dense`); its edge class is
    // counted all the same
    if t.wrong {
        let spans = std::array::from_fn(|_| None);
        let plan = FastPlan::Raw { ti: t.ti, class, off, spans, drawn: false };
        return FastFrame { plan, triggered: false, fold: [None; NCH], per_column: Some(0) };
    }
    let ti = t.ti;
    let used = |c: usize| m.ch[c].on && !f.ch[c].is_empty();
    let spans = std::array::from_fn(|c| {
        (used(c) && !m.dots.yt()).then(|| crate::fastdraw::spans(w, h, &f.ch[c], &raw_map(m, w, h, c, f, ti)))
    });
    // the statistics on the samples of the screen window, as the measurements of a dense record
    let fold = std::array::from_fn(|c| {
        (fold[c] && used(c)).then(|| {
            let v = &f.ch[c];
            let i0 = ((ti + t_first / f.dt).floor().max(0.0) as usize).min(v.len());
            let i1 = ((ti + (t_first + window) / f.dt).ceil().max(0.0) as usize).min(v.len());
            crate::fastdraw::Fold::of(&v[i0..i1.max(i0)])
        })
    });
    // lines: one span a column (`fastdraw::spans`); dots: every sample of a column, without a bound
    let per_column = (!m.dots.yt()).then_some(1);
    FastFrame { plan: FastPlan::Raw { ti, class, off, spans, drawn: true }, triggered: t.triggered, fold, per_column }
}

/// At most how many spans or dots a screen record of `FAST_POINTS` points puts on one column of a channel in a `w`
/// columns wide picture (`wave::trace_columns`), without looking at its points. The points are `w / FAST_POINTS`
/// columns apart (the record spans the screen), so a column holds at most `FAST_POINTS / w + 1` of them. Dots: one
/// for each of those points, or for each min/max pair with a point there. Lines: one span for each run of finite points
/// that reaches the column (`oos_dsp::lines`, `wave::trace_points`: a point that is not finite ends the line, and the
/// columns of the points rise), each with a point there. That is the most found; the other two are reserve, for the
/// rounding of the columns and for a pair or run that crosses a column without a point in it (only in a picture wider
/// than `FAST_POINTS`). 6 at a width of 970.
fn record_per_column(w: usize) -> usize {
    FAST_POINTS / w.max(1) + 3
}

/// The rows (first, last + 1) the points `v` of channel `c` of a screen record fall on, within a map `h` high.
fn rec_rows(m: &Model, h: usize, c: usize, v: &[f32]) -> (usize, usize) {
    let ch = &m.ch[c];
    let (vpd, ppd_y) = (ch.volts_per_div(), h as f32 / VDIV);
    let (lo, hi) =
        v.iter().filter(|x| x.is_finite()).fold((f32::INFINITY, f32::NEG_INFINITY), |(a, b), &x| (a.min(x), b.max(x)));
    if lo > hi {
        return (usize::MAX, 0);
    }
    let y = |val: f32| h as f32 / 2.0 - (val + ch.offset) / vpd * ppd_y;
    // rounded as `wave::trace_columns`, one row of slack each side
    let (a, b) = (y(hi).round() - 1.0, y(lo).round() + 1.0);
    (a.max(0.0) as usize, (b.max(-1.0) + 1.0).min(h as f32) as usize)
}

/// The points of a sparse frame's screen record in the fast path (`fast_plan`).
const FAST_POINTS: usize = 3600;

/// A full queue of screen records in a picture as wide as the screen's (970 columns) is one group of differences
/// (`diff_groups`, `record_per_column`).
const _: () = assert!(crate::board::QUEUE_MAX * (FAST_POINTS / 970 + 3) * FAST_WEIGHT as usize <= u16::MAX as usize);

/// The frames of a call (`Ui::fast_draw_all`) in groups whose spans and dots fit the wrapping `u16` differences: a
/// group's spans of weight `FAST_WEIGHT` (`FastFrame::per_column`) on one column, so on one pixel, sum to at most
/// 65,535, and its fold is exact. A full queue of hardware frames (`QUEUE_MAX`) is one group. None when a frame has
/// no bound (dense dots) or does not fit a group of its own (a record in a picture one column wide): the call
/// collects saturating pixels then.
pub(super) fn diff_groups(placed: &[FastFrame]) -> Option<Vec<std::ops::Range<usize>>> {
    let mut groups = Vec::new();
    let (mut start, mut sum) = (0, 0usize);
    for (i, p) in placed.iter().enumerate() {
        let add = p.per_column?.checked_mul(FAST_WEIGHT as usize).filter(|&a| a <= u16::MAX as usize)?;
        if sum > 0 && sum + add > u16::MAX as usize {
            groups.push(start..i);
            (start, sum) = (i, 0);
        }
        sum += add;
    }
    groups.push(start..placed.len());
    Some(groups)
}

/// Channel `c` of a placed frame into a band of its collected differences (`fastdraw::diff_span`) or, with `pixels`,
/// of its collected saturating pixels (`oos_dsp::columns::dot_span`; the dots of a dense frame, `diff_groups`): the
/// columns `c_lo ..` of a map `w` x `h`, `h + 1` rows of them.
pub fn fast_deposit_t(
    m: &Model,
    (w, h): (usize, usize),
    c: usize,
    (band, c_lo): (&mut [u16], usize),
    f: &crate::board::Frame,
    p: &FastPlan,
    pixels: bool,
) {
    if !m.ch[c].on {
        return;
    }
    match p {
        FastPlan::Rec(rec) => {
            if !rec.ch[c].is_empty() {
                let bw = band.len() / (h + 1);
                let c_hi = (c_lo + bw) as i32;
                let trace = crate::wave::Trace::record(c, m, rec);
                let put = if pixels { oos_dsp::columns::dot_span } else { crate::fastdraw::diff_span };
                crate::wave::trace_columns(w, h, &trace, (c_lo as i32, c_hi), |cx, r0, r1, wt| {
                    put(band, bw, cx as usize - c_lo, r0 as usize, r1 as usize, wt);
                });
            }
        }
        FastPlan::Raw { drawn: false, .. } => {}
        FastPlan::Raw { ti, spans, .. } => match &spans[c] {
            Some(s) => crate::fastdraw::add_spans_t(band, h, c_lo, s, FAST_WEIGHT, pixels),
            None if !f.ch[c].is_empty() => {
                crate::fastdraw::deposit_dots_t(band, h, c_lo, &f.ch[c], &raw_map(m, w, h, c, f, *ti), FAST_WEIGHT)
            }
            None => {}
        },
    }
}

/// Records a row of a record the deposit workers drew is remembered for (`Tally`): more than the steps between the
/// copy of a record and the merge of its batch, or the background measurement of it.
const TALLY: usize = 32;

/// Of the newest records the deposit workers draw with their batches (ADR 0098), the rows each counted in: the screen
/// measures the copy, the workers the record in its batch, and a row counts the record once, from whichever comes
/// first (the copy, inline; the workers, when the measurement comes in the background); a row the workers do not
/// measure (too few samples in the window, a row added after the view) counts from the copy. And the workers'
/// statistics merged while the rows do not exist yet (`Ui::fold_merged`). Both start over with the statistics.
#[derive(Default)]
pub(super) struct Tally {
    /// per record (`Frame::seq`), the rows (measurement, channel) it counted in; the last `TALLY` records
    counted: std::collections::VecDeque<(u64, Vec<(Meas, usize)>)>,
    pub waiting: crate::framestats::Folds,
}

impl Tally {
    /// Whether row `key` of record `seq` is not in the statistics yet; from now on it is.
    fn first(&mut self, seq: u64, key: (Meas, usize)) -> bool {
        let i = match self.counted.iter().position(|e| e.0 == seq) {
            Some(i) => i,
            None => {
                if self.counted.len() == TALLY {
                    self.counted.pop_front();
                }
                self.counted.push_back((seq, Vec::new()));
                self.counted.len() - 1
            }
        };
        let keys = &mut self.counted[i].1;
        let new = !keys.contains(&key);
        if new {
            keys.push(key);
        }
        new
    }

    /// The statistics start over (`Ui::clear_measurement_statistics`).
    pub(super) fn clear(&mut self) {
        self.counted.clear();
        self.waiting.clear();
    }
}

/// Channel `c` of a placed frame into that channel's whole map `map` (`w` x `h`): one frame after the other straight
/// into the row-major map, the tests' reference for the fast path's drawing.
#[cfg(test)]
pub fn fast_deposit(m: &Model, w: usize, h: usize, c: usize, map: &mut [u16], f: &crate::board::Frame, p: &FastPlan) {
    if !m.ch[c].on {
        return;
    }
    match p {
        FastPlan::Rec(rec) => {
            if !rec.ch[c].is_empty() {
                crate::wave::draw_trace(map, w, h, 0, &crate::wave::Trace::record(c, m, rec));
            }
        }
        FastPlan::Raw { drawn: false, .. } => {}
        FastPlan::Raw { ti, spans, .. } => match &spans[c] {
            Some(s) => crate::fastdraw::add_spans(map, w, 0, s, 24),
            None if !f.ch[c].is_empty() => {
                crate::fastdraw::deposit_dots_band(map, w, 0, h, &f.ch[c], &raw_map(m, w, h, c, f, *ti), 24)
            }
            None => {}
        },
    }
}

#[cfg(test)]
mod polls_tests {
    use super::{POLLED_ELSEWHERE, POLLS};

    /// Every `fn *_poll(&mut self, ...)` of the screen is in `POLLS` or in `POLLED_ELSEWHERE`, and both name only
    /// polls that exist, each once (ADR 0061).
    #[test]
    fn every_poll_is_in_polls() {
        fn walk(dir: &std::path::Path, out: &mut Vec<String>) {
            for e in std::fs::read_dir(dir).expect("ui/src/ui").flatten() {
                let p = e.path();
                if p.is_dir() {
                    walk(&p, out);
                } else if p.extension().is_some_and(|x| x == "rs") {
                    let text = std::fs::read_to_string(&p).unwrap_or_default();
                    for part in text.split("fn ").skip(1) {
                        if let Some(name) = part.find("(&mut self").map(|k| &part[..k]) {
                            if name.ends_with("_poll") && name.bytes().all(|c| c.is_ascii_lowercase() || c == b'_') {
                                out.push(name.to_string());
                            }
                        }
                    }
                }
            }
        }
        let mut found = Vec::new();
        walk(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/ui"), &mut found);
        found.sort();
        found.dedup();
        let listed: Vec<&str> = POLLS.iter().map(|p| p.0).chain(POLLED_ELSEWHERE.iter().map(|p| p.0)).collect();
        let missing: Vec<&String> = found.iter().filter(|f| !listed.contains(&f.as_str())).collect();
        assert!(missing.is_empty(), "polls in neither POLLS nor POLLED_ELSEWHERE: {:?}", missing);
        let stale: Vec<&&str> = listed.iter().filter(|l| !found.iter().any(|f| f == *l)).collect();
        assert!(stale.is_empty(), "listed but not found: {:?}", stale);
        let mut once = listed.clone();
        once.sort();
        once.dedup();
        assert_eq!(once.len(), listed.len(), "a poll is listed twice");
    }
}

#[cfg(test)]
mod rate_tests {
    use super::*;

    // Break it catches (#1185): with every channel and the logic analyser off the screen skips its acquisition step,
    // and the status of the last frame (TRIG'D) stood in RUN for good; it waits, and STOP still says STOP
    #[test]
    fn with_nothing_on_the_status_waits_in_run() {
        let mut ui = Ui::new(Source::Hw { shared: Default::default(), seen: 0 });
        (ui.m.run, ui.m.trig_mode, ui.m.status) = (RunState::Run, TrigMode::Normal, TrigStatus::Triggered);
        ui.step(0.02);
        assert_eq!(ui.m.status, TrigStatus::Triggered, "a channel on: the status stands until the wait is over");
        for c in 0..NCH {
            ui.m.ch[c].on = false;
        }
        ui.step(0.02);
        assert_eq!(ui.m.status, TrigStatus::Wait);
        ui.m.run = RunState::Stop;
        ui.step(0.02);
        assert_eq!(ui.m.status, TrigStatus::Stop);
    }

    #[test]
    fn force_on_non_hardware_sources_keeps_natural_interval() {
        let sources = [
            Source::Demo { t: 0.0 },
            Source::Live {
                shared: Default::default(),
                seen: 0,
                words: Vec::new(),
                xinc: 1e-9,
                yinc: 1.0,
                yorg: 0.0,
                yref: 0.0,
            },
        ];
        for src in sources {
            let mut ui = Ui::new(src);
            ui.seen.rec_iv = 0.1;
            ui.seen.rec_t = 1.0;
            ui.now = 2.0;
            ui.force_trigger();
            assert!(!ui.seen.forced);
            let take = StepTake {
                got: 1,
                reread: 0,
                folded: 0,
                folded_reread: 0,
                ta: 0.0,
                td: 0.0,
                renew: Renew::Keep,
                deep_raw: false,
                raw_rec: None,
                live_pairs: false,
                late: false,
                latency: None,
                target: None,
                tapped: 0,
                stood_in: 0,
            };
            ui.step_rates(&take, 0.02, 1.0);
            assert!((ui.seen.rec_iv - 0.37).abs() < 1e-12);
        }
    }

    #[test]
    fn only_a_drawn_new_frame_makes_a_step_new() {
        let take = |got, reread, folded, folded_reread, late| StepTake {
            got,
            reread,
            folded,
            folded_reread,
            ta: 0.0,
            td: 0.0,
            renew: Renew::Keep,
            deep_raw: false,
            raw_rec: None,
            live_pairs: false,
            late,
            latency: None,
            target: None,
            tapped: 0,
            stood_in: 0,
        };
        // a drawn new frame; one read again only; nothing
        assert_eq!(take(1, 0, 0, 0, false).picture(), (true, false));
        assert_eq!(take(1, 1, 0, 0, false).picture(), (false, false));
        assert_eq!(take(0, 0, 0, 0, true).picture(), (false, true));
        // Average: frames only folded wait for the next record (late); with the newest record drawn the step is new
        assert_eq!(take(5, 0, 5, 0, false).picture(), (false, true));
        assert_eq!(take(6, 0, 5, 0, false).picture(), (true, false));
        // a re-read frame folded is neither new nor waiting; one drawn next to it does not make it new either
        assert_eq!(take(1, 1, 1, 1, false).picture(), (false, false));
        assert_eq!(take(2, 2, 1, 1, false).picture(), (false, false));
        assert_eq!(take(3, 1, 1, 1, false).picture(), (true, false));
        // a record that stood in for its batch, still drawn by the workers: new, and their batch still late
        assert_eq!(StepTake { tapped: 1, stood_in: 1, ..take(0, 0, 0, 0, true) }.picture(), (true, true));
    }

    // Break it catches (unit 2026-12-08): the stand-in drawn with several maps (four channels at 1 us/div lost a quarter
    // of their records a second to it), or left out with one channel (late steps of up to 17 % in the gate views), or
    // drawn on a step that merged or drew already, without workers still drawing, under a longer persistence or
    // without frames to draw.
    #[test]
    fn a_record_stands_in_for_its_batch_only_on_a_picture_of_one_map() {
        let take = |late, renew| StepTake {
            got: 0,
            reread: 0,
            folded: 0,
            folded_reread: 0,
            ta: 0.0,
            td: 0.0,
            renew,
            deep_raw: false,
            raw_rec: None,
            live_pairs: false,
            late,
            latency: None,
            target: None,
            tapped: 0,
            stood_in: 0,
        };
        let late = take(true, Renew::Clear);
        assert!(late.stands_in(true, true, 1), "one channel: the stand-in");
        for maps in [2, 3, 4, 8] {
            assert!(!late.stands_in(true, true, maps), "{} maps: the picture held", maps);
        }
        assert!(!take(false, Renew::Clear).stands_in(true, true, 1), "the workers hold no batch");
        assert!(!take(true, Renew::Keep).stands_in(true, true, 1), "the step merged or drew already");
        assert!(!take(true, Renew::Decay(0.5)).stands_in(true, true, 1), "a timed persistence");
        assert!(!late.stands_in(false, true, 1), "not the minimum persistence");
        assert!(!late.stands_in(true, false, 1), "no frame to draw (the Average, off the fast path)");
    }

    #[test]
    fn forced_record_preserves_interval_and_wait_deadline() {
        let mut ui = Ui::new(Source::Hw { shared: Default::default(), seen: 0 });
        ui.m.trig_mode = TrigMode::Normal;
        ui.m.run = RunState::Run;
        ui.seen.rec_iv = 0.1;
        ui.seen.rec_t = 1.0;
        ui.now = 10.0;
        ui.force_trigger();
        let mut take = StepTake {
            got: 0,
            reread: 0,
            folded: 0,
            folded_reread: 0,
            ta: 0.0,
            td: 0.0,
            renew: Renew::Keep,
            deep_raw: false,
            raw_rec: None,
            live_pairs: false,
            late: false,
            latency: None,
            target: None,
            tapped: 0,
            stood_in: 0,
        };
        // Empty polls between the request and the capture must retain the exclusion.
        ui.step_rates(&take, 0.02, 1.0);
        take.got = 1;
        ui.step_rates(&take, 0.02, 1.0);
        assert_eq!(ui.seen.rec_iv, 0.1);
        assert_eq!(ui.seen.rec_t, 10.0);
        assert_eq!(ui.counts.wfm_total, 1);
        ui.now = 10.6;
        take.got = 0;
        ui.step_rates(&take, 0.02, 1.0);
        assert_eq!(ui.m.status, TrigStatus::Wait);
        // The next natural interval counts normally, including the existing timeout clamp.
        ui.now = 10.8;
        take.got = 1;
        ui.step_rates(&take, 0.02, 1.0);
        assert!((ui.seen.rec_iv - 0.31).abs() < 1e-12);
        ui.now = 20.0;
        ui.step_rates(&take, 0.02, 1.0);
        assert!((ui.seen.rec_iv - 0.817).abs() < 1e-12);
    }

    // Break it catches (draw-pipeline plan, step 2a): the frame loop drawing or counting a record the deposit workers
    // draw with its batch (`Frame::drawn`), queued behind others or as the newest, or not keeping it as the record for
    // its other readers; the picture held cleared or aged for it before the workers' merge brings it (minimum
    // persistence: a blank step); a record of its own not drawn after it. Without workers (`keep_out`): no merge comes.
    #[test]
    fn a_record_the_workers_draw_is_kept_for_its_readers_and_not_drawn_again() {
        let _out = crate::drawpipe::keep_out();
        let shared: crate::board::HwShared = Default::default();
        let mut ui = Ui::new(Source::Hw { shared: shared.clone(), seen: 0 });
        (ui.m.run, ui.m.trig_level, ui.m.ch[0].offset) = (RunState::Run, 0.0, 0.0);
        ui.step(0.02);
        assert!(ui.fast_ok() && PERSIST[ui.m.persist].1 == 0.0);
        assert_eq!(ui.counts.picture_records, None, "a step without a record adds no records");
        let frame = |ui: &Ui, seq, drawn| crate::board::Frame {
            seq,
            drawn,
            stamp: ui.m.hw_stamp,
            dt: 1e-9,
            pre: 2048,
            ch: [(0..4096).map(|i| ((i as f32 - 2048.0) / 300.0).sin()).collect(), vec![], vec![], vec![]],
            ..Default::default()
        };
        crate::board::lock(&shared).queue.push_back(frame(&ui, 1, false));
        ui.step(0.02);
        let held = ui.ph.map[0].clone();
        assert!(held.iter().any(|&x| x > 0), "a record of its own drawn");
        assert_eq!(ui.counts.picture_records, Some(1), "a new picture under minimum persistence: its one record");
        let records = ui.counts.records;
        let more = [frame(&ui, 2, true), frame(&ui, 3, true)];
        crate::board::lock(&shared).queue.extend(more);
        ui.step(0.02);
        let rec = ui.last[0].as_ref().and_then(|r| r.raw.as_ref()).map(|r| (r.frame.seq, r.frame.drawn));
        assert_eq!((rec, ui.counts.records - records), (Some((3, true)), 1), "the record for its readers");
        assert_eq!((ui.counts.used, ui.counts.wfm_total), (1, 1), "neither drawn nor counted");
        assert!(ui.ph.map[0] == held, "the picture held stays until the workers' merge");
        assert_eq!((ui.counts.picture, ui.counts.picture_records), (Some(crate::stages::Picture::NoBatch), None));
        assert_eq!(ui.m.status, TrigStatus::Triggered);
        crate::board::lock(&shared).queue.push_back(frame(&ui, 4, false));
        ui.step(0.02);
        assert_eq!((ui.counts.used, ui.counts.wfm_total, ui.counts.picture), (2, 2, Some(crate::stages::Picture::New)));
        assert_eq!(ui.counts.picture_records, Some(1));
    }
}
