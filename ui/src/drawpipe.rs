// SPDX-License-Identifier: GPL-2.0-or-later

//! Deposit pipeline (fork, docs/fork/perf-plan.md item 1), the draw path of the hardware (ADR 0059): every acquired
//! frame is used. The acquisition thread decodes only the newest frame of a batch for the UI queue (the record for measurements, layers
//! and the record path) and hands the read-out buffer itself (no copy) with the other frames to the deposit workers,
//! one per little core. The workers claim the frames a few at a time; while the FPGA's ring fills with the next batch
//! the acquisition thread claims single frames too (`help`, from `seq::acquire_batch_idle`). Each frame is
//! decoded into kept vectors and drawn with the fast path (`draw_frame`, one frame at a time; the frame loop draws
//! the same picture of the frames in its queue with `Ui::fast_draw_all`) into the claimer's own maps, with the screen mapping the UI published
//! (`View`); the trigger statistics and the cheap measurements (framestats.rs) are counted with it. A frame drawn from
//! its read-out words goes instead into the batch's one picture in bands of columns, whoever claimed it (`bands`,
//! draw-pipeline plan, step 6), which the barrier puts together into one set. Each claimer
//! stages its maps of a batch in a shared mailbox when it is done with the batch, folded on its own core into what the
//! others staged of it (`stage`); when the batch is whole, its maps are folded into the set for the screen (`publish`,
//! the barrier, draw-pipeline plan, step 3c); once per screen refresh the UI takes that set (`merge`), unless every
//! scan-out buffer is in use (held `OUTPUT_HOLD` steps at most): it swaps the maps in for minimum persistence, else
//! adds those of the channels on. A step that does not merge (another mode, a record session, STOP) leaves the set
//! out (`discard`), or commits it at the STOP (`commit_stopped`); the set holds `HELD_BATCHES` whole batches at most
//! whatever the step does. A picture holds whole batches (ADR 0088 decision 3). It never iterates the frames; it waits
//! for the workers only for a batch due in its step whose last share is still drawn, within the room of the step
//! (`await_due`), asleep, and never longer than one flip, and for a publication in progress at the STOP
//! (`PUBLISH_WAIT` at most).
//!
//! The picture is the one of `draw_frame` on every frame, one by one: the workers run it on the frames of a batch, its
//! newest included (`Pipe::admits_newest`; the UI keeps a copy of the newest as the record for its other readers, and
//! under minimum persistence and with one channel draws it as the stand-in for its batch in a step whose merge brings
//! none). A batch whose workers are still busy, frames of older settings and maps of an older mapping are dropped and counted (`board::pipe::Counters`). So that the first of these stays rare, the
//! workers measure what a frame costs them and admit a batch before the acquisition thread arms it (`admit`, ADR
//! 0088): as many frames as they draw in seven eighths of a screen step (`ledger::STEP_SHARE`: a whole batch takes time
//! besides its drawing) less those they have yet to claim, funded by the charge its
//! buffer takes when it is lent; the thread arms no more, and waits while they decline (ADR 0081). The buffers are
//! charged in the one ledger (`ledger`, ADR 0098) while the workers read them and until the board takes
//! them back, and a START waits until it proves none is still with a reader (`teardown`). The same ledger charges the
//! drawers' sets until the screen merges or leaves them, the Average's runs until it takes them (`Mail`), and the
//! records the board keeps for the screen (`Workers::retain`), each within its own bound. Where
//! the workers do not take a batch (no view: the fast path does not apply, or the software Average starts over;
//! batches of one frame; the hardware average) the acquisition thread queues its frames for the frame loop. The other
//! sources (demo, replay, live, SIM) have no batches and no workers.
//!
//! The acquisition thread reaches the workers through what the board declares (`board::pipe`: `Workers`, `Feed`,
//! `Counters`, ADR 0074); `set_enabled` registers them there.

use crate::board::pipe::{counters, Cause, CodeLayout, CodesInto, Counters, DecodeInto, RawBatch};
use crate::board::{lock, Frame};
use crate::fastdraw::EdgeSeek;
use crate::model::*;
use crate::wave::{Phosphor, Renew};
use std::any::Any;
use std::ops::Range;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender, TrySendError};
use std::sync::{Arc, Condvar, Mutex, OnceLock};
use std::time::{Duration, Instant};

mod bands;
mod fold;
mod later;
pub mod ledger;
mod maps;
mod measure;
pub mod record;
mod refine;
mod stats_epoch;
use fold::{add_rows, fold, Rows};
use ledger::{Charge, Home, Ledger, Owner};
#[cfg(test)]
use maps::{add_map, any_count, clear_map, BLOCK};
pub use refine::refine_edge;
#[cfg(test)]
use refine::WIDE;

/// Trigger statistics of the fast path (`FastPath::edges`, `FastPath::off`).
pub struct Stats<'a> {
    pub edges: &'a mut [u64; 4],
    pub off: &'a mut (f64, f64),
}

/// One frame of the fast path into `ph`; false if its trigger edge was not found near the hardware trigger point.
/// Sparse frames (fewer than 2 samples per column) take the record path (`sparse::draw_rows`, else `wave::draw_record`).
pub fn draw_frame(ph: &mut Phosphor, m: &Model, f: &Frame, stats: Option<Stats>) -> bool {
    draw_rows(ph, m, f, stats, &mut Default::default())
}

/// `draw_frame`, widening `rows` by the rows of each channel's map it added to (the dirty fold, step 5): those the
/// dense lines, the sparse and the record path report (`wave::draw_trace`), every row where the frame is drawn another
/// way.
fn draw_rows(ph: &mut Phosphor, m: &Model, f: &Frame, stats: Option<Stats>, rows: &mut [Rows; NCH]) -> bool {
    let (w, h) = (ph.w, ph.h);
    let tdiv = m.time_per_div() as f64;
    let x_per_sample = f.dt / tdiv * w as f64 / HDIV as f64;
    // min/max pairs of the live compression (compress.rs) take the dense path with a pair deposit
    let pairs = crate::compress::live(f) && x_per_sample <= 0.5;
    if !pairs && (x_per_sample > 0.5 || f.envelope || f.roll || f.scan || crate::wave::drawn_as_record(f, m)) {
        let mut drew: [Range<usize>; NCH] = Default::default();
        let t = crate::sparse::draw_rows(ph, m, f, 24, &mut drew)
            .unwrap_or_else(|| crate::wave::draw_record(ph, m, f, 24, &mut drew));
        rows.iter_mut().zip(drew).for_each(|(r, d)| r.add(d));
        return t;
    }
    let src = &f.ch[m.trig_src];
    let present: [bool; NCH] = std::array::from_fn(|c| !f.ch[c].is_empty());
    let refine = |s: EdgeSeek| oos_dsp::edges::near::edge_smooth_near(src, f.pre, s, |_| true);
    let maps = &mut ph.map;
    let deposit = |xm: [Option<crate::fastdraw::Map>; NCH]| {
        if !pairs && !m.dots.yt() {
            // lines, every channel at once: the columns' first samples are worked out once for all of them
            let chans = std::array::from_fn(|c| xm[c].map(|x| (&f.ch[c][..], x)));
            let added = crate::fastdraw::deposit_channels(maps, w, h, &chans, 24);
            rows.iter_mut().zip(added).for_each(|(r, a)| r.add(a));
            return;
        }
        for (((map, xm), v), rows) in maps.iter_mut().zip(&xm).zip(&f.ch).zip(rows.iter_mut()) {
            let Some(xm) = xm else { continue };
            if pairs {
                crate::compress::deposit_pairs(map, w, h, v, xm, 24, m.dots.yt());
            } else {
                crate::fastdraw::deposit_dots(map, w, h, v, xm, 24);
            }
            *rows = Rows::all(h);
        }
    };
    dense((w, h), m, f, Dense { x_per_sample, pairs, present }, stats, refine, deposit)
}

/// How `dense` lays out a frame: `x_per_sample` columns a sample, min/max `pairs` (live compression), the channels
/// `present` in the frame.
struct Dense {
    x_per_sample: f64,
    pairs: bool,
    present: [bool; NCH],
}

/// The dense fast path of `draw_frame` for the frame `f` on a `w` x `h` picture (its samples reached only through
/// `refine`, the trigger refinement on the source channel, and `deposit`, the channels into the picture's maps, each
/// where its mapping is given): trigger statistics, mapping, channels.
fn dense(
    (w, h): (usize, usize),
    m: &Model,
    f: &Frame,
    lay: Dense,
    stats: Option<Stats>,
    refine: impl FnMut(EdgeSeek) -> (Option<f64>, Option<oos_dsp::edges::Edge>),
    deposit: impl FnOnce([Option<crate::fastdraw::Map>; NCH]),
) -> bool {
    let Dense { x_per_sample, pairs, present } = lay;
    let col = if pairs {
        crate::compress::smooth_len(x_per_sample)
    } else {
        (1.0 / x_per_sample).floor().clamp(1.0, 256.0) as usize
    };
    let t = refine_edge(m, f, col, refine);
    if let (Some(s), Some((k, d))) = (stats, t.class) {
        if k == 2 {
            *s.off = (s.off.0 + d, s.off.1.max(d));
        }
        s.edges[k] += 1;
    }
    if t.wrong {
        return false;
    }
    let maps = std::array::from_fn(|c| (m.ch[c].on && present[c]).then(|| screen_map(m, w, h, c, x_per_sample, t.ti)));
    deposit(maps);
    t.triggered
}

/// Where channel `c` of a dense frame lands on a `w` x `h` map, `x_per_sample` columns a sample, the trigger at sample
/// `ti`.
pub fn screen_map(m: &Model, w: usize, h: usize, c: usize, x_per_sample: f64, ti: f64) -> crate::fastdraw::Map {
    let ch = &m.ch[c];
    let tdiv = m.time_per_div() as f64;
    let x0 = w as f64 / 2.0 - m.delay as f64 / tdiv * w as f64 / HDIV as f64;
    let ppd_y = h as f32 / VDIV;
    let vpd = ch.volts_per_div();
    crate::fastdraw::Map {
        ti,
        x_per_sample,
        x0,
        y_per_volt: -ppd_y / vpd,
        y0: h as f32 / 2.0 - ch.offset / vpd * ppd_y,
    }
}

/// Smallest read-out the workers draw lines from its words (`draw_frame_codes`): 64 kB. Below it the f32 copy stays in
/// the caches and decoding first was as fast or faster on the host (12.5 k points, 1 channel: 1.08x the time from the
/// words). Dots are drawn from the words at any size: a sample costs one row-table load instead of its decode and
/// projection (`fastdraw::deposit_dots_codes`; `drawpipe::tests::dots::perf_guard_dots_codes_per_frame`).
pub const CODES_MIN_BYTES: usize = 64 << 10;

impl CodeLayout {
    /// Channel `c` of the read-out `bytes` (empty when not in it).
    pub fn channel<'a>(&self, bytes: &'a [u8], c: usize) -> crate::fastdraw::Codes<'a> {
        let words = bytes.len() / 2;
        let (word, n) = match self.word[c] {
            Some(k) if k < words => (k, (words - k).div_ceil(self.stride)),
            _ => (0, 0),
        };
        // SAFETY: u16 has no invalid bit patterns; align_to only hands out the aligned middle part
        let (pre, words, _) = unsafe { bytes.align_to::<u16>() };
        let words = (pre.is_empty() && cfg!(target_endian = "little")).then_some(words);
        crate::fastdraw::Codes { bytes, words, stride: self.stride, word, n, affine: self.affine[c], volt: self.volt }
    }
}

/// `draw_frame` straight from the read-out `bytes` of a frame (`lay`, meta data in `f`, whose channel vectors stay
/// empty): the same picture and statistics without the f32 copy of every channel. The trigger source is decoded only
/// where the refinement searches (`refine::codes_refine`). Dots from the codes of each channel
/// (`fastdraw::deposit_dots_codes`, step 7 of the draw pipeline plan). None where this path does not apply (sparse,
/// pairs, roll or scan, a frame drawn as its record): then decode and call `draw_frame`. The workers draw through
/// `codes_rows`, which reports the rows it drew too; this is the tests' entry.
#[cfg(test)]
pub fn draw_frame_codes(
    ph: &mut Phosphor,
    m: &Model,
    f: &Frame,
    bytes: &[u8],
    lay: &CodeLayout,
    stats: Option<Stats>,
) -> Option<bool> {
    codes_rows(ph, m, f, (bytes, lay), stats, &mut Default::default())
}

/// `draw_frame_codes`, widening `rows` by the rows of each channel's map it added to (the dirty fold, step 5).
fn codes_rows(
    ph: &mut Phosphor,
    m: &Model,
    f: &Frame,
    (bytes, lay): (&[u8], &CodeLayout),
    stats: Option<Stats>,
    rows: &mut [Rows; NCH],
) -> Option<bool> {
    let (w, h) = (ph.w, ph.h);
    let deposit = |lanes: &[Option<crate::fastdraw::Lane>; NCH]| {
        if m.dots.yt() {
            for (map, lane) in ph.map.iter_mut().zip(lanes) {
                if let Some(l) = lane {
                    crate::fastdraw::deposit_dots_codes(map, w, h, &l.codes, &l.map, 24);
                }
            }
            for (rows, r) in rows.iter_mut().zip(fold::dots_rows(lanes, h)) {
                rows.add(r);
            }
            return;
        }
        // every channel in one walk over the read-out's groups (step 4 of the draw pipeline plan)
        let added = crate::fastdraw::deposit_lanes(&mut ph.map, w, h, lanes, 24);
        for (rows, r) in rows.iter_mut().zip(added) {
            rows.add(r);
        }
    };
    codes_frame((w, h), m, f, (bytes, lay), stats, deposit)
}

/// `draw_frame_codes` on a `w` x `h` picture whose maps `deposit` draws the frame's lanes into (the channels on,
/// each with its mapping on the whole picture): one picture, or its bands (`bands::Bands::draw`, step 6).
fn codes_frame(
    (w, h): (usize, usize),
    m: &Model,
    f: &Frame,
    (bytes, lay): (&[u8], &CodeLayout),
    stats: Option<Stats>,
    deposit: impl FnOnce(&[Option<crate::fastdraw::Lane>; NCH]),
) -> Option<bool> {
    let x_per_sample = codes_route(m, f, w)?;
    let present: [bool; NCH] = std::array::from_fn(|c| lay.channel(bytes, c).n > 0);
    let refine = refine::codes_refine(m, f, bytes, lay);
    let deposit = |xm: [Option<crate::fastdraw::Map>; NCH]| {
        let lanes =
            std::array::from_fn(|c| xm[c].map(|map| crate::fastdraw::Lane { codes: lay.channel(bytes, c), map }));
        deposit(&lanes)
    };
    Some(dense((w, h), m, f, Dense { x_per_sample, pairs: false, present }, stats, refine, deposit))
}

/// Columns a sample of `f` on a picture `w` wide, where `draw_frame_codes` draws it from its codes: dense, no envelope,
/// roll or scan, not drawn as its record. None where that path does not apply.
fn codes_route(m: &Model, f: &Frame, w: usize) -> Option<f64> {
    let x_per_sample = f.dt / m.time_per_div() as f64 * w as f64 / HDIV as f64;
    let off = x_per_sample > 0.5 || f.envelope || f.roll || f.scan || crate::wave::drawn_as_record(f, m);
    (!off).then_some(x_per_sample)
}

/// The buffer while the drawers have it, charged to `Owner::Samples` (`Pipe::lent`): back to the acquisition thread's
/// pool when the last share is drawn, and charged to `Owner::Transport` there until the thread takes it. With it the
/// batch's record: when the last share is let go, the batch's drawing is complete (`record::Stage::Draw`).
struct Lease {
    lent: ledger::Lent<Box<dyn RawBatch>>,
    record: Option<Arc<record::Record>>,
}

impl Lease {
    fn get(&self) -> &dyn RawBatch {
        self.lent.get().as_ref()
    }
}

impl Drop for Lease {
    fn drop(&mut self) {
        if let Some(r) = &self.record {
            r.done(record::Stage::Draw);
        }
    }
}

/// Records the board may keep at once (`Owner::Retained`, `board::Kept`): the queue to the screen at its bound
/// (`board::QUEUE_MAX`), a batch of up to `QUEUE_MAX + 1` frames queued before its oldest make room (the board extends
/// the queue, then trims it), and the record of a STOP (`Shared::replay`). With `Shared::take` 0 the screen takes all
/// of a batch, which may be larger: then the ledger refuses charges while the batch is queued, and `Queue::push_back`
/// lets the oldest frames go under `QueueFull`, as the trim right after would, so the queue the screen gets is the
/// same. Such a refusal is ordinary trimming, not a loss (`Ledger::refused` counts it); the bound keeps the queue's
/// peak finite whatever the batch.
const RETAINED: usize = 2 * crate::board::QUEUE_MAX + 2;

/// Read-out buffers the tests' batches may hold at once (`Pipe::feed_codes`): more than any test holds.
#[cfg(test)]
const TEST_POOL: usize = 64;

/// What a frame costs a worker under the current mapping: a moving average over its batches of the time its drawing
/// of a batch took (`draw_range`, without the time `take_set` took), per frame it drew, in nanoseconds; 0 while none is
/// measured. The folds of its maps (`stage`, the batch's publication) are not in it. With it what it was measured on:
/// the kind of drawing and the bytes of a record, for a new view's first grant.
#[derive(Default)]
struct Cost {
    gen: u64,
    ns: u64,
    kind: Option<Kind>,
    bytes: u64,
}

/// What a record's drawing cost depends on besides its bytes (draw-pipeline plan, step 3b: a new view's first grant):
/// the channels drawn, lines or dots, the acquisition mode, the picture's size, and with the zoom on the second
/// drawing into the zoom picture (`ZoomKind`). Two views of one kind draw a record at a cost in proportion to its bytes
/// (assumed; the measured cost takes over after a batch).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Kind {
    channels: [bool; NCH],
    dots: bool,
    acq: AcqMode,
    size: (usize, usize),
    zoom: Option<ZoomKind>,
}

/// What the zoom picture adds to a record's cost: its channels, its time base (the part of the record it draws) and
/// its size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ZoomKind {
    channels: [bool; NCH],
    tscale: usize,
    size: (usize, usize),
}

impl Kind {
    fn of(v: &View) -> Kind {
        let (m, on) = (&v.m, |m: &Model| -> [bool; NCH] { std::array::from_fn(|c| m.ch[c].on) });
        let zoom = v.zoom.as_ref().map(|(z, w, h)| ZoomKind { channels: on(z), tscale: z.tscale, size: (*w, *h) });
        Kind { channels: on(m), dots: m.dots.yt(), acq: m.acq, size: (v.w, v.h), zoom }
    }
}

impl Cost {
    /// A worker's batch of view `gen` of `kind`, records of `bytes`: `frames` drawn in `ns`. A new mapping starts the
    /// average over.
    fn note(&mut self, (gen, kind, bytes): (u64, Option<Kind>, u64), frames: usize, ns: u64) {
        let per = ns / frames.max(1) as u64;
        self.ns = if gen == self.gen && self.ns > 0 { (3 * self.ns + per) / 4 } else { per.max(1) };
        (self.gen, self.kind, self.bytes) = (gen, kind, bytes);
    }

    /// What a frame costs under view `gen` of `kind`, records of `bytes` (ns, `ledger::ceiling`): measured under that
    /// view; under another of the same kind the last view's cost scaled by the bytes of a record (both known); None
    /// without a comparable sample.
    fn per_frame(&self, gen: u64, kind: Option<Kind>, bytes: u64) -> Option<u64> {
        if self.ns == 0 {
            return None;
        }
        if gen == self.gen {
            return Some(self.ns);
        }
        let comparable = kind.is_some() && kind == self.kind && bytes > 0 && self.bytes > 0;
        comparable.then(|| (self.ns as u128 * bytes as u128 / self.bytes as u128).clamp(1, u64::MAX as u128) as u64)
    }
}

/// A batch with the workers: its frames are claimed a few at a time by whoever is free (the workers, and the
/// acquisition thread while it waits for the next batch: `help`). Frames never claimed count as dropped.
pub(crate) struct Batch {
    /// the buffer until the last frames are claimed; then only their claimers hold it, while they draw: it goes back
    /// with the last frame drawn, not when a worker that still holds the batch (folding its maps, or with the batch
    /// in its queue) lets it go
    lease: Mutex<Option<Arc<Lease>>>,
    fb: usize,
    frames: usize,
    decode: DecodeInto,
    /// the board's view without decoding (`draw_frame_codes`), where it has one
    codes: Option<CodesInto>,
    stamp: u64,
    /// the number (`Frame::seq`) of frame 0 of the batch: the order of the Average's runs (`average::Run`)
    seq0: u64,
    /// the frame that is the batch's newest record and the view generation that admitted it to be drawn inside the
    /// batch (`Pipe::admits_newest`): drawn under that generation only (`Batch::admitted`)
    newest: Option<(usize, u64)>,
    /// when it was handed to the workers, right after the acquisition thread counted it acquired: the start of its
    /// latency (`stages::Pictures`)
    fed: Instant,
    /// the `Contribution` charges its admission funded for the software Average's runs (`run_charge`); those not
    /// used go back when the batch goes
    runs: Mutex<Vec<Charge>>,
    /// its record from its admission (`ledger::Reservation::record`), None without one
    record: Option<Arc<record::Record>>,
    /// its number among the pipe's batches: its drawers stage their maps of it under it (`Mail::staged`)
    id: u64,
    /// the mailbox its drawers stage their maps in, which publishes them when the batch is whole (`Drop`)
    mail: Arc<Mutex<Mail>>,
    /// the one picture its frames on the codes route are drawn into, in bands (step 6), made by the first drawer to
    /// draw one (`Batch::bands`); None inside when the ledger refused its charge
    bands: OnceLock<Option<bands::Bands>>,
    /// the screen's statistics epoch it was fed in: its statistics count in that one only (`stats_epoch`)
    epoch: u64,
    /// rung when it is whole and published (`Drop`): a merge waiting for it (`Pipe::await_due`) wakes
    whole: Arc<Condvar>,
    /// the first frame nobody has claimed; written under `lease`
    next: AtomicUsize,
    counters: &'static Counters,
    /// batches not done yet (`Pipe::live`)
    live: Arc<AtomicUsize>,
}

impl Batch {
    /// The next `n` frames nobody has taken yet, with a share of the buffer to draw them from.
    fn claim(&self, n: usize) -> Option<(Range<usize>, Arc<Lease>)> {
        let mut lease = lock(&self.lease);
        let i = self.next.load(Ordering::Relaxed);
        if i >= self.frames {
            return None;
        }
        let end = (i + n).min(self.frames);
        self.next.store(end, Ordering::Relaxed);
        let c = self.counters;
        Counters::hand(&c.unclaimed, &c.drawing, (end - i) as u64);
        let share = if end == self.frames { lease.take() } else { lease.clone() };
        share.map(|s| (i..end, s))
    }

    /// The batch's picture in bands for view `v` (step 6; with the zoom on its zoom picture too, step 9), made the
    /// first time, charged as a contribution; None when the ledger refuses that charge or another view made it (then
    /// the frame takes a drawer's own set).
    fn bands(&self, v: &View) -> Option<&bands::Bands> {
        let used = std::array::from_fn(|c| v.m.ch[c].on);
        let b = self.bands.get_or_init(|| Mail::lock(&self.mail).take_bands(v.gen, v.dims(), used));
        b.as_ref().filter(|b| b.gen == v.gen && b.dims() == v.dims())
    }

    /// Of the claimed frames `r`, those to draw under view generation `gen`: the newest record leaves when another
    /// generation admitted it (the screen does not draw it, `Frame::drawn`), counted as an obsolete view. The
    /// generation is the drawer's own view, under the lock it took the view with, so the mark and the drawing name one
    /// mapping (ADR 0098: a changed mapping rejects old contributions once).
    fn admitted(&self, r: Range<usize>, gen: u64) -> Range<usize> {
        match self.newest {
            Some((i, g)) if g != gen && r.contains(&i) => {
                self.counters.exclude_from(&self.counters.drawing, Cause::ObsoleteView, 1);
                r.start..i
            }
            _ => r,
        }
    }
}

/// The barrier of a batch (ADR 0088 decision 3, ADR 0098; draw-pipeline plan, step 3c): the last holder lets it go only
/// once every frame it claimed is drawn and its maps are staged (`stage`), so here the batch is whole. Its staged maps
/// go to the set the screen takes next (`publish`), in one piece: a merge takes a batch whole or not at all.
impl Drop for Batch {
    fn drop(&mut self) {
        lock(&self.runs).drain(..).for_each(Charge::release);
        // its buffer back first (the drawing complete), also where frames were left unclaimed
        let lease = lock(&self.lease).take();
        drop(lease);
        let left = self.frames.saturating_sub(self.next.load(Ordering::Relaxed));
        self.counters.exclude_from(&self.counters.unclaimed, Cause::Unclaimed, left as u64);
        // whole: its maps to the set for the screen. When the acquisition thread lets it go last (the helper's
        // `help_done`, or the board's own handle after the drawers), this fold runs on that thread, before its next
        // read: one pass over the rows the batch drew of the maps of the channels on (the dirty fold, step 5; at most
        // 970 x 448 counts a map, the zoom's too while it is on), added to the set for the screen, which stays as large
        // whatever it holds (its records and newest statistics are moved, not copied: `Acc::add`); estimated at a few
        // ms at four channels on a little core, not measured on a unit. A STOP waits for it, and for its bands' set
        // below (`Pipe::commit_stopped`)
        let bands = self.bands.take().flatten();
        let staged = {
            let mut mb = Mail::lock(&self.mail);
            let staged = mb.unstage(self.id);
            mb.publishing += staged.is_some() as usize + bands.is_some() as usize;
            staged
        };
        // the batch counts once in the set for the screen (`Acc::batches`, `HELD_BATCHES`): with its staged maps, else
        // with its bands' set
        let (counted, aim) = (staged.is_some(), self.record.as_ref().and_then(|r| r.later()));
        let publishing = counted as usize + bands.is_some() as usize;
        let mut sets: Vec<Acc> = staged.into_iter().map(|a| Acc { batches: 1, ..a }).collect();
        // its picture in bands put together into one set for the screen, the bands kept for the next batch
        if let Some(mut b) = bands {
            let spare = Mail::lock(&self.mail).spare.pop();
            let set = b.gather(spare, self.record.as_ref(), self.fed);
            Mail::lock(&self.mail).keep_bands(b);
            sets.extend(set.map(|a| Acc { batches: usize::from(!counted), ..a }));
        }
        // the batch's sets in one piece: held for its step (with the others of it), or for the screen (`later`)
        let spares = later::publish(&self.mail, sets, self.counters, aim);
        {
            let mut mb = Mail::lock(&self.mail);
            spares.into_iter().for_each(|s| mb.keep(s));
            (0..publishing).for_each(|_| mb.published());
        }
        // out of flight only once published, its bands too: a merge waiting for it finds it in the set for the screen
        Mail::lock(&self.mail).flight.retain(|f| f.0 != self.id);
        self.live.fetch_sub(1, Ordering::Release);
        self.whole.notify_all();
    }
}

/// Frames a worker claims at a time.
const CLAIM: usize = 4;

/// Steps in a row a merge waits for a free scan-out buffer (`Pipe::merge`): a flip retires a buffer within a panel
/// period or two, so eight steps (a quarter of a second at 32 steps a second) mean a buffer that stays in use.
const OUTPUT_HOLD: u32 = 8;

/// What a step's picture keeps besides its own measured work before the flip it goes out with (`grace_until`): the
/// scatter of the step's own time around its smoothed value.
const GRACE_MARGIN: u64 = 1_000_000;

/// Until when (ns on the step clock `at`, now `now_ns`) a step's merge may wait for a batch due in it
/// (`Pipe::await_due`): one flip (a vblank of the flip clock, `pacing::DIVISOR` to a step) after now at most, and early
/// enough that the step's own work after the wait (`own_ns`: the rest of the step, drawing and showing the picture) and
/// `GRACE_MARGIN` end one flip before the next step begins. The flip the picture goes out with is then never later
/// than the one before the next step, which the pacer would otherwise hold for it, so the steps a second stay. None
/// without a published step clock, or with no room left.
pub fn grace_until(at: crate::pacing::Snapshot, now_ns: u64, own_ns: u64) -> Option<u64> {
    if at.next_ns == 0 || at.period_ns == 0 {
        return None;
    }
    let flip = at.period_ns / crate::pacing::DIVISOR;
    let until = at.next_ns.checked_sub(flip + own_ns + GRACE_MARGIN)?.min(now_ns + flip);
    (until > now_ns).then_some(until)
}
/// Whole batches the set for the screen holds at most (`Acc::batches`), whatever its caller does: the merge takes them
/// every step, or holds them for the output for `OUTPUT_HOLD` steps at most; a step that does not merge leaves them out
/// (`discard`). Sixteen batches a step over the hold, far more than are admitted (one step's work a batch, within the
/// board's few read-out buffers; assumed, not measured on a unit), about 23 kB of records (`record::Record`). A batch
/// beyond it is refused at its publication and its frames are left out under `NoBuffer` (`fold`), counted.
const HELD_BATCHES: usize = 16 * (OUTPUT_HOLD as usize + 1);

/// How long a stopped step waits at most for a publication in progress (`Pipe::commit_stopped`): a fold of one set
/// takes a few ms; a drawer that panicked in one never ends it.
const PUBLISH_WAIT: Duration = Duration::from_millis(50);

/// Frames a worker claims at a time in the software Average: one run each (`average::Run`, the points of every
/// channel in f64), which the frame loop applies to the average.
const AVG_CLAIM: usize = 16;

/// The screen mapping the workers draw with, and a generation that changes with anything the drawing depends on.
/// `zoom`: the zoom picture's model (its time base and delay as the main ones, `Ui::zoom_draw_model`) and size, when
/// the zoom is on: every frame is drawn into it too.
struct View {
    gen: u64,
    m: Model,
    w: usize,
    h: usize,
    zoom: Option<(Model, usize, usize)>,
}

impl View {
    /// The sizes of the main and the zoom maps drawn with this view ((1, 1) for the zoom when it is off).
    fn dims(&self) -> Dims {
        ((self.w, self.h), self.zoom.as_ref().map_or((1, 1), |z| (z.1, z.2)))
    }
}

/// The sizes of the main and the zoom maps.
type Dims = ((usize, usize), (usize, usize));

/// The fields of the model `draw_frame` depends on (a change of any other field keeps the workers' maps).
#[derive(Clone, PartialEq)]
struct Key {
    ch: [Channel; NCH],
    tscale: usize,
    delay: f32,
    trig: (usize, Option<u8>, TrigType, Slope, f32, TrigCoup, bool, bool),
    acq: AcqMode,
    /// the software Average's count: the workers fold their runs with it (`average::Run`)
    avg_count: Option<u32>,
    dots: bool,
    /// the measurements the workers make on every frame (`framestats::folds_for`): a row added or removed takes their
    /// statistics of before out with the old view
    folds: Vec<(oos_dsp::measure::Meas, usize)>,
    size: (usize, usize),
    /// the zoom picture's own key
    zoom: Option<Box<Key>>,
}

impl Key {
    fn of(m: &Model, w: usize, h: usize) -> Key {
        Key {
            ch: m.ch.clone(),
            tscale: m.tscale,
            delay: m.delay,
            trig: (
                m.trig_src,
                m.trig_line(),
                m.trig_type,
                m.slope,
                m.trig_level,
                m.trig_coup,
                m.trig_nrej,
                m.trig_on_la(),
            ),
            acq: m.acq,
            avg_count: (m.acq == AcqMode::Average).then_some(m.avg_count),
            dots: m.dots.yt(),
            folds: crate::framestats::folds_for(m).into_iter().map(|x| x.0).collect(),
            size: (w, h),
            zoom: None,
        }
    }
}

/// What a worker drew and the UI has not merged yet.
struct Acc {
    gen: u64,
    /// the screen's statistics epoch of its statistics (`folds`, `newest`; `stats_epoch`)
    epoch: u64,
    /// the settings stamp of the view its statistics were folded under (`View`'s `hw_stamp`): those of an older one
    /// than the screen's are left out (`stats_epoch`)
    stamp: u64,
    ph: Phosphor,
    /// the zoom picture's maps ((1, 1) while the zoom is off), the same channels as `ph`
    phz: Phosphor,
    /// the maps that may hold counts: the channels on in the view drawn with (drawing writes no other map), all of
    /// them for maps that were the UI's picture (`Pipe::merge`); only these are cleared and added
    used: [bool; NCH],
    /// statistics of the cheap measurements over the frames (framestats.rs), but of a batch's newest record
    folds: crate::framestats::Folds,
    /// those of the newest records of the batches (`Batch::newest`), each its own
    newest: NewestFolds,
    frames: u64,
    triggered: u64,
    edges: [u64; 4],
    off: (f64, f64),
    /// when the oldest batch of the frames was fed (`Batch::fed`)
    oldest: Option<Instant>,
    /// the records of their batches (`Batch::record`), each once, by address (`note`): a merge publishes each
    /// against its own target
    records: Vec<Arc<record::Record>>,
    /// the whole batches it holds: 1 for a batch's maps at its barrier (`Batch`'s `Drop`), the sum for the set for the
    /// screen, which holds `HELD_BATCHES` at most (`fold`); 0 for a drawer's maps of a batch not whole yet
    batches: usize,
    /// its charge to `Owner::Contribution` while it is a set drawn into (`take_set`) and not merged, folded or left
    /// out yet; None for maps kept for reuse
    charge: Option<Charge>,
    /// per channel the rows of `ph` and `phz` that may hold counts, widened by every drawing (the dirty fold, step 5:
    /// `fold::Rows`); the folds and the clear go over them only
    rows: [Rows; NCH],
    zrows: [Rows; NCH],
}

impl Acc {
    fn new(gen: u64, ((w, h), (zw, zh)): Dims) -> Acc {
        let (ph, phz) = (Phosphor::new(w, h), Phosphor::new(zw, zh));
        let (used, folds, newest, edges, off) = ([false; NCH], Vec::new(), Vec::new(), [0; 4], (0.0, 0.0));
        let (frames, triggered, oldest, records, batches, charge) = (0, 0, None, Vec::new(), 0, None);
        let (epoch, stamp) = (0, 0);
        Acc {
            gen,
            epoch,
            stamp,
            ph,
            phz,
            used,
            folds,
            newest,
            frames,
            triggered,
            edges,
            off,
            oldest,
            records,
            batches,
            charge,
            rows: Default::default(),
            zrows: Default::default(),
        }
    }
    /// Its frames have left it (merged, folded into another set, left out): its charge goes back.
    fn release(&mut self) {
        if let Some(c) = self.charge.take() {
            c.release();
        }
    }
    fn dims(&self) -> Dims {
        ((self.ph.w, self.ph.h), (self.phz.w, self.phz.h))
    }
    /// The record `r` of a batch drawn into it, once: the records are kept in the order of their addresses, so a set
    /// that holds many batches (the set for the screen) finds one in a binary search.
    fn note(&mut self, r: Option<&Arc<record::Record>>) {
        let Some(r) = r else { return };
        if let Err(i) = self.records.binary_search_by_key(&Arc::as_ptr(r), Arc::as_ptr) {
            self.records.insert(i, r.clone());
        }
    }
}

/// The earlier of two feed times.
fn oldest(a: Option<Instant>, b: Option<Instant>) -> Option<Instant> {
    match (a, b) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (a, b) => a.or(b),
    }
}

/// The mailbox of the workers and the helper (the drawers): the set the UI takes next (`full`), the maps of each batch
/// not whole yet (`staged`), and the maps given back to be cleared and reused. A drawer draws the frames it claims of a
/// batch into a set of its own and stages it under the batch when it is done with it (`stage`: folded into the maps
/// of the batch the other drawers staged); when the batch is whole, its maps are folded into `full` (`publish`, at the
/// barrier: `Batch`'s `Drop`). So `full` holds whole batches only, and the screen takes them whole or not at all (ADR
/// 0088 decision 3), `HELD_BATCHES` at most. Held only to move a set in or out, never while maps are added: the UI
/// waits for the drawers only at the STOP, for a publication in progress (`publishing`, `PUBLISH_WAIT` at most).
/// Each set with frames the screen has not taken is charged in the ledger (`Owner::Contribution`, `ledger`), and so is
/// each of the Average's runs, before it is folded (`work`).
#[derive(Default)]
struct Mail {
    full: Option<Acc>,
    /// whole batches' maps held for the later step each is meant for, and for the others meant for it (`later`)
    later: Vec<later::Held>,
    /// the step whose merge released the sets held last (`Pipe::release_later`): a whole batch meant for a later step
    /// is held (`later::publish`)
    released: u64,
    /// the maps of each batch not whole yet, under its number (`Batch::id`); None while a drawer folds into them
    staged: Vec<(u64, Option<Acc>)>,
    /// the batches fed and not published yet, under their number, with the latest completion of their drawing their
    /// record froze (`record::Stage::Draw`, ns on the step clock; 0: none): what a merge may wait for
    /// (`Pipe::await_due`)
    flight: Vec<(u64, u64)>,
    /// the whole batches being folded into the set for the screen (`Batch`'s `Drop`): taken out of `staged`, not in
    /// `full` yet, which a drawer may have taken out meanwhile; a STOP waits for them (`Pipe::commit_stopped`)
    publishing: usize,
    /// rung when a publication ends (`published`)
    publication: Arc<std::sync::Condvar>,
    spare: Vec<Acc>,
    /// the software Average's runs of frames, folded by the drawers (`average::Run`), for the UI, each with its charge
    avg: Vec<(average::Run, Charge)>,
    /// the pipe's ledger, which charges the sets and the runs
    ledger: Arc<Ledger>,
    /// the batches' pictures in bands kept for reuse (`bands::Bands`)
    bands: Vec<bands::Bands>,
    /// sets folded into another (`publish`)
    #[cfg(test)]
    folds: u64,
    /// sets a drawer took to draw into (`take_set`) and pictures in bands made for a batch (`Mail::take_bands`)
    #[cfg(test)]
    sets: u64,
    #[cfg(test)]
    band_sets: u64,
}

impl Mail {
    /// Sets kept for reuse at most: one per drawer and the UI's, more are freed.
    const SPARES: usize = 8;

    /// The mailbox locked. It is whole between two moves, so a drawer that panicked stops neither the others nor the
    /// UI. (The other states of the pipeline are locked with `board::lock`, which panics then.)
    fn lock(m: &Mutex<Mail>) -> std::sync::MutexGuard<'_, Mail> {
        m.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    /// The Average's runs the screen has not taken, at most (`Owner::Contribution`, one charge each): more than the four
    /// little cores fold in a screen step at their estimated rate (docs/fork/perf-plan.md: about 20 k frames a second
    /// drawn, fewer folded; at 30 steps a second about 42 runs of `AVG_CLAIM` frames; assumed, not measured on a unit,
    /// and a batch's last run may be shorter; the fold rate is still to be measured on a unit). A run holds two f32
    /// arrays of 3600 points a channel on (`average_frame`), about 115 kB with four channels: these 64 are about 7.4 MB.
    /// The runs share `bound` with the sets and may take their room too (the Average draws no sets), so at most
    /// `bound(slots)` runs are held: with five slots (four workers and the helper) 76, about 8.7 MB with four channels.
    /// Beyond that, while the screen takes none, a refused run's frames are left out under `NoBuffer`.
    const RUNS: usize = 64;

    /// Contributions at most (`Owner::Contribution`) with `slots` drawers: each drawer's own set and one it folds into
    /// it (`publish`), the staged sets of the batches not whole yet (one a batch; at most one a drawer while the drawers
    /// keep up with each other, as each draws its batches in order; on the codes route a batch's picture in bands, one
    /// a batch, takes the room of the drawers' own sets, which it leaves undrawn), the set for the screen and the one
    /// the screen merges, and `RUNS` runs. The sets and the runs share it: no view has both drawn (`work`, `help`), and the
    /// screen's step leaves out what its mode does not take (`Pipe::discard`), so in the Average the runs may also take
    /// the sets' room. A drawer far behind the others can hold more batches open; a set refused then leaves its frames
    /// out under `NoBuffer`, counted.
    fn bound(slots: usize) -> usize {
        3 * slots + 2 + Self::RUNS
    }

    /// Where the maps of batch `id` are staged (`stage`), or the set for the screen (None, `publish`).
    fn slot(&mut self, id: Option<u64>) -> &mut Option<Acc> {
        let Some(id) = id else { return &mut self.full };
        let i = match self.staged.iter().position(|s| s.0 == id) {
            Some(i) => i,
            None => {
                self.staged.push((id, None));
                self.staged.len() - 1
            }
        };
        &mut self.staged[i].1
    }

    /// The maps staged for batch `id`, taken out: the batch is whole (`Batch`'s `Drop`).
    fn unstage(&mut self, id: u64) -> Option<Acc> {
        let i = self.staged.iter().position(|s| s.0 == id)?;
        self.staged.swap_remove(i).1
    }

    /// A publication ended (`Batch`'s `Drop`): its batch is in `full`, or left out with an older view.
    fn published(&mut self) {
        self.publishing = self.publishing.saturating_sub(1);
        self.publication.notify_all();
    }

    /// `a`'s frames have left it: its charge goes back, its maps are kept for reuse.
    fn keep(&mut self, mut a: Acc) {
        a.release();
        if self.spare.len() < Self::SPARES {
            self.spare.push(a);
        }
    }

    /// The runs, each one's charge given back.
    fn take_runs(&mut self) -> Vec<average::Run> {
        let runs = std::mem::take(&mut self.avg);
        runs.into_iter()
            .map(|(run, charge)| {
                charge.release();
                run
            })
            .collect()
    }
}

/// The acquisition thread's state as a helper (`Pipe::help`): its maps, its kept frame, and the batch its maps hold
/// frames of, which it holds until it stages them (`Pipe::help_done`), so the batch is not whole before.
#[derive(Default)]
pub struct Helper {
    acc: Option<Acc>,
    spare: Option<Acc>,
    f: Frame,
    batch: Option<Arc<Batch>>,
}

/// The view and the settings stamp the UI is at; None while the fast path does not apply.
#[derive(Default)]
struct ViewState {
    view: Option<Arc<View>>,
    stamp: u64,
    key: Option<Key>,
    gen: u64,
    /// the screen's statistics epoch (`set_statistics`)
    stats: u64,
}

pub struct Pipe {
    view: Arc<Mutex<ViewState>>,
    counters: &'static Counters,
    workers: Vec<SyncSender<Arc<Batch>>>,
    /// the mailbox of the workers and the helper
    mail: Arc<Mutex<Mail>>,
    /// rung by each batch once it is whole and published (`Batch`'s `Drop`), for a merge that waits (`await_due`)
    whole: Arc<Condvar>,
    /// tests: the waits `await_due` began (a test's drawer finishes a batch only once the merge waits for it)
    #[cfg(test)]
    waits: AtomicUsize,
    /// tests: rung under the mailbox's lock when `await_due` begins a wait (`Pipe::until_waiting`)
    #[cfg(test)]
    wait_began: Condvar,
    /// batches fed so far: the next one's number (`Batch::id`)
    fed: std::sync::atomic::AtomicU64,
    /// batches the helper may take frames of, oldest first
    open: Mutex<std::collections::VecDeque<std::sync::Weak<Batch>>>,
    /// batches fed and not done (drawn and handed on, or dropped)
    live: Arc<AtomicUsize>,
    /// what a frame costs the workers (`admit`)
    cost: Arc<Mutex<Cost>>,
    /// steps in a row whose merge found every scan-out buffer in use (`merge`, at most `OUTPUT_HOLD` held)
    output_held: std::sync::atomic::AtomicU32,
    /// the last admission aimed its batch at a step (the locked cadence, `locked`)
    locked: std::sync::atomic::AtomicBool,
    /// how long a stopped step waits at most for a publication in progress (`PUBLISH_WAIT`; a test's own)
    publish_wait: std::time::Duration,
    /// tests: the waits of a stopped step for a publication in progress (`commit_stopped`)
    #[cfg(test)]
    stop_waits: AtomicUsize,
    /// the frame loop's step clock (`pacing::steps`; a test's own): the admission's target step, the merge's step
    steps: &'static crate::pacing::Steps,
    /// the read-out buffers back for the next read, in the ledger that charges them while they are fed and not back
    /// yet (`Owner::Samples`) and while they wait here (`Owner::Transport`), bounded by the board's pool
    /// (`declare_pool`)
    pool: Arc<Home<Box<dyn RawBatch>>>,
}

/// Per newest record of a batch the workers drew (its `Frame::seq`), the statistics of its cheap measurements.
pub type NewestFolds = Vec<(u64, crate::framestats::Folds)>;

/// Merged frames: how many, how many found their trigger, the statistics of the cheap measurements over them, the
/// pixels the merge added on the caller's thread (none when the maps were swapped in; else the blocks of the maps
/// of the channels on that hold counts, `add_map`), when the oldest batch of them was fed (`Batch::fed`), and the
/// earliest step one of the batches was meant for (`record::Record::target`; each batch is accounted against its own).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Merged {
    pub frames: u64,
    pub triggered: u64,
    pub folds: crate::framestats::Folds,
    /// the statistics of the newest records drawn with their batches, by record (`Frame::seq`): the screen measures
    /// their copies too, and each counts once (`Ui::fold_merged`)
    pub newest: NewestFolds,
    pub px: u64,
    pub oldest: Option<Instant>,
    pub target: Option<u64>,
}

impl Pipe {
    /// A pipe with `n` workers counting into `counters`; `little`: the workers go to the little cores.
    pub fn start(n: usize, little: bool, counters: &'static Counters) -> Pipe {
        let view: Arc<Mutex<ViewState>> = Default::default();
        let ledger = Ledger::new();
        ledger.declare(Owner::Retained, RETAINED);
        ledger.declare(Owner::Contribution, Mail::bound(n + 1));
        let mail = Arc::new(Mutex::new(Mail { ledger: ledger.clone(), ..Default::default() }));
        let mut workers = Vec::new();
        let cost: Arc<Mutex<Cost>> = Default::default();
        for k in 0..n {
            // a few batches at most: their buffers (`hw::POOL`) come back with the last frame drawn, and a worker
            // behind finds nothing left to claim in the ones the others drew
            let (tx, rx) = sync_channel::<Arc<Batch>>(16);
            let (v, m, c) = (view.clone(), mail.clone(), cost.clone());
            match std::thread::Builder::new().name(format!("deposit{}", k)).spawn(move || {
                if little {
                    crate::placement::to_little_cores();
                }
                work(rx, &v, &m, &c, k)
            }) {
                Ok(_) => workers.push(tx),
                Err(e) => eprintln!("oos-ui: deposit worker: {}", e),
            }
        }
        Pipe {
            view,
            counters,
            workers,
            mail,
            whole: Default::default(),
            #[cfg(test)]
            waits: Default::default(),
            #[cfg(test)]
            wait_began: Default::default(),
            fed: Default::default(),
            open: Default::default(),
            live: Default::default(),
            cost,
            output_held: Default::default(),
            locked: Default::default(),
            publish_wait: PUBLISH_WAIT,
            #[cfg(test)]
            stop_waits: Default::default(),
            steps: crate::pacing::steps(),
            pool: Home::new(ledger),
        }
    }

    /// The UI's mapping for the frames to come (None: the fast path does not apply).
    pub fn set_view(&self, m: Option<&Model>, w: usize, h: usize) {
        self.set_view_zoom(m, w, h, None);
    }

    /// `set_view` with the zoom picture's model and size (`Ui::zoom_draw_model`) while the zoom is on.
    pub fn set_view_zoom(&self, m: Option<&Model>, w: usize, h: usize, zoom: Option<(&Model, usize, usize)>) {
        let mut v = lock(&self.view);
        let Some(m) = m else {
            (v.view, v.key) = (None, None);
            return;
        };
        let mut key = Key::of(m, w, h);
        key.zoom = zoom.map(|(z, zw, zh)| Box::new(Key::of(z, zw, zh)));
        if v.key.as_ref() != Some(&key) || v.stamp != m.hw_stamp {
            v.gen += 1;
            let zoom = zoom.map(|(z, zw, zh)| (z.clone(), zw, zh));
            v.view = Some(Arc::new(View { gen: v.gen, m: m.clone(), w, h, zoom }));
            v.key = Some(key);
        }
        v.stamp = m.hw_stamp;
    }

    /// The workers have batches to draw (fed and not done).
    pub fn busy(&self) -> bool {
        self.live.load(Ordering::Relaxed) > 0
    }

    /// The fast path applies: the workers take frames.
    pub fn accepting(&self) -> bool {
        lock(&self.view).view.is_some()
    }

    /// The generation of the current view when it admits the newest record `f` of a batch to be drawn inside that
    /// batch (ADR 0098; draw-pipeline plan, steps 2a and 3c), None when it does not: every view the workers draw maps
    /// in, under `f`'s settings stamp or an older one, as the workers take a batch; not the software Average, whose
    /// newest record the screen blends into the average it draws (the workers fold runs, no maps). The workers draw the
    /// record under that generation only (`Batch::newest`), as they draw the other frames of its batch, so a batch is
    /// in one picture with its newest (the early-newest route of step 2a, the screen drawing the newest of a batch
    /// ahead of the others, is gone). Cost: the view's lock and two comparisons, nothing per sample.
    pub fn admits_newest(&self, f: &Frame) -> Option<u64> {
        let (v, stamp) = self.view_now();
        v.filter(|v| f.stamp >= stamp && v.m.acq != AcqMode::Average).map(|v| v.gen)
    }

    /// The admission of a batch the board asks for (`pipe::Ask`) before it arms it (`Workers::admit`): the ledger's
    /// ceiling (`ledger::ceiling`; aimed, below: `ledger::LOCKED_SHARE`, `Ask::help_ns`) for the workers, what a frame
    /// cost them under the current mapping
    /// (`Cost::per_frame`: under a new one of the same kind the last cost scaled by the bytes of a record, else none and
    /// the legal minimum) and the frames they have not claimed yet, funded by a `Samples` charge among the board's
    /// pool. A batch armed
    /// ahead is funded before its read and subtracts no unclaimed frames: the readers' places bound its backlog instead
    /// (`Workers::admit`: when its read is funded, at most `pool - 2` other batches are with the readers, each at most
    /// one grant). So does a fresh arm in the place of one armed ahead (`Ask::in_place`: the board arms none ahead for
    /// its record), funded before its arm under the same bound: subtracting the batch fed just before it, still drawn,
    /// made every other batch short under live compression. The reservation is frozen for the step its batch is meant for (`ledger::target`): the board's
    /// source time for the records granted, then the workers draw what they have not claimed, what is reserved before
    /// it and its own records, at the measured cost spread over them. The step clock is read once, for the step's
    /// period and the target; without a whole snapshot (a write in the way), a measured cost or the board's source plan
    /// there is no target, and the period is the one published last. None (the decision published) when declined.
    /// Cost: two locks, the step clock's snapshot and a few loads, nothing per frame.
    pub fn admit(&self, ask: crate::board::pipe::Ask) -> Option<(u32, ledger::Reservation)> {
        self.declare_pool(ask.pool);
        let (gen, kind) = {
            let v = lock(&self.view);
            (v.gen, v.view.as_deref().map(Kind::of))
        };
        let cost = lock(&self.cost).per_frame(gen, kind, ask.bytes);
        let unclaimed = self.counters.unclaimed.load(Ordering::Acquire);
        let workers = self.workers.len();
        let (at, now) = (self.steps.read(), self.steps.now_ns());
        let period = at.map_or_else(|| self.steps.period_ns(), |at| at.period_ns);
        // the readers' places bound the backlog of a batch armed ahead, and of a fresh arm in the place of one
        let backlog = if ask.ahead || ask.in_place { 0 } else { unclaimed };
        let ledger = self.pool.ledger();
        // the software Average folds a run per `AVG_CLAIM` records, each charged before it is folded: the batch no
        // longer than the runs the screen has room for (`Owner::Contribution`), else declined below the legal minimum
        let average = kind.is_some_and(|k| k.acq == AcqMode::Average);
        let room = ledger.bound(Owner::Contribution).saturating_sub(ledger.charged(Owner::Contribution));
        let cap = if average { ask.cap.min((room * AVG_CLAIM).min(u32::MAX as usize) as u32) } else { ask.cap };
        if average && room == 0 {
            // declined before any charge is tried: counted for the owner that is full, as a refused charge would be
            ledger.refuse(Owner::Contribution);
        }
        let share = match (at, ask.source, cost) {
            (Some(_), Some(s), Some(_)) => (ledger::locked_share(ask.per_step), ask.help_ns.min(period), s.read_ns),
            _ => (ledger::STEP_SHARE, 0, 0),
        };
        let granted = ledger::ceiling(share, cap, ask.floor, workers, period, cost, backlog)
            .filter(|&n| n >= ask.floor.min(ask.cap));
        let before = unclaimed + ledger.reserved();
        let runs = |n: u32| if average { n.div_ceil(AVG_CLAIM as u32) } else { 0 };
        let r = granted.map(|n| ledger.pending(n).needs(runs(n)));
        let r = r.and_then(|r| if ask.ahead { Some(r) } else { r.funded() });
        ledger.decide(ask.cap, r.as_ref().map_or(0, ledger::Reservation::granted));
        let r = r.map(|r| {
            let n = r.granted();
            let draw = cost.map(|c| (before + n as u64).saturating_mul(c) / workers.max(1) as u64);
            let pre = draw.zip(ask.source).map(|(d, s)| s.ns().saturating_add(d));
            let aim = at.zip(pre).and_then(|(at, pre)| ledger::target(at, now, pre)).zip(draw);
            let aim = aim.map(|(t, d)| match ask.shares {
                true => ledger.step_shared(t, d),
                false => ledger.step_for(t, d, (ask.per_step as u64, period)),
            });
            let deadline = at.zip(aim).map(|(at, (t, lead))| record::Record::deadlines(at, t, lead));
            let target = aim.map(|(t, _)| t);
            self.locked.store(target.is_some(), Ordering::Relaxed);
            let id = (ledger.next_id(), at.map_or(0, |at| at.step), gen);
            r.aim(record::Record::new(id, target, deadline.unwrap_or_default(), self.steps).of_step(ask.per_step))
        });
        r.map(|r| (r.granted(), r))
    }

    /// Read-out buffers fed and not given back yet: charged to their readers in the ledger.
    pub fn lent(&self) -> usize {
        self.pool.ledger().charged(Owner::Samples)
    }

    /// A buffer back from the workers, to read the next batch into (None: all are still out). Its charge is released
    /// as the board takes it.
    pub fn take_buffer(&self) -> Option<Box<dyn Any + Send>> {
        self.pool.take().map(|r| r.into_any())
    }

    /// The board's bound on its read-out buffers, `pool` in all (its policy, ADR 0074): one is always the board's,
    /// being read into, so the readers hold at most the others; as many may wait for it back in the pool.
    pub fn declare_pool(&self, pool: usize) {
        let ledger = self.pool.ledger();
        ledger.declare(Owner::Samples, pool.saturating_sub(1));
        ledger.declare(Owner::Transport, pool.saturating_sub(1));
    }

    /// The START gate's proof (ADR 0098): no read-out buffer of the stopped run is still with a reader, one whose
    /// return failed included. Else how many are.
    pub fn teardown(&self) -> Result<(), usize> {
        self.pool.ledger().teardown().map_err(|(_, n)| n)
    }

    /// `feed_codes` without the board's view of the read-out words (tests).
    #[cfg(test)]
    pub fn feed(&self, raw: Box<dyn RawBatch>, fb: usize, frames: usize, stamp: u64, decode: DecodeInto) {
        self.feed_codes(raw, fb, 0, frames, stamp, decode, None);
    }

    /// From the acquisition thread: frames `first..frames` of `fb` bytes in `raw` (the ones before `first` are left
    /// out: frame 0 of a batch, issue #5), recorded under settings stamp `stamp`, for the workers (and the helper) to
    /// claim, decoded with `decode` or drawn and measured from their words with `codes` (`draw_frame_codes`,
    /// `measure::CodeSamples`). The buffer comes back through `take_buffer` when the batch is done. Frames nobody claims
    /// are counted as dropped. Returns the batch (tests hold it to let the helper alone draw it). No acquisition thread
    /// counted these frames: they enter its intake here, which `feed_batch` takes them from.
    #[cfg(test)]
    #[allow(clippy::too_many_arguments)] // the parts of one batch, each from a different place of the board loop
    pub fn feed_codes(
        &self,
        raw: Box<dyn RawBatch>,
        fb: usize,
        first: usize,
        frames: usize,
        stamp: u64,
        decode: DecodeInto,
        codes: Option<CodesInto>,
    ) -> Arc<Batch> {
        let n = raw.bytes().len().checked_div(fb).map_or(0, |n| frames.min(n));
        Counters::add(&self.counters.intake, n.saturating_sub(first) as u64);
        if self.pool.ledger().bound(Owner::Samples) == 0 {
            self.declare_pool(TEST_POOL);
        }
        self.feed_batch(raw, (fb, first, frames, stamp, 0), None, decode, codes).expect("the tests' pool has room")
    }

    /// `feed_reserved` without a reservation (tests).
    #[cfg(test)]
    fn feed_batch(
        &self,
        raw: Box<dyn RawBatch>,
        batch: (usize, usize, usize, u64, u64),
        newest: Option<(usize, u64)>,
        decode: DecodeInto,
        codes: Option<CodesInto>,
    ) -> Option<Arc<Batch>> {
        self.feed_reserved(raw, batch, newest, decode, codes, None)
    }

    /// `feed_codes` with the number of frame 0 (`seq0`, `Frame::seq`): the order of the Average's runs, the batch's
    /// newest record with the view generation that admitted it (`Batch::newest`), and the batch's reservation (`admit`),
    /// whose charge its buffer takes. None when, without one, the readers already hold as many buffers as the board's
    /// pool allows (`declare_pool`): the frames are left out for want of a buffer, and the buffer goes straight back to
    /// the pool.
    fn feed_reserved(
        &self,
        raw: Box<dyn RawBatch>,
        (fb, first, frames, stamp, seq0): (usize, usize, usize, u64, u64),
        newest: Option<(usize, u64)>,
        decode: DecodeInto,
        codes: Option<CodesInto>,
        reserved: Option<ledger::Reservation>,
    ) -> Option<Arc<Batch>> {
        let frames = raw.bytes().len().checked_div(fb).map_or(0, |n| frames.min(n));
        let next = AtomicUsize::new(first.min(frames));
        let c = self.counters;
        let record = reserved.as_ref().and_then(|r| r.record().cloned());
        let mut reserved = reserved;
        let runs = reserved.as_mut().map(ledger::Reservation::take_runs).unwrap_or_default();
        // charged to the readers before they can read it: the charge reserved before the arm, else one now
        let lease = match self.pool.lend_reserved(raw, reserved) {
            Ok(lease) => lease,
            Err(raw) => {
                c.exclude_intake(Cause::NoBuffer, (frames - first.min(frames)) as u64);
                // back for the next read; dropped only when the pool, too, holds all it may
                self.pool.put(raw);
                return None;
            }
        };
        // the frames to claim leave the acquisition thread's intake (those before `first` it leaves out itself)
        Counters::hand(&c.intake, &c.unclaimed, (frames - first.min(frames)) as u64);
        if let Some(r) = &record {
            r.delivered(seq0, stamp);
            r.done(record::Stage::Intake);
        }
        let epoch = lock(&self.view).stats;
        let id = self.fed.fetch_add(1, Ordering::Relaxed);
        // in flight before a drawer can take it (and let it go)
        let due = record.as_ref().map_or(0, |r| r.deadline[record::Stage::Draw as usize]);
        Mail::lock(&self.mail).flight.push((id, due));
        let b = Arc::new(Batch {
            lease: Mutex::new(Some(Arc::new(Lease { lent: lease, record: record.clone() }))),
            fb,
            frames,
            decode,
            codes,
            stamp,
            seq0,
            newest,
            fed: Instant::now(),
            runs: Mutex::new(runs),
            record,
            id,
            mail: self.mail.clone(),
            bands: OnceLock::new(),
            epoch,
            whole: self.whole.clone(),
            next,
            counters: self.counters,
            live: self.live.clone(),
        });
        self.live.fetch_add(1, Ordering::Acquire);
        {
            let mut open = lock(&self.open);
            open.retain(|w| w.strong_count() > 0);
            open.push_back(Arc::downgrade(&b));
        }
        for w in &self.workers {
            // full only if the worker is far behind: the others take its frames (all of them: dropped, counted)
            if let Err(TrySendError::Disconnected(_)) = w.try_send(b.clone()) {
                eprintln!("oos-ui: deposit worker gone");
            }
        }
        Some(b)
    }

    /// A batch the board feeds (`Workers::feed`), with its reservation and the pool it declares; the batch, as
    /// `feed_reserved` returns it.
    fn feed_board(&self, b: crate::board::pipe::Feed) -> Option<Arc<Batch>> {
        self.declare_pool(b.pool);
        let reserved = b.reservation.into_any().and_then(|r| r.downcast::<ledger::Reservation>().ok()).map(|r| *r);
        let batch = (b.fb, b.first, b.frames, b.stamp, b.seq0);
        self.feed_reserved(b.raw, batch, b.newest, b.decode, b.codes, reserved)
    }

    /// Tests (the live run with these workers, `board::dho::hw::liverun::pipe`): `Workers::feed`, the batch held by the
    /// caller as a worker holds it until it let it go (`release`): with no worker thread, the acquisition thread
    /// draws it alone while it waits (`help`), in the order of one thread, so the pictures are the same at every run.
    #[cfg(test)]
    pub fn feed_held(&self, b: crate::board::pipe::Feed) -> Option<Held> {
        self.feed_board(b).map(Held)
    }

    /// From the acquisition thread while the ring fills (`seq::acquire_batch_idle`): draws one frame of the oldest open batch into the
    /// helper's maps. False when there is none (the helper's maps then go to the UI).
    pub fn help(&self, h: &mut Helper) -> bool {
        let b = {
            let mut open = lock(&self.open);
            loop {
                match open.front().map(|w| w.upgrade()) {
                    None => break None,
                    Some(Some(b)) if b.next.load(Ordering::Relaxed) < b.frames => break Some(b),
                    Some(_) => {
                        open.pop_front();
                    }
                }
            }
        };
        // the software Average is folded by the workers in runs; frames one at a time would make a run each
        let Some(b) = b.filter(|_| !self.view_now().0.is_some_and(|v| v.m.acq == AcqMode::Average)) else {
            self.help_done(h);
            return false;
        };
        let Some((r, lease)) = b.claim(1) else { return true };
        let (v, stamp) = self.view_now();
        match v.filter(|_| b.stamp >= stamp) {
            None => self.counters.exclude_from(&self.counters.drawing, Cause::ObsoleteView, r.len() as u64),
            Some(v) => {
                let r = b.admitted(r, v.gen);
                if r.is_empty() {
                    return true;
                }
                // its maps hold frames of one batch under one view: of another, they are staged first
                let other = h.batch.as_ref().is_some_and(|x| !Arc::ptr_eq(x, &b));
                if other || h.acc.as_ref().is_some_and(|a| a.gen != v.gen) {
                    self.help_done(h);
                }
                let spare = &mut h.spare;
                let take: TakeSet = &mut || take_set(&self.mail, spare, &v, b.epoch);
                // after the workers' bands, so it meets them last
                let start = self.workers.len();
                draw_range(&b, &lease, r, &v, (&mut h.acc, take), &mut h.f, start);
                // its maps hold frames of the batch: it holds the batch until it stages them
                if h.acc.is_some() {
                    h.batch = Some(b);
                }
            }
        }
        true
    }

    /// The helper's maps staged under their batch (`stage`), as a worker's after a batch; then it lets the batch go,
    /// which may make it whole.
    pub fn help_done(&self, h: &mut Helper) {
        let (a, b) = (h.acc.take(), h.batch.take());
        // maps come with their batch (`help`): drawn into, they name it
        if let (Some(a), Some(b)) = (a, &b) {
            h.spare = stage(&self.mail, b.id, a, self.counters).or(h.spare.take());
        }
        drop(b);
    }

    /// The software Average's runs the drawers folded since the last call under the current view, oldest frames
    /// first; those of an earlier view (another time base, channel, trigger or count) are dropped and counted.
    pub fn take_average(&self) -> Vec<average::Run> {
        let gen = lock(&self.view).view.as_ref().map(|v| v.gen);
        let mut runs = Mail::lock(&self.mail).take_runs();
        let old: u64 = runs.iter().filter(|r| Some(r.gen) != gen).map(|r| r.frames as u64).sum();
        let c = self.counters;
        c.exclude_from(&c.drawing, Cause::ObsoleteView, old);
        runs.retain(|r| Some(r.gen) == gen);
        // the step folds the others and counts them used
        Counters::leave(&c.drawing, runs.iter().map(|r| r.frames as u64).sum());
        runs.sort_by_key(|r| r.seq);
        runs
    }

    /// What the screen's mode does not take, left out as an obsolete view: the whole batches drawn (`sets`: a step
    /// that does not merge, off the fast path or in the software Average; with those held for a later step, `later`)
    /// and the Average's runs (`runs`: a step that is not the software Average). They stayed in flight until the mode came back, and were left out then. The maps of
    /// a batch not whole yet stay staged: they reach the set for the screen with the batch, and a later step leaves
    /// them out.
    pub fn discard(&self, sets: bool, runs: bool) {
        let mut mb = Mail::lock(&self.mail);
        let mut gone: Vec<Acc> = Vec::new();
        if sets {
            gone.extend(mb.full.take());
            gone.extend(mb.take_later());
        }
        let folded: u64 = if runs { mb.take_runs().iter().map(|r| r.frames as u64).sum() } else { 0 };
        let n = folded + gone.iter().map(|a| a.frames).sum::<u64>();
        gone.into_iter().for_each(|a| mb.keep(a));
        self.counters.exclude_from(&self.counters.drawing, Cause::ObsoleteView, n);
    }

    /// Tests: returns once `await_due` waits (10 s at most, should it not): a handshake under the mailbox's lock, which
    /// `await_due` holds from its count of the wait until its sleep begins, so the wait is never missed.
    #[cfg(test)]
    fn until_waiting(&self) {
        let end = Instant::now() + Duration::from_secs(10);
        let mut mb = Mail::lock(&self.mail);
        while self.waits.load(Ordering::Relaxed) == 0 {
            let left = end.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return;
            }
            mb = self.wait_began.wait_timeout(mb, left).unwrap_or_else(std::sync::PoisonError::into_inner).0;
        }
    }

    fn view_now(&self) -> (Option<Arc<View>>, u64) {
        let s = lock(&self.view);
        (s.view.clone(), s.stamp)
    }

    /// Before the step's merge, when it would bring nothing (no whole batch) while a batch due in this step is still
    /// drawn: the frame loop waits for it, asleep, until it is whole or the step's room ends (`grace_until`), and the
    /// merge then shows it in this step instead of keeping the last picture one step longer (the barrier shows a batch
    /// only whole; a batch whose last share is drawn after the merge showed a step later). Due: its record froze the
    /// latest completion of its drawing at the next step's start or before (`record::Stage::Draw`; a batch without a
    /// record too). A batch meant for a later step is not waited for, and none while every scan-out buffer is in use
    /// (the merge holds then anyway). `own_ns`: what the step's work after the wait, drawing and showing its picture
    /// take. Draws nothing and takes no core from the drawers; a step that waits is counted with the wait and whether
    /// its batch came (`Ledger::merge_waited`). Returns whether a batch became whole during the wait. Only a set of
    /// the current view counts as whole: one of an older view is left out by the merge (`fold`, `Pipe::merge`), and
    /// does not end the wait for a batch due under the current one.
    pub fn await_due(&self, own_ns: u64) -> bool {
        let Some(at) = self.steps.read() else { return false };
        let now = self.steps.now_ns();
        let Some(until) = grace_until(at, now, own_ns) else { return false };
        let ledger = self.pool.ledger();
        if ledger::output_full(ledger) {
            return false;
        }
        let gen = lock(&self.view).view.as_ref().map(|v| v.gen);
        let current = |mb: &Mail| mb.full.as_ref().is_some_and(|a| Some(a.gen) == gen);
        let t0 = Instant::now();
        let end = t0 + Duration::from_nanos(until - now);
        let mut mb = Mail::lock(&self.mail);
        let mut waited = false;
        loop {
            let due = mb.flight.iter().any(|&(_, d)| d == 0 || d <= at.next_ns);
            let left = end.saturating_duration_since(Instant::now());
            if current(&mb) || !due || left.is_zero() {
                break;
            }
            waited = true;
            #[cfg(test)]
            {
                self.waits.fetch_add(1, Ordering::Relaxed);
                self.wait_began.notify_all();
            }
            mb = self.whole.wait_timeout(mb, left).unwrap_or_else(std::sync::PoisonError::into_inner).0;
        }
        let whole = waited && current(&mb);
        drop(mb);
        if waited {
            ledger.merge_waited(whole, t0.elapsed().as_nanos().min(u64::MAX as u128) as u64);
        }
        whole
    }

    /// Adds the whole batches the workers drew under the current mapping to `ph` and the trigger statistics to
    /// `edges`, `off`: the screen step's publication, once a step, after the barrier (`Batch`'s `Drop`): a batch some
    /// of whose frames are still drawn is not in it, and comes whole with a later step (ADR 0088 decision 3).
    /// `renew`: what `ph` needs before the first frames of the screen step, done (and set to `Keep`) when anything is
    /// merged; a picture to clear (minimum persistence) is replaced by the drawn maps themselves. Without a batch to
    /// publish the picture is held as it is (decision 4). One set of maps a call, whatever the number of workers and
    /// batches (folded into one, `publish`): the frame loop adds the maps of the channels on, or with `Clear` swaps them
    /// in and adds nothing (issue #186). Each batch is accounted against its own target (`Ledger::presented`).
    /// While every scan-out buffer of the outputs is in use the batches wait in the mailbox and the picture holds: the
    /// output could not show it this step (draw-pipeline plan, step 3b, presentation owner), and a batch merged after its
    /// target for it counts late (`Ledger::wait_for_output`). Held for `OUTPUT_HOLD` steps in a row at most: a buffer
    /// that stays in use (a helper frame whose collect failed keeps its buffer until the helper is reaped) would
    /// otherwise stop the used counts, the statistics and the accounting with the picture for good; past the bound the
    /// merge goes on while the output holds what it shows, until a buffer is free again. So the set held is bounded
    /// by its steps too, the whole batches of `OUTPUT_HOLD` + 1 steps at most, and by `HELD_BATCHES` whatever the
    /// caller does (`fold`); the records waiting are logged (`Ledger::wait_for_output`). The output's capacity is read
    /// as the outputs left it: they retire the flips that completed before the step (`drm::Display::retire`). The
    /// batches merged are in the picture an output takes next, which stamps their `Output` stage (`Ledger::to_show`).
    /// `phz`: the zoom picture while the zoom is on (the view of
    /// `set_view_zoom`), renewed as `ph`, with the zoom maps.
    pub fn merge(
        &self,
        ph: &mut Phosphor,
        phz: Option<&mut Phosphor>,
        renew: &mut Renew,
        edges: &mut [u64; 4],
        off: &mut (f64, f64),
    ) -> Merged {
        let (gen, epoch, stamp) = {
            let s = lock(&self.view);
            (s.view.as_ref().map(|v| v.gen), s.stats, s.stamp)
        };
        let (mut got, ledger) = (Merged::default(), self.pool.ledger());
        self.release_later(self.steps.read().map(|at| at.step));
        let out_full = ledger::output_full(ledger);
        let held = if out_full { self.output_held.load(Ordering::Relaxed) } else { 0 };
        let full = {
            let mut mb = Mail::lock(&self.mail);
            if let Some(a) = mb.full.as_ref().filter(|_| out_full && held < OUTPUT_HOLD) {
                self.output_held.store(held + 1, Ordering::Relaxed);
                ledger.wait_for_output(a.records.len());
                return got;
            }
            self.output_held.store(held, Ordering::Relaxed);
            mb.full.take()
        };
        let Some(mut a) = full else { return got };
        // the zoom maps go where they fit: drawn with the zoom on, the same size (a set without them has (1, 1))
        let mut phz = phz.filter(|z| (a.phz.w, a.phz.h) == (z.w, z.h));
        if Some(a.gen) == gen && (a.ph.w, a.ph.h) == (ph.w, ph.h) && a.frames > 0 {
            if *renew == Renew::Clear {
                // the picture cleared and the maps added is the maps: the old picture goes back to be cleared
                std::mem::swap(&mut ph.map, &mut a.ph.map);
                if let Some(z) = phz.as_deref_mut() {
                    std::mem::swap(&mut z.map, &mut a.phz.map);
                }
                // the screen's picture, drawn into outside the drawers too: every row is cleared
                a.used = [true; NCH];
                a.all_dirty();
            } else {
                ph.renew(*renew);
                if let Some(z) = phz.as_deref_mut() {
                    z.renew(*renew);
                }
                // only the rows the batches drew (the dirty fold, step 5)
                for c in (0..NCH).filter(|&c| a.used[c]) {
                    got.px += add_rows(&mut ph.map[c], &a.ph.map[c], a.rows[c], ph.w);
                    if let Some(z) = phz.as_deref_mut() {
                        add_rows(&mut z.map[c], &a.phz.map[c], a.zrows[c], z.w);
                    }
                }
            }
            *renew = Renew::Keep;
            self.commit(&a, &mut got, edges, off);
            ledger.to_show(&a.records);
        } else {
            self.counters.exclude_from(&self.counters.drawing, Cause::ObsoleteView, a.frames);
        }
        // the statistics of the screen's epoch and settings, of any view (ADR 0108: a change of the picture keeps them)
        a.deliver((epoch, stamp), &mut got);
        // back to the drawers, which clear it
        Mail::lock(&self.mail).keep(a);
        got
    }

    /// STOP (ADR 0088 decision 3; the maintainer's decision for step 3c): the whole batches of the current mapping the
    /// screen has not taken yet are committed, counted and accounted as a merge would, without drawing them: the
    /// stopped screen draws the newest record itself (`Ui::step_stopped_redraw`), the newest complete data. Those of
    /// another mapping are left out as an obsolete view. A batch not whole yet is not: a later stopped step leaves it out
    /// (`discard`). A batch whole at the STOP whose publication is still in progress (a drawer folding it into the set
    /// for the screen, which it has taken out meanwhile) is waited for, `PUBLISH_WAIT` at most, so it is committed too
    /// (the completed-view contract across a publication, review of #952), and with it the sets held for a later step
    /// (`later`), whose publication may be the one waited for. What is held after that is left out by the stopped
    /// steps (`discard`): RUN starts from new frames (ADR 0088 decision 7).
    pub fn commit_stopped(&self, edges: &mut [u64; 4], off: &mut (f64, f64)) -> Merged {
        let (gen, epoch, stamp) = {
            let s = lock(&self.view);
            (s.view.as_ref().map(|v| v.gen), s.stats, s.stamp)
        };
        let mut got = Merged::default();
        {
            let mut mb = Mail::lock(&self.mail);
            let end = Instant::now() + self.publish_wait;
            while mb.publishing > 0 {
                let left = end.saturating_duration_since(Instant::now());
                if left.is_zero() {
                    break;
                }
                #[cfg(test)]
                self.stop_waits.fetch_add(1, Ordering::Relaxed);
                let cv = mb.publication.clone();
                mb = cv.wait_timeout(mb, left).unwrap_or_else(std::sync::PoisonError::into_inner).0;
            }
        }
        // what is held for a later step, a batch the publication waited for held too, goes with the rest (`later`)
        self.release_later(None);
        let full = Mail::lock(&self.mail).full.take();
        let Some(mut a) = full else { return got };
        if Some(a.gen) == gen {
            self.commit(&a, &mut got, edges, off);
        } else {
            self.counters.exclude_from(&self.counters.drawing, Cause::ObsoleteView, a.frames);
        }
        a.deliver((epoch, stamp), &mut got);
        Mail::lock(&self.mail).keep(a);
        got
    }

    /// The whole batches of `a` published: their frames and latency into `got` (their statistics by their epoch,
    /// `Acc::deliver`), each batch accounted once against its own target (`Ledger::presented`), the frames counted used
    /// by the step, the trigger statistics added to `edges` and `off`.
    fn commit(&self, a: &Acc, got: &mut Merged, edges: &mut [u64; 4], off: &mut (f64, f64)) {
        for (x, y) in edges.iter_mut().zip(a.edges) {
            *x += y;
        }
        *off = (off.0 + a.off.0, off.1.max(a.off.1));
        got.frames += a.frames;
        got.triggered += a.triggered;
        got.oldest = oldest(got.oldest, a.oldest);
        got.target = a.records.iter().filter_map(|r| r.target).min();
        // on the frame loop, the step clock's writer: its snapshot is whole here
        if let Some(at) = self.steps.read() {
            a.records.iter().for_each(|r| self.pool.ledger().presented(Some(r), at.step));
        }
        // the step counts them used
        Counters::leave(&self.counters.drawing, a.frames);
    }
}

/// Empty maps for view `v` and statistics of epoch `epoch`, reusing `spare` when it has the size.
fn fresh_acc(spare: Option<Acc>, v: &View, epoch: u64) -> Acc {
    let mut a = match spare {
        Some(mut a) if a.dims() == v.dims() => {
            a.reset(v.gen);
            a
        }
        _ => Acc::new(v.gen, v.dims()),
    };
    a.used = std::array::from_fn(|c| v.m.ch[c].on);
    a.folds = crate::framestats::folds_for(&v.m);
    (a.epoch, a.stamp) = (epoch, v.m.hw_stamp);
    a
}

/// Empty maps to draw into with view `v` (from `spare` or the mailbox's), charged as a contribution first; None when
/// the ledger refuses that charge. A drawer's maps hold the frames of one batch (`stage`), their statistics count in
/// the batch's epoch `epoch` (`Batch::epoch`).
fn take_set(mail: &Mutex<Mail>, spare: &mut Option<Acc>, v: &View, epoch: u64) -> Option<Acc> {
    let mut mb = Mail::lock(mail);
    let charge = mb.ledger.charge(Owner::Contribution)?;
    let s = spare.take().or_else(|| mb.spare.pop());
    #[cfg(test)]
    {
        mb.sets += 1;
    }
    drop(mb);
    Some(Acc { charge: Some(charge), ..fresh_acc(s, v, epoch) })
}

/// A drawer done with batch `id`, with the maps it drew its frames into (`a`): staged under the batch, folded into
/// what the other drawers staged of it (`publish` into `Mail::staged`), before the drawer lets the batch go; once the
/// last holder has, the batch is whole and its maps go to the screen (`Batch`'s `Drop`). Returns maps for the next
/// set when it has some to spare.
fn stage(mail: &Mutex<Mail>, id: u64, mut a: Acc, counters: &Counters) -> Option<Acc> {
    if a.frames == 0 {
        a.release();
        return Some(a);
    }
    fold(mail, Some(id), a, counters)
}

/// A drawer's set of its own (`take_set`).
type TakeSet<'a> = &'a mut dyn FnMut() -> Option<Acc>;

/// Frames `r` of batch `b` (in `lease`) decoded into `f` and drawn, their per-frame measurements folded; returns how
/// many (the others are left out under `NoBuffer`). On the codes route a frame without per-frame measurements goes into
/// the batch's picture in bands (`Batch::bands`, from band `start` on: step 6), else into the drawer's own set `a`,
/// taken with `take` the first time one is needed. With the zoom on, the codes route draws the zoom picture from the
/// same words where it is dense too (step 9), else the frame is decoded for both pictures.
fn draw_range(
    b: &Batch,
    lease: &Lease,
    r: Range<usize>,
    v: &View,
    (a, take): (&mut Option<Acc>, TakeSet),
    f: &mut Frame,
    start: usize,
) -> usize {
    let (bytes, counters) = (lease.get().bytes(), b.counters);
    // a large frame, and every frame of a Dots view without per-frame measurements, is drawn from its read-out words
    // where the board has a view of them, and measured from them; into the batch's bands, lines and Dots, when there
    // are no per-frame measurements, the rest into a drawer's own set
    let banding = crate::framestats::folds_for(&v.m).is_empty();
    let (mut banded, mut drawn) = (bands::Counts::default(), 0);
    for i in r {
        let chunk = &bytes[i * b.fb..(i + 1) * b.fb];
        let lay = (chunk.len() >= CODES_MIN_BYTES || (banding && v.m.dots.yt()))
            .then(|| b.codes.as_ref().and_then(|c| c(chunk, f)))
            .flatten()
            // the zoom picture from the same words where it is dense (step 9); a sparse zoom decodes the frame
            .filter(|_| v.zoom.as_ref().is_none_or(|(zm, zw, _)| codes_route(zm, f, *zw).is_some()));
        if let Some(l) = &lay {
            let set = banding.then(|| codes_route(&v.m, f, v.w)).flatten().and_then(|_| b.bands(v));
            if let Some(set) = set {
                let st = Some(Stats { edges: &mut banded.edges, off: &mut banded.off });
                if let Some(t) =
                    codes_frame((v.w, v.h), &v.m, f, (chunk, l), st, |lanes| set.draw(lanes, start, v.m.dots.yt()))
                {
                    if let Some((zm, zw, zh)) = &v.zoom {
                        codes_frame((*zw, *zh), zm, f, (chunk, l), None, |lanes| {
                            set.draw_zoom(lanes, start, zm.dots.yt())
                        });
                    }
                    (banded.frames, banded.triggered, drawn) =
                        (banded.frames + 1, banded.triggered + t as u64, drawn + 1);
                    continue;
                }
            }
        }
        let Some(a) = own_set(a, take, b) else {
            counters.exclude_from(&counters.drawing, Cause::NoBuffer, 1);
            continue;
        };
        drawn += 1;
        if let Some(l) = &lay {
            let st = Stats { edges: &mut a.edges, off: &mut a.off };
            if let Some(t) = codes_rows(&mut a.ph, &v.m, f, (chunk, l), Some(st), &mut a.rows) {
                if let Some((zm, ..)) = &v.zoom {
                    codes_rows(&mut a.phz, zm, f, (chunk, l), None, &mut a.zrows);
                }
                a.triggered += t as u64;
                measure::fold(a, b, i, f, &measure::CodeSamples { bytes: chunk, lay: l }, &v.m, counters);
                a.frames += 1;
                continue;
            }
        }
        (b.decode)(chunk, f);
        let st = Stats { edges: &mut a.edges, off: &mut a.off };
        a.triggered += draw_rows(&mut a.ph, &v.m, f, Some(st), &mut a.rows) as u64;
        if let Some((zm, ..)) = &v.zoom {
            draw_rows(&mut a.phz, zm, f, None, &mut a.zrows);
        }
        measure::fold(a, b, i, f, &*f, &v.m, counters);
        a.frames += 1;
    }
    if banded.frames > 0 {
        b.bands(v).expect("the frames were drawn into them").count(&banded);
    }
    drawn
}

/// The drawer's own set `a` to draw frames of batch `b` into, taken with `take` the first time (None: the ledger
/// refused it).
fn own_set<'a>(a: &'a mut Option<Acc>, take: TakeSet, b: &Batch) -> Option<&'a mut Acc> {
    if a.is_none() {
        *a = take();
    }
    let a = a.as_mut()?;
    a.oldest = oldest(a.oldest, Some(b.fed));
    a.note(b.record.as_ref());
    Some(a)
}

/// Frames `r` of batch `b` (in `lease`) decoded into `f`, their screen records as `wave::hw_record` makes them folded
/// into one run (`average::Run`) for the software Average of view `v`; None without frames. Where the record's points
/// are the linear interpolation of the samples (in Average at any density down to half a point a sample), they are
/// folded as they are worked out, with `wave::resample`'s expressions, without the record.
fn average_range(b: &Batch, lease: &Lease, r: Range<usize>, v: &View, f: &mut Frame) -> Option<average::Run> {
    let bytes = lease.get().bytes();
    let mut run = average::Run::new(b.seq0 + r.start as u64, v.m.avg_count, v.gen);
    for i in r {
        let chunk = &bytes[i * b.fb..(i + 1) * b.fb];
        // from the read-out words where the board has a view of them (`average_codes`): the same run
        let lay = b.codes.as_ref().and_then(|c| c(chunk, f));
        if lay.is_some_and(|l| average_codes::fold(&mut run, f, &v.m, chunk, &l)) {
            continue;
        }
        (b.decode)(chunk, f);
        average_frame(&mut run, f, &v.m);
    }
    (run.frames > 0).then_some(run)
}

/// A worker (number `k`): claims frames of each batch until none are left, draws them into the batch's picture in
/// bands (from band `k` on) or into maps of its own, which it then stages under the batch (`stage`), and notes what
/// its frames cost (`Cost`).
fn work(rx: Receiver<Arc<Batch>>, view: &Mutex<ViewState>, mail: &Mutex<Mail>, cost: &Mutex<Cost>, k: usize) {
    let mut f = Frame::default();
    let mut spare: Option<Acc> = None;
    while let Ok(b) = rx.recv() {
        let (v, stamp) = {
            let s = lock(view);
            (s.view.clone(), s.stamp)
        };
        let Some(v) = v.filter(|_| b.stamp >= stamp) else {
            // older settings or no fast path: the frames are dropped (counted when the batch goes)
            while let Some((r, _)) = b.claim(b.frames.max(1)) {
                b.counters.exclude_from(&b.counters.drawing, Cause::ObsoleteView, r.len() as u64);
            }
            continue;
        };
        // the software Average: the frames folded in runs, for the UI to apply in order (no maps)
        if v.m.acq == AcqMode::Average {
            let (t, mut drawn) = (std::time::Instant::now(), 0);
            let ledger = Mail::lock(mail).ledger.clone();
            while let Some((r, lease)) = b.claim(AVG_CLAIM) {
                let r = b.admitted(r, v.gen);
                // charged before it is folded: funded with the batch, else now; refused (the screen took none for a
                // while), its frames are left out
                let Some(charge) = lock(&b.runs).pop().or_else(|| ledger.charge(Owner::Contribution)) else {
                    b.counters.exclude_from(&b.counters.drawing, Cause::NoBuffer, r.len() as u64);
                    continue;
                };
                drawn += r.len();
                match average_range(&b, &lease, r, &v, &mut f) {
                    Some(run) => Mail::lock(mail).avg.push((run, charge)),
                    None => charge.release(),
                }
            }
            if drawn > 0 {
                lock(cost).note(
                    (v.gen, Some(Kind::of(&v)), b.fb as u64),
                    drawn,
                    t.elapsed().as_nanos().min(u64::MAX as u128) as u64,
                );
            }
            continue;
        }
        // the maps only when a frame is drawn outside the batch's bands (`draw_range`); the cost counts the drawing,
        // not the time `take_set` took
        let (mut a, mut ns, mut took, mut drawn) = (None, 0u64, 0u64, 0);
        while let Some((r, lease)) = b.claim(CLAIM) {
            let r = b.admitted(r, v.gen);
            if r.is_empty() {
                continue;
            }
            let take: TakeSet = &mut || {
                let t = std::time::Instant::now();
                let s = take_set(mail, &mut spare, &v, b.epoch);
                took += t.elapsed().as_nanos().min(u64::MAX as u128) as u64;
                s
            };
            let t = std::time::Instant::now();
            drawn += draw_range(&b, &lease, r, &v, (&mut a, take), &mut f, k);
            ns += t.elapsed().as_nanos().min(u64::MAX as u128) as u64;
        }
        // staged before the batch goes: once its last holder lets it go, its frames go to the screen whole
        if let Some(s) = a.and_then(|a| stage(mail, b.id, a, b.counters)) {
            spare = Some(s);
        }
        if drawn > 0 {
            lock(cost).note((v.gen, Some(Kind::of(&v)), b.fb as u64), drawn, ns.saturating_sub(took));
        }
    }
}

/// Workers where the cores are all alike (the host): two.
const WORKERS: usize = 2;

/// The workers on: the source is the hardware (`Ui::step`). The other sources (demo, replay, live, SIM) put their
/// records on the screen without the queue of hardware frames, and start no workers.
static ENABLED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
/// The workers, started the first time the hardware is the source and kept afterwards.
static PIPE: OnceLock<Pipe> = OnceLock::new();

/// The workers on or off while the scope runs (`ENABLED`). Off: they stay, idle, and forget their view, so no frame
/// of the old settings is merged when they come on again; their deposits are left out. A set a drawer hands on after
/// that stays in flight while another source runs, until the first step with the hardware drops it (another view).
pub fn set_enabled(on: bool) {
    crate::board::pipe::register(workers);
    crate::scanout::register(presentation);
    let was = ENABLED.swap(on, std::sync::atomic::Ordering::Relaxed);
    if was && !on {
        if let Some(p) = PIPE.get() {
            p.set_view(None, 0, 0);
            p.discard(true, true);
        }
    }
}

#[cfg(test)]
thread_local! {
    /// tests: `pipe` is None on this thread, whatever another test's screen switched on (`keep_out`)
    static OUT: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// tests: the pipe `pipe` gives this thread whatever the source (`own`)
    static OWN: std::cell::Cell<Option<&'static Pipe>> = const { std::cell::Cell::new(None) };
}

/// Gives the calling thread `p` as its pipe (tests: one with counters of its own, for the screen's steps) while the
/// guard lives; the guard puts back what was before.
#[cfg(test)]
pub fn own(p: &'static Pipe) -> Own {
    Own(OWN.with(|o| o.replace(Some(p))))
}

/// The guard of `own`: the thread's pipe before it.
#[cfg(test)]
pub struct Own(Option<&'static Pipe>);

#[cfg(test)]
impl Drop for Own {
    fn drop(&mut self) {
        OWN.with(|o| o.set(self.0));
    }
}

/// Keeps the calling thread out of the workers (tests) while the guard lives: an acquisition loop run by a test must not
/// feed the workers of another test's screen, which counts the records they draw. The guard puts back what was before
/// when it is dropped, a panic included.
#[cfg(test)]
pub fn keep_out() -> KeepOut {
    KeepOut(OUT.with(|o| o.replace(true)))
}

/// The guard of `keep_out`: the thread's setting before it.
#[cfg(test)]
pub struct KeepOut(bool);

#[cfg(test)]
impl Drop for KeepOut {
    fn drop(&mut self) {
        OUT.with(|o| o.set(self.0));
    }
}

/// The pipe while the source is the hardware (started on first use), else None.
pub fn pipe() -> Option<&'static Pipe> {
    #[cfg(test)]
    if OUT.with(|o| o.get()) {
        return None;
    }
    #[cfg(test)]
    if let Some(p) = OWN.with(|o| o.get()) {
        return Some(p);
    }
    if !ENABLED.load(std::sync::atomic::Ordering::Relaxed) {
        return None;
    }
    Some(PIPE.get_or_init(|| Pipe::start(crate::placement::little_count().unwrap_or(WORKERS), true, counters())))
}

/// The ledger of the pipe once it was started, without starting it: the outputs charge their scan-out buffers in it
/// (scanout.rs, `scanout::register`).
fn presentation() -> Option<Arc<dyn crate::scanout::Charges>> {
    PIPE.get().map(|p| Arc::new(ledger::Presentation(p.pool.ledger().clone())) as Arc<dyn crate::scanout::Charges>)
}

/// `pipe` as the acquisition thread sees it (`board::pipe::workers`).
fn workers() -> Option<&'static dyn crate::board::pipe::Workers> {
    pipe().map(|p| p as &dyn crate::board::pipe::Workers)
}

/// The workers for the acquisition thread (`board::pipe`): the methods above, the thread's helper state made on its
/// first use.
impl crate::board::pipe::Workers for Pipe {
    fn accepting(&self) -> bool {
        Pipe::accepting(self)
    }
    fn admits_newest(&self, f: &Frame) -> Option<u64> {
        Pipe::admits_newest(self, f)
    }
    fn admit(&self, ask: crate::board::pipe::Ask) -> Option<(u32, crate::board::pipe::Reservation)> {
        Pipe::admit(self, ask).map(|(n, r)| (n, crate::board::pipe::Reservation::new(Box::new(r))))
    }
    fn blocked(&self) {
        self.pool.ledger().block();
    }
    fn lent(&self) -> usize {
        Pipe::lent(self)
    }
    fn teardown(&self) -> Result<(), usize> {
        Pipe::teardown(self)
    }
    fn retain(&self) -> crate::board::pipe::Retain {
        use crate::board::pipe::Retain;
        match self.pool.ledger().charge(Owner::Retained) {
            Some(c) => Retain::Charged(Box::new(c)),
            None => Retain::Refused(self.counters),
        }
    }
    fn take_buffer(&self) -> Option<Box<dyn Any + Send>> {
        Pipe::take_buffer(self)
    }
    fn feed(&self, b: crate::board::pipe::Feed) {
        self.feed_board(b);
    }
    fn help(&self, h: &mut crate::board::pipe::Helper) -> bool {
        own_helper(h).is_some_and(|h| Pipe::help(self, h))
    }
    fn frame_ns(&self) -> Option<u64> {
        lock(&self.cost).per_frame(lock(&self.view).gen, None, 0)
    }
    fn view_gen(&self) -> Option<u64> {
        Some(lock(&self.view).gen)
    }
    fn help_done(&self, h: &mut crate::board::pipe::Helper) {
        if let Some(h) = own_helper(h) {
            Pipe::help_done(self, h);
        }
    }
}

/// The helper state in the acquisition thread's keeping, made the first time.
fn own_helper(h: &mut crate::board::pipe::Helper) -> Option<&mut Helper> {
    h.0.get_or_insert_with(|| Box::new(Helper::default())).downcast_mut::<Helper>()
}

/// A batch a test holds as a worker would (`Pipe::feed_held`).
#[cfg(test)]
pub struct Held(Arc<Batch>);

#[cfg(test)]
impl Held {
    /// Every frame of it claimed: the holder may let it go, and its last drawer completes it (the barrier).
    pub fn claimed(&self) -> bool {
        self.0.next.load(Ordering::Relaxed) >= self.0.frames
    }
}

/// Tests (the live run, `Pipe::feed_held`): a pipe without worker threads counting into `counters`, on a step clock of
/// its own that is never published, so no batch has a target and the board's fill follows its rule.
#[cfg(test)]
pub fn start_held(counters: &'static Counters) -> &'static Pipe {
    let mut p = Pipe::start(0, false, counters);
    p.steps = Box::leak(Box::new(crate::pacing::Steps::new()));
    Box::leak(Box::new(p))
}

/// The pipe with `n` workers for the tests of the frame loop in batch mode (the first call decides).
#[cfg(test)]
pub fn start_for_tests(n: usize) -> &'static Pipe {
    PIPE.get_or_init(|| Pipe::start(n, false, counters()))
}

/// The status line's word for the workers (`pipeline ...` of `:SYSTem:STATe?`): `Batch` while they draw the
/// hardware's batches, `Off` with another source.
pub fn status() -> &'static str {
    if ENABLED.load(std::sync::atomic::Ordering::Relaxed) {
        "Batch"
    } else {
        "Off"
    }
}

pub mod average;
use average::average_frame;
mod average_codes;

#[cfg(test)]
mod tests;

#[cfg(test)]
mod grant_tests;
