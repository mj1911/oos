// Copyright (C) 2026 dekajoule
// SPDX-License-Identifier: GPL-2.0-or-later

//! A frame of the hardware made into a screen record: software trigger near the hardware trigger point, then the
//! screen window. Board-neutral: it works on frames in volts.

use super::samples::Samples;
use crate::board::{Board, Frame};
use crate::model::*;
use crate::platform::Platform;
use oos_dsp::edges::near::EdgeSeek;
use std::ops::Range;
use std::sync::Arc;

/// The level the software trigger looks for on the samples of the source: the set level, and with AC or LF-reject
/// trigger coupling the level around the mean of the frame (the TPU filters the mean out before its comparators,
/// trigger.md 2.5; the frame holds the signal as the channel's own coupling gives it). At most 4096 samples of the
/// frame enter the mean.
pub fn sw_trig_level(m: &Model, f: &Frame) -> f32 {
    m.trig_level + trig_mean(m, &f.ch[m.trig_src.min(NCH - 1)])
}

/// What the trigger's coupling takes off the source `v` before its comparators: with AC or LF-reject the mean (at most
/// 4096 samples of `v`), else nothing. The trigger level is set from there (`sw_trig_level`, level 50 %). Verified on
/// the unit: AC and LF reject remove the DC and their level counts from the filtered signal (trigger.md 2.5,
/// 2026-11-13); level 50 % from this mean fires on a 0 to 2 V square, from the middle in volts it did not (#279,
/// 2026-11-20). That the removed part is the mean over the record is assumed.
pub fn trig_mean(m: &Model, v: &[f32]) -> f32 {
    match m.trig_coupling() {
        TrigCoup::Ac | TrigCoup::LfReject => {
            let step = (v.len() / 4096).max(1);
            let (sum, n) = v
                .iter()
                .step_by(step)
                .filter(|y| y.is_finite())
                .fold((0.0f64, 0u32), |(s, n), &y| (s + y as f64, n + 1));
            if n > 0 {
                (sum / n as f64) as f32
            } else {
                0.0
            }
        }
        TrigCoup::Dc | TrigCoup::HfReject => 0.0,
    }
}

/// Whether the trigger's coupling filters the source before its comparators (AC, LF reject): the software level then
/// only comes close to the one the hardware decided on (`trig_mean`).
pub fn trig_filtered(m: &Model) -> bool {
    matches!(m.trig_coupling(), TrigCoup::Ac | TrigCoup::LfReject)
}

/// The screen column of the trigger's near window (`oos_dsp::edges::near::near_col`). The workers
/// (`drawpipe::refine_edge`) and the record path (`edge_near`: `to_record`, the sparse path, the record read again in
/// STOP) take this one window, whatever each smooths to (a column of the map drawn into, one of the record's points)
/// and whatever the size of that map; the board's played window keeps it as its margins
/// (`board::policy::compress::crop_margin`).
pub use oos_dsp::edges::near::near_col;

/// Whether the software trigger of frame `f` takes an edge only in the near window of the hardware point
/// (`EdgeSeek::near`) instead of up to half a screen: the one rule of the record path (`edge_near`) and the fast path
/// (`drawpipe::refine_edge`, trigger.md 7). With AC or LF-reject coupling (`trig_filtered`) a farther crossing of the
/// software level is not the one the comparators fired on; the raw window of a deep record holds millions of samples;
/// an edge trigger on a frame read at the full rate (`Frame::full_rate`) fired on the sample at the hardware point; an
/// edge trigger on a cropped frame of the live compression (`compress::cropped`, which compresses only under an edge
/// trigger) holds that window and the screen, and no more (`board::policy::compress::crop_margin`): an edge farther
/// away would move the screen past the crop. Other trigger types keep their search, as they fire at the end of their
/// condition.
pub fn trig_near_only(m: &Model, f: &Frame) -> bool {
    let edge = m.trig_type == TrigType::Edge;
    trig_filtered(m) || crate::deepmeas::deep_raw_frame(f) || (edge && (f.full_rate || crate::compress::cropped(f)))
}

/// Whether the hardware trigger point of frame `f` stands as its trigger where the samples show no edge (trigger.md 7):
/// a filtered trigger path (coupling) can fire there, a deep raw window counts as triggered, and where only the near
/// window counts every frame of Normal and Single was triggered (in Auto a frame read at the full rate may come from
/// the timeout). For `edge_near` and `drawpipe::refine_edge`.
pub fn trig_point_stands(m: &Model, f: &Frame) -> bool {
    m.trig_coupling() != TrigCoup::Dc
        || crate::deepmeas::deep_raw_frame(f)
        || trig_near_only(m, f) && m.trig_mode != TrigMode::Auto
}

/// The software trigger of `to_record`: the event nearest the hardware trigger point as a fractional sample index
/// of `f`, None without one (or in roll and scan).
pub fn trigger_point(f: &Frame, m: &Model, n: usize, window: f64, t_first: f64) -> Option<f64> {
    trigger_point_in(f, f, m, n, window, t_first)
}

/// `trigger_point` of the frame `f` (its fields) with the samples `s` of its channels: the decoded frame, or its
/// read-out words decoded only where the search reads them (`drawpipe`). The same samples give the same answer.
pub fn trigger_point_in(
    f: &Frame,
    s: &(impl Samples + ?Sized),
    m: &Model,
    n: usize,
    window: f64,
    t_first: f64,
) -> Option<f64> {
    // the software trigger looks only around the hardware trigger point: searching whole 100 k-point frames for
    // every record cost most of the frame time; the video trigger counts fields and keeps the whole frame
    let len = (0..NCH).map(|c| s.len(c)).max().unwrap_or(0);
    let screen = (window / f.dt).ceil() as usize;
    // the hardware trigger already put the event near `pre`: look a tenth of a screen around it, plus the time the
    // trigger condition needs before its decision (pulse widths, timeouts, Nth-edge idle time)
    let near = (screen / 10).max(2000);
    let span = (crate::trig::span(m) / f.dt).ceil().max(0.0) as usize;
    let (lo, hi) = if m.trig_type == TrigType::Video {
        (0, len)
    } else {
        (f.pre.saturating_sub(near + span), (f.pre + near).min(len))
    };
    // samples lo..hi of each channel that holds them, read only where a search needs them
    let windows = |lo: usize, hi: usize| -> [std::borrow::Cow<'_, [f32]>; NCH] {
        std::array::from_fn(|c| if s.len(c) < hi || lo >= hi { Default::default() } else { s.window(c, lo..hi) })
    };
    // the hysteresis of the hardware comparators (0.3 div, trigger.md 2.3): with less, noise on an edge of the other
    // direction counts as an edge, and a slow noisy sine is drawn now on one, now on the other edge
    let hyst: [f32; NCH] = std::array::from_fn(|c| m.trig_hyst_div() * m.ch[c].volts_per_div());
    // plain edge trigger on a channel
    let plain = m.trig_type == TrigType::Edge
        && m.trig_line().is_none()
        && !f.roll
        && !f.scan
        && f.fixed_ti.is_none()
        && s.len(m.trig_src) > 1;
    let smooth = plain.then(|| edge_near_in(f, s, m, n, window, t_first)).flatten();
    let found = if let Some(t) = f.fixed_ti {
        // read again in STOP: the trigger of the record as it was shown
        Some(t)
    } else if f.roll || f.scan {
        None
    } else if smooth.is_some() || plain && trig_near_only(m, f) {
        // the near window alone (`trig_near_only`): without an edge there, none farther away either
        smooth
    } else if let Some(n) = m.trig_line() {
        // the hardware trigger on an LA line: the analog samples cannot refine it. Without any edge on the line the
        // frame came from the auto trigger.
        f.la.as_ref().filter(|l| crate::logic::line_moves(l, n)).map(|_| f.pre as f64)
    } else if m.bus_on_la() {
        // the matching field nearest the hardware trigger: the record moves to it, as with the channels
        f.la.as_ref().and_then(|l| {
            let p = crate::trig::decode_la(m, &l.words, l.dt).ok()?;
            let t = crate::trig::points(m, &p)
                .into_iter()
                .map(|t1| l.t0 + t1 * l.dt)
                .min_by(|a, b| a.abs().total_cmp(&b.abs()))?;
            Some(f.pre as f64 + t / f.dt)
        })
    } else if m.pat_on_la() {
        // a pattern over D lines: as above; the frame counts as triggered when the pattern occurs in it
        f.la.as_ref().filter(|l| crate::logic::pattern_at(&l.words, &m.pat_la, 0).is_some()).map(|_| f.pre as f64)
    } else {
        let wins = windows(lo, hi);
        // the protocol trigger decodes the frame: samples in turn (Peak detect) are read by the means of neighbours,
        // as the decoder reads the record (`Record::alternates`)
        let means: [Option<Vec<f32>>; NCH] = std::array::from_fn(|c| {
            (m.trig_type == TrigType::Bus && frame_peak(f, m)).then(|| crate::trig::pair_means(&wins[c]))
        });
        let refs: [&[f32]; NCH] = std::array::from_fn(|c| means[c].as_deref().unwrap_or(&wins[c]));
        let inp = oos_dsp::trigger::Input { ch: refs, dt: f.dt, hyst };
        let usable = m.trig_channels().iter().enumerate().all(|(c, &u)| !u || !refs[c].is_empty());
        if !usable {
            return None;
        }
        // nearest the hardware trigger among the events that leave the screen window inside the frame: the frame holds
        // little more than the window, and a noisy slow edge can cross the level far from `pre`
        let (first, last) = (-t_first / f.dt, len as f64 - 1.0 - (t_first + window) / f.dt);
        let fits = |t: &f64| first > last || (first..=last).contains(t);
        let nearest = |a: &f64, b: &f64| (a - f.pre as f64).abs().total_cmp(&(b - f.pre as f64).abs());
        let all: Vec<f64> = crate::trig::find_all(m, &inp).into_iter().map(|t| t + lo as f64).collect();
        all.iter().copied().filter(fits).min_by(nearest).or_else(|| {
            // nothing of the set kind near `pre`: the hardware can fire on the other edge of a clean signal, so look
            // up to half a screen around it (edge trigger only, the others have their own time conditions)
            if m.trig_type != TrigType::Edge || near >= screen / 2 {
                return all.first().map(|_| f.pre as f64);
            }
            let (lo2, hi2) = (f.pre.saturating_sub(screen / 2), (f.pre + screen / 2).min(len));
            let wins2 = windows(lo2, hi2);
            let inp2 = oos_dsp::trigger::Input { ch: std::array::from_fn(|c| &wins2[c][..]), dt: f.dt, hyst };
            let wide: Vec<f64> = crate::trig::find_all(m, &inp2).into_iter().map(|t| t + lo2 as f64).collect();
            wide.iter()
                .copied()
                .filter(fits)
                .min_by(nearest)
                .or_else(|| (!all.is_empty() || !wide.is_empty()).then_some(f.pre as f64))
        })
    };
    found
}

/// The plain edge trigger on a channel, for `trigger_point` and the sparse path: the edge of the set direction nearest
/// the hardware point, on the signal smoothed to one screen point (fastdraw::edge_smooth; the hardware point is not
/// always on the right edge, trigger.md 8), with the hysteresis of the hardware comparators. None without one. With AC
/// or LF-reject coupling, on the raw window of a deep record and on a frame read at the full rate only the near window
/// counts (`trig_near_only`; `EdgeSeek::near` with `near_col`, the window of the fast path's `drawpipe::refine_edge`);
/// without an edge there the hardware point stands (trigger.md 7), for a full-rate frame in Auto not: it may be a frame
/// of the timeout.
pub fn edge_near(f: &Frame, m: &Model, n: usize, window: f64, t_first: f64) -> Option<f64> {
    edge_near_in(f, f, m, n, window, t_first)
}

/// `edge_near` of the frame `f` with the samples `s` of its channels (`trigger_point_in`).
fn edge_near_in(f: &Frame, s: &(impl Samples + ?Sized), m: &Model, n: usize, window: f64, t_first: f64) -> Option<f64> {
    let len = (0..NCH).map(|c| s.len(c)).max().unwrap_or(0);
    let screen = (window / f.dt).ceil() as usize;
    let hyst = m.trig_hyst_div() * m.ch[m.trig_src].volts_per_div();
    let col = (window / n as f64 / f.dt).floor().clamp(1.0, 256.0) as usize;
    let (rising, either) = (m.slope != Slope::Fall, m.slope == Slope::Either);
    // the screen window stays inside the frame where it can
    let (first, last) = (-t_first / f.dt, len as f64 - 1.0 - (t_first + window) / f.dt);
    let fits = |t: f64| first > last || (first..=last).contains(&t);
    // `sw_trig_level` of the samples
    let level = m.trig_level + s.trig_mean(m, m.trig_src.min(NCH - 1));
    let seek = EdgeSeek::new(level, hyst, rising, either, screen / 2, col);
    // a crossing of the software level far from the hardware point is not the one a filtered path or a full-rate read
    // fired on (moving there made the trace jump, and STOP kept that origin); a deep raw window holds millions of
    // samples, of which the wide search read up to half a screen when no edge was near
    let near_only = trig_near_only(m, f);
    let narrow = seek.near(near_col(window / f.dt));
    let mut refine = |seek| s.edge_smooth_near(m.trig_src, f.pre, seek, &fits);
    let (found, any) = refine(if near_only { narrow } else { seek });
    // the only crossing nearby is of the other slope: the hardware fired on it, the trace would draw mirrored; the fast
    // path rejects the frame the same way (`drawpipe::refine_edge`)
    let near = |t: f64| (t - f.pre as f64).abs() <= (col + 16) as f64;
    if other_slope(m, (rising, either), near_only, (seek, narrow), (found, any), near, &mut refine) {
        return None;
    }
    found.or(trig_point_stands(m, f).then_some(f.pre as f64))
}

/// Whether the hardware fired on the other slope: no edge of the set direction (`e` None) where the search looked, but
/// one of the other direction. In Normal and Single every frame was triggered, so one within half a screen is the one
/// it fired on (on a slow slope the comparator fires hundreds of samples from the level crossing, #580); in Auto only
/// one at the trigger point (`near`), as a frame of the timeout has no edge of its own. `seek` is the wide search,
/// `narrow` its near window, `(e, any)` the result of the one `near_only` chose; `refine` runs a search. Shared by
/// `edge_near` and `drawpipe::refine_edge`.
pub fn other_slope(
    m: &Model,
    (rising, either): (bool, bool),
    near_only: bool,
    (seek, narrow): (EdgeSeek, EdgeSeek),
    (e, any): (Option<f64>, Option<oos_dsp::edges::Edge>),
    near: impl Fn(f64) -> bool,
    refine: &mut impl FnMut(EdgeSeek) -> (Option<f64>, Option<oos_dsp::edges::Edge>),
) -> bool {
    let triggered_frame = m.trig_mode != TrigMode::Auto;
    let other = |(e, any): (Option<f64>, Option<oos_dsp::edges::Edge>)| {
        e.is_none() && !either && any.is_some_and(|n| n.rising != rising && (triggered_frame || near(n.t)))
    };
    // the near search saw the near window only, where the comparators of a slow slope need not arm: a crossing of the
    // other direction there (without hysteresis) is decided as on the wide search, over half a screen
    if near_only {
        e.is_none()
            && !either
            && refine(EdgeSeek { hyst: 0.0, rising: !rising, ..narrow }).0.is_some()
            && other(refine(seek))
    } else {
        other((e, any))
    }
}

/// Whether the samples of frame `f` are minimum and maximum in turn: taken in Peak detect below the full rate (at the
/// full rate there is nothing to detect over). A frame is turned into a record with the mode it was taken in; its
/// record keeps it (`Record::peak`), and a stopped capture is read again by that (`Taken::of`), whatever the mode is
/// now.
pub fn frame_peak(f: &Frame, m: &Model) -> bool {
    m.acq == AcqMode::Peak && 1.0 / f.dt < m.max_srate() * 0.999
}

/// Whether frame `f`, taken under `m`, is point-sampled at any number of samples a point instead of folded into min/max
/// pairs: a frame of samples in the software Average, not an envelope (FPGA compression) and not one the FPGA averaged
/// (`Frame::hw_avg`, which the software average leaves alone and which keeps its pairs). Its record keeps it
/// (`Record::point_sampled`): a stopped capture is drawn again in the mode it was taken in, whatever the mode is now.
pub fn avg_points(f: &Frame, m: &Model) -> bool {
    m.acq == AcqMode::Average && !f.envelope && !f.hw_avg
}

/// How the acquisition behind a frame was taken, for reading the frame again (`resample`): whether a trigger was found
/// in it, whether it is point-sampled (`avg_points`), and whether its samples are minimum and maximum in turn
/// (`frame_peak`).
#[derive(Clone, Copy, Debug)]
pub struct Taken {
    pub triggered: bool,
    pub points: bool,
    pub peak: bool,
}

impl Taken {
    /// Frame `f` taken now, under `m`.
    pub fn now(f: &Frame, m: &Model, triggered: bool) -> Taken {
        Taken { triggered, points: avg_points(f, m), peak: frame_peak(f, m) }
    }

    /// As record `rec` was taken, whatever the mode is now.
    pub fn of(rec: &crate::wave::Record) -> Taken {
        Taken { triggered: rec.triggered, points: rec.point_sampled, peak: rec.peak }
    }
}

/// The points of record `rec` (taken under `m`) as what qualifies an acquisition by its extremes reads them, the zone
/// trigger: where `rec` point-samples a dense frame (`Record::point_sampled`), the min/max pairs of the same samples at
/// the same trigger point and window, as a record taken in Normal holds them, so a pulse between two point samples is
/// still seen; else its own points. Only the picture and the fold of the Average take the point samples.
pub fn extremes<'a>(rec: &'a crate::wave::Record, m: &Model) -> std::borrow::Cow<'a, [Vec<f32>; NCH]> {
    let n = rec.ch.iter().map(Vec::len).max().unwrap_or(0);
    match rec.raw.as_ref() {
        Some(raw) if rec.point_sampled && n > 0 && rec.dt / raw.frame.dt >= 2.0 => {
            // the trigger point as the redraw in STOP finds it again from the window (`captured_record_view`)
            let ti = raw.i0 as f64 - raw.t0 / raw.frame.dt;
            let taken = Taken { points: false, ..Taken::of(rec) };
            std::borrow::Cow::Owned(resample(&raw.frame, m, n, rec.dt * n as f64, rec.t0, ti, taken).ch)
        }
        _ => std::borrow::Cow::Borrowed(&rec.ch),
    }
}

/// Whether the fast display path draws frame `f` from its screen record (`to_record`) rather than from its samples:
/// in High res each point is the mean of the samples behind it, and a Peak detect frame below the full rate holds
/// minimum and maximum in turn (`frame_peak`), which are drawn as the record's pairs. Peak at the full rate holds plain
/// samples.
pub fn drawn_as_record(f: &Frame, m: &Model) -> bool {
    m.acq == AcqMode::HiRes || frame_peak(f, m)
}

/// What the kept places of `places` were worked out for: `t_first`, `dt` and the sample interval as bits, and the
/// number of points.
type PlacesKey = (u64, u64, u64, usize);

thread_local! {
    /// `(t_first + k * dt) / sample_dt` for k < n, and what it was worked out for
    static PLACES: std::cell::RefCell<(PlacesKey, Vec<f64>)> = const { std::cell::RefCell::new(((0, 0, 0, 0), Vec::new())) };
}

/// `f(u)` with `u[k] = (t_first + k * dt) / sample_dt` for k < n: the places in samples of the points of a screen
/// record before the trigger point is added, the same for every frame of a view, so worked out once a view and kept
/// per thread. `ti + u[k]` is the same value, bit for bit, as `ti + (t_first + k * dt) / sample_dt`.
pub fn places<R>(t_first: f64, dt: f64, sample_dt: f64, n: usize, f: impl FnOnce(&[f64]) -> R) -> R {
    PLACES.with(|pl| {
        let mut pl = pl.borrow_mut();
        let key = (t_first.to_bits(), dt.to_bits(), sample_dt.to_bits(), n);
        if pl.0 != key || pl.1.len() != n {
            pl.1.clear();
            pl.1.extend((0..n).map(|k| (t_first + k as f64 * dt) / sample_dt));
            pl.0 = key;
        }
        f(&pl.1)
    })
}

/// Turns the latest frame into a screen record: software trigger (oos-dsp) closest to the hardware trigger point,
/// then the screen window (`n` points over `window` s from `t_first` relative to the trigger) by linear interpolation.
pub fn to_record(f: &Arc<Frame>, m: &Model, n: usize, window: f64, t_first: f64) -> crate::wave::Record {
    let (ti, found) = record_ti(f, m, n, window, t_first);
    resample(f, m, n, window, t_first, ti, Taken::now(f, m, found))
}

/// The trigger point of `to_record` as a fractional sample index of `f`, and whether the software trigger found one.
fn record_ti(f: &Frame, m: &Model, n: usize, window: f64, t_first: f64) -> (f64, bool) {
    let found = trigger_point(f, m, n, window, t_first);
    // roll: right-aligned like a chart recorder, the start of the stream may be left of the buffer (blank)
    let ti = if f.roll {
        let len = f.ch.iter().map(|v| v.len()).max().unwrap_or(0) as f64;
        len - 1.0 - (window / 2.0) / f.dt
    } else if f.scan {
        // scan: point 0 at the left edge of the screen
        -t_first / f.dt
    } else {
        found.unwrap_or(f.pre as f64)
    };
    (ti, found.is_some())
}

thread_local! {
    /// The points of `draw_record`, kept per thread
    static POINTS: std::cell::RefCell<[Vec<f32>; NCH]> = std::cell::RefCell::new(Default::default());
}

/// Frame `f` drawn into `ph` with weight `wgt` as its screen record (`to_record` with 3600 points over the screen, then
/// `Phosphor::draw_ex` of each channel that is on), as the fast path draws a frame it does not draw from its samples
/// (`drawn_as_record`): the same points and pixels, without a copy of the frame and a record around them (the points
/// go into buffers kept per thread). Returns whether the software trigger found the frame's trigger; `drew[c]` gets
/// the rows of channel `c`'s map it drew.
pub fn draw_record(ph: &mut super::Phosphor, m: &Model, f: &Frame, wgt: u16, drew: &mut [Range<usize>; NCH]) -> bool {
    let n = crate::sparse::POINTS;
    let window = m.time_per_div() as f64 * HDIV as f64;
    let t_first = m.delay as f64 - window / 2.0;
    let (ti, found) = record_ti(f, m, n, window, t_first);
    POINTS.with(|p| {
        let p = &mut *p.borrow_mut();
        let pairs = points_into(f, m, (n, window, t_first), ti, Taken::now(f, m, found), p);
        for c in (0..NCH).filter(|&c| m.ch[c].on && !p[c].is_empty()) {
            let view = (m.time_per_div(), m.delay);
            drew[c] = ph.draw_ex(c, m, view, t_first, window / n as f64, &p[c], wgt, None, pairs);
        }
    });
    found
}

/// Rebuild a display window from the retained acquisition without retriggering.
/// `ti` is the original accepted trigger's fractional sample index.
pub fn resample(
    f: &Arc<Frame>,
    m: &Model,
    n: usize,
    window: f64,
    t_first: f64,
    ti: f64,
    taken: Taken,
) -> crate::wave::Record {
    let len = f.ch.iter().map(|v| v.len()).max().unwrap_or(0);
    let dt = window / n.max(1) as f64;
    let peak = taken.peak;
    let mut ch: [Vec<f32>; NCH] = Default::default();
    let pairs = points_into(f, m, (n, window, t_first), ti, taken, &mut ch);
    // the frame's samples inside the screen window
    let i0 = ((ti + t_first / f.dt).floor().max(0.0) as usize).min(len);
    let i1 = ((ti + (t_first + window) / f.dt).ceil().max(0.0) as usize).min(len);
    // Keep the acquisition even for a window outside it: navigation can return.
    let raw = (len > 1).then(|| crate::wave::Raw {
        frame: f.clone(),
        i0,
        i1: i1.max(i0),
        t0: (i0 as f64 - ti) * f.dt,
        conditioned: true,
    });
    // LA: the same shift as the analog record (software trigger at `ti` instead of the hardware point `pre`)
    let la = f.la.as_ref().map(|l| crate::logic::LaRec { t0: l.t0 - (ti - f.pre as f64) * f.dt, ..l.clone() });
    let input = if f.envelope {
        crate::wave::SampleKind::Envelope
    } else if peak {
        crate::wave::SampleKind::Peak
    } else if m.acq == AcqMode::HiRes {
        crate::wave::SampleKind::HiRes
    } else {
        crate::wave::SampleKind::Raw
    };
    let (triggered, point_sampled) = (taken.triggered, taken.points);
    crate::wave::Record {
        t0: t_first,
        dt,
        ch,
        triggered,
        partial: f.partial,
        raw,
        la,
        pairs,
        peak,
        point_sampled,
        input,
    }
}

/// The points of `resample`: `n` points over `window` s from `t_first` relative to the trigger at sample `ti` of each
/// channel of `f` with two samples or more into `out[c]` (the others left empty), for a frame taken as `taken` says.
/// Returns whether they are min/max pairs.
fn points_into(
    f: &Frame,
    m: &Model,
    (n, window, t_first): (usize, f64, f64),
    ti: f64,
    taken: Taken,
    out: &mut [Vec<f32>; NCH],
) -> bool {
    let dt = window / n.max(1) as f64;
    // several samples per point and no averaging: the points become min/max pairs (the peak-detect branch below)
    // a Peak detect frame below the full rate holds minimum and maximum in turn (`frame_peak`): pairs at any number of
    // samples a point, or the points would interpolate between a minimum and a maximum (and miss a spike between
    // two points)
    // Average point-samples a frame of samples at any density: the mean of min/max pairs is a band as wide as the
    // noise, not a thin trace (above the points' Nyquist rate a signal aliases). That the stock firmware's Average
    // does the same is assumed, not yet verified on hardware. The pairs of an envelope (FPGA compression) stay pairs.
    // Whether the frame was taken in Average comes with it (`Taken::points`), not from the mode now: a capture taken
    // in Normal or Peak and drawn again in STOP after a switch to Average keeps its pairs. The same for Peak
    // (`Taken::peak`): a Peak capture drawn again after a switch to another mode keeps its pairs at any density, and a
    // Normal capture below two samples a point drawn again in Peak gets none it does not hold (a denser one gets
    // them by its density, in any mode); High res does not average its minima and maxima
    let peak = taken.peak;
    let hires = m.acq == AcqMode::HiRes && !peak;
    let pairs = (dt / f.dt >= 2.0 || peak) && !hires && !taken.points;
    let per = dt / f.dt; // samples per output point
    let sparse = !f.envelope && f.dt > 2.0 * dt;
    if per >= 2.0 && hires || !pairs && !sparse {
        // high res: the mean of the samples behind each point. A software mode: the hardware has no such filter,
        // so it only gains where the record holds more samples than the screen has points.
        // Otherwise linear: the point k at `ti + (t_first + k * dt) / f.dt` samples, the places kept per view (a
        // division a point less). The channels of one length go through the kernel together (`oos_dsp::interp`:
        // `means_each`, `linear_each`), which gives each channel's points as one channel's loop does, bit for bit.
        by_length(f, out, n, |chs, outs| {
            let len = chs[0].len();
            if per >= 2.0 && hires {
                let win = |k: usize| {
                    let x = ti + (t_first + (k as f64 + 0.5) * dt) / f.dt;
                    let a = (x - per / 2.0).max(0.0) as usize;
                    let b = ((x + per / 2.0).ceil().max(0.0) as usize).min(len);
                    a.min(b)..b
                };
                oos_dsp::interp::means_each(chs, n, win, outs);
            } else {
                places(t_first, dt, f.dt, n, |u| oos_dsp::interp::linear_each(chs, ti, u, outs));
            }
        });
        return pairs;
    }
    for (v, out) in f.ch.iter().zip(out.iter_mut()) {
        out.clear();
        if v.len() < 2 {
            continue;
        }
        if pairs {
            // dense views (several samples per screen point): peak detect. Points 2j and 2j+1 share one span (two
            // output points wide); 2j gets its minimum, 2j+1 its maximum, so noise and one-sample spikes stay
            // visible like on the stock display. One pass per pair.
            out.resize(n, f32::NAN);
            // a Peak frame's span holds at least one minimum and one maximum, also with fewer samples than points
            let per = if peak { per.max(1.0) } else { per };
            for j in 0..n.div_ceil(2) {
                let xm = ti + (t_first + (2 * j) as f64 * dt + 0.5 * dt) / f.dt;
                if xm < -per || xm >= v.len() as f64 + per {
                    continue;
                }
                let a = (xm - per).max(0.0) as usize;
                let b = ((xm + per).ceil() as usize).min(v.len());
                let (mut lo, mut hi) = (f32::INFINITY, f32::NEG_INFINITY);
                for &y in v[a.min(b)..b].iter().filter(|y| y.is_finite()) {
                    lo = lo.min(y);
                    hi = hi.max(y);
                }
                if lo <= hi {
                    out[2 * j] = lo;
                    if 2 * j + 1 < n {
                        out[2 * j + 1] = hi;
                    }
                }
            }
            continue;
        }
        // sparse views (less than one sample per two screen points, fast time bases): windowed sinc like the stock
        // "Auto" interpolation
        let kernels = crate::board::board().kernels();
        oos_dsp::interp::lanczos8_fixed_with(kernels, v, ti + t_first / f.dt, dt / f.dt, n, out);
    }
    pairs
}

/// `each(chs, outs)` for the channels of `f` with two samples or more, a call for each length among them: `chs` the
/// channels of that length, `outs` their slices of `out`, `n` points each. The other channels' `out` is left empty.
fn by_length(f: &Frame, out: &mut [Vec<f32>; NCH], n: usize, mut each: impl FnMut(&[&[f32]], &mut [&mut [f32]])) {
    let mut done = [false; NCH];
    for (c, o) in out.iter_mut().enumerate() {
        if f.ch[c].len() < 2 {
            done[c] = true;
            o.clear();
        } else {
            // a buffer of `n` points already is overwritten as it stands
            o.resize(n, 0.0);
        }
    }
    for c in 0..NCH {
        if done[c] {
            continue;
        }
        let len = f.ch[c].len();
        let group: [bool; NCH] = std::array::from_fn(|d| !done[d] && f.ch[d].len() == len);
        let mut chs: [&[f32]; NCH] = [&[]; NCH];
        let mut outs: [&mut [f32]; NCH] = Default::default();
        let mut k = 0;
        for (d, o) in out.iter_mut().enumerate().filter(|&(d, _)| group[d]) {
            (chs[k], outs[k], done[d]) = (&f.ch[d], &mut o[..], true);
            k += 1;
        }
        each(&chs[..k], &mut outs[..k]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Break it catches: the protocol trigger decoded the samples of a Peak detect frame as samples. They are minimum
    /// and maximum in turn, so no byte of a LIN frame was read and the record did not move to the field; read by the
    /// means of neighbours, as the decoder reads the record, the field is found.
    #[test]
    fn a_bus_trigger_reads_a_peak_detect_frame_by_its_means() {
        let (mut m, peak, dt) = crate::trig::peak_tests::lin_in_peak_detect();
        (m.trig_type, m.trig_src, m.trig_bus, m.trig_bus_val) = (TrigType::Bus, 0, BusWhat::Data, 0x30);
        let n = peak.len();
        let f = Frame {
            reread: false,
            origin: None,
            drawn: false,
            full_rate: false,
            range: Default::default(),
            seq: 1,
            dt,
            pre: n - 3001,
            ch: [peak, Vec::new(), Vec::new(), Vec::new()],
            roll: false,
            envelope: false,
            scan: false,
            partial: false,
            acq: (0.0, 0),
            stamp: 0,
            captured: None,
            la: None,
            fixed_ti: None,
            hw_avg: false,
            basic: Default::default(),
        };
        let window = n as f64 * dt;
        let at = |m: &Model| trigger_point(&f, m, 3600, window, -((n - 3001) as f64) * dt);
        assert_eq!(at(&m), None, "as samples, no byte of the frame is read");
        m.acq = AcqMode::Peak;
        assert!(frame_peak(&f, &m));
        let t = at(&m).expect("the data byte 0x30 is found");
        let ch: [&[f32]; NCH] = std::array::from_fn(|c| if c == 0 { &f.ch[0][..] } else { &[][..] });
        let means = crate::trig::pair_means(ch[0]);
        let p =
            crate::trig::decode(&m, std::array::from_fn(|c| if c == 0 { &means[..] } else { &[][..] }), dt).unwrap();
        let want = crate::trig::points(&m, &p);
        assert!(want.iter().any(|w| (w - t).abs() < 1.0), "at the field: {t} of {want:?}");
    }

    // Break it catches: the raw screen window of a deep record (`deepmeas::deep_raw_frame`, millions of samples)
    // searched up to half a screen for its trigger when no edge is near the hardware point, or a near edge not taken.
    // The deep window takes the near search alone and keeps the hardware point otherwise; the same frame of a record
    // that is not deep searches as before.
    #[test]
    fn a_deep_raw_window_searches_near_the_hardware_point_only() {
        let m = Model { trig_level: 0.5, ..Default::default() };
        let (n, dt, pre) = (200_000usize, 1e-9, 100_000usize);
        let window = 160_000.0 * dt;
        // a rising edge `after` samples after the hardware point (none: flat), from a record of `depth` points
        let frame = |after: Option<usize>, depth: usize| Frame {
            seq: 1,
            dt,
            pre,
            ch: [(0..n).map(|i| after.is_some_and(|a| i >= pre + a) as u8 as f32).collect(), vec![], vec![], vec![]],
            acq: (1.0 / dt, depth),
            ..Default::default()
        };
        let (deep, shallow) = (10_000_000, 1_000_000);
        assert!(
            crate::deepmeas::deep_raw_frame(&frame(None, deep))
                && !crate::deepmeas::deep_raw_frame(&frame(None, shallow))
        );
        let t = |f: &Frame| trigger_point(f, &m, 3600, window, -window / 2.0);
        let near = |t: Option<f64>, want: usize| t.is_some_and(|t| (t - want as f64).abs() < 50.0);
        // near (100 samples): found either way
        assert!(near(t(&frame(Some(100), deep)), pre + 100));
        assert_eq!(t(&frame(Some(100), deep)), t(&frame(Some(100), shallow)));
        // far (15 000 samples, beyond the near window of 2560): the deep window keeps the hardware point
        assert!(near(t(&frame(Some(15_000), shallow)), pre + 15_000));
        assert_eq!(t(&frame(Some(15_000), deep)), Some(pre as f64));
        // no edge: the hardware point of the deep window, none found in the other
        assert_eq!(t(&frame(None, deep)), Some(pre as f64));
        assert_eq!(t(&frame(None, shallow)), None);
    }

    #[test]
    fn high_res_averages_where_the_record_has_more_samples_than_the_screen() {
        // 100 k samples of noise around 1 V, 3600 points: about 28 samples behind each point
        let mut x = 12345u32;
        let v: Vec<f32> = (0..100_000)
            .map(|_| {
                x = x.wrapping_mul(1664525).wrapping_add(1013904223);
                1.0 + ((x >> 8) as f32 / (1 << 24) as f32 - 0.5) * 0.4
            })
            .collect();
        let window = 100_000e-9;
        let frame = Arc::new(Frame {
            reread: false,
            origin: None,
            drawn: false,
            full_rate: false,
            range: Default::default(),
            seq: 1,
            dt: 1e-9,
            pre: 50_000,
            ch: [v, Vec::new(), Vec::new(), Vec::new()],
            roll: false,
            envelope: false,
            scan: false,
            partial: false,
            acq: (0.0, 0),
            stamp: 0,
            captured: None,
            la: None,
            fixed_ti: None,
            hw_avg: false,
            basic: Default::default(),
        });
        let rms = |v: &[f32]| (v.iter().map(|y| (y - 1.0) * (y - 1.0)).sum::<f32>() / v.len() as f32).sqrt();
        // nothing to trigger on: the window stays at the hardware point
        let mut m = Model { trig_level: 5.0, ..Default::default() };
        let normal = to_record(&frame, &m, 3600, window, -window / 2.0);
        m.acq = AcqMode::HiRes;
        let hires = to_record(&frame, &m, 3600, window, -window / 2.0);
        assert!(hires.ch[0].iter().all(|y| y.is_finite()));
        // uniform noise of 0.115 V rms over 28 samples gives 0.022 V
        assert!(
            rms(&hires.ch[0]) < 0.03 && rms(&hires.ch[0]) < 0.25 * rms(&normal.ch[0]),
            "{} {}",
            rms(&hires.ch[0]),
            rms(&normal.ch[0])
        );
        let mean = hires.ch[0].iter().sum::<f32>() / 3600.0;
        assert!((mean - 1.0).abs() < 0.01, "{}", mean);
    }

    #[test]
    fn the_trigger_keeps_the_screen_window_inside_the_frame() {
        // rising edges at 4600 and 5600; 5600 is nearer the hardware point, but the window would run off the frame
        let v: Vec<f32> =
            (0..10_000).map(|i| if (4600..5000).contains(&i) || i >= 5600 { 2.0 } else { -2.0 }).collect();
        let m = Model { trig_level: 0.0, ..Default::default() };
        let window = 9000e-9;
        let f = Frame {
            reread: false,
            origin: None,
            drawn: false,
            full_rate: false,
            range: Default::default(),
            seq: 1,
            dt: 1e-9,
            pre: 5400,
            ch: [v, Vec::new(), Vec::new(), Vec::new()],
            roll: false,
            envelope: false,
            scan: false,
            partial: false,
            acq: (0.0, 0),
            stamp: 0,
            captured: None,
            la: None,
            fixed_ti: None,
            hw_avg: false,
            basic: Default::default(),
        };
        let r = to_record(&Arc::new(f), &m, 3600, window, -window / 2.0);
        assert!(r.triggered);
        assert!(r.ch[0].iter().all(|y| y.is_finite()), "{} gaps", r.ch[0].iter().filter(|y| !y.is_finite()).count());
    }
}

#[cfg(test)]
mod peak_detect {
    use super::*;
    #[test]
    fn peak_detect_keeps_a_spike_and_is_cheap() {
        // the hardware trigger point is the falling edge at 50 k
        let m = Model { slope: Slope::Fall, ..Model::default() };
        let mut v: Vec<f32> = (0..100_000).map(|k| if (k / 25_000) % 2 == 0 { 0.0 } else { 3.0 }).collect();
        v[12_345] = 2.0; // one-sample glitch on the low level
        let f = Arc::new(Frame {
            reread: false,
            origin: None,
            drawn: false,
            full_rate: false,
            range: Default::default(),
            seq: 1,
            dt: 20e-9,
            pre: 50_000,
            ch: [v, Vec::new(), Vec::new(), Vec::new()],
            roll: false,
            envelope: false,
            scan: false,
            partial: false,
            acq: (0.0, 0),
            stamp: 0,
            captured: None,
            la: None,
            fixed_ti: None,
            hw_avg: false,
            basic: Default::default(),
        });
        let window = m.time_per_div() as f64 * 10.0; // 2 ms > record: whole record on screen
        let t = std::time::Instant::now();
        let mut r = to_record(&f, &m, 3600, window, -window / 2.0);
        for _ in 0..47 {
            r = to_record(&f, &m, 3600, window, -window / 2.0);
        }
        eprintln!("PERF 48 x to_record (100 k samples): {:.1} ms", t.elapsed().as_secs_f64() * 1e3);
        // measurements see every captured sample of the window, not the 3600 screen points
        let raw = r.raw.as_ref().unwrap();
        assert_eq!((raw.i0, raw.i1), (0, 100_000));
        let mx = r.ch[0].iter().copied().filter(|x| x.is_finite() && *x < 2.5).fold(0.0f32, f32::max);
        assert!((mx - 2.0).abs() < 1e-6, "glitch lost: max of the low part {}", mx);
    }
}

#[cfg(test)]
mod peak_below_the_full_rate {
    use super::*;

    // Break it catches: a Peak detect frame below the full rate with fewer than two samples a point (#599: 1 us/div at
    // 625 MSa/s, 1.7) whose record interpolates between its minima and maxima: a one-sample spike between two points
    // came out lower, and a point between a minimum and a maximum showed neither.
    #[test]
    fn a_peak_frame_keeps_its_pairs_at_fewer_than_two_samples_a_point() {
        let mut m = Model { acq: AcqMode::Peak, trig_level: 0.0, ..Model::default() };
        m.tscale = tscales().iter().position(|&x| (x as f64 - 1e-6).abs() < 1e-9).unwrap();
        m.ch[0].on = true;
        let (n, dt) = (8000usize, 1.6e-9);
        assert!(frame_peak(&Frame { dt, ..Frame::default() }, &m), "625 MSa/s is below the full rate of one channel");
        // minimum and maximum in turn around a slow sine, the maxima half a division above the minima
        let mut v: Vec<f32> = (0..n).map(|k| (k as f32 / 900.0).sin() + if k % 2 == 1 { 0.5 } else { 0.0 }).collect();
        let spike = 4001; // a maximum
        v[spike] = 3.0;
        let f = Arc::new(Frame { seq: 1, dt, pre: n / 2, ch: [v.clone(), vec![], vec![], vec![]], ..Frame::default() });
        let window = m.time_per_div() as f64 * HDIV as f64;
        let r = to_record(&f, &m, 3600, window, -window / 2.0);
        assert!(window / 3600.0 / dt < 2.0 && r.pairs, "pairs at {:.2} samples a point", window / 3600.0 / dt);
        let pts = &r.ch[0];
        let mx = pts.iter().copied().filter(|x| x.is_finite()).fold(f32::MIN, f32::max);
        assert_eq!(mx, 3.0, "the spike is a pair's maximum");
        // each pair: its minimum one of the minima, its maximum one of the maxima, minimum below maximum
        for p in pts.chunks(2).filter(|p| p.iter().all(|x| x.is_finite())) {
            assert!(p[0] < p[1], "{p:?}");
        }
    }
}

#[cfg(test)]
mod dense_average {
    use super::*;

    // Break it catches: a record of several samples a point in Average made of min/max pairs, whose average is a band
    // as wide as the noise instead of a thin trace; and an envelope (FPGA compression) or a frame the FPGA averaged
    // point-sampled in Average.
    #[test]
    fn a_dense_average_record_holds_point_samples_not_min_max_pairs() {
        // 1 us/div at 0.8 ns: 3.5 samples a point; no edge at the level, so the window stays at the hardware point
        let mut m = Model { trig_level: 5.0, ..Model::default() };
        m.tscale = tscales().iter().position(|&x| (x as f64 - 1e-6).abs() < 1e-9).unwrap();
        let (n, dt, mut x) = (20_000usize, 0.8e-9, 99u32);
        let v: Vec<f32> = (0..n)
            .map(|k| {
                x = x.wrapping_mul(1664525).wrapping_add(1013904223);
                (k as f32 / 900.0).sin() + ((x >> 8) as f32 / (1 << 24) as f32 - 0.5) * 0.5
            })
            .collect();
        let f = Arc::new(Frame { seq: 1, dt, pre: n / 2, ch: [v.clone(), vec![], vec![], vec![]], ..Frame::default() });
        let (window, t_first) = (m.time_per_div() as f64 * HDIV as f64, -(m.time_per_div() as f64) * HDIV as f64 / 2.0);
        assert!(window / 3600.0 / dt > 3.0);
        assert!(to_record(&f, &m, 3600, window, t_first).pairs, "Normal: min/max pairs");
        m.acq = AcqMode::Average;
        let r = to_record(&f, &m, 3600, window, t_first);
        assert!(!r.pairs && r.input == crate::wave::SampleKind::Raw);
        // each point the linear interpolation of the samples at its place, bit for bit
        for (k, y) in r.ch[0].iter().enumerate() {
            let want = oos_dsp::interp::linear(&v, (n / 2) as f64 + (t_first + k as f64 * r.dt) / dt).unwrap();
            assert_eq!(y.to_bits(), want.to_bits(), "point {k}");
        }
        let env = Arc::new(Frame { envelope: true, ..(*f).clone() });
        assert!(to_record(&env, &m, 3600, window, t_first).pairs, "an envelope keeps its pairs");
        let hw = Arc::new(Frame { hw_avg: true, ..(*f).clone() });
        let r = to_record(&hw, &m, 3600, window, t_first);
        assert!(r.pairs && !r.point_sampled, "a frame the FPGA averaged keeps its pairs");
    }
}

#[cfg(test)]
mod dots {
    use super::*;

    /// The probe square (1 kHz, 0 / 0.3 V) at `tdiv`, 100 k samples over the window, drawn with dots; returns the
    /// columns that hold a period's edge and how many of them are lit from the low to the high level.
    fn edge_columns(tdiv: f64, pairs: bool) -> (usize, usize) {
        let mut m = Model { dots: Dots::On, slope: Slope::Rise, trig_level: 0.15, ..Model::default() };
        m.tscale = tscales().iter().position(|&x| (x as f64 - tdiv).abs() < tdiv * 1e-3).unwrap();
        m.ch[0].offset = -0.15;
        m.ch[0].vscale = VSCALES.iter().position(|&x| (x - 0.1).abs() < 1e-6).unwrap();
        (m.ch[0].vfine, m.ch[0].probe) = (1.0, 1.0);
        let window = tdiv * HDIV as f64;
        let n = 100_000usize;
        let dt = window / n as f64;
        // 3 us edges, the trigger at the middle on a rising one
        let sig = |t: f64| {
            let ph = (t + 1.0).rem_euclid(1e-3);
            (if ph < 3e-6 {
                ph / 3e-6
            } else if ph < 0.5e-3 {
                1.0
            } else if ph < 0.5e-3 + 3e-6 {
                1.0 - (ph - 0.5e-3) / 3e-6
            } else {
                0.0
            }) as f32
                * 0.3
        };
        let v: Vec<f32> = (0..n).map(|k| sig((k as f64 - (n / 2) as f64) * dt)).collect();
        let f = Arc::new(Frame {
            seq: 1,
            dt,
            pre: n / 2,
            ch: [v, Vec::new(), Vec::new(), Vec::new()],
            ..Default::default()
        });
        let mut rec = to_record(&f, &m, 3600, window, -window / 2.0);
        assert!(rec.pairs);
        rec.pairs = pairs;
        let mut ph = crate::wave::Phosphor::new(1000, 480);
        ph.draw_ex(0, &m, (m.time_per_div(), m.delay), rec.t0, rec.dt, &rec.ch[0], 24, None, rec.pairs);
        let (w, h) = (ph.w, ph.h);
        let rows = |c: usize| (0..h).filter(|&r| ph.map[0][r * w + c] > 0).collect::<Vec<_>>();
        // the levels' rows from a column on a plateau: the first of the screen lies on the low level
        let (y_lo, y_hi) = (240.0 + 0.15 / 0.1 * 60.0, 240.0 - 0.15 / 0.1 * 60.0);
        let cols_per_s = w as f64 / window;
        let mut edges = 0;
        let mut lit = 0;
        for p in 0.. {
            let t = -window / 2.0 + p as f64 * 0.5e-3;
            if t > window / 2.0 {
                break;
            }
            // an edge at every half period; the column it falls in
            let c = ((t + window / 2.0) * cols_per_s).floor() as usize;
            if c == 0 || c + 1 >= w {
                continue;
            }
            edges += 1;
            let r: Vec<usize> = [c - 1, c, c + 1].iter().flat_map(|&c| rows(c)).collect();
            let span = |y: f64| r.iter().any(|&x| (x as f64 - y).abs() <= 2.0);
            if span(y_lo) && span(y_hi) && (y_hi as usize..y_lo as usize).all(|y| r.contains(&y)) {
                lit += 1;
            }
        }
        (edges, lit)
    }

    /// Dots on a peak-detect record: each min/max pair is drawn as one span, so the edges of a slow time base stay on
    /// the screen (docs/fork/zoomout.md). Two dots per pair left the edges blank from 2 ms/div on.
    #[test]
    fn dots_draw_min_max_pairs_as_spans() {
        for tdiv in [2e-3, 50e-3] {
            let (edges, lit) = edge_columns(tdiv, true);
            assert!(edges >= 20 && lit == edges, "{} s/div: {} of {} edges drawn", tdiv, lit, edges);
            let (_, lit_dots) = edge_columns(tdiv, false);
            assert!(lit_dots == 0, "{} s/div: the old dots drew {} edges", tdiv, lit_dots);
        }
    }
}

#[cfg(test)]
mod bench {
    use super::*;

    /// Per-record cost of the display path (`cargo test --release bench_record -- --ignored --nocapture`).
    #[test]
    #[ignore]
    fn bench_record() {
        for &(tdiv, pts) in &[(1e-7, 1408usize), (1e-7, 352), (1e-6, 12_500), (1e-5, 100_000)] {
            let mut m = Model {
                tscale: tscales().iter().position(|&x| (x as f64 - tdiv).abs() < tdiv * 1e-3).unwrap(),
                trig_level: 0.0,
                ..Default::default()
            };
            m.ch[0].offset = 0.0;
            let dt = 0.8e-9 * (tdiv / 1e-7).max(1.0) * 1408.0 / pts as f64;
            let f = 3.0 / (tdiv * 10.0);
            let v: Vec<f32> = (0..pts).map(|k| (2.0 * std::f64::consts::PI * f * k as f64 * dt).sin() as f32).collect();
            let fr = Arc::new(Frame {
                reread: false,
                origin: None,
                drawn: false,
                full_rate: false,
                range: Default::default(),
                seq: 1,
                dt,
                pre: pts / 2,
                ch: [v, Vec::new(), Vec::new(), Vec::new()],
                roll: false,
                envelope: false,
                scan: false,
                partial: false,
                acq: (1.0 / dt, pts),
                stamp: 0,
                captured: None,
                la: None,
                fixed_ti: None,
                hw_avg: false,
                basic: Default::default(),
            });
            let window = tdiv * 10.0;
            let mut ph = crate::wave::Phosphor::new(970, 448);
            let n = 400;
            let (mut t_rec, mut t_draw, mut t_clone) = (0.0, 0.0, 0.0);
            for _ in 0..n {
                let t0 = std::time::Instant::now();
                let rec = to_record(&fr, &m, 3600, window, -window / 2.0);
                let t1 = std::time::Instant::now();
                ph.draw_ex(0, &m, (tdiv as f32, 0.0), rec.t0, rec.dt, &rec.ch[0], 24, None, rec.pairs);
                let t2 = std::time::Instant::now();
                let h = crate::wave::Record { raw: None, ..rec.clone() };
                std::hint::black_box(&h);
                t_rec += (t1 - t0).as_secs_f64();
                t_draw += (t2 - t1).as_secs_f64();
                t_clone += t2.elapsed().as_secs_f64();
            }
            // the fast path: edge near pre, raw samples straight into the map
            let mut t_fast = 0.0;
            let mut map = vec![0u16; 970 * 448];
            for _ in 0..n {
                let t0 = std::time::Instant::now();
                let ti =
                    oos_dsp::edges::edge_near(&fr.ch[0], fr.pre, 0.0, 0.0, true, false, 16).unwrap_or(fr.pre as f64);
                let xm = crate::fastdraw::Map {
                    ti,
                    x_per_sample: dt / window * 970.0,
                    x0: 485.0,
                    y_per_volt: -56.0,
                    y0: 224.0,
                };
                crate::fastdraw::deposit(&mut map, 970, 448, &fr.ch[0], &xm, 24);
                t_fast += t0.elapsed().as_secs_f64();
            }
            let us = |t: f64| t / n as f64 * 1e6;
            eprintln!(
                "bench {:>6} pts {:>8.0e} s/div: to_record {:7.1} us, draw {:6.1} us, clone {:5.1} us | fast {:6.1} us",
                pts,
                tdiv,
                us(t_rec),
                us(t_draw),
                us(t_clone),
                us(t_fast)
            );
        }
    }
}

#[cfg(test)]
mod points_tests;
