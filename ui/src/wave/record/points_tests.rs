// Copyright (C) 2026 dekajoule
// SPDX-License-Identifier: GPL-2.0-or-later

//! The points of `resample` and the pictures of `draw_record` against the code before the channels went through the
//! kernels together (`oos_dsp::interp::{linear_each, means_each}`) and before the fast path drew a frame without a copy
//! of it and a record: the same points bit for bit, the same pixels, on hostile frames.

use super::*;
use crate::wave::Phosphor;

/// The points of `resample` as it made them one channel after the other: the reference.
fn reference(
    f: &Frame,
    m: &Model,
    (n, window, t_first): (usize, f64, f64),
    ti: f64,
    taken: Taken,
) -> ([Vec<f32>; NCH], bool) {
    let dt = window / n.max(1) as f64;
    let peak = taken.peak;
    let hires = m.acq == AcqMode::HiRes && !peak;
    let pairs = (dt / f.dt >= 2.0 || peak) && !hires && !taken.points;
    let mut ch: [Vec<f32>; NCH] = Default::default();
    for c in 0..NCH {
        let v = &f.ch[c];
        if v.len() < 2 {
            continue;
        }
        let per = dt / f.dt;
        let sparse = !f.envelope && f.dt > 2.0 * dt;
        if per >= 2.0 && hires {
            ch[c] = (0..n)
                .map(|k| {
                    let x = ti + (t_first + (k as f64 + 0.5) * dt) / f.dt;
                    let a = (x - per / 2.0).max(0.0) as usize;
                    let b = ((x + per / 2.0).ceil().max(0.0) as usize).min(v.len());
                    let s = v[a.min(b)..b].iter().filter(|y| y.is_finite());
                    let (sum, cnt) = s.fold((0.0f64, 0u32), |(t, n), &y| (t + y as f64, n + 1));
                    if cnt > 0 {
                        (sum / cnt as f64) as f32
                    } else {
                        f32::NAN
                    }
                })
                .collect();
            continue;
        }
        if pairs {
            let mut out = vec![f32::NAN; n];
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
            ch[c] = out;
            continue;
        }
        if sparse {
            let mut out = Vec::with_capacity(n);
            let kernels = crate::board::board().kernels();
            oos_dsp::interp::lanczos8_fixed_with(kernels, v, ti + t_first / f.dt, dt / f.dt, n, &mut out);
            ch[c] = out;
            continue;
        }
        ch[c] = places(t_first, dt, f.dt, n, |u| {
            u.iter().map(|&u| oos_dsp::interp::linear(v, ti + u).unwrap_or(f32::NAN)).collect()
        });
    }
    (ch, pairs)
}

/// The fast path's record route before `draw_record`: a copy of the frame, its record, each channel that is on drawn.
fn reference_draw(ph: &mut Phosphor, m: &Model, f: &Frame, drew: &mut [Range<usize>; NCH]) -> bool {
    let fr = Arc::new(f.clone());
    let window = m.time_per_div() as f64 * HDIV as f64;
    let rec = to_record(&fr, m, 3600, window, m.delay as f64 - window / 2.0);
    for c in 0..NCH {
        if m.ch[c].on && !rec.ch[c].is_empty() {
            let view = (m.time_per_div(), m.delay);
            drew[c] = ph.draw_ex(c, m, view, rec.t0, rec.dt, &rec.ch[c], 24, None, rec.pairs);
        }
    }
    rec.triggered
}

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        self.0 >> 11
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }
    fn unit(&mut self) -> f64 {
        self.next() as f64 / (1u64 << 53) as f64
    }
}

/// `len` samples of one kind: a square with noise around a level (the trigger finds edges), the clipped codes of
/// both ends (volts of codes 0 and 65535 at 1 V/div), a flat line, a ramp, gaps (NaN, infinities), the largest
/// values, values of very different size, and any bits.
fn samples(kind: usize, len: usize, r: &mut Rng) -> Vec<f32> {
    let pick = |r: &mut Rng, set: &[f32]| set[r.below(set.len())];
    (0..len)
        .map(|i| match kind {
            0 => (if (i / 97) % 2 == 0 { -1.0 } else { 1.0 }) + (r.unit() as f32 - 0.5) * 0.1,
            1 => pick(r, &[-4.369_067, 4.368_933, 0.0]),
            2 => 0.75,
            3 => i as f32 * 1e-3 - 1.0,
            4 => {
                if r.below(9) == 0 {
                    pick(r, &[f32::NAN, f32::INFINITY, f32::NEG_INFINITY])
                } else {
                    (r.unit() * 2.0 - 1.0) as f32
                }
            }
            5 => pick(r, &[f32::MAX, -f32::MAX, 1e20, -1e-30, 3.0]),
            6 => pick(r, &[0.0, -0.0, f32::MIN_POSITIVE, 1e-7, -2.5e-12]),
            _ => f32::from_bits(r.next() as u32),
        })
        .collect()
}

/// A frame of 1 to 4 channels (lengths alike or not, some empty or of one sample) at a sample interval that puts it
/// on each branch of the points (High res means, min/max pairs, sparse, linear), with the flags of the frame drawn.
fn frame(r: &mut Rng, m: &Model) -> Frame {
    let window = m.time_per_div() as f64 * HDIV as f64;
    // samples a point from 1/40 to 40
    let per = [0.025, 0.3, 0.6, 0.868, 1.0, 1.7, 2.0, 2.5, 3.472, 8.681, 17.361, 40.0][r.below(12)];
    let dt = window / 3600.0 / per;
    let base = (window / dt * (0.5 + r.unit())) as usize + r.below(3);
    let mut ch: [Vec<f32>; NCH] = Default::default();
    let kind = r.below(8);
    for (c, v) in ch.iter_mut().enumerate() {
        let len = match r.below(10) {
            0 => r.below(3),
            1 => base / 2 + 1,
            _ => base,
        };
        *v = samples(if c == 0 || r.below(2) == 0 { kind } else { r.below(8) }, len, r);
    }
    let len = ch.iter().map(Vec::len).max().unwrap_or(0);
    Frame {
        seq: 1,
        dt,
        pre: if len > 0 { r.below(len) } else { 0 },
        ch,
        roll: r.below(20) == 0,
        scan: r.below(20) == 0,
        envelope: r.below(12) == 0,
        fixed_ti: (r.below(10) == 0).then(|| r.unit() * len as f64 * 1.4 - 0.2 * len as f64),
        ..Default::default()
    }
}

fn model(r: &mut Rng) -> Model {
    let mut m = Model { trig_level: [0.0, 0.5, 5.0][r.below(3)], ..Model::default() };
    let tdiv = [2e-7, 1e-6, 1e-5][r.below(3)];
    m.tscale = tscales().iter().position(|&x| (x as f64 - tdiv).abs() < tdiv * 1e-3).unwrap();
    m.acq = [AcqMode::HiRes, AcqMode::HiRes, AcqMode::Normal, AcqMode::Peak, AcqMode::Average][r.below(5)];
    m.delay = [0.0, 1e-6, -3e-6][r.below(3)] as f32;
    for c in 0..NCH {
        m.ch[c].on = r.below(4) != 0;
        m.ch[c].offset = (r.unit() * 2.0 - 1.0) as f32;
    }
    m
}

fn same(a: &[f32], b: &[f32]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits())
}

// Break it catches: a point of the record that is not the one-channel loop's bit for bit once the channels go through
// the kernels together: channels of different lengths in one group, a channel of fewer than two samples given points,
// a branch taken for the wrong frame (High res means below two samples a point, pairs, sparse, linear), a window of
// the means or a place of the linear points worked out another way, `pairs` changed.
#[test]
fn the_points_are_the_one_channel_loops_bit_for_bit() {
    let mut r = Rng(0x1d);
    for case in 0..600 {
        let m = model(&mut r);
        let f = frame(&mut r, &m);
        let window = m.time_per_div() as f64 * HDIV as f64;
        let n = [3600, 3600, 3600, 3600, 1, 2, 3, 17, 1001, 4000][r.below(10)];
        let t_first = m.delay as f64 - window / 2.0 + [0.0, 0.1, -0.7][r.below(3)] * window;
        let len = f.ch.iter().map(Vec::len).max().unwrap_or(0) as f64;
        // mostly the middle of the frame, where the screen window holds samples
        let ti = match r.below(8) {
            0 => f64::NAN,
            1 => -1e9,
            2 => len * 3.0,
            3 => r.unit() * len,
            _ => len * (0.3 + 0.4 * r.unit()),
        };
        let taken = Taken { triggered: true, points: r.below(4) == 0, peak: r.below(4) == 0 };
        let (want, want_pairs) = reference(&f, &m, (n, window, t_first), ti, taken);
        let rec = resample(&Arc::new(f.clone()), &m, n, window, t_first, ti, taken);
        assert_eq!(rec.pairs, want_pairs, "case {case}");
        for c in 0..NCH {
            assert!(same(&rec.ch[c], &want[c]), "case {case} channel {c}: {} samples, dt {:e}", f.ch[c].len(), f.dt);
        }
    }
}

// Break it catches: the fast path's picture of a frame drawn as its record (High res, Peak below the full rate, and
// whatever takes the record route) not the one of its copy and record: a channel drawn that is off or without points,
// the trigger, the view or the points' interval taken another way, points left over in the kept buffers from a frame
// before (another length, a channel gone, a branch that fills fewer points), the rows reported.
#[test]
fn draw_record_draws_the_picture_of_the_record() {
    let mut r = Rng(0xd2a);
    let (w, h) = (1024, 456);
    for case in 0..160 {
        let m = model(&mut r);
        let f = frame(&mut r, &m);
        let (mut a, mut b) = (Phosphor::new(w, h), Phosphor::new(w, h));
        let (mut da, mut db): ([Range<usize>; NCH], [Range<usize>; NCH]) = Default::default();
        let ta = reference_draw(&mut a, &m, &f, &mut da);
        let tb = draw_record(&mut b, &m, &f, 24, &mut db);
        assert_eq!(ta, tb, "case {case}: triggered");
        assert_eq!(da, db, "case {case}: rows");
        for c in 0..NCH {
            assert!(a.map[c] == b.map[c], "case {case} channel {c}: pixels, {} samples", f.ch[c].len());
        }
    }
}

/// Host timing (run with --ignored --nocapture): the points of four channels as the kernels make them together against
/// the one-channel loops, at 4 channels 1 us/div (0.87 samples a point: linear) and 10 us/div (8.7: High res means).
#[test]
#[ignore]
fn perf_guard_record_points() {
    for (tdiv, per) in [(1e-6, 0.868), (1e-5, 8.681)] {
        let mut m = Model { acq: AcqMode::HiRes, ..Model::default() };
        m.tscale = tscales().iter().position(|&x| (x as f64 - tdiv).abs() < tdiv * 1e-3).unwrap();
        let window = m.time_per_div() as f64 * HDIV as f64;
        let mut r = Rng(7);
        let len = (3600.0 * per * 1.13) as usize;
        let ch = std::array::from_fn(|_| samples(0, len, &mut r));
        let f = Frame { seq: 1, dt: window / 3600.0 / per, pre: len / 2, ch, ..Default::default() };
        let (t_first, ti, taken) =
            (-window / 2.0, len as f64 / 2.0 + 0.37, Taken { triggered: true, points: false, peak: false });
        let mut out: [Vec<f32>; NCH] = Default::default();
        let (old, new) = crate::perfguard::best_pair(
            crate::perfguard::ROUNDS,
            200,
            || {
                std::hint::black_box(reference(&f, &m, (3600, window, t_first), ti, taken));
            },
            || {
                std::hint::black_box(points_into(&f, &m, (3600, window, t_first), ti, taken, &mut out));
            },
        );
        let q = new.as_secs_f64() / old.as_secs_f64();
        println!("{tdiv} s/div, {per} samples a point: one channel at a time {old:?}, together {new:?}, ratio {q:.2}");
        assert!(q <= 0.8, "the channels together must be cheaper: {q:.2}");
    }
}
