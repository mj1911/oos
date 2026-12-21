// Copyright (C) 2026 dekajoule
// SPDX-License-Identifier: GPL-2.0-or-later

use super::*;

/// The High res point of one channel as `to_record` summed it before `means_each`: the finite samples of the window
/// in their order, in f64, divided by their number.
fn means_reference(v: &[f32], n: usize, win: impl Fn(usize) -> Range<usize>) -> Vec<f32> {
    (0..n)
        .map(|k| {
            let s = v[win(k)].iter().filter(|y| y.is_finite());
            let (sum, cnt) = s.fold((0.0f64, 0u32), |(t, n), &y| (t + y as f64, n + 1));
            if cnt > 0 {
                (sum / cnt as f64) as f32
            } else {
                f32::NAN
            }
        })
        .collect()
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

/// Samples of one kind: the hostile ones a frame can hold (clipped codes at both ends of the range, a flat line,
/// ramps, NaN gaps, infinities, values near f32::MAX whose interpolation overflows, signed zeros, subnormals, values
/// of very different size whose f64 sum rounds) and plain noise.
fn samples(kind: usize, len: usize, r: &mut Rng) -> Vec<f32> {
    let pick = |r: &mut Rng, set: &[f32]| set[r.below(set.len())];
    (0..len)
        .map(|i| match kind {
            0 => (r.unit() * 8.0 - 4.0) as f32,
            1 => pick(r, &[-4.9152, 4.9151, 0.0]),
            2 => 1.25,
            3 => i as f32 * 0.37 - 100.0,
            4 => -(i as f32) * 1e-3,
            5 => {
                if r.below(7) == 0 {
                    pick(r, &[f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -f32::NAN])
                } else {
                    (r.unit() * 2.0 - 1.0) as f32
                }
            }
            6 => pick(r, &[f32::MAX, -f32::MAX, f32::MAX * 0.75, 3.0e38, -3.0e38]),
            7 => pick(r, &[0.0, -0.0, f32::MIN_POSITIVE, -f32::MIN_POSITIVE, 1e-45, -1e-45]),
            8 => pick(r, &[1e-30, 1e20, -1e20, 3.0, 1e-7, -2.5e-12]),
            _ => f32::from_bits(r.next() as u32),
        })
        .collect()
}

/// Places in samples as the record path makes them (`wave::places`: `(t_first + k * dt) / sample_dt`), with points
/// before, inside and after the samples, backwards and at no step, and some places that are not numbers.
fn places(kind: usize, n: usize, len: usize, r: &mut Rng) -> Vec<f64> {
    let (t_first, dt, sdt) = match kind {
        0 => (-(len as f64) * r.unit(), (len as f64 * 1.3) / n.max(1) as f64, 1.0),
        1 => (-1e-6 * r.unit(), 2.7777777777777776e-9, 3.2e-9),
        2 => (r.unit() * len as f64, -0.7, 1.0),
        3 => (0.5, 0.0, 1.0),
        4 => (-0.25, 1.0 / 3.0, 1.0),
        _ => (0.0, 1.0, 1.0),
    };
    let mut u: Vec<f64> = (0..n).map(|k| (t_first + k as f64 * dt) / sdt).collect();
    if kind == 5 {
        for x in u.iter_mut() {
            if r.below(5) == 0 {
                *x = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, (len as f64 - 1.0), -0.0, 1e300][r.below(6)];
            }
        }
    }
    u
}

fn same(a: &[f32], b: &[f32]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits())
}

// Break it catches: a point of `linear_each` that is not `linear`'s value bit for bit for its channel: the index or
// fraction of a place worked out another way (rounding the place once, stepping it), the range check moved (the
// first or last sample, places outside, NaN places), the neighbour check left out where the value is finite only by
// chance or kept where an overflow of two finite samples is the reference's value, a NaN of another payload or
// sign, a channel of a group of more than four left out.
#[test]
fn linear_each_is_linear_of_each_channel_bit_for_bit() {
    let mut r = Rng(0x5eed);
    let tis = [0.0, 0.5, 1234.5678, -3.25, 1e-12, 1e9, f64::NAN, f64::INFINITY, -1e300];
    for case in 0..3000 {
        let len = match case % 6 {
            0 => r.below(4),
            1 => 2 + r.below(3),
            _ => 1 + r.below(5000),
        };
        let nch = 1 + r.below(6);
        let chs: Vec<Vec<f32>> = (0..nch).map(|_| samples(r.below(10), len, &mut r)).collect();
        let n = r.below(3700);
        let u = places(r.below(6), n, len, &mut r);
        let ti = if r.below(3) == 0 { tis[r.below(tis.len())] } else { r.unit() * len as f64 * 1.2 - 0.1 * len as f64 };
        let refs: Vec<&[f32]> = chs.iter().map(|v| &v[..]).collect();
        // outputs longer than the places and full of other bits: every point is written, nothing after them
        let mut outs: Vec<Vec<f32>> = (0..nch).map(|_| vec![f32::from_bits(0x7f80_0001); n + 3]).collect();
        let mut slices: Vec<&mut [f32]> = outs.iter_mut().map(|o| &mut o[..]).collect();
        linear_each(&refs, ti, &u, &mut slices);
        for (c, v) in chs.iter().enumerate() {
            let want = linear_reference(v, ti, &u);
            assert!(same(&outs[c][..n], &want), "case {case} channel {c} of {nch}, {len} samples, ti {ti}");
            assert!(outs[c][n..].iter().all(|y| y.to_bits() == 0x7f80_0001), "case {case}: past the places");
        }
    }
}

// Break it catches: a gap (a neighbour not a number, or infinite) given the value the arithmetic makes of it (a NaN
// of the sample's payload or sign, an infinity) instead of the reference's NaN, and the largest values taken for gaps.
#[test]
fn linear_each_makes_a_gap_the_reference_nan() {
    let v = [f32::MAX, f32::MAX, -f32::NAN, 1.0, f32::INFINITY, 2.0];
    let u: Vec<f64> = (0..=5000).map(|k| k as f64 * 1e-3).collect();
    let mut out = vec![0.0; u.len()];
    linear_each(&[&v], 0.0, &u, &mut [&mut out]);
    assert!(same(&out, &linear_reference(&v, 0.0, &u)));
    assert!(out[..1000].iter().all(|y| y.is_finite()), "between the two maxima");
    assert!(out[1001..3000].iter().chain(&out[3001..5000]).all(|y| y.to_bits() == f32::NAN.to_bits()));
}

// Break it catches: a point of `means_each` that is not the in-order f64 mean of its window's finite samples bit
// for bit: the sums reordered (pairwise, in f32), the count taken from the window's length with gaps in it, an empty
// window not NaN, a sum started at -0.0, a channel of a group of more than four left out.
#[test]
fn means_each_is_the_in_order_mean_of_each_channel_bit_for_bit() {
    let mut r = Rng(0xbead);
    for case in 0..3000 {
        let len = if case % 5 == 0 { r.below(3) } else { 1 + r.below(20_000) };
        let nch = 1 + r.below(6);
        let chs: Vec<Vec<f32>> = (0..nch).map(|_| samples(r.below(10), len, &mut r)).collect();
        let n = r.below(3700);
        // windows as `to_record` makes them in High res (per samples a point around the place), and random ones,
        // empty ones and ones that overlap
        let per = 2.0 + r.unit() * 30.0;
        let x0 = r.unit() * len as f64 * 0.5 - len as f64 * 0.25;
        let step = r.unit() * 2.0 * len as f64 / n.max(1) as f64;
        let kind = r.below(3);
        let wins: Vec<Range<usize>> = (0..n)
            .map(|k| match kind {
                0 => {
                    let x = x0 + (k as f64 + 0.5) * step;
                    let a = (x - per / 2.0).max(0.0) as usize;
                    let b = ((x + per / 2.0).ceil().max(0.0) as usize).min(len);
                    a.min(b)..b
                }
                1 => {
                    let a = r.below(len + 1);
                    a..a + r.below((len - a).min(64) + 1)
                }
                _ => len..len,
            })
            .collect();
        let refs: Vec<&[f32]> = chs.iter().map(|v| &v[..]).collect();
        let mut outs: Vec<Vec<f32>> = (0..nch).map(|_| vec![f32::from_bits(0x7f80_0001); n + 2]).collect();
        let mut slices: Vec<&mut [f32]> = outs.iter_mut().map(|o| &mut o[..]).collect();
        means_each(&refs, n, |k| wins[k].clone(), &mut slices);
        for (c, v) in chs.iter().enumerate() {
            let want = means_reference(v, n, |k| wins[k].clone());
            assert!(same(&outs[c][..n], &want), "case {case} channel {c} of {nch}, {len} samples, {n} points");
            assert!(outs[c][n..].iter().all(|y| y.to_bits() == 0x7f80_0001), "case {case}: past the points");
        }
    }
}

// Break it catches: the sum of a window reordered or kept in f32: these windows round differently in any other order.
#[test]
fn means_each_sums_in_the_order_of_the_samples() {
    let v = [1e20f32, 3.0, -1e20, 1e-7, 2.5, f32::NAN, -2.5e-12, 7.0];
    let mut out = [0.0f32; 4];
    let wins = [0..8, 1..5, 5..6, 2..2];
    means_each(&[&v], 4, |k| wins[k].clone(), &mut [&mut out]);
    assert!(same(&out, &means_reference(&v, 4, |k| wins[k].clone())));
    let pairwise = ((1e20f64 + 3.0) + (-1e20f64 + 1e-7f32 as f64)) / 4.0;
    assert_ne!(out[1], pairwise as f32, "in order, not pairwise");
    assert!(out[2].is_nan() && out[3].is_nan(), "a window without a number, an empty window: {out:?}");
}
