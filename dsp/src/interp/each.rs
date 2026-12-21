// Copyright (C) 2026 dekajoule
// SPDX-License-Identifier: GPL-2.0-or-later

//! The points of a screen record for several channels at once (ADR 0083): the channels of a frame share their sample
//! interval and, as a rule, their length, so a point's place in the samples (index and fraction, or its window) is
//! worked out once for all of them, and the per-sample work of the channels runs side by side. Each point is the
//! value of the one-channel definition, bit for bit: `linear` for `linear_each`, the mean of a window's finite samples
//! summed in order in f64 for `means_each`. Their references are in the tests.

use std::ops::Range;

/// `linear(v, ti + u[k])` (NaN where it gives none) of each channel `v` of `chs` at every place `u[k]`, into
/// `out[c][k]`: the same values, bit for bit. The channels have one length; `out` holds as many slices as `chs`, each
/// at least `u.len()` long. A place's index and fraction are worked out once for all channels. A point looks at its two
/// samples only where its value is not finite: with both samples finite it is their interpolation, whatever it is;
/// with one of them not finite it is not finite either, and the point is NaN.
pub fn linear_each(chs: &[&[f32]], ti: f64, u: &[f64], out: &mut [&mut [f32]]) {
    assert_eq!(chs.len(), out.len(), "one output a channel");
    assert!(out.iter().all(|o| o.len() >= u.len()), "an output of every place");
    let Some(len) = chs.first().map(|v| v.len()) else { return };
    assert!(chs.iter().all(|v| v.len() == len), "channels of one length");
    if len < 2 {
        out.iter_mut().for_each(|o| o[..u.len()].fill(f32::NAN));
        return;
    }
    for (chs, out) in chs.chunks(4).zip(out.chunks_mut(4)) {
        match *chs {
            [a, b, c, d] => linear_c(&[a, b, c, d], ti, u, out),
            [a, b, c] => linear_c(&[a, b, c], ti, u, out),
            [a, b] => linear_c(&[a, b], ti, u, out),
            [a] => linear_c(&[a], ti, u, out),
            _ => {}
        }
    }
}

/// `linear_each` of `C` channels of `len >= 2` samples. Its own function, so that the loop keeps its channels in
/// registers.
#[inline(never)]
fn linear_c<const C: usize>(chs: &[&[f32]; C], ti: f64, u: &[f64], out: &mut [&mut [f32]]) {
    let (len, n) = (chs[0].len(), u.len());
    let last = len as f64 - 1.0;
    let v: [&[f32]; C] = std::array::from_fn(|c| &chs[c][..len]);
    let mut outs = out.iter_mut();
    let o: [&mut [f32]; C] = std::array::from_fn(|_| &mut outs.next().expect("an output a channel")[..n]);
    for k in 0..n {
        // `linear`'s steps, in its order
        let x = ti + u[k];
        if x < 0.0 || x > last {
            (0..C).for_each(|c| o[c][k] = f32::NAN);
            continue;
        }
        let i = (x as usize).min(len - 2);
        let fr = (x - i as f64) as f32;
        let gr = 1.0 - fr;
        for c in 0..C {
            let (a, b) = (v[c][i], v[c][i + 1]);
            let y = a * gr + b * fr;
            // finite exactly where its size is below infinity (a compare of floats, no move to the integer registers)
            o[c][k] = if y.abs() < f32::INFINITY { y } else { gap(a, b, y) };
        }
    }
}

/// A point of `linear` whose value `y` is not finite: `y` itself where both samples `a` and `b` are finite (an
/// interpolation past f32::MAX), else NaN.
#[cold]
#[inline(never)]
fn gap(a: f32, b: f32, y: f32) -> f32 {
    if a.is_finite() && b.is_finite() {
        y
    } else {
        f32::NAN
    }
}

/// The mean of the finite samples `v[r]` of each channel `v` of `chs`, with `r = win(k)` for each point k < `n`, into
/// `out[c][k]`; NaN where the window holds none. The samples are summed in their order in f64 and the sum divided by
/// their number in f64, then rounded to f32: the same values, bit for bit, as that loop for each channel on its own.
/// The channels have one length and every window lies inside it; `out` holds as many slices as `chs`, each at least
/// `n` long. Four sums run side by side (of four channels, or of the next points of fewer), so their additions do not
/// wait on each other. A window is summed whole first: with every sample finite that is the sum of its finite samples,
/// and with one that is not the sum is not finite (a sum of f32 in f64 cannot overflow) and the window is summed again
/// without it.
pub fn means_each(chs: &[&[f32]], n: usize, win: impl Fn(usize) -> Range<usize>, out: &mut [&mut [f32]]) {
    assert_eq!(chs.len(), out.len(), "one output a channel");
    assert!(out.iter().all(|o| o.len() >= n), "an output of every point");
    let Some(len) = chs.first().map(|v| v.len()) else { return };
    assert!(chs.iter().all(|v| v.len() == len), "channels of one length");
    for (chs, out) in chs.chunks(4).zip(out.chunks_mut(4)) {
        match *chs {
            [a, b, c, d] => means_l::<4, 4>(&[a, b, c, d], n, &win, out),
            [a, b, c] => means_l::<3, 3>(&[a, b, c], n, &win, out),
            [a, b] => means_l::<2, 4>(&[a, b], n, &win, out),
            [a] => means_l::<1, 4>(&[a], n, &win, out),
            _ => {}
        }
    }
}

/// `means_each` of `C` channels `chs` with `L` sums side by side: sum `l` is channel `l % C` of point `k + l / C`
/// (`L / C` points at a time).
fn means_l<const C: usize, const L: usize>(
    chs: &[&[f32]; C],
    n: usize,
    win: &impl Fn(usize) -> Range<usize>,
    out: &mut [&mut [f32]],
) {
    let per = L / C;
    let mut k = 0;
    while k + per <= n {
        let wins: [Range<usize>; L] = std::array::from_fn(|p| if p < per { win(k + p) } else { 0..0 });
        let lanes: [&[f32]; L] = std::array::from_fn(|l| &chs[l % C][wins[l / C].clone()]);
        let sums = sums(lanes);
        for l in 0..L {
            out[l % C][k + l / C] = mean(sums[l], lanes[l]);
        }
        k += per;
    }
    for k in k..n {
        let w = win(k);
        for (v, o) in chs.iter().zip(out.iter_mut()) {
            let lane = &v[w.clone()];
            o[k] = mean(sums([lane])[0], lane);
        }
    }
}

/// The sums in f64 of the samples of each slice of `w`, each in its order, the slices side by side.
#[inline(always)]
fn sums<const L: usize>(w: [&[f32]; L]) -> [f64; L] {
    let m = w.iter().map(|w| w.len()).min().unwrap_or(0);
    let head: [&[f32]; L] = std::array::from_fn(|l| &w[l][..m]);
    let mut s = [0.0f64; L];
    for j in 0..m {
        for l in 0..L {
            s[l] += head[l][j] as f64;
        }
    }
    for l in 0..L {
        for &y in &w[l][m..] {
            s[l] += y as f64;
        }
    }
    s
}

/// The mean of the finite samples of `w` from `sum`, the sum of all of them in their order (`sums`).
fn mean(sum: f64, w: &[f32]) -> f32 {
    if sum.is_finite() {
        // every sample a number (and the sum of none +0.0, no point)
        if w.is_empty() {
            f32::NAN
        } else {
            (sum / (w.len() as u32) as f64) as f32
        }
    } else {
        let s = w.iter().filter(|y| y.is_finite());
        let (sum, cnt) = s.fold((0.0f64, 0u32), |(t, n), &y| (t + y as f64, n + 1));
        if cnt > 0 {
            (sum / cnt as f64) as f32
        } else {
            f32::NAN
        }
    }
}

/// `linear` of one channel at every place, for the tests: the definition `linear_each` keeps.
#[cfg(test)]
fn linear_reference(v: &[f32], ti: f64, u: &[f64]) -> Vec<f32> {
    u.iter().map(|&u| super::linear(v, ti + u).unwrap_or(f32::NAN)).collect()
}

#[cfg(test)]
mod tests;
