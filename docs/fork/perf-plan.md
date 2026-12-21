# Performance plan (P2, 2026-11-13)

Goal: the highest waveform rate per time base and channel count, and a responsive UI, on this DHO804. Inputs: the
fork at 0.1.11 + fork features, `upstream-audit.md` (P1). Host timings. Nothing here is measured on the unit yet.

## Where the time goes today

Data path per batch (`ui/src/board/dho/hw.rs`, `hal/src/dho/seq.rs`):

1. hw thread: arm, poll 0x4080 every 500 us (50 us around the first record's earliest completion), let the ring fill up to 25 ms (not at all when one record lasts 25 ms
   or longer: no further frame can be complete in the wait), play, one C2H read of up to 4 MB.
2. hw thread: `decode` every frame of the batch to `Vec<f32>` per channel (up to `1000 / ratio` frames).
3. hw thread: push into `Shared::queue`, then trim it to `QUEUE_MAX` = 96. At short time bases 1000 frames are
   decoded and about 900 are dropped unseen.
4. UI thread, once per screen frame: `drain_but_last` (up to 95 frames), per frame `edge_smooth` + `deposit`
   (dense frames) or `Frame::clone` + `to_record` + `draw_ex` (sparse frames, `x_per_sample > 0.5`, envelope).
   Then `acquire` makes the newest frame a record for measurements, decay, layers, GPU.
5. Re-arm before the decode (arming ahead, on by default since 2026-11-27; `acq.prearm = off` re-arms after it).

Consequence: displayed wfm/s is capped at about 95 x UI frame rate (about 3k to 6k), whatever the FPGA and PCIe
deliver. `fpga.md` puts the PCIe ceiling near 80k frames/s at 1 ch for 0x11f0-point frames; stock reaches about 190k
at its fastest setting. The host software is the bottleneck, as `fpga.md` already concludes.

All threads of oos-ui inherit the A72 affinity (`pin_to_big_cores` in `main.rs` before the source starts): UI loop
and hw thread share cpu4/cpu5. The GPU helper is moved to every core when it starts (`placement::to_all_cores`,
since 2026-11-26: on the A72 only it waited behind both). Web encoder and `MeasWorker` sit on the A53s. The xdma
completion thread (`poll_mode=1`) is unpinned and busy-polls for the whole DMA time. This was the placement before
item 6; since item 6 is on by default it is what `perf.place = off` goes back to.

## Host measurements

Apple arm64 host, release build, scratch copy (not committed). Unit estimates assume an A72 at 1.8 GHz is about 4x
slower on these loops. Replace with the same benches on the unit.

| path | 1408 pt (100 ns/div) | 12.5 k pt (1 us/div) | 100 k pt (10 us/div) |
|---|---|---|---|
| `decode_volts`, 1 frame 1 ch | 0.5 us | 4.2 us | 34 us |
| `edge_smooth`, span half screen (today) | 3.6 us | 29 us | 229 us |
| `edge_smooth`, span 16 columns + 64 | n/a | 1.3 us | 8.1 us |
| `deposit` f32 into 970 x 448 | 5.7 us | 8.0 us | 17.5 us |
| `to_record` (sparse/envelope fallback) | 36 us | 54 us | 382 us |
| `draw_ex` of the 3600-point record | 7.2 us | 7.5 us | 7.8 us |

- Decode 4 MB, 1 ch: current f64 per sample 0.75 ms, f32 affine 0.15 ms.
- `Phosphor::decay`, 4 maps 970 x 448: 279 us per screen frame (branch per pixel blocks vectorising; off channels
  decayed too).
- `edge_smooth` is 70-90 % of the dense fast path, and 60 % of `to_record` at 100 k points.

## Ranked plan

Gain is the expected effect on the unit; "est" means derived from the host numbers and the code, not measured.

| # | item | gain (est) | effort | risk | host test | opt-in | merge cost |
|---|---|---|---|---|---|---|---|
| 1 | Draw every frame: deposit worker fed per batch | displayed wfm/s at <= 10 us/div from ~3-6k to the acquisition rate (5-10x) | L | M | yes | yes, until unit check | M: new module, ~15-line hook in `ui.rs` step |
| 2 | Decode only frames that reach the queue | -90 % hw-thread decode at <= 1 us/div 1 ch (~4 ms per batch on A72), shorter batch cycle | XS | L | yes | no | L (fork's hw.rs loop) |
| 3 | Narrow-first trigger refinement | `edge_smooth` 20-30x cheaper when the hardware point is near the edge; fast path 3x per frame at 1-10 us/div; `to_record` -55 % at 100 k | S | L | yes | no | L-M (upstream `fastdraw.rs`, `record.rs`; offer upstream) |
| 4 | Sparse fast path (no `to_record` per frame) | 4x per frame at <= 200 ns/div 1 ch, where wfm/s peaks | M | M | yes (pixel compare) | until shots match | M (`fast_draw` in `ui.rs`) |
| 5 | Prearm + xdma interrupt mode + MPS 256 on by default | decode leaves the dead time (2-6 ms per batch); frees ~15 % of an A72 from busy-polling; +8 % link | XS (unit session) | M | partly (exists) | already opt-in; flip after check | L |
| 6 | Thread placement and xdma IRQ affinity | stable UI frame time; a second core for deposit; no poll thread on the A72s | S | L | CPU-set logic only | no | L |
| 7 | FPGA compression for live view at >= 2 us/div, envelope in the fast path | 10 us/div 1 ch: 200 kB -> ~8 kB per frame, 20 -> 500 frames per batch; 5-20x rate where record time allows | M | M-H | yes (plan, decode) | yes | M (`batch_plan` shared with upstream) |
| 8 | f32 decode, no per-frame allocations | ~2-3 ms A72 per 4 MB batch; no mmap/page faults for frames >= 32 k samples (musl malloc) | S | L | yes | no | L (fork-owned decode) |
| 9 | Peak decimation (0x1004 bit 1) for deep memory and slow time bases | deep window 1.25 MB -> ~8 kB per frame; true peak detect; records/s at 10 M toward the 8 ms record bound | M | M | plan only | yes | M (upstream deep-window code) |
| 10 | DVM 0x2244-0x2258 for background Vpp/RMS/mean | no full raw record per pass for background stats at deep memory | M | M | plan only | yes | L (new module next to `counter.rs`) |
| 11 | Phosphor decay branchless, on channels only | 0.5-1 ms per screen frame on A72 | XS | L | yes | no | L (offer upstream) |
| 12 | Smarter batch wait | lower latency at low trigger rates; fewer polls at slow time bases | S | L | yes (sim engine) | no | L |
| 13 | Mali deposit (additive line strips into R16 maps) | only if CPU deposit stays below the PCIe ceiling after 1+6 | L | M | yes (oos-gpu host test) | yes | H (upstream `oos-gpu.c` protocol) |

Not recommended now: FPGA sinc chain, hi-res FIR (no FPGA mode bit), skipping the 45 dead
register writes (posted writes, microseconds per configure; do it only as cleanup in the fork's step lists).

## Notes per item

1. Deposit worker. A thread owned by the fork (`ui/src/drawpipe.rs`) gets each batch as an `Arc` of the decoded
   channels or of a DMA buffer copy, plus a snapshot of the screen mapping (time/div, delay, V/div, offsets, map size,
   trigger level, slope, hysteresis, dots). It deposits every frame into its own u16 maps. The UI takes the maps once
   per screen frame (swap, saturating add, before decay) and keeps only the newest frame for `acquire`. A mapping
   change bumps a generation counter; stale batches are dropped. Keeps `fast_draw` statistics (`FastPath::edges`).
   Per frame on the A72 at 1408 points: about 25 us est, 40k frames/s per core; two A53 workers with private maps add
   about the same again. Host test: identical maps to the current UI path on a fixture batch.
2. In the batch loop, `skip(shown - QUEUE_MAX)` before decode, `n` still counts every frame. Superseded by 1 for the
   fast path, still right for the queue.
3. Search `16 x column + 64` samples around `pre` first; fall back to the half-screen search when nothing is found.
   Same answer whenever the near search finds an edge with its lead-in intact; the unit's `FastPath::edges[0]` rate
   shows the hit ratio. Applies to `fast_draw` and `to_record`.
4. Sparse frames: refine with `edge_near` (narrow), sinc-interpolate only the screen window (polyphase, fixed taps,
   NEON-friendly), then `draw_ex`. Removes the per-frame `Frame::clone` and the 3600-point record. Default once
   screenshots match `to_record` at 5, 20, 100, 200 ns/div.
5. Code exists (B10). Unit checks: `/proc/interrupts` counts on IRQ 241 with `poll_mode=0`; ten minutes without
   time-outs; prearm with a settings change mid-wait; long read with data check at MPS 256.
6. On by default (ADR 0111): cpu4: UI loop + GPU helper. cpu5: hw thread (with `perf.place = off` the old
   shared-big-core placement, and the helper goes to every core). Deposit workers, `MeasWorker`, web: A53.
   `oos-fpga-up` writes the xdma IRQ to an A53 (`/proc/irq/241/smp_affinity`). No SCHED_FIFO until the hw thread is
   shown never to spin.
7. 0x1170 compression to 2-4 points per screen column when frames exceed the screen width. Needs envelope support in
   the fast path (today `f.envelope` falls back to `to_record`) and a raw newest frame for measurements. Open
   hardware question: can the last frame of a batch be played a second time uncompressed? If not, take a raw batch
   every N-th batch.
8. `decode_volts`: precomputed f32 `a`, `b` per channel (f32 rounding differs from today by at most 1 ulp; the
   bit-identity tests need a tolerance). Drop the `on: Vec` (audit). Frame buffers return to the hw thread through a
   pool, so musl's mmap path for blocks >= 128 kB is not hit per frame.
9. At divider 1/4/8 the pairs are exact (min, max over 2N, merged across cores). The low-rate path is 6.25x denser
   with overlapping windows not yet decoded, and divider > 8 semantics are open: opt-in, compare with software peak
   on a glitch fixture on the unit first.
10. The 0x1040-0x1048 measure unit is per ADC core and pre-decimation: calibration and auto-set only.
11. Write `*x = ((*x as u32 * k) >> 16) as u16` without the zero test (0 stays 0); skip maps of channels that are off.
13. Mali-T860 with additive blending could deposit far more polylines than the CPU, but it changes upstream's GPU
    helper protocol. Decide after 1 and 6 are measured.

## Step 0: unit baseline (blocked on SD cards, item C)

Per time base (5 ns, 100 ns, 1 us, 10 us, 200 us, 1 ms/div) x 1/2/4 channels: wfm/s, `:SYSTem:STATe?` parts, the
`acquire_batch` log line (frames, fill time), `top -H -d 1` per thread and core, `/proc/interrupts`. Run the host
benches above on the unit too to replace the 4x assumption.

## P3: benchmark guards for the fork's fast paths

Extends the audit's guards 1-5 (allocation counts, early trigger end, decode ratio). Deterministic guards run in the
normal `cargo test`; timing guards are `#[ignore]` ratio asserts, run by a `tools/perf-guard.sh` step in the sync
checklist.

| guard | kind | protects |
|---|---|---|
| frames decoded per batch <= frames delivered to consumers | count, deterministic | 2 |
| drawpipe maps equal the UI fast path on a fixture batch; frames deposited = frames read | equality + count | 1 |
| narrow-first refinement equals the wide search on fixtures where the edge is within the window | equality | 3 |
| `edge_smooth` narrow / wide time <= 0.2 | ratio, ignored | 3 |
| sparse fast path / (`to_record` + `draw_ex`) time <= 0.4; pixel compare within tolerance | ratio + equality | 4 |
| f32 decode within 1 ulp of the f64 reference; time <= 0.5 x f64 path | equality + ratio | 8 |
| no allocation per frame in the batch loop after warm-up (counting allocator) | count | 1, 8 |
| big/little CPU sets from a fake sysfs tree; hw thread and workers on the intended sets | deterministic | 6 |
| `decay` time per map <= 0.3 x the branchy reference | ratio, ignored | 11 |

Ratios, not absolute times: hosts differ, ratios between two paths on the same host are stable. Keep a reference
copy of each replaced function in the test module so the ratio has a fixed baseline.

## Status

Item 8, HAL part (branch perf/hal, 2026-11-13). Host M3 Max, release, one 4 MB batch:

| case | upstream two-pass ms | f64 fused ms | f32 fused ms | f32 into kept vectors ms |
|---|---|---|---|---|
| 1 ch, 1420 x 2816 B | 1.45 | 0.71 | 0.40-0.44 | 0.37 |
| 1 ch, 20 x 200 kB | 1.31 | 0.67 | 0.33 | 0.32 |
| 2 ch, 1000 x 4000 B | 2.2 | 0.77 | 0.42 | 0.38 |
| 4 ch, 500 x 8000 B | 2.2 | 1.06 | 0.58 | 0.56 |

The f64 fused column is a clean reference copy (collect); the library's f64 version measured 1.38 ms because its
`extend` did not vectorise. f32 error: under 0.01 code. The loop is near memory bandwidth, so f32 gains 1.6-2x, not
the 5x of the arithmetic alone.

- `seq::decode_volts_into(bytes, mask, cal, &mut [Vec<f32>; 4])`: no allocation once the vectors have room.
- `decode_volts` keeps its signature: oos-ui builds unchanged.
- Left for the ui: per-frame allocation in the batch loop goes away only when `hw/decode.rs` `decode` takes recycled
  vectors (a pool the UI thread returns dropped frames' `ch` vectors to) and calls `decode_volts_into`. Until then
  every frame of >= 32 k samples per channel is a fresh musl mmap.

## Status of the raw deposit (branch perf/deposit)

The unit's four A53 workers ran at ~90 % at 10 us/div, 100 k points (unitlab), where compression is not allowed
(mask, zones, zoom, Peak, non-DC). Host profile of one worker frame (M3, release, 100 k points, sine fixture of the
drawpipe tests): decode 17 us, trigger refinement 11 us, deposit 43 us per channel, of which 30 us were the vertical
spans: one read-modify-write per pixel, each a row (1940 bytes) from the last.

- `fastdraw::deposit` works out the spans of a frame first (`spans`, per column rows lo..hi into a per-thread array),
  then adds them column by column as before when they are short, or row by row over the rows the frame touches when
  they are long: a branchless pass per row that adds `wgt` where the row lies in the column's span (NEON: cmge.8h,
  and, uqadd.8h, eight pixels per step; checked in the release asm). Threshold `sweep_cost`: pixels > rows x
  columns / 8 (host-tuned; on the A53, where a scattered pixel costs more against a vector step, the sweep would pay
  off earlier).
- Column min/max: `fastdraw::min_max` through the board's kernel table (ADR 0083); the DHO800/DHO900 kernel in
  `ui/src/board/dho/kernels.rs` is NEON with four min and four max accumulators (fminnm/fmaxnm .4s, 16 samples per
  step) instead of one compare chain per sample.
- Output bit-identical: `deposit_is_bit_identical_to_the_scattered_writes` compares with the old function
  (`deposit_reference`) over 9 signals (incl. NaN gaps, clipping, flat), 3 lengths, 6 mappings, 4 vertical scales and
  saturation; both ways of adding occur in the corpus. `min_max_equals_its_reference` holds the NEON kernel to
  `oos_dsp::kernels::min_max`.

Host results: deposit per channel 0.37-0.98 of the old (sine 0.49, noise 0.37, square 0.87, clipped full-height
0.98; `perf_guard_deposit_spans`, guard <= 1.25). Worker frame decode + draw at 10 us/div: 1 ch 114 -> 72 us, 2 ch
181 -> 81 us; `perf_guard_deposit_worker_per_frame` at 125 k points: frames mode 130 -> 85 us, one pipeline core 155
-> 113 us. Not measured on the A53.

Drawn from the read-out words (branch perf/codes): a worker frame of at least `CODES_MIN_BYTES` (64 kB) with 1 or
2 words per group (`CODES_MAX_STRIDE`), no per-frame measurements, lines, DC or HF-reject trigger coupling and at
least 2 samples per column is drawn by `drawpipe::draw_frame_codes` without the f32 copy of its channels. The board
gives the frame's fields and where each channel sits (`hw::codes_into`, hal `seq::code_map`); the deposit takes the
per-column extremes of the 16-bit words (NEON ld1/ld2 + umin/umax) and converts only those to volts: the word-to-volt
mapping is monotone (an exact subtraction, then a rounded multiply and subtraction), so this is exact. The trigger
source is decoded only in the near window of `trignear::edge_smooth_near` (`edge_near_window`, the same arithmetic
with absolute indices), all of it only where the wide search is needed. Output identical: picture and trigger
statistics equal to decode + `draw_frame` over 7 set-ups x 3 signals x 4 trigger/display variants, incl. the wide
fallback, and through the pipe workers. Host (M3) per frame: 1 ch 100 k 47 -> 30 us (0.64), 2 ch 70 k 0.72, CH1+CH3
50 k 0.68, 1 ch 40 k 0.75 (`perf_guard_codes_per_frame`, limit 0.9). The read-out is half the size of the f32 copy and
is no longer written and read back, so the A53 (512 kB L2) should gain more; not measured. Smaller frames and 4
channels (each channel's deposit reads every group: 0.95 on the host) keep the decode.

Since step 4 of the draw pipeline ([plan](../draw-pipeline-plan.md#step-4-shared-column-pass-over-codes)) the workers
draw every channel of a frame in one walk over its groups (`fastdraw::deposit_lanes`, NEON ld1/ld2/ld4 for all words of
a group at once), and three or four channels take this path too (`CODES_MAX_STRIDE` is gone).

Not changed, for the next step:
- Dots (`deposit_dots`, the default display), branch perf/dots: one add per sample is a chain of read-modify-writes on
  one pixel wherever samples repeat the row before (flat tops, slow edges), each waiting for the last (230 us at 100 k
  points flat on the host, 80 us for noise). Now a column whose predecessor had more than half its first 32 samples
  repeating adds each run at once (`run x wgt`, saturating like the single adds); other columns stay one add per
  sample. Bit-identical (`dots_are_bit_identical_to_one_add_per_sample`: 9 signals, 3 lengths, 4 mappings, 4 scales,
  saturation). Host per channel at 100 k (`perf_guard_dots`, limit 1.25): flat, square 0.27, ramp 0.32, sine 0.77,
  noisy square 0.89, noise and clipped 1.00. Drawing dots from the read-out words was slower (1.3x: the per-column
  volt conversion through the board's loop), so dots kept the decode. Since step 7 of the draw pipeline
  ([plan](../draw-pipeline-plan.md#step-7-dots-from-the-codes)) a table of the row of every code replaces the
  conversion, and the workers draw Dots from the words.
- Four channels from the words in one pass per column (one ld4 for all channels) instead of one pass per channel.
- Per-frame statistics (`framestats`, measurements on), branch perf/stats: `Values::of` took a finite-check pass, a
  pass with compare-select extremes and f64 sums, and a second pass for the standard deviation. Now the extremes come
  from `fastdraw::min_max` (NEON), the sums from one f64 pass whose non-finite result stands for a NaN or infinity in
  the samples, and the standard deviation from those sums where avg^2 <= 256 x variance (relative error under 3e-14;
  else the second pass as before). Max, Min, Mean and RMS are bit-identical to before (same sums in the same order);
  Std dev within 1e-12 relative (`std_from_one_pass_stays_within_1e_12_of_two_passes`, incl. DC with little noise and
  sparse pulses, which take the second pass). Host, 125 k-point window, all cheap measurements: 109 -> 40 us
  (`perf_guard_framestats`, limit 0.7).

## Status of item 7 (branch feat/compress)

Done, on by default since 2026-12-07 (`acq.compress = off` switches it off, `docs/fork/compress.md`): FPGA
compression at k = floor(samples per column / 4), from k = 3 (`K_MIN`, 12 until 2026-12-09; 7 for large frames),
for records up to 1 M points where the dense fast path applies; the
newest frame of each batch is read again raw (`seq::read_raw_again`) for the record; pairs drawn by
`compress::deposit_pairs`. Host: 10 us/div 1 ch 20 -> 299 frames per batch, decode + draw 117 -> 12.9 us per frame.
Unit procedure in compress.md: passed on a DHO804 2026-11-13 (fork rounds 5 and 8). DHO924S 2026-12-08: +23 to +51 %
at 5 to 50 us/div; the slow time bases lost records (1 ms/div 100 k -50 %) because frame 0's edge check left frames of
pairs out, fixed since (compress.md, "Why `K_MIN` is 3"). The rerun: 1 ch 5, 10, 50 us/div +56, +45, +35 %, 2 ch
10 us/div +74 %, 1 ms/div 1 M +53 %, 1 ms/div 100 k level, but 100 and 200 us/div -2.3 and -11.5 % (in the
acquisition, where the raw read keeps pace with the record). Since then compression is engaged only where it gains
(`policy::compress::gains`: raw bytes a second of recording above 200 MB/s, or a raw record over 100 k points;
compress.md "Where it gains"); that rule's own unit run is pending.

## Status of the UI items (branch perf/ui)

- 2 reverted (every acquired frame is to be used, see the deposit pipeline).
- 3 done, default on: `trignear::edge_smooth_near` in `fast_draw` and `to_record`. The near answer is kept only when
  the comparator state proves it equals the wide search (module comment), else the wide search runs. Guards: equality
  over a synthetic corpus (42 k cases, half answered near), two adversarial fallback frames; ignored timing test, host
  ratio 0.04-0.05 (30 -> 1.4 us at 12.5 k points, 231 -> 8.5 us at 100 k).
- 6 done, on by default since it was verified on the unit (DHO924S, 2026-12-08; ADR 0111): `placement::place` puts
  the frame loop and GPU helper on cpu4, the hw thread on cpu5; workers run on the A53s. Measured with the same build
  with and without `perf.place = off`: each thread only on its core, step times and gap p95 lower with placement on
  (1 ch 1 us/div: step p95 3.9 against 4.8 ms, gap p95 45 against 59 ms), records/s within ±7 %. `perf.place = off`
  in system.conf (or OOS_PLACE=0 for oos-ui alone) is the way back to the old shared-big-core placement, not to
  unrestricted affinity: `main.rs` and `start_gpu` still call `pin_to_big_cores`, so the frame loop and the hw
  thread share cpu4/cpu5 and the GPU helper goes to every core (`to_all_cores`). Guard: plan from a fake sysfs tree.
  xdma interrupts: `rootfs/board/dho/bin/oos-irq-place`, run by `oos-board bring-up` after the cold boot (one fork
  line in `oos-board`), writes the little-core mask (0xf on the RK3399, from `cpu_capacity`) to
  `/proc/irq/<n>/smp_affinity` of every `xdma` line in `/proc/interrupts`; a no-op with `perf.place = off`, never
  fails the bring-up. Checked on the host with a fake /proc and /sys under busybox sh, and on the unit (2026-12-08:
  irq 78 to 0xf, nothing with `perf.place = off`). With poll_mode=1 (the default) there is no xdma interrupt: the
  completions run in xdma's own per-CPU kernel threads, which the script cannot move (they are bound per CPU); the IRQ
  step matters with `xdma.params = poll_mode=0` (item 5).
- Acquisition priority and clock floors (idea from fumingcaps' fork, release v0.2.1), default on, verified on the unit
  (DHO924S, 2026-11-25: 62 device tests pass, one thread at FIFO, 1416 MHz and 600 MHz in RUN, back at STOP, 39 °C;
  shown waveforms a second +2 to +7 % at 5 to 200 ns/div):
  the hw thread runs at `SCHED_FIFO` 1 with `SCHED_RESET_ON_FORK` (`placement::realtime`; `perf.fifo = off` or
  OOS_FIFO=0 turns it off; a refusal is logged once and the thread stays at normal priority). While the hardware
  acquisition runs, `clockfloor` raises the first big core's cpufreq `scaling_min_freq` to the step at or above
  1416000 kHz and the `*.gpu` devfreq `min_freq` to the step at or above 600 MHz, never lowering a higher minimum; STOP
  and the end of oos-ui write back the values from before (`perf.clocks = off` or OOS_CLOCKS=0 turns it off).
  Before raising a minimum, oos-ui saves its prior value in a tmpfs receipt. A restart uses the receipt to recover
  the exact value. Failed restores keep their entries for retry. The earlier unit test covered ordinary RUN/STOP,
  not crash recovery. Receipt publication, restart recovery and failed restores have been tested with fake sysfs
  only, not on hardware.
  The GPU helper's 400 MHz floor goes through the same module. Thermal limits still win (the kernel caps a minimum at
  the cooling's maximum). Guard: apply against a fake sysfs tree. Unit check: `chrt -p` of the hw thread (or
  `policy` in `/proc/<pid>/task/<tid>/sched`), `scaling_min_freq` of `cpu4` and `min_freq` of the GPU in RUN and after
  STOP, wfm/s and UI frame time with and without the switches.
- 4 done, default on, bit-identical: `sparse::draw` replaces `Frame::clone` + `to_record` + `draw_ex` for sparse
  frames with an edge trigger found on a channel (else `to_record` as before). Most of the cost is `lanczos8`
  (30 of 40 us per channel at 3600 points), not the clone (5 %). `sparse::lanczos8_many` sums eight points at a time,
  each in `lanczos8`'s order, so the points are the same bits. Host ratio 0.60-0.62 (40 -> 24 us per channel). The
  plan's 4x needs a polyphase kernel over the screen window only, which changes pixels. Guards: pixel equality over
  612 set-ups (450 answered by the new path), ignored timing ratio <= 0.8.
  Since 2026-11-26 the points of sparse frames (the sparse path's and the screen record's alike) come from a
  fixed-point kernel, as fumingcaps' fork computes them since its release v0.2.1 (`interp::lanczos8_fixed`): the
  positions in steps of 2^-36 samples, the samples a frame's points read as 16-bit steps of their range, the 1024
  phases of `lanczos8`'s kernel in steps of 2^-14 (each phase summing to exactly one), 16-bit products in 32-bit
  sums, two points at a time and the points between the same two samples on the same 16 neighbours. Within about
  1e-4 of the samples' range of `lanczos8` (the phase rounding of 1/1024 sample is the larger error of both), at
  most one pixel from its picture over 53 set-ups (sines to 0.45 of the sample rate at full scale, a noisy square;
  most pictures differ in a pixel somewhere). One A53 of the unit, 1 channel at 5 ns/div: 347 -> 148 us for the
  3600 points of a frame. Record ends and frames with a sample that is not finite keep `lanczos8`.
  Since 2026-12-09 the inner points are the kernel `kernels::grid16_fixed` of the board's table (ADR 0083), and
  both callers (`sparse::draw_points`, `wave::record::resample`) take the board's: on the DHO800/DHO900 NEON, four
  points a step, their sums turned to f32 together, one load of the window where four points lie before the same
  sample. The same bits as the reference (`grid16_fixed_equals_its_reference_bit_for_bit`). Host (M1, 3600 points):
  5.1 -> 2.9 us at 5 ns/div, 6.0 -> 3.4 us at 50 ns/div, 10.9 -> 5.0 us at 0.69 samples a point; not yet measured on
  the unit.
  The lines of the 3600 points are the kernel `kernels::line_spans` (`oos_dsp::lines`, ADR 0083) since 2026-12-10: at
  4 channels and 5 ns/div the drawing of a record was 86 % of the sparse path on the host (M-series, release, per
  record of four channels: decode 0.26 us, interpolation 12 us, `draw_ex` 79 us, of it 12.7 us a channel in the
  geometry of `trace_lines`: a branchy walk over all points with a division, four clamps and two roundings at each of
  the 970 column crossings, all depending on the view and not on the record). The board's version works from a plan
  of the view kept with the point columns (the runs of points of each column, the fractions of each crossing):
  the rows in one pass, one min/max a run, the two pieces of a crossing from the planned fractions (`spans`). The same
  spans for every input (`the_planned_spans_are_the_reference_spans`, `line_spans_equals_its_reference`; the reference
  is the per-point walk, moved into `oos-dsp`); it hands over to the reference where a crossing skips a column or a
  row is not finite or beyond 1e30. Since #1218 the kernel rounds each column once, as the hull of its pieces
  (`hull`: a run of at most 8 points, rows within ±65,536, fewer than 4,096 points, crossings of the reference's
  form), and falls back to `spans` where these conditions do not hold; host 4.3 us a channel, 0.34 of the reference.
  Before this change (`spans` alone), host: the kernel 12.6 -> 7.6 us a channel (`perf_guard_line_spans`), the four
  channels' `draw_ex` 79 -> 39 us and the record 91 -> 51 us. That step alone was not measured on the unit: the
  division and the branches it removes are not cheaper on an A53, so a gain there was expected, not known.
  A frame drawn as its record (High res, Peak below the full rate: `wave::drawn_as_record`) is drawn by
  `wave::draw_record`: the record's points into buffers kept per thread, without the copy of the frame and the record
  around them. The points of the channels of one length come together (`oos_dsp::interp::linear_each` where a point
  has fewer than two samples, `means_each` for High res above that): a place's index and fraction, or its window, once
  for all channels, a point checks its samples only where its value is not finite, and the High res sums of four
  channels (or of the next points of fewer) run side by side, each in its order. The same points bit for bit
  (`linear_each_is_linear_of_each_channel_bit_for_bit`, `means_each_is_the_in_order_mean_of_each_channel_bit_for_bit`,
  `the_points_are_the_one_channel_loops_bit_for_bit`, `draw_record_draws_the_picture_of_the_record`). Host (M1,
  release, the fast path's record of a frame): 4 channels 1 us/div High res (0.87 samples a point) `to_record`
  20.2 -> 13.1 us and the frame drawn 49.6 -> 40.1 us; 4 channels 10 us/div 140 -> 63 us and 189 -> 98 us; 1 channel
  1 us/div 21.5 -> 14.4 us; 1 channel 10 us/div 61 -> 27 us (a scratch bench of the record route; the ignored `perf_guard_record_points` keeps only the ratios, the channels together 0.59 and 0.42 of the one-channel loops).
- 1, batch pipeline (`drawpipe.rs`), the only draw path of the hardware since 2026-11-18 (ADR 0059; the default since
  2026-11-16, ADR 0029). Until then `acq.pipeline` in system.conf, `OOS_PIPELINE`, Acquire > Draw path and
  `:SYSTem:PIPeline` chose between it and the frames path (every frame through the UI queue, the workers off), which the
  numbers below call "frames mode"; that path, its switch and the setup key `draw_path` are removed (an old
  `acq.pipeline` line is dropped, `:SYSTem:PIPeline?` answers `BATC`). Every frame is used: the hw thread decodes only
  the newest frame of a batch for the queue and lends the read-out buffer itself (a pool of 3 `DmaBuf`, no copy;
  `DmaBuf` is a plain heap buffer, the xdma read can target any of them) with the other frames to 2 deposit workers on
  the A53s. Each decodes its share into kept vectors (`hw::decode_into`, `decode_volts_into`), refines the trigger and
  draws with `draw_frame` (the body of `Ui::fast_draw`) into its own maps, counting the trigger statistics. Once per
  refresh the UI adds the maps and the statistics (`FastPath::edges`, `FastPath::off` cover every frame). Busy
  workers, older settings and an older mapping drop work, counted. Where the fast path does not apply the hw thread
  queues every frame as before. Counters acquired / used / dropped: `:SYSTem:STATe?` and `stat` (`pipeline Batch|Off
  ... acquired .. used .. dropped ..` at the end of the line; `Off` with a source other than the hardware), System info
  "Frames used".
  Guards: batch picture == `draw_frame` on every frame one by one over the same frames (dense, sparse, dots, 1-2
  channels, split over 2 workers), trigger statistics equal, buffers come back, stale/busy work dropped and counted with
  dropped = fed - taken.
  The frame loop's share (issue #186, unit at 10 us/div: batch 14-19 frames a second on screen, frames 20-25): each
  worker and the helper had a mailbox, and the UI added every map of each, 4 x 970 x 448 pixels per mailbox, also the
  maps of channels that are off; in the host test about 4.9 sets a screen, 8.5 M pixel adds (about 50 MB read and
  written, a memory-bound pass that the A72 cannot keep in its cache), plus waits for a worker that added into its
  mailbox under the lock. Now each worker and the helper draw on into their maps over their batches and once a screen
  (after their first batch since a merge) fold them into one set in a shared mailbox, on their own cores and outside
  the lock (the UI never waits); after their other batches they park the maps in their slot and take them up again.
  The UI swaps the set in for minimum persistence (no pixel touched) or adds the maps of the channels on (one map per
  channel); without a whole set it takes a parked one. A set is cleared only in the maps it used. A batch's read-out
  buffer goes back with its last frame drawn, not when every worker holding the batch lets it go. While the workers
  have batches the fast path draws the few queued frames (the newest of older batches) on the frame loop alone: its
  helpers would wait for the small cores the workers keep busy; without batches (one frame each, slow time bases)
  it draws with its helpers as the frames mode did. Pictures equal to before (guards above, and the merge of 12
  batches while the drawers fold equals 12 times the batch's picture). `perf_guard_batch_step_at_10_us_per_div`
  (host M3, 16 frames of 250 kB a step, 4 workers; the frames mode is now its arm "queue", the frames pushed to
  the queue with the workers on and idle): merge 0.64-0.69 ms with 8.5 M pixels before, 0 with minimum
  persistence and 0.03-0.13 ms (0.43 / 0.87 / 1.74 M pixels for 1 / 2 / 4 channels) with persistence after; frame
  loop per step 1 / 2 / 4 channels 5.4 / 3.3 / 3.3 ms before, 4.8 / 2.8 / 2.7 ms after, frames mode 7.5-8.7 /
  5.0-5.4 / 4.3-4.7 ms. Unit (DHO924S, verified on the unit, 2026-11-18) with the shared mailbox folded after every
  batch: 10 us/div 28.5-29.3 screens a second in batch mode (was 14.4-19.2), but more frames dropped at 4 channels
  (37 -> 47 %): the set was folded 4-5 times a batch (once a drawer), each a 4-map add on an A53 while the worker
  held the batch and with it its buffer, and was out of the mailbox so often that most screens found none. The
  parking is not measured on the unit yet. `perf_guard_batch_at_a_fixed_rate` (host M3, the unit's loop at a fixed
  batch rate, 3 buffers, 4 workers, 29 screens a second), dropped for want of a buffer at 4 channels with a batch
  every 400 / 250 us: mailbox per drawer 31-37 / 55-57 %, shared mailbox folded after every batch 40 / 61 % with
  the median screen getting 0-8 frames, parked 1-13 / 33-41 % with even screens (host numbers vary with its load).
  Counters: every frame read and neither queued nor lent to the workers counts as dropped (frames 0 and 1 left out of
  a batch, frames the screen does not take, frames the fast path skips); before, those were in the UI's own `hw
  dropped` only, and acquired - used - dropped grew with them. Drops for want of a buffer (the workers behind the
  acquisition) are counted in the pipeline's counters only; at short time bases they are the limit of batch mode: 4
  A53 draw about 3 k frames/s at 10 us/div (estimate above), fewer than the acquisition delivers.
  Admission (ADR 0081, verified on the unit 2026-11-25; from fumingcaps' fork, release v0.2.1): the workers measure their time per frame (a moving average per
  batch and mapping of the drawing alone, `draw_range`; since #952 the folds of the maps into the set for the screen
  are not in it) and grant the frames they draw in 33 ms; a batch planned with more than 4 frames arms at most that many
  (at least 5), and before it arms the thread waits, drawing with the workers, while they hold
  the buffers it needs (at most 200 ms, then as before). Unit 2026-11-25 before it, 1 channel at 5 ns/div: about
  53,000 frames/s delivered, 6,400 in the picture, the four workers 96 % busy. With it `dropped` loses the batches
  without a buffer (expected near 0) and `acquired` (frames read) falls towards `used`; to measure on the unit:
  acquired / used / dropped a second and screens a second at 5 ns, 100 ns, 10 us and 1 ms/div, 1 and 4 channels.
  Unit (verified on the unit, 2026-11-18) with the parking: 28.7-29.4 screens a second at 10 us/div; frames a second
  in the picture against the build before the shared mailbox: 1 channel +4-8 %, 2 channels equal, 4 channels -9 to
  -14 % at 1 and 10 us/div. There the batches are fewer than the screens, so every drawer of a batch hands its maps on
  after it: about 4 folds a batch, each four 970 x 448 maps added on an A53, where the mailbox per drawer was mostly
  taken empty. Folds and clears now touch only the blocks of 64 pixels that hold counts (`add_map`, `clear_map`): a
  trace covers a small part of a map (23 % of the blocks for 40 frames of a sine of 31 periods across the screen),
  and a fold on a small core is memory-bound. Not measured on the unit yet. Tried and left: a worker claiming half a
  batch (two drawers a batch, half the folds): on the host (M3) at 4 channels, a batch every 400 us, 34-49 % dropped
  against 2 % with 4 frames a claim, as a batch then waits for two workers while the others have none.
  1 ms/div (unit: 18 of 37-39 records a second in the picture, the earlier build 38): a batch plans 20 frames (4 MB a
  read) and waits up to 25 ms for them; a batch of two frames gives the screen one, as frame 0 is left out of a batch
  of several (issue #5, since 2026-11-16), in the batch path and the path without batches alike. The frame loop uses
  every record of batches of one frame (`batch_mode_uses_every_record_at_1_ms_per_div`), with the fast path's helpers
  as before batch mode's changes, and the batch sizes are the acquisition thread's. Issue #220: the batches there hold
  two frames (frame 0, held from before the arm, and one more in the 25 ms wait for a 16 ms record); frame 0 of a batch
  of up to four is now kept when its edge is at the trigger point (acquisition-start.md, "Frames 0 and 1 of a batch").
  Not yet run on the unit.
  Later (2026-12-10, DHO924S, main): 1 ch 1 ms/div read 46 records a second (the fork's release v0.2.2: 58, of some 62
  the record of 16 ms allows). The loss is the rule's 25 ms wait after the first record: a batch of two records is
  complete 16 ms after the first, and the wait went on to 25 ms for a third due at 32 ms, about 9 ms of every 43.5 ms
  batch. The fill now ends when no further record can complete in it (`seq::Fill::can_come`,
  [acquisition-start.md](../protocols/acquisition-start.md)); expected 57 to 58, not yet measured on the unit; the bound counts from the arm for a batch armed ahead and read late.
  `perf_guard_deposit_worker_per_frame` (host M3): one worker costs 0.99-1.09 x the frames mode per frame; 2 workers
  40 k frames/s at 100 ns/div (1408 pt, sparse: 3600 interpolated points per frame), 83 k at 1 us/div, 13.5 k at
  10 us/div. A53 estimate (not measured): about 8x the host per frame (A72 about 4x, A53 about 2x an A72), so 2 A53
  workers reach about 5 k frames/s at 100 ns/div and 10 k at 1 us/div. At short time bases they will not keep up with
  the acquisition: the sparse interpolation dominates (polyphase kernel, item 4, needs the unit's screenshot check),
  and the A72 hw thread may take a share.
  Work sharing: one worker per little core (`placement::little_count`, 4 on the RK3399, 2 where all cores are alike).
  Workers claim 4 frames at a time from the batch. The hw thread claims single frames while the ring fills, with or
  without prearm, through `seq::acquire_batch_idle` (hal: an idle hook called instead of the 200 us sleep, the frame
  count read after every call, so the read waits at most one frame; no change when unset; hal test
  `idle_during_ring_fill`). Host per frame on one core (M3, perf_guard): 50 us at 100 ns/div (1408 pt, sparse), 25 us
  at 1 us/div, 163 us at 10 us/div; 4 workers 75 k / 116 k / 16 k frames/s. Estimate (not measured; A72 about 4x the host, A53
  about 8x): 4 A53 reach about 10 k frames/s at 100 ns/div, 20 k at 1 us/div, 3 k at 10 us/div; the A72 helper adds up
  to 5 k / 10 k / 1.5 k when its wait is long.
  Arm ahead (`seq::prearm`): the next batch is armed before the decode of the current one. On by default since it
  was verified on the unit 2026-11-27 (the whole device test with it on); `acq.prearm = off` in system.conf or
  OOS_PREARM=0 is the way back.
  Fast interpolation, opt-in `acq.interp = fast` / OOS_INTERP=fast (`sparse::fast_many`): the exact 16-tap sinc
  on a grid of 24 points per sample (one fixed filter per phase over consecutive samples, vectorised), linear in
  between, used where the grid has at most 4x the screen's 3600 points (else exact). A 4-lobe kernel at the same
  points was tried first and rejected: up to 1.3 V (72 px) off at 0.45 fs. Guard over 53 sparse set-ups (sines to
  0.45 fs at +-3.8 div, noisy square, 1 and 4 channels, 5-200 ns/div): max 0.0087 V = 0.49 px in the points, 1 px on
  the screen (nearest lit pixel, Chebyshev). Host per sparse frame: 25 -> 15 us at <= 80 samples on screen (5 ns/div
  1 ch, 20 ns/div 4 ch), 0.86 at 20 ns/div 1 ch, no gain from 50 ns/div (1 ch): there the exact kernel already does
  under 3 points per sample and `draw_ex` (7.5 us) is a fixed part. Estimate per sparse frame: A72 about 100 us
  exact / 60 us fast at 5 ns/div, A53 about 200 / 120 us. Default stays exact until a screenshot comparison.
  Measurement statistics over every frame (`framestats.rs`): Max, Min, Pk-pk, Mean, RMS, Std dev / AC RMS of the
  Measure page are made by the workers for every frame, on the samples the record path measures (the record's
  trigger point via `wave::trigger_point`, split out of `to_record`; the screen window of the frame when it holds more
  than 3600 samples) and folded into the page's statistics (`Ui::mstat_fold`); other measurements keep counting the
  measured records. Frames whose record is measured on interpolated points (short time bases) are not counted.
  Sums split over 8 lanes (the data is 12 bit; bit identity of f64 sums has no physical meaning). Guard: per-frame
  values equal to `to_record` + `analyze_min`, n and the extremes exact, sums 1e-12 relative. Host cost with all six
  on: +19 us per frame at 12.5 k points, +190 us at 125 k (2 workers: 45 k and 5.9 k frames/s). Short time bases stay
  out (the record is measured on sinc points, which overshoot between samples: raw-sample max/min would be another
  definition); `measured` in the status line and "Frames in statistics" in System info show the coverage.
  Software averaging: deferred until the unit shows whether the FPGA average (B1) works and covers deep records
  (`fpga.md` "Average mode": coupled to the frame read-out, unverified). In batch mode Average stays outside the fast
  path, so every frame goes through the queue to the frame loop.
