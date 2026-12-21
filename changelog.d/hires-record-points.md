Changed:

- Display: High res is drawn in less time, with the same pixels: about 19 % more waveforms a second at 4 channels
  1 us/div and 34 % at 4 channels 10 us/div, where late pictures went from about 5 % to none, measured with
  `acq.compress`, `acq.prearm` and `perf.place` on ([draw pipeline](docs/fork/perf-plan.md)) (unit).
