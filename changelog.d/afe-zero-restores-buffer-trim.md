Fixed:

- The **AFE zero** item of the self-calibration puts the buffer trim register back to the chip's own value (read
  from the chip's factory trims at the item's start) at its end, also when it stops early. Before, the zero codes of
  the vertical passes fitted that session only and the zero moved by about 0.19 div at the next start
  ([First Steps](wiki/First-Steps.md#self-calibration)). Not yet tried on a unit.
