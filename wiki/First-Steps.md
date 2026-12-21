# First steps

## The first start

You see the Rigol logo from the stock loader, then the OOS start-up screen with a checklist, then the scope. Each
failed step is named on the screen. A missing calibration file is a warning: the scope then runs on defaults and is
less accurate. The version and the build stand at the bottom of the start-up screen. A start takes about 8 seconds.

The IP address comes from DHCP and is shown at the top right. Without DHCP the scope takes a link-local address, 169.254.x.y, as computers do (from 0.1.9; before, `192.168.177.64/24`): a computer connected straight to the scope reaches it without any set-up.

**OOS starts in one-shot mode:** the next power-on starts the stock system. **System > Start OOS again** (two taps)
starts OOS once more at the next power-on. When OOS works for you, set **System > Boot mode** to **Persist**. Switch the scope off at the mains and wait 30 seconds between two starts of OOS. More:
[[Installation]], How OOS starts.

## The screen

![Main screen](https://raw.githubusercontent.com/dekajoule/oos/main/docs/images/channels.png)

- **Top bar:** run state, sample rate and memory depth, the menus, network and USB. While the scope runs, the run
  state box also shows the waveforms a second that reach the screen and the share of the time they capture (100 %:
  no gap between the waveforms; see [Waveforms a second](#waveforms-a-second)).
- **Plot:** the waveforms. Drag offset, delay and trigger level, pinch to zoom. The button with four corners at its top right gives the plot the whole screen (below). A Math FFT is moved the same way once it has the plot: tap its label at the top right (a white rim shows it is selected; tap again or touch a channel to let it go), or give it a window of its own, or open its Math menu. Then one finger moves its centre (sideways) or its offset (up and down), and two fingers its span and its scale; widening the span to half the sample rate shows the whole band again.
- **Strip:** the measurements.
- **Cards:** Menu, channels, logic analyser, generator, time base and trigger. Tap a card for its settings.
- **Long press** on the plot (or a right click): a menu with the trace layout, zoom, run and stop, the measurement
  card, the trigger source and **Sources**. Sources switches channels and references on and off, and opens the logic
  analyser and the generator on the models that have them (the LA port: DHO900; the generator: the S models).

In roll mode, STOP freezes the latest record and stops the stream. RUN or SINGLE starts a fresh roll screen.
Only the newest roll picture waits for drawing, so leaving roll stopped does not accumulate pictures in memory.

### Waveforms a second

The run state box shows two numbers while the scope runs, for example `23 wfm/s 92%`:

- **wfm/s:** waveforms (records) a second that reach the screen. A record the scope acquired but could not draw in
  time is not counted.
- **%:** the share of the time the records cover: waveforms a second times the length of one record. At 2 ms/div with
  100 kpts a record lasts 40 ms, so 23 records a second (verified on the unit: a DHO924S with 0.2.3, two channels in XY)
  cover 23 × 40 ms = 0.92 s of every second: 92 %. The rest is
  blind time, in which a glitch is not seen: stopping the record, reading it from the FPGA, arming again and filling
  the part before the trigger. 100 % would mean no gap at all; the hardware records and reads one after the other
  (assumed, from how the records arrive), so it stays below.

The share is high at slow time bases (long records, the fixed costs count little) and low at fast ones: at 1 us/div
a record covers 10 us, and even thousands of records a second cover only a few per cent. Deep memory (a longer read),
more channels and a trigger holdoff lower it as well.

Other numbers that are not the same thing:

- **Pictures a second:** how often the screen is drawn, about 32 on the panel (`fps` in `:SYSTem:STATe?`). A picture
  can hold several records (persistence) or none (waiting for a trigger).
- **Triggers counted at AUX OUT:** a pulse at the rear output for each trigger the FPGA takes (verified on the unit, a
  DHO924S). At fast time bases it records in batches, and not every record of a batch is drawn, so a count of these
  pulses can be higher than the waveforms a second on the screen. Comparisons of firmwares by AUX OUT pulses measure
  the triggers, not wfm/s.
- **`acquired`, `used`, `dropped` in `:SYSTem:STATe?`:** records read from the FPGA, drawn, and left out since the
  start ([SCPI](SCPI-and-VXI-11.md)).

Front-panel keys and knobs work as labelled. The Menu button at the bottom left reaches every function.

In the menus a setting that is only off or on is a switch: a tap anywhere on it switches it. Settings with more
choices are a row of buttons, or `-` value `+` where the choices do not fit.

**Channel keys and cards.** A short press switches a channel that is off on and opens its menu. With several channels
on, the first press on one that is not selected only selects it, so the knobs act on it (its card has the coloured
border); the next press opens its menu, and a press with its menu open switches it off. A tap on a channel's card
selects and opens the menu the same way; a tap with the menu open closes it. **From 0.1.9** a channel key held for
more than half a second, or a finger held on a channel's card, switches that channel between AC and DC coupling;
channel keys act when they are let go.

## Sample rate

Tap the sample rate at the top for **Acquire**. The rate itself follows the time base and the memory depth: slower time base or less memory, lower rate. The top rate is 1.25 GSa/s with one channel, 625 MSa/s with two, 312.5 MSa/s with three or four.

With a fixed memory depth, **Memory** shows the requested depth and a smaller applied depth when they differ, for
example `125M -> 62.5M`; the applied depth is that of the record on screen, so after a change it follows with the next
record. OOS also acquires a hidden trigger channel, so it takes memory too
([trigger source acquisition](https://github.com/dekajoule/oos/blob/main/docs/protocols/trigger.md#24-trigger-source-must-be-acquired)).
The row names it when the shown channels alone would fit the request and its limit matches the applied depth. The
picker keeps the requested choice. In Roll and Scan the row shows the requested depth. Before an accepted frame, the
preview includes the trigger channels as well as the shown channels.

With **Memory** on Auto, **Auto memory** chooses how long the record is (on the scope, not in the demo). **Extended**,
the default, keeps the record OOS always took: up to 100 k points, from 10 us/div on one to two and a half screens.
**Screen** records the screen and an eighth at the same sample rate, so at slow time bases the scope takes more
records a second; what lay beyond the screen in a stopped record is then not there. Screen does nothing with the
logic analyser on, in Roll and Scan, or where the sample rate would have to change. It is new and not yet tried on a
scope. Over SCPI it is `:ACQuire:MDEPth:AUTO`.

## Auto

The Auto key sets up the channels that are on: levels, time base and trigger, and it sets the memory depth back to Auto. It searches at full bandwidth and then gives each channel its own bandwidth back. With no signal it restores your set-up.

![After Auto](https://raw.githubusercontent.com/dekajoule/oos/main/docs/images/auto-bar.png)

After Auto a bar at the top of the plot offers four views of the trigger channel:

| Button | View |
|---|---|
| a few pulses | about three periods |
| many pulses | about ten periods |
| rising ramp | the rising edge across about two divisions, trigger on the rising edge |
| falling ramp | the falling edge, trigger on the falling edge |

The x or a tap anywhere else closes the bar; otherwise it goes after 30 seconds.

## Windows and full screen

**Display > Windows** splits the plot:

| Layout | Windows |
|---|---|
| One | the whole plot |
| Side by side | two, left and right |
| Stacked | two, one above the other |
| Four | two by two |

On the same page each channel, each math channel that is on and the logic analyser get a window. A new layout spreads the channels that are on, one per window, and you can move them afterwards. All windows share the time base. Each window has its own channel markers, volt labels and time axis. A drag in a window moves a channel of that window. The logic analyser lanes stand at the bottom of their window; with no channel in that window they fill it. Zoom, XY and the analysers use one window. The layout is saved with the setup.

![Full screen](https://raw.githubusercontent.com/dekajoule/oos/main/docs/images/full-screen.png)

**Full screen:** the button with four corners at the top right of the plot hides the top bar and the cards. The same
button, now with the corners pointing inwards, brings them back. Also on Display > Windows > Full screen. While the
touch lock is on there is no full screen, because the Menu button is the way out of the lock. The button stays where
it is: a drag that starts on it moves neither the button nor the trace.

**Zoom:** the magnifier under it opens and closes the zoom view. **Box** in the zoom bar arms one drag: the next drag
on the plot draws a box, and that box is the zoom window. A tap does not zoom.

**Windows:** the button with four small windows under the magnifier opens the Windows menu (density, HDMI output and
the window layout); a second tap closes it. While zoom is on it sits under the zoom bar.

## Views

**From 0.1.12.** Instead of one screen with everything on it, **Display > Views** (2, 3 or 4) gives screens to switch between. Each view keeps what is shown and where: the windows, the second pane, the measurements and their bar, DVM and counter, the cursors, the zoom, the histogram, the analyser page, XY and full screen. The channels, the time base, the trigger and the acquisition are the same in all of them. What you change while a view is shown stays with it; a view not used yet starts with the plot alone.

To switch: the numbers left of the top bar's buttons, a swipe from the left or right edge of the plot inwards (a
vertical drag there still moves a channel or the trigger level), the Quick key set to **Next view** (System > Quick
key), or SCPI `:DISPlay:VIEW <n>` (`:DISPlay:VIEW:COUNt <1..4>` sets how many). The views are saved with a setup.

## Bandwidth and noisy signals

A channel's bandwidth is **Auto** unless you choose another: the limit follows the sample rate, as on the stock system, so a slow time base shows less noise. With **Full**, a signal well above that limit keeps its size, but the noise of a slow signal can be larger than the trigger's hysteresis, and the hardware then triggers on the other edge too. The screen still shows the edge you set. **Trigger > Noise reject** widens the hysteresis from 0.3 to 0.7 divisions.

AC and GND coupling and the 20 MHz channel limit keep the hardware display's fast path and drawing workers available
for all channels: the scope's front end applies them before the samples are taken (verified on a DHO924S).

**Trigger > Coupling** (edge trigger, from 0.1.11): DC, AC, LF reject or HF reject, a filter in the trigger path only; the trace is not filtered. With AC and LF reject the DC is taken out, so a level of 0 V is the zero crossing of the signal whatever its offset. LF reject also weakens slow signals (a 10 kHz sine is already small), HF reject keeps the DC and suppresses fast signals (1 MHz no longer triggers). SCPI: `:TRIGger:COUPling DC|AC|LFR|HFR`.

**Trigger > Type** keeps what you set per type: the width of Pulse, the pattern, the times, the lower level and the second source of a type come back when you choose that type again, even when another type changed the same value in between. The source stays when the type changes (in the demo signals each type starts on the channel that shows it). Each channel keeps its own trigger level as the source: choose CH2, then CH1 again, and CH1's level is back. A source that is switched off still triggers (OOS acquires it hidden) and keeps its level marker at the right edge of the plot (in the Stacked layout only while no lane is shown: every lane has the scale of its own source, so there the trigger card shows the level). With every channel and the logic analyser off the scope still acquires one channel hidden, but the screen skips its own acquisition step as it has nothing to draw, so the status at the top says WAIT in RUN. A saved set-up holds the values of the type and source it was saved with.

## Text size

**From 0.1.6.** **Display > Text size**: Normal, Large or Larger. Normal is the original look; Large and Larger use
fonts 2 or 4 pixels bigger in the top bar, the cards, the measurement and cursor rows, the menus, the keyboard and the
dialogs. The rows under the plot grow with them, so the plot gets a little shorter. Where a long text would not fit (a
narrow channel card with four channels on, a long button label in the start menu, a narrow table column) it stays at
the next smaller size, and the dense figure tables of the eye / jitter view keep the normal size. The setting is kept
with the other preferences and across restarts; Default set-up and Recall keep it.

## Display settings

- **Display > Grid:** choose Full, Light or None. Changing only the grid preserves accumulated measurement statistics
  and an armed Single capture.
- **Display > Dots:** how the samples are drawn. Auto (the default, also after Default and `*RST`) draws lines, and
  once the samples lie 8 pixels or more apart (the fast time bases, where the line between them is interpolated) marks
  the samples the scope really took over the line; in XY it draws dots. On draws a dot for every sample; Off joins them
  with lines. A saved setup keeps the choice it was saved with. The idea of Auto comes from fumingcaps' fork.
- **Display > Backlight** (from 0.1.9): the panel's brightness, 10 to 100 %, in steps that look even. It is a
  setting of the scope (`/oos/system.conf`).
- **System > Graphics** (from 0.1.7; under Display until 0.1.11): GPU (the default) or CPU. With GPU the scope's
  graphics chip draws the picture, which takes about half the load off the processor; from 0.1.8 on the chip is
  switched on. Where it does not start, the CPU draws. From 0.1.12 the GPU keeps 30 frames a second with a monitor in
  every HDMI mode (0.1.11: down to 16 to 25 with four channels).
- **Display > HDMI** (from 0.1.7): Mirror, Waveform, or Layout, which lays the whole screen out again at the monitor's
  size.

## The keyboard

Names of channels and references, math formulas and WLAN passwords are typed on the on-screen keyboard. The arrows either side of Space move the insertion point one character, and a tap into the entry puts it where you tap. Typing and Delete work at the insertion point, so a wrong character in a long password is fixed without typing the rest again. Show / Hide shows the password.

A number is typed on the number pad: tap the value itself (not - or +) of a channel's scale or offset, the time base
or its position, or the trigger level. The pad opens large in the middle of the screen; its field shows the value
now until you type, then what you type. Type the digits, a point and a leading minus, then tap the key with the unit
you mean (`mV`, `V`, `µs`, `ns` ...), which sets the value and closes the pad. The value lands where a remote command
would put it: the scale on the nearest step (with Fine on, on the next calibrated step above it). Cancel leaves it as
it was.

## Mouse and keyboard

A USB mouse and keyboard work in the front port; Bluetooth ones through a stick: **System > Network > Bluetooth > Find devices** with the mouse or keyboard in pairing mode, tap it, and type the passkey a keyboard shows on it, then Enter. It reconnects by itself later; the `BT` box in the top bar turns green while one is connected ([docs/bluetooth.md](https://github.com/dekajoule/oos/blob/main/docs/bluetooth.md)). The mouse is the finger: a left click is a tap, a drag with the left button a touch drag, a right click the context menu, the wheel pans; with Shift it changes V/div, with Ctrl it zooms, with Alt it moves the trigger level. A white pointer shows while the mouse is in use and goes after 5 s at rest.

The keys stand in for the front panel: Space Run/Stop, S Single, A Auto, C Clear, M the measurement page, U Cursor, 1 to 4 the channels, F Math, R Reference, L the logic analyser, G the generator, T the trigger menu, H the horizontal menu, Q Quick, Z the horizontal knob's push, Enter the multi knob's push, the arrows the vertical and horizontal positions, Page Up and Down the trigger level, Escape closes a menu, F12 saves a screenshot. While the on-screen keyboard is open the keys type into it (US layout).

## Saving

Setups are kept on OOS's own persistent area `/oos` and survive a power cycle; `/oos` holds 16 MiB for calibration and
settings. Screenshots and CSV files go to a USB stick in the front port (FAT32, exFAT or ext4), into the folder `OOS`,
and the stick can be pulled whenever nothing is being saved. Without a stick they go to `/tmp/oos`, which is in RAM and
lost at power-off, unless you set another directory with `--store-dir`. The web remote saves them to your computer
too.

**Screenshot** is in the Display group of the start menu (Menu at the bottom left; it used to be under System, where
**Report a problem** now stands: [[Reporting a Problem]]). F12 saves one too, and the Quick key when it is set to
Screenshot.

**Waveform files.** Storage saves CSV and a compact binary file `wave-NNN.bin` (`wave-<date>-<time>.bin` once the
clock is set), little endian: `OOSW`, u32 version (1), u32 channels, u64 samples per channel, f64 dt, f64 t0, then per
channel its number (u32) and the samples (f32, volts). Both hold the record on the screen. A binary file with fewer
than two samples per channel, a t0 that is not a finite number, or a dt that is not a finite number above zero is
refused when it is loaded.

## Date and time

**From 0.1.6.** The scope has no clock battery and starts in 2013. **System > Date and time**:

- **Time from NTP** (off by default; then OOS sends nothing to the outside): the clock from an NTP server, a few seconds after a network link comes up and then every hour. **NTP server = DHCP** (from 0.1.12, the default) takes the server your DHCP lease names (option 42), else `pool.ntp.org`; the state line says which one was asked. Or pick a server, or type one with Other.
- **Time zone**: common zones with their daylight saving time, or any POSIX `TZ` string.
- **Set the clock**: date and time by hand, for a scope without a network.

Once the clock is set, new files are named by date and time (`shot-20261111-143005.png`) instead of a number. The
settings are in `/oos/system.conf`, see [docs/network.md](https://github.com/dekajoule/oos/blob/main/docs/network.md).

## Self-calibration

**System > Self-cal.** Warm the scope up for 30 minutes and disconnect all inputs. It takes about 5 minutes per
channel and pass, with 4 passes. Results go to `/oos/cal` as one complete set and are preferred over the factory files,
which are never changed. A run that is cut off (power off, crash) leaves either the set before or the new complete set
in use, never a mix of the two; an older OOS release reads the calibration from before the first set.

**Channels** lists All and the channels of the model: CH1 and CH2 on a DHO802 or DHO812, CH1 to CH4 on the others.
All calibrates every channel of the model, one after the other.

From the second press of Start the item is **Cancel** and the top bar shows CAL; a further Start is refused until
the run ends. A run uses the newest set at its start, also one saved meanwhile by `oos-fpgad selfcal --save`.

## STOP and RUN

STOP keeps the accepted capture for RAW export and full-record measurements while pan and zoom change the screen
view. A raw window read for a far zoom does not replace that capture. RUN keeps the accepted capture until a new
record arrives, including in Normal mode without a trigger. Acquisition setting edits made during STOP apply at RUN;
DVM and level requests continue with the applied settings. The stopped capture keeps the look of the mode it was taken
in while you zoom: a Peak capture below the full sample rate stays drawn as minimum/maximum pairs after a switch to
Normal, an Average capture as point samples, except a record read through the compression (a deep record in
Average), where the mode now decides. A STOP that the acquisition thread cannot confirm shows a notice. A completed
SINGLE stays unarmed if its screen takeover takes longer than three seconds.
