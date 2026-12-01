# CT recorder

[![Français](https://img.shields.io/badge/🇫🇷%20Langue-Français-blue?style=for-the-badge)](README.md) [![English](https://img.shields.io/badge/🌍%20Language-English-red?style=for-the-badge)](README.en.md)

---

A standalone sketch that records the router's own ADC chain (one voltage and one current, no calibration), and a Python tool (`analysis/ct_recorder/`) that finds the CT1 filter (`lpf_gainOldBoard` and `alphaOldBoard`, or `lpf_gainNewBoard` and `alphaNewBoard`, in `calibration.h`) for your board. It may also conclude that no filter is needed.

> **Not yet tested on a real board.** The sketch and the tool are checked by the native tests, by the simulator and by synthetic recordings, not on a real router.

## Wiring

- Only the load of the recorded pair is connected and driven. The other loads are off.
- The load is driven by pin 5 (the first load of the shipped configuration) on the OLED and new boards, by pin 4 (the triac trigger) on the 7-segment board, whose display uses pins 5 to 9; through the router's zero-crossing triac or SSR output, not a relay. Pins 6 and 7 are held OFF. For another pin, set `-D CTR_LOAD_PIN=<pin>` in the environment in `platformio.ini` (D2 to D13, not D6 or D7).
- A resistive load (water heater) is the reference.
- The recorded pair is V/CT1, or V/CT2 with the `_ct2` environments. The firmware filters CT1 only: a CT2 recording measures its CT, for information.
- The recorded CT must see the load's current only. CT1 is the grid CT: it sees the whole house and the PV export. Clamp the CT around the water heater's supply cable only. Otherwise, record with everything else off and no PV (at night, for instance). CT2 normally sees only the diverted loads.

## Choosing the environment

One environment per board type and CT (folder `dev/CtRecorder`), all at 312 µs between samples:

| Environment | Board | Recorded CT |
|---|---|---|
| `single_phase_old_seg` | old, 7-segment display | CT1 (grid) |
| `single_phase_old_seg_ct2` | old, 7-segment display | CT2 (diverted) |
| `single_phase_old_oled` | old, OLED | CT1 (grid) |
| `single_phase_old_oled_ct2` | old, OLED | CT2 (diverted) |
| `single_phase_new` | new | CT1 (grid) |
| `single_phase_new_ct2` | new | CT2 (diverted) |

You need one set of values per CT type and sample spacing.

## Workflow

From the repository root. Install the tool (once):

```bash
pip install -r analysis/ct_recorder/requirements.txt
```

1. **Upload the sketch** (change the environment):

   ```bash
   cd dev/CtRecorder
   pio run -e single_phase_new -t upload
   cd ../..
   ```

   The sketch is uploaded once. Each capture then talks to it over the serial port: the capture script sends the filter (`--filter`) and the burst pattern (`--pattern`) as commands, then the command to record, and saves what the sketch sends back. Nothing is uploaded again between captures. Without `--pattern`, the sketch uses its default: 5, 10, 25 and 50 mains cycles ON, each followed by 150 OFF. A pattern that was sent lasts until the board resets.

2. **Record with the filter off**, at least 3 minutes (180 s) with the default burst pattern:

   ```bash
   cd analysis
   python -m ct_recorder.capture COM3 --seconds 180 -o filter_off.ctr
   ```

   `COM3` is the serial port (500 000 baud). Opening the port may reset the board. The sketch then refuses to record for 120 s, and the capture waits. So expect about 2 minutes more per capture. With `--no-wait`, the capture stops with an error instead of waiting. Change the pattern with `--pattern ON,OFF[,ON,OFF...]` (in mains cycles, up to 8 pairs).

3. **Analyse**:

   ```bash
   python -m ct_recorder.analyse filter_off.ctr --plots plots
   ```

   The report gives the filter found and the verdict. With `--plots`, `switch_on.png` and `switch_off.png` show the raw current, the filtered one and the reference for the longest burst.

4. **Check with the filter** (values from the verdict), then compare:

   ```bash
   python -m ct_recorder.capture COM3 --seconds 180 --filter 0.004626 9.344 -o filter_on.ctr
   python -m ct_recorder.analyse filter_off.ctr --compare filter_on.ctr
   ```

   `0.004626` and `9.344` are example values, from a synthetic recording. Use those your analysis prints. `--filter ALPHA GAIN` is accepted for alpha from 0.00005 to below 0.0625 and a gain from 0 to below 64. A gain of 0 turns the filter off (the state at power-up).

## Rules

- The sketch refuses to record (`#ERR warming up`) during the first 120 s after power-up or a reset. Opening the serial port may reset the board (depending on the board and the driver). The firmware's DC-offset filter settles with a time constant of about 10 s. The capture waits and retries, except with `--no-wait`.
- Record at least 3 minutes with the default pattern (at least about 10 bursts). With fewer, the CT time-constant estimate is unreliable.
- Commands are not read while a recording runs (64-byte serial input buffer).

## Reading the result

The analysis measures the energy error over the ON cycles of each burst. For a linear CT, the switch-off tail mirrors the switch-on sag, so over a burst plus its tail the error cancels (the "with tail" column, near 0). The router's energy bucket integrates every cycle, so a CT's sag does not bias the long-run energy. The filter puts the energy in the right cycles, which matters for the router's cycle-by-cycle decisions.

- **"no filter needed"**: the improvement is within the burst-to-burst spread. Leave the gain at 0.
- **"filter needed"**: the verdict prints the two lines of your board to paste into `Mk2_1phase_RFdatalog_temp/calibration.h`, here for an old board:

  ```cpp
  inline constexpr float lpf_gainOldBoard{ 9.344 }; /**< setting this to 0 disables this extra processing */
  inline constexpr float alphaOldBoard{ 0.004626 };
  ```

  These are example values, from a synthetic recording. Use those your analysis prints.

- **CT2**: "a filter would help" gives the filter found for information, as the firmware has no CT2 filter.

- The fitted V/I shift is held from −0.5 ms to +2 ms (36° at 50 Hz). Positive means the current leads: the normal case (conversion order and CT lead). A warning flags the upper bound. A current lagging by more than 0.5 ms is refused (load on another phase, or wrong pair).
- If the current is not proportional to the voltage (the load is not resistive, or the CT is on another phase), the analysis refuses and gives no filter.
- A note says when the end of the CT tail cannot be confirmed at 10 bits (tail too short against the resolution).
- Bursts in the first 10 s, with a buffer overrun, or without current (the water heater's thermostat cut out), are left out and listed. With fewer than 4 bursts left, the analysis refuses.

## Shorted CT: the leak of V into I

With a CT input shorted, the datalog should show 0 W; a watt or so means a little of the voltage reaches the current input. `ct_recorder.leak` measures it from a recording made with the CT input shorted:

```bash
cd analysis
python -m ct_recorder.leak shorted.ctr --powercal 0.05
```

`--powercal` is the f_powerCal of the recorded CT. It prints the power the firmware computes from the samples (with the ISR's sign: the datalog shows the opposite), the leak ratio of V into I, and the current codes seen, for all cycles and split by the state of the load. Record CT1 or CT2 with the matching environment. A worked case, on the three phases of a new 3-phase board: [PVRouter-3-phase, `analysis/shorted_ct_leak/`](https://github.com/FredM67/PVRouter-3-phase/tree/dev/analysis/shorted_ct_leak).

## Files

- `main.cpp`: the sketch (commands `F` filter, `B` pattern, `R` duration, header lines, `#BEGIN`/`#END`).
- `sample_path.h`, `chain_layout.h`, `burst_pattern.h`, `frame.h`, `ring_buffer.h`: the sample path as the firmware runs it, the channel layouts, the pattern, the frame format, the buffer.
- `test/`: native tests (`pio test -e native`).
- The firmware is not modified: the sketch includes `ct_filter.h` and `load_map.h` from `Mk2_1phase_RFdatalog_temp/`.

## Shared with PVRouter-3-phase

The same files are in [PVRouter-3-phase](https://github.com/FredM67/PVRouter-3-phase): `main.cpp`, `burst_pattern.h`, `chain_layout.h`, `frame.h`, `ring_buffer.h`, `sample_path.h`, `test/` and `analysis/ct_recorder/`. Only `platformio.ini` and the READMEs differ. A change to one of these files goes to both repositories. The analysis reads the router, the board and the recorded CT from the recording's header, and prints the settings of that firmware: here those of your board, or no `calibration.h` lines for CT2.
