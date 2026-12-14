# Changelog

All notable changes to the single-phase router firmware (`Mk2_1phase_RFdatalog_temp`) and its
tooling. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

Changes on `dev`, not yet on `main`.

> **Not yet tested on a real board:** `Mk2_1phase_RFdatalog_temp` passes the native tests, the compile-time checks and the grid simulator, but has not run on real hardware yet. Keep `Mk2_fasterControl_Full` (now in `obsolete/`) on an installation in service until it has.

### Upgrading from `Mk2_fasterControl_Full`

`Mk2_1phase_RFdatalog_temp` is a new firmware, next to the older sketches, which stay as they
are. Its settings are those of the 3-phase firmware ([PVRouter-3-phase]), with the same names,
meaning and syntax: the `config.h` of `Mk2_fasterControl_Full` does not fit. Start from the
shipped `config.h`:

- **Motherboard:** set `PCB_VERSION` to `PcbVersion::OLD_SEG` (Robin's Mk2 board, 7-segment
  display), `PcbVersion::OLD_OLED` (the second old board, OLED) or `PcbVersion::NEW` (the
  universal board). The shipped `config.h` targets `NEW` with the mk2Wifi module
  (`SerialOutputType::IoT`).
- **Calibration:** copy your own `powerCal_grid`, `powerCal_diverted` and `f_voltageCal` of `Full` into
  `f_powerCalOldBoard`, `f_powerCalDivertedOldBoard` and `f_voltageCalOldBoard`; `lpf_gain` and
  `alpha` become `lpf_gainOldBoard` and `alphaOldBoard`. On the new board, enter the CT ratings in
  `f_ctRating` and `f_ctRatingDiverted`.
- **Display:** `TYPE_OF_DISPLAY` is `NONE`, `SEG`, `SEG_HW` or `OLED`.
- **CT2:** pass the wires of every local output, TRIACs and relays, through CT2.
- **Loads:** the shipped `config.h` has one load now, a TRIAC on D5 (`NO_OF_DUMPLOADS{ 1 }`), as most single-phase users have a single water heater; it had three, on D5, D6 and D7. A user who keeps their own `config.h` is unaffected. To add loads, change `NO_OF_DUMPLOADS`, `physicalLoadPin` and `loadPrioritiesAtStartup` together (the comments of `config.h` show the three loads). The grid simulator builds its firmware with three loads (`sim/configs/three_loads.sh`).
- **mk2Wifi:** the frames carry two new lines, `D` (diverted power, W) and `E` (diverted energy,
  Wh); the ESPHome configuration ignores them until its single-phase sensors come.

### Added

- **The single-phase firmware, `Mk2_1phase_RFdatalog_temp`:** derived from the 3-phase firmware
  `Mk2_3phase_RFdatalog_temp` (once its rotation groups were in), with every feature that applies
  to one phase: the settings-only `config.h` with its target codes and load map, dual tariff
  with scheduled boosts and their temperature threshold, priority rotation with rotation groups,
  relay diversion (EWMA filter, minimum times, battery mode), override pins, routing stop and
  router OFF pins, remote loads over RFM69 (driven by the `RemoteLoadReceiver` of PVRouter-3-phase),
  DS18B20 sensors, watchdog LED, calibration mode, the HumanReadable, IoT and JSON outputs and
  the compile-time checks of `validation.h`.
- **Robin Emley's fasterControl core**, that of `Mk2_fasterControl_twoLoads_5`: at the first
  sample set of the negative half cycle, the energy at the end of the cycle is predicted; at its
  4th sample set, the loads are decided on that prediction; they switch at the next positive zero
  crossing. The prediction needs no division in the ADC interrupt.
- **Three boards** (`PCB_VERSION`): `OLD_SEG` (V A3, CT1 A5, CT2 A4, AVcc), `OLD_OLED` (V A0,
  CT1 A1, CT2 A3, AVcc) and `NEW` (V A0, CT1 A1, CT2 A3, internal 1.1 V). The three channels are
  sampled in a fixed chain, each about every 312 µs, ADMUX written for the conversion after next.
  A0 to A5 cannot be used for any feature.
- **Diverted energy on CT2** (`DIVERTED_CT_PRESENT`, `ANTI_CREEP_LIMIT` in W,
  `DISPLAY_SHUTDOWN_IN_HOURS`): diverted power and energy in every serial output (text line
  `, diverted <W> W, <Wh> Wh`, JSON keys `D` and `E`, IoT lines `D` and `E`) and on the display.
  The cycles during which a load is forced are not counted; the total is reset after a period
  without diversion.
- **Displays** (`TYPE_OF_DISPLAY`): the 4-digit 7-segment display of `OLD_SEG`, with (`SEG_HW`) or
  without (`SEG`) its pin-saving chips, multiplexed from the ADC interrupt, and the OLED of
  `OLD_OLED` and `NEW` (U8x8). They show the diverted energy and each temperature in turn, every
  5 s, `FORC` and `OFF` in the energy's turn. The display's pins enter the pin checks.
- **CT1 filter** of the old boards (`lpf_gainOldBoard`, `alphaOldBoard`), Robin's, in fixed point;
  off on the new board. The values shipped (9 and 0.0011) are interim, to be measured per CT type.
- **Datalog period** up to 30 s: the sample set counter widens to 32 bits beyond 19 s; the power
  is summed in 32 bits, scaled down by 16 from 5 s on, as V².
- **Tests:** native tests (prediction, decision, diverted energy, CT1 filter, ADC chain,
  display, and those of the 3-phase firmware that apply), embedded tests in simavr, compile-fail
  cases (displays, CT2, analog pins), and the grid simulator with a model of each board (CT2
  measuring every local load and relay, the 7-segment display's pin remapping), its scenarios
  run on every board, at 60 Hz, with 20 A CTs and with temperature sensing.
- **Compile-fail checks:** the expected message must be in the compiler's own error line, not in the
  source line gcc echoes under it, so a case proves that its own `static_assert` fired.
- **CI:** builds of each board with its display, native, embedded and compile-fail tests, the grid
  and relay simulations, the size and speed report of the pull requests, the formatting check
  (clang-format 18).
- **GitHub Pages** (<https://fredm67.github.io/PVRouter-1-phase/>), as PVRouter-3-phase: a landing
  page, the flash and RAM of every build and the embedded benchmarks at each change of `dev`
  (`bench/`, from the `pages` job of the CI), and the Doxygen documentation of
  `Mk2_1phase_RFdatalog_temp` (`doc/`). Flash and RAM badges in the READMEs.
- **Configurator** (`configurator/`,
  <https://fredm67.github.io/Mk2PVRouter/configurateur-monophase/>): a web page that checks the
  settings and writes `config.h`, `config_system.h` and `config_rf.h` of the router and the files of
  the remote units: the board, the display with its pin checks, the CT2 settings, the loads, relays,
  rotation groups, remote units, mk2Wifi inputs and dual tariff, and a calibration helper. It is
  copied from the one of PVRouter-3-phase and kept in sync with `Mk2_1phase_RFdatalog_temp` by a
  byte-for-byte test. CI runs its tests and builds its presets; the `pages` job publishes a preview
  of `dev` (`configurator/` on the GitHub Pages). It writes no ESPHome YAML yet.
- **NOTICE:** where the code comes from, the third-party code and the libraries used; the files
  that hold your settings are yours.
- **RemoteLoadReceiver** is now in this repository (`RemoteLoadReceiver/`, copied from
  PVRouter-3-phase), built in CI; the READMEs link to it.
- **Code graph:** `graphify-out/graph.json`, a [graphify](https://docs.graphify.com/cookbooks/shared-team-graph)
  graph of the code (functions, files, calls, includes), built locally without an LLM. The pre-commit
  hook rebuilds it on commits that change code, and skips when graphify is not installed; a merge
  driver merges it instead of a conflict. Setup in `scripts/README.md`.

- **AI agents:** the guides are `AGENTS.md` (read by Codex, Copilot, Cursor...), which `CLAUDE.md` and
  `GEMINI.md` import. The skills live in `.agents/skills/`; `.claude/skills/` and `.github/skills/` are
  plain copies refreshed by `scripts/sync-agent-skills.sh` (pre-commit hook, `agent-skills` CI job),
  not symlinks, which a ZIP download or a Windows clone would lose.

- **CT recorder (`dev/CtRecorder`, `analysis/ct_recorder`):** the sketch and the Python tool of
  PVRouter-3-phase, which record the ADC chain and find the CT1 filter (`lpf_gainOldBoard` and
  `alphaOldBoard`, or the `NewBoard` pair); builds for CT1 and CT2 on the three boards. A CT2
  recording measures its CT for information: the firmware has no CT2 filter.

### Changed

- **RFM69 pins:** `RF_CS_PIN` and `RF_IRQ_PIN` leave `config_rf.h`. The router PCB wires the
  module to D10 and D2, so they are no longer settings: they are in `utils_rf.h`, and the build
  refuses any other value. A `config_rf.h` that still has the two lines stops the build on
  *redefinition of 'constexpr const uint8_t RFConfig::RF_CS_PIN'*: delete them. The same goes for
  `RemoteLoadReceiver/config_rf.h`: its PCB wires the module to the same pins, now in `receiver.cpp`,
  which also refuses a load or status LED outside D3 to D9 (D0 to D2 and D10 to D13 are taken, A0 to A5
  are the analog inputs of the PCB), and two outputs on one pin. So does the configurator, which offered
  A0 to A5 for remote units: the receiver could not drive them. A configurator file saved with a
  remote load or status LED on A0 to A5 now shows an error: move it to a free pin among D3 to D9.
  That leaves 7 loads per remote unit at most, 5 with the status LEDs.
- **CT2 rating on the new board:** `f_ctRatingDiverted` defaults to 20 A instead of 50 A: CT2 only
  sees the local loads. Enter the rating of your own CT2 there.
- **Older sketches in `obsolete/`:** `Mk2_fasterControl_Full`, `Mk2_fasterControl_twoLoads_temp_1`,
  `Mk2_fasterControl_threeLoads_temp_1` and `Robin/` move to `obsolete/`, as in the 3-phase repository.
  CI no longer builds `Mk2_fasterControl_Full`; `dev/` stays where it is.

- **Doxygen and CodeQL:** both follow `Mk2_1phase_RFdatalog_temp` instead of `Mk2_fasterControl_Full`.
  The documentation is deployed to `doc/` of `gh-pages`, no longer at its root: the old
  `Mk2_fasterControl_Full` site is removed by the first update of the pages after that.
- **License:** Robin Emley's sketches in `obsolete/Robin/` and `dev/` stay as he published them, without
  a licence tag. The rest of the repository, `Mk2_fasterControl_Full` and the single-file
  sketches included, moves from LGPL-2.1 to GPL-3.0-or-later, as PVRouter-3-phase; its source
  files carry an SPDX tag.
- **README:** the new firmware first; the older sketches are frozen. The single-file sketches
  `Mk2_fasterControl_twoLoads_temp_1` and `Mk2_fasterControl_threeLoads_temp_1` carry the
  two-load logic of Robin's version 4, which he archived as problematic.

### Fixed

- **9 dump loads, 9 relays and 9 temperature sensors at most:** the build refuses more, whatever
  the output type, and so does the configurator. The IoT output numbers them with one digit
  (`D1`..`D9`, `R1`..`R9`, `T1`..`T9`); a 10th was sent under a wrong tag.

- **`togglePin()`** changes its pin in one instruction (a write to `PINx`): toggling from the main
  loop could undo a load pin switched by the ADC interrupt in between, on the router and on the
  remote unit.

- **Relay filter longer than 255 datalog periods:** the build refuses it. The relay filter counts
  `RELAY_FILTER_DELAY * 60 / DATALOG_PERIOD_IN_SECONDS` datalog periods in 8 bits: 22 minutes or
  more at 5 s built silently with a much shorter filter (25 minutes gave 44 periods, under
  4 minutes). Both bounds (5 and 255 periods) now apply to the delay that `relays` carries, also
  when it differs from `RELAY_FILTER_DELAY` or is the default 10 minutes; the configurator
  refuses a filter over 255 periods too (5 minutes or more with a 1 s datalog period).

- **RF module that stops answering:** a send no longer waits for ever. The library waits with no
  limit for the module's "mode ready" and "packet sent" flags: an RFM69 failing during the run
  (loose wire, brown-out) froze the main loop, and with it the override pins, the relays, the dual
  tariff, the display and the datalog. Each wait now has a limit (20 ms for a free channel instead
  of 1 s, 10 ms and 50 ms for the flags); after a timeout nothing is sent until the module has
  been initialized again, tried once per datalog period.

- **Start-up banner:** the calibration is printed as `calibration.h` has it, under its names
  there: `f_ctRating`, `f_powerCalPerAmp` and `f_voltageCalNewBoard` on the new board,
  `f_powerCalOldBoard` and `f_voltageCalOldBoard` on the old ones, and for CT2, when present,
  `f_ctRatingDiverted` or `f_powerCalDivertedOldBoard`; the voltage with 6 decimals instead of 5.
  The banner printed `f_powerCal`, which the router computes (on the new board, from the CT
  rating), and which could not be compared with `calibration.h`.

[PVRouter-3-phase]: https://github.com/FredM67/PVRouter-3-phase
