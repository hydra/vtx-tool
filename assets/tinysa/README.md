# tinySA USB protocol notes

Verified notes on the tinySA USB serial (console) protocol, for use when writing code in this
repository that talks to a tinySA.

The wiki documentation is **not** authoritative; where it disagrees with the firmware source,
the firmware source (and observed device behaviour) wins.

## Sources

| What                    | Where                                                       |
|-------------------------|-------------------------------------------------------------|
| Firmware source         | https://github.com/erikkaashoek/tinySA                      |
| Wiki (general docs)     | https://tinysa.org/wiki/pmwiki.php                          |
| Wiki (USB interface)    | https://tinysa.org/wiki/pmwiki.php?n=Main.USBInterface      |

Relevant firmware files: `main.c` (shell, command table, sweep/scan/data commands),
`sa_cmd.c` (most measurement/setting commands), `nanovna.h` (feature flags, limits).

## Verification baseline

| Item                          | Value                                                    |
|-------------------------------|----------------------------------------------------------|
| Device                        | tinySA Ultra+ (`info` reports `tinySA ULTRA+ ZS407`)     |
| Firmware (`version`)          | `tinySA4_v1.4-290-g7378eb8`, `HW Version:V0.5.4 max2871` |
| Firmware source commit        | `7378eb8` (same commit as the device firmware)           |
| Build flags                   | `TINYSA4` (Ultra family), MCU STM32F303                  |
| Verified                      | 2026-11-06, source review + live tests over USB (COM5)   |

All Ultra/Ultra+ notes below assume a `TINYSA4` build. The original tinySA (`TINYSA3`) differs
in several places; those differences are noted where relevant but were not tested.

## Reproducing the findings

`support/tinysa/cli_verify.rs` is a self-contained cargo script that connects to a tinySA, runs
one check per finding and prints `CONFIRMED`, `CONTRADICTED` or `SKIPPED` with the raw device
responses as evidence. It exits non-zero if any finding is contradicted or a check fails.

```bash
rustup toolchain install nightly        # once, cargo scripts still need -Zscript
./support/tinysa/cli_verify.rs COM5     # or /dev/ttyACM0 etc.
```

It only uses queries and commands that are rejected or have no lasting effect, then resumes the
sweep (and pauses it again if it was paused at the start). F13 needs the device to be in
multi-band mode (FREQUENCY → MULTI BAND), otherwise it is reported as `SKIPPED`.

Result against the device in the verification baseline: `confirmed: 33, contradicted: 0,
skipped: 0, errors: 0`.

| ID  | Finding |
|-----|---------|
| F01 | Input is echoed followed by CRLF, every response ends with `ch> ` |
| F02 | Only CR executes a command; LF is discarded |
| F03 | Lines longer than 47 characters are silently truncated |
| F04 | More than 4 arguments → `too many arguments, max 4` (followed by `{command}?`) |
| F05 | Unknown command → `{name}?` |
| F06 | `scanraw` binary format is `{` (`x` LSB MSB)×N `}` `ch> ` — wiki says MSB LSB |
| F07 | `zero` reports the `scanraw` offset (174 dBm on Ultra) |
| F08 | `scan` accepts up to 450 points on Ultra |
| F09 | `scan` prints a dummy `0.000000000` column after each level |
| F10 | `scan` outmask 8 outputs the temp trace |
| F11 | `scan {n}` (one argument) is accepted as a repeat count |
| F12 | `scan` leaves the sweep paused |
| F13 | Multi-band mode: `scan` ignores start/stop and leaves a stale frequency table |
| F14 | `hop` with N points produces N+1 measurements |
| F15 | `hop {freq} {outmask}` with two arguments |
| F16 | `freq` only pauses, it does not change the frequency |
| F17–F27 | Ultra-specific usage of `mode`, `modulation`, `calc`, `spur`, `output`, `levelchange`, `rbw`, `if`, `leveloffset`, `correction`, `marker` |
| F28 | `trace` units/operations; `store`/`clear` do not exist |
| F29 | `selftest` usage |
| F30 | `sweep` sub-commands `normal\|precise\|fast\|noise\|go\|abort` |
| F31 | `capture` is 480×320×2 bytes on the Ultra |
| F32 | Remote desktop frames end with `ch> `, not CRLF |
| F33 | Commands listed by `help` that are not on the wiki |
| F34 | `attenuate` query prints the usage line, then the attenuation in dB |
| F35 | `rbw` query prints the usage line, then the realised RBW with an SI prefix and `Hz` |
| F36 | `ext_gain` query prints the usage line, then the external gain with one decimal |
| F37 | `trace` query prints one `{n}: {unit} {reflevel} {scale} ` line per visible trace |
| F38 | `ultra`, `spur`, `lna` and `trigger` have no query form, their replies do not include the current setting |

F34–F38 were added after the verification baseline, from firmware source review (`sa_cmd.c`,
`main.c`, `chprintf.c` at `7378eb8`). Verified on the same device and firmware on 2026-12-01:
`confirmed: 37, contradicted: 0, skipped: 1 (F13, not in multi-band mode), errors: 0`.

Claims below that are **not** covered by the script were verified by source review only:
`trigger` level units, `scanraw` frequency spacing and option bits, `hop` level not being
unit-converted, `abort on` behaviour, `reset dfu`, `resume {n}`, `waitscan`, the screen only
following `scan` after a completed sweep, the `keypad active` / USB disk /
firmware update refusals, and the number parser details.

## Transport and framing (verified)

Source: `main.c` `VNAShell_readLine`, `VNAShell_executeLine`, `parse_line`, `myshellThread`.

- USB CDC serial port. Baud rate setting is irrelevant (USB CDC).
- On connect the device prints `\r\ntinySA Shell\r\n` then the prompt.
- **Prompt** is `ch> ` (4 bytes, trailing space, no newline). Every command response ends with
  the prompt — this is the only reliable end-of-response marker, including for binary responses.
- **Line terminator is `\r` only.** `\n` and all other control characters (< 0x20) are silently
  discarded, so `\r\n` also works, but `\n` alone never executes a command.
- **Input is echoed** character by character, followed by `\r\n` when `\r` is received. A reader
  must skip the echoed command line before parsing the response.
- Backspace (`0x08`) / DEL (`0x7f`) edit the line.
- Max line length is **48 bytes** (`VNA_SHELL_MAX_LENGTH`, including terminator); extra
  characters are silently dropped (not an error).
- Max **4 arguments** after the command name (`VNA_SHELL_MAX_ARGUMENTS`). More gives
  `too many arguments, max 4\r\n` immediately followed by `{command}?\r\n`, because the parse
  failure falls through to the unknown-command path.
- Arguments are separated by space/tab; `"..."` quotes an argument containing spaces.
- Command names must match exactly (case-sensitive, no prefix matching).
- Unknown command: `{name}?\r\n` then the prompt.
- Most commands print nothing on success — only the echo and the prompt.
- Many commands print `usage: ...` on bad/missing arguments, often followed by the current value
  (e.g. `rbw` → `usage: rbw 0.2..850|auto\r\n850kHz\r\n`). There is no machine-readable error
  status; a client must recognise `usage:` and other error strings.
- Commands flagged `CMD_WAIT_MUTEX` are executed by the sweep thread (this aborts the current
  sweep). If no response within 4 × 5 s the shell prints `Command timeout\r\n`.
- If the on-screen keypad is open, mutex commands are refused with `keypad active\r\n`.
- In USB disk mode (`usbdisk`) most commands are refused with `usb disk mode active\r\n`; during
  SD firmware update all are refused with `firmware update active\r\n`.

## Number formats (verified in source)

Source: `main.c` `my_atoi`, `my_atoui`, `my_atof`.

- Frequencies (`my_atoui`): unsigned, optional `k`/`M`/`G` suffix, decimals allowed with a
  suffix (`5.8G`, `0.1M`). Also accepts `0x`/`0o`/`0b` radix prefixes (undocumented).
- Suffixes are **case-sensitive**: `K` is not recognised and is silently ignored, so
  `hop 5810656K 2` measures at 5 810 656 Hz (5.8 MHz), not 5.81 GHz. Observed on the device.
- Integers (`my_atoi`): optional sign, `k`/`M`/`G` suffix, **no decimals** (`977.5M` parses as
  `977` then stops — wrong value, no error).
- Floats (`my_atof`): decimal point or comma, exponent, suffixes `k M G m u n p`.
- Invalid input generally parses as 0 or a partial value without any error message.
- Numeric output uses `%e`/`%f` style formatting, e.g. `-8.068750e+01`, `-93.500000000`.

## Documentation vs firmware

### Correct (matches source and/or device)

- Frequency/level/time input formats (but see integer caveat above).
- `abort [off|on]`; without arguments aborts the running command (only when enabled).
- `attenuate auto|0..31` (no range check in firmware; query prints usage + current value).
- `caloutput off|30|15|10|4|3|2|1`.
- `clearconfig 1234`.
- `color [{id} {rgb24}]` (no args dumps the palette after a usage line).
- `dac [0..4095]`.
- `data 0..2`: 0=temp, 1=stored, 2=measurement. One `%e` value per line, in the current unit.
- `deviceid [{number}]`; query prints `deviceid {n}\r\n`.
- `ext_gain -100..100`.
- `frequencies`: one integer Hz value per line, `sweep_points` lines.
- `load 0..4`, `recall 0..4`, `save 0..4` (0 = startup preset).
- `menu {#} [{#} [{#} [{#}]]]`.
- `pause`, `resume`, `release`, `remark`, `reset`, `restart {seconds}` (Ultra only).
- `repeat 1..1000` (no args → 1).
- `saveconfig`.
- `sweep` query → `{start} {stop} {points}\r\n`, e.g. `5600000000 6000000000 450\r\n` (verified).
- `sweep start|stop|center|span|cw {freq}` and `sweep {start} [stop] [points]`.
- `sweeptime` (firmware range `0.003..60` s; query prints current value).
- `text {keypadtext}`, `touch {x} {y}`, `touchcal`, `touchtest`, `threads`.
- `vbat` → `{n} mV\r\n` (verified); `vbat_offset [{0..4095}]`.
- `version` (Ultra prints a second `HW Version:` line, see below).
- `wait [{seconds}]` (integer seconds only), `waitscan [{scans}]`.

### Mismatches (wiki is wrong or incomplete for the Ultra)

| Command      | Wiki says | Firmware / device actually does |
|--------------|-----------|----------------------------------|
| `scanraw`    | data is `'x' MSB LSB` | **`'x' LSB MSB`** (little-endian). Verified: `x aa 0a` = 0x0AAA = 2730 → 2730/32 − 174 = −88.7 dBm. |
| `scanraw`    | subtract 128 / 174 | offset is `config.ext_zero_level` (default 128 tinySA, 174 Ultra), changeable with the undocumented `zero {level}` command. Verified device value: 174. |
| `scanraw`    | framing | response is `{` + (`x` LSB MSB) × N + `}` then **directly** `ch> ` (no CRLF). Frequencies are `start + i·(stop−start)/points`, i = 0..points−1, so the last point is **not** `stop`. If aborted, fewer points are sent but `}` is still sent. Option bit 1 = unbuffered, bit 2 = continuous (repeats until a new command arrives). |
| `scan`       | points max 290 | max is `POINTS_COUNT` = **450** on Ultra (290 on tinySA). Verified: `451` → `sweep points exceeds range 450`. |
| `scan`       | outmask 1/2/4 | also **8 = temp trace**. Each level is printed as `%e %f ` i.e. **value followed by a dummy `0.000000000`** column (NanoVNA heritage). Lines end with a trailing space then `\r\n`. Output only happens when all 4 arguments are given. Verified. |
| `scan`       | — | `scan` with 0 args scans the current range; with 1 arg it is a **repeat count**. `scan` **leaves the sweep paused** (verified: `status` → `Paused`); send `resume` afterwards. |
| `scan`       | — | **In multi-band mode (`__BANDS__`, Ultra) `start`/`stop` are ignored** and the configured bands are scanned instead. Afterwards the band index table is left sized for the scan's point count, so `sweep` reports a bogus stop (observed `5600000000 50500000000 450`) until settings are recalculated (e.g. by `resume`). A following `scan 1` takes ~27 s with the stale table versus 0.4 s after `resume`. Verified on device. |
| `hop`        | 3rd param "below 450" is points | ≤ `POINTS_COUNT` (450) is treated as points, and step = (stop−start)/points with an **inclusive** loop, so N points produces **N+1** measurements. Verified: `hop 5800M 5810M 2 3` returned 3 lines. |
| `hop`        | — | `hop {freq}` measures one frequency; `hop {freq} {outmask}` (2 args) is a single frequency with outmask, **not** start/stop. Default outmask is 3. Output `{freq} {level} \r\n`; level is always dBm (not unit-converted). |
| `freq`       | pauses sweep and sets measurement frequency | **Only pauses the sweep.** `set_frequency()` in `main.c` is an empty stub; the frequency is never changed. Verified: sweep range unchanged, `status` → `Paused`. Use `sweep cw {freq}` instead. |
| `mode`       | `mode low\|high input\|output` | Ultra: `mode [low] input\|output`; `high` is rejected (verified: `usage: mode [low] input\|output`). |
| `modulation` | `off\|AM_1kHz\|AM_10Hz\|NFM\|WFM\|extern` | Ultra: `off\|am\|fm\|freq {100..6000}\|depth {n}\|deviation {n}`. tinySA: `off\|am\|nfm\|wfm\|extern\|freq {n}`. Lower case only. |
| `calc`       | `off\|minh\|maxh\|maxd\|aver4\|aver16\|quasip` | `calc [{trace#}] off\|minh\|maxh\|maxd\|aver4\|aver16\|aver\|quasi\|log\|lin` (`log`/`lin` Ultra only). **`quasip` is rejected**, it is `quasi` (verified). |
| `spur`       | `on\|off` | Ultra: `off\|on\|auto`. |
| `output`     | `on\|off` | Ultra also accepts `normal\|mixer`. |
| `levelchange`| `-70..+70` | Ultra: `-90..+90` (usage text only, no range check). |
| `level`      | `-76..13` | Ultra has no high mode; usage range is not printed on the Ultra. No range check. |
| `rbw`        | `auto\|3..600` kHz | Ultra: `auto\|0\|0.2..850` kHz (float); tinySA `0.2..600`. Verified usage text. |
| `if`         | `0 \| 433M..435M` | Ultra: `0` or `975M..979M` (`1067M..1073M` on hardware with the alternate IF); range is ±5 MHz around the default IF. Integer parse only. The usage text is printed as `usage: usage: if {...}` (duplicated prefix). Verified device: `1067M..1073M`, current `1.069506458GHz`. |
| `leveloffset`| `low\|high\|switch [output] {error}` | Ultra list: `low\|switch\|receive_switch\|out_switch\|lna\|harmonic\|shift\|shift1..4\|drive1..3\|direct\|direct_lna\|ultra\|ultra_lna\|harmonic_lna\|adf\|direct_output\|low_output`. No `high` on Ultra. |
| `correction` | `{table} [(0..9\|0..19) {freq} {level}]` | Ultra tables: `low\|lna\|ultra\|ultra_lna\|direct\|direct_lna\|harm\|harm_lna\|out\|out_direct\|out_adf\|out_ultra`, plus `correction off\|on` and `correction {table} reset`. |
| `marker`     | id 1..4 | Ultra has **8** markers (`MARKER_COUNT`). Extra sub-commands `delta\|noise\|tracking\|trace\|trace_aver`; `marker off` disables all. A numeric arg > `sweep_points` is a frequency, otherwise an index. Output `{id} {index} {freq} {value %.2e}\r\n` (verified `1 77 5668210837 -4.91e+01`). |
| `trace`      | `dBm\|dBmV\|dBuV\|V\|W\|store\|clear\|subtract` | Units: `dBm\|dBmV\|dBuV\|RAW\|V\|Vpp\|W\|dBV`. Trace ops: `trace [n] copy\|freeze\|subtract\|view\|value ...`; `store`/`clear` do not exist. Ultra has 4 traces. Query output `{n}: {unit} {reflevel} {scale} \r\n` (verified). |
| `trigger`    | level always in dBm | level is in the **currently selected unit** (converted with `to_dBm()`). A level sets trigger mode to `normal` if it was `auto`. |
| `selftest`   | `selftest 0 0..9` | `selftest {test#} [arg]` (usage text says `1-3`). |
| `capture`    | 320×240, 2 bytes/pixel | Ultra screen is **480×320**, 2 bytes/pixel (307200 bytes) then `ch> `. With any argument the Ultra sends RLE8-compressed data (NanoVNA-D format). Pixels are RGB565, **high byte first** (decoding the capture this way renders the screen correctly). |
| `bulk`/`fill`| frame ends with `\r\n` | frame is `{name}\r\n` + x,y,w,h (int16 LE) + payload, then **`ch> `** (not `\r\n`). Ultra also sends `rle8` and `scrl` frames; `refresh off\|on\|rle`. |
| `sweep`      | — | also accepts `normal\|precise\|fast\|noise` (step delay) and `go\|abort`. |
| `resume`     | no args | optional `resume {n}` sweeps `n` times then pauses. |
| `abort`      | — | when `abort on` is set, mutex commands return immediately instead of waiting for completion. |
| `reset`      | — | `reset dfu` reboots into DFU mode. |

### ULTRA mode must be on for any measurement above ~900 MHz (Ultra)

The signal path is chosen per frequency in `sa_core.c` (`signal_path = PATH_ULTRA` only when
`config.ultra` is set). With ULTRA off, a frequency above the normal range is still "measured",
but through the low path, which only sees a leaked/attenuated fraction of the signal. There is
no error or warning.

- `sweep` clamps frequencies to the current maximum, which exposes the problem: with ULTRA off,
  `sweep 5600M 6000M` results in `900000000 900000000 450`. Observed on the device.
- **Multi-band mode hides it**: band edges entered in the UI (`KM_BAND_START`/`KM_BAND_END` in
  `ui.c`) are not clamped, so the screen can show a 5.6–6.0 GHz band with a plausible-looking
  peak while ULTRA is off. Observed on the device: a 5.81 GHz carrier read −26.7 dBm (multi-band,
  ULTRA off, 30 dB attenuation) and −51 dBm (normal sweep, ULTRA off, 0 dB attenuation), versus
  −19.1 dBm with ULTRA on. A reference meter read −20 to −23 dBm throughout.
- `hop` does not check either; it measures through whatever path `config.ultra` selects.
- `ultra` has no query form, so client code cannot read the state; send `ultra on` explicitly
  before measuring above ~900 MHz. It is not persisted unless followed by `saveconfig`.
- LEVEL CAL (`calibrate()`) saves and restores `config.ultra`, so it does not change it.

### Saving and restoring measurement state

- `save {0..4}` stores the whole `setting_t` struct in flash; `recall {0..4}` / `load {0..4}`
  restore it (`caldata_recall()` in `flash.c` also recalculates the frequency table). Slot 0 is
  the power-on preset.
- A preset includes settings that have **no dedicated CLI command**: the measurement mode (e.g.
  Channel Power), VBW, multi-band mode and band table. It also includes sweep range, RBW,
  attenuation (and whether it is auto), `ext_gain`, `repeat`, spur, LNA, trace scale/reference
  level.
- Settings without a dedicated command can still be set with the generic `menu` command, which
  invokes menu items by 1-based position (`cmd_menu` in `main.c`). When invoked this way, keypads
  do not wait for input (`if (in_menu_command) return;` in `ui_process_keypad()`, `ui.c`), so set
  the values afterwards with normal commands. Menu positions depend on the firmware build.
  Verified on the device (firmware `7378eb8`):
  - `menu 8 8 4` = MEASURE → MORE → CHANNEL POWER. Its callback (`menu_measure_acb`, case
    `M_CP`) calls `reset_settings()` first, which resets sweep range, attenuation, RBW, VBW,
    repeat, spur and multi-band (not `ext_gain`), so it must be sent **before** those settings.
    The channel width is the sweep span / 3.
  - `menu 3 8 5` = FREQUENCY → VBW → 0.33 RBW (`vbwsel_x100` = 3). Item 1 is AUTO, items 2–6
    are 0.01, 0.03, 0.10, 0.33, 1.00 × RBW (label = 1 / `vbwsel_x100`).
- ULTRA (`config.ultra`) is **not** part of a preset. A recalled preset restores its sweep range
  without clamping, so send `ultra on` **before** `recall` (see the section above).
- Channel power can be computed on the host without Channel Power mode, using the firmware's
  own formula (`sa_core.c`, `M_CP` block): for the points `i` inside the channel,
  `CP_mW = Σ 10^(dBm_i/10) × (point_spacing_Hz / RBW_Hz)`, where `dBm_i` comes from `data 2`
  (`measured[TRACE_ACTUAL]`, in the current unit, so use `trace dBm`), point frequencies from
  `frequencies` and RBW from the `rbw` query. Verified on the device: the host computation over
  each third of the span matched `channel` to within 0.03 dB on all three channels. Use
  `frequencies` to check the sweep really covers the expected range (multi-band/ULTRA traps).
- Channel Power results are read with the undocumented `channel [1-3]` command
  (`channel[2] : 12.4\r\n`, or just `12.4\r\n` for one channel), in dBm including `ext_gain`.
  Values update once per sweep; `waitscan 2` then `channel 2` then `resume` gives a fresh reading
  (verified on the device). `channel` keeps reporting the last results after Channel Power mode is
  left (`channel_power[]` is only written in the `M_CP` block), so to confirm the mode is active,
  compare it with the host computation from the same paused sweep.
- `ext_gain` is subtracted inside the RSSI correction (`sa_core.c`, `correct_RSSI`), so `data`,
  `channel` and the screen all include it. `menu 8 8 4` / `reset_settings()` do not change it.
- With no signal at the input the measured level sits at a fixed floor: `data 2` returns exactly
  the same values on every sweep, and changing `attenuate` shifts them by exactly the attenuation.
  This is not a stale trace. Observed on the device (5.77–5.83 GHz, RBW 850 kHz, VTX off).
- The settings panel colour shows auto vs manual: green = user-set, normal text colour = auto.
  `ultra`, `lna`, `spur`, VBW, measurement mode and multi-band cannot be queried over USB; a
  `capture` of the screen is the only way to read them remotely.

### State survives a USB replug

The tinySA Ultra runs on its battery, so unplugging and replugging the USB cable does not reset
it. A new connection finds whatever state the previous connection, the touch screen or the
power-on preset left behind, including settings the client never sends. Several of these change
the measured level without any error: trace averaging/max hold (`calc`), trigger mode, LNA, AGC,
VBW, step delay mode, measurement mode, multi-band mode and trace subtract/freeze.

Most setting commands print nothing on success, so an empty reply only proves the command was
parsed, not that the setting took effect. Read settings back where a query exists (next
section), and reset everything else to a known state on connect (the section after that).

### Reading settings back

Source: `sa_cmd.c` and `main.c` command handlers, number formatting in `chprintf.c` (`ftoaS`
for `%F`, `ftoa` for `%f`). These queries have no side effects.

| Query       | Reply (after the echo) | Notes |
|-------------|------------------------|-------|
| `attenuate` | `usage: attenuate 0..31\|auto\r\n  30\r\n` | `%4.2F`: left-padded to 4 characters (verified: `  30`), SI-prefixed, trailing zeros removed (`500m` for 0.5). Reports the value, not whether it is auto. |
| `rbw`       | `usage: rbw 0.2..850\|auto\r\n850kHz\r\n` | `%.1FHz` of `actual_rbw_x10`: the RBW the radio realised, roughly 3 significant digits. |
| `ext_gain`  | `usage: ext_gain -100.0..+100.0\r\n-30.0\r\n` | `%.1f`: always one decimal. |
| `trace`     | `1: dBm 30.000000000 10.000000000 \r\n` | One line per **visible** trace: number, unit, reference level, scale. Unit and reference level are shared by all traces, so they cannot be read while no trace is visible. |
| `sweep`, `frequencies` | see above | `frequencies` also exposes ULTRA being off (clamped to 900 MHz) and multi-band mode. |

Settings that **cannot** be read back over USB: `ultra`, `spur`, `lna`, `agc`, `trigger`,
`repeat`, VBW, measurement mode, multi-band mode. Their commands only print a usage line when
sent without arguments (F38). `repeat` without arguments is **not** a query: it sets the
repeat count to 1.

`calc` is an exception not yet used by the driver: an invalid argument prints the usage line
followed by the current calc mode of the trace (observed in F19: `calc quasip` →
`usage: calc ...\r\nOFF\r\n`).

### Resetting to a known state

`reset_settings()` in `sa_core.c` resets almost every per-measurement setting: sweep range,
attenuation (to auto), RBW (auto), VBW (auto), `repeat` (1), spur removal, LNA (off in low
mode), AGC (auto), step delay mode (normal), trigger (auto), measurement mode (off), multi-band
mode and bands, trace unit (dBm), reference level/scale (auto), and every trace's averaging
(`calc`), freeze and subtract.

It does **not** reset `ext_gain`, `ultra` (`config.ultra`), the correction and `leveloffset`
tables, the IF, or the `lna2`/`agc` register overrides; those are configuration, or are only
changed over USB.

There is no shell command that calls it directly. The ways to reach it, and why only one is
usable by client code:

| Path | Calls `reset_settings()` | Usable |
|------|--------------------------|--------|
| `mode low input` | only when the current mode is not already low input (`set_mode`) | Use it first to make sure the mode is low input, which the menu path below resets *within* |
| `menu 8 8 4` (MEASURE → MORE → CHANNEL POWER) | always, with the current mode | **Yes.** Follow with `menu 8 1` (MEASURE → OFF) to leave Channel Power mode; that also turns off trace 1 averaging and the LNA. Verified on the device (see "Saving and restoring measurement state"). |
| `load 0` | only when slot 0 is empty | No, normally loads the startup preset instead |
| PRESET → LOAD DEFAULTS / STORE → FACTORY DEFAULTS | always, with low mode | **No**: both then `caldata_save(0)`, overwriting the user's startup preset, and LOAD DEFAULTS also clears the backup |

So the reset sequence is `mode low input`, `menu 8 8 4`, `menu 8 1`, after which `ultra on`,
`ext_gain` and every other setting must be sent again.

### Commands present in firmware but not on the wiki (Ultra build)

From the command table in `main.c` and the device's `help` output:

`time`, `nf`, `zero`, `status` (prints `Paused`/`Resumed`), `test`, `channel`, `line`,
`usart`, `usart_cfg`, `if1`, `lna2`, `agc`, `actual_freq`, `freq_corr`, `avoid`, `lna`,
`direct`, `ultra`, `sd_list`, `sd_read`, `sd_delete`, `usbdisk`, `fwupdate`, plus hidden
single-letter debug commands (`y i v a b t k e ...`, not listed by `help`).

`help` output on the Ultra is split into two lines: `commands: ...` (commands allowed in
SD-card scripts) and `Other commands: ...`.

## Device output reference (captured from the device)

```
version\r\n
tinySA4_v1.4-290-g7378eb8\r\n
HW Version:V0.5.4 max2871\r\n
ch> 
```

```
scan 5800M 5810M 5 3\r\n
5600000000 -8.068750e+01 0.000000000 \r\n      <- multi-band mode: requested range ignored
...
ch> 
```

```
hop 5800M 5810M 2 3\r\n
5800000000 -93.500000000 \r\n
5805000000 -94.000000000 \r\n
5810000000 -91.000000000 \r\n
ch> 
```

```
scanraw 5800M 5810M 4  (hex, after the echoed command line)
7b 78 aa 0a 78 ca 0a 78 aa 0a 78 9a 0a 7d 63 68 3e 20
{  x  LSB MSB ...                      }  c  h  >  ' '
```

## Recommendations for client code

- Terminate commands with `\r`; read until the `ch> ` prompt; discard the echoed line.
- Send `ultra on` before measuring above ~900 MHz; never rely on the UI state.
- Do not use `freq` to tune; use `sweep cw {freq}` or `hop {freq}`.
- For single-frequency power readings, `hop {freq} 2` is the simplest: one line, dBm, no state
  change except pausing/resuming the sweep.
- After `scan`, send `resume` if the display should keep sweeping.
- Do not rely on `scan` start/stop when the device may be in multi-band mode.
- Treat any response containing `usage:`, `?\r\n`, `exceeds range`, `invalid`, `timeout`,
  `keypad active`, `usb disk mode active` or `firmware update active` as an error.
- Check that the echoed line is the command that was sent. A prompt left over from an earlier,
  timed-out command, or the `tinySA Shell` banner after a replug, otherwise pairs a reply with
  the wrong command; with most setting commands replying with nothing, that goes unnoticed.
- Reset to a known state on every connection and read back every setting that has a query (see
  "State survives a USB replug").

## Command sequence for power level monitoring

```
remark disable any measurement mode first
menu 8 0

ultra on

attenuate 30

remark for direct connection with -30db attenuator
ext_gain -30

remark decrease scan time by disabling spur removal
spur off

repeat 1

remark to stop the trace bouncing around on auto mode
trace reflevel 30

trace 1 view on
trace 2 view off
trace 3 view off
trace 4 view off

freq 5800M
sweep 5800M 5800M 25

remark verify there are 25 scan frequencies, all using 5800Mhz
frequencies

resume
```

example log of the above (including comments)

```
ch> remark disable any measurement mode first
too many arguments, max 4
remark?
ch> menu 8 0
ch>
?
ch> ultra on
ch>
?
ch> attenuate 30
ch>
?
ch> remark for direct connection with -30db attenua
too many arguments, max 4
remark?
ch> ext_gain -30
ch>
?
ch> remark decrease scan time by disabling spur rem
too many arguments, max 4
remark?
ch> spur off
ch>
?
ch> repeat 1
ch>
?
ch> remark to stop the trace bouncing around on aut
too many arguments, max 4
remark?
ch> trace reflevel 30
ch>
?
ch> trace 1 view on
ch> trace 2 view off
ch> trace 3 view off
ch> trace 4 view off
ch>
?
ch> freq 5800M
ch> sweep 5800M 5800M 25
ch>
?
ch> remark verify there are 25 scan frequencies, al
too many arguments, max 4
remark?
ch> frequencies
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
5800000000
ch>
?
ch> resume
ch>
```

after the setup issue the `pause`, then `scan` then `marker` commands to get the max power level recorded over the points

example log:
```
ch> pause
ch> scan
ch> marker
1 10 5800000000 1.65e+01
ch> scan
ch> marker
1 14 5800000000 1.50e+01
ch>
```

### Notes on the sequence above (verified in source and on the device)

- `menu 8 0` does **not** disable the measurement mode: `cmd_menu` calls `menu_invoke(0 - 1)`
  and `current_menu_item()` (`ui.c`) returns `NULL` for a negative index, so the second item is
  silently ignored and only the MEASURE menu is opened. MEASURE → OFF is `menu 8 1`
  (`menu_measure[]` in `ui.c`, item 1 is `M_OFF`). Unlike Channel Power, selecting OFF does not
  call `reset_settings()`.
- `freq 5800M` only pauses the sweep (see the `freq` mismatch above); `sweep 5800M 5800M 25`
  is what sets the frequency.
- The peak can be read either from `marker` (with a peak-tracking marker) or by taking the
  maximum of `data 2`. Both give the same value, but on the device `scan` + `data 2` took
  ~17 ms against ~37 ms for `scan` + `marker`, `marker` prints only three significant digits
  (`%.2e`), and once it lagged one scan behind `data 2`. `data 2` also does not depend on how
  the marker is configured. The application uses `data 2`.
- `scan` and `data` are `CMD_WAIT_MUTEX` commands, executed by the sweep thread. A single
  `scan` of 25 points takes ~6 ms and `data 2` ~2 ms, but a command that arrives while the
  sweep thread is redrawing the screen waits for it, taking ~120 ms. Scanning back to back
  at a 20 ms interval achieved 20–40 scans per second, not 50.
- The first `scan` after a settings change (e.g. `ext_gain`) takes ~150 ms.

### The screen only follows `scan` after a completed sweep

Source: `main.c` at `7378eb8`, `Thread1` (the sweep thread), `cmd_scan`, `cmd_waitscan`,
`cmd_resume`. Source review only; observed symptom below.

- The sweep thread only recalculates the on-screen trace (`plot_into_index(measured)` and
  `REDRAW_CELLS`) when the global `completed` is true. `completed` is only assigned by the
  sweep thread's own sweep (`completed = sweep(true)`, or the self test); `cmd_scan` calls
  `sweep()` directly and never sets it.
- While paused, `completed` keeps whatever the last sweep of the device's own returned. A
  `CMD_WAIT_MUTEX` command (or `pause`) that arrives mid-sweep aborts that sweep, so it returns
  `false`. After a connection or a settings change the screen then keeps showing the old trace,
  drawn with the old point count, however many `scan`s follow. Observed on the device: after a
  sweep change the screen kept drawing part of the previous line.
- Once `completed` is true, every later shell command is followed by `plot_into_index` and a
  redraw, so each `scan` appears on the screen while the sweep stays paused. Each `scan` then
  waits for the previous redraw. Observed in the application: 11 readings per second against
  23–27 with `completed` false.
- `waitscan 1` runs in the shell thread (not `CMD_WAIT_MUTEX`), pauses, calls `resume_once(1)`
  so the sweep thread runs one sweep of its own, polls every 100 ms until that sweep has
  finished, then replies with just the prompt. It leaves `completed` true, so it costs the scan
  rate from then on.
- `resume`, a delay long enough for one sweep and its redraw, then `pause` draws the screen
  and leaves `completed` false: `pause` is a `CMD_WAIT_MUTEX` command, so it aborts the sweep in
  progress, or the next one if it arrives during a redraw. A `pause` that lands in the few
  milliseconds between the end of a sweep and the sweep thread's shell check leaves `completed`
  true; the next `resume`/`pause` clears it again.
- The application does `resume`, 200 ms, `pause` every 2 s, and straight after connecting,
  retuning or changing the attenuation, but not while an automatic calibration is measuring.

### Why the application controls the scans

The application pauses the sweep and starts every scan itself (`scan`, then `data 2`), rather
than leaving the tinySA sweeping and reading what it shows. Three approaches were tried on the
device (tinySA Ultra, firmware 7378eb8, VTX on 5800 MHz through a 30 dB attenuator):

| Approach | Readings per second | Screen | Outcome |
|---|---|---|---|
| Pause, then `scan` + `data 2` per reading (this one) | 20–40 | Paused, redrawn every 2 s (see above) | Every reading is a complete, new scan. |
| `scan` + `data 2` + `resume` per reading | ~3.5 | Live | Too slow: every `CMD_WAIT_MUTEX` command waits for the running sweep and screen redraw, so `scan` took ~149 ms and `data 2` ~121 ms. A retune took ~590 ms. |
| Sweep left running, `marker 1` polled every 50 ms (branch `tinysa-attempt-2`) | ~18 marker updates | Live | Stable at first, then large dips in the averaged reading. |

The continuous-sweep approach fails because the tinySA, not the application, decides when a
sweep happens:

- The sweep thread also redraws the screen and executes shell commands, so the time between
  sweeps is irregular. The marker updated mostly every 20–45 ms, with stretches of
  ~105–125 ms; on the screen, updates come in bursts with stalls in between.
- Polling more often slows the sweep down: polling every 5 ms saw fewer marker updates than
  polling every 20 ms, and back-to-back `data 2` commands stopped the sweep altogether (40 of
  them over 1.3 s returned the same trace). The rate cannot be raised to compensate.
- A reading cannot be told apart from the previous one: neither `marker` nor `data 2` says
  which sweep its value came from, and two sweeps can give the same value. A value that stays
  on screen through a stall is read several times, so during a stall a 500 ms averaging window
  holds only a few real sweeps, and a single low sweep pulls the average down.
- Polled back to back, the marker reply sometimes changed twice within 1 ms, so a read can
  catch the marker partway through an update.

With the application controlling the scans, every reading is exactly one complete scan made
after the previous reading, the rate is set by the application rather than by the screen
redraw, and more real readings fall within each averaging window. The cost is that the
tinySA's screen shows a paused sweep while the application is connected, redrawn every 2 s
(see "The screen only follows `scan` after a completed sweep").

The dips are also visible in the waveform on the tinySA's own screen, so they are real
measurements, not an artefact of the averaging; their cause (the VTX's signal or the tinySA)
is unknown. Whether, and how often, they occur in paused scanning has not yet been measured
over a long run.
