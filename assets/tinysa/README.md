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

Claims below that are **not** covered by the script were verified by source review only:
`trigger` level units, `scanraw` frequency spacing and option bits, `hop` level not being
unit-converted, `abort on` behaviour, `reset dfu`, `resume {n}`, the `keypad active` / USB disk /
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
| `capture`    | 320×240, 2 bytes/pixel | Ultra screen is **480×320**, 2 bytes/pixel (307200 bytes) then `ch> `. With any argument the Ultra sends RLE8-compressed data (NanoVNA-D format). Byte order not verified. |
| `bulk`/`fill`| frame ends with `\r\n` | frame is `{name}\r\n` + x,y,w,h (int16 LE) + payload, then **`ch> `** (not `\r\n`). Ultra also sends `rle8` and `scrl` frames; `refresh off\|on\|rle`. |
| `sweep`      | — | also accepts `normal\|precise\|fast\|noise` (step delay) and `go\|abort`. |
| `resume`     | no args | optional `resume {n}` sweeps `n` times then pauses. |
| `abort`      | — | when `abort on` is set, mutex commands return immediately instead of waiting for completion. |
| `reset`      | — | `reset dfu` reboots into DFU mode. |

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
- Do not use `freq` to tune; use `sweep cw {freq}` or `hop {freq}`.
- For single-frequency power readings, `hop {freq} 2` is the simplest: one line, dBm, no state
  change except pausing/resuming the sweep.
- After `scan`, send `resume` if the display should keep sweeping.
- Do not rely on `scan` start/stop when the device may be in multi-band mode.
- Treat any response containing `usage:`, `?\r\n`, `exceeds range`, `invalid`, `timeout`,
  `keypad active`, `usb disk mode active` or `firmware update active` as an error.
