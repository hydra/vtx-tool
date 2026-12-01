#!/usr/bin/env -S cargo +nightly -Zscript
---cargo
[package]
edition = "2024"

[dependencies]
serialport = "4"
---

//! Verifies the tinySA USB console protocol findings documented in `assets/tinysa/README.md`
//! against a real device.
//!
//! Usage (from bash):
//!
//! ```text
//! ./support/tinysa/cli_verify.rs <serial-port>      e.g. COM5 or /dev/ttyACM0
//! ```
//!
//! Requires a nightly toolchain (`rustup toolchain install nightly`) for `cargo -Zscript`.
//!
//! Each finding is reported as:
//! - CONFIRMED: the device behaves as described in the finding.
//! - CONTRADICTED: the device does not behave as described in the finding.
//! - SKIPPED: the finding does not apply to the connected device or its current state.
//!
//! The suite only uses query commands and commands that are rejected or have no lasting effect.
//! The sweep is resumed at the end, and paused again if it was paused at the start.

use std::fmt;
use std::io::{self, Read, Write};
use std::ops::RangeInclusive;
use std::process::ExitCode;
use std::time::{Duration, Instant};

const PROMPT: &[u8] = b"ch> ";
const BAUD_RATE: u32 = 115_200;
const READ_POLL_INTERVAL: Duration = Duration::from_millis(50);
const COMMAND_TIMEOUT: Duration = Duration::from_secs(60);
const QUIET_PERIOD: Duration = Duration::from_millis(1000);
const REMOTE_DESKTOP_CAPTURE_PERIOD: Duration = Duration::from_secs(3);
const EVIDENCE_MAX_LENGTH: usize = 400;

const SHELL_MAX_LINE_LENGTH: usize = 48;
const SHELL_MAX_ARGUMENTS: usize = 4;

const ULTRA_VERSION_PREFIX: &str = "tinySA4_";
const ULTRA_POINTS_COUNT: usize = 450;
const ULTRA_SCANRAW_ZERO_LEVEL: &str = "174dBm";
const ULTRA_MARKER_COUNT: usize = 8;
const ULTRA_LCD_SIZE: (usize, usize) = (480, 320);
const LCD_SIZE: (usize, usize) = (320, 240);
const BYTES_PER_PIXEL: usize = 2;

const SCANRAW_DBM_SCALE: f64 = 32.0;
const PLAUSIBLE_DBM: RangeInclusive<f64> = -180.0..=30.0;

const SCAN_START_HZ: u64 = 100_000_000;
const SCAN_STOP_HZ: u64 = 200_000_000;
const SCAN_POINTS: usize = 5;
const FREQ_COMMAND_TARGET_HZ: u64 = 123_456_789;

const WIKI_COMMANDS: &[&str] = &[
    "attenuate",
    "abort",
    "calc",
    "caloutput",
    "capture",
    "clearconfig",
    "color",
    "correction",
    "dac",
    "data",
    "deviceid",
    "freq",
    "frequencies",
    "if",
    "info",
    "help",
    "hop",
    "level",
    "levelchange",
    "leveloffset",
    "load",
    "marker",
    "menu",
    "mode",
    "modulation",
    "ext_gain",
    "output",
    "pause",
    "rbw",
    "recall",
    "refresh",
    "release",
    "remark",
    "repeat",
    "reset",
    "restart",
    "resume",
    "save",
    "saveconfig",
    "scan",
    "scanraw",
    "selftest",
    "spur",
    "sweep",
    "sweeptime",
    "text",
    "threads",
    "touch",
    "touchcal",
    "touchtest",
    "trace",
    "trigger",
    "vbat",
    "vbat_offset",
    "version",
    "wait",
    "waitscan",
];

#[derive(Debug)]
enum ShellError {
    Open {
        port: String,
        source: serialport::Error,
    },
    Io {
        operation: &'static str,
        source: io::Error,
    },
    Timeout {
        command: String,
        received: String,
    },
    UnexpectedEcho {
        command: String,
        received: String,
    },
}

impl fmt::Display for ShellError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ShellError::Open { port, source } => {
                write!(
                    f,
                    "Unable to open serial port. port: '{port}', error: '{source}'"
                )
            }
            ShellError::Io { operation, source } => {
                write!(
                    f,
                    "Serial I/O failed. operation: '{operation}', error: '{source}'"
                )
            }
            ShellError::Timeout { command, received } => write!(
                f,
                "Timed out waiting for response. command: '{command}', received: '{received}'"
            ),
            ShellError::UnexpectedEcho { command, received } => write!(
                f,
                "Response did not start with the echoed command. command: '{command}', received: '{received}'"
            ),
        }
    }
}

struct Response {
    body: Vec<u8>,
}

impl Response {
    fn parse(command: &str, raw: &[u8]) -> Result<Self, ShellError> {
        let echo = format!("{command}\r\n");
        let is_framed = raw.starts_with(echo.as_bytes()) && raw.ends_with(PROMPT);
        if !is_framed {
            return Err(ShellError::UnexpectedEcho {
                command: command.to_string(),
                received: escape(raw),
            });
        }
        Ok(Response {
            body: raw[echo.len()..raw.len() - PROMPT.len()].to_vec(),
        })
    }

    fn text(&self) -> String {
        String::from_utf8_lossy(&self.body).into_owned()
    }

    fn lines(&self) -> Vec<String> {
        self.text()
            .split("\r\n")
            .filter(|line| !line.is_empty())
            .map(str::to_string)
            .collect()
    }
}

struct Shell {
    port: Box<dyn serialport::SerialPort>,
}

impl Shell {
    fn open(port_name: &str) -> Result<Self, ShellError> {
        let port = serialport::new(port_name, BAUD_RATE)
            .timeout(READ_POLL_INTERVAL)
            .open()
            .map_err(|source| ShellError::Open {
                port: port_name.to_string(),
                source,
            })?;
        let mut shell = Shell { port };
        shell.synchronize()?;
        Ok(shell)
    }

    fn synchronize(&mut self) -> Result<(), ShellError> {
        self.read_until_quiet()?;
        self.write_raw("\r")?;
        self.read_until("\r", ends_with_prompt)?;
        Ok(())
    }

    fn write_raw(&mut self, text: &str) -> Result<(), ShellError> {
        self.port
            .write_all(text.as_bytes())
            .map_err(|source| ShellError::Io {
                operation: "write",
                source,
            })
    }

    fn read_available(&mut self, received: &mut Vec<u8>) -> Result<usize, ShellError> {
        let mut chunk = [0u8; 4096];
        match self.port.read(&mut chunk) {
            Ok(count) => {
                received.extend_from_slice(&chunk[..count]);
                Ok(count)
            }
            Err(error) if error.kind() == io::ErrorKind::TimedOut => Ok(0),
            Err(source) => Err(ShellError::Io {
                operation: "read",
                source,
            }),
        }
    }

    fn read_until(
        &mut self,
        command: &str,
        is_complete: impl Fn(&[u8]) -> bool,
    ) -> Result<Vec<u8>, ShellError> {
        let started = Instant::now();
        let mut received = Vec::new();
        while !is_complete(&received) {
            if started.elapsed() > COMMAND_TIMEOUT {
                return Err(ShellError::Timeout {
                    command: command.to_string(),
                    received: escape(&received),
                });
            }
            self.read_available(&mut received)?;
        }
        Ok(received)
    }

    fn read_for(&mut self, duration: Duration) -> Result<Vec<u8>, ShellError> {
        let started = Instant::now();
        let mut received = Vec::new();
        while started.elapsed() < duration {
            self.read_available(&mut received)?;
        }
        Ok(received)
    }

    fn read_until_quiet(&mut self) -> Result<Vec<u8>, ShellError> {
        let mut received = Vec::new();
        let mut last_data = Instant::now();
        while last_data.elapsed() < QUIET_PERIOD {
            if self.read_available(&mut received)? > 0 {
                last_data = Instant::now();
            }
        }
        Ok(received)
    }

    fn send_raw(&mut self, command: &str) -> Result<Vec<u8>, ShellError> {
        self.write_raw(&format!("{command}\r"))?;
        self.read_until(command, ends_with_prompt)
    }

    fn execute(&mut self, command: &str) -> Result<Response, ShellError> {
        let raw = self.send_raw(command)?;
        Response::parse(command, &raw)
    }

    fn execute_text(&mut self, command: &str) -> Result<String, ShellError> {
        Ok(self.execute(command)?.text())
    }

    fn is_paused(&mut self) -> Result<bool, ShellError> {
        Ok(self.execute_text("status")?.starts_with("Paused"))
    }
}

struct Device {
    version: String,
    is_ultra: bool,
}

impl Device {
    fn identify(shell: &mut Shell) -> Result<Self, ShellError> {
        let version = shell
            .execute_text("version")?
            .replace("\r\n", " ")
            .trim()
            .to_string();
        let is_ultra = version.starts_with(ULTRA_VERSION_PREFIX);
        Ok(Device { version, is_ultra })
    }

    fn lcd_size(&self) -> (usize, usize) {
        if self.is_ultra {
            ULTRA_LCD_SIZE
        } else {
            LCD_SIZE
        }
    }
}

enum Verdict {
    Confirmed(String),
    Contradicted(String),
    Skipped(String),
}

fn verdict(is_confirmed: bool, evidence: String) -> Verdict {
    if is_confirmed {
        Verdict::Confirmed(evidence)
    } else {
        Verdict::Contradicted(evidence)
    }
}

#[derive(PartialEq)]
enum Scope {
    AllModels,
    UltraOnly,
}

type Check = fn(&mut Shell, &Device) -> Result<Verdict, ShellError>;

struct Finding {
    id: &'static str,
    scope: Scope,
    claim: &'static str,
    check: Check,
}

const FINDINGS: &[Finding] = &[
    Finding {
        id: "F01",
        scope: Scope::AllModels,
        claim: "Input is echoed followed by CRLF, every response ends with the prompt 'ch> '.",
        check: check_response_framing,
    },
    Finding {
        id: "F02",
        scope: Scope::AllModels,
        claim: "A command is only executed on CR; LF is discarded.",
        check: check_line_feed_is_ignored,
    },
    Finding {
        id: "F03",
        scope: Scope::AllModels,
        claim: "Command lines longer than 47 characters are silently truncated.",
        check: check_max_line_length,
    },
    Finding {
        id: "F04",
        scope: Scope::AllModels,
        claim: "More than 4 arguments are rejected with 'too many arguments, max 4'.",
        check: check_max_arguments,
    },
    Finding {
        id: "F05",
        scope: Scope::AllModels,
        claim: "An unknown command is answered with '{name}?' and the prompt.",
        check: check_unknown_command,
    },
    Finding {
        id: "F06",
        scope: Scope::AllModels,
        claim: "scanraw sends '{' ('x' LSB MSB)*N '}' directly followed by 'ch> '; the wiki says 'x' MSB LSB.",
        check: check_scanraw_format,
    },
    Finding {
        id: "F07",
        scope: Scope::UltraOnly,
        claim: "The scanraw zero offset is configurable with the undocumented 'zero' command, 174 dBm on the Ultra.",
        check: check_scanraw_zero_level,
    },
    Finding {
        id: "F08",
        scope: Scope::UltraOnly,
        claim: "scan accepts up to 450 points on the Ultra; the wiki says 290.",
        check: check_scan_max_points,
    },
    Finding {
        id: "F09",
        scope: Scope::AllModels,
        claim: "scan outmask 2 prints each level followed by a dummy '0.000000000' column.",
        check: check_scan_level_columns,
    },
    Finding {
        id: "F10",
        scope: Scope::AllModels,
        claim: "scan outmask bit 8 outputs the temp trace (undocumented).",
        check: check_scan_outmask_temp_trace,
    },
    Finding {
        id: "F11",
        scope: Scope::AllModels,
        claim: "scan with a single argument is accepted (repeat count over the current range).",
        check: check_scan_single_argument,
    },
    Finding {
        id: "F12",
        scope: Scope::AllModels,
        claim: "scan leaves the sweep paused.",
        check: check_scan_leaves_sweep_paused,
    },
    Finding {
        id: "F13",
        scope: Scope::UltraOnly,
        claim: "In multi-band mode scan ignores start/stop and leaves a stale frequency table (bogus 'sweep' stop).",
        check: check_scan_multi_band,
    },
    Finding {
        id: "F14",
        scope: Scope::UltraOnly,
        claim: "hop with N points produces N+1 measurements.",
        check: check_hop_point_count,
    },
    Finding {
        id: "F15",
        scope: Scope::UltraOnly,
        claim: "hop with 2 arguments is '{frequency} {outmask}', not start/stop.",
        check: check_hop_two_arguments,
    },
    Finding {
        id: "F16",
        scope: Scope::AllModels,
        claim: "freq only pauses the sweep, it does not change the frequency (set_frequency() is a stub).",
        check: check_freq_does_not_tune,
    },
    Finding {
        id: "F17",
        scope: Scope::UltraOnly,
        claim: "mode is 'mode [low] input|output' on the Ultra; 'high' is rejected.",
        check: check_mode_usage,
    },
    Finding {
        id: "F18",
        scope: Scope::UltraOnly,
        claim: "modulation options are 'off|am|fm|freq|depth|deviation' on the Ultra.",
        check: check_modulation_usage,
    },
    Finding {
        id: "F19",
        scope: Scope::AllModels,
        claim: "calc accepts 'quasi', not 'quasip' as documented.",
        check: check_calc_quasi,
    },
    Finding {
        id: "F20",
        scope: Scope::UltraOnly,
        claim: "spur options are 'off|on|auto' on the Ultra.",
        check: check_spur_usage,
    },
    Finding {
        id: "F21",
        scope: Scope::UltraOnly,
        claim: "output options are 'on|off|normal|mixer' on the Ultra.",
        check: check_output_usage,
    },
    Finding {
        id: "F22",
        scope: Scope::UltraOnly,
        claim: "levelchange range is -90..+90 on the Ultra; the wiki says -70..+70.",
        check: check_levelchange_usage,
    },
    Finding {
        id: "F23",
        scope: Scope::UltraOnly,
        claim: "rbw range is 0.2..850 kHz on the Ultra; the wiki says 3..600.",
        check: check_rbw_usage,
    },
    Finding {
        id: "F24",
        scope: Scope::UltraOnly,
        claim: "if range is around 977 MHz (or 1070 MHz) on the Ultra; the wiki says 433M..435M.",
        check: check_if_usage,
    },
    Finding {
        id: "F25",
        scope: Scope::UltraOnly,
        claim: "leveloffset has no 'high' table on the Ultra and many undocumented tables.",
        check: check_leveloffset_usage,
    },
    Finding {
        id: "F26",
        scope: Scope::UltraOnly,
        claim: "correction tables on the Ultra include ultra/direct/harm/out_* tables.",
        check: check_correction_usage,
    },
    Finding {
        id: "F27",
        scope: Scope::UltraOnly,
        claim: "The Ultra has 8 markers; the wiki says id=1..4.",
        check: check_marker_count,
    },
    Finding {
        id: "F28",
        scope: Scope::AllModels,
        claim: "trace units are 'dBm|dBmV|dBuV|RAW|V|Vpp|W|dBV', operations 'copy|freeze|subtract|view|value'; 'store'/'clear' do not exist.",
        check: check_trace_usage,
    },
    Finding {
        id: "F29",
        scope: Scope::AllModels,
        claim: "selftest usage is 'selftest (1-3) [arg]'; the wiki says 'selftest 0 0..9'.",
        check: check_selftest_usage,
    },
    Finding {
        id: "F30",
        scope: Scope::AllModels,
        claim: "sweep also accepts 'normal|precise|fast|noise|go|abort' (undocumented).",
        check: check_sweep_usage,
    },
    Finding {
        id: "F31",
        scope: Scope::AllModels,
        claim: "capture sends the full LCD (480x320 on the Ultra, not 320x240) at 2 bytes per pixel followed by 'ch> '.",
        check: check_capture_size,
    },
    Finding {
        id: "F32",
        scope: Scope::AllModels,
        claim: "Remote desktop frames ('refresh on') end with 'ch> ', not CRLF as documented.",
        check: check_remote_desktop_frame,
    },
    Finding {
        id: "F33",
        scope: Scope::AllModels,
        claim: "help lists commands that are not documented on the wiki.",
        check: check_undocumented_commands,
    },
    Finding {
        id: "F34",
        scope: Scope::AllModels,
        claim: "The 'attenuate' query prints the usage line, then the attenuation in dB.",
        check: check_attenuate_query,
    },
    Finding {
        id: "F35",
        scope: Scope::AllModels,
        claim: "The 'rbw' query prints the usage line, then the realised RBW with an SI prefix and 'Hz'.",
        check: check_rbw_query,
    },
    Finding {
        id: "F36",
        scope: Scope::AllModels,
        claim: "The 'ext_gain' query prints the usage line, then the external gain with one decimal.",
        check: check_ext_gain_query,
    },
    Finding {
        id: "F37",
        scope: Scope::AllModels,
        claim: "The 'trace' query prints '{n}: {unit} {reflevel} {scale} ' for each visible trace.",
        check: check_trace_query,
    },
    Finding {
        id: "F38",
        scope: Scope::UltraOnly,
        claim: "'ultra', 'spur', 'lna' and 'trigger' have no query form; they reply with usage text only.",
        check: check_settings_without_query,
    },
];

fn ends_with_prompt(received: &[u8]) -> bool {
    received.ends_with(PROMPT)
}

fn escape(bytes: &[u8]) -> String {
    let escaped: String = bytes.escape_ascii().to_string();
    if escaped.len() > EVIDENCE_MAX_LENGTH {
        format!(
            "{}... ({} bytes)",
            &escaped[..EVIDENCE_MAX_LENGTH],
            bytes.len()
        )
    } else {
        escaped
    }
}

fn quoted(text: &str) -> String {
    format!("'{}'", escape(text.as_bytes()))
}

fn check_usage_contains(
    shell: &mut Shell,
    command: &str,
    expected: &str,
) -> Result<Verdict, ShellError> {
    let text = shell.execute_text(command)?;
    Ok(verdict(
        text.contains(expected),
        format!(
            "command: '{command}', expected: '{expected}', response: {}",
            quoted(&text)
        ),
    ))
}

fn check_response_framing(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let raw = shell.send_raw("version")?;
    let is_echoed = raw.starts_with(b"version\r\n");
    Ok(verdict(
        is_echoed && raw.ends_with(PROMPT),
        format!("raw response: '{}'", escape(&raw)),
    ))
}

fn check_line_feed_is_ignored(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    shell.write_raw("version\n")?;
    let after_line_feed = shell.read_for(QUIET_PERIOD)?;
    shell.write_raw("\r")?;
    let after_carriage_return = shell.read_until("version", ends_with_prompt)?;
    let is_ignored = after_line_feed == b"version"
        && String::from_utf8_lossy(&after_carriage_return).contains("tinySA");
    Ok(verdict(
        is_ignored,
        format!(
            "after 'version\\n': '{}', after '\\r': '{}'",
            escape(&after_line_feed),
            escape(&after_carriage_return)
        ),
    ))
}

fn check_max_line_length(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let command = format!("remark {}", "x".repeat(SHELL_MAX_LINE_LENGTH + 12));
    let raw = shell.send_raw(&command)?;
    let accepted_length = raw
        .iter()
        .position(|&byte| byte == b'\r')
        .unwrap_or(raw.len());
    Ok(verdict(
        accepted_length == SHELL_MAX_LINE_LENGTH - 1,
        format!(
            "sent: {} characters, accepted: {accepted_length}",
            command.len()
        ),
    ))
}

fn check_max_arguments(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let arguments: Vec<String> = (0..=SHELL_MAX_ARGUMENTS)
        .map(|index| index.to_string())
        .collect();
    let command = format!("remark {}", arguments.join(" "));
    check_usage_contains(shell, &command, "too many arguments, max 4")
}

fn check_unknown_command(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let text = shell.execute_text("notacommand")?;
    Ok(verdict(
        text == "notacommand?\r\n",
        format!("response: {}", quoted(&text)),
    ))
}

fn query_scanraw_zero_level(shell: &mut Shell) -> Result<Option<f64>, ShellError> {
    let response = shell.execute("zero")?;
    Ok(response.lines().iter().find_map(|line| {
        line.strip_suffix("dBm")
            .and_then(|value| value.parse().ok())
    }))
}

fn decode_scanraw_levels(
    records: &[[u8; 2]],
    zero_level: f64,
    decode: fn([u8; 2]) -> u16,
) -> Vec<f64> {
    records
        .iter()
        .map(|&record| f64::from(decode(record)) / SCANRAW_DBM_SCALE - zero_level)
        .collect()
}

fn check_scanraw_format(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let Some(zero_level) = query_scanraw_zero_level(shell)? else {
        return Ok(Verdict::Skipped(
            "'zero' did not report the scanraw zero level".to_string(),
        ));
    };
    let command = format!("scanraw {SCAN_START_HZ} {SCAN_STOP_HZ} {SCAN_POINTS}");
    shell.write_raw(&format!("{command}\r"))?;
    let raw = shell.read_until(&command, |received| received.ends_with(b"}ch> "))?;
    let body = Response::parse(&command, &raw)?.body;

    let is_bracketed = body.len() >= 2 && body.first() == Some(&b'{') && body.last() == Some(&b'}');
    if !is_bracketed {
        return Ok(Verdict::Contradicted(format!("body: '{}'", escape(&body))));
    }
    let records: Vec<[u8; 2]> = body[1..body.len() - 1]
        .chunks(3)
        .filter(|record| record.len() == 3 && record[0] == b'x')
        .map(|record| [record[1], record[2]])
        .collect();
    let is_framed = body.len() == 2 + 3 * SCAN_POINTS && records.len() == SCAN_POINTS;
    let little_endian = decode_scanraw_levels(&records, zero_level, u16::from_le_bytes);
    let big_endian = decode_scanraw_levels(&records, zero_level, u16::from_be_bytes);
    let is_little_endian_plausible = little_endian
        .iter()
        .all(|level| PLAUSIBLE_DBM.contains(level));
    let is_big_endian_plausible = big_endian.iter().all(|level| PLAUSIBLE_DBM.contains(level));

    Ok(verdict(
        is_framed && is_little_endian_plausible && !is_big_endian_plausible,
        format!(
            "body: '{}', LSB-first dBm: {little_endian:?}, MSB-first dBm: {big_endian:?}",
            escape(&body)
        ),
    ))
}

fn check_scanraw_zero_level(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    check_usage_contains(shell, "zero", ULTRA_SCANRAW_ZERO_LEVEL)
}

fn check_scan_max_points(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let command = format!(
        "scan {SCAN_START_HZ} {SCAN_STOP_HZ} {} 3",
        ULTRA_POINTS_COUNT + 1
    );
    check_usage_contains(
        shell,
        &command,
        &format!("sweep points exceeds range {ULTRA_POINTS_COUNT}"),
    )
}

fn scan_lines(shell: &mut Shell, outmask: u8) -> Result<Vec<String>, ShellError> {
    let command = format!("scan {SCAN_START_HZ} {SCAN_STOP_HZ} {SCAN_POINTS} {outmask}");
    Ok(shell.execute(&command)?.lines())
}

fn check_scan_level_columns(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let lines = scan_lines(shell, 3)?;
    let has_dummy_column = |line: &String| {
        let fields: Vec<&str> = line.split_whitespace().collect();
        fields.len() == 3 && fields[2].parse::<f64>() == Ok(0.0) && line.ends_with(' ')
    };
    Ok(verdict(
        lines.len() == SCAN_POINTS && lines.iter().all(has_dummy_column),
        format!("outmask: 3, lines: {lines:?}"),
    ))
}

fn check_scan_outmask_temp_trace(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let lines = scan_lines(shell, 8)?;
    let is_level_line = |line: &String| line.split_whitespace().count() == 2;
    Ok(verdict(
        lines.len() == SCAN_POINTS && lines.iter().all(is_level_line),
        format!("outmask: 8, lines: {lines:?}"),
    ))
}

fn check_scan_single_argument(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    shell.execute("resume")?;
    let text = shell.execute_text("scan 1")?;
    Ok(verdict(
        text.is_empty(),
        format!("command: 'scan 1', response: {}", quoted(&text)),
    ))
}

fn check_scan_leaves_sweep_paused(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    shell.execute("resume")?;
    let was_paused = shell.is_paused()?;
    shell.execute(&format!(
        "scan {SCAN_START_HZ} {SCAN_STOP_HZ} {SCAN_POINTS}"
    ))?;
    let is_paused = shell.is_paused()?;
    Ok(verdict(
        !was_paused && is_paused,
        format!("paused before scan: {was_paused}, paused after scan: {is_paused}"),
    ))
}

fn requested_scan_frequencies() -> Vec<u64> {
    let step = (SCAN_STOP_HZ - SCAN_START_HZ) / (SCAN_POINTS as u64 - 1);
    (0..SCAN_POINTS as u64)
        .map(|index| SCAN_START_HZ + index * step)
        .collect()
}

fn parse_scan_frequencies(lines: &[String]) -> Vec<u64> {
    lines
        .iter()
        .filter_map(|line| {
            line.split_whitespace()
                .next()
                .and_then(|field| field.parse().ok())
        })
        .collect()
}

struct StaleFrequencyTable {
    sweep_after_scan: String,
    sweep_after_resume: String,
    rescan_duration_stale: Duration,
    rescan_duration_after_resume: Duration,
}

fn observe_stale_frequency_table(shell: &mut Shell) -> Result<StaleFrequencyTable, ShellError> {
    let sweep_after_scan = shell.execute_text("sweep")?;
    let rescan_duration_stale = measure_rescan_duration(shell)?;
    shell.execute("resume")?;
    let sweep_after_resume = shell.execute_text("sweep")?;
    let rescan_duration_after_resume = measure_rescan_duration(shell)?;
    shell.execute("resume")?;
    Ok(StaleFrequencyTable {
        sweep_after_scan,
        sweep_after_resume,
        rescan_duration_stale,
        rescan_duration_after_resume,
    })
}

fn measure_rescan_duration(shell: &mut Shell) -> Result<Duration, ShellError> {
    let started = Instant::now();
    shell.execute("scan 1")?;
    Ok(started.elapsed())
}

fn check_scan_multi_band(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    shell.execute("resume")?;
    let sweep_before = shell.execute_text("sweep")?;
    let frequencies = parse_scan_frequencies(&scan_lines(shell, 1)?);
    let requested = requested_scan_frequencies();
    if frequencies == requested {
        shell.execute("resume")?;
        return Ok(Verdict::Skipped(
            "scan returned the requested frequencies, so the device is not in multi-band mode; \
             enable FREQUENCY -> MULTI BAND on the device to reproduce"
                .to_string(),
        ));
    }
    let stale = observe_stale_frequency_table(shell)?;
    Ok(verdict(
        stale.sweep_after_scan != sweep_before && stale.sweep_after_resume == sweep_before,
        format!(
            "requested: {requested:?}, scanned: {frequencies:?}, 'sweep' before scan: {}, \
             after scan: {}, after resume: {}, 'scan 1' duration with stale table: {:.1}s, \
             after resume: {:.1}s",
            quoted(&sweep_before),
            quoted(&stale.sweep_after_scan),
            quoted(&stale.sweep_after_resume),
            stale.rescan_duration_stale.as_secs_f64(),
            stale.rescan_duration_after_resume.as_secs_f64()
        ),
    ))
}

fn check_hop_point_count(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let points = SCAN_POINTS - 1;
    let lines = shell
        .execute(&format!("hop {SCAN_START_HZ} {SCAN_STOP_HZ} {points} 3"))?
        .lines();
    Ok(verdict(
        lines.len() == points + 1,
        format!(
            "requested points: {points}, measurements: {}, lines: {lines:?}",
            lines.len()
        ),
    ))
}

fn check_hop_two_arguments(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let lines = shell.execute(&format!("hop {SCAN_START_HZ} 2"))?.lines();
    let is_single_level = lines.len() == 1
        && lines[0].split_whitespace().count() == 1
        && lines[0].trim().parse::<f64>().is_ok();
    Ok(verdict(
        is_single_level,
        format!("command: 'hop {SCAN_START_HZ} 2', lines: {lines:?}"),
    ))
}

fn check_freq_does_not_tune(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    shell.execute("resume")?;
    let sweep_before = shell.execute_text("sweep")?;
    let frequencies_before = shell.execute_text("frequencies")?;
    shell.execute(&format!("freq {FREQ_COMMAND_TARGET_HZ}"))?;
    let sweep_after = shell.execute_text("sweep")?;
    let frequencies_after = shell.execute_text("frequencies")?;
    let is_paused = shell.is_paused()?;
    shell.execute("resume")?;

    let is_frequency_unchanged = sweep_after == sweep_before
        && frequencies_after == frequencies_before
        && !frequencies_after.contains(&FREQ_COMMAND_TARGET_HZ.to_string());
    Ok(verdict(
        is_frequency_unchanged && is_paused,
        format!(
            "'sweep' before: {}, after: {}, frequency table unchanged: {}, paused: {is_paused}",
            quoted(&sweep_before),
            quoted(&sweep_after),
            frequencies_after == frequencies_before
        ),
    ))
}

fn check_mode_usage(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    check_usage_contains(shell, "mode high input", "usage: mode [low] input|output")
}

fn check_modulation_usage(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    check_usage_contains(shell, "modulation", "off|am|fm|freq|depth|deviation")
}

fn check_calc_quasi(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let text = shell.execute_text("calc quasip")?;
    let is_rejected = text.starts_with("usage:");
    let lists_quasi = text.contains("|quasi|") || text.contains("|quasi\r");
    Ok(verdict(
        is_rejected && lists_quasi,
        format!("command: 'calc quasip', response: {}", quoted(&text)),
    ))
}

fn check_spur_usage(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    check_usage_contains(shell, "spur", "spur off|on|auto")
}

fn check_output_usage(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    check_usage_contains(shell, "output", "output on|off|normal|mixer")
}

fn check_levelchange_usage(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    check_usage_contains(shell, "levelchange", "-90..+90")
}

fn check_rbw_usage(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    check_usage_contains(shell, "rbw", "rbw 0.2..850|auto")
}

fn check_if_usage(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let text = shell.execute_text("if")?;
    let is_ultra_range = text.contains("975M..979M") || text.contains("1067M..1073M");
    Ok(verdict(
        is_ultra_range && !text.contains("433M"),
        format!("command: 'if', response: {}", quoted(&text)),
    ))
}

fn check_leveloffset_usage(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let text = shell.execute_text("leveloffset ?")?;
    let tables: Vec<&str> = text
        .split(['[', ']'])
        .nth(1)
        .map(|list| list.split('|').collect())
        .unwrap_or_default();
    let has_ultra_tables = tables.contains(&"ultra") && tables.contains(&"adf");
    Ok(verdict(
        has_ultra_tables && !tables.contains(&"high"),
        format!("tables: {tables:?}"),
    ))
}

fn check_correction_usage(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    check_usage_contains(
        shell,
        "correction",
        "low|lna|ultra|ultra_lna|direct|direct_lna|harm|harm_lna|out|out_direct|out_adf|out_ultra|off|on",
    )
}

fn check_marker_count(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let enabled_markers = shell.execute("marker")?.lines();
    let last_marker = ULTRA_MARKER_COUNT.to_string();
    let is_last_marker_enabled = enabled_markers
        .iter()
        .any(|line| line.split_whitespace().next() == Some(last_marker.as_str()));
    let state_preserving_action = if is_last_marker_enabled { "on" } else { "off" };

    let last_marker_command = format!("marker {last_marker} {state_preserving_action}");
    let last_marker_text = shell.execute_text(&last_marker_command)?;
    let beyond_last_command = format!("marker {} off", ULTRA_MARKER_COUNT + 1);
    let beyond_last_text = shell.execute_text(&beyond_last_command)?;
    Ok(verdict(
        last_marker_text.is_empty() && beyond_last_text.starts_with("marker [n]"),
        format!(
            "'{last_marker_command}': {}, '{beyond_last_command}': {}",
            quoted(&last_marker_text),
            quoted(&beyond_last_text)
        ),
    ))
}

fn check_trace_usage(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let text = shell.execute_text("trace ?")?;
    let lists_units = text.contains("dBm|dBmV|dBuV|RAW|V|Vpp|W|dBV");
    let lists_operations = text.contains("copy|freeze|subtract|view|value");
    let lists_wiki_operations = text.contains("store") || text.contains("clear");
    Ok(verdict(
        lists_units && lists_operations && !lists_wiki_operations,
        format!("command: 'trace ?', response: {}", quoted(&text)),
    ))
}

fn check_selftest_usage(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    check_usage_contains(shell, "selftest ?", "selftest (1-3) [arg]")
}

fn check_sweep_usage(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    check_usage_contains(shell, "sweep ?", "normal|precise|fast|noise|go|abort")
}

fn check_capture_size(shell: &mut Shell, device: &Device) -> Result<Verdict, ShellError> {
    let (width, height) = device.lcd_size();
    let echo = b"capture\r\n";
    let expected_length = echo.len() + width * height * BYTES_PER_PIXEL + PROMPT.len();
    shell.write_raw("capture\r")?;
    let raw = shell.read_until("capture", |received| received.len() >= expected_length)?;
    let trailing = shell.read_until_quiet()?;
    let is_exact = raw.len() == expected_length && trailing.is_empty() && raw.ends_with(PROMPT);
    Ok(verdict(
        is_exact,
        format!(
            "expected: {width}x{height}x{BYTES_PER_PIXEL} bytes + echo + prompt = {expected_length}, \
             received: {}, ends with prompt: {}",
            raw.len() + trailing.len(),
            raw.ends_with(PROMPT)
        ),
    ))
}

struct RemoteDesktopFrame {
    name: String,
    width: usize,
    height: usize,
    terminator: Vec<u8>,
}

fn read_i16_le(bytes: &[u8], offset: usize) -> Option<usize> {
    let value = i16::from_le_bytes([*bytes.get(offset)?, *bytes.get(offset + 1)?]);
    usize::try_from(value).ok()
}

fn find_remote_desktop_frame(stream: &[u8]) -> Option<RemoteDesktopFrame> {
    const HEADER_LENGTH: usize = 6 + 4 * 2;
    let start = stream
        .windows(6)
        .position(|window| window == b"bulk\r\n" || window == b"fill\r\n")?;
    let name = String::from_utf8_lossy(&stream[start..start + 4]).into_owned();
    let width = read_i16_le(stream, start + 10)?;
    let height = read_i16_le(stream, start + 12)?;
    let payload_length = if name == "bulk" {
        width * height * BYTES_PER_PIXEL
    } else {
        BYTES_PER_PIXEL
    };
    let terminator_start = start + HEADER_LENGTH + payload_length;
    let terminator = stream
        .get(terminator_start..terminator_start + PROMPT.len())?
        .to_vec();
    Some(RemoteDesktopFrame {
        name,
        width,
        height,
        terminator,
    })
}

fn check_remote_desktop_frame(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    shell.execute("resume")?;
    shell.execute("refresh on")?;
    // Refresh must be turned off again even if reading the stream fails.
    let stream = shell.read_for(REMOTE_DESKTOP_CAPTURE_PERIOD);
    shell.write_raw("refresh off\r")?;
    shell.read_until_quiet()?;
    shell.synchronize()?;

    let Some(frame) = find_remote_desktop_frame(&stream?) else {
        return Ok(Verdict::Skipped(
            "no complete 'bulk' or 'fill' frame received while the screen was refreshing"
                .to_string(),
        ));
    };
    Ok(verdict(
        frame.terminator == PROMPT,
        format!(
            "frame: '{}' {}x{}, bytes after payload: '{}'",
            frame.name,
            frame.width,
            frame.height,
            escape(&frame.terminator)
        ),
    ))
}

/// Parses the firmware's `%F` output: a number, an optional SI prefix, then `unit`.
fn parse_si_value(text: &str, unit: &str) -> Option<f64> {
    let number = text.trim().strip_suffix(unit)?;
    let multipliers = [
        ('k', 1e3),
        ('M', 1e6),
        ('G', 1e9),
        ('m', 1e-3),
        ('\u{1d}', 1e-6),
        ('n', 1e-9),
        ('p', 1e-12),
    ];
    let (digits, multiplier) = multipliers
        .iter()
        .find_map(|&(prefix, multiplier)| {
            number
                .strip_suffix(prefix)
                .map(|digits| (digits, multiplier))
        })
        .unwrap_or((number, 1.0));
    digits.parse::<f64>().ok().map(|value| value * multiplier)
}

/// Splits a `usage:` query reply into its usage line and the reported value line.
fn usage_and_value(response: &Response) -> Option<(String, String)> {
    match response.lines().as_slice() {
        [usage, value] if usage.starts_with("usage:") => Some((usage.clone(), value.clone())),
        _ => None,
    }
}

fn check_query_reports_value(
    shell: &mut Shell,
    command: &str,
    is_value: impl Fn(&str) -> bool,
) -> Result<Verdict, ShellError> {
    let response = shell.execute(command)?;
    let is_confirmed = usage_and_value(&response).is_some_and(|(_, value)| is_value(&value));
    Ok(verdict(
        is_confirmed,
        format!("command: '{command}', response: {}", quoted(&response.text())),
    ))
}

fn check_attenuate_query(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    check_query_reports_value(shell, "attenuate", |value| {
        parse_si_value(value, "").is_some()
    })
}

fn check_rbw_query(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    check_query_reports_value(shell, "rbw", |value| {
        parse_si_value(value, "Hz").is_some()
    })
}

fn check_ext_gain_query(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    check_query_reports_value(shell, "ext_gain", |value| {
        let has_one_decimal = value
            .split_once('.')
            .is_some_and(|(_, decimals)| decimals.len() == 1);
        has_one_decimal && value.parse::<f64>().is_ok()
    })
}

fn is_trace_status_line(line: &str) -> bool {
    const UNITS: &[&str] = &["dBm", "dBmV", "dBuV", "RAW", "V", "Vpp", "W", "dBV"];
    let fields: Vec<&str> = line.split_whitespace().collect();
    let [number, unit, reference_level, scale] = fields.as_slice() else {
        return false;
    };
    let is_trace_number = number
        .strip_suffix(':')
        .and_then(|digits| digits.parse::<usize>().ok())
        .is_some_and(|trace| (1..=4).contains(&trace));
    is_trace_number
        && UNITS.contains(unit)
        && reference_level.parse::<f64>().is_ok()
        && scale.parse::<f64>().is_ok()
        && line.ends_with(' ')
}

fn check_trace_query(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let response = shell.execute("trace")?;
    let lines = response.lines();
    let evidence = format!("command: 'trace', response: {}", quoted(&response.text()));
    if lines.is_empty() {
        return Ok(Verdict::Skipped(format!("no trace is visible, {evidence}")));
    }
    Ok(verdict(
        lines.iter().all(|line| is_trace_status_line(line)),
        evidence,
    ))
}

fn check_settings_without_query(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    const USAGE_ONLY_REPLIES: &[(&str, &str)] = &[
        ("ultra", "usage: ultra off|on|auto|start|harm {freq}\r\n"),
        ("spur", "usage: spur off|on|auto\r\n"),
        ("lna", "usage: lna off|on\r\n"),
        ("trigger", "trigger {value}\r\ntrigger {auto|normal|single}\r\n"),
    ];
    let mut mismatches = Vec::new();
    for &(command, expected) in USAGE_ONLY_REPLIES {
        let text = shell.execute_text(command)?;
        if text != expected {
            mismatches.push(format!("command: '{command}', response: {}", quoted(&text)));
        }
    }
    Ok(verdict(
        mismatches.is_empty(),
        format!("mismatches: {mismatches:?}"),
    ))
}

fn check_undocumented_commands(shell: &mut Shell, _: &Device) -> Result<Verdict, ShellError> {
    let text = shell.execute_text("help")?;
    let undocumented: Vec<&str> = text
        .lines()
        .filter_map(|line| line.split_once(':').map(|(_, commands)| commands))
        .flat_map(str::split_whitespace)
        .filter(|command| !WIKI_COMMANDS.contains(command))
        .collect();
    Ok(verdict(
        !undocumented.is_empty(),
        format!("undocumented: {undocumented:?}"),
    ))
}

#[derive(Default)]
struct Summary {
    confirmed: usize,
    contradicted: usize,
    skipped: usize,
    errors: usize,
}

impl Summary {
    fn is_success(&self) -> bool {
        self.contradicted == 0 && self.errors == 0
    }
}

fn report(finding: &Finding, label: &str, detail: &str) {
    println!("[{label:<12}] {}: {}", finding.id, finding.claim);
    println!("               {detail}");
}

fn run_finding(shell: &mut Shell, device: &Device, finding: &Finding, summary: &mut Summary) {
    if finding.scope == Scope::UltraOnly && !device.is_ultra {
        summary.skipped += 1;
        report(
            finding,
            "SKIPPED",
            "reason: applies to the tinySA Ultra only",
        );
        return;
    }
    match (finding.check)(shell, device) {
        Ok(Verdict::Confirmed(evidence)) => {
            summary.confirmed += 1;
            report(finding, "CONFIRMED", &format!("evidence: {evidence}"));
        }
        Ok(Verdict::Contradicted(evidence)) => {
            summary.contradicted += 1;
            report(finding, "CONTRADICTED", &format!("evidence: {evidence}"));
        }
        Ok(Verdict::Skipped(reason)) => {
            summary.skipped += 1;
            report(finding, "SKIPPED", &format!("reason: {reason}"));
        }
        Err(error) => {
            summary.errors += 1;
            report(finding, "ERROR", &error.to_string());
            if let Err(error) = shell.synchronize() {
                eprintln!("Unable to resynchronize with the shell. error: '{error}'");
            }
        }
    }
}

fn restore_sweep_state(shell: &mut Shell, was_paused: bool) -> Result<(), ShellError> {
    shell.execute("resume")?;
    if was_paused {
        shell.execute("pause")?;
    }
    Ok(())
}

fn run(port_name: &str) -> Result<Summary, ShellError> {
    let mut shell = Shell::open(port_name)?;
    let device = Device::identify(&mut shell)?;
    let was_paused = shell.is_paused()?;
    println!(
        "port: '{port_name}', version: '{}', ultra: {}",
        device.version, device.is_ultra
    );

    let mut summary = Summary::default();
    for finding in FINDINGS {
        run_finding(&mut shell, &device, finding, &mut summary);
    }
    restore_sweep_state(&mut shell, was_paused)?;
    Ok(summary)
}

fn main() -> ExitCode {
    let Some(port_name) = std::env::args().nth(1) else {
        eprintln!("usage: cli_verify.rs <serial-port>   e.g. COM5 or /dev/ttyACM0");
        return ExitCode::FAILURE;
    };
    match run(&port_name) {
        Ok(summary) => {
            println!(
                "summary: confirmed: {}, contradicted: {}, skipped: {}, errors: {}",
                summary.confirmed, summary.contradicted, summary.skipped, summary.errors
            );
            if summary.is_success() {
                ExitCode::SUCCESS
            } else {
                ExitCode::FAILURE
            }
        }
        Err(error) => {
            eprintln!("Verification aborted. port: '{port_name}', error: '{error}'");
            ExitCode::FAILURE
        }
    }
}
