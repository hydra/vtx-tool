//! The command sequences for using a tinySA Ultra as a power meter, as described in
//! `assets/tinysa/README.md`, "Command sequence for power level monitoring".

use super::readback::Readback;
use super::shell::Shell;
use super::TinySaError;
use anyhow::Result;
use std::io;
use std::thread;
use std::time::Duration;

const ULTRA_FIRMWARE_PREFIX: &str = "tinySA4_";
const SETUP_COMMAND_TIMEOUT: Duration = Duration::from_secs(2);
const SCAN_COMMAND_TIMEOUT: Duration = Duration::from_millis(500);

/// A 25-point sweep takes ~6 ms and a screen redraw ~120 ms. A `pause` that arrives before
/// a sweep has completed only skips this redraw; the screen catches up on the next one.
const SWEEP_AND_REDRAW_TIME: Duration = Duration::from_millis(200);

/// A zero-span sweep: every point measures the same frequency, and the reading is the
/// highest of them, so a pulse of the VTX's output is not missed between points.
pub(super) const SCAN_POINTS: usize = 25;

/// The tinySA keeps its state across a USB replug, including settings this driver cannot
/// read back (trace averaging, trigger, LNA, AGC, VBW, ...), so every connection starts by
/// resetting them. `menu 8 8 4` (MEASURE → MORE → CHANNEL POWER) is the only way to reach
/// the firmware's `reset_settings()` that does not overwrite the startup preset; it resets
/// within the current mode, hence `mode low input` first. `menu 8 1` (MEASURE → OFF) then
/// leaves Channel Power mode; `menu 8 0` would be silently ignored by the firmware.
/// See `assets/tinysa/README.md`, "Resetting to a known state".
const RESET_TO_DEFAULTS: &[&str] = &["mode low input", "menu 8 8 4", "menu 8 1"];

struct Setting {
    command: &'static str,
    readback: Option<Readback>,
}

impl Setting {
    const fn confirmed_by(command: &'static str, readback: Readback) -> Self {
        Self {
            command,
            readback: Some(readback),
        }
    }

    /// For settings the tinySA cannot report; `RESET_TO_DEFAULTS` is what guards them.
    const fn unconfirmed(command: &'static str) -> Self {
        Self {
            command,
            readback: None,
        }
    }
}

const fn trace_visibility(command: &'static str, trace: u8, is_visible: bool) -> Setting {
    Setting::confirmed_by(command, Readback::TraceVisible { trace, is_visible })
}

/// `ultra on` must precede any measurement above ~900 MHz and is not reset by
/// `RESET_TO_DEFAULTS`. It cannot be queried, but `tune` detects it being off.
/// `rbw 850` is the widest filter, so the whole of the VTX's carrier is measured.
/// `spur off` and `repeat 1` shorten the scan.
/// The traces are shown before the unit and reference level are set because the `trace`
/// query only reports those for visible traces.
/// `trace dBm` because `data 2` reports values in the current trace unit.
/// `trace reflevel 30` stops the on-screen trace jumping around with automatic scaling.
const MEASUREMENT_SETUP: &[Setting] = &[
    Setting::unconfirmed("ultra on"),
    Setting::confirmed_by("attenuate 30", Readback::AttenuationDb(30.0)),
    Setting::confirmed_by("rbw 850", Readback::ResolutionBandwidthHz(850_000.0)),
    Setting::unconfirmed("spur off"),
    Setting::unconfirmed("repeat 1"),
    trace_visibility("trace 1 view on", 1, true),
    trace_visibility("trace 2 view off", 2, false),
    trace_visibility("trace 3 view off", 3, false),
    trace_visibility("trace 4 view off", 4, false),
    Setting::confirmed_by("trace dBm", Readback::TraceUnit("dBm")),
    Setting::confirmed_by("trace reflevel 30", Readback::TraceReferenceLevelDb(30.0)),
];

enum ReadbackOutcome {
    Matches,
    Differs { reply: String },
}

pub(super) struct Device {
    shell: Shell,
}

impl Device {
    pub(super) fn open(path: &str, external_attenuation_db: f32, center_mhz: u32) -> Result<Self> {
        let mut device = Self {
            shell: Shell::open(path)?,
        };
        device.verify_ultra()?;
        for command in RESET_TO_DEFAULTS {
            device.execute(command)?;
        }
        for setting in MEASUREMENT_SETUP {
            device.apply(setting.command, setting.readback)?;
        }
        device.set_external_attenuation_db(external_attenuation_db)?;
        device.tune(center_mhz)?;
        Ok(device)
    }

    /// The tinySA compensates for external gain itself, in every reading it reports and on
    /// its screen, so an external attenuator is entered as a negative external gain.
    pub(super) fn set_external_attenuation_db(
        &mut self,
        external_attenuation_db: f32,
    ) -> Result<()> {
        let external_gain_db = 0.0 - external_attenuation_db;
        self.apply(
            &format!("ext_gain {external_gain_db:.2}"),
            Some(Readback::ExternalGainDb(external_gain_db)),
        )
    }

    /// The sweep is verified because multi-band mode and ULTRA being off both ignore or
    /// clamp the requested frequency without reporting an error.
    pub(super) fn tune(&mut self, center_mhz: u32) -> Result<()> {
        let center_hz = u64::from(center_mhz) * 1_000_000;
        self.execute(&format!("sweep {center_hz} {center_hz} {SCAN_POINTS}"))?;
        self.shell.execute("scan", SCAN_COMMAND_TIMEOUT)?;
        let frequencies = self.read_frequencies()?;
        if !is_zero_span_at(&frequencies, center_hz) {
            return Err(TinySaError::SweepMismatch {
                requested_hz: center_hz,
                frequencies,
            }
            .into());
        }
        Ok(())
    }

    /// The firmware only redraws the trace after a sweep of its own has completed, which a
    /// `scan` never counts as. Resuming lets it run and draw such a sweep. The `pause` then
    /// aborts the sweep in progress, so the last sweep counts as incomplete again; otherwise
    /// every later `scan` would also be redrawn, halving the scan rate. `waitscan 1` is not
    /// used because it leaves the last sweep complete. See `assets/tinysa/README.md`,
    /// "The screen only follows `scan` after a completed sweep".
    pub(super) fn redraw_screen(&mut self) -> Result<()> {
        self.execute("resume")?;
        thread::sleep(SWEEP_AND_REDRAW_TIME);
        self.execute("pause")
    }

    pub(super) fn read_peak_dbm(&mut self) -> Result<f32> {
        self.shell.execute("scan", SCAN_COMMAND_TIMEOUT)?;
        let command = "data 2";
        let reply = self.shell.execute(command, SCAN_COMMAND_TIMEOUT)?;
        match peak_level_dbm(&reply) {
            Some(peak_dbm) => Ok(peak_dbm),
            None => Err(unexpected_reply(
                command,
                reply,
                "one dBm value per scan point",
            )),
        }
    }

    /// `scan` leaves the sweep paused; resuming keeps the device's screen live.
    pub(super) fn resume(&mut self) -> io::Result<()> {
        self.shell.send("resume")
    }

    fn verify_ultra(&mut self) -> Result<()> {
        let version = self.shell.execute("version", SETUP_COMMAND_TIMEOUT)?;
        if !version.starts_with(ULTRA_FIRMWARE_PREFIX) {
            return Err(TinySaError::NotATinySaUltra {
                version: version.trim().to_string(),
            }
            .into());
        }
        Ok(())
    }

    fn read_frequencies(&mut self) -> Result<Vec<u64>> {
        let command = "frequencies";
        let reply = self.shell.execute(command, SETUP_COMMAND_TIMEOUT)?;
        let frequencies = reply
            .lines()
            .map(|line| line.trim().parse::<u64>().ok())
            .collect::<Option<Vec<_>>>();
        frequencies.ok_or_else(|| unexpected_reply(command, reply, "one frequency in Hz per line"))
    }

    /// A setting that does not read back as expected is sent once more, in case the first
    /// one was lost, before giving up.
    fn apply(&mut self, command: &str, readback: Option<Readback>) -> Result<()> {
        self.execute(command)?;
        let Some(readback) = readback else {
            return Ok(());
        };
        if let ReadbackOutcome::Matches = self.read_back(readback)? {
            return Ok(());
        }
        log::warn!(target: "meter", "tinySA setting did not read back as expected, sending it again. command: '{command}', expected: '{readback}'");
        self.execute(command)?;
        match self.read_back(readback)? {
            ReadbackOutcome::Matches => Ok(()),
            ReadbackOutcome::Differs { reply } => Err(TinySaError::SettingNotApplied {
                command: command.to_string(),
                query: readback.query(),
                expected: readback.to_string(),
                reply,
            }
            .into()),
        }
    }

    fn read_back(&mut self, readback: Readback) -> Result<ReadbackOutcome> {
        let query = readback.query();
        let reply = self.shell.query(query, SETUP_COMMAND_TIMEOUT)?;
        match readback.is_satisfied_by(&reply) {
            Some(true) => Ok(ReadbackOutcome::Matches),
            Some(false) => Ok(ReadbackOutcome::Differs { reply }),
            None => Err(unexpected_reply(
                query,
                reply,
                "the documented query reply format",
            )),
        }
    }

    fn execute(&mut self, command: &str) -> Result<()> {
        self.shell
            .execute(command, SETUP_COMMAND_TIMEOUT)
            .map(|_| ())
    }
}

fn is_zero_span_at(frequencies: &[u64], center_hz: u64) -> bool {
    frequencies.len() == SCAN_POINTS && frequencies.iter().all(|&hz| hz == center_hz)
}

fn peak_level_dbm(reply: &str) -> Option<f32> {
    let levels = reply
        .lines()
        .map(|line| line.trim().parse::<f32>().ok())
        .collect::<Option<Vec<_>>>()?;
    if levels.len() != SCAN_POINTS {
        return None;
    }
    levels.into_iter().reduce(f32::max)
}

fn unexpected_reply(command: &str, reply: String, expected: &'static str) -> anyhow::Error {
    TinySaError::UnexpectedReply {
        command: command.to_string(),
        reply,
        expected,
    }
    .into()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn data_reply(levels: &[f32]) -> String {
        levels
            .iter()
            .map(|level| format!("{level:e}\r\n"))
            .collect()
    }

    #[test]
    fn peak_level_is_the_highest_of_all_scan_points() {
        let mut levels = vec![-20.0; SCAN_POINTS];
        levels[7] = 14.97;
        assert_eq!(peak_level_dbm(&data_reply(&levels)), Some(14.97));
    }

    #[test]
    fn peak_level_rejects_a_partial_scan() {
        let levels = vec![-20.0; SCAN_POINTS - 1];
        assert_eq!(peak_level_dbm(&data_reply(&levels)), None);
    }

    #[test]
    fn zero_span_requires_every_point_at_the_requested_frequency() {
        let center_hz = 5_800_000_000;
        let mut frequencies = vec![center_hz; SCAN_POINTS];
        assert!(is_zero_span_at(&frequencies, center_hz));
        frequencies[3] = 900_000_000;
        assert!(!is_zero_span_at(&frequencies, center_hz));
        assert!(!is_zero_span_at(&frequencies[1..], center_hz));
    }
}
