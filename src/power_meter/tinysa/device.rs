//! The command sequences for using a tinySA Ultra as a power meter, as described in
//! `assets/tinysa/README.md`, "Command sequence for power level monitoring".

use super::shell::Shell;
use super::TinySaError;
use anyhow::Result;
use std::io;
use std::time::Duration;

const ULTRA_FIRMWARE_PREFIX: &str = "tinySA4_";
const SETUP_COMMAND_TIMEOUT: Duration = Duration::from_secs(2);
const SCAN_COMMAND_TIMEOUT: Duration = Duration::from_millis(500);

/// A zero-span sweep: every point measures the same frequency, and the reading is the
/// highest of them, so a pulse of the VTX's output is not missed between points.
pub(super) const SCAN_POINTS: usize = 25;

/// MEASURE → OFF, by 1-based menu position (`cmd_menu` in `main.c`). There is no dedicated
/// command to leave a measurement mode. A position of 0 is silently ignored by the firmware
/// (`current_menu_item` rejects negative indexes), so `menu 8 0` does not do this.
const DISABLE_MEASUREMENT_MODE: &str = "menu 8 1";

/// `ultra on` must precede any measurement above ~900 MHz and is not stored in presets.
/// `rbw 850` is the widest filter, so the whole of the VTX's carrier is measured.
/// `spur off` and `repeat 1` shorten the scan.
/// `trace dBm` because `data 2` reports values in the current trace unit.
/// `trace reflevel 30` stops the on-screen trace jumping around with automatic scaling.
const MEASUREMENT_SETUP: &[&str] = &[
    "ultra on",
    "attenuate 30",
    "rbw 850",
    "spur off",
    "repeat 1",
    "trace dBm",
    "trace reflevel 30",
    "trace 1 view on",
    "trace 2 view off",
    "trace 3 view off",
    "trace 4 view off",
];

pub(super) struct Device {
    shell: Shell,
}

impl Device {
    pub(super) fn open(path: &str, external_attenuation_db: f32, center_mhz: u32) -> Result<Self> {
        let mut device = Self {
            shell: Shell::open(path)?,
        };
        device.verify_ultra()?;
        device.execute(DISABLE_MEASUREMENT_MODE)?;
        for command in MEASUREMENT_SETUP {
            device.execute(command)?;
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
        self.execute(&format!("ext_gain {external_gain_db:.2}"))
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
