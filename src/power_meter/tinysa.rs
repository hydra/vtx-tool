//! tinySA Ultra used as a power meter: zero-span scans of 25 points at the VTX frequency,
//! reporting a moving average of the peak of each scan.
//!
//! `Shell` handles the command/prompt exchange on the serial port and checks that each reply
//! echoes the command it answers. `Device` runs the command sequences: every connection resets
//! the tinySA to its defaults, because it keeps its state across a USB replug, and every
//! setting that can be queried is read back after it is sent (`readback`). `Sampler` moves the `Device` onto its own `tinysa-sampler` thread, which
//! runs `scan` + `data 2` every 20 ms (20-40 Hz in practice) and keeps the last 2 s of peaks.
//! The sweep stays paused so every sample is one complete, fresh scan; the README section
//! "Why the application controls the scans" explains why.
//!
//! `TinySa` is called from the worker thread. Reads average the last 10 samples no older than
//! 1 s and never touch the serial port, so they don't hold up the VTX. Retunes and attenuation
//! changes go to the sampler thread over a channel, are carried out between scans and
//! acknowledged, and discard the samples taken before them.
//!
//! Timeouts are retried. Any other I/O error stops the sampler and is then returned by every
//! call, so the worker reconnects. Dropping `TinySa` stops the thread, which resumes the sweep
//! so the tinySA's screen is live again.
//!
//! The protocol is documented, with firmware references, in `assets/tinysa/README.md`.

mod device;
mod readback;
mod sampler;
mod shell;

use anyhow::Result;
use device::Device;
use sampler::{Request, Sampler, SCAN_INTERVAL};
use std::fmt;
use std::io;
use std::thread;
use std::time::{Duration, Instant};

const DEFAULT_CENTER_MHZ: u32 = 5800;

/// The moving average spans this many scans. Scans that wait for a screen redraw take
/// ~120 ms, so the achieved rate is 20-40 Hz rather than 50 Hz; a count keeps the
/// averaging consistent regardless.
const AVERAGING_SAMPLES: usize = 10;

/// Samples older than this are not used, so a stalled sampler cannot report stale power.
const MAX_SAMPLE_AGE: Duration = Duration::from_secs(1);

/// Covers the slow first scan after a settings change plus a screen redraw, so neither
/// reports the link as down.
const CONTACT_WINDOW: Duration = Duration::from_millis(500);

#[derive(Debug)]
pub enum TinySaError {
    NotATinySaUltra {
        version: String,
    },
    CommandRejected {
        command: String,
        reply: String,
    },
    UnexpectedReply {
        command: String,
        reply: String,
        expected: &'static str,
    },
    SweepMismatch {
        requested_hz: u64,
        frequencies: Vec<u64>,
    },
    SettingNotApplied {
        command: String,
        query: &'static str,
        expected: String,
        reply: String,
    },
    ReplyOutOfSync {
        command: String,
        received: String,
    },
    CommandTooLong {
        command: String,
        max_length: usize,
    },
}

impl fmt::Display for TinySaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            TinySaError::NotATinySaUltra { version } => {
                write!(f, "Device is not a tinySA Ultra. version: '{version}'")
            }
            TinySaError::CommandRejected { command, reply } => write!(
                f,
                "tinySA rejected command. command: '{command}', reply: '{reply}'"
            ),
            TinySaError::UnexpectedReply {
                command,
                reply,
                expected,
            } => write!(
                f,
                "tinySA reply could not be parsed. command: '{command}', reply: '{reply}', expected: '{expected}'"
            ),
            TinySaError::SweepMismatch {
                requested_hz,
                frequencies,
            } => write!(
                f,
                "tinySA is not scanning the requested frequency, multi-band mode may be on or the frequency may be out of range. requested_hz: '{requested_hz}', points: '{}', first_hz: '{}', last_hz: '{}'",
                frequencies.len(),
                frequencies.first().copied().unwrap_or_default(),
                frequencies.last().copied().unwrap_or_default(),
            ),
            TinySaError::SettingNotApplied {
                command,
                query,
                expected,
                reply,
            } => write!(
                f,
                "tinySA setting did not take effect. command: '{command}', query: '{query}', expected: '{expected}', reply: '{}'",
                reply.escape_debug()
            ),
            TinySaError::ReplyOutOfSync { command, received } => write!(
                f,
                "tinySA reply did not echo the command. command: '{command}', received: '{}'",
                received.escape_debug()
            ),
            TinySaError::CommandTooLong {
                command,
                max_length,
            } => write!(
                f,
                "tinySA command is longer than the device accepts. command: '{command}', max_length: '{max_length}'"
            ),
        }
    }
}

impl std::error::Error for TinySaError {}

pub struct TinySa {
    sampler: Sampler,
}

impl TinySa {
    pub fn open(path: &str, external_attenuation_db: f32) -> Result<Self> {
        let device = Device::open(path, external_attenuation_db, DEFAULT_CENTER_MHZ)?;
        Ok(Self {
            sampler: Sampler::start(device)?,
        })
    }

    /// Waits up to `timeout` for the first samples after a retune or attenuation change.
    pub fn read_dbm(&self, timeout: Duration) -> Result<f32> {
        let waited_from = Instant::now();
        loop {
            let samples = self.sampler.recent_samples_dbm(MAX_SAMPLE_AGE)?;
            let first_averaged = samples.len().saturating_sub(AVERAGING_SAMPLES);
            if let Some(dbm) = mean_power_dbm(&samples[first_averaged..]) {
                return Ok(dbm);
            }
            if waited_from.elapsed() >= timeout {
                let message = format!(
                    "No recent tinySA readings. max_sample_age: '{MAX_SAMPLE_AGE:?}', timeout: '{timeout:?}'"
                );
                return Err(io::Error::new(io::ErrorKind::TimedOut, message).into());
            }
            thread::sleep(SCAN_INTERVAL / 2);
        }
    }

    pub fn check_alive(&self) -> Result<()> {
        let last_contact = self.sampler.last_contact()?;
        match last_contact.map(|contact| contact.elapsed()) {
            Some(since) if since < CONTACT_WINDOW => Ok(()),
            since => {
                let message =
                    format!("No recent contact with the tinySA. since_last_contact: '{since:?}'");
                Err(io::Error::new(io::ErrorKind::TimedOut, message).into())
            }
        }
    }

    /// The screen is redrawn every couple of seconds so it shows what is being measured, at
    /// the cost of the readings missed during each redraw.
    pub fn suppress_screen_redraws(&self, is_suppressed: bool) {
        self.sampler.suppress_screen_redraws(is_suppressed);
    }

    pub fn readings_per_second(&self) -> Option<f64> {
        self.sampler.readings_per_second()
    }

    pub fn set_frequency(&self, center_mhz: u32) -> Result<()> {
        self.sampler.request(Request::Tune { center_mhz })
    }

    pub fn set_external_attenuation_db(&self, external_attenuation_db: f32) -> Result<()> {
        self.sampler.request(Request::SetExternalAttenuation {
            external_attenuation_db,
        })
    }
}

/// Averages power, not decibels, so the result is the mean power over the window.
fn mean_power_dbm(samples_dbm: &[f32]) -> Option<f32> {
    if samples_dbm.is_empty() {
        return None;
    }
    let total_mw: f64 = samples_dbm
        .iter()
        .map(|&dbm| 10f64.powf(f64::from(dbm) / 10.0))
        .sum();
    let mean_mw = total_mw / samples_dbm.len() as f64;
    Some((10.0 * mean_mw.log10()) as f32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mean_power_of_equal_samples_is_that_level() {
        let mean = mean_power_dbm(&[14.5, 14.5, 14.5]).unwrap_or_default();
        assert!((mean - 14.5).abs() < 1e-4);
    }

    #[test]
    fn mean_power_averages_milliwatts_not_decibels() {
        let mean = mean_power_dbm(&[10.0, 0.0]).unwrap_or_default();
        assert!((mean - 7.4036).abs() < 1e-3);
    }

    #[test]
    fn mean_power_of_no_samples_is_none() {
        assert_eq!(mean_power_dbm(&[]), None);
    }
}
