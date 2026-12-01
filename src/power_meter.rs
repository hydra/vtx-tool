mod reading_rate;
mod tinysa;

use anyhow::{bail, Result};
use reading_rate::ReadingRate;
use serialport::ClearBuffer;
use std::io::{BufRead, BufReader, Write};
use std::time::{Duration, Instant};
use tinysa::TinySa;

#[derive(Debug, Clone, PartialEq)]
pub enum FrequencyCapability {
    Manual { min_mhz: u32, max_mhz: u32 },
    ManualBand { bands_mhz: Vec<u32> },
    ProgrammableBand { bands_mhz: Vec<u32> },
    FullyProgrammable { min_mhz: u32, max_mhz: u32 },
}

const IMMERSIONRC_V1_BANDS_MHZ: &[u32] = &[5800, 2400, 1200, 900, 868, 433, 72, 35];

const IMMERSIONRC_V2_FREQ_TABLE_MHZ: &[u32] = &[
    35, 72, 433, 868, 915, 1200, 2400, 5600, 5650, 5700, 5750, 5800, 5850, 5900, 5950, 6000,
];

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum PowerMeterKind {
    TinySaUltra,
    ImmersionRcV1,
    ImmersionRcV2,
}

impl PowerMeterKind {
    pub const ALL: &'static [PowerMeterKind] = &[
        PowerMeterKind::TinySaUltra,
        PowerMeterKind::ImmersionRcV1,
        PowerMeterKind::ImmersionRcV2,
    ];

    pub fn name(self) -> &'static str {
        match self {
            PowerMeterKind::TinySaUltra => "tinySA Ultra",
            PowerMeterKind::ImmersionRcV1 => "ImmersionRC V1",
            PowerMeterKind::ImmersionRcV2 => "ImmersionRC V2",
        }
    }

    pub fn cli_name(self) -> &'static str {
        match self {
            PowerMeterKind::TinySaUltra => "tinysa-ultra",
            PowerMeterKind::ImmersionRcV1 => "immersionrc-v1",
            PowerMeterKind::ImmersionRcV2 => "immersionrc-v2",
        }
    }

    pub fn default_baud(self) -> u32 {
        match self {
            PowerMeterKind::TinySaUltra => 115200,
            PowerMeterKind::ImmersionRcV1 => 115200,
            PowerMeterKind::ImmersionRcV2 => 115200,
        }
    }

    pub fn max_update_hz(self) -> u32 {
        match self {
            PowerMeterKind::TinySaUltra => 5,
            PowerMeterKind::ImmersionRcV1 => 5,
            PowerMeterKind::ImmersionRcV2 => 5,
        }
    }

    /// Minimum spacing between *any* two serial commands. The ImmersionRC firmware
    /// garbles its reply (`Syntax`, a truncated number, or its power-on banner) if
    /// the next command lands before the previous one has been fully answered, so
    /// power reads, alive checks and frequency sets all share this floor.
    pub fn min_command_gap(self) -> Duration {
        Duration::from_secs_f64(1.0 / self.max_update_hz().max(1) as f64)
    }

    pub fn capability(self) -> FrequencyCapability {
        match self {
            PowerMeterKind::TinySaUltra => FrequencyCapability::FullyProgrammable {
                min_mhz: 1,
                max_mhz: 6000,
            },
            PowerMeterKind::ImmersionRcV1 => FrequencyCapability::ManualBand {
                bands_mhz: IMMERSIONRC_V1_BANDS_MHZ.to_vec(),
            },
            PowerMeterKind::ImmersionRcV2 => FrequencyCapability::ProgrammableBand {
                bands_mhz: IMMERSIONRC_V2_FREQ_TABLE_MHZ.to_vec(),
            },
        }
    }

    pub fn can_set_frequency(self) -> bool {
        matches!(
            self.capability(),
            FrequencyCapability::ProgrammableBand { .. }
                | FrequencyCapability::FullyProgrammable { .. }
        )
    }
}

impl Default for PowerMeterKind {
    fn default() -> Self {
        PowerMeterKind::TinySaUltra
    }
}

pub fn nearest_band(bands: &[u32], freq_mhz: u32) -> u32 {
    bands
        .iter()
        .copied()
        .min_by_key(|&b| freq_mhz.abs_diff(b))
        .unwrap_or(freq_mhz)
}

fn freq_to_v2_index(freq_mhz: u32) -> u8 {
    IMMERSIONRC_V2_FREQ_TABLE_MHZ
        .iter()
        .enumerate()
        .min_by_key(|&(_, &f)| freq_mhz.abs_diff(f))
        .map(|(i, _)| i as u8)
        .unwrap_or(0)
}

pub fn parse_cli(s: &str) -> Result<PowerMeterKind, String> {
    PowerMeterKind::ALL
        .iter()
        .copied()
        .find(|k| k.cli_name().eq_ignore_ascii_case(s))
        .ok_or_else(|| {
            let choices: Vec<&str> = PowerMeterKind::ALL.iter().map(|k| k.cli_name()).collect();
            format!(
                "unknown power meter kind '{s}' (expected one of: {})",
                choices.join(", ")
            )
        })
}

enum MeterLink {
    TinySa(TinySa),
    ImmersionRc(ImmersionRc),
}

/// Readings are the power at the source, with the external attenuation between the source
/// and the meter compensated. The tinySA compensates for it itself, as a negative external
/// gain, so its readings are used as they are. ImmersionRC meters only apply their own
/// attenuation setting to their display, not to their serial readings, so the application
/// adds it.
pub struct PowerMeter {
    kind: PowerMeterKind,
    link: MeterLink,
    external_attenuation_db: f32,
}

impl PowerMeter {
    pub fn open(kind: PowerMeterKind, path: &str, external_attenuation_db: f32) -> Result<Self> {
        let link = match kind {
            PowerMeterKind::TinySaUltra => {
                MeterLink::TinySa(TinySa::open(path, external_attenuation_db)?)
            }
            PowerMeterKind::ImmersionRcV1 | PowerMeterKind::ImmersionRcV2 => {
                MeterLink::ImmersionRc(ImmersionRc::open(path, kind.default_baud())?)
            }
        };
        Ok(Self {
            kind,
            link,
            external_attenuation_db,
        })
    }

    pub fn kind(&self) -> PowerMeterKind {
        self.kind
    }

    pub fn external_attenuation_db(&self) -> f32 {
        self.external_attenuation_db
    }

    pub fn set_external_attenuation_db(&mut self, external_attenuation_db: f32) -> Result<()> {
        if let MeterLink::TinySa(tinysa) = &self.link {
            tinysa.set_external_attenuation_db(external_attenuation_db)?;
        }
        self.external_attenuation_db = external_attenuation_db;
        Ok(())
    }

    pub fn read_dbm(&mut self, timeout: Duration) -> Result<f32> {
        match (&mut self.link, self.kind) {
            (MeterLink::TinySa(tinysa), _) => tinysa.read_dbm(timeout),
            (MeterLink::ImmersionRc(protocol), _) => {
                Ok(protocol.read_dbm(timeout)? + self.external_attenuation_db)
            }
        }
    }

    /// Only the tinySA has a screen that needs redrawing.
    pub fn suppress_screen_redraws(&self, is_suppressed: bool) {
        if let MeterLink::TinySa(tinysa) = &self.link {
            tinysa.suppress_screen_redraws(is_suppressed);
        }
    }

    /// Readings the meter itself delivers, which for the tinySA is its scan rate, not the
    /// rate at which the averaged value is read from it.
    pub fn readings_per_second(&self) -> Option<f64> {
        match &self.link {
            MeterLink::TinySa(tinysa) => tinysa.readings_per_second(),
            MeterLink::ImmersionRc(protocol) => protocol.reading_rate.per_second(Instant::now()),
        }
    }

    pub fn check_alive(&mut self, timeout: Duration) -> Result<()> {
        match (&mut self.link, self.kind) {
            (MeterLink::TinySa(tinysa), _) => tinysa.check_alive(),
            (MeterLink::ImmersionRc(protocol), _) => {
                protocol.send_and_read_line(b"V\r\n", timeout).map(|_| ())
            }
        }
    }

    pub fn set_frequency(&mut self, freq_mhz: u32) -> Result<()> {
        match (&mut self.link, self.kind) {
            (MeterLink::TinySa(tinysa), _) => tinysa.set_frequency(freq_mhz),
            (MeterLink::ImmersionRc(_), PowerMeterKind::ImmersionRcV1) => {
                log::warn!(target: "meter", "set_frequency() called on ImmersionRC V1, which has no frequency-set API (ManualBand) -- ignoring");
                Ok(())
            }
            (MeterLink::ImmersionRc(protocol), _) => {
                let idx = freq_to_v2_index(freq_mhz);
                let cmd = format!("F{idx}\r\n");
                protocol
                    .send_and_read_line(cmd.as_bytes(), Duration::from_millis(300))
                    .map(|_| ())
            }
        }
    }
}

/// ImmersionRC meters answer each `\r\n`-terminated command with a single line.
struct ImmersionRc {
    reader: BufReader<Box<dyn serialport::SerialPort>>,
    reading_rate: ReadingRate,
}

impl ImmersionRc {
    fn open(path: &str, baud: u32) -> Result<Self> {
        let port = serialport::new(path, baud)
            .timeout(Duration::from_millis(300))
            .open()?;
        Ok(Self {
            reader: BufReader::new(port),
            reading_rate: ReadingRate::default(),
        })
    }

    fn read_dbm(&mut self, timeout: Duration) -> Result<f32> {
        let line = self.send_and_read_line(b"D\r\n", timeout)?;
        let dbm = line
            .parse::<f32>()
            .map_err(|e| anyhow::anyhow!("meter replied '{line}' (not a number): {e}"))?;
        self.reading_rate.record(Instant::now());
        Ok(dbm)
    }

    fn send_and_read_line(&mut self, cmd: &[u8], timeout: Duration) -> Result<String> {
        let _ = self.reader.get_mut().clear(ClearBuffer::Input);

        self.reader.get_mut().set_timeout(timeout)?;
        self.reader.get_mut().write_all(cmd)?;

        let mut line = String::new();
        loop {
            line.clear();
            let n = self.reader.read_line(&mut line)?;
            if n == 0 {
                bail!("power meter closed the connection");
            }
            let trimmed = line.trim();
            if !trimmed.is_empty() {
                return Ok(trimmed.to_string());
            }
        }
    }
}
