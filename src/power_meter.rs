mod tinysa;

use anyhow::{bail, Result};
use serialport::ClearBuffer;
use std::io::{BufRead, BufReader, Write};
use std::time::Duration;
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
    GenericManual,
    GenericFullyProgrammable,
}

impl PowerMeterKind {
    pub const ALL: &'static [PowerMeterKind] = &[
        PowerMeterKind::TinySaUltra,
        PowerMeterKind::ImmersionRcV1,
        PowerMeterKind::ImmersionRcV2,
        PowerMeterKind::GenericManual,
        PowerMeterKind::GenericFullyProgrammable,
    ];

    pub fn name(self) -> &'static str {
        match self {
            PowerMeterKind::TinySaUltra => "tinySA Ultra",
            PowerMeterKind::ImmersionRcV1 => "ImmersionRC V1",
            PowerMeterKind::ImmersionRcV2 => "ImmersionRC V2",
            PowerMeterKind::GenericManual => "Generic Manual",
            PowerMeterKind::GenericFullyProgrammable => "Generic Fully Programmable",
        }
    }

    pub fn cli_name(self) -> &'static str {
        match self {
            PowerMeterKind::TinySaUltra => "tinysa-ultra",
            PowerMeterKind::ImmersionRcV1 => "immersionrc-v1",
            PowerMeterKind::ImmersionRcV2 => "immersionrc-v2",
            PowerMeterKind::GenericManual => "generic-manual",
            PowerMeterKind::GenericFullyProgrammable => "generic-fully-programmable",
        }
    }

    pub fn default_baud(self) -> u32 {
        match self {
            PowerMeterKind::TinySaUltra => 115200,
            PowerMeterKind::ImmersionRcV1 => 115200,
            PowerMeterKind::ImmersionRcV2 => 115200,
            PowerMeterKind::GenericManual | PowerMeterKind::GenericFullyProgrammable => 115200,
        }
    }

    pub fn max_update_hz(self) -> u32 {
        match self {
            PowerMeterKind::TinySaUltra => 5,
            PowerMeterKind::ImmersionRcV1 => 5,
            PowerMeterKind::ImmersionRcV2 => 5,
            PowerMeterKind::GenericManual | PowerMeterKind::GenericFullyProgrammable => 1,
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
            PowerMeterKind::GenericManual => FrequencyCapability::Manual {
                min_mhz: 5000,
                max_mhz: 10000,
            },
            PowerMeterKind::GenericFullyProgrammable => FrequencyCapability::FullyProgrammable {
                min_mhz: 5000,
                max_mhz: 10000,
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
    Line(LineLink),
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
            PowerMeterKind::ImmersionRcV1
            | PowerMeterKind::ImmersionRcV2
            | PowerMeterKind::GenericManual
            | PowerMeterKind::GenericFullyProgrammable => {
                MeterLink::Line(LineLink::open(path, kind.default_baud())?)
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
            (
                MeterLink::Line(line),
                PowerMeterKind::ImmersionRcV1 | PowerMeterKind::ImmersionRcV2,
            ) => Ok(line.read_dbm_immersionrc(timeout)? + self.external_attenuation_db),
            (MeterLink::Line(_), kind) => {
                log::warn!(target: "meter", "read_dbm not implemented for {} -- protocol unknown", kind.name());
                bail!(
                    "read_dbm not implemented for {} (protocol unknown)",
                    kind.name()
                );
            }
        }
    }

    pub fn check_alive(&mut self, timeout: Duration) -> Result<()> {
        match (&mut self.link, self.kind) {
            (MeterLink::TinySa(tinysa), _) => tinysa.check_alive(),
            (
                MeterLink::Line(line),
                PowerMeterKind::ImmersionRcV1 | PowerMeterKind::ImmersionRcV2,
            ) => line.send_and_read_line(b"V\r\n", timeout).map(|_| ()),
            (MeterLink::Line(_), kind) => {
                log::warn!(target: "meter", "check_alive not implemented for {} -- protocol unknown", kind.name());
                bail!(
                    "check_alive not implemented for {} (protocol unknown)",
                    kind.name()
                );
            }
        }
    }

    pub fn set_frequency(&mut self, freq_mhz: u32) -> Result<()> {
        match (&mut self.link, self.kind) {
            (MeterLink::TinySa(tinysa), _) => tinysa.set_frequency(freq_mhz),
            (MeterLink::Line(_), PowerMeterKind::ImmersionRcV1) => {
                log::warn!(target: "meter", "set_frequency() called on ImmersionRC V1, which has no frequency-set API (ManualBand) -- ignoring");
                Ok(())
            }
            (MeterLink::Line(line), PowerMeterKind::ImmersionRcV2) => {
                let idx = freq_to_v2_index(freq_mhz);
                let cmd = format!("F{idx}\r\n");
                line.send_and_read_line(cmd.as_bytes(), Duration::from_millis(300))
                    .map(|_| ())
            }
            (MeterLink::Line(_), PowerMeterKind::GenericManual) => {
                log::warn!(target: "meter", "set_frequency() called on a Manual-capability meter, which has no frequency-set API -- ignoring");
                Ok(())
            }
            (MeterLink::Line(_), kind) => {
                log::warn!(target: "meter", "set_frequency({freq_mhz}) not yet implemented for {} -- protocol unknown, no-op for now", kind.name());
                Ok(())
            }
        }
    }

    pub fn read_peak_dbm(&mut self, timeout: Duration) -> Result<f32> {
        match (&mut self.link, self.kind) {
            (MeterLink::Line(line), PowerMeterKind::ImmersionRcV2) => {
                let line = line.send_and_read_line(b"E\r\n", timeout)?;
                let peak_dbm = line
                    .parse::<f32>()
                    .map_err(|e| anyhow::anyhow!("meter replied '{line}' (not a number): {e}"))?;
                Ok(peak_dbm + self.external_attenuation_db)
            }
            (_, kind) => {
                log::warn!(target: "meter", "read_peak_dbm not implemented for {} -- only confirmed for ImmersionRC V2", kind.name());
                bail!(
                    "read_peak_dbm not implemented for {} (only confirmed for ImmersionRC V2)",
                    kind.name()
                );
            }
        }
    }

    pub fn read_frequency_raw(&mut self, timeout: Duration) -> Result<u32> {
        match (&mut self.link, self.kind) {
            (MeterLink::Line(line), PowerMeterKind::ImmersionRcV2) => {
                let line = line.send_and_read_line(b"F\r\n", timeout)?;
                line.parse::<u32>()
                    .map_err(|e| anyhow::anyhow!("meter replied '{line}' (not a number): {e}"))
            }
            (_, kind) => {
                log::warn!(target: "meter", "read_frequency_raw not implemented for {} -- only confirmed for ImmersionRC V2", kind.name());
                bail!(
                    "read_frequency_raw not implemented for {} (only confirmed for ImmersionRC V2)",
                    kind.name()
                );
            }
        }
    }

    pub fn read_mw(&mut self, timeout: Duration) -> Result<f32> {
        Ok(10f32.powf(self.read_dbm(timeout)? / 10.0))
    }
}

/// Meters that answer each `\r\n`-terminated command with a single line.
struct LineLink {
    reader: BufReader<Box<dyn serialport::SerialPort>>,
}

impl LineLink {
    fn open(path: &str, baud: u32) -> Result<Self> {
        let port = serialport::new(path, baud)
            .timeout(Duration::from_millis(300))
            .open()?;
        Ok(Self {
            reader: BufReader::new(port),
        })
    }

    fn read_dbm_immersionrc(&mut self, timeout: Duration) -> Result<f32> {
        let line = self.send_and_read_line(b"D\r\n", timeout)?;
        line.parse::<f32>()
            .map_err(|e| anyhow::anyhow!("meter replied '{line}' (not a number): {e}"))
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
