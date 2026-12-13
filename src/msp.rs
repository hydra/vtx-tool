use anyhow::{bail, Result};
use log::trace;
use std::io::{Read, Write};
use std::time::{Duration, Instant};

#[allow(dead_code)]
pub mod function {
    pub const VTX_CONFIG: u16 = 88;
    pub const SET_VTX_CONFIG: u16 = 89;
    pub const EEPROM_WRITE: u16 = 250;
    // Unused function codes are kept so this module remains the complete MSP reference.
    pub const VTXTABLE_POWERLEVEL: u16 = 138;
    pub const SET_VTXTABLE_POWERLEVEL: u16 = 228;
    pub const VTXTABLE_BAND: u16 = 137;
    pub const SET_VTXTABLE_BAND: u16 = 227;
    pub const DEBUG: u16 = 254;
    pub const STATUS: u16 = 101;
    pub const RC: u16 = 105;
    pub const PACALTABLE: u16 = 0x4800;
    pub const SET_PACALTABLE: u16 = 0x4801;
    pub const PACALIBRATION: u16 = 0x4802;
    pub const SET_PACALIBRATION: u16 = 0x4803;
    pub const VTX_POWER_TABLE_LAYOUT: u16 = 0x4804;
    pub const SET_VTX_POWER_TABLE_LAYOUT: u16 = 0x4805;
    pub const PA_THERMAL_STATUS: u16 = 0x4806;
    pub const SET_PA_THERMAL_CONFIG: u16 = 0x4807;
    pub const DISPLAYPORT: u16 = 182;
    pub const SET_OSD_CANVAS: u16 = 188;
}

#[derive(Debug, Clone, Copy, Default)]
pub struct PaCalibrationReading {
    pub power_level: u8,
    pub vbias_mv: u16,
    pub detector_mv: u16,
    pub boost_on: Option<bool>,
    pub rtc6705_level: Option<u8>,
    pub pid_active: Option<bool>,
    pub frequency_mhz: Option<u16>,
    pub session_active: Option<bool>,
    pub mcu_temp_c: Option<f32>,
    pub ntc_raw: Option<u16>,
    pub pa_temp_c: Option<f32>,
}

pub fn decode_pa_calibration_reading(payload: &[u8]) -> Result<PaCalibrationReading> {
    if payload.len() < 5 {
        bail!("PACALIBRATION payload too short: {} bytes", payload.len());
    }
    let (boost_on, rtc6705_level, pid_active, frequency_mhz) = if payload.len() >= 10 {
        (
            Some(payload[5] != 0),
            Some(payload[6]),
            Some(payload[7] != 0),
            Some((payload[8] as u16) | ((payload[9] as u16) << 8)),
        )
    } else {
        (None, None, None, None)
    };
    let session_active = if payload.len() >= 11 {
        Some(payload[10] != 0)
    } else {
        None
    };
    let mcu_temp_c = if payload.len() >= 13 {
        let mcu_temp_c_x10 = (payload[11] as i16) | ((payload[12] as i16) << 8);
        Some(mcu_temp_c_x10 as f32 / 10.0)
    } else {
        None
    };
    let (ntc_raw, pa_temp_c) = if payload.len() >= 17 {
        let ntc_raw = (payload[13] as u16) | ((payload[14] as u16) << 8);
        let pa_temp_c_x10 = (payload[15] as i16) | ((payload[16] as i16) << 8);
        (Some(ntc_raw), Some(pa_temp_c_x10 as f32 / 10.0))
    } else {
        (None, None)
    };
    Ok(PaCalibrationReading {
        power_level: payload[0],
        vbias_mv: (payload[1] as u16) | ((payload[2] as u16) << 8),
        detector_mv: (payload[3] as u16) | ((payload[4] as u16) << 8),
        boost_on,
        rtc6705_level,
        pid_active,
        frequency_mhz,
        session_active,
        mcu_temp_c,
        ntc_raw,
        pa_temp_c,
    })
}

pub fn encode_pa_calibration_request(
    power_level: u8,
    mv: Option<u16>,
    session_active: bool,
    boost_mode: u8,
) -> Vec<u8> {
    let mv = mv.unwrap_or(0);
    vec![
        power_level,
        (mv & 0xff) as u8,
        (mv >> 8) as u8,
        if session_active { 1 } else { 0 },
        boost_mode,
    ]
}

pub mod displayport_cmd {
    pub const KEEPALIVE: u8 = 0;
    pub const RELEASE: u8 = 1;
    pub const CLEAR: u8 = 2;
    pub const DRAW_STRING: u8 = 3;
    pub const DRAW_SCREEN: u8 = 4;
}

pub const DISPLAYPORT_COLUMNS: u8 = 30;
#[allow(dead_code)]
pub const DISPLAYPORT_ROWS: u8 = 16;

pub fn encode_displayport_keepalive() -> Vec<u8> {
    vec![displayport_cmd::KEEPALIVE]
}

pub fn encode_displayport_release() -> Vec<u8> {
    vec![displayport_cmd::RELEASE]
}

pub fn encode_displayport_clear() -> Vec<u8> {
    vec![displayport_cmd::CLEAR]
}

pub fn encode_displayport_draw_screen() -> Vec<u8> {
    vec![displayport_cmd::DRAW_SCREEN]
}

pub fn encode_displayport_draw_string(row: u8, col: u8, text: &str) -> Vec<u8> {
    let max_len = DISPLAYPORT_COLUMNS.saturating_sub(col) as usize;
    let bytes = text.as_bytes();
    let bytes = if bytes.len() > max_len {
        &bytes[..max_len]
    } else {
        bytes
    };
    let mut v = vec![displayport_cmd::DRAW_STRING, row, col, 0];
    v.extend_from_slice(bytes);
    v
}

pub fn decode_osd_canvas(payload: &[u8]) -> Option<(u8, u8)> {
    if payload.len() < 2 {
        return None;
    }
    Some((payload[0], payload[1]))
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct PaCalibration {
    pub idx: u8,
    pub m_w: u16,
    pub value: Vec<u16>,
    pub detector: Vec<u16>,
    pub ext_pa_enable: bool,
    pub rtc6705_level: u8,
}

/// VTX-wide power-table layout: how many power levels and calibration
/// frequency breakpoints are currently active, their max ceilings, the
/// breakpoints themselves, and the PA's DAC sign (which direction
/// increases RF output -- needed by the sweep engine, see
/// `calibration_engine::SweepEngine::new`). Mirrors OpenPixelOSD's
/// MSP_VTX_POWER_TABLE_LAYOUT reply.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PowerTableLayout {
    pub schema_version: u8,
    pub power_level_count: u8,
    pub power_level_max: u8,
    pub freq_point_count: u8,
    pub freq_point_max: u8,
    pub dac_sign_inverted: bool,
    /// True from the moment a SET_VTX_POWER_TABLE_LAYOUT (or a factory
    /// reset) is accepted until the firmware finishes writing it to EEPROM
    /// in the background (see vtx_power_levels.c's deferred flush) -- the
    /// UI polls this instead of guessing how long a write might take.
    pub layout_dirty: bool,
    pub frequencies_mhz: Vec<u16>,
}

pub fn decode_power_table_layout(payload: &[u8]) -> Result<PowerTableLayout> {
    if payload.len() < 7 {
        bail!(
            "VTX_POWER_TABLE_LAYOUT payload too short: {} bytes",
            payload.len()
        );
    }
    let freq_point_count = payload[3];
    let need = 7 + freq_point_count as usize * 2;
    if payload.len() < need {
        bail!(
            "VTX_POWER_TABLE_LAYOUT payload too short for {} frequencies: {} bytes",
            freq_point_count,
            payload.len()
        );
    }
    let mut frequencies_mhz = Vec::with_capacity(freq_point_count as usize);
    for i in 0..freq_point_count as usize {
        frequencies_mhz.push((payload[7 + i * 2] as u16) | ((payload[8 + i * 2] as u16) << 8));
    }
    Ok(PowerTableLayout {
        schema_version: payload[0],
        power_level_count: payload[1],
        power_level_max: payload[2],
        freq_point_count,
        freq_point_max: payload[4],
        dac_sign_inverted: payload[5] != 0,
        layout_dirty: payload[6] != 0,
        frequencies_mhz,
    })
}

pub fn encode_set_power_table_layout(power_level_count: u8, frequencies_mhz: &[u16]) -> Vec<u8> {
    let mut p = vec![power_level_count, frequencies_mhz.len() as u8];
    for f in frequencies_mhz {
        p.push((f & 0xff) as u8);
        p.push((f >> 8) as u8);
    }
    p
}

/// A temperature in tenths of a degree Celsius, the firmware's wire format
/// for every temperature it reports or accepts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct DeciCelsius(pub i16);

impl DeciCelsius {
    const PER_DEGREE: f32 = 10.0;
    pub const MIN: Self = Self(i16::MIN);
    pub const MAX: Self = Self(i16::MAX);

    pub fn from_celsius(celsius: f32) -> Self {
        let deci = (celsius * Self::PER_DEGREE).round();
        Self(deci.clamp(i16::MIN as f32, i16::MAX as f32) as i16)
    }

    pub fn celsius(self) -> f32 {
        self.0 as f32 / Self::PER_DEGREE
    }

    fn from_le_bytes(lo: u8, hi: u8) -> Self {
        Self(i16::from_le_bytes([lo, hi]))
    }
}

impl std::fmt::Display for DeciCelsius {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{:.1} \u{b0}C", self.celsius())
    }
}

/// OpenPixelOSD's `rf_pa_thermal_state_t`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThermalThrottleState {
    Idle,
    Throttling,
    Holding,
    Releasing,
    AtFloor,
    Unknown(u8),
}

impl From<u8> for ThermalThrottleState {
    fn from(value: u8) -> Self {
        match value {
            0 => Self::Idle,
            1 => Self::Throttling,
            2 => Self::Holding,
            3 => Self::Releasing,
            4 => Self::AtFloor,
            other => Self::Unknown(other),
        }
    }
}

/// OpenPixelOSD's `rf_pa_temp_source_t`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThermalSource {
    NotYetSampled,
    PaNtc,
    Mcu,
    Unknown(u8),
}

impl From<u8> for ThermalSource {
    fn from(value: u8) -> Self {
        match value {
            0 => Self::NotYetSampled,
            1 => Self::PaNtc,
            2 => Self::Mcu,
            other => Self::Unknown(other),
        }
    }
}

/// MSP_PA_THERMAL_STATUS reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PaThermalStatus {
    pub state: ThermalThrottleState,
    pub source: ThermalSource,
    pub source_temperature: DeciCelsius,
    /// The target's compiled-in limit: both the default and the
    /// recommended maximum. The firmware does not clamp to it.
    pub target_limit: DeciCelsius,
    pub active_limit: DeciCelsius,
}

const PA_THERMAL_STATUS_LEN: usize = 8;

pub fn decode_pa_thermal_status(payload: &[u8]) -> Result<PaThermalStatus> {
    if payload.len() < PA_THERMAL_STATUS_LEN {
        bail!(
            "PA_THERMAL_STATUS payload too short. expected: {PA_THERMAL_STATUS_LEN}, actual: {}",
            payload.len()
        );
    }
    Ok(PaThermalStatus {
        state: ThermalThrottleState::from(payload[0]),
        source: ThermalSource::from(payload[1]),
        source_temperature: DeciCelsius::from_le_bytes(payload[2], payload[3]),
        target_limit: DeciCelsius::from_le_bytes(payload[4], payload[5]),
        active_limit: DeciCelsius::from_le_bytes(payload[6], payload[7]),
    })
}

pub fn encode_set_pa_thermal_config(limit: DeciCelsius) -> Vec<u8> {
    limit.0.to_le_bytes().to_vec()
}

// Every field of the MSP_VTX_CONFIG reply is decoded to document the wire layout,
// even those the application does not read yet.
#[allow(dead_code)]
#[derive(Debug, Clone, Default)]
pub struct VtxConfig {
    pub vtx_type: u8,
    pub band: u8,
    pub channel: u8,
    pub power: u8,
    pub pitmode: bool,
    pub frequency_mhz: u16,
    pub device_ready: bool,
    pub low_power_disarm: u8,
    pub pit_mode_freq: u16,
    pub vtx_table_available: bool,
    pub band_count: u8,
    pub channel_count: u8,
    pub power_level_count: u8,
}

pub fn decode_vtx_config(payload: &[u8]) -> Result<VtxConfig> {
    if payload.len() < 15 {
        bail!("MSP_VTX_CONFIG payload too short: {} bytes", payload.len());
    }
    Ok(VtxConfig {
        vtx_type: payload[0],
        band: payload[1],
        channel: payload[2],
        power: payload[3],
        pitmode: payload[4] != 0,
        frequency_mhz: (payload[5] as u16) | ((payload[6] as u16) << 8),
        device_ready: payload[7] != 0,
        low_power_disarm: payload[8],
        pit_mode_freq: (payload[9] as u16) | ((payload[10] as u16) << 8),
        vtx_table_available: payload[11] != 0,
        band_count: payload[12],
        channel_count: payload[13],
        power_level_count: payload[14],
    })
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct VtxBand {
    pub index: u8,
    pub name: String,
    pub letter: char,
    pub is_factory: bool,
    pub channel_count: u8,
    pub freqs_mhz: [u16; 8],
}

impl Default for VtxBand {
    fn default() -> Self {
        Self {
            index: 0,
            name: String::new(),
            letter: '?',
            is_factory: false,
            channel_count: 8,
            freqs_mhz: [0; 8],
        }
    }
}

// VTX table codecs are kept as the MSP reference until VTX table read/write is implemented.
#[allow(dead_code)]
pub fn decode_vtx_band(payload: &[u8]) -> Result<VtxBand> {
    if payload.len() < 29 {
        bail!(
            "SET_VTXTABLE_BAND payload too short: {} bytes",
            payload.len()
        );
    }
    let name_len = (payload[1] as usize).min(8);
    let name = String::from_utf8_lossy(&payload[2..2 + name_len])
        .trim_end()
        .to_string();
    let mut freqs_mhz = [0u16; 8];
    for (i, f) in freqs_mhz.iter_mut().enumerate() {
        *f = (payload[13 + i * 2] as u16) | ((payload[14 + i * 2] as u16) << 8);
    }
    Ok(VtxBand {
        index: payload[0],
        name,
        letter: payload[10] as char,
        is_factory: payload[11] != 0,
        channel_count: payload[12],
        freqs_mhz,
    })
}

#[allow(dead_code)]
pub fn encode_vtx_band(band: &VtxBand) -> Vec<u8> {
    let mut p = vec![0u8; 29];
    p[0] = band.index;
    p[1] = 8;
    let name_bytes = band.name.as_bytes();
    for i in 0..8 {
        p[2 + i] = *name_bytes.get(i).unwrap_or(&b' ');
    }
    p[10] = band.letter as u8;
    p[11] = if band.is_factory { 1 } else { 0 };
    p[12] = band.channel_count;
    for (i, f) in band.freqs_mhz.iter().enumerate() {
        p[13 + i * 2] = (f & 0xff) as u8;
        p[14 + i * 2] = (f >> 8) as u8;
    }
    p
}

#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct VtxPowerLevel {
    pub index: u8,
    pub m_w: u16,
    pub label: String,
}

#[allow(dead_code)]
pub fn decode_vtx_power_level(payload: &[u8]) -> Result<VtxPowerLevel> {
    if payload.len() < 4 {
        bail!(
            "SET_VTXTABLE_POWERLEVEL payload too short: {} bytes",
            payload.len()
        );
    }
    let label_len = (payload[3] as usize).min(payload.len().saturating_sub(4));
    let label = String::from_utf8_lossy(&payload[4..4 + label_len]).to_string();
    Ok(VtxPowerLevel {
        index: payload[0],
        m_w: (payload[1] as u16) | ((payload[2] as u16) << 8),
        label,
    })
}

#[allow(dead_code)]
pub fn encode_vtx_power_level(pl: &VtxPowerLevel) -> Vec<u8> {
    let label_bytes = pl.label.as_bytes();
    let label_len = label_bytes.len().min(255) as u8;
    let mut p = vec![
        pl.index,
        (pl.m_w & 0xff) as u8,
        (pl.m_w >> 8) as u8,
        label_len,
    ];
    p.extend_from_slice(&label_bytes[..label_len as usize]);
    p
}

#[derive(Debug, Clone)]
pub struct MspFrame {
    pub is_v2: bool,
    pub msp_type: u8,
    pub function: u16,
    pub payload: Vec<u8>,
}

fn checksum_v1(data: &[u8]) -> u8 {
    data.iter().fold(0u8, |csum, b| csum ^ b)
}

fn crc8_dvb_s2(mut crc: u8, byte: u8) -> u8 {
    crc ^= byte;
    for _ in 0..8 {
        crc = if crc & 0x80 != 0 {
            (crc << 1) ^ 0xD5
        } else {
            crc << 1
        };
    }
    crc
}

fn checksum_v2(data: &[u8]) -> u8 {
    data.iter().fold(0u8, |crc, &b| crc8_dvb_s2(crc, b))
}

pub fn build_command_v1(cmd: u8, payload: &[u8]) -> Vec<u8> {
    let mut frame = vec![payload.len() as u8, cmd];
    frame.extend_from_slice(payload);
    let csum = checksum_v1(&frame);
    let mut out = b"$M<".to_vec();
    out.extend_from_slice(&frame);
    out.push(csum);
    out
}

pub fn build_command_v2(cmd: u16, payload: Option<&[u8]>) -> Vec<u8> {
    let flag = 0u8;
    let mut frame = vec![flag, (cmd & 0xff) as u8, ((cmd >> 8) & 0xff) as u8];
    match payload {
        Some(p) => {
            frame.push((p.len() & 0xff) as u8);
            frame.push(((p.len() >> 8) & 0xff) as u8);
            frame.extend_from_slice(p);
        }
        None => {
            frame.push(0);
            frame.push(0);
        }
    }
    let csum = checksum_v2(&frame);
    let mut out = b"$X<".to_vec();
    out.extend_from_slice(&frame);
    out.push(csum);
    out
}

#[derive(Debug, Clone, Copy)]
pub enum MspCommandKind {
    Retune,
    Calibration,
    Other,
}

impl MspCommandKind {
    pub fn settle_duration(self) -> Duration {
        match self {
            MspCommandKind::Retune => Duration::from_millis(50),
            MspCommandKind::Calibration | MspCommandKind::Other => Duration::ZERO,
        }
    }
}

pub struct MspLink {
    port: Box<dyn serialport::SerialPort>,
    can_send_at: Instant,
    tx_count: u64,
    rx_count: u64,
}

impl MspLink {
    pub fn open(path: &str, baud: u32) -> Result<Self> {
        let port = serialport::new(path, baud)
            .timeout(Duration::from_millis(50))
            .open()?;
        Ok(Self {
            port,
            can_send_at: Instant::now(),
            tx_count: 0,
            rx_count: 0,
        })
    }

    pub fn can_send_now(&self) -> bool {
        Instant::now() >= self.can_send_at
    }

    pub fn blocked_for(&self) -> Option<Duration> {
        let now = Instant::now();
        if now >= self.can_send_at {
            None
        } else {
            Some(self.can_send_at - now)
        }
    }

    pub fn note_sent(&mut self, kind: MspCommandKind) {
        let until = Instant::now() + kind.settle_duration();
        if until > self.can_send_at {
            self.can_send_at = until;
        }
    }

    pub fn tx_rx_counts(&self) -> (u64, u64) {
        (self.tx_count, self.rx_count)
    }

    pub fn send(&mut self, frame: &[u8]) -> Result<()> {
        if !self.can_send_now() {
            bail!(
                "send blocked: {:?} remaining before the settle window from a previous command clears",
                self.blocked_for().unwrap_or_default()
            );
        }
        self.port.write_all(frame)?;
        self.tx_count += 1;
        Ok(())
    }

    pub fn send_v1(&mut self, cmd: u8, payload: &[u8]) -> Result<()> {
        // Deliberately no hex payload dump here -- this fires on every
        // single send, including high-frequency DisplayPort/keepalive
        // traffic, and formatting a hex slice on every one of those is
        // real, measurable overhead on the worker thread's hot path.
        // cmd+length is almost always enough; add the payload back
        // temporarily if you need to inspect specific bytes.
        trace!(target: "vtx", "MSP -> v1 cmd=0x{cmd:02x} payload_len={}", payload.len());
        self.send(&build_command_v1(cmd, payload))
    }

    pub fn send_v2(&mut self, cmd: u16, payload: Option<&[u8]>) -> Result<()> {
        trace!(target: "vtx", "MSP -> v2 cmd=0x{cmd:04x} payload_len={}",
            payload.map(|p| p.len()).unwrap_or(0));
        self.send(&build_command_v2(cmd, payload))
    }

    pub fn read_frame(&mut self, timeout: Duration) -> Result<Option<MspFrame>> {
        let deadline = Instant::now() + timeout;
        let mut byte = [0u8; 1];

        loop {
            if Instant::now() >= deadline {
                return Ok(None);
            }
            match self.port.read_exact(&mut byte) {
                Ok(()) => {}
                Err(e) if e.kind() == std::io::ErrorKind::TimedOut => continue,
                Err(e) => return Err(e.into()),
            }
            if byte[0] != b'$' {
                continue;
            }
            if let Some(frame) = self.try_read_after_dollar(deadline)? {
                self.rx_count += 1;
                // No hex payload dump -- see send_v1()'s doc comment on why.
                trace!(target: "vtx", "MSP <- {} type={} function=0x{:04x} payload_len={}",
                    if frame.is_v2 { "v2" } else { "v1" }, frame.msp_type as char,
                    frame.function, frame.payload.len());
                return Ok(Some(frame));
            }
        }
    }

    fn read_byte(&mut self, deadline: Instant) -> Result<Option<u8>> {
        let mut b = [0u8; 1];
        loop {
            if Instant::now() >= deadline {
                return Ok(None);
            }
            match self.port.read_exact(&mut b) {
                Ok(()) => return Ok(Some(b[0])),
                Err(e) if e.kind() == std::io::ErrorKind::TimedOut => continue,
                Err(e) => return Err(e.into()),
            }
        }
    }

    fn try_read_after_dollar(&mut self, deadline: Instant) -> Result<Option<MspFrame>> {
        let marker = match self.read_byte(deadline)? {
            Some(b) => b,
            None => return Ok(None),
        };

        match marker {
            b'X' => self.read_v2_after_marker(deadline),
            b'M' => self.read_v1_after_marker(deadline),
            _ => Ok(None),
        }
    }

    fn read_v2_after_marker(&mut self, deadline: Instant) -> Result<Option<MspFrame>> {
        let msp_type = match self.read_byte(deadline)? {
            Some(b @ (b'<' | b'>' | b'!')) => b,
            _ => return Ok(None),
        };

        let mut crc = 0u8;
        let mut hdr = [0u8; 5];
        for slot in hdr.iter_mut() {
            let b = match self.read_byte(deadline)? {
                Some(b) => b,
                None => return Ok(None),
            };
            crc = crc8_dvb_s2(crc, b);
            *slot = b;
        }
        let function = (hdr[1] as u16) | ((hdr[2] as u16) << 8);
        let size = (hdr[3] as usize) | ((hdr[4] as usize) << 8);

        let mut payload = vec![0u8; size];
        for slot in payload.iter_mut() {
            let b = match self.read_byte(deadline)? {
                Some(b) => b,
                None => return Ok(None),
            };
            crc = crc8_dvb_s2(crc, b);
            *slot = b;
        }

        let recv_crc = match self.read_byte(deadline)? {
            Some(b) => b,
            None => return Ok(None),
        };
        if recv_crc != crc {
            trace!(target: "vtx", "MSP <- v2 CRC mismatch: function=0x{function:04x} payload_len={size} got=0x{recv_crc:02x} expected=0x{crc:02x}");
            return Ok(None);
        }

        Ok(Some(MspFrame {
            is_v2: true,
            msp_type,
            function,
            payload,
        }))
    }

    fn read_v1_after_marker(&mut self, deadline: Instant) -> Result<Option<MspFrame>> {
        let msp_type = match self.read_byte(deadline)? {
            Some(b @ (b'<' | b'>' | b'!')) => b,
            _ => return Ok(None),
        };

        let size = match self.read_byte(deadline)? {
            Some(b) => b as usize,
            None => return Ok(None),
        };
        let cmd = match self.read_byte(deadline)? {
            Some(b) => b,
            None => return Ok(None),
        };

        let mut payload = vec![0u8; size];
        for slot in payload.iter_mut() {
            let b = match self.read_byte(deadline)? {
                Some(b) => b,
                None => return Ok(None),
            };
            *slot = b;
        }

        let recv_csum = match self.read_byte(deadline)? {
            Some(b) => b,
            None => return Ok(None),
        };
        let mut frame_bytes = vec![size as u8, cmd];
        frame_bytes.extend_from_slice(&payload);
        let expected_csum = checksum_v1(&frame_bytes);
        if expected_csum != recv_csum {
            trace!(target: "vtx", "MSP <- v1 checksum mismatch: cmd=0x{cmd:02x} payload_len={size} got=0x{recv_csum:02x} expected=0x{expected_csum:02x}");
            return Ok(None);
        }

        Ok(Some(MspFrame {
            is_v2: false,
            msp_type,
            function: cmd as u16,
            payload,
        }))
    }
}

/// Decodes a PACALTABLE/SET_PACALTABLE entry for one power level. Payload:
///   [0] idx, [1-2] mW, [3] ext_pa_enable, [4] rtc6705_level,
///   [5] freq_point_count, [6..] calibration[freq_point_count] (u16 LE
///   each), [..] detector[freq_point_count] (u16 LE each). There's no
///   idx==0 frequency-breakpoint row any more -- see
///   `decode_power_table_layout` for that.
pub fn decode_pa_calibration(payload: &[u8]) -> Result<PaCalibration> {
    if payload.len() < 6 {
        bail!("PACALTABLE payload too short: {} bytes", payload.len());
    }
    let freq_point_count = payload[5] as usize;
    let need = 6 + freq_point_count * 2;
    if payload.len() < need {
        bail!(
            "PACALTABLE payload too short for {} frequencies: {} bytes",
            freq_point_count,
            payload.len()
        );
    }
    let mut value = Vec::with_capacity(freq_point_count);
    for i in 0..freq_point_count {
        value.push((payload[6 + i * 2] as u16) | ((payload[7 + i * 2] as u16) << 8));
    }
    let mut detector = Vec::new();
    if payload.len() >= need + freq_point_count * 2 {
        let det_off = need;
        for i in 0..freq_point_count {
            detector.push(
                (payload[det_off + i * 2] as u16) | ((payload[det_off + i * 2 + 1] as u16) << 8),
            );
        }
    }
    Ok(PaCalibration {
        idx: payload[0],
        m_w: (payload[1] as u16) | ((payload[2] as u16) << 8),
        ext_pa_enable: payload[3] != 0,
        rtc6705_level: payload[4],
        value,
        detector,
    })
}

pub fn encode_pa_calibration(entry: &PaCalibration) -> Vec<u8> {
    let mut p = Vec::with_capacity(6 + entry.value.len() * 2 + entry.detector.len() * 2);
    p.push(entry.idx);
    p.push((entry.m_w & 0xff) as u8);
    p.push((entry.m_w >> 8) as u8);
    p.push(if entry.ext_pa_enable { 1 } else { 0 });
    p.push(entry.rtc6705_level);
    p.push(entry.value.len() as u8);
    for v in &entry.value {
        p.push((v & 0xff) as u8);
        p.push((v >> 8) as u8);
    }
    for v in &entry.detector {
        p.push((v & 0xff) as u8);
        p.push((v >> 8) as u8);
    }
    p
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pa_thermal_status_decodes_signed_temperatures() {
        let payload = [1, 2, 0x56, 0x03, 0x52, 0x03, 0xF6, 0xFF];
        let status = decode_pa_thermal_status(&payload).unwrap();
        assert_eq!(status.state, ThermalThrottleState::Throttling);
        assert_eq!(status.source, ThermalSource::Mcu);
        assert_eq!(status.source_temperature, DeciCelsius(854));
        assert_eq!(status.target_limit, DeciCelsius(850));
        assert_eq!(status.active_limit, DeciCelsius(-10));
    }

    #[test]
    fn pa_thermal_status_keeps_unknown_wire_values() {
        let payload = [9, 7, 0, 0, 0, 0, 0, 0];
        let status = decode_pa_thermal_status(&payload).unwrap();
        assert_eq!(status.state, ThermalThrottleState::Unknown(9));
        assert_eq!(status.source, ThermalSource::Unknown(7));
    }

    #[test]
    fn pa_thermal_status_rejects_short_payload() {
        assert!(decode_pa_thermal_status(&[0; 7]).is_err());
    }

    #[test]
    fn set_pa_thermal_config_is_little_endian_deci_celsius() {
        assert_eq!(
            encode_set_pa_thermal_config(DeciCelsius(850)),
            vec![0x52, 0x03]
        );
        assert_eq!(
            encode_set_pa_thermal_config(DeciCelsius(-10)),
            vec![0xF6, 0xFF]
        );
    }

    #[test]
    fn deci_celsius_rounds_to_the_nearest_tenth() {
        assert_eq!(DeciCelsius::from_celsius(85.04), DeciCelsius(850));
        assert_eq!(DeciCelsius::from_celsius(85.06), DeciCelsius(851));
        assert_eq!(DeciCelsius::from_celsius(1.0e9), DeciCelsius::MAX);
    }
}
