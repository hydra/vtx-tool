use crate::calibration_engine::{self, SweepEngine};
use crate::conn_status::PortState;
use crate::msp::{self, function, MspLink};
use crate::power_meter::{PowerMeter, PowerMeterKind};
use crate::state::{SharedHandles, VtxStatus};
use crate::thermal_throttle::PaThermalSupport;
use crate::vtxtable::{FcVtxTableSupport, VtxSelectionState, VtxTableConfig};
use anyhow::Result;
use log::{debug, error};
use std::collections::VecDeque;
use std::sync::mpsc::Receiver;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

mod connection;

use connection::DeviceConnection;

pub const HISTORY_WINDOW_SECS: f64 = 60.0;

pub const VTX_STATUS_QUERY_INTERVAL: Duration = Duration::from_millis(250);

pub type SharedSweep = Arc<Mutex<Option<SweepEngine>>>;

pub fn calibration_running(sweep: &SharedSweep) -> bool {
    sweep
        .lock()
        .unwrap()
        .as_ref()
        .is_some_and(|engine| engine.is_active())
}

fn calibration_measuring_automatically(sweep: &SharedSweep) -> bool {
    sweep
        .lock()
        .unwrap()
        .as_ref()
        .is_some_and(|engine| engine.is_measuring_automatically())
}

/// When the next power meter command may be sent, and what it should be.
struct MeterSchedule {
    last_read: Instant,
    last_command: Instant,
    pending_frequency_mhz: Option<u32>,
}

impl MeterSchedule {
    fn new() -> Self {
        Self {
            last_read: Instant::now(),
            last_command: Instant::now(),
            pending_frequency_mhz: None,
        }
    }

    /// A newly opened link is read straight away and tuned to the VTX's frequency.
    fn restart(&mut self, vtx_frequency_mhz: u32) {
        let long_ago = Instant::now() - Duration::from_secs(1);
        self.last_read = long_ago;
        self.last_command = long_ago;
        self.pending_frequency_mhz = Some(vtx_frequency_mhz);
    }
}

/// The mW/Boost/RTC6705 fields plus a sparse set of calibration cells to
/// reapply to one level once a layout set has landed and reset the VTX's
/// calibration data. `cells` is aligned to the newly-set frequency list;
/// `Some((value_mv, detector_mv))` at index `i` preserves that cell
/// (its (mW, frequency) pairing also existed in the last-calibrated
/// state -- a completed sweep not yet sent, or the VTX's last confirmed
/// table), `None` leaves the firmware's own post-reset default standing.
pub struct LevelOverride {
    pub idx: u8,
    pub m_w: u16,
    pub ext_pa_enable: bool,
    pub rtc6705_level: u8,
    pub cells: Vec<Option<(u16, u16)>>,
}

pub enum Command {
    ConnectVtx {
        port: String,
    },
    DisconnectVtx,
    ConnectMeter {
        port: String,
        meter_kind: PowerMeterKind,
    },
    DisconnectMeter,
    RefreshCalTable,
    RefreshVtxConfig,
    PushVtxConfig,
    StartSweep {
        levels: Vec<u8>,
        tolerance_pct: f32,
        warm_up_max_secs: u32,
        use_ntc: bool,
    },
    StartManual {
        levels: Vec<u8>,
        warm_up_max_secs: u32,
        use_ntc: bool,
    },
    SetManualDac {
        mv: i32,
    },
    ManualNext,
    SetPaBoost {
        on: bool,
    },
    ConfirmFrequency,
    AbortSweep,
    SkipMultiple {
        count: u32,
    },
    SendCalTableToVtx,
    EraseCalibration,
    SetPowerTableLayout {
        power_level_count: u8,
        frequencies_mhz: Vec<u16>,
        level_overrides: Vec<LevelOverride>,
    },
    SetLevelFields(msp::PaCalibration),
    SetPaThermalLimit(msp::DeciCelsius),
}

pub fn spawn(
    shared: SharedHandles,
    vtx_table: Arc<Mutex<VtxTableConfig>>,
    vtx_selection: Arc<Mutex<VtxSelectionState>>,
    sweep: SharedSweep,
    cmd_rx: Receiver<Command>,
    ctx: eframe::egui::Context,
) {
    std::thread::spawn(move || {
        let start = Instant::now();
        let mut vtx: DeviceConnection<MspLink> = DeviceConnection::new();
        let mut meter: DeviceConnection<PowerMeter> = DeviceConnection::new();
        let mut meter_schedule = MeterSchedule::new();
        let mut last_status_query = Instant::now();
        let mut last_layout_poll = Instant::now();
        const LAYOUT_POLL_INTERVAL: Duration = Duration::from_millis(200);
        let mut last_txrx_log = Instant::now();
        const TXRX_LOG_INTERVAL: Duration = Duration::from_secs(5);
        let mut displayport_queue: VecDeque<Vec<u8>> = VecDeque::new();
        let mut last_displayport_keepalive = Instant::now();
        const DISPLAYPORT_KEEPALIVE_INTERVAL: Duration = Duration::from_secs(2);
        let mut last_history_trim = Instant::now();
        const HISTORY_TRIM_INTERVAL: Duration = Duration::from_secs(1);
        loop {
            while let Ok(cmd) = cmd_rx.try_recv() {
                match cmd {
                    Command::ConnectVtx { port } => {
                        if vtx.is_wanted() {
                            debug!(target: "vtx", "ConnectVtx requested but already connected -- ignoring");
                        } else {
                            match open_vtx_link(
                                &port,
                                &shared,
                                &vtx_table,
                                &vtx_selection,
                                &mut displayport_queue,
                                &mut last_displayport_keepalive,
                            ) {
                                Ok(link) => {
                                    debug!(target: "vtx", "opened {port}");
                                    vtx.attach(port, link);
                                    let mut vtx_state = shared.vtx.lock().unwrap();
                                    vtx_state.port_state = PortState::Connecting;
                                    vtx_state.last_error = None;
                                }
                                Err(e) => {
                                    error!(target: "vtx", "open failed: {e}");
                                    let mut vtx_state = shared.vtx.lock().unwrap();
                                    vtx_state.port_state = PortState::Disconnected;
                                    vtx_state.last_error = Some(format!("Open {port} failed: {e}"));
                                }
                            }
                        }
                    }

                    Command::DisconnectVtx => {
                        if !vtx.is_wanted() {
                            debug!(target: "vtx", "DisconnectVtx requested but not connected -- ignoring");
                        } else if calibration_running(&sweep) {
                            error!(target: "vtx", "DisconnectVtx requested during a calibration run -- ignoring");
                        } else {
                            shared.vtx.lock().unwrap().port_state = PortState::Disconnecting;
                            ctx.request_repaint();
                            if let Some(mut link) = vtx.release() {
                                if shared.osd.lock().unwrap().debug_overlay_enabled {
                                    if let Err(e) = link.send_v1(
                                        function::DISPLAYPORT as u8,
                                        &msp::encode_displayport_release(),
                                    ) {
                                        error!(target: "vtx", "failed to release DisplayPort on disconnect: {e}");
                                    }
                                }
                            }
                            displayport_queue.clear();
                            debug!(target: "vtx", "disconnected");
                            {
                                let mut vtx_state = shared.vtx.lock().unwrap();
                                vtx_state.port_state = PortState::Disconnected;
                                vtx_state.last_error = None;
                                vtx_state.status = None;
                                vtx_state.last_seen_at = None;
                                vtx_state.pa_thermal = PaThermalSupport::default();
                            }
                            {
                                let mut osd = shared.osd.lock().unwrap();
                                osd.canvas = None;
                                osd.keepalive_at = None;
                            }
                            *sweep.lock().unwrap() = None;
                        }
                    }

                    Command::ConnectMeter { port, meter_kind } => {
                        if meter.is_wanted() {
                            debug!(target: "meter", "ConnectMeter requested but already connected -- ignoring");
                        } else {
                            {
                                let mut meter_state = shared.meter.lock().unwrap();
                                meter_state.kind = meter_kind;
                                meter_state.update_hz = meter_state
                                    .update_hz
                                    .min(meter_kind.max_update_hz() as f64)
                                    .max(0.01);
                                meter_state.power_history.clear();
                            }
                            match open_meter(&port, &shared) {
                                Ok(link) => {
                                    debug!(target: "meter", "opened {port} ({})", meter_kind.name());
                                    meter.attach(port, link);
                                    meter_schedule.restart(selected_vtx_frequency_mhz(
                                        &vtx_table,
                                        &vtx_selection,
                                    ));
                                    let mut meter_state = shared.meter.lock().unwrap();
                                    meter_state.port_state = PortState::Connecting;
                                    meter_state.last_error = None;
                                }
                                Err(e) => {
                                    error!(target: "meter", "open failed: {e}");
                                    let mut meter_state = shared.meter.lock().unwrap();
                                    meter_state.port_state = PortState::Disconnected;
                                    meter_state.last_error =
                                        Some(format!("Open {port} failed: {e}"));
                                }
                            }
                        }
                    }

                    Command::DisconnectMeter => {
                        if !meter.is_wanted() {
                            debug!(target: "meter", "DisconnectMeter requested but not connected -- ignoring");
                        } else if calibration_running(&sweep) {
                            error!(target: "meter", "DisconnectMeter requested during a calibration run -- ignoring");
                        } else {
                            meter.release();
                            debug!(target: "meter", "disconnected");
                            let mut meter_state = shared.meter.lock().unwrap();
                            meter_state.port_state = PortState::Disconnected;
                            meter_state.last_error = None;
                        }
                    }

                    Command::RefreshCalTable => {
                        if let Some(link) = vtx.link.as_mut() {
                            // Clear before reading, not after: any stale
                            // layout/table state must never linger visible
                            // (or get merged with) whatever the VTX reports
                            // next -- see the UI's re-sync-on-change, which
                            // clears its own local edit buffers in step with
                            // this becoming None/empty.
                            {
                                let mut vtx_state = shared.vtx.lock().unwrap();
                                vtx_state.power_table_layout = None;
                                vtx_state.pa_table = Vec::new();
                            }
                            ctx.request_repaint();
                            match refresh_power_table(link) {
                                Ok((layout, table)) => {
                                    debug!(target: "vtx", "power table refreshed: {} levels, {} freq points, {} PA entries",
                                        layout.power_level_count, layout.freq_point_count, table.len());
                                    let mut vtx_state = shared.vtx.lock().unwrap();
                                    vtx_state.power_table_layout = Some(layout);
                                    vtx_state.pa_table = table;
                                    drop(vtx_state);
                                    if let Some(engine) = sweep.lock().unwrap().as_mut() {
                                        engine.clear_hard_limits();
                                        engine.clear_cell_status();
                                    }
                                }
                                Err(e) => error!(target: "vtx", "power table refresh failed: {e}"),
                            }
                        } else {
                            error!(target: "vtx", "RefreshCalTable requested while disconnected");
                        }
                    }

                    Command::RefreshVtxConfig => {
                        if let Some(link) = vtx.link.as_mut() {
                            match read_vtx_config(link) {
                                Ok(cfg) => {
                                    debug!(target: "vtx", "VTX reports: band={} ch={} freq={} power={} pit={}",
                                        cfg.band, cfg.channel, cfg.frequency_mhz, cfg.power, cfg.pitmode);
                                    shared.vtx.lock().unwrap().config = Some(cfg);
                                }
                                Err(e) => error!(target: "vtx", "config read failed: {e}"),
                            }
                        } else {
                            error!(target: "vtx", "RefreshVtxConfig requested while disconnected");
                        }
                    }

                    Command::PushVtxConfig => {
                        meter_schedule.pending_frequency_mhz =
                            Some(selected_vtx_frequency_mhz(&vtx_table, &vtx_selection));
                        if let Some(link) = vtx.link.as_mut() {
                            let support = shared.table_sync.lock().unwrap().fc_vtx_table_support();
                            let table = vtx_table.lock().unwrap();
                            let payload = vtx_selection
                                .lock()
                                .unwrap()
                                .encode_vtx_config_response(&table, support);
                            drop(table);
                            match link.send_v1(function::VTX_CONFIG as u8, &payload) {
                                Ok(()) => debug!(target: "vtx", "pushed VTX_CONFIG (Save)"),
                                Err(e) => error!(target: "vtx", "failed to push VTX_CONFIG: {e}"),
                            }
                        } else {
                            error!(target: "vtx", "PushVtxConfig requested while disconnected");
                        }
                    }

                    Command::StartSweep {
                        levels,
                        tolerance_pct,
                        warm_up_max_secs,
                        use_ntc,
                    } => {
                        let (vtx_state_now, meter_state_now) = shared.port_states();
                        if vtx_state_now != PortState::Ready || meter_state_now != PortState::Ready
                        {
                            error!(target: "vtx", "StartSweep requested while not fully connected (vtx={:?} meter={:?})",
                                vtx_state_now, meter_state_now);
                        } else {
                            let resumed = {
                                let mut guard = sweep.lock().unwrap();
                                match guard.as_mut() {
                                    Some(engine)
                                        if matches!(
                                            &engine.state,
                                            calibration_engine::EngineState::Manual
                                        ) =>
                                    {
                                        engine.resume_automatic_from_current();
                                        true
                                    }
                                    _ => false,
                                }
                            };
                            if resumed {
                                debug!(target: "vtx", "resumed automatic calibration from current manual position");
                            } else {
                                let pa_table = shared.vtx.lock().unwrap().pa_table.clone();
                                let (meter_kind, prev_update_hz) = {
                                    let meter_state = shared.meter.lock().unwrap();
                                    (meter_state.kind, meter_state.update_hz)
                                };
                                let layout = shared.vtx.lock().unwrap().power_table_layout.clone();
                                let frequencies: Vec<u16> = layout
                                    .as_ref()
                                    .map(|l| l.frequencies_mhz.clone())
                                    .unwrap_or_default();
                                let sign_inverted = layout
                                    .as_ref()
                                    .map(|l| l.dac_sign_inverted)
                                    .unwrap_or(false);

                                let mut target_mw_by_level = std::collections::HashMap::new();
                                for &lvl in &levels {
                                    if let Some(entry) = pa_table.iter().find(|e| e.idx == lvl) {
                                        target_mw_by_level.insert(lvl, entry.m_w);
                                    }
                                }

                                if frequencies.is_empty() {
                                    error!(target: "vtx", "StartSweep: no frequency breakpoints in the PA table -- Refresh it first");
                                } else if levels.is_empty() {
                                    error!(target: "vtx", "StartSweep: no power levels selected");
                                } else {
                                    let mut engine = SweepEngine::new(
                                        levels,
                                        frequencies,
                                        tolerance_pct,
                                        sign_inverted,
                                        target_mw_by_level,
                                        meter_kind.max_update_hz(),
                                        Duration::from_secs(warm_up_max_secs as u64),
                                        use_ntc,
                                    );
                                    engine.start(meter_kind.capability());
                                    let sweep_hz = engine.sweep_hz;
                                    debug!(target: "vtx", "sweep started: {} levels, {} frequencies, tolerance {tolerance_pct}%",
                                    engine.levels.len(), engine.frequencies.len());
                                    {
                                        let mut meter_state = shared.meter.lock().unwrap();
                                        meter_state.pre_sweep_update_hz = Some(prev_update_hz);
                                        meter_state.update_hz = sweep_hz;
                                    }
                                    *sweep.lock().unwrap() = Some(engine);
                                }
                            }
                        }
                    }

                    Command::StartManual {
                        levels,
                        warm_up_max_secs,
                        use_ntc,
                    } => {
                        let (vtx_state_now, meter_state_now) = shared.port_states();
                        if vtx_state_now != PortState::Ready || meter_state_now != PortState::Ready
                        {
                            error!(target: "vtx", "StartManual requested while not fully connected (vtx={:?} meter={:?})",
                                vtx_state_now, meter_state_now);
                        } else {
                            let pa_table = shared.vtx.lock().unwrap().pa_table.clone();
                            let (meter_kind, prev_update_hz) = {
                                let meter_state = shared.meter.lock().unwrap();
                                (meter_state.kind, meter_state.update_hz)
                            };
                            let layout = shared.vtx.lock().unwrap().power_table_layout.clone();
                            let frequencies: Vec<u16> = layout
                                .as_ref()
                                .map(|l| l.frequencies_mhz.clone())
                                .unwrap_or_default();
                            let sign_inverted = layout
                                .as_ref()
                                .map(|l| l.dac_sign_inverted)
                                .unwrap_or(false);

                            let mut target_mw_by_level = std::collections::HashMap::new();
                            for &lvl in &levels {
                                if let Some(entry) = pa_table.iter().find(|e| e.idx == lvl) {
                                    target_mw_by_level.insert(lvl, entry.m_w);
                                }
                            }

                            if frequencies.is_empty() {
                                error!(target: "vtx", "StartManual: no frequency breakpoints in the PA table -- Refresh it first");
                            } else if levels.is_empty() {
                                error!(target: "vtx", "StartManual: no power levels selected");
                            } else {
                                let mut engine = SweepEngine::new(
                                    levels,
                                    frequencies,
                                    10.0,
                                    sign_inverted,
                                    target_mw_by_level,
                                    meter_kind.max_update_hz(),
                                    Duration::from_secs(warm_up_max_secs as u64),
                                    use_ntc,
                                );
                                engine.start_manual(meter_kind.capability());
                                if let Some(&level) = engine.levels.first() {
                                    if let Some(entry) = pa_table.iter().find(|e| e.idx == level) {
                                        if let Some(&mv) = entry.value.first() {
                                            engine.set_manual_dac(mv as i32);
                                        }
                                    }
                                }
                                let sweep_hz = engine.sweep_hz;
                                debug!(target: "vtx", "manual mode started: {} levels, {} frequencies",
                                    engine.levels.len(), engine.frequencies.len());
                                {
                                    let mut meter_state = shared.meter.lock().unwrap();
                                    meter_state.pre_sweep_update_hz = Some(prev_update_hz);
                                    meter_state.update_hz = sweep_hz;
                                }
                                *sweep.lock().unwrap() = Some(engine);
                            }
                        }
                    }

                    Command::SetManualDac { mv } => {
                        if let Some(engine) = sweep.lock().unwrap().as_mut() {
                            engine.set_manual_dac(mv);
                        }
                    }

                    Command::ManualNext => {
                        let detector_mv = {
                            shared
                                .vtx
                                .lock()
                                .unwrap()
                                .status
                                .as_ref()
                                .map(|v| v.detector_mv)
                                .unwrap_or(0)
                        };
                        let next_pos = {
                            let mut guard = sweep.lock().unwrap();
                            guard
                                .as_mut()
                                .and_then(|engine| engine.manual_next(detector_mv))
                        };
                        if let Some((level, freq_idx)) = next_pos {
                            let pa_table = shared.vtx.lock().unwrap().pa_table.clone();
                            if let Some(entry) = pa_table.iter().find(|e| e.idx == level) {
                                if let Some(&mv) = entry.value.get(freq_idx) {
                                    if let Some(engine) = sweep.lock().unwrap().as_mut() {
                                        engine.set_manual_dac(mv as i32);
                                    }
                                }
                            }
                        }
                    }

                    Command::SetPaBoost { on } => {
                        if let Some(engine) = sweep.lock().unwrap().as_mut() {
                            engine.set_pa_boost(on);
                        }
                    }

                    Command::ConfirmFrequency => {
                        if let Some(engine) = sweep.lock().unwrap().as_mut() {
                            engine.confirm_frequency();
                            debug!(target: "vtx", "frequency change confirmed by user");
                        }
                    }

                    Command::AbortSweep => {
                        if let Some(engine) = sweep.lock().unwrap().as_mut() {
                            engine.abort();
                        }
                        let mut meter_state = shared.meter.lock().unwrap();
                        if let Some(prev) = meter_state.pre_sweep_update_hz.take() {
                            meter_state.update_hz = prev;
                        }
                    }
                    Command::SkipMultiple { count } => {
                        let next_pos = {
                            let mut guard = sweep.lock().unwrap();
                            guard
                                .as_mut()
                                .and_then(|engine| engine.skip_multiple(count))
                        };
                        if let Some((level, freq_idx)) = next_pos {
                            let pa_table = shared.vtx.lock().unwrap().pa_table.clone();
                            if let Some(entry) = pa_table.iter().find(|e| e.idx == level) {
                                if let Some(&mv) = entry.value.get(freq_idx) {
                                    if let Some(engine) = sweep.lock().unwrap().as_mut() {
                                        engine.set_manual_dac(mv as i32);
                                    }
                                }
                            }
                        }
                    }

                    Command::SendCalTableToVtx => {
                        if let Some(link) = vtx.link.as_mut() {
                            let pa_table = shared.vtx.lock().unwrap().pa_table.clone();
                            match send_and_verify_pa_entries(link, &pa_table) {
                                Ok((confirmed_table, failed)) => {
                                    if failed.is_empty() {
                                        debug!(target: "vtx", "sent and confirmed {} calibration table entries", pa_table.len());
                                    } else {
                                        error!(target: "vtx", "calibration data for levels {failed:?} did not confirm on the VTX -- send was lost in transit, try again");
                                    }
                                    shared.vtx.lock().unwrap().pa_table = confirmed_table;
                                }
                                Err(e) => {
                                    error!(target: "vtx", "calibration table readback failed: {e}")
                                }
                            }
                        } else {
                            error!(target: "vtx", "SendCalTableToVtx requested while disconnected");
                        }
                    }

                    Command::EraseCalibration => {
                        if let Some(link) = vtx.link.as_mut() {
                            match link.send_v2(function::SET_PACALTABLE, Some(&[0xFFu8])) {
                                Ok(_) => {
                                    debug!(target: "vtx", "sent calibration reset-to-defaults");
                                    match refresh_power_table(link) {
                                        Ok((layout, table)) => {
                                            debug!(target: "vtx", "power table refreshed after erase: {} levels, {} freq points, {} PA entries",
                                                layout.power_level_count, layout.freq_point_count, table.len());
                                            let mut vtx_state = shared.vtx.lock().unwrap();
                                            vtx_state.power_table_layout = Some(layout);
                                            vtx_state.pa_table = table;
                                            drop(vtx_state);
                                            if let Some(engine) = sweep.lock().unwrap().as_mut() {
                                                engine.clear_hard_limits();
                                                engine.clear_cell_status();
                                            }
                                        }
                                        Err(e) => {
                                            error!(target: "vtx", "power table refresh after erase failed: {e}")
                                        }
                                    }
                                }
                                Err(e) => {
                                    error!(target: "vtx", "failed to send calibration reset: {e}")
                                }
                            }
                        } else {
                            error!(target: "vtx", "EraseCalibration requested while disconnected");
                        }
                    }

                    Command::SetPowerTableLayout {
                        power_level_count,
                        frequencies_mhz,
                        level_overrides,
                    } => {
                        if let Some(link) = vtx.link.as_mut() {
                            let payload = msp::encode_set_power_table_layout(
                                power_level_count,
                                &frequencies_mhz,
                            );
                            match link.send_v2(function::SET_VTX_POWER_TABLE_LAYOUT, Some(&payload))
                            {
                                Ok(()) => {
                                    debug!(target: "vtx", "sent power table layout: {power_level_count} levels, {} freq points",
                                        frequencies_mhz.len());
                                    // Firmware applies this to RAM and marks
                                    // it dirty immediately (see
                                    // vtx_power_levels.c), so this read-back
                                    // is fast even though the EEPROM write
                                    // it kicks off in the background is not
                                    // -- layout_dirty will likely still be
                                    // true here, and the poll-while-dirty
                                    // loop below picks up "write finished"
                                    // once it clears, same as any other
                                    // refresh.
                                    match refresh_power_table(link) {
                                        Ok((_layout, mut table)) => {
                                            // Reapply pending mW/Boost/RTC6705
                                            // edits, plus any calibration
                                            // cells whose (mW, frequency)
                                            // pairing survived the change, on
                                            // top of the freshly-reset table
                                            // -- every other cell keeps
                                            // THIS read's (post-reset)
                                            // value/detector, never something
                                            // stale from before the reset.
                                            let mut to_send = Vec::new();
                                            for ov in &level_overrides {
                                                if let Some(entry) =
                                                    table.iter_mut().find(|e| e.idx == ov.idx)
                                                {
                                                    entry.m_w = ov.m_w;
                                                    entry.ext_pa_enable = ov.ext_pa_enable;
                                                    entry.rtc6705_level = ov.rtc6705_level;
                                                    for (i, cell) in ov.cells.iter().enumerate() {
                                                        if let Some((value_mv, detector_mv)) = cell
                                                        {
                                                            if let Some(v) = entry.value.get_mut(i)
                                                            {
                                                                *v = *value_mv;
                                                            }
                                                            if let Some(d) =
                                                                entry.detector.get_mut(i)
                                                            {
                                                                *d = *detector_mv;
                                                            }
                                                        }
                                                    }
                                                    to_send.push(entry.clone());
                                                }
                                            }

                                            match send_and_verify_pa_entries(link, &to_send) {
                                                Ok((_confirmed, failed)) => {
                                                    if !failed.is_empty() {
                                                        error!(target: "vtx", "level overrides for {failed:?} did not confirm on the VTX after the layout reset");
                                                    }
                                                }
                                                Err(e) => {
                                                    error!(target: "vtx", "failed to verify level overrides after layout set: {e}")
                                                }
                                            }
                                            match refresh_power_table(link) {
                                                Ok((layout, table)) => {
                                                    let mut vtx_state = shared.vtx.lock().unwrap();
                                                    vtx_state.power_table_layout = Some(layout);
                                                    vtx_state.pa_table = table;
                                                    drop(vtx_state);
                                                    if let Some(engine) =
                                                        sweep.lock().unwrap().as_mut()
                                                    {
                                                        engine.clear_hard_limits();
                                                        engine.clear_cell_status();
                                                    }
                                                }
                                                Err(e) => {
                                                    error!(target: "vtx", "power table refresh after reapplying level fields failed: {e}")
                                                }
                                            }
                                        }
                                        Err(e) => {
                                            error!(target: "vtx", "power table refresh after layout set failed: {e}")
                                        }
                                    }
                                }
                                Err(e) => {
                                    error!(target: "vtx", "failed to send power table layout: {e}")
                                }
                            }
                        } else {
                            error!(target: "vtx", "SetPowerTableLayout requested while disconnected");
                        }
                    }

                    Command::SetLevelFields(entry) => {
                        if let Some(link) = vtx.link.as_mut() {
                            let idx = entry.idx;
                            let payload = msp::encode_pa_calibration(&entry);
                            match link.send_v2(function::SET_PACALTABLE, Some(&payload)) {
                                Ok(()) => {
                                    debug!(target: "vtx", "sent updated level {idx} fields");
                                    match read_pa_table(link) {
                                        Ok(table) => shared.vtx.lock().unwrap().pa_table = table,
                                        Err(e) => {
                                            error!(target: "vtx", "PA table read after level update failed: {e}")
                                        }
                                    }
                                }
                                Err(e) => {
                                    error!(target: "vtx", "failed to send level {idx} update: {e}")
                                }
                            }
                        } else {
                            error!(target: "vtx", "SetLevelFields requested while disconnected");
                        }
                    }

                    Command::SetPaThermalLimit(limit) => {
                        if let Some(link) = vtx.link.as_mut() {
                            let payload = msp::encode_set_pa_thermal_config(limit);
                            match link.send_v2(function::SET_PA_THERMAL_CONFIG, Some(&payload)) {
                                Ok(()) => {
                                    debug!(target: "vtx", "sent PA thermal limit. limit: {limit}");
                                    // The firmware persists the limit with the
                                    // power table's deferred EEPROM write, whose
                                    // dirty flag only the layout reports; once it
                                    // is seen set, the poll-while-dirty loop
                                    // follows it until the write lands.
                                    if let Err(e) =
                                        link.send_v2(function::VTX_POWER_TABLE_LAYOUT, None)
                                    {
                                        error!(target: "vtx", "failed to request power table layout after setting PA thermal limit. error: {e}");
                                    }
                                }
                                Err(e) => {
                                    error!(target: "vtx", "failed to send PA thermal limit. limit: {limit}, error: {e}")
                                }
                            }
                        } else {
                            error!(target: "vtx", "SetPaThermalLimit requested while disconnected. limit: {limit}");
                        }
                    }
                }
                ctx.request_repaint();
            }

            if last_history_trim.elapsed() >= HISTORY_TRIM_INTERVAL {
                last_history_trim = Instant::now();
                let now = start.elapsed().as_secs_f64();
                let (vtx_port, meter_port) = shared.port_states();
                let both_disconnected = vtx_port.is_disconnected() && meter_port.is_disconnected();
                if !both_disconnected {
                    trim_stale_history(&mut shared.meter.lock().unwrap().power_history, now);
                    let mut vtx_state = shared.vtx.lock().unwrap();
                    trim_stale_history(&mut vtx_state.pa_temp_history, now);
                    trim_stale_history(&mut vtx_state.mcu_temp_history, now);
                    trim_stale_history(&mut vtx_state.vbias_mv_history, now);
                    trim_stale_history(&mut vtx_state.detector_mv_history, now);
                    trim_stale_history(&mut vtx_state.pa_enabled_history, now);
                }
                ctx.request_repaint();
            }

            let vtx_responding = vtx.is_responding();
            if let Some(link) = vtx.link.as_mut() {
                if last_status_query.elapsed() >= VTX_STATUS_QUERY_INTERVAL && link.can_send_now() {
                    last_status_query = Instant::now();
                    if let Err(e) = link.send_v2(function::PACALIBRATION, None) {
                        error!(target: "vtx", "failed to send status query: {e}");
                    }
                    let mut vtx_state = shared.vtx.lock().unwrap();
                    // Only a VTX that answers other queries can show, by
                    // ignoring these, that its firmware has no throttle.
                    if vtx_responding && vtx_state.pa_thermal.should_poll() {
                        match link.send_v2(function::PA_THERMAL_STATUS, None) {
                            Ok(()) => vtx_state.pa_thermal.record_query_sent(),
                            Err(e) => {
                                error!(target: "vtx", "failed to send PA thermal status query: {e}")
                            }
                        }
                    }
                }
                // While the firmware last told us its EEPROM write is still
                // pending, keep asking -- no timeout/deadline here, just a
                // steady poll cadence until a reply reports layout_dirty
                // cleared (see the VTX_POWER_TABLE_LAYOUT frame handler
                // below, and vtx_power_levels.c's deferred-flush design).
                let layout_dirty = shared
                    .vtx
                    .lock()
                    .unwrap()
                    .power_table_layout
                    .as_ref()
                    .is_some_and(|l| l.layout_dirty);
                if layout_dirty
                    && last_layout_poll.elapsed() >= LAYOUT_POLL_INTERVAL
                    && link.can_send_now()
                {
                    last_layout_poll = Instant::now();
                    if let Err(e) = link.send_v2(function::VTX_POWER_TABLE_LAYOUT, None) {
                        error!(target: "vtx", "failed to poll power table layout: {e}");
                    }
                }
                if last_txrx_log.elapsed() >= TXRX_LOG_INTERVAL {
                    last_txrx_log = Instant::now();
                    let (tx, rx) = link.tx_rx_counts();
                    debug!(target: "vtx", "MSP link: tx={tx} rx={rx}");
                }
                let osd_debug_overlay_enabled = shared.osd.lock().unwrap().debug_overlay_enabled;
                if osd_debug_overlay_enabled {
                    if last_displayport_keepalive.elapsed() >= DISPLAYPORT_KEEPALIVE_INTERVAL
                        && link.can_send_now()
                    {
                        last_displayport_keepalive = Instant::now();
                        if let Err(e) = link.send_v1(
                            function::DISPLAYPORT as u8,
                            &msp::encode_displayport_keepalive(),
                        ) {
                            error!(target: "vtx", "failed to send DisplayPort keepalive: {e}");
                        }
                        shared.osd.lock().unwrap().keepalive_at = Some(format_time_hms());
                    }
                    while link.can_send_now() {
                        let Some(frame) = displayport_queue.pop_front() else {
                            break;
                        };
                        if let Err(e) = link.send_v1(function::DISPLAYPORT as u8, &frame) {
                            error!(target: "vtx", "failed to send DisplayPort frame: {e}");
                            break;
                        }
                    }
                } else if !displayport_queue.is_empty() {
                    displayport_queue.clear();
                }
            }

            let mut pa_calibration_reading: Option<msp::PaCalibrationReading> = None;
            let mut vtx_link_error: Option<String> = None;
            let mut vtx_replied = false;
            if let Some(link) = vtx.link.as_mut() {
                match link.read_frame(Duration::from_millis(20)) {
                    Ok(Some(frame)) => {
                        vtx_replied = true;
                        shared.vtx.lock().unwrap().last_seen_at = Some(format_time_hms());
                        if frame.function == function::VTX_CONFIG && frame.payload.is_empty() {
                            let table = vtx_table.lock().unwrap();
                            let table_empty =
                                table.bands.is_empty() || table.power_levels.is_empty();
                            let (ready, support) = {
                                let sync = shared.table_sync.lock().unwrap();
                                (sync.ready, sync.fc_vtx_table_support())
                            };
                            let advertised_table_empty =
                                support == FcVtxTableSupport::Supported && table_empty;
                            if advertised_table_empty || !ready {
                                debug!(target: "vtx", "VTX_CONFIG query received but not replying (advertised_table_empty={advertised_table_empty}, ready={ready})");
                                drop(table);
                            } else {
                                let response = vtx_selection
                                    .lock()
                                    .unwrap()
                                    .encode_vtx_config_response(&table, support);
                                drop(table);
                                match link.send_v1(function::VTX_CONFIG as u8, &response) {
                                    Ok(()) => {
                                        debug!(target: "vtx", "answered VTX_CONFIG query (acting as FC)");
                                        shared.table_sync.lock().unwrap().synchronized = true;
                                    }
                                    Err(e) => {
                                        error!(target: "vtx", "failed to answer VTX_CONFIG query: {e}");
                                        vtx_link_error = Some(format!("Link error: {e}"));
                                    }
                                }
                            }
                            ctx.request_repaint();
                        } else if frame.function == function::VTX_CONFIG
                            && !frame.payload.is_empty()
                        {
                            match msp::decode_vtx_config(&frame.payload) {
                                Ok(cfg) => {
                                    let previous_frequency_mhz =
                                        selected_vtx_frequency_mhz(&vtx_table, &vtx_selection);
                                    if u32::from(cfg.frequency_mhz) != previous_frequency_mhz {
                                        meter_schedule.pending_frequency_mhz =
                                            Some(u32::from(cfg.frequency_mhz));
                                    }
                                    let mut sel = vtx_selection.lock().unwrap();
                                    sel.selected_band = cfg.band;
                                    sel.selected_channel = cfg.channel;
                                    sel.selected_power = cfg.power;
                                    sel.selected_freq_mhz = cfg.frequency_mhz;
                                    sel.pitmode = cfg.pitmode;
                                    drop(sel);
                                    debug!(target: "vtx", "VTX_CONFIG reply: band={} channel={} power={} freq={}MHz pitmode={}",
                                        cfg.band, cfg.channel, cfg.power, cfg.frequency_mhz, cfg.pitmode);
                                    ctx.request_repaint();
                                }
                                Err(e) => {
                                    error!(target: "vtx", "failed to decode VTX_CONFIG reply: {e}")
                                }
                            }
                        } else if frame.function == function::SET_OSD_CANVAS {
                            if let Some(canvas) = msp::decode_osd_canvas(&frame.payload) {
                                shared.osd.lock().unwrap().canvas = Some(canvas);
                                debug!(target: "vtx", "OSD canvas: {}x{}", canvas.0, canvas.1);
                            }
                        } else if frame.function == function::PACALIBRATION {
                            if let Ok(reading) = msp::decode_pa_calibration_reading(&frame.payload)
                            {
                                let mut vtx_state = shared.vtx.lock().unwrap();
                                let power_mw = vtx_state
                                    .pa_table
                                    .iter()
                                    .find(|e| e.idx == reading.power_level)
                                    .map(|e| e.m_w);
                                let status = VtxStatus {
                                    level: reading.power_level,
                                    power_mw,
                                    boost_on: reading.boost_on,
                                    rtc6705_level: reading.rtc6705_level,
                                    frequency_mhz: reading.frequency_mhz,
                                    vbias_mv: reading.vbias_mv,
                                    detector_mv: reading.detector_mv,
                                    pid_active: reading.pid_active,
                                    session_active: reading.session_active,
                                    mcu_temp_c: reading.mcu_temp_c,
                                    ntc_raw: reading.ntc_raw,
                                    pa_temp_c: reading.pa_temp_c,
                                };
                                vtx_state.status = Some(status.clone());
                                let elapsed = start.elapsed().as_secs_f64();
                                if let Some(temp_c) = reading.pa_temp_c {
                                    vtx_state.pa_temp_history.push_back((elapsed, temp_c));
                                }
                                if let Some(mcu_temp_c) = reading.mcu_temp_c {
                                    vtx_state.mcu_temp_history.push_back((elapsed, mcu_temp_c));
                                }
                                vtx_state
                                    .vbias_mv_history
                                    .push_back((elapsed, reading.vbias_mv));
                                vtx_state
                                    .detector_mv_history
                                    .push_back((elapsed, reading.detector_mv));
                                if let Some(pa_enabled) = reading.boost_on {
                                    vtx_state
                                        .pa_enabled_history
                                        .push_back((elapsed, pa_enabled));
                                }
                                drop(vtx_state);
                                let osd_debug_overlay_enabled =
                                    shared.osd.lock().unwrap().debug_overlay_enabled;
                                if osd_debug_overlay_enabled && displayport_queue.is_empty() {
                                    displayport_queue.push_back(msp::encode_displayport_clear());
                                    displayport_queue
                                        .extend(build_status_displayport_frames(&status));
                                }
                                debug!(target: "vtx", "status: level={} power_mw={:?} boost_on={:?} rtc6705_level={:?} freq_mhz={:?} vbias_mv={} detector_mv={} pid_active={:?} session_active={:?} mcu_temp_c={:?} ntc_raw={:?} pa_temp_c={:?}",
                                    reading.power_level, power_mw, reading.boost_on, reading.rtc6705_level,
                                    reading.frequency_mhz, reading.vbias_mv, reading.detector_mv,
                                    reading.pid_active, reading.session_active, reading.mcu_temp_c, reading.ntc_raw, reading.pa_temp_c);
                                pa_calibration_reading = Some(reading);
                            }
                        } else if frame.function == function::VTX_POWER_TABLE_LAYOUT {
                            // Arrives unprompted (the immediate ACK to a SET,
                            // sent before the firmware persists anything --
                            // see vtx_power_levels.c) as well as in reply to
                            // our own periodic poll below. No blocking wait
                            // anywhere in this path: layout_dirty tells the
                            // UI whether the EEPROM write is still pending.
                            match msp::decode_power_table_layout(&frame.payload) {
                                Ok(layout) => {
                                    debug!(target: "vtx", "power table layout: levels {}/{}, freq points {}/{}, dirty={}",
                                        layout.power_level_count, layout.power_level_max,
                                        layout.freq_point_count, layout.freq_point_max, layout.layout_dirty);
                                    shared.vtx.lock().unwrap().power_table_layout = Some(layout);
                                    ctx.request_repaint();
                                }
                                Err(e) => {
                                    error!(target: "vtx", "failed to decode VTX_POWER_TABLE_LAYOUT reply: {e}")
                                }
                            }
                        } else if frame.function == function::PA_THERMAL_STATUS {
                            match msp::decode_pa_thermal_status(&frame.payload) {
                                Ok(status) => {
                                    let mut vtx_state = shared.vtx.lock().unwrap();
                                    if vtx_state.pa_thermal.status() != Some(&status) {
                                        debug!(target: "vtx", "PA thermal status. state: {:?}, source: {:?}, temperature: {}, target limit: {}, active limit: {}",
                                            status.state, status.source, status.source_temperature, status.target_limit, status.active_limit);
                                    }
                                    vtx_state.pa_thermal.record_thermal_status(status);
                                    ctx.request_repaint();
                                }
                                Err(e) => {
                                    error!(target: "vtx", "failed to decode PA_THERMAL_STATUS reply. error: {e}, payload: {:02X?}", frame.payload)
                                }
                            }
                        } else if [
                            function::SET_VTX_CONFIG,
                            function::SET_VTXTABLE_POWERLEVEL,
                            function::SET_VTXTABLE_BAND,
                            function::EEPROM_WRITE,
                        ]
                        .contains(&frame.function)
                        {
                            // The tool doesn't store the VTX's table, but seeing the VTX push it
                            // shows how the VTX reacted to the table state the tool reported.
                            debug!(target: "vtx", "VTX wrote to the FC (not applied), function={}, payload: {:02X?}", frame.function, frame.payload);
                        }
                    }
                    Ok(None) => {}
                    Err(e) => {
                        error!(target: "vtx", "VTX link error, disconnecting: {e}");
                        vtx_link_error = Some(format!("Link error: {e}"));
                    }
                }
            }
            if vtx_replied {
                vtx.mark_seen();
            }
            if let Some(reason) = vtx_link_error {
                vtx.drop_link();
                shared.vtx.lock().unwrap().last_error = Some(reason);
                if let Some(engine) = sweep.lock().unwrap().as_mut() {
                    engine.force_connection_lost(calibration_engine::ConnectionLossReason::Vtx);
                }
            }
            let vtx_ready = vtx.is_responding();
            // Also covers a VTX that is power cycled while its serial port stays open.
            if publish_vtx_port_state(&shared, &vtx) {
                meter_schedule.pending_frequency_mhz =
                    Some(selected_vtx_frequency_mhz(&vtx_table, &vtx_selection));
            }

            if let Some(port) = vtx.port_due_for_reopen() {
                match open_vtx_link(
                    &port,
                    &shared,
                    &vtx_table,
                    &vtx_selection,
                    &mut displayport_queue,
                    &mut last_displayport_keepalive,
                ) {
                    Ok(link) => {
                        debug!(target: "vtx", "reopened {port} after lost communication");
                        vtx.reattach(link);
                    }
                    Err(e) => {
                        debug!(target: "vtx", "reconnect attempt for {port} failed: {e}")
                    }
                }
            }

            let meter_ready = meter.is_responding();
            let meter_command_gap = shared.meter.lock().unwrap().kind.min_command_gap();
            if let Some(link) = vtx.link.as_mut() {
                let (history_snapshot, reading_seq) = {
                    let meter_state = shared.meter.lock().unwrap();
                    (meter_state.power_history.clone(), meter_state.reading_seq)
                };
                let mut sweep_guard = sweep.lock().unwrap();
                if let Some(engine) = sweep_guard.as_mut() {
                    let was_active = engine.is_active();
                    match engine.poll(
                        link,
                        &history_snapshot,
                        reading_seq,
                        pa_calibration_reading,
                        vtx_ready,
                        meter_ready,
                    ) {
                        Ok(_sent) => {}
                        Err(e) => error!(target: "vtx", "sweep step failed: {e}"),
                    }
                    match (
                        engine.pending_meter_frequency,
                        meter.link.as_mut(),
                        meter_schedule.last_command.elapsed() >= meter_command_gap,
                    ) {
                        (Some(freq), None, _) => {
                            engine.pending_meter_frequency = None;
                            error!(target: "meter", "sweep requested set_frequency({freq}) but the power meter isn't connected");
                        }
                        (Some(freq), Some(m), true) => {
                            engine.pending_meter_frequency = None;
                            match m.set_frequency(freq) {
                                Ok(()) => {
                                    debug!(target: "meter", "set_frequency({freq}) requested");
                                    meter.mark_seen();
                                }
                                Err(e) => error!(target: "meter", "set_frequency failed: {e}"),
                            }
                            meter_schedule.last_command = Instant::now();
                        }
                        // Meter present but inside the inter-command gap: retry next iteration.
                        _ => {}
                    }
                    if let Some(result) = engine.pending_result.take() {
                        if result.success {
                            let mut vtx_state = shared.vtx.lock().unwrap();
                            if let Some(entry) = vtx_state
                                .pa_table
                                .iter_mut()
                                .find(|e| e.idx == result.level)
                            {
                                if let Some(vbias_mv) = result.vbias_mv {
                                    if let Some(slot) = entry.value.get_mut(result.freq_idx) {
                                        *slot = vbias_mv;
                                    }
                                }
                                if let Some(det) = result.detector_mv {
                                    if let Some(slot) = entry.detector.get_mut(result.freq_idx) {
                                        *slot = det;
                                    }
                                }
                            }
                        }
                        debug!(target: "vtx", "sweep result: level={} freq_idx={} vbias={:?} det={:?} success={} pa_failure={} not_settled={}",
                            result.level, result.freq_idx, result.vbias_mv, result.detector_mv, result.success, result.pa_failure, result.not_settled);
                    }
                    if was_active && !engine.is_active() {
                        let mut meter_state = shared.meter.lock().unwrap();
                        if let Some(prev) = meter_state.pre_sweep_update_hz.take() {
                            meter_state.update_hz = prev;
                        }
                    }
                    ctx.request_repaint();
                }
            }

            // One serial command to the meter per loop iteration, never closer than
            // `meter_command_gap` to the previous one. Every acknowledged command doubles
            // as an aliveness signal, because a retune can occupy the meter for longer than
            // the response window; `check_alive` only fills in when a read isn't due and
            // the last confirmed contact has gone stale.
            let mut meter_link_lost = false;
            let mut meter_replied = false;
            let meter_contact_stale = !meter.is_responding();
            if let Some(m) = meter.link.as_mut() {
                // A redraw pauses the meter's readings, which automatic calibration relies on.
                m.suppress_screen_redraws(calibration_measuring_automatically(&sweep));
                let read_interval = {
                    let hz = shared.meter.lock().unwrap().update_hz.max(0.01);
                    Duration::from_secs_f64(1.0 / hz).max(meter_command_gap)
                };
                let read_due = meter_schedule.last_read.elapsed() >= read_interval;
                let wanted_external_attenuation_db =
                    shared.meter.lock().unwrap().external_attenuation_db;
                let external_attenuation_changed =
                    m.external_attenuation_db() != wanted_external_attenuation_db;
                let command_allowed = meter_schedule.last_command.elapsed() >= meter_command_gap;
                let frequency_to_apply = meter_schedule
                    .pending_frequency_mhz
                    .filter(|_| command_allowed);
                if let Some(frequency_mhz) = frequency_to_apply {
                    meter_schedule.pending_frequency_mhz = None;
                    // A sweep, including one paused by a VTX reconnect, tunes the meter
                    // to its own calibration frequencies.
                    if m.kind().can_set_frequency() && !calibration_running(&sweep) {
                        match tune_meter_to_vtx_frequency(m, frequency_mhz) {
                            MeterCommandOutcome::Replied => meter_replied = true,
                            MeterCommandOutcome::NoReply => {}
                            MeterCommandOutcome::LinkLost => meter_link_lost = true,
                        }
                        meter_schedule.last_command = Instant::now();
                    }
                } else if command_allowed && external_attenuation_changed {
                    let result = m.set_external_attenuation_db(wanted_external_attenuation_db);
                    meter_schedule.last_command = Instant::now();
                    match result {
                        Ok(()) => {
                            debug!(target: "meter", "External attenuation applied. external_attenuation_db: {wanted_external_attenuation_db:.1}");
                            meter_replied = true;
                        }
                        Err(e) if is_hard_meter_error(&e) => {
                            error!(target: "meter", "power meter link error, disconnecting: {e}");
                            meter_link_lost = true;
                        }
                        Err(e) => {
                            error!(target: "meter", "Failed to apply external attenuation. external_attenuation_db: {wanted_external_attenuation_db:.1}, error: '{e}'")
                        }
                    }
                } else if command_allowed && (read_due || meter_contact_stale) {
                    if read_due {
                        meter_schedule.last_read = Instant::now();
                        let result = m.read_dbm(Duration::from_millis(300));
                        meter_schedule.last_command = Instant::now();
                        match result {
                            Ok(dbm) => {
                                meter_replied = true;
                                let mw = 10f32.powf(dbm / 10.0);
                                debug!(target: "meter", "Power read. dbm: {dbm:.2}, mw: {mw:.6}, external_attenuation_db: {:.1}", m.external_attenuation_db());
                                let elapsed = start.elapsed().as_secs_f64();
                                let mut meter_state = shared.meter.lock().unwrap();
                                meter_state.last_dbm = Some(dbm);
                                meter_state.power_history.push_back((elapsed, mw));
                                meter_state.reading_seq += 1;
                            }
                            Err(e) if is_hard_meter_error(&e) => {
                                error!(target: "meter", "power meter link error, disconnecting: {e}");
                                meter_link_lost = true;
                            }
                            Err(e) => error!(target: "meter", "read failed: {e}"),
                        }
                        ctx.request_repaint();
                    } else {
                        let result = m.check_alive(Duration::from_millis(300));
                        meter_schedule.last_command = Instant::now();
                        match result {
                            Ok(()) => meter_replied = true,
                            Err(e) if is_hard_meter_error(&e) => {
                                error!(target: "meter", "power meter link error, disconnecting: {e}");
                                meter_link_lost = true;
                            }
                            Err(_) => debug!(target: "meter", "alive-check timed out, retrying"),
                        }
                    }
                }
            }
            if meter_replied {
                meter.mark_seen();
            }
            if meter_link_lost {
                meter.drop_link();
                shared.meter.lock().unwrap().last_error =
                    Some("Link error -- reopening the port".to_string());
                if let Some(engine) = sweep.lock().unwrap().as_mut() {
                    engine.force_connection_lost(calibration_engine::ConnectionLossReason::Meter);
                }
            }
            publish_meter_port_state(&shared, &meter);
            publish_meter_reading_rate(&shared, &meter);

            if let Some(port) = meter.port_due_for_reopen() {
                match open_meter(&port, &shared) {
                    Ok(link) => {
                        debug!(target: "meter", "reopened {port} after lost communication");
                        meter.reattach(link);
                        meter_schedule
                            .restart(selected_vtx_frequency_mhz(&vtx_table, &vtx_selection));
                    }
                    Err(e) => {
                        debug!(target: "meter", "reconnect attempt for {port} failed: {e}")
                    }
                }
            }

            std::thread::sleep(Duration::from_millis(10));
        }
    });
}

/// The frequency the tool sets the VTX to, whenever it pushes VTX_CONFIG or answers the VTX's
/// VTX_CONFIG query, and the one the VTX last reported.
fn selected_vtx_frequency_mhz(
    vtx_table: &Mutex<VtxTableConfig>,
    vtx_selection: &Mutex<VtxSelectionState>,
) -> u32 {
    let table = vtx_table.lock().unwrap();
    let frequency_mhz = vtx_selection.lock().unwrap().frequency_mhz(&table);
    u32::from(frequency_mhz)
}

/// Opens the VTX's port and puts the VTX into a known-safe state, the same way whether the user
/// asked for the connection or the worker is reopening a dropped one.
fn open_vtx_link(
    port: &str,
    shared: &SharedHandles,
    vtx_table: &Mutex<VtxTableConfig>,
    vtx_selection: &Mutex<VtxSelectionState>,
    displayport_queue: &mut VecDeque<Vec<u8>>,
    last_displayport_keepalive: &mut Instant,
) -> Result<MspLink> {
    let mut link = MspLink::open(port, 115200)?;
    // A reopened port may be talking to a VTX that has since been reflashed.
    shared.vtx.lock().unwrap().pa_thermal = PaThermalSupport::default();
    let support = shared.table_sync.lock().unwrap().fc_vtx_table_support();
    let payload = calibration_engine::safe_state_payload(
        &vtx_table.lock().unwrap(),
        &vtx_selection.lock().unwrap(),
        support,
    );
    match link.send_v1(function::VTX_CONFIG as u8, &payload) {
        Ok(()) => debug!(target: "vtx", "pushed pitmode-safe VTX_CONFIG on link open"),
        Err(e) => {
            error!(target: "vtx", "failed to push safe-state VTX_CONFIG on link open: {e}")
        }
    }
    if shared.osd.lock().unwrap().debug_overlay_enabled {
        if let Err(e) = link.send_v1(
            function::DISPLAYPORT as u8,
            &msp::encode_displayport_keepalive(),
        ) {
            error!(target: "vtx", "failed to send DisplayPort keepalive on link open: {e}");
        }
        if let Err(e) = link.send_v1(
            function::DISPLAYPORT as u8,
            &msp::encode_displayport_clear(),
        ) {
            error!(target: "vtx", "failed to clear DisplayPort screen on link open: {e}");
        }
        *last_displayport_keepalive = Instant::now();
        {
            let mut osd = shared.osd.lock().unwrap();
            osd.keepalive_at = Some(format_time_hms());
            osd.canvas = None;
        }
        displayport_queue.clear();
    }
    Ok(link)
}

fn open_meter(port: &str, shared: &SharedHandles) -> Result<PowerMeter> {
    let (kind, external_attenuation_db) = {
        let meter_state = shared.meter.lock().unwrap();
        (meter_state.kind, meter_state.external_attenuation_db)
    };
    PowerMeter::open(kind, port, external_attenuation_db)
}

/// Returns whether the VTX has just started replying.
fn publish_vtx_port_state(shared: &SharedHandles, vtx: &DeviceConnection<MspLink>) -> bool {
    let mut vtx_state = shared.vtx.lock().unwrap();
    let previous = vtx_state.port_state;
    let current = vtx.port_state(previous);
    vtx_state.port_state = current;
    let became_ready = current.is_ready() && !previous.is_ready();
    if became_ready {
        vtx_state.last_error = None;
    }
    became_ready
}

fn publish_meter_port_state(shared: &SharedHandles, meter: &DeviceConnection<PowerMeter>) {
    let mut meter_state = shared.meter.lock().unwrap();
    let previous = meter_state.port_state;
    let current = meter.port_state(previous);
    meter_state.port_state = current;
    if current.is_ready() && !previous.is_ready() {
        meter_state.last_error = None;
    }
}

fn publish_meter_reading_rate(shared: &SharedHandles, meter: &DeviceConnection<PowerMeter>) {
    let readings_per_second = meter
        .link
        .as_ref()
        .and_then(PowerMeter::readings_per_second);
    shared.meter.lock().unwrap().readings_per_second = readings_per_second;
}

enum MeterCommandOutcome {
    Replied,
    NoReply,
    LinkLost,
}

fn tune_meter_to_vtx_frequency(meter: &mut PowerMeter, frequency_mhz: u32) -> MeterCommandOutcome {
    match meter.set_frequency(frequency_mhz) {
        Ok(()) => {
            debug!(target: "meter", "Meter tuned to the VTX frequency. frequency_mhz: {frequency_mhz}");
            MeterCommandOutcome::Replied
        }
        Err(e) if is_hard_meter_error(&e) => {
            error!(target: "meter", "power meter link error, disconnecting: {e}");
            MeterCommandOutcome::LinkLost
        }
        Err(e) => {
            error!(target: "meter", "Failed to tune the meter to the VTX frequency. frequency_mhz: {frequency_mhz}, error: '{e}'");
            MeterCommandOutcome::NoReply
        }
    }
}

/// A meter error that means the link is gone (as opposed to a slow reply or a
/// garbled line, which just get logged and retried).
fn is_hard_meter_error(e: &anyhow::Error) -> bool {
    if let Some(io) = e.downcast_ref::<std::io::Error>() {
        return io.kind() != std::io::ErrorKind::TimedOut;
    }
    // Non-IO errors are parse failures on an otherwise-live link, except an
    // explicit end-of-stream from the port.
    e.to_string().contains("closed the connection")
}

fn build_status_displayport_frames(status: &VtxStatus) -> Vec<Vec<u8>> {
    fn row(label: &str, value: String) -> String {
        format!("{label:<10}{value:>18}").to_uppercase()
    }
    let rows = [
        row("Level", status.level.to_string()),
        row(
            "Power mW",
            status
                .power_mw
                .map(|v| format!("{v}mW"))
                .unwrap_or_else(|| "-".to_string()),
        ),
        row(
            "PA",
            status
                .boost_on
                .map(|b| if b { "ON" } else { "OFF" }.to_string())
                .unwrap_or_else(|| "?".to_string()),
        ),
        row(
            "RTC6705",
            status
                .rtc6705_level
                .map(|v| v.to_string())
                .unwrap_or_else(|| "-".to_string()),
        ),
        row(
            "Freq",
            status
                .frequency_mhz
                .map(|v| format!("{v}MHz"))
                .unwrap_or_else(|| "-".to_string()),
        ),
        row("VBIAS", format!("{}mV", status.vbias_mv)),
        row("Vdet", status.detector_mv.to_string()),
        row(
            "PID",
            status
                .pid_active
                .map(|b| if b { "Active" } else { "Idle" }.to_string())
                .unwrap_or_else(|| "?".to_string()),
        ),
        row(
            "Session",
            status
                .session_active
                .map(|b| if b { "Open" } else { "Closed" }.to_string())
                .unwrap_or_else(|| "?".to_string()),
        ),
    ];

    let mut frames: Vec<Vec<u8>> = rows
        .iter()
        .enumerate()
        .map(|(i, text)| msp::encode_displayport_draw_string((i + 1) as u8, 1, text))
        .collect();
    frames.push(msp::encode_displayport_draw_screen());
    frames
}

fn format_time_hms() -> String {
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    let (h, m, s) = ((secs / 3600) % 24, (secs / 60) % 60, secs % 60);
    format!("{h:02}:{m:02}:{s:02}")
}

fn trim_stale_history<T>(history: &mut VecDeque<(f64, T)>, now: f64) {
    while let Some(&(t, _)) = history.front() {
        if now - t > HISTORY_WINDOW_SECS {
            history.pop_front();
        } else {
            break;
        }
    }
}

fn read_pa_table(link: &mut MspLink) -> Result<Vec<msp::PaCalibration>> {
    link.send_v2(function::PACALTABLE, None)?;
    debug!(target: "vtx", "sent PACALTABLE request");
    let mut entries = Vec::new();
    let quiet_period = Duration::from_millis(300);
    let mut deadline = Instant::now() + quiet_period;
    loop {
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            break;
        }
        match link.read_frame(remaining)? {
            Some(frame) if frame.function == function::SET_PACALTABLE => {
                let entry = msp::decode_pa_calibration(&frame.payload)?;
                debug!(target: "vtx", "received level {} ({} mW)", entry.idx, entry.m_w);
                entries.push(entry);
                deadline = Instant::now() + quiet_period;
            }
            Some(frame) => {
                // Not a PACALTABLE entry -- e.g. RC/STATUS polling from a
                // real FC sharing this link, which arrives continuously
                // and forever. Deliberately does NOT reset the deadline:
                // doing so turns "wait for silence" into "wait until the
                // FC also stops talking", which is never -- this
                // collection must stay bounded by quiet time since the
                // LAST PACALTABLE entry (or since the request, if none
                // arrive at all), not by unrelated traffic on the wire.
                debug!(target: "vtx", "ignored frame while collecting PACALTABLE, function=0x{:04x}", frame.function);
            }
            None => break,
        }
    }
    Ok(entries)
}

fn read_power_table_layout(link: &mut MspLink) -> Result<msp::PowerTableLayout> {
    link.send_v2(function::VTX_POWER_TABLE_LAYOUT, None)?;
    debug!(target: "vtx", "sent VTX_POWER_TABLE_LAYOUT request");
    // Fixed deadline, not reset on unrelated traffic -- see read_pa_table()'s
    // doc comment on why resetting on "any frame" is wrong on a link that
    // can carry continuous, indefinite RC/STATUS chatter from a real FC.
    let deadline = Instant::now() + Duration::from_millis(300);
    loop {
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            anyhow::bail!("no VTX_POWER_TABLE_LAYOUT response within timeout");
        }
        match link.read_frame(remaining)? {
            Some(frame) if frame.function == function::VTX_POWER_TABLE_LAYOUT => {
                let layout = msp::decode_power_table_layout(&frame.payload)?;
                debug!(target: "vtx", "power table layout: levels {}/{}, freq points {}/{}, dirty={}",
                    layout.power_level_count, layout.power_level_max,
                    layout.freq_point_count, layout.freq_point_max, layout.layout_dirty);
                return Ok(layout);
            }
            Some(frame) => {
                debug!(target: "vtx", "ignored frame while awaiting power table layout, function=0x{:04x}", frame.function);
            }
            None => anyhow::bail!("no VTX_POWER_TABLE_LAYOUT response within timeout"),
        }
    }
}

/// Reads the power-table layout, then (only once that's fully in hand)
/// the PA calibration table -- two separate, non-overlapping
/// request/response turnarounds, never racing each other for the same
/// incoming frames. Callers apply the result to shared state in a single
/// lock, so the UI never observes a half-updated snapshot (layout from
/// one moment, PA table from another).
fn refresh_power_table(
    link: &mut MspLink,
) -> Result<(msp::PowerTableLayout, Vec<msp::PaCalibration>)> {
    let layout = read_power_table_layout(link)?;
    let table = read_pa_table(link)?;
    Ok((layout, table))
}

const SEND_AND_VERIFY_MAX_ATTEMPTS: u32 = 3;

/// Sends each of `entries` via SET_PACALTABLE, paced by
/// `calibration_engine::SEND_INTERVAL` between sends -- back-to-back with
/// no gap and no verification can silently lose one on the wire, since
/// `send_v2()` returning `Ok` only means the bytes were written to the
/// serial port, not that the VTX received or applied them. After sending
/// a batch, reads the table back and retries only whichever entries
/// didn't confirm, up to `SEND_AND_VERIFY_MAX_ATTEMPTS` times. Returns the
/// actual, confirmed table state as read back from the VTX (which may
/// still diverge from `entries` for anything that never confirmed) and
/// the idxs of any entries that never confirmed.
fn send_and_verify_pa_entries(
    link: &mut MspLink,
    entries: &[msp::PaCalibration],
) -> Result<(Vec<msp::PaCalibration>, Vec<u8>)> {
    let mut pending: Vec<msp::PaCalibration> = entries.to_vec();
    let mut confirmed_table: Vec<msp::PaCalibration> = entries.to_vec();
    for attempt in 1..=SEND_AND_VERIFY_MAX_ATTEMPTS {
        if pending.is_empty() {
            break;
        }
        debug!(target: "vtx", "sending {} calibration table entries to VTX (attempt {attempt}/{SEND_AND_VERIFY_MAX_ATTEMPTS})", pending.len());
        for entry in &pending {
            let payload = msp::encode_pa_calibration(entry);
            if let Err(e) = link.send_v2(function::SET_PACALTABLE, Some(&payload)) {
                error!(target: "vtx", "failed to send level {} calibration: {e}", entry.idx);
            }
            std::thread::sleep(calibration_engine::SEND_INTERVAL);
        }
        confirmed_table = read_pa_table(link)?;
        pending.retain(|sent| {
            !confirmed_table
                .iter()
                .any(|c| c.idx == sent.idx && c == sent)
        });
    }
    let failed: Vec<u8> = pending.iter().map(|e| e.idx).collect();
    Ok((confirmed_table, failed))
}

const VTX_CONFIG_REPLY_TIMEOUT: Duration = Duration::from_millis(300);

fn read_vtx_config(link: &mut MspLink) -> Result<msp::VtxConfig> {
    link.send_v1(function::VTX_CONFIG as u8, &[])?;
    debug!(target: "vtx", "sent VTX_CONFIG query");
    // Fixed deadline from the send, NOT reset on unrelated traffic: this
    // link can carry continuous, indefinite RC/STATUS chatter from a real
    // FC (see read_pa_table()'s doc comment on the same point), so
    // resetting on "any frame" would mean "wait until that FC also stops
    // talking" -- i.e. never.
    let deadline = Instant::now() + VTX_CONFIG_REPLY_TIMEOUT;
    loop {
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            anyhow::bail!("no VTX_CONFIG response within timeout");
        }
        match link.read_frame(remaining)? {
            Some(frame) if frame.function == function::VTX_CONFIG && !frame.payload.is_empty() => {
                return msp::decode_vtx_config(&frame.payload);
            }
            Some(frame) => {
                debug!(target: "vtx", "ignored frame while awaiting VTX_CONFIG, function=0x{:04x}", frame.function);
            }
            None => anyhow::bail!("no VTX_CONFIG response within timeout"),
        }
    }
}
