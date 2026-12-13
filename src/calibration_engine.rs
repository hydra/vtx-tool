use crate::msp::{self, function, MspCommandKind, MspLink};
use crate::power_meter::{nearest_band, FrequencyCapability};
use crate::vtxtable::{FcVtxTableSupport, VtxSelectionState, VtxTableConfig};
use log::debug;
use std::collections::{HashMap, VecDeque};
use std::time::{Duration, Instant};

fn power_up_step(sign_inverted: bool) -> i32 {
    if sign_inverted {
        -1
    } else {
        1
    }
}

fn coarse_ramp_start_vbias_mv(sign_inverted: bool, bound_lo: i32, bound_hi: i32) -> i32 {
    let up = power_up_step(sign_inverted);
    if up > 0 {
        (bound_lo + COARSE_RAMP_START_MARGIN_MV).min(bound_hi)
    } else {
        (bound_hi - COARSE_RAMP_START_MARGIN_MV).max(bound_lo)
    }
}

fn rolling_average_since(
    history: &VecDeque<(f64, f32)>,
    since_secs: f64,
    window_secs: f64,
) -> Option<f32> {
    let now = history.back()?.0;
    let window_start = (now - window_secs).max(since_secs);
    if now - window_start < window_secs - 0.01 {
        return None;
    }
    let (sum, count) = history
        .iter()
        .rev()
        .take_while(|(t, _)| *t >= window_start)
        .fold((0.0f32, 0u32), |(s, c), (_, mw)| (s + mw, c + 1));
    if count == 0 {
        None
    } else {
        Some(sum / count as f32)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SweepOp {
    ScanPa,
    ScanDetector,
}

impl SweepOp {
    fn label(self) -> &'static str {
        match self {
            SweepOp::ScanPa => "ScanPa",
            SweepOp::ScanDetector => "ScanDetector",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum LevelStatus {
    Pending,
    InProgress(String),
    Done,
    Aborted,
    Skipped,
    PaFailure,
    NotSettled,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CellStatus {
    Default,
    Calibrated,
    Current,
    LimitHit,
    Uncalibrated,
    Skipped,
    Manual,
    PaFailure,
    NotSettled,
}

enum ScanPaOutcome {
    Success,
    Uncalibrated,
    PaFailure,
    NotSettled,
}

pub(crate) struct SampleWait {
    start_seq: u64,
    needed: usize,
    skip_first: usize,
}

impl SampleWait {
    fn new(current_seq: u64, needed: usize, skip_first: usize) -> Self {
        Self {
            start_seq: current_seq,
            needed,
            skip_first,
        }
    }

    fn ready(&self, current_seq: u64) -> bool {
        current_seq >= self.start_seq + self.needed as u64
    }

    fn average(&self, history: &VecDeque<(f64, f32)>) -> f32 {
        let take = self.needed - self.skip_first;
        let sum: f32 = history.iter().rev().take(take).map(|&(_, mw)| mw).sum();
        sum / take.max(1) as f32
    }
}

// The firmware's MSP_SET_PACALIBRATION treats a vbias of 0mV as "leave the DAC
// unchanged", so 0mV can never be written; 1mV is the lowest settable value.
pub const DAC_MIN_MV: i32 = 1;
pub const DAC_MAX_MV: i32 = 3300;

const COARSE_RAMP_START_MARGIN_MV: i32 = 0;
const COARSE_RAMP_STEP_MV: i32 = 25;
const PA_FAILURE_WINDOW_SECS: f64 = 3.0;
const PA_FAILURE_DROP_FRACTION: f32 = 0.03;
const FINE_SETTLE_DELAY: Duration = Duration::from_secs(2);
const PA_FAILURE_GRACE_DURATION: Duration = Duration::from_secs(15);
const BOOST_ENABLE_SETTLE_DELAY: Duration = Duration::from_secs(2);
const SETTLE_BELOW_TARGET_TIMEOUT: Duration = Duration::from_secs(60);
const HEARTBEAT_TIMEOUT: Duration = Duration::from_millis(500);
const HEARTBEAT_BACKOFF_MV: i32 = 50;
const PINNED_LIMIT: u32 = 5;

pub(crate) const SEND_INTERVAL: Duration = Duration::from_millis(100);

const SCAN_PA_SAMPLE_COUNT: usize = 4;
const DETECTOR_BACKOFF_SAMPLE_COUNT: usize = 1;
const DETECTOR_BRACKET_SAMPLE_COUNT: usize = 10;
const DETECTOR_BRACKET_SKIP_FIRST: usize = 5;
const DETECTOR_BRACKET_SEED_STEP_MV: i32 = 4;
const DETECTOR_BRACKET_CONVERGE_MV: i32 = 3;

// Once, before the first calibration point, enable the PA at its LOWEST power
// setting and hold it there until its temperature stops climbing. Calibrating a
// cold PA produces bias/detector points that no longer hold once it self-heats to
// its running temperature. Never drive the PA hard for this -- running it at
// maximum can destroy the hardware, and its own quiescent dissipation while
// enabled is enough to reach a stable operating temperature.
const WARM_UP_TEMP_SAMPLE_INTERVAL: Duration = Duration::from_millis(250);
// The overall soak ceiling is user-configurable (SweepEngine.warm_up_max,
// see the "Warm-up timeout" setting in calibration.rs) -- these bound and
// seed that setting, kept here since this module owns warm-up semantics.
pub const WARM_UP_MAX_DURATION_DEFAULT_SECS: u32 = 120;
pub const WARM_UP_MAX_DURATION_MIN_SECS: u32 = 15;
pub const WARM_UP_MAX_DURATION_MAX_SECS: u32 = 120;
// A well-placed NTC near the PA tracks junction temperature closely, so a short
// flat window is enough. MCU temperature is always available but lags and moves
// slowly, so it only earns an early exit after a longer minimum soak; with no
// sensor at all we fall back to a fixed timed soak.
const WARM_UP_BLIND_DURATION: Duration = Duration::from_secs(45);
const WARM_UP_PA_MIN_DURATION: Duration = Duration::from_secs(8);
const WARM_UP_PA_STABLE_WINDOW: Duration = Duration::from_secs(6);
const WARM_UP_PA_STABLE_DELTA_C: f32 = 0.8;
const WARM_UP_MCU_MIN_DURATION: Duration = Duration::from_secs(30);
const WARM_UP_MCU_STABLE_WINDOW: Duration = Duration::from_secs(20);
const WARM_UP_MCU_STABLE_DELTA_C: f32 = 0.6;

fn plausible_temp_c(temp: Option<f32>) -> Option<f32> {
    temp.filter(|t| t.is_finite() && (-40.0..=150.0).contains(t))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ThermalProbe {
    Pa,
    Mcu,
    None,
}

impl ThermalProbe {
    fn select(pa_temp_c: Option<f32>, mcu_temp_c: Option<f32>, use_ntc: bool) -> Self {
        if use_ntc && plausible_temp_c(pa_temp_c).is_some() {
            ThermalProbe::Pa
        } else if plausible_temp_c(mcu_temp_c).is_some() {
            ThermalProbe::Mcu
        } else {
            ThermalProbe::None
        }
    }

    fn rank(self) -> u8 {
        match self {
            ThermalProbe::None => 0,
            ThermalProbe::Mcu => 1,
            ThermalProbe::Pa => 2,
        }
    }

    fn sample(self, pa_temp_c: Option<f32>, mcu_temp_c: Option<f32>) -> Option<f32> {
        match self {
            ThermalProbe::Pa => plausible_temp_c(pa_temp_c),
            ThermalProbe::Mcu => plausible_temp_c(mcu_temp_c),
            ThermalProbe::None => None,
        }
    }

    fn min_soak(self) -> Duration {
        match self {
            ThermalProbe::Pa => WARM_UP_PA_MIN_DURATION,
            ThermalProbe::Mcu => WARM_UP_MCU_MIN_DURATION,
            ThermalProbe::None => WARM_UP_BLIND_DURATION,
        }
    }

    fn stable_window(self) -> Duration {
        match self {
            ThermalProbe::Mcu => WARM_UP_MCU_STABLE_WINDOW,
            _ => WARM_UP_PA_STABLE_WINDOW,
        }
    }

    fn stable_delta_c(self) -> f32 {
        match self {
            ThermalProbe::Mcu => WARM_UP_MCU_STABLE_DELTA_C,
            _ => WARM_UP_PA_STABLE_DELTA_C,
        }
    }

    fn label(self) -> &'static str {
        match self {
            ThermalProbe::Pa => "PA-NTC",
            ThermalProbe::Mcu => "MCU-temp",
            ThermalProbe::None => "timed",
        }
    }
}

fn warm_up_settled(
    st: &WarmUpState,
    elapsed: Duration,
    max_duration: Duration,
) -> Option<&'static str> {
    if elapsed >= max_duration {
        return Some("max soak time");
    }
    if st.probe == ThermalProbe::None {
        return (elapsed >= WARM_UP_BLIND_DURATION).then_some("timed soak, no sensor");
    }
    if elapsed < st.probe.min_soak() {
        return None;
    }
    let window = st.probe.stable_window();
    let now = Instant::now();
    let spans_window = st
        .temps
        .front()
        .is_some_and(|&(t, _)| now.duration_since(t) >= window);
    if !spans_window {
        return None;
    }
    let cutoff = now.checked_sub(window).unwrap_or(now);
    let (mut lo, mut hi) = (f32::INFINITY, f32::NEG_INFINITY);
    for &(t, temp) in &st.temps {
        if t >= cutoff {
            lo = lo.min(temp);
            hi = hi.max(temp);
        }
    }
    (hi.is_finite() && hi - lo <= st.probe.stable_delta_c()).then_some("temperature flattened")
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResumeMode {
    Automatic,
    Manual,
}

pub(crate) enum ScanPaPhase {
    Settle,
    CoarseRamp,
    Fine,
}

pub(crate) struct ScanPaState {
    phase: ScanPaPhase,
    vbias_mv: i32,
    wait: Option<SampleWait>,
    settle_started_instant: Option<Instant>,
    settle_timed_out: bool,
    coarse_steps_taken: u32,
    last_below_target: Option<(i32, f32)>,
    coarse_step_mv: i32,
    fine_bound_mv: Option<i32>,
    fine_started_at_secs: Option<f64>,
    fine_highest_avg_mw: Option<f32>,
    fine_settle_until: Option<Instant>,
    fine_started_instant: Option<Instant>,
}

pub(crate) enum ScanDetectorPhase {
    Backoff,
    Bracket,
}

#[derive(Clone, Copy)]
struct BracketPoint {
    vbias_mv: i32,
    avg_mw: f32,
    detector_mv: u16,
}

pub(crate) struct ScanDetectorState {
    phase: ScanDetectorPhase,
    vbias_mv: i32,
    wait: Option<SampleWait>,
    below: Option<BracketPoint>,
    above: Option<BracketPoint>,
    pinned_count: u32,
    last_reading: Option<msp::PaCalibrationReading>,
}

pub(crate) struct WarmUpState {
    level: u8,
    vbias_mv: i32,
    started: Instant,
    probe: ThermalProbe,
    temps: VecDeque<(Instant, f32)>,
}

pub(crate) enum AutomaticStep {
    EnteringPoint,
    WarmUp(WarmUpState),
    ScanPa(ScanPaState),
    ScanDetector(ScanDetectorState),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConnectionLossReason {
    Vtx,
    Meter,
    Both,
}

pub enum EngineState {
    Idle,
    AwaitingFreqConfirm {
        freq_mhz: u16,
        resume: ResumeMode,
    },
    Automatic(AutomaticStep),
    Manual,
    ConnectionLost {
        level: u8,
        freq_mhz: u16,
        vbias_mv_at_loss: i32,
        reason: ConnectionLossReason,
        resume: ResumeMode,
    },
}

pub struct SweepResult {
    pub level: u8,
    pub freq_idx: usize,
    pub vbias_mv: Option<u16>,
    pub detector_mv: Option<u16>,
    pub success: bool,
    pub pa_failure: bool,
    pub not_settled: bool,
}

pub struct CurrentStep {
    pub level: u8,
    pub freq_idx: usize,
    pub vbias_mv: Option<i32>,
    pub detector_mv: Option<i32>,
    pub cal_is_current: bool,
    pub det_is_current: bool,
}

pub struct StepDebugInfo {
    pub scan_phase: String,
    pub drop_detector_active: bool,
    pub fine_bound_mv: Option<i32>,
    pub fine_highest_avg_mw: Option<f32>,
    pub detector: Option<DetectorDebugInfo>,
}

pub struct DetectorDebugInfo {
    pub phase: &'static str,
    pub below: Option<(f32, u16)>,
    pub above: Option<(f32, u16)>,
    pub pinned_count: u32,
}

pub struct SweepEngine {
    pub levels: Vec<u8>,
    pub frequencies: Vec<u16>,
    pub tolerance_pct: f32,
    pub sign_inverted: bool,
    pub target_mw_by_level: HashMap<u8, u16>,
    pub sweep_hz: f64,
    warm_up_max: Duration,
    use_ntc: bool,

    pub state: EngineState,
    freq_idx: usize,
    level_idx: usize,
    last_send: Instant,

    pub per_level_status: HashMap<u8, LevelStatus>,
    pub cal_cell_status: HashMap<(u8, usize), CellStatus>,
    pub det_cell_status: HashMap<(u8, usize), CellStatus>,
    pub total_steps: usize,
    pub completed_steps: usize,

    pub pending_result: Option<SweepResult>,

    meter_capability: FrequencyCapability,
    last_prompted_band: Option<u32>,
    pending_frequency_push: Option<u16>,
    pub pending_meter_frequency: Option<u32>,

    pub hard_limits: HashMap<u8, i32>,
    pending_sends: VecDeque<PendingSend>,
    unresponsive_since: Option<Instant>,

    pub manual_dac_mv: i32,
    manual_send_pending: bool,
    session_active: bool,
    boost_mode: BoostMode,
    last_boost_on: Option<bool>,
    boost_settle_until: Option<Instant>,
    pa_enable_settle_pending: bool,
    warm_up_pending: bool,
    last_pa_temp_c: Option<f32>,
    last_mcu_temp_c: Option<f32>,
    // Set while re-calibrating the current cell after it hit PA-failure / not-settled;
    // cleared when the sweep moves on, so each cell gets at most one retry.
    current_cell_retried: bool,
}

enum PendingSend {
    SafeState(Vec<u8>),
    CalibrationState,
    RequestVtxConfig,
    DacLow { level: u8, vbias_mv: u16 },
    RestoreBoost { level: u8, boost: BoostMode },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BoostMode {
    Off,
    On,
    Auto,
}

impl BoostMode {
    fn wire_byte(self) -> u8 {
        match self {
            BoostMode::Off => 0,
            BoostMode::On => 1,
            BoostMode::Auto => 2,
        }
    }
}

impl SweepEngine {
    pub fn new(
        levels: Vec<u8>,
        frequencies: Vec<u16>,
        tolerance_pct: f32,
        sign_inverted: bool,
        target_mw_by_level: HashMap<u8, u16>,
        meter_max_hz: u32,
        warm_up_max: Duration,
        use_ntc: bool,
    ) -> Self {
        let mut per_level_status = HashMap::new();
        for &lvl in &levels {
            per_level_status.insert(lvl, LevelStatus::Pending);
        }
        let total_steps = levels.len() * frequencies.len() * 2;
        Self {
            levels,
            frequencies,
            tolerance_pct,
            sign_inverted,
            target_mw_by_level,
            sweep_hz: 10.0_f64.min(meter_max_hz as f64),
            warm_up_max,
            use_ntc,
            state: EngineState::Idle,
            freq_idx: 0,
            level_idx: 0,
            last_send: Instant::now() - SEND_INTERVAL,
            per_level_status,
            cal_cell_status: HashMap::new(),
            det_cell_status: HashMap::new(),
            total_steps,
            completed_steps: 0,
            pending_result: None,
            meter_capability: FrequencyCapability::Manual {
                min_mhz: 0,
                max_mhz: 0,
            },
            last_prompted_band: None,
            pending_frequency_push: None,
            pending_meter_frequency: None,
            hard_limits: HashMap::new(),
            pending_sends: VecDeque::new(),
            unresponsive_since: None,
            manual_dac_mv: DAC_MIN_MV,
            manual_send_pending: false,
            session_active: false,
            boost_mode: BoostMode::Auto,
            last_boost_on: None,
            boost_settle_until: None,
            pa_enable_settle_pending: false,
            warm_up_pending: false,
            last_pa_temp_c: None,
            last_mcu_temp_c: None,
            current_cell_retried: false,
        }
    }

    pub fn progress(&self) -> f32 {
        if self.total_steps == 0 {
            return 1.0;
        }
        self.completed_steps as f32 / self.total_steps as f32
    }

    fn lowest_power_level(&self) -> u8 {
        self.target_mw_by_level
            .iter()
            .min_by_key(|&(_, &mw)| mw)
            .map(|(&lvl, _)| lvl)
            .unwrap_or(self.levels[0])
    }

    pub fn start(&mut self, capability: FrequencyCapability) {
        if self.levels.is_empty() || self.frequencies.is_empty() {
            debug!(target: "vtx", "[sweep] start() called with no levels/frequencies -- not starting");
            self.state = EngineState::Idle;
            return;
        }
        self.freq_idx = 0;
        self.level_idx = 0;
        self.last_prompted_band = None;
        self.meter_capability = capability;
        self.session_active = true;
        self.boost_mode = BoostMode::Auto;
        self.warm_up_pending = true;
        self.current_cell_retried = false;
        debug!(target: "vtx", "[sweep] starting: {} levels {:?}, {} frequencies {:?}, tolerance={}%, sign_inverted={}, sweep_hz={}, meter_capability={:?}",
            self.levels.len(), self.levels, self.frequencies.len(), self.frequencies, self.tolerance_pct, self.sign_inverted, self.sweep_hz, self.meter_capability);
        self.pending_sends.push_back(PendingSend::CalibrationState);
        let first_freq = self.frequencies[0];
        self.begin_frequency(first_freq, ResumeMode::Automatic);
    }

    pub fn start_manual(&mut self, capability: FrequencyCapability) {
        if self.levels.is_empty() || self.frequencies.is_empty() {
            debug!(target: "vtx", "[sweep] start_manual() called with no levels/frequencies -- not starting");
            self.state = EngineState::Idle;
            return;
        }
        self.freq_idx = 0;
        self.level_idx = 0;
        self.last_prompted_band = None;
        self.meter_capability = capability;
        self.manual_send_pending = false;
        self.session_active = true;
        self.boost_mode = BoostMode::Off;
        debug!(target: "vtx", "[sweep] starting manual mode: {} levels {:?}, {} frequencies {:?}, meter_capability={:?}",
            self.levels.len(), self.levels, self.frequencies.len(), self.frequencies, self.meter_capability);
        self.pending_sends.push_back(PendingSend::CalibrationState);
        let first_freq = self.frequencies[0];
        self.begin_frequency(first_freq, ResumeMode::Manual);
    }

    pub fn set_pa_boost(&mut self, on: bool) {
        self.boost_mode = if on { BoostMode::On } else { BoostMode::Off };
        self.manual_send_pending = true;
    }

    pub fn set_manual_dac(&mut self, mv: i32) {
        self.manual_dac_mv = mv.clamp(DAC_MIN_MV, DAC_MAX_MV);
        self.manual_send_pending = true;
    }

    pub fn manual_next(&mut self, detector_mv: u16) -> Option<(u8, usize)> {
        if !matches!(&self.state, EngineState::Manual) {
            return None;
        }
        let level = self.levels[self.level_idx];
        debug!(target: "vtx", "[sweep] manual: level={level} freq={}MHz vbias_mv={} detector_mv={detector_mv}",
            self.frequencies[self.freq_idx], self.manual_dac_mv);
        self.completed_steps += 2;
        self.pending_result = Some(SweepResult {
            level,
            freq_idx: self.freq_idx,
            vbias_mv: Some(self.manual_dac_mv.clamp(DAC_MIN_MV, DAC_MAX_MV) as u16),
            detector_mv: Some(detector_mv),
            success: true,
            pa_failure: false,
            not_settled: false,
        });
        Self::set_cell_status(
            &mut self.cal_cell_status,
            (level, self.freq_idx),
            CellStatus::Manual,
        );
        Self::set_cell_status(
            &mut self.det_cell_status,
            (level, self.freq_idx),
            CellStatus::Manual,
        );
        self.per_level_status.insert(level, LevelStatus::Done);
        self.advance_position()
    }

    fn advance_indices(&mut self) -> Option<bool> {
        if self.level_idx + 1 < self.levels.len() {
            self.level_idx += 1;
            return Some(false);
        }
        if self.freq_idx + 1 >= self.frequencies.len() {
            return None;
        }
        self.level_idx = 0;
        self.freq_idx += 1;
        Some(true)
    }

    fn advance_position(&mut self) -> Option<(u8, usize)> {
        self.current_cell_retried = false;
        let resume = match &self.state {
            EngineState::Manual => ResumeMode::Manual,
            _ => ResumeMode::Automatic,
        };
        let safe_state_payload = self.safe_state_payload_at_current_point();
        match self.advance_indices() {
            None => {
                debug!(target: "vtx", "[sweep] all frequencies complete");
                self.pending_sends
                    .push_back(PendingSend::SafeState(safe_state_payload));
                self.state = EngineState::Idle;
                self.session_active = false;
                self.boost_mode = BoostMode::Auto;
                self.pending_sends.push_back(PendingSend::CalibrationState);
                None
            }
            Some(true) => {
                let next_freq = self.frequencies[self.freq_idx];
                self.begin_frequency(next_freq, resume);
                Some((self.levels[self.level_idx], self.freq_idx))
            }
            Some(false) => {
                self.state = match resume {
                    ResumeMode::Automatic => EngineState::Automatic(AutomaticStep::EnteringPoint),
                    ResumeMode::Manual => EngineState::Manual,
                };
                Some((self.levels[self.level_idx], self.freq_idx))
            }
        }
    }

    pub fn resume_automatic_from_current(&mut self) {
        debug!(target: "vtx", "[sweep] resuming automatic mode from level={:?} freq_idx={}",
            self.levels.get(self.level_idx), self.freq_idx);
        self.manual_send_pending = false;
        self.state = EngineState::Automatic(AutomaticStep::EnteringPoint);
        self.boost_mode = BoostMode::Auto;
        self.pending_sends.push_back(PendingSend::CalibrationState);
        let resume_level = self.levels[self.level_idx];
        self.pending_sends.push_back(PendingSend::RestoreBoost {
            level: resume_level,
            boost: self.boost_after_transition(ResumeMode::Automatic),
        });
    }

    // Automatic calibration needs the PA rail powered (the Auto byte leaves it off),
    // whereas in manual mode the PA must stay however the user last set it.
    fn boost_after_transition(&self, resume: ResumeMode) -> BoostMode {
        match resume {
            ResumeMode::Automatic => BoostMode::On,
            ResumeMode::Manual => self.boost_mode,
        }
    }

    fn begin_frequency(&mut self, freq_mhz: u16, resume: ResumeMode) {
        let not_confirming_state = match resume {
            ResumeMode::Automatic => EngineState::Automatic(AutomaticStep::EnteringPoint),
            ResumeMode::Manual => EngineState::Manual,
        };
        match self.meter_capability.clone() {
            FrequencyCapability::Manual { .. } => {
                self.state = EngineState::AwaitingFreqConfirm { freq_mhz, resume };
            }
            FrequencyCapability::ManualBand { bands_mhz } => {
                let band = nearest_band(&bands_mhz, freq_mhz as u32);
                if Some(band) == self.last_prompted_band {
                    debug!(target: "vtx", "[sweep] {freq_mhz}MHz maps to the same band ({band}MHz) as the last prompt -- skipping prompt");
                    self.state = not_confirming_state;
                    self.pending_frequency_push = Some(freq_mhz);
                } else {
                    self.last_prompted_band = Some(band);
                    self.state = EngineState::AwaitingFreqConfirm { freq_mhz, resume };
                }
            }
            FrequencyCapability::ProgrammableBand { .. }
            | FrequencyCapability::FullyProgrammable { .. } => {
                self.request_meter_retune(freq_mhz);
                self.state = not_confirming_state;
                self.pending_frequency_push = Some(freq_mhz);
            }
        }
    }

    fn request_meter_retune(&mut self, freq_mhz: u16) {
        let meter_freq_mhz = match &self.meter_capability {
            FrequencyCapability::ProgrammableBand { bands_mhz } => {
                nearest_band(bands_mhz, freq_mhz as u32)
            }
            FrequencyCapability::FullyProgrammable { .. } => freq_mhz as u32,
            FrequencyCapability::Manual { .. } | FrequencyCapability::ManualBand { .. } => return,
        };
        debug!(target: "vtx", "[sweep] requesting meter retune to {meter_freq_mhz}MHz (for VTX freq {freq_mhz}MHz)");
        self.pending_meter_frequency = Some(meter_freq_mhz);
    }

    pub fn confirm_frequency(&mut self) {
        if let EngineState::AwaitingFreqConfirm { freq_mhz, resume } = &self.state {
            let (freq_mhz, resume) = (*freq_mhz, *resume);
            debug!(target: "vtx", "[sweep] frequency confirmed, resuming at {freq_mhz}MHz");
            self.state = match resume {
                ResumeMode::Automatic => EngineState::Automatic(AutomaticStep::EnteringPoint),
                ResumeMode::Manual => EngineState::Manual,
            };
            self.pending_frequency_push = Some(freq_mhz);
        }
    }

    pub fn abort(&mut self) {
        debug!(target: "vtx", "[sweep] aborted at level={:?} freq_idx={} ({}/{} steps completed)",
            self.levels.get(self.level_idx), self.freq_idx, self.completed_steps, self.total_steps);
        let safe_state_payload = self.safe_state_payload_at_current_point();
        for status in self.per_level_status.values_mut() {
            if !matches!(status, LevelStatus::Done) {
                *status = LevelStatus::Aborted;
            }
        }
        self.state = EngineState::Idle;
        self.pending_frequency_push = None;
        self.manual_send_pending = false;
        self.warm_up_pending = false;
        self.current_cell_retried = false;
        self.session_active = false;
        self.boost_mode = BoostMode::Auto;
        self.pending_sends.clear();
        self.pending_sends
            .push_back(PendingSend::SafeState(safe_state_payload));
        self.pending_sends.push_back(PendingSend::CalibrationState);
    }

    pub fn skip_multiple(&mut self, count: u32) -> Option<(u8, usize)> {
        if count == 0 {
            return None;
        }
        let resume = match &self.state {
            EngineState::Manual => ResumeMode::Manual,
            EngineState::Automatic(_) => ResumeMode::Automatic,
            _ => return None,
        };
        self.current_cell_retried = false;
        let starting_level = self.levels[self.level_idx];
        debug!(target: "vtx", "[sweep] skip x{count} starting at level={starting_level} freq_idx={} ({}/{} steps completed)",
            self.freq_idx, self.completed_steps, self.total_steps);

        let mut crossed_frequency = false;

        for i in 0..count {
            let level = self.levels[self.level_idx];
            if i == 0 {
                let ops = match &self.state {
                    EngineState::Automatic(AutomaticStep::ScanPa(_)) => {
                        Self::set_cell_status(
                            &mut self.cal_cell_status,
                            (level, self.freq_idx),
                            CellStatus::Skipped,
                        );
                        Self::set_cell_status(
                            &mut self.det_cell_status,
                            (level, self.freq_idx),
                            CellStatus::Skipped,
                        );
                        2
                    }
                    EngineState::Automatic(AutomaticStep::ScanDetector(_)) => {
                        Self::set_cell_status(
                            &mut self.det_cell_status,
                            (level, self.freq_idx),
                            CellStatus::Skipped,
                        );
                        1
                    }
                    EngineState::Automatic(AutomaticStep::EnteringPoint) => 0,
                    EngineState::Manual => {
                        Self::set_cell_status(
                            &mut self.cal_cell_status,
                            (level, self.freq_idx),
                            CellStatus::Skipped,
                        );
                        Self::set_cell_status(
                            &mut self.det_cell_status,
                            (level, self.freq_idx),
                            CellStatus::Skipped,
                        );
                        2
                    }
                    _ => 0,
                };
                self.completed_steps += ops;
            } else {
                Self::set_cell_status(
                    &mut self.cal_cell_status,
                    (level, self.freq_idx),
                    CellStatus::Skipped,
                );
                Self::set_cell_status(
                    &mut self.det_cell_status,
                    (level, self.freq_idx),
                    CellStatus::Skipped,
                );
                self.completed_steps += 2;
            }
            self.per_level_status.insert(level, LevelStatus::Skipped);

            match self.advance_indices() {
                None => {
                    debug!(target: "vtx", "[sweep] skip x{count}: all frequencies complete after {} skips", i + 1);
                    let safe_state_payload = self.safe_state_payload_at_current_point();
                    self.pending_sends
                        .push_back(PendingSend::SafeState(safe_state_payload));
                    self.state = EngineState::Idle;
                    self.session_active = false;
                    self.boost_mode = BoostMode::Auto;
                    self.pending_sends.push_back(PendingSend::CalibrationState);
                    return None;
                }
                Some(crossed) => crossed_frequency |= crossed,
            }
        }

        let (bound_lo, bound_hi) = self.effective_bounds(starting_level);
        let low_mv = coarse_ramp_start_vbias_mv(self.sign_inverted, bound_lo, bound_hi);
        self.pending_sends.push_back(PendingSend::DacLow {
            level: starting_level,
            vbias_mv: low_mv as u16,
        });
        let pitmode_payload = self.safe_state_payload_at_current_point();
        self.pending_sends
            .push_back(PendingSend::SafeState(pitmode_payload));
        let resume_level = self.levels[self.level_idx];
        let restored_boost = self.boost_after_transition(resume);
        self.pending_sends.push_back(PendingSend::RestoreBoost {
            level: resume_level,
            boost: restored_boost,
        });
        debug!(target: "vtx", "[sweep] skip x{count}: safe transition queued (level={starting_level} vbias_mv={low_mv} boost=Off, then pitmode, then boost={restored_boost:?} for level={resume_level}), resuming at level={resume_level} freq_idx={}",
            self.freq_idx);

        if crossed_frequency {
            let freq_mhz = self.frequencies[self.freq_idx];
            self.begin_frequency(freq_mhz, resume);
        } else {
            self.state = match resume {
                ResumeMode::Automatic => EngineState::Automatic(AutomaticStep::EnteringPoint),
                ResumeMode::Manual => EngineState::Manual,
            };
        }

        match resume {
            ResumeMode::Manual => Some((self.levels[self.level_idx], self.freq_idx)),
            ResumeMode::Automatic => None,
        }
    }

    pub fn is_active(&self) -> bool {
        !matches!(&self.state, EngineState::Idle)
    }

    pub fn is_manual_mode(&self) -> bool {
        match &self.state {
            EngineState::Manual => true,
            EngineState::AwaitingFreqConfirm { resume, .. } => *resume == ResumeMode::Manual,
            EngineState::ConnectionLost { resume, .. } => *resume == ResumeMode::Manual,
            _ => false,
        }
    }

    pub fn is_measuring_automatically(&self) -> bool {
        matches!(&self.state, EngineState::Automatic(_))
    }

    pub fn is_automatic_mode(&self) -> bool {
        match &self.state {
            EngineState::Automatic(_) => true,
            EngineState::AwaitingFreqConfirm { resume, .. } => *resume == ResumeMode::Automatic,
            EngineState::ConnectionLost { resume, .. } => *resume == ResumeMode::Automatic,
            _ => false,
        }
    }

    pub fn poll(
        &mut self,
        link: &mut MspLink,
        history: &VecDeque<(f64, f32)>,
        reading_seq: u64,
        latest_reading: Option<msp::PaCalibrationReading>,
        vtx_ready: bool,
        meter_ready: bool,
    ) -> anyhow::Result<bool> {
        let result = self.poll_dispatch(
            link,
            history,
            reading_seq,
            latest_reading.clone(),
            vtx_ready,
            meter_ready,
        );

        if let EngineState::Automatic(AutomaticStep::ScanDetector(detector_state)) = &mut self.state
        {
            if let Some(reading) = latest_reading {
                detector_state.last_reading = Some(reading);
            }
        }
        result
    }

    fn poll_dispatch(
        &mut self,
        link: &mut MspLink,
        history: &VecDeque<(f64, f32)>,
        reading_seq: u64,
        latest_reading: Option<msp::PaCalibrationReading>,
        vtx_ready: bool,
        meter_ready: bool,
    ) -> anyhow::Result<bool> {
        if let Some(reading) = &latest_reading {
            if let Some(boost_on) = reading.boost_on {
                if boost_on && self.last_boost_on != Some(true) {
                    debug!(target: "vtx", "[sweep] PA boost just enabled -- ignoring samples for {BOOST_ENABLE_SETTLE_DELAY:?}");
                    self.boost_settle_until = Some(Instant::now() + BOOST_ENABLE_SETTLE_DELAY);
                    self.pa_enable_settle_pending = true;
                }
                self.last_boost_on = Some(boost_on);
            }
            if let Some(t) = plausible_temp_c(reading.pa_temp_c) {
                self.last_pa_temp_c = Some(t);
            }
            if let Some(t) = plausible_temp_c(reading.mcu_temp_c) {
                self.last_mcu_temp_c = Some(t);
            }
        }

        if !self.pending_sends.is_empty() {
            if !link.can_send_now() {
                return Ok(false);
            }
            match self.pending_sends.pop_front().unwrap() {
                PendingSend::SafeState(payload) => {
                    link.send_v1(function::VTX_CONFIG as u8, &payload)?;
                    link.note_sent(MspCommandKind::Retune);
                    debug!(target: "vtx", "[sweep] pitmode-safe state sent");
                    self.pending_sends.push_back(PendingSend::RequestVtxConfig);
                }
                PendingSend::CalibrationState => {
                    let payload = msp::encode_pa_calibration_request(
                        0,
                        None,
                        self.session_active,
                        self.boost_mode.wire_byte(),
                    );
                    link.send_v2(function::SET_PACALIBRATION, Some(&payload))?;
                    link.note_sent(MspCommandKind::Other);
                    debug!(target: "vtx", "[sweep] calibration state pushed: session_active={} boost_mode={:?}",
                        self.session_active, self.boost_mode);
                }
                PendingSend::RequestVtxConfig => {
                    link.send_v1(function::VTX_CONFIG as u8, &[])?;
                    link.note_sent(MspCommandKind::Other);
                    debug!(target: "vtx", "[sweep] requested current VTX_CONFIG (to confirm the last push actually landed)");
                }
                PendingSend::DacLow { level, vbias_mv } => {
                    let payload = msp::encode_pa_calibration_request(
                        level,
                        Some(vbias_mv),
                        self.session_active,
                        BoostMode::Off.wire_byte(),
                    );
                    link.send_v2(function::SET_PACALIBRATION, Some(&payload))?;
                    link.note_sent(MspCommandKind::Calibration);
                    debug!(target: "vtx", "[sweep] DAC parked low: level={level} vbias_mv={vbias_mv} boost=Off");
                }
                PendingSend::RestoreBoost { level, boost } => {
                    let payload = msp::encode_pa_calibration_request(
                        level,
                        None,
                        self.session_active,
                        boost.wire_byte(),
                    );
                    link.send_v2(function::SET_PACALIBRATION, Some(&payload))?;
                    link.note_sent(MspCommandKind::Calibration);
                    debug!(target: "vtx", "[sweep] boost restored: level={level} boost={boost:?}");
                }
            }
            return Ok(true);
        }

        if let EngineState::ConnectionLost {
            level,
            freq_mhz,
            vbias_mv_at_loss,
            reason,
            ..
        } = &self.state
        {
            let (level, freq_mhz, vbias_mv_at_loss, reason) =
                (*level, *freq_mhz, *vbias_mv_at_loss, *reason);
            if vtx_ready && meter_ready {
                self.auto_resume(level, freq_mhz, vbias_mv_at_loss, reason);
            }
            return Ok(false);
        }
        if matches!(&self.state, EngineState::Manual) {
            return self.poll_manual(link, vtx_ready, meter_ready);
        }
        if matches!(&self.state, EngineState::Automatic(_)) {
            return self.poll_automatic(link, history, reading_seq, vtx_ready, meter_ready);
        }
        Ok(false)
    }

    fn poll_automatic(
        &mut self,
        link: &mut MspLink,
        history: &VecDeque<(f64, f32)>,
        reading_seq: u64,
        vtx_ready: bool,
        meter_ready: bool,
    ) -> anyhow::Result<bool> {
        if !link.can_send_now() {
            return Ok(false);
        }

        let vbias_mv_now = match &self.state {
            EngineState::Automatic(AutomaticStep::ScanPa(st)) => st.vbias_mv,
            EngineState::Automatic(AutomaticStep::ScanDetector(st)) => st.vbias_mv,
            EngineState::Automatic(AutomaticStep::WarmUp(st)) => st.vbias_mv,
            _ => 0,
        };
        if self.maybe_trip_connection_lost(vtx_ready, meter_ready, vbias_mv_now) {
            return Ok(false);
        }

        if let Some(freq_mhz) = self.pending_frequency_push.take() {
            let level = self.levels.first().copied().unwrap_or(1);
            let payload = self.build_vtx_config_frequency_payload(freq_mhz, level, false);
            link.send_v1(function::VTX_CONFIG as u8, &payload)?;
            link.note_sent(MspCommandKind::Retune);
            debug!(target: "vtx", "[sweep] pushed frequency change to {freq_mhz}MHz (power={level})");
            self.pending_sends.push_back(PendingSend::RequestVtxConfig);
            return Ok(true);
        }

        let level = self.levels[self.level_idx];
        let freq_mhz = self.frequencies[self.freq_idx];
        let target_mw = *self.target_mw_by_level.get(&level).unwrap_or(&0) as f32;
        let now_seq = reading_seq;
        let throttled = self.last_send.elapsed() < SEND_INTERVAL;

        let step = match std::mem::replace(&mut self.state, EngineState::Idle) {
            EngineState::Automatic(step) => step,
            other => {
                self.state = other;
                return Ok(false);
            }
        };

        match step {
            AutomaticStep::EnteringPoint if self.warm_up_pending => {
                let st = self.build_warm_up_state();
                debug!(target: "vtx", "[sweep] warming up: PA at its lowest-power DAC endpoint (level={} vbias_mv={} boost=On, sign_inverted={}), soaking on the {} sensor (max {:?})",
                    st.level, st.vbias_mv, self.sign_inverted, st.probe.label(), self.warm_up_max);
                for &lvl in &self.levels {
                    self.per_level_status.insert(
                        lvl,
                        LevelStatus::InProgress(format!("warming up ({} soak)", st.probe.label())),
                    );
                }
                self.tick_warm_up(link, throttled, st)
            }
            AutomaticStep::WarmUp(st) => self.tick_warm_up(link, throttled, st),
            AutomaticStep::EnteringPoint => {
                let (bound_lo, bound_hi) = self.effective_bounds(level);
                let start_vbias_mv =
                    coarse_ramp_start_vbias_mv(self.sign_inverted, bound_lo, bound_hi);
                let needs_settle = self.pa_enable_settle_pending;
                let st = ScanPaState {
                    phase: if needs_settle {
                        ScanPaPhase::Settle
                    } else {
                        ScanPaPhase::CoarseRamp
                    },
                    vbias_mv: start_vbias_mv,
                    wait: None,
                    settle_started_instant: if needs_settle {
                        Some(Instant::now())
                    } else {
                        None
                    },
                    settle_timed_out: false,
                    coarse_steps_taken: 0,
                    last_below_target: None,
                    coarse_step_mv: COARSE_RAMP_STEP_MV,
                    fine_bound_mv: None,
                    fine_started_at_secs: None,
                    fine_highest_avg_mw: None,
                    fine_settle_until: None,
                    fine_started_instant: None,
                };
                debug!(target: "vtx", "[sweep] level={level} freq={freq_mhz}MHz target={target_mw}mW: starting ScanPa ({}) from vbias_mv={start_vbias_mv} (sign_inverted={})",
                    if needs_settle { "settle, then coarse ramp" } else { "coarse ramp" }, self.sign_inverted);
                self.per_level_status.insert(
                    level,
                    LevelStatus::InProgress(format!(
                        "{} / {} @ {freq_mhz}MHz",
                        SweepOp::ScanPa.label(),
                        if needs_settle {
                            "settling"
                        } else {
                            "coarse ramp"
                        }
                    )),
                );
                self.tick_scan_pa(
                    link, history, now_seq, throttled, level, freq_mhz, target_mw, st,
                )
            }
            AutomaticStep::ScanPa(st) => self.tick_scan_pa(
                link, history, now_seq, throttled, level, freq_mhz, target_mw, st,
            ),
            AutomaticStep::ScanDetector(st) => self.tick_scan_detector(
                link, history, now_seq, throttled, level, freq_mhz, target_mw, st,
            ),
        }
    }

    fn build_warm_up_state(&self) -> WarmUpState {
        // Soak at the LOWEST power level and its lowest-power DAC endpoint. That
        // endpoint is sign-dependent -- ~0mV for a normal PA, ~3300mV for one with
        // an inverted DAC sign -- so `coarse_ramp_start_vbias_mv` picks it. Never a
        // mid/high bias: at the wrong end an inverted PA would be at full power.
        let soak_level = self.lowest_power_level();
        let (bound_lo, bound_hi) = self.effective_bounds(soak_level);
        WarmUpState {
            level: soak_level,
            vbias_mv: coarse_ramp_start_vbias_mv(self.sign_inverted, bound_lo, bound_hi),
            started: Instant::now(),
            probe: ThermalProbe::select(self.last_pa_temp_c, self.last_mcu_temp_c, self.use_ntc),
            temps: VecDeque::new(),
        }
    }

    fn tick_warm_up(
        &mut self,
        link: &mut MspLink,
        throttled: bool,
        mut st: WarmUpState,
    ) -> anyhow::Result<bool> {
        // A status frame carrying the NTC may only arrive after the soak starts;
        // upgrade to the better sensor when it appears, never downgrade on a blip.
        let available =
            ThermalProbe::select(self.last_pa_temp_c, self.last_mcu_temp_c, self.use_ntc);
        if available.rank() > st.probe.rank() {
            st.probe = available;
            st.temps.clear();
        }

        let now = Instant::now();
        let sample_due = st
            .temps
            .back()
            .map(|&(t, _)| now.duration_since(t) >= WARM_UP_TEMP_SAMPLE_INTERVAL)
            .unwrap_or(true);
        if sample_due {
            if let Some(temp_c) = st.probe.sample(self.last_pa_temp_c, self.last_mcu_temp_c) {
                st.temps.push_back((now, temp_c));
                let window = st.probe.stable_window();
                while st.temps.len() > 2 && now.duration_since(st.temps[1].0) > window {
                    st.temps.pop_front();
                }
            }
        }

        let elapsed = st.started.elapsed();
        if let Some(reason) = warm_up_settled(&st, elapsed, self.warm_up_max) {
            debug!(target: "vtx", "[sweep] warm-up done after {elapsed:?} ({reason}) -- starting calibration");
            self.pa_enable_settle_pending = false;
            self.boost_settle_until = None;
            self.warm_up_pending = false;
            // Back to EnteringPoint at the current indices -- for a retry that is
            // still the cell that just failed, so it is re-calibrated in place.
            self.state = EngineState::Automatic(AutomaticStep::EnteringPoint);
            return Ok(false);
        }

        // Hold the DAC at the sign-correct lowest-power endpoint with boost forced
        // On -- the firmware applies `mv` to the DAC literally (pid off), and the
        // Auto boost byte left the rail, and the PA, off. This is the minimum
        // powered state; it never approaches full power for either DAC sign.
        let mut sent = false;
        if !throttled {
            self.send_calibration_with_boost(link, st.level, st.vbias_mv, BoostMode::On)?;
            self.last_send = Instant::now();
            sent = true;
        }
        self.state = EngineState::Automatic(AutomaticStep::WarmUp(st));
        Ok(sent)
    }

    fn tick_scan_pa(
        &mut self,
        link: &mut MspLink,
        history: &VecDeque<(f64, f32)>,
        now_seq: u64,
        throttled: bool,
        level: u8,
        freq_mhz: u16,
        target_mw: f32,
        mut st: ScanPaState,
    ) -> anyhow::Result<bool> {
        if let Some(settle_until) = self.boost_settle_until {
            if Instant::now() < settle_until {
                st.wait = None;
                let mut sent = false;
                if !throttled {
                    self.send_calibration(link, level, st.vbias_mv)?;
                    self.last_send = Instant::now();
                    sent = true;
                }
                self.state = EngineState::Automatic(AutomaticStep::ScanPa(st));
                return Ok(sent);
            }
            self.boost_settle_until = None;
        }

        if matches!(st.phase, ScanPaPhase::Fine) {
            if let Some(started_at) = st.fine_started_at_secs {
                if let Some(rolling) =
                    rolling_average_since(history, started_at, PA_FAILURE_WINDOW_SECS)
                {
                    let in_grace_period = st
                        .fine_started_instant
                        .map(|t| t.elapsed() < PA_FAILURE_GRACE_DURATION)
                        .unwrap_or(false);
                    match st.fine_highest_avg_mw {
                        Some(peak)
                            if !in_grace_period
                                && rolling < peak * (1.0 - PA_FAILURE_DROP_FRACTION) =>
                        {
                            debug!(target: "vtx", "[sweep] ScanPa level={level}: PA FAILURE -- {PA_FAILURE_WINDOW_SECS}s rolling average ({rolling:.4}mW) fell more than {:.0}% below the peak seen this fine creep ({peak:.4}mW) at vbias_mv={} -- PA likely thermally rolling off, bailing this (level,freq)", PA_FAILURE_DROP_FRACTION * 100.0, st.vbias_mv);
                            self.finish_scan_pa(level, st.vbias_mv, ScanPaOutcome::PaFailure);
                            return Ok(false);
                        }
                        Some(peak) => st.fine_highest_avg_mw = Some(peak.max(rolling)),
                        None => st.fine_highest_avg_mw = Some(rolling),
                    }
                }
            }

            if let Some(settle_until) = st.fine_settle_until {
                if Instant::now() < settle_until {
                    st.wait = None;
                    let mut sent = false;
                    if !throttled {
                        self.send_calibration(link, level, st.vbias_mv)?;
                        self.last_send = Instant::now();
                        sent = true;
                    }
                    self.state = EngineState::Automatic(AutomaticStep::ScanPa(st));
                    return Ok(sent);
                }
                st.fine_settle_until = None;
            }
        }

        if st.wait.is_none() {
            let mut sent = false;
            if !throttled {
                self.send_calibration(link, level, st.vbias_mv)?;
                self.last_send = Instant::now();
                sent = true;
                st.wait = Some(SampleWait::new(now_seq, SCAN_PA_SAMPLE_COUNT, 0));
            }
            self.state = EngineState::Automatic(AutomaticStep::ScanPa(st));
            return Ok(sent);
        }

        let wait = st.wait.as_ref().unwrap();
        if !wait.ready(now_seq) {
            let mut sent = false;
            if !throttled {
                self.send_calibration(link, level, st.vbias_mv)?;
                self.last_send = Instant::now();
                sent = true;
            }
            self.state = EngineState::Automatic(AutomaticStep::ScanPa(st));
            return Ok(sent);
        }

        let avg_mw = wait.average(history);
        let up = power_up_step(self.sign_inverted);
        let (bound_lo, bound_hi) = self.effective_bounds(level);
        debug!(target: "vtx", "[sweep] ScanPa level={level} freq={freq_mhz}MHz vbias_mv={} avg={avg_mw:.4}mW target={target_mw}mW", st.vbias_mv);

        match st.phase {
            ScanPaPhase::Settle => {
                if avg_mw <= target_mw {
                    debug!(target: "vtx", "[sweep] ScanPa level={level}: settle phase -- reading ({avg_mw:.4}mW) at or below target ({target_mw}mW) at vbias_mv={} -- proceeding to coarse ramp", st.vbias_mv);
                    st.phase = ScanPaPhase::CoarseRamp;
                    st.settle_started_instant = None;
                    st.wait = None;
                    self.pa_enable_settle_pending = false;
                } else if st
                    .settle_started_instant
                    .map(|t| t.elapsed() >= SETTLE_BELOW_TARGET_TIMEOUT)
                    .unwrap_or(true)
                {
                    debug!(target: "vtx", "[sweep] ScanPa level={level}: settle phase timed out after {SETTLE_BELOW_TARGET_TIMEOUT:?} without reading at or below target ({avg_mw:.4}mW > {target_mw}mW) at vbias_mv={} -- proceeding to coarse ramp anyway (its own bailout logic is still the backstop)", st.vbias_mv);
                    st.phase = ScanPaPhase::CoarseRamp;
                    st.settle_started_instant = None;
                    st.settle_timed_out = true;
                    st.wait = None;
                    self.pa_enable_settle_pending = false;
                } else {
                    debug!(target: "vtx", "[sweep] ScanPa level={level}: settle phase -- reading ({avg_mw:.4}mW) still above target ({target_mw}mW) at vbias_mv={}, waiting for it to decay", st.vbias_mv);
                    st.wait = None;
                }
            }
            ScanPaPhase::CoarseRamp => {
                if avg_mw >= target_mw {
                    let Some((below_vbias_mv, below_avg_mw)) = st.last_below_target else {
                        if st.settle_timed_out {
                            debug!(target: "vtx", "[sweep] ScanPa level={level}: coarse ramp's starting point still above target ({avg_mw:.4}mW >= {target_mw}mW) at vbias_mv={} right after settle phase timed out -- PA hadn't finished its boost-enable transient in time, not a genuinely unreachable target, skipping to the next frequency", st.vbias_mv);
                            self.finish_scan_pa(level, st.vbias_mv, ScanPaOutcome::NotSettled);
                        } else {
                            debug!(target: "vtx", "[sweep] ScanPa level={level}: coarse ramp's starting point already read at or above target ({avg_mw:.4}mW >= {target_mw}mW) at vbias_mv={} -- no below-target point was ever established, bailing this (level,freq) rather than reporting a false success", st.vbias_mv);
                            self.finish_scan_pa(level, st.vbias_mv, ScanPaOutcome::Uncalibrated);
                        }
                        return Ok(false);
                    };
                    let overshoot_vbias_mv = st.vbias_mv;
                    let fine_start_mv = interpolate_vbias_for_target(
                        target_mw,
                        (below_vbias_mv, below_avg_mw),
                        (overshoot_vbias_mv, avg_mw),
                    )
                    .unwrap_or(below_vbias_mv);
                    debug!(target: "vtx", "[sweep] ScanPa level={level}: coarse ramp overshot ({avg_mw:.4}mW >= {target_mw}mW) at vbias_mv={overshoot_vbias_mv} -- interpolating fine-creep start to vbias_mv={fine_start_mv} between below-target point (vbias_mv={below_vbias_mv}, {below_avg_mw:.4}mW) and overshoot, settling {FINE_SETTLE_DELAY:?} before trusting any samples");
                    let margin_mv = {
                        let m = overshoot_vbias_mv.abs() * 25 / 100;
                        if m == 0 {
                            st.coarse_step_mv
                        } else {
                            m
                        }
                    };
                    let padded_bound_mv =
                        (overshoot_vbias_mv + up * margin_mv).clamp(bound_lo, bound_hi);
                    debug!(target: "vtx", "[sweep] ScanPa level={level}: fine creep ceiling padded from vbias_mv={overshoot_vbias_mv} to vbias_mv={padded_bound_mv} (+{margin_mv}mV toward more power)");
                    st.fine_bound_mv = Some(padded_bound_mv);
                    st.vbias_mv = fine_start_mv;
                    st.phase = ScanPaPhase::Fine;
                    st.wait = None;
                    st.fine_started_at_secs = history.back().map(|e| e.0);
                    st.fine_highest_avg_mw = None;
                    st.fine_settle_until = Some(Instant::now() + FINE_SETTLE_DELAY);
                    st.fine_started_instant = Some(Instant::now());
                } else {
                    let next_step_mv = if avg_mw >= target_mw * 0.90 {
                        let halved = (st.coarse_step_mv / 2).max(1);
                        debug!(target: "vtx", "[sweep] ScanPa level={level}: coarse ramp within 10% of target ({avg_mw:.4}mW >= {:.4}mW) at vbias_mv={} -- halving step to {halved}mV",
                            target_mw * 0.90, st.vbias_mv);
                        st.coarse_step_mv = halved;
                        halved
                    } else {
                        st.coarse_step_mv
                    };
                    if !(bound_lo..=bound_hi).contains(&(st.vbias_mv + up * next_step_mv)) {
                        debug!(target: "vtx", "[sweep] ScanPa level={level}: coarse ramp hit bound [{bound_lo},{bound_hi}] at vbias_mv={} without reaching target -- bailing this (level,freq) as best-effort", st.vbias_mv);
                        self.finish_scan_pa(level, st.vbias_mv, ScanPaOutcome::Uncalibrated);
                        return Ok(false);
                    }
                    st.last_below_target = Some((st.vbias_mv, avg_mw));
                    st.vbias_mv += up * next_step_mv;
                    st.coarse_steps_taken += 1;
                    st.wait = None;
                }
            }
            ScanPaPhase::Fine => {
                let (fine_lo, fine_hi) = match st.fine_bound_mv {
                    Some(b) if up > 0 => (bound_lo, bound_hi.min(b)),
                    Some(b) => (bound_lo.max(b), bound_hi),
                    None => (bound_lo, bound_hi),
                };
                if avg_mw >= target_mw {
                    debug!(target: "vtx", "[sweep] ScanPa level={level}: fine creep converged at vbias_mv={} ({avg_mw:.4}mW)", st.vbias_mv);
                    self.finish_scan_pa(level, st.vbias_mv, ScanPaOutcome::Success);
                    return Ok(false);
                } else if !(fine_lo..=fine_hi).contains(&(st.vbias_mv + up)) {
                    debug!(target: "vtx", "[sweep] ScanPa level={level}: fine creep hit bound [{fine_lo},{fine_hi}] at vbias_mv={} without reaching target ({avg_mw:.4}mW < {target_mw}mW) -- bailing this (level,freq)", st.vbias_mv);
                    self.finish_scan_pa(level, st.vbias_mv, ScanPaOutcome::Uncalibrated);
                    return Ok(false);
                } else {
                    st.vbias_mv += up;
                    st.wait = None;
                }
            }
        }

        self.per_level_status.insert(
            level,
            LevelStatus::InProgress(format!(
                "{} / {} @ {freq_mhz}MHz vbias_mv={}",
                SweepOp::ScanPa.label(),
                match st.phase {
                    ScanPaPhase::Settle => "settling",
                    ScanPaPhase::CoarseRamp => "coarse ramp",
                    ScanPaPhase::Fine => "fine",
                },
                st.vbias_mv
            )),
        );
        self.state = EngineState::Automatic(AutomaticStep::ScanPa(st));
        Ok(false)
    }

    fn tick_scan_detector(
        &mut self,
        link: &mut MspLink,
        history: &VecDeque<(f64, f32)>,
        now_seq: u64,
        throttled: bool,
        level: u8,
        freq_mhz: u16,
        target_mw: f32,
        mut st: ScanDetectorState,
    ) -> anyhow::Result<bool> {
        if let Some(settle_until) = self.boost_settle_until {
            if Instant::now() < settle_until {
                st.wait = None;
                let mut sent = false;
                if !throttled {
                    self.send_calibration(link, level, st.vbias_mv)?;
                    self.last_send = Instant::now();
                    sent = true;
                }
                self.state = EngineState::Automatic(AutomaticStep::ScanDetector(st));
                return Ok(sent);
            }
            self.boost_settle_until = None;
        }

        if st.wait.is_none() {
            let mut sent = false;
            if !throttled {
                self.send_calibration(link, level, st.vbias_mv)?;
                self.last_send = Instant::now();
                sent = true;
                let (needed, skip) = match st.phase {
                    ScanDetectorPhase::Backoff => (DETECTOR_BACKOFF_SAMPLE_COUNT, 0),
                    ScanDetectorPhase::Bracket => {
                        (DETECTOR_BRACKET_SAMPLE_COUNT, DETECTOR_BRACKET_SKIP_FIRST)
                    }
                };
                st.wait = Some(SampleWait::new(now_seq, needed, skip));
            }
            self.state = EngineState::Automatic(AutomaticStep::ScanDetector(st));
            return Ok(sent);
        }

        let wait = st.wait.as_ref().unwrap();
        if !wait.ready(now_seq) {
            let mut sent = false;
            if !throttled {
                self.send_calibration(link, level, st.vbias_mv)?;
                self.last_send = Instant::now();
                sent = true;
            }
            self.state = EngineState::Automatic(AutomaticStep::ScanDetector(st));
            return Ok(sent);
        }

        let Some(reading) = st.last_reading else {
            let mut sent = false;
            if !throttled {
                self.send_calibration(link, level, st.vbias_mv)?;
                self.last_send = Instant::now();
                sent = true;
            }
            self.state = EngineState::Automatic(AutomaticStep::ScanDetector(st));
            return Ok(sent);
        };

        let avg_mw = wait.average(history);
        let up = power_up_step(self.sign_inverted);
        let (bound_lo, bound_hi) = self.effective_bounds(level);

        debug!(target: "vtx", "[sweep] ScanDetector level={level} freq={freq_mhz}MHz vbias_mv={} avg={avg_mw:.4}mW target={target_mw}mW detector={}", reading.vbias_mv, reading.detector_mv);

        match st.phase {
            ScanDetectorPhase::Backoff => {
                if avg_mw < target_mw {
                    debug!(target: "vtx", "[sweep] ScanDetector level={level}: backoff crossed below target at vbias_mv={}, entering bracket search", reading.vbias_mv);
                    st.phase = ScanDetectorPhase::Bracket;
                    st.wait = None;
                    st.last_reading = None;
                    st.pinned_count = 0;
                } else {
                    let desired = st.vbias_mv - up;
                    let clamped = desired.clamp(bound_lo, bound_hi);
                    st.pinned_count = if desired != clamped {
                        st.pinned_count + 1
                    } else {
                        0
                    };
                    st.vbias_mv = clamped;
                    st.wait = None;
                    st.last_reading = None;
                    if st.pinned_count >= PINNED_LIMIT {
                        debug!(target: "vtx", "[sweep] ScanDetector level={level}: pinned at bound [{bound_lo},{bound_hi}] during backoff without crossing below target -- bailing this (level,freq)");
                        self.finish_scan_detector(level, reading.detector_mv, false);
                        return Ok(false);
                    }
                }
            }
            ScanDetectorPhase::Bracket => {
                let point = BracketPoint {
                    vbias_mv: st.vbias_mv,
                    avg_mw,
                    detector_mv: reading.detector_mv,
                };
                if avg_mw < target_mw {
                    st.below = Some(point);
                } else {
                    st.above = Some(point);
                }
                debug!(target: "vtx", "[sweep] ScanDetector level={level}: bracket point vbias_mv={} avg={avg_mw:.4}mW detector={} ({} target)",
                    reading.vbias_mv, reading.detector_mv,
                    if avg_mw < target_mw { "below" } else { "at/above" });

                if let (Some(below), Some(above)) = (st.below, st.above) {
                    let dev = (target_mw * self.tolerance_pct / 100.0).max(0.1);
                    let within_tolerance =
                        target_mw - below.avg_mw <= dev && above.avg_mw - target_mw <= dev;
                    let bracket_narrow =
                        (above.vbias_mv - below.vbias_mv).abs() <= DETECTOR_BRACKET_CONVERGE_MV;
                    if within_tolerance || bracket_narrow {
                        let detector = interpolate(
                            target_mw,
                            (below.avg_mw, below.detector_mv),
                            (above.avg_mw, above.detector_mv),
                        );
                        debug!(target: "vtx", "[sweep] ScanDetector level={level} freq={freq_mhz}MHz: bracket converged (below vbias_mv={} {:.4}mW, above vbias_mv={} {:.4}mW), interpolated detector={detector}",
                            below.vbias_mv, below.avg_mw, above.vbias_mv, above.avg_mw);
                        self.finish_scan_detector(level, detector, true);
                        return Ok(false);
                    }
                }

                let desired = match (st.below, st.above) {
                    (Some(below), Some(above)) => interpolate_vbias_for_target(
                        target_mw,
                        (below.vbias_mv, below.avg_mw),
                        (above.vbias_mv, above.avg_mw),
                    )
                    .filter(|v| *v != below.vbias_mv && *v != above.vbias_mv)
                    .unwrap_or((below.vbias_mv + above.vbias_mv) / 2),
                    (Some(_), None) => st.vbias_mv + up * DETECTOR_BRACKET_SEED_STEP_MV,
                    (None, Some(_)) => st.vbias_mv - up * DETECTOR_BRACKET_SEED_STEP_MV,
                    (None, None) => unreachable!("one bracket side was just recorded"),
                };
                let clamped = desired.clamp(bound_lo, bound_hi);
                st.pinned_count = if desired != clamped {
                    st.pinned_count + 1
                } else {
                    0
                };
                st.vbias_mv = clamped;
                st.wait = None;
                st.last_reading = None;

                if st.pinned_count >= PINNED_LIMIT {
                    debug!(target: "vtx", "[sweep] ScanDetector level={level} freq={freq_mhz}MHz: pinned at bound [{bound_lo},{bound_hi}] for {} attempts, target {target_mw}mW unreachable within the safe limit -- bailing with last-seen detector={} as a rough (not interpolated) fallback",
                            st.pinned_count, reading.detector_mv);
                    self.finish_scan_detector(level, reading.detector_mv, false);
                    return Ok(false);
                }
            }
        }

        self.per_level_status.insert(
            level,
            LevelStatus::InProgress(format!(
                "{} / {} @ {freq_mhz}MHz vbias_mv={}",
                SweepOp::ScanDetector.label(),
                match st.phase {
                    ScanDetectorPhase::Backoff => "backoff",
                    ScanDetectorPhase::Bracket => "bracket",
                },
                st.vbias_mv
            )),
        );

        self.state = EngineState::Automatic(AutomaticStep::ScanDetector(st));
        Ok(false)
    }

    pub fn current_step(&self) -> Option<CurrentStep> {
        let level = self.levels.get(self.level_idx).copied()?;
        if matches!(&self.state, EngineState::Manual) {
            return Some(CurrentStep {
                level,
                freq_idx: self.freq_idx,
                vbias_mv: Some(self.manual_dac_mv),
                detector_mv: None,
                cal_is_current: true,
                det_is_current: true,
            });
        }
        match &self.state {
            EngineState::Automatic(AutomaticStep::ScanPa(st)) => Some(CurrentStep {
                level,
                freq_idx: self.freq_idx,
                vbias_mv: Some(st.vbias_mv),
                detector_mv: None,
                cal_is_current: true,
                det_is_current: false,
            }),
            EngineState::Automatic(AutomaticStep::ScanDetector(st)) => Some(CurrentStep {
                level,
                freq_idx: self.freq_idx,
                vbias_mv: None,
                detector_mv: st.last_reading.map(|r| r.detector_mv as i32),
                cal_is_current: false,
                det_is_current: true,
            }),
            _ => None,
        }
    }

    pub fn debug_state(&self) -> StepDebugInfo {
        match &self.state {
            EngineState::Automatic(AutomaticStep::ScanPa(st)) => {
                let scan_phase = match st.phase {
                    ScanPaPhase::Settle => "Settle",
                    ScanPaPhase::CoarseRamp => "Coarse",
                    ScanPaPhase::Fine => "Fine",
                };
                let drop_detector_active = matches!(st.phase, ScanPaPhase::Fine)
                    && st
                        .fine_started_instant
                        .map(|t| t.elapsed() >= PA_FAILURE_GRACE_DURATION)
                        .unwrap_or(false);
                StepDebugInfo {
                    scan_phase: scan_phase.to_string(),
                    drop_detector_active,
                    fine_bound_mv: st.fine_bound_mv,
                    fine_highest_avg_mw: st.fine_highest_avg_mw,
                    detector: None,
                }
            }
            EngineState::Automatic(AutomaticStep::WarmUp(st)) => {
                let remaining_secs = self
                    .warm_up_max
                    .saturating_sub(st.started.elapsed())
                    .as_secs();
                StepDebugInfo {
                    scan_phase: format!("Warmup (timeout in: {remaining_secs}s)"),
                    drop_detector_active: false,
                    fine_bound_mv: None,
                    fine_highest_avg_mw: None,
                    detector: None,
                }
            }
            EngineState::Automatic(AutomaticStep::ScanDetector(st)) => StepDebugInfo {
                scan_phase: "Inactive".to_string(),
                drop_detector_active: false,
                fine_bound_mv: None,
                fine_highest_avg_mw: None,
                detector: Some(DetectorDebugInfo {
                    phase: match st.phase {
                        ScanDetectorPhase::Backoff => "Backoff",
                        ScanDetectorPhase::Bracket => "Bracket",
                    },
                    below: st.below.map(|p| (p.avg_mw, p.detector_mv)),
                    above: st.above.map(|p| (p.avg_mw, p.detector_mv)),
                    pinned_count: st.pinned_count,
                }),
            },
            _ => StepDebugInfo {
                scan_phase: "Inactive".to_string(),
                drop_detector_active: false,
                fine_bound_mv: None,
                fine_highest_avg_mw: None,
                detector: None,
            },
        }
    }

    fn effective_bounds(&self, level: u8) -> (i32, i32) {
        let up = power_up_step(self.sign_inverted);
        let (mut lo, mut hi) = (DAC_MIN_MV, DAC_MAX_MV);
        if let Some(&limit) = self.hard_limits.get(&level) {
            if up > 0 {
                hi = hi.min(limit);
            } else {
                lo = lo.max(limit);
            }
        }
        (lo, hi)
    }

    fn safe_state_payload_at_current_point(&self) -> Vec<u8> {
        let level = self.levels.get(self.level_idx).copied().unwrap_or(1);
        let freq_mhz = self.frequencies.get(self.freq_idx).copied().unwrap_or(5800);
        self.build_vtx_config_frequency_payload(freq_mhz, level, true)
    }

    fn auto_resume(
        &mut self,
        level: u8,
        freq_mhz: u16,
        vbias_mv_at_loss: i32,
        reason: ConnectionLossReason,
    ) {
        let resume = match &self.state {
            EngineState::ConnectionLost { resume, .. } => *resume,
            _ => ResumeMode::Automatic,
        };
        debug!(target: "vtx", "[sweep] connection restored ({reason:?}), resuming: level={level} freq={freq_mhz}MHz resume={resume:?}");
        if matches!(
            reason,
            ConnectionLossReason::Vtx | ConnectionLossReason::Both
        ) {
            let up = power_up_step(self.sign_inverted);
            let safe_vbias_mv =
                (vbias_mv_at_loss - up * HEARTBEAT_BACKOFF_MV).clamp(DAC_MIN_MV, DAC_MAX_MV);
            self.hard_limits.insert(level, safe_vbias_mv);
            debug!(target: "vtx", "[sweep] hard limit set to {safe_vbias_mv}mV (backed off {HEARTBEAT_BACKOFF_MV}mV from trip point {vbias_mv_at_loss}mV)");
            match resume {
                ResumeMode::Manual => {
                    self.manual_dac_mv = safe_vbias_mv;
                    self.manual_send_pending = true;
                }
                ResumeMode::Automatic => {}
            }
        } else {
            debug!(target: "vtx", "[sweep] meter-only dropout -- resuming without changing mV or setting a hard limit");
        }
        self.unresponsive_since = None;
        self.state = match resume {
            ResumeMode::Automatic => EngineState::Automatic(AutomaticStep::EnteringPoint),
            ResumeMode::Manual => EngineState::Manual,
        };
        self.pending_frequency_push = Some(freq_mhz);
        // A reopened meter port may have reset the meter (the tinySA is reset on every
        // connection), and the meter can drop and reconnect while paused for a VTX loss,
        // so it is always retuned rather than only for a meter loss.
        self.request_meter_retune(freq_mhz);
    }

    pub fn force_connection_lost(&mut self, reason: ConnectionLossReason) {
        if !matches!(&self.state, EngineState::Automatic(_)) {
            return;
        }
        let vbias_mv_at_loss = match &self.state {
            EngineState::Automatic(AutomaticStep::ScanPa(st)) => st.vbias_mv,
            EngineState::Automatic(AutomaticStep::ScanDetector(st)) => st.vbias_mv,
            EngineState::Automatic(AutomaticStep::WarmUp(st)) => st.vbias_mv,
            _ => 0,
        };
        let level = self.levels.get(self.level_idx).copied().unwrap_or(0);
        let freq_mhz = self.frequencies.get(self.freq_idx).copied().unwrap_or(0);
        debug!(target: "vtx", "[sweep] connection forcibly lost ({reason:?}): level={level} freq={freq_mhz}MHz vbias_mv={vbias_mv_at_loss}");
        if !matches!(reason, ConnectionLossReason::Meter) {
            match &self.state {
                EngineState::Automatic(AutomaticStep::ScanPa(_)) => {
                    Self::set_cell_status(
                        &mut self.cal_cell_status,
                        (level, self.freq_idx),
                        CellStatus::LimitHit,
                    );
                }
                EngineState::Automatic(AutomaticStep::ScanDetector(_)) => {
                    Self::set_cell_status(
                        &mut self.det_cell_status,
                        (level, self.freq_idx),
                        CellStatus::LimitHit,
                    );
                }
                _ => {}
            }
        }
        self.unresponsive_since = None;
        self.state = EngineState::ConnectionLost {
            level,
            freq_mhz,
            vbias_mv_at_loss,
            reason,
            resume: ResumeMode::Automatic,
        };
    }

    pub fn clear_hard_limits(&mut self) {
        self.hard_limits.clear();
    }

    pub fn clear_cell_status(&mut self) {
        self.cal_cell_status.clear();
        self.det_cell_status.clear();
    }

    fn set_cell_status(
        map: &mut HashMap<(u8, usize), CellStatus>,
        key: (u8, usize),
        status: CellStatus,
    ) {
        if matches!(map.get(&key), Some(CellStatus::LimitHit)) && status != CellStatus::LimitHit {
            return;
        }
        map.insert(key, status);
    }

    fn maybe_trip_connection_lost(
        &mut self,
        vtx_ready: bool,
        meter_ready: bool,
        vbias_mv_now: i32,
    ) -> bool {
        if vtx_ready && meter_ready {
            self.unresponsive_since = None;
            return false;
        }
        let since = *self.unresponsive_since.get_or_insert_with(Instant::now);
        if since.elapsed() <= HEARTBEAT_TIMEOUT {
            return false;
        }
        let level = self.levels.get(self.level_idx).copied().unwrap_or(0);
        let freq_mhz = self.frequencies.get(self.freq_idx).copied().unwrap_or(0);
        let reason = match (vtx_ready, meter_ready) {
            (false, false) => ConnectionLossReason::Both,
            (false, true) => ConnectionLossReason::Vtx,
            (true, false) => ConnectionLossReason::Meter,
            (true, true) => unreachable!("only reached when at least one is false"),
        };
        let resume = if matches!(&self.state, EngineState::Manual) {
            ResumeMode::Manual
        } else {
            ResumeMode::Automatic
        };
        debug!(target: "vtx", "[sweep] connection lost ({reason:?}) for {:?} -- pausing (level={level} freq={freq_mhz}MHz vbias_mv={vbias_mv_now}, resume={resume:?})",
            since.elapsed());
        if !matches!(reason, ConnectionLossReason::Meter) {
            if matches!(&self.state, EngineState::Manual) {
                Self::set_cell_status(
                    &mut self.cal_cell_status,
                    (level, self.freq_idx),
                    CellStatus::LimitHit,
                );
            } else {
                match &self.state {
                    EngineState::Automatic(AutomaticStep::ScanPa(_)) => {
                        Self::set_cell_status(
                            &mut self.cal_cell_status,
                            (level, self.freq_idx),
                            CellStatus::LimitHit,
                        );
                    }
                    EngineState::Automatic(AutomaticStep::ScanDetector(_)) => {
                        Self::set_cell_status(
                            &mut self.det_cell_status,
                            (level, self.freq_idx),
                            CellStatus::LimitHit,
                        );
                    }
                    _ => {}
                }
            }
        }
        self.state = EngineState::ConnectionLost {
            level,
            freq_mhz,
            vbias_mv_at_loss: vbias_mv_now,
            reason,
            resume,
        };
        true
    }

    fn poll_manual(
        &mut self,
        link: &mut MspLink,
        vtx_ready: bool,
        meter_ready: bool,
    ) -> anyhow::Result<bool> {
        if !link.can_send_now() {
            return Ok(false);
        }
        if self.maybe_trip_connection_lost(vtx_ready, meter_ready, self.manual_dac_mv) {
            return Ok(false);
        }
        if let Some(freq_mhz) = self.pending_frequency_push.take() {
            let level = self.levels.first().copied().unwrap_or(1);
            let payload = self.build_vtx_config_frequency_payload(freq_mhz, level, false);
            link.send_v1(function::VTX_CONFIG as u8, &payload)?;
            link.note_sent(MspCommandKind::Retune);
            debug!(target: "vtx", "[sweep] manual: pushed frequency change to {freq_mhz}MHz (power={level})");
            self.pending_sends.push_back(PendingSend::RequestVtxConfig);
            return Ok(true);
        }
        if !self.manual_send_pending || self.last_send.elapsed() < SEND_INTERVAL {
            return Ok(false);
        }
        let level = self.levels[self.level_idx];
        let vbias_mv = self.manual_dac_mv.clamp(DAC_MIN_MV, DAC_MAX_MV) as u16;
        let payload = msp::encode_pa_calibration_request(
            level,
            Some(vbias_mv),
            self.session_active,
            self.boost_mode.wire_byte(),
        );
        link.send_v2(function::SET_PACALIBRATION, Some(&payload))?;
        link.note_sent(MspCommandKind::Calibration);
        self.last_send = Instant::now();
        self.manual_send_pending = false;
        Ok(true)
    }

    fn send_calibration(
        &mut self,
        link: &mut MspLink,
        level: u8,
        vbias_mv: i32,
    ) -> anyhow::Result<()> {
        let boost = self.boost_mode;
        self.send_calibration_with_boost(link, level, vbias_mv, boost)
    }

    fn send_calibration_with_boost(
        &mut self,
        link: &mut MspLink,
        level: u8,
        vbias_mv: i32,
        boost: BoostMode,
    ) -> anyhow::Result<()> {
        let (lo, hi) = self.effective_bounds(level);
        let vbias_mv = vbias_mv.clamp(lo, hi) as u16;
        let payload = msp::encode_pa_calibration_request(
            level,
            Some(vbias_mv),
            self.session_active,
            boost.wire_byte(),
        );
        link.send_v2(function::SET_PACALIBRATION, Some(&payload))?;
        link.note_sent(MspCommandKind::Calibration);
        Ok(())
    }

    fn finish_scan_pa(&mut self, level: u8, vbias_mv: i32, outcome: ScanPaOutcome) {
        let pa_failure = matches!(outcome, ScanPaOutcome::PaFailure);
        let not_settled = matches!(outcome, ScanPaOutcome::NotSettled);

        // First thermal failure on this cell: drop the PA to its lowest power, let
        // the temperature re-stabilise (the warm-up soak), then re-calibrate this
        // same point in place -- once. The soak completion returns to EnteringPoint
        // at the current indices, which we have not advanced.
        if (pa_failure || not_settled) && !self.current_cell_retried {
            self.current_cell_retried = true;
            debug!(target: "vtx", "[sweep] ScanPa level={level} freq={}MHz: {} -- dropping the PA to minimum power, re-soaking, then retrying this point once",
                self.frequencies[self.freq_idx],
                if not_settled { "not settled" } else { "PA failure" });
            let soak_level = self.lowest_power_level();
            let (lo, hi) = self.effective_bounds(soak_level);
            let low_mv = coarse_ramp_start_vbias_mv(self.sign_inverted, lo, hi);
            self.pending_sends.push_back(PendingSend::DacLow {
                level: soak_level,
                vbias_mv: low_mv as u16,
            });
            self.warm_up_pending = true;
            self.state = EngineState::Automatic(AutomaticStep::EnteringPoint);
            return;
        }

        self.completed_steps += 1;
        let success = matches!(outcome, ScanPaOutcome::Success);
        self.pending_result = Some(SweepResult {
            level,
            freq_idx: self.freq_idx,
            vbias_mv: Some(vbias_mv.clamp(DAC_MIN_MV, DAC_MAX_MV) as u16),
            detector_mv: None,
            success,
            pa_failure,
            not_settled,
        });
        Self::set_cell_status(
            &mut self.cal_cell_status,
            (level, self.freq_idx),
            match outcome {
                ScanPaOutcome::PaFailure => CellStatus::PaFailure,
                ScanPaOutcome::NotSettled => CellStatus::NotSettled,
                ScanPaOutcome::Success => CellStatus::Calibrated,
                ScanPaOutcome::Uncalibrated => CellStatus::Uncalibrated,
            },
        );

        if pa_failure || not_settled {
            let cell_status = if not_settled {
                CellStatus::NotSettled
            } else {
                CellStatus::PaFailure
            };
            let level_status = if not_settled {
                LevelStatus::NotSettled
            } else {
                LevelStatus::PaFailure
            };
            Self::set_cell_status(
                &mut self.det_cell_status,
                (level, self.freq_idx),
                cell_status,
            );
            self.completed_steps += 1;
            self.per_level_status.insert(level, level_status);
            self.advance_position();
            return;
        }

        let up = power_up_step(self.sign_inverted);
        let (bound_lo, bound_hi) = self.effective_bounds(level);
        let detector_start_vbias_mv = (vbias_mv - up * 5).clamp(bound_lo, bound_hi);
        self.state = EngineState::Automatic(AutomaticStep::ScanDetector(ScanDetectorState {
            phase: ScanDetectorPhase::Backoff,
            vbias_mv: detector_start_vbias_mv,
            wait: None,
            below: None,
            above: None,
            pinned_count: 0,
            last_reading: None,
        }));
    }

    fn finish_scan_detector(&mut self, level: u8, detector_mv: u16, success: bool) {
        self.completed_steps += 1;
        self.pending_result = Some(SweepResult {
            level,
            freq_idx: self.freq_idx,
            vbias_mv: None,
            detector_mv: Some(detector_mv),
            success,
            pa_failure: false,
            not_settled: false,
        });
        Self::set_cell_status(
            &mut self.det_cell_status,
            (level, self.freq_idx),
            if success {
                CellStatus::Calibrated
            } else {
                CellStatus::Uncalibrated
            },
        );
        self.per_level_status.insert(level, LevelStatus::Done);
        self.advance_position();
    }

    fn build_vtx_config_frequency_payload(
        &self,
        freq_mhz: u16,
        power: u8,
        pitmode: bool,
    ) -> Vec<u8> {
        let mut p = vec![0u8; 15];
        p[0] = 5;
        p[1] = 0;
        p[2] = 0;
        p[3] = power;
        p[4] = pitmode as u8;
        p[5] = (freq_mhz & 0xff) as u8;
        p[6] = (freq_mhz >> 8) as u8;
        p[7] = 1;
        p[8] = 0;
        p[9] = 0;
        p[10] = 0;
        p[11] = 1;
        p[12] = 0;
        p[13] = 0;
        p[14] = 0;
        p
    }
}

fn interpolate_vbias_for_target(
    target_mw: f32,
    below: (i32, f32),
    above: (i32, f32),
) -> Option<i32> {
    let (v0, m0) = (below.0 as f32, below.1);
    let (v1, m1) = (above.0 as f32, above.1);
    if (m1 - m0).abs() < f32::EPSILON {
        return None;
    }
    let t = (target_mw - m0) / (m1 - m0);
    let predicted = v0 + t * (v1 - v0);
    let lo = below.0.min(above.0);
    let hi = below.0.max(above.0);
    Some((predicted.round() as i32).clamp(lo, hi))
}

fn interpolate(target_mw: f32, below: (f32, u16), above: (f32, u16)) -> u16 {
    let (p0, d0) = (below.0, below.1 as f32);
    let (p1, d1) = (above.0, above.1 as f32);
    if (p1 - p0).abs() < f32::EPSILON {
        return below.1;
    }
    let t = (target_mw - p0) / (p1 - p0);
    (d0 + t * (d1 - d0)).round().clamp(0.0, 65535.0) as u16
}

pub fn safe_state_payload(
    table: &VtxTableConfig,
    selection: &VtxSelectionState,
    support: FcVtxTableSupport,
) -> Vec<u8> {
    let mut sel = *selection;
    sel.pitmode = true;
    sel.encode_vtx_config_response(table, support)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn engine_with_tinysa_style_meter() -> SweepEngine {
        let mut engine = SweepEngine::new(
            vec![1],
            vec![5800, 5900],
            10.0,
            false,
            HashMap::from([(1, 25)]),
            5,
            Duration::from_secs(0),
            false,
        );
        engine.start(FrequencyCapability::FullyProgrammable {
            min_mhz: 1,
            max_mhz: 6000,
        });
        engine
    }

    #[test]
    fn resuming_after_a_meter_dropout_retunes_the_meter_to_the_current_frequency() {
        let mut engine = engine_with_tinysa_style_meter();
        engine.freq_idx = 1;
        engine.state = EngineState::Automatic(AutomaticStep::EnteringPoint);
        engine.pending_meter_frequency = None;

        engine.force_connection_lost(ConnectionLossReason::Meter);
        engine.auto_resume(1, 5900, 0, ConnectionLossReason::Meter);

        assert_eq!(engine.pending_meter_frequency, Some(5900));
        assert!(matches!(
            engine.state,
            EngineState::Automatic(AutomaticStep::EnteringPoint)
        ));
    }

    #[test]
    fn resuming_with_a_manually_tuned_meter_requests_no_retune() {
        let mut engine = engine_with_tinysa_style_meter();
        engine.meter_capability = FrequencyCapability::Manual {
            min_mhz: 1,
            max_mhz: 6000,
        };
        engine.state = EngineState::Automatic(AutomaticStep::EnteringPoint);
        engine.pending_meter_frequency = None;

        engine.force_connection_lost(ConnectionLossReason::Meter);
        engine.auto_resume(1, 5800, 0, ConnectionLossReason::Meter);

        assert_eq!(engine.pending_meter_frequency, None);
    }

    fn restored_boosts(engine: &SweepEngine) -> Vec<BoostMode> {
        engine
            .pending_sends
            .iter()
            .filter_map(|send| match send {
                PendingSend::RestoreBoost { boost, .. } => Some(*boost),
                _ => None,
            })
            .collect()
    }

    fn engine_in_manual_mode() -> SweepEngine {
        let mut engine = engine_with_tinysa_style_meter();
        engine.start_manual(FrequencyCapability::FullyProgrammable {
            min_mhz: 1,
            max_mhz: 6000,
        });
        engine.pending_sends.clear();
        engine
    }

    #[test]
    fn skipping_in_manual_mode_keeps_the_pa_off() {
        let mut engine = engine_in_manual_mode();

        engine.skip_multiple(1);

        assert_eq!(restored_boosts(&engine), vec![BoostMode::Off]);
    }

    #[test]
    fn skipping_in_manual_mode_keeps_the_pa_on_when_the_user_enabled_it() {
        let mut engine = engine_in_manual_mode();
        engine.set_pa_boost(true);

        engine.skip_multiple(1);

        assert_eq!(restored_boosts(&engine), vec![BoostMode::On]);
    }

    #[test]
    fn skipping_in_automatic_mode_powers_the_pa_back_on() {
        let mut engine = engine_with_tinysa_style_meter();
        engine.state = EngineState::Automatic(AutomaticStep::EnteringPoint);
        engine.pending_sends.clear();

        engine.skip_multiple(1);

        assert_eq!(restored_boosts(&engine), vec![BoostMode::On]);
    }
}
