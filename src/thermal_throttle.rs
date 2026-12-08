use crate::msp::{DeciCelsius, PaThermalStatus, ThermalSource, ThermalThrottleState};

// Firmware without thermal throttling silently ignores MSP_PA_THERMAL_STATUS,
// so support can only be inferred from this many of them going unanswered
// while the VTX is answering everything else.
const UNANSWERED_QUERIES_BEFORE_UNSUPPORTED: u32 = 8;

pub const LOW_LIMIT_WARNING_THRESHOLD: DeciCelsius = DeciCelsius(400);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PaThermalSupport {
    Probing { unanswered_queries: u32 },
    Supported(PaThermalStatus),
    Unsupported,
}

impl Default for PaThermalSupport {
    fn default() -> Self {
        Self::Probing {
            unanswered_queries: 0,
        }
    }
}

impl PaThermalSupport {
    pub fn record_query_sent(&mut self) {
        if let Self::Probing { unanswered_queries } = self {
            *unanswered_queries += 1;
            if *unanswered_queries >= UNANSWERED_QUERIES_BEFORE_UNSUPPORTED {
                *self = Self::Unsupported;
            }
        }
    }

    pub fn record_thermal_status(&mut self, status: PaThermalStatus) {
        *self = Self::Supported(status);
    }

    pub fn should_poll(&self) -> bool {
        !matches!(self, Self::Unsupported)
    }

    pub fn status(&self) -> Option<&PaThermalStatus> {
        match self {
            Self::Supported(status) => Some(status),
            Self::Probing { .. } | Self::Unsupported => None,
        }
    }

    pub fn is_unsupported(&self) -> bool {
        matches!(self, Self::Unsupported)
    }
}

/// The firmware holds the throttle idle for the whole of a calibration
/// session, so an idle state reported during one says nothing about the
/// temperature.
pub fn state_label(state: ThermalThrottleState, session_active: Option<bool>) -> String {
    let is_forced_idle = state == ThermalThrottleState::Idle && session_active == Some(true);
    if is_forced_idle {
        return "Forced-idle".to_string();
    }
    match state {
        ThermalThrottleState::Idle => "Idle".to_string(),
        ThermalThrottleState::Throttling => "Throttling".to_string(),
        ThermalThrottleState::Holding => "Holding".to_string(),
        ThermalThrottleState::Releasing => "Releasing".to_string(),
        ThermalThrottleState::AtFloor => "At floor".to_string(),
        ThermalThrottleState::Unknown(value) => format!("Unknown ({value})"),
    }
}

pub fn source_label(source: ThermalSource) -> String {
    match source {
        ThermalSource::NotYetSampled => "Not yet sampled".to_string(),
        ThermalSource::PaNtc => "PA NTC".to_string(),
        ThermalSource::Mcu => "MCU".to_string(),
        ThermalSource::Unknown(value) => format!("Unknown ({value})"),
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LimitAssessment {
    Low,
    Recommended,
    AboveRecommendedMaximum,
}

pub fn assess_limit(limit: DeciCelsius, recommended_maximum: DeciCelsius) -> LimitAssessment {
    if limit > recommended_maximum {
        LimitAssessment::AboveRecommendedMaximum
    } else if limit < LOW_LIMIT_WARNING_THRESHOLD {
        LimitAssessment::Low
    } else {
        LimitAssessment::Recommended
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn status() -> PaThermalStatus {
        PaThermalStatus {
            state: ThermalThrottleState::Idle,
            source: ThermalSource::PaNtc,
            source_temperature: DeciCelsius(500),
            target_limit: DeciCelsius(850),
            active_limit: DeciCelsius(850),
        }
    }

    #[test]
    fn unanswered_thermal_queries_mean_unsupported() {
        let mut support = PaThermalSupport::default();
        for _ in 1..UNANSWERED_QUERIES_BEFORE_UNSUPPORTED {
            support.record_query_sent();
        }
        assert!(support.should_poll());
        support.record_query_sent();
        assert!(support.is_unsupported());
        assert!(!support.should_poll());
    }

    #[test]
    fn a_thermal_reply_ends_probing() {
        let mut support = PaThermalSupport::default();
        support.record_thermal_status(status());
        for _ in 0..UNANSWERED_QUERIES_BEFORE_UNSUPPORTED {
            support.record_query_sent();
        }
        assert_eq!(support.status(), Some(&status()));
    }

    #[test]
    fn idle_during_a_calibration_session_is_forced_idle() {
        assert_eq!(
            state_label(ThermalThrottleState::Idle, Some(true)),
            "Forced-idle"
        );
        assert_eq!(state_label(ThermalThrottleState::Idle, Some(false)), "Idle");
        assert_eq!(
            state_label(ThermalThrottleState::Throttling, Some(true)),
            "Throttling"
        );
    }

    #[test]
    fn limits_are_assessed_against_the_recommendation() {
        let recommended_maximum = DeciCelsius(850);
        assert_eq!(
            assess_limit(DeciCelsius(851), recommended_maximum),
            LimitAssessment::AboveRecommendedMaximum
        );
        assert_eq!(
            assess_limit(DeciCelsius(850), recommended_maximum),
            LimitAssessment::Recommended
        );
        assert_eq!(
            assess_limit(DeciCelsius(400), recommended_maximum),
            LimitAssessment::Recommended
        );
        assert_eq!(
            assess_limit(DeciCelsius(399), recommended_maximum),
            LimitAssessment::Low
        );
    }
}
