//! Reading settings back from the tinySA, so a setting command whose reply is empty can be
//! confirmed to have taken effect. Query reply formats are documented in
//! `assets/tinysa/README.md`, "Reading settings back".

use std::fmt;

/// The firmware prints `ext_gain` with one decimal.
const EXTERNAL_GAIN_RESOLUTION_DB: f32 = 0.05;

/// `attenuate` and `trace` print enough digits for an exact match of whole-dB values.
const LEVEL_TOLERANCE_DB: f32 = 0.01;

/// The radio realises the nearest RBW filter it has and the firmware prints it with about
/// three significant digits.
const RBW_RELATIVE_TOLERANCE: f32 = 0.02;

/// A setting whose value the tinySA reports when queried.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Readback {
    AttenuationDb(f32),
    ResolutionBandwidthHz(f32),
    ExternalGainDb(f32),
    TraceVisible { trace: u8, is_visible: bool },
    TraceUnit(&'static str),
    TraceReferenceLevelDb(f32),
}

impl Readback {
    pub(super) fn query(&self) -> &'static str {
        match self {
            Readback::AttenuationDb(_) => "attenuate",
            Readback::ResolutionBandwidthHz(_) => "rbw",
            Readback::ExternalGainDb(_) => "ext_gain",
            Readback::TraceVisible { .. }
            | Readback::TraceUnit(_)
            | Readback::TraceReferenceLevelDb(_) => "trace",
        }
    }

    /// `None` when the reply is not in the documented format.
    pub(super) fn is_satisfied_by(&self, reply: &str) -> Option<bool> {
        match *self {
            Readback::AttenuationDb(expected) => {
                let reported = parse_si_value(reported_value(reply)?, "")?;
                Some((reported - expected).abs() <= LEVEL_TOLERANCE_DB)
            }
            Readback::ResolutionBandwidthHz(expected) => {
                let reported = parse_si_value(reported_value(reply)?, "Hz")?;
                Some((reported - expected).abs() <= expected * RBW_RELATIVE_TOLERANCE)
            }
            Readback::ExternalGainDb(expected) => {
                let reported = reported_value(reply)?.parse::<f32>().ok()?;
                Some((reported - expected).abs() <= EXTERNAL_GAIN_RESOLUTION_DB + f32::EPSILON)
            }
            Readback::TraceVisible { trace, is_visible } => {
                let traces = parse_trace_status(reply)?;
                let is_reported = traces.iter().any(|status| status.trace == trace);
                Some(is_reported == is_visible)
            }
            Readback::TraceUnit(expected) => {
                let traces = parse_trace_status(reply)?;
                Some(!traces.is_empty() && traces.iter().all(|status| status.unit == expected))
            }
            Readback::TraceReferenceLevelDb(expected) => {
                let traces = parse_trace_status(reply)?;
                let is_expected = |status: &TraceStatus| {
                    (status.reference_level - expected).abs() <= LEVEL_TOLERANCE_DB
                };
                Some(!traces.is_empty() && traces.iter().all(is_expected))
            }
        }
    }
}

impl fmt::Display for Readback {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Readback::AttenuationDb(db) => write!(f, "attenuation {db} dB"),
            Readback::ResolutionBandwidthHz(hz) => write!(f, "RBW {hz} Hz"),
            Readback::ExternalGainDb(db) => write!(f, "external gain {db} dB"),
            Readback::TraceVisible { trace, is_visible } => {
                write!(f, "trace {trace} visible {is_visible}")
            }
            Readback::TraceUnit(unit) => write!(f, "trace unit {unit}"),
            Readback::TraceReferenceLevelDb(db) => write!(f, "trace reference level {db}"),
        }
    }
}

/// Queries such as `attenuate` print a usage line and then the current value.
fn reported_value(reply: &str) -> Option<&str> {
    let mut lines = reply.lines().filter(|line| !line.is_empty());
    let usage = lines.next()?;
    let value = lines.next()?;
    let is_usage_then_value = usage.starts_with("usage:") && lines.next().is_none();
    is_usage_then_value.then(|| value.trim())
}

/// Parses the firmware's `%F` output: a number, an optional SI prefix, then `unit`.
fn parse_si_value(text: &str, unit: &str) -> Option<f32> {
    const PREFIXES: &[(char, f32)] = &[
        ('k', 1e3),
        ('M', 1e6),
        ('G', 1e9),
        ('m', 1e-3),
        // The firmware prints micro as the control character 0x1d.
        ('\u{1d}', 1e-6),
        ('n', 1e-9),
        ('p', 1e-12),
    ];
    let number = text.strip_suffix(unit)?;
    let (digits, multiplier) = PREFIXES
        .iter()
        .find_map(|&(prefix, multiplier)| {
            number
                .strip_suffix(prefix)
                .map(|digits| (digits, multiplier))
        })
        .unwrap_or((number, 1.0));
    digits.parse::<f32>().ok().map(|value| value * multiplier)
}

#[derive(Debug, PartialEq)]
struct TraceStatus<'a> {
    trace: u8,
    unit: &'a str,
    reference_level: f32,
}

/// One `{n}: {unit} {reflevel} {scale} ` line per visible trace.
fn parse_trace_status(reply: &str) -> Option<Vec<TraceStatus<'_>>> {
    reply
        .lines()
        .filter(|line| !line.trim().is_empty())
        .map(|line| {
            let fields: Vec<&str> = line.split_whitespace().collect();
            let [trace, unit, reference_level, _scale] = fields.as_slice() else {
                return None;
            };
            Some(TraceStatus {
                trace: trace.strip_suffix(':')?.parse().ok()?,
                unit,
                reference_level: reference_level.parse().ok()?,
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const ATTENUATE_REPLY: &str = "usage: attenuate 0..31|auto\r\n  30\r\n";
    const RBW_REPLY: &str = "usage: rbw 0.2..850|auto\r\n850kHz\r\n";
    const EXT_GAIN_REPLY: &str = "usage: ext_gain -100.0..+100.0\r\n-30.0\r\n";
    const TRACE_REPLY: &str = "1: dBm 30.000000000 10.000000000 \r\n";

    #[test]
    fn attenuation_is_read_from_the_value_line() {
        assert_eq!(
            Readback::AttenuationDb(30.0).is_satisfied_by(ATTENUATE_REPLY),
            Some(true)
        );
        assert_eq!(
            Readback::AttenuationDb(0.0).is_satisfied_by(ATTENUATE_REPLY),
            Some(false)
        );
    }

    #[test]
    fn fractional_attenuation_uses_an_si_prefix() {
        let reply = "usage: attenuate 0..31|auto\r\n500m\r\n";
        assert_eq!(
            Readback::AttenuationDb(0.5).is_satisfied_by(reply),
            Some(true)
        );
    }

    #[test]
    fn rbw_is_read_with_its_si_prefix() {
        assert_eq!(
            Readback::ResolutionBandwidthHz(850_000.0).is_satisfied_by(RBW_REPLY),
            Some(true)
        );
        let auto_rbw_reply = "usage: rbw 0.2..850|auto\r\n600kHz\r\n";
        assert_eq!(
            Readback::ResolutionBandwidthHz(850_000.0).is_satisfied_by(auto_rbw_reply),
            Some(false)
        );
    }

    #[test]
    fn external_gain_matches_to_its_printed_resolution() {
        assert_eq!(
            Readback::ExternalGainDb(-30.0).is_satisfied_by(EXT_GAIN_REPLY),
            Some(true)
        );
        assert_eq!(
            Readback::ExternalGainDb(-30.04).is_satisfied_by(EXT_GAIN_REPLY),
            Some(true)
        );
        assert_eq!(
            Readback::ExternalGainDb(-20.0).is_satisfied_by(EXT_GAIN_REPLY),
            Some(false)
        );
    }

    #[test]
    fn value_query_without_usage_line_is_unparseable() {
        assert_eq!(
            Readback::AttenuationDb(30.0).is_satisfied_by("30\r\n"),
            None
        );
        assert_eq!(Readback::AttenuationDb(30.0).is_satisfied_by(""), None);
    }

    #[test]
    fn trace_visibility_is_read_from_the_listed_traces() {
        let visible = |trace, is_visible| Readback::TraceVisible { trace, is_visible };
        assert_eq!(visible(1, true).is_satisfied_by(TRACE_REPLY), Some(true));
        assert_eq!(visible(2, false).is_satisfied_by(TRACE_REPLY), Some(true));
        assert_eq!(visible(2, true).is_satisfied_by(TRACE_REPLY), Some(false));
        assert_eq!(visible(1, false).is_satisfied_by(""), Some(true));
    }

    #[test]
    fn trace_unit_and_reference_level_are_read() {
        assert_eq!(
            Readback::TraceUnit("dBm").is_satisfied_by(TRACE_REPLY),
            Some(true)
        );
        assert_eq!(
            Readback::TraceUnit("dBuV").is_satisfied_by(TRACE_REPLY),
            Some(false)
        );
        assert_eq!(
            Readback::TraceReferenceLevelDb(30.0).is_satisfied_by(TRACE_REPLY),
            Some(true)
        );
        assert_eq!(
            Readback::TraceReferenceLevelDb(-10.0).is_satisfied_by(TRACE_REPLY),
            Some(false)
        );
    }

    #[test]
    fn trace_unit_cannot_be_confirmed_without_a_visible_trace() {
        assert_eq!(Readback::TraceUnit("dBm").is_satisfied_by(""), Some(false));
    }

    #[test]
    fn malformed_trace_reply_is_unparseable() {
        assert_eq!(
            Readback::TraceUnit("dBm").is_satisfied_by("usage: trace\r\n"),
            None
        );
    }
}
