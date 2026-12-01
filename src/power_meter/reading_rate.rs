//! How many readings per second a meter actually delivers, measured over a sliding window.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

const WINDOW: Duration = Duration::from_secs(2);

#[derive(Default)]
pub(super) struct ReadingRate {
    first_reading_at: Option<Instant>,
    readings: VecDeque<Instant>,
}

impl ReadingRate {
    pub(super) fn record(&mut self, taken_at: Instant) {
        self.first_reading_at.get_or_insert(taken_at);
        self.readings.push_back(taken_at);
        self.discard_older_than_window(taken_at);
    }

    /// Readings within the window, divided by the window, or by the time since the first
    /// reading while that is still shorter, so a stalled meter falls towards zero.
    pub(super) fn per_second(&self, now: Instant) -> Option<f64> {
        let first_reading_at = self.first_reading_at?;
        let observed_for = now.duration_since(first_reading_at).min(WINDOW);
        let readings_in_window = self
            .readings
            .iter()
            .filter(|&&taken_at| now.duration_since(taken_at) <= WINDOW)
            .count();
        let is_measurable = readings_in_window >= 2 && !observed_for.is_zero();
        is_measurable.then(|| readings_in_window as f64 / observed_for.as_secs_f64())
    }

    fn discard_older_than_window(&mut self, now: Instant) {
        while self
            .readings
            .front()
            .is_some_and(|&taken_at| now.duration_since(taken_at) > WINDOW)
        {
            self.readings.pop_front();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rate_after_steady_readings(interval: Duration, count: u32) -> Option<f64> {
        let start = Instant::now();
        let mut rate = ReadingRate::default();
        for i in 0..count {
            rate.record(start + interval * i);
        }
        rate.per_second(start + interval * count)
    }

    #[test]
    fn steady_readings_report_their_rate_once_the_window_is_full() {
        let rate = rate_after_steady_readings(Duration::from_millis(40), 100).unwrap_or_default();
        assert!((rate - 25.0).abs() < 1.0, "rate: {rate}");
    }

    #[test]
    fn steady_readings_report_their_rate_before_the_window_is_full() {
        let rate = rate_after_steady_readings(Duration::from_millis(40), 10).unwrap_or_default();
        assert!((rate - 25.0).abs() < 1.0, "rate: {rate}");
    }

    #[test]
    fn a_single_reading_has_no_rate() {
        assert_eq!(
            rate_after_steady_readings(Duration::from_millis(40), 1),
            None
        );
    }

    #[test]
    fn a_stalled_meter_has_no_rate() {
        let start = Instant::now();
        let mut rate = ReadingRate::default();
        rate.record(start);
        rate.record(start + Duration::from_millis(40));
        assert_eq!(rate.per_second(start + WINDOW * 2), None);
    }
}
