use super::format_power;
use crate::state::SharedHandles;
use crate::theme;
use crate::worker::HISTORY_WINDOW_SECS;
use eframe::egui;
use egui::{Color32, RichText};
use egui_plot::{
    log_grid_spacer, Corner, GridInput, GridMark, Legend, Line, Plot, PlotPoints, PlotResponse,
};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

const PLOT_HEIGHT: f32 = 180.0;
const PLOT_COUNT: usize = 3;
const EQUAL_WIDTH_FRACTIONS: [f32; PLOT_COUNT] = [1.0 / PLOT_COUNT as f32; PLOT_COUNT];
const PLOT_DIVIDER_WIDTH: f32 = 8.0;
const MIN_PLOT_WIDTH: f32 = 120.0;
const LINK_GROUP: &str = "calibration_history_plots";

const TEMPERATURE_RANGE_C: (f64, f64) = (0.0, 125.0);
const MAX_VOLTS: f64 = 3.5;
const SUPPLY_RAIL_VOLTS: f64 = 3.33;
const MILLIVOLTS_PER_VOLT: f64 = 1000.0;

const DB_PER_DECADE: f64 = 10.0;
// Gives the 2..9 lines of each decade a shared step size, so egui_plot fades
// them in together once they have room, like the minor lines on log paper.
const LOG_PAPER_MINOR_STEP_DB: f64 = 1.0;
// Beyond this many decades the minor lines can never be shown, so plain
// decade spacing from egui_plot is used instead of enumerating them.
const MAX_LOG_PAPER_DECADES: f64 = 30.0;
const MIN_LOG_PAPER_MARKS: usize = 2;

const MISSING_VALUE: &str = "\u{2014}";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum PowerPlotScale {
    #[default]
    Dbm,
    Milliwatts,
}

impl PowerPlotScale {
    pub const ALL: [Self; 2] = [Self::Dbm, Self::Milliwatts];

    pub fn label(self) -> &'static str {
        match self {
            Self::Dbm => "dBm",
            Self::Milliwatts => "mW",
        }
    }
}

pub struct HistoryPlotsState {
    width_fractions: [f32; PLOT_COUNT],
    reset_requested: bool,
}

impl Default for HistoryPlotsState {
    fn default() -> Self {
        Self {
            width_fractions: EQUAL_WIDTH_FRACTIONS,
            reset_requested: false,
        }
    }
}

struct HistorySnapshot {
    power_mw: VecDeque<(f64, f32)>,
    pa_temp_c: VecDeque<(f64, f32)>,
    mcu_temp_c: VecDeque<(f64, f32)>,
    vbias_mv: VecDeque<(f64, u16)>,
    detector_mv: VecDeque<(f64, u16)>,
    pa_enabled: VecDeque<(f64, bool)>,
}

impl HistorySnapshot {
    fn take(shared: &SharedHandles) -> Self {
        let power_mw = shared.meter.lock().unwrap().power_history.clone();
        let vtx = shared.vtx.lock().unwrap();
        Self {
            power_mw,
            pa_temp_c: vtx.pa_temp_history.clone(),
            mcu_temp_c: vtx.mcu_temp_history.clone(),
            vbias_mv: vtx.vbias_mv_history.clone(),
            detector_mv: vtx.detector_mv_history.clone(),
            pa_enabled: vtx.pa_enabled_history.clone(),
        }
    }

    fn latest_time(&self) -> f64 {
        [
            self.power_mw.back().map(|&(t, _)| t),
            self.pa_temp_c.back().map(|&(t, _)| t),
            self.mcu_temp_c.back().map(|&(t, _)| t),
            self.vbias_mv.back().map(|&(t, _)| t),
            self.detector_mv.back().map(|&(t, _)| t),
            self.pa_enabled.back().map(|&(t, _)| t),
        ]
        .into_iter()
        .flatten()
        .fold(0.0, f64::max)
    }
}

/// The RF power, temperature and voltage graphs, side by side with draggable
/// dividers between them and a shared, linked time axis.
pub fn show(
    ui: &mut egui::Ui,
    shared: &SharedHandles,
    state: &mut HistoryPlotsState,
    power_scale: PowerPlotScale,
) {
    let history = HistorySnapshot::take(shared);
    let latest_t = history.latest_time();
    let palette = theme::palette(ui);
    let reset = std::mem::take(&mut state.reset_requested);
    let plots_width =
        (ui.available_width() - (PLOT_COUNT - 1) as f32 * PLOT_DIVIDER_WIDTH).max(0.0);
    let widths = state.width_fractions.map(|fraction| fraction * plots_width);

    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 0.0;

        let power = power_plot(power_scale, latest_t, reset, widths[0]);
        let response = power.show(ui, |plot_ui| {
            plot_ui.line(Line::new(
                format!("Power ({})", power_scale.label()),
                power_points(&history.power_mw, power_scale),
            ));
        });
        show_values_tooltip(&response, |t| {
            vec![HoverValue {
                name: "Power",
                color: None,
                value: sample_at(&history.power_mw, t).map(format_power_with_dbm),
            }]
        });
        offer_reset(&response.response, state);

        plot_divider(ui, &mut state.width_fractions, 0, plots_width);

        let temperature = time_linked(
            fixed_range_plot("temperature_history_plot", TEMPERATURE_RANGE_C),
            latest_t,
            reset,
            widths[1],
        )
        .y_axis_label("°C");
        let response = temperature.show(ui, |plot_ui| {
            plot_ui
                .line(Line::new("PA (NTC)", f32_points(&history.pa_temp_c)).color(palette.temp_pa));
            plot_ui.line(Line::new("MCU", f32_points(&history.mcu_temp_c)).color(palette.temp_mcu));
        });
        show_values_tooltip(&response, |t| {
            vec![
                HoverValue {
                    name: "PA (NTC)",
                    color: Some(palette.temp_pa),
                    value: sample_at(&history.pa_temp_c, t).map(format_celsius),
                },
                HoverValue {
                    name: "MCU",
                    color: Some(palette.temp_mcu),
                    value: sample_at(&history.mcu_temp_c, t).map(format_celsius),
                },
            ]
        });
        offer_reset(&response.response, state);

        plot_divider(ui, &mut state.width_fractions, 1, plots_width);

        let voltage = time_linked(
            fixed_range_plot("voltage_history_plot", (0.0, MAX_VOLTS)),
            latest_t,
            reset,
            widths[2],
        )
        .y_axis_label("V");
        let response = voltage.show(ui, |plot_ui| {
            plot_ui.line(
                Line::new("Vbias (DAC)", millivolt_points(&history.vbias_mv))
                    .color(palette.voltage_vbias),
            );
            plot_ui.line(
                Line::new("Vdet", millivolt_points(&history.detector_mv))
                    .color(palette.voltage_vdet),
            );
            plot_ui.line(
                Line::new("Vref (PA enable)", pa_enable_points(&history.pa_enabled))
                    .color(palette.voltage_vref),
            );
        });
        show_values_tooltip(&response, |t| {
            vec![
                HoverValue {
                    name: "Vbias (DAC)",
                    color: Some(palette.voltage_vbias),
                    value: sample_at(&history.vbias_mv, t).map(format_millivolts),
                },
                HoverValue {
                    name: "Vdet",
                    color: Some(palette.voltage_vdet),
                    value: sample_at(&history.detector_mv, t).map(format_millivolts),
                },
                HoverValue {
                    name: "Vref (PA enable)",
                    color: Some(palette.voltage_vref),
                    value: sample_at(&history.pa_enabled, t).map(format_pa_enable),
                },
            ]
        });
        offer_reset(&response.response, state);
    });
}

fn time_linked<'a>(plot: Plot<'a>, latest_t: f64, reset: bool, width: f32) -> Plot<'a> {
    let plot = plot
        .width(width)
        .height(PLOT_HEIGHT)
        .include_x(latest_t - HISTORY_WINDOW_SECS)
        .include_x(latest_t)
        .x_axis_label("seconds")
        .link_axis(LINK_GROUP, [true, false])
        .link_cursor(LINK_GROUP, [true, false])
        // Keeps the crosshair but drops its single-point label, since the
        // tooltip lists every series at the hovered time instead.
        .label_formatter(|_| None)
        .legend(Legend::default().position(Corner::LeftBottom));
    if reset {
        plot.reset()
    } else {
        plot
    }
}

fn fixed_range_plot<'a>(id: &str, (min, max): (f64, f64)) -> Plot<'a> {
    let time_only = [true, false];
    Plot::new(id)
        .default_y_bounds(min, max)
        .allow_drag(time_only)
        .allow_zoom(time_only)
        .allow_scroll(time_only)
}

fn power_plot<'a>(scale: PowerPlotScale, latest_t: f64, reset: bool, width: f32) -> Plot<'a> {
    // A separate id per scale, so bounds zoomed in one unit are never reused
    // as if they were in the other.
    let plot = match scale {
        PowerPlotScale::Dbm => Plot::new("power_history_plot_dbm")
            .y_grid_spacer(log_paper_grid_marks)
            .y_axis_formatter(log_paper_label),
        PowerPlotScale::Milliwatts => Plot::new("power_history_plot_mw"),
    };
    time_linked(plot, latest_t, reset, width).y_axis_label(scale.label())
}

fn offer_reset(response: &egui::Response, state: &mut HistoryPlotsState) {
    response.context_menu(|ui| {
        if ui.button("Reset").clicked() {
            state.reset_requested = true;
        }
    });
}

struct HoverValue {
    name: &'static str,
    color: Option<Color32>,
    value: Option<String>,
}

fn show_values_tooltip(
    response: &PlotResponse<()>,
    values_at: impl FnOnce(f64) -> Vec<HoverValue>,
) {
    let Some(pointer) = response.response.hover_pos() else {
        return;
    };
    let t = response.transform.value_from_position(pointer).x;
    let values = values_at(t);
    response.response.clone().on_hover_ui_at_pointer(|ui| {
        egui::Grid::new("history_plot_values")
            .num_columns(2)
            .show(ui, |ui| {
                ui.label("Time");
                ui.label(format!("{t:.2} s"));
                ui.end_row();
                for value in values {
                    let name = RichText::new(value.name);
                    ui.label(match value.color {
                        Some(color) => name.color(color),
                        None => name,
                    });
                    ui.label(value.value.as_deref().unwrap_or(MISSING_VALUE));
                    ui.end_row();
                }
            });
    });
}

/// The most recent sample taken at or before `t`, i.e. the value the device
/// was last known to have at that time.
fn sample_at<T: Copy>(history: &VecDeque<(f64, T)>, t: f64) -> Option<T> {
    let &(last_t, _) = history.back()?;
    if t > last_t {
        return None;
    }
    let taken_by_t = history.partition_point(|&(sample_t, _)| sample_t <= t);
    let index = taken_by_t.checked_sub(1)?;
    history.get(index).map(|&(_, value)| value)
}

fn format_power_with_dbm(mw: f32) -> String {
    if mw > 0.0 {
        format!("{} ({:.2} dBm)", format_power(mw), milliwatts_to_dbm(mw))
    } else {
        format_power(mw)
    }
}

fn format_celsius(celsius: f32) -> String {
    format!("{celsius:.1} \u{b0}C")
}

fn format_millivolts(mv: u16) -> String {
    format!("{:.3} V", mv as f64 / MILLIVOLTS_PER_VOLT)
}

fn format_pa_enable(enabled: bool) -> String {
    if enabled {
        format!("{SUPPLY_RAIL_VOLTS:.2} V (on)")
    } else {
        "0 V (off)".to_string()
    }
}

fn milliwatts_to_dbm(mw: f32) -> f64 {
    DB_PER_DECADE * (mw as f64).log10()
}

fn power_points(history: &VecDeque<(f64, f32)>, scale: PowerPlotScale) -> PlotPoints<'static> {
    match scale {
        PowerPlotScale::Dbm => history
            .iter()
            .filter(|&&(_, mw)| mw > 0.0)
            .map(|&(t, mw)| [t, milliwatts_to_dbm(mw)])
            .collect(),
        PowerPlotScale::Milliwatts => f32_points(history),
    }
}

fn f32_points(history: &VecDeque<(f64, f32)>) -> PlotPoints<'static> {
    history.iter().map(|&(t, y)| [t, y as f64]).collect()
}

fn millivolt_points(history: &VecDeque<(f64, u16)>) -> PlotPoints<'static> {
    history
        .iter()
        .map(|&(t, mv)| [t, mv as f64 / MILLIVOLTS_PER_VOLT])
        .collect()
}

/// Drawn as a step trace, since the PA enable pin is a digital output that
/// holds its level until the next sample.
fn pa_enable_points(history: &VecDeque<(f64, bool)>) -> PlotPoints<'static> {
    let volts = |enabled: bool| if enabled { SUPPLY_RAIL_VOLTS } else { 0.0 };
    let mut points = Vec::with_capacity(history.len() * 2);
    let mut previous: Option<f64> = None;
    for &(t, enabled) in history {
        let v = volts(enabled);
        if let Some(previous_v) = previous {
            points.push([t, previous_v]);
        }
        points.push([t, v]);
        previous = Some(v);
    }
    points.into()
}

/// Grid lines at 1..9 x each power of ten milliwatts, expressed in dBm.
fn log_paper_grid_marks(input: GridInput) -> Vec<GridMark> {
    let (lo, hi) = input.bounds;
    let first_decade = (lo / DB_PER_DECADE).floor();
    let last_decade = (hi / DB_PER_DECADE).ceil();
    let fallback = |input: GridInput| log_grid_spacer(10)(input);
    if last_decade - first_decade > MAX_LOG_PAPER_DECADES {
        return fallback(input);
    }
    let marks: Vec<GridMark> = (first_decade as i32..=last_decade as i32)
        .flat_map(|decade| {
            (1..=9).map(move |multiple| GridMark {
                value: decade as f64 * DB_PER_DECADE + DB_PER_DECADE * (multiple as f64).log10(),
                step_size: if multiple == 1 {
                    DB_PER_DECADE
                } else {
                    LOG_PAPER_MINOR_STEP_DB
                },
            })
        })
        .filter(|mark| (lo..=hi).contains(&mark.value))
        .collect();
    // A range narrower than the gap between two log-paper lines would
    // otherwise show no grid at all.
    if marks.len() < MIN_LOG_PAPER_MARKS {
        return fallback(input);
    }
    marks
}

fn log_paper_label(mark: GridMark, _range: &std::ops::RangeInclusive<f64>) -> String {
    let decimals = if mark.step_size >= DB_PER_DECADE {
        0
    } else {
        (-mark.step_size.log10().round()).max(1.0) as usize
    };
    format!("{:.*}", decimals, mark.value)
}

/// A vertical drag handle between two graphs; dragging moves width from one
/// to the other, double-clicking makes all the graphs equal width again.
fn plot_divider(
    ui: &mut egui::Ui,
    width_fractions: &mut [f32; PLOT_COUNT],
    left_index: usize,
    plots_width: f32,
) {
    let (rect, response) = ui.allocate_exact_size(
        egui::vec2(PLOT_DIVIDER_WIDTH, PLOT_HEIGHT),
        egui::Sense::click_and_drag(),
    );
    let response = response
        .on_hover_cursor(egui::CursorIcon::ResizeHorizontal)
        .on_hover_text("Drag to resize the graphs, double-click to make them equal.");
    if response.double_clicked() {
        *width_fractions = EQUAL_WIDTH_FRACTIONS;
    } else if response.dragged() && plots_width > 0.0 {
        move_divider(
            width_fractions,
            left_index,
            response.drag_delta().x / plots_width,
            MIN_PLOT_WIDTH / plots_width,
        );
    }
    let stroke = if response.hovered() || response.dragged() {
        ui.style().interact(&response).fg_stroke
    } else {
        ui.visuals().widgets.noninteractive.bg_stroke
    };
    ui.painter().vline(rect.center().x, rect.y_range(), stroke);
}

fn move_divider(
    width_fractions: &mut [f32; PLOT_COUNT],
    left_index: usize,
    delta: f32,
    min_fraction: f32,
) {
    let pair = width_fractions[left_index] + width_fractions[left_index + 1];
    let min_fraction = min_fraction.min(pair / 2.0);
    let left = (width_fractions[left_index] + delta).clamp(min_fraction, pair - min_fraction);
    width_fractions[left_index] = left;
    width_fractions[left_index + 1] = pair - left;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn marks_for(lo: f64, hi: f64) -> Vec<GridMark> {
        log_paper_grid_marks(GridInput {
            bounds: (lo, hi),
            base_step_size: 0.5,
        })
    }

    #[test]
    fn log_paper_marks_sit_at_one_to_nine_times_each_decade() {
        let values: Vec<f64> = marks_for(-0.4, 10.4).iter().map(|m| m.value).collect();
        let expected: Vec<f64> = (1..=10)
            .map(|multiple| DB_PER_DECADE * (multiple as f64).log10())
            .collect();
        assert_eq!(values.len(), expected.len());
        for (value, expected) in values.iter().zip(expected) {
            assert!((value - expected).abs() < 1e-9, "{value} != {expected}");
        }
    }

    #[test]
    fn log_paper_decade_lines_are_the_strongest() {
        let marks = marks_for(-0.4, 10.4);
        assert_eq!(marks[0].step_size, DB_PER_DECADE);
        assert_eq!(marks[1].step_size, LOG_PAPER_MINOR_STEP_DB);
        assert_eq!(marks.last().unwrap().step_size, DB_PER_DECADE);
    }

    #[test]
    fn log_paper_falls_back_to_uniform_grid_when_too_narrow() {
        let marks = marks_for(20.5, 22.5);
        assert!(marks.len() >= MIN_LOG_PAPER_MARKS);
    }

    #[test]
    fn divider_moves_width_between_neighbours_only() {
        let mut fractions = EQUAL_WIDTH_FRACTIONS;
        move_divider(&mut fractions, 0, 0.1, 0.05);
        assert!((fractions[0] - (1.0 / 3.0 + 0.1)).abs() < 1e-6);
        assert!((fractions[1] - (1.0 / 3.0 - 0.1)).abs() < 1e-6);
        assert_eq!(fractions[2], EQUAL_WIDTH_FRACTIONS[2]);
    }

    #[test]
    fn divider_keeps_minimum_width() {
        let mut fractions = EQUAL_WIDTH_FRACTIONS;
        move_divider(&mut fractions, 1, 1.0, 0.1);
        assert!((fractions[2] - 0.1).abs() < 1e-6);
        assert!((fractions.iter().sum::<f32>() - 1.0).abs() < 1e-6);
    }

    #[test]
    fn sample_at_holds_the_latest_value_taken_by_that_time() {
        let history: VecDeque<(f64, u16)> = [(1.0, 10), (2.0, 20), (3.0, 30)].into();
        assert_eq!(sample_at(&history, 0.5), None);
        assert_eq!(sample_at(&history, 1.0), Some(10));
        assert_eq!(sample_at(&history, 2.9), Some(20));
        assert_eq!(sample_at(&history, 3.0), Some(30));
        assert_eq!(sample_at(&history, 3.1), None);
    }

    #[test]
    fn pa_enable_is_drawn_as_steps() {
        let history: VecDeque<(f64, bool)> = [(0.0, false), (1.0, true)].into();
        let points: Vec<[f64; 2]> = pa_enable_points(&history)
            .points()
            .iter()
            .map(|p| [p.x, p.y])
            .collect();
        assert_eq!(
            points,
            vec![[0.0, 0.0], [1.0, 0.0], [1.0, SUPPLY_RAIL_VOLTS]]
        );
    }
}
