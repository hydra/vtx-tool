use crate::state::VtxState;
use crate::theme::Palette;
use crate::worker::HISTORY_WINDOW_SECS;
use eframe::egui;
use egui::{Color32, RichText};
use egui_plot::{Corner, Legend, Line, Plot, PlotPoints, PlotResponse, PlotUi};
use std::collections::VecDeque;

pub const TEMPERATURE_RANGE_C: (f64, f64) = (0.0, 125.0);

const MISSING_VALUE: &str = "\u{2014}";

const PA_TEMPERATURE_NAME: &str = "PA (NTC)";
const MCU_TEMPERATURE_NAME: &str = "MCU";

/// A plot whose x axis is the shared history clock, showing the most recent
/// history window.
pub fn time_axis<'a>(plot: Plot<'a>, latest_t: f64, reset: bool) -> Plot<'a> {
    let plot = plot
        .include_x(latest_t - HISTORY_WINDOW_SECS)
        .include_x(latest_t)
        .x_axis_label("seconds")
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

pub fn fixed_range_plot<'a>(id: &str, (min, max): (f64, f64)) -> Plot<'a> {
    let time_only = [true, false];
    Plot::new(id)
        .default_y_bounds(min, max)
        .allow_drag(time_only)
        .allow_zoom(time_only)
        .allow_scroll(time_only)
}

pub fn offer_reset(response: &egui::Response, reset_requested: &mut bool) {
    response.context_menu(|ui| {
        if ui.button("Reset").clicked() {
            *reset_requested = true;
        }
    });
}

pub struct HoverValue {
    pub name: &'static str,
    pub color: Option<Color32>,
    pub value: Option<String>,
}

pub fn show_values_tooltip(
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
pub fn sample_at<T: Copy>(history: &VecDeque<(f64, T)>, t: f64) -> Option<T> {
    let &(last_t, _) = history.back()?;
    if t > last_t {
        return None;
    }
    let taken_by_t = history.partition_point(|&(sample_t, _)| sample_t <= t);
    let index = taken_by_t.checked_sub(1)?;
    history.get(index).map(|&(_, value)| value)
}

pub fn f32_points(history: &VecDeque<(f64, f32)>) -> PlotPoints<'static> {
    history.iter().map(|&(t, y)| [t, y as f64]).collect()
}

fn format_celsius(celsius: f32) -> String {
    format!("{celsius:.1} \u{b0}C")
}

/// The PA and MCU temperatures the VTX has reported.
pub struct TemperatureHistory {
    pa_temp_c: VecDeque<(f64, f32)>,
    mcu_temp_c: VecDeque<(f64, f32)>,
}

impl TemperatureHistory {
    pub fn take(vtx: &VtxState) -> Self {
        Self {
            pa_temp_c: vtx.pa_temp_history.clone(),
            mcu_temp_c: vtx.mcu_temp_history.clone(),
        }
    }

    pub fn latest_time(&self) -> Option<f64> {
        [self.pa_temp_c.back(), self.mcu_temp_c.back()]
            .into_iter()
            .flatten()
            .map(|&(t, _)| t)
            .reduce(f64::max)
    }

    pub fn add_lines(&self, plot_ui: &mut PlotUi, palette: &Palette) {
        plot_ui.line(
            Line::new(PA_TEMPERATURE_NAME, f32_points(&self.pa_temp_c)).color(palette.temp_pa),
        );
        plot_ui.line(
            Line::new(MCU_TEMPERATURE_NAME, f32_points(&self.mcu_temp_c)).color(palette.temp_mcu),
        );
    }

    pub fn hover_values(&self, t: f64, palette: &Palette) -> Vec<HoverValue> {
        vec![
            HoverValue {
                name: PA_TEMPERATURE_NAME,
                color: Some(palette.temp_pa),
                value: sample_at(&self.pa_temp_c, t).map(format_celsius),
            },
            HoverValue {
                name: MCU_TEMPERATURE_NAME,
                color: Some(palette.temp_mcu),
                value: sample_at(&self.mcu_temp_c, t).map(format_celsius),
            },
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sample_at_holds_the_latest_value_taken_by_that_time() {
        let history: VecDeque<(f64, u16)> = [(1.0, 10), (2.0, 20), (3.0, 30)].into();
        assert_eq!(sample_at(&history, 0.5), None);
        assert_eq!(sample_at(&history, 1.0), Some(10));
        assert_eq!(sample_at(&history, 2.9), Some(20));
        assert_eq!(sample_at(&history, 3.0), Some(30));
        assert_eq!(sample_at(&history, 3.1), None);
    }
}
