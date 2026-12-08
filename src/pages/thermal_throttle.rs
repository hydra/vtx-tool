use crate::app::grid_label;
use crate::msp::{DeciCelsius, PaThermalStatus};
use crate::pages::history_plot::{
    self, fixed_range_plot, offer_reset, show_values_tooltip, TemperatureHistory,
    TEMPERATURE_RANGE_C,
};
use crate::state::SharedHandles;
use crate::theme::{self, Palette};
use crate::thermal_throttle::{
    self, assess_limit, LimitAssessment, PaThermalSupport, LOW_LIMIT_WARNING_THRESHOLD,
};
use crate::worker::Command;
use eframe::egui;
use egui_plot::{HLine, LineStyle};
use std::sync::mpsc::Sender;

const MISSING_VALUE: &str = "\u{2014}";
const NOT_SUPPORTED: &str = "Not supported by this firmware";
const LIMIT_DRAG_SPEED_C: f64 = 0.1;
const PLOT_HEIGHT: f32 = 240.0;
const ACTIVE_LIMIT_NAME: &str = "Active limit";
const TARGET_LIMIT_NAME: &str = "Default limit";

#[derive(Default)]
pub struct ThermalThrottlePageState {
    limit_c: f32,
    synced_active_limit: Option<DeciCelsius>,
    show_above_recommended_confirm: bool,
    plot_reset_requested: bool,
}

impl ThermalThrottlePageState {
    fn limit(&self) -> DeciCelsius {
        DeciCelsius::from_celsius(self.limit_c)
    }

    /// Follows the VTX whenever its active limit changes, e.g. once an
    /// applied limit is confirmed or a different VTX is connected.
    fn sync_with(&mut self, status: &PaThermalStatus) {
        if self.synced_active_limit != Some(status.active_limit) {
            self.synced_active_limit = Some(status.active_limit);
            self.limit_c = status.active_limit.celsius();
        }
    }
}

/// The thermal throttle rows of a two-column status grid.
pub fn show_status_rows(
    ui: &mut egui::Ui,
    pa_thermal: &PaThermalSupport,
    session_active: Option<bool>,
) {
    let status = pa_thermal.status();
    let format_temperature = |select: fn(&PaThermalStatus) -> DeciCelsius| -> String {
        status
            .map(|status| select(status).to_string())
            .unwrap_or_else(|| MISSING_VALUE.to_string())
    };

    grid_label(ui, "Thermal throttle");
    ui.label(match (pa_thermal, status) {
        (PaThermalSupport::Unsupported, _) => NOT_SUPPORTED.to_string(),
        (_, Some(status)) => thermal_throttle::state_label(status.state, session_active),
        (_, None) => MISSING_VALUE.to_string(),
    });
    ui.end_row();

    grid_label(ui, "Thermal source");
    ui.label(
        status
            .map(|status| thermal_throttle::source_label(status.source))
            .unwrap_or_else(|| MISSING_VALUE.to_string()),
    );
    ui.end_row();

    grid_label(ui, "Thermal source temperature");
    ui.label(format_temperature(|status| status.source_temperature));
    ui.end_row();

    grid_label(ui, "Thermal default limit");
    ui.label(format_temperature(|status| status.target_limit));
    ui.end_row();

    grid_label(ui, "Thermal active limit");
    ui.label(format_temperature(|status| status.active_limit));
    ui.end_row();
}

pub fn show(
    ui: &mut egui::Ui,
    shared: &SharedHandles,
    cmd_tx: &Sender<Command>,
    page: &mut ThermalThrottlePageState,
) {
    let (is_vtx_ready, pa_thermal, session_active, is_eeprom_write_pending, temperature) = {
        let vtx = shared.vtx.lock().unwrap();
        (
            vtx.port_state.is_ready(),
            vtx.pa_thermal,
            vtx.status.as_ref().and_then(|status| status.session_active),
            vtx.power_table_layout
                .as_ref()
                .is_some_and(|layout| layout.layout_dirty),
            TemperatureHistory::take(&vtx),
        )
    };
    let palette = theme::palette(ui);
    let status = pa_thermal.status().copied();
    if let Some(status) = &status {
        page.sync_with(status);
    }

    ui.heading("Thermal Throttle");
    if pa_thermal.is_unsupported() {
        ui.colored_label(palette.warning, NOT_SUPPORTED);
    }

    egui::Grid::new("thermal_throttle_status_grid")
        .num_columns(2)
        .show(ui, |ui| show_status_rows(ui, &pa_thermal, session_active));

    ui.separator();
    let can_configure = is_vtx_ready && status.is_some();
    ui.add_enabled_ui(can_configure, |ui| {
        show_limit_editor(
            ui,
            palette,
            status.as_ref(),
            is_eeprom_write_pending,
            cmd_tx,
            page,
        );
    });

    ui.separator();
    show_temperature_plot(ui, palette, &temperature, status.as_ref(), page);

    if page.show_above_recommended_confirm {
        show_above_recommended_confirm(ui, status.as_ref(), cmd_tx, page);
    }
}

fn show_limit_editor(
    ui: &mut egui::Ui,
    palette: &Palette,
    status: Option<&PaThermalStatus>,
    is_eeprom_write_pending: bool,
    cmd_tx: &Sender<Command>,
    page: &mut ThermalThrottlePageState,
) {
    egui::Grid::new("thermal_throttle_config_grid")
        .num_columns(2)
        .show(ui, |ui| {
            grid_label(ui, "Limit");
            ui.horizontal(|ui| {
                ui.add(
                    egui::DragValue::new(&mut page.limit_c)
                        .range(DeciCelsius::MIN.celsius()..=DeciCelsius::MAX.celsius())
                        .speed(LIMIT_DRAG_SPEED_C)
                        .fixed_decimals(1)
                        .suffix(" \u{b0}C"),
                );
                if let Some(status) = status {
                    show_limit_warning(ui, palette, page.limit(), status.target_limit);
                }
            });
            ui.end_row();

            grid_label(ui, "");
            ui.horizontal(|ui| {
                if ui.button("Apply").clicked() {
                    request_apply(status, cmd_tx, page);
                }
                let reset_clicked = ui
                    .button("Reset to default")
                    .on_hover_text("Set the limit back to this target's default.")
                    .clicked();
                if let Some(status) = status.filter(|_| reset_clicked) {
                    page.limit_c = status.target_limit.celsius();
                }
            });
            ui.end_row();

            if let Some(status) = status {
                grid_label(ui, "");
                show_save_state(ui, palette, page.limit(), status, is_eeprom_write_pending);
                ui.end_row();
            }
        });
}

fn show_limit_warning(
    ui: &mut egui::Ui,
    palette: &Palette,
    limit: DeciCelsius,
    recommended_maximum: DeciCelsius,
) {
    match assess_limit(limit, recommended_maximum) {
        LimitAssessment::AboveRecommendedMaximum => {
            ui.colored_label(
                palette.warning,
                format!(
                    "\u{26a0} Above this target's recommended maximum of {recommended_maximum}"
                ),
            );
        }
        LimitAssessment::Low => {
            ui.colored_label(
                palette.warning,
                format!(
                    "\u{26a0} Below {LOW_LIMIT_WARNING_THRESHOLD}, the PA may be throttled all the time"
                ),
            );
        }
        LimitAssessment::Recommended => {}
    }
}

fn show_save_state(
    ui: &mut egui::Ui,
    palette: &Palette,
    limit: DeciCelsius,
    status: &PaThermalStatus,
    is_eeprom_write_pending: bool,
) {
    if limit != status.active_limit {
        ui.colored_label(palette.warning, "Limit not applied");
    } else if is_eeprom_write_pending {
        ui.colored_label(palette.warning, "EEPROM write in progress...");
    } else {
        ui.colored_label(palette.success, "Limit saved");
    }
}

fn request_apply(
    status: Option<&PaThermalStatus>,
    cmd_tx: &Sender<Command>,
    page: &mut ThermalThrottlePageState,
) {
    let Some(status) = status else {
        return;
    };
    match assess_limit(page.limit(), status.target_limit) {
        LimitAssessment::AboveRecommendedMaximum => page.show_above_recommended_confirm = true,
        LimitAssessment::Low | LimitAssessment::Recommended => send_limit(cmd_tx, page.limit()),
    }
}

fn send_limit(cmd_tx: &Sender<Command>, limit: DeciCelsius) {
    if let Err(e) = cmd_tx.send(Command::SetPaThermalLimit(limit)) {
        log::error!(target: "vtx", "failed to queue PA thermal limit. limit: {limit}, error: {e}");
    }
}

fn show_above_recommended_confirm(
    ui: &mut egui::Ui,
    status: Option<&PaThermalStatus>,
    cmd_tx: &Sender<Command>,
    page: &mut ThermalThrottlePageState,
) {
    let Some(status) = status else {
        page.show_above_recommended_confirm = false;
        return;
    };
    let limit = page.limit();
    let mut open = true;
    let mut confirmed = false;
    let mut cancelled = false;
    egui::Window::new("Confirm Thermal Limit")
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .open(&mut open)
        .show(ui.ctx(), |ui| {
            ui.label(format!(
                "{limit} is above this target's recommended maximum of {}.",
                status.target_limit
            ));
            ui.label("Running the PA this hot may damage it. Apply anyway?");
            ui.horizontal(|ui| {
                if ui.button("Yes, apply").clicked() {
                    confirmed = true;
                }
                if ui.button("Cancel").clicked() {
                    cancelled = true;
                }
            });
        });
    if confirmed {
        send_limit(cmd_tx, limit);
    }
    if confirmed || cancelled || !open {
        page.show_above_recommended_confirm = false;
    }
}

fn show_temperature_plot(
    ui: &mut egui::Ui,
    palette: &Palette,
    temperature: &TemperatureHistory,
    status: Option<&PaThermalStatus>,
    page: &mut ThermalThrottlePageState,
) {
    let reset = std::mem::take(&mut page.plot_reset_requested);
    let latest_t = temperature.latest_time().unwrap_or_default();
    let plot = history_plot::time_axis(
        fixed_range_plot("thermal_throttle_temperature_plot", TEMPERATURE_RANGE_C),
        latest_t,
        reset,
    )
    .height(PLOT_HEIGHT)
    .y_axis_label("\u{b0}C");
    let response = plot.show(ui, |plot_ui| {
        temperature.add_lines(plot_ui, palette);
        if let Some(status) = status {
            plot_ui.hline(
                HLine::new(TARGET_LIMIT_NAME, status.target_limit.celsius())
                    .color(palette.thermal_limit_target)
                    .style(LineStyle::dashed_loose()),
            );
            plot_ui.hline(
                HLine::new(ACTIVE_LIMIT_NAME, status.active_limit.celsius())
                    .color(palette.thermal_limit_active),
            );
        }
    });
    show_values_tooltip(&response, |t| temperature.hover_values(t, palette));
    offer_reset(&response.response, &mut page.plot_reset_requested);
}
