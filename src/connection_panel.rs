//! Connection panel for the VTX and the power meter.
//!
//! Requirements:
//! - Each device has a port, plus a meter type for the power meter, and a single
//!   Connect/Disconnect button, with the device's status (and its last error) shown above it.
//! - Port and meter type can only be changed while that device is disconnected.
//! - Disconnect is available in every connected state, including Connecting, Not Responding
//!   and Lost Communication, so a silent device can always be released.
//! - "Connect all" connects each disconnected device that has a port set; "Disconnect all"
//!   disconnects whatever is connected. Neither device is required by the other.
//! - The VTX is usable on its own; calibration needs both devices (see `OverallState`).
//! - During a calibration run every disconnect button is disabled, and the overall status
//!   shows "Calibrating" instead of "Ready".
//!
//! Presentation: every row lives in one two-column grid so the columns line up. The left
//! column holds labels, the right column holds statuses, inputs and buttons. Each port input
//! shares its cell with that device's Connect/Disconnect button. Groups
//! of rows are separated by blank grid rows rather than spacers, which would sit outside the
//! grid and break the alignment.

use crate::app::grid_label;
use crate::conn_status::{self, OverallState, PortState};
use crate::power_meter::PowerMeterKind;
use crate::settings::AppSettings;
use crate::state::SharedHandles;
use crate::theme;
use crate::worker::{self, Command, SharedSweep};
use eframe::egui;
use std::sync::mpsc::Sender;

const PORT_INPUT_WIDTH: f32 = 100.0;

enum ConnectionAction {
    Connect,
    Disconnect,
}

/// The ports and meter type the user has entered, which only reach the worker (and the saved
/// settings) when they connect.
pub struct ConnectionPanel {
    vtx_port: String,
    meter_port: String,
    meter_kind: PowerMeterKind,
}

impl ConnectionPanel {
    pub fn new(vtx_port: String, meter_port: String, meter_kind: PowerMeterKind) -> Self {
        Self {
            vtx_port,
            meter_port,
            meter_kind,
        }
    }

    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        shared: &SharedHandles,
        sweep: &SharedSweep,
        cmd_tx: &Sender<Command>,
    ) {
        let (vtx_state, meter_state) = shared.port_states();
        let (vtx_error, meter_error) = (
            shared.vtx.lock().unwrap().last_error.clone(),
            shared.meter.lock().unwrap().last_error.clone(),
        );
        let calibration_running = worker::calibration_running(sweep);

        egui::Grid::new("connection_grid")
            .num_columns(2)
            .show(ui, |ui| {
                show_status_rows(ui, "VTX", vtx_state, vtx_error.as_deref());
                let action = show_port_row(
                    ui,
                    &mut self.vtx_port,
                    "VTX port",
                    vtx_state,
                    calibration_running,
                );
                ui.end_row();
                match action {
                    Some(ConnectionAction::Connect) => self.connect_vtx(cmd_tx),
                    Some(ConnectionAction::Disconnect) => disconnect_vtx(cmd_tx),
                    None => {}
                }

                show_status_rows(ui, "Power Meter", meter_state, meter_error.as_deref());
                grid_label(ui, "Type");
                self.show_meter_kind_picker(ui, shared, meter_state);
                ui.end_row();
                let action = show_port_row(
                    ui,
                    &mut self.meter_port,
                    "Power meter port",
                    meter_state,
                    calibration_running,
                );
                ui.end_row();
                match action {
                    Some(ConnectionAction::Connect) => self.connect_meter(cmd_tx),
                    Some(ConnectionAction::Disconnect) => disconnect_meter(cmd_tx),
                    None => {}
                }

                show_blank_row(ui);

                grid_label(ui, "Overall");
                let overall = OverallState::from_ports(vtx_state, meter_state)
                    .while_calibrating(calibration_running);
                conn_status::show_overall(ui, overall);
                ui.end_row();

                grid_label(ui, "");
                self.show_all_buttons(ui, vtx_state, meter_state, calibration_running, cmd_tx);
                ui.end_row();
            });
    }

    fn show_meter_kind_picker(
        &mut self,
        ui: &mut egui::Ui,
        shared: &SharedHandles,
        meter_state: PortState,
    ) {
        ui.add_enabled_ui(meter_state.is_disconnected(), |ui| {
            egui::ComboBox::from_id_salt("meter_kind")
                .selected_text(self.meter_kind.name())
                .show_ui(ui, |ui| {
                    for &kind in PowerMeterKind::ALL {
                        if ui
                            .selectable_value(&mut self.meter_kind, kind, kind.name())
                            .changed()
                        {
                            let mut meter = shared.meter.lock().unwrap();
                            meter.kind = kind;
                            meter.update_hz = meter.update_hz.min(kind.max_update_hz() as f64);
                            drop(meter);
                            AppSettings::update(|settings| settings.meter_kind = kind);
                        }
                    }
                });
        });
    }

    fn show_all_buttons(
        &mut self,
        ui: &mut egui::Ui,
        vtx_state: PortState,
        meter_state: PortState,
        calibration_running: bool,
        cmd_tx: &Sender<Command>,
    ) {
        let vtx_connectable = vtx_state.is_disconnected() && has_port(&self.vtx_port);
        let meter_connectable = meter_state.is_disconnected() && has_port(&self.meter_port);
        let vtx_disconnectable = is_disconnectable(vtx_state);
        let meter_disconnectable = is_disconnectable(meter_state);

        let any_connectable = vtx_connectable || meter_connectable;
        let any_disconnectable = vtx_disconnectable || meter_disconnectable;

        let (connect_all_clicked, disconnect_all_clicked) = ui
            .horizontal(|ui| {
                let connect_all_clicked = ui
                    .add_enabled(any_connectable, egui::Button::new("Connect all"))
                    .on_hover_text("Connects every disconnected device that has a port set.")
                    .clicked();
                let disconnect_all_clicked = ui
                    .add_enabled(
                        any_disconnectable && !calibration_running,
                        egui::Button::new("Disconnect all"),
                    )
                    .on_disabled_hover_text(disconnect_unavailable_reason(calibration_running))
                    .clicked();
                (connect_all_clicked, disconnect_all_clicked)
            })
            .inner;

        if connect_all_clicked {
            if vtx_connectable {
                self.connect_vtx(cmd_tx);
            }
            if meter_connectable {
                self.connect_meter(cmd_tx);
            }
        }
        if disconnect_all_clicked {
            if vtx_disconnectable {
                disconnect_vtx(cmd_tx);
            }
            if meter_disconnectable {
                disconnect_meter(cmd_tx);
            }
        }
    }

    fn connect_vtx(&self, cmd_tx: &Sender<Command>) {
        let port = self.vtx_port.trim().to_string();
        AppSettings::update(|settings| settings.vtx_port = port.clone());
        let _ = cmd_tx.send(Command::ConnectVtx { port });
    }

    fn connect_meter(&self, cmd_tx: &Sender<Command>) {
        let port = self.meter_port.trim().to_string();
        AppSettings::update(|settings| settings.meter_port = port.clone());
        let _ = cmd_tx.send(Command::ConnectMeter {
            port,
            meter_kind: self.meter_kind,
        });
    }
}

fn disconnect_vtx(cmd_tx: &Sender<Command>) {
    let _ = cmd_tx.send(Command::DisconnectVtx);
}

fn disconnect_meter(cmd_tx: &Sender<Command>) {
    let _ = cmd_tx.send(Command::DisconnectMeter);
}

fn has_port(port: &str) -> bool {
    !port.trim().is_empty()
}

fn is_disconnectable(state: PortState) -> bool {
    !matches!(state, PortState::Disconnected | PortState::Disconnecting)
}

fn disconnect_unavailable_reason(calibration_running: bool) -> &'static str {
    if calibration_running {
        "Stop the calibration run first."
    } else {
        "Nothing is connected."
    }
}

fn show_status_rows(ui: &mut egui::Ui, device: &str, state: PortState, error: Option<&str>) {
    grid_label(ui, device);
    conn_status::show_port(ui, state);
    ui.end_row();

    if let Some(error) = error {
        grid_label(ui, "");
        let color = theme::palette(ui).error;
        ui.add(egui::Label::new(egui::RichText::new(error).color(color).small()).wrap());
        ui.end_row();
    }
}

/// The port can only be edited while disconnected, so the port shown is always the one in use.
fn show_port_row(
    ui: &mut egui::Ui,
    port: &mut String,
    hint: &str,
    state: PortState,
    calibration_running: bool,
) -> Option<ConnectionAction> {
    grid_label(ui, "Port");
    ui.horizontal(|ui| {
        ui.add_enabled(
            state.is_disconnected(),
            egui::TextEdit::singleline(port)
                .font(egui::TextStyle::Monospace)
                .desired_width(PORT_INPUT_WIDTH)
                .hint_text(hint),
        );
        show_connection_button(ui, port, state, calibration_running)
    })
    .inner
}

fn show_connection_button(
    ui: &mut egui::Ui,
    port: &str,
    state: PortState,
    calibration_running: bool,
) -> Option<ConnectionAction> {
    if state.is_disconnected() {
        let clicked = ui
            .add_enabled(has_port(port), egui::Button::new("Connect"))
            .on_disabled_hover_text("Enter a port first.")
            .clicked();
        clicked.then_some(ConnectionAction::Connect)
    } else {
        let clicked = ui
            .add_enabled(
                is_disconnectable(state) && !calibration_running,
                egui::Button::new("Disconnect"),
            )
            .on_disabled_hover_text(disconnect_unavailable_reason(calibration_running))
            .clicked();
        clicked.then_some(ConnectionAction::Disconnect)
    }
}

/// Separates groups of rows while keeping every row in the one grid, so all columns stay aligned.
fn show_blank_row(ui: &mut egui::Ui) {
    grid_label(ui, "");
    ui.label("");
    ui.end_row();
}
