use crate::conn_status;
use crate::logging;
use crate::logging::SharedLogs;
use crate::pages;
use crate::pages::calibration::CalibrationPageState;
use crate::pages::vtx_table::VtxTablePageState;
use crate::power_meter::PowerMeterKind;
use crate::settings::AppSettings;
use crate::state::SharedHandles;
use crate::theme;
use crate::vtxtable::{VtxSelectionState, VtxTableConfig};
use crate::worker::{Command, SharedSweep};
use eframe::egui;
use eframe::Frame;

const MIN_FREQ_KHZ: u32 = 5_600_000;
const MAX_FREQ_KHZ: u32 = 6_000_000;
pub const LEFT_COLUMN_MIN_WIDTH: f32 = 150.0;

fn theme_preference_label(preference: egui::ThemePreference) -> &'static str {
    match preference {
        egui::ThemePreference::Light => "☀ Light",
        egui::ThemePreference::Dark => "🌙 Dark",
        egui::ThemePreference::System => "💻 Auto",
    }
}

pub fn grid_label(ui: &mut egui::Ui, text: &str) {
    ui.scope(|ui| {
        ui.set_min_width(LEFT_COLUMN_MIN_WIDTH);
        ui.label(text);
    });
}

pub fn show_branding(ui: &mut egui::Ui) {
    ui.horizontal(|ui| {
        ui.vertical_centered(|ui| {
            ui.heading("OSD/VTX Calibration tool");
            ui.label("Written by Dominic Clifton");
            ui.label(format!("v{}", env!("CARGO_PKG_VERSION")));
        });
    });
}
use egui_dock::{DockArea, DockState};
use std::sync::mpsc::Sender;
use std::sync::{Arc, Mutex};

#[derive(PartialEq, Clone, Copy, Debug)]
pub enum Page {
    Home,
    VtxTable,
    Calibration,
}

impl Page {
    fn title(self) -> &'static str {
        match self {
            Page::Home => "Home",
            Page::VtxTable => "VTX Table",
            Page::Calibration => "Calibration",
        }
    }
}

struct TabViewer<'a> {
    shared: &'a SharedHandles,
    vtx_table: &'a Arc<Mutex<VtxTableConfig>>,
    sweep: &'a SharedSweep,
    cmd_tx: &'a Sender<Command>,
    vtx_table_page: &'a mut VtxTablePageState,
    calibration_page: &'a mut CalibrationPageState,
}

impl egui_dock::TabViewer for TabViewer<'_> {
    type Tab = Page;

    fn title(&mut self, tab: &mut Page) -> egui::WidgetText {
        tab.title().into()
    }

    fn id(&mut self, tab: &mut Page) -> egui::Id {
        egui::Id::new(("rf-cal-page", *tab as u8))
    }

    fn ui(&mut self, ui: &mut egui::Ui, tab: &mut Page) {
        match tab {
            Page::Home => pages::home::show(ui),
            Page::VtxTable => pages::vtx_table::show(
                ui,
                self.shared,
                self.vtx_table,
                self.cmd_tx,
                self.vtx_table_page,
            ),
            Page::Calibration => pages::calibration::show(
                ui,
                self.shared,
                self.sweep,
                self.cmd_tx,
                self.calibration_page,
            ),
        }
    }
}

pub struct App {
    shared: SharedHandles,
    vtx_table: Arc<Mutex<VtxTableConfig>>,
    vtx_selection: Arc<Mutex<VtxSelectionState>>,
    sweep: SharedSweep,
    cmd_tx: Sender<Command>,
    logs: &'static SharedLogs,
    dock_state: DockState<Page>,
    vtx_table_page: VtxTablePageState,
    calibration_page: CalibrationPageState,

    vtx_port_input: String,
    meter_port_input: String,
    meter_kind: PowerMeterKind,
}

impl App {
    pub fn new(
        shared: SharedHandles,
        vtx_table: Arc<Mutex<VtxTableConfig>>,
        vtx_selection: Arc<Mutex<VtxSelectionState>>,
        sweep: SharedSweep,
        cmd_tx: Sender<Command>,
        logs: &'static SharedLogs,
        initial_settings: AppSettings,
        initial_meter_kind: PowerMeterKind,
    ) -> Self {
        let mut calibration_page = CalibrationPageState::default();
        calibration_page.warm_up_max_secs = initial_settings.warm_up_max_secs;
        Self {
            shared,
            vtx_table,
            vtx_selection,
            sweep,
            cmd_tx,
            logs,
            dock_state: DockState::new(vec![Page::Home]),
            vtx_table_page: VtxTablePageState {
                file_path: initial_settings.vtx_table_path.clone(),
                ..VtxTablePageState::default()
            },
            calibration_page,
            vtx_port_input: initial_settings.vtx_port,
            meter_port_input: initial_settings.meter_port,
            meter_kind: initial_meter_kind,
        }
    }

    fn open_page(&mut self, page: Page) {
        if let Some(path) = self.dock_state.find_tab(&page) {
            self.dock_state.set_active_tab(path);
        } else {
            self.dock_state.push_to_focused_leaf(page);
        }
        // Every time you navigate to Calibration, not just the first time
        // the tab is created -- otherwise a refresh that landed while
        // disconnected (or was missed for any other reason) never gets
        // retried just by switching tabs away and back.
        if page == Page::Calibration {
            let _ = self.cmd_tx.send(Command::RefreshCalTable);
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut Frame) {
        egui::Panel::top("top_panel").show(ui, |ui| {
            egui::Sides::new().show(
                ui,
                |ui| {
                    ui.menu_button("File", |ui| {
                        if ui.button("Exit").clicked() {
                            ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                        }
                    });
                },
                |ui| {
                    let previous = ui.ctx().options(|opt| opt.theme_preference);
                    let mut preference = previous;
                    egui::ComboBox::from_id_salt("theme_preference")
                        .selected_text(theme_preference_label(preference))
                        .show_ui(ui, |ui| {
                            for option in [
                                egui::ThemePreference::Light,
                                egui::ThemePreference::Dark,
                                egui::ThemePreference::System,
                            ] {
                                ui.selectable_value(
                                    &mut preference,
                                    option,
                                    theme_preference_label(option),
                                );
                            }
                        });
                    if preference != previous {
                        ui.ctx().set_theme(preference);
                        let mut settings = AppSettings::load();
                        settings.theme = theme::ThemeChoice::from(preference);
                        let _ = settings.save();
                    }
                },
            );
        });

        egui::Panel::bottom("logs_panel")
            .resizable(true)
            .default_size(220.0)
            .min_size(80.0)
            .show(ui, |ui| {
                let half_width = ui.available_width() / 2.0;
                egui::Panel::left("vtx_log_panel")
                    .resizable(true)
                    .default_size(half_width)
                    .min_size(160.0)
                    .show_separator_line(true)
                    .show(ui, |ui| {
                        logging::show_panel(ui, "VTX log", &self.logs.vtx.lock().unwrap());
                    });

                logging::show_panel(ui, "Power meter log", &self.logs.meter.lock().unwrap());
            });

        egui::Panel::left("nav_panel")
            .resizable(true)
            .default_size(340.0)
            .min_size(120.0)
            .max_size(500.0)
            .show_separator_line(true)
            .show(ui, |ui| {
                egui::ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| {
                show_branding(ui);
                ui.separator();

                egui::CollapsingHeader::new("Pages").default_open(true).show_unindented(ui, |ui| {
                    if ui.add_sized([ui.available_width(), 0.0], egui::Button::new("Home")).clicked() {
                        self.open_page(Page::Home);
                    }
                    if ui.add_sized([ui.available_width(), 0.0], egui::Button::new("VTX Table")).clicked() {
                        self.open_page(Page::VtxTable);
                    }
                    if ui.add_sized([ui.available_width(), 0.0], egui::Button::new("Calibration")).clicked() {
                        self.open_page(Page::Calibration);
                    }
                });

                ui.separator();
                egui::CollapsingHeader::new("Connection").default_open(true).show_unindented(ui, |ui| {
                    let (vtx_state, meter_state) = self.shared.port_states();

                    egui::Grid::new("connection_grid").num_columns(2).show(ui, |ui| {
                        grid_label(ui, "VTX");
                        conn_status::show_port(ui, vtx_state);
                        ui.end_row();

                        ui.add_enabled(
                            vtx_state.is_idle(),
                            egui::TextEdit::singleline(&mut self.vtx_port_input)
                                .desired_width(100.0)
                                .hint_text("VTX port"),
                        );
                        {
                            let label = if vtx_state.is_ready() { "Disconnect" } else { "Connect" };
                            if ui.small_button(label).clicked() {
                                if vtx_state.is_ready() {
                                    let _ = self.cmd_tx.send(Command::DisconnectVtx);
                                } else if vtx_state.is_idle() {
                                    let mut settings = AppSettings::load();
                                    settings.vtx_port = self.vtx_port_input.clone();
                                    let _ = settings.save();
                                    let _ = self.cmd_tx.send(Command::ConnectVtx { port: self.vtx_port_input.clone() });
                                }
                            }
                        }
                        ui.end_row();

                        grid_label(ui, "Power Meter");
                        conn_status::show_port(ui, meter_state);
                        ui.end_row();

                        ui.add_enabled(
                            meter_state.is_idle(),
                            egui::TextEdit::singleline(&mut self.meter_port_input)
                                .desired_width(100.0)
                                .hint_text("Power meter port"),
                        );
                        {
                            let label = if meter_state.is_ready() { "Disconnect" } else { "Connect" };
                            if ui.small_button(label).clicked() {
                                if meter_state.is_ready() {
                                    let _ = self.cmd_tx.send(Command::DisconnectMeter);
                                } else if meter_state.is_idle() {
                                    let mut settings = AppSettings::load();
                                    settings.meter_port = self.meter_port_input.clone();
                                    let _ = settings.save();
                                    let _ = self.cmd_tx.send(Command::ConnectMeter {
                                        port: self.meter_port_input.clone(),
                                        meter_kind: self.meter_kind,
                                    });
                                }
                            }
                        }
                        ui.end_row();
                    });

                    ui.add_enabled_ui(meter_state.is_idle(), |ui| {
                        egui::ComboBox::from_id_salt("meter_kind")
                            .selected_text(self.meter_kind.name())
                            .show_ui(ui, |ui| {
                                for &kind in PowerMeterKind::ALL {
                                    if ui
                                        .selectable_value(&mut self.meter_kind, kind, kind.name())
                                        .changed()
                                    {
                                        {
                                            let mut meter = self.shared.meter.lock().unwrap();
                                            meter.kind = kind;
                                            meter.update_hz =
                                                meter.update_hz.min(kind.max_update_hz() as f64);
                                        }
                                        let mut settings = AppSettings::load();
                                        settings.meter_kind = kind;
                                        let _ = settings.save();
                                    }
                                }
                            });
                    });

                    let overall = conn_status::OverallState::from_ports(vtx_state, meter_state);
                    let all_label = if overall == conn_status::OverallState::Ready { "Disconnect-all" } else { "Connect-all" };
                    egui::Grid::new("overall_grid").num_columns(2).show(ui, |ui| {
                        grid_label(ui, "Overall");
                        conn_status::show_overall(ui, overall);
                        ui.end_row();

                        grid_label(ui, "");
                        if ui.button(all_label).clicked() {
                            if overall == conn_status::OverallState::Ready {
                                let _ = self.cmd_tx.send(Command::DisconnectVtx);
                                let _ = self.cmd_tx.send(Command::DisconnectMeter);
                            } else {
                                if vtx_state.is_idle() {
                                    let mut settings = AppSettings::load();
                                    settings.vtx_port = self.vtx_port_input.clone();
                                    let _ = settings.save();
                                    let _ = self.cmd_tx.send(Command::ConnectVtx { port: self.vtx_port_input.clone() });
                                }
                                if meter_state.is_idle() {
                                    let mut settings = AppSettings::load();
                                    settings.meter_port = self.meter_port_input.clone();
                                    let _ = settings.save();
                                    let _ = self.cmd_tx.send(Command::ConnectMeter {
                                        port: self.meter_port_input.clone(),
                                        meter_kind: self.meter_kind,
                                    });
                                }
                            }
                        }
                        ui.end_row();
                    });
                });

                ui.separator();
                egui::CollapsingHeader::new("Frequency").default_open(true).show_unindented(ui, |ui| {
                    let table = self.vtx_table.lock().unwrap();
                    let mut sel = self.vtx_selection.lock().unwrap();

                    let mut manual_mode = sel.selected_band == 0;
                    let sweep_active = self.sweep.lock().unwrap().as_ref().map(|e| e.is_active()).unwrap_or(false);

                    ui.add_enabled_ui(!sweep_active, |ui| {
                    egui::Grid::new("frequency_grid").num_columns(2).show(ui, |ui| {
                        grid_label(ui, "Pit mode");
                        ui.checkbox(&mut sel.pitmode, "");
                        ui.end_row();

                        grid_label(ui, "Mode");
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut manual_mode, false, "Band/Channel");
                            ui.selectable_value(&mut manual_mode, true, "Manual");
                        });
                        ui.end_row();

                        if manual_mode {
                            sel.selected_band = 0;
                            let mut freq_khz = sel.selected_freq_mhz as u32 * 1000;
                            grid_label(ui, "Frequency");
                            if ui
                                .add(
                                    egui::DragValue::new(&mut freq_khz)
                                        .range(MIN_FREQ_KHZ..=MAX_FREQ_KHZ)
                                        .suffix(" kHz")
                                        .speed(1000),
                                )
                                .changed()
                            {
                                sel.selected_freq_mhz = (freq_khz / 1000) as u16;
                            }
                            ui.end_row();
                        } else {
                            if sel.selected_band == 0 {
                                sel.selected_band = 1;
                            }
                            let band_indices: Vec<u8> = table.bands.iter().map(|b| b.index).collect();
                            grid_label(ui, "Band");
                            egui::ComboBox::from_id_salt("band_combo")
                                .selected_text(
                                    table
                                        .bands
                                        .iter()
                                        .find(|b| b.index == sel.selected_band)
                                        .map(|b| format!("{} ({})", b.name, b.letter))
                                        .unwrap_or_else(|| "-".to_string()),
                                )
                                .show_ui(ui, |ui| {
                                    for idx in band_indices {
                                        if let Some(b) = table.bands.iter().find(|b| b.index == idx) {
                                            let label = format!("{} ({})", b.name, b.letter);
                                            ui.selectable_value(&mut sel.selected_band, idx, label);
                                        }
                                    }
                                });
                            ui.end_row();

                            let chan_count = table
                                .bands
                                .iter()
                                .find(|b| b.index == sel.selected_band)
                                .map(|b| b.channel_count.max(1))
                                .unwrap_or(1);
                            grid_label(ui, "Channel");
                            ui.add(egui::Slider::new(&mut sel.selected_channel, 1..=chan_count));
                            ui.end_row();

                            let freq = sel.frequency_mhz(&table);
                            grid_label(ui, "");
                            ui.label(format!("{freq} MHz"));
                            ui.end_row();
                        }

                        let power_count = table.power_levels.len().max(1) as u8;
                        grid_label(ui, "Power level");
                        ui.add(egui::Slider::new(&mut sel.selected_power, 1..=power_count));
                        ui.end_row();

                        grid_label(ui, "");
                        if let Some(p) = table.power_levels.iter().find(|p| p.index == sel.selected_power) {
                            ui.label(format!("{} mW ('{}')", p.m_w, p.label));
                        }
                        ui.end_row();

                        grid_label(ui, "");
                        if ui.button("Save").clicked() {
                            let _ = self.cmd_tx.send(Command::PushVtxConfig);
                        }
                        ui.end_row();
                    });
                    });
                });

                ui.separator();
                egui::CollapsingHeader::new("VTX Status").default_open(true).show_unindented(ui, |ui| {
                    let (vtx_status, vtx_last_seen_at) = {
                        let vtx = self.shared.vtx.lock().unwrap();
                        (vtx.status.clone(), vtx.last_seen_at.clone())
                    };
                    match vtx_status {
                        Some(status) => {
                            egui::Grid::new("vtx_status_grid").num_columns(2).show(ui, |ui| {
                                grid_label(ui, "Level");
                                ui.label(status.level.to_string());
                                ui.end_row();

                                grid_label(ui, "Power");
                                ui.label(status.power_mw.map(|mw| format!("{mw} mW")).unwrap_or_else(|| "—".to_string()));
                                ui.end_row();

                                grid_label(ui, "PA");
                                ui.label(match status.boost_on {
                                    Some(true) => "ON",
                                    Some(false) => "OFF",
                                    None => "—",
                                });
                                ui.end_row();

                                grid_label(ui, "RTC6705 level");
                                ui.label(match status.rtc6705_level {
                                    Some(0) => "3 dBm".to_string(),
                                    Some(1) => "7 dBm".to_string(),
                                    Some(2) => "11 dBm".to_string(),
                                    Some(3) => "13 dBm".to_string(),
                                    Some(other) => format!("? ({other})"),
                                    None => "—".to_string(),
                                });
                                ui.end_row();

                                grid_label(ui, "Frequency");
                                ui.label(status.frequency_mhz.map(|f| format!("{f} MHz")).unwrap_or_else(|| "—".to_string()));
                                ui.end_row();

                                grid_label(ui, "Vbias");
                                ui.label(format!("{} mV", status.vbias_mv));
                                ui.end_row();

                                grid_label(ui, "Vdetector");
                                ui.label(format!("{} mV", status.detector_mv));
                                ui.end_row();

                                grid_label(ui, "PID loop");
                                ui.label(match status.pid_active {
                                    Some(true) => "Active",
                                    Some(false) => "Inactive",
                                    None => "—",
                                });
                                ui.end_row();

                                grid_label(ui, "Calibration session");
                                ui.label(match status.session_active {
                                    Some(true) => "Open",
                                    Some(false) => "Closed",
                                    None => "—",
                                });
                                ui.end_row();

                                grid_label(ui, "MCU temperature");
                                ui.label(status.mcu_temp_c.map(|c| format!("{c:.1} °C")).unwrap_or_else(|| "—".to_string()));
                                ui.end_row();

                                grid_label(ui, "PA NTC temperature");
                                ui.label(status.pa_temp_c.map(|c| format!("{c:.1} °C")).unwrap_or_else(|| "—".to_string()));
                                ui.end_row();

                                grid_label(ui, "PA NTC ADC");
                                ui.label(status.ntc_raw.map(|raw| raw.to_string()).unwrap_or_else(|| "—".to_string()));
                                ui.end_row();

                                grid_label(ui, "Last seen");
                                ui.label(vtx_last_seen_at.as_deref().unwrap_or("—"));
                                ui.end_row();
                            });
                        }
                        None => {
                            ui.label(egui::RichText::new("No status received yet.").weak().italics());
                        }
                    }
                });

                ui.separator();
                egui::CollapsingHeader::new("OSD Status").default_open(true).show_unindented(ui, |ui| {
                    let (osd_canvas, osd_keepalive_at, mut osd_debug_overlay_enabled) = {
                        let osd = self.shared.osd.lock().unwrap();
                        (osd.canvas, osd.keepalive_at.clone(), osd.debug_overlay_enabled)
                    };
                    egui::Grid::new("osd_status_grid").num_columns(2).show(ui, |ui| {
                        grid_label(ui, "Size");
                        ui.label(match osd_canvas {
                            Some((cols, rows)) => format!("{cols}x{rows}"),
                            None => "None".to_string(),
                        });
                        ui.end_row();

                        grid_label(ui, "Status");
                        ui.label(match osd_keepalive_at {
                            Some(ts) => format!("Keepalive ({ts})"),
                            None => "None".to_string(),
                        });
                        ui.end_row();

                        grid_label(ui, "Debug overlay");
                        if ui.checkbox(&mut osd_debug_overlay_enabled, "").changed() {
                            self.shared.osd.lock().unwrap().debug_overlay_enabled = osd_debug_overlay_enabled;
                        }
                        ui.end_row();
                    });
                });
                });
            });

        egui::CentralPanel::default().show(ui, |ui| {
            let mut viewer = TabViewer {
                shared: &self.shared,
                vtx_table: &self.vtx_table,
                sweep: &self.sweep,
                cmd_tx: &self.cmd_tx,
                vtx_table_page: &mut self.vtx_table_page,
                calibration_page: &mut self.calibration_page,
            };
            DockArea::new(&mut self.dock_state).show_inside(ui, &mut viewer);
        });
    }
}
