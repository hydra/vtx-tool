use crate::msp::{VtxBand, VtxPowerLevel};
use crate::settings::AppSettings;
use crate::state::SharedHandles;
use crate::theme;
use crate::vtxtable::VtxTableConfig;
use crate::worker::Command;
use eframe::egui;
use std::path::Path;
use std::sync::mpsc::Sender;
use std::sync::{Arc, Mutex};

const MAX_CHANNELS_PER_BAND: usize = 8;
const BUNDLED_VTX_TABLES_DIR: &str = "assets/vtx_tables";

#[derive(Default)]
pub struct VtxTablePageState {
    pub file_path: String,
    pub cli_text: String,
    pub last_error: Option<String>,
    pub removed_bands: Vec<VtxBand>,
    pub removed_power_levels: Vec<VtxPowerLevel>,
}

fn vtx_table_file_dialog(current_file_path: &str) -> rfd::FileDialog {
    let current_file = Path::new(current_file_path);
    let directory = current_file
        .parent()
        .filter(|dir| dir.is_dir())
        .unwrap_or(Path::new(BUNDLED_VTX_TABLES_DIR));
    let dialog = rfd::FileDialog::new()
        .add_filter("VTX table", &["json"])
        .set_directory(std::path::absolute(directory).unwrap_or(directory.to_path_buf()));
    match current_file.file_name() {
        Some(name) => dialog.set_file_name(name.to_string_lossy()),
        None => dialog,
    }
}

fn remember_table_file(page: &mut VtxTablePageState, path: &Path) {
    page.file_path = path.display().to_string();
    let file_path = page.file_path.clone();
    AppSettings::update(|settings| settings.vtx_table_path = file_path);
}

/// Returns whether the table was replaced.
fn load_table_from_chosen_file(
    vtx_table: &Arc<Mutex<VtxTableConfig>>,
    page: &mut VtxTablePageState,
) -> bool {
    let Some(path) = vtx_table_file_dialog(&page.file_path).pick_file() else {
        return false;
    };
    match VtxTableConfig::load_from_file(&path) {
        Ok(loaded) => {
            *vtx_table.lock().unwrap() = loaded;
            page.last_error = None;
            page.removed_bands.clear();
            page.removed_power_levels.clear();
            remember_table_file(page, &path);
            true
        }
        Err(e) => {
            page.last_error = Some(format!("load failed: {e}"));
            false
        }
    }
}

fn save_table_to_chosen_file(table: &VtxTableConfig, page: &mut VtxTablePageState) {
    let Some(path) = vtx_table_file_dialog(&page.file_path).save_file() else {
        return;
    };
    match table.save_to_file(&path) {
        Ok(()) => {
            page.last_error = None;
            remember_table_file(page, &path);
        }
        Err(e) => page.last_error = Some(format!("save failed: {e}")),
    }
}

fn resize_bands(cfg: &mut VtxTableConfig, target: usize, removed: &mut Vec<VtxBand>) {
    while cfg.bands.len() > target {
        if let Some(b) = cfg.bands.pop() {
            removed.push(b);
        }
    }
    while cfg.bands.len() < target {
        let band = removed.pop().unwrap_or_else(|| {
            let idx = cfg.bands.len() as u8 + 1;
            VtxBand {
                index: idx,
                name: format!("BAND{idx}"),
                letter: char::from(b'A' + (idx - 1).min(25)),
                is_factory: false,
                channel_count: cfg.channels,
                freqs_mhz: [5800; 8],
            }
        });
        cfg.bands.push(band);
    }
    for (i, b) in cfg.bands.iter_mut().enumerate() {
        b.index = i as u8 + 1;
    }
}

fn resize_power_levels(cfg: &mut VtxTableConfig, target: usize, removed: &mut Vec<VtxPowerLevel>) {
    while cfg.power_levels.len() > target {
        if let Some(p) = cfg.power_levels.pop() {
            removed.push(p);
        }
    }
    while cfg.power_levels.len() < target {
        let level = removed.pop().unwrap_or_else(|| {
            let idx = cfg.power_levels.len() as u8 + 1;
            VtxPowerLevel {
                index: idx,
                m_w: 25,
                label: "25".to_string(),
            }
        });
        cfg.power_levels.push(level);
    }
    for (i, p) in cfg.power_levels.iter_mut().enumerate() {
        p.index = i as u8 + 1;
    }
}

pub fn show(
    ui: &mut egui::Ui,
    shared: &SharedHandles,
    vtx_table: &Arc<Mutex<VtxTableConfig>>,
    cmd_tx: &Sender<Command>,
    page: &mut VtxTablePageState,
) {
    ui.heading("VTX Table");

    {
        let mut sync = shared.table_sync.lock().unwrap();
        ui.horizontal(|ui| {
            if ui
                .checkbox(&mut sync.enabled, "Enabled")
                .on_hover_text(
                    "Unticked, the tool acts as an FC without VTX table support (e.g. ArduPilot): \
                     it tells the VTX it has no table, and only uses the table below for the \
                     Frequency panel's band, channel and power choices. Load the FC's built-in \
                     table (e.g. 'ardupilot ....json') to send what that FC would send.",
                )
                .changed()
            {
                sync.synchronized = false;
                let enabled = sync.enabled;
                AppSettings::update(|settings| settings.vtx_table_enabled = enabled);
            }
            ui.checkbox(&mut sync.ready, "Ready");
            ui.separator();
            ui.label("Synchronized:");
            let palette = theme::palette(ui);
            ui.colored_label(
                if sync.synchronized {
                    palette.success
                } else {
                    palette.error
                },
                if sync.synchronized { "True" } else { "False" },
            );
        });
    }

    let mut modified = false;

    ui.group(|ui| {
        ui.horizontal(|ui| {
            if ui.button("Load…").clicked() {
                modified |= load_table_from_chosen_file(vtx_table, page);
            }
            if ui.button("Save…").clicked() {
                let table = vtx_table.lock().unwrap().clone();
                save_table_to_chosen_file(&table, page);
            }
            ui.label(if page.file_path.is_empty() {
                "(no file)"
            } else {
                &page.file_path
            });
        });

        ui.collapsing("Import/export Betaflight CLI commands", |ui| {
            ui.label(
                "Import: paste 'vtxtable ...' lines (e.g. from Betaflight's CLI 'diff' output) \
                 and press Import.\nExport: press Export, then copy the commands into \
                 Betaflight's CLI.",
            );
            ui.add(egui::TextEdit::multiline(&mut page.cli_text).desired_rows(6));
            ui.horizontal(|ui| {
                if ui
                    .button("Import")
                    .on_hover_text("Replace the table below with the pasted 'vtxtable' lines.")
                    .clicked()
                {
                    match VtxTableConfig::parse_betaflight_cli(&page.cli_text) {
                        Ok(parsed) => {
                            *vtx_table.lock().unwrap() = parsed;
                            page.last_error = None;
                            page.removed_bands.clear();
                            page.removed_power_levels.clear();
                            modified = true;
                        }
                        Err(e) => page.last_error = Some(format!("import failed: {e}")),
                    }
                }
                if ui
                    .button("Export")
                    .on_hover_text(
                        "Replace the text above with the Betaflight CLI commands that set up \
                         the table below, followed by 'save'. Betaflight accepts at most 8 \
                         bands and 8 power levels, and shortens band names to 8 characters \
                         and power labels to 3.",
                    )
                    .clicked()
                {
                    page.cli_text = vtx_table.lock().unwrap().to_betaflight_cli();
                    page.last_error = None;
                }
            });
        });

        if let Some(err) = &page.last_error {
            ui.colored_label(theme::palette(ui).error, err);
        }
    });

    let mut cfg = vtx_table.lock().unwrap();

    ui.separator();

    ui.group(|ui| {
        ui.strong("Bands");

        ui.horizontal(|ui| {
            let mut num_bands = cfg.bands.len() as u8;
            if ui
                .add(egui::DragValue::new(&mut num_bands).range(0..=20))
                .changed()
            {
                resize_bands(&mut cfg, num_bands as usize, &mut page.removed_bands);
                modified = true;
            }
            ui.label("Number of bands");

            ui.add_space(20.0);

            let mut chans = cfg.channels;
            if ui
                .add(egui::DragValue::new(&mut chans).range(1..=MAX_CHANNELS_PER_BAND as u8))
                .changed()
            {
                cfg.channels = chans;
                for b in &mut cfg.bands {
                    b.channel_count = chans;
                }
                modified = true;
            }
            ui.label("Number of channels by band");
        });

        let channels = cfg.channels;
        egui::Grid::new("vtx_band_grid")
            .striped(true)
            .show(ui, |ui| {
                ui.strong("Band");
                for ch in 1..=channels {
                    ui.strong(format!("{ch}"));
                }
                ui.end_row();

                for band in &mut cfg.bands {
                    ui.horizontal(|ui| {
                        ui.label(format!("{}", band.index));
                        modified |= ui
                            .add(egui::TextEdit::singleline(&mut band.name).desired_width(60.0))
                            .changed();
                        ui.label(format!("({})", band.letter));
                    });
                    for ch in 0..channels as usize {
                        modified |= ui
                            .add(
                                egui::DragValue::new(&mut band.freqs_mhz[ch])
                                    .range(5000..=6000)
                                    .suffix(" MHz"),
                            )
                            .changed();
                    }
                    ui.end_row();
                }
            });
    });

    ui.separator();

    ui.group(|ui| {
        ui.strong("Power levels");

        let mut num_levels = cfg.power_levels.len() as u8;
        if ui
            .add(egui::DragValue::new(&mut num_levels).range(0..=20))
            .changed()
        {
            resize_power_levels(
                &mut cfg,
                num_levels as usize,
                &mut page.removed_power_levels,
            );
            modified = true;
        }
        ui.label("Number of power levels");

        egui::Grid::new("vtx_power_grid")
            .striped(true)
            .show(ui, |ui| {
                ui.strong("");
                for pl in &cfg.power_levels {
                    ui.strong(format!("{}", pl.index));
                }
                ui.end_row();

                ui.label("Value");
                for pl in &mut cfg.power_levels {
                    modified |= ui
                        .add(
                            egui::DragValue::new(&mut pl.m_w)
                                .range(0..=5000)
                                .suffix(" mW"),
                        )
                        .changed();
                }
                ui.end_row();

                ui.label("Label");
                for pl in &mut cfg.power_levels {
                    modified |= ui
                        .add(egui::TextEdit::singleline(&mut pl.label).desired_width(50.0))
                        .changed();
                }
                ui.end_row();
            });
    });

    if modified {
        let mut sync = shared.table_sync.lock().unwrap();
        sync.ready = false;
        sync.synchronized = false;
    }

    ui.separator();

    ui.group(|ui| {
        ui.horizontal(|ui| {
            ui.strong("Debug: query VTX's own reported config");
            if ui.button("Query VTX").clicked() {
                let _ = cmd_tx.send(Command::RefreshVtxConfig);
            }
        });
        let vtx = shared.vtx.lock().unwrap();
        match &vtx.config {
            Some(c) => ui.label(format!(
                "band={} channel={} freq={} power={} pit={}",
                c.band, c.channel, c.frequency_mhz, c.power, c.pitmode
            )),
            None => ui.label("(not queried yet)"),
        };
    });
}
