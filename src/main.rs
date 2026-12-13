mod app;
mod calibration_engine;
mod conn_status;
mod connection_panel;
mod logging;
mod msp;
mod pages;
mod power_meter;
mod settings;
mod state;
mod theme;
mod thermal_throttle;
mod vtxtable;
mod worker;

use clap::Parser;
use log::LevelFilter;
use power_meter::PowerMeterKind;
use settings::AppSettings;
use std::sync::mpsc;
use std::sync::{Arc, Mutex};
use vtxtable::{VtxSelectionState, VtxTableConfig};

pub const LOGO_BYTES: &[u8] = include_bytes!("../assets/logo/logo-1.png");

#[derive(Parser, Debug)]
#[command(
    name = "vtx-tool",
    about = "VTX Tool - RF PA calibration + VTX table tool"
)]
struct Args {
    #[arg(long)]
    vtx_port: Option<String>,

    #[arg(long)]
    meter_port: Option<String>,

    #[arg(long, value_parser = power_meter::parse_cli)]
    meter_kind: Option<PowerMeterKind>,

    #[arg(long, alias = "attenuation")]
    external_attenuation: Option<f32>,

    #[arg(long, default_value = "debug")]
    log_level: LevelFilter,

    #[arg(long)]
    vtx_table: Option<String>,
}

/// Captures a panic's message + backtrace to both the log system (for
/// in-app visibility, if the process survives long enough to render it)
/// and a plain crash.log file (so it's recoverable even if the window
/// closes/exits before that, or if this is a windowed build with no
/// attached console to see the default panic output on).
fn install_panic_hook() {
    let default_hook = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        let backtrace = std::backtrace::Backtrace::force_capture();
        let thread = std::thread::current();
        let thread_name = thread.name().unwrap_or("<unnamed>");
        let text = format!("PANIC on thread '{thread_name}': {info}\nbacktrace:\n{backtrace}");

        log::error!("{text}");

        if let Ok(mut f) = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open("crash.log")
        {
            use std::io::Write;
            let now = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default();
            let _ = writeln!(f, "==== {} ====\n{text}\n", now.as_secs());
        }

        default_hook(info);
    }));
}

fn main() -> eframe::Result<()> {
    let args = Args::parse();

    let logs = logging::init(args.log_level);
    install_panic_hook();

    let mut initial_settings = AppSettings::load();
    if let Some(p) = &args.vtx_port {
        initial_settings.vtx_port = p.clone();
    }
    if let Some(p) = &args.meter_port {
        initial_settings.meter_port = p.clone();
    }
    if let Some(k) = args.meter_kind {
        initial_settings.meter_kind = k;
    }
    if let Some(a) = args.external_attenuation {
        initial_settings.external_attenuation_db = a;
    }
    if let Some(t) = &args.vtx_table {
        initial_settings.vtx_table_path = t.clone();
    }
    let initial_meter_kind = initial_settings.meter_kind;

    let shared = state::SharedHandles::new();
    {
        let mut meter = shared.meter.lock().unwrap();
        meter.kind = initial_meter_kind;
        meter.external_attenuation_db = initial_settings.external_attenuation_db;
    }
    let (initial_vtx_table, vtx_table_ready_at_startup) =
        if initial_settings.vtx_table_path.is_empty() {
            (VtxTableConfig::default(), false)
        } else {
            match VtxTableConfig::load_from_file(std::path::Path::new(
                &initial_settings.vtx_table_path,
            )) {
                Ok(loaded) => {
                    let ready = !loaded.bands.is_empty() && !loaded.power_levels.is_empty();
                    (loaded, ready)
                }
                Err(_) => (VtxTableConfig::default(), false),
            }
        };
    {
        let mut table_sync = shared.table_sync.lock().unwrap();
        table_sync.enabled = initial_settings.vtx_table_enabled;
        table_sync.ready = vtx_table_ready_at_startup;
    }
    let vtx_table = Arc::new(Mutex::new(initial_vtx_table));
    let vtx_selection = Arc::new(Mutex::new(VtxSelectionState::default()));
    let sweep: worker::SharedSweep = Arc::new(Mutex::new(None));
    let (cmd_tx, cmd_rx) = mpsc::channel();

    let auto_connect =
        args.vtx_port.is_some() && args.meter_port.is_some() && args.meter_kind.is_some();

    let icon_image = image::load_from_memory(LOGO_BYTES)
        .expect("embedded logo.png should be a valid image")
        .to_rgba8();
    let (icon_width, icon_height) = (icon_image.width(), icon_image.height());
    let icon_data = eframe::egui::IconData {
        rgba: icon_image.into_raw(),
        width: icon_width,
        height: icon_height,
    };

    let native_options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default()
            .with_inner_size([1920.0, 1080.0])
            .with_icon(icon_data),
        ..Default::default()
    };
    eframe::run_native(
        "RF Calibration",
        native_options,
        Box::new(move |cc| {
            worker::spawn(
                shared.clone(),
                vtx_table.clone(),
                vtx_selection.clone(),
                sweep.clone(),
                cmd_rx,
                cc.egui_ctx.clone(),
            );

            if auto_connect {
                let _ = cmd_tx.send(worker::Command::ConnectVtx {
                    port: initial_settings.vtx_port.clone(),
                });
                let _ = cmd_tx.send(worker::Command::ConnectMeter {
                    port: initial_settings.meter_port.clone(),
                    meter_kind: initial_meter_kind,
                });
            }

            cc.egui_ctx.all_styles_mut(|style| {
                style.visuals.indent_has_left_vline = false;
                style.spacing.scroll = eframe::egui::style::ScrollStyle::solid();
            });
            cc.egui_ctx
                .set_theme(eframe::egui::ThemePreference::from(initial_settings.theme));

            Ok(Box::new(app::App::new(
                shared.clone(),
                vtx_table.clone(),
                vtx_selection.clone(),
                sweep.clone(),
                cmd_tx.clone(),
                logs,
                initial_settings,
                initial_meter_kind,
            )))
        }),
    )
}
