use crate::calibration_engine;
use crate::pages::calibration::PowerPlotScale;
use crate::power_meter::PowerMeterKind;
use crate::theme::ThemeChoice;
use anyhow::Result;
use serde::{Deserialize, Serialize};
use std::path::PathBuf;

const SETTINGS_FILE: &str = "settings.json";

fn default_external_attenuation_db() -> f32 {
    30.0
}

fn default_vtx_table_enabled() -> bool {
    true
}

fn default_warm_up_max_secs() -> u32 {
    calibration_engine::WARM_UP_MAX_DURATION_DEFAULT_SECS
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AppSettings {
    #[serde(default)]
    pub vtx_port: String,
    #[serde(default)]
    pub meter_port: String,
    #[serde(default)]
    pub meter_kind: PowerMeterKind,
    #[serde(default = "default_external_attenuation_db", alias = "attenuation_db")]
    pub external_attenuation_db: f32,
    #[serde(default)]
    pub vtx_table_path: String,
    #[serde(default = "default_vtx_table_enabled")]
    pub vtx_table_enabled: bool,
    #[serde(default = "default_warm_up_max_secs")]
    pub warm_up_max_secs: u32,
    #[serde(default)]
    pub theme: ThemeChoice,
    #[serde(default)]
    pub power_plot_scale: PowerPlotScale,
}

impl Default for AppSettings {
    fn default() -> Self {
        Self {
            vtx_port: String::new(),
            meter_port: String::new(),
            meter_kind: PowerMeterKind::default(),
            external_attenuation_db: default_external_attenuation_db(),
            vtx_table_path: String::new(),
            vtx_table_enabled: default_vtx_table_enabled(),
            warm_up_max_secs: default_warm_up_max_secs(),
            theme: ThemeChoice::default(),
            power_plot_scale: PowerPlotScale::default(),
        }
    }
}

fn settings_path() -> PathBuf {
    PathBuf::from(SETTINGS_FILE)
}

impl AppSettings {
    pub fn load() -> Self {
        std::fs::read_to_string(settings_path())
            .ok()
            .and_then(|text| serde_json::from_str(&text).ok())
            .unwrap_or_default()
    }

    pub fn save(&self) -> Result<()> {
        let json = serde_json::to_string_pretty(self)?;
        std::fs::write(settings_path(), json)?;
        Ok(())
    }

    /// Reloads before changing so a setting saved elsewhere since startup isn't overwritten.
    pub fn update(change: impl FnOnce(&mut AppSettings)) {
        let mut settings = Self::load();
        change(&mut settings);
        if let Err(e) = settings.save() {
            log::error!("failed to save settings: {e}");
        }
    }
}
