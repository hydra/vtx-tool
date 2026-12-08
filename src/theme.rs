//! Application-wide color palette.
//!
//! Every semantic color used anywhere in the app is defined once here, as
//! a dark-mode/light-mode pair -- never as a bare `Color32` literal at the
//! call site. A color tuned to read well on a dark background (a light
//! yellow, say) can be close to invisible on a light one, so each palette
//! is its own hand-picked set rather than one derived from the other by a
//! brightness flip.
//!
//! [`is_dark`] is the ONLY place in the app that reads
//! `ui.visuals().dark_mode` for palette purposes -- every other function
//! here, and every caller elsewhere in the app, takes a `&Palette` (from
//! [`palette`]) rather than re-deriving dark/light mode itself.

use eframe::egui::{Color32, ThemePreference, Ui};
use serde::{Deserialize, Serialize};

pub struct Palette {
    pub success: Color32,
    pub warning: Color32,
    pub error: Color32,
    /// A degraded-but-not-fully-failed state (e.g. a port that was Ready
    /// and lost communication) -- distinct from `error` so the two are
    /// still visually distinguishable from one another.
    pub error_transient: Color32,
    pub neutral: Color32,

    pub temp_pa: Color32,
    pub temp_mcu: Color32,

    pub thermal_limit_active: Color32,
    pub thermal_limit_target: Color32,

    pub voltage_vbias: Color32,
    pub voltage_vdet: Color32,
    pub voltage_vref: Color32,

    pub cal_calibrated: Color32,
    pub cal_current: Color32,
    pub cal_limit_hit: Color32,
    pub cal_uncalibrated: Color32,
    pub cal_skipped: Color32,
    pub cal_pa_failure: Color32,
    pub cal_not_settled: Color32,
    pub cal_manual: Color32,
}

const DARK: Palette = Palette {
    success: Color32::from_rgb(70, 170, 100),
    warning: Color32::from_rgb(220, 180, 60),
    error: Color32::from_rgb(220, 80, 80),
    error_transient: Color32::from_rgb(200, 90, 40),
    neutral: Color32::from_rgb(160, 160, 160),

    temp_pa: Color32::from_rgb(230, 210, 60),
    temp_mcu: Color32::from_rgb(230, 140, 60),

    thermal_limit_active: Color32::from_rgb(220, 80, 80),
    thermal_limit_target: Color32::from_rgb(160, 160, 160),

    voltage_vbias: Color32::from_rgb(80, 180, 230),
    voltage_vdet: Color32::from_rgb(220, 110, 210),
    voltage_vref: Color32::from_rgb(110, 200, 110),

    cal_calibrated: Color32::from_rgb(45, 85, 55),
    cal_current: Color32::from_rgb(45, 70, 100),
    cal_limit_hit: Color32::from_rgb(100, 45, 45),
    cal_uncalibrated: Color32::from_rgb(100, 78, 40),
    cal_skipped: Color32::from_rgb(70, 70, 75),
    cal_pa_failure: Color32::from_rgb(165, 80, 15),
    cal_not_settled: Color32::from_rgb(140, 100, 20),
    cal_manual: Color32::from_rgb(80, 55, 100),
};

const LIGHT: Palette = Palette {
    success: Color32::from_rgb(30, 130, 70),
    warning: Color32::from_rgb(150, 110, 0),
    error: Color32::from_rgb(190, 30, 30),
    error_transient: Color32::from_rgb(180, 90, 20),
    neutral: Color32::from_rgb(100, 100, 100),

    temp_pa: Color32::from_rgb(211, 217, 0),
    temp_mcu: Color32::from_rgb(180, 90, 20),

    thermal_limit_active: Color32::from_rgb(190, 30, 30),
    thermal_limit_target: Color32::from_rgb(100, 100, 100),

    voltage_vbias: Color32::from_rgb(20, 110, 170),
    voltage_vdet: Color32::from_rgb(170, 40, 150),
    voltage_vref: Color32::from_rgb(40, 140, 60),

    cal_calibrated: Color32::from_rgb(198, 235, 205),
    cal_current: Color32::from_rgb(200, 220, 245),
    cal_limit_hit: Color32::from_rgb(245, 200, 200),
    cal_uncalibrated: Color32::from_rgb(245, 224, 180),
    cal_skipped: Color32::from_rgb(220, 220, 224),
    cal_pa_failure: Color32::from_rgb(250, 210, 170),
    cal_not_settled: Color32::from_rgb(247, 223, 150),
    cal_manual: Color32::from_rgb(222, 205, 235),
};

/// The single source of truth for whether the app is currently rendering
/// in dark or light mode. See the module doc comment -- nothing else in
/// the app should read `ui.visuals().dark_mode` directly for color
/// purposes; go through [`palette`] instead.
pub fn is_dark(ui: &Ui) -> bool {
    ui.visuals().dark_mode
}

pub fn palette(ui: &Ui) -> &'static Palette {
    if is_dark(ui) {
        &DARK
    } else {
        &LIGHT
    }
}

/// The user's persisted theme choice (see `AppSettings::theme`). Mirrors
/// `egui::ThemePreference` one-to-one -- a separate type only because
/// `ThemePreference` itself doesn't implement `Serialize`/`Deserialize`
/// without enabling egui's own `serde` cargo feature, which nothing else
/// in this app needs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ThemeChoice {
    Light,
    Dark,
    #[default]
    Auto,
}

impl From<ThemeChoice> for ThemePreference {
    fn from(choice: ThemeChoice) -> Self {
        match choice {
            ThemeChoice::Light => ThemePreference::Light,
            ThemeChoice::Dark => ThemePreference::Dark,
            ThemeChoice::Auto => ThemePreference::System,
        }
    }
}

impl From<ThemePreference> for ThemeChoice {
    fn from(preference: ThemePreference) -> Self {
        match preference {
            ThemePreference::Light => ThemeChoice::Light,
            ThemePreference::Dark => ThemeChoice::Dark,
            ThemePreference::System => ThemeChoice::Auto,
        }
    }
}
