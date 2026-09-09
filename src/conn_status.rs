use crate::theme;
use eframe::egui;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PortState {
    Disconnected,
    Connecting,
    Ready,
    LostCommunication,
    Disconnecting,
}

impl PortState {
    pub fn label(self) -> &'static str {
        match self {
            PortState::Disconnected => "Disconnected",
            PortState::Connecting => "Connecting",
            PortState::Ready => "Ready",
            PortState::LostCommunication => "Lost Communication",
            PortState::Disconnecting => "Disconnecting",
        }
    }

    pub fn color(self, palette: &theme::Palette) -> egui::Color32 {
        match self {
            PortState::Disconnected => palette.error,
            PortState::Connecting | PortState::Disconnecting => palette.warning,
            PortState::Ready => palette.success,
            PortState::LostCommunication => palette.error_transient,
        }
    }

    pub fn is_ready(self) -> bool {
        matches!(self, PortState::Ready)
    }

    pub fn is_idle(self) -> bool {
        matches!(self, PortState::Disconnected)
    }
}

impl Default for PortState {
    fn default() -> Self {
        PortState::Disconnected
    }
}

pub fn show_port(ui: &mut egui::Ui, state: PortState) {
    let color = state.color(theme::palette(ui));
    ui.colored_label(color, state.label());
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OverallState {
    Ready,
    NotReady,
}

impl OverallState {
    pub fn from_ports(vtx: PortState, meter: PortState) -> Self {
        if vtx.is_ready() && meter.is_ready() {
            OverallState::Ready
        } else {
            OverallState::NotReady
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            OverallState::Ready => "Ready",
            OverallState::NotReady => "Not Ready",
        }
    }

    pub fn color(self, palette: &theme::Palette) -> egui::Color32 {
        match self {
            OverallState::Ready => palette.success,
            OverallState::NotReady => palette.error,
        }
    }
}

pub fn show_overall(ui: &mut egui::Ui, state: OverallState) {
    let color = state.color(theme::palette(ui));
    ui.colored_label(color, state.label());
}
