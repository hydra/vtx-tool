use crate::theme;
use eframe::egui;

pub const VTX_NOT_READY_HINT: &str = "Connect to the VTX first.";
pub const NOT_READY_TO_CALIBRATE_HINT: &str =
    "Calibration needs both the VTX and the power meter to be Ready.";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PortState {
    #[default]
    Disconnected,
    /// Port open, waiting for the device's first reply.
    Connecting,
    /// Port open (or being reopened) but the device has not replied for a while since connecting.
    NotResponding,
    Ready,
    /// The device was replying and has stopped; the port is held open or being reopened.
    LostCommunication,
    Disconnecting,
}

impl PortState {
    pub fn label(self) -> &'static str {
        match self {
            PortState::Disconnected => "Disconnected",
            PortState::Connecting => "Connecting",
            PortState::NotResponding => "Not Responding",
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
            PortState::NotResponding | PortState::LostCommunication => palette.error_transient,
        }
    }

    pub fn is_ready(self) -> bool {
        matches!(self, PortState::Ready)
    }

    pub fn is_disconnected(self) -> bool {
        matches!(self, PortState::Disconnected)
    }

    fn is_faulty(self) -> bool {
        matches!(
            self,
            PortState::NotResponding | PortState::LostCommunication
        )
    }
}

pub fn show_port(ui: &mut egui::Ui, state: PortState) {
    let color = state.color(theme::palette(ui));
    ui.colored_label(color, state.label());
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OverallState {
    Disconnected,
    Connecting,
    Disconnecting,
    VtxOnly,
    MeterOnly,
    Ready,
    Calibrating,
    Problem,
}

impl OverallState {
    pub fn from_ports(vtx: PortState, meter: PortState) -> Self {
        let either = |state: PortState| vtx == state || meter == state;
        if vtx.is_faulty() || meter.is_faulty() {
            OverallState::Problem
        } else if either(PortState::Connecting) {
            OverallState::Connecting
        } else if either(PortState::Disconnecting) {
            OverallState::Disconnecting
        } else {
            match (vtx.is_ready(), meter.is_ready()) {
                (true, true) => OverallState::Ready,
                (true, false) => OverallState::VtxOnly,
                (false, true) => OverallState::MeterOnly,
                (false, false) => OverallState::Disconnected,
            }
        }
    }

    /// Only a fully connected run counts as calibrating; a connection fault during the run
    /// still shows as the fault.
    pub fn while_calibrating(self, calibration_running: bool) -> Self {
        if calibration_running && self.is_ready() {
            OverallState::Calibrating
        } else {
            self
        }
    }

    pub fn is_ready(self) -> bool {
        matches!(self, OverallState::Ready)
    }

    pub fn label(self) -> &'static str {
        match self {
            OverallState::Disconnected => "Disconnected",
            OverallState::Connecting => "Connecting",
            OverallState::Disconnecting => "Disconnecting",
            OverallState::VtxOnly => "VTX only",
            OverallState::MeterOnly => "Power meter only",
            OverallState::Ready => "Ready",
            OverallState::Calibrating => "Calibrating",
            OverallState::Problem => "Problem",
        }
    }

    pub fn description(self) -> &'static str {
        match self {
            OverallState::Disconnected => "Neither the VTX nor the power meter is connected.",
            OverallState::Connecting => "Waiting for a device to reply.",
            OverallState::Disconnecting => "Closing a device's port.",
            OverallState::VtxOnly => "The VTX can be configured; calibration needs a power meter.",
            OverallState::MeterOnly => "The power meter is connected; connect the VTX.",
            OverallState::Ready => "Both the VTX and the power meter are ready.",
            OverallState::Calibrating => "A calibration run is in progress.",
            OverallState::Problem => "A device is not responding.",
        }
    }

    pub fn color(self, palette: &theme::Palette) -> egui::Color32 {
        match self {
            OverallState::Disconnected => palette.error,
            OverallState::Connecting | OverallState::Disconnecting => palette.warning,
            OverallState::VtxOnly | OverallState::MeterOnly => palette.warning,
            OverallState::Ready | OverallState::Calibrating => palette.success,
            OverallState::Problem => palette.error_transient,
        }
    }
}

pub fn show_overall(ui: &mut egui::Ui, state: OverallState) {
    let color = state.color(theme::palette(ui));
    ui.colored_label(color, state.label())
        .on_hover_text(state.description());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vtx_alone_is_usable_but_cannot_calibrate() {
        let overall = OverallState::from_ports(PortState::Ready, PortState::Disconnected);
        assert_eq!(overall, OverallState::VtxOnly);
        assert!(!overall.is_ready());
    }

    #[test]
    fn both_ready_is_ready() {
        let overall = OverallState::from_ports(PortState::Ready, PortState::Ready);
        assert!(overall.is_ready());
    }

    #[test]
    fn a_connection_fault_during_calibration_shows_the_fault() {
        let ready = OverallState::from_ports(PortState::Ready, PortState::Ready);
        assert_eq!(ready.while_calibrating(true), OverallState::Calibrating);
        let faulty = OverallState::from_ports(PortState::Ready, PortState::LostCommunication);
        assert_eq!(faulty.while_calibrating(true), OverallState::Problem);
    }

    #[test]
    fn a_silent_device_is_a_problem_even_while_the_other_connects() {
        let overall = OverallState::from_ports(PortState::Connecting, PortState::NotResponding);
        assert_eq!(overall, OverallState::Problem);
    }

    #[test]
    fn connecting_takes_precedence_over_partial_readiness() {
        let overall = OverallState::from_ports(PortState::Ready, PortState::Connecting);
        assert_eq!(overall, OverallState::Connecting);
    }
}
