use crate::app::{grid_label, LEFT_COLUMN_MIN_WIDTH};
use crate::calibration_engine::{self, CellStatus, LevelStatus, DAC_MAX_MV, DAC_MIN_MV};
use crate::conn_status;
use crate::msp;
use crate::power_meter::{nearest_band, FrequencyCapability};
use crate::settings::AppSettings;
use crate::state::SharedHandles;
use crate::theme;
use crate::worker::{Command, LevelOverride, SharedSweep, HISTORY_WINDOW_SECS};
use eframe::egui;
use egui::SliderClamping;
use egui_plot::{AxisHints, HPlacement, Legend, Line, Plot, PlotPoints};
use egui_table::AutoSizeMode;
use std::collections::HashMap;
use std::sync::mpsc::Sender;
use std::time::{Duration, Instant};

const CANDIDATE_HZ: &[(f64, &str)] = &[
    (20.0, "20 Hz (50ms)"),
    (10.0, "10 Hz (100ms)"),
    (5.0, "5 Hz (200ms)"),
    (1.0, "1 Hz (1 second)"),
    (0.5, "0.5 Hz (2 seconds)"),
];

const EXTERNAL_ATTENUATION_TOOLTIP: &str = "The total attenuation of any external attenuators between the VTX and the power meter, so that readings show the VTX's output power. For ImmersionRC V1 power meters also set the same attenuation on the power meter itself. For the tinySA Ultra the tool sets the meter's external gain to the negative of this value.";

// Reserved for the Slider's own value/drag-value text plus grid/frame spacing,
// so the widened rail doesn't push the row past the group's edge.
const DAC_SLIDER_RESERVED_WIDTH: f32 = 90.0;
const DAC_SLIDER_MIN_WIDTH: f32 = 60.0;

fn format_power(mw: f32) -> String {
    if mw >= 1000.0 {
        format!("{:.3} W", mw / 1000.0)
    } else if mw >= 1.0 {
        format!("{:.3} mW", mw)
    } else {
        format!("{:.1} \u{b5}W", mw * 1000.0)
    }
}

pub struct CalibrationPageState {
    pub tolerance_pct: f32,
    // Persisted (see AppSettings::warm_up_max_secs) -- wired in from
    // settings at startup by app.rs, saved back to settings.json whenever
    // the user changes it. Not a client-side-only default: the same
    // ceiling is what SweepEngine actually soaks against.
    pub warm_up_max_secs: u32,
    // NOT persisted -- reflects live hardware, not user preference. Starts
    // true; forced false (and the checkbox disabled) once the worker
    // reports ntc_raw==0, meaning no NTC is fitted, so warm-up has nothing
    // to read from that probe. See the "Use NTC" checkbox in show().
    pub use_ntc: bool,
    pub checked: HashMap<u8, bool>,
    show_confirm_dialog: bool,
    show_erase_confirm_dialog: bool,
    plot_reset_requested: bool,
    pending_skip_count: u32,
    skip_debounce_until: Option<Instant>,
    // The layout last used to populate power_level_count_edit/frequencies_edit
    // below -- re-synced from shared.vtx.power_table_layout whenever that
    // changes (a fresh Refresh, Apply, or Erase), so those two fields always
    // reflect what the VTX actually reported, never a client-side guess.
    last_synced_layout: Option<msp::PowerTableLayout>,
    power_level_count_edit: u8,
    frequencies_edit: Vec<u16>,
    // Frequencies popped off frequencies_edit by a shrink, in the order
    // removed (highest position first) -- a grow pops them back in the
    // same order, so a shrink-then-grow round-trip restores exactly what
    // was there, matching vtx_table.rs's resize_bands()/resize_power_levels().
    removed_frequencies: Vec<u16>,
    // Same pattern, for the calibration table's editable per-level fields
    // (mW/Boost/RTC6705): a persistent local buffer the table edits
    // in-place, re-synced from shared.vtx.pa_table only when THAT changes
    // (never when the buffer itself differs from it -- that's the whole
    // point of a pending edit) and sent to the VTX only on "Apply Layout".
    // Editing purely locally, with no network call per keystroke/drag
    // frame, is what makes dragging a slider here behave like dragging a
    // slider anywhere else in this app.
    last_synced_pa_table: Vec<msp::PaCalibration>,
    entries_edit: Vec<msp::PaCalibration>,
    // Levels popped off entries_edit by a shrink, restored (in reverse
    // order) by a subsequent grow -- see removed_frequencies above.
    removed_levels: Vec<msp::PaCalibration>,
    // None until the user drags the divider under the table, so the table
    // keeps tracking DEFAULT_VISIBLE_ROWS as the level count changes.
    table_rows_height: Option<f32>,
}

impl Default for CalibrationPageState {
    fn default() -> Self {
        Self {
            tolerance_pct: 10.0,
            warm_up_max_secs: calibration_engine::WARM_UP_MAX_DURATION_DEFAULT_SECS,
            use_ntc: true,
            checked: HashMap::new(),
            show_confirm_dialog: false,
            show_erase_confirm_dialog: false,
            plot_reset_requested: false,
            pending_skip_count: 0,
            skip_debounce_until: None,
            last_synced_layout: None,
            power_level_count_edit: 1,
            frequencies_edit: Vec::new(),
            removed_frequencies: Vec::new(),
            last_synced_pa_table: Vec::new(),
            entries_edit: Vec::new(),
            removed_levels: Vec::new(),
            table_rows_height: None,
        }
    }
}

/// True if any of the fields editable in the calibration table (mW,
/// Boost, RTC6705) differ between the local edit buffer and what the VTX
/// last reported for that level. Deliberately ignores calibration[]/
/// detector[] (value/detector) -- those are sweep-produced, read-only in
/// this table, and always mirror the VTX anyway.
fn level_fields_changed(edited: &msp::PaCalibration, orig: &msp::PaCalibration) -> bool {
    edited.m_w != orig.m_w
        || edited.ext_pa_enable != orig.ext_pa_enable
        || edited.rtc6705_level != orig.rtc6705_level
}

/// Builds the per-level overrides to reapply after a layout change resets
/// the VTX's calibration data on Apply. `source` is the ground truth of
/// what (mW, frequency) pairing each cell was actually captured under --
/// page.last_synced_pa_table, positionally aligned to `old_freqs` (i.e.
/// page.last_synced_layout's frequency list) -- deliberately NOT
/// page.entries_edit, whose mW fields may already hold local, not-yet-sent
/// edits by the time this runs (editing a level's mW must not disturb
/// which cells its *existing* calibration data is keyed under). `destination`
/// (page.entries_edit) then decides where each cell lands: for every
/// destination level, a cell survives into `new_freqs` if a source level was
/// once calibrated at that level's *current* mW and that same frequency,
/// wherever it now sits; everything else is left for the firmware's own
/// reset default.
fn build_level_overrides(
    source: &[msp::PaCalibration],
    old_freqs: &[u16],
    destination: &[msp::PaCalibration],
    new_freqs: &[u16],
) -> Vec<LevelOverride> {
    let mut cells: HashMap<(u16, u16), (u16, u16)> = HashMap::new();
    for entry in source {
        for (i, &freq) in old_freqs.iter().enumerate() {
            if let (Some(&value_mv), Some(&detector_mv)) =
                (entry.value.get(i), entry.detector.get(i))
            {
                cells.insert((entry.m_w, freq), (value_mv, detector_mv));
            }
        }
    }
    destination
        .iter()
        .map(|entry| LevelOverride {
            idx: entry.idx,
            m_w: entry.m_w,
            ext_pa_enable: entry.ext_pa_enable,
            rtc6705_level: entry.rtc6705_level,
            cells: new_freqs
                .iter()
                .map(|freq| cells.get(&(entry.m_w, *freq)).copied())
                .collect(),
        })
        .collect()
}

/// Merges one `LevelOverride` onto `fallback` (that same level's last-
/// confirmed VTX state) to produce the full entry to send when no layout
/// change -- and so no firmware-side reset -- is involved: cells with a
/// match take the overridden (relocated) value/detector, everything else
/// keeps `fallback`'s own, i.e. is left untouched.
fn apply_level_override(ov: &LevelOverride, fallback: &msp::PaCalibration) -> msp::PaCalibration {
    let mut value = fallback.value.clone();
    let mut detector = fallback.detector.clone();
    for (i, cell) in ov.cells.iter().enumerate() {
        if let Some((value_mv, detector_mv)) = cell {
            if let Some(v) = value.get_mut(i) {
                *v = *value_mv;
            }
            if let Some(d) = detector.get_mut(i) {
                *d = *detector_mv;
            }
        }
    }
    msp::PaCalibration {
        idx: ov.idx,
        m_w: ov.m_w,
        value,
        detector,
        ext_pa_enable: ov.ext_pa_enable,
        rtc6705_level: ov.rtc6705_level,
    }
}

/// Grows/shrinks the calibration-frequency editor list to `target` entries,
/// same shrink-to-stack/grow-from-stack pattern as vtx_table.rs's
/// resize_bands()/resize_power_levels(): a shrink pushes the removed
/// frequencies onto `removed`, and a grow pops them back first -- so a
/// shrink-then-grow round-trip loses nothing. Only once `removed` is
/// exhausted does a grow fall back to synthesizing a new default, 50MHz
/// above the last one (matching the ImmersionRC V2 meter's own point
/// spacing), clamped to the valid 5600-6000 MHz range.
fn resize_frequencies(freqs: &mut Vec<u16>, target: usize, removed: &mut Vec<u16>) {
    while freqs.len() > target {
        if let Some(f) = freqs.pop() {
            removed.push(f);
        }
    }
    while freqs.len() < target {
        let next = removed
            .pop()
            .unwrap_or_else(|| freqs.last().map(|&f| (f + 50).min(6000)).unwrap_or(5800));
        freqs.push(next);
    }
}

/// Grows/shrinks the calibration table's editor list to `target` levels,
/// same shrink-to-stack/grow-from-stack pattern as resize_frequencies()
/// above. A newly-grown level with nothing to restore starts uncalibrated
/// (mW=0, all-zero calibration/detector data sized to `freq_point_count`),
/// same as a level the VTX itself has never seen calibration data for.
fn resize_levels(
    entries: &mut Vec<msp::PaCalibration>,
    target: usize,
    removed: &mut Vec<msp::PaCalibration>,
    freq_point_count: usize,
) {
    while entries.len() > target {
        if let Some(e) = entries.pop() {
            removed.push(e);
        }
    }
    while entries.len() < target {
        let mut entry = removed.pop().unwrap_or_else(|| msp::PaCalibration {
            value: vec![0; freq_point_count],
            detector: vec![0; freq_point_count],
            ..Default::default()
        });
        entry.idx = entries.len() as u8 + 1;
        entries.push(entry);
    }
}

const SKIP_DEBOUNCE: Duration = Duration::from_millis(500);

fn cell_color(status: CellStatus, palette: &theme::Palette) -> Option<egui::Color32> {
    match status {
        CellStatus::Default => None,
        CellStatus::Calibrated => Some(palette.cal_calibrated),
        CellStatus::Current => Some(palette.cal_current),
        CellStatus::LimitHit => Some(palette.cal_limit_hit),
        CellStatus::Uncalibrated => Some(palette.cal_uncalibrated),
        CellStatus::Skipped => Some(palette.cal_skipped),
        CellStatus::PaFailure => Some(palette.cal_pa_failure),
        CellStatus::NotSettled => Some(palette.cal_not_settled),
        CellStatus::Manual => Some(palette.cal_manual),
    }
}

fn colored_cell(ui: &mut egui::Ui, text: String, status: CellStatus) {
    if let Some(color) = cell_color(status, theme::palette(ui)) {
        ui.painter().rect_filled(ui.max_rect(), 0.0, color);
    }
    if status == CellStatus::Current {
        let stroke = egui::Stroke::new(2.0, ui.visuals().selection.stroke.color);
        ui.painter()
            .rect_stroke(ui.max_rect(), 0.0, stroke, egui::StrokeKind::Inside);
    }
    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Truncate);
    ui.centered_and_justified(|ui| ui.label(text));
}

// Fixed prefix (checkbox, idx, mW) + 2*freq_point_count calibration/detector
// columns + fixed suffix (Boost, RTC6705, Limit, Status) -- see col_widths().
const FIXED_PREFIX_WIDTHS: [f32; 3] = [24.0, 28.0, 55.0];
const FREQ_COL_WIDTH: f32 = 55.0;
const FIXED_SUFFIX_WIDTHS: [f32; 4] = [45.0, 65.0, 70.0, 160.0];

fn col_widths(freq_point_count: usize) -> Vec<f32> {
    FIXED_PREFIX_WIDTHS
        .iter()
        .copied()
        .chain(std::iter::repeat(FREQ_COL_WIDTH).take(freq_point_count * 2))
        .chain(FIXED_SUFFIX_WIDTHS.iter().copied())
        .collect()
}

const GROUP_ROW_HEIGHT: f32 = 18.0;
const HEADER_ROW_HEIGHT: f32 = 18.0;
const DATA_ROW_HEIGHT: f32 = 20.0;
const DEFAULT_VISIBLE_ROWS: usize = 10;
const TABLE_DIVIDER_HEIGHT: f32 = 8.0;

fn visible_rows_height(requested: Option<f32>, num_rows: usize) -> f32 {
    let all_rows_height = num_rows.max(1) as f32 * DATA_ROW_HEIGHT;
    let default_height = num_rows.clamp(1, DEFAULT_VISIBLE_ROWS) as f32 * DATA_ROW_HEIGHT;
    requested
        .unwrap_or(default_height)
        .clamp(DATA_ROW_HEIGHT, all_rows_height)
}

// egui's default scroll bars float over the content instead of taking up
// space, so without this reservation the table's horizontal scroll bar
// covers its last visible row.
fn horizontal_scroll_bar_height(ui: &egui::Ui) -> f32 {
    let scroll = &ui.spacing().scroll;
    scroll.bar_width + scroll.bar_inner_margin + scroll.bar_outer_margin
}

/// A horizontal drag handle; dragging it changes `rows_height`, double-clicking
/// resets it to the default.
fn table_divider(ui: &mut egui::Ui, rows_height: &mut Option<f32>, current_height: f32) {
    let (rect, response) = ui.allocate_exact_size(
        egui::vec2(ui.available_width(), TABLE_DIVIDER_HEIGHT),
        egui::Sense::click_and_drag(),
    );
    let response = response
        .on_hover_cursor(egui::CursorIcon::ResizeVertical)
        .on_hover_text("Drag to show more or fewer power levels, double-click to reset.");
    if response.double_clicked() {
        *rows_height = None;
    } else if response.dragged() {
        // Start from the clamped height, so dragging past either limit
        // responds immediately when the drag direction reverses.
        *rows_height = Some(current_height + response.drag_delta().y);
    }
    let stroke = if response.hovered() || response.dragged() {
        ui.style().interact(&response).fg_stroke
    } else {
        ui.visuals().widgets.noninteractive.bg_stroke
    };
    ui.painter().hline(rect.x_range(), rect.center().y, stroke);
}

struct PaTableDelegate<'a> {
    // A mutable borrow of the page's persistent edit buffer, not an owned
    // clone -- so an in-progress drag's value survives from one frame to
    // the next instead of being reset by a fresh clone of shared.vtx.pa_table
    // every frame (which would happen before the drag is ever sent
    // anywhere, since edits are no longer pushed out per-frame or even
    // per-commit -- see level_fields_changed() and the "Apply Layout"
    // button in show()).
    entries: &'a mut Vec<msp::PaCalibration>,
    frequencies: Vec<u16>,
    checked: &'a mut HashMap<u8, bool>,
    sweep_active: bool,
    cal_status: Vec<Vec<CellStatus>>,
    det_status: Vec<Vec<CellStatus>>,
    level_status: Vec<Option<LevelStatus>>,
    limits: Vec<Option<i32>>,
    current: Option<calibration_engine::CurrentStep>,
    row_height: f32,
}

impl PaTableDelegate<'_> {
    fn num_freq(&self) -> usize {
        self.frequencies.len()
    }

    fn column_label(&self, col: usize) -> String {
        let n = self.num_freq();
        match col {
            0 => String::new(),
            1 => "idx".to_string(),
            2 => "mW".to_string(),
            c if c >= 3 && c < 3 + n => self.frequencies[c - 3].to_string(),
            c if c >= 3 + n && c < 3 + 2 * n => self.frequencies[c - 3 - n].to_string(),
            c if c == 3 + 2 * n => "Boost".to_string(),
            c if c == 4 + 2 * n => "RTC6705".to_string(),
            c if c == 5 + 2 * n => "Limit (mV)".to_string(),
            c if c == 6 + 2 * n => "Status".to_string(),
            _ => String::new(),
        }
    }
}

impl egui_table::TableDelegate for PaTableDelegate<'_> {
    fn prepare(&mut self, _info: &egui_table::PrefetchInfo) {}

    fn header_cell_ui(&mut self, ui: &mut egui::Ui, cell_inf: &egui_table::HeaderCellInfo) {
        let egui_table::HeaderCellInfo {
            group_index,
            row_nr,
            ..
        } = cell_inf;
        ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Truncate);
        match row_nr {
            0 => {
                let text = match group_index {
                    1 => "VBIAS (mV)",
                    2 => "Detector (mV)",
                    _ => "",
                };
                if !text.is_empty() {
                    ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                        ui.strong(text);
                    });
                }
            }
            1 => {
                ui.strong(self.column_label(*group_index));
            }
            _ => {}
        }
    }

    fn row_ui(&mut self, _ui: &mut egui::Ui, _row_nr: u64) {}

    fn cell_ui(&mut self, ui: &mut egui::Ui, cell_info: &egui_table::CellInfo) {
        let egui_table::CellInfo { row_nr, col_nr, .. } = *cell_info;
        ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Truncate);
        let row_nr = row_nr as usize;
        let n = self.num_freq();
        let Some(entry) = self.entries.get_mut(row_nr) else {
            return;
        };

        match col_nr {
            0 => {
                let checked = self.checked.entry(entry.idx).or_insert(entry.ext_pa_enable);
                ui.add_enabled(!self.sweep_active, egui::Checkbox::new(checked, ""));
            }
            1 => {
                ui.label(entry.idx.to_string());
            }
            2 => {
                ui.add_enabled(
                    !self.sweep_active,
                    egui::DragValue::new(&mut entry.m_w).suffix(" mW"),
                );
            }
            c if c >= 3 && c < 3 + n => {
                let i = c - 3;
                let text = self
                    .current
                    .as_ref()
                    .filter(|cs| cs.level == entry.idx && cs.freq_idx == i)
                    .and_then(|cs| cs.vbias_mv)
                    .map(|v| v.to_string())
                    .unwrap_or_else(|| entry.value.get(i).copied().unwrap_or(0).to_string());
                colored_cell(ui, text, self.cal_status[row_nr][i]);
            }
            c if c >= 3 + n && c < 3 + 2 * n => {
                let i = c - 3 - n;
                let text = self
                    .current
                    .as_ref()
                    .filter(|cs| cs.level == entry.idx && cs.freq_idx == i)
                    .and_then(|cs| cs.detector_mv)
                    .map(|v| v.to_string())
                    .unwrap_or_else(|| entry.detector.get(i).copied().unwrap_or(0).to_string());
                colored_cell(ui, text, self.det_status[row_nr][i]);
            }
            c if c == 3 + 2 * n => {
                ui.add_enabled(
                    !self.sweep_active,
                    egui::Checkbox::new(&mut entry.ext_pa_enable, ""),
                );
            }
            c if c == 4 + 2 * n => {
                let mut level = entry.rtc6705_level as i32;
                if ui
                    .add_enabled(
                        !self.sweep_active,
                        egui::DragValue::new(&mut level).range(0..=3),
                    )
                    .changed()
                {
                    entry.rtc6705_level = level as u8;
                }
            }
            c if c == 5 + 2 * n => {
                ui.label(
                    self.limits[row_nr]
                        .map(|v| v.to_string())
                        .unwrap_or_else(|| "-".to_string()),
                );
            }
            c if c == 6 + 2 * n => {
                ui.label(status_text(self.level_status[row_nr].as_ref()));
            }
            _ => {}
        }
    }

    fn row_top_offset(&self, _ctx: &egui::Context, _table_id: egui::Id, row_nr: u64) -> f32 {
        row_nr as f32 * self.row_height
    }
}

fn status_text(status: Option<&LevelStatus>) -> String {
    match status {
        None => "Not calibrated".to_string(),
        Some(LevelStatus::Pending) => "Pending".to_string(),
        Some(LevelStatus::InProgress(s)) => s.clone(),
        Some(LevelStatus::Done) => "Done".to_string(),
        Some(LevelStatus::Aborted) => "Aborted".to_string(),
        Some(LevelStatus::Skipped) => "Skipped".to_string(),
        Some(LevelStatus::PaFailure) => "PA Failure".to_string(),
        Some(LevelStatus::NotSettled) => "Not Settled".to_string(),
    }
}

fn min_max_or(points: &[[f64; 2]], default_lo: f64, default_hi: f64) -> (f64, f64) {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &[_, y] in points {
        lo = lo.min(y);
        hi = hi.max(y);
    }
    if lo < hi {
        (lo, hi)
    } else {
        (default_lo, default_hi)
    }
}

pub fn show(
    ui: &mut egui::Ui,
    shared: &SharedHandles,
    sweep: &SharedSweep,
    cmd_tx: &Sender<Command>,
    page: &mut CalibrationPageState,
) {
    ui.heading("RF Calibration");

    ui.separator();

    {
        let (last_dbm, power_history) = {
            let meter = shared.meter.lock().unwrap();
            (meter.last_dbm, meter.power_history.clone())
        };
        let (pa_temp_history, mcu_temp_history) = {
            let vtx = shared.vtx.lock().unwrap();
            (vtx.pa_temp_history.clone(), vtx.mcu_temp_history.clone())
        };

        ui.label(match last_dbm {
            Some(dbm) => format!(
                "Power meter: {:.2} dBm  ({})",
                dbm,
                format_power(10f32.powf(dbm / 10.0))
            ),
            None => "Power meter: (no reading yet)".to_string(),
        });

        let power_points: Vec<[f64; 2]> = power_history
            .iter()
            .map(|&(t, mw)| [t, mw as f64])
            .collect();
        let temp_points_raw: Vec<[f64; 2]> = pa_temp_history
            .iter()
            .map(|&(t, c)| [t, c as f64])
            .collect();
        let mcu_temp_points_raw: Vec<[f64; 2]> = mcu_temp_history
            .iter()
            .map(|&(t, c)| [t, c as f64])
            .collect();
        let latest_t = power_history
            .back()
            .map(|&(t, _)| t)
            .unwrap_or(0.0)
            .max(pa_temp_history.back().map(|&(t, _)| t).unwrap_or(0.0))
            .max(mcu_temp_history.back().map(|&(t, _)| t).unwrap_or(0.0));

        let (power_lo, power_hi) = min_max_or(&power_points, 0.0, 1.0);
        let combined_temp_points: Vec<[f64; 2]> = temp_points_raw
            .iter()
            .chain(mcu_temp_points_raw.iter())
            .copied()
            .collect();
        let (temp_lo, temp_hi) = min_max_or(&combined_temp_points, 0.0, 1.0);
        let temp_to_power =
            move |t: f64| power_lo + (t - temp_lo) / (temp_hi - temp_lo) * (power_hi - power_lo);
        let power_to_temp =
            move |p: f64| temp_lo + (p - power_lo) / (power_hi - power_lo) * (temp_hi - temp_lo);
        let temp_points_scaled: PlotPoints = temp_points_raw
            .iter()
            .map(|&[t, c]| [t, temp_to_power(c)])
            .collect();
        let mcu_temp_points_scaled: PlotPoints = mcu_temp_points_raw
            .iter()
            .map(|&[t, c]| [t, temp_to_power(c)])
            .collect();
        let power_points: PlotPoints = power_points.into();

        let left_axis = AxisHints::new_y().label("mW").placement(HPlacement::Left);
        let right_axis = AxisHints::new_y()
            .label("°C")
            .placement(HPlacement::Right)
            .formatter(move |mark, _range| format!("{:.1}", power_to_temp(mark.value)));

        let mut plot = Plot::new("power_history_plot")
            .height(180.0)
            .include_x(latest_t - HISTORY_WINDOW_SECS)
            .include_x(latest_t)
            .x_axis_label("seconds")
            .custom_y_axes(vec![left_axis, right_axis])
            .legend(Legend::default().position(egui_plot::Corner::LeftBottom));
        if page.plot_reset_requested {
            plot = plot.reset();
            page.plot_reset_requested = false;
        }
        let palette = theme::palette(ui);
        let plot_response = plot.show(ui, |plot_ui| {
            plot_ui.line(Line::new("Power (mW)", power_points));
            if !temp_points_raw.is_empty() {
                plot_ui.line(Line::new("PA temp (°C)", temp_points_scaled).color(palette.temp_pa));
            }
            if !mcu_temp_points_raw.is_empty() {
                plot_ui.line(
                    Line::new("MCU temp (°C)", mcu_temp_points_scaled).color(palette.temp_mcu),
                );
            }
        });
        plot_response.response.context_menu(|ui| {
            if ui.button("Reset").clicked() {
                page.plot_reset_requested = true;
            }
        });
    }

    ui.horizontal(|ui| {
        ui.label("Update frequency:");
        let (mut hz, max_hz, mut external_attenuation_db) = {
            let meter = shared.meter.lock().unwrap();
            (
                meter.update_hz,
                meter.kind.max_update_hz() as f64,
                meter.external_attenuation_db,
            )
        };
        let selected_label = CANDIDATE_HZ
            .iter()
            .find(|&&(h, _)| h == hz)
            .map(|&(_, label)| label.to_string())
            .unwrap_or_else(|| format!("{hz} Hz"));
        egui::ComboBox::from_id_salt("update_hz")
            .selected_text(selected_label)
            .show_ui(ui, |ui| {
                for &(h, l) in CANDIDATE_HZ.iter().filter(|&&(h, _)| h <= max_hz) {
                    ui.selectable_value(&mut hz, h, l);
                }
            });
        shared.meter.lock().unwrap().update_hz = hz;

        ui.separator();
        ui.label("External attenuation:")
            .on_hover_text(EXTERNAL_ATTENUATION_TOOLTIP);
        let response = ui
            .add(
                egui::DragValue::new(&mut external_attenuation_db)
                    .suffix(" dB")
                    .range(-50.0..=100.0)
                    .speed(0.1),
            )
            .on_hover_text(EXTERNAL_ATTENUATION_TOOLTIP);
        if response.changed() {
            shared.meter.lock().unwrap().external_attenuation_db = external_attenuation_db;
            let mut settings = AppSettings::load();
            settings.external_attenuation_db = external_attenuation_db;
            let _ = settings.save();
        }
    });

    ui.separator();
    ui.heading("PA calibration table");

    let sweep_active = sweep
        .lock()
        .unwrap()
        .as_ref()
        .map(|e| e.is_active())
        .unwrap_or(false);
    let vtx_ready = shared.port_states().0.is_ready();

    let awaiting_freq_mhz = {
        let g = sweep.lock().unwrap();
        g.as_ref().and_then(|e| match &e.state {
            calibration_engine::EngineState::AwaitingFreqConfirm { freq_mhz, .. } => {
                Some(*freq_mhz)
            }
            _ => None,
        })
    };
    if let Some(freq_mhz) = awaiting_freq_mhz {
        let prompt_mhz = match shared.meter.lock().unwrap().kind.capability() {
            FrequencyCapability::ManualBand { bands_mhz } => {
                nearest_band(&bands_mhz, freq_mhz as u32)
            }
            _ => freq_mhz as u32,
        };
        egui::Window::new("Set power meter frequency")
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .show(ui.ctx(), |ui| {
                ui.label(format!(
                    "Set your power meter to {prompt_mhz} MHz, then continue."
                ));
                ui.horizontal(|ui| {
                    if ui.button("Confirm").clicked() {
                        let _ = cmd_tx.send(Command::ConfirmFrequency);
                    }
                    if ui.button("Abort").clicked() {
                        let _ = cmd_tx.send(Command::AbortSweep);
                    }
                });
            });
    }

    let connection_lost = {
        let g = sweep.lock().unwrap();
        g.as_ref().and_then(|e| match &e.state {
            calibration_engine::EngineState::ConnectionLost {
                level,
                freq_mhz,
                vbias_mv_at_loss,
                reason,
                ..
            } => Some((*level, *freq_mhz, *vbias_mv_at_loss, *reason)),
            _ => None,
        })
    };
    if let Some((level, freq_mhz, vbias_mv_at_loss, reason)) = connection_lost {
        let (vtx_state, meter_state) = shared.port_states();
        egui::Window::new("Connection error")
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .show(ui.ctx(), |ui| {
                let cause = match reason {
                    calibration_engine::ConnectionLossReason::Vtx => "the VTX",
                    calibration_engine::ConnectionLossReason::Meter => "the power meter",
                    calibration_engine::ConnectionLossReason::Both => "the VTX and the power meter",
                };
                ui.label(format!(
                    "Lost communication with {cause} while calibrating level {level} at {freq_mhz}MHz (vbias_mv={vbias_mv_at_loss}). \
                     If the VTX is on a current-limited supply, it may have powered off."
                ));
                ui.label("Reconnecting automatically -- resumes on its own once both are Ready again.");
                ui.horizontal(|ui| {
                    ui.label("VTX:");
                    conn_status::show_port(ui, vtx_state);
                });
                ui.horizontal(|ui| {
                    ui.label("Power Meter:");
                    conn_status::show_port(ui, meter_state);
                });
                if ui.button("Abort").clicked() {
                    let _ = cmd_tx.send(Command::AbortSweep);
                }
            });
    }

    let pa_table = shared.vtx.lock().unwrap().pa_table.clone();
    let layout = shared.vtx.lock().unwrap().power_table_layout.clone();
    // Re-sync from whatever the VTX last reported, every time it changes --
    // there is no client-side default for the layout, only what's actually
    // been read (via Refresh/Apply/Erase, see worker.rs). This also means a
    // fresh read always overwrites any not-yet-applied local edit.
    if layout != page.last_synced_layout {
        match &layout {
            Some(l) => {
                page.power_level_count_edit = l.power_level_count;
                page.frequencies_edit = l.frequencies_mhz.clone();
            }
            // Cleared ahead of a fresh Refresh (see Command::RefreshCalTable
            // in worker.rs) -- nothing confirmed yet, so nothing local to
            // retain either.
            None => {
                page.power_level_count_edit = 1;
                page.frequencies_edit.clear();
                page.removed_frequencies.clear();
            }
        }
        page.last_synced_layout = layout.clone();
    }
    // Same re-sync-on-change pattern for the calibration table's editable
    // per-level fields (mW/Boost/RTC6705) -- see entries_edit's own doc
    // comment on CalibrationPageState.
    if pa_table != page.last_synced_pa_table {
        page.entries_edit = pa_table.clone();
        if pa_table.is_empty() {
            page.removed_levels.clear();
        }
        page.last_synced_pa_table = pa_table.clone();
    }

    let mut sorted_freqs = page.frequencies_edit.clone();
    sorted_freqs.sort_unstable();
    let has_duplicate_freqs = sorted_freqs.windows(2).any(|w| w[0] == w[1]);
    let layout_changed = layout.as_ref().is_some_and(|l| {
        l.power_level_count != page.power_level_count_edit || l.frequencies_mhz != sorted_freqs
    });
    let any_level_changed = page
        .entries_edit
        .iter()
        .zip(pa_table.iter())
        .any(|(edited, orig)| level_fields_changed(edited, orig));
    let has_pending_changes = layout_changed || any_level_changed;
    let can_apply = !sweep_active
        && vtx_ready
        && layout.is_some()
        && !sorted_freqs.is_empty()
        && !has_duplicate_freqs
        && has_pending_changes;

    match &layout {
        None => {
            ui.label(
                egui::RichText::new(
                    "Power levels / calibration points: not yet read -- click Refresh below.",
                )
                .weak()
                .italics(),
            );
        }
        Some(l) => {
            ui.horizontal(|ui| {
                ui.label("Power Levels");
                if ui
                    .add_enabled(
                        !sweep_active,
                        egui::DragValue::new(&mut page.power_level_count_edit)
                            .range(1..=l.power_level_max),
                    )
                    .changed()
                {
                    resize_levels(
                        &mut page.entries_edit,
                        page.power_level_count_edit as usize,
                        &mut page.removed_levels,
                        page.frequencies_edit.len(),
                    );
                }

                ui.add_space(20.0);

                ui.label("Calibration points");
                let mut num_freq = page.frequencies_edit.len() as u8;
                if ui
                    .add_enabled(
                        !sweep_active,
                        egui::DragValue::new(&mut num_freq).range(1..=l.freq_point_max),
                    )
                    .changed()
                {
                    resize_frequencies(
                        &mut page.frequencies_edit,
                        num_freq as usize,
                        &mut page.removed_frequencies,
                    );
                }
            });

            ui.horizontal(|ui| {
                ui.label("Frequencies:");
                for freq in &mut page.frequencies_edit {
                    ui.add_enabled(
                        !sweep_active,
                        egui::DragValue::new(freq).range(5600..=6000).suffix(" MHz"),
                    );
                }
            });
        }
    }

    ui.separator();

    // Driven by the live edit buffer, not the last-confirmed layout -- so
    // the table's column count and header frequencies update immediately
    // as the user changes the calibration point count or drags a
    // frequency value, same as the row count does for power levels.
    let frequencies: Vec<u16> = page.frequencies_edit.clone();
    let n = frequencies.len();
    if n == 0 {
        // Nothing to show yet, and egui_table's grouped header can't
        // represent a zero-width group (see col_widths()/the `groups`
        // list below, which would otherwise include e.g. `3..3`) --
        // don't construct the table at all rather than feed it a
        // degenerate layout.
        ui.label(
            egui::RichText::new(
                "Calibration table: waiting for power table layout -- click Refresh below.",
            )
            .weak()
            .italics(),
        );
    } else {
        let mut cal_status = Vec::with_capacity(page.entries_edit.len());
        let mut det_status = Vec::with_capacity(page.entries_edit.len());
        let mut level_status = Vec::with_capacity(page.entries_edit.len());
        let mut limits = Vec::with_capacity(page.entries_edit.len());
        let current;
        {
            let g = sweep.lock().unwrap();
            current = g.as_ref().and_then(|e| e.current_step());
            for entry in &page.entries_edit {
                let cal: Vec<CellStatus> = (0..n)
                    .map(|i| {
                        if let Some(cur) = &current {
                            if cur.cal_is_current && cur.level == entry.idx && cur.freq_idx == i {
                                return CellStatus::Current;
                            }
                        }
                        g.as_ref()
                            .and_then(|e| e.cal_cell_status.get(&(entry.idx, i)).copied())
                            .unwrap_or(CellStatus::Default)
                    })
                    .collect();
                let det: Vec<CellStatus> = (0..n)
                    .map(|i| {
                        if let Some(cur) = &current {
                            if cur.det_is_current && cur.level == entry.idx && cur.freq_idx == i {
                                return CellStatus::Current;
                            }
                        }
                        g.as_ref()
                            .and_then(|e| e.det_cell_status.get(&(entry.idx, i)).copied())
                            .unwrap_or(CellStatus::Default)
                    })
                    .collect();
                cal_status.push(cal);
                det_status.push(det);
                level_status.push(
                    g.as_ref()
                        .and_then(|e| e.per_level_status.get(&entry.idx).cloned()),
                );
                limits.push(
                    g.as_ref()
                        .and_then(|e| e.hard_limits.get(&entry.idx).copied()),
                );
            }
        }

        let mut delegate = PaTableDelegate {
            entries: &mut page.entries_edit,
            frequencies,
            checked: &mut page.checked,
            sweep_active,
            cal_status,
            det_status,
            level_status,
            limits,
            current,
            row_height: DATA_ROW_HEIGHT,
        };

        let widths = col_widths(n);
        let last_idx = widths.len() - 1;
        let columns: Vec<egui_table::Column> = widths
            .iter()
            .enumerate()
            .map(|(index, &w)| {
                let last = index == last_idx;

                let range = if last { w..=(w * 4.0) } else { w..=w };

                egui_table::Column::new(w).resizable(false).range(range)
            })
            .collect();
        let rows_height = visible_rows_height(page.table_rows_height, delegate.entries.len());
        let table_height = GROUP_ROW_HEIGHT
            + HEADER_ROW_HEIGHT
            + rows_height
            + horizontal_scroll_bar_height(ui)
            + 4.0;
        ui.allocate_ui(egui::vec2(ui.available_width(), table_height), |ui| {
            egui_table::Table::new()
                .id_salt("pa_table")
                .auto_size_mode(AutoSizeMode::Always)
                .num_rows(delegate.entries.len() as u64)
                .columns(columns)
                .num_sticky_cols(0)
                .headers([
                    egui_table::HeaderRow {
                        height: GROUP_ROW_HEIGHT,
                        groups: vec![0..3, 3..3 + n, 3 + n..3 + 2 * n, 3 + 2 * n..7 + 2 * n],
                    },
                    egui_table::HeaderRow::new(HEADER_ROW_HEIGHT),
                ])
                .show(ui, &mut delegate);
        });
        table_divider(ui, &mut page.table_rows_height, rows_height);
    }

    ui.horizontal(|ui| {
        if ui
            .add_enabled(vtx_ready, egui::Button::new("Refresh"))
            .on_disabled_hover_text(conn_status::VTX_NOT_READY_HINT)
            .clicked()
        {
            let _ = cmd_tx.send(Command::RefreshCalTable);
        }

        if ui
            .add_enabled(can_apply, egui::Button::new("Apply Layout"))
            .on_hover_text(
                "Sends any pending power-level-count/frequency change together \
                 with any pending per-level mW/Boost/RTC6705 edit. Changing the \
                 power levels/frequencies resets every level's calibration data \
                 on the VTX, but any cell whose mW/frequency pairing still \
                 exists afterward is carried over automatically.",
            )
            .clicked()
        {
            // old_freqs is what last_synced_pa_table's value/detector
            // arrays are positionally aligned to (the last-confirmed
            // layout) -- see build_level_overrides(). Used whether or not
            // the layout itself changed: an mW edit (even just two levels
            // swapping mW) must still relocate calibration data to
            // whichever level now carries that mW, same as a layout
            // change does.
            let old_freqs = page
                .last_synced_layout
                .as_ref()
                .map(|l| l.frequencies_mhz.clone())
                .unwrap_or_default();
            let level_overrides = build_level_overrides(
                &page.last_synced_pa_table,
                &old_freqs,
                &page.entries_edit,
                &sorted_freqs,
            );
            if layout_changed {
                // A layout change resets every level's calibration data on
                // the VTX (stale data from a different frequency set would
                // be actively wrong), so the worker reapplies these
                // overrides itself *after* that reset lands -- sending them
                // from here, ahead of the reset, would just have them
                // clobbered by it.
                let _ = cmd_tx.send(Command::SetPowerTableLayout {
                    power_level_count: page.power_level_count_edit,
                    frequencies_mhz: sorted_freqs.clone(),
                    level_overrides,
                });
            } else {
                // No reset in flight -- apply each override directly on
                // top of what the VTX currently holds for that level, and
                // only send levels that actually end up different.
                for ov in &level_overrides {
                    let Some(current) = page.last_synced_pa_table.iter().find(|e| e.idx == ov.idx)
                    else {
                        continue;
                    };
                    let merged = apply_level_override(ov, current);
                    if merged != *current {
                        let _ = cmd_tx.send(Command::SetLevelFields(merged));
                    }
                }
            }
        }

        // Three states, in priority order: a pending edit beats the VTX's
        // own dirty flag, which beats "all settled". No timeout anywhere
        // in this -- layout_dirty is polled (see worker.rs) until the
        // firmware itself reports the deferred EEPROM write has landed.
        if let Some(l) = &layout {
            let palette = theme::palette(ui);
            if has_pending_changes {
                ui.colored_label(palette.warning, "Layout changes pending");
            } else if l.layout_dirty {
                ui.colored_label(palette.warning, "EEPROM write in progress...");
            } else {
                ui.colored_label(palette.success, "Layout saved");
            }
        }
    });

    ui.separator();

    {
        let g = sweep.lock().unwrap();
        let overall = g.as_ref().map(|engine| engine.progress()).unwrap_or(0.0);
        ui.add(
            egui::ProgressBar::new(overall)
                .text("Overall")
                .show_percentage(),
        );
    }

    ui.separator();

    let (automatic_mode, manual_mode, manual_dac_mv, run_in_progress) = {
        let g = sweep.lock().unwrap();
        match g.as_ref() {
            Some(e) => (
                e.is_automatic_mode(),
                e.is_manual_mode(),
                e.manual_dac_mv,
                run_in_progress_reason(&e.state),
            ),
            None => (false, false, 0, None),
        }
    };
    let pa_boost_on = {
        let vtx = shared.vtx.lock().unwrap();
        vtx.status.as_ref().and_then(|v| v.boost_on)
    };
    // ntc_raw==0 means no NTC is fitted (an open/absent sensor reads 0, not
    // a plausible-but-wrong temperature) -- force "Use NTC" off and make it
    // non-interactive so warm-up falls back to MCU temperature. Anything
    // else (a real reading, or not heard from yet) leaves the user's
    // choice alone.
    let ntc_raw = {
        let vtx = shared.vtx.lock().unwrap();
        vtx.status.as_ref().and_then(|v| v.ntc_raw)
    };
    let ntc_present = ntc_raw != Some(0);
    if !ntc_present {
        page.use_ntc = false;
    }
    let any_checked = page.checked.values().any(|&v| v);
    let pa_table_loaded = !page.entries_edit.is_empty();
    let can_calibrate = {
        let (vtx_state, meter_state) = shared.port_states();
        conn_status::OverallState::from_ports(vtx_state, meter_state).is_ready()
    };
    let debug = {
        let g = sweep.lock().unwrap();
        g.as_ref().map(|e| e.debug_state())
    };
    let (scan_phase, drop_active, fine_bound_mv, fine_highest_avg_mw, detector) = match debug {
        Some(d) => (
            d.scan_phase,
            d.drop_detector_active,
            d.fine_bound_mv,
            d.fine_highest_avg_mw,
            d.detector,
        ),
        None => ("Inactive".to_string(), false, None, None, None),
    };

    const MAX_GROUP_HEIGHT: f32 = 400.0;
    let control_h_id = ui.id().with("cal_ctrl_content_h");
    let settings_h_id = ui.id().with("cal_settings_content_h");
    let debug_h_id = ui.id().with("cal_debug_content_h");
    let prev_control_h: f32 = ui.data(|d| d.get_temp(control_h_id)).unwrap_or(0.0);
    let prev_settings_h: f32 = ui.data(|d| d.get_temp(settings_h_id)).unwrap_or(0.0);
    let prev_debug_h: f32 = ui.data(|d| d.get_temp(debug_h_id)).unwrap_or(0.0);
    let target_h = prev_control_h
        .max(prev_settings_h)
        .max(prev_debug_h)
        .min(MAX_GROUP_HEIGHT);
    let mut new_heights = [0.0f32; 3];

    ui.columns(3, |columns| {
        columns[0].group(|ui| {
            let group_width = ui.available_width();
            ui.set_min_width(group_width);
            let top = ui.cursor().top();
            ui.strong("Controls");
            egui::ScrollArea::horizontal()
                .id_salt("control_scroll")
                .show(ui, |ui| {
                    egui::Grid::new("calibration_control_grid")
                        .num_columns(2)
                        .show(ui, |ui| {
                            grid_label(ui, "Calibration");
                            ui.horizontal(|ui| {
                                let automatic_enabled = !automatic_mode
                                    && can_calibrate
                                    && (manual_mode || any_checked);
                                let automatic_unavailable_reason = start_unavailable_reason(
                                    run_in_progress.filter(|_| automatic_mode),
                                    can_calibrate,
                                    manual_mode || any_checked,
                                    pa_table_loaded,
                                );
                                if ui
                                    .add_enabled(automatic_enabled, egui::Button::new("Automatic"))
                                    .on_disabled_hover_text(automatic_unavailable_reason)
                                    .clicked()
                                {
                                    if manual_mode {
                                        let mut levels: Vec<u8> = page
                                            .checked
                                            .iter()
                                            .filter(|&(_, &v)| v)
                                            .map(|(&k, _)| k)
                                            .collect();
                                        levels.sort_unstable();
                                        let _ = cmd_tx.send(Command::StartSweep {
                                            levels,
                                            tolerance_pct: page.tolerance_pct,
                                            warm_up_max_secs: page.warm_up_max_secs,
                                            use_ntc: page.use_ntc,
                                        });
                                    } else {
                                        page.show_confirm_dialog = true;
                                    }
                                }

                                let manual_enabled =
                                    !automatic_mode && !manual_mode && can_calibrate && any_checked;
                                let manual_unavailable_reason = start_unavailable_reason(
                                    run_in_progress,
                                    can_calibrate,
                                    any_checked,
                                    pa_table_loaded,
                                );
                                if ui
                                    .add_enabled(manual_enabled, egui::Button::new("Manual"))
                                    .on_disabled_hover_text(manual_unavailable_reason)
                                    .clicked()
                                {
                                    let mut levels: Vec<u8> = page
                                        .checked
                                        .iter()
                                        .filter(|&(_, &v)| v)
                                        .map(|(&k, _)| k)
                                        .collect();
                                    levels.sort_unstable();
                                    let _ = cmd_tx.send(Command::StartManual {
                                        levels,
                                        warm_up_max_secs: page.warm_up_max_secs,
                                        use_ntc: page.use_ntc,
                                    });
                                }

                                if ui
                                    .add_enabled(sweep_active, egui::Button::new("Stop"))
                                    .clicked()
                                {
                                    let _ = cmd_tx.send(Command::AbortSweep);
                                }
                                if ui
                                    .add_enabled(sweep_active, egui::Button::new("Skip >"))
                                    .clicked()
                                {
                                    page.pending_skip_count += 1;
                                    page.skip_debounce_until = Some(Instant::now() + SKIP_DEBOUNCE);
                                }
                                if ui
                                    .add_enabled(manual_mode, egui::Button::new("Save >"))
                                    .clicked()
                                {
                                    let _ = cmd_tx.send(Command::ManualNext);
                                }
                            });
                            ui.end_row();

                            if let Some(deadline) = page.skip_debounce_until {
                                let now = Instant::now();
                                if now >= deadline {
                                    let count = page.pending_skip_count;
                                    page.pending_skip_count = 0;
                                    page.skip_debounce_until = None;
                                    if count > 0 {
                                        let _ = cmd_tx.send(Command::SkipMultiple { count });
                                    }
                                } else {
                                    ui.ctx().request_repaint_after(deadline - now);
                                }
                            }

                            if any_checked && !can_calibrate {
                                grid_label(ui, "");
                                ui.label(
                                    egui::RichText::new(conn_status::NOT_READY_TO_CALIBRATE_HINT)
                                        .weak()
                                        .italics(),
                                );
                                ui.end_row();
                            }

                            let mut current_mv = manual_dac_mv;
                            grid_label(ui, "DAC mV (+/-1mV)");
                            // Widen the slider's rail to the group's width (minus the
                            // label column and room for its own value text) instead of
                            // the ~100px style default -- narrower rails make every
                            // drag jump by many mV per pixel.
                            let dac_slider_width =
                                (group_width - LEFT_COLUMN_MIN_WIDTH - DAC_SLIDER_RESERVED_WIDTH)
                                    .max(DAC_SLIDER_MIN_WIDTH);
                            let response = ui
                                .scope(|ui| {
                                    ui.spacing_mut().slider_width = dac_slider_width;
                                    ui.add_enabled(
                                        manual_mode,
                                        egui::Slider::new(&mut current_mv, DAC_MIN_MV..=DAC_MAX_MV)
                                            .clamping(SliderClamping::Never)
                                            .drag_value_speed(0.1)
                                            .step_by(1.0),
                                    )
                                })
                                .inner;
                            if response.changed() {
                                let _ = cmd_tx.send(Command::SetManualDac { mv: current_mv });
                            }
                            ui.end_row();

                            grid_label(ui, "PA");
                            let mut pa_on = pa_boost_on.unwrap_or(false);
                            if ui
                                .add_enabled(manual_mode, egui::Checkbox::new(&mut pa_on, ""))
                                .changed()
                            {
                                let _ = cmd_tx.send(Command::SetPaBoost { on: pa_on });
                            }
                            ui.end_row();
                        });
                    ui.separator();
                    egui::Grid::new("calibration_storage_grid")
                        .num_columns(2)
                        .show(ui, |ui| {
                            grid_label(ui, "");
                            if ui
                                .add_enabled(
                                    !sweep_active && vtx_ready,
                                    egui::Button::new("Send to VTX"),
                                )
                                .on_disabled_hover_text(vtx_action_unavailable_reason(vtx_ready))
                                .clicked()
                            {
                                let _ = cmd_tx.send(Command::SendCalTableToVtx);
                            }
                            ui.end_row();

                            grid_label(ui, "");
                            if ui
                                .add_enabled(
                                    !sweep_active && vtx_ready,
                                    egui::Button::new("Erase Calibration"),
                                )
                                .on_disabled_hover_text(vtx_action_unavailable_reason(vtx_ready))
                                .clicked()
                            {
                                page.show_erase_confirm_dialog = true;
                            }
                            ui.end_row();
                        });
                });
            let content_h = (ui.cursor().top() - top).min(MAX_GROUP_HEIGHT);
            new_heights[0] = content_h;
            let extra = (target_h - content_h).max(0.0).min(MAX_GROUP_HEIGHT);
            if extra > 0.0 {
                ui.add_space(extra);
            }
        });

        columns[1].group(|ui| {
            ui.set_min_width(ui.available_width());
            let top = ui.cursor().top();
            ui.strong("Settings");
            egui::ScrollArea::horizontal()
                .id_salt("settings_scroll")
                .show(ui, |ui| {
                    egui::Grid::new("calibration_settings_grid")
                        .num_columns(2)
                        .show(ui, |ui| {
                            grid_label(ui, "Scan detector tolerance");
                            ui.add_enabled(
                                !sweep_active,
                                egui::DragValue::new(&mut page.tolerance_pct)
                                    .range(0.1..=50.0)
                                    .suffix("%")
                                    .speed(0.1),
                            );
                            ui.end_row();

                            grid_label(ui, "Warm-up timeout");
                            let mut warm_up_max_secs = page.warm_up_max_secs;
                            if ui
                                .add_enabled(
                                    !sweep_active,
                                    egui::Slider::new(
                                        &mut warm_up_max_secs,
                                        calibration_engine::WARM_UP_MAX_DURATION_MIN_SECS
                                            ..=calibration_engine::WARM_UP_MAX_DURATION_MAX_SECS,
                                    )
                                    .suffix("s"),
                                )
                                .changed()
                            {
                                page.warm_up_max_secs = warm_up_max_secs;
                                let mut settings = AppSettings::load();
                                settings.warm_up_max_secs = warm_up_max_secs;
                                let _ = settings.save();
                            }
                            ui.end_row();

                            grid_label(ui, "Use NTC");
                            ui.add_enabled(
                                ntc_present && !sweep_active,
                                egui::Checkbox::new(&mut page.use_ntc, ""),
                            )
                            .on_hover_text(
                                "Soak on the PA's NTC temperature during warm-up. Disabled \
                                     automatically (and falls back to MCU temperature) when no \
                                     NTC is fitted.",
                            );
                            ui.end_row();
                        });
                });
            let content_h = (ui.cursor().top() - top).min(MAX_GROUP_HEIGHT);
            new_heights[1] = content_h;
            let extra = (target_h - content_h).max(0.0).min(MAX_GROUP_HEIGHT);
            if extra > 0.0 {
                ui.add_space(extra);
            }
        });

        columns[2].group(|ui| {
            ui.set_min_width(ui.available_width());
            let top = ui.cursor().top();
            ui.strong("Debug");
            egui::ScrollArea::horizontal()
                .id_salt("debug_scroll")
                .show(ui, |ui| {
                    egui::Grid::new("calibration_debug_grid")
                        .num_columns(2)
                        .show(ui, |ui| {
                            grid_label(ui, "Scan Phase");
                            ui.label(scan_phase);
                            ui.end_row();

                            grid_label(ui, "Drop detector");
                            ui.label(if drop_active { "Active" } else { "Inactive" });
                            ui.end_row();

                            grid_label(ui, "fine_bound_mv");
                            ui.label(match fine_bound_mv {
                                Some(v) => v.to_string(),
                                None => "None".to_string(),
                            });
                            ui.end_row();

                            grid_label(ui, "fine_highest_average");
                            ui.label(match fine_highest_avg_mw {
                                Some(v) => format!("{v:.4}mW"),
                                None => "None".to_string(),
                            });
                            ui.end_row();

                            grid_label(ui, "Detector phase");
                            ui.label(detector.as_ref().map(|d| d.phase).unwrap_or("None"));
                            ui.end_row();

                            grid_label(ui, "Detector below");
                            ui.label(match detector.as_ref().and_then(|d| d.below) {
                                Some((mw, det_mv)) => format!("{mw:.4}mW / det={det_mv}"),
                                None => "None".to_string(),
                            });
                            ui.end_row();

                            grid_label(ui, "Detector above");
                            ui.label(match detector.as_ref().and_then(|d| d.above) {
                                Some((mw, det_mv)) => format!("{mw:.4}mW / det={det_mv}"),
                                None => "None".to_string(),
                            });
                            ui.end_row();

                            grid_label(ui, "Pinned counter");
                            ui.label(match &detector {
                                Some(d) => d.pinned_count.to_string(),
                                None => "None".to_string(),
                            });
                            ui.end_row();
                        });
                });
            let content_h = (ui.cursor().top() - top).min(MAX_GROUP_HEIGHT);
            new_heights[2] = content_h;
            let extra = (target_h - content_h).max(0.0).min(MAX_GROUP_HEIGHT);
            if extra > 0.0 {
                ui.add_space(extra);
            }
        });
    });

    let new_target_h = new_heights
        .iter()
        .cloned()
        .fold(0.0f32, f32::max)
        .min(MAX_GROUP_HEIGHT);
    ui.data_mut(|d| {
        d.insert_temp(control_h_id, new_heights[0]);
        d.insert_temp(settings_h_id, new_heights[1]);
        d.insert_temp(debug_h_id, new_heights[2]);
    });
    if (new_target_h - target_h).abs() > 0.5 {
        ui.ctx().request_repaint();
    }

    if page.show_confirm_dialog {
        let mut open = true;
        let mut confirmed = false;
        egui::Window::new("Confirm Recalibration")
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .open(&mut open)
            .show(ui.ctx(), |ui| {
                ui.label(
                    "Recalibrate the checked power levels? This drives real RF output on the VTX.",
                );
                ui.horizontal(|ui| {
                    if ui.button("Yes").clicked() {
                        confirmed = true;
                    }
                    if ui.button("No").clicked() {
                        page.show_confirm_dialog = false;
                    }
                });
            });
        if !open {
            page.show_confirm_dialog = false;
        }
        if confirmed {
            page.show_confirm_dialog = false;
            let mut levels: Vec<u8> = page
                .checked
                .iter()
                .filter(|&(_, &v)| v)
                .map(|(&k, _)| k)
                .collect();
            levels.sort_unstable();
            let _ = cmd_tx.send(Command::StartSweep {
                levels,
                tolerance_pct: page.tolerance_pct,
                warm_up_max_secs: page.warm_up_max_secs,
                use_ntc: page.use_ntc,
            });
        }
    }

    if page.show_erase_confirm_dialog {
        let mut open = true;
        let mut confirmed = false;
        egui::Window::new("Confirm Erase Calibration")
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .open(&mut open)
            .show(ui.ctx(), |ui| {
                ui.label(
                    "Reset EVERY level's calibration on the VTX back to its factory defaults?",
                );
                ui.label("This writes to EEPROM immediately and cannot be undone.");
                ui.horizontal(|ui| {
                    if ui.button("Yes, erase").clicked() {
                        confirmed = true;
                    }
                    if ui.button("Cancel").clicked() {
                        page.show_erase_confirm_dialog = false;
                    }
                });
            });
        if !open {
            page.show_erase_confirm_dialog = false;
        }
        if confirmed {
            page.show_erase_confirm_dialog = false;
            let _ = cmd_tx.send(Command::EraseCalibration);
        }
    }
}

fn run_in_progress_reason(state: &calibration_engine::EngineState) -> Option<&'static str> {
    use calibration_engine::EngineState;
    match state {
        EngineState::Idle => None,
        EngineState::Automatic(_) => Some("An automatic calibration run is in progress."),
        EngineState::Manual => Some("A manual calibration run is in progress."),
        EngineState::AwaitingFreqConfirm { .. } => {
            Some("The calibration run is waiting for the power meter frequency to be confirmed.")
        }
        EngineState::ConnectionLost { .. } => {
            Some("The calibration run is paused until both devices are Ready again.")
        }
    }
}

fn start_unavailable_reason(
    blocking_run: Option<&'static str>,
    can_calibrate: bool,
    has_levels_to_calibrate: bool,
    pa_table_loaded: bool,
) -> &'static str {
    if let Some(reason) = blocking_run {
        reason
    } else if !can_calibrate {
        conn_status::NOT_READY_TO_CALIBRATE_HINT
    } else if !pa_table_loaded {
        "The PA calibration table hasn't been read from the VTX yet -- Refresh it first."
    } else if !has_levels_to_calibrate {
        "Tick at least one power level to calibrate."
    } else {
        "Not available right now."
    }
}

fn vtx_action_unavailable_reason(vtx_ready: bool) -> &'static str {
    if vtx_ready {
        "Not available during a calibration run."
    } else {
        conn_status::VTX_NOT_READY_HINT
    }
}
