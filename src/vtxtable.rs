use crate::msp::{VtxBand, VtxPowerLevel};
use anyhow::Result;
use serde::{Deserialize, Serialize};
use std::path::Path;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VtxTableConfig {
    pub channels: u8,
    pub bands: Vec<VtxBand>,
    pub power_levels: Vec<VtxPowerLevel>,
}

impl Default for VtxTableConfig {
    fn default() -> Self {
        Self {
            channels: 8,
            bands: Vec::new(),
            power_levels: Vec::new(),
        }
    }
}

impl VtxTableConfig {
    pub fn save_to_file(&self, path: &Path) -> Result<()> {
        let json = serde_json::to_string_pretty(self)?;
        std::fs::write(path, json)?;
        Ok(())
    }

    pub fn load_from_file(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)?;
        Ok(serde_json::from_str(&text)?)
    }

    pub fn parse_betaflight_cli(text: &str) -> Result<Self> {
        let mut cfg = VtxTableConfig::default();
        let mut power_values: Vec<u16> = Vec::new();
        let mut power_labels: Vec<String> = Vec::new();

        for line in text.lines() {
            let line = line.trim();
            let parts: Vec<&str> = line.split_whitespace().collect();
            if parts.len() < 2 || parts[0] != "vtxtable" {
                continue;
            }

            match parts[1] {
                "channels" => {
                    if let Some(n) = parts.get(2).and_then(|s| s.parse::<u8>().ok()) {
                        cfg.channels = n;
                    }
                }
                "band" => {
                    if parts.len() < 6 {
                        continue;
                    }
                    let index: u8 = parts[2].parse().unwrap_or(0);
                    let name = parts[3].to_string();
                    let letter = parts[4].chars().next().unwrap_or('?');
                    let is_factory = parts[5].eq_ignore_ascii_case("FACTORY");
                    let freq_strs = &parts[6..];
                    let mut freqs_mhz = [0u16; 8];
                    for (i, f) in freq_strs.iter().take(8).enumerate() {
                        freqs_mhz[i] = f.parse().unwrap_or(0);
                    }
                    let channel_count = freq_strs.len().min(8) as u8;
                    cfg.bands.push(VtxBand {
                        index,
                        name,
                        letter,
                        is_factory,
                        channel_count,
                        freqs_mhz,
                    });
                }
                "powervalues" => {
                    power_values = parts[2..].iter().filter_map(|s| s.parse().ok()).collect();
                }
                "powerlabels" => {
                    power_labels = parts[2..].iter().map(|s| s.to_string()).collect();
                }
                _ => {}
            }
        }

        cfg.bands.sort_by_key(|b| b.index);

        cfg.power_levels = power_values
            .iter()
            .enumerate()
            .map(|(i, &value)| VtxPowerLevel {
                index: i as u8 + 1,
                m_w: value,
                label: power_labels
                    .get(i)
                    .cloned()
                    .unwrap_or_else(|| value.to_string()),
            })
            .collect();

        if cfg.bands.is_empty() && cfg.power_levels.is_empty() {
            anyhow::bail!(
                "no 'vtxtable band'/'vtxtable powervalues' lines found in the pasted text"
            );
        }

        Ok(cfg)
    }

    /// The commands, in the order Betaflight needs them: a band or power values are rejected
    /// unless the band count, channel count or power level count set earlier allows them.
    pub fn to_betaflight_cli(&self) -> String {
        let channels = self.channels as usize;
        let mut lines = vec![
            format!("vtxtable bands {}", self.bands.len()),
            format!("vtxtable channels {channels}"),
        ];
        for band in &self.bands {
            let frequencies: Vec<String> = band
                .freqs_mhz
                .iter()
                .take(channels)
                .map(|freq| freq.to_string())
                .collect();
            lines.push(format!(
                "vtxtable band {} {} {} {} {}",
                band.index,
                betaflight_cli_token(&band.name),
                band.letter,
                if band.is_factory { "FACTORY" } else { "CUSTOM" },
                frequencies.join(" "),
            ));
        }
        let values: Vec<String> = self
            .power_levels
            .iter()
            .map(|level| level.m_w.to_string())
            .collect();
        let labels: Vec<String> = self
            .power_levels
            .iter()
            .map(|level| betaflight_cli_token(&level.label))
            .collect();
        lines.push(format!("vtxtable powerlevels {}", self.power_levels.len()));
        lines.push(format!("vtxtable powervalues {}", values.join(" ")));
        lines.push(format!("vtxtable powerlabels {}", labels.join(" ")));
        lines.push("save".to_string());
        lines.join("\n")
    }
}

/// Betaflight splits CLI arguments on spaces, so a space inside a name, or an empty name, would
/// shift every argument after it.
fn betaflight_cli_token(text: &str) -> String {
    let token: String = text.split_whitespace().collect::<Vec<_>>().join("_");
    if token.is_empty() {
        "-".to_string()
    } else {
        token
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct VtxSelectionState {
    pub selected_band: u8,
    pub selected_channel: u8,
    pub selected_power: u8,
    pub selected_freq_mhz: u16,
    pub pitmode: bool,
}

impl Default for VtxSelectionState {
    fn default() -> Self {
        Self {
            selected_band: 1,
            selected_channel: 1,
            selected_power: 1,
            selected_freq_mhz: 5800,
            pitmode: false,
        }
    }
}

impl VtxSelectionState {
    pub fn frequency_mhz(&self, table: &VtxTableConfig) -> u16 {
        if self.selected_band == 0 {
            return self.selected_freq_mhz;
        }
        table
            .bands
            .iter()
            .find(|b| b.index == self.selected_band)
            .and_then(|b| {
                b.freqs_mhz
                    .get((self.selected_channel as usize).saturating_sub(1))
            })
            .copied()
            .unwrap_or(self.selected_freq_mhz)
    }

    pub fn encode_vtx_config_response(
        &self,
        table: &VtxTableConfig,
        support: FcVtxTableSupport,
    ) -> Vec<u8> {
        let freq = self.frequency_mhz(table);
        let mut p = vec![0u8; 15];
        p[0] = 5;
        p[1] = self.selected_band;
        p[2] = self.selected_channel;
        p[3] = self.selected_power;
        p[4] = self.pitmode as u8;
        p[5] = (freq & 0xff) as u8;
        p[6] = (freq >> 8) as u8;
        p[7] = 1;
        p[8] = 0;
        p[9] = 0;
        p[10] = 0;
        if support == FcVtxTableSupport::Supported {
            p[11] = 1;
            p[12] = table.bands.len() as u8;
            p[13] = table.channels;
            p[14] = table.power_levels.len() as u8;
        }
        p
    }
}

/// Whether the tool, acting as the FC, tells the VTX it has a VTX table. Betaflight always does;
/// ArduPilot never does, and reports zero bands, channels and power levels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FcVtxTableSupport {
    Supported,
    Unsupported,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn table_with_one_band_and_two_levels() -> VtxTableConfig {
        VtxTableConfig {
            channels: 8,
            bands: vec![VtxBand {
                index: 1,
                name: "BOSCAM A".to_string(),
                letter: 'A',
                is_factory: true,
                channel_count: 8,
                freqs_mhz: [5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725],
            }],
            power_levels: vec![
                VtxPowerLevel {
                    index: 1,
                    m_w: 25,
                    label: "25".to_string(),
                },
                VtxPowerLevel {
                    index: 2,
                    m_w: 100,
                    label: "100".to_string(),
                },
            ],
        }
    }

    fn selection_a2_power_2() -> VtxSelectionState {
        VtxSelectionState {
            selected_band: 1,
            selected_channel: 2,
            selected_power: 2,
            selected_freq_mhz: 0,
            pitmode: false,
        }
    }

    #[test]
    fn ardupilot_table_loads_with_ardupilots_band_order_and_msp_power_levels() {
        let table = VtxTableConfig::load_from_file(Path::new(
            "assets/vtx_tables/ardupilot 20261023-1013.json",
        ))
        .unwrap();
        let letters: String = table.bands.iter().map(|b| b.letter).collect();
        assert_eq!(letters, "ABEFRL");
        assert_eq!(table.bands[4].freqs_mhz[7], 5917);
        let power_mw: Vec<u16> = table.power_levels.iter().map(|p| p.m_w).collect();
        assert_eq!(power_mw, [25, 100, 400, 800]);
    }

    #[test]
    fn betaflight_cli_export_lists_commands_in_the_order_betaflight_accepts_them() {
        let mut table = table_with_one_band_and_two_levels();
        table.channels = 4;
        table.power_levels[1].label = String::new();
        assert_eq!(
            table.to_betaflight_cli(),
            "vtxtable bands 1\n\
             vtxtable channels 4\n\
             vtxtable band 1 BOSCAM_A A FACTORY 5865 5845 5825 5805\n\
             vtxtable powerlevels 2\n\
             vtxtable powervalues 25 100\n\
             vtxtable powerlabels 25 -\n\
             save"
        );
    }

    #[test]
    fn betaflight_cli_export_imports_back_to_the_same_table() {
        let table = VtxTableConfig::load_from_file(Path::new(
            "assets/vtx_tables/ardupilot 20261023-1013.json",
        ))
        .unwrap();
        let imported = VtxTableConfig::parse_betaflight_cli(&table.to_betaflight_cli()).unwrap();
        assert_eq!(
            serde_json::to_value(&imported).unwrap(),
            serde_json::to_value(&table).unwrap()
        );
    }

    #[test]
    fn supported_table_reports_table_and_counts() {
        let payload = selection_a2_power_2().encode_vtx_config_response(
            &table_with_one_band_and_two_levels(),
            FcVtxTableSupport::Supported,
        );
        assert_eq!(payload[11..15], [1, 1, 8, 2]);
    }

    #[test]
    fn unsupported_table_reports_no_table_but_keeps_band_channel_frequency_and_power() {
        let payload = selection_a2_power_2().encode_vtx_config_response(
            &table_with_one_band_and_two_levels(),
            FcVtxTableSupport::Unsupported,
        );
        assert_eq!(payload[1..4], [1, 2, 2]);
        assert_eq!(u16::from_le_bytes([payload[5], payload[6]]), 5845);
        assert_eq!(payload[11..15], [0, 0, 0, 0]);
    }
}
