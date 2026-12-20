//! Configuración Global Persistente de **Apex DentalCraft** (`settings.json`).
//!
//! Se guarda automáticamente dentro de la carpeta raíz activa (`C:\LabCAD\` en modo local
//! o junto al ejecutable en modo Portable USB), permitiendo personalizar grosores de margen,
//! bisel de cementado por defecto, transparencias de Etapa 4, sensibilidad de cámara y visor STL.

use crate::core::i18n::AppLanguage;
use crate::render::camera::CameraNavPreset;
use crate::theme::AppTheme;
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::{Path, PathBuf};

fn default_mandible_color() -> [f32; 3] {
    [0.94, 0.89, 0.81]
}
fn default_maxilla_color() -> [f32; 3] {
    [0.85, 0.80, 0.89]
}
fn default_bite_color() -> [f32; 3] {
    [0.78, 0.49, 1.0]
}
fn default_custom_restoration_color() -> [f32; 3] {
    [0.96, 0.94, 0.87]
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct AppSettings {
    // --- Language & Appearance ---
    #[serde(default)]
    pub language: AppLanguage,
    #[serde(default)]
    pub theme: AppTheme,
    #[serde(default)]
    pub show_viewport_grid: bool,
    pub viewport_grid_opacity: f32,

    // --- Línea de Margen (Etapa 3 y 4) ---
    pub margin_line_radius_mm: f32,
    pub margin_node_radius_mm: f32,
    pub margin_magnetic_snap_default: bool,
    pub margin_live_red_validation: bool,

    // --- Cementado y Bisel Marginal por Defecto ---
    pub default_margin_bevel_mm: f32,
    pub default_margin_bevel_angle_deg: f32,
    pub default_auto_adapt_antagonist: bool,

    // --- Transparencias Iniciales en Etapa 4 ---
    pub stage4_restoration_opacity: f32,
    pub stage4_model_opacity: f32,
    pub stage4_show_antagonist: bool,
    pub stage4_show_cement: bool,
    pub stage4_cement_opacity: f32,
    pub stage4_show_min_thickness: bool,
    pub stage4_min_thickness_opacity: f32,

    // --- Cámara 3D Libre 360° ---
    pub camera_rotate_sensitivity: f32,
    pub camera_zoom_sensitivity: f32,
    pub camera_invert_zoom: bool,
    #[serde(default)]
    pub camera_nav_preset: CameraNavPreset,

    // --- Colores Personalizados de Modelos y Restauraciones ---
    #[serde(default = "default_mandible_color")]
    pub model_color_mandible: [f32; 3],
    #[serde(default = "default_maxilla_color")]
    pub model_color_maxilla: [f32; 3],
    #[serde(default = "default_bite_color")]
    pub model_color_bite: [f32; 3],
    #[serde(default = "default_custom_restoration_color")]
    pub custom_restoration_color: [f32; 3],

    // --- Visor STL Propio ---
    pub viewer_min_thickness_warn_mm: f32,

    // --- Guardado y Exportación de Escena (.apexscene) ---
    #[serde(default = "default_true")]
    pub save_scene_enabled: bool,

    // --- Aceleración por Hardware y Cómputo Multi-núcleo ---
    #[serde(default = "default_true")]
    pub hardware_acceleration_enabled: bool,

    // --- Tableta Gráfica y Sensibilidad de Presión ---
    #[serde(default = "default_true")]
    pub tablet_enabled: bool,
    #[serde(default = "default_true")]
    pub tablet_pressure_strength: bool,
    #[serde(default)]
    pub tablet_pressure_radius: bool,
    #[serde(default = "default_one_f32")]
    pub tablet_pressure_curve: f32,
    #[serde(default = "default_true")]
    pub tablet_pen_alt_navigation: bool,
}

fn default_true() -> bool {
    true
}

fn default_one_f32() -> f32 {
    1.0
}

impl Default for AppSettings {
    fn default() -> Self {
        Self {
            language: AppLanguage::En,
            theme: AppTheme::Dark,
            show_viewport_grid: false,
            viewport_grid_opacity: crate::theme::DEFAULT_VIEWPORT_GRID_OPACITY,
            margin_line_radius_mm: 0.032,
            margin_node_radius_mm: 0.095,
            margin_magnetic_snap_default: true,
            margin_live_red_validation: true,
            default_margin_bevel_mm: 0.02,
            default_margin_bevel_angle_deg: 28.0,
            default_auto_adapt_antagonist: true,
            stage4_restoration_opacity: 1.00,
            stage4_model_opacity: 0.80,
            stage4_show_antagonist: false,
            stage4_show_cement: true,
            stage4_cement_opacity: 0.55,
            stage4_show_min_thickness: true,
            stage4_min_thickness_opacity: 0.45,
            camera_rotate_sensitivity: 1.00,
            camera_zoom_sensitivity: 1.00,
            camera_invert_zoom: false,
            camera_nav_preset: CameraNavPreset::Apexcraft,
            model_color_mandible: default_mandible_color(),
            model_color_maxilla: default_maxilla_color(),
            model_color_bite: default_bite_color(),
            custom_restoration_color: default_custom_restoration_color(),
            viewer_min_thickness_warn_mm: 0.60,
            save_scene_enabled: true,
            hardware_acceleration_enabled: true,
            tablet_enabled: true,
            tablet_pressure_strength: true,
            tablet_pressure_radius: false,
            tablet_pressure_curve: 1.20,
            tablet_pen_alt_navigation: true,
        }
    }
}

impl AppSettings {
    pub fn settings_path(root_dir: &Path) -> PathBuf {
        root_dir.join("settings.json")
    }

    pub fn load_from_root(root_dir: &Path) -> Self {
        let p = Self::settings_path(root_dir);
        if let Ok(text) = fs::read_to_string(&p) {
            if let Ok(mut parsed) = serde_json::from_str::<Self>(&text) {
                parsed.clamp_all();
                return parsed;
            }
        }
        Self::default()
    }

    pub fn save_to_root(&self, root_dir: &Path) -> Result<(), String> {
        let p = Self::settings_path(root_dir);
        if let Some(parent) = p.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let mut clean = self.clone();
        clean.clamp_all();
        let json = serde_json::to_string_pretty(&clean).map_err(|e| e.to_string())?;
        fs::write(&p, json).map_err(|e| format!("No se pudo guardar {:?}: {}", p, e))
    }

    pub fn clamp_all(&mut self) {
        self.viewport_grid_opacity = self.viewport_grid_opacity.clamp(0.05, 0.35);
        self.margin_line_radius_mm = self.margin_line_radius_mm.clamp(0.015, 0.120);
        self.margin_node_radius_mm = self.margin_node_radius_mm.clamp(0.050, 0.220);
        self.default_margin_bevel_mm = self.default_margin_bevel_mm.clamp(0.00, 0.25);
        self.default_margin_bevel_angle_deg = self.default_margin_bevel_angle_deg.clamp(25.0, 70.0);
        self.stage4_restoration_opacity = self.stage4_restoration_opacity.clamp(0.10, 1.00);
        self.stage4_model_opacity = self.stage4_model_opacity.clamp(0.10, 1.00);
        self.stage4_cement_opacity = self.stage4_cement_opacity.clamp(0.05, 1.00);
        self.stage4_min_thickness_opacity = self.stage4_min_thickness_opacity.clamp(0.05, 1.00);
        self.camera_rotate_sensitivity = self.camera_rotate_sensitivity.clamp(0.40, 2.20);
        self.camera_zoom_sensitivity = self.camera_zoom_sensitivity.clamp(0.40, 2.20);
        self.viewer_min_thickness_warn_mm = self.viewer_min_thickness_warn_mm.clamp(0.25, 1.50);
        self.tablet_pressure_curve = self.tablet_pressure_curve.clamp(0.40, 2.20);
    }
}
