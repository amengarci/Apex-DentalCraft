//! Módulo 4 (UI + Estudio CAD 3D Nativo): Transformación Individual, Morphing 3D,
//! Esculpido sin Conflictos, Conectores de Puente, Transparencias Individuales y Smart Tools.

use crate::core::case_manager::{
    contralateral_fdi, BridgeConnectorConfig, CaseManager, DentalCase, DesignParameters,
    APEX_MATERIAL_PRESETS,
};
use crate::core::i18n::{self, tr};
use crate::core::library_manager::ToothLibraryManager;
use crate::geometry::connector::{
    build_connector_mesh, build_connector_waist_ring_3d, compute_connector_frame_with_colliders,
    compute_cross_section_area_mm2, compute_profile_dimensions_mm, control_node_positions_3d,
    ensure_pontic_closed, extract_margin_seam_points, ConnectorFrame,
};
use crate::geometry::crown::{CrownDesigner, DieInterfaceAudit};
use crate::geometry::gizmo::{PlacementOverlay, TransformSubmode};
use crate::geometry::margin::{build_closed_cylinder_mesh, build_tube_mesh, build_uv_sphere};
use crate::geometry::mesh::{build_orthonormal_basis, MeshCollider, TriMeshData};
use crate::geometry::sculpt::{
    CrownSculptor, MorphSession, SculptMode, SculptStrokeCache, TransformSession,
};
use crate::geometry::smart_tools::SmartToolsEngine;
use crate::render::camera::OrbitCamera;
use crate::render::gl_renderer::{
    make_viewport_paint_callback, ColorMapKind, GlViewportRenderer, RenderLayerSpec,
};
use crate::theme;
use egui::{Align2, Area, Color32, CornerRadius, Frame, Margin, Order, Pos2, RichText, Sense, Stroke};
use glam::{Mat3, Quat, Vec2, Vec3, Vec4};
use std::collections::BTreeMap;
use std::f32::consts::PI;
use std::sync::{Arc, Mutex};

pub enum DesignAction {
    None,
    ProceedToExport,
    ReturnToMargin,
    StatusMessage(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DesignToolMode {
    Transform, // Transformación Individual estilo 3Shape
    Morph,     // Morphing 3D interactivo estilo 3Shape
    Add,       // Aumentar cera sin conflictos
    Remove,    // Quitar / Tallar material
    Smooth,    // Suavizar topológico Taubin
    Connector, // Edición de Conectores de Puente
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrownColorMode {
    Ceramic,       // Acabado Cerámico / Zirconia
    DiagnosticWax, // Cera Diagnóstica
    Custom,        // Color Personalizado (Menú Color)
}

impl CrownColorMode {
    pub fn label(self) -> &'static str {
        match self {
            Self::Ceramic => tr(
                "Acabado Cerámico / Zirconia",
                "Ceramic / Zirconia Finish",
                "Acabamento Cerâmico / Zircônia",
            ),
            Self::DiagnosticWax => tr(
                "🕯 Cera Diagnóstica",
                "🕯 Diagnostic Wax",
                "🕯 Cera Diagnóstica",
            ),
            Self::Custom => tr(
                "🎨 Personalizado",
                "🎨 Custom",
                "🎨 Personalizado",
            ),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClinicalAnalysisMode {
    None,
    Proximity,
    Thickness,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AnalysisScope {
    ActiveUnit,
    AllRestorations,
}

/// Dibuja los controles unificados de la ventana flotante **Análisis Clínico**
/// (`theme::show_cad_window` de 276.0 px) compartidos entre Módulo 4 y Módulo 5.
/// Retorna `(mode_changed, scope_changed, range_changed)`.
pub fn draw_clinical_analysis_controls(
    ui: &mut egui::Ui,
    mode: &mut ClinicalAnalysisMode,
    scope: &mut AnalysisScope,
    proximity_range_mm: &mut f32,
    has_antagonist: bool,
    single_scope_label: &str,
    aesthetic_name: &str,
) -> (bool, bool, bool) {
    let mut mode_changed = false;
    let mut scope_changed = false;
    let mut range_changed = false;

    let sel_text_col = |active: bool| -> Color32 {
        if active && theme::is_light() {
            Color32::WHITE
        } else {
            theme::text_primary()
        }
    };

    // 1. Toggles de un clic para activar/desactivar Mapas Clínicos
    ui.horizontal_wrapped(|ui| {
        let is_prox = *mode == ClinicalAnalysisMode::Proximity;
        if ui
            .selectable_label(
                is_prox,
                RichText::new(tr(
                    "🗺 Proximidad Oclusal",
                    "🗺 Occlusal Proximity",
                    "🗺 Proximidade Oclusal",
                ))
                .strong()
                .size(10.2)
                .color(sel_text_col(is_prox)),
            )
            .clicked()
        {
            *mode = if is_prox {
                ClinicalAnalysisMode::None
            } else {
                ClinicalAnalysisMode::Proximity
            };
            mode_changed = true;
        }

        let is_th = *mode == ClinicalAnalysisMode::Thickness;
        if ui
            .selectable_label(
                is_th,
                RichText::new(tr(
                    "📏 Mapa de Grosores",
                    "📏 Thickness Map",
                    "📏 Mapa de Espessura",
                ))
                .strong()
                .size(10.2)
                .color(sel_text_col(is_th)),
            )
            .clicked()
        {
            *mode = if is_th {
                ClinicalAnalysisMode::None
            } else {
                ClinicalAnalysisMode::Thickness
            };
            mode_changed = true;
        }

        if *mode != ClinicalAnalysisMode::None
            && ui
                .small_button(tr("✖ Apagar", "✖ Off", "✖ Desligar"))
                .clicked()
        {
            *mode = ClinicalAnalysisMode::None;
            mode_changed = true;
        }
    });

    // 2. Selector de Alcance: Solo pieza activa vs. Todas las restauraciones
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(tr("Alcance:", "Scope:", "Alcance:"))
                .size(10.0)
                .strong()
                .color(theme::text_muted()),
        );
        let single_on = *scope == AnalysisScope::ActiveUnit;
        if ui
            .selectable_label(
                single_on,
                RichText::new(single_scope_label)
                    .size(9.8)
                    .color(sel_text_col(single_on)),
            )
            .clicked()
            && !single_on
        {
            *scope = AnalysisScope::ActiveUnit;
            scope_changed = true;
        }
        let all_on = *scope == AnalysisScope::AllRestorations;
        if ui
            .selectable_label(
                all_on,
                RichText::new(tr(
                    "Todas las restauraciones",
                    "All restorations",
                    "Todas as restaurações",
                ))
                .size(9.8)
                .color(sel_text_col(all_on)),
            )
            .clicked()
            && !all_on
        {
            *scope = AnalysisScope::AllRestorations;
            scope_changed = true;
        }
    });

    // 3. Controles específicos y leyenda según el mapa activo
    match *mode {
        ClinicalAnalysisMode::None => {
            ui.label(
                RichText::new(format!(
                    "{}: {}",
                    tr("Aspecto activo", "Active finish", "Acabamento ativo"),
                    aesthetic_name
                ))
                .size(9.6)
                .color(theme::text_muted()),
            );
        }
        ClinicalAnalysisMode::Proximity => {
            ui.add_space(2.0);
            ui.horizontal(|ui| {
                ui.spacing_mut().slider_width = 86.0;
                ui.label(
                    RichText::new(tr("Rango:", "Range:", "Faixa:"))
                        .size(10.0)
                        .strong(),
                );
                if ui
                    .add(egui::Slider::new(proximity_range_mm, 0.20..=2.00).step_by(0.05).show_value(false))
                    .changed()
                {
                    range_changed = true;
                }
                ui.label(
                    RichText::new(format!("{:.2} mm", *proximity_range_mm))
                        .strong()
                        .size(10.0)
                        .color(theme::accent_cyan()),
                );
            });

            // Barra de gradiente de proximidad clínica
            let (bar_rect, _) =
                ui.allocate_exact_size(egui::vec2(ui.available_width(), 9.0), Sense::hover());
            let stops = [
                Color32::from_rgb(0xEB, 0x14, 0x1F),
                Color32::from_rgb(0xFA, 0x8A, 0x14),
                Color32::from_rgb(0xFA, 0xE5, 0x2E),
                Color32::from_rgb(0x2E, 0xD6, 0x70),
                Color32::from_rgb(0x24, 0xA3, 0xF2),
                Color32::from_rgb(0x24, 0x3D, 0xAD),
            ];
            let segs = stops.len() - 1;
            let seg_w = bar_rect.width() / segs as f32;
            let p = ui.painter();
            for s in 0..segs {
                let r = egui::Rect::from_min_max(
                    Pos2::new(bar_rect.left() + seg_w * s as f32, bar_rect.top()),
                    Pos2::new(bar_rect.left() + seg_w * (s + 1) as f32, bar_rect.bottom()),
                );
                p.rect_filled(r, CornerRadius::same(1), stops[s]);
            }
            p.rect_stroke(
                bar_rect,
                CornerRadius::same(2),
                Stroke::new(0.8_f32, theme::border_plum()),
                egui::StrokeKind::Inside,
            );
            ui.horizontal(|ui| {
                ui.label(RichText::new("≤0 mm (Contacto)").size(8.8).color(Color32::from_rgb(0xFB, 0x71, 0x85)));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(RichText::new(format!("> {:.2} mm", *proximity_range_mm)).size(8.8).color(theme::text_muted()));
                });
            });
            if !has_antagonist {
                ui.label(
                    RichText::new(tr(
                        "⚠ Importa un antagonista para medir proximidad real.",
                        "⚠ Import an opposing arch scan to measure proximity.",
                        "⚠ Importe um antagonista para medir proximidade.",
                    ))
                    .size(9.3)
                    .color(theme::accent_amber()),
                );
            }
        }
        ClinicalAnalysisMode::Thickness => {
            ui.add_space(2.0);
            let (bar_rect, _) =
                ui.allocate_exact_size(egui::vec2(ui.available_width(), 9.0), Sense::hover());
            let stops = [
                Color32::from_rgb(0x45, 0x03, 0x54),
                Color32::from_rgb(0x3B, 0x52, 0x8C),
                Color32::from_rgb(0x21, 0x91, 0x8C),
                Color32::from_rgb(0x5E, 0xC9, 0x61),
                Color32::from_rgb(0xFD, 0xE8, 0x26),
            ];
            let segs = stops.len() - 1;
            let seg_w = bar_rect.width() / segs as f32;
            let p = ui.painter();
            for s in 0..segs {
                let r = egui::Rect::from_min_max(
                    Pos2::new(bar_rect.left() + seg_w * s as f32, bar_rect.top()),
                    Pos2::new(bar_rect.left() + seg_w * (s + 1) as f32, bar_rect.bottom()),
                );
                p.rect_filled(r, CornerRadius::same(1), stops[s]);
            }
            p.rect_stroke(
                bar_rect,
                CornerRadius::same(2),
                Stroke::new(0.8_f32, theme::border_plum()),
                egui::StrokeKind::Inside,
            );
            ui.horizontal(|ui| {
                ui.label(RichText::new("0.2 mm (Fino)").size(8.8).color(theme::accent_amber()));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(RichText::new("≥ 2.2 mm").size(8.8).color(theme::accent_emerald()));
                });
            });
        }
    }

    (mode_changed, scope_changed, range_changed)
}

pub struct OtherToothState {
    pub mesh: TriMeshData,
    pub rev: u64,
    pub collider: Option<MeshCollider>,
    pub base_generated_crown: Option<TriMeshData>,
    pub positioned_source_mesh: Option<TriMeshData>,
    pub is_adapted_to_margin: bool,
}

#[derive(Clone)]
pub struct ProximalTri {
    pub pts: [Vec2; 3],
    pub color: Color32,
}

#[derive(Clone, Default)]
pub struct ProximalToothPreview {
    pub tris: Vec<ProximalTri>,
    pub margin_pts: Vec<Vec2>,
    pub min_xy: Vec2,
    pub max_xy: Vec2,
}

impl ProximalToothPreview {
    pub fn build(
        mesh: &TriMeshData,
        origin: Vec3,
        u_occ: Vec3,
        v_bl: Vec3,
        view_dir: Vec3,
        bl_sign: f32,
    ) -> Self {
        if mesh.is_empty() {
            return Self::default();
        }
        let x_ax = v_bl * bl_sign;
        let y_ax = u_occ;
        let z_ax = if view_dir.length_squared() > 1e-6 {
            view_dir.normalize()
        } else {
            Vec3::X
        };
        let l1 = (z_ax * 0.65 + y_ax * 0.55 + x_ax * 0.35).normalize_or_zero();
        let l2 = (z_ax * 0.45 - x_ax * 0.45 - y_ax * 0.25).normalize_or_zero();
        let half = (l1 + z_ax).normalize_or_zero();

        let proj2 = |p: Vec3| -> Vec2 {
            let r = p - origin;
            Vec2::new(r.dot(x_ax), r.dot(y_ax))
        };

        let n_v = mesh.positions.len();
        let stride = if mesh.indices.len() > 24_000 { 2 } else { 1 };
        let mut depth_tris: Vec<(f32, ProximalTri)> = Vec::with_capacity(mesh.indices.len());
        let mut min_xy = Vec2::splat(f32::INFINITY);
        let mut max_xy = Vec2::splat(f32::NEG_INFINITY);

        for &[a, b, c] in mesh.indices.iter().step_by(stride) {
            let (ia, ib, ic) = (a as usize, b as usize, c as usize);
            if ia >= n_v || ib >= n_v || ic >= n_v {
                continue;
            }
            let (pa, pb, pc) = (mesh.positions[ia], mesh.positions[ib], mesh.positions[ic]);
            let tri_n = (pb - pa).cross(pc - pa).normalize_or_zero();
            let ndv = tri_n.dot(z_ax);
            if ndv <= -0.35 {
                continue;
            }
            let p2a = proj2(pa);
            let p2b = proj2(pb);
            let p2c = proj2(pc);
            min_xy = min_xy.min(p2a).min(p2b).min(p2c);
            max_xy = max_xy.max(p2a).max(p2b).max(p2c);

            let depth = ((pa - origin).dot(z_ax) + (pb - origin).dot(z_ax) + (pc - origin).dot(z_ax)) / 3.0;
            let n_eff = if ndv >= 0.0 { tri_n } else { -tri_n * 0.55 };
            let diff = n_eff.dot(l1).clamp(0.0, 1.0) * 0.58 + n_eff.dot(l2).clamp(0.0, 1.0) * 0.20;
            let spec = n_eff.dot(half).clamp(0.0, 1.0).powi(18) * 0.24;
            let rim = (1.0 - ndv.abs().clamp(0.0, 1.0)) * 0.09;
            let lum = (0.34 + diff + spec - rim).clamp(0.26, 1.08);
            let color = Color32::from_rgb(
                (228.0 * lum).clamp(0.0, 255.0) as u8,
                (212.0 * lum).clamp(0.0, 255.0) as u8,
                (178.0 * lum).clamp(0.0, 255.0) as u8,
            );
            depth_tris.push((
                depth,
                ProximalTri {
                    pts: [p2a, p2b, p2c],
                    color,
                },
            ));
        }
        depth_tris.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let tris = depth_tris.into_iter().map(|(_, t)| t).collect();

        let seam = extract_margin_seam_points(mesh);
        let margin_pts: Vec<Vec2> = seam
            .into_iter()
            .filter(|&p| (p - origin).dot(z_ax) > -3.5)
            .map(proj2)
            .collect();

        if !min_xy.x.is_finite() {
            min_xy = Vec2::splat(-5.5);
            max_xy = Vec2::splat(5.5);
        }
        Self {
            tris,
            margin_pts,
            min_xy,
            max_xy,
        }
    }
}

pub struct ConnectorRuntime {
    pub tooth_a: i32,
    pub tooth_b: i32,
    pub frame: ConnectorFrame,
    pub bl_sign: f32,
    pub preview_a: ProximalToothPreview,
    pub preview_b: ProximalToothPreview,
    pub mesh: TriMeshData,
    pub waist_ring: Vec<Vec3>,
    pub node_pts: [Vec3; 8],
    pub center_pt: Vec3,
    pub ring_a_3d: Vec<Vec3>,
    pub ring_a_nodes: [Vec3; 8],
    pub anchor_a: Vec3,
    pub ring_b_3d: Vec<Vec3>,
    pub ring_b_nodes: [Vec3; 8],
    pub anchor_b: Vec3,
    pub area_mm2: f32,
    pub min_area_mm2: f32,
    pub height_mm: f32,
    pub width_mm: f32,
    pub rev: u64,
}

#[derive(Clone)]
struct DesignUndoSnapshot {
    crown_mesh: TriMeshData,
    base_crown: Option<TriMeshData>,
    positioned_source: Option<TriMeshData>,
    is_adapted: bool,
    params: DesignParameters,
    other_meshes: BTreeMap<i32, TriMeshData>,
    bridge_connectors: Vec<BridgeConnectorConfig>,
}

pub struct DesignPanelState {
    pub camera: OrbitCamera,
    pub next_rev: u64,

    pub prep_mesh: Option<(TriMeshData, u64)>,
    pub ant_mesh: Option<(TriMeshData, u64)>,
    pub ant_collider: Option<MeshCollider>,
    pub crown_mesh: Option<(TriMeshData, u64)>,
    pub crown_collider: Option<MeshCollider>,
    pub crown_ext_collider: Option<MeshCollider>,
    pub base_generated_crown: Option<TriMeshData>,
    /// Malla del diente libre exactamente en la posición, rotación, escala y esculpido
    /// definidos por el usuario antes de sellar al margen (jamás se resetea al cambiar herramienta).
    pub positioned_source_mesh: Option<TriMeshData>,
    pub cement_spacer_mesh: Option<(TriMeshData, u64)>,
    pub min_thickness_mesh: Option<(TriMeshData, u64)>,
    pub other_restorations: BTreeMap<i32, OtherToothState>,
    pub custom_override_mesh: Option<TriMeshData>,
    pub custom_stl_label: String,

    // Conectores de puente en tiempo real y sub-visores 3D interactivos
    pub connectors: Vec<ConnectorRuntime>,
    pub active_connector_idx: usize,
    pub conn_overlay_rev: u64,
    pub hovered_conn_node: Option<(usize, usize)>,
    pub active_conn_node: Option<(usize, usize)>,
    pub active_conn_drag_in_2d_dock: bool,
    pub active_conn_pane_orbit: Option<(u8, bool)>,
    pub conn_pane_cam_a: OrbitCamera,
    pub conn_pane_cam_b: OrbitCamera,
    pub conn_pane_cam_c: OrbitCamera,
    pub conn_pane_cam_pair: Option<(i32, i32)>,
    pub drag_conn_start_cfg: Option<BridgeConnectorConfig>,
    pub design_dirty_for_bridge: bool,
    pub show_3shape_connector_dock: bool,

    pub is_adapted_to_margin: bool,
    pub tool_mode: DesignToolMode,
    pub transform_submode: TransformSubmode,
    pub show_transform_gizmo: bool,

    // Controles deslizantes en mm (estilo barra horizontal)
    pub brush_radius_mm: f32,
    pub brush_strength_mm: f32,
    pub morph_radius_mm: f32,
    pub morph_normal_only: bool,
    pub tablet_state: crate::core::tablet::TabletFrameSnapshot,
    pub tablet_enabled: bool,
    pub tablet_pressure_strength: bool,
    pub tablet_pressure_radius: bool,
    pub tablet_settings_dirty: bool,

    // Smart Tools sliders (mm)
    pub smart_occ_clearance_mm: f32,
    pub smart_prox_clearance_mm: f32,
    pub smart_emergence_mm: f32,
    pub smart_gingival_offset_mm: f32,

    // Capas de transparencia (esquina superior derecha + individuales por pieza FDI)
    pub vis_cement: bool,
    pub op_cement: f32,
    pub vis_min_thick: bool,
    pub op_min_thick: f32,
    pub vis_restorations: bool,
    pub op_restorations: f32,
    pub unit_visible: BTreeMap<i32, bool>,
    pub unit_opacity: BTreeMap<i32, f32>,
    pub vis_connectors: bool,
    pub op_connectors: f32,
    pub vis_model: bool,
    pub op_model: f32,
    pub vis_antagonist: bool,
    pub op_antagonist: f32,
    pub vis_implant_chimney: bool,
    pub show_scan_colors: bool,
    pub margin_line_radius_mm: f32,
    pub margin_vis_rev: u64,
    pub default_op_restorations: f32,
    pub default_op_model: f32,
    pub default_vis_antagonist: bool,
    pub default_vis_cement: bool,
    pub default_op_cement: f32,
    pub default_vis_min_thick: bool,
    pub default_op_min_thick: f32,

    pub color_mode: CrownColorMode,
    pub custom_color_popup_open: bool,
    pub custom_color_scope_all: bool,
    pub custom_restoration_color_all: [f32; 3],
    pub custom_restoration_color_all_applied: bool,
    pub custom_restoration_colors_per_tooth: BTreeMap<i32, [f32; 3]>,
    pub model_color_mandible: [f32; 3],
    pub model_color_maxilla: [f32; 3],
    pub clinical_analysis: ClinicalAnalysisMode,
    pub analysis_scope: AnalysisScope,
    pub proximity_range_mm: f32,
    pub cross_section: bool,
    pub audit_text: String,
    pub die_audit: DieInterfaceAudit,

    // Continuidad de sesión Etapa 4 <-> Etapa 5 (jamás reinicia al volver de Exportar)
    pub loaded_case_id: Option<String>,
    pub loaded_tooth_fdi: Option<i32>,
    pub loaded_margin_sig: u64,
    pub loaded_order_sig: u64,

    // Interacción 3D: Flechas Direccionales Fijas estilo 3Shape (en plano de vista)
    pub hovered_handle: Option<String>,
    pub hovered_label: String,
    pub active_handle: Option<String>,
    pub drag_locked_rect: Option<egui::Rect>,
    pub drag_start_pos: Pos2,
    pub drag_origin_3d: Vec3,
    pub drag_start_angle: f32,
    pub active_rot_angle_deg: Option<f32>,
    pub drag_cam_right: Vec3,
    pub drag_cam_up: Vec3,
    pub drag_cam_fwd: Vec3,
    pub drag_mm_per_px: f32,
    pub drag_tooth_spans_cam: egui::Vec2,
    pub drag_start_crown: Option<TriMeshData>,
    pub transform_session: Option<TransformSession>,
    pub chain_drag_others: BTreeMap<i32, TriMeshData>,
    pub chain_drag_pivot: Vec3,
    pub mirror_drag_other: Option<(i32, TriMeshData, Vec3)>,

    // Interacción 3D: Morphing 3D
    pub morph_session: Option<MorphSession>,
    pub contra_morph_session: Option<(i32, MorphSession)>,
    pub morph_cursor_3d: Option<Vec3>,

    // Interacción 3D: Esculpido libre
    pub is_sculpting: bool,
    pub last_sculpt_pt: Option<Vec3>,
    pub last_sculpt_pressure: f32,
    pub stroke_adjacency: Option<Vec<Vec<usize>>>,
    pub sculpt_cache: Option<SculptStrokeCache>,
    pub contra_sculpt_cache: Option<(i32, SculptStrokeCache)>,
    pub sculpt_dab_count: usize,
    pub hover_cursor_3d: Option<Vec3>,
    pub cursor_rev: u64,
    pub waxup_guide_rev: u64,
    pub occlusal_map_dirty: bool,
    pub thickness_map_dirty: bool,

    // Deshacer (Ctrl+Z)
    undo_stack: Vec<DesignUndoSnapshot>,
    redo_stack: Vec<DesignUndoSnapshot>,
}

impl Default for DesignPanelState {
    fn default() -> Self {
        Self {
            camera: OrbitCamera::default(),
            next_rev: 1,
            prep_mesh: None,
            ant_mesh: None,
            ant_collider: None,
            crown_mesh: None,
            crown_collider: None,
            crown_ext_collider: None,
            base_generated_crown: None,
            positioned_source_mesh: None,
            cement_spacer_mesh: None,
            min_thickness_mesh: None,
            other_restorations: BTreeMap::new(),
            custom_override_mesh: None,
            custom_stl_label: "Posición aproximada lista para Transformación Individual".to_string(),
            connectors: Vec::new(),
            active_connector_idx: 0,
            conn_overlay_rev: 1,
            hovered_conn_node: None,
            active_conn_node: None,
            active_conn_drag_in_2d_dock: false,
            active_conn_pane_orbit: None,
            conn_pane_cam_a: OrbitCamera::default(),
            conn_pane_cam_b: OrbitCamera::default(),
            conn_pane_cam_c: OrbitCamera::default(),
            conn_pane_cam_pair: None,
            drag_conn_start_cfg: None,
            design_dirty_for_bridge: false,
            show_3shape_connector_dock: true,
            is_adapted_to_margin: false,
            tool_mode: DesignToolMode::Transform,
            transform_submode: TransformSubmode::All,
            show_transform_gizmo: true,
            brush_radius_mm: 1.45,
            brush_strength_mm: 0.028,
            morph_radius_mm: 2.40,
            morph_normal_only: false,
            tablet_state: crate::core::tablet::TabletFrameSnapshot::default(),
            tablet_enabled: true,
            tablet_pressure_strength: true,
            tablet_pressure_radius: false,
            tablet_settings_dirty: false,
            smart_occ_clearance_mm: 0.00,
            smart_prox_clearance_mm: -0.02,
            smart_emergence_mm: 0.12,
            smart_gingival_offset_mm: 0.00,
            vis_cement: true,
            op_cement: 0.55,
            vis_min_thick: true,
            op_min_thick: 0.45,
            vis_restorations: true,
            op_restorations: 1.00,
            unit_visible: BTreeMap::new(),
            unit_opacity: BTreeMap::new(),
            vis_connectors: true,
            op_connectors: 1.00,
            vis_model: true,
            op_model: 0.80,
            vis_antagonist: false,
            op_antagonist: 0.40,
            vis_implant_chimney: false,
            show_scan_colors: true,
            margin_line_radius_mm: 0.028,
            margin_vis_rev: 1,
            default_op_restorations: 1.00,
            default_op_model: 0.80,
            default_vis_antagonist: false,
            default_vis_cement: true,
            default_op_cement: 0.55,
            default_vis_min_thick: true,
            default_op_min_thick: 0.45,
            color_mode: CrownColorMode::Ceramic,
            custom_color_popup_open: false,
            custom_color_scope_all: true,
            custom_restoration_color_all: [0.96, 0.94, 0.87],
            custom_restoration_color_all_applied: false,
            custom_restoration_colors_per_tooth: BTreeMap::new(),
            model_color_mandible: [0.90, 0.84, 0.75],
            model_color_maxilla: [0.85, 0.80, 0.89],
            clinical_analysis: ClinicalAnalysisMode::None,
            analysis_scope: AnalysisScope::ActiveUnit,
            proximity_range_mm: 1.20,
            cross_section: false,
            audit_text: "Estado: Transformación Individual Activa".to_string(),
            die_audit: DieInterfaceAudit::default(),
            loaded_case_id: None,
            loaded_tooth_fdi: None,
            loaded_margin_sig: 0,
            loaded_order_sig: 0,
            hovered_handle: None,
            hovered_label: String::new(),
            active_handle: None,
            drag_locked_rect: None,
            drag_start_pos: Pos2::ZERO,
            drag_origin_3d: Vec3::ZERO,
            drag_start_angle: 0.0,
            active_rot_angle_deg: None,
            drag_cam_right: Vec3::X,
            drag_cam_up: Vec3::Y,
            drag_cam_fwd: Vec3::NEG_Z,
            drag_mm_per_px: 0.032,
            drag_tooth_spans_cam: egui::vec2(8.0, 8.0),
            drag_start_crown: None,
            transform_session: None,
            chain_drag_others: BTreeMap::new(),
            chain_drag_pivot: Vec3::ZERO,
            mirror_drag_other: None,
            morph_session: None,
            contra_morph_session: None,
            morph_cursor_3d: None,
            is_sculpting: false,
            last_sculpt_pt: None,
            last_sculpt_pressure: 0.0,
            stroke_adjacency: None,
            sculpt_cache: None,
            contra_sculpt_cache: None,
            sculpt_dab_count: 0,
            hover_cursor_3d: None,
            cursor_rev: 1,
            waxup_guide_rev: 1,
            occlusal_map_dirty: true,
            thickness_map_dirty: true,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
        }
    }
}

impl DesignPanelState {
    fn bump(&mut self) -> u64 {
        self.next_rev += 1;
        self.next_rev
    }

    fn unit_arch(fdi: i32) -> &'static str {
        if matches!(fdi / 10, 1 | 2) {
            "maxilla"
        } else {
            "mandible"
        }
    }

    pub fn is_unit_visible(&self, fdi: i32) -> bool {
        self.vis_restorations && self.unit_visible.get(&fdi).copied().unwrap_or(true)
    }

    fn effective_unit_opacity_for(&self, fdi: i32, case: &DentalCase) -> f32 {
        let base = self.op_restorations * self.unit_opacity.get(&fdi).copied().unwrap_or(1.0);
        let is_waxup = case
            .restorations
            .get(&fdi)
            .map(|u| u.is_diagnostic_waxup())
            .unwrap_or(false);
        if is_waxup {
            (base * case.waxup_config.before_after_opacity.clamp(0.0, 1.0)).clamp(0.0, 1.0)
        } else {
            base.clamp(0.05, 1.0)
        }
    }

    fn set_crown_mesh(&mut self, mesh: TriMeshData, _axis: Vec3) {
        self.crown_collider = MeshCollider::from_mesh(&mesh);
        self.crown_ext_collider = CrownSculptor::build_exterior_collider(&mesh);
        self.occlusal_map_dirty = true;
        self.thickness_map_dirty = true;
        let rev = self.bump();
        self.crown_mesh = Some((mesh, rev));
    }

    fn set_crown_mesh_fast(&mut self, mesh: TriMeshData) {
        self.occlusal_map_dirty = true;
        self.thickness_map_dirty = true;
        let rev = self.bump();
        self.crown_mesh = Some((mesh, rev));
    }

    fn refresh_crown_collider(&mut self) {
        self.crown_collider = self
            .crown_mesh
            .as_ref()
            .and_then(|(m, _)| MeshCollider::from_mesh(m));
        self.crown_ext_collider = self
            .crown_mesh
            .as_ref()
            .and_then(|(m, _)| CrownSculptor::build_exterior_collider(m));
    }

    fn margin_vec3(case: &DentalCase) -> Vec<Vec3> {
        case.margin_points.iter().map(|p| Vec3::from_array(*p)).collect()
    }

    fn compute_margin_sig(case: &DentalCase) -> u64 {
        let mut h: u64 = 14695981039346656037;
        for pt in &case.margin_points {
            for &c in pt {
                h ^= c.to_bits() as u64;
                h = h.wrapping_mul(1099511628211);
            }
        }
        for &ax_c in &case.insertion_axis {
            h ^= ax_c.to_bits() as u64;
            h = h.wrapping_mul(1099511628211);
        }
        for b in case.design_params.process_type.as_bytes() {
            h ^= *b as u64;
            h = h.wrapping_mul(1099511628211);
        }
        h ^ (case.margin_points.len() as u64)
    }

    fn is_unit_axis_locked(case: &DentalCase, fdi: i32) -> bool {
        case.restorations
            .get(&fdi)
            .map(|u| u.insertion_axis_set)
            .unwrap_or(false)
            || case.bridge_group_for_tooth(fdi).is_some()
    }

    fn sync_lock_insertion_axis(case: &mut DentalCase) {
        let fdi = case.tooth_number;
        let locked = Self::is_unit_axis_locked(case, fdi);
        case.design_params.lock_insertion_axis = locked;
        if let Some(u) = case.restorations.get_mut(&fdi) {
            u.design_params.lock_insertion_axis = locked;
        }
    }

    fn compute_order_sig(case: &DentalCase) -> u64 {
        let mut h: u64 = 14695981039346656037;
        for (&fdi, u) in &case.restorations {
            h ^= fdi as u64;
            h = h.wrapping_mul(1099511628211);
            for b in u.process_type.as_bytes() {
                h ^= *b as u64;
                h = h.wrapping_mul(1099511628211);
            }
            for &c in &u.connected_to {
                h ^= (c as u64) << 8;
                h = h.wrapping_mul(1099511628211);
            }
            for pt in &u.margin_points {
                for &v in pt {
                    h ^= v.to_bits() as u64;
                    h = h.wrapping_mul(1099511628211);
                }
            }
        }
        h
    }

    fn point_in_poly_2d(p: Vec2, poly: &[Vec2]) -> bool {
        if poly.len() < 3 {
            return false;
        }
        let mut inside = false;
        let n = poly.len();
        let mut j = n - 1;
        for i in 0..n {
            let a = poly[i];
            let b = poly[j];
            if ((a.y > p.y) != (b.y > p.y))
                && (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y + 1e-12) + a.x)
            {
                inside = !inside;
            }
            j = i;
        }
        inside
    }

    /// Rebuilds the `is_external` mask when reloading a saved STL so the inner die
    /// intaglio and margin rim stay protected while keeping all external surfaces sculptable.
    fn classify_external_vertices(crown: &mut TriMeshData, prep: Option<&TriMeshData>, margin: &[Vec3]) {
        let n = crown.positions.len();
        if n == 0 {
            return;
        }
        let Some(prep_m) = prep else {
            crown.is_external = vec![true; n];
            return;
        };
        let Some(prep_col) = MeshCollider::from_mesh(prep_m) else {
            crown.is_external = vec![true; n];
            return;
        };
        if crown.normals.len() != n {
            crown.compute_normals();
        }
        let mut is_ext = vec![true; n];
        let mut thick = vec![1.2_f32; n];

        let poly_ctx = if margin.len() >= 4 {
            let c = margin.iter().copied().sum::<Vec3>() / margin.len() as f32;
            let mut newell = Vec3::ZERO;
            for i in 0..margin.len() {
                newell += (margin[i] - c).cross(margin[(i + 1) % margin.len()] - c);
            }
            let mut ax = newell.normalize_or_zero();
            if ax.length_squared() < 0.25 {
                ax = Vec3::Z;
            }
            let crown_h: f32 = crown.positions.iter().map(|&p| (p - c).dot(ax)).sum();
            if crown_h < 0.0 {
                ax = -ax;
            }
            let (u, v, _) = build_orthonormal_basis(ax);
            let mut poly = Vec::with_capacity(margin.len());
            let mut min_h = f32::INFINITY;
            for &mp in margin {
                let rel = mp - c;
                min_h = min_h.min(rel.dot(ax));
                poly.push(Vec2::new(rel.dot(u), rel.dot(v)));
            }
            Some((c, ax, u, v, min_h, poly))
        } else {
            None
        };

        let dist_sq_poly = |p: Vec3, poly: &[Vec3]| -> f32 {
            let m = poly.len();
            if m == 0 {
                return f32::INFINITY;
            }
            if m == 1 {
                return p.distance_squared(poly[0]);
            }
            let mut best = f32::INFINITY;
            for k in 0..m {
                let a = poly[k];
                let b = poly[(k + 1) % m];
                let ab = b - a;
                let l2 = ab.length_squared();
                let d2 = if l2 > 1e-10 {
                    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
                    p.distance_squared(a + ab * t)
                } else {
                    p.distance_squared(a)
                };
                if d2 < best {
                    best = d2;
                }
            }
            best
        };

        let mut is_margin_rim = vec![false; n];
        let mut dot_prep = vec![0.0_f32; n];
        for (i, &p) in crown.positions.iter().enumerate() {
            let (closest_prep, d_prep) = prep_col.closest_point_and_dist(p);
            thick[i] = d_prep;
            let to_prep = (closest_prep - p).normalize_or_zero();
            let v_norm = crown.normals.get(i).copied().unwrap_or(Vec3::ZERO);
            let dp = v_norm.dot(to_prep);
            dot_prep[i] = dp;
            let d2_seg = dist_sq_poly(p, margin);
            if d2_seg <= 0.024 * 0.024 {
                is_ext[i] = false;
                is_margin_rim[i] = true;
            } else if d2_seg > 0.025 * 0.025 && d_prep < 0.18 {
                let inside_margin = if let Some((c, ax, u, v, min_h, poly)) = &poly_ctx {
                    let rel = p - *c;
                    let h = rel.dot(*ax);
                    if h < *min_h - 0.12 {
                        false
                    } else {
                        let p2 = Vec2::new(rel.dot(*u), rel.dot(*v));
                        let p2_len = p2.length();
                        Self::point_in_poly_2d(p2, poly)
                            || (h >= *min_h + 0.38
                                && p2_len > 1e-4
                                && Self::point_in_poly_2d(
                                    p2 * ((p2_len - 0.35).max(0.0) / p2_len),
                                    poly,
                                ))
                    }
                } else {
                    true
                };
                if inside_margin && dp > 0.24 {
                    is_ext[i] = false;
                }
            }
        }
        // En restauraciones cerradas de producción (`n >= 500`), separar topológicamente
        // los componentes conectados a través de `is_margin_rim` para jamás bloquear bordes
        // externos delgados en márgenes escarpados de carillas o coronas.
        if n >= 500 {
            let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
            for &[a, b, c] in &crown.indices {
                let (ia, ib, ic) = (a as usize, b as usize, c as usize);
                if ia < n && ib < n && ic < n {
                    adj[ia].push(ib);
                    adj[ia].push(ic);
                    adj[ib].push(ia);
                    adj[ib].push(ic);
                    adj[ic].push(ia);
                    adj[ic].push(ib);
                }
            }
            let mut comp_id = vec![usize::MAX; n];
            let mut comp_stats: Vec<(usize, f32, f32)> = Vec::new();
            let mut queue = std::collections::VecDeque::new();
            for start in 0..n {
                if is_margin_rim[start] || comp_id[start] != usize::MAX {
                    continue;
                }
                let cid = comp_stats.len();
                comp_id[start] = cid;
                queue.clear();
                queue.push_back(start);
                let mut cnt = 0usize;
                let mut sum_d = 0.0_f32;
                let mut sum_dp = 0.0_f32;
                while let Some(u) = queue.pop_front() {
                    cnt += 1;
                    sum_d += thick[u];
                    sum_dp += dot_prep[u];
                    for &v in &adj[u] {
                        if !is_margin_rim[v] && comp_id[v] == usize::MAX {
                            comp_id[v] = cid;
                            queue.push_back(v);
                        }
                    }
                }
                let inv = 1.0 / cnt.max(1) as f32;
                comp_stats.push((cnt, sum_d * inv, sum_dp * inv));
            }
            if comp_stats.len() >= 2 {
                let mut is_int_comp = vec![false; comp_stats.len()];
                let mut max_int_d = -1.0_f32;
                for (cid, &(_, md, mdp)) in comp_stats.iter().enumerate() {
                    if md < 0.12 && mdp > 0.15 {
                        is_int_comp[cid] = true;
                        max_int_d = max_int_d.max(md);
                    }
                }
                if max_int_d >= 0.0 {
                    if let Some((outer_c, &(_, outer_md, _))) = comp_stats
                        .iter()
                        .enumerate()
                        .filter(|&(cid, _)| !is_int_comp[cid])
                        .max_by_key(|&(_, &(cnt, _, _))| cnt)
                    {
                        if outer_md > max_int_d + 0.10 {
                            for i in 0..n {
                                is_ext[i] = !is_margin_rim[i] && comp_id[i] == outer_c;
                            }
                        }
                    }
                }
            }
        }
        let mut locked_deg = vec![0u16; n];
        let mut ext_deg = vec![0u16; n];
        for &[a, b, c] in &crown.indices {
            let (ia, ib, ic) = (a as usize, b as usize, c as usize);
            if ia < n && ib < n && ic < n {
                for &(u, v) in &[(ia, ib), (ia, ic), (ib, ia), (ib, ic), (ic, ia), (ic, ib)] {
                    if is_ext[v] {
                        ext_deg[u] = ext_deg[u].saturating_add(1);
                    } else {
                        locked_deg[u] = locked_deg[u].saturating_add(1);
                    }
                }
            }
        }
        for i in 0..n {
            if !is_ext[i] && !is_margin_rim[i] && locked_deg[i] == 0 && ext_deg[i] > 0 {
                is_ext[i] = true;
            }
        }
        let ext_cnt = is_ext.iter().filter(|&&b| b).count();
        if ext_cnt < n / 8 {
            crown.is_external = vec![true; n];
        } else {
            crown.is_external = is_ext;
        }
        crown.thickness_mm = thick;
    }

    pub fn apply_settings(&mut self, settings: &crate::core::settings::AppSettings) {
        let new_r = (settings.margin_line_radius_mm * 0.90).clamp(0.015, 0.120);
        if (self.margin_line_radius_mm - new_r).abs() > 1e-4 {
            self.margin_line_radius_mm = new_r;
            self.margin_vis_rev = self.bump();
        }
        self.default_op_restorations = settings.stage4_restoration_opacity;
        self.default_op_model = settings.stage4_model_opacity;
        self.default_vis_antagonist = settings.stage4_show_antagonist;
        self.default_vis_cement = settings.stage4_show_cement;
        self.default_op_cement = settings.stage4_cement_opacity;
        self.default_vis_min_thick = settings.stage4_show_min_thickness;
        self.default_op_min_thick = settings.stage4_min_thickness_opacity;
        self.camera.rotate_sensitivity = settings.camera_rotate_sensitivity;
        self.camera.zoom_sensitivity = settings.camera_zoom_sensitivity;
        self.camera.invert_zoom = settings.camera_invert_zoom;
        self.camera.nav_preset = settings.camera_nav_preset;
        self.camera.tablet_pen_alt_nav = settings.tablet_pen_alt_navigation;
        self.conn_pane_cam_a.nav_preset = settings.camera_nav_preset;
        self.conn_pane_cam_b.nav_preset = settings.camera_nav_preset;
        self.conn_pane_cam_c.nav_preset = settings.camera_nav_preset;
        self.tablet_enabled = settings.tablet_enabled;
        self.tablet_pressure_strength = settings.tablet_pressure_strength;
        self.tablet_pressure_radius = settings.tablet_pressure_radius;
        self.model_color_mandible = settings.model_color_mandible;
        self.model_color_maxilla = settings.model_color_maxilla;
        if !self.custom_restoration_color_all_applied {
            self.custom_restoration_color_all = settings.custom_restoration_color;
        }
    }

    /// Devuelve el color personalizado vigente para la pieza `fdi` cuando `Estética == Personalizado`.
    pub fn custom_tint_for_unit(&self, fdi: i32) -> Option<[f32; 3]> {
        if self.color_mode != CrownColorMode::Custom {
            return None;
        }
        if let Some(&per_tooth) = self.custom_restoration_colors_per_tooth.get(&fdi) {
            return Some(per_tooth);
        }
        if self.custom_restoration_color_all_applied || self.custom_color_scope_all {
            Some(self.custom_restoration_color_all)
        } else {
            None
        }
    }

    pub fn load_case(
        &mut self,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        library_manager: &ToothLibraryManager,
    ) {
        case.ensure_restorations_initialized();
        let sig = Self::compute_margin_sig(case);
        let order_sig = Self::compute_order_sig(case);
        let same_session = self.loaded_case_id.as_deref() == Some(case.case_id.as_str())
            && self.loaded_tooth_fdi == Some(case.tooth_number)
            && self.loaded_order_sig == order_sig
            && self.crown_mesh.is_some();

        if same_session {
            if self.loaded_margin_sig != sig {
                self.loaded_margin_sig = sig;
                Self::sync_lock_insertion_axis(case);
                self.rebuild_auxiliary_shells(case);
                if self.is_adapted_to_margin {
                    let _ = self.generate_crown_now(case, case_manager, library_manager);
                } else {
                    self.place_approximate_tooth(case, library_manager, false);
                }
            }
            self.rebuild_connectors(case);
            return;
        }

        Self::sync_lock_insertion_axis(case);

        self.loaded_case_id = Some(case.case_id.clone());
        self.loaded_tooth_fdi = Some(case.tooth_number);
        self.loaded_margin_sig = sig;
        self.loaded_order_sig = order_sig;
        self.custom_override_mesh = None;
        self.transform_session = None;
        self.sculpt_cache = None;
        self.sculpt_dab_count = 0;
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.tool_mode = DesignToolMode::Transform;

        self.vis_restorations = true;
        self.op_restorations = self.default_op_restorations;
        self.vis_connectors = true;
        self.op_connectors = 1.00;
        self.vis_model = true;
        self.op_model = self.default_op_model;
        self.vis_antagonist = self.default_vis_antagonist;
        self.vis_cement = self.default_vis_cement;
        self.op_cement = self.default_op_cement;
        self.vis_min_thick = self.default_vis_min_thick;
        self.op_min_thick = self.default_op_min_thick;

        for &fdi in case.restorations.keys() {
            self.unit_visible.entry(fdi).or_insert(true);
            self.unit_opacity.entry(fdi).or_insert(self.default_op_restorations);
        }
        if case.has_diagnostic_waxup() && case.waxup_config.wax_visual_finish {
            self.color_mode = CrownColorMode::DiagnosticWax;
        }

        self.load_all_restorations(case, case_manager, library_manager);

        if case.is_diagnostic_waxup_only() {
            let mut mn = Vec3::splat(f32::INFINITY);
            let mut mx = Vec3::splat(f32::NEG_INFINITY);
            if let Some((crown, _)) = &self.crown_mesh {
                let (a, b) = crown.bounds();
                mn = mn.min(a);
                mx = mx.max(b);
            }
            for st in self.other_restorations.values() {
                let (a, b) = st.mesh.bounds();
                mn = mn.min(a);
                mx = mx.max(b);
            }
            if mn.x.is_finite() {
                self.camera.frame_bounds(mn - Vec3::splat(5.0), mx + Vec3::splat(5.0));
            } else if let Some((prep, _)) = &self.prep_mesh {
                let (a, b) = prep.bounds();
                self.camera.frame_bounds(a, b);
            }
        } else if let Some((crown, _)) = &self.crown_mesh {
            let (mn, mx) = crown.bounds();
            self.camera.frame_bounds(mn - Vec3::splat(4.0), mx + Vec3::splat(4.0));
        } else if let Some((prep, _)) = &self.prep_mesh {
            let (mn, mx) = prep.bounds();
            self.camera.frame_bounds(mn, mx);
        }
    }

    /// Returns the sagittal mid-plane X coordinate (`base_arch_mid_x + midline_offset_x`).
    pub fn sagittal_mid_x(&self, case: &DentalCase) -> f32 {
        let base_x = self
            .prep_mesh
            .as_ref()
            .map(|(m, _)| {
                let (mn, mx) = m.bounds();
                0.5 * (mn.x + mx.x)
            })
            .unwrap_or(0.0);
        base_x + case.waxup_config.midline_offset_x
    }

    #[inline]
    pub fn reflect_point_sagittal(p: Vec3, mid_x: f32) -> Vec3 {
        Vec3::new(2.0 * mid_x - p.x, p.y, p.z)
    }

    #[inline]
    pub fn reflect_vec_sagittal(v: Vec3) -> Vec3 {
        Vec3::new(-v.x, v.y, v.z)
    }

    /// Applies a free-body translation, 3D rotation, and camera-basis directional/uniform scale
    /// around `pivot_3d` without cervical margin locking (used for Wax-Up Arch Chain & Mirror).
    pub fn apply_rigid_or_cam_scale_transform(
        base: &TriMeshData,
        pivot_3d: Vec3,
        delta_world_move: Vec3,
        rot_world: Option<Quat>,
        scale_cam: Vec3,
        anchor_cam: Option<Vec3>,
        cam_r: Vec3,
        cam_u: Vec3,
        cam_f: Vec3,
    ) -> TriMeshData {
        if base.is_empty() {
            return base.clone();
        }
        let has_scale = (scale_cam - Vec3::ONE).length_squared() > 1e-8;
        let mut span_min = Vec2::splat(f32::INFINITY);
        let mut span_max = Vec2::splat(f32::NEG_INFINITY);
        if has_scale && anchor_cam.is_some() {
            for &p in &base.positions {
                let r = p - pivot_3d;
                let lx = r.dot(cam_r);
                let ly = r.dot(cam_u);
                span_min = span_min.min(Vec2::new(lx, ly));
                span_max = span_max.max(Vec2::new(lx, ly));
            }
        }
        let mut out_pos = Vec::with_capacity(base.positions.len());
        for &p in &base.positions {
            let mut rel = p - pivot_3d;
            if has_scale {
                let mut lx = rel.dot(cam_r);
                let mut ly = rel.dot(cam_u);
                let lz = rel.dot(cam_f);
                if let Some(anc) = anchor_cam {
                    if anc.x > 0.5 {
                        lx = span_min.x + (lx - span_min.x) * scale_cam.x;
                    } else if anc.x < -0.5 {
                        lx = span_max.x + (lx - span_max.x) * scale_cam.x;
                    } else {
                        lx *= scale_cam.x;
                    }
                    if anc.y > 0.5 {
                        ly = span_min.y + (ly - span_min.y) * scale_cam.y;
                    } else if anc.y < -0.5 {
                        ly = span_max.y + (ly - span_max.y) * scale_cam.y;
                    } else {
                        ly *= scale_cam.y;
                    }
                } else {
                    lx *= scale_cam.x;
                    ly *= scale_cam.y;
                }
                rel = cam_r * lx + cam_u * ly + cam_f * (lz * scale_cam.z);
            }
            if let Some(q) = rot_world {
                rel = q * rel;
            }
            out_pos.push(pivot_3d + rel + delta_world_move);
        }
        let n = out_pos.len();
        let mut out = TriMeshData::new(out_pos, base.indices.clone());
        out.is_external = vec![true; n];
        out.thickness_mm = base.thickness_mm.clone();
        out.occlusal_clearance_mm = base.occlusal_clearance_mm.clone();
        out
    }

    /// Mirrors the active tooth's exact geometry onto its homologous contralateral FDI unit (`#11 → #21`, etc.)
    /// across the sagittal mid-plane (`x = sagittal_mid_x(case)`), preserving outward face winding.
    pub fn mirror_active_tooth_to_contralateral(
        &mut self,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) -> Option<i32> {
        let contra_fdi = contralateral_fdi(case.tooth_number)?;
        if !self.other_restorations.contains_key(&contra_fdi) {
            return None;
        }
        let (src_mesh, _) = self.crown_mesh.as_ref()?.clone();
        self.push_undo(case);
        let mid_x = self.sagittal_mid_x(case);
        let mirrored_pos: Vec<Vec3> = src_mesh
            .positions
            .iter()
            .map(|&p| Self::reflect_point_sagittal(p, mid_x))
            .collect();
        let n = mirrored_pos.len();
        let mut mirrored = TriMeshData::new(mirrored_pos, src_mesh.indices.clone());
        mirrored.flip_faces();
        mirrored.ensure_outward_winding_if_closed();
        mirrored.is_external = vec![true; n];
        mirrored.thickness_mm = vec![1.8; n];
        mirrored.occlusal_clearance_mm = vec![2.5; n];

        let col = MeshCollider::from_mesh(&mirrored);
        let rev = self.bump();
        let case_dir = case_manager.get_case_dir(&case.case_id);
        let unit_rel = format!("design/crown_{}_designed.stl", contra_fdi);
        let _ = mirrored.save_stl_binary(&case_dir.join(&unit_rel));
        if let Some(u) = case.restorations.get_mut(&contra_fdi) {
            u.crown_design_path = Some(unit_rel);
        }
        self.other_restorations.insert(
            contra_fdi,
            OtherToothState {
                mesh: mirrored.clone(),
                rev,
                collider: col,
                base_generated_crown: Some(mirrored.clone()),
                positioned_source_mesh: Some(mirrored),
                is_adapted_to_margin: true,
            },
        );
        self.occlusal_map_dirty = true;
        let _ = case_manager.save_case(case);
        Some(contra_fdi)
    }

    /// Places a `DiagnosticWaxUp` tooth from `LIBRERIA APEX DETAILED` (or the selected library)
    /// along the anatomical parabolic dental arch on `same_arch_prep`, closed watertight and 100% freely sculptable.
    pub fn place_waxup_tooth_world(
        &self,
        fdi: i32,
        case: &DentalCase,
        library_manager: &ToothLibraryManager,
        same_arch_prep: Option<&TriMeshData>,
        same_arch_ant: Option<&TriMeshData>,
    ) -> TriMeshData {
        let unit = case.restorations.get(&fdi).cloned().unwrap_or_default();
        let lib_tooth = if fdi == case.tooth_number {
            if let Some(ov) = &self.custom_override_mesh {
                ov.clone()
            } else {
                library_manager.load_tooth_mesh(&unit.design_params.library_id, fdi)
            }
        } else {
            library_manager.load_tooth_mesh(&unit.design_params.library_id, fdi)
        };

        let quad = fdi / 10;
        let tooth_idx = (fdi.abs() % 10).clamp(1, 8) as usize;
        let is_upper = matches!(quad, 1 | 2);
        let is_right = matches!(quad, 1 | 4);
        let z_incisal = if is_upper { -1.0_f32 } else { 1.0_f32 };
        let ax = Vec3::new(0.0, 0.0, z_incisal);

        let (lmn, lmx) = lib_tooth.bounds();
        let lib_center = 0.5 * (lmn + lmx);
        let is_articulated_arch_lib = lib_center.y.abs() > 20.0 && (lmx.x - lmn.x) < 25.0;

        if is_articulated_arch_lib {
            // `LIBRERIA APEX DETAILED` / full-arch articulated library: all teeth are already in
            // true anatomical arch coordinates (mm, X=0 midline, Y=-85.1/-82.4 labial apex,
            // upper incisal pointing -Z, lower incisal pointing +Z). Apply one shared arch-level
            // alignment to `same_arch_prep` so multi-unit spans (#13..#23) preserve 100% of their
            // factory interproximal contacts, canine torque, and exact bilateral symmetry!
            let welded = lib_tooth.weld_vertices_preserve_watertight(1e-5);
            let lib_labial_y = if is_upper { -85.10_f32 } else { -82.40_f32 };
            let lib_incisal_z = if is_upper { -4.45_f32 } else { -2.45_f32 };

            let (mid_x, flip_y_arch, target_labial_y, target_incisal_z) = if let Some(prep) = same_arch_prep {
                let (mn, mx) = prep.bounds();
                let span = mx - mn;
                let cx = 0.5 * (mn.x + mx.x) + case.waxup_config.midline_offset_x;
                let band_y = (span.y * 0.18).max(2.5);
                let mut sum_min = 0.0_f32;
                let mut cnt_min = 0usize;
                let mut sum_max = 0.0_f32;
                let mut cnt_max = 0usize;
                for &p in &prep.positions {
                    if p.y <= mn.y + band_y {
                        sum_min += (p.x - cx).abs();
                        cnt_min += 1;
                    }
                    if p.y >= mx.y - band_y {
                        sum_max += (p.x - cx).abs();
                        cnt_max += 1;
                    }
                }
                let avg_min = if cnt_min > 0 { sum_min / cnt_min as f32 } else { 99.0 };
                let avg_max = if cnt_max > 0 { sum_max / cnt_max as f32 } else { 99.0 };
                let apex_on_pos_y = avg_max + 1.2 < avg_min;

                let mut zs: Vec<f32> = prep.positions.iter().map(|p| p.z).collect();
                zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                let crest_z = if zs.is_empty() {
                    0.0
                } else if is_upper {
                    zs[((zs.len() as f32 * 0.10) as usize).min(zs.len() - 1)] - 0.65
                } else {
                    zs[((zs.len() as f32 * 0.90) as usize).min(zs.len() - 1)] + 0.65
                };

                if apex_on_pos_y {
                    (cx, true, mx.y - 0.85, crest_z)
                } else {
                    (cx, false, mn.y + 0.85, crest_z)
                }
            } else {
                (
                    case.waxup_config.midline_offset_x,
                    false,
                    -24.0_f32,
                    if is_upper { -1.5 } else { 1.5 },
                )
            };

            let p_cfg = &unit.design_params;
            let scale_v = Vec3::new(p_cfg.anatomy_sx, p_cfg.anatomy_sy, p_cfg.anatomy_sz);
            let rot_m = Mat3::from_rotation_z(p_cfg.anatomy_rz.to_radians())
                * Mat3::from_rotation_y(p_cfg.anatomy_ry.to_radians())
                * Mat3::from_rotation_x(p_cfg.anatomy_rx.to_radians());
            let c_local = welded.center();

            let mut out_pos = Vec::with_capacity(welded.positions.len());
            for &p in &welded.positions {
                let mut rel = (p - c_local) * scale_v;
                if p_cfg.flip_library_z {
                    rel.z = -rel.z;
                }
                rel = rot_m * rel;
                let pa = c_local + rel;
                let wx = if flip_y_arch {
                    mid_x - pa.x + p_cfg.anatomy_tx
                } else {
                    mid_x + pa.x + p_cfg.anatomy_tx
                };
                let wy = if flip_y_arch {
                    target_labial_y - (pa.y - lib_labial_y) + p_cfg.anatomy_ty
                } else {
                    target_labial_y + (pa.y - lib_labial_y) + p_cfg.anatomy_ty
                };
                let wz = target_incisal_z + (pa.z - lib_incisal_z) + p_cfg.anatomy_tz;
                out_pos.push(Vec3::new(wx, wy, wz));
            }
            let mut mapped = TriMeshData::new(out_pos, welded.indices);
            if p_cfg.flip_library_z {
                mapped.flip_faces();
            }
            let mut closed = ensure_pontic_closed(&mapped);
            let n = closed.positions.len();
            closed.is_external = vec![true; n];
            closed.thickness_mm = vec![1.8; n];
            closed.occlusal_clearance_mm = vec![2.5; n];
            return closed;
        }

        // Clinical mesio-distal & bucco-lingual widths (mm) for FDI 1..8
        let widths_upper: [(f32, f32); 8] = [
            (8.5, 7.1), (6.7, 6.3), (7.7, 8.1), (7.1, 9.1),
            (6.8, 9.2), (10.4, 11.2), (9.6, 10.8), (8.8, 10.0),
        ];
        let widths_lower: [(f32, f32); 8] = [
            (5.4, 6.0), (5.9, 6.3), (6.8, 7.6), (7.0, 7.7),
            (7.2, 8.2), (11.0, 10.3), (10.2, 9.8), (9.4, 9.2),
        ];
        let widths = if is_upper { &widths_upper } else { &widths_lower };
        let (md_w, vl_w) = widths[tooth_idx - 1];

        let mut arc_s = 0.0_f32;
        for k in 0..(tooth_idx - 1) {
            arc_s += widths[k].0 * 0.96;
        }
        arc_s += md_w * 0.48;

        // Calibrate dental arch ellipse & anterior apex orientation from `same_arch_prep`
        let (mid_x, ant_y, post_dir_y, arch_rx, arch_ry, base_crest_z) = if let Some(prep) = same_arch_prep {
            let (mn, mx) = prep.bounds();
            let span = mx - mn;
            let cx = 0.5 * (mn.x + mx.x) + case.waxup_config.midline_offset_x;
            let band_y = (span.y * 0.18).max(2.5);
            let mut sum_abs_x_min_y = 0.0_f32;
            let mut cnt_min_y = 0usize;
            let mut sum_abs_x_max_y = 0.0_f32;
            let mut cnt_max_y = 0usize;
            for &p in &prep.positions {
                if p.y <= mn.y + band_y {
                    sum_abs_x_min_y += (p.x - cx).abs();
                    cnt_min_y += 1;
                }
                if p.y >= mx.y - band_y {
                    sum_abs_x_max_y += (p.x - cx).abs();
                    cnt_max_y += 1;
                }
            }
            let avg_min_y = if cnt_min_y > 0 { sum_abs_x_min_y / cnt_min_y as f32 } else { 99.0 };
            let avg_max_y = if cnt_max_y > 0 { sum_abs_x_max_y / cnt_max_y as f32 } else { 99.0 };
            // On a U-shaped dental arch, the anterior incisal apex has narrower |x - mid_x| than the posterior molar ends
            let (apex_y, p_dir_y) = if avg_max_y + 1.2 < avg_min_y {
                (mx.y - (span.y * 0.11).clamp(2.2, 5.2), -1.0_f32)
            } else {
                (mn.y + (span.y * 0.11).clamp(2.2, 5.2), 1.0_f32)
            };
            let rx = (span.x * 0.41).clamp(21.0, 31.0);
            let ry = (span.y * 0.78).clamp(24.0, 40.0);
            let crest_z = if is_upper {
                mn.z + span.z * 0.25
            } else {
                mx.z - span.z * 0.25
            };
            (cx, apex_y, p_dir_y, rx, ry, crest_z)
        } else {
            (
                case.waxup_config.midline_offset_x,
                -18.0_f32,
                1.0_f32,
                26.0_f32,
                32.0_f32,
                0.0_f32,
            )
        };

        let max_arc = 54.0_f32;
        let theta = ((arc_s / max_arc) * (PI * 0.47)).clamp(0.04, PI * 0.48);
        let sign_x = if is_right { -1.0_f32 } else { 1.0_f32 };
        let target_x = mid_x + sign_x * arch_rx * theta.sin();
        let target_y = ant_y + post_dir_y * arch_ry * (1.0 - theta.cos());

        // Project onto the symmetric local ridge height of `same_arch_prep` so homologous pairs seat evenly
        let mut ridge_z = base_crest_z;
        if let Some(prep) = same_arch_prep {
            let mut local_zs = Vec::new();
            let mirror_x = 2.0 * mid_x - target_x;
            for &p in &prep.positions {
                let d1 = (p.x - target_x).hypot(p.y - target_y);
                let d2 = (p.x - mirror_x).hypot(p.y - target_y);
                if d1 <= 4.2 || d2 <= 4.2 {
                    local_zs.push(p.z);
                }
            }
            if !local_zs.is_empty() {
                local_zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                let idx = if is_upper {
                    ((local_zs.len() as f32 * 0.14) as usize).min(local_zs.len() - 1)
                } else {
                    ((local_zs.len() as f32 * 0.86) as usize).min(local_zs.len() - 1)
                };
                ridge_z = local_zs[idx];
            }
        }
        // Seat the cervical collar slightly inside the cast ridge (~0.9 mm) so Mock-Up boolean union is 100% gap-free
        let origin = Vec3::new(target_x, target_y, ridge_z - z_incisal * 0.90);

        // Compute tangent angle along the arch curve so each tooth rotates naturally around Z
        let dx_dth = sign_x * arch_rx * theta.cos();
        let dy_dth = post_dir_y * arch_ry * theta.sin();
        let tang_xy = Vec2::new(dx_dth * sign_x, dy_dth * sign_x).normalize_or_zero();
        let auto_yaw_deg = tang_xy.y.atan2(tang_xy.x).to_degrees();

        let (u, v, _) = build_orthonormal_basis(ax);
        let mut params = unit.design_params.clone();
        params.anatomy_rz += if is_upper { -auto_yaw_deg } else { auto_yaw_deg };

        let synthetic_ring: Vec<Vec3> = (0..16)
            .map(|i| {
                let ang = 2.0 * PI * (i as f32) / 16.0;
                origin + u * (0.5 * md_w * ang.cos()) + v * (0.5 * vl_w * ang.sin())
            })
            .collect();

        let placed = CrownDesigner::place_library_tooth_world(
            &lib_tooth,
            &synthetic_ring,
            ax,
            &params,
            same_arch_prep,
            same_arch_ant,
        );
        let mut closed = ensure_pontic_closed(&placed);
        let n = closed.positions.len();
        closed.is_external = vec![true; n];
        closed.thickness_mm = vec![1.8; n];
        closed.occlusal_clearance_mm = vec![2.5; n];
        closed
    }

    /// Builds subtle 3D aesthetic guide meshes `(occlusal_plane, midline_guide)` for Diagnostic Wax-Up.
    pub fn build_waxup_aesthetic_guides(
        &self,
        case: &DentalCase,
    ) -> (Option<(TriMeshData, TriMeshData)>, Option<(TriMeshData, TriMeshData)>) {
        if !case.waxup_config.show_occlusal_plane && !case.waxup_config.show_midline_guide {
            return (None, None);
        }
        let mut mn = Vec3::splat(f32::INFINITY);
        let mut mx = Vec3::splat(f32::NEG_INFINITY);
        if let Some((prep, _)) = &self.prep_mesh {
            let (a, b) = prep.bounds();
            mn = mn.min(a);
            mx = mx.max(b);
        }
        if let Some((crown, _)) = &self.crown_mesh {
            let (a, b) = crown.bounds();
            mn = mn.min(a);
            mx = mx.max(b);
        }
        for st in self.other_restorations.values() {
            let (a, b) = st.mesh.bounds();
            mn = mn.min(a);
            mx = mx.max(b);
        }
        if !mn.x.is_finite() {
            mn = Vec3::new(-30.0, -30.0, -10.0);
            mx = Vec3::new(30.0, 30.0, 10.0);
        }

        let mid_x = self.sagittal_mid_x(case);
        let cy = 0.5 * (mn.y + mx.y);
        let hx = ((mx.x - mn.x) * 0.56).clamp(18.0, 42.0);
        let hy = ((mx.y - mn.y) * 0.56).clamp(18.0, 42.0);

        let is_upper = case.prep_arch == "maxilla";
        let mut occ_ref_z = if is_upper { mn.z + 2.0 } else { mx.z - 2.0 };
        let mut wax_extrema = Vec::new();
        if let Some((cm, _)) = &self.crown_mesh {
            let (a, b) = cm.bounds();
            wax_extrema.push(if is_upper { a.z } else { b.z });
        }
        for (&fdi, st) in &self.other_restorations {
            if case.restorations.get(&fdi).map(|u| u.is_diagnostic_waxup()).unwrap_or(false) {
                let (a, b) = st.mesh.bounds();
                wax_extrema.push(if is_upper { a.z } else { b.z });
            }
        }
        if !wax_extrema.is_empty() {
            occ_ref_z = wax_extrema.iter().copied().sum::<f32>() / wax_extrema.len() as f32;
        }
        let occ_z = occ_ref_z + case.waxup_config.occlusal_plane_offset_z;

        let occ_meshes = if case.waxup_config.show_occlusal_plane {
            let p0 = Vec3::new(mid_x - hx, cy - hy, occ_z);
            let p1 = Vec3::new(mid_x + hx, cy - hy, occ_z);
            let p2 = Vec3::new(mid_x + hx, cy + hy, occ_z);
            let p3 = Vec3::new(mid_x - hx, cy + hy, occ_z);
            let mut quad = TriMeshData::new(vec![p0, p1, p2, p3], vec![[0, 1, 2], [0, 2, 3]]);
            quad.normals = vec![Vec3::Z; 4];
            let mut border = build_tube_mesh(&[p0, p1, p2, p3], 0.08, true, 6);
            border.merge_in_place(&build_tube_mesh(
                &[Vec3::new(mid_x - hx, cy, occ_z), Vec3::new(mid_x + hx, cy, occ_z)],
                0.055,
                false,
                6,
            ));
            border.merge_in_place(&build_tube_mesh(
                &[Vec3::new(mid_x, cy - hy, occ_z), Vec3::new(mid_x, cy + hy, occ_z)],
                0.055,
                false,
                6,
            ));
            Some((quad, border))
        } else {
            None
        };

        let mid_meshes = if case.waxup_config.show_midline_guide {
            let z0 = mn.z - 3.0;
            let z1 = mx.z + 3.0;
            let q0 = Vec3::new(mid_x, cy - hy, z0);
            let q1 = Vec3::new(mid_x, cy + hy, z0);
            let q2 = Vec3::new(mid_x, cy + hy, z1);
            let q3 = Vec3::new(mid_x, cy - hy, z1);
            let mut sheet = TriMeshData::new(vec![q0, q1, q2, q3], vec![[0, 1, 2], [0, 2, 3]]);
            sheet.normals = vec![Vec3::X; 4];
            let mut hairline = build_tube_mesh(&[q0, q1, q2, q3], 0.07, true, 6);
            // Highlight vertical facial/dental midline on both anterior & posterior edges
            hairline.merge_in_place(&build_tube_mesh(
                &[Vec3::new(mid_x, cy - hy, z0), Vec3::new(mid_x, cy - hy, z1)],
                0.11,
                false,
                8,
            ));
            Some((sheet, hairline))
        } else {
            None
        };

        (occ_meshes, mid_meshes)
    }

    fn occlusal_eval_axis_for(case: &DentalCase, fdi: i32) -> Vec3 {
        let is_upper = matches!(fdi / 10, 1 | 2);
        let vertical = if is_upper { Vec3::NEG_Z } else { Vec3::Z };
        if let Some(u) = case.restorations.get(&fdi) {
            if u.is_veneer() {
                return vertical;
            }
            let ax = Vec3::from_array(u.insertion_axis).normalize_or_zero();
            if ax.length_squared() > 0.25 {
                return ax;
            }
        }
        let active_ax = Vec3::from_array(case.insertion_axis).normalize_or_zero();
        if active_ax.length_squared() > 0.25 {
            active_ax
        } else {
            vertical
        }
    }

    /// Recomputes live occlusal clearance scalars against `ant_mesh` (in memory even when hidden)
    /// when `ClinicalAnalysisMode::Proximity` is active. Respects `AnalysisScope`.
    pub fn refresh_occlusal_heatmap_if_needed(&mut self, case: &DentalCase) {
        if self.clinical_analysis != ClinicalAnalysisMode::Proximity || !self.occlusal_map_dirty {
            return;
        }
        if self.ant_collider.is_none() {
            if let Some((ant, _)) = &self.ant_mesh {
                self.ant_collider = MeshCollider::from_mesh(ant);
            }
        }
        let Some(ant_col) = self.ant_collider.as_ref() else {
            self.occlusal_map_dirty = false;
            return;
        };
        let active_ax = Self::occlusal_eval_axis_for(case, case.tooth_number);
        if let Some((crown, rev)) = &mut self.crown_mesh {
            crown.occlusal_clearance_mm = SmartToolsEngine::compute_occlusal_clearances_with_ant_collider(
                crown,
                ant_col,
                active_ax,
            );
            self.next_rev += 1;
            *rev = self.next_rev;
        }
        if self.analysis_scope == AnalysisScope::AllRestorations {
            let other_fdis: Vec<i32> = self.other_restorations.keys().copied().collect();
            for fdi in other_fdis {
                let uax = Self::occlusal_eval_axis_for(case, fdi);
                if let Some(st) = self.other_restorations.get_mut(&fdi) {
                    st.mesh.occlusal_clearance_mm =
                        SmartToolsEngine::compute_occlusal_clearances_with_ant_collider(
                            &st.mesh,
                            ant_col,
                            uax,
                        );
                    self.next_rev += 1;
                    st.rev = self.next_rev;
                }
            }
        }
        self.occlusal_map_dirty = false;
    }

    /// Ensures wall-thickness scalars are populated for `ClinicalAnalysisMode::Thickness`.
    pub fn refresh_thickness_heatmap_if_needed(&mut self) {
        if self.clinical_analysis != ClinicalAnalysisMode::Thickness || !self.thickness_map_dirty {
            return;
        }
        if let Some((crown, rev)) = &mut self.crown_mesh {
            if SmartToolsEngine::ensure_mesh_thickness_scalars(crown) {
                self.next_rev += 1;
                *rev = self.next_rev;
            }
        }
        if self.analysis_scope == AnalysisScope::AllRestorations {
            let other_fdis: Vec<i32> = self.other_restorations.keys().copied().collect();
            for fdi in other_fdis {
                if let Some(st) = self.other_restorations.get_mut(&fdi) {
                    if SmartToolsEngine::ensure_mesh_thickness_scalars(&mut st.mesh) {
                        self.next_rev += 1;
                        st.rev = self.next_rev;
                    }
                }
            }
        }
        self.thickness_map_dirty = false;
    }

    pub fn refresh_clinical_maps_if_needed(&mut self, case: &DentalCase) {
        self.refresh_occlusal_heatmap_if_needed(case);
        self.refresh_thickness_heatmap_if_needed();
    }

    /// Calcula una malla inicial de póntico posicionada exactamente en el espacio edéntulo entre sus pilares.
    fn place_pontic_world(
        &self,
        fdi: i32,
        case: &DentalCase,
        library_manager: &ToothLibraryManager,
        placed_cache: &BTreeMap<i32, TriMeshData>,
        same_arch_prep: Option<&TriMeshData>,
        same_arch_ant: Option<&TriMeshData>,
    ) -> TriMeshData {
        let unit = case.restorations.get(&fdi).cloned().unwrap_or_default();
        let lib_tooth = library_manager.load_tooth_mesh(&unit.design_params.library_id, fdi);
        let ax = Vec3::from_array(unit.insertion_axis);
        let (u, v, _) = build_orthonormal_basis(ax);

        // Buscar centros de pilares conectados o vecinos en el mismo arco
        let mut neigh_pts: Vec<Vec3> = Vec::new();
        for &nb in &unit.connected_to {
            if let Some(m) = placed_cache.get(&nb) {
                neigh_pts.push(m.center());
            } else if let Some(nu) = case.restorations.get(&nb) {
                if !nu.margin_points.is_empty() {
                    let c = nu.margin_points.iter().map(|p| Vec3::from_array(*p)).sum::<Vec3>()
                        / nu.margin_points.len() as f32;
                    neigh_pts.push(c);
                }
            }
        }
        if neigh_pts.is_empty() {
            for (&ofdi, m) in placed_cache {
                if ofdi != fdi && Self::unit_arch(ofdi) == Self::unit_arch(fdi) {
                    neigh_pts.push(m.center());
                }
            }
        }
        let origin = if !neigh_pts.is_empty() {
            let c = neigh_pts.iter().copied().sum::<Vec3>() / neigh_pts.len() as f32;
            // Ajustar altura cervical cerca del margen de vecinos o superficie de reborde
            if let Some(prep) = same_arch_prep {
                if let Some(col) = MeshCollider::from_mesh(prep) {
                    col.project_point(c)
                } else {
                    c
                }
            } else {
                c
            }
        } else {
            same_arch_prep.map(|m| m.center()).unwrap_or(Vec3::ZERO)
        };

        let synthetic_ring: Vec<Vec3> = (0..16)
            .map(|i| {
                let ang = 2.0 * PI * (i as f32) / 16.0;
                origin + u * (4.1 * ang.cos()) + v * (3.7 * ang.sin())
            })
            .collect();

        let placed = CrownDesigner::place_library_tooth_world(
            &lib_tooth,
            &synthetic_ring,
            ax,
            &unit.design_params,
            same_arch_prep,
            same_arch_ant,
        );
        ensure_pontic_closed(&placed)
    }

    fn load_arches_for_active(&mut self, case: &DentalCase, case_manager: &CaseManager) {
        if let Some(p) = case_manager.get_design_scan_path(case, &case.prep_arch) {
            if let Ok(m) = TriMeshData::load_from_path(&p) {
                let rev = self.bump();
                self.prep_mesh = Some((m, rev));
            }
        } else {
            self.prep_mesh = None;
        }

        if let Some(p) = case_manager.get_design_scan_path(case, case.get_antagonist_arch()) {
            if let Ok(m) = TriMeshData::load_from_path(&p) {
                let col = MeshCollider::from_mesh(&m);
                let rev = self.bump();
                self.ant_mesh = Some((m, rev));
                self.ant_collider = col;
                self.occlusal_map_dirty = true;
            }
        } else {
            self.ant_mesh = None;
            self.ant_collider = None;
        }
    }

    /// Carga simultáneamente TODAS las restauraciones de la orden (coronas, pilares, carillas y pónticos)
    /// en el visor OpenGL del Módulo 4 y construye sus conectores activos.
    pub fn load_all_restorations(
        &mut self,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        library_manager: &ToothLibraryManager,
    ) {
        self.loaded_case_id = Some(case.case_id.clone());
        self.loaded_tooth_fdi = Some(case.tooth_number);
        self.loaded_margin_sig = Self::compute_margin_sig(case);
        self.loaded_order_sig = Self::compute_order_sig(case);
        self.smart_occ_clearance_mm = case.design_params.occlusal_contact_offset_mm;
        self.smart_prox_clearance_mm = case.design_params.proximal_contact_offset_mm;

        self.load_arches_for_active(case, case_manager);

        let mand_mesh = case_manager
            .get_design_scan_path(case, "mandible")
            .and_then(|p| TriMeshData::load_from_path(&p).ok());
        let max_mesh = case_manager
            .get_design_scan_path(case, "maxilla")
            .and_then(|p| TriMeshData::load_from_path(&p).ok());

        let case_dir = case_manager.get_case_dir(&case.case_id);
        let mut built_map: BTreeMap<i32, (TriMeshData, Option<TriMeshData>, Option<TriMeshData>, bool)> =
            BTreeMap::new();

        // Pasada 1: Cargar STLs guardados en disco y colocar primero todos los pilares / individuales
        let fdi_order: Vec<i32> = {
            let mut non_pontics: Vec<i32> = case
                .restorations
                .iter()
                .filter(|(_, u)| !u.is_pontic())
                .map(|(&f, _)| f)
                .collect();
            let pontics: Vec<i32> = case
                .restorations
                .iter()
                .filter(|(_, u)| u.is_pontic())
                .map(|(&f, _)| f)
                .collect();
            non_pontics.extend(pontics);
            non_pontics
        };

        for fdi in fdi_order {
            let Some(unit) = case.restorations.get(&fdi).cloned() else {
                continue;
            };
            self.unit_visible.entry(fdi).or_insert(true);
            self.unit_opacity.entry(fdi).or_insert(self.default_op_restorations);

            let (same_prep, same_ant) = if Self::unit_arch(fdi) == "maxilla" {
                (max_mesh.as_ref(), mand_mesh.as_ref())
            } else {
                (mand_mesh.as_ref(), max_mesh.as_ref())
            };

            let disk_path = unit
                .crown_design_path
                .as_ref()
                .map(|rel| case_dir.join(rel))
                .filter(|p| p.exists());

            if let Some(cpath) = disk_path {
                if let Ok(mut loaded) = TriMeshData::load_from_path(&cpath) {
                    let (lmn, lmx) = loaded.bounds();
                    let lspan = lmx - lmn;
                    let max_unit_dim = lspan.x.max(lspan.y).max(lspan.z);
                    let stretched_corrupt = unit.requires_margin() && max_unit_dim > 24.0;
                    if stretched_corrupt {
                        let _ = std::fs::remove_file(&cpath);
                        if let Some(u_mut) = case.restorations.get_mut(&fdi) {
                            u_mut.crown_design_path = None;
                        }
                    } else {
                        if !unit.requires_margin() {
                            loaded = ensure_pontic_closed(&loaded);
                            loaded.is_external = vec![true; loaded.positions.len()];
                        } else {
                            let um: Vec<Vec3> = if unit.margin_points.len() >= 4 {
                                unit.margin_points.iter().map(|p| Vec3::from_array(*p)).collect()
                            } else if fdi == case.tooth_number && case.margin_points.len() >= 4 {
                                case.margin_points.iter().map(|p| Vec3::from_array(*p)).collect()
                            } else {
                                Vec::new()
                            };
                            Self::classify_external_vertices(&mut loaded, same_prep, &um);
                        }
                        built_map.insert(fdi, (loaded.clone(), Some(loaded.clone()), Some(loaded), true));
                        continue;
                    }
                }
            }

            if unit.is_diagnostic_waxup() {
                let wax_m = self.place_waxup_tooth_world(
                    fdi,
                    case,
                    library_manager,
                    same_prep,
                    same_ant,
                );
                let unit_rel = format!("design/crown_{}_designed.stl", fdi);
                let _ = wax_m.save_stl_binary(&case_dir.join(&unit_rel));
                if let Some(u) = case.restorations.get_mut(&fdi) {
                    u.crown_design_path = Some(unit_rel);
                }
                built_map.insert(fdi, (wax_m.clone(), Some(wax_m.clone()), Some(wax_m), true));
            } else if unit.is_pontic() {
                let placed_only: BTreeMap<i32, TriMeshData> =
                    built_map.iter().map(|(&k, v)| (k, v.0.clone())).collect();
                let pontic_m = self.place_pontic_world(
                    fdi,
                    case,
                    library_manager,
                    &placed_only,
                    same_prep,
                    same_ant,
                );
                // Guardar póntico inicial en disco para que Etapa 5 lo tenga listo
                let unit_rel = format!("design/crown_{}_designed.stl", fdi);
                let _ = pontic_m.save_stl_binary(&case_dir.join(&unit_rel));
                if let Some(u) = case.restorations.get_mut(&fdi) {
                    u.crown_design_path = Some(unit_rel);
                }
                built_map.insert(fdi, (pontic_m.clone(), Some(pontic_m.clone()), Some(pontic_m), true));
            } else {
                let lib_tooth = if fdi == case.tooth_number {
                    if let Some(ov) = &self.custom_override_mesh {
                        ov.clone()
                    } else {
                        library_manager.load_tooth_mesh(&unit.design_params.library_id, fdi)
                    }
                } else {
                    library_manager.load_tooth_mesh(&unit.design_params.library_id, fdi)
                };
                let um: Vec<Vec3> = if unit.margin_points.len() >= 4 {
                    unit.margin_points.iter().map(|p| Vec3::from_array(*p)).collect()
                } else if fdi == case.tooth_number && case.margin_points.len() >= 4 {
                    if let Some(u_mut) = case.restorations.get_mut(&fdi) {
                        u_mut.margin_points = case.margin_points.clone();
                        u_mut.margin_control_points = case.margin_control_points.clone();
                    }
                    case.margin_points.iter().map(|p| Vec3::from_array(*p)).collect()
                } else {
                    Vec::new()
                };
                let uax = Vec3::from_array(unit.insertion_axis);
                let placed = CrownDesigner::place_library_tooth_world(
                    &lib_tooth,
                    &um,
                    uax,
                    &unit.design_params,
                    same_prep,
                    same_ant,
                );
                built_map.insert(fdi, (placed.clone(), Some(placed.clone()), Some(placed), false));
            }
        }

        self.other_restorations.clear();
        self.crown_mesh = None;
        self.crown_collider = None;
        self.crown_ext_collider = None;
        self.base_generated_crown = None;
        self.positioned_source_mesh = None;

        for (fdi, (mesh, base_c, src_c, adapted)) in built_map {
            if fdi == case.tooth_number {
                self.base_generated_crown = base_c;
                self.positioned_source_mesh = src_c;
                self.is_adapted_to_margin = adapted;
                let ax = Vec3::from_array(case.insertion_axis);
                self.set_crown_mesh(mesh.clone(), ax);
                let audit = mesh.inspect_cam();
                self.audit_text = if adapted {
                    format!(
                        "{} #{}: ✔ {}\nDim: {:.1}×{:.1}×{:.1} mm | Vol: {:.1} mm³",
                        tr("Pieza", "Unit", "Dente"),
                        fdi,
                        tr("Lista", "Ready", "Pronto"),
                        audit.dims_mm.x, audit.dims_mm.y, audit.dims_mm.z, audit.volume_mm3
                    )
                } else {
                    format!(
                        "{} #{}: {}\n{}",
                        tr("Pieza", "Unit", "Dente"),
                        fdi,
                        tr("Colocación Libre (Gizmo)", "Free Placement (Gizmo)", "Posicionamento Livre (Gizmo)"),
                        tr("Posiciona y pulsa '★ Adaptar al Margen'.", "Position and click '★ Adapt to Margin'.", "Posicione e clique em '★ Adaptar ao Término'.")
                    )
                };
            } else {
                let col = MeshCollider::from_mesh(&mesh);
                let rev = self.bump();
                self.other_restorations.insert(
                    fdi,
                    OtherToothState {
                        mesh,
                        rev,
                        collider: col,
                        base_generated_crown: base_c,
                        positioned_source_mesh: src_c,
                        is_adapted_to_margin: adapted,
                    },
                );
            }
        }

        self.rebuild_auxiliary_shells(case);
        self.rebuild_connectors(case);
        self.occlusal_map_dirty = true;
        self.thickness_map_dirty = true;
        self.design_dirty_for_bridge = false;
        let _ = case_manager.save_case(case);
    }

    /// Cambia la pieza activa al clic sobre otro diente en 3D, fila del menú de transparencias o selector,
    /// conservando intacta la posición, esculpido y transparencia de todas las piezas en pantalla.
    pub fn switch_active_tooth(
        &mut self,
        target_fdi: i32,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        library_manager: &ToothLibraryManager,
    ) {
        if target_fdi == case.tooth_number {
            return;
        }
        self.active_handle = None;
        self.drag_start_crown = None;
        self.transform_session = None;
        self.drag_locked_rect = None;
        self.active_rot_angle_deg = None;
        self.morph_session = None;
        self.is_sculpting = false;
        self.last_sculpt_pt = None;
        self.stroke_adjacency = None;
        self.sculpt_cache = None;
        self.sculpt_dab_count = 0;
        self.hovered_handle = None;
        self.hover_cursor_3d = None;
        self.undo_stack.clear();
        self.redo_stack.clear();

        // Guardar pieza saliente en `other_restorations` y en disco si ya fue adaptada / póntico
        let old_fdi = case.tooth_number;
        if let Some((old_mesh, _)) = self.crown_mesh.take() {
            if self.is_adapted_to_margin {
                let case_dir = case_manager.get_case_dir(&case.case_id);
                let unit_rel = format!("design/crown_{}_designed.stl", old_fdi);
                let _ = old_mesh.save_stl_binary(&case_dir.join(&unit_rel));
                if let Some(u) = case.restorations.get_mut(&old_fdi) {
                    u.crown_design_path = Some(unit_rel);
                    u.design_params = case.design_params.clone();
                }
            }
            let rev = self.bump();
            let col = MeshCollider::from_mesh(&old_mesh);
            self.other_restorations.insert(
                old_fdi,
                OtherToothState {
                    mesh: old_mesh,
                    rev,
                    collider: col,
                    base_generated_crown: self.base_generated_crown.take(),
                    positioned_source_mesh: self.positioned_source_mesh.take(),
                    is_adapted_to_margin: self.is_adapted_to_margin,
                },
            );
        }

        let prev_arch = case.prep_arch.clone();
        case.set_active_tooth(target_fdi);
        Self::sync_lock_insertion_axis(case);
        if case.prep_arch != prev_arch {
            self.load_arches_for_active(case, case_manager);
        }
        self.loaded_tooth_fdi = Some(case.tooth_number);
        self.loaded_margin_sig = Self::compute_margin_sig(case);
        self.smart_occ_clearance_mm = case.design_params.occlusal_contact_offset_mm;
        self.smart_prox_clearance_mm = case.design_params.proximal_contact_offset_mm;

        if let Some(st) = self.other_restorations.remove(&target_fdi) {
            self.base_generated_crown = st.base_generated_crown;
            self.positioned_source_mesh = st.positioned_source_mesh;
            self.is_adapted_to_margin = st.is_adapted_to_margin;
            let ax = Vec3::from_array(case.insertion_axis);
            self.set_crown_mesh(st.mesh.clone(), ax);
            let audit = st.mesh.inspect_cam();
            self.audit_text = if self.is_adapted_to_margin {
                format!(
                    "{} #{}: ✔ {}\nDim: {:.1}×{:.1}×{:.1} mm | Vol: {:.1} mm³",
                    tr("Pieza", "Unit", "Dente"),
                    target_fdi,
                    tr("Activa", "Active", "Ativo"),
                    audit.dims_mm.x, audit.dims_mm.y, audit.dims_mm.z, audit.volume_mm3
                )
            } else {
                format!(
                    "{} #{}: {}\n{}",
                    tr("Pieza", "Unit", "Dente"),
                    target_fdi,
                    tr("Colocación Libre (Gizmo)", "Free Placement (Gizmo)", "Posicionamento Livre (Gizmo)"),
                    tr("Posiciona y pulsa '★ Adaptar al Margen'.", "Position and click '★ Adapt to Margin'.", "Posicione e clique em '★ Adaptar ao Término'.")
                )
            };
        } else {
            self.place_approximate_tooth(case, library_manager, false);
        }

        self.rebuild_auxiliary_shells(case);
        self.rebuild_connectors(case);
        self.occlusal_map_dirty = true;
        self.thickness_map_dirty = true;
        self.design_dirty_for_bridge = false;
        let _ = case_manager.save_case(case);
    }

    pub fn save_all_restorations(&mut self, case: &mut DentalCase, case_manager: &CaseManager) {
        self.save_active_crown(case, case_manager);
        let case_dir = case_manager.get_case_dir(&case.case_id);
        for (&fdi, st) in &self.other_restorations {
            let no_margin = case
                .restorations
                .get(&fdi)
                .map(|u| !u.requires_margin())
                .unwrap_or(false);
            if st.is_adapted_to_margin || no_margin {
                let unit_rel = format!("design/crown_{}_designed.stl", fdi);
                let _ = st.mesh.save_stl_binary(&case_dir.join(&unit_rel));
                if let Some(u) = case.restorations.get_mut(&fdi) {
                    u.crown_design_path = Some(unit_rel);
                }
            }
        }
        if self.design_dirty_for_bridge {
            let design_dir = case_dir.join("design");
            if let Ok(entries) = std::fs::read_dir(&design_dir) {
                for ent in entries.flatten() {
                    let p = ent.path();
                    if let Some(name) = p.file_name().and_then(|s| s.to_str()) {
                        if name.starts_with("bridge_") && name.ends_with("_final.stl") {
                            let _ = std::fs::remove_file(p);
                        }
                    }
                }
            }
            self.design_dirty_for_bridge = false;
        }
        let _ = case_manager.save_case(case);
    }

    pub fn rebuild_connectors(&mut self, case: &mut DentalCase) {
        case.sync_bridge_connectors();
        self.connectors.clear();
        let active_fdi = case.tooth_number;
        let ax = Vec3::from_array(case.insertion_axis);

        let get_mesh_and_col = |fdi: i32| -> (Option<&TriMeshData>, Option<&MeshCollider>) {
            if fdi == active_fdi {
                (
                    self.crown_mesh.as_ref().map(|(m, _)| m),
                    self.crown_collider.as_ref(),
                )
            } else {
                (
                    self.other_restorations.get(&fdi).map(|s| &s.mesh),
                    self.other_restorations.get(&fdi).and_then(|s| s.collider.as_ref()),
                )
            }
        };

        // Snapshot rápido de mallas reutilizando BVHs en memoria (cero reconstrucción por fotograma)
        let arch_ctr_opt = self.prep_mesh.as_ref().map(|(m, _)| m.center());
        let mut temp = Vec::with_capacity(case.bridge_connectors.len());
        for cfg in &case.bridge_connectors {
            if let ((Some(ma), col_a), (Some(mb), col_b)) =
                (get_mesh_and_col(cfg.tooth_a), get_mesh_and_col(cfg.tooth_b))
            {
                let frame = compute_connector_frame_with_colliders(ma, col_a, mb, col_b, ax, cfg);
                let arch_ctr = arch_ctr_opt.unwrap_or_else(|| {
                    let mid = 0.5 * (frame.tooth_a_center + frame.tooth_b_center);
                    mid - frame.v_bl * 8.0
                });
                let bl_sign = if (frame.base_center - arch_ctr).dot(frame.v_bl) >= 0.0 {
                    1.0_f32
                } else {
                    -1.0_f32
                };
                let preview_a = ProximalToothPreview::build(
                    ma,
                    frame.base_anchor_a,
                    frame.u_occ,
                    frame.v_bl,
                    frame.t_axis,
                    bl_sign,
                );
                let preview_b = ProximalToothPreview::build(
                    mb,
                    frame.base_anchor_b,
                    frame.u_occ,
                    frame.v_bl,
                    -frame.t_axis,
                    bl_sign,
                );
                let mesh = build_connector_mesh(&frame, cfg);
                let waist_ring = build_connector_waist_ring_3d(&frame, cfg);
                let (node_pts, center_pt) = control_node_positions_3d(&frame, cfg);
                let area_mm2 = compute_cross_section_area_mm2(cfg);
                let (height_mm, width_mm) = compute_profile_dimensions_mm(cfg);
                let min_a = case
                    .restorations
                    .get(&cfg.tooth_a)
                    .map(|u| u.design_params.connector_area_mm2)
                    .unwrap_or(9.0)
                    .max(
                        case.restorations
                            .get(&cfg.tooth_b)
                            .map(|u| u.design_params.connector_area_mm2)
                            .unwrap_or(9.0),
                    );
                temp.push((
                    cfg.tooth_a,
                    cfg.tooth_b,
                    frame,
                    bl_sign,
                    preview_a,
                    preview_b,
                    mesh,
                    waist_ring,
                    node_pts,
                    center_pt,
                    area_mm2,
                    min_a,
                    height_mm,
                    width_mm,
                ));
            }
        }

        for (tooth_a, tooth_b, frame, bl_sign, preview_a, preview_b, mesh, waist_ring, node_pts, center_pt, area_mm2, min_area_mm2, height_mm, width_mm) in temp {
            let rev = self.bump();
            let ring_a_3d = frame.ring_a_3d.clone();
            let ring_a_nodes = frame.ring_a_nodes;
            let anchor_a = frame.anchor_a;
            let ring_b_3d = frame.ring_b_3d.clone();
            let ring_b_nodes = frame.ring_b_nodes;
            let anchor_b = frame.anchor_b;
            self.connectors.push(ConnectorRuntime {
                tooth_a,
                tooth_b,
                frame,
                bl_sign,
                preview_a,
                preview_b,
                mesh,
                waist_ring,
                node_pts,
                center_pt,
                ring_a_3d,
                ring_a_nodes,
                anchor_a,
                ring_b_3d,
                ring_b_nodes,
                anchor_b,
                area_mm2,
                min_area_mm2,
                height_mm,
                width_mm,
                rev,
            });
        }
        if self.active_connector_idx >= self.connectors.len() {
            self.active_connector_idx = 0;
        }
        self.conn_overlay_rev = self.bump();
    }

    pub fn is_3shape_connector_dock_open(&self) -> bool {
        self.tool_mode == DesignToolMode::Connector
            && !self.connectors.is_empty()
            && self.show_3shape_connector_dock
    }

    fn unit_collider(&self, fdi: i32, active_fdi: i32) -> Option<&MeshCollider> {
        if fdi == active_fdi {
            self.crown_collider.as_ref()
        } else {
            self.other_restorations
                .get(&fdi)
                .and_then(|s| s.collider.as_ref())
        }
    }

    fn unit_mesh_and_rev(&self, fdi: i32, active_fdi: i32) -> Option<(&TriMeshData, u64)> {
        if fdi == active_fdi {
            self.crown_mesh.as_ref().map(|(m, r)| (m, *r))
        } else {
            self.other_restorations.get(&fdi).map(|s| (&s.mesh, s.rev))
        }
    }

    /// Encuadra y orienta la cámara 3D independiente de cualquiera de los 3 contenedores del conector:
    /// `pane_which = 1` (Diente A), `0` (Área de grosor mínimo central), `2` (Diente B).
    pub fn reset_connector_pane_camera(&mut self, ci: usize, pane_which: u8, active_fdi: i32) {
        let Some((tooth_a, tooth_b, fr)) = self
            .connectors
            .get(ci)
            .map(|c| (c.tooth_a, c.tooth_b, c.frame.clone()))
        else {
            return;
        };
        match pane_which {
            1 => {
                let (target, span) = if let Some((ma, _)) = self.unit_mesh_and_rev(tooth_a, active_fdi) {
                    let (mn, mx) = ma.bounds();
                    let ca = 0.5 * (mn + mx);
                    let t = fr.anchor_a
                        + fr.u_occ * (ca - fr.anchor_a).dot(fr.u_occ) * 0.65
                        + fr.v_bl * (ca - fr.anchor_a).dot(fr.v_bl) * 0.65;
                    (t, (mx - mn).length().max(8.0))
                } else {
                    (fr.anchor_a, 9.5)
                };
                self.conn_pane_cam_a.fov_deg = 30.0;
                self.conn_pane_cam_a.target = target;
                self.conn_pane_cam_a.distance =
                    (0.49 * span / (0.5 * 30.0_f32.to_radians()).tan()).clamp(11.0, 38.0);
                self.conn_pane_cam_a
                    .set_view_from_back_and_up(fr.t_axis, fr.u_occ);
            }
            0 => {
                self.conn_pane_cam_c.fov_deg = 30.0;
                self.conn_pane_cam_c.target = fr.center;
                self.conn_pane_cam_c.distance = 17.5;
                self.conn_pane_cam_c
                    .set_view_from_back_and_up(-fr.t_axis, fr.u_occ);
            }
            _ => {
                let (target, span) = if let Some((mb, _)) = self.unit_mesh_and_rev(tooth_b, active_fdi) {
                    let (mn, mx) = mb.bounds();
                    let cb = 0.5 * (mn + mx);
                    let t = fr.anchor_b
                        + fr.u_occ * (cb - fr.anchor_b).dot(fr.u_occ) * 0.65
                        + fr.v_bl * (cb - fr.anchor_b).dot(fr.v_bl) * 0.65;
                    (t, (mx - mn).length().max(8.0))
                } else {
                    (fr.anchor_b, 9.5)
                };
                self.conn_pane_cam_b.fov_deg = 30.0;
                self.conn_pane_cam_b.target = target;
                self.conn_pane_cam_b.distance =
                    (0.49 * span / (0.5 * 30.0_f32.to_radians()).tan()).clamp(11.0, 38.0);
                self.conn_pane_cam_b
                    .set_view_from_back_and_up(-fr.t_axis, fr.u_occ);
            }
        }
    }

    /// Updates any of the 27 connector control nodes (`0..=26`) from a world-space target point `hit_w`.
    pub fn apply_connector_node_drag_world(
        &mut self,
        ci: usize,
        ni: usize,
        hit_w: Vec3,
        case: &mut DentalCase,
    ) -> bool {
        let Some(fr) = self.connectors.get(ci).map(|c| c.frame.clone()) else {
            return false;
        };
        let Some(cfg) = case.bridge_connectors.get_mut(ci) else {
            return false;
        };
        let eff_sc = |raw: f32| if raw <= 0.01 { 1.0 } else { raw.clamp(0.55, 1.85) };

        if ni == 8 {
            let off = (hit_w - fr.base_center).clamp_length_max(5.5);
            cfg.center_offset = off.to_array();
        } else if ni < 8 {
            cfg.ensure_free_profile_nodes_initialized();
            let sc = eff_sc(cfg.thickness_scale);
            let rel = (hit_w - fr.center) / sc;
            let mut v2 = glam::Vec2::new(rel.dot(fr.u_occ), rel.dot(fr.v_bl));
            let len = v2.length();
            if len > 6.0 {
                v2 = v2 / len * 6.0;
            } else if len < 0.35 {
                v2 = v2.normalize_or_zero() * 0.35;
            }
            cfg.profile_nodes_2d[ni] = [v2.x, v2.y];
            cfg.profile_radii_mm[ni] = v2.length().clamp(0.45, 5.8);
        } else if ni == 17 {
            let off = (hit_w - fr.base_anchor_a).clamp_length_max(7.5);
            cfg.attach_a_offset = off.to_array();
        } else if ni < 17 {
            cfg.ensure_free_attach_nodes_initialized();
            let k = ni - 9;
            let sc = (eff_sc(cfg.attach_a_scale) * eff_sc(cfg.thickness_scale)).clamp(0.45, 2.50);
            let rel = (hit_w - fr.anchor_a) / sc;
            let mut loc = Vec3::new(rel.dot(fr.u_occ), rel.dot(fr.v_bl), rel.dot(fr.t_axis));
            let len = loc.length();
            if len > 7.5 {
                loc = loc / len * 7.5;
            } else if len < 0.30 {
                loc = loc.normalize_or_zero() * 0.30;
            }
            cfg.attach_a_nodes_local[k] = loc.to_array();
            cfg.attach_a_radii_mm[k] = loc.x.hypot(loc.y).clamp(0.45, 5.8);
        } else if ni == 26 {
            let off = (hit_w - fr.base_anchor_b).clamp_length_max(7.5);
            cfg.attach_b_offset = off.to_array();
        } else if ni < 26 {
            cfg.ensure_free_attach_nodes_initialized();
            let k = ni - 18;
            let sc = (eff_sc(cfg.attach_b_scale) * eff_sc(cfg.thickness_scale)).clamp(0.45, 2.50);
            let rel = (hit_w - fr.anchor_b) / sc;
            let mut loc = Vec3::new(rel.dot(fr.u_occ), rel.dot(fr.v_bl), rel.dot(-fr.t_axis));
            let len = loc.length();
            if len > 7.5 {
                loc = loc / len * 7.5;
            } else if len < 0.30 {
                loc = loc.normalize_or_zero() * 0.30;
            }
            cfg.attach_b_nodes_local[k] = loc.to_array();
            cfg.attach_b_radii_mm[k] = loc.x.hypot(loc.y).clamp(0.45, 5.8);
        } else {
            return false;
        }
        self.design_dirty_for_bridge = true;
        self.rebuild_connectors(case);
        true
    }

    /// Updates a connector control node (`0..=26`) from 2D `(x_facial_mm, y_occ_mm)` coordinates
    /// in the 3Shape 3-pane inspector, projecting attachment rings smoothly onto Tooth A/B's proximal wall.
    pub fn apply_connector_2d_node_drag(
        &mut self,
        ci: usize,
        ni: usize,
        p_2d: Vec2,
        case: &mut DentalCase,
    ) -> bool {
        let Some((tooth_a, tooth_b, bl_sign, fr)) = self
            .connectors
            .get(ci)
            .map(|c| (c.tooth_a, c.tooth_b, c.bl_sign, c.frame.clone()))
        else {
            return false;
        };
        let dx = p_2d.x * bl_sign;
        let dy = p_2d.y;
        let hit_w = if ni <= 8 {
            fr.base_center + fr.u_occ * dy + fr.v_bl * dx
        } else if ni <= 17 {
            let raw = fr.base_anchor_a + fr.u_occ * dy + fr.v_bl * dx;
            if let Some(col) = self.unit_collider(tooth_a, case.tooth_number) {
                col.cast_ray(raw + fr.t_axis * 4.5, -fr.t_axis, 10.0)
                    .map(|(_, h)| h)
                    .unwrap_or_else(|| col.project_point(raw))
            } else {
                raw
            }
        } else {
            let raw = fr.base_anchor_b + fr.u_occ * dy + fr.v_bl * dx;
            if let Some(col) = self.unit_collider(tooth_b, case.tooth_number) {
                col.cast_ray(raw - fr.t_axis * 4.5, fr.t_axis, 10.0)
                    .map(|(_, h)| h)
                    .unwrap_or_else(|| col.project_point(raw))
            } else {
                raw
            }
        };
        self.apply_connector_node_drag_world(ci, ni, hit_w, case)
    }

    /// Copies the Tooth A proximal attachment contour (`nodes`, `radii`, `scale`, `(u_occ, v_bl)` offset)
    /// onto Tooth B (`Copiar ->` in the 3Shape inspector).
    pub fn copy_connector_attachment_a_to_b(
        &mut self,
        ci: usize,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) -> bool {
        let Some(fr) = self.connectors.get(ci).map(|c| c.frame.clone()) else {
            return false;
        };
        if ci >= case.bridge_connectors.len() {
            return false;
        }
        self.push_undo(case);
        if let Some(cfg) = case.bridge_connectors.get_mut(ci) {
            cfg.ensure_free_attach_nodes_initialized();
            cfg.attach_b_nodes_local = cfg.attach_a_nodes_local;
            cfg.attach_b_radii_mm = cfg.attach_a_radii_mm;
            cfg.attach_b_scale = cfg.attach_a_scale;
            let off_a = Vec3::from_array(cfg.attach_a_offset);
            let shifted = fr.u_occ * off_a.dot(fr.u_occ) + fr.v_bl * off_a.dot(fr.v_bl);
            cfg.attach_b_offset = shifted.to_array();
        }
        self.design_dirty_for_bridge = true;
        self.rebuild_connectors(case);
        let _ = case_manager.save_case(case);
        true
    }

    /// Copies the Tooth B proximal attachment contour (`nodes`, `radii`, `scale`, `(u_occ, v_bl)` offset)
    /// onto Tooth A (`<- Copiar` in the 3Shape inspector).
    pub fn copy_connector_attachment_b_to_a(
        &mut self,
        ci: usize,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) -> bool {
        let Some(fr) = self.connectors.get(ci).map(|c| c.frame.clone()) else {
            return false;
        };
        if ci >= case.bridge_connectors.len() {
            return false;
        }
        self.push_undo(case);
        if let Some(cfg) = case.bridge_connectors.get_mut(ci) {
            cfg.ensure_free_attach_nodes_initialized();
            cfg.attach_a_nodes_local = cfg.attach_b_nodes_local;
            cfg.attach_a_radii_mm = cfg.attach_b_radii_mm;
            cfg.attach_a_scale = cfg.attach_b_scale;
            let off_b = Vec3::from_array(cfg.attach_b_offset);
            let shifted = fr.u_occ * off_b.dot(fr.u_occ) + fr.v_bl * off_b.dot(fr.v_bl);
            cfg.attach_a_offset = shifted.to_array();
        }
        self.design_dirty_for_bridge = true;
        self.rebuild_connectors(case);
        let _ = case_manager.save_case(case);
        true
    }

    /// Resets one ring (`0` = Waist, `1` = Tooth A, `2` = Tooth B) back to its default elliptical preset.
    pub fn reset_connector_ring(
        &mut self,
        ci: usize,
        which: u8,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) -> bool {
        let Some(min_req) = self.connectors.get(ci).map(|c| c.min_area_mm2) else {
            return false;
        };
        if ci >= case.bridge_connectors.len() {
            return false;
        }
        self.push_undo(case);
        if let Some(cfg) = case.bridge_connectors.get_mut(ci) {
            let def = BridgeConnectorConfig::for_pair_and_area(cfg.tooth_a, cfg.tooth_b, min_req);
            match which {
                0 => {
                    cfg.center_offset = def.center_offset;
                    cfg.profile_radii_mm = def.profile_radii_mm;
                    cfg.profile_nodes_2d = def.profile_nodes_2d;
                    cfg.thickness_scale = def.thickness_scale;
                }
                1 => {
                    cfg.attach_a_offset = def.attach_a_offset;
                    cfg.attach_a_radii_mm = def.attach_a_radii_mm;
                    cfg.attach_a_nodes_local = def.attach_a_nodes_local;
                    cfg.attach_a_scale = def.attach_a_scale;
                }
                _ => {
                    cfg.attach_b_offset = def.attach_b_offset;
                    cfg.attach_b_radii_mm = def.attach_b_radii_mm;
                    cfg.attach_b_nodes_local = def.attach_b_nodes_local;
                    cfg.attach_b_scale = def.attach_b_scale;
                }
            }
        }
        self.design_dirty_for_bridge = true;
        self.rebuild_connectors(case);
        let _ = case_manager.save_case(case);
        true
    }

    fn capture_undo_snapshot(&self, case: &DentalCase) -> Option<DesignUndoSnapshot> {
        let (crown, _) = self.crown_mesh.as_ref()?;
        let other_meshes = if case.has_diagnostic_waxup()
            && (case.waxup_config.chain_mode || case.waxup_config.bilateral_symmetry)
        {
            self.other_restorations
                .iter()
                .map(|(&k, st)| (k, st.mesh.clone()))
                .collect()
        } else {
            BTreeMap::new()
        };
        Some(DesignUndoSnapshot {
            crown_mesh: crown.clone(),
            base_crown: self.base_generated_crown.clone(),
            positioned_source: self.positioned_source_mesh.clone(),
            is_adapted: self.is_adapted_to_margin,
            params: case.design_params.clone(),
            other_meshes,
            bridge_connectors: case.bridge_connectors.clone(),
        })
    }

    fn apply_design_snapshot(
        &mut self,
        snap: DesignUndoSnapshot,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) {
        case.design_params = snap.params;
        case.bridge_connectors = snap.bridge_connectors;
        self.is_adapted_to_margin = snap.is_adapted;
        self.base_generated_crown = snap.base_crown;
        self.positioned_source_mesh = snap.positioned_source;
        let ax = Vec3::from_array(case.insertion_axis);
        self.set_crown_mesh(snap.crown_mesh, ax);
        for (ofdi, omesh) in snap.other_meshes {
            let r = self.bump();
            let col = MeshCollider::from_mesh(&omesh);
            if let Some(st) = self.other_restorations.get_mut(&ofdi) {
                st.mesh = omesh.clone();
                st.rev = r;
                st.collider = col;
                st.base_generated_crown = Some(omesh.clone());
                st.positioned_source_mesh = Some(omesh);
            }
        }
        self.rebuild_auxiliary_shells(case);
        self.rebuild_connectors(case);
        self.design_dirty_for_bridge = true;
        if self.is_adapted_to_margin {
            self.save_all_restorations(case, case_manager);
        } else {
            let _ = case_manager.save_case(case);
            self.audit_text = format!(
                "{} #{}: {}",
                tr("Pieza", "Unit", "Dente"),
                case.tooth_number,
                tr("Colocación Libre (Gizmo, sin sellar aún)", "Free Placement (Gizmo, not adapted yet)", "Posicionamento Livre (Gizmo, ainda não adaptado)")
            );
        }
    }

    fn push_undo(&mut self, case: &DentalCase) {
        self.design_dirty_for_bridge = true;
        if let Some(snap) = self.capture_undo_snapshot(case) {
            self.undo_stack.push(snap);
            if self.undo_stack.len() > 25 {
                self.undo_stack.remove(0);
            }
            self.redo_stack.clear();
        }
    }

    pub fn undo(&mut self, case: &mut DentalCase, case_manager: &CaseManager) -> bool {
        let Some(snap) = self.undo_stack.pop() else {
            return false;
        };
        if let Some(cur) = self.capture_undo_snapshot(case) {
            self.redo_stack.push(cur);
            if self.redo_stack.len() > 25 {
                self.redo_stack.remove(0);
            }
        }
        self.apply_design_snapshot(snap, case, case_manager);
        true
    }

    pub fn redo(&mut self, case: &mut DentalCase, case_manager: &CaseManager) -> bool {
        let Some(snap) = self.redo_stack.pop() else {
            return false;
        };
        if let Some(cur) = self.capture_undo_snapshot(case) {
            self.undo_stack.push(cur);
            if self.undo_stack.len() > 25 {
                self.undo_stack.remove(0);
            }
        }
        self.apply_design_snapshot(snap, case, case_manager);
        true
    }

    pub fn rebuild_auxiliary_shells(&mut self, case: &DentalCase) {
        if case
            .get_active_unit()
            .map(|u| !u.requires_margin())
            .unwrap_or(false)
        {
            self.cement_spacer_mesh = None;
            self.min_thickness_mesh = None;
            self.die_audit = DieInterfaceAudit {
                valid_for_production: true,
                ..Default::default()
            };
            return;
        }
        let margin = Self::margin_vec3(case);
        let ax = Vec3::from_array(case.insertion_axis);
        let mut eff_params = case.design_params.clone();
        eff_params.lock_insertion_axis = Self::is_unit_axis_locked(case, case.tooth_number);
        if let Some((prep, _)) = &self.prep_mesh {
            if margin.len() >= 8 {
                if let Some((cem, min_t, audit)) = CrownDesigner::generate_auxiliary_shells(
                    prep,
                    &margin,
                    ax,
                    &eff_params,
                ) {
                    let r1 = self.bump();
                    let r2 = self.bump();
                    self.cement_spacer_mesh = Some((cem, r1));
                    self.min_thickness_mesh = Some((min_t, r2));
                    self.die_audit = audit;
                }
            } else {
                self.cement_spacer_mesh = None;
                self.min_thickness_mesh = None;
                self.die_audit = DieInterfaceAudit {
                    valid_for_production: false,
                    warning_message: format!(
                        "{} #{} {}",
                        tr("Falta trazar la línea de margen para la pieza", "Margin line missing for unit", "Falta traçar a linha de término para o dente"),
                        case.tooth_number,
                        tr("en Etapa 3.", "in Stage 3.", "na Etapa 3.")
                    ),
                    ..Default::default()
                };
            }
        }
    }

    pub fn place_approximate_tooth(
        &mut self,
        case: &mut DentalCase,
        library_manager: &ToothLibraryManager,
        record_undo: bool,
    ) {
        if record_undo {
            self.push_undo(case);
        }
        let is_waxup = case
            .get_active_unit()
            .map(|u| u.is_diagnostic_waxup())
            .unwrap_or(false);
        if is_waxup {
            let placed = self.place_waxup_tooth_world(
                case.tooth_number,
                case,
                library_manager,
                self.prep_mesh.as_ref().map(|(m, _)| m),
                self.ant_mesh.as_ref().map(|(m, _)| m),
            );
            self.base_generated_crown = Some(placed.clone());
            self.positioned_source_mesh = Some(placed.clone());
            self.is_adapted_to_margin = true;
            let ax = Vec3::from_array(case.insertion_axis);
            self.set_crown_mesh(placed, ax);
            if case.waxup_config.chain_mode {
                let other_fdis: Vec<i32> = self.other_restorations.keys().copied().collect();
                for ofdi in other_fdis {
                    let is_ow = case
                        .restorations
                        .get(&ofdi)
                        .map(|u| u.is_diagnostic_waxup())
                        .unwrap_or(false);
                    if is_ow {
                        let ow_placed = self.place_waxup_tooth_world(
                            ofdi,
                            case,
                            library_manager,
                            self.prep_mesh.as_ref().map(|(m, _)| m),
                            self.ant_mesh.as_ref().map(|(m, _)| m),
                        );
                        let rev = self.bump();
                        let col = MeshCollider::from_mesh(&ow_placed);
                        if let Some(st) = self.other_restorations.get_mut(&ofdi) {
                            st.mesh = ow_placed.clone();
                            st.rev = rev;
                            st.collider = col;
                            st.base_generated_crown = Some(ow_placed.clone());
                            st.positioned_source_mesh = Some(ow_placed);
                            st.is_adapted_to_margin = true;
                        }
                    }
                }
            }
            self.rebuild_auxiliary_shells(case);
            self.rebuild_connectors(case);
            self.audit_text = format!(
                "{} #{} ({}): ✔ {}\n{}",
                tr("Pieza", "Unit", "Dente"),
                case.tooth_number,
                tr("Encerado de Diagnóstico", "Diagnostic Wax-Up", "Enceramento Diagnóstico"),
                tr("Sólido Watertight", "Watertight Solid", "Sólido Watertight"),
                tr(
                    "Esculpido 100% libre, Cadena de Arco y Simetría listos.",
                    "100% free sculpting, Arch Chain & Bilateral Symmetry ready.",
                    "Escultura 100% livre, Cadeia de Arco e Simetria prontas.",
                )
            );
            return;
        }

        let is_pontic = case.get_active_unit().map(|u| u.is_pontic()).unwrap_or(false);
        if is_pontic {
            let cache: BTreeMap<i32, TriMeshData> = self
                .other_restorations
                .iter()
                .map(|(&k, st)| (k, st.mesh.clone()))
                .collect();
            let placed = self.place_pontic_world(
                case.tooth_number,
                case,
                library_manager,
                &cache,
                self.prep_mesh.as_ref().map(|(m, _)| m),
                self.ant_mesh.as_ref().map(|(m, _)| m),
            );
            self.base_generated_crown = Some(placed.clone());
            self.positioned_source_mesh = Some(placed.clone());
            self.is_adapted_to_margin = true;
            let ax = Vec3::from_array(case.insertion_axis);
            self.set_crown_mesh(placed, ax);
            self.rebuild_auxiliary_shells(case);
            self.rebuild_connectors(case);
            self.design_dirty_for_bridge = true;
            self.audit_text = format!(
                "{} #{} ({}): ✔ {}\n{}",
                tr("Pieza", "Unit", "Dente"),
                case.tooth_number,
                tr("Póntico de Puente", "Bridge Pontic", "Pôntico de Ponte"),
                tr("Sólido Watertight", "Watertight Solid", "Sólido Watertight"),
                tr("Ajusta su forma y los conectores con las piezas vecinas.", "Sculpt shape and adjust bridge connectors.", "Ajuste a forma e os conectores com os dentes vizinhos.")
            );
            return;
        }

        let lib_tooth = if let Some(ov) = &self.custom_override_mesh {
            ov.clone()
        } else {
            library_manager.load_tooth_mesh(&case.design_params.library_id, case.tooth_number)
        };
        let margin = Self::margin_vec3(case);
        let ax = Vec3::from_array(case.insertion_axis);
        let placed = CrownDesigner::place_library_tooth_world(
            &lib_tooth,
            &margin,
            ax,
            &case.design_params,
            self.prep_mesh.as_ref().map(|(m, _)| m),
            self.ant_mesh.as_ref().map(|(m, _)| m),
        );
        self.base_generated_crown = Some(placed.clone());
        self.positioned_source_mesh = Some(placed.clone());
        self.is_adapted_to_margin = false;
        self.set_crown_mesh(placed, ax);
        self.rebuild_auxiliary_shells(case);
        self.rebuild_connectors(case);
        self.design_dirty_for_bridge = true;
        self.audit_text = format!(
            "{} #{}: {}\n{}",
            tr("Pieza", "Unit", "Dente"),
            case.tooth_number,
            tr("Colocación Libre (Gizmo)", "Free Placement (Gizmo)", "Posicionamento Livre (Gizmo)"),
            tr("Posiciona, moldea o esculpe y pulsa '★ Adaptar al Margen'.", "Position, morph or sculpt and click '★ Adapt to Margin'.", "Posicione, molde ou esculpa e clique em '★ Adaptar ao Término'.")
        );
    }

    pub fn generate_crown_now(
        &mut self,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        library_manager: &ToothLibraryManager,
    ) -> Result<(), String> {
        if case
            .get_active_unit()
            .map(|u| !u.requires_margin())
            .unwrap_or(false)
        {
            if let Some((cur, _)) = self.crown_mesh.take() {
                if self.crown_mesh.is_none() {
                    let mut closed = ensure_pontic_closed(&cur);
                    closed.is_external = vec![true; closed.positions.len()];
                    let ax = Vec3::from_array(case.insertion_axis);
                    self.base_generated_crown = Some(closed.clone());
                    self.is_adapted_to_margin = true;
                    self.set_crown_mesh(closed, ax);
                }
            }
            self.rebuild_connectors(case);
            self.save_all_restorations(case, case_manager);
            return Ok(());
        }

        let Some((prep, _)) = self.prep_mesh.as_ref().cloned() else {
            return Err("No hay malla de preparación cargada.".to_string());
        };
        let margin = Self::margin_vec3(case);
        if margin.len() < 8 {
            return Err(format!("Define primero la línea de margen de #{} en el Módulo 3.", case.tooth_number));
        }

        if self.crown_mesh.is_some() {
            self.push_undo(case);
        }
        Self::sync_lock_insertion_axis(case);
        let ax = Vec3::from_array(case.insertion_axis);

        let m_ctr = margin.iter().copied().sum::<Vec3>() / margin.len() as f32;
        let ax_n = ax.normalize_or_zero();
        let m_rad = margin
            .iter()
            .map(|&p| {
                let d = p - m_ctr;
                (d - ax_n * d.dot(ax_n)).length()
            })
            .fold(2.5_f32, f32::max);
        let is_stranded_off_die = |m: &TriMeshData| -> bool {
            let d = m.center() - m_ctr;
            let lat = (d - ax_n * d.dot(ax_n)).length();
            lat > (m_rad * 1.45).max(5.5)
        };

        let source_tooth = if !self.is_adapted_to_margin {
            if let Some((cur, _)) = &self.crown_mesh {
                if !is_stranded_off_die(cur) {
                    self.positioned_source_mesh = Some(cur.clone());
                    cur.clone()
                } else {
                    let lib_tooth = if let Some(ov) = &self.custom_override_mesh {
                        ov.clone()
                    } else {
                        library_manager.load_tooth_mesh(&case.design_params.library_id, case.tooth_number)
                    };
                    let re_placed = CrownDesigner::place_library_tooth_world(
                        &lib_tooth,
                        &margin,
                        ax,
                        &case.design_params,
                        Some(&prep),
                        self.ant_mesh.as_ref().map(|(m, _)| m),
                    );
                    self.positioned_source_mesh = Some(re_placed.clone());
                    re_placed
                }
            } else {
                let lib_tooth = if let Some(ov) = &self.custom_override_mesh {
                    ov.clone()
                } else {
                    library_manager.load_tooth_mesh(&case.design_params.library_id, case.tooth_number)
                };
                CrownDesigner::place_library_tooth_world(
                    &lib_tooth,
                    &margin,
                    ax,
                    &case.design_params,
                    Some(&prep),
                    self.ant_mesh.as_ref().map(|(m, _)| m),
                )
            }
        } else if let Some(src) = &self.positioned_source_mesh {
            src.clone()
        } else if let Some((cur, _)) = &self.crown_mesh {
            cur.clone()
        } else {
            let lib_tooth = if let Some(ov) = &self.custom_override_mesh {
                ov.clone()
            } else {
                library_manager.load_tooth_mesh(&case.design_params.library_id, case.tooth_number)
            };
            CrownDesigner::place_library_tooth_world(
                &lib_tooth,
                &margin,
                ax,
                &case.design_params,
                Some(&prep),
                self.ant_mesh.as_ref().map(|(m, _)| m),
            )
        };

        let mut eff_params = case.design_params.clone();
        eff_params.lock_insertion_axis = Self::is_unit_axis_locked(case, case.tooth_number);
        let (base_crown, audit) = CrownDesigner::generate_crown_from_positioned_tooth(
            &prep,
            &margin,
            &source_tooth,
            ax,
            &eff_params,
            self.ant_mesh.as_ref().map(|(m, _)| m),
        )?;

        self.die_audit = audit.clone();
        if audit.auto_adjusted_axis {
            case.insertion_axis = audit.effective_axis.to_array();
            if let Some(u) = case.restorations.get_mut(&case.tooth_number) {
                u.insertion_axis = case.insertion_axis;
            }
        }

        self.base_generated_crown = Some(base_crown.clone());
        self.is_adapted_to_margin = true;

        let final_crown = CrownSculptor::apply_regional_morphing(
            &base_crown,
            &margin,
            audit.effective_axis,
            case.design_params.cusp_height_delta_mm,
            case.design_params.fossa_depth_delta_mm,
            case.design_params.equator_bulge_delta_mm,
        );
        self.set_crown_mesh(final_crown, audit.effective_axis);
        self.rebuild_auxiliary_shells(case);
        self.rebuild_connectors(case);
        self.design_dirty_for_bridge = true;
        self.save_active_crown(case, case_manager);
        Ok(())
    }

    pub fn save_active_crown(&mut self, case: &mut DentalCase, case_manager: &CaseManager) {
        let Some((crown, _)) = &self.crown_mesh else {
            return;
        };
        let fdi = case.tooth_number;
        let case_dir = case_manager.get_case_dir(&case.case_id);
        let unit_rel = format!("design/crown_{}_designed.stl", fdi);
        let _ = crown.save_stl_binary(&case_dir.join(&unit_rel));

        let main_path = case_dir.join("design").join("crown_designed.stl");
        let _ = crown.save_stl_binary(&main_path);
        case.crown_design_path = Some("design/crown_designed.stl".to_string());
        if let Some(u) = case.restorations.get_mut(&fdi) {
            u.crown_design_path = Some(unit_rel);
            u.design_params = case.design_params.clone();
        }
        let _ = case_manager.save_case(case);

        let audit = crown.inspect_cam();
        let wt = if audit.watertight {
            tr("✔ Sólido Adaptado (Watertight)", "✔ Adapted Solid (Watertight)", "✔ Sólido Adaptado (Watertight)")
        } else {
            tr("✔ Adaptado al Margen", "✔ Adapted to Margin", "✔ Adaptado ao Término")
        };
        self.audit_text = format!(
            "{} #{}: {}\nDim: {:.1}×{:.1}×{:.1} mm | Vol: {:.1} mm³",
            tr("Pieza", "Unit", "Dente"),
            fdi, wt, audit.dims_mm.x, audit.dims_mm.y, audit.dims_mm.z, audit.volume_mm3
        );
    }

    fn pick_on_crown(&self, pos: Pos2, rect: egui::Rect, active_fdi: i32) -> Option<Vec3> {
        if !self.is_unit_visible(active_fdi) {
            return None;
        }
        let ext_col = self
            .crown_ext_collider
            .as_ref()
            .or(self.crown_collider.as_ref())?;
        let (ro, rd) = self.camera.screen_ray(pos, rect);
        CrownSculptor::pick_exterior_brush_hit(
            ext_col,
            self.crown_collider.as_ref(),
            ro,
            rd,
            self.brush_radius_mm,
            None,
        )
        .map(|(hit, _)| hit)
    }

    fn pick_on_crown_sculpt(
        &self,
        pos: Pos2,
        rect: egui::Rect,
        active_fdi: i32,
        anchor_hint: Option<Vec3>,
    ) -> Option<Vec3> {
        if !self.is_unit_visible(active_fdi) {
            return None;
        }
        let ext_col = self
            .crown_ext_collider
            .as_ref()
            .or(self.crown_collider.as_ref())?;
        let (ro, rd) = self.camera.screen_ray(pos, rect);
        CrownSculptor::pick_exterior_brush_hit(
            ext_col,
            self.crown_collider.as_ref(),
            ro,
            rd,
            self.brush_radius_mm,
            anchor_hint,
        )
        .map(|(hit, _)| hit)
    }

    fn pick_closest_visible_restoration(
        &self,
        active_fdi: i32,
        pos: Pos2,
        rect: egui::Rect,
    ) -> Option<(i32, Vec3)> {
        let (ro, rd) = self.camera.screen_ray(pos, rect);
        let mut best: Option<(f32, i32, Vec3)> = None;

        if self.is_unit_visible(active_fdi) {
            if let Some(col) = &self.crown_collider {
                if let Some((t, hit)) = col.cast_ray(ro, rd, 500.0) {
                    best = Some((t, active_fdi, hit));
                }
            }
        }

        for (&fdi, st) in &self.other_restorations {
            if !self.is_unit_visible(fdi) {
                continue;
            }
            if let Some(col) = &st.collider {
                if let Some((t, hit)) = col.cast_ray(ro, rd, 500.0) {
                    if best.map(|(bt, _, _)| t < bt).unwrap_or(true) {
                        best = Some((t, fdi, hit));
                    }
                }
            }
        }

        best.map(|(_, fdi, hit)| (fdi, hit))
    }

    fn find_hovered_conn_node(&self, pos: Pos2, rect: egui::Rect) -> Option<(usize, usize)> {
        if !self.vis_connectors || self.connectors.is_empty() {
            return None;
        }
        let ci = self.active_connector_idx.min(self.connectors.len() - 1);
        let cr = &self.connectors[ci];
        let mut best: Option<(usize, usize)> = None;
        let mut best_d = 22.0_f32;
        let mut check = |ni: usize, pt: Vec3| {
            if let Some(sp) = self.camera.world_to_screen(pt, rect) {
                let d = pos.distance(sp);
                if d <= best_d {
                    best_d = d;
                    best = Some((ci, ni));
                }
            }
        };
        for (k, &pt) in cr.node_pts.iter().enumerate() {
            check(k, pt);
        }
        check(8, cr.center_pt);
        for (k, &pt) in cr.ring_a_nodes.iter().enumerate() {
            check(9 + k, pt);
        }
        check(17, cr.anchor_a);
        for (k, &pt) in cr.ring_b_nodes.iter().enumerate() {
            check(18 + k, pt);
        }
        check(26, cr.anchor_b);
        best
    }

    fn pick_connector_body(&self, pos: Pos2, rect: egui::Rect) -> Option<usize> {
        if !self.vis_connectors || self.connectors.is_empty() {
            return None;
        }
        let mut best_ci = None;
        let mut best_d = 26.0_f32;
        for (ci, cr) in self.connectors.iter().enumerate() {
            if let Some(sp) = self.camera.world_to_screen(cr.center_pt, rect) {
                let d = pos.distance(sp);
                if d < best_d {
                    best_d = d;
                    best_ci = Some(ci);
                }
            }
        }
        best_ci
    }

    fn ensure_adapted_for_smart(
        &mut self,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        library_manager: &ToothLibraryManager,
    ) -> bool {
        if self.crown_mesh.is_none() {
            return false;
        }
        if case
            .get_active_unit()
            .map(|u| !u.requires_margin())
            .unwrap_or(false)
        {
            return true;
        }
        if !self.is_adapted_to_margin && case.margin_points.len() >= 8 {
            let _ = self.generate_crown_now(case, case_manager, library_manager);
        }
        self.crown_mesh.is_some()
    }

    /// Ajusta contactos proximales Mesial/Distal sobre la malla actual SIN re-adaptar automáticamente
    /// al margen. Si la pieza requiere margen y aún no ha sido adaptada por el usuario, no modifica
    /// la restauración y solicita adaptar al margen primero.
    pub fn apply_proximal_contacts_without_auto_margin(
        &mut self,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) -> Result<&'static str, &'static str> {
        let needs_margin = case
            .get_active_unit()
            .map(|u| u.requires_margin())
            .unwrap_or(true);
        if needs_margin && !self.is_adapted_to_margin {
            return Err(tr(
                "Primero adapta la restauración al margen (★ Adaptar al Margen) antes de ajustar contactos proximales.",
                "Adapt the restoration to the margin (★ Adapt to Margin) first before adjusting proximal contacts.",
                "Primeiro adapte a restauração à margem (★ Adaptar à Margem) antes de ajustar contatos proximais.",
            ));
        }
        let Some((cr, _)) = self.crown_mesh.clone() else {
            return Err(tr(
                "No hay restauración activa para ajustar contactos proximales.",
                "No active restoration to adjust proximal contacts.",
                "Não há restauração ativa para ajustar contatos proximais.",
            ));
        };
        self.push_undo(case);
        let ax = Vec3::from_array(case.insertion_axis);
        let margin = Self::margin_vec3(case);
        let others: BTreeMap<i32, TriMeshData> = self
            .other_restorations
            .iter()
            .map(|(&k, st)| (k, st.mesh.clone()))
            .collect();
        let res = SmartToolsEngine::smart_proximal_contacts(
            &cr,
            self.prep_mesh.as_ref().map(|(m, _)| m),
            &margin,
            ax,
            &others,
            self.smart_prox_clearance_mm,
            case.design_params.min_thickness_mm,
        );
        self.base_generated_crown = Some(res.clone());
        self.set_crown_mesh(res, ax);
        self.rebuild_connectors(case);
        if self.is_adapted_to_margin || !needs_margin {
            self.save_active_crown(case, case_manager);
        }
        Ok(tr(
            "Contactos proximales Mesial/Distal ajustados.",
            "Mesial/Distal proximal contacts adjusted.",
            "Contatos proximais Mesial/Distal ajustados.",
        ))
    }

    pub fn ui(
        &mut self,
        ctx: &egui::Context,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        library_manager: &mut ToothLibraryManager,
        renderer: &Arc<Mutex<GlViewportRenderer>>,
    ) -> DesignAction {
        let mut action = DesignAction::None;
        let active_visible = self.is_unit_visible(case.tooth_number);
        let active_is_waxup = case
            .get_active_unit()
            .map(|u| u.is_diagnostic_waxup())
            .unwrap_or(false);
        if !self.is_sculpting && self.active_handle.is_none() && self.morph_session.is_none() {
            self.refresh_clinical_maps_if_needed(case);
        }

        let conn_dock_open = self.is_3shape_connector_dock_open();
        let conn_dock_height = 248.0_f32;
        if conn_dock_open {
            let mut vb = ctx
                .data(|d| d.get_temp::<egui::Rect>(egui::Id::new("apex_cad_viewport_rect")))
                .unwrap_or_else(|| ctx.available_rect());
            vb.max.y = (vb.max.y - conn_dock_height).max(vb.min.y + 180.0);
            theme::set_viewport_bounds(ctx, vb);
        }

        // Si la pieza activa fue ocultada en Transparencias, cancelar cualquier manipulación en curso
        // para garantizar que las herramientas de transformación JAMÁS actúen sobre piezas desactivadas!
        if !active_visible {
            self.active_handle = None;
            self.drag_start_crown = None;
            self.transform_session = None;
            self.chain_drag_others.clear();
            self.mirror_drag_other = None;
            self.drag_locked_rect = None;
            self.active_rot_angle_deg = None;
            self.morph_session = None;
            self.contra_morph_session = None;
            self.morph_cursor_3d = None;
            self.is_sculpting = false;
            self.last_sculpt_pt = None;
            self.stroke_adjacency = None;
            self.sculpt_cache = None;
            self.contra_sculpt_cache = None;
            self.sculpt_dab_count = 0;
            self.hovered_handle = None;
            self.hovered_label.clear();
            self.hover_cursor_3d = None;
        }

        // ==================================================================
        // LIENZO 3D A PANTALLA COMPLETA + INTERACCIÓN 3D (`parry3d` + `glow`)
        // ==================================================================
        egui::CentralPanel::default()
            .frame(Frame::NONE.fill(theme::bg_deep()))
            .show(ctx, |ui| {
                let rect = ui.available_rect_before_wrap();
                let resp = ui.allocate_rect(rect, Sense::click_and_drag());
                let ctrl_down = ui.input(|i| i.modifiers.ctrl);
                let shift_down = ui.input(|i| i.modifiers.shift);

                // Construir las flechas fijas 3Shape SOLO si la restauración activa está VISIBLE
                let overlay = if active_visible
                    && self.tool_mode == DesignToolMode::Transform
                    && self.show_transform_gizmo
                {
                    let t_rect = self.drag_locked_rect.or_else(|| {
                        let mut combined = self.crown_mesh.as_ref().and_then(|(cm, _)| {
                            PlacementOverlay::compute_tooth_screen_rect(cm, &self.camera, rect)
                        });
                        if active_is_waxup && case.waxup_config.chain_mode {
                            for (&ofdi, st) in &self.other_restorations {
                                let is_ow = case
                                    .restorations
                                    .get(&ofdi)
                                    .map(|u| u.is_diagnostic_waxup())
                                    .unwrap_or(false);
                                if is_ow && self.is_unit_visible(ofdi) {
                                    if let Some(or_rect) = PlacementOverlay::compute_tooth_screen_rect(
                                        &st.mesh,
                                        &self.camera,
                                        rect,
                                    ) {
                                        combined = Some(match combined {
                                            Some(acc) => acc.union(or_rect),
                                            None => or_rect,
                                        });
                                    }
                                }
                            }
                        }
                        combined
                    });
                    t_rect.map(|tr| PlacementOverlay::build(tr, rect, self.transform_submode))
                } else {
                    None
                };

                // Ctrl + Rueda ajusta radio de Morphing o Pincel (el zoom estándar se maneja abajo)
                let mut ctrl_handled_scroll = false;
                if resp.hovered() {
                    let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                    if scroll.abs() > 0.01 {
                        if ctrl_down && self.tool_mode == DesignToolMode::Morph {
                            self.morph_radius_mm = (self.morph_radius_mm + scroll.signum() * 0.20).clamp(0.50, 5.50);
                            self.cursor_rev = self.bump();
                            ctrl_handled_scroll = true;
                        } else if ctrl_down
                            && matches!(self.tool_mode, DesignToolMode::Add | DesignToolMode::Remove | DesignToolMode::Smooth)
                        {
                            let step = if self.brush_radius_mm < 1.0 { 0.08 } else { 0.15 };
                            self.brush_radius_mm = (self.brush_radius_mm + scroll.signum() * step).clamp(0.20, 4.50);
                            self.cursor_rev = self.bump();
                            ctrl_handled_scroll = true;
                        }
                    }
                }

                // Press inicial sobre el lienzo 3D (Clic Izquierdo = Solo acción; si Der está pulsado es acorde de paneo)
                let stylus_nav = self.camera.is_stylus_nav_override(ui);
                let chord_pan_active = ui.input(|i| i.pointer.secondary_down());
                if ui.input(|i| i.pointer.primary_pressed()) && !chord_pan_active && !stylus_nav && resp.hovered() {
                    if let Some(p_pos) = ui.input(|i| i.pointer.interact_pos()) {
                        match self.tool_mode {
                            DesignToolMode::Connector => {
                                if let Some((ci, ni)) = self.find_hovered_conn_node(p_pos, rect) {
                                    self.push_undo(case);
                                    self.active_connector_idx = ci;
                                    self.active_conn_node = Some((ci, ni));
                                    self.active_conn_drag_in_2d_dock = false;
                                    self.drag_start_pos = p_pos;
                                    self.drag_conn_start_cfg = case.bridge_connectors.get(ci).cloned();
                                } else if let Some(ci) = self.pick_connector_body(p_pos, rect) {
                                    self.active_connector_idx = ci;
                                    self.show_3shape_connector_dock = true;
                                    self.conn_overlay_rev = self.bump();
                                } else if let Some((hit_fdi, _)) =
                                    self.pick_closest_visible_restoration(case.tooth_number, p_pos, rect)
                                {
                                    if hit_fdi != case.tooth_number {
                                        self.switch_active_tooth(hit_fdi, case, case_manager, library_manager);
                                        action = DesignAction::StatusMessage(format!(
                                            "{} #{} {}.",
                                            tr("Pieza", "Unit", "Dente"),
                                            hit_fdi,
                                            tr("activada", "activated", "ativado")
                                        ));
                                    }
                                }
                            }
                            DesignToolMode::Transform => {
                                let hit_arrow = if active_visible {
                                    overlay
                                        .as_ref()
                                        .and_then(|ov| ov.hit_test(p_pos))
                                        .map(|c| c.id.to_string())
                                } else {
                                    None
                                };

                                if let Some(hid) = hit_arrow {
                                    self.start_transform_drag(hid, None, p_pos, rect, overlay.as_ref(), case);
                                } else if let Some((hit_fdi, picked_pt)) =
                                    self.pick_closest_visible_restoration(case.tooth_number, p_pos, rect)
                                {
                                    let hit_is_waxup = case
                                        .restorations
                                        .get(&hit_fdi)
                                        .map(|u| u.is_diagnostic_waxup())
                                        .unwrap_or(false);
                                    if active_is_waxup && hit_is_waxup && case.waxup_config.chain_mode && active_visible {
                                        self.start_transform_drag(
                                            "body_direct".to_string(),
                                            Some(picked_pt),
                                            p_pos,
                                            rect,
                                            overlay.as_ref(),
                                            case,
                                        );
                                    } else if hit_fdi != case.tooth_number {
                                        self.switch_active_tooth(hit_fdi, case, case_manager, library_manager);
                                        action = DesignAction::StatusMessage(format!(
                                            "{} #{} {}.",
                                            tr("Pieza", "Unit", "Dente"),
                                            hit_fdi,
                                            tr("activada (Transf. Individual lista)", "activated (Individual Transform ready)", "ativado (Transf. Individual pronta)")
                                        ));
                                    } else if active_visible {
                                        self.start_transform_drag(
                                            "body_direct".to_string(),
                                            Some(picked_pt),
                                            p_pos,
                                            rect,
                                            overlay.as_ref(),
                                            case,
                                        );
                                    }
                                } else if let Some(ci) = self.pick_connector_body(p_pos, rect) {
                                    self.active_connector_idx = ci;
                                    self.tool_mode = DesignToolMode::Connector;
                                    self.show_3shape_connector_dock = true;
                                    self.conn_overlay_rev = self.bump();
                                }
                            }
                            DesignToolMode::Morph => {
                                if active_visible {
                                    if let Some(picked) = self.pick_on_crown(p_pos, rect, case.tooth_number) {
                                        if let Some((cm, _)) = self.crown_mesh.as_ref().cloned() {
                                            self.push_undo(case);
                                            self.drag_start_pos = p_pos;
                                            self.morph_session = Some(CrownSculptor::prepare_morph_session(
                                                &cm,
                                                picked,
                                                self.morph_radius_mm,
                                            ));
                                            self.contra_morph_session = None;
                                            if active_is_waxup
                                                && case.waxup_config.bilateral_symmetry
                                                && !case.waxup_config.chain_mode
                                            {
                                                if let Some(cfdi) = contralateral_fdi(case.tooth_number) {
                                                    let mid_x = self.sagittal_mid_x(case);
                                                    if let Some(cst) = self.other_restorations.get(&cfdi) {
                                                        let raw_m = Self::reflect_point_sagittal(picked, mid_x);
                                                        let snap_m = cst
                                                            .collider
                                                            .as_ref()
                                                            .map(|c| {
                                                                let p = c.project_point(raw_m);
                                                                if p.distance(raw_m) <= 2.4 { p } else { raw_m }
                                                            })
                                                            .unwrap_or(raw_m);
                                                        self.contra_morph_session = Some((
                                                            cfdi,
                                                            CrownSculptor::prepare_morph_session(
                                                                &cst.mesh,
                                                                snap_m,
                                                                self.morph_radius_mm,
                                                            ),
                                                        ));
                                                    }
                                                }
                                            }
                                            self.morph_cursor_3d = Some(picked);
                                            self.cursor_rev = self.bump();
                                        }
                                    } else if let Some((hit_fdi, _)) =
                                        self.pick_closest_visible_restoration(case.tooth_number, p_pos, rect)
                                    {
                                        if hit_fdi != case.tooth_number {
                                            self.switch_active_tooth(hit_fdi, case, case_manager, library_manager);
                                        }
                                    }
                                } else if let Some((hit_fdi, _)) =
                                    self.pick_closest_visible_restoration(case.tooth_number, p_pos, rect)
                                {
                                    self.switch_active_tooth(hit_fdi, case, case_manager, library_manager);
                                }
                            }
                            DesignToolMode::Add | DesignToolMode::Remove | DesignToolMode::Smooth => {
                                if active_visible {
                                    if let Some(picked) = self.pick_on_crown_sculpt(
                                        p_pos,
                                        rect,
                                        case.tooth_number,
                                        self.hover_cursor_3d,
                                    ) {
                                        let cache = self
                                            .crown_mesh
                                            .as_ref()
                                            .map(|(m, _)| CrownSculptor::prepare_sculpt_cache(m));
                                        self.contra_sculpt_cache = None;
                                        if active_is_waxup
                                            && case.waxup_config.bilateral_symmetry
                                            && !case.waxup_config.chain_mode
                                        {
                                            if let Some(cfdi) = contralateral_fdi(case.tooth_number) {
                                                if let Some(cst) = self.other_restorations.get(&cfdi) {
                                                    self.contra_sculpt_cache = Some((
                                                        cfdi,
                                                        CrownSculptor::prepare_sculpt_cache(&cst.mesh),
                                                    ));
                                                }
                                            }
                                        }
                                        self.push_undo(case);
                                        self.is_sculpting = true;
                                        self.last_sculpt_pt = Some(picked);
                                        let pen_active_here =
                                            self.tablet_enabled && self.tablet_state.pen_active;
                                        let eff_p = self.tablet_state.effective_pressure;
                                        let (_, init_s) =
                                            self.effective_brush_params(pen_active_here, eff_p);
                                        self.last_sculpt_pressure =
                                            if pen_active_here { eff_p } else { 0.0 };
                                        self.sculpt_dab_count = 0;
                                        self.sculpt_cache = cache;
                                        if init_s > 0.0005 {
                                            self.apply_brush_dab(picked, case);
                                            self.sculpt_dab_count = 1;
                                        }
                                    } else if let Some((hit_fdi, _)) =
                                        self.pick_closest_visible_restoration(case.tooth_number, p_pos, rect)
                                    {
                                        if hit_fdi != case.tooth_number {
                                            self.switch_active_tooth(hit_fdi, case, case_manager, library_manager);
                                        }
                                    }
                                } else if let Some((hit_fdi, _)) =
                                    self.pick_closest_visible_restoration(case.tooth_number, p_pos, rect)
                                {
                                    self.switch_active_tooth(hit_fdi, case, case_manager, library_manager);
                                }
                            }
                        }
                    }
                }

                // Movimiento / Arrastre activo (exclusivo Clic Izquierdo, nunca durante acorde de paneo Izq+Der)
                let is_primary_down = ui.input(|i| i.pointer.primary_down() && !i.pointer.secondary_down()) && !stylus_nav;
                if is_primary_down {
                    if let Some(curr_pos) = ui.input(|i| i.pointer.interact_pos()) {
                        if let Some((ci, ni)) = self.active_conn_node {
                            if !self.active_conn_drag_in_2d_dock {
                                if let Some((tooth_a, tooth_b, fr)) = self
                                    .connectors
                                    .get(ci)
                                    .map(|c| (c.tooth_a, c.tooth_b, c.frame.clone()))
                                {
                                    let (ro, rd) = self.camera.screen_ray(curr_pos, rect);
                                    let cam_f = self.camera.forward();
                                    let active_col = if (9..=17).contains(&ni) {
                                        self.unit_collider(tooth_a, case.tooth_number)
                                    } else if ni >= 18 {
                                        self.unit_collider(tooth_b, case.tooth_number)
                                    } else {
                                        None
                                    };

                                    let hit_opt = if ni <= 8 {
                                        let plane_n = if rd.dot(fr.t_axis).abs() >= 0.25 {
                                            fr.t_axis
                                        } else {
                                            cam_f
                                        };
                                        let denom = rd.dot(plane_n);
                                        if denom.abs() > 1e-5 {
                                            let t_hit = (fr.center - ro).dot(plane_n) / denom;
                                            Some(ro + rd * t_hit)
                                        } else {
                                            None
                                        }
                                    } else {
                                        let plane_pt = match ni {
                                            17 => fr.anchor_a,
                                            9..=16 => fr.ring_a_nodes[ni - 9],
                                            26 => fr.anchor_b,
                                            18..=25 => fr.ring_b_nodes[ni - 18],
                                            _ => fr.center,
                                        };
                                        active_col
                                            .and_then(|c| c.cast_ray(ro, rd, 250.0).map(|(_, p)| p))
                                            .or_else(|| {
                                                let denom = rd.dot(cam_f);
                                                if denom.abs() > 1e-5 {
                                                    let t_hit = (plane_pt - ro).dot(cam_f) / denom;
                                                    let raw = ro + rd * t_hit;
                                                    Some(active_col.map(|c| c.project_point(raw)).unwrap_or(raw))
                                                } else {
                                                    None
                                                }
                                            })
                                    };

                                    if let Some(hit_w) = hit_opt {
                                        self.apply_connector_node_drag_world(ci, ni, hit_w, case);
                                    }
                                }
                            }
                        } else if active_visible {
                            if let Some(hid) = self.active_handle.clone() {
                                let d2 = curr_pos - self.drag_start_pos;
                                let cam_r = self.drag_cam_right;
                                let cam_u = self.drag_cam_up;
                                let cam_f = self.drag_cam_fwd;
                                let spans = self.drag_tooth_spans_cam;

                                let mut delta_world_move = Vec3::ZERO;
                                let mut rot_world: Option<Quat> = None;
                                let mut scale_cam = Vec3::ONE;
                                let mut anchor_cam: Option<Vec3> = None;

                                if (hid == "move_center" || hid == "body_direct") && shift_down {
                                    let q_h = Quat::from_axis_angle(cam_u, d2.x * 0.011);
                                    let q_v = Quat::from_axis_angle(cam_r, d2.y * 0.011);
                                    rot_world = Some((q_h * q_v).normalize());
                                    self.active_rot_angle_deg = None;
                                } else if hid == "scale_uniform"
                                    || ((hid == "move_center" || hid == "body_direct") && ctrl_down)
                                {
                                    let sf = (1.0 + (d2.x - d2.y) * 0.0035).clamp(0.45, 2.2);
                                    scale_cam = Vec3::splat(sf);
                                    self.active_rot_angle_deg = None;
                                } else if hid == "move_center" || hid == "body_direct" {
                                    delta_world_move = self.camera.screen_delta_to_world(
                                        self.drag_origin_3d,
                                        self.drag_start_pos,
                                        curr_pos,
                                        rect,
                                    );
                                    self.active_rot_angle_deg = None;
                                } else if hid.starts_with("rot_") {
                                    let c = overlay
                                        .as_ref()
                                        .map(|ov| ov.center)
                                        .unwrap_or(self.drag_start_pos);
                                    let curr_ang = (curr_pos.y - c.y).atan2(curr_pos.x - c.x);
                                    let raw_diff = curr_ang - self.drag_start_angle;
                                    let delta_ang = raw_diff.sin().atan2(raw_diff.cos());
                                    rot_world = Some(Quat::from_axis_angle(cam_f, delta_ang));
                                    self.active_rot_angle_deg = Some(delta_ang.to_degrees());
                                } else if hid == "scale_right"
                                    || hid == "scale_left"
                                    || hid == "scale_up"
                                    || hid == "scale_down"
                                {
                                    self.active_rot_angle_deg = None;
                                    let (dir_px, anchor, is_x) = match hid.as_str() {
                                        "scale_right" => (egui::vec2(1.0, 0.0), Vec3::X, true),
                                        "scale_left" => (egui::vec2(-1.0, 0.0), Vec3::NEG_X, true),
                                        "scale_up" => (egui::vec2(0.0, -1.0), Vec3::Y, false),
                                        _ => (egui::vec2(0.0, 1.0), Vec3::NEG_Y, false),
                                    };
                                    let proj_px = d2.x * dir_px.x + d2.y * dir_px.y;
                                    let delta_mm = proj_px * self.drag_mm_per_px;
                                    if ctrl_down {
                                        let ref_span = 0.5 * (spans.x + spans.y);
                                        let sf = ((ref_span + delta_mm) / ref_span).clamp(0.45, 2.2);
                                        scale_cam = Vec3::splat(sf);
                                    } else {
                                        anchor_cam = Some(anchor);
                                        if is_x {
                                            scale_cam.x = ((spans.x + delta_mm) / spans.x).clamp(0.45, 2.2);
                                        } else {
                                            scale_cam.y = ((spans.y + delta_mm) / spans.y).clamp(0.45, 2.2);
                                        }
                                    }
                                }

                                self.apply_gizmo_drag_step(
                                    case,
                                    delta_world_move,
                                    rot_world,
                                    scale_cam,
                                    anchor_cam,
                                );
                            } else if self.morph_session.is_some() {
                                let dw = self
                                    .morph_session
                                    .as_ref()
                                    .map(|sess| {
                                        self.camera.screen_delta_to_world(
                                            sess.grab_point,
                                            self.drag_start_pos,
                                            curr_pos,
                                            rect,
                                        )
                                    })
                                    .unwrap_or(Vec3::ZERO);
                                let morph_res = self.morph_session.as_ref().map(|sess| {
                                    let deformed = CrownSculptor::apply_morph_drag(
                                        sess,
                                        dw,
                                        case.design_params.min_thickness_mm,
                                        self.morph_normal_only,
                                    );
                                    let cur_pt = sess.grab_point
                                        + if self.morph_normal_only {
                                            sess.grab_normal * dw.dot(sess.grab_normal)
                                        } else {
                                            dw
                                        };
                                    (cur_pt, deformed)
                                });
                                if let Some((cur_pt, deformed)) = morph_res {
                                    self.morph_cursor_3d = Some(cur_pt);
                                    self.cursor_rev = self.bump();
                                    self.set_crown_mesh_fast(deformed);
                                }
                                if let Some((cfdi, csess)) = self.contra_morph_session.clone() {
                                    let cdw = Self::reflect_vec_sagittal(dw);
                                    let cdef = CrownSculptor::apply_morph_drag(
                                        &csess,
                                        cdw,
                                        case.design_params.min_thickness_mm,
                                        self.morph_normal_only,
                                    );
                                    let r = self.bump();
                                    if let Some(cst) = self.other_restorations.get_mut(&cfdi) {
                                        cst.mesh = cdef;
                                        cst.rev = r;
                                    }
                                    self.occlusal_map_dirty = true;
                                }
                            } else if self.is_sculpting {
                                if self.tablet_enabled && !self.tablet_state.stroke_samples.is_empty() {
                                    let samples = self.tablet_state.stroke_samples.clone();
                                    for sample in samples {
                                        if !rect.contains(sample.pos) {
                                            continue;
                                        }
                                        if let Some(picked) = self.pick_on_crown_sculpt(
                                            sample.pos,
                                            rect,
                                            case.tooth_number,
                                            self.last_sculpt_pt,
                                        ) {
                                            let (eff_r, eff_s) = self.effective_brush_params(true, sample.pressure);
                                            self.hover_cursor_3d = Some(picked);
                                            self.cursor_rev = self.bump();
                                            if eff_s <= 0.0005 {
                                                continue;
                                            }
                                            let min_step = if self.tool_mode == DesignToolMode::Smooth {
                                                (eff_r * 0.13).clamp(0.035, 0.22)
                                            } else {
                                                (eff_r * 0.17).clamp(0.04, 0.28)
                                            };
                                            let dist_ok = self
                                                .last_sculpt_pt
                                                .map(|lp| lp.distance(picked) >= min_step)
                                                .unwrap_or(true);
                                            let press_bump = sample.pressure >= self.last_sculpt_pressure + 0.16;
                                            if dist_ok || press_bump {
                                                let dab_s = if dist_ok {
                                                    eff_s
                                                } else {
                                                    eff_s * (sample.pressure - self.last_sculpt_pressure).clamp(0.10, 0.65)
                                                };
                                                let prev_pt = self.last_sculpt_pt;
                                                self.last_sculpt_pt = Some(picked);
                                                self.last_sculpt_pressure = sample.pressure;
                                                self.apply_sculpt_segment_dabs(prev_pt, picked, min_step, eff_r, dab_s, case);
                                            }
                                        }
                                    }
                                } else if let Some(picked) = self.pick_on_crown_sculpt(
                                    curr_pos,
                                    rect,
                                    case.tooth_number,
                                    self.last_sculpt_pt,
                                ) {
                                    let pen_active_here = self.tablet_enabled && self.tablet_state.pen_active;
                                    let eff_p = if pen_active_here {
                                        self.tablet_state.effective_pressure
                                    } else {
                                        0.0
                                    };
                                    let (eff_r, eff_s) = self.effective_brush_params(
                                        pen_active_here,
                                        self.tablet_state.effective_pressure,
                                    );
                                    self.hover_cursor_3d = Some(picked);
                                    self.cursor_rev = self.bump();
                                    if eff_s > 0.0005 {
                                        let min_step = if self.tool_mode == DesignToolMode::Smooth {
                                            (eff_r * 0.13).clamp(0.035, 0.22)
                                        } else {
                                            (eff_r * 0.17).clamp(0.04, 0.28)
                                        };
                                        let dist_ok = self
                                            .last_sculpt_pt
                                            .map(|lp| lp.distance(picked) >= min_step)
                                            .unwrap_or(true);
                                        let press_bump =
                                            pen_active_here && eff_p >= self.last_sculpt_pressure + 0.16;
                                        if dist_ok || press_bump {
                                            let dab_s = if dist_ok {
                                                eff_s
                                            } else {
                                                eff_s * (eff_p - self.last_sculpt_pressure).clamp(0.10, 0.65)
                                            };
                                            let prev_pt = self.last_sculpt_pt;
                                            self.last_sculpt_pt = Some(picked);
                                            if pen_active_here {
                                                self.last_sculpt_pressure = eff_p;
                                            }
                                            self.apply_sculpt_segment_dabs(prev_pt, picked, min_step, eff_r, dab_s, case);
                                        }
                                    }
                                }
                            }
                        }
                    }
                } else {
                    // Hover sin botón presionado
                    if let Some(hp) = resp.hover_pos() {
                        if self.tool_mode == DesignToolMode::Connector {
                            let new_cn = self.find_hovered_conn_node(hp, rect);
                            if new_cn != self.hovered_conn_node {
                                self.hovered_conn_node = new_cn;
                                self.conn_overlay_rev = self.bump();
                            }
                            self.hovered_handle = None;
                            self.hovered_label.clear();
                            self.hover_cursor_3d = None;
                        } else if self.tool_mode == DesignToolMode::Transform {
                            self.hovered_conn_node = None;
                            if active_visible {
                                if let Some(hit_c) = overlay.as_ref().and_then(|ov| ov.hit_test(hp)) {
                                    self.hovered_handle = Some(hit_c.id.to_string());
                                    self.hovered_label = hit_c.label.to_string();
                                } else {
                                    self.hovered_handle = None;
                                    self.hovered_label.clear();
                                }
                            } else {
                                self.hovered_handle = None;
                                self.hovered_label.clear();
                            }
                            self.hover_cursor_3d = None;
                        } else {
                            self.hovered_conn_node = None;
                            self.hovered_handle = None;
                            self.hovered_label.clear();
                            let prev_c = self.hover_cursor_3d;
                            self.hover_cursor_3d = if active_visible {
                                self.pick_on_crown(hp, rect, case.tooth_number)
                            } else {
                                None
                            };
                            if let Some(nc) = self.hover_cursor_3d {
                                let moved = prev_c
                                    .map(|pc| pc.distance_squared(nc) > 0.005 * 0.005)
                                    .unwrap_or(true);
                                if moved {
                                    self.cursor_rev = self.bump();
                                }
                            }
                        }
                    }
                }

                // Cámara 360° uniforme (Der+arrastre = Rotar; Rueda = Pan/Zoom; Izq = Solo acción)
                if self.active_conn_pane_orbit.is_none() && !self.active_conn_drag_in_2d_dock {
                    self.camera
                        .handle_navigation_input(&resp, ui, rect, !ctrl_handled_scroll);
                }

                // Release: finalizar arrastre, actualizar BVH/conectores una sola vez y persistir
                if !ui.input(|i| i.pointer.any_down()) {
                    self.active_conn_pane_orbit = None;
                }
                if ui.input(|i| i.pointer.primary_released()) {
                    self.active_conn_drag_in_2d_dock = false;
                    if self.active_conn_node.take().is_some() {
                        self.drag_conn_start_cfg = None;
                        self.design_dirty_for_bridge = true;
                        let _ = case_manager.save_case(case);
                    }
                    if self.active_handle.take().is_some() {
                        let touched_others =
                            !self.chain_drag_others.is_empty() || self.mirror_drag_other.is_some();
                        let chain_keys: Vec<i32> = self.chain_drag_others.keys().copied().collect();
                        let mirror_key = self.mirror_drag_other.as_ref().map(|(k, _, _)| *k);
                        self.drag_start_crown = None;
                        self.transform_session = None;
                        self.chain_drag_others.clear();
                        self.mirror_drag_other = None;
                        self.drag_locked_rect = None;
                        self.active_rot_angle_deg = None;
                        self.refresh_crown_collider();
                        for k in chain_keys.into_iter().chain(mirror_key) {
                            if let Some(st) = self.other_restorations.get_mut(&k) {
                                st.collider = MeshCollider::from_mesh(&st.mesh);
                                st.base_generated_crown = Some(st.mesh.clone());
                                st.positioned_source_mesh = Some(st.mesh.clone());
                            }
                        }
                        self.base_generated_crown = self.crown_mesh.as_ref().map(|(m, _)| m.clone());
                        self.occlusal_map_dirty = true;
                        self.thickness_map_dirty = true;
                        self.design_dirty_for_bridge = true;
                        self.rebuild_connectors(case);
                        if touched_others {
                            self.save_all_restorations(case, case_manager);
                        } else if self.is_adapted_to_margin {
                            self.save_active_crown(case, case_manager);
                        } else {
                            self.positioned_source_mesh = self.crown_mesh.as_ref().map(|(m, _)| m.clone());
                            let _ = case_manager.save_case(case);
                        }
                    }
                    if self.morph_session.take().is_some() {
                        let contra_key = self.contra_morph_session.take().map(|(k, _)| k);
                        self.morph_cursor_3d = None;
                        self.refresh_crown_collider();
                        if let Some(ck) = contra_key {
                            if let Some(st) = self.other_restorations.get_mut(&ck) {
                                st.collider = MeshCollider::from_mesh(&st.mesh);
                                st.base_generated_crown = Some(st.mesh.clone());
                                st.positioned_source_mesh = Some(st.mesh.clone());
                            }
                        }
                        self.base_generated_crown = self.crown_mesh.as_ref().map(|(m, _)| m.clone());
                        self.occlusal_map_dirty = true;
                        self.thickness_map_dirty = true;
                        self.design_dirty_for_bridge = true;
                        self.rebuild_connectors(case);
                        if contra_key.is_some() {
                            self.save_all_restorations(case, case_manager);
                        } else if self.is_adapted_to_margin {
                            self.save_active_crown(case, case_manager);
                        } else {
                            self.positioned_source_mesh = self.crown_mesh.as_ref().map(|(m, _)| m.clone());
                        }
                    }
                    if self.is_sculpting {
                        let contra_key = self.contra_sculpt_cache.take().map(|(k, _)| k);
                        self.is_sculpting = false;
                        self.last_sculpt_pt = None;
                        self.last_sculpt_pressure = 0.0;
                        self.stroke_adjacency = None;
                        self.sculpt_cache = None;
                        self.sculpt_dab_count = 0;
                        self.refresh_crown_collider();
                        if let Some(ck) = contra_key {
                            if let Some(st) = self.other_restorations.get_mut(&ck) {
                                st.collider = MeshCollider::from_mesh(&st.mesh);
                                st.base_generated_crown = Some(st.mesh.clone());
                                st.positioned_source_mesh = Some(st.mesh.clone());
                            }
                        }
                        self.base_generated_crown = self.crown_mesh.as_ref().map(|(m, _)| m.clone());
                        self.occlusal_map_dirty = true;
                        self.thickness_map_dirty = true;
                        self.design_dirty_for_bridge = true;
                        self.rebuild_connectors(case);
                        if contra_key.is_some() {
                            self.save_all_restorations(case, case_manager);
                        } else if self.is_adapted_to_margin {
                            self.save_active_crown(case, case_manager);
                        } else {
                            self.positioned_source_mesh = self.crown_mesh.as_ref().map(|(m, _)| m.clone());
                        }
                    }
                }

                // ==========================================================
                // ENSAMBLAR TODAS LAS CAPAS PARA EL RENDERER OPENGL
                // ==========================================================
                let mut layers = Vec::new();
                if let Ok(mut guard) = renderer.lock() {
                    // 1. El Modelo (Muñón)
                    let prep_tint = if case.prep_arch == "maxilla" {
                        self.model_color_maxilla
                    } else {
                        self.model_color_mandible
                    };
                    let ant_tint = if case.prep_arch == "maxilla" {
                        self.model_color_mandible
                    } else {
                        self.model_color_maxilla
                    };
                    if self.vis_model {
                        if let Some((prep, rev)) = &self.prep_mesh {
                            let (gk, cmap, mut sp) = RenderLayerSpec::solid_or_mesh_color(
                                "d4_prep",
                                *rev,
                                prep,
                                prep_tint,
                                self.op_model,
                                self.show_scan_colors,
                            );
                            guard.ensure_mesh_uploaded(&gk, *rev, prep, cmap);
                            sp.specular = 0.25;
                            layers.push(sp);
                        }
                    }
                    // 2. Espacio de Cementado (solo si la pieza activa tiene muñón/margen y está activa)
                    if self.vis_cement {
                        if let Some((cem, rev)) = &self.cement_spacer_mesh {
                            guard.ensure_mesh_uploaded("d4_cem", *rev, cem, ColorMapKind::Solid);
                            layers.push(RenderLayerSpec::solid("d4_cem", *rev, [0.02, 0.71, 0.83], self.op_cement));
                        }
                    }
                    // 3. Grosor Mínimo
                    if self.vis_min_thick {
                        if let Some((mt, rev)) = &self.min_thickness_mesh {
                            guard.ensure_mesh_uploaded("d4_minth", *rev, mt, ColorMapKind::Solid);
                            layers.push(RenderLayerSpec::solid("d4_minth", *rev, [0.96, 0.62, 0.04], self.op_min_thick));
                        }
                    }
                    // 4. El Antagonista
                    if self.vis_antagonist {
                        if let Some((ant, rev)) = &self.ant_mesh {
                            let (gk, cmap, sp) = RenderLayerSpec::solid_or_mesh_color(
                                "d4_ant",
                                *rev,
                                ant,
                                ant_tint,
                                self.op_antagonist,
                                self.show_scan_colors,
                            );
                            guard.ensure_mesh_uploaded(&gk, *rev, ant, cmap);
                            layers.push(sp);
                        }
                    }
                    // Líneas de margen de piezas con margen requerido en la arcada activa
                    let has_other_margins = case.restorations.iter().any(|(&ofdi, u)| {
                        ofdi != case.tooth_number
                            && u.requires_margin()
                            && Self::unit_arch(ofdi) == case.prep_arch
                            && u.margin_points.len() >= 4
                    });
                    if has_other_margins {
                        let m_rev = (self.loaded_order_sig ^ self.margin_vis_rev.wrapping_mul(37)).max(1);
                        if !guard.is_mesh_current("d4_other_margins", m_rev) {
                            let mut gray_margins = TriMeshData::default();
                            for (&ofdi, u) in &case.restorations {
                                if ofdi == case.tooth_number
                                    || !u.requires_margin()
                                    || Self::unit_arch(ofdi) != case.prep_arch
                                    || u.margin_points.len() < 4
                                {
                                    continue;
                                }
                                let omp: Vec<Vec3> = u.margin_points.iter().map(|p| Vec3::from_array(*p)).collect();
                                gray_margins.merge_in_place(&build_tube_mesh(&omp, self.margin_line_radius_mm * 0.9, true, 8));
                            }
                            guard.ensure_mesh_uploaded("d4_other_margins", m_rev, &gray_margins, ColorMapKind::Solid);
                        }
                        let mut sp = RenderLayerSpec::solid("d4_other_margins", m_rev, [0.58, 0.59, 0.64], 0.90);
                        sp.clip_affected = false;
                        layers.push(sp);
                    }
                    if case
                        .get_active_unit()
                        .map(|u| u.requires_margin())
                        .unwrap_or(true)
                        && case.margin_points.len() >= 4
                    {
                        let m_rev = (self.loaded_margin_sig ^ self.margin_vis_rev.wrapping_mul(31)).max(1);
                        if !guard.is_mesh_current("d4_margin_ref", m_rev) {
                            let mp: Vec<Vec3> = case.margin_points.iter().map(|p| Vec3::from_array(*p)).collect();
                            let tube = build_tube_mesh(&mp, self.margin_line_radius_mm, true, 10);
                            guard.ensure_mesh_uploaded("d4_margin_ref", m_rev, &tube, ColorMapKind::Solid);
                        }
                        let mut sp = RenderLayerSpec::solid("d4_margin_ref", m_rev, [0.20, 0.85, 0.62], 1.0);
                        sp.clip_affected = false;
                        layers.push(sp);
                    }

                    // 5. TODAS las Restauraciones del caso simultáneamente con sus opacidades individuales
                    //    Desacoplado: Análisis Clínico (Proximidad / Grosores) se superpone sin alterar la estética guardada.
                    let all_units_clinical = self.analysis_scope == AnalysisScope::AllRestorations;
                    for (&fdi, st) in &self.other_restorations {
                        if !self.is_unit_visible(fdi) {
                            continue;
                        }
                        let op = self.effective_unit_opacity_for(fdi, case);
                        if op <= 0.005 {
                            continue;
                        }
                        let is_wax = case
                            .restorations
                            .get(&fdi)
                            .map(|u| u.is_diagnostic_waxup())
                            .unwrap_or(false);
                        let (cmap, key, use_vc, prox_r) = if all_units_clinical {
                            match self.clinical_analysis {
                                ClinicalAnalysisMode::Proximity => (
                                    ColorMapKind::OcclusalProximityScalar,
                                    format!("d4_other_prox_{}", fdi),
                                    true,
                                    self.proximity_range_mm,
                                ),
                                ClinicalAnalysisMode::Thickness => (
                                    ColorMapKind::ThicknessViridis,
                                    format!("d4_other_th_{}", fdi),
                                    true,
                                    0.0,
                                ),
                                ClinicalAnalysisMode::None => (
                                    ColorMapKind::Solid,
                                    format!("d4_other_{}", fdi),
                                    false,
                                    0.0,
                                ),
                            }
                        } else {
                            (
                                ColorMapKind::Solid,
                                format!("d4_other_{}", fdi),
                                false,
                                0.0,
                            )
                        };
                        guard.ensure_mesh_uploaded(&key, st.rev, &st.mesh, cmap);
                        let custom_other = if !use_vc {
                            self.custom_tint_for_unit(fdi)
                        } else {
                            None
                        };
                        let use_wax_shade = !use_vc
                            && custom_other.is_none()
                            && (self.color_mode == CrownColorMode::DiagnosticWax
                                || (is_wax && case.waxup_config.wax_visual_finish));
                        let (tint, spec, shin) = if let Some(ct) = custom_other {
                            (ct, 0.48, 30.0)
                        } else if use_wax_shade {
                            ([0.90, 0.81, 0.60], 0.34, 20.0)
                        } else if st.is_adapted_to_margin {
                            ([0.97, 0.95, 0.88], 0.50, 32.0)
                        } else {
                            ([0.93, 0.87, 0.76], 0.50, 32.0)
                        };
                        let mut sp = RenderLayerSpec::solid(key, st.rev, tint, op);
                        sp.use_vertex_color = use_vc;
                        sp.proximity_range_mm = prox_r;
                        sp.specular = spec;
                        sp.shininess = shin;
                        layers.push(sp);
                    }
                    if self.is_unit_visible(case.tooth_number) {
                        let act_op = self.effective_unit_opacity_for(case.tooth_number, case);
                        if act_op > 0.005 {
                            if let Some((crown, rev)) = &self.crown_mesh {
                                let (cmap, key, use_vc, prox_r) = match self.clinical_analysis {
                                    ClinicalAnalysisMode::Proximity => (
                                        ColorMapKind::OcclusalProximityScalar,
                                        "d4_crown_prox",
                                        true,
                                        self.proximity_range_mm,
                                    ),
                                    ClinicalAnalysisMode::Thickness => (
                                        ColorMapKind::ThicknessViridis,
                                        "d4_crown_th",
                                        true,
                                        0.0,
                                    ),
                                    ClinicalAnalysisMode::None => (
                                        ColorMapKind::Solid,
                                        "d4_crown_cer",
                                        false,
                                        0.0,
                                    ),
                                };
                                guard.ensure_mesh_uploaded(key, *rev, crown, cmap);
                                let custom_act = if !use_vc {
                                    self.custom_tint_for_unit(case.tooth_number)
                                } else {
                                    None
                                };
                                let use_wax_shade = !use_vc
                                    && custom_act.is_none()
                                    && (self.color_mode == CrownColorMode::DiagnosticWax
                                        || (active_is_waxup
                                            && case.waxup_config.wax_visual_finish
                                            && self.color_mode == CrownColorMode::Ceramic));
                                let (tint, spec, shin) = if let Some(ct) = custom_act {
                                    (ct, 0.52, 34.0)
                                } else if use_wax_shade {
                                    ([0.94, 0.86, 0.65], 0.36, 22.0)
                                } else if self.is_adapted_to_margin {
                                    ([1.0, 0.99, 0.97], 0.58, 38.0)
                                } else {
                                    ([0.96, 0.90, 0.78], 0.58, 38.0)
                                };
                                let mut sp = RenderLayerSpec::solid(key, *rev, tint, act_op);
                                sp.use_vertex_color = use_vc;
                                sp.proximity_range_mm = prox_r;
                                sp.specular = spec;
                                sp.shininess = shin;
                                layers.push(sp);
                            }
                        }
                    }

                    // Guías estéticas sutiles opcionales para Encerado de Diagnóstico (Plano Oclusal y Línea Media)
                    if case.has_diagnostic_waxup()
                        && (case.waxup_config.show_occlusal_plane || case.waxup_config.show_midline_guide)
                    {
                        let grev = self.waxup_guide_rev.max(1);
                        let need_occ = case.waxup_config.show_occlusal_plane
                            && !guard.is_mesh_current("d4_wax_occ_fill", grev);
                        let need_mid = case.waxup_config.show_midline_guide
                            && !guard.is_mesh_current("d4_wax_mid_sheet", grev);
                        if need_occ || need_mid {
                            let (occ_opt, mid_opt) = self.build_waxup_aesthetic_guides(case);
                            if let Some((q, b)) = occ_opt {
                                guard.ensure_mesh_uploaded("d4_wax_occ_fill", grev, &q, ColorMapKind::Solid);
                                guard.ensure_mesh_uploaded("d4_wax_occ_border", grev, &b, ColorMapKind::Solid);
                            }
                            if let Some((s, h)) = mid_opt {
                                guard.ensure_mesh_uploaded("d4_wax_mid_sheet", grev, &s, ColorMapKind::Solid);
                                guard.ensure_mesh_uploaded("d4_wax_mid_hair", grev, &h, ColorMapKind::Solid);
                            }
                        }
                        if case.waxup_config.show_occlusal_plane {
                            let mut sp_f = RenderLayerSpec::solid("d4_wax_occ_fill", grev, [0.22, 0.80, 0.88], 0.16);
                            sp_f.unlit = true;
                            sp_f.clip_affected = false;
                            layers.push(sp_f);
                            let mut sp_b = RenderLayerSpec::solid("d4_wax_occ_border", grev, [0.18, 0.88, 0.72], 0.62);
                            sp_b.unlit = true;
                            sp_b.clip_affected = false;
                            layers.push(sp_b);
                        }
                        if case.waxup_config.show_midline_guide {
                            let mut sp_s = RenderLayerSpec::solid("d4_wax_mid_sheet", grev, [0.68, 0.40, 0.96], 0.12);
                            sp_s.unlit = true;
                            sp_s.clip_affected = false;
                            layers.push(sp_s);
                            let mut sp_h = RenderLayerSpec::solid("d4_wax_mid_hair", grev, [0.76, 0.45, 0.98], 0.78);
                            sp_h.unlit = true;
                            sp_h.clip_affected = false;
                            layers.push(sp_h);
                        }
                    }

                    // 6. Conectores de Puente
                    if self.vis_connectors && !self.connectors.is_empty() {
                        let in_conn_mode = self.tool_mode == DesignToolMode::Connector;
                        for (ci, cr) in self.connectors.iter().enumerate() {
                            if cr.mesh.is_empty() {
                                continue;
                            }
                            let key = format!("d4_conn_{}_{}", cr.tooth_a, cr.tooth_b);
                            guard.ensure_mesh_uploaded(&key, cr.rev, &cr.mesh, ColorMapKind::Solid);
                            let is_act_c = ci == self.active_connector_idx;
                            let low_area = cr.area_mm2 + 0.05 < cr.min_area_mm2;
                            let tint = if in_conn_mode && is_act_c {
                                if low_area { [0.98, 0.62, 0.14] } else { [0.12, 0.92, 0.68] }
                            } else if low_area {
                                [0.96, 0.72, 0.35]
                            } else {
                                [0.97, 0.93, 0.84]
                            };
                            let mut sp = RenderLayerSpec::solid(key, cr.rev, tint, self.op_connectors);
                            sp.specular = 0.54;
                            sp.shininess = 34.0;
                            layers.push(sp);

                            // Contornos y 27 nodos editables estilo 3Shape (construcción condicional si cambió revisión)
                            if in_conn_mode && is_act_c {
                                let orev = (cr.rev ^ self.conn_overlay_rev.wrapping_mul(17)).max(1);
                                let any_hi = (0..27).any(|ni| {
                                    self.active_conn_node == Some((ci, ni))
                                        || self.hovered_conn_node == Some((ci, ni))
                                });
                                let need_rebuild = !guard.is_mesh_current("d4_conn_ring", orev)
                                    || (any_hi && !guard.is_mesh_current("d4_conn_hi", orev));
                                if need_rebuild {
                                    let ring_m = build_tube_mesh(&cr.waist_ring, 0.060, true, 10);
                                    guard.ensure_mesh_uploaded("d4_conn_ring", orev, &ring_m, ColorMapKind::Solid);

                                    let mut attach_rings = build_tube_mesh(&cr.ring_a_3d, 0.055, true, 10);
                                    attach_rings.merge_in_place(&build_tube_mesh(&cr.ring_b_3d, 0.055, true, 10));
                                    guard.ensure_mesh_uploaded("d4_conn_attach_rings", orev, &attach_rings, ColorMapKind::Solid);

                                    let mut reg_perim_nodes = TriMeshData::default();
                                    let mut reg_center_spheres = TriMeshData::default();
                                    let mut hi_nodes = TriMeshData::default();
                                    let mut push_node = |ni: usize, pt: Vec3, base_r: f32, is_center_pearl: bool| {
                                        let is_hi = self.active_conn_node == Some((ci, ni))
                                            || self.hovered_conn_node == Some((ci, ni));
                                        let sph = build_uv_sphere(pt, if is_hi { base_r + 0.09 } else { base_r }, 8, 10);
                                        if is_hi {
                                            hi_nodes.merge_in_place(&sph);
                                        } else if is_center_pearl {
                                            reg_center_spheres.merge_in_place(&sph);
                                        } else {
                                            reg_perim_nodes.merge_in_place(&sph);
                                        }
                                    };

                                    for (k, &pt) in cr.node_pts.iter().enumerate() {
                                        push_node(k, pt, 0.19, false);
                                    }
                                    push_node(8, cr.center_pt, 0.24, true);
                                    for (k, &pt) in cr.ring_a_nodes.iter().enumerate() {
                                        push_node(9 + k, pt, 0.19, false);
                                    }
                                    push_node(17, cr.anchor_a, 0.24, true);
                                    for (k, &pt) in cr.ring_b_nodes.iter().enumerate() {
                                        push_node(18 + k, pt, 0.19, false);
                                    }
                                    push_node(26, cr.anchor_b, 0.24, true);

                                    if !reg_perim_nodes.is_empty() {
                                        guard.ensure_mesh_uploaded("d4_conn_nodes", orev, &reg_perim_nodes, ColorMapKind::Solid);
                                    }
                                    if !reg_center_spheres.is_empty() {
                                        guard.ensure_mesh_uploaded("d4_conn_attach_nodes", orev, &reg_center_spheres, ColorMapKind::Solid);
                                    }
                                    if !hi_nodes.is_empty() {
                                        guard.ensure_mesh_uploaded("d4_conn_hi", orev, &hi_nodes, ColorMapKind::Solid);
                                    }
                                }

                                let mut sp_r = RenderLayerSpec::solid("d4_conn_ring", orev, [0.10, 0.82, 0.45], 1.0);
                                sp_r.always_on_top = true;
                                sp_r.clip_affected = false;
                                sp_r.unlit = true;
                                layers.push(sp_r);

                                let mut sp_ar = RenderLayerSpec::solid("d4_conn_attach_rings", orev, [0.10, 0.82, 0.45], 1.0);
                                sp_ar.always_on_top = true;
                                sp_ar.clip_affected = false;
                                sp_ar.unlit = true;
                                layers.push(sp_ar);

                                let mut sp_n = RenderLayerSpec::solid("d4_conn_nodes", orev, [0.10, 0.28, 0.92], 1.0);
                                sp_n.always_on_top = true;
                                sp_n.clip_affected = false;
                                layers.push(sp_n);

                                let mut sp_an = RenderLayerSpec::solid("d4_conn_attach_nodes", orev, [0.95, 0.97, 1.00], 1.0);
                                sp_an.always_on_top = true;
                                sp_an.clip_affected = false;
                                layers.push(sp_an);

                                if any_hi {
                                    let mut sp_h = RenderLayerSpec::solid("d4_conn_hi", orev, [0.25, 0.92, 1.00], 1.0);
                                    sp_h.always_on_top = true;
                                    sp_h.clip_affected = false;
                                    layers.push(sp_h);
                                }
                            }
                        }
                    }

                    // Guía opcional de Chimenea sobre Implante (referencia visual sin modificar la malla en Diseño)
                    if self.vis_implant_chimney && case.has_implant_crown() {
                        let arrow_rgb = if theme::is_light() {
                            [0.48, 0.17, 0.84]
                        } else {
                            [0.18, 0.80, 0.98]
                        };
                        for (&fdi, unit) in &case.restorations {
                            if !unit.is_implant_crown() || !self.is_unit_visible(fdi) {
                                continue;
                            }
                            let fallback = if fdi == case.tooth_number {
                                self.crown_mesh.as_ref().map(|(m, _)| m.center().to_array())
                            } else {
                                self.other_restorations
                                    .get(&fdi)
                                    .map(|s| s.mesh.center().to_array())
                            };
                            let (orig_arr, dir_arr, rad) =
                                unit.compute_chimney_origin_and_axis(fallback);
                            let orig = Vec3::from_array(orig_arr);
                            let dir = Vec3::from_array(dir_arr);
                            let key = format!("d4_imp_ch_{}", fdi);
                            let diam_bits = (rad * 200.0).round() as u64;
                            let crev = (self.margin_vis_rev.wrapping_mul(2654435761)
                                ^ (fdi as u64).wrapping_mul(97)
                                ^ diam_bits)
                                .max(1);
                            if !guard.is_mesh_current(&key, crev) {
                                let cyl = build_closed_cylinder_mesh(
                                    orig - dir * 3.2,
                                    orig + dir * 8.2,
                                    rad,
                                    28,
                                );
                                guard.ensure_mesh_uploaded(&key, crev, &cyl, ColorMapKind::Solid);
                            }
                            let mut sp_ch = RenderLayerSpec::solid(key, crev, arrow_rgb, 0.34);
                            sp_ch.clip_affected = false;
                            layers.push(sp_ch);
                        }
                    }

                    // Anillo circular proyectado sobre la superficie exterior (Morphing 3D o Pincel de Esculpido)
                    if active_visible {
                        let cur_pt = self.morph_cursor_3d.or(self.hover_cursor_3d);
                        if let Some(cp) = cur_pt {
                            let disp_r = if self.tablet_enabled && self.tablet_state.pen_active && self.is_sculpting {
                                self.effective_brush_params(true, self.tablet_state.effective_pressure).0
                            } else {
                                self.brush_radius_mm
                            };
                            let (ring_r, col) = match self.tool_mode {
                                DesignToolMode::Morph => (self.morph_radius_mm, [0.78, 0.49, 1.0]),
                                DesignToolMode::Add => (disp_r, [0.14, 0.82, 0.98]),
                                DesignToolMode::Remove => (disp_r, [0.98, 0.30, 0.38]),
                                DesignToolMode::Smooth => (disp_r, [0.22, 0.90, 0.56]),
                                DesignToolMode::Transform | DesignToolMode::Connector => (0.0, [1.0, 1.0, 1.0]),
                            };
                            if ring_r > 0.0 {
                                if !guard.is_mesh_current("d4_cursor", self.cursor_rev) {
                                    let ext_col = self
                                        .crown_ext_collider
                                        .as_ref()
                                        .or(self.crown_collider.as_ref());
                                    let cam_f = self.camera.forward();
                                    let fallback_n = ext_col
                                        .map(|ec| {
                                            let (_, _, tn) = ec.closest_point_dist_and_tri_normal(cp);
                                            if tn.dot(cam_f) > 0.0 { -tn } else { tn }
                                        })
                                        .unwrap_or(-cam_f);
                                    let hit_n = CrownSculptor::estimate_smooth_brush_normal(
                                        cp,
                                        fallback_n,
                                        ring_r,
                                        ext_col,
                                        Some(cam_f),
                                    );
                                    let ring_mesh = CrownSculptor::build_projected_brush_ring(
                                        cp,
                                        hit_n,
                                        ring_r,
                                        ext_col,
                                    );
                                    guard.ensure_mesh_uploaded(
                                        "d4_cursor",
                                        self.cursor_rev,
                                        &ring_mesh,
                                        ColorMapKind::Solid,
                                    );
                                }
                                let mut sp = RenderLayerSpec::solid("d4_cursor", self.cursor_rev, col, 0.92);
                                sp.unlit = true;
                                sp.clip_affected = false;
                                layers.push(sp);
                            }
                        }
                    }
                }

                // Plano GPU de corte transversal 50%
                let clip_plane = if self.cross_section {
                    let orig = if !case.margin_points.is_empty() {
                        let m_pts = Self::margin_vec3(case);
                        m_pts.iter().copied().sum::<Vec3>() / m_pts.len() as f32
                    } else if let Some((c, _)) = &self.crown_mesh {
                        c.center()
                    } else {
                        Vec3::ZERO
                    };
                    let n = Vec3::X;
                    Some(Vec4::new(n.x, n.y, n.z, -n.dot(orig)))
                } else {
                    None
                };

                ui.painter().add(make_viewport_paint_callback(
                    Arc::clone(renderer),
                    rect,
                    &self.camera,
                    layers,
                    clip_plane,
                ));

                // Dibujar las flechas direccionales fijas estilo 3Shape encima del visor 3D (solo si pieza activa visible)
                if let Some(ov) = &overlay {
                    let clip_painter = ui.painter().with_clip_rect(rect);
                    ov.paint(
                        &clip_painter,
                        self.hovered_handle.as_deref(),
                        self.active_handle.as_deref(),
                        self.active_rot_angle_deg,
                    );
                }
            });

        // ==================================================================
        // BARRA FLOTANTE SUPERIOR CENTRAL: Vistas Rápidas de Cámara
        // ==================================================================
        Area::new(egui::Id::new("d4_cam_bar"))
            .anchor(Align2::CENTER_TOP, egui::vec2(0.0, theme::viewport_top_offset(ctx)))
            .order(Order::Foreground)
            .show(ctx, |ui| {
                Frame::NONE
                    .fill(theme::floating_bar_fill())
                    .stroke(Stroke::new(1.3_f32, theme::accent_purple()))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::symmetric(8, 5))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            if ui.button(tr("Oclusal (+Z)", "Occlusal (+Z)", "Oclusal (+Z)")).clicked() { self.camera.set_view_occlusal_top(); }
                            if ui.button(tr("Inferior (-Z)", "Apical (-Z)", "Inferior (-Z)")).clicked() { self.camera.set_view_occlusal_bottom(); }
                            if ui.button(tr("Vestibular", "Buccal", "Vestibular")).clicked() { self.camera.set_view_frontal(); }
                            if ui.button(tr("Lingual", "Lingual", "Lingual")).clicked() { self.camera.set_view_lingual(); }
                            if ui.button(tr("Proximal", "Proximal", "Proximal")).clicked() { self.camera.set_view_lateral(); }
                            if ui.button("Iso").clicked() { self.camera.set_view_isometric(); }
                            if ui.button(tr("Centrar", "Center", "Centralizar")).clicked() {
                                if let Some((c, _)) = &self.crown_mesh {
                                    let (mn, mx) = c.bounds();
                                    self.camera.frame_bounds(mn - Vec3::splat(3.0), mx + Vec3::splat(3.0));
                                }
                            }
                        });
                    });
            });

        // ==================================================================
        // VENTANA FLOTANTE IZQ 1: Pieza Activa, Material y Librería
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "design",
            "d4_card_lib",
            tr("1. Pieza, Material y Librería", "1. Unit, Material & Library", "1. Dente, Material e Biblioteca"),
            theme::DockSide::Left,
            0,
            true,
            |ui| {
                let mut chosen_fdi = case.tooth_number;
                ui.horizontal(|ui| {
                    ui.label(tr("Pieza:", "Unit:", "Dente:"));
                    egui::ComboBox::from_id_salt("d4_tooth_cb")
                        .width((ui.available_width() - 4.0).max(130.0))
                        .selected_text(format!(
                            "#{} — {}",
                            case.tooth_number,
                            case.get_active_unit()
                                .map(|u| i18n::tr_process_type(&u.process_type))
                                .unwrap_or_default()
                        ))
                        .show_ui(ui, |ui| {
                            for (&fdi, u) in &case.restorations {
                                let mat_t = i18n::tr_material_name(&u.material);
                                let ms = mat_t.split('(').next().unwrap_or(&mat_t).trim();
                                ui.selectable_value(
                                    &mut chosen_fdi,
                                    fdi,
                                    format!("#{} — {} ({})", fdi, i18n::tr_process_type(&u.process_type), ms),
                                );
                            }
                        });
                });
                if chosen_fdi != case.tooth_number {
                    self.switch_active_tooth(chosen_fdi, case, case_manager, library_manager);
                }

                // Selector de Material con aplicación automática de valores clínicos
                let mut cur_mat = case.design_params.material_preset.clone();
                let mut mat_changed = false;
                ui.horizontal(|ui| {
                    ui.label(tr("Material:", "Material:", "Material:"));
                    egui::ComboBox::from_id_salt("d4_mat_cb")
                        .width((ui.available_width() - 4.0).max(130.0))
                        .selected_text(i18n::tr_material_name(&cur_mat))
                        .show_ui(ui, |ui| {
                            for m in APEX_MATERIAL_PRESETS {
                                if ui.selectable_value(&mut cur_mat, m.name.to_string(), i18n::tr_material_name(m.name)).clicked() {
                                    mat_changed = true;
                                }
                            }
                        });
                });
                if mat_changed {
                    let proc = case
                        .get_active_unit()
                        .map(|u| u.process_type.clone())
                        .unwrap_or_else(|| "Corona Individual".to_string());
                    case.design_params.apply_material_and_process_preset(&cur_mat, &proc);
                    if let Some(u) = case.restorations.get_mut(&case.tooth_number) {
                        u.material = cur_mat;
                        u.design_params = case.design_params.clone();
                    }
                    self.smart_occ_clearance_mm = case.design_params.occlusal_contact_offset_mm;
                    self.smart_prox_clearance_mm = case.design_params.proximal_contact_offset_mm;
                    self.rebuild_auxiliary_shells(case);
                    self.rebuild_connectors(case);
                    let _ = case_manager.save_case(case);
                }

                // Selector de Librería Dental
                let libs = library_manager.list_libraries();
                let mut cur_lib = case.design_params.library_id.clone();
                let mut lib_changed = false;
                let cur_lib_name = libs
                    .iter()
                    .find(|l| l.library_id == cur_lib)
                    .map(|l| format!("{} ({} FDI)", l.display_name, l.fdi_map.len()))
                    .unwrap_or_else(|| cur_lib.clone());
                ui.horizontal(|ui| {
                    ui.label(tr("Librería:", "Library:", "Biblioteca:"));
                    egui::ComboBox::from_id_salt("d4_lib_cb")
                        .width((ui.available_width() - 4.0).max(130.0))
                        .selected_text(cur_lib_name)
                        .show_ui(ui, |ui| {
                            for l in &libs {
                                let lbl = format!("{} ({} FDI)", l.display_name, l.fdi_map.len());
                                if ui.selectable_value(&mut cur_lib, l.library_id.clone(), lbl).clicked() {
                                    lib_changed = true;
                                }
                            }
                        });
                });
                if lib_changed {
                    case.design_params.library_id = cur_lib;
                    self.custom_override_mesh = None;
                    self.place_approximate_tooth(case, library_manager, true);
                }

                let active_is_pontic = case.get_active_unit().map(|u| u.is_pontic()).unwrap_or(false);
                let p = &case.design_params;
                Frame::NONE
                    .fill(theme::bg_deep())
                    .stroke(Stroke::new(1.0_f32, theme::border_plum()))
                    .corner_radius(CornerRadius::same(5))
                    .inner_margin(Margin::symmetric(6, 4))
                    .show(ui, |ui| {
                        if active_is_waxup {
                            ui.add(
                                egui::Label::new(
                                    RichText::new(tr(
                                        "✔ Encerado de Diagnóstico Sólido (Sin margen ni intaglio)",
                                        "✔ Solid Diagnostic Wax-Up (No margin or intaglio)",
                                        "✔ Enceramento Diagnóstico Sólido (Sem término ou intaglio)",
                                    ))
                                    .size(9.8)
                                    .color(theme::accent_amber()),
                                )
                                .wrap(),
                            );
                        } else if active_is_pontic {
                            ui.add(
                                egui::Label::new(
                                    RichText::new(tr(
                                        "✔ Póntico Anatómico Sólido Watertight (Sin margen cervical)",
                                        "✔ Watertight Solid Anatomical Pontic (No cervical margin)",
                                        "✔ Pôntico Anatômico Sólido Watertight (Sem término)",
                                    ))
                                    .size(9.8)
                                    .color(theme::accent_cyan()),
                                )
                                .wrap(),
                            );
                        } else {
                            let fresa_txt = if p.drill_compensation_enabled {
                                format!("{} R={:.2}", tr("Fresa", "Bur", "Broca"), p.drill_radius_mm)
                            } else {
                                tr("Sin comp. fresa", "No bur comp.", "Sem comp. broca").to_string()
                            };
                            ui.add(
                                egui::Label::new(
                                    RichText::new(format!(
                                        "✔ {} {:.0} µm | {} {:.1} mm | {} | {}. {:.2} mm",
                                        tr("Cemento", "Cement", "Cimento"),
                                        p.cement_gap_mm * 1000.0,
                                        tr("Banda", "Band", "Faixa"),
                                        p.margin_ramp_width_mm,
                                        fresa_txt,
                                        tr("Mín", "Min", "Mín"),
                                        p.min_thickness_mm
                                    ))
                                    .size(9.8)
                                    .color(theme::accent_emerald()),
                                )
                                .wrap(),
                            );
                            let active_is_core = case
                                .get_active_unit()
                                .map(|u| u.is_anatomical_core())
                                .unwrap_or(false);
                            let active_is_cb = case
                                .get_active_unit()
                                .map(|u| u.is_cutback())
                                .unwrap_or(false);
                            if active_is_core || active_is_cb {
                                ui.add_space(2.0);
                                ui.add(
                                    egui::Label::new(
                                        RichText::new(if active_is_core {
                                            tr(
                                                "★ Núcleo Anatómico: diseña aquí el contorno base; la reducción a núcleo se aplica y ajusta en 5. Diseño Libre.",
                                                "★ Anatomical Core: design full contour here; core reduction is applied and refined in 5. Free Design.",
                                                "★ Núcleo Anatômico: modele o contorno base aqui; a redução a núcleo é aplicada em 5. Desenho Livre.",
                                            )
                                        } else {
                                            tr(
                                                "✂ Cutback Anterior: diseña aquí la corona completa; el recorte vestibular/incisal se aplica en 5. Diseño Libre.",
                                                "✂ Anterior Cutback: design full crown here; vestibular/incisal cutback is applied in 5. Free Design.",
                                                "✂ Cutback Anterior: modele a coroa completa aqui; o recorte vestibular/incisal é aplicado em 5. Desenho Livre.",
                                            )
                                        })
                                        .size(9.5)
                                        .color(theme::accent_amber()),
                                    )
                                    .wrap(),
                                );
                            }
                        }
                    });

                ui.horizontal_wrapped(|ui| {
                    if ui.button(tr("+ Librería...", "+ Library...", "+ Biblioteca...")).clicked() {
                        if let Some(folder) = rfd::FileDialog::new()
                            .set_title(tr("Seleccionar Carpeta con Librería Dental", "Select Dental Library Folder", "Selecionar Pasta de Biblioteca Dental"))
                            .pick_folder()
                        {
                            match library_manager.import_library_from_folder(&folder) {
                                Ok(info) => {
                                    case.design_params.library_id = info.library_id;
                                    self.custom_override_mesh = None;
                                    self.custom_stl_label = format!("{}: {}", tr("Librería activa", "Active library", "Biblioteca ativa"), info.display_name);
                                    self.place_approximate_tooth(case, library_manager, true);
                                }
                                Err(e) => action = DesignAction::StatusMessage(e),
                            }
                        }
                    }
                    if ui.button(tr("Diente Malla...", "Custom Mesh...", "Dente Malha...")).clicked() {
                        if let Some(file) = rfd::FileDialog::new()
                            .set_title(tr("Seleccionar Malla de Diente (.STL/.OBJ/.PLY/.EOFF/.OFF)", "Select Tooth Mesh (.STL/.OBJ/.PLY/.EOFF/.OFF)", "Selecionar Malha Dentária (.STL/.OBJ/.PLY/.EOFF/.OFF)"))
                            .add_filter(tr("Mallas 3D", "3D Meshes", "Malhas 3D"), &["stl", "obj", "ply", "eoff", "off"])
                            .pick_file()
                        {
                            match TriMeshData::load_from_path(&file) {
                                Ok(m) => {
                                    self.custom_override_mesh = Some(m);
                                    self.custom_stl_label = format!(
                                        "{}: {}",
                                        tr("Archivo libre", "Custom file", "Arquivo livre"),
                                        file.file_name().and_then(|s| s.to_str()).unwrap_or("STL")
                                    );
                                    self.place_approximate_tooth(case, library_manager, true);
                                }
                                Err(e) => action = DesignAction::StatusMessage(e),
                            }
                        }
                    }
                });
                ui.add(egui::Label::new(RichText::new(&self.custom_stl_label).size(9.8).color(theme::text_muted())).wrap());
                if ui.checkbox(&mut case.design_params.flip_library_z, tr("Invertir eje vertical (Z)", "Flip library vertical axis (Z)", "Inverter eixo vertical (Z)")).changed() {
                    self.place_approximate_tooth(case, library_manager, true);
                }

                if !active_is_pontic && !active_is_waxup {
                    if !self.die_audit.valid_for_production {
                        ui.add(
                            egui::Label::new(
                                RichText::new(tr("⚠ Revisar Margen en Etapa 3 (Cemento incompleto)", "⚠ Check Margin in Stage 3 (Incomplete cement space)", "⚠ Revisar Término na Etapa 3 (Cimento incompleto)"))
                                    .strong()
                                    .size(9.8)
                                    .color(Color32::from_rgb(0xFB, 0x71, 0x85)),
                            )
                            .wrap(),
                        );
                    } else if self.die_audit.retention_mm
                        > crate::geometry::crown::VENEER_RETENTION_WARN_MM
                    {
                        ui.add(
                            egui::Label::new(
                                RichText::new(format!(
                                    "{} ({:.2} mm)",
                                    tr("⚠ Carilla retentiva: no asienta con este eje. Ajusta eje, margen o preparación", "⚠ Retentive veneer: will not seat along this axis. Adjust axis, margin or prep", "⚠ Faceta retentiva: não assenta com este eixo. Ajuste eixo, término ou preparo"),
                                    self.die_audit.retention_mm
                                ))
                                .strong()
                                .size(9.8)
                                .color(Color32::from_rgb(0xFB, 0xBF, 0x24)),
                            )
                            .wrap(),
                        );
                    } else if self.die_audit.auto_adjusted_axis && self.die_audit.blockout_applied {
                        ui.add(
                            egui::Label::new(
                                RichText::new(tr("✔ Cobertura 100% (eje auto-optimizado + bloqueo virtual)", "✔ 100% Coverage (auto-axis + virtual blockout)", "✔ Cobertura 100% (eixo auto-otimizado + bloqueio virtual)"))
                                    .size(9.5)
                                    .color(theme::accent_cyan()),
                            )
                            .wrap(),
                        );
                    } else if self.die_audit.auto_adjusted_axis {
                        ui.add(
                            egui::Label::new(
                                RichText::new(tr("✔ Cobertura 100% del muñón (eje auto-optimizado)", "✔ 100% Die coverage (auto-optimized axis)", "✔ Cobertura 100% do preparo (eixo auto-otimizado)"))
                                    .size(9.5)
                                    .color(theme::accent_cyan()),
                            )
                            .wrap(),
                        );
                    } else if self.die_audit.blockout_applied {
                        ui.add(
                            egui::Label::new(
                                RichText::new(tr("✔ Cobertura 100% (bloqueo virtual activo)", "✔ 100% Coverage (virtual blockout active)", "✔ Cobertura 100% (bloqueio virtual ativo)"))
                                    .size(9.5)
                                    .color(theme::accent_cyan()),
                            )
                            .wrap(),
                        );
                    }
                }
                ui.horizontal_wrapped(|ui| {
                    if ui.button(tr("Pos. Aproximada", "Initial Pose", "Pos. Inicial")).clicked() {
                        self.place_approximate_tooth(case, library_manager, true);
                        if self.is_adapted_to_margin {
                            self.save_all_restorations(case, case_manager);
                        }
                    }
                    if active_is_waxup {
                        if theme::accent_button(ui, tr("✔ Sellar Cera", "✔ Seal Wax-Up", "✔ Selar Cera")).clicked() {
                            if let Err(e) = self.generate_crown_now(case, case_manager, library_manager) {
                                action = DesignAction::StatusMessage(e);
                            } else {
                                action = DesignAction::StatusMessage(
                                    tr(
                                        "Encerado de diagnóstico guardado y verificado watertight.",
                                        "Diagnostic wax-up saved and verified watertight.",
                                        "Enceramento diagnóstico salvo e verificado watertight.",
                                    )
                                    .to_string(),
                                );
                            }
                        }
                    } else if active_is_pontic {
                        if theme::accent_button(ui, tr("✔ Sellar Póntico", "✔ Seal Pontic", "✔ Selar Pôntico")).clicked() {
                            if let Err(e) = self.generate_crown_now(case, case_manager, library_manager) {
                                action = DesignAction::StatusMessage(e);
                            } else {
                                action = DesignAction::StatusMessage(tr("Póntico cerrado watertight y listo para puente.", "Pontic sealed watertight and ready for bridge.", "Pôntico fechado watertight e pronto para a ponte.").to_string());
                            }
                        }
                    } else {
                        let can_adapt = self.die_audit.valid_for_production;
                        ui.add_enabled_ui(can_adapt, |ui| {
                            if theme::accent_button(ui, tr("★ Adaptar al Margen", "★ Adapt to Margin", "★ Adaptar ao Término")).clicked() {
                                if let Err(e) = self.generate_crown_now(case, case_manager, library_manager) {
                                    action = DesignAction::StatusMessage(e);
                                } else {
                                    action = DesignAction::StatusMessage(format!(
                                        "{} #{} {}",
                                        tr("Pieza", "Unit", "Dente"),
                                        case.tooth_number,
                                        tr("adaptada y sellada al margen cervical con cobertura 100%.", "adapted & sealed to cervical margin with 100% die coverage.", "adaptado e selado ao término cervical com cobertura 100%.")
                                    ));
                                }
                            }
                        });
                    }
                });
            },
        );

        // ==================================================================
        // VENTANA FLOTANTE IZQ 2: Transformación Individual, Morphing, Esculpido y Conectores
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "design",
            "d4_card_modeling",
            tr("2. Transf., Morphing y Puentes", "2. Transform, Morph & Bridges", "2. Transf., Morphing e Pontes"),
            theme::DockSide::Left,
            1,
            true,
            |ui| {
                let mode_text_col = |sel: bool| -> Color32 {
                    if sel && theme::is_light() { Color32::WHITE } else { theme::text_primary() }
                };
                // Fila 1: Transformación Individual + Morphing 3D + Conectores (si hay puente)
                ui.horizontal_wrapped(|ui| {
                    let s_tr = self.tool_mode == DesignToolMode::Transform;
                    if ui
                        .selectable_label(
                            s_tr,
                            RichText::new(tr("✥ Transformar", "✥ Transform", "✥ Transformar")).strong().color(mode_text_col(s_tr)),
                        )
                        .clicked()
                    {
                        self.tool_mode = DesignToolMode::Transform;
                    }
                    let s_mo = self.tool_mode == DesignToolMode::Morph;
                    if ui
                        .selectable_label(
                            s_mo,
                            RichText::new("🧬 Morphing").strong().color(mode_text_col(s_mo)),
                        )
                        .clicked()
                    {
                        self.tool_mode = DesignToolMode::Morph;
                    }
                    let conn_lbl = if self.connectors.is_empty() {
                        tr("🔗 Conectores", "🔗 Connectors", "🔗 Conectores").to_string()
                    } else {
                        format!("{} ({})", tr("🔗 Conectores", "🔗 Connectors", "🔗 Conectores"), self.connectors.len())
                    };
                    let s_co = self.tool_mode == DesignToolMode::Connector;
                    if ui
                        .selectable_label(
                            s_co,
                            RichText::new(conn_lbl).strong().color(mode_text_col(s_co)),
                        )
                        .clicked()
                    {
                        self.tool_mode = DesignToolMode::Connector;
                    }
                });

                // Fila 2: Esculpido sin conflictos
                ui.horizontal_wrapped(|ui| {
                    for (mode, lbl) in [
                        (DesignToolMode::Add, tr("➕ Agregar", "➕ Add", "➕ Adicionar")),
                        (DesignToolMode::Remove, tr("➖ Quitar", "➖ Remove", "➖ Remover")),
                        (DesignToolMode::Smooth, tr("≈ Suavizar", "≈ Smooth", "≈ Suavizar")),
                    ] {
                        let sel = self.tool_mode == mode;
                        if ui.selectable_label(sel, RichText::new(lbl).strong().color(mode_text_col(sel))).clicked() {
                            self.tool_mode = mode;
                        }
                    }
                });

                if !active_visible && self.tool_mode != DesignToolMode::Connector {
                    Frame::NONE
                        .fill(Color32::from_rgba_unmultiplied(0x47, 0x2B, 0x06, 225))
                        .stroke(Stroke::new(1.1_f32, theme::accent_amber()))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::same(6))
                        .show(ui, |ui| {
                            ui.add(
                                egui::Label::new(
                                    RichText::new(format!(
                                        "⚠ {} #{} {}\n{}",
                                        tr("Pieza", "Unit", "Dente"),
                                        case.tooth_number,
                                        tr("oculta en Transparencias.", "hidden in Visibility Menu.", "oculta no Menu de Transparências."),
                                        tr("Edición bloqueada hasta reactivar su casilla.", "Editing locked until visibility is restored.", "Edição bloqueada até reativar a visualização.")
                                    ))
                                    .strong()
                                    .size(9.8)
                                    .color(Color32::from_rgb(0xFE, 0xF3, 0xC7)),
                                )
                                .wrap(),
                            );
                        });
                }

                ui.separator();

                match self.tool_mode {
                    DesignToolMode::Transform => {
                        ui.checkbox(&mut self.show_transform_gizmo, RichText::new(tr("Mostrar Gizmo", "Show Gizmo", "Mostrar Gizmo")).color(theme::accent_cyan()).strong().size(10.5));
                        ui.horizontal_wrapped(|ui| {
                            for (sm, lbl) in [
                                (TransformSubmode::All, tr("✥ Completo", "✥ All", "✥ Completo")),
                                (TransformSubmode::MoveRotate, tr("↻ Mover/Rotar", "↻ Move/Rot", "↻ Mover/Girar")),
                                (TransformSubmode::Scale, tr("⤢ Escalar", "⤢ Scale", "⤢ Escalar")),
                            ] {
                                let sel = self.transform_submode == sm;
                                if ui.selectable_label(sel, RichText::new(lbl).color(mode_text_col(sel))).clicked() {
                                    self.transform_submode = sm;
                                }
                            }
                        });
                        let info_txt = if !self.hovered_label.is_empty() {
                            self.hovered_label.clone()
                        } else {
                            tr(
                                "• Clic Izq en pieza = Activar | Gizmo = Editar\n• Shift = Girar 3D | Ctrl = Escala Uniforme\n• Clic Der = Rotar cámara | Rueda = Pan/Zoom",
                                "• Left-Click unit = Activate | Gizmo = Edit\n• Shift = Rotate 3D | Ctrl = Uniform Scale\n• Right-Drag = Orbit | Wheel = Pan/Zoom",
                                "• Clique Esq = Ativar | Gizmo = Editar\n• Shift = Girar 3D | Ctrl = Escala Uniforme\n• Clique Dir = Girar câmera | Roda = Zoom",
                            ).to_string()
                        };
                        Frame::NONE
                            .fill(theme::bg_deep())
                            .stroke(Stroke::new(1.0_f32, theme::border_plum()))
                            .corner_radius(CornerRadius::same(5))
                            .inner_margin(Margin::same(5))
                            .show(ui, |ui| {
                                ui.add(egui::Label::new(RichText::new(info_txt).size(9.8).color(theme::text_muted())).wrap());
                            });
                    }
                    DesignToolMode::Morph => {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = 92.0;
                            ui.label(RichText::new(tr("Zona:", "Zone:", "Zona:")).strong().size(10.5));
                            ui.add(egui::Slider::new(&mut self.morph_radius_mm, 0.50..=5.50).show_value(false));
                            ui.label(RichText::new(format!("{:.2} mm", self.morph_radius_mm)).strong().size(10.5).color(theme::accent_purple_bright()));
                        });
                        ui.checkbox(&mut self.morph_normal_only, tr("Restringir a normal de superficie", "Constrain to surface normal", "Restringir à normal da superfície"));
                        ui.add(
                            egui::Label::new(
                                RichText::new(tr(
                                    "Clic Izq y arrastra cualquier cúspide, reborde o pared (Ctrl + Rueda ajusta radio).",
                                    "Left-drag any cusp, ridge or axial wall (Ctrl + Wheel adjusts radius).",
                                    "Clique Esq e arraste qualquer cúspide, crista ou parede (Ctrl + Roda ajusta o raio).",
                                ))
                                .size(9.8)
                                .color(theme::text_muted()),
                            )
                            .wrap(),
                        );
                    }
                    DesignToolMode::Add | DesignToolMode::Remove | DesignToolMode::Smooth => {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = 92.0;
                            ui.label(RichText::new(tr("Radio:", "Radius:", "Raio:")).strong().size(10.5));
                            ui.add(egui::Slider::new(&mut self.brush_radius_mm, 0.20..=4.50).show_value(false));
                            ui.label(RichText::new(format!("{:.2} mm", self.brush_radius_mm)).strong().size(10.5).color(theme::accent_emerald()));
                        });
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = 92.0;
                            ui.label(RichText::new(tr("Intensidad:", "Strength:", "Intensidade:")).strong().size(10.5));
                            let mut pct = crate::core::tablet::strength_mm_to_percent(self.brush_strength_mm);
                            if ui
                                .add(egui::Slider::new(&mut pct, 1.0..=100.0).step_by(1.0).show_value(false))
                                .changed()
                            {
                                self.brush_strength_mm = crate::core::tablet::percent_to_strength_mm(pct);
                            }
                            ui.label(RichText::new(format!("{:.0}%", pct.round())).strong().size(10.5).color(theme::accent_emerald()));
                        });
                        if crate::core::tablet::draw_brush_tablet_controls(
                            ui,
                            &self.tablet_state,
                            self.tablet_enabled,
                            &mut self.tablet_pressure_strength,
                            &mut self.tablet_pressure_radius,
                        ) {
                            self.tablet_settings_dirty = true;
                        }
                    }
                    DesignToolMode::Connector => {
                        if self.connectors.is_empty() || case.bridge_connectors.is_empty() {
                            ui.add(
                                egui::Label::new(
                                    RichText::new(tr(
                                        "No hay pares conectados (●) en este caso.\nUne dos o más piezas desde el odontograma del Módulo 1 para generar conectores de puente.",
                                        "No connected bridge pairs (●) in this case.\nLink two or more units in Module 1's odontogram to generate bridge connectors.",
                                        "Não há pares conectados (●) neste caso.\nConecte dois ou mais dentes no odontograma do Módulo 1 para gerar conectores de ponte.",
                                    ))
                                    .size(10.0)
                                    .color(theme::text_muted()),
                                )
                                .wrap(),
                            );
                        } else {
                            let mut conn_changed = false;
                            let mut reset_conn = false;
                            let mut fit_min_conn = false;

                            ui.label(RichText::new(tr("Conectores:", "Connectors:", "Conectores:")).strong().size(10.5).color(theme::accent_cyan()));
                            let mut clicked_conn = None;
                            for (ci, cr) in self.connectors.iter().enumerate() {
                                let ok_area = cr.area_mm2 + 0.05 >= cr.min_area_mm2;
                                let is_sel = self.active_connector_idx == ci;
                                let col = if is_sel && theme::is_light() {
                                    Color32::WHITE
                                } else if ok_area {
                                    theme::accent_emerald()
                                } else {
                                    theme::accent_amber()
                                };
                                let badge = format!(
                                    "#{}↔#{} | {:.1} mm² ({:.1}×{:.1}) {}",
                                    cr.tooth_a,
                                    cr.tooth_b,
                                    cr.area_mm2,
                                    cr.height_mm,
                                    cr.width_mm,
                                    if ok_area { "✔" } else { "⚠" }
                                );
                                if ui
                                    .selectable_label(is_sel, RichText::new(badge).size(10.0).color(col))
                                    .clicked()
                                {
                                    clicked_conn = Some(ci);
                                }
                            }
                            if let Some(ci_sel) = clicked_conn {
                                self.active_connector_idx = ci_sel;
                                self.conn_overlay_rev = self.bump();
                            }

                            let ci = self.active_connector_idx.min(case.bridge_connectors.len() - 1);
                            let min_req = self.connectors.get(ci).map(|c| c.min_area_mm2).unwrap_or(9.0);
                            if let Some(cfg) = case.bridge_connectors.get_mut(ci) {
                                ui.separator();
                                ui.spacing_mut().slider_width = 96.0;
                                conn_changed |= ui
                                    .add(egui::Slider::new(&mut cfg.thickness_scale, 0.55..=1.85).text(tr("Grosor", "Scale", "Espessura")))
                                    .changed();
                                let (a_fdi, b_fdi) = (cfg.tooth_a, cfg.tooth_b);
                                let unit_lbl = tr("Unión", "Attach", "União");
                                conn_changed |= ui
                                    .add(
                                        egui::Slider::new(&mut cfg.attach_a_scale, 0.60..=1.65)
                                            .text(format!("{} #{}", unit_lbl, a_fdi)),
                                    )
                                    .changed();
                                conn_changed |= ui
                                    .add(
                                        egui::Slider::new(&mut cfg.attach_b_scale, 0.60..=1.65)
                                            .text(format!("{} #{}", unit_lbl, b_fdi)),
                                    )
                                    .changed();
                                conn_changed |= ui
                                    .add(egui::Slider::new(&mut cfg.end_flare, 0.00..=0.45).text(tr("Transición", "End Flare", "Transição")))
                                    .changed();

                                let (h_og, w_vl) = compute_profile_dimensions_mm(cfg);
                                let scale_axis = |cfg: &mut BridgeConnectorConfig, primary: [usize; 2], axis_idx: usize, factor: f32| {
                                    let has_free_2d = cfg.profile_nodes_2d.iter().any(|p| p[0] * p[0] + p[1] * p[1] > 1e-4);
                                    if has_free_2d {
                                        for k in 0..8 {
                                            cfg.profile_nodes_2d[k][axis_idx] =
                                                (cfg.profile_nodes_2d[k][axis_idx] * factor).clamp(-6.0, 6.0);
                                            let r = cfg.profile_nodes_2d[k][0].hypot(cfg.profile_nodes_2d[k][1]);
                                            cfg.profile_radii_mm[k] = r.clamp(0.45, 5.8);
                                        }
                                    } else {
                                        let diag_factor = 0.5 * (1.0 + factor);
                                        for idx in primary {
                                            cfg.profile_radii_mm[idx] =
                                                (cfg.profile_radii_mm[idx] * factor).clamp(0.55, 5.2);
                                        }
                                        for idx in [1usize, 3, 5, 7] {
                                            cfg.profile_radii_mm[idx] =
                                                (cfg.profile_radii_mm[idx] * diag_factor).clamp(0.55, 5.2);
                                        }
                                    }
                                };
                                ui.horizontal_wrapped(|ui| {
                                    ui.label(RichText::new(format!("{} {:.1}", tr("Alt.", "H.", "Alt."), h_og)).size(9.8).color(theme::text_muted()));
                                    if ui.small_button("−").clicked() {
                                        scale_axis(cfg, [0, 4], 0, 0.90);
                                        conn_changed = true;
                                    }
                                    if ui.small_button("+").clicked() {
                                        scale_axis(cfg, [0, 4], 0, 1.10);
                                        conn_changed = true;
                                    }
                                    ui.label(RichText::new(format!("{} {:.1}", tr("Anc.", "W.", "Larg."), w_vl)).size(9.8).color(theme::text_muted()));
                                    if ui.small_button("−").clicked() {
                                        scale_axis(cfg, [2, 6], 1, 0.90);
                                        conn_changed = true;
                                    }
                                    if ui.small_button("+").clicked() {
                                        scale_axis(cfg, [2, 6], 1, 1.10);
                                        conn_changed = true;
                                    }
                                });

                                ui.horizontal_wrapped(|ui| {
                                    if ui.button(format!("{} ≥ {:.1} mm²", tr("Ajustar", "Fit", "Ajustar"), min_req)).clicked() {
                                        fit_min_conn = true;
                                    }
                                    if ui.button(tr("⟲ Restablecer", "⟲ Reset", "⟲ Redefinir")).clicked() {
                                        reset_conn = true;
                                    }
                                });
                            }
                            if fit_min_conn {
                                self.push_undo(case);
                                if let Some(cfg) = case.bridge_connectors.get_mut(ci) {
                                    let cur_a = compute_cross_section_area_mm2(cfg).max(0.5);
                                    if cur_a < min_req {
                                        let ratio = (min_req / cur_a).sqrt();
                                        cfg.thickness_scale = (cfg.thickness_scale * ratio).clamp(0.55, 1.85);
                                        conn_changed = true;
                                    }
                                }
                            }
                            if reset_conn {
                                self.push_undo(case);
                                if let Some(cfg) = case.bridge_connectors.get_mut(ci) {
                                    let (a, b) = (cfg.tooth_a, cfg.tooth_b);
                                    *cfg = BridgeConnectorConfig::for_pair_and_area(a, b, min_req);
                                    conn_changed = true;
                                }
                            }
                            if conn_changed {
                                self.design_dirty_for_bridge = true;
                                self.rebuild_connectors(case);
                                let _ = case_manager.save_case(case);
                            }

                            ui.add(
                                egui::Label::new(
                                    RichText::new(tr(
                                        "Arrastra libremente los nodos dorados por toda la superficie del diente y los nodos centrales para ancho/área (mm²).",
                                        "Freely drag gold attachment nodes anywhere across the tooth surface and center waist nodes to shape width/area (mm²).",
                                        "Arraste livremente os nós dourados por toda a superfície do dente e os nós centrais para largura/área (mm²).",
                                    ))
                                    .size(9.5)
                                    .color(theme::text_muted()),
                                )
                                .wrap(),
                            );
                        }
                    }
                }

                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    let can_undo = !self.undo_stack.is_empty();
                    if ui.add_enabled(can_undo, egui::Button::new(tr("↺ Deshacer (Ctrl+Z)", "↺ Undo (Ctrl+Z)", "↺ Desfazer (Ctrl+Z)"))).clicked() {
                        self.undo(case, case_manager);
                    }
                    if ui.button(tr("⟲ Reiniciar", "⟲ Reset", "⟲ Redefinir")).clicked() {
                        self.push_undo(case);
                        case.design_params.reset_transform();
                        self.custom_override_mesh = None;
                        self.place_approximate_tooth(case, library_manager, false);
                        if self.is_adapted_to_margin {
                            self.save_all_restorations(case, case_manager);
                        }
                    }
                });
            },
        );

        // ==================================================================
        // VENTANA FLOTANTE IZQ 3: Encerado de Diagnóstico (si pieza activa es Wax-Up)
        // O Cemento 3 Zonas, Compensación de Fresado y Zonas (para Coronas/Carillas/Inlays)
        // ==================================================================
        if active_is_waxup {
            theme::show_cad_window(
                ctx,
                "design",
                "d4_card_waxup",
                tr(
                    "3. Encerado de Diagnóstico",
                    "3. Diagnostic Wax-Up",
                    "3. Enceramento Diagnóstico",
                ),
                theme::DockSide::Left,
                2,
                true,
                |ui| {
                    let mut cfg_changed = false;
                    let mut guide_geom_changed = false;
                    let seg_col = |sel: bool| -> Color32 {
                        if sel && theme::is_light() {
                            Color32::WHITE
                        } else {
                            theme::text_primary()
                        }
                    };

                    // 1. Selección Individual vs. Cadena de Arco (Bloque)
                    ui.label(
                        RichText::new(tr(
                            "Selección de Transformación:",
                            "Transform Selection:",
                            "Seleção de Transformação:",
                        ))
                        .strong()
                        .size(10.2)
                        .color(theme::accent_cyan()),
                    );
                    ui.horizontal(|ui| {
                        let ind = !case.waxup_config.chain_mode;
                        if ui
                            .selectable_label(
                                ind,
                                RichText::new(tr("🦷 Individual", "🦷 Single Unit", "🦷 Individual"))
                                    .strong()
                                    .size(10.2)
                                    .color(seg_col(ind)),
                            )
                            .clicked()
                        {
                            case.waxup_config.chain_mode = false;
                            cfg_changed = true;
                        }
                        let chn = case.waxup_config.chain_mode;
                        if ui
                            .selectable_label(
                                chn,
                                RichText::new(tr("⛓ Cadena (Arco)", "⛓ Arch Chain", "⛓ Cadeia (Arco)"))
                                    .strong()
                                    .size(10.2)
                                    .color(seg_col(chn)),
                            )
                            .clicked()
                        {
                            case.waxup_config.chain_mode = true;
                            cfg_changed = true;
                        }
                    });

                    ui.separator();

                    // 2. Toggle de Simetría Bilateral (Espejo)
                    cfg_changed |= ui
                        .checkbox(
                            &mut case.waxup_config.bilateral_symmetry,
                            RichText::new(tr(
                                "🪞 Simetría Bilateral (Espejo)",
                                "🪞 Bilateral Symmetry (Mirror)",
                                "🪞 Simetria Bilateral (Espelho)",
                            ))
                            .strong()
                            .size(10.2),
                        )
                        .changed();

                    let contra_opt = contralateral_fdi(case.tooth_number)
                        .filter(|cf| self.other_restorations.contains_key(cf));
                    if let Some(cfdi) = contra_opt {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(
                                RichText::new(format!(
                                    "{}: #{} ↔ #{}",
                                    tr("Par homólogo", "Homologous pair", "Par homólogo"),
                                    case.tooth_number,
                                    cfdi
                                ))
                                .size(9.6)
                                .color(theme::accent_emerald()),
                            );
                            if ui
                                .small_button(format!(
                                    "⇄ #{} → #{}",
                                    case.tooth_number, cfdi
                                ))
                                .on_hover_text(tr(
                                    "Refleja exactamente la geometría actual sobre la pieza homóloga",
                                    "Reflects exact current geometry onto the homologous tooth",
                                    "Espelha exatamente a geometria atual sobre o dente homólogo",
                                ))
                                .clicked()
                            {
                                if let Some(mir_fdi) =
                                    self.mirror_active_tooth_to_contralateral(case, case_manager)
                                {
                                    action = DesignAction::StatusMessage(format!(
                                        "{} #{} → #{} {}.",
                                        tr("Simetría aplicada:", "Symmetry mirrored:", "Simetria aplicada:"),
                                        case.tooth_number,
                                        mir_fdi,
                                        tr("respecto al plano sagital medio", "across sagittal mid-plane", "em relação ao plano sagital médio")
                                    ));
                                }
                            }
                        });
                    } else {
                        ui.label(
                            RichText::new(tr(
                                "Agrega el diente contralateral (ej. #11 y #21) para activar espejo.",
                                "Assign the contralateral tooth (e.g. #11 & #21) to mirror.",
                                "Adicione o dente contralateral (ex. #11 e #21) para espelhar.",
                            ))
                            .size(9.3)
                            .color(theme::text_muted()),
                        );
                    }

                    ui.separator();

                    // 3. Guías Estéticas Opcionales (Plano Oclusal y Línea Media)
                    ui.label(
                        RichText::new(tr(
                            "Guías Estéticas 3D:",
                            "3D Aesthetic Guides:",
                            "Guias Estéticas 3D:",
                        ))
                        .strong()
                        .size(10.2)
                        .color(theme::accent_purple_bright()),
                    );
                    if ui
                        .checkbox(
                            &mut case.waxup_config.show_occlusal_plane,
                            tr("📐 Plano Oclusal", "📐 Occlusal Plane", "📐 Plano Oclusal"),
                        )
                        .changed()
                    {
                        cfg_changed = true;
                        guide_geom_changed = true;
                    }
                    if case.waxup_config.show_occlusal_plane {
                        ui.spacing_mut().slider_width = 96.0;
                        if ui
                            .add(
                                egui::Slider::new(
                                    &mut case.waxup_config.occlusal_plane_offset_z,
                                    -6.0..=6.0,
                                )
                                .text(tr("Nivel Z (mm)", "Z Offset (mm)", "Nível Z (mm)")),
                            )
                            .changed()
                        {
                            cfg_changed = true;
                            guide_geom_changed = true;
                        }
                    }
                    if ui
                        .checkbox(
                            &mut case.waxup_config.show_midline_guide,
                            tr(
                                "┼ Línea Media Facial / Dental",
                                "┼ Facial / Dental Midline",
                                "┼ Linha Média Facial / Dental",
                            ),
                        )
                        .changed()
                    {
                        cfg_changed = true;
                        guide_geom_changed = true;
                    }
                    if case.waxup_config.show_midline_guide {
                        ui.spacing_mut().slider_width = 96.0;
                        if ui
                            .add(
                                egui::Slider::new(
                                    &mut case.waxup_config.midline_offset_x,
                                    -6.0..=6.0,
                                )
                                .text(tr("Centro X (mm)", "Midline X (mm)", "Centro X (mm)")),
                            )
                            .changed()
                        {
                            cfg_changed = true;
                            guide_geom_changed = true;
                        }
                    }

                    ui.separator();

                    // 4. Slider Antes / Después y Acabado Cera Diagnóstica
                    ui.horizontal(|ui| {
                        ui.spacing_mut().slider_width = 86.0;
                        ui.label(
                            RichText::new(tr("Antes/Desp.:", "Before/After:", "Antes/Dep.:"))
                                .strong()
                                .size(10.0),
                        );
                        if ui
                            .add(
                                egui::Slider::new(
                                    &mut case.waxup_config.before_after_opacity,
                                    0.0..=1.0,
                                )
                                .show_value(false),
                            )
                            .changed()
                        {
                            cfg_changed = true;
                        }
                        ui.label(
                            RichText::new(format!(
                                "{:.0}%",
                                case.waxup_config.before_after_opacity * 100.0
                            ))
                            .strong()
                            .size(9.8)
                            .color(theme::accent_amber()),
                        );
                    });

                    if ui
                        .checkbox(
                            &mut case.waxup_config.wax_visual_finish,
                            tr(
                                "🕯 Acabado Cera Diagnóstica",
                                "🕯 Diagnostic Wax Finish",
                                "🕯 Acabamento Cera Diagnóstica",
                            ),
                        )
                        .changed()
                    {
                        if case.waxup_config.wax_visual_finish {
                            self.color_mode = CrownColorMode::DiagnosticWax;
                        } else if self.color_mode == CrownColorMode::DiagnosticWax {
                            self.color_mode = CrownColorMode::Ceramic;
                        }
                        cfg_changed = true;
                    }

                    if guide_geom_changed {
                        self.waxup_guide_rev = self.bump();
                    }
                    if cfg_changed {
                        let _ = case_manager.save_case(case);
                    }
                },
            );
        } else {
            theme::show_cad_window(
                ctx,
                "design",
                "d4_card_params",
                tr("3. Cemento, Fresado y Zonas", "3. Cement, Bur Comp. & Zones", "3. Cimento, Broca e Zonas"),
                theme::DockSide::Left,
                2,
                true,
                |ui| {
                    let mut die_changed = false;
                    {
                        let p = &mut case.design_params;
                        ui.spacing_mut().slider_width = 92.0;
                        ui.label(RichText::new(tr("Interfaz de Muñón (3 Zonas)", "Die Interface (3 Zones)", "Interface de Preparo (3 Zonas)")).strong().size(10.5).color(theme::accent_cyan()));
                        die_changed |= ui.add(egui::Slider::new(&mut p.cement_gap_mm, 0.0..=0.35).text(tr("Cemento (mm)", "Cement (mm)", "Cimento (mm)"))).changed();
                        die_changed |= ui.add(egui::Slider::new(&mut p.marginal_gap_mm, 0.0..=0.15).text(tr("Gap Marg. (mm)", "Marg. Gap (mm)", "Gap Marg. (mm)"))).changed();
                        die_changed |= ui.add(egui::Slider::new(&mut p.margin_ramp_width_mm, 0.2..=2.2).text(tr("Dist. Marg. (mm)", "Dist. Marg. (mm)", "Dist. Marg. (mm)"))).changed();
                        die_changed |= ui.add(egui::Slider::new(&mut p.smooth_distance_mm, 0.05..=1.0).text(tr("Rampa (mm)", "Smooth (mm)", "Rampa (mm)"))).changed();
                        die_changed |= ui.add(egui::Slider::new(&mut p.margin_bevel_mm, 0.00..=0.25).text(tr("Bisel (mm)", "Bevel (mm)", "Bisel (mm)"))).changed();
                        if p.margin_bevel_mm > 0.005 {
                            die_changed |= ui.add(egui::Slider::new(&mut p.margin_bevel_angle_deg, 25.0..=70.0).text(tr("Ángulo (°)", "Angle (°)", "Ângulo (°)"))).changed();
                        }
                        die_changed |= ui.add(egui::Slider::new(&mut p.min_thickness_mm, 0.25..=2.5).text(tr("Grosor Mín. (mm)", "Min. Wall (mm)", "Espessura Mín. (mm)"))).changed();
                        die_changed |= ui.checkbox(&mut p.remove_undercuts, tr("Bloqueo de socavados (1.5°)", "Undercut blockout (1.5°)", "Bloqueio de retenções (1.5°)")).changed();
                        ui.checkbox(&mut p.auto_adapt_antagonist, tr("Recortar oclusión al adaptar", "Trim occlusion on adapt", "Recortar oclusão ao adaptar"));

                        ui.separator();
                        ui.label(RichText::new(tr("Compensación de Fresado", "Bur Milling Compensation", "Compensação de Broca")).strong().size(10.5).color(theme::accent_emerald()));
                        die_changed |= ui.checkbox(&mut p.drill_compensation_enabled, tr("Compensar aristas para fresa", "Enable bur edge compensation", "Ativar compensação de broca")).changed();
                        if p.drill_compensation_enabled {
                            let drill_diam = p.drill_radius_mm * 2.0;
                            die_changed |= ui
                                .add(
                                    egui::Slider::new(&mut p.drill_radius_mm, 0.20..=1.00)
                                        .text(format!("{} (Ø{:.2})", tr("R. Fresa", "Bur R", "R. Broca"), drill_diam)),
                                )
                                .changed();
                            die_changed |= ui
                                .add(egui::Slider::new(&mut p.drill_compensation_offset_mm, 0.00..=0.20).text(tr("Alivio (mm)", "Relief (mm)", "Alívio (mm)")))
                                .changed();
                        }
                    }
                    if die_changed {
                        self.rebuild_auxiliary_shells(case);
                        let _ = case_manager.save_case(case);
                    }
                    if self.is_adapted_to_margin && case.get_active_unit().map(|u| u.requires_margin()).unwrap_or(true) {
                        if ui.add_sized([ui.available_width(), 22.0], egui::Button::new(tr("↻ Re-aplicar Cemento y Fresado", "↻ Re-apply Cement & Bur Comp.", "↻ Reaplicar Cimento e Broca"))).clicked() {
                            if let Err(e) = self.generate_crown_now(case, case_manager, library_manager) {
                                action = DesignAction::StatusMessage(e);
                            } else {
                                action = DesignAction::StatusMessage(tr("Intaglio actualizado con nuevo espacio de cemento y compensación de fresado.", "Intaglio updated with new cement space and bur compensation.", "Intaglio atualizado com novo espaço de cimento e compensação de broca.").to_string());
                            }
                        }
                    }

                    ui.separator();
                    let mut zone_changed = false;
                    {
                        let p = &mut case.design_params;
                        ui.spacing_mut().slider_width = 92.0;
                        zone_changed |= ui.add(egui::Slider::new(&mut p.cusp_height_delta_mm, -1.5..=1.5).text(tr("Cúspides (mm)", "Cusps (mm)", "Cúspides (mm)"))).changed();
                        zone_changed |= ui.add(egui::Slider::new(&mut p.fossa_depth_delta_mm, -1.2..=1.2).text(tr("Fosa (mm)", "Fossa (mm)", "Fossa (mm)"))).changed();
                        zone_changed |= ui.add(egui::Slider::new(&mut p.equator_bulge_delta_mm, -1.2..=1.2).text(tr("Ecuador (mm)", "Contour (mm)", "Equador (mm)"))).changed();
                    }
                    if zone_changed {
                        if let Some(base) = self.base_generated_crown.clone() {
                            let margin = Self::margin_vec3(case);
                            let ax = Vec3::from_array(case.insertion_axis);
                            let morphed = CrownSculptor::apply_regional_morphing(
                                &base,
                                &margin,
                                ax,
                                case.design_params.cusp_height_delta_mm,
                                case.design_params.fossa_depth_delta_mm,
                                case.design_params.equator_bulge_delta_mm,
                            );
                            self.set_crown_mesh(morphed, ax);
                            self.rebuild_connectors(case);
                        }
                    }
                },
            );
        }

        // ==================================================================
        // VENTANA FLOTANTE ESQUINA SUP. DERECHA: Menú de Transparencias 3D (con Restauraciones Individuales)
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "design",
            "d4_card_trans",
            tr("Menú de Transparencias 3D", "3D Visibility & Opacity", "Menu de Transparências 3D"),
            theme::DockSide::Right,
            0,
            true,
            |ui| {
                fn row_layer(ui: &mut egui::Ui, vis: &mut bool, op: &mut f32, lbl: &str, col: Color32) {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().slider_width = 66.0;
                        ui.checkbox(vis, RichText::new(lbl).color(col).strong().size(10.0));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(RichText::new(format!("{:.0}%", *op * 100.0)).size(9.5).color(theme::text_muted()));
                            ui.add(egui::Slider::new(op, 0.05..=1.0).show_value(false));
                        });
                    });
                }
                if !active_is_waxup {
                    row_layer(ui, &mut self.vis_cement, &mut self.op_cement, tr("Espacio Cemento", "Cement Space", "Espaço Cimento"), theme::accent_cyan());
                    row_layer(ui, &mut self.vis_min_thick, &mut self.op_min_thick, tr("Grosor Mínimo", "Min. Thickness", "Espessura Mín."), theme::accent_amber());
                }
                row_layer(ui, &mut self.vis_restorations, &mut self.op_restorations, tr("Restauraciones", "Restorations", "Restaurações"), theme::text_primary());

                // Sub-lista individual de transparencia por cada restauración (#FDI)
                let unit_list: Vec<(i32, String)> = case
                    .restorations
                    .iter()
                    .map(|(&fdi, u)| (fdi, u.process_type.clone()))
                    .collect();
                let mut fdi_to_activate: Option<i32> = None;
                for (fdi, proc) in unit_list {
                    let is_act = fdi == case.tooth_number;
                    let short_p = if crate::core::case_manager::is_diagnostic_waxup_str(&proc) {
                        tr("Encerado", "Wax-Up", "Wax-Up")
                    } else if proc.to_lowercase().contains("póntico") || proc.to_lowercase().contains("pontico") {
                        tr("Póntico", "Pontic", "Pôntico")
                    } else if proc.contains("Pilar") {
                        tr("Pilar", "Abutment", "Pilar")
                    } else if proc.contains("Carilla") {
                        tr("Carilla", "Veneer", "Faceta")
                    } else if proc.to_lowercase().contains("inlay") && !proc.to_lowercase().contains("onlay") {
                        "Inlay"
                    } else if proc.to_lowercase().contains("onlay") {
                        "Onlay"
                    } else if crate::core::case_manager::is_anatomical_core_str(&proc) {
                        tr("Núcleo", "Core", "Núcleo")
                    } else if proc.to_lowercase().contains("cofia") {
                        "Cofia"
                    } else {
                        tr("Corona", "Crown", "Coroa")
                    };
                    ui.horizontal(|ui| {
                        ui.add_space(6.0);
                        let vis = self.unit_visible.entry(fdi).or_insert(true);
                        ui.checkbox(vis, "");
                        let lbl = if is_act {
                            let act_col = if theme::is_light() { Color32::WHITE } else { theme::accent_emerald() };
                            RichText::new(format!("★ #{} {}", fdi, short_p)).strong().size(9.8).color(act_col)
                        } else {
                            RichText::new(format!("#{} {}", fdi, short_p)).size(9.8).color(theme::text_primary())
                        };
                        if ui.selectable_label(is_act, lbl).clicked() {
                            fdi_to_activate = Some(fdi);
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            let op = self.unit_opacity.entry(fdi).or_insert(1.0);
                            ui.label(RichText::new(format!("{:.0}%", *op * 100.0)).size(9.5).color(theme::text_muted()));
                            ui.add_sized([58.0, 15.0], egui::Slider::new(op, 0.05..=1.0).show_value(false));
                        });
                    });
                }
                if let Some(target_fdi) = fdi_to_activate {
                    self.switch_active_tooth(target_fdi, case, case_manager, library_manager);
                }

                if !self.connectors.is_empty() {
                    row_layer(ui, &mut self.vis_connectors, &mut self.op_connectors, tr("Conectores", "Connectors", "Conectores"), theme::accent_cyan());
                }

                row_layer(ui, &mut self.vis_model, &mut self.op_model, tr("Modelo (Muñón)", "Model (Die)", "Modelo (Preparo)"), theme::text_primary());
                let ant_lbl_col = if theme::is_light() { Color32::from_rgb(0x6D, 0x28, 0xD9) } else { Color32::from_rgb(0xD8, 0xCC, 0xE2) };
                row_layer(ui, &mut self.vis_antagonist, &mut self.op_antagonist, tr("Antagonista", "Opposing", "Antagonista"), ant_lbl_col);
                let has_scan_rgb = self
                    .prep_mesh
                    .as_ref()
                    .map(|(m, _)| m.has_vertex_colors())
                    .unwrap_or(false)
                    || self
                        .ant_mesh
                        .as_ref()
                        .map(|(m, _)| m.has_vertex_colors())
                        .unwrap_or(false);
                if has_scan_rgb {
                    ui.checkbox(
                        &mut self.show_scan_colors,
                        tr(
                            "🎨 Mostrar color real (PLY / OBJ)",
                            "🎨 Show true scan color (PLY / OBJ)",
                            "🎨 Mostrar cor real (PLY / OBJ)",
                        ),
                    );
                }
                if case.has_implant_crown() {
                    let ch_lbl_col = if self.vis_implant_chimney {
                        theme::accent_cyan()
                    } else {
                        theme::text_primary()
                    };
                    ui.checkbox(
                        &mut self.vis_implant_chimney,
                        RichText::new(tr("🔩 Guía de Chimenea", "🔩 Implant Access Guide", "🔩 Guia de Chaminé"))
                            .size(10.2)
                            .color(ch_lbl_col),
                    );
                }

                ui.add_space(2.0);
                let prev_cmode = self.color_mode;
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(tr("Estética:", "Finish:", "Estética:"))
                            .size(10.0)
                            .strong()
                            .color(theme::text_muted()),
                    );
                    let combo_w = if self.color_mode == CrownColorMode::Custom {
                        (ui.available_width() - 34.0).max(96.0)
                    } else {
                        (ui.available_width() - 4.0).max(120.0)
                    };
                    egui::ComboBox::from_id_salt("d4_color_mode")
                        .width(combo_w)
                        .selected_text(self.color_mode.label())
                        .show_ui(ui, |ui| {
                            for m in [
                                CrownColorMode::Ceramic,
                                CrownColorMode::DiagnosticWax,
                                CrownColorMode::Custom,
                            ] {
                                ui.selectable_value(&mut self.color_mode, m, m.label());
                            }
                        });
                    if self.color_mode == CrownColorMode::Custom {
                        let cur_preview = self
                            .custom_tint_for_unit(case.tooth_number)
                            .unwrap_or(self.custom_restoration_color_all);
                        let p32 = Color32::from_rgb(
                            (cur_preview[0] * 255.0).round() as u8,
                            (cur_preview[1] * 255.0).round() as u8,
                            (cur_preview[2] * 255.0).round() as u8,
                        );
                        if ui
                            .add(
                                egui::Button::new(RichText::new("●").size(13.0).color(p32))
                                    .min_size(egui::vec2(24.0, 20.0)),
                            )
                            .on_hover_text(tr(
                                "Abrir Menú Color personalizado",
                                "Open Custom Color Menu",
                                "Abrir Menu de Cor personalizado",
                            ))
                            .clicked()
                        {
                            self.custom_color_popup_open = !self.custom_color_popup_open;
                        }
                    }
                });
                if self.color_mode != prev_cmode {
                    if self.color_mode == CrownColorMode::Custom {
                        self.custom_color_popup_open = true;
                    } else {
                        self.custom_color_popup_open = false;
                    }
                    if active_is_waxup {
                        case.waxup_config.wax_visual_finish =
                            self.color_mode == CrownColorMode::DiagnosticWax;
                        let _ = case_manager.save_case(case);
                    }
                }

                ui.checkbox(&mut self.cross_section, tr("Corte Transversal 50%", "50% Cross-Section", "Corte Transversal 50%"));
                ui.add(
                    egui::Label::new(
                        RichText::new(&self.audit_text)
                            .size(9.5)
                            .color(if self.is_adapted_to_margin { theme::accent_emerald() } else { theme::accent_cyan() }),
                    )
                    .wrap(),
                );
            },
        );

        // ==================================================================
        // VENTANA EMERGENTE: Menú Color Personalizado (Módulo 4)
        // ==================================================================
        if self.color_mode == CrownColorMode::Custom && self.custom_color_popup_open {
            let mut open = self.custom_color_popup_open;
            let active_fdi = case.tooth_number;
            egui::Window::new(tr(
                "🎨 Menú Color — Restauraciones",
                "🎨 Color Menu — Restorations",
                "🎨 Menu de Cor — Restaurações",
            ))
            .id(egui::Id::new("d4_custom_color_menu_popup"))
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .default_width(268.0)
            .default_pos(egui::Pos2::new(
                (ctx.screen_rect().right() - 570.0).max(40.0),
                115.0,
            ))
            .show(ctx, |ui| {
                ui.label(
                    RichText::new(tr("Aplicar color a:", "Apply color to:", "Aplicar cor a:"))
                        .strong()
                        .size(10.5)
                        .color(theme::accent_cyan()),
                );
                ui.horizontal(|ui| {
                    ui.selectable_value(
                        &mut self.custom_color_scope_all,
                        true,
                        tr("Todas las piezas", "All restorations", "Todas as peças"),
                    );
                    ui.selectable_value(
                        &mut self.custom_color_scope_all,
                        false,
                        format!(
                            "{} #{}",
                            tr("Solo selección", "Selection only", "Só seleção"),
                            active_fdi
                        ),
                    );
                });
                ui.separator();

                let mut active_rgb = if self.custom_color_scope_all {
                    self.custom_restoration_color_all
                } else {
                    self.custom_restoration_colors_per_tooth
                        .get(&active_fdi)
                        .copied()
                        .unwrap_or(self.custom_restoration_color_all)
                };

                if theme::draw_dental_color_palette_controls(ui, &mut active_rgb) {
                    if self.custom_color_scope_all {
                        self.custom_restoration_color_all = active_rgb;
                        self.custom_restoration_color_all_applied = true;
                        self.custom_restoration_colors_per_tooth.clear();
                    } else {
                        self.custom_restoration_colors_per_tooth
                            .insert(active_fdi, active_rgb);
                    }
                }

                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    if ui
                        .small_button(tr("↺ Restaurar colores", "↺ Reset colors", "↺ Restaurar cores"))
                        .clicked()
                    {
                        self.custom_restoration_color_all = [0.96, 0.94, 0.87];
                        self.custom_restoration_color_all_applied = false;
                        self.custom_restoration_colors_per_tooth.clear();
                    }
                });
            });
            self.custom_color_popup_open = open;
        }

        // ==================================================================
        // VENTANA FLOTANTE DER 1: Análisis Clínico Desacoplado (Proximidad / Grosores / Alcance)
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "design",
            "d4_card_clinical",
            tr("Análisis Clínico", "Clinical Analysis", "Análise Clínica"),
            theme::DockSide::Right,
            1,
            true,
            |ui| {
                let (m_ch, s_ch, _) = draw_clinical_analysis_controls(
                    ui,
                    &mut self.clinical_analysis,
                    &mut self.analysis_scope,
                    &mut self.proximity_range_mm,
                    self.ant_mesh.is_some(),
                    tr("Solo pieza activa", "Active unit", "Apenas dente ativo"),
                    self.color_mode.label(),
                );
                if m_ch || s_ch {
                    self.occlusal_map_dirty = true;
                    self.thickness_map_dirty = true;
                    self.refresh_clinical_maps_if_needed(case);
                }
            },
        );

        // ==================================================================
        // VENTANA FLOTANTE DER 2: Herramientas Inteligentes (Smart Tools)
        // ==================================================================
        let active_vis_for_smart = self.is_unit_visible(case.tooth_number);
        theme::show_cad_window(
            ctx,
            "design",
            "d4_card_smart",
            tr("Herramientas Inteligentes", "Smart Tools", "Ferramentas Inteligentes"),
            theme::DockSide::Right,
            2,
            true,
            |ui| {
                ui.add_enabled_ui(active_vis_for_smart, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().slider_width = 74.0;
                        ui.label(RichText::new(tr("Holgura Ocl.:", "Occ. Clear.:", "Esp. Ocl.:")).size(10.0).strong());
                        ui.add(egui::Slider::new(&mut self.smart_occ_clearance_mm, -0.10..=0.30).show_value(false));
                        ui.label(RichText::new(format!("{:+.2} mm", self.smart_occ_clearance_mm)).size(10.0).color(theme::accent_cyan()).strong());
                    });
                    ui.horizontal_wrapped(|ui| {
                        if ui.button(tr("✂ Recortar Ocl.", "✂ Cut Occl.", "✂ Cortar Ocl.")).clicked() {
                            if self.ensure_adapted_for_smart(case, case_manager, library_manager) {
                                if let (Some((cr, _)), Some((ant, _))) = (self.crown_mesh.clone(), self.ant_mesh.clone()) {
                                    self.push_undo(case);
                                    let ax = Vec3::from_array(case.insertion_axis);
                                    let res = SmartToolsEngine::smart_occlusal_contacts(
                                        &cr, &ant, ax, self.smart_occ_clearance_mm, false, case.design_params.min_thickness_mm,
                                    );
                                    self.base_generated_crown = Some(res.clone());
                                    self.set_crown_mesh(res, ax);
                                    if active_is_waxup && case.waxup_config.chain_mode {
                                        let ofdis: Vec<i32> = self.other_restorations.keys().copied().collect();
                                        for ofdi in ofdis {
                                            if case.restorations.get(&ofdi).map(|u| u.is_diagnostic_waxup()).unwrap_or(false) {
                                                let r = self.bump();
                                                if let Some(st) = self.other_restorations.get_mut(&ofdi) {
                                                    let ores = SmartToolsEngine::smart_occlusal_contacts(
                                                        &st.mesh, &ant, ax, self.smart_occ_clearance_mm, false, case.design_params.min_thickness_mm,
                                                    );
                                                    st.collider = MeshCollider::from_mesh(&ores);
                                                    st.base_generated_crown = Some(ores.clone());
                                                    st.mesh = ores;
                                                    st.rev = r;
                                                }
                                            }
                                        }
                                    }
                                    self.rebuild_connectors(case);
                                    self.save_all_restorations(case, case_manager);
                                    action = DesignAction::StatusMessage(tr("Interferencias oclusales recortadas inteligentemente.", "Occlusal intersections trimmed intelligently.", "Interferências oclusais removidas com precisão.").to_string());
                                } else {
                                    action = DesignAction::StatusMessage(tr("Importa un escaneo antagonista primero.", "Import an opposing arch scan first.", "Importe um escaneamento antagonista primeiro.").to_string());
                                }
                            }
                        }
                        if ui.button(tr("⤒ Adaptar Antag.", "⤒ Adapt Antag.", "⤒ Adaptar Antag.")).clicked() {
                            if self.ensure_adapted_for_smart(case, case_manager, library_manager) {
                                if let (Some((cr, _)), Some((ant, _))) = (self.crown_mesh.clone(), self.ant_mesh.clone()) {
                                    self.push_undo(case);
                                    let ax = Vec3::from_array(case.insertion_axis);
                                    let res = SmartToolsEngine::smart_occlusal_contacts(
                                        &cr, &ant, ax, self.smart_occ_clearance_mm, true, case.design_params.min_thickness_mm,
                                    );
                                    self.base_generated_crown = Some(res.clone());
                                    self.set_crown_mesh(res, ax);
                                    if active_is_waxup && case.waxup_config.chain_mode {
                                        let ofdis: Vec<i32> = self.other_restorations.keys().copied().collect();
                                        for ofdi in ofdis {
                                            if case.restorations.get(&ofdi).map(|u| u.is_diagnostic_waxup()).unwrap_or(false) {
                                                let r = self.bump();
                                                if let Some(st) = self.other_restorations.get_mut(&ofdi) {
                                                    let ores = SmartToolsEngine::smart_occlusal_contacts(
                                                        &st.mesh, &ant, ax, self.smart_occ_clearance_mm, true, case.design_params.min_thickness_mm,
                                                    );
                                                    st.collider = MeshCollider::from_mesh(&ores);
                                                    st.base_generated_crown = Some(ores.clone());
                                                    st.mesh = ores;
                                                    st.rev = r;
                                                }
                                            }
                                        }
                                    }
                                    self.rebuild_connectors(case);
                                    self.save_all_restorations(case, case_manager);
                                    action = DesignAction::StatusMessage(tr("Oclusión adaptada al antagonista.", "Occlusion adapted to opposing arch.", "Oclusão adaptada ao antagonista.").to_string());
                                } else {
                                    action = DesignAction::StatusMessage(tr("Importa un escaneo antagonista primero.", "Import an opposing arch scan first.", "Importe um escaneamento antagonista primeiro.").to_string());
                                }
                            }
                        }
                    });

                    ui.separator();
                    ui.horizontal(|ui| {
                        ui.spacing_mut().slider_width = 74.0;
                        ui.label(RichText::new(tr("Proximal:", "Proximal:", "Proximal:")).size(10.0).strong());
                        ui.add(egui::Slider::new(&mut self.smart_prox_clearance_mm, -0.08..=0.12).show_value(false));
                        ui.label(RichText::new(format!("{:+.2} mm", self.smart_prox_clearance_mm)).size(10.0).color(theme::accent_cyan()).strong());
                    });
                    if ui.add_sized([ui.available_width(), 24.0], egui::Button::new(tr("⇄ Contactos Proximales (M/D)", "⇄ Proximal Contacts (M/D)", "⇄ Contatos Proximais (M/D)"))).clicked() {
                        match self.apply_proximal_contacts_without_auto_margin(case, case_manager) {
                            Ok(msg) | Err(msg) => {
                                action = DesignAction::StatusMessage(msg.to_string());
                            }
                        }
                    }

                    ui.separator();
                    ui.horizontal_wrapped(|ui| {
                        if !active_is_waxup && ui.button(tr("🛡 Grosor Mín.", "🛡 Min. Wall", "🛡 Espessura Mín.")).clicked() {
                            if self.ensure_adapted_for_smart(case, case_manager, library_manager) {
                                if let Some((cr, _)) = self.crown_mesh.clone() {
                                    self.push_undo(case);
                                    let ax = Vec3::from_array(case.insertion_axis);
                                    let res = SmartToolsEngine::smart_enforce_min_thickness(
                                        &cr,
                                        case.design_params.min_thickness_mm,
                                    );
                                    self.base_generated_crown = Some(res.clone());
                                    self.set_crown_mesh(res, ax);
                                    self.rebuild_connectors(case);
                                    self.save_active_crown(case, case_manager);
                                    action = DesignAction::StatusMessage(tr("Grosor mínimo reforzado según material activo.", "Minimum wall thickness enforced for active material.", "Espessura mínima reforçada conforme material ativo.").to_string());
                                }
                            }
                        }
                        if ui.button(tr("✨ Suavizado", "✨ Smart Smooth", "✨ Suavização")).clicked() {
                            if let Some((cr, _)) = self.crown_mesh.clone() {
                                self.push_undo(case);
                                let ax = Vec3::from_array(case.insertion_axis);
                                let res = SmartToolsEngine::smart_anatomical_smooth(
                                    &cr,
                                    4,
                                    case.design_params.min_thickness_mm,
                                );
                                self.base_generated_crown = Some(res.clone());
                                self.set_crown_mesh(res, ax);
                                self.rebuild_connectors(case);
                                if self.is_adapted_to_margin {
                                    self.save_active_crown(case, case_manager);
                                }
                                action = DesignAction::StatusMessage(tr("Suavizado anatómico Taubin aplicado.", "Anatomical Taubin smoothing applied.", "Suavização anatômica Taubin aplicada.").to_string());
                            }
                        }
                    });

                    if !active_is_waxup {
                        ui.separator();
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = 74.0;
                            ui.label(RichText::new(tr("Emergencia:", "Emergence:", "Emergência:")).size(10.0).strong());
                            ui.add(egui::Slider::new(&mut self.smart_emergence_mm, -0.30..=0.40).show_value(false));
                            ui.label(RichText::new(format!("{:+.2} mm", self.smart_emergence_mm)).size(10.0).color(theme::accent_cyan()).strong());
                        });
                        if ui.add_sized([ui.available_width(), 24.0], egui::Button::new(tr("◠ Perfil Emergencia Cervical", "◠ Cervical Emergence Profile", "◠ Perfil Emergência Cervical"))).clicked() {
                            if self.ensure_adapted_for_smart(case, case_manager, library_manager) {
                                if let Some((cr, _)) = self.crown_mesh.clone() {
                                    self.push_undo(case);
                                    let ax = Vec3::from_array(case.insertion_axis);
                                    let margin = Self::margin_vec3(case);
                                    let res = SmartToolsEngine::smart_emergence_profile(
                                        &cr,
                                        &margin,
                                        ax,
                                        self.smart_emergence_mm,
                                        case.design_params.min_thickness_mm,
                                    );
                                    self.base_generated_crown = Some(res.clone());
                                    self.set_crown_mesh(res, ax);
                                    self.rebuild_connectors(case);
                                    self.save_active_crown(case, case_manager);
                                    action = DesignAction::StatusMessage(tr("Perfil de emergencia cervical optimizado.", "Cervical emergence profile optimized.", "Perfil de emergência cervical otimizado.").to_string());
                                }
                            }
                        }

                        ui.separator();
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = 74.0;
                            ui.label(RichText::new(tr("Gingival:", "Gingival:", "Gengival:")).size(10.0).strong());
                            ui.add(egui::Slider::new(&mut self.smart_gingival_offset_mm, -0.50..=0.50).show_value(false));
                            ui.label(RichText::new(format!("{:+.2} mm", self.smart_gingival_offset_mm)).size(10.0).color(theme::accent_cyan()).strong());
                        });
                        if ui.add_sized([ui.available_width(), 24.0], egui::Button::new(tr("🦷 Adaptar Póntico a la Encía", "🦷 Adapt Pontic to Gingiva", "🦷 Adaptar Pôntico à Gengiva"))).clicked() {
                            let is_p = case.get_active_unit().map(|u| u.is_pontic()).unwrap_or(false);
                            if !is_p {
                                action = DesignAction::StatusMessage(tr(
                                    "Selecciona una pieza marcada como Póntico de Puente para adaptar su base a la encía.",
                                    "Select a unit assigned as Bridge Pontic to adapt its base to the gingiva.",
                                    "Selecione um dente definido como Pôntico de Ponte para adaptá-lo à gengiva.",
                                ).to_string());
                            } else if let Some((cr, _)) = self.crown_mesh.clone() {
                                if let Some((prep, _)) = self.prep_mesh.as_ref() {
                                    let ax = Vec3::from_array(case.insertion_axis);
                                    let adapted = SmartToolsEngine::smart_adapt_pontic_to_gingiva(
                                        &cr,
                                        prep,
                                        ax,
                                        self.smart_gingival_offset_mm,
                                        None,
                                    );
                                    let closed = ensure_pontic_closed(&adapted);
                                    self.push_undo(case);
                                    self.base_generated_crown = Some(closed.clone());
                                    self.set_crown_mesh(closed, ax);
                                    self.rebuild_connectors(case);
                                    self.design_dirty_for_bridge = true;
                                    self.save_active_crown(case, case_manager);
                                    action = DesignAction::StatusMessage(tr(
                                        "Base del póntico reducida y adaptada limpiamente al reborde gingival.",
                                        "Pontic base reduced and cleanly adapted to the gingival ridge.",
                                        "Base do pôntico reduzida e adaptada perfeitamente ao rebordo gengival.",
                                    ).to_string());
                                } else {
                                    action = DesignAction::StatusMessage(tr(
                                        "No hay malla de modelo/encía cargada para adaptar el póntico.",
                                        "No master model / gingiva mesh loaded to adapt the pontic.",
                                        "Nenhuma malha de modelo/gengiva carregada para adaptar o pôntico.",
                                    ).to_string());
                                }
                            }
                        }
                    }
                });
            },
        );

        // ==================================================================
        // ALERTA BLOQUEANTE DE ÚLTIMO RECURSO (solo si el margen de un pilar impide cubrir el muñón)
        // ==================================================================
        if case.get_active_unit().map(|u| u.requires_margin()).unwrap_or(true)
            && !self.die_audit.valid_for_production
        {
            Area::new(egui::Id::new("d4_margin_blocker"))
                .anchor(Align2::CENTER_TOP, egui::vec2(0.0, theme::viewport_top_offset(ctx) + 40.0))
                .order(Order::Foreground)
                .show(ctx, |ui| {
                    Frame::NONE
                        .fill(Color32::from_rgba_unmultiplied(0x4C, 0x05, 0x19, 245))
                        .stroke(Stroke::new(1.8_f32, Color32::from_rgb(0xFB, 0x71, 0x85)))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::symmetric(12, 8))
                        .show(ui, |ui| {
                            ui.set_max_width(520.0);
                            ui.label(
                                RichText::new(&self.die_audit.warning_message)
                                    .strong()
                                    .size(11.0)
                                    .color(theme::CREAM),
                            );
                            ui.add_space(4.0);
                            if ui.button(tr("← Volver a Etapa 3 para Corregir la Línea de Margen", "← Return to Stage 3 to Fix Margin Line", "← Voltar à Etapa 3 para Corrigir Término")).clicked() {
                                action = DesignAction::ReturnToMargin;
                            }
                        });
                });
        }

        // ==================================================================
        // PANEL DE CONECTOR DE 3 VISTAS 3D (Inferior al seleccionar Conectores)
        // ==================================================================
        if self.tool_mode == DesignToolMode::Connector && !self.connectors.is_empty() {
            let (msg_opt, proceed_now) = self.draw_3shape_connector_inspector(
                ctx,
                renderer,
                case,
                case_manager,
                library_manager,
            );
            if let Some(msg) = msg_opt {
                action = DesignAction::StatusMessage(msg);
            }
            if proceed_now {
                action = DesignAction::ProceedToExport;
            }
        }

        // Botones sutiles Undo / Redo en el centro inferior (se elevan si la barra colapsada de conectores está visible)
        if !self.is_3shape_connector_dock_open() {
            let has_collapsed_conn_bar =
                self.tool_mode == DesignToolMode::Connector && !self.connectors.is_empty();
            let d4_pill_y = if has_collapsed_conn_bar { -72.0 } else { -34.0 };
            let (d4_undo, d4_redo) = theme::show_subtle_undo_redo_pill_offset(
                ctx,
                "d4_undo_redo_pill",
                !self.undo_stack.is_empty(),
                !self.redo_stack.is_empty(),
                self.undo_stack.len(),
                self.redo_stack.len(),
                d4_pill_y,
            );
            if d4_undo && self.undo(case, case_manager) {
                action = DesignAction::StatusMessage(
                    tr("↺ Deshacer aplicado en Diseño.", "↺ Undo applied in Design.", "↺ Desfazer aplicado no Desenho.").to_string(),
                );
            } else if d4_redo && self.redo(case, case_manager) {
                action = DesignAction::StatusMessage(
                    tr("↻ Rehacer aplicado en Diseño.", "↻ Redo applied in Design.", "↻ Refazer aplicado no Desenho.").to_string(),
                );
            }
        }

        // ==================================================================
        // BOTÓN FLOTANTE INFERIOR DERECHO: Siguiente (5. Diseño Libre o Exportar STL)
        // (Cuando el dock de conectores está abierto, el botón se integra en su barra superior
        // para no superponerse nunca con "Herramientas Inteligentes".)
        // ==================================================================
        if !self.is_3shape_connector_dock_open() {
            let next_y_off = if self.tool_mode == DesignToolMode::Connector && !self.connectors.is_empty() {
                -68.0
            } else {
                -34.0
            };
            Area::new(egui::Id::new("d4_next_bar"))
                .anchor(Align2::RIGHT_BOTTOM, egui::vec2(-14.0, next_y_off))
                .order(Order::Foreground)
                .show(ctx, |ui| {
                    let no_margin = case
                        .get_active_unit()
                        .map(|u| !u.requires_margin())
                        .unwrap_or(false);
                    let can_proceed = no_margin || self.die_audit.valid_for_production;
                    Frame::NONE
                        .fill(theme::floating_bar_fill())
                        .stroke(Stroke::new(
                            1.5_f32,
                            if can_proceed {
                                theme::accent_emerald()
                            } else {
                                Color32::from_rgb(0xFB, 0x71, 0x85)
                            },
                        ))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::same(6))
                        .show(ui, |ui| {
                            let next_lbl = if case.is_diagnostic_waxup_only() {
                                tr(
                                    "Fusión Mock-Up y Exportar STL  →",
                                    "Mock-Up Fusion & STL Export  →",
                                    "Fusão Mock-Up e Exportar STL  →",
                                )
                            } else if case.needs_free_design_stage() {
                                tr("Siguiente: 5. Diseño Libre  →", "Next: 5. Free Design  →", "Próximo: 5. Desenho Livre  →")
                            } else {
                                tr("Validar CAM y Exportar STL Final  →", "CAM Check & Export Final STL  →", "Validar CAM e Exportar STL Final  →")
                            };
                            ui.add_enabled_ui(can_proceed, |ui| {
                                if theme::primary_button(ui, next_lbl).clicked() {
                                    let mut ok_to_go = true;
                                    if !no_margin && !self.is_adapted_to_margin && case.margin_points.len() >= 8 {
                                        if let Err(e) = self.generate_crown_now(case, case_manager, library_manager) {
                                            action = DesignAction::StatusMessage(e);
                                            ok_to_go = false;
                                        }
                                    }
                                    if ok_to_go {
                                        self.save_all_restorations(case, case_manager);
                                        action = DesignAction::ProceedToExport;
                                    }
                                }
                            });
                        });
                });
        }

        action
    }

    fn draw_3shape_connector_inspector(
        &mut self,
        ctx: &egui::Context,
        renderer: &Arc<Mutex<GlViewportRenderer>>,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        library_manager: &ToothLibraryManager,
    ) -> (Option<String>, bool) {
        let mut status_msg: Option<String> = None;
        let mut proceed_to_export = false;
        let ci = self.active_connector_idx.min(self.connectors.len() - 1);

        if !self.show_3shape_connector_dock {
            Area::new(egui::Id::new("d4_conn_dock_collapsed"))
                .anchor(Align2::CENTER_BOTTOM, egui::vec2(0.0, -30.0))
                .order(Order::Foreground)
                .show(ctx, |ui| {
                    Frame::NONE
                        .fill(theme::floating_bar_fill())
                        .stroke(Stroke::new(1.2_f32, theme::accent_emerald()))
                        .corner_radius(CornerRadius::same(7))
                        .inner_margin(Margin::symmetric(10, 5))
                        .show(ui, |ui| {
                            if let Some(cr) = self.connectors.get(ci) {
                                ui.horizontal(|ui| {
                                    ui.label(
                                        RichText::new(format!(
                                            "🔗 #{}↔#{} | {:.1} mm²",
                                            cr.tooth_a, cr.tooth_b, cr.area_mm2
                                        ))
                                        .strong()
                                        .size(11.0),
                                    );
                                    if theme::accent_button(
                                        ui,
                                        tr(
                                            "⏶ Abrir Editor de Nodos de Conector",
                                            "⏶ Open Connector Node Editor",
                                            "⏶ Abrir Editor de Nós do Conector",
                                        ),
                                    )
                                    .clicked()
                                    {
                                        self.show_3shape_connector_dock = true;
                                    }
                                });
                            }
                        });
                });
            return (None, false);
        }

        let Some(cr_snap) = self.connectors.get(ci).map(|cr| {
            (
                cr.tooth_a,
                cr.tooth_b,
                cr.frame.clone(),
                cr.bl_sign,
                cr.waist_ring.clone(),
                cr.node_pts,
                cr.center_pt,
                cr.ring_a_3d.clone(),
                cr.ring_a_nodes,
                cr.anchor_a,
                cr.ring_b_3d.clone(),
                cr.ring_b_nodes,
                cr.anchor_b,
                cr.area_mm2,
                cr.min_area_mm2,
                cr.height_mm,
                cr.width_mm,
            )
        }) else {
            return (None, false);
        };
        let (
            tooth_a,
            tooth_b,
            fr,
            bl_sign,
            waist_ring,
            waist_nodes,
            waist_center,
            ring_a_3d,
            ring_a_nodes,
            anchor_a,
            ring_b_3d,
            ring_b_nodes,
            anchor_b,
            area_mm2,
            min_area_mm2,
            height_mm,
            width_mm,
        ) = cr_snap;

        // Auto-initialize the 3 independent 3D cameras when switching connector pairs
        if self.conn_pane_cam_pair != Some((tooth_a, tooth_b)) {
            self.reset_connector_pane_camera(ci, 1, case.tooth_number);
            self.reset_connector_pane_camera(ci, 0, case.tooth_number);
            self.reset_connector_pane_camera(ci, 2, case.tooth_number);
            self.conn_pane_cam_pair = Some((tooth_a, tooth_b));
        }

        // Upload 3D meshes for the 3 interactive OpenGL sub-viewports (Tooth A, Center Connector, Tooth B)
        let mut layers_pane_a = Vec::new();
        let mut layers_pane_c = Vec::new();
        let mut layers_pane_b = Vec::new();
        if let Ok(mut guard) = renderer.lock() {
            if let Some((ma, rev_a)) = self.unit_mesh_and_rev(tooth_a, case.tooth_number) {
                let key_a = format!("d4_cpane_unit_{}", tooth_a);
                guard.ensure_mesh_uploaded(&key_a, rev_a, ma, ColorMapKind::Solid);
                let mut sp = RenderLayerSpec::solid(key_a, rev_a, [0.95, 0.89, 0.76], 1.0);
                sp.specular = 0.52;
                sp.shininess = 34.0;
                layers_pane_a.push(sp);

                if let Some(ua) = case.restorations.get(&tooth_a) {
                    if ua.requires_margin() && ua.margin_points.len() >= 4 {
                        let key_ma = format!("d4_cpane_marg_{}", tooth_a);
                        if !guard.is_mesh_current(&key_ma, rev_a) {
                            let mp: Vec<Vec3> =
                                ua.margin_points.iter().map(|p| Vec3::from_array(*p)).collect();
                            let tube = build_tube_mesh(&mp, 0.036, !ua.is_veneer(), 8);
                            guard.ensure_mesh_uploaded(&key_ma, rev_a, &tube, ColorMapKind::Solid);
                        }
                        let mut sp_m =
                            RenderLayerSpec::solid(key_ma, rev_a, [0.10, 0.85, 0.58], 1.0);
                        sp_m.clip_affected = false;
                        layers_pane_a.push(sp_m);
                    }
                }
            }
            if let Some((mb, rev_b)) = self.unit_mesh_and_rev(tooth_b, case.tooth_number) {
                let key_b = format!("d4_cpane_unit_{}", tooth_b);
                guard.ensure_mesh_uploaded(&key_b, rev_b, mb, ColorMapKind::Solid);
                let mut sp = RenderLayerSpec::solid(key_b, rev_b, [0.95, 0.89, 0.76], 1.0);
                sp.specular = 0.52;
                sp.shininess = 34.0;
                layers_pane_b.push(sp);

                if let Some(ub) = case.restorations.get(&tooth_b) {
                    if ub.requires_margin() && ub.margin_points.len() >= 4 {
                        let key_mb = format!("d4_cpane_marg_{}", tooth_b);
                        if !guard.is_mesh_current(&key_mb, rev_b) {
                            let mp: Vec<Vec3> =
                                ub.margin_points.iter().map(|p| Vec3::from_array(*p)).collect();
                            let tube = build_tube_mesh(&mp, 0.036, !ub.is_veneer(), 8);
                            guard.ensure_mesh_uploaded(&key_mb, rev_b, &tube, ColorMapKind::Solid);
                        }
                        let mut sp_m =
                            RenderLayerSpec::solid(key_mb, rev_b, [0.10, 0.85, 0.58], 1.0);
                        sp_m.clip_affected = false;
                        layers_pane_b.push(sp_m);
                    }
                }
            }
            if let Some(cr) = self.connectors.get(ci) {
                if !cr.mesh.is_empty() {
                    let key_c = format!("d4_conn_{}_{}", cr.tooth_a, cr.tooth_b);
                    guard.ensure_mesh_uploaded(&key_c, cr.rev, &cr.mesh, ColorMapKind::Solid);
                    let low_a = cr.area_mm2 + 0.05 < cr.min_area_mm2;
                    let tint = if low_a {
                        [0.96, 0.62, 0.14]
                    } else {
                        [0.12, 0.88, 0.62]
                    };
                    let mut sp_c = RenderLayerSpec::solid(key_c, cr.rev, tint, 0.26);
                    sp_c.specular = 0.45;
                    sp_c.shininess = 28.0;
                    layers_pane_c.push(sp_c);
                }
            }
        }

        let light = theme::is_light();
        let panel_bg = if light {
            Color32::from_rgba_unmultiplied(0xEC, 0xEA, 0xE6, 248)
        } else {
            Color32::from_rgba_unmultiplied(0x1E, 0x09, 0x26, 248)
        };
        let pane_bg = if light {
            Color32::from_rgb(0xDF, 0xDD, 0xD8)
        } else {
            Color32::from_rgb(0x28, 0x0C, 0x33)
        };
        let hdr_bg = if light {
            Color32::from_rgb(0xD2, 0xCF, 0xCA)
        } else {
            Color32::from_rgb(0x34, 0x11, 0x42)
        };
        let hdr_text = if light {
            Color32::from_rgb(0x1E, 0x10, 0x28)
        } else {
            theme::CREAM
        };
        let border_col = if light {
            Color32::from_rgb(0x88, 0x84, 0x80)
        } else {
            theme::border_plum()
        };

        let mut next_conn_idx: Option<usize> = None;
        let mut focus_cam = false;
        let mut copy_a_to_b = false;
        let mut copy_b_to_a = false;
        let mut fit_min_waist = false;
        let mut reset_which: Option<u8> = None;
        let mut reset_cam_which: Option<u8> = None;
        let mut zoom_delta: Option<(u8, f32)> = None;
        let mut cam_zoom_delta: Option<(u8, f32)> = None;
        let mut cam_orbit_step: Option<(u8, egui::Vec2, bool, bool, egui::Rect)> = None;
        let mut dragged_world: Option<(usize, Vec3)> = None;
        let mut dragged_ray_pane: Option<(u8, usize, Vec3, Vec3, Vec3)> = None;
        let mut drag_started_here = false;
        let mut drag_ended_here = false;
        let mut trigger_proceed = false;

        let dock_w = (ctx.screen_rect().width() - 28.0).clamp(640.0, 1280.0);
        let col_gap = 4.0_f32;
        let pane_w = ((dock_w - col_gap * 2.0) / 3.0).max(180.0);
        let pane_h = 204.0_f32;

        let no_margin = case
            .get_active_unit()
            .map(|u| !u.requires_margin())
            .unwrap_or(false);
        let can_proceed = no_margin || self.die_audit.valid_for_production;
        let next_lbl = if case.is_diagnostic_waxup_only() {
            tr("Fusión Mock-Up →", "Mock-Up Fusion →", "Fusão Mock-Up →")
        } else if case.has_bridge() {
            tr(
                "Siguiente: Esculpir Puente Unido →",
                "Next: Final Bridge Sculpting →",
                "Próximo: Escultura da Ponte →",
            )
        } else {
            tr("Validar CAM y Exportar →", "CAM Check & Export →", "Validar CAM e Exportar →")
        };

        let cam_a_snap = self.conn_pane_cam_a.clone();
        let cam_c_snap = self.conn_pane_cam_c.clone();
        let cam_b_snap = self.conn_pane_cam_b.clone();

        Area::new(egui::Id::new("d4_conn_dock"))
            .anchor(Align2::CENTER_BOTTOM, egui::vec2(0.0, -28.0))
            .order(Order::Foreground)
            .show(ctx, |ui| {
                Frame::NONE
                    .fill(panel_bg)
                    .stroke(Stroke::new(1.3_f32, border_col))
                    .corner_radius(CornerRadius::same(7))
                    .inner_margin(Margin::same(5))
                    .show(ui, |ui| {
                        ui.set_width(dock_w);

                        // Top Connector Selector + Quick Actions + Integrated Next Stage Button
                        let (top_rect, _) =
                            ui.allocate_exact_size(egui::vec2(dock_w, 24.0), Sense::hover());
                        let mut top_ui = ui.new_child(
                            egui::UiBuilder::new()
                                .max_rect(top_rect)
                                .layout(egui::Layout::left_to_right(egui::Align::Center)),
                        );
                        top_ui.label(
                            RichText::new(tr(
                                "🔗 Editor de Conector:",
                                "🔗 Connector Editor:",
                                "🔗 Editor de Conector:",
                            ))
                            .strong()
                            .size(10.8)
                            .color(hdr_text),
                        );
                        for (idx, cr) in self.connectors.iter().enumerate() {
                            let is_sel = idx == ci;
                            let ok_a = cr.area_mm2 + 0.05 >= cr.min_area_mm2;
                            let txt = format!(
                                "#{}↔#{} ({:.1}mm² {})",
                                cr.tooth_a,
                                cr.tooth_b,
                                cr.area_mm2,
                                if ok_a { "✔" } else { "⚠" }
                            );
                            let tc = if is_sel && light {
                                Color32::WHITE
                            } else if ok_a {
                                theme::accent_emerald()
                            } else {
                                theme::accent_amber()
                            };
                            if top_ui
                                .selectable_label(is_sel, RichText::new(txt).size(10.0).color(tc))
                                .clicked()
                            {
                                next_conn_idx = Some(idx);
                            }
                        }

                        top_ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui
                                .small_button("⏷")
                                .on_hover_text(tr("Minimizar panel", "Collapse panel", "Recolher painel"))
                                .clicked()
                            {
                                self.show_3shape_connector_dock = false;
                            }
                            ui.add_enabled_ui(can_proceed, |ui| {
                                if theme::primary_button(ui, next_lbl).clicked() {
                                    trigger_proceed = true;
                                }
                            });
                            if ui
                                .small_button(tr("🎯 Enfocar 3D", "🎯 Focus 3D", "🎯 Focar 3D"))
                                .clicked()
                            {
                                focus_cam = true;
                            }
                        });

                        ui.add_space(3.0);

                        let ptr_pos =
                            ui.input(|i| i.pointer.interact_pos().or_else(|| i.pointer.hover_pos()));
                        let primary_pressed = ui.input(|i| i.pointer.primary_pressed());
                        let primary_down = ui.input(|i| i.pointer.primary_down());
                        let primary_released = ui.input(|i| i.pointer.primary_released());
                        let secondary_pressed = ui.input(|i| i.pointer.secondary_pressed());
                        let secondary_down = ui.input(|i| i.pointer.secondary_down());
                        let middle_pressed =
                            ui.input(|i| i.pointer.button_pressed(egui::PointerButton::Middle));
                        let middle_down = ui.input(|i| i.pointer.middle_down());
                        let shift_down = ui.input(|i| i.modifiers.shift);
                        let ctrl_down = ui.input(|i| i.modifiers.ctrl || i.modifiers.command);
                        let alt_down = ui.input(|i| i.modifiers.alt);
                        let ptr_delta = ui.input(|i| i.pointer.delta());

                        let mut hovered_any_in_pane: Option<usize> = None;

                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = col_gap;

                            // Shared 3D OpenGL sub-viewport renderer across Left (Tooth A), Center (Min Thickness Area), Right (Tooth B)
                            let mut draw_pane = |pane_which: u8| {
                                let (pane_rect, _) =
                                    ui.allocate_exact_size(egui::vec2(pane_w, pane_h), Sense::hover());
                                let hdr_strip = egui::Rect::from_min_max(
                                    Pos2::new(pane_rect.left() + 1.0, pane_rect.top() + 1.0),
                                    Pos2::new(pane_rect.right() - 1.0, pane_rect.top() + 23.0),
                                );
                                let hdr_inner = hdr_strip.shrink2(egui::vec2(5.0, 1.0));
                                let canvas_rect = egui::Rect::from_min_max(
                                    Pos2::new(pane_rect.left() + 2.0, pane_rect.top() + 24.0),
                                    Pos2::new(pane_rect.right() - 2.0, pane_rect.bottom() - 2.0),
                                );

                                ui.painter().rect(
                                    pane_rect,
                                    CornerRadius::same(4),
                                    pane_bg,
                                    Stroke::new(1.0_f32, border_col),
                                    egui::StrokeKind::Inside,
                                );
                                ui.painter().rect_filled(
                                    hdr_strip,
                                    CornerRadius {
                                        nw: 3,
                                        ne: 3,
                                        sw: 0,
                                        se: 0,
                                    },
                                    hdr_bg,
                                );
                                ui.painter().line_segment(
                                    [
                                        Pos2::new(pane_rect.left() + 1.0, pane_rect.top() + 23.0),
                                        Pos2::new(pane_rect.right() - 1.0, pane_rect.top() + 23.0),
                                    ],
                                    Stroke::new(1.0_f32, border_col),
                                );

                                // Header Strip (strictly bounded inside `hdr_inner`)
                                let mut hdr_ui = ui.new_child(
                                    egui::UiBuilder::new()
                                        .max_rect(hdr_inner)
                                        .layout(egui::Layout::left_to_right(egui::Align::Center)),
                                );
                                match pane_which {
                                    1 => {
                                        hdr_ui.label(
                                            RichText::new(format!(
                                                "{} #{}",
                                                tr("Forma en", "Shape on", "Forma em"),
                                                tooth_a
                                            ))
                                            .strong()
                                            .size(10.5)
                                            .color(hdr_text),
                                        );
                                        hdr_ui.with_layout(
                                            egui::Layout::right_to_left(egui::Align::Center),
                                            |ui| {
                                                if ui
                                                    .small_button(tr("Copiar →", "Copy →", "Copiar →"))
                                                    .clicked()
                                                {
                                                    copy_a_to_b = true;
                                                }
                                                if ui
                                                    .small_button("⟲")
                                                    .on_hover_text(tr(
                                                        "Restablecer vista 3D del diente",
                                                        "Reset 3D tooth view",
                                                        "Redefinir vista 3D do dente",
                                                    ))
                                                    .clicked()
                                                {
                                                    reset_cam_which = Some(1);
                                                }
                                            },
                                        );
                                    }
                                    0 => {
                                        let ok_a = area_mm2 + 0.05 >= min_area_mm2;
                                        hdr_ui.label(
                                            RichText::new(tr(
                                                "Área de grosor mínimo",
                                                "Min. Thickness Area",
                                                "Área de Espessura Mín.",
                                            ))
                                            .strong()
                                            .size(10.5)
                                            .color(hdr_text),
                                        );
                                        hdr_ui.with_layout(
                                            egui::Layout::right_to_left(egui::Align::Center),
                                            |ui| {
                                                if ui
                                                    .small_button("⟲")
                                                    .on_hover_text(tr(
                                                        "Restablecer vista 3D central",
                                                        "Reset center 3D view",
                                                        "Redefinir vista 3D central",
                                                    ))
                                                    .clicked()
                                                {
                                                    reset_cam_which = Some(0);
                                                }
                                                if ui
                                                    .small_button(format!("≥ {:.1}", min_area_mm2))
                                                    .on_hover_text(tr(
                                                        "Ajustar área mínima requerida",
                                                        "Fit required minimum area",
                                                        "Ajustar área mínima exigida",
                                                    ))
                                                    .clicked()
                                                {
                                                    fit_min_waist = true;
                                                }
                                                if ui
                                                    .small_button("+")
                                                    .on_hover_text(tr(
                                                        "Aumentar grosor del conector central",
                                                        "Increase middle connector thickness",
                                                        "Aumentar espessura do conector central",
                                                    ))
                                                    .clicked()
                                                {
                                                    zoom_delta = Some((0, 1.0));
                                                }
                                                if ui
                                                    .small_button("−")
                                                    .on_hover_text(tr(
                                                        "Reducir grosor del conector central",
                                                        "Decrease middle connector thickness",
                                                        "Reduzir espessura do conector central",
                                                    ))
                                                    .clicked()
                                                {
                                                    zoom_delta = Some((0, -1.0));
                                                }
                                                ui.label(
                                                    RichText::new(format!("{:.1} mm²", area_mm2))
                                                        .strong()
                                                        .size(10.4)
                                                        .color(if ok_a {
                                                            theme::accent_emerald()
                                                        } else {
                                                            theme::accent_amber()
                                                        }),
                                                );
                                            },
                                        );
                                    }
                                    _ => {
                                        if hdr_ui
                                            .small_button(tr("← Copiar", "← Copy", "← Copiar"))
                                            .clicked()
                                        {
                                            copy_b_to_a = true;
                                        }
                                        if hdr_ui
                                            .small_button("⟲")
                                            .on_hover_text(tr(
                                                "Restablecer vista 3D del diente",
                                                "Reset 3D tooth view",
                                                "Redefinir vista 3D do dente",
                                            ))
                                            .clicked()
                                        {
                                            reset_cam_which = Some(2);
                                        }
                                        hdr_ui.with_layout(
                                            egui::Layout::right_to_left(egui::Align::Center),
                                            |ui| {
                                                ui.label(
                                                    RichText::new(format!(
                                                        "{} #{}",
                                                        tr("Forma en", "Shape on", "Forma em"),
                                                        tooth_b
                                                    ))
                                                    .strong()
                                                    .size(10.5)
                                                    .color(hdr_text),
                                                );
                                            },
                                        );
                                    }
                                }

                                let resp = ui.interact(
                                    canvas_rect,
                                    ui.id().with(("conn_pane_3d_cvs", ci, pane_which)),
                                    Sense::click_and_drag(),
                                );
                                let painter = ui.painter().with_clip_rect(canvas_rect);

                                let (pane_cam, pane_layers, curve_3d, nodes_3d, center_3d, base_ni) =
                                    match pane_which {
                                        1 => (
                                            &cam_a_snap,
                                            layers_pane_a.clone(),
                                            &ring_a_3d,
                                            &ring_a_nodes,
                                            anchor_a,
                                            9usize,
                                        ),
                                        0 => (
                                            &cam_c_snap,
                                            layers_pane_c.clone(),
                                            &waist_ring,
                                            &waist_nodes,
                                            waist_center,
                                            0usize,
                                        ),
                                        _ => (
                                            &cam_b_snap,
                                            layers_pane_b.clone(),
                                            &ring_b_3d,
                                            &ring_b_nodes,
                                            anchor_b,
                                            18usize,
                                        ),
                                    };

                                // 1. Live Hardware OpenGL 3D Sub-Viewport (3D Tooth + Cervical Margin / 3D Connector)
                                painter.add(make_viewport_paint_callback(
                                    Arc::clone(renderer),
                                    canvas_rect,
                                    pane_cam,
                                    pane_layers,
                                    None,
                                ));

                                let proj_3d = |pt: Vec3| -> Pos2 {
                                    pane_cam
                                        .world_to_screen(pt, canvas_rect)
                                        .unwrap_or_else(|| canvas_rect.center())
                                };

                                // In Center pane, draw 3D-projected dashed crosshairs + ghost outlines of Ring A and Ring B
                                if pane_which == 0 {
                                    let cross_col = if light {
                                        Color32::from_rgb(0x8A, 0x85, 0x80)
                                    } else {
                                        Color32::from_rgb(0x88, 0x6A, 0x99)
                                    };
                                    let h0 = proj_3d(fr.center - fr.v_bl * 4.5);
                                    let h1 = proj_3d(fr.center + fr.v_bl * 4.5);
                                    let v0 = proj_3d(fr.center - fr.u_occ * 4.5);
                                    let v1 = proj_3d(fr.center + fr.u_occ * 4.5);
                                    painter.add(egui::Shape::dashed_line(
                                        &[h0, h1],
                                        Stroke::new(1.0_f32, cross_col),
                                        4.0_f32,
                                        4.0_f32,
                                    ));
                                    painter.add(egui::Shape::dashed_line(
                                        &[v0, v1],
                                        Stroke::new(1.0_f32, cross_col),
                                        4.0_f32,
                                        4.0_f32,
                                    ));
                                    let ghost_col =
                                        Color32::from_rgba_unmultiplied(140, 155, 168, 115);
                                    if ring_a_3d.len() >= 3 {
                                        let ga: Vec<Pos2> =
                                            ring_a_3d.iter().map(|&p| proj_3d(p)).collect();
                                        painter.add(egui::Shape::closed_line(
                                            ga,
                                            Stroke::new(1.0_f32, ghost_col),
                                        ));
                                    }
                                    if ring_b_3d.len() >= 3 {
                                        let gb: Vec<Pos2> =
                                            ring_b_3d.iter().map(|&p| proj_3d(p)).collect();
                                        painter.add(egui::Shape::closed_line(
                                            gb,
                                            Stroke::new(1.0_f32, ghost_col),
                                        ));
                                    }
                                }

                                // 2. 3D-Projected Closed Green Connector Spline + Center Fill
                                let curve_scr: Vec<Pos2> =
                                    curve_3d.iter().map(|&p| proj_3d(p)).collect();
                                let ctr_scr = proj_3d(center_3d);
                                if curve_scr.len() >= 3 {
                                    let fill_col = if pane_which == 0 {
                                        if area_mm2 + 0.05 < min_area_mm2 {
                                            Color32::from_rgba_unmultiplied(245, 158, 11, 56)
                                        } else {
                                            Color32::from_rgba_unmultiplied(16, 185, 129, 52)
                                        }
                                    } else {
                                        Color32::from_rgba_unmultiplied(16, 185, 129, 32)
                                    };
                                    let mut fan = egui::epaint::Mesh::default();
                                    fan.vertices.push(egui::epaint::Vertex {
                                        pos: ctr_scr,
                                        uv: egui::epaint::WHITE_UV,
                                        color: fill_col,
                                    });
                                    for &sp in &curve_scr {
                                        fan.vertices.push(egui::epaint::Vertex {
                                            pos: sp,
                                            uv: egui::epaint::WHITE_UV,
                                            color: fill_col,
                                        });
                                    }
                                    let m = curve_scr.len() as u32;
                                    for k in 0..m {
                                        fan.indices.extend_from_slice(&[0, 1 + k, 1 + ((k + 1) % m)]);
                                    }
                                    painter.add(egui::Shape::mesh(fan));
                                    let line_col = if pane_which == 0 && area_mm2 + 0.05 < min_area_mm2 {
                                        Color32::from_rgb(0xD9, 0x77, 0x06)
                                    } else {
                                        Color32::from_rgb(0x16, 0x9E, 0x4E)
                                    };
                                    painter.add(egui::Shape::closed_line(
                                        curve_scr,
                                        Stroke::new(1.8_f32, line_col),
                                    ));
                                }

                                // 3. Collect all 9 interactive handle screen positions
                                let mut handles_scr: [(usize, Pos2); 9] = [(0, Pos2::ZERO); 9];
                                for k in 0..8 {
                                    handles_scr[k] = (base_ni + k, proj_3d(nodes_3d[k]));
                                }
                                handles_scr[8] = (base_ni + 8, ctr_scr);

                                // 4. Hit-testing, hover sync, 3D Node Drag vs 3D Camera Orbit/Zoom/Pan
                                let ptr_in_canvas = ptr_pos
                                    .map(|p| canvas_rect.contains(p))
                                    .unwrap_or(false);

                                let mut hovered_node_here: Option<usize> = None;
                                if resp.hovered() || ptr_in_canvas {
                                    let scroll_y = ui.input(|i| i.smooth_scroll_delta.y);
                                    if scroll_y.abs() > 0.01 {
                                        if ctrl_down {
                                            zoom_delta = Some((pane_which, scroll_y));
                                        } else {
                                            cam_zoom_delta = Some((pane_which, scroll_y));
                                        }
                                    }
                                    if let Some(hp) = ptr_pos {
                                        let mut best_ni = None;
                                        let mut best_d = 15.0_f32;
                                        if hp.distance(handles_scr[8].1) <= 13.5 {
                                            best_ni = Some(handles_scr[8].0);
                                        } else {
                                            for &(ni, sp) in &handles_scr {
                                                let d = hp.distance(sp);
                                                if d <= best_d {
                                                    best_d = d;
                                                    best_ni = Some(ni);
                                                }
                                            }
                                        }
                                        if let Some(ni) = best_ni {
                                            hovered_node_here = Some(ni);
                                            hovered_any_in_pane = Some(ni);
                                            ctx.set_cursor_icon(egui::CursorIcon::Grab);
                                        }
                                    }
                                }

                                if resp.double_clicked() {
                                    if hovered_node_here.is_some() {
                                        reset_which = Some(pane_which);
                                    } else {
                                        reset_cam_which = Some(pane_which);
                                    }
                                }

                                // Right-click or Middle-click inside canvas starts 3D camera orbit/pan
                                if ptr_in_canvas && (secondary_pressed || middle_pressed) {
                                    self.active_conn_pane_orbit =
                                        Some((pane_which, middle_pressed || shift_down));
                                    self.active_conn_node = None;
                                    self.active_conn_drag_in_2d_dock = false;
                                }

                                // Left-click inside canvas: if on a node (<= 15 px), drag that node in 3D;
                                // otherwise rotate/orbit the 3D tooth model!
                                if primary_pressed && ptr_in_canvas {
                                    if let Some(pos) = ptr_pos {
                                        let mut best_ni = None;
                                        let mut best_d = 15.5_f32;
                                        if pos.distance(handles_scr[8].1) <= 13.5 {
                                            best_ni = Some(handles_scr[8].0);
                                        } else {
                                            for &(ni, sp) in &handles_scr {
                                                let d = pos.distance(sp);
                                                if d <= best_d {
                                                    best_d = d;
                                                    best_ni = Some(ni);
                                                }
                                            }
                                        }
                                        if let Some(ni) = best_ni {
                                            self.active_conn_node = Some((ci, ni));
                                            self.active_conn_drag_in_2d_dock = true;
                                            self.active_conn_pane_orbit = None;
                                            drag_started_here = true;
                                        } else {
                                            self.active_conn_pane_orbit =
                                                Some((pane_which, shift_down));
                                            self.active_conn_node = None;
                                            self.active_conn_drag_in_2d_dock = false;
                                        }
                                    }
                                }

                                // Process active 3D camera orbit / pan for this container
                                if let Some((orb_pane, is_pan)) = self.active_conn_pane_orbit {
                                    if orb_pane == pane_which {
                                        if primary_down || secondary_down || middle_down {
                                            ctx.set_cursor_icon(egui::CursorIcon::Grabbing);
                                            if ptr_delta.length_sq() > 1e-6 {
                                                cam_orbit_step = Some((
                                                    pane_which,
                                                    ptr_delta,
                                                    is_pan || middle_down || shift_down,
                                                    alt_down,
                                                    canvas_rect,
                                                ));
                                            }
                                        } else {
                                            self.active_conn_pane_orbit = None;
                                        }
                                    }
                                }

                                // Process active 3D raycast node drag for this container
                                if self.active_conn_drag_in_2d_dock && primary_down {
                                    if let (Some((aci, ani)), Some(pos)) =
                                        (self.active_conn_node, ptr_pos)
                                    {
                                        if aci == ci && (base_ni..=(base_ni + 8)).contains(&ani) {
                                            ctx.set_cursor_icon(egui::CursorIcon::Grabbing);
                                            let clamped = Pos2::new(
                                                pos.x.clamp(
                                                    canvas_rect.left() + 4.0,
                                                    canvas_rect.right() - 4.0,
                                                ),
                                                pos.y.clamp(
                                                    canvas_rect.top() + 4.0,
                                                    canvas_rect.bottom() - 4.0,
                                                ),
                                            );
                                            let (ro, rd) = pane_cam.screen_ray(clamped, canvas_rect);
                                            let cam_f = pane_cam.forward();
                                            if pane_which == 0 {
                                                let plane_pt = if ani == 8 {
                                                    fr.base_center
                                                } else {
                                                    fr.center
                                                };
                                                let plane_n = if rd.dot(fr.t_axis).abs() >= 0.20 {
                                                    fr.t_axis
                                                } else {
                                                    cam_f
                                                };
                                                let denom = rd.dot(plane_n);
                                                if denom.abs() > 1e-5 {
                                                    let t_hit =
                                                        (plane_pt - ro).dot(plane_n) / denom;
                                                    dragged_world = Some((ani, ro + rd * t_hit));
                                                }
                                            } else {
                                                dragged_ray_pane =
                                                    Some((pane_which, ani, ro, rd, cam_f));
                                            }
                                        }
                                    }
                                }

                                if primary_released || resp.drag_stopped() {
                                    if let Some((aci, ani)) = self.active_conn_node {
                                        if aci == ci && (base_ni..=(base_ni + 8)).contains(&ani) {
                                            drag_ended_here = true;
                                        }
                                    }
                                }

                                // 5. Render 8 Royal-Blue Perimeter Spheres & 1 Central Pearl-White Sphere
                                for (idx_h, &(ni, sp)) in handles_scr.iter().enumerate() {
                                    let is_hi = self.active_conn_node == Some((ci, ni))
                                        || self.hovered_conn_node == Some((ci, ni));
                                    if idx_h == 8 {
                                        let r = if is_hi { 8.0 } else { 6.8 };
                                        painter.circle_filled(
                                            sp + egui::vec2(1.0, 1.2),
                                            r,
                                            Color32::from_rgba_unmultiplied(0, 0, 0, 60),
                                        );
                                        painter.circle_filled(sp, r, Color32::from_rgb(0xEC, 0xF2, 0xEF));
                                        painter.circle_filled(
                                            sp - egui::vec2(1.8, 1.8),
                                            r * 0.42,
                                            Color32::WHITE,
                                        );
                                        painter.circle_stroke(
                                            sp,
                                            r,
                                            Stroke::new(
                                                if is_hi { 2.0_f32 } else { 1.1_f32 },
                                                if is_hi {
                                                    Color32::from_rgb(0x38, 0xBD, 0xF8)
                                                } else {
                                                    Color32::from_rgb(0x64, 0x74, 0x8B)
                                                },
                                            ),
                                        );
                                    } else {
                                        let r = if is_hi { 6.4 } else { 5.0 };
                                        painter.circle_filled(
                                            sp,
                                            r,
                                            if is_hi {
                                                Color32::from_rgb(0x38, 0xBD, 0xF8)
                                            } else {
                                                Color32::from_rgb(0x12, 0x35, 0xB8)
                                            },
                                        );
                                        painter.circle_filled(
                                            sp - egui::vec2(1.2, 1.2),
                                            r * 0.36,
                                            Color32::from_rgb(0x93, 0xC5, 0xFD),
                                        );
                                        painter.circle_stroke(
                                            sp,
                                            r,
                                            Stroke::new(1.0_f32, Color32::from_rgb(0x0A, 0x1E, 0x6B)),
                                        );
                                    }
                                }

                                // 6. Dynamic 3D Orientation Labels ("Lingual", "Facial", "Oclusal", "Gingival", dimensions)
                                let lbl_col = if light {
                                    Color32::from_rgb(0x2B, 0x26, 0x30)
                                } else {
                                    Color32::from_rgb(0xD8, 0xCC, 0xE2)
                                };
                                let font_lbl = egui::FontId::proportional(9.5);
                                let (cam_right, _) = pane_cam.right_and_up();
                                let facial_on_right = (fr.v_bl * bl_sign).dot(cam_right) >= 0.0;
                                let (left_lbl, right_lbl) = if facial_on_right {
                                    ("Lingual", "Facial")
                                } else {
                                    ("Facial", "Lingual")
                                };
                                painter.text(
                                    Pos2::new(canvas_rect.left() + 4.0, canvas_rect.bottom() - 2.0),
                                    Align2::LEFT_BOTTOM,
                                    left_lbl,
                                    font_lbl.clone(),
                                    lbl_col,
                                );
                                painter.text(
                                    Pos2::new(canvas_rect.right() - 4.0, canvas_rect.bottom() - 2.0),
                                    Align2::RIGHT_BOTTOM,
                                    right_lbl,
                                    font_lbl.clone(),
                                    lbl_col,
                                );
                                if pane_which == 0 {
                                    painter.text(
                                        Pos2::new(canvas_rect.center().x, canvas_rect.top() + 2.0),
                                        Align2::CENTER_TOP,
                                        "Oclusal",
                                        font_lbl.clone(),
                                        lbl_col,
                                    );
                                    painter.text(
                                        Pos2::new(canvas_rect.center().x, canvas_rect.bottom() - 2.0),
                                        Align2::CENTER_BOTTOM,
                                        "Gingival",
                                        font_lbl.clone(),
                                        lbl_col,
                                    );
                                    painter.text(
                                        Pos2::new(canvas_rect.right() - 4.0, canvas_rect.top() + 2.0),
                                        Align2::RIGHT_TOP,
                                        format!("{:.1}×{:.1} mm", height_mm, width_mm),
                                        font_lbl,
                                        theme::accent_cyan(),
                                    );
                                }
                            };

                            draw_pane(1);
                            draw_pane(0);
                            draw_pane(2);
                        });

                        if hovered_any_in_pane.is_some() {
                            let new_hv = hovered_any_in_pane.map(|ni| (ci, ni));
                            if new_hv != self.hovered_conn_node {
                                self.hovered_conn_node = new_hv;
                                self.conn_overlay_rev = self.bump();
                            }
                        }
                    });
            });

        if trigger_proceed {
            let mut ok_to_go = true;
            if !no_margin && !self.is_adapted_to_margin && case.margin_points.len() >= 8 {
                if let Err(e) = self.generate_crown_now(case, case_manager, library_manager) {
                    status_msg = Some(e);
                    ok_to_go = false;
                }
            }
            if ok_to_go {
                self.save_all_restorations(case, case_manager);
                proceed_to_export = true;
            }
        }
        if let Some(nci) = next_conn_idx {
            self.active_connector_idx = nci;
            self.conn_pane_cam_pair = None;
            self.conn_overlay_rev = self.bump();
        }
        if focus_cam {
            let rad = Vec3::splat(7.5);
            self.camera.frame_bounds(fr.center - rad, fr.center + rad);
        }
        if let Some(rcw) = reset_cam_which {
            self.reset_connector_pane_camera(ci, rcw, case.tooth_number);
        }
        if let Some((pw, scroll_y)) = cam_zoom_delta {
            match pw {
                1 => self.conn_pane_cam_a.zoom(scroll_y),
                0 => self.conn_pane_cam_c.zoom(scroll_y),
                _ => self.conn_pane_cam_b.zoom(scroll_y),
            }
        }
        if let Some((pw, delta, do_pan, do_roll, cvs_rect)) = cam_orbit_step {
            let cam = match pw {
                1 => &mut self.conn_pane_cam_a,
                0 => &mut self.conn_pane_cam_c,
                _ => &mut self.conn_pane_cam_b,
            };
            if do_pan {
                cam.pan(delta, cvs_rect);
            } else if do_roll {
                cam.roll(delta.x);
            } else {
                cam.orbit(delta);
            }
        }
        if drag_started_here {
            self.push_undo(case);
            self.drag_conn_start_cfg = case.bridge_connectors.get(ci).cloned();
        }
        if let Some((pw, ani, ro, rd, cam_f)) = dragged_ray_pane {
            let target_fdi = if pw == 1 { tooth_a } else { tooth_b };
            let plane_pt = match ani {
                17 => fr.anchor_a,
                9..=16 => fr.ring_a_nodes[ani - 9],
                26 => fr.anchor_b,
                18..=25 => fr.ring_b_nodes[ani - 18],
                _ => fr.center,
            };
            let hit_opt = {
                let active_col = self.unit_collider(target_fdi, case.tooth_number);
                active_col
                    .and_then(|c| c.cast_ray(ro, rd, 250.0).map(|(_, p)| p))
                    .or_else(|| {
                        let denom = rd.dot(cam_f);
                        if denom.abs() > 1e-5 {
                            let t_hit = (plane_pt - ro).dot(cam_f) / denom;
                            let raw = ro + rd * t_hit;
                            Some(active_col.map(|c| c.project_point(raw)).unwrap_or(raw))
                        } else {
                            None
                        }
                    })
            };
            if let Some(hit_w) = hit_opt {
                dragged_world = Some((ani, hit_w));
            }
        }
        if let Some((ani, hit_w)) = dragged_world {
            self.apply_connector_node_drag_world(ci, ani, hit_w, case);
        }
        if drag_ended_here {
            self.active_conn_node = None;
            self.active_conn_drag_in_2d_dock = false;
            self.drag_conn_start_cfg = None;
            self.design_dirty_for_bridge = true;
            let _ = case_manager.save_case(case);
        }
        if copy_a_to_b && self.copy_connector_attachment_a_to_b(ci, case, case_manager) {
            status_msg = Some(format!(
                "{} #{} → #{}.",
                tr("Forma de unión copiada", "Attachment shape copied", "Forma de união copiada"),
                tooth_a,
                tooth_b
            ));
        }
        if copy_b_to_a && self.copy_connector_attachment_b_to_a(ci, case, case_manager) {
            status_msg = Some(format!(
                "{} #{} → #{}.",
                tr("Forma de unión copiada", "Attachment shape copied", "Forma de união copiada"),
                tooth_b,
                tooth_a
            ));
        }
        if fit_min_waist {
            self.push_undo(case);
            if let Some(cfg) = case.bridge_connectors.get_mut(ci) {
                let cur_a = compute_cross_section_area_mm2(cfg).max(0.5);
                if cur_a < min_area_mm2 {
                    let ratio = (min_area_mm2 / cur_a).sqrt();
                    cfg.thickness_scale = (cfg.thickness_scale * ratio).clamp(0.55, 1.85);
                }
            }
            self.design_dirty_for_bridge = true;
            self.rebuild_connectors(case);
            let _ = case_manager.save_case(case);
            status_msg = Some(format!(
                "{} ≥ {:.1} mm².",
                tr("Área de conector ajustada a", "Connector area fitted to", "Área do conector ajustada para"),
                min_area_mm2
            ));
        }
        if let Some(rw) = reset_which {
            if self.reset_connector_ring(ci, rw, case, case_manager) {
                status_msg = Some(
                    tr(
                        "Anillo del conector restablecido a elipse anatómica.",
                        "Connector ring reset to anatomical ellipse.",
                        "Anel do conector redefinido para elipse anatômica.",
                    )
                    .to_string(),
                );
            }
        }
        if let Some((pane_w_idx, scroll_y)) = zoom_delta {
            if let Some(cfg) = case.bridge_connectors.get_mut(ci) {
                let delta = scroll_y.signum() * 0.06;
                match pane_w_idx {
                    1 => cfg.attach_a_scale = (cfg.attach_a_scale + delta).clamp(0.55, 1.85),
                    0 => cfg.thickness_scale = (cfg.thickness_scale + delta).clamp(0.55, 1.85),
                    _ => cfg.attach_b_scale = (cfg.attach_b_scale + delta).clamp(0.55, 1.85),
                }
                self.design_dirty_for_bridge = true;
                self.rebuild_connectors(case);
                let _ = case_manager.save_case(case);
            }
        }
        (status_msg, proceed_to_export)
    }

    /// Public entry point for applying a Gizmo transformation step (supports single unit,
    /// Diagnostic Wax-Up Arch Chain block transform, and Bilateral Symmetry reflection).
    pub fn apply_gizmo_drag_step(
        &mut self,
        case: &DentalCase,
        delta_world_move: Vec3,
        rot_world: Option<Quat>,
        scale_cam: Vec3,
        anchor_cam: Option<Vec3>,
    ) {
        let cam_r = self.drag_cam_right;
        let cam_u = self.drag_cam_up;
        let cam_f = self.drag_cam_fwd;

        if !self.chain_drag_others.is_empty() {
            let pivot = self.chain_drag_pivot;
            if let Some(start_cr) = &self.drag_start_crown {
                let upd = Self::apply_rigid_or_cam_scale_transform(
                    start_cr,
                    pivot,
                    delta_world_move,
                    rot_world,
                    scale_cam,
                    anchor_cam,
                    cam_r,
                    cam_u,
                    cam_f,
                );
                self.set_crown_mesh_fast(upd);
            }
            let chain_snapshot: Vec<(i32, TriMeshData)> = self
                .chain_drag_others
                .iter()
                .map(|(&k, m)| (k, m.clone()))
                .collect();
            for (ofdi, base_m) in chain_snapshot {
                let oupd = Self::apply_rigid_or_cam_scale_transform(
                    &base_m,
                    pivot,
                    delta_world_move,
                    rot_world,
                    scale_cam,
                    anchor_cam,
                    cam_r,
                    cam_u,
                    cam_f,
                );
                let r = self.bump();
                if let Some(st) = self.other_restorations.get_mut(&ofdi) {
                    st.mesh = oupd;
                    st.rev = r;
                }
            }
            self.waxup_guide_rev = self.bump();
            return;
        }

        let xform_updated = self.transform_session.as_ref().map(|sess| {
            CrownSculptor::apply_transform_session(
                sess,
                delta_world_move,
                rot_world,
                scale_cam,
                anchor_cam,
                case.design_params.min_thickness_mm,
            )
        });
        if let Some(updated) = xform_updated {
            self.set_crown_mesh_fast(updated);
        }

        if let Some((cfdi, base_m, cpivot)) = self.mirror_drag_other.clone() {
            let mir_move = Self::reflect_vec_sagittal(delta_world_move);
            let mir_rot = rot_world.map(|q| {
                let (ax, ang) = q.to_axis_angle();
                let rax = -Self::reflect_vec_sagittal(ax);
                if rax.length_squared() > 1e-8 {
                    Quat::from_axis_angle(rax.normalize(), ang)
                } else {
                    Quat::IDENTITY
                }
            });
            let mir_r = Self::reflect_vec_sagittal(cam_r);
            let mir_u = Self::reflect_vec_sagittal(cam_u);
            let mir_f = Self::reflect_vec_sagittal(cam_f);
            let mupd = Self::apply_rigid_or_cam_scale_transform(
                &base_m,
                cpivot,
                mir_move,
                mir_rot,
                scale_cam,
                anchor_cam,
                mir_r,
                mir_u,
                mir_f,
            );
            let r = self.bump();
            if let Some(st) = self.other_restorations.get_mut(&cfdi) {
                st.mesh = mupd;
                st.rev = r;
            }
            self.occlusal_map_dirty = true;
            self.waxup_guide_rev = self.bump();
        }
    }

    pub fn start_transform_drag(
        &mut self,
        hid: String,
        picked_direct: Option<Vec3>,
        p_pos: Pos2,
        rect: egui::Rect,
        overlay: Option<&PlacementOverlay>,
        case: &DentalCase,
    ) {
        self.push_undo(case);
        self.active_handle = Some(hid);
        self.drag_start_pos = p_pos;
        let crown_c = self.crown_mesh.as_ref().map(|(m, _)| m.center()).unwrap_or(Vec3::ZERO);
        self.drag_origin_3d = picked_direct.unwrap_or(crown_c);
        self.drag_start_crown = self.crown_mesh.as_ref().map(|(m, _)| m.clone());
        self.chain_drag_others.clear();
        self.mirror_drag_other = None;
        self.active_rot_angle_deg = None;

        let (cam_r, cam_u) = self.camera.right_and_up();
        let cam_f = self.camera.forward();
        self.drag_cam_right = cam_r;
        self.drag_cam_up = cam_u;
        self.drag_cam_fwd = cam_f;
        let (_, mm_px) = self.camera.screen_axis_dir_and_scale(crown_c, cam_r, rect);
        self.drag_mm_per_px = mm_px;

        let active_is_waxup = case
            .get_active_unit()
            .map(|u| u.is_diagnostic_waxup())
            .unwrap_or(false);

        if active_is_waxup && case.waxup_config.chain_mode {
            let mut sum_c = crown_c;
            let mut cnt = 1usize;
            for (&ofdi, st) in &self.other_restorations {
                let is_ow = case
                    .restorations
                    .get(&ofdi)
                    .map(|u| u.is_diagnostic_waxup())
                    .unwrap_or(false);
                if is_ow && self.is_unit_visible(ofdi) {
                    self.chain_drag_others.insert(ofdi, st.mesh.clone());
                    sum_c += st.mesh.center();
                    cnt += 1;
                }
            }
            self.chain_drag_pivot = sum_c / cnt as f32;
            self.drag_origin_3d = picked_direct.unwrap_or(self.chain_drag_pivot);
        } else if active_is_waxup && case.waxup_config.bilateral_symmetry {
            if let Some(cfdi) = contralateral_fdi(case.tooth_number) {
                if let Some(cst) = self.other_restorations.get(&cfdi) {
                    let is_cw = case
                        .restorations
                        .get(&cfdi)
                        .map(|u| u.is_diagnostic_waxup())
                        .unwrap_or(false);
                    if is_cw && self.is_unit_visible(cfdi) {
                        self.mirror_drag_other =
                            Some((cfdi, cst.mesh.clone(), cst.mesh.center()));
                    }
                }
            }
        }

        self.transform_session = self.crown_mesh.as_ref().map(|(cm, _)| {
            let ax = Vec3::from_array(case.insertion_axis);
            let lock_cervical = self.is_adapted_to_margin
                && case
                    .get_active_unit()
                    .map(|u| u.requires_margin())
                    .unwrap_or(true);
            CrownSculptor::prepare_transform_session(cm, ax, lock_cervical, cam_r, cam_u, cam_f)
        });

        if let Some(ov) = overlay {
            self.drag_locked_rect = Some(ov.tooth_rect);
            self.drag_start_angle = (p_pos.y - ov.center.y).atan2(p_pos.x - ov.center.x);
        } else {
            self.drag_locked_rect = None;
            self.drag_start_angle = 0.0;
        }

        if let Some((cm, _)) = &self.crown_mesh {
            let mut min_x = f32::INFINITY;
            let mut max_x = f32::NEG_INFINITY;
            let mut min_y = f32::INFINITY;
            let mut max_y = f32::NEG_INFINITY;
            let ref_piv = if !self.chain_drag_others.is_empty() {
                self.chain_drag_pivot
            } else {
                crown_c
            };
            for &p in &cm.positions {
                let r = p - ref_piv;
                let lx = r.dot(cam_r);
                let ly = r.dot(cam_u);
                min_x = min_x.min(lx);
                max_x = max_x.max(lx);
                min_y = min_y.min(ly);
                max_y = max_y.max(ly);
            }
            for m in self.chain_drag_others.values() {
                for &p in &m.positions {
                    let r = p - ref_piv;
                    let lx = r.dot(cam_r);
                    let ly = r.dot(cam_u);
                    min_x = min_x.min(lx);
                    max_x = max_x.max(lx);
                    min_y = min_y.min(ly);
                    max_y = max_y.max(ly);
                }
            }
            self.drag_tooth_spans_cam = egui::vec2(
                (max_x - min_x).max(3.0),
                (max_y - min_y).max(3.0),
            );
        }
    }

    #[inline]
    pub fn effective_brush_params(&self, pen_active: bool, pressure: f32) -> (f32, f32) {
        crate::core::tablet::modulate_brush_params(
            self.brush_radius_mm,
            self.brush_strength_mm,
            pen_active,
            pressure,
            self.tablet_pressure_strength,
            self.tablet_pressure_radius,
        )
    }

    pub fn apply_brush_dab(&mut self, center: Vec3, case: &DentalCase) {
        let (r, s) = self.effective_brush_params(
            self.tablet_enabled && self.tablet_state.pen_active,
            self.tablet_state.effective_pressure,
        );
        self.apply_brush_dab_with_params(center, r, s, case);
    }

    fn apply_sculpt_segment_dabs(
        &mut self,
        prev_pt: Option<Vec3>,
        picked: Vec3,
        min_step: f32,
        brush_radius_mm: f32,
        brush_strength_mm: f32,
        case: &DentalCase,
    ) {
        let steps = prev_pt
            .map(|lp| ((lp.distance(picked) / min_step.max(0.02)).floor() as usize).clamp(1, 6))
            .unwrap_or(1);
        for s_idx in 1..=steps {
            let t = s_idx as f32 / steps as f32;
            let raw_pt = match prev_pt {
                Some(lp) if s_idx < steps => lp.lerp(picked, t),
                _ => picked,
            };
            let proj_pt = if s_idx < steps {
                self.crown_ext_collider
                    .as_ref()
                    .or(self.crown_collider.as_ref())
                    .map(|col| col.project_point(raw_pt))
                    .unwrap_or(raw_pt)
            } else {
                picked
            };
            self.apply_brush_dab_with_params(proj_pt, brush_radius_mm, brush_strength_mm, case);
            self.sculpt_dab_count += 1;
            if self.sculpt_dab_count % 2 == 0 {
                self.refresh_crown_collider();
            }
        }
    }

    pub fn apply_brush_dab_with_params(
        &mut self,
        center: Vec3,
        brush_radius_mm: f32,
        brush_strength_mm: f32,
        case: &DentalCase,
    ) {
        let mode = match self.tool_mode {
            DesignToolMode::Add => SculptMode::Add,
            DesignToolMode::Remove => SculptMode::Remove,
            DesignToolMode::Smooth => SculptMode::Smooth,
            _ => return,
        };
        let Some((mut crown, _)) = self.crown_mesh.take() else {
            return;
        };
        if let Some(sc) = &self.sculpt_cache {
            CrownSculptor::apply_brush_stroke_cached(
                &mut crown,
                center,
                mode,
                brush_radius_mm,
                brush_strength_mm,
                case.design_params.min_thickness_mm,
                sc,
            );
        } else {
            CrownSculptor::apply_brush_stroke(
                &mut crown,
                center,
                mode,
                brush_radius_mm,
                brush_strength_mm,
                case.design_params.min_thickness_mm,
                self.stroke_adjacency.as_deref(),
            );
        }
        self.set_crown_mesh_fast(crown);

        // Live mirrored sculpting on the homologous contralateral Wax-Up tooth across sagittal mid-plane
        if let Some((cfdi, ccache)) = self.contra_sculpt_cache.clone() {
            let mid_x = self.sagittal_mid_x(case);
            let raw_m = Self::reflect_point_sagittal(center, mid_x);
            let r = self.bump();
            if let Some(cst) = self.other_restorations.get_mut(&cfdi) {
                let snap_m = cst
                    .collider
                    .as_ref()
                    .map(|col| {
                        let p = col.project_point(raw_m);
                        if p.distance(raw_m) <= brush_radius_mm * 1.45 {
                            p
                        } else {
                            raw_m
                        }
                    })
                    .unwrap_or(raw_m);
                CrownSculptor::apply_brush_stroke_cached(
                    &mut cst.mesh,
                    snap_m,
                    mode,
                    brush_radius_mm,
                    brush_strength_mm,
                    case.design_params.min_thickness_mm,
                    &ccache,
                );
                cst.rev = r;
            }
            self.occlusal_map_dirty = true;
        }
    }
}
