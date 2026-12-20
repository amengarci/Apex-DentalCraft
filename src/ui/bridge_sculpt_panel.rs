//! Módulo 5 (**Diseño Libre**): Esculpido Libre, Morphing 3D, Herramientas Inteligentes,
//! Cutback en coronas anteriores, Reducción a Núcleo Anatómico y Puentes Unidos antes de Exportar.

use crate::core::case_manager::{BridgeConnectorConfig, CaseManager, DentalCase};
use crate::core::i18n::tr;
use crate::core::settings::AppSettings;
use crate::geometry::connector::{
    compute_cross_section_area_mm2, compute_profile_dimensions_mm, fuse_bridge_watertight,
};
use crate::geometry::crown::{CrownDesigner, ReductionMode};
use crate::geometry::margin::build_tube_mesh;
use crate::geometry::mesh::{build_orthonormal_basis, CamAudit, MeshCollider, TriMeshData};
use crate::geometry::sculpt::{CrownSculptor, MorphSession, SculptMode, SculptStrokeCache};
use crate::geometry::smart_tools::SmartToolsEngine;
use crate::render::camera::OrbitCamera;
use crate::render::gl_renderer::{
    make_viewport_paint_callback, ColorMapKind, GlViewportRenderer, RenderLayerSpec,
};
use crate::theme::{self};
use crate::ui::design_panel::{
    draw_clinical_analysis_controls, AnalysisScope, ClinicalAnalysisMode, CrownColorMode,
};
use egui::{Align2, Area, Color32, CornerRadius, Frame, Margin, Order, Pos2, RichText, Sense, Stroke};
use glam::{Vec2, Vec3, Vec4};
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

pub enum BridgeSculptAction {
    None,
    ReturnToDesign,
    ProceedToExport,
    StatusMessage(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BridgeToolMode {
    Morph,
    Add,
    Remove,
    Smooth,
}

pub struct BridgeGroupRuntime {
    pub fdis: Vec<i32>,
    pub pontic_zones: Vec<(Vec3, f32)>,
    pub is_bridge: bool,
    pub label: String,
    pub file_tag: String,
    pub connector_summary: Vec<String>,
    pub mesh: TriMeshData,
    pub collider: Option<MeshCollider>,
    pub rev: u64,
    pub audit: CamAudit,
}

pub struct BridgeSculptPanelState {
    pub camera: OrbitCamera,
    pub next_rev: u64,

    pub prep_mesh: Option<(TriMeshData, u64)>,
    pub ant_mesh: Option<(TriMeshData, u64)>,
    pub ant_collider: Option<MeshCollider>,
    pub bridges: Vec<BridgeGroupRuntime>,
    pub active_bridge_idx: usize,

    pub tool_mode: BridgeToolMode,
    pub brush_radius_mm: f32,
    pub brush_strength_mm: f32,
    pub morph_radius_mm: f32,
    pub morph_normal_only: bool,
    pub tablet_state: crate::core::tablet::TabletFrameSnapshot,
    pub tablet_enabled: bool,
    pub tablet_pressure_strength: bool,
    pub tablet_pressure_radius: bool,
    pub tablet_settings_dirty: bool,
    pub smart_occ_clearance_mm: f32,
    pub smart_gingival_offset_mm: f32,
    pub color_mode: CrownColorMode,
    pub custom_color_popup_open: bool,
    pub custom_color_scope_all: bool,
    pub custom_bridge_color_all: [f32; 3],
    pub custom_bridge_colors: std::collections::BTreeMap<usize, [f32; 3]>,
    pub model_color_mandible: [f32; 3],
    pub model_color_maxilla: [f32; 3],
    pub clinical_analysis: ClinicalAnalysisMode,
    pub analysis_scope: AnalysisScope,
    pub proximity_range_mm: f32,
    pub occlusal_map_dirty: bool,
    pub thickness_map_dirty: bool,

    pub vis_bridge: bool,
    pub op_bridge: f32,
    pub vis_model: bool,
    pub op_model: f32,
    pub vis_antagonist: bool,
    pub op_antagonist: f32,
    pub vis_margins: bool,
    pub show_scan_colors: bool,
    pub cross_section: bool,
    pub margin_line_radius_mm: f32,

    pub morph_session: Option<MorphSession>,
    pub morph_cursor_3d: Option<Vec3>,
    pub drag_start_pos: Pos2,
    pub is_sculpting: bool,
    pub last_sculpt_pt: Option<Vec3>,
    pub last_sculpt_pressure: f32,
    pub stroke_adjacency: Option<Vec<Vec<usize>>>,
    pub sculpt_cache: Option<SculptStrokeCache>,
    pub sculpt_dab_count: usize,
    pub hover_cursor_3d: Option<Vec3>,
    pub cursor_rev: u64,

    pub undo_stack: Vec<(usize, TriMeshData)>,
    pub redo_stack: Vec<(usize, TriMeshData)>,
    pub loaded_case_id: Option<String>,
    pub loaded_sig: u64,
}

impl Default for BridgeSculptPanelState {
    fn default() -> Self {
        Self {
            camera: OrbitCamera::default(),
            next_rev: 1,
            prep_mesh: None,
            ant_mesh: None,
            ant_collider: None,
            bridges: Vec::new(),
            active_bridge_idx: 0,
            tool_mode: BridgeToolMode::Morph,
            brush_radius_mm: 1.60,
            brush_strength_mm: 0.028,
            morph_radius_mm: 2.60,
            morph_normal_only: false,
            tablet_state: crate::core::tablet::TabletFrameSnapshot::default(),
            tablet_enabled: true,
            tablet_pressure_strength: true,
            tablet_pressure_radius: false,
            tablet_settings_dirty: false,
            smart_occ_clearance_mm: 0.00,
            smart_gingival_offset_mm: 0.00,
            color_mode: CrownColorMode::Ceramic,
            custom_color_popup_open: false,
            custom_color_scope_all: true,
            custom_bridge_color_all: [0.96, 0.94, 0.87],
            custom_bridge_colors: std::collections::BTreeMap::new(),
            model_color_mandible: [0.94, 0.89, 0.81],
            model_color_maxilla: [0.85, 0.80, 0.89],
            clinical_analysis: ClinicalAnalysisMode::None,
            analysis_scope: AnalysisScope::AllRestorations,
            proximity_range_mm: 1.20,
            occlusal_map_dirty: true,
            thickness_map_dirty: true,
            vis_bridge: true,
            op_bridge: 1.00,
            vis_model: true,
            op_model: 0.85,
            vis_antagonist: false,
            op_antagonist: 0.45,
            vis_margins: true,
            show_scan_colors: true,
            cross_section: false,
            margin_line_radius_mm: 0.028,
            morph_session: None,
            morph_cursor_3d: None,
            drag_start_pos: Pos2::ZERO,
            is_sculpting: false,
            last_sculpt_pt: None,
            last_sculpt_pressure: 0.0,
            stroke_adjacency: None,
            sculpt_cache: None,
            sculpt_dab_count: 0,
            hover_cursor_3d: None,
            cursor_rev: 1,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            loaded_case_id: None,
            loaded_sig: 0,
        }
    }
}

/// Resuelve la ruta exacta de diseño guardado para una pieza FDI individual (corona, pilar o póntico).
pub fn resolve_unit_design_path(case: &DentalCase, case_manager: &CaseManager, fdi: i32) -> Option<PathBuf> {
    let case_dir = case_manager.get_case_dir(&case.case_id);
    if let Some(unit) = case.restorations.get(&fdi) {
        if let Some(rel) = &unit.crown_design_path {
            let p = case_dir.join(rel);
            if p.exists() {
                return Some(p);
            }
        }
    }
    let unit_p = case_dir.join("design").join(format!("crown_{}_designed.stl", fdi));
    if unit_p.exists() {
        return Some(unit_p);
    }
    if fdi == case.tooth_number || case.restorations.len() <= 1 {
        let fallback = case_manager.get_crown_design_path(case, Some(fdi));
        if fallback.exists() {
            return Some(fallback);
        }
    }
    None
}

/// Recopila las configuraciones de conectores activas dentro de un grupo FDI junto con su resumen `mm²`.
pub fn collect_group_connectors(
    case: &DentalCase,
    loaded_set: &BTreeSet<i32>,
) -> (Vec<BridgeConnectorConfig>, Vec<String>) {
    let mut group_cfgs: Vec<BridgeConnectorConfig> = case
        .bridge_connectors
        .iter()
        .filter(|c| loaded_set.contains(&c.tooth_a) && loaded_set.contains(&c.tooth_b))
        .cloned()
        .collect();

    for (a, b) in case.connected_pairs() {
        if loaded_set.contains(&a)
            && loaded_set.contains(&b)
            && !group_cfgs
                .iter()
                .any(|c| (c.tooth_a.min(c.tooth_b), c.tooth_a.max(c.tooth_b)) == (a, b))
        {
            let min_a = case
                .restorations
                .get(&a)
                .map(|u| u.design_params.connector_area_mm2)
                .unwrap_or(12.0)
                .max(
                    case.restorations
                        .get(&b)
                        .map(|u| u.design_params.connector_area_mm2)
                        .unwrap_or(12.0),
                );
            group_cfgs.push(BridgeConnectorConfig::for_pair_and_area(a, b, min_a));
        }
    }
    for c in &mut group_cfgs {
        c.ensure_attachment_radii_initialized();
    }
    group_cfgs.sort_by_key(|c| (c.tooth_a, c.tooth_b));

    let summary = group_cfgs
        .iter()
        .map(|c| {
            let area = compute_cross_section_area_mm2(c);
            let (h_og, w_vl) = compute_profile_dimensions_mm(c);
            format!("#{}–#{}: {:.1} mm² ({:.1}×{:.1} mm)", c.tooth_a, c.tooth_b, area, h_og, w_vl)
        })
        .collect();

    (group_cfgs, summary)
}

/// Comprueba si `bridge_{fdis}_final.stl` existe y es al menos tan reciente como todas las piezas miembro.
pub fn is_final_bridge_up_to_date(final_path: &Path, member_paths: &[PathBuf]) -> bool {
    let Ok(final_meta) = std::fs::metadata(final_path) else {
        return false;
    };
    let Ok(final_mod) = final_meta.modified() else {
        return false;
    };
    for mp in member_paths {
        if let Ok(mm) = std::fs::metadata(mp) {
            if let Ok(mmod) = mm.modified() {
                if mmod > final_mod {
                    return false;
                }
            }
        }
    }
    true
}

impl BridgeSculptPanelState {
    fn bump(&mut self) -> u64 {
        self.next_rev += 1;
        self.next_rev
    }

    pub fn apply_settings(&mut self, settings: &AppSettings) {
        self.margin_line_radius_mm = (settings.margin_line_radius_mm * 0.90).clamp(0.015, 0.120);
        self.camera.rotate_sensitivity = settings.camera_rotate_sensitivity;
        self.camera.zoom_sensitivity = settings.camera_zoom_sensitivity;
        self.camera.invert_zoom = settings.camera_invert_zoom;
        self.camera.nav_preset = settings.camera_nav_preset;
        self.camera.tablet_pen_alt_nav = settings.tablet_pen_alt_navigation;
        self.tablet_enabled = settings.tablet_enabled;
        self.tablet_pressure_strength = settings.tablet_pressure_strength;
        self.tablet_pressure_radius = settings.tablet_pressure_radius;
        self.model_color_mandible = settings.model_color_mandible;
        self.model_color_maxilla = settings.model_color_maxilla;
        if self.color_mode != CrownColorMode::Custom {
            self.custom_bridge_color_all = settings.custom_restoration_color;
        }
        self.op_bridge = settings.stage4_restoration_opacity;
        self.op_model = settings.stage4_model_opacity;
        self.vis_antagonist = settings.stage4_show_antagonist;
    }

    fn compute_case_sig(case: &DentalCase) -> u64 {
        let mut h: u64 = 14695981039346656037;
        for g in case.connected_bridge_groups() {
            for f in g {
                h ^= f as u64;
                h = h.wrapping_mul(1099511628211);
            }
        }
        for c in &case.bridge_connectors {
            h ^= (c.tooth_a as u64) | ((c.tooth_b as u64) << 16);
            h = h.wrapping_mul(1099511628211);
            h ^= c.thickness_scale.to_bits() as u64;
        }
        for (&fdi, u) in &case.restorations {
            h ^= (fdi as u64)
                ^ ((u.is_cutback() as u64) << 8)
                ^ ((u.is_anatomical_core() as u64) << 9);
            h = h.wrapping_mul(1099511628211);
            h ^= u.cutback_depth_mm.to_bits() as u64;
            h = h.wrapping_mul(1099511628211);
            h ^= u.cutback_lingual_collar_mm.to_bits() as u64;
            h = h.wrapping_mul(1099511628211);
            h ^= u.core_reduction_mm.to_bits() as u64;
            h = h.wrapping_mul(1099511628211);
            h ^= u.core_smooth_strength.to_bits() as u64;
        }
        h
    }

    #[inline]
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

    /// Locks only true abutment intaglio/margin rim vertices while keeping pontics, connectors,
    /// and external axial/occlusal walls 100% sculptable and morphable.
    pub fn classify_bridge_external_vertices(
        bridge: &mut TriMeshData,
        prep: Option<&TriMeshData>,
        abutment_margins: &[Vec<Vec3>],
    ) {
        let prep_col = prep.and_then(MeshCollider::from_mesh);
        Self::classify_bridge_external_vertices_with_col(bridge, prep_col.as_ref(), abutment_margins);
    }

    pub fn classify_bridge_external_vertices_with_col(
        bridge: &mut TriMeshData,
        prep_col: Option<&MeshCollider>,
        abutment_margins: &[Vec<Vec3>],
    ) {
        let with_axes: Vec<(Vec<Vec3>, Option<Vec3>)> =
            abutment_margins.iter().map(|m| (m.clone(), None)).collect();
        Self::classify_bridge_external_vertices_with_col_and_axes(bridge, prep_col, &with_axes);
    }

    #[inline]
    fn dist_sq_to_closed_polyline(p: Vec3, poly: &[Vec3]) -> f32 {
        let m = poly.len();
        if m == 0 {
            return f32::INFINITY;
        }
        if m == 1 {
            return p.distance_squared(poly[0]);
        }
        let mut best = f32::INFINITY;
        for i in 0..m {
            let a = poly[i];
            let b = poly[(i + 1) % m];
            let ab = b - a;
            let len2 = ab.length_squared();
            let d2 = if len2 > 1e-10 {
                let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
                p.distance_squared(a + ab * t)
            } else {
                p.distance_squared(a)
            };
            if d2 < best {
                best = d2;
            }
        }
        best
    }

    /// Classifies bridge vertices into external sculptable geometry vs protected abutment intaglio/margin rims.
    /// Restricts `d_prep` locking strictly to vertices projecting inside an abutment's 2D margin polygon and
    /// uses exact polyline-segment distance (`0.038 mm`) for the margin rim so external cervical walls and
    /// gingival connector-margin junctions remain 100% unlocked and smoothable.
    pub fn classify_bridge_external_vertices_with_col_and_axes(
        bridge: &mut TriMeshData,
        prep_col: Option<&MeshCollider>,
        abutment_margins: &[(Vec<Vec3>, Option<Vec3>)],
    ) {
        let n = bridge.positions.len();
        if n == 0 {
            return;
        }
        if abutment_margins.is_empty() {
            bridge.is_external = vec![true; n];
            return;
        }

        struct MarginZone<'a> {
            pts: &'a [Vec3],
            center: Vec3,
            axis: Vec3,
            u: Vec3,
            v: Vec3,
            poly_2d: Vec<Vec2>,
            min_h: f32,
            max_r_xy_sq: f32,
            radius_sq: f32,
        }

        let zones: Vec<MarginZone<'_>> = abutment_margins
            .iter()
            .filter(|(m, _)| m.len() >= 4)
            .map(|(m, opt_axis)| {
                let mut sum = Vec3::ZERO;
                for &p in m {
                    sum += p;
                }
                let c = sum / m.len() as f32;

                // Estimate margin plane normal via Newell's method when an explicit axis is absent
                let mut newell = Vec3::ZERO;
                for i in 0..m.len() {
                    let a = m[i] - c;
                    let b = m[(i + 1) % m.len()] - c;
                    newell += a.cross(b);
                }
                let mut axis = if let Some(ax) = opt_axis {
                    let na = ax.normalize_or_zero();
                    if na.length_squared() > 0.5 { na } else { newell.normalize_or_zero() }
                } else {
                    newell.normalize_or_zero()
                };
                if axis.length_squared() < 0.25 {
                    axis = Vec3::Z;
                }
                axis = axis.normalize();

                let max_r_3d = m.iter().map(|&p| p.distance(c)).fold(0.0_f32, f32::max);
                let bound_r = max_r_3d + 1.0;
                let bound_r_sq = bound_r * bound_r;

                // Orient `axis` toward the coronal/occlusal bulk of nearby bridge vertices
                let mut sum_h = 0.0_f32;
                let mut cnt_h = 0usize;
                for &p in &bridge.positions {
                    if p.distance_squared(c) <= bound_r_sq {
                        sum_h += (p - c).dot(axis);
                        cnt_h += 1;
                    }
                }
                if cnt_h > 0 && sum_h < 0.0 {
                    axis = -axis;
                }

                let (u, v, _) = build_orthonormal_basis(axis);
                let mut poly_2d = Vec::with_capacity(m.len());
                let mut min_h = f32::INFINITY;
                let mut max_r_xy = 0.0_f32;
                for &p in m {
                    let rel = p - c;
                    let p2 = Vec2::new(rel.dot(u), rel.dot(v));
                    max_r_xy = max_r_xy.max(p2.length());
                    min_h = min_h.min(rel.dot(axis));
                    poly_2d.push(p2);
                }
                let r_xy = max_r_xy + 0.40;
                MarginZone {
                    pts: m,
                    center: c,
                    axis,
                    u,
                    v,
                    poly_2d,
                    min_h,
                    max_r_xy_sq: r_xy * r_xy,
                    radius_sq: bound_r_sq,
                }
            })
            .collect();

        if bridge.normals.len() != n {
            bridge.compute_normals();
        }

        let mut is_ext = vec![true; n];
        let mut is_margin_rim = vec![false; n];
        let mut thick = vec![1.5_f32; n];
        let margin_seg_r2 = 0.018_f32 * 0.018_f32;

        for (i, &p) in bridge.positions.iter().enumerate() {
            let mut near_margin = false;
            let mut inside_abutment_die = false;
            for z in &zones {
                if p.distance_squared(z.center) > z.radius_sq {
                    continue;
                }
                let d2_seg = Self::dist_sq_to_closed_polyline(p, z.pts);
                if d2_seg <= margin_seg_r2 {
                    near_margin = true;
                    break;
                }
                let rel = p - z.center;
                let h = rel.dot(z.axis);
                // Exclude the outer 0.025 mm margin rim band from `inside_abutment_die` so gingival
                // connector undersides and cervical bevels right next to the margin are never locked.
                if d2_seg > 0.025 * 0.025 && h >= z.min_h - 0.12 {
                    let p2 = Vec2::new(rel.dot(z.u), rel.dot(z.v));
                    let p2_len = p2.length();
                    if p2_len * p2_len <= z.max_r_xy_sq {
                        let shrunk_p2 = if p2_len > 0.04 {
                            p2 * ((p2_len + 0.04) / p2_len)
                        } else {
                            p2
                        };
                        let in_poly = (Self::point_in_poly_2d(p2, &z.poly_2d)
                            && Self::point_in_poly_2d(shrunk_p2, &z.poly_2d))
                            || (h >= z.min_h + 0.38
                                && p2_len > 1e-4
                                && Self::point_in_poly_2d(
                                    p2 * ((p2_len - 0.35).max(0.0) / p2_len),
                                    &z.poly_2d,
                                ));
                        if in_poly {
                            inside_abutment_die = true;
                        }
                    }
                }
            }
            if near_margin {
                is_ext[i] = false;
                is_margin_rim[i] = true;
                thick[i] = 0.25;
                continue;
            }
            if inside_abutment_die {
                if let Some(col) = prep_col {
                    let (closest_prep, d_prep) = col.closest_point_and_dist(p);
                    thick[i] = d_prep;
                    if d_prep < 0.18 {
                        let to_prep = (closest_prep - p).normalize_or_zero();
                        let v_norm = bridge.normals.get(i).copied().unwrap_or(Vec3::ZERO);
                        if v_norm.dot(to_prep) > 0.24 {
                            is_ext[i] = false;
                        }
                    }
                }
            }
        }

        // Unlock any isolated single-vertex non-margin lock surrounded purely by external vertices
        let mut locked_deg = vec![0u16; n];
        let mut ext_deg = vec![0u16; n];
        for &[a, b, c] in &bridge.indices {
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
        if ext_cnt < n / 10 {
            bridge.is_external = vec![true; n];
        } else {
            bridge.is_external = is_ext;
        }
        bridge.thickness_mm = thick;
    }

    pub fn load_case(&mut self, case: &DentalCase, case_manager: &CaseManager, force_refuse: bool) {
        self.loaded_case_id = Some(case.case_id.clone());
        self.loaded_sig = Self::compute_case_sig(case);
        self.smart_occ_clearance_mm = case.design_params.occlusal_contact_offset_mm;
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.morph_session = None;
        self.morph_cursor_3d = None;
        self.is_sculpting = false;
        self.last_sculpt_pt = None;
        self.stroke_adjacency = None;
        self.sculpt_cache = None;
        self.sculpt_dab_count = 0;
        self.hover_cursor_3d = None;
        self.bridges.clear();
        self.active_bridge_idx = 0;

        self.prep_mesh = case_manager
            .get_design_scan_path(case, &case.prep_arch)
            .and_then(|p| TriMeshData::load_from_path(&p).ok())
            .map(|m| {
                let rev = self.bump();
                (m, rev)
            });

        self.ant_mesh = case_manager
            .get_design_scan_path(case, case.get_antagonist_arch())
            .and_then(|p| TriMeshData::load_from_path(&p).ok())
            .map(|m| {
                let rev = self.bump();
                (m, rev)
            });
        self.ant_collider = self
            .ant_mesh
            .as_ref()
            .and_then(|(m, _)| MeshCollider::from_mesh(m));
        self.occlusal_map_dirty = true;
        self.thickness_map_dirty = true;

        let prep_col = self
            .prep_mesh
            .as_ref()
            .and_then(|(m, _)| MeshCollider::from_mesh(m));

        let arch_axis = Vec3::from_array(case.insertion_axis);
        let case_dir = case_manager.get_case_dir(&case.case_id);
        let design_dir = case_dir.join("design");

        for group in case.connected_bridge_groups() {
            if group.len() < 2 {
                // Piezas individuales que requieren Diseño Libre: Cutback anterior o Núcleo Anatómico
                let Some(&fdi) = group.first() else {
                    continue;
                };
                let Some(unit) = case.restorations.get(&fdi) else {
                    continue;
                };
                if !unit.is_cutback() && !unit.is_anatomical_core() {
                    continue;
                }
                let Some(src_path) = resolve_unit_design_path(case, case_manager, fdi) else {
                    continue;
                };
                let Ok(mut src_mesh) = TriMeshData::load_from_path(&src_path) else {
                    continue;
                };
                if src_mesh.is_empty() {
                    continue;
                }
                let fdi_tag = fdi.to_string();
                let final_path = design_dir.join(format!("freedesign_{}_final.stl", fdi_tag));
                let mpts: Vec<Vec3> = unit
                    .margin_points
                    .iter()
                    .map(|p| Vec3::from_array(*p))
                    .collect();
                let u_ax = Vec3::from_array(unit.insertion_axis);

                let mut free_mesh = if !force_refuse
                    && is_final_bridge_up_to_date(&final_path, std::slice::from_ref(&src_path))
                {
                    TriMeshData::load_from_path(&final_path).unwrap_or_default()
                } else {
                    TriMeshData::default()
                };

                if free_mesh.is_empty() {
                    if mpts.len() >= 4 {
                        Self::classify_bridge_external_vertices_with_col_and_axes(
                            &mut src_mesh,
                            prep_col.as_ref(),
                            &[(mpts.clone(), Some(u_ax))],
                        );
                    }
                    let mode = if unit.is_anatomical_core() {
                        ReductionMode::AnatomicalCore {
                            depth_mm: unit.core_reduction_mm,
                            smooth_strength: unit.core_smooth_strength,
                        }
                    } else {
                        ReductionMode::AnteriorCutback {
                            depth_mm: unit.cutback_depth_mm,
                            lingual_collar_mm: unit.cutback_lingual_collar_mm,
                            is_upper: matches!(fdi / 10, 1 | 2),
                            fdi,
                        }
                    };
                    free_mesh = CrownDesigner::apply_anatomical_reduction(
                        &src_mesh,
                        prep_col.as_ref(),
                        &mpts,
                        u_ax,
                        unit.design_params.min_thickness_mm,
                        mode,
                    );
                    if !free_mesh.is_empty() {
                        let _ = std::fs::create_dir_all(&design_dir);
                        let _ = free_mesh.save_stl_binary(&final_path);
                    }
                }
                if free_mesh.is_empty() {
                    continue;
                }
                if mpts.len() >= 4 {
                    Self::classify_bridge_external_vertices_with_col_and_axes(
                        &mut free_mesh,
                        prep_col.as_ref(),
                        &[(mpts, Some(u_ax))],
                    );
                }
                let col = CrownSculptor::build_exterior_collider(&free_mesh);
                let audit = free_mesh.inspect_cam();
                let rev = self.bump();
                let (label, summary_line) = if unit.is_anatomical_core() {
                    (
                        format!(
                            "🧬 {} #{}",
                            tr("Núcleo Anatómico", "Anatomical Core", "Núcleo Anatômico"),
                            fdi
                        ),
                        format!(
                            "{}: -{:.2} mm (mín. {:.2} mm)",
                            tr("Reducción anatómica uniforme", "Uniform anatomical reduction", "Redução anatômica uniforme"),
                            unit.core_reduction_mm,
                            unit.design_params.min_thickness_mm
                        ),
                    )
                } else {
                    (
                        format!("✂ Cutback #{}", fdi),
                        format!(
                            "{}: -{:.2} mm | {}: {:.1} mm",
                            tr("Cutback vestibular/incisal", "Vestibular/incisal cutback", "Cutback vestibular/incisal"),
                            unit.cutback_depth_mm,
                            tr("Collar palatino/lingual", "Lingual/palatal collar", "Colar palatino/lingual"),
                            unit.cutback_lingual_collar_mm
                        ),
                    )
                };

                self.bridges.push(BridgeGroupRuntime {
                    fdis: vec![fdi],
                    pontic_zones: Vec::new(),
                    is_bridge: false,
                    label,
                    file_tag: fdi_tag,
                    connector_summary: vec![summary_line],
                    mesh: free_mesh,
                    collider: col,
                    rev,
                    audit,
                });
                continue;
            }
            let mut members: Vec<(i32, TriMeshData, bool)> = Vec::new();
            let mut member_paths: Vec<PathBuf> = Vec::new();
            for &fdi in &group {
                if let Some(path) = resolve_unit_design_path(case, case_manager, fdi) {
                    if let Ok(m) = TriMeshData::load_from_path(&path) {
                        if !m.is_empty() {
                            let is_pontic = case
                                .restorations
                                .get(&fdi)
                                .map(|u| u.is_pontic())
                                .unwrap_or(false);
                            members.push((fdi, m, is_pontic));
                            member_paths.push(path);
                        }
                    }
                }
            }
            if members.len() < 2 {
                continue;
            }

            let loaded_set: BTreeSet<i32> = members.iter().map(|(f, _, _)| *f).collect();
            let (group_cfgs, mut connector_summary) = collect_group_connectors(case, &loaded_set);

            let (pu, pv, _pa) = build_orthonormal_basis(arch_axis);
            let mut pontic_zones: Vec<(Vec3, f32)> = Vec::new();
            let mut bridge_has_cutback = false;
            let mut bridge_has_core = false;
            for (fdi, m, is_p) in &mut members {
                if *is_p {
                    let c = m.center();
                    let max_r = m
                        .positions
                        .iter()
                        .map(|&p| {
                            let d = p - c;
                            d.dot(pu).hypot(d.dot(pv))
                        })
                        .fold(0.0_f32, f32::max);
                    pontic_zones.push((c, (max_r + 0.35).clamp(2.5, 7.5)));
                } else if m.is_external.iter().all(|&b| b) {
                    if let Some(u) = case.restorations.get(fdi) {
                        if u.margin_points.len() >= 4 {
                            let mpts: Vec<Vec3> = u.margin_points.iter().map(|p| Vec3::from_array(*p)).collect();
                            let ax = Some(Vec3::from_array(u.insertion_axis));
                            Self::classify_bridge_external_vertices_with_col_and_axes(
                                m,
                                prep_col.as_ref(),
                                &[(mpts, ax)],
                            );
                        }
                    }
                }
                if let Some(u) = case.restorations.get(fdi) {
                    if u.is_cutback() {
                        bridge_has_cutback = true;
                        connector_summary.push(format!("#{} • ✂ Cutback -{:.2} mm", fdi, u.cutback_depth_mm));
                    } else if u.is_anatomical_core() {
                        bridge_has_core = true;
                        connector_summary.push(format!(
                            "#{} • 🧬 {} -{:.2} mm",
                            fdi,
                            tr("Núcleo", "Core", "Núcleo"),
                            u.core_reduction_mm
                        ));
                    }
                }
            }

            let fdis: Vec<i32> = members.iter().map(|(f, _, _)| *f).collect();
            let fdi_tag = fdis.iter().map(|d| d.to_string()).collect::<Vec<_>>().join("_");
            let fdi_label = fdis.iter().map(|d| format!("#{}", d)).collect::<Vec<_>>().join("–");

            let final_path = design_dir.join(format!("bridge_{}_final.stl", fdi_tag));
            let base_path = design_dir.join(format!("bridge_{}.stl", fdi_tag));

            let mut bridge_mesh = if !force_refuse && is_final_bridge_up_to_date(&final_path, &member_paths) {
                TriMeshData::load_from_path(&final_path).unwrap_or_default()
            } else {
                TriMeshData::default()
            };

            if bridge_mesh.is_empty() {
                // Si algún pilar/pieza del puente tiene Cutback o Núcleo Anatómico, aplicar la reducción
                // antes de la unión con conectores para mantener el área estructural completa del conector.
                for (fdi, m, _is_p) in &mut members {
                    if let Some(u) = case.restorations.get(fdi) {
                        if u.is_cutback() || u.is_anatomical_core() {
                            let mpts: Vec<Vec3> =
                                u.margin_points.iter().map(|p| Vec3::from_array(*p)).collect();
                            let u_ax = Vec3::from_array(u.insertion_axis);
                            let mode = if u.is_anatomical_core() {
                                ReductionMode::AnatomicalCore {
                                    depth_mm: u.core_reduction_mm,
                                    smooth_strength: u.core_smooth_strength,
                                }
                            } else {
                                ReductionMode::AnteriorCutback {
                                    depth_mm: u.cutback_depth_mm,
                                    lingual_collar_mm: u.cutback_lingual_collar_mm,
                                    is_upper: matches!(*fdi / 10, 1 | 2),
                                    fdi: *fdi,
                                }
                            };
                            *m = CrownDesigner::apply_anatomical_reduction(
                                m,
                                prep_col.as_ref(),
                                &mpts,
                                u_ax,
                                u.design_params.min_thickness_mm,
                                mode,
                            );
                        }
                    }
                }
                let conn_refs: Vec<(&BridgeConnectorConfig, Vec3)> =
                    group_cfgs.iter().map(|c| (c, arch_axis)).collect();
                bridge_mesh = fuse_bridge_watertight(&members, &conn_refs);
                if !bridge_mesh.is_empty() {
                    let _ = std::fs::create_dir_all(&design_dir);
                    let _ = bridge_mesh.save_stl_binary(&base_path);
                    let _ = bridge_mesh.save_stl_binary(&final_path);
                }
            }
            if bridge_mesh.is_empty() {
                continue;
            }

            let abutment_margins: Vec<(Vec<Vec3>, Option<Vec3>)> = fdis
                .iter()
                .filter_map(|fdi| {
                    let u = case.restorations.get(fdi)?;
                    if u.is_pontic() || u.margin_points.len() < 4 {
                        None
                    } else {
                        Some((
                            u.margin_points.iter().map(|p| Vec3::from_array(*p)).collect(),
                            Some(Vec3::from_array(u.insertion_axis)),
                        ))
                    }
                })
                .collect();

            Self::classify_bridge_external_vertices_with_col_and_axes(
                &mut bridge_mesh,
                prep_col.as_ref(),
                &abutment_margins,
            );
            let col = CrownSculptor::build_exterior_collider(&bridge_mesh);
            let audit = bridge_mesh.inspect_cam();
            let rev = self.bump();
            let suffix = match (bridge_has_cutback, bridge_has_core) {
                (true, true) => " (Cutback + Núcleo)",
                (true, false) => " (Cutback)",
                (false, true) => " (Núcleo)",
                (false, false) => "",
            };

            self.bridges.push(BridgeGroupRuntime {
                fdis,
                pontic_zones,
                is_bridge: true,
                label: format!("{} {}{}", tr("Puente", "Bridge", "Ponte"), fdi_label, suffix),
                file_tag: fdi_tag,
                connector_summary,
                mesh: bridge_mesh,
                collider: col,
                rev,
                audit,
            });
        }

        if let Some(br) = self.bridges.first() {
            let (mn, mx) = br.mesh.bounds();
            self.camera.frame_bounds(mn - Vec3::splat(3.5), mx + Vec3::splat(3.5));
        } else if let Some((prep, _)) = &self.prep_mesh {
            let (mn, mx) = prep.bounds();
            self.camera.frame_bounds(mn, mx);
        }
    }

    pub fn save_all_bridges(&self, case: &DentalCase, case_manager: &CaseManager) {
        let design_dir = case_manager.get_case_dir(&case.case_id).join("design");
        let _ = std::fs::create_dir_all(&design_dir);
        for br in &self.bridges {
            if br.is_bridge {
                let final_path = design_dir.join(format!("bridge_{}_final.stl", br.file_tag));
                let base_path = design_dir.join(format!("bridge_{}.stl", br.file_tag));
                let _ = br.mesh.save_stl_binary(&final_path);
                let _ = br.mesh.save_stl_binary(&base_path);
            } else {
                let final_path = design_dir.join(format!("freedesign_{}_final.stl", br.file_tag));
                let _ = br.mesh.save_stl_binary(&final_path);
            }
        }
    }

    fn push_undo(&mut self, idx: usize) {
        if let Some(br) = self.bridges.get(idx) {
            self.undo_stack.push((idx, br.mesh.clone()));
            if self.undo_stack.len() > 25 {
                self.undo_stack.remove(0);
            }
            self.redo_stack.clear();
        }
    }

    pub fn refresh_clinical_maps_if_needed(&mut self, case: &DentalCase) {
        let all_scope = self.analysis_scope == AnalysisScope::AllRestorations;
        match self.clinical_analysis {
            ClinicalAnalysisMode::None => {}
            ClinicalAnalysisMode::Proximity => {
                if !self.occlusal_map_dirty {
                    return;
                }
                if self.ant_collider.is_none() {
                    if let Some((ant, _)) = &self.ant_mesh {
                        self.ant_collider = MeshCollider::from_mesh(ant);
                    }
                }
                if let Some(ant_col) = self.ant_collider.as_ref() {
                    let ax = Vec3::from_array(case.insertion_axis);
                    let act_i = self.active_bridge_idx;
                    for (idx, br) in self.bridges.iter_mut().enumerate() {
                        if all_scope || idx == act_i {
                            br.mesh.occlusal_clearance_mm =
                                SmartToolsEngine::compute_occlusal_clearances_with_ant_collider(
                                    &br.mesh,
                                    ant_col,
                                    ax,
                                );
                            self.next_rev += 1;
                            br.rev = self.next_rev;
                        }
                    }
                }
                self.occlusal_map_dirty = false;
            }
            ClinicalAnalysisMode::Thickness => {
                if !self.thickness_map_dirty {
                    return;
                }
                let act_i = self.active_bridge_idx;
                for (idx, br) in self.bridges.iter_mut().enumerate() {
                    if (all_scope || idx == act_i)
                        && SmartToolsEngine::ensure_mesh_thickness_scalars(&mut br.mesh)
                    {
                        self.next_rev += 1;
                        br.rev = self.next_rev;
                    }
                }
                self.thickness_map_dirty = false;
            }
        }
    }

    pub fn undo(&mut self, case: &DentalCase, case_manager: &CaseManager) -> bool {
        let Some((idx, prev)) = self.undo_stack.pop() else {
            return false;
        };
        self.morph_session = None;
        self.is_sculpting = false;
        self.sculpt_cache = None;
        self.sculpt_dab_count = 0;
        self.occlusal_map_dirty = true;
        self.thickness_map_dirty = true;
        let rev = self.bump();
        if let Some(br) = self.bridges.get_mut(idx) {
            let cur_snap = br.mesh.clone();
            self.redo_stack.push((idx, cur_snap));
            if self.redo_stack.len() > 25 {
                self.redo_stack.remove(0);
            }
            br.mesh = prev;
            br.collider = CrownSculptor::build_exterior_collider(&br.mesh);
            br.audit = br.mesh.inspect_cam();
            br.rev = rev;
            self.save_all_bridges(case, case_manager);
            true
        } else {
            false
        }
    }

    pub fn redo(&mut self, case: &DentalCase, case_manager: &CaseManager) -> bool {
        let Some((idx, next_mesh)) = self.redo_stack.pop() else {
            return false;
        };
        self.morph_session = None;
        self.is_sculpting = false;
        self.sculpt_cache = None;
        self.sculpt_dab_count = 0;
        self.occlusal_map_dirty = true;
        self.thickness_map_dirty = true;
        let rev = self.bump();
        if let Some(br) = self.bridges.get_mut(idx) {
            let cur_snap = br.mesh.clone();
            self.undo_stack.push((idx, cur_snap));
            if self.undo_stack.len() > 25 {
                self.undo_stack.remove(0);
            }
            br.mesh = next_mesh;
            br.collider = CrownSculptor::build_exterior_collider(&br.mesh);
            br.audit = br.mesh.inspect_cam();
            br.rev = rev;
            self.save_all_bridges(case, case_manager);
            true
        } else {
            false
        }
    }

    fn set_active_bridge_mesh(&mut self, idx: usize, mesh: TriMeshData) {
        self.occlusal_map_dirty = true;
        self.thickness_map_dirty = true;
        let rev = self.bump();
        if let Some(br) = self.bridges.get_mut(idx) {
            br.collider = CrownSculptor::build_exterior_collider(&mesh);
            br.audit = mesh.inspect_cam();
            br.rev = rev;
            br.mesh = mesh;
        }
    }

    fn set_active_bridge_mesh_fast(&mut self, idx: usize, mesh: TriMeshData) {
        self.occlusal_map_dirty = true;
        self.thickness_map_dirty = true;
        let rev = self.bump();
        if let Some(br) = self.bridges.get_mut(idx) {
            br.rev = rev;
            br.mesh = mesh;
        }
    }

    fn refresh_active_bridge_collider_and_audit(&mut self, idx: usize, recompute_audit: bool) {
        if let Some(br) = self.bridges.get_mut(idx) {
            br.collider = CrownSculptor::build_exterior_collider(&br.mesh);
            if recompute_audit {
                br.audit = br.mesh.inspect_cam();
            }
        }
    }

    fn pick_on_active_bridge(&self, pos: Pos2, rect: egui::Rect) -> Option<Vec3> {
        if !self.vis_bridge {
            return None;
        }
        let br = self.bridges.get(self.active_bridge_idx)?;
        let col = br.collider.as_ref()?;
        let (ro, rd) = self.camera.screen_ray(pos, rect);
        CrownSculptor::pick_exterior_brush_hit(col, None, ro, rd, self.brush_radius_mm, None)
            .map(|(hit, _)| hit)
    }

    fn pick_on_active_bridge_sculpt(
        &self,
        pos: Pos2,
        rect: egui::Rect,
        anchor_hint: Option<Vec3>,
    ) -> Option<Vec3> {
        if !self.vis_bridge {
            return None;
        }
        let br = self.bridges.get(self.active_bridge_idx)?;
        let col = br.collider.as_ref()?;
        let (ro, rd) = self.camera.screen_ray(pos, rect);
        CrownSculptor::pick_exterior_brush_hit(col, None, ro, rd, self.brush_radius_mm, anchor_hint)
            .map(|(hit, _)| hit)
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

    fn apply_brush_dab(&mut self, center: Vec3, case: &DentalCase) {
        let (r, s) = self.effective_brush_params(
            self.tablet_enabled && self.tablet_state.pen_active,
            self.tablet_state.effective_pressure,
        );
        self.apply_brush_dab_with_params(center, r, s, case);
    }

    fn apply_sculpt_segment_dabs(
        &mut self,
        bi: usize,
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
                self.bridges
                    .get(bi)
                    .and_then(|b| b.collider.as_ref())
                    .map(|col| col.project_point(raw_pt))
                    .unwrap_or(raw_pt)
            } else {
                picked
            };
            self.apply_brush_dab_with_params(proj_pt, brush_radius_mm, brush_strength_mm, case);
            self.sculpt_dab_count += 1;
            if self.sculpt_dab_count % 2 == 0 {
                self.refresh_active_bridge_collider_and_audit(bi, false);
            }
        }
    }

    fn apply_brush_dab_with_params(
        &mut self,
        center: Vec3,
        brush_radius_mm: f32,
        brush_strength_mm: f32,
        case: &DentalCase,
    ) {
        let mode = match self.tool_mode {
            BridgeToolMode::Add => SculptMode::Add,
            BridgeToolMode::Remove => SculptMode::Remove,
            BridgeToolMode::Smooth => SculptMode::Smooth,
            BridgeToolMode::Morph => return,
        };
        let bi = self.active_bridge_idx;
        self.next_rev += 1;
        let rev = self.next_rev;
        let Some(br) = self.bridges.get_mut(bi) else {
            return;
        };
        if let Some(sc) = &self.sculpt_cache {
            CrownSculptor::apply_brush_stroke_cached(
                &mut br.mesh,
                center,
                mode,
                brush_radius_mm,
                brush_strength_mm,
                case.design_params.min_thickness_mm,
                sc,
            );
        } else {
            CrownSculptor::apply_brush_stroke(
                &mut br.mesh,
                center,
                mode,
                brush_radius_mm,
                brush_strength_mm,
                case.design_params.min_thickness_mm,
                self.stroke_adjacency.as_deref(),
            );
        }
        br.rev = rev;
        self.occlusal_map_dirty = true;
        self.thickness_map_dirty = true;
    }

    pub fn ui(
        &mut self,
        ctx: &egui::Context,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        renderer: &Arc<Mutex<GlViewportRenderer>>,
    ) -> BridgeSculptAction {
        let mut action = BridgeSculptAction::None;
        if !self.is_sculpting && self.morph_session.is_none() {
            self.refresh_clinical_maps_if_needed(case);
        }

        // ==================================================================
        // VISOR 3D FULLSCREEN DEL PUENTE UNIDO
        // ==================================================================
        egui::CentralPanel::default()
            .frame(Frame::NONE.fill(theme::bg_deep()))
            .show(ctx, |ui| {
                let rect = ui.available_rect_before_wrap();
                let resp = ui.allocate_rect(rect, Sense::click_and_drag());

                let mut ctrl_handled_scroll = false;
                if resp.hovered() {
                    let ctrl_down = ui.input(|i| i.modifiers.ctrl);
                    let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                    if scroll.abs() > 0.1 && ctrl_down {
                        if self.tool_mode == BridgeToolMode::Morph {
                            self.morph_radius_mm = (self.morph_radius_mm + scroll.signum() * 0.20).clamp(0.50, 5.50);
                        } else {
                            let step = if self.brush_radius_mm < 1.0 { 0.08 } else { 0.15 };
                            self.brush_radius_mm = (self.brush_radius_mm + scroll.signum() * step).clamp(0.20, 4.50);
                        }
                        self.cursor_rev = self.bump();
                        ctrl_handled_scroll = true;
                    }
                }

                // Clic Izquierdo = Esculpido / Morphing libre sobre el puente unido (suprimido si Der está pulsado para paneo o Alt/Espacio para lápiz)
                let bi = self.active_bridge_idx;
                let stylus_nav = self.camera.is_stylus_nav_override(ui);
                let sec_down_bs = ui.input(|i| i.pointer.secondary_down());
                if ui.input(|i| i.pointer.primary_pressed()) && !sec_down_bs && !stylus_nav && resp.hovered() {
                    if let Some(p_pos) = ui.input(|i| i.pointer.interact_pos()) {
                        let is_brush_mode = matches!(
                            self.tool_mode,
                            BridgeToolMode::Add | BridgeToolMode::Remove | BridgeToolMode::Smooth
                        );
                        let picked_opt = if is_brush_mode {
                            self.pick_on_active_bridge_sculpt(p_pos, rect, self.hover_cursor_3d)
                        } else {
                            self.pick_on_active_bridge(p_pos, rect)
                        };
                        if let Some(picked) = picked_opt {
                            match self.tool_mode {
                                BridgeToolMode::Morph => {
                                    if let Some(sess) = self.bridges.get(bi).map(|b| {
                                        CrownSculptor::prepare_morph_session(
                                            &b.mesh,
                                            picked,
                                            self.morph_radius_mm,
                                        )
                                    }) {
                                        self.push_undo(bi);
                                        self.drag_start_pos = p_pos;
                                        self.morph_session = Some(sess);
                                        self.morph_cursor_3d = Some(picked);
                                        self.cursor_rev = self.bump();
                                    }
                                }
                                BridgeToolMode::Add | BridgeToolMode::Remove | BridgeToolMode::Smooth => {
                                    let sc = self
                                        .bridges
                                        .get(bi)
                                        .map(|b| CrownSculptor::prepare_sculpt_cache(&b.mesh));
                                    self.push_undo(bi);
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
                                    self.sculpt_cache = sc;
                                    if init_s > 0.0005 {
                                        self.apply_brush_dab(picked, case);
                                        self.sculpt_dab_count = 1;
                                    }
                                }
                            }
                        }
                    }
                }

                if ui.input(|i| i.pointer.primary_down() && !i.pointer.secondary_down()) && !stylus_nav {
                    if let Some(curr_pos) = ui.input(|i| i.pointer.interact_pos()) {
                        if self.morph_session.is_some() {
                            let morph_res = self.morph_session.as_ref().map(|sess| {
                                let dw = self.camera.screen_delta_to_world(
                                    sess.grab_point,
                                    self.drag_start_pos,
                                    curr_pos,
                                    rect,
                                );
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
                                self.set_active_bridge_mesh_fast(bi, deformed);
                            }
                        } else if self.is_sculpting {
                            if self.tablet_enabled && !self.tablet_state.stroke_samples.is_empty() {
                                let samples = self.tablet_state.stroke_samples.clone();
                                for sample in samples {
                                    if !rect.contains(sample.pos) {
                                        continue;
                                    }
                                    if let Some(picked) = self.pick_on_active_bridge_sculpt(
                                        sample.pos,
                                        rect,
                                        self.last_sculpt_pt,
                                    ) {
                                        let (eff_r, eff_s) = self.effective_brush_params(true, sample.pressure);
                                        self.hover_cursor_3d = Some(picked);
                                        self.cursor_rev = self.bump();
                                        if eff_s <= 0.0005 {
                                            continue;
                                        }
                                        let min_step = if self.tool_mode == BridgeToolMode::Smooth {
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
                                            self.apply_sculpt_segment_dabs(bi, prev_pt, picked, min_step, eff_r, dab_s, case);
                                        }
                                    }
                                }
                            } else if let Some(picked) = self.pick_on_active_bridge_sculpt(
                                curr_pos,
                                rect,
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
                                    let min_step = if self.tool_mode == BridgeToolMode::Smooth {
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
                                        self.apply_sculpt_segment_dabs(bi, prev_pt, picked, min_step, eff_r, dab_s, case);
                                    }
                                }
                            }
                        }
                    }
                } else if let Some(hp) = resp.hover_pos() {
                    let prev_c = self.hover_cursor_3d;
                    self.hover_cursor_3d = self.pick_on_active_bridge(hp, rect);
                    if let Some(nc) = self.hover_cursor_3d {
                        let moved = prev_c
                            .map(|pc| pc.distance_squared(nc) > 0.005 * 0.005)
                            .unwrap_or(true);
                        if moved {
                            self.cursor_rev = self.bump();
                        }
                    }
                }

                self.camera.handle_navigation_input(&resp, ui, rect, !ctrl_handled_scroll);

                if ui.input(|i| i.pointer.primary_released()) {
                    if self.morph_session.take().is_some() {
                        self.morph_cursor_3d = None;
                        self.refresh_active_bridge_collider_and_audit(bi, true);
                        self.save_all_bridges(case, case_manager);
                    }
                    if self.is_sculpting {
                        self.is_sculpting = false;
                        self.last_sculpt_pt = None;
                        self.last_sculpt_pressure = 0.0;
                        self.stroke_adjacency = None;
                        self.sculpt_cache = None;
                        self.sculpt_dab_count = 0;
                        self.refresh_active_bridge_collider_and_audit(bi, true);
                        self.save_all_bridges(case, case_manager);
                    }
                }

                let mut layers = Vec::new();
                if let Ok(mut guard) = renderer.lock() {
                    if self.vis_model {
                        if let Some((prep, rev)) = &self.prep_mesh {
                            let prep_tint = if case.prep_arch == "maxilla" {
                                self.model_color_maxilla
                            } else {
                                self.model_color_mandible
                            };
                            let (gk, cmap, mut sp) = RenderLayerSpec::solid_or_mesh_color(
                                "bs_prep",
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
                    if self.vis_antagonist {
                        if let Some((ant, rev)) = &self.ant_mesh {
                            let ant_tint = if case.prep_arch == "maxilla" {
                                self.model_color_mandible
                            } else {
                                self.model_color_maxilla
                            };
                            let (gk, cmap, sp) = RenderLayerSpec::solid_or_mesh_color(
                                "bs_ant",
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
                    if self.vis_margins {
                        let has_margins = case
                            .restorations
                            .values()
                            .any(|u| !u.is_pontic() && u.margin_points.len() >= 4);
                        if has_margins {
                            let m_rev = (self.loaded_sig ^ (self.margin_line_radius_mm.to_bits() as u64)).max(1);
                            if !guard.is_mesh_current("bs_margins", m_rev) {
                                let mut m_tube = TriMeshData::default();
                                for u in case.restorations.values() {
                                    if !u.is_pontic() && u.margin_points.len() >= 4 {
                                        let pts: Vec<Vec3> = u.margin_points.iter().map(|p| Vec3::from_array(*p)).collect();
                                        m_tube.merge_in_place(&build_tube_mesh(&pts, self.margin_line_radius_mm, true, 8));
                                    }
                                }
                                guard.ensure_mesh_uploaded("bs_margins", m_rev, &m_tube, ColorMapKind::Solid);
                            }
                            let mut sp = RenderLayerSpec::solid("bs_margins", m_rev, [0.20, 0.85, 0.62], 1.0);
                            sp.clip_affected = false;
                            layers.push(sp);
                        }
                    }
                    if self.vis_bridge {
                        let all_scope = self.analysis_scope == AnalysisScope::AllRestorations;
                        for (idx, br) in self.bridges.iter().enumerate() {
                            let is_act = idx == self.active_bridge_idx;
                            let apply_clinical = all_scope || is_act;
                            let (cmap, key, use_vc, prox_r) = if apply_clinical {
                                match self.clinical_analysis {
                                    ClinicalAnalysisMode::Proximity => (
                                        ColorMapKind::OcclusalProximityScalar,
                                        format!("bs_br_prox_{}", idx),
                                        true,
                                        self.proximity_range_mm,
                                    ),
                                    ClinicalAnalysisMode::Thickness => (
                                        ColorMapKind::ThicknessViridis,
                                        format!("bs_br_th_{}", idx),
                                        true,
                                        0.0,
                                    ),
                                    ClinicalAnalysisMode::None => (
                                        ColorMapKind::Solid,
                                        format!("bs_br_{}", idx),
                                        false,
                                        0.0,
                                    ),
                                }
                            } else {
                                (
                                    ColorMapKind::Solid,
                                    format!("bs_br_{}", idx),
                                    false,
                                    0.0,
                                )
                            };
                            guard.ensure_mesh_uploaded(&key, br.rev, &br.mesh, cmap);
                            let tint = if self.color_mode == CrownColorMode::Custom && !use_vc {
                                self.custom_bridge_colors
                                    .get(&idx)
                                    .copied()
                                    .unwrap_or(self.custom_bridge_color_all)
                            } else if self.color_mode == CrownColorMode::DiagnosticWax && !use_vc {
                                [0.94, 0.86, 0.65]
                            } else if is_act {
                                [0.99, 0.97, 0.93]
                            } else {
                                [0.92, 0.89, 0.82]
                            };
                            let mut sp = RenderLayerSpec::solid(key, br.rev, tint, self.op_bridge);
                            sp.use_vertex_color = use_vc;
                            sp.proximity_range_mm = prox_r;
                            sp.specular = 0.58;
                            sp.shininess = 38.0;
                            layers.push(sp);
                        }
                    }

                    if self.vis_bridge {
                        if let Some(cp) = self.morph_cursor_3d.or(self.hover_cursor_3d) {
                            let disp_r = if self.tablet_enabled && self.tablet_state.pen_active && self.is_sculpting {
                                self.effective_brush_params(true, self.tablet_state.effective_pressure).0
                            } else {
                                self.brush_radius_mm
                            };
                            let (ring_r, col) = match self.tool_mode {
                                BridgeToolMode::Morph => (self.morph_radius_mm, [0.78, 0.49, 1.0]),
                                BridgeToolMode::Add => (disp_r, [0.14, 0.82, 0.98]),
                                BridgeToolMode::Remove => (disp_r, [0.98, 0.30, 0.38]),
                                BridgeToolMode::Smooth => (disp_r, [0.22, 0.90, 0.56]),
                            };
                            if !guard.is_mesh_current("bs_cursor", self.cursor_rev) {
                                let ext_col = self
                                    .bridges
                                    .get(self.active_bridge_idx)
                                    .and_then(|b| b.collider.as_ref());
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
                                    "bs_cursor",
                                    self.cursor_rev,
                                    &ring_mesh,
                                    ColorMapKind::Solid,
                                );
                            }
                            let mut sp = RenderLayerSpec::solid("bs_cursor", self.cursor_rev, col, 0.92);
                            sp.unlit = true;
                            sp.clip_affected = false;
                            layers.push(sp);
                        }
                    }
                }

                let clip_plane = if self.cross_section {
                    let orig = self
                        .bridges
                        .get(self.active_bridge_idx)
                        .map(|b| b.mesh.center())
                        .unwrap_or(Vec3::ZERO);
                    Some(Vec4::new(1.0, 0.0, 0.0, -orig.x))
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
            });

        // Barra superior de vistas de cámara
        Area::new(egui::Id::new("bs_cam_bar"))
            .anchor(Align2::CENTER_TOP, egui::vec2(0.0, theme::viewport_top_offset(ctx)))
            .order(Order::Foreground)
            .show(ctx, |ui| {
                Frame::NONE
                    .fill(theme::floating_bar_fill())
                    .stroke(Stroke::new(1.1_f32, theme::accent_purple()))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::symmetric(8, 4))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            if ui.button(tr("Oclusal", "Occlusal", "Oclusal")).clicked() { self.camera.set_view_occlusal_top(); }
                            if ui.button("Intaglio").clicked() { self.camera.set_view_occlusal_bottom(); }
                            if ui.button(tr("Vestibular", "Buccal", "Vestibular")).clicked() { self.camera.set_view_frontal(); }
                            if ui.button("Lingual").clicked() { self.camera.set_view_lingual(); }
                            if ui.button(tr("Isométrica", "Isometric", "Isométrica")).clicked() { self.camera.set_view_isometric(); }
                            if ui.button(tr("Centrar", "Center", "Centralizar")).clicked() {
                                if let Some(b) = self.bridges.get(self.active_bridge_idx) {
                                    let (mn, mx) = b.mesh.bounds();
                                    self.camera.frame_bounds(mn - Vec3::splat(3.5), mx + Vec3::splat(3.5));
                                }
                            }
                        });
                    });
            });

        // ==================================================================
        // TARJETA IZQ 1: Diseño Libre (Puentes, Cutback y Núcleos Anatómicos)
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "bridge",
            "bs_card_info",
            tr("1. Diseño Libre (Pieza Activa)", "1. Free Design (Active Unit)", "1. Desenho Livre (Peça Ativa)"),
            theme::DockSide::Left,
            0,
            true,
            |ui| {
                if self.bridges.len() > 1 {
                    ui.horizontal_wrapped(|ui| {
                        for (idx, br) in self.bridges.iter().enumerate() {
                            let is_sel = self.active_bridge_idx == idx;
                            let col = if is_sel && theme::is_light() { Color32::WHITE } else { theme::text_primary() };
                            if ui.selectable_label(is_sel, RichText::new(&br.label).size(10.5).color(col)).clicked() {
                                self.active_bridge_idx = idx;
                                self.occlusal_map_dirty = true;
                                self.thickness_map_dirty = true;
                            }
                        }
                    });
                    ui.separator();
                }

                let active_fdis: Vec<i32> = self
                    .bridges
                    .get(self.active_bridge_idx)
                    .map(|b| b.fdis.clone())
                    .unwrap_or_default();

                if let Some(br) = self.bridges.get(self.active_bridge_idx) {
                    ui.add(egui::Label::new(RichText::new(&br.label).strong().size(11.5).color(theme::accent_cyan())).wrap());
                    let wt_ok = br.audit.watertight && br.audit.folded_edges == 0;
                    ui.add(
                        egui::Label::new(
                            RichText::new(format!(
                                "{} | {} tris | {:.1} cm³ | {}: {}",
                                if br.audit.watertight { "✔ Watertight" } else { tr("⚠ Revisar borde", "⚠ Check border", "⚠ Verificar borda") },
                                br.audit.n_faces,
                                br.audit.volume_mm3 / 1000.0,
                                tr("Pliegues", "Folds", "Dobras"),
                                br.audit.folded_edges
                            ))
                            .size(10.2)
                            .color(if wt_ok { theme::accent_emerald() } else { theme::accent_amber() }),
                        )
                        .wrap(),
                    );
                    if !br.connector_summary.is_empty() {
                        ui.add_space(2.0);
                        for line in &br.connector_summary {
                            ui.add(egui::Label::new(RichText::new(format!("• {}", line)).size(9.8).color(theme::text_muted())).wrap());
                        }
                    }
                } else {
                    ui.label(RichText::new(tr("⚠ No hay restauraciones activas en Diseño Libre.", "⚠ No active Free Design restorations.", "⚠ Nenhuma restauração ativa no Desenho Livre.")).color(theme::accent_amber()));
                }

                // Controles interactivos de Cutback y Núcleo Anatómico cuando la pieza/grupo los usa
                let cb_fdis: Vec<i32> = active_fdis
                    .iter()
                    .copied()
                    .filter(|f| case.restorations.get(f).map(|u| u.is_cutback()).unwrap_or(false))
                    .collect();
                let core_fdis: Vec<i32> = active_fdis
                    .iter()
                    .copied()
                    .filter(|f| case.restorations.get(f).map(|u| u.is_anatomical_core()).unwrap_or(false))
                    .collect();

                let mut params_changed = false;
                let mut slider_released = false;
                let active_is_bridge = self
                    .bridges
                    .get(self.active_bridge_idx)
                    .map(|b| b.is_bridge)
                    .unwrap_or(false);
                if !cb_fdis.is_empty() {
                    ui.separator();
                    ui.label(
                        RichText::new(tr("✂ Reducción Cutback (Anterior)", "✂ Anterior Cutback Reduction", "✂ Redução Cutback (Anterior)"))
                            .strong()
                            .size(10.5)
                            .color(theme::accent_amber()),
                    );
                    let mut depth = case
                        .restorations
                        .get(&cb_fdis[0])
                        .map(|u| u.cutback_depth_mm)
                        .unwrap_or(0.80);
                    let mut collar = case
                        .restorations
                        .get(&cb_fdis[0])
                        .map(|u| u.cutback_lingual_collar_mm)
                        .unwrap_or(2.00);
                    ui.horizontal(|ui| {
                        ui.spacing_mut().slider_width = 86.0;
                        ui.label(RichText::new(tr("Recorte:", "Depth:", "Corte:")).size(10.0));
                        let r = ui.add(egui::Slider::new(&mut depth, 0.30..=1.80).step_by(0.05).show_value(false));
                        if r.changed() {
                            for &f in &cb_fdis {
                                if let Some(u) = case.restorations.get_mut(&f) {
                                    u.cutback_depth_mm = depth;
                                }
                            }
                            params_changed = true;
                        }
                        if r.drag_stopped() {
                            slider_released = true;
                        }
                        ui.label(RichText::new(format!("{:.2} mm", depth)).strong().size(10.0).color(theme::accent_amber()));
                    });
                    ui.horizontal(|ui| {
                        ui.spacing_mut().slider_width = 86.0;
                        ui.label(RichText::new(tr("Collar L/P:", "L/P Collar:", "Colar L/P:")).size(10.0));
                        let r = ui.add(egui::Slider::new(&mut collar, 0.80..=4.50).step_by(0.10).show_value(false));
                        if r.changed() {
                            for &f in &cb_fdis {
                                if let Some(u) = case.restorations.get_mut(&f) {
                                    u.cutback_lingual_collar_mm = collar;
                                }
                            }
                            params_changed = true;
                        }
                        if r.drag_stopped() {
                            slider_released = true;
                        }
                        ui.label(RichText::new(format!("{:.1} mm", collar)).strong().size(10.0).color(theme::accent_cyan()));
                    });
                }

                if !core_fdis.is_empty() {
                    ui.separator();
                    ui.label(
                        RichText::new(tr("🧬 Reducción a Núcleo Anatómico", "🧬 Anatomical Core Reduction", "🧬 Redução a Núcleo Anatômico"))
                            .strong()
                            .size(10.5)
                            .color(theme::accent_purple_bright()),
                    );
                    let mut core_d = case
                        .restorations
                        .get(&core_fdis[0])
                        .map(|u| u.core_reduction_mm)
                        .unwrap_or(0.75);
                    let mut core_smooth = case
                        .restorations
                        .get(&core_fdis[0])
                        .map(|u| u.core_smooth_strength)
                        .unwrap_or(0.75);
                    ui.horizontal(|ui| {
                        ui.spacing_mut().slider_width = 86.0;
                        ui.label(RichText::new(tr("Reducción:", "Reduction:", "Redução:")).size(10.0));
                        let r = ui.add(egui::Slider::new(&mut core_d, 0.30..=1.80).step_by(0.05).show_value(false));
                        if r.changed() {
                            for &f in &core_fdis {
                                if let Some(u) = case.restorations.get_mut(&f) {
                                    u.core_reduction_mm = core_d;
                                }
                            }
                            params_changed = true;
                        }
                        if r.drag_stopped() {
                            slider_released = true;
                        }
                        ui.label(RichText::new(format!("{:.2} mm", core_d)).strong().size(10.0).color(theme::accent_purple_bright()));
                    });
                    ui.horizontal(|ui| {
                        ui.spacing_mut().slider_width = 86.0;
                        ui.label(RichText::new(tr("Suavizado:", "Smoothing:", "Suavização:")).size(10.0));
                        let r = ui.add(egui::Slider::new(&mut core_smooth, 0.0..=1.0).step_by(0.05).show_value(false));
                        if r.changed() {
                            for &f in &core_fdis {
                                if let Some(u) = case.restorations.get_mut(&f) {
                                    u.core_smooth_strength = core_smooth;
                                }
                            }
                            params_changed = true;
                        }
                        if r.drag_stopped() {
                            slider_released = true;
                        }
                        ui.label(RichText::new(format!("{:.0}%", core_smooth * 100.0)).strong().size(10.0).color(theme::accent_cyan()));
                    });
                }

                if params_changed {
                    let _ = case_manager.save_case(case);
                }
                if slider_released && !active_is_bridge {
                    self.load_case(case, case_manager, true);
                }

                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    let recalc_lbl = if !cb_fdis.is_empty() || !core_fdis.is_empty() {
                        tr("↻ Re-aplicar Recorte / Unión", "↻ Re-apply Reduction / Fuse", "↻ Reaplicar Redução / União")
                    } else {
                        tr("↻ Re-fusionar", "↻ Re-fuse", "↻ Re-fusionar")
                    };
                    if ui.button(recalc_lbl).clicked() {
                        self.load_case(case, case_manager, true);
                        action = BridgeSculptAction::StatusMessage(
                            tr(
                                "Diseño Libre recalculado (reducción Cutback / Núcleo y unión de puente actualizadas).",
                                "Free Design recalculated (Cutback / Core reduction and bridge union updated).",
                                "Desenho Livre recalculado (redução Cutback / Núcleo e união de ponte atualizadas).",
                            ).to_string(),
                        );
                    }
                    if ui.button(tr("← Volver a Diseño", "← Back to Design", "← Voltar ao Desenho")).clicked() {
                        self.save_all_bridges(case, case_manager);
                        action = BridgeSculptAction::ReturnToDesign;
                    }
                });
            },
        );

        // ==================================================================
        // TARJETA IZQ 2: Transformación Libre y Esculpido del Puente
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "bridge",
            "bs_card_tools",
            tr("2. Transf. Libre y Esculpido", "2. Free Transform & Sculpt", "2. Transf. Livre e Escultura"),
            theme::DockSide::Left,
            1,
            true,
            |ui| {
                ui.horizontal_wrapped(|ui| {
                    for (mode, lbl) in [
                        (BridgeToolMode::Morph, tr("✥ Morphing 3D", "✥ Morphing 3D", "✥ Morphing 3D")),
                        (BridgeToolMode::Add, tr("➕ Agregar", "➕ Add", "➕ Adicionar")),
                        (BridgeToolMode::Remove, tr("➖ Quitar", "➖ Remove", "➖ Remover")),
                        (BridgeToolMode::Smooth, tr("〰 Suavizar", "〰 Smooth", "〰 Suavizar")),
                    ] {
                        let is_sel = self.tool_mode == mode;
                        let col = if is_sel && theme::is_light() { Color32::WHITE } else { theme::text_primary() };
                        if ui.selectable_label(is_sel, RichText::new(lbl).strong().color(col)).clicked() {
                            self.tool_mode = mode;
                        }
                    }
                });

                ui.separator();
                match self.tool_mode {
                    BridgeToolMode::Morph => {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = 88.0;
                            ui.label(RichText::new(tr("Zona:", "Zone:", "Zona:")).strong().size(10.5));
                            ui.add(egui::Slider::new(&mut self.morph_radius_mm, 0.50..=5.50).show_value(false));
                            ui.label(RichText::new(format!("{:.2} mm", self.morph_radius_mm)).strong().size(10.5).color(theme::accent_purple_bright()));
                        });
                        ui.checkbox(&mut self.morph_normal_only, tr("Restringir a normal", "Constrain to normal", "Restringir à normal"));
                        ui.add(
                            egui::Label::new(
                                RichText::new(tr(
                                    "Clic Izq y arrastra cualquier cúspide, póntico o conector unido (Ctrl + Rueda ajusta radio).",
                                    "Left-drag any cusp, pontic or united connector (Ctrl + Wheel adjusts radius).",
                                    "Clique Esq e arraste qualquer cúspide, pôntico ou conector unido (Ctrl + Roda ajusta o raio).",
                                ))
                                .size(9.8)
                                .color(theme::text_muted()),
                            )
                            .wrap(),
                        );
                    }
                    BridgeToolMode::Add | BridgeToolMode::Remove | BridgeToolMode::Smooth => {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = 88.0;
                            ui.label(RichText::new(tr("Radio:", "Radius:", "Raio:")).strong().size(10.5));
                            ui.add(egui::Slider::new(&mut self.brush_radius_mm, 0.20..=4.50).show_value(false));
                            ui.label(RichText::new(format!("{:.2} mm", self.brush_radius_mm)).strong().size(10.5).color(theme::accent_emerald()));
                        });
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = 88.0;
                            ui.label(RichText::new(tr("Intensidad:", "Strength:", "Intensidade:")).strong().size(10.5));
                            let mut pct = crate::core::tablet::strength_mm_to_percent(self.brush_strength_mm);
                            if ui
                                .add(egui::Slider::new(&mut pct, 1.0..=100.0).step_by(1.0).show_value(false))
                                .changed()
                            {
                                self.brush_strength_mm = crate::core::tablet::percent_to_strength_mm(pct);
                            }
                            ui.label(RichText::new(format!("{:.0}%", pct.round())).strong().size(10.5).color(theme::text_primary()));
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
                }

                ui.add_space(3.0);
                let can_undo = !self.undo_stack.is_empty();
                if ui.add_enabled(can_undo, egui::Button::new(tr("↺ Deshacer (Ctrl+Z)", "↺ Undo (Ctrl+Z)", "↺ Desfazer (Ctrl+Z)"))).clicked() {
                    self.undo(case, case_manager);
                }
            },
        );

        // ==================================================================
        // TARJETA IZQ 3: Herramientas Inteligentes del Puente Unido
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "bridge",
            "bs_card_smart",
            tr("3. Herram. Inteligentes (Puente)", "3. Smart Tools (Bridge)", "3. Ferram. Inteligentes (Ponte)"),
            theme::DockSide::Left,
            2,
            true,
            |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().slider_width = 76.0;
                    ui.label(RichText::new(tr("Oclusal:", "Occlusal:", "Oclusal:")).size(10.0).strong());
                    ui.add(egui::Slider::new(&mut self.smart_occ_clearance_mm, -0.15..=0.50).show_value(false));
                    ui.label(RichText::new(format!("{:+.2} mm", self.smart_occ_clearance_mm)).size(10.0).color(theme::accent_emerald()).strong());
                });

                let bi = self.active_bridge_idx;
                if ui.add_sized([ui.available_width(), 24.0], egui::Button::new(tr("⚡ Adaptar Oclusión al Antag.", "⚡ Adapt Occlusion", "⚡ Adaptar Oclusão"))).clicked() {
                    if let (Some(br_m), Some((ant, _))) = (
                        self.bridges.get(bi).map(|b| b.mesh.clone()),
                        self.ant_mesh.as_ref(),
                    ) {
                        let res = SmartToolsEngine::smart_occlusal_contacts(
                            &br_m,
                            ant,
                            Vec3::from_array(case.insertion_axis),
                            self.smart_occ_clearance_mm,
                            true,
                            case.design_params.min_thickness_mm,
                        );
                        self.push_undo(bi);
                        self.set_active_bridge_mesh(bi, res);
                        self.save_all_bridges(case, case_manager);
                        action = BridgeSculptAction::StatusMessage(tr(
                            "Oclusión del puente adaptada al antagonista.",
                            "Bridge occlusion adapted to opposing arch.",
                            "Oclusão da ponte adaptada ao antagonista.",
                        ).to_string());
                    } else {
                        action = BridgeSculptAction::StatusMessage(tr(
                            "Importa o activa un antagonista para ajustar oclusión.",
                            "Import or enable an opposing arch scan first.",
                            "Importe ou ative um antagonista primeiro.",
                        ).to_string());
                    }
                }

                ui.add_space(3.0);
                ui.horizontal(|ui| {
                    ui.spacing_mut().slider_width = 76.0;
                    ui.label(RichText::new(tr("Gingival:", "Gingival:", "Gengival:")).size(10.0).strong());
                    ui.add(egui::Slider::new(&mut self.smart_gingival_offset_mm, -0.50..=0.50).show_value(false));
                    ui.label(RichText::new(format!("{:+.2} mm", self.smart_gingival_offset_mm)).size(10.0).color(theme::accent_cyan()).strong());
                });
                if ui.add_sized([ui.available_width(), 24.0], egui::Button::new(tr("🦷 Adaptar Póntico a la Encía", "🦷 Adapt Pontic to Gingiva", "🦷 Adaptar Pôntico à Gengiva"))).clicked() {
                    let zones_opt = self.bridges.get(bi).map(|b| b.pontic_zones.clone());
                    if let (Some(br_m), Some((prep, _)), Some(zones)) = (
                        self.bridges.get(bi).map(|b| b.mesh.clone()),
                        self.prep_mesh.as_ref(),
                        zones_opt,
                    ) {
                        if zones.is_empty() {
                            action = BridgeSculptAction::StatusMessage(tr(
                                "Este puente no contiene piezas marcadas como Póntico.",
                                "This bridge contains no units marked as Pontic.",
                                "Esta ponte não contém dentes definidos como Pôntico.",
                            ).to_string());
                        } else {
                            let res = SmartToolsEngine::smart_adapt_pontic_to_gingiva(
                                &br_m,
                                prep,
                                Vec3::from_array(case.insertion_axis),
                                self.smart_gingival_offset_mm,
                                Some(&zones),
                            );
                            self.push_undo(bi);
                            self.set_active_bridge_mesh(bi, res);
                            self.save_all_bridges(case, case_manager);
                            action = BridgeSculptAction::StatusMessage(tr(
                                "Zona basal del póntico reducida y adaptada a la encía sin alterar los pilares.",
                                "Pontic basal area reduced and adapted to gingiva while keeping abutments intact.",
                                "Base do pôntico reduzida e adaptada à gengiva preservando os pilares.",
                            ).to_string());
                        }
                    } else {
                        action = BridgeSculptAction::StatusMessage(tr(
                            "No hay malla de modelo/encía cargada para adaptar el póntico.",
                            "No master model / gingiva mesh loaded to adapt the pontic.",
                            "Nenhuma malha de modelo/gengiva carregada para adaptar o pôntico.",
                        ).to_string());
                    }
                }

                ui.add_space(3.0);
                ui.horizontal_wrapped(|ui| {
                    if ui.button(tr("🛡 Grosor Mín.", "🛡 Min. Wall", "🛡 Espessura Mín.")).clicked() {
                        if let Some(br_m) = self.bridges.get(bi).map(|b| b.mesh.clone()) {
                            self.push_undo(bi);
                            let res = SmartToolsEngine::smart_enforce_min_thickness(
                                &br_m,
                                case.design_params.min_thickness_mm,
                            );
                            self.set_active_bridge_mesh(bi, res);
                            self.save_all_bridges(case, case_manager);
                            action = BridgeSculptAction::StatusMessage(tr(
                                "Grosor mínimo reforzado en todo el puente.",
                                "Minimum wall thickness enforced across the entire bridge.",
                                "Espessura mínima reforçada em toda a ponte.",
                            ).to_string());
                        }
                    }
                    if ui.button(tr("✨ Suavizar Uniones", "✨ Smooth Joins", "✨ Suavizar Uniões")).clicked() {
                        if let Some(br_m) = self.bridges.get(bi).map(|b| b.mesh.clone()) {
                            self.push_undo(bi);
                            let res = SmartToolsEngine::smart_anatomical_smooth(
                                &br_m,
                                4,
                                case.design_params.min_thickness_mm,
                            );
                            self.set_active_bridge_mesh(bi, res);
                            self.save_all_bridges(case, case_manager);
                            action = BridgeSculptAction::StatusMessage(tr(
                                "Uniones y superficie del puente suavizadas sin perder sellado.",
                                "Bridge junctions and surface smoothed while preserving marginal seal.",
                                "Uniões e superfície da ponte suavizadas preservando o selamento.",
                            ).to_string());
                        }
                    }
                });
            },
        );

        // ==================================================================
        // TARJETA SUP. DERECHA: Transparencias 3D + Estética Visual
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "bridge",
            "bs_card_vis",
            tr("Menú de Transparencias 3D", "3D Visibility & Opacity", "Menu de Transparências 3D"),
            theme::DockSide::Right,
            0,
            true,
            |ui| {
                let mut layer_row = |vis: &mut bool, op: &mut f32, lbl: &str| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().slider_width = 72.0;
                        ui.checkbox(vis, lbl);
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.add(
                                egui::Slider::new(op, 0.05..=1.0)
                                    .custom_formatter(|v, _| format!("{:.0}%", v * 100.0))
                                    .show_value(true),
                            );
                        });
                    });
                };
                layer_row(&mut self.vis_bridge, &mut self.op_bridge, tr("Puente Unido", "United Bridge", "Ponte Unida"));
                layer_row(&mut self.vis_model, &mut self.op_model, tr("Modelo / Muñones", "Model / Dies", "Modelo / Preparos"));
                layer_row(&mut self.vis_antagonist, &mut self.op_antagonist, tr("Antagonista", "Opposing", "Antagonista"));
                ui.checkbox(&mut self.vis_margins, tr("Líneas de Margen", "Margin Lines", "Linhas de Término"));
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

                ui.add_space(2.0);
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(tr("Estética:", "Finish:", "Estética:"))
                            .size(10.0)
                            .strong()
                            .color(theme::text_muted()),
                    );
                    let prev_mode = self.color_mode;
                    let combo_w = if self.color_mode == CrownColorMode::Custom {
                        (ui.available_width() - 32.0).max(96.0)
                    } else {
                        (ui.available_width() - 4.0).max(120.0)
                    };
                    egui::ComboBox::from_id_salt("bs_color_mode")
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
                        let sw_rgb = self
                            .custom_bridge_colors
                            .get(&self.active_bridge_idx)
                            .copied()
                            .unwrap_or(self.custom_bridge_color_all);
                        let sw_c = Color32::from_rgb(
                            (sw_rgb[0].clamp(0.0, 1.0) * 255.0) as u8,
                            (sw_rgb[1].clamp(0.0, 1.0) * 255.0) as u8,
                            (sw_rgb[2].clamp(0.0, 1.0) * 255.0) as u8,
                        );
                        let (sw_rect, sw_resp) =
                            ui.allocate_exact_size(egui::vec2(20.0, 18.0), Sense::click());
                        ui.painter().rect_filled(sw_rect, 4.0, sw_c);
                        ui.painter().rect_stroke(
                            sw_rect,
                            4.0,
                            Stroke::new(1.2_f32, theme::accent_cyan()),
                            egui::StrokeKind::Inside,
                        );
                        if sw_resp
                            .on_hover_text(tr(
                                "Abrir/ocultar Menú Color personalizado",
                                "Toggle custom Color Menu",
                                "Abrir/ocultar Menu Cor personalizado",
                            ))
                            .clicked()
                        {
                            self.custom_color_popup_open = !self.custom_color_popup_open;
                        }
                    }
                    if self.color_mode != prev_mode {
                        if self.color_mode == CrownColorMode::Custom {
                            self.custom_color_popup_open = true;
                        } else {
                            self.custom_color_popup_open = false;
                        }
                    }
                });

                ui.checkbox(&mut self.cross_section, tr("Corte Transversal 50%", "50% Cross-Section", "Corte Transversal 50%"));
            },
        );

        if self.color_mode == CrownColorMode::Custom && self.custom_color_popup_open {
            let mut open = self.custom_color_popup_open;
            let active_bi = self.active_bridge_idx;
            egui::Window::new(tr(
                "🎨 Menú Color — Puentes",
                "🎨 Color Menu — Bridges",
                "🎨 Menu Cor — Pontes",
            ))
            .id(egui::Id::new("bs_custom_color_menu_popup"))
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .default_width(260.0)
            .default_pos(Pos2::new(
                (ctx.screen_rect().right() - 565.0).max(40.0),
                115.0,
            ))
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.selectable_value(
                        &mut self.custom_color_scope_all,
                        true,
                        tr("Todos los puentes", "All bridges", "Todas as pontes"),
                    );
                    ui.selectable_value(
                        &mut self.custom_color_scope_all,
                        false,
                        tr("Solo selección", "Selection only", "Só seleção"),
                    );
                });
                ui.separator();
                let mut rgb = if self.custom_color_scope_all {
                    self.custom_bridge_color_all
                } else {
                    self.custom_bridge_colors
                        .get(&active_bi)
                        .copied()
                        .unwrap_or(self.custom_bridge_color_all)
                };
                if theme::draw_dental_color_palette_controls(ui, &mut rgb) {
                    if self.custom_color_scope_all {
                        self.custom_bridge_color_all = rgb;
                        self.custom_bridge_colors.clear();
                    } else {
                        self.custom_bridge_colors.insert(active_bi, rgb);
                    }
                }
                ui.add_space(4.0);
                if ui
                    .small_button(tr("↺ Restaurar colores", "↺ Reset colors", "↺ Restaurar cores"))
                    .clicked()
                {
                    self.custom_bridge_color_all = [0.96, 0.94, 0.87];
                    self.custom_bridge_colors.clear();
                }
            });
            self.custom_color_popup_open = open;
        }

        // ==================================================================
        // TARJETA DER 1: Análisis Clínico Desacoplado (Proximidad / Grosores / Alcance)
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "bridge",
            "bs_card_clinical",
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
                    tr("Solo puente activo", "Active bridge", "Apenas ponte ativa"),
                    self.color_mode.label(),
                );
                if m_ch || s_ch {
                    self.occlusal_map_dirty = true;
                    self.thickness_map_dirty = true;
                    self.refresh_clinical_maps_if_needed(case);
                }
            },
        );

        // Botones sutiles Undo / Redo en el centro inferior
        let (bs_undo, bs_redo) = theme::show_subtle_undo_redo_pill(
            ctx,
            "bs_undo_redo_pill",
            !self.undo_stack.is_empty(),
            !self.redo_stack.is_empty(),
            self.undo_stack.len(),
            self.redo_stack.len(),
        );
        if bs_undo && self.undo(case, case_manager) {
            action = BridgeSculptAction::StatusMessage(
                tr("↺ Deshacer aplicado en Diseño Libre.", "↺ Undo applied in Free Design.", "↺ Desfazer aplicado no Desenho Livre.").to_string(),
            );
        } else if bs_redo && self.redo(case, case_manager) {
            action = BridgeSculptAction::StatusMessage(
                tr("↻ Rehacer aplicado en Diseño Libre.", "↻ Redo applied in Free Design.", "↻ Refazer aplicado no Desenho Livre.").to_string(),
            );
        }

        // ==================================================================
        // BOTÓN PRINCIPAL FLOTANTE INF. DERECHA: Exportar STL Final
        // ==================================================================
        let has_br = !self.bridges.is_empty();
        Area::new(egui::Id::new("bs_next_cta"))
            .anchor(Align2::RIGHT_BOTTOM, egui::vec2(-16.0, -34.0))
            .order(Order::Foreground)
            .show(ctx, |ui| {
                Frame::NONE
                    .fill(theme::floating_bar_fill())
                    .stroke(Stroke::new(1.5_f32, if has_br { theme::accent_emerald() } else { Color32::from_rgb(0xFB, 0x71, 0x85) }))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::same(6))
                    .show(ui, |ui| {
                        ui.add_enabled_ui(has_br, |ui| {
                            if theme::primary_button(ui, tr("Validar CAM y Exportar STL Final  →", "CAM Check & Export Final STL  →", "Validar CAM e Exportar STL Final  →")).clicked() {
                                self.save_all_bridges(case, case_manager);
                                action = BridgeSculptAction::ProceedToExport;
                            }
                        });
                    });
            });

        action
    }
}
