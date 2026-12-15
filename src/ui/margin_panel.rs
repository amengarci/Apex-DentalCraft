//! Módulo 3 (UI + Picking `parry3d`): Trazado y Edición de Línea de Margen por Puro Clic.
//!
//! Interacción sin tecla `Shift`:
//! - Pasar el mouse cerca de cualquier nodo de control lo resalta automáticamente (`#C77DFF`).
//! - Clic Izquierdo sobre un nodo resaltado lo agarra para moverlo libremente sobre el muñón; clic de nuevo lo fija.
//! - Clic Izquierdo + Clic Derecho simultáneos sobre un nodo lo eliminan al instante.
//! - Los márgenes trazados de otras piezas de la orden se visualizan en gris; clic en cualquiera los activa.
//! - Los pónticos de puente NO requieren trazado de margen cervical.
//! - Arrastrar con Clic Derecho rota la cámara 3D; rueda presionada panea y girar hace zoom.

use crate::core::case_manager::{CaseManager, DentalCase, ImplantCrownConfig};
use crate::core::i18n::{self, tr};
use crate::geometry::crown::{crop_mesh_to_margin_roi, CrownDesigner, MarginAuditResult};
use crate::geometry::margin::{
    build_closed_cylinder_mesh, build_insertion_arrow_mesh, build_tube_mesh, build_uv_sphere,
    MarginLineController,
};
use crate::geometry::mesh::{build_orthonormal_basis, MeshCollider, TriMeshData};
use crate::render::camera::OrbitCamera;
use crate::render::gl_renderer::{
    make_viewport_paint_callback, ColorMapKind, GlViewportRenderer, RenderLayerSpec,
};
use crate::theme::{self};
use egui::{Align2, Area, Color32, CornerRadius, FontId, Frame, Margin, Order, Pos2, RichText, Sense, Stroke};
use glam::Vec3;
use std::sync::{Arc, Mutex};

pub enum MarginAction {
    None,
    ProceedToDesign,
    StatusMessage(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MarginEditMode {
    Add,
    Insert,
    Move,
    AutoDetect,
}

#[derive(Debug, Clone)]
pub struct ChimneySphereDrag {
    pub start_sphere_world: Vec3,
    pub start_offset: Vec3,
    pub start_tilt_uv: [f32; 2],
    pub axis_dir: Vec3,
}

#[derive(Debug, Clone)]
pub struct AxisSphereDrag {
    pub arrow_origin: Vec3,
    pub start_tip_world: Vec3,
    pub arrow_len: f32,
}

pub struct MarginPanelState {
    pub camera: OrbitCamera,
    pub prep_mesh: Option<(TriMeshData, u64)>,
    pub ant_mesh: Option<(TriMeshData, u64)>,
    pub margin_ctrl: MarginLineController,
    pub margin_rev: u64,
    pub other_margins_rev: u64,
    pub next_rev: u64,

    pub mode: MarginEditMode,
    pub magnetic_snap: bool,
    pub show_curvature: bool,
    pub show_insertion_arrow: bool,
    pub show_chimney_cylinder: bool,
    pub show_undercut_map: bool,
    pub undercut_scalars: Vec<f32>,
    pub undercut_max_mm: f32,
    pub undercut_critical_verts: usize,
    pub undercut_rev: u64,
    pub axis_arrow_rev: u64,
    pub chimney_rev: u64,
    pub line_radius_mm: f32,
    pub node_radius_mm: f32,
    pub live_red_validation: bool,

    pub show_prep: bool,
    pub prep_opacity: f32,
    pub show_ant: bool,
    pub ant_opacity: f32,
    pub show_scan_colors: bool,
    pub model_color_mandible: [f32; 3],
    pub model_color_maxilla: [f32; 3],

    pub selected_node: Option<usize>,
    pub hovered_node: Option<usize>,
    pub grabbed_node: Option<usize>,
    pub hovered_other_margin: Option<i32>,
    pub hovered_chimney_sphere: bool,
    pub dragging_chimney_sphere: Option<ChimneySphereDrag>,
    pub manual_axis_mode: bool,
    pub hovered_axis_sphere: bool,
    pub dragging_axis_sphere: Option<AxisSphereDrag>,
    pub pad_drag_undo_pushed: bool,
    pub chord_delete_consumed: bool,
    pub press_start_pos: Option<Pos2>,

    /// Auditoría clínica en vivo ultrarrápida (< 2 ms, cero pausas)
    pub margin_audit: MarginAuditResult,

    /// Caché local recortada del muñón (~10K tris) para auditoría en vivo instantánea a 60 FPS
    /// incluso sobre escaneos intraorales de 360K+ triángulos.
    die_roi_cache: Option<(Vec3, TriMeshData, MeshCollider)>,

    pub undo_stack: Vec<(Vec<[f32; 3]>, [f32; 3], bool, ImplantCrownConfig)>,
    pub redo_stack: Vec<(Vec<[f32; 3]>, [f32; 3], bool, ImplantCrownConfig)>,
}

impl Default for MarginPanelState {
    fn default() -> Self {
        Self {
            camera: OrbitCamera::default(),
            prep_mesh: None,
            ant_mesh: None,
            margin_ctrl: MarginLineController::default(),
            margin_rev: 1,
            other_margins_rev: 1,
            next_rev: 1,
            mode: MarginEditMode::Add,
            magnetic_snap: true,
            show_curvature: false,
            show_insertion_arrow: true,
            show_chimney_cylinder: true,
            show_undercut_map: false,
            undercut_scalars: Vec::new(),
            undercut_max_mm: 0.0,
            undercut_critical_verts: 0,
            undercut_rev: 1,
            axis_arrow_rev: 1,
            chimney_rev: 1,
            line_radius_mm: 0.032,
            node_radius_mm: 0.095,
            live_red_validation: true,
            show_prep: true,
            prep_opacity: 1.0,
            show_ant: false,
            ant_opacity: 0.45,
            show_scan_colors: true,
            model_color_mandible: [0.94, 0.89, 0.81],
            model_color_maxilla: [0.85, 0.80, 0.89],
            selected_node: None,
            hovered_node: None,
            grabbed_node: None,
            hovered_other_margin: None,
            hovered_chimney_sphere: false,
            dragging_chimney_sphere: None,
            manual_axis_mode: false,
            hovered_axis_sphere: false,
            dragging_axis_sphere: None,
            pad_drag_undo_pushed: false,
            chord_delete_consumed: false,
            press_start_pos: None,
            margin_audit: MarginAuditResult::default(),
            die_roi_cache: None,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
        }
    }
}

fn unit_arch(fdi: i32) -> &'static str {
    if matches!(fdi / 10, 1 | 2) {
        "maxilla"
    } else {
        "mandible"
    }
}

fn dist_pt_to_segment_2d(p: Pos2, a: Pos2, b: Pos2) -> f32 {
    let ab = b - a;
    let l2 = ab.length_sq();
    if l2 < 1e-6 {
        return p.distance(a);
    }
    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
    p.distance(a + ab * t)
}

impl MarginPanelState {
    fn bump(&mut self) -> u64 {
        self.next_rev += 1;
        self.next_rev
    }

    pub fn apply_settings(&mut self, settings: &crate::core::settings::AppSettings) {
        let changed = (self.line_radius_mm - settings.margin_line_radius_mm).abs() > 1e-4
            || (self.node_radius_mm - settings.margin_node_radius_mm).abs() > 1e-4
            || self.live_red_validation != settings.margin_live_red_validation;
        self.line_radius_mm = settings.margin_line_radius_mm;
        self.node_radius_mm = settings.margin_node_radius_mm;
        self.live_red_validation = settings.margin_live_red_validation;
        self.camera.rotate_sensitivity = settings.camera_rotate_sensitivity;
        self.camera.zoom_sensitivity = settings.camera_zoom_sensitivity;
        self.camera.invert_zoom = settings.camera_invert_zoom;
        self.camera.nav_preset = settings.camera_nav_preset;
        self.camera.tablet_pen_alt_nav = settings.tablet_pen_alt_navigation;
        self.model_color_mandible = settings.model_color_mandible;
        self.model_color_maxilla = settings.model_color_maxilla;
        if changed {
            self.margin_rev = self.bump();
            self.other_margins_rev = self.bump();
        }
    }

    /// Garantiza una submalla ROI recortada (~10K tris) alrededor del margen para que la auditoría
    /// corra en < 1.5 ms sin pausas incluso sobre escaneos intraorales de 360K+ triángulos.
    fn ensure_die_roi(&mut self) {
        let Some((prep, _)) = &self.prep_mesh else {
            self.die_roi_cache = None;
            return;
        };
        if self.margin_ctrl.control_points.is_empty() {
            return;
        }
        let center: Vec3 = self.margin_ctrl.control_points.iter().copied().sum::<Vec3>()
            / self.margin_ctrl.control_points.len() as f32;
        let needs_rebuild = match &self.die_roi_cache {
            None => true,
            Some((c, _, _)) => c.distance_squared(center) > 2.5 * 2.5,
        };
        if needs_rebuild {
            let ref_pts = if self.margin_ctrl.curve_points.len() >= 4 {
                &self.margin_ctrl.curve_points
            } else {
                &self.margin_ctrl.control_points
            };
            let roi = crop_mesh_to_margin_roi(prep, ref_pts, 6.0);
            if let Some(col) = MeshCollider::from_mesh(&roi) {
                self.die_roi_cache = Some((center, roi, col));
            }
        }
    }

    /// Re-audita instantáneamente (< 1.5 ms, CERO pausas) los nodos de control de la línea de margen.
    pub fn refresh_audit(&mut self, case: &DentalCase, run_full_cement_check: bool) {
        let is_pontic = case.get_active_unit().map(|u| u.is_pontic()).unwrap_or(false);
        if is_pontic || !self.live_red_validation {
            self.margin_audit = MarginAuditResult::default();
            return;
        }
        if self.prep_mesh.is_none() || self.margin_ctrl.control_points.is_empty() {
            self.margin_audit = MarginAuditResult::default();
            return;
        }
        self.ensure_die_roi();
        let ax = Vec3::from_array(case.insertion_axis);
        if let Some((_, roi_mesh, roi_col)) = &self.die_roi_cache {
            self.margin_audit = CrownDesigner::audit_margin_nodes(
                roi_mesh,
                Some(roi_col),
                &self.margin_ctrl.control_points,
                &self.margin_ctrl.curve_points,
                ax,
                &case.design_params,
                run_full_cement_check,
            );
        } else if let Some((prep, _)) = &self.prep_mesh {
            self.margin_audit = CrownDesigner::audit_margin_nodes(
                prep,
                self.margin_ctrl.collider.as_ref(),
                &self.margin_ctrl.control_points,
                &self.margin_ctrl.curve_points,
                ax,
                &case.design_params,
                run_full_cement_check,
            );
        }
    }

    /// Recomputes real-time retentive undercut depths (in mm) on the active die whenever the undercut map is active.
    pub fn refresh_undercut_map(&mut self, case: &DentalCase) {
        if !self.show_undercut_map {
            return;
        }
        let is_pontic = case.get_active_unit().map(|u| u.is_pontic()).unwrap_or(false);
        let Some((prep, _)) = &self.prep_mesh else {
            self.undercut_scalars.clear();
            self.undercut_max_mm = 0.0;
            self.undercut_critical_verts = 0;
            return;
        };
        if is_pontic {
            self.undercut_scalars = vec![0.0; prep.positions.len()];
            self.undercut_max_mm = 0.0;
            self.undercut_critical_verts = 0;
            self.undercut_rev = self.bump();
            return;
        }
        let ref_pts: &[Vec3] = if self.margin_ctrl.curve_points.len() >= 4 {
            &self.margin_ctrl.curve_points
        } else {
            &self.margin_ctrl.control_points
        };
        let ax = Vec3::from_array(case.insertion_axis);
        let depths = CrownDesigner::compute_die_undercut_depths_mm(prep, ref_pts, ax);
        let mut max_d = 0.0_f32;
        let mut crit_cnt = 0usize;
        for &d in &depths {
            if d > max_d {
                max_d = d;
            }
            if d > 0.20 {
                crit_cnt += 1;
            }
        }
        self.undercut_scalars = depths;
        self.undercut_max_mm = max_d;
        self.undercut_critical_verts = crit_cnt;
        self.undercut_rev = self.bump();
    }

    /// Evaluates directions in the outward hemisphere and sets the unit insertion axis that minimizes undercuts.
    pub fn auto_optimize_insertion_axis(
        &mut self,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) -> Option<(f32, usize)> {
        if case.get_active_unit().map(|u| u.is_pontic()).unwrap_or(false) {
            return None;
        }
        let cur_ax = Vec3::from_array(case.insertion_axis);
        let (opt_ax, rem_ov, tilt_deg) = if self.margin_ctrl.curve_points.len() >= 4 {
            self.ensure_die_roi();
            if let Some((_, roi_mesh, _)) = &self.die_roi_cache {
                CrownDesigner::compute_optimal_insertion_axis(
                    roi_mesh,
                    &self.margin_ctrl.curve_points,
                    cur_ax,
                )
            } else if let Some((prep, _)) = &self.prep_mesh {
                CrownDesigner::compute_optimal_insertion_axis(
                    prep,
                    &self.margin_ctrl.curve_points,
                    cur_ax,
                )
            } else {
                return None;
            }
        } else if let Some((prep, _)) = &self.prep_mesh {
            // Even before 4 margin points exist, align along the mean outward normal of the preparation
            let c = if !self.margin_ctrl.control_points.is_empty() {
                self.margin_ctrl.control_points.iter().copied().sum::<Vec3>()
                    / self.margin_ctrl.control_points.len() as f32
            } else {
                prep.center()
            };
            let mut acc_n = Vec3::ZERO;
            for (i, &p) in prep.positions.iter().enumerate() {
                if p.distance_squared(c) <= 5.5 * 5.5 {
                    let n = prep.normals.get(i).copied().unwrap_or(cur_ax);
                    if n.dot(cur_ax) > -0.35 {
                        acc_n += n;
                    }
                }
            }
            let est = acc_n.normalize_or_zero();
            let chosen = if est.length_squared() > 0.25 { est } else { cur_ax.normalize_or_zero() };
            let td = chosen.dot(cur_ax.normalize_or_zero()).clamp(-1.0, 1.0).acos().to_degrees();
            (chosen, 0, td)
        } else {
            return None;
        };

        self.push_undo(case);
        case.insertion_axis = opt_ax.to_array();
        if let Some(u) = case.restorations.get_mut(&case.tooth_number) {
            u.insertion_axis = case.insertion_axis;
            u.insertion_axis_set = true;
        }
        self.refresh_audit(case, false);
        self.refresh_undercut_map(case);
        self.margin_rev = self.bump();
        self.axis_arrow_rev = self.bump();
        let _ = case_manager.save_case(case);
        Some((tilt_deg, rem_ov))
    }

    /// Sets the active unit's insertion axis directly from the current 3D camera viewing direction toward the die.
    pub fn set_axis_from_camera(&mut self, case: &mut DentalCase, case_manager: &CaseManager) {
        let dir = self.camera.back_dir().normalize_or_zero();
        if dir.length_squared() < 1e-5 {
            return;
        }
        self.push_undo(case);
        case.insertion_axis = dir.to_array();
        if let Some(u) = case.restorations.get_mut(&case.tooth_number) {
            u.insertion_axis = case.insertion_axis;
            u.insertion_axis_set = true;
        }
        self.refresh_audit(case, false);
        self.refresh_undercut_map(case);
        self.margin_rev = self.bump();
        self.axis_arrow_rev = self.bump();
        let _ = case_manager.save_case(case);
    }

    /// Computes and applies a single shared parallel insertion axis across all abutments of the active bridge.
    pub fn compute_common_bridge_axis(
        &mut self,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) -> Option<(Vec3, usize, usize)> {
        let grp = case.bridge_group_for_tooth(case.tooth_number)?;
        let Some((prep, _)) = &self.prep_mesh else {
            return None;
        };

        let mut abutment_margins: Vec<Vec<Vec3>> = Vec::new();
        for &fdi in &grp {
            let Some(u) = case.restorations.get(&fdi) else {
                continue;
            };
            if u.is_pontic() || unit_arch(fdi) != case.prep_arch {
                continue;
            }
            if fdi == case.tooth_number {
                if self.margin_ctrl.curve_points.len() >= 4 {
                    abutment_margins.push(self.margin_ctrl.curve_points.clone());
                } else if self.margin_ctrl.control_points.len() >= 4 {
                    abutment_margins.push(self.margin_ctrl.control_points.clone());
                }
            } else if u.margin_points.len() >= 4 {
                abutment_margins.push(u.margin_points.iter().map(|p| Vec3::from_array(*p)).collect());
            } else if u.margin_control_points.len() >= 4 {
                abutment_margins.push(
                    u.margin_control_points
                        .iter()
                        .map(|p| Vec3::from_array(*p))
                        .collect(),
                );
            }
        }
        if abutment_margins.is_empty() {
            return None;
        }

        let n_eval = abutment_margins.len();
        let hint = Vec3::from_array(case.insertion_axis);
        let (shared_ax, rem_ov) =
            CrownDesigner::compute_common_bridge_insertion_axis(prep, &abutment_margins, hint);

        self.push_undo(case);
        let shared_arr = shared_ax.to_array();
        case.insertion_axis = shared_arr;
        for &fdi in &grp {
            if let Some(u) = case.restorations.get_mut(&fdi) {
                u.insertion_axis = shared_arr;
                u.insertion_axis_set = true;
            }
        }
        self.refresh_audit(case, false);
        self.refresh_undercut_map(case);
        self.margin_rev = self.bump();
        self.axis_arrow_rev = self.bump();
        let _ = case_manager.save_case(case);
        Some((shared_ax, n_eval, rem_ov))
    }

    pub fn load_case(&mut self, case: &mut DentalCase, case_manager: &CaseManager) {
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.selected_node = None;
        self.hovered_node = None;
        self.grabbed_node = None;
        self.hovered_other_margin = None;
        self.hovered_chimney_sphere = false;
        self.dragging_chimney_sphere = None;
        self.chord_delete_consumed = false;

        // Si la pieza activa es un póntico (no lleva margen), enfocar automáticamente el primer pilar
        if case.get_active_unit().map(|u| u.is_pontic()).unwrap_or(false) {
            if let Some(&abutment_fdi) = case
                .restorations
                .iter()
                .find(|(_, u)| !u.is_pontic())
                .map(|(f, _)| f)
            {
                case.set_active_tooth(abutment_fdi);
                let _ = case_manager.save_case(case);
            }
        }

        self.load_arches(case, case_manager);
        self.load_margin_from_case(case);
        self.other_margins_rev = self.bump();

        if let Some((m, _)) = &self.prep_mesh {
            let (mn, mx) = m.bounds();
            self.camera.frame_bounds(mn, mx);
        }
    }

    /// Computes live world geometry `(ref_origin, base_pt, bot_pt, top_pt, chimney_dir, radius_mm)`
    /// for the active unit's implant access channel (`Chimenea`), aligned with `insertion_axis` + optional tilt.
    pub fn active_chimney_world_params(
        &self,
        case: &DentalCase,
    ) -> Option<(Vec3, Vec3, Vec3, Vec3, Vec3, f32)> {
        let u = case.get_active_unit()?;
        if !u.is_implant_crown() {
            return None;
        }
        let ref_origin = if self.margin_ctrl.curve_points.len() >= 2 {
            self.margin_ctrl.curve_points.iter().copied().sum::<Vec3>()
                / self.margin_ctrl.curve_points.len() as f32
        } else if !self.margin_ctrl.control_points.is_empty() {
            self.margin_ctrl.control_points.iter().copied().sum::<Vec3>()
                / self.margin_ctrl.control_points.len() as f32
        } else if u.margin_points.len() >= 2 {
            u.margin_points.iter().map(|p| Vec3::from_array(*p)).sum::<Vec3>()
                / u.margin_points.len() as f32
        } else if !u.margin_control_points.is_empty() {
            u.margin_control_points
                .iter()
                .map(|p| Vec3::from_array(*p))
                .sum::<Vec3>()
                / u.margin_control_points.len() as f32
        } else {
            self.prep_mesh
                .as_ref()
                .map(|(p, _)| p.center())
                .unwrap_or(Vec3::ZERO)
        };

        let base_pt = ref_origin + Vec3::from_array(u.implant_config.position_offset_mm);
        let z_default = if matches!(case.tooth_number / 10, 1 | 2) {
            Vec3::NEG_Z
        } else {
            Vec3::Z
        };
        let mut ax = Vec3::from_array(case.insertion_axis).normalize_or_zero();
        if ax.length_squared() < 1e-6 {
            ax = z_default;
        }
        let (bu, bv, _) = build_orthonormal_basis(ax);
        let max_tilt = 25.0_f32.to_radians().tan();
        let tilt = (bu * u.implant_config.axis_tilt_uv[0]
            + bv * u.implant_config.axis_tilt_uv[1])
            .clamp_length_max(max_tilt);
        let mut chimney_dir = (ax + tilt).normalize_or_zero();
        if chimney_dir.length_squared() < 1e-6 {
            chimney_dir = ax;
        }
        let bot_pt = base_pt - chimney_dir * 3.2;
        let top_pt = base_pt + chimney_dir * 8.2;
        let radius_mm = (u.implant_config.chimney_diameter_mm * 0.5).clamp(0.75, 2.25);
        Some((ref_origin, base_pt, bot_pt, top_pt, chimney_dir, radius_mm))
    }

    pub fn is_pos_over_chimney_sphere(&self, pos: Pos2, top_pt: Vec3, rect: egui::Rect) -> bool {
        if let Some(sp) = self.camera.world_to_screen(top_pt, rect) {
            pos.distance(sp) <= 18.0
        } else {
            false
        }
    }

    /// Devuelve `(origen_flecha, punta_esfera_insercion, direccion_unitaria, longitud_mm)` del eje de inserción.
    pub fn active_insertion_arrow_world_params(
        &self,
        case: &DentalCase,
    ) -> Option<(Vec3, Vec3, Vec3, f32)> {
        let arrow_origin = if self.margin_ctrl.curve_points.len() >= 2 {
            self.margin_ctrl.curve_points.iter().copied().sum::<Vec3>()
                / self.margin_ctrl.curve_points.len() as f32
        } else if !self.margin_ctrl.control_points.is_empty() {
            self.margin_ctrl.control_points.iter().copied().sum::<Vec3>()
                / self.margin_ctrl.control_points.len() as f32
        } else {
            self.prep_mesh.as_ref().map(|(p, _)| p.center())?
        };

        let ref_z = if matches!(case.tooth_number / 10, 1 | 2) {
            Vec3::NEG_Z
        } else {
            Vec3::Z
        };
        let mut ax_dir = Vec3::from_array(case.insertion_axis).normalize_or_zero();
        if ax_dir.length_squared() < 1e-6 {
            ax_dir = ref_z;
        }
        let imp_on = self.show_chimney_cylinder
            && case
                .get_active_unit()
                .map(|u| u.supports_implant_channel() && u.implant_config.enabled)
                .unwrap_or(false);
        let arrow_len = if imp_on { 11.4_f32 } else { 9.6_f32 };
        let tip_pt = arrow_origin + ax_dir * arrow_len;
        Some((arrow_origin, tip_pt, ax_dir, arrow_len))
    }

    pub fn is_pos_over_axis_sphere(&self, pos: Pos2, tip_pt: Vec3, rect: egui::Rect) -> bool {
        let hit_r = if self.manual_axis_mode { 23.0 } else { 19.5 };
        if let Some(sp) = self.camera.world_to_screen(tip_pt, rect) {
            pos.distance(sp) <= hit_r
        } else {
            false
        }
    }

    /// Estima la dirección anatómica natural del muñón activo hacia oclusal/incisal (independiente de la rotación global del escaneo).
    pub fn die_reference_axis(&self, case: &DentalCase) -> Vec3 {
        let arch_fallback = if matches!(case.tooth_number / 10, 1 | 2) {
            Vec3::NEG_Z
        } else {
            Vec3::Z
        };
        let margin_pts: &[Vec3] = if self.margin_ctrl.curve_points.len() >= 4 {
            &self.margin_ctrl.curve_points
        } else if self.margin_ctrl.control_points.len() >= 4 {
            &self.margin_ctrl.control_points
        } else {
            return arch_fallback;
        };
        let Some(roi_mesh) = self
            .die_roi_cache
            .as_ref()
            .map(|(_, m, _)| m)
            .or_else(|| self.prep_mesh.as_ref().map(|(m, _)| m))
        else {
            return arch_fallback;
        };
        if roi_mesh.positions.is_empty() || roi_mesh.indices.is_empty() {
            return arch_fallback;
        }

        let origin = margin_pts.iter().copied().sum::<Vec3>() / margin_pts.len() as f32;
        let r_max = margin_pts
            .iter()
            .map(|p| p.distance(origin))
            .fold(1.8_f32, f32::max);
        let r_lim2 = (r_max * 1.15) * (r_max * 1.15);

        // Normal del lazo cervical (Newell)
        let mut loop_n = Vec3::ZERO;
        for i in 0..margin_pts.len() {
            let a = margin_pts[i] - origin;
            let b = margin_pts[(i + 1) % margin_pts.len()] - origin;
            loop_n.x += (a.y - b.y) * (a.z + b.z);
            loop_n.y += (a.z - b.z) * (a.x + b.x);
            loop_n.z += (a.x - b.x) * (a.y + b.y);
        }
        let mut loop_dir = loop_n.normalize_or_zero();
        let n_pos = roi_mesh.positions.len();

        if loop_dir.length_squared() < 0.25 {
            let mut acc_n = Vec3::ZERO;
            for &[i0, i1, i2] in &roi_mesh.indices {
                let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
                if a >= n_pos || b >= n_pos || c >= n_pos {
                    continue;
                }
                let (p0, p1, p2) = (
                    roi_mesh.positions[a],
                    roi_mesh.positions[b],
                    roi_mesh.positions[c],
                );
                let mid = (p0 + p1 + p2) / 3.0;
                if mid.distance_squared(origin) <= r_lim2 {
                    acc_n += (p1 - p0).cross(p2 - p0);
                }
            }
            loop_dir = acc_n.normalize_or_zero();
            if loop_dir.length_squared() < 0.25 {
                let r_vert2 = (r_max * 1.10) * (r_max * 1.10);
                let mut v_acc = Vec3::ZERO;
                for (i, &p) in roi_mesh.positions.iter().enumerate() {
                    if p.distance_squared(origin) <= r_vert2 {
                        if let Some(&n) = roi_mesh.normals.get(i) {
                            v_acc += n;
                        }
                    }
                }
                loop_dir = v_acc.normalize_or_zero();
            }
        }
        if loop_dir.length_squared() < 0.25 {
            return arch_fallback;
        }

        // Desambiguar +loop_dir vs -loop_dir mediante la distribución y orientación del muñón dentro del cilindro marginal
        let cyl_r = r_max * 0.98;
        let cyl_r2 = cyl_r * cyl_r;
        let h_cap = (r_max * 4.5).max(18.0);
        let mut pos_max_h = 0.0_f32;
        let mut neg_max_h = 0.0_f32;
        let mut pos_cnt = 0_usize;
        let mut neg_cnt = 0_usize;
        let mut pos_n_align = 0.0_f32;
        let mut neg_n_align = 0.0_f32;
        let has_vert_normals = roi_mesh.normals.len() >= n_pos;

        for (i, &p) in roi_mesh.positions.iter().enumerate() {
            let rel = p - origin;
            let h = rel.dot(loop_dir);
            if h.abs() > h_cap {
                continue;
            }
            let perp_dist2 = rel.length_squared() - h * h;
            if perp_dist2 > cyl_r2 {
                continue;
            }
            if h > 0.20 {
                pos_cnt += 1;
                pos_max_h = pos_max_h.max(h);
            } else if h < -0.20 {
                neg_cnt += 1;
                neg_max_h = neg_max_h.max(-h);
            }
            if has_vert_normals {
                let nd = roi_mesh.normals[i].dot(loop_dir);
                if h > 0.15 {
                    pos_n_align += nd.max(0.0);
                } else if h < -0.15 {
                    neg_n_align += (-nd).max(0.0);
                }
            }
        }

        if !has_vert_normals {
            for &[i0, i1, i2] in &roi_mesh.indices {
                let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
                if a >= n_pos || b >= n_pos || c >= n_pos {
                    continue;
                }
                let (p0, p1, p2) = (
                    roi_mesh.positions[a],
                    roi_mesh.positions[b],
                    roi_mesh.positions[c],
                );
                let mid = (p0 + p1 + p2) / 3.0;
                let rel = mid - origin;
                let h = rel.dot(loop_dir);
                if h.abs() > h_cap || (rel.length_squared() - h * h) > cyl_r2 {
                    continue;
                }
                let fnrm = (p1 - p0).cross(p2 - p0).normalize_or_zero();
                let nd = fnrm.dot(loop_dir);
                if h > 0.15 {
                    pos_n_align += nd.max(0.0);
                } else if h < -0.15 {
                    neg_n_align += (-nd).max(0.0);
                }
            }
        }

        if (neg_cnt > 0 && pos_cnt == 0)
            || (neg_max_h > pos_max_h + 0.30)
            || ((pos_max_h - neg_max_h).abs() <= 0.30 && neg_n_align > pos_n_align + 0.5)
            || ((pos_max_h - neg_max_h).abs() <= 0.30
                && (pos_n_align - neg_n_align).abs() <= 0.5
                && loop_dir.dot(arch_fallback) < 0.0)
        {
            loop_dir = -loop_dir;
        }

        // Refinar el eje con normales ponderadas por área únicamente en la cara coronal del muñón
        let coronal_r = r_max * 1.05;
        let coronal_r2 = coronal_r * coronal_r;
        let mut acc_n = Vec3::ZERO;
        for &[i0, i1, i2] in &roi_mesh.indices {
            let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
            if a >= n_pos || b >= n_pos || c >= n_pos {
                continue;
            }
            let (p0, p1, p2) = (
                roi_mesh.positions[a],
                roi_mesh.positions[b],
                roi_mesh.positions[c],
            );
            let mid = (p0 + p1 + p2) / 3.0;
            let rel = mid - origin;
            let h = rel.dot(loop_dir);
            if h < -0.20 || h > h_cap {
                continue;
            }
            if (rel.length_squared() - h * h) > coronal_r2 {
                continue;
            }
            let cross = (p1 - p0).cross(p2 - p0);
            let fnrm = cross.normalize_or_zero();
            if fnrm.dot(loop_dir) > 0.05 {
                acc_n += cross;
            }
        }

        let acc_dir = acc_n.normalize_or_zero();
        let mut cand = if acc_dir.length_squared() > 0.25 {
            (acc_dir * 0.65 + loop_dir * 0.35).normalize_or_zero()
        } else {
            loop_dir
        };
        if cand.dot(loop_dir) <= 0.35 {
            cand = loop_dir;
        }


        if cand.length_squared() > 0.25 {
            cand.normalize()
        } else {
            arch_fallback
        }
    }

    /// Actualiza manualmente la dirección libre 3D del eje de inserción y recalcula en tiempo real el mapa de socavados.
    pub fn apply_manual_insertion_axis(
        &mut self,
        raw_axis: Vec3,
        case: &mut DentalCase,
        persist: bool,
        case_manager: &CaseManager,
    ) -> Vec3 {
        let mut dir = raw_axis.normalize_or_zero();
        if dir.length_squared() < 1e-6 {
            dir = self.die_reference_axis(case);
        }

        case.insertion_axis = dir.to_array();
        if let Some(u) = case.restorations.get_mut(&case.tooth_number) {
            u.insertion_axis = dir.to_array();
            u.insertion_axis_set = true;
        }
        if !self.show_undercut_map {
            self.show_undercut_map = true;
            self.show_curvature = false;
        }
        self.axis_arrow_rev = self.bump();
        self.chimney_rev = self.bump();
        self.refresh_audit(case, false);
        self.refresh_undercut_map(case);
        if persist {
            self.persist_margin(case, case_manager);
        }
        dir
    }

    fn load_arches(&mut self, case: &DentalCase, case_manager: &CaseManager) {
        self.die_roi_cache = None;
        let prep_path = case_manager
            .get_design_scan_path(case, &case.prep_arch)
            .or_else(|| case_manager.get_design_scan_path(case, "mandible"))
            .or_else(|| case_manager.get_design_scan_path(case, "maxilla"));

        if let Some(p) = prep_path {
            if let Ok(mut m) = TriMeshData::load_from_path(&p) {
                self.margin_ctrl.set_target_mesh(m.clone());
                m.custom_scalars = self.margin_ctrl.curvature_weights.clone();
                let rev = self.bump();
                self.prep_mesh = Some((m, rev));
            }
        } else {
            self.prep_mesh = None;
        }

        let ant_key = case.get_antagonist_arch();
        if let Some(p) = case_manager.get_design_scan_path(case, ant_key) {
            if let Ok(m) = TriMeshData::load_from_path(&p) {
                let rev = self.bump();
                self.ant_mesh = Some((m, rev));
            }
        } else {
            self.ant_mesh = None;
        }
    }

    fn load_margin_from_case(&mut self, case: &DentalCase) {
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.selected_node = None;
        self.hovered_node = None;
        self.grabbed_node = None;

        let is_pontic = case.get_active_unit().map(|u| u.is_pontic()).unwrap_or(false);
        if is_pontic {
            self.margin_ctrl.clear();
        } else if !case.margin_control_points.is_empty() {
            self.margin_ctrl.load_points(&case.margin_control_points);
        } else if !case.margin_points.is_empty() {
            let step = (case.margin_points.len() / 16).max(1);
            let sub: Vec<[f32; 3]> = case.margin_points.iter().step_by(step).copied().collect();
            self.margin_ctrl.load_points(&sub);
        } else {
            self.margin_ctrl.clear();
        }
        self.margin_rev = self.bump();
        self.other_margins_rev = self.bump();
        self.axis_arrow_rev = self.bump();
        self.chimney_rev = self.bump();
        self.hovered_chimney_sphere = false;
        self.dragging_chimney_sphere = None;
        self.hovered_axis_sphere = false;
        self.dragging_axis_sphere = None;
        self.pad_drag_undo_pushed = false;
        self.die_roi_cache = None;
        self.refresh_audit(case, false);
        self.refresh_undercut_map(case);
    }

    fn capture_undo_snap(&self, case: &DentalCase) -> (Vec<[f32; 3]>, [f32; 3], bool, ImplantCrownConfig) {
        let snap: Vec<[f32; 3]> = self
            .margin_ctrl
            .control_points
            .iter()
            .map(|p| p.to_array())
            .collect();
        let ax_set = case
            .get_active_unit()
            .map(|u| u.insertion_axis_set)
            .unwrap_or(false);
        let imp_cfg = case
            .get_active_unit()
            .map(|u| u.implant_config.clone())
            .unwrap_or_default();
        (snap, case.insertion_axis, ax_set, imp_cfg)
    }

    pub fn push_undo(&mut self, case: &DentalCase) {
        let entry = self.capture_undo_snap(case);
        self.undo_stack.push(entry);
        if self.undo_stack.len() > 40 {
            self.undo_stack.remove(0);
        }
        self.redo_stack.clear();
    }

    fn apply_margin_snapshot(
        &mut self,
        snap: (Vec<[f32; 3]>, [f32; 3], bool, ImplantCrownConfig),
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) {
        let (pts, ax, ax_set, imp_cfg) = snap;
        self.grabbed_node = None;
        self.hovered_node = None;
        self.dragging_chimney_sphere = None;
        self.dragging_axis_sphere = None;
        self.pad_drag_undo_pushed = false;
        self.margin_ctrl.load_points(&pts);
        case.insertion_axis = ax;
        if let Some(u) = case.restorations.get_mut(&case.tooth_number) {
            u.insertion_axis = ax;
            u.insertion_axis_set = ax_set;
            u.implant_config = imp_cfg;
        }
        self.selected_node = self.margin_ctrl.control_points.len().checked_sub(1);
        self.margin_rev = self.bump();
        self.other_margins_rev = self.bump();
        self.axis_arrow_rev = self.bump();
        self.chimney_rev = self.bump();
        self.die_roi_cache = None;
        self.refresh_audit(case, false);
        self.refresh_undercut_map(case);
        self.persist_margin(case, case_manager);
    }

    pub fn undo(&mut self, case: &mut DentalCase, case_manager: &CaseManager) -> bool {
        let Some(prev) = self.undo_stack.pop() else {
            return false;
        };
        let cur = self.capture_undo_snap(case);
        self.redo_stack.push(cur);
        if self.redo_stack.len() > 40 {
            self.redo_stack.remove(0);
        }
        self.apply_margin_snapshot(prev, case, case_manager);
        true
    }

    pub fn redo(&mut self, case: &mut DentalCase, case_manager: &CaseManager) -> bool {
        let Some(next) = self.redo_stack.pop() else {
            return false;
        };
        let cur = self.capture_undo_snap(case);
        self.undo_stack.push(cur);
        if self.undo_stack.len() > 40 {
            self.undo_stack.remove(0);
        }
        self.apply_margin_snapshot(next, case, case_manager);
        true
    }

    pub fn persist_margin(&self, case: &mut DentalCase, case_manager: &CaseManager) {
        case.ensure_restorations_initialized();
        if case.get_active_unit().map(|u| u.is_pontic()).unwrap_or(false) {
            let _ = case_manager.save_case(case);
            return;
        }
        let ctrl: Vec<[f32; 3]> = self.margin_ctrl.control_points.iter().map(|p| p.to_array()).collect();
        let curve: Vec<[f32; 3]> = self.margin_ctrl.curve_points.iter().map(|p| p.to_array()).collect();
        case.margin_control_points = ctrl.clone();
        case.margin_points = curve.clone();
        if let Some(u) = case.restorations.get_mut(&case.tooth_number) {
            u.margin_control_points = ctrl;
            u.margin_points = curve;
        }
        let _ = case_manager.save_case(case);
    }

    fn switch_tooth_in_margin(
        &mut self,
        target_fdi: i32,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) {
        self.persist_margin(case, case_manager);
        let prev_arch = case.prep_arch.clone();
        case.set_active_tooth(target_fdi);
        let _ = case_manager.save_case(case);
        if case.prep_arch != prev_arch {
            self.load_arches(case, case_manager);
        }
        self.hovered_other_margin = None;
        self.load_margin_from_case(case);
    }

    pub fn auto_detect_default(&mut self, case: &mut DentalCase, case_manager: &CaseManager) {
        if case.get_active_unit().map(|u| u.is_pontic()).unwrap_or(false) {
            return;
        }
        let is_veneer = case.get_active_unit().map(|u| u.is_veneer()).unwrap_or(false);
        let ax = Vec3::from_array(case.insertion_axis).normalize_or_zero();
        let ax = if ax.length_squared() > 1e-6 { ax } else { Vec3::Z };

        // Locate most prominent seed along `ax` near the center of the preparation
        let seed = {
            let Some((prep, _)) = &self.prep_mesh else {
                return;
            };
            let prep_ctr = prep.center();
            let mut best_h = f32::NEG_INFINITY;
            let mut best_seed = prep_ctr;
            for &p in &prep.positions {
                let lateral = (p - prep_ctr) - ax * (p - prep_ctr).dot(ax);
                if lateral.length_squared() <= 5.5 * 5.5 {
                    let h = p.dot(ax);
                    if h > best_h {
                        best_h = h;
                        best_seed = p;
                    }
                }
            }
            best_seed
        };
        self.push_undo(case);
        if is_veneer {
            self.margin_ctrl
                .auto_detect_veneer_margin_from_labial(seed, ax, 16, 4.4);
        } else {
            self.margin_ctrl
                .auto_detect_margin_from_stump_top(seed, ax, 16, 6.2);
        }
        self.selected_node = Some(0);
        self.grabbed_node = None;
        self.margin_rev = self.bump();
        self.other_margins_rev = self.bump();
        self.die_roi_cache = None;
        self.refresh_audit(case, false);
        self.refresh_undercut_map(case);
        self.persist_margin(case, case_manager);
    }

    fn find_hovered_node(&self, pos: Pos2, rect: egui::Rect) -> Option<usize> {
        self.find_hovered_node_with_radius(pos, rect, 14.0)
    }

    fn find_hovered_node_with_radius(&self, pos: Pos2, rect: egui::Rect, max_px: f32) -> Option<usize> {
        let mut best = None;
        let mut best_d = max_px;
        for (i, &pt) in self.margin_ctrl.control_points.iter().enumerate() {
            if let Some(sp) = self.camera.world_to_screen(pt, rect) {
                let d = pos.distance(sp);
                if d <= best_d {
                    best_d = d;
                    best = Some(i);
                }
            }
        }
        best
    }

    fn find_hovered_other_margin(&self, pos: Pos2, rect: egui::Rect, case: &DentalCase) -> Option<i32> {
        let mut best_fdi: Option<i32> = None;
        let mut best_d = 12.0_f32;
        for (&fdi, unit) in &case.restorations {
            if fdi == case.tooth_number || unit.is_pontic() || unit_arch(fdi) != case.prep_arch {
                continue;
            }
            let pts: &[ [f32; 3] ] = if unit.margin_points.len() >= 2 {
                &unit.margin_points
            } else if unit.margin_control_points.len() >= 2 {
                &unit.margin_control_points
            } else {
                continue;
            };
            let closed = unit.margin_control_points.len() >= 3 || unit.margin_points.len() >= 4;
            let n = pts.len();
            let step = if n > 90 { 2 } else { 1 };
            let screen_pts: Vec<Option<Pos2>> = pts
                .iter()
                .step_by(step)
                .map(|p| self.camera.world_to_screen(Vec3::from_array(*p), rect))
                .collect();
            let m = screen_pts.len();
            let segs = if closed { m } else { m.saturating_sub(1) };
            for i in 0..segs {
                if let (Some(a), Some(b)) = (screen_pts[i], screen_pts[(i + 1) % m]) {
                    let d = dist_pt_to_segment_2d(pos, a, b);
                    if d < best_d {
                        best_d = d;
                        best_fdi = Some(fdi);
                    }
                }
            }
            for p in &unit.margin_control_points {
                if let Some(sp) = self.camera.world_to_screen(Vec3::from_array(*p), rect) {
                    let d = pos.distance(sp);
                    if d < best_d {
                        best_d = d;
                        best_fdi = Some(fdi);
                    }
                }
            }
        }
        best_fdi
    }

    fn pick_on_prep(&self, pos: Pos2, rect: egui::Rect) -> Option<Vec3> {
        let col = self.margin_ctrl.collider.as_ref()?;
        let (ro, rd) = self.camera.screen_ray(pos, rect);
        col.cast_ray(ro, rd, 500.0).map(|(_, hit)| hit)
    }

    pub fn ui(
        &mut self,
        ctx: &egui::Context,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        renderer: &Arc<Mutex<GlViewportRenderer>>,
    ) -> MarginAction {
        let mut action = MarginAction::None;
        let active_is_pontic = case.get_active_unit().map(|u| u.is_pontic()).unwrap_or(false);

        // ==================================================================
        // LIENZO 3D A PANTALLA COMPLETA + INTERACCIÓN PURO CLIC CON `parry3d`
        // ==================================================================
        egui::CentralPanel::default()
            .frame(Frame::NONE.fill(theme::bg_deep()))
            .show(ctx, |ui| {
                let rect = ui.available_rect_before_wrap();
                let resp = ui.allocate_rect(rect, Sense::click_and_drag());

                let stylus_nav = self.camera.is_stylus_nav_override(ui);
                let prim_down = ui.input(|i| i.pointer.primary_down()) && !stylus_nav;
                let prim_pressed = ui.input(|i| i.pointer.primary_pressed()) && !stylus_nav;
                let prim_released = ui.input(|i| i.pointer.primary_released()) && !stylus_nav;
                let sec_down = ui.input(|i| i.pointer.secondary_down());
                let both_down = prim_down && sec_down;
                if stylus_nav {
                    self.press_start_pos = None;
                }
                if !both_down {
                    self.chord_delete_consumed = false;
                }

                // Interacción prioritaria con la esfera superior de la Chimenea sobre Implante
                let chimney_geom = if !active_is_pontic && self.show_chimney_cylinder {
                    self.active_chimney_world_params(case)
                } else {
                    None
                };

                if let Some(drag) = self.dragging_chimney_sphere.clone() {
                    if prim_down && !both_down {
                        ctx.set_cursor_icon(egui::CursorIcon::Grabbing);
                        if let Some(mpos) = ui.input(|i| i.pointer.interact_pos()) {
                            let (ro, rd) = self.camera.screen_ray(mpos, rect);
                            let plane_n = if rd.dot(drag.axis_dir).abs() >= 0.42 {
                                drag.axis_dir
                            } else {
                                -self.camera.forward()
                            };
                            let denom = rd.dot(plane_n);
                            if denom.abs() > 1e-5 {
                                let t = (drag.start_sphere_world - ro).dot(plane_n) / denom;
                                if t > 0.05 && t < 500.0 {
                                    let hit = ro + rd * t;
                                    let raw_delta = hit - drag.start_sphere_world;
                                    let perp_delta =
                                        raw_delta - drag.axis_dir * raw_delta.dot(drag.axis_dir);
                                    let shift_held = ui.input(|i| i.modifiers.shift);
                                    let base_ax = Vec3::from_array(case.insertion_axis).normalize_or_zero();
                                    let base_ax = if base_ax.length_squared() > 1e-6 {
                                        base_ax
                                    } else {
                                        Vec3::Z
                                    };
                                    let (bu, bv, _) = build_orthonormal_basis(base_ax);
                                    if let Some(u) = case.restorations.get_mut(&case.tooth_number) {
                                        if shift_held {
                                            let max_t = 25.0_f32.to_radians().tan();
                                            let mut du = drag.start_tilt_uv[0] + perp_delta.dot(bu) / 8.2;
                                            let mut dv = drag.start_tilt_uv[1] + perp_delta.dot(bv) / 8.2;
                                            let n2 = du * du + dv * dv;
                                            if n2 > max_t * max_t {
                                                let s = max_t / n2.sqrt();
                                                du *= s;
                                                dv *= s;
                                            }
                                            u.implant_config.axis_tilt_uv = [du, dv];
                                        } else {
                                            let new_off = (drag.start_offset + perp_delta).clamp_length_max(5.5);
                                            u.implant_config.position_offset_mm = new_off.to_array();
                                        }
                                        self.chimney_rev = self.bump();
                                    }
                                }
                            }
                        }
                    }
                    if prim_released || !prim_down {
                        self.dragging_chimney_sphere = None;
                        self.persist_margin(case, case_manager);
                        action = MarginAction::StatusMessage(
                            tr(
                                "Posición de la chimenea sobre implante actualizada.",
                                "Implant access channel position updated.",
                                "Posição da chaminé sobre implante atualizada.",
                            )
                            .to_string(),
                        );
                    }
                } else if !active_is_pontic && self.grabbed_node.is_none() {
                    let over_sphere = if let (Some(hpos), Some((_, _, _, top_pt, _, _))) =
                        (resp.hover_pos(), chimney_geom)
                    {
                        self.is_pos_over_chimney_sphere(hpos, top_pt, rect)
                    } else {
                        false
                    };
                    if over_sphere != self.hovered_chimney_sphere {
                        self.hovered_chimney_sphere = over_sphere;
                        self.chimney_rev = self.bump();
                    }
                    if self.hovered_chimney_sphere {
                        ctx.set_cursor_icon(egui::CursorIcon::Grab);
                    }
                    if prim_pressed && resp.hovered() && !both_down && !self.chord_delete_consumed {
                        if let (Some(p_pos), Some((_, _, _, top_pt, ch_dir, _))) =
                            (ui.input(|i| i.pointer.interact_pos()), chimney_geom)
                        {
                            if self.is_pos_over_chimney_sphere(p_pos, top_pt, rect) {
                                self.push_undo(case);
                                let (off_arr, tilt_arr) = case
                                    .get_active_unit()
                                    .map(|u| (u.implant_config.position_offset_mm, u.implant_config.axis_tilt_uv))
                                    .unwrap_or(([0.0, 0.0, 0.0], [0.0, 0.0]));
                                self.dragging_chimney_sphere = Some(ChimneySphereDrag {
                                    start_sphere_world: top_pt,
                                    start_offset: Vec3::from_array(off_arr),
                                    start_tilt_uv: tilt_arr,
                                    axis_dir: ch_dir,
                                });
                                self.press_start_pos = None;
                                self.hovered_chimney_sphere = true;
                                self.chimney_rev = self.bump();
                            }
                        }
                    }
                } else if self.hovered_chimney_sphere {
                    self.hovered_chimney_sphere = false;
                    self.chimney_rev = self.bump();
                }

                // Interacción con la esfera superior del Punto / Eje de Inserción (con socavados en tiempo real)
                let axis_geom = if !active_is_pontic && self.show_insertion_arrow {
                    self.active_insertion_arrow_world_params(case)
                } else {
                    None
                };

                if let Some(ax_drag) = self.dragging_axis_sphere.clone() {
                    if prim_down && !both_down {
                        ctx.set_cursor_icon(egui::CursorIcon::Grabbing);
                        if let Some(mpos) = ui.input(|i| i.pointer.interact_pos()) {
                            let (ro, rd_raw) = self.camera.screen_ray(mpos, rect);
                            let rd = rd_raw.normalize_or_zero();
                            if rd.length_squared() > 0.5 {
                                let radius = ax_drag.arrow_len.max(4.0);
                                let oc = ro - ax_drag.arrow_origin;
                                let b = oc.dot(rd);
                                let c = oc.length_squared() - radius * radius;
                                let disc = b * b - c;
                                let hit_tip = if disc >= 0.0 {
                                    let s = disc.sqrt();
                                    let t_near = -b - s;
                                    let t_far = -b + s;
                                    let t = if t_near > 0.05 { t_near } else { t_far };
                                    if t > 0.05 {
                                        Some(ro + rd * t)
                                    } else {
                                        None
                                    }
                                } else {
                                    let t_cl = (-b).max(0.05);
                                    Some(ro + rd * t_cl)
                                };
                                if let Some(tp) = hit_tip {
                                    let cand_dir = (tp - ax_drag.arrow_origin).normalize_or_zero();
                                    if cand_dir.length_squared() > 0.25 {
                                        self.apply_manual_insertion_axis(
                                            cand_dir,
                                            case,
                                            false,
                                            case_manager,
                                        );
                                    }
                                }
                            }
                        }
                    }
                    if prim_released || !prim_down {
                        self.dragging_axis_sphere = None;
                        self.persist_margin(case, case_manager);
                        action = MarginAction::StatusMessage(
                            tr(
                                "Eje de inserción actualizado manualmente con mapa de socavados en vivo.",
                                "Insertion axis manually updated with live undercut map.",
                                "Eixo de inserção atualizado manualmente com mapa de retenções ao vivo.",
                            )
                            .to_string(),
                        );
                    }
                } else if !active_is_pontic
                    && self.grabbed_node.is_none()
                    && self.dragging_chimney_sphere.is_none()
                    && !self.hovered_chimney_sphere
                {
                    let over_ax = if let (Some(hpos), Some((_, tip_pt, _, _))) =
                        (resp.hover_pos(), axis_geom)
                    {
                        self.is_pos_over_axis_sphere(hpos, tip_pt, rect)
                    } else {
                        false
                    };
                    if over_ax != self.hovered_axis_sphere {
                        self.hovered_axis_sphere = over_ax;
                        self.axis_arrow_rev = self.bump();
                    }
                    if self.hovered_axis_sphere {
                        ctx.set_cursor_icon(egui::CursorIcon::Grab);
                    }
                    if prim_pressed && resp.hovered() && !both_down && !self.chord_delete_consumed {
                        if let (Some(p_pos), Some((orig_pt, tip_pt, _, arrow_len))) =
                            (ui.input(|i| i.pointer.interact_pos()), axis_geom)
                        {
                            if self.is_pos_over_axis_sphere(p_pos, tip_pt, rect) {
                                self.push_undo(case);
                                if !self.show_undercut_map {
                                    self.show_undercut_map = true;
                                    self.show_curvature = false;
                                    self.refresh_undercut_map(case);
                                }
                                self.dragging_axis_sphere = Some(AxisSphereDrag {
                                    arrow_origin: orig_pt,
                                    start_tip_world: tip_pt,
                                    arrow_len,
                                });
                                self.press_start_pos = None;
                                self.hovered_axis_sphere = true;
                                self.axis_arrow_rev = self.bump();
                            }
                        }
                    }
                } else if self.hovered_axis_sphere {
                    self.hovered_axis_sphere = false;
                    self.axis_arrow_rev = self.bump();
                }

                // Detección prioritaria: Clic Izq + Der simultáneos sobre nodo => Eliminar nodo
                if both_down && !self.chord_delete_consumed && resp.hovered() && !active_is_pontic {
                    self.chord_delete_consumed = true;
                    self.press_start_pos = None;
                    let del_target = self.grabbed_node.or_else(|| {
                        ui.input(|i| i.pointer.interact_pos())
                            .and_then(|p| self.find_hovered_node_with_radius(p, rect, 16.5))
                    });
                    if let Some(del_idx) = del_target {
                        self.push_undo(case);
                        self.margin_ctrl.remove_control_point(Some(del_idx));
                        self.grabbed_node = None;
                        self.hovered_node = None;
                        self.selected_node = self.margin_ctrl.control_points.len().checked_sub(1);
                        self.die_roi_cache = None;
                        self.refresh_audit(case, false);
                        self.refresh_undercut_map(case);
                        self.margin_rev = self.bump();
                        self.other_margins_rev = self.bump();
                        self.persist_margin(case, case_manager);
                        action = MarginAction::StatusMessage(format!(
                            "{} #{} ({}).",
                            tr("Nodo", "Node", "Nó"),
                            del_idx + 1,
                            tr("Clic Izq + Der", "Left + Right Click", "Clique Esq + Dir")
                        ));
                    }
                }

                // Hover y movimiento libre de nodo agarrado (o detección de otros márgenes en gris)
                if let Some(hover_pos) = resp.hover_pos() {
                    if !active_is_pontic {
                        if let Some(grab_idx) = self.grabbed_node {
                            if !both_down {
                                if let Some(hit) = self.pick_on_prep(hover_pos, rect) {
                                    self.margin_ctrl.move_control_point(grab_idx, hit, self.magnetic_snap);
                                    self.refresh_audit(case, false);
                                    self.margin_rev = self.bump();
                                }
                            }
                        } else if !resp.dragged() {
                            let new_hov = self.find_hovered_node(hover_pos, rect);
                            if new_hov != self.hovered_node {
                                self.hovered_node = new_hov;
                                self.margin_rev = self.bump();
                            }
                            let new_other_hov = if self.hovered_node.is_none() {
                                self.find_hovered_other_margin(hover_pos, rect, case)
                            } else {
                                None
                            };
                            if new_other_hov != self.hovered_other_margin {
                                self.hovered_other_margin = new_other_hov;
                                self.other_margins_rev = self.bump();
                            }
                        }
                    } else if !resp.dragged() {
                        let new_other_hov = self.find_hovered_other_margin(hover_pos, rect, case);
                        if new_other_hov != self.hovered_other_margin {
                            self.hovered_other_margin = new_other_hov;
                            self.other_margins_rev = self.bump();
                        }
                    }
                }

                // Press inicial: fijar nodo agarrado / agarrar nodo / cambiar a otro margen gris / preparar clic en muñón
                let primary_pressed = prim_pressed
                    && self.dragging_chimney_sphere.is_none()
                    && self.dragging_axis_sphere.is_none();
                if primary_pressed && resp.hovered() && !both_down && !self.chord_delete_consumed {
                    if let Some(p_pos) = ui.input(|i| i.pointer.interact_pos()) {
                        if !active_is_pontic {
                            if let Some(grab_idx) = self.grabbed_node {
                                if let Some(hit) = self.pick_on_prep(p_pos, rect) {
                                    self.margin_ctrl.move_control_point(grab_idx, hit, self.magnetic_snap);
                                }
                                self.selected_node = Some(grab_idx);
                                self.grabbed_node = None;
                                self.press_start_pos = None;
                                self.refresh_audit(case, false);
                                self.refresh_undercut_map(case);
                                self.margin_rev = self.bump();
                                self.other_margins_rev = self.bump();
                                self.persist_margin(case, case_manager);
                            } else if let Some(hov_idx) = self.find_hovered_node(p_pos, rect) {
                                self.push_undo(case);
                                self.grabbed_node = Some(hov_idx);
                                self.selected_node = Some(hov_idx);
                                self.hovered_node = Some(hov_idx);
                                self.press_start_pos = None;
                                self.margin_rev = self.bump();
                            } else if let Some(other_fdi) = self.find_hovered_other_margin(p_pos, rect, case) {
                                self.press_start_pos = None;
                                self.switch_tooth_in_margin(other_fdi, case, case_manager);
                                action = MarginAction::StatusMessage(format!(
                                    "Margen de Pieza #{} activado para edición.",
                                    other_fdi
                                ));
                            } else {
                                self.press_start_pos = Some(p_pos);
                            }
                        } else if let Some(other_fdi) = self.find_hovered_other_margin(p_pos, rect, case) {
                            self.press_start_pos = None;
                            self.switch_tooth_in_margin(other_fdi, case, case_manager);
                            action = MarginAction::StatusMessage(format!(
                                "Margen de Pieza #{} activado para edición.",
                                other_fdi
                            ));
                        }
                    }
                }

                // Cámara 3D libre 360° (Clic Der = Rotar 360°; Rueda = Pan/Zoom; Clic Izq = Solo acción)
                self.camera.handle_navigation_input(&resp, ui, rect, true);

                // Release sin arrastre (<= 5 px) = Puro Clic en muñón
                if prim_released
                    && !both_down
                    && !self.chord_delete_consumed
                    && !active_is_pontic
                    && self.dragging_chimney_sphere.is_none()
                    && self.dragging_axis_sphere.is_none()
                {
                    if let (Some(start_p), Some(end_p)) = (self.press_start_pos.take(), ui.input(|i| i.pointer.interact_pos())) {
                        if start_p.distance(end_p) <= 5.5 && rect.contains(end_p) {
                            if let Some(picked) = self.pick_on_prep(end_p, rect) {
                                self.push_undo(case);
                                match self.mode {
                                    MarginEditMode::Add => {
                                        let idx = self.margin_ctrl.add_control_point(picked, self.magnetic_snap, false);
                                        self.selected_node = Some(idx);
                                    }
                                    MarginEditMode::Insert => {
                                        let idx = self.margin_ctrl.add_control_point(picked, self.magnetic_snap, true);
                                        self.selected_node = Some(idx);
                                    }
                                    MarginEditMode::Move => {
                                        if let Some(near) = self.margin_ctrl.find_nearest_control_point(picked, 1.6) {
                                            self.grabbed_node = Some(near);
                                            self.selected_node = Some(near);
                                        } else if let Some(sel) = self.selected_node {
                                            self.margin_ctrl.move_control_point(sel, picked, self.magnetic_snap);
                                        }
                                    }
                                    MarginEditMode::AutoDetect => {
                                        let ax = Vec3::from_array(case.insertion_axis);
                                        let is_ven = case.get_active_unit().map(|u| u.is_veneer()).unwrap_or(false);
                                        if is_ven {
                                            self.margin_ctrl.auto_detect_veneer_margin_from_labial(picked, ax, 16, 4.4);
                                        } else {
                                            self.margin_ctrl.auto_detect_margin_from_stump_top(picked, ax, 16, 6.2);
                                        }
                                        self.selected_node = Some(0);
                                    }
                                }
                                self.die_roi_cache = None;
                                self.refresh_audit(case, false);
                                self.refresh_undercut_map(case);
                                self.margin_rev = self.bump();
                                self.other_margins_rev = self.bump();
                                self.persist_margin(case, case_manager);
                            }
                        }
                    }
                } else if prim_released {
                    self.press_start_pos = None;
                }

                // Subir y ensamblar capas 3D
                let mut layers = Vec::new();
                let active_after = case.tooth_number;
                let active_is_pontic_now = case.get_active_unit().map(|u| u.is_pontic()).unwrap_or(false);

                if let Ok(mut guard) = renderer.lock() {
                    if self.show_prep {
                        if let Some((prep, rev)) = &self.prep_mesh {
                            if self.show_undercut_map && !active_is_pontic_now {
                                let k = if self.show_scan_colors && prep.has_vertex_colors() {
                                    "m3_prep_undercut_rgb"
                                } else {
                                    "m3_prep_undercut"
                                };
                                let urev = (*rev).wrapping_mul(100_003) ^ self.undercut_rev;
                                if !guard.is_mesh_current(k, urev) {
                                    let mut prep_uc = prep.clone();
                                    if !self.show_scan_colors {
                                        prep_uc.vertex_colors.clear();
                                    }
                                    if self.undercut_scalars.len() == prep_uc.positions.len() {
                                        prep_uc.custom_scalars = self.undercut_scalars.clone();
                                    } else {
                                        prep_uc.custom_scalars = vec![0.0; prep_uc.positions.len()];
                                    }
                                    guard.ensure_mesh_uploaded(k, urev, &prep_uc, ColorMapKind::DieUndercutMm);
                                }
                                let mut sp = RenderLayerSpec::solid(k, urev, [1.0, 1.0, 1.0], self.prep_opacity);
                                sp.use_vertex_color = true;
                                sp.specular = 0.28;
                                layers.push(sp);
                            } else if self.show_curvature {
                                guard.ensure_mesh_uploaded("m3_prep_curv", *rev, prep, ColorMapKind::CurvatureMagma);
                                let mut sp = RenderLayerSpec::solid("m3_prep_curv", *rev, [0.94, 0.89, 0.81], self.prep_opacity);
                                sp.use_vertex_color = true;
                                sp.specular = 0.30;
                                layers.push(sp);
                            } else {
                                let prep_tint = if case.prep_arch == "maxilla" {
                                    self.model_color_maxilla
                                } else {
                                    self.model_color_mandible
                                };
                                let (gk, cmap, mut sp) = RenderLayerSpec::solid_or_mesh_color(
                                    "m3_prep",
                                    *rev,
                                    prep,
                                    prep_tint,
                                    self.prep_opacity,
                                    self.show_scan_colors,
                                );
                                guard.ensure_mesh_uploaded(&gk, *rev, prep, cmap);
                                sp.specular = 0.30;
                                layers.push(sp);
                            }
                        }
                    }
                    if self.show_ant {
                        if let Some((ant, rev)) = &self.ant_mesh {
                            let ant_tint = if case.prep_arch == "maxilla" {
                                self.model_color_mandible
                            } else {
                                self.model_color_maxilla
                            };
                            let (gk, cmap, sp) = RenderLayerSpec::solid_or_mesh_color(
                                "m3_ant",
                                *rev,
                                ant,
                                ant_tint,
                                self.ant_opacity,
                                self.show_scan_colors,
                            );
                            guard.ensure_mesh_uploaded(&gk, *rev, ant, cmap);
                            layers.push(sp);
                        }
                    }

                    // Otros márgenes ya trazados en la misma arcada (en gris clicable)
                    let r_line = self.line_radius_mm.clamp(0.015, 0.120);
                    let r_node = self.node_radius_mm.clamp(0.050, 0.220);
                    let mut gray_lines = TriMeshData::default();
                    let mut gray_nodes = TriMeshData::default();
                    let mut hov_other_mesh = TriMeshData::default();

                    for (&fdi, unit) in &case.restorations {
                        if fdi == active_after || unit.is_pontic() || unit_arch(fdi) != case.prep_arch {
                            continue;
                        }
                        let is_hov = self.hovered_other_margin == Some(fdi);
                        let closed = unit.margin_control_points.len() >= 3 || unit.margin_points.len() >= 4;
                        let curve_pts: Vec<Vec3> = if unit.margin_points.len() >= 2 {
                            unit.margin_points.iter().map(|p| Vec3::from_array(*p)).collect()
                        } else {
                            unit.margin_control_points.iter().map(|p| Vec3::from_array(*p)).collect()
                        };
                        if curve_pts.len() >= 2 {
                            let rad = if is_hov { r_line * 1.32 } else { r_line * 0.92 };
                            let tube = build_tube_mesh(&curve_pts, rad, closed, 8);
                            if is_hov {
                                hov_other_mesh.merge_in_place(&tube);
                            } else {
                                gray_lines.merge_in_place(&tube);
                            }
                        }
                        for p in &unit.margin_control_points {
                            let sp = build_uv_sphere(Vec3::from_array(*p), r_node * 0.78, 6, 8);
                            if is_hov {
                                hov_other_mesh.merge_in_place(&sp);
                            } else {
                                gray_nodes.merge_in_place(&sp);
                            }
                        }
                    }

                    if !gray_lines.is_empty() {
                        guard.ensure_mesh_uploaded("m3_other_lines", self.other_margins_rev, &gray_lines, ColorMapKind::Solid);
                        let mut sp = RenderLayerSpec::solid("m3_other_lines", self.other_margins_rev, [0.56, 0.57, 0.63], 0.94);
                        sp.specular = 0.25;
                        layers.push(sp);
                    }
                    if !gray_nodes.is_empty() {
                        guard.ensure_mesh_uploaded("m3_other_nodes", self.other_margins_rev, &gray_nodes, ColorMapKind::Solid);
                        layers.push(RenderLayerSpec::solid("m3_other_nodes", self.other_margins_rev, [0.64, 0.65, 0.71], 0.94));
                    }
                    if !hov_other_mesh.is_empty() {
                        guard.ensure_mesh_uploaded("m3_other_hov", self.other_margins_rev, &hov_other_mesh, ColorMapKind::Solid);
                        let mut sp = RenderLayerSpec::solid("m3_other_hov", self.other_margins_rev, [0.80, 0.87, 0.96], 1.0);
                        sp.specular = 0.65;
                        layers.push(sp);
                    }

                    // Línea vectorial activa + nodos de control + Flecha 3D del Eje de Inserción
                    if !active_is_pontic_now {
                        if self.show_insertion_arrow {
                            if let Some((arrow_origin, tip_pt, ax_v, arrow_len)) =
                                self.active_insertion_arrow_world_params(case)
                            {
                                let ax_drag_flag: u64 = if self.dragging_axis_sphere.is_some() {
                                    3
                                } else if self.hovered_axis_sphere || self.manual_axis_mode {
                                    1
                                } else {
                                    0
                                };
                                let arrow_rev = (self.margin_rev.wrapping_mul(65_537)
                                    ^ self.axis_arrow_rev.wrapping_mul(257)
                                    ^ ax_drag_flag)
                                    .max(1);
                                if !guard.is_mesh_current("m3_axis_arrow", arrow_rev) {
                                    let arrow_mesh =
                                        build_insertion_arrow_mesh(arrow_origin, ax_v, arrow_len, 0.14);
                                    guard.ensure_mesh_uploaded(
                                        "m3_axis_arrow",
                                        arrow_rev,
                                        &arrow_mesh,
                                        ColorMapKind::Solid,
                                    );
                                    let tip_r = if self.dragging_axis_sphere.is_some()
                                        || self.hovered_axis_sphere
                                        || self.manual_axis_mode
                                    {
                                        0.52
                                    } else {
                                        0.38
                                    };
                                    let tip_sphere = build_uv_sphere(tip_pt, tip_r, 12, 16);
                                    guard.ensure_mesh_uploaded(
                                        "m3_axis_tip_sphere",
                                        arrow_rev,
                                        &tip_sphere,
                                        ColorMapKind::Solid,
                                    );
                                }
                                let arrow_rgb = if theme::is_light() {
                                    [0.48, 0.17, 0.84]
                                } else {
                                    [0.18, 0.80, 0.98]
                                };
                                let mut sp_solid =
                                    RenderLayerSpec::solid("m3_axis_arrow", arrow_rev, arrow_rgb, 1.0);
                                sp_solid.specular = 0.65;
                                sp_solid.shininess = 38.0;
                                layers.push(sp_solid);

                                let mut sp_xray =
                                    RenderLayerSpec::solid("m3_axis_arrow", arrow_rev, arrow_rgb, 0.28);
                                sp_xray.always_on_top = true;
                                sp_xray.unlit = true;
                                layers.push(sp_xray);

                                let tip_col = if self.dragging_axis_sphere.is_some() {
                                    [0.24, 0.94, 0.66]
                                } else if self.hovered_axis_sphere || self.manual_axis_mode {
                                    [0.99, 0.80, 0.16]
                                } else if theme::is_light() {
                                    [0.62, 0.28, 0.96]
                                } else {
                                    [0.45, 0.90, 1.00]
                                };
                                let mut sp_tip = RenderLayerSpec::solid(
                                    "m3_axis_tip_sphere",
                                    arrow_rev,
                                    tip_col,
                                    0.98,
                                );
                                sp_tip.specular = 0.72;
                                sp_tip.shininess = 44.0;
                                layers.push(sp_tip);

                                let mut sp_tip_x = RenderLayerSpec::solid(
                                    "m3_axis_tip_sphere",
                                    arrow_rev,
                                    tip_col,
                                    0.35,
                                );
                                sp_tip_x.always_on_top = true;
                                sp_tip_x.unlit = true;
                                layers.push(sp_tip_x);
                            }
                        }
                        if self.show_chimney_cylinder {
                            if let Some((_, _, bot_pt, top_pt, ch_dir, radius_mm)) =
                                self.active_chimney_world_params(case)
                            {
                                let arrow_rgb = if theme::is_light() {
                                    [0.48, 0.17, 0.84]
                                } else {
                                    [0.18, 0.80, 0.98]
                                };
                                let drag_flag: u64 = if self.dragging_chimney_sphere.is_some() {
                                    2
                                } else if self.hovered_chimney_sphere {
                                    1
                                } else {
                                    0
                                };
                                let crev = (self.margin_rev.wrapping_mul(131_071)
                                    ^ self.axis_arrow_rev.wrapping_mul(8_191)
                                    ^ self.chimney_rev.wrapping_mul(257)
                                    ^ drag_flag)
                                    .max(1);
                                if !guard.is_mesh_current("m3_chimney_cyl", crev) {
                                    let cyl_mesh =
                                        build_closed_cylinder_mesh(bot_pt, top_pt, radius_mm, 32);
                                    guard.ensure_mesh_uploaded(
                                        "m3_chimney_cyl",
                                        crev,
                                        &cyl_mesh,
                                        ColorMapKind::Solid,
                                    );

                                    let (cu, cv, _) = build_orthonormal_basis(ch_dir);
                                    let sides = 32usize;
                                    let mut bot_ring = Vec::with_capacity(sides);
                                    let mut top_ring = Vec::with_capacity(sides);
                                    for s in 0..sides {
                                        let ang = 2.0 * std::f32::consts::PI * (s as f32) / (sides as f32);
                                        let radial = (ang.cos() * cu + ang.sin() * cv) * radius_mm;
                                        bot_ring.push(bot_pt + radial);
                                        top_ring.push(top_pt + radial);
                                    }
                                    let mut rim_mesh = build_tube_mesh(&top_ring, 0.032, true, 8);
                                    rim_mesh.merge_in_place(&build_tube_mesh(&bot_ring, 0.028, true, 8));
                                    guard.ensure_mesh_uploaded(
                                        "m3_chimney_rim",
                                        crev,
                                        &rim_mesh,
                                        ColorMapKind::Solid,
                                    );

                                    let sp_r = if self.dragging_chimney_sphere.is_some()
                                        || self.hovered_chimney_sphere
                                    {
                                        0.50
                                    } else {
                                        0.40
                                    };
                                    let sp_mesh = build_uv_sphere(top_pt, sp_r, 12, 16);
                                    guard.ensure_mesh_uploaded(
                                        "m3_chimney_sphere",
                                        crev,
                                        &sp_mesh,
                                        ColorMapKind::Solid,
                                    );
                                }

                                let mut sp_cyl = RenderLayerSpec::solid(
                                    "m3_chimney_cyl",
                                    crev,
                                    arrow_rgb,
                                    0.40,
                                );
                                sp_cyl.specular = 0.55;
                                sp_cyl.shininess = 36.0;
                                layers.push(sp_cyl);

                                let mut sp_cyl_x = RenderLayerSpec::solid(
                                    "m3_chimney_cyl",
                                    crev,
                                    arrow_rgb,
                                    0.15,
                                );
                                sp_cyl_x.always_on_top = true;
                                sp_cyl_x.unlit = true;
                                layers.push(sp_cyl_x);

                                let mut sp_rim = RenderLayerSpec::solid(
                                    "m3_chimney_rim",
                                    crev,
                                    arrow_rgb,
                                    0.88,
                                );
                                sp_rim.specular = 0.60;
                                layers.push(sp_rim);

                                let sphere_col = if self.dragging_chimney_sphere.is_some() {
                                    [0.24, 0.94, 0.66]
                                } else if self.hovered_chimney_sphere {
                                    [0.99, 0.96, 0.86]
                                } else if theme::is_light() {
                                    [0.58, 0.25, 0.95]
                                } else {
                                    [0.38, 0.88, 1.00]
                                };
                                let mut sp_ball = RenderLayerSpec::solid(
                                    "m3_chimney_sphere",
                                    crev,
                                    sphere_col,
                                    0.98,
                                );
                                sp_ball.specular = 0.72;
                                sp_ball.shininess = 44.0;
                                layers.push(sp_ball);

                                let mut sp_ball_x = RenderLayerSpec::solid(
                                    "m3_chimney_sphere",
                                    crev,
                                    sphere_col,
                                    0.32,
                                );
                                sp_ball_x.always_on_top = true;
                                sp_ball_x.unlit = true;
                                layers.push(sp_ball_x);
                            }
                        }
                        if self.margin_ctrl.curve_points.len() >= 2 {
                            let closed = self.margin_ctrl.control_points.len() >= 3;
                            let tube = build_tube_mesh(&self.margin_ctrl.curve_points, r_line, closed, 10);
                            guard.ensure_mesh_uploaded("m3_tube", self.margin_rev, &tube, ColorMapKind::Solid);
                            let mut sp = RenderLayerSpec::solid("m3_tube", self.margin_rev, [0.20, 0.85, 0.62], 1.0);
                            sp.specular = 0.55;
                            layers.push(sp);

                            let n_cp = self.margin_ctrl.curve_points.len();
                            if self.margin_audit.bad_curve_mask.len() == n_cp
                                && self.margin_audit.bad_curve_mask.iter().any(|&b| b)
                            {
                                let mut bad_tube = TriMeshData::default();
                                let mut i = 0usize;
                                while i < n_cp {
                                    if !self.margin_audit.bad_curve_mask[i] {
                                        i += 1;
                                        continue;
                                    }
                                    let start = i;
                                    while i < n_cp && self.margin_audit.bad_curve_mask[i] {
                                        i += 1;
                                    }
                                    let end = i;
                                    let mut seg_pts: Vec<Vec3> = Vec::with_capacity(end - start + 2);
                                    if start > 0 {
                                        seg_pts.push(self.margin_ctrl.curve_points[start - 1]);
                                    } else if closed {
                                        seg_pts.push(self.margin_ctrl.curve_points[n_cp - 1]);
                                    }
                                    seg_pts.extend_from_slice(&self.margin_ctrl.curve_points[start..end]);
                                    if end < n_cp {
                                        seg_pts.push(self.margin_ctrl.curve_points[end]);
                                    } else if closed {
                                        seg_pts.push(self.margin_ctrl.curve_points[0]);
                                    }
                                    if seg_pts.len() >= 2 {
                                        bad_tube.merge_in_place(&build_tube_mesh(&seg_pts, r_line * 1.30, false, 10));
                                    }
                                }
                                if !bad_tube.is_empty() {
                                    guard.ensure_mesh_uploaded("m3_bad_tube", self.margin_rev, &bad_tube, ColorMapKind::Solid);
                                    let alert_rgb = if self.margin_audit.blocks_design {
                                        [0.96, 0.22, 0.22]
                                    } else {
                                        [0.98, 0.62, 0.10]
                                    };
                                    let mut sp_b = RenderLayerSpec::solid("m3_bad_tube", self.margin_rev, alert_rgb, 1.0);
                                    sp_b.specular = 0.60;
                                    layers.push(sp_b);
                                }
                            }
                        }

                        if !self.margin_ctrl.control_points.is_empty() {
                            let is_bad_node = |idx: usize| self.margin_audit.bad_node_indices.contains(&idx);
                            let is_blocking = self.margin_audit.blocks_design;
                            let r_bad = (r_node * 1.25).clamp(0.068, 0.250);
                            let r_hi = (r_node * 1.50).clamp(0.085, 0.300);
                            let mut regular = TriMeshData::default();
                            let mut bad_mesh = TriMeshData::default();
                            let active_hi = self.grabbed_node.or(self.selected_node);
                            for (idx, &pt) in self.margin_ctrl.control_points.iter().enumerate() {
                                if Some(idx) == active_hi || Some(idx) == self.hovered_node {
                                    continue;
                                }
                                if is_bad_node(idx) {
                                    bad_mesh.merge_in_place(&build_uv_sphere(pt, r_bad, 10, 12));
                                } else {
                                    regular.merge_in_place(&build_uv_sphere(pt, r_node, 8, 10));
                                }
                            }
                            if !regular.is_empty() {
                                guard.ensure_mesh_uploaded("m3_nodes", self.margin_rev, &regular, ColorMapKind::Solid);
                                layers.push(RenderLayerSpec::solid("m3_nodes", self.margin_rev, [0.95, 0.92, 0.83], 1.0));
                            }
                            if !bad_mesh.is_empty() {
                                guard.ensure_mesh_uploaded("m3_bad_nodes", self.margin_rev, &bad_mesh, ColorMapKind::Solid);
                                let bad_rgb = if is_blocking {
                                    [0.97, 0.16, 0.19]
                                } else {
                                    [0.99, 0.64, 0.12]
                                };
                                let mut sp_bad = RenderLayerSpec::solid("m3_bad_nodes", self.margin_rev, bad_rgb, 1.0);
                                sp_bad.specular = 0.65;
                                layers.push(sp_bad);
                            }

                            if let Some(hi) = active_hi {
                                if let Some(&pt) = self.margin_ctrl.control_points.get(hi) {
                                    let sp_m = build_uv_sphere(pt, r_hi, 10, 12);
                                    guard.ensure_mesh_uploaded("m3_sel_node", self.margin_rev, &sp_m, ColorMapKind::Solid);
                                    let col = if self.grabbed_node.is_some() {
                                        if is_bad_node(hi) {
                                            if is_blocking { [1.00, 0.24, 0.18] } else { [1.00, 0.68, 0.12] }
                                        } else {
                                            [0.24, 0.90, 0.64]
                                        }
                                    } else if is_bad_node(hi) {
                                        if is_blocking { [1.00, 0.16, 0.20] } else { [0.99, 0.64, 0.12] }
                                    } else {
                                        [0.78, 0.49, 1.00]
                                    };
                                    layers.push(RenderLayerSpec::solid("m3_sel_node", self.margin_rev, col, 1.0));
                                }
                            }

                            if let Some(hov) = self.hovered_node {
                                if Some(hov) != active_hi {
                                    if let Some(&pt) = self.margin_ctrl.control_points.get(hov) {
                                        let sp_m = build_uv_sphere(pt, r_hi, 10, 12);
                                        guard.ensure_mesh_uploaded("m3_hov_node", self.margin_rev, &sp_m, ColorMapKind::Solid);
                                        let col = if is_bad_node(hov) {
                                            if is_blocking { [1.00, 0.34, 0.34] } else { [1.00, 0.76, 0.28] }
                                        } else {
                                            [0.78, 0.49, 1.00]
                                        };
                                        layers.push(RenderLayerSpec::solid("m3_hov_node", self.margin_rev, col, 1.0));
                                    }
                                }
                            }
                        }
                    }
                }

                ui.painter().add(make_viewport_paint_callback(
                    Arc::clone(renderer),
                    rect,
                    &self.camera,
                    layers,
                    None,
                ));

                let painter = ui.painter().with_clip_rect(rect);

                // Etiqueta en vivo mientras se arrastra o resalta la esfera del punto de inserción
                if self.dragging_axis_sphere.is_some() || self.hovered_axis_sphere {
                    if let Some((_, tip_pt, ax_dir, _)) = self.active_insertion_arrow_world_params(case) {
                        if let Some(sp2d) = self.camera.world_to_screen(tip_pt, rect) {
                            let die_ref = self.die_reference_axis(case);
                            let deg = ax_dir.dot(die_ref).clamp(-1.0, 1.0).acos().to_degrees();
                            let uc_txt = if self.undercut_max_mm <= 0.005 {
                                tr("0.00 mm (Libre)", "0.00 mm (Clear)", "0.00 mm (Livre)").to_string()
                            } else {
                                format!("{:.2} mm", self.undercut_max_mm)
                            };
                            let lbl = format!("Eje {:.1}°  |  {}", deg, uc_txt);
                            let bd_col = if self.undercut_critical_verts > 0 {
                                Color32::from_rgb(0xEF, 0x44, 0x44)
                            } else if self.undercut_max_mm > 0.005 {
                                Color32::from_rgb(0xF5, 0x9E, 0x0B)
                            } else {
                                theme::accent_emerald()
                            };
                            let pill_c = Pos2::new(sp2d.x, (sp2d.y - 26.0).max(rect.top() + 18.0));
                            let pill_r = egui::Rect::from_center_size(pill_c, egui::vec2(158.0, 22.0));
                            painter.rect_filled(
                                pill_r,
                                CornerRadius::same(6),
                                Color32::from_rgba_unmultiplied(0x14, 0x02, 0x1D, 232),
                            );
                            painter.rect_stroke(
                                pill_r,
                                CornerRadius::same(6),
                                Stroke::new(1.3_f32, bd_col),
                                egui::StrokeKind::Inside,
                            );
                            painter.text(
                                pill_c,
                                Align2::CENTER_CENTER,
                                lbl,
                                FontId::proportional(10.8),
                                Color32::WHITE,
                            );
                        }
                    }
                }

                // Etiquetas FDI flotantes discretas sobre los márgenes en gris para seleccionarlos directo
                for (&fdi, unit) in &case.restorations {
                    if fdi == active_after || unit.is_pontic() || unit_arch(fdi) != case.prep_arch {
                        continue;
                    }
                    let pts: &[ [f32; 3] ] = if !unit.margin_points.is_empty() {
                        &unit.margin_points
                    } else if !unit.margin_control_points.is_empty() {
                        &unit.margin_control_points
                    } else {
                        continue;
                    };
                    let ctr: Vec3 = pts.iter().map(|p| Vec3::from_array(*p)).sum::<Vec3>() / pts.len() as f32;
                    if let Some(sp) = self.camera.world_to_screen(ctr, rect) {
                        let is_hov = self.hovered_other_margin == Some(fdi);
                        let badge_r = egui::Rect::from_center_size(sp, egui::vec2(34.0, 17.0));
                        painter.rect(
                            badge_r,
                            CornerRadius::same(4),
                            if is_hov {
                                Color32::from_rgba_unmultiplied(0x2D, 0x10, 0x45, 235)
                            } else {
                                Color32::from_rgba_unmultiplied(0x26, 0x26, 0x2C, 210)
                            },
                            Stroke::new(1.0_f32, if is_hov { theme::accent_cyan() } else { Color32::from_rgb(0x9A, 0x9E, 0xAA) }),
                            egui::StrokeKind::Inside,
                        );
                        painter.text(
                            badge_r.center(),
                            Align2::CENTER_CENTER,
                            format!("#{}", fdi),
                            FontId::proportional(10.0),
                            if is_hov { Color32::WHITE } else { Color32::from_rgb(0xE2, 0xE5, 0xEC) },
                        );
                    }
                }
            });

        // ==================================================================
        // BARRA FLOTANTE SUPERIOR CENTRAL: Vistas Rápidas
        // ==================================================================
        Area::new(egui::Id::new("m3_cam_bar"))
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
                            if ui.button("Lingual").clicked() { self.camera.set_view_lingual(); }
                            if ui.button("Mesial/Distal").clicked() { self.camera.set_view_lateral(); }
                            if ui.button(tr("Centrar Muñón", "Center Die", "Centralizar Preparo")).clicked() {
                                if let Some((m, _)) = &self.prep_mesh {
                                    let (mn, mx) = m.bounds();
                                    self.camera.frame_bounds(mn, mx);
                                }
                            }
                        });
                    });
            });

        // ==================================================================
        // VENTANA FLOTANTE IZQ 1: Pieza Activa y Herramienta Puro Clic
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "margin",
            "m3_card_tools",
            tr("1. Pieza y Margen (Clic)", "1. Active Unit & Margin", "1. Dente e Linha de Término"),
            theme::DockSide::Left,
            0,
            true,
            |ui| {
                let prev_tooth = case.tooth_number;
                let mut chosen_tooth = prev_tooth;
                ui.horizontal(|ui| {
                    ui.label(tr("Pieza:", "Unit:", "Dente:"));
                    egui::ComboBox::from_id_salt("m3_tooth_combo")
                        .width((ui.available_width() - 4.0).max(140.0))
                        .selected_text(format!(
                            "#{} — {}",
                            case.tooth_number,
                            case.get_active_unit()
                                .map(|u| i18n::tr_process_type(&u.process_type))
                                .unwrap_or_default()
                        ))
                        .show_ui(ui, |ui| {
                            for (&fdi, u) in &case.restorations {
                                let suffix = if u.is_pontic() {
                                    tr("Sin margen", "No margin", "Sem término").to_string()
                                } else if !u.margin_control_points.is_empty() {
                                    format!("✔ {} {}", u.margin_control_points.len(), tr("nodos", "nodes", "nós"))
                                } else {
                                    tr("Pendiente", "Pending", "Pendente").to_string()
                                };
                                ui.selectable_value(
                                    &mut chosen_tooth,
                                    fdi,
                                    format!("#{} — {} [{}]", fdi, i18n::tr_process_type(&u.process_type), suffix),
                                );
                            }
                        });
                });

                // Lista rápida clicable de todas las piezas de la orden
                if case.restorations.len() > 1 {
                    ui.horizontal_wrapped(|ui| {
                        for (&fdi, u) in &case.restorations {
                            let active = fdi == case.tooth_number;
                            let tag = if u.is_pontic() {
                                format!("#{} {}", fdi, tr("Pón.", "Pon.", "Pôn."))
                            } else if !u.margin_control_points.is_empty() {
                                format!("#{} ✔", fdi)
                            } else {
                                format!("#{} ○", fdi)
                            };
                            let tc = if active && theme::is_light() { Color32::WHITE } else { theme::text_primary() };
                            if ui.selectable_label(active, RichText::new(tag).size(10.5).color(tc)).clicked() {
                                chosen_tooth = fdi;
                            }
                        }
                    });
                }

                if chosen_tooth != prev_tooth {
                    self.switch_tooth_in_margin(chosen_tooth, case, case_manager);
                }

                let is_pontic_now = case.get_active_unit().map(|u| u.is_pontic()).unwrap_or(false);
                if is_pontic_now {
                    Frame::NONE
                        .fill(if theme::is_light() { Color32::from_rgb(0xE0, 0xF2, 0xFE) } else { Color32::from_rgba_unmultiplied(0x0D, 0x33, 0x3A, 220) })
                        .stroke(Stroke::new(1.1_f32, theme::accent_cyan()))
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::same(7))
                        .show(ui, |ui| {
                            ui.add(
                                egui::Label::new(
                                    RichText::new(format!(
                                        "ℹ {} #{} {}\n{}\n{}",
                                        tr("Pieza", "Unit", "Dente"),
                                        case.tooth_number,
                                        tr("es un Póntico de Puente.", "is a Bridge Pontic.", "é um Pôntico de Ponte."),
                                        tr("No requiere línea de margen cervical.", "Does not require a cervical margin line.", "Não requer linha de término cervical."),
                                        tr("Haz clic en otro pilar o en un margen gris del modelo para editarlo, o continúa directo al Diseño.", "Click another abutment or a gray margin line on the model to edit, or proceed straight to Design.", "Clique em outro pilar ou em um término cinza no modelo para editar, ou avance direto ao Desenho.")
                                    ))
                                    .size(10.2)
                                    .color(theme::text_primary()),
                                )
                                .wrap(),
                            );
                        });
                } else {
                    Frame::NONE
                        .fill(theme::bg_deep())
                        .stroke(Stroke::new(1.0_f32, theme::border_plum()))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::same(6))
                        .show(ui, |ui| {
                            ui.add(
                                egui::Label::new(
                                    RichText::new(tr(
                                        "• Clic Izq: Ejecutar herramienta en muñón\n\
                                         • Clic en Nodo: Mover libremente\n\
                                         • Clic Izq+Der en Nodo: Borrar nodo\n\
                                         • Clic Margen Gris: Activar esa pieza\n\
                                         • Clic Der: Rotar 360° | Rueda: Pan/Zoom",
                                        "• Left-Click: Apply tool on die\n\
                                         • Click Node: Move freely & drop\n\
                                         • Left+Right Node: Delete node\n\
                                         • Gray Margin: Switch unit\n\
                                         • Right-Drag: Orbit 360° | Wheel: Zoom",
                                        "• Clique Esq: Aplicar no preparo\n\
                                         • Clique Nó: Mover livremente\n\
                                         • Esq+Dir Nó: Excluir nó\n\
                                         • Término Cinza: Ativar dente\n\
                                         • Clique Dir: Girar 360° | Roda: Zoom",
                                    ))
                                    .size(10.0)
                                    .color(theme::text_primary()),
                                )
                                .wrap(),
                            );
                        });

                    ui.add_space(3.0);
                    egui::ComboBox::from_id_salt("m3_mode_combo")
                        .width(ui.available_width())
                        .selected_text(match self.mode {
                            MarginEditMode::Add => tr("1. Agregar Puntos (Clic)", "1. Add Points (Click)", "1. Adicionar Pontos (Clique)"),
                            MarginEditMode::Insert => tr("2. Insertar en Tramo (Clic)", "2. Insert on Segment (Click)", "2. Inserir no Trecho (Clique)"),
                            MarginEditMode::Move => tr("3. Mover Nodos (Clic -> Clic)", "3. Move Nodes (Click -> Click)", "3. Mover Nós (Clique -> Clique)"),
                            MarginEditMode::AutoDetect => tr("4. ★ Auto-Detectar (Clic Cima)", "4. ★ Auto-Detect (Click Top)", "4. ★ Auto-Detectar (Clique Topo)"),
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut self.mode, MarginEditMode::Add, tr("1. Agregar Puntos de Margen (Clic)", "1. Add Margin Points (Click)", "1. Adicionar Pontos de Término (Clique)"));
                            ui.selectable_value(&mut self.mode, MarginEditMode::Insert, tr("2. Insertar Punto en Tramo (Clic)", "2. Insert Point on Segment (Click)", "2. Inserir Ponto no Trecho (Clique)"));
                            ui.selectable_value(&mut self.mode, MarginEditMode::Move, tr("3. Mover Nodos (Clic -> Mover -> Clic)", "3. Move Nodes (Click -> Move -> Click)", "3. Mover Nós (Clique -> Mover -> Clique)"));
                            ui.selectable_value(&mut self.mode, MarginEditMode::AutoDetect, tr("4. ★ Auto-Detectar Margen (Clic Cima)", "4. ★ Auto-Detect Margin (Click Occlusal)", "4. ★ Auto-Detectar Término (Clique Topo)"));
                        });

                    ui.checkbox(&mut self.magnetic_snap, tr("Imán a Cresta / Chamfer", "Magnetic Snap to Finish-Line", "Ímã à Crista do Término"));
                    if ui
                        .checkbox(
                            &mut self.show_curvature,
                            tr("Resaltar Curvatura Cervical", "Highlight Cervical Curvature", "Destacar Curvatura Cervical"),
                        )
                        .changed()
                        && self.show_curvature
                    {
                        self.show_undercut_map = false;
                    }

                    if theme::accent_button(ui, tr("★ Auto-Detectar Margen (Centro)", "★ Auto-Detect Margin (Die Center)", "★ Auto-Detectar Término (Centro)")).clicked() {
                        self.auto_detect_default(case, case_manager);
                        action = MarginAction::StatusMessage(tr(
                            "Línea de margen detectada automáticamente (16 nodos).",
                            "Margin line auto-detected (16 control nodes).",
                            "Linha de término detectada automaticamente (16 nós).",
                        ).to_string());
                    }
                }
            },
        );

        // ==================================================================
        // VENTANA FLOTANTE IZQ 2: Control y Edición de Nodos
        // ==================================================================
        let active_is_pontic_card = case.get_active_unit().map(|u| u.is_pontic()).unwrap_or(false);
        theme::show_cad_window(
            ctx,
            "margin",
            "m3_card_nodes",
            tr("2. Control y Edición de Nodos", "2. Control Node Editing", "2. Controle e Edição de Nós"),
            theme::DockSide::Left,
            1,
            true,
            |ui| {
                if active_is_pontic_card {
                    ui.add(
                        egui::Label::new(
                            RichText::new(tr("Póntico seleccionado — Sin línea de terminación requerida.", "Pontic selected — No finish line required.", "Pôntico selecionado — Nenhuma linha de término necessária."))
                                .size(10.5)
                                .color(theme::accent_cyan()),
                        )
                        .wrap(),
                    );
                } else {
                    ui.label(
                        RichText::new(format!(
                            "{}: {} | {}: {}",
                            tr("Nodos", "Nodes", "Nós"),
                            self.margin_ctrl.control_points.len(),
                            tr("Spline", "Spline", "Spline"),
                            self.margin_ctrl.curve_points.len()
                        ))
                        .strong()
                        .size(11.0)
                        .color(theme::accent_purple_bright()),
                    );

                    let status_str = if let Some(g) = self.grabbed_node {
                        format!(
                            "✥ {} #{} — {}",
                            tr("Moviendo Nodo", "Moving Node", "Movendo Nó"),
                            g + 1,
                            tr("Haz Clic para fijarlo (Izq+Der lo borra)", "Click to drop (Left+Right deletes)", "Clique para fixar (Esq+Dir exclui)")
                        )
                    } else if let Some(h) = self.hovered_node {
                        format!(
                            "◉ {} #{} — {}",
                            tr("Nodo", "Node", "Nó"),
                            h + 1,
                            tr("Clic: mover | Izq+Der: borrar", "Click: move | L+R: delete", "Clique: mover | E+D: excluir")
                        )
                    } else if let Some(s) = self.selected_node {
                        format!("{}: #{}", tr("Nodo activo", "Active node", "Nó ativo"), s + 1)
                    } else {
                        tr("Pasa el mouse sobre un nodo para resaltarlo", "Hover over a node to highlight it", "Passe o mouse sobre um nó para destacá-lo").to_string()
                    };
                    ui.add(egui::Label::new(RichText::new(status_str).size(10.0).color(theme::accent_emerald())).wrap());

                    if !self.margin_ctrl.control_points.is_empty() {
                        if !self.margin_audit.valid_for_cement {
                            let (fill_c, stroke_c, txt_c) = if self.margin_audit.blocks_design {
                                (
                                    Color32::from_rgba_unmultiplied(0x52, 0x0A, 0x16, 220),
                                    Color32::from_rgb(0xF8, 0x38, 0x42),
                                    Color32::from_rgb(0xFF, 0xD2, 0xD5),
                                )
                            } else {
                                (
                                    Color32::from_rgba_unmultiplied(0x47, 0x2B, 0x06, 220),
                                    Color32::from_rgb(0xF5, 0x9E, 0x0B),
                                    Color32::from_rgb(0xFE, 0xF3, 0xC7),
                                )
                            };
                            Frame::NONE
                                .fill(fill_c)
                                .stroke(Stroke::new(1.1_f32, stroke_c))
                                .corner_radius(CornerRadius::same(6))
                                .inner_margin(Margin::same(6))
                                .show(ui, |ui| {
                                    ui.add(egui::Label::new(RichText::new(&self.margin_audit.message).strong().size(10.0).color(txt_c)).wrap());
                                });
                        } else if self.margin_ctrl.control_points.len() >= 4 {
                            ui.add(
                                egui::Label::new(
                                    RichText::new(tr("✔ Margen verificado: libre de interferencias", "✔ Margin verified: interference-free", "✔ Término verificado: livre de interferências"))
                                        .strong()
                                        .size(10.0)
                                        .color(theme::accent_emerald()),
                                )
                                .wrap(),
                            );
                        }
                    }

                    ui.horizontal_wrapped(|ui| {
                        if ui.button(tr("Ordenar 360°", "Sort 360°", "Ordenar 360°")).clicked() && self.margin_ctrl.control_points.len() >= 3 {
                            self.push_undo(case);
                            self.margin_ctrl.order_points_angularly(Vec3::from_array(case.insertion_axis));
                            self.refresh_audit(case, false);
                            self.refresh_undercut_map(case);
                            self.margin_rev = self.bump();
                            self.other_margins_rev = self.bump();
                            self.persist_margin(case, case_manager);
                        }
                        if ui.button(tr("Borrar Nodo", "Delete Node", "Excluir Nó")).clicked() && !self.margin_ctrl.control_points.is_empty() {
                            self.push_undo(case);
                            self.grabbed_node = None;
                            let target = self.hovered_node.or(self.selected_node);
                            self.margin_ctrl.remove_control_point(target);
                            self.selected_node = self.margin_ctrl.control_points.len().checked_sub(1);
                            self.hovered_node = None;
                            self.die_roi_cache = None;
                            self.refresh_audit(case, false);
                            self.refresh_undercut_map(case);
                            self.margin_rev = self.bump();
                            self.other_margins_rev = self.bump();
                            self.persist_margin(case, case_manager);
                        }
                    });
                    ui.horizontal_wrapped(|ui| {
                        if theme::danger_button(ui, tr("Limpiar", "Clear", "Limpar")).clicked() && !self.margin_ctrl.control_points.is_empty() {
                            self.push_undo(case);
                            self.margin_ctrl.clear();
                            self.selected_node = None;
                            self.hovered_node = None;
                            self.grabbed_node = None;
                            self.die_roi_cache = None;
                            self.refresh_audit(case, false);
                            self.refresh_undercut_map(case);
                            self.margin_rev = self.bump();
                            self.other_margins_rev = self.bump();
                            self.persist_margin(case, case_manager);
                        }
                        if ui.button(tr("Guardar Margen", "Save Margin", "Salvar Término")).clicked() {
                            self.refresh_audit(case, false);
                            self.persist_margin(case, case_manager);
                            action = MarginAction::StatusMessage(tr("Línea de margen guardada en disco.", "Margin line saved to disk.", "Linha de término salva no disco.").to_string());
                        }
                    });
                }
            },
        );

        // ==================================================================
        // VENTANA FLOTANTE IZQ 3 (Colapsable, 276.0 px): Eje de Inserción y Mapa de Socavados
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "margin",
            "m3_card_axis",
            tr("3. Eje de Inserción", "3. Insertion Axis", "3. Eixo de Inserção"),
            theme::DockSide::Left,
            2,
            true,
            |ui| {
                if active_is_pontic_card {
                    ui.add(
                        egui::Label::new(
                            RichText::new(tr(
                                "El póntico comparte el eje de inserción de los pilares del puente.",
                                "Bridge pontics share the insertion axis of the bridge abutments.",
                                "O pôntico compartilha o eixo de inserção dos pilares da ponte.",
                            ))
                            .size(10.0)
                            .color(theme::text_muted()),
                        )
                        .wrap(),
                    );
                } else {
                    let ax = Vec3::from_array(case.insertion_axis).normalize_or_zero();
                    let die_ref = self.die_reference_axis(case);
                    let tilt_vs_occ = ax.dot(die_ref).clamp(-1.0, 1.0).acos().to_degrees();

                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            RichText::new(format!(
                                "({:+.2}, {:+.2}, {:+.2}) • {:.1}°",
                                ax.x, ax.y, ax.z, tilt_vs_occ
                            ))
                            .strong()
                            .size(10.0)
                            .color(theme::accent_cyan()),
                        );
                    });

                    ui.checkbox(
                        &mut self.show_insertion_arrow,
                        tr("Mostrar Flecha 3D en visor", "Show 3D Arrow in viewport", "Mostrar Seta 3D no visor"),
                    );
                    if let Some((can_imp, mut imp_on)) = case
                        .get_active_unit()
                        .map(|u| (u.supports_implant_channel(), u.implant_config.enabled))
                    {
                        let imp_lbl_col = if imp_on {
                            theme::accent_cyan()
                        } else {
                            theme::text_primary()
                        };
                        if can_imp
                            && ui
                                .checkbox(
                                    &mut imp_on,
                                    RichText::new(tr("🔩 Corona sobre implante", "🔩 Crown on implant", "🔩 Coroa sobre implante"))
                                        .size(10.5)
                                        .color(imp_lbl_col),
                                )
                                .changed()
                        {
                            self.push_undo(case);
                            if let Some(u) = case.restorations.get_mut(&case.tooth_number) {
                                u.implant_config.enabled = imp_on;
                            }
                            self.chimney_rev = self.bump();
                            self.persist_margin(case, case_manager);
                        }
                    }

                    let mut man_on = self.manual_axis_mode;
                    if ui
                        .add(
                            egui::Button::new(
                                RichText::new(if man_on {
                                    tr(
                                        "🕹 Moviendo Punto de Inserción (Socavados en Vivo)",
                                        "🕹 Moving Insertion Point (Live Undercuts)",
                                        "🕹 Movendo Ponto de Inserção (Retenções ao Vivo)",
                                    )
                                } else {
                                    tr(
                                        "🕹 Mover Punto de Inserción Manualmente",
                                        "🕹 Move Insertion Point Manually",
                                        "🕹 Mover Ponto de Inserção Manualmente",
                                    )
                                })
                                .strong()
                                .size(10.2)
                                .color(if man_on && theme::is_light() {
                                    Color32::WHITE
                                } else {
                                    theme::text_primary()
                                }),
                            )
                            .fill(if man_on {
                                theme::accent_purple()
                            } else {
                                theme::bg_widget()
                            })
                            .min_size(egui::vec2(ui.available_width(), 25.0)),
                        )
                        .on_hover_text(tr(
                            "Arrastra la esfera dorada en la punta de la flecha 3D o usa el control circular inferior para inclinar el eje viendo los socavados en tiempo real.",
                            "Drag the gold sphere at the tip of the 3D arrow or use the circular tilt pad below while watching live undercuts.",
                            "Arraste a esfera dourada na ponta da seta 3D ou use o controle circular abaixo vendo as retenções ao vivo.",
                        ))
                        .clicked()
                    {
                        man_on = !man_on;
                        self.manual_axis_mode = man_on;
                        if man_on {
                            self.show_insertion_arrow = true;
                            self.show_undercut_map = true;
                            self.show_curvature = false;
                            self.refresh_undercut_map(case);
                        }
                        self.axis_arrow_rev = self.bump();
                    }

                    if self.manual_axis_mode {
                        Frame::NONE
                            .fill(theme::bg_deep())
                            .stroke(Stroke::new(1.0_f32, theme::accent_amber()))
                            .corner_radius(CornerRadius::same(6))
                            .inner_margin(Margin::symmetric(8, 6))
                            .show(ui, |ui| {
                                ui.label(
                                    RichText::new(tr(
                                        "Arrastra la esfera de la flecha 3D o este disco de inclinación:",
                                        "Drag the 3D arrow tip sphere or this tilt pad:",
                                        "Arraste a esfera da seta 3D ou este disco de inclinação:",
                                    ))
                                    .size(9.5)
                                    .color(theme::text_muted()),
                                );
                                ui.horizontal(|ui| {
                                    let pad_sz = 82.0_f32;
                                    let (pad_rect, pad_resp) = ui.allocate_exact_size(
                                        egui::vec2(pad_sz, pad_sz),
                                        Sense::click_and_drag(),
                                    );
                                    let pc = pad_rect.center();
                                    let pr = pad_sz * 0.44;
                                    let pp = ui.painter();
                                    pp.circle_filled(pc, pr, Color32::from_rgba_unmultiplied(0x16, 0x04, 0x20, 220));
                                    pp.circle_stroke(pc, pr, Stroke::new(1.2_f32, theme::accent_purple_bright()));
                                    pp.circle_stroke(pc, pr * 0.5, Stroke::new(0.8_f32, theme::border_plum()));
                                    pp.line_segment(
                                        [Pos2::new(pc.x - pr, pc.y), Pos2::new(pc.x + pr, pc.y)],
                                        Stroke::new(0.8_f32, theme::border_plum()),
                                    );
                                    pp.line_segment(
                                        [Pos2::new(pc.x, pc.y - pr), Pos2::new(pc.x, pc.y + pr)],
                                        Stroke::new(0.8_f32, theme::border_plum()),
                                    );

                                    // Base ortonormal centrada en la dirección real del muñón y alineada a la pantalla actual
                                    let pad_n = die_ref;
                                    let (cam_right, cam_up) = self.camera.right_and_up();
                                    let mut pad_u = cam_right - pad_n * cam_right.dot(pad_n);
                                    if pad_u.length_squared() < 1e-4 {
                                        let r_alt = cam_up - pad_n * cam_up.dot(pad_n);
                                        pad_u = if r_alt.length_squared() >= 1e-4 {
                                            r_alt
                                        } else {
                                            build_orthonormal_basis(pad_n).0
                                        };
                                    }
                                    pad_u = pad_u.normalize_or_zero();
                                    let mut pad_v = pad_n.cross(pad_u).normalize_or_zero();
                                    if pad_v.dot(cam_up) < 0.0 {
                                        pad_v = -pad_v;
                                    }

                                    let max_sin = 75.0_f32.to_radians().sin();
                                    let cur_ax = Vec3::from_array(case.insertion_axis).normalize_or_zero();
                                    let mut du = cur_ax.dot(pad_u) / max_sin;
                                    let mut dv = cur_ax.dot(pad_v) / max_sin;
                                    let dlen = du.hypot(dv);
                                    if dlen > 1.0 {
                                        du /= dlen;
                                        dv /= dlen;
                                    }
                                    let dot_pos = Pos2::new(pc.x + du * pr, pc.y - dv * pr);
                                    pp.circle_filled(dot_pos, 5.5, Color32::from_rgb(0xFA, 0xCC, 0x15));
                                    pp.circle_stroke(dot_pos, 5.5, Stroke::new(1.2_f32, Color32::WHITE));

                                    if pad_resp.drag_started() || pad_resp.clicked() {
                                        if !self.pad_drag_undo_pushed {
                                            self.push_undo(case);
                                            self.pad_drag_undo_pushed = true;
                                        }
                                    }
                                    if (pad_resp.dragged() || pad_resp.clicked())
                                        && pad_resp.interact_pointer_pos().is_some()
                                    {
                                        if let Some(ip) = pad_resp.interact_pointer_pos() {
                                            let mut nx = ((ip.x - pc.x) / pr).clamp(-1.0, 1.0);
                                            let mut ny = (-(ip.y - pc.y) / pr).clamp(-1.0, 1.0);
                                            let r_len = (nx * nx + ny * ny).sqrt();
                                            if r_len > 1.0 {
                                                nx /= r_len;
                                                ny /= r_len;
                                            }
                                            let sx = nx * max_sin;
                                            let sy = ny * max_sin;
                                            let sz = (1.0 - (sx * sx + sy * sy).min(0.99)).sqrt();
                                            let new_v = (pad_u * sx + pad_v * sy + pad_n * sz)
                                                .normalize_or_zero();
                                            self.apply_manual_insertion_axis(
                                                new_v,
                                                case,
                                                pad_resp.clicked(),
                                                case_manager,
                                            );
                                        }
                                    }
                                    if pad_resp.drag_stopped() {
                                        self.pad_drag_undo_pushed = false;
                                        self.persist_margin(case, case_manager);
                                    }

                                    ui.vertical(|ui| {
                                        ui.label(
                                            RichText::new(format!("Incl.: {:.1}°", tilt_vs_occ))
                                                .strong()
                                                .size(10.0)
                                                .color(theme::accent_cyan()),
                                        );
                                        if ui
                                            .small_button(tr(
                                                "↺ Eje del Muñón",
                                                "↺ Reset Axis",
                                                "↺ Eixo do Preparo",
                                            ))
                                            .clicked()
                                        {
                                            self.push_undo(case);
                                            self.apply_manual_insertion_axis(
                                                die_ref,
                                                case,
                                                true,
                                                case_manager,
                                            );
                                        }
                                    });
                                });
                            });
                    }

                    ui.horizontal_wrapped(|ui| {
                        if theme::accent_button(ui, tr("🎯 Auto Eje", "🎯 Auto Axis", "🎯 Auto Eixo"))
                            .on_hover_text(tr(
                                "Evalúa el hemisferio de salida y elige el eje que minimiza los socavados sobre la línea de margen",
                                "Evaluates the exit hemisphere and picks the unit vector minimizing undercuts above the margin",
                                "Avalia o hemisfério de saída e escolhe o vetor que minimiza as retenções acima do término",
                            ))
                            .clicked()
                        {
                            if let Some((tilt_deg, rem_ov)) =
                                self.auto_optimize_insertion_axis(case, case_manager)
                            {
                                action = MarginAction::StatusMessage(if rem_ov == 0 {
                                    format!(
                                        "{} ({:.1}°): 0 {}.",
                                        tr("Auto Eje aplicado", "Auto Axis applied", "Auto Eixo aplicado"),
                                        tilt_deg,
                                        tr("socavados sobre el margen", "undercuts above margin", "retenções sobre o término")
                                    )
                                } else {
                                    format!(
                                        "{} ({:.1}°): {} {}.",
                                        tr("Auto Eje aplicado", "Auto Axis applied", "Auto Eixo aplicado"),
                                        tilt_deg,
                                        rem_ov,
                                        tr("tramo(s) con bloqueo en Módulo 4", "segment(s) for Module 4 blockout", "trecho(s) com bloqueio no Módulo 4")
                                    )
                                });
                            }
                        }

                        if ui
                            .button(tr("👁 Fijar desde Vista", "👁 Set from View", "👁 Definir da Vista"))
                            .on_hover_text(tr(
                                "Asigna el eje exactamente a la dirección actual de la cámara mirando hacia el muñón",
                                "Sets the insertion axis directly from your current camera line of sight toward the die",
                                "Define o eixo exatamente na direção atual da câmera olhando para o preparo",
                            ))
                            .clicked()
                        {
                            self.set_axis_from_camera(case, case_manager);
                            action = MarginAction::StatusMessage(
                                tr(
                                    "Eje de inserción fijado desde la dirección actual de cámara.",
                                    "Insertion axis set from current camera view direction.",
                                    "Eixo de inserção definido a partir da vista atual da câmera.",
                                )
                                .to_string(),
                            );
                        }
                    });

                    if let Some(bridge_grp) = case.bridge_group_for_tooth(case.tooth_number) {
                        let grp_tag = bridge_grp
                            .iter()
                            .map(|f| format!("#{}", f))
                            .collect::<Vec<_>>()
                            .join("–");
                        if ui
                            .add_sized(
                                [ui.available_width(), 24.0],
                                egui::Button::new(
                                    RichText::new(tr(
                                        "🌉 Eje Común de Puente",
                                        "🌉 Common Bridge Axis",
                                        "🌉 Eixo Comum da Ponte",
                                    ))
                                    .strong()
                                    .size(10.5)
                                    .color(theme::accent_emerald()),
                                ),
                            )
                            .on_hover_text(format!(
                                "{}: {}",
                                tr(
                                    "Calcula y aplica un eje paralelo compartido para todos los pilares del puente",
                                    "Computes and applies a shared parallel axis across all abutments of bridge",
                                    "Calcula e aplica um eixo paralelo compartilhado para todos os pilares da ponte",
                                ),
                                grp_tag
                            ))
                            .clicked()
                        {
                            if let Some((_, n_ab, rem_ov)) =
                                self.compute_common_bridge_axis(case, case_manager)
                            {
                                action = MarginAction::StatusMessage(format!(
                                    "{} ({}, {} {}): {} {}.",
                                    tr("Eje común de puente aplicado", "Common bridge axis applied", "Eixo comum da ponte aplicado"),
                                    grp_tag,
                                    n_ab,
                                    tr("pilares", "abutments", "pilares"),
                                    rem_ov,
                                    tr("socavados residuales", "residual undercuts", "retenções residuais")
                                ));
                            } else {
                                action = MarginAction::StatusMessage(
                                    tr(
                                        "Traza primero el margen en al menos un pilar del puente.",
                                        "Trace the margin on at least one bridge abutment first.",
                                        "Trace primeiro o término em pelo menos um pilar da ponte.",
                                    )
                                    .to_string(),
                                );
                            }
                        }
                    }

                    ui.separator();
                    let mut uc_toggled = self.show_undercut_map;
                    if ui
                        .checkbox(
                            &mut uc_toggled,
                            RichText::new(tr(
                                "Mapa de Socavados en vivo",
                                "Live Undercut Map",
                                "Mapa de Retenções ao vivo",
                            ))
                            .strong()
                            .size(10.5),
                        )
                        .changed()
                    {
                        self.show_undercut_map = uc_toggled;
                        if self.show_undercut_map {
                            self.show_curvature = false;
                            self.refresh_undercut_map(case);
                        }
                    }

                    if self.show_undercut_map {
                        Frame::NONE
                            .fill(theme::bg_deep())
                            .stroke(Stroke::new(1.0_f32, theme::border_plum()))
                            .corner_radius(CornerRadius::same(5))
                            .inner_margin(Margin::symmetric(6, 4))
                            .show(ui, |ui| {
                                ui.horizontal_wrapped(|ui| {
                                    ui.label(RichText::new(tr("● Base: Libre", "● Base: Free", "● Base: Livre")).size(9.5).color(theme::text_muted()));
                                    ui.label(RichText::new(tr("● ≤0.2 mm", "● ≤0.2 mm", "● ≤0.2 mm")).strong().size(9.5).color(Color32::from_rgb(0xEA, 0xB3, 0x08)));
                                    ui.label(RichText::new(tr("● >0.2 mm", "● >0.2 mm", "● >0.2 mm")).strong().size(9.5).color(Color32::from_rgb(0xEF, 0x44, 0x44)));
                                });
                                let summary = if self.undercut_max_mm <= 0.005 {
                                    tr("✔ Sin retenciones detectadas", "✔ Zero retentive undercuts", "✔ Sem retenções detectadas").to_string()
                                } else {
                                    format!(
                                        "{}: {:.2} mm ({}: {})",
                                        tr("Máx", "Max", "Máx"),
                                        self.undercut_max_mm,
                                        tr("críticos", "critical", "críticos"),
                                        self.undercut_critical_verts
                                    )
                                };
                                let s_col = if self.undercut_critical_verts > 0 {
                                    Color32::from_rgb(0xEF, 0x44, 0x44)
                                } else if self.undercut_max_mm > 0.005 {
                                    theme::accent_amber()
                                } else {
                                    theme::accent_emerald()
                                };
                                ui.label(RichText::new(summary).size(9.6).strong().color(s_col));
                            });
                    }
                }
            },
        );

        // ==================================================================
        // ALERTA FLOTANTE CLÍNICA EN VIVO (ROJO si cruza; ÁMBAR informativo si hay socavado)
        // ==================================================================
        if !active_is_pontic_card
            && !self.margin_audit.valid_for_cement
            && !self.margin_ctrl.control_points.is_empty()
        {
            let is_blocking = self.margin_audit.blocks_design;
            let (bg_c, bd_c, fg_c) = if is_blocking {
                (
                    Color32::from_rgba_unmultiplied(0x46, 0x09, 0x15, 245),
                    Color32::from_rgb(0xFF, 0x3B, 0x47),
                    Color32::from_rgb(0xFF, 0xE5, 0xE8),
                )
            } else {
                (
                    Color32::from_rgba_unmultiplied(0x3D, 0x24, 0x05, 242),
                    Color32::from_rgb(0xF5, 0x9E, 0x0B),
                    Color32::from_rgb(0xFE, 0xF3, 0xC7),
                )
            };
            Area::new(egui::Id::new("m3_audit_alert"))
                .anchor(Align2::CENTER_BOTTOM, egui::vec2(0.0, -40.0))
                .order(Order::Foreground)
                .show(ctx, |ui| {
                    Frame::NONE
                        .fill(bg_c)
                        .stroke(Stroke::new(1.6_f32, bd_c))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::symmetric(12, 7))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(RichText::new(&self.margin_audit.message).strong().size(11.0).color(fg_c));
                                if is_blocking && self.margin_ctrl.control_points.len() >= 3 {
                                    if ui.button(tr("↻ Ordenar 360°", "↻ Sort 360°", "↻ Ordenar 360°")).clicked() {
                                        self.push_undo(case);
                                        self.margin_ctrl
                                            .order_points_angularly(Vec3::from_array(case.insertion_axis));
                                        self.refresh_audit(case, false);
                                        self.refresh_undercut_map(case);
                                        self.margin_rev = self.bump();
                                        self.other_margins_rev = self.bump();
                                        self.persist_margin(case, case_manager);
                                    }
                                } else if self.margin_audit.has_undercut_warning
                                    && self.margin_ctrl.control_points.len() >= 4
                                {
                                    if ui.button(tr("🎯 Auto-Alinear Eje", "🎯 Auto-Align Axis", "🎯 Auto-Alinhar Eixo")).clicked() {
                                        if let Some((tilt_deg, rem_ov)) =
                                            self.auto_optimize_insertion_axis(case, case_manager)
                                        {
                                            action = MarginAction::StatusMessage(if rem_ov == 0 {
                                                format!(
                                                    "{} ({:.1}°): 0 {}.",
                                                    tr("Eje alineado automáticamente", "Axis auto-aligned", "Eixo alinhado automaticamente"),
                                                    tilt_deg,
                                                    tr("socavados", "undercuts", "retenções")
                                                )
                                            } else {
                                                format!(
                                                    "{} ({:.1}°): {} {}.",
                                                    tr("Eje alineado", "Axis aligned", "Eixo alinhado"),
                                                    tilt_deg,
                                                    rem_ov,
                                                    tr("tramo(s) con bloqueo virtual", "segment(s) with virtual blockout", "trecho(s) com bloqueio virtual")
                                                )
                                            });
                                        }
                                    }
                                }
                            });
                        });
                });
        }

        // ==================================================================
        // VENTANA FLOTANTE SUP. DERECHA: Transparencias
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "margin",
            "m3_card_trans",
            tr("Transparencias 3D", "3D Visibility", "Transparências 3D"),
            theme::DockSide::Right,
            0,
            true,
            |ui| {
                ui.horizontal(|ui| {
                    ui.checkbox(&mut self.show_prep, tr("Modelo", "Model", "Modelo"));
                    ui.add(egui::Slider::new(&mut self.prep_opacity, 0.15..=1.0).show_value(false));
                    ui.label(RichText::new(format!("{:.0}%", self.prep_opacity * 100.0)).size(10.0).color(theme::text_muted()));
                });
                ui.horizontal(|ui| {
                    ui.checkbox(&mut self.show_ant, tr("Antagonista", "Antagonist", "Antagonista"));
                    ui.add(egui::Slider::new(&mut self.ant_opacity, 0.10..=1.0).show_value(false));
                    ui.label(RichText::new(format!("{:.0}%", self.ant_opacity * 100.0)).size(10.0).color(theme::text_muted()));
                });
                let has_any_rgb = self
                    .prep_mesh
                    .as_ref()
                    .map(|(m, _)| m.has_vertex_colors())
                    .unwrap_or(false)
                    || self
                        .ant_mesh
                        .as_ref()
                        .map(|(m, _)| m.has_vertex_colors())
                        .unwrap_or(false);
                if has_any_rgb {
                    ui.checkbox(
                        &mut self.show_scan_colors,
                        tr(
                            "🎨 Mostrar color real (PLY / OBJ)",
                            "🎨 Show true scan color (PLY / OBJ)",
                            "🎨 Mostrar cor real (PLY / OBJ)",
                        ),
                    );
                }
            },
        );

        // ==================================================================
        // VENTANA FLOTANTE DER 2 (276.0 px): Chimenea sobre Implante
        // ==================================================================
        if case
            .get_active_unit()
            .map(|u| u.is_implant_crown())
            .unwrap_or(false)
        {
            let mut save_imp = false;
            theme::show_cad_window(
                ctx,
                "margin",
                "m3_card_chimney",
                tr("Chimenea sobre Implante", "Implant Access Channel", "Chaminé sobre Implante"),
                theme::DockSide::Right,
                1,
                true,
                |ui| {
                    ui.checkbox(
                        &mut self.show_chimney_cylinder,
                        tr("Mostrar cilindro de chimenea", "Show access cylinder", "Mostrar cilindro da chaminé"),
                    );

                    if let Some(cur_diam) = case
                        .restorations
                        .get(&case.tooth_number)
                        .map(|u| u.implant_config.chimney_diameter_mm.clamp(1.60, 4.20))
                    {
                        let mut diam = cur_diam;
                        let mut diam_changed = false;
                        let mut diam_stopped = false;
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = 112.0;
                            ui.label(RichText::new(tr("Grosor (Ø):", "Width (Ø):", "Diâmetro (Ø):")).strong().size(10.2));
                            let sl = ui.add(
                                egui::Slider::new(&mut diam, 1.60..=4.20)
                                    .step_by(0.05)
                                    .show_value(false),
                            );
                            if sl.changed() {
                                diam_changed = true;
                            }
                            if sl.drag_stopped() || (!sl.dragged() && sl.changed()) {
                                diam_stopped = true;
                            }
                            ui.label(
                                RichText::new(format!("Ø {:.2} mm", diam))
                                    .strong()
                                    .size(10.5)
                                    .color(theme::accent_cyan()),
                            );
                        });
                        if diam_changed {
                            if let Some(u) = case.restorations.get_mut(&case.tooth_number) {
                                u.implant_config.chimney_diameter_mm = diam;
                            }
                            self.chimney_rev = self.bump();
                        }
                        if diam_stopped {
                            save_imp = true;
                        }

                        let mut clicked_preset: Option<f32> = None;
                        ui.horizontal_wrapped(|ui| {
                            for preset_d in [2.0_f32, 2.3, 2.6, 3.0] {
                                let is_cur = (diam - preset_d).abs() < 0.03;
                                let tc = if is_cur && theme::is_light() { Color32::WHITE } else { theme::text_primary() };
                                if ui
                                    .selectable_label(is_cur, RichText::new(format!("{:.1} mm", preset_d)).size(9.8).color(tc))
                                    .clicked()
                                {
                                    clicked_preset = Some(preset_d);
                                }
                            }
                        });
                        if let Some(preset_d) = clicked_preset {
                            self.push_undo(case);
                            if let Some(um) = case.restorations.get_mut(&case.tooth_number) {
                                um.implant_config.chimney_diameter_mm = preset_d;
                            }
                            self.chimney_rev = self.bump();
                            save_imp = true;
                        }
                    }

                    if let Some(u_ro) = case.restorations.get(&case.tooth_number) {
                        let ax = Vec3::from_array(case.insertion_axis).normalize_or_zero();
                        let (_, _, _, _, ch_dir, _) = self
                            .active_chimney_world_params(case)
                            .unwrap_or((Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, Vec3::Z, ax, 1.15));
                        let tilt_deg = ax.dot(ch_dir).clamp(-1.0, 1.0).acos().to_degrees();
                        let off_mm = Vec3::from_array(u_ro.implant_config.position_offset_mm).length();

                        let status_line = if tilt_deg < 0.3 {
                            format!(
                                "🧭 {} • Δ {:.2} mm",
                                tr("Alineada al eje de inserción", "Aligned with insertion axis", "Alinhada ao eixo de inserção"),
                                off_mm
                            )
                        } else {
                            format!(
                                "🧭 +{:.1}° {} • Δ {:.2} mm",
                                tilt_deg,
                                tr("respecto al eje", "from axis", "em relação ao eixo"),
                                off_mm
                            )
                        };
                        ui.label(RichText::new(status_line).size(9.6).color(theme::accent_emerald()));

                        if ui
                            .button(tr("⟲ Centrar en Eje de Inserción", "⟲ Center on Insertion Axis", "⟲ Centralizar no Eixo de Inserção"))
                            .clicked()
                        {
                            self.push_undo(case);
                            if let Some(um) = case.restorations.get_mut(&case.tooth_number) {
                                um.implant_config.position_offset_mm = [0.0, 0.0, 0.0];
                                um.implant_config.axis_tilt_uv = [0.0, 0.0];
                            }
                            self.chimney_rev = self.bump();
                            save_imp = true;
                        }
                    }

                    Frame::NONE
                        .fill(theme::bg_deep())
                        .stroke(Stroke::new(1.0_f32, theme::border_plum()))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::same(6))
                        .show(ui, |ui| {
                            ui.add(
                                egui::Label::new(
                                    RichText::new(tr(
                                        "• Arrastra la esfera superior para acomodar la chimenea sobre el implante.\n\
                                         • Shift + arrastrar esfera: ajustar inclinación (hasta 25°).\n\
                                         • La inclinación base sigue la dirección del eje de inserción.\n\
                                         • El acceso al tornillo aparecerá abierto al exportar.",
                                        "• Drag the top sphere to position the screw channel over the implant.\n\
                                         • Shift + drag sphere: adjust angulation (up to 25°).\n\
                                         • Base angulation follows the insertion axis direction.\n\
                                         • The screw access opening will be created cleanly on export.",
                                        "• Arraste a esfera superior para posicionar a chaminé sobre o implante.\n\
                                         • Shift + arrastar esfera: ajustar inclinação (até 25°).\n\
                                         • A inclinação base segue o eixo de inserção.\n\
                                         • O acesso ao parafuso aparecerá aberto na exportação.",
                                    ))
                                    .size(9.5)
                                    .color(theme::text_muted()),
                                )
                                .wrap(),
                            );
                        });
                },
            );
            if save_imp {
                self.persist_margin(case, case_manager);
            }
        }

        // ==================================================================
        // BOTÓN FLOTANTE INFERIOR DERECHO: Continuar a Diseño de Corona
        // ==================================================================
        let can_proceed = if active_is_pontic_card {
            true
        } else {
            self.margin_ctrl.control_points.len() >= 4 && !self.margin_audit.blocks_design
        };
        // Botones sutiles Undo / Redo en el centro inferior (se elevan si la alerta de margen está activa)
        let has_m3_alert = !active_is_pontic_card
            && self.margin_ctrl.control_points.len() >= 4
            && (self.margin_audit.blocks_design || self.margin_audit.has_undercut_warning);
        let m3_pill_y = if has_m3_alert { -82.0 } else { -34.0 };
        let (m3_undo, m3_redo) = theme::show_subtle_undo_redo_pill_offset(
            ctx,
            "m3_undo_redo_pill",
            !self.undo_stack.is_empty(),
            !self.redo_stack.is_empty(),
            self.undo_stack.len(),
            self.redo_stack.len(),
            m3_pill_y,
        );
        if m3_undo && self.undo(case, case_manager) {
            action = MarginAction::StatusMessage(
                tr("↺ Deshacer aplicado en Margen.", "↺ Undo applied in Margin.", "↺ Desfazer aplicado no Término.").to_string(),
            );
        } else if m3_redo && self.redo(case, case_manager) {
            action = MarginAction::StatusMessage(
                tr("↻ Rehacer aplicado en Margen.", "↻ Redo applied in Margin.", "↻ Refazer aplicado no Término.").to_string(),
            );
        }

        Area::new(egui::Id::new("m3_next_bar"))
            .anchor(Align2::RIGHT_BOTTOM, egui::vec2(-14.0, -34.0))
            .order(Order::Foreground)
            .show(ctx, |ui| {
                Frame::NONE
                    .fill(theme::floating_bar_fill())
                    .stroke(Stroke::new(
                        1.5_f32,
                        if can_proceed {
                            if active_is_pontic_card || self.margin_audit.valid_for_cement {
                                theme::accent_emerald()
                            } else {
                                Color32::from_rgb(0xF5, 0x9E, 0x0B)
                            }
                        } else {
                            Color32::from_rgb(0xFF, 0x45, 0x52)
                        },
                    ))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::same(6))
                    .show(ui, |ui| {
                        let btn_resp = ui
                            .add_enabled_ui(can_proceed, |ui| {
                                theme::primary_button(ui, tr("Generar y Diseñar Restauración  →", "Generate & Design Restoration  →", "Gerar e Desenhar Restauração  →"))
                            })
                            .inner;
                        if btn_resp.clicked() {
                            if active_is_pontic_card {
                                self.persist_margin(case, case_manager);
                                action = MarginAction::ProceedToDesign;
                            } else {
                                self.refresh_audit(case, false);
                                if self.margin_ctrl.control_points.len() < 4 {
                                    action = MarginAction::StatusMessage(
                                        tr(
                                            "Traza al menos 4 puntos de margen o usa '★ Auto-Detectar Margen' primero.",
                                            "Trace at least 4 margin points or click '★ Auto-Detect Margin' first.",
                                            "Trace ao menos 4 pontos de término ou use '★ Auto-Detectar Término' primeiro.",
                                        ).to_string(),
                                    );
                                } else if self.margin_audit.blocks_design {
                                    action = MarginAction::StatusMessage(self.margin_audit.message.clone());
                                } else {
                                    let axis_locked = case
                                        .get_active_unit()
                                        .map(|u| u.insertion_axis_set)
                                        .unwrap_or(false)
                                        || case.bridge_group_for_tooth(case.tooth_number).is_some();
                                    if self.margin_audit.has_undercut_warning && !axis_locked {
                                        let _ = self.auto_optimize_insertion_axis(case, case_manager);
                                    }
                                    self.persist_margin(case, case_manager);
                                    action = MarginAction::ProceedToDesign;
                                }
                            }
                        } else if !can_proceed && self.margin_ctrl.control_points.len() >= 4 {
                            ui.label(
                                RichText::new(tr("La curva está cruzada — pulsa 'Ordenar 360°'", "Curve is self-intersecting — click 'Sort 360°'", "A curva está cruzada — clique em 'Ordenar 360°'"))
                                    .size(10.0)
                                    .color(Color32::from_rgb(0xFF, 0x8A, 0x92)),
                            );
                        }
                    });
            });

        action
    }
}
