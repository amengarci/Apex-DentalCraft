//! Módulo 2 (UI + Visor 3D OpenGL): Preparación de Modelo, Limpieza Taubin,
//! Recorte 3D Múltiple con Plano Visible, Zócalo Sólido, Hollow Imprimible (1–3 mm) y Socavados.

use crate::core::case_manager::{CaseManager, DentalCase, MovableArchRole};
use crate::core::i18n::tr;
use crate::geometry::gizmo::{PlacementOverlay, TransformSubmode};
use crate::geometry::mesh::{build_orthonormal_basis, MeshCollider, TriMeshData};
use crate::geometry::mesh_ops::{
    build_clip_box_wireframe, build_clip_plane_visuals, clean_mesh, clip_by_box, clip_by_plane,
    compute_undercut_angles_deg, create_hollow_base_checked_with_progress,
    create_solid_base_with_progress,
};
use crate::geometry::occlusion::{
    apply_rigid_mat4_to_mesh, compute_arch_proximity_scalars, determine_closing_axis,
    evaluate_arch_occlusion_with_collider, optimize_arch_occlusion, OcclusionMetrics,
};
use crate::geometry::sculpt::{CrownSculptor, SculptMode, SculptStrokeCache};
use crate::render::camera::OrbitCamera;
use crate::render::gl_renderer::{
    hardware_accel_info, make_viewport_paint_callback, ColorMapKind, GlViewportRenderer,
    RenderLayerSpec,
};
use crate::theme::{self};
use egui::{Align2, Area, Color32, CornerRadius, Frame, Margin, Order, Pos2, RichText, Sense, Stroke};
use glam::{Mat4, Quat, Vec3, Vec4};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

struct BaseJobOutput {
    mesh: TriMeshData,
    hollow_ok: bool,
    status_msg: String,
    elapsed_secs: f32,
}

pub struct PendingBaseJob {
    pub arch_key: String,
    pub is_hollow: bool,
    pub progress: Arc<Mutex<(f32, String)>>,
    result: Arc<Mutex<Option<BaseJobOutput>>>,
    pub started_at: Instant,
}

pub enum ViewerAction {
    None,
    ProceedToMargin,
    ProceedToDesign,
    StatusMessage(String),
}

pub struct ViewerPanelState {
    pub camera: OrbitCamera,
    pub meshes: BTreeMap<String, (TriMeshData, u64)>,
    pub next_rev: u64,
    pub clip_vis_rev: u64,
    pub active_arch: String,

    pub remove_islands: bool,
    pub taubin_iters: usize,

    pub clip_plane_enabled: bool,
    pub clip_box_enabled: bool,
    pub clip_invert: bool,
    pub plane_offset: f32,
    pub plane_tilt_x: f32,
    pub plane_tilt_y: f32,
    pub box_min: Vec3,
    pub box_max: Vec3,

    pub base_height_mm: f32,
    pub base_down: bool,
    pub base_make_hollow: bool,
    pub hollow_wall_mm: f32,
    pub clipped_arches_session: BTreeSet<String>,
    pub clip_gizmo_hovered: Option<&'static str>,
    pub clip_gizmo_active: Option<&'static str>,
    pub clip_gizmo_drag_start_pos: Pos2,
    pub clip_gizmo_start_offset: f32,
    pub clip_gizmo_start_tilt_x: f32,
    pub clip_gizmo_start_tilt_y: f32,
    pub confirm_reset_model_open: bool,

    pub show_undercuts: bool,
    pub show_scan_colors: bool,
    pub wireframe: bool,
    pub visible: BTreeMap<String, bool>,
    pub opacity: BTreeMap<String, f32>,
    /// Colores personalizados de visualización por modelo (`mandible`, `maxilla`, `bite`) — ideal para contraste en Tema Claro.
    pub model_colors: BTreeMap<String, [f32; 3]>,
    pub model_colors_dirty: bool,
    pub color_popup_open: bool,
    pub color_popup_target: String,
    pub mesh_watertight: BTreeMap<String, bool>,
    /// Modelos recortados abiertos (sin zócalo sólido ni hollow) preservados para Módulos 3 y 4.
    pub trimmed_meshes: BTreeMap<String, TriMeshData>,
    /// `true` únicamente cuando el usuario modificó la geometría o alineación en el Módulo 2
    /// (recorte, zócalo/hollow, esculpido o oclusión); cambiar solo colores/opacidades no recarga el Módulo 4.
    pub geometry_dirty_for_design: bool,

    pub undo_stack: Vec<(Vec<(String, TriMeshData, Option<TriMeshData>)>, DentalCase)>,
    pub redo_stack: Vec<(Vec<(String, TriMeshData, Option<TriMeshData>)>, DentalCase)>,

    // Transformación Libre de Modelo (Aumentar, Quitar, Suavizar, Rellenar Cavidad)
    pub model_sculpt_enabled: bool,
    pub model_sculpt_mode: SculptMode,
    pub model_sculpt_radius_mm: f32,
    pub model_sculpt_strength_mm: f32,
    pub is_model_sculpting: bool,
    pub last_model_sculpt_pt: Option<Vec3>,
    pub last_model_sculpt_pressure: f32,
    pub model_sculpt_hover_3d: Option<Vec3>,
    pub model_sculpt_hover_normal: Vec3,
    pub model_sculpt_cursor_rev: u64,
    pub model_sculpt_cache: Option<(String, SculptStrokeCache)>,
    pub model_sculpt_dabs: Vec<(Vec3, SculptMode, f32, f32)>,
    pub tablet_state: crate::core::tablet::TabletFrameSnapshot,
    pub tablet_enabled: bool,
    pub tablet_pressure_strength: bool,
    pub tablet_pressure_radius: bool,
    pub tablet_settings_dirty: bool,

    // Ajuste y Optimización de Oclusión + Gizmo 3D de Arcada
    pub occlusion_gizmo_enabled: bool,
    pub occ_hovered_handle: Option<String>,
    pub occ_active_handle: Option<String>,
    pub occ_drag_start_pos: Pos2,
    pub occ_drag_origin_3d: Vec3,
    pub occ_drag_start_angle: f32,
    pub occ_drag_cam_right: Vec3,
    pub occ_drag_cam_up: Vec3,
    pub occ_drag_cam_fwd: Vec3,
    pub occ_drag_start_mesh: Option<TriMeshData>,
    pub occ_drag_pivot: Vec3,
    pub occ_drag_delta_mat: Mat4,
    pub occ_active_rot_deg: Option<f32>,
    pub occ_active_move_label: Option<String>,
    pub occ_metrics: OcclusionMetrics,
    pub occ_collider_cache: BTreeMap<String, (u64, MeshCollider)>,
    pub ext_sculpt_collider_cache: BTreeMap<String, (u64, MeshCollider)>,

    // Procesamiento asíncrono sin bloqueo para Zócalo Sólido y Modelo Hollow
    pub pending_base_job: Option<PendingBaseJob>,
}

impl Default for ViewerPanelState {
    fn default() -> Self {
        let mut visible = BTreeMap::new();
        let mut opacity = BTreeMap::new();
        let mut model_colors = BTreeMap::new();
        for (k, op, col) in [
            ("mandible", 1.0, [0.94, 0.89, 0.81]),
            ("maxilla", 1.0, [0.85, 0.80, 0.89]),
            ("bite", 1.0, [0.78, 0.49, 1.0]),
        ] {
            visible.insert(k.to_string(), true);
            opacity.insert(k.to_string(), op);
            model_colors.insert(k.to_string(), col);
        }
        Self {
            camera: OrbitCamera::default(),
            meshes: BTreeMap::new(),
            next_rev: 1,
            clip_vis_rev: 1,
            active_arch: "mandible".to_string(),
            remove_islands: true,
            taubin_iters: 6,
            clip_plane_enabled: false,
            clip_box_enabled: false,
            clip_invert: false,
            plane_offset: 0.0,
            plane_tilt_x: 0.0,
            plane_tilt_y: 0.0,
            box_min: Vec3::splat(-20.0),
            box_max: Vec3::splat(20.0),
            base_height_mm: 4.5,
            base_down: true,
            base_make_hollow: true,
            hollow_wall_mm: 2.0,
            clipped_arches_session: BTreeSet::new(),
            clip_gizmo_hovered: None,
            clip_gizmo_active: None,
            clip_gizmo_drag_start_pos: Pos2::ZERO,
            clip_gizmo_start_offset: 0.0,
            clip_gizmo_start_tilt_x: 0.0,
            clip_gizmo_start_tilt_y: 0.0,
            confirm_reset_model_open: false,
            show_undercuts: false,
            show_scan_colors: true,
            wireframe: false,
            visible,
            opacity,
            model_colors,
            model_colors_dirty: false,
            color_popup_open: false,
            color_popup_target: "mandible".to_string(),
            mesh_watertight: BTreeMap::new(),
            trimmed_meshes: BTreeMap::new(),
            geometry_dirty_for_design: false,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            model_sculpt_enabled: false,
            model_sculpt_mode: SculptMode::Remove,
            model_sculpt_radius_mm: 1.80,
            model_sculpt_strength_mm: 0.032,
            is_model_sculpting: false,
            last_model_sculpt_pt: None,
            last_model_sculpt_pressure: 0.0,
            model_sculpt_hover_3d: None,
            model_sculpt_hover_normal: Vec3::Z,
            model_sculpt_cursor_rev: 1,
            model_sculpt_cache: None,
            model_sculpt_dabs: Vec::new(),
            tablet_state: crate::core::tablet::TabletFrameSnapshot::default(),
            tablet_enabled: true,
            tablet_pressure_strength: true,
            tablet_pressure_radius: false,
            tablet_settings_dirty: false,
            occlusion_gizmo_enabled: false,
            occ_hovered_handle: None,
            occ_active_handle: None,
            occ_drag_start_pos: Pos2::ZERO,
            occ_drag_origin_3d: Vec3::ZERO,
            occ_drag_start_angle: 0.0,
            occ_drag_cam_right: Vec3::X,
            occ_drag_cam_up: Vec3::Y,
            occ_drag_cam_fwd: Vec3::NEG_Z,
            occ_drag_start_mesh: None,
            occ_drag_pivot: Vec3::ZERO,
            occ_drag_delta_mat: Mat4::IDENTITY,
            occ_active_rot_deg: None,
            occ_active_move_label: None,
            occ_metrics: OcclusionMetrics::default(),
            occ_collider_cache: BTreeMap::new(),
            ext_sculpt_collider_cache: BTreeMap::new(),
            pending_base_job: None,
        }
    }
}

impl ViewerPanelState {
    pub fn apply_settings(&mut self, settings: &crate::core::settings::AppSettings) {
        self.camera.rotate_sensitivity = settings.camera_rotate_sensitivity;
        self.camera.zoom_sensitivity = settings.camera_zoom_sensitivity;
        self.camera.invert_zoom = settings.camera_invert_zoom;
        self.camera.nav_preset = settings.camera_nav_preset;
        self.camera.tablet_pen_alt_nav = settings.tablet_pen_alt_navigation;
        self.tablet_enabled = settings.tablet_enabled;
        self.tablet_pressure_strength = settings.tablet_pressure_strength;
        self.tablet_pressure_radius = settings.tablet_pressure_radius;
        self.model_colors
            .insert("mandible".to_string(), settings.model_color_mandible);
        self.model_colors
            .insert("maxilla".to_string(), settings.model_color_maxilla);
        self.model_colors
            .insert("bite".to_string(), settings.model_color_bite);
    }

    pub fn color_for_arch(&self, key: &str) -> [f32; 3] {
        self.model_colors
            .get(key)
            .copied()
            .unwrap_or(match key {
                "maxilla" => [0.85, 0.80, 0.89],
                "bite" => [0.78, 0.49, 1.0],
                _ => [0.94, 0.89, 0.81],
            })
    }

    fn bump_rev(&mut self) -> u64 {
        self.next_rev += 1;
        self.next_rev
    }

    fn insert_mesh(&mut self, key: &str, mesh: TriMeshData) {
        let watertight = mesh.inspect_cam().watertight;
        self.mesh_watertight.insert(key.to_string(), watertight);
        let rev = self.bump_rev();
        self.meshes.insert(key.to_string(), (mesh, rev));
    }

    pub fn load_case(&mut self, case: &DentalCase, case_manager: &CaseManager) {
        self.meshes.clear();
        self.mesh_watertight.clear();
        self.trimmed_meshes.clear();
        self.occ_collider_cache.clear();
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.clipped_arches_session.clear();
        self.clip_gizmo_active = None;
        self.clip_gizmo_hovered = None;
        self.confirm_reset_model_open = false;
        self.clip_plane_enabled = false;
        self.clip_box_enabled = false;
        self.is_model_sculpting = false;
        self.last_model_sculpt_pt = None;
        self.model_sculpt_hover_3d = None;
        self.model_sculpt_cache = None;
        self.model_sculpt_dabs.clear();
        self.occ_active_handle = None;
        self.occ_hovered_handle = None;
        self.occ_drag_start_mesh = None;
        self.occ_active_rot_deg = None;
        self.occ_active_move_label = None;
        self.pending_base_job = None;
        self.geometry_dirty_for_design = false;

        let mut overall_min = Vec3::splat(f32::INFINITY);
        let mut overall_max = Vec3::splat(f32::NEG_INFINITY);
        let case_dir = case_manager.get_case_dir(&case.case_id);

        for scan_key in ["mandible", "maxilla", "bite"] {
            if let Some(path) = case_manager.get_active_scan_path(case, scan_key) {
                if let Ok(mut mesh) = TriMeshData::load_from_path(&path) {
                    if scan_key == case.prep_arch {
                        mesh.custom_scalars = compute_undercut_angles_deg(
                            &mesh,
                            Vec3::from_array(case.insertion_axis),
                        );
                    }
                    let (mn, mx) = mesh.bounds();
                    overall_min = overall_min.min(mn);
                    overall_max = overall_max.max(mx);
                    let loaded_trimmed = case
                        .scans_trimmed
                        .get(scan_key)
                        .and_then(|o| o.as_ref())
                        .map(|rel| case_dir.join(rel))
                        .filter(|p| p.exists())
                        .or_else(|| {
                            ["ply", "stl", "obj"]
                                .iter()
                                .map(|ext| case_dir.join(format!("working/{}_trimmed.{}", scan_key, ext)))
                                .find(|p| p.exists())
                        })
                        .and_then(|p| TriMeshData::load_from_path(&p).ok());
                    self.insert_mesh(scan_key, mesh.clone());
                    if let Some(tm) = loaded_trimmed {
                        self.trimmed_meshes.insert(scan_key.to_string(), tm);
                    } else if !self.mesh_watertight.get(scan_key).copied().unwrap_or(false) {
                        self.trimmed_meshes.insert(scan_key.to_string(), mesh);
                    }
                }
            }
        }

        if self.meshes.contains_key(&case.prep_arch) {
            self.active_arch = case.prep_arch.clone();
        } else if let Some(first) = self.meshes.keys().next().cloned() {
            self.active_arch = first;
        }
        self.base_down = self.active_arch != "maxilla";

        if overall_min.x.is_finite() {
            self.camera.frame_bounds(overall_min, overall_max);
            self.reset_clip_bounds();
        }
        self.refresh_occlusion_analysis(case);
    }

    fn ensure_cached_collider(&mut self, key: &str) {
        let Some((mesh, rev)) = self.meshes.get(key) else {
            return;
        };
        let needs_rebuild = self
            .occ_collider_cache
            .get(key)
            .map(|(cached_rev, _)| *cached_rev != *rev)
            .unwrap_or(true);
        if needs_rebuild {
            if let Some(col) = MeshCollider::from_mesh(mesh) {
                self.occ_collider_cache.insert(key.to_string(), (*rev, col));
            }
        }
        let needs_ext = self
            .ext_sculpt_collider_cache
            .get(key)
            .map(|(cached_rev, _)| *cached_rev != *rev)
            .unwrap_or(true);
        if needs_ext {
            if let Some(ecol) = CrownSculptor::build_exterior_collider(mesh) {
                self.ext_sculpt_collider_cache
                    .insert(key.to_string(), (*rev, ecol));
            }
        }
    }

    fn pick_exterior_sculpt_hit(
        &self,
        key: &str,
        ro: Vec3,
        rd: Vec3,
        brush_radius: f32,
        anchor_hint: Option<Vec3>,
    ) -> Option<(Vec3, Vec3)> {
        let ext_col = self
            .ext_sculpt_collider_cache
            .get(key)
            .or_else(|| self.occ_collider_cache.get(key))
            .map(|(_, c)| c)?;
        let fb_col = self.occ_collider_cache.get(key).map(|(_, c)| c);
        CrownSculptor::pick_exterior_brush_hit(ext_col, fb_col, ro, rd, brush_radius, anchor_hint)
    }

    fn apply_model_sculpt_segment_dabs(
        &mut self,
        arch_key: &str,
        prev_pt: Option<Vec3>,
        hit_pt: Vec3,
        min_spacing: f32,
        rad: f32,
        dab_s: f32,
    ) {
        let mode = self.model_sculpt_mode;
        let steps = prev_pt
            .map(|lp| ((lp.distance(hit_pt) / min_spacing.max(0.02)).floor() as usize).clamp(1, 6))
            .unwrap_or(1);
        let mut pts = Vec::with_capacity(steps);
        for s_idx in 1..=steps {
            let t = s_idx as f32 / steps as f32;
            let pt = if s_idx < steps {
                let raw = prev_pt.unwrap_or(hit_pt).lerp(hit_pt, t);
                self.ext_sculpt_collider_cache
                    .get(arch_key)
                    .or_else(|| self.occ_collider_cache.get(arch_key))
                    .map(|(_, c)| c.project_point(raw))
                    .unwrap_or(raw)
            } else {
                hit_pt
            };
            pts.push(pt);
        }
        let rev_new = self.bump_rev();
        if let (Some((_, ref scache)), Some((mesh, rev))) = (
            self.model_sculpt_cache.as_ref(),
            self.meshes.get_mut(arch_key),
        ) {
            for &pt in &pts {
                CrownSculptor::apply_brush_stroke_cached(
                    mesh, pt, mode, rad, dab_s, 0.0, scache,
                );
            }
            *rev = rev_new;
        }
        for pt in pts {
            self.model_sculpt_dabs.push((pt, mode, rad, dab_s));
        }
    }

    pub fn refresh_occlusion_analysis(&mut self, case: &DentalCase) {
        let (mov_key, fix_key) = case.occlusion_config.movable_and_fixed_keys(&case.prep_arch);
        if !self.meshes.contains_key(mov_key) || !self.meshes.contains_key(fix_key) {
            self.occ_metrics = OcclusionMetrics::default();
            return;
        }

        self.ensure_cached_collider(fix_key);
        let prox_on = case.occlusion_config.proximity_map_enabled;
        if prox_on {
            self.ensure_cached_collider(mov_key);
        }

        let (close_dir, metrics, mov_scalars) = {
            let mov_mesh = &self.meshes[mov_key].0;
            let fix_mesh = &self.meshes[fix_key].0;
            let close_dir = determine_closing_axis(mov_mesh, fix_mesh, mov_key);
            if let Some((_, fix_col)) = self.occ_collider_cache.get(fix_key) {
                let (m, s) = evaluate_arch_occlusion_with_collider(
                    mov_mesh,
                    fix_col,
                    close_dir,
                    case.occlusion_config.target_clearance_mm,
                    prox_on,
                );
                (close_dir, m, s)
            } else {
                return;
            }
        };
        self.occ_metrics = metrics;

        if prox_on {
            let fix_scalars = {
                let fix_mesh = &self.meshes[fix_key].0;
                self.occ_collider_cache
                    .get(mov_key)
                    .map(|(_, mov_col)| compute_arch_proximity_scalars(fix_mesh, mov_col, -close_dir))
                    .unwrap_or_default()
            };
            if !mov_scalars.is_empty() {
                let r = self.bump_rev();
                if let Some((m, rev)) = self.meshes.get_mut(mov_key) {
                    m.occlusal_clearance_mm = mov_scalars;
                    *rev = r;
                }
            }
            if !fix_scalars.is_empty() {
                let r = self.bump_rev();
                if let Some((m, rev)) = self.meshes.get_mut(fix_key) {
                    m.occlusal_clearance_mm = fix_scalars;
                    *rev = r;
                }
            }
        }
    }

    fn push_undo_arches(&mut self, keys: &[&str], case: &DentalCase) {
        let mut saved = Vec::new();
        for &k in keys {
            if let Some((m, _)) = self.meshes.get(k) {
                let tm = self.trimmed_meshes.get(k).cloned();
                saved.push((k.to_string(), m.clone(), tm));
            }
        }
        if !saved.is_empty() {
            self.undo_stack.push((saved, case.clone()));
            if self.undo_stack.len() > 25 {
                self.undo_stack.remove(0);
            }
            self.redo_stack.clear();
        }
    }

    pub fn apply_movable_arch_delta(
        &mut self,
        delta: Mat4,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        push_undo_entry: bool,
    ) -> bool {
        let (mov_key, _) = case.occlusion_config.movable_and_fixed_keys(&case.prep_arch);
        if !self.meshes.contains_key(mov_key) {
            return false;
        }
        if push_undo_entry {
            self.push_undo_arches(&[mov_key], case);
        }
        let rev_new = self.bump_rev();
        if let Some((mesh, rev)) = self.meshes.get_mut(mov_key) {
            apply_rigid_mat4_to_mesh(mesh, delta);
            if mov_key == case.prep_arch {
                case.transform_working_arch_annotations(delta);
                mesh.custom_scalars = compute_undercut_angles_deg(
                    mesh,
                    Vec3::from_array(case.insertion_axis),
                );
            }
            *rev = rev_new;
        }
        if let Some(tm) = self.trimmed_meshes.get_mut(mov_key) {
            apply_rigid_mat4_to_mesh(tm, delta);
        }
        case.occlusion_config.append_arch_delta(mov_key, delta);
        self.save_working_mesh(mov_key, case, case_manager);
        if case
            .scans_trimmed
            .get(mov_key)
            .and_then(|o| o.as_ref())
            .is_some()
        {
            self.save_trimmed_mesh(mov_key, case, case_manager);
        }
        self.reset_clip_offset_only();
        self.refresh_occlusion_analysis(case);
        true
    }

    pub fn run_auto_optimize_occlusion(
        &mut self,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) -> Result<OcclusionMetrics, String> {
        let (mov_key, fix_key) = case.occlusion_config.movable_and_fixed_keys(&case.prep_arch);
        let Some(mov_mesh) = self.meshes.get(mov_key).map(|(m, _)| m) else {
            return Err("No hay arcada móvil cargada.".to_string());
        };
        let Some(fix_mesh) = self.meshes.get(fix_key).map(|(m, _)| m) else {
            return Err("Se requieren Maxilar Superior y Mandíbula Inferior para optimizar la oclusión.".to_string());
        };
        let target_cl = case.occlusion_config.target_clearance_mm.clamp(0.0, 0.50);
        let Some((delta_mat, _opt_metrics)) =
            optimize_arch_occlusion(mov_mesh, fix_mesh, mov_key, target_cl)
        else {
            return Err("No se encontraron contactos oclusales suficientes entre ambas arcadas.".to_string());
        };
        self.apply_movable_arch_delta(delta_mat, case, case_manager, true);
        Ok(self.occ_metrics)
    }

    pub fn reset_occlusion_to_original(
        &mut self,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) -> bool {
        if !case.occlusion_config.has_custom_transform() {
            return false;
        }
        self.push_undo_arches(&["maxilla", "mandible"], case);
        let id_cols = Mat4::IDENTITY.to_cols_array();
        let mut any = false;
        for key in ["maxilla", "mandible"] {
            let cur_mat = case.occlusion_config.arch_mat4(key);
            let changed = cur_mat
                .to_cols_array()
                .iter()
                .zip(id_cols.iter())
                .any(|(a, b)| (a - b).abs() > 1e-5);
            if changed {
                let inv = cur_mat.inverse();
                let rev_new = self.bump_rev();
                if let Some((mesh, rev)) = self.meshes.get_mut(key) {
                    apply_rigid_mat4_to_mesh(mesh, inv);
                    if key == case.prep_arch {
                        case.transform_working_arch_annotations(inv);
                        mesh.custom_scalars = compute_undercut_angles_deg(
                            mesh,
                            Vec3::from_array(case.insertion_axis),
                        );
                    }
                    *rev = rev_new;
                }
                if let Some(tm) = self.trimmed_meshes.get_mut(key) {
                    apply_rigid_mat4_to_mesh(tm, inv);
                }
                case.occlusion_config.set_arch_mat4(key, Mat4::IDENTITY);
                self.save_working_mesh(key, case, case_manager);
                if case
                    .scans_trimmed
                    .get(key)
                    .and_then(|o| o.as_ref())
                    .is_some()
                {
                    self.save_trimmed_mesh(key, case, case_manager);
                }
                any = true;
            }
        }
        if any {
            let _ = case_manager.save_case(case);
            self.reset_clip_offset_only();
            self.refresh_occlusion_analysis(case);
        }
        any
    }

    fn reset_clip_bounds(&mut self) {
        self.plane_offset = 0.0;
        self.plane_tilt_x = 0.0;
        self.plane_tilt_y = 0.0;
        if let Some((m, _)) = self.meshes.get(&self.active_arch) {
            let (mn, mx) = m.bounds();
            self.box_min = mn;
            self.box_max = mx;
        }
        self.clip_vis_rev = self.bump_rev();
    }

    fn reset_clip_offset_only(&mut self) {
        self.plane_offset = 0.0;
        if let Some((m, _)) = self.meshes.get(&self.active_arch) {
            let (mn, mx) = m.bounds();
            self.box_min = mn;
            self.box_max = mx;
        }
        self.clip_vis_rev = self.bump_rev();
    }

    fn switch_active_arch(&mut self, arch: &str) {
        self.active_arch = arch.to_string();
        self.base_down = self.active_arch != "maxilla";
        self.reset_clip_offset_only();
    }

    fn push_undo(&mut self, key: &str, case: &DentalCase) {
        self.push_undo_arches(&[key], case);
    }

    fn restore_history_entry(
        &mut self,
        prev_meshes: Vec<(String, TriMeshData, Option<TriMeshData>)>,
        prev_case: DentalCase,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) {
        let keys: Vec<String> = prev_meshes.iter().map(|(k, _, _)| k.clone()).collect();
        *case = prev_case;
        self.model_sculpt_cache = None;
        for (key, prev_mesh, prev_trimmed) in prev_meshes {
            self.insert_mesh(&key, prev_mesh);
            if let Some(tm) = prev_trimmed {
                self.trimmed_meshes.insert(key, tm);
            } else {
                self.trimmed_meshes.remove(&key);
            }
        }
        for key in &keys {
            self.save_working_mesh(key, case, case_manager);
            if case
                .scans_trimmed
                .get(key)
                .and_then(|o| o.as_ref())
                .is_some()
            {
                self.save_trimmed_mesh(key, case, case_manager);
            } else {
                for old_ext in ["stl", "ply", "obj"] {
                    let stale = case_manager
                        .get_case_dir(&case.case_id)
                        .join(format!("working/{}_trimmed.{}", key, old_ext));
                    if stale.exists() {
                        let _ = std::fs::remove_file(&stale);
                    }
                }
            }
        }
        let _ = case_manager.save_case(case);
        self.reset_clip_offset_only();
        self.refresh_occlusion_analysis(case);
    }

    pub fn undo(&mut self, case: &mut DentalCase, case_manager: &CaseManager) -> bool {
        let Some((prev_meshes, prev_case)) = self.undo_stack.pop() else {
            return false;
        };
        let mut cur_saved = Vec::new();
        for (k, _, _) in &prev_meshes {
            if let Some((m, _)) = self.meshes.get(k) {
                cur_saved.push((k.clone(), m.clone(), self.trimmed_meshes.get(k).cloned()));
            }
        }
        if !cur_saved.is_empty() {
            self.redo_stack.push((cur_saved, case.clone()));
            if self.redo_stack.len() > 25 {
                self.redo_stack.remove(0);
            }
        }
        self.restore_history_entry(prev_meshes, prev_case, case, case_manager);
        true
    }

    pub fn redo(&mut self, case: &mut DentalCase, case_manager: &CaseManager) -> bool {
        let Some((next_meshes, next_case)) = self.redo_stack.pop() else {
            return false;
        };
        let mut cur_saved = Vec::new();
        for (k, _, _) in &next_meshes {
            if let Some((m, _)) = self.meshes.get(k) {
                cur_saved.push((k.clone(), m.clone(), self.trimmed_meshes.get(k).cloned()));
            }
        }
        if !cur_saved.is_empty() {
            self.undo_stack.push((cur_saved, case.clone()));
            if self.undo_stack.len() > 25 {
                self.undo_stack.remove(0);
            }
        }
        self.restore_history_entry(next_meshes, next_case, case, case_manager);
        true
    }

    /// Aplica el recorte 3D (plano o caja) sobre la arcada activa, avanzando automáticamente
    /// hacia la arcada antagonista con el plano invertido si aún no ha sido recortada, y cerrando
    /// el plano automáticamente una vez que ambas arcadas (o la única existente) quedan recortadas.
    pub fn apply_active_clip(
        &mut self,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) -> Result<String, String> {
        let key = self.active_arch.clone();
        let Some((m, _)) = self.meshes.get(&key).cloned() else {
            return Err(tr(
                "No hay malla activa para recortar.",
                "No active mesh to trim.",
                "Nenhuma malha ativa para recortar.",
            )
            .to_string());
        };
        let (orig, norm, _) = self.active_plane_origin_and_normal();
        let mut clipped = if self.clip_plane_enabled {
            clip_by_plane(&m, orig, norm, self.clip_invert)
        } else {
            clip_by_box(&m, self.box_min, self.box_max, self.clip_invert)
        };
        if clipped.is_empty() {
            return Err(tr(
                "El recorte eliminó toda la malla; prueba invertir o centrar el plano.",
                "Trim removed the entire mesh; try inverting or centering the plane.",
                "O recorte removeu toda a malha; tente inverter ou centralizar o plano.",
            )
            .to_string());
        }
        self.push_undo(&key, case);
        if key == case.prep_arch {
            clipped.custom_scalars =
                compute_undercut_angles_deg(&clipped, Vec3::from_array(case.insertion_axis));
        }
        self.insert_mesh(&key, clipped.clone());
        self.trimmed_meshes.insert(key.clone(), clipped);
        self.model_sculpt_cache = None;
        self.occ_collider_cache.remove(&key);
        self.save_working_mesh(&key, case, case_manager);
        self.save_trimmed_mesh(&key, case, case_manager);
        self.clipped_arches_session.insert(key.clone());
        self.refresh_occlusion_analysis(case);

        let opposing = match key.as_str() {
            "mandible" => Some("maxilla"),
            "maxilla" => Some("mandible"),
            _ => None,
        };
        if let Some(other) = opposing {
            if self.meshes.contains_key(other) && !self.clipped_arches_session.contains(other) {
                self.switch_active_arch(other);
                self.clip_invert = !self.clip_invert;
                self.plane_tilt_x = 0.0;
                self.plane_tilt_y = 0.0;
                self.plane_offset = 0.0;
                self.clip_vis_rev = self.bump_rev();
                let next_lbl = if other == "maxilla" {
                    tr("Maxilar", "Maxilla", "Maxila")
                } else {
                    tr("Mandíbula", "Mandible", "Mandíbula")
                };
                return Ok(format!(
                    "✔ {} → {}: {}",
                    tr(
                        "Recorte aplicado y plano invertido automáticamente",
                        "Trim applied and plane auto-inverted",
                        "Recorte aplicado e plano invertido automaticamente",
                    ),
                    tr("ahora recortando", "now trimming", "agora recortando"),
                    next_lbl
                ));
            }
        }

        // Ambos modelos recortados (o solo había uno): cerrar plano de recorte automáticamente
        self.clip_plane_enabled = false;
        self.clip_box_enabled = false;
        self.clip_gizmo_active = None;
        self.clip_gizmo_hovered = None;
        self.clipped_arches_session.clear();
        self.reset_clip_offset_only();
        Ok(tr(
            "✔ Recorte aplicado y herramienta cerrada automáticamente. Listo para Zócalo / Ahuecado.",
            "✔ Trim applied and tool auto-closed. Ready for Solid / Hollow Base.",
            "✔ Recorte aplicado e ferramenta fechada automaticamente. Pronto para Base / Hollow.",
        )
        .to_string())
    }

    /// Reinicia el modelo activo (o ambos modelos) al escaneo original (`raw`), eliminando
    /// recortes, esculpidos, zócalos/hollow y alineación oclusal previa.
    pub fn reset_models_to_raw(
        &mut self,
        all_arches: bool,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) -> bool {
        let targets: Vec<String> = if all_arches {
            ["mandible", "maxilla", "bite"]
                .iter()
                .filter(|k| case.scans_raw.get(**k).and_then(|o| o.as_ref()).is_some())
                .map(|k| k.to_string())
                .collect()
        } else {
            vec![self.active_arch.clone()]
        };
        if targets.is_empty() {
            return false;
        }
        let target_refs: Vec<&str> = targets.iter().map(|s| s.as_str()).collect();
        self.push_undo_arches(&target_refs, case);

        let case_dir = case_manager.get_case_dir(&case.case_id);
        let mut any = false;
        for key in &targets {
            if let Some(raw_copy) = case_manager.reset_working_scan_to_raw(case, key) {
                case.scans_trimmed.insert(key.clone(), None);
                for old_ext in ["stl", "ply", "obj"] {
                    let stale = case_dir.join(format!("working/{}_trimmed.{}", key, old_ext));
                    if stale.exists() {
                        let _ = std::fs::remove_file(&stale);
                    }
                }
                if key == "maxilla" || key == "mandible" {
                    case.occlusion_config.set_arch_mat4(key, Mat4::IDENTITY);
                }
                if let Ok(mut m) = TriMeshData::load_from_path(&raw_copy) {
                    if key == &case.prep_arch {
                        m.custom_scalars = compute_undercut_angles_deg(
                            &m,
                            Vec3::from_array(case.insertion_axis),
                        );
                    }
                    self.insert_mesh(key, m.clone());
                    self.trimmed_meshes.insert(key.clone(), m);
                    self.occ_collider_cache.remove(key);
                    any = true;
                }
            }
        }
        if any {
            self.model_sculpt_cache = None;
            self.clip_plane_enabled = false;
            self.clip_box_enabled = false;
            self.clip_gizmo_active = None;
            self.clip_gizmo_hovered = None;
            self.clipped_arches_session.clear();
            self.occlusion_gizmo_enabled = false;
            self.model_sculpt_enabled = false;
            let _ = case_manager.save_case(case);
            self.reset_clip_bounds();
            self.refresh_occlusion_analysis(case);
        }
        any
    }

    fn save_working_mesh(&mut self, key: &str, case: &mut DentalCase, case_manager: &CaseManager) {
        self.geometry_dirty_for_design = true;
        if let Some((mesh, _)) = self.meshes.get(key) {
            let case_dir = case_manager.get_case_dir(&case.case_id);
            let use_ply = mesh.has_vertex_colors();
            let (work_rel, save_ok) = if use_ply {
                let rel = format!("working/{}_work.ply", key);
                let ok = mesh.save_ply_binary(&case_dir.join(&rel)).is_ok();
                let _ = std::fs::remove_file(case_dir.join(format!("working/{}_work.stl", key)));
                (rel, ok)
            } else {
                let rel = format!("working/{}_work.stl", key);
                let ok = mesh.save_stl_binary(&case_dir.join(&rel)).is_ok();
                let _ = std::fs::remove_file(case_dir.join(format!("working/{}_work.ply", key)));
                (rel, ok)
            };
            if save_ok {
                case.scans_working.insert(key.to_string(), Some(work_rel));
                let _ = case_manager.save_case(case);
            }
        }
    }

    fn save_trimmed_mesh(&self, key: &str, case: &mut DentalCase, case_manager: &CaseManager) {
        let case_dir = case_manager.get_case_dir(&case.case_id);
        if let Some(tm) = self.trimmed_meshes.get(key) {
            let use_ply = tm.has_vertex_colors();
            let (trim_rel, save_ok) = if use_ply {
                let rel = format!("working/{}_trimmed.ply", key);
                let ok = tm.save_ply_binary(&case_dir.join(&rel)).is_ok();
                let _ = std::fs::remove_file(case_dir.join(format!("working/{}_trimmed.stl", key)));
                (rel, ok)
            } else {
                let rel = format!("working/{}_trimmed.stl", key);
                let ok = tm.save_stl_binary(&case_dir.join(&rel)).is_ok();
                let _ = std::fs::remove_file(case_dir.join(format!("working/{}_trimmed.ply", key)));
                (rel, ok)
            };
            if save_ok {
                case.scans_trimmed.insert(key.to_string(), Some(trim_rel));
                let _ = case_manager.save_case(case);
            }
        }
    }

    /// Aplica un trazo de esculpido libre (`Add`, `Remove`, `Smooth`, `FillCavity`) sobre el modelo
    /// de la arcada indicada en el Módulo 2, sincronizando tanto el modelo activo (con zócalo/hollow
    /// si ya fue generado) como el modelo recortado abierto usado en Módulos 3 y 4.
    pub fn apply_model_sculpt_stroke(
        &mut self,
        arch_key: &str,
        center_3d: Vec3,
        mode: SculptMode,
        radius_mm: f32,
        strength_mm: f32,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        push_undo_entry: bool,
    ) -> bool {
        if !self.meshes.contains_key(arch_key) {
            return false;
        }
        if push_undo_entry {
            self.push_undo(arch_key, case);
        }
        let cache = {
            let mesh_ref = &self.meshes[arch_key].0;
            CrownSculptor::prepare_sculpt_cache(mesh_ref)
        };
        let rev_new = self.bump_rev();
        let is_wt = self.mesh_watertight.get(arch_key).copied().unwrap_or(false);
        if let Some((mesh, rev)) = self.meshes.get_mut(arch_key) {
            CrownSculptor::apply_brush_stroke_cached(
                mesh,
                center_3d,
                mode,
                radius_mm,
                strength_mm,
                0.0,
                &cache,
            );
            if arch_key == case.prep_arch {
                mesh.custom_scalars = compute_undercut_angles_deg(
                    mesh,
                    Vec3::from_array(case.insertion_axis),
                );
            }
            *rev = rev_new;
        }
        if !is_wt {
            if let Some((mesh, _)) = self.meshes.get(arch_key) {
                self.trimmed_meshes.insert(arch_key.to_string(), mesh.clone());
            }
        } else if let Some(tm) = self.trimmed_meshes.get_mut(arch_key) {
            let tm_cache = CrownSculptor::prepare_sculpt_cache(tm);
            CrownSculptor::apply_brush_stroke_cached(
                tm,
                center_3d,
                mode,
                radius_mm,
                strength_mm,
                0.0,
                &tm_cache,
            );
        }
        self.model_sculpt_cache = None;
        self.occ_collider_cache.remove(arch_key);
        self.save_working_mesh(arch_key, case, case_manager);
        if case
            .scans_trimmed
            .get(arch_key)
            .and_then(|o| o.as_ref())
            .is_some()
        {
            self.save_trimmed_mesh(arch_key, case, case_manager);
        }
        self.refresh_occlusion_analysis(case);
        true
    }

    fn active_plane_normal(&self) -> Vec3 {
        let rx = self.plane_tilt_x.to_radians();
        let ry = self.plane_tilt_y.to_radians();
        (glam::Mat3::from_rotation_y(ry) * glam::Mat3::from_rotation_x(rx) * Vec3::Z).normalize_or_zero()
    }

    fn active_plane_origin_and_normal(&self) -> (Vec3, Vec3, f32) {
        let n = self.active_plane_normal();
        let (center, half_diag) = self
            .meshes
            .get(&self.active_arch)
            .map(|(m, _)| {
                let (mn, mx) = m.bounds();
                (0.5 * (mn + mx), (0.5 * (mx - mn).length()).max(16.0))
            })
            .unwrap_or((Vec3::ZERO, 24.0));
        let orig = center + n * self.plane_offset;
        (orig, n, half_diag)
    }

    pub fn is_base_job_running(&self) -> bool {
        self.pending_base_job.is_some()
    }

    pub fn start_solid_base_async(&mut self, case: &DentalCase) -> bool {
        if self.pending_base_job.is_some() {
            return false;
        }
        let key = self.active_arch.clone();
        let Some((cur_mesh, _)) = self.meshes.get(&key).cloned() else {
            return false;
        };
        self.push_undo(&key, case);
        if !self.mesh_watertight.get(&key).copied().unwrap_or(false) {
            self.trimmed_meshes.insert(key.clone(), cur_mesh.clone());
        }
        let mesh_clone = self
            .trimmed_meshes
            .get(&key)
            .cloned()
            .unwrap_or(cur_mesh);
        let base_h = self.base_height_mm;
        let base_down = self.base_down;
        let progress = Arc::new(Mutex::new((0.05_f32, "Iniciando zócalo sólido...".to_string())));
        let result: Arc<Mutex<Option<BaseJobOutput>>> = Arc::new(Mutex::new(None));
        let prog_bg = Arc::clone(&progress);
        let res_bg = Arc::clone(&result);
        let started_at = Instant::now();

        std::thread::spawn(move || {
            let t0 = Instant::now();
            let rebased = create_solid_base_with_progress(
                &mesh_clone,
                base_h,
                base_down,
                |pct, stage| {
                    if let Ok(mut g) = prog_bg.lock() {
                        *g = (pct.clamp(0.0, 1.0), stage.to_string());
                    }
                },
            );
            let audit = rebased.inspect_cam();
            let elapsed = t0.elapsed().as_secs_f32();
            let msg = format!(
                "{} ({} | {} tris, {:.1} cm³, {:.2} s).",
                tr("Zócalo sólido generado", "Solid base generated", "Base sólida gerada"),
                if audit.watertight {
                    tr("Watertight ✔", "Watertight ✔", "Estanque ✔")
                } else {
                    tr("Revisar borde", "Check border", "Verificar borda")
                },
                audit.n_faces,
                audit.volume_mm3 / 1000.0,
                elapsed
            );
            if let Ok(mut g) = res_bg.lock() {
                *g = Some(BaseJobOutput {
                    mesh: rebased,
                    hollow_ok: false,
                    status_msg: msg,
                    elapsed_secs: elapsed,
                });
            }
        });

        self.pending_base_job = Some(PendingBaseJob {
            arch_key: key,
            is_hollow: false,
            progress,
            result,
            started_at,
        });
        true
    }

    pub fn start_hollow_base_async(&mut self, case: &DentalCase) -> bool {
        if self.pending_base_job.is_some() {
            return false;
        }
        let key = self.active_arch.clone();
        let Some((cur_mesh, _)) = self.meshes.get(&key).cloned() else {
            return false;
        };
        self.push_undo(&key, case);
        if !self.mesh_watertight.get(&key).copied().unwrap_or(false) {
            self.trimmed_meshes.insert(key.clone(), cur_mesh.clone());
        }
        let mesh_clone = self
            .trimmed_meshes
            .get(&key)
            .cloned()
            .unwrap_or(cur_mesh);
        let base_h = self.base_height_mm;
        let wall_mm = self.hollow_wall_mm;
        let base_down = self.base_down;
        let progress = Arc::new(Mutex::new((0.05_f32, "Iniciando modelo hollow...".to_string())));
        let result: Arc<Mutex<Option<BaseJobOutput>>> = Arc::new(Mutex::new(None));
        let prog_bg = Arc::clone(&progress);
        let res_bg = Arc::clone(&result);
        let started_at = Instant::now();

        std::thread::spawn(move || {
            let t0 = Instant::now();
            let (hollowed, ok, mut msg) = create_hollow_base_checked_with_progress(
                &mesh_clone,
                base_h,
                wall_mm,
                base_down,
                |pct, stage| {
                    if let Ok(mut g) = prog_bg.lock() {
                        *g = (pct.clamp(0.0, 1.0), stage.to_string());
                    }
                },
            );
            let elapsed = t0.elapsed().as_secs_f32();
            if ok {
                msg.push_str(&format!(" ({:.2} s) ", elapsed));
                msg.push_str(tr(
                    "Pulsa '👁 Ver Base / Ahuecado' para inspeccionar el interior.",
                    "Click '👁 View Base / Hollow' to inspect the interior.",
                    "Clique em '👁 Ver Base / Oco' para inspecionar o interior.",
                ));
            }
            if let Ok(mut g) = res_bg.lock() {
                *g = Some(BaseJobOutput {
                    mesh: hollowed,
                    hollow_ok: ok,
                    status_msg: msg,
                    elapsed_secs: elapsed,
                });
            }
        });

        self.pending_base_job = Some(PendingBaseJob {
            arch_key: key,
            is_hollow: true,
            progress,
            result,
            started_at,
        });
        true
    }

    pub fn poll_pending_base_job(
        &mut self,
        case: &mut DentalCase,
        case_manager: &CaseManager,
    ) -> Option<String> {
        let finished = self
            .pending_base_job
            .as_ref()
            .and_then(|job| job.result.lock().ok().and_then(|mut g| g.take()));
        let output = finished?;
        let job = self.pending_base_job.take()?;
        let mut mesh_out = output.mesh;
        if job.arch_key == case.prep_arch {
            mesh_out.custom_scalars = compute_undercut_angles_deg(
                &mesh_out,
                Vec3::from_array(case.insertion_axis),
            );
        }
        let _ = (output.hollow_ok, output.elapsed_secs);
        self.model_sculpt_cache = None;
        self.insert_mesh(&job.arch_key, mesh_out);
        // Guardar tanto el modelo con zócalo/hollow (`_work.stl`, visible en Módulo 2 y Exportación)
        // como el modelo recortado abierto (`_trimmed.stl`, visible en Módulos 3 y 4).
        self.save_trimmed_mesh(&job.arch_key, case, case_manager);
        self.save_working_mesh(&job.arch_key, case, case_manager);
        self.reset_clip_offset_only();
        self.refresh_occlusion_analysis(case);
        Some(output.status_msg)
    }

    pub fn ui(
        &mut self,
        ctx: &egui::Context,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        renderer: &Arc<Mutex<GlViewportRenderer>>,
    ) -> ViewerAction {
        let mut action = ViewerAction::None;

        if let Some(done_msg) = self.poll_pending_base_job(case, case_manager) {
            action = ViewerAction::StatusMessage(done_msg);
        } else if self.pending_base_job.is_some() {
            // Mantener la interfaz viva a ~30 FPS mientras la rueda gira sin bloquear Windows
            ctx.request_repaint_after(Duration::from_millis(33));
        }

        // ==================================================================
        // LIENZO 3D A PANTALLA COMPLETA (OpenGL 3.3 Glow)
        // ==================================================================
        egui::CentralPanel::default()
            .frame(Frame::NONE.fill(theme::bg_deep()))
            .show(ctx, |ui| {
                let rect = ui.available_rect_before_wrap();
                let resp = ui.allocate_rect(rect, Sense::click_and_drag());
                let ctrl_down = ui.input(|i| i.modifiers.ctrl || i.modifiers.command);

                self.camera.handle_navigation_input(
                    &resp,
                    ui,
                    rect,
                    !(self.model_sculpt_enabled && ctrl_down),
                );
                if self.model_sculpt_enabled && ctrl_down && resp.hovered() {
                    let scroll_y = ui.input(|i| i.smooth_scroll_delta.y);
                    if scroll_y.abs() > 0.01 {
                        self.model_sculpt_radius_mm =
                            (self.model_sculpt_radius_mm + scroll_y * 0.008).clamp(0.30, 5.00);
                        self.model_sculpt_cursor_rev = self.bump_rev();
                    }
                }

                // Gizmo 3D de Ajuste de Oclusión sobre la arcada móvil seleccionada
                let (mov_key_view, fix_key_view) =
                    case.occlusion_config.movable_and_fixed_keys(&case.prep_arch);
                let mov_visible_view = self.visible.get(mov_key_view).copied().unwrap_or(true);
                let gizmo_active = self.occlusion_gizmo_enabled
                    && mov_visible_view
                    && self.meshes.contains_key(mov_key_view);
                let occ_overlay = if gizmo_active {
                    let anchor_pt = if self.occ_active_handle.is_some() {
                        self.occ_drag_pivot
                    } else {
                        self.meshes
                            .get(mov_key_view)
                            .map(|(m, _)| m.center())
                            .unwrap_or(Vec3::ZERO)
                    };
                    PlacementOverlay::from_anchor_3d(
                        anchor_pt,
                        56.0,
                        &self.camera,
                        rect,
                        TransformSubmode::ArchMoveRotate,
                    )
                } else {
                    None
                };

                self.occ_hovered_handle = if gizmo_active && self.occ_active_handle.is_none() {
                    ui.input(|i| i.pointer.hover_pos()).and_then(|hp| {
                        occ_overlay
                            .as_ref()
                            .and_then(|ov| ov.hit_test(hp))
                            .map(|c| c.id.to_string())
                    })
                } else {
                    None
                };

                let stylus_nav = self.camera.is_stylus_nav_override(ui);
                if gizmo_active {
                    let shift_down = ui.input(|i| i.modifiers.shift);
                    if ui.input(|i| i.pointer.primary_pressed()) && !stylus_nav && resp.hovered() {
                        if let Some(p_pos) = ui.input(|i| i.pointer.interact_pos()) {
                            let hit_handle = occ_overlay
                                .as_ref()
                                .and_then(|ov| ov.hit_test(p_pos))
                                .map(|c| c.id.to_string());
                            let direct_hit = if hit_handle.is_none() {
                                self.ensure_cached_collider(mov_key_view);
                                let (ro, rd) = self.camera.screen_ray(p_pos, rect);
                                self.occ_collider_cache
                                    .get(mov_key_view)
                                    .and_then(|(_, col)| col.cast_ray(ro, rd, 250.0).map(|(_, p)| p))
                            } else {
                                None
                            };

                            if let Some(hid) = hit_handle.or_else(|| direct_hit.map(|_| "body_direct".to_string())) {
                                if let Some((mov_m, _)) = self.meshes.get(mov_key_view).cloned() {
                                    let piv = mov_m.center();
                                    self.occ_active_handle = Some(hid);
                                    self.occ_drag_start_pos = p_pos;
                                    self.occ_drag_origin_3d = direct_hit.unwrap_or(piv);
                                    self.occ_drag_pivot = piv;
                                    self.occ_drag_start_mesh = Some(mov_m);
                                    self.occ_drag_delta_mat = Mat4::IDENTITY;
                                    self.occ_active_rot_deg = None;
                                    self.occ_active_move_label = None;
                                    let (cam_r, cam_u) = self.camera.right_and_up();
                                    self.occ_drag_cam_right = cam_r;
                                    self.occ_drag_cam_up = cam_u;
                                    self.occ_drag_cam_fwd = self.camera.forward();
                                    self.occ_drag_start_angle = occ_overlay
                                        .as_ref()
                                        .map(|ov| (p_pos.y - ov.center.y).atan2(p_pos.x - ov.center.x))
                                        .unwrap_or(0.0);
                                }
                            }
                        }
                    }

                    let primary_down = ui.input(|i| i.pointer.primary_down()) && !stylus_nav;
                    if primary_down && self.occ_active_handle.is_some() {
                        if let Some(curr_pos) = ui.input(|i| i.pointer.interact_pos()) {
                            let hid = self.occ_active_handle.clone().unwrap_or_default();
                            let d2 = curr_pos - self.occ_drag_start_pos;
                            let piv = self.occ_drag_pivot;
                            let mut d_move = Vec3::ZERO;
                            let mut q_rot = Quat::IDENTITY;

                            if (hid == "move_center" || hid == "body_direct") && shift_down {
                                let q_h = Quat::from_axis_angle(self.occ_drag_cam_up, d2.x * 0.0085);
                                let q_v = Quat::from_axis_angle(self.occ_drag_cam_right, d2.y * 0.0085);
                                q_rot = (q_h * q_v).normalize();
                                self.occ_active_rot_deg = Some(q_rot.to_axis_angle().1.to_degrees());
                                self.occ_active_move_label = None;
                            } else if hid == "move_right" || hid == "move_left" {
                                let raw_w = self.camera.screen_delta_to_world(
                                    self.occ_drag_origin_3d,
                                    self.occ_drag_start_pos,
                                    curr_pos,
                                    rect,
                                );
                                let signed_x = raw_w.dot(self.occ_drag_cam_right);
                                d_move = self.occ_drag_cam_right * signed_x;
                                let sym = if signed_x >= 0.0 { "▶" } else { "◀" };
                                self.occ_active_move_label = Some(format!("{} {:+.2} mm", sym, signed_x));
                                self.occ_active_rot_deg = None;
                            } else if hid == "move_up" || hid == "move_down" {
                                let raw_w = self.camera.screen_delta_to_world(
                                    self.occ_drag_origin_3d,
                                    self.occ_drag_start_pos,
                                    curr_pos,
                                    rect,
                                );
                                let signed_y = raw_w.dot(self.occ_drag_cam_up);
                                d_move = self.occ_drag_cam_up * signed_y;
                                let sym = if signed_y >= 0.0 { "▲" } else { "▼" };
                                self.occ_active_move_label = Some(format!("{} {:+.2} mm", sym, signed_y));
                                self.occ_active_rot_deg = None;
                            } else if hid == "move_center" || hid == "body_direct" {
                                d_move = self.camera.screen_delta_to_world(
                                    self.occ_drag_origin_3d,
                                    self.occ_drag_start_pos,
                                    curr_pos,
                                    rect,
                                );
                                self.occ_active_move_label = Some(format!("✥ {:.2} mm", d_move.length()));
                                self.occ_active_rot_deg = None;
                            } else if hid.starts_with("rot_") {
                                let c = occ_overlay
                                    .as_ref()
                                    .map(|ov| ov.center)
                                    .unwrap_or(self.occ_drag_start_pos);
                                let curr_ang = (curr_pos.y - c.y).atan2(curr_pos.x - c.x);
                                let raw_diff = curr_ang - self.occ_drag_start_angle;
                                let delta_ang = raw_diff.sin().atan2(raw_diff.cos());
                                q_rot = Quat::from_axis_angle(self.occ_drag_cam_fwd, delta_ang).normalize();
                                self.occ_active_rot_deg = Some(delta_ang.to_degrees());
                                self.occ_active_move_label = None;
                            }

                            let delta_mat = Mat4::from_translation(piv + d_move)
                                * Mat4::from_quat(q_rot)
                                * Mat4::from_translation(-piv);
                            self.occ_drag_delta_mat = delta_mat;

                            if let Some(base_m) = &self.occ_drag_start_mesh {
                                let mut preview = base_m.clone();
                                for p in &mut preview.positions {
                                    *p = delta_mat.transform_point3(*p);
                                }
                                let rev_new = self.bump_rev();
                                if let Some((slot_m, slot_rev)) = self.meshes.get_mut(mov_key_view) {
                                    slot_m.positions = preview.positions;
                                    *slot_rev = rev_new;
                                }
                            }
                        }
                    } else if !primary_down && self.occ_active_handle.is_some() {
                        let dmat = self.occ_drag_delta_mat;
                        let start_m_opt = self.occ_drag_start_mesh.take();
                        self.occ_active_handle = None;
                        self.occ_active_rot_deg = None;
                        self.occ_active_move_label = None;
                        self.occ_drag_delta_mat = Mat4::IDENTITY;

                        let moved = dmat
                            .to_cols_array()
                            .iter()
                            .zip(Mat4::IDENTITY.to_cols_array().iter())
                            .any(|(a, b)| (a - b).abs() > 1e-5);
                        if moved {
                            if let Some(start_m) = start_m_opt {
                                let prev_tm = self.trimmed_meshes.get(mov_key_view).cloned();
                                self.undo_stack.push((
                                    vec![(mov_key_view.to_string(), start_m, prev_tm)],
                                    case.clone(),
                                ));
                                if self.undo_stack.len() > 25 {
                                    self.undo_stack.remove(0);
                                }
                            }
                            let rev_new = self.bump_rev();
                            if let Some((slot_m, slot_rev)) = self.meshes.get_mut(mov_key_view) {
                                slot_m.compute_normals();
                                if mov_key_view == case.prep_arch {
                                    case.transform_working_arch_annotations(dmat);
                                    slot_m.custom_scalars = compute_undercut_angles_deg(
                                        slot_m,
                                        Vec3::from_array(case.insertion_axis),
                                    );
                                }
                                *slot_rev = rev_new;
                            }
                            if let Some(tm) = self.trimmed_meshes.get_mut(mov_key_view) {
                                apply_rigid_mat4_to_mesh(tm, dmat);
                            }
                            case.occlusion_config.append_arch_delta(mov_key_view, dmat);
                            self.save_working_mesh(mov_key_view, case, case_manager);
                            if case
                                .scans_trimmed
                                .get(mov_key_view)
                                .and_then(|o| o.as_ref())
                                .is_some()
                            {
                                self.save_trimmed_mesh(mov_key_view, case, case_manager);
                            }
                            self.reset_clip_offset_only();
                            self.refresh_occlusion_analysis(case);
                            action = ViewerAction::StatusMessage(
                                tr(
                                    "Posición oclusal actualizada y guardada en el caso.",
                                    "Occlusal alignment updated and saved to case.",
                                    "Alinhamento oclusal atualizado e salvo no caso.",
                                )
                                .to_string(),
                            );
                        }
                    }
                } else {
                    self.occ_active_handle = None;
                    self.occ_drag_start_mesh = None;
                    self.occ_active_rot_deg = None;
                    self.occ_active_move_label = None;
                }

                // Pincel 3D interactivo de Transformación Libre de Modelo (Aumentar / Quitar / Suavizar / Rellenar Cavidad)
                let sculpt_arch_key = self.active_arch.clone();
                let sculpt_active = self.model_sculpt_enabled
                    && !gizmo_active
                    && !self.is_base_job_running()
                    && self.visible.get(&sculpt_arch_key).copied().unwrap_or(true)
                    && self.meshes.contains_key(&sculpt_arch_key);

                if sculpt_active {
                    let sec_down_sc = ui.input(|i| i.pointer.secondary_down());
                    let primary_pressed = ui.input(|i| i.pointer.primary_pressed()) && !sec_down_sc && !stylus_nav;
                    let primary_down = ui.input(|i| i.pointer.primary_down()) && !sec_down_sc && !stylus_nav;

                    if !self.is_model_sculpting {
                        self.ensure_cached_collider(&sculpt_arch_key);
                    }

                    // Actualizar cursor 3D bajo el puntero (solo superficie exterior + snap cervical)
                    if resp.hovered() {
                        if let Some(hpos) = ui.input(|i| i.pointer.hover_pos()) {
                            let (ro, rd) = self.camera.screen_ray(hpos, rect);
                            let hit_pair = self.pick_exterior_sculpt_hit(
                                &sculpt_arch_key,
                                ro,
                                rd,
                                self.model_sculpt_radius_mm,
                                self.last_model_sculpt_pt,
                            );
                            let hit_opt = hit_pair.map(|(p, _)| p);
                            if let Some((_, hn)) = hit_pair {
                                self.model_sculpt_hover_normal = hn;
                            }
                            if hit_opt != self.model_sculpt_hover_3d {
                                self.model_sculpt_hover_3d = hit_opt;
                                self.model_sculpt_cursor_rev = self.bump_rev();
                            }
                        } else if self.model_sculpt_hover_3d.is_some() {
                            self.model_sculpt_hover_3d = None;
                        }
                    } else if !self.is_model_sculpting {
                        self.model_sculpt_hover_3d = None;
                    }

                    if primary_pressed && resp.hovered() {
                        if let Some(hit_pt) = self.model_sculpt_hover_3d {
                            self.push_undo(&sculpt_arch_key, case);
                            let needs_cache = self
                                .model_sculpt_cache
                                .as_ref()
                                .map(|(ck, _)| ck != &sculpt_arch_key)
                                .unwrap_or(true);
                            if needs_cache {
                                if let Some((m, _)) = self.meshes.get(&sculpt_arch_key) {
                                    self.model_sculpt_cache = Some((
                                        sculpt_arch_key.clone(),
                                        CrownSculptor::prepare_sculpt_cache(m),
                                    ));
                                }
                            }
                            self.is_model_sculpting = true;
                            self.last_model_sculpt_pt = None;
                            self.last_model_sculpt_pressure = 0.0;
                            self.model_sculpt_dabs.clear();
                            let _ = hit_pt;
                        }
                    }

                    if primary_down && self.is_model_sculpting {
                        if self.tablet_enabled && !self.tablet_state.stroke_samples.is_empty() {
                            let samples = self.tablet_state.stroke_samples.clone();
                            for sample in samples {
                                if !rect.contains(sample.pos) {
                                    continue;
                                }
                                let (ro, rd) = self.camera.screen_ray(sample.pos, rect);
                                let (rad, str_mm) = crate::core::tablet::modulate_brush_params(
                                    self.model_sculpt_radius_mm,
                                    self.model_sculpt_strength_mm,
                                    true,
                                    sample.pressure,
                                    self.tablet_pressure_strength,
                                    self.tablet_pressure_radius,
                                );
                                if let Some((hit_pt, hit_n)) = self.pick_exterior_sculpt_hit(
                                    &sculpt_arch_key,
                                    ro,
                                    rd,
                                    rad,
                                    self.last_model_sculpt_pt.or(self.model_sculpt_hover_3d),
                                ) {
                                    self.model_sculpt_hover_3d = Some(hit_pt);
                                    self.model_sculpt_hover_normal = hit_n;
                                    self.model_sculpt_cursor_rev = self.bump_rev();
                                    if str_mm <= 0.0005 {
                                        continue;
                                    }
                                    let min_spacing = if self.model_sculpt_mode == SculptMode::Smooth {
                                        (rad * 0.13).clamp(0.035, 0.22)
                                    } else {
                                        (rad * 0.17).clamp(0.04, 0.28)
                                    };
                                    let dist_ok = self
                                        .last_model_sculpt_pt
                                        .map(|lp| hit_pt.distance(lp) >= min_spacing)
                                        .unwrap_or(true);
                                    let press_bump =
                                        sample.pressure >= self.last_model_sculpt_pressure + 0.16;
                                    if dist_ok || press_bump {
                                        let dab_s = if dist_ok {
                                            str_mm
                                        } else {
                                            str_mm * (sample.pressure - self.last_model_sculpt_pressure).clamp(0.10, 0.65)
                                        };
                                        let prev_pt = self.last_model_sculpt_pt;
                                        self.last_model_sculpt_pt = Some(hit_pt);
                                        self.last_model_sculpt_pressure = sample.pressure;
                                        self.apply_model_sculpt_segment_dabs(
                                            &sculpt_arch_key,
                                            prev_pt,
                                            hit_pt,
                                            min_spacing,
                                            rad,
                                            dab_s,
                                        );
                                    }
                                }
                            }
                        } else if let Some(curr_pos) = ui.input(|i| i.pointer.interact_pos()) {
                            let (ro, rd) = self.camera.screen_ray(curr_pos, rect);
                            let pen_active = self.tablet_enabled && self.tablet_state.pen_active;
                            let eff_p = if pen_active {
                                self.tablet_state.effective_pressure
                            } else {
                                0.0
                            };
                            let (rad, str_mm) = crate::core::tablet::modulate_brush_params(
                                self.model_sculpt_radius_mm,
                                self.model_sculpt_strength_mm,
                                pen_active,
                                self.tablet_state.effective_pressure,
                                self.tablet_pressure_strength,
                                self.tablet_pressure_radius,
                            );
                            if let Some((hit_pt, hit_n)) = self.pick_exterior_sculpt_hit(
                                &sculpt_arch_key,
                                ro,
                                rd,
                                rad,
                                self.last_model_sculpt_pt.or(self.model_sculpt_hover_3d),
                            ) {
                                self.model_sculpt_hover_3d = Some(hit_pt);
                                self.model_sculpt_hover_normal = hit_n;
                                self.model_sculpt_cursor_rev = self.bump_rev();
                                if str_mm > 0.0005 {
                                    let min_spacing = if self.model_sculpt_mode == SculptMode::Smooth {
                                        (rad * 0.13).clamp(0.035, 0.22)
                                    } else {
                                        (rad * 0.17).clamp(0.04, 0.28)
                                    };
                                    let dist_ok = self
                                        .last_model_sculpt_pt
                                        .map(|lp| hit_pt.distance(lp) >= min_spacing)
                                        .unwrap_or(true);
                                    let press_bump =
                                        pen_active && eff_p >= self.last_model_sculpt_pressure + 0.16;
                                    if dist_ok || press_bump {
                                        let dab_s = if dist_ok {
                                            str_mm
                                        } else {
                                            str_mm * (eff_p - self.last_model_sculpt_pressure).clamp(0.10, 0.65)
                                        };
                                        let prev_pt = self.last_model_sculpt_pt;
                                        self.last_model_sculpt_pt = Some(hit_pt);
                                        if pen_active {
                                            self.last_model_sculpt_pressure = eff_p;
                                        }
                                        self.apply_model_sculpt_segment_dabs(
                                            &sculpt_arch_key,
                                            prev_pt,
                                            hit_pt,
                                            min_spacing,
                                            rad,
                                            dab_s,
                                        );
                                    }
                                }
                            }
                        }
                    } else if !primary_down && self.is_model_sculpting {
                        self.is_model_sculpting = false;
                        self.last_model_sculpt_pt = None;
                        self.last_model_sculpt_pressure = 0.0;
                        let is_wt = self
                            .mesh_watertight
                            .get(&sculpt_arch_key)
                            .copied()
                            .unwrap_or(false);
                        let rev_new = self.bump_rev();
                        if let Some((mesh, rev)) = self.meshes.get_mut(&sculpt_arch_key) {
                            if sculpt_arch_key == case.prep_arch {
                                mesh.custom_scalars = compute_undercut_angles_deg(
                                    mesh,
                                    Vec3::from_array(case.insertion_axis),
                                );
                            }
                            *rev = rev_new;
                        }
                        if !is_wt {
                            if let Some((mesh, _)) = self.meshes.get(&sculpt_arch_key) {
                                self.trimmed_meshes
                                    .insert(sculpt_arch_key.clone(), mesh.clone());
                            }
                        } else if !self.model_sculpt_dabs.is_empty() {
                            if let Some(tm) = self.trimmed_meshes.get_mut(&sculpt_arch_key) {
                                let tm_cache = CrownSculptor::prepare_sculpt_cache(tm);
                                for &(pt, md, r, s) in &self.model_sculpt_dabs {
                                    CrownSculptor::apply_brush_stroke_cached(
                                        tm, pt, md, r, s, 0.0, &tm_cache,
                                    );
                                }
                            }
                        }
                        self.model_sculpt_dabs.clear();
                        self.occ_collider_cache.remove(&sculpt_arch_key);
                        self.ext_sculpt_collider_cache.remove(&sculpt_arch_key);
                        self.save_working_mesh(&sculpt_arch_key, case, case_manager);
                        if case
                            .scans_trimmed
                            .get(&sculpt_arch_key)
                            .and_then(|o| o.as_ref())
                            .is_some()
                        {
                            self.save_trimmed_mesh(&sculpt_arch_key, case, case_manager);
                        }
                        self.refresh_occlusion_analysis(case);
                    }
                } else {
                    self.is_model_sculpting = false;
                    self.last_model_sculpt_pt = None;
                    self.model_sculpt_hover_3d = None;
                    self.model_sculpt_dabs.clear();
                }

                // Preparar capas para GPU
                let mut layers = Vec::new();
                let colors: [(&str, [f32; 3]); 3] = [
                    ("mandible", self.color_for_arch("mandible")),
                    ("maxilla", self.color_for_arch("maxilla")),
                    ("bite", self.color_for_arch("bite")),
                ];
                let both_jaws = self.meshes.contains_key(mov_key_view)
                    && self.meshes.contains_key(fix_key_view);
                let prox_active = case.occlusion_config.proximity_map_enabled && both_jaws;

                if let Ok(mut guard) = renderer.lock() {
                    for (k, tint) in colors {
                        if !self.visible.get(k).copied().unwrap_or(true) {
                            continue;
                        }
                        if let Some((mesh, rev)) = self.meshes.get(k) {
                            let is_prep = k == case.prep_arch;
                            let use_prox = prox_active
                                && matches!(k, "mandible" | "maxilla")
                                && !mesh.occlusal_clearance_mm.is_empty();
                            let use_undercut =
                                !use_prox && self.show_undercuts && is_prep && !mesh.custom_scalars.is_empty();
                            let use_rgb = !use_prox
                                && !use_undercut
                                && self.show_scan_colors
                                && mesh.has_vertex_colors();
                            let cmap = if use_prox {
                                ColorMapKind::OcclusalProximityScalar
                            } else if use_undercut {
                                ColorMapKind::UndercutRdYlGn
                            } else if use_rgb {
                                ColorMapKind::MeshVertexColor
                            } else {
                                ColorMapKind::Solid
                            };
                            let suffix = if use_prox {
                                "prox"
                            } else if use_undercut {
                                "uc"
                            } else if use_rgb {
                                "rgb"
                            } else {
                                "s"
                            };
                            let gpu_key = format!("v2_{}_{}", k, suffix);
                            guard.ensure_mesh_uploaded(&gpu_key, *rev, mesh, cmap);
                            let mut spec = RenderLayerSpec::solid(
                                gpu_key,
                                *rev,
                                tint,
                                self.opacity.get(k).copied().unwrap_or(1.0),
                            );
                            spec.wireframe = self.wireframe;
                            spec.use_vertex_color = use_undercut || use_rgb;
                            if use_prox {
                                spec.proximity_range_mm =
                                    case.occlusion_config.proximity_range_mm.clamp(0.20, 2.00);
                            }
                            spec.specular = 0.28;
                            spec.shininess = 22.0;
                            // Solo aplicar el plano de recorte GPU al arco seleccionado para recortar
                            spec.clip_affected = self.clip_plane_enabled && (k == self.active_arch);
                            layers.push(spec);
                        }
                    }

                    // Renderizar plano semitransparente visible con borde y flecha direccional en OpenGL
                    if self.clip_plane_enabled {
                        let (orig, n, half_diag) = self.active_plane_origin_and_normal();
                        let kept_n = if self.clip_invert { -n } else { n };
                        let (plane_fill, plane_border) =
                            build_clip_plane_visuals(orig, n, kept_n, half_diag * 1.15);

                        guard.ensure_mesh_uploaded(
                            "v2_clip_plane_fill",
                            self.clip_vis_rev,
                            &plane_fill,
                            ColorMapKind::Solid,
                        );
                        let mut sp_fill = RenderLayerSpec::solid(
                            "v2_clip_plane_fill",
                            self.clip_vis_rev,
                            [0.18, 0.86, 0.96],
                            0.26,
                        );
                        sp_fill.unlit = true;
                        sp_fill.clip_affected = false;
                        layers.push(sp_fill);

                        guard.ensure_mesh_uploaded(
                            "v2_clip_plane_border",
                            self.clip_vis_rev,
                            &plane_border,
                            ColorMapKind::Solid,
                        );
                        let mut sp_bd = RenderLayerSpec::solid(
                            "v2_clip_plane_border",
                            self.clip_vis_rev,
                            [0.20, 0.95, 0.68],
                            1.0,
                        );
                        sp_bd.unlit = true;
                        sp_bd.clip_affected = false;
                        layers.push(sp_bd);
                    } else if self.clip_box_enabled {
                        let box_mesh = build_clip_box_wireframe(self.box_min, self.box_max);
                        guard.ensure_mesh_uploaded(
                            "v2_clip_box",
                            self.clip_vis_rev,
                            &box_mesh,
                            ColorMapKind::Solid,
                        );
                        let mut sp_bx = RenderLayerSpec::solid(
                            "v2_clip_box",
                            self.clip_vis_rev,
                            [0.20, 0.95, 0.68],
                            1.0,
                        );
                        sp_bx.unlit = true;
                        sp_bx.clip_affected = false;
                        layers.push(sp_bx);
                    }

                    if sculpt_active {
                        if let Some(cp) = self.model_sculpt_hover_3d {
                            let disp_r = if self.tablet_enabled
                                && self.tablet_state.pen_active
                                && self.is_model_sculpting
                            {
                                crate::core::tablet::modulate_brush_params(
                                    self.model_sculpt_radius_mm,
                                    self.model_sculpt_strength_mm,
                                    true,
                                    self.tablet_state.effective_pressure,
                                    self.tablet_pressure_strength,
                                    self.tablet_pressure_radius,
                                )
                                .0
                            } else {
                                self.model_sculpt_radius_mm
                            };
                            let col = match self.model_sculpt_mode {
                                SculptMode::Add => [0.14, 0.82, 0.98],
                                SculptMode::Remove => [0.98, 0.30, 0.38],
                                SculptMode::Smooth => [0.22, 0.90, 0.56],
                                SculptMode::FillCavity => [0.96, 0.68, 0.18],
                            };
                            if !guard.is_mesh_current("v2_sculpt_cursor", self.model_sculpt_cursor_rev) {
                                let ext_col = self
                                    .ext_sculpt_collider_cache
                                    .get(&sculpt_arch_key)
                                    .or_else(|| self.occ_collider_cache.get(&sculpt_arch_key))
                                    .map(|(_, c)| c);
                                let smooth_hn = CrownSculptor::estimate_smooth_brush_normal(
                                    cp,
                                    self.model_sculpt_hover_normal,
                                    disp_r,
                                    ext_col,
                                    Some(self.camera.forward()),
                                );
                                let ring_mesh = CrownSculptor::build_projected_brush_ring(
                                    cp,
                                    smooth_hn,
                                    disp_r,
                                    ext_col,
                                );
                                guard.ensure_mesh_uploaded(
                                    "v2_sculpt_cursor",
                                    self.model_sculpt_cursor_rev,
                                    &ring_mesh,
                                    ColorMapKind::Solid,
                                );
                            }
                            let mut sp_sc = RenderLayerSpec::solid(
                                "v2_sculpt_cursor",
                                self.model_sculpt_cursor_rev,
                                col,
                                0.92,
                            );
                            sp_sc.unlit = true;
                            sp_sc.clip_affected = false;
                            layers.push(sp_sc);
                        }
                    }
                }

                // Vista previa del plano de recorte en tiempo real mediante GPU clip plane
                let gpu_clip = if self.clip_plane_enabled {
                    let (orig, n_raw, _) = self.active_plane_origin_and_normal();
                    let n = if self.clip_invert { -n_raw } else { n_raw };
                    Some(Vec4::new(n.x, n.y, n.z, -n.dot(orig)))
                } else {
                    None
                };

                ui.painter().add(make_viewport_paint_callback(
                    Arc::clone(renderer),
                    rect,
                    &self.camera,
                    layers,
                    gpu_clip,
                ));

                if let Some(ov) = occ_overlay.as_ref() {
                    ov.paint_with_readouts(
                        ui.painter(),
                        self.occ_hovered_handle.as_deref(),
                        self.occ_active_handle.as_deref(),
                        self.occ_active_rot_deg,
                        self.occ_active_move_label.as_deref(),
                    );
                }

                // ==================================================================
                // GIZMO 3D INTERACTIVO DEL PLANO DE RECORTE (Subir/Bajar + Girar X/Y + Medida mm)
                // ==================================================================
                let clip_gizmo_on = self.clip_plane_enabled
                    && !gizmo_active
                    && !sculpt_active
                    && self.meshes.contains_key(&self.active_arch);
                if clip_gizmo_on {
                    let (orig, n, half_diag) = self.active_plane_origin_and_normal();
                    let (tu, tv, _) = build_orthonormal_basis(n);
                    let arrow_len = (half_diag * 0.42).clamp(6.0, 18.0);
                    let rot_rad = (half_diag * 0.92).clamp(11.0, 34.0);
                    let p_up = orig + n * arrow_len;
                    let p_dn = orig - n * arrow_len;
                    let p_tx = orig + tv * rot_rad;
                    let p_ty = orig + tu * rot_rad;

                    let s_orig = self.camera.world_to_screen(orig, rect);
                    let s_up = self.camera.world_to_screen(p_up, rect);
                    let s_dn = self.camera.world_to_screen(p_dn, rect);
                    let s_tx = self.camera.world_to_screen(p_tx, rect);
                    let s_ty = self.camera.world_to_screen(p_ty, rect);

                    let sec_down_cg = ui.input(|i| i.pointer.secondary_down());
                    let pri_pressed_cg = ui.input(|i| i.pointer.primary_pressed()) && !sec_down_cg && !stylus_nav;
                    let pri_down_cg = ui.input(|i| i.pointer.primary_down()) && !sec_down_cg && !stylus_nav;
                    let hov_pos_cg = ui.input(|i| i.pointer.hover_pos());
                    let int_pos_cg = ui.input(|i| i.pointer.interact_pos());

                    if self.clip_gizmo_active.is_none() {
                        self.clip_gizmo_hovered = None;
                        if resp.hovered() {
                            if let Some(hp) = hov_pos_cg {
                                let hit_r = 16.0_f32;
                                let mut best: Option<(&'static str, f32)> = None;
                                for (tag, opt_p) in [
                                    ("move", s_up),
                                    ("move", s_dn),
                                    ("move", s_orig),
                                    ("tilt_x", s_tx),
                                    ("tilt_y", s_ty),
                                ] {
                                    if let Some(sp) = opt_p {
                                        let d = hp.distance(sp);
                                        if d <= hit_r && best.is_none_or(|(_, bd)| d < bd) {
                                            best = Some((tag, d));
                                        }
                                    }
                                }
                                self.clip_gizmo_hovered = best.map(|(t, _)| t);
                                if pri_pressed_cg {
                                    if let Some(hit_tag) = self.clip_gizmo_hovered {
                                        self.clip_gizmo_active = Some(hit_tag);
                                        self.clip_gizmo_drag_start_pos = int_pos_cg.unwrap_or(hp);
                                        self.clip_gizmo_start_offset = self.plane_offset;
                                        self.clip_gizmo_start_tilt_x = self.plane_tilt_x;
                                        self.clip_gizmo_start_tilt_y = self.plane_tilt_y;
                                    }
                                }
                            }
                        }
                    }

                    if let Some(act_tag) = self.clip_gizmo_active {
                        if pri_down_cg {
                            if let Some(cur_p) = int_pos_cg.or(hov_pos_cg) {
                                let d2d = cur_p - self.clip_gizmo_drag_start_pos;
                                match act_tag {
                                    "move" => {
                                        let (axis_2d, mm_per_px) =
                                            self.camera.screen_axis_dir_and_scale(orig, n, rect);
                                        let delta_mm = d2d.dot(axis_2d) * mm_per_px;
                                        self.plane_offset = (self.clip_gizmo_start_offset + delta_mm)
                                            .clamp(-half_diag, half_diag);
                                    }
                                    "tilt_x" => {
                                        self.plane_tilt_x = (self.clip_gizmo_start_tilt_x - d2d.y * 0.45)
                                            .clamp(-90.0, 90.0);
                                    }
                                    "tilt_y" => {
                                        self.plane_tilt_y = (self.clip_gizmo_start_tilt_y + d2d.x * 0.45)
                                            .clamp(-90.0, 90.0);
                                    }
                                    _ => {}
                                }
                                self.clip_vis_rev = self.bump_rev();
                            }
                        } else {
                            self.clip_gizmo_active = None;
                        }
                    }

                    if self.clip_gizmo_hovered.is_some() || self.clip_gizmo_active.is_some() {
                        ctx.set_cursor_icon(if self.clip_gizmo_active.is_some() {
                            egui::CursorIcon::Grabbing
                        } else {
                            egui::CursorIcon::Grab
                        });
                    }

                    // Dibujar ejes, flechas de subida/bajada, nodos de giro X/Y y etiqueta de medida en mm
                    let pnt = ui.painter();
                    let move_hi = self.clip_gizmo_active == Some("move")
                        || self.clip_gizmo_hovered == Some("move");
                    let tx_hi = self.clip_gizmo_active == Some("tilt_x")
                        || self.clip_gizmo_hovered == Some("tilt_x");
                    let ty_hi = self.clip_gizmo_active == Some("tilt_y")
                        || self.clip_gizmo_hovered == Some("tilt_y");

                    let move_col = if move_hi {
                        Color32::from_rgb(0x34, 0xD3, 0x99)
                    } else {
                        Color32::from_rgb(0x22, 0xD3, 0xEE)
                    };
                    if let (Some(a), Some(b)) = (s_dn, s_up) {
                        pnt.line_segment([a, b], Stroke::new(if move_hi { 3.6_f32 } else { 2.6_f32 }, move_col));
                        let dir = (b - a).normalized();
                        let perp = egui::vec2(-dir.y, dir.x);
                        for &(tip, sgn) in &[(b, -1.0_f32), (a, 1.0_f32)] {
                            let base_p = tip + dir * (sgn * 11.0);
                            pnt.add(egui::Shape::convex_polygon(
                                vec![tip, base_p + perp * 6.0, base_p - perp * 6.0],
                                move_col,
                                Stroke::new(1.0_f32, Color32::WHITE),
                            ));
                        }
                    }
                    if let Some(c0) = s_orig {
                        pnt.circle_filled(c0, if move_hi { 7.5 } else { 6.0 }, move_col);
                        pnt.circle_stroke(c0, if move_hi { 7.5 } else { 6.0 }, Stroke::new(1.4_f32, Color32::WHITE));
                    }
                    if let (Some(c0), Some(ptx)) = (s_orig, s_tx) {
                        let col = if tx_hi {
                            Color32::from_rgb(0xFB, 0xBF, 0x24)
                        } else {
                            Color32::from_rgb(0xF5, 0x9E, 0x0B)
                        };
                        pnt.line_segment([c0, ptx], Stroke::new(1.5_f32, col.gamma_multiply(0.75)));
                        pnt.circle_filled(ptx, if tx_hi { 9.5 } else { 7.5 }, col);
                        pnt.circle_stroke(ptx, if tx_hi { 9.5 } else { 7.5 }, Stroke::new(1.4_f32, Color32::WHITE));
                        pnt.text(
                            ptx,
                            Align2::CENTER_CENTER,
                            "↻",
                            egui::FontId::proportional(11.0),
                            Color32::from_rgb(0x18, 0x08, 0x22),
                        );
                    }
                    if let (Some(c0), Some(pty)) = (s_orig, s_ty) {
                        let col = if ty_hi {
                            Color32::from_rgb(0xE8, 0x79, 0xF9)
                        } else {
                            Color32::from_rgb(0xC0, 0x84, 0xFC)
                        };
                        pnt.line_segment([c0, pty], Stroke::new(1.5_f32, col.gamma_multiply(0.75)));
                        pnt.circle_filled(pty, if ty_hi { 9.5 } else { 7.5 }, col);
                        pnt.circle_stroke(pty, if ty_hi { 9.5 } else { 7.5 }, Stroke::new(1.4_f32, Color32::WHITE));
                        pnt.text(
                            pty,
                            Align2::CENTER_CENTER,
                            "↺",
                            egui::FontId::proportional(11.0),
                            Color32::from_rgb(0x18, 0x08, 0x22),
                        );
                    }

                    // Etiqueta numérica en vivo: cuánto sube/baja (mm) y altura conservada del modelo (Superior/Inferior)
                    if let Some(anchor2d) = s_up.or(s_orig) {
                        let arch_name = if self.active_arch == "maxilla" {
                            tr("Maxilar", "Maxilla", "Maxila")
                        } else if self.active_arch == "bite" {
                            tr("Mordida", "Bite", "Mordida")
                        } else {
                            tr("Mandíbula", "Mandible", "Mandíbula")
                        };
                        let kept_n = if self.clip_invert { -n } else { n };
                        let kept_span_mm = self
                            .meshes
                            .get(&self.active_arch)
                            .map(|(m, _)| {
                                m.positions
                                    .iter()
                                    .map(|&p| (p - orig).dot(kept_n))
                                    .fold(0.0_f32, f32::max)
                            })
                            .unwrap_or(0.0);
                        let badge_txt = if self.plane_tilt_x.abs() > 0.2 || self.plane_tilt_y.abs() > 0.2 {
                            format!(
                                "↕ {}: {:+.2} mm  |  {}: {:.1} mm  |  X:{:+.0}° Y:{:+.0}°",
                                arch_name,
                                self.plane_offset,
                                tr("Conservado", "Kept", "Mantido"),
                                kept_span_mm,
                                self.plane_tilt_x,
                                self.plane_tilt_y
                            )
                        } else {
                            format!(
                                "↕ {}: {:+.2} mm  |  {}: {:.1} mm",
                                arch_name,
                                self.plane_offset,
                                tr("Altura conservada", "Kept height", "Altura mantida"),
                                kept_span_mm
                            )
                        };
                        let bpos = egui::pos2(
                            (anchor2d.x + 14.0).clamp(rect.left() + 12.0, rect.right() - 280.0),
                            (anchor2d.y - 24.0).clamp(rect.top() + 50.0, rect.bottom() - 48.0),
                        );
                        let galley = pnt.layout_no_wrap(
                            badge_txt,
                            egui::FontId::proportional(11.0),
                            Color32::WHITE,
                        );
                        let bg_r = egui::Rect::from_min_size(bpos, galley.size() + egui::vec2(14.0, 8.0));
                        pnt.rect_filled(
                            bg_r,
                            CornerRadius::same(6),
                            Color32::from_rgba_unmultiplied(0x16, 0x05, 0x24, 228),
                        );
                        pnt.rect_stroke(
                            bg_r,
                            CornerRadius::same(6),
                            Stroke::new(1.2_f32, move_col),
                            egui::StrokeKind::Inside,
                        );
                        pnt.galley(bpos + egui::vec2(7.0, 4.0), galley, Color32::WHITE);
                    }
                } else {
                    self.clip_gizmo_active = None;
                    self.clip_gizmo_hovered = None;
                }
            });

        // ==================================================================
        // BARRA FLOTANTE SUPERIOR CENTRAL: Vistas Rápidas de Cámara
        // ==================================================================
        Area::new(egui::Id::new("v2_cam_bar"))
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
                            if ui.button(tr("Inferior (-Z)", "Bottom (-Z)", "Inferior (-Z)")).clicked() { self.camera.set_view_occlusal_bottom(); }
                            if ui.button(tr("Vestibular", "Buccal", "Vestibular")).clicked() { self.camera.set_view_frontal(); }
                            if ui.button("Lingual").clicked() { self.camera.set_view_lingual(); }
                            if ui.button("Lateral").clicked() { self.camera.set_view_lateral(); }
                            if ui.button("Iso").clicked() { self.camera.set_view_isometric(); }
                            if ui.button(tr("Centrar", "Center", "Centralizar")).clicked() {
                                if let Some((m, _)) = self.meshes.get(&self.active_arch) {
                                    let (mn, mx) = m.bounds();
                                    self.camera.frame_bounds(mn, mx);
                                }
                            }
                        });
                    });
            });

        // ==================================================================
        // VENTANA FLOTANTE IZQ 1: Arcada Activa, Limpieza y Suavizado Taubin
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "viewer",
            "v2_card_clean",
            tr(
                "1. Arcada Activa y Limpieza",
                "1. Active Arch & Cleanup",
                "1. Arcada Ativa e Limpeza",
            ),
            theme::DockSide::Left,
            0,
            true,
            |ui| {
                ui.horizontal(|ui| {
                    ui.label(tr("Capa:", "Layer:", "Camada:"));
                    egui::ComboBox::from_id_salt("v2_arch_combo")
                        .width((ui.available_width() - 4.0).max(130.0))
                        .selected_text(match self.active_arch.as_str() {
                            "maxilla" => tr("Maxilar (Superior)", "Maxilla (Upper)", "Maxila (Superior)"),
                            "bite" => tr("Mordida (Bite)", "Bite Scan", "Mordida (Bite)"),
                            _ => tr("Mandíbula (Inferior)", "Mandible (Lower)", "Mandíbula (Inferior)"),
                        })
                        .show_ui(ui, |ui| {
                            if ui.selectable_label(self.active_arch == "mandible", tr("Mandíbula (Inferior)", "Mandible (Lower)", "Mandíbula (Inferior)")).clicked() {
                                self.switch_active_arch("mandible");
                            }
                            if ui.selectable_label(self.active_arch == "maxilla", tr("Maxilar (Superior)", "Maxilla (Upper)", "Maxila (Superior)")).clicked() {
                                self.switch_active_arch("maxilla");
                            }
                            if ui.selectable_label(self.active_arch == "bite", tr("Mordida (Bite)", "Bite Scan", "Mordida (Bite)")).clicked() {
                                self.switch_active_arch("bite");
                            }
                        });
                });

                if let Some((m, _)) = self.meshes.get(&self.active_arch) {
                    let is_wt = self.mesh_watertight.get(&self.active_arch).copied().unwrap_or(false);
                    let wt = if is_wt {
                        tr("✔ Cerrado", "✔ Closed", "✔ Fechado")
                    } else {
                        tr("Abierto", "Open", "Aberto")
                    };
                    ui.add(
                        egui::Label::new(
                            RichText::new(format!(
                                "{} {} | {} {} ({})",
                                tr("Vért:", "Vtx:", "Vért:"),
                                m.positions.len(),
                                tr("Tris:", "Tris:", "Tris:"),
                                m.indices.len(),
                                wt
                            ))
                            .size(10.5)
                            .color(theme::accent_purple_bright()),
                        )
                        .wrap(),
                    );
                } else {
                    ui.label(RichText::new(tr("Sin malla en esta capa", "No mesh on this layer", "Sem malha nesta camada")).size(10.5).color(theme::text_muted()));
                }

                ui.checkbox(&mut self.remove_islands, tr("Eliminar islas flotantes", "Remove floating islands", "Remover ilhas flutuantes"));
                ui.horizontal(|ui| {
                    ui.label(tr("Taubin:", "Taubin:", "Taubin:"));
                    ui.add(egui::Slider::new(&mut self.taubin_iters, 0..=25));
                });

                if ui.add_sized([ui.available_width(), 26.0], egui::Button::new(tr("Limpiar y Reparar Malla", "Clean & Repair Mesh", "Limpar e Reparar Malha"))).clicked() {
                    let key = self.active_arch.clone();
                    if let Some((m, _)) = self.meshes.get(&key).cloned() {
                        self.push_undo(&key, case);
                        let mut cleaned = clean_mesh(&m, self.remove_islands, self.taubin_iters);
                        if key == case.prep_arch {
                            cleaned.custom_scalars = compute_undercut_angles_deg(
                                &cleaned,
                                Vec3::from_array(case.insertion_axis),
                            );
                        }
                        self.insert_mesh(&key, cleaned.clone());
                        if !self.mesh_watertight.get(&key).copied().unwrap_or(false) {
                            self.trimmed_meshes.insert(key.clone(), cleaned);
                        } else if let Some(tm) = self.trimmed_meshes.get_mut(&key) {
                            *tm = clean_mesh(tm, self.remove_islands, self.taubin_iters);
                            if case.scans_trimmed.get(&key).and_then(|o| o.as_ref()).is_some() {
                                self.save_trimmed_mesh(&key, case, case_manager);
                            }
                        }
                        self.model_sculpt_cache = None;
                        self.save_working_mesh(&key, case, case_manager);
                        self.reset_clip_offset_only();
                        action = ViewerAction::StatusMessage("Malla limpiada y suavizada con filtro Taubin.".to_string());
                    }
                }

                ui.horizontal_wrapped(|ui| {
                    if theme::danger_button(
                        ui,
                        tr("↺ Reiniciar Modelo", "↺ Reset Model", "↺ Reiniciar Modelo"),
                    )
                    .on_hover_text(tr(
                        "Elimina recortes, zócalo, esculpido y alineación oclusal restaurando el escaneo original (pide confirmación)",
                        "Discards trims, base, sculpting & occlusion alignment and restores original scan (asks confirmation)",
                        "Descarta recortes, base, escultura e oclusão restaurando o escaneamento original (pede confirmação)",
                    ))
                    .clicked()
                    {
                        self.confirm_reset_model_open = true;
                    }
                    if ui.button(tr("Guardar Modelo", "Save Model", "Salvar Modelo")).clicked() {
                        let key = self.active_arch.clone();
                        self.save_working_mesh(&key, case, case_manager);
                        action = ViewerAction::StatusMessage("Modelo de trabajo guardado en disco.".to_string());
                    }
                });
            },
        );

        // ==================================================================
        // VENTANA FLOTANTE IZQ 2: Recorte 3D Múltiple, Zócalo Sólido y Hollow
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "viewer",
            "v2_card_crop",
            tr(
                "2. Recorte 3D, Zócalo y Hollow",
                "2. 3D Trim, Base & Hollow",
                "2. Recorte 3D, Base e Hollow",
            ),
            theme::DockSide::Left,
            1,
            true,
            |ui| {
                // Selector rápido directo de modelo a recortar (para cortar Maxilar y Antagonista sin bloqueos)
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new(tr("Modelo:", "Model:", "Modelo:")).size(10.5).color(theme::text_muted()));
                    for (k, lbl) in [
                        ("mandible", tr("Mandíbula", "Mandible", "Mandíbula")),
                        ("maxilla", tr("Maxilar", "Maxilla", "Maxila")),
                        ("bite", tr("Mordida", "Bite", "Mordida")),
                    ] {
                        let exists = self.meshes.contains_key(k);
                        if ui
                            .add_enabled(exists, egui::Button::new(lbl).selected(self.active_arch == k))
                            .clicked()
                        {
                            self.switch_active_arch(k);
                        }
                    }
                });

                let mut clip_changed = false;
                clip_changed |= ui
                    .checkbox(
                        &mut self.clip_invert,
                        tr(
                            "Invertir región conservada",
                            "Invert kept trim region",
                            "Inverter região mantida",
                        ),
                    )
                    .changed();
                ui.horizontal_wrapped(|ui| {
                    if ui.selectable_label(self.clip_plane_enabled, tr("📐 Plano 3D", "📐 3D Plane", "📐 Plano 3D")).clicked() {
                        self.clip_plane_enabled = !self.clip_plane_enabled;
                        if self.clip_plane_enabled {
                            self.clip_box_enabled = false;
                            self.occlusion_gizmo_enabled = false;
                            self.model_sculpt_enabled = false;
                            self.clipped_arches_session.clear();
                            self.clip_invert = self.active_arch == "maxilla";
                            self.reset_clip_bounds();
                        }
                    }
                    if ui.selectable_label(self.clip_box_enabled, tr("📦 Caja 3D", "📦 3D Box", "📦 Caixa 3D")).clicked() {
                        self.clip_box_enabled = !self.clip_box_enabled;
                        if self.clip_box_enabled {
                            self.clip_plane_enabled = false;
                            self.occlusion_gizmo_enabled = false;
                            self.model_sculpt_enabled = false;
                            self.clipped_arches_session.clear();
                            self.reset_clip_bounds();
                        }
                    }
                });

                if self.clip_plane_enabled {
                    let half_diag = self
                        .meshes
                        .get(&self.active_arch)
                        .map(|(m, _)| {
                            let (a, b) = m.bounds();
                            (0.5 * (b - a).length()).max(16.0)
                        })
                        .unwrap_or(24.0);
                    ui.horizontal_wrapped(|ui| {
                        if ui.small_button("Base (Z)").clicked() {
                            self.plane_tilt_x = 0.0;
                            self.plane_tilt_y = 0.0;
                            self.plane_offset = 0.0;
                            clip_changed = true;
                        }
                        if ui.small_button("Lateral (X)").clicked() {
                            self.plane_tilt_x = 0.0;
                            self.plane_tilt_y = 90.0;
                            self.plane_offset = 0.0;
                            clip_changed = true;
                        }
                        if ui.small_button("Frontal (Y)").clicked() {
                            self.plane_tilt_x = -90.0;
                            self.plane_tilt_y = 0.0;
                            self.plane_offset = 0.0;
                            clip_changed = true;
                        }
                        if ui.small_button(tr("Centrar", "Center", "Centralizar")).clicked() {
                            self.plane_offset = 0.0;
                            clip_changed = true;
                        }
                    });
                    clip_changed |= ui
                        .add(
                            egui::Slider::new(&mut self.plane_offset, -half_diag..=half_diag)
                                .text(tr("Pos (mm)", "Pos (mm)", "Pos (mm)")),
                        )
                        .changed();
                    clip_changed |= ui
                        .add(egui::Slider::new(&mut self.plane_tilt_x, -90.0..=90.0).text(tr("Inc. X (°)", "Tilt X (°)", "Inc. X (°)")))
                        .changed();
                    clip_changed |= ui
                        .add(egui::Slider::new(&mut self.plane_tilt_y, -90.0..=90.0).text(tr("Inc. Y (°)", "Tilt Y (°)", "Inc. Y (°)")))
                        .changed();
                } else if self.clip_box_enabled {
                    let (mn, mx) = self
                        .meshes
                        .get(&self.active_arch)
                        .map(|(m, _)| m.bounds())
                        .unwrap_or((Vec3::splat(-20.0), Vec3::splat(20.0)));
                    clip_changed |= ui.add(egui::Slider::new(&mut self.box_min.x, mn.x..=mx.x).text("Min X")).changed();
                    clip_changed |= ui.add(egui::Slider::new(&mut self.box_max.x, mn.x..=mx.x).text("Max X")).changed();
                    clip_changed |= ui.add(egui::Slider::new(&mut self.box_min.y, mn.y..=mx.y).text("Min Y")).changed();
                    clip_changed |= ui.add(egui::Slider::new(&mut self.box_max.y, mn.y..=mx.y).text("Max Y")).changed();
                }
                if clip_changed {
                    self.clip_vis_rev = self.bump_rev();
                }

                ui.add_enabled_ui(self.clip_plane_enabled || self.clip_box_enabled, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        if theme::accent_button(ui, tr("✂ Aplicar Recorte", "✂ Apply Trim", "✂ Aplicar Recorte")).clicked() {
                            match self.apply_active_clip(case, case_manager) {
                                Ok(msg) | Err(msg) => action = ViewerAction::StatusMessage(msg),
                            }
                        }
                        if ui.button(tr("✕ Cerrar", "✕ Close", "✕ Fechar")).clicked() {
                            self.clip_plane_enabled = false;
                            self.clip_box_enabled = false;
                            self.clipped_arches_session.clear();
                        }
                    });
                });

                ui.separator();
                let hw_badge = hardware_accel_info().short_badge();
                ui.label(
                    RichText::new(hw_badge)
                        .size(9.4)
                        .color(theme::accent_emerald()),
                );
                let job_busy = self.is_base_job_running();
                ui.add(egui::Slider::new(&mut self.base_height_mm, 1.0..=20.0).text(tr("Zócalo (mm)", "Base (mm)", "Base (mm)")));
                ui.horizontal(|ui| {
                    ui.radio_value(&mut self.base_down, true, tr("Inferior (-Z)", "Lower (-Z)", "Inferior (-Z)"));
                    ui.radio_value(&mut self.base_down, false, tr("Superior (+Z)", "Upper (+Z)", "Superior (+Z)"));
                });
                ui.checkbox(
                    &mut self.base_make_hollow,
                    RichText::new(tr(
                        "🕳 Ahuecar zócalo (Hollow 1–3 mm)",
                        "🕳 Hollow Base (1–3 mm wall)",
                        "🕳 Base Oca (Hollow 1–3 mm)",
                    ))
                    .size(10.5)
                    .strong(),
                );
                if self.base_make_hollow {
                    ui.add(
                        egui::Slider::new(&mut self.hollow_wall_mm, 1.0..=3.0)
                            .step_by(0.1)
                            .text(tr("Pared (mm)", "Wall (mm)", "Parede (mm)")),
                    );
                }
                ui.add_enabled_ui(!job_busy, |ui| {
                    let base_btn_lbl = if self.base_make_hollow {
                        tr(
                            "🧱 Generar Zócalo + Ahuecado (Hollow)",
                            "🧱 Build Solid + Hollow Base",
                            "🧱 Gerar Base + Oco (Hollow)",
                        )
                    } else {
                        tr(
                            "🧱 Generar Zócalo Sólido Imprimible",
                            "🧱 Build Printable Solid Base",
                            "🧱 Gerar Base Sólida Imprimível",
                        )
                    };
                    if theme::accent_button(ui, base_btn_lbl).clicked() {
                        if self.base_make_hollow {
                            if self.start_hollow_base_async(case) {
                                action = ViewerAction::StatusMessage(
                                    tr(
                                        "Generando zócalo + modelo hollow multi-núcleo en segundo plano...",
                                        "Generating multi-core hollow base model in background...",
                                        "Gerando base + modelo oco multi-núcleo em segundo plano...",
                                    )
                                    .to_string(),
                                );
                            }
                        } else if self.start_solid_base_async(case) {
                            action = ViewerAction::StatusMessage(
                                tr(
                                    "Generando zócalo sólido imprimible en segundo plano...",
                                    "Generating printable solid base in background...",
                                    "Gerando base sólida imprimível em segundo plano...",
                                )
                                .to_string(),
                            );
                        }
                    }
                });
                ui.add_space(2.0);
                ui.horizontal(|ui| {
                    if ui
                        .button(tr("👁 Ver Base / Ahuecado", "👁 View Base / Hollow", "👁 Ver Base / Oco"))
                        .on_hover_text(tr(
                            "Rota automáticamente hacia la base inferior/superior para ver la cavidad hollow abierta",
                            "Automatically rotates toward the lower/upper base to inspect the open hollow cavity",
                            "Rotaciona automaticamente para a base inferior/superior para ver a cavidade oca aberta",
                        ))
                        .clicked()
                    {
                        if let Some((m, _)) = self.meshes.get(&self.active_arch) {
                            let (mn, mx) = m.bounds();
                            self.camera.frame_bounds(mn, mx);
                        }
                        if self.base_down {
                            self.camera.set_view_occlusal_bottom();
                        } else {
                            self.camera.set_view_occlusal_top();
                        }
                        action = ViewerAction::StatusMessage(
                            tr(
                                "Vista enfocada en la base para inspeccionar el ahuecado (hollow).",
                                "View focused on the base to inspect the hollow cavity.",
                                "Vista focada na base para inspecionar a cavidade oca.",
                            )
                            .to_string(),
                        );
                    }
                    if theme::danger_button(ui, tr("↺ Reiniciar", "↺ Reset", "↺ Reiniciar"))
                        .on_hover_text(tr(
                            "Reiniciar modelo al escaneo original (con advertencia de seguridad)",
                            "Reset model to original raw scan (with safety warning)",
                            "Reiniciar modelo para o escaneamento original (com aviso de segurança)",
                        ))
                        .clicked()
                    {
                        self.confirm_reset_model_open = true;
                    }
                });
            },
        );

        // ==================================================================
        // VENTANA DESPLEGABLE IZQ 3: Transformación Libre de Modelos y Rellenado de Cavidades
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "viewer",
            "v2_card_sculpt",
            tr(
                "3. Transformación Libre de Modelo",
                "3. Free Model Sculpting",
                "3. Transformação Livre do Modelo",
            ),
            theme::DockSide::Left,
            2,
            false,
            |ui| {
                let has_active_mesh = self.meshes.contains_key(&self.active_arch);
                let mut sc_on = self.model_sculpt_enabled;
                if ui
                    .add_enabled(
                        has_active_mesh && !self.is_base_job_running(),
                        egui::Button::new(
                            RichText::new(if sc_on {
                                tr(
                                    "🖌 Pincel Activo sobre Modelo (Clic Izq)",
                                    "🖌 Brush Active on Model (Left Drag)",
                                    "🖌 Pincel Ativo no Modelo (Clique Esq)",
                                )
                            } else {
                                tr(
                                    "🖌 Activar Pincel sobre Modelo",
                                    "🖌 Enable Model Sculpt Brush",
                                    "🖌 Ativar Pincel no Modelo",
                                )
                            })
                            .strong()
                            .size(10.5)
                            .color(if sc_on && theme::is_light() {
                                Color32::WHITE
                            } else {
                                theme::text_primary()
                            }),
                        )
                        .fill(if sc_on {
                            theme::accent_purple()
                        } else {
                            theme::bg_widget()
                        })
                        .min_size(egui::vec2(ui.available_width(), 25.0)),
                    )
                    .on_hover_text(tr(
                        "Permite eliminar tejidos sobre el margen, retocar detalles o cerrar cavidades de acceso en muñones (Ctrl + Rueda ajusta el radio).",
                        "Trim tissue over margins, refine scan details, or close endodontic access cavities on preparations (Ctrl + Wheel adjusts radius).",
                        "Permite remover tecido sobre a margem, retocar detalhes ou fechar cavidades de acesso no preparo.",
                    ))
                    .clicked()
                {
                    sc_on = !sc_on;
                    self.model_sculpt_enabled = sc_on;
                    if sc_on {
                        self.occlusion_gizmo_enabled = false;
                        self.clip_plane_enabled = false;
                        self.clip_box_enabled = false;
                    }
                }

                ui.add_space(3.0);
                let half_btn_w = ((ui.available_width() - 6.0) * 0.5).max(80.0);
                let mode_btn = |ui: &mut egui::Ui,
                                cur: SculptMode,
                                target: SculptMode,
                                label: &str,
                                tip: &str|
                 -> bool {
                    let selected = cur == target;
                    ui.add_sized(
                        [half_btn_w, 24.0],
                        egui::Button::new(
                            RichText::new(label).size(10.2).color(if selected && theme::is_light() {
                                Color32::WHITE
                            } else {
                                theme::text_primary()
                            }),
                        )
                        .selected(selected),
                    )
                    .on_hover_text(tip)
                    .clicked()
                };

                ui.horizontal(|ui| {
                    if mode_btn(
                        ui,
                        self.model_sculpt_mode,
                        SculptMode::Add,
                        tr("+ Agregar", "+ Add", "+ Adicionar"),
                        tr(
                            "Agrega material suave sobre defectos o poros del escaneo.",
                            "Adds virtual material over scan pores or defects.",
                            "Adiciona material suave sobre poros ou defeitos.",
                        ),
                    ) {
                        self.model_sculpt_mode = SculptMode::Add;
                        self.model_sculpt_enabled = true;
                        self.occlusion_gizmo_enabled = false;
                    }
                    if mode_btn(
                        ui,
                        self.model_sculpt_mode,
                        SculptMode::Remove,
                        tr("− Quitar", "− Remove", "− Remover"),
                        tr(
                            "Elimina encía o tejidos blandos invadiendo la línea de margen y pequeños excesos.",
                            "Removes gingival tissue overhanging the margin line and small scan excesses.",
                            "Remove gengiva ou tecido mole sobre a linha de margem.",
                        ),
                    ) {
                        self.model_sculpt_mode = SculptMode::Remove;
                        self.model_sculpt_enabled = true;
                        self.occlusion_gizmo_enabled = false;
                    }
                });
                ui.horizontal(|ui| {
                    if mode_btn(
                        ui,
                        self.model_sculpt_mode,
                        SculptMode::Smooth,
                        tr("≈ Suavizar", "≈ Smooth", "≈ Suavizar"),
                        tr(
                            "Rectifica y alisa rugosidades del escaneo sin contraer el muñón.",
                            "Smooths scan roughness without shrinking the preparation.",
                            "Suaviza rugosidades do escaneamento sem contrair o preparo.",
                        ),
                    ) {
                        self.model_sculpt_mode = SculptMode::Smooth;
                        self.model_sculpt_enabled = true;
                        self.occlusion_gizmo_enabled = false;
                    }
                    if mode_btn(
                        ui,
                        self.model_sculpt_mode,
                        SculptMode::FillCavity,
                        tr("🩹 Rellenar Cavidad", "🩹 Fill Cavity", "🩹 Preencher Cavidade"),
                        tr(
                            "Cierra cavidades profundas (como el hueco central de acceso de endodoncia en la meseta del muñón) y socavados para dejar la meseta plana sin alterar las zonas sanas.",
                            "Bridges and fills cavities (such as endodontic screw/access wells on a stump plateau) and undercuts flush with surrounding walls.",
                            "Fecha cavidades profundas (como acesso endodôntico no platô do preparo) e retenções deixando o platô plano.",
                        ),
                    ) {
                        self.model_sculpt_mode = SculptMode::FillCavity;
                        self.model_sculpt_enabled = true;
                        self.occlusion_gizmo_enabled = false;
                    }
                });

                ui.add_space(2.0);
                if ui
                    .add(
                        egui::Slider::new(&mut self.model_sculpt_radius_mm, 0.20..=5.00)
                            .text(tr("Radio (mm)", "Radius (mm)", "Raio (mm)")),
                    )
                    .changed()
                {
                    self.model_sculpt_cursor_rev = self.bump_rev();
                }
                ui.horizontal(|ui| {
                    ui.spacing_mut().slider_width = 110.0;
                    ui.label(RichText::new(tr("Intensidad:", "Strength:", "Intensidade:")).strong().size(10.5));
                    let mut pct = crate::core::tablet::strength_mm_to_percent(self.model_sculpt_strength_mm);
                    if ui
                        .add(egui::Slider::new(&mut pct, 1.0..=100.0).step_by(1.0).show_value(false))
                        .changed()
                    {
                        self.model_sculpt_strength_mm = crate::core::tablet::percent_to_strength_mm(pct);
                    }
                    ui.label(RichText::new(format!("{:.0}%", pct.round())).strong().size(10.5).color(theme::accent_cyan()));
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
                ui.label(
                    RichText::new(tr(
                        "Tip: Para tapar huecos de endodoncia usa '🩹 Rellenar Cavidad' con radio ligeramente mayor al hueco.",
                        "Tip: Use '🩹 Fill Cavity' with a radius slightly wider than the access well.",
                        "Dica: Use '🩹 Preencher Cavidade' com raio ligeiramente maior que a cavidade.",
                    ))
                    .size(9.4)
                    .color(theme::text_muted()),
                );
                ui.horizontal(|ui| {
                    let can_undo = !self.undo_stack.is_empty();
                    if ui
                        .add_enabled(
                            can_undo,
                            egui::Button::new(tr("↺ Deshacer (Ctrl+Z)", "↺ Undo (Ctrl+Z)", "↺ Desfazer (Ctrl+Z)")),
                        )
                        .clicked()
                    {
                        if self.undo(case, case_manager) {
                            action = ViewerAction::StatusMessage(
                                tr(
                                    "Trazo sobre el modelo deshecho.",
                                    "Model stroke undone.",
                                    "Traço no modelo desfeito.",
                                )
                                .to_string(),
                            );
                        }
                    }
                });
            },
        );

        // ==================================================================
        // VENTANA FLOTANTE DER 2: Ajuste y Optimización de Oclusión (Mordida)
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "viewer",
            "v2_card_occlusion",
            tr(
                "Ajuste de Oclusión",
                "Occlusion Alignment",
                "Ajuste de Oclusão",
            ),
            theme::DockSide::Right,
            1,
            true,
            |ui| {
                let has_both_jaws =
                    self.meshes.contains_key("maxilla") && self.meshes.contains_key("mandible");
                let (mov_key, fix_key) =
                    case.occlusion_config.movable_and_fixed_keys(&case.prep_arch);
                let arch_lbl = |k: &str| -> &'static str {
                    if k == "maxilla" {
                        tr("Maxilar", "Maxilla", "Maxila")
                    } else {
                        tr("Mandíbula", "Mandible", "Mandíbula")
                    }
                };
                let sel_txt_col = |on: bool| -> Color32 {
                    if on && theme::is_light() {
                        Color32::WHITE
                    } else {
                        theme::text_primary()
                    }
                };

                // 1. Selector de arcada móvil (Antagonista por defecto vs Arcada de Trabajo)
                ui.horizontal(|ui| {
                    ui.label(RichText::new(tr("Arcada móvil:", "Movable arch:", "Arcada móvel:")).size(10.2).strong());
                    let is_ant = case.occlusion_config.movable_role == MovableArchRole::Antagonist;
                    if ui
                        .selectable_label(
                            is_ant,
                            RichText::new(tr("Antagonista", "Antagonist", "Antagonista"))
                                .size(10.0)
                                .color(sel_txt_col(is_ant)),
                        )
                        .clicked()
                        && !is_ant
                    {
                        case.occlusion_config.movable_role = MovableArchRole::Antagonist;
                        self.occ_active_handle = None;
                        self.occ_drag_start_mesh = None;
                        let _ = case_manager.save_case(case);
                        self.refresh_occlusion_analysis(case);
                    }
                    let is_work = case.occlusion_config.movable_role == MovableArchRole::WorkingArch;
                    if ui
                        .selectable_label(
                            is_work,
                            RichText::new(tr("Arcada Trabajo", "Working Arch", "Arcada Trabalho"))
                                .size(10.0)
                                .color(sel_txt_col(is_work)),
                        )
                        .clicked()
                        && !is_work
                    {
                        case.occlusion_config.movable_role = MovableArchRole::WorkingArch;
                        self.occ_active_handle = None;
                        self.occ_drag_start_mesh = None;
                        let _ = case_manager.save_case(case);
                        self.refresh_occlusion_analysis(case);
                    }
                });
                ui.label(
                    RichText::new(format!(
                        "{}: {}  |  {}: {}",
                        tr("Móvil", "Moving", "Móvel"),
                        arch_lbl(mov_key),
                        tr("Fija", "Fixed", "Fixa"),
                        arch_lbl(fix_key),
                    ))
                    .size(9.8)
                    .color(theme::text_muted()),
                );

                // 2. Toggle Gizmo 3D libre sobre centroide
                ui.add_space(2.0);
                let has_mov_mesh = self.meshes.contains_key(mov_key);
                let mut gizmo_on = self.occlusion_gizmo_enabled;
                if ui
                    .add_enabled(
                        has_mov_mesh,
                        egui::Button::new(
                            RichText::new(tr(
                                "🎯 Gizmo 3D (Mover / Rotar Arcada)",
                                "🎯 3D Gizmo (Move / Rotate Arch)",
                                "🎯 Gizmo 3D (Mover / Girar Arcada)",
                            ))
                            .strong()
                            .size(10.5)
                            .color(if gizmo_on && theme::is_light() {
                                Color32::WHITE
                            } else {
                                theme::text_primary()
                            }),
                        )
                        .fill(if gizmo_on {
                            theme::accent_purple()
                        } else {
                            theme::bg_widget()
                        })
                        .min_size(egui::vec2(ui.available_width(), 24.0)),
                    )
                    .on_hover_text(tr(
                        "Activa flechas sobre la arcada para arrastrar en plano de vista (Shift + Arrastrar = rotar 3D; esquina azul = rotar)",
                        "Shows view-plane Gizmo arrows on the arch (Shift + Drag = 3D tilt; blue corner = rotate)",
                        "Ativa flechas na arcada para mover no plano da câmera (Shift + Arrastar = girar 3D)",
                    ))
                    .clicked()
                {
                    gizmo_on = !gizmo_on;
                    self.occlusion_gizmo_enabled = gizmo_on;
                    if gizmo_on {
                        self.clip_plane_enabled = false;
                        self.clip_box_enabled = false;
                        self.model_sculpt_enabled = false;
                    } else {
                        self.occ_active_handle = None;
                        self.occ_drag_start_mesh = None;
                    }
                }

                // 3. Micro-ajustes manuales (±0.05 / ±0.10 mm en eje oclusal y ±0.5° inclinación)
                let (close_dir, pivot, u_lat, v_ant) = if let (Some((mm, _)), Some((fm, _))) =
                    (self.meshes.get(mov_key), self.meshes.get(fix_key))
                {
                    let cd = determine_closing_axis(mm, fm, mov_key);
                    let (u, v, _) = build_orthonormal_basis(cd);
                    (cd, mm.center(), u, v)
                } else if let Some((mm, _)) = self.meshes.get(mov_key) {
                    let cd = if mov_key == "maxilla" { Vec3::NEG_Z } else { Vec3::Z };
                    let (u, v, _) = build_orthonormal_basis(cd);
                    (cd, mm.center(), u, v)
                } else {
                    (Vec3::Z, Vec3::ZERO, Vec3::X, Vec3::Y)
                };

                let mut pending_delta: Option<Mat4> = None;
                ui.add_enabled_ui(has_mov_mesh, |ui| {
                    ui.add_space(3.0);
                    ui.label(
                        RichText::new(tr("Eje Oclusal (mm):", "Occlusal Axis (mm):", "Eixo Oclusal (mm):"))
                            .size(10.0)
                            .color(theme::text_muted()),
                    );
                    ui.horizontal(|ui| {
                        // `-` cierra hacia contacto (+close_dir), `+` abre separación (-close_dir)
                        for (lbl, step_open_mm) in [
                            ("-0.10", -0.10_f32),
                            ("-0.05", -0.05_f32),
                            ("+0.05", 0.05_f32),
                            ("+0.10", 0.10_f32),
                        ] {
                            if ui.small_button(lbl).clicked() {
                                pending_delta =
                                    Some(Mat4::from_translation(-close_dir * step_open_mm));
                            }
                        }
                    });

                    ui.label(
                        RichText::new(tr("Inclinación (±0.5°):", "Tilt (±0.5°):", "Inclinação (±0.5°):"))
                            .size(10.0)
                            .color(theme::text_muted()),
                    );
                    ui.horizontal(|ui| {
                        let rot_around = |axis: Vec3, deg: f32| -> Mat4 {
                            let q = Quat::from_axis_angle(axis, deg.to_radians());
                            Mat4::from_translation(pivot)
                                * Mat4::from_quat(q)
                                * Mat4::from_translation(-pivot)
                        };
                        if ui.small_button("Pitch -0.5°").clicked() {
                            pending_delta = Some(rot_around(u_lat, -0.5));
                        }
                        if ui.small_button("Pitch +0.5°").clicked() {
                            pending_delta = Some(rot_around(u_lat, 0.5));
                        }
                        if ui.small_button("Roll -0.5°").clicked() {
                            pending_delta = Some(rot_around(v_ant, -0.5));
                        }
                        if ui.small_button("Roll +0.5°").clicked() {
                            pending_delta = Some(rot_around(v_ant, 0.5));
                        }
                    });
                });

                if let Some(dmat) = pending_delta {
                    if self.apply_movable_arch_delta(dmat, case, case_manager, true) {
                        action = ViewerAction::StatusMessage(
                            tr(
                                "Micro-ajuste oclusal aplicado y guardado.",
                                "Occlusal micro-adjustment applied and saved.",
                                "Microajuste oclusal aplicado e salvo.",
                            )
                            .to_string(),
                        );
                    }
                }

                // Deshacer (Ctrl+Z) y Restablecer Mordida Original
                ui.add_space(2.0);
                ui.horizontal(|ui| {
                    let can_undo = !self.undo_stack.is_empty();
                    if ui
                        .add_enabled(
                            can_undo,
                            egui::Button::new(RichText::new("↺ Ctrl+Z").size(10.0)),
                        )
                        .clicked()
                    {
                        if self.undo(case, case_manager) {
                            action = ViewerAction::StatusMessage(
                                tr(
                                    "Deshacer oclusal aplicado.",
                                    "Occlusal undo applied.",
                                    "Desfazer oclusal aplicado.",
                                )
                                .to_string(),
                            );
                        }
                    }
                    let has_xform = case.occlusion_config.has_custom_transform();
                    if ui
                        .add_enabled(
                            has_xform,
                            egui::Button::new(
                                RichText::new(tr(
                                    "↺ Restablecer Mordida",
                                    "↺ Reset Original Bite",
                                    "↺ Restaurar Mordida",
                                ))
                                .size(10.0),
                            ),
                        )
                        .on_hover_text(tr(
                            "Restablecer Mordida Original (revierte movimientos de oclusión)",
                            "Reset to Original Bite (reverts occlusal alignment shifts)",
                            "Restaurar Mordida Original (reverte movimentos de oclusão)",
                        ))
                        .clicked()
                    {
                        if self.reset_occlusion_to_original(case, case_manager) {
                            action = ViewerAction::StatusMessage(
                                tr(
                                    "Mordida original restablecida.",
                                    "Original bite alignment restored.",
                                    "Mordida original restaurada.",
                                )
                                .to_string(),
                            );
                        }
                    }
                });

                // 4. Auto-ajuste ("Optimizar Oclusión") + Separación mínima configurable
                ui.separator();
                ui.horizontal(|ui| {
                    ui.spacing_mut().slider_width = 76.0;
                    ui.label(
                        RichText::new(tr("Separación mín.:", "Min. clearance:", "Separação mín.:"))
                            .size(10.0),
                    );
                    if ui
                        .add(
                            egui::Slider::new(&mut case.occlusion_config.target_clearance_mm, 0.0..=0.50)
                                .step_by(0.01)
                                .show_value(false),
                        )
                        .changed()
                    {
                        let _ = case_manager.save_case(case);
                        self.refresh_occlusion_analysis(case);
                    }
                    ui.label(
                        RichText::new(format!("{:.2} mm", case.occlusion_config.target_clearance_mm))
                            .strong()
                            .size(10.0)
                            .color(theme::accent_cyan()),
                    );
                });

                if ui
                    .add_enabled(
                        has_both_jaws,
                        egui::Button::new(
                            RichText::new(tr(
                                "⚡ Optimizar Oclusión",
                                "⚡ Optimize Occlusion",
                                "⚡ Otimizar Oclusão",
                            ))
                            .strong()
                            .size(11.0)
                            .color(if theme::is_light() {
                                Color32::WHITE
                            } else {
                                Color32::from_rgb(0x23, 0x03, 0x2E)
                            }),
                        )
                        .fill(if theme::is_light() {
                            theme::accent_purple()
                        } else {
                            theme::CREAM
                        })
                        .min_size(egui::vec2(ui.available_width(), 26.0)),
                    )
                    .clicked()
                {
                    match self.run_auto_optimize_occlusion(case, case_manager) {
                        Ok(m) => {
                            action = ViewerAction::StatusMessage(format!(
                                "✔ {}: {:.2} mm | {}: {}",
                                tr("Oclusión optimizada — Penetración máx.", "Occlusion optimized — Max penetration", "Oclusão otimizada — Penetração máx."),
                                m.max_penetration_mm,
                                tr("Contactos", "Contacts", "Contatos"),
                                m.contact_points
                            ));
                        }
                        Err(e) => action = ViewerAction::StatusMessage(e),
                    }
                }

                // 5. Lectura numérica rápida en vivo: Penetración máxima y Puntos de contacto
                ui.add_space(3.0);
                Frame::NONE
                    .fill(theme::bg_deep())
                    .stroke(Stroke::new(1.0_f32, theme::border_plum()))
                    .corner_radius(CornerRadius::same(5))
                    .inner_margin(Margin::symmetric(7, 4))
                    .show(ui, |ui| {
                        if !has_both_jaws || !self.occ_metrics.valid {
                            ui.label(
                                RichText::new(tr(
                                    "Carga Maxilar y Mandíbula para medir contactos oclusales.",
                                    "Load Maxilla and Mandible to measure occlusal contacts.",
                                    "Carregue Maxila e Mandíbula para medir contatos oclusais.",
                                ))
                                .size(9.5)
                                .color(theme::text_muted()),
                            );
                        } else {
                            let pen = self.occ_metrics.max_penetration_mm;
                            let pen_col = if pen > 0.05 {
                                Color32::from_rgb(0xFB, 0x71, 0x85)
                            } else {
                                theme::accent_emerald()
                            };
                            let pts_col = if self.occ_metrics.contact_points >= 2 {
                                theme::accent_emerald()
                            } else {
                                theme::accent_amber()
                            };
                            ui.horizontal(|ui| {
                                ui.label(RichText::new(tr("Penetración máx.:", "Max penetration:", "Penetração máx.:")).size(10.0).color(theme::text_muted()));
                                ui.label(RichText::new(format!("{:.2} mm", pen)).strong().size(10.5).color(pen_col));
                            });
                            ui.horizontal(|ui| {
                                ui.label(RichText::new(tr("Puntos de contacto:", "Contact points:", "Pontos de contato:")).size(10.0).color(theme::text_muted()));
                                ui.label(RichText::new(format!("{}", self.occ_metrics.contact_points)).strong().size(10.5).color(pts_col));
                            });
                        }
                    });

                // 6. Mapa de Proximidad Oclusal en vivo entre ambas arcadas
                ui.add_space(3.0);
                let mut prox_toggled = false;
                prox_toggled |= ui
                    .checkbox(
                        &mut case.occlusion_config.proximity_map_enabled,
                        RichText::new(tr(
                            "🗺 Mapa de Proximidad Oclusal",
                            "🗺 Occlusal Proximity Map",
                            "🗺 Mapa de Proximidade Oclusal",
                        ))
                        .strong()
                        .size(10.2),
                    )
                    .changed();
                if case.occlusion_config.proximity_map_enabled {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().slider_width = 92.0;
                        ui.label(RichText::new(tr("Rango:", "Range:", "Faixa:")).size(9.8));
                        if ui
                            .add(
                                egui::Slider::new(&mut case.occlusion_config.proximity_range_mm, 0.20..=2.00)
                                    .step_by(0.05)
                                    .show_value(false),
                            )
                            .changed()
                        {
                            let _ = case_manager.save_case(case);
                        }
                        ui.label(
                            RichText::new(format!("{:.2} mm", case.occlusion_config.proximity_range_mm))
                                .strong()
                                .size(9.8)
                                .color(theme::accent_cyan()),
                        );
                    });

                    let (bar_rect, _) = ui
                        .allocate_exact_size(egui::vec2(ui.available_width(), 8.0), Sense::hover());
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
                        ui.label(RichText::new("≤0 mm (Contacto)").size(8.6).color(Color32::from_rgb(0xFB, 0x71, 0x85)));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(RichText::new(format!("> {:.2} mm", case.occlusion_config.proximity_range_mm)).size(8.6).color(theme::text_muted()));
                        });
                    });
                }
                if prox_toggled {
                    let _ = case_manager.save_case(case);
                    self.refresh_occlusion_analysis(case);
                }
            },
        );

        // ==================================================================
        // VENTANA FLOTANTE DER 3: Eje de Inserción y Mapa de Socavados
        // (No exigido ni mostrado cuando el caso es exclusivamente Encerado de Diagnóstico)
        // ==================================================================
        let waxup_only = case.is_diagnostic_waxup_only();
        if !waxup_only {
            theme::show_cad_window(
                ctx,
                "viewer",
                "v2_card_axis",
                tr(
                    "3. Eje de Inserción y Socavados",
                    "3. Insertion Axis & Undercuts",
                    "3. Eixo de Inserção e Retenções",
                ),
                theme::DockSide::Right,
                2,
                false,
                |ui| {
                    let ax = case.insertion_axis;
                    ui.label(
                        RichText::new(format!("{} [{:.2}, {:.2}, {:.2}]", tr("Eje:", "Axis:", "Eixo:"), ax[0], ax[1], ax[2]))
                            .size(10.5)
                            .color(theme::text_muted()),
                    );
                    if ui.add_sized([ui.available_width(), 26.0], egui::Button::new(tr("Fijar Eje desde Vista Actual", "Set Axis from Current View", "Definir Eixo da Vista Atual"))).clicked() {
                        let key = case.prep_arch.clone();
                        self.push_undo(&key, case);
                        let dir = (self.camera.eye_position() - self.camera.target).normalize_or_zero();
                        case.insertion_axis = [dir.x, dir.y, dir.z];
                        if let Some((m, rev)) = self.meshes.get_mut(&key) {
                            m.custom_scalars = compute_undercut_angles_deg(m, dir);
                            *rev = self.next_rev + 1;
                            self.next_rev += 1;
                        }
                        let _ = case_manager.save_case(case);
                        action = ViewerAction::StatusMessage(
                            tr(
                                "Eje de inserción actualizado desde cámara.",
                                "Insertion axis updated from camera.",
                                "Eixo de inserção atualizado pela câmera.",
                            )
                            .to_string(),
                        );
                    }
                    ui.checkbox(
                        &mut self.show_undercuts,
                        tr(
                            "Mapa de Socavados (Rojo = Retención)",
                            "Undercut Heatmap (Red = Undercut)",
                            "Mapa de Retenções (Vermelho = Retenção)",
                        ),
                    );
                },
            );
        }

        // ==================================================================
        // VENTANA FLOTANTE SUP. DERECHA: Transparencias y Capas 3D
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "viewer",
            "v2_card_trans",
            tr(
                "Transparencias y Capas 3D",
                "3D Layers & Transparencies",
                "Transparências e Camadas 3D",
            ),
            theme::DockSide::Right,
            0,
            true,
            |ui| {
                for (key, lbl) in [
                    ("mandible", tr("Mandíbula", "Mandible", "Mandíbula")),
                    ("maxilla", tr("Maxilar", "Maxilla", "Maxila")),
                    ("bite", tr("Mordida", "Bite", "Mordida")),
                ] {
                    let cur_col = self.color_for_arch(key);
                    let sw_c32 = Color32::from_rgb(
                        (cur_col[0].clamp(0.0, 1.0) * 255.0) as u8,
                        (cur_col[1].clamp(0.0, 1.0) * 255.0) as u8,
                        (cur_col[2].clamp(0.0, 1.0) * 255.0) as u8,
                    );
                    ui.horizontal(|ui| {
                        let vis = self.visible.entry(key.to_string()).or_insert(true);
                        ui.checkbox(vis, lbl);
                        let (sw_rect, sw_resp) =
                            ui.allocate_exact_size(egui::vec2(15.0, 15.0), Sense::click());
                        ui.painter().rect_filled(sw_rect, 3.0, sw_c32);
                        let is_tgt = self.color_popup_open && self.color_popup_target == key;
                        ui.painter().rect_stroke(
                            sw_rect,
                            3.0,
                            Stroke::new(
                                if is_tgt { 1.6_f32 } else { 1.0_f32 },
                                if is_tgt {
                                    theme::accent_cyan()
                                } else {
                                    theme::border_plum()
                                },
                            ),
                            egui::StrokeKind::Inside,
                        );
                        if sw_resp
                            .on_hover_text(tr(
                                "Cambiar color de visualización de este modelo",
                                "Change display color for this model",
                                "Alterar cor de visualização deste modelo",
                            ))
                            .clicked()
                        {
                            self.color_popup_target = key.to_string();
                            self.color_popup_open = true;
                        }
                        let op = self.opacity.entry(key.to_string()).or_insert(1.0);
                        ui.add(egui::Slider::new(op, 0.10..=1.0).show_value(false));
                        ui.label(
                            RichText::new(format!("{:.0}%", *op * 100.0))
                                .size(10.0)
                                .color(theme::text_muted()),
                        );
                    });
                }
                ui.add_space(3.0);
                if ui
                    .add(
                        egui::Button::new(
                            RichText::new(tr(
                                "🎨 Menú Color de Modelos...",
                                "🎨 Model Color Menu...",
                                "🎨 Menu de Cor dos Modelos...",
                            ))
                            .size(10.5)
                            .strong()
                            .color(if self.color_popup_open {
                                Color32::WHITE
                            } else {
                                theme::text_primary()
                            }),
                        )
                        .fill(if self.color_popup_open {
                            theme::accent_purple()
                        } else {
                            theme::bg_widget()
                        })
                        .stroke(Stroke::new(1.0_f32, theme::border_plum()))
                        .corner_radius(CornerRadius::same(5))
                        .min_size(egui::vec2(ui.available_width(), 22.0)),
                    )
                    .on_hover_text(tr(
                        "Personalizar el color de Mandíbula, Maxilar y Mordida para máximo contraste en tema oscuro o claro",
                        "Customize Mandible, Maxilla & Bite colors for optimal contrast in dark or light theme",
                        "Personalize a cor da Mandíbula, Maxila e Mordida para máximo contraste no tema escuro ou claro",
                    ))
                    .clicked()
                {
                    self.color_popup_open = !self.color_popup_open;
                }
                if self.meshes.values().any(|(m, _)| m.has_vertex_colors()) {
                    ui.checkbox(
                        &mut self.show_scan_colors,
                        tr(
                            "🎨 Mostrar color real (PLY / OBJ)",
                            "🎨 Show true scan color (PLY / OBJ)",
                            "🎨 Mostrar cor real (PLY / OBJ)",
                        ),
                    );
                }
                ui.checkbox(
                    &mut self.wireframe,
                    tr(
                        "Ver malla triangular (Wireframe)",
                        "Show triangle mesh (Wireframe)",
                        "Mostrar malha triangular (Wireframe)",
                    ),
                );
            },
        );

        // ==================================================================
        // VENTANA EMERGENTE: Menú Color — Modelos 3D (Módulo 2)
        // ==================================================================
        if self.color_popup_open {
            let mut popup_open = self.color_popup_open;
            egui::Window::new(
                RichText::new(tr(
                    "🎨 Menú Color — Modelos 3D",
                    "🎨 Color Menu — 3D Models",
                    "🎨 Menu Cor — Modelos 3D",
                ))
                .strong()
                .size(11.5)
                .color(theme::text_primary()),
            )
            .id(egui::Id::new("v2_model_color_menu_popup"))
            .open(&mut popup_open)
            .collapsible(false)
            .resizable(false)
            .default_width(256.0)
            .default_pos(Pos2::new(
                (ctx.screen_rect().right() - 560.0).max(40.0),
                115.0,
            ))
            .show(ctx, |ui| {
                ui.label(
                    RichText::new(tr(
                        "Aplicar color al modelo:",
                        "Apply color to model:",
                        "Aplicar cor ao modelo:",
                    ))
                    .size(10.5)
                    .strong()
                    .color(theme::text_muted()),
                );
                ui.horizontal_wrapped(|ui| {
                    for (key, lbl) in [
                        ("mandible", tr("Mandíbula", "Mandible", "Mandíbula")),
                        ("maxilla", tr("Maxilar", "Maxilla", "Maxila")),
                        ("bite", tr("Mordida", "Bite", "Mordida")),
                        ("all", tr("Todos", "All", "Todos")),
                    ] {
                        let sel = self.color_popup_target == key;
                        if ui
                            .selectable_label(sel, RichText::new(lbl).size(10.5).strong())
                            .clicked()
                        {
                            self.color_popup_target = key.to_string();
                        }
                    }
                });
                ui.add_space(4.0);
                let mut cur_col = if self.color_popup_target == "all" {
                    self.color_for_arch("mandible")
                } else {
                    self.color_for_arch(&self.color_popup_target)
                };
                if theme::draw_dental_color_palette_controls(ui, &mut cur_col) {
                    if self.color_popup_target == "all" {
                        for k in ["mandible", "maxilla", "bite"] {
                            self.model_colors.insert(k.to_string(), cur_col);
                        }
                    } else {
                        self.model_colors
                            .insert(self.color_popup_target.clone(), cur_col);
                    }
                    // Si la malla tenía colores de vértice, desactivar el override RGB para ver el color elegido
                    self.show_scan_colors = false;
                    self.model_colors_dirty = true;
                }
                ui.add_space(4.0);
                ui.label(
                    RichText::new(tr(
                        "Tip: En Tema Claro, los tonos Yeso Oscuro, Grafito o Cobalto ofrecen excelente contraste.",
                        "Tip: In Light Theme, Dark Stone, Graphite, or Cobalt shades provide crisp contrast.",
                        "Dica: No Tema Claro, tons Gesso Escuro, Grafite ou Cobalto oferecem ótimo contraste.",
                    ))
                    .size(9.5)
                    .color(theme::text_muted()),
                );
                ui.add_space(4.0);
                if ui
                    .button(
                        RichText::new(tr(
                            "↺ Restaurar colores por defecto",
                            "↺ Restore default colors",
                            "↺ Restaurar cores padrão",
                        ))
                        .size(10.0),
                    )
                    .clicked()
                {
                    let def = crate::core::settings::AppSettings::default();
                    self.model_colors
                        .insert("mandible".to_string(), def.model_color_mandible);
                    self.model_colors
                        .insert("maxilla".to_string(), def.model_color_maxilla);
                    self.model_colors
                        .insert("bite".to_string(), def.model_color_bite);
                    self.model_colors_dirty = true;
                }
            });
            self.color_popup_open = popup_open;
        }

        // ==================================================================
        // ADVERTENCIA DE SEGURIDAD: Confirmar Reinicio de Modelo al Escaneo Original
        // ==================================================================
        if self.confirm_reset_model_open {
            let mut open = self.confirm_reset_model_open;
            let mut close_now = false;
            let active_lbl = if self.active_arch == "maxilla" {
                tr("Maxilar", "Maxilla", "Maxila")
            } else if self.active_arch == "bite" {
                tr("Mordida", "Bite", "Mordida")
            } else {
                tr("Mandíbula", "Mandible", "Mandíbula")
            };
            let has_both = self.meshes.contains_key("mandible") && self.meshes.contains_key("maxilla");
            egui::Window::new(
                RichText::new(tr(
                    "⚠ Confirmar Reinicio de Modelo",
                    "⚠ Confirm Model Reset",
                    "⚠ Confirmar Reinício do Modelo",
                ))
                .strong()
                .color(Color32::from_rgb(0xFB, 0x71, 0x85)),
            )
            .id(egui::Id::new("v2_confirm_reset_model_modal"))
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
            .default_width(360.0)
            .show(ctx, |ui| {
                ui.label(
                    RichText::new(tr(
                        "¿Estás seguro de que deseas reiniciar el modelo al escaneo original?",
                        "Are you sure you want to reset the model back to the original raw scan?",
                        "Tem certeza de que deseja reiniciar o modelo para o escaneamento original?",
                    ))
                    .strong()
                    .size(12.0),
                );
                ui.add_space(4.0);
                ui.label(
                    RichText::new(tr(
                        "Se eliminarán los recortes 3D, esculpidos, zócalo/hollow y ajustes de oclusión realizados en el modelo seleccionado, sin necesidad de volver a crear el caso.",
                        "All 3D trims, sculpting, solid/hollow base, and occlusal adjustments on the selected model will be discarded without having to recreate the case.",
                        "Todos os recortes 3D, esculturas, base/hollow e ajustes de oclusão serão descartados sem precisar recriar o caso.",
                    ))
                    .size(10.5)
                    .color(theme::text_muted()),
                );
                ui.add_space(10.0);
                ui.horizontal_wrapped(|ui| {
                    if theme::danger_button(
                        ui,
                        &format!(
                            "↺ {} ({})",
                            tr("Reiniciar solo", "Reset only", "Reiniciar só"),
                            active_lbl
                        ),
                    )
                    .clicked()
                    {
                        if self.reset_models_to_raw(false, case, case_manager) {
                            action = ViewerAction::StatusMessage(format!(
                                "✔ {}: {}.",
                                tr("Modelo reiniciado al escaneo original", "Model reset to original scan", "Modelo reiniciado ao escaneamento original"),
                                active_lbl
                            ));
                        }
                        close_now = true;
                    }
                    if has_both
                        && theme::danger_button(
                            ui,
                            tr("↺ Reiniciar ambos modelos", "↺ Reset both models", "↺ Reiniciar ambos modelos"),
                        )
                        .clicked()
                    {
                        if self.reset_models_to_raw(true, case, case_manager) {
                            action = ViewerAction::StatusMessage(
                                tr(
                                    "✔ Ambos modelos (Maxilar y Mandíbula) reiniciados al escaneo original.",
                                    "✔ Both models (Maxilla & Mandible) reset to original raw scans.",
                                    "✔ Ambos os modelos (Maxila e Mandíbula) reiniciados ao escaneamento original.",
                                )
                                .to_string(),
                            );
                        }
                        close_now = true;
                    }
                    if ui.button(tr("Cancelar", "Cancel", "Cancelar")).clicked() {
                        close_now = true;
                    }
                });
            });
            self.confirm_reset_model_open = open && !close_now;
        }

        // Botones sutiles Undo / Redo en el centro inferior
        let (v2_undo, v2_redo) = theme::show_subtle_undo_redo_pill(
            ctx,
            "v2_undo_redo_pill",
            !self.undo_stack.is_empty(),
            !self.redo_stack.is_empty(),
            self.undo_stack.len(),
            self.redo_stack.len(),
        );
        if v2_undo && self.undo(case, case_manager) {
            action = ViewerAction::StatusMessage(
                tr("↺ Deshacer aplicado en Modelo 3D.", "↺ Undo applied in 3D Model.", "↺ Desfazer aplicado no Modelo 3D.").to_string(),
            );
        } else if v2_redo && self.redo(case, case_manager) {
            action = ViewerAction::StatusMessage(
                tr("↻ Rehacer aplicado en Modelo 3D.", "↻ Redo applied in 3D Model.", "↻ Refazer aplicado no Modelo 3D.").to_string(),
            );
        }

        // ==================================================================
        // BOTÓN FLOTANTE INFERIOR DERECHO: Continuar a Margen o Directo a Diseño (Wax-Up)
        // ==================================================================
        Area::new(egui::Id::new("v2_next_bar"))
            .anchor(Align2::RIGHT_BOTTOM, egui::vec2(-14.0, -34.0))
            .order(Order::Foreground)
            .show(ctx, |ui| {
                Frame::NONE
                    .fill(theme::floating_bar_fill())
                    .stroke(Stroke::new(1.5_f32, theme::accent_emerald()))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::same(6))
                    .show(ui, |ui| {
                        if waxup_only {
                            if theme::primary_button(
                                ui,
                                tr(
                                    "Continuar a 4. Diseño (Encerado)  →",
                                    "Continue to 4. Design (Wax-Up)  →",
                                    "Continuar para 4. Desenho (Wax-Up)  →",
                                ),
                            )
                            .clicked()
                            {
                                action = ViewerAction::ProceedToDesign;
                            }
                        } else if theme::primary_button(
                            ui,
                            tr(
                                "Continuar a Línea de Margen  →",
                                "Continue to Margin Line  →",
                                "Continuar para Linha de Margem  →",
                            ),
                        )
                        .clicked()
                        {
                            action = ViewerAction::ProceedToMargin;
                        }
                    });
            });

        // ==================================================================
        // INDICADOR FLOTANTE EN VIVO: Rueda animada y progreso sin congelar UI
        // ==================================================================
        if let Some(job) = &self.pending_base_job {
            let (pct, stage_txt) = job
                .progress
                .lock()
                .map(|g| g.clone())
                .unwrap_or_else(|_| (0.15, "Procesando modelo 3D...".to_string()));
            let elapsed = job.started_at.elapsed().as_secs_f32();
            let title_lbl = if job.is_hollow {
                tr(
                    "Trabajando en Modelo Hollow Imprimible...",
                    "Working on Printable Hollow Model...",
                    "Processando Modelo Oco Imprimível...",
                )
            } else {
                tr(
                    "Trabajando en Zócalo Sólido Imprimible...",
                    "Working on Printable Solid Base...",
                    "Processando Base Sólida Imprimível...",
                )
            };
            let hw = hardware_accel_info();
            Area::new(egui::Id::new("v2_base_busy_overlay"))
                .anchor(Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
                .order(Order::Foreground)
                .show(ctx, |ui| {
                    Frame::NONE
                        .fill(theme::floating_bar_fill())
                        .stroke(Stroke::new(1.8_f32, theme::accent_purple_bright()))
                        .corner_radius(CornerRadius::same(12))
                        .inner_margin(Margin::symmetric(18, 14))
                        .show(ui, |ui| {
                            ui.set_min_width(310.0);
                            ui.set_max_width(360.0);
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::Spinner::new()
                                        .size(26.0)
                                        .color(theme::accent_purple_bright()),
                                );
                                ui.add_space(6.0);
                                ui.vertical(|ui| {
                                    ui.label(
                                        RichText::new(title_lbl)
                                            .strong()
                                            .size(13.0)
                                            .color(theme::text_primary()),
                                    );
                                    ui.label(
                                        RichText::new(stage_txt)
                                            .size(10.8)
                                            .color(theme::text_muted()),
                                    );
                                });
                            });
                            ui.add_space(8.0);
                            ui.add(
                                egui::ProgressBar::new(pct.clamp(0.03, 1.0))
                                    .desired_height(8.0)
                                    .animate(true),
                            );
                            ui.add_space(5.0);
                            ui.horizontal(|ui| {
                                ui.label(
                                    RichText::new(hw.short_badge())
                                        .size(9.8)
                                        .color(theme::accent_emerald()),
                                );
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    ui.label(
                                        RichText::new(format!("{:.0}% · {:.1} s", pct * 100.0, elapsed))
                                            .size(9.8)
                                            .color(theme::accent_cyan()),
                                    );
                                });
                            });
                        });
                });
        }

        action
    }
}
