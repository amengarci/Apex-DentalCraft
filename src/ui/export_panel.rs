//! Módulo 5 (UI + Auditoría CAM): Fusión Watertight de Puentes, Modelos Imprimibles y Exportación STL / OBJ.

use crate::core::case_manager::{BridgeConnectorConfig, CaseManager, DentalCase};
use crate::core::i18n::tr;
use crate::core::scene_file::{
    self, ApexSceneFile, ApexSceneModels, ApexSceneRestoration, ApexSceneViewState,
    APEX_SCENE_EXTENSION, APEX_SCENE_FORMAT_ID, APEX_SCENE_FORMAT_VERSION,
};
use crate::geometry::connector::{
    ensure_pontic_closed, fuse_bridge_watertight, fuse_waxup_with_base_model_watertight,
    perforate_implant_screw_channel_watertight,
};
use crate::geometry::crown::{CrownDesigner, ReductionMode};
use crate::ui::bridge_sculpt_panel::{
    collect_group_connectors, is_final_bridge_up_to_date, resolve_unit_design_path,
    BridgeSculptPanelState,
};
use crate::geometry::mesh::{CamAudit, TriMeshData};
use crate::render::camera::OrbitCamera;
use crate::render::gl_renderer::{
    make_viewport_paint_callback, ColorMapKind, GlViewportRenderer, RenderLayerSpec,
};
use crate::theme::{self};
use egui::{Align2, Area, CornerRadius, Frame, Margin, Order, RichText, Sense, Stroke};
use glam::Vec3;
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

pub enum ExportAction {
    None,
    OpenInStlViewer,
    StatusMessage(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExportFormat {
    StlBinary,
    StlAscii,
    Obj,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExportPieceKind {
    Standard,
    WaxUpMockUpModel,
    WaxUpUnitsOnly,
}

#[derive(Clone)]
pub struct ExportPiece {
    pub kind: ExportPieceKind,
    pub label: String,
    pub file_tag: String,
    pub fdis: Vec<i32>,
    pub is_bridge: bool,
    pub connector_summary: Vec<String>,
    pub mesh: TriMeshData,
    pub rev: u64,
    pub audit: CamAudit,
}

pub struct ExportPanelState {
    pub camera: OrbitCamera,
    pub next_rev: u64,
    pub export_pieces: Vec<ExportPiece>,
    pub selected_piece_idx: usize,
    pub crown_mesh: Option<(TriMeshData, u64)>,
    pub prep_mesh: Option<(TriMeshData, u64)>,
    pub mandible_mesh: Option<(TriMeshData, u64)>,
    pub maxilla_mesh: Option<(TriMeshData, u64)>,
    pub bite_mesh: Option<(TriMeshData, u64)>,
    pub audit: CamAudit,

    pub isolated_crown: bool,
    pub show_mandible: bool,
    pub op_mandible: f32,
    pub show_maxilla: bool,
    pub op_maxilla: f32,
    pub show_restorations: bool,
    pub op_restorations: f32,
    pub show_wireframe: bool,
    pub show_scan_colors: bool,
    pub model_color_mandible: [f32; 3],
    pub model_color_maxilla: [f32; 3],
    pub format: ExportFormat,
    pub export_waxup_mockup: bool,
    pub export_waxup_units_only: bool,
    pub export_scene: bool,
    pub export_die_model: bool,
    pub export_report: bool,
    pub last_export_dir: Option<PathBuf>,
    pub last_export_msg: String,
}

impl Default for ExportPanelState {
    fn default() -> Self {
        Self {
            camera: OrbitCamera::default(),
            next_rev: 1,
            export_pieces: Vec::new(),
            selected_piece_idx: 0,
            crown_mesh: None,
            prep_mesh: None,
            mandible_mesh: None,
            maxilla_mesh: None,
            bite_mesh: None,
            audit: CamAudit::default(),
            isolated_crown: false,
            show_mandible: true,
            op_mandible: 1.0,
            show_maxilla: true,
            op_maxilla: 1.0,
            show_restorations: true,
            op_restorations: 1.0,
            show_wireframe: false,
            show_scan_colors: true,
            model_color_mandible: [0.94, 0.89, 0.81],
            model_color_maxilla: [0.85, 0.80, 0.89],
            format: ExportFormat::StlBinary,
            export_waxup_mockup: true,
            export_waxup_units_only: true,
            export_scene: true,
            export_die_model: true,
            export_report: true,
            last_export_dir: None,
            last_export_msg: String::new(),
        }
    }
}

impl ExportPanelState {
    pub fn apply_settings(&mut self, settings: &crate::core::settings::AppSettings) {
        self.camera.rotate_sensitivity = settings.camera_rotate_sensitivity;
        self.camera.zoom_sensitivity = settings.camera_zoom_sensitivity;
        self.camera.invert_zoom = settings.camera_invert_zoom;
        self.camera.nav_preset = settings.camera_nav_preset;
        self.camera.tablet_pen_alt_nav = settings.tablet_pen_alt_navigation;
        self.model_color_mandible = settings.model_color_mandible;
        self.model_color_maxilla = settings.model_color_maxilla;
        self.export_scene = settings.save_scene_enabled;
    }

    fn bump(&mut self) -> u64 {
        self.next_rev += 1;
        self.next_rev
    }

    fn sync_selected_piece(&mut self) {
        if self.export_pieces.is_empty() {
            self.selected_piece_idx = 0;
            self.crown_mesh = None;
            self.audit = CamAudit::default();
            return;
        }
        if self.selected_piece_idx >= self.export_pieces.len() {
            self.selected_piece_idx = 0;
        }
        let p = &self.export_pieces[self.selected_piece_idx];
        self.crown_mesh = Some((p.mesh.clone(), p.rev));
        self.audit = p.audit.clone();
    }

    pub fn frame_current_view(&mut self) {
        if self.isolated_crown {
            if let Some(piece) = self.export_pieces.get(self.selected_piece_idx) {
                let (pmn, pmx) = piece.mesh.bounds();
                self.camera.frame_bounds(pmn, pmx);
                return;
            }
        }
        let mut mn = Vec3::splat(f32::INFINITY);
        let mut mx = Vec3::splat(f32::NEG_INFINITY);
        let has_arch = self.mandible_mesh.is_some() || self.maxilla_mesh.is_some();
        if self.show_mandible {
            if let Some((m, _)) = &self.mandible_mesh {
                let (bmn, bmx) = m.bounds();
                mn = mn.min(bmn);
                mx = mx.max(bmx);
            }
        }
        if self.show_maxilla {
            if let Some((m, _)) = &self.maxilla_mesh {
                let (bmn, bmx) = m.bounds();
                mn = mn.min(bmn);
                mx = mx.max(bmx);
            }
        }
        if !has_arch {
            if let Some((prep, _)) = &self.prep_mesh {
                let (bmn, bmx) = prep.bounds();
                mn = mn.min(bmn);
                mx = mx.max(bmx);
            }
        }
        if self.show_restorations {
            for piece in &self.export_pieces {
                let (bmn, bmx) = piece.mesh.bounds();
                mn = mn.min(bmn);
                mx = mx.max(bmx);
            }
        }
        if mn.x.is_finite() {
            self.camera.frame_bounds(mn, mx);
        } else if let Some((prep, _)) = &self.prep_mesh {
            let (pmn, pmx) = prep.bounds();
            self.camera.frame_bounds(pmn, pmx);
        }
    }

    pub fn load_case(&mut self, case: &DentalCase, case_manager: &CaseManager) {
        self.export_pieces.clear();
        self.selected_piece_idx = 0;
        self.crown_mesh = None;
        self.audit = CamAudit::default();
        self.isolated_crown = false;
        self.show_mandible = true;
        self.op_mandible = 1.0;
        self.show_maxilla = true;
        self.op_maxilla = 1.0;
        self.show_restorations = true;
        self.op_restorations = 1.0;
        self.last_export_dir = None;
        self.last_export_msg.clear();

        if let Some(p) = case_manager.get_active_scan_path(case, &case.prep_arch) {
            if let Ok(m) = TriMeshData::load_from_path(&p) {
                let rev = self.bump();
                self.prep_mesh = Some((m, rev));
            } else {
                self.prep_mesh = None;
            }
        } else {
            self.prep_mesh = None;
        }

        self.mandible_mesh = case_manager
            .get_active_scan_path(case, "mandible")
            .and_then(|p| TriMeshData::load_from_path(&p).ok())
            .map(|m| {
                let rev = self.bump();
                (m, rev)
            });

        self.maxilla_mesh = case_manager
            .get_active_scan_path(case, "maxilla")
            .and_then(|p| TriMeshData::load_from_path(&p).ok())
            .map(|m| {
                let rev = self.bump();
                (m, rev)
            });

        self.bite_mesh = case_manager
            .get_active_scan_path(case, "bite")
            .and_then(|p| TriMeshData::load_from_path(&p).ok())
            .map(|m| {
                let rev = self.bump();
                (m, rev)
            });

        let mut groups = case.connected_bridge_groups();
        if groups.is_empty() {
            groups.push(vec![case.tooth_number]);
        }

        let arch_axis = Vec3::from_array(case.insertion_axis);
        let case_dir = case_manager.get_case_dir(&case.case_id);
        let design_dir = case_dir.join("design");

        // 1. Diagnostic Wax-Up workflow: build BOTH Mock-Up Fused Model & Wax-Up Units Only deliverables
        let waxup_fdis: Vec<i32> = case
            .restorations
            .iter()
            .filter(|(_, u)| u.is_diagnostic_waxup())
            .map(|(&f, _)| f)
            .collect();
        if !waxup_fdis.is_empty() {
            let mut wax_meshes: Vec<TriMeshData> = Vec::new();
            let mut loaded_wax_fdis: Vec<i32> = Vec::new();
            for &fdi in &waxup_fdis {
                if let Some(path) = resolve_unit_design_path(case, case_manager, fdi) {
                    if let Ok(m) = TriMeshData::load_from_path(&path) {
                        if !m.is_empty() {
                            wax_meshes.push(ensure_pontic_closed(&m));
                            loaded_wax_fdis.push(fdi);
                        }
                    }
                }
            }
            if !wax_meshes.is_empty() {
                let fdi_span_lbl = if loaded_wax_fdis.len() > 2 {
                    format!(
                        "#{}–#{}",
                        loaded_wax_fdis.first().unwrap(),
                        loaded_wax_fdis.last().unwrap()
                    )
                } else {
                    loaded_wax_fdis
                        .iter()
                        .map(|d| format!("#{}", d))
                        .collect::<Vec<_>>()
                        .join(",")
                };

                if let Some((base_arch, _)) = &self.prep_mesh {
                    let mockup_mesh = fuse_waxup_with_base_model_watertight(
                        base_arch,
                        &wax_meshes,
                        case.prep_arch == "maxilla",
                    );
                    if !mockup_mesh.is_empty() {
                        let audit = mockup_mesh.inspect_cam();
                        let rev = self.bump();
                        self.export_pieces.push(ExportPiece {
                            kind: ExportPieceKind::WaxUpMockUpModel,
                            label: format!(
                                "{} ({})",
                                tr("Mock-Up Fusionado", "Fused Mock-Up Model", "Mock-Up Fusionado"),
                                fdi_span_lbl
                            ),
                            file_tag: "MockUp_Modelo_Fusionado".to_string(),
                            fdis: loaded_wax_fdis.clone(),
                            is_bridge: false,
                            connector_summary: Vec::new(),
                            mesh: mockup_mesh,
                            rev,
                            audit,
                        });
                    }
                }

                let mut wax_only = TriMeshData::default();
                for wm in &wax_meshes {
                    wax_only.merge_in_place(wm);
                }
                wax_only.compute_normals();
                if !wax_only.is_empty() {
                    let audit = wax_only.inspect_cam();
                    let rev = self.bump();
                    self.export_pieces.push(ExportPiece {
                        kind: ExportPieceKind::WaxUpUnitsOnly,
                        label: format!(
                            "{} ({})",
                            tr("Solo Piezas Enceradas", "Wax-Up Units Only", "Somente Peças Enceradas"),
                            fdi_span_lbl
                        ),
                        file_tag: "Encerado_Solo_Piezas".to_string(),
                        fdis: loaded_wax_fdis,
                        is_bridge: false,
                        connector_summary: Vec::new(),
                        mesh: wax_only,
                        rev,
                        audit,
                    });
                }
            }
        }

        // 2. Standard Crowns, Bridges, Veneers & Inlays/Onlays
        for group in groups {
            let mut members: Vec<(i32, TriMeshData, bool)> = Vec::new();
            let mut member_paths: Vec<PathBuf> = Vec::new();
            for &fdi in &group {
                let is_wax = case
                    .restorations
                    .get(&fdi)
                    .map(|u| u.is_diagnostic_waxup())
                    .unwrap_or(false);
                if is_wax {
                    continue;
                }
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

            if members.is_empty() {
                continue;
            }

            if members.len() >= 2 {
                let loaded_set: BTreeSet<i32> = members.iter().map(|(f, _, _)| *f).collect();
                let (group_cfgs, connector_summary) = collect_group_connectors(case, &loaded_set);

                let fdis: Vec<i32> = members.iter().map(|(f, _, _)| *f).collect();
                let fdi_tag = fdis
                    .iter()
                    .map(|d| d.to_string())
                    .collect::<Vec<_>>()
                    .join("_");
                let fdi_label = fdis
                    .iter()
                    .map(|d| format!("#{}", d))
                    .collect::<Vec<_>>()
                    .join("–");

                let final_path = design_dir.join(format!("bridge_{}_final.stl", fdi_tag));
                let mut fused = if is_final_bridge_up_to_date(&final_path, &member_paths) {
                    TriMeshData::load_from_path(&final_path).unwrap_or_default()
                } else {
                    TriMeshData::default()
                };
                if fused.is_empty() {
                    let prep_col = self
                        .prep_mesh
                        .as_ref()
                        .and_then(|(pm, _)| crate::geometry::mesh::MeshCollider::from_mesh(pm));
                    for (fdi, m, is_p) in &mut members {
                        if !*is_p && m.is_external.iter().all(|&b| b) {
                            if let Some(u) = case.restorations.get(fdi) {
                                if u.margin_points.len() >= 4 {
                                    let mpts: Vec<Vec3> = u.margin_points.iter().map(|p| Vec3::from_array(*p)).collect();
                                    BridgeSculptPanelState::classify_bridge_external_vertices_with_col(
                                        m,
                                        prep_col.as_ref(),
                                        &[mpts],
                                    );
                                }
                            }
                        }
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
                    fused = fuse_bridge_watertight(&members, &conn_refs);
                    if !fused.is_empty() {
                        let _ = std::fs::create_dir_all(&design_dir);
                        let _ = fused.save_stl_binary(&design_dir.join(format!("bridge_{}.stl", fdi_tag)));
                    }
                }
                if fused.is_empty() {
                    continue;
                }

                let mut full_summary = connector_summary;
                for &cfdi in &fdis {
                    if let Some(u) = case.restorations.get(&cfdi) {
                        if u.is_implant_crown() {
                            let (orig, dir, rad) =
                                u.compute_chimney_origin_and_axis(Some(fused.center().to_array()));
                            fused = perforate_implant_screw_channel_watertight(
                                &fused,
                                Vec3::from_array(orig),
                                Vec3::from_array(dir),
                                rad,
                            );
                            full_summary.push(format!(
                                "#{} • {}: Ø {:.2} mm",
                                cfdi,
                                tr(
                                    "Chimenea de acceso al tornillo",
                                    "Screw access channel",
                                    "Chaminé de acesso ao parafuso"
                                ),
                                u.implant_config.chimney_diameter_mm
                            ));
                        }
                    }
                }

                let audit = fused.inspect_cam();
                let rev = self.bump();
                self.export_pieces.push(ExportPiece {
                    kind: ExportPieceKind::Standard,
                    label: format!("{} {}", tr("Puente", "Bridge", "Ponte"), fdi_label),
                    file_tag: format!("Puente_FDI{}", fdi_tag),
                    fdis,
                    is_bridge: true,
                    connector_summary: full_summary,
                    mesh: fused,
                    rev,
                    audit,
                });
            } else {
                let (fdi, mut mesh, _is_p) = members.into_iter().next().unwrap();
                let mut implant_summary = Vec::new();
                let mut label = format!("{} #{}", tr("Corona", "Crown", "Coroa"), fdi);
                let mut file_tag = format!("FDI{}_Corona", fdi);
                if let Some(u) = case.restorations.get(&fdi) {
                    if u.is_cutback() || u.is_anatomical_core() {
                        let free_path = design_dir.join(format!("freedesign_{}_final.stl", fdi));
                        if is_final_bridge_up_to_date(&free_path, &member_paths) {
                            if let Ok(refined) = TriMeshData::load_from_path(&free_path) {
                                if !refined.is_empty() {
                                    mesh = refined;
                                }
                            }
                        } else {
                            let prep_col = self
                                .prep_mesh
                                .as_ref()
                                .and_then(|(pm, _)| crate::geometry::mesh::MeshCollider::from_mesh(pm));
                            let mpts: Vec<Vec3> =
                                u.margin_points.iter().map(|p| Vec3::from_array(*p)).collect();
                            let u_ax = Vec3::from_array(u.insertion_axis);
                            if mpts.len() >= 4 {
                                BridgeSculptPanelState::classify_bridge_external_vertices_with_col_and_axes(
                                    &mut mesh,
                                    prep_col.as_ref(),
                                    &[(mpts.clone(), Some(u_ax))],
                                );
                            }
                            let mode = if u.is_anatomical_core() {
                                ReductionMode::AnatomicalCore {
                                    depth_mm: u.core_reduction_mm,
                                    smooth_strength: u.core_smooth_strength,
                                }
                            } else {
                                ReductionMode::AnteriorCutback {
                                    depth_mm: u.cutback_depth_mm,
                                    lingual_collar_mm: u.cutback_lingual_collar_mm,
                                    is_upper: matches!(fdi / 10, 1 | 2),
                                    fdi,
                                }
                            };
                            mesh = CrownDesigner::apply_anatomical_reduction(
                                &mesh,
                                prep_col.as_ref(),
                                &mpts,
                                u_ax,
                                u.design_params.min_thickness_mm,
                                mode,
                            );
                        }
                        if u.is_anatomical_core() {
                            label = format!(
                                "{} #{}",
                                tr("Núcleo Anatómico", "Anatomical Core", "Núcleo Anatômico"),
                                fdi
                            );
                            file_tag = format!("FDI{}_Nucleo_Anatomico", fdi);
                            implant_summary.push(format!(
                                "#{} • 🧬 {}: -{:.2} mm",
                                fdi,
                                tr("Núcleo Anatómico", "Anatomical Core", "Núcleo Anatômico"),
                                u.core_reduction_mm
                            ));
                        } else {
                            label = format!("{} #{}", tr("Corona Cutback", "Cutback Crown", "Coroa Cutback"), fdi);
                            file_tag = format!("FDI{}_Corona_Cutback", fdi);
                            implant_summary.push(format!(
                                "#{} • ✂ Cutback: -{:.2} mm",
                                fdi, u.cutback_depth_mm
                            ));
                        }
                    }
                    if u.is_implant_crown() {
                        let (orig, dir, rad) =
                            u.compute_chimney_origin_and_axis(Some(mesh.center().to_array()));
                        mesh = perforate_implant_screw_channel_watertight(
                            &mesh,
                            Vec3::from_array(orig),
                            Vec3::from_array(dir),
                            rad,
                        );
                        label = format!(
                            "{} #{}",
                            tr("Corona sobre Implante", "Implant Crown", "Coroa sobre Implante"),
                            fdi
                        );
                        file_tag = format!("FDI{}_Corona_Implante", fdi);
                        implant_summary.push(format!(
                            "#{} • {}: Ø {:.2} mm",
                            fdi,
                            tr(
                                "Chimenea de acceso al tornillo",
                                "Screw access channel",
                                "Chaminé de acesso ao parafuso"
                            ),
                            u.implant_config.chimney_diameter_mm
                        ));
                    }
                }
                let audit = mesh.inspect_cam();
                let rev = self.bump();
                self.export_pieces.push(ExportPiece {
                    kind: ExportPieceKind::Standard,
                    label,
                    file_tag,
                    fdis: vec![fdi],
                    is_bridge: false,
                    connector_summary: implant_summary,
                    mesh,
                    rev,
                    audit,
                });
            }
        }

        self.sync_selected_piece();
        self.frame_current_view();
    }

    fn save_mesh_in_format(&self, mesh: &TriMeshData, path: &Path) -> Result<(), String> {
        match self.format {
            ExportFormat::StlBinary => mesh.save_stl_binary(path),
            ExportFormat::StlAscii => mesh.save_stl_ascii(path),
            ExportFormat::Obj => mesh.save_obj(path),
        }
    }

    pub fn save_scene_snapshot_to_dir(
        &mut self,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        out_dir: &Path,
    ) -> Result<PathBuf, String> {
        self.load_case(case, case_manager);
        let prev_export_scene = self.export_scene;
        self.export_scene = true;
        let res = self.export_bundle_to_dir(case, case_manager, out_dir);
        self.export_scene = prev_export_scene;
        res
    }

    pub fn export_bundle_to_dir(
        &mut self,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        out_dir: &Path,
    ) -> Result<PathBuf, String> {
        if self.export_pieces.is_empty() && !self.export_scene {
            return Err(tr(
                "No hay restauraciones diseñadas para exportar.",
                "No designed restorations to export.",
                "Não há restaurações desenhadas para exportar.",
            )
            .to_string());
        }
        std::fs::create_dir_all(out_dir).map_err(|e| {
            format!("No se pudo crear carpeta de exportación '{}': {}", out_dir.display(), e)
        })?;

        let safe_p_raw: String = case
            .patient_name
            .chars()
            .map(|c| if c.is_alphanumeric() { c } else { '_' })
            .collect();
        let safe_p = safe_p_raw.trim_matches('_');
        let safe_p = if safe_p.is_empty() { "Paciente" } else { safe_p };
        let stem = format!("ApexDentalCraft_{}", safe_p);
        let ext = match self.format {
            ExportFormat::Obj => "obj",
            _ => "stl",
        };

        // 1. Exportar cada restauración / puente / entregable Wax-Up seleccionado
        let mut exported_records: Vec<(String, String)> = Vec::new();
        let mut restorations_meta: Vec<ApexSceneRestoration> = Vec::new();
        let mut first_mesh_path: Option<PathBuf> = None;
        let mut mockup_fused_fname: Option<String> = None;
        let mut waxup_only_fname: Option<String> = None;

        let any_wax_toggle = self.export_waxup_mockup || self.export_waxup_units_only;
        for (p_idx, piece) in self.export_pieces.iter().enumerate() {
            let include_piece = match piece.kind {
                ExportPieceKind::Standard => true,
                ExportPieceKind::WaxUpMockUpModel => {
                    self.export_waxup_mockup || (!any_wax_toggle && p_idx == self.selected_piece_idx)
                }
                ExportPieceKind::WaxUpUnitsOnly => {
                    self.export_waxup_units_only || (!any_wax_toggle && p_idx == self.selected_piece_idx)
                }
            };
            if !include_piece {
                continue;
            }
            let fname = format!("{}_{}.{}", stem, piece.file_tag, ext);
            let piece_path = out_dir.join(&fname);
            self.save_mesh_in_format(&piece.mesh, &piece_path)?;
            if piece.kind == ExportPieceKind::WaxUpMockUpModel {
                mockup_fused_fname = Some(fname.clone());
            } else if piece.kind == ExportPieceKind::WaxUpUnitsOnly {
                waxup_only_fname = Some(fname.clone());
            }
            exported_records.push((piece.label.clone(), fname.clone()));
            restorations_meta.push(ApexSceneRestoration {
                label: piece.label.clone(),
                file_name: fname,
                fdis: piece.fdis.clone(),
                is_bridge: piece.is_bridge,
                connector_summary: piece.connector_summary.clone(),
                watertight: piece.audit.watertight,
                n_faces: piece.audit.n_faces,
                volume_mm3: piece.audit.volume_mm3,
            });
            if first_mesh_path.is_none() {
                first_mesh_path = Some(piece_path);
            }
        }

        // 2. Exportar STL de Muñón (Modelo de Trabajo), Antagonista y Mordida
        let die_arch = if case.prep_arch == "maxilla" {
            "maxilla"
        } else {
            "mandible"
        };
        let ant_arch = case.get_antagonist_arch();
        let mut models_meta = ApexSceneModels {
            die_model: None,
            die_arch: die_arch.to_string(),
            antagonist_model: None,
            antagonist_arch: ant_arch.to_string(),
            bite_model: None,
            trimmed_die_model: None,
            trimmed_antagonist_model: None,
        };
        let mut exported_models: Vec<String> = Vec::new();

        if self.export_die_model {
            let die_mesh_opt = self.prep_mesh.as_ref().map(|(m, _)| m).or_else(|| {
                if die_arch == "maxilla" {
                    self.maxilla_mesh.as_ref().map(|(m, _)| m)
                } else {
                    self.mandible_mesh.as_ref().map(|(m, _)| m)
                }
            });
            if let Some(die_mesh) = die_mesh_opt {
                let arch_tag = if die_arch == "maxilla" { "Maxilar" } else { "Mandibula" };
                let fname = format!("{}_Munon_{}.{}", stem, arch_tag, ext);
                self.save_mesh_in_format(die_mesh, &out_dir.join(&fname))?;
                let au = die_mesh.inspect_cam();
                exported_models.push(format!(
                    "Muñón / Modelo de Trabajo {} ({} — {} tris, {})",
                    arch_tag,
                    fname,
                    au.n_faces,
                    if au.watertight { "Watertight" } else { "Abierto" }
                ));
                models_meta.die_model = Some(fname);
            }

            let ant_mesh_opt = if ant_arch == "maxilla" {
                self.maxilla_mesh.as_ref().map(|(m, _)| m)
            } else {
                self.mandible_mesh.as_ref().map(|(m, _)| m)
            };
            if let Some(ant_mesh) = ant_mesh_opt {
                let arch_tag = if ant_arch == "maxilla" { "Maxilar" } else { "Mandibula" };
                let fname = format!("{}_Antagonista_{}.{}", stem, arch_tag, ext);
                self.save_mesh_in_format(ant_mesh, &out_dir.join(&fname))?;
                let au = ant_mesh.inspect_cam();
                exported_models.push(format!(
                    "Antagonista {} ({} — {} tris, {})",
                    arch_tag,
                    fname,
                    au.n_faces,
                    if au.watertight { "Watertight" } else { "Abierto" }
                ));
                models_meta.antagonist_model = Some(fname);
            }

            if let Some((bite_mesh, _)) = &self.bite_mesh {
                let fname = format!("{}_Mordida.{}", stem, ext);
                self.save_mesh_in_format(bite_mesh, &out_dir.join(&fname))?;
                exported_models.push(format!("Mordida ({})", fname));
                models_meta.bite_model = Some(fname);
            }
        }

        // 3. Guardar mallas unitarias individuales (para reabrir puentes editables en Módulo 4) y escena .apexscene
        let mut scene_fname_opt: Option<String> = None;
        let mut primary_path = first_mesh_path.unwrap_or_else(|| out_dir.to_path_buf());
        if self.export_scene {
            let mut unit_designs: BTreeMap<i32, String> = BTreeMap::new();
            let units_dir = out_dir.join("unidades");
            let case_dir = case_manager.get_case_dir(&case.case_id);
            // Si el caso posee versión recortada sin zócalo/hollow para diseño, preservarla también en unidades/
            if let Some(Some(t_rel)) = case.scans_trimmed.get(die_arch) {
                let src_t = case_dir.join(t_rel);
                if src_t.is_file() {
                    let _ = std::fs::create_dir_all(&units_dir);
                    let t_ext = src_t
                        .extension()
                        .and_then(|s| s.to_str())
                        .unwrap_or("stl")
                        .to_ascii_lowercase();
                    let dst_rel = format!("unidades/trimmed_{}.{}", die_arch, t_ext);
                    if std::fs::copy(&src_t, out_dir.join(&dst_rel)).is_ok() {
                        models_meta.trimmed_die_model = Some(dst_rel);
                    }
                }
            }
            if let Some(Some(t_rel)) = case.scans_trimmed.get(ant_arch) {
                let src_t = case_dir.join(t_rel);
                if src_t.is_file() {
                    let _ = std::fs::create_dir_all(&units_dir);
                    let t_ext = src_t
                        .extension()
                        .and_then(|s| s.to_str())
                        .unwrap_or("stl")
                        .to_ascii_lowercase();
                    let dst_rel = format!("unidades/trimmed_{}.{}", ant_arch, t_ext);
                    if std::fs::copy(&src_t, out_dir.join(&dst_rel)).is_ok() {
                        models_meta.trimmed_antagonist_model = Some(dst_rel);
                    }
                }
            }
            for &fdi in case.restorations.keys() {
                if let Some(src) = resolve_unit_design_path(case, case_manager, fdi) {
                    if src.is_file() {
                        let _ = std::fs::create_dir_all(&units_dir);
                        let rel = format!("unidades/unit_FDI{}.stl", fdi);
                        let dst = out_dir.join(&rel);
                        let is_stl = src
                            .extension()
                            .and_then(|s| s.to_str())
                            .map(|e| e.eq_ignore_ascii_case("stl"))
                            .unwrap_or(false);
                        if is_stl {
                            if std::fs::copy(&src, &dst).is_ok() {
                                unit_designs.insert(fdi, rel);
                            }
                        } else if let Ok(m) = TriMeshData::load_from_path(&src) {
                            if m.save_stl_binary(&dst).is_ok() {
                                unit_designs.insert(fdi, rel);
                            }
                        }
                    }
                }
            }

            case.sync_active_to_unit();
            let unit_insertion_axes: BTreeMap<i32, [f32; 3]> = case
                .restorations
                .iter()
                .map(|(&fdi, u)| (fdi, u.insertion_axis))
                .collect();
            let scene_fname = format!("{}.{}", stem, APEX_SCENE_EXTENSION);
            let scene_path = out_dir.join(&scene_fname);
            let scene = ApexSceneFile {
                format: APEX_SCENE_FORMAT_ID.to_string(),
                version: APEX_SCENE_FORMAT_VERSION,
                application: "APEX DENTALCRAFT".to_string(),
                exported_at: chrono::Local::now().format("%Y-%m-%dT%H:%M:%S").to_string(),
                case_data: case.clone(),
                models: models_meta.clone(),
                restorations: restorations_meta,
                unit_designs,
                unit_insertion_axes,
                waxup_config: if case.has_diagnostic_waxup() {
                    Some(case.waxup_config.clone())
                } else {
                    None
                },
                occlusion_config: Some(case.occlusion_config.clone()),
                mockup_fused_model: mockup_fused_fname,
                waxup_only_model: waxup_only_fname,
                view_state: ApexSceneViewState {
                    camera_target: self.camera.target.to_array(),
                    camera_orientation: self.camera.orientation.to_array(),
                    camera_distance: self.camera.distance,
                    isolated_crown: self.isolated_crown,
                },
            };
            scene_file::save_apex_scene(&scene_path, &scene)?;
            scene_fname_opt = Some(scene_fname);
            primary_path = scene_path;
        }

        // 4. Ficha técnica .txt
        if self.export_report {
            let report_path = out_dir.join(format!("{}_FichaOrden_ApexDentalCraft.txt", stem));
            let p = &case.design_params;
            let mut pieces_txt = String::new();
            for (idx, piece) in self.export_pieces.iter().enumerate() {
                let fname = exported_records
                    .get(idx)
                    .map(|(_, f)| f.as_str())
                    .unwrap_or("");
                let status = if piece.audit.watertight {
                    "SÍ (2-Manifold Cerrado)"
                } else {
                    "VERIFICAR"
                };
                pieces_txt.push_str(&format!(
                    "\n- {} -> Archivo: {}\n  Watertight CAM: {} | Tris: {} | Pliegues: {} | Volumen: {:.2} mm³\n",
                    piece.label, fname, status, piece.audit.n_faces, piece.audit.folded_edges, piece.audit.volume_mm3
                ));
                if !piece.connector_summary.is_empty() {
                    let lbl = if piece.is_bridge {
                        "Conectores / Acceso"
                    } else {
                        "Acceso sobre Implante"
                    };
                    pieces_txt.push_str(&format!(
                        "  {}: {}\n",
                        lbl,
                        piece.connector_summary.join(" ; ")
                    ));
                }
            }
            let models_txt = if exported_models.is_empty() {
                "No exportados".to_string()
            } else {
                exported_models.join("\n                   ")
            };
            let scene_txt = scene_fname_opt
                .as_deref()
                .unwrap_or("No exportada");
            let report = format!(
                "============================================================\n\
                 APEX DENTAL LAB — FICHA TÉCNICA DE PRODUCCIÓN\n\
                 Generado por APEX DENTALCRAFT (Offline)\n\
                 ============================================================\n\
                 ID de Caso       : {}\n\
                 Carpeta Export   : {}\n\
                 Escena Guardada  : {}\n\
                 Paciente         : {}\n\
                 Odontólogo       : {}\n\
                 Orden Completa   : {}\n\
                 Color VITA       : {}\n\
                 Librería Usada   : {}\n\
                 Espacio Cemento  : {:.3} mm ({:.0} µm)\n\
                 Sellado Marginal : {:.3} mm ({:.0} µm)\n\
                 Grosor Mínimo    : {:.2} mm\n\
                 Modelos Trabajo  : {}\n\
                 Notas            : {}\n\
                 ------------------------------------------------------------\n\
                 PIEZAS Y PUENTES EXPORTADOS:{}\n",
                case.case_id,
                out_dir.display(),
                scene_txt,
                case.patient_name,
                case.doctor_name,
                case.format_order_summary(),
                case.shade,
                p.library_id,
                p.cement_gap_mm,
                p.cement_gap_mm * 1000.0,
                p.marginal_gap_mm,
                p.marginal_gap_mm * 1000.0,
                p.min_thickness_mm,
                models_txt,
                case.notes,
                pieces_txt,
            );
            std::fs::write(&report_path, report).map_err(|e| e.to_string())?;
        }

        case.last_export_path = Some(primary_path.to_string_lossy().to_string());
        self.last_export_dir = Some(out_dir.to_path_buf());
        let mut parts_summary: Vec<String> = Vec::new();
        if let Some(sf) = &scene_fname_opt {
            parts_summary.push(format!("Escena: {}", sf));
        }
        parts_summary.push(format!("{} pieza(s) {}", exported_records.len(), ext.to_uppercase()));
        if models_meta.die_model.is_some() {
            parts_summary.push("Muñón".to_string());
        }
        if models_meta.antagonist_model.is_some() {
            parts_summary.push("Antagonista".to_string());
        }
        self.last_export_msg = format!(
            "✔ Exportado en:\n{}\nContenido: {}",
            out_dir.display(),
            parts_summary.join(" • ")
        );
        let _ = case_manager.save_case(case);
        Ok(primary_path)
    }

    pub fn ui(
        &mut self,
        ctx: &egui::Context,
        case: &mut DentalCase,
        case_manager: &CaseManager,
        renderer: &Arc<Mutex<GlViewportRenderer>>,
    ) -> ExportAction {
        let mut action = ExportAction::None;

        // ==================================================================
        // VISOR 3D DE INSPECCIÓN PRE-FRESADO (PANTALLA COMPLETA, SIN BARRA LATERAL)
        // ==================================================================
        egui::CentralPanel::default()
            .frame(Frame::NONE.fill(theme::bg_deep()))
            .show(ctx, |ui| {
                let rect = ui.available_rect_before_wrap();
                let resp = ui.allocate_rect(rect, Sense::click_and_drag());
                self.camera.handle_navigation_input(&resp, ui, rect, true);

                let mut layers = Vec::new();
                if let Ok(mut guard) = renderer.lock() {
                    if !self.isolated_crown {
                        let selected_is_mockup = self
                            .export_pieces
                            .get(self.selected_piece_idx)
                            .map(|p| p.kind == ExportPieceKind::WaxUpMockUpModel)
                            .unwrap_or(false);
                        let mut rendered_any_arch = false;
                        if self.show_mandible && !(selected_is_mockup && case.prep_arch == "mandible") {
                            if let Some((mand, rev)) = &self.mandible_mesh {
                                let (gk, cmap, sp) = RenderLayerSpec::solid_or_mesh_color(
                                    "e5_mand",
                                    *rev,
                                    mand,
                                    self.model_color_mandible,
                                    self.op_mandible,
                                    self.show_scan_colors,
                                );
                                guard.ensure_mesh_uploaded(&gk, *rev, mand, cmap);
                                layers.push(sp);
                                rendered_any_arch = true;
                            }
                        }
                        if self.show_maxilla && !(selected_is_mockup && case.prep_arch == "maxilla") {
                            if let Some((max, rev)) = &self.maxilla_mesh {
                                let (gk, cmap, sp) = RenderLayerSpec::solid_or_mesh_color(
                                    "e5_max",
                                    *rev,
                                    max,
                                    self.model_color_maxilla,
                                    self.op_maxilla,
                                    self.show_scan_colors,
                                );
                                guard.ensure_mesh_uploaded(&gk, *rev, max, cmap);
                                layers.push(sp);
                                rendered_any_arch = true;
                            }
                        }
                        if !rendered_any_arch && !selected_is_mockup {
                            if let Some((prep, rev)) = &self.prep_mesh {
                                let prep_tint = if case.prep_arch == "maxilla" {
                                    self.model_color_maxilla
                                } else {
                                    self.model_color_mandible
                                };
                                let (gk, cmap, sp) = RenderLayerSpec::solid_or_mesh_color(
                                    "e5_prep",
                                    *rev,
                                    prep,
                                    prep_tint,
                                    1.0,
                                    self.show_scan_colors,
                                );
                                guard.ensure_mesh_uploaded(&gk, *rev, prep, cmap);
                                layers.push(sp);
                            }
                        }

                        if self.show_restorations {
                            for (idx, piece) in self.export_pieces.iter().enumerate() {
                                if selected_is_mockup && piece.kind == ExportPieceKind::WaxUpUnitsOnly {
                                    continue;
                                }
                                if !selected_is_mockup && piece.kind == ExportPieceKind::WaxUpMockUpModel {
                                    continue;
                                }
                                let id = format!("e5_piece_{}", idx);
                                guard.ensure_mesh_uploaded(&id, piece.rev, &piece.mesh, ColorMapKind::Solid);
                                let col = if idx == self.selected_piece_idx {
                                    [0.97, 0.93, 0.82]
                                } else {
                                    [0.91, 0.88, 0.81]
                                };
                                let mut sp = RenderLayerSpec::solid(&id, piece.rev, col, self.op_restorations);
                                sp.specular = 0.62;
                                sp.shininess = 42.0;
                                sp.wireframe = self.show_wireframe && idx == self.selected_piece_idx;
                                layers.push(sp);
                            }
                        }
                    } else if let Some(piece) = self.export_pieces.get(self.selected_piece_idx) {
                        let id = format!("e5_iso_{}", self.selected_piece_idx);
                        guard.ensure_mesh_uploaded(&id, piece.rev, &piece.mesh, ColorMapKind::Solid);
                        let mut sp = RenderLayerSpec::solid(&id, piece.rev, [0.95, 0.92, 0.83], 1.0);
                        sp.specular = 0.62;
                        sp.shininess = 42.0;
                        sp.wireframe = self.show_wireframe;
                        layers.push(sp);
                    }
                }

                ui.painter().add(make_viewport_paint_callback(
                    Arc::clone(renderer),
                    rect,
                    &self.camera,
                    layers,
                    None,
                ));
            });

        // Centered camera preset pill in Module 6
        Area::new(egui::Id::new("e5_cam_bar"))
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
                            if ui.button(tr("Oclusal (+Z)", "Occlusal (+Z)", "Oclusal (+Z)")).clicked() { self.camera.set_view_occlusal_top(); }
                            if ui.button("Intaglio (-Z)").clicked() { self.camera.set_view_occlusal_bottom(); }
                            if ui.button(tr("Vestibular", "Buccal", "Vestibular")).clicked() { self.camera.set_view_frontal(); }
                            if ui.button("Lingual").clicked() { self.camera.set_view_lingual(); }
                            if ui.button(tr("Isométrica", "Isometric", "Isométrica")).clicked() { self.camera.set_view_isometric(); }
                            if ui.button(tr("Centrar", "Center", "Centralizar")).clicked() {
                                self.frame_current_view();
                            }
                        });
                    });
            });

        // ==================================================================
        // FLOATING COLLAPSIBLE PANELS: Order/Audit, Inspection & Export
        // ==================================================================
        theme::show_cad_window(
            ctx,
            "export",
            "export_win_order_audit",
            tr("1. Ficha y Auditoría CAM", "1. Order & CAM Audit", "1. Ficha e Auditoria CAM"),
            theme::DockSide::Left,
            0,
            true,
            |ui| {
                let p = &case.design_params;
                ui.label(
                    RichText::new(tr("Ficha de Orden — Apex Dental Lab", "Order Sheet — Apex Dental Lab", "Ficha da Ordem — Apex Dental Lab"))
                        .strong()
                        .size(11.5)
                        .color(theme::text_primary()),
                );
                ui.label(RichText::new(format!("{}: {}", tr("Paciente", "Patient", "Paciente"), case.patient_name)).size(11.0));
                ui.label(
                    RichText::new(format!(
                        "{}: {}",
                        tr("Odontólogo", "Doctor", "Dentista"),
                        if case.doctor_name.is_empty() { tr("No especificado", "Not specified", "Não especificado") } else { &case.doctor_name }
                    ))
                    .size(11.0),
                );
                ui.label(RichText::new(format!("{}: #{} ({})", tr("Pieza Activa", "Active Unit", "Dente Ativo"), case.tooth_number, case.shade)).size(11.0));
                ui.add(egui::Label::new(RichText::new(format!("{}: {}", tr("Orden", "Order", "Ordem"), case.format_order_summary())).size(10.5).color(theme::text_muted())).wrap());
                ui.add(
                    egui::Label::new(
                        RichText::new(format!(
                            "{} {:.0} µm | {} {:.0} µm | {}. {:.2} mm",
                            tr("Cemento", "Cement", "Cimento"),
                            p.cement_gap_mm * 1000.0,
                            tr("Margen", "Margin", "Término"),
                            p.marginal_gap_mm * 1000.0,
                            tr("Espesor mín", "Min. wall", "Espessura mín"),
                            p.min_thickness_mm
                        ))
                        .size(10.5)
                        .color(theme::accent_emerald()),
                    )
                    .wrap(),
                );

                ui.separator();
                ui.label(
                    RichText::new(tr("Auditoría de Calidad CAM / 3D", "CAM / 3D Print Audit", "Auditoria de Qualidade CAM / 3D"))
                        .strong()
                        .size(11.5)
                        .color(theme::text_primary()),
                );

                if self.export_pieces.len() > 1 {
                    ui.label(
                        RichText::new(format!("{} ({}):", tr("Entregas CAM", "CAM Units", "Unidades CAM"), self.export_pieces.len()))
                            .size(10.5)
                            .color(theme::text_muted()),
                    );
                    let mut next_idx: Option<usize> = None;
                    ui.horizontal_wrapped(|ui| {
                        for (idx, piece) in self.export_pieces.iter().enumerate() {
                            let wt_icon = if piece.audit.watertight { "✔" } else { "⚠" };
                            let is_sel = self.selected_piece_idx == idx;
                            let lbl_col = if is_sel && theme::is_light() { egui::Color32::WHITE } else { theme::text_primary() };
                            if ui
                                .selectable_label(
                                    is_sel,
                                    RichText::new(format!("{} {}", wt_icon, piece.label)).size(10.5).color(lbl_col),
                                )
                                .clicked()
                            {
                                next_idx = Some(idx);
                            }
                        }
                    });
                    if let Some(i) = next_idx {
                        self.selected_piece_idx = i;
                        self.sync_selected_piece();
                    }
                    ui.separator();
                }

                if let Some(piece) = self.export_pieces.get(self.selected_piece_idx) {
                    let tag_type = match piece.kind {
                        ExportPieceKind::WaxUpMockUpModel => tr(
                            "MODELO MOCK-UP FUSIONADO (IMPRESIÓN 3D)",
                            "FUSED DIAGNOSTIC MOCK-UP MODEL (3D PRINT)",
                            "MODELO MOCK-UP FUSIONADO (IMPRESSÃO 3D)",
                        ),
                        ExportPieceKind::WaxUpUnitsOnly => tr(
                            "SOLO PIEZAS ENCERADAS (GEOMETRÍA WAX-UP)",
                            "WAX-UP UNITS ONLY (WAX GEOMETRY)",
                            "SOMENTE PEÇAS ENCERADAS (GEOMETRIA WAX-UP)",
                        ),
                        ExportPieceKind::Standard => {
                            if piece.is_bridge {
                                tr("PUENTE FUSIONADO (MALLA ÚNICA)", "FUSED BRIDGE (SINGLE SOLID)", "PONTE FUSIONADA (PEÇA ÚNICA)")
                            } else {
                                tr("RESTAURACIÓN INDIVIDUAL", "SINGLE RESTORATION", "RESTAURAÇÃO UNITÁRIA")
                            }
                        }
                    };
                    ui.add(egui::Label::new(RichText::new(format!("{} — {}", piece.label, tag_type)).size(10.5).strong().color(theme::accent_cyan())).wrap());

                    if !piece.connector_summary.is_empty() {
                        let sum_hdr = if piece.is_bridge {
                            tr("Conectores / Acceso:", "Connectors / Access:", "Conectores / Acesso:")
                        } else {
                            tr("Acceso sobre Implante:", "Implant Access:", "Acesso sobre Implante:")
                        };
                        ui.label(RichText::new(sum_hdr).size(10.0).color(theme::text_muted()));
                        for line in &piece.connector_summary {
                            ui.add(egui::Label::new(RichText::new(format!("• {}", line)).size(10.0).color(theme::accent_emerald())).wrap());
                        }
                    }
                }

                if self.audit.valid {
                    if self.audit.watertight {
                        ui.add(egui::Label::new(RichText::new(tr("✔ MALLA CERRADA (WATERTIGHT) — LISTA CAM", "✔ WATERTIGHT CLOSED MESH — CAM READY", "✔ MALHA FECHADA (WATERTIGHT) — PRONTA CAM")).strong().size(10.5).color(theme::accent_emerald())).wrap());
                    } else {
                        ui.add(
                            egui::Label::new(
                                RichText::new(format!("⚠ {} {} — {}", self.audit.open_edges, tr("aristas abiertas", "open edges", "arestas abertas"), tr("Verificar en slicer", "Check in slicer", "Verificar no slicer")))
                                    .strong()
                                    .size(10.5)
                                    .color(theme::accent_amber()),
                            )
                            .wrap(),
                        );
                    }
                    let vol_cm3 = self.audit.volume_mm3 / 1000.0;
                    ui.label(RichText::new(format!(
                        "• {}: {:.2} × {:.2} × {:.2} mm",
                        tr("Dim.", "Dims", "Dim."),
                        self.audit.dims_mm.x, self.audit.dims_mm.y, self.audit.dims_mm.z
                    )).size(10.5));
                    ui.label(RichText::new(format!("• {}: {:.1} mm³ ({:.3} cm³)", tr("Vol.", "Volume", "Vol."), self.audit.volume_mm3, vol_cm3)).size(10.5));
                    ui.add(egui::Label::new(RichText::new(format!(
                        "• {} Zr: {:.2}g | LiSi: {:.2}g | Res: {:.2}g",
                        tr("Masa est.", "Est. mass", "Massa est."),
                        vol_cm3 * 6.05,
                        vol_cm3 * 2.50,
                        vol_cm3 * 1.18
                    )).size(10.0)).wrap());
                    ui.label(RichText::new(format!(
                        "• {} vtx / {} tris | {}: {}",
                        self.audit.n_vertices, self.audit.n_faces,
                        tr("Pliegues", "Folds", "Dobras"),
                        self.audit.folded_edges
                    )).size(10.0).color(theme::text_muted()));
                } else {
                    ui.add(egui::Label::new(RichText::new(tr("⚠ Genera primero las restauraciones en el Módulo 4.", "⚠ Generate restoration(s) in Module 4 first.", "⚠ Gere primeiro as restaurações no Módulo 4.")).size(10.5).color(theme::accent_amber())).wrap());
                }
            },
        );

        theme::show_cad_window(
            ctx,
            "export",
            "export_win_inspect",
            tr("2. Inspección Pre-Fresado", "2. Pre-Milling Inspection", "2. Inspeção Pré-Fresagem"),
            theme::DockSide::Left,
            1,
            true,
            |ui| {
                if ui
                    .checkbox(
                        &mut self.isolated_crown,
                        tr(
                            "Aislar Pieza / Puente (Intaglio)",
                            "Isolate Selected Unit / Bridge",
                            "Isolar Peça / Ponte (Intaglio)",
                        ),
                    )
                    .changed()
                {
                    self.frame_current_view();
                }
                if !self.isolated_crown {
                    let row_layer = |ui: &mut egui::Ui, lbl: &str, vis: &mut bool, op: &mut f32| {
                        ui.horizontal(|ui| {
                            ui.checkbox(vis, RichText::new(lbl).size(10.2));
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                ui.label(
                                    RichText::new(format!("{:.0}%", *op * 100.0))
                                        .size(9.5)
                                        .color(theme::text_muted()),
                                );
                                ui.add_enabled_ui(*vis, |ui| {
                                    ui.add_sized([62.0, 15.0], egui::Slider::new(op, 0.05..=1.0).show_value(false));
                                });
                            });
                        });
                    };
                    if !self.export_pieces.is_empty() {
                        row_layer(
                            ui,
                            tr("Restauraciones", "Restorations", "Restaurações"),
                            &mut self.show_restorations,
                            &mut self.op_restorations,
                        );
                    }
                    if self.mandible_mesh.is_some() {
                        row_layer(
                            ui,
                            tr("Mandíbula", "Mandible", "Mandíbula"),
                            &mut self.show_mandible,
                            &mut self.op_mandible,
                        );
                    }
                    if self.maxilla_mesh.is_some() {
                        row_layer(
                            ui,
                            tr("Maxilar", "Maxilla", "Maxila"),
                            &mut self.show_maxilla,
                            &mut self.op_maxilla,
                        );
                    }
                    ui.separator();
                }
                ui.checkbox(&mut self.show_wireframe, tr("Mostrar Malla Triangular STL", "Show STL Triangle Wireframe", "Mostrar Malha Triangular STL"));
                let has_scan_rgb = self
                    .mandible_mesh
                    .as_ref()
                    .map(|(m, _)| m.has_vertex_colors())
                    .unwrap_or(false)
                    || self
                        .maxilla_mesh
                        .as_ref()
                        .map(|(m, _)| m.has_vertex_colors())
                        .unwrap_or(false)
                    || self
                        .prep_mesh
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
                ui.add_space(4.0);
                if theme::accent_button(ui, tr("🔍 Abrir Escena en Visor STL", "🔍 Open Scene in 3D Viewer", "🔍 Abrir Cena no Visor STL")).clicked() {
                    action = ExportAction::OpenInStlViewer;
                }
            },
        );

        theme::show_cad_window(
            ctx,
            "export",
            "export_win_local_exp",
            tr("3. Exportación Local", "3. Local Export", "3. Exportação Local"),
            theme::DockSide::Right,
            0,
            true,
            |ui| {
                egui::ComboBox::from_id_salt("exp_fmt_cb")
                    .width(ui.available_width())
                    .selected_text(match self.format {
                        ExportFormat::StlBinary => tr("STL Binario (.stl) — Estándar CAM", "Binary STL (.stl) — CAM Standard", "STL Binário (.stl) — Padrão CAM"),
                        ExportFormat::StlAscii => tr("STL ASCII (.stl) — Texto Legible", "ASCII STL (.stl) — Human Readable", "STL ASCII (.stl) — Texto Legível"),
                        ExportFormat::Obj => "Wavefront OBJ (.obj)",
                    })
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut self.format, ExportFormat::StlBinary, tr("STL Binario (.stl) — Estándar CAM", "Binary STL (.stl) — CAM Standard", "STL Binário (.stl) — Padrão CAM"));
                        ui.selectable_value(&mut self.format, ExportFormat::StlAscii, tr("STL ASCII (.stl) — Texto Legible", "ASCII STL (.stl) — Human Readable", "STL ASCII (.stl) — Texto Legível"));
                        ui.selectable_value(&mut self.format, ExportFormat::Obj, "Wavefront OBJ (.obj)");
                    });

                if case.has_diagnostic_waxup() {
                    ui.add_space(2.0);
                    Frame::NONE
                        .fill(theme::bg_deep())
                        .stroke(Stroke::new(1.0_f32, theme::accent_amber()))
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::symmetric(7, 5))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(tr(
                                    "Entregables Encerado de Diagnóstico:",
                                    "Diagnostic Wax-Up Deliverables:",
                                    "Entregáveis Enceramento Diagnóstico:",
                                ))
                                .strong()
                                .size(10.2)
                                .color(theme::accent_amber()),
                            );
                            if ui
                                .checkbox(
                                    &mut self.export_waxup_mockup,
                                    tr(
                                        "🧱 Modelo Diagnóstico Fusionado (Mock-Up STL)",
                                        "🧱 Fused Diagnostic Model (Mock-Up STL)",
                                        "🧱 Modelo Diagnóstico Fusionado (Mock-Up STL)",
                                    ),
                                )
                                .clicked()
                                && self.export_waxup_mockup
                            {
                                if let Some(idx) = self
                                    .export_pieces
                                    .iter()
                                    .position(|p| p.kind == ExportPieceKind::WaxUpMockUpModel)
                                {
                                    self.selected_piece_idx = idx;
                                    self.sync_selected_piece();
                                }
                            }
                            if ui
                                .checkbox(
                                    &mut self.export_waxup_units_only,
                                    tr(
                                        "🦷 Solo Piezas Enceradas (STL)",
                                        "🦷 Wax-Up Units Only (STL)",
                                        "🦷 Somente Peças Enceradas (STL)",
                                    ),
                                )
                                .clicked()
                                && self.export_waxup_units_only
                            {
                                if let Some(idx) = self
                                    .export_pieces
                                    .iter()
                                    .position(|p| p.kind == ExportPieceKind::WaxUpUnitsOnly)
                                {
                                    self.selected_piece_idx = idx;
                                    self.sync_selected_piece();
                                }
                            }
                        });
                    ui.add_space(2.0);
                }

                ui.checkbox(
                    &mut self.export_scene,
                    tr(
                        "Guardar Escena (.apexscene)",
                        "Save Apex Scene (.apexscene)",
                        "Salvar Cena (.apexscene)",
                    ),
                );
                ui.checkbox(
                    &mut self.export_die_model,
                    tr(
                        "Exportar STL de Muñón y Antagonista",
                        "Export Die & Antagonist STLs",
                        "Exportar STL de Troquel e Antagonista",
                    ),
                );
                ui.checkbox(
                    &mut self.export_report,
                    tr(
                        "Incluir Ficha Técnica (.txt)",
                        "Include Technical Sheet (.txt)",
                        "Incluir Ficha Técnica (.txt)",
                    ),
                );

                let default_dir = scene_file::default_case_export_dir(case);
                ui.add_space(3.0);
                Frame::NONE
                    .fill(theme::bg_deep())
                    .stroke(Stroke::new(1.0_f32, theme::border_plum()))
                    .corner_radius(CornerRadius::same(6))
                    .inner_margin(Margin::symmetric(7, 5))
                    .show(ui, |ui| {
                        ui.add(
                            egui::Label::new(
                                RichText::new(tr(
                                    "📁 Carpeta Casos (en programa):",
                                    "📁 Casos folder (in app dir):",
                                    "📁 Pasta Casos (no programa):",
                                ))
                                .strong()
                                .size(10.0)
                                .color(theme::accent_cyan()),
                            )
                            .wrap(),
                        );
                        ui.add(
                            egui::Label::new(
                                RichText::new(default_dir.display().to_string())
                                    .size(9.5)
                                    .color(theme::text_muted()),
                            )
                            .wrap(),
                        );
                    });

                ui.add_space(5.0);
                let has_crown = !self.export_pieces.is_empty();
                ui.add_enabled_ui(has_crown, |ui| {
                    let (exp_fill, exp_txt) = if theme::is_light() {
                        (theme::accent_purple(), egui::Color32::from_rgb(0xFB, 0xF7, 0xEE))
                    } else {
                        (theme::CREAM, egui::Color32::from_rgb(0x23, 0x03, 0x2E))
                    };
                    if ui
                        .add_sized(
                            [ui.available_width(), 34.0],
                            egui::Button::new(
                                RichText::new(tr(
                                    "★ Exportar en Carpeta Casos",
                                    "★ Export to Casos Folder",
                                    "★ Exportar na Pasta Casos",
                                ))
                                .strong()
                                .color(exp_txt),
                            )
                            .fill(exp_fill),
                        )
                        .clicked()
                    {
                        match self.export_bundle_to_dir(case, case_manager, &default_dir) {
                            Ok(_) => {
                                action = ExportAction::StatusMessage(format!(
                                    "{} {}",
                                    tr(
                                        "✔ Escena (.apexscene) y STLs exportados en",
                                        "✔ Scene (.apexscene) & STLs exported to",
                                        "✔ Cena (.apexscene) e STLs exportados em",
                                    ),
                                    default_dir.display()
                                ))
                            }
                            Err(e) => {
                                action = ExportAction::StatusMessage(format!(
                                    "{}: {}",
                                    tr("Error al exportar", "Export error", "Erro ao exportar"),
                                    e
                                ))
                            }
                        }
                    }

                    ui.add_space(4.0);
                    ui.horizontal_wrapped(|ui| {
                        if ui
                            .button(tr(
                                "Exportar en Otra Carpeta...",
                                "Export Copy...",
                                "Exportar Cópia...",
                            ))
                            .clicked()
                        {
                            let mut dlg = rfd::FileDialog::new().set_title(tr(
                                "Seleccionar carpeta para guardar Escena (.apexscene) y STLs",
                                "Select folder to save Scene (.apexscene) & STLs",
                                "Selecionar pasta para salvar Cena (.apexscene) e STLs",
                            ));
                            let casos_root = scene_file::default_casos_dir();
                            if casos_root.exists() {
                                dlg = dlg.set_directory(&casos_root);
                            }
                            if let Some(folder) = dlg.pick_folder() {
                                let dest = folder.join(&case.case_id);
                                match self.export_bundle_to_dir(case, case_manager, &dest) {
                                    Ok(_) => {
                                        action = ExportAction::StatusMessage(format!(
                                            "{} {}",
                                            tr("✔ Guardado en", "✔ Saved to", "✔ Salvo em"),
                                            dest.display()
                                        ))
                                    }
                                    Err(e) => {
                                        action = ExportAction::StatusMessage(format!(
                                            "{}: {}",
                                            tr("Error al exportar", "Export error", "Erro ao exportar"),
                                            e
                                        ))
                                    }
                                }
                            }
                        }
                        if ui
                            .button(tr(
                                "📂 Abrir Casos",
                                "📂 Open Casos",
                                "📂 Abrir Casos",
                            ))
                            .clicked()
                        {
                            let open_dir = if let Some(d) = &self.last_export_dir {
                                d.clone()
                            } else if default_dir.exists() {
                                default_dir.clone()
                            } else {
                                let root = scene_file::default_casos_dir();
                                let _ = std::fs::create_dir_all(&root);
                                root
                            };
                            let _ = std::fs::create_dir_all(&open_dir);
                            #[cfg(target_os = "windows")]
                            let _ = std::process::Command::new("explorer").arg(&open_dir).spawn();
                            #[cfg(target_os = "linux")]
                            let _ = std::process::Command::new("xdg-open").arg(&open_dir).spawn();
                        }
                    });
                });

                if !self.last_export_msg.is_empty() {
                    ui.add_space(4.0);
                    ui.add(
                        egui::Label::new(
                            RichText::new(&self.last_export_msg)
                                .size(10.0)
                                .color(theme::accent_emerald()),
                        )
                        .wrap(),
                    );
                }
            },
        );

        action
    }
}
