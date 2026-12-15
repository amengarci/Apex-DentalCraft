//! Aplicación Principal **Apex DentalCraft** (`eframe::App`)
//!
//! Integra los 5 módulos CAD dentales nativos en Rust, cabecera con identidad Apex DentalCraft,
//! barra de etapas, atajo global `Ctrl + Z`, barra de estado y contexto OpenGL 3.3 `glow`.

use crate::core::cad_interop;
use crate::core::case_manager::{CaseManager, DentalCase};
use crate::core::i18n::{self, tr, AppLanguage};
use crate::core::library_manager::ToothLibraryManager;
use crate::core::scene_file;
use crate::core::settings::AppSettings;
use crate::core::updater::{UpdaterController, UpdaterPhase};
use crate::render::gl_renderer::GlViewportRenderer;
use crate::theme::{
    self, draw_apex_tooth_emblem, AppTheme, AMETHYST, CREAM,
};
use crate::ui::bridge_sculpt_panel::{BridgeSculptAction, BridgeSculptPanelState};
use crate::ui::case_panel::{CasePanelAction, CasePanelState};
use crate::ui::design_panel::{DesignAction, DesignPanelState};
use crate::ui::export_panel::{ExportAction, ExportPanelState};
use crate::ui::margin_panel::{MarginAction, MarginPanelState};
use crate::ui::stl_viewer_panel::StlViewerPanelState;
use crate::ui::viewer_panel::{ViewerAction, ViewerPanelState};
use eframe::glow;
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke, Window};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WorkflowStep {
    Cases = 0,
    Viewer = 1,
    Margin = 2,
    Design = 3,
    BridgeSculpt = 4,
    Export = 5,
    StlViewer = 6,
}

/// Pestaña de caso o escena abierta simultáneamente en la barra superior de Apex DentalCraft.
#[derive(Debug, Clone)]
pub struct WorkspaceTab {
    pub id: u64,
    pub title: String,
    pub case_id: Option<String>,
    pub step: WorkflowStep,
    pub active_tooth: Option<i32>,
    pub scene_path: Option<PathBuf>,
    pub stl_files: Vec<PathBuf>,
}

pub struct ApexDentalCraftApp {
    pub case_manager: CaseManager,
    pub library_manager: ToothLibraryManager,
    pub settings: AppSettings,
    pub show_settings_window: bool,
    pub updater: UpdaterController,
    pub show_updater_modal: bool,
    pub renderer: Arc<Mutex<GlViewportRenderer>>,
    pub app_icon_tex: Option<egui::TextureHandle>,

    pub workspace_tabs: Vec<WorkspaceTab>,
    pub active_tab_id: u64,
    pub next_tab_id: u64,

    pub step: WorkflowStep,
    pub active_case: Option<DentalCase>,
    pub status_message: String,

    pub case_panel: CasePanelState,
    pub viewer_panel: ViewerPanelState,
    pub margin_panel: MarginPanelState,
    pub design_panel: DesignPanelState,
    pub bridge_sculpt_panel: BridgeSculptPanelState,
    pub export_panel: ExportPanelState,
    pub stl_viewer_panel: StlViewerPanelState,
    pub tablet_manager: crate::core::tablet::TabletInputManager,
    pub tablet_snapshot: crate::core::tablet::TabletFrameSnapshot,
}

impl ApexDentalCraftApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let case_manager = CaseManager::new(None);
        let settings = AppSettings::load_from_root(&case_manager.root_dir);
        i18n::set_language(settings.language);
        theme::set_theme(settings.theme);
        theme::set_show_viewport_grid(settings.show_viewport_grid);
        theme::set_viewport_grid_opacity(settings.viewport_grid_opacity);
        theme::apply_apex_theme(&cc.egui_ctx);

        let gl = cc
            .gl
            .as_ref()
            .expect("Apex DentalCraft requires eframe Glow OpenGL backend");
        let renderer = Arc::new(Mutex::new(GlViewportRenderer::new(gl)));
        let app_icon_tex = eframe::icon_data::from_png_bytes(include_bytes!(
            "../../assets/apex_dentalcraft.png"
        ))
        .ok()
        .map(|icon| {
            let color_img = egui::ColorImage::from_rgba_unmultiplied(
                [icon.width as usize, icon.height as usize],
                &icon.rgba,
            );
            cc.egui_ctx.load_texture(
                "apex_dentalcraft_brand_icon",
                color_img,
                egui::TextureOptions::LINEAR,
            )
        });

        let library_manager = ToothLibraryManager::new();
        let case_panel = CasePanelState::new(&case_manager);
        let active_case = case_panel.current_case.clone();
        let mode_tag = if case_manager.is_portable {
            tr("MODO PORTABLE USB • Sin instalación", "PORTABLE USB MODE • No install", "MODO PORTÁTIL USB • Sem instalação")
        } else {
            "Offline"
        };
        let status_message = format!(
            "Apex DentalCraft {} ({})  |  Ctrl+Z {}  |  {}: {}  |  {}: {}",
            tr("listo", "ready", "pronto"),
            mode_tag,
            tr("Deshacer activo", "Undo active", "Desfazer ativo"),
            tr("Casos", "Cases", "Casos"),
            case_manager.root_dir.display(),
            tr("Librerías", "Libraries", "Bibliotecas"),
            library_manager.list_libraries().len()
        );

        let updater = UpdaterController::default();
        updater.check_in_background(true);

        let initial_tab_title = active_case
            .as_ref()
            .map(|c| c.patient_name.clone())
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| tr("Sin título", "Untitled", "Sem título").to_string());
        let initial_tab = WorkspaceTab {
            id: 1,
            title: initial_tab_title,
            case_id: active_case.as_ref().map(|c| c.case_id.clone()),
            step: WorkflowStep::Cases,
            active_tooth: active_case.as_ref().map(|c| c.tooth_number),
            scene_path: None,
            stl_files: Vec::new(),
        };

        let mut app = Self {
            case_manager,
            library_manager,
            settings,
            show_settings_window: false,
            updater,
            show_updater_modal: false,
            renderer,
            app_icon_tex,
            workspace_tabs: vec![initial_tab],
            active_tab_id: 1,
            next_tab_id: 2,
            step: WorkflowStep::Cases,
            active_case,
            status_message: String::new(),
            case_panel,
            viewer_panel: ViewerPanelState::default(),
            margin_panel: MarginPanelState::default(),
            design_panel: DesignPanelState::default(),
            bridge_sculpt_panel: BridgeSculptPanelState::default(),
            export_panel: ExportPanelState::default(),
            stl_viewer_panel: StlViewerPanelState::default(),
            tablet_manager: crate::core::tablet::TabletInputManager::default(),
            tablet_snapshot: crate::core::tablet::TabletFrameSnapshot::default(),
        };
        app.apply_settings_everywhere();

        app.status_message = status_message;

        // Si se lanzó ApexDentalCraft.exe pasando una escena, proyecto dental o mallas 3D
        // por línea de comandos ("Abrir con Apex DentalCraft"), abrirlas directamente!
        let cli_args: Vec<PathBuf> = std::env::args_os()
            .skip(1)
            .map(PathBuf::from)
            .filter(|p| p.exists())
            .collect();
        if let Some(scene_arg) = cli_args.iter().find(|p| scene_file::is_apex_scene_path(p)) {
            app.open_apex_scene_path(scene_arg);
        } else if let Some(ext_arg) = cli_args
            .iter()
            .find(|p| cad_interop::is_portable_dental_case_path(p))
        {
            app.open_portable_dental_case_path(ext_arg);
        } else {
            let cli_meshes: Vec<PathBuf> = cli_args
                .into_iter()
                .filter(|p| cad_interop::is_supported_mesh_path(p))
                .collect();
            if !cli_meshes.is_empty() {
                app.status_message = app.stl_viewer_panel.open_files(&cli_meshes);
                if let Some(tab) = app.active_tab_mut() {
                    tab.stl_files = cli_meshes;
                }
                app.step = WorkflowStep::StlViewer;
            }
        }
        app.sync_active_tab_metadata();
        app
    }

    fn active_tab_mut(&mut self) -> Option<&mut WorkspaceTab> {
        let aid = self.active_tab_id;
        self.workspace_tabs.iter_mut().find(|t| t.id == aid)
    }

    pub fn sync_active_tab_metadata(&mut self) {
        let untitled = tr("Sin título", "Untitled", "Sem título").to_string();
        let step = self.step;
        let case_info = self
            .active_case
            .as_ref()
            .map(|c| (c.case_id.clone(), c.patient_name.clone(), c.tooth_number));
        if let Some(tab) = self.active_tab_mut() {
            tab.step = step;
            if let Some((cid, name, tooth)) = case_info {
                tab.case_id = Some(cid);
                tab.active_tooth = Some(tooth);
                let trimmed = name.trim();
                tab.title = if trimmed.is_empty() {
                    untitled
                } else {
                    trimmed.to_string()
                };
            } else if step == WorkflowStep::StlViewer && !tab.stl_files.is_empty() {
                let first_stem = tab.stl_files[0]
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .unwrap_or("3D");
                tab.title = if tab.stl_files.len() > 1 {
                    format!("{} (+{})", first_stem, tab.stl_files.len() - 1)
                } else {
                    first_stem.to_string()
                };
            } else {
                tab.case_id = None;
                tab.active_tooth = None;
                tab.title = untitled;
            }
        }
    }

    pub fn title_bar_tabs(&self) -> Vec<theme::TitleBarTab> {
        let closable = self.workspace_tabs.len() > 1;
        self.workspace_tabs
            .iter()
            .map(|t| theme::TitleBarTab {
                id: t.id,
                title: t.title.clone(),
                active: t.id == self.active_tab_id,
                closable,
            })
            .collect()
    }

    pub fn open_new_workspace_tab(&mut self) {
        self.flush_active_step_to_disk();
        self.sync_active_tab_metadata();

        let new_id = self.next_tab_id;
        self.next_tab_id += 1;
        let new_tab = WorkspaceTab {
            id: new_id,
            title: tr("Sin título", "Untitled", "Sem título").to_string(),
            case_id: None,
            step: WorkflowStep::Cases,
            active_tooth: None,
            scene_path: None,
            stl_files: Vec::new(),
        };
        self.workspace_tabs.push(new_tab);
        self.active_tab_id = new_id;
        self.active_case = None;
        self.case_panel.current_case = None;
        self.case_panel.patient_name.clear();
        self.case_panel.doctor_name.clear();
        self.case_panel.notes.clear();
        self.case_panel.draft_restorations.clear();
        self.case_panel.refresh_cases(&self.case_manager);
        self.design_panel.loaded_case_id = None;
        self.bridge_sculpt_panel.loaded_case_id = None;
        self.step = WorkflowStep::Cases;
        self.status_message = tr(
            "Nueva pestaña lista: elige un caso en el Paso 1, crea uno nuevo o arrastra una escena 3D.",
            "New tab ready: select or create a case in Step 1, or drop a 3D scene here.",
            "Nova aba pronta: selecione ou crie um caso na Etapa 1, ou arraste uma cena 3D.",
        )
        .to_string();
    }

    pub fn activate_workspace_tab(&mut self, target_id: u64) {
        if target_id == self.active_tab_id {
            return;
        }
        let Some(target_tab) = self.workspace_tabs.iter().find(|t| t.id == target_id).cloned() else {
            return;
        };

        self.flush_active_step_to_disk();
        self.sync_active_tab_metadata();

        self.active_tab_id = target_id;
        self.design_panel.loaded_case_id = None;
        self.bridge_sculpt_panel.loaded_case_id = None;

        if let Some(cid) = &target_tab.case_id {
            if let Ok(mut loaded) = self.case_manager.load_case(cid) {
                if let Some(tooth) = target_tab.active_tooth {
                    if loaded.restorations.contains_key(&tooth) {
                        loaded.set_active_tooth(tooth);
                    }
                }
                self.case_panel.refresh_cases(&self.case_manager);
                self.case_panel.set_active_case(loaded.clone());
                self.active_case = Some(loaded);
            } else {
                self.active_case = None;
                self.case_panel.current_case = None;
            }
        } else {
            self.active_case = None;
            self.case_panel.current_case = None;
            self.case_panel.patient_name.clear();
            self.case_panel.doctor_name.clear();
            self.case_panel.notes.clear();
            self.case_panel.draft_restorations.clear();
        }

        match target_tab.step {
            WorkflowStep::Cases => {
                self.case_panel.refresh_cases(&self.case_manager);
                self.step = WorkflowStep::Cases;
            }
            WorkflowStep::StlViewer => {
                if let Some(sp) = &target_tab.scene_path {
                    if sp.exists() {
                        if cad_interop::is_portable_dental_case_path(sp) {
                            let _ = self.stl_viewer_panel.open_external_scene(sp);
                        } else {
                            let _ = self.stl_viewer_panel.open_apex_scene(sp);
                        }
                    }
                } else if !target_tab.stl_files.is_empty() {
                    let _ = self.stl_viewer_panel.open_files(&target_tab.stl_files);
                } else if let Some(c) = &self.active_case {
                    let _ = self
                        .stl_viewer_panel
                        .load_active_case_scene(c, &self.case_manager);
                }
                self.step = WorkflowStep::StlViewer;
            }
            other_step => {
                if self.active_case.is_some() {
                    self.step = WorkflowStep::Cases;
                    self.switch_step(other_step);
                } else {
                    self.step = WorkflowStep::Cases;
                }
            }
        }
        self.sync_active_tab_metadata();
        self.status_message = format!(
            "{}: {}",
            tr("Pestaña activa", "Active tab", "Aba ativa"),
            target_tab.title
        );
    }

    pub fn close_workspace_tab(&mut self, close_id: u64) {
        if self.workspace_tabs.len() <= 1 {
            return;
        }
        let Some(idx) = self.workspace_tabs.iter().position(|t| t.id == close_id) else {
            return;
        };
        let was_active = close_id == self.active_tab_id;
        if was_active {
            self.flush_active_step_to_disk();
        }
        self.workspace_tabs.remove(idx);
        if was_active {
            let next_idx = idx.saturating_sub(1).min(self.workspace_tabs.len() - 1);
            let next_id = self.workspace_tabs[next_idx].id;
            // Forzar recarga aunque el ID anterior ya no esté en el vec
            self.active_tab_id = 0;
            self.activate_workspace_tab(next_id);
        }
    }

    fn find_dropped_portable_case(paths: &[PathBuf]) -> Option<PathBuf> {
        for p in paths {
            if cad_interop::is_portable_dental_case_path(p) {
                return Some(p.clone());
            }
            if p.is_dir() {
                if let Ok(entries) = std::fs::read_dir(p) {
                    let mut cands: Vec<PathBuf> = entries
                        .flatten()
                        .map(|e| e.path())
                        .filter(|cp| cad_interop::is_portable_dental_case_path(cp))
                        .collect();
                    cands.sort();
                    if let Some(pref) = cands.iter().find(|cp| {
                        cp.extension()
                            .and_then(|s| s.to_str())
                            .map(|e| e.eq_ignore_ascii_case("dentalproject"))
                            .unwrap_or(false)
                    }) {
                        return Some(pref.clone());
                    }
                    if let Some(first) = cands.into_iter().next() {
                        return Some(first);
                    }
                }
            }
        }
        None
    }

    pub fn open_portable_dental_case_path(&mut self, entry_path: &Path) {
        match cad_interop::import_external_case_into_case_manager(entry_path, &self.case_manager) {
            Ok((loaded, bundle)) => {
                let patient = loaded.patient_name.clone();
                let n_meshes = bundle.meshes.len();
                self.case_panel.refresh_cases(&self.case_manager);
                self.case_panel.set_active_case(loaded.clone());
                self.active_case = Some(loaded);
                self.design_panel.loaded_case_id = None;
                self.bridge_sculpt_panel.loaded_case_id = None;
                if n_meshes > 0 {
                    let _ = self.stl_viewer_panel.open_external_scene(entry_path);
                    self.step = WorkflowStep::StlViewer;
                } else {
                    self.step = WorkflowStep::Cases;
                }
                if let Some(tab) = self.active_tab_mut() {
                    tab.scene_path = Some(entry_path.to_path_buf());
                    tab.stl_files.clear();
                }
                self.sync_active_tab_metadata();
                self.status_message = format!(
                    "✔ {}: '{}' ({} {} | {})",
                    tr("Caso/Escena CAD importado", "CAD Case/Scene imported", "Caso/Cena CAD importado"),
                    patient,
                    n_meshes,
                    tr("mallas", "meshes", "malhas"),
                    tr(
                        "editable en Módulos 1–6 y Visor 3D",
                        "editable in Modules 1–6 & 3D Viewer",
                        "editável nos Módulos 1–6 e Visor 3D",
                    )
                );
            }
            Err(e) => {
                self.status_message = format!(
                    "{}: {}",
                    tr("Error importando proyecto/escena CAD", "Error importing CAD project/scene", "Erro ao importar projeto/cena CAD"),
                    e
                );
            }
        }
    }

    fn find_dropped_apex_scene(paths: &[PathBuf]) -> Option<PathBuf> {
        for p in paths {
            if scene_file::is_apex_scene_path(p) {
                return Some(p.clone());
            }
            if p.is_dir() {
                if let Ok(entries) = std::fs::read_dir(p) {
                    let mut scenes: Vec<PathBuf> = entries
                        .flatten()
                        .map(|e| e.path())
                        .filter(|cp| scene_file::is_apex_scene_path(cp))
                        .collect();
                    scenes.sort();
                    if let Some(first) = scenes.into_iter().next() {
                        return Some(first);
                    }
                }
            }
        }
        None
    }

    pub fn open_apex_scene_path(&mut self, scene_path: &Path) {
        match scene_file::import_scene_into_case_manager(scene_path, &self.case_manager) {
            Ok((loaded, _scene)) => {
                let patient = loaded.patient_name.clone();
                self.case_panel.refresh_cases(&self.case_manager);
                self.case_panel.set_active_case(loaded.clone());
                self.active_case = Some(loaded);
                let _ = self.stl_viewer_panel.open_apex_scene(scene_path);
                self.step = WorkflowStep::StlViewer;
                if let Some(tab) = self.active_tab_mut() {
                    tab.scene_path = Some(scene_path.to_path_buf());
                    tab.stl_files.clear();
                }
                self.sync_active_tab_metadata();
                self.status_message = format!(
                    "✔ {}: '{}' ({})",
                    tr("Escena reabierta", "Scene reopened", "Cena reaberta"),
                    patient,
                    tr(
                        "editable en Módulos 1–6 y Visor 3D",
                        "editable in Modules 1–6 & 3D Viewer",
                        "editável nos Módulos 1–6 e Visor 3D",
                    )
                );
            }
            Err(e) => {
                self.status_message = format!(
                    "{}: {}",
                    tr("Error abriendo escena", "Error opening scene", "Erro ao abrir cena"),
                    e
                );
            }
        }
    }

    pub fn apply_settings_everywhere(&mut self) {
        self.settings.clamp_all();
        crate::render::gl_renderer::set_hardware_accel_enabled(
            self.settings.hardware_acceleration_enabled,
        );
        i18n::set_language(self.settings.language);
        theme::set_theme(self.settings.theme);
        theme::set_show_viewport_grid(self.settings.show_viewport_grid);
        theme::set_viewport_grid_opacity(self.settings.viewport_grid_opacity);
        self.viewer_panel.apply_settings(&self.settings);
        self.margin_panel.apply_settings(&self.settings);
        self.design_panel.apply_settings(&self.settings);
        self.bridge_sculpt_panel.apply_settings(&self.settings);
        self.export_panel.apply_settings(&self.settings);
        self.stl_viewer_panel.apply_settings(&self.settings);
    }

    fn sync_tablet_quick_toggles(&mut self) {
        let dirty = if self.viewer_panel.tablet_settings_dirty {
            self.viewer_panel.tablet_settings_dirty = false;
            self.settings.tablet_pressure_strength = self.viewer_panel.tablet_pressure_strength;
            self.settings.tablet_pressure_radius = self.viewer_panel.tablet_pressure_radius;
            true
        } else if self.design_panel.tablet_settings_dirty {
            self.design_panel.tablet_settings_dirty = false;
            self.settings.tablet_pressure_strength = self.design_panel.tablet_pressure_strength;
            self.settings.tablet_pressure_radius = self.design_panel.tablet_pressure_radius;
            true
        } else if self.bridge_sculpt_panel.tablet_settings_dirty {
            self.bridge_sculpt_panel.tablet_settings_dirty = false;
            self.settings.tablet_pressure_strength = self.bridge_sculpt_panel.tablet_pressure_strength;
            self.settings.tablet_pressure_radius = self.bridge_sculpt_panel.tablet_pressure_radius;
            true
        } else {
            false
        };
        if dirty {
            self.apply_settings_everywhere();
            let _ = self.settings.save_to_root(&self.case_manager.root_dir);
        }
    }

    pub fn flush_active_step_to_disk(&mut self) {
        if self.active_case.is_none() {
            self.active_case = self.case_panel.current_case.clone();
        }
        let Some(case) = &mut self.active_case else {
            return;
        };
        match self.step {
            WorkflowStep::Margin => {
                if self.margin_panel.margin_ctrl.control_points.len() >= 4 {
                    self.margin_panel.persist_margin(case, &self.case_manager);
                } else {
                    case.sync_active_to_unit();
                    let _ = self.case_manager.save_case(case);
                }
            }
            WorkflowStep::Design => {
                self.design_panel
                    .save_all_restorations(case, &self.case_manager);
            }
            WorkflowStep::BridgeSculpt => {
                self.bridge_sculpt_panel
                    .save_all_bridges(case, &self.case_manager);
            }
            WorkflowStep::Cases
            | WorkflowStep::Viewer
            | WorkflowStep::Export
            | WorkflowStep::StlViewer => {
                case.sync_active_to_unit();
                let _ = self.case_manager.save_case(case);
            }
        }
    }

    pub fn save_active_scene_to_dir(
        &mut self,
        custom_dir: Option<&Path>,
    ) -> Result<PathBuf, String> {
        self.flush_active_step_to_disk();
        let Some(case) = &mut self.active_case else {
            return Err(tr(
                "No hay ningún caso dental activo para guardar como escena.",
                "No active dental case to save as a scene.",
                "Nenhum caso odontológico ativo para salvar como cena.",
            )
            .to_string());
        };
        let out_dir = custom_dir
            .map(|d| d.to_path_buf())
            .unwrap_or_else(|| scene_file::default_case_export_dir(case));
        self.export_panel
            .save_scene_snapshot_to_dir(case, &self.case_manager, &out_dir)
    }

    fn show_settings_modal(&mut self, ctx: &egui::Context) {
        if !self.show_settings_window {
            return;
        }
        let mut open = self.show_settings_window;
        let mut changed = false;
        let mut apply_bevel_to_active = false;
        let mut reload_libs = false;
        let mut save_scene_default = false;
        let mut save_scene_custom = false;
        let mut open_scene_dialog = false;

        Window::new(tr("⚙ Configuración — Apex DentalCraft", "⚙ Settings — Apex DentalCraft", "⚙ Configurações — Apex DentalCraft"))
            .id(egui::Id::new("apex_settings_window"))
            .open(&mut open)
            .default_pos(egui::pos2(380.0, 92.0))
            .default_width(470.0)
            .resizable(false)
            .collapsible(false)
            .show(ctx, |ui| {
                egui::ScrollArea::vertical().max_height(520.0).show(ui, |ui| {
                    let has_active_case = self.active_case.is_some() || self.case_panel.current_case.is_some();
                    Frame::NONE
                        .fill(theme::bg_deep())
                        .stroke(Stroke::new(1.2_f32, theme::accent_purple_bright()))
                        .corner_radius(CornerRadius::same(7))
                        .inner_margin(Margin::symmetric(9, 7))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(tr(
                                    "💾 Escena del Caso (.apexscene)",
                                    "💾 Case Scene (.apexscene)",
                                    "💾 Cena do Caso (.apexscene)",
                                ))
                                .strong()
                                .color(theme::accent_purple_bright()),
                            );
                            changed |= ui
                                .checkbox(
                                    &mut self.settings.save_scene_enabled,
                                    tr(
                                        "Guardar archivo de escena (.apexscene) por defecto al exportar",
                                        "Save scene file (.apexscene) by default on export",
                                        "Salvar arquivo de cena (.apexscene) por padrão ao exportar",
                                    ),
                                )
                                .changed();
                            ui.add_space(3.0);
                            ui.horizontal_wrapped(|ui| {
                                ui.add_enabled_ui(has_active_case, |ui| {
                                    if theme::accent_button(
                                        ui,
                                        tr(
                                            "💾 Guardar Escena (.apexscene)",
                                            "💾 Save Scene (.apexscene)",
                                            "💾 Salvar Cena (.apexscene)",
                                        ),
                                    )
                                    .clicked()
                                    {
                                        save_scene_default = true;
                                    }
                                    if ui
                                        .button(tr(
                                            "📁 Guardar Escena Como...",
                                            "📁 Save Scene As...",
                                            "📁 Salvar Cena Como...",
                                        ))
                                        .clicked()
                                    {
                                        save_scene_custom = true;
                                    }
                                });
                                if ui
                                    .button(tr(
                                        "📂 Abrir Escena (.apexscene)...",
                                        "📂 Open Scene (.apexscene)...",
                                        "📂 Abrir Cena (.apexscene)...",
                                    ))
                                    .clicked()
                                {
                                    open_scene_dialog = true;
                                }
                            });
                        });
                    ui.add_space(6.0);
                    ui.label(RichText::new(tr("0. Idioma y Apariencia", "0. Language & Appearance", "0. Idioma e Aparência")).strong().color(theme::accent_cyan()));
                    ui.horizontal(|ui| {
                        for lang in AppLanguage::ALL {
                            let lbl = format!("{}  {}", lang.code(), lang.label());
                            if ui.selectable_label(self.settings.language == lang, lbl).clicked() {
                                self.settings.language = lang;
                                i18n::set_language(lang);
                                changed = true;
                            }
                        }
                    });
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(tr("Tema:", "Theme:", "Tema:")).size(11.0).color(theme::text_muted()));
                        for th in AppTheme::ALL {
                            if ui.selectable_label(self.settings.theme == th, th.label()).clicked() {
                                self.settings.theme = th;
                                theme::set_theme(th);
                                theme::apply_apex_theme(ctx);
                                changed = true;
                            }
                        }
                    });
                    if ui
                        .checkbox(
                            &mut self.settings.show_viewport_grid,
                            tr(
                                "Mostrar cuadrícula de fondo en el visor 3D",
                                "Show background grid in 3D viewport",
                                "Mostrar grade de fundo no visualizador 3D",
                            ),
                        )
                        .changed()
                    {
                        theme::set_show_viewport_grid(self.settings.show_viewport_grid);
                        changed = true;
                    }
                    ui.horizontal(|ui| {
                        ui.spacing_mut().slider_width = 110.0;
                        if ui
                            .add(
                                egui::Slider::new(&mut self.settings.viewport_grid_opacity, 0.05..=0.35)
                                    .custom_formatter(|v, _| format!("{:.2}", v))
                                    .text(tr(
                                        "Opacidad de Cuadrícula",
                                        "Grid Opacity",
                                        "Opacidade da Grade",
                                    )),
                            )
                            .changed()
                        {
                            theme::set_viewport_grid_opacity(self.settings.viewport_grid_opacity);
                            changed = true;
                        }
                    });
                    ui.separator();

                    ui.label(RichText::new(tr("1. Línea de Margen (Etapa 3 y 4)", "1. Finish Line / Margin (Stage 3 & 4)", "1. Linha de Término / Margem (Etapa 3 e 4)")).strong().color(theme::accent_emerald()));
                    changed |= ui
                        .add(
                            egui::Slider::new(&mut self.settings.margin_line_radius_mm, 0.015..=0.120)
                                .text(tr("Grosor línea vectorial (mm)", "Vector margin thickness (mm)", "Espessura linha vetorial (mm)")),
                        )
                        .changed();
                    changed |= ui
                        .add(
                            egui::Slider::new(&mut self.settings.margin_node_radius_mm, 0.050..=0.220)
                                .text(tr("Tamaño de nodos de control (mm)", "Control node size (mm)", "Tamanho dos nós de controle (mm)")),
                        )
                        .changed();
                    changed |= ui
                        .checkbox(
                            &mut self.settings.margin_magnetic_snap_default,
                            tr("Imán magnético a cresta de hombro activo por defecto", "Magnetic margin snap enabled by default", "Ímã magnético no término ativo por padrão"),
                        )
                        .changed();
                    changed |= ui
                        .checkbox(
                            &mut self.settings.margin_live_red_validation,
                            tr("Validación en vivo de nodos en ROJO (socavado/cruce/cementado)", "Live RED node validation (undercut/cross/cement)", "Validação ao vivo de nós em VERMELHO (retenção/cruzamento/cimento)"),
                        )
                        .changed();

                    ui.separator();
                    ui.label(RichText::new(tr("2. Cementado y Bisel Marginal por Defecto", "2. Default Cement Space & Margin Bevel", "2. Espaço de Cimento e Bisel Marginal Padrão")).strong().color(theme::accent_cyan()));
                    changed |= ui
                        .add(
                            egui::Slider::new(&mut self.settings.default_margin_bevel_mm, 0.00..=0.25)
                                .text(tr("Bisel marginal por defecto (mm)", "Default margin bevel (mm)", "Bisel marginal padrão (mm)")),
                        )
                        .changed();
                    changed |= ui
                        .add(
                            egui::Slider::new(&mut self.settings.default_margin_bevel_angle_deg, 25.0..=70.0)
                                .text(tr("Ángulo de bisel marginal (°)", "Margin bevel angle (°)", "Ângulo do bisel marginal (°)")),
                        )
                        .changed();
                    changed |= ui
                        .checkbox(
                            &mut self.settings.default_auto_adapt_antagonist,
                            tr("Recortar oclusión al antagonista automáticamente al adaptar", "Auto-trim occlusal interferences when adapting", "Recortar oclusão ao antagonista automaticamente ao adaptar"),
                        )
                        .changed();
                    if self.active_case.is_some() {
                        if ui.button(tr("Aplicar este bisel y opciones al caso activo ahora", "Apply bevel & options to active case now", "Aplicar este bisel e opções ao caso ativo agora")).clicked() {
                            apply_bevel_to_active = true;
                        }
                    }

                    ui.separator();
                    ui.label(RichText::new(tr("3. Transparencias Iniciales al Entrar a Etapa 4", "3. Initial Opacity When Entering Stage 4", "3. Transparências Iniciais ao Entrar na Etapa 4")).strong().color(theme::accent_purple_bright()));
                    changed |= ui
                        .add(
                            egui::Slider::new(&mut self.settings.stage4_restoration_opacity, 0.10..=1.00)
                                .custom_formatter(|v, _| format!("{:.0}%", v * 100.0))
                                .text(tr("Opacidad Restauración", "Restoration Opacity", "Opacidade da Restauração")),
                        )
                        .changed();
                    changed |= ui
                        .add(
                            egui::Slider::new(&mut self.settings.stage4_model_opacity, 0.10..=1.00)
                                .custom_formatter(|v, _| format!("{:.0}%", v * 100.0))
                                .text(tr("Opacidad Modelo / Muñón", "Model / Die Opacity", "Opacidade Modelo / Preparo")),
                        )
                        .changed();
                    changed |= ui
                        .checkbox(&mut self.settings.stage4_show_antagonist, tr("Mostrar Antagonista al entrar a Etapa 4", "Show Opposing Arch on Stage 4 entry", "Mostrar Antagonista ao entrar na Etapa 4"))
                        .changed();
                    changed |= ui
                        .checkbox(&mut self.settings.stage4_show_cement, tr("Mostrar Espacio de Cementado al entrar", "Show Cement Space on entry", "Mostrar Espaço de Cimento ao entrar"))
                        .changed();
                    changed |= ui
                        .add(
                            egui::Slider::new(&mut self.settings.stage4_cement_opacity, 0.05..=1.00)
                                .custom_formatter(|v, _| format!("{:.0}%", v * 100.0))
                                .text(tr("Opacidad Espacio de Cementado", "Cement Space Opacity", "Opacidade Espaço de Cimento")),
                        )
                        .changed();
                    changed |= ui
                        .checkbox(&mut self.settings.stage4_show_min_thickness, tr("Mostrar Grosor Mínimo al entrar", "Show Min. Thickness on entry", "Mostrar Espessura Mínima ao entrar"))
                        .changed();
                    changed |= ui
                        .add(
                            egui::Slider::new(&mut self.settings.stage4_min_thickness_opacity, 0.05..=1.00)
                                .custom_formatter(|v, _| format!("{:.0}%", v * 100.0))
                                .text(tr("Opacidad Grosor Mínimo", "Min. Thickness Opacity", "Opacidade Espessura Mínima")),
                        )
                        .changed();

                    ui.separator();
                    ui.label(RichText::new(tr("4. Cámara 3D Libre 360° y Visor STL", "4. 360° 3D Camera & STL Viewer", "4. Câmera 3D Livre 360° e Visor STL")).strong().color(theme::text_primary()));
                    ui.label(
                        RichText::new(tr(
                            "Modo de navegación de cámara:",
                            "Camera navigation preset:",
                            "Modo de navegação da câmera:",
                        ))
                        .size(10.5)
                        .color(theme::text_muted()),
                    );
                    ui.horizontal(|ui| {
                        for preset in crate::render::camera::CameraNavPreset::ALL {
                            let mut is_sel = self.settings.camera_nav_preset == preset;
                            if ui.checkbox(&mut is_sel, preset.label()).changed() {
                                self.settings.camera_nav_preset = preset;
                                changed = true;
                            }
                        }
                    });
                    ui.label(
                        RichText::new(self.settings.camera_nav_preset.controls_summary())
                            .size(10.0)
                            .color(theme::accent_cyan()),
                    );
                    ui.add_space(4.0);
                    changed |= ui
                        .add(
                            egui::Slider::new(&mut self.settings.camera_rotate_sensitivity, 0.40..=2.20)
                                .text(tr("Sensibilidad de rotación", "Orbit sensitivity", "Sensibilidade de rotação")),
                        )
                        .changed();
                    changed |= ui
                        .add(
                            egui::Slider::new(&mut self.settings.camera_zoom_sensitivity, 0.40..=2.20)
                                .text(tr("Sensibilidad de zoom rueda", "Wheel zoom sensitivity", "Sensibilidade de zoom")),
                        )
                        .changed();
                    changed |= ui
                        .checkbox(&mut self.settings.camera_invert_zoom, tr("Invertir dirección del zoom", "Invert zoom direction", "Inverter direção do zoom"))
                        .changed();
                    changed |= ui
                        .add(
                            egui::Slider::new(&mut self.settings.viewer_min_thickness_warn_mm, 0.25..=1.50)
                                .text(tr("Umbral alerta grosor Visor STL (mm)", "STL Viewer thin-wall alert (mm)", "Limite alerta espessura Visor STL (mm)")),
                        )
                        .changed();

                    ui.separator();
                    ui.label(
                        RichText::new(tr(
                            "5. Tableta Gráfica y Sensibilidad de Presión",
                            "5. Graphics Tablet & Pen Pressure",
                            "5. Mesa Digitalizadora e Sensibilidade de Pressão",
                        ))
                        .strong()
                        .color(theme::accent_cyan()),
                    );
                    changed |= ui
                        .checkbox(
                            &mut self.settings.tablet_enabled,
                            tr(
                                "🖊 Activar tableta gráfica y sensibilidad de presión (Windows Ink / WinTab)",
                                "🖊 Enable graphics tablet & pen pressure sensitivity (Windows Ink / WinTab)",
                                "🖊 Ativar mesa digitalizadora e sensibilidade de pressão (Windows Ink / WinTab)",
                            ),
                        )
                        .changed();
                    ui.add_enabled_ui(self.settings.tablet_enabled, |ui| {
                        ui.horizontal(|ui| {
                            changed |= ui
                                .checkbox(
                                    &mut self.settings.tablet_pressure_strength,
                                    tr(
                                        "Presión controla Fuerza del pincel",
                                        "Pressure controls brush Strength",
                                        "Pressão controla Força do pincel",
                                    ),
                                )
                                .changed();
                            changed |= ui
                                .checkbox(
                                    &mut self.settings.tablet_pressure_radius,
                                    tr(
                                        "Presión controla Radio del pincel",
                                        "Pressure controls brush Radius",
                                        "Pressão controla Raio do pincel",
                                    ),
                                )
                                .changed();
                        });
                        changed |= ui
                            .add(
                                egui::Slider::new(&mut self.settings.tablet_pressure_curve, 0.40..=2.20)
                                    .custom_formatter(|v, _| {
                                        if v < 0.85 {
                                            format!("{:.2} ({})", v, tr("Suave", "Soft", "Suave"))
                                        } else if v > 1.15 {
                                            format!("{:.2} ({})", v, tr("Firme", "Firm", "Firme"))
                                        } else {
                                            format!("{:.2} ({})", v, tr("Lineal", "Linear", "Linear"))
                                        }
                                    })
                                    .text(tr(
                                        "Curva de respuesta de presión",
                                        "Pressure response curve",
                                        "Curva de resposta da pressão",
                                    )),
                            )
                            .changed();
                        changed |= ui
                            .checkbox(
                                &mut self.settings.tablet_pen_alt_navigation,
                                tr(
                                    "Navegación 3D con lápiz (Alt+Lápiz: Orbitar · Espacio+Lápiz: Paneo · Ctrl+Alt+Lápiz: Zoom)",
                                    "Stylus 3D nav (Alt+Pen: Orbit · Space+Pen: Pan · Ctrl+Alt+Pen: Zoom)",
                                    "Navegação 3D com caneta (Alt+Caneta: Orbitar · Espaço+Caneta: Pan · Ctrl+Alt: Zoom)",
                                ),
                            )
                            .changed();
                        ui.horizontal(|ui| {
                            let test_p = if self.tablet_snapshot.pen_active {
                                self.tablet_snapshot.effective_pressure.clamp(0.0, 1.0)
                            } else {
                                0.0
                            };
                            ui.label(
                                RichText::new(format!(
                                    "{} ({}):",
                                    tr("Prueba en vivo", "Live test", "Teste ao vivo"),
                                    self.tablet_snapshot.backend_name
                                ))
                                .size(10.0)
                                .color(theme::text_muted()),
                            );
                            ui.add(
                                egui::ProgressBar::new(test_p)
                                    .desired_width(150.0)
                                    .text(format!("{:.0}%", test_p * 100.0)),
                            );
                        });
                    });

                    ui.separator();
                    ui.label(
                        RichText::new(tr(
                            "6. Aceleración por Hardware y Rendimiento",
                            "6. Hardware Acceleration & Performance",
                            "6. Aceleração por Hardware e Desempenho",
                        ))
                        .strong()
                        .color(theme::accent_cyan()),
                    );
                    if ui
                        .checkbox(
                            &mut self.settings.hardware_acceleration_enabled,
                            tr(
                                "⚡ Activar aceleración por hardware y cómputo paralelo (Zócalo, Hollow, Mapas de Proximidad, Espesores y Socavados)",
                                "⚡ Enable hardware acceleration & multi-core compute (Solid/Hollow Base, Proximity, Thickness & Undercuts)",
                                "⚡ Ativar aceleração por hardware e cálculo paralelo (Zócalo, Hollow, Proximidade, Espessura e Retenções)",
                            ),
                        )
                        .on_hover_text(tr(
                            "Acelera operaciones pesadas usando la GPU OpenGL y todos los núcleos del procesador. Si el equipo no cuenta con GPU dedicada o desactivas esta casilla, el programa usa automáticamente un modo compatible seguro sin perder ninguna función.",
                            "Accelerates heavy operations using OpenGL GPU shaders and all CPU cores. Falls back safely on any hardware.",
                            "Acelera operações pesadas com GPU OpenGL e múltiplos núcleos, com modo seguro automático caso não haja hardware dedicado.",
                        ))
                        .changed()
                    {
                        crate::render::gl_renderer::set_hardware_accel_enabled(
                            self.settings.hardware_acceleration_enabled,
                        );
                        changed = true;
                    }
                    let hw_info = crate::render::gl_renderer::hardware_accel_info();
                    ui.label(
                        RichText::new(hw_info.detailed_summary())
                            .size(10.0)
                            .color(if self.settings.hardware_acceleration_enabled {
                                theme::accent_emerald()
                            } else {
                                theme::text_muted()
                            }),
                    );

                    ui.separator();
                    ui.label(RichText::new(tr("6. Almacenamiento y Portabilidad", "6. Storage & Portability", "6. Armazenamento e Portabilidade")).strong().color(theme::text_primary()));
                    ui.label(
                        RichText::new(format!(
                            "{}: {}  |  {}: {}",
                            tr("Modo", "Mode", "Modo"),
                            if self.case_manager.is_portable { tr("USB Portable", "Portable USB", "USB Portátil") } else { tr("Local", "Local", "Local") },
                            tr("Raíz", "Root", "Pasta"),
                            self.case_manager.root_dir.display()
                        ))
                        .size(10.0)
                        .color(theme::text_muted()),
                    );
                    ui.horizontal(|ui| {
                        if ui.button(tr("↻ Recargar Librerías Dentales", "↻ Reload Tooth Libraries", "↻ Recarregar Bibliotecas Dentárias")).clicked() {
                            reload_libs = true;
                        }
                        if ui.button(tr("Restaurar Valores por Defecto", "Restore Defaults", "Restaurar Padrões")).clicked() {
                            self.settings = AppSettings::default();
                            i18n::set_language(self.settings.language);
                            theme::set_theme(self.settings.theme);
                            theme::set_show_viewport_grid(self.settings.show_viewport_grid);
                            theme::set_viewport_grid_opacity(self.settings.viewport_grid_opacity);
                            theme::apply_apex_theme(ctx);
                            changed = true;
                        }
                    });
                    if ui
                        .button(tr("📌 Asociar .STL/.OBJ/.PLY con Apex 3D Viewer en Windows", "📌 Associate .STL/.OBJ/.PLY with Apex 3D Viewer in Windows", "📌 Associar .STL/.OBJ/.PLY ao Apex 3D Viewer no Windows"))
                        .on_hover_text(tr(
                            "Registra Apex3DViewer.exe en clic derecho → Abrir con... para cualquier STL del PC",
                            "Registers Apex3DViewer.exe in Windows right-click → Open with... for any 3D mesh",
                            "Registra Apex3DViewer.exe no clique direito → Abrir com... no Windows",
                        ))
                        .clicked()
                    {
                        if let Some(vexe) = crate::core::win_assoc::find_standalone_viewer_exe() {
                            match crate::core::win_assoc::register_windows_open_with(&vexe, true) {
                                Ok(m) => self.status_message = m,
                                Err(e) => self.status_message = e,
                            }
                        } else {
                            self.status_message = tr(
                                "Asegúrate de tener Apex3DViewer.exe en la misma carpeta que ApexDentalCraft.exe.",
                                "Make sure Apex3DViewer.exe is in the same folder as ApexDentalCraft.exe.",
                                "Certifique-se de que Apex3DViewer.exe está na mesma pasta de ApexDentalCraft.exe.",
                            ).to_string();
                        }
                    }
                });
            });

        self.show_settings_window = open;
        if save_scene_default {
            match self.save_active_scene_to_dir(None) {
                Ok(p) => {
                    self.status_message = format!(
                        "✔ {}: {}",
                        tr("Escena guardada", "Scene saved", "Cena salva"),
                        p.display()
                    );
                }
                Err(e) => {
                    self.status_message = format!(
                        "{}: {}",
                        tr("Error guardando escena", "Error saving scene", "Erro ao salvar cena"),
                        e
                    );
                }
            }
        }
        if save_scene_custom {
            let mut dlg = rfd::FileDialog::new().set_title(tr(
                "Seleccionar carpeta para guardar Escena (.apexscene)",
                "Select folder to save Scene (.apexscene)",
                "Selecionar pasta para salvar Cena (.apexscene)",
            ));
            let casos_root = scene_file::default_casos_dir();
            if casos_root.exists() {
                dlg = dlg.set_directory(&casos_root);
            }
            if let Some(folder) = dlg.pick_folder() {
                let case_sub = self
                    .active_case
                    .as_ref()
                    .or(self.case_panel.current_case.as_ref())
                    .map(|c| folder.join(&c.case_id));
                match self.save_active_scene_to_dir(case_sub.as_deref()) {
                    Ok(p) => {
                        self.status_message = format!(
                            "✔ {}: {}",
                            tr("Escena guardada", "Scene saved", "Cena salva"),
                            p.display()
                        );
                    }
                    Err(e) => {
                        self.status_message = format!(
                            "{}: {}",
                            tr("Error guardando escena", "Error saving scene", "Erro ao salvar cena"),
                            e
                        );
                    }
                }
            }
        }
        if open_scene_dialog {
            let mut dlg = rfd::FileDialog::new()
                .set_title(tr(
                    "Abrir Escena o Proyecto Dental (.apexscene / .dentalProject / .dentalCAD)",
                    "Open Dental Scene or Project (.apexscene / .dentalProject / .dentalCAD)",
                    "Abrir Cena ou Projeto Dental (.apexscene / .dentalProject / .dentalCAD)",
                ))
                .add_filter(
                    tr("Escenas y Proyectos Dentales", "Dental Scenes & Projects", "Cenas e Projetos Dentais"),
                    &[
                        scene_file::APEX_SCENE_EXTENSION,
                        "dentalproject",
                        "constructioninfo",
                        "dentalcad",
                        "partialcad",
                        "partialinfo",
                        "scaninfo",
                    ],
                )
                .add_filter(
                    tr("Escena Apex DentalCraft", "Apex DentalCraft Scene", "Cena Apex DentalCraft"),
                    &[scene_file::APEX_SCENE_EXTENSION],
                );
            let casos_root = scene_file::default_casos_dir();
            if casos_root.exists() {
                dlg = dlg.set_directory(&casos_root);
            }
            if let Some(file) = dlg.pick_file() {
                self.show_settings_window = false;
                if cad_interop::is_portable_dental_case_path(&file) {
                    self.open_portable_dental_case_path(&file);
                } else {
                    self.open_apex_scene_path(&file);
                }
            }
        }
        if reload_libs {
            let n = self.library_manager.refresh_libraries().len();
            self.status_message = format!("{} {}", tr("Librerías recargadas:", "Libraries reloaded:", "Bibliotecas recarregadas:"), n);
        }
        if apply_bevel_to_active {
            if let Some(case) = &mut self.active_case {
                case.design_params.margin_bevel_mm = self.settings.default_margin_bevel_mm;
                case.design_params.margin_bevel_angle_deg = self.settings.default_margin_bevel_angle_deg;
                case.design_params.auto_adapt_antagonist = self.settings.default_auto_adapt_antagonist;
                let _ = self.case_manager.save_case(case);
                self.design_panel.rebuild_auxiliary_shells(case);
                self.status_message = format!(
                    "{} ({:.2} mm / {:.0}°) {}.",
                    tr("Bisel marginal", "Margin bevel", "Bisel marginal"),
                    case.design_params.margin_bevel_mm, case.design_params.margin_bevel_angle_deg,
                    tr("aplicado al caso activo", "applied to active case", "aplicado ao caso ativo")
                );
            }
        }
        if changed {
            self.apply_settings_everywhere();
            self.margin_panel.magnetic_snap = self.settings.margin_magnetic_snap_default;
            if let Some(case) = &self.active_case {
                self.margin_panel.refresh_audit(case, false);
            }
            let _ = self.settings.save_to_root(&self.case_manager.root_dir);
            self.status_message = tr(
                "Configuración guardada y aplicada en vivo.",
                "Settings saved and applied live.",
                "Configurações salvas e aplicadas ao vivo.",
            ).to_string();
        }
    }

    pub fn switch_step(&mut self, mut target: WorkflowStep) {
        let waxup_only = self
            .active_case
            .as_ref()
            .or(self.case_panel.current_case.as_ref())
            .map(|c| c.is_diagnostic_waxup_only())
            .unwrap_or(false);
        if target == WorkflowStep::Margin && waxup_only {
            target = if self.step == WorkflowStep::Design {
                WorkflowStep::Viewer
            } else {
                WorkflowStep::Design
            };
        }
        if target == self.step {
            return;
        }

        // Al salir del Módulo 2 (Modelo 3D), invalidar la sesión de Diseño únicamente si hubo cambios
        // geométricos o de alineación oclusal (cambiar solo color/opacidad conserva intacto Diseño).
        if self.step == WorkflowStep::Viewer {
            if self.viewer_panel.geometry_dirty_for_design {
                self.design_panel.loaded_case_id = None;
                self.bridge_sculpt_panel.loaded_case_id = None;
                self.viewer_panel.geometry_dirty_for_design = false;
            }
        }
        if self.step == WorkflowStep::Design {
            if let Some(case) = &mut self.active_case {
                self.design_panel.save_all_restorations(case, &self.case_manager);
            }
        }
        if self.step == WorkflowStep::BridgeSculpt {
            if let Some(case) = &self.active_case {
                self.bridge_sculpt_panel.save_all_bridges(case, &self.case_manager);
            }
        }

        if self.step == WorkflowStep::Margin && target == WorkflowStep::Design {
            if let Some(c) = &mut self.active_case {
                let requires_margin = c
                    .get_active_unit()
                    .map(|u| u.requires_margin())
                    .unwrap_or(true);
                if requires_margin {
                    self.margin_panel.refresh_audit(c, false);
                    if self.margin_panel.margin_ctrl.control_points.len() >= 4
                        && self.margin_panel.margin_audit.blocks_design
                    {
                        self.status_message = self.margin_panel.margin_audit.message.clone();
                        return;
                    }
                    let axis_locked = c
                        .get_active_unit()
                        .map(|u| u.insertion_axis_set)
                        .unwrap_or(false)
                        || c.bridge_group_for_tooth(c.tooth_number).is_some();
                    if self.margin_panel.margin_ctrl.control_points.len() >= 4
                        && self.margin_panel.margin_audit.has_undercut_warning
                        && !axis_locked
                    {
                        let _ = self
                            .margin_panel
                            .auto_optimize_insertion_axis(c, &self.case_manager);
                    }
                    if self.margin_panel.margin_ctrl.control_points.len() >= 4 {
                        self.margin_panel.persist_margin(c, &self.case_manager);
                    }
                }
            }
        }

        if target == WorkflowStep::StlViewer {
            // El Visor STL puede abrirse en cualquier momento (con o sin caso activo).
            // Si está vacío y existe un caso activo, ofrecer/precargar la escena automáticamente.
            if self.stl_viewer_panel.objects.is_empty() {
                if let Some(c) = &self.active_case {
                    self.status_message = self
                        .stl_viewer_panel
                        .load_active_case_scene(c, &self.case_manager);
                } else {
                    self.status_message = tr(
                        "Visor STL 3D listo: arrastra archivos .stl/.obj aquí o pulsa '📂 Abrir STL / OBJ...'.",
                        "3D STL Viewer ready: drag .stl/.obj/.ply files here or click '📂 Open STL / OBJ...'.",
                        "Visor STL 3D pronto: arraste arquivos .stl/.obj aqui ou clique em '📂 Abrir STL / OBJ...'.",
                    ).to_string();
                }
            }
            self.step = WorkflowStep::StlViewer;
            return;
        }

        if target != WorkflowStep::Cases {
            // Sincronizar desde Etapa 1 únicamente al venir de Casos o si no hay caso activo
            if self.step == WorkflowStep::Cases || self.active_case.is_none() {
                if let Some(c) = self
                    .case_panel
                    .ensure_draft_materialized_for_navigation(&self.case_manager)
                {
                    self.active_case = Some(c);
                    self.design_panel.loaded_case_id = None;
                    self.bridge_sculpt_panel.loaded_case_id = None;
                }
            }
            let Some(case_clone) = self.active_case.clone() else {
                self.status_message = tr(
                    "Primero crea o selecciona un caso dental en el Paso 1 (o pulsa '★ Crear Caso Demo').",
                    "First create or select a dental case in Step 1 (or click '★ Create Demo Case').",
                    "Primeiro crie ou selecione um caso odontológico na Etapa 1 (ou clique em '★ Criar Caso Demo').",
                ).to_string();
                return;
            };

            match target {
                WorkflowStep::Viewer => {
                    self.viewer_panel.load_case(&case_clone, &self.case_manager);
                    self.status_message = tr(
                        "Paso 2: Ventanas flotantes desplegables para limpiar, recortar, añadir zócalo o fijar eje de inserción.",
                        "Step 2: Floating tool panels to clean scans, trim, build solid/hollow bases, and set insertion axis.",
                        "Etapa 2: Janelas flutuantes para limpar malhas, recortar, gerar base sólida/oca e definir eixo de inserção.",
                    ).to_string();
                }
                WorkflowStep::Margin => {
                    if let Some(c_mut) = &mut self.active_case {
                        self.margin_panel.load_case(c_mut, &self.case_manager);
                    }
                    self.status_message = tr(
                        "Paso 3: Puro Clic Izq en muñón para margen (Izq+Der borra nodo; Clic Der rota). Pónticos sin margen.",
                        "Step 3: Left-Click on die for finish line (Left+Right deletes node; Right-Drag orbits). Pontics need no margin.",
                        "Etapa 3: Clique Esq no preparo para traçar término (Esq+Dir exclui nó; Clique Dir gira). Pônticos sem término.",
                    ).to_string();
                }
                WorkflowStep::Design => {
                    if let Some(c_mut) = &mut self.active_case {
                        self.design_panel
                            .load_case(c_mut, &self.case_manager, &self.library_manager);
                    }
                    self.status_message = tr(
                        "Paso 4: Todas las piezas visibles | Clic Der rota 360° | Clic Izq edita Gizmo, Morphing, Esculpido y Conectores.",
                        "Step 4: All units visible | Right-Drag orbits 360° | Left-Click edits Gizmo, Morphing, Sculpting & Connectors.",
                        "Etapa 4: Todos os dentes visíveis | Clique Dir gira 360° | Clique Esq edita Gizmo, Morphing, Escultura e Conectores.",
                    ).to_string();
                }
                WorkflowStep::BridgeSculpt => {
                    self.bridge_sculpt_panel.load_case(&case_clone, &self.case_manager, false);
                    self.status_message = tr(
                        "Paso 5 (Diseño Libre): Ajusta Cutback, Núcleo Anatómico y Puentes Unidos con Morphing y Esculpido libre antes de exportar.",
                        "Step 5 (Free Design): Refine Cutback, Anatomical Cores & United Bridges with free Morphing and Sculpting prior to CAM export.",
                        "Etapa 5 (Desenho Livre): Ajuste Cutback, Núcleo Anatômico e Pontes Unidas com Morphing e Escultura livre antes de exportar.",
                    ).to_string();
                }
                WorkflowStep::Export => {
                    self.export_panel.load_case(&case_clone, &self.case_manager);
                    self.status_message = tr(
                        "Exportación CAM: Revisa la auditoría watertight y exporta el STL final (o ábrelo en el Visor STL).",
                        "CAM Export: Verify watertight audit and export final STL/OBJ (or inspect in 3D Viewer).",
                        "Exportação CAM: Verifique a auditoria watertight e exporte o STL final (ou abra no Visor STL).",
                    ).to_string();
                }
                WorkflowStep::Cases | WorkflowStep::StlViewer => {}
            }
        } else {
            self.flush_active_step_to_disk();
            self.case_panel.refresh_cases(&self.case_manager);
            self.library_manager.refresh_libraries();
            if let Some(cur) = self.active_case.clone() {
                self.case_panel.set_active_case(cur);
            }
        }
        self.step = target;
    }

    pub fn trigger_global_undo(&mut self) {
        let did_undo = match self.step {
            WorkflowStep::Cases => {
                let ok = self.case_panel.undo(&self.case_manager);
                if ok {
                    self.active_case = self.case_panel.current_case.clone();
                }
                ok
            }
            WorkflowStep::Viewer => {
                if let Some(case) = &mut self.active_case {
                    self.viewer_panel.undo(case, &self.case_manager)
                } else {
                    false
                }
            }
            WorkflowStep::Margin => {
                if let Some(case) = &mut self.active_case {
                    self.margin_panel.undo(case, &self.case_manager)
                } else {
                    false
                }
            }
            WorkflowStep::Design => {
                if let Some(case) = &mut self.active_case {
                    self.design_panel.undo(case, &self.case_manager)
                } else {
                    false
                }
            }
            WorkflowStep::BridgeSculpt => {
                if let Some(case) = &self.active_case {
                    self.bridge_sculpt_panel.undo(case, &self.case_manager)
                } else {
                    false
                }
            }
            WorkflowStep::Export | WorkflowStep::StlViewer => false,
        };

        if did_undo {
            self.status_message = format!("↺ {} {} (Ctrl + Z).", tr("Deshacer ejecutado en Módulo", "Undo applied in Module", "Desfazer executado no Módulo"), self.step as usize + 1);
        } else {
            self.status_message = tr(
                "No hay más operaciones recientes para deshacer en este módulo.",
                "No more recent actions to undo in this module.",
                "Não há mais ações recentes para desfazer neste módulo.",
            ).to_string();
        }
    }

    pub fn trigger_global_redo(&mut self) {
        let did_redo = match self.step {
            WorkflowStep::Viewer => {
                if let Some(case) = &mut self.active_case {
                    self.viewer_panel.redo(case, &self.case_manager)
                } else {
                    false
                }
            }
            WorkflowStep::Margin => {
                if let Some(case) = &mut self.active_case {
                    self.margin_panel.redo(case, &self.case_manager)
                } else {
                    false
                }
            }
            WorkflowStep::Design => {
                if let Some(case) = &mut self.active_case {
                    self.design_panel.redo(case, &self.case_manager)
                } else {
                    false
                }
            }
            WorkflowStep::BridgeSculpt => {
                if let Some(case) = &self.active_case {
                    self.bridge_sculpt_panel.redo(case, &self.case_manager)
                } else {
                    false
                }
            }
            WorkflowStep::Cases | WorkflowStep::Export | WorkflowStep::StlViewer => false,
        };

        if did_redo {
            self.status_message = format!(
                "↻ {} {} (Ctrl + Y).",
                tr("Rehacer ejecutado en Módulo", "Redo applied in Module", "Refazer executado no Módulo"),
                self.step as usize + 1
            );
        } else {
            self.status_message = tr(
                "No hay operaciones para rehacer en este módulo.",
                "No actions to redo in this module.",
                "Não há ações para refazer neste módulo.",
            ).to_string();
        }
    }
}

impl eframe::App for ApexDentalCraftApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.tablet_snapshot = self.tablet_manager.begin_frame(
            ctx,
            self.settings.tablet_enabled,
            self.settings.tablet_pressure_curve,
        );
        self.viewer_panel.tablet_state = self.tablet_snapshot.clone();
        self.design_panel.tablet_state = self.tablet_snapshot.clone();
        self.bridge_sculpt_panel.tablet_state = self.tablet_snapshot.clone();

        // Arrastrar y soltar archivos de escena, proyectos dentales o mallas 3D (.apexscene/.dentalProject/.dentalCAD/.stl/.obj/.ply/.eoff/.off)
        let dropped_paths: Vec<PathBuf> = ctx.input(|i| {
            i.raw
                .dropped_files
                .iter()
                .filter_map(|f| f.path.clone())
                .filter(|p| {
                    p.is_dir()
                        || scene_file::is_apex_scene_path(p)
                        || cad_interop::is_portable_dental_case_path(p)
                        || cad_interop::is_supported_mesh_path(p)
                })
                .collect()
        });
        if !dropped_paths.is_empty() {
            if let Some(scene_p) = Self::find_dropped_apex_scene(&dropped_paths) {
                self.open_apex_scene_path(&scene_p);
            } else if let Some(ext_p) = Self::find_dropped_portable_case(&dropped_paths) {
                self.open_portable_dental_case_path(&ext_p);
            } else {
                self.status_message = self.stl_viewer_panel.open_files(&dropped_paths);
                if let Some(tab) = self.active_tab_mut() {
                    tab.stl_files = dropped_paths.clone();
                    tab.scene_path = None;
                }
                self.step = WorkflowStep::StlViewer;
            }
        }

        // Atajos globales Ctrl + Z (Deshacer) y Ctrl + Y / Ctrl + Shift + Z (Rehacer)
        let (ctrl_z, ctrl_redo) = ctx.input(|i| {
            let z = i.modifiers.ctrl && !i.modifiers.shift && i.key_pressed(egui::Key::Z);
            let redo = (i.modifiers.ctrl && i.key_pressed(egui::Key::Y))
                || (i.modifiers.ctrl && i.modifiers.shift && i.key_pressed(egui::Key::Z));
            (z, redo)
        });
        if !ctx.wants_keyboard_input() {
            if ctrl_z {
                self.trigger_global_undo();
            } else if ctrl_redo {
                self.trigger_global_redo();
            }
        }

        // Sincronizar título y estado de la pestaña activa antes de dibujar la barra superior
        self.sync_active_tab_metadata();
        let tb_tabs = self.title_bar_tabs();

        // ==================================================================
        // BARRA DE TÍTULO DE VENTANA: Pestañas de casos/escenas + Actualizaciones + Discord + Donar (Ko-fi) + Controles
        // ==================================================================
        let tb_events = theme::show_custom_window_title_bar_full(
            ctx,
            self.app_icon_tex.as_ref(),
            "APEX DENTALCRAFT",
            &tb_tabs,
            Some(&self.updater),
        );
        if tb_events.new_tab_clicked {
            self.open_new_workspace_tab();
        } else if let Some(close_id) = tb_events.close_tab {
            self.close_workspace_tab(close_id);
        } else if let Some(switch_id) = tb_events.switch_tab {
            self.activate_workspace_tab(switch_id);
        }
        if tb_events.update_clicked {
            self.show_updater_modal = true;
            if matches!(
                self.updater.snapshot().phase,
                UpdaterPhase::Idle | UpdaterPhase::UpToDate { .. } | UpdaterPhase::Error { .. }
            ) {
                self.updater.check_in_background(false);
            }
        }
        let mut upd_open = self.show_updater_modal;
        let upd_ctrl = self.updater.clone();
        theme::show_updater_modal(ctx, &mut upd_open, &upd_ctrl, || {
            self.flush_active_step_to_disk();
            let _ = self.settings.save_to_root(&self.case_manager.root_dir);
            if self.active_case.is_some() {
                let _ = self.save_active_scene_to_dir(None);
            }
            self.status_message = tr(
                "✔ Trabajo guardado. Descargando actualización...",
                "✔ Work saved. Downloading update...",
                "✔ Trabalho salvo. Baixando atualização...",
            )
            .to_string();
        });
        self.show_updater_modal = upd_open;

        // ==================================================================
        // CABECERA SUPERIOR: Identidad Apex DentalCraft + Stepper 1..5 + Visor STL + Config + Ctrl+Z
        // ==================================================================
        egui::TopBottomPanel::top("apex_top_bar")
            .exact_height(60.0)
            .frame(
                Frame::NONE
                    .fill(theme::bg_card())
                    .stroke(Stroke::new(1.0_f32, theme::topbar_border()))
                    .inner_margin(Margin::symmetric(12, 8)),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    // Icono oficial Apex DentalCraft
                    if let Some(tex) = &self.app_icon_tex {
                        ui.add(
                            egui::Image::from_texture(tex)
                                .fit_to_exact_size(egui::vec2(38.0, 38.0)),
                        );
                    } else {
                        let (emblem_rect, _) =
                            ui.allocate_exact_size(egui::vec2(36.0, 36.0), egui::Sense::hover());
                        draw_apex_tooth_emblem(ui.painter(), emblem_rect);
                    }

                    ui.label(RichText::new("APEX DENTALCRAFT").strong().size(15.0).color(theme::text_primary()));

                    ui.add_space(8.0);

                    let has_free_design = self
                        .active_case
                        .as_ref()
                        .map(|c| c.needs_free_design_stage())
                        .unwrap_or(false);
                    let waxup_only = self
                        .active_case
                        .as_ref()
                        .map(|c| c.is_diagnostic_waxup_only())
                        .unwrap_or(false);
                    let mut steps = vec![
                        (WorkflowStep::Cases, tr("1. Casos", "1. Cases", "1. Casos")),
                        (WorkflowStep::Viewer, tr("2. Modelo 3D", "2. 3D Model", "2. Modelo 3D")),
                        (WorkflowStep::Margin, tr("3. Margen", "3. Margin", "3. Término")),
                        (WorkflowStep::Design, tr("4. Diseño", "4. Design", "4. Desenho")),
                    ];
                    if has_free_design {
                        steps.push((WorkflowStep::BridgeSculpt, tr("5. Diseño Libre", "5. Free Design", "5. Desenho Livre")));
                        steps.push((WorkflowStep::Export, tr("6. Exportar", "6. Export", "6. Exportar")));
                    } else {
                        steps.push((WorkflowStep::Export, tr("5. Exportar", "5. Export", "5. Exportar")));
                    }
                    steps.push((WorkflowStep::StlViewer, tr("🔍 Visor STL", "🔍 3D Viewer", "🔍 Visor STL")));
                    let mut wanted_step = None;
                    let light = theme::is_light();
                    for (st, title) in steps {
                        let active = self.step == st;
                        let is_stl_v = st == WorkflowStep::StlViewer;
                        let skipped_margin = st == WorkflowStep::Margin && waxup_only;
                        let (fill, txt_col, stroke) = if active {
                            if light {
                                (theme::accent_purple(), Color32::from_rgb(0xFB, 0xF7, 0xEE), Stroke::new(1.2_f32, Color32::from_rgb(0x4C, 0x1D, 0x95)))
                            } else {
                                (CREAM, Color32::from_rgb(0x26, 0x04, 0x33), Stroke::new(1.2_f32, Color32::WHITE))
                            }
                        } else if is_stl_v {
                            if light {
                                (Color32::from_rgb(0xE0, 0xF2, 0xFE), theme::accent_cyan(), Stroke::new(1.0_f32, theme::accent_cyan()))
                            } else {
                                (Color32::from_rgb(0x13, 0x31, 0x3D), theme::accent_cyan(), Stroke::new(1.0_f32, theme::accent_cyan()))
                            }
                        } else if skipped_margin {
                            (
                                theme::bg_deep(),
                                theme::text_muted().gamma_multiply(0.55),
                                Stroke::new(1.0_f32, theme::border_plum().gamma_multiply(0.5)),
                            )
                        } else {
                            (theme::bg_widget(), theme::text_muted(), Stroke::new(1.0_f32, theme::border_plum()))
                        };
                        let btn = egui::Button::new(RichText::new(title).strong().size(11.2).color(txt_col))
                            .fill(fill)
                            .stroke(stroke)
                            .corner_radius(CornerRadius::same(6));
                        if skipped_margin {
                            ui.add_enabled(false, btn).on_disabled_hover_text(tr(
                                "Omitido en Encerado de Diagnóstico: continúa directo de 2. Modelo 3D a 4. Diseño.",
                                "Skipped in Diagnostic Wax-Up: proceed directly from 2. 3D Model to 4. Design.",
                                "Omitido no Enceramento Diagnóstico: siga direto de 2. Modelo 3D para 4. Desenho.",
                            ));
                        } else if ui.add(btn).clicked() {
                            wanted_step = Some(st);
                        }
                    }
                    if let Some(ws) = wanted_step {
                        self.switch_step(ws);
                    }

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        // Settings button
                        let (cfg_fill, cfg_txt) = if self.show_settings_window {
                            (AMETHYST, Color32::WHITE)
                        } else {
                            (theme::bg_card(), theme::text_primary())
                        };
                        if ui
                            .add(
                                egui::Button::new(RichText::new(tr("⚙ Config.", "⚙ Settings", "⚙ Config.")).strong().size(11.0).color(cfg_txt))
                                    .fill(cfg_fill)
                                    .stroke(Stroke::new(1.0_f32, theme::accent_purple_bright()))
                                    .corner_radius(CornerRadius::same(6)),
                            )
                            .on_hover_text(tr("Abrir configuración global de Apex DentalCraft", "Open Apex DentalCraft global settings", "Abrir configurações globais do Apex DentalCraft"))
                            .clicked()
                        {
                            self.show_settings_window = !self.show_settings_window;
                        }

                        ui.add_space(4.0);
                        if ui
                            .add(
                                egui::Button::new(RichText::new("↺ Ctrl+Z").strong().size(11.0).color(theme::text_primary()))
                                    .fill(theme::bg_card())
                                    .stroke(Stroke::new(1.0_f32, theme::accent_purple()))
                                    .corner_radius(CornerRadius::same(6)),
                            )
                            .on_hover_text(tr("Deshacer última acción (Ctrl + Z)", "Undo last action (Ctrl + Z)", "Desfazer última ação (Ctrl + Z)"))
                            .clicked()
                        {
                            self.trigger_global_undo();
                        }

                        if self.case_manager.is_portable {
                            ui.add_space(4.0);
                            let em = theme::accent_emerald();
                            Frame::NONE
                                .fill(Color32::from_rgba_unmultiplied(em.r(), em.g(), em.b(), 28))
                                .stroke(Stroke::new(1.0_f32, em))
                                .corner_radius(CornerRadius::same(5))
                                .inner_margin(Margin::symmetric(5, 2))
                                .show(ui, |ui| {
                                    ui.label(RichText::new("USB").strong().size(9.5).color(em));
                                });
                        }

                        ui.add_space(6.0);
                        let badge = if let Some(c) = &self.active_case {
                            format!("● {} | {}", c.patient_name, c.format_order_summary())
                        } else if self.case_manager.is_portable {
                            "● Portable USB".to_string()
                        } else {
                            "● Offline Native".to_string()
                        };
                        ui.label(RichText::new(badge).strong().size(10.5).color(theme::accent_emerald()));
                    });
                });
            });

        // Ventana flotante de Configuración Global (cuando está abierta)
        self.show_settings_modal(ctx);

        // ==================================================================
        // BARRA DE ESTADO INFERIOR
        // ==================================================================
        egui::TopBottomPanel::bottom("apex_status_bar")
            .exact_height(24.0)
            .frame(
                Frame::NONE
                    .fill(theme::bg_deep())
                    .stroke(Stroke::new(1.0_f32, theme::border_plum()))
                    .inner_margin(Margin::symmetric(12, 3)),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    ui.label(RichText::new(&self.status_message).size(10.5).color(theme::text_muted()));
                });
            });

        // ==================================================================
        // CONTENIDO PRINCIPAL DEL MÓDULO ACTIVO
        // ==================================================================
        theme::set_viewport_bounds(ctx, ctx.available_rect());
        match self.step {
            WorkflowStep::Cases => {
                match self
                    .case_panel
                    .ui(ctx, &self.case_manager, &mut self.library_manager)
                {
                    CasePanelAction::None => {}
                    CasePanelAction::CaseUpdated(c) => {
                        self.active_case = Some(c);
                        self.design_panel.loaded_case_id = None;
                        self.bridge_sculpt_panel.loaded_case_id = None;
                    }
                    CasePanelAction::OrderReset {
                        updated_case,
                        message,
                    } => {
                        self.active_case = updated_case;
                        self.design_panel.loaded_case_id = None;
                        self.bridge_sculpt_panel.loaded_case_id = None;
                        if self.active_case.is_none() {
                            if let Some(tab) = self.active_tab_mut() {
                                tab.case_id = None;
                                tab.active_tooth = None;
                                tab.title = tr("Sin título", "Untitled", "Sem título").to_string();
                            }
                        }
                        self.status_message = message;
                    }
                    CasePanelAction::OpenInViewer(c) => {
                        self.active_case = Some(c);
                        self.switch_step(WorkflowStep::Viewer);
                    }
                    CasePanelAction::OpenInDesign(c) => {
                        self.active_case = Some(c);
                        self.switch_step(WorkflowStep::Design);
                    }
                    CasePanelAction::OpenApexScene(c, scene_path) => {
                        let patient = c.patient_name.clone();
                        self.active_case = Some(c);
                        self.design_panel.loaded_case_id = None;
                        self.bridge_sculpt_panel.loaded_case_id = None;
                        if cad_interop::is_portable_dental_case_path(&scene_path) {
                            let _ = self.stl_viewer_panel.open_external_scene(&scene_path);
                        } else {
                            let _ = self.stl_viewer_panel.open_apex_scene(&scene_path);
                        }
                        if let Some(tab) = self.active_tab_mut() {
                            tab.scene_path = Some(scene_path.clone());
                            tab.stl_files.clear();
                        }
                        self.step = WorkflowStep::StlViewer;
                        self.status_message = format!(
                            "✔ {}: '{}' ({})",
                            tr("Escena abierta", "Scene opened", "Cena aberta"),
                            patient,
                            tr(
                                "editable en Módulos 1–6 y Visor 3D",
                                "editable in Modules 1–6 & 3D Viewer",
                                "editável nos Módulos 1–6 e Visor 3D",
                            )
                        );
                    }
                    CasePanelAction::StatusMessage(msg) => {
                        self.status_message = msg;
                    }
                }
            }
            WorkflowStep::Viewer => {
                if let Some(mut case) = self.active_case.take() {
                    let act = self
                        .viewer_panel
                        .ui(ctx, &mut case, &self.case_manager, &self.renderer);
                    self.active_case = Some(case);
                    if self.viewer_panel.model_colors_dirty {
                        self.viewer_panel.model_colors_dirty = false;
                        self.settings.model_color_mandible =
                            self.viewer_panel.color_for_arch("mandible");
                        self.settings.model_color_maxilla =
                            self.viewer_panel.color_for_arch("maxilla");
                        self.settings.model_color_bite = self.viewer_panel.color_for_arch("bite");
                        self.apply_settings_everywhere();
                        let _ = self.settings.save_to_root(&self.case_manager.root_dir);
                    }
                    self.sync_tablet_quick_toggles();
                    match act {
                        ViewerAction::None => {}
                        ViewerAction::ProceedToMargin => self.switch_step(WorkflowStep::Margin),
                        ViewerAction::ProceedToDesign => self.switch_step(WorkflowStep::Design),
                        ViewerAction::StatusMessage(m) => self.status_message = m,
                    }
                }
            }
            WorkflowStep::Margin => {
                if let Some(mut case) = self.active_case.take() {
                    let act = self
                        .margin_panel
                        .ui(ctx, &mut case, &self.case_manager, &self.renderer);
                    self.active_case = Some(case);
                    match act {
                        MarginAction::None => {}
                        MarginAction::ProceedToDesign => self.switch_step(WorkflowStep::Design),
                        MarginAction::StatusMessage(m) => self.status_message = m,
                    }
                }
            }
            WorkflowStep::Design => {
                if let Some(mut case) = self.active_case.take() {
                    let act = self.design_panel.ui(
                        ctx,
                        &mut case,
                        &self.case_manager,
                        &mut self.library_manager,
                        &self.renderer,
                    );
                    self.active_case = Some(case);
                    if self.design_panel.custom_restoration_color_all_applied
                        && self.design_panel.custom_restoration_color_all
                            != self.settings.custom_restoration_color
                    {
                        self.settings.custom_restoration_color =
                            self.design_panel.custom_restoration_color_all;
                        let _ = self.settings.save_to_root(&self.case_manager.root_dir);
                    }
                    self.sync_tablet_quick_toggles();
                    match act {
                        DesignAction::None => {}
                        DesignAction::ProceedToExport => {
                            let needs_free = self
                                .active_case
                                .as_ref()
                                .map(|c| c.needs_free_design_stage())
                                .unwrap_or(false);
                            if needs_free {
                                self.switch_step(WorkflowStep::BridgeSculpt);
                            } else {
                                self.switch_step(WorkflowStep::Export);
                            }
                        }
                        DesignAction::ReturnToMargin => self.switch_step(WorkflowStep::Margin),
                        DesignAction::StatusMessage(m) => self.status_message = m,
                    }
                }
            }
            WorkflowStep::BridgeSculpt => {
                if let Some(mut case) = self.active_case.take() {
                    let act = self
                        .bridge_sculpt_panel
                        .ui(ctx, &mut case, &self.case_manager, &self.renderer);
                    self.active_case = Some(case);
                    self.sync_tablet_quick_toggles();
                    match act {
                        BridgeSculptAction::None => {}
                        BridgeSculptAction::ReturnToDesign => self.switch_step(WorkflowStep::Design),
                        BridgeSculptAction::ProceedToExport => self.switch_step(WorkflowStep::Export),
                        BridgeSculptAction::StatusMessage(m) => self.status_message = m,
                    }
                }
            }
            WorkflowStep::Export => {
                if let Some(mut case) = self.active_case.take() {
                    let act = self
                        .export_panel
                        .ui(ctx, &mut case, &self.case_manager, &self.renderer);
                    self.active_case = Some(case);
                    match act {
                        ExportAction::None => {}
                        ExportAction::OpenInStlViewer => {
                            if let Some(c) = &self.active_case {
                                self.status_message = self
                                    .stl_viewer_panel
                                    .load_active_case_scene(c, &self.case_manager);
                            }
                            self.step = WorkflowStep::StlViewer;
                        }
                        ExportAction::StatusMessage(m) => {
                            self.status_message = m;
                        }
                    }
                }
            }
            WorkflowStep::StlViewer => {
                let msg = self.stl_viewer_panel.ui(
                    ctx,
                    self.active_case.as_ref(),
                    &self.case_manager,
                    &self.renderer,
                );
                if let Some(m) = msg {
                    self.status_message = m;
                }
            }
        }
    }

    fn on_exit(&mut self, gl: Option<&glow::Context>) {
        if let Some(gl_ctx) = gl {
            if let Ok(mut guard) = self.renderer.lock() {
                guard.destroy(gl_ctx);
            }
        }
    }
}
