//! Módulo 1 (UI): Gestor de Casos, Odontograma en Óvalo Vertical, Escaneos y Librerías Dentales.

use crate::core::cad_interop;
use crate::core::case_manager::{
    find_material_preset, is_anatomical_core_str, is_anterior_fdi, is_diagnostic_waxup_str,
    CaseManager, DentalCase, DesignParameters, DiagnosticWaxUpConfig, OcclusionAlignmentConfig,
    ToothRestorationUnit, ANATOMICAL_CORE_PROCESS, APEX_MATERIAL_PRESETS, APEX_PROCESS_TYPES,
    DIAGNOSTIC_WAXUP_PROCESS, VITA_SHADES,
};
use crate::core::i18n::{self, tr};
use crate::core::library_manager::ToothLibraryManager;
use crate::core::scene_file;
use crate::geometry::mesh_ops::generate_parametric_demo_arch;
use crate::theme::{self};
use crate::ui::odontogram::{
    show_fdi_odontogram, FdiOdontogramState, OdontogramEvent, LOWER_ARCH, UPPER_ARCH,
};
use egui::{CornerRadius, Frame, Margin, RichText, Stroke};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

fn process_supports_implant(proc: &str) -> bool {
    let lo = proc.to_lowercase();
    !is_diagnostic_waxup_str(proc)
        && !lo.contains("póntico")
        && !lo.contains("pontico")
        && !lo.contains("pontic")
        && !lo.contains("carilla")
        && !lo.contains("veneer")
        && !lo.contains("faceta")
        && !lo.contains("incrust")
        && !lo.contains("inlay")
        && !lo.contains("onlay")
}

fn process_supports_cutback(proc: &str) -> bool {
    let lo = proc.to_lowercase();
    !is_diagnostic_waxup_str(proc)
        && !is_anatomical_core_str(proc)
        && !lo.contains("póntico")
        && !lo.contains("pontico")
        && !lo.contains("pontic")
        && !lo.contains("carilla")
        && !lo.contains("veneer")
        && !lo.contains("faceta")
        && !lo.contains("incrust")
        && !lo.contains("inlay")
        && !lo.contains("onlay")
}

pub enum CasePanelAction {
    None,
    OpenInViewer(DentalCase),
    OpenInDesign(DentalCase),
    CaseUpdated(DentalCase),
    OrderReset {
        updated_case: Option<DentalCase>,
        message: String,
    },
    OpenApexScene(DentalCase, PathBuf),
    StatusMessage(String),
}

pub struct CasePanelState {
    pub search_query: String,
    pub cases_cache: Vec<DentalCase>,
    pub current_case: Option<DentalCase>,
    pub draft_restorations: BTreeMap<i32, ToothRestorationUnit>,
    pub odontogram: FdiOdontogramState,
    pub undo_stack: Vec<(BTreeMap<i32, ToothRestorationUnit>, Vec<i32>)>,

    pub selected_process_idx: usize,
    pub selected_material_idx: usize,
    pub selected_shade_idx: usize,
    pub implant_crown_checked: bool,
    pub cutback_checked: bool,
    pub patient_name: String,
    pub doctor_name: String,
    pub notes: String,
    pub show_reset_order_confirm: bool,
}

impl CasePanelState {
    pub fn new(case_manager: &CaseManager) -> Self {
        let mut st = Self {
            search_query: String::new(),
            cases_cache: Vec::new(),
            current_case: None,
            draft_restorations: BTreeMap::new(),
            odontogram: FdiOdontogramState::default(),
            undo_stack: Vec::new(),
            selected_process_idx: 0,
            selected_material_idx: 0,
            selected_shade_idx: 1, // A2
            implant_crown_checked: false,
            cutback_checked: false,
            patient_name: String::new(),
            doctor_name: String::new(),
            notes: String::new(),
            show_reset_order_confirm: false,
        };
        st.refresh_cases(case_manager);
        if let Some(first) = st.cases_cache.first().cloned() {
            st.set_active_case(first);
        }
        st
    }

    pub fn refresh_cases(&mut self, case_manager: &CaseManager) {
        self.cases_cache = case_manager.list_cases();
    }

    pub fn set_active_case(&mut self, case: DentalCase) {
        self.undo_stack.clear();
        self.draft_restorations = case.restorations.clone();
        self.odontogram.set_single(case.tooth_number);
        self.patient_name = case.patient_name.clone();
        self.doctor_name = case.doctor_name.clone();
        self.notes = case.notes.clone();
        self.implant_crown_checked = false;
        self.cutback_checked = false;
        self.show_reset_order_confirm = false;
        if let Some(u) = case.get_active_unit() {
            if let Some(pi) = APEX_PROCESS_TYPES
                .iter()
                .position(|&p| {
                    p == u.process_type
                        || (is_diagnostic_waxup_str(&u.process_type) && p == DIAGNOSTIC_WAXUP_PROCESS)
                        || (is_anatomical_core_str(&u.process_type) && p == ANATOMICAL_CORE_PROCESS)
                })
            {
                self.selected_process_idx = pi;
            }
            if let Some(mi) = APEX_MATERIAL_PRESETS.iter().position(|m| m.name == u.material) {
                self.selected_material_idx = mi;
            }
            if let Some(si) = VITA_SHADES.iter().position(|&s| s == u.shade) {
                self.selected_shade_idx = si;
            }
            self.implant_crown_checked = u.is_implant_crown();
            self.cutback_checked = u.is_cutback();
        }
        self.current_case = Some(case);
    }

    pub fn push_undo(&mut self) {
        self.undo_stack
            .push((self.draft_restorations.clone(), self.odontogram.get_selected_vec()));
        if self.undo_stack.len() > 25 {
            self.undo_stack.remove(0);
        }
    }

    pub fn undo(&mut self, case_manager: &CaseManager) -> bool {
        let Some((prev_draft, prev_sel)) = self.undo_stack.pop() else {
            return false;
        };
        self.draft_restorations = prev_draft;
        self.odontogram.selected_teeth = prev_sel.iter().copied().collect();
        self.odontogram.selected_tooth = prev_sel.last().copied();
        self.sync_draft_to_case(case_manager);
        true
    }

    /// Reinicia todas las piezas del odontograma, conectores, márgenes, modelos procesados y diseños
    /// de la orden activa conservando únicamente los escaneos originales sin alterar (`raw/`).
    pub fn reset_active_order_keep_scans(&mut self, case_manager: &CaseManager) -> Option<DentalCase> {
        self.draft_restorations.clear();
        self.odontogram.clear();
        self.undo_stack.clear();
        self.selected_process_idx = 0;
        self.selected_material_idx = 0;
        self.selected_shade_idx = 1; // A2
        self.implant_crown_checked = false;
        self.cutback_checked = false;
        self.show_reset_order_confirm = false;

        let case = self.current_case.as_mut()?;
        let case_dir = case_manager.get_case_dir(&case.case_id);
        for sub in ["working", "design"] {
            let sub_dir = case_dir.join(sub);
            if let Ok(entries) = std::fs::read_dir(&sub_dir) {
                for entry in entries.flatten() {
                    let p = entry.path();
                    if p.is_file() {
                        let _ = std::fs::remove_file(&p);
                    }
                }
            }
        }

        case.restorations.clear();
        case.bridge_connectors.clear();
        case.margin_points.clear();
        case.margin_control_points.clear();
        case.crown_design_path = None;
        case.last_export_path = None;
        case.design_params = DesignParameters::default();
        case.waxup_config = DiagnosticWaxUpConfig::default();
        case.occlusion_config = OcclusionAlignmentConfig::default();
        case.restoration_type = "Corona Individual — Zirconia Monolítica".to_string();
        case.shade = "A2".to_string();
        case.scans_working = case.scans_raw.clone();
        for val in case.scans_trimmed.values_mut() {
            *val = None;
        }
        case.updated_at = chrono::Local::now().format("%Y-%m-%dT%H:%M:%S").to_string();

        // Guardar metadata limpia sin re-inyectar unidad fantasma #36
        let meta_path = case_dir.join("case_metadata.json");
        if let Ok(text) = serde_json::to_string_pretty(case) {
            let _ = std::fs::write(meta_path, text);
        }
        let cloned = case.clone();
        self.refresh_cases(case_manager);
        Some(cloned)
    }

    /// Reinicia por completo el formulario de la orden (odontograma, piezas, puentes, opciones y
    /// datos clínicos en blanco), desvinculando la orden activa sin borrar archivos guardados previos.
    pub fn reset_complete_order_blank(&mut self) {
        self.current_case = None;
        self.draft_restorations.clear();
        self.odontogram.clear();
        self.undo_stack.clear();
        self.selected_process_idx = 0;
        self.selected_material_idx = 0;
        self.selected_shade_idx = 1; // A2
        self.implant_crown_checked = false;
        self.cutback_checked = false;
        self.patient_name.clear();
        self.doctor_name.clear();
        self.notes.clear();
        self.show_reset_order_confirm = false;
    }

    fn sync_draft_to_case(&mut self, case_manager: &CaseManager) -> Option<DentalCase> {
        let mut updated = None;
        if let Some(case) = &mut self.current_case {
            if !self.draft_restorations.is_empty() {
                case.restorations = self.draft_restorations.clone();
                if let Some(sel) = self.odontogram.selected_tooth {
                    if case.restorations.contains_key(&sel) {
                        case.set_active_tooth(sel);
                    } else if let Some(&first) = case.restorations.keys().next() {
                        case.set_active_tooth(first);
                    }
                } else if let Some(&first) = case.restorations.keys().next() {
                    case.set_active_tooth(first);
                }
                if let Some((rt, sh)) = case
                    .get_active_unit()
                    .map(|u| (format!("{} — {}", u.process_type, u.material), u.shade.clone()))
                {
                    case.restoration_type = rt;
                    case.shade = sh;
                }
                let _ = case_manager.save_case(case);
                updated = Some(case.clone());
            }
        }
        if updated.is_some() {
            self.cases_cache = case_manager.list_cases();
        }
        updated
    }

    /// Si existe un caso activo pero el odontograma quedó vacío (ej. tras `↺ Reiniciar Orden` conservando
    /// escaneos) y el usuario avanza a otro módulo, materializa automáticamente la pieza seleccionada
    /// con el Proceso (ej. `Núcleo Anatómico`), Material, VITA, Implante y Cutback actuales del formulario.
    pub fn ensure_draft_materialized_for_navigation(
        &mut self,
        case_manager: &CaseManager,
    ) -> Option<DentalCase> {
        if self.current_case.is_some() && self.draft_restorations.is_empty() {
            let fdi = self
                .odontogram
                .selected_tooth
                .or_else(|| self.current_case.as_ref().map(|c| c.tooth_number))
                .unwrap_or(36);
            self.odontogram.set_single(fdi);
            let proc = APEX_PROCESS_TYPES[self.selected_process_idx];
            let mat = APEX_MATERIAL_PRESETS[self.selected_material_idx].name;
            let shade = VITA_SHADES[self.selected_shade_idx];
            let mut u = ToothRestorationUnit::from_material_preset(fdi, proc, mat, shade, Vec::new());
            if u.supports_implant_channel() {
                u.implant_config.enabled = self.implant_crown_checked;
            }
            if u.supports_cutback() {
                u.cutback_enabled = self.cutback_checked;
            }
            self.draft_restorations.insert(fdi, u);
            return self.sync_draft_to_case(case_manager);
        }
        self.sync_draft_to_case(case_manager)
            .or_else(|| self.current_case.clone())
    }

    fn toggle_connector(&mut self, t1: i32, t2: i32, connect: bool, case_manager: &CaseManager) -> Option<DentalCase> {
        self.push_undo();
        let mat = APEX_MATERIAL_PRESETS[self.selected_material_idx].name;
        let shade = VITA_SHADES[self.selected_shade_idx];

        for fdi in [t1, t2] {
            self.draft_restorations.entry(fdi).or_insert_with(|| {
                let mut u = ToothRestorationUnit::from_material_preset(
                    fdi,
                    if connect { "Pilar de Puente" } else { "Corona Individual" },
                    mat,
                    shade,
                    Vec::new(),
                );
                if u.supports_implant_channel() {
                    u.implant_config.enabled = self.implant_crown_checked;
                }
                u
            });
        }
        if connect {
            if let Some(u1) = self.draft_restorations.get_mut(&t1) {
                if !u1.connected_to.contains(&t2) {
                    u1.connected_to.push(t2);
                    u1.connected_to.sort_unstable();
                }
                if u1.process_type == "Corona Individual" {
                    u1.process_type = "Pilar de Puente".to_string();
                }
            }
            if let Some(u2) = self.draft_restorations.get_mut(&t2) {
                if !u2.connected_to.contains(&t1) {
                    u2.connected_to.push(t1);
                    u2.connected_to.sort_unstable();
                }
                if u2.process_type == "Corona Individual" {
                    u2.process_type = "Pilar de Puente".to_string();
                }
            }
        } else {
            if let Some(u1) = self.draft_restorations.get_mut(&t1) {
                u1.connected_to.retain(|&x| x != t2);
                if u1.connected_to.is_empty()
                    && matches!(u1.process_type.as_str(), "Pilar de Puente" | "Póntico de Puente")
                {
                    u1.process_type = "Corona Individual".to_string();
                }
            }
            if let Some(u2) = self.draft_restorations.get_mut(&t2) {
                u2.connected_to.retain(|&x| x != t1);
                if u2.connected_to.is_empty()
                    && matches!(u2.process_type.as_str(), "Pilar de Puente" | "Póntico de Puente")
                {
                    u2.process_type = "Corona Individual".to_string();
                }
            }
        }
        self.sync_draft_to_case(case_manager)
    }

    pub fn create_demo_case(
        &mut self,
        case_manager: &CaseManager,
        library_manager: &ToothLibraryManager,
    ) -> Result<DentalCase, String> {
        let mut units = BTreeMap::new();
        units.insert(
            36,
            ToothRestorationUnit::from_material_preset(
                36,
                "Corona Individual",
                APEX_MATERIAL_PRESETS[0].name,
                "A2",
                Vec::new(),
            ),
        );
        units.insert(
            11,
            ToothRestorationUnit::from_material_preset(
                11,
                "Carilla Estética (Veneer)",
                APEX_MATERIAL_PRESETS[2].name,
                "A1",
                Vec::new(),
            ),
        );
        units.insert(
            21,
            ToothRestorationUnit::from_material_preset(
                21,
                "Carilla Estética (Veneer)",
                APEX_MATERIAL_PRESETS[2].name,
                "A1",
                Vec::new(),
            ),
        );
        units.insert(
            24,
            ToothRestorationUnit::from_material_preset(
                24,
                "Pilar de Puente",
                APEX_MATERIAL_PRESETS[1].name,
                "A2",
                vec![25],
            ),
        );
        units.insert(
            25,
            ToothRestorationUnit::from_material_preset(
                25,
                "Póntico de Puente",
                APEX_MATERIAL_PRESETS[1].name,
                "A2",
                vec![24, 26],
            ),
        );
        units.insert(
            26,
            ToothRestorationUnit::from_material_preset(
                26,
                "Pilar de Puente",
                APEX_MATERIAL_PRESETS[1].name,
                "A2",
                vec![25],
            ),
        );

        let mut demo = case_manager.create_case(
            "Paciente_Demo_MultiProceso",
            "Apex Dental Lab",
            36,
            "Corona Individual — Zirconia Monolítica (3Y-TZP Alta Resistencia)",
            "A2",
            "Orden multi-proceso: Corona #36, Carillas individuales #11/#21 (○) y Puente #24-●-#25-●-#26.",
            units,
        )?;

        let case_dir = case_manager.get_case_dir(&demo.case_id);
        let mand_tmp = case_dir.join("raw").join("_src_mand.stl");
        let max_tmp = case_dir.join("raw").join("_src_max.stl");

        if let Some(real_mand) = library_manager.find_demo_asset("demo_mandible_prep36.stl") {
            let _ = case_manager.import_scan(&mut demo, "mandible", &real_mand);
        } else {
            let m = generate_parametric_demo_arch(false);
            let _ = m.save_stl_binary(&mand_tmp);
            let _ = case_manager.import_scan(&mut demo, "mandible", &mand_tmp);
            let _ = std::fs::remove_file(&mand_tmp);
        }

        if let Some(real_max) = library_manager.find_demo_asset("demo_maxilla_antagonist.stl") {
            let _ = case_manager.import_scan(&mut demo, "maxilla", &real_max);
        } else {
            let m = generate_parametric_demo_arch(true);
            let _ = m.save_stl_binary(&max_tmp);
            let _ = case_manager.import_scan(&mut demo, "maxilla", &max_tmp);
            let _ = std::fs::remove_file(&max_tmp);
        }

        self.refresh_cases(case_manager);
        self.set_active_case(demo.clone());
        Ok(demo)
    }

    pub fn ui(
        &mut self,
        ctx: &egui::Context,
        case_manager: &CaseManager,
        library_manager: &mut ToothLibraryManager,
    ) -> CasePanelAction {
        let mut action = CasePanelAction::None;

        let card_frame = Frame::NONE
            .fill(theme::bg_panel())
            .stroke(Stroke::new(1.0_f32, theme::border_plum()))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(10));

        // ==================================================================
        // COLUMNA IZQUIERDA (260 px): Órdenes Locales Guardadas
        // ==================================================================
        egui::SidePanel::left("case_left_col")
            .exact_width(265.0)
            .resizable(false)
            .frame(Frame::NONE.fill(theme::bg_main()).inner_margin(Margin::same(8)))
            .show(ctx, |ui| {
                card_frame.show(ui, |ui| {
                    ui.set_min_height(ui.available_height());
                    ui.label(RichText::new(tr("Órdenes Locales — Apex Lab", "Local Orders — Apex Lab", "Ordens Locais — Apex Lab")).strong().size(13.5).color(theme::text_primary()));
                    ui.label(
                        RichText::new(format!("{}: {}", tr("Ruta", "Path", "Pasta"), case_manager.root_dir.display()))
                            .size(10.0)
                            .color(theme::text_muted()),
                    );
                    ui.add(
                        egui::TextEdit::singleline(&mut self.search_query)
                            .hint_text(tr("Filtrar orden o diente...", "Filter order or tooth...", "Filtrar ordem ou dente..."))
                            .desired_width(f32::INFINITY),
                    );
                    ui.add_space(4.0);

                    let q = self.search_query.trim().to_lowercase();
                    let active_id = self.current_case.as_ref().map(|c| c.case_id.clone());
                    let mut clicked_case: Option<String> = None;

                    let list_h = (ui.available_height() - 134.0).max(120.0);
                    egui::ScrollArea::vertical().max_height(list_h).show(ui, |ui| {
                        for c in &self.cases_cache {
                            let summary = c.format_order_summary();
                            let hay = format!("{} {} {} {}", c.patient_name, c.doctor_name, summary, c.restoration_type)
                                .to_lowercase();
                            if !q.is_empty() && !hay.contains(&q) {
                                continue;
                            }
                            let is_sel = active_id.as_deref() == Some(c.case_id.as_str());
                            let has_max = if c.scans_raw.get("maxilla").and_then(|o| o.as_ref()).is_some() { "Max✔" } else { "Max-" };
                            let has_man = if c.scans_raw.get("mandible").and_then(|o| o.as_ref()).is_some() { "Mand✔" } else { "Mand-" };
                            let label = format!(
                                "{} ({} {})\n{}\n[{} / {}]",
                                c.patient_name,
                                c.restorations.len(),
                                tr("pza", "unit", "dente"),
                                summary,
                                has_max,
                                has_man
                            );
                            if ui.selectable_label(is_sel, RichText::new(label).size(11.0)).clicked() {
                                clicked_case = Some(c.case_id.clone());
                            }
                            ui.separator();
                        }
                    });

                    if let Some(cid) = clicked_case {
                        if let Ok(loaded) = case_manager.load_case(&cid) {
                            self.set_active_case(loaded.clone());
                            action = CasePanelAction::CaseUpdated(loaded);
                        }
                    }

                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        if ui.button(tr("+ Nueva", "+ New", "+ Nova")).clicked() {
                            self.current_case = None;
                            self.draft_restorations.clear();
                            self.undo_stack.clear();
                            self.odontogram.clear();
                            self.implant_crown_checked = false;
                            self.cutback_checked = false;
                            self.patient_name.clear();
                            self.doctor_name.clear();
                            self.notes.clear();
                        }
                        if theme::danger_button(ui, tr("Eliminar", "Delete", "Excluir")).clicked() {
                            if let Some(c) = self.current_case.take() {
                                let _ = case_manager.delete_case(&c.case_id);
                                self.draft_restorations.clear();
                                self.odontogram.clear();
                                self.refresh_cases(case_manager);
                                action = CasePanelAction::StatusMessage(tr("Caso eliminado del disco local.", "Case deleted from local disk.", "Caso excluído do disco local.").to_string());
                            }
                        }
                    });
                    ui.add_space(4.0);
                    if ui
                        .add_sized(
                            [ui.available_width(), 28.0],
                            egui::Button::new(
                                RichText::new(tr(
                                    "📂 Abrir Escena / Proyecto CAD",
                                    "📂 Open Scene / CAD Project",
                                    "📂 Abrir Cena / Projeto CAD",
                                ))
                                .strong()
                                .size(11.0)
                                .color(theme::text_primary()),
                            )
                            .fill(theme::bg_card())
                            .stroke(Stroke::new(1.0_f32, theme::accent_emerald())),
                        )
                        .clicked()
                    {
                        let mut dlg = rfd::FileDialog::new()
                            .set_title(tr(
                                "Abrir Escena o Proyecto Dental (.apexscene / .dentalProject / .constructionInfo / .dentalCAD)",
                                "Open Dental Scene or Project (.apexscene / .dentalProject / .constructionInfo / .dentalCAD)",
                                "Abrir Cena ou Projeto Dental (.apexscene / .dentalProject / .constructionInfo / .dentalCAD)",
                            ))
                            .add_filter(
                                tr("Escenas y Proyectos Dentales", "Dental Scenes & Projects", "Cenas e Projetos Dentais"),
                                &[
                                    "apexscene",
                                    "dentalproject",
                                    "constructioninfo",
                                    "dentalcad",
                                    "partialcad",
                                    "partialinfo",
                                    "scaninfo",
                                ],
                            )
                            .add_filter("Escena Apex DentalCraft (.apexscene)", &["apexscene"]);
                        let casos_root = scene_file::default_casos_dir();
                        if casos_root.exists() {
                            dlg = dlg.set_directory(&casos_root);
                        }
                        if let Some(scene_path) = dlg.pick_file() {
                            if cad_interop::is_portable_dental_case_path(&scene_path) {
                                match cad_interop::import_external_case_into_case_manager(&scene_path, case_manager) {
                                    Ok((loaded, _bundle)) => {
                                        self.refresh_cases(case_manager);
                                        self.set_active_case(loaded.clone());
                                        action = CasePanelAction::OpenApexScene(loaded, scene_path);
                                    }
                                    Err(e) => {
                                        action = CasePanelAction::StatusMessage(format!(
                                            "{}: {}",
                                            tr("Error importando proyecto/escena CAD", "Error importing CAD project/scene", "Erro ao importar projeto/cena CAD"),
                                            e
                                        ));
                                    }
                                }
                            } else {
                                match scene_file::import_scene_into_case_manager(&scene_path, case_manager)
                                {
                                    Ok((loaded, _scene)) => {
                                        self.refresh_cases(case_manager);
                                        self.set_active_case(loaded.clone());
                                        action = CasePanelAction::OpenApexScene(loaded, scene_path);
                                    }
                                    Err(e) => {
                                        action = CasePanelAction::StatusMessage(format!(
                                            "{}: {}",
                                            tr("Error abriendo escena", "Error opening scene", "Erro ao abrir cena"),
                                            e
                                        ));
                                    }
                                }
                            }
                        }
                    }
                    ui.add_space(4.0);
                    if ui
                        .add_sized(
                            [ui.available_width(), 32.0],
                            egui::Button::new(RichText::new(tr("★ Crear Caso Demo Multi-Proceso", "★ Create Multi-Unit Demo Case", "★ Criar Caso Demo Multi-Processo")).strong().color(theme::CREAM))
                                .fill(theme::accent_purple()),
                        )
                        .clicked()
                    {
                        match self.create_demo_case(case_manager, library_manager) {
                            Ok(demo) => action = CasePanelAction::CaseUpdated(demo),
                            Err(e) => action = CasePanelAction::StatusMessage(format!("{} {}", tr("Error demo:", "Demo error:", "Erro demo:"), e)),
                        }
                    }
                });
            });

        // ==================================================================
        // COLUMNA DERECHA ESTRECHA (255 px — Sección 2): Escaneos y Librerías
        // ==================================================================
        egui::SidePanel::right("case_right_col")
            .exact_width(260.0)
            .resizable(false)
            .frame(Frame::NONE.fill(theme::bg_main()).inner_margin(Margin::same(8)))
            .show(ctx, |ui| {
                let mut any_scan = false;
                card_frame.show(ui, |ui| {
                    ui.label(RichText::new(tr("2. Escaneos 3D (STL/OBJ/PLY/EOFF)", "2. 3D Scans (STL/OBJ/PLY/EOFF)", "2. Escaneamentos 3D (STL/OBJ/PLY/EOFF)")).strong().size(13.0).color(theme::text_primary()));
                    if let Some(case) = &self.current_case {
                        ui.label(RichText::new(&case.patient_name).strong().color(theme::text_primary()));
                        ui.label(RichText::new(case.format_order_summary()).size(10.5).color(theme::text_muted()));
                    } else {
                        ui.label(RichText::new(tr("Ningún caso activo", "No active case", "Nenhum caso ativo")).color(theme::text_muted()));
                    }
                    ui.separator();

                    let has_case = self.current_case.is_some();
                    let mut scan_to_import: Option<&'static str> = None;
                    let mut scan_to_remove: Option<&'static str> = None;

                    for (key, title) in [
                        ("maxilla", tr("Maxilar Superior", "Upper Jaw (Maxilla)", "Arcada Superior (Maxila)")),
                        ("mandible", tr("Mandíbula Inferior", "Lower Jaw (Mandible)", "Arcada Inferior (Mandíbula)")),
                        ("bite", tr("Mordida / Oclusión", "Bite / Buccal Occlusion", "Registro Oclusal / Mordida")),
                    ] {
                        let existing = self
                            .current_case
                            .as_ref()
                            .and_then(|c| c.scans_raw.get(key))
                            .and_then(|o| o.as_ref())
                            .cloned();
                        let has_existing = existing.is_some();
                        if has_existing {
                            any_scan = true;
                        }
                        ui.horizontal(|ui| {
                            ui.vertical(|ui| {
                                ui.set_max_width(126.0);
                                ui.label(RichText::new(title).strong().size(11.0));
                                if let Some(rel) = existing {
                                    let fname = Path::new(&rel)
                                        .file_name()
                                        .and_then(|s| s.to_str())
                                        .unwrap_or(&rel);
                                    ui.add(
                                        egui::Label::new(
                                            RichText::new(format!("✔ {}", fname))
                                                .size(10.0)
                                                .color(theme::accent_emerald()),
                                        )
                                        .truncate(),
                                    );
                                } else {
                                    ui.label(RichText::new(tr("Pendiente", "Pending", "Pendente")).size(10.0).color(theme::text_muted()));
                                }
                            });
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if ui.add_enabled(has_case, egui::Button::new(tr("Cargar...", "Load...", "Carregar..."))).clicked() {
                                    scan_to_import = Some(key);
                                }
                                if has_existing {
                                    let (del_fg, del_bg) = if theme::is_light() {
                                        (
                                            egui::Color32::from_rgb(0xBE, 0x12, 0x3C),
                                            egui::Color32::from_rgb(0xFD, 0xE2, 0xE7),
                                        )
                                    } else {
                                        (theme::DANGER_FG, theme::DANGER_BG)
                                    };
                                    let del_btn = egui::Button::new(
                                        RichText::new("✕").strong().size(10.5).color(del_fg),
                                    )
                                    .fill(del_bg)
                                    .min_size(egui::vec2(22.0, 20.0));
                                    if ui
                                        .add(del_btn)
                                        .on_hover_text(tr(
                                            "Quitar / deshacer escaneo de esta arcada",
                                            "Remove scan from this arch",
                                            "Remover escaneamento desta arcada",
                                        ))
                                        .clicked()
                                    {
                                        scan_to_remove = Some(key);
                                    }
                                }
                            });
                        });
                        ui.add_space(3.0);
                    }

                    if let Some(scan_key) = scan_to_remove {
                        if let Some(case) = &mut self.current_case {
                            match case_manager.remove_scan(case, scan_key) {
                                Ok(_) => {
                                    let c = case.clone();
                                    self.refresh_cases(case_manager);
                                    action = CasePanelAction::CaseUpdated(c);
                                }
                                Err(e) => action = CasePanelAction::StatusMessage(e),
                            }
                        }
                    }

                    if let Some(scan_key) = scan_to_import {
                        if let Some(path) = rfd::FileDialog::new()
                            .set_title(format!("{} ({})", tr("Importar escaneo", "Import scan", "Importar escaneamento"), scan_key.to_uppercase()))
                            .add_filter(tr("Mallas 3D", "3D Meshes", "Malhas 3D"), &["stl", "obj", "ply", "eoff", "off"])
                            .pick_file()
                        {
                            if let Some(case) = &mut self.current_case {
                                match case_manager.import_scan(case, scan_key, &path) {
                                    Ok(_) => {
                                        case.occlusion_config
                                            .set_arch_mat4(scan_key, glam::Mat4::IDENTITY);
                                        let _ = case_manager.save_case(case);
                                        let c = case.clone();
                                        self.refresh_cases(case_manager);
                                        action = CasePanelAction::CaseUpdated(c);
                                    }
                                    Err(e) => action = CasePanelAction::StatusMessage(e),
                                }
                            }
                        }
                    }

                    ui.separator();
                    if let Some(case) = &mut self.current_case {
                        ui.label(RichText::new(tr("Arcada de Trabajo:", "Working Arch:", "Arcada de Trabalho:")).size(11.0).color(theme::text_muted()));
                        let mut changed = false;
                        egui::ComboBox::from_id_salt("prep_arch_combo")
                            .width(ui.available_width())
                            .selected_text(if case.prep_arch == "maxilla" {
                                tr("Maxilar (11-28)", "Upper / Maxilla (11-28)", "Maxila (11-28)")
                            } else {
                                tr("Mandíbula (31-48)", "Lower / Mandible (31-48)", "Mandíbula (31-48)")
                            })
                            .show_ui(ui, |ui| {
                                if ui.selectable_value(&mut case.prep_arch, "mandible".to_string(), tr("Mandíbula (31-48)", "Lower / Mandible (31-48)", "Mandíbula (31-48)")).clicked() {
                                    case.insertion_axis = [0.0, 0.0, 1.0];
                                    changed = true;
                                }
                                if ui.selectable_value(&mut case.prep_arch, "maxilla".to_string(), tr("Maxilar (11-28)", "Upper / Maxilla (11-28)", "Maxila (11-28)")).clicked() {
                                    case.insertion_axis = [0.0, 0.0, -1.0];
                                    changed = true;
                                }
                            });
                        if changed {
                            let _ = case_manager.save_case(case);
                        }
                    }
                });

                ui.add_space(8.0);
                card_frame.show(ui, |ui| {
                    ui.label(RichText::new(tr("Librerías Dentales", "Tooth Libraries", "Bibliotecas Dentárias")).strong().size(13.0).color(theme::text_primary()));
                    for lib in library_manager.list_libraries() {
                        ui.label(
                            RichText::new(format!("• {} ({} FDI)", lib.display_name, lib.fdi_map.len()))
                                .size(10.5)
                                .color(theme::text_muted()),
                        );
                    }
                    ui.add_space(4.0);
                    if ui
                        .add_sized([ui.available_width(), 28.0], egui::Button::new(tr("+ Carpeta de Dientes...", "+ Tooth Folder...", "+ Pasta de Dentes...")))
                        .clicked()
                    {
                        if let Some(folder) = rfd::FileDialog::new()
                            .set_title(tr("Seleccionar Carpeta con Librería Dental (.STL/.OBJ/.PLY/.EOFF/.OFF)", "Select Dental Library Folder (.STL/.OBJ/.PLY/.EOFF/.OFF)", "Selecionar Pasta de Biblioteca Dental (.STL/.OBJ/.PLY/.EOFF/.OFF)"))
                            .pick_folder()
                        {
                            match library_manager.import_library_from_folder(&folder) {
                                Ok(info) => {
                                    action = CasePanelAction::StatusMessage(format!(
                                        "{} '{}' ({} FDI).",
                                        tr("Librería instalada:", "Library installed:", "Biblioteca instalada:"),
                                        info.display_name,
                                        info.fdi_map.len()
                                    ));
                                }
                                Err(e) => action = CasePanelAction::StatusMessage(e),
                            }
                        }
                    }
                });

                ui.add_space(10.0);
                let open_enabled = self.current_case.is_some() && any_scan;
                let is_waxup_only = self
                    .current_case
                    .as_ref()
                    .map(|c| c.is_diagnostic_waxup_only())
                    .unwrap_or(false);
                ui.add_enabled_ui(open_enabled, |ui| {
                    let (cta_fill, cta_txt) = if theme::is_light() {
                        (theme::accent_purple(), egui::Color32::from_rgb(0xFB, 0xF7, 0xEE))
                    } else {
                        (theme::CREAM, egui::Color32::from_rgb(0x23, 0x03, 0x2E))
                    };
                    if ui
                        .add_sized(
                            [ui.available_width(), 36.0],
                            egui::Button::new(
                                RichText::new(tr("Abrir en 2. Modelo 3D  →", "Open in 2. 3D Model  →", "Abrir no 2. Modelo 3D  →"))
                                    .strong()
                                    .color(cta_txt),
                            )
                            .fill(cta_fill),
                        )
                        .clicked()
                    {
                        if let Some(c) = self.ensure_draft_materialized_for_navigation(case_manager) {
                            action = CasePanelAction::OpenInViewer(c);
                        }
                    }
                    if is_waxup_only {
                        ui.add_space(4.0);
                        if theme::accent_button(
                            ui,
                            tr(
                                "★ Ir Directo a 4. Diseño (Wax-Up)  →",
                                "★ Skip Margin → 4. Design (Wax-Up)  →",
                                "★ Ir Direto a 4. Desenho (Wax-Up)  →",
                            ),
                        )
                        .clicked()
                        {
                            if let Some(c) = self.ensure_draft_materialized_for_navigation(case_manager) {
                                action = CasePanelAction::OpenInDesign(c);
                            }
                        }
                    }
                });
            });

        // ==================================================================
        // ZONA CENTRAL: Sub-columna 1A (Odontograma Vertical) + 1B (Multi-Proceso)
        // ==================================================================
        egui::CentralPanel::default()
            .frame(Frame::NONE.fill(theme::bg_main()).inner_margin(Margin::same(8)))
            .show(ctx, |ui| {
                card_frame.show(ui, |ui| {
                    ui.label(
                        RichText::new(tr("1. Odontograma en Óvalo Vertical y Configuración Multi-Proceso", "1. Dental Arch Chart & Multi-Unit Order Setup", "1. Odontograma em Arco e Configuração Multi-Processo"))
                            .strong()
                            .size(13.5)
                            .color(theme::text_primary()),
                    );
                    ui.add_space(4.0);

                    let total_w = ui.available_width();
                    let odonto_w = (total_w * 0.52).clamp(320.0, 520.0);
                    let form_w = (total_w - odonto_w - 14.0).max(260.0);

                    ui.horizontal_top(|ui| {
                        // Sub-columna 1A: Lienzo Vertical Completo del Odontograma
                        ui.allocate_ui(egui::vec2(odonto_w, ui.available_height()), |ui| {
                            let events = show_fdi_odontogram(ui, &mut self.odontogram, &self.draft_restorations);
                            for ev in events {
                                match ev {
                                    OdontogramEvent::SelectionChanged(Some(fdi)) => {
                                        if let Some(u) = self.draft_restorations.get(&fdi) {
                                            if let Some(pi) = APEX_PROCESS_TYPES
                                                .iter()
                                                .position(|&p| {
                                                    p == u.process_type
                                                        || (is_diagnostic_waxup_str(&u.process_type) && p == DIAGNOSTIC_WAXUP_PROCESS)
                                                        || (is_anatomical_core_str(&u.process_type) && p == ANATOMICAL_CORE_PROCESS)
                                                })
                                            {
                                                self.selected_process_idx = pi;
                                            }
                                            if let Some(mi) = APEX_MATERIAL_PRESETS.iter().position(|m| m.name == u.material) {
                                                self.selected_material_idx = mi;
                                            }
                                            if let Some(si) = VITA_SHADES.iter().position(|&s| s == u.shade) {
                                                self.selected_shade_idx = si;
                                            }
                                            self.implant_crown_checked = u.is_implant_crown();
                                            self.cutback_checked = u.is_cutback();
                                        }
                                        if let Some(case) = &mut self.current_case {
                                            if case.restorations.contains_key(&fdi) {
                                                case.set_active_tooth(fdi);
                                                let _ = case_manager.save_case(case);
                                            }
                                        }
                                    }
                                    OdontogramEvent::SelectionChanged(None) => {}
                                    OdontogramEvent::ConnectorToggled(t1, t2, link) => {
                                        if let Some(c) = self.toggle_connector(t1, t2, link, case_manager) {
                                            action = CasePanelAction::CaseUpdated(c);
                                        }
                                    }
                                }
                            }
                        });

                        ui.add_space(10.0);

                        // Sub-columna 1B: Controles de Proceso, Material, Tabla y Paciente
                        ui.allocate_ui(egui::vec2(form_w, ui.available_height()), |ui| {
                            ui.vertical(|ui| {
                                ui.label(RichText::new(tr("Asignar Proceso y Material a Pieza(s)", "Assign Restoration Type & Material", "Atribuir Processo e Material ao(s) Dente(s)")).strong().color(theme::text_primary()));
                                let prev_proc_idx = self.selected_process_idx;
                                let prev_shade_idx = self.selected_shade_idx;
                                let prev_mat_idx = self.selected_material_idx;
                                ui.horizontal(|ui| {
                                    ui.label(tr("Proceso:", "Type:", "Processo:"));
                                    egui::ComboBox::from_id_salt("combo_proc")
                                        .width((form_w - 155.0).max(120.0))
                                        .selected_text(i18n::tr_process_type(APEX_PROCESS_TYPES[self.selected_process_idx]))
                                        .show_ui(ui, |ui| {
                                            for (i, &p) in APEX_PROCESS_TYPES.iter().enumerate() {
                                                ui.selectable_value(&mut self.selected_process_idx, i, i18n::tr_process_type(p));
                                            }
                                        });
                                    ui.label("VITA:");
                                    egui::ComboBox::from_id_salt("combo_shade")
                                        .width(52.0)
                                        .selected_text(VITA_SHADES[self.selected_shade_idx])
                                        .show_ui(ui, |ui| {
                                            for (i, &s) in VITA_SHADES.iter().enumerate() {
                                                ui.selectable_value(&mut self.selected_shade_idx, i, s);
                                            }
                                        });
                                });

                                ui.horizontal(|ui| {
                                    ui.label(tr("Material:", "Material:", "Material:"));
                                    egui::ComboBox::from_id_salt("combo_mat")
                                        .width((form_w - 70.0).max(150.0))
                                        .selected_text(i18n::tr_material_name(APEX_MATERIAL_PRESETS[self.selected_material_idx].name))
                                        .show_ui(ui, |ui| {
                                            for (i, m) in APEX_MATERIAL_PRESETS.iter().enumerate() {
                                                ui.selectable_value(&mut self.selected_material_idx, i, i18n::tr_material_name(m.name));
                                            }
                                        });
                                });

                                let combo_changed = self.selected_process_idx != prev_proc_idx
                                    || self.selected_shade_idx != prev_shade_idx
                                    || self.selected_material_idx != prev_mat_idx;
                                if combo_changed {
                                    let sel_now = self.odontogram.get_selected_vec();
                                    let any_assigned = sel_now
                                        .iter()
                                        .any(|fdi| self.draft_restorations.contains_key(fdi));
                                    if any_assigned {
                                        self.push_undo();
                                        let proc = APEX_PROCESS_TYPES[self.selected_process_idx];
                                        let mat_n = APEX_MATERIAL_PRESETS[self.selected_material_idx].name;
                                        let shade = VITA_SHADES[self.selected_shade_idx];
                                        for &fdi in &sel_now {
                                            if let Some(u) = self.draft_restorations.get_mut(&fdi) {
                                                let was_veneer = u.is_veneer();
                                                if self.selected_process_idx != prev_proc_idx {
                                                    u.process_type = proc.to_string();
                                                }
                                                u.material = mat_n.to_string();
                                                u.shade = shade.to_string();
                                                let eff_proc = u.process_type.clone();
                                                u.design_params
                                                    .apply_material_and_process_preset(mat_n, &eff_proc);
                                                if u.is_veneer() != was_veneer {
                                                    u.insertion_axis_set = false;
                                                }
                                                if !u.supports_implant_channel() {
                                                    u.implant_config.enabled = false;
                                                }
                                                if !u.supports_cutback() {
                                                    u.cutback_enabled = false;
                                                }
                                            }
                                        }
                                        if let Some(c) = self.sync_draft_to_case(case_manager) {
                                            action = CasePanelAction::CaseUpdated(c);
                                        }
                                    }
                                }

                                let mat = &APEX_MATERIAL_PRESETS[self.selected_material_idx];
                                Frame::NONE
                                    .fill(theme::bg_deep())
                                    .stroke(Stroke::new(1.0_f32, theme::border_plum()))
                                    .corner_radius(CornerRadius::same(5))
                                    .inner_margin(Margin::symmetric(7, 4))
                                    .show(ui, |ui| {
                                        ui.label(
                                            RichText::new(format!("⚙ {}", i18n::tr_material_desc(mat.name, mat.description)))
                                                .size(10.0)
                                                .color(theme::accent_emerald()),
                                        );
                                    });

                                if is_diagnostic_waxup_str(APEX_PROCESS_TYPES[self.selected_process_idx]) {
                                    ui.horizontal_wrapped(|ui| {
                                        ui.label(
                                            RichText::new(tr("Rango Wax-Up:", "Wax-Up Span:", "Faixa Wax-Up:"))
                                                .size(10.0)
                                                .color(theme::text_muted()),
                                        );
                                        for (lbl, a, b) in [
                                            ("#13–#23", 13, 23),
                                            ("#15–#25", 15, 25),
                                            ("#43–#33", 43, 33),
                                            ("#45–#35", 45, 35),
                                        ] {
                                            if ui.small_button(lbl).clicked() {
                                                self.odontogram.select_arch_span(a, b);
                                            }
                                        }
                                    });
                                }

                                ui.add_space(4.0);
                                let sel_teeth = self.odontogram.get_selected_vec();
                                let assign_lbl = match sel_teeth.len() {
                                    0 => tr("+ Asignar a Pieza(s)", "+ Assign to Unit(s)", "+ Atribuir a Dente(s)").to_string(),
                                    1 => format!("{} #{}", tr("+ Asignar a", "+ Assign to", "+ Atribuir a"), sel_teeth[0]),
                                    n => format!("{} {} {}", tr("+ Asignar a", "+ Assign to", "+ Atribuir a"), n, tr("Piezas", "Units", "Dentes")),
                                };
                                ui.horizontal_wrapped(|ui| {
                                    if theme::accent_button(ui, &assign_lbl).clicked() {
                                        if sel_teeth.is_empty() {
                                            action = CasePanelAction::StatusMessage(
                                                tr(
                                                    "Haz clic en uno o más dientes en el odontograma para seleccionarlos.",
                                                    "Click one or more teeth in the dental chart to select them.",
                                                    "Clique em um ou mais dentes no odontograma para selecioná-los.",
                                                ).to_string(),
                                            );
                                        } else {
                                            self.push_undo();
                                            let proc = APEX_PROCESS_TYPES[self.selected_process_idx];
                                            let shade = VITA_SHADES[self.selected_shade_idx];
                                            for &fdi in &sel_teeth {
                                                let mut u = ToothRestorationUnit::from_material_preset(
                                                    fdi, proc, mat.name, shade, Vec::new(),
                                                );
                                                if let Some(prev) = self.draft_restorations.get(&fdi) {
                                                    u.margin_points = prev.margin_points.clone();
                                                    u.margin_control_points = prev.margin_control_points.clone();
                                                    u.crown_design_path = prev.crown_design_path.clone();
                                                    u.implant_config = prev.implant_config.clone();
                                                    if prev.insertion_axis_set && prev.is_veneer() == u.is_veneer() {
                                                        u.insertion_axis = prev.insertion_axis;
                                                        u.insertion_axis_set = true;
                                                    }
                                                }
                                                if u.supports_implant_channel() {
                                                    u.implant_config.enabled = self.implant_crown_checked;
                                                } else {
                                                    u.implant_config.enabled = false;
                                                }
                                                if u.supports_cutback() {
                                                    u.cutback_enabled = self.cutback_checked;
                                                } else {
                                                    u.cutback_enabled = false;
                                                }
                                                self.draft_restorations.insert(fdi, u);
                                            }
                                            if let Some(c) = self.sync_draft_to_case(case_manager) {
                                                action = CasePanelAction::CaseUpdated(c);
                                            }
                                        }
                                    }

                                    if process_supports_implant(APEX_PROCESS_TYPES[self.selected_process_idx]) {
                                        let imp_lbl_col = if self.implant_crown_checked {
                                            theme::accent_cyan()
                                        } else {
                                            theme::text_primary()
                                        };
                                        let imp_resp = ui.checkbox(
                                            &mut self.implant_crown_checked,
                                            RichText::new(tr("🔩 Sobre implante", "🔩 On implant", "🔩 Sobre implante"))
                                                .strong()
                                                .size(10.5)
                                                .color(imp_lbl_col),
                                        );
                                        if imp_resp.changed() && !sel_teeth.is_empty() {
                                            let any_updatable = sel_teeth.iter().any(|t| {
                                                self.draft_restorations
                                                    .get(t)
                                                    .map(|u| u.supports_implant_channel())
                                                    .unwrap_or(false)
                                            });
                                            if any_updatable {
                                                self.push_undo();
                                                for &fdi in &sel_teeth {
                                                    if let Some(u) = self.draft_restorations.get_mut(&fdi) {
                                                        if u.supports_implant_channel() {
                                                            u.implant_config.enabled = self.implant_crown_checked;
                                                        }
                                                    }
                                                }
                                                if let Some(c) = self.sync_draft_to_case(case_manager) {
                                                action = CasePanelAction::CaseUpdated(c);
                                            }
                                            }
                                        }
                                    }

                                    if process_supports_cutback(APEX_PROCESS_TYPES[self.selected_process_idx]) {
                                        let any_anterior = sel_teeth.is_empty()
                                            || sel_teeth.iter().any(|&t| is_anterior_fdi(t));
                                        let cb_lbl_col = if self.cutback_checked && any_anterior {
                                            theme::accent_amber()
                                        } else if any_anterior {
                                            theme::text_primary()
                                        } else {
                                            theme::text_muted().gamma_multiply(0.55)
                                        };
                                        let cb_resp = ui
                                            .add_enabled(
                                                any_anterior,
                                                egui::Checkbox::new(
                                                    &mut self.cutback_checked,
                                                    RichText::new(tr("✂ Cutback", "✂ Cutback", "✂ Cutback"))
                                                        .strong()
                                                        .size(10.5)
                                                        .color(cb_lbl_col),
                                                ),
                                            )
                                            .on_hover_text(tr(
                                                "Reducción estética vestibular/incisal para estratificación cerámica en coronas anteriores (#13–#23, #43–#33). Se aplica y refina en 5. Diseño Libre.",
                                                "Vestibular/incisal aesthetic reduction for porcelain layering on anterior crowns (#13–#23, #43–#33). Applied and refined in 5. Free Design.",
                                                "Redução estética vestibular/incisal para estratificação cerâmica em coroas anteriores (#13–#23, #43–#33). Aplicada em 5. Desenho Livre.",
                                            ))
                                            .on_disabled_hover_text(tr(
                                                "Disponible para coronas anteriores (#13–#23 y #43–#33).",
                                                "Available for anterior crowns (#13–#23 & #43–#33).",
                                                "Disponível para coroas anteriores (#13–#23 e #43–#33).",
                                            ));
                                        if cb_resp.changed() && !sel_teeth.is_empty() {
                                            let any_updatable = sel_teeth.iter().any(|t| {
                                                self.draft_restorations
                                                    .get(t)
                                                    .map(|u| u.supports_cutback())
                                                    .unwrap_or(false)
                                            });
                                            if any_updatable {
                                                self.push_undo();
                                                for &fdi in &sel_teeth {
                                                    if let Some(u) = self.draft_restorations.get_mut(&fdi) {
                                                        if u.supports_cutback() {
                                                            u.cutback_enabled = self.cutback_checked;
                                                        }
                                                    }
                                                }
                                                if let Some(c) = self.sync_draft_to_case(case_manager) {
                                                action = CasePanelAction::CaseUpdated(c);
                                            }
                                            }
                                        }
                                    }

                                    if ui.button(tr("🔗 Armar Puente", "🔗 Create Bridge", "🔗 Montar Ponte")).clicked() {
                                        if sel_teeth.len() < 2 {
                                            action = CasePanelAction::StatusMessage(
                                                tr(
                                                    "Selecciona 2 o más piezas del mismo arco (o pulsa el círculo ○ entre dientes).",
                                                    "Select 2 or more units in the same arch (or click the ○ connector circle between teeth).",
                                                    "Selecione 2 ou mais dentes do mesmo arco (ou clique no círculo ○ entre dentes).",
                                                ).to_string(),
                                            );
                                        } else {
                                            self.push_undo();
                                            let shade = VITA_SHADES[self.selected_shade_idx];
                                            for arch in [&UPPER_ARCH, &LOWER_ARCH] {
                                                let mut idxs: Vec<usize> = sel_teeth
                                                    .iter()
                                                    .filter_map(|t| arch.iter().position(|x| x == t))
                                                    .collect();
                                                idxs.sort_unstable();
                                                if idxs.len() >= 2 {
                                                    let (lo, hi) = (idxs[0], *idxs.last().unwrap());
                                                    let span = &arch[lo..=hi];
                                                    for (pi, &fdi) in span.iter().enumerate() {
                                                        let proc = if pi == 0 || pi + 1 == span.len() {
                                                            "Pilar de Puente"
                                                        } else {
                                                            "Póntico de Puente"
                                                        };
                                                        let mut neigh = Vec::new();
                                                        if pi > 0 { neigh.push(span[pi - 1]); }
                                                        if pi + 1 < span.len() { neigh.push(span[pi + 1]); }
                                                        let mut u = ToothRestorationUnit::from_material_preset(
                                                            fdi, proc, mat.name, shade, neigh,
                                                        );
                                                        if let Some(prev) = self.draft_restorations.get(&fdi) {
                                                            u.margin_points = prev.margin_points.clone();
                                                            u.margin_control_points = prev.margin_control_points.clone();
                                                            u.crown_design_path = prev.crown_design_path.clone();
                                                            if u.supports_implant_channel() {
                                                                u.implant_config = prev.implant_config.clone();
                                                            }
                                                            if u.supports_cutback() {
                                                                u.cutback_enabled = prev.cutback_enabled;
                                                                u.cutback_depth_mm = prev.cutback_depth_mm;
                                                                u.cutback_lingual_collar_mm = prev.cutback_lingual_collar_mm;
                                                            }
                                                        }
                                                        self.draft_restorations.insert(fdi, u);
                                                    }
                                                }
                                            }
                                            if let Some(c) = self.sync_draft_to_case(case_manager) {
                                                action = CasePanelAction::CaseUpdated(c);
                                            }
                                        }
                                    }

                                    if ui.button(tr("✕ Quitar", "✕ Remove", "✕ Remover")).clicked() && !sel_teeth.is_empty() {
                                        self.push_undo();
                                        for &fdi in &sel_teeth {
                                            self.draft_restorations.remove(&fdi);
                                            for u in self.draft_restorations.values_mut() {
                                                u.connected_to.retain(|&x| x != fdi);
                                            }
                                        }
                                        if let Some(c) = self.sync_draft_to_case(case_manager) {
                                        action = CasePanelAction::CaseUpdated(c);
                                    }
                                    }
                                });

                                ui.separator();
                                ui.label(RichText::new(tr("Piezas en la Orden (Clic en fila para activar):", "Order Units (Click row to activate):", "Dentes na Ordem (Clique na linha para ativar):")).strong().size(11.0));

                                let mut row_clicked: Option<i32> = None;
                                let mut toggled_unit_imp: Option<(i32, bool)> = None;
                                let mut toggled_unit_cutback: Option<(i32, bool)> = None;
                                let draft_fdis: Vec<i32> = self.draft_restorations.keys().copied().collect();
                                egui::ScrollArea::vertical().max_height(155.0).show(ui, |ui| {
                                    for fdi in draft_fdis {
                                        let Some(u) = self.draft_restorations.get(&fdi) else {
                                            continue;
                                        };
                                        let mat_t = i18n::tr_material_name(&u.material);
                                        let mat_s = mat_t.split('(').next().unwrap_or(&mat_t).trim();
                                        let conn_txt = if u.connected_to.is_empty() {
                                            format!("[○ {}]", tr("Individual", "Single", "Unitário"))
                                        } else {
                                            let cs = u.connected_to.iter().map(|c| format!("#{}", c)).collect::<Vec<_>>().join(",");
                                            format!("[● {} ↔ {}]", tr("Puente", "Bridge", "Ponte"), cs)
                                        };
                                        let col = if u.is_implant_crown() {
                                            theme::accent_cyan()
                                        } else if u.is_cutback() {
                                            theme::accent_amber()
                                        } else {
                                            theme::process_color(&u.process_type)
                                        };
                                        let imp_badge = if u.is_implant_crown() {
                                            format!(" [🔩 {}]", tr("Sobre implante", "Implant", "Sobre implante"))
                                        } else {
                                            String::new()
                                        };
                                        let cb_badge = if u.is_cutback() {
                                            " [✂ Cutback]"
                                        } else {
                                            ""
                                        };
                                        let txt = format!(
                                            "#{} • {}{}{} {} | {} [{}] ({:.2}mm)",
                                            fdi,
                                            i18n::tr_process_type(&u.process_type),
                                            imp_badge,
                                            cb_badge,
                                            conn_txt,
                                            mat_s,
                                            u.shade,
                                            u.design_params.min_thickness_mm
                                        );
                                        let sel = self.odontogram.selected_tooth == Some(fdi);
                                        let can_imp = u.supports_implant_channel();
                                        let mut on_imp = u.implant_config.enabled;
                                        let can_cb = u.supports_cutback();
                                        let mut on_cb = u.cutback_enabled;

                                        ui.horizontal(|ui| {
                                            if can_imp || can_cb {
                                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                                    if can_cb {
                                                        let row_cb_col = if on_cb {
                                                            theme::accent_amber()
                                                        } else {
                                                            theme::text_muted()
                                                        };
                                                        if ui
                                                            .checkbox(
                                                                &mut on_cb,
                                                                RichText::new("Cutback")
                                                                    .size(10.0)
                                                                    .color(row_cb_col),
                                                            )
                                                            .changed()
                                                        {
                                                            toggled_unit_cutback = Some((fdi, on_cb));
                                                        }
                                                    }
                                                    if can_imp {
                                                        let row_imp_col = if on_imp {
                                                            theme::accent_cyan()
                                                        } else {
                                                            theme::text_muted()
                                                        };
                                                        if ui
                                                            .checkbox(
                                                                &mut on_imp,
                                                                RichText::new(tr("Sobre implante", "Implant", "Sobre implante"))
                                                                    .size(10.0)
                                                                    .color(row_imp_col),
                                                            )
                                                            .changed()
                                                        {
                                                            toggled_unit_imp = Some((fdi, on_imp));
                                                        }
                                                    }
                                                    let rem_w = ui.available_width().max(80.0);
                                                    ui.allocate_ui_with_layout(
                                                        egui::vec2(rem_w, 18.0),
                                                        egui::Layout::left_to_right(egui::Align::Center),
                                                        |ui| {
                                                            ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Wrap);
                                                            if ui.selectable_label(sel, RichText::new(txt).size(10.3).color(col)).clicked() {
                                                                row_clicked = Some(fdi);
                                                            }
                                                        },
                                                    );
                                                });
                                            } else {
                                                ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Wrap);
                                                if ui.selectable_label(sel, RichText::new(txt).size(10.3).color(col)).clicked() {
                                                    row_clicked = Some(fdi);
                                                }
                                            }
                                        });
                                    }
                                });
                                if let Some((fdi, next_imp)) = toggled_unit_imp {
                                    self.push_undo();
                                    if let Some(u) = self.draft_restorations.get_mut(&fdi) {
                                        if u.supports_implant_channel() {
                                            u.implant_config.enabled = next_imp;
                                        }
                                    }
                                    if self.odontogram.selected_tooth == Some(fdi) {
                                        self.implant_crown_checked = next_imp;
                                    }
                                    if let Some(c) = self.sync_draft_to_case(case_manager) {
                                        action = CasePanelAction::CaseUpdated(c);
                                    }
                                }
                                if let Some((fdi, next_cb)) = toggled_unit_cutback {
                                    self.push_undo();
                                    if let Some(u) = self.draft_restorations.get_mut(&fdi) {
                                        if u.supports_cutback() {
                                            u.cutback_enabled = next_cb;
                                        }
                                    }
                                    if self.odontogram.selected_tooth == Some(fdi) {
                                        self.cutback_checked = next_cb;
                                    }
                                    if let Some(c) = self.sync_draft_to_case(case_manager) {
                                        action = CasePanelAction::CaseUpdated(c);
                                    }
                                }
                                if let Some(fdi) = row_clicked {
                                    self.odontogram.set_single(fdi);
                                    if let Some(u) = self.draft_restorations.get(&fdi) {
                                        self.implant_crown_checked = u.is_implant_crown();
                                        self.cutback_checked = u.is_cutback();
                                    }
                                }

                                ui.separator();
                                ui.label(RichText::new(tr("Datos Clínicos de la Orden", "Clinical Order Details", "Dados Clínicos da Ordem")).strong().size(11.5));
                                egui::Grid::new("patient_form_grid").num_columns(2).spacing([8.0, 5.0]).show(ui, |ui| {
                                    ui.label(tr("Paciente *:", "Patient *:", "Paciente *:"));
                                    ui.add(egui::TextEdit::singleline(&mut self.patient_name).hint_text(tr("Nombre del paciente", "Patient name", "Nome do paciente")).desired_width(form_w - 105.0));
                                    ui.end_row();
                                    ui.label(tr("Odontólogo:", "Doctor:", "Dentista:"));
                                    ui.add(egui::TextEdit::singleline(&mut self.doctor_name).hint_text(tr("Clínica / Odontólogo", "Clinic / Doctor", "Clínica / Dentista")).desired_width(form_w - 105.0));
                                    ui.end_row();
                                    ui.label(tr("Notas Lab:", "Lab Notes:", "Notas Lab:"));
                                    ui.add(egui::TextEdit::multiline(&mut self.notes).desired_rows(2).desired_width(form_w - 105.0));
                                    ui.end_row();
                                });

                                ui.add_space(6.0);
                                ui.horizontal_wrapped(|ui| {
                                    if theme::primary_button(ui, tr("Crear Nueva Orden", "Create New Order", "Criar Nova Ordem")).clicked() {
                                        if self.patient_name.trim().is_empty() {
                                            action = CasePanelAction::StatusMessage(tr("Ingresa el nombre del paciente.", "Enter patient name.", "Digite o nome do paciente.").to_string());
                                        } else {
                                            if self.draft_restorations.is_empty() {
                                                let fdi = self.odontogram.selected_tooth.unwrap_or(36);
                                                let mat_n = find_material_preset(APEX_MATERIAL_PRESETS[self.selected_material_idx].name).name;
                                                let mut u = ToothRestorationUnit::from_material_preset(
                                                    fdi,
                                                    APEX_PROCESS_TYPES[self.selected_process_idx],
                                                    mat_n,
                                                    VITA_SHADES[self.selected_shade_idx],
                                                    Vec::new(),
                                                );
                                                if u.supports_implant_channel() {
                                                    u.implant_config.enabled = self.implant_crown_checked;
                                                }
                                                if u.supports_cutback() {
                                                    u.cutback_enabled = self.cutback_checked;
                                                }
                                                self.draft_restorations.insert(fdi, u);
                                            }
                                            let primary_fdi = self
                                                .odontogram
                                                .selected_tooth
                                                .filter(|t| self.draft_restorations.contains_key(t))
                                                .or_else(|| self.draft_restorations.keys().next().copied())
                                                .unwrap_or(36);
                                            let rest_desc = self
                                                .draft_restorations
                                                .get(&primary_fdi)
                                                .map(|u| format!("{} — {}", u.process_type, u.material))
                                                .unwrap_or_else(|| "Corona Individual".to_string());
                                            match case_manager.create_case(
                                                &self.patient_name,
                                                &self.doctor_name,
                                                primary_fdi,
                                                &rest_desc,
                                                VITA_SHADES[self.selected_shade_idx],
                                                &self.notes,
                                                self.draft_restorations.clone(),
                                            ) {
                                                Ok(new_c) => {
                                                    self.refresh_cases(case_manager);
                                                    self.set_active_case(new_c.clone());
                                                    action = CasePanelAction::CaseUpdated(new_c);
                                                }
                                                Err(e) => action = CasePanelAction::StatusMessage(e),
                                            }
                                        }
                                    }

                                    let can_save = self.current_case.is_some();
                                    if ui.add_enabled(can_save, egui::Button::new(tr("Guardar Cambios", "Save Changes", "Salvar Alterações"))).clicked() {
                                        if let Some(case) = &mut self.current_case {
                                            if !self.patient_name.trim().is_empty() {
                                                case.patient_name = self.patient_name.trim().to_string();
                                            }
                                            case.doctor_name = self.doctor_name.trim().to_string();
                                            case.notes = self.notes.trim().to_string();
                                            if !self.draft_restorations.is_empty() {
                                                case.restorations = self.draft_restorations.clone();
                                            }
                                            let _ = case_manager.save_case(case);
                                            let cloned = case.clone();
                                            self.refresh_cases(case_manager);
                                            action = CasePanelAction::CaseUpdated(cloned);
                                        }
                                    }

                                    let can_reset_order = !self.draft_restorations.is_empty()
                                        || !self.patient_name.trim().is_empty()
                                        || !self.doctor_name.trim().is_empty()
                                        || !self.notes.trim().is_empty()
                                        || self.current_case.is_some();
                                    let (rst_fg, rst_bg, rst_bd) = if theme::is_light() {
                                        (
                                            egui::Color32::from_rgb(0xB9, 0x1C, 0x1C),
                                            egui::Color32::from_rgb(0xFE, 0xE2, 0xE2),
                                            egui::Color32::from_rgb(0xDC, 0x26, 0x26),
                                        )
                                    } else {
                                        (theme::DANGER_FG, theme::DANGER_BG, theme::DANGER_FG)
                                    };
                                    if ui
                                        .add_enabled(
                                            can_reset_order,
                                            egui::Button::new(
                                                RichText::new(tr(
                                                    "↺ Reiniciar Orden",
                                                    "↺ Reset Order",
                                                    "↺ Reiniciar Ordem",
                                                ))
                                                .strong()
                                                .color(rst_fg),
                                            )
                                            .fill(rst_bg)
                                            .stroke(Stroke::new(1.0_f32, rst_bd)),
                                        )
                                        .on_hover_text(tr(
                                            "Reiniciar la orden completa (solicitará confirmación antes de borrar piezas, puentes y diseños).",
                                            "Reset the complete order (will ask for confirmation before clearing units, bridges, and designs).",
                                            "Reiniciar a ordem completa (pedirá confirmação antes de limpar dentes, pontes e desenhos).",
                                        ))
                                        .clicked()
                                    {
                                        self.show_reset_order_confirm = true;
                                    }
                                });
                            });
                        });
                    });
                });
            });

        // Modal de confirmación de seguridad para Reiniciar Orden Completa
        if self.show_reset_order_confirm {
            let mut open = self.show_reset_order_confirm;
            let mut close_modal = false;
            let has_active_case = self.current_case.is_some();
            let active_name = self
                .current_case
                .as_ref()
                .map(|c| c.patient_name.clone())
                .unwrap_or_default();
            let (warn_fg, warn_bd) = if theme::is_light() {
                (
                    egui::Color32::from_rgb(0xB9, 0x1C, 0x1C),
                    egui::Color32::from_rgb(0xDC, 0x26, 0x26),
                )
            } else {
                (theme::DANGER_FG, theme::DANGER_FG)
            };
            egui::Window::new(tr(
                "⚠ Confirmar Reinicio de Orden Completa",
                "⚠ Confirm Complete Order Reset",
                "⚠ Confirmar Reinício da Ordem Completa",
            ))
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
            .default_width(390.0)
            .max_width(390.0)
            .frame(
                Frame::window(&ctx.style())
                    .fill(theme::bg_panel())
                    .stroke(Stroke::new(1.8_f32, warn_bd))
                    .corner_radius(CornerRadius::same(10))
                    .inner_margin(Margin::same(14)),
            )
            .show(ctx, |ui| {
                ui.label(
                    RichText::new(tr(
                        "¡Advertencia! Estás a punto de reiniciar la orden completa.",
                        "Warning! You are about to reset the complete order.",
                        "Atenção! Você está prestes a reiniciar a ordem completa.",
                    ))
                    .strong()
                    .size(12.5)
                    .color(warn_fg),
                );
                ui.add_space(6.0);
                if has_active_case {
                    ui.label(
                        RichText::new(format!(
                            "{} '{}'. {}",
                            tr("Orden activa:", "Active order:", "Ordem ativa:"),
                            active_name,
                            tr(
                                "Se limpiarán todas las piezas del odontograma, puentes, opciones de implante/cutback, márgenes y diseños generados. Esta acción no se puede deshacer.",
                                "All odontogram units, bridges, implant/cutback flags, margins, and generated designs will be cleared. This action cannot be undone.",
                                "Todos os dentes do odontograma, pontes, opções de implante/cutback, margens e desenhos gerados serão limpos. Esta ação não pode ser desfeita.",
                            )
                        ))
                        .size(11.0)
                        .color(theme::text_primary()),
                    );
                } else {
                    ui.label(
                        RichText::new(tr(
                            "Se borrarán todas las piezas asignadas en el odontograma, puentes, material seleccionado y los datos clínicos ingresados en esta orden.",
                            "All assigned odontogram units, bridges, selected options, and entered clinical details in this order will be cleared.",
                            "Todos os dentes atribuídos no odontograma, pontes, opções selecionadas e dados clínicos desta ordem serão limpos.",
                        ))
                        .size(11.0)
                        .color(theme::text_primary()),
                    );
                }
                ui.add_space(10.0);

                if has_active_case {
                    if ui
                        .add_sized(
                            [ui.available_width(), 30.0],
                            egui::Button::new(
                                RichText::new(tr(
                                    "↺ Reiniciar Piezas y Diseño (Conservar Escaneos)",
                                    "↺ Reset Units & Designs (Keep Raw Scans)",
                                    "↺ Reiniciar Dentes e Desenho (Manter Escaneamentos)",
                                ))
                                .strong()
                                .color(theme::text_primary()),
                            )
                            .fill(theme::bg_card())
                            .stroke(Stroke::new(1.2_f32, theme::accent_amber())),
                        )
                        .clicked()
                    {
                        let updated = self.reset_active_order_keep_scans(case_manager);
                        close_modal = true;
                        action = CasePanelAction::OrderReset {
                            updated_case: updated,
                            message: tr(
                                "✔ Orden reiniciada: odontograma, márgenes y diseños limpiados (escaneos originales conservados).",
                                "✔ Order reset: odontogram, margins, and designs cleared (raw scans kept).",
                                "✔ Ordem reiniciada: odontograma, margens e desenhos limpos (escaneamentos mantidos).",
                            )
                            .to_string(),
                        };
                    }
                    ui.add_space(5.0);
                    if ui
                        .add_sized(
                            [ui.available_width(), 30.0],
                            egui::Button::new(
                                RichText::new(tr(
                                    "⚠ Reiniciar Orden Completa en Blanco",
                                    "⚠ Reset Complete Order to Blank",
                                    "⚠ Reiniciar Ordem Completa em Branco",
                                ))
                                .strong()
                                .color(warn_fg),
                            )
                            .fill(if theme::is_light() {
                                egui::Color32::from_rgb(0xFE, 0xE2, 0xE2)
                            } else {
                                theme::DANGER_BG
                            })
                            .stroke(Stroke::new(1.2_f32, warn_bd)),
                        )
                        .clicked()
                    {
                        self.reset_complete_order_blank();
                        close_modal = true;
                        action = CasePanelAction::OrderReset {
                            updated_case: None,
                            message: tr(
                                "✔ Orden completa reiniciada en blanco.",
                                "✔ Complete order reset to blank.",
                                "✔ Ordem completa reiniciada em branco.",
                            )
                            .to_string(),
                        };
                    }
                } else if ui
                    .add_sized(
                        [ui.available_width(), 30.0],
                        egui::Button::new(
                            RichText::new(tr(
                                "↺ Sí, Reiniciar Orden Completa",
                                "↺ Yes, Reset Complete Order",
                                "↺ Sim, Reiniciar Ordem Completa",
                            ))
                            .strong()
                            .color(warn_fg),
                        )
                        .fill(if theme::is_light() {
                            egui::Color32::from_rgb(0xFE, 0xE2, 0xE2)
                        } else {
                            theme::DANGER_BG
                        })
                        .stroke(Stroke::new(1.2_f32, warn_bd)),
                    )
                    .clicked()
                {
                    self.reset_complete_order_blank();
                    close_modal = true;
                    action = CasePanelAction::OrderReset {
                        updated_case: None,
                        message: tr(
                            "✔ Orden completa reiniciada en blanco.",
                            "✔ Complete order reset to blank.",
                            "✔ Ordem completa reiniciada em branco.",
                        )
                        .to_string(),
                    };
                }

                ui.add_space(6.0);
                if ui
                    .add_sized(
                        [ui.available_width(), 26.0],
                        egui::Button::new(tr("Cancelar", "Cancel", "Cancelar")),
                    )
                    .clicked()
                {
                    close_modal = true;
                }
            });
            self.show_reset_order_confirm = open && !close_modal;
        }

        action
    }
}
