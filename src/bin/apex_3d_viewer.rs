//! **Apex 3D Viewer** — Programa Independiente de Visualización 3D Dental (estilo 3Shape 3D Viewer).
//!
//! Ultra-ligero, arranque instantáneo en OpenGL 3.3 Core + `parry3d` BVH:
//! - Abre cualquier `.stl`, `.obj` o `.ply` del PC (vía clic derecho → "Abrir con...", doble clic tras
//!   asociar en Windows, arrastrar y soltar archivos/carpetas, o desde la barra superior).
//! - Mapas de grosores de pared (mm), distancia/oclusión contra referencia, socavados (° con eje
//!   desde vista actual), curvatura, corte seccional GPU, regla 3D + goniómetro de ángulos,
//!   auditoría CAM, inversión de normales, conversión STL/OBJ/PLY y captura PNG.

#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use apex_dentalcraft_lib::core::cad_interop;
use apex_dentalcraft_lib::core::case_manager::CaseManager;
use apex_dentalcraft_lib::core::i18n::{self, tr, AppLanguage};
use apex_dentalcraft_lib::core::scene_file;
use apex_dentalcraft_lib::core::settings::AppSettings;
use apex_dentalcraft_lib::core::updater::{UpdaterController, UpdaterPhase};
use apex_dentalcraft_lib::core::win_assoc;
use apex_dentalcraft_lib::render::gl_renderer::GlViewportRenderer;
use apex_dentalcraft_lib::theme::{self, AppTheme, AMETHYST};
use apex_dentalcraft_lib::ui::stl_viewer_panel::StlViewerPanelState;
use eframe::glow;
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke, TextureHandle};
use std::path::PathBuf;
use std::sync::{Arc, Mutex};

struct Apex3DViewerApp {
    case_manager: CaseManager,
    settings: AppSettings,
    viewer: StlViewerPanelState,
    renderer: Arc<Mutex<GlViewportRenderer>>,
    app_icon_tex: Option<TextureHandle>,
    status_message: String,
    show_settings_window: bool,
    updater: UpdaterController,
    show_updater_modal: bool,
}

impl Apex3DViewerApp {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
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
            .expect("Apex 3D Viewer requires OpenGL 3.3 Core (glow) support.");
        let renderer = Arc::new(Mutex::new(GlViewportRenderer::new(gl)));

        let app_icon_tex =
            eframe::icon_data::from_png_bytes(include_bytes!("../../assets/apex_dentalcraft.png"))
                .ok()
                .map(|icon| {
                    let color_img = egui::ColorImage::from_rgba_unmultiplied(
                        [icon.width as usize, icon.height as usize],
                        &icon.rgba,
                    );
                    cc.egui_ctx.load_texture(
                        "apex_3d_viewer_icon",
                        color_img,
                        egui::TextureOptions::LINEAR,
                    )
                });

        let mut viewer = StlViewerPanelState::default();
        viewer.standalone_mode = true;
        viewer.apply_settings(&settings);

        // Abrir de inmediato cualquier archivo .stl / .obj / .ply o carpeta pasada por Windows ("Abrir con...")
        let cli_paths: Vec<PathBuf> = std::env::args_os()
            .skip(1)
            .map(PathBuf::from)
            .filter(|p| p.exists())
            .collect();

        let status_message = if !cli_paths.is_empty() {
            viewer.open_files(&cli_paths)
        } else {
            tr(
                "Apex 3D Viewer listo — Arrastra archivos/carpetas .STL/.OBJ/.PLY/.EOFF/.OFF/.APEXSCENE/.dentalProject/.dentalCAD o pulsa '📂 Abrir' (Ctrl+O).",
                "Apex 3D Viewer ready — Drag & drop .STL/.OBJ/.PLY/.EOFF/.OFF/.APEXSCENE/.dentalProject/.dentalCAD files/folders or click '📂 Open' (Ctrl+O).",
                "Apex 3D Viewer pronto — Arraste arquivos/pastas .STL/.OBJ/.PLY/.EOFF/.OFF/.APEXSCENE/.dentalProject/.dentalCAD ou clique em '📂 Abrir' (Ctrl+O).",
            ).to_string()
        };

        let updater = UpdaterController::default();
        updater.check_in_background(true);

        Self {
            case_manager,
            settings,
            viewer,
            renderer,
            app_icon_tex,
            status_message,
            show_settings_window: false,
            updater,
            show_updater_modal: false,
        }
    }

    fn show_settings_modal(&mut self, ctx: &egui::Context) {
        if !self.show_settings_window {
            return;
        }
        let mut open = self.show_settings_window;
        let mut changed = false;
        let mut register_win = false;

        egui::Window::new(tr("⚙ Configuración — Apex 3D Viewer", "⚙ Settings — Apex 3D Viewer", "⚙ Configurações — Apex 3D Viewer"))
            .id(egui::Id::new("apex_viewer_settings_modal"))
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .default_width(430.0)
            .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
            .show(ctx, |ui| {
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

                ui.label(RichText::new(tr("1. Cámara 3D Libre 360°", "1. 360° 3D Camera", "1. Câmera 3D Livre 360°")).strong().color(theme::text_primary()));
                ui.label(
                    RichText::new(tr(
                        "Perfil de navegación de cámara:",
                        "Camera navigation profile:",
                        "Perfil de navegação da câmera:",
                    ))
                    .size(10.5)
                    .color(theme::text_muted()),
                );
                ui.horizontal(|ui| {
                    for preset in apex_dentalcraft_lib::render::camera::CameraNavPreset::ALL {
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
                            .text(tr("Sensibilidad rotación", "Orbit sensitivity", "Sensibilidade rotação")),
                    )
                    .changed();
                changed |= ui
                    .add(
                        egui::Slider::new(&mut self.settings.camera_zoom_sensitivity, 0.40..=2.20)
                            .text(tr("Sensibilidad zoom", "Zoom sensitivity", "Sensibilidade zoom")),
                    )
                    .changed();
                changed |= ui
                    .checkbox(&mut self.settings.camera_invert_zoom, tr("Invertir rueda de zoom", "Invert scroll zoom", "Inverter roda do zoom"))
                    .changed();
                changed |= ui
                    .checkbox(
                        &mut self.settings.tablet_pen_alt_navigation,
                        tr(
                            "Navegación 3D con lápiz de tableta (Alt+Lápiz: Orbitar · Espacio+Lápiz: Paneo)",
                            "Tablet stylus 3D nav (Alt+Pen: Orbit · Space+Pen: Pan)",
                            "Navegação 3D com caneta (Alt+Caneta: Orbitar · Espaço+Caneta: Pan)",
                        ),
                    )
                    .changed();

                ui.separator();
                ui.label(RichText::new(tr("2. Análisis de Grosores", "2. Wall Thickness Analysis", "2. Análise de Espessura")).strong().color(theme::text_primary()));
                changed |= ui
                    .add(
                        egui::Slider::new(&mut self.settings.viewer_min_thickness_warn_mm, 0.25..=1.50)
                            .text(tr("Umbral alerta pared delgada (mm)", "Thin-wall warning threshold (mm)", "Limite alerta parede fina (mm)")),
                    )
                    .changed();

                ui.separator();
                ui.label(RichText::new(tr("3. Integración con Windows ('Abrir con...')", "3. Windows Integration ('Open with...')", "3. Integração com Windows ('Abrir com...')")).strong().color(theme::text_primary()));
                ui.label(
                    RichText::new(tr(
                        "Registra Apex 3D Viewer en el menú clic derecho → 'Abrir con...' para archivos .STL, .OBJ y .PLY sin permisos de administrador.",
                        "Registers Apex 3D Viewer in Windows right-click → 'Open with...' for .STL, .OBJ & .PLY files without admin privileges.",
                        "Registra Apex 3D Viewer no menu clique direito → 'Abrir com...' para arquivos .STL, .OBJ e .PLY sem privilégios de admin.",
                    ))
                    .size(10.0)
                    .color(theme::text_muted()),
                );
                if theme::accent_button(ui, tr("📌 Registrar Apex 3D Viewer para .STL / .OBJ / .PLY en Windows", "📌 Register Apex 3D Viewer for .STL / .OBJ / .PLY in Windows", "📌 Registrar Apex 3D Viewer para .STL / .OBJ / .PLY no Windows")).clicked() {
                    register_win = true;
                }

                ui.add_space(6.0);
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

        self.show_settings_window = open;
        if register_win {
            if let Ok(exe) = std::env::current_exe() {
                match win_assoc::register_windows_open_with(&exe, true) {
                    Ok(m) => self.status_message = m,
                    Err(e) => self.status_message = e,
                }
            }
        }
        if changed {
            self.viewer.apply_settings(&self.settings);
            let _ = self.settings.save_to_root(&self.case_manager.root_dir);
            self.status_message = tr(
                "Configuración de Apex 3D Viewer guardada.",
                "Apex 3D Viewer settings saved.",
                "Configurações do Apex 3D Viewer salvas.",
            ).to_string();
        }
    }
}

impl eframe::App for Apex3DViewerApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        // Arrastrar y soltar archivos (.apexscene/.dentalProject/.dentalCAD/.stl/.obj/.ply/.eoff/.off) o carpetas completas sobre la ventana
        let dropped: Vec<PathBuf> = ctx.input(|i| {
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
        if !dropped.is_empty() {
            self.status_message = self.viewer.open_files(&dropped);
        }

        // Barra de título superior de ventana con Actualizaciones, Discord, Donar (Ko-fi), Minimizar, Expandir y Cerrar
        if theme::show_custom_window_title_bar_with_updater(
            ctx,
            self.app_icon_tex.as_ref(),
            "APEX 3D VIEWER",
            Some(&self.updater),
        ) {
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
            let _ = self.settings.save_to_root(&self.case_manager.root_dir);
            self.status_message = tr(
                "✔ Configuración guardada. Descargando actualización...",
                "✔ Settings saved. Downloading update...",
                "✔ Configurações salvas. Baixando atualização...",
            )
            .to_string();
        });
        self.show_updater_modal = upd_open;

        // Cabecera compacta dedicada
        egui::TopBottomPanel::top("apex_viewer_top_bar")
            .exact_height(48.0)
            .frame(
                Frame::NONE
                    .fill(theme::bg_card())
                    .stroke(Stroke::new(1.0_f32, theme::topbar_border()))
                    .inner_margin(Margin::symmetric(12, 6)),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    if let Some(tex) = &self.app_icon_tex {
                        ui.add(
                            egui::Image::from_texture(tex)
                                .fit_to_exact_size(egui::vec2(30.0, 30.0)),
                        );
                    }
                    ui.vertical(|ui| {
                        ui.spacing_mut().item_spacing.y = 0.0;
                        ui.label(RichText::new("APEX 3D VIEWER").strong().size(13.5).color(theme::text_primary()));
                        ui.label(
                            RichText::new(tr("VISOR STL / OBJ / PLY / EOFF • ESCENAS CAD", "STL / OBJ / PLY / EOFF • CAD SCENES", "VISOR STL / OBJ / PLY / EOFF • CENAS CAD"))
                                .size(8.2)
                                .color(theme::accent_cyan()),
                        );
                    });

                    ui.add_space(10.0);
                    if theme::primary_button(ui, tr("📂 Abrir Malla / Escena", "📂 Open Mesh / Scene", "📂 Abrir Malha / Cena")).clicked() {
                        let mut dlg = rfd::FileDialog::new()
                            .set_title(tr("Abrir Escena, Proyecto o Modelo(s) 3D (reemplazar escena)", "Open Scene, Project or 3D Model(s) (replace scene)", "Abrir Cena, Projeto ou Modelo(s) 3D (substituir cena)"))
                            .add_filter(
                                tr("Escenas, Proyectos y Mallas 3D", "3D Scenes, Projects & Meshes", "Cenas, Projetos e Malhas 3D"),
                                &[
                                    "apexscene", "stl", "obj", "ply", "eoff", "off",
                                    "dentalproject", "constructioninfo", "dentalcad", "partialcad", "partialinfo", "scaninfo",
                                ],
                            )
                            .add_filter("Escena / Proyecto Dental", &["apexscene", "dentalproject", "constructioninfo", "dentalcad", "partialcad", "partialinfo"]);
                        let casos_root = scene_file::default_casos_dir();
                        if casos_root.exists() {
                            dlg = dlg.set_directory(&casos_root);
                        }
                        if let Some(files) = dlg.pick_files() {
                            self.status_message = self.viewer.replace_with_files(&files);
                        }
                    }
                    if ui.button(tr("➕ Añadir", "➕ Add Mesh", "➕ Adicionar")).on_hover_text(tr("Añadir otro archivo 3D a la escena actual", "Append another 3D mesh to scene", "Adicionar outra malha 3D à cena atual")).clicked() {
                        if let Some(files) = rfd::FileDialog::new()
                            .set_title(tr("Añadir Modelo(s) 3D a la escena", "Add 3D Model(s) to Scene", "Adicionar Modelo(s) 3D à Cena"))
                            .add_filter(
                                tr("Mallas y Escenas 3D", "3D Meshes & Scenes", "Malhas e Cenas 3D"),
                                &["stl", "obj", "ply", "eoff", "off", "apexscene", "dentalproject", "constructioninfo", "dentalcad", "partialcad", "partialinfo"],
                            )
                            .pick_files()
                        {
                            self.status_message = self.viewer.open_files(&files);
                        }
                    }
                    if ui.button(tr("📁 Carpeta", "📁 Folder", "📁 Pasta")).on_hover_text(tr("Cargar todos los modelos 3D de una carpeta", "Load all 3D models from a folder", "Carregar todos os modelos 3D de uma pasta")).clicked() {
                        if let Some(folder) = rfd::FileDialog::new()
                            .set_title(tr("Seleccionar carpeta con modelos 3D", "Select Folder with 3D Models", "Selecionar Pasta com Modelos 3D"))
                            .pick_folder()
                        {
                            self.status_message = self.viewer.open_files(&[folder]);
                        }
                    }

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let (cfg_fill, cfg_txt) = if self.show_settings_window {
                            (AMETHYST, Color32::WHITE)
                        } else {
                            (theme::bg_card(), theme::text_primary())
                        };
                        if ui
                            .add(
                                egui::Button::new(RichText::new(tr("⚙ Config.", "⚙ Settings", "⚙ Config.")).strong().size(10.8).color(cfg_txt))
                                    .fill(cfg_fill)
                                    .stroke(Stroke::new(1.0_f32, theme::accent_purple_bright()))
                                    .corner_radius(CornerRadius::same(6)),
                            )
                            .clicked()
                        {
                            self.show_settings_window = !self.show_settings_window;
                        }

                        let em = theme::accent_emerald();
                        let em_bg = if theme::is_light() {
                            Color32::from_rgb(0xD1, 0xFA, 0xE5)
                        } else {
                            Color32::from_rgb(0x12, 0x2F, 0x2A)
                        };
                        if ui
                            .add(
                                egui::Button::new(RichText::new(tr("📌 Asociar .STL", "📌 Associate .STL", "📌 Associar .STL")).strong().size(10.5).color(em))
                                    .fill(em_bg)
                                    .stroke(Stroke::new(1.0_f32, em))
                                    .corner_radius(CornerRadius::same(6)),
                            )
                            .on_hover_text(tr("Registrar Apex 3D Viewer en el menú 'Abrir con...' de Windows para .STL/.OBJ/.PLY", "Register Apex 3D Viewer in Windows 'Open with...' menu", "Registrar Apex 3D Viewer no menu 'Abrir com...' do Windows"))
                            .clicked()
                        {
                            if let Ok(exe) = std::env::current_exe() {
                                match win_assoc::register_windows_open_with(&exe, true) {
                                    Ok(m) => self.status_message = m,
                                    Err(e) => self.status_message = e,
                                }
                            }
                        }

                        if self.viewer.objects.len() > 0 {
                            let tot_tris: usize = self.viewer.objects.iter().map(|o| o.audit.n_faces).sum();
                            ui.label(
                                RichText::new(format!("{} obj | {} tris", self.viewer.objects.len(), tot_tris))
                                    .size(10.0)
                                    .color(theme::text_muted()),
                            );
                        }
                    });
                });
            });

        // Barra inferior de estado
        egui::TopBottomPanel::bottom("apex_viewer_status")
            .exact_height(24.0)
            .frame(
                Frame::NONE
                    .fill(theme::bg_deep())
                    .stroke(Stroke::new(1.0_f32, theme::border_plum()))
                    .inner_margin(Margin::symmetric(12, 3)),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    ui.label(RichText::new(&self.status_message).size(10.2).color(theme::text_primary()));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(
                            RichText::new(tr(
                                "Der: Rotar 360° | Alt+Der: Rodar | Rueda: Pan / Zoom | Izq: Medir / Acción | [H] Pantalla limpia",
                                "Right-Drag: Orbit 360° | Alt+Right: Roll | Wheel: Pan/Zoom | Left: Measure/Act | [H] Clean view",
                                "Dir: Girar 360° | Alt+Dir: Rolar | Roda: Pan/Zoom | Esq: Medir/Ação | [H] Tela limpa",
                            ))
                            .size(9.5)
                            .color(theme::accent_purple()),
                        );
                    });
                });
            });

        self.show_settings_modal(ctx);

        theme::set_viewport_bounds(ctx, ctx.available_rect());
        if let Some(msg) = self.viewer.ui(ctx, None, &self.case_manager, &self.renderer) {
            self.status_message = msg;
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

fn main() -> eframe::Result {
    let mut viewport = egui::ViewportBuilder::default()
        .with_title("Apex 3D Viewer — Visor Dental STL / OBJ / PLY (Apex DentalCraft)")
        .with_decorations(false)
        .with_inner_size([1360.0, 880.0])
        .with_min_inner_size([900.0, 620.0]);

    if let Ok(icon) =
        eframe::icon_data::from_png_bytes(include_bytes!("../../assets/apex_dentalcraft.png"))
    {
        viewport = viewport.with_icon(Arc::new(icon));
    }

    let options = eframe::NativeOptions {
        renderer: eframe::Renderer::Glow,
        depth_buffer: 24,
        multisampling: 4,
        viewport,
        ..Default::default()
    };

    eframe::run_native(
        "Apex 3D Viewer",
        options,
        Box::new(|cc| Ok(Box::new(Apex3DViewerApp::new(cc)))),
    )
}
