//! Cámara Trackball 360° sin restricciones (`OrbitCamera`) basada en Cuaterniones (`glam::Quat`).
//!
//! Permite rotar, voltear completamente boca abajo (sin bloqueo de polos ni gimbal lock),
//! girar en plano de pantalla (`roll`) y panear 1:1 los modelos 3D en cualquier orientación.

use egui::{Pos2, Rect};
use glam::{Mat3, Mat4, Quat, Vec3, Vec4};
use serde::{Deserialize, Serialize};

/// Presets de navegación 3D de cámara seleccionables desde Configuración:
/// - `Apexcraft`: navegación por defecto de Apex DentalCraft.
/// - `Exocraft`: navegación con paneo por acorde Izq+Der / clic medio y órbita con clic derecho.
/// - `Shapecraft`: navegación con órbita por clic derecho, paneo por clic medio / Shift+Der / Izq+Der y zoom con Ctrl+Der o rueda.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum CameraNavPreset {
    #[default]
    Apexcraft,
    Exocraft,
    Shapecraft,
}

impl CameraNavPreset {
    pub const ALL: [Self; 3] = [Self::Apexcraft, Self::Exocraft, Self::Shapecraft];

    pub fn label(self) -> &'static str {
        match self {
            Self::Apexcraft => "Apexcraft",
            Self::Exocraft => "Exocraft",
            Self::Shapecraft => "Shapecraft",
        }
    }

    pub fn controls_summary(self) -> &'static str {
        use crate::core::i18n::tr;
        match self {
            Self::Apexcraft => tr(
                "Clic Der: Rotar 360° · Clic Medio: Desplazar (Pan) · Rueda: Zoom · Shift/Alt+Der: Giro (Roll)",
                "Right-Drag: Orbit 360° · Middle-Drag: Pan · Wheel: Zoom · Shift/Alt+Right: Roll",
                "Clique Dir: Girar 360° · Botão Meio: Mover (Pan) · Roda: Zoom · Shift/Alt+Dir: Rolagem",
            ),
            Self::Exocraft => tr(
                "Clic Der: Rotar 360° · Izq+Der o Clic Medio: Desplazar (Pan) · Rueda / Ctrl+Der: Zoom · Alt+Der: Giro (Roll)",
                "Right-Drag: Orbit 360° · Left+Right or Middle-Drag: Pan · Wheel / Ctrl+Right: Zoom · Alt+Right: Roll",
                "Clique Dir: Girar 360° · Esq+Dir ou Meio: Mover (Pan) · Roda / Ctrl+Dir: Zoom · Alt+Dir: Rolagem",
            ),
            Self::Shapecraft => tr(
                "Clic Der: Rotar 360° · Clic Medio / Shift+Der / Izq+Der: Desplazar (Pan) · Rueda / Ctrl+Der: Zoom · Alt+Der: Giro (Roll)",
                "Right-Drag: Orbit 360° · Middle / Shift+Right / Left+Right: Pan · Wheel / Ctrl+Right: Zoom · Alt+Right: Roll",
                "Clique Dir: Girar 360° · Meio / Shift+Dir / Esq+Dir: Mover (Pan) · Roda / Ctrl+Dir: Zoom · Alt+Dir: Rolagem",
            ),
        }
    }
}

#[derive(Debug, Clone)]
pub struct OrbitCamera {
    pub target: Vec3,
    /// Orientación cámara -> mundo (sin bloqueo de pitch; rotación libre 360° en todos los ejes).
    pub orientation: Quat,
    pub distance: f32, // distancia al target en mm
    pub fov_deg: f32,
    pub rotate_sensitivity: f32,
    pub zoom_sensitivity: f32,
    pub invert_zoom: bool,
    pub nav_preset: CameraNavPreset,
    pub tablet_pen_alt_nav: bool,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        let mut cam = Self {
            target: Vec3::ZERO,
            orientation: Quat::IDENTITY,
            distance: 48.0,
            fov_deg: 38.0,
            rotate_sensitivity: 1.0,
            zoom_sensitivity: 1.0,
            invert_zoom: false,
            nav_preset: CameraNavPreset::Apexcraft,
            tablet_pen_alt_nav: true,
        };
        cam.set_view_isometric();
        cam
    }
}

impl OrbitCamera {
    fn quat_from_back_and_up(back_dir: Vec3, hint_up: Vec3) -> Quat {
        let back = back_dir.normalize_or_zero();
        let back = if back.length_squared() < 1e-6 { Vec3::Z } else { back };
        let mut up_ref = hint_up.normalize_or_zero();
        if up_ref.cross(back).length_squared() < 1e-4 {
            up_ref = if back.y.abs() < 0.9 { Vec3::Y } else { Vec3::X };
        }
        let right = up_ref.cross(back).normalize_or_zero();
        let up = back.cross(right).normalize_or_zero();
        Quat::from_mat3(&Mat3::from_cols(right, up, back)).normalize()
    }

    pub fn right_and_up(&self) -> (Vec3, Vec3) {
        let q = self.orientation.normalize();
        (q * Vec3::X, q * Vec3::Y)
    }

    pub fn back_dir(&self) -> Vec3 {
        self.orientation.normalize() * Vec3::Z
    }

    pub fn eye_position(&self) -> Vec3 {
        self.target + self.back_dir() * self.distance
    }

    pub fn forward(&self) -> Vec3 {
        -self.back_dir()
    }

    pub fn view_matrix(&self) -> Mat4 {
        let eye = self.eye_position();
        let (_, up) = self.right_and_up();
        Mat4::look_at_rh(eye, self.target, up)
    }

    pub fn proj_matrix(&self, aspect: f32) -> Mat4 {
        let near = (self.distance * 0.008).clamp(0.08, 1.5);
        let far = (self.distance * 30.0).max(500.0);
        Mat4::perspective_rh_gl(self.fov_deg.to_radians(), aspect.max(0.1), near, far)
    }

    pub fn view_proj(&self, rect: Rect) -> Mat4 {
        let aspect = rect.width() / rect.height().max(1.0);
        self.proj_matrix(aspect) * self.view_matrix()
    }

    /// Rotación libre 360° tipo Trackball en espacio de cámara (cero gimbal lock, permite
    /// voltear por completo los modelos boca abajo y posicionarlos en cualquier ángulo).
    pub fn orbit(&mut self, delta_px: egui::Vec2) {
        if delta_px.length_sq() < 1e-8 {
            return;
        }
        let s = self.rotate_sensitivity.clamp(0.4, 2.5);
        let (right, up) = self.right_and_up();
        let q_h = Quat::from_axis_angle(up, -delta_px.x * 0.0075 * s);
        let q_v = Quat::from_axis_angle(right, -delta_px.y * 0.0075 * s);
        self.orientation = (q_h * q_v * self.orientation).normalize();
    }

    /// Giro en el plano de la pantalla (Roll 360°) para orientar la arcada libremente.
    pub fn roll(&mut self, delta_px_x: f32) {
        if delta_px_x.abs() < 1e-6 {
            return;
        }
        let s = self.rotate_sensitivity.clamp(0.4, 2.5);
        let fwd = self.forward();
        let q_r = Quat::from_axis_angle(fwd, delta_px_x * 0.0075 * s);
        self.orientation = (q_r * self.orientation).normalize();
    }

    /// Paneo exacto 1:1 en pantalla respetando la orientación actual (incluso boca abajo).
    pub fn pan(&mut self, delta_px: egui::Vec2, rect: Rect) {
        let (right, up) = self.right_and_up();
        let world_h = 2.0 * self.distance * (0.5 * self.fov_deg.to_radians()).tan();
        let mm_per_px = world_h / rect.height().max(1.0);
        self.target -= right * (delta_px.x * mm_per_px);
        self.target += up * (delta_px.y * mm_per_px);
    }

    pub fn zoom(&mut self, scroll_delta: f32) {
        let s = self.zoom_sensitivity.clamp(0.4, 2.5);
        let dir = if self.invert_zoom { -1.0 } else { 1.0 };
        let factor = (1.0 - scroll_delta * dir * 0.0018 * s).clamp(0.68, 1.38);
        self.distance = (self.distance * factor).clamp(2.0, 320.0);
    }

    pub fn frame_bounds(&mut self, min_b: Vec3, max_b: Vec3) {
        self.target = 0.5 * (min_b + max_b);
        let rad = 0.5 * (max_b - min_b).length().max(4.0);
        self.distance = (rad / (0.5 * self.fov_deg.to_radians()).tan() * 1.35).clamp(8.0, 220.0);
    }

    pub fn set_view_occlusal_top(&mut self) {
        self.orientation = Self::quat_from_back_and_up(Vec3::Z, Vec3::Y);
    }

    pub fn set_view_occlusal_bottom(&mut self) {
        self.orientation = Self::quat_from_back_and_up(Vec3::NEG_Z, Vec3::Y);
    }

    pub fn set_view_frontal(&mut self) {
        self.orientation = Self::quat_from_back_and_up(Vec3::new(0.0, -1.0, 0.08), Vec3::Z);
    }

    pub fn set_view_lingual(&mut self) {
        self.orientation = Self::quat_from_back_and_up(Vec3::new(0.0, 1.0, 0.08), Vec3::Z);
    }

    pub fn set_view_lateral(&mut self) {
        self.orientation = Self::quat_from_back_and_up(Vec3::new(1.0, 0.0, 0.08), Vec3::Z);
    }

    pub fn set_view_isometric(&mut self) {
        self.orientation = Self::quat_from_back_and_up(Vec3::new(0.62, -0.66, 0.44), Vec3::Z);
    }

    /// Orienta la cámara mirando desde `back_dir` (dirección del target al ojo) con vertical `hint_up`.
    pub fn set_view_from_back_and_up(&mut self, back_dir: Vec3, hint_up: Vec3) {
        self.orientation = Self::quat_from_back_and_up(back_dir, hint_up);
    }

    /// Genera el rayo 3D `(origin, dir_normalized)` en coordenadas del mundo desde un pixel en `rect`.
    pub fn screen_ray(&self, pos: Pos2, rect: Rect) -> (Vec3, Vec3) {
        let nx = ((pos.x - rect.left()) / rect.width().max(1.0)) * 2.0 - 1.0;
        let ny = 1.0 - ((pos.y - rect.top()) / rect.height().max(1.0)) * 2.0;
        let inv_vp = self.view_proj(rect).inverse();

        let near_ndc = Vec4::new(nx, ny, -1.0, 1.0);
        let far_ndc = Vec4::new(nx, ny, 1.0, 1.0);

        let mut near_w = inv_vp * near_ndc;
        let mut far_w = inv_vp * far_ndc;
        if near_w.w.abs() > 1e-7 {
            near_w /= near_w.w;
        }
        if far_w.w.abs() > 1e-7 {
            far_w /= far_w.w;
        }
        let origin = near_w.truncate();
        let dir = (far_w.truncate() - origin).normalize_or_zero();
        (origin, dir)
    }

    /// Proyecta un punto 3D del mundo a coordenadas de pantalla `egui::Pos2` dentro de `rect`.
    pub fn world_to_screen(&self, world_pt: Vec3, rect: Rect) -> Option<Pos2> {
        let clip = self.view_proj(rect) * Vec4::new(world_pt.x, world_pt.y, world_pt.z, 1.0);
        if clip.w <= 1e-5 {
            return None;
        }
        let ndc = clip.truncate() / clip.w;
        if ndc.z < -1.0 || ndc.z > 1.0 {
            return None;
        }
        let sx = rect.left() + (ndc.x * 0.5 + 0.5) * rect.width();
        let sy = rect.top() + (0.5 - ndc.y * 0.5) * rect.height();
        Some(Pos2::new(sx, sy))
    }

    /// Convierte un movimiento 2D del cursor `(start -> curr)` en el vector 3D exacto paralelo
    /// al plano de vista de la cámara a la profundidad de `ref_world_pt` (arrastre 1:1).
    pub fn screen_delta_to_world(
        &self,
        ref_world_pt: Vec3,
        start_pos: Pos2,
        curr_pos: Pos2,
        rect: Rect,
    ) -> Vec3 {
        let plane_n = self.forward();
        let intersect_plane = |p: Pos2| -> Option<Vec3> {
            let (ro, rd) = self.screen_ray(p, rect);
            let denom = rd.dot(plane_n);
            if denom.abs() < 1e-6 {
                return None;
            }
            let t = (ref_world_pt - ro).dot(plane_n) / denom;
            Some(ro + rd * t)
        };
        if let (Some(w0), Some(w1)) = (intersect_plane(start_pos), intersect_plane(curr_pos)) {
            w1 - w0
        } else {
            Vec3::ZERO
        }
    }

    /// Devuelve `(screen_unit_dir_2d, mm_per_pixel)` para proyectar arrastres axiales/rotacionales.
    pub fn screen_axis_dir_and_scale(
        &self,
        center_3d: Vec3,
        axis_3d: Vec3,
        rect: Rect,
    ) -> (egui::Vec2, f32) {
        let p0 = self.world_to_screen(center_3d, rect);
        let p1 = self.world_to_screen(center_3d + axis_3d, rect);
        if let (Some(a), Some(b)) = (p0, p1) {
            let d = b - a;
            let px_per_mm = d.length();
            if px_per_mm > 1e-2 {
                return (d / px_per_mm, (1.0 / px_per_mm).clamp(0.005, 0.14));
            }
        }
        (egui::vec2(1.0, 0.0), 0.032)
    }

    /// Indica si está activo el modificador de navegación con lápiz (`Alt` o `Espacio`)
    /// para evitar disparos accidentales de pinceles o colocación de nodos mientras se orbita/panea.
    pub fn is_stylus_nav_override(&self, ui: &egui::Ui) -> bool {
        self.tablet_pen_alt_nav && ui.input(|i| i.modifiers.alt || i.key_down(egui::Key::Space))
    }

    /// Controlador uniforme de navegación 3D para todos los visores según el preset activo
    /// (`Apexcraft`, `Exocraft` o `Shapecraft`), más atajos ergonómicos para lápiz de tableta.
    /// Clic Izquierdo (`Primary`) en solitario permanece reservado para herramientas de edición CAD.
    pub fn handle_navigation_input(
        &mut self,
        resp: &egui::Response,
        ui: &egui::Ui,
        rect: Rect,
        allow_zoom: bool,
    ) {
        let (primary_down, secondary_down, middle_down, pointer_delta, alt_down, shift_down, ctrl_down, space_down) =
            ui.input(|i| {
                (
                    i.pointer.primary_down(),
                    i.pointer.secondary_down(),
                    i.pointer.button_down(egui::PointerButton::Middle),
                    i.pointer.delta(),
                    i.modifiers.alt,
                    i.modifiers.shift,
                    i.modifiers.ctrl || i.modifiers.command,
                    i.key_down(egui::Key::Space),
                )
            });

        let drag_sec = resp.dragged_by(egui::PointerButton::Secondary);
        let drag_mid = resp.dragged_by(egui::PointerButton::Middle);
        let drag_pri = resp.dragged_by(egui::PointerButton::Primary);
        let sec_delta = resp.drag_delta();

        // Navegación con lápiz de tableta gráfica (Alt + Lápiz = Orbitar · Espacio / Shift+Alt = Paneo · Ctrl+Alt = Zoom)
        if self.tablet_pen_alt_nav && drag_pri && !secondary_down {
            if space_down || (alt_down && shift_down) {
                self.pan(sec_delta, rect);
                return;
            } else if alt_down && ctrl_down {
                if allow_zoom {
                    self.zoom(-sec_delta.y * 3.2);
                }
                return;
            } else if alt_down {
                self.orbit(sec_delta);
                return;
            }
        }

        match self.nav_preset {
            CameraNavPreset::Apexcraft => {
                // Clic derecho + arrastrar = órbita 360° (suprimido si Primary también está abajo)
                if drag_sec && !primary_down {
                    if alt_down || shift_down {
                        self.roll(sec_delta.x);
                    } else {
                        self.orbit(sec_delta);
                    }
                } else if drag_mid {
                    if shift_down {
                        self.roll(sec_delta.x);
                    } else {
                        self.pan(sec_delta, rect);
                    }
                }
            }
            CameraNavPreset::Exocraft => {
                // Acorde simultáneo Izq+Der + arrastrar = Paneo 1:1
                if primary_down && secondary_down && (drag_sec || drag_pri || resp.hovered()) {
                    let d = if sec_delta.length_sq() > 1e-6 {
                        sec_delta
                    } else {
                        pointer_delta
                    };
                    if d.length_sq() > 1e-6 {
                        self.pan(d, rect);
                    }
                } else if drag_mid || (middle_down && resp.hovered() && pointer_delta.length_sq() > 1e-6) {
                    let d = if drag_mid { sec_delta } else { pointer_delta };
                    if shift_down {
                        self.roll(d.x);
                    } else {
                        self.pan(d, rect);
                    }
                } else if drag_sec && !primary_down {
                    if ctrl_down {
                        if allow_zoom {
                            self.zoom(-sec_delta.y * 3.2);
                        }
                    } else if alt_down || shift_down {
                        self.roll(sec_delta.x);
                    } else {
                        self.orbit(sec_delta);
                    }
                }
            }
            CameraNavPreset::Shapecraft => {
                // Acorde Izq+Der o Clic Medio = Paneo 1:1
                if primary_down && secondary_down && (drag_sec || drag_pri || resp.hovered()) {
                    let d = if sec_delta.length_sq() > 1e-6 {
                        sec_delta
                    } else {
                        pointer_delta
                    };
                    if d.length_sq() > 1e-6 {
                        self.pan(d, rect);
                    }
                } else if drag_mid || (middle_down && resp.hovered() && pointer_delta.length_sq() > 1e-6) {
                    let d = if drag_mid { sec_delta } else { pointer_delta };
                    if alt_down {
                        self.roll(d.x);
                    } else {
                        self.pan(d, rect);
                    }
                } else if drag_sec && !primary_down {
                    if shift_down {
                        self.pan(sec_delta, rect);
                    } else if ctrl_down {
                        if allow_zoom {
                            self.zoom(-sec_delta.y * 3.2);
                        }
                    } else if alt_down {
                        self.roll(sec_delta.x);
                    } else {
                        self.orbit(sec_delta);
                    }
                }
            }
        }

        if allow_zoom && resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.01 {
                self.zoom(scroll);
            }
        }
    }
}
