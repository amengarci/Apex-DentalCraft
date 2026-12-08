//! Motor de Renderizado 3D Nativo OpenGL 3.3 Core (`glow`) para **Apex DentalCraft**
//!
//! Renderiza directamente dentro de `egui::PaintCallback` con:
//! - Fondo degradado de estudio ciruela imperial (`#120218` -> `#2C0838`).
//! - Iluminación de laboratorio dental de 3 puntos + brillo cerámico especular + halo amatista.
//! - Múltiples capas con ordenación de transparencia y plano de corte transversal GPU 50%.
//! - Mapas térmicos por vértice (Socavados RdYlGn, Curvatura Magma, Oclusión Jet, Espesor Viridis).

use crate::geometry::mesh::TriMeshData;
use crate::render::camera::OrbitCamera;
use crate::theme::{show_viewport_grid, viewport_bg_colors, viewport_grid_colors};
use bytemuck::{Pod, Zeroable};
use eframe::glow::{self, HasContext};
use glam::{Mat4, Vec3, Vec4};
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

static HW_ACCEL_ENABLED: AtomicBool = AtomicBool::new(true);

/// Activa o desactiva globalmente la aceleración por hardware y cómputo multi-núcleo.
/// Si se desactiva (o el equipo carece de GPU dedicada), todas las herramientas siguen
/// funcionando al 100% en modo seguro compatible de un solo hilo sin bloqueos.
pub fn set_hardware_accel_enabled(enabled: bool) {
    HW_ACCEL_ENABLED.store(enabled, Ordering::Relaxed);
}

/// Indica si la aceleración por hardware está habilitada en la configuración activa.
pub fn is_hardware_accel_enabled() -> bool {
    HW_ACCEL_ENABLED.load(Ordering::Relaxed)
}

/// Devuelve el número efectivo de hilos de cómputo geométrico según la configuración activa
/// (`1` en Modo Seguro Compatible, o todos los núcleos lógicos detectados hasta `32` cuando está activo).
pub fn effective_accel_threads() -> usize {
    if !is_hardware_accel_enabled() {
        1
    } else {
        hardware_accel_info().cpu_threads.clamp(1, 32)
    }
}

/// Información de aceleración de hardware detectada automáticamente al iniciar el visor OpenGL.
#[derive(Debug, Clone)]
pub struct HardwareAccelInfo {
    pub gpu_name: String,
    pub gl_version: String,
    pub gpu_hardware: bool,
    pub gl_compute_capable: bool,
    pub cpu_threads: usize,
}

impl HardwareAccelInfo {
    pub fn cpu_only_fallback() -> Self {
        let cpu_threads = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(4);
        Self {
            gpu_name: String::new(),
            gl_version: String::new(),
            gpu_hardware: false,
            gl_compute_capable: false,
            cpu_threads,
        }
    }

    /// Etiqueta compacta para mostrar en la interfaz de usuario qué aceleración está activa.
    pub fn short_badge(&self) -> String {
        if !is_hardware_accel_enabled() {
            return "🛡 Modo Seguro Compatible (1 hilo)".to_string();
        }
        if self.gpu_hardware && !self.gpu_name.is_empty() {
            let short_gpu: String = self.gpu_name.chars().take(26).collect();
            let suffix = if self.gpu_name.chars().count() > 26 { "…" } else { "" };
            format!("⚡ GPU: {}{} + CPU {}h", short_gpu.trim(), suffix, self.cpu_threads)
        } else {
            format!("⚡ CPU Multi-núcleo ({} hilos)", self.cpu_threads)
        }
    }

    /// Resumen detallado para la ventana de Configuración Global.
    pub fn detailed_summary(&self) -> String {
        let gpu_desc = if self.gpu_hardware && !self.gpu_name.is_empty() {
            format!(
                "GPU Hardware: {} (OpenGL {})",
                self.gpu_name,
                if self.gl_version.is_empty() { "3.3+" } else { &self.gl_version }
            )
        } else if !self.gpu_name.is_empty() {
            format!("Renderizador Compatible: {} (respaldo seguro activo)", self.gpu_name)
        } else {
            "GPU OpenGL pendiente de inicialización / Respaldo CPU compatible".to_string()
        };
        if is_hardware_accel_enabled() {
            format!("{}  |  Núcleos activos: {} hilos", gpu_desc, self.cpu_threads.clamp(1, 32))
        } else {
            format!("{}  |  Modo Seguro (1 hilo secuencial)", gpu_desc)
        }
    }
}

static HW_ACCEL_INFO: OnceLock<Mutex<HardwareAccelInfo>> = OnceLock::new();

fn parse_gl_major_minor(version_str: &str) -> (u32, u32) {
    let token = version_str.split_whitespace().next().unwrap_or("");
    let mut parts = token.split('.');
    let maj = parts.next().and_then(|s| s.parse::<u32>().ok()).unwrap_or(0);
    let min = parts.next().and_then(|s| s.parse::<u32>().ok()).unwrap_or(0);
    (maj, min)
}

unsafe fn detect_and_store_gl_hardware(gl: &glow::Context) {
    let renderer = gl.get_parameter_string(glow::RENDERER);
    let version = gl.get_parameter_string(glow::VERSION);
    let lower = renderer.to_lowercase();
    let is_sw = renderer.trim().is_empty()
        || lower.contains("gdi generic")
        || lower.contains("llvmpipe")
        || lower.contains("softpipe")
        || lower.contains("swiftshader")
        || lower.contains("microsoft basic");
    let (maj, min) = parse_gl_major_minor(&version);
    let gl_compute_capable = !is_sw && (maj > 4 || (maj == 4 && min >= 3));
    let cpu_threads = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(4);
    let info = HardwareAccelInfo {
        gpu_name: renderer.trim().to_string(),
        gl_version: version.trim().to_string(),
        gpu_hardware: !is_sw,
        gl_compute_capable,
        cpu_threads,
    };
    let lock = HW_ACCEL_INFO.get_or_init(|| Mutex::new(info.clone()));
    if let Ok(mut guard) = lock.lock() {
        *guard = info;
    }
}

/// Devuelve la información de GPU y núcleos CPU detectados automáticamente.
pub fn hardware_accel_info() -> HardwareAccelInfo {
    HW_ACCEL_INFO
        .get_or_init(|| Mutex::new(HardwareAccelInfo::cpu_only_fallback()))
        .lock()
        .map(|g| g.clone())
        .unwrap_or_else(|_| HardwareAccelInfo::cpu_only_fallback())
}

#[repr(C)]
#[derive(Copy, Clone, Debug, Pod, Zeroable)]
pub struct GpuVertex {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 3],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ColorMapKind {
    Solid,
    /// Color RGB real por vértice procedente de escaneos `.ply` u `.obj`/`.mtl`.
    MeshVertexColor,
    UndercutRdYlGn,
    /// Real-time die undercut retention depth in mm (base stone = free, yellow <= 0.20 mm, red > 0.20 mm).
    DieUndercutMm,
    CurvatureMagma,
    OcclusalJetR,
    /// Raw occlusal clearance scalar stored in vertex color R so `u_proximity_range` can dynamically re-map it in GPU.
    OcclusalProximityScalar,
    ThicknessViridis,
}

#[derive(Debug, Clone)]
pub struct RenderLayerSpec {
    pub key: String,
    #[allow(dead_code)]
    pub revision: u64,
    pub tint: [f32; 3],
    pub opacity: f32,
    pub specular: f32,
    pub shininess: f32,
    pub wireframe: bool,
    pub use_vertex_color: bool,
    pub unlit: bool,
    pub clip_affected: bool,
    pub always_on_top: bool,
    /// When `> 0.0`, dynamically maps vertex-stored occlusal distance (mm) in `[0, proximity_range_mm]` in GPU.
    pub proximity_range_mm: f32,
}

impl RenderLayerSpec {
    pub fn solid(key: impl Into<String>, revision: u64, tint: [f32; 3], opacity: f32) -> Self {
        Self {
            key: key.into(),
            revision,
            tint,
            opacity,
            specular: 0.42,
            shininess: 32.0,
            wireframe: false,
            use_vertex_color: false,
            unlit: false,
            clip_affected: true,
            always_on_top: false,
            proximity_range_mm: 0.0,
        }
    }

    /// Selecciona automáticamente `ColorMapKind::MeshVertexColor` (y activa `use_vertex_color = true`)
    /// cuando `prefer_mesh_colors` es verdadero y la malla contiene colores reales (`.ply` / `.obj`);
    /// de lo contrario emplea `ColorMapKind::Solid` con `fallback_tint` (comportamiento para `.stl`).
    pub fn solid_or_mesh_color(
        base_key: &str,
        revision: u64,
        mesh: &TriMeshData,
        fallback_tint: [f32; 3],
        opacity: f32,
        prefer_mesh_colors: bool,
    ) -> (String, ColorMapKind, Self) {
        if prefer_mesh_colors && mesh.has_vertex_colors() {
            let gpu_key = format!("{}_vrgb", base_key);
            let mut sp = Self::solid(gpu_key.clone(), revision, fallback_tint, opacity);
            sp.use_vertex_color = true;
            (gpu_key, ColorMapKind::MeshVertexColor, sp)
        } else {
            let gpu_key = base_key.to_string();
            let sp = Self::solid(gpu_key.clone(), revision, fallback_tint, opacity);
            (gpu_key, ColorMapKind::Solid, sp)
        }
    }
}

struct GpuMeshSlot {
    revision: u64,
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    ebo: glow::Buffer,
    index_count: i32,
}

pub struct GlViewportRenderer {
    bg_program: glow::Program,
    bg_vao: glow::VertexArray,
    mesh_program: glow::Program,
    slots: HashMap<String, GpuMeshSlot>,
    pending_uploads: HashMap<String, (u64, Vec<GpuVertex>, Vec<u32>)>,
}

const BG_VERT: &str = r#"#version 330 core
out vec2 v_uv;
void main() {
    vec2 pos[3] = vec2[](vec2(-1.0, -1.0), vec2(3.0, -1.0), vec2(-1.0, 3.0));
    vec2 p = pos[gl_VertexID];
    v_uv = p * 0.5 + 0.5;
    gl_Position = vec4(p, 0.9999, 1.0);
}
"#;

const BG_FRAG: &str = r#"#version 330 core
in vec2 v_uv;
out vec4 FragColor;
uniform vec3 u_bottom;
uniform vec3 u_top;
uniform float u_show_grid;
uniform vec3 u_grid_minor_col;
uniform vec3 u_grid_major_col;
uniform vec2 u_grid_alpha;
void main() {
    vec3 col = mix(u_bottom, u_top, clamp(v_uv.y, 0.0, 1.0));
    if (u_show_grid > 0.5) {
        float minor_step = 24.0;
        float major_step = 120.0;
        vec2 m_dist = abs(fract(gl_FragCoord.xy / minor_step - 0.5) - 0.5) * minor_step;
        float m_line = 1.0 - smoothstep(0.0, 1.15, min(m_dist.x, m_dist.y));
        vec2 M_dist = abs(fract(gl_FragCoord.xy / major_step - 0.5) - 0.5) * major_step;
        float M_line = 1.0 - smoothstep(0.0, 1.35, min(M_dist.x, M_dist.y));
        col = mix(col, u_grid_minor_col, m_line * u_grid_alpha.x);
        col = mix(col, u_grid_major_col, M_line * u_grid_alpha.y);
    }
    FragColor = vec4(col, 1.0);
}
"#;

const MESH_VERT: &str = r#"#version 330 core
layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec3 a_normal;
layout(location = 2) in vec3 a_color;

uniform mat4 u_mvp;

out vec3 v_world_pos;
out vec3 v_normal;
out vec3 v_color;

void main() {
    v_world_pos = a_pos;
    v_normal = a_normal;
    v_color = a_color;
    gl_Position = u_mvp * vec4(a_pos, 1.0);
}
"#;

pub const MESH_FRAG: &str = r#"#version 330 core
in vec3 v_world_pos;
in vec3 v_normal;
in vec3 v_color;

out vec4 FragColor;

uniform vec3 u_eye;
uniform vec3 u_tint;
uniform float u_opacity;
uniform float u_specular;
uniform float u_shininess;
uniform float u_use_vertex_color;
uniform float u_unlit;
uniform float u_clip_enabled;
uniform vec4 u_clip_plane;
uniform float u_proximity_range;

vec3 eval_proximity_ramp(float cl, float range_mm) {
    float r = max(range_mm, 0.15);
    vec3 c_red    = vec3(0.92, 0.08, 0.12);
    vec3 c_orange = vec3(0.98, 0.54, 0.08);
    vec3 c_yellow = vec3(0.98, 0.90, 0.18);
    vec3 c_green  = vec3(0.18, 0.84, 0.44);
    vec3 c_cyan   = vec3(0.14, 0.64, 0.95);
    vec3 c_blue   = vec3(0.14, 0.24, 0.68);
    vec3 c_clear  = vec3(0.94, 0.91, 0.84);

    if (cl <= -0.02) {
        return c_red;
    }
    if (cl < 0.05) {
        return mix(c_red, c_orange, clamp((cl + 0.02) / 0.07, 0.0, 1.0));
    }
    float span = max(r - 0.05, 0.12);
    float t = clamp((cl - 0.05) / span, 0.0, 1.0);
    if (t < 0.25) {
        return mix(c_orange, c_yellow, t / 0.25);
    } else if (t < 0.50) {
        return mix(c_yellow, c_green, (t - 0.25) / 0.25);
    } else if (t < 0.78) {
        return mix(c_green, c_cyan, (t - 0.50) / 0.28);
    } else if (cl <= r) {
        return mix(c_cyan, c_blue, clamp((t - 0.78) / 0.22, 0.0, 1.0));
    } else {
        float fade = smoothstep(r, r + max(0.18, r * 0.20), cl);
        return mix(c_blue, c_clear, fade);
    }
}

void main() {
    if (u_clip_enabled > 0.5) {
        if (dot(v_world_pos, u_clip_plane.xyz) + u_clip_plane.w < 0.0) {
            discard;
        }
    }

    vec3 base_col = (u_proximity_range > 0.001)
        ? eval_proximity_ramp(v_color.r, u_proximity_range)
        : mix(u_tint, v_color, u_use_vertex_color);
    if (u_unlit > 0.5) {
        FragColor = vec4(base_col, u_opacity);
        return;
    }

    vec3 N = normalize(v_normal);
    if (!gl_FrontFacing) {
        N = -N;
    }
    vec3 V = normalize(u_eye - v_world_pos);
    vec3 up_ref = abs(V.z) > 0.95 ? vec3(0.0, 1.0, 0.0) : vec3(0.0, 0.0, 1.0);
    vec3 right_v = normalize(cross(up_ref, V));
    vec3 cam_up = normalize(cross(V, right_v));

    // Estudio dental 3 puntos (luz principal cálida, relleno frío, halo amatista Apex)
    vec3 L1 = normalize(V * 0.72 + right_v * 0.45 + cam_up * 0.52);
    vec3 L2 = normalize(V * 0.35 - right_v * 0.78 - cam_up * 0.28);
    vec3 L3 = normalize(-V * 0.35 + cam_up * 0.85);

    float diff1 = max(dot(N, L1), 0.0);
    float diff2 = max(dot(N, L2), 0.0);
    float diff3 = max(dot(N, L3), 0.0);

    vec3 H1 = normalize(L1 + V);
    float spec1 = pow(max(dot(N, H1), 0.0), max(u_shininess, 4.0)) * u_specular;
    float ndv = max(dot(N, V), 0.0);
    float fresnel = pow(1.0 - ndv, 3.2);

    vec3 ambient = base_col * 0.26;
    vec3 lit = ambient
        + base_col * (diff1 * 0.72 + diff2 * 0.24 + diff3 * 0.14)
        + vec3(1.0, 0.98, 0.94) * spec1
        + vec3(0.62, 0.31, 0.87) * (fresnel * 0.16);

    FragColor = vec4(clamp(lit, 0.0, 1.0), u_opacity);
}
"#;

unsafe fn compile_program(gl: &glow::Context, vert: &str, frag: &str) -> glow::Program {
    let program = gl.create_program().expect("create_program");
    let vs = gl.create_shader(glow::VERTEX_SHADER).expect("vs");
    gl.shader_source(vs, vert);
    gl.compile_shader(vs);
    assert!(gl.get_shader_compile_status(vs), "VS error: {}", gl.get_shader_info_log(vs));

    let fs = gl.create_shader(glow::FRAGMENT_SHADER).expect("fs");
    gl.shader_source(fs, frag);
    gl.compile_shader(fs);
    assert!(gl.get_shader_compile_status(fs), "FS error: {}", gl.get_shader_info_log(fs));

    gl.attach_shader(program, vs);
    gl.attach_shader(program, fs);
    gl.link_program(program);
    assert!(gl.get_program_link_status(program), "Link error: {}", gl.get_program_info_log(program));

    gl.detach_shader(program, vs);
    gl.detach_shader(program, fs);
    gl.delete_shader(vs);
    gl.delete_shader(fs);
    program
}

impl GlViewportRenderer {
    pub fn new(gl: &glow::Context) -> Self {
        unsafe {
            detect_and_store_gl_hardware(gl);
            let bg_program = compile_program(gl, BG_VERT, BG_FRAG);
            let bg_vao = gl.create_vertex_array().expect("bg_vao");
            let mesh_program = compile_program(gl, MESH_VERT, MESH_FRAG);
            Self {
                bg_program,
                bg_vao,
                mesh_program,
                slots: HashMap::new(),
                pending_uploads: HashMap::new(),
            }
        }
    }

    /// Indica si la malla `key` ya está subida o en cola con la revisión exacta `revision`.
    pub fn is_mesh_current(&self, key: &str, revision: u64) -> bool {
        if let Some(slot) = self.slots.get(key) {
            if slot.revision == revision {
                return true;
            }
        }
        if let Some((pend_rev, _, _)) = self.pending_uploads.get(key) {
            if *pend_rev == revision {
                return true;
            }
        }
        false
    }

    /// Programa la subida a GPU de `mesh` solo si cambió su `revision`.
    pub fn ensure_mesh_uploaded(
        &mut self,
        key: &str,
        revision: u64,
        mesh: &TriMeshData,
        colormap: ColorMapKind,
    ) {
        if let Some(slot) = self.slots.get(key) {
            if slot.revision == revision {
                return;
            }
        }
        if let Some((pend_rev, _, _)) = self.pending_uploads.get(key) {
            if *pend_rev == revision {
                return;
            }
        }
        let verts = build_gpu_vertices(mesh, colormap);
        let mut idx = Vec::with_capacity(mesh.indices.len() * 3);
        for &[a, b, c] in &mesh.indices {
            idx.push(a);
            idx.push(b);
            idx.push(c);
        }
        self.pending_uploads.insert(key.to_string(), (revision, verts, idx));
    }

    fn flush_uploads(&mut self, gl: &glow::Context) {
        let pending = std::mem::take(&mut self.pending_uploads);
        for (key, (rev, verts, indices)) in pending {
            unsafe {
                if let Some(old) = self.slots.remove(&key) {
                    gl.delete_vertex_array(old.vao);
                    gl.delete_buffer(old.vbo);
                    gl.delete_buffer(old.ebo);
                }
                if verts.is_empty() || indices.is_empty() {
                    continue;
                }
                let vao = gl.create_vertex_array().expect("vao");
                let vbo = gl.create_buffer().expect("vbo");
                let ebo = gl.create_buffer().expect("ebo");

                gl.bind_vertex_array(Some(vao));
                gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
                gl.buffer_data_u8_slice(
                    glow::ARRAY_BUFFER,
                    bytemuck::cast_slice(&verts),
                    glow::STATIC_DRAW,
                );

                gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(ebo));
                gl.buffer_data_u8_slice(
                    glow::ELEMENT_ARRAY_BUFFER,
                    bytemuck::cast_slice(&indices),
                    glow::STATIC_DRAW,
                );

                let stride = std::mem::size_of::<GpuVertex>() as i32;
                gl.enable_vertex_attrib_array(0);
                gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, stride, 0);
                gl.enable_vertex_attrib_array(1);
                gl.vertex_attrib_pointer_f32(1, 3, glow::FLOAT, false, stride, 12);
                gl.enable_vertex_attrib_array(2);
                gl.vertex_attrib_pointer_f32(2, 3, glow::FLOAT, false, stride, 24);
                gl.bind_vertex_array(None);

                self.slots.insert(
                    key,
                    GpuMeshSlot {
                        revision: rev,
                        vao,
                        vbo,
                        ebo,
                        index_count: indices.len() as i32,
                    },
                );
            }
        }
    }

    pub fn paint_scene(
        &mut self,
        gl: &glow::Context,
        mvp: Mat4,
        eye: Vec3,
        layers: &[RenderLayerSpec],
        clip_plane: Option<Vec4>,
    ) {
        self.flush_uploads(gl);

        unsafe {
            // 1. Theme studio gradient backdrop + optional CAD grid + depth clear
            gl.disable(glow::DEPTH_TEST);
            gl.depth_mask(false);
            gl.disable(glow::CULL_FACE);
            gl.use_program(Some(self.bg_program));
            let (bg_bot, bg_top) = viewport_bg_colors();
            let (g_min, g_maj, g_alpha) = viewport_grid_colors();
            let u_bot = gl.get_uniform_location(self.bg_program, "u_bottom");
            let u_top = gl.get_uniform_location(self.bg_program, "u_top");
            let u_grid = gl.get_uniform_location(self.bg_program, "u_show_grid");
            let u_gmin = gl.get_uniform_location(self.bg_program, "u_grid_minor_col");
            let u_gmaj = gl.get_uniform_location(self.bg_program, "u_grid_major_col");
            let u_galpha = gl.get_uniform_location(self.bg_program, "u_grid_alpha");
            gl.uniform_3_f32(u_bot.as_ref(), bg_bot[0], bg_bot[1], bg_bot[2]);
            gl.uniform_3_f32(u_top.as_ref(), bg_top[0], bg_top[1], bg_top[2]);
            gl.uniform_1_f32(u_grid.as_ref(), if show_viewport_grid() { 1.0 } else { 0.0 });
            gl.uniform_3_f32(u_gmin.as_ref(), g_min[0], g_min[1], g_min[2]);
            gl.uniform_3_f32(u_gmaj.as_ref(), g_maj[0], g_maj[1], g_maj[2]);
            gl.uniform_2_f32(u_galpha.as_ref(), g_alpha[0], g_alpha[1]);
            gl.bind_vertex_array(Some(self.bg_vao));
            gl.draw_arrays(glow::TRIANGLES, 0, 3);
            gl.bind_vertex_array(None);

            gl.depth_mask(true);
            gl.clear(glow::DEPTH_BUFFER_BIT);
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LESS);

            // 2. Renderizar capas: primero opacas, luego transparentes, luego overlays always_on_top
            gl.use_program(Some(self.mesh_program));
            let loc_mvp = gl.get_uniform_location(self.mesh_program, "u_mvp");
            let loc_eye = gl.get_uniform_location(self.mesh_program, "u_eye");
            let loc_tint = gl.get_uniform_location(self.mesh_program, "u_tint");
            let loc_op = gl.get_uniform_location(self.mesh_program, "u_opacity");
            let loc_spec = gl.get_uniform_location(self.mesh_program, "u_specular");
            let loc_shin = gl.get_uniform_location(self.mesh_program, "u_shininess");
            let loc_vcol = gl.get_uniform_location(self.mesh_program, "u_use_vertex_color");
            let loc_unlit = gl.get_uniform_location(self.mesh_program, "u_unlit");
            let loc_clip_en = gl.get_uniform_location(self.mesh_program, "u_clip_enabled");
            let loc_clip_pl = gl.get_uniform_location(self.mesh_program, "u_clip_plane");
            let loc_prox = gl.get_uniform_location(self.mesh_program, "u_proximity_range");

            gl.uniform_matrix_4_f32_slice(loc_mvp.as_ref(), false, &mvp.to_cols_array());
            gl.uniform_3_f32(loc_eye.as_ref(), eye.x, eye.y, eye.z);

            let draw_layer = |layer: &RenderLayerSpec| {
                let Some(slot) = self.slots.get(&layer.key) else {
                    return;
                };
                if slot.index_count <= 0 {
                    return;
                }
                gl.uniform_3_f32(loc_tint.as_ref(), layer.tint[0], layer.tint[1], layer.tint[2]);
                gl.uniform_1_f32(loc_op.as_ref(), layer.opacity.clamp(0.0, 1.0));
                gl.uniform_1_f32(loc_spec.as_ref(), layer.specular);
                gl.uniform_1_f32(loc_shin.as_ref(), layer.shininess);
                gl.uniform_1_f32(loc_vcol.as_ref(), if layer.use_vertex_color { 1.0 } else { 0.0 });
                gl.uniform_1_f32(loc_unlit.as_ref(), if layer.unlit { 1.0 } else { 0.0 });
                gl.uniform_1_f32(loc_prox.as_ref(), layer.proximity_range_mm);

                if layer.clip_affected {
                    if let Some(cp) = clip_plane {
                        gl.uniform_1_f32(loc_clip_en.as_ref(), 1.0);
                        gl.uniform_4_f32(loc_clip_pl.as_ref(), cp.x, cp.y, cp.z, cp.w);
                    } else {
                        gl.uniform_1_f32(loc_clip_en.as_ref(), 0.0);
                    }
                } else {
                    gl.uniform_1_f32(loc_clip_en.as_ref(), 0.0);
                }

                gl.bind_vertex_array(Some(slot.vao));
                gl.draw_elements(glow::TRIANGLES, slot.index_count, glow::UNSIGNED_INT, 0);

                if layer.wireframe {
                    gl.polygon_mode(glow::FRONT_AND_BACK, glow::LINE);
                    gl.enable(glow::POLYGON_OFFSET_LINE);
                    gl.polygon_offset(-1.0, -1.0);
                    gl.uniform_3_f32(loc_tint.as_ref(), 0.35, 0.12, 0.48);
                    gl.uniform_1_f32(loc_vcol.as_ref(), 0.0);
                    gl.uniform_1_f32(loc_unlit.as_ref(), 1.0);
                    gl.draw_elements(glow::TRIANGLES, slot.index_count, glow::UNSIGNED_INT, 0);
                    gl.disable(glow::POLYGON_OFFSET_LINE);
                    gl.polygon_mode(glow::FRONT_AND_BACK, glow::FILL);
                }
                gl.bind_vertex_array(None);
            };

            // Pasada A: Opacas
            gl.disable(glow::BLEND);
            gl.depth_mask(true);
            for l in layers.iter().filter(|l| !l.always_on_top && l.opacity >= 0.99) {
                draw_layer(l);
            }

            // Pasada B: Translúcidas (cemento, grosor mínimo, antagonista, corona semitransparente)
            gl.enable(glow::BLEND);
            gl.blend_func(glow::SRC_ALPHA, glow::ONE_MINUS_SRC_ALPHA);
            gl.depth_mask(false);
            for l in layers.iter().filter(|l| !l.always_on_top && l.opacity < 0.99) {
                draw_layer(l);
            }

            // Pasada C: Controles 3D Always-on-top (Gizmo Transformación Individual / nodos resaltados)
            gl.clear(glow::DEPTH_BUFFER_BIT);
            gl.depth_mask(true);
            for l in layers.iter().filter(|l| l.always_on_top) {
                if l.opacity < 0.99 {
                    gl.enable(glow::BLEND);
                } else {
                    gl.disable(glow::BLEND);
                }
                draw_layer(l);
            }

            // Restaurar estado OpenGL limpio para egui (premultiplied alpha)
            gl.depth_mask(true);
            gl.disable(glow::DEPTH_TEST);
            gl.enable(glow::BLEND);
            gl.blend_func_separate(
                glow::ONE,
                glow::ONE_MINUS_SRC_ALPHA,
                glow::ONE_MINUS_DST_ALPHA,
                glow::ONE,
            );
            gl.use_program(None);
        }
    }

    pub fn destroy(&mut self, gl: &glow::Context) {
        unsafe {
            for (_, slot) in self.slots.drain() {
                gl.delete_vertex_array(slot.vao);
                gl.delete_buffer(slot.vbo);
                gl.delete_buffer(slot.ebo);
            }
            gl.delete_vertex_array(self.bg_vao);
            gl.delete_program(self.bg_program);
            gl.delete_program(self.mesh_program);
        }
    }
}

/// Envuelve `GlViewportRenderer::paint_scene` en un `egui::PaintCallback` listo para `ui.painter().add(...)`.
pub fn make_viewport_paint_callback(
    renderer: Arc<Mutex<GlViewportRenderer>>,
    rect: egui::Rect,
    camera: &OrbitCamera,
    layers: Vec<RenderLayerSpec>,
    clip_plane: Option<Vec4>,
) -> egui::PaintCallback {
    let mvp = camera.view_proj(rect);
    let eye = camera.eye_position();
    egui::PaintCallback {
        rect,
        callback: Arc::new(eframe::egui_glow::CallbackFn::new(move |_info, painter| {
            if let Ok(mut guard) = renderer.lock() {
                guard.paint_scene(painter.gl(), mvp, eye, &layers, clip_plane);
            }
        })),
    }
}

fn lerp3(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    let t = t.clamp(0.0, 1.0);
    [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    ]
}

fn sample_ramp(stops: &[[f32; 3]], t: f32) -> [f32; 3] {
    let t = t.clamp(0.0, 1.0);
    let scaled = t * (stops.len() - 1) as f32;
    let i0 = (scaled.floor() as usize).min(stops.len() - 2);
    lerp3(stops[i0], stops[i0 + 1], scaled - i0 as f32)
}

fn build_gpu_vertices(mesh: &TriMeshData, colormap: ColorMapKind) -> Vec<GpuVertex> {
    let n = mesh.positions.len();
    let mut out = Vec::with_capacity(n);

    const RDYLGN: [[f32; 3]; 5] = [
        [0.85, 0.14, 0.18],
        [0.96, 0.45, 0.22],
        [0.99, 0.92, 0.52],
        [0.45, 0.82, 0.42],
        [0.10, 0.65, 0.36],
    ];
    const MAGMA: [[f32; 3]; 5] = [
        [0.05, 0.03, 0.14],
        [0.35, 0.08, 0.48],
        [0.75, 0.22, 0.45],
        [0.98, 0.55, 0.25],
        [0.99, 0.96, 0.72],
    ];
    const JET_R: [[f32; 3]; 5] = [
        [0.95, 0.12, 0.12], // rojo = colisión/contacto fuerte (-0.05 mm)
        [0.98, 0.62, 0.10], // naranja = contacto suave
        [0.24, 0.86, 0.46], // verde = holgura óptima
        [0.16, 0.64, 0.95], // azul claro
        [0.12, 0.22, 0.68], // azul profundo = libre (>1.2 mm)
    ];
    const VIRIDIS: [[f32; 3]; 5] = [
        [0.27, 0.01, 0.33],
        [0.23, 0.32, 0.55],
        [0.13, 0.57, 0.55],
        [0.37, 0.79, 0.38],
        [0.99, 0.91, 0.15],
    ];

    for i in 0..n {
        let p = mesh.positions[i];
        let nm = mesh.normals.get(i).copied().unwrap_or(Vec3::Z);
        let col = match colormap {
            ColorMapKind::Solid => [1.0, 1.0, 1.0],
            ColorMapKind::MeshVertexColor => {
                mesh.vertex_colors.get(i).copied().unwrap_or([1.0, 1.0, 1.0])
            }
            ColorMapKind::UndercutRdYlGn => {
                let ang = mesh.custom_scalars.get(i).copied().unwrap_or(15.0);
                let t = ((ang + 25.0) / 60.0).clamp(0.0, 1.0);
                sample_ramp(&RDYLGN, t)
            }
            ColorMapKind::DieUndercutMm => {
                let base_stone = mesh
                    .vertex_colors
                    .get(i)
                    .copied()
                    .unwrap_or([0.94_f32, 0.89, 0.81]);
                let yellow_mild = [0.99_f32, 0.86, 0.16];
                let amber_border = [0.99_f32, 0.64, 0.10];
                let red_crit = [0.95_f32, 0.17, 0.17];
                let red_deep = [0.80_f32, 0.05, 0.09];
                let d_mm = mesh.custom_scalars.get(i).copied().unwrap_or(0.0);
                if d_mm <= 0.005 {
                    base_stone
                } else if d_mm <= 0.035 {
                    lerp3(base_stone, yellow_mild, (d_mm - 0.005) / 0.030)
                } else if d_mm <= 0.20 {
                    lerp3(yellow_mild, amber_border, (d_mm - 0.035) / 0.165)
                } else if d_mm <= 0.24 {
                    lerp3(amber_border, red_crit, (d_mm - 0.20) / 0.04)
                } else {
                    lerp3(red_crit, red_deep, ((d_mm - 0.24) / 0.26).clamp(0.0, 1.0))
                }
            }
            ColorMapKind::CurvatureMagma => {
                let c = mesh.custom_scalars.get(i).copied().unwrap_or(0.0);
                sample_ramp(&MAGMA, c)
            }
            ColorMapKind::OcclusalJetR => {
                let cl = mesh.occlusal_clearance_mm.get(i).copied().unwrap_or(1.5);
                let t = ((cl + 0.05) / 1.25).clamp(0.0, 1.0);
                sample_ramp(&JET_R, t)
            }
            ColorMapKind::OcclusalProximityScalar => {
                let cl = mesh.occlusal_clearance_mm.get(i).copied().unwrap_or(3.0);
                [cl, 0.0, 0.0]
            }
            ColorMapKind::ThicknessViridis => {
                let th = mesh.thickness_mm.get(i).copied().unwrap_or(1.0);
                let t = ((th - 0.20) / 2.00).clamp(0.0, 1.0);
                sample_ramp(&VIRIDIS, t)
            }
        };
        out.push(GpuVertex {
            pos: [p.x, p.y, p.z],
            normal: [nm.x, nm.y, nm.z],
            color: col,
        });
    }
    out
}
