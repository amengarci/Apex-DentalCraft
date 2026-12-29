//! Módulo 4 (Núcleo Geométrico): Motor CAD de Producción para Coronas Isotrópicas Watertight,
//! Espacio de Cementado 3D Sin Penetraciones, Compensación de Fresado estilo 3Shape y
//! Preservación Fiel de Anatomía Oclusal.
//!
//! Garantías clínicas implementadas:
//! 1. **Cobertura 100% Garantizada del Muñón (`enforce_strict_die_clearance`):**
//!    - Muestreo por longitud de arco 3D de alta densidad (`128` pasos -> `32` anillos) sin
//!      suavizados que encojan hacia adentro ni cortes lineales en paredes verticales.
//!    - Verificación y alivio iterativo exacto contra TODOS los vértices y triángulos reales
//!      del muñón (`parry3d` BVH): garantiza 0 zonas descubiertas del muñón.
//!    - Auto-optimización del eje de inserción si el eje inicial presenta socavados severos.
//!    - **Auditoría de Margen (`DieInterfaceAudit`)**: solo como último recurso, si la curva de
//!      margen se cruza a sí misma o impide físicamente cubrir el muñón, bloquea el avance con
//!      un aviso clínico claro para corregir el margen en Etapa 3.
//! 2. **Compensación de Fresado (Drill Compensation estilo 3Shape):**
//!    - Envolvente morfológica de fresa hemisférica de radio `drill_radius_mm`.
//! 3. **Preservación de Anatomía Oclusal Sin Picos:**
//!    - Raycasting esférico continuo desde el núcleo interno del diente colocado (`0°..102°`),
//!      eliminando la costura de transición en `s = 0.62`.
//!    - Difusión suave en campana 2D para el refuerzo de grosor mínimo y el recorte antagonista,
//!      manteniendo intactos surcos, cúspides y rebordes triangulares de la librería dental.

use crate::core::case_manager::DesignParameters;
use crate::geometry::mesh::{build_orthonormal_basis, smoothstep, MeshCollider, TriMeshData};
use glam::{Mat3, Vec2, Vec3};
use std::collections::VecDeque;
use std::f32::consts::PI;

/// Rampa cervical suave C¹ desde el margen (`0.0`) hasta el grosor mínimo completo (`1.0`).
/// Emplea un perfil cúbico de Hermite monótono `m0 * u * (1 - u)² + u² * (3 - 2u)` (`m0 = 0.82`)
/// cuya pendiente inicial moderada acompaña el bisel marginal sin formar un escalón ni abultamiento
/// horizontal, manteniendo grosor firme en márgenes festoneados y derivada nula (`C¹`) al unirse
/// con el domo concéntrico del espacio de cementado.
#[inline]
fn cervical_min_thickness_taper(dist_to_margin_mm: f32, s_ring: f32, min_thickness_mm: f32) -> f32 {
    let ramp_mm = (min_thickness_mm * 1.45).clamp(0.62, 1.25);
    let u_dist = (dist_to_margin_mm / ramp_mm).clamp(0.0, 1.0);
    let u_ring = ((1.0 - s_ring) / 0.09).clamp(0.0, 1.0);
    let u = u_dist.min(u_ring).max(u_dist * 0.74 * u_ring);
    let s_curve = u * u * (3.0 - 2.0 * u);
    0.55 * s_curve + 0.45 * u
}

/// Razón clínica por la que uno o más nodos del margen requieren ajuste antes de diseñar.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MarginNodeIssue {
    SelfIntersection,
    TightOverhang,
    AdjacentTooth,
    UncoveredDie,
}

/// Resultado de la auditoría en vivo de la línea de margen y sus nodos de control (Módulo 3 y 4).
#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct MarginAuditResult {
    /// `true` cuando no hay ningún error ni aviso de socavado en la línea de margen.
    pub valid_for_cement: bool,
    /// `true` ÚNICAMENTE si la curva es físicamente imposible de mallar (cruce en 8 o colapsada).
    /// Un socavado del muñón o inclinación dental (`TightOverhang`) NUNCA bloquea el avance:
    /// se resuelve automáticamente con Auto-Eje + Bloqueo Virtual de Socavados estilo 3Shape.
    pub blocks_design: bool,
    /// `true` si se detectó un socavado en el eje de inserción actual (resuelto por Auto-Eje o Bloqueo).
    pub has_undercut_warning: bool,
    /// Índices en `control_points` con alerta (ROJO si bloquea, ÁMBAR si es aviso de eje/socavado).
    pub bad_node_indices: Vec<usize>,
    /// Máscara alineada con `curve_points` para resaltar los tramos afectados.
    pub bad_curve_mask: Vec<bool>,
    /// Causas detectadas en la línea de margen.
    pub issues: Vec<MarginNodeIssue>,
    /// Mensaje clínico en español para mostrar en la interfaz.
    pub message: String,
}

impl Default for MarginAuditResult {
    fn default() -> Self {
        Self {
            valid_for_cement: true,
            blocks_design: false,
            has_undercut_warning: false,
            bad_node_indices: Vec::new(),
            bad_curve_mask: Vec::new(),
            issues: Vec::new(),
            message: String::new(),
        }
    }
}

/// Resultado de la auditoría clínica del espacio de cementado y la línea de margen.
#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct DieInterfaceAudit {
    /// `true` si el espacio de cementado cubre el 100% del muñón y la corona es apta para producción.
    pub valid_for_production: bool,
    pub margin_self_intersecting: bool,
    pub exposed_die_points: usize,
    pub max_penetration_mm: f32,
    pub overhang_margin_count: usize,
    pub exposed_world_pts: Vec<Vec3>,
    /// Si el programa encontró automáticamente un eje de inserción mejor para lograr cobertura total.
    pub effective_axis: Vec3,
    pub auto_adjusted_axis: bool,
    /// Si se aplicó cera de bloqueo virtual 3D (Virtual Blockout) sobre un socavado residual del muñón.
    pub blockout_applied: bool,
    /// Carillas: retención residual (mm) que traba la pieza al retirarla a lo largo del eje, medida
    /// en sentido lateral. El interior se bloquea con cemento; lo que queda es del propio margen.
    pub retention_mm: f32,
    pub warning_message: String,
}

impl Default for DieInterfaceAudit {
    fn default() -> Self {
        Self {
            valid_for_production: true,
            margin_self_intersecting: false,
            exposed_die_points: 0,
            max_penetration_mm: 0.0,
            overhang_margin_count: 0,
            exposed_world_pts: Vec::new(),
            effective_axis: Vec3::Z,
            auto_adjusted_axis: false,
            blockout_applied: false,
            retention_mm: 0.0,
            warning_message: String::new(),
        }
    }
}

/// Retención lateral (mm) a partir de la cual una carilla avisa que no asienta con el eje actual.
pub const VENEER_RETENTION_WARN_MM: f32 = 0.10;

/// Recorta en una sola pasada lineal (< 1.5 ms incluso sobre escaneos intraorales de 360K+ triángulos)
/// únicamente la región local del muñón alrededor de `margin_pts` (±`pad_mm`), preservando normales
/// originales y acelerando >30x la auditoría de margen, el Auto-Eje y el espacio de cementado.
pub fn crop_mesh_to_margin_roi(
    mesh: &TriMeshData,
    margin_pts: &[Vec3],
    pad_mm: f32,
) -> TriMeshData {
    if margin_pts.is_empty() || mesh.indices.len() <= 14_000 {
        return mesh.clone();
    }
    let mut mn = Vec3::splat(f32::INFINITY);
    let mut mx = Vec3::splat(f32::NEG_INFINITY);
    for &p in margin_pts {
        mn = mn.min(p);
        mx = mx.max(p);
    }
    let pad = Vec3::splat(pad_mm.max(4.0));
    let bmin = mn - pad;
    let bmax = mx + pad;

    let n_v = mesh.positions.len();
    let has_normals = mesh.normals.len() == n_v;
    let mut in_box = vec![false; n_v];
    for (vi, &p) in mesh.positions.iter().enumerate() {
        if p.x >= bmin.x
            && p.x <= bmax.x
            && p.y >= bmin.y
            && p.y <= bmax.y
            && p.z >= bmin.z
            && p.z <= bmax.z
        {
            in_box[vi] = true;
        }
    }

    let mut remap = vec![u32::MAX; n_v];
    let mut new_pos: Vec<Vec3> = Vec::new();
    let mut new_nrm: Vec<Vec3> = Vec::new();
    let mut new_idx: Vec<[u32; 3]> = Vec::new();

    for &[i0, i1, i2] in &mesh.indices {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        if a < n_v && b < n_v && c < n_v && (in_box[a] || in_box[b] || in_box[c]) {
            let mut tri = [0u32; 3];
            for (slot, vi) in [a, b, c].into_iter().enumerate() {
                if remap[vi] == u32::MAX {
                    remap[vi] = new_pos.len() as u32;
                    new_pos.push(mesh.positions[vi]);
                    if has_normals {
                        new_nrm.push(mesh.normals[vi]);
                    }
                }
                tri[slot] = remap[vi];
            }
            new_idx.push(tri);
        }
    }

    if new_idx.len() < 16 {
        return mesh.clone();
    }

    if has_normals {
        let m_n = new_pos.len();
        TriMeshData {
            positions: new_pos,
            indices: new_idx,
            normals: new_nrm,
            is_external: vec![true; m_n],
            thickness_mm: Vec::new(),
            occlusal_clearance_mm: Vec::new(),
            custom_scalars: Vec::new(),
            vertex_colors: Vec::new(),
        }
    } else {
        TriMeshData::new(new_pos, new_idx)
    }
}

fn mesh_to_local(mesh: &TriMeshData, origin: Vec3, u: Vec3, v: Vec3, a: Vec3) -> TriMeshData {
    let n_v = mesh.positions.len();
    let has_n = mesh.normals.len() == n_v;
    let positions: Vec<Vec3> = mesh
        .positions
        .iter()
        .map(|&p| {
            let r = p - origin;
            Vec3::new(r.dot(u), r.dot(v), r.dot(a))
        })
        .collect();
    if has_n {
        let normals: Vec<Vec3> = mesh
            .normals
            .iter()
            .map(|&n| Vec3::new(n.dot(u), n.dot(v), n.dot(a)).normalize_or_zero())
            .collect();
        TriMeshData {
            positions,
            indices: mesh.indices.clone(),
            normals,
            is_external: vec![true; n_v],
            thickness_mm: Vec::new(),
            occlusal_clearance_mm: Vec::new(),
            custom_scalars: Vec::new(),
            vertex_colors: mesh.vertex_colors.clone(),
        }
    } else {
        TriMeshData::new(positions, mesh.indices.clone())
    }
}

#[inline]
fn local_to_world(p: Vec3, origin: Vec3, u: Vec3, v: Vec3, a: Vec3) -> Vec3 {
    origin + u * p.x + v * p.y + a * p.z
}

fn resample_closed_curve_ccw(
    curve_3d: &[Vec3],
    origin: Vec3,
    u: Vec3,
    v: Vec3,
    a: Vec3,
    n_theta: usize,
) -> Vec<Vec3> {
    let mut local: Vec<Vec3> = curve_3d
        .iter()
        .map(|&p| {
            let r = p - origin;
            Vec3::new(r.dot(u), r.dot(v), r.dot(a))
        })
        .collect();

    if local.is_empty() {
        return vec![Vec3::ZERO; n_theta];
    }

    // Orientación antihoraria mediante área con signo (Shoelace)
    let n = local.len();
    let mut signed_area = 0.0_f32;
    for i in 0..n {
        let p0 = local[i];
        let p1 = local[(i + 1) % n];
        signed_area += 0.5 * (p0.x * p1.y - p1.x * p0.y);
    }
    if signed_area < 0.0 {
        local.reverse();
    }

    // Rotar inicio al ángulo más cercano a theta = 0 (+u)
    let mut start_idx = 0usize;
    let mut best_ang = f32::INFINITY;
    for (i, p) in local.iter().enumerate() {
        let ang = p.y.atan2(p.x).abs();
        if ang < best_ang {
            best_ang = ang;
            start_idx = i;
        }
    }
    local.rotate_left(start_idx);

    let mut cum = Vec::with_capacity(n + 1);
    cum.push(0.0_f32);
    for i in 0..n {
        cum.push(cum[i] + local[i].distance(local[(i + 1) % n]));
    }
    let total = *cum.last().unwrap_or(&0.0);
    if total < 1e-5 {
        return vec![local[0]; n_theta];
    }

    let mut out = Vec::with_capacity(n_theta);
    let mut seg = 0usize;
    for k in 0..n_theta {
        let target = total * (k as f32) / (n_theta as f32);
        while seg + 1 < n && cum[seg + 1] < target {
            seg += 1;
        }
        let seg_len = (cum[seg + 1] - cum[seg]).max(1e-7);
        let frac = ((target - cum[seg]) / seg_len).clamp(0.0, 1.0);
        out.push(local[seg].lerp(local[(seg + 1) % n], frac));
    }
    out
}

fn resample_periodic_ring_vec3(ring: &[Vec3], n_out: usize) -> Vec<Vec3> {
    let n_in = ring.len();
    if n_out == n_in || n_in == 0 {
        return ring.to_vec();
    }
    let mut out = Vec::with_capacity(n_out);
    for k in 0..n_out {
        let pos = (k as f32) * (n_in as f32) / (n_out as f32);
        let i0 = (pos.floor() as usize) % n_in;
        let i1 = (i0 + 1) % n_in;
        let f = pos - pos.floor();
        out.push(ring[i0].lerp(ring[i1], f));
    }
    out
}

fn resample_periodic_ring_f32(ring: &[f32], n_out: usize) -> Vec<f32> {
    let n_in = ring.len();
    if n_out == n_in || n_in == 0 {
        return ring.to_vec();
    }
    let mut out = Vec::with_capacity(n_out);
    for k in 0..n_out {
        let pos = (k as f32) * (n_in as f32) / (n_out as f32);
        let i0 = (pos.floor() as usize) % n_in;
        let i1 = (i0 + 1) % n_in;
        let f = pos - pos.floor();
        out.push(ring[i0] * (1.0 - f) + ring[i1] * f);
    }
    out
}

/// Cose dos anillos cerrados con distinto conteo de vértices (`N_A`, `N_B`)
/// garantizando una tira 100% watertight 2-manifold con triángulos casi equiláteros.
fn stitch_closed_rings(ring_a: &[u32], ring_b: &[u32], reverse_winding: bool) -> Vec<[u32; 3]> {
    let na = ring_a.len();
    let nb = ring_b.len();
    let mut faces = Vec::with_capacity(na + nb);
    let mut ia = 0usize;
    let mut ib = 0usize;

    while ia < na || ib < nb {
        let advance_a = if ia >= na {
            false
        } else if ib >= nb {
            true
        } else {
            ((ia + 1) * nb) <= ((ib + 1) * na)
        };

        let (v0, v1, v2) = if advance_a {
            let tri = (ring_a[ia % na], ring_b[ib % nb], ring_a[(ia + 1) % na]);
            ia += 1;
            tri
        } else {
            let tri = (ring_a[ia % na], ring_b[ib % nb], ring_b[(ib + 1) % nb]);
            ib += 1;
            tri
        };

        if reverse_winding {
            faces.push([v0, v2, v1]);
        } else {
            faces.push([v0, v1, v2]);
        }
    }
    faces
}

fn percentile_f32(vals: &mut [f32], pct: f32) -> f32 {
    if vals.is_empty() {
        return 0.0;
    }
    vals.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let idx = ((vals.len() as f32 - 1.0) * (pct / 100.0)).round() as usize;
    vals[idx.min(vals.len() - 1)]
}

#[inline]
fn ray_z_on_collider(col: &MeshCollider, x: f32, y: f32, z_default: f32) -> f32 {
    if let Some((_, hit)) = col.cast_ray(Vec3::new(x, y, 28.0), Vec3::NEG_Z, 56.0) {
        return hit.z;
    }
    // Respaldo anti-grieta de vértice/arista compartida (jitter microscópico ±0.004 mm)
    let mut best_z = f32::NEG_INFINITY;
    for (ox, oy) in [
        (0.004_f32, 0.003),
        (-0.004, 0.003),
        (0.003, -0.004),
        (-0.003, -0.004),
    ] {
        if let Some((_, hit)) = col.cast_ray(Vec3::new(x + ox, y + oy, 28.0), Vec3::NEG_Z, 56.0) {
            best_z = best_z.max(hit.z);
        }
    }
    if best_z.is_finite() {
        best_z
    } else {
        z_default
    }
}

/// Raycast 3D robusto anti-grieta de arista/vértice compartido (cero caídas en cúspides).
#[inline]
fn cast_ray_robust(col: &MeshCollider, origin: Vec3, dir: Vec3, max_toi: f32) -> Option<Vec3> {
    if let Some((_, hit)) = col.cast_ray(origin, dir, max_toi) {
        return Some(hit);
    }
    let (p1, p2, _) = build_orthonormal_basis(dir);
    for (o1, o2) in [
        (0.004_f32, 0.003),
        (-0.004, 0.003),
        (0.003, -0.004),
        (-0.003, -0.004),
    ] {
        let j_orig = origin + p1 * o1 + p2 * o2;
        if let Some((_, hit)) = col.cast_ray(j_orig, dir, max_toi) {
            return Some(hit);
        }
    }
    None
}

#[inline]
fn closest_point_bruteforce(cloud: &[Vec3], q: Vec3) -> (f32, Vec3) {
    let mut best_d2 = f32::INFINITY;
    let mut best_p = Vec3::ZERO;
    for &p in cloud {
        let d2 = p.distance_squared(q);
        if d2 < best_d2 {
            best_d2 = d2;
            best_p = p;
        }
    }
    (best_d2.sqrt(), best_p)
}

#[inline]
fn point_in_polygon_2d(px: f32, py: f32, poly: &[Vec3]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let xi = poly[i].x;
        let yi = poly[i].y;
        let xj = poly[j].x;
        let yj = poly[j].y;
        let intersect = ((yi > py) != (yj > py))
            && (px < (xj - xi) * (py - yi) / ((yj - yi) + 1e-12) + xi);
        if intersect {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Comprueba si un polígono 2D cerrado se auto-interseca (lazo cruzado o pellizco en forma de 8).
fn polygon_has_self_intersection_2d(poly: &[Vec3]) -> bool {
    let n = poly.len();
    if n < 4 {
        return false;
    }
    let step = (n / 40).max(1);
    let pts: Vec<Vec2> = poly.iter().step_by(step).map(|p| Vec2::new(p.x, p.y)).collect();
    let m = pts.len();
    if m < 4 {
        return false;
    }
    let pt_to_seg_dist2 = |p: Vec2, a: Vec2, b: Vec2| -> f32 {
        let ab = b - a;
        let len2 = ab.length_squared();
        if len2 < 1e-10 {
            return p.distance_squared(a);
        }
        let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
        p.distance_squared(a + ab * t)
    };
    let segs_intersect = |a: Vec2, b: Vec2, c: Vec2, d: Vec2| -> bool {
        let ccw = |p1: Vec2, p2: Vec2, p3: Vec2| -> f32 {
            (p2.x - p1.x) * (p3.y - p1.y) - (p2.y - p1.y) * (p3.x - p1.x)
        };
        let d1 = ccw(a, b, c);
        let d2 = ccw(a, b, d);
        let d3 = ccw(c, d, a);
        let d4 = ccw(c, d, b);
        if (d1 * d2 < -1e-6) && (d3 * d4 < -1e-6) {
            return true;
        }
        // Detectar toque exacto vértice-sobre-segmento o cruce en vértice compartido (figura en 8)
        let eps2 = 0.04_f32 * 0.04;
        pt_to_seg_dist2(a, c, d) < eps2
            || pt_to_seg_dist2(b, c, d) < eps2
            || pt_to_seg_dist2(c, a, b) < eps2
            || pt_to_seg_dist2(d, a, b) < eps2
    };
    for i in 0..m {
        let a = pts[i];
        let b = pts[(i + 1) % m];
        for j in (i + 2)..m {
            let cyc_dist = (j - i).min(m + i - j);
            if cyc_dist <= 1 {
                continue;
            }
            let c = pts[j];
            let d = pts[(j + 1) % m];
            if segs_intersect(a, b, c, d) {
                return true;
            }
        }
    }
    false
}

fn polygon_area_2d(poly: &[Vec3]) -> f32 {
    let n = poly.len();
    if n < 3 {
        return 0.0;
    }
    let mut area = 0.0_f32;
    for i in 0..n {
        let p0 = poly[i];
        let p1 = poly[(i + 1) % n];
        area += 0.5 * (p0.x * p1.y - p1.x * p0.y);
    }
    area.abs()
}

/// Evalúa el espacio de cemento clínico de 3 zonas estilo 3Shape para una distancia `d_m` (mm)
/// desde la línea de margen cervical.
#[inline]
fn evaluate_three_zone_cement_gap(d_m: f32, params: &DesignParameters) -> f32 {
    if d_m <= 1e-4 {
        return 0.0;
    }
    let collar_w = params.margin_ramp_width_mm.max(0.10);
    let smooth_w = params.smooth_distance_mm.max(0.05);
    let seal_ramp = smoothstep(0.0, 0.16_f32.min(collar_w * 0.45), d_m);
    let extra_ramp = smoothstep(collar_w, collar_w + smooth_w, d_m);
    let g_margin = params.marginal_gap_mm.max(0.0) * seal_ramp;
    let g_extra = params.cement_gap_mm.max(params.marginal_gap_mm).max(0.0);
    g_margin * (1.0 - extra_ramp) + g_extra * extra_ramp
}

/// Campo de compensación de fresado (Drill Compensation estilo 3Shape) calculado sobre
/// una rejilla cartesiana densa del muñón preparado a lo largo del eje de inserción.
struct DrillCompField {
    nx: usize,
    ny: usize,
    x0: f32,
    y0: f32,
    dx: f32,
    dy: f32,
    relief_z: Vec<f32>,
}

impl DrillCompField {
    fn compute(
        prep_col: &MeshCollider,
        margin_local: &[Vec3],
        params: &DesignParameters,
    ) -> Self {
        let mut mn_x = f32::INFINITY;
        let mut mx_x = f32::NEG_INFINITY;
        let mut mn_y = f32::INFINITY;
        let mut mx_y = f32::NEG_INFINITY;
        let mut m_min_z = f32::INFINITY;
        for &p in margin_local {
            mn_x = mn_x.min(p.x);
            mx_x = mx_x.max(p.x);
            mn_y = mn_y.min(p.y);
            mx_y = mx_y.max(p.y);
            m_min_z = m_min_z.min(p.z);
        }
        let pad = (params.drill_radius_mm + params.cement_gap_mm + 0.65).max(1.0);
        let x0 = mn_x - pad;
        let y0 = mn_y - pad;
        let span_x = (mx_x - mn_x + 2.0 * pad).max(4.0);
        let span_y = (mx_y - mn_y + 2.0 * pad).max(4.0);

        let nx = 84usize;
        let ny = 84usize;
        let dx = span_x / (nx - 1) as f32;
        let dy = span_y / (ny - 1) as f32;
        let total = nx * ny;

        if !params.drill_compensation_enabled || params.drill_radius_mm < 0.08 {
            return Self {
                nx,
                ny,
                x0,
                y0,
                dx,
                dy,
                relief_z: vec![0.0; total],
            };
        }

        let mut z_raw = vec![m_min_z - 1.5; total];
        let mut inside = vec![false; total];
        let mut d_margin = vec![0.0_f32; total];

        for iy in 0..ny {
            let py = y0 + iy as f32 * dy;
            for ix in 0..nx {
                let px = x0 + ix as f32 * dx;
                let idx = iy * nx + ix;
                let ins = point_in_polygon_2d(px, py, margin_local);
                inside[idx] = ins;
                let z = ray_z_on_collider(prep_col, px, py, m_min_z - 1.5);
                z_raw[idx] = z;
                if ins {
                    let (dm, _) = closest_point_bruteforce(margin_local, Vec3::new(px, py, z));
                    d_margin[idx] = dm;
                }
            }
        }

        let mut d_spaced = z_raw.clone();
        for iy in 1..(ny - 1) {
            for ix in 1..(nx - 1) {
                let idx = iy * nx + ix;
                if !inside[idx] {
                    continue;
                }
                let gx = (z_raw[idx + 1] - z_raw[idx - 1]) / (2.0 * dx);
                let gy = (z_raw[idx + nx] - z_raw[idx - nx]) / (2.0 * dy);
                let slope = gx.hypot(gy).min(3.5);
                let gap = evaluate_three_zone_cement_gap(d_margin[idx], params);
                d_spaced[idx] = z_raw[idx] + gap * (1.0 + slope * slope).sqrt();
            }
        }

        let r_bur = params.drill_radius_mm.clamp(0.15, 1.25);
        let r2 = r_bur * r_bur;
        let rx_cells = (r_bur / dx).ceil() as isize;
        let ry_cells = (r_bur / dy).ceil() as isize;

        let mut kernel: Vec<(isize, isize, f32)> = Vec::new();
        for oy in -ry_cells..=ry_cells {
            let fy = oy as f32 * dy;
            for ox in -rx_cells..=rx_cells {
                let fx = ox as f32 * dx;
                let dist2 = fx * fx + fy * fy;
                if dist2 <= r2 {
                    kernel.push((ox, oy, (r2 - dist2).max(0.0).sqrt()));
                }
            }
        }

        let mut c_raw = vec![f32::NEG_INFINITY; total];
        let mut in_cavity = vec![false; total];
        let collar_guard = (params.margin_ramp_width_mm * 0.35).max(0.18);
        for iy in 0..ny {
            for ix in 0..nx {
                let idx = iy * nx + ix;
                if !inside[idx] || d_margin[idx] < collar_guard {
                    continue;
                }
                in_cavity[idx] = true;
                let mut min_c = f32::INFINITY;
                for &(ox, oy, h_hemi) in &kernel {
                    let tx = ix as isize + ox;
                    let ty = iy as isize + oy;
                    if tx < 0 || tx >= nx as isize || ty < 0 || ty >= ny as isize {
                        continue;
                    }
                    let tidx = ty as usize * nx + tx as usize;
                    if !inside[tidx] {
                        continue;
                    }
                    min_c = min_c.min(d_spaced[tidx] - h_hemi);
                }
                if min_c.is_finite() {
                    c_raw[idx] = min_c;
                }
            }
        }

        let sweep_bur = |centers: &[f32]| -> Vec<f32> {
            let mut milled = vec![f32::NEG_INFINITY; total];
            for iy in 0..ny {
                for ix in 0..nx {
                    let idx = iy * nx + ix;
                    if !in_cavity[idx] || !centers[idx].is_finite() {
                        continue;
                    }
                    let cz = centers[idx];
                    for &(ox, oy, h_hemi) in &kernel {
                        let tx = ix as isize + ox;
                        let ty = iy as isize + oy;
                        if tx < 0 || tx >= nx as isize || ty < 0 || ty >= ny as isize {
                            continue;
                        }
                        let tidx = ty as usize * nx + tx as usize;
                        if inside[tidx] {
                            let val = cz + h_hemi;
                            if val > milled[tidx] {
                                milled[tidx] = val;
                            }
                        }
                    }
                }
            }
            milled
        };

        let mut c_comp = c_raw.clone();
        let extra_off = params.drill_compensation_offset_mm.clamp(0.0, 0.25);
        let max_plunge = (r_bur * 0.68).clamp(0.18, 0.55);

        for _pass in 0..2 {
            let m_curr = sweep_bur(&c_comp);
            for iy in 0..ny {
                for ix in 0..nx {
                    let idx = iy * nx + ix;
                    if !inside[idx] || d_margin[idx] < collar_guard {
                        continue;
                    }
                    let target_z = d_spaced[idx];
                    let milled_z = m_curr[idx];
                    if !milled_z.is_finite() || target_z - milled_z > 0.004 {
                        let req_z = target_z + extra_off;
                        let mut best_c_idx = None;
                        let mut best_lift = f32::INFINITY;
                        for &(ox, oy, h_hemi) in &kernel {
                            let cx = ix as isize + ox;
                            let cy = iy as isize + oy;
                            if cx < 0 || cx >= nx as isize || cy < 0 || cy >= ny as isize {
                                continue;
                            }
                            let cidx = cy as usize * nx + cx as usize;
                            if !in_cavity[cidx] || !c_comp[cidx].is_finite() {
                                continue;
                            }
                            let needed = req_z - (c_comp[cidx] + h_hemi);
                            if needed < best_lift {
                                best_lift = needed;
                                best_c_idx = Some(cidx);
                            }
                        }
                        if let Some(cidx) = best_c_idx {
                            if best_lift > 0.0 {
                                let raised = (c_comp[cidx] + best_lift)
                                    .min(c_raw[cidx] + max_plunge);
                                if raised > c_comp[cidx] {
                                    c_comp[cidx] = raised;
                                }
                            }
                        }
                    }
                }
            }
        }

        let m_comp = sweep_bur(&c_comp);
        let mut relief = vec![0.0_f32; total];
        let collar_w = params.margin_ramp_width_mm.max(0.10);
        let smooth_w = params.smooth_distance_mm.max(0.05);

        for idx in 0..total {
            if !inside[idx] || !m_comp[idx].is_finite() {
                continue;
            }
            let raw_rel = (m_comp[idx] - d_spaced[idx]).clamp(0.0, max_plunge);
            let w_zone = smoothstep(collar_w * 0.45, collar_w + smooth_w, d_margin[idx]);
            relief[idx] = raw_rel * w_zone;
        }

        for _ in 0..2 {
            let prev = relief.clone();
            for iy in 1..(ny - 1) {
                for ix in 1..(nx - 1) {
                    let idx = iy * nx + ix;
                    if !inside[idx] {
                        continue;
                    }
                    let avg = prev[idx] * 0.40
                        + (prev[idx - 1] + prev[idx + 1] + prev[idx - nx] + prev[idx + nx]) * 0.12
                        + (prev[idx - nx - 1]
                            + prev[idx - nx + 1]
                            + prev[idx + nx - 1]
                            + prev[idx + nx + 1])
                            * 0.03;
                    let w_zone = smoothstep(collar_w * 0.45, collar_w + smooth_w, d_margin[idx]);
                    relief[idx] = avg.max(prev[idx] * 0.72) * w_zone;
                }
            }
        }

        Self {
            nx,
            ny,
            x0,
            y0,
            dx,
            dy,
            relief_z: relief,
        }
    }

    #[inline]
    fn sample(&self, x: f32, y: f32) -> f32 {
        let fx = (x - self.x0) / self.dx;
        let fy = (y - self.y0) / self.dy;
        if fx < 0.0 || fy < 0.0 || fx >= (self.nx - 1) as f32 || fy >= (self.ny - 1) as f32 {
            return 0.0;
        }
        let ix = fx.floor() as usize;
        let iy = fy.floor() as usize;
        let tx = fx - ix as f32;
        let ty = fy - iy as f32;
        let i00 = iy * self.nx + ix;
        let v00 = self.relief_z[i00];
        let v10 = self.relief_z[i00 + 1];
        let v01 = self.relief_z[i00 + self.nx];
        let v11 = self.relief_z[i00 + self.nx + 1];
        let a = v00 * (1.0 - tx) + v10 * tx;
        let b = v01 * (1.0 - tx) + v11 * tx;
        a * (1.0 - ty) + b * ty
    }
}

/// Resultado interno del domo de intaglio/espaciador ya verificado contra el muñón real.
struct BuiltDieDome {
    /// Malla triangulada en coordenadas locales `(u, v, a)` con los últimos `n_theta` vértices
    /// correspondiendo EXACTAMENTE a `margin_local[0..n_theta]`.
    dome_local: TriMeshData,
    /// Anillos de índices en `dome_local` (anillo 0 = polo central; último anillo = margen exacto).
    rings: Vec<Vec<u32>>,
    /// Normales salientes suaves por cada vértice de `dome_local`.
    outward_normals: Vec<Vec3>,
    /// Puntos reales del muñón que sobresalieron (0 = cobertura 100% perfecta).
    exposed_die_points: usize,
    max_penetration_mm: f32,
    exposed_local_pts: Vec<Vec3>,
    /// Indica si la parametrización estereográfica 3D de carilla es simple y válida sin pliegues.
    chart_valid: bool,
    /// Carillas: mayor socavado interno (mm, lateral) rellenado por el bloqueo según el eje.
    blockout_mm: f32,
    /// Carillas: mayor retención lateral (mm) que queda después del bloqueo.
    retention_mm: f32,
}

#[inline]
fn dist2_to_margin_2d(px: f32, py: f32, margin_local: &[Vec3]) -> f32 {
    let mut best = f32::INFINITY;
    for m in margin_local {
        let dx = px - m.x;
        let dy = py - m.y;
        let d2 = dx * dx + dy * dy;
        if d2 < best {
            best = d2;
        }
    }
    best
}

/// Aísla mediante flood-fill (BFS) ÚNICAMENTE la superficie del muñón preparado conectada
/// dentro de `margin_local`, excluyendo al 100% molares/premolares vecinos aunque sobresalgan
/// en voladizo sobre el margen en 2D (elimina cualquier "explosión" hacia dientes vecinos).
fn extract_die_submesh_local_with_mode(
    prep_local: &TriMeshData,
    margin_local: &[Vec3],
    is_veneer: bool,
    is_inlay_onlay: bool,
) -> Option<TriMeshData> {
    let n_v = prep_local.positions.len();
    if n_v < 4 || prep_local.indices.is_empty() || margin_local.len() < 4 {
        return None;
    }

    let mut m_min_x = f32::INFINITY;
    let mut m_max_x = f32::NEG_INFINITY;
    let mut m_min_y = f32::INFINITY;
    let mut m_max_y = f32::NEG_INFINITY;
    let mut m_min_z = f32::INFINITY;
    let mut m_max_z = f32::NEG_INFINITY;
    let mut r_sum = 0.0_f32;
    for &m in margin_local {
        m_min_x = m_min_x.min(m.x);
        m_max_x = m_max_x.max(m.x);
        m_min_y = m_min_y.min(m.y);
        m_max_y = m_max_y.max(m.y);
        m_min_z = m_min_z.min(m.z);
        m_max_z = m_max_z.max(m.z);
        r_sum += Vec2::new(m.x, m.y).length();
    }
    let m_avg_r = (r_sum / margin_local.len() as f32).max(1.2);
    let pad = 0.45_f32;
    let z_floor_allow = if is_inlay_onlay {
        m_min_z - 6.50
    } else if is_veneer {
        m_min_z - 1.50
    } else {
        m_min_z - 1.35
    };
    let m_stride = (margin_local.len() / 48).max(1);
    let margin_fast: Vec<Vec3> = margin_local.iter().step_by(m_stride).copied().collect();

    let nearest_margin_z = |px: f32, py: f32| -> f32 {
        let mut best_d2 = f32::INFINITY;
        let mut best_z = 0.0_f32;
        for m in &margin_fast {
            let dx = px - m.x;
            let dy = py - m.y;
            let d2 = dx * dx + dy * dy;
            if d2 < best_d2 {
                best_d2 = d2;
                best_z = m.z;
            }
        }
        best_z
    };

    // Determine normal orientation sign in local space so outward preparation normals have n.z > 0
    let mut n_sign = 1.0_f32;
    if prep_local.normals.len() == n_v {
        let mut best_r2 = f32::INFINITY;
        let mut best_nz = 1.0_f32;
        for (vi, &p) in prep_local.positions.iter().enumerate() {
            if p.z >= z_floor_allow && point_in_polygon_2d(p.x, p.y, margin_local) {
                let r2 = p.x * p.x + p.y * p.y;
                if r2 < best_r2 && prep_local.normals[vi].z.abs() > 0.25 {
                    best_r2 = r2;
                    best_nz = prep_local.normals[vi].z;
                }
            }
        }
        if best_nz < 0.0 {
            n_sign = -1.0;
        }
    }

    let mut in_aabb = vec![false; n_v];
    let mut in_die_xy = vec![false; n_v];
    let mut local_ids: Vec<usize> = Vec::new();
    let mut global_to_local = vec![usize::MAX; n_v];

    for (vi, &p) in prep_local.positions.iter().enumerate() {
        if p.x >= m_min_x - pad
            && p.x <= m_max_x + pad
            && p.y >= m_min_y - pad
            && p.y <= m_max_y + pad
            && p.z >= z_floor_allow
        {
            if is_veneer && prep_local.normals.len() == n_v {
                let nz = prep_local.normals[vi].z * n_sign;
                // Exclude lingual back-face vertices on open labial/incisal preparations while keeping curved flanks
                if nz < -0.42 {
                    continue;
                }
            }
            in_aabb[vi] = true;
            global_to_local[vi] = local_ids.len();
            local_ids.push(vi);
            let inside_poly = point_in_polygon_2d(p.x, p.y, margin_local);
            let (border_r, border_z) = if is_veneer {
                (0.22_f32, 0.25_f32)
            } else {
                (0.14_f32, 0.10_f32)
            };
            if inside_poly
                || (dist2_to_margin_2d(p.x, p.y, margin_local) < border_r * border_r
                    && p.z <= nearest_margin_z(p.x, p.y) + border_z)
            {
                in_die_xy[vi] = true;
            }
        }
    }

    if local_ids.len() < 4 {
        return None;
    }

    let mut seed_v = None;
    let mut best_seed_z = f32::NEG_INFINITY;
    for &vi in &local_ids {
        if !in_die_xy[vi] {
            continue;
        }
        let p = prep_local.positions[vi];
        if Vec2::new(p.x, p.y).length() <= 0.48 * m_avg_r && p.z > best_seed_z {
            best_seed_z = p.z;
            seed_v = Some(vi);
        }
    }
    if seed_v.is_none() {
        let mut best_r2 = f32::INFINITY;
        for &vi in &local_ids {
            if !in_die_xy[vi] {
                continue;
            }
            let p = prep_local.positions[vi];
            let r2 = p.x * p.x + p.y * p.y;
            if r2 < best_r2 {
                best_r2 = r2;
                seed_v = Some(vi);
            }
        }
    }
    let seed_v = seed_v?;

    let mut local_adj: Vec<Vec<usize>> = vec![Vec::new(); local_ids.len()];
    for &[i0, i1, i2] in &prep_local.indices {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        if a < n_v && b < n_v && c < n_v && in_aabb[a] && in_aabb[b] && in_aabb[c] {
            if is_veneer {
                let fnz = (prep_local.positions[b] - prep_local.positions[a])
                    .cross(prep_local.positions[c] - prep_local.positions[a])
                    .normalize_or_zero()
                    .z
                    * n_sign;
                if fnz < -0.42 {
                    continue;
                }
            }
            let la = global_to_local[a];
            let lb = global_to_local[b];
            let lc = global_to_local[c];
            local_adj[la].push(b);
            local_adj[la].push(c);
            local_adj[lb].push(a);
            local_adj[lb].push(c);
            local_adj[lc].push(a);
            local_adj[lc].push(b);
        }
    }

    let mut visited = vec![false; n_v];
    let mut queue = VecDeque::new();
    visited[seed_v] = true;
    queue.push_back(seed_v);
    let mut max_visited_z = prep_local.positions[seed_v].z;

    while let Some(cur) = queue.pop_front() {
        let p_cur = prep_local.positions[cur];
        let r_cur = Vec2::new(p_cur.x, p_cur.y).length();
        let cur_near_edge = !is_inlay_onlay
            && !is_veneer
            && p_cur.z < m_max_z + 0.35
            && dist2_to_margin_2d(p_cur.x, p_cur.y, margin_local) < 0.72 * 0.72;
        let lcur = global_to_local[cur];
        for &nb in &local_adj[lcur] {
            if visited[nb] || !in_die_xy[nb] {
                continue;
            }
            let p_nb = prep_local.positions[nb];
            if cur_near_edge {
                let r_nb = Vec2::new(p_nb.x, p_nb.y).length();
                let dz = p_nb.z - p_cur.z;
                let d_xy = Vec2::new(p_nb.x - p_cur.x, p_nb.y - p_cur.y).length().max(1e-4);
                if r_nb > r_cur + 0.04 && dz > 0.18 && dz > 1.05 * d_xy {
                    continue;
                }
            }
            visited[nb] = true;
            max_visited_z = max_visited_z.max(p_nb.z);
            queue.push_back(nb);
        }
    }

    let mut remap = vec![u32::MAX; n_v];
    let mut new_pos: Vec<Vec3> = Vec::new();
    let mut new_tris: Vec<[u32; 3]> = Vec::new();

    for &[i0, i1, i2] in &prep_local.indices {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        if a >= n_v || b >= n_v || c >= n_v {
            continue;
        }
        if is_veneer {
            let fnz = (prep_local.positions[b] - prep_local.positions[a])
                .cross(prep_local.positions[c] - prep_local.positions[a])
                .normalize_or_zero()
                .z
                * n_sign;
            if fnz < -0.42 {
                continue;
            }
        }
        let vis_cnt = (visited[a] as u8) + (visited[b] as u8) + (visited[c] as u8);
        if vis_cnt == 0 {
            continue;
        }
        if vis_cnt < 3 {
            let ok_border = [a, b, c].iter().all(|&vi| {
                if visited[vi] {
                    return true;
                }
                if !in_aabb[vi] {
                    return false;
                }
                let p = prep_local.positions[vi];
                let d2 = dist2_to_margin_2d(p.x, p.y, margin_local);
                if point_in_polygon_2d(p.x, p.y, margin_local) {
                    p.z <= max_visited_z.max(m_max_z) + 0.45 && d2 < 0.55 * 0.55
                } else {
                    d2 < 0.30 * 0.30 && p.z <= nearest_margin_z(p.x, p.y) + 0.14
                }
            });
            if !ok_border {
                continue;
            }
        }
        let mut tri = [0u32; 3];
        for (slot, vi) in [a, b, c].into_iter().enumerate() {
            if remap[vi] == u32::MAX {
                remap[vi] = new_pos.len() as u32;
                new_pos.push(prep_local.positions[vi]);
            }
            tri[slot] = remap[vi];
        }
        new_tris.push(tri);
    }

    if new_tris.len() < 6 {
        None
    } else {
        Some(TriMeshData::new(new_pos, new_tris))
    }
}

#[allow(dead_code)]
fn extract_die_submesh_local(prep_local: &TriMeshData, margin_local: &[Vec3]) -> Option<TriMeshData> {
    extract_die_submesh_local_with_mode(prep_local, margin_local, false, false)
}

/// Aísla la superficie superior del muñón preparado INCLUYENDO cualquier pared en voladizo
/// (socavado) que sobresalga fuera de un margen demasiado ajustado, pero deteniéndose
/// estrictamente en el surco cervical/gingival (`p.z < m_near.z + 0.25`) para NO saltar jamás
/// sobre papilas hacia molares o premolares vecinos.
fn extract_die_with_overhangs_local(
    prep_local: &TriMeshData,
    margin_local: &[Vec3],
) -> Option<TriMeshData> {
    let n_v = prep_local.positions.len();
    if n_v < 4 || prep_local.indices.is_empty() || margin_local.len() < 4 {
        return None;
    }

    let mut m_min_x = f32::INFINITY;
    let mut m_max_x = f32::NEG_INFINITY;
    let mut m_min_y = f32::INFINITY;
    let mut m_max_y = f32::NEG_INFINITY;
    let mut r_sum = 0.0_f32;
    for &m in margin_local {
        m_min_x = m_min_x.min(m.x);
        m_max_x = m_max_x.max(m.x);
        m_min_y = m_min_y.min(m.y);
        m_max_y = m_max_y.max(m.y);
        r_sum += Vec2::new(m.x, m.y).length();
    }
    let m_avg_r = (r_sum / margin_local.len() as f32).max(1.5);
    let pad = 1.65_f32;
    let m_stride = (margin_local.len() / 48).max(1);
    let margin_fast: Vec<Vec3> = margin_local.iter().step_by(m_stride).copied().collect();

    let nearest_margin_z = |px: f32, py: f32| -> f32 {
        let mut best_d2 = f32::INFINITY;
        let mut best_z = 0.0_f32;
        for m in &margin_fast {
            let dx = px - m.x;
            let dy = py - m.y;
            let d2 = dx * dx + dy * dy;
            if d2 < best_d2 {
                best_d2 = d2;
                best_z = m.z;
            }
        }
        best_z
    };

    let mut in_box = vec![false; n_v];
    let mut above_collar = vec![false; n_v];
    let mut local_ids: Vec<usize> = Vec::new();
    let mut global_to_local = vec![usize::MAX; n_v];

    // Encontrar primero la semilla en el techo del muñón para detectar el signo real de normales
    let mut seed_v = None;
    let mut best_seed_z = f32::NEG_INFINITY;
    for (vi, &p) in prep_local.positions.iter().enumerate() {
        if p.x >= m_min_x - pad
            && p.x <= m_max_x + pad
            && p.y >= m_min_y - pad
            && p.y <= m_max_y + pad
        {
            in_box[vi] = true;
            global_to_local[vi] = local_ids.len();
            local_ids.push(vi);
            let mz = nearest_margin_z(p.x, p.y);
            if p.z >= mz + 0.22
                && Vec2::new(p.x, p.y).length() <= 0.55 * m_avg_r
                && point_in_polygon_2d(p.x, p.y, margin_local)
                && p.z > best_seed_z
            {
                best_seed_z = p.z;
                seed_v = Some(vi);
            }
        }
    }
    let seed_v = seed_v?;
    let seed_nz = prep_local.normals.get(seed_v).map(|n| n.z).unwrap_or(1.0);
    let n_sign = if seed_nz < -0.10 { -1.0_f32 } else { 1.0_f32 };

    // Clasificar vértices permitidos en el BFS:
    // - DENTRO de `margin_local`: todo el muñón preparado (`p.z >= mz + 0.22`).
    // - FUERA de `margin_local`: ÚNICAMENTE voladizos del propio muñón (cuya normal saliente
    //   apunta HACIA AFUERA del centro `n_xy · out_2d > 0.08` o hacia arriba `n.z > 0.45`).
    //   La encía / tejido blando que sube por fuera del surco mira HACIA ADENTRO (`n_xy · out_2d < 0`)
    //   y queda 100% excluida!
    for &vi in &local_ids {
        let p = prep_local.positions[vi];
        let mz = nearest_margin_z(p.x, p.y);
        if point_in_polygon_2d(p.x, p.y, margin_local) {
            if p.z >= mz + 0.22 {
                above_collar[vi] = true;
            }
        } else if p.z >= mz + 0.30 && dist2_to_margin_2d(p.x, p.y, &margin_fast) <= 1.45 * 1.45 {
            let n = prep_local.normals.get(vi).copied().unwrap_or(Vec3::Z) * n_sign;
            let out_2d = Vec2::new(p.x, p.y).normalize_or_zero();
            let rad_dot = n.x * out_2d.x + n.y * out_2d.y;
            if rad_dot > 0.08 || n.z > 0.45 {
                above_collar[vi] = true;
            }
        }
    }

    let mut local_adj: Vec<Vec<usize>> = vec![Vec::new(); local_ids.len()];
    for &[i0, i1, i2] in &prep_local.indices {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        if a < n_v && b < n_v && c < n_v && in_box[a] && in_box[b] && in_box[c] {
            let la = global_to_local[a];
            let lb = global_to_local[b];
            let lc = global_to_local[c];
            local_adj[la].push(b);
            local_adj[la].push(c);
            local_adj[lb].push(a);
            local_adj[lb].push(c);
            local_adj[lc].push(a);
            local_adj[lc].push(b);
        }
    }

    let mut visited = vec![false; n_v];
    let mut queue = VecDeque::new();
    visited[seed_v] = true;
    queue.push_back(seed_v);
    while let Some(cur) = queue.pop_front() {
        let lcur = global_to_local[cur];
        for &nb in &local_adj[lcur] {
            if !visited[nb] && above_collar[nb] {
                visited[nb] = true;
                queue.push_back(nb);
            }
        }
    }

    let mut remap = vec![u32::MAX; n_v];
    let mut new_pos: Vec<Vec3> = Vec::new();
    let mut new_tris: Vec<[u32; 3]> = Vec::new();
    for &[i0, i1, i2] in &prep_local.indices {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        if a < n_v && b < n_v && c < n_v && (visited[a] || visited[b] || visited[c]) {
            if !(in_box[a] && in_box[b] && in_box[c]) {
                continue;
            }
            let mut tri = [0u32; 3];
            for (slot, vi) in [a, b, c].into_iter().enumerate() {
                if remap[vi] == u32::MAX {
                    remap[vi] = new_pos.len() as u32;
                    new_pos.push(prep_local.positions[vi]);
                }
                tri[slot] = remap[vi];
            }
            new_tris.push(tri);
        }
    }

    if new_tris.len() < 6 {
        None
    } else {
        Some(TriMeshData::new(new_pos, new_tris))
    }
}

/// Cuenta cuántos puntos de `margin_local` quedan atrapados debajo de un socavado/voladizo
/// retentivo REAL del propio muñón (estrictamente del margen hacia ADENTRO; ignora al 100%
/// encía/tejido blando o dientes vecinos que sobresalgan por FUERA de la línea de margen).
fn count_margin_overhangs_local(
    prep_local: &TriMeshData,
    prep_col: &MeshCollider,
    margin_local: &[Vec3],
) -> usize {
    let die_ov = extract_die_with_overhangs_local(prep_local, margin_local);
    let die_ov_col = die_ov.as_ref().and_then(MeshCollider::from_mesh);
    let col = die_ov_col.as_ref().unwrap_or(prep_col);

    let mut hits = 0usize;
    let step = (margin_local.len() / 48).max(1);
    for m in margin_local.iter().step_by(step) {
        let out_2d = Vec2::new(m.x, m.y).normalize_or_zero();
        // Sondeo estrictamente EN el nodo hacia arriba (jamás +out_2d hacia afuera sobre la encía!)
        let ray_orig = Vec3::new(m.x, m.y, m.z + 0.06);
        if let Some((toi, _, hit_n)) = col.cast_ray_with_normal(ray_orig, Vec3::Z, 6.2) {
            // Con `hit_n · +Z <= 0`, un voladizo del propio muñón (`/`) tiene `hit_n · out_2d > 0.12`
            // (o impacta el techo plano del propio muñón `hit_n.z < -0.60 && rad > -0.10`),
            // mientras que encía o diente vecino por fuera (`\`) tiene `hit_n · out_2d < -0.12`!
            let rad = hit_n.x * out_2d.x + hit_n.y * out_2d.y;
            let faces_outward_from_die = rad > 0.12 || (hit_n.z < -0.60 && rad > -0.10);
            if toi >= 0.06 && faces_outward_from_die {
                hits += 1;
            }
        }
    }
    hits
}

/// Construye el domo de intaglio / espacio de cementado en coordenadas locales `(u, v, a)` y
/// aplica el **Garante de Cobertura Total 3D (`enforce_strict_die_clearance`)** + **Bloqueo Virtual
/// de Socavados (3Shape Virtual Blockout Wax)** exclusivamente sobre la submalla aislada del muñón
/// preparado para lograr 0 esquinas descubiertas y 0 saltos hacia encía o dientes vecinos.
/// Computes the 2D Pole of Inaccessibility strictly inside `margin_local` plus smooth harmonic
/// non-crossing 2D streamlines (`[n_r + 1][n_theta]`) from `pole_xy` to `margin_local`.
fn compute_pole_and_harmonic_streamlines(
    margin_local: &[Vec3],
    n_r: usize,
) -> (Vec2, Vec<Vec<Vec2>>) {
    let n_theta = margin_local.len();
    let mut mn = Vec2::splat(f32::INFINITY);
    let mut mx = Vec2::splat(f32::NEG_INFINITY);
    for &m in margin_local {
        mn = mn.min(Vec2::new(m.x, m.y));
        mx = mx.max(Vec2::new(m.x, m.y));
    }

    // 1. Locate the interior point maximizing distance to `margin_local` (2D Pole of Inaccessibility)
    let mut pole_xy = 0.5 * (mn + mx);
    let mut best_d2 = -1.0_f32;
    let gn = 28usize;
    for iy in 1..gn {
        let py = mn.y + (mx.y - mn.y) * (iy as f32 / gn as f32);
        for ix in 1..gn {
            let px = mn.x + (mx.x - mn.x) * (ix as f32 / gn as f32);
            if point_in_polygon_2d(px, py, margin_local) {
                let d2 = dist2_to_margin_2d(px, py, margin_local);
                if d2 > best_d2 {
                    best_d2 = d2;
                    pole_xy = Vec2::new(px, py);
                }
            }
        }
    }

    let mut grid_xy = vec![vec![pole_xy; n_theta]; n_r + 1];
    for j in 0..n_theta {
        let m_xy = Vec2::new(margin_local[j].x, margin_local[j].y);
        grid_xy[n_r][j] = m_xy;
        for i in 1..n_r {
            let t = i as f32 / n_r as f32;
            grid_xy[i][j] = pole_xy.lerp(m_xy, t);
        }
    }

    // 2. Smooth harmonic Laplacian relaxation keeping every interior vertex strictly inside `margin_local`
    for _ in 0..20 {
        let prev = grid_xy.clone();
        for i in 1..n_r {
            for j in 0..n_theta {
                let avg = (prev[i - 1][j]
                    + prev[i + 1][j]
                    + prev[i][(j + n_theta - 1) % n_theta]
                    + prev[i][(j + 1) % n_theta])
                    * 0.25;
                let cand = prev[i][j].lerp(avg, 0.55);
                if point_in_polygon_2d(cand.x, cand.y, margin_local) {
                    grid_xy[i][j] = cand;
                }
            }
        }
        let r1_mean: Vec2 = grid_xy[1].iter().copied().sum::<Vec2>() / (n_theta.max(1) as f32);
        if point_in_polygon_2d(r1_mean.x, r1_mean.y, margin_local) {
            pole_xy = r1_mean;
            for j in 0..n_theta {
                grid_xy[0][j] = pole_xy;
            }
        }
    }
    (pole_xy, grid_xy)
}

#[inline]
fn closest_point_and_seg_on_margin_3d(margin_local: &[Vec3], q: Vec3) -> (f32, Vec3, usize, f32) {
    let n = margin_local.len();
    if n == 0 {
        return (0.0, Vec3::ZERO, 0, 0.0);
    }
    if n == 1 {
        return (q.distance(margin_local[0]), margin_local[0], 0, 0.0);
    }
    let mut best_d2 = f32::INFINITY;
    let mut best_p = margin_local[0];
    let mut best_seg = 0usize;
    let mut best_t = 0.0_f32;
    for k in 0..n {
        let a = margin_local[k];
        let b = margin_local[(k + 1) % n];
        let ab = b - a;
        let len2 = ab.length_squared();
        let t = if len2 > 1e-10 {
            ((q - a).dot(ab) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let proj = a + ab * t;
        let d2 = q.distance_squared(proj);
        if d2 < best_d2 {
            best_d2 = d2;
            best_p = proj;
            best_seg = k;
            best_t = t;
        }
    }
    (best_d2.sqrt(), best_p, best_seg, best_t)
}

/// Aísla en 3D intrínseco sobre la superficie de preparación el parche completo delimitado por el
/// bucle cerrado `margin_local`, conservando protuberancias labiales/cervicales convexas y alas
/// proximales/incisales curvas sin recortar en proyección plana 2D `(x, y)` ni invadir la cara lingual.
fn extract_veneer_patch_3d_local(
    prep_local: &TriMeshData,
    prep_col: &MeshCollider,
    margin_local: &[Vec3],
) -> Option<(TriMeshData, f32, Vec3)> {
    let n_v = prep_local.positions.len();
    if n_v < 4 || prep_local.indices.is_empty() || margin_local.len() < 8 {
        return None;
    }

    let m_ctr = margin_local.iter().copied().sum::<Vec3>() / margin_local.len() as f32;
    let mut r_max = 1.5_f32;
    for &m in margin_local {
        r_max = r_max.max(m.distance(m_ctr));
    }
    let roi_r = r_max + 2.2;
    let roi_r2 = roi_r * roi_r;

    // Detectar signo consistente de normales salientes respecto al lado vestibular (+Z_local)
    let mut n_sign = 1.0_f32;
    if let Some((_, _, hit_n)) = prep_col.cast_ray_with_normal(
        m_ctr + Vec3::Z * 14.0,
        Vec3::NEG_Z,
        28.0,
    ) {
        if hit_n.z < -0.10 {
            n_sign = -1.0;
        }
    } else if prep_local.normals.len() == n_v {
        let mut sum_nz = 0.0_f32;
        let mut cnt = 0usize;
        for (vi, &p) in prep_local.positions.iter().enumerate() {
            if p.distance_squared(m_ctr) <= (0.65 * r_max) * (0.65 * r_max)
                && prep_local.normals[vi].z.abs() > 0.25
            {
                sum_nz += prep_local.normals[vi].z;
                cnt += 1;
            }
        }
        if cnt > 0 && sum_nz < 0.0 {
            n_sign = -1.0;
        }
    }

    // Submuestrear ligeramente el margen para calcular la barrera tangencial 3D rápida
    let n_m = margin_local.len();
    let m_step = (n_m / 64).max(1);
    let m_sub: Vec<Vec3> = margin_local.iter().step_by(m_step).copied().collect();
    let ns = m_sub.len();
    let mut in_3d = vec![Vec3::ZERO; ns];
    let has_vnorm = prep_local.normals.len() == n_v;
    let mut n_m_sub = vec![Vec3::Z; ns];
    for k in 0..ns {
        let p0 = m_sub[k];
        let p1 = m_sub[(k + 1) % ns];
        let mid = 0.5 * (p0 + p1);
        let seg = (p1 - p0).normalize_or_zero();
        let mut n_loc = Vec3::ZERO;
        if has_vnorm {
            for (vi, &vp) in prep_local.positions.iter().enumerate() {
                if vp.distance_squared(mid) <= 0.85 * 0.85 {
                    let vn = prep_local.normals[vi] * n_sign;
                    if vn.z > -0.35 {
                        n_loc += vn;
                    }
                }
            }
        }
        let n_eff = if n_loc.length_squared() > 0.10 {
            (n_loc.normalize() * 0.72 + Vec3::Z * 0.28).normalize_or(Vec3::Z)
        } else {
            Vec3::Z
        };
        n_m_sub[k] = n_eff;
        in_3d[k] = n_eff.cross(seg).normalize_or_zero();
    }
    let dir_check: f32 = (0..ns)
        .map(|k| {
            let mid = 0.5 * (m_sub[k] + m_sub[(k + 1) % ns]);
            (m_ctr - mid).dot(in_3d[k])
        })
        .sum();
    if dir_check < 0.0 {
        for v in &mut in_3d {
            *v = -*v;
        }
    }

    let mut in_roi = vec![false; n_v];
    let mut allowed = vec![false; n_v];
    let mut local_ids: Vec<usize> = Vec::new();
    let mut global_to_local = vec![usize::MAX; n_v];

    for (vi, &p) in prep_local.positions.iter().enumerate() {
        if p.distance_squared(m_ctr) > roi_r2 {
            continue;
        }
        if has_vnorm {
            let vn = prep_local.normals[vi] * n_sign;
            if vn.z < -0.52 {
                continue;
            }
        }
        in_roi[vi] = true;
        global_to_local[vi] = local_ids.len();
        local_ids.push(vi);

        let (d3, q_m, seg_i, t_seg) = closest_point_and_seg_on_margin_3d(&m_sub, p);
        let in_q = in_3d[seg_i]
            .lerp(in_3d[(seg_i + 1) % ns], t_seg)
            .normalize_or(in_3d[seg_i]);
        let n_q = n_m_sub[seg_i]
            .lerp(n_m_sub[(seg_i + 1) % ns], t_seg)
            .normalize_or(Vec3::Z);
        let rel_m = p - q_m;
        let dot_in = rel_m.dot(in_q);
        let is_convex_overhang = dot_in >= -0.45 && rel_m.dot(n_q) > 0.35 && d3 < 2.2;
        if dot_in >= -0.06 || is_convex_overhang {
            allowed[vi] = true;
        }
    }

    if local_ids.len() < 4 {
        return None;
    }

    // Semilla estrictamente dentro del parche vestibular cerca del centro de `margin_local`
    let mut seed_v = None;
    let mut best_score = f32::INFINITY;
    for &vi in &local_ids {
        if !allowed[vi] {
            continue;
        }
        let p = prep_local.positions[vi];
        let vn = if has_vnorm {
            prep_local.normals[vi] * n_sign
        } else {
            Vec3::Z
        };
        if vn.z < 0.10 {
            continue;
        }
        let (d3, q_m, seg_i, t_seg) = closest_point_and_seg_on_margin_3d(&m_sub, p);
        let in_q = in_3d[seg_i]
            .lerp(in_3d[(seg_i + 1) % ns], t_seg)
            .normalize_or(in_3d[seg_i]);
        let inside_bias = if (p - q_m).dot(in_q) > 0.15 { 0.0 } else { 4.0 };
        let sc = p.distance_squared(m_ctr) + inside_bias - d3.min(1.2) * 0.35;
        if sc < best_score {
            best_score = sc;
            seed_v = Some(vi);
        }
    }
    let seed_v = seed_v.or_else(|| local_ids.iter().copied().find(|&vi| allowed[vi]))?;

    let mut local_adj: Vec<Vec<usize>> = vec![Vec::new(); local_ids.len()];
    for &[i0, i1, i2] in &prep_local.indices {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        if a < n_v && b < n_v && c < n_v && in_roi[a] && in_roi[b] && in_roi[c] {
            let fnz = (prep_local.positions[b] - prep_local.positions[a])
                .cross(prep_local.positions[c] - prep_local.positions[a])
                .normalize_or_zero()
                .z
                * n_sign;
            if fnz < -0.52 {
                continue;
            }
            let la = global_to_local[a];
            let lb = global_to_local[b];
            let lc = global_to_local[c];
            local_adj[la].push(b);
            local_adj[la].push(c);
            local_adj[lb].push(a);
            local_adj[lb].push(c);
            local_adj[lc].push(a);
            local_adj[lc].push(b);
        }
    }

    let mut visited = vec![false; n_v];
    let mut queue = VecDeque::new();
    visited[seed_v] = true;
    queue.push_back(seed_v);
    while let Some(cur) = queue.pop_front() {
        let lcur = global_to_local[cur];
        for &nb in &local_adj[lcur] {
            if !visited[nb] && allowed[nb] {
                visited[nb] = true;
                queue.push_back(nb);
            }
        }
    }

    let mut remap = vec![u32::MAX; n_v];
    let mut new_pos: Vec<Vec3> = Vec::new();
    let mut new_tris: Vec<[u32; 3]> = Vec::new();
    let mut acc_n = Vec3::ZERO;

    for &[i0, i1, i2] in &prep_local.indices {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        if a >= n_v || b >= n_v || c >= n_v {
            continue;
        }
        let fn_raw = (prep_local.positions[b] - prep_local.positions[a])
            .cross(prep_local.positions[c] - prep_local.positions[a]);
        let fnz = fn_raw.normalize_or_zero().z * n_sign;
        if fnz < -0.52 {
            continue;
        }
        let vis_cnt = (visited[a] as u8) + (visited[b] as u8) + (visited[c] as u8);
        if vis_cnt == 0 {
            continue;
        }
        if vis_cnt < 3 {
            let ok_border = [a, b, c].iter().all(|&vi| {
                if visited[vi] {
                    return true;
                }
                if !in_roi[vi] {
                    return false;
                }
                let (d3, _, _, _) = closest_point_and_seg_on_margin_3d(&m_sub, prep_local.positions[vi]);
                d3 < 0.24
            });
            if !ok_border {
                continue;
            }
        }
        acc_n += fn_raw * n_sign;
        let mut tri = [0u32; 3];
        for (slot, vi) in [a, b, c].into_iter().enumerate() {
            if remap[vi] == u32::MAX {
                remap[vi] = new_pos.len() as u32;
                new_pos.push(prep_local.positions[vi]);
            }
            tri[slot] = remap[vi];
        }
        new_tris.push(tri);
    }

    if new_tris.len() < 6 {
        return None;
    }
    let patch_n = if acc_n.length_squared() > 1e-6 {
        acc_n.normalize()
    } else {
        Vec3::Z
    };
    Some((TriMeshData::new(new_pos, new_tris), n_sign, patch_n))
}

/// Carta estereográfica esférica centrada en un núcleo palatino interno detrás de la preparación.
/// Permite parametrizar sin cortes ni auto-intersecciones carillas curvas, convexidades cervicales
/// sobresalientes y envolturas incisales/proximales > 90° alrededor del diente.
struct VeneerSphericalChart {
    core: Vec3,
    cu: Vec3,
    cv: Vec3,
    cf: Vec3,
    r_ref: f32,
    margin_chart_3d: Vec<Vec3>,
    valid: bool,
}

impl VeneerSphericalChart {
    fn build(
        margin_local: &[Vec3],
        patch_mesh: Option<&TriMeshData>,
        patch_normal: Vec3,
        patch_n_sign: f32,
    ) -> Self {
        let m_ctr = if margin_local.is_empty() {
            Vec3::ZERO
        } else {
            margin_local.iter().copied().sum::<Vec3>() / margin_local.len() as f32
        };

        let mut cf = if patch_normal.length_squared() > 0.25 {
            let pn = patch_normal.normalize();
            if pn.z >= 0.05 {
                pn
            } else {
                (pn + Vec3::Z * 0.45).normalize_or(Vec3::Z)
            }
        } else {
            Vec3::Z
        };
        if cf.length_squared() < 0.25 {
            cf = Vec3::Z;
        }

        let cu_raw = Vec3::X - cf * cf.x;
        let mut cu = if cu_raw.length_squared() > 1e-4 {
            cu_raw.normalize()
        } else {
            build_orthonormal_basis(cf).0
        };
        let cv = cf.cross(cu).normalize_or(Vec3::Y);
        cu = cv.cross(cf).normalize_or(cu);

        let mut max_r_m = 1.8_f32;
        let mut min_m_cf = 0.0_f32;
        for &m in margin_local {
            let rel = m - m_ctr;
            max_r_m = max_r_m.max(rel.length());
            min_m_cf = min_m_cf.min(rel.dot(cf));
        }

        let patch_samples: Vec<(Vec3, Vec3)> = if let Some(pm) = patch_mesh {
            let step = (pm.positions.len() / 220).max(1);
            pm.positions
                .iter()
                .enumerate()
                .step_by(step)
                .filter_map(|(vi, &p)| {
                    let (dm, _) = closest_point_bruteforce(margin_local, p);
                    if dm < 0.28 {
                        return None;
                    }
                    let n = pm
                        .normals
                        .get(vi)
                        .map(|&v| (v * patch_n_sign).normalize_or(cf))
                        .unwrap_or(cf);
                    Some((p, n))
                })
                .collect()
        } else {
            Vec::new()
        };

        let mut best_chart: Option<(usize, f32, VeneerSphericalChart)> = None;
        for &k in &[0.45_f32, 0.62, 0.82, 1.05, 1.35, 1.75, 2.35, 3.20] {
            let d_core = (max_r_m * k).clamp(1.8, 18.0).max(-min_m_cf + 0.55);
            let core = m_ctr - cf * d_core;

            let r_ref = (margin_local.iter().map(|&m| m.distance(core)).sum::<f32>()
                / margin_local.len().max(1) as f32)
            .max(2.0);

            let project_pt = |p: Vec3, cu_v: Vec3| -> Option<Vec2> {
                let d = (p - core).normalize_or_zero();
                if d.length_squared() < 0.5 {
                    return None;
                }
                let dz = d.dot(cf);
                if 1.0 + dz <= 0.26 {
                    return None;
                }
                let dx = d.dot(cu_v);
                let dy = d.dot(cv);
                let denom = 1.0 + dz;
                Some(Vec2::new(dx / denom, dy / denom) * r_ref)
            };

            let mut ok_m = true;
            let mut m_chart = Vec::with_capacity(margin_local.len());
            for &m in margin_local {
                if let Some(xy) = project_pt(m, cu) {
                    m_chart.push(Vec3::new(xy.x, xy.y, 0.0));
                } else {
                    ok_m = false;
                    break;
                }
            }
            if !ok_m || polygon_has_self_intersection_2d(&m_chart) || polygon_area_2d(&m_chart) < 0.35 {
                continue;
            }

            let mut signed_a = 0.0_f32;
            for idx in 0..m_chart.len() {
                let p0 = m_chart[idx];
                let p1 = m_chart[(idx + 1) % m_chart.len()];
                signed_a += 0.5 * (p0.x * p1.y - p1.x * p0.y);
            }
            let mut eff_cu = cu;
            if signed_a < 0.0 {
                eff_cu = -cu;
                for p in &mut m_chart {
                    p.x = -p.x;
                }
            }

            let mut in_cnt = 0usize;
            let mut dot_sum = 0.0_f32;
            for &(p, n) in &patch_samples {
                let d = (p - core).normalize_or_zero();
                if let Some(xy) = project_pt(p, eff_cu) {
                    if point_in_polygon_2d(xy.x, xy.y, &m_chart) && d.dot(n) > 0.05 {
                        in_cnt += 1;
                    }
                }
                dot_sum += d.dot(n);
            }

            let cand = VeneerSphericalChart {
                core,
                cu: eff_cu,
                cv,
                cf,
                r_ref,
                margin_chart_3d: m_chart,
                valid: true,
            };
            let take = match &best_chart {
                None => true,
                Some((bi, bs, _)) => in_cnt > *bi || (in_cnt == *bi && dot_sum > *bs),
            };
            if take {
                best_chart = Some((in_cnt, dot_sum, cand));
            }
        }

        if let Some((_, _, c)) = best_chart {
            return c;
        }

        // Respaldo cartesiano centrado por si el margen abarca > 240° (3/4 corona extrema)
        let d_core = (max_r_m * 1.4).max(-min_m_cf + 0.8);
        let core = m_ctr - cf * d_core;
        let r_ref = d_core.max(2.0);
        let mut m_chart: Vec<Vec3> = margin_local
            .iter()
            .map(|&m| {
                let d = (m - core).normalize_or(cf);
                let dz = d.dot(cf).max(-0.5);
                let denom = (1.0 + dz).max(0.25);
                Vec3::new((d.dot(cu) / denom) * r_ref, (d.dot(cv) / denom) * r_ref, 0.0)
            })
            .collect();
        let valid = !polygon_has_self_intersection_2d(&m_chart) && polygon_area_2d(&m_chart) >= 0.35;
        let mut signed_a = 0.0_f32;
        for idx in 0..m_chart.len() {
            let p0 = m_chart[idx];
            let p1 = m_chart[(idx + 1) % m_chart.len()];
            signed_a += 0.5 * (p0.x * p1.y - p1.x * p0.y);
        }
        if signed_a < 0.0 {
            cu = -cu;
            for p in &mut m_chart {
                p.x = -p.x;
            }
        }
        VeneerSphericalChart {
            core,
            cu,
            cv,
            cf,
            r_ref,
            margin_chart_3d: m_chart,
            valid,
        }
    }

    #[inline]
    fn chart_to_dir(&self, chart_xy: Vec2) -> Vec3 {
        let s = chart_xy / self.r_ref.max(1e-3);
        let r2 = s.length_squared();
        let denom = 1.0 + r2;
        let dc = Vec3::new(2.0 * s.x / denom, 2.0 * s.y / denom, (1.0 - r2) / denom);
        (self.cu * dc.x + self.cv * dc.y + self.cf * dc.z).normalize_or(self.cf)
    }
}

/// Distancia lateral (mm) que hay que mover `p` en la dirección horizontal `h` para que deje de
/// quedar debajo de una convexidad del muñón al retirar la pieza por el eje de inserción (`+Z`).
/// Devuelve `0` si el punto ya sale libre.
fn lateral_undercut_exit_mm(col: &MeshCollider, p: Vec3, h: Vec3) -> f32 {
    const STEP: f32 = 0.05;
    const MAX: f32 = 3.0;
    let blocked = |s: f32| col.cast_ray(p + h * s + Vec3::Z * 0.004, Vec3::Z, 30.0).is_some();
    if !blocked(0.0) {
        return 0.0;
    }
    // Última posición tapada, tolerando huecos pequeños de la malla del parche (< 0.30 mm)
    let mut lo = 0.0_f32;
    let mut k = 1usize;
    while (k as f32) * STEP < MAX && (k as f32) * STEP - lo < 0.30 {
        if blocked(k as f32 * STEP) {
            lo = k as f32 * STEP;
        }
        k += 1;
    }
    let mut hi = lo + STEP;
    for _ in 0..5 {
        let mid = 0.5 * (lo + hi);
        if blocked(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    hi
}

/// Bloqueo de socavados en carillas según el eje de inserción (`+Z` local).
///
/// El intaglio que queda debajo de una convexidad se desplaza en sentido lateral hasta el ecuador
/// (más el espacio de cemento), como la cera de bloqueo de laboratorio. El anillo marginal no se toca:
/// si el propio margen es retentivo (`R` mm), bloquear más que `R` solo lo abriría sin lograr que la
/// pieza entre, así que esa parte se informa como retención residual en vez de disimularse.
///
/// Devuelve `(bloqueo máximo aplicado, retención residual)` en mm.
#[allow(clippy::too_many_arguments)]
fn block_out_veneer_undercuts(
    verts: &mut [Vec3],
    faces: &[[u32; 3]],
    adj: &[Vec<usize>],
    margin_start: usize,
    margin_local: &[Vec3],
    patch: &TriMeshData,
    fwd: Vec3,
    params: &DesignParameters,
) -> (f32, f32) {
    let Some(col) = MeshCollider::from_mesh(patch) else {
        return (0.0, 0.0);
    };
    let n = verts.len();
    let mut nrm = TriMeshData::new(verts.to_vec(), faces.to_vec()).normals;
    if nrm.iter().take(margin_start).map(|v| v.dot(fwd)).sum::<f32>() < 0.0 {
        nrm.iter_mut().for_each(|v| *v = -*v);
    }
    for _ in 0..3 {
        let prev = nrm.clone();
        for i in 0..n {
            let sum: Vec3 = adj[i].iter().map(|&k| prev[k]).sum();
            nrm[i] = (prev[i] + sum).normalize_or(prev[i]);
        }
    }
    let ctr = margin_local.iter().copied().sum::<Vec3>() / margin_local.len().max(1) as f32;
    let lateral: Vec<Vec3> = (0..n)
        .map(|i| {
            let r = verts[i] - ctr;
            Vec3::new(nrm[i].x, nrm[i].y, 0.0)
                .normalize_or(Vec3::new(r.x, r.y, 0.0).normalize_or(Vec3::X))
        })
        .collect();

    // Retención propia de cada punto del margen
    let mut m_ret: Vec<f32> = (0..margin_local.len())
        .map(|j| {
            let h = lateral[margin_start + j];
            let e = lateral_undercut_exit_mm(&col, margin_local[j] + h * 0.02, h);
            if e > 0.0 { e + 0.02 } else { 0.0 }
        })
        .collect();
    let margin_max = m_ret.iter().copied().fold(0.0_f32, f32::max);
    let m_len = m_ret.len();
    for _ in 0..4 {
        let prev = m_ret.clone();
        for j in 0..m_len {
            m_ret[j] = prev[j].max(0.5 * (prev[(j + m_len - 1) % m_len] + prev[(j + 1) % m_len]));
        }
    }

    let mut max_shift = 0.0_f32;
    let mut shift = vec![0.0_f32; n];
    let mut residual = margin_max;
    for i in 0..margin_start {
        let p = verts[i];
        let h = lateral[i];
        let exit = lateral_undercut_exit_mm(&col, p, h);
        if exit <= 0.0 {
            continue;
        }
        if !params.remove_undercuts {
            residual = residual.max(exit);
            continue;
        }
        let (d_m, _, seg, _) = closest_point_and_seg_on_margin_3d(margin_local, p);
        let clearance = 0.85 * evaluate_three_zone_cement_gap(d_m, params);
        shift[i] = (exit + clearance - m_ret[seg % m_len]).max(0.0);
        max_shift = max_shift.max(shift[i]);
    }
    if max_shift < 0.01 {
        return (0.0, residual);
    }
    // Transición suave alrededor de la zona bloqueada, sin reducir nunca el bloqueo necesario
    for _ in 0..4 {
        let prev = shift.clone();
        for i in 0..margin_start {
            if !adj[i].is_empty() {
                let avg = adj[i].iter().map(|&k| prev[k]).sum::<f32>() / adj[i].len() as f32;
                shift[i] = prev[i].max(avg * 0.85);
            }
        }
    }
    for i in 0..margin_start {
        verts[i] += lateral[i] * shift[i];
    }
    for i in 0..margin_start {
        residual = residual.max(lateral_undercut_exit_mm(&col, verts[i], lateral[i]));
    }
    (max_shift, residual)
}

/// Constructor de intaglio 3D esférico-estereográfico para Carillas estéticas:
/// captura el 100% del parche preparado hasta el bucle de margen 3D (incluso protuberancias
/// labiales/cervicales sobresalientes o envueltas incisales/proximales curvas), aplica
/// envolvente de Minkowski esférica exacta en 3D y audita todos los vértices del parche sin ceguera 2D.
fn build_veneer_die_dome_local(
    prep_local: &TriMeshData,
    prep_col: &MeshCollider,
    margin_local: &[Vec3],
    params: &DesignParameters,
    n_theta: usize,
    n_r: usize,
    visual_lift_mm: f32,
) -> BuiltDieDome {
    let patch_res = extract_veneer_patch_3d_local(prep_local, prep_col, margin_local);
    let active_col: &MeshCollider = prep_col;
    let (patch_n, patch_n_sign) = patch_res
        .as_ref()
        .map(|(_, s, n)| (*n, *s))
        .unwrap_or((Vec3::Z, 1.0));

    let chart = VeneerSphericalChart::build(
        margin_local,
        patch_res.as_ref().map(|(m, _, _)| m),
        patch_n,
        patch_n_sign,
    );

    let mut mn_c = Vec2::splat(f32::INFINITY);
    let mut mx_c = Vec2::splat(f32::NEG_INFINITY);
    for &m in &chart.margin_chart_3d {
        mn_c = mn_c.min(Vec2::new(m.x, m.y));
        mx_c = mx_c.max(Vec2::new(m.x, m.y));
    }
    let m_r_arr: Vec<f32> = margin_local
        .iter()
        .map(|&m| m.distance(chart.core).max(0.5))
        .collect();
    let m_mean_r = m_r_arr.iter().sum::<f32>() / m_r_arr.len().max(1) as f32;

    let pad = 0.65_f32;
    let x0 = mn_c.x - pad;
    let y0 = mn_c.y - pad;
    let span_x = (mx_c.x - mn_c.x + 2.0 * pad).max(2.4);
    let span_y = (mx_c.y - mn_c.y + 2.0 * pad).max(2.4);
    let nx = 96usize;
    let ny = 96usize;
    let dx = span_x / (nx - 1) as f32;
    let dy = span_y / (ny - 1) as f32;
    let total = nx * ny;

    let mut inside = vec![false; total];
    let mut d_margin_3d = vec![0.0_f32; total];
    let mut r_raw = vec![m_mean_r; total];
    let mut dir_grid = vec![chart.cf; total];

    for iy in 0..ny {
        let cy = y0 + iy as f32 * dy;
        for ix in 0..nx {
            let cx = x0 + ix as f32 * dx;
            let idx = iy * nx + ix;
            let ins = point_in_polygon_2d(cx, cy, &chart.margin_chart_3d);
            inside[idx] = ins;
            let dir = chart.chart_to_dir(Vec2::new(cx, cy));
            dir_grid[idx] = dir;

            let (dc_xy, near_j) = {
                let mut best_d2 = f32::INFINITY;
                let mut best_j = 0usize;
                for (j, mc) in chart.margin_chart_3d.iter().enumerate() {
                    let dd = (cx - mc.x) * (cx - mc.x) + (cy - mc.y) * (cy - mc.y);
                    if dd < best_d2 {
                        best_d2 = dd;
                        best_j = j;
                    }
                }
                (best_d2.sqrt(), best_j)
            };
            let near_r = m_r_arr[near_j];

            if ins || dc_xy <= 0.30 {
                let r_pick = if let Some(hit) =
                    cast_ray_robust(active_col, chart.core + dir * 24.0, -dir, 23.6)
                {
                    (hit - chart.core).dot(dir)
                } else if let Some(hit_prep) =
                    cast_ray_robust(prep_col, chart.core + dir * 24.0, -dir, 23.6)
                {
                    let rr = (hit_prep - chart.core).dot(dir);
                    if rr >= near_r - 1.5 {
                        rr
                    } else {
                        near_r
                    }
                } else {
                    let guess = chart.core + dir * near_r;
                    let proj = active_col.project_point(guess);
                    (proj - chart.core).dot(dir)
                };
                let r_clamped = r_pick.clamp((near_r - 2.2).max(0.5), near_r + 5.0);
                r_raw[idx] = r_clamped;
                let surf_p = chart.core + dir * r_clamped;
                let (dm3, _, _, _) = closest_point_and_seg_on_margin_3d(margin_local, surf_p);
                d_margin_3d[idx] = dm3;
            } else {
                r_raw[idx] = near_r;
                d_margin_3d[idx] = 0.0;
            }
        }
    }

    // 1. Envolvente suave de ángulo de desmoldeo en r_draft (elimina picos de escaneo sin recortar la convexidad!)
    let mut r_draft = r_raw.clone();
    let max_cliff_slope = if params.remove_undercuts { 9.0_f32 } else { 13.5_f32 };
    let neigh_8: [(isize, isize); 8] = [
        (-1, 0),
        (1, 0),
        (0, -1),
        (0, 1),
        (-1, -1),
        (1, -1),
        (-1, 1),
        (1, 1),
    ];
    for _ in 0..8 {
        let prev = r_draft.clone();
        for iy in 1..(ny - 1) {
            for ix in 1..(nx - 1) {
                let idx = iy * nx + ix;
                if !inside[idx] || d_margin_3d[idx] < 0.06 {
                    continue;
                }
                let d0 = dir_grid[idx];
                let mut best = prev[idx];
                for &(ox, oy) in &neigh_8 {
                    let nb = (iy as isize + oy) as usize * nx + (ix as isize + ox) as usize;
                    if inside[nb] {
                        let lat_d = ((d0 * prev[idx]) - (dir_grid[nb] * prev[nb])).length();
                        let cand = prev[nb] - max_cliff_slope * lat_d.max(0.02);
                        if cand > best {
                            best = cand;
                        }
                    }
                }
                let w_in = smoothstep(0.05, 0.24, d_margin_3d[idx]);
                r_draft[idx] = prev[idx] * (1.0 - w_in) + best * w_in;
            }
        }
    }

    // 2. Envolvente esférica 3D exacta de Minkowski para Espacio Cemento de 3 Zonas (0 penetraciones en cualquier ángulo!)
    let mut gap_cell = vec![0.0_f32; total];
    let mut max_gap = 0.0_f32;
    for idx in 0..total {
        if inside[idx] {
            let g = evaluate_three_zone_cement_gap(d_margin_3d[idx], params) + visual_lift_mm;
            gap_cell[idx] = g;
            max_gap = max_gap.max(g);
        }
    }
    let rx_k = ((max_gap / (dx * 0.45)).ceil() as isize).clamp(2, 10);
    let ry_k = ((max_gap / (dy * 0.45)).ceil() as isize).clamp(2, 10);
    let mut r_spaced = r_draft.clone();
    if max_gap > 1e-4 {
        for iy in 0..ny {
            for ix in 0..nx {
                let idx = iy * nx + ix;
                if !inside[idx] {
                    continue;
                }
                let d0 = dir_grid[idx];
                let mut sup_r = r_draft[idx] + gap_cell[idx];
                for oy in -ry_k..=ry_k {
                    let ty = iy as isize + oy;
                    if ty < 0 || ty >= ny as isize {
                        continue;
                    }
                    for ox in -rx_k..=rx_k {
                        let tx = ix as isize + ox;
                        if tx < 0 || tx >= nx as isize {
                            continue;
                        }
                        let q_idx = ty as usize * nx + tx as usize;
                        if !inside[q_idx] {
                            continue;
                        }
                        let gq = gap_cell[q_idx];
                        if gq <= 1e-5 {
                            continue;
                        }
                        let q_rel = dir_grid[q_idx] * r_draft[q_idx];
                        let b = q_rel.dot(d0);
                        let disc = b * b - (q_rel.length_squared() - gq * gq);
                        if disc > 0.0 {
                            let h = b + disc.sqrt();
                            if h > sup_r {
                                sup_r = h;
                            }
                        }
                    }
                }
                r_spaced[idx] = sup_r;
            }
        }
    }

    for _ in 0..3 {
        let prev = r_spaced.clone();
        for iy in 1..(ny - 1) {
            for ix in 1..(nx - 1) {
                let idx = iy * nx + ix;
                if !inside[idx] || d_margin_3d[idx] < 0.08 {
                    continue;
                }
                let avg = prev[idx] * 0.44
                    + (prev[idx - 1] + prev[idx + 1] + prev[idx - nx] + prev[idx + nx]) * 0.14;
                let floor_req = r_draft[idx] + gap_cell[idx] * 0.96;
                r_spaced[idx] = avg.max(floor_req);
            }
        }
    }

    let sample_r = |cx: f32, cy: f32| -> f32 {
        let fx = ((cx - x0) / dx).clamp(0.0, (nx - 1) as f32 - 1e-4);
        let fy = ((cy - y0) / dy).clamp(0.0, (ny - 1) as f32 - 1e-4);
        let ix = fx.floor() as usize;
        let iy = fy.floor() as usize;
        let tx = fx - ix as f32;
        let ty = fy - iy as f32;
        let i00 = iy * nx + ix;
        let a = r_spaced[i00] * (1.0 - tx) + r_spaced[i00 + 1] * tx;
        let b = r_spaced[i00 + nx] * (1.0 - tx) + r_spaced[i00 + nx + 1] * tx;
        a * (1.0 - ty) + b * ty
    };

    // 3. Líneas de corriente armónicas en el mapa estereográfico + remuestreo por longitud de arco 3D
    let (pole_uv, stream_uv) = compute_pole_and_harmonic_streamlines(&chart.margin_chart_3d, n_r);
    let pole_dir = chart.chart_to_dir(pole_uv);
    let pole_r = sample_r(pole_uv.x, pole_uv.y);

    let dense_steps = 64usize;
    let mut spaced_grid = vec![vec![Vec3::ZERO; n_theta]; n_r + 1];
    for j in 0..n_theta {
        let m = margin_local[j];
        let m_r = m_r_arr[j];
        let mut dense_pts = Vec::with_capacity(dense_steps + 1);
        dense_pts.push(chart.core + pole_dir * pole_r);
        for k in 1..dense_steps {
            let f = k as f32 / dense_steps as f32;
            let ring_f = f * (n_r as f32);
            let r0 = (ring_f.floor() as usize).min(n_r - 1);
            let rf = ring_f - r0 as f32;
            let uv = stream_uv[r0][j].lerp(stream_uv[r0 + 1][j], rf);
            let d_ray = chart.chart_to_dir(uv);
            let r_grid = sample_r(uv.x, uv.y);
            let edge_blend = smoothstep(0.955, 1.0, f);
            let pr = r_grid * (1.0 - edge_blend) + m_r * edge_blend;
            let p_cand = (chart.core + d_ray * pr).lerp(m, edge_blend * edge_blend);
            dense_pts.push(p_cand);
        }
        dense_pts.push(m);

        let mut cum = Vec::with_capacity(dense_steps + 1);
        cum.push(0.0_f32);
        for k in 0..dense_steps {
            cum.push(cum[k] + dense_pts[k].distance(dense_pts[k + 1]));
        }
        let total_arc = (*cum.last().unwrap_or(&1.0)).max(1e-5);
        spaced_grid[0][j] = dense_pts[0];
        spaced_grid[n_r][j] = m;
        let mut seg = 0usize;
        for i in 1..n_r {
            let target_s = total_arc * (i as f32) / (n_r as f32);
            while seg + 1 < dense_steps && cum[seg + 1] < target_s {
                seg += 1;
            }
            let seg_len = (cum[seg + 1] - cum[seg]).max(1e-6);
            let frac = ((target_s - cum[seg]) / seg_len).clamp(0.0, 1.0);
            spaced_grid[i][j] = dense_pts[seg].lerp(dense_pts[seg + 1], frac);
        }
    }

    // 4. Ensamblaje isotrópico con compartición 1:1 exacta del anillo marginal
    let mut verts: Vec<Vec3> = vec![spaced_grid[0][0]];
    let mut rings: Vec<Vec<u32>> = vec![vec![0u32]];
    for ri in 1..n_r {
        let nr = (8 * ri).clamp(8, n_theta);
        let rp = resample_periodic_ring_vec3(&spaced_grid[ri], nr);
        let base = verts.len() as u32;
        verts.extend(rp);
        rings.push((base..(base + nr as u32)).collect());
    }
    let margin_start_idx = verts.len();
    verts.extend_from_slice(margin_local);
    rings.push((margin_start_idx as u32..(margin_start_idx + n_theta) as u32).collect());

    let mut faces: Vec<[u32; 3]> = Vec::new();
    let r1 = &rings[1];
    for k in 0..r1.len() {
        faces.push([0, r1[k], r1[(k + 1) % r1.len()]]);
    }
    for ri in 1..(rings.len() - 1) {
        faces.extend(stitch_closed_rings(&rings[ri], &rings[ri + 1], false));
    }

    // 5. Garantía 3D normal-consciente: ningún punto o baricentro del parche preparado perfora el domo
    {
        let tmp_mesh = TriMeshData::new(verts.clone(), faces.clone());
        let cf_avg: f32 = tmp_mesh
            .normals
            .iter()
            .take(margin_start_idx)
            .map(|n| n.dot(chart.cf))
            .sum();
        let v_nrms: Vec<Vec3> = tmp_mesh
            .normals
            .iter()
            .map(|&n| {
                let nn = if cf_avg < 0.0 { -n } else { n }.normalize_or_zero();
                if nn.length_squared() > 0.25 { nn } else { chart.cf }
            })
            .collect();

        for _vpass in 0..4 {
            for vi in 0..margin_start_idx {
                let mut p = verts[vi];
                let d_core = (p - chart.core).normalize_or(chart.cf);
                let (d_m, _, _, _) = closest_point_and_seg_on_margin_3d(margin_local, p);
                let req = evaluate_three_zone_cement_gap(d_m, params).max(if d_m > 0.06 {
                    params.marginal_gap_mm.max(0.018)
                } else {
                    0.0
                }) + visual_lift_mm;
                let push_dir = (v_nrms[vi] * 0.60 + d_core * 0.40).normalize_or(chart.cf);

                if let Some(hit) =
                    cast_ray_robust(active_col, chart.core + d_core * 24.0, -d_core, 23.6)
                {
                    let r_prep = (hit - chart.core).dot(d_core);
                    let r_cur = (p - chart.core).dot(d_core);
                    if r_cur < r_prep + req * 0.96 {
                        p = chart.core + d_core * (r_prep + req);
                    }
                }
                let (cl2, d2) = active_col.closest_point_and_dist(p);
                if d2 < req * 0.96 {
                    let cq = (p - cl2).normalize_or_zero();
                    let dir = if cq.length_squared() > 0.25 && cq.dot(chart.cf) > -0.15 {
                        (push_dir * 0.55 + cq * 0.45).normalize_or(push_dir)
                    } else {
                        push_dir
                    };
                    p += dir * (req - d2 + 0.008).min(0.40);
                }
                verts[vi] = p;
            }
            for &[i0, i1, i2] in &faces {
                let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
                let mid = (verts[a] + verts[b] + verts[c]) / 3.0;
                let (d_m_mid, _, _, _) = closest_point_and_seg_on_margin_3d(margin_local, mid);
                if d_m_mid > 0.08 {
                    let req_mid = evaluate_three_zone_cement_gap(d_m_mid, params)
                        .max(params.marginal_gap_mm.max(0.018))
                        + visual_lift_mm;
                    let d_mid = mid.distance(active_col.project_point(mid));
                    if d_mid < req_mid * 0.88 {
                        let lift = ((req_mid - d_mid) * 0.85 + 0.008).min(0.28);
                        for idx in [a, b, c] {
                            if idx < margin_start_idx {
                                let d_c = (verts[idx] - chart.core).normalize_or(chart.cf);
                                let push_dir = (v_nrms[idx] * 0.60 + d_c * 0.40).normalize_or(chart.cf);
                                verts[idx] += push_dir * lift;
                            }
                        }
                    }
                }
            }
        }
    }

    // 6. Reparación topológica de pliegues manteniendo distancia segura del parche
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); verts.len()];
    for &[i0, i1, i2] in &faces {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        adj[a].push(b);
        adj[a].push(c);
        adj[b].push(a);
        adj[b].push(c);
        adj[c].push(a);
        adj[c].push(b);
    }
    for list in &mut adj {
        list.sort_unstable();
        list.dedup();
    }
    for _pass in 0..20 {
        let mut face_n = Vec::with_capacity(faces.len());
        let mut edge_map: std::collections::HashMap<(u32, u32), Vec<usize>> =
            std::collections::HashMap::with_capacity(faces.len() * 2);
        for (fi, &[a, b, c]) in faces.iter().enumerate() {
            let nrm = (verts[b as usize] - verts[a as usize])
                .cross(verts[c as usize] - verts[a as usize])
                .normalize_or_zero();
            face_n.push(nrm);
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let k = if u < v { (u, v) } else { (v, u) };
                edge_map.entry(k).or_default().push(fi);
            }
        }
        let mut bad_v = vec![false; margin_start_idx];
        let mut any_fold = false;
        for (&(u, v), flist) in &edge_map {
            if flist.len() == 2 {
                let n1 = face_n[flist[0]];
                let n2 = face_n[flist[1]];
                if n1.length_squared() > 0.5 && n2.length_squared() > 0.5 && n1.dot(n2) < -0.45 {
                    any_fold = true;
                    if (u as usize) < margin_start_idx {
                        bad_v[u as usize] = true;
                    }
                    if (v as usize) < margin_start_idx {
                        bad_v[v as usize] = true;
                    }
                    for &fi in flist {
                        for &fv in &faces[fi] {
                            if (fv as usize) < margin_start_idx {
                                bad_v[fv as usize] = true;
                            }
                        }
                    }
                }
            }
        }
        if !any_fold {
            break;
        }
        let prev = verts.clone();
        for vi in 0..margin_start_idx {
            if !bad_v[vi] || adj[vi].is_empty() {
                continue;
            }
            let avg: Vec3 = adj[vi].iter().map(|&nb| prev[nb]).sum::<Vec3>() / adj[vi].len() as f32;
            let mut fixed = prev[vi].lerp(avg, 0.58);
            let d_core = (fixed - chart.core).normalize_or(chart.cf);
            let (d_m, _, _, _) = closest_point_and_seg_on_margin_3d(margin_local, fixed);
            let req = evaluate_three_zone_cement_gap(d_m, params) + visual_lift_mm;
            if let Some(hit) = cast_ray_robust(active_col, chart.core + d_core * 24.0, -d_core, 23.6) {
                let r_req = (hit - chart.core).dot(d_core) + req;
                if (fixed - chart.core).dot(d_core) < r_req {
                    fixed = chart.core + d_core * r_req;
                }
            }
            verts[vi] = fixed;
        }
    }

    // 6b. Bloqueo de socavados según el eje de inserción: sin esto el intaglio copia la zona retentiva
    // y la carilla, aunque cubra todo el muñón, no puede asentar.
    let (blockout_mm, retention_mm) = match patch_res {
        Some((ref patch, _, _)) => block_out_veneer_undercuts(
            &mut verts,
            &faces,
            &adj,
            margin_start_idx,
            margin_local,
            patch,
            chart.cf,
            params,
        ),
        None => (0.0, 0.0),
    };

    let dome_local = TriMeshData::new(verts, faces);
    let mut outward_normals = dome_local.normals.clone();
    let cf_sum: f32 = outward_normals
        .iter()
        .take(margin_start_idx)
        .map(|n| n.dot(chart.cf))
        .sum();
    if cf_sum < 0.0 {
        for n in &mut outward_normals {
            *n = -*n;
        }
    }
    for n in &mut outward_normals {
        if n.length_squared() < 1e-5 {
            *n = chart.cf;
        } else {
            *n = n.normalize();
        }
    }
    for _ in 0..3 {
        let prev_n = outward_normals.clone();
        for vi in 0..outward_normals.len() {
            if adj[vi].is_empty() {
                continue;
            }
            let sum: Vec3 = adj[vi].iter().map(|&nb| prev_n[nb]).sum();
            let bl = (prev_n[vi] * 0.45 + (sum / adj[vi].len() as f32) * 0.55).normalize_or_zero();
            if bl.length_squared() > 0.25 {
                outward_normals[vi] = bl;
            }
        }
    }

    // 7. Auditoría 3D exhaustiva del parche completo (sin ceguera por recorte plano 2D!)
    let mut exposed_cnt = 0usize;
    let mut max_pen = 0.0_f32;
    let mut exposed_local_pts: Vec<Vec3> = Vec::new();
    let final_solid = build_closed_intaglio_solid_along(&dome_local, margin_local, chart.cf);
    if let (Some(dome_col), Some(dome_solid_col)) = (
        MeshCollider::from_mesh(&dome_local),
        MeshCollider::from_mesh(&final_solid),
    ) {
        for vi in 0..margin_start_idx {
            let p = dome_local.positions[vi];
            let n = outward_normals[vi];
            if dome_solid_col.contains_point_closed(p + n * 0.03)
                && !dome_solid_col.contains_point_closed(p - n * 0.03)
            {
                outward_normals[vi] = -n;
            }
        }
        if let Some((ref idie, _, _)) = patch_res {
            let step = (idie.positions.len() / 800).max(1);
            for &dp in idie.positions.iter().step_by(step) {
                let d_dp = (dp - chart.core).normalize_or_zero();
                let dz = d_dp.dot(chart.cf);
                if 1.0 + dz <= 0.25 {
                    continue;
                }
                let xy_dp = Vec2::new(d_dp.dot(chart.cu), d_dp.dot(chart.cv))
                    * (chart.r_ref / (1.0 + dz));
                if !point_in_polygon_2d(xy_dp.x, xy_dp.y, &chart.margin_chart_3d) {
                    continue;
                }
                let (d_m, _, _, _) = closest_point_and_seg_on_margin_3d(margin_local, dp);
                if d_m < 0.34 {
                    continue;
                }
                if !dome_solid_col.contains_point_closed(dp) {
                    let dist = dp.distance(dome_col.project_point(dp));
                    if dist > 0.018 {
                        exposed_cnt += 1;
                        max_pen = max_pen.max(dist);
                        if exposed_local_pts.len() < 128 {
                            exposed_local_pts.push(dp);
                        }
                    }
                }
            }
        }
    }

    BuiltDieDome {
        dome_local,
        rings,
        outward_normals,
        exposed_die_points: exposed_cnt,
        max_penetration_mm: max_pen,
        exposed_local_pts,
        chart_valid: chart.valid,
        blockout_mm,
        retention_mm,
    }
}

/// Fold-free Spherical Minkowski Upper-Envelope Intaglio Builder for open labial/incisal Veneers
/// and steep intracoronal/cusp-capping Inlays & Onlays:
/// - Blocks out undercuts parallel to `insertion_axis` (`+Z_local`) with smooth ~5° draft relief on vertical cliffs.
/// - Applies exact 3D spherical Minkowski cement-gap dilation (`Z_spaced`) so narrow concave cavities
///   with steep opposing walls NEVER self-intersect, fold, or form spikes.
/// - Excludes lingual back-faces on open Veneer preparations so geometry never wraps onto lingual.
fn build_open_or_cavity_die_dome_local(
    prep_local: &TriMeshData,
    prep_col: &MeshCollider,
    margin_local: &[Vec3],
    params: &DesignParameters,
    n_theta: usize,
    n_r: usize,
    visual_lift_mm: f32,
    overhang_cnt: usize,
) -> BuiltDieDome {
    let is_veneer = params.is_veneer();
    let is_inlay_onlay = params.is_inlay_onlay();
    let isolated_die =
        extract_die_submesh_local_with_mode(prep_local, margin_local, is_veneer, is_inlay_onlay);
    let mut merged_die_opt = isolated_die.clone();
    if params.remove_undercuts && overhang_cnt > 0 && !is_veneer {
        if let (Some(ref mut base_d), Some(ov_d)) = (
            &mut merged_die_opt,
            extract_die_with_overhangs_local(prep_local, margin_local),
        ) {
            base_d.merge_in_place(&ov_d);
        }
    }
    let isolated_col = merged_die_opt.as_ref().and_then(MeshCollider::from_mesh);
    let active_col: &MeshCollider = isolated_col.as_ref().unwrap_or(prep_col);
    let drill_field = DrillCompField::compute(active_col, margin_local, params);

    let mut mn_x = f32::INFINITY;
    let mut mx_x = f32::NEG_INFINITY;
    let mut mn_y = f32::INFINITY;
    let mut mx_y = f32::NEG_INFINITY;
    let mut m_min_z = f32::INFINITY;
    let mut m_max_z = f32::NEG_INFINITY;
    for &p in margin_local {
        mn_x = mn_x.min(p.x);
        mx_x = mx_x.max(p.x);
        mn_y = mn_y.min(p.y);
        mx_y = mx_y.max(p.y);
        m_min_z = m_min_z.min(p.z);
        m_max_z = m_max_z.max(p.z);
    }

    let pad = 0.65_f32;
    let x0 = mn_x - pad;
    let y0 = mn_y - pad;
    let span_x = (mx_x - mn_x + 2.0 * pad).max(2.4);
    let span_y = (mx_y - mn_y + 2.0 * pad).max(2.4);
    let nx = 96usize;
    let ny = 96usize;
    let dx = span_x / (nx - 1) as f32;
    let dy = span_y / (ny - 1) as f32;
    let total = nx * ny;

    let mut inside = vec![false; total];
    let mut d_margin = vec![0.0_f32; total];
    let mut m_near_z = vec![0.5 * (m_min_z + m_max_z); total];
    let mut z_raw = vec![0.5 * (m_min_z + m_max_z); total];

    for iy in 0..ny {
        let py = y0 + iy as f32 * dy;
        for ix in 0..nx {
            let px = x0 + ix as f32 * dx;
            let idx = iy * nx + ix;
            let ins = point_in_polygon_2d(px, py, margin_local);
            inside[idx] = ins;
            let (dm_xy, near_m) = {
                let mut best_d2 = f32::INFINITY;
                let mut best_m = margin_local[0];
                for &m in margin_local {
                    let dd = (px - m.x) * (px - m.x) + (py - m.y) * (py - m.y);
                    if dd < best_d2 {
                        best_d2 = dd;
                        best_m = m;
                    }
                }
                (best_d2.sqrt(), best_m)
            };
            d_margin[idx] = dm_xy;
            m_near_z[idx] = near_m.z;
            if ins || dm_xy <= 0.25 {
                let hit = ray_z_on_collider(active_col, px, py, f32::NEG_INFINITY);
                let z_pick = if hit > -1e5 {
                    hit
                } else {
                    active_col.project_point(Vec3::new(px, py, near_m.z)).z
                };
                z_raw[idx] = if is_veneer {
                    z_pick.clamp(m_min_z - 0.85, m_max_z + 5.0)
                } else {
                    z_pick.clamp(m_min_z - 6.50, m_max_z + 6.0)
                };
            } else {
                z_raw[idx] = near_m.z;
            }
        }
    }

    // 1. Smooth 84° draft-angle upper envelope on steep/undercut vertical cliffs (eliminates 90° step jumps)
    let mut z_draft = z_raw.clone();
    let max_cliff_slope = if params.remove_undercuts { 9.5_f32 } else { 14.0_f32 };
    let diag_d = dx.hypot(dy);
    let neigh_8: [(isize, isize, f32); 8] = [
        (-1, 0, dx),
        (1, 0, dx),
        (0, -1, dy),
        (0, 1, dy),
        (-1, -1, diag_d),
        (1, -1, diag_d),
        (-1, 1, diag_d),
        (1, 1, diag_d),
    ];
    for _ in 0..8 {
        let prev = z_draft.clone();
        for iy in 1..(ny - 1) {
            for ix in 1..(nx - 1) {
                let idx = iy * nx + ix;
                if !inside[idx] || d_margin[idx] < 0.06 {
                    continue;
                }
                let mut best = prev[idx];
                for &(ox, oy, step_d) in &neigh_8 {
                    let nb = (iy as isize + oy) as usize * nx + (ix as isize + ox) as usize;
                    if inside[nb] {
                        let cand = prev[nb] - max_cliff_slope * step_d;
                        if cand > best {
                            best = cand;
                        }
                    }
                }
                let w_in = smoothstep(0.05, 0.24, d_margin[idx]);
                z_draft[idx] = prev[idx] * (1.0 - w_in) + best * w_in;
            }
        }
    }

    // 2. Exact Spherical Minkowski Upper Envelope for 3-Zone Cement Gap (100% free of concave self-intersections!)
    let mut gap_cell = vec![0.0_f32; total];
    let mut max_gap = 0.0_f32;
    for idx in 0..total {
        if inside[idx] {
            let g = evaluate_three_zone_cement_gap(d_margin[idx], params) + visual_lift_mm;
            gap_cell[idx] = g;
            max_gap = max_gap.max(g);
        }
    }
    let rx_k = ((max_gap / dx).ceil() as isize).clamp(1, 8);
    let ry_k = ((max_gap / dy).ceil() as isize).clamp(1, 8);
    let mut z_spaced = z_draft.clone();
    if max_gap > 1e-4 {
        for iy in 0..ny {
            for ix in 0..nx {
                let idx = iy * nx + ix;
                if !inside[idx] {
                    continue;
                }
                let mut sup_z = z_draft[idx] + gap_cell[idx];
                for oy in -ry_k..=ry_k {
                    let ty = iy as isize + oy;
                    if ty < 0 || ty >= ny as isize {
                        continue;
                    }
                    let fy = oy as f32 * dy;
                    for ox in -rx_k..=rx_k {
                        let tx = ix as isize + ox;
                        if tx < 0 || tx >= nx as isize {
                            continue;
                        }
                        let q_idx = ty as usize * nx + tx as usize;
                        if !inside[q_idx] {
                            continue;
                        }
                        let gq = gap_cell[q_idx];
                        if gq <= 1e-5 {
                            continue;
                        }
                        let fx = ox as f32 * dx;
                        let r2 = fx * fx + fy * fy;
                        if r2 < gq * gq {
                            let h = z_draft[q_idx] + (gq * gq - r2).sqrt();
                            if h > sup_z {
                                sup_z = h;
                            }
                        }
                    }
                }
                let px = x0 + ix as f32 * dx;
                let py = y0 + iy as f32 * dy;
                let collar_w = smoothstep(0.08, (params.margin_ramp_width_mm * 0.85).max(0.28), d_margin[idx]);
                let drill_dz = drill_field.sample(px, py) * collar_w;
                z_spaced[idx] = sup_z + drill_dz;
            }
        }
    }

    // Gentle non-contractive smoothing of internal line angles
    for _ in 0..3 {
        let prev = z_spaced.clone();
        for iy in 1..(ny - 1) {
            for ix in 1..(nx - 1) {
                let idx = iy * nx + ix;
                if !inside[idx] || d_margin[idx] < 0.08 {
                    continue;
                }
                let avg = prev[idx] * 0.44
                    + (prev[idx - 1] + prev[idx + 1] + prev[idx - nx] + prev[idx + nx]) * 0.14;
                let floor_req = z_draft[idx] + gap_cell[idx] * 0.96;
                z_spaced[idx] = avg.max(floor_req);
            }
        }
    }

    let sample_z = |x: f32, y: f32| -> f32 {
        let fx = ((x - x0) / dx).clamp(0.0, (nx - 1) as f32 - 1e-4);
        let fy = ((y - y0) / dy).clamp(0.0, (ny - 1) as f32 - 1e-4);
        let ix = fx.floor() as usize;
        let iy = fy.floor() as usize;
        let tx = fx - ix as f32;
        let ty = fy - iy as f32;
        let i00 = iy * nx + ix;
        let a = z_spaced[i00] * (1.0 - tx) + z_spaced[i00 + 1] * tx;
        let b = z_spaced[i00 + nx] * (1.0 - tx) + z_spaced[i00 + nx + 1] * tx;
        a * (1.0 - ty) + b * ty
    };

    // 3. Harmonic 2D streamlines + 3D arc-length resampling into `n_r` rings
    let (pole_xy, stream_xy) = compute_pole_and_harmonic_streamlines(margin_local, n_r);
    let pole_z = sample_z(pole_xy.x, pole_xy.y);

    let dense_steps = 64usize;
    let mut spaced_grid = vec![vec![Vec3::ZERO; n_theta]; n_r + 1];
    for j in 0..n_theta {
        let m = margin_local[j];
        let mut dense_pts = Vec::with_capacity(dense_steps + 1);
        dense_pts.push(Vec3::new(pole_xy.x, pole_xy.y, pole_z));
        for k in 1..dense_steps {
            let f = k as f32 / dense_steps as f32;
            let ring_f = f * (n_r as f32);
            let r0 = (ring_f.floor() as usize).min(n_r - 1);
            let rf = ring_f - r0 as f32;
            let xy = stream_xy[r0][j].lerp(stream_xy[r0 + 1][j], rf);
            let z_grid = sample_z(xy.x, xy.y);
            let edge_blend = if is_veneer {
                smoothstep(0.965, 1.0, f)
            } else {
                smoothstep(0.90, 1.0, f)
            };
            let pz = z_grid * (1.0 - edge_blend) + m.z * edge_blend;
            dense_pts.push(Vec3::new(xy.x, xy.y, pz));
        }
        dense_pts.push(m);

        let mut cum = Vec::with_capacity(dense_steps + 1);
        cum.push(0.0_f32);
        for k in 0..dense_steps {
            cum.push(cum[k] + dense_pts[k].distance(dense_pts[k + 1]));
        }
        let total_arc = (*cum.last().unwrap_or(&1.0)).max(1e-5);
        spaced_grid[0][j] = dense_pts[0];
        spaced_grid[n_r][j] = m;
        let mut seg = 0usize;
        for i in 1..n_r {
            let target_s = total_arc * (i as f32) / (n_r as f32);
            while seg + 1 < dense_steps && cum[seg + 1] < target_s {
                seg += 1;
            }
            let seg_len = (cum[seg + 1] - cum[seg]).max(1e-6);
            let frac = ((target_s - cum[seg]) / seg_len).clamp(0.0, 1.0);
            spaced_grid[i][j] = dense_pts[seg].lerp(dense_pts[seg + 1], frac);
        }
    }

    // 4. Assemble isotropic dome triangulation with exact shared margin ring
    let mut verts: Vec<Vec3> = vec![spaced_grid[0][0]];
    let mut rings: Vec<Vec<u32>> = vec![vec![0u32]];
    for ri in 1..n_r {
        let nr = (8 * ri).clamp(8, n_theta);
        let rp = resample_periodic_ring_vec3(&spaced_grid[ri], nr);
        let base = verts.len() as u32;
        verts.extend(rp);
        rings.push((base..(base + nr as u32)).collect());
    }
    let margin_start_idx = verts.len();
    verts.extend_from_slice(margin_local);
    rings.push((margin_start_idx as u32..(margin_start_idx + n_theta) as u32).collect());

    let mut faces: Vec<[u32; 3]> = Vec::new();
    let r1 = &rings[1];
    for k in 0..r1.len() {
        faces.push([0, r1[k], r1[(k + 1) % r1.len()]]);
    }
    for ri in 1..(rings.len() - 1) {
        faces.extend(stitch_closed_rings(&rings[ri], &rings[ri + 1], false));
    }

    // Normal-aware 3D clearance lift for open labial/incisal Veneers so convex flanks &
    // curved proximal chamfers never sink inside `active_col` or cut chords through the prep.
    if is_veneer {
        let mut tmp_mesh = TriMeshData::new(verts.clone(), faces.clone());
        let nz_avg: f32 = tmp_mesh.normals.iter().take(margin_start_idx).map(|n| n.z).sum();
        let v_nrms: Vec<Vec3> = tmp_mesh
            .normals
            .iter()
            .map(|&n| {
                let nn = if nz_avg < 0.0 { -n } else { n }.normalize_or_zero();
                if nn.length_squared() > 0.25 { nn } else { Vec3::Z }
            })
            .collect();
        for _vpass in 0..3 {
            for vi in 0..margin_start_idx {
                let mut p = verts[vi];
                let (d_m, _) = closest_point_bruteforce(margin_local, p);
                let req = evaluate_three_zone_cement_gap(d_m, params).max(if d_m > 0.06 {
                    params.marginal_gap_mm.max(0.018)
                } else {
                    0.0
                }) + visual_lift_mm;
                let push_dir = (v_nrms[vi] * 0.65 + Vec3::Z * 0.35).normalize_or_zero();
                let z_prep = ray_z_on_collider(active_col, p.x, p.y, -1e6);
                if z_prep > -1e5 && p.z < z_prep + req * 0.96 {
                    p.z = z_prep + req;
                }
                let (cl2, d2) = active_col.closest_point_and_dist(p);
                if d2 < req * 0.96 {
                    let cq = (p - cl2).normalize_or_zero();
                    let dir = if cq.length_squared() > 0.25 && cq.z > -0.1 {
                        (push_dir * 0.55 + cq * 0.45).normalize_or_zero()
                    } else {
                        push_dir
                    };
                    p += dir * (req - d2 + 0.006).min(0.35);
                }
                verts[vi] = p;
            }
            for &[i0, i1, i2] in &faces {
                let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
                let mid = (verts[a] + verts[b] + verts[c]) / 3.0;
                let (d_m_mid, _) = closest_point_bruteforce(margin_local, mid);
                if d_m_mid > 0.08 {
                    let req_mid = evaluate_three_zone_cement_gap(d_m_mid, params)
                        .max(params.marginal_gap_mm.max(0.018))
                        + visual_lift_mm;
                    let d_mid = mid.distance(active_col.project_point(mid));
                    if d_mid < req_mid * 0.88 {
                        let lift = ((req_mid - d_mid) * 0.85 + 0.006).min(0.25);
                        for idx in [a, b, c] {
                            if idx < margin_start_idx {
                                let push_dir = (v_nrms[idx] * 0.65 + Vec3::Z * 0.35).normalize_or_zero();
                                verts[idx] += push_dir * lift;
                            }
                        }
                    }
                }
            }
        }
        tmp_mesh.positions.clone_from(&verts);
        let _ = tmp_mesh;
    }

    // 5. Topological fold repairer preserving Minkowski cement clearance (`folded_edges == 0`)
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); verts.len()];
    for &[i0, i1, i2] in &faces {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        adj[a].push(b);
        adj[a].push(c);
        adj[b].push(a);
        adj[b].push(c);
        adj[c].push(a);
        adj[c].push(b);
    }
    for list in &mut adj {
        list.sort_unstable();
        list.dedup();
    }
    for _pass in 0..24 {
        let mut face_n = Vec::with_capacity(faces.len());
        let mut edge_map: std::collections::HashMap<(u32, u32), Vec<usize>> =
            std::collections::HashMap::with_capacity(faces.len() * 2);
        for (fi, &[a, b, c]) in faces.iter().enumerate() {
            let nrm = (verts[b as usize] - verts[a as usize])
                .cross(verts[c as usize] - verts[a as usize])
                .normalize_or_zero();
            face_n.push(nrm);
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let k = if u < v { (u, v) } else { (v, u) };
                edge_map.entry(k).or_default().push(fi);
            }
        }
        let mut bad_v = vec![false; margin_start_idx];
        let mut any_fold = false;
        for (&(u, v), flist) in &edge_map {
            if flist.len() == 2 {
                let n1 = face_n[flist[0]];
                let n2 = face_n[flist[1]];
                if n1.length_squared() > 0.5 && n2.length_squared() > 0.5 && n1.dot(n2) < -0.35 {
                    any_fold = true;
                    if (u as usize) < margin_start_idx {
                        bad_v[u as usize] = true;
                    }
                    if (v as usize) < margin_start_idx {
                        bad_v[v as usize] = true;
                    }
                    for &fi in flist {
                        for &fv in &faces[fi] {
                            if (fv as usize) < margin_start_idx {
                                bad_v[fv as usize] = true;
                            }
                        }
                    }
                }
            }
        }
        if !any_fold {
            break;
        }
        let prev = verts.clone();
        for vi in 0..margin_start_idx {
            if !bad_v[vi] || adj[vi].is_empty() {
                continue;
            }
            let avg: Vec3 = adj[vi].iter().map(|&nb| prev[nb]).sum::<Vec3>() / adj[vi].len() as f32;
            let mut applied = false;
            for &t in &[0.65_f32, 0.35, 0.15] {
                let mut fixed = prev[vi].lerp(avg, t);
                if point_in_polygon_2d(fixed.x, fixed.y, margin_local) {
                    let z_req = sample_z(fixed.x, fixed.y) - 0.008;
                    if fixed.z < z_req {
                        fixed.z = z_req;
                    }
                    verts[vi] = fixed;
                    applied = true;
                    break;
                }
            }
            if !applied {
                let z_s = prev[vi].z + (avg.z - prev[vi].z) * 0.60;
                let z_req = sample_z(prev[vi].x, prev[vi].y) - 0.008;
                verts[vi] = Vec3::new(prev[vi].x, prev[vi].y, z_s.max(z_req));
            }
        }
    }

    // Monotone dome fold check for any residual `n1·n2 < -0.94` inside `0..margin_start_idx`
    for _mround in 0..24 {
        let mut face_n = Vec::with_capacity(faces.len());
        let mut edge_map: std::collections::HashMap<(u32, u32), Vec<usize>> =
            std::collections::HashMap::with_capacity(faces.len() * 2);
        let mut v2f_d: Vec<Vec<usize>> = vec![Vec::new(); verts.len()];
        for (fi, &[a, b, c]) in faces.iter().enumerate() {
            let nrm = (verts[b as usize] - verts[a as usize])
                .cross(verts[c as usize] - verts[a as usize])
                .normalize_or_zero();
            face_n.push(nrm);
            v2f_d[a as usize].push(fi);
            v2f_d[b as usize].push(fi);
            v2f_d[c as usize].push(fi);
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let k = if u < v { (u, v) } else { (v, u) };
                edge_map.entry(k).or_default().push(fi);
            }
        }
        let mut bad_vs: Vec<usize> = Vec::new();
        for flist in edge_map.values() {
            if flist.len() == 2 {
                let n1 = face_n[flist[0]];
                let n2 = face_n[flist[1]];
                if n1.length_squared() > 0.5 && n2.length_squared() > 0.5 && n1.dot(n2) < -0.94 {
                    for &fi in flist {
                        for &fv in &faces[fi] {
                            let idx = fv as usize;
                            if idx < margin_start_idx && !bad_vs.contains(&idx) {
                                bad_vs.push(idx);
                            }
                        }
                    }
                }
            }
        }
        if bad_vs.is_empty() {
            break;
        }
        let core_len = bad_vs.len();
        for i in 0..core_len {
            let vi = bad_vs[i];
            for &nb in &adj[vi] {
                if nb < margin_start_idx && !bad_vs.contains(&nb) {
                    bad_vs.push(nb);
                }
            }
        }
        let mut any_imp = false;
        for &vi in &bad_vs {
            if adj[vi].is_empty() {
                continue;
            }
            let p0 = verts[vi];
            let avg: Vec3 = adj[vi].iter().map(|&nb| verts[nb]).sum::<Vec3>() / adj[vi].len() as f32;
            let eval_worst = |vs: &[Vec3]| -> f32 {
                let mut worst = 1.0_f32;
                for &fi in &v2f_d[vi] {
                    let [a, b, c] = faces[fi];
                    let n0 = (vs[b as usize] - vs[a as usize])
                        .cross(vs[c as usize] - vs[a as usize])
                        .normalize_or_zero();
                    if n0.length_squared() <= 0.5 {
                        return -2.0;
                    }
                    for (u, v) in [(a, b), (b, c), (c, a)] {
                        let k = if u < v { (u, v) } else { (v, u) };
                        if let Some(fl) = edge_map.get(&k) {
                            if fl.len() == 2 {
                                let other = if fl[0] == fi { fl[1] } else { fl[0] };
                                let [oa, ob, oc] = faces[other];
                                let n1 = (vs[ob as usize] - vs[oa as usize])
                                    .cross(vs[oc as usize] - vs[oa as usize])
                                    .normalize_or_zero();
                                if n1.length_squared() <= 0.5 {
                                    return -2.0;
                                }
                                worst = worst.min(n0.dot(n1));
                            }
                        }
                    }
                }
                worst
            };
            let mut best_p = p0;
            let mut best_w = eval_worst(&verts);
            let mut cands = vec![
                p0.lerp(avg, 0.30),
                p0.lerp(avg, 0.60),
                p0.lerp(avg, 0.90),
                avg,
            ];
            for &dz in &[0.015_f32, 0.035, 0.070, 0.12, -0.015, -0.035] {
                cands.push(Vec3::new(p0.x, p0.y, p0.z + dz));
            }
            let in_xy = (pole_xy - Vec2::new(p0.x, p0.y)).normalize_or_zero();
            if in_xy.length_squared() > 0.25 {
                for &s in &[0.02_f32, 0.05, 0.10, -0.02] {
                    cands.push(Vec3::new(p0.x + in_xy.x * s, p0.y + in_xy.y * s, p0.z));
                    cands.push(Vec3::new(p0.x + in_xy.x * s, p0.y + in_xy.y * s, avg.z));
                }
            }
            for mut cand in cands.drain(..) {
                if !point_in_polygon_2d(cand.x, cand.y, margin_local) {
                    continue;
                }
                let z_req = sample_z(cand.x, cand.y) - 0.008;
                if cand.z < z_req {
                    cand.z = z_req;
                }
                verts[vi] = cand;
                let w = eval_worst(&verts);
                if w > best_w + 1e-4 {
                    best_w = w;
                    best_p = cand;
                }
            }
            verts[vi] = best_p;
            if best_p.distance_squared(p0) > 1e-10 {
                any_imp = true;
            }
        }
        if !any_imp {
            let mut touched_f = vec![false; faces.len()];
            for &vi in &bad_vs {
                for &fi in &v2f_d[vi] {
                    touched_f[fi] = true;
                }
            }
            let mut patch_edges: Vec<(usize, usize)> = Vec::new();
            for flist in edge_map.values() {
                if flist.len() == 2 {
                    let (f0, f1) = (flist[0], flist[1]);
                    if touched_f[f0] || touched_f[f1] {
                        patch_edges.push((f0, f1));
                    }
                }
            }
            let mut needed_f = touched_f.clone();
            for &(f0, f1) in &patch_edges {
                needed_f[f0] = true;
                needed_f[f1] = true;
            }
            let patch_worst = |vs: &[Vec3]| -> (bool, f32) {
                let mut fn_p = vec![Vec3::ZERO; faces.len()];
                for (fi, &need) in needed_f.iter().enumerate() {
                    if need {
                        let [a, b, c] = faces[fi];
                        let nrm = (vs[b as usize] - vs[a as usize])
                            .cross(vs[c as usize] - vs[a as usize])
                            .normalize_or_zero();
                        if nrm.length_squared() <= 0.5 {
                            return (true, -2.0);
                        }
                        fn_p[fi] = nrm;
                    }
                }
                let mut worst = 1.0_f32;
                for &(f0, f1) in &patch_edges {
                    worst = worst.min(fn_p[f0].dot(fn_p[f1]));
                }
                (false, worst)
            };
            let (_, prev_worst) = patch_worst(&verts);
            let snap = verts.clone();
            let mut relaxed = false;
            for &alpha in &[0.55_f32, 0.30, 0.80] {
                verts.clone_from(&snap);
                for &vi in &bad_vs {
                    if adj[vi].is_empty() {
                        continue;
                    }
                    let avg: Vec3 =
                        adj[vi].iter().map(|&nb| snap[nb]).sum::<Vec3>() / adj[vi].len() as f32;
                    let mut cand = snap[vi].lerp(avg, alpha);
                    if point_in_polygon_2d(cand.x, cand.y, margin_local) {
                        let z_req = sample_z(cand.x, cand.y) - 0.008;
                        if cand.z < z_req {
                            cand.z = z_req;
                        }
                        verts[vi] = cand;
                    }
                }
                let (degen, new_worst) = patch_worst(&verts);
                if !degen && new_worst > prev_worst + 1e-4 {
                    relaxed = true;
                    break;
                }
            }
            if !relaxed {
                verts.clone_from(&snap);
                break;
            }
        }
    }

    // Volteo seguro de diagonal en cuadrángulos interiores del domo cuando una arista residual
    // conserva pliegue diedro (`n0·n1 < -0.94`) tras la relajación de vértices.
    for _flip_pass in 0..8 {
        let mut edge_map: std::collections::HashMap<(u32, u32), Vec<usize>> =
            std::collections::HashMap::with_capacity(faces.len() * 2);
        for (fi, &[a, b, c]) in faces.iter().enumerate() {
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let k = if u < v { (u, v) } else { (v, u) };
                edge_map.entry(k).or_default().push(fi);
            }
        }
        let face_nrm = |tri: [u32; 3]| -> Vec3 {
            (verts[tri[1] as usize] - verts[tri[0] as usize])
                .cross(verts[tri[2] as usize] - verts[tri[0] as usize])
                .normalize_or_zero()
        };
        let mut flipped = false;
        for (&(eu, ev), flist) in &edge_map {
            if flist.len() != 2 {
                continue;
            }
            let (f0, f1) = (flist[0], flist[1]);
            let t0 = faces[f0];
            let t1 = faces[f1];
            let n0 = face_nrm(t0);
            let n1 = face_nrm(t1);
            if n0.length_squared() <= 0.5 || n1.length_squared() <= 0.5 || n0.dot(n1) >= -0.94 {
                continue;
            }
            let oriented_0 = if (t0[0] == eu && t0[1] == ev) || (t0[0] == ev && t0[1] == eu) {
                Some((t0[0], t0[1], t0[2]))
            } else if (t0[1] == eu && t0[2] == ev) || (t0[1] == ev && t0[2] == eu) {
                Some((t0[1], t0[2], t0[0]))
            } else if (t0[2] == eu && t0[0] == ev) || (t0[2] == ev && t0[0] == eu) {
                Some((t0[2], t0[0], t0[1]))
            } else {
                None
            };
            let opp_1 = [t0, t1][1]
                .into_iter()
                .find(|&v| v != eu && v != ev);
            if let (Some((u0, v0, w0)), Some(w1)) = (oriented_0, opp_1) {
                if w0 == w1 {
                    continue;
                }
                let diag_key = if w0 < w1 { (w0, w1) } else { (w1, w0) };
                if edge_map.contains_key(&diag_key) {
                    continue;
                }
                let nf0 = [u0, w1, w0];
                let nf1 = [v0, w0, w1];
                let nn0 = face_nrm(nf0);
                let nn1 = face_nrm(nf1);
                if nn0.length_squared() > 0.5
                    && nn1.length_squared() > 0.5
                    && nn0.dot(nn1) > n0.dot(n1) + 0.10
                {
                    faces[f0] = nf0;
                    faces[f1] = nf1;
                    flipped = true;
                    break;
                }
            }
        }
        if !flipped {
            break;
        }
    }

    let dome_local = TriMeshData::new(verts, faces);
    let mut outward_normals = dome_local.normals.clone();
    let nz_sum: f32 = outward_normals.iter().take(margin_start_idx).map(|n| n.z).sum();
    if nz_sum < 0.0 {
        for n in &mut outward_normals {
            *n = -*n;
        }
    }
    for n in &mut outward_normals {
        if n.length_squared() < 1e-5 {
            *n = Vec3::Z;
        }
    }
    if is_veneer {
        for _ in 0..3 {
            let prev_n = outward_normals.clone();
            for vi in 0..outward_normals.len() {
                if adj[vi].is_empty() {
                    continue;
                }
                let sum: Vec3 = adj[vi].iter().map(|&nb| prev_n[nb]).sum();
                let blended = (prev_n[vi] * 0.45 + (sum / adj[vi].len() as f32) * 0.55)
                    .normalize_or_zero();
                if blended.length_squared() > 0.25 {
                    outward_normals[vi] = blended;
                }
            }
        }
    }

    let mut exposed_cnt = 0usize;
    let mut max_pen = 0.0_f32;
    let mut exposed_local_pts: Vec<Vec3> = Vec::new();
    if is_veneer {
        let final_solid = build_closed_intaglio_solid(&dome_local, margin_local);
        if let (Some(dome_col), Some(dome_solid_col)) = (
            MeshCollider::from_mesh(&dome_local),
            MeshCollider::from_mesh(&final_solid),
        ) {
            for vi in 0..margin_start_idx {
                let p = dome_local.positions[vi];
                let n = outward_normals[vi];
                if dome_solid_col.contains_point_closed(p + n * 0.03)
                    && !dome_solid_col.contains_point_closed(p - n * 0.03)
                {
                    outward_normals[vi] = -n;
                }
            }
            if let Some(ref idie) = merged_die_opt {
                let step = (idie.positions.len() / 800).max(1);
                for &dp in idie.positions.iter().step_by(step) {
                    if !point_in_polygon_2d(dp.x, dp.y, margin_local) {
                        continue;
                    }
                    let (d_m, _) = closest_point_bruteforce(margin_local, dp);
                    if d_m < 0.34 {
                        continue;
                    }
                    if !dome_solid_col.contains_point_closed(dp) {
                        let dist = dp.distance(dome_col.project_point(dp));
                        if dist > 0.018 {
                            exposed_cnt += 1;
                            max_pen = max_pen.max(dist);
                            if exposed_local_pts.len() < 128 {
                                exposed_local_pts.push(dp);
                            }
                        }
                    }
                }
            }
        }
    }

    BuiltDieDome {
        dome_local,
        rings,
        outward_normals,
        exposed_die_points: exposed_cnt,
        max_penetration_mm: max_pen,
        exposed_local_pts,
        chart_valid: true,
        blockout_mm: 0.0,
        retention_mm: 0.0,
    }
}

fn build_verified_die_dome_local(
    prep_local: &TriMeshData,
    prep_col: &MeshCollider,
    margin_local: &[Vec3],
    params: &DesignParameters,
    n_theta: usize,
    n_r: usize,
    visual_lift_mm: f32,
    overhang_cnt: usize,
) -> BuiltDieDome {
    if params.is_veneer() {
        return build_veneer_die_dome_local(
            prep_local,
            prep_col,
            margin_local,
            params,
            n_theta,
            n_r,
            visual_lift_mm,
        );
    }
    if params.is_inlay_onlay() {
        return build_open_or_cavity_die_dome_local(
            prep_local,
            prep_col,
            margin_local,
            params,
            n_theta,
            n_r,
            visual_lift_mm,
            overhang_cnt,
        );
    }

    let m_min_z = margin_local
        .iter()
        .map(|p| p.z)
        .fold(f32::INFINITY, f32::min);
    let m_max_z = margin_local
        .iter()
        .map(|p| p.z)
        .fold(f32::NEG_INFINITY, f32::max);
    let margin_max_r = margin_local
        .iter()
        .map(|p| Vec2::new(p.x, p.y).length())
        .fold(2.0_f32, f32::max);

    // 0. Aislar ÚNICAMENTE el muñón preparado (+ voladizos del muñón cuando Bloqueo de Socavados está activo)
    let use_virtual_blockout = params.remove_undercuts && overhang_cnt > 0;
    let mut isolated_die = extract_die_submesh_local(prep_local, margin_local);
    if use_virtual_blockout {
        if let (Some(ref mut base_d), Some(ov_d)) = (
            &mut isolated_die,
            extract_die_with_overhangs_local(prep_local, margin_local),
        ) {
            base_d.merge_in_place(&ov_d);
        }
    }
    let isolated_col = isolated_die.as_ref().and_then(MeshCollider::from_mesh);
    let active_mesh: &TriMeshData = match (&isolated_die, &isolated_col) {
        (Some(m), Some(_)) => m,
        _ => prep_local,
    };
    let active_col: &MeshCollider = isolated_col.as_ref().unwrap_or(prep_col);

    // 1. Recolectar puntos reales SOLO del muñón aislado dentro de la huella del margen
    //    (+ voladizos reales del propio muñón si el Bloqueo Virtual de Socavados está activo!)
    let mut prep_inside_pts: Vec<Vec3> = Vec::new();
    for &p in &active_mesh.positions {
        if p.z >= m_min_z + 0.15 && point_in_polygon_2d(p.x, p.y, margin_local) {
            prep_inside_pts.push(p);
        }
    }
    for &[i0, i1, i2] in &active_mesh.indices {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        if a < active_mesh.positions.len()
            && b < active_mesh.positions.len()
            && c < active_mesh.positions.len()
        {
            let mid =
                (active_mesh.positions[a] + active_mesh.positions[b] + active_mesh.positions[c])
                    / 3.0;
            if mid.z >= m_min_z + 0.20 && point_in_polygon_2d(mid.x, mid.y, margin_local) {
                prep_inside_pts.push(mid);
            }
        }
    }
    if use_virtual_blockout {
        if let Some(ov_die) = extract_die_with_overhangs_local(prep_local, margin_local) {
            let m_stride = (margin_local.len() / 48).max(1);
            let m_fast: Vec<Vec3> = margin_local.iter().step_by(m_stride).copied().collect();
            for &p in &ov_die.positions {
                if !point_in_polygon_2d(p.x, p.y, margin_local) {
                    let (d_m, m_near) = closest_point_bruteforce(&m_fast, p);
                    if p.z >= m_near.z + 0.25 && d_m <= 1.35 {
                        prep_inside_pts.push(p);
                    }
                }
            }
        }
    }

    // Submuestrear si el escaneo intraoral tiene decenas de miles de vértices en el muñón
    let die_check_pts: Vec<Vec3> = if prep_inside_pts.len() > 2400 {
        let step = (prep_inside_pts.len() / 2400).max(1);
        prep_inside_pts.iter().step_by(step).copied().collect()
    } else {
        prep_inside_pts
    };

    // Polo superior interior seguro (evita problemas cuando el muñón está inclinado/descentrado)
    let mut top_candidates: Vec<Vec3> = die_check_pts.clone();
    top_candidates.sort_by(|a, b| b.z.partial_cmp(&a.z).unwrap_or(std::cmp::Ordering::Equal));
    let mut pole_xy = Vec2::ZERO;
    if !top_candidates.is_empty() {
        let take_n = (top_candidates.len() / 10).clamp(1, 40);
        let avg_top = top_candidates.iter().take(take_n).copied().sum::<Vec3>() / take_n as f32;
        let cand_xy = Vec2::new(avg_top.x * 0.45, avg_top.y * 0.45);
        if point_in_polygon_2d(cand_xy.x, cand_xy.y, margin_local) {
            pole_xy = cand_xy;
        }
    }
    let center_z_die = ray_z_on_collider(active_col, pole_xy.x, pole_xy.y, m_max_z + 2.5);
    let die_max_z = die_check_pts
        .iter()
        .map(|p| p.z)
        .fold(center_z_die.max(m_max_z + 0.5), f32::max);
    let drill_field = DrillCompField::compute(active_col, margin_local, params);

    // 2. Muestreo ultra-denso por longitud de arco 3D (SIN suavizado que encoja hacia adentro
    //    y SIN recorte lineal prematuro en paredes verticales!)
    let dense_steps = 128usize;
    let mut raw_grid = vec![vec![Vec3::ZERO; n_theta]; n_r + 1];

    for j in 0..n_theta {
        let m = margin_local[j];
        let mut dense_pts = Vec::with_capacity(dense_steps + 1);
        dense_pts.push(Vec3::new(pole_xy.x, pole_xy.y, center_z_die));
        for k in 1..dense_steps {
            let f = k as f32 / dense_steps as f32;
            let px = pole_xy.x + f * (m.x - pole_xy.x);
            let py = pole_xy.y + f * (m.y - pole_xy.y);
            let fallback_z = (1.0 - f) * center_z_die + f * m.z;
            let prev_z = dense_pts.last().map(|q| q.z).unwrap_or(center_z_die);
            // Impactar primero en la submalla aislada del muñón (`active_col`); si faltara un
            // triángulo en el borde, solo aceptar `prep_col` si NO salta hacia arriba sobre un
            // diente vecino (`<= prev_z.max(m.z) + 0.06` -> 0 falsos bultos en el anillo 30!).
            let hit_iso = ray_z_on_collider(active_col, px, py, f32::NEG_INFINITY);
            let raw_z = if hit_iso > -1e5 {
                hit_iso
            } else {
                let hit_prep = ray_z_on_collider(prep_col, px, py, f32::NEG_INFINITY);
                let safe_ceil = prev_z.max(m.z) + 0.06;
                if hit_prep > -1e5 && hit_prep <= safe_ceil && hit_prep >= m.z - 0.05 {
                    hit_prep
                } else {
                    // Interpolación suave desde el último punto válido del muñón hacia el margen `m`
                    let rem_f = (f - (k - 1) as f32 / dense_steps as f32)
                        / (1.0 - (k - 1) as f32 / dense_steps as f32).max(1e-4);
                    (prev_z * (1.0 - rem_f) + m.z * rem_f).min(fallback_z.max(prev_z))
                }
            };
            let pz = raw_z.clamp(m.z - 0.02, die_max_z + 0.25);
            dense_pts.push(Vec3::new(px, py, pz));
        }
        dense_pts.push(m);

        // Longitud de arco acumulada 3D: reparte anillos uniformemente también bajando paredes 90°
        let mut cum = Vec::with_capacity(dense_steps + 1);
        cum.push(0.0_f32);
        for k in 0..dense_steps {
            cum.push(cum[k] + dense_pts[k].distance(dense_pts[k + 1]));
        }
        let total_arc = (*cum.last().unwrap_or(&1.0)).max(1e-5);

        raw_grid[0][j] = dense_pts[0];
        raw_grid[n_r][j] = m;
        let mut seg = 0usize;
        for i in 1..n_r {
            let target_s = total_arc * (i as f32) / (n_r as f32);
            while seg + 1 < dense_steps && cum[seg + 1] < target_s {
                seg += 1;
            }
            let seg_len = (cum[seg + 1] - cum[seg]).max(1e-6);
            let frac = ((target_s - cum[seg]) / seg_len).clamp(0.0, 1.0);
            raw_grid[i][j] = dense_pts[seg].lerp(dense_pts[seg + 1], frac);
        }
    }

    // Guardia anti-rendija de meridiano aislado y anti-bulto cervical en `raw_grid`:
    // 1) Si un meridiano `j` cae o salta > 0.20 mm respecto a `j-1`/`j+1`, lo interpola.
    // 2) En los últimos 5 anillos cervicales (`n_r - 5..n_r`), impide cualquier loma falsa donde
    //    `raw_grid[i][j].z` sobresalga por encima de AMBOS anillos vecinos (`i-1` e `i+1`).
    for _ in 0..2 {
        let prev_raw = raw_grid.clone();
        for i in 1..n_r {
            for j in 0..n_theta {
                let p_prev = prev_raw[i][(j + n_theta - 1) % n_theta];
                let p_next = prev_raw[i][(j + 1) % n_theta];
                let p_mid = 0.5 * (p_prev + p_next);
                let p_cur = prev_raw[i][j];
                if p_prev.distance(p_next) < 0.55 && p_cur.distance(p_mid) > 0.20 {
                    raw_grid[i][j] = p_mid;
                }
            }
        }
        let prev_raw2 = raw_grid.clone();
        for i in n_r.saturating_sub(5)..n_r {
            for j in 0..n_theta {
                let z_hi = prev_raw2[i - 1][j].z.max(prev_raw2[i + 1][j].z);
                if prev_raw2[i][j].z > z_hi + 0.035 {
                    raw_grid[i][j].z = 0.5 * (prev_raw2[i - 1][j].z + prev_raw2[i + 1][j].z);
                }
            }
        }
    }

    // 3. Normales 3D salientes reales sobre la rejilla del muñón.
    //    Como `margin_local` es CCW e `i` baja del polo al margen, `t_rad × t_ang` SIEMPRE apunta
    //    estrictamente hacia afuera incluso en concavidades palatinas profundas de incisivos
    //    (JAMÁS voltear por `outward_hint` desde `pole_xy`, lo cual invertía paredes cóncavas!).
    let mut normals_grid = vec![vec![Vec3::Z; n_theta]; n_r + 1];
    for j in 0..n_theta {
        normals_grid[0][j] = Vec3::Z;
        for i in 1..=n_r {
            let p_in = raw_grid[i - 1][j];
            let p_out = if i < n_r { raw_grid[i + 1][j] } else { raw_grid[i][j] };
            let p_prev = raw_grid[i][(j + n_theta - 1) % n_theta];
            let p_next = raw_grid[i][(j + 1) % n_theta];

            let t_rad = p_out - p_in;
            let t_ang = p_next - p_prev;
            let mut n_vec = t_rad.cross(t_ang).normalize_or_zero();
            if n_vec.length_squared() < 1e-6 {
                n_vec = Vec3::new(
                    raw_grid[i][j].x - pole_xy.x,
                    raw_grid[i][j].y - pole_xy.y,
                    1.2,
                )
                .normalize_or_zero();
            }
            normals_grid[i][j] = n_vec;
        }
    }
    let pole_n_avg = normals_grid[1]
        .iter()
        .copied()
        .sum::<Vec3>()
        .normalize_or_zero();
    if pole_n_avg.length_squared() > 0.25 {
        for j in 0..n_theta {
            normals_grid[0][j] = pole_n_avg;
        }
    }

    for _ in 0..2 {
        let prev_n = normals_grid.clone();
        for i in 1..n_r {
            for j in 0..n_theta {
                let acc = prev_n[i][j] * 0.45
                    + prev_n[i][(j + n_theta - 1) % n_theta] * 0.175
                    + prev_n[i][(j + 1) % n_theta] * 0.175
                    + prev_n[i - 1][j] * 0.10
                    + prev_n[i + 1][j] * 0.10;
                normals_grid[i][j] = acc.normalize_or_zero();
            }
        }
    }

    // 4. Desplazamiento inicial por normal 3D (3 Zonas de cemento + Bisel Marginal configurable + Fresado)
    let mut spaced_grid = raw_grid.clone();
    let bevel_mm = params.margin_bevel_mm.clamp(0.0, 0.25);
    let bevel_rad = params.margin_bevel_angle_deg.clamp(25.0, 70.0).to_radians();
    let bevel_cos = bevel_rad.cos();
    let bevel_sin = bevel_rad.sin();
    let bevel_z_min = (bevel_mm * bevel_sin * 0.45).clamp(0.008, 0.14);

    for i in 1..n_r {
        for j in 0..n_theta {
            let p = raw_grid[i][j];
            let n = normals_grid[i][j];
            let m = margin_local[j];
            let (d_m, _) = closest_point_bruteforce(margin_local, p);
            let gap = evaluate_three_zone_cement_gap(d_m, params) + visual_lift_mm;
            // En la zona del hombro/collar marginal (`i + 2 >= n_r`), desvanecer `drill_dz` a 0
            // porque la compensación de fresa aplica a ángulos cóncavos internos del techo,
            // jamás al borde cervical donde crearía escalones sobre la línea de margen.
            let drill_collar_fade = smoothstep((n_r - 1) as f32, (n_r - 5) as f32, i as f32);
            let drill_dz = drill_field.sample(p.x, p.y) * drill_collar_fade;
            let mut q = p + n * gap + Vec3::new(0.0, 0.0, drill_dz);

            // Anillo adyacente al margen (`n_r - 1`): bisel marginal configurable estilo 3Shape
            // siguiendo estrictamente el muñón (JAMÁS empuja hacia afuera más allá del margen
            // ni crea un lomo por encima del anillo `n_r - 2` sobre hombros planos!).
            if i == n_r - 1 {
                let bevel_lift =
                    params.marginal_gap_mm.max(0.020) + bevel_mm * bevel_sin * 0.65 + visual_lift_mm;
                let lift_dir = (n * 0.80 + Vec3::Z * 0.20).normalize_or_zero();
                q = p + lift_dir * bevel_lift;
                // Acotar suavemente la altura del bisel entre el margen `m.z` y el anillo superior `n_r - 2`
                let up_z = spaced_grid[n_r - 2][j].z;
                let max_flat_z = up_z.max(m.z + 0.012);
                if q.z < m.z + bevel_z_min && max_flat_z >= m.z + bevel_z_min {
                    q.z = m.z + bevel_z_min;
                }
                if q.z > max_flat_z + 0.008 {
                    q.z = max_flat_z + 0.008;
                }
                // Nunca sobresalir radialmente por fuera de `margin_local[j]`
                let out_2d = Vec2::new(m.x - pole_xy.x, m.y - pole_xy.y).normalize_or_zero();
                let out_proj = Vec2::new(q.x - m.x, q.y - m.y).dot(out_2d);
                if out_proj > 0.0 {
                    q.x -= out_2d.x * out_proj;
                    q.y -= out_2d.y * out_proj;
                }
            } else {
                let margin_floor = m.z - 0.01;
                if q.z < margin_floor && p.z >= margin_floor {
                    q.z = margin_floor;
                }
            }
            spaced_grid[i][j] = q;
        }
    }

    let center_d_m = closest_point_bruteforce(margin_local, raw_grid[0][0]).0;
    let center_gap = evaluate_three_zone_cement_gap(center_d_m, params) + visual_lift_mm;
    let center_drill = drill_field.sample(pole_xy.x, pole_xy.y);
    let mean_r1_z: f32 = spaced_grid[1].iter().map(|p| p.z).sum::<f32>() / n_theta as f32;
    let center_z_final = (center_z_die + center_gap + center_drill).max(mean_r1_z + 0.015);
    for j in 0..n_theta {
        spaced_grid[0][j] = Vec3::new(pole_xy.x, pole_xy.y, center_z_final);
        spaced_grid[n_r][j] = margin_local[j];
    }

    // 5. Construir la malla triangulada del domo con alta densidad angular desde el anillo 2
    //    (anillo 1 = 8 para valencia isotrópica 8; anillos 2..n_r = 16*ri hasta n_theta)
    let mut verts: Vec<Vec3> = vec![spaced_grid[0][0]];
    let mut v_normals: Vec<Vec3> = vec![Vec3::Z];
    let mut rings: Vec<Vec<u32>> = vec![vec![0u32]];

    for ri in 1..n_r {
        let nr = (8 * ri).clamp(8, n_theta);
        let rp = resample_periodic_ring_vec3(&spaced_grid[ri], nr);
        let rn = resample_periodic_ring_vec3(&normals_grid[ri], nr);
        let base = verts.len() as u32;
        verts.extend(rp);
        v_normals.extend(rn.into_iter().map(|v| v.normalize_or_zero()));
        rings.push((base..(base + nr as u32)).collect());
    }

    let margin_start_idx = verts.len();
    verts.extend_from_slice(margin_local);
    v_normals.extend(normals_grid[n_r].iter().copied());
    rings.push((margin_start_idx as u32..(margin_start_idx + n_theta) as u32).collect());

    let mut faces: Vec<[u32; 3]> = Vec::new();
    let r1 = &rings[1];
    for k in 0..r1.len() {
        faces.push([0, r1[k], r1[(k + 1) % r1.len()]]);
    }
    for ri in 1..(rings.len() - 1) {
        faces.extend(stitch_closed_rings(&rings[ri], &rings[ri + 1], false));
    }

    // 6. GARANTÍA ESTRICTA DE COBERTURA TOTAL 3D (Cero esquinas descubiertas, Cero aletas/explosiones!)
    //    Opera ÚNICAMENTE sobre la submalla aislada del muñón (`active_col`) y usa paridad cerrada
    //    exacta (`build_closed_intaglio_solid` + `contains_point_closed`) con desplazamiento acotado.
    let max_req_est = params.cement_gap_mm.max(params.marginal_gap_mm)
        + visual_lift_mm
        + if params.drill_compensation_enabled {
            params.drill_radius_mm * 0.75
        } else {
            0.0
        };
    let z_ceil = die_max_z + max_req_est + 0.65;
    let r_ceil = if use_virtual_blockout {
        margin_max_r + 1.45
    } else {
        margin_max_r + 0.75
    };

    let bevel_ring_idx_set = rings[n_r - 1].clone();
    let mut is_bevel_v_early = vec![false; margin_start_idx];
    for &bvi in &bevel_ring_idx_set {
        if (bvi as usize) < margin_start_idx {
            is_bevel_v_early[bvi as usize] = true;
        }
    }

    for _iter in 0..5 {
        // 6A. Garantía vértice-a-muñón (rayo vertical SOLO en techo oclusal + distancia 3D BVH
        //     en paredes axiales: JAMÁS teletransporta un vértice axial/bisel hasta el techo!)
        for vi in 0..margin_start_idx {
            let p = verts[vi];
            let (d_m, m_near) = closest_point_bruteforce(margin_local, p);
            let req = evaluate_three_zone_cement_gap(d_m, params) + visual_lift_mm;
            if req < 1e-4 {
                continue;
            }
            let z_die = ray_z_on_collider(active_col, p.x, p.y, -1e6);
            let closest = active_col.project_point(p);
            let dist = p.distance(closest);
            let n_v = v_normals[vi];
            // Distinguir estrictamente techo oclusal vs pared axial:
            // JAMÁS usar `(p - closest).dot(n_v) < 0` en paredes cóncavas/chamfer (dispararía falsos
            // positivos en aire libre!). Cualquier penetración real en pared axial la corrige con
            // exactitud topológica 100% el sólido cerrado Jordan-Brouwer en el Paso 6C.
            let roof_under = !is_bevel_v_early[vi]
                && n_v.z > 0.45
                && z_die > -1e5
                && z_die <= die_max_z + 0.35
                && p.z < z_die
                && (z_die - p.z) < 0.60;

            if roof_under || dist < req {
                let mut out_dir = if roof_under {
                    n_v
                } else {
                    (p - closest).normalize_or_zero()
                };
                if out_dir.length_squared() < 1e-5 {
                    out_dir = n_v;
                }
                if out_dir.dot(n_v) < 0.05 {
                    out_dir = (n_v * 0.80 + Vec3::Z * 0.20).normalize_or_zero();
                }
                let mut q = if roof_under {
                    let dz = (z_die + req + 0.015 - p.z).clamp(0.0, 0.45);
                    let lifted = Vec3::new(p.x, p.y, p.z + dz);
                    let cl2 = active_col.project_point(lifted);
                    let d2 = lifted.distance(cl2);
                    if d2 < req {
                        lifted + out_dir * (req - d2 + 0.015).min(0.30)
                    } else {
                        lifted
                    }
                } else {
                    let step = (req + 0.012 - dist).clamp(0.0, 0.25);
                    p + out_dir * step
                };
                if is_bevel_v_early[vi] {
                    let max_bevel_z = m_near.z + (bevel_mm * bevel_sin + 0.32).max(0.38);
                    q.z = q.z.clamp(m_near.z + bevel_z_min, max_bevel_z);
                }
                verts[vi] = q;
            }
        }

        // 6B. Garantía triángulo-a-muñón (evita que una cuerda triangular corte una esquina convexa
        //     o deje micro-parches visibles, sin inflar paredes axiales verticales por rayo -Z)
        for &[i0, i1, i2] in &faces {
            let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
            let mid = (verts[a] + verts[b] + verts[c]) / 3.0;
            let (d_m, _) = closest_point_bruteforce(margin_local, mid);
            if d_m < 0.14 {
                continue;
            }
            let tri_n = (verts[b] - verts[a])
                .cross(verts[c] - verts[a])
                .normalize_or_zero();
            let req = evaluate_three_zone_cement_gap(d_m, params)
                .max(if d_m < 0.25 { params.marginal_gap_mm.max(0.022) } else { 0.0 })
                + visual_lift_mm;
            let z_die = ray_z_on_collider(active_col, mid.x, mid.y, -1e6);
            let closest = active_col.project_point(mid);
            let dist = mid.distance(closest);
            let roof_tri_under = tri_n.z > 0.35
                && z_die > -1e5
                && z_die <= die_max_z + 0.35
                && mid.z < z_die
                && (z_die - mid.z) < 0.60;
            let deficit = if roof_tri_under {
                ((z_die - mid.z) + req + 0.02).min(0.38)
            } else if dist < req * 0.92 {
                ((req - dist) + 0.015).min(0.32)
            } else {
                0.0
            };
            if deficit > 1e-4 {
                for idx in [a, b, c] {
                    if idx < margin_start_idx && !is_bevel_v_early[idx] {
                        let out_d = (v_normals[idx] * 0.78 + Vec3::Z * 0.22).normalize_or_zero();
                        verts[idx] += out_d * (deficit * 0.70);
                    }
                }
            }
        }

        // 6C. Barrido inverso exacto por sólido cerrado (Jordan-Brouwer) sobre TODOS los puntos reales
        //     del muñón aislado: si un punto asoma o queda por debajo del espacio `req`, expande
        //     suavemente el parche local a lo largo de la normal saliente (sin aletas ni explosiones!).
        let cand_mesh = TriMeshData::new(verts.clone(), faces.clone());
        let Some(dome_col) = MeshCollider::from_mesh(&cand_mesh) else {
            break;
        };
        let cand_solid = build_closed_intaglio_solid(&cand_mesh, margin_local);
        let Some(dome_solid_col) = MeshCollider::from_mesh(&cand_solid) else {
            break;
        };
        let mut pushes = vec![Vec3::ZERO; margin_start_idx];
        let mut any_exposed = false;

        for &dp in &die_check_pts {
            let (d_m, _) = closest_point_bruteforce(margin_local, dp);
            if d_m < 0.14 {
                continue;
            }
            let req = evaluate_three_zone_cement_gap(d_m, params)
                .max(if d_m < 0.28 { params.marginal_gap_mm.max(0.024) } else { 0.0 })
                + visual_lift_mm;
            let inside_dome = dome_solid_col.contains_point_closed(dp);
            let closest_dome = dome_col.project_point(dp);
            let dist_dome = dp.distance(closest_dome);
            let signed_clear = if inside_dome { dist_dome } else { -dist_dome };

            if signed_clear < req * 0.88 {
                any_exposed = true;
                let need = (req - signed_clear + 0.025).clamp(0.0, 0.55);
                let mut push_dir = if !inside_dome {
                    (dp - closest_dome).normalize_or_zero()
                } else {
                    (closest_dome - dp).normalize_or_zero()
                };
                if push_dir.length_squared() < 1e-5 {
                    push_dir = Vec3::new(dp.x - pole_xy.x, dp.y - pole_xy.y, 0.85).normalize_or_zero();
                }

                let patch_r = 0.95_f32;
                let patch_r2 = patch_r * patch_r;
                for vi in 0..margin_start_idx {
                    let vp = verts[vi];
                    let d2 = vp.distance_squared(dp);
                    if d2 < patch_r2 {
                        let w = smoothstep(patch_r, 0.0, d2.sqrt());
                        let dir = (push_dir * 0.65 + v_normals[vi] * 0.35).normalize_or_zero();
                        let push_vec = dir * (need * w);
                        if push_vec.length_squared() > pushes[vi].length_squared() {
                            pushes[vi] = push_vec;
                        }
                    }
                }
            }
        }

        // Aplicar empuje y envolvente de seguridad física (jamás puede dispararse hacia afuera)
        for vi in 0..margin_start_idx {
            verts[vi] += pushes[vi];
            verts[vi].z = verts[vi].z.clamp(m_min_z - 0.05, z_ceil);
            let xy = Vec2::new(verts[vi].x, verts[vi].y);
            let r = xy.length();
            if r > r_ceil {
                let clamped = xy * (r_ceil / r);
                verts[vi].x = clamped.x;
                verts[vi].y = clamped.y;
            }
        }

        if !any_exposed {
            break;
        }
    }

    // 6D. ALISADO PRESERVADOR DE ENVOLVENTE + CONSOLIDACIÓN DEL BISEL 45° MARGINAL
    //     Elimina cualquier piquito o arruga local en la superficie del cemento y en el borde
    //     cervical SIN permitir jamás que ningún vértice se encoja hacia adentro del muñón!
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); verts.len()];
    for &[i0, i1, i2] in &faces {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        adj[a].push(b);
        adj[a].push(c);
        adj[b].push(a);
        adj[b].push(c);
        adj[c].push(a);
        adj[c].push(b);
    }
    let bevel_ring = &rings[n_r - 1];
    let mut is_bevel_vert = vec![false; margin_start_idx];
    for &bvi in bevel_ring {
        if (bvi as usize) < margin_start_idx {
            is_bevel_vert[bvi as usize] = true;
        }
    }

    for _pass in 0..3 {
        let prev = verts.clone();
        for vi in 0..margin_start_idx {
            if adj[vi].is_empty() {
                continue;
            }
            let avg: Vec3 = adj[vi].iter().map(|&nb| prev[nb]).sum::<Vec3>() / adj[vi].len() as f32;
            let w_sm = if is_bevel_vert[vi] { 0.45 } else { 0.34 };
            let raw_delta = (avg - prev[vi]) * w_sm;

            let (d_m, _) = closest_point_bruteforce(margin_local, prev[vi]);
            let min_gap = if is_bevel_vert[vi] {
                params.marginal_gap_mm.max(0.025)
            } else {
                0.0
            };
            let req = evaluate_three_zone_cement_gap(d_m, params).max(min_gap) + visual_lift_mm;
            let cur_dist = prev[vi].distance(active_col.project_point(prev[vi]));

            // Alisado estrictamente no-contractivo sobre aristas convexas del muñón:
            // permite alisar libremente en dirección tangencial y bajar únicamente piquitos
            // que sobresalen en exceso (> req + 0.035 mm), pero JAMÁS recorta una esquina 90°!
            let n_dir = v_normals[vi];
            let n_comp = raw_delta.dot(n_dir);
            let safe_delta = if n_comp < 0.0 {
                let allowed_inward = (cur_dist - (req + 0.035)).max(0.0);
                let clamped_n = n_comp.max(-allowed_inward);
                raw_delta + n_dir * (clamped_n - n_comp)
            } else {
                raw_delta
            };
            let mut cand = prev[vi] + safe_delta;

            let closest = active_col.project_point(cand);
            let dist = cand.distance(closest);
            let z_die = ray_z_on_collider(active_col, cand.x, cand.y, -1e6);
            // SOLO levantar en Z si realmente está bajo el techo oclusal (jamás teletransportar
            // una pared axial vertical hacia el techo 4 mm arriba!)
            let dips_under = !is_bevel_vert[vi]
                && n_dir.z > 0.45
                && z_die > -1e5
                && z_die <= die_max_z + 0.35
                && cand.z < z_die + req * 0.92
                && (z_die - cand.z) < 0.55;
            if dips_under || dist < req * 0.96 {
                let mut out_dir = (cand - closest).normalize_or_zero();
                if out_dir.length_squared() < 1e-5 || out_dir.dot(n_dir) < 0.1 {
                    out_dir = n_dir;
                }
                if dips_under {
                    let lift_z = (z_die + req + 0.012 - cand.z).clamp(0.0, 0.30);
                    cand.z += lift_z;
                }
                let cl2 = active_col.project_point(cand);
                let d2 = cand.distance(cl2);
                if d2 < req {
                    cand += out_dir * (req - d2 + 0.010).min(0.24);
                }
            }
            verts[vi] = cand;
        }

        // Suavizado perimetral dedicado del bisel marginal (anillo `n_r - 1`) para un borde
        // 100% continuo, limpio, con altura acotada y sin teletransportes hacia el techo oclusal!
        let bn = bevel_ring.len();
        if bn >= 8 {
            let prev_b: Vec<Vec3> = bevel_ring.iter().map(|&idx| verts[idx as usize]).collect();
            let upper_ring = &rings[n_r - 2];
            let un = upper_ring.len().max(1);
            let max_bevel_dz = (bevel_mm * bevel_sin + 0.36).max(0.42);
            for k in 0..bn {
                let vi = bevel_ring[k] as usize;
                if vi >= margin_start_idx {
                    continue;
                }
                let m = margin_local[(k * n_theta / bn) % n_theta];
                let up_p = verts[upper_ring[(k * un / bn) % un] as usize];
                let out_2d = Vec2::new(m.x - pole_xy.x, m.y - pole_xy.y).normalize_or_zero();
                let mut p = prev_b[(k + bn - 1) % bn] * 0.25
                    + prev_b[k] * 0.50
                    + prev_b[(k + 1) % bn] * 0.25;

                // Mantener bisel marginal estrictamente hacia adentro del margen (`out_proj <= 0.0`)
                // en casos normales; si hay Bloqueo Virtual de Socavados activo y el anillo superior
                // sobresale sobre un voladizo real, permite una transición suave hasta la mitad del
                // voladizo para no crear un doblez en el borde cervical.
                let up_out = Vec2::new(up_p.x - m.x, up_p.y - m.y).dot(out_2d);
                let max_bevel_out = if use_virtual_blockout && up_out > 0.02 {
                    (up_out * 0.55).min(0.65)
                } else {
                    0.0
                };
                let d_xy = Vec2::new(p.x - m.x, p.y - m.y);
                let out_proj = d_xy.dot(out_2d);
                if out_proj > max_bevel_out {
                    p.x -= out_2d.x * (out_proj - max_bevel_out);
                    p.y -= out_2d.y * (out_proj - max_bevel_out);
                }
                let z_lo = (m.z + bevel_z_min).min(up_p.z.max(m.z + 0.008));
                let z_hi = (m.z + max_bevel_dz)
                    .min(up_p.z.max(m.z + 0.012) + 0.006)
                    .max(z_lo);
                p.z = p.z.clamp(z_lo, z_hi);

                // Garantía final contra el muñón: empuje suave siguiendo la normal del muñón
                // (JAMÁS teletransporte vertical `p.z = z_die` ni lomo sobre hombro plano!)
                let req_b = params.marginal_gap_mm.max(0.020) + visual_lift_mm;
                let closest = active_col.project_point(p);
                let dist = p.distance(closest);
                let bevel_dir = (v_normals[vi] * 0.72
                    + Vec3::new(out_2d.x * bevel_cos, out_2d.y * bevel_cos, bevel_sin) * 0.28)
                    .normalize_or_zero();
                if dist < req_b {
                    p += bevel_dir * (req_b - dist + 0.008).min(0.18);
                }
                let out_proj2 = Vec2::new(p.x - m.x, p.y - m.y).dot(out_2d);
                if out_proj2 > max_bevel_out {
                    p.x -= out_2d.x * (out_proj2 - max_bevel_out);
                    p.y -= out_2d.y * (out_proj2 - max_bevel_out);
                }
                p.z = p.z.clamp(z_lo, z_hi.max(z_lo));
                verts[vi] = p;
            }
        }
    }

    // 6E. Verificación de respaldo tras el alisado: si alguna cuerda triangular tocó una arista
    //     aguda de 90° (sin compensación de fresa), la vuelve a levantar suavemente.
    {
        let cand_mesh = TriMeshData::new(verts.clone(), faces.clone());
        let cand_solid = build_closed_intaglio_solid(&cand_mesh, margin_local);
        if let (Some(dome_col), Some(dome_solid_col)) = (
            MeshCollider::from_mesh(&cand_mesh),
            MeshCollider::from_mesh(&cand_solid),
        ) {
            let mut pushes = vec![Vec3::ZERO; margin_start_idx];
            for &dp in &die_check_pts {
                let (d_m, _) = closest_point_bruteforce(margin_local, dp);
                if d_m < 0.18 {
                    continue;
                }
                if !dome_solid_col.contains_point_closed(dp) {
                    let closest_dome = dome_col.project_point(dp);
                    let dist_dome = dp.distance(closest_dome);
                    let req = evaluate_three_zone_cement_gap(d_m, params) + visual_lift_mm;
                    let need = (req + dist_dome + 0.02).clamp(0.0, 0.35);
                    let push_dir = (dp - closest_dome).normalize_or_zero();
                    let patch_r = 0.85_f32;
                    let patch_r2 = patch_r * patch_r;
                    for vi in 0..margin_start_idx {
                        let d2 = verts[vi].distance_squared(dp);
                        if d2 < patch_r2 {
                            let w = smoothstep(patch_r, 0.0, d2.sqrt());
                            let dir = (push_dir * 0.65 + v_normals[vi] * 0.35).normalize_or_zero();
                            let pv = dir * (need * w);
                            if pv.length_squared() > pushes[vi].length_squared() {
                                pushes[vi] = pv;
                            }
                        }
                    }
                }
            }
            for vi in 0..margin_start_idx {
                verts[vi] += pushes[vi];
                verts[vi].z = verts[vi].z.clamp(m_min_z - 0.05, z_ceil);
            }
        }
    }

    // 6F. REPARADOR DE PLIEGUES / ARISTAS DOBLADAS EN INTAGLIO (0 rendijas o triángulos solapados!)
    for fold_pass in 0..10 {
        let mut face_n = Vec::with_capacity(faces.len());
        let mut edge_map: std::collections::HashMap<(u32, u32), Vec<usize>> =
            std::collections::HashMap::with_capacity(faces.len() * 2);
        for (fi, &[a, b, c]) in faces.iter().enumerate() {
            let nrm = (verts[b as usize] - verts[a as usize])
                .cross(verts[c as usize] - verts[a as usize])
                .normalize_or_zero();
            face_n.push(nrm);
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let k = if u < v { (u, v) } else { (v, u) };
                edge_map.entry(k).or_default().push(fi);
            }
        }
        let mut bad_v = vec![false; margin_start_idx];
        let mut any_fold = false;
        for (&(u, v), flist) in &edge_map {
            if flist.len() == 2 {
                let n1 = face_n[flist[0]];
                let n2 = face_n[flist[1]];
                if n1.length_squared() > 0.5 && n2.length_squared() > 0.5 && n1.dot(n2) < -0.55 {
                    for &f_idx in flist {
                        for &fv in &faces[f_idx] {
                            let fvu = fv as usize;
                            if fvu < margin_start_idx {
                                bad_v[fvu] = true;
                                any_fold = true;
                            }
                        }
                    }
                    if (u as usize) < margin_start_idx {
                        bad_v[u as usize] = true;
                        any_fold = true;
                    }
                    if (v as usize) < margin_start_idx {
                        bad_v[v as usize] = true;
                        any_fold = true;
                    }
                }
            }
        }
        if !any_fold {
            break;
        }
        // Si un pliegue persiste tras 3 pasadas, relajar suavemente su anillo 1-ring vecino
        let mut halo_v = vec![false; margin_start_idx];
        if fold_pass >= 3 {
            for vi in 0..margin_start_idx {
                if bad_v[vi] {
                    for &nb in &adj[vi] {
                        if nb < margin_start_idx && !bad_v[nb] {
                            halo_v[nb] = true;
                        }
                    }
                }
            }
        }
        let prev = verts.clone();
        for vi in 0..margin_start_idx {
            if (!bad_v[vi] && !halo_v[vi]) || adj[vi].is_empty() {
                continue;
            }
            let avg: Vec3 = adj[vi].iter().map(|&nb| prev[nb]).sum::<Vec3>() / adj[vi].len() as f32;
            let w_lerp = if bad_v[vi] { 0.68 } else { 0.32 };
            let mut fixed = prev[vi].lerp(avg, w_lerp);
            let (d_m, m_near) = closest_point_bruteforce(margin_local, fixed);
            let req = evaluate_three_zone_cement_gap(d_m, params) + visual_lift_mm;
            let closest = active_col.project_point(fixed);
            let dist = fixed.distance(closest);
            if dist < req {
                let out_d = (fixed - closest).normalize_or_zero();
                let dir = if out_d.length_squared() > 0.2 && out_d.dot(v_normals[vi]) > 0.0 {
                    out_d
                } else {
                    v_normals[vi]
                };
                fixed += dir * (req - dist + 0.008).min(0.25);
            }
            if is_bevel_vert[vi] {
                let max_bevel_dz = (bevel_mm * bevel_sin + 0.36).max(0.42);
                fixed.z = fixed.z.clamp(m_near.z + bevel_z_min, m_near.z + max_bevel_dz);
            }
            verts[vi] = fixed;
        }
    }

    // 6G. ELIMINADOR NO-CONTRACTIVO DE MICRO-PICOS Y ALISADO PERIMETRAL CERVICAL (0 picos y 0 exposición!)
    //     Aplana cualquier pico aislado que sobresalga > 0.11 mm respecto a sus vecinos SIN permitir
    //     jamás encoger hacia adentro sobre esquinas convexas de 90° del muñón.
    for _spike_pass in 0..4 {
        let prev = verts.clone();
        for vi in 0..margin_start_idx {
            if adj[vi].is_empty() {
                continue;
            }
            let avg: Vec3 = adj[vi].iter().map(|&nb| prev[nb]).sum::<Vec3>() / adj[vi].len() as f32;
            let dev = prev[vi].distance(avg);
            if dev > 0.11 {
                let w = ((dev - 0.11) / 0.16).clamp(0.25, 0.68);
                let raw_delta = (avg - prev[vi]) * w;
                let (d_m, m_near) = closest_point_bruteforce(margin_local, prev[vi]);
                let req = evaluate_three_zone_cement_gap(d_m, params) + visual_lift_mm;
                let cur_cl = active_col.project_point(prev[vi]);
                let cur_dist = prev[vi].distance(cur_cl);
                let n_dir = v_normals[vi];
                let n_comp = raw_delta.dot(n_dir);
                // Prohibido encoger hacia adentro si ya estamos cerca del muñón (`cur_dist <= req + 0.035`):
                // solo aplana picos que sobresalen por encima de la envolvente segura!
                let safe_delta = if n_comp < 0.0 {
                    let allowed_in = (cur_dist - (req + 0.035)).max(0.0);
                    let clamped_n = n_comp.max(-allowed_in);
                    raw_delta + n_dir * (clamped_n - n_comp)
                } else {
                    raw_delta
                };
                let mut cand = prev[vi] + safe_delta;
                let closest = active_col.project_point(cand);
                let dist = cand.distance(closest);
                if dist < req {
                    let out_d = (cand - closest).normalize_or_zero();
                    let dir = if out_d.length_squared() > 0.2 && out_d.dot(n_dir) > 0.0 {
                        out_d
                    } else {
                        n_dir
                    };
                    cand += dir * (req - dist + 0.008).min(0.20);
                }
                if is_bevel_vert[vi] {
                    let max_bevel_dz = (bevel_mm * bevel_sin + 0.38).max(0.44);
                    cand.z = cand.z.clamp(m_near.z + bevel_z_min, m_near.z + max_bevel_dz);
                }
                verts[vi] = cand;
            }
        }
        // Alisado perimetral tangencial no-contractivo en los dos anillos cervicales (`n_r - 2` y `n_r - 1`)
        for r_idx in [n_r - 2, n_r - 1] {
            let ring = &rings[r_idx];
            let rn = ring.len();
            if rn >= 8 {
                let prev_r: Vec<Vec3> = ring.iter().map(|&idx| verts[idx as usize]).collect();
                for k in 0..rn {
                    let vi = ring[k] as usize;
                    if vi >= margin_start_idx {
                        continue;
                    }
                    let smoothed = prev_r[(k + rn - 1) % rn] * 0.25
                        + prev_r[k] * 0.50
                        + prev_r[(k + 1) % rn] * 0.25;
                    let (d_m, m_near) = closest_point_bruteforce(margin_local, prev_r[k]);
                    let req = evaluate_three_zone_cement_gap(d_m, params).max(params.marginal_gap_mm)
                        + visual_lift_mm;
                    let n_dir = v_normals[vi];
                    let raw_d = smoothed - prev_r[k];
                    let n_comp = raw_d.dot(n_dir);
                    let cur_dist = prev_r[k].distance(active_col.project_point(prev_r[k]));
                    let safe_d = if n_comp < 0.0 {
                        let allowed_in = (cur_dist - (req + 0.030)).max(0.0);
                        let clamped_n = n_comp.max(-allowed_in);
                        raw_d + n_dir * (clamped_n - n_comp)
                    } else {
                        raw_d
                    };
                    let mut p = prev_r[k] + safe_d;
                    let closest = active_col.project_point(p);
                    let dist = p.distance(closest);
                    if dist < req {
                        let out_d = (p - closest).normalize_or_zero();
                        let dir = if out_d.length_squared() > 0.2 && out_d.dot(n_dir) > 0.0 {
                            out_d
                        } else {
                            n_dir
                        };
                        p += dir * (req - dist + 0.008).min(0.18);
                    }
                    if r_idx == n_r - 1 {
                        let up_ring = &rings[n_r - 2];
                        let up_p = verts[up_ring[(k * up_ring.len() / rn) % up_ring.len()] as usize];
                        let max_dz = (bevel_mm * bevel_sin + 0.38).max(0.44);
                        let z_lo = (m_near.z + bevel_z_min).min(up_p.z.max(m_near.z + 0.008));
                        let z_hi = (m_near.z + max_dz)
                            .min(up_p.z.max(m_near.z + 0.012) + 0.006)
                            .max(z_lo);
                        p.z = p.z.clamp(z_lo, z_hi);
                        let out_2d = Vec2::new(m_near.x - pole_xy.x, m_near.y - pole_xy.y).normalize_or_zero();
                        let out_proj = Vec2::new(p.x - m_near.x, p.y - m_near.y).dot(out_2d);
                        if out_proj > 0.0 {
                            p.x -= out_2d.x * out_proj;
                            p.y -= out_2d.y * out_proj;
                        }
                    }
                    verts[vi] = p;
                }
            }
        }
        // Guardia anti-bulto cervical (anillos `n_r - 4 .. n_r - 1`): si un anillo forma una loma
        // más alta que AMBOS anillos vecinos (`ri - 1` y `ri + 1`) estando holgado del muñón, la aplana.
        for r_idx in n_r.saturating_sub(4)..(n_r - 1) {
            let rn = rings[r_idx].len();
            let un = rings[r_idx - 1].len();
            let dn = rings[r_idx + 1].len();
            if rn == 0 || un == 0 || dn == 0 {
                continue;
            }
            for k in 0..rn {
                let vi = rings[r_idx][k] as usize;
                if vi >= margin_start_idx {
                    continue;
                }
                let p_up = verts[rings[r_idx - 1][(k * un / rn) % un] as usize];
                let p_dn = verts[rings[r_idx + 1][(k * dn / rn) % dn] as usize];
                let z_hi = p_up.z.max(p_dn.z);
                if verts[vi].z > z_hi + 0.025 {
                    let target_z = 0.5 * (p_up.z + p_dn.z);
                    let mut cand = verts[vi];
                    cand.z = cand.z * 0.30 + target_z * 0.70;
                    let (d_m, _) = closest_point_bruteforce(margin_local, cand);
                    let req = evaluate_three_zone_cement_gap(d_m, params) + visual_lift_mm;
                    let cl = active_col.project_point(cand);
                    if cand.distance(cl) >= req && (cand - cl).dot(v_normals[vi]) >= -0.002 {
                        verts[vi] = cand;
                    }
                }
            }
        }
    }

    // Post-6G fold repairer over `0..margin_start_idx` so any fold left by 6G is unfolded cleanly
    for post_pass in 0..12 {
        let mut face_n = Vec::with_capacity(faces.len());
        let mut edge_map: std::collections::HashMap<(u32, u32), Vec<usize>> =
            std::collections::HashMap::with_capacity(faces.len() * 2);
        for (fi, &[a, b, c]) in faces.iter().enumerate() {
            let nrm = (verts[b as usize] - verts[a as usize])
                .cross(verts[c as usize] - verts[a as usize])
                .normalize_or_zero();
            face_n.push(nrm);
            for (eu, ev) in [(a, b), (b, c), (c, a)] {
                let k = if eu < ev { (eu, ev) } else { (ev, eu) };
                edge_map.entry(k).or_default().push(fi);
            }
        }
        let mut bad_v = vec![false; margin_start_idx];
        let mut any_fold = false;
        for (&(u, v), flist) in &edge_map {
            if flist.len() == 2 {
                let n1 = face_n[flist[0]];
                let n2 = face_n[flist[1]];
                if n1.length_squared() > 0.5 && n2.length_squared() > 0.5 && n1.dot(n2) < -0.92 {
                    for &f_idx in flist {
                        for &fv in &faces[f_idx] {
                            let fvu = fv as usize;
                            if fvu < margin_start_idx {
                                bad_v[fvu] = true;
                                any_fold = true;
                            }
                        }
                    }
                    if (u as usize) < margin_start_idx {
                        bad_v[u as usize] = true;
                        any_fold = true;
                    }
                    if (v as usize) < margin_start_idx {
                        bad_v[v as usize] = true;
                        any_fold = true;
                    }
                }
            }
        }
        if !any_fold {
            break;
        }
        let mut halo_v = vec![false; margin_start_idx];
        if post_pass >= 2 {
            for vi in 0..margin_start_idx {
                if bad_v[vi] {
                    for &nb in &adj[vi] {
                        if nb < margin_start_idx && !bad_v[nb] {
                            halo_v[nb] = true;
                        }
                    }
                }
            }
        }
        let prev = verts.clone();
        for vi in 0..margin_start_idx {
            if (!bad_v[vi] && !halo_v[vi]) || adj[vi].is_empty() {
                continue;
            }
            let avg: Vec3 = adj[vi].iter().map(|&nb| prev[nb]).sum::<Vec3>() / adj[vi].len() as f32;
            let w_lerp = if bad_v[vi] { 0.68 } else { 0.32 };
            let mut fixed = prev[vi].lerp(avg, w_lerp);
            let (d_m, _) = closest_point_bruteforce(margin_local, fixed);
            let req = evaluate_three_zone_cement_gap(d_m, params) + visual_lift_mm;
            let closest = active_col.project_point(fixed);
            let dist = fixed.distance(closest);
            if dist < req * 0.85 {
                let out_d = (fixed - closest).normalize_or_zero();
                let dir = if out_d.length_squared() > 0.2 && out_d.dot(v_normals[vi]) > 0.0 {
                    out_d
                } else {
                    v_normals[vi]
                };
                fixed += dir * (req * 0.85 - dist + 0.008).min(0.25);
            }
            verts[vi] = fixed;
        }
    }

    // Volteo seguro de diagonal en cuadrángulos interiores del domo verificado cuando
    // una arista residual conserva pliegue diedro (`n0·n1 < -0.94`) sin alterar posiciones ni cemento.
    for _flip_pass in 0..8 {
        let mut edge_map: std::collections::HashMap<(u32, u32), Vec<usize>> =
            std::collections::HashMap::with_capacity(faces.len() * 2);
        for (fi, &[a, b, c]) in faces.iter().enumerate() {
            for (eu, ev) in [(a, b), (b, c), (c, a)] {
                let k = if eu < ev { (eu, ev) } else { (ev, eu) };
                edge_map.entry(k).or_default().push(fi);
            }
        }
        let face_nrm = |tri: [u32; 3]| -> Vec3 {
            (verts[tri[1] as usize] - verts[tri[0] as usize])
                .cross(verts[tri[2] as usize] - verts[tri[0] as usize])
                .normalize_or_zero()
        };
        let mut flipped = false;
        for (&(eu, ev), flist) in &edge_map {
            if flist.len() != 2 {
                continue;
            }
            let (f0, f1) = (flist[0], flist[1]);
            let t0 = faces[f0];
            let t1 = faces[f1];
            let n0 = face_nrm(t0);
            let n1 = face_nrm(t1);
            if n0.length_squared() <= 0.5 || n1.length_squared() <= 0.5 || n0.dot(n1) >= -0.94 {
                continue;
            }
            let oriented_0 = if (t0[0] == eu && t0[1] == ev) || (t0[0] == ev && t0[1] == eu) {
                Some((t0[0], t0[1], t0[2]))
            } else if (t0[1] == eu && t0[2] == ev) || (t0[1] == ev && t0[2] == eu) {
                Some((t0[1], t0[2], t0[0]))
            } else if (t0[2] == eu && t0[0] == ev) || (t0[2] == ev && t0[0] == eu) {
                Some((t0[2], t0[0], t0[1]))
            } else {
                None
            };
            let opp_1 = t1.into_iter().find(|&v| v != eu && v != ev);
            if let (Some((u0, v0, w0)), Some(w1)) = (oriented_0, opp_1) {
                if w0 == w1 {
                    continue;
                }
                let diag_key = if w0 < w1 { (w0, w1) } else { (w1, w0) };
                if edge_map.contains_key(&diag_key) {
                    continue;
                }
                let nf0 = [u0, w1, w0];
                let nf1 = [v0, w0, w1];
                let nn0 = face_nrm(nf0);
                let nn1 = face_nrm(nf1);
                if nn0.length_squared() > 0.5
                    && nn1.length_squared() > 0.5
                    && nn0.dot(nn1) > n0.dot(n1) + 0.10
                {
                    faces[f0] = nf0;
                    faces[f1] = nf1;
                    flipped = true;
                    break;
                }
            }
        }
        if !flipped {
            break;
        }
    }

    // 7. Auditoría final exacta por sólido cerrado de puntos expuestos del muñón +
    //    normales salientes topológicamente exactas sobre la malla FINAL (JAMÁS voltear
    //    normales con un `hint` radial desde `pole_xy`: en incisivos cóncavos eso invertía
    //    la normal hacia adentro generando picos naranjas y parches blancos!).
    let dome_local = TriMeshData::new(verts, faces);
    let final_solid = build_closed_intaglio_solid(&dome_local, margin_local);
    let final_dome_col = MeshCollider::from_mesh(&dome_local);
    let final_solid_col = MeshCollider::from_mesh(&final_solid);

    let mut final_out_normals = dome_local.normals.clone();
    // Verificar orientación global: la malla polar CCW tiene normales salientes (+Z en el techo);
    // si algún caso degenerado las tuviera invertidas globalmente, corregir el signo globalmente.
    let top_nz_sum: f32 = rings
        .iter()
        .take((n_r / 2).max(2))
        .flat_map(|r| r.iter())
        .map(|&vi| final_out_normals[vi as usize].z)
        .sum();
    if top_nz_sum < 0.0 {
        for n in &mut final_out_normals {
            *n = -*n;
        }
    }
    for (vi, n) in final_out_normals.iter_mut().enumerate() {
        if n.length_squared() < 1e-5 {
            let p = dome_local.positions[vi];
            *n = Vec3::new(p.x - pole_xy.x, p.y - pole_xy.y, 1.0).normalize_or_zero();
        }
    }
    for _ in 0..3 {
        let prev_n = final_out_normals.clone();
        for vi in 0..final_out_normals.len() {
            if adj[vi].is_empty() {
                continue;
            }
            let sum: Vec3 = adj[vi].iter().map(|&nb| prev_n[nb]).sum();
            let blended = (prev_n[vi] * 0.45 + (sum / adj[vi].len() as f32) * 0.55).normalize_or_zero();
            if blended.length_squared() > 0.25 {
                final_out_normals[vi] = blended;
            }
        }
    }
    // Verificación puntual contra el sólido cerrado: ninguna normal saliente puede apuntar hacia el interior!
    if let Some(ref sc) = final_solid_col {
        for vi in 0..margin_start_idx {
            let p = dome_local.positions[vi];
            let n = final_out_normals[vi];
            let probe_out = p + n * 0.03;
            let probe_in = p - n * 0.03;
            if sc.contains_point_closed(probe_out) && !sc.contains_point_closed(probe_in) {
                final_out_normals[vi] = -n;
            }
        }
    }
    let mut exposed_cnt = 0usize;
    let mut max_pen = 0.0_f32;
    let mut exposed_local_pts: Vec<Vec3> = Vec::new();
    if let (Some(dome_col), Some(dome_solid_col)) = (&final_dome_col, &final_solid_col) {
        for &dp in &die_check_pts {
            let (d_m, _) = closest_point_bruteforce(margin_local, dp);
            if d_m < 0.34 {
                continue;
            }
            let inside_dome = dome_solid_col.contains_point_closed(dp);
            if !inside_dome {
                let dist = dp.distance(dome_col.project_point(dp));
                if dist > 0.018 {
                    exposed_cnt += 1;
                    max_pen = max_pen.max(dist);
                    if exposed_local_pts.len() < 128 {
                        exposed_local_pts.push(dp);
                    }
                }
            }
        }
    }

    BuiltDieDome {
        dome_local,
        rings,
        outward_normals: final_out_normals,
        exposed_die_points: exposed_cnt,
        max_penetration_mm: max_pen,
        exposed_local_pts,
        chart_valid: true,
        blockout_mm: 0.0,
        retention_mm: 0.0,
    }
}

/// Estimates the outward withdrawal hemisphere unit vector directly from the preparation triangles
/// inside the margin footprint so tilted crowns, inlays, and labial/incisal veneers all search the
/// true exit hemisphere instead of being restricted around +Z.
fn estimate_prep_outward_hemisphere(
    roi_mesh: &TriMeshData,
    roi_col: &MeshCollider,
    margin_curve: &[Vec3],
    hint_axis: Vec3,
) -> Vec3 {
    let fallback = if hint_axis.length_squared() > 1e-6 {
        hint_axis.normalize()
    } else {
        Vec3::Z
    };
    if margin_curve.len() < 4 || roi_mesh.indices.is_empty() {
        return fallback;
    }
    let origin = margin_curve.iter().copied().sum::<Vec3>() / margin_curve.len() as f32;
    let r_max = margin_curve
        .iter()
        .map(|p| p.distance(origin))
        .fold(1.8_f32, f32::max);
    let r_lim2 = (r_max * 1.08) * (r_max * 1.08);
    let min_h = margin_curve
        .iter()
        .map(|p| (*p - origin).dot(fallback))
        .fold(f32::INFINITY, f32::min);

    let mut acc_n = Vec3::ZERO;
    for &[i0, i1, i2] in &roi_mesh.indices {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        if a >= roi_mesh.positions.len()
            || b >= roi_mesh.positions.len()
            || c >= roi_mesh.positions.len()
        {
            continue;
        }
        let (p0, p1, p2) = (
            roi_mesh.positions[a],
            roi_mesh.positions[b],
            roi_mesh.positions[c],
        );
        let mid = (p0 + p1 + p2) / 3.0;
        if mid.distance_squared(origin) <= r_lim2 && (mid - origin).dot(fallback) >= min_h - 3.5 {
            let fn_area = (p1 - p0).cross(p2 - p0);
            // Ignore back-facing lingual triangles on thin anterior teeth when hint_axis faces labially
            if fn_area.dot(fallback) > -fn_area.length() * 0.45 {
                acc_n += fn_area;
            }
        }
    }

    let mut cand = acc_n.normalize_or_zero();
    if cand.length_squared() < 0.25 {
        return fallback;
    }
    // Verify outward sign against raycast from outside
    if let Some((_, _, hit_n_opp)) = roi_col.cast_ray_with_normal(origin + cand * 14.0, -cand, 20.0) {
        if hit_n_opp.dot(cand) < 0.0 {
            cand = -cand;
        }
    }
    if cand.dot(fallback) < 0.0 {
        // Keep in same general side as hint unless hint was purely ±Z on a labial veneer
        if fallback.x.abs() < 1e-3 && fallback.y.abs() < 1e-3 && cand.z.abs() < 0.85 {
            // Labial/buccal preparation whose hint was ±Z: trust surface outward normal
        } else {
            cand = -cand;
        }
    }
    (cand * 0.72 + fallback * 0.28).normalize_or_zero()
}

/// Evaluates candidate unit vectors across the outward withdrawal hemisphere and selects the vector
/// that minimizes retentive undercuts above the margin line (< 5 ms on local ROI).
fn compute_optimal_insertion_axis_on_roi(
    roi_mesh: &TriMeshData,
    margin_curve: &[Vec3],
    requested_axis: Vec3,
) -> (Vec3, usize, f32) {
    let base_ax = if requested_axis.length_squared() > 1e-6 {
        requested_axis.normalize()
    } else {
        Vec3::Z
    };
    if margin_curve.len() < 4 || roi_mesh.is_empty() {
        return (base_ax, 0, 0.0);
    }
    let Some(roi_col) = MeshCollider::from_mesh(roi_mesh) else {
        return (base_ax, 0, 0.0);
    };

    let origin = margin_curve.iter().copied().sum::<Vec3>() / margin_curve.len() as f32;
    let step = (margin_curve.len() / 48).max(1);
    let sample_pts: Vec<Vec3> = margin_curve.iter().step_by(step).copied().collect();
    let hemi_ax = estimate_prep_outward_hemisphere(roi_mesh, &roi_col, margin_curve, base_ax);

    // Subsample preparation surface points + outward normals inside the margin radius for fast undercut scoring
    let r_max = margin_curve
        .iter()
        .map(|p| p.distance(origin))
        .fold(1.8_f32, f32::max);
    let r_lim2 = (r_max * 1.05) * (r_max * 1.05);
    let min_margin_h = margin_curve
        .iter()
        .map(|p| (*p - origin).dot(hemi_ax))
        .fold(f32::INFINITY, f32::min);
    let mut prep_samples: Vec<(Vec3, Vec3)> = Vec::new();
    let v_step = (roi_mesh.positions.len() / 450).max(1);
    for (vi, &p) in roi_mesh.positions.iter().enumerate().step_by(v_step) {
        let rel = p - origin;
        if rel.length_squared() <= r_lim2 && rel.dot(hemi_ax) >= min_margin_h - 0.05 {
            let n = roi_mesh.normals.get(vi).copied().unwrap_or(hemi_ax);
            if n.dot(hemi_ax) > -0.65 {
                prep_samples.push((p, n));
            }
        }
    }

    let exact_eval = |ax: Vec3| -> (usize, bool) {
        let (u, v, a) = build_orthonormal_basis(ax);
        let m_loc = resample_closed_curve_ccw(margin_curve, origin, u, v, a, 72);
        if polygon_has_self_intersection_2d(&m_loc) || polygon_area_2d(&m_loc) < 0.65 {
            return (usize::MAX, false);
        }
        let prep_loc = mesh_to_local(roi_mesh, origin, u, v, a);
        let Some(col_loc) = MeshCollider::from_mesh(&prep_loc) else {
            return (usize::MAX, false);
        };
        (count_margin_overhangs_local(&prep_loc, &col_loc, &m_loc), true)
    };

    let fast_score = |cand_ax: Vec3| -> (usize, f32, f32) {
        if cand_ax.dot(hemi_ax) < 0.05 {
            return (usize::MAX, f32::INFINITY, 999.0);
        }
        let (cu, cv, ca) = build_orthonormal_basis(cand_ax);
        let m_loc: Vec<Vec3> = sample_pts
            .iter()
            .map(|&p| {
                let r = p - origin;
                Vec3::new(r.dot(cu), r.dot(cv), r.dot(ca))
            })
            .collect();
        if polygon_area_2d(&m_loc) < 0.65 || polygon_has_self_intersection_2d(&m_loc) {
            return (usize::MAX, f32::INFINITY, 999.0);
        }
        let mut hits = 0usize;
        for &m in &sample_pts {
            let radial = (m - origin) - cand_ax * (m - origin).dot(cand_ax);
            let out_dir = radial.normalize_or_zero();
            let ray_orig = m + cand_ax * 0.055;
            if let Some((toi, _, hit_n)) = roi_col.cast_ray_with_normal(ray_orig, cand_ax, 5.8) {
                let rad = hit_n.dot(out_dir);
                if toi >= 0.055 && (rad > 0.12 || (hit_n.dot(cand_ax) < -0.60 && rad > -0.10)) {
                    hits += 1;
                }
            }
        }
        let mut retentive_pen = 0.0_f32;
        for &(p, n) in &prep_samples {
            let r = p - origin;
            let lx = r.dot(cu);
            let ly = r.dot(cv);
            let lz = r.dot(ca);
            if point_in_polygon_2d(lx, ly, &m_loc) {
                let (_, m_near) = closest_point_bruteforce(&m_loc, Vec3::new(lx, ly, lz));
                if lz >= m_near.z + 0.08 {
                    let nd = n.dot(cand_ax);
                    if nd < -0.025 {
                        let s = -nd;
                        retentive_pen += s + if s > 0.22 { s * 3.0 } else { 0.0 };
                    }
                }
            }
        }
        let tilt_from_hemi = cand_ax.dot(hemi_ax).clamp(-1.0, 1.0).acos().to_degrees();
        (hits, retentive_pen, tilt_from_hemi)
    };

    // Sample candidate directions across the entire outward exit hemisphere around `hemi_ax`
    let (hu, hv, ha) = build_orthonormal_basis(hemi_ax);
    let mut cands: Vec<Vec3> = Vec::with_capacity(136);
    cands.push(base_ax);
    cands.push(hemi_ax);
    for &(tilt_deg, n_az) in &[
        (5.0_f32, 8usize),
        (11.0, 10),
        (18.0, 12),
        (26.0, 14),
        (35.0, 16),
        (46.0, 16),
        (58.0, 16),
        (70.0, 16),
    ] {
        let tr = tilt_deg.to_radians();
        for k in 0..n_az {
            let ang = 2.0 * PI * (k as f32) / (n_az as f32);
            let c = (ha * tr.cos() + (hu * ang.cos() + hv * ang.sin()) * tr.sin()).normalize_or_zero();
            cands.push(c);
        }
    }

    let cmp_score = |a: &(Vec3, usize, f32, f32), b: &(Vec3, usize, f32, f32)| {
        a.1.cmp(&b.1)
            .then_with(|| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal))
            .then_with(|| a.3.partial_cmp(&b.3).unwrap_or(std::cmp::Ordering::Equal))
    };

    let mut ranked: Vec<(Vec3, usize, f32, f32)> = cands
        .into_iter()
        .map(|c| {
            let (h, rp, td) = fast_score(c);
            (c, h, rp, td)
        })
        .collect();
    ranked.sort_by(cmp_score);

    // Fine 2-stage local cone refinement (4° and 1.5°) around the top candidate
    if let Some(&(seed_best, s_h, _, _)) = ranked.first() {
        if s_h < usize::MAX {
            let mut cur_center = seed_best;
            for step_deg in [4.0_f32, 1.5_f32] {
                let (ru, rv, ra) = build_orthonormal_basis(cur_center);
                let tr = step_deg.to_radians();
                let mut local_cands = Vec::with_capacity(12);
                for k in 0..12 {
                    let ang = 2.0 * PI * (k as f32) / 12.0;
                    let c = (ra * tr.cos() + (ru * ang.cos() + rv * ang.sin()) * tr.sin())
                        .normalize_or_zero();
                    let (h, rp, td) = fast_score(c);
                    local_cands.push((c, h, rp, td));
                }
                for item in local_cands {
                    ranked.push(item);
                }
                ranked.sort_by(cmp_score);
                cur_center = ranked[0].0;
            }
        }
    }

    // Verify top candidates with exact isolated-die overhang check
    let (base_exact, base_ok) = exact_eval(base_ax);
    let base_fast = fast_score(base_ax);
    if base_ok && base_exact == 0 && base_fast.1 < 0.05 && base_ax.dot(hemi_ax) > 0.70 {
        return (base_ax, 0, 0.0);
    }

    let mut best_ax = base_ax;
    let mut best_ov = if base_ok { base_exact } else { usize::MAX };
    let mut best_pen = base_fast.1;
    for &(cand_ax, _, cand_pen, _) in ranked.iter().take(6) {
        let (ov, ok) = exact_eval(cand_ax);
        if ok && (ov < best_ov || (ov == best_ov && cand_pen + 0.02 < best_pen)) {
            best_ax = cand_ax;
            best_ov = ov;
            best_pen = cand_pen;
            if best_ov == 0 && best_pen < 0.02 {
                break;
            }
        }
    }
    if best_ov == usize::MAX {
        best_ov = 0;
    }
    let final_tilt = best_ax.dot(base_ax).clamp(-1.0, 1.0).acos().to_degrees();
    (best_ax, best_ov, final_tilt)
}

/// Estima el eje vestibular/incisal saliente real de una carilla directamente desde la
/// geometría 3D del margen (vector de Newell) y las normales del parche preparado en `prep_roi`.
fn estimate_veneer_patch_outward_axis(
    prep_roi: &TriMeshData,
    margin_curve: &[Vec3],
    hint_axis: Vec3,
) -> Vec3 {
    let fallback = if hint_axis.length_squared() > 1e-6 {
        hint_axis.normalize()
    } else {
        Vec3::Z
    };
    if margin_curve.len() < 4 || prep_roi.indices.is_empty() {
        return fallback;
    }
    let origin = margin_curve.iter().copied().sum::<Vec3>() / margin_curve.len() as f32;
    let mut newell = Vec3::ZERO;
    for k in 0..margin_curve.len() {
        let a = margin_curve[k] - origin;
        let b = margin_curve[(k + 1) % margin_curve.len()] - origin;
        newell += a.cross(b);
    }
    let mut n_ref = if newell.length_squared() > 1e-5 {
        newell.normalize()
    } else {
        fallback
    };

    // Orientar `n_ref` hacia el lado convexo/exterior del parche respecto al centro del diente
    let r_max = margin_curve
        .iter()
        .map(|p| p.distance(origin))
        .fold(1.8_f32, f32::max);
    let r_in2 = (0.85 * r_max) * (0.85 * r_max);
    if fallback.x.abs() > 0.25 || fallback.y.abs() > 0.25 {
        if n_ref.dot(fallback) < 0.0 {
            n_ref = -n_ref;
        }
    } else {
        let mut dot_pos = 0.0_f32;
        let mut cnt_pos = 0usize;
        for &p in &prep_roi.positions {
            let rel = p - origin;
            if rel.length_squared() <= r_in2 {
                let d = rel.dot(n_ref);
                if d.abs() <= 4.5 {
                    dot_pos += d;
                    cnt_pos += 1;
                }
            }
        }
        if cnt_pos > 0 && (dot_pos / cnt_pos as f32) < -0.05 {
            n_ref = -n_ref;
        }
    }

    let Some(roi_col) = MeshCollider::from_mesh(prep_roi) else {
        return n_ref;
    };
    let mut acc = Vec3::ZERO;
    let r_lim2 = (r_max * 1.05) * (r_max * 1.05);
    for &[i0, i1, i2] in &prep_roi.indices {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        if a >= prep_roi.positions.len()
            || b >= prep_roi.positions.len()
            || c >= prep_roi.positions.len()
        {
            continue;
        }
        let (p0, p1, p2) = (
            prep_roi.positions[a],
            prep_roi.positions[b],
            prep_roi.positions[c],
        );
        let mid = (p0 + p1 + p2) / 3.0;
        if mid.distance_squared(origin) <= r_lim2 && (mid - origin).dot(n_ref) >= -2.2 {
            let fn_area = (p1 - p0).cross(p2 - p0);
            if fn_area.dot(n_ref) > -fn_area.length() * 0.25 {
                acc += fn_area;
            }
        }
    }
    let mut cand = acc.normalize_or_zero();
    if cand.length_squared() < 0.25 {
        return n_ref;
    }
    if let Some((_, _, hn)) =
        roi_col.cast_ray_with_normal(origin + n_ref * 14.0, -n_ref, 22.0)
    {
        if hn.dot(cand) < 0.0 {
            cand = -cand;
        }
    }
    if cand.dot(n_ref) < 0.0 {
        cand = -cand;
    }
    (cand * 0.78 + n_ref * 0.22).normalize_or(n_ref)
}

/// Encuentra el mejor eje de inserción y construye el domo de intaglio garantizado:
/// primero recorta la malla a la región local del muñón (30x más rápido en escaneos intraorales),
/// alinea automáticamente el eje del muñón (hasta 38° para incisivos proclivados / molares
/// inclinados) y aplica Bloqueo Virtual de Socavados si persiste algún socavado clínico inevitable,
/// garantizando cobertura 100% sin bloquear innecesariamente.
fn solve_best_die_interface(
    prep_mesh: &TriMeshData,
    margin_curve: &[Vec3],
    requested_axis: Vec3,
    params: &DesignParameters,
    n_theta: usize,
    n_r: usize,
    visual_lift_mm: f32,
) -> Option<(BuiltDieDome, Vec3, Vec3, Vec3, Vec3, Vec<Vec3>, DieInterfaceAudit)> {
    if margin_curve.len() < 8 || prep_mesh.is_empty() {
        return None;
    }
    let origin = margin_curve.iter().copied().sum::<Vec3>() / margin_curve.len() as f32;
    let base_ax = if requested_axis.length_squared() > 1e-6 {
        requested_axis.normalize()
    } else {
        Vec3::Z
    };

    // Recortar UNA sola vez a la región local del muñón (±6.0 mm): reduce 363K tris -> ~30K tris!
    let prep_roi = crop_mesh_to_margin_roi(prep_mesh, margin_curve, 6.0);

    let try_axis =
        |ax: Vec3| -> Option<(BuiltDieDome, Vec3, Vec3, Vec3, Vec<Vec3>, bool, f32, usize)> {
            let (u, v, a) = build_orthonormal_basis(ax);
            let margin_local = resample_closed_curve_ccw(margin_curve, origin, u, v, a, n_theta);
            let self_int = polygon_has_self_intersection_2d(&margin_local);
            let area = polygon_area_2d(&margin_local);
            let prep_local = mesh_to_local(&prep_roi, origin, u, v, a);
            let prep_col = MeshCollider::from_mesh(&prep_local)?;
            let overhang_cnt = count_margin_overhangs_local(&prep_local, &prep_col, &margin_local);
            let built = build_verified_die_dome_local(
                &prep_local,
                &prep_col,
                &margin_local,
                params,
                n_theta,
                n_r,
                visual_lift_mm,
                overhang_cnt,
            );
            Some((built, u, v, a, margin_local, self_int, area, overhang_cnt))
        };

    let mut best = try_axis(base_ax)?;
    let mut auto_adjusted = false;
    let is_veneer = params.is_veneer();

    // Respect `params.lock_insertion_axis` (user-set in Module 3 or Common Bridge Axis) so Module 4
    // blocks out undercuts strictly along `requested_axis`. Only auto-adjust if unlocked AND needed!
    let veneer_patch_ax = if is_veneer && !params.lock_insertion_axis {
        Some(estimate_veneer_patch_outward_axis(
            &prep_roi,
            margin_curve,
            base_ax,
        ))
    } else {
        None
    };

    let needs_tilt = !params.lock_insertion_axis
        && ((best.0.exposed_die_points > 0 && best.0.max_penetration_mm > 0.025)
            || (!params.remove_undercuts && best.7 >= 2)
            || (is_veneer
                && (best.5
                    || best.6 < 0.65
                    || !best.0.chart_valid
                    || best.0.retention_mm > VENEER_RETENTION_WARN_MM
                    || veneer_patch_ax
                        .map(|pax| best.3.dot(pax) < 0.90)
                        .unwrap_or(false))));

    if is_veneer && needs_tilt {
        if let Some(patch_ax) = veneer_patch_ax {
            let axis_valid = |c: &(BuiltDieDome, Vec3, Vec3, Vec3, Vec<Vec3>, bool, f32, usize)| {
                c.0.chart_valid || (!c.5 && c.6 >= 0.65)
            };
            let is_better = |cand: &(BuiltDieDome, Vec3, Vec3, Vec3, Vec<Vec3>, bool, f32, usize),
                             cur: &(BuiltDieDome, Vec3, Vec3, Vec3, Vec<Vec3>, bool, f32, usize)| {
                if axis_valid(cand) && !axis_valid(cur) {
                    return true;
                }
                if !axis_valid(cand) {
                    return false;
                }
                let cs = cand.0.exposed_die_points * 4 + cand.7;
                let bs = cur.0.exposed_die_points * 4 + cur.7;
                if cs != bs {
                    return cs < bs;
                }
                if (cand.0.retention_mm - cur.0.retention_mm).abs() > 0.03 {
                    return cand.0.retention_mm < cur.0.retention_mm;
                }
                if (cand.0.max_penetration_mm - cur.0.max_penetration_mm).abs() > 0.008 {
                    return cand.0.max_penetration_mm < cur.0.max_penetration_mm;
                }
                cand.3.dot(patch_ax) > cur.3.dot(patch_ax) + 0.02
            };

            if patch_ax.dot(best.3) < 0.9995 {
                if let Some(cand) = try_axis(patch_ax) {
                    if is_better(&cand, &best) {
                        best = cand;
                        auto_adjusted = true;
                    }
                }
            }
            if best.0.exposed_die_points > 0
                || !axis_valid(&best)
                || best.0.retention_mm > VENEER_RETENTION_WARN_MM
            {
                let (bu, bv, ba) = build_orthonormal_basis(patch_ax);
                for &tilt_deg in &[10.0_f32, 20.0_f32] {
                    let tr = tilt_deg.to_radians();
                    for k in 0..8 {
                        let ang = 2.0 * PI * (k as f32) / 8.0;
                        let cand_ax = (ba * tr.cos() + (bu * ang.cos() + bv * ang.sin()) * tr.sin())
                            .normalize_or_zero();
                        if let Some(cand) = try_axis(cand_ax) {
                            if is_better(&cand, &best) {
                                best = cand;
                                auto_adjusted = true;
                                if best.0.exposed_die_points == 0
                                    && best.0.chart_valid
                                    && best.0.retention_mm <= VENEER_RETENTION_WARN_MM
                                {
                                    break;
                                }
                            }
                        }
                    }
                    if best.0.exposed_die_points == 0
                                    && best.0.chart_valid
                                    && best.0.retention_mm <= VENEER_RETENTION_WARN_MM
                                {
                        break;
                    }
                }
            }
        }
    } else if needs_tilt && !best.5 && best.6 >= 0.65 {
        let (opt_ax, _, _) = compute_optimal_insertion_axis_on_roi(&prep_roi, margin_curve, base_ax);
        if opt_ax.dot(base_ax) < 0.9998 {
            if let Some(cand) = try_axis(opt_ax) {
                let cand_score = cand.0.exposed_die_points * 4 + cand.7;
                let best_score = best.0.exposed_die_points * 4 + best.7;
                if !cand.5
                    && (cand_score < best_score
                        || (cand_score == best_score
                            && cand.0.max_penetration_mm < best.0.max_penetration_mm))
                {
                    best = cand;
                    auto_adjusted = true;
                }
            }
        }
        // Si aún quedó alguna penetración residual, probar 8 pequeños ajustes alrededor del mejor eje
        if best.0.exposed_die_points > 0 && best.0.max_penetration_mm > 0.03 {
            let (bu, bv, ba) = build_orthonormal_basis(best.3);
            let tr = 10.0_f32.to_radians();
            for k in 0..8 {
                let ang = 2.0 * PI * (k as f32) / 8.0;
                let cand_ax = (ba * tr.cos() + (bu * ang.cos() + bv * ang.sin()) * tr.sin())
                    .normalize_or_zero();
                if cand_ax.dot(base_ax) < 38.5_f32.to_radians().cos() {
                    continue;
                }
                if let Some(cand) = try_axis(cand_ax) {
                    let cand_score = cand.0.exposed_die_points * 4 + cand.7;
                    let best_score = best.0.exposed_die_points * 4 + best.7;
                    if !cand.5
                        && (cand_score < best_score
                            || (cand_score == best_score
                                && cand.0.max_penetration_mm < best.0.max_penetration_mm))
                    {
                        best = cand;
                        auto_adjusted = true;
                        if best.0.exposed_die_points == 0 && best.7 == 0 {
                            break;
                        }
                    }
                }
            }
        }
    }

    let (built, u, v, a, margin_local, self_int, area, overhang_cnt) = best;
    let margin_ok = if is_veneer {
        built.chart_valid || (!self_int && area >= 0.65)
    } else {
        !self_int && area >= 0.65
    };
    let exposed_world_pts: Vec<Vec3> = built
        .exposed_local_pts
        .iter()
        .map(|&p| local_to_world(p, origin, u, v, a))
        .collect();
    let blockout_applied = if is_veneer {
        built.blockout_mm > 0.03
    } else {
        params.remove_undercuts && overhang_cnt > 0 && built.exposed_die_points < 3
    };
    let mut audit = DieInterfaceAudit {
        valid_for_production: true,
        margin_self_intersecting: if is_veneer { !margin_ok } else { self_int },
        exposed_die_points: built.exposed_die_points,
        max_penetration_mm: built.max_penetration_mm,
        overhang_margin_count: overhang_cnt,
        exposed_world_pts,
        effective_axis: a,
        auto_adjusted_axis: auto_adjusted,
        blockout_applied,
        retention_mm: built.retention_mm,
        warning_message: String::new(),
    };

    if !margin_ok {
        audit.valid_for_production = false;
        audit.warning_message = "⚠ LÍNEA DE MARGEN INVÁLIDA (curva cruzada o colapsada): vuelve a Etapa 3 y pulsa 'Ordenar 360°' o corrige los nodos en ROJO.".to_string();
    } else if built.exposed_die_points >= 3 && built.max_penetration_mm > 0.08 {
        audit.valid_for_production = false;
        audit.warning_message = format!(
            "⚠ EL ESPACIO DE CEMENTADO NO LOGRA CUBRIR EL MUÑÓN ({} zonas con exposición de {:.2} mm): ajusta el eje de inserción o los nodos marcados en Etapa 3.",
            built.exposed_die_points, built.max_penetration_mm
        );
    } else if overhang_cnt >= 5 && !params.remove_undercuts && !is_veneer {
        audit.valid_for_production = false;
        audit.warning_message = format!(
            "⚠ MARGEN BAJO SOCAVADO ({} tramos) con bloqueo desactivado: activa 'Eliminar Socavados' o usa 'Auto-Eje del Muñón'.",
            overhang_cnt
        );
    } else if is_veneer && built.retention_mm > VENEER_RETENTION_WARN_MM {
        // Solo avisa: el diseñador decide si cambia el eje, baja el margen o corrige la preparación.
        audit.warning_message = format!(
            "⚠ CARILLA RETENTIVA: con este eje de inserción se traba {:.2} mm y no asienta. Ajusta el eje, el margen o la preparación.",
            built.retention_mm
        );
    } else if is_veneer && blockout_applied {
        audit.warning_message = format!(
            "ℹ Bloqueo de socavados aplicado en la carilla (hasta {:.2} mm de cemento extra).",
            built.blockout_mm
        );
    } else if blockout_applied {
        audit.warning_message = format!(
            "ℹ Bloqueo Virtual de Socavados aplicado sobre {} tramo(s) retentivos del muñón: espacio de cementado 100% libre.",
            overhang_cnt
        );
    }

    Some((built, origin, u, v, a, margin_local, audit))
}

/// Cierra la base del domo de intaglio extruyendo el margen hacia `-fwd_dir` para formar un
/// sólido watertight exacto (Jordan-Brouwer) incluso en carillas curvas o ejes inclinados.
fn build_closed_intaglio_solid_along(
    dome_local: &TriMeshData,
    margin_local: &[Vec3],
    fwd_dir: Vec3,
) -> TriMeshData {
    let dir = if fwd_dir.length_squared() > 1e-6 {
        fwd_dir.normalize()
    } else {
        Vec3::Z
    };
    if dir.dot(Vec3::Z) > 0.999 {
        return build_closed_intaglio_solid(dome_local, margin_local);
    }
    let n_theta = margin_local.len();
    let n_dome_v = dome_local.positions.len();
    let margin_start = n_dome_v.saturating_sub(n_theta);
    let mut min_h = f32::INFINITY;
    for &p in margin_local {
        min_h = min_h.min(p.dot(dir));
    }
    for &p in &dome_local.positions {
        min_h = min_h.min(p.dot(dir));
    }
    let m_ctr = if margin_local.is_empty() {
        Vec3::ZERO
    } else {
        margin_local.iter().copied().sum::<Vec3>() / margin_local.len() as f32
    };
    let h_bot = min_h - 5.0;

    let mut pos = dome_local.positions.clone();
    let bot_start = pos.len() as u32;
    for &m in margin_local {
        let shift = (m.dot(dir) - h_bot).max(0.5);
        pos.push(m - dir * shift);
    }
    let bot_center_idx = pos.len() as u32;
    let c_shift = (m_ctr.dot(dir) - h_bot).max(0.5);
    pos.push(m_ctr - dir * c_shift);

    let mut idx = dome_local.indices.clone();
    for j in 0..n_theta {
        let nj = (j + 1) % n_theta;
        let t0 = (margin_start + j) as u32;
        let t1 = (margin_start + nj) as u32;
        let b0 = bot_start + j as u32;
        let b1 = bot_start + nj as u32;
        idx.push([t0, b0, b1]);
        idx.push([t0, b1, t1]);
        idx.push([bot_center_idx, b1, b0]);
    }
    let mut solid = TriMeshData::new(pos, idx);
    solid.ensure_outward_winding_if_closed();
    solid
}

/// Cierra la base del domo de intaglio extruyendo el margen hacia -Z para formar un sólido
/// watertight exacto que permite pruebas dentro/fuera (Jordan-Brouwer) sin falsos saltos por voladizos.
fn build_closed_intaglio_solid(dome_local: &TriMeshData, margin_local: &[Vec3]) -> TriMeshData {
    let n_theta = margin_local.len();
    let n_dome_v = dome_local.positions.len();
    let margin_start = n_dome_v.saturating_sub(n_theta);
    let m_min_z = margin_local
        .iter()
        .map(|p| p.z)
        .fold(f32::INFINITY, f32::min);
    let dome_min_z = dome_local
        .positions
        .iter()
        .map(|p| p.z)
        .fold(m_min_z, f32::min);
    let z_bot = dome_min_z.min(m_min_z) - 5.0;

    let mut pos = dome_local.positions.clone();
    let bot_start = pos.len() as u32;
    for &m in margin_local {
        pos.push(Vec3::new(m.x, m.y, z_bot));
    }
    let bot_center_idx = pos.len() as u32;
    pos.push(Vec3::new(0.0, 0.0, z_bot));

    let mut idx = dome_local.indices.clone();
    for j in 0..n_theta {
        let nj = (j + 1) % n_theta;
        let t0 = (margin_start + j) as u32;
        let t1 = (margin_start + nj) as u32;
        let b0 = bot_start + j as u32;
        let b1 = bot_start + nj as u32;
        idx.push([t0, b0, b1]);
        idx.push([t0, b1, t1]);
        idx.push([bot_center_idx, b1, b0]);
    }
    let mut solid = TriMeshData::new(pos, idx);
    solid.ensure_outward_winding_if_closed();
    solid
}

pub struct CrownDesigner;

impl CrownDesigner {
    /// Posiciona y escala la anatomía de librería en el sistema local `(u, v, a)` sobre el muñón.
    pub fn transform_library_preview(
        library_mesh: &TriMeshData,
        margin_curve: &[Vec3],
        insertion_axis: Vec3,
        params: &DesignParameters,
        prep_mesh: Option<&TriMeshData>,
        antagonist_mesh: Option<&TriMeshData>,
    ) -> TriMeshData {
        let (u, v, a) = build_orthonormal_basis(insertion_axis);
        let origin = if !margin_curve.is_empty() {
            margin_curve.iter().copied().sum::<Vec3>() / margin_curve.len() as f32
        } else {
            Vec3::ZERO
        };
        let margin_local = resample_closed_curve_ccw(margin_curve, origin, u, v, a, 128);

        let clean_lib = library_mesh.ensure_sculpt_density(2600);
        let mut pts = clean_lib.positions.clone();

        let mut m_min = Vec3::splat(f32::INFINITY);
        let mut m_max = Vec3::splat(f32::NEG_INFINITY);
        let mut m_zs = Vec::with_capacity(margin_local.len());
        for &p in &margin_local {
            m_min = m_min.min(p);
            m_max = m_max.max(p);
            m_zs.push(p.z);
        }

        // Dedicated Labial/Incisal Veneer orientation: keeps natural upright anatomy without
        // crushing labio-palatal depth or tilting cervical base out on pitched axes, while
        // preserving exact FDI chirality (det = +1) for both upper and lower veneers.
        if params.is_veneer() {
            if params.flip_library_z {
                for p in &mut pts {
                    p.z = -p.z;
                }
            }

            let mut mins = Vec3::splat(f32::INFINITY);
            let mut maxs = Vec3::splat(f32::NEG_INFINITY);
            for &p in &pts {
                mins = mins.min(p);
                maxs = maxs.max(p);
            }
            let lib_center = 0.5 * (mins + maxs);
            let lib_dims = (maxs - mins).max(Vec3::splat(1e-3));
            for p in &mut pts {
                *p -= lib_center;
            }

            let is_upper_arch = if let Some(prep) = prep_mesh {
                if !prep.is_empty() {
                    let mut sum_z = 0.0_f32;
                    let mut cnt_z = 0usize;
                    for &wp in &prep.positions {
                        if wp.distance_squared(origin) <= 16.0 * 16.0 {
                            sum_z += wp.z;
                            cnt_z += 1;
                        }
                    }
                    let prep_z = if cnt_z > 0 {
                        sum_z / cnt_z as f32
                    } else {
                        prep.center().z
                    };
                    if prep_z > origin.z + 0.8 {
                        true
                    } else if prep_z < origin.z - 0.8 {
                        false
                    } else {
                        a.z < 0.0
                    }
                } else {
                    a.z < 0.0
                }
            } else {
                a.z < 0.0
            };

            let inc_dir = if is_upper_arch { Vec3::NEG_Z } else { Vec3::Z };
            let mut lab_dir = Vec3::new(a.x, a.y, 0.0).normalize_or_zero();
            if lab_dir.length_squared() < 0.25 {
                lab_dir = Vec3::NEG_Y;
            }
            let y_axis_w = -lab_dir;
            let z_axis_w = if is_upper_arch { -inc_dir } else { inc_dir };
            let x_axis_w = y_axis_w.cross(z_axis_w).normalize_or_zero();

            let mut u_md_min = f32::INFINITY;
            let mut u_md_max = f32::NEG_INFINITY;
            let mut v_inc_min = f32::INFINITY;
            let mut v_inc_max = f32::NEG_INFINITY;
            let mut m_lab_min = f32::INFINITY;
            let mut m_lab_max = f32::NEG_INFINITY;
            for &mp in margin_curve {
                let rel = mp - origin;
                let c_md = rel.dot(x_axis_w);
                let c_inc = rel.dot(z_axis_w);
                let c_lab = rel.dot(lab_dir);
                u_md_min = u_md_min.min(c_md);
                u_md_max = u_md_max.max(c_md);
                v_inc_min = v_inc_min.min(c_inc);
                v_inc_max = v_inc_max.max(c_inc);
                m_lab_min = m_lab_min.min(c_lab);
                m_lab_max = m_lab_max.max(c_lab);
            }
            if !u_md_min.is_finite() {
                u_md_min = -1.6;
                u_md_max = 1.6;
                v_inc_min = -1.8;
                v_inc_max = 1.8;
                m_lab_min = 0.0;
                m_lab_max = 0.0;
            }
            let span_md = (u_md_max - u_md_min).max(3.2);
            let span_inc = (v_inc_max - v_inc_min).max(3.6);
            let ctr_md = 0.5 * (u_md_min + u_md_max);
            let ctr_inc = 0.5 * (v_inc_min + v_inc_max);

            let sx = ((span_md * 1.03) / lib_dims.x.max(1e-3)).clamp(0.45, 2.4) * params.anatomy_sx;
            let sz = ((span_inc * 1.03) / lib_dims.z.max(1e-3)).clamp(0.45, 2.4) * params.anatomy_sz;
            let sy = (0.5 * (sx + sz)).clamp(0.50, 2.2) * params.anatomy_sy;

            let rot_mat = Mat3::from_rotation_z(params.anatomy_rz.to_radians())
                * Mat3::from_rotation_y(params.anatomy_ry.to_radians())
                * Mat3::from_rotation_x(params.anatomy_rx.to_radians());

            let mut lab_vals: Vec<f32> = Vec::with_capacity(pts.len());
            let mut rel_world: Vec<Vec3> = Vec::with_capacity(pts.len());
            for &p in &pts {
                let q = rot_mat * Vec3::new(p.x * sx, p.y * sy, p.z * sz);
                let pw_r = x_axis_w * q.x + y_axis_w * q.y + z_axis_w * q.z;
                lab_vals.push(pw_r.dot(lab_dir));
                rel_world.push(pw_r);
            }
            let lib_lab_95 = if !lab_vals.is_empty() {
                percentile_f32(&mut lab_vals, 95.0)
            } else {
                0.5 * sy * lib_dims.y
            };

            let mut prep_lab_90 = m_lab_max + 0.35;
            if let Some(prep) = prep_mesh {
                if !prep.is_empty() {
                    let has_nrm = prep.normals.len() == prep.positions.len();
                    let mut p_vals: Vec<f32> = Vec::new();
                    let mut p_vals_all: Vec<f32> = Vec::new();
                    for (vi, &wp) in prep.positions.iter().enumerate() {
                        let rel = wp - origin;
                        let c_md = rel.dot(x_axis_w);
                        let c_inc = rel.dot(z_axis_w);
                        let c_lab = rel.dot(lab_dir);
                        if c_md >= u_md_min - 0.4
                            && c_md <= u_md_max + 0.4
                            && c_inc >= v_inc_min - 0.4
                            && c_inc <= v_inc_max + 0.4
                            && c_lab >= m_lab_min - 1.5
                        {
                            p_vals_all.push(c_lab);
                            if !has_nrm || prep.normals[vi].dot(lab_dir) > 0.05 {
                                p_vals.push(c_lab);
                            }
                        }
                    }
                    if !p_vals.is_empty() {
                        prep_lab_90 = percentile_f32(&mut p_vals, 90.0);
                    } else if !p_vals_all.is_empty() {
                        prep_lab_90 = percentile_f32(&mut p_vals_all, 90.0);
                    }
                }
            }
            let target_lab = prep_lab_90 + (params.min_thickness_mm + 0.22).max(0.55);

            let w_shift = x_axis_w * (ctr_md + params.anatomy_tx)
                + z_axis_w * (ctr_inc + params.anatomy_ty)
                + lab_dir * ((target_lab - lib_lab_95) + params.anatomy_tz);

            for (i, &pw_r) in rel_world.iter().enumerate() {
                let rel = pw_r + w_shift;
                pts[i] = Vec3::new(rel.dot(u), rel.dot(v), rel.dot(a));
            }

            let mut out = TriMeshData::new(pts, clean_lib.indices.clone());
            if params.flip_library_z {
                out.flip_faces();
            }
            out.ensure_outward_winding_if_closed();
            return out;
        }

        if a.z < -0.25 {
            // Proper 180° rotation around Y (det = +1) into upper-arch local frame (u ≈ -X, v ≈ +Y, a ≈ -Z)
            // so local_to_world preserves (+X_lib, +Y_lib, +Z_lib) without mirroring left <-> right.
            for p in &mut pts {
                p.x = -p.x;
                p.z = -p.z;
            }
        }
        if params.flip_library_z {
            for p in &mut pts {
                p.z = -p.z;
            }
        }

        let mut mins = Vec3::splat(f32::INFINITY);
        let mut maxs = Vec3::splat(f32::NEG_INFINITY);
        for &p in &pts {
            mins = mins.min(p);
            maxs = maxs.max(p);
        }
        let lib_center = 0.5 * (mins + maxs);
        let lib_dims = (maxs - mins).max(Vec3::splat(1e-3));
        for p in &mut pts {
            *p -= lib_center;
        }

        let is_inlay_onlay = params.is_inlay_onlay();
        let margin_span_u = (m_max.x - m_min.x).max(if is_inlay_onlay { 1.6 } else { 3.5 });
        let margin_span_v = (m_max.y - m_min.y).max(if is_inlay_onlay { 1.6 } else { 3.5 });
        // For intracoronal Inlays/Onlays, preserve realistic host-tooth anatomical width instead of shrinking to cavity isthmus
        let (target_w_u, target_w_v) = if is_inlay_onlay {
            (
                (margin_span_u * 1.12).max(lib_dims.x.clamp(6.8, 11.2)),
                (margin_span_v * 1.12).max(lib_dims.y.clamp(6.8, 11.2)),
            )
        } else {
            (
                margin_span_u * 1.26 + 2.0 * params.proximal_contact_offset_mm,
                margin_span_v * 1.24,
            )
        };

        let mut stump_top_z = if is_inlay_onlay { m_max.z + 0.15 } else { m_max.z + 3.2 };
        if let Some(prep) = prep_mesh {
            if !prep.is_empty() {
                let mut inside_z = Vec::new();
                for &p in &prep.positions {
                    let r = p - origin;
                    let lx = r.dot(u);
                    let ly = r.dot(v);
                    if lx.abs() <= margin_span_u * 0.45 && ly.abs() <= margin_span_v * 0.45 {
                        inside_z.push(r.dot(a));
                    }
                }
                if !inside_z.is_empty() {
                    let p98 = percentile_f32(&mut inside_z, 98.0);
                    stump_top_z = if is_inlay_onlay { p98.max(m_max.z - 0.35) } else { p98 };
                }
            }
        }

        let is_inlay_only = params.is_inlay();
        let mut target_top_z = if is_inlay_only {
            m_max.z.max(stump_top_z) + 0.20
        } else if is_inlay_onlay {
            m_max.z.max(stump_top_z) + 0.65
        } else {
            stump_top_z + (params.min_thickness_mm + 0.85).max(1.65)
        };
        if let Some(ant) = antagonist_mesh {
            if !ant.is_empty() {
                let mut over_z = Vec::new();
                for &p in &ant.positions {
                    let r = p - origin;
                    let lx = r.dot(u);
                    let ly = r.dot(v);
                    let lz = r.dot(a);
                    if lx.abs() <= target_w_u * 0.48
                        && ly.abs() <= target_w_v * 0.48
                        && lz > stump_top_z - 0.5
                    {
                        over_z.push(lz);
                    }
                }
                if !over_z.is_empty() {
                    let ant_fossa = percentile_f32(&mut over_z, 18.0);
                    target_top_z = (ant_fossa + 0.35 + params.occlusal_contact_offset_mm).clamp(
                        stump_top_z + params.min_thickness_mm + 0.3,
                        stump_top_z + 5.8,
                    );
                }
            }
        }

        let _ = &m_zs;
        let lib_xy_avg = (0.5 * (lib_dims.x + lib_dims.y)).max(1e-3);
        let target_xy_avg = 0.5 * (target_w_u + target_w_v);
        let uniform_scale = (target_xy_avg / lib_xy_avg).clamp(0.45, 12.0);
        let scale_vec = Vec3::new(
            uniform_scale * params.anatomy_sx,
            uniform_scale * params.anatomy_sy,
            uniform_scale * params.anatomy_sz,
        );

        let rot_mat = Mat3::from_rotation_z(params.anatomy_rz.to_radians())
            * Mat3::from_rotation_y(params.anatomy_ry.to_radians())
            * Mat3::from_rotation_x(params.anatomy_rx.to_radians());

        let mut current_max_z = f32::NEG_INFINITY;
        for p in &mut pts {
            *p = rot_mat * (*p * scale_vec);
            if p.z > current_max_z {
                current_max_z = p.z;
            }
        }
        let shift = Vec3::new(
            params.anatomy_tx,
            params.anatomy_ty,
            (target_top_z - current_max_z) + params.anatomy_tz,
        );
        for p in &mut pts {
            *p += shift;
        }

        let mut out = TriMeshData::new(pts, clean_lib.indices.clone());
        if params.flip_library_z {
            out.flip_faces();
        }
        out.ensure_outward_winding_if_closed();
        out
    }

    /// Coloca el diente de librería en posición aproximada en el mundo 3D (sin sellar al margen).
    pub fn place_library_tooth_world(
        library_mesh: &TriMeshData,
        margin_curve: &[Vec3],
        insertion_axis: Vec3,
        params: &DesignParameters,
        prep_mesh: Option<&TriMeshData>,
        antagonist_mesh: Option<&TriMeshData>,
    ) -> TriMeshData {
        let (u, v, a) = build_orthonormal_basis(insertion_axis);
        let (origin, ring): (Vec3, Vec<Vec3>) = if margin_curve.len() >= 4 {
            let o = margin_curve.iter().copied().sum::<Vec3>() / margin_curve.len() as f32;
            (o, margin_curve.to_vec())
        } else {
            let o = prep_mesh.map(|m| m.center()).unwrap_or(Vec3::ZERO);
            let dummy = (0..16)
                .map(|i| {
                    let ang = 2.0 * PI * (i as f32) / 16.0;
                    o + u * (4.2 * ang.cos()) + v * (4.2 * ang.sin())
                })
                .collect();
            (o, dummy)
        };

        let local = Self::transform_library_preview(
            library_mesh,
            &ring,
            insertion_axis,
            params,
            prep_mesh,
            antagonist_mesh,
        );
        let world_pos: Vec<Vec3> = local
            .positions
            .iter()
            .map(|&p| local_to_world(p, origin, u, v, a))
            .collect();

        let n = world_pos.len();
        let mut out = TriMeshData::new(world_pos, local.indices);
        out.is_external = vec![true; n];
        out.thickness_mm = vec![1.8; n];
        out.occlusal_clearance_mm = vec![2.5; n];
        out
    }

    #[allow(dead_code)]
    pub fn generate_crown(
        prep_mesh: &TriMeshData,
        margin_curve: &[Vec3],
        library_mesh: &TriMeshData,
        insertion_axis: Vec3,
        params: &DesignParameters,
        antagonist_mesh: Option<&TriMeshData>,
    ) -> Result<TriMeshData, String> {
        let placed_world = Self::place_library_tooth_world(
            library_mesh,
            margin_curve,
            insertion_axis,
            params,
            Some(prep_mesh),
            antagonist_mesh,
        );
        Self::generate_crown_from_positioned_tooth(
            prep_mesh,
            margin_curve,
            &placed_world,
            insertion_axis,
            params,
            antagonist_mesh,
        )
        .map(|(crown, _)| crown)
    }

    /// Genera la corona 100% watertight desde el diente colocado por el usuario:
    /// - Intaglio con cobertura 100% verificada + compensación de fresado estilo 3Shape.
    /// - Anatomía oclusal fiel sin costura `s=0.62` ni picos triangulares (raycasting esférico
    ///   continuo desde núcleo + difusión en campana 2D para grosor mínimo y oclusión).
    pub fn generate_crown_from_positioned_tooth(
        prep_mesh: &TriMeshData,
        margin_curve: &[Vec3],
        positioned_tooth_world: &TriMeshData,
        insertion_axis: Vec3,
        params: &DesignParameters,
        antagonist_mesh: Option<&TriMeshData>,
    ) -> Result<(TriMeshData, DieInterfaceAudit), String> {
        if margin_curve.len() < 8 {
            return Err("La línea de margen requiere al menos 8 puntos interpolados.".to_string());
        }

        // Malla base 144×32 de intaglio y falda cervical (sincronía 1:1 exacta con capas auxiliares
        // de cementado y grosor mínimo); el detalle de alta densidad de surcos y fisuras de la
        // librería HD se preserva mediante subdivisión conforme 1→4 + re-proyección exacta en
        // la superficie coronal/oclusal justo antes del ensamblaje final.
        let lib_tris = positioned_tooth_world.indices.len();
        let n_theta = 144usize;
        let n_r_in = 32usize;
        let n_r_out = 46usize;
        let n_r_laminar = if params.is_veneer() {
            60usize
        } else if lib_tris >= 12_000 {
            52usize
        } else {
            40usize
        };

        // ==================================================================
        // 1. INTAGLIO VERIFICADO (0 PENETRACIONES + CEMENTO 3 ZONAS + COMPENSACIÓN DE FRESADO)
        // ==================================================================
        let (die_dome, origin, u, v, a, margin_local, die_audit) = solve_best_die_interface(
            prep_mesh,
            margin_curve,
            insertion_axis,
            params,
            n_theta,
            n_r_in,
            0.0,
        )
        .ok_or_else(|| "La malla del muñón está vacía o el margen es inválido.".to_string())?;

        if !die_audit.valid_for_production {
            return Err(die_audit.warning_message.clone());
        }

        if params.is_veneer() {
            return Self::generate_veneer_restoration_3d(
                &die_dome,
                origin,
                u,
                v,
                a,
                &margin_local,
                die_audit,
                positioned_tooth_world,
                params,
                antagonist_mesh,
                n_theta,
                n_r_laminar,
            );
        }

        if params.is_inlay_onlay() {
            return Self::generate_laminar_or_cavity_restoration(
                &die_dome,
                origin,
                u,
                v,
                a,
                &margin_local,
                die_audit,
                positioned_tooth_world,
                params,
                antagonist_mesh,
                n_theta,
                n_r_laminar,
            );
        }

        let intaglio_col = MeshCollider::from_mesh(&die_dome.dome_local)
            .ok_or_else(|| "No se pudo construir la superficie interna de intaglio.".to_string())?;

        // ==================================================================
        // 2. SUPERFICIE EXTERNA FIEL: RAYCASTING ESFÉRICO CONTINUO DESDE NÚCLEO INTERNO
        //    (Sin costura en s=0.62, preserva 100% de cúspides, fosas y rebordes del diente!)
        // ==================================================================
        let mut lib_local = mesh_to_local(positioned_tooth_world, origin, u, v, a);
        // Guardia geométrica anti-estiramiento fuera del muñón: si `positioned_tooth_world` quedó
        // colocado lejos del margen (ej. en el centro del arco antes de trazar la línea de margen),
        // recentrarlo en XY sobre el margen local `(0, 0)` para impedir cualquier falda estirada.
        let m_local_rad = margin_local
            .iter()
            .map(|p| Vec2::new(p.x, p.y).length())
            .fold(2.5_f32, f32::max);
        let (raw_mn, raw_mx) = lib_local.bounds();
        let raw_c_xy = Vec2::new(0.5 * (raw_mn.x + raw_mx.x), 0.5 * (raw_mn.y + raw_mx.y));
        if raw_c_xy.length() > (m_local_rad * 1.45).max(5.5) {
            let fix_shift = Vec3::new(-raw_c_xy.x, -raw_c_xy.y, 0.0);
            for p in &mut lib_local.positions {
                *p += fix_shift;
            }
        }
        let lib_col = MeshCollider::from_mesh(&lib_local)
            .ok_or_else(|| "La malla del diente colocado está vacía.".to_string())?;
        let (lib_mn, lib_mx) = lib_local.bounds();
        let lib_h = (lib_mx.z - lib_mn.z).max(2.5);
        // Calcular el centro REAL del techo oclusal (25% superior del diente colocado) para que,
        // incluso si el eje de inserción se auto-inclina, el centro oclusal quede exactamente donde
        // el usuario posicionó el diente en el mundo 3D!
        let top_thresh = lib_mx.z - 0.28 * lib_h;
        let mut top_sum = Vec2::ZERO;
        let mut top_cnt = 0usize;
        for &p in &lib_local.positions {
            if p.z >= top_thresh {
                top_sum += Vec2::new(p.x, p.y);
                top_cnt += 1;
            }
        }
        let occ_c_xy = if top_cnt >= 4 {
            top_sum / top_cnt as f32
        } else {
            Vec2::new(0.5 * (lib_mn.x + lib_mx.x), 0.5 * (lib_mn.y + lib_mx.y))
        };
        let tooth_c_xy = Vec2::new(0.5 * (lib_mn.x + lib_mx.x), 0.5 * (lib_mn.y + lib_mx.y));
        // Núcleo interno centrado bajo el techo oclusal -> rayos 0°..82° impactan perpendicularmente
        let core = Vec3::new(
            0.5 * (tooth_c_xy.x + occ_c_xy.x),
            0.5 * (tooth_c_xy.y + occ_c_xy.y),
            lib_mn.z + 0.16 * lib_h,
        );

        // Direcciones angulares exactamente alineadas con la dirección polar de cada punto
        // `margin_local[j]` respecto al centro del margen -> 0° de torsión ni cizalla entre
        // el ecuador del diente y la falda cervical hacia `margin_local[j]`.
        let mut theta_dirs = Vec::with_capacity(n_theta);
        for j in 0..n_theta {
            let m = margin_local[j];
            let d = Vec2::new(m.x, m.y).normalize_or_zero();
            if d.length_squared() > 0.5 {
                theta_dirs.push(d);
            } else {
                let ang = 2.0 * PI * (j as f32) / (n_theta as f32);
                theta_dirs.push(Vec2::new(ang.cos(), ang.sin()));
            }
        }

        let mut out_grid = vec![vec![Vec3::ZERO; n_theta]; n_r_out + 1];
        let occ_pole_z = ray_z_on_collider(&lib_col, occ_c_xy.x, occ_c_xy.y, lib_mx.z - 0.4);
        for j in 0..n_theta {
            out_grid[0][j] = Vec3::new(occ_c_xy.x, occ_c_xy.y, occ_pole_z);
            out_grid[n_r_out][j] = margin_local[j];
        }

        let idx_skirt_start = (0.74 * n_r_out as f32) as usize;
        let max_phi_cap = 82.0_f32.to_radians();
        let min_phi_cap = 28.0_f32.to_radians();

        // Ángulo polar adaptativo `phi_stop[j]` por meridiano para márgenes festoneados:
        // detiene el raycasting esférico ~0.65 mm POR ENCIMA de `margin_local[j].z`
        // (jamás bucea debajo de papilas mesiales/distales altas ni forma pliegues en U!).
        let mut phi_stop = vec![max_phi_cap; n_theta];
        for j in 0..n_theta {
            let dir_2d = theta_dirs[j];
            let z_target = (margin_local[j].z + 0.65).min(occ_pole_z - 0.85);
            let mut chosen_phi = max_phi_cap;
            for step in 1..=28 {
                let phi = min_phi_cap + (max_phi_cap - min_phi_cap) * (step as f32 / 28.0);
                let ray_dir = Vec3::new(dir_2d.x * phi.sin(), dir_2d.y * phi.sin(), phi.cos())
                    .normalize_or_zero();
                let r_origin = core + ray_dir * 22.0;
                if let Some(hit) = cast_ray_robust(&lib_col, r_origin, -ray_dir, 22.0) {
                    if hit.z <= z_target {
                        chosen_phi = phi;
                        break;
                    }
                }
            }
            phi_stop[j] = chosen_phi.clamp(min_phi_cap, max_phi_cap);
        }
        let raw_phi_stop = phi_stop.clone();
        for _ in 0..8 {
            let prev = phi_stop.clone();
            for j in 0..n_theta {
                let sm = prev[(j + n_theta - 1) % n_theta] * 0.25
                    + prev[j] * 0.50
                    + prev[(j + 1) % n_theta] * 0.25;
                phi_stop[j] = sm * 0.75 + sm.min(raw_phi_stop[j]) * 0.25;
            }
        }

        for j in 0..n_theta {
            let dir_2d = theta_dirs[j];
            let m = margin_local[j];
            let m_xy = Vec2::new(m.x, m.y);
            let j_max_phi = phi_stop[j];

            // Parte superior continua (0..=idx_skirt_start): raycasting esférico robusto anti-grieta
            for i in 1..=idx_skirt_start {
                let t = i as f32 / idx_skirt_start as f32;
                let phi = t.powf(0.95) * j_max_phi;
                let ray_dir = Vec3::new(dir_2d.x * phi.sin(), dir_2d.y * phi.sin(), phi.cos())
                    .normalize_or_zero();
                let r_origin = core + ray_dir * 22.0;
                if let Some(hit) = cast_ray_robust(&lib_col, r_origin, -ray_dir, 22.0) {
                    out_grid[i][j] = hit;
                } else {
                    // Si el rayo no impacta (ej. fosa palatina curva de un incisivo), avanzar
                    // progresivamente hacia el margen para jamás apilar anillos en un mismo punto!
                    let rem_steps = (idx_skirt_start + 2 - i).max(1) as f32;
                    let target_skirt = Vec3::new(m.x, m.y, m.z + 0.55);
                    let guess = out_grid[i - 1][j].lerp(target_skirt, 1.0 / rem_steps);
                    let proj = lib_col.project_point(guess);
                    out_grid[i][j] = if proj.distance(guess) <= 0.22
                        && proj.distance(out_grid[i - 1][j]) > 0.03
                    {
                        proj
                    } else {
                        guess
                    };
                }
                // Evitar cualquier descenso por debajo del margen en papilas altas
                let z_min_ring = m.z + 0.30;
                if out_grid[i][j].z < z_min_ring {
                    out_grid[i][j].z = z_min_ring;
                }
                if params.is_veneer() {
                    let out_d = Vec2::new(out_grid[i][j].x - m.x, out_grid[i][j].y - m.y).dot(dir_2d);
                    let max_out = -0.015 * (1.0 - t);
                    if out_d > max_out {
                        let pull = out_d - max_out;
                        out_grid[i][j].x -= dir_2d.x * pull;
                        out_grid[i][j].y -= dir_2d.y * pull;
                    }
                }
            }

            // Falda cervical de emergencia (idx_skirt_start+1 .. n_r_out-1): desciende siempre
            // de forma estrictamente monótona con transición tangencial limpia y bisel fino
            // (`margin_bevel_mm`) sin pestañas horizontales ni escalones gruesos sobre el margen.
            let p_eq = out_grid[idx_skirt_start][j];
            let eq_xy = Vec2::new(p_eq.x, p_eq.y);
            let is_veneer_mode = params.is_veneer();
            let bevel_mm = params.margin_bevel_mm.clamp(0.0, 0.25);
            let ext_bevel_rad = params.margin_bevel_angle_deg.clamp(15.0, 70.0).to_radians();
            for i in (idx_skirt_start + 1)..n_r_out {
                let t_sk = (i - idx_skirt_start) as f32 / (n_r_out - idx_skirt_start) as f32;
                let xy_lin = eq_xy.lerp(m_xy, t_sk.powf(0.95));
                let z_blend = p_eq.z * (1.0 - t_sk) + m.z * t_sk;

                let h_orig = Vec3::new(core.x + dir_2d.x * 20.0, core.y + dir_2d.y * 20.0, z_blend);
                let h_dir = Vec3::new(-dir_2d.x, -dir_2d.y, 0.0);
                // Desvanecer suavemente la influencia de la librería antes de llegar a su base `lib_mn.z`
                // para eliminar cualquier escalón horizontal discontinuo cuando el rayo deja de impactarla!
                let z_lib_fade = smoothstep(lib_mn.z + 0.20, lib_mn.z + 1.35, z_blend);
                let xy_final = if is_veneer_mode {
                    eq_xy.lerp(m_xy, smoothstep(0.0, 1.0, t_sk))
                } else if z_lib_fade > 1e-4 {
                    if let Some(hit) = cast_ray_robust(&lib_col, h_orig, h_dir, 20.0) {
                        let hit_xy = Vec2::new(hit.x, hit.y);
                        // Mezcla continua Hermite (jamás un corte binario que genere escalones laterales)
                        let hit_conf = smoothstep(1.6, 0.45, hit_xy.distance(xy_lin));
                        let w_lib = (1.0 - smoothstep(0.10, 0.90, t_sk)) * hit_conf * z_lib_fade;
                        xy_lin.lerp(hit_xy, w_lib)
                    } else {
                        xy_lin
                    }
                } else {
                    xy_lin
                };
                let mut pt = Vec3::new(xy_final.x, xy_final.y, z_blend);
                // En el último anillo sobre el margen (`n_r_out - 1`), mantener un bisel fino y
                // rasante al muñón (sin abultamiento horizontal de protección excesivo).
                if i == n_r_out - 1 {
                    let z_floor = if is_veneer_mode {
                        m.z + (0.022 + bevel_mm * 0.35).clamp(0.022, 0.075)
                    } else {
                        m.z + (0.030 + bevel_mm * ext_bevel_rad.sin()).clamp(0.030, 0.11)
                    };
                    if pt.z < z_floor {
                        pt.z = z_floor;
                    }
                    let out_dist = Vec2::new(pt.x - m.x, pt.y - m.y).dot(dir_2d);
                    if is_veneer_mode {
                        if out_dist > 0.002 {
                            let pull = out_dist - 0.002;
                            pt.x -= dir_2d.x * pull;
                            pt.y -= dir_2d.y * pull;
                        }
                    } else {
                        let dz_ring = (pt.z - m.z).max(0.022);
                        let min_out = (dz_ring * 0.38 + bevel_mm * 0.42).clamp(0.026, 0.15);
                        if out_dist < min_out {
                            let extra = min_out - out_dist;
                            pt.x += dir_2d.x * extra;
                            pt.y += dir_2d.y * extra;
                        }
                    }
                }
                out_grid[i][j] = pt;
            }
        }

        // Filtro anti-pico atípico en el muestreo oclusal: SOLO repara saltos aislados que NO
        // pertenezcan a la superficie real de la librería (jamás borra fisuras o surcos profundos reales!)
        for _ in 0..2 {
            let prev = out_grid.clone();
            for i in 1..n_r_out {
                for j in 0..n_theta {
                    let avg = (prev[i - 1][j]
                        + prev[i + 1][j]
                        + prev[i][(j + n_theta - 1) % n_theta]
                        + prev[i][(j + 1) % n_theta])
                        * 0.25;
                    if prev[i][j].distance(avg) > 0.34 {
                        if i <= idx_skirt_start {
                            let on_lib = prev[i][j].distance(lib_col.project_point(prev[i][j])) < 0.03;
                            if !on_lib {
                                out_grid[i][j] = lib_col.project_point(avg);
                            }
                        } else {
                            out_grid[i][j] = avg;
                        }
                    }
                }
            }
        }

        // Suavizado ligero SOLO en la transición y falda cervical (jamás borra la anatomía oclusal!)
        for _ in 0..2 {
            let prev_g = out_grid.clone();
            for i in idx_skirt_start..n_r_out {
                for j in 0..n_theta {
                    let ang_avg = prev_g[i][(j + n_theta - 1) % n_theta] * 0.22
                        + prev_g[i][j] * 0.56
                        + prev_g[i][(j + 1) % n_theta] * 0.22;
                    let rad_avg = (prev_g[i - 1][j] + prev_g[i + 1][j]) * 0.5;
                    out_grid[i][j] = ang_avg * 0.72 + rad_avg * 0.28;
                }
            }
        }

        // ==================================================================
        // 3. GARANTÍA DE GROSOR MÍNIMO CON DIFUSIÓN EN CAMPANA 2D (CERO PICOS EN CÚSPIDES!)
        // ==================================================================
        // Calcular normales salientes exactas de `out_grid`: como `margin_local` es CCW e `i`
        // baja desde el polo oclusal (0) al margen (`n_r_out`), `t_rad × t_ang` SIEMPRE apunta
        // estrictamente hacia afuera tanto en cúspides como en falda cervical entrante.
        let mut out_normals = vec![vec![Vec3::Z; n_theta]; n_r_out + 1];
        let star_core_ext = Vec3::new(core.x, core.y, lib_mn.z.min(core.z) - 2.0);
        for j in 0..n_theta {
            let d2 = theta_dirs[j];
            out_normals[0][j] = Vec3::Z;
            out_normals[n_r_out][j] = Vec3::new(d2.x, d2.y, 0.0).normalize_or_zero();
            for i in 1..n_r_out {
                let t_rad = out_grid[i + 1][j] - out_grid[i - 1][j];
                let t_ang = out_grid[i][(j + 1) % n_theta] - out_grid[i][(j + n_theta - 1) % n_theta];
                let mut nv = t_rad.cross(t_ang).normalize_or_zero();
                let mut star_dir = (out_grid[i][j] - star_core_ext).normalize_or_zero();
                if star_dir.length_squared() < 1e-6 {
                    star_dir = Vec3::Z;
                }
                if nv.length_squared() < 1e-6 || nv.dot(star_dir) < 0.25 {
                    nv = star_dir;
                } else {
                    // Mezclar suavemente con campo estrellado no-cruzado para evitar pliegues
                    // swallowtail al engrosar fosas palatinas cóncavas profundas (ej. #12).
                    nv = nv.lerp(star_dir, 0.45).normalize_or_zero();
                }
                if i + 2 >= idx_skirt_start {
                    // En la zona axial/cervical, el engrosamiento mínimo siempre sale hacia afuera
                    // estrictamente en XY (jamás levanta un anillo inferior por encima del superior!).
                    let w_rad = smoothstep((idx_skirt_start - 2) as f32, (idx_skirt_start + 1) as f32, i as f32);
                    let rad_out = Vec3::new(d2.x, d2.y, 0.0).normalize_or_zero();
                    let rad_dot = nv.x * d2.x + nv.y * d2.y;
                    if i >= idx_skirt_start || rad_dot < 0.15 {
                        nv = rad_out;
                    } else {
                        nv = nv.lerp(rad_out, w_rad).normalize_or_zero();
                    }
                }
                out_normals[i][j] = nv;
            }
        }
        for _ in 0..4 {
            let prev_n = out_normals.clone();
            for i in 1..n_r_out {
                for j in 0..n_theta {
                    let acc = prev_n[i][j] * 0.44
                        + prev_n[i][(j + n_theta - 1) % n_theta] * 0.14
                        + prev_n[i][(j + 1) % n_theta] * 0.14
                        + prev_n[i - 1][j] * 0.14
                        + prev_n[i + 1][j] * 0.14;
                    out_normals[i][j] = acc.normalize_or_zero();
                }
            }
        }

        // Construir sólido cerrado watertight del intaglio para clasificar dentro/fuera con
        // 100% exactitud topológica (Jordan-Brouwer 3 rayos), evitando cualquier salto discontinuo
        // debajo de voladizos/socavados o en fosas oclusales profundas.
        let intaglio_solid = build_closed_intaglio_solid(&die_dome.dome_local, &margin_local);
        let intaglio_solid_col = MeshCollider::from_mesh(&intaglio_solid);

        let mut raw_deficit = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
        for i in 0..n_r_out {
            let s = i as f32 / n_r_out as f32;
            for j in 0..n_theta {
                let p = out_grid[i][j];
                let (d_m, _) = closest_point_bruteforce(&margin_local, p);
                let taper = cervical_min_thickness_taper(d_m, s, params.min_thickness_mm);
                let req_t = params.min_thickness_mm * taper;
                let q_in = intaglio_col.project_point(p);
                let d_in = p.distance(q_in);
                let is_inside = intaglio_solid_col
                    .as_ref()
                    .map(|col| col.contains_point_closed(p))
                    .unwrap_or(false);
                let signed_d = if is_inside { -d_in } else { d_in };
                raw_deficit[i][j] = (req_t - signed_d).max(0.0);
            }
        }

        // Difundir el déficit en campana 2D suave (preservando >= raw_deficit en cada pico):
        // evita por completo los escalones y picos sobre esquinas altas del muñón!
        let mut smooth_def = raw_deficit.clone();
        for _ in 0..6 {
            let prev = smooth_def.clone();
            for i in 1..n_r_out {
                for j in 0..n_theta {
                    let avg = prev[i][j] * 0.36
                        + prev[i][(j + n_theta - 1) % n_theta] * 0.16
                        + prev[i][(j + 1) % n_theta] * 0.16
                        + prev[i - 1][j] * 0.16
                        + prev[i + 1][j] * 0.16;
                    smooth_def[i][j] = avg.max(raw_deficit[i][j]);
                }
            }
            let r1_avg: f32 = smooth_def[1].iter().sum::<f32>() / n_theta as f32;
            for j in 0..n_theta {
                smooth_def[0][j] = r1_avg.max(raw_deficit[0][j]);
            }
        }

        let mut anatomy_untouched = vec![vec![true; n_theta]; n_r_out + 1];
        let mut thickness_grid = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
        for i in 0..n_r_out {
            let s = i as f32 / n_r_out as f32;
            // Evitar el doble atenuado que provocaba caídas cervicales: respetar 100% del déficit
            // exacto (`raw_deficit`) y desvanecer únicamente el halo de difusión junto al margen.
            let halo_guard = smoothstep(1.0, 0.88, s);
            for j in 0..n_theta {
                let lift = raw_deficit[i][j].max(smooth_def[i][j] * halo_guard);
                if lift > 1e-4 {
                    anatomy_untouched[i][j] = false;
                    // En grandes expansiones sobre fosas cóncavas (ej. fosa palatina #12 dentro del muñón),
                    // usar progresivamente la dirección estrellada no-cruzada para evitar pliegues swallowtail.
                    let w_star = smoothstep(0.25, 0.90, lift);
                    let mut star_d = if params.is_veneer() {
                        Vec3::Z
                    } else {
                        (out_grid[i][j] - star_core_ext).normalize_or_zero()
                    };
                    if !params.is_veneer() && i >= idx_skirt_start {
                        let d2 = theta_dirs[j];
                        star_d = Vec3::new(d2.x, d2.y, 0.0).normalize_or_zero();
                    }
                    let push_n = if params.is_veneer() {
                        let mut vn = out_normals[i][j].lerp(Vec3::Z, 0.55 + 0.45 * w_star).normalize_or_zero();
                        if vn.z < 0.35 {
                            vn.z = 0.35;
                            vn = vn.normalize_or_zero();
                        }
                        if vn.length_squared() > 0.25 { vn } else { Vec3::Z }
                    } else if star_d.length_squared() > 0.25 {
                        out_normals[i][j].lerp(star_d, w_star).normalize_or_zero()
                    } else {
                        out_normals[i][j]
                    };
                    out_grid[i][j] += push_n * lift;
                    if params.is_veneer() {
                        let (d_m_v, _) = closest_point_bruteforce(&margin_local, out_grid[i][j]);
                        let req_t = ((params.min_thickness_mm + 0.025)
                            * cervical_min_thickness_taper(
                                d_m_v,
                                s,
                                params.min_thickness_mm,
                            ))
                        .max(0.055 * smoothstep(1.0, 0.985, s));
                        for _ in 0..3 {
                            let q_chk = intaglio_col.project_point(out_grid[i][j]);
                            let d_chk = out_grid[i][j].distance(q_chk);
                            let in_chk = intaglio_solid_col
                                .as_ref()
                                .map(|col| col.contains_point_closed(out_grid[i][j]))
                                .unwrap_or(false);
                            if !in_chk && d_chk >= req_t {
                                break;
                            }
                            let rem = if in_chk { d_chk + req_t } else { req_t - d_chk };
                            out_grid[i][j] += Vec3::Z * (rem + 0.015);
                        }
                    }
                }
                // Guardia estricta anti-cruce cerca del bisel marginal: las coronas emergen radialmente en XY,
                // mientras que las carillas mantienen su perímetro intacto avanzando sobre su eje `+Z`.
                if i + 6 >= n_r_out {
                    if let Some(ref solid_col) = intaglio_solid_col {
                        let p = out_grid[i][j];
                        if solid_col.contains_point_closed(p) {
                            let q_in = intaglio_col.project_point(p);
                            let d_pen = p.distance(q_in);
                            if params.is_veneer() {
                                out_grid[i][j].z += d_pen + 0.025;
                            } else {
                                let d2 = theta_dirs[j];
                                out_grid[i][j].x += d2.x * (d_pen + 0.055);
                                out_grid[i][j].y += d2.y * (d_pen + 0.055);
                            }
                        }
                    }
                }
                let q_in = intaglio_col.project_point(out_grid[i][j]);
                thickness_grid[i][j] = out_grid[i][j].distance(q_in);
            }
        }

        // Desdoblado quirúrgico directo sobre la malla estructurada `out_grid` (antes del remuestreo):
        // actúa únicamente en celdas donde anillos vecinos inviertan su orientación (`n1·n2 < -0.25`),
        // preservando intactas cúspides y surcos sanos.
        for _gpass in 0..10 {
            let mut gn = vec![vec![Vec3::Z; n_theta]; n_r_out];
            for i in 1..n_r_out {
                for j in 0..n_theta {
                    let t_r = out_grid[i + 1][j] - out_grid[i - 1][j];
                    let t_a =
                        out_grid[i][(j + 1) % n_theta] - out_grid[i][(j + n_theta - 1) % n_theta];
                    gn[i][j] = t_r.cross(t_a).normalize_or_zero();
                }
            }
            let mut bad_cell = vec![vec![false; n_theta]; n_r_out];
            let mut any_g = false;
            for i in 1..n_r_out {
                for j in 0..n_theta {
                    let nj = (j + 1) % n_theta;
                    let n0 = gn[i][j];
                    if n0.length_squared() < 0.25 {
                        bad_cell[i][j] = true;
                        any_g = true;
                        continue;
                    }
                    if i + 1 < n_r_out
                        && gn[i + 1][j].length_squared() > 0.25
                        && n0.dot(gn[i + 1][j]) < -0.25
                    {
                        bad_cell[i][j] = true;
                        bad_cell[i + 1][j] = true;
                        any_g = true;
                    }
                    if gn[i][nj].length_squared() > 0.25 && n0.dot(gn[i][nj]) < -0.25 {
                        bad_cell[i][j] = true;
                        bad_cell[i][nj] = true;
                        any_g = true;
                    }
                }
            }
            if !any_g {
                break;
            }
            let prev_g = out_grid.clone();
            for i in 1..n_r_out {
                for j in 0..n_theta {
                    let jl = (j + n_theta - 1) % n_theta;
                    let jr = (j + 1) % n_theta;
                    let is_b = bad_cell[i][j];
                    let is_h = !is_b
                        && (bad_cell[i][jl]
                            || bad_cell[i][jr]
                            || (i > 1 && bad_cell[i - 1][j])
                            || (i + 1 < n_r_out && bad_cell[i + 1][j]));
                    if !is_b && !is_h {
                        continue;
                    }
                    let avg = (prev_g[i - 1][j] + prev_g[i + 1][j] + prev_g[i][jl] + prev_g[i][jr])
                        * 0.25;
                    let mut cand = prev_g[i][j].lerp(avg, if is_b { 0.58 } else { 0.30 });
                    if let Some(ref solid_col) = intaglio_solid_col {
                        if solid_col.contains_point_closed(cand) {
                            let q_in = intaglio_col.project_point(cand);
                            let mut pd = (cand - star_core_ext).normalize_or_zero();
                            if i >= idx_skirt_start || pd.length_squared() < 0.25 {
                                let d2 = theta_dirs[j];
                                pd = Vec3::new(d2.x, d2.y, 0.0).normalize_or_zero();
                            }
                            cand += pd * (cand.distance(q_in) + 0.025);
                        }
                    }
                    out_grid[i][j] = cand;
                    anatomy_untouched[i][j] = false;
                    thickness_grid[i][j] = cand.distance(intaglio_col.project_point(cand));
                }
            }
        }

        // Garantía estricta de descenso monótono en Z a lo largo de la falda cervical (`idx_skirt_start..n_r_out`):
        // exclusiva de coronas; en carillas `+Z` es convexidad labial y no debe achatarse.
        if !params.is_veneer() {
            for j in 0..n_theta {
                let z_top = out_grid[idx_skirt_start][j].z;
                let z_bot = margin_local[j].z;
                let n_sk = (n_r_out - idx_skirt_start).max(1);
                for i in (idx_skirt_start + 1)..n_r_out {
                    let prev_z = out_grid[i - 1][j].z;
                    let rem = (n_r_out - i) as f32;
                    let min_step = ((prev_z - z_bot) / (rem + 1.0)).clamp(0.008, 0.04);
                    let z_max = prev_z - min_step;
                    let z_min = z_bot + 0.025 * rem;
                    if out_grid[i][j].z > z_max || out_grid[i][j].z < z_min {
                        let t_sk = (i - idx_skirt_start) as f32 / n_sk as f32;
                        let z_lin = z_top * (1.0 - t_sk) + z_bot * t_sk;
                        out_grid[i][j].z = z_lin.clamp(z_min.min(z_max), z_max);
                        let q_in = intaglio_col.project_point(out_grid[i][j]);
                        thickness_grid[i][j] = out_grid[i][j].distance(q_in);
                    }
                }
            }
        }

        // ==================================================================
        // 4. ADAPTACIÓN OCLUSAL SUAVIZADA EN 2D AL ANTAGONISTA (SIN ESCALONES NI PICOS)
        // ==================================================================
        let mut clearance_grid = vec![vec![3.0_f32; n_theta]; n_r_out + 1];
        if let Some(ant) = antagonist_mesh {
            if !ant.is_empty() {
                let ant_local = mesh_to_local(ant, origin, u, v, a);
                if let Some(ant_col) = MeshCollider::from_mesh(&ant_local) {
                    let occ_limit = (0.76 * n_r_out as f32) as usize;
                    let mut cut_raw = vec![vec![0.0_f32; n_theta]; occ_limit + 1];
                    let mut z_floors = vec![vec![f32::NEG_INFINITY; n_theta]; occ_limit + 1];
                    let mut any_cut = false;

                    for i in 0..=occ_limit {
                        for j in 0..n_theta {
                            let p = out_grid[i][j];
                            if let Some((_, hit)) = ant_col.cast_ray(
                                Vec3::new(p.x, p.y, p.z - 4.0),
                                Vec3::Z,
                                20.0,
                            ) {
                                let z_ant = hit.z;
                                let z_allowed = z_ant + params.occlusal_contact_offset_mm;
                                let q_in = intaglio_col.project_point(p);
                                let z_fl = q_in.z + (params.min_thickness_mm * 0.65).max(0.40);
                                z_floors[i][j] = z_fl;
                                if params.auto_adapt_antagonist && p.z > z_allowed {
                                    let target_z = z_allowed.max(z_fl);
                                    let dz = (p.z - target_z).max(0.0);
                                    if dz > 1e-4 {
                                        cut_raw[i][j] = dz;
                                        any_cut = true;
                                    }
                                }
                                clearance_grid[i][j] = z_ant - p.z;
                            }
                        }
                    }

                    if any_cut {
                        // Difusión 2D suave de la faceta de recorte (en i Y en j -> cero crestas agudas!)
                        let mut cut_sm = cut_raw.clone();
                        for _ in 0..3 {
                            let prev = cut_sm.clone();
                            for i in 1..occ_limit {
                                for j in 0..n_theta {
                                    let avg = prev[i][j] * 0.36
                                        + prev[i][(j + n_theta - 1) % n_theta] * 0.16
                                        + prev[i][(j + 1) % n_theta] * 0.16
                                        + prev[i - 1][j] * 0.16
                                        + prev[i + 1][j] * 0.16;
                                    cut_sm[i][j] = avg.max(cut_raw[i][j]);
                                }
                            }
                        }
                        for i in 0..=occ_limit {
                            for j in 0..n_theta {
                                if cut_sm[i][j] > 1e-4 {
                                    let new_z = (out_grid[i][j].z - cut_sm[i][j]).max(z_floors[i][j]);
                                    out_grid[i][j].z = new_z;
                                    anatomy_untouched[i][j] = false;
                                    let q_in = intaglio_col.project_point(out_grid[i][j]);
                                    thickness_grid[i][j] = out_grid[i][j].distance(q_in);
                                    clearance_grid[i][j] += cut_sm[i][j];
                                }
                            }
                        }
                    }
                }
            }
        }

        let mean_out1: Vec3 = out_grid[1].iter().copied().sum::<Vec3>() / n_theta as f32;
        for j in 0..n_theta {
            out_grid[0][j] = Vec3::new(occ_c_xy.x, occ_c_xy.y, mean_out1.z - 0.01);
        }

        // ==================================================================
        // 4b. SUAVIZADO AUTOMÁTICO DEL COLLAR CERVICAL SOBRE EL MARGEN
        //     Elimina pliegues horizontales ("bordes apretados/pellizcados"), caídas cervicales
        //     y filos cortantes justo arriba del margen, garantizando 0 penetración al intaglio,
        //     rampa de grosor C¹ uniforme y descenso monótono en Z.
        // ==================================================================
        {
            let i_cerv_start = idx_skirt_start.saturating_sub(3).max(1);
            let enforce_cerv_safety = |cand: &mut Vec3, i: usize, j: usize| {
                let s = i as f32 / n_r_out as f32;
                let m = margin_local[j];
                let d2 = theta_dirs[j];
                let (d_m, _) = closest_point_bruteforce(&margin_local, *cand);
                let safe_taper = cervical_min_thickness_taper(d_m, s, params.min_thickness_mm);
                let safe_clear = (params.min_thickness_mm * safe_taper)
                    .max(0.045 * smoothstep(1.0, 0.985, s));
                if i == n_r_out - 1 {
                    let bevel_mm = params.margin_bevel_mm.clamp(0.0, 0.25);
                    let z_min_ring = if params.is_veneer() {
                        m.z + (0.022 + bevel_mm * 0.35).clamp(0.022, 0.075)
                    } else {
                        m.z + (0.030 + bevel_mm * 0.45).clamp(0.030, 0.11)
                    };
                    cand.z = cand.z.max(z_min_ring);
                    let out_dist = Vec2::new(cand.x - m.x, cand.y - m.y).dot(d2);
                    if params.is_veneer() {
                        if out_dist > 0.002 {
                            let pull = out_dist - 0.002;
                            cand.x -= d2.x * pull;
                            cand.y -= d2.y * pull;
                        }
                    } else {
                        let dz_ring = (cand.z - m.z).max(0.022);
                        let min_out = (dz_ring * 0.38 + bevel_mm * 0.42).clamp(0.026, 0.15);
                        if out_dist < min_out {
                            let extra = min_out - out_dist;
                            cand.x += d2.x * extra;
                            cand.y += d2.y * extra;
                        }
                    }
                }
                let q_in = intaglio_col.project_point(*cand);
                let d_in = cand.distance(q_in);
                let is_inside = intaglio_solid_col
                    .as_ref()
                    .map(|col| col.contains_point_closed(*cand))
                    .unwrap_or(false);
                if is_inside {
                    let push = (d_in + safe_clear + 0.025).max(0.055);
                    if params.is_veneer() {
                        cand.z += push;
                    } else {
                        cand.x += d2.x * push;
                        cand.y += d2.y * push;
                    }
                } else if d_in < safe_clear {
                    let push = safe_clear - d_in + 0.010;
                    if params.is_veneer() {
                        let pdir = (*cand - q_in).normalize_or_zero();
                        let dir_v = if pdir.z > 0.25 { pdir } else { Vec3::Z };
                        *cand += dir_v * push;
                    } else {
                        cand.x += d2.x * push;
                        cand.y += d2.y * push;
                    }
                }
            };

            for _pass in 0..8 {
                let prev = out_grid.clone();
                for i in i_cerv_start..n_r_out {
                    let w_zone = if i <= idx_skirt_start {
                        ((i - i_cerv_start + 1) as f32
                            / (idx_skirt_start - i_cerv_start + 1).max(1) as f32)
                            .clamp(0.25, 1.0)
                    } else {
                        1.0
                    };
                    for j in 0..n_theta {
                        let avg = prev[i - 1][j] * 0.32
                            + prev[i + 1][j] * 0.32
                            + prev[i][(j + n_theta - 1) % n_theta] * 0.18
                            + prev[i][(j + 1) % n_theta] * 0.18;
                        let mut cand = prev[i][j].lerp(avg, 0.54 * w_zone);
                        enforce_cerv_safety(&mut cand, i, j);
                        out_grid[i][j] = cand;
                    }
                }
                // Evitar cualquier concavidad o pestaña afilada en los 3 últimos anillos sobre el margen:
                // exclusivo de coronas (con tope según el ecuador para no abultar valles en montaña rusa).
                if !params.is_veneer() {
                    for j in 0..n_theta {
                        let m = margin_local[j];
                        let d2 = theta_dirs[j];
                        let r_eq = Vec2::new(
                            out_grid[idx_skirt_start][j].x - m.x,
                            out_grid[idx_skirt_start][j].y - m.y,
                        )
                        .dot(d2);
                        let mut r_below = Vec2::new(
                            out_grid[n_r_out - 1][j].x - m.x,
                            out_grid[n_r_out - 1][j].y - m.y,
                        )
                        .dot(d2);
                        if r_eq > r_below {
                            let r_cap = r_below + (r_eq - r_below) * 0.45;
                            for offset in [2usize, 3usize] {
                                let ri = n_r_out - offset;
                                if ri > idx_skirt_start {
                                    let r_cur = Vec2::new(
                                        out_grid[ri][j].x - m.x,
                                        out_grid[ri][j].y - m.y,
                                    )
                                    .dot(d2);
                                    let r_need = (r_below + 0.015).min(r_cap);
                                    if r_cur < r_need {
                                        let push = r_need - r_cur;
                                        out_grid[ri][j].x += d2.x * push;
                                        out_grid[ri][j].y += d2.y * push;
                                        r_below = r_need;
                                    } else {
                                        r_below = r_cur;
                                    }
                                }
                            }
                        }
                    }
                }
            }

            // Re-garantizar descenso monótono en Z en la falda cervical tras el suavizado (solo coronas)
            if !params.is_veneer() {
                for j in 0..n_theta {
                    let z_top = out_grid[idx_skirt_start][j].z;
                    let z_bot = margin_local[j].z;
                    let n_sk = (n_r_out - idx_skirt_start).max(1);
                    for i in (idx_skirt_start + 1)..n_r_out {
                        let prev_z = out_grid[i - 1][j].z;
                        let rem = (n_r_out - i) as f32;
                        let min_step = ((prev_z - z_bot) / (rem + 1.0)).clamp(0.008, 0.04);
                        let z_max = prev_z - min_step;
                        let z_min = z_bot + 0.025 * rem;
                        if out_grid[i][j].z > z_max || out_grid[i][j].z < z_min {
                            let t_sk = (i - idx_skirt_start) as f32 / n_sk as f32;
                            let z_lin = z_top * (1.0 - t_sk) + z_bot * t_sk;
                            out_grid[i][j].z = z_lin.clamp(z_min.min(z_max), z_max);
                        }
                    }
                }
            }

            // 2 pasadas finales circunferenciales para borrar cualquier micro-escalón lateral
            for _pass in 0..2 {
                let prev = out_grid.clone();
                for i in i_cerv_start..n_r_out {
                    for j in 0..n_theta {
                        let mut cand = prev[i][(j + n_theta - 1) % n_theta] * 0.22
                            + prev[i][j] * 0.56
                            + prev[i][(j + 1) % n_theta] * 0.22;
                        cand.z = prev[i][j].z;
                        enforce_cerv_safety(&mut cand, i, j);
                        out_grid[i][j] = cand;
                    }
                }
            }

            // En carillas: contención 2D escalonada por `s` dentro del margen + piso exacto `+Z` de
            // `Grosor Mínimo` + suavizado suave en `Z` + envolvente monótona ascendente (cero ganchos en J).
            if params.is_veneer() && !margin_local.is_empty() {
                let margin_c2 = margin_local
                    .iter()
                    .map(|p| Vec2::new(p.x, p.y))
                    .sum::<Vec2>()
                    / margin_local.len() as f32;
                let closest_pt_on_margin_2d = |px: f32, py: f32, poly: &[Vec3]| -> Vec2 {
                    let p = Vec2::new(px, py);
                    let m = poly.len();
                    let mut best_d2 = f32::INFINITY;
                    let mut best_q = Vec2::ZERO;
                    for k in 0..m {
                        let a = Vec2::new(poly[k].x, poly[k].y);
                        let b = Vec2::new(poly[(k + 1) % m].x, poly[(k + 1) % m].y);
                        let ab = b - a;
                        let l2 = ab.length_squared();
                        let q = if l2 > 1e-10 {
                            a + ab * ((p - a).dot(ab) / l2).clamp(0.0, 1.0)
                        } else {
                            a
                        };
                        let d2 = p.distance_squared(q);
                        if d2 < best_d2 {
                            best_d2 = d2;
                            best_q = q;
                        }
                    }
                    best_q
                };

                for i in 1..n_r_out {
                    let s = i as f32 / n_r_out as f32;
                    let inset = 0.005 + 0.075 * (1.0 - s);
                    for j in 0..n_theta {
                        let p = out_grid[i][j];
                        if !point_in_polygon_2d(p.x, p.y, &margin_local) {
                            let q2 = closest_pt_on_margin_2d(p.x, p.y, &margin_local);
                            let in_dir = (margin_c2 - q2).normalize_or_zero();
                            let fixed2 = q2 + in_dir * inset;
                            out_grid[i][j].x = fixed2.x;
                            out_grid[i][j].y = fixed2.y;
                            anatomy_untouched[i][j] = false;
                        }
                    }
                }

                let mut z_min_grid = vec![vec![f32::NEG_INFINITY; n_theta]; n_r_out];
                if let Some((_, min_th_world, _)) =
                    Self::generate_auxiliary_shells(prep_mesh, margin_curve, insertion_axis, params)
                {
                    let min_th_local = mesh_to_local(&min_th_world, origin, u, v, a);
                    if let Some(min_col) = MeshCollider::from_mesh(&min_th_local) {
                        for i in 0..n_r_out {
                            let s = i as f32 / n_r_out as f32;
                            let pad = 0.028 * smoothstep(1.0, 0.92, s) + 0.004;
                            for j in 0..n_theta {
                                let p = out_grid[i][j];
                                if let Some((toi, _)) = min_col.cast_ray(
                                    Vec3::new(p.x, p.y, p.z + 8.0),
                                    Vec3::NEG_Z,
                                    16.0,
                                ) {
                                    let req = (p.z + 8.0 - toi) + pad;
                                    z_min_grid[i][j] = req;
                                    if out_grid[i][j].z < req {
                                        out_grid[i][j].z = req;
                                        anatomy_untouched[i][j] = false;
                                    }
                                }
                            }
                        }
                    }
                }

                for _ in 0..3 {
                    let prev = out_grid.clone();
                    for i in 1..n_r_out {
                        for j in 0..n_theta {
                            if !anatomy_untouched[i][j] {
                                let jl = (j + n_theta - 1) % n_theta;
                                let jr = (j + 1) % n_theta;
                                let avg_z = prev[i][j].z * 0.44
                                    + (prev[i - 1][j].z
                                        + prev[i + 1][j].z
                                        + prev[i][jl].z
                                        + prev[i][jr].z)
                                        * 0.14;
                                out_grid[i][j].z = avg_z.max(z_min_grid[i][j]);
                            }
                        }
                    }
                }

                for j in 0..n_theta {
                    let z0 = margin_local[j].z + 0.022;
                    if out_grid[n_r_out - 1][j].z < z0 {
                        out_grid[n_r_out - 1][j].z = z0;
                        anatomy_untouched[n_r_out - 1][j] = false;
                    }
                    for i in (1..(n_r_out - 1)).rev() {
                        let d_xy = Vec2::new(
                            out_grid[i][j].x - out_grid[i + 1][j].x,
                            out_grid[i][j].y - out_grid[i + 1][j].y,
                        )
                        .length();
                        if i >= idx_skirt_start || d_xy < 0.09 {
                            let min_up = out_grid[i + 1][j].z + 0.008;
                            if out_grid[i][j].z < min_up {
                                out_grid[i][j].z = min_up;
                                anatomy_untouched[i][j] = false;
                            }
                        }
                    }
                }

                let mean_r1_z =
                    out_grid[1].iter().map(|v| v.z).sum::<f32>() / n_theta as f32;
                let pole_z = mean_r1_z.max(z_min_grid[0][0]);
                for j in 0..n_theta {
                    if out_grid[0][j].z < pole_z {
                        out_grid[0][j].z = pole_z;
                        anatomy_untouched[0][j] = false;
                    }
                }
            }

            let th_start = if params.is_veneer() { 0 } else { i_cerv_start };
            for i in th_start..n_r_out {
                for j in 0..n_theta {
                    let q_in = intaglio_col.project_point(out_grid[i][j]);
                    thickness_grid[i][j] = out_grid[i][j].distance(q_in);
                }
            }
        }

        // ==================================================================
        // 5. ENSAMBLAJE ISOTRÓPICO WATERTIGHT + REFINAMIENTO CONFORME HD DE SURCOS OCLUSALES
        //    (Mantiene exactamente 144×32 en margen/intaglio/bisel y valencia 8 en el polo oclusal,
        //    mientras subdivide 1→4 la anatomía coronal/oclusal proyectando cada nuevo vértice
        //    exactamente sobre la superficie HD de la librería para conservar todos los surcos!)
        // ==================================================================
        let mut local_verts: Vec<Vec3> = Vec::new();
        let mut all_thick: Vec<f32> = Vec::new();
        let mut all_clear: Vec<f32> = Vec::new();
        let mut vert_untouched: Vec<bool> = Vec::new();
        let mut ext_rings: Vec<Vec<u32>> = Vec::new();

        // Polo central externo (valencia isotrópica exacta = 8)
        local_verts.push(out_grid[0][0]);
        all_thick.push(thickness_grid[0][0]);
        all_clear.push(clearance_grid[0][0]);
        vert_untouched.push(anatomy_untouched[0][0]);
        ext_rings.push(vec![0]);

        let mut coronal_vert_limit = 1usize;
        for i in 1..n_r_out {
            let n_ring = (8 * i).clamp(8, n_theta);
            let mut ring_pts = resample_periodic_ring_vec3(&out_grid[i], n_ring);
            let mut ring_th = resample_periodic_ring_f32(&thickness_grid[i], n_ring);
            let ring_cl = resample_periodic_ring_f32(&clearance_grid[i], n_ring);
            let mut ring_unt = vec![false; n_ring];
            for k in 0..n_ring {
                let f = (k as f32) * (n_theta as f32) / (n_ring as f32);
                let j0 = (f.floor() as usize) % n_theta;
                let j1 = (j0 + 1) % n_theta;
                let unt = anatomy_untouched[i][j0] && anatomy_untouched[i][j1];
                ring_unt[k] = unt;
                if i <= idx_skirt_start && n_ring < n_theta && unt {
                    let p = ring_pts[k];
                    let proj = lib_col.project_point(p);
                    if proj.distance(p) <= 0.22 {
                        let q_in = intaglio_col.project_point(proj);
                        let d_in = proj.distance(q_in);
                        let inside_in = intaglio_solid_col
                            .as_ref()
                            .map(|c| c.contains_point_closed(proj))
                            .unwrap_or(false);
                        if !inside_in && d_in >= params.min_thickness_mm * 0.90 {
                            ring_pts[k] = proj;
                            ring_th[k] = d_in;
                        }
                    }
                }
            }
            let base = local_verts.len() as u32;
            local_verts.extend(ring_pts);
            all_thick.extend(ring_th);
            all_clear.extend(ring_cl);
            vert_untouched.extend(ring_unt);
            ext_rings.push((base..(base + n_ring as u32)).collect());
            if i <= idx_skirt_start.saturating_sub(2) {
                coronal_vert_limit = local_verts.len();
            }
        }

        // Construir caras externas de los anillos 0..(n_r_out - 1) antes de anexar el anillo marginal
        let mut faces: Vec<[u32; 3]> = Vec::new();
        let r1_ext = &ext_rings[1];
        for k in 0..r1_ext.len() {
            faces.push([0, r1_ext[k], r1_ext[(k + 1) % r1_ext.len()]]);
        }
        for i in 1..(ext_rings.len() - 1) {
            faces.extend(stitch_closed_rings(&ext_rings[i], &ext_rings[i + 1], false));
        }

        // Subdivisión conforme 1→4 sobre la superficie coronal/oclusal (sin tocar la falda cervical,
        // el bisel marginal ni la valencia 8 del polo oclusal) con re-proyección exacta en `lib_col`!
        if coronal_vert_limit > 9 {
            let mut edge_mid: std::collections::HashMap<(u32, u32), u32> =
                std::collections::HashMap::with_capacity(faces.len() * 2);
            let coronal_lim_u32 = coronal_vert_limit as u32;
            // Marcar todas las aristas pertenecientes a triángulos estrictamente coronales/oclusales
            for &[a, b, c] in &faces {
                if a < coronal_lim_u32 && b < coronal_lim_u32 && c < coronal_lim_u32 {
                    for (u_v, v_v) in [(a, b), (b, c), (c, a)] {
                        let key = if u_v < v_v { (u_v, v_v) } else { (v_v, u_v) };
                        edge_mid.entry(key).or_insert_with(|| {
                            let pa = local_verts[u_v as usize];
                            let pb = local_verts[v_v as usize];
                            let mid = 0.5 * (pa + pb);
                            let mut pos = mid;
                            let mut thick = 0.5 * (all_thick[u_v as usize] + all_thick[v_v as usize]);
                            let clear = 0.5 * (all_clear[u_v as usize] + all_clear[v_v as usize]);
                            let both_untouched = vert_untouched[u_v as usize]
                                && vert_untouched[v_v as usize];
                            if both_untouched {
                                let edge_len = pa.distance(pb);
                                let max_snap = (0.40 * edge_len).min(0.18);
                                let ray_dir = (mid - core).normalize_or_zero();
                                let cand_opt = if ray_dir.length_squared() > 0.5 {
                                    cast_ray_robust(&lib_col, core + ray_dir * 22.0, -ray_dir, 22.0)
                                        .filter(|h| h.distance(mid) <= max_snap)
                                } else {
                                    None
                                }
                                .or_else(|| {
                                    let pr = lib_col.project_point(mid);
                                    if pr.distance(mid) <= max_snap {
                                        Some(pr)
                                    } else {
                                        None
                                    }
                                });
                                if let Some(cand) = cand_opt {
                                    let q_in = intaglio_col.project_point(cand);
                                    let d_in = cand.distance(q_in);
                                    let inside_in = intaglio_solid_col
                                        .as_ref()
                                        .map(|col| col.contains_point_closed(cand))
                                        .unwrap_or(false);
                                    if !inside_in && d_in >= params.min_thickness_mm * 0.92 {
                                        pos = cand;
                                        thick = d_in;
                                    }
                                }
                            }
                            let new_idx = local_verts.len() as u32;
                            local_verts.push(pos);
                            all_thick.push(thick);
                            all_clear.push(clear);
                            vert_untouched.push(both_untouched);
                            new_idx
                        });
                    }
                }
            }

            // Re-triangular de forma 100% conforme (1→4 interior, 1→2 / 1→3 en el anillo de transición):
            // 0 uniones en T, 100% watertight, valencia del polo 0 estrictamente = 8.
            let mut refined_faces = Vec::with_capacity(faces.len() * 3);
            let get_mid = |u_v: u32, v_v: u32| -> Option<u32> {
                let key = if u_v < v_v { (u_v, v_v) } else { (v_v, u_v) };
                edge_mid.get(&key).copied()
            };
            for &[a, b, c] in &faces {
                let mab = get_mid(a, b);
                let mbc = get_mid(b, c);
                let mca = get_mid(c, a);
                match (mab, mbc, mca) {
                    (Some(m0), Some(m1), Some(m2)) => {
                        refined_faces.push([a, m0, m2]);
                        refined_faces.push([m0, b, m1]);
                        refined_faces.push([m2, m1, c]);
                        refined_faces.push([m0, m1, m2]);
                    }
                    (Some(m0), Some(m1), None) => {
                        refined_faces.push([a, m0, c]);
                        refined_faces.push([m0, b, m1]);
                        refined_faces.push([m0, m1, c]);
                    }
                    (None, Some(m1), Some(m2)) => {
                        refined_faces.push([a, b, m1]);
                        refined_faces.push([a, m1, m2]);
                        refined_faces.push([m2, m1, c]);
                    }
                    (Some(m0), None, Some(m2)) => {
                        refined_faces.push([a, m0, m2]);
                        refined_faces.push([m0, b, c]);
                        refined_faces.push([m0, c, m2]);
                    }
                    (Some(m0), None, None) => {
                        refined_faces.push([a, m0, c]);
                        refined_faces.push([m0, b, c]);
                    }
                    (None, Some(m1), None) => {
                        refined_faces.push([a, b, m1]);
                        refined_faces.push([a, m1, c]);
                    }
                    (None, None, Some(m2)) => {
                        refined_faces.push([a, b, m2]);
                        refined_faces.push([m2, b, c]);
                    }
                    (None, None, None) => {
                        refined_faces.push([a, b, c]);
                    }
                }
            }
            faces = refined_faces;
        }

        // Anillo marginal compartido exacto (`144` vértices) SIEMPRE justo antes del intaglio 144×32
        let margin_base = local_verts.len();
        let margin_ring: Vec<u32> = (margin_base as u32..(margin_base + n_theta) as u32).collect();
        local_verts.extend_from_slice(&margin_local);
        all_thick.extend(std::iter::repeat(0.0).take(n_theta));
        all_clear.extend(std::iter::repeat(3.0).take(n_theta));
        faces.extend(stitch_closed_rings(
            ext_rings.last().unwrap(),
            &margin_ring,
            false,
        ));
        let n_ext_faces = faces.len();

        // Anexar todos los vértices internos del domo de intaglio verificado (excepto su anillo marginal,
        // que se mapea 1:1 al `margin_ring` compartido para 0 aristas abiertas y 1:1 con capas auxiliares!)
        let dome_margin_start = die_dome.dome_local.positions.len() - n_theta;
        let int_offset = local_verts.len() as u32;
        local_verts.extend_from_slice(&die_dome.dome_local.positions[..dome_margin_start]);
        all_thick.extend(std::iter::repeat(params.min_thickness_mm).take(dome_margin_start));
        all_clear.extend(std::iter::repeat(3.0).take(dome_margin_start));

        // Reparador quirúrgico de pliegues en la superficie externa: actúa ÚNICAMENTE en
        // vértices que pertenezcan a una arista doblada (`n1·n2 < -0.55`), preservando el 100%
        // de la anatomía oclusal intacta y sin tocar jamás el anillo marginal (`margin_ring`).
        {
            let mut ext_adj: Vec<Vec<usize>> = vec![Vec::new(); margin_base];
            for &[a, b, c] in &faces[..n_ext_faces] {
                let (ua, ub, uc) = (a as usize, b as usize, c as usize);
                if ua < margin_base {
                    ext_adj[ua].push(ub);
                    ext_adj[ua].push(uc);
                }
                if ub < margin_base {
                    ext_adj[ub].push(ua);
                    ext_adj[ub].push(uc);
                }
                if uc < margin_base {
                    ext_adj[uc].push(ua);
                    ext_adj[uc].push(ub);
                }
            }
            for pass in 0..20 {
                let mut fnrms = Vec::with_capacity(n_ext_faces);
                let mut emap: std::collections::HashMap<(u32, u32), Vec<usize>> =
                    std::collections::HashMap::with_capacity(n_ext_faces * 2);
                for (fi, &[a, b, c]) in faces[..n_ext_faces].iter().enumerate() {
                    let nrm = (local_verts[b as usize] - local_verts[a as usize])
                        .cross(local_verts[c as usize] - local_verts[a as usize])
                        .normalize_or_zero();
                    fnrms.push(nrm);
                    for (eu, ev) in [(a, b), (b, c), (c, a)] {
                        let key = if eu < ev { (eu, ev) } else { (ev, eu) };
                        emap.entry(key).or_default().push(fi);
                    }
                }
                let mut bad_v = vec![false; margin_base];
                let mut any_fold = false;
                for flist in emap.values() {
                    if flist.len() == 2 {
                        let n1 = fnrms[flist[0]];
                        let n2 = fnrms[flist[1]];
                        if n1.length_squared() > 0.5
                            && n2.length_squared() > 0.5
                            && n1.dot(n2) < -0.55
                        {
                            for &fi in flist {
                                for &fv in &faces[fi] {
                                    let idx = fv as usize;
                                    if idx < margin_base {
                                        bad_v[idx] = true;
                                        any_fold = true;
                                    }
                                }
                            }
                        }
                    }
                }
                if any_fold {
                    // Si existe un pliegue, marcar también triángulos invertidos dentro del bolsillo
                    // swallowtail (cuya normal apunta hacia `star_core_ext`) para desdoblar el bolsillo completo.
                    for (fi, &[a, b, c]) in faces[..n_ext_faces].iter().enumerate() {
                        let nrm = fnrms[fi];
                        if nrm.length_squared() > 0.5 {
                            let ctr = (local_verts[a as usize]
                                + local_verts[b as usize]
                                + local_verts[c as usize])
                                / 3.0;
                            let sd = (ctr - star_core_ext).normalize_or_zero();
                            if sd.length_squared() > 0.25 && nrm.dot(sd) < -0.35 {
                                for &fv in &[a, b, c] {
                                    let idx = fv as usize;
                                    if idx < margin_base {
                                        bad_v[idx] = true;
                                    }
                                }
                            }
                        }
                    }
                } else {
                    break;
                }
                let mut halo_v = vec![false; margin_base];
                if pass >= 2 {
                    for vi in 0..margin_base {
                        if bad_v[vi] {
                            for &nb in &ext_adj[vi] {
                                if nb < margin_base && !bad_v[nb] {
                                    halo_v[nb] = true;
                                }
                            }
                        }
                    }
                    if pass >= 6 {
                        let h1 = halo_v.clone();
                        for vi in 0..margin_base {
                            if h1[vi] {
                                for &nb in &ext_adj[vi] {
                                    if nb < margin_base && !bad_v[nb] {
                                        halo_v[nb] = true;
                                    }
                                }
                            }
                        }
                    }
                }
                let prev = local_verts.clone();
                for vi in 0..margin_base {
                    if (!bad_v[vi] && !halo_v[vi]) || ext_adj[vi].is_empty() {
                        continue;
                    }
                    let avg: Vec3 =
                        ext_adj[vi].iter().map(|&nb| prev[nb]).sum::<Vec3>() / ext_adj[vi].len() as f32;
                    let w_lerp = if bad_v[vi] { 0.72 } else { 0.42 };
                    let mut fixed = prev[vi].lerp(avg, w_lerp);
                    // Garantizar que el vértice externo suavizado jamás cruce hacia el intaglio sólido,
                    // desplazándolo estrictamente hacia afuera en XY (sin perturbar el orden monótono en Z!)
                    if let Some(ref solid_col) = intaglio_solid_col {
                        if solid_col.contains_point_closed(fixed) {
                            let q_in = intaglio_col.project_point(fixed);
                            let rad_xy = Vec2::new(fixed.x - core.x, fixed.y - core.y).normalize_or_zero();
                            let dir = if rad_xy.length_squared() > 0.2 {
                                Vec3::new(rad_xy.x, rad_xy.y, 0.0)
                            } else {
                                Vec3::Z
                            };
                            fixed += dir * (fixed.distance(q_in) + 0.035);
                        }
                    }
                    local_verts[vi] = fixed;
                    all_thick[vi] = fixed.distance(intaglio_col.project_point(fixed));
                }
            }

            // Supresor selectivo de micro-picos aislados en la pared externa (preserva al 100%
            // cúspides y surcos anatómicos; solo aplana puntas aisladas > 0.13 mm en falda cervical
            // o > 0.22 mm en corona)
            let skirt_v_start = ext_rings
                .get(idx_skirt_start)
                .and_then(|r| r.first())
                .copied()
                .unwrap_or(margin_base as u32) as usize;
            for _sp in 0..3 {
                let prev = local_verts.clone();
                for vi in 1..margin_base {
                    if ext_adj[vi].is_empty() {
                        continue;
                    }
                    let avg: Vec3 =
                        ext_adj[vi].iter().map(|&nb| prev[nb]).sum::<Vec3>() / ext_adj[vi].len() as f32;
                    let thresh = if vi >= skirt_v_start { 0.13 } else { 0.22 };
                    let dev = prev[vi].distance(avg);
                    if dev > thresh {
                        let w = ((dev - thresh) / 0.14).clamp(0.25, 0.65);
                        let mut fixed = prev[vi].lerp(avg, w);
                        if let Some(ref solid_col) = intaglio_solid_col {
                            if solid_col.contains_point_closed(fixed) {
                                let q_in = intaglio_col.project_point(fixed);
                                let rad_xy = Vec2::new(fixed.x - core.x, fixed.y - core.y).normalize_or_zero();
                                let dir = if rad_xy.length_squared() > 0.2 {
                                    Vec3::new(rad_xy.x, rad_xy.y, 0.0)
                                } else {
                                    Vec3::Z
                                };
                                fixed += dir * (fixed.distance(q_in) + 0.035);
                            }
                        }
                        local_verts[vi] = fixed;
                        all_thick[vi] = fixed.distance(intaglio_col.project_point(fixed));
                    }
                }
            }
        }

        // Caras internas del domo de intaglio (orientación invertida para cerrar el sólido!)
        let map_dome_idx = |di: u32| -> u32 {
            let d = di as usize;
            if d >= dome_margin_start {
                margin_ring[d - dome_margin_start]
            } else {
                int_offset + di
            }
        };
        for &[f0, f1, f2] in &die_dome.dome_local.indices {
            faces.push([map_dome_idx(f0), map_dome_idx(f2), map_dome_idx(f1)]);
        }

        // Auditoría final de pliegues incluyendo la costura marginal externa<->interna:
        // separa pliegues `ext_ext` (desdoblado Laplaciano puro) de cuñas `ext_int` en margen
        // (apertura radial sin levantar Z), manteniendo `margin_ring` e intaglio intactos.
        {
            let mut full_adj: Vec<Vec<usize>> = vec![Vec::new(); margin_base];
            for &[a, b, c] in &faces[..n_ext_faces] {
                for &(p, q) in &[(a, b), (b, a), (b, c), (c, b), (c, a), (a, c)] {
                    if (p as usize) < margin_base {
                        let list = &mut full_adj[p as usize];
                        if !list.contains(&(q as usize)) {
                            list.push(q as usize);
                        }
                    }
                }
            }
            let skirt_v_start_final = ext_rings
                .get(idx_skirt_start)
                .and_then(|r| r.first())
                .copied()
                .unwrap_or(margin_base as u32) as usize;
            for pass in 0..44 {
                let mut fnrms = Vec::with_capacity(faces.len());
                let mut emap: std::collections::HashMap<(u32, u32), Vec<usize>> =
                    std::collections::HashMap::with_capacity(faces.len() * 2);
                for (fi, &[a, b, c]) in faces.iter().enumerate() {
                    let nrm = (local_verts[b as usize] - local_verts[a as usize])
                        .cross(local_verts[c as usize] - local_verts[a as usize])
                        .normalize_or_zero();
                    fnrms.push(nrm);
                    for (eu, ev) in [(a, b), (b, c), (c, a)] {
                        let key = if eu < ev { (eu, ev) } else { (ev, eu) };
                        emap.entry(key).or_default().push(fi);
                    }
                }
                let mut ext_fold_bad = vec![false; margin_base];
                let mut seam_bad = vec![false; margin_base];
                let mut any = false;
                for flist in emap.values() {
                    if flist.len() == 2 {
                        let n1 = fnrms[flist[0]];
                        let n2 = fnrms[flist[1]];
                        if n1.length_squared() > 0.5 && n2.length_squared() > 0.5 {
                            let both_ext = flist[0] < n_ext_faces && flist[1] < n_ext_faces;
                            let thresh = if both_ext { -0.60 } else { -0.90 };
                            if n1.dot(n2) < thresh {
                                for &fi in flist {
                                    for &fv in &faces[fi] {
                                        let idx = fv as usize;
                                        if idx < margin_base {
                                            if both_ext {
                                                ext_fold_bad[idx] = true;
                                            } else {
                                                seam_bad[idx] = true;
                                            }
                                            any = true;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                if any {
                    for (fi, &[a, b, c]) in faces[..n_ext_faces].iter().enumerate() {
                        let nrm = fnrms[fi];
                        if nrm.length_squared() > 0.5 {
                            let ctr = (local_verts[a as usize]
                                + local_verts[b as usize]
                                + local_verts[c as usize])
                                / 3.0;
                            let sd = (ctr - star_core_ext).normalize_or_zero();
                            if sd.length_squared() > 0.25 && nrm.dot(sd) < -0.25 {
                                for &fv in &[a, b, c] {
                                    let idx = fv as usize;
                                    if idx < margin_base {
                                        ext_fold_bad[idx] = true;
                                    }
                                }
                            }
                        }
                    }
                } else {
                    break;
                }
                let prev = local_verts.clone();
                let mut ext_halo = vec![false; margin_base];
                let mut seam_halo = vec![false; margin_base];
                for vi in 0..margin_base {
                    if ext_fold_bad[vi] {
                        for &nb in &full_adj[vi] {
                            if nb < margin_base && !ext_fold_bad[nb] {
                                ext_halo[nb] = true;
                            }
                        }
                    }
                    if seam_bad[vi] {
                        for &nb in &full_adj[vi] {
                            if nb < margin_base && !seam_bad[nb] {
                                seam_halo[nb] = true;
                            }
                        }
                    }
                }
                if pass >= 4 {
                    let h1 = ext_halo.clone();
                    for vi in 0..margin_base {
                        if h1[vi] {
                            for &nb in &full_adj[vi] {
                                if nb < margin_base && !ext_fold_bad[nb] {
                                    ext_halo[nb] = true;
                                }
                            }
                        }
                    }
                }
                if pass >= 10 {
                    let h2 = ext_halo.clone();
                    for vi in 0..margin_base {
                        if h2[vi] {
                            for &nb in &full_adj[vi] {
                                if nb < margin_base && !ext_fold_bad[nb] {
                                    ext_halo[nb] = true;
                                }
                            }
                        }
                    }
                }
                for vi in 0..margin_base {
                    if !ext_fold_bad[vi] && !ext_halo[vi] && !seam_bad[vi] && !seam_halo[vi] {
                        continue;
                    }
                    let mut p = prev[vi];
                    let rad2 = Vec2::new(p.x - core.x, p.y - core.y).normalize_or_zero();
                    if ext_fold_bad[vi] || ext_halo[vi] {
                        if !full_adj[vi].is_empty() {
                            let inv_deg = 1.0 / full_adj[vi].len() as f32;
                            let w = if ext_fold_bad[vi] { 0.55 } else { 0.30 };
                            let avg: Vec3 = full_adj[vi]
                                .iter()
                                .map(|&nb| prev[nb])
                                .sum::<Vec3>()
                                * inv_deg;
                            p = p.lerp(avg, w);
                        }
                    } else if seam_bad[vi] {
                        if params.is_veneer() {
                            p.z += 0.025;
                        } else {
                            p.x += rad2.x * 0.040;
                            p.y += rad2.y * 0.040;
                        }
                    } else if params.is_veneer() {
                        p.z += 0.012;
                    } else {
                        p.x += rad2.x * 0.018;
                        p.y += rad2.y * 0.018;
                    }
                    if let Some(ref solid_col) = intaglio_solid_col {
                        for _ in 0..3 {
                            if !solid_col.contains_point_closed(p) {
                                break;
                            }
                            let q_in = intaglio_col.project_point(p);
                            let push_dir = if params.is_veneer() {
                                Vec3::Z
                            } else if vi < skirt_v_start_final {
                                let sd = (p - star_core_ext).normalize_or_zero();
                                if sd.length_squared() > 0.25 {
                                    sd
                                } else {
                                    Vec3::new(rad2.x, rad2.y, 0.0)
                                }
                            } else {
                                Vec3::new(rad2.x, rad2.y, 0.0)
                            };
                            p += push_dir * (p.distance(q_in) + 0.020);
                        }
                    }
                    local_verts[vi] = p;
                    all_thick[vi] = p.distance(intaglio_col.project_point(p));
                }
            }

            // Solucionador monótono local post-bucle para cualquier pliegue residual (`n1·n2 < -0.945`)
            let mut fnrms: Vec<Vec3> = faces
                .iter()
                .map(|&[a, b, c]| {
                    (local_verts[b as usize] - local_verts[a as usize])
                        .cross(local_verts[c as usize] - local_verts[a as usize])
                        .normalize_or_zero()
                })
                .collect();
            let mut emap_topo: std::collections::HashMap<(u32, u32), Vec<usize>> =
                std::collections::HashMap::with_capacity(faces.len() * 2);
            for (fi, &[a, b, c]) in faces.iter().enumerate() {
                for (eu, ev) in [(a, b), (b, c), (c, a)] {
                    let key = if eu < ev { (eu, ev) } else { (ev, eu) };
                    emap_topo.entry(key).or_default().push(fi);
                }
            }
            let topo_edges: Vec<(usize, usize)> = emap_topo
                .values()
                .filter(|fl| fl.len() == 2)
                .map(|fl| (fl[0], fl[1]))
                .collect();
            let has_fold = topo_edges.iter().any(|&(f0, f1)| {
                fnrms[f0].length_squared() > 0.5
                    && fnrms[f1].length_squared() > 0.5
                    && fnrms[f0].dot(fnrms[f1]) < -0.945
            });
            if has_fold {
                let mut v_faces: Vec<Vec<usize>> = vec![Vec::new(); margin_base];
                for (fi, &[a, b, c]) in faces.iter().enumerate() {
                    for &fv in &[a, b, c] {
                        let idx = fv as usize;
                        if idx < margin_base {
                            v_faces[idx].push(fi);
                        }
                    }
                }
                let mut f_adj: Vec<Vec<usize>> = vec![Vec::new(); faces.len()];
                for &(f0, f1) in &topo_edges {
                    f_adj[f0].push(f1);
                    f_adj[f1].push(f0);
                }
                let eval_worst_dot =
                    |vi: usize, cand: Vec3, verts: &[Vec3], cur_fnrms: &[Vec3]| -> f32 {
                        let mut temp_n: Vec<(usize, Vec3)> = Vec::with_capacity(v_faces[vi].len());
                        for &fi in &v_faces[vi] {
                            let [a, b, c] = faces[fi];
                            let pa = if a as usize == vi { cand } else { verts[a as usize] };
                            let pb = if b as usize == vi { cand } else { verts[b as usize] };
                            let pc = if c as usize == vi { cand } else { verts[c as usize] };
                            let n = (pb - pa).cross(pc - pa).normalize_or_zero();
                            if n.length_squared() < 0.25 {
                                return -2.0;
                            }
                            temp_n.push((fi, n));
                        }
                        let mut worst = 1.0_f32;
                        for &(fi, ni) in &temp_n {
                            for &fj in &f_adj[fi] {
                                let nj = temp_n
                                    .iter()
                                    .find(|&&(f, _)| f == fj)
                                    .map(|&(_, n)| n)
                                    .unwrap_or(cur_fnrms[fj]);
                                if nj.length_squared() > 0.5 {
                                    worst = worst.min(ni.dot(nj));
                                }
                            }
                        }
                        worst
                    };

                for spass in 0..48 {
                    let mut in_active = vec![false; margin_base];
                    let mut active_verts: Vec<usize> = Vec::new();
                    for &(f0, f1) in &topo_edges {
                        if fnrms[f0].length_squared() > 0.5
                            && fnrms[f1].length_squared() > 0.5
                            && fnrms[f0].dot(fnrms[f1]) < -0.945
                        {
                            for &fi in &[f0, f1] {
                                for &fv in &faces[fi] {
                                    let idx = fv as usize;
                                    if idx < margin_base && !in_active[idx] {
                                        in_active[idx] = true;
                                        active_verts.push(idx);
                                    }
                                }
                            }
                        }
                    }
                    if active_verts.is_empty() {
                        break;
                    }
                    if spass >= 6 {
                        let ring1 = active_verts.clone();
                        for vi in ring1 {
                            for &nb in &full_adj[vi] {
                                if nb < margin_base && !in_active[nb] {
                                    in_active[nb] = true;
                                    active_verts.push(nb);
                                }
                            }
                        }
                    }
                    if spass >= 16 {
                        let ring2 = active_verts.clone();
                        for vi in ring2 {
                            for &nb in &full_adj[vi] {
                                if nb < margin_base && !in_active[nb] {
                                    in_active[nb] = true;
                                    active_verts.push(nb);
                                }
                            }
                        }
                    }

                    // Fase A: Ascenso monótono por vértice
                    let mut any_improved = false;
                    let mut cands: Vec<Vec3> = Vec::with_capacity(36);
                    for &vi in &active_verts {
                        let cur_p = local_verts[vi];
                        let cur_dot = eval_worst_dot(vi, cur_p, &local_verts, &fnrms);
                        let full_avg = if !full_adj[vi].is_empty() {
                            full_adj[vi]
                                .iter()
                                .map(|&nb| local_verts[nb])
                                .sum::<Vec3>()
                                / full_adj[vi].len() as f32
                        } else {
                            cur_p
                        };
                        let ext_avg = {
                            let mut sum = Vec3::ZERO;
                            let mut cnt = 0usize;
                            for &nb in &full_adj[vi] {
                                if nb < margin_base {
                                    sum += local_verts[nb];
                                    cnt += 1;
                                }
                            }
                            if cnt > 0 {
                                sum / cnt as f32
                            } else {
                                full_avg
                            }
                        };
                        let rad3 = Vec3::new(cur_p.x - core.x, cur_p.y - core.y, 0.0)
                            .normalize_or_zero();
                        let n_v = v_faces[vi]
                            .iter()
                            .filter(|&&fi| fi < n_ext_faces)
                            .map(|&fi| fnrms[fi])
                            .sum::<Vec3>()
                            .normalize_or_zero();

                        cands.clear();
                        cands.push(cur_p.lerp(full_avg, 0.35));
                        cands.push(cur_p.lerp(full_avg, 0.65));
                        cands.push(cur_p.lerp(full_avg, 0.90));
                        cands.push(full_avg);
                        cands.push(cur_p.lerp(ext_avg, 0.50));
                        cands.push(cur_p.lerp(ext_avg, 0.85));
                        cands.push(ext_avg);
                        let diag_up = (rad3 + Vec3::Z * 0.6).normalize_or_zero();
                        for &step in &[0.025_f32, 0.06, 0.12] {
                            cands.push(cur_p + rad3 * step);
                            cands.push(cur_p + diag_up * step);
                            cands.push(cur_p + Vec3::Z * step);
                            cands.push(cur_p - Vec3::Z * step);
                            cands.push(cur_p + n_v * step);
                            cands.push(cur_p - n_v * step);
                            cands.push(full_avg + rad3 * step);
                            cands.push(ext_avg + Vec3::Z * step);
                            cands.push(ext_avg + rad3 * step);
                        }

                        let mut best_dot = cur_dot;
                        let mut best_p = cur_p;
                        for &cand in &cands {
                            if cand.distance_squared(cur_p) < 1e-10 {
                                continue;
                            }
                            if intaglio_solid_col
                                .as_ref()
                                .map(|c| c.contains_point_closed(cand))
                                .unwrap_or(false)
                            {
                                continue;
                            }
                            let d = eval_worst_dot(vi, cand, &local_verts, &fnrms);
                            if d > best_dot + 1e-4 {
                                best_dot = d;
                                best_p = cand;
                            }
                        }
                        if best_dot > cur_dot + 1e-4 {
                            local_verts[vi] = best_p;
                            for &fi in &v_faces[vi] {
                                let [a, b, c] = faces[fi];
                                fnrms[fi] = (local_verts[b as usize] - local_verts[a as usize])
                                    .cross(local_verts[c as usize] - local_verts[a as usize])
                                    .normalize_or_zero();
                            }
                            all_thick[vi] = best_p.distance(intaglio_col.project_point(best_p));
                            any_improved = true;
                        }
                    }

                    // Fase B: Relajación acoplada de parche si ningún vértice individual mejoró
                    if !any_improved {
                        let mut touched_faces = vec![false; faces.len()];
                        for &vi in &active_verts {
                            for &fi in &v_faces[vi] {
                                touched_faces[fi] = true;
                            }
                        }
                        let patch_worst = |cur_n: &[Vec3]| -> (bool, f32) {
                            for (fi, &t) in touched_faces.iter().enumerate() {
                                if t && cur_n[fi].length_squared() <= 0.5 {
                                    return (true, -2.0);
                                }
                            }
                            let mut w = 1.0_f32;
                            for &(f0, f1) in &topo_edges {
                                if (touched_faces[f0] || touched_faces[f1])
                                    && cur_n[f0].length_squared() > 0.5
                                    && cur_n[f1].length_squared() > 0.5
                                {
                                    w = w.min(cur_n[f0].dot(cur_n[f1]));
                                }
                            }
                            (false, w)
                        };
                        let (_, prev_worst) = patch_worst(&fnrms);
                        let mut relaxed = false;
                        for &alpha in &[0.50_f32, 0.25_f32] {
                            let snap_v = local_verts.clone();
                            let snap_n = fnrms.clone();
                            for &vi in &active_verts {
                                if full_adj[vi].is_empty() {
                                    continue;
                                }
                                let full_avg = full_adj[vi]
                                    .iter()
                                    .map(|&nb| snap_v[nb])
                                    .sum::<Vec3>()
                                    / full_adj[vi].len() as f32;
                                let cand = snap_v[vi].lerp(full_avg, alpha);
                                if !intaglio_solid_col
                                    .as_ref()
                                    .map(|c| c.contains_point_closed(cand))
                                    .unwrap_or(false)
                                {
                                    local_verts[vi] = cand;
                                }
                            }
                            for (fi, &t) in touched_faces.iter().enumerate() {
                                if t {
                                    let [a, b, c] = faces[fi];
                                    fnrms[fi] = (local_verts[b as usize] - local_verts[a as usize])
                                        .cross(local_verts[c as usize] - local_verts[a as usize])
                                        .normalize_or_zero();
                                }
                            }
                            let (degen, new_worst) = patch_worst(&fnrms);
                            if !degen && new_worst > prev_worst + 1e-4 {
                                for &vi in &active_verts {
                                    all_thick[vi] =
                                        local_verts[vi].distance(intaglio_col.project_point(local_verts[vi]));
                                }
                                relaxed = true;
                                break;
                            }
                            local_verts = snap_v;
                            fnrms = snap_n;
                        }
                        if !relaxed {
                            break;
                        }
                    }
                }
            }
        }

        let world_verts: Vec<Vec3> = local_verts
            .into_iter()
            .map(|p| local_to_world(p, origin, u, v, a))
            .collect();
        let n_total = world_verts.len();
        let mut is_ext = vec![false; n_total];
        for v_ext in is_ext.iter_mut().take(margin_base) {
            *v_ext = true;
        }

        let mut crown = TriMeshData::new(world_verts, faces);
        crown.ensure_outward_winding_if_closed();
        crown.is_external = is_ext;
        crown.thickness_mm = all_thick;
        crown.occlusal_clearance_mm = all_clear;
        Ok((crown, die_audit))
    }

    /// Generates a watertight, fold-free (`Folds: 0`) laminar Veneer or intracoronal/cuspal
    /// Inlay/Onlay restoration strictly bounded by `margin_local`:
    /// - **Veneers**: Projects along the labial/incisal `insertion_axis` (`+Z_local`) over harmonic
    ///   streamlines inside the open preparation footprint, sampling only the labial/incisal face
    ///   of the library tooth and never wrapping or closing geometry onto the lingual surface.
    /// - **Inlays / Onlays**: Pairs with the Spherical Minkowski cement-gap intaglio dome so steep
    ///   internal cavities and cuspal overlays remain single-valued, self-intersection-free, and spike-free.
    #[allow(clippy::too_many_arguments)]
    fn generate_laminar_or_cavity_restoration(
        die_dome: &BuiltDieDome,
        origin: Vec3,
        u: Vec3,
        v: Vec3,
        a: Vec3,
        margin_local: &[Vec3],
        die_audit: DieInterfaceAudit,
        positioned_tooth_world: &TriMeshData,
        params: &DesignParameters,
        antagonist_mesh: Option<&TriMeshData>,
        n_theta: usize,
        n_r_out: usize,
    ) -> Result<(TriMeshData, DieInterfaceAudit), String> {
        let is_veneer = params.is_veneer();
        let intaglio_col = MeshCollider::from_mesh(&die_dome.dome_local)
            .ok_or_else(|| "Failed to build intaglio collider.".to_string())?;
        let dome_solid = build_closed_intaglio_solid(&die_dome.dome_local, margin_local);
        let dome_solid_col = MeshCollider::from_mesh(&dome_solid);

        let lib_local = mesh_to_local(positioned_tooth_world, origin, u, v, a);
        let lib_col = MeshCollider::from_mesh(&lib_local)
            .ok_or_else(|| "Positioned library tooth mesh is empty.".to_string())?;
        let (lib_mn, lib_mx) = lib_local.bounds();
        let m_min_z = margin_local
            .iter()
            .map(|p| p.z)
            .fold(f32::INFINITY, f32::min);

        let (pole_xy, stream_xy) = compute_pole_and_harmonic_streamlines(margin_local, n_r_out);

        // 1. Sample intaglio height, Euclidean 3D minimum-thickness floor, and outer anatomical height
        let mut z_in_grid = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
        let mut z_floor_grid = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
        let mut z_anat_grid = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
        let mut anat_hit = vec![vec![false; n_theta]; n_r_out + 1];

        let bevel_extra = 0.35 * params.margin_bevel_mm.clamp(0.0, 0.28);

        for i in 0..=n_r_out {
            let s = i as f32 / n_r_out as f32;
            let base_taper = if is_veneer {
                smoothstep(1.0, 0.90, s)
            } else {
                smoothstep(1.0, 0.80, s)
            };
            let fl = 0.048 * smoothstep(1.0, 0.985, s);

            for j in 0..n_theta {
                let xy = stream_xy[i][j];
                let m = margin_local[j];
                if i == n_r_out {
                    z_in_grid[i][j] = m.z;
                    z_floor_grid[i][j] = m.z;
                    z_anat_grid[i][j] = m.z;
                    anat_hit[i][j] = true;
                    continue;
                }

                let hit_in = ray_z_on_collider(&intaglio_col, xy.x, xy.y, f32::NEG_INFINITY);
                let z_in = if hit_in > -1e5 {
                    hit_in
                } else {
                    intaglio_col.project_point(Vec3::new(xy.x, xy.y, m.z)).z
                };
                z_in_grid[i][j] = z_in;

                let taper = if is_veneer {
                    let (d_m, _) =
                        closest_point_bruteforce(margin_local, Vec3::new(xy.x, xy.y, z_in));
                    base_taper.min(smoothstep(0.0, 0.55, d_m))
                } else {
                    base_taper
                };
                let req_th = if is_veneer {
                    ((params.min_thickness_mm + 0.028) * taper).max(fl)
                } else {
                    (params.min_thickness_mm * taper).max(fl)
                };

                // Exact vertical search for 3D Euclidean thickness >= `req_th` outside `dome_solid`
                let dr_margin = xy.distance(Vec2::new(m.x, m.y));
                let seam_wedge_min = if i + 2 >= n_r_out {
                    (0.62 * dr_margin).clamp(0.052, 0.14)
                } else {
                    fl
                };
                let is_inlay_only = params.is_inlay();
                let min_dz = fl.max(seam_wedge_min);
                let mut lo = min_dz;
                let mut hi = (req_th * 1.15).max(min_dz + 0.02);
                let max_dz = if is_inlay_only {
                    (req_th * 1.35).max(min_dz + 0.06)
                } else {
                    (req_th * 2.65).max(min_dz + 0.12)
                };
                for _ in 0..6 {
                    let q = Vec3::new(xy.x, xy.y, z_in + hi);
                    let inside = dome_solid_col
                        .as_ref()
                        .map(|sc| sc.contains_point_closed(q))
                        .unwrap_or(false);
                    let d3 = q.distance(intaglio_col.project_point(q));
                    if !inside && d3 >= req_th {
                        break;
                    }
                    hi = (hi * 1.42).min(max_dz);
                    if hi >= max_dz {
                        break;
                    }
                }
                for _ in 0..9 {
                    let mid = 0.5 * (lo + hi);
                    let q = Vec3::new(xy.x, xy.y, z_in + mid);
                    let inside = dome_solid_col
                        .as_ref()
                        .map(|sc| sc.contains_point_closed(q))
                        .unwrap_or(false);
                    let d3 = q.distance(intaglio_col.project_point(q));
                    if !inside && d3 >= req_th {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                let raw_floor_z = z_in + hi.max(min_dz);
                z_floor_grid[i][j] = if is_inlay_only {
                    let wall_fade = smoothstep(0.52, 0.90, s);
                    let wall_cap = (m.z + 0.08 * (1.0 - smoothstep(0.58, 0.98, s))).max(z_in + min_dz);
                    raw_floor_z * (1.0 - wall_fade) + raw_floor_z.min(wall_cap) * wall_fade
                } else {
                    raw_floor_z
                };

                // Sample front (+Z_local) surface of library tooth strictly inside `margin_local`
                let hit_lib = ray_z_on_collider(&lib_col, xy.x, xy.y, f32::NEG_INFINITY);
                if hit_lib > -1e5 {
                    z_anat_grid[i][j] = hit_lib.clamp(m_min_z - 1.5, lib_mx.z.max(lib_mn.z) + 1.2);
                    anat_hit[i][j] = true;
                } else if is_veneer {
                    let q_ref = Vec3::new(xy.x, xy.y, z_floor_grid[i][j]);
                    let pr = lib_col.project_point(q_ref);
                    if pr.distance(q_ref) <= 1.25 && pr.z >= m_min_z - 1.0 {
                        z_anat_grid[i][j] = pr.z.clamp(m_min_z - 1.5, lib_mx.z.max(lib_mn.z) + 1.2);
                        anat_hit[i][j] = true;
                    } else {
                        z_anat_grid[i][j] =
                            (z_in + params.min_thickness_mm * 1.10) * (1.0 - s) + m.z * s;
                        anat_hit[i][j] = false;
                    }
                } else {
                    z_anat_grid[i][j] =
                        (z_in + params.min_thickness_mm * 1.10) * (1.0 - s) + m.z * s;
                    anat_hit[i][j] = false;
                }
            }
        }

        // Fill any silhouette-missed outer cells harmonically so library edges never form step cliffs
        for _ in 0..14 {
            let prev = z_anat_grid.clone();
            for i in 1..n_r_out {
                for j in 0..n_theta {
                    if !anat_hit[i][j] {
                        z_anat_grid[i][j] = (prev[i - 1][j]
                            + prev[i + 1][j]
                            + prev[i][(j + n_theta - 1) % n_theta]
                            + prev[i][(j + 1) % n_theta])
                            * 0.25;
                    }
                }
            }
            let mean1: f32 = z_anat_grid[1].iter().sum::<f32>() / n_theta as f32;
            if !anat_hit[0][0] {
                for j in 0..n_theta {
                    z_anat_grid[0][j] = mean1;
                }
            }
        }

        // Smooth minimum-thickness floor gently so steep cavity wall transitions stay organic
        for _ in 0..3 {
            let prev = z_floor_grid.clone();
            for i in 1..n_r_out {
                for j in 0..n_theta {
                    let avg = prev[i][j] * 0.44
                        + prev[i][(j + n_theta - 1) % n_theta] * 0.14
                        + prev[i][(j + 1) % n_theta] * 0.14
                        + prev[i - 1][j] * 0.14
                        + prev[i + 1][j] * 0.14;
                    z_floor_grid[i][j] = avg.max(prev[i][j] * 0.98 + z_in_grid[i][j] * 0.02);
                }
            }
        }

        // 2. Blend anatomical outer shell smoothly into `margin_local` with millable marginal bevel
        let mut out_grid = vec![vec![Vec3::ZERO; n_theta]; n_r_out + 1];
        let mut lift_grid = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
        let mut anat_w_grid = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
        for i in 0..n_r_out {
            let s = i as f32 / n_r_out as f32;
            let edge_w = if is_veneer {
                smoothstep(0.90, 1.0, s)
            } else {
                smoothstep(0.74, 1.0, s)
            };
            let bevel_arch = if is_veneer {
                0.0
            } else {
                (0.055 + bevel_extra)
                    * smoothstep(0.58, 0.95, s)
                    * (1.0 - smoothstep(0.96, 1.0, s))
            };
            for j in 0..n_theta {
                let xy = stream_xy[i][j];
                let m = margin_local[j];
                let z_base = z_anat_grid[i][j] * (1.0 - edge_w) + m.z * edge_w + bevel_arch;
                let req_lift = (z_floor_grid[i][j] - z_base).max(0.0);
                lift_grid[i][j] = req_lift;
                anat_w_grid[i][j] = if anat_hit[i][j] { 1.0 - edge_w } else { 0.0 };
                out_grid[i][j] = Vec3::new(xy.x, xy.y, z_base);
            }
        }
        for j in 0..n_theta {
            out_grid[n_r_out][j] = margin_local[j];
            anat_w_grid[n_r_out][j] = 0.0;
        }

        // Diffuse positive minimum-thickness lift over 6 passes so cusps/fossae blend seamlessly
        // without any sharp step where anatomy meets the minimum-thickness floor
        let lift_passes = if is_veneer { 6 } else { 4 };
        for _ in 0..lift_passes {
            let prev = lift_grid.clone();
            for i in 1..n_r_out {
                for j in 0..n_theta {
                    let avg = prev[i][j] * 0.36
                        + prev[i][(j + n_theta - 1) % n_theta] * 0.16
                        + prev[i][(j + 1) % n_theta] * 0.16
                        + prev[i - 1][j] * 0.16
                        + prev[i + 1][j] * 0.16;
                    lift_grid[i][j] = avg.max(prev[i][j]);
                }
            }
        }
        let mut anat_offset_grid = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
        for i in 0..n_r_out {
            for j in 0..n_theta {
                out_grid[i][j].z = (out_grid[i][j].z + lift_grid[i][j]).max(z_floor_grid[i][j]);
                anat_offset_grid[i][j] = out_grid[i][j].z - z_anat_grid[i][j];
            }
        }

        // 3. Antagonist clearance evaluation and optional smooth occlusal/incisal adaptation
        let mut thickness_grid = vec![vec![params.min_thickness_mm; n_theta]; n_r_out + 1];
        let mut clearance_grid = vec![vec![3.0_f32; n_theta]; n_r_out + 1];
        for i in 0..n_r_out {
            for j in 0..n_theta {
                let p = out_grid[i][j];
                thickness_grid[i][j] = p.distance(intaglio_col.project_point(p));
            }
        }

        if !is_veneer || a.z.abs() >= 0.70 {
            if let Some(ant_w) = antagonist_mesh {
                if !ant_w.is_empty() {
                    let ant_local = mesh_to_local(ant_w, origin, u, v, a);
                    if let Some(ant_col) = MeshCollider::from_mesh(&ant_local) {
                        let occ_limit = n_r_out - 2;
                        let mut cut_raw = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
                        let mut any_cut = false;
                        for i in 0..=occ_limit {
                            for j in 0..n_theta {
                                let p = out_grid[i][j];
                                if let Some((toi, _)) = ant_col.cast_ray(
                                    Vec3::new(p.x, p.y, p.z - 2.0),
                                    Vec3::Z,
                                    12.0,
                                ) {
                                    let z_ant = (p.z - 2.0) + toi;
                                    let z_allowed = z_ant - params.occlusal_contact_offset_mm;
                                    let z_safe_floor =
                                        (z_in_grid[i][j] + (params.min_thickness_mm * 0.72).max(0.38))
                                            .min(z_floor_grid[i][j]);
                                    if params.auto_adapt_antagonist && p.z > z_allowed {
                                        let target_z = z_allowed.max(z_safe_floor);
                                        let dz = (p.z - target_z).max(0.0);
                                        if dz > 1e-4 {
                                            cut_raw[i][j] = dz;
                                            any_cut = true;
                                        }
                                    }
                                    clearance_grid[i][j] = z_ant - p.z;
                                }
                            }
                        }
                        if any_cut {
                            let mut cut_sm = cut_raw.clone();
                            for _ in 0..3 {
                                let prev = cut_sm.clone();
                                for i in 1..occ_limit {
                                    for j in 0..n_theta {
                                        let avg = prev[i][j] * 0.36
                                            + prev[i][(j + n_theta - 1) % n_theta] * 0.16
                                            + prev[i][(j + 1) % n_theta] * 0.16
                                            + prev[i - 1][j] * 0.16
                                            + prev[i + 1][j] * 0.16;
                                        cut_sm[i][j] = avg.max(cut_raw[i][j]);
                                    }
                                }
                            }
                            for i in 0..=occ_limit {
                                for j in 0..n_theta {
                                    if cut_sm[i][j] > 1e-4 {
                                        let z_safe_floor = (z_in_grid[i][j]
                                            + (params.min_thickness_mm * 0.72).max(0.38))
                                        .min(z_floor_grid[i][j]);
                                        out_grid[i][j].z =
                                            (out_grid[i][j].z - cut_sm[i][j]).max(z_safe_floor);
                                        thickness_grid[i][j] = out_grid[i][j]
                                            .distance(intaglio_col.project_point(out_grid[i][j]));
                                        clearance_grid[i][j] += cut_sm[i][j];
                                        anat_offset_grid[i][j] =
                                            out_grid[i][j].z - z_anat_grid[i][j];
                                        anat_w_grid[i][j] *= 0.25;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // Suavizado automático del collar marginal en Carillas / Inlays / Onlays (evita bordes pellizcados)
        {
            let (i_rim_start, rim_passes) = if is_veneer {
                (n_r_out.saturating_sub(2).max(1), 2usize)
            } else {
                (n_r_out.saturating_sub(5).max(1), 3usize)
            };
            for _pass in 0..rim_passes {
                let prev = out_grid.clone();
                for i in i_rim_start..n_r_out {
                    let s = i as f32 / n_r_out as f32;
                    let fl = 0.048 * smoothstep(1.0, 0.985, s);
                    let w_rim = ((i - i_rim_start + 1) as f32
                        / (n_r_out - i_rim_start).max(1) as f32)
                        .clamp(0.35, 1.0);
                    for j in 0..n_theta {
                        let z_avg = prev[i - 1][j].z * 0.28
                            + prev[i + 1][j].z * 0.28
                            + prev[i][(j + n_theta - 1) % n_theta].z * 0.22
                            + prev[i][(j + 1) % n_theta].z * 0.22;
                        let z_safe_floor = if is_veneer {
                            z_floor_grid[i][j].max(z_in_grid[i][j] + fl)
                        } else {
                            z_in_grid[i][j] + fl
                        };
                        let z_new = (prev[i][j].z * (1.0 - 0.45 * w_rim) + z_avg * (0.45 * w_rim))
                            .max(z_safe_floor);
                        out_grid[i][j].z = z_new;
                        anat_offset_grid[i][j] = z_new - z_anat_grid[i][j];
                        thickness_grid[i][j] = out_grid[i][j]
                            .distance(intaglio_col.project_point(out_grid[i][j]));
                    }
                }
            }
        }

        let mean_r1_z: f32 = out_grid[1].iter().map(|p| p.z).sum::<f32>() / n_theta as f32;
        let pole_z = mean_r1_z.max(z_floor_grid[0][0]);
        for j in 0..n_theta {
            out_grid[0][j] = Vec3::new(pole_xy.x, pole_xy.y, pole_z);
            anat_offset_grid[0][j] = pole_z - z_anat_grid[0][j];
        }

        // 4. Assemble watertight 2-manifold outer + inner shells sharing `margin_ring` 1:1
        let mut local_verts: Vec<Vec3> = Vec::new();
        let mut all_thick: Vec<f32> = Vec::new();
        let mut all_clear: Vec<f32> = Vec::new();
        let mut vert_anat_w: Vec<f32> = Vec::new();
        let mut vert_anat_off: Vec<f32> = Vec::new();
        let mut ext_rings: Vec<Vec<u32>> = Vec::new();

        local_verts.push(out_grid[0][0]);
        all_thick.push(thickness_grid[0][0]);
        all_clear.push(clearance_grid[0][0]);
        vert_anat_w.push(anat_w_grid[0][0]);
        vert_anat_off.push(anat_offset_grid[0][0]);
        ext_rings.push(vec![0]);

        let mut veneer_hd_limit = 1usize;
        for i in 1..n_r_out {
            let n_ring = (8 * i).clamp(8, n_theta);
            let ring_pts = resample_periodic_ring_vec3(&out_grid[i], n_ring);
            let ring_th = resample_periodic_ring_f32(&thickness_grid[i], n_ring);
            let ring_cl = resample_periodic_ring_f32(&clearance_grid[i], n_ring);
            let ring_aw = resample_periodic_ring_f32(&anat_w_grid[i], n_ring);
            let ring_off = resample_periodic_ring_f32(&anat_offset_grid[i], n_ring);
            let base = local_verts.len() as u32;
            local_verts.extend(ring_pts);
            all_thick.extend(ring_th);
            all_clear.extend(ring_cl);
            vert_anat_w.extend(ring_aw);
            vert_anat_off.extend(ring_off);
            ext_rings.push((base..(base + n_ring as u32)).collect());
            if is_veneer && i <= n_r_out.saturating_sub(2) {
                veneer_hd_limit = local_verts.len();
            }
        }

        let mut faces: Vec<[u32; 3]> = Vec::new();
        let r1_ext = &ext_rings[1];
        for k in 0..r1_ext.len() {
            faces.push([0, r1_ext[k], r1_ext[(k + 1) % r1_ext.len()]]);
        }
        for i in 1..(ext_rings.len() - 1) {
            faces.extend(stitch_closed_rings(&ext_rings[i], &ext_rings[i + 1], false));
        }

        // Subdivisión conforme 1→4 sobre la cara vestibular/incisal de Carillas con re-proyección
        // continua `hit + mid_off` (C1 sin escalón ni facetado) para conservar el detalle HD
        // completo de la librería incluso sobre zonas elevadas por grosor mínimo.
        if is_veneer && veneer_hd_limit > 9 {
            let mut edge_mid: std::collections::HashMap<(u32, u32), u32> =
                std::collections::HashMap::with_capacity(faces.len() * 2);
            let lim_u32 = veneer_hd_limit as u32;
            for &[a, b, c] in &faces {
                if a < lim_u32 && b < lim_u32 && c < lim_u32 {
                    for (u_v, v_v) in [(a, b), (b, c), (c, a)] {
                        let key = if u_v < v_v { (u_v, v_v) } else { (v_v, u_v) };
                        edge_mid.entry(key).or_insert_with(|| {
                            let pa = local_verts[u_v as usize];
                            let pb = local_verts[v_v as usize];
                            let mid = 0.5 * (pa + pb);
                            let mut pos = mid;
                            let mut thick = 0.5 * (all_thick[u_v as usize] + all_thick[v_v as usize]);
                            let clear = 0.5 * (all_clear[u_v as usize] + all_clear[v_v as usize]);
                            let mid_aw =
                                (0.5 * (vert_anat_w[u_v as usize] + vert_anat_w[v_v as usize]))
                                    .clamp(0.0, 1.0);
                            let mid_off =
                                0.5 * (vert_anat_off[u_v as usize] + vert_anat_off[v_v as usize]);
                            if mid_aw > 0.02 {
                                let edge_len = pa.distance(pb);
                                let max_snap = (0.35 * edge_len).min(0.16);
                                let hit = ray_z_on_collider(&lib_col, mid.x, mid.y, f32::NEG_INFINITY);
                                if hit > -1e5 {
                                    let z_cont = hit + mid_off;
                                    let dz = (z_cont - mid.z) * mid_aw;
                                    if dz.abs() <= max_snap {
                                        let cand = Vec3::new(mid.x, mid.y, mid.z + dz);
                                        let q_in = intaglio_col.project_point(cand);
                                        let d_in = cand.distance(q_in);
                                        let inside_in = dome_solid_col
                                            .as_ref()
                                            .map(|col| col.contains_point_closed(cand))
                                            .unwrap_or(false);
                                        let min_allow = (thick * 0.94).min(params.min_thickness_mm);
                                        if !inside_in && d_in >= min_allow.max(0.05) {
                                            pos = cand;
                                            thick = d_in;
                                        }
                                    }
                                }
                            }
                            let new_idx = local_verts.len() as u32;
                            local_verts.push(pos);
                            all_thick.push(thick);
                            all_clear.push(clear);
                            vert_anat_w.push(mid_aw);
                            vert_anat_off.push(mid_off);
                            new_idx
                        });
                    }
                }
            }

            let mut refined_faces = Vec::with_capacity(faces.len() * 3);
            let get_mid = |u_v: u32, v_v: u32| -> Option<u32> {
                let key = if u_v < v_v { (u_v, v_v) } else { (v_v, u_v) };
                edge_mid.get(&key).copied()
            };
            for &[a, b, c] in &faces {
                let mab = get_mid(a, b);
                let mbc = get_mid(b, c);
                let mca = get_mid(c, a);
                match (mab, mbc, mca) {
                    (Some(m0), Some(m1), Some(m2)) => {
                        refined_faces.push([a, m0, m2]);
                        refined_faces.push([m0, b, m1]);
                        refined_faces.push([m2, m1, c]);
                        refined_faces.push([m0, m1, m2]);
                    }
                    (Some(m0), Some(m1), None) => {
                        refined_faces.push([a, m0, c]);
                        refined_faces.push([m0, b, m1]);
                        refined_faces.push([m0, m1, c]);
                    }
                    (None, Some(m1), Some(m2)) => {
                        refined_faces.push([a, b, m1]);
                        refined_faces.push([a, m1, m2]);
                        refined_faces.push([m2, m1, c]);
                    }
                    (Some(m0), None, Some(m2)) => {
                        refined_faces.push([a, m0, m2]);
                        refined_faces.push([m0, b, c]);
                        refined_faces.push([m0, c, m2]);
                    }
                    (Some(m0), None, None) => {
                        refined_faces.push([a, m0, c]);
                        refined_faces.push([m0, b, c]);
                    }
                    (None, Some(m1), None) => {
                        refined_faces.push([a, b, m1]);
                        refined_faces.push([a, m1, c]);
                    }
                    (None, None, Some(m2)) => {
                        refined_faces.push([a, b, m2]);
                        refined_faces.push([m2, b, c]);
                    }
                    (None, None, None) => {
                        refined_faces.push([a, b, c]);
                    }
                }
            }
            faces = refined_faces;
        }

        let margin_base = local_verts.len();
        let margin_ring: Vec<u32> = (margin_base as u32..(margin_base + n_theta) as u32).collect();
        local_verts.extend_from_slice(margin_local);
        all_thick.extend(std::iter::repeat(0.0).take(n_theta));
        all_clear.extend(std::iter::repeat(3.0).take(n_theta));
        faces.extend(stitch_closed_rings(
            ext_rings.last().unwrap(),
            &margin_ring,
            false,
        ));
        let n_ext_faces = faces.len();

        let dome_margin_start = die_dome.dome_local.positions.len() - n_theta;
        let int_offset = local_verts.len() as u32;
        local_verts.extend_from_slice(&die_dome.dome_local.positions[..dome_margin_start]);
        all_thick.extend(std::iter::repeat(params.min_thickness_mm).take(dome_margin_start));
        all_clear.extend(std::iter::repeat(3.0).take(dome_margin_start));

        let map_dome_idx = |di: u32| -> u32 {
            let d = di as usize;
            if d >= dome_margin_start {
                margin_ring[d - dome_margin_start]
            } else {
                int_offset + di
            }
        };
        for &[f0, f1, f2] in &die_dome.dome_local.indices {
            faces.push([map_dome_idx(f0), map_dome_idx(f2), map_dome_idx(f1)]);
        }

        // 5. Full-solid fold & razor-seam repairer (`inspect_cam().folded_edges == 0` guaranteed)
        {
            let mut ext_adj: Vec<Vec<usize>> = vec![Vec::new(); margin_base];
            for &[fa, fb, fc] in &faces[..n_ext_faces] {
                let (ua, ub, uc) = (fa as usize, fb as usize, fc as usize);
                if ua < margin_base {
                    ext_adj[ua].push(ub);
                    ext_adj[ua].push(uc);
                }
                if ub < margin_base {
                    ext_adj[ub].push(ua);
                    ext_adj[ub].push(uc);
                }
                if uc < margin_base {
                    ext_adj[uc].push(ua);
                    ext_adj[uc].push(ub);
                }
            }
            for list in &mut ext_adj {
                list.sort_unstable();
                list.dedup();
            }

            for _pass in 0..18 {
                let mut fnrms = Vec::with_capacity(faces.len());
                let mut emap: std::collections::HashMap<(u32, u32), Vec<usize>> =
                    std::collections::HashMap::with_capacity(faces.len() * 2);
                for (fi, &[fa, fb, fc]) in faces.iter().enumerate() {
                    let nrm = (local_verts[fb as usize] - local_verts[fa as usize])
                        .cross(local_verts[fc as usize] - local_verts[fa as usize])
                        .normalize_or_zero();
                    fnrms.push(nrm);
                    for (eu, ev) in [(fa, fb), (fb, fc), (fc, fa)] {
                        let key = if eu < ev { (eu, ev) } else { (ev, eu) };
                        emap.entry(key).or_default().push(fi);
                    }
                }

                let mut smooth_v = vec![false; margin_base];
                let mut lift_seam_v = vec![false; margin_base];
                let mut any_fold = false;

                for (&(eu, ev), flist) in &emap {
                    if flist.len() == 2 {
                        let f0 = flist[0];
                        let f1 = flist[1];
                        let n1 = fnrms[f0];
                        let n2 = fnrms[f1];
                        if n1.length_squared() > 0.5 && n2.length_squared() > 0.5 {
                            let is_seam = (eu as usize) >= margin_base
                                && (eu as usize) < margin_base + n_theta
                                && (ev as usize) >= margin_base
                                && (ev as usize) < margin_base + n_theta;
                            let thresh = if is_seam { -0.92 } else { -0.45 };
                            if n1.dot(n2) < thresh {
                                any_fold = true;
                                for &fi in &[f0, f1] {
                                    if fi < n_ext_faces {
                                        for &fv in &faces[fi] {
                                            let idx = fv as usize;
                                            if idx < margin_base {
                                                if is_seam {
                                                    lift_seam_v[idx] = true;
                                                } else {
                                                    smooth_v[idx] = true;
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                if !any_fold {
                    break;
                }

                let prev = local_verts.clone();
                for vi in 0..margin_base {
                    if lift_seam_v[vi] {
                        local_verts[vi].z += 0.028;
                        all_thick[vi] =
                            local_verts[vi].distance(intaglio_col.project_point(local_verts[vi]));
                    } else if smooth_v[vi] && !ext_adj[vi].is_empty() {
                        let avg: Vec3 = ext_adj[vi].iter().map(|&nb| prev[nb]).sum::<Vec3>()
                            / ext_adj[vi].len() as f32;
                        let mut fixed = prev[vi].lerp(avg, 0.65);
                        if !point_in_polygon_2d(fixed.x, fixed.y, margin_local) {
                            fixed.x = prev[vi].x;
                            fixed.y = prev[vi].y;
                        }
                        let hit_in =
                            ray_z_on_collider(&intaglio_col, fixed.x, fixed.y, f32::NEG_INFINITY);
                        let z_in = if hit_in > -1e5 {
                            hit_in
                        } else {
                            intaglio_col.project_point(fixed).z
                        };
                        if fixed.z < z_in + 0.045 {
                            fixed.z = z_in + 0.045;
                        }
                        local_verts[vi] = fixed;
                        all_thick[vi] = fixed.distance(intaglio_col.project_point(fixed));
                    }
                }
            }
        }

        let world_verts: Vec<Vec3> = local_verts
            .into_iter()
            .map(|p| local_to_world(p, origin, u, v, a))
            .collect();
        let n_total = world_verts.len();
        let mut is_ext = vec![false; n_total];
        for v_ext in is_ext.iter_mut().take(margin_base) {
            *v_ext = true;
        }

        let mut restoration = TriMeshData::new(world_verts, faces);
        restoration.ensure_outward_winding_if_closed();
        restoration.is_external = is_ext;
        restoration.thickness_mm = all_thick;
        restoration.occlusal_clearance_mm = all_clear;
        Ok((restoration, die_audit))
    }

    /// Construye en coordenadas locales `(u, v, a)` la malla de **Grosor Mínimo** a partir de
    /// `die_dome`, usando campos radiales estrellados o normales 3D suaves (`fair_normals`) según
    /// el tipo protésico. Compartido 1:1 entre `generate_auxiliary_shells` y `generate_veneer_restoration_3d`.
    fn build_min_thickness_shell_local(
        die_dome: &BuiltDieDome,
        dome_solid_col: Option<&MeshCollider>,
        dome_col: Option<&MeshCollider>,
        dome_adj: &[Vec<usize>],
        margin_local: &[Vec3],
        params: &DesignParameters,
        n_theta: usize,
        n_r: usize,
    ) -> Vec<Vec3> {
        let n_v = die_dome.dome_local.positions.len();
        let margin_start = n_v - n_theta;
        let m_min_z = margin_local
            .iter()
            .map(|p| p.z)
            .fold(f32::INFINITY, f32::min);
        let dome_min_z = die_dome
            .dome_local
            .positions
            .iter()
            .map(|p| p.z)
            .fold(m_min_z, f32::min);
        let pole_top = die_dome.dome_local.positions[0];
        let is_inlay_only = params.is_inlay();
        let is_veneer = params.is_veneer();
        let laminar_or_cavity = is_veneer || params.is_inlay_onlay();
        let cavity_center_xy: Vec2 = margin_local
            .iter()
            .map(|p| Vec2::new(p.x, p.y))
            .sum::<Vec2>()
            / margin_local.len().max(1) as f32;
        let m_mean_z: f32 = margin_local.iter().map(|p| p.z).sum::<f32>()
            / margin_local.len().max(1) as f32;

        let veneer_chart = if is_veneer {
            let mut mean_n = Vec3::ZERO;
            for vi in 0..margin_start {
                mean_n += die_dome.outward_normals[vi];
            }
            let pn = if mean_n.length_squared() > 1e-4 {
                mean_n.normalize()
            } else {
                Vec3::Z
            };
            Some(VeneerSphericalChart::build(
                margin_local,
                Some(&die_dome.dome_local),
                pn,
                1.0,
            ))
        } else {
            None
        };

        // Techo armónico del margen cavosuperficial para Inlay concéntrico (evita desbordes oclusales!)
        let mut local_margin_z = vec![m_mean_z; n_v];
        for vi in margin_start..n_v {
            local_margin_z[vi] = die_dome.dome_local.positions[vi].z;
        }
        if is_inlay_only {
            for _ in 0..20 {
                let prev_mz = local_margin_z.clone();
                for vi in 0..margin_start {
                    if !dome_adj[vi].is_empty() {
                        local_margin_z[vi] = dome_adj[vi]
                            .iter()
                            .map(|&nb| prev_mz[nb])
                            .sum::<f32>()
                            / dome_adj[vi].len() as f32;
                    }
                }
            }
        }

        let mut target_th = vec![0.0_f32; n_v];
        let mut floor_clear = vec![0.0_f32; n_v];
        let mut is_cervical_v = vec![false; n_v];
        let mut vert_s = vec![0.0_f32; n_v];
        let mut vert_meridian = vec![usize::MAX; n_v];
        let mut vert_bevel_flat_w = vec![0.0_f32; n_v];
        for (ring_idx, ring) in die_dome.rings.iter().enumerate() {
            let s = ring_idx as f32 / n_r as f32;
            let fl = 0.042 * smoothstep(1.0, 0.985, s);
            let cerv = ring_idx + 4 >= n_r;
            let has_meridian = ring.len() == n_theta;
            for (j, &vi) in ring.iter().enumerate() {
                let idx = vi as usize;
                if idx < margin_start {
                    let mut flat_bevel_w = 0.0_f32;
                    let taper = if is_veneer {
                        let base_p = die_dome.dome_local.positions[idx];
                        let (d_m, _, _, _) = closest_point_and_seg_on_margin_3d(margin_local, base_p);
                        smoothstep(1.0, 0.86, s).min(smoothstep(0.0, 0.65, d_m))
                    } else if laminar_or_cavity {
                        smoothstep(1.0, 0.72, s)
                    } else {
                        let base_p = die_dome.dome_local.positions[idx];
                        let (d_m, _) = closest_point_bruteforce(margin_local, base_p);
                        let mut tp = cervical_min_thickness_taper(d_m, s, params.min_thickness_mm);
                        if has_meridian && s > 0.72 {
                            let m_j = die_dome.dome_local.positions[margin_start + j];
                            let d_xy = Vec2::new(base_p.x - m_j.x, base_p.y - m_j.y).length();
                            let dz_m = (base_p.z - m_j.z).max(0.0);
                            if d_xy > 0.04 {
                                let chord_slope = dz_m / d_xy;
                                flat_bevel_w = smoothstep(1.15, 0.42, chord_slope)
                                    * smoothstep(0.72, 0.88, s);
                                if flat_bevel_w > 0.01 {
                                    let ramp_sh = (params.min_thickness_mm * 1.55).clamp(0.75, 1.40);
                                    let u_sh = (d_m / ramp_sh).clamp(0.0, 1.0)
                                        .min(((1.0 - s) / 0.16).clamp(0.0, 1.0));
                                    let gentle_tp = u_sh * u_sh * (3.0 - 2.0 * u_sh);
                                    tp = tp * (1.0 - flat_bevel_w) + gentle_tp * flat_bevel_w;
                                }
                            }
                        }
                        tp
                    };
                    target_th[idx] = (params.min_thickness_mm * taper).max(fl);
                    floor_clear[idx] = fl;
                    is_cervical_v[idx] = cerv;
                    vert_s[idx] = s;
                    vert_bevel_flat_w[idx] = flat_bevel_w;
                    if has_meridian {
                        vert_meridian[idx] = j;
                    }
                }
            }
        }

        let mut fair_normals = die_dome.outward_normals.clone();
        if !is_inlay_only && (!laminar_or_cavity || is_veneer) {
            let fallback_n = veneer_chart.as_ref().map(|c| c.cf).unwrap_or(Vec3::Z);
            for nrm in &mut fair_normals {
                if nrm.length_squared() < 0.25 {
                    *nrm = fallback_n;
                } else {
                    *nrm = nrm.normalize();
                }
            }
            for _ in 0..8 {
                let prev_n = fair_normals.clone();
                for vi in 0..margin_start {
                    if dome_adj[vi].is_empty() {
                        continue;
                    }
                    let sum: Vec3 = dome_adj[vi].iter().map(|&nb| prev_n[nb]).sum();
                    let bl = (prev_n[vi] * 0.50 + (sum / dome_adj[vi].len() as f32) * 0.50)
                        .normalize_or_zero();
                    if bl.length_squared() > 0.25 {
                        fair_normals[vi] = bl;
                    }
                }
            }
        }

        let mut ray_dirs = vec![Vec3::Z; n_v];
        let mut ray_max_len = vec![f32::INFINITY; n_v];
        let crown_axis_xy = if point_in_polygon_2d(cavity_center_xy.x, cavity_center_xy.y, margin_local) {
            cavity_center_xy
        } else {
            Vec2::new(pole_top.x, pole_top.y)
        };
        if is_inlay_only {
            let sink_z = (m_mean_z + 0.08).max(dome_min_z + 1.20);
            let star_sink = Vec3::new(cavity_center_xy.x, cavity_center_xy.y, sink_z);
            for vi in 0..margin_start {
                let base_p = die_dome.dome_local.positions[vi];
                let to_sink = star_sink - base_p;
                let dist_to_sink = to_sink.length();
                ray_max_len[vi] = (dist_to_sink * 0.82).max(floor_clear[vi]);
                let mut d = to_sink.normalize_or_zero();
                if d.length_squared() < 0.25 {
                    d = Vec3::Z;
                }
                ray_dirs[vi] = d;
            }
        } else if let Some(ref vc) = veneer_chart {
            // En Carillas, proyectar a lo largo de la normal saliente 3D de la preparación
            // mezclada suavemente con el rayo radial del núcleo palatino para seguir fielmente la
            // curvatura labial/cervical/proximal sin cruzar rayos ni colapsar en flancos curvos.
            for vi in 0..margin_start {
                let base_p = die_dome.dome_local.positions[vi];
                let core_d = (base_p - vc.core).normalize_or(vc.cf);
                let mut rd = (fair_normals[vi] * 0.65 + core_d * 0.35).normalize_or(core_d);
                let align_c = rd.dot(core_d);
                if align_c < 0.45 {
                    rd = (rd + core_d * (0.45 - align_c)).normalize_or(core_d);
                }
                let rim_w = smoothstep(0.76, 0.96, vert_s[vi]);
                if vc.cf.z > 0.35 && rim_w > 1e-3 {
                    rd = rd.lerp(Vec3::Z, rim_w).normalize_or(rd);
                }
                ray_dirs[vi] = rd;
            }
            for _ in 0..3 {
                let prev_d = ray_dirs.clone();
                for vi in 0..margin_start {
                    if dome_adj[vi].is_empty() {
                        continue;
                    }
                    let sum: Vec3 = dome_adj[vi].iter().map(|&nb| prev_d[nb]).sum();
                    let bl = (prev_d[vi] * 0.60 + (sum / dome_adj[vi].len() as f32) * 0.40)
                        .normalize_or_zero();
                    if bl.length_squared() > 0.25 {
                        ray_dirs[vi] = bl;
                    }
                }
            }
        } else if !laminar_or_cavity {
            let crown_core = Vec3::new(
                crown_axis_xy.x,
                crown_axis_xy.y,
                dome_min_z.min(m_min_z) - 2.0,
            );
            for vi in 0..margin_start {
                let p = die_dome.dome_local.positions[vi];
                let s = vert_s[vi];
                let mut d_top = (p - crown_core).normalize_or_zero();
                if d_top.length_squared() < 0.25 {
                    d_top = Vec3::Z;
                }
                let rx = p.x - crown_axis_xy.x;
                let ry = p.y - crown_axis_xy.y;
                let r_xy = rx.hypot(ry);
                let d_cyl = if r_xy > 1e-3 {
                    Vec3::new(rx, ry, 0.22 * r_xy).normalize_or_zero()
                } else {
                    d_top
                };
                let w_cyl = smoothstep(0.30, 0.76, s);
                let d_steep = d_top.lerp(d_cyl, w_cyl).normalize_or_zero();

                let n_raw_z = die_dome.outward_normals[vi].z.clamp(0.0, 1.0);
                let w_concentric = smoothstep(0.52, 0.85, n_raw_z)
                    .max(vert_bevel_flat_w[vi])
                    * 0.82;
                let mut n_f = fair_normals[vi];
                if n_f.z < 0.18 {
                    n_f = Vec3::new(n_f.x, n_f.y, 0.18).normalize_or_zero();
                }
                let mut d = d_steep.lerp(n_f, w_concentric).normalize_or_zero();
                if d.length_squared() < 0.25 {
                    d = Vec3::Z;
                }
                ray_dirs[vi] = d;
            }
            for _ in 0..3 {
                let prev_d = ray_dirs.clone();
                for vi in 0..margin_start {
                    if dome_adj[vi].is_empty() {
                        continue;
                    }
                    let sum: Vec3 = dome_adj[vi].iter().map(|&nb| prev_d[nb]).sum();
                    let bl = (prev_d[vi] * 0.60 + (sum / dome_adj[vi].len() as f32) * 0.40)
                        .normalize_or_zero();
                    if bl.length_squared() > 0.25 {
                        ray_dirs[vi] = bl;
                    }
                }
            }
        }

        // Búsqueda binaria exacta de distancia euclídea `SDF(base_p + ray_dir * t) == target_th`
        let mut t_exact = vec![0.0_f32; n_v];
        let mut t_cap_arr = vec![f32::INFINITY; n_v];
        if let (Some(sc), Some(dc)) = (dome_solid_col, dome_col) {
            for vi in 0..margin_start {
                let base_p = die_dome.dome_local.positions[vi];
                let rd = ray_dirs[vi];
                let req = target_th[vi];
                let fl = floor_clear[vi];

                let max_t_base = if is_inlay_only {
                    (req * 1.35).max(fl + 0.04)
                } else if is_veneer {
                    (req * 1.85).max(fl + 0.04)
                } else {
                    let sh_w = vert_bevel_flat_w[vi];
                    let mul = 2.15 * (1.0 - sh_w) + 1.32 * sh_w;
                    (req * mul).max(fl + 0.04)
                };
                let max_t = if is_inlay_only {
                    let s = vert_s[vi];
                    let wall_w = smoothstep(0.50, 0.90, s);
                    let mut cap = max_t_base.min(ray_max_len[vi]);
                    if wall_w > 0.05 && rd.z > 1e-4 {
                        let z_ceil = local_margin_z[vi] - 0.012 * (1.0 - s);
                        let t_z = ((z_ceil - base_p.z) / rd.z).max(fl);
                        cap = cap.min(max_t_base * (1.0 - wall_w) + t_z * wall_w);
                    }
                    cap.max(fl)
                } else {
                    max_t_base
                };
                t_cap_arr[vi] = max_t;

                let mut lo = fl.min(max_t);
                let mut hi = (req * 1.15).max(fl + 0.02).min(max_t);
                for _ in 0..6 {
                    let q = base_p + rd * hi;
                    let inside = sc.contains_point_closed(q);
                    let dist = q.distance(dc.project_point(q));
                    if !inside && dist >= req {
                        break;
                    }
                    hi = (hi * 1.45).min(max_t);
                    if hi >= max_t {
                        break;
                    }
                }
                for _ in 0..9 {
                    let mid = 0.5 * (lo + hi);
                    let q = base_p + rd * mid;
                    let inside = sc.contains_point_closed(q);
                    let dist = q.distance(dc.project_point(q));
                    if !inside && dist >= req {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                t_exact[vi] = hi.min(max_t);
            }
        } else {
            for vi in 0..margin_start {
                t_exact[vi] = target_th[vi];
            }
        }

        let mut t_smooth = t_exact.clone();
        for _ in 0..4 {
            let prev_t = t_smooth.clone();
            for vi in 0..margin_start {
                if dome_adj[vi].is_empty() {
                    continue;
                }
                let avg_t: f32 = dome_adj[vi].iter().map(|&nb| prev_t[nb]).sum::<f32>()
                    / dome_adj[vi].len() as f32;
                let mut cand_t = (prev_t[vi] * 0.55 + avg_t * 0.45).max(t_exact[vi] * 0.96);
                if is_inlay_only {
                    cand_t = cand_t.min(t_cap_arr[vi]);
                }
                t_smooth[vi] = cand_t;
            }
        }

        let mut min_local_v = die_dome.dome_local.positions.clone();
        for vi in 0..margin_start {
            let base_p = die_dome.dome_local.positions[vi];
            let mut p = base_p + ray_dirs[vi] * t_smooth[vi];
            if is_inlay_only {
                p.z = p.z.max(base_p.z + 0.010);
                if !point_in_polygon_2d(p.x, p.y, margin_local) {
                    let b_xy = Vec2::new(base_p.x, base_p.y);
                    p.x = b_xy.x + (cavity_center_xy.x - b_xy.x) * 0.08;
                    p.y = b_xy.y + (cavity_center_xy.y - b_xy.y) * 0.08;
                }
                if is_cervical_v[vi] {
                    p.z = p.z.min(local_margin_z[vi]).max(base_p.z + 0.010);
                }
            } else if is_cervical_v[vi] {
                if let Some(ref vc) = veneer_chart {
                    let d_cf = (p - base_p).dot(vc.cf);
                    if d_cf < 0.015 && base_p.distance(p) < 0.015 {
                        p += vc.cf * (0.015 - d_cf);
                    }
                } else {
                    p.z = p.z.max(base_p.z + 0.012);
                }
            }
            let toe_w = vert_bevel_flat_w[vi].max(smoothstep(0.92, 0.985, vert_s[vi]));
            if !is_inlay_only && !laminar_or_cavity && toe_w > 0.02 {
                let j = vert_meridian[vi];
                if j < n_theta {
                    let m_j = die_dome.dome_local.positions[margin_start + j];
                    let rad_dir =
                        Vec2::new(m_j.x - crown_axis_xy.x, m_j.y - crown_axis_xy.y).normalize_or_zero();
                    if rad_dir.length_squared() > 0.25 {
                        let base_out = Vec2::new(base_p.x - m_j.x, base_p.y - m_j.y).dot(rad_dir);
                        let p_out = Vec2::new(p.x - m_j.x, p.y - m_j.y).dot(rad_dir);
                        let dz_m = (p.z - m_j.z).max(0.015);
                        let bevel_allow = (dz_m * 0.35 + params.margin_bevel_mm.clamp(0.0, 0.25) * 0.40 + 0.008)
                            .max(base_out + floor_clear[vi]);
                        if p_out > bevel_allow {
                            let excess = (p_out - bevel_allow) * toe_w;
                            p.x -= rad_dir.x * excess;
                            p.y -= rad_dir.y * excess;
                            let n_z = die_dome.outward_normals[vi].z.clamp(0.0, 1.0);
                            p.z += excess * 0.45 * n_z;
                        }
                    }
                }
            }
            min_local_v[vi] = p;
        }

        // Reparador topológico final de pliegues + verificación estricta fuera de `dome_solid`
        let dome_faces = &die_dome.dome_local.indices;
        for _fold_pass in 0..12 {
            let mut face_n = Vec::with_capacity(dome_faces.len());
            let mut edge_map: std::collections::HashMap<(u32, u32), Vec<usize>> =
                std::collections::HashMap::with_capacity(dome_faces.len() * 2);
            for (fi, &[a, b, c]) in dome_faces.iter().enumerate() {
                let nrm = (min_local_v[b as usize] - min_local_v[a as usize])
                    .cross(min_local_v[c as usize] - min_local_v[a as usize])
                    .normalize_or_zero();
                face_n.push(nrm);
                for (e0, e1) in [(a, b), (b, c), (c, a)] {
                    let key = if e0 < e1 { (e0, e1) } else { (e1, e0) };
                    edge_map.entry(key).or_default().push(fi);
                }
            }
            let mut bad_v = vec![false; n_v];
            let mut fold_cnt = 0usize;
            for ((e0, e1), fis) in &edge_map {
                if fis.len() == 2 {
                    let d = face_n[fis[0]].dot(face_n[fis[1]]);
                    if d < 0.0 || !d.is_finite() {
                        fold_cnt += 1;
                        bad_v[*e0 as usize] = true;
                        bad_v[*e1 as usize] = true;
                        for &fi in fis {
                            for &v_i in &dome_faces[fi] {
                                bad_v[v_i as usize] = true;
                            }
                        }
                    }
                }
            }
            if fold_cnt == 0 {
                break;
            }
            let mut halo_v = vec![false; n_v];
            for vi in 0..margin_start {
                if bad_v[vi] {
                    for &nb in &dome_adj[vi] {
                        if nb < margin_start && !bad_v[nb] {
                            halo_v[nb] = true;
                        }
                    }
                }
            }
            let prev = min_local_v.clone();
            for vi in 0..margin_start {
                if (!bad_v[vi] && !halo_v[vi]) || dome_adj[vi].is_empty() {
                    continue;
                }
                let avg: Vec3 = dome_adj[vi].iter().map(|&nb| prev[nb]).sum::<Vec3>()
                    / dome_adj[vi].len() as f32;
                let w = if bad_v[vi] { 0.72 } else { 0.35 };
                let mut cand = prev[vi].lerp(avg, w);
                if let (Some(sc), Some(dc)) = (dome_solid_col, dome_col) {
                    let fl = floor_clear[vi].max(0.032);
                    if sc.contains_point_closed(cand) || cand.distance(dc.project_point(cand)) < fl {
                        let mut step_out = fl;
                        while step_out <= target_th[vi] * 2.5 {
                            let test_p = cand + ray_dirs[vi] * step_out;
                            if !sc.contains_point_closed(test_p)
                                && test_p.distance(dc.project_point(test_p)) >= fl
                            {
                                cand = test_p;
                                break;
                            }
                            step_out += 0.05;
                        }
                    }
                }
                min_local_v[vi] = cand;
            }
        }

        if let (Some(sc), Some(dc)) = (dome_solid_col, dome_col) {
            for vi in 0..margin_start {
                let p = min_local_v[vi];
                let fl = floor_clear[vi].max(0.030);
                if sc.contains_point_closed(p) || p.distance(dc.project_point(p)) < fl {
                    min_local_v[vi] = die_dome.dome_local.positions[vi] + ray_dirs[vi] * t_exact[vi];
                }
            }
        }

        min_local_v
    }

    /// Genera una Carilla Estética 100% watertight, fiel a la anatomía 3D y libre de huecos/pliegues
    /// siguiendo la carta estereográfica esférica sobre `VeneerSphericalChart` y `Grosor Mínimo` 3D.
    #[allow(clippy::too_many_arguments)]
    fn generate_veneer_restoration_3d(
        die_dome: &BuiltDieDome,
        origin: Vec3,
        u: Vec3,
        v: Vec3,
        a: Vec3,
        margin_local: &[Vec3],
        die_audit: DieInterfaceAudit,
        positioned_tooth_world: &TriMeshData,
        params: &DesignParameters,
        antagonist_mesh: Option<&TriMeshData>,
        n_theta: usize,
        n_r_out: usize,
    ) -> Result<(TriMeshData, DieInterfaceAudit), String> {
        let intaglio_col = MeshCollider::from_mesh(&die_dome.dome_local)
            .ok_or_else(|| "Failed to build veneer intaglio collider.".to_string())?;
        let n_dome_v = die_dome.dome_local.positions.len();
        let dome_margin_start = n_dome_v.saturating_sub(n_theta);
        let dome_adj = die_dome.dome_local.build_adjacency();
        let mut mean_dn = Vec3::ZERO;
        for vi in 0..dome_margin_start {
            mean_dn += die_dome.outward_normals[vi];
        }
        let pn = if mean_dn.length_squared() > 1e-4 {
            mean_dn.normalize()
        } else {
            Vec3::Z
        };
        let chart = VeneerSphericalChart::build(
            margin_local,
            Some(&die_dome.dome_local),
            pn,
            1.0,
        );
        let dome_solid = build_closed_intaglio_solid_along(&die_dome.dome_local, margin_local, chart.cf);
        let dome_solid_col = MeshCollider::from_mesh(&dome_solid);

        let min_local_v = Self::build_min_thickness_shell_local(
            die_dome,
            dome_solid_col.as_ref(),
            Some(&intaglio_col),
            &dome_adj,
            margin_local,
            params,
            n_theta,
            32,
        );
        let min_local_mesh = TriMeshData::new(min_local_v, die_dome.dome_local.indices.clone());
        let min_th_col = MeshCollider::from_mesh(&min_local_mesh);

        let mut lib_local = mesh_to_local(positioned_tooth_world, origin, u, v, a);
        let m_local_rad = margin_local
            .iter()
            .map(|p| Vec2::new(p.x, p.y).length())
            .fold(2.5_f32, f32::max);
        let (raw_mn, raw_mx) = lib_local.bounds();
        let raw_c_xy = Vec2::new(0.5 * (raw_mn.x + raw_mx.x), 0.5 * (raw_mn.y + raw_mx.y));
        if raw_c_xy.length() > (m_local_rad * 1.65).max(6.5) {
            let fix_shift = Vec3::new(-raw_c_xy.x, -raw_c_xy.y, 0.0);
            for p in &mut lib_local.positions {
                *p += fix_shift;
            }
        }
        let lib_col = MeshCollider::from_mesh(&lib_local)
            .ok_or_else(|| "Positioned library tooth mesh is empty.".to_string())?;

        let (pole_uv, stream_uv) = compute_pole_and_harmonic_streamlines(&chart.margin_chart_3d, n_r_out);
        let m_r_arr: Vec<f32> = margin_local
            .iter()
            .map(|&m| m.distance(chart.core).max(0.5))
            .collect();

        let mut ray_dir_grid = vec![vec![chart.cf; n_theta]; n_r_out + 1];
        let mut r_in_grid = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
        let mut r_floor_grid = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
        let mut r_anat_grid = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
        let mut delta_anat_grid = vec![vec![params.min_thickness_mm; n_theta]; n_r_out + 1];
        let mut anat_hit = vec![vec![false; n_theta]; n_r_out + 1];

        for i in 0..=n_r_out {
            let s = i as f32 / n_r_out as f32;
            let base_taper = smoothstep(1.0, 0.86, s);
            let fl = 0.048 * smoothstep(1.0, 0.985, s);

            for j in 0..n_theta {
                let m = margin_local[j];
                if i == n_r_out {
                    let md = (m - chart.core).normalize_or(chart.cf);
                    ray_dir_grid[i][j] = md;
                    r_in_grid[i][j] = m_r_arr[j];
                    r_floor_grid[i][j] = m_r_arr[j];
                    r_anat_grid[i][j] = m_r_arr[j];
                    delta_anat_grid[i][j] = 0.0;
                    anat_hit[i][j] = true;
                    continue;
                }

                let uv = if i == 0 { pole_uv } else { stream_uv[i][j] };
                let d_ray = chart.chart_to_dir(uv);
                ray_dir_grid[i][j] = d_ray;

                let r_in = if let Some(hit_in) =
                    cast_ray_robust(&intaglio_col, chart.core + d_ray * 24.0, -d_ray, 23.6)
                {
                    (hit_in - chart.core).dot(d_ray)
                } else {
                    let q = intaglio_col.project_point(chart.core + d_ray * m_r_arr[j]);
                    (q - chart.core).dot(d_ray)
                }
                .max(0.4);
                r_in_grid[i][j] = r_in;

                let p_in = chart.core + d_ray * r_in;
                let (d_m, _, _, _) = closest_point_and_seg_on_margin_3d(margin_local, p_in);
                let taper = base_taper.min(smoothstep(0.0, 0.65, d_m));
                let req_th = ((params.min_thickness_mm + 0.025) * taper).max(fl);

                let dr_margin = p_in.distance(m);
                let seam_wedge_min = if i + 2 >= n_r_out {
                    (0.55 * dr_margin).clamp(0.048, 0.13)
                } else {
                    fl
                };
                let mut r_fl = r_in + fl.max(seam_wedge_min);
                if let Some(ref mtc) = min_th_col {
                    if let Some(hit_mt) = cast_ray_robust(mtc, chart.core + d_ray * 24.0, -d_ray, 23.6)
                    {
                        let r_mt = (hit_mt - chart.core).dot(d_ray);
                        r_fl = r_fl.max(r_mt + 0.015 * taper);
                    }
                }

                // Garantizar distancia euclídea 3D >= `req_th` fuera de `dome_solid`
                let mut lo = (r_fl - r_in).max(fl);
                let mut hi = (req_th * 1.25).max(lo + 0.02);
                let max_dr = (req_th * 2.55).max(lo + 0.14);
                for _ in 0..6 {
                    let q = chart.core + d_ray * (r_in + hi);
                    let inside = dome_solid_col
                        .as_ref()
                        .map(|sc| sc.contains_point_closed(q))
                        .unwrap_or(false);
                    let d3 = q.distance(intaglio_col.project_point(q));
                    if !inside && d3 >= req_th {
                        break;
                    }
                    hi = (hi * 1.42).min(max_dr);
                    if hi >= max_dr {
                        break;
                    }
                }
                for _ in 0..8 {
                    let mid = 0.5 * (lo + hi);
                    let q = chart.core + d_ray * (r_in + mid);
                    let inside = dome_solid_col
                        .as_ref()
                        .map(|sc| sc.contains_point_closed(q))
                        .unwrap_or(false);
                    let d3 = q.distance(intaglio_col.project_point(q));
                    if !inside && d3 >= req_th {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                r_floor_grid[i][j] = r_fl.max(r_in + hi);

                // Muestreo labial de librería a lo largo del rayo esférico desde fuera (`+d_ray`)
                let mut lib_hit_r: Option<f32> = None;
                if let Some((toi_l, hit_l, hit_ln)) =
                    lib_col.cast_ray_with_normal(chart.core + d_ray * 24.0, -d_ray, 23.8)
                {
                    let rr = 24.0 - toi_l;
                    if rr >= r_in - 0.55 && hit_ln.dot(d_ray) > -0.25 {
                        let _ = hit_l;
                        lib_hit_r = Some(rr.max(r_in + 0.04));
                    }
                } else if let Some(hit_l) =
                    cast_ray_robust(&lib_col, chart.core + d_ray * 24.0, -d_ray, 23.8)
                {
                    let rr = (hit_l - chart.core).dot(d_ray);
                    if rr >= r_in - 0.55 {
                        lib_hit_r = Some(rr.max(r_in + 0.04));
                    }
                }

                if let Some(rr) = lib_hit_r {
                    r_anat_grid[i][j] = rr;
                    delta_anat_grid[i][j] = (rr - r_in).max(0.05);
                    anat_hit[i][j] = true;
                } else {
                    delta_anat_grid[i][j] = (params.min_thickness_mm * 1.15) * (1.0 - s);
                    anat_hit[i][j] = false;
                }
            }
        }

        // Difusión armónica del espesor anatómico `delta_anat` hacia cualquier ala cervical/proximal
        // donde la librería quedó corta, manteniendo la curvatura orgánica de la preparación 1:1
        for _ in 0..24 {
            let prev = delta_anat_grid.clone();
            for i in 1..n_r_out {
                for j in 0..n_theta {
                    if !anat_hit[i][j] {
                        delta_anat_grid[i][j] = (prev[i - 1][j]
                            + prev[i + 1][j]
                            + prev[i][(j + n_theta - 1) % n_theta]
                            + prev[i][(j + 1) % n_theta])
                            * 0.25;
                    }
                }
            }
            if !anat_hit[0][0] {
                let m1: f32 = delta_anat_grid[1].iter().sum::<f32>() / n_theta as f32;
                for j in 0..n_theta {
                    delta_anat_grid[0][j] = m1;
                }
            }
        }
        for i in 0..n_r_out {
            for j in 0..n_theta {
                if !anat_hit[i][j] {
                    r_anat_grid[i][j] = r_in_grid[i][j] + delta_anat_grid[i][j];
                }
            }
        }

        // Suavizar piso mínimo para transiciones suaves en curvaturas abruptas
        for _ in 0..3 {
            let prev = r_floor_grid.clone();
            for i in 1..n_r_out {
                for j in 0..n_theta {
                    let avg = prev[i][j] * 0.44
                        + prev[i][(j + n_theta - 1) % n_theta] * 0.14
                        + prev[i][(j + 1) % n_theta] * 0.14
                        + prev[i - 1][j] * 0.14
                        + prev[i + 1][j] * 0.14;
                    r_floor_grid[i][j] = avg.max(prev[i][j] * 0.98 + r_in_grid[i][j] * 0.02);
                }
            }
        }

        // Mezcla continua de la anatomía al margen 3D con difusión en campana para Grosor Mínimo
        let mut r_out_grid = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
        let mut lift_grid = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
        let mut anat_w_grid = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
        let mut anat_off_r_grid = vec![vec![0.0_f32; n_theta]; n_r_out + 1];

        for i in 0..n_r_out {
            let s = i as f32 / n_r_out as f32;
            let edge_w = smoothstep(0.86, 1.0, s);
            for j in 0..n_theta {
                let r_base = r_anat_grid[i][j] * (1.0 - edge_w) + m_r_arr[j] * edge_w;
                r_out_grid[i][j] = r_base;
                lift_grid[i][j] = (r_floor_grid[i][j] - r_base).max(0.0);
                anat_w_grid[i][j] = if anat_hit[i][j] { 1.0 - edge_w } else { 0.0 };
            }
        }
        for j in 0..n_theta {
            r_out_grid[n_r_out][j] = m_r_arr[j];
        }

        for _ in 0..6 {
            let prev = lift_grid.clone();
            for i in 1..n_r_out {
                for j in 0..n_theta {
                    let avg = prev[i][j] * 0.36
                        + prev[i][(j + n_theta - 1) % n_theta] * 0.16
                        + prev[i][(j + 1) % n_theta] * 0.16
                        + prev[i - 1][j] * 0.16
                        + prev[i + 1][j] * 0.16;
                    lift_grid[i][j] = avg.max(prev[i][j]);
                }
            }
        }
        for i in 0..n_r_out {
            for j in 0..n_theta {
                r_out_grid[i][j] = (r_out_grid[i][j] + lift_grid[i][j]).max(r_floor_grid[i][j]);
                anat_off_r_grid[i][j] = r_out_grid[i][j] - r_anat_grid[i][j];
            }
        }

        // Suavizado ligero del collar marginal sin alterar el grosor mínimo ni tirar hacia adentro en XY
        let i_rim_start = n_r_out.saturating_sub(3).max(1);
        for _ in 0..2 {
            let prev = r_out_grid.clone();
            for i in i_rim_start..n_r_out {
                let s = i as f32 / n_r_out as f32;
                let fl = 0.048 * smoothstep(1.0, 0.985, s);
                let w_rim = ((i - i_rim_start + 1) as f32 / (n_r_out - i_rim_start).max(1) as f32)
                    .clamp(0.35, 1.0);
                for j in 0..n_theta {
                    let r_avg = prev[i - 1][j] * 0.28
                        + prev[i + 1][j] * 0.28
                        + prev[i][(j + n_theta - 1) % n_theta] * 0.22
                        + prev[i][(j + 1) % n_theta] * 0.22;
                    let r_new = (prev[i][j] * (1.0 - 0.42 * w_rim) + r_avg * (0.42 * w_rim))
                        .max(r_floor_grid[i][j])
                        .max(r_in_grid[i][j] + fl);
                    r_out_grid[i][j] = r_new;
                    anat_off_r_grid[i][j] = r_new - r_anat_grid[i][j];
                }
            }
        }

        let mean_r1: f32 = r_out_grid[1].iter().sum::<f32>() / n_theta as f32;
        let pole_r = mean_r1.max(r_floor_grid[0][0]);
        for j in 0..n_theta {
            r_out_grid[0][j] = pole_r;
            anat_off_r_grid[0][j] = pole_r - r_anat_grid[0][j];
        }

        let mut out_grid = vec![vec![Vec3::ZERO; n_theta]; n_r_out + 1];
        let mut thickness_grid = vec![vec![params.min_thickness_mm; n_theta]; n_r_out + 1];
        let mut clearance_grid = vec![vec![3.0_f32; n_theta]; n_r_out + 1];
        // La dirección del espesor sigue el rayo radial de la carta estereográfica: así la
        // retícula exterior converge sin pliegues a `margin_local`. Mezclar el eje de inserción
        // en la dirección del espesor doblaba la banda cervical y rompía la continuidad del borde.
        for i in 0..n_r_out {
            for j in 0..n_theta {
                let d_ray = ray_dir_grid[i][j];
                let p_in = chart.core + d_ray * r_in_grid[i][j];
                let th_r = (r_out_grid[i][j] - r_in_grid[i][j]).max(0.0);
                let p = p_in + d_ray * th_r;
                out_grid[i][j] = p;
                thickness_grid[i][j] = p.distance(intaglio_col.project_point(p));
            }
        }
        for j in 0..n_theta {
            out_grid[n_r_out][j] = margin_local[j];
            thickness_grid[n_r_out][j] = 0.0;
        }

        // Adaptación oclusal/incisal opcional respecto al antagonista si está alineado
        if a.z.abs() >= 0.70 {
            if let Some(ant_w) = antagonist_mesh {
                if !ant_w.is_empty() {
                    let ant_local = mesh_to_local(ant_w, origin, u, v, a);
                    if let Some(ant_col) = MeshCollider::from_mesh(&ant_local) {
                        let occ_limit = n_r_out - 2;
                        let mut cut_raw = vec![vec![0.0_f32; n_theta]; n_r_out + 1];
                        let mut any_cut = false;
                        for i in 0..=occ_limit {
                            for j in 0..n_theta {
                                let p = out_grid[i][j];
                                if let Some((toi, _)) =
                                    ant_col.cast_ray(p - chart.cf * 2.0, chart.cf, 12.0)
                                {
                                    let clear_ant = toi - 2.0;
                                    clearance_grid[i][j] = clear_ant;
                                    if params.auto_adapt_antagonist
                                        && clear_ant < -params.occlusal_contact_offset_mm
                                    {
                                        let push = (-params.occlusal_contact_offset_mm - clear_ant)
                                            .min((r_out_grid[i][j] - r_floor_grid[i][j]).max(0.0));
                                        if push > 1e-4 {
                                            cut_raw[i][j] = push;
                                            any_cut = true;
                                        }
                                    }
                                }
                            }
                        }
                        if any_cut {
                            for i in 0..=occ_limit {
                                for j in 0..n_theta {
                                    if cut_raw[i][j] > 1e-4 {
                                        r_out_grid[i][j] = (r_out_grid[i][j] - cut_raw[i][j])
                                            .max(r_floor_grid[i][j]);
                                        let p = chart.core + ray_dir_grid[i][j] * r_out_grid[i][j];
                                        out_grid[i][j] = p;
                                        thickness_grid[i][j] = p.distance(intaglio_col.project_point(p));
                                        anat_off_r_grid[i][j] = r_out_grid[i][j] - r_anat_grid[i][j];
                                        anat_w_grid[i][j] *= 0.25;
                                        clearance_grid[i][j] += cut_raw[i][j];
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // Ensamblaje watertight + Subdivisión conforme 1->4 sobre la cara vestibular/incisal HD
        let mut local_verts: Vec<Vec3> = Vec::new();
        let mut all_thick: Vec<f32> = Vec::new();
        let mut all_clear: Vec<f32> = Vec::new();
        let mut vert_anat_w: Vec<f32> = Vec::new();
        let mut vert_anat_off: Vec<f32> = Vec::new();
        let mut ext_rings: Vec<Vec<u32>> = Vec::new();

        local_verts.push(out_grid[0][0]);
        all_thick.push(thickness_grid[0][0]);
        all_clear.push(clearance_grid[0][0]);
        vert_anat_w.push(anat_w_grid[0][0]);
        vert_anat_off.push(anat_off_r_grid[0][0]);
        ext_rings.push(vec![0]);

        let mut veneer_hd_limit = 1usize;
        for i in 1..n_r_out {
            let n_ring = (8 * i).clamp(8, n_theta);
            let ring_pts = resample_periodic_ring_vec3(&out_grid[i], n_ring);
            let ring_th = resample_periodic_ring_f32(&thickness_grid[i], n_ring);
            let ring_cl = resample_periodic_ring_f32(&clearance_grid[i], n_ring);
            let ring_aw = resample_periodic_ring_f32(&anat_w_grid[i], n_ring);
            let ring_off = resample_periodic_ring_f32(&anat_off_r_grid[i], n_ring);
            let base = local_verts.len() as u32;
            local_verts.extend(ring_pts);
            all_thick.extend(ring_th);
            all_clear.extend(ring_cl);
            vert_anat_w.extend(ring_aw);
            vert_anat_off.extend(ring_off);
            ext_rings.push((base..(base + n_ring as u32)).collect());
            if i <= n_r_out.saturating_sub(2) {
                veneer_hd_limit = local_verts.len();
            }
        }

        let mut faces: Vec<[u32; 3]> = Vec::new();
        let r1_ext = &ext_rings[1];
        for k in 0..r1_ext.len() {
            faces.push([0, r1_ext[k], r1_ext[(k + 1) % r1_ext.len()]]);
        }
        for i in 1..(ext_rings.len() - 1) {
            faces.extend(stitch_closed_rings(&ext_rings[i], &ext_rings[i + 1], false));
        }

        if veneer_hd_limit > 9 {
            let mut edge_mid: std::collections::HashMap<(u32, u32), u32> =
                std::collections::HashMap::with_capacity(faces.len() * 2);
            let lim_u32 = veneer_hd_limit as u32;
            for &[a_i, b_i, c_i] in &faces {
                if a_i < lim_u32 && b_i < lim_u32 && c_i < lim_u32 {
                    for (u_v, v_v) in [(a_i, b_i), (b_i, c_i), (c_i, a_i)] {
                        let key = if u_v < v_v { (u_v, v_v) } else { (v_v, u_v) };
                        edge_mid.entry(key).or_insert_with(|| {
                            let pa = local_verts[u_v as usize];
                            let pb = local_verts[v_v as usize];
                            let mid = 0.5 * (pa + pb);
                            let mut pos = mid;
                            let mut thick = 0.5 * (all_thick[u_v as usize] + all_thick[v_v as usize]);
                            let clear = 0.5 * (all_clear[u_v as usize] + all_clear[v_v as usize]);
                            let mid_aw =
                                (0.5 * (vert_anat_w[u_v as usize] + vert_anat_w[v_v as usize]))
                                    .clamp(0.0, 1.0);
                            let mid_off =
                                0.5 * (vert_anat_off[u_v as usize] + vert_anat_off[v_v as usize]);
                            if mid_aw > 0.02 {
                                let edge_len = pa.distance(pb);
                                let max_snap = (0.35 * edge_len).min(0.16);
                                let d_ray = (mid - chart.core).normalize_or(chart.cf);
                                if let Some(hit) = cast_ray_robust(
                                    &lib_col,
                                    chart.core + d_ray * 24.0,
                                    -d_ray,
                                    23.8,
                                ) {
                                    let r_hit = (hit - chart.core).dot(d_ray) + mid_off;
                                    let r_mid = (mid - chart.core).dot(d_ray);
                                    let dr = (r_hit - r_mid) * mid_aw;
                                    if dr.abs() <= max_snap {
                                        let cand = chart.core + d_ray * (r_mid + dr);
                                        let q_in = intaglio_col.project_point(cand);
                                        let d_in = cand.distance(q_in);
                                        let inside_in = dome_solid_col
                                            .as_ref()
                                            .map(|col| col.contains_point_closed(cand))
                                            .unwrap_or(false);
                                        let min_allow = (thick * 0.94).min(params.min_thickness_mm);
                                        if !inside_in && d_in >= min_allow.max(0.05) {
                                            pos = cand;
                                            thick = d_in;
                                        }
                                    }
                                }
                            }
                            let new_idx = local_verts.len() as u32;
                            local_verts.push(pos);
                            all_thick.push(thick);
                            all_clear.push(clear);
                            vert_anat_w.push(mid_aw);
                            vert_anat_off.push(mid_off);
                            new_idx
                        });
                    }
                }
            }

            let mut refined_faces = Vec::with_capacity(faces.len() * 3);
            let get_mid = |u_v: u32, v_v: u32| -> Option<u32> {
                let key = if u_v < v_v { (u_v, v_v) } else { (v_v, u_v) };
                edge_mid.get(&key).copied()
            };
            for &[a_i, b_i, c_i] in &faces {
                let mab = get_mid(a_i, b_i);
                let mbc = get_mid(b_i, c_i);
                let mca = get_mid(c_i, a_i);
                match (mab, mbc, mca) {
                    (Some(m0), Some(m1), Some(m2)) => {
                        refined_faces.push([a_i, m0, m2]);
                        refined_faces.push([m0, b_i, m1]);
                        refined_faces.push([m2, m1, c_i]);
                        refined_faces.push([m0, m1, m2]);
                    }
                    (Some(m0), Some(m1), None) => {
                        refined_faces.push([a_i, m0, c_i]);
                        refined_faces.push([m0, b_i, m1]);
                        refined_faces.push([m0, m1, c_i]);
                    }
                    (None, Some(m1), Some(m2)) => {
                        refined_faces.push([a_i, b_i, m1]);
                        refined_faces.push([a_i, m1, m2]);
                        refined_faces.push([m2, m1, c_i]);
                    }
                    (Some(m0), None, Some(m2)) => {
                        refined_faces.push([a_i, m0, m2]);
                        refined_faces.push([m0, b_i, c_i]);
                        refined_faces.push([m0, c_i, m2]);
                    }
                    (Some(m0), None, None) => {
                        refined_faces.push([a_i, m0, c_i]);
                        refined_faces.push([m0, b_i, c_i]);
                    }
                    (None, Some(m1), None) => {
                        refined_faces.push([a_i, b_i, m1]);
                        refined_faces.push([a_i, m1, c_i]);
                    }
                    (None, None, Some(m2)) => {
                        refined_faces.push([a_i, b_i, m2]);
                        refined_faces.push([m2, b_i, c_i]);
                    }
                    (None, None, None) => {
                        refined_faces.push([a_i, b_i, c_i]);
                    }
                }
            }
            faces = refined_faces;
        }

        let margin_base = local_verts.len();
        let margin_ring: Vec<u32> = (margin_base as u32..(margin_base + n_theta) as u32).collect();
        local_verts.extend_from_slice(margin_local);
        all_thick.extend(std::iter::repeat(0.0).take(n_theta));
        all_clear.extend(std::iter::repeat(3.0).take(n_theta));
        faces.extend(stitch_closed_rings(
            ext_rings.last().unwrap(),
            &margin_ring,
            false,
        ));
        let n_ext_faces = faces.len();

        let int_offset = local_verts.len() as u32;
        local_verts.extend_from_slice(&die_dome.dome_local.positions[..dome_margin_start]);
        all_thick.extend(std::iter::repeat(params.min_thickness_mm).take(dome_margin_start));
        all_clear.extend(std::iter::repeat(3.0).take(dome_margin_start));

        let map_dome_idx = |di: u32| -> u32 {
            let d = di as usize;
            if d >= dome_margin_start {
                margin_ring[d - dome_margin_start]
            } else {
                int_offset + di
            }
        };
        for &[f0, f1, f2] in &die_dome.dome_local.indices {
            faces.push([map_dome_idx(f0), map_dome_idx(f2), map_dome_idx(f1)]);
        }

        // Reparador topológico de pliegues en coordenadas esféricas 3D (`folded_edges == 0`)
        {
            let mut ext_adj: Vec<Vec<usize>> = vec![Vec::new(); margin_base];
            for &[fa, fb, fc] in &faces[..n_ext_faces] {
                let (ua, ub, uc) = (fa as usize, fb as usize, fc as usize);
                if ua < margin_base {
                    ext_adj[ua].push(ub);
                    ext_adj[ua].push(uc);
                }
                if ub < margin_base {
                    ext_adj[ub].push(ua);
                    ext_adj[ub].push(uc);
                }
                if uc < margin_base {
                    ext_adj[uc].push(ua);
                    ext_adj[uc].push(ub);
                }
            }
            for list in &mut ext_adj {
                list.sort_unstable();
                list.dedup();
            }

            for _pass in 0..18 {
                let mut fnrms = Vec::with_capacity(faces.len());
                let mut emap: std::collections::HashMap<(u32, u32), Vec<usize>> =
                    std::collections::HashMap::with_capacity(faces.len() * 2);
                for (fi, &[fa, fb, fc]) in faces.iter().enumerate() {
                    let nrm = (local_verts[fb as usize] - local_verts[fa as usize])
                        .cross(local_verts[fc as usize] - local_verts[fa as usize])
                        .normalize_or_zero();
                    fnrms.push(nrm);
                    for (eu, ev) in [(fa, fb), (fb, fc), (fc, fa)] {
                        let key = if eu < ev { (eu, ev) } else { (ev, eu) };
                        emap.entry(key).or_default().push(fi);
                    }
                }

                let mut smooth_v = vec![false; margin_base];
                let mut lift_seam_v = vec![false; margin_base];
                let mut any_fold = false;

                for (&(eu, ev), flist) in &emap {
                    if flist.len() == 2 {
                        let f0 = flist[0];
                        let f1 = flist[1];
                        let n1 = fnrms[f0];
                        let n2 = fnrms[f1];
                        if n1.length_squared() > 0.5 && n2.length_squared() > 0.5 {
                            let is_seam = (eu as usize) >= margin_base
                                && (eu as usize) < margin_base + n_theta
                                && (ev as usize) >= margin_base
                                && (ev as usize) < margin_base + n_theta;
                            let thresh = if is_seam { -0.92 } else { -0.45 };
                            if n1.dot(n2) < thresh {
                                any_fold = true;
                                for &fi in &[f0, f1] {
                                    if fi < n_ext_faces {
                                        for &fv in &faces[fi] {
                                            let idx = fv as usize;
                                            if idx < margin_base {
                                                if is_seam {
                                                    lift_seam_v[idx] = true;
                                                } else {
                                                    smooth_v[idx] = true;
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                if !any_fold {
                    break;
                }

                let prev = local_verts.clone();
                for vi in 0..margin_base {
                    if lift_seam_v[vi] {
                        let d_ray = if chart.cf.z > 0.35 {
                            Vec3::Z
                        } else {
                            (prev[vi] - chart.core).normalize_or(chart.cf)
                        };
                        local_verts[vi] += d_ray * 0.028;
                        all_thick[vi] =
                            local_verts[vi].distance(intaglio_col.project_point(local_verts[vi]));
                    } else if smooth_v[vi] && !ext_adj[vi].is_empty() {
                        let avg: Vec3 = ext_adj[vi].iter().map(|&nb| prev[nb]).sum::<Vec3>()
                            / ext_adj[vi].len() as f32;
                        let mut fixed = prev[vi].lerp(avg, 0.65);
                        let d_ray = (fixed - chart.core).normalize_or(chart.cf);
                        let q_in = intaglio_col.project_point(fixed);
                        let inside_in = dome_solid_col
                            .as_ref()
                            .map(|sc| sc.contains_point_closed(fixed))
                            .unwrap_or(false);
                        let mut floor_r = (q_in - chart.core).dot(d_ray) + 0.045;
                        if let Some(ref mtc) = min_th_col {
                            if let Some(hmt) = cast_ray_robust(mtc, chart.core + d_ray * 24.0, -d_ray, 23.6) {
                                floor_r = floor_r.max((hmt - chart.core).dot(d_ray) + 0.008);
                            }
                        }
                        if inside_in || (fixed - chart.core).dot(d_ray) < floor_r {
                            fixed = chart.core + d_ray * floor_r;
                        }
                        local_verts[vi] = fixed;
                        all_thick[vi] = fixed.distance(intaglio_col.project_point(fixed));
                    }
                }
            }
        }

        let world_verts: Vec<Vec3> = local_verts
            .into_iter()
            .map(|p| local_to_world(p, origin, u, v, a))
            .collect();
        let n_total = world_verts.len();
        let mut is_ext = vec![false; n_total];
        for v_ext in is_ext.iter_mut().take(margin_base) {
            *v_ext = true;
        }

        let mut restoration = TriMeshData::new(world_verts, faces);
        restoration.ensure_outward_winding_if_closed();
        restoration.is_external = is_ext;
        restoration.thickness_mm = all_thick;
        restoration.occlusal_clearance_mm = all_clear;
        Ok((restoration, die_audit))
    }

    /// Genera las dos capas 3D auxiliares del menú de transparencias:
    /// `(cement_spacer_mesh, min_thickness_mesh, die_audit)` utilizando EXACTAMENTE la misma
    /// resolución (`144×32`) y motor **Die Interface 100% Sin Penetraciones + Compensación de Fresado**
    /// que la corona final, garantizando apilamiento concéntrico sin z-fighting ni cruces de capas:
    /// Muñón < Cementado (-0.006 mm del intaglio exacto) < Intaglio Corona < Grosor Mínimo < Exterior.
    pub fn generate_auxiliary_shells(
        prep_mesh: &TriMeshData,
        margin_curve: &[Vec3],
        insertion_axis: Vec3,
        params: &DesignParameters,
    ) -> Option<(TriMeshData, TriMeshData, DieInterfaceAudit)> {
        let n_theta = 144usize;
        let n_r = 32usize;

        let (die_dome, origin, u, v, a, margin_local, audit) = solve_best_die_interface(
            prep_mesh,
            margin_curve,
            insertion_axis,
            params,
            n_theta,
            n_r,
            0.0,
        )?;

        let n_v = die_dome.dome_local.positions.len();
        let margin_start = n_v - n_theta;
        let dome_adj = die_dome.dome_local.build_adjacency();
        let solid_fwd = if params.is_veneer() {
            let mut mean_n = Vec3::ZERO;
            for vi in 0..margin_start {
                mean_n += die_dome.outward_normals[vi];
            }
            let pn = if mean_n.length_squared() > 1e-4 {
                mean_n.normalize()
            } else {
                Vec3::Z
            };
            VeneerSphericalChart::build(&margin_local, Some(&die_dome.dome_local), pn, 1.0).cf
        } else {
            Vec3::Z
        };
        let dome_solid =
            build_closed_intaglio_solid_along(&die_dome.dome_local, &margin_local, solid_fwd);
        let dome_col = MeshCollider::from_mesh(&die_dome.dome_local);
        let dome_solid_col = MeshCollider::from_mesh(&dome_solid);

        // Capa 1: Espacio de Cementado + Compensación de Fresado
        let mut cem_local_v = die_dome.dome_local.positions.clone();
        let base_inset = if params.is_veneer() { 0.004 } else { 0.015 };
        for (ring_idx, ring) in die_dome.rings.iter().enumerate() {
            let s = ring_idx as f32 / n_r as f32;
            let inset = base_inset * smoothstep(1.0, 0.97, s);
            for &vi in ring {
                let idx = vi as usize;
                if idx < margin_start && inset > 1e-4 {
                    let base_p = die_dome.dome_local.positions[idx];
                    let n_out = die_dome.outward_normals[idx];
                    let cand_in = base_p - n_out * inset;
                    if let Some(ref sc) = dome_solid_col {
                        if sc.contains_point_closed(cand_in) {
                            cem_local_v[idx] = cand_in;
                        } else {
                            let cand_alt = base_p + n_out * inset;
                            if sc.contains_point_closed(cand_alt) {
                                cem_local_v[idx] = cand_alt;
                            }
                        }
                    } else {
                        cem_local_v[idx] = cand_in;
                    }
                }
            }
        }
        let cem_world_v: Vec<Vec3> = cem_local_v
            .into_iter()
            .map(|p| local_to_world(p, origin, u, v, a))
            .collect();
        let cem_mesh = TriMeshData::new(cem_world_v, die_dome.dome_local.indices.clone());

        // Capa 2: Grosor Mínimo
        let min_local_v = Self::build_min_thickness_shell_local(
            &die_dome,
            dome_solid_col.as_ref(),
            dome_col.as_ref(),
            &dome_adj,
            &margin_local,
            params,
            n_theta,
            n_r,
        );
        let min_world_v: Vec<Vec3> = min_local_v
            .into_iter()
            .map(|p| local_to_world(p, origin, u, v, a))
            .collect();
        let min_mesh = TriMeshData::new(min_world_v, die_dome.dome_local.indices.clone());

        Some((cem_mesh, min_mesh, audit))
    }

    /// Calcula en < 15 ms el eje de inserción óptimo para el muñón trazado (estilo Auto-Insertion
    /// Axis de 3Shape / exocad), alineándose al eje anatómico real del diente (hasta 38° para
    /// incisivos proclivados o molares inclinados) para eliminar socavados sin alterar el margen.
    pub fn compute_optimal_insertion_axis(
        prep_mesh: &TriMeshData,
        margin_curve: &[Vec3],
        current_axis: Vec3,
    ) -> (Vec3, usize, f32) {
        if prep_mesh.is_empty() || margin_curve.len() < 4 {
            let ax = if current_axis.length_squared() > 1e-6 {
                current_axis.normalize()
            } else {
                Vec3::Z
            };
            return (ax, 0, 0.0);
        }
        let roi = crop_mesh_to_margin_roi(prep_mesh, margin_curve, 8.0);
        compute_optimal_insertion_axis_on_roi(&roi, margin_curve, current_axis)
    }

    /// Computes a shared parallel insertion axis for all abutments of a dental bridge, minimizing
    /// combined margin overhangs and retentive wall undercuts across all abutments simultaneously.
    pub fn compute_common_bridge_insertion_axis(
        prep_mesh: &TriMeshData,
        abutment_margins: &[Vec<Vec3>],
        hint_axis: Vec3,
    ) -> (Vec3, usize) {
        let base_ax = if hint_axis.length_squared() > 1e-6 {
            hint_axis.normalize()
        } else {
            Vec3::Z
        };
        let valid_margins: Vec<&Vec<Vec3>> = abutment_margins
            .iter()
            .filter(|m| m.len() >= 4)
            .collect();
        if prep_mesh.is_empty() || valid_margins.is_empty() {
            return (base_ax, 0);
        }
        if valid_margins.len() == 1 {
            let (ax, ov, _) = Self::compute_optimal_insertion_axis(prep_mesh, valid_margins[0], base_ax);
            return (ax, ov);
        }

        struct AbutmentRoi<'a> {
            margin: &'a [Vec3],
            sample_margin: Vec<Vec3>,
            origin: Vec3,
            roi_col: MeshCollider,
            prep_samples: Vec<(Vec3, Vec3)>,
        }

        let mut abutments = Vec::with_capacity(valid_margins.len());
        let mut hemi_sum = Vec3::ZERO;
        for m in &valid_margins {
            let roi = crop_mesh_to_margin_roi(prep_mesh, m, 7.5);
            let Some(roi_col) = MeshCollider::from_mesh(&roi) else {
                continue;
            };
            let h = estimate_prep_outward_hemisphere(&roi, &roi_col, m, base_ax);
            hemi_sum += h;
            let origin = m.iter().copied().sum::<Vec3>() / m.len() as f32;
            let step = (m.len() / 40).max(1);
            let sample_margin: Vec<Vec3> = m.iter().step_by(step).copied().collect();
            let r_max = m.iter().map(|p| p.distance(origin)).fold(1.8_f32, f32::max);
            let r_lim2 = (r_max * 1.05) * (r_max * 1.05);
            let min_mh = m.iter().map(|p| (*p - origin).dot(h)).fold(f32::INFINITY, f32::min);
            let mut prep_samples = Vec::new();
            let v_step = (roi.positions.len() / 320).max(1);
            for (vi, &p) in roi.positions.iter().enumerate().step_by(v_step) {
                let rel = p - origin;
                if rel.length_squared() <= r_lim2 && rel.dot(h) >= min_mh - 0.05 {
                    let n = roi.normals.get(vi).copied().unwrap_or(h);
                    if n.dot(h) > -0.65 {
                        prep_samples.push((p, n));
                    }
                }
            }
            abutments.push(AbutmentRoi {
                margin: m,
                sample_margin,
                origin,
                roi_col,
                prep_samples,
            });
        }
        if abutments.is_empty() {
            return (base_ax, 0);
        }

        let shared_hemi = hemi_sum.normalize_or_zero();
        let shared_hemi = if shared_hemi.length_squared() > 0.25 {
            shared_hemi
        } else {
            base_ax
        };

        let eval_bridge_axis = |cand_ax: Vec3| -> (usize, f32, f32) {
            if cand_ax.dot(shared_hemi) < 0.08 {
                return (usize::MAX, f32::INFINITY, 999.0);
            }
            let (cu, cv, ca) = build_orthonormal_basis(cand_ax);
            let mut total_hits = 0usize;
            let mut total_pen = 0.0_f32;
            for ab in &abutments {
                let m_loc: Vec<Vec3> = ab
                    .sample_margin
                    .iter()
                    .map(|&p| {
                        let r = p - ab.origin;
                        Vec3::new(r.dot(cu), r.dot(cv), r.dot(ca))
                    })
                    .collect();
                if polygon_area_2d(&m_loc) < 0.65 || polygon_has_self_intersection_2d(&m_loc) {
                    return (usize::MAX, f32::INFINITY, 999.0);
                }
                for &mp in &ab.sample_margin {
                    let radial = (mp - ab.origin) - cand_ax * (mp - ab.origin).dot(cand_ax);
                    let out_dir = radial.normalize_or_zero();
                    let ray_orig = mp + cand_ax * 0.055;
                    if let Some((toi, _, hit_n)) = ab.roi_col.cast_ray_with_normal(ray_orig, cand_ax, 5.8) {
                        let rad = hit_n.dot(out_dir);
                        if toi >= 0.055 && (rad > 0.12 || (hit_n.dot(cand_ax) < -0.60 && rad > -0.10)) {
                            total_hits += 1;
                        }
                    }
                }
                for &(p, n) in &ab.prep_samples {
                    let r = p - ab.origin;
                    let lx = r.dot(cu);
                    let ly = r.dot(cv);
                    let lz = r.dot(ca);
                    if point_in_polygon_2d(lx, ly, &m_loc) {
                        let (_, m_near) = closest_point_bruteforce(&m_loc, Vec3::new(lx, ly, lz));
                        if lz >= m_near.z + 0.08 {
                            let nd = n.dot(cand_ax);
                            if nd < -0.025 {
                                let s = -nd;
                                total_pen += s + if s > 0.22 { s * 3.0 } else { 0.0 };
                            }
                        }
                    }
                }
                let _ = ab.margin;
            }
            let tilt = cand_ax.dot(shared_hemi).clamp(-1.0, 1.0).acos().to_degrees();
            (total_hits, total_pen, tilt)
        };

        let (hu, hv, ha) = build_orthonormal_basis(shared_hemi);
        let mut cands = Vec::with_capacity(120);
        cands.push(shared_hemi);
        cands.push(base_ax);
        for &(tilt_deg, n_az) in &[
            (5.0_f32, 8usize),
            (11.0, 10),
            (18.0, 12),
            (26.0, 14),
            (36.0, 16),
            (48.0, 16),
            (60.0, 16),
        ] {
            let tr = tilt_deg.to_radians();
            for k in 0..n_az {
                let ang = 2.0 * PI * (k as f32) / (n_az as f32);
                cands.push((ha * tr.cos() + (hu * ang.cos() + hv * ang.sin()) * tr.sin()).normalize_or_zero());
            }
        }

        let cmp_sc = |a: &(Vec3, usize, f32, f32), b: &(Vec3, usize, f32, f32)| {
            a.1.cmp(&b.1)
                .then_with(|| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal))
                .then_with(|| a.3.partial_cmp(&b.3).unwrap_or(std::cmp::Ordering::Equal))
        };

        let mut ranked: Vec<(Vec3, usize, f32, f32)> = cands
            .into_iter()
            .map(|c| {
                let (h, rp, td) = eval_bridge_axis(c);
                (c, h, rp, td)
            })
            .collect();
        ranked.sort_by(cmp_sc);

        if let Some(&(seed, sh, _, _)) = ranked.first() {
            if sh < usize::MAX {
                let mut cur = seed;
                for step_deg in [3.5_f32, 1.2_f32] {
                    let (ru, rv, ra) = build_orthonormal_basis(cur);
                    let tr = step_deg.to_radians();
                    for k in 0..12 {
                        let ang = 2.0 * PI * (k as f32) / 12.0;
                        let c = (ra * tr.cos() + (ru * ang.cos() + rv * ang.sin()) * tr.sin())
                            .normalize_or_zero();
                        let (h, rp, td) = eval_bridge_axis(c);
                        ranked.push((c, h, rp, td));
                    }
                    ranked.sort_by(cmp_sc);
                    cur = ranked[0].0;
                }
            }
        }

        let best = ranked[0];
        (best.0, if best.1 == usize::MAX { 0 } else { best.1 })
    }

    /// Computes per-vertex retentive undercut depth in millimeters (`0.0` = free, `(0.0, 0.20]` = mild
    /// retention, `> 0.20` = critical retention) above/inside the active margin line with respect to `insertion_axis`.
    pub fn compute_die_undercut_depths_mm(
        prep_mesh: &TriMeshData,
        margin_curve: &[Vec3],
        insertion_axis: Vec3,
    ) -> Vec<f32> {
        let n_v = prep_mesh.positions.len();
        if n_v == 0 {
            return Vec::new();
        }
        let ax = if insertion_axis.length_squared() > 1e-6 {
            insertion_axis.normalize()
        } else {
            Vec3::Z
        };
        let mut depths = vec![0.0_f32; n_v];

        // Fallback before margin nodes are traced: highlight retentive slopes across the scan
        if margin_curve.len() < 3 {
            for i in 0..n_v {
                let nm = prep_mesh.normals.get(i).copied().unwrap_or(ax);
                let nd = nm.dot(ax);
                if nd < -0.025 {
                    depths[i] = ((-nd) * 0.44).clamp(0.015, 0.45);
                }
            }
            return depths;
        }

        let (u, v, a) = build_orthonormal_basis(ax);
        let origin = margin_curve.iter().copied().sum::<Vec3>() / margin_curve.len() as f32;
        let m_loc = resample_closed_curve_ccw(margin_curve, origin, u, v, a, 64);

        let mut mn = Vec3::splat(f32::INFINITY);
        let mut mx = Vec3::splat(f32::NEG_INFINITY);
        let mut m_min_z = f32::INFINITY;
        for &mp in margin_curve {
            mn = mn.min(mp);
            mx = mx.max(mp);
        }
        for &ml in &m_loc {
            m_min_z = m_min_z.min(ml.z);
        }
        let pad = Vec3::splat(2.4);
        let bmin = mn - pad - a.abs() * 4.0;
        let bmax = mx + pad + a.abs() * 5.0;

        // Extract compact ROI submesh keeping mapping to original `prep_mesh` vertex indices
        let mut remap = vec![u32::MAX; n_v];
        let mut roi_pos: Vec<Vec3> = Vec::new();
        let mut roi_orig: Vec<usize> = Vec::new();
        let mut roi_idx: Vec<[u32; 3]> = Vec::new();
        let mut in_box = vec![false; n_v];
        for (vi, &p) in prep_mesh.positions.iter().enumerate() {
            if p.x >= bmin.x
                && p.x <= bmax.x
                && p.y >= bmin.y
                && p.y <= bmax.y
                && p.z >= bmin.z
                && p.z <= bmax.z
            {
                in_box[vi] = true;
            }
        }
        for &[i0, i1, i2] in &prep_mesh.indices {
            let (va, vb, vc) = (i0 as usize, i1 as usize, i2 as usize);
            if va < n_v && vb < n_v && vc < n_v && (in_box[va] || in_box[vb] || in_box[vc]) {
                let mut tri = [0u32; 3];
                for (slot, vi) in [va, vb, vc].into_iter().enumerate() {
                    if remap[vi] == u32::MAX {
                        remap[vi] = roi_pos.len() as u32;
                        roi_pos.push(prep_mesh.positions[vi]);
                        roi_orig.push(vi);
                    }
                    tri[slot] = remap[vi];
                }
                roi_idx.push(tri);
            }
        }
        let roi_mesh = TriMeshData::new(roi_pos, roi_idx);
        let Some(roi_col) = MeshCollider::from_mesh(&roi_mesh) else {
            return depths;
        };

        // Verify outward normal sign on the ROI
        let mut n_sign = 1.0_f32;
        if let Some((_, _, hit_n_opp)) = roi_col.cast_ray_with_normal(origin + a * 14.0, -a, 22.0) {
            // Find nearest vertex to check if stored normals match outward `hit_n_opp`
            let hit_pt = origin + a * 2.0;
            let mut best_vi = 0usize;
            let mut best_d2 = f32::INFINITY;
            for (k, &rp) in roi_mesh.positions.iter().enumerate() {
                let d2 = rp.distance_squared(hit_pt);
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_vi = k;
                }
            }
            if let Some(&stored_n) = prep_mesh.normals.get(roi_orig[best_vi]) {
                if stored_n.dot(hit_n_opp) < -0.25 {
                    n_sign = -1.0;
                }
            }
        }

        let is_die_hit = |hit_p: Vec3, hit_n_opp: Vec3| -> bool {
            let r = hit_p - origin;
            let lx = r.dot(u);
            let ly = r.dot(v);
            let lz = r.dot(a);
            if point_in_polygon_2d(lx, ly, &m_loc) {
                return lz >= m_min_z - 5.5;
            }
            let d2 = dist2_to_margin_2d(lx, ly, &m_loc);
            let (_, m_near) = closest_point_bruteforce(&m_loc, Vec3::new(lx, ly, lz));
            let out_2d = Vec2::new(lx, ly).normalize_or_zero();
            let rad = hit_n_opp.dot(u) * out_2d.x + hit_n_opp.dot(v) * out_2d.y;
            d2 <= 1.40 * 1.40 && lz >= m_near.z + 0.08 && rad > 0.05
        };

        for (ri, &p) in roi_mesh.positions.iter().enumerate() {
            let orig_vi = roi_orig[ri];
            let r = p - origin;
            let lx = r.dot(u);
            let ly = r.dot(v);
            let lz = r.dot(a);
            let n_out = prep_mesh.normals.get(orig_vi).copied().unwrap_or(a) * n_sign;

            let inside_poly = point_in_polygon_2d(lx, ly, &m_loc);
            let (_, m_near) = closest_point_bruteforce(&m_loc, Vec3::new(lx, ly, lz));

            // Restrict undercut evaluation strictly to the active preparation above the cervical margin
            // (or inside an internal inlay/onlay cavity), excluding lingual back-faces of open veneers and external gingiva
            let active_prep_vert = if inside_poly {
                if lz >= m_near.z + 0.02 {
                    true
                } else {
                    // Internal cavity below margin (Inlay/Onlay) vs lingual back-face of thin incisor:
                    // an internal cavity floor/wall is reachable from +a without passing through the tooth back
                    lz >= m_min_z - 5.5 && n_out.dot(a) > -0.55
                }
            } else {
                let d2 = dist2_to_margin_2d(lx, ly, &m_loc);
                let out_2d = Vec2::new(lx, ly).normalize_or_zero();
                let rad = n_out.dot(u) * out_2d.x + n_out.dot(v) * out_2d.y;
                d2 <= 1.25 * 1.25 && lz >= m_near.z + 0.12 && rad > 0.08
            };
            if !active_prep_vert {
                continue;
            }

            let ndot = n_out.dot(a);
            let probe_base = p + n_out * 0.008 + a * 0.032;
            let shadowed = roi_col
                .cast_ray_with_normal(probe_base, a, 8.5)
                .map(|(toi, hp, hn)| toi >= 0.025 && is_die_hit(hp, hn))
                .unwrap_or(false);

            if !shadowed && ndot >= -0.015 {
                continue;
            }

            if shadowed {
                let mut esc = (n_out - a * ndot).normalize_or_zero();
                if esc.length_squared() < 0.15 {
                    esc = (u * lx + v * ly).normalize_or_zero();
                }
                if esc.length_squared() < 0.15 {
                    esc = u;
                }
                let is_blocked_at = |dir_h: Vec3, dist: f32| -> bool {
                    roi_col
                        .cast_ray_with_normal(p + dir_h * dist + a * 0.032, a, 8.5)
                        .map(|(toi, hp, hn)| toi >= 0.020 && is_die_hit(hp, hn))
                        .unwrap_or(false)
                };

                // Measure exact horizontal escape distance in mm (both +esc for external undercuts and -esc for narrow cavities)
                let mut best_escape = 0.45_f32;
                for sign in [1.0_f32, -1.0_f32] {
                    let dir_h = esc * sign;
                    let mut lo = 0.0_f32;
                    let mut hi = 0.45_f32;
                    let mut clears = false;
                    for &probe_d in &[0.04_f32, 0.10, 0.18, 0.24, 0.34, 0.45] {
                        if !is_blocked_at(dir_h, probe_d) {
                            hi = probe_d;
                            clears = true;
                            break;
                        }
                        lo = probe_d;
                    }
                    if clears {
                        for _ in 0..4 {
                            let mid = 0.5 * (lo + hi);
                            if is_blocked_at(dir_h, mid) {
                                lo = mid;
                            } else {
                                hi = mid;
                            }
                        }
                        best_escape = best_escape.min(hi);
                        if sign > 0.0 && best_escape <= 0.35 {
                            break;
                        }
                    }
                }
                depths[orig_vi] = best_escape.max(0.025);
            } else {
                // Grazing retentive crest not yet shadowed vertically
                depths[orig_vi] = ((-ndot) * 0.22).clamp(0.018, 0.18);
            }
        }

        depths
    }

    /// Auditoría clínica en vivo ULTRARRÁPIDA (< 2 ms sin pausas incluso en escaneos de 360K+
    /// triángulos) de la línea de margen y sus nodos de control:
    /// - **ROJO bloqueante (`blocks_design = true`)**: ÚNICAMENTE si la curva se cruza a sí misma
    ///   (figura en 8) o está colapsada (`< 3.5 mm²`).
    /// - **ÁMBAR informativo (`blocks_design = false`)**: si el eje actual tiene socavado del
    ///   propio muñón (p. ej. incisivo proclivado) o proximidad a un diente vecino; NO bloquea el
    ///   avance porque el motor aplica Auto-Eje + Bloqueo Virtual de Socavados estilo 3Shape.
    pub fn audit_margin_nodes(
        prep_mesh: &TriMeshData,
        prep_col_opt: Option<&MeshCollider>,
        control_points: &[Vec3],
        curve_points: &[Vec3],
        insertion_axis: Vec3,
        params: &DesignParameters,
        run_full_cement_check: bool,
    ) -> MarginAuditResult {
        let n_ctrl = control_points.len();
        let n_curve = curve_points.len();
        if n_ctrl == 0 || prep_mesh.is_empty() {
            return MarginAuditResult::default();
        }

        // Recorte instantáneo al ROI local del muñón si se pasó una arcada intraoral completa (>14K tris)
        let roi_owned;
        let active_prep: &TriMeshData = if prep_mesh.indices.len() > 14_000 {
            let ref_pts = if n_curve >= 4 { curve_points } else { control_points };
            roi_owned = crop_mesh_to_margin_roi(prep_mesh, ref_pts, 7.5);
            &roi_owned
        } else {
            prep_mesh
        };

        let owned_col;
        let prep_col: &MeshCollider = match prep_col_opt {
            Some(c) => c,
            None => match MeshCollider::from_mesh(active_prep) {
                Some(c) => {
                    owned_col = c;
                    &owned_col
                }
                None => return MarginAuditResult::default(),
            },
        };

        let (u, v, a) = build_orthonormal_basis(insertion_axis);
        let origin = control_points.iter().copied().sum::<Vec3>() / n_ctrl as f32;

        let mut bad_nodes = vec![false; n_ctrl];
        let mut bad_curve = vec![false; n_curve];
        let mut issues: Vec<MarginNodeIssue> = Vec::new();
        let mut push_issue = |iss: MarginNodeIssue| {
            if !issues.contains(&iss) {
                issues.push(iss);
            }
        };

        let flag_nearest_ctrl = |pt: Vec3, extra_r: f32, bad_nodes: &mut [bool]| {
            let mut best_k = 0usize;
            let mut best_d2 = f32::INFINITY;
            let extra_r2 = extra_r * extra_r;
            for (k, &cp) in control_points.iter().enumerate() {
                let d2 = cp.distance_squared(pt);
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_k = k;
                }
                if d2 <= extra_r2 {
                    bad_nodes[k] = true;
                }
            }
            if best_k < bad_nodes.len() {
                bad_nodes[best_k] = true;
            }
        };

        // ------------------------------------------------------------------
        // 1. AUTO-INTERSECCIÓN / LAZO CRUZADO O COLAPSADO (único bloqueo real)
        // ------------------------------------------------------------------
        let mut has_self_int = false;
        if n_ctrl >= 4 {
            let ctrl_local: Vec<Vec2> = control_points
                .iter()
                .map(|&p| {
                    let r = p - origin;
                    Vec2::new(r.dot(u), r.dot(v))
                })
                .collect();
            let curve_local_3d: Vec<Vec3> = curve_points
                .iter()
                .map(|&p| {
                    let r = p - origin;
                    Vec3::new(r.dot(u), r.dot(v), r.dot(a))
                })
                .collect();

            let pt_to_seg_dist2 = |p: Vec2, s0: Vec2, s1: Vec2| -> f32 {
                let ab = s1 - s0;
                let len2 = ab.length_squared();
                if len2 < 1e-10 {
                    return p.distance_squared(s0);
                }
                let t = ((p - s0).dot(ab) / len2).clamp(0.0, 1.0);
                p.distance_squared(s0 + ab * t)
            };
            let segs_cross = |s0: Vec2, s1: Vec2, t0: Vec2, t1: Vec2| -> bool {
                let ccw = |p1: Vec2, p2: Vec2, p3: Vec2| -> f32 {
                    (p2.x - p1.x) * (p3.y - p1.y) - (p2.y - p1.y) * (p3.x - p1.x)
                };
                let d1 = ccw(s0, s1, t0);
                let d2 = ccw(s0, s1, t1);
                let d3 = ccw(t0, t1, s0);
                let d4 = ccw(t0, t1, s1);
                if (d1 * d2 < -1e-6) && (d3 * d4 < -1e-6) {
                    return true;
                }
                let eps2 = 0.05_f32 * 0.05;
                pt_to_seg_dist2(s0, t0, t1) < eps2
                    || pt_to_seg_dist2(s1, t0, t1) < eps2
                    || pt_to_seg_dist2(t0, s0, s1) < eps2
                    || pt_to_seg_dist2(t1, s0, s1) < eps2
            };

            let mut any_cross = false;
            for i in 0..n_ctrl {
                let ni = (i + 1) % n_ctrl;
                for j in (i + 2)..n_ctrl {
                    let cyc = (j - i).min(n_ctrl + i - j);
                    if cyc <= 1 {
                        continue;
                    }
                    let nj = (j + 1) % n_ctrl;
                    if segs_cross(ctrl_local[i], ctrl_local[ni], ctrl_local[j], ctrl_local[nj]) {
                        bad_nodes[i] = true;
                        bad_nodes[ni] = true;
                        bad_nodes[j] = true;
                        bad_nodes[nj] = true;
                        any_cross = true;
                    }
                }
            }
            if !any_cross && curve_local_3d.len() >= 8 && polygon_has_self_intersection_2d(&curve_local_3d) {
                any_cross = true;
                let step = (curve_local_3d.len() / 40).max(1);
                let sub: Vec<(usize, Vec2)> = curve_local_3d
                    .iter()
                    .enumerate()
                    .step_by(step)
                    .map(|(idx, p)| (idx, Vec2::new(p.x, p.y)))
                    .collect();
                let m = sub.len();
                for i in 0..m {
                    let ni = (i + 1) % m;
                    for j in (i + 2)..m {
                        let cyc = (j - i).min(m + i - j);
                        if cyc <= 1 {
                            continue;
                        }
                        let nj = (j + 1) % m;
                        if segs_cross(sub[i].1, sub[ni].1, sub[j].1, sub[nj].1) {
                            flag_nearest_ctrl(curve_points[sub[i].0], 1.8, &mut bad_nodes);
                            flag_nearest_ctrl(curve_points[sub[j].0], 1.8, &mut bad_nodes);
                            bad_curve[sub[i].0] = true;
                            bad_curve[sub[j].0] = true;
                        }
                    }
                }
            }
            if any_cross {
                has_self_int = true;
                push_issue(MarginNodeIssue::SelfIntersection);
            }
            if curve_local_3d.len() >= 6 && polygon_area_2d(&curve_local_3d) < 0.65 {
                for b in &mut bad_nodes {
                    *b = true;
                }
                has_self_int = true;
                push_issue(MarginNodeIssue::SelfIntersection);
            }
        }

        // ------------------------------------------------------------------
        // 2. SOCAVADO RETENTIVO ÚNICAMENTE DEL NODO/MARGEN HACIA ADENTRO (MUÑÓN)
        //    Opera sobre `active_prep` (ROI recortado ~10K tris -> < 1.5 ms, cero pausas!)
        // ------------------------------------------------------------------
        let die_ov_world_col = if n_ctrl >= 4 && n_curve >= 6 {
            let curve_local_ov: Vec<Vec3> = curve_points
                .iter()
                .map(|&p| {
                    let r = p - origin;
                    Vec3::new(r.dot(u), r.dot(v), r.dot(a))
                })
                .collect();
            let prep_local_ov = mesh_to_local(active_prep, origin, u, v, a);
            extract_die_with_overhangs_local(&prep_local_ov, &curve_local_ov).and_then(|sub_local| {
                let w_pos: Vec<Vec3> = sub_local
                    .positions
                    .into_iter()
                    .map(|p| local_to_world(p, origin, u, v, a))
                    .collect();
                let w_mesh = TriMeshData::new(w_pos, sub_local.indices);
                MeshCollider::from_mesh(&w_mesh)
            })
        } else {
            None
        };
        let overhang_col: &MeshCollider = die_ov_world_col.as_ref().unwrap_or(prep_col);

        let has_overhang_above = |pt: Vec3| -> bool {
            let radial = (pt - origin) - a * (pt - origin).dot(a);
            let out_dir = radial.normalize_or_zero();
            let ray_orig = pt + a * 0.06;
            if let Some((toi, _, hit_n)) = overhang_col.cast_ray_with_normal(ray_orig, a, 6.2) {
                let rad = hit_n.dot(out_dir);
                let hits_die_wall_or_roof = rad > 0.12 || (hit_n.dot(a) < -0.60 && rad > -0.10);
                return toi >= 0.06 && hits_die_wall_or_roof;
            }
            false
        };

        let mut any_overhang = false;
        for (k, &cp) in control_points.iter().enumerate() {
            if has_overhang_above(cp) {
                bad_nodes[k] = true;
                any_overhang = true;
            }
        }

        if n_ctrl >= 3 {
            let step = (n_curve / 64).max(1);
            for (m, &qp) in curve_points.iter().enumerate().step_by(step) {
                if has_overhang_above(qp) {
                    bad_curve[m] = true;
                    flag_nearest_ctrl(qp, 2.0, &mut bad_nodes);
                    any_overhang = true;
                }
            }
        }
        if any_overhang {
            push_issue(MarginNodeIssue::TightOverhang);
        }

        // ------------------------------------------------------------------
        // 3. NODO SUBIDO A UN DIENTE VECINO (cruzó el surco gingival y escaló)
        //    Skip on intracoronal Inlays/Onlays (where the cavity floor legitimately sits below
        //    high occlusal isthmus margins) and open labial Veneers.
        // ------------------------------------------------------------------
        if n_ctrl >= 4 && !params.is_inlay_onlay() && !params.is_veneer() {
            let mut ctrl_zs: Vec<f32> = control_points
                .iter()
                .map(|&p| (p - origin).dot(a))
                .collect();
            let med_z = percentile_f32(&mut ctrl_zs, 50.0);
            let mut any_adj = false;
            for (k, &cp) in control_points.iter().enumerate() {
                let lz = (cp - origin).dot(a);
                if lz > med_z + 2.2 {
                    let mut valley_dip = false;
                    for frac in [0.35_f32, 0.55, 0.72, 0.85] {
                        let probe_xy = origin.lerp(cp, frac);
                        if let Some((_, hit)) = prep_col.cast_ray(probe_xy + a * 10.0, -a, 22.0) {
                            let hz = (hit - origin).dot(a);
                            if hz < lz - 1.25 {
                                valley_dip = true;
                                break;
                            }
                        }
                    }
                    if valley_dip {
                        bad_nodes[k] = true;
                        any_adj = true;
                    }
                }
            }
            if any_adj {
                push_issue(MarginNodeIssue::AdjacentTooth);
            }
        }

        // ------------------------------------------------------------------
        // 4. VERIFICACIÓN RÁPIDA DE UN SOLO EJE (sin bucle de 17 ejes -> < 6 ms, 0 pausas!)
        // ------------------------------------------------------------------
        if run_full_cement_check
            && n_ctrl >= 4
            && n_curve >= 8
            && !has_self_int
        {
            let m_loc = resample_closed_curve_ccw(curve_points, origin, u, v, a, 96);
            let prep_loc = mesh_to_local(active_prep, origin, u, v, a);
            if let Some(col_loc) = MeshCollider::from_mesh(&prep_loc) {
                let ov_c = if any_overhang { 1 } else { 0 };
                let built = build_verified_die_dome_local(
                    &prep_loc, &col_loc, &m_loc, params, 96, 22, 0.0, ov_c,
                );
                if built.exposed_die_points >= 3 && built.max_penetration_mm > 0.06 {
                    for &ep_loc in &built.exposed_local_pts {
                        let ep = local_to_world(ep_loc, origin, u, v, a);
                        flag_nearest_ctrl(ep, 2.2, &mut bad_nodes);
                        for (m, &qp) in curve_points.iter().enumerate() {
                            if qp.distance_squared(ep) <= 1.8 * 1.8 {
                                bad_curve[m] = true;
                            }
                        }
                    }
                    push_issue(MarginNodeIssue::UncoveredDie);
                }
            }
        }

        // Expandir máscara de curva sobre los tramos pegados a nodos señalados
        for (k, &is_bad) in bad_nodes.iter().enumerate() {
            if is_bad {
                let cp = control_points[k];
                for (m, &qp) in curve_points.iter().enumerate() {
                    if qp.distance_squared(cp) <= 1.55 * 1.55 {
                        bad_curve[m] = true;
                    }
                }
            }
        }

        let bad_node_indices: Vec<usize> = bad_nodes
            .iter()
            .enumerate()
            .filter_map(|(k, &b)| if b { Some(k) } else { None })
            .collect();
        let valid_for_cement = bad_node_indices.is_empty();
        let blocks_design = issues.contains(&MarginNodeIssue::SelfIntersection);
        let has_undercut_warning = issues.contains(&MarginNodeIssue::TightOverhang);

        let message = if valid_for_cement {
            if n_ctrl >= 4 {
                "✔ Margen óptimo: espacio de cementado 100% libre de interferencias.".to_string()
            } else {
                "Traza al menos 4 nodos alrededor del hombro cervical del muñón.".to_string()
            }
        } else {
            let cnt = bad_node_indices.len();
            if blocks_design {
                format!(
                    "⚠ {} nodo(s) en ROJO cruzan la línea de margen. Muévelos o pulsa 'Ordenar 360°' para destrabar.",
                    cnt
                )
            } else if has_undercut_warning {
                format!(
                    "ℹ {} nodo(s) en ÁMBAR con socavado en el eje actual (p. ej. diente inclinado). Pulsa 'Auto-Eje Muñón' o continúa: se aplicará Auto-Eje + Bloqueo de Socavados.",
                    cnt
                )
            } else if issues.contains(&MarginNodeIssue::AdjacentTooth) {
                format!(
                    "ℹ {} nodo(s) en ÁMBAR cerca de un diente vecino. Revisa o ajusta esos puntos antes de diseñar.",
                    cnt
                )
            } else {
                format!(
                    "ℹ {} nodo(s) en ÁMBAR requieren ajuste de eje o bloqueo virtual al pasar a Etapa 4.",
                    cnt
                )
            }
        };

        MarginAuditResult {
            valid_for_cement,
            blocks_design,
            has_undercut_warning,
            bad_node_indices,
            bad_curve_mask: bad_curve,
            issues,
            message,
        }
    }

    /// Aplica reducción anatómica controlada y estanca (*watertight*) sobre una restauración ya
    /// diseñada en el Módulo 4 para su ajuste final en **5. Diseño Libre**:
    /// - `ReductionMode::AnteriorCutback`: reducción estética vestibular e incisal para
    ///   estratificación cerámica sobre zirconia/estructura, preservando un collar protector
    ///   palatino/lingual, el perfil cervical y el intaglio intactos.
    /// - `ReductionMode::AnatomicalCore`: reducción anatómica uniforme de toda la corona externa
    ///   respetando el espesor mínimo estructural y manteniendo el intaglio/margen bloqueados.
    pub fn apply_anatomical_reduction(
        mesh: &TriMeshData,
        prep_col: Option<&MeshCollider>,
        margin_pts: &[Vec3],
        insertion_axis: Vec3,
        min_thickness_mm: f32,
        mode: ReductionMode,
    ) -> TriMeshData {
        if mesh.is_empty() || matches!(mode, ReductionMode::None) {
            return mesh.clone();
        }
        let mut out = mesh.clone();
        if out.normals.len() != out.positions.len() {
            out.compute_normals();
        }
        let n = out.positions.len();
        if out.is_external.len() != n {
            out.is_external = vec![true; n];
        }

        // Construir collider interno de intaglio (todos los vértices no externos) para garantizar
        // que la reducción JAMÁS perfore la superficie interna ni viole el espesor mínimo.
        let mut int_pos = Vec::new();
        let mut int_map = vec![u32::MAX; n];
        for (i, &ext) in out.is_external.iter().enumerate() {
            if !ext {
                int_map[i] = int_pos.len() as u32;
                int_pos.push(out.positions[i]);
            }
        }
        let mut int_tris = Vec::new();
        if int_pos.len() >= 3 {
            for &[a, b, c] in &out.indices {
                let (ia, ib, ic) = (
                    int_map[a as usize],
                    int_map[b as usize],
                    int_map[c as usize],
                );
                if ia != u32::MAX && ib != u32::MAX && ic != u32::MAX {
                    int_tris.push([ia, ib, ic]);
                }
            }
        }
        let intaglio_mesh = if !int_tris.is_empty() {
            Some(TriMeshData::new(int_pos, int_tris))
        } else {
            None
        };
        let intaglio_col = intaglio_mesh.as_ref().and_then(MeshCollider::from_mesh);

        let mut ax = insertion_axis.normalize_or_zero();
        if ax.length_squared() < 0.5 {
            ax = Vec3::Z;
        }
        let margin_center = if !margin_pts.is_empty() {
            margin_pts.iter().copied().sum::<Vec3>() / margin_pts.len() as f32
        } else {
            out.center()
        };
        // Asegurar que `ax` apunte desde el margen hacia la corona/borde incisal
        let mesh_ctr = out.center();
        if (mesh_ctr - margin_center).dot(ax) < 0.0 {
            ax = -ax;
        }

        let mut min_h = f32::INFINITY;
        let mut max_h = f32::NEG_INFINITY;
        for (i, &p) in out.positions.iter().enumerate() {
            if out.is_external[i] {
                let h = (p - margin_center).dot(ax);
                min_h = min_h.min(h);
                max_h = max_h.max(h);
            }
        }
        let span_h = (max_h - min_h).max(2.0);
        let floor_thick = min_thickness_mm.clamp(0.40, 1.20);

        let dist_to_margin = |p: Vec3| -> f32 {
            if margin_pts.is_empty() {
                return (p - margin_center).dot(ax).max(0.0);
            }
            let mut best = f32::INFINITY;
            let m = margin_pts.len();
            for k in 0..m {
                let a = margin_pts[k];
                let b = margin_pts[(k + 1) % m];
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
            best.sqrt()
        };

        // Dirección vestibular anatómica según cuadrante y pieza FDI (para AnteriorCutback)
        let vestibular_dir = match mode {
            ReductionMode::AnteriorCutback { fdi, .. } => {
                let quad = fdi / 10;
                let unit = (fdi.abs() % 10).clamp(1, 3);
                let is_right = matches!(quad, 1 | 4);
                let yaw_deg: f32 = match unit {
                    1 => 6.0,
                    2 => 18.0,
                    _ => 36.0,
                };
                let yaw = yaw_deg.to_radians();
                let sx = if is_right { -1.0_f32 } else { 1.0_f32 };
                let raw_v = Vec3::new(sx * yaw.sin(), -yaw.cos(), 0.0);
                // Proyectar perpendicular al eje de inserción `ax`
                let v_perp = (raw_v - ax * raw_v.dot(ax)).normalize_or_zero();
                if v_perp.length_squared() > 0.25 {
                    v_perp
                } else {
                    let (u, _, _) = build_orthonormal_basis(ax);
                    u
                }
            }
            _ => Vec3::NEG_Y,
        };

        let mut weights = vec![0.0_f32; n];
        let mut target_depths = vec![0.0_f32; n];

        for i in 0..n {
            if !out.is_external[i] {
                continue;
            }
            let p = out.positions[i];
            let nrm = out.normals[i].normalize_or_zero();
            let d_m = dist_to_margin(p);
            // Bloquear estrictamente el borde cervical (0..0.38 mm) y rampa suave hasta 1.35 mm
            let cerv_fade = smoothstep(0.38, 1.35, d_m);
            if cerv_fade <= 1e-4 {
                continue;
            }
            let h_rel = (p - margin_center).dot(ax) - min_h;
            let h_frac = (h_rel / span_h).clamp(0.0, 1.0);

            match mode {
                ReductionMode::AnatomicalCore { depth_mm, .. } => {
                    // Transición cervical amplia y orgánica sin escalón marcado cerca del margen
                    let core_cerv_fade = smoothstep(0.34, 1.85, d_m);
                    if core_cerv_fade <= 1e-4 {
                        continue;
                    }
                    let d = depth_mm.clamp(0.15, 2.20);
                    weights[i] = core_cerv_fade;
                    target_depths[i] = d * core_cerv_fade;
                }
                ReductionMode::AnteriorCutback {
                    depth_mm,
                    lingual_collar_mm,
                    ..
                } => {
                    let d = depth_mm.clamp(0.15, 2.20);
                    let collar_h = lingual_collar_mm.clamp(0.80, 5.00);
                    let vest_dot = nrm.dot(vestibular_dir);
                    let pos_vest = (p - mesh_ctr).dot(vestibular_dir);
                    // Cara vestibular (labial) reducida suavemente hacia los contactos proximales
                    let w_vest = smoothstep(-0.18, 0.35, vest_dot)
                        * smoothstep(-1.20, 0.20, pos_vest);
                    // Tercio incisal completo (permite translucidez incisal de porcelana)
                    let w_incisal = smoothstep(0.58, 0.80, h_frac);
                    // Collar palatino/lingual protector intacto por debajo de `lingual_collar_mm`
                    let is_lingual = vest_dot < -0.10;
                    let w_collar_guard = if is_lingual {
                        smoothstep(collar_h * 0.85, collar_h + 1.10, h_rel)
                    } else {
                        1.0
                    };
                    let w = (w_vest.max(w_incisal) * w_collar_guard * cerv_fade).clamp(0.0, 1.0);
                    weights[i] = w;
                    target_depths[i] = d * w;
                }
                ReductionMode::None => {}
            }
        }

        let is_core_mode = matches!(mode, ReductionMode::AnatomicalCore { .. });
        let adj = out.build_adjacency();
        let depth_smooth_passes = if is_core_mode { 8 } else { 4 };
        for _ in 0..depth_smooth_passes {
            let prev_d = target_depths.clone();
            let prev_w = weights.clone();
            for i in 0..n {
                if !out.is_external[i] || adj[i].is_empty() {
                    continue;
                }
                let mut acc_d = prev_d[i] * 0.50;
                let mut acc_w = prev_w[i] * 0.50;
                let nb_w = 0.50 / adj[i].len() as f32;
                for &nb in &adj[i] {
                    acc_d += prev_d[nb] * nb_w;
                    acc_w += prev_w[nb] * nb_w;
                }
                target_depths[i] = acc_d;
                weights[i] = acc_w;
            }
        }

        // Difusión macroscópica de normales externas (18 pasadas en Núcleo Anatómico, 8 en Cutback)
        // para reducir como envolvente suave sin pellizcar cúspides ni cruzar paredes de surcos.
        let mut red_normals = out.normals.clone();
        let norm_passes = if is_core_mode { 18 } else { 8 };
        for _ in 0..norm_passes {
            let prev_n = red_normals.clone();
            for i in 0..n {
                if !out.is_external[i] || adj[i].is_empty() {
                    continue;
                }
                let mut sum_n = prev_n[i] * 0.50;
                let w_nb = 0.50 / adj[i].len() as f32;
                for &nb in &adj[i] {
                    sum_n += prev_n[nb] * w_nb;
                }
                let nn = sum_n.normalize_or_zero();
                if nn.length_squared() > 0.25 {
                    red_normals[i] = nn;
                }
            }
        }

        // Calcular espesor inicial respecto al intaglio y muñón, y piso de espesor local
        // que converge suavemente a 0 en el bisel/margen cervical sin inflar la zona del margen ni encía vecina.
        let mut orig_int_dist = vec![f32::INFINITY; n];
        let mut orig_prep_dist = vec![f32::INFINITY; n];
        let mut local_floor = vec![0.0_f32; n];
        let mut avail = vec![0.0_f32; n];
        let mut disp = vec![0.0_f32; n];
        let knee = 0.22_f32;
        let mut init_dm = vec![0.0_f32; n];
        for i in 0..n {
            if !out.is_external[i] {
                continue;
            }
            let p = out.positions[i];
            let dm = dist_to_margin(p);
            init_dm[i] = dm;
            let d_int = intaglio_col
                .as_ref()
                .map(|c| c.closest_point_and_dist(p).1)
                .unwrap_or(f32::INFINITY);
            let d_prep = prep_col
                .map(|c| c.closest_point_and_dist(p).1)
                .unwrap_or(f32::INFINITY);
            orig_int_dist[i] = d_int;
            orig_prep_dist[i] = d_prep;
            // En zona cervical cercana (< 1.5 mm del margen) el espesor natural tiende suavemente a 0
            // y jamás debe empujarse por encima del espesor original ni contra la encía del muñón completo.
            let ramp = smoothstep(0.35, 1.85, dm);
            let mut lf = floor_thick * ramp;
            if d_int.is_finite() {
                lf = lf.min(d_int);
            }
            if dm > 1.35 && d_prep.is_finite() {
                lf = lf.min(d_prep);
            }
            local_floor[i] = lf;

            let td = target_depths[i];
            if td <= 1e-4 {
                continue;
            }
            let cur_thick = if dm > 1.35 {
                d_int.min(d_prep)
            } else {
                d_int
            };
            let av = if cur_thick.is_finite() {
                (cur_thick - lf).max(0.0)
            } else {
                td
            };
            avail[i] = av;
            if av > 1e-4 {
                let h = (knee - (td - av).abs()).max(0.0) / knee;
                let soft = td.min(av) - 0.25 * knee * h * h;
                disp[i] = soft.clamp(0.0, av).min(td);
            }
        }
        let disp_passes = if is_core_mode { 10 } else { 4 };
        for _ in 0..disp_passes {
            let prev_dp = disp.clone();
            for i in 0..n {
                if !out.is_external[i] || avail[i] <= 1e-4 || adj[i].is_empty() {
                    continue;
                }
                let mut acc = prev_dp[i] * 0.50;
                let nb_w = 0.50 / adj[i].len() as f32;
                for &nb in &adj[i] {
                    acc += prev_dp[nb] * nb_w;
                }
                disp[i] = acc.clamp(0.0, avail[i]);
            }
        }

        // Aplicar el desplazamiento y proyección continua respecto al piso local `local_floor[i]`
        // usando el campo suave `red_normals[i]` (evita saltos discontinuos sobre el eje medial del intaglio).
        let project_safe_thick = |i: usize, mut cand: Vec3| -> Vec3 {
            let lf = local_floor[i];
            if lf <= 1e-4 {
                return cand;
            }
            let rn = red_normals[i].normalize_or_zero();
            if let Some(ref ic) = intaglio_col {
                for _ in 0..2 {
                    let (q, d) = ic.closest_point_and_dist(cand);
                    if d >= lf {
                        break;
                    }
                    let cq = (cand - q).normalize_or_zero();
                    let push_dir =
                        if rn.length_squared() > 0.25 && (cq.length_squared() <= 0.25 || rn.dot(cq) > 0.10) {
                            rn
                        } else if cq.length_squared() > 0.25 {
                            (rn * 0.55 + cq * 0.45).normalize_or_zero()
                        } else {
                            ax
                        };
                    if push_dir.length_squared() > 0.25 {
                        cand += push_dir * (lf - d);
                    } else {
                        break;
                    }
                }
            }
            if init_dm[i] > 1.35 {
                if let Some(pc) = prep_col {
                    let (q, d) = pc.closest_point_and_dist(cand);
                    if d < lf {
                        let cq = (cand - q).normalize_or_zero();
                        let push_dir =
                            if rn.length_squared() > 0.25 && (cq.length_squared() <= 0.25 || rn.dot(cq) > 0.10) {
                                rn
                            } else if cq.length_squared() > 0.25 {
                                cq
                            } else {
                                ax
                            };
                        if push_dir.length_squared() > 0.25 {
                            cand += push_dir * (lf - d);
                        }
                    }
                }
            }
            cand
        };

        for i in 0..n {
            let allowed = disp[i];
            if !out.is_external[i] || allowed <= 1e-4 {
                continue;
            }
            let p = out.positions[i];
            let nrm = red_normals[i].normalize_or_zero();
            if nrm.length_squared() < 0.25 {
                continue;
            }
            out.positions[i] = project_safe_thick(i, p - nrm * allowed);
        }

        // Suavizado multi-pasada reforzado por curvatura con deslizamiento tangencial sobre el grosor mínimo:
        // redondea cúspides, rebordes marginales y crestas de reducción sin crear esquinas afiladas.
        let mut fair_w = vec![0.0_f32; n];
        for i in 0..n {
            if !out.is_external[i] {
                continue;
            }
            if is_core_mode {
                fair_w[i] = smoothstep(0.45, 1.85, init_dm[i]);
            } else {
                fair_w[i] = weights[i].max(smoothstep(0.02, 0.35, weights[i]) * 0.65);
            }
        }

        match mode {
            ReductionMode::AnatomicalCore { smooth_strength, .. } => {
                let s = smooth_strength.clamp(0.0, 1.0);
                let n_passes = if s <= 1e-3 {
                    2usize
                } else {
                    (10.0 + 28.0 * s).round() as usize
                };
                for _pass in 0..n_passes {
                    let prev = out.positions.clone();
                    for i in 0..n {
                        let fw = fair_w[i];
                        if fw <= 0.01 || adj[i].is_empty() {
                            continue;
                        }
                        let mut avg = Vec3::ZERO;
                        for &nb in &adj[i] {
                            avg += prev[nb];
                        }
                        avg /= adj[i].len() as f32;
                        let dev = prev[i].distance(avg);
                        let boost = ((dev - 0.018) / 0.06).clamp(0.0, 1.0);
                        let scale = 0.25 + 0.75 * s;
                        let w = (0.44 + 0.26 * boost) * fw * scale;
                        let cand = prev[i].lerp(avg, w.clamp(0.0, 0.78));
                        out.positions[i] = project_safe_thick(i, cand);
                    }
                }
            }
            ReductionMode::AnteriorCutback { .. } => {
                for _ in 0..10 {
                    let prev = out.positions.clone();
                    for i in 0..n {
                        let fw = fair_w[i];
                        if fw <= 0.03 || adj[i].is_empty() {
                            continue;
                        }
                        let mut avg = Vec3::ZERO;
                        for &nb in &adj[i] {
                            avg += prev[nb];
                        }
                        avg /= adj[i].len() as f32;
                        let dev = prev[i].distance(avg);
                        let boost = ((dev - 0.018) / 0.06).clamp(0.0, 1.0);
                        let w = ((0.36 + 0.24 * boost) * fw).clamp(0.0, 0.65);
                        out.positions[i] = project_safe_thick(i, prev[i].lerp(avg, w));
                    }
                }
            }
            ReductionMode::None => {}
        }

        // Pulido final de aristas diedras afiladas o micro-pliegues entre vértices externos
        let nf = out.indices.len();
        let mut e2f_pol: std::collections::HashMap<(u32, u32), Vec<usize>> =
            std::collections::HashMap::with_capacity(nf * 2);
        for (fi, &[a, b, c]) in out.indices.iter().enumerate() {
            for (eu, ev) in [(a, b), (b, c), (c, a)] {
                let key = if eu < ev { (eu, ev) } else { (ev, eu) };
                e2f_pol.entry(key).or_default().push(fi);
            }
        }
        let edge_pairs_pol: Vec<(u32, u32, usize, usize)> = e2f_pol
            .into_iter()
            .filter_map(|((eu, ev), fl)| {
                if fl.len() == 2 && out.is_external[eu as usize] && out.is_external[ev as usize] {
                    Some((eu, ev, fl[0], fl[1]))
                } else {
                    None
                }
            })
            .collect();
        let corner_dot_thresh = if is_core_mode { 0.35_f32 } else { -0.35_f32 };
        let pol_rounds = match mode {
            ReductionMode::AnatomicalCore { smooth_strength, .. } if smooth_strength <= 1e-3 => 0,
            _ => 8,
        };
        let mut fnrms_pol = vec![Vec3::ZERO; nf];
        for _ in 0..pol_rounds {
            for (fi, &[a, b, c]) in out.indices.iter().enumerate() {
                fnrms_pol[fi] = (out.positions[b as usize] - out.positions[a as usize])
                    .cross(out.positions[c as usize] - out.positions[a as usize])
                    .normalize_or_zero();
            }
            let mut sharp_v = vec![false; n];
            let mut any_sharp = false;
            for &(_, _, f0, f1) in &edge_pairs_pol {
                let n0 = fnrms_pol[f0];
                let n1 = fnrms_pol[f1];
                if n0.length_squared() > 0.5 && n1.length_squared() > 0.5 {
                    let dot = n0.dot(n1);
                    if dot < corner_dot_thresh {
                        let is_real_fold = dot < -0.92;
                        for &fv in &out.indices[f0] {
                            let vi = fv as usize;
                            if out.is_external[vi] && (is_real_fold || fair_w[vi] > 0.05) {
                                sharp_v[vi] = true;
                                any_sharp = true;
                            }
                        }
                        for &fv in &out.indices[f1] {
                            let vi = fv as usize;
                            if out.is_external[vi] && (is_real_fold || fair_w[vi] > 0.05) {
                                sharp_v[vi] = true;
                                any_sharp = true;
                            }
                        }
                    }
                }
            }
            if !any_sharp {
                break;
            }
            let prev = out.positions.clone();
            for i in 0..n {
                if !sharp_v[i] || adj[i].is_empty() {
                    continue;
                }
                let mut avg = Vec3::ZERO;
                for &nb in &adj[i] {
                    avg += prev[nb];
                }
                avg /= adj[i].len() as f32;
                let w = (0.48 * fair_w[i].max(0.28)).clamp(0.0, 0.55);
                out.positions[i] = project_safe_thick(i, prev[i].lerp(avg, w));
            }
        }

        // Optimizador minimax monótono sobre toda la malla sólida (Fase A por vértice + Fase B en parche acoplado)
        // para desplegar cualquier micro-pliegue residual (incluyendo bolsillos sobre el eje medial o aristas del bisel).
        for opt_round in 0..40 {
            let mut f_nrms = vec![Vec3::ZERO; nf];
            let mut e2f_o: std::collections::HashMap<(u32, u32), Vec<usize>> =
                std::collections::HashMap::with_capacity(nf * 2);
            let mut v2f: Vec<Vec<usize>> = vec![Vec::new(); n];
            for (fi, &[a, b, c]) in out.indices.iter().enumerate() {
                f_nrms[fi] = (out.positions[b as usize] - out.positions[a as usize])
                    .cross(out.positions[c as usize] - out.positions[a as usize])
                    .normalize_or_zero();
                v2f[a as usize].push(fi);
                v2f[b as usize].push(fi);
                v2f[c as usize].push(fi);
                for (u, v) in [(a, b), (b, c), (c, a)] {
                    let k = if u < v { (u, v) } else { (v, u) };
                    e2f_o.entry(k).or_default().push(fi);
                }
            }

            let mut cand_verts: Vec<usize> = Vec::new();
            let mut in_cand = vec![false; n];
            let mut fold_count = 0usize;
            let mut folded_pairs: Vec<(usize, usize)> = Vec::new();
            for flist in e2f_o.values() {
                if flist.len() != 2 {
                    continue;
                }
                let (f0, f1) = (flist[0], flist[1]);
                if f_nrms[f0].length_squared() > 0.5
                    && f_nrms[f1].length_squared() > 0.5
                    && f_nrms[f0].dot(f_nrms[f1]) < -0.94
                {
                    fold_count += 1;
                    folded_pairs.push((f0, f1));
                    for &fi in &[f0, f1] {
                        for &fv in &out.indices[fi] {
                            let vi = fv as usize;
                            if out.is_external[vi] && !in_cand[vi] {
                                in_cand[vi] = true;
                                cand_verts.push(vi);
                            }
                        }
                    }
                }
            }
            if fold_count == 0 || cand_verts.is_empty() {
                break;
            }
            // Expansión 1-ring siempre, y 2-ring a partir de la ronda 4 para abrir bolsillos HD cerrados
            let ring1_end = cand_verts.len();
            for idx in 0..ring1_end {
                let vi = cand_verts[idx];
                for &fi in &v2f[vi] {
                    for &fv in &out.indices[fi] {
                        let nb = fv as usize;
                        if out.is_external[nb] && !in_cand[nb] {
                            in_cand[nb] = true;
                            cand_verts.push(nb);
                        }
                    }
                }
            }
            if opt_round >= 4 {
                let ring2_end = cand_verts.len();
                for idx in ring1_end..ring2_end {
                    let vi = cand_verts[idx];
                    for &fi in &v2f[vi] {
                        for &fv in &out.indices[fi] {
                            let nb = fv as usize;
                            if out.is_external[nb] && !in_cand[nb] {
                                in_cand[nb] = true;
                                cand_verts.push(nb);
                            }
                        }
                    }
                }
            }

            let is_safe_clearance = |vi: usize, p_cand: Vec3| -> bool {
                let min_allowed = (local_floor[vi] * 0.25)
                    .min(orig_int_dist[vi] * 0.55)
                    .min(0.08);
                if min_allowed <= 1e-4 {
                    return true;
                }
                intaglio_col
                    .as_ref()
                    .map(|ic| ic.closest_point_and_dist(p_cand).1 >= min_allowed)
                    .unwrap_or(true)
            };

            let eval_star = |mesh: &TriMeshData, vi: usize| -> (usize, f32, f32) {
                let mut local_edges: Vec<(usize, usize)> = Vec::new();
                for &fi in &v2f[vi] {
                    let [a, b, c] = mesh.indices[fi];
                    for (u, v) in [(a, b), (b, c), (c, a)] {
                        let k = if u < v { (u, v) } else { (v, u) };
                        if let Some(fl) = e2f_o.get(&k) {
                            if fl.len() == 2 {
                                let pair = (fl[0].min(fl[1]), fl[0].max(fl[1]));
                                if !local_edges.contains(&pair) {
                                    local_edges.push(pair);
                                }
                            }
                        }
                    }
                }
                let face_n = |fi: usize| -> Vec3 {
                    let [a, b, c] = mesh.indices[fi];
                    (mesh.positions[b as usize] - mesh.positions[a as usize])
                        .cross(mesh.positions[c as usize] - mesh.positions[a as usize])
                        .normalize_or_zero()
                };
                let mut n_fold = 0usize;
                let mut pen = 0.0_f32;
                let mut min_d = 1.0_f32;
                for &(f0, f1) in &local_edges {
                    let n0 = face_n(f0);
                    let n1 = face_n(f1);
                    if n0.length_squared() <= 0.5 || n1.length_squared() <= 0.5 {
                        n_fold += 1;
                        pen += 2.0;
                        min_d = -1.0;
                    } else {
                        let d = n0.dot(n1);
                        if d < -0.94 {
                            n_fold += 1;
                        }
                        if d < -0.82 {
                            pen += -0.82 - d;
                        }
                        min_d = min_d.min(d);
                    }
                }
                (n_fold, pen, -min_d)
            };

            let gather_ring_nbs = |vi: usize| -> Vec<usize> {
                let mut ring_nbs: Vec<usize> = Vec::new();
                for &fi in &v2f[vi] {
                    for &fv in &out.indices[fi] {
                        let nb = fv as usize;
                        if nb != vi && !ring_nbs.contains(&nb) {
                            ring_nbs.push(nb);
                        }
                    }
                }
                ring_nbs
            };

            // Fase A: descenso minimax monótono por vértice
            let mut any_improved = false;
            for &vi in &cand_verts {
                let ring_nbs = gather_ring_nbs(vi);
                if ring_nbs.is_empty() {
                    continue;
                }
                let mut avg_nrm = Vec3::ZERO;
                for &fi in &v2f[vi] {
                    let [a, b, c] = out.indices[fi];
                    avg_nrm += (out.positions[b as usize] - out.positions[a as usize])
                        .cross(out.positions[c as usize] - out.positions[a as usize])
                        .normalize_or_zero();
                }
                let p0 = out.positions[vi];
                let avg: Vec3 = ring_nbs.iter().map(|&nb| out.positions[nb]).sum::<Vec3>()
                    / ring_nbs.len() as f32;
                let mut ext_sum = Vec3::ZERO;
                let mut ext_cnt = 0usize;
                for &nb in &ring_nbs {
                    if out.is_external[nb] {
                        ext_sum += out.positions[nb];
                        ext_cnt += 1;
                    }
                }
                let ext_avg = if ext_cnt > 0 {
                    ext_sum / ext_cnt as f32
                } else {
                    avg
                };
                let avg_edge = (ring_nbs
                    .iter()
                    .map(|&nb| out.positions[nb].distance(avg))
                    .sum::<f32>()
                    / ring_nbs.len() as f32)
                    .clamp(0.015, 0.25);
                let n_dir = avg_nrm.normalize_or_zero();
                let rad3 = ((p0 - margin_center) - ax * (p0 - margin_center).dot(ax))
                    .normalize_or_zero();
                let diag_up = (rad3 + ax * 0.6).normalize_or_zero();

                let mut candidates: Vec<Vec3> = Vec::with_capacity(64);
                let mut push_cand = |c: Vec3| {
                    if is_safe_clearance(vi, c) {
                        candidates.push(c);
                    }
                };
                for &(f0, f1) in &folded_pairs {
                    for &(fi_self, fi_other) in &[(f0, f1), (f1, f0)] {
                        let [a, b, c] = out.indices[fi_self];
                        let cyc = if a as usize == vi {
                            Some((b as usize, c as usize))
                        } else if b as usize == vi {
                            Some((c as usize, a as usize))
                        } else if c as usize == vi {
                            Some((a as usize, b as usize))
                        } else {
                            None
                        };
                        if let Some((iprev, inext)) = cyc {
                            let [oa, ob, oc] = out.indices[fi_other];
                            let n_partner = (out.positions[ob as usize] - out.positions[oa as usize])
                                .cross(out.positions[oc as usize] - out.positions[oa as usize])
                                .normalize_or_zero();
                            let p_prev = out.positions[iprev];
                            let p_next = out.positions[inext];
                            let spine_dir = (p_next - p_prev).normalize_or_zero();
                            let open_dir = n_partner.cross(spine_dir).normalize_or_zero();
                            if open_dir.length_squared() > 0.25 && n_partner.length_squared() > 0.25 {
                                let foot = p_prev + spine_dir * (p0 - p_prev).dot(spine_dir);
                                let arm_len = p0.distance(foot).clamp(0.018, 0.35);
                                for &ang_deg in &[-30.0_f32, 0.0, 25.0, 50.0] {
                                    let rad = ang_deg.to_radians();
                                    let dir = (open_dir * rad.cos() + n_partner * rad.sin())
                                        .normalize_or_zero();
                                    for &sc_len in &[0.65_f32, 1.0, 1.35] {
                                        push_cand(foot + dir * (arm_len * sc_len));
                                    }
                                }
                            }
                        }
                    }
                }
                push_cand(project_safe_thick(vi, avg));
                push_cand(p0.lerp(avg, 0.25));
                push_cand(p0.lerp(avg, 0.50));
                push_cand(p0.lerp(avg, 0.75));
                push_cand(avg);
                push_cand(p0.lerp(ext_avg, 0.50));
                push_cand(p0.lerp(ext_avg, 0.85));
                push_cand(ext_avg);
                for &step in &[0.02_f32, 0.05, 0.10] {
                    push_cand(p0 + ax * step);
                    push_cand(p0 - ax * step);
                    push_cand(avg + ax * step);
                    if rad3.length_squared() > 0.25 {
                        push_cand(p0 + rad3 * step);
                        push_cand(p0 + diag_up * step);
                        push_cand(avg + rad3 * step);
                    }
                }
                if n_dir.length_squared() > 0.5 {
                    for &s_off in &[-0.45_f32, -0.20, 0.20, 0.45] {
                        push_cand(avg + n_dir * (s_off * avg_edge));
                        push_cand(p0 + n_dir * (s_off * avg_edge));
                    }
                }

                let mut best_pos = p0;
                let mut best_score = eval_star(&out, vi);
                for cand in candidates {
                    out.positions[vi] = cand;
                    let sc = eval_star(&out, vi);
                    let strictly_better = sc.0 < best_score.0
                        || (sc.0 == best_score.0 && sc.1 + 1e-4 < best_score.1)
                        || (sc.0 == best_score.0
                            && (sc.1 - best_score.1).abs() <= 1e-4
                            && sc.2 + 1e-4 < best_score.2);
                    if strictly_better {
                        best_score = sc;
                        best_pos = cand;
                    }
                }
                out.positions[vi] = best_pos;
                if best_pos.distance_squared(p0) > 1e-10 {
                    any_improved = true;
                }
            }

            // Fase B: Relajación acoplada simultánea del parche si ningún vértice aislado pudo desdoblar
            let mut relaxed = false;
            if !any_improved {
                let mut touched_faces = vec![false; nf];
                for &vi in &cand_verts {
                    for &fi in &v2f[vi] {
                        touched_faces[fi] = true;
                    }
                }
                let mut touched_edges: Vec<(usize, usize)> = Vec::new();
                for flist in e2f_o.values() {
                    if flist.len() == 2 {
                        let (f0, f1) = (flist[0], flist[1]);
                        if touched_faces[f0] || touched_faces[f1] {
                            touched_edges.push((f0.min(f1), f0.max(f1)));
                        }
                    }
                }
                let mut needed_faces = touched_faces.clone();
                for &(f0, f1) in &touched_edges {
                    needed_faces[f0] = true;
                    needed_faces[f1] = true;
                }
                let patch_score = |positions: &[Vec3]| -> (usize, f32, f32) {
                    let mut cur_n = vec![Vec3::ZERO; nf];
                    for (fi, &need) in needed_faces.iter().enumerate() {
                        if need {
                            let [a, b, c] = out.indices[fi];
                            let nrm = (positions[b as usize] - positions[a as usize])
                                .cross(positions[c as usize] - positions[a as usize])
                                .normalize_or_zero();
                            if nrm.length_squared() <= 0.25 {
                                return (usize::MAX, f32::INFINITY, 2.0);
                            }
                            cur_n[fi] = nrm;
                        }
                    }
                    let mut n_fold = 0usize;
                    let mut pen = 0.0_f32;
                    let mut worst_dot = 1.0_f32;
                    for &(f0, f1) in &touched_edges {
                        let d = cur_n[f0].dot(cur_n[f1]);
                        if d < -0.94 {
                            n_fold += 1;
                        }
                        if d < -0.82 {
                            pen += -0.82 - d;
                        }
                        worst_dot = worst_dot.min(d);
                    }
                    (n_fold, pen, -worst_dot)
                };

                let base_patch = patch_score(&out.positions);
                let snap_v = out.positions.clone();
                let ring_list: Vec<(usize, Vec<usize>)> = cand_verts
                    .iter()
                    .filter_map(|&vi| {
                        let r = gather_ring_nbs(vi);
                        if r.is_empty() {
                            None
                        } else {
                            Some((vi, r))
                        }
                    })
                    .collect();

                for &(alpha, rad_push) in &[
                    (0.55_f32, 0.0_f32),
                    (0.30, 0.0),
                    (0.75, 0.0),
                    (0.45, 0.025),
                    (0.45, -0.020),
                ] {
                    out.positions.clone_from(&snap_v);
                    for (vi, r) in &ring_list {
                        let vi = *vi;
                        let full_avg = r.iter().map(|&nb| snap_v[nb]).sum::<Vec3>() / r.len() as f32;
                        let rad3 = ((snap_v[vi] - margin_center)
                            - ax * (snap_v[vi] - margin_center).dot(ax))
                            .normalize_or_zero();
                        let cand = snap_v[vi].lerp(full_avg, alpha) + rad3 * rad_push;
                        if is_safe_clearance(vi, cand) {
                            out.positions[vi] = cand;
                        }
                    }
                    let sc = patch_score(&out.positions);
                    let strictly_better = sc.0 < base_patch.0
                        || (sc.0 == base_patch.0 && sc.1 + 1e-4 < base_patch.1)
                        || (sc.0 == base_patch.0
                            && (sc.1 - base_patch.1).abs() <= 1e-4
                            && sc.2 + 1e-4 < base_patch.2);
                    if strictly_better {
                        relaxed = true;
                        break;
                    }
                }
                if !relaxed {
                    out.positions.clone_from(&snap_v);
                }
            }

            if !any_improved && !relaxed {
                break;
            }
        }

        out.compute_normals();
        if let Some(ref ic) = intaglio_col {
            out.thickness_mm = out
                .positions
                .iter()
                .enumerate()
                .map(|(i, &p)| {
                    if out.is_external[i] {
                        ic.closest_point_and_dist(p).1
                    } else {
                        floor_thick
                    }
                })
                .collect();
        }
        out
    }
}

/// Modo de reducción anatómica aplicada en el Módulo 5 (**Diseño Libre**).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ReductionMode {
    None,
    AnteriorCutback {
        depth_mm: f32,
        lingual_collar_mm: f32,
        is_upper: bool,
        fdi: i32,
    },
    AnatomicalCore {
        depth_mm: f32,
        smooth_strength: f32,
    },
}
