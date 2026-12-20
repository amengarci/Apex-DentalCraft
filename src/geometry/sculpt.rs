//! Módulo 4 (Esculpido Libre y Morphing 3D sin Conflictos de Triángulos — CAD Dental Profesional)
//!
//! - `apply_brush_stroke`: Pinceles `Add` (Aumentar), `Remove` (Quitar) y `Smooth` (Suavizar)
//!   usando normal coherente de plano de cera + 2 pasadas de relajación tangencial 1-anillo
//!   y suavizado Taubin topológico (cero pliegues ni inversiones de triángulos).
//! - `MorphSession` / `apply_morph_drag`: Herramienta interactiva **Morphing 3D** para agarrar
//!   y deformar cúspides, rebordes y contornos con kernel $C^2$ Wendland, bloqueo de margen
//!   cervical y protección de grosor mínimo.
//! - `transform_adapted_crown_body`: Permite aplicar **Transformación Individual** sobre una
//!   corona ya adaptada manteniendo sellado el borde cervical.

use crate::geometry::mesh::{build_orthonormal_basis, smoothstep, wendland_c2, MeshCollider, TriMeshData};

/// Ancho de la franja junto al margen donde `Agregar` pasa de 0 a fuerza completa (mm).
pub const ADD_MARGIN_GUARD_MM: f32 = 0.10;

/// Perfil de pincel con concentración máxima en el punto central y difuminado suave C2
/// hacia el perímetro para modelar sin generar boquetes ni bordes abruptos.
#[inline]
pub fn sculpt_feathered_kernel(q: f32) -> f32 {
    let qc = q.clamp(0.0, 1.0);
    let w = wendland_c2(qc);
    w * (0.26 + 0.74 * (-3.5 * qc * qc).exp())
}
use glam::{Mat3, Quat, Vec2, Vec3};
use std::sync::Arc;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SculptMode {
    Add,
    Remove,
    Smooth,
    /// Pincel clínico de parche / puente de cera virtual para cerrar cavidades profundas
    /// (ej. acceso de endodoncia o chimenea en el centro de la meseta del muñón) y socavados
    /// a ras de la superficie sana circundante sin abultar la meseta.
    FillCavity,
}

/// Rejilla espacial densa (CSR) para consultas exactas O(1) de punto más cercano en lugar de O(N·M).
#[derive(Debug, Clone)]
pub struct PointSpatialGrid {
    pub cell_size: f32,
    pub inv_cell: f32,
    pub min_c: [i32; 3],
    pub max_c: [i32; 3],
    pub dims: [usize; 3],
    pub cells: Vec<(u32, u32)>,
    pub points: Vec<Vec3>,
}

impl PointSpatialGrid {
    pub fn from_points(pts: &[Vec3], target_cell_size: f32) -> Self {
        if pts.is_empty() {
            return Self {
                cell_size: target_cell_size.max(0.25),
                inv_cell: 1.0 / target_cell_size.max(0.25),
                min_c: [0; 3],
                max_c: [-1; 3],
                dims: [0, 0, 0],
                cells: Vec::new(),
                points: Vec::new(),
            };
        }
        let mut mn = Vec3::splat(f32::INFINITY);
        let mut mx = Vec3::splat(f32::NEG_INFINITY);
        for &p in pts {
            mn = mn.min(p);
            mx = mx.max(p);
        }
        let mut cs = target_cell_size.max(0.25);
        let span = mx - mn;
        while ((span.x / cs + 3.0) * (span.y / cs + 3.0) * (span.z / cs + 3.0)) > 220_000.0 {
            cs *= 1.25;
        }
        let inv = 1.0 / cs;
        let min_c = [
            (mn.x * inv).floor() as i32,
            (mn.y * inv).floor() as i32,
            (mn.z * inv).floor() as i32,
        ];
        let max_c = [
            (mx.x * inv).floor() as i32,
            (mx.y * inv).floor() as i32,
            (mx.z * inv).floor() as i32,
        ];
        let dx = (max_c[0] - min_c[0] + 1).max(1) as usize;
        let dy = (max_c[1] - min_c[1] + 1).max(1) as usize;
        let dz = (max_c[2] - min_c[2] + 1).max(1) as usize;
        let n_cells = dx * dy * dz;

        let mut counts = vec![0u32; n_cells];
        for &p in pts {
            let ix = ((p.x * inv).floor() as i32 - min_c[0]).clamp(0, dx as i32 - 1) as usize;
            let iy = ((p.y * inv).floor() as i32 - min_c[1]).clamp(0, dy as i32 - 1) as usize;
            let iz = ((p.z * inv).floor() as i32 - min_c[2]).clamp(0, dz as i32 - 1) as usize;
            counts[(ix * dy + iy) * dz + iz] += 1;
        }

        let mut cells = Vec::with_capacity(n_cells);
        let mut cursor = vec![0u32; n_cells];
        let mut offset = 0u32;
        for ci in 0..n_cells {
            let c = counts[ci];
            cells.push((offset, offset + c));
            cursor[ci] = offset;
            offset += c;
        }

        let mut sorted_pts = vec![Vec3::ZERO; pts.len()];
        for &p in pts {
            let ix = ((p.x * inv).floor() as i32 - min_c[0]).clamp(0, dx as i32 - 1) as usize;
            let iy = ((p.y * inv).floor() as i32 - min_c[1]).clamp(0, dy as i32 - 1) as usize;
            let iz = ((p.z * inv).floor() as i32 - min_c[2]).clamp(0, dz as i32 - 1) as usize;
            let ci = (ix * dy + iy) * dz + iz;
            let dst = cursor[ci] as usize;
            sorted_pts[dst] = p;
            cursor[ci] += 1;
        }

        Self {
            cell_size: cs,
            inv_cell: inv,
            min_c,
            max_c,
            dims: [dx, dy, dz],
            cells,
            points: sorted_pts,
        }
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    #[inline]
    fn cell_coords(&self, q: Vec3) -> [i32; 3] {
        [
            (q.x * self.inv_cell).floor() as i32,
            (q.y * self.inv_cell).floor() as i32,
            (q.z * self.inv_cell).floor() as i32,
        ]
    }

    /// Consulta exacta dentro de un radio máximo `max_radius`; devuelve `None` al instante si no hay puntos cercanos.
    #[inline]
    pub fn nearest_within(&self, q: Vec3, max_radius: f32) -> Option<(f32, Vec3)> {
        if self.points.is_empty() || max_radius <= 0.0 {
            return None;
        }
        let [cx, cy, cz] = self.cell_coords(q);
        let rc = (max_radius * self.inv_cell).ceil() as i32;
        let ix0 = (cx - rc).max(self.min_c[0]);
        let ix1 = (cx + rc).min(self.max_c[0]);
        if ix0 > ix1 {
            return None;
        }
        let iy0 = (cy - rc).max(self.min_c[1]);
        let iy1 = (cy + rc).min(self.max_c[1]);
        if iy0 > iy1 {
            return None;
        }
        let iz0 = (cz - rc).max(self.min_c[2]);
        let iz1 = (cz + rc).min(self.max_c[2]);
        if iz0 > iz1 {
            return None;
        }

        let dy = self.dims[1];
        let dz = self.dims[2];
        let r_max2 = max_radius * max_radius;
        let mut best_d2 = r_max2;
        let mut best_p = Vec3::ZERO;
        let mut found = false;

        for ix in ix0..=ix1 {
            let ux = (ix - self.min_c[0]) as usize;
            for iy in iy0..=iy1 {
                let uy = (iy - self.min_c[1]) as usize;
                let base = (ux * dy + uy) * dz;
                for iz in iz0..=iz1 {
                    let uz = (iz - self.min_c[2]) as usize;
                    let (start, end) = self.cells[base + uz];
                    for &p in &self.points[start as usize..end as usize] {
                        let d2 = p.distance_squared(q);
                        if d2 < best_d2 {
                            best_d2 = d2;
                            best_p = p;
                            found = true;
                        }
                    }
                }
            }
        }
        if found {
            Some((best_d2.sqrt(), best_p))
        } else {
            None
        }
    }

    /// Consulta exacta global (anillos de Chebyshev expansivos + respaldo lineal exacto si queda fuera de radio local).
    #[inline]
    pub fn nearest(&self, q: Vec3) -> (f32, Vec3) {
        if self.points.is_empty() {
            return (f32::INFINITY, Vec3::ZERO);
        }
        if self.points.len() <= 48 {
            return nearest_intaglio_dist_and_pt(&self.points, q);
        }
        let [cx, cy, cz] = self.cell_coords(q);
        let in_box = cx >= self.min_c[0]
            && cx <= self.max_c[0]
            && cy >= self.min_c[1]
            && cy <= self.max_c[1]
            && cz >= self.min_c[2]
            && cz <= self.max_c[2];

        if in_box {
            let dy = self.dims[1];
            let dz = self.dims[2];
            let mut best_d2 = f32::INFINITY;
            let mut best_p = Vec3::ZERO;

            for r in 0_i32..=5 {
                let ix0 = (cx - r).max(self.min_c[0]);
                let ix1 = (cx + r).min(self.max_c[0]);
                let iy0 = (cy - r).max(self.min_c[1]);
                let iy1 = (cy + r).min(self.max_c[1]);
                let iz0 = (cz - r).max(self.min_c[2]);
                let iz1 = (cz + r).min(self.max_c[2]);

                for ix in ix0..=ix1 {
                    let ux = (ix - self.min_c[0]) as usize;
                    let bx = (ix - cx).abs() == r;
                    for iy in iy0..=iy1 {
                        let uy = (iy - self.min_c[1]) as usize;
                        let by = (iy - cy).abs() == r;
                        let base = (ux * dy + uy) * dz;
                        for iz in iz0..=iz1 {
                            if r > 0 && !bx && !by && (iz - cz).abs() != r {
                                continue;
                            }
                            let uz = (iz - self.min_c[2]) as usize;
                            let (start, end) = self.cells[base + uz];
                            for &p in &self.points[start as usize..end as usize] {
                                let d2 = p.distance_squared(q);
                                if d2 < best_d2 {
                                    best_d2 = d2;
                                    best_p = p;
                                }
                            }
                        }
                    }
                }

                if r >= 1 && best_d2 <= ((r as f32) * self.cell_size).powi(2) {
                    return (best_d2.sqrt(), best_p);
                }
            }
        }

        nearest_intaglio_dist_and_pt(&self.points, q)
    }
}

#[derive(Debug, Clone)]
pub struct SculptStrokeCache {
    pub adjacency: Vec<Vec<usize>>,
    pub vertex_faces: Vec<Vec<usize>>,
    pub intaglio_grid: Option<PointSpatialGrid>,
    /// Strictly interior intaglio points (`!is_external` vertices with zero `is_external` neighbors),
    /// excluding the outer cervical margin rim so smoothing near margins never pushes embrasure spikes outward.
    pub interior_intaglio_grid: Option<PointSpatialGrid>,
    pub intaglio_collider: Option<Arc<MeshCollider>>,
    /// Continuous triangle collider exclusively over strictly interior intaglio vertices
    /// (excluding the outer margin seam ring) for spike-free `Smooth` clamping.
    pub interior_intaglio_collider: Option<Arc<MeshCollider>>,
    pub margin_seam_grid: Option<PointSpatialGrid>,
    pub open_boundary: Vec<bool>,
    pub has_intaglio: bool,
}

#[derive(Debug, Clone)]
pub struct MorphSession {
    pub base_mesh: TriMeshData,
    pub grab_point: Vec3,
    pub grab_normal: Vec3,
    pub active_indices: Vec<usize>,
    pub weights: Vec<f32>,
    pub base_d_intaglio: Vec<f32>,
    pub active_adjacency: Vec<Vec<usize>>,
    pub intaglio_grid: Option<PointSpatialGrid>,
}

#[derive(Debug, Clone)]
pub struct TransformSession {
    pub base_mesh: TriMeshData,
    pub is_adapted: bool,
    pub u: Vec3,
    pub v: Vec3,
    pub w: Vec3,
    pub origin: Vec3,
    pub mins: Vec3,
    pub maxs: Vec3,
    pub active_indices: Vec<usize>,
    pub cam_local: Vec<Vec3>,
    pub base_lock: Vec<f32>,
    pub intaglio_grid: Option<PointSpatialGrid>,
}

#[inline]
pub fn collect_intaglio_pts(mesh: &TriMeshData) -> Vec<Vec3> {
    if mesh.is_external.len() != mesh.positions.len() {
        return Vec::new();
    }
    mesh.positions
        .iter()
        .enumerate()
        .filter_map(|(i, &p)| if !mesh.is_external[i] { Some(p) } else { None })
        .collect()
}

#[inline]
pub fn nearest_intaglio_dist_and_pt(intaglio: &[Vec3], q: Vec3) -> (f32, Vec3) {
    let mut best_d2 = f32::INFINITY;
    let mut best_p = Vec3::ZERO;
    for &p in intaglio {
        let d2 = p.distance_squared(q);
        if d2 < best_d2 {
            best_d2 = d2;
            best_p = p;
        }
    }
    (best_d2.sqrt(), best_p)
}

/// Construye los colisionadores triangulares continuos del intaglio (`!is_external`):
/// `(full_intaglio_collider, interior_only_collider_sin_borde_marginal)`.
fn build_intaglio_colliders(
    mesh: &TriMeshData,
    adjacency: &[Vec<usize>],
) -> (Option<Arc<MeshCollider>>, Option<Arc<MeshCollider>>) {
    let n = mesh.positions.len();
    if n == 0 || mesh.is_external.len() != n {
        return (None, None);
    }
    let build_from_mask = |keep: &[bool]| -> Option<Arc<MeshCollider>> {
        let mut map = vec![u32::MAX; n];
        let mut pos = Vec::new();
        for (i, &k) in keep.iter().enumerate() {
            if k {
                map[i] = pos.len() as u32;
                pos.push(mesh.positions[i]);
            }
        }
        if pos.is_empty() {
            return None;
        }
        let mut faces = Vec::new();
        for &[a, b, c] in &mesh.indices {
            let (ia, ib, ic) = (a as usize, b as usize, c as usize);
            if ia < n && ib < n && ic < n {
                let (ma, mb, mc) = (map[ia], map[ib], map[ic]);
                if ma != u32::MAX && mb != u32::MAX && mc != u32::MAX {
                    faces.push([ma, mb, mc]);
                }
            }
        }
        if faces.is_empty() {
            return None;
        }
        MeshCollider::from_mesh(&TriMeshData::new(pos, faces)).map(Arc::new)
    };

    let full_mask: Vec<bool> = mesh.is_external.iter().map(|&e| !e).collect();
    let interior_mask: Vec<bool> = (0..n)
        .map(|i| !mesh.is_external[i] && !adjacency[i].iter().any(|&nb| mesh.is_external[nb]))
        .collect();
    (build_from_mask(&full_mask), build_from_mask(&interior_mask))
}

/// Proyecta y desliza un punto candidato sobre la superficie desplazada a distancia `floor_d`
/// del colisionador `col`, conservando íntegramente su desplazamiento tangencial a lo largo
/// del piso sin revertir jamás a la posición previa (cero congelamiento).
#[inline]
fn slide_point_on_collider_floor(
    cand: Vec3,
    p_prev: Vec3,
    n_hint: Vec3,
    floor_d: f32,
    col: &MeshCollider,
) -> (Vec3, f32, bool) {
    let (q_surf, cur_d, tri_n) = col.closest_point_dist_and_tri_normal(cand);
    if floor_d <= 1e-4 || cur_d >= floor_d {
        return (cand, cur_d, false);
    }
    let delta = cand - q_surf;
    let out_dir = if cur_d > 1e-5 && delta.dot(n_hint) > 0.10 * cur_d {
        delta / cur_d
    } else {
        let q_prev = col.project_point(p_prev);
        let prev_out = (p_prev - q_prev).normalize_or_zero();
        let aligned_tri = if tri_n.dot(n_hint) >= 0.0 { tri_n } else { -tri_n };
        if prev_out.length_squared() > 0.25 && prev_out.dot(n_hint) >= -0.15 {
            prev_out
        } else if aligned_tri.length_squared() > 0.25 {
            aligned_tri
        } else if n_hint.length_squared() > 0.25 {
            n_hint.normalize()
        } else {
            Vec3::Z
        }
    };
    let slid = q_surf + out_dir * floor_d;
    (slid, floor_d, true)
}

/// Promedio ponderado por longitud inversa de arista (Fujiwara/Desbrun) sobre el 1-anillo.
/// Evita distorsión en mallas anisótropas (anillos cervicales cercanos al margen) y atenúa
/// la tracción de anclajes bloqueados (`!is_external`) para evitar surcos cóncavos marginales.
#[inline]
fn weighted_1ring_avg(
    positions: &[Vec3],
    adj_v: &[usize],
    p_v: Vec3,
    is_external: Option<&[bool]>,
    external_only: bool,
    dirichlet_weight: f32,
) -> Option<(Vec3, usize)> {
    let mut acc = Vec3::ZERO;
    let mut w_sum = 0.0_f32;
    let mut cnt = 0usize;
    for &nb in adj_v {
        let nb_ext = is_external.and_then(|ext| ext.get(nb).copied()).unwrap_or(true);
        if external_only && !nb_ext {
            continue;
        }
        let len = p_v.distance(positions[nb]);
        let mut w = 1.0 / (len + 0.012);
        if !external_only && !nb_ext {
            w *= dirichlet_weight;
        }
        acc += positions[nb] * w;
        w_sum += w;
        cnt += 1;
    }
    if w_sum > 1e-8 && cnt > 0 {
        Some((acc / w_sum, cnt))
    } else {
        None
    }
}

/// Ajuste cuadrático regularizado ($h(u,v) = c_0 + c_1 u + c_2 v + c_3 u^2 + c_4 u v + c_5 v^2$)
/// de la superficie suave bajo el radio de la brocha, normalizado por `rad` e invariante ante la
/// densidad de malla (permite fundir pliegues en mallas HD de 37k triángulos sin achatar cúspides).
struct QuadraticBrushPatch {
    center: Vec3,
    u_ax: Vec3,
    v_ax: Vec3,
    n_patch: Vec3,
    coeffs: [f32; 6],
    rad: f32,
    h_min: f32,
    h_max: f32,
    valid: bool,
}

impl QuadraticBrushPatch {
    #[inline]
    fn eval_height(&self, p: Vec3) -> Option<f32> {
        if !self.valid {
            return None;
        }
        let rel = p - self.center;
        let un = rel.dot(self.u_ax) / self.rad;
        let vn = rel.dot(self.v_ax) / self.rad;
        let c = &self.coeffs;
        let h = c[0]
            + c[1] * un
            + c[2] * vn
            + c[3] * un * un
            + c[4] * un * vn
            + c[5] * vn * vn;
        if !h.is_finite() {
            return None;
        }
        let pad = 0.25 * self.rad;
        Some(h.clamp(self.h_min - pad, self.h_max + pad))
    }

    #[inline]
    fn eval_point(&self, p: Vec3) -> Option<Vec3> {
        let h_fit = self.eval_height(p)?;
        let rel = p - self.center;
        let cur_h = rel.dot(self.n_patch);
        Some(p + self.n_patch * (h_fit - cur_h))
    }
}

fn fit_quadratic_brush_patch(
    positions: &[Vec3],
    brush_indices: &[usize],
    brush_dists: &[f32],
    smooth_normals: &[Vec3],
    fallback_center: Vec3,
    rad: f32,
) -> QuadraticBrushPatch {
    let m_count = brush_indices.len();
    let rad_safe = rad.max(0.20);
    let mut w_sum = 0.0_f32;
    let mut avg_n = Vec3::ZERO;
    let mut plane_center = Vec3::ZERO;
    for (k, &vi) in brush_indices.iter().enumerate() {
        let w = wendland_c2(brush_dists[k] / rad_safe).max(1e-4);
        w_sum += w;
        avg_n += smooth_normals[k] * w;
        plane_center += positions[vi] * w;
    }
    if w_sum > 1e-6 {
        avg_n = avg_n.normalize_or_zero();
        plane_center /= w_sum;
    } else {
        avg_n = smooth_normals.first().copied().unwrap_or(Vec3::Z);
        plane_center = fallback_center;
    }
    if avg_n.length_squared() < 0.25 {
        avg_n = Vec3::Z;
    }
    let (u_ax, v_ax, n_patch) = build_orthonormal_basis(avg_n);

    if m_count < 10 {
        return QuadraticBrushPatch {
            center: plane_center,
            u_ax,
            v_ax,
            n_patch,
            coeffs: [0.0; 6],
            rad: rad_safe,
            h_min: 0.0,
            h_max: 0.0,
            valid: false,
        };
    }

    let mut a = [[0.0_f64; 6]; 6];
    let mut b = [0.0_f64; 6];
    let mut h_min = f32::INFINITY;
    let mut h_max = f32::NEG_INFINITY;
    let mut w_fit_sum = 0.0_f64;

    for (k, &vi) in brush_indices.iter().enumerate() {
        let w = (wendland_c2(brush_dists[k] / rad_safe) as f64).max(1e-4);
        let rel = positions[vi] - plane_center;
        let un = (rel.dot(u_ax) / rad_safe) as f64;
        let vn = (rel.dot(v_ax) / rad_safe) as f64;
        let h = rel.dot(n_patch);
        h_min = h_min.min(h);
        h_max = h_max.max(h);
        let phi = [1.0_f64, un, vn, un * un, un * vn, vn * vn];
        w_fit_sum += w;
        for r in 0..6 {
            b[r] += w * (h as f64) * phi[r];
            for c in r..6 {
                a[r][c] += w * phi[r] * phi[c];
            }
        }
    }
    for r in 0..6 {
        for c in 0..r {
            a[r][c] = a[c][r];
        }
    }
    let scale = w_fit_sum.max(1e-4);
    let ridge = [1e-4_f64, 1e-3, 1e-3, 3e-3, 3e-3, 3e-3];
    for r in 0..6 {
        a[r][r] += ridge[r] * scale;
    }

    // Eliminación gaussiana con pivoteo parcial en f64
    let mut mat = a;
    let mut rhs = b;
    for col in 0..6 {
        let mut piv = col;
        let mut max_v = mat[col][col].abs();
        for row in (col + 1)..6 {
            let v = mat[row][col].abs();
            if v > max_v {
                max_v = v;
                piv = row;
            }
        }
        if max_v < 1e-10 {
            return QuadraticBrushPatch {
                center: plane_center,
                u_ax,
                v_ax,
                n_patch,
                coeffs: [0.0; 6],
                rad: rad_safe,
                h_min,
                h_max,
                valid: false,
            };
        }
        if piv != col {
            mat.swap(piv, col);
            rhs.swap(piv, col);
        }
        let diag = mat[col][col];
        for row in (col + 1)..6 {
            let factor = mat[row][col] / diag;
            rhs[row] -= factor * rhs[col];
            for c in col..6 {
                mat[row][c] -= factor * mat[col][c];
            }
        }
    }
    let mut x = [0.0_f64; 6];
    for row in (0..6).rev() {
        let mut s = rhs[row];
        for c in (row + 1)..6 {
            s -= mat[row][c] * x[c];
        }
        x[row] = s / mat[row][row];
    }
    let coeffs = [
        x[0] as f32,
        x[1] as f32,
        x[2] as f32,
        x[3] as f32,
        x[4] as f32,
        x[5] as f32,
    ];
    let valid = coeffs.iter().all(|v| v.is_finite());

    QuadraticBrushPatch {
        center: plane_center,
        u_ax,
        v_ax,
        n_patch,
        coeffs,
        rad: rad_safe,
        h_min,
        h_max,
        valid,
    }
}

pub struct CrownSculptor;

impl CrownSculptor {
    /// Reparador quirúrgico local de pliegues en superficie exterior (parche de 3 anillos + halo):
    /// inspecciona únicamente caras con vértices móviles externos para respetar biseles cervicales
    /// sin cruzar el borde marginal hacia el intaglio bloqueado, desplegando bolsillos con halo 1/2-ring
    /// y protegiendo el piso de grosor mínimo mediante deslizamiento continuo.
    fn unfold_local_creases(
        mesh: &mut TriMeshData,
        brush_indices: &[usize],
        min_thickness_mm: f32,
        cache: &SculptStrokeCache,
    ) {
        let n = mesh.positions.len();
        if n == 0 || brush_indices.is_empty() || cache.vertex_faces.len() != n {
            return;
        }
        let has_ext_mask = mesh.is_external.len() == n;
        let is_movable = |v: usize| -> bool {
            v < n && (!has_ext_mask || mesh.is_external[v]) && !cache.open_boundary[v]
        };

        let mut in_patch = vec![false; n];
        let mut patch_v: Vec<usize> = Vec::with_capacity(brush_indices.len() * 3);
        for &vi in brush_indices {
            if is_movable(vi) && !in_patch[vi] {
                in_patch[vi] = true;
                patch_v.push(vi);
            }
        }
        if patch_v.is_empty() {
            return;
        }
        let mut frontier = patch_v.clone();
        for _ in 0..3 {
            let mut next_frontier = Vec::new();
            for &v in &frontier {
                if v < cache.adjacency.len() {
                    for &nb in &cache.adjacency[v] {
                        if is_movable(nb) && !in_patch[nb] {
                            in_patch[nb] = true;
                            patch_v.push(nb);
                            next_frontier.push(nb);
                        }
                    }
                }
            }
            frontier = next_frontier;
            if frontier.is_empty() {
                break;
            }
        }

        // Recolectar únicamente caras exteriores (`is_movable` impide cruzar al intaglio puro `!is_external`).
        let mut seen_f = vec![false; mesh.indices.len()];
        let mut local_faces: Vec<[u32; 3]> = Vec::new();
        for &vi in &patch_v {
            for &fi in &cache.vertex_faces[vi] {
                if !seen_f[fi] {
                    seen_f[fi] = true;
                    local_faces.push(mesh.indices[fi]);
                }
            }
        }
        let ring1_len = local_faces.len();
        for k in 0..ring1_len {
            let tri = local_faces[k];
            for fv in tri {
                let v_idx = fv as usize;
                if is_movable(v_idx) {
                    for &fi2 in &cache.vertex_faces[v_idx] {
                        if !seen_f[fi2] {
                            seen_f[fi2] = true;
                            local_faces.push(mesh.indices[fi2]);
                        }
                    }
                }
            }
        }
        if local_faces.is_empty() {
            return;
        }

        let mut emap: std::collections::HashMap<(u32, u32), [usize; 2]> =
            std::collections::HashMap::with_capacity(local_faces.len() * 2);
        let mut edge_cnt: std::collections::HashMap<(u32, u32), u8> =
            std::collections::HashMap::with_capacity(local_faces.len() * 2);
        for (fi, &[a, b, c]) in local_faces.iter().enumerate() {
            for (u_v, v_v) in [(a, b), (b, c), (c, a)] {
                let key = if u_v < v_v { (u_v, v_v) } else { (v_v, u_v) };
                let cnt = edge_cnt.entry(key).or_insert(0);
                if *cnt == 0 {
                    emap.insert(key, [fi, fi]);
                    *cnt = 1;
                } else if *cnt == 1 {
                    if let Some(pair) = emap.get_mut(&key) {
                        pair[1] = fi;
                    }
                    *cnt = 2;
                }
            }
        }
        let interior_edges: Vec<(usize, usize)> = emap
            .into_iter()
            .filter_map(|(k, pair)| {
                if edge_cnt.get(&k).copied() == Some(2) {
                    Some((pair[0], pair[1]))
                } else {
                    None
                }
            })
            .collect();

        for pass in 0..28 {
            let fnrms: Vec<Vec3> = local_faces
                .iter()
                .map(|&[a, b, c]| {
                    (mesh.positions[b as usize] - mesh.positions[a as usize])
                        .cross(mesh.positions[c as usize] - mesh.positions[a as usize])
                        .normalize_or_zero()
                })
                .collect();
            let mut bad_v = vec![false; n];
            let mut any_fold = false;

            for &(f0, f1) in &interior_edges {
                let (n0, n1) = (fnrms[f0], fnrms[f1]);
                if n0.length_squared() > 0.5 && n1.length_squared() > 0.5 && n0.dot(n1) < -0.55 {
                    any_fold = true;
                    for &fv in local_faces[f0].iter().chain(local_faces[f1].iter()) {
                        let idx = fv as usize;
                        if in_patch[idx] {
                            bad_v[idx] = true;
                        }
                    }
                }
            }
            if !any_fold {
                break;
            }

            let mut halo_v = vec![false; n];
            if pass >= 2 {
                for &vi in &patch_v {
                    if bad_v[vi] {
                        for &nb in &cache.adjacency[vi] {
                            if in_patch[nb] && !bad_v[nb] {
                                halo_v[nb] = true;
                            }
                        }
                    }
                }
                if pass >= 6 {
                    let h1: Vec<usize> = patch_v.iter().copied().filter(|&vi| halo_v[vi]).collect();
                    for vi in h1 {
                        for &nb in &cache.adjacency[vi] {
                            if in_patch[nb] && !bad_v[nb] {
                                halo_v[nb] = true;
                            }
                        }
                    }
                }
            }

            let mut updates: Vec<(usize, Vec3)> = Vec::new();
            for &vi in &patch_v {
                if (!bad_v[vi] && !halo_v[vi]) || cache.adjacency[vi].is_empty() {
                    continue;
                }
                let avg: Vec3 = cache.adjacency[vi]
                    .iter()
                    .map(|&nb| mesh.positions[nb])
                    .sum::<Vec3>()
                    / cache.adjacency[vi].len() as f32;
                let w_lerp = if bad_v[vi] { 0.72 } else { 0.42 };
                updates.push((vi, mesh.positions[vi].lerp(avg, w_lerp)));
            }
            for (vi, p_new) in updates {
                mesh.positions[vi] = p_new;
            }
        }
        let _ = min_thickness_mm;
    }

    /// Sanea activamente polígonos invertidos, pliegues agudos y triángulos aguja/degenerados
    /// bajo la brocha antes de esculpir o suavizar, devolviendo una normal exterior robusta del parche.
    fn repair_local_mesh_defects_under_brush(
        mesh: &mut TriMeshData,
        brush_indices: &[usize],
        brush_dists: &[f32],
        rad: f32,
        strength_mm: f32,
        min_thickness_mm: f32,
        cache: &SculptStrokeCache,
    ) -> Vec3 {
        let n = mesh.positions.len();
        if n == 0 || brush_indices.is_empty() || cache.vertex_faces.len() != n {
            return Vec3::Z;
        }
        let has_ext_mask = mesh.is_external.len() == n;
        let m_count = brush_indices.len();

        // 1. Calcular normal exterior robusta `patch_out_n` sin contaminarse con caras invertidas
        let mut rad_acc = Vec3::ZERO;
        let int_col = cache
            .interior_intaglio_collider
            .as_ref()
            .or(cache.intaglio_collider.as_ref());
        if let Some(icol) = int_col {
            for (k, &vi) in brush_indices.iter().enumerate() {
                let p = mesh.positions[vi];
                let q = icol.project_point(p);
                let out_v = (p - q).normalize_or_zero();
                if out_v.length_squared() > 0.25 {
                    let w = wendland_c2(brush_dists[k] / rad).max(0.05);
                    rad_acc += out_v * w;
                }
            }
        }

        let mut local_faces: Vec<usize> = Vec::with_capacity(m_count * 4);
        let mut seen_f = std::collections::HashSet::with_capacity(m_count * 4);
        for &vi in brush_indices {
            for &fi in &cache.vertex_faces[vi] {
                if seen_f.insert(fi) {
                    local_faces.push(fi);
                }
            }
        }
        let mut face_nrm_area: Vec<(usize, Vec3)> = Vec::with_capacity(local_faces.len());
        let mut area_acc = Vec3::ZERO;
        for &fi in &local_faces {
            if let Some(&[a, b, c]) = mesh.indices.get(fi) {
                let pa = mesh.positions[a as usize];
                let pb = mesh.positions[b as usize];
                let pc = mesh.positions[c as usize];
                let cr = (pb - pa).cross(pc - pa);
                face_nrm_area.push((fi, cr));
                if let Some(vn) = mesh.normals.get(a as usize) {
                    if cr.dot(*vn) >= 0.0 {
                        area_acc += cr;
                    }
                } else {
                    area_acc += cr;
                }
            }
        }
        let seed_n = if rad_acc.length_squared() > 0.04 {
            rad_acc.normalize()
        } else if area_acc.length_squared() > 1e-8 {
            area_acc.normalize()
        } else {
            mesh.normals
                .get(brush_indices[0])
                .copied()
                .unwrap_or(Vec3::Z)
                .normalize_or(Vec3::Z)
        };
        let mut clean_acc = Vec3::ZERO;
        for &(_fi, cr) in &face_nrm_area {
            if cr.dot(seed_n) > 0.0 {
                clean_acc += cr;
            }
        }
        let patch_out_n = if rad_acc.length_squared() > 0.04 && clean_acc.length_squared() > 1e-8 {
            (rad_acc.normalize() * 0.55 + clean_acc.normalize() * 0.45).normalize_or(seed_n)
        } else if clean_acc.length_squared() > 1e-8 {
            clean_acc.normalize()
        } else {
            seed_n
        };

        let is_movable = |v: usize| -> bool {
            v < n && (!has_ext_mask || mesh.is_external[v]) && !cache.open_boundary[v]
        };
        let has_margin_seam = cache.margin_seam_grid.is_some();
        let init_floor: Vec<f32> = if min_thickness_mm > 0.0 {
            if let Some(icol) = int_col {
                brush_indices
                    .iter()
                    .map(|&vi| {
                        let p = mesh.positions[vi];
                        let d_prev = p.distance(icol.project_point(p));
                        if let Some(mg) = &cache.margin_seam_grid {
                            let d_seam = mg
                                .nearest_within(p, 1.65)
                                .map(|(d, _)| d)
                                .unwrap_or(1.65);
                            let taper = smoothstep(0.015, 0.25, d_seam);
                            (min_thickness_mm * taper).min(d_seam * 0.90).min(d_prev)
                        } else {
                            min_thickness_mm.min(d_prev)
                        }
                    })
                    .collect()
            } else {
                vec![0.0; m_count]
            }
        } else {
            vec![0.0; m_count]
        };

        // 2 micro-pasadas de despliegue sobre vértices pertenecientes a defectos locales
        for _pass in 0..2 {
            let mut fnrm_map = std::collections::HashMap::with_capacity(local_faces.len());
            let mut degen_face = std::collections::HashSet::new();
            let mut f_emap: std::collections::HashMap<(u32, u32), [usize; 2]> =
                std::collections::HashMap::with_capacity(local_faces.len() * 2);
            let mut f_ecnt: std::collections::HashMap<(u32, u32), u8> =
                std::collections::HashMap::with_capacity(local_faces.len() * 2);

            for &fi in &local_faces {
                if let Some(&[a, b, c]) = mesh.indices.get(fi) {
                    let pa = mesh.positions[a as usize];
                    let pb = mesh.positions[b as usize];
                    let pc = mesh.positions[c as usize];
                    let cr = (pb - pa).cross(pc - pa);
                    let len_sq = cr.length_squared();
                    let l0 = pa.distance_squared(pb);
                    let l1 = pb.distance_squared(pc);
                    let l2 = pc.distance_squared(pa);
                    let max_l = l0.max(l1).max(l2);
                    let min_l = l0.min(l1).min(l2);
                    if len_sq < 1e-11 || max_l > 18.0 * min_l.max(1e-10) {
                        degen_face.insert(fi);
                    }
                    fnrm_map.insert(fi, cr.normalize_or_zero());
                    for (u, v) in [(a, b), (b, c), (c, a)] {
                        let key = if u < v { (u, v) } else { (v, u) };
                        let cnt = f_ecnt.entry(key).or_insert(0);
                        if *cnt == 0 {
                            f_emap.insert(key, [fi, fi]);
                            *cnt = 1;
                        } else if *cnt == 1 {
                            if let Some(pair) = f_emap.get_mut(&key) {
                                pair[1] = fi;
                            }
                            *cnt = 2;
                        }
                    }
                }
            }

            let mut folded_v = std::collections::HashSet::new();
            for (k, pair) in f_emap {
                if f_ecnt.get(&k).copied() == Some(2)
                    && is_movable(k.0 as usize)
                    && is_movable(k.1 as usize)
                {
                    let n0 = fnrm_map.get(&pair[0]).copied().unwrap_or(Vec3::ZERO);
                    let n1 = fnrm_map.get(&pair[1]).copied().unwrap_or(Vec3::ZERO);
                    if n0.length_squared() > 0.5 && n1.length_squared() > 0.5 && n0.dot(n1) < -0.48 {
                        if let Some(&[a, b, c]) = mesh.indices.get(pair[0]) {
                            folded_v.insert(a as usize);
                            folded_v.insert(b as usize);
                            folded_v.insert(c as usize);
                        }
                        if let Some(&[a, b, c]) = mesh.indices.get(pair[1]) {
                            folded_v.insert(a as usize);
                            folded_v.insert(b as usize);
                            folded_v.insert(c as usize);
                        }
                    }
                }
            }

            let str_gate = (strength_mm / 0.030).clamp(0.10, 1.0);
            let mut updates: Vec<(usize, Vec3)> = Vec::new();
            for (k, &vi) in brush_indices.iter().enumerate() {
                if !is_movable(vi) || cache.adjacency[vi].is_empty() {
                    continue;
                }
                let p_cur = mesh.positions[vi];
                let d_seam_cur = if has_margin_seam {
                    cache
                        .margin_seam_grid
                        .as_ref()
                        .unwrap()
                        .nearest_within(p_cur, 1.65)
                        .map(|(d, _)| d)
                        .unwrap_or(1.65)
                } else {
                    1.65
                };
                let near_seam_collar = has_margin_seam && d_seam_cur < 0.28;
                let local_out = int_col
                    .map(|ic| (p_cur - ic.project_point(p_cur)).normalize_or_zero())
                    .filter(|v| v.length_squared() > 0.25)
                    .unwrap_or(patch_out_n);

                let mut is_defective = folded_v.contains(&vi);
                if !is_defective && !near_seam_collar {
                    for &fi in &cache.vertex_faces[vi] {
                        if degen_face.contains(&fi) {
                            is_defective = true;
                            break;
                        }
                        if let Some(&fnrm) = fnrm_map.get(&fi) {
                            if fnrm.length_squared() > 0.5 && fnrm.dot(local_out) < -0.28 {
                                is_defective = true;
                                break;
                            }
                        }
                    }
                }
                if !is_defective {
                    continue;
                }

                let Some((avg_w, _)) = weighted_1ring_avg(
                    &mesh.positions,
                    &cache.adjacency[vi],
                    p_cur,
                    has_ext_mask.then_some(&mesh.is_external[..]),
                    false,
                    0.85,
                ) else {
                    continue;
                };
                let w_unfold = (0.58 * wendland_c2(brush_dists[k] / rad) * str_gate).clamp(0.04, 0.58);
                let mut cand = p_cur.lerp(avg_w, w_unfold);
                if min_thickness_mm > 0.0 {
                    let (apply_floor, floor_v) = if has_margin_seam {
                        let d_seam = cache
                            .margin_seam_grid
                            .as_ref()
                            .unwrap()
                            .nearest_within(cand, 1.65)
                            .map(|(d, _)| d)
                            .unwrap_or(1.65);
                        let taper = smoothstep(0.015, 0.25, d_seam);
                        let fv = (min_thickness_mm * taper)
                            .min(d_seam * 0.90)
                            .min(init_floor[k]);
                        (d_seam >= 0.50, fv)
                    } else {
                        (true, init_floor[k])
                    };
                    if apply_floor {
                        if let Some(icol) = &cache.interior_intaglio_collider {
                            let (slid, _, _) =
                                slide_point_on_collider_floor(cand, p_cur, local_out, floor_v, icol);
                            cand = slid;
                        } else if let Some(fcol) = &cache.intaglio_collider {
                            let (slid, _, _) =
                                slide_point_on_collider_floor(cand, p_cur, local_out, floor_v, fcol);
                            cand = slid;
                        }
                    }
                }
                updates.push((vi, cand));
            }
            if updates.is_empty() {
                break;
            }
            for (vi, p_new) in updates {
                mesh.positions[vi] = p_new;
            }
        }
        patch_out_n
    }

    /// Precalcula una sola vez al iniciar un trazo la adyacencia y rejillas espaciales de intaglio/margen.
    pub fn prepare_sculpt_cache(mesh: &TriMeshData) -> SculptStrokeCache {
        let n = mesh.positions.len();
        let adjacency = mesh.build_adjacency();
        let has_ext_mask = mesh.is_external.len() == n;
        let intaglio = collect_intaglio_pts(mesh);
        let has_intaglio = !intaglio.is_empty();

        let mut margin_seam_pts: Vec<Vec3> = Vec::new();
        let mut interior_intaglio_pts: Vec<Vec3> = Vec::new();
        let mut open_boundary = vec![false; n];
        if has_intaglio && has_ext_mask {
            for i in 0..n {
                if !mesh.is_external[i] {
                    if adjacency[i].iter().any(|&nb| mesh.is_external[nb]) {
                        margin_seam_pts.push(mesh.positions[i]);
                    } else {
                        interior_intaglio_pts.push(mesh.positions[i]);
                    }
                }
            }
        } else {
            use std::collections::HashMap;
            let mut edge_cnt: HashMap<(u32, u32), u32> = HashMap::with_capacity(mesh.indices.len() * 2);
            for &[a, b, c] in &mesh.indices {
                for (u, v) in [(a, b), (b, c), (c, a)] {
                    let key = if u < v { (u, v) } else { (v, u) };
                    *edge_cnt.entry(key).or_insert(0) += 1;
                }
            }
            for ((u, v), cnt) in edge_cnt {
                if cnt == 1 {
                    if (u as usize) < n { open_boundary[u as usize] = true; }
                    if (v as usize) < n { open_boundary[v as usize] = true; }
                }
            }
        }

        let intaglio_grid = if has_intaglio {
            Some(PointSpatialGrid::from_points(&intaglio, 0.65))
        } else {
            None
        };
        let interior_intaglio_grid = if !interior_intaglio_pts.is_empty() {
            Some(PointSpatialGrid::from_points(&interior_intaglio_pts, 0.65))
        } else {
            None
        };
        let (intaglio_collider, interior_intaglio_collider) = if has_intaglio && has_ext_mask {
            build_intaglio_colliders(mesh, &adjacency)
        } else {
            (None, None)
        };
        let margin_seam_grid = if !margin_seam_pts.is_empty() {
            Some(PointSpatialGrid::from_points(&margin_seam_pts, 0.65))
        } else {
            None
        };

        let mut vertex_faces = vec![Vec::new(); n];
        for (fi, &[a, b, c]) in mesh.indices.iter().enumerate() {
            let (ia, ib, ic) = (a as usize, b as usize, c as usize);
            if ia < n { vertex_faces[ia].push(fi); }
            if ib < n { vertex_faces[ib].push(fi); }
            if ic < n { vertex_faces[ic].push(fi); }
        }

        SculptStrokeCache {
            adjacency,
            vertex_faces,
            intaglio_grid,
            interior_intaglio_grid,
            intaglio_collider,
            interior_intaglio_collider,
            margin_seam_grid,
            open_boundary,
            has_intaglio,
        }
    }

    /// Aplica un trazo de pincel 3D usando la caché espacial precalculada de `prepare_sculpt_cache`.
    pub fn apply_brush_stroke_cached(
        mesh: &mut TriMeshData,
        center_3d: Vec3,
        mode: SculptMode,
        radius_mm: f32,
        strength_mm: f32,
        min_thickness_mm: f32,
        cache: &SculptStrokeCache,
    ) {
        if mesh.is_empty() || strength_mm <= 1e-4 {
            return;
        }
        let n = mesh.positions.len();
        let rad = radius_mm.max(0.20);
        let rad2 = rad * rad;
        let has_ext_mask = mesh.is_external.len() == n;
        let has_intaglio = cache.has_intaglio && cache.intaglio_grid.is_some();

        let mut brush_indices = Vec::new();
        let mut brush_dists = Vec::new();
        let mut fill_cavity_axis = Vec3::Z;
        if mode == SculptMode::FillCavity {
            // 1. Estimar el eje normal exterior de la meseta/pared alrededor de la cavidad
            //    usando una esfera amplia para alcanzar tanto el fondo del conducto como el borde sano.
            let probe_r = (rad * 2.4).max(rad + 3.6);
            let probe_r2 = probe_r * probe_r;
            let mut n_acc = Vec3::ZERO;
            for i in 0..n {
                if has_ext_mask && !mesh.is_external[i] {
                    continue;
                }
                if mesh.positions[i].distance_squared(center_3d) <= probe_r2 {
                    if let Some(&vn) = mesh.normals.get(i) {
                        n_acc += vn;
                    }
                }
            }
            fill_cavity_axis = if n_acc.length_squared() > 1e-6 {
                n_acc.normalize()
            } else {
                Vec3::Z
            };
            let (u_ax, v_ax, w_ax) = build_orthonormal_basis(fill_cavity_axis);
            let max_axial = (rad * 2.8).max(4.5);
            // 2. Vecindad cilíndrica alineada con `w_ax` para capturar simultáneamente la meseta
            //    perimetral sana y todos los vértices hundidos hasta el fondo del agujero.
            for i in 0..n {
                if has_ext_mask && !mesh.is_external[i] {
                    continue;
                }
                let rel = mesh.positions[i] - center_3d;
                let h = rel.dot(w_ax);
                if h.abs() > max_axial {
                    continue;
                }
                let ru = rel.dot(u_ax);
                let rv = rel.dot(v_ax);
                let r_perp2 = ru * ru + rv * rv;
                if r_perp2 < rad2 {
                    brush_indices.push(i);
                    brush_dists.push(r_perp2.sqrt());
                }
            }
        } else {
            for i in 0..n {
                if has_ext_mask && !mesh.is_external[i] {
                    continue;
                }
                let d2 = mesh.positions[i].distance_squared(center_3d);
                if d2 < rad2 {
                    brush_indices.push(i);
                    brush_dists.push(d2.sqrt());
                }
            }
        }
        if brush_indices.is_empty() {
            return;
        }

        let adj = &cache.adjacency;
        let open_boundary = &cache.open_boundary;

        let patch_out_n = if matches!(mode, SculptMode::Add | SculptMode::Remove | SculptMode::Smooth) {
            Self::repair_local_mesh_defects_under_brush(
                mesh,
                &brush_indices,
                &brush_dists,
                rad,
                strength_mm,
                min_thickness_mm,
                cache,
            )
        } else {
            Vec3::Z
        };

        // Distancias al intaglio y al borde marginal + kernel con concentración central y difuminado C2
        let m_count = brush_indices.len();
        let mut d_intaglio = vec![2.5_f32; m_count];
        let mut q_intaglio: Vec<Option<Vec3>> = vec![None; m_count];
        let mut d_margin_seam = vec![5.0_f32; m_count];
        let mut q_margin_seam: Vec<Option<Vec3>> = vec![None; m_count];
        let mut near_open_rim = vec![false; m_count];
        let mut falloff = vec![0.0_f32; m_count];
        let has_margin_seam = cache.margin_seam_grid.is_some();
        let int_probe_r = (min_thickness_mm * 1.35 + strength_mm).max(2.0);

        let smooth_int_grid = cache
            .interior_intaglio_grid
            .as_ref()
            .or(cache.intaglio_grid.as_ref());

        for (k, &vi) in brush_indices.iter().enumerate() {
            let p = mesh.positions[vi];
            if let Some(mg) = &cache.margin_seam_grid {
                if let Some((dm, qm)) = mg.nearest_within(p, 1.65) {
                    d_margin_seam[k] = dm;
                    q_margin_seam[k] = Some(qm);
                }
            }
            if !has_intaglio {
                near_open_rim[k] = open_boundary[vi] || adj[vi].iter().any(|&nb| open_boundary[nb]);
            }
            let guard = if mode == SculptMode::Smooth && has_intaglio {
                if let Some(icol) = &cache.interior_intaglio_collider {
                    let q_surf = icol.project_point(p);
                    d_intaglio[k] = p.distance(q_surf);
                    q_intaglio[k] = Some(q_surf);
                } else if let Some(ig) = smooth_int_grid {
                    d_intaglio[k] = ig
                        .nearest_within(p, int_probe_r)
                        .map(|(d, _)| d)
                        .unwrap_or(int_probe_r);
                }
                // Locked margin/intaglio vertices (`!is_external`) are already immobile Dirichlet
                // anchors; keep full Smooth falloff on external vertices right up to the margin
                // so gingival connector/margin spikes flatten completely without dead zones.
                1.0
            } else if mode == SculptMode::Add && has_intaglio {
                // `Agregar` arranca suavemente desde el primer anillo externo sin meseta muerta.
                if let Some(icol) = &cache.intaglio_collider {
                    let q_surf = icol.project_point(p);
                    d_intaglio[k] = p.distance(q_surf);
                    q_intaglio[k] = Some(q_surf);
                } else if let Some(ig) = smooth_int_grid {
                    if let Some((di, qi)) = ig.nearest_within(p, int_probe_r) {
                        d_intaglio[k] = di;
                        q_intaglio[k] = Some(qi);
                    } else {
                        d_intaglio[k] = int_probe_r;
                    }
                }
                if has_margin_seam {
                    // Franja de protección fija y mínima junto al margen, independiente del pincel.
                    smoothstep(0.015, ADD_MARGIN_GUARD_MM, d_margin_seam[k])
                } else {
                    1.0
                }
            } else if let Some(icol) = &cache.intaglio_collider {
                let q_surf = icol.project_point(p);
                let di = p.distance(q_surf);
                d_intaglio[k] = di;
                q_intaglio[k] = Some(q_surf);
                smoothstep(0.08, 0.38, di)
            } else if let Some(ig) = &cache.intaglio_grid {
                let di = ig
                    .nearest_within(p, int_probe_r)
                    .map(|(d, _)| d)
                    .unwrap_or(int_probe_r);
                d_intaglio[k] = di;
                smoothstep(0.10, 0.42, di)
            } else if open_boundary[vi] {
                0.0
            } else if near_open_rim[k] {
                0.35
            } else {
                1.0
            };
            let q_norm = brush_dists[k] / rad;
            let base_k = if mode == SculptMode::Smooth {
                wendland_c2(q_norm) * (0.55 + 0.45 * (-1.8 * q_norm * q_norm).exp())
            } else {
                sculpt_feathered_kernel(q_norm)
            };
            falloff[k] = base_k * guard;
        }

        // Suavizar normales en 1-anillo y alinear cualquier normal desviada con la salida exterior real
        let mut smooth_normals = vec![Vec3::Z; m_count];
        for (k, &vi) in brush_indices.iter().enumerate() {
            let mut acc = mesh.normals[vi];
            for &nb in &adj[vi] {
                acc += mesh.normals[nb];
            }
            let mut n_sm = acc.normalize_or_zero();
            if n_sm.length_squared() < 1e-6 {
                n_sm = patch_out_n;
            }
            let local_out = q_intaglio[k]
                .map(|q_in| (mesh.positions[vi] - q_in).normalize_or_zero())
                .filter(|v| v.length_squared() > 0.25)
                .unwrap_or(patch_out_n);
            if local_out.length_squared() > 0.25 && n_sm.dot(local_out) < 0.18 {
                n_sm = (n_sm + local_out * (0.35 - n_sm.dot(local_out))).normalize_or(local_out);
            }
            smooth_normals[k] = n_sm;
        }

        let patch = fit_quadratic_brush_patch(
            &mesh.positions,
            &brush_indices,
            &brush_dists,
            &smooth_normals,
            center_3d,
            rad,
        );

        match mode {
            SculptMode::Add | SculptMode::Remove => {
                let avg_n = patch.n_patch;
                let plane_center = patch.center;

                let safe_floor = min_thickness_mm * 0.94;
                let mut post_extrude_d = d_intaglio.clone();
                let mut post_extrude_int_d: Vec<f32> =
                    if let Some(iicol) = &cache.interior_intaglio_collider {
                        brush_indices
                            .iter()
                            .map(|&vi| {
                                let p = mesh.positions[vi];
                                p.distance(iicol.project_point(p))
                            })
                            .collect()
                    } else {
                        d_intaglio.clone()
                    };

                for (k, &vi) in brush_indices.iter().enumerate() {
                    let mut dir = (avg_n * 0.82 + smooth_normals[k] * 0.18).normalize_or_zero();
                    if dir.length_squared() < 1e-6 {
                        dir = smooth_normals[k];
                    }
                    let rel_h = (mesh.positions[vi] - plane_center).dot(avg_n);
                    let fit_h = patch.eval_height(mesh.positions[vi]).unwrap_or(0.0);
                    let delta_h = rel_h - fit_h;
                    let denom_h = (rad * 0.35).max(0.15);

                    if mode == SculptMode::Add {
                        let out_true = q_intaglio[k]
                            .map(|q_in| (mesh.positions[vi] - q_in).normalize_or_zero())
                            .unwrap_or(Vec3::ZERO);

                        let w_kernel = wendland_c2(brush_dists[k] / rad);
                        let (deficit, deficit_extra) = if has_intaglio && min_thickness_mm > 0.0 {
                            let cover_taper = if has_margin_seam {
                                smoothstep(0.005, 0.18, d_margin_seam[k])
                            } else {
                                1.0
                            };
                            let target_cover = min_thickness_mm * cover_taper + 0.015 * cover_taper;
                            let def = (target_cover - d_intaglio[k]).max(0.0);
                            let def_guard = if has_margin_seam {
                                smoothstep(0.005, 0.075, d_margin_seam[k])
                            } else {
                                1.0
                            };
                            let extra = (def * 0.65).min(strength_mm * 0.95) * w_kernel * def_guard;
                            (def, extra)
                        } else {
                            (0.0, 0.0)
                        };

                        // Garantizar que `Agregar` siempre avance hacia afuera respecto al intaglio
                        // sin bloquearse ni revertirse jamás.
                        if out_true.length_squared() > 0.25 {
                            if deficit > 0.004 && min_thickness_mm > 0.0 {
                                let w_def = (deficit / (min_thickness_mm * 0.35).max(0.08)).clamp(0.0, 0.85);
                                dir = (dir * (1.0 - w_def) + out_true * w_def).normalize_or_zero();
                            }
                            let cur_dot = dir.dot(out_true);
                            if cur_dot < 0.35 {
                                dir = (dir + out_true * (0.35 - cur_dot)).normalize_or_zero();
                            }
                        }
                        if dir.length_squared() < 1e-6 {
                            dir = smooth_normals[k];
                        }

                        let boost = (1.0 - 0.32 * (delta_h / denom_h)).clamp(0.68, 1.38);
                       // Junto al margen se prioriza el relleno del grosor mínimo para evitar un escalón.
                        let stroke = strength_mm * falloff[k] * boost;
                        let sum_w = if has_margin_seam {
                            smoothstep(0.10, 0.70, d_margin_seam[k])
                        } else {
                            1.0
                        };
                        let disp = stroke.max(deficit_extra) * (1.0 - sum_w)
                            + (stroke + deficit_extra) * sum_w;
                        let mut disp_vec = dir * disp;

                        // Recortar únicamente la componente descendente hacia el margen
                        // conservando íntegra la componente radial hacia afuera (sin desviar hacia +Z).
                        if has_margin_seam && d_margin_seam[k] < 0.85 && out_true.length_squared() > 0.25 {
                            let q_up_ref = cache
                                .interior_intaglio_collider
                                .as_ref()
                                .map(|iicol| iicol.project_point(mesh.positions[vi]));
                            if let (Some(q_m), Some(q_int_in)) = (q_margin_seam[k], q_up_ref) {
                                let v_up_raw = q_int_in - q_m;
                                if v_up_raw.length_squared() > 0.0064 {
                                    let v_up_ortho = v_up_raw - out_true * v_up_raw.dot(out_true);
                                    let die_up = v_up_ortho.normalize_or_zero();
                                    if die_up.length_squared() > 0.25 {
                                        let down = disp_vec.dot(die_up);
                                        if down < 0.0 {
                                            disp_vec -= die_up * down;
                                        }
                                    }
                                }
                            }
                        }

                        mesh.positions[vi] += disp_vec;
                        if let Some(icol) = &cache.intaglio_collider {
                            post_extrude_d[k] = post_extrude_d[k].max(
                                mesh.positions[vi].distance(icol.project_point(mesh.positions[vi])),
                            );
                        }
                        if let Some(iicol) = &cache.interior_intaglio_collider {
                            post_extrude_int_d[k] = post_extrude_int_d[k].max(
                                mesh.positions[vi].distance(iicol.project_point(mesh.positions[vi])),
                            );
                        }
                    } else {
                        let boost = (1.0 + 0.36 * (delta_h / denom_h)).clamp(0.62, 1.42);
                        let disp = strength_mm * falloff[k] * boost;
                        let cand = mesh.positions[vi] - dir * disp;
                        let collar_taper = if has_margin_seam {
                            smoothstep(0.015, 0.25, d_margin_seam[k])
                        } else {
                            1.0
                        };
                        let local_floor = (safe_floor * collar_taper)
                            .min(d_intaglio[k])
                            .max(0.04_f32.min(d_intaglio[k]));
                        if let Some(icol) = &cache.intaglio_collider {
                            let new_d = cand.distance(icol.project_point(cand));
                            let factor = if new_d >= local_floor {
                                1.0
                            } else {
                                ((d_intaglio[k] - local_floor) / disp.max(1e-4)).clamp(0.0, 1.0)
                            };
                            mesh.positions[vi] -= dir * (disp * factor);
                        } else if let Some(ig) = &cache.intaglio_grid {
                            let new_d = ig
                                .nearest_within(cand, local_floor + 0.04)
                                .map(|(d, _)| d)
                                .unwrap_or(local_floor + 0.04);
                            let factor = if new_d >= local_floor {
                                1.0
                            } else {
                                ((d_intaglio[k] - local_floor) / disp.max(1e-4)).clamp(0.0, 1.0)
                            };
                            mesh.positions[vi] -= dir * (disp * factor);
                        } else {
                            mesh.positions[vi] = cand;
                        }
                    }
                }

                // Relajación post-trazo: en `Agregar` se aplica únicamente suavizado tangencial suave (<= 0.14)
                // sin encoger jamás la componente normal recién agregada.
                let relax_passes = if mode == SculptMode::Add { 2 } else { 3 };
                let mut next_pts = vec![Vec3::ZERO; m_count];
                for _ in 0..relax_passes {
                    for (k, &vi) in brush_indices.iter().enumerate() {
                        let p_cur = mesh.positions[vi];
                        let dirichlet_w = if mode == SculptMode::Add
                            && has_margin_seam
                            && d_margin_seam[k] < 0.85
                        {
                            0.35
                        } else {
                            1.0
                        };
                        let Some((avg_w, _)) = weighted_1ring_avg(
                            &mesh.positions,
                            &adj[vi],
                            p_cur,
                            has_ext_mask.then_some(&mesh.is_external[..]),
                            false,
                            dirichlet_w,
                        ) else {
                            next_pts[k] = p_cur;
                            continue;
                        };
                        let lap = avg_w - p_cur;
                        let n_loc = smooth_normals[k];
                        let tangent_lap = lap - n_loc * lap.dot(n_loc);
                        let rw = if mode == SculptMode::Add {
                            (0.14 * falloff[k]).clamp(0.0, 0.14)
                        } else {
                            (0.45 * falloff[k]).clamp(0.0, 0.45)
                        };
                        let mut cand = p_cur + tangent_lap * rw;
                        if mode == SculptMode::Add {
                            if let Some(iicol) = &cache.interior_intaglio_collider {
                                let (slid, _, _) = slide_point_on_collider_floor(
                                    cand,
                                    p_cur,
                                    n_loc,
                                    post_extrude_int_d[k] * 0.995,
                                    iicol,
                                );
                                cand = slid;
                            } else if let Some(icol) = &cache.intaglio_collider {
                                let (slid, _, _) = slide_point_on_collider_floor(
                                    cand,
                                    p_cur,
                                    n_loc,
                                    post_extrude_d[k] * 0.995,
                                    icol,
                                );
                                cand = slid;
                            }
                        }
                        next_pts[k] = cand;
                    }
                    for (k, &vi) in brush_indices.iter().enumerate() {
                        mesh.positions[vi] = next_pts[k];
                    }
                }

                // Guardia local de 2 casos en el parche de 2 saltos alrededor del pincel:
                // despliega pliegues exteriores y preserva el ángulo de apertura sobre el borde marginal.
                Self::unfold_local_creases(mesh, &brush_indices, min_thickness_mm, cache);
            }
            SculptMode::Smooth => {
                // Curva continua monótona de intensidad (sin saltos discretos): funciona de forma
                // independiente de la densidad de triángulos mediante ajuste paraboloide cuadrático
                // + vecindad geodésica de 2 anillos deslizando sobre el piso de grosor mínimo.
                let t_int = (strength_mm / (strength_mm + 0.035)).clamp(0.015, 0.94);
                let mu_base = -(0.18 * t_int);

                let init_d_intaglio = d_intaglio.clone();
                let init_full_d: Vec<f32> = if let Some(fcol) = &cache.intaglio_collider {
                    brush_indices
                        .iter()
                        .map(|&vi| {
                            let p = mesh.positions[vi];
                            p.distance(fcol.project_point(p))
                        })
                        .collect()
                } else {
                    init_d_intaglio.clone()
                };
                let brush_slot: std::collections::HashMap<usize, usize> = brush_indices
                    .iter()
                    .enumerate()
                    .map(|(k, &vi)| (vi, k))
                    .collect();

                let mut next_pts = vec![Vec3::ZERO; m_count];
                let mut ring1_avg = vec![Vec3::ZERO; m_count];
                let mut geo_avg = vec![Vec3::ZERO; m_count];
                let mut was_clamped = vec![false; m_count];
                let taubin_probe = (min_thickness_mm * 1.30).max(1.5);
                let mut cur_normals = smooth_normals.clone();
                // Dos micro-ciclos siempre; el segundo se atenúa de forma continua con la
                // intensidad (sin umbrales discretos que hagan saltar el resultado del deslizador).
                let n_cycles = 2usize;
                let cycle_weights = [1.0_f32, smoothstep(0.02, 0.08, strength_mm)];

                for cycle in 0..n_cycles {
                    let cycle_w = cycle_weights[cycle];
                    if cycle_w <= 1e-4 {
                        continue;
                    }
                    if cycle > 0 {
                        for (k, &vi) in brush_indices.iter().enumerate() {
                            let mut acc = Vec3::ZERO;
                            for &fi in &cache.vertex_faces[vi] {
                                if let Some(&[a, b, c]) = mesh.indices.get(fi) {
                                    let pa = mesh.positions[a as usize];
                                    let pb = mesh.positions[b as usize];
                                    let pc = mesh.positions[c as usize];
                                    acc += (pb - pa).cross(pc - pa);
                                }
                            }
                            let nrm = acc.normalize_or_zero();
                            if nrm.length_squared() > 1e-6 {
                                cur_normals[k] = nrm;
                            }
                        }
                    }

                    let cycle_patch = if cycle == 0 {
                        &patch
                    } else {
                        // Recalcular ajuste sobre el parche parcialmente alisado para pasada 2
                        &fit_quadratic_brush_patch(
                            &mesh.positions,
                            &brush_indices,
                            &brush_dists,
                            &cur_normals,
                            center_3d,
                            rad,
                        )
                    };

                    // Promedio 1-anillo y geodésico 2-anillos dentro del parche de la brocha
                    for (k, &vi) in brush_indices.iter().enumerate() {
                        if adj[vi].is_empty() {
                            ring1_avg[k] = mesh.positions[vi];
                            continue;
                        }
                        let mut acc = Vec3::ZERO;
                        for &nb in &adj[vi] {
                            acc += mesh.positions[nb];
                        }
                        ring1_avg[k] = acc / adj[vi].len() as f32;
                    }
                    for (k, &vi) in brush_indices.iter().enumerate() {
                        if adj[vi].is_empty() {
                            geo_avg[k] = ring1_avg[k];
                            continue;
                        }
                        let mut acc = Vec3::ZERO;
                        for &nb in &adj[vi] {
                            if let Some(&slot) = brush_slot.get(&nb) {
                                acc += ring1_avg[slot];
                            } else {
                                acc += mesh.positions[nb];
                            }
                        }
                        geo_avg[k] = acc / adj[vi].len() as f32;
                    }

                    // --- Pasada A: Alisado paraboloide + geodésico con deslizamiento continuo ---
                    for (k, &vi) in brush_indices.iter().enumerate() {
                        was_clamped[k] = false;
                        let p_cur = mesh.positions[vi];
                        if adj[vi].is_empty() || falloff[k] <= 1e-5 {
                            next_pts[k] = p_cur;
                            continue;
                        }
                        let avg_1ring = ring1_avg[k];
                        let lap = avg_1ring - p_cur;
                        let n_surf = cur_normals[k];
                        let n_decomp = if has_intaglio && min_thickness_mm > 0.0 {
                            let floor_ref_q = cache
                                .interior_intaglio_collider
                                .as_ref()
                                .map(|ic| ic.project_point(p_cur))
                                .or_else(|| {
                                    cache
                                        .intaglio_collider
                                        .as_ref()
                                        .map(|fc| fc.project_point(p_cur))
                                });
                            if let Some(qf) = floor_ref_q {
                                let nf = (p_cur - qf).normalize_or_zero();
                                if nf.length_squared() > 0.25 && nf.dot(n_surf) > -0.2 {
                                    let wf = 1.0
                                        - smoothstep(
                                            min_thickness_mm * 0.90,
                                            min_thickness_mm * 1.50,
                                            d_intaglio[k],
                                        );
                                    (n_surf * (1.0 - wf) + nf * wf).normalize_or(n_surf)
                                } else {
                                    n_surf
                                }
                            } else {
                                n_surf
                            }
                        } else {
                            n_surf
                        };

                        let dev = lap.length();
                        let spike_boost = if adj[vi].len() >= 3 && dev > 0.038 {
                            was_clamped[k] = true;
                            smoothstep(0.038, 0.14, dev)
                        } else {
                            0.0
                        };

                        let margin_quad_w = if has_margin_seam {
                            smoothstep(0.42, 0.82, d_margin_seam[k])
                        } else if near_open_rim[k] {
                            0.0
                        } else {
                            1.0
                        };
                        let w_quad = if m_count >= 12 && !near_open_rim[k] {
                            smoothstep(0.25, 0.65, n_surf.dot(cycle_patch.n_patch)) * margin_quad_w
                        } else {
                            0.0
                        };
                        let p_geo = avg_1ring.lerp(geo_avg[k], 0.55 * margin_quad_w);
                        let p_target = if w_quad > 1e-3 {
                            if let Some(pq) = cycle_patch.eval_point(p_cur) {
                                p_geo.lerp(pq, w_quad)
                            } else {
                                p_geo
                            }
                        } else {
                            p_geo
                        };
                        let p_target = p_target.lerp(avg_1ring, 0.45 * spike_boost);

                        let delta_target = p_target - p_cur;
                        let target_n = n_decomp * delta_target.dot(n_decomp);
                        let lap_t = lap - n_decomp * lap.dot(n_decomp);

                        let eff_gain_t = (0.78 * t_int * falloff[k] * cycle_w).clamp(0.0, 0.82);
                        let base_n = 0.85 * t_int;
                        let eff_n = base_n + (0.92 * t_int - base_n) * spike_boost;
                        let eff_gain_n = (eff_n * falloff[k] * cycle_w).clamp(0.0, 0.90);
                        let mut cand = p_cur + lap_t * eff_gain_t + target_n * eff_gain_n;

                        let d_seam_cand = if let Some(mg) = &cache.margin_seam_grid {
                            mg.nearest_within(cand, 1.65)
                                .map(|(d, _)| d)
                                .unwrap_or(1.65)
                        } else {
                            d_margin_seam[k]
                        };
                        d_margin_seam[k] = d_seam_cand;
                        let collar_taper = if has_margin_seam {
                            smoothstep(0.015, 0.25, d_seam_cand)
                        } else {
                            1.0
                        };
                        let bevel_cone_cap = if has_margin_seam {
                            d_seam_cand * 0.90
                        } else {
                            f32::INFINITY
                        };
                        let mut req_floor = (min_thickness_mm * collar_taper)
                            .min(bevel_cone_cap)
                            .min(init_d_intaglio[k]);
                        if spike_boost > 0.15 && has_margin_seam && d_seam_cand < min_thickness_mm * 0.95 {
                            if let Some(icol) = &cache.interior_intaglio_collider {
                                let avg_d = avg_1ring.distance(icol.project_point(avg_1ring));
                                req_floor = req_floor.min(avg_d + 0.015);
                            }
                        }

                        if let Some(icol) = &cache.interior_intaglio_collider {
                            let (slid_in, mut cur_d, clamped_in) = slide_point_on_collider_floor(
                                cand,
                                p_cur,
                                n_decomp,
                                req_floor,
                                icol,
                            );
                            cand = slid_in;
                            if clamped_in {
                                was_clamped[k] = true;
                            }
                            if let Some(fcol) = &cache.intaglio_collider {
                                let mut safe_full = (min_thickness_mm * 0.92 * collar_taper)
                                    .min(bevel_cone_cap * 0.92)
                                    .min(init_full_d[k])
                                    .max(0.020_f32.min(init_full_d[k]));
                                if spike_boost > 0.15 && has_margin_seam && d_seam_cand < min_thickness_mm * 0.95 {
                                    let avg_fd = avg_1ring.distance(fcol.project_point(avg_1ring));
                                    safe_full = safe_full.min(avg_fd + 0.012);
                                }
                                let (slid_full, _, clamped_full) = slide_point_on_collider_floor(
                                    cand,
                                    p_cur,
                                    n_decomp,
                                    safe_full,
                                    fcol,
                                );
                                cand = slid_full;
                                if clamped_full {
                                    was_clamped[k] = true;
                                    cur_d = cand.distance(icol.project_point(cand));
                                }
                            }
                            d_intaglio[k] = cur_d;
                        } else if let Some(fcol) = &cache.intaglio_collider {
                            let safe_full = (min_thickness_mm * collar_taper)
                                .min(bevel_cone_cap)
                                .min(init_full_d[k])
                                .max(0.020_f32.min(init_full_d[k]));
                            let (slid_full, cur_d, clamped_full) = slide_point_on_collider_floor(
                                cand,
                                p_cur,
                                n_decomp,
                                safe_full,
                                fcol,
                            );
                            cand = slid_full;
                            if clamped_full {
                                was_clamped[k] = true;
                            }
                            d_intaglio[k] = cur_d;
                        } else if let Some(ig) = smooth_int_grid {
                            let mut cur_d = ig
                                .nearest_within(cand, taubin_probe)
                                .map(|x| x.0)
                                .unwrap_or(taubin_probe);
                            if cur_d < req_floor && req_floor > 1e-4 {
                                if let Some((d_chk, q_in)) = ig.nearest_within(cand, req_floor + 0.05) {
                                    if d_chk < req_floor {
                                        let delta = cand - q_in;
                                        let out_dir = if d_chk > 1e-5 && delta.dot(n_decomp) > 0.0 {
                                            delta / d_chk
                                        } else {
                                            (p_cur - q_in).normalize_or(n_decomp)
                                        };
                                        let tang = delta - out_dir * delta.dot(out_dir);
                                        cand = q_in + tang + out_dir * req_floor;
                                        cur_d = req_floor;
                                        was_clamped[k] = true;
                                    }
                                }
                            }
                            d_intaglio[k] = cur_d;
                        }
                        next_pts[k] = cand;
                    }
                    for (k, &vi) in brush_indices.iter().enumerate() {
                        mesh.positions[vi] = next_pts[k];
                    }

                    // --- Pasada B: Compensación Taubin suave preservadora de volumen ---
                    for (k, &vi) in brush_indices.iter().enumerate() {
                        if adj[vi].is_empty()
                            || falloff[k] <= 1e-5
                            || was_clamped[k]
                            || near_open_rim[k]
                            || open_boundary[vi]
                        {
                            next_pts[k] = mesh.positions[vi];
                            continue;
                        }
                        let w_taubin = if has_intaglio && has_margin_seam {
                            smoothstep(0.015, 0.25, d_margin_seam[k])
                                * smoothstep(min_thickness_mm * 0.95, min_thickness_mm * 1.25, d_intaglio[k])
                        } else if has_intaglio {
                            smoothstep(min_thickness_mm * 0.95, min_thickness_mm * 1.25, d_intaglio[k])
                        } else {
                            1.0
                        };
                        if w_taubin <= 1e-4 {
                            next_pts[k] = mesh.positions[vi];
                            continue;
                        }
                        let mut avg_ext = Vec3::ZERO;
                        let mut cnt_ext = 0usize;
                        for &nb in &adj[vi] {
                            if !has_ext_mask || mesh.is_external[nb] {
                                avg_ext += mesh.positions[nb];
                                cnt_ext += 1;
                            }
                        }
                        if cnt_ext < 3 {
                            next_pts[k] = mesh.positions[vi];
                            continue;
                        }
                        avg_ext /= cnt_ext as f32;
                        let gain = (mu_base * falloff[k] * w_taubin * cycle_w).clamp(-0.20, 0.0);
                        let cand = mesh.positions[vi] + (avg_ext - mesh.positions[vi]) * gain;
                        if let Some(icol) = &cache.interior_intaglio_collider {
                            d_intaglio[k] = cand.distance(icol.project_point(cand));
                        } else if let Some(ig) = smooth_int_grid {
                            d_intaglio[k] = ig
                                .nearest_within(cand, taubin_probe)
                                .map(|x| x.0)
                                .unwrap_or(taubin_probe);
                        }
                        next_pts[k] = cand;
                    }
                    for (k, &vi) in brush_indices.iter().enumerate() {
                        mesh.positions[vi] = next_pts[k];
                    }
                }

                // 1 micro-pasada final de pulido tangencial suave deslizando sobre el piso mínimo:
                for (k, &vi) in brush_indices.iter().enumerate() {
                    let p_cur = mesh.positions[vi];
                    if adj[vi].is_empty() || falloff[k] <= 1e-5 {
                        next_pts[k] = p_cur;
                        continue;
                    }
                    let Some((avg_w, _)) = weighted_1ring_avg(
                        &mesh.positions,
                        &adj[vi],
                        p_cur,
                        has_ext_mask.then_some(&mesh.is_external[..]),
                        false,
                        1.0,
                    ) else {
                        next_pts[k] = p_cur;
                        continue;
                    };
                    let lap = avg_w - p_cur;
                    let n_cur = cache
                        .interior_intaglio_collider
                        .as_ref()
                        .map(|ic| (p_cur - ic.project_point(p_cur)).normalize_or_zero())
                        .filter(|nf| nf.length_squared() > 0.25 && nf.dot(cur_normals[k]) > -0.2)
                        .unwrap_or(cur_normals[k]);
                    let tangent_lap = lap - n_cur * lap.dot(n_cur);
                    let mut cand = p_cur
                        + tangent_lap * (0.35 * falloff[k] * t_int).clamp(0.0, 0.35);
                    let d_seam_cand = if let Some(mg) = &cache.margin_seam_grid {
                        mg.nearest_within(cand, 1.65)
                            .map(|(d, _)| d)
                            .unwrap_or(1.65)
                    } else {
                        d_margin_seam[k]
                    };
                    let collar_taper = if has_margin_seam {
                        smoothstep(0.015, 0.25, d_seam_cand)
                    } else {
                        1.0
                    };
                    let bevel_cone_cap = if has_margin_seam {
                        d_seam_cand * 0.90
                    } else {
                        f32::INFINITY
                    };
                    if let Some(icol) = &cache.interior_intaglio_collider {
                        let req_floor = (min_thickness_mm * collar_taper)
                            .min(bevel_cone_cap)
                            .min(init_d_intaglio[k]);
                        let (slid_in, _, _) =
                            slide_point_on_collider_floor(cand, p_cur, n_cur, req_floor, icol);
                        cand = slid_in;
                    }
                    if let Some(fcol) = &cache.intaglio_collider {
                        let safe_full = (min_thickness_mm * 0.92 * collar_taper)
                            .min(bevel_cone_cap * 0.92)
                            .min(init_full_d[k])
                            .max(0.020_f32.min(init_full_d[k]));
                        let (slid_full, _, _) =
                            slide_point_on_collider_floor(cand, p_cur, n_cur, safe_full, fcol);
                        cand = slid_full;
                    }
                    next_pts[k] = cand;
                }
                for (k, &vi) in brush_indices.iter().enumerate() {
                    mesh.positions[vi] = next_pts[k];
                }
                Self::unfold_local_creases(mesh, &brush_indices, min_thickness_mm, cache);
            }
            SculptMode::FillCavity => {
                // Puente de cera virtual sobre el anillo perimetral sano (`0.62 * rad .. rad`):
                // ajusta un plano tangente a la meseta circundante y eleva ÚNICAMENTE los vértices
                // hundidos por debajo de dicho plano (`depth > 0.003 mm`), dejando 100% intacta la
                // meseta sana y relajando tangencialmente la tapa para cero conflictos de malla.
                let (u_ax, v_ax, w_ax) = build_orthonormal_basis(fill_cavity_axis);
                let mut rim_samples: Vec<(f32, f32, f32)> = Vec::new();
                for (k, &vi) in brush_indices.iter().enumerate() {
                    if open_boundary[vi] {
                        continue;
                    }
                    if brush_dists[k] >= rad * 0.62 {
                        let rel = mesh.positions[vi] - center_3d;
                        rim_samples.push((rel.dot(u_ax), rel.dot(v_ax), rel.dot(w_ax)));
                    }
                }
                if rim_samples.len() < 4 {
                    for &vi in &brush_indices {
                        if !open_boundary[vi] {
                            let rel = mesh.positions[vi] - center_3d;
                            rim_samples.push((rel.dot(u_ax), rel.dot(v_ax), rel.dot(w_ax)));
                        }
                    }
                }

                if !rim_samples.is_empty() {
                    // Conservar la envolvente superior del borde (>= percentil 45) para que una
                    // ranura lateral o borde de cavidad no incline el plano puente hacia el fondo.
                    let mut hs: Vec<f32> = rim_samples.iter().map(|s| s.2).collect();
                    hs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                    let h_cut = hs[(hs.len() * 45 / 100).min(hs.len() - 1)];
                    let upper_rim: Vec<(f32, f32, f32)> = rim_samples
                        .into_iter()
                        .filter(|s| s.2 >= h_cut - 1e-4)
                        .collect();

                    let cnt = upper_rim.len().max(1) as f32;
                    let mean_u = upper_rim.iter().map(|s| s.0).sum::<f32>() / cnt;
                    let mean_v = upper_rim.iter().map(|s| s.1).sum::<f32>() / cnt;
                    let mean_h = upper_rim.iter().map(|s| s.2).sum::<f32>() / cnt;

                    let reg = 0.20 * rad2;
                    let mut suu = reg;
                    let mut svv = reg;
                    let mut suv = 0.0_f32;
                    let mut suh = 0.0_f32;
                    let mut svh = 0.0_f32;
                    for &(ru, rv, rh) in &upper_rim {
                        let du = ru - mean_u;
                        let dv = rv - mean_v;
                        let dh = rh - mean_h;
                        suu += du * du;
                        svv += dv * dv;
                        suv += du * dv;
                        suh += du * dh;
                        svh += dv * dh;
                    }
                    let det = suu * svv - suv * suv;
                    let (gx, gy) = if det.abs() > 1e-6 && upper_rim.len() >= 6 {
                        let raw_gx = (svv * suh - suv * svh) / det;
                        let raw_gy = (suu * svh - suv * suh) / det;
                        (raw_gx.clamp(-0.85, 0.85), raw_gy.clamp(-0.85, 0.85))
                    } else {
                        (0.0, 0.0)
                    };
                    let h0 = mean_h - gx * mean_u - gy * mean_v;

                    let fill_gain = (strength_mm * 4.5).clamp(0.25, 1.0);
                    let mut lifted_mask = vec![false; m_count];
                    let mut plane_ceil = vec![0.0_f32; m_count];

                    for (k, &vi) in brush_indices.iter().enumerate() {
                        if open_boundary[vi] {
                            continue;
                        }
                        let rel = mesh.positions[vi] - center_3d;
                        let ru = rel.dot(u_ax);
                        let rv = rel.dot(v_ax);
                        let rh = rel.dot(w_ax);
                        let h_target = h0 + gx * ru + gy * rv;
                        plane_ceil[k] = h_target;
                        let depth = h_target - rh;
                        if depth > 0.003 {
                            let w_radial = smoothstep(rad, rad * 0.62, brush_dists[k]);
                            let guard_rim = if near_open_rim[k] { 0.35 } else { 1.0 };
                            let alpha = (fill_gain * w_radial * guard_rim).clamp(0.0, 1.0);
                            if alpha > 1e-4 {
                                mesh.positions[vi] += w_ax * (depth * alpha);
                                lifted_mask[k] = true;
                            }
                        }
                    }

                    // 4 pasadas de relajación tangencial sobre los vértices elevados de la cavidad
                    // para distribuir uniformemente los triángulos de las paredes verticales sobre la tapa plana.
                    if lifted_mask.iter().any(|&b| b) {
                        let mut next_pts = vec![Vec3::ZERO; m_count];
                        for _ in 0..4 {
                            for (k, &vi) in brush_indices.iter().enumerate() {
                                if !lifted_mask[k] || adj[vi].is_empty() {
                                    next_pts[k] = mesh.positions[vi];
                                    continue;
                                }
                                let avg_1ring: Vec3 =
                                    adj[vi].iter().map(|&nb| mesh.positions[nb]).sum::<Vec3>()
                                        / adj[vi].len() as f32;
                                let lap = avg_1ring - mesh.positions[vi];
                                let tangent_lap = lap - w_ax * lap.dot(w_ax);
                                let mut cand = mesh.positions[vi] + tangent_lap * 0.52;
                                // Mantener la altura suavizada sin hundir de nuevo ni superar la meseta
                                let rel_c = cand - center_3d;
                                let h_c = rel_c.dot(w_ax);
                                let h_avg = (avg_1ring - center_3d).dot(w_ax);
                                let h_blended = (h_c * 0.72 + h_avg * 0.28).min(plane_ceil[k]);
                                cand += w_ax * (h_blended - h_c);
                                next_pts[k] = cand;
                            }
                            for (k, &vi) in brush_indices.iter().enumerate() {
                                if lifted_mask[k] {
                                    mesh.positions[vi] = next_pts[k];
                                }
                            }
                        }
                    }
                }
            }
        }

        if mesh.thickness_mm.len() == n {
            if let Some(icol) = &cache.intaglio_collider {
                for &vi in &brush_indices {
                    mesh.thickness_mm[vi] = mesh.positions[vi].distance(icol.project_point(mesh.positions[vi]));
                }
            } else if let Some(ig) = &cache.intaglio_grid {
                for &vi in &brush_indices {
                    mesh.thickness_mm[vi] = ig.nearest(mesh.positions[vi]).0;
                }
            }
        }
        // Recalcular normales suaves de los vértices modificados y su halo vecino (2 anillos)
        // al terminar cada dab para eliminar líneas falsas de sombreado.
        if mesh.normals.len() != n || cache.vertex_faces.len() != n {
            mesh.compute_normals();
        } else {
            let mut dirty_set = std::collections::HashSet::with_capacity(brush_indices.len() * 10);
            for &vi in &brush_indices {
                dirty_set.insert(vi);
                for &nb in &adj[vi] {
                    dirty_set.insert(nb);
                    for &nb2 in &adj[nb] {
                        dirty_set.insert(nb2);
                    }
                }
            }
            for v in dirty_set {
                let mut acc = Vec3::ZERO;
                for &fi in &cache.vertex_faces[v] {
                    if let Some(&[a, b, c]) = mesh.indices.get(fi) {
                        let pa = mesh.positions[a as usize];
                        let pb = mesh.positions[b as usize];
                        let pc = mesh.positions[c as usize];
                        acc += (pb - pa).cross(pc - pa);
                    }
                }
                let nrm = acc.normalize_or_zero();
                if nrm.length_squared() > 1e-8 {
                    mesh.normals[v] = nrm;
                }
            }
        }
    }

    /// Aplica un trazo de pincel 3D libre de conflictos triangulares sobre la corona.
    pub fn apply_brush_stroke(
        mesh: &mut TriMeshData,
        center_3d: Vec3,
        mode: SculptMode,
        radius_mm: f32,
        strength_mm: f32,
        min_thickness_mm: f32,
        cached_adjacency: Option<&[Vec<usize>]>,
    ) {
        if mesh.is_empty() || strength_mm <= 1e-4 {
            return;
        }
        let n = mesh.positions.len();
        let has_ext_mask = mesh.is_external.len() == n;
        let intaglio = collect_intaglio_pts(mesh);
        let has_intaglio = !intaglio.is_empty();
        let adjacency = match cached_adjacency {
            Some(a) if a.len() == n => a.to_vec(),
            _ => mesh.build_adjacency(),
        };

        let mut margin_seam_pts: Vec<Vec3> = Vec::new();
        let mut interior_intaglio_pts: Vec<Vec3> = Vec::new();
        let mut open_boundary = vec![false; n];
        if has_intaglio && has_ext_mask {
            for i in 0..n {
                if !mesh.is_external[i] {
                    if adjacency[i].iter().any(|&nb| mesh.is_external[nb]) {
                        margin_seam_pts.push(mesh.positions[i]);
                    } else {
                        interior_intaglio_pts.push(mesh.positions[i]);
                    }
                }
            }
        } else {
            use std::collections::HashMap;
            let mut edge_cnt: HashMap<(u32, u32), u32> = HashMap::with_capacity(mesh.indices.len() * 2);
            for &[a, b, c] in &mesh.indices {
                for (u, v) in [(a, b), (b, c), (c, a)] {
                    let key = if u < v { (u, v) } else { (v, u) };
                    *edge_cnt.entry(key).or_insert(0) += 1;
                }
            }
            for ((u, v), cnt) in edge_cnt {
                if cnt == 1 {
                    if (u as usize) < n { open_boundary[u as usize] = true; }
                    if (v as usize) < n { open_boundary[v as usize] = true; }
                }
            }
        }

        let mut vertex_faces = vec![Vec::new(); n];
        for (fi, &[a, b, c]) in mesh.indices.iter().enumerate() {
            let (ia, ib, ic) = (a as usize, b as usize, c as usize);
            if ia < n { vertex_faces[ia].push(fi); }
            if ib < n { vertex_faces[ib].push(fi); }
            if ic < n { vertex_faces[ic].push(fi); }
        }

        let (intaglio_collider, interior_intaglio_collider) = if has_intaglio && has_ext_mask {
            build_intaglio_colliders(mesh, &adjacency)
        } else {
            (None, None)
        };
        let cache = SculptStrokeCache {
            adjacency,
            vertex_faces,
            intaglio_grid: if has_intaglio {
                Some(PointSpatialGrid::from_points(&intaglio, 0.65))
            } else {
                None
            },
            interior_intaglio_grid: if !interior_intaglio_pts.is_empty() {
                Some(PointSpatialGrid::from_points(&interior_intaglio_pts, 0.65))
            } else {
                None
            },
            intaglio_collider,
            interior_intaglio_collider,
            margin_seam_grid: if !margin_seam_pts.is_empty() {
                Some(PointSpatialGrid::from_points(&margin_seam_pts, 0.65))
            } else {
                None
            },
            open_boundary,
            has_intaglio,
        };
        Self::apply_brush_stroke_cached(
            mesh,
            center_3d,
            mode,
            radius_mm,
            strength_mm,
            min_thickness_mm,
            &cache,
        );
    }

    /// Prepara una sesión de **Morphing 3D** anatómico libre al presionar el ratón sobre la corona.
    pub fn prepare_morph_session(
        crown_mesh: &TriMeshData,
        grab_point_3d: Vec3,
        radius_mm: f32,
    ) -> MorphSession {
        let base_mesh = crown_mesh.clone();
        let n = base_mesh.positions.len();
        let has_ext = base_mesh.is_external.len() == n;
        let intaglio_pts = collect_intaglio_pts(&base_mesh);
        let intaglio_grid = if !intaglio_pts.is_empty() {
            Some(PointSpatialGrid::from_points(&intaglio_pts, 0.65))
        } else {
            None
        };
        let rad = radius_mm.max(0.35);
        let rad2 = rad * rad;

        // Normal en el vértice externo más cercano al punto agarrado
        let mut best_d2 = f32::INFINITY;
        let mut grab_normal = Vec3::Z;
        for i in 0..n {
            if has_ext && !base_mesh.is_external[i] {
                continue;
            }
            let d2 = base_mesh.positions[i].distance_squared(grab_point_3d);
            if d2 < best_d2 {
                best_d2 = d2;
                grab_normal = base_mesh.normals[i];
            }
        }
        grab_normal = grab_normal.normalize_or_zero();
        if grab_normal.length_squared() < 1e-6 {
            grab_normal = Vec3::Z;
        }

        let mut active_indices = Vec::new();
        let mut weights = Vec::new();
        let mut base_d_intaglio = Vec::new();
        let mut closest_k = 0usize;
        let mut closest_d = f32::INFINITY;

        for i in 0..n {
            if has_ext && !base_mesh.is_external[i] {
                continue;
            }
            let d2 = base_mesh.positions[i].distance_squared(grab_point_3d);
            if d2 < rad2 {
                let d = d2.sqrt();
                let w_rad = wendland_c2(d / rad);
                let (di, m_guard) = if let Some(ig) = &intaglio_grid {
                    let dist_i = ig
                        .nearest_within(base_mesh.positions[i], 2.5)
                        .map(|x| x.0)
                        .unwrap_or(2.5);
                    (dist_i, smoothstep(0.05, 0.42, dist_i))
                } else {
                    (2.5, 1.0)
                };
                let cos_sim = base_mesh.normals[i].dot(grab_normal);
                let dir_guard = (0.62 + 0.38 * cos_sim).clamp(0.18, 1.0);
                let w = w_rad * m_guard * dir_guard;

                if d < closest_d {
                    closest_d = d;
                    closest_k = active_indices.len();
                }
                active_indices.push(i);
                weights.push(w);
                base_d_intaglio.push(di);
            }
        }

        if !weights.is_empty() {
            let w_max = weights.iter().copied().fold(0.0_f32, f32::max);
            if w_max > 0.25 {
                let guard_at_grab = if intaglio_grid.is_some() {
                    smoothstep(0.05, 0.42, base_d_intaglio[closest_k])
                } else {
                    1.0
                };
                for w in &mut weights {
                    *w = (*w / w_max).clamp(0.0, 1.0) * guard_at_grab;
                }
            }
        }

        // Adyacencia local exclusiva de vértices activos en una sola pasada sobre triángulos
        let mut vert_to_k = vec![None::<usize>; n];
        for (k, &vi) in active_indices.iter().enumerate() {
            vert_to_k[vi] = Some(k);
        }
        let mut active_adjacency = vec![Vec::<usize>::new(); active_indices.len()];
        for &[a, b, c] in &base_mesh.indices {
            let (ua, ub, uc) = (a as usize, b as usize, c as usize);
            if let Some(ka) = vert_to_k.get(ua).copied().flatten() {
                if !active_adjacency[ka].contains(&ub) { active_adjacency[ka].push(ub); }
                if !active_adjacency[ka].contains(&uc) { active_adjacency[ka].push(uc); }
            }
            if let Some(kb) = vert_to_k.get(ub).copied().flatten() {
                if !active_adjacency[kb].contains(&ua) { active_adjacency[kb].push(ua); }
                if !active_adjacency[kb].contains(&uc) { active_adjacency[kb].push(uc); }
            }
            if let Some(kc) = vert_to_k.get(uc).copied().flatten() {
                if !active_adjacency[kc].contains(&ua) { active_adjacency[kc].push(ua); }
                if !active_adjacency[kc].contains(&ub) { active_adjacency[kc].push(ub); }
            }
        }

        MorphSession {
            base_mesh,
            grab_point: grab_point_3d,
            grab_normal,
            active_indices,
            weights,
            base_d_intaglio,
            active_adjacency,
            intaglio_grid,
        }
    }

    /// Evalúa en tiempo real el estiramiento / moldeado **Morphing 3D** desde la malla inicial del trazo.
    pub fn apply_morph_drag(
        session: &MorphSession,
        delta_world_3d: Vec3,
        min_thickness_mm: f32,
        constrain_to_normal: bool,
    ) -> TriMeshData {
        let mut out = session.base_mesh.clone();
        if session.active_indices.is_empty() {
            return out;
        }
        let delta = if constrain_to_normal {
            session.grab_normal * delta_world_3d.dot(session.grab_normal)
        } else {
            delta_world_3d
        };

        let floor_th = min_thickness_mm * 0.92;
        let has_th = out.thickness_mm.len() == out.positions.len();

        for (k, &vi) in session.active_indices.iter().enumerate() {
            let w = session.weights[k];
            let mut cand = session.base_mesh.positions[vi] + delta * w;
            if let Some(ig) = &session.intaglio_grid {
                let base_d = session.base_d_intaglio[k];
                let probe = (floor_th + 0.05).min(base_d + 0.05).max(0.20);
                if let Some((new_d, q_int)) = ig.nearest_within(cand, probe) {
                    if new_d < floor_th && new_d < base_d {
                        let push_dir = (cand - q_int).normalize_or_zero();
                        let push_dir = if push_dir.length_squared() > 1e-6 {
                            push_dir
                        } else {
                            session.base_mesh.normals[vi]
                        };
                        let target_d = base_d.min(floor_th).max(new_d);
                        cand = q_int + push_dir * target_d;
                    }
                }
            }
            out.positions[vi] = cand;
        }

        // 1 pasada rápida de relajación tangencial para mantener triángulos limpios al estirar
        let mut relaxed = Vec::with_capacity(session.active_indices.len());
        for (k, &vi) in session.active_indices.iter().enumerate() {
            let nbs = &session.active_adjacency[k];
            if nbs.is_empty() {
                relaxed.push(out.positions[vi]);
                continue;
            }
            let avg: Vec3 = nbs.iter().map(|&nb| out.positions[nb]).sum::<Vec3>() / nbs.len() as f32;
            let lap = avg - out.positions[vi];
            let n_loc = session.base_mesh.normals[vi];
            let tan_lap = lap - n_loc * lap.dot(n_loc);
            relaxed.push(out.positions[vi] + tan_lap * (0.28 * session.weights[k]));
        }
        for (k, &vi) in session.active_indices.iter().enumerate() {
            out.positions[vi] = relaxed[k];
            if has_th && session.weights[k] > 0.01 {
                if let Some(ig) = &session.intaglio_grid {
                    out.thickness_mm[vi] = ig.nearest(out.positions[vi]).0;
                }
            }
        }

        out.compute_normals();
        out
    }

    /// Transforma directamente un diente libre (aún no sellado al margen) en el sistema de colocación
    /// anatómico libre: traslación libre, rotación anatómica o trackball 3D, y escala unilateral/proporcional.
    /// Preserva al 100% cualquier edición previa de Morphing o Esculpido (cero salto ni reseteo).
    #[allow(dead_code)]
    pub fn transform_free_tooth_mesh(
        base_mesh: &TriMeshData,
        insertion_axis: Vec3,
        delta_t_local: Vec3,
        delta_r_deg: Vec3,
        free_rot_world: Option<Quat>,
        scale_factors: Vec3,
        anchor_dir_local: Option<Vec3>,
    ) -> TriMeshData {
        let mut out = base_mesh.clone();
        let n = out.positions.len();
        if n == 0 {
            return out;
        }
        let (u, v, a) = build_orthonormal_basis(insertion_axis);
        let origin = out.center();

        let mut local_pts = Vec::with_capacity(n);
        let mut mins = Vec3::splat(f32::INFINITY);
        let mut maxs = Vec3::splat(f32::NEG_INFINITY);
        for &p in &out.positions {
            let r = p - origin;
            let lp = Vec3::new(r.dot(u), r.dot(v), r.dot(a));
            mins = mins.min(lp);
            maxs = maxs.max(lp);
            local_pts.push(lp);
        }

        let mut pivot = 0.5 * (mins + maxs);
        if let Some(ad) = anchor_dir_local {
            if ad.x > 0.5 { pivot.x = mins.x; } else if ad.x < -0.5 { pivot.x = maxs.x; }
            if ad.y > 0.5 { pivot.y = mins.y; } else if ad.y < -0.5 { pivot.y = maxs.y; }
            if ad.z > 0.5 { pivot.z = mins.z; } else if ad.z < -0.5 { pivot.z = maxs.z; }
        }

        let basis_mat = Mat3::from_cols(u, v, a);
        let rot_local = if let Some(qw) = free_rot_world {
            basis_mat.transpose() * Mat3::from_quat(qw.normalize()) * basis_mat
        } else {
            Mat3::from_rotation_z(delta_r_deg.z.to_radians())
                * Mat3::from_rotation_y(delta_r_deg.y.to_radians())
                * Mat3::from_rotation_x(delta_r_deg.x.to_radians())
        };

        for (i, lp) in local_pts.into_iter().enumerate() {
            let transformed = rot_local * ((lp - pivot) * scale_factors) + pivot + delta_t_local;
            out.positions[i] = origin + u * transformed.x + v * transformed.y + a * transformed.z;
        }
        out.compute_normals();
        out
    }

    /// Precalcula una sola vez al iniciar el arrastre de Transformación (Gizmo) la geometría local
    /// y la rejilla espacial de intaglio para responder a 60 FPS en milisegundos.
    pub fn prepare_transform_session(
        base_mesh: &TriMeshData,
        insertion_axis: Vec3,
        is_adapted: bool,
        cam_right: Vec3,
        cam_up: Vec3,
        cam_fwd: Vec3,
    ) -> TransformSession {
        let base_mesh = base_mesh.clone();
        let n = base_mesh.positions.len();
        let has_ext = is_adapted && base_mesh.is_external.len() == n;
        let intaglio = if is_adapted {
            collect_intaglio_pts(&base_mesh)
        } else {
            Vec::new()
        };
        let intaglio_grid = if !intaglio.is_empty() {
            Some(PointSpatialGrid::from_points(&intaglio, 0.65))
        } else {
            None
        };

        let u = cam_right.normalize_or_zero();
        let v = cam_up.normalize_or_zero();
        let w = (-cam_fwd).normalize_or_zero();
        let ins_ax = insertion_axis.normalize_or_zero();

        let mut active_indices = Vec::with_capacity(n);
        let mut mins = Vec3::splat(f32::INFINITY);
        let mut maxs = Vec3::splat(f32::NEG_INFINITY);
        let mut sum_pos = Vec3::ZERO;
        let mut z_ins_min = f32::INFINITY;
        let mut z_ins_max = f32::NEG_INFINITY;

        for i in 0..n {
            if has_ext && !base_mesh.is_external[i] {
                continue;
            }
            let p = base_mesh.positions[i];
            sum_pos += p;
            let zi = p.dot(ins_ax);
            z_ins_min = z_ins_min.min(zi);
            z_ins_max = z_ins_max.max(zi);
            active_indices.push(i);
        }
        if active_indices.is_empty() {
            return TransformSession {
                base_mesh,
                is_adapted,
                u,
                v,
                w,
                origin: Vec3::ZERO,
                mins: Vec3::ZERO,
                maxs: Vec3::ZERO,
                active_indices,
                cam_local: Vec::new(),
                base_lock: Vec::new(),
                intaglio_grid,
            };
        }

        let origin = sum_pos / active_indices.len() as f32;
        let z_ins_span = (z_ins_max - z_ins_min).max(2.0);
        let mut cam_local = Vec::with_capacity(active_indices.len());
        let mut base_lock = Vec::with_capacity(active_indices.len());

        for &vi in &active_indices {
            let p = base_mesh.positions[vi];
            let r = p - origin;
            let lp = Vec3::new(r.dot(u), r.dot(v), r.dot(w));
            mins = mins.min(lp);
            maxs = maxs.max(lp);
            cam_local.push(lp);

            let lock = if is_adapted {
                let z_norm = ((p.dot(ins_ax) - z_ins_min) / z_ins_span).clamp(0.0, 1.0);
                if let Some(ig) = &intaglio_grid {
                    let di = ig.nearest_within(p, 0.90).map(|x| x.0).unwrap_or(0.90);
                    smoothstep(0.08, 0.85, di) * smoothstep(0.02, 0.22, z_norm)
                } else {
                    1.0
                }
            } else {
                1.0
            };
            base_lock.push(lock);
        }

        TransformSession {
            base_mesh,
            is_adapted,
            u,
            v,
            w,
            origin,
            mins,
            maxs,
            active_indices,
            cam_local,
            base_lock,
            intaglio_grid,
        }
    }

    /// Evalúa la transformación en vista en `< 1 ms` aprovechando la caché `TransformSession`.
    pub fn apply_transform_session(
        session: &TransformSession,
        delta_world_move: Vec3,
        rot_world: Option<Quat>,
        scale_cam: Vec3,
        anchor_cam: Option<Vec3>,
        min_thickness_mm: f32,
    ) -> TriMeshData {
        let mut out = session.base_mesh.clone();
        if session.active_indices.is_empty() {
            return out;
        }
        let n = out.positions.len();
        let has_th = out.thickness_mm.len() == n;
        let mut pivot = 0.5 * (session.mins + session.maxs);
        if let Some(ad) = anchor_cam {
            if ad.x > 0.5 { pivot.x = session.mins.x; } else if ad.x < -0.5 { pivot.x = session.maxs.x; }
            if ad.y > 0.5 { pivot.y = session.mins.y; } else if ad.y < -0.5 { pivot.y = session.maxs.y; }
            if ad.z > 0.5 { pivot.z = session.mins.z; } else if ad.z < -0.5 { pivot.z = session.maxs.z; }
        }

        let rot_q = rot_world.map(|q| q.normalize()).unwrap_or(Quat::IDENTITY);
        let has_rot = rot_world.is_some();
        let u = session.u;
        let v = session.v;
        let w = session.w;
        let origin = session.origin;

        for (k, &vi) in session.active_indices.iter().enumerate() {
            let lp = session.cam_local[k];
            let scaled_lp = (lp - pivot) * scale_cam + pivot;
            let mut world_target = origin + u * scaled_lp.x + v * scaled_lp.y + w * scaled_lp.z;
            if has_rot {
                world_target = origin + rot_q * (world_target - origin);
            }
            world_target += delta_world_move;

            if session.is_adapted {
                let lock = session.base_lock[k];
                let mut world_p = session.base_mesh.positions[vi].lerp(world_target, lock);
                if let Some(ig) = &session.intaglio_grid {
                    let req = min_thickness_mm * lock * 0.92;
                    let probe = (req + 0.05).max(0.10);
                    if let Some((di, q_in)) = ig.nearest_within(world_p, probe) {
                        if di < req {
                            let push = (world_p - q_in).normalize_or_zero();
                            if push.length_squared() > 1e-6 {
                                world_p = q_in + push * req;
                                if has_th {
                                    out.thickness_mm[vi] = req;
                                }
                            } else if has_th {
                                out.thickness_mm[vi] = di;
                            }
                        } else if has_th {
                            out.thickness_mm[vi] = di;
                        }
                    } else if has_th {
                        out.thickness_mm[vi] = ig.nearest(world_p).0;
                    }
                }
                out.positions[vi] = world_p;
            } else {
                out.positions[vi] = world_target;
            }
        }

        out.compute_normals();
        out
    }

    /// Transforma el diente directamente en el **plano de vista actual de la cámara**
    /// `(cam_right, cam_up, -cam_fwd)` para las flechas fijas en pantalla (CAD Dental Profesional):
    /// - Traslación 1:1 (`delta_world_move`)
    /// - Rotación en plano de pantalla o libre 3D (`rot_world`)
    /// - Escala unilateral o proporcional estrictamente en el plano que el técnico está viendo
    ///   (`scale_cam`, `anchor_cam`) — funciona tanto en diente libre como en corona adaptada al margen.
    #[allow(clippy::too_many_arguments)]
    pub fn transform_in_view_frame(
        base_mesh: &TriMeshData,
        insertion_axis: Vec3,
        is_adapted: bool,
        cam_right: Vec3,
        cam_up: Vec3,
        cam_fwd: Vec3,
        delta_world_move: Vec3,
        rot_world: Option<Quat>,
        scale_cam: Vec3,
        anchor_cam: Option<Vec3>,
        min_thickness_mm: f32,
    ) -> TriMeshData {
        let sess = Self::prepare_transform_session(
            base_mesh,
            insertion_axis,
            is_adapted,
            cam_right,
            cam_up,
            cam_fwd,
        );
        Self::apply_transform_session(
            &sess,
            delta_world_move,
            rot_world,
            scale_cam,
            anchor_cam,
            min_thickness_mm,
        )
    }

    /// Aplica **Transformación Individual** sobre una corona ya adaptada manteniendo fijo el margen cervical.
    #[allow(dead_code)]
    pub fn transform_adapted_crown_body(
        base_crown: &TriMeshData,
        margin_curve: &[Vec3],
        insertion_axis: Vec3,
        delta_t_local: Vec3,
        delta_r_deg: Vec3,
        free_rot_world: Option<Quat>,
        scale_factors: Vec3,
        anchor_dir_local: Option<Vec3>,
        min_thickness_mm: f32,
    ) -> TriMeshData {
        let mut out = base_crown.clone();
        let n = out.positions.len();
        if n == 0 {
            return out;
        }
        let has_ext = out.is_external.len() == n;
        let intaglio = collect_intaglio_pts(&out);
        let intaglio_grid = if !intaglio.is_empty() {
            Some(PointSpatialGrid::from_points(&intaglio, 0.65))
        } else {
            None
        };

        let (u, v, a) = build_orthonormal_basis(insertion_axis);
        let origin = if !margin_curve.is_empty() {
            margin_curve.iter().copied().sum::<Vec3>() / margin_curve.len() as f32
        } else {
            out.center()
        };

        let mut ext_indices = Vec::new();
        let mut ext_local = Vec::new();
        let mut mins = Vec3::splat(f32::INFINITY);
        let mut maxs = Vec3::splat(f32::NEG_INFINITY);

        for i in 0..n {
            if has_ext && !out.is_external[i] {
                continue;
            }
            let r = out.positions[i] - origin;
            let lp = Vec3::new(r.dot(u), r.dot(v), r.dot(a));
            mins = mins.min(lp);
            maxs = maxs.max(lp);
            ext_indices.push(i);
            ext_local.push(lp);
        }
        if ext_indices.is_empty() {
            return out;
        }

        let z_span = (maxs.z - mins.z).max(2.0);
        let mut pivot = 0.5 * (mins + maxs);
        if let Some(ad) = anchor_dir_local {
            if ad.x > 0.5 { pivot.x = mins.x; } else if ad.x < -0.5 { pivot.x = maxs.x; }
            if ad.y > 0.5 { pivot.y = mins.y; } else if ad.y < -0.5 { pivot.y = maxs.y; }
            if ad.z > 0.5 { pivot.z = mins.z; } else if ad.z < -0.5 { pivot.z = maxs.z; }
        }

        let basis_mat = Mat3::from_cols(u, v, a);
        let rot_mat = if let Some(qw) = free_rot_world {
            basis_mat.transpose() * Mat3::from_quat(qw.normalize()) * basis_mat
        } else {
            Mat3::from_rotation_z(delta_r_deg.z.to_radians())
                * Mat3::from_rotation_y(delta_r_deg.y.to_radians())
                * Mat3::from_rotation_x(delta_r_deg.x.to_radians())
        };

        for (k, &vi) in ext_indices.iter().enumerate() {
            let lp = ext_local[k];
            let z_norm = ((lp.z - mins.z) / z_span).clamp(0.0, 1.0);
            let lock = if let Some(ig) = &intaglio_grid {
                let di = ig.nearest_within(out.positions[vi], 0.90).map(|x| x.0).unwrap_or(0.90);
                smoothstep(0.08, 0.85, di) * smoothstep(0.02, 0.22, z_norm)
            } else {
                1.0
            };

            let transformed = rot_mat * ((lp - pivot) * scale_factors) + pivot + delta_t_local;
            let blended = lp.lerp(transformed, lock);
            let mut world_p = origin + u * blended.x + v * blended.y + a * blended.z;

            if let Some(ig) = &intaglio_grid {
                let req = min_thickness_mm * lock * 0.92;
                let (di, q_in) = ig.nearest(world_p);
                if di < req {
                    let push = (world_p - q_in).normalize_or_zero();
                    if push.length_squared() > 1e-6 {
                        world_p = q_in + push * req;
                    }
                }
                if out.thickness_mm.len() == n {
                    out.thickness_mm[vi] = ig.nearest(world_p).0;
                }
            }
            out.positions[vi] = world_p;
        }

        out.compute_normals();
        out
    }

    /// Modelado anatómico paramétrico por zonas (Cúspides, Fosa, Ecuador).
    pub fn apply_regional_morphing(
        base_crown: &TriMeshData,
        margin_curve: &[Vec3],
        insertion_axis: Vec3,
        cusp_delta_mm: f32,
        fossa_delta_mm: f32,
        equator_delta_mm: f32,
    ) -> TriMeshData {
        if base_crown.is_empty()
            || (cusp_delta_mm.abs() < 1e-4 && fossa_delta_mm.abs() < 1e-4 && equator_delta_mm.abs() < 1e-4)
        {
            return base_crown.clone();
        }
        let mut out = base_crown.clone();
        let n = out.positions.len();
        let has_ext = out.is_external.len() == n;
        let (u, v, a) = build_orthonormal_basis(insertion_axis);
        let origin = if !margin_curve.is_empty() {
            margin_curve.iter().copied().sum::<Vec3>() / margin_curve.len() as f32
        } else {
            out.center()
        };

        let mut ext_local = Vec::new();
        let mut ext_idx = Vec::new();
        let mut z_min = f32::INFINITY;
        let mut z_max = f32::NEG_INFINITY;
        let mut r_list = Vec::new();

        for i in 0..n {
            if has_ext && !out.is_external[i] {
                continue;
            }
            let rel = out.positions[i] - origin;
            let lp = Vec3::new(rel.dot(u), rel.dot(v), rel.dot(a));
            z_min = z_min.min(lp.z);
            z_max = z_max.max(lp.z);
            r_list.push(lp.x.hypot(lp.y));
            ext_local.push(lp);
            ext_idx.push(i);
        }
        if ext_idx.is_empty() {
            return out;
        }

        r_list.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
        let r_max = r_list[((r_list.len() as f32 * 0.95) as usize).min(r_list.len() - 1)].max(2.5);
        let z_span = (z_max - z_min).max(2.0);

        for (k, &vi) in ext_idx.iter().enumerate() {
            let mut lp = ext_local[k];
            let r_xy = lp.x.hypot(lp.y);
            let r_norm = (r_xy / r_max).clamp(0.0, 1.2);
            let z_norm = ((lp.z - z_min) / z_span).clamp(0.0, 1.0);
            let m_lock = smoothstep(0.05, 0.30, z_norm);

            if fossa_delta_mm.abs() >= 1e-4 {
                let fw = (-5.0 * r_norm * r_norm).exp() * smoothstep(0.35, 0.70, z_norm) * m_lock;
                lp.z += fossa_delta_mm * fw;
            }
            if cusp_delta_mm.abs() >= 1e-4 {
                let cw = (-6.5 * (r_norm - 0.62).powi(2)).exp() * smoothstep(0.45, 0.80, z_norm) * m_lock;
                lp.z += cusp_delta_mm * cw;
            }
            if equator_delta_mm.abs() >= 1e-4 {
                let ew = (std::f32::consts::PI * z_norm).sin() * m_lock;
                let dir2 = Vec2::new(lp.x, lp.y).normalize_or_zero();
                lp.x += dir2.x * equator_delta_mm * ew;
                lp.y += dir2.y * equator_delta_mm * ew;
            }

            out.positions[vi] = origin + u * lp.x + v * lp.y + a * lp.z;
        }

        out.compute_normals();
        out
    }

    /// Construye un `MeshCollider` limitado exclusivamente a los triángulos de la superficie
    /// exterior editable (ignorando caras internas de intaglio / piso mínimo cuando `is_external` está presente).
    pub fn build_exterior_collider(mesh: &TriMeshData) -> Option<MeshCollider> {
        let n = mesh.positions.len();
        if n == 0 || mesh.indices.is_empty() {
            return None;
        }
        if mesh.is_external.len() != n || !mesh.is_external.iter().any(|&b| b) {
            return MeshCollider::from_mesh(mesh);
        }
        let mut ext_faces = Vec::with_capacity(mesh.indices.len());
        for &[a, b, c] in &mesh.indices {
            let (ia, ib, ic) = (a as usize, b as usize, c as usize);
            if ia < n
                && ib < n
                && ic < n
                && (mesh.is_external[ia] || mesh.is_external[ib] || mesh.is_external[ic])
            {
                ext_faces.push([a, b, c]);
            }
        }
        if ext_faces.is_empty() {
            MeshCollider::from_mesh(mesh)
        } else {
            MeshCollider::from_mesh(&TriMeshData::new(mesh.positions.clone(), ext_faces))
        }
    }

    /// Picking limpio sobre la superficie exterior:
    /// - Impacta únicamente `ext_col` (superficie exterior de la restauración/malla activa).
    /// - Si el rayo cae justo en el margen o sobre una zona donde asoma el piso interno / muñón
    ///   (`fallback_col`), realiza un snap al punto más cercano de `ext_col` dentro de `brush_radius`
    ///   para barrer toda la zona cervical sin perder agarre.
    pub fn pick_exterior_brush_hit(
        ext_col: &MeshCollider,
        fallback_col: Option<&MeshCollider>,
        ro: Vec3,
        rd: Vec3,
        brush_radius: f32,
        anchor_hint: Option<Vec3>,
    ) -> Option<(Vec3, Vec3)> {
        let rd_n = rd.normalize_or_zero();
        if rd_n.length_squared() < 0.5 {
            return None;
        }
        let snap_r = brush_radius.max(0.15);
        let ext_hit = ext_col.cast_ray_with_normal(ro, rd_n, 500.0);
        let fb_hit = fallback_col.and_then(|fc| fc.cast_ray(ro, rd_n, 500.0));

        if let Some((t_ext, p_ext, n_ext)) = ext_hit {
            // Si un piso interno / muñón está delante del impacto exterior (ej. zona donde asoma el piso
            // interno y el rayo atravesó hacia la pared opuesta), hacer snap al borde exterior frontal.
            if let Some((t_fb, p_fb)) = fb_hit {
                if t_fb + 0.025 < t_ext {
                    let (q_ext, dist, tri_n) = ext_col.closest_point_dist_and_tri_normal(p_fb);
                    if dist <= snap_r {
                        let n_out = if tri_n.dot(rd_n) > 0.0 { -tri_n } else { tri_n };
                        return Some((q_ext, n_out.normalize_or(Vec3::Z)));
                    }
                }
            }
            return Some((p_ext, n_ext.normalize_or(Vec3::Z)));
        }

        // Si el rayo cayó sobre el margen / piso interno / muñón sin tocar directamente `ext_col`:
        if let Some((_, p_fb)) = fb_hit {
            let (q_ext, dist, tri_n) = ext_col.closest_point_dist_and_tri_normal(p_fb);
            if dist <= snap_r {
                let n_out = if tri_n.dot(rd_n) > 0.0 { -tri_n } else { tri_n };
                return Some((q_ext, n_out.normalize_or(Vec3::Z)));
            }
        }

        // Snap tangencial en el borde de silueta durante el barrido (o halo inmediato al margen):
        let seed = if let Some(anc) = anchor_hint {
            anc
        } else {
            let aabb = ext_col.bvh.local_aabb();
            let c = aabb.center();
            Vec3::new(c.x, c.y, c.z)
        };
        let mut t_ray = (seed - ro).dot(rd_n).max(0.0);
        let mut best_q = seed;
        let mut best_n = -rd_n;
        let mut best_d = f32::INFINITY;
        for _ in 0..2 {
            let ray_pt = ro + rd_n * t_ray;
            let (q_ext, dist, tri_n) = ext_col.closest_point_dist_and_tri_normal(ray_pt);
            best_q = q_ext;
            best_d = dist;
            best_n = if tri_n.dot(rd_n) > 0.0 { -tri_n } else { tri_n };
            t_ray = (q_ext - ro).dot(rd_n).max(0.0);
        }
        let max_air_snap = if anchor_hint.is_some() {
            snap_r
        } else {
            (snap_r * 0.28).clamp(0.06, 0.35)
        };
        if best_d <= max_air_snap {
            Some((best_q, best_n.normalize_or(Vec3::Z)))
        } else {
            None
        }
    }

    /// Estima una normal exterior estable y promediada alrededor de `center` para orientar
    /// el plano tangente del cursor circular sin que pliegues ni facetas aisladas lo inclinen de canto.
    pub fn estimate_smooth_brush_normal(
        center: Vec3,
        fallback_n: Vec3,
        probe_radius: f32,
        ext_col: Option<&MeshCollider>,
        cam_forward: Option<Vec3>,
    ) -> Vec3 {
        let fb = if fallback_n.length_squared() > 1e-6 {
            fallback_n.normalize()
        } else {
            Vec3::Z
        };
        let view_out = cam_forward
            .map(|cf| -cf.normalize_or_zero())
            .filter(|v| v.length_squared() > 0.25)
            .unwrap_or(fb);

        let Some(col) = ext_col else {
            return fb;
        };

        let (_, _, tn0) = col.closest_point_dist_and_tri_normal(center);
        let n_center = if tn0.dot(view_out) >= 0.0 { tn0 } else { -tn0 }.normalize_or(view_out);

        let (tu, tv, _) = build_orthonormal_basis(view_out);
        let pr = (probe_radius * 0.35).clamp(0.08, 0.55);
        let mut samples = [Vec3::ZERO; 9];
        samples[0] = n_center;
        for i in 0..8 {
            let ang = (i as f32 / 8.0) * std::f32::consts::TAU;
            let probe = center + (tu * ang.cos() + tv * ang.sin()) * pr;
            let (_, _, tn) = col.closest_point_dist_and_tri_normal(probe);
            let aligned = if tn.dot(view_out) >= 0.0 { tn } else { -tn };
            samples[i + 1] = aligned.normalize_or(view_out);
        }

        let mut mean_1 = samples.iter().copied().sum::<Vec3>().normalize_or_zero();
        if mean_1.length_squared() < 0.25 {
            mean_1 = view_out;
        }
        let mut clean_acc = Vec3::ZERO;
        for &s in &samples {
            if s.dot(mean_1) >= 0.15 {
                clean_acc += s;
            }
        }
        let avg = if clean_acc.length_squared() > 0.1 {
            clean_acc.normalize()
        } else {
            mean_1
        };
        let stabilized = (avg * 0.82 + view_out * 0.18).normalize_or(view_out);
        if stabilized.length_squared() > 0.25 {
            stabilized
        } else {
            fb
        }
    }

    /// Construye una cinta/anillo circular delgado proyectado axialmente sobre la malla exterior
    /// (`+0.032 mm` sobre la normal estable `n0` para evitar z-fighting) + micro-anillo central.
    /// Mantiene la circunferencia 100% circular sin colapsos laterales sobre pliegues o bordes marginales.
    pub fn build_projected_brush_ring(
        hit_pos: Vec3,
        hit_normal: Vec3,
        brush_radius: f32,
        ext_col: Option<&MeshCollider>,
    ) -> TriMeshData {
        const SEGMENTS: usize = 64;
        const CENTER_SEGS: usize = 16;
        const Z_LIFT_MM: f32 = 0.032;

        let n0 = Self::estimate_smooth_brush_normal(hit_pos, hit_normal, brush_radius, ext_col, None);
        let (tangent_u, tangent_v, _) = build_orthonormal_basis(n0);
        let r = brush_radius.max(0.08);
        let ribbon_w = (r * 0.035).clamp(0.03, 0.09);

        let mut dir_uvs = [Vec3::X; SEGMENTS];
        let mut planar_pts = [hit_pos; SEGMENTS];
        let mut h_opt: [Option<f32>; SEGMENTS] = [None; SEGMENTS];

        for i in 0..SEGMENTS {
            let theta = (i as f32 / SEGMENTS as f32) * std::f32::consts::TAU;
            let dir_uv = tangent_u * theta.cos() + tangent_v * theta.sin();
            let planar_pt = hit_pos + dir_uv * r;
            dir_uvs[i] = dir_uv;
            planar_pts[i] = planar_pt;

            if let Some(col) = ext_col {
                let ray_orig = planar_pt + n0 * (r * 0.70);
                if let Some((_, hp, hn)) = col.cast_ray_with_normal(ray_orig, -n0, r * 1.40) {
                    if hn.dot(n0) >= 0.20 {
                        let axial_h = (hp - planar_pt).dot(n0).clamp(-r * 0.42, r * 0.42);
                        h_opt[i] = Some(axial_h);
                    }
                }
            }
        }

        // Interpolar circularmente las alturas faltantes (muestras fuera del margen o sobre pliegues agudos)
        let mut h_vals = [0.0_f32; SEGMENTS];
        let any_valid = h_opt.iter().any(|o| o.is_some());
        if any_valid {
            for i in 0..SEGMENTS {
                if let Some(v) = h_opt[i] {
                    h_vals[i] = v;
                } else {
                    let mut left_d = SEGMENTS;
                    let mut left_h = 0.0_f32;
                    for step in 1..SEGMENTS {
                        let idx = (i + SEGMENTS - step) % SEGMENTS;
                        if let Some(v) = h_opt[idx] {
                            left_d = step;
                            left_h = v;
                            break;
                        }
                    }
                    let mut right_d = SEGMENTS;
                    let mut right_h = 0.0_f32;
                    for step in 1..SEGMENTS {
                        let idx = (i + step) % SEGMENTS;
                        if let Some(v) = h_opt[idx] {
                            right_d = step;
                            right_h = v;
                            break;
                        }
                    }
                    let denom = (left_d + right_d).max(1) as f32;
                    h_vals[i] = (left_h * right_d as f32 + right_h * left_d as f32) / denom;
                }
            }
            // 5 pasadas de suavizado circular 1D para eliminar dientes de sierra
            let mut h_tmp = [0.0_f32; SEGMENTS];
            for _ in 0..5 {
                for i in 0..SEGMENTS {
                    let prev = (i + SEGMENTS - 1) % SEGMENTS;
                    let next = (i + 1) % SEGMENTS;
                    h_tmp[i] = 0.25 * h_vals[prev] + 0.50 * h_vals[i] + 0.25 * h_vals[next];
                }
                h_vals = h_tmp;
            }
        }

        let mut ring_pts = Vec::with_capacity(SEGMENTS);
        for i in 0..SEGMENTS {
            ring_pts.push(planar_pts[i] + n0 * (h_vals[i] + Z_LIFT_MM));
        }

        let total_verts = (SEGMENTS + CENTER_SEGS) * 2;
        let mut positions = Vec::with_capacity(total_verts);
        let mut normals = Vec::with_capacity(total_verts);
        let mut indices = Vec::with_capacity((SEGMENTS + CENTER_SEGS) * 4);

        let half_w = ribbon_w * 0.5;
        for i in 0..SEGMENTS {
            let rad_out = dir_uvs[i];
            positions.push(ring_pts[i] - rad_out * half_w);
            positions.push(ring_pts[i] + rad_out * half_w);
            normals.push(n0);
            normals.push(n0);
        }

        for i in 0..SEGMENTS {
            let next = (i + 1) % SEGMENTS;
            let i0 = (i * 2) as u32;
            let i1 = i0 + 1;
            let j0 = (next * 2) as u32;
            let j1 = j0 + 1;
            // Doble cara para visibilidad nítida desde cualquier ángulo rasante sin depender de culling
            indices.push([i0, i1, j1]);
            indices.push([i0, j1, j0]);
            indices.push([i0, j1, i1]);
            indices.push([i0, j0, j1]);
        }

        // Micro-anillo central sutil para indicar el centro exacto del impacto
        let base_c = positions.len() as u32;
        let c_rad = (r * 0.055).clamp(0.025, 0.070);
        let c_half_w = (ribbon_w * 0.35).clamp(0.012, 0.028);
        let c_origin = hit_pos + n0 * Z_LIFT_MM;
        for i in 0..CENTER_SEGS {
            let theta = (i as f32 / CENTER_SEGS as f32) * std::f32::consts::TAU;
            let dir_uv = tangent_u * theta.cos() + tangent_v * theta.sin();
            positions.push(c_origin + dir_uv * (c_rad - c_half_w).max(0.005));
            positions.push(c_origin + dir_uv * (c_rad + c_half_w));
            normals.push(n0);
            normals.push(n0);
        }
        for i in 0..CENTER_SEGS {
            let next = (i + 1) % CENTER_SEGS;
            let i0 = base_c + (i * 2) as u32;
            let i1 = i0 + 1;
            let j0 = base_c + (next * 2) as u32;
            let j1 = j0 + 1;
            indices.push([i0, i1, j1]);
            indices.push([i0, j1, j0]);
            indices.push([i0, j1, i1]);
            indices.push([i0, j0, j1]);
        }

        let mut mesh = TriMeshData::new(positions, indices);
        mesh.normals = normals;
        mesh
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Construye una restauración cerrada de prueba alrededor de un muñón cilíndrico (`R_die = 4.0 mm`),
    /// con margen exacto en `z = 0.0 mm` (`!is_external`), intaglio interior en `r = 4.0 mm` (`!is_external`)
    /// y pared exterior editable (`is_external = true`) con grosor `min_th` sobre `z >= 0.24 mm`.
    fn build_cervical_test_crown(min_th: f32) -> TriMeshData {
        build_cervical_test_crown_wavy(min_th, 0.0)
    }

    /// Igual que `build_cervical_test_crown`, pero con el margen ondulado: cada columna angular se
    /// desplaza en Z `amp * (1 - cos 2θ)`.
    fn build_cervical_test_crown_wavy(min_th: f32, amp: f32) -> TriMeshData {
        let n_theta = 56usize;
        let wave = |ang: f32| amp * (1.0 - (2.0 * ang).cos());
        let r_die = 4.0_f32;
        let int_zs: [f32; 15] = [
            0.0, 0.08, 0.16, 0.24, 0.34, 0.45, 0.60, 0.80, 1.05, 1.35, 1.70, 2.10, 2.55, 3.00, 3.45,
        ];
        let ext_zs: [f32; 18] = [
            0.06, 0.12, 0.18, 0.24, 0.30, 0.36, 0.42, 0.50, 0.60, 0.75, 0.95, 1.20, 1.50, 1.85,
            2.25, 2.70, 3.20, 3.95,
        ];

        let mut positions = Vec::new();
        let mut is_external = Vec::new();
        let mut indices = Vec::new();

        // Anillos de intaglio (`!is_external`); anillo 0 (`z = 0.0`) es la línea de margen exacta
        for &z in &int_zs {
            for ti in 0..n_theta {
                let ang = (ti as f32 / n_theta as f32) * std::f32::consts::TAU;
                positions.push(Vec3::new(r_die * ang.cos(), r_die * ang.sin(), z + wave(ang)));
                is_external.push(false);
            }
        }
        let int_cap_idx = positions.len() as u32;
        positions.push(Vec3::new(0.0, 0.0, *int_zs.last().unwrap() + 2.0 * amp));
        is_external.push(false);

        // Anillos exteriores (`is_external = true`)
        let ext_base = positions.len();
        for &z in &ext_zs {
            let taper = smoothstep(0.0, 0.24, z);
            let r_ext = r_die + min_th * taper;
            for ti in 0..n_theta {
                let ang = (ti as f32 / n_theta as f32) * std::f32::consts::TAU;
                positions.push(Vec3::new(r_ext * ang.cos(), r_ext * ang.sin(), z + wave(ang)));
                is_external.push(true);
            }
        }
        let ext_cap_idx = positions.len() as u32;
        positions.push(Vec3::new(0.0, 0.0, *ext_zs.last().unwrap()));
        is_external.push(true);

        // Caras del intaglio (normales hacia adentro)
        for rz in 0..(int_zs.len() - 1) {
            for ti in 0..n_theta {
                let tn = (ti + 1) % n_theta;
                let a = (rz * n_theta + ti) as u32;
                let b = (rz * n_theta + tn) as u32;
                let c = ((rz + 1) * n_theta + tn) as u32;
                let d = ((rz + 1) * n_theta + ti) as u32;
                indices.push([a, c, b]);
                indices.push([a, d, c]);
            }
        }
        let top_int_ring = (int_zs.len() - 1) * n_theta;
        for ti in 0..n_theta {
            let tn = (ti + 1) % n_theta;
            indices.push([
                (top_int_ring + ti) as u32,
                int_cap_idx,
                (top_int_ring + tn) as u32,
            ]);
        }

        // Costura marginal: anillo 0 del intaglio (`!is_external`) -> anillo 0 exterior (`is_external`)
        for ti in 0..n_theta {
            let tn = (ti + 1) % n_theta;
            let m0 = ti as u32;
            let m1 = tn as u32;
            let e0 = (ext_base + ti) as u32;
            let e1 = (ext_base + tn) as u32;
            indices.push([m0, m1, e1]);
            indices.push([m0, e1, e0]);
        }

        // Caras exteriores (normales radialmente hacia afuera)
        for rz in 0..(ext_zs.len() - 1) {
            for ti in 0..n_theta {
                let tn = (ti + 1) % n_theta;
                let a = (ext_base + rz * n_theta + ti) as u32;
                let b = (ext_base + rz * n_theta + tn) as u32;
                let c = (ext_base + (rz + 1) * n_theta + tn) as u32;
                let d = (ext_base + (rz + 1) * n_theta + ti) as u32;
                indices.push([a, b, c]);
                indices.push([a, c, d]);
            }
        }
        let top_ext_ring = ext_base + (ext_zs.len() - 1) * n_theta;
        for ti in 0..n_theta {
            let tn = (ti + 1) % n_theta;
            indices.push([
                (top_ext_ring + ti) as u32,
                (top_ext_ring + tn) as u32,
                ext_cap_idx,
            ]);
        }

        let mut mesh = TriMeshData::new(positions, indices);
        mesh.is_external = is_external;
        mesh.compute_normals();
        mesh
    }

    #[test]
    fn test_agregar_reaches_wavy_margin_with_large_brush() {
        // El margen sube y baja 2.4 mm; el crecimiento debe llegar cerca del borde con ambos radios.
        let wall = 0.50_f32;
        for (amp, rad) in [(0.0_f32, 1.2_f32), (0.0, 2.5), (1.2, 1.2), (1.2, 2.5)] {
            let mut mesh = build_cervical_test_crown_wavy(wall, amp);
            let before = mesh.positions.clone();
            let cache = CrownSculptor::prepare_sculpt_cache(&mesh);
            let seam = cache.margin_seam_grid.as_ref().expect("margin seam grid");
            let ang = std::f32::consts::FRAC_PI_4;
            let zc = amp * (1.0 - (2.0 * ang).cos());
            let c = Vec3::new(4.0 * ang.cos(), 4.0 * ang.sin(), zc);
            CrownSculptor::apply_brush_stroke_cached(
                &mut mesh,
                c,
                SculptMode::Add,
                rad,
                0.18,
                0.0,
                &cache,
            );

            let (mut near, mut n_near, mut far, mut n_far) = (0.0_f32, 0usize, 0.0_f32, 0usize);
            for i in 0..mesh.positions.len() {
                if !mesh.is_external[i] {
                    assert_eq!(
                        mesh.positions[i], before[i],
                        "amp={amp} rad={rad}: el margen y el intaglio no se mueven"
                    );
                    continue;
                }
                let p0 = before[i];
                if p0.distance(c) > rad * 0.6 {
                    continue;
                }
                let d = seam.nearest(p0).0;
                let p1 = mesh.positions[i];
                let g = p1.x.hypot(p1.y) - p0.x.hypot(p0.y);
                if (0.15..0.35).contains(&d) {
                    near += g;
                    n_near += 1;
                } else if d > 0.70 {
                    far += g;
                    n_far += 1;
                }
            }
            assert!(
                n_near > 0 && n_far > 0,
                "amp={amp} rad={rad}: faltan vértices de control"
            );
            let (near, far) = (near / n_near as f32, far / n_far as f32);
            assert!(
                near >= 0.8 * far,
                "amp={amp} rad={rad}: Agregar debe llegar a la zona marginal \
                 (0.15-0.35 mm del margen: {near:.3} mm; > 0.70 mm: {far:.3} mm)"
            );
        }
    }

    #[test]
    fn test_agregar_margin_radial_growth_without_z_visor_or_margin_drift() {
        let min_th = 0.50_f32;
        let mut mesh = build_cervical_test_crown(min_th);
        let before = mesh.positions.clone();
        let cache = CrownSculptor::prepare_sculpt_cache(&mesh);
        let seam_grid = cache.margin_seam_grid.as_ref().expect("margin seam grid");

        // Pincel `Agregar` con radio 2.5 mm centrado exactamente sobre el margen `(4.0, 0.0, 0.0)`
        CrownSculptor::apply_brush_stroke_cached(
            &mut mesh,
            Vec3::new(4.0, 0.0, 0.0),
            SculptMode::Add,
            2.5,
            0.18,
            min_th,
            &cache,
        );

        // 1. Todos los vértices `!is_external` permanecen 100% inmóviles (0.000 mm)
        let mut max_locked_move = 0.0_f32;
        for i in 0..mesh.positions.len() {
            if !mesh.is_external[i] {
                max_locked_move = max_locked_move.max(mesh.positions[i].distance(before[i]));
            }
        }
        assert!(
            max_locked_move == 0.0,
            "Locked margin/intaglio vertices must stay at 0.000 mm drift, got {max_locked_move}"
        );

        // 2. Vértices exteriores a 0.15–0.60 mm del margen bajo el centro de la brocha crecen
        //    radialmente hacia afuera sin escalón ni disparo vertical hacia +Z.
        let mut band_radial_gains = Vec::new();
        let mut max_z_ratio = 0.0_f32;
        for i in 0..mesh.positions.len() {
            if !mesh.is_external[i] {
                continue;
            }
            let p0 = before[i];
            if p0.y.abs() > 0.45 || p0.x < 3.5 {
                continue;
            }
            let d_seam = seam_grid.nearest(p0).0;
            if (0.15..=0.60).contains(&d_seam) {
                let p1 = mesh.positions[i];
                let r0 = p0.x.hypot(p0.y);
                let r1 = p1.x.hypot(p1.y);
                let radial_gain = r1 - r0;
                let dz = (p1.z - p0.z).abs();
                assert!(
                    radial_gain > 0.025,
                    "Cervical vertex at d_seam={d_seam:.3} mm must grow radially outward, got {radial_gain:.4} mm"
                );
                let ratio = dz / radial_gain.max(1e-5);
                max_z_ratio = max_z_ratio.max(ratio);
                band_radial_gains.push((p0.z, radial_gain));
            }
        }
        assert!(
            !band_radial_gains.is_empty(),
            "Expected exterior vertices in 0.15..0.60 mm cervical band"
        );
        assert!(
            max_z_ratio < 0.35,
            "Agregar must push radially outward without shooting into +Z, got |dz|/dr = {max_z_ratio:.3}"
        );

        // Verificar rampa suave sin escalón brusco entre anillos consecutivos
        band_radial_gains.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        let mut dedup_rings: Vec<(f32, f32)> = Vec::new();
        for (z, g) in band_radial_gains {
            if dedup_rings
                .last()
                .map(|(lz, _)| (z - *lz).abs() > 0.02)
                .unwrap_or(true)
            {
                dedup_rings.push((z, g));
            }
        }
        for w in dedup_rings.windows(2) {
            let step = (w[1].1 - w[0].1).abs();
            assert!(
                step < 0.075,
                "Smooth cervical ramp expected without abrupt step, got jump {step:.4} mm between z={:.2} and z={:.2}",
                w[0].0,
                w[1].0
            );
        }
    }

    #[test]
    fn test_suavizar_flattens_wrinkle_on_min_thickness_floor_without_freezing() {
        let min_th = 0.50_f32;
        let clean_mesh = build_cervical_test_crown(min_th);
        let mut mesh = clean_mesh.clone();

        // Crear una arruga/cresta pegada al piso de grosor mínimo a 0.25–0.50 mm del margen:
        // los valles permanecen exactamente sobre el piso de 0.50 mm mientras la cresta en z≈0.36 mm
        // sobresale +0.16 mm con pliegue tangencial en Z, simulando una arruga cervical pegada al piso.
        let mut wrinkle_verts = Vec::new();
        for i in 0..mesh.positions.len() {
            if !mesh.is_external[i] {
                continue;
            }
            let p = mesh.positions[i];
            if p.x > 2.5 && (0.25..=0.50).contains(&p.z) {
                let ang = p.y.atan2(p.x);
                if ang.abs() < 0.28 {
                    wrinkle_verts.push(i);
                    let w_ang = (1.0 - (ang.abs() / 0.28)).clamp(0.0, 1.0);
                    if (0.33..=0.39).contains(&p.z) {
                        let r_cur = p.x.hypot(p.y);
                        let r_new = r_cur + 0.16 * w_ang;
                        mesh.positions[i] =
                            Vec3::new(r_new * ang.cos(), r_new * ang.sin(), p.z + 0.028 * w_ang);
                    } else if (0.28..0.33).contains(&p.z) {
                        // Valle pegado exactamente al piso de grosor mínimo con pliegue tangencial
                        mesh.positions[i].z -= 0.026 * w_ang;
                    }
                }
            }
        }
        mesh.compute_normals();
        let locked_before = mesh.positions.clone();
        let cache = CrownSculptor::prepare_sculpt_cache(&mesh);
        let icol = cache
            .interior_intaglio_collider
            .as_ref()
            .expect("interior intaglio collider");
        let seam_grid = cache.margin_seam_grid.as_ref().expect("margin seam grid");

        let clean_lap: Vec<Vec3> = wrinkle_verts
            .iter()
            .map(|&vi| {
                let avg: Vec3 = cache.adjacency[vi]
                    .iter()
                    .map(|&nb| clean_mesh.positions[nb])
                    .sum::<Vec3>()
                    / cache.adjacency[vi].len() as f32;
                clean_mesh.positions[vi] - avg
            })
            .collect();

        let measure_wrinkle_rms_curv = |m: &TriMeshData| -> f32 {
            let mut sum_sq = 0.0_f32;
            for (idx, &vi) in wrinkle_verts.iter().enumerate() {
                let avg: Vec3 = cache.adjacency[vi]
                    .iter()
                    .map(|&nb| m.positions[nb])
                    .sum::<Vec3>()
                    / cache.adjacency[vi].len() as f32;
                let diff = (m.positions[vi] - avg) - clean_lap[idx];
                sum_sq += diff.length_squared();
            }
            (sum_sq / wrinkle_verts.len() as f32).sqrt()
        };
        let measure_ridge_height = |m: &TriMeshData| -> f32 {
            wrinkle_verts
                .iter()
                .map(|&vi| (m.positions[vi].x.hypot(m.positions[vi].y) - (4.0 + min_th)).max(0.0))
                .fold(0.0_f32, f32::max)
        };

        let mut prev_excess_curv = measure_wrinkle_rms_curv(&mesh);
        let mut prev_ridge_h = measure_ridge_height(&mesh);
        let init_excess_curv = prev_excess_curv;
        let init_ridge_h = prev_ridge_h;
        assert!(
            init_excess_curv > 0.025,
            "Initial wrinkle RMS curvature must be significant, got {init_excess_curv:.5}"
        );
        assert!(init_ridge_h > 0.14, "Initial ridge height above min floor must be ~0.16 mm");

        for iter in 1..=5 {
            CrownSculptor::apply_brush_stroke_cached(
                &mut mesh,
                Vec3::new(4.5, 0.0, 0.36),
                SculptMode::Smooth,
                2.4,
                0.020,
                min_th,
                &cache,
            );
            let cur_excess_curv = measure_wrinkle_rms_curv(&mesh);
            let cur_ridge_h = measure_ridge_height(&mesh);
            assert!(
                cur_excess_curv < prev_excess_curv
                    && (cur_ridge_h < prev_ridge_h || prev_ridge_h < 1e-4),
                "Iteration {iter}: Smooth froze! rms_curv ({prev_excess_curv:.5} -> {cur_excess_curv:.5}), ridge_h ({prev_ridge_h:.5} -> {cur_ridge_h:.5})"
            );
            prev_excess_curv = cur_excess_curv;
            prev_ridge_h = cur_ridge_h;

            // Verificar cero perforación del piso de grosor mínimo en la banda >= 0.25 mm del margen
            for &vi in &wrinkle_verts {
                let p = mesh.positions[vi];
                let d_seam = seam_grid.nearest(p).0;
                if d_seam >= 0.25 {
                    let d_floor = p.distance(icol.project_point(p));
                    assert!(
                        d_floor >= min_th - 1.5e-3,
                        "Iteration {iter}: Smooth perforated min thickness floor at d_seam={d_seam:.3}: {d_floor:.4} < {min_th:.4}"
                    );
                }
            }
        }

        assert!(
            prev_excess_curv < init_excess_curv * 0.20 && prev_ridge_h < init_ridge_h * 0.20,
            "Wrinkle curvature/height should drop >80% over 5 Smooth passes (curv {init_excess_curv:.4}->{prev_excess_curv:.4}, h {init_ridge_h:.4}->{prev_ridge_h:.4})"
        );
        for i in 0..mesh.positions.len() {
            if !mesh.is_external[i] {
                assert_eq!(mesh.positions[i], locked_before[i], "Locked intaglio/margin moved");
            }
        }
    }

    /// Genera una malla plana densa en XY (`z = 0`, editable en el interior, borde fijo con
    /// `is_external` o sin colisionador de intaglio) para medir el perfil radial de deformación.
    fn build_planar_test_patch(half_span: f32, div: usize) -> TriMeshData {
        let mut positions = Vec::with_capacity((div + 1) * (div + 1));
        let mut indices = Vec::with_capacity(div * div * 2);
        let step = (2.0 * half_span) / div as f32;
        for iy in 0..=div {
            let y = -half_span + iy as f32 * step;
            for ix in 0..=div {
                let x = -half_span + ix as f32 * step;
                positions.push(Vec3::new(x, y, 0.0));
            }
        }
        let stride = div + 1;
        for iy in 0..div {
            for ix in 0..div {
                let a = (iy * stride + ix) as u32;
                let b = a + 1;
                let c = a + stride as u32 + 1;
                let d = a + stride as u32;
                indices.push([a, b, c]);
                indices.push([a, c, d]);
            }
        }
        let mut m = TriMeshData::new(positions, indices);
        m.compute_normals();
        m
    }

    #[test]
    fn test_feathered_center_falloff_prevents_crater_boquete() {
        let base = build_planar_test_patch(4.0, 48);
        let radius = 2.0_f32;
        let center = Vec3::ZERO;

        for mode in [SculptMode::Add, SculptMode::Remove] {
            let mut mesh = base.clone();
            let cache = CrownSculptor::prepare_sculpt_cache(&mesh);
            CrownSculptor::apply_brush_stroke_cached(
                &mut mesh,
                center,
                mode,
                radius,
                0.08,
                0.0,
                &cache,
            );

            let mut core_sum = 0.0_f32;
            let mut core_cnt = 0usize;
            let mut mid_sum = 0.0_f32;
            let mut mid_cnt = 0usize;
            let mut rim_sum = 0.0_f32;
            let mut rim_cnt = 0usize;

            for (p0, p1) in base.positions.iter().zip(mesh.positions.iter()) {
                let r = p0.x.hypot(p0.y);
                let disp = if mode == SculptMode::Add {
                    p1.z - p0.z
                } else {
                    p0.z - p1.z
                };
                if r < radius * 0.15 {
                    core_sum += disp;
                    core_cnt += 1;
                } else if (radius * 0.45..=radius * 0.55).contains(&r) {
                    mid_sum += disp;
                    mid_cnt += 1;
                } else if (radius * 0.68..=radius * 0.78).contains(&r) {
                    rim_sum += disp;
                    rim_cnt += 1;
                }
            }
            let core_avg = core_sum / core_cnt.max(1) as f32;
            let mid_avg = mid_sum / mid_cnt.max(1) as f32;
            let rim_avg = rim_sum / rim_cnt.max(1) as f32;

            assert!(
                core_avg > 0.03,
                "{mode:?}: expected noticeable center peak, got {core_avg:.4}"
            );
            assert!(
                core_avg >= mid_avg * 2.8,
                "{mode:?}: center peak ({core_avg:.4}) must be >= 2.8x mid-radius ({mid_avg:.4}) to avoid boquete"
            );
            assert!(
                core_avg >= rim_avg.max(1e-5) * 15.0,
                "{mode:?}: center peak ({core_avg:.4}) must be > 15x outer halo ({rim_avg:.5})"
            );
        }
    }

    #[test]
    fn test_projected_brush_ring_stays_circular_over_folds_and_margin_cliff() {
        // Malla con borde marginal abierto en x <= 0.25 mm y pliegue agudo en Z sobre la pared
        let mut mesh = build_planar_test_patch(4.0, 40);
        // Recortar mitad derecha (x > 0.25) para crear un acantilado marginal abierto justo al lado del centro
        let keep_faces: Vec<[u32; 3]> = mesh
            .indices
            .iter()
            .copied()
            .filter(|&[a, b, c]| {
                mesh.positions[a as usize].x <= 0.25
                    && mesh.positions[b as usize].x <= 0.25
                    && mesh.positions[c as usize].x <= 0.25
            })
            .collect();
        mesh.indices = keep_faces;
        for p in &mut mesh.positions {
            if p.y.abs() < 0.85 && p.x > -0.9 {
                let ridge = (1.0 - (p.y.abs() / 0.85)).powi(2);
                p.z += if p.y >= 0.0 { 0.55 * ridge } else { -0.45 * ridge };
            }
        }
        mesh.compute_normals();
        let col = MeshCollider::from_mesh(&mesh).expect("cliff mesh collider");

        let hit_pos = Vec3::new(-0.15, 0.0, 0.25);
        let brush_radius = 1.60_f32;
        let ring = CrownSculptor::build_projected_brush_ring(
            hit_pos,
            Vec3::new(0.1, 0.0, 1.0),
            brush_radius,
            Some(&col),
        );

        let n0 = CrownSculptor::estimate_smooth_brush_normal(
            hit_pos,
            Vec3::new(0.1, 0.0, 1.0),
            brush_radius,
            Some(&col),
            None,
        );
        // 64 segmentos exteriores = primeros 128 vértices (inner, outer)
        let ribbon_w = (brush_radius * 0.035).clamp(0.03, 0.09);
        let expected_outer_r = brush_radius + ribbon_w * 0.5;
        let mut outer_pts = Vec::with_capacity(64);
        for i in 0..64 {
            let p_out = ring.positions[i * 2 + 1];
            let rel = p_out - hit_pos;
            let planar = rel - n0 * rel.dot(n0);
            let r_planar = planar.length();
            let err_pct = ((r_planar - expected_outer_r).abs() / expected_outer_r) * 100.0;
            assert!(
                err_pct <= 5.0,
                "Segment {i}: projected ring collapsed/spiked on margin cliff/fold (r={r_planar:.4}, expected={expected_outer_r:.4}, err={err_pct:.2}%)"
            );
            outer_pts.push(p_out);
        }
        // Sin picos dentados bruscos entre vértices adyacentes del anillo
        for i in 0..64 {
            let d = outer_pts[i].distance(outer_pts[(i + 1) % 64]);
            let arc = std::f32::consts::TAU * expected_outer_r / 64.0;
            assert!(
                d <= arc * 1.9,
                "Segment {i}: ring step spiked abnormally (d={d:.4} vs arc={arc:.4})"
            );
        }
    }

    #[test]
    fn test_brushes_auto_repair_and_act_on_folded_polygons() {
        let min_th = 0.50_f32;
        let mut mesh = build_cervical_test_crown(min_th);
        let locked_before: Vec<Vec3> = mesh
            .positions
            .iter()
            .enumerate()
            .filter(|&(i, _)| !mesh.is_external[i])
            .map(|(_, &p)| p)
            .collect();

        // Inyectar pliegue agudo con caras invertidas (`n0·n1 < -0.40`) en la pared exterior (`x > 3.5, z ~ 1.2`)
        let mut fold_vi = None;
        let mut best_d = f32::INFINITY;
        let target_p = Vec3::new(4.5, 0.0, 1.20);
        for (i, &p) in mesh.positions.iter().enumerate() {
            if mesh.is_external[i] {
                let d = p.distance(target_p);
                if d < best_d {
                    best_d = d;
                    fold_vi = Some(i);
                }
            }
        }
        let fvi = fold_vi.expect("fold vertex");
        let adj_tmp = mesh.build_adjacency();
        let nb0 = adj_tmp[fvi][0];
        let nb1 = adj_tmp[fvi][1];
        // Empujar vértice tangencialmente por encima/detrás de sus vecinos para invertir caras (`n0·n1 < -0.40`)
        mesh.positions[fvi] = mesh.positions[nb0].lerp(mesh.positions[nb1], 0.5)
            + (mesh.positions[nb1] - mesh.positions[nb0]) * 1.15
            + Vec3::new(0.18, 0.0, 0.25);
        mesh.compute_normals();

        let count_ext_folds = |m: &TriMeshData| -> usize {
            let mut emap: std::collections::HashMap<(u32, u32), Vec<Vec3>> =
                std::collections::HashMap::new();
            for &[a, b, c] in &m.indices {
                let (ia, ib, ic) = (a as usize, b as usize, c as usize);
                if !(m.is_external[ia] && m.is_external[ib] && m.is_external[ic]) {
                    continue;
                }
                let fnrm = (m.positions[ib] - m.positions[ia])
                    .cross(m.positions[ic] - m.positions[ia])
                    .normalize_or_zero();
                if fnrm.length_squared() < 0.5 {
                    continue;
                }
                for (u, v) in [(a, b), (b, c), (c, a)] {
                    let key = if u < v { (u, v) } else { (v, u) };
                    emap.entry(key).or_default().push(fnrm);
                }
            }
            emap.values()
                .filter(|v| v.len() == 2 && v[0].dot(v[1]) < -0.25)
                .count()
        };

        assert!(
            count_ext_folds(&mesh) >= 1,
            "Test setup must inject at least one folded exterior edge"
        );

        let cache = CrownSculptor::prepare_sculpt_cache(&mesh);
        let center_fold = mesh.positions[fvi];
        CrownSculptor::apply_brush_stroke_cached(
            &mut mesh,
            center_fold,
            SculptMode::Smooth,
            1.6,
            0.12,
            min_th,
            &cache,
        );
        CrownSculptor::apply_brush_stroke_cached(
            &mut mesh,
            center_fold,
            SculptMode::Add,
            1.6,
            0.08,
            min_th,
            &cache,
        );

        let folds_after = count_ext_folds(&mesh);
        assert_eq!(
            folds_after, 0,
            "Brushes must auto-repair and unfold all local creased/inverted exterior edges, left {folds_after}"
        );

        // Verificar que `!is_external` siga en 0.000 mm y que el grosor mínimo se mantenga en la banda superior
        let icol = cache
            .interior_intaglio_collider
            .as_ref()
            .expect("interior intaglio collider");
        let seam = cache.margin_seam_grid.as_ref().expect("margin seam");
        let mut li = 0usize;
        for i in 0..mesh.positions.len() {
            if !mesh.is_external[i] {
                assert_eq!(mesh.positions[i], locked_before[li]);
                li += 1;
            } else if mesh.positions[i].z >= 0.24 && seam.nearest(mesh.positions[i]).0 >= 0.56 {
                let d_fl = mesh.positions[i].distance(icol.project_point(mesh.positions[i]));
                assert!(
                    d_fl >= min_th - 2e-3,
                    "Minimum thickness violated after repair+Add: {d_fl:.4} < {min_th:.4}"
                );
            }
        }
    }
}
