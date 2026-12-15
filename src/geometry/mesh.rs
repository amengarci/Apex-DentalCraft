//! Núcleo de Malla Triangular (`TriMeshData`), I/O STL (`stl_io`), BVH (`parry3d`) y Auditoría CAM.

use glam::Vec3;
use parry3d::math::Vector as PVec;
use parry3d::query::{PointQuery, PointQueryWithLocation, Ray, RayCast};
use parry3d::shape::TriMesh as ParryTriMesh;
use std::collections::{HashMap, HashSet};
use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Read, Write};
use std::path::Path;

#[inline]
pub fn to_pvec(v: Vec3) -> PVec {
    PVec::new(v.x, v.y, v.z)
}

#[inline]
pub fn from_pvec(v: PVec) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

/// Resultado de auditoría CAM previa a fresado / impresión 3D.
#[derive(Debug, Clone, Default)]
pub struct CamAudit {
    pub valid: bool,
    pub watertight: bool,
    pub volume_mm3: f32,
    pub dims_mm: Vec3,
    pub n_vertices: usize,
    pub n_faces: usize,
    pub open_edges: usize,
    pub non_manifold_edges: usize,
    pub flipped_winding_edges: usize,
    pub folded_edges: usize,
}

/// Estructura de malla 3D optimizada para renderizado OpenGL, raycasting BVH y esculpido libre.
#[derive(Debug, Clone, Default)]
pub struct TriMeshData {
    pub positions: Vec<Vec3>,
    pub indices: Vec<[u32; 3]>,
    pub normals: Vec<Vec3>,
    /// `true` para vértices externos editables; `false` para intaglio / anillo marginal sellado.
    pub is_external: Vec<bool>,
    pub thickness_mm: Vec<f32>,
    pub occlusal_clearance_mm: Vec<f32>,
    /// Escalar auxiliar (ej. ángulo de socavado en Módulo 2 o curvatura cervical en Módulo 3).
    pub custom_scalars: Vec<f32>,
    /// Color RGB real por vértice `[0.0 .. 1.0]` cargado desde escaneos `.ply` u `.obj`/`.mtl`.
    /// Vacío (`Vec::new()`) cuando la malla proviene de un `.stl` puro sin información cromática.
    pub vertex_colors: Vec<[f32; 3]>,
}

/// Envoltorio acelerado BVH sobre `parry3d::shape::TriMesh`.
pub struct MeshCollider {
    pub bvh: ParryTriMesh,
}

impl std::fmt::Debug for MeshCollider {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MeshCollider")
            .field("vertices", &self.bvh.vertices().len())
            .field("triangles", &self.bvh.indices().len())
            .finish()
    }
}

impl MeshCollider {
    pub fn from_mesh(mesh: &TriMeshData) -> Option<Self> {
        if mesh.positions.is_empty() || mesh.indices.is_empty() {
            return None;
        }
        let verts: Vec<PVec> = mesh.positions.iter().copied().map(to_pvec).collect();
        let bvh = ParryTriMesh::new(verts, mesh.indices.clone()).ok()?;
        Some(Self { bvh })
    }

    /// Lanza un rayo 3D `(origin, dir)` y devuelve `(distancia_t, punto_impacto)` si impacta la malla.
    pub fn cast_ray(&self, origin: Vec3, dir: Vec3, max_toi: f32) -> Option<(f32, Vec3)> {
        let len = dir.length();
        if len < 1e-7 {
            return None;
        }
        let d = dir / len;
        let ray = Ray::new(to_pvec(origin), to_pvec(d));
        let toi = self.bvh.cast_local_ray(&ray, max_toi, true)?;
        Some((toi, origin + d * toi))
    }

    /// Lanza un rayo 3D y devuelve `(distancia_t, punto_impacto, normal_opuesta_al_rayo)`.
    /// Como `normal · dir <= 0` independientemente del devanado del STL, sobre un rayo `+Z`
    /// la normal del impacto apunta siempre hacia abajo (`-Z`):
    /// - Voladizo del propio muñón (`/`): componente radial positiva (`normal · out_dir > 0`).
    /// - Encía externa / diente vecino (`\`): componente radial negativa (`normal · out_dir < 0`).
    pub fn cast_ray_with_normal(
        &self,
        origin: Vec3,
        dir: Vec3,
        max_toi: f32,
    ) -> Option<(f32, Vec3, Vec3)> {
        let len = dir.length();
        if len < 1e-7 {
            return None;
        }
        let d = dir / len;
        let ray = Ray::new(to_pvec(origin), to_pvec(d));
        let hit = self.bvh.cast_local_ray_and_get_normal(&ray, max_toi, false)?;
        let mut n = from_pvec(hit.normal).normalize_or_zero();
        if n.dot(d) > 0.0 {
            n = -n;
        }
        Some((hit.time_of_impact, origin + d * hit.time_of_impact, n))
    }

    /// Determina exactamente si un punto 3D está dentro de una malla cerrada watertight
    /// mediante paridad de Jordan-Brouwer con 3 rayos no colineales (voto mayoritario,
    /// inmune a socavados, voladizos y rozaduras de aristas).
    pub fn contains_point_closed(&self, point: Vec3) -> bool {
        let dirs = [
            Vec3::new(0.031, 0.019, 1.0).normalize(),
            Vec3::new(1.0, 0.043, 0.057).normalize(),
            Vec3::new(-0.491, 0.870, 0.041).normalize(),
        ];
        let mut inside_votes = 0usize;
        for d in dirs {
            let mut crossings = 0usize;
            let mut cur_orig = point;
            let mut rem = 45.0_f32;
            for _ in 0..12 {
                let ray = Ray::new(to_pvec(cur_orig), to_pvec(d));
                if let Some(toi) = self.bvh.cast_local_ray(&ray, rem, false) {
                    crossings += 1;
                    let step = toi + 5e-4;
                    if step >= rem {
                        break;
                    }
                    cur_orig += d * step;
                    rem -= step;
                } else {
                    break;
                }
            }
            if crossings % 2 == 1 {
                inside_votes += 1;
            }
        }
        inside_votes >= 2
    }

    /// Proyecta un punto 3D arbitrario al punto exacto más cercano sobre la superficie triangular.
    pub fn project_point(&self, point: Vec3) -> Vec3 {
        let proj = self.bvh.project_local_point(to_pvec(point), false);
        from_pvec(proj.point)
    }

    /// Devuelve `(punto_más_cercano, distancia_euclídea)` hacia la malla.
    #[allow(dead_code)]
    pub fn closest_point_and_dist(&self, point: Vec3) -> (Vec3, f32) {
        let closest = self.project_point(point);
        (closest, closest.distance(point))
    }

    /// Devuelve `(punto_más_cercano, distancia_euclídea, normal_geométrica_triángulo)`.
    pub fn closest_point_dist_and_tri_normal(&self, point: Vec3) -> (Vec3, f32, Vec3) {
        let (proj, (tri_idx, _)) = self.bvh.project_local_point_and_get_location(to_pvec(point), false);
        let closest = from_pvec(proj.point);
        let tri = self.bvh.triangle(tri_idx);
        let n = (tri.b - tri.a).cross(tri.c - tri.a);
        (closest, closest.distance(point), from_pvec(n).normalize_or_zero())
    }
}

impl TriMeshData {
    pub fn new(positions: Vec<Vec3>, indices: Vec<[u32; 3]>) -> Self {
        let n = positions.len();
        let mut m = Self {
            positions,
            indices,
            normals: vec![Vec3::Z; n],
            is_external: vec![true; n],
            thickness_mm: Vec::new(),
            occlusal_clearance_mm: Vec::new(),
            custom_scalars: Vec::new(),
            vertex_colors: Vec::new(),
        };
        m.compute_normals();
        m
    }

    #[inline]
    pub fn has_vertex_colors(&self) -> bool {
        !self.positions.is_empty() && self.vertex_colors.len() == self.positions.len()
    }

    pub fn is_empty(&self) -> bool {
        self.positions.is_empty() || self.indices.is_empty()
    }

    pub fn bounds(&self) -> (Vec3, Vec3) {
        if self.positions.is_empty() {
            return (Vec3::ZERO, Vec3::ZERO);
        }
        let mut min_v = Vec3::splat(f32::INFINITY);
        let mut max_v = Vec3::splat(f32::NEG_INFINITY);
        for &p in &self.positions {
            min_v = min_v.min(p);
            max_v = max_v.max(p);
        }
        (min_v, max_v)
    }

    pub fn center(&self) -> Vec3 {
        let (mn, mx) = self.bounds();
        0.5 * (mn + mx)
    }

    #[allow(dead_code)]
    pub fn radius(&self) -> f32 {
        let (mn, mx) = self.bounds();
        0.5 * (mx - mn).length().max(1.0)
    }

    /// Recalcula normales suaves ponderadas por área triangular.
    pub fn compute_normals(&mut self) {
        let n = self.positions.len();
        let mut acc = vec![Vec3::ZERO; n];
        for &[i0, i1, i2] in &self.indices {
            let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
            if a >= n || b >= n || c >= n {
                continue;
            }
            let e1 = self.positions[b] - self.positions[a];
            let e2 = self.positions[c] - self.positions[a];
            let fn_area = e1.cross(e2);
            acc[a] += fn_area;
            acc[b] += fn_area;
            acc[c] += fn_area;
        }
        self.normals = acc
            .into_iter()
            .map(|v| {
                let len = v.length();
                if len > 1e-8 { v / len } else { Vec3::Z }
            })
            .collect();
    }

    /// Invierte la orientación de todos los triángulos y recalcula normales.
    pub fn flip_faces(&mut self) {
        for tri in &mut self.indices {
            tri.swap(1, 2);
        }
        self.compute_normals();
    }

    /// Verifica el volumen con signo y corrige orientación si las caras de un sólido cerrado apuntan hacia adentro.
    pub fn ensure_outward_winding_if_closed(&mut self) {
        let vol = self.signed_volume();
        if vol < -1e-4 {
            self.flip_faces();
        }
    }

    /// Volumen con signo usando suma tetraédrica exacta ($\frac{1}{6}\sum v_0 \cdot (v_1 \times v_2)$).
    pub fn signed_volume(&self) -> f32 {
        let n = self.positions.len();
        let mut vol6 = 0.0_f64;
        for &[i0, i1, i2] in &self.indices {
            let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
            if a >= n || b >= n || c >= n {
                continue;
            }
            let p0 = self.positions[a].as_dvec3();
            let p1 = self.positions[b].as_dvec3();
            let p2 = self.positions[c].as_dvec3();
            vol6 += p0.dot(p1.cross(p2));
        }
        (vol6 / 6.0) as f32
    }

    /// Construye la lista de adyacencia topológica 1-anillo (operador paraguas).
    pub fn build_adjacency(&self) -> Vec<Vec<usize>> {
        let n = self.positions.len();
        let mut sets: Vec<HashSet<usize>> = vec![HashSet::new(); n];
        for &[i0, i1, i2] in &self.indices {
            let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
            if a >= n || b >= n || c >= n {
                continue;
            }
            sets[a].insert(b);
            sets[a].insert(c);
            sets[b].insert(a);
            sets[b].insert(c);
            sets[c].insert(a);
            sets[c].insert(b);
        }
        sets.into_iter().map(|s| s.into_iter().collect()).collect()
    }

    /// Suelda vértices duplicados dentro de `tol` mm y descarta triángulos degenerados.
    pub fn weld_vertices(&self, tol: f32) -> Self {
        let inv_tol = 1.0 / tol.max(1e-6);
        let has_cols = self.has_vertex_colors();
        let mut map: HashMap<(i64, i64, i64), u32> = HashMap::with_capacity(self.positions.len());
        let mut new_pos: Vec<Vec3> = Vec::with_capacity(self.positions.len());
        let mut remap: Vec<u32> = Vec::with_capacity(self.positions.len());
        let mut new_ext: Vec<bool> = Vec::with_capacity(self.positions.len());
        let mut col_sum: Vec<[f32; 3]> = if has_cols {
            Vec::with_capacity(self.positions.len())
        } else {
            Vec::new()
        };
        let mut col_cnt: Vec<u32> = if has_cols {
            Vec::with_capacity(self.positions.len())
        } else {
            Vec::new()
        };

        for (i, &p) in self.positions.iter().enumerate() {
            let key = (
                (p.x * inv_tol).round() as i64,
                (p.y * inv_tol).round() as i64,
                (p.z * inv_tol).round() as i64,
            );
            let new_idx = *map.entry(key).or_insert_with(|| {
                let id = new_pos.len() as u32;
                new_pos.push(p);
                new_ext.push(self.is_external.get(i).copied().unwrap_or(true));
                if has_cols {
                    col_sum.push([0.0, 0.0, 0.0]);
                    col_cnt.push(0);
                }
                id
            });
            if has_cols {
                let c = self.vertex_colors[i];
                let slot = &mut col_sum[new_idx as usize];
                slot[0] += c[0];
                slot[1] += c[1];
                slot[2] += c[2];
                col_cnt[new_idx as usize] += 1;
            }
            remap.push(new_idx);
        }

        let mut new_indices = Vec::with_capacity(self.indices.len());
        let mut seen_tris: HashSet<(u32, u32, u32)> = HashSet::with_capacity(self.indices.len());
        for &[i0, i1, i2] in &self.indices {
            let a = remap[i0 as usize];
            let b = remap[i1 as usize];
            let c = remap[i2 as usize];
            if a == b || b == c || c == a {
                continue;
            }
            // Descartar triángulos de área casi nula
            let e1 = new_pos[b as usize] - new_pos[a as usize];
            let e2 = new_pos[c as usize] - new_pos[a as usize];
            if e1.cross(e2).length_squared() < 1e-12 {
                continue;
            }
            let mut sorted = [a, b, c];
            sorted.sort_unstable();
            if seen_tris.insert((sorted[0], sorted[1], sorted[2])) {
                new_indices.push([a, b, c]);
            }
        }

        let mut out = TriMeshData::new(new_pos, new_indices);
        out.is_external = new_ext;
        if has_cols {
            out.vertex_colors = col_sum
                .into_iter()
                .zip(col_cnt)
                .map(|(s, c)| {
                    let inv = 1.0 / (c.max(1) as f32);
                    [
                        (s[0] * inv).clamp(0.0, 1.0),
                        (s[1] * inv).clamp(0.0, 1.0),
                        (s[2] * inv).clamp(0.0, 1.0),
                    ]
                })
                .collect();
        }
        out
    }

    /// Suelda vértices duplicados al cargar STL preservando 100% la integridad watertight
    /// (nunca borra triángulos válidos delgados en el margen o bisel que dejarían micro-huecos).
    pub fn weld_vertices_preserve_watertight(&self, tol: f32) -> Self {
        let inv_tol = 1.0 / tol.max(1e-6);
        let has_cols = self.has_vertex_colors();
        let mut map: HashMap<(i64, i64, i64), u32> = HashMap::with_capacity(self.positions.len());
        let mut new_pos: Vec<Vec3> = Vec::with_capacity(self.positions.len());
        let mut remap: Vec<u32> = Vec::with_capacity(self.positions.len());
        let mut new_ext: Vec<bool> = Vec::with_capacity(self.positions.len());
        let mut col_sum: Vec<[f32; 3]> = if has_cols {
            Vec::with_capacity(self.positions.len())
        } else {
            Vec::new()
        };
        let mut col_cnt: Vec<u32> = if has_cols {
            Vec::with_capacity(self.positions.len())
        } else {
            Vec::new()
        };

        for (i, &p) in self.positions.iter().enumerate() {
            let key = (
                (p.x * inv_tol).round() as i64,
                (p.y * inv_tol).round() as i64,
                (p.z * inv_tol).round() as i64,
            );
            let new_idx = *map.entry(key).or_insert_with(|| {
                let id = new_pos.len() as u32;
                new_pos.push(p);
                new_ext.push(self.is_external.get(i).copied().unwrap_or(true));
                if has_cols {
                    col_sum.push([0.0, 0.0, 0.0]);
                    col_cnt.push(0);
                }
                id
            });
            if has_cols {
                let c = self.vertex_colors[i];
                let slot = &mut col_sum[new_idx as usize];
                slot[0] += c[0];
                slot[1] += c[1];
                slot[2] += c[2];
                col_cnt[new_idx as usize] += 1;
            }
            remap.push(new_idx);
        }

        let mut new_indices = Vec::with_capacity(self.indices.len());
        let mut seen_tris: HashSet<(u32, u32, u32)> = HashSet::with_capacity(self.indices.len());
        for &[i0, i1, i2] in &self.indices {
            let a = remap[i0 as usize];
            let b = remap[i1 as usize];
            let c = remap[i2 as usize];
            if a == b || b == c || c == a {
                continue;
            }
            let mut sorted = [a, b, c];
            sorted.sort_unstable();
            if seen_tris.insert((sorted[0], sorted[1], sorted[2])) {
                new_indices.push([a, b, c]);
            }
        }

        let mut out = TriMeshData::new(new_pos, new_indices);
        out.is_external = new_ext;
        if has_cols {
            out.vertex_colors = col_sum
                .into_iter()
                .zip(col_cnt)
                .map(|(s, c)| {
                    let inv = 1.0 / (c.max(1) as f32);
                    [
                        (s[0] * inv).clamp(0.0, 1.0),
                        (s[1] * inv).clamp(0.0, 1.0),
                        (s[2] * inv).clamp(0.0, 1.0),
                    ]
                })
                .collect();
        }
        out
    }

    /// Elimina vértices huérfanos no referenciados por ningún triángulo y renumera índices.
    pub fn compact_unreferenced_vertices(&self) -> Self {
        let n = self.positions.len();
        let mut used = vec![false; n];
        for &[a, b, c] in &self.indices {
            if let Some(u) = used.get_mut(a as usize) {
                *u = true;
            }
            if let Some(u) = used.get_mut(b as usize) {
                *u = true;
            }
            if let Some(u) = used.get_mut(c as usize) {
                *u = true;
            }
        }
        if used.iter().all(|&u| u) {
            return self.clone();
        }
        let has_scalars = self.custom_scalars.len() == n;
        let has_cols = self.vertex_colors.len() == n;
        let mut new_pos = Vec::with_capacity(n);
        let mut new_ext = Vec::with_capacity(n);
        let mut new_scalars = if has_scalars { Vec::with_capacity(n) } else { Vec::new() };
        let mut new_cols = if has_cols { Vec::with_capacity(n) } else { Vec::new() };
        let mut remap = vec![u32::MAX; n];
        for i in 0..n {
            if used[i] {
                let id = new_pos.len() as u32;
                remap[i] = id;
                new_pos.push(self.positions[i]);
                new_ext.push(self.is_external.get(i).copied().unwrap_or(true));
                if has_scalars {
                    new_scalars.push(self.custom_scalars[i]);
                }
                if has_cols {
                    new_cols.push(self.vertex_colors[i]);
                }
            }
        }
        let mut new_indices = Vec::with_capacity(self.indices.len());
        for &[a, b, c] in &self.indices {
            let ra = remap[a as usize];
            let rb = remap[b as usize];
            let rc = remap[c as usize];
            if ra != u32::MAX && rb != u32::MAX && rc != u32::MAX {
                new_indices.push([ra, rb, rc]);
            }
        }
        let mut out = TriMeshData::new(new_pos, new_indices);
        out.is_external = new_ext;
        out.custom_scalars = new_scalars;
        out.vertex_colors = new_cols;
        out
    }

    /// Calcula el grosor real de pared (mm) de cualquier malla STL individual (ej. corona aislada)
    /// lanzando rayos internos desde cada vértice a lo largo de `-normal` sobre su propio BVH `parry3d`.
    /// Devuelve `(min_mm, avg_mm, max_mm)` y rellena `self.thickness_mm`.
    pub fn compute_self_wall_thickness(&mut self) -> (f32, f32, f32) {
        let n = self.positions.len();
        if n == 0 || self.indices.is_empty() {
            self.thickness_mm.clear();
            return (0.0, 0.0, 0.0);
        }
        if self.normals.len() != n {
            self.compute_normals();
        }
        let Some(col) = MeshCollider::from_mesh(self) else {
            self.thickness_mm = vec![1.0; n];
            return (1.0, 1.0, 1.0);
        };
        let eval_vertex = |i: usize, col_ref: &MeshCollider| -> Option<f32> {
            let p = self.positions[i];
            let nrm = self.normals[i].normalize_or_zero();
            if nrm.length_squared() < 0.25 {
                return None;
            }
            let dir = -nrm;
            let orig = p + dir * 0.025;
            let mut best = f32::INFINITY;
            // Rayo directo + 4 rayos cónicos de respaldo (±12°) para capturar espesor real en bordes
            let ray = Ray::new(to_pvec(orig), to_pvec(dir));
            if let Some(toi) = col_ref.bvh.cast_local_ray(&ray, 10.0, false) {
                best = best.min(toi + 0.025);
            }
            let (t1, t2, _) = build_orthonormal_basis(dir);
            for (a, b) in [(0.18_f32, 0.0), (-0.18, 0.0), (0.0, 0.18), (0.0, -0.18)] {
                let d_alt = (dir + t1 * a + t2 * b).normalize_or_zero();
                let r_alt = Ray::new(to_pvec(p + d_alt * 0.025), to_pvec(d_alt));
                if let Some(toi) = col_ref.bvh.cast_local_ray(&r_alt, 10.0, false) {
                    let est = (toi + 0.025) * 0.98;
                    if est < best {
                        best = est;
                    }
                }
            }
            Some(if best.is_finite() {
                best.clamp(0.0, 3.0)
            } else {
                2.0
            })
        };

        let mut thick = vec![f32::NAN; n];
        let n_threads = crate::render::gl_renderer::effective_accel_threads();
        if n_threads > 1 && n >= 512 {
            let chunk_len = n.div_ceil(n_threads).max(1);
            let col_ref = &col;
            let eval_ref = &eval_vertex;
            std::thread::scope(|s| {
                for (ci, chunk) in thick.chunks_mut(chunk_len).enumerate() {
                    let base = ci * chunk_len;
                    s.spawn(move || {
                        for (k, slot) in chunk.iter_mut().enumerate() {
                            if let Some(v) = eval_ref(base + k, col_ref) {
                                *slot = v;
                            }
                        }
                    });
                }
            });
        } else {
            for (i, slot) in thick.iter_mut().enumerate() {
                if let Some(v) = eval_vertex(i, &col) {
                    *slot = v;
                }
            }
        }

        let mut min_t = f32::INFINITY;
        let mut max_t = 0.0_f32;
        let mut sum_t = 0.0_f64;
        let mut cnt = 0usize;
        for slot in &mut thick {
            if slot.is_finite() {
                let val = *slot;
                if val > 0.04 {
                    min_t = min_t.min(val);
                    max_t = max_t.max(val);
                    sum_t += val as f64;
                    cnt += 1;
                }
            } else {
                *slot = 1.5;
            }
        }
        self.thickness_mm = thick;
        if cnt == 0 {
            (0.0, 0.0, 0.0)
        } else {
            (min_t, (sum_t / cnt as f64) as f32, max_t)
        }
    }

    /// Calcula la distancia exacta (mm) de cada vértice hacia otra malla (ej. Corona vs Antagonista
    /// o Corona vs Modelo/Muñón) rellenando `occlusal_clearance_mm` o `thickness_mm`.
    pub fn compute_distance_to_mesh(&mut self, other: &TriMeshData, store_as_occlusal: bool) -> (f32, f32, f32) {
        let n = self.positions.len();
        if n == 0 || other.is_empty() {
            return (0.0, 0.0, 0.0);
        }
        let Some(other_col) = MeshCollider::from_mesh(other) else {
            return (0.0, 0.0, 0.0);
        };
        let mut vals = vec![2.5_f32; n];
        let mut min_d = f32::INFINITY;
        let mut max_d = 0.0_f32;
        let mut sum_d = 0.0_f64;
        for i in 0..n {
            let p = self.positions[i];
            let (_, d) = other_col.closest_point_and_dist(p);
            vals[i] = d;
            min_d = min_d.min(d);
            max_d = max_d.max(d);
            sum_d += d as f64;
        }
        if store_as_occlusal {
            self.occlusal_clearance_mm = vals;
        } else {
            self.thickness_mm = vals;
        }
        (min_d, (sum_d / n as f64) as f32, max_d)
    }

    /// Subdivisión uniforme 1-a-4 (midpoint + ligera relajación Loop) para evitar triángulos gruesos al esculpir.
    pub fn subdivide_uniform(&self) -> Self {
        let mut new_pos = self.positions.clone();
        let has_cols = self.has_vertex_colors();
        let mut new_cols = if has_cols {
            self.vertex_colors.clone()
        } else {
            Vec::new()
        };
        let mut new_ext = if self.is_external.len() == self.positions.len() {
            self.is_external.clone()
        } else {
            vec![true; self.positions.len()]
        };
        let mut edge_mid: HashMap<(u32, u32), u32> = HashMap::new();
        let mut new_tris = Vec::with_capacity(self.indices.len() * 4);

        let mut get_mid = |u: u32,
                           v: u32,
                           pos: &mut Vec<Vec3>,
                           ext: &mut Vec<bool>,
                           cols: &mut Vec<[f32; 3]>|
         -> u32 {
            let key = if u < v { (u, v) } else { (v, u) };
            *edge_mid.entry(key).or_insert_with(|| {
                let id = pos.len() as u32;
                pos.push(0.5 * (pos[u as usize] + pos[v as usize]));
                ext.push(ext[u as usize] && ext[v as usize]);
                if has_cols {
                    let cu = cols[u as usize];
                    let cv = cols[v as usize];
                    cols.push([0.5 * (cu[0] + cv[0]), 0.5 * (cu[1] + cv[1]), 0.5 * (cu[2] + cv[2])]);
                }
                id
            })
        };

        for &[a, b, c] in &self.indices {
            let ab = get_mid(a, b, &mut new_pos, &mut new_ext, &mut new_cols);
            let bc = get_mid(b, c, &mut new_pos, &mut new_ext, &mut new_cols);
            let ca = get_mid(c, a, &mut new_pos, &mut new_ext, &mut new_cols);
            new_tris.push([a, ab, ca]);
            new_tris.push([b, bc, ab]);
            new_tris.push([c, ca, bc]);
            new_tris.push([ab, bc, ca]);
        }

        let mut out = TriMeshData::new(new_pos, new_tris);
        out.is_external = new_ext;
        out.vertex_colors = new_cols;
        // 1 pasada suave Taubin sobre toda la malla subdividida para redondear facetas planas
        let adj = out.build_adjacency();
        let n = out.positions.len();
        let mut tmp = out.positions.clone();
        for i in 0..n {
            if !adj[i].is_empty() {
                let avg: Vec3 = adj[i].iter().map(|&j| out.positions[j]).sum::<Vec3>()
                    / adj[i].len() as f32;
                tmp[i] = out.positions[i] + 0.35 * (avg - out.positions[i]);
            }
        }
        for i in 0..n {
            if !adj[i].is_empty() {
                let avg: Vec3 = adj[i].iter().map(|&j| tmp[j]).sum::<Vec3>()
                    / adj[i].len() as f32;
                out.positions[i] = tmp[i] - 0.36 * (avg - tmp[i]);
            }
        }
        out.compute_normals();
        out
    }

    /// Asegura una densidad mínima de vértices para esculpido / Morphing fluido.
    pub fn ensure_sculpt_density(&self, min_vertices: usize) -> Self {
        let mut out = self.weld_vertices(1e-4);
        let mut passes = 0;
        while out.positions.len() < min_vertices && out.positions.len() > 0 && passes < 2 {
            out = out.subdivide_uniform();
            passes += 1;
        }
        out
    }

    /// Combina otra malla en esta misma instancia (útil para construir gizmos 3D).
    pub fn merge_in_place(&mut self, other: &TriMeshData) {
        let orig_len = self.positions.len();
        let offset = orig_len as u32;
        let self_col = self.vertex_colors.len() == orig_len && orig_len > 0;
        let other_col = other.has_vertex_colors();
        if self_col || other_col {
            if !self_col {
                self.vertex_colors.resize(orig_len, [0.92, 0.88, 0.80]);
            }
            if other_col {
                self.vertex_colors.extend_from_slice(&other.vertex_colors);
            } else {
                self.vertex_colors
                    .extend(std::iter::repeat([0.92, 0.88, 0.80]).take(other.positions.len()));
            }
        }
        self.positions.extend_from_slice(&other.positions);
        self.normals.extend_from_slice(&other.normals);
        if other.is_external.len() == other.positions.len() {
            self.is_external.extend_from_slice(&other.is_external);
        } else {
            self.is_external.extend(std::iter::repeat(true).take(other.positions.len()));
        }
        for &[a, b, c] in &other.indices {
            self.indices.push([a + offset, b + offset, c + offset]);
        }
    }

    /// Auditoría geométrica CAM (verifica condición watertight 2-manifold exacta, pliegues y volumen).
    pub fn inspect_cam(&self) -> CamAudit {
        if self.is_empty() {
            return CamAudit::default();
        }
        let n_v = self.positions.len();
        let mut face_normals: Vec<Vec3> = Vec::with_capacity(self.indices.len());
        let mut edge_faces: HashMap<(u32, u32), Vec<(usize, bool)>> =
            HashMap::with_capacity(self.indices.len() * 3);

        for (fi, &[a, b, c]) in self.indices.iter().enumerate() {
            let fnrm = if (a as usize) < n_v && (b as usize) < n_v && (c as usize) < n_v {
                (self.positions[b as usize] - self.positions[a as usize])
                    .cross(self.positions[c as usize] - self.positions[a as usize])
                    .normalize_or_zero()
            } else {
                Vec3::ZERO
            };
            face_normals.push(fnrm);
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let (key, dir) = if u < v { ((u, v), true) } else { ((v, u), false) };
                edge_faces.entry(key).or_default().push((fi, dir));
            }
        }

        let mut open_edges = 0usize;
        let mut non_manifold_edges = 0usize;
        let mut flipped_winding_edges = 0usize;
        let mut folded_edges = 0usize;

        for list in edge_faces.values() {
            match list.len() {
                1 => open_edges += 1,
                2 => {
                    if list[0].1 == list[1].1 {
                        flipped_winding_edges += 1;
                    }
                    let n1 = face_normals[list[0].0];
                    let n2 = face_normals[list[1].0];
                    // Pliegue/rendija real (< 15° entre caras adyacentes; no marca falsamente biseles marginales limpios de 25°-45°)
                    if n1.length_squared() > 0.5 && n2.length_squared() > 0.5 && n1.dot(n2) < -0.965 {
                        folded_edges += 1;
                    }
                }
                _ => non_manifold_edges += 1,
            }
        }
        let watertight =
            open_edges == 0 && non_manifold_edges == 0 && flipped_winding_edges == 0 && !self.indices.is_empty();
        let (mn, mx) = self.bounds();
        let dims = mx - mn;
        let vol = self.signed_volume().abs();

        CamAudit {
            valid: true,
            watertight,
            volume_mm3: vol,
            dims_mm: dims,
            n_vertices: self.positions.len(),
            n_faces: self.indices.len(),
            open_edges,
            non_manifold_edges,
            flipped_winding_edges,
            folded_edges,
        }
    }

    // ======================================================================
    // Carga y Exportación Multi-Formato (STL Binario/ASCII, OBJ, PLY, OFF/EOFF)
    // ======================================================================

    /// Aplica una transformación afín 4×4 en espacio 3D a todos los vértices y recalcula normales.
    /// Si el determinante es negativo (reflexión), invierte automáticamente las caras.
    pub fn transform_mat4(&mut self, mat: glam::Mat4) {
        if self.positions.is_empty() {
            return;
        }
        for p in &mut self.positions {
            *p = mat.transform_point3(*p);
        }
        if mat.determinant() < 0.0 {
            self.flip_faces();
        } else {
            self.compute_normals();
        }
    }

    pub fn load_from_path(path: &Path) -> Result<Self, String> {
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_lowercase();
        match ext.as_str() {
            "stl" => Self::load_stl(path),
            "obj" => Self::load_obj(path),
            "ply" => Self::load_ply(path),
            "eoff" | "off" => Self::load_off_eoff(path),
            _ => Self::load_stl(path).or_else(|_| Self::load_off_eoff(path)),
        }
    }

    pub fn load_stl(path: &Path) -> Result<Self, String> {
        let file = File::open(path).map_err(|e| format!("No se pudo abrir {:?}: {}", path, e))?;
        let mut reader = BufReader::new(file);
        let indexed = stl_io::read_stl(&mut reader)
            .map_err(|e| format!("Error al leer STL {:?}: {}", path, e))?;

        let positions: Vec<Vec3> = indexed
            .vertices
            .iter()
            .map(|v| Vec3::new(v[0], v[1], v[2]))
            .collect();
        let indices: Vec<[u32; 3]> = indexed
            .faces
            .iter()
            .map(|f| [f.vertices[0] as u32, f.vertices[1] as u32, f.vertices[2] as u32])
            .collect();

        let raw = TriMeshData::new(positions, indices);
        Ok(raw.weld_vertices_preserve_watertight(1e-5))
    }

    pub fn save_stl_binary(&self, path: &Path) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let file = File::create(path).map_err(|e| format!("No se pudo crear {:?}: {}", path, e))?;
        let mut writer = BufWriter::new(file);
        let n = self.positions.len();
        let mut tris = Vec::with_capacity(self.indices.len());
        for &[i0, i1, i2] in &self.indices {
            let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
            if a >= n || b >= n || c >= n {
                continue;
            }
            let p0 = self.positions[a];
            let p1 = self.positions[b];
            let p2 = self.positions[c];
            let fnrm = (p1 - p0).cross(p2 - p0).normalize_or_zero();
            tris.push(stl_io::Triangle {
                normal: stl_io::Normal::new([fnrm.x, fnrm.y, fnrm.z]),
                vertices: [
                    stl_io::Vertex::new([p0.x, p0.y, p0.z]),
                    stl_io::Vertex::new([p1.x, p1.y, p1.z]),
                    stl_io::Vertex::new([p2.x, p2.y, p2.z]),
                ],
            });
        }
        stl_io::write_stl(&mut writer, tris.iter())
            .map_err(|e| format!("Error al escribir STL binario {:?}: {}", path, e))
    }

    pub fn save_stl_ascii(&self, path: &Path) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let file = File::create(path).map_err(|e| format!("No se pudo crear {:?}: {}", path, e))?;
        let mut w = BufWriter::new(file);
        writeln!(w, "solid ApexDentalCraft").map_err(|e| e.to_string())?;
        let n = self.positions.len();
        for &[i0, i1, i2] in &self.indices {
            let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
            if a >= n || b >= n || c >= n {
                continue;
            }
            let p0 = self.positions[a];
            let p1 = self.positions[b];
            let p2 = self.positions[c];
            let fnrm = (p1 - p0).cross(p2 - p0).normalize_or_zero();
            writeln!(w, "  facet normal {:.6} {:.6} {:.6}", fnrm.x, fnrm.y, fnrm.z)
                .map_err(|e| e.to_string())?;
            writeln!(w, "    outer loop").map_err(|e| e.to_string())?;
            writeln!(w, "      vertex {:.6} {:.6} {:.6}", p0.x, p0.y, p0.z).map_err(|e| e.to_string())?;
            writeln!(w, "      vertex {:.6} {:.6} {:.6}", p1.x, p1.y, p1.z).map_err(|e| e.to_string())?;
            writeln!(w, "      vertex {:.6} {:.6} {:.6}", p2.x, p2.y, p2.z).map_err(|e| e.to_string())?;
            writeln!(w, "    endloop").map_err(|e| e.to_string())?;
            writeln!(w, "  endfacet").map_err(|e| e.to_string())?;
        }
        writeln!(w, "endsolid ApexDentalCraft").map_err(|e| e.to_string())
    }

    pub fn save_obj(&self, path: &Path) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let file = File::create(path).map_err(|e| e.to_string())?;
        let mut w = BufWriter::new(file);
        writeln!(w, "# Apex DentalCraft Wavefront OBJ Export").map_err(|e| e.to_string())?;
        if self.has_vertex_colors() {
            for (p, c) in self.positions.iter().zip(&self.vertex_colors) {
                writeln!(
                    w,
                    "v {:.6} {:.6} {:.6} {:.4} {:.4} {:.4}",
                    p.x,
                    p.y,
                    p.z,
                    c[0].clamp(0.0, 1.0),
                    c[1].clamp(0.0, 1.0),
                    c[2].clamp(0.0, 1.0)
                )
                .map_err(|e| e.to_string())?;
            }
        } else {
            for p in &self.positions {
                writeln!(w, "v {:.6} {:.6} {:.6}", p.x, p.y, p.z).map_err(|e| e.to_string())?;
            }
        }
        for &[a, b, c] in &self.indices {
            writeln!(w, "f {} {} {}", a + 1, b + 1, c + 1).map_err(|e| e.to_string())?;
        }
        Ok(())
    }

    pub fn load_obj(path: &Path) -> Result<Self, String> {
        let file = File::open(path).map_err(|e| format!("No se pudo abrir OBJ {:?}: {}", path, e))?;
        let reader = BufReader::new(file);
        let parent_dir = path.parent();

        let mut positions: Vec<Vec3> = Vec::new();
        let mut inline_vcols: Vec<Option<[f32; 3]>> = Vec::new();
        let mut mrgb_cols: Vec<[f32; 3]> = Vec::new();
        let mut texcoords: Vec<[f32; 2]> = Vec::new();
        let mut indices: Vec<[u32; 3]> = Vec::new();
        let mut face_corner_cols: Vec<Option<[f32; 3]>> = Vec::new(); // 3 entries per triangle when MTL/texture used

        // Material table: name -> (Kd_rgb, optional decoded RGBA image (w, h, rgba_bytes))
        let mut materials: HashMap<String, ([f32; 3], Option<(u32, u32, Vec<u8>)>)> = HashMap::new();
        let mut current_mtl: Option<String> = None;

        let parse_mtl_file = |mtl_path: &Path,
                              out_mats: &mut HashMap<String, ([f32; 3], Option<(u32, u32, Vec<u8>)>)>| {
            let Ok(mf) = File::open(mtl_path) else {
                return;
            };
            let mtl_dir = mtl_path.parent();
            let mreader = BufReader::new(mf);
            let mut active_name: Option<String> = None;
            let mut cur_kd = [0.92_f32, 0.88, 0.82];
            let mut cur_tex: Option<(u32, u32, Vec<u8>)> = None;

            let flush_mat = |name_opt: &mut Option<String>,
                             kd: [f32; 3],
                             tex: &mut Option<(u32, u32, Vec<u8>)>,
                             map: &mut HashMap<String, ([f32; 3], Option<(u32, u32, Vec<u8>)>)>| {
                if let Some(nm) = name_opt.take() {
                    map.insert(nm, (kd, tex.take()));
                }
            };

            for mline in mreader.lines().map_while(Result::ok) {
                let mt = mline.trim();
                if mt.is_empty() || mt.starts_with('#') {
                    continue;
                }
                if let Some(rest) = mt.strip_prefix("newmtl ") {
                    flush_mat(&mut active_name, cur_kd, &mut cur_tex, out_mats);
                    active_name = Some(rest.trim().to_string());
                    cur_kd = [0.92, 0.88, 0.82];
                    cur_tex = None;
                } else if let Some(rest) = mt.strip_prefix("Kd ") {
                    let vals: Vec<f32> = rest
                        .split_whitespace()
                        .filter_map(|s| s.parse::<f32>().ok())
                        .collect();
                    if vals.len() >= 3 {
                        let scale = if vals[0].max(vals[1]).max(vals[2]) > 1.001 {
                            1.0 / 255.0
                        } else {
                            1.0
                        };
                        cur_kd = [
                            (vals[0] * scale).clamp(0.0, 1.0),
                            (vals[1] * scale).clamp(0.0, 1.0),
                            (vals[2] * scale).clamp(0.0, 1.0),
                        ];
                    }
                } else if let Some(rest) = mt.strip_prefix("map_Kd ") {
                    // Tomar el último token/ruta (puede haber opciones `-s` / `-o` previas)
                    let tex_rel = rest
                        .split_whitespace()
                        .last()
                        .unwrap_or(rest.trim())
                        .trim_matches('"');
                    if let Some(dir) = mtl_dir {
                        let tex_path = dir.join(tex_rel);
                        if let Ok(bytes) = std::fs::read(&tex_path) {
                            if let Ok(icon) = eframe::icon_data::from_png_bytes(&bytes) {
                                if icon.width > 0 && icon.height > 0 {
                                    cur_tex = Some((icon.width, icon.height, icon.rgba));
                                }
                            }
                        }
                    }
                }
            }
            flush_mat(&mut active_name, cur_kd, &mut cur_tex, out_mats);
        };

        let sample_tex_rgb = |tex: &(u32, u32, Vec<u8>), uv: [f32; 2], kd: [f32; 3]| -> [f32; 3] {
            let (w, h, ref rgba) = *tex;
            if w == 0 || h == 0 || rgba.len() < (w as usize) * (h as usize) * 4 {
                return kd;
            }
            let u = uv[0].rem_euclid(1.0);
            let v = 1.0 - uv[1].rem_euclid(1.0); // OBJ v=0 es abajo, imagen y=0 es arriba
            let x = ((u * (w as f32 - 1.0)).round() as u32).min(w - 1) as usize;
            let y = ((v * (h as f32 - 1.0)).round() as u32).min(h - 1) as usize;
            let off = (y * (w as usize) + x) * 4;
            [
                (rgba[off] as f32 / 255.0) * kd[0].max(0.05),
                (rgba[off + 1] as f32 / 255.0) * kd[1].max(0.05),
                (rgba[off + 2] as f32 / 255.0) * kd[2].max(0.05),
            ]
        };

        for line in reader.lines().map_while(Result::ok) {
            let trimmed = line.trim();
            if let Some(hex_str) = trimmed.strip_prefix("#MRGB ") {
                let clean_hex = hex_str.trim();
                let mut cur = 0usize;
                while cur + 8 <= clean_hex.len() {
                    let chunk = &clean_hex[cur..cur + 8];
                    if let (Ok(r), Ok(g), Ok(b)) = (
                        u8::from_str_radix(&chunk[2..4], 16),
                        u8::from_str_radix(&chunk[4..6], 16),
                        u8::from_str_radix(&chunk[6..8], 16),
                    ) {
                        mrgb_cols.push([r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0]);
                    }
                    cur += 8;
                }
                continue;
            }
            if trimmed.is_empty() || trimmed.starts_with('#') {
                continue;
            }
            if let Some(rest) = trimmed.strip_prefix("mtllib ") {
                if let Some(dir) = parent_dir {
                    let mtl_rel = rest.trim().trim_matches('"');
                    let candidate = dir.join(mtl_rel);
                    if candidate.exists() {
                        parse_mtl_file(&candidate, &mut materials);
                    }
                }
            } else if let Some(rest) = trimmed.strip_prefix("usemtl ") {
                current_mtl = Some(rest.trim().to_string());
            } else if let Some(rest) = trimmed.strip_prefix("v ") {
                let parts: Vec<f32> = rest
                    .split_whitespace()
                    .filter_map(|s| s.parse::<f32>().ok())
                    .collect();
                if parts.len() >= 3 {
                    positions.push(Vec3::new(parts[0], parts[1], parts[2]));
                    if parts.len() >= 6 {
                        let scale = if parts[3].max(parts[4]).max(parts[5]) > 1.001 {
                            1.0 / 255.0
                        } else {
                            1.0
                        };
                        inline_vcols.push(Some([
                            (parts[3] * scale).clamp(0.0, 1.0),
                            (parts[4] * scale).clamp(0.0, 1.0),
                            (parts[5] * scale).clamp(0.0, 1.0),
                        ]));
                    } else {
                        inline_vcols.push(None);
                    }
                }
            } else if let Some(rest) = trimmed.strip_prefix("vt ") {
                let parts: Vec<f32> = rest
                    .split_whitespace()
                    .filter_map(|s| s.parse::<f32>().ok())
                    .collect();
                if parts.len() >= 2 {
                    texcoords.push([parts[0], parts[1]]);
                }
            } else if let Some(rest) = trimmed.strip_prefix("f ") {
                let corners: Vec<(u32, Option<usize>)> = rest
                    .split_whitespace()
                    .filter_map(|tok| {
                        let mut sp = tok.split('/');
                        let v_str = sp.next()?;
                        let v: i64 = v_str.parse().ok()?;
                        let vi = if v > 0 {
                            (v - 1) as u32
                        } else if v < 0 {
                            (positions.len() as i64 + v).max(0) as u32
                        } else {
                            return None;
                        };
                        let vt_idx = sp.next().and_then(|ts| {
                            if ts.is_empty() {
                                return None;
                            }
                            let tv: i64 = ts.parse().ok()?;
                            if tv > 0 {
                                Some((tv - 1) as usize)
                            } else if tv < 0 {
                                Some((texcoords.len() as i64 + tv).max(0) as usize)
                            } else {
                                None
                            }
                        });
                        Some((vi, vt_idx))
                    })
                    .collect();

                if corners.len() >= 3 {
                    let mat_entry = current_mtl.as_ref().and_then(|m| materials.get(m));
                    for k in 1..(corners.len() - 1) {
                        let tri_c = [corners[0], corners[k], corners[k + 1]];
                        indices.push([tri_c[0].0, tri_c[1].0, tri_c[2].0]);
                        if let Some((kd, ref tex_opt)) = mat_entry {
                            for &(_, vt_opt) in &tri_c {
                                let c = match (tex_opt, vt_opt.and_then(|ti| texcoords.get(ti))) {
                                    (Some(ref tex), Some(&uv)) => sample_tex_rgb(tex, uv, *kd),
                                    _ => *kd,
                                };
                                face_corner_cols.push(Some(c));
                            }
                        } else {
                            face_corner_cols.extend([None, None, None]);
                        }
                    }
                }
            }
        }
        if positions.is_empty() || indices.is_empty() {
            return Err(format!("Archivo OBJ vacío o sin geometría: {:?}", path));
        }

        let n_pos = positions.len();
        let has_inline = inline_vcols.iter().any(|c| c.is_some());
        let has_mrgb = mrgb_cols.len() == n_pos;
        let has_mtl_cols = face_corner_cols.iter().any(|c| c.is_some());

        let mut raw = TriMeshData::new(positions, indices);
        if has_inline {
            raw.vertex_colors = inline_vcols
                .into_iter()
                .map(|c| c.unwrap_or([0.92, 0.88, 0.82]))
                .collect();
        } else if has_mrgb {
            raw.vertex_colors = mrgb_cols;
        } else if has_mtl_cols {
            let mut v_sum = vec![[0.0_f32; 3]; n_pos];
            let mut v_cnt = vec![0u32; n_pos];
            for (ti, &[a, b, c]) in raw.indices.iter().enumerate() {
                for (slot, vi) in [(0, a as usize), (1, b as usize), (2, c as usize)] {
                    if vi < n_pos {
                        if let Some(Some(rgb)) = face_corner_cols.get(ti * 3 + slot) {
                            v_sum[vi][0] += rgb[0];
                            v_sum[vi][1] += rgb[1];
                            v_sum[vi][2] += rgb[2];
                            v_cnt[vi] += 1;
                        }
                    }
                }
            }
            raw.vertex_colors = v_sum
                .into_iter()
                .zip(v_cnt)
                .map(|(s, cnt)| {
                    if cnt > 0 {
                        let inv = 1.0 / cnt as f32;
                        [
                            (s[0] * inv).clamp(0.0, 1.0),
                            (s[1] * inv).clamp(0.0, 1.0),
                            (s[2] * inv).clamp(0.0, 1.0),
                        ]
                    } else {
                        [0.92, 0.88, 0.82]
                    }
                })
                .collect();
        }

        Ok(raw.weld_vertices(1e-4))
    }

    pub fn load_ply(path: &Path) -> Result<Self, String> {
        #[derive(Clone, Copy, PartialEq, Eq)]
        enum PlyFormat {
            Ascii,
            BinaryLe,
            BinaryBe,
        }
        #[derive(Clone, Copy)]
        enum PlyScalar {
            I8,
            U8,
            I16,
            U16,
            I32,
            U32,
            F32,
            F64,
        }
        impl PlyScalar {
            fn from_name(s: &str) -> Option<Self> {
                match s {
                    "char" | "int8" => Some(Self::I8),
                    "uchar" | "uint8" => Some(Self::U8),
                    "short" | "int16" => Some(Self::I16),
                    "ushort" | "uint16" => Some(Self::U16),
                    "int" | "int32" => Some(Self::I32),
                    "uint" | "uint32" => Some(Self::U32),
                    "float" | "float32" => Some(Self::F32),
                    "double" | "float64" => Some(Self::F64),
                    _ => None,
                }
            }
            fn is_u8(self) -> bool {
                matches!(self, Self::U8)
            }
            fn is_u16(self) -> bool {
                matches!(self, Self::U16)
            }
            fn read_bin<R: Read>(self, r: &mut R, le: bool) -> Result<f64, String> {
                let err = |e: std::io::Error| e.to_string();
                Ok(match self {
                    Self::I8 => {
                        let mut b = [0u8; 1];
                        r.read_exact(&mut b).map_err(err)?;
                        (b[0] as i8) as f64
                    }
                    Self::U8 => {
                        let mut b = [0u8; 1];
                        r.read_exact(&mut b).map_err(err)?;
                        b[0] as f64
                    }
                    Self::I16 => {
                        let mut b = [0u8; 2];
                        r.read_exact(&mut b).map_err(err)?;
                        (if le { i16::from_le_bytes(b) } else { i16::from_be_bytes(b) }) as f64
                    }
                    Self::U16 => {
                        let mut b = [0u8; 2];
                        r.read_exact(&mut b).map_err(err)?;
                        (if le { u16::from_le_bytes(b) } else { u16::from_be_bytes(b) }) as f64
                    }
                    Self::I32 => {
                        let mut b = [0u8; 4];
                        r.read_exact(&mut b).map_err(err)?;
                        (if le { i32::from_le_bytes(b) } else { i32::from_be_bytes(b) }) as f64
                    }
                    Self::U32 => {
                        let mut b = [0u8; 4];
                        r.read_exact(&mut b).map_err(err)?;
                        (if le { u32::from_le_bytes(b) } else { u32::from_be_bytes(b) }) as f64
                    }
                    Self::F32 => {
                        let mut b = [0u8; 4];
                        r.read_exact(&mut b).map_err(err)?;
                        (if le { f32::from_le_bytes(b) } else { f32::from_be_bytes(b) }) as f64
                    }
                    Self::F64 => {
                        let mut b = [0u8; 8];
                        r.read_exact(&mut b).map_err(err)?;
                        if le { f64::from_le_bytes(b) } else { f64::from_be_bytes(b) }
                    }
                })
            }
        }
        #[derive(Clone)]
        enum PlyProp {
            Scalar(String, PlyScalar),
            List(String, PlyScalar, PlyScalar),
        }
        #[derive(Clone)]
        struct PlyElement {
            name: String,
            count: usize,
            props: Vec<PlyProp>,
        }

        let file = File::open(path).map_err(|e| format!("No se pudo abrir PLY {:?}: {}", path, e))?;
        let mut reader = BufReader::new(file);
        let mut fmt: Option<PlyFormat> = None;
        let mut elements: Vec<PlyElement> = Vec::new();
        let mut line_buf: Vec<u8> = Vec::with_capacity(128);

        loop {
            line_buf.clear();
            let n_read = reader.read_until(b'\n', &mut line_buf).map_err(|e| e.to_string())?;
            if n_read == 0 {
                break;
            }
            let line_str = String::from_utf8_lossy(&line_buf);
            let t = line_str.trim();
            if t.is_empty() || t.starts_with("comment") || t.starts_with("obj_info") || t == "ply" {
                continue;
            }
            if t.starts_with("format ") {
                if t.contains("ascii") {
                    fmt = Some(PlyFormat::Ascii);
                } else if t.contains("binary_little_endian") {
                    fmt = Some(PlyFormat::BinaryLe);
                } else if t.contains("binary_big_endian") {
                    fmt = Some(PlyFormat::BinaryBe);
                }
            } else if let Some(rest) = t.strip_prefix("element ") {
                let mut sp = rest.split_whitespace();
                if let (Some(ename), Some(cnt_s)) = (sp.next(), sp.next()) {
                    elements.push(PlyElement {
                        name: ename.to_lowercase(),
                        count: cnt_s.parse().unwrap_or(0),
                        props: Vec::new(),
                    });
                }
            } else if let Some(rest) = t.strip_prefix("property ") {
                if let Some(cur_el) = elements.last_mut() {
                    let toks: Vec<&str> = rest.split_whitespace().collect();
                    if toks.len() >= 4 && toks[0] == "list" {
                        if let (Some(ct), Some(it)) =
                            (PlyScalar::from_name(toks[1]), PlyScalar::from_name(toks[2]))
                        {
                            cur_el.props.push(PlyProp::List(
                                toks.last().unwrap_or(&toks[3]).to_lowercase(),
                                ct,
                                it,
                            ));
                        }
                    } else if toks.len() >= 2 && toks[0] != "list" {
                        if let Some(st) = PlyScalar::from_name(toks[0]) {
                            cur_el.props.push(PlyProp::Scalar(toks[1].to_lowercase(), st));
                        }
                    }
                }
            } else if t == "end_header" {
                break;
            }
        }

        let Some(ply_fmt) = fmt else {
            return Err(format!("Encabezado PLY inválido o sin formato en {:?}", path));
        };
        let is_le = ply_fmt == PlyFormat::BinaryLe;

        let normalize_rgb = |r: f32, g: f32, b: f32, is_u8_col: bool, is_u16_col: bool| -> [f32; 3] {
            let scale = if is_u8_col || r.max(g).max(b) > 1.001 {
                if is_u16_col && r.max(g).max(b) > 255.5 {
                    1.0 / 65535.0
                } else {
                    1.0 / 255.0
                }
            } else if is_u16_col {
                1.0 / 65535.0
            } else {
                1.0
            };
            [
                (r * scale).clamp(0.0, 1.0),
                (g * scale).clamp(0.0, 1.0),
                (b * scale).clamp(0.0, 1.0),
            ]
        };

        let mut positions: Vec<Vec3> = Vec::new();
        let mut vert_colors: Vec<[f32; 3]> = Vec::new();
        let mut indices: Vec<[u32; 3]> = Vec::new();
        let mut face_colors: Vec<[f32; 3]> = Vec::new();

        for el in &elements {
            if el.name == "vertex" {
                positions.reserve(el.count);
                let mut ix = None;
                let mut iy = None;
                let mut iz = None;
                let mut ir = None;
                let mut ig = None;
                let mut ib = None;
                let mut col_is_u8 = false;
                let mut col_is_u16 = false;
                for (pi, prop) in el.props.iter().enumerate() {
                    if let PlyProp::Scalar(ref nm, sc) = *prop {
                        match nm.as_str() {
                            "x" => ix = Some(pi),
                            "y" => iy = Some(pi),
                            "z" => iz = Some(pi),
                            "red" | "r" | "diffuse_red" if ir.is_none() => {
                                ir = Some(pi);
                                col_is_u8 = sc.is_u8();
                                col_is_u16 = sc.is_u16();
                            }
                            "green" | "g" | "diffuse_green" if ig.is_none() => ig = Some(pi),
                            "blue" | "b" | "diffuse_blue" if ib.is_none() => ib = Some(pi),
                            _ => {}
                        }
                    }
                }
                let has_vcol = ir.is_some() && ig.is_some() && ib.is_some();
                if has_vcol {
                    vert_colors.reserve(el.count);
                }

                if ply_fmt == PlyFormat::Ascii {
                    let mut s_line = String::new();
                    for _ in 0..el.count {
                        s_line.clear();
                        if reader.read_line(&mut s_line).unwrap_or(0) == 0 {
                            break;
                        }
                        let mut vals: Vec<f64> = Vec::with_capacity(el.props.len());
                        let mut toks = s_line.split_whitespace();
                        for prop in &el.props {
                            match prop {
                                PlyProp::Scalar(_, _) => {
                                    let v = toks.next().and_then(|s| s.parse::<f64>().ok()).unwrap_or(0.0);
                                    vals.push(v);
                                }
                                PlyProp::List(_, _, _) => {
                                    let cnt = toks.next().and_then(|s| s.parse::<usize>().ok()).unwrap_or(0);
                                    for _ in 0..cnt {
                                        let _ = toks.next();
                                    }
                                    vals.push(0.0);
                                }
                            }
                        }
                        if let (Some(px), Some(py), Some(pz)) = (
                            ix.and_then(|k| vals.get(k)),
                            iy.and_then(|k| vals.get(k)),
                            iz.and_then(|k| vals.get(k)),
                        ) {
                            positions.push(Vec3::new(*px as f32, *py as f32, *pz as f32));
                            if let (Some(kr), Some(kg), Some(kb)) = (ir, ig, ib) {
                                let cr = vals.get(kr).copied().unwrap_or(235.0) as f32;
                                let cg = vals.get(kg).copied().unwrap_or(225.0) as f32;
                                let cb = vals.get(kb).copied().unwrap_or(210.0) as f32;
                                vert_colors.push(normalize_rgb(cr, cg, cb, col_is_u8, col_is_u16));
                            }
                        }
                    }
                } else {
                    let mut vals = vec![0.0_f64; el.props.len()];
                    for _ in 0..el.count {
                        for (pi, prop) in el.props.iter().enumerate() {
                            match *prop {
                                PlyProp::Scalar(_, sc) => {
                                    vals[pi] = sc.read_bin(&mut reader, is_le)?;
                                }
                                PlyProp::List(_, ct, it) => {
                                    let cnt = ct.read_bin(&mut reader, is_le)?.max(0.0) as usize;
                                    for _ in 0..cnt {
                                        let _ = it.read_bin(&mut reader, is_le)?;
                                    }
                                }
                            }
                        }
                        if let (Some(px), Some(py), Some(pz)) = (
                            ix.map(|k| vals[k]),
                            iy.map(|k| vals[k]),
                            iz.map(|k| vals[k]),
                        ) {
                            positions.push(Vec3::new(px as f32, py as f32, pz as f32));
                            if let (Some(kr), Some(kg), Some(kb)) = (ir, ig, ib) {
                                vert_colors.push(normalize_rgb(
                                    vals[kr] as f32,
                                    vals[kg] as f32,
                                    vals[kb] as f32,
                                    col_is_u8,
                                    col_is_u16,
                                ));
                            }
                        }
                    }
                }
            } else if el.name == "face" {
                indices.reserve(el.count);
                let mut fr = None;
                let mut fg = None;
                let mut fb = None;
                let mut fcol_u8 = false;
                let mut fcol_u16 = false;
                for (pi, prop) in el.props.iter().enumerate() {
                    if let PlyProp::Scalar(ref nm, sc) = *prop {
                        match nm.as_str() {
                            "red" | "r" | "diffuse_red" if fr.is_none() => {
                                fr = Some(pi);
                                fcol_u8 = sc.is_u8();
                                fcol_u16 = sc.is_u16();
                            }
                            "green" | "g" | "diffuse_green" if fg.is_none() => fg = Some(pi),
                            "blue" | "b" | "diffuse_blue" if fb.is_none() => fb = Some(pi),
                            _ => {}
                        }
                    }
                }
                let has_fcol = fr.is_some() && fg.is_some() && fb.is_some();

                if ply_fmt == PlyFormat::Ascii {
                    let mut s_line = String::new();
                    for _ in 0..el.count {
                        s_line.clear();
                        if reader.read_line(&mut s_line).unwrap_or(0) == 0 {
                            break;
                        }
                        let mut toks = s_line.split_whitespace();
                        let mut poly: Vec<u32> = Vec::new();
                        let mut scalars = vec![0.0_f64; el.props.len()];
                        for (pi, prop) in el.props.iter().enumerate() {
                            match prop {
                                PlyProp::List(ref nm, _, _) => {
                                    let cnt = toks.next().and_then(|s| s.parse::<usize>().ok()).unwrap_or(0);
                                    let is_vidx = nm.contains("vertex");
                                    for _ in 0..cnt {
                                        let v = toks.next().and_then(|s| s.parse::<u32>().ok()).unwrap_or(0);
                                        if is_vidx {
                                            poly.push(v);
                                        }
                                    }
                                }
                                PlyProp::Scalar(_, _) => {
                                    scalars[pi] = toks.next().and_then(|s| s.parse::<f64>().ok()).unwrap_or(0.0);
                                }
                            }
                        }
                        if poly.len() >= 3 {
                            let fc_opt = if has_fcol {
                                Some(normalize_rgb(
                                    scalars[fr.unwrap()] as f32,
                                    scalars[fg.unwrap()] as f32,
                                    scalars[fb.unwrap()] as f32,
                                    fcol_u8,
                                    fcol_u16,
                                ))
                            } else {
                                None
                            };
                            for k in 1..(poly.len() - 1) {
                                indices.push([poly[0], poly[k], poly[k + 1]]);
                                if let Some(fc) = fc_opt {
                                    face_colors.push(fc);
                                }
                            }
                        }
                    }
                } else {
                    let mut poly: Vec<u32> = Vec::with_capacity(4);
                    let mut scalars = vec![0.0_f64; el.props.len()];
                    for _ in 0..el.count {
                        poly.clear();
                        for (pi, prop) in el.props.iter().enumerate() {
                            match *prop {
                                PlyProp::List(ref nm, ct, it) => {
                                    let cnt = ct.read_bin(&mut reader, is_le)?.max(0.0) as usize;
                                    let is_vidx = nm.contains("vertex");
                                    for _ in 0..cnt {
                                        let v = it.read_bin(&mut reader, is_le)?.max(0.0) as u32;
                                        if is_vidx {
                                            poly.push(v);
                                        }
                                    }
                                }
                                PlyProp::Scalar(_, sc) => {
                                    scalars[pi] = sc.read_bin(&mut reader, is_le)?;
                                }
                            }
                        }
                        if poly.len() >= 3 {
                            let fc_opt = if has_fcol {
                                Some(normalize_rgb(
                                    scalars[fr.unwrap()] as f32,
                                    scalars[fg.unwrap()] as f32,
                                    scalars[fb.unwrap()] as f32,
                                    fcol_u8,
                                    fcol_u16,
                                ))
                            } else {
                                None
                            };
                            for k in 1..(poly.len() - 1) {
                                indices.push([poly[0], poly[k], poly[k + 1]]);
                                if let Some(fc) = fc_opt {
                                    face_colors.push(fc);
                                }
                            }
                        }
                    }
                }
            } else {
                // Omitir cualquier otro elemento auxiliar del PLY (cámara, aristas, etc.)
                if ply_fmt == PlyFormat::Ascii {
                    let mut s_line = String::new();
                    for _ in 0..el.count {
                        s_line.clear();
                        if reader.read_line(&mut s_line).unwrap_or(0) == 0 {
                            break;
                        }
                    }
                } else {
                    for _ in 0..el.count {
                        for prop in &el.props {
                            match *prop {
                                PlyProp::Scalar(_, sc) => {
                                    let _ = sc.read_bin(&mut reader, is_le)?;
                                }
                                PlyProp::List(_, ct, it) => {
                                    let cnt = ct.read_bin(&mut reader, is_le)?.max(0.0) as usize;
                                    for _ in 0..cnt {
                                        let _ = it.read_bin(&mut reader, is_le)?;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        if positions.is_empty() || indices.is_empty() {
            return Err(format!("Archivo PLY vacío o sin triángulos válidos: {:?}", path));
        }

        let n_pos = positions.len();
        let mut raw = TriMeshData::new(positions, indices);
        if vert_colors.len() == n_pos {
            raw.vertex_colors = vert_colors;
        } else if !face_colors.is_empty() && face_colors.len() == raw.indices.len() {
            let mut v_sum = vec![[0.0_f32; 3]; n_pos];
            let mut v_cnt = vec![0u32; n_pos];
            for (ti, &[a, b, c]) in raw.indices.iter().enumerate() {
                let fc = face_colors[ti];
                for vi in [a as usize, b as usize, c as usize] {
                    if vi < n_pos {
                        v_sum[vi][0] += fc[0];
                        v_sum[vi][1] += fc[1];
                        v_sum[vi][2] += fc[2];
                        v_cnt[vi] += 1;
                    }
                }
            }
            raw.vertex_colors = v_sum
                .into_iter()
                .zip(v_cnt)
                .map(|(s, cnt)| {
                    if cnt > 0 {
                        let inv = 1.0 / cnt as f32;
                        [
                            (s[0] * inv).clamp(0.0, 1.0),
                            (s[1] * inv).clamp(0.0, 1.0),
                            (s[2] * inv).clamp(0.0, 1.0),
                        ]
                    } else {
                        [0.92, 0.88, 0.82]
                    }
                })
                .collect();
        }
        Ok(raw.weld_vertices(1e-4))
    }

    /// Carga mallas en formato abierto OFF / EOFF (ASCII `OFF`/`COFF`/`NOFF` y binario `OFF BINARY`
    /// con bloques de extensión `IGD_EXTENSION`, incluyendo coordenadas UV y textura embebida).
    pub fn load_off_eoff(path: &Path) -> Result<Self, String> {
        let bytes = std::fs::read(path)
            .map_err(|e| format!("No se pudo abrir OFF/EOFF {:?}: {}", path, e))?;
        Self::load_off_eoff_bytes(&bytes)
            .map_err(|e| format!("Error leyendo OFF/EOFF {:?}: {}", path, e))
    }

    pub fn load_off_eoff_bytes(bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() < 12 {
            return Err("Archivo OFF/EOFF demasiado pequeño.".to_string());
        }
        let nl_pos = bytes
            .iter()
            .position(|&b| b == b'\n')
            .unwrap_or_else(|| bytes.len().min(64));
        let header_line = std::str::from_utf8(&bytes[..nl_pos])
            .unwrap_or("")
            .trim_matches(|c: char| c.is_ascii_whitespace() || c == '\u{feff}');
        let hdr_upper = header_line.to_ascii_uppercase();

        if hdr_upper.contains("BINARY") && hdr_upper.contains("OFF") {
            Self::load_off_binary_bytes(bytes, nl_pos + 1)
        } else {
            Self::load_off_ascii_bytes(bytes)
        }
    }

    fn load_off_binary_bytes(bytes: &[u8], body_start: usize) -> Result<Self, String> {
        if body_start + 12 > bytes.len() {
            return Err("Encabezado OFF BINARY incompleto.".to_string());
        }
        let read_i32_le = |off: usize| -> i32 {
            i32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
        };
        let read_u32_le = |off: usize| -> u32 {
            u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
        };
        let read_u16_le = |off: usize| -> u16 { u16::from_le_bytes([bytes[off], bytes[off + 1]]) };
        let read_f32_le = |off: usize| -> f32 {
            f32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
        };

        let nv_le = read_i32_le(body_start);
        let nf_le = read_i32_le(body_start + 4);

        let le_plausible = nv_le > 0
            && nf_le > 0
            && (nv_le as usize) < 50_000_000
            && (nf_le as usize) < 100_000_000
            && body_start + 12 + (nv_le as usize).saturating_mul(12) <= bytes.len();

        if le_plausible {
            let nv = nv_le as usize;
            let nf = nf_le as usize;
            let mut pos = body_start + 12;

            let mut positions = Vec::with_capacity(nv);
            for _ in 0..nv {
                let x = read_f32_le(pos);
                let y = read_f32_le(pos + 4);
                let z = read_f32_le(pos + 8);
                pos += 12;
                positions.push(Vec3::new(
                    if x.is_finite() { x } else { 0.0 },
                    if y.is_finite() { y } else { 0.0 },
                    if z.is_finite() { z } else { 0.0 },
                ));
            }

            let mut indices = Vec::with_capacity(nf);
            let mut poly = Vec::with_capacity(8);
            for _ in 0..nf {
                if pos + 2 > bytes.len() {
                    break;
                }
                let vc = read_u16_le(pos) as usize;
                pos += 2;
                if vc == 0 || pos + vc.saturating_mul(4) > bytes.len() {
                    break;
                }
                poly.clear();
                for _ in 0..vc {
                    poly.push(read_u32_le(pos));
                    pos += 4;
                }
                if poly.len() >= 3 {
                    for k in 1..(poly.len() - 1) {
                        let (a, b, c) = (poly[0], poly[k], poly[k + 1]);
                        if (a as usize) < nv && (b as usize) < nv && (c as usize) < nv {
                            indices.push([a, b, c]);
                        }
                    }
                }
            }

            if positions.is_empty() || indices.is_empty() {
                return Err("Archivo OFF BINARY sin triángulos válidos.".to_string());
            }

            // Analizar bloques opcionales IGD_EXTENSION (coordenadas UV, textura embebida, colores)
            let mut uv_coords: Option<Vec<[f32; 2]>> = None;
            let mut tex_img: Option<(u32, u32, u32, &[u8])> = None;
            let mut explicit_vcols: Option<Vec<[f32; 3]>> = None;

            while pos + 54 <= bytes.len() {
                let magic = std::str::from_utf8(&bytes[pos..pos + 25])
                    .unwrap_or("")
                    .trim_end_matches('\0');
                if magic != "IGD_EXTENSION" {
                    break;
                }
                let tag = std::str::from_utf8(&bytes[pos + 25..pos + 50])
                    .unwrap_or("")
                    .trim_end_matches('\0');
                let payload_len = read_u32_le(pos + 50) as usize;
                let payload_start = pos + 54;
                let payload_end = payload_start.saturating_add(payload_len);
                if payload_end > bytes.len() {
                    break;
                }
                let payload = &bytes[payload_start..payload_end];

                match tag {
                    "TEXTURE_COORDINATES" => {
                        if payload.len() >= nv * 12 {
                            let mut uvs = Vec::with_capacity(nv);
                            for i in 0..nv {
                                let o = i * 12;
                                let u = f32::from_le_bytes([
                                    payload[o],
                                    payload[o + 1],
                                    payload[o + 2],
                                    payload[o + 3],
                                ]);
                                let v = f32::from_le_bytes([
                                    payload[o + 4],
                                    payload[o + 5],
                                    payload[o + 6],
                                    payload[o + 7],
                                ]);
                                uvs.push([u, v]);
                            }
                            uv_coords = Some(uvs);
                        } else if payload.len() >= nv * 8 {
                            let mut uvs = Vec::with_capacity(nv);
                            for i in 0..nv {
                                let o = i * 8;
                                let u = f32::from_le_bytes([
                                    payload[o],
                                    payload[o + 1],
                                    payload[o + 2],
                                    payload[o + 3],
                                ]);
                                let v = f32::from_le_bytes([
                                    payload[o + 4],
                                    payload[o + 5],
                                    payload[o + 6],
                                    payload[o + 7],
                                ]);
                                uvs.push([u, v]);
                            }
                            uv_coords = Some(uvs);
                        }
                    }
                    "TEXTURE_IMAGE" => {
                        if payload.len() >= 12 {
                            let w = u32::from_le_bytes([
                                payload[0], payload[1], payload[2], payload[3],
                            ]);
                            let h = u32::from_le_bytes([
                                payload[4], payload[5], payload[6], payload[7],
                            ]);
                            let bpp = u32::from_le_bytes([
                                payload[8], payload[9], payload[10], payload[11],
                            ]);
                            let ch = (bpp / 8) as usize;
                            let expected = (w as usize)
                                .saturating_mul(h as usize)
                                .saturating_mul(ch);
                            if w > 0
                                && h > 0
                                && matches!(ch, 3 | 4)
                                && expected > 0
                                && payload.len() >= 12 + expected
                            {
                                let pix_start = payload.len() - expected;
                                tex_img = Some((w, h, bpp, &payload[pix_start..]));
                            }
                        }
                    }
                    "VERTEX_COLORS" => {
                        if payload.len() >= nv * 12 {
                            let mut cols = Vec::with_capacity(nv);
                            for i in 0..nv {
                                let o = i * 12;
                                let r = f32::from_le_bytes([
                                    payload[o],
                                    payload[o + 1],
                                    payload[o + 2],
                                    payload[o + 3],
                                ]);
                                let g = f32::from_le_bytes([
                                    payload[o + 4],
                                    payload[o + 5],
                                    payload[o + 6],
                                    payload[o + 7],
                                ]);
                                let b = f32::from_le_bytes([
                                    payload[o + 8],
                                    payload[o + 9],
                                    payload[o + 10],
                                    payload[o + 11],
                                ]);
                                cols.push([r.clamp(0.0, 1.0), g.clamp(0.0, 1.0), b.clamp(0.0, 1.0)]);
                            }
                            explicit_vcols = Some(cols);
                        } else if payload.len() >= nv * 3 {
                            let step = if payload.len() >= nv * 4 { 4 } else { 3 };
                            let mut cols = Vec::with_capacity(nv);
                            for i in 0..nv {
                                let o = i * step;
                                cols.push([
                                    payload[o] as f32 / 255.0,
                                    payload[o + 1] as f32 / 255.0,
                                    payload[o + 2] as f32 / 255.0,
                                ]);
                            }
                            explicit_vcols = Some(cols);
                        }
                    }
                    _ => {}
                }

                pos = payload_end.saturating_add(25);
            }

            let mut mesh = TriMeshData::new(positions, indices);
            if let Some(cols) = explicit_vcols {
                if cols.len() == mesh.positions.len() {
                    mesh.vertex_colors = cols;
                }
            } else if let (Some(uvs), Some((w, h, bpp, pixels))) = (uv_coords, tex_img) {
                let ch = (bpp / 8) as usize;
                let mut cols = Vec::with_capacity(uvs.len());
                let mut has_non_zero = false;
                for uv in &uvs {
                    let u = if uv[0].is_finite() { uv[0].rem_euclid(1.0) } else { 0.0 };
                    let v = if uv[1].is_finite() { uv[1].rem_euclid(1.0) } else { 0.0 };
                    let px = ((u * (w as f32 - 1.0)).round() as u32).min(w - 1) as usize;
                    let py = (((1.0 - v) * (h as f32 - 1.0)).round() as u32).min(h - 1) as usize;
                    let off = (py * (w as usize) + px) * ch;
                    if off + 2 < pixels.len() {
                        // BGRA en texturas de 32 bpp de mapa estándar; RGB en 24 bpp
                        let (r, g, b) = if ch == 4 {
                            (pixels[off + 2], pixels[off + 1], pixels[off])
                        } else {
                            (pixels[off], pixels[off + 1], pixels[off + 2])
                        };
                        if r > 4 || g > 4 || b > 4 {
                            has_non_zero = true;
                        }
                        cols.push([r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0]);
                    } else {
                        cols.push([0.92, 0.88, 0.82]);
                    }
                }
                if has_non_zero && cols.len() == mesh.positions.len() {
                    mesh.vertex_colors = cols;
                }
            }
            return Ok(mesh);
        }

        // Respaldo estándar Geomview OFF BINARY (big-endian: i32 nv/nf/ne, f32 coords, i32 face counts/indices)
        let read_i32_be = |off: usize| -> i32 {
            i32::from_be_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
        };
        let read_f32_be = |off: usize| -> f32 {
            f32::from_be_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
        };
        let nv_be = read_i32_be(body_start);
        let nf_be = read_i32_be(body_start + 4);
        if nv_be <= 0
            || nf_be <= 0
            || body_start + 12 + (nv_be as usize).saturating_mul(12) > bytes.len()
        {
            return Err("Formato OFF BINARY no reconocido o truncado.".to_string());
        }
        let nv = nv_be as usize;
        let nf = nf_be as usize;
        let mut pos = body_start + 12;
        let mut positions = Vec::with_capacity(nv);
        for _ in 0..nv {
            positions.push(Vec3::new(
                read_f32_be(pos),
                read_f32_be(pos + 4),
                read_f32_be(pos + 8),
            ));
            pos += 12;
        }
        let mut indices = Vec::with_capacity(nf);
        let mut poly = Vec::with_capacity(8);
        for _ in 0..nf {
            if pos + 4 > bytes.len() {
                break;
            }
            let vc = read_i32_be(pos).max(0) as usize;
            pos += 4;
            if pos + vc.saturating_mul(4) + 4 > bytes.len() {
                break;
            }
            poly.clear();
            for _ in 0..vc {
                poly.push(read_i32_be(pos).max(0) as u32);
                pos += 4;
            }
            let color_floats = read_i32_be(pos).max(0) as usize;
            pos = pos.saturating_add(4 + color_floats.saturating_mul(4));
            if poly.len() >= 3 {
                for k in 1..(poly.len() - 1) {
                    let (a, b, c) = (poly[0], poly[k], poly[k + 1]);
                    if (a as usize) < nv && (b as usize) < nv && (c as usize) < nv {
                        indices.push([a, b, c]);
                    }
                }
            }
        }
        if positions.is_empty() || indices.is_empty() {
            return Err("Archivo OFF BINARY big-endian sin triángulos válidos.".to_string());
        }
        Ok(TriMeshData::new(positions, indices))
    }

    fn load_off_ascii_bytes(bytes: &[u8]) -> Result<Self, String> {
        let text = std::str::from_utf8(bytes)
            .map_err(|_| "Archivo OFF no es UTF-8 válido ni OFF BINARY.".to_string())?;
        let mut lines = text
            .lines()
            .map(|l| l.split('#').next().unwrap_or("").trim())
            .filter(|l| !l.is_empty());

        let first = lines
            .next()
            .ok_or_else(|| "Archivo OFF vacío.".to_string())?
            .trim_start_matches('\u{feff}');
        let first_up = first.to_ascii_uppercase();
        let has_color_hdr = first_up.contains("COFF");
        let has_normal_hdr = first_up.contains("NOFF");
        let counts_line = if first_up.ends_with("OFF") {
            lines
                .next()
                .ok_or_else(|| "Faltan conteos de vértices/caras en OFF.".to_string())?
        } else if let Some(idx) = first_up.find("OFF") {
            let tail = first[idx + 3..].trim();
            if tail.is_empty() {
                lines
                    .next()
                    .ok_or_else(|| "Faltan conteos de vértices/caras en OFF.".to_string())?
            } else {
                tail
            }
        } else {
            return Err("Encabezado OFF inválido.".to_string());
        };

        let mut ct = counts_line.split_whitespace();
        let nv: usize = ct
            .next()
            .and_then(|s| s.parse().ok())
            .ok_or_else(|| "Número de vértices OFF inválido.".to_string())?;
        let nf: usize = ct
            .next()
            .and_then(|s| s.parse().ok())
            .ok_or_else(|| "Número de caras OFF inválido.".to_string())?;

        let mut positions = Vec::with_capacity(nv);
        let mut vcols: Vec<[f32; 3]> = Vec::new();
        let col_offset = if has_normal_hdr { 6 } else { 3 };

        for _ in 0..nv {
            let Some(line) = lines.next() else {
                break;
            };
            let vals: Vec<f32> = line
                .split_whitespace()
                .filter_map(|t| t.parse::<f32>().ok())
                .collect();
            if vals.len() >= 3 {
                positions.push(Vec3::new(vals[0], vals[1], vals[2]));
                if (has_color_hdr || vals.len() >= col_offset + 3) && vals.len() >= col_offset + 3 {
                    let (r, g, b) = (vals[col_offset], vals[col_offset + 1], vals[col_offset + 2]);
                    let scale = if r.max(g).max(b) > 1.001 { 1.0 / 255.0 } else { 1.0 };
                    vcols.push([
                        (r * scale).clamp(0.0, 1.0),
                        (g * scale).clamp(0.0, 1.0),
                        (b * scale).clamp(0.0, 1.0),
                    ]);
                }
            }
        }

        let mut indices = Vec::with_capacity(nf);
        let n_pos = positions.len();
        for _ in 0..nf {
            let Some(line) = lines.next() else {
                break;
            };
            let mut toks = line.split_whitespace();
            let Some(vc) = toks.next().and_then(|s| s.parse::<usize>().ok()) else {
                continue;
            };
            if vc < 3 {
                continue;
            }
            let mut poly = Vec::with_capacity(vc);
            for _ in 0..vc {
                if let Some(vi) = toks.next().and_then(|s| s.parse::<u32>().ok()) {
                    poly.push(vi);
                }
            }
            if poly.len() >= 3 {
                for k in 1..(poly.len() - 1) {
                    let (a, b, c) = (poly[0], poly[k], poly[k + 1]);
                    if (a as usize) < n_pos && (b as usize) < n_pos && (c as usize) < n_pos {
                        indices.push([a, b, c]);
                    }
                }
            }
        }

        if positions.is_empty() || indices.is_empty() {
            return Err("Archivo OFF ASCII sin triángulos válidos.".to_string());
        }
        let mut mesh = TriMeshData::new(positions, indices);
        if vcols.len() == mesh.positions.len() {
            mesh.vertex_colors = vcols;
        }
        Ok(mesh)
    }

    pub fn surface_area_mm2(&self) -> f32 {
        let mut area = 0.0_f32;
        for &[a, b, c] in &self.indices {
            let (pa, pb, pc) = (
                self.positions[a as usize],
                self.positions[b as usize],
                self.positions[c as usize],
            );
            area += 0.5 * (pb - pa).cross(pc - pa).length();
        }
        area
    }

    pub fn max_edge_length_mm(&self) -> f32 {
        let mut mx = 0.0_f32;
        for &[a, b, c] in &self.indices {
            let (pa, pb, pc) = (
                self.positions[a as usize],
                self.positions[b as usize],
                self.positions[c as usize],
            );
            mx = mx.max(pa.distance(pb)).max(pb.distance(pc)).max(pc.distance(pa));
        }
        mx
    }

    pub fn save_ply(&self, path: &Path) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let file = File::create(path).map_err(|e| format!("No se pudo crear PLY {:?}: {}", path, e))?;
        let mut w = BufWriter::new(file);
        let has_col = self.has_vertex_colors();
        if has_col {
            writeln!(
                w,
                "ply\nformat ascii 1.0\ncomment Apex 3D Viewer / Apex DentalCraft\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nelement face {}\nproperty list uchar int vertex_indices\nend_header",
                self.positions.len(),
                self.indices.len()
            )
            .map_err(|e| e.to_string())?;
            for (p, c) in self.positions.iter().zip(&self.vertex_colors) {
                let r = (c[0].clamp(0.0, 1.0) * 255.0).round() as u8;
                let g = (c[1].clamp(0.0, 1.0) * 255.0).round() as u8;
                let b = (c[2].clamp(0.0, 1.0) * 255.0).round() as u8;
                writeln!(w, "{:.6} {:.6} {:.6} {} {} {}", p.x, p.y, p.z, r, g, b)
                    .map_err(|e| e.to_string())?;
            }
        } else {
            writeln!(
                w,
                "ply\nformat ascii 1.0\ncomment Apex 3D Viewer / Apex DentalCraft\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nelement face {}\nproperty list uchar int vertex_indices\nend_header",
                self.positions.len(),
                self.indices.len()
            )
            .map_err(|e| e.to_string())?;
            for p in &self.positions {
                writeln!(w, "{:.6} {:.6} {:.6}", p.x, p.y, p.z).map_err(|e| e.to_string())?;
            }
        }
        for &[a, b, c] in &self.indices {
            writeln!(w, "3 {} {} {}", a, b, c).map_err(|e| e.to_string())?;
        }
        w.flush().map_err(|e| e.to_string())
    }

    /// Guarda la malla en formato PLY Binario Little-Endian (`binary_little_endian 1.0`) ultrarrápido,
    /// preservando los colores RGB de escaneo por vértice (`uchar red/green/blue`) cuando están presentes.
    pub fn save_ply_binary(&self, path: &Path) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let file = File::create(path).map_err(|e| format!("No se pudo crear PLY binario {:?}: {}", path, e))?;
        let mut w = BufWriter::new(file);
        let has_col = self.has_vertex_colors();
        if has_col {
            write!(
                w,
                "ply\nformat binary_little_endian 1.0\ncomment Apex DentalCraft Binary Color PLY\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nelement face {}\nproperty list uchar uint vertex_indices\nend_header\n",
                self.positions.len(),
                self.indices.len()
            )
            .map_err(|e| e.to_string())?;
            for (p, c) in self.positions.iter().zip(&self.vertex_colors) {
                w.write_all(&p.x.to_le_bytes()).map_err(|e| e.to_string())?;
                w.write_all(&p.y.to_le_bytes()).map_err(|e| e.to_string())?;
                w.write_all(&p.z.to_le_bytes()).map_err(|e| e.to_string())?;
                let rgb = [
                    (c[0].clamp(0.0, 1.0) * 255.0).round() as u8,
                    (c[1].clamp(0.0, 1.0) * 255.0).round() as u8,
                    (c[2].clamp(0.0, 1.0) * 255.0).round() as u8,
                ];
                w.write_all(&rgb).map_err(|e| e.to_string())?;
            }
        } else {
            write!(
                w,
                "ply\nformat binary_little_endian 1.0\ncomment Apex DentalCraft Binary PLY\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nelement face {}\nproperty list uchar uint vertex_indices\nend_header\n",
                self.positions.len(),
                self.indices.len()
            )
            .map_err(|e| e.to_string())?;
            for p in &self.positions {
                w.write_all(&p.x.to_le_bytes()).map_err(|e| e.to_string())?;
                w.write_all(&p.y.to_le_bytes()).map_err(|e| e.to_string())?;
                w.write_all(&p.z.to_le_bytes()).map_err(|e| e.to_string())?;
            }
        }
        for &[a, b, c] in &self.indices {
            w.write_all(&[3u8]).map_err(|e| e.to_string())?;
            w.write_all(&a.to_le_bytes()).map_err(|e| e.to_string())?;
            w.write_all(&b.to_le_bytes()).map_err(|e| e.to_string())?;
            w.write_all(&c.to_le_bytes()).map_err(|e| e.to_string())?;
        }
        w.flush().map_err(|e| e.to_string())
    }
}

/// Construye una base ortonormal derecha `(u, v, a)` a partir del eje de inserción `axis`.
pub fn build_orthonormal_basis(axis: Vec3) -> (Vec3, Vec3, Vec3) {
    let a = if axis.length_squared() > 1e-10 {
        axis.normalize()
    } else {
        Vec3::Z
    };
    let ref_v = if a.y.abs() < 0.85 { Vec3::Y } else { Vec3::X };
    let u = ref_v.cross(a).normalize();
    let v = a.cross(u).normalize();
    (u, v, a)
}

/// Interpolación Hermite C1 suave entre `edge0` y `edge1`.
#[inline]
pub fn smoothstep(edge0: f32, edge1: f32, x: f32) -> f32 {
    let denom = edge1 - edge0;
    if denom.abs() < 1e-7 {
        return if x >= edge1 { 1.0 } else { 0.0 };
    }
    let t = ((x - edge0) / denom).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Kernel de soporte compacto C2 de Wendland para deformación suave libre de pliegues.
#[inline]
pub fn wendland_c2(q: f32) -> f32 {
    let qc = q.clamp(0.0, 1.0);
    let o = 1.0 - qc;
    o * o * o * o * (4.0 * qc + 1.0)
}
