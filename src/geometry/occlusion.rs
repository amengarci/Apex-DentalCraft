//! Motor de Análisis y Optimización Oclusal Rígida entre Arcadas (Módulo 2).
//!
//! Calcula en tiempo real la interpenetración máxima, los puntos de contacto anatómicos,
//! escalares de proximidad oclusal para el shader GPU y ajusta automáticamente la arcada
//! móvil (antagonista o arcada de trabajo) mediante búsqueda patrón coarse-to-fine.

use crate::geometry::mesh::{build_orthonormal_basis, MeshCollider, TriMeshData};
use glam::{Mat4, Quat, Vec3};
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone, Copy, Default)]
pub struct OcclusionMetrics {
    pub valid: bool,
    pub max_penetration_mm: f32,
    pub min_clearance_mm: f32,
    pub contact_points: usize,
}

/// Computes the unit closing axis pointing from `movable_mesh` toward `fixed_mesh`.
pub fn determine_closing_axis(
    movable_mesh: &TriMeshData,
    fixed_mesh: &TriMeshData,
    movable_key: &str,
) -> Vec3 {
    let dz = fixed_mesh.center().z - movable_mesh.center().z;
    if dz.abs() > 0.8 {
        Vec3::new(0.0, 0.0, dz.signum())
    } else if movable_key == "maxilla" {
        Vec3::NEG_Z
    } else {
        Vec3::Z
    }
}

/// Applies a rigid 3D transformation `mat` to mesh vertex positions and normals in-place.
pub fn apply_rigid_mat4_to_mesh(mesh: &mut TriMeshData, mat: Mat4) {
    for p in &mut mesh.positions {
        *p = mat.transform_point3(*p);
    }
    if mesh.normals.len() == mesh.positions.len() {
        for n in &mut mesh.normals {
            let rn = mat.transform_vector3(*n).normalize_or_zero();
            if rn.length_squared() > 1e-6 {
                *n = rn;
            }
        }
    } else {
        mesh.compute_normals();
    }
}

fn occlusal_height_threshold(mesh: &TriMeshData, close_dir: Vec3) -> (f32, f32) {
    let mut h_min = f32::INFINITY;
    let mut h_max = f32::NEG_INFINITY;
    for &p in &mesh.positions {
        let h = p.dot(close_dir);
        h_min = h_min.min(h);
        h_max = h_max.max(h);
    }
    if !h_min.is_finite() || !h_max.is_finite() {
        return (0.0, 0.0);
    }
    let cutoff = h_min + 0.42 * (h_max - h_min).max(1.0);
    (cutoff, (h_max - h_min).max(1.0))
}

/// Evaluates arch-to-arch occlusal clearance/penetration and contact count along `close_dir`
/// against a pre-built BVH collider on the fixed opposing arch.
pub fn evaluate_arch_occlusion_with_collider(
    movable_mesh: &TriMeshData,
    fixed_col: &MeshCollider,
    close_dir: Vec3,
    target_clearance_mm: f32,
    compute_full_scalars: bool,
) -> (OcclusionMetrics, Vec<f32>) {
    let n = movable_mesh.positions.len();
    if n == 0 {
        return (OcclusionMetrics::default(), Vec::new());
    }
    let mut scalars = if compute_full_scalars {
        vec![3.0_f32; n]
    } else {
        Vec::new()
    };

    let (h_cut, _) = occlusal_height_threshold(movable_mesh, close_dir);
    let step = if compute_full_scalars {
        1usize
    } else {
        (n / 2500).max(1)
    };
    let has_nrm = movable_mesh.normals.len() == n;
    let ray_back = 7.0_f32;
    let ray_len = 22.0_f32;

    let mut min_cl = f32::INFINITY;
    let mut contacts: HashSet<(i32, i32, i32)> = HashSet::new();
    let mut any_hit = false;

    let n_threads = crate::render::gl_renderer::effective_accel_threads();
    if compute_full_scalars && n_threads > 1 && n >= 1_024 {
        let chunk_len = n.div_ceil(n_threads).max(1);
        let pos_ref = &movable_mesh.positions;
        let nrm_ref = &movable_mesh.normals;
        let part_res: Vec<(bool, f32, Vec<(i32, i32, i32)>)> = std::thread::scope(|s| {
            let mut handles = Vec::new();
            for (ci, chunk) in scalars.chunks_mut(chunk_len).enumerate() {
                let base = ci * chunk_len;
                handles.push(s.spawn(move || {
                    let mut loc_any = false;
                    let mut loc_min = f32::INFINITY;
                    let mut loc_contacts = Vec::new();
                    for (k, slot) in chunk.iter_mut().enumerate() {
                        let i = base + k;
                        let p = pos_ref[i];
                        if p.dot(close_dir) < h_cut {
                            continue;
                        }
                        if has_nrm && nrm_ref[i].dot(close_dir) < -0.18 {
                            continue;
                        }
                        if let Some((toi, hit_pt, hit_n)) =
                            fixed_col.cast_ray_with_normal(p - close_dir * ray_back, close_dir, ray_len)
                        {
                            if hit_n.dot(close_dir) > -0.22 {
                                continue;
                            }
                            let cl = toi - ray_back;
                            if cl.abs() > 14.0 {
                                continue;
                            }
                            loc_any = true;
                            loc_min = loc_min.min(cl);
                            *slot = cl;
                            if cl <= target_clearance_mm + 0.10 && cl >= -3.5 {
                                loc_contacts.push((
                                    (hit_pt.x / 1.5).round() as i32,
                                    (hit_pt.y / 1.5).round() as i32,
                                    (hit_pt.z / 1.5).round() as i32,
                                ));
                            }
                        }
                    }
                    (loc_any, loc_min, loc_contacts)
                }));
            }
            handles
                .into_iter()
                .map(|h| h.join().unwrap_or((false, f32::INFINITY, Vec::new())))
                .collect()
        });
        for (la, lm, lc) in part_res {
            if la {
                any_hit = true;
                min_cl = min_cl.min(lm);
                for c in lc {
                    contacts.insert(c);
                }
            }
        }
    } else {
        for i in (0..n).step_by(step) {
            let p = movable_mesh.positions[i];
            if p.dot(close_dir) < h_cut {
                continue;
            }
            if has_nrm && movable_mesh.normals[i].dot(close_dir) < -0.18 {
                continue;
            }
            if let Some((toi, hit_pt, hit_n)) =
                fixed_col.cast_ray_with_normal(p - close_dir * ray_back, close_dir, ray_len)
            {
                // Ignore vertical trimmed base/side walls; require opposing occlusal orientation
                if hit_n.dot(close_dir) > -0.22 {
                    continue;
                }
                let cl = toi - ray_back;
                if cl.abs() > 14.0 {
                    continue;
                }
                any_hit = true;
                min_cl = min_cl.min(cl);
                if compute_full_scalars {
                    scalars[i] = cl;
                }
                if cl <= target_clearance_mm + 0.10 && cl >= -3.5 {
                    let cell = (
                        (hit_pt.x / 1.5).round() as i32,
                        (hit_pt.y / 1.5).round() as i32,
                        (hit_pt.z / 1.5).round() as i32,
                    );
                    contacts.insert(cell);
                }
            }
        }
    }

    if !any_hit {
        return (OcclusionMetrics::default(), scalars);
    }

    let metrics = OcclusionMetrics {
        valid: true,
        max_penetration_mm: (-min_cl).max(0.0),
        min_clearance_mm: min_cl,
        contact_points: contacts.len(),
    };
    (metrics, scalars)
}

/// Computes per-vertex occlusal proximity distance (mm) on any arch toward its opposing arch.
pub fn compute_arch_proximity_scalars(
    arch_mesh: &TriMeshData,
    opp_col: &MeshCollider,
    toward_opp: Vec3,
) -> Vec<f32> {
    let (_, scalars) =
        evaluate_arch_occlusion_with_collider(arch_mesh, opp_col, toward_opp, 0.0, true);
    scalars
}

/// Fast coarse-to-fine rigid occlusion optimizer (`tx, ty` lateral + `pitch, roll` micro-tilts
/// + exact axial seating shift along `close_dir`). Eliminates deep interpenetrations and seats
/// balanced bilateral occlusal contacts at `target_clearance_mm` (e.g. `0.00 mm`).
pub fn optimize_arch_occlusion(
    movable_mesh: &TriMeshData,
    fixed_mesh: &TriMeshData,
    movable_key: &str,
    target_clearance_mm: f32,
) -> Option<(Mat4, OcclusionMetrics)> {
    if movable_mesh.is_empty() || fixed_mesh.is_empty() {
        return None;
    }
    let fixed_col = MeshCollider::from_mesh(fixed_mesh)?;
    let close_dir = determine_closing_axis(movable_mesh, fixed_mesh, movable_key);
    let pivot = movable_mesh.center();
    let (u_lat, v_ant, _) = build_orthonormal_basis(close_dir);
    let n = movable_mesh.positions.len();
    let has_nrm = movable_mesh.normals.len() == n;
    let (h_cut, _) = occlusal_height_threshold(movable_mesh, close_dir);

    // Collect the exact highest occlusal cusp peak per 1.0 mm x 1.0 mm horizontal cell so
    // balancing never misses real cusp summits between strided vertices.
    let mut peak_cells: HashMap<(i32, i32), (f32, Vec3, usize)> = HashMap::new();
    for i in 0..n {
        let p = movable_mesh.positions[i];
        let h = p.dot(close_dir);
        if h < h_cut {
            continue;
        }
        if has_nrm && movable_mesh.normals[i].dot(close_dir) < -0.15 {
            continue;
        }
        let rel = p - pivot;
        let ru = rel.dot(u_lat);
        let rv = rel.dot(v_ant);
        let qx = if ru >= 0.0 { 1usize } else { 0usize };
        let qy = if rv >= 0.0 { 2usize } else { 0usize };
        let key = ((ru / 1.0).round() as i32, (rv / 1.0).round() as i32);
        peak_cells
            .entry(key)
            .and_modify(|e| {
                if h > e.0 {
                    *e = (h, p, qx + qy);
                }
            })
            .or_insert((h, p, qx + qy));
    }
    if peak_cells.len() < 24 {
        peak_cells.clear();
        for i in 0..n {
            let p = movable_mesh.positions[i];
            let h = p.dot(close_dir);
            let rel = p - pivot;
            let ru = rel.dot(u_lat);
            let rv = rel.dot(v_ant);
            let qx = if ru >= 0.0 { 1usize } else { 0usize };
            let qy = if rv >= 0.0 { 2usize } else { 0usize };
            let key = ((ru / 1.0).round() as i32, (rv / 1.0).round() as i32);
            peak_cells
                .entry(key)
                .and_modify(|e| {
                    if h > e.0 {
                        *e = (h, p, qx + qy);
                    }
                })
                .or_insert((h, p, qx + qy));
        }
    }
    if peak_cells.len() < 12 {
        return None;
    }
    let mut ranked: Vec<(f32, Vec3, usize)> = peak_cells.into_values().collect();
    if ranked.len() > 1400 {
        ranked.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
        ranked.truncate(1400);
    }
    let occ_pts: Vec<(Vec3, usize)> = ranked.into_iter().map(|(_, p, q)| (p, q)).collect();

    let target = target_clearance_mm.clamp(0.0, 0.80);
    let ray_back = 7.0_f32;
    let ray_len = 22.0_f32;

    let build_rot_shift_mat = |tx: f32, ty: f32, pitch_deg: f32, roll_deg: f32, s_close: f32| -> Mat4 {
        let q = (Quat::from_axis_angle(u_lat, pitch_deg.to_radians())
            * Quat::from_axis_angle(v_ant, roll_deg.to_radians()))
        .normalize();
        let trans = u_lat * tx + v_ant * ty + close_dir * s_close;
        Mat4::from_translation(pivot + trans) * Mat4::from_quat(q) * Mat4::from_translation(-pivot)
    };

    let eval_pose = |tx: f32, ty: f32, pitch_deg: f32, roll_deg: f32| -> Option<(f32, f32)> {
        if tx.abs() > 1.25 || ty.abs() > 1.25 || pitch_deg.abs() > 3.2 || roll_deg.abs() > 3.2 {
            return None;
        }
        let m = build_rot_shift_mat(tx, ty, pitch_deg, roll_deg, 0.0);
        let mut cls: Vec<(f32, usize)> = Vec::with_capacity(occ_pts.len());
        let mut min_cl = f32::INFINITY;
        for &(p, quad) in &occ_pts {
            let tp = m.transform_point3(p);
            if let Some((toi, _, hit_n)) =
                fixed_col.cast_ray_with_normal(tp - close_dir * ray_back, close_dir, ray_len)
            {
                if hit_n.dot(close_dir) > -0.22 {
                    continue;
                }
                let cl = toi - ray_back;
                if cl.abs() <= 14.0 {
                    min_cl = min_cl.min(cl);
                    cls.push((cl, quad));
                }
            }
        }
        if cls.len() < 12 || !min_cl.is_finite() {
            return None;
        }
        // Axial shift along `close_dir` that places minimum clearance exactly at `target`
        let s_close = min_cl - target;
        let mut quad_w = [0.0_f32; 4];
        let mut quad_min_gap = [f32::INFINITY; 4];
        let mut total_w = 0.0_f32;
        for &(cl, quad) in &cls {
            let gap = (cl - s_close - target).max(0.0);
            quad_min_gap[quad] = quad_min_gap[quad].min(gap);
            let w_tight = (-(gap / 0.10).powi(2)).exp();
            let w_wide = (-(gap / 0.50).powi(2)).exp();
            let w = w_tight + 0.25 * w_wide;
            total_w += w;
            quad_w[quad] += w;
        }
        let w_left = quad_w[0] + quad_w[2];
        let w_right = quad_w[1] + quad_w[3];
        let w_ant = quad_w[0] + quad_w[1];
        let w_post = quad_w[2] + quad_w[3];
        let min_gap_left = quad_min_gap[0].min(quad_min_gap[2]);
        let min_gap_right = quad_min_gap[1].min(quad_min_gap[3]);
        let min_gap_ant = quad_min_gap[0].min(quad_min_gap[1]);
        let min_gap_post = quad_min_gap[2].min(quad_min_gap[3]);
        // Cap gap penalties so edentulous spans or crown-prepped teeth (>= 1.5 mm clearance)
        // never create a false tilt gradient toward empty gingiva.
        let lr_gap_pen = (if min_gap_left.is_finite() { min_gap_left.min(1.80) } else { 1.80 })
            + (if min_gap_right.is_finite() { min_gap_right.min(1.80) } else { 1.80 });
        let ap_gap_pen = (if min_gap_ant.is_finite() { min_gap_ant.min(0.75) } else { 0.75 })
            + (if min_gap_post.is_finite() { min_gap_post.min(0.75) } else { 0.75 });
        let reg = 0.06 * (tx * tx + ty * ty) + 0.035 * (pitch_deg * pitch_deg + roll_deg * roll_deg);
        let score = total_w
            + 14.0 * w_left.min(w_right)
            + 5.0 * w_ant.min(w_post)
            - 14.0 * lr_gap_pen
            - 6.0 * ap_gap_pen
            - reg;
        Some((score, s_close))
    };

    let mut cur = [0.0_f32, 0.0, 0.0, 0.0]; // [tx, ty, pitch_deg, roll_deg]
    let (mut best_score, mut best_s_close) = eval_pose(0.0, 0.0, 0.0, 0.0)?;

    for &p0 in &[-2.8_f32, -1.8, -0.9, 0.0, 0.9, 1.8, 2.8] {
        for &r0 in &[-2.8_f32, -1.8, -0.9, 0.0, 0.9, 1.8, 2.8] {
            if let Some((sc, s_cl)) = eval_pose(0.0, 0.0, p0, r0) {
                if sc > best_score {
                    best_score = sc;
                    best_s_close = s_cl;
                    cur = [0.0, 0.0, p0, r0];
                }
            }
        }
    }

    for &(d_mm, d_deg) in &[
        (0.25_f32, 0.80_f32),
        (0.10_f32, 0.30_f32),
        (0.03_f32, 0.10_f32),
        (0.008_f32, 0.025_f32),
    ] {
        let steps = [d_mm, d_mm, d_deg, d_deg];
        for _iter in 0..5 {
            let mut improved = false;
            for dim in 0..4 {
                for &sign in &[-1.0_f32, 1.0_f32] {
                    let mut cand = cur;
                    cand[dim] += sign * steps[dim];
                    if let Some((sc, s_cl)) = eval_pose(cand[0], cand[1], cand[2], cand[3]) {
                        if sc > best_score + 1e-4 {
                            best_score = sc;
                            best_s_close = s_cl;
                            cur = cand;
                            improved = true;
                        }
                    }
                }
            }
            if !improved {
                break;
            }
        }
    }

    // Exact full-mesh axial seating refinement (all vertices) so zero intermediate vertices penetrate
    let mut delta_mat = build_rot_shift_mat(cur[0], cur[1], cur[2], cur[3], best_s_close);
    let mut probe_mesh = movable_mesh.clone();
    apply_rigid_mat4_to_mesh(&mut probe_mesh, delta_mat);
    let (mut metrics, mut full_scalars) =
        evaluate_arch_occlusion_with_collider(&probe_mesh, &fixed_col, close_dir, target, true);

    for _ in 0..2 {
        if metrics.valid && (metrics.min_clearance_mm - target).abs() > 0.002 {
            let fix_shift = metrics.min_clearance_mm - target;
            let fix_mat = Mat4::from_translation(close_dir * fix_shift);
            delta_mat = fix_mat * delta_mat;
            apply_rigid_mat4_to_mesh(&mut probe_mesh, fix_mat);
            let (re_metrics, re_scalars) =
                evaluate_arch_occlusion_with_collider(&probe_mesh, &fixed_col, close_dir, target, true);
            if re_metrics.valid {
                metrics = re_metrics;
                full_scalars = re_scalars;
            }
        } else {
            break;
        }
    }

    // Fulcrum contact-pivot micro-leveling: if seated at 1 contact, gently pivot around the
    // first contact fulcrum to seat the closest opposite-side cusp into bilateral balance.
    for _ in 0..2 {
        if !metrics.valid || full_scalars.len() != probe_mesh.positions.len() {
            break;
        }
        let mut fulcrum: Option<(f32, Vec3)> = None;
        for (idx, &cl) in full_scalars.iter().enumerate() {
            if cl < 2.95 && (cl - metrics.min_clearance_mm).abs() < 0.02 {
                let err = (cl - metrics.min_clearance_mm).abs();
                if fulcrum.map_or(true, |(best_err, _)| err < best_err) {
                    fulcrum = Some((err, probe_mesh.positions[idx]));
                }
            }
        }
        let Some((_, p_fulcrum)) = fulcrum else {
            break;
        };

        let mut best_opp: Option<(f32, Vec3, f32)> = None;
        for (idx, &cl) in full_scalars.iter().enumerate() {
            if cl >= 2.95 {
                continue;
            }
            let gap_opp = cl - target;
            if gap_opp > 0.02 && gap_opp <= 0.45 {
                let p = probe_mesh.positions[idx];
                let d = p - p_fulcrum;
                let r_perp = d - close_dir * d.dot(close_dir);
                let lever = r_perp.length();
                if lever >= 6.0 && best_opp.map_or(true, |(bg, _, _)| gap_opp < bg) {
                    best_opp = Some((gap_opp, r_perp, lever));
                }
            }
        }
        let Some((gap_opp, r_perp, lever)) = best_opp else {
            break;
        };

        let axis = r_perp.cross(close_dir).normalize_or_zero();
        if axis.length_squared() < 1e-6 {
            break;
        }
        let theta = (gap_opp / lever).atan().clamp(0.0, 1.2_f32.to_radians());
        if theta < 1e-5 {
            break;
        }
        let fulcrum_step = Mat4::from_translation(p_fulcrum)
            * Mat4::from_quat(Quat::from_axis_angle(axis, theta))
            * Mat4::from_translation(-p_fulcrum);

        let mut cand_mesh = probe_mesh.clone();
        apply_rigid_mat4_to_mesh(&mut cand_mesh, fulcrum_step);
        let mut cand_mat = fulcrum_step * delta_mat;
        let (mut cand_metrics, mut cand_scalars) =
            evaluate_arch_occlusion_with_collider(&cand_mesh, &fixed_col, close_dir, target, true);

        if cand_metrics.valid && (cand_metrics.min_clearance_mm - target).abs() > 0.002 {
            let fix_shift = cand_metrics.min_clearance_mm - target;
            let fix_mat = Mat4::from_translation(close_dir * fix_shift);
            cand_mat = fix_mat * cand_mat;
            apply_rigid_mat4_to_mesh(&mut cand_mesh, fix_mat);
            let (re_m, re_s) =
                evaluate_arch_occlusion_with_collider(&cand_mesh, &fixed_col, close_dir, target, true);
            if re_m.valid {
                cand_metrics = re_m;
                cand_scalars = re_s;
            }
        }

        if cand_metrics.valid
            && cand_metrics.max_penetration_mm <= 0.002
            && cand_metrics.contact_points > metrics.contact_points
        {
            delta_mat = cand_mat;
            probe_mesh = cand_mesh;
            metrics = cand_metrics;
            full_scalars = cand_scalars;
        } else {
            break;
        }
    }

    Some((delta_mat, metrics))
}
