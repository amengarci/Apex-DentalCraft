//! Módulo 4 (Puentes y Conectores): Modelado Interactivo de Conectores 3D de 3 Anillos
//! Estilo 3Shape (Nodos sobre Diente A + Nodos Centrales de Ancho/Área + Nodos sobre Diente B),
//! Cálculo Exacto de Área Transversal ($\text{mm}^2$), Cierre de Pónticos y Fusión Watertight sin Pliegues.

use crate::core::case_manager::BridgeConnectorConfig;
use crate::geometry::mesh::{build_orthonormal_basis, smoothstep, MeshCollider, TriMeshData};
use crate::geometry::mesh_ops::{
    close_small_holes_in_mesh, extract_largest_component, extract_ordered_boundary_loops,
};
use glam::{Vec2, Vec3};
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::f32::consts::PI;

#[derive(Debug, Clone)]
pub struct ConnectorFrame {
    pub base_center: Vec3,
    pub center: Vec3,
    pub p_start: Vec3,
    pub p_end: Vec3,
    pub t_axis: Vec3,
    pub u_occ: Vec3,
    pub v_bl: Vec3,
    pub span_mm: f32,
    pub tooth_a_center: Vec3,
    pub tooth_b_center: Vec3,
    pub base_anchor_a: Vec3,
    pub anchor_a: Vec3,
    pub base_anchor_b: Vec3,
    pub anchor_b: Vec3,
    pub ring_a_nodes: [Vec3; 8],
    pub ring_b_nodes: [Vec3; 8],
    pub ring_a_3d: Vec<Vec3>,
    pub ring_c_3d: Vec<Vec3>,
    pub ring_b_3d: Vec<Vec3>,
}

fn proximal_surface_centroid(mesh: &TriMeshData, dir: Vec3) -> Vec3 {
    if mesh.positions.is_empty() {
        return Vec3::ZERO;
    }
    let c = mesh.center();
    let d = if dir.length_squared() > 1e-6 { dir.normalize() } else { Vec3::X };
    let mut projs: Vec<(f32, Vec3)> = mesh
        .positions
        .iter()
        .map(|&p| ((p - c).dot(d), p))
        .collect();
    projs.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
    let k = ((projs.len() as f32 * 0.14).ceil() as usize).clamp(4, projs.len());
    projs.iter().take(k).map(|x| x.1).sum::<Vec3>() / k as f32
}

/// Proyecta un punto objetivo sobre la cara proximal exterior inicial siguiendo `-outward_dir`.
fn project_onto_proximal_surface(col: &MeshCollider, target: Vec3, outward_dir: Vec3) -> Vec3 {
    let dir = if outward_dir.length_squared() > 1e-6 {
        outward_dir.normalize()
    } else {
        Vec3::X
    };
    let origin = target + dir * 4.5;
    if let Some((_, hit)) = col.cast_ray(origin, -dir, 10.0) {
        if hit.distance(target) <= 5.5 {
            return hit;
        }
    }
    col.project_point(target)
}

fn effective_attach_radii(base_radii: &[f32; 8], fallback_radii: &[f32; 8], end_flare: f32) -> [f32; 8] {
    if base_radii.iter().any(|&r| r <= 0.05) {
        let mul = 1.0 + end_flare.clamp(0.05, 0.35);
        let mut out = [1.8_f32; 8];
        for k in 0..8 {
            out[k] = (fallback_radii[k] * mul).clamp(0.65, 5.2);
        }
        out
    } else {
        *base_radii
    }
}

fn effective_scale(raw: f32) -> f32 {
    if raw <= 0.01 {
        1.0
    } else {
        raw.clamp(0.55, 1.85)
    }
}

fn effective_profile_nodes_2d(cfg: &BridgeConnectorConfig) -> [Vec2; 8] {
    let scale = effective_scale(cfg.thickness_scale);
    let mut out = [Vec2::ZERO; 8];
    for k in 0..8 {
        let [du, dv] = cfg.profile_nodes_2d[k];
        if du * du + dv * dv > 1e-4 {
            let p = Vec2::new(du * scale, dv * scale);
            let len = p.length();
            out[k] = if len < 0.35 {
                p.normalize_or_zero() * 0.35
            } else if len > 6.5 {
                p / len * 6.5
            } else {
                p
            };
        } else {
            let th = (k as f32) * std::f32::consts::FRAC_PI_4;
            let r = (cfg.profile_radii_mm[k] * scale).clamp(0.45, 5.8);
            out[k] = Vec2::new(th.cos() * r, th.sin() * r);
        }
    }
    out
}

fn effective_attach_nodes_local(
    nodes: &[[f32; 3]; 8],
    radii: &[f32; 8],
    fallback_radii: &[f32; 8],
    profile_nodes_2d: &[[f32; 2]; 8],
    end_flare: f32,
) -> ([Vec3; 8], [bool; 8]) {
    let eff_r = effective_attach_radii(radii, fallback_radii, end_flare);
    let flare_mul = 1.0 + end_flare.clamp(0.0, 0.45);
    let mut out = [Vec3::ZERO; 8];
    let mut is_free = [false; 8];
    for k in 0..8 {
        let [dx, dy, dz] = nodes[k];
        if dx * dx + dy * dy + dz * dz > 1e-4 {
            out[k] = Vec3::new(dx, dy, dz);
            is_free[k] = true;
        } else {
            let [pu, pv] = profile_nodes_2d[k];
            if pu * pu + pv * pv > 1e-4 {
                out[k] = Vec3::new(
                    (pu * flare_mul).clamp(-5.8, 5.8),
                    (pv * flare_mul).clamp(-5.8, 5.8),
                    0.0,
                );
            } else {
                let th = (k as f32) * std::f32::consts::FRAC_PI_4;
                let r = eff_r[k].clamp(0.45, 5.8);
                out[k] = Vec3::new(th.cos() * r, th.sin() * r, 0.0);
            }
        }
    }
    (out, is_free)
}

/// Extracts the exact cervical margin seam vertices (`!is_external` vertices sharing a triangle
/// with `is_external` vertices) of an abutment crown in a single linear pass.
pub fn extract_margin_seam_points(mesh: &TriMeshData) -> Vec<Vec3> {
    let n = mesh.positions.len();
    if n == 0 || mesh.is_external.len() != n {
        return Vec::new();
    }
    let mut is_seam = vec![false; n];
    let mut count = 0usize;
    for &[a, b, c] in &mesh.indices {
        let (ia, ib, ic) = (a as usize, b as usize, c as usize);
        if ia >= n || ib >= n || ic >= n {
            continue;
        }
        let ea = mesh.is_external[ia];
        let eb = mesh.is_external[ib];
        let ec = mesh.is_external[ic];
        if (ea || eb || ec) && (!ea || !eb || !ec) {
            if !ea && !is_seam[ia] {
                is_seam[ia] = true;
                count += 1;
            }
            if !eb && !is_seam[ib] {
                is_seam[ib] = true;
                count += 1;
            }
            if !ec && !is_seam[ic] {
                is_seam[ic] = true;
                count += 1;
            }
        }
    }
    if count == 0 {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(count);
    for (i, &flag) in is_seam.iter().enumerate() {
        if flag {
            out.push(mesh.positions[i]);
        }
    }
    out
}

/// Lifts any gingival connector contour point cleanly above the abutment's scalloped interproximal
/// cervical margin (`>= min_collar_mm` along `coronal_dir`) so the connector never crosses the
/// margin line or snaps onto the internal intaglio surface.
#[inline]
fn clamp_above_proximal_margin_collar(
    pt: Vec3,
    seam_pts: &[Vec3],
    tooth_ctr: Vec3,
    outward_dir: Vec3,
    coronal_dir: Vec3,
    v_bl: Vec3,
    min_collar_mm: f32,
) -> (Vec3, bool) {
    if seam_pts.is_empty() {
        return (pt, false);
    }
    let mut best_score = f32::INFINITY;
    let mut best_m = seam_pts[0];
    let mut found_prox = false;
    for &mp in seam_pts {
        if (mp - tooth_ctr).dot(outward_dir) < -0.45 {
            continue;
        }
        let rel = pt - mp;
        let dv = rel.dot(v_bl).abs();
        let dt = rel.dot(outward_dir).abs();
        let score = dv + 0.28 * dt;
        if score < best_score {
            best_score = score;
            best_m = mp;
            found_prox = true;
        }
    }
    if !found_prox {
        for &mp in seam_pts {
            let score = (pt - mp).dot(v_bl).abs();
            if score < best_score {
                best_score = score;
                best_m = mp;
            }
        }
    }
    let h = (pt - best_m).dot(coronal_dir);
    if h < min_collar_mm {
        (pt + coronal_dir * (min_collar_mm - h), true)
    } else {
        (pt, false)
    }
}

/// Construye el anillo de unión de 8 nodos libres 3D + 48 puntos suavizados adheridos a la cara externa del diente,
/// respetando automáticamente un collar cervical limpio por encima de la línea de margen en pilares.
#[allow(clippy::too_many_arguments)]
fn build_surface_contour_3d(
    col: Option<&MeshCollider>,
    seam_pts: &[Vec3],
    tooth_ctr: Vec3,
    coronal_dir: Vec3,
    anchor: Vec3,
    outward_dir: Vec3,
    u_occ: Vec3,
    v_bl: Vec3,
    nodes_local: &[Vec3; 8],
    is_free_3d: &[bool; 8],
    anchor_moved: bool,
    scale: f32,
) -> ([Vec3; 8], Vec<Vec3>) {
    let eff_scale = if scale <= 0.01 { 1.0 } else { scale.clamp(0.45, 2.50) };
    let min_collar = 0.26_f32;
    let snap_ext = |raw: Vec3, prefer_closest: bool| -> Vec3 {
        let (lifted, was_lifted) = clamp_above_proximal_margin_collar(
            raw,
            seam_pts,
            tooth_ctr,
            outward_dir,
            coronal_dir,
            v_bl,
            min_collar,
        );
        if let Some(c) = col {
            let mut hit = if prefer_closest && !was_lifted {
                c.project_point(lifted)
            } else {
                project_onto_proximal_surface(c, lifted, outward_dir)
            };
            if !seam_pts.is_empty() {
                let (re_lifted, re_clamped) = clamp_above_proximal_margin_collar(
                    hit,
                    seam_pts,
                    tooth_ctr,
                    outward_dir,
                    coronal_dir,
                    v_bl,
                    min_collar - 0.02,
                );
                if re_clamped {
                    hit = project_onto_proximal_surface(c, re_lifted, outward_dir);
                    let (final_pt, _) = clamp_above_proximal_margin_collar(
                        hit,
                        seam_pts,
                        tooth_ctr,
                        outward_dir,
                        coronal_dir,
                        v_bl,
                        min_collar - 0.04,
                    );
                    hit = final_pt;
                }
            }
            hit
        } else {
            lifted
        }
    };

    let mut nodes_3d = [Vec3::ZERO; 8];
    for k in 0..8 {
        let loc = nodes_local[k] * eff_scale;
        let raw_pt = anchor + u_occ * loc.x + v_bl * loc.y + outward_dir * loc.z;
        nodes_3d[k] = snap_ext(raw_pt, is_free_3d[k] || anchor_moved);
    }

    let n_ctrl = 8usize;
    let n_out = 48usize;
    let mut curve = Vec::with_capacity(n_out);
    for s in 0..n_out {
        let u = (s as f32) / (n_out as f32) * (n_ctrl as f32);
        let seg = (u.floor() as usize) % n_ctrl;
        let t = u - u.floor();
        let p0 = nodes_3d[(seg + n_ctrl - 1) % n_ctrl];
        let p1 = nodes_3d[seg];
        let p2 = nodes_3d[(seg + 1) % n_ctrl];
        let p3 = nodes_3d[(seg + 2) % n_ctrl];
        let t2 = t * t;
        let t3 = t2 * t;
        let pt = 0.5
            * ((2.0 * p1)
                + (-p0 + p2) * t
                + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
                + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3);
        curve.push(snap_ext(pt, true));
    }

    // Three gentle cyclic smoothing passes keeping every sample cleanly above the cervical margin collar
    for _ in 0..3 {
        let prev = curve.clone();
        for s in 0..n_out {
            let p_prev = prev[(s + n_out - 1) % n_out];
            let p_next = prev[(s + 1) % n_out];
            let smooth = p_prev * 0.24 + prev[s] * 0.52 + p_next * 0.24;
            curve[s] = snap_ext(smooth, true);
        }
    }

    (nodes_3d, curve)
}

/// Calcula el marco anatómico de 3 anillos (`Ring A`, `Centro`, `Ring B`) reutilizando BVH ya construidos.
pub fn compute_connector_frame_with_colliders(
    mesh_a: &TriMeshData,
    col_a: Option<&MeshCollider>,
    mesh_b: &TriMeshData,
    col_b: Option<&MeshCollider>,
    insertion_axis: Vec3,
    cfg: &BridgeConnectorConfig,
) -> ConnectorFrame {
    let ca = mesh_a.center();
    let cb = mesh_b.center();
    let mut t_axis = (cb - ca).normalize_or_zero();
    if t_axis.length_squared() < 1e-6 {
        t_axis = Vec3::X;
    }

    let pa_prox = proximal_surface_centroid(mesh_a, t_axis);
    let pb_prox = proximal_surface_centroid(mesh_b, -t_axis);
    let base_center = 0.5 * (pa_prox + pb_prox);
    let center = base_center + Vec3::from_array(cfg.center_offset);

    let ax = if insertion_axis.length_squared() > 1e-6 {
        insertion_axis.normalize()
    } else {
        Vec3::Z
    };
    let u_raw = ax - t_axis * ax.dot(t_axis);
    let u_occ = if u_raw.length_squared() > 1e-5 {
        u_raw.normalize()
    } else {
        build_orthonormal_basis(t_axis).0
    };
    // Base dextrógira: t_axis × u_occ = v_bl  =>  (u_occ, v_bl, t_axis) mano derecha
    let v_bl = t_axis.cross(u_occ).normalize_or_zero();

    let base_anchor_a = if let Some(c) = col_a {
        project_onto_proximal_surface(c, pa_prox, t_axis)
    } else {
        pa_prox
    };
    let off_a = Vec3::from_array(cfg.attach_a_offset);
    let a_moved = off_a.length_squared() > 1e-6;
    let raw_anchor_a = base_anchor_a + off_a;
    let anchor_a = if let Some(c) = col_a {
        if a_moved {
            c.project_point(raw_anchor_a)
        } else {
            project_onto_proximal_surface(c, raw_anchor_a, t_axis)
        }
    } else {
        raw_anchor_a
    };

    let base_anchor_b = if let Some(c) = col_b {
        project_onto_proximal_surface(c, pb_prox, -t_axis)
    } else {
        pb_prox
    };
    let off_b = Vec3::from_array(cfg.attach_b_offset);
    let b_moved = off_b.length_squared() > 1e-6;
    let raw_anchor_b = base_anchor_b + off_b;
    let anchor_b = if let Some(c) = col_b {
        if b_moved {
            c.project_point(raw_anchor_b)
        } else {
            project_onto_proximal_surface(c, raw_anchor_b, -t_axis)
        }
    } else {
        raw_anchor_b
    };

    let (nodes_a_local, free_a) = effective_attach_nodes_local(
        &cfg.attach_a_nodes_local,
        &cfg.attach_a_radii_mm,
        &cfg.profile_radii_mm,
        &cfg.profile_nodes_2d,
        cfg.end_flare,
    );
    let (nodes_b_local, free_b) = effective_attach_nodes_local(
        &cfg.attach_b_nodes_local,
        &cfg.attach_b_radii_mm,
        &cfg.profile_radii_mm,
        &cfg.profile_nodes_2d,
        cfg.end_flare,
    );
    let global_sc = effective_scale(cfg.thickness_scale);
    let scale_a = (effective_scale(cfg.attach_a_scale) * global_sc).clamp(0.45, 2.50);
    let scale_b = (effective_scale(cfg.attach_b_scale) * global_sc).clamp(0.45, 2.50);

    let seam_a = extract_margin_seam_points(mesh_a);
    let seam_b = extract_margin_seam_points(mesh_b);
    let coronal_a = if !seam_a.is_empty() {
        let sc = seam_a.iter().copied().sum::<Vec3>() / seam_a.len() as f32;
        if (ca - sc).dot(u_occ) >= 0.0 { u_occ } else { -u_occ }
    } else {
        u_occ
    };
    let coronal_b = if !seam_b.is_empty() {
        let sc = seam_b.iter().copied().sum::<Vec3>() / seam_b.len() as f32;
        if (cb - sc).dot(u_occ) >= 0.0 { u_occ } else { -u_occ }
    } else {
        u_occ
    };

    let (ring_a_nodes, ring_a_3d) = build_surface_contour_3d(
        col_a,
        &seam_a,
        ca,
        coronal_a,
        anchor_a,
        t_axis,
        u_occ,
        v_bl,
        &nodes_a_local,
        &free_a,
        a_moved,
        scale_a,
    );
    let (ring_b_nodes, ring_b_3d) = build_surface_contour_3d(
        col_b,
        &seam_b,
        cb,
        coronal_b,
        anchor_b,
        -t_axis,
        u_occ,
        v_bl,
        &nodes_b_local,
        &free_b,
        b_moved,
        scale_b,
    );

    // Keep the gingival arch of the central waist (`ring_c_3d`) smooth relative to clamped
    // abutment collars so the underside never kinks downward right next to a margin.
    let shared_coronal = if !seam_a.is_empty() { coronal_a } else { coronal_b };
    let ring_c_3d: Vec<Vec3> = sample_profile_2d(cfg, 48)
        .into_iter()
        .enumerate()
        .map(|(k, p)| {
            let mut wc = center + u_occ * p.x + v_bl * p.y;
            if (!seam_a.is_empty() || !seam_b.is_empty())
                && k < ring_a_3d.len()
                && k < ring_b_3d.len()
            {
                let end_mid = 0.5 * (ring_a_3d[k] + ring_b_3d[k]);
                let sag = (wc - end_mid).dot(shared_coronal);
                if sag < -0.32 {
                    wc += shared_coronal * (-0.32 - sag);
                }
            }
            wc
        })
        .collect();

    let span_mm = anchor_a.distance(anchor_b).max(2.0);
    let p_start = anchor_a - t_axis * 0.35;
    let p_end = anchor_b + t_axis * 0.35;

    ConnectorFrame {
        base_center,
        center,
        p_start,
        p_end,
        t_axis,
        u_occ,
        v_bl,
        span_mm,
        tooth_a_center: ca,
        tooth_b_center: cb,
        base_anchor_a,
        anchor_a,
        base_anchor_b,
        anchor_b,
        ring_a_nodes,
        ring_b_nodes,
        ring_a_3d,
        ring_c_3d,
        ring_b_3d,
    }
}

/// Calcula el marco anatómico de 3 anillos (`Ring A sobre Diente A`, `Centro`, `Ring B sobre Diente B`).
pub fn compute_connector_frame(
    mesh_a: &TriMeshData,
    mesh_b: &TriMeshData,
    insertion_axis: Vec3,
    cfg: &BridgeConnectorConfig,
) -> ConnectorFrame {
    let col_a = MeshCollider::from_mesh(mesh_a);
    let col_b = MeshCollider::from_mesh(mesh_b);
    compute_connector_frame_with_colliders(
        mesh_a,
        col_a.as_ref(),
        mesh_b,
        col_b.as_ref(),
        insertion_axis,
        cfg,
    )
}

/// Evalúa la curva cerrada suave (Catmull-Rom periódica) de los 8 nodos libres 2D del perfil central (`u_occ`, `v_bl`).
pub fn sample_profile_2d(cfg: &BridgeConnectorConfig, n_samples: usize) -> Vec<Vec2> {
    let n_ctrl = 8usize;
    let ctrl_pts = effective_profile_nodes_2d(cfg);

    let n_out = n_samples.max(16);
    let mut out = Vec::with_capacity(n_out);
    for s in 0..n_out {
        let u = (s as f32) / (n_out as f32) * (n_ctrl as f32);
        let seg = (u.floor() as usize) % n_ctrl;
        let t = u - u.floor();
        let p0 = ctrl_pts[(seg + n_ctrl - 1) % n_ctrl];
        let p1 = ctrl_pts[seg];
        let p2 = ctrl_pts[(seg + 1) % n_ctrl];
        let p3 = ctrl_pts[(seg + 2) % n_ctrl];
        let t2 = t * t;
        let t3 = t2 * t;
        let pt = 0.5
            * ((2.0 * p1)
                + (-p0 + p2) * t
                + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
                + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3);
        out.push(pt);
    }
    out
}

/// Área transversal exacta en $\text{mm}^2$ en el cuello central del conector (Fórmula de Gauss / Shoelace).
pub fn compute_cross_section_area_mm2(cfg: &BridgeConnectorConfig) -> f32 {
    let pts = sample_profile_2d(cfg, 64);
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut acc = 0.0_f64;
    for i in 0..n {
        let a = pts[i].as_dvec2();
        let b = pts[(i + 1) % n].as_dvec2();
        acc += a.x * b.y - b.x * a.y;
    }
    (0.5 * acc).abs() as f32
}

/// Altura ocluso-gingival y ancho vestíbulo-lingual del perfil del conector central (mm).
pub fn compute_profile_dimensions_mm(cfg: &BridgeConnectorConfig) -> (f32, f32) {
    let pts = sample_profile_2d(cfg, 64);
    let mut min_u = f32::INFINITY;
    let mut max_u = f32::NEG_INFINITY;
    let mut min_v = f32::INFINITY;
    let mut max_v = f32::NEG_INFINITY;
    for p in pts {
        min_u = min_u.min(p.x);
        max_u = max_u.max(p.x);
        min_v = min_v.min(p.y);
        max_v = max_v.max(p.y);
    }
    ((max_u - min_u).max(0.0), (max_v - min_v).max(0.0))
}

/// Posiciones 3D en mundo de los 8 nodos perimetrales libres del cuello central y del nodo central.
pub fn control_node_positions_3d(frame: &ConnectorFrame, cfg: &BridgeConnectorConfig) -> ([Vec3; 8], Vec3) {
    let p2d = effective_profile_nodes_2d(cfg);
    let mut nodes = [Vec3::ZERO; 8];
    for k in 0..8 {
        nodes[k] = frame.center + frame.u_occ * p2d[k].x + frame.v_bl * p2d[k].y;
    }
    (nodes, frame.center)
}

/// Puntos 3D del anillo ecuatorial (cintura central) del conector para resaltado visual.
pub fn build_connector_waist_ring_3d(frame: &ConnectorFrame, _cfg: &BridgeConnectorConfig) -> Vec<Vec3> {
    frame.ring_c_3d.clone()
}

/// Construye un conector anatómico 3D cerrado que interpola suavemente los 3 anillos (`Ring A -> Ring C -> Ring B`).
pub fn build_connector_mesh(frame: &ConnectorFrame, _cfg: &BridgeConnectorConfig) -> TriMeshData {
    let sides = frame.ring_c_3d.len().max(16);
    let n_rings = 21usize;

    let in_ctr_a = {
        let d = (frame.tooth_a_center - frame.anchor_a).normalize_or_zero();
        if d.length_squared() > 1e-6 { d } else { -frame.t_axis }
    };
    let in_ctr_b = {
        let d = (frame.tooth_b_center - frame.anchor_b).normalize_or_zero();
        if d.length_squared() > 1e-6 { d } else { frame.t_axis }
    };

    let ring_a: Vec<Vec3> = if frame.ring_a_3d.len() == sides {
        frame
            .ring_a_3d
            .iter()
            .map(|&p| {
                let d = (frame.tooth_a_center - p).normalize_or_zero();
                let in_dir = if d.length_squared() > 1e-6 { d } else { -frame.t_axis };
                p + in_dir * 0.35
            })
            .collect()
    } else {
        frame.ring_c_3d.iter().map(|&p| p - frame.t_axis * 2.0).collect()
    };
    let ring_b: Vec<Vec3> = if frame.ring_b_3d.len() == sides {
        frame
            .ring_b_3d
            .iter()
            .map(|&p| {
                let d = (frame.tooth_b_center - p).normalize_or_zero();
                let in_dir = if d.length_squared() > 1e-6 { d } else { frame.t_axis };
                p + in_dir * 0.35
            })
            .collect()
    } else {
        frame.ring_c_3d.iter().map(|&p| p + frame.t_axis * 2.0).collect()
    };

    let mut positions = Vec::with_capacity(n_rings * sides + 2);
    let mut indices = Vec::with_capacity((n_rings - 1) * sides * 2 + sides * 2);

    for ir in 0..n_rings {
        let t = (ir as f32) / ((n_rings - 1) as f32);
        let omt = 1.0 - t;
        for s in 0..sides {
            let p0 = ring_a[s];
            let pm = frame.ring_c_3d[s];
            let p2 = ring_b[s];
            let b1 = 2.0 * pm - 0.5 * (p0 + p2);
            let mut pt = p0 * (omt * omt) + b1 * (2.0 * omt * t) + p2 * (t * t);
            // Bisel redondeado sutil en extremos de inserción dentro de las coronas
            let edge = (2.0 * t - 1.0).abs();
            if edge > 0.90 {
                let end_ctr = frame.anchor_a * omt + frame.anchor_b * t;
                let shrink = (1.0 - ((edge - 0.90) / 0.10).powi(2) * 0.18).clamp(0.75, 1.0);
                pt = end_ctr + (pt - end_ctr) * shrink;
            }
            positions.push(pt);
        }
    }

    for ir in 0..(n_rings - 1) {
        let base_a = (ir * sides) as u32;
        let base_b = ((ir + 1) * sides) as u32;
        for s in 0..sides {
            let ns = (s + 1) % sides;
            let a0 = base_a + s as u32;
            let a1 = base_a + ns as u32;
            let b0 = base_b + s as u32;
            let b1 = base_b + ns as u32;
            indices.push([a0, a1, b1]);
            indices.push([a0, b1, b0]);
        }
    }

    let c_start = positions.len() as u32;
    positions.push(frame.anchor_a + in_ctr_a * 0.48);
    let c_end = positions.len() as u32;
    positions.push(frame.anchor_b + in_ctr_b * 0.48);
    let last_base = ((n_rings - 1) * sides) as u32;
    for s in 0..sides {
        let ns = (s + 1) % sides;
        indices.push([c_start, ns as u32, s as u32]);
        indices.push([c_end, last_base + s as u32, last_base + ns as u32]);
    }

    let mut out = TriMeshData::new(positions, indices);
    out.ensure_outward_winding_if_closed();
    out
}

/// Garantiza que un póntico (que no tiene margen cervical) sea un sólido cerrado 100% watertight.
pub fn ensure_pontic_closed(mesh: &TriMeshData) -> TriMeshData {
    if mesh.is_empty() {
        return mesh.clone();
    }
    let audit = mesh.inspect_cam();
    if audit.watertight {
        let mut out = mesh.clone();
        out.ensure_outward_winding_if_closed();
        return out;
    }
    let (mut closed, _) = close_small_holes_in_mesh(mesh, false);
    closed.ensure_outward_winding_if_closed();
    closed
}

/// Zipper topológico cíclico entre `ring_a` (borde abierto del diente) y `ring_b` (anillo del tubo conector).
fn zipper_stitch_loops(
    positions: &[Vec3],
    ring_a: &[u32],
    ring_b: &[u32],
) -> Vec<[u32; 3]> {
    let na = ring_a.len();
    let nb = ring_b.len();
    if na < 3 || nb < 3 {
        return Vec::new();
    }
    let mut tris = Vec::with_capacity(na + nb);
    let mut ia = 0usize;
    let mut jb = 0usize;
    while ia < na || jb < nb {
        let ac = ring_a[ia % na];
        let bc = ring_b[jb % nb];
        let an = ring_a[(ia + 1) % na];
        let bn = ring_b[(jb + 1) % nb];

        let take_a = if ia == na {
            false
        } else if jb == nb {
            true
        } else {
            let d_a = positions[an as usize].distance_squared(positions[bc as usize]);
            let d_b = positions[ac as usize].distance_squared(positions[bn as usize]);
            d_a <= d_b
        };

        if take_a {
            tris.push([an, ac, bc]);
            ia += 1;
        } else {
            tris.push([ac, bc, bn]);
            jb += 1;
        }
    }
    tris
}

fn orient_and_rotate_loop_for_zipper(
    mesh: &TriMeshData,
    loop_verts: &mut Vec<u32>,
    origin: Vec3,
    u_occ: Vec3,
    _v_bl: Vec3,
) {
    if loop_verts.len() < 3 {
        return;
    }
    let best_start = loop_verts
        .iter()
        .enumerate()
        .max_by(|(_, &va), (_, &vb)| {
            let da = (mesh.positions[va as usize] - origin).dot(u_occ);
            let db = (mesh.positions[vb as usize] - origin).dot(u_occ);
            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(idx, _)| idx)
        .unwrap_or(0);
    loop_verts.rotate_left(best_start);
}

/// Muestrea una polilínea cerrada 3D exactamente en los `n_out` ángulos CCW del plano `(u_occ, v_bl)`
/// para que cada anillo extremo del conector siga de cerca el agujero perforado en la superficie curva.
fn sample_closed_3d_loop_at_angles(
    pts: &[Vec3],
    origin: Vec3,
    u_occ: Vec3,
    v_bl: Vec3,
    n_out: usize,
) -> Vec<Vec3> {
    let m = pts.len();
    if m < 3 || n_out == 0 {
        return Vec::new();
    }
    let p2: Vec<Vec2> = pts
        .iter()
        .map(|&p| {
            let d = p - origin;
            Vec2::new(d.dot(u_occ), d.dot(v_bl))
        })
        .collect();

    let mut out = Vec::with_capacity(n_out);
    for k in 0..n_out {
        let th = (k as f32) * (2.0 * PI / n_out as f32);
        let dir = Vec2::new(th.cos(), th.sin());
        let mut best_t = f32::INFINITY;
        let mut best_p3 = None;

        for i in 0..m {
            let j = (i + 1) % m;
            let a = p2[i];
            let b = p2[j];
            let ab = b - a;
            // Resolver t * dir = a + s * ab => t * (dir × ab) = (a × ab), s * (dir × ab) = (a × dir)
            let denom = dir.x * ab.y - dir.y * ab.x;
            if denom.abs() > 1e-6 {
                let s = (a.x * dir.y - a.y * dir.x) / denom;
                let t = (a.x * ab.y - a.y * ab.x) / denom;
                if s >= -0.02 && s <= 1.02 && t > 0.05 && t < best_t {
                    best_t = t;
                    best_p3 = Some(pts[i].lerp(pts[j], s.clamp(0.0, 1.0)));
                }
            }
        }

        if let Some(p) = best_p3 {
            out.push(p);
        } else {
            // Respaldo angular más cercano si ningún rayo cruzó por borde paralelo
            let fallback = pts
                .iter()
                .zip(p2.iter())
                .max_by(|(_, a), (_, b)| {
                    let da = a.normalize_or_zero().dot(dir);
                    let db = b.normalize_or_zero().dot(dir);
                    da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                })
                .map(|(&p3, _)| p3)
                .unwrap_or(pts[0]);
            out.push(fallback);
        }
    }

    // Three cyclic smoothing passes to absorb discrete triangle facets along the punched contour
    for _ in 0..3 {
        let prev = out.clone();
        for k in 0..n_out {
            let p_prev = prev[(k + n_out - 1) % n_out];
            let p_next = prev[(k + 1) % n_out];
            out[k] = p_prev * 0.24 + prev[k] * 0.52 + p_next * 0.24;
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn build_adaptive_bridge_tube(
    sampled_a: &[Vec3],
    sampled_b: &[Vec3],
    opt_ring_c: Option<&[Vec3]>,
    t_axis: Vec3,
) -> TriMeshData {
    let sides = sampled_a
        .len()
        .min(sampled_b.len())
        .min(opt_ring_c.map(|r| r.len()).unwrap_or(usize::MAX));
    if sides < 4 {
        return TriMeshData::default();
    }
    let mut start_ring = Vec::with_capacity(sides);
    let mut mid_ring = Vec::with_capacity(sides);
    let mut end_ring = Vec::with_capacity(sides);
    let mut max_gap = 0.0_f32;

    for k in 0..sides {
        let pa = sampled_a[k];
        let pb = sampled_b[k];
        let chord = pb - pa;
        let gap_k = chord.length();
        max_gap = max_gap.max(gap_k);
        let span_k = chord.dot(t_axis);

        let mut p0 = pa.lerp(pb, 0.12);
        let mut p2 = pb.lerp(pa, 0.12);
        let chord_mid = 0.5 * (p0 + p2);

        let pm = if let Some(rc) = opt_ring_c {
            if span_k > 0.55 {
                let blend = smoothstep(0.55, 1.25, span_k);
                if span_k > 0.72 {
                    let adv_a = (p0 - pa).dot(t_axis);
                    if adv_a < 0.24 {
                        p0 = pa + t_axis * (0.24_f32.min(span_k * 0.30));
                    }
                    let adv_b = (p2 - pb).dot(-t_axis);
                    if adv_b < 0.24 {
                        p2 = pb + (-t_axis) * (0.24_f32.min(span_k * 0.30));
                    }
                }
                chord_mid.lerp(rc[k], blend)
            } else {
                chord_mid
            }
        } else {
            chord_mid
        };

        start_ring.push(p0);
        mid_ring.push(pm);
        end_ring.push(p2);
    }

    // Use adaptive ring density matching ~0.16 mm step so smoothing & sculpting flow evenly across connector seams.
    let n_rings = ((max_gap / 0.16).round() as usize).clamp(7, 21);
    let mut positions = Vec::with_capacity(n_rings * sides);
    let mut indices = Vec::with_capacity((n_rings - 1) * sides * 2);
    for ir in 0..n_rings {
        let t = (ir as f32) / ((n_rings - 1) as f32);
        let omt = 1.0 - t;
        for k in 0..sides {
            let p0 = start_ring[k];
            let pm = mid_ring[k];
            let p2 = end_ring[k];
            let b1 = 2.0 * pm - 0.5 * (p0 + p2);
            positions.push(p0 * (omt * omt) + b1 * (2.0 * omt * t) + p2 * (t * t));
        }
    }

    for ir in 0..(n_rings - 1) {
        let base_a = (ir * sides) as u32;
        let base_b = ((ir + 1) * sides) as u32;
        for s in 0..sides {
            let ns = (s + 1) % sides;
            let a0 = base_a + s as u32;
            let a1 = base_a + ns as u32;
            let b0 = base_b + s as u32;
            let b1 = base_b + ns as u32;
            indices.push([a0, a1, b1]);
            indices.push([a0, b1, b0]);
        }
    }

    TriMeshData::new(positions, indices)
}

fn aabb_dist(p: Vec3, mn: Vec3, mx: Vec3) -> f32 {
    let dx = (mn.x - p.x).max(0.0).max(p.x - mx.x);
    let dy = (mn.y - p.y).max(0.0).max(p.y - mx.y);
    let dz = (mn.z - p.z).max(0.0).max(p.z - mx.z);
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn point_in_poly_2d(p: Vec2, poly: &[Vec2]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    let mut inside = false;
    let n = poly.len();
    let mut j = n - 1;
    for i in 0..n {
        let a = poly[i];
        let b = poly[j];
        let cond = (a.y > p.y) != (b.y > p.y);
        if cond {
            let x_int = (b.x - a.x) * (p.y - a.y) / (b.y - a.y + 1e-12) + a.x;
            if p.x < x_int {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

fn min_dist_to_poly_2d(p: Vec2, poly: &[Vec2]) -> f32 {
    let n = poly.len();
    if n < 2 {
        return f32::INFINITY;
    }
    let mut best = f32::INFINITY;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let ab = b - a;
        let den = ab.length_squared();
        let t = if den > 1e-10 {
            ((p - a).dot(ab) / den).clamp(0.0, 1.0)
        } else {
            0.0
        };
        best = best.min(p.distance(a + ab * t));
    }
    best
}

#[inline]
fn aabb_gap(a_mn: Vec3, a_mx: Vec3, b_mn: Vec3, b_mx: Vec3) -> f32 {
    let dx = (a_mn.x - b_mx.x).max(b_mn.x - a_mx.x).max(0.0);
    let dy = (a_mn.y - b_mx.y).max(b_mn.y - a_mx.y).max(0.0);
    let dz = (a_mn.z - b_mx.z).max(b_mn.z - a_mx.z).max(0.0);
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Abre un disco limpio único que unifica tanto la zona del **conector** (`opt_contour_3d`)
/// como cualquier zona de **contacto/solape interproximal** (< 0.16 mm o dentro de `other_col`),
/// preservando intactos los bordes previos, el intaglio y los márgenes cervicales.
#[allow(clippy::too_many_arguments)]
fn punch_proximal_contact_or_connector_disk(
    unit_mesh: &TriMeshData,
    other_mn: Vec3,
    other_mx: Vec3,
    other_col: Option<&MeshCollider>,
    other_center: Vec3,
    anchor: Vec3,
    outward_dir: Vec3,
    u_occ: Vec3,
    v_bl: Vec3,
    opt_contour_3d: Option<&[Vec3]>,
    is_pontic: bool,
) -> Option<(TriMeshData, Vec<u32>, usize)> {
    let clean = unit_mesh.weld_vertices_preserve_watertight(1e-4);
    let nf = clean.indices.len();
    if nf < 12 {
        return None;
    }
    let existing_loops = extract_ordered_boundary_loops(&clean);
    let existing_boundary_pts: Vec<Vec3> = existing_loops
        .iter()
        .flatten()
        .map(|&vi| clean.positions[vi as usize])
        .collect();

    let (mn, mx) = clean.bounds();
    let unit_ctr = clean.center();
    let occ_span = (mx - mn).dot(u_occ).abs().max(4.0);
    let prox_dir = {
        let d = (other_center - unit_ctr).normalize_or_zero();
        if d.length_squared() > 1e-6 { d } else { outward_dir }
    };
    let anchor_dir = {
        let d = (anchor - unit_ctr).normalize_or_zero();
        if d.length_squared() > 1e-6 && d.dot(outward_dir) < 0.70 {
            d
        } else {
            outward_dir
        }
    };
    let lu_raw = u_occ - anchor_dir * u_occ.dot(anchor_dir);
    let lu = if lu_raw.length_squared() > 1e-5 {
        lu_raw.normalize()
    } else {
        build_orthonormal_basis(anchor_dir).0
    };
    let lv = anchor_dir.cross(lu).normalize_or_zero();

    let poly2d: Option<Vec<Vec2>> = opt_contour_3d.filter(|c| c.len() >= 8).map(|c| {
        c.iter()
            .map(|&p| {
                let r = p - anchor;
                Vec2::new(r.dot(lu), r.dot(lv))
            })
            .collect()
    });
    let _ = v_bl;

    let mut face_centers = Vec::with_capacity(nf);
    let mut face_normals = Vec::with_capacity(nf);
    for &[a, b, c] in &clean.indices {
        let pa = clean.positions[a as usize];
        let pb = clean.positions[b as usize];
        let pc = clean.positions[c as usize];
        face_centers.push((pa + pb + pc) / 3.0);
        face_normals.push((pb - pa).cross(pc - pa).normalize_or_zero());
    }

    // Protect a 1-ring external cervical collar buffer above `!is_external` margin vertices on
    // abutments so the punched connector hole never tears directly into the margin strip.
    let n_v = clean.positions.len();
    let mut margin_collar_v = vec![false; n_v];
    if !is_pontic && clean.is_external.len() == n_v && clean.is_external.iter().any(|&e| !e) {
        for &[a, b, c] in &clean.indices {
            let (ia, ib, ic) = (a as usize, b as usize, c as usize);
            if ia < n_v && ib < n_v && ic < n_v {
                let any_locked =
                    !clean.is_external[ia] || !clean.is_external[ib] || !clean.is_external[ic];
                if any_locked {
                    margin_collar_v[ia] = true;
                    margin_collar_v[ib] = true;
                    margin_collar_v[ic] = true;
                }
            }
        }
    }

    let check_contact = other_col.is_some() && aabb_gap(mn, mx, other_mn, other_mx) <= 0.22;
    let mut eligible = vec![false; nf];
    let mut contact_mask = vec![false; nf];
    let mut conn_mask = vec![false; nf];
    let mut raw = vec![false; nf];
    let mut best_contact_seed: Option<(usize, f32)> = None;
    let mut best_conn_seed: Option<(usize, f32)> = None;

    for fi in 0..nf {
        let tri = clean.indices[fi];
        let touches_existing_hole = tri.iter().any(|&vi| {
            let vp = clean.positions[vi as usize];
            existing_boundary_pts
                .iter()
                .any(|&bp| bp.distance_squared(vp) < 0.08 * 0.08)
        });
        if touches_existing_hole {
            continue;
        }
        if !is_pontic {
            let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            let all_ext = clean.is_external.get(i0).copied().unwrap_or(true)
                && clean.is_external.get(i1).copied().unwrap_or(true)
                && clean.is_external.get(i2).copied().unwrap_or(true);
            if !all_ext || margin_collar_v[i0] || margin_collar_v[i1] || margin_collar_v[i2] {
                continue;
            }
        }
        eligible[fi] = true;

        let fc = face_centers[fi];
        let fnm = face_normals[fi];

        if check_contact {
            if let Some(ocol) = other_col {
                let sample_pts = [
                    fc,
                    clean.positions[tri[0] as usize],
                    clean.positions[tri[1] as usize],
                    clean.positions[tri[2] as usize],
                ];
                let mut is_touch = false;
                let mut best_q = f32::INFINITY;
                for &q in &sample_pts {
                    let db = aabb_dist(q, other_mn, other_mx);
                    if db > 0.18 {
                        continue;
                    }
                    if db == 0.0 && ocol.contains_point_closed(q) {
                        is_touch = true;
                        best_q = -1.0;
                        break;
                    }
                    let d = ocol.closest_point_and_dist(q).1;
                    if d < 0.16 && (fc - unit_ctr).dot(prox_dir) > -0.25 {
                        is_touch = true;
                        best_q = best_q.min(d);
                    }
                }
                if is_touch {
                    contact_mask[fi] = true;
                    raw[fi] = true;
                    let score = best_q - 0.15 * (fc - unit_ctr).dot(prox_dir);
                    if best_contact_seed.map(|(_, bs)| score < bs).unwrap_or(true) {
                        best_contact_seed = Some((fi, score));
                    }
                }
            }
        }

        if let Some(p2_poly) = &poly2d {
            if fnm.dot(anchor_dir) >= -0.15
                && (fc - unit_ctr).dot(anchor_dir) >= 0.08
                && (fc - anchor).dot(anchor_dir) >= -2.2
            {
                let cerv_guard = !is_pontic
                    && outward_dir.dot(u_occ).abs() < 0.5
                    && (fc - anchor).dot(u_occ) < -(occ_span * 0.42);
                if !cerv_guard {
                    let rel = fc - anchor;
                    let pt2 = Vec2::new(rel.dot(lu), rel.dot(lv));
                    let inside = point_in_poly_2d(pt2, p2_poly);
                    let edge_d = min_dist_to_poly_2d(pt2, p2_poly);
                    if inside || (rel.dot(anchor_dir) > -0.15 && edge_d <= 0.14) {
                        conn_mask[fi] = true;
                        raw[fi] = true;
                        let score = pt2.length() - 0.18 * rel.dot(anchor_dir);
                        if best_conn_seed.map(|(_, bs)| score < bs).unwrap_or(true) {
                            best_conn_seed = Some((fi, score));
                        }
                    }
                }
            }
        }
    }

    let (seed_fi, _) = best_contact_seed.or(best_conn_seed)?;

    let mut e2f: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(nf * 3);
    for (fi, &[a, b, c]) in clean.indices.iter().enumerate() {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let k = if u < v { (u, v) } else { (v, u) };
            e2f.entry(k).or_default().push(fi);
        }
    }

    // Etiquetar componentes conexas de `raw`; si el contacto y el conector están ligeramente separados,
    // puentearlos sobre caras proximales externas válidas para abrir un solo disco limpio.
    let mut comp_id = vec![usize::MAX; nf];
    let mut comps: Vec<Vec<usize>> = Vec::new();
    for start in 0..nf {
        if !raw[start] || comp_id[start] != usize::MAX {
            continue;
        }
        let cid = comps.len();
        let mut list = Vec::new();
        let mut q = VecDeque::new();
        comp_id[start] = cid;
        q.push_back(start);
        while let Some(fi) = q.pop_front() {
            list.push(fi);
            let [a, b, c] = clean.indices[fi];
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let k = if u < v { (u, v) } else { (v, u) };
                if let Some(neighs) = e2f.get(&k) {
                    for &nj in neighs {
                        if raw[nj] && comp_id[nj] == usize::MAX {
                            comp_id[nj] = cid;
                            q.push_back(nj);
                        }
                    }
                }
            }
        }
        comps.push(list);
    }

    let main_cid = comp_id[seed_fi];
    if comps.len() > 1 {
        let mut parent = vec![usize::MAX; nf];
        let mut visited = vec![false; nf];
        let mut bfs = VecDeque::new();
        for &fi in &comps[main_cid] {
            visited[fi] = true;
            parent[fi] = fi;
            bfs.push_back(fi);
        }
        let mut found_targets: HashMap<usize, usize> = HashMap::new();
        while let Some(fi) = bfs.pop_front() {
            if comp_id[fi] != usize::MAX && comp_id[fi] != main_cid {
                found_targets.entry(comp_id[fi]).or_insert(fi);
                if found_targets.len() == comps.len() - 1 {
                    break;
                }
            }
            let [a, b, c] = clean.indices[fi];
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let k = if u < v { (u, v) } else { (v, u) };
                if let Some(neighs) = e2f.get(&k) {
                    for &nj in neighs {
                        if !visited[nj] && eligible[nj] {
                            let fc = face_centers[nj];
                            if raw[nj] || (fc - unit_ctr).dot(prox_dir) > -0.25 {
                                visited[nj] = true;
                                parent[nj] = fi;
                                bfs.push_back(nj);
                            }
                        }
                    }
                }
            }
        }
        for (_cid, mut cur) in found_targets {
            while cur != parent[cur] && parent[cur] != usize::MAX {
                raw[cur] = true;
                let [a, b, c] = clean.indices[cur];
                for (u, v) in [(a, b), (b, c), (c, a)] {
                    let k = if u < v { (u, v) } else { (v, u) };
                    if let Some(neighs) = e2f.get(&k) {
                        for &nj in neighs {
                            if eligible[nj] && (face_centers[nj] - unit_ctr).dot(prox_dir) > -0.15 {
                                raw[nj] = true;
                            }
                        }
                    }
                }
                cur = parent[cur];
            }
        }
    }

    // Crecer una sola isla conexa desde seed_fi dentro de `raw`
    let mut deleted = vec![false; nf];
    let mut q = VecDeque::new();
    deleted[seed_fi] = true;
    q.push_back(seed_fi);
    while let Some(fi) = q.pop_front() {
        let [a, b, c] = clean.indices[fi];
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let k = if u < v { (u, v) } else { (v, u) };
            if let Some(neighs) = e2f.get(&k) {
                for &nj in neighs {
                    if !deleted[nj] && raw[nj] {
                        deleted[nj] = true;
                        q.push_back(nj);
                    }
                }
            }
        }
    }

    // Only abort if a genuinely separate contact island lies far (> 2.6 mm) from the main disk
    let seed_pt_chk = face_centers[seed_fi];
    if (0..nf).any(|fi| contact_mask[fi] && !deleted[fi] && face_centers[fi].distance(seed_pt_chk) > 2.6) {
        return None;
    }

    // Si es un contacto puntual minúsculo (< 4 caras), expandir 1 anillo proximal limpio para evitar cuellos de 3 vértices
    if deleted.iter().filter(|&&d| d).count() < 4 {
        let seed_c = face_centers[seed_fi];
        let snap = deleted.clone();
        for fi in 0..nf {
            if !snap[fi] {
                continue;
            }
            let [a, b, c] = clean.indices[fi];
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let k = if u < v { (u, v) } else { (v, u) };
                if let Some(neighs) = e2f.get(&k) {
                    for &nj in neighs {
                        if !deleted[nj]
                            && eligible[nj]
                            && face_centers[nj].distance(seed_c) <= 0.55
                        {
                            deleted[nj] = true;
                        }
                    }
                }
            }
        }
    }

    // Absorber islotes interiores atrapados dentro del hueco (evita generar 2 bucles en lugar de 1)
    let mut seen_kept = vec![false; nf];
    let mut kept_comps: Vec<Vec<usize>> = Vec::new();
    for fi in 0..nf {
        if deleted[fi] || seen_kept[fi] {
            continue;
        }
        let mut comp = Vec::new();
        let mut qk = VecDeque::new();
        seen_kept[fi] = true;
        qk.push_back(fi);
        while let Some(cur) = qk.pop_front() {
            comp.push(cur);
            let [a, b, c] = clean.indices[cur];
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let k = if u < v { (u, v) } else { (v, u) };
                if let Some(neighs) = e2f.get(&k) {
                    for &nj in neighs {
                        if !deleted[nj] && !seen_kept[nj] {
                            seen_kept[nj] = true;
                            qk.push_back(nj);
                        }
                    }
                }
            }
        }
        kept_comps.push(comp);
    }
    if kept_comps.len() > 1 {
        let max_kept = (nf / 12).max(120);
        for comp in kept_comps {
            if comp.len() < max_kept && comp.iter().all(|&fi| eligible[fi]) {
                for fi in comp {
                    deleted[fi] = true;
                }
            }
        }
    }

    // Podar penínsulas (>=2 aristas pegadas al hueco) para garantizar disco topológico simple único
    for _pass in 0..10 {
        let mut changed = false;
        for fi in 0..nf {
            if deleted[fi] || !eligible[fi] {
                continue;
            }
            let [a, b, c] = clean.indices[fi];
            let mut del_edges = 0usize;
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let k = if u < v { (u, v) } else { (v, u) };
                if let Some(neighs) = e2f.get(&k) {
                    if neighs.iter().any(|&nj| nj != fi && deleted[nj]) {
                        del_edges += 1;
                    }
                }
            }
            if del_edges >= 2 {
                deleted[fi] = true;
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }

    let kept_tris: Vec<[u32; 3]> = clean
        .indices
        .iter()
        .enumerate()
        .filter(|&(fi, _)| !deleted[fi])
        .map(|(_, &t)| t)
        .collect();
    if kept_tris.len() < 8 {
        return None;
    }

    let mut punched = TriMeshData::new(clean.positions, kept_tris);
    if clean.is_external.len() == punched.positions.len() {
        punched.is_external = clean.is_external;
    }
    let loops = extract_ordered_boundary_loops(&punched);
    if loops.len() != existing_loops.len() + 1 {
        return None;
    }
    let new_loop = loops
        .into_iter()
        .find(|lp| {
            !lp.iter().any(|&vi| {
                let vp = punched.positions[vi as usize];
                existing_boundary_pts
                    .iter()
                    .any(|&bp| bp.distance_squared(vp) < 0.06 * 0.06)
            })
        })?;
    if new_loop.len() < 4 {
        return None;
    }

    // Fair the discrete triangle-edge rim `new_loop` over 3 tangential passes before zipper
    // stitching so acute sawtooth corners along the gingival hole edge cannot turn into spikes.
    let m_lp = new_loop.len();
    for _ in 0..3 {
        let prev_lp: Vec<Vec3> = new_loop
            .iter()
            .map(|&vi| punched.positions[vi as usize])
            .collect();
        for k in 0..m_lp {
            let vi = new_loop[k] as usize;
            if !is_pontic && !punched.is_external.get(vi).copied().unwrap_or(true) {
                continue;
            }
            let mid_nb = 0.5 * (prev_lp[(k + m_lp - 1) % m_lp] + prev_lp[(k + 1) % m_lp]);
            punched.positions[vi] = prev_lp[k].lerp(mid_nb, 0.36);
        }
    }

    Some((punched, new_loop, existing_loops.len()))
}

/// Detecta pares adicionales en `unit_map` que se tocan o superponen en contacto interproximal (< 0.18 mm)
/// fuera de los conectores explícitos.
fn find_touching_proximal_pairs(
    unit_map: &BTreeMap<i32, (TriMeshData, bool)>,
    existing_pairs: &[(i32, i32)],
) -> Vec<(i32, i32)> {
    struct Entry<'a> {
        fdi: i32,
        mesh: &'a TriMeshData,
        mn: Vec3,
        mx: Vec3,
        col: MeshCollider,
    }
    let entries: Vec<Entry<'_>> = unit_map
        .iter()
        .filter_map(|(&fdi, (m, _))| {
            let col = MeshCollider::from_mesh(m)?;
            let (mn, mx) = m.bounds();
            Some(Entry { fdi, mesh: m, mn, mx, col })
        })
        .collect();

    let mut touching = Vec::new();
    for i in 0..entries.len() {
        for j in (i + 1)..entries.len() {
            let a = &entries[i];
            let b = &entries[j];
            let pair = (a.fdi.min(b.fdi), a.fdi.max(b.fdi));
            if existing_pairs.contains(&pair) {
                continue;
            }
            if aabb_gap(a.mn, a.mx, b.mn, b.mx) > 0.22 {
                continue;
            }
            let check_pts = |src: &TriMeshData, dst: &Entry<'_>| -> bool {
                let step = (src.positions.len() / 600).max(1);
                for &p in src.positions.iter().step_by(step) {
                    let db = aabb_dist(p, dst.mn, dst.mx);
                    if db > 0.22 {
                        continue;
                    }
                    if db == 0.0 && dst.col.contains_point_closed(p) {
                        return true;
                    }
                    if dst.col.closest_point_and_dist(p).1 < 0.18 {
                        return true;
                    }
                }
                false
            };
            if check_pts(a.mesh, b) || check_pts(b.mesh, a) {
                touching.push(pair);
            }
        }
    }
    touching
}

#[inline]
fn eval_union_sdf(
    p: Vec3,
    parts: &[(Vec3, Vec3, MeshCollider, bool)],
    intaglio_col: Option<&MeshCollider>,
    intaglio_bounds: Option<(Vec3, Vec3)>,
) -> f32 {
    let mut best_signed = f32::NEG_INFINITY;
    let mut unit_d1 = f32::INFINITY;
    let mut unit_d2 = f32::INFINITY;
    for (bmin, bmax, col, is_unit) in parts {
        let db = aabb_dist(p, *bmin, *bmax);
        if (!*is_unit || db > 0.20) && -db <= best_signed {
            continue;
        }
        let (proj, d, tri_n) = col.closest_point_dist_and_tri_normal(p);
        let inside = if db == 0.0 {
            let delta = p - proj;
            if d > 1e-4 && delta.dot(tri_n).abs() > 0.85 * d {
                delta.dot(tri_n) < 0.0
            } else {
                col.contains_point_closed(p)
            }
        } else {
            false
        };
        let s = if inside { d } else { -d };
        if s > best_signed {
            best_signed = s;
        }
        if *is_unit {
            let ud = if inside { 0.0 } else { d };
            if ud < unit_d1 {
                unit_d2 = unit_d1;
                unit_d1 = ud;
            } else if ud < unit_d2 {
                unit_d2 = ud;
            }
        }
    }
    // Fusión de contactos interproximales rasantes (< 0.14 mm) fuera de la cavidad intaglio
    if unit_d1 < 0.14 && unit_d2 < 0.14 {
        let near_intaglio = match (intaglio_col, intaglio_bounds) {
            (Some(icol), Some((ib_mn, ib_mx))) => {
                aabb_dist(p, ib_mn, ib_mx) <= 0.35 && icol.closest_point_and_dist(p).1 <= 0.35
            }
            _ => false,
        };
        if !near_intaglio {
            let s_kiss = 0.14 - 0.5 * (unit_d1 + unit_d2);
            if s_kiss > best_signed {
                best_signed = s_kiss;
            }
        }
    }
    if best_signed.abs() < 1e-4 { -1e-4 } else { best_signed }
}

/// Respaldo booleano 3D de banda estrecha (multihilo + Kuhn Marching-Tetrahedra + re-proyección fina de paredes)
/// cuando un puente presenta geometría extrema donde la costura topológica directa no aplica.
fn fuse_bridge_boolean_union_preserving_intaglios(
    unit_map: &BTreeMap<i32, (TriMeshData, bool)>,
    connector_meshes: &[TriMeshData],
) -> TriMeshData {
    let mut mn = Vec3::splat(f32::INFINITY);
    let mut mx = Vec3::splat(f32::NEG_INFINITY);
    let mut parts: Vec<(Vec3, Vec3, MeshCollider, bool)> = Vec::new();

    for (m, _is_pontic) in unit_map.values() {
        if m.is_empty() {
            continue;
        }
        let mut oriented = m.clone();
        oriented.ensure_outward_winding_if_closed();
        let (a, b) = oriented.bounds();
        mn = mn.min(a);
        mx = mx.max(b);
        if let Some(c) = MeshCollider::from_mesh(&oriented) {
            parts.push((a, b, c, true));
        }
    }
    for cm in connector_meshes {
        if cm.is_empty() {
            continue;
        }
        let mut oriented = cm.clone();
        oriented.ensure_outward_winding_if_closed();
        let (a, b) = oriented.bounds();
        mn = mn.min(a);
        mx = mx.max(b);
        if let Some(c) = MeshCollider::from_mesh(&oriented) {
            parts.push((a, b, c, false));
        }
    }
    if parts.is_empty() {
        return TriMeshData::default();
    }

    // Construir malla maestra de intaglio + margen únicamente de los pilares (!is_pontic & !is_external)
    let mut intaglio_master = TriMeshData::default();
    for (m, is_pontic) in unit_map.values() {
        if *is_pontic || m.is_external.len() != m.positions.len() {
            continue;
        }
        let mut ipos = Vec::new();
        let mut itris = Vec::new();
        let mut vmap: HashMap<u32, u32> = HashMap::new();
        for &[a, b, c] in &m.indices {
            let a_ext = m.is_external[a as usize];
            let b_ext = m.is_external[b as usize];
            let c_ext = m.is_external[c as usize];
            if !a_ext && !b_ext && !c_ext {
                let mut map_v = |old: u32| -> u32 {
                    *vmap.entry(old).or_insert_with(|| {
                        let id = ipos.len() as u32;
                        ipos.push(m.positions[old as usize]);
                        id
                    })
                };
                itris.push([map_v(a), map_v(b), map_v(c)]);
            }
        }
        if !itris.is_empty() {
            intaglio_master.merge_in_place(&TriMeshData::new(ipos, itris));
        }
    }
    let intaglio_bounds = if !intaglio_master.is_empty() {
        Some(intaglio_master.bounds())
    } else {
        None
    };
    let intaglio_col = if !intaglio_master.is_empty() {
        MeshCollider::from_mesh(&intaglio_master)
    } else {
        None
    };

    let span = mx - mn;
    let max_span = span.x.max(span.y).max(span.z).max(6.0);
    let mut step = (max_span / 96.0).clamp(0.22, 0.32);
    let pad = Vec3::splat(step * 2.5);
    let p0 = mn - pad;
    let p1 = mx + pad;
    let box_span = p1 - p0;
    let raw_voxels = (box_span.x / step) * (box_span.y / step) * (box_span.z / step);
    if raw_voxels > 1_200_000.0 {
        step = ((box_span.x * box_span.y * box_span.z) / 1_100_000.0).cbrt().max(step);
    }

    let nx = (((p1.x - p0.x) / step).ceil() as usize + 1).clamp(10, 160);
    let ny = (((p1.y - p0.y) / step).ceil() as usize + 1).clamp(10, 160);
    let nz = (((p1.z - p0.z) / step).ceil() as usize + 1).clamp(10, 160);
    let dx = (p1.x - p0.x) / (nx - 1) as f32;
    let dy = (p1.y - p0.y) / (ny - 1) as f32;
    let dz = (p1.z - p0.z) / (nz - 1) as f32;

    let gidx = |ix: usize, iy: usize, iz: usize| -> usize { (ix * ny + iy) * nz + iz };
    let gpos = |ix: usize, iy: usize, iz: usize| -> Vec3 {
        Vec3::new(
            p0.x + ix as f32 * dx,
            p0.y + iy as f32 * dy,
            p0.z + iz as f32 * dz,
        )
    };

    // Evaluación 2 niveles (coarse-to-fine banda estrecha, stride = 4)
    let stride = 4usize;
    let mut cx_coords: Vec<usize> = (0..nx).step_by(stride).collect();
    if *cx_coords.last().unwrap_or(&0) != nx - 1 { cx_coords.push(nx - 1); }
    let mut cy_coords: Vec<usize> = (0..ny).step_by(stride).collect();
    if *cy_coords.last().unwrap_or(&0) != ny - 1 { cy_coords.push(ny - 1); }
    let mut cz_coords: Vec<usize> = (0..nz).step_by(stride).collect();
    if *cz_coords.last().unwrap_or(&0) != nz - 1 { cz_coords.push(nz - 1); }

    let ncx = cx_coords.len();
    let ncy = cy_coords.len();
    let ncz = cz_coords.len();
    let cidx = |x: usize, y: usize, z: usize| -> usize { (x * ncy + y) * ncz + z };
    let mut cphi = vec![-2.0_f32; ncx * ncy * ncz];

    for (ixc, &ix) in cx_coords.iter().enumerate() {
        for (iyc, &iy) in cy_coords.iter().enumerate() {
            for (izc, &iz) in cz_coords.iter().enumerate() {
                if ix == 0 || ix == nx - 1 || iy == 0 || iy == ny - 1 || iz == 0 || iz == nz - 1 {
                    cphi[cidx(ixc, iyc, izc)] = -2.0;
                } else {
                    cphi[cidx(ixc, iyc, izc)] = eval_union_sdf(
                        gpos(ix, iy, iz),
                        &parts,
                        intaglio_col.as_ref(),
                        intaglio_bounds,
                    );
                }
            }
        }
    }

    let band = (stride as f32) * step * 1.45;
    let total_fine = nx * ny * nz;
    let mut phi = vec![-2.0_f32; total_fine];
    let mut need_eval = vec![false; total_fine];

    for ixc in 0..(ncx - 1) {
        let bx0 = cx_coords[ixc];
        let bx1 = cx_coords[ixc + 1];
        for iyc in 0..(ncy - 1) {
            let by0 = cy_coords[iyc];
            let by1 = cy_coords[iyc + 1];
            for izc in 0..(ncz - 1) {
                let bz0 = cz_coords[izc];
                let bz1 = cz_coords[izc + 1];
                let corners = [
                    cphi[cidx(ixc, iyc, izc)],
                    cphi[cidx(ixc + 1, iyc, izc)],
                    cphi[cidx(ixc, iyc + 1, izc)],
                    cphi[cidx(ixc + 1, iyc + 1, izc)],
                    cphi[cidx(ixc, iyc, izc + 1)],
                    cphi[cidx(ixc + 1, iyc, izc + 1)],
                    cphi[cidx(ixc, iyc + 1, izc + 1)],
                    cphi[cidx(ixc + 1, iyc + 1, izc + 1)],
                ];
                let any_pos = corners.iter().any(|&v| v > 0.0);
                let any_neg = corners.iter().any(|&v| v < 0.0);
                let near_zero = corners.iter().any(|&v| v.abs() <= band);
                if (any_pos && any_neg) || near_zero {
                    for ix in bx0..=bx1 {
                        if ix == 0 || ix == nx - 1 { continue; }
                        for iy in by0..=by1 {
                            if iy == 0 || iy == ny - 1 { continue; }
                            for iz in bz0..=bz1 {
                                if iz == 0 || iz == nz - 1 { continue; }
                                need_eval[gidx(ix, iy, iz)] = true;
                            }
                        }
                    }
                } else if !any_neg {
                    for ix in bx0..=bx1 {
                        if ix == 0 || ix == nx - 1 { continue; }
                        for iy in by0..=by1 {
                            if iy == 0 || iy == ny - 1 { continue; }
                            for iz in bz0..=bz1 {
                                if iz == 0 || iz == nz - 1 { continue; }
                                phi[gidx(ix, iy, iz)] = 2.0;
                            }
                        }
                    }
                }
            }
        }
    }

    // Evaluar la banda estrecha fina en paralelo entre todos los núcleos de CPU
    let parts_ref = &parts;
    let int_col_ref = intaglio_col.as_ref();
    let need_ref = &need_eval;
    let n_workers = crate::render::gl_renderer::effective_accel_threads().clamp(1, 16);
    let ix_slices: Vec<usize> = (1..(nx - 1)).collect();
    let chunk_len = ix_slices.len().div_ceil(n_workers).max(1);
    let evaluated_chunks: Vec<Vec<(usize, f32)>> = std::thread::scope(|s| {
        let mut handles = Vec::new();
        for chunk in ix_slices.chunks(chunk_len) {
            handles.push(s.spawn(move || {
                let mut local = Vec::new();
                for &ix in chunk {
                    let px = p0.x + ix as f32 * dx;
                    for iy in 1..(ny - 1) {
                        let py = p0.y + iy as f32 * dy;
                        let base = (ix * ny + iy) * nz;
                        for iz in 1..(nz - 1) {
                            let id = base + iz;
                            if need_ref[id] {
                                let p = Vec3::new(px, py, p0.z + iz as f32 * dz);
                                local.push((id, eval_union_sdf(p, parts_ref, int_col_ref, intaglio_bounds)));
                            }
                        }
                    }
                }
                local
            }));
        }
        handles.into_iter().map(|h| h.join().unwrap_or_default()).collect()
    });
    for local in evaluated_chunks {
        for (id, val) in local {
            phi[id] = val;
        }
    }

    let tets: [[usize; 4]; 6] = [
        [0, 1, 3, 7],
        [0, 3, 2, 7],
        [0, 2, 6, 7],
        [0, 6, 4, 7],
        [0, 4, 5, 7],
        [0, 5, 1, 7],
    ];
    let mut out_pos = Vec::new();
    let mut out_tris = Vec::new();
    let mut ecache: HashMap<(u64, u64), u32> = HashMap::new();

    let interp = |ga: usize,
                  pa: Vec3,
                  va: f32,
                  gb: usize,
                  pb: Vec3,
                  vb: f32,
                  pos: &mut Vec<Vec3>,
                  cache: &mut HashMap<(u64, u64), u32>|
     -> u32 {
        let key = if ga < gb { (ga as u64, gb as u64) } else { (gb as u64, ga as u64) };
        *cache.entry(key).or_insert_with(|| {
            let denom = va - vb;
            let t = if denom.abs() > 1e-9 { (va / denom).clamp(0.02, 0.98) } else { 0.5 };
            let id = pos.len() as u32;
            pos.push(pa.lerp(pb, t));
            id
        })
    };

    let emit_tri = |a: u32, b: u32, c: u32, in_hint: Vec3, pos: &[Vec3], tris: &mut Vec<[u32; 3]>| {
        if a == b || b == c || c == a {
            return;
        }
        let n = (pos[b as usize] - pos[a as usize]).cross(pos[c as usize] - pos[a as usize]);
        let ctr = (pos[a as usize] + pos[b as usize] + pos[c as usize]) / 3.0;
        if n.dot(ctr - in_hint) >= 0.0 {
            tris.push([a, b, c]);
        } else {
            tris.push([a, c, b]);
        }
    };

    for ix in 0..(nx - 1) {
        for iy in 0..(ny - 1) {
            for iz in 0..(nz - 1) {
                let cids = [
                    gidx(ix, iy, iz),
                    gidx(ix + 1, iy, iz),
                    gidx(ix, iy + 1, iz),
                    gidx(ix + 1, iy + 1, iz),
                    gidx(ix, iy, iz + 1),
                    gidx(ix + 1, iy, iz + 1),
                    gidx(ix, iy + 1, iz + 1),
                    gidx(ix + 1, iy + 1, iz + 1),
                ];
                let mut any_pos = false;
                let mut any_neg = false;
                for &g in &cids {
                    if phi[g] > 0.0 { any_pos = true; } else { any_neg = true; }
                }
                if !any_pos || !any_neg {
                    continue;
                }
                let cpos = [
                    gpos(ix, iy, iz),
                    gpos(ix + 1, iy, iz),
                    gpos(ix, iy + 1, iz),
                    gpos(ix + 1, iy + 1, iz),
                    gpos(ix, iy, iz + 1),
                    gpos(ix + 1, iy, iz + 1),
                    gpos(ix, iy + 1, iz + 1),
                    gpos(ix + 1, iy + 1, iz + 1),
                ];
                for &tet in &tets {
                    let mut inv = Vec::with_capacity(4);
                    let mut outv = Vec::with_capacity(4);
                    for &k in &tet {
                        if phi[cids[k]] > 0.0 { inv.push(k); } else { outv.push(k); }
                    }
                    let hint: Vec3 = inv.iter().map(|&k| cpos[k]).sum::<Vec3>() / inv.len().max(1) as f32;
                    match inv.len() {
                        0 | 4 => {}
                        1 => {
                            let a = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let b = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[1]], cpos[outv[1]], phi[cids[outv[1]]], &mut out_pos, &mut ecache);
                            let c = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[2]], cpos[outv[2]], phi[cids[outv[2]]], &mut out_pos, &mut ecache);
                            emit_tri(a, b, c, hint, &out_pos, &mut out_tris);
                        }
                        3 => {
                            let a = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let b = interp(cids[inv[1]], cpos[inv[1]], phi[cids[inv[1]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let c = interp(cids[inv[2]], cpos[inv[2]], phi[cids[inv[2]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            emit_tri(a, b, c, hint, &out_pos, &mut out_tris);
                        }
                        2 => {
                            let v00 = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let v01 = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[1]], cpos[outv[1]], phi[cids[outv[1]]], &mut out_pos, &mut ecache);
                            let v10 = interp(cids[inv[1]], cpos[inv[1]], phi[cids[inv[1]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let v11 = interp(cids[inv[1]], cpos[inv[1]], phi[cids[inv[1]]], cids[outv[1]], cpos[outv[1]], phi[cids[outv[1]]], &mut out_pos, &mut ecache);
                            emit_tri(v00, v01, v11, hint, &out_pos, &mut out_tris);
                            emit_tri(v00, v11, v10, hint, &out_pos, &mut out_tris);
                        }
                        _ => {}
                    }
                }
            }
        }
    }

    let mut fused = TriMeshData::new(out_pos, out_tris).weld_vertices_preserve_watertight(1e-5);
    fused = extract_largest_component(&fused).compact_unreferenced_vertices();
    fused.ensure_outward_winding_if_closed();
    fused.compute_normals();

    // Restaurar con precisión de micras la cavidad intaglio + línea de margen de los pilares
    let nv = fused.positions.len();
    let mut is_ext = vec![true; nv];
    if let (Some(icol), Some((ib_mn, ib_mx))) = (&intaglio_col, intaglio_bounds) {
        for i in 0..nv {
            let p = fused.positions[i];
            if aabb_dist(p, ib_mn, ib_mx) > 0.30 {
                continue;
            }
            let (proj, d, n_int) = icol.closest_point_dist_and_tri_normal(p);
            let n_v = fused.normals.get(i).copied().unwrap_or(Vec3::Z);
            if d <= 0.24 && n_v.dot(n_int) > 0.20 {
                is_ext[i] = false;
                fused.positions[i] = proj;
            } else if d <= 0.16 && n_v.dot(n_int) > 0.0 {
                is_ext[i] = false;
                fused.positions[i] = proj;
            } else if d <= 0.14 && n_v.dot(n_int) > -0.15 {
                is_ext[i] = false;
            }
        }
    }
    fused.is_external = is_ext;

    // 4 smooth passes over external surface (convex-only adjacent to locked intaglio/margin so zero lips form)
    let adj = fused.build_adjacency();
    let touches_int: Vec<bool> = (0..nv)
        .map(|i| adj[i].iter().any(|&j| !fused.is_external[j]))
        .collect();
    let (lam, mu) = (0.38_f32, -0.40_f32);
    let mut tmp = fused.positions.clone();
    for _pass in 0..4 {
        for i in 0..nv {
            if !fused.is_external[i] || adj[i].is_empty() {
                tmp[i] = fused.positions[i];
            } else {
                let avg: Vec3 = adj[i].iter().map(|&j| fused.positions[j]).sum::<Vec3>() / adj[i].len() as f32;
                tmp[i] = fused.positions[i] + (avg - fused.positions[i]) * lam;
            }
        }
        for i in 0..nv {
            if fused.is_external[i] && !touches_int[i] && !adj[i].is_empty() {
                let avg: Vec3 = adj[i].iter().map(|&j| tmp[j]).sum::<Vec3>() / adj[i].len() as f32;
                fused.positions[i] = tmp[i] + (avg - tmp[i]) * mu;
            } else {
                fused.positions[i] = tmp[i];
            }
        }
    }

    // Re-proyectar paredes externas limpias (lejos de costuras entre partes) sobre las coronas originales
    // para conservar la definición oclusal exacta de biblioteca incluso en la ruta de respaldo
    for i in 0..nv {
        if !fused.is_external[i] {
            continue;
        }
        let p = fused.positions[i];
        let mut d1 = f32::INFINITY;
        let mut d2 = f32::INFINITY;
        let mut proj1 = p;
        for (bmin, bmax, col, _is_unit) in &parts {
            let db = aabb_dist(p, *bmin, *bmax);
            if db >= d2 && db > 0.42 {
                continue;
            }
            let (cand_p, cand_d) = col.closest_point_and_dist(p);
            if cand_d < d1 {
                d2 = d1;
                d1 = cand_d;
                proj1 = cand_p;
            } else if cand_d < d2 {
                d2 = cand_d;
            }
        }
        if d2 > 0.22 && d1 < 0.28 {
            let blend = smoothstep(0.22, 0.42, d2);
            fused.positions[i] = p.lerp(proj1, blend);
        }
    }

    if let (Some(icol), Some((ib_mn, ib_mx))) = (&intaglio_col, intaglio_bounds) {
        for i in 0..nv {
            if !fused.is_external[i] {
                let p = fused.positions[i];
                if aabb_dist(p, ib_mn, ib_mx) <= 0.30 {
                    fused.positions[i] = icol.project_point(p);
                }
            }
        }
    }

    repair_folds_and_razor_seams(&mut fused, true);
    fused.ensure_outward_winding_if_closed();
    fused.compute_normals();
    fused
}

/// Surgical `< 19°` fold, razor-seam, and manifold-preserving diagonal-flip repairer.
/// Leaves locked `!is_external` vertex coordinates 100% untouched; when `allow_locked_flip`
/// is `true` (Marching-Tetrahedra boolean output), zero-displacement diagonal flips/ear-collapses
/// are also allowed on projected intaglio triangles to eliminate voxel projection creases.
fn repair_folds_and_razor_seams(assembled: &mut TriMeshData, allow_locked_flip: bool) {
    if assembled.indices.is_empty() {
        return;
    }
    let nv = assembled.positions.len();
    let nf = assembled.indices.len();
    let has_ext = assembled.is_external.len() == nv;
    let adj_all = assembled.build_adjacency();
    let mut emap_once: HashMap<(u32, u32), [u32; 2]> = HashMap::with_capacity(nf * 2);
    let mut emap_cnt: HashMap<(u32, u32), u8> = HashMap::with_capacity(nf * 2);
    for (fi, &[a, b, c]) in assembled.indices.iter().enumerate() {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let k = if u < v { (u, v) } else { (v, u) };
            let cnt = emap_cnt.entry(k).or_insert(0);
            if *cnt == 0 {
                emap_once.insert(k, [fi as u32, 0]);
                *cnt = 1;
            } else if *cnt == 1 {
                if let Some(pair) = emap_once.get_mut(&k) {
                    pair[1] = fi as u32;
                }
                *cnt = 2;
            } else {
                *cnt = 3;
            }
        }
    }
    let edge_pairs: Vec<(u32, u32, usize, usize)> = emap_once
        .into_iter()
        .filter_map(|((u, v), [f0, f1])| {
            if emap_cnt.get(&(u, v)).copied() == Some(2) {
                Some((u, v, f0 as usize, f1 as usize))
            } else {
                None
            }
        })
        .collect();

    let mut fnrms = vec![Vec3::ZERO; nf];
    for pass in 0..24 {
        for (fi, &[a, b, c]) in assembled.indices.iter().enumerate() {
            fnrms[fi] = (assembled.positions[b as usize] - assembled.positions[a as usize])
                .cross(assembled.positions[c as usize] - assembled.positions[a as usize])
                .normalize_or_zero();
        }
        let mut fold_v = vec![false; nv];
        let mut razor_lift = vec![Vec3::ZERO; nv];
        let mut any_fold = false;

        for &(eu, ev, f0, f1) in &edge_pairs {
            let n0 = fnrms[f0];
            let n1 = fnrms[f1];
            if n0.length_squared() > 0.5 && n1.length_squared() > 0.5 && n0.dot(n1) < -0.94 {
                let both_locked = has_ext
                    && !assembled.is_external[eu as usize]
                    && !assembled.is_external[ev as usize];
                if both_locked {
                    for &(fi, fnrm) in &[(f0, n0), (f1, n1)] {
                        for &fv in &assembled.indices[fi] {
                            let idx = fv as usize;
                            if !has_ext || assembled.is_external[idx] {
                                razor_lift[idx] += fnrm * 0.030;
                                any_fold = true;
                            }
                        }
                    }
                } else {
                    for &fi in &[f0, f1] {
                        for &fv in &assembled.indices[fi] {
                            let idx = fv as usize;
                            if !has_ext || assembled.is_external[idx] {
                                fold_v[idx] = true;
                                any_fold = true;
                            }
                        }
                    }
                }
            }
        }
        if !any_fold {
            break;
        }

        let mut halo_v = vec![false; nv];
        if pass >= 2 {
            for i in 0..nv {
                if fold_v[i] {
                    for &nb in &adj_all[i] {
                        if (!has_ext || assembled.is_external[nb]) && !fold_v[nb] {
                            halo_v[nb] = true;
                        }
                    }
                }
            }
            if pass >= 7 {
                let h1 = halo_v.clone();
                for i in 0..nv {
                    if h1[i] {
                        for &nb in &adj_all[i] {
                            if (!has_ext || assembled.is_external[nb]) && !fold_v[nb] {
                                halo_v[nb] = true;
                            }
                        }
                    }
                }
            }
        }

        let prev = assembled.positions.clone();
        for i in 0..nv {
            if has_ext && !assembled.is_external[i] {
                continue;
            }
            if razor_lift[i].length_squared() > 1e-8 {
                assembled.positions[i] = prev[i] + razor_lift[i].clamp_length_max(0.045);
            } else if (fold_v[i] || halo_v[i]) && !adj_all[i].is_empty() {
                let has_locked_nb =
                    has_ext && adj_all[i].iter().any(|&nb| !assembled.is_external[nb]);
                if fold_v[i] && has_locked_nb {
                    let mut ext_sum = Vec3::ZERO;
                    let mut ext_cnt = 0usize;
                    for &nb in &adj_all[i] {
                        if assembled.is_external[nb] {
                            ext_sum += prev[nb];
                            ext_cnt += 1;
                        }
                    }
                    let target = if ext_cnt > 0 {
                        ext_sum / ext_cnt as f32
                    } else {
                        adj_all[i].iter().map(|&nb| prev[nb]).sum::<Vec3>()
                            / adj_all[i].len() as f32
                    };
                    assembled.positions[i] = prev[i].lerp(target, 0.72);
                } else {
                    let avg: Vec3 = adj_all[i].iter().map(|&nb| prev[nb]).sum::<Vec3>()
                        / adj_all[i].len() as f32;
                    let w = if fold_v[i] { 0.68 } else { 0.40 };
                    assembled.positions[i] = prev[i].lerp(avg, w);
                }
            }
        }
    }

    for _flip_round in 0..4 {
        let nf_cur = assembled.indices.len();
        fnrms.resize(nf_cur, Vec3::ZERO);
        let mut e2f_flip: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(nf_cur * 2);
        for (fi, &[a, b, c]) in assembled.indices.iter().enumerate() {
            fnrms[fi] = (assembled.positions[b as usize] - assembled.positions[a as usize])
                .cross(assembled.positions[c as usize] - assembled.positions[a as usize])
                .normalize_or_zero();
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let k = if u < v { (u, v) } else { (v, u) };
                e2f_flip.entry(k).or_default().push(fi);
            }
        }
        let mut face_busy = vec![false; nf_cur];
        let mut new_edges_used: std::collections::HashSet<(u32, u32)> =
            std::collections::HashSet::new();
        let mut any_flipped = false;

        for (&(eu, ev), flist) in &e2f_flip {
            if flist.len() != 2 {
                continue;
            }
            let (f0, f1) = (flist[0], flist[1]);
            if face_busy[f0] || face_busy[f1] {
                continue;
            }
            if !allow_locked_flip
                && has_ext
                && !assembled.is_external.get(eu as usize).copied().unwrap_or(true)
                && !assembled.is_external.get(ev as usize).copied().unwrap_or(true)
            {
                continue;
            }
            let n0 = fnrms[f0];
            let n1 = fnrms[f1];
            if n0.length_squared() <= 0.5 || n1.length_squared() <= 0.5 || n0.dot(n1) >= -0.95 {
                continue;
            }
            let t0 = assembled.indices[f0];
            let t1 = assembled.indices[f1];
            let Some((u0, v0, c)) = (0..3).find_map(|k| {
                let a = t0[k];
                let b = t0[(k + 1) % 3];
                if (a == eu && b == ev) || (a == ev && b == eu) {
                    Some((a, b, t0[(k + 2) % 3]))
                } else {
                    None
                }
            }) else {
                continue;
            };
            let Some(d) = (0..3).find_map(|k| {
                if t1[k] == v0 && t1[(k + 1) % 3] == u0 {
                    Some(t1[(k + 2) % 3])
                } else {
                    None
                }
            }) else {
                continue;
            };
            if c == d {
                continue;
            }
            let cd_key = if c < d { (c, d) } else { (d, c) };
            if e2f_flip.contains_key(&cd_key) {
                for &cand_v in &[u0, v0] {
                    if !allow_locked_flip
                        && has_ext
                        && !assembled.is_external.get(cand_v as usize).copied().unwrap_or(true)
                    {
                        continue;
                    }
                    if let Some(cd_faces) = e2f_flip.get(&cd_key) {
                        if cd_faces.len() == 2 {
                            if let Some(&f2) = cd_faces.iter().find(|&&fi| {
                                fi != f0
                                    && fi != f1
                                    && !face_busy[fi]
                                    && assembled.indices[fi].contains(&cand_v)
                            }) {
                                let deg_ok = [
                                    if cand_v < c { (cand_v, c) } else { (c, cand_v) },
                                    if cand_v < d { (cand_v, d) } else { (d, cand_v) },
                                ]
                                .iter()
                                .all(|ek| {
                                    e2f_flip
                                        .get(ek)
                                        .map(|fs| {
                                            fs.len() == 2
                                                && fs.iter().all(|&x| x == f0 || x == f1 || x == f2)
                                        })
                                        .unwrap_or(false)
                                });
                                if deg_ok {
                                    let repl = if cand_v == u0 {
                                        [v0, c, d]
                                    } else {
                                        [u0, d, c]
                                    };
                                    let nr = (assembled.positions[repl[1] as usize]
                                        - assembled.positions[repl[0] as usize])
                                        .cross(
                                            assembled.positions[repl[2] as usize]
                                                - assembled.positions[repl[0] as usize],
                                        )
                                        .normalize_or_zero();
                                    if nr.length_squared() > 0.5 {
                                        assembled.indices[f0] = repl;
                                        assembled.indices[f1] = [0, 0, 0];
                                        assembled.indices[f2] = [0, 0, 0];
                                        face_busy[f0] = true;
                                        face_busy[f1] = true;
                                        face_busy[f2] = true;
                                        any_flipped = true;
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }
                continue;
            }
            if new_edges_used.contains(&cd_key) {
                continue;
            }
            let pu = assembled.positions[u0 as usize];
            let pv = assembled.positions[v0 as usize];
            let pc = assembled.positions[c as usize];
            let pd = assembled.positions[d as usize];
            let nn0 = (pd - pu).cross(pc - pu).normalize_or_zero();
            let nn1 = (pv - pd).cross(pc - pd).normalize_or_zero();
            if nn0.length_squared() <= 0.5 || nn1.length_squared() <= 0.5 || nn0.dot(nn1) < -0.85 {
                continue;
            }
            let outer_ok = [
                (u0, d, f1, nn0),
                (c, u0, f0, nn0),
                (d, v0, f1, nn1),
                (v0, c, f0, nn1),
            ]
            .iter()
            .all(|&(oa, ob, old_f, new_n)| {
                let ok_key = if oa < ob { (oa, ob) } else { (ob, oa) };
                if let Some(nbs) = e2f_flip.get(&ok_key) {
                    nbs.iter()
                        .filter(|&&nf_i| nf_i != old_f && nf_i != f0 && nf_i != f1)
                        .all(|&nf_i| fnrms[nf_i].dot(new_n) > -0.92)
                } else {
                    true
                }
            });
            if outer_ok {
                assembled.indices[f0] = [u0, d, c];
                assembled.indices[f1] = [d, v0, c];
                face_busy[f0] = true;
                face_busy[f1] = true;
                new_edges_used.insert(cd_key);
                any_flipped = true;
            }
        }
        if !any_flipped {
            break;
        }
        assembled
            .indices
            .retain(|t| t[0] != t[1] && t[1] != t[2] && t[2] != t[0]);
        *assembled = assembled.compact_unreferenced_vertices();
    }

    // Direct tangent-plane dart uncrossing for any remaining non-convex folded flap (`dot < -0.95`)
    // where apex `c` of `[u0, v0, c]` sits inside `[v0, u0, d]` on the same side of `(u0, v0)`.
    for _dart_pass in 0..12 {
        let nv_d = assembled.positions.len();
        let nf_d = assembled.indices.len();
        let has_e = assembled.is_external.len() == nv_d;
        let mut f_nrms = vec![Vec3::ZERO; nf_d];
        let mut e2f_d: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(nf_d * 2);
        for (fi, &[a, b, c]) in assembled.indices.iter().enumerate() {
            f_nrms[fi] = (assembled.positions[b as usize] - assembled.positions[a as usize])
                .cross(assembled.positions[c as usize] - assembled.positions[a as usize])
                .normalize_or_zero();
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let k = if u < v { (u, v) } else { (v, u) };
                e2f_d.entry(k).or_default().push(fi);
            }
        }

        let mut shifts = vec![Vec3::ZERO; nv_d];
        let mut any_dart = false;
        for (&(eu, ev), flist) in &e2f_d {
            if flist.len() != 2 {
                continue;
            }
            let (f0, f1) = (flist[0], flist[1]);
            if f_nrms[f0].length_squared() <= 0.5
                || f_nrms[f1].length_squared() <= 0.5
                || f_nrms[f0].dot(f_nrms[f1]) >= -0.95
            {
                continue;
            }
            let t0 = assembled.indices[f0];
            let t1 = assembled.indices[f1];
            let Some((u0, v0, c)) = (0..3).find_map(|k| {
                let a = t0[k];
                let b = t0[(k + 1) % 3];
                if (a == eu && b == ev) || (a == ev && b == eu) {
                    Some((a, b, t0[(k + 2) % 3]))
                } else {
                    None
                }
            }) else {
                continue;
            };
            let Some(d) = (0..3).find_map(|k| {
                if t1[k] == v0 && t1[(k + 1) % 3] == u0 {
                    Some(t1[(k + 2) % 3])
                } else {
                    None
                }
            }) else {
                continue;
            };
            // Estimate local outward surface normal from the 4 surrounding neighbor triangles
            let mut n_ref = Vec3::ZERO;
            for (oa, ob) in [(u0, c), (c, v0), (v0, d), (d, u0)] {
                let k = if oa < ob { (oa, ob) } else { (ob, oa) };
                if let Some(nbs) = e2f_d.get(&k) {
                    for &nfi in nbs {
                        if nfi != f0 && nfi != f1 {
                            n_ref += f_nrms[nfi];
                        }
                    }
                }
            }
            let n_surf = n_ref.normalize_or_zero();
            let pu = assembled.positions[u0 as usize];
            let pv = assembled.positions[v0 as usize];
            let edge_dir = (pv - pu).normalize_or_zero();
            let perp_c = n_surf.cross(edge_dir).normalize_or_zero();
            if perp_c.length_squared() < 0.5 {
                continue;
            }
            let mid_uv = 0.5 * (pu + pv);
            let el = pu.distance(pv).clamp(0.012, 0.16);
            let sep_thresh = (0.28 * el).clamp(0.005, 0.025);
            let sep_target = (0.42 * el).clamp(0.008, 0.038);
            let max_step = (0.55 * el).clamp(0.012, 0.12);
            let uv_step = (0.22 * el).clamp(0.004, 0.022);
            let pc = assembled.positions[c as usize];
            let pd = assembled.positions[d as usize];
            let sc = (pc - mid_uv).dot(perp_c);
            let sd = (pd - mid_uv).dot(perp_c);
            // Valid unfolded state requires `sc > +sep_thresh` (`c` on +perp_c) and `sd < -sep_thresh` (`d` on -perp_c)
            let c_ext = !has_e || assembled.is_external[c as usize];
            let d_ext = !has_e || assembled.is_external[d as usize];
            let u_ext = !has_e || assembled.is_external[u0 as usize];
            let v_ext = !has_e || assembled.is_external[v0 as usize];
            if sc <= sep_thresh {
                if c_ext {
                    shifts[c as usize] += perp_c * (sep_target - sc).clamp(sep_thresh, max_step);
                    any_dart = true;
                }
                if u_ext {
                    shifts[u0 as usize] -= perp_c * uv_step;
                    any_dart = true;
                }
                if v_ext {
                    shifts[v0 as usize] -= perp_c * uv_step;
                    any_dart = true;
                }
            }
            if sd >= -sep_thresh {
                if d_ext {
                    shifts[d as usize] -= perp_c * (sd + sep_target).clamp(sep_thresh, max_step);
                    any_dart = true;
                }
                if u_ext {
                    shifts[u0 as usize] += perp_c * uv_step;
                    any_dart = true;
                }
                if v_ext {
                    shifts[v0 as usize] += perp_c * uv_step;
                    any_dart = true;
                }
            }
        }
        if !any_dart {
            break;
        }
        for i in 0..nv_d {
            if (!has_e || assembled.is_external[i]) && shifts[i].length_squared() > 1e-10 {
                assembled.positions[i] += shifts[i].clamp_length_max(0.12);
            }
        }
        // Smoothly blend dart-uncrossed vertices into their external 1-ring so zero bumps remain
        let adj_d = assembled.build_adjacency();
        let prev_d = assembled.positions.clone();
        for i in 0..nv_d {
            if (!has_e || assembled.is_external[i])
                && shifts[i].length_squared() > 1e-10
                && !adj_d[i].is_empty()
            {
                let avg: Vec3 =
                    adj_d[i].iter().map(|&nb| prev_d[nb]).sum::<Vec3>() / adj_d[i].len() as f32;
                let cand = prev_d[i].lerp(avg, 0.35);
                assembled.positions[i] = cand;
            }
        }
    }

    // Final strictly-monotone local minimax dihedral optimizer for any residual micro-fold (`dot < -0.955`)
    // on fine HD triangle junctions: never worsens any incident dihedral and converges to Folds == 0 cleanly.
    for _opt_round in 0..24 {
        let nv_o = assembled.positions.len();
        let nf_o = assembled.indices.len();
        let has_e = assembled.is_external.len() == nv_o;
        let mut f_nrms = vec![Vec3::ZERO; nf_o];
        let mut e2f_o: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(nf_o * 2);
        let mut v2f: Vec<Vec<usize>> = vec![Vec::new(); nv_o];
        for (fi, &[a, b, c]) in assembled.indices.iter().enumerate() {
            f_nrms[fi] = (assembled.positions[b as usize] - assembled.positions[a as usize])
                .cross(assembled.positions[c as usize] - assembled.positions[a as usize])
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
        let mut in_cand = vec![false; nv_o];
        let mut fold_count = 0usize;
        for (&(eu, ev), flist) in &e2f_o {
            if flist.len() != 2 {
                continue;
            }
            let (f0, f1) = (flist[0], flist[1]);
            if f_nrms[f0].length_squared() > 0.5
                && f_nrms[f1].length_squared() > 0.5
                && f_nrms[f0].dot(f_nrms[f1]) < -0.955
            {
                fold_count += 1;
                let _ = (eu, ev);
                for &fi in &[f0, f1] {
                    for &fv in &assembled.indices[fi] {
                        let vi = fv as usize;
                        if (!has_e || assembled.is_external[vi]) && !in_cand[vi] {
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
        // Include 1-ring external neighbors of folded vertices so tight micro-clusters can relax
        let base_len = cand_verts.len();
        for idx in 0..base_len {
            let vi = cand_verts[idx];
            for &fi in &v2f[vi] {
                for &fv in &assembled.indices[fi] {
                    let nb = fv as usize;
                    if (!has_e || assembled.is_external[nb]) && !in_cand[nb] {
                        in_cand[nb] = true;
                        cand_verts.push(nb);
                    }
                }
            }
        }

        // Helper: evaluate (folded_edge_cnt, penalty_sum, -min_dot) across all dihedral edges of faces incident to `vi`
        let eval_star = |mesh: &TriMeshData, vi: usize| -> (usize, f32, f32) {
            let mut local_faces: Vec<usize> = Vec::new();
            let mut local_edges: Vec<(usize, usize)> = Vec::new();
            for &fi in &v2f[vi] {
                if !local_faces.contains(&fi) {
                    local_faces.push(fi);
                }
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
                    if d < -0.955 {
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

        let mut any_improved = false;
        for &vi in &cand_verts {
            let mut ring_nbs: Vec<usize> = Vec::new();
            let mut avg_nrm = Vec3::ZERO;
            for &fi in &v2f[vi] {
                let [a, b, c] = assembled.indices[fi];
                let fn_i = (assembled.positions[b as usize] - assembled.positions[a as usize])
                    .cross(assembled.positions[c as usize] - assembled.positions[a as usize])
                    .normalize_or_zero();
                avg_nrm += fn_i;
                for &fv in &[a, b, c] {
                    let nb = fv as usize;
                    if nb != vi && !ring_nbs.contains(&nb) {
                        ring_nbs.push(nb);
                    }
                }
            }
            if ring_nbs.is_empty() {
                continue;
            }
            let p0 = assembled.positions[vi];
            let avg: Vec3 = ring_nbs.iter().map(|&nb| assembled.positions[nb]).sum::<Vec3>()
                / ring_nbs.len() as f32;
            let avg_edge = (ring_nbs
                .iter()
                .map(|&nb| assembled.positions[nb].distance(avg))
                .sum::<f32>()
                / ring_nbs.len() as f32)
                .clamp(0.015, 0.25);
            let n_dir = avg_nrm.normalize_or_zero();

            let mut best_pos = p0;
            let mut best_score = eval_star(assembled, vi);
            let mut candidates: Vec<Vec3> = vec![
                p0.lerp(avg, 0.30),
                p0.lerp(avg, 0.60),
                p0.lerp(avg, 0.90),
                avg,
            ];
            if n_dir.length_squared() > 0.5 {
                for &s in &[-0.35_f32, -0.18, -0.08, 0.08, 0.18, 0.35] {
                    candidates.push(avg + n_dir * (s * avg_edge));
                    candidates.push(p0 + n_dir * (s * avg_edge));
                }
            }
            for cand in candidates {
                assembled.positions[vi] = cand;
                let sc = eval_star(assembled, vi);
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
            assembled.positions[vi] = best_pos;
            if best_pos.distance_squared(p0) > 1e-10 {
                any_improved = true;
            }
        }
        if !any_improved {
            break;
        }
    }
}

/// Smoothly retracts any basal/proximal pontic bulge that encroaches on an adjacent abutment's
/// cervical margin or intaglio footprint so pontics never cross the margin line or force voxel fallback.
fn retract_pontics_from_abutment_margins(unit_map: &mut BTreeMap<i32, (TriMeshData, bool)>) {
    struct AbutmentKeepOut {
        fdi: i32,
        mn: Vec3,
        mx: Vec3,
        tooth_ctr: Vec3,
        seam_ctr: Vec3,
        coronal_dir: Vec3,
        u: Vec3,
        v: Vec3,
        poly_2d: Vec<Vec2>,
        seam_pts: Vec<Vec3>,
    }

    let mut keepouts: Vec<AbutmentKeepOut> = Vec::new();
    for (&fdi, (m, is_p)) in unit_map.iter() {
        if *is_p {
            continue;
        }
        let seam_pts = extract_margin_seam_points(m);
        if seam_pts.len() < 6 {
            continue;
        }
        let tooth_ctr = m.center();
        let seam_ctr = seam_pts.iter().copied().sum::<Vec3>() / seam_pts.len() as f32;
        let mut coronal_dir = (tooth_ctr - seam_ctr).normalize_or_zero();
        if coronal_dir.length_squared() < 1e-5 {
            coronal_dir = Vec3::Z;
        }
        let (u, v, _) = build_orthonormal_basis(coronal_dir);
        // Order `seam_pts` by angle in `(u, v)` to form a clean 2D margin footprint polygon
        let mut ang_pts: Vec<(f32, Vec2)> = seam_pts
            .iter()
            .map(|&p| {
                let r = p - seam_ctr;
                let p2 = Vec2::new(r.dot(u), r.dot(v));
                (p2.y.atan2(p2.x), p2)
            })
            .collect();
        ang_pts.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let poly_2d: Vec<Vec2> = ang_pts.into_iter().map(|(_, p2)| p2).collect();
        let (mn, mx) = m.bounds();
        keepouts.push(AbutmentKeepOut {
            fdi,
            mn,
            mx,
            tooth_ctr,
            seam_ctr,
            coronal_dir,
            u,
            v,
            poly_2d,
            seam_pts,
        });
    }
    if keepouts.is_empty() {
        return;
    }

    for (&pfdi, (pmesh, is_p)) in unit_map.iter_mut() {
        if !*is_p || pmesh.is_empty() {
            continue;
        }
        let (pmn, pmx) = pmesh.bounds();
        let p_ctr = pmesh.center();
        let nv = pmesh.positions.len();
        let mut disp = vec![Vec3::ZERO; nv];
        let mut any_hit = false;

        for ko in &keepouts {
            if ko.fdi == pfdi || aabb_gap(pmn, pmx, ko.mn, ko.mx) > 0.45 {
                continue;
            }
            let lat_raw = (p_ctr - ko.tooth_ctr)
                - ko.coronal_dir * (p_ctr - ko.tooth_ctr).dot(ko.coronal_dir);
            let away_dir = if lat_raw.length_squared() > 1e-5 {
                lat_raw.normalize()
            } else {
                Vec3::X
            };

            for (vi, &p) in pmesh.positions.iter().enumerate() {
                if aabb_dist(p, ko.mn, ko.mx) > 0.45 {
                    continue;
                }
                let rel = p - ko.seam_ctr;
                let p2 = Vec2::new(rel.dot(ko.u), rel.dot(ko.v));
                let inside_2d = point_in_poly_2d(p2, &ko.poly_2d);
                let d_edge_2d = min_dist_to_poly_2d(p2, &ko.poly_2d);
                if !inside_2d && d_edge_2d > 0.36 {
                    continue;
                }
                // Find nearest local margin height
                let mut near_m = ko.seam_pts[0];
                let mut best_d2 = f32::INFINITY;
                for &mp in &ko.seam_pts {
                    let d2 = p.distance_squared(mp);
                    if d2 < best_d2 {
                        best_d2 = d2;
                        near_m = mp;
                    }
                }
                let h_above = (p - near_m).dot(ko.coronal_dir);
                if inside_2d || h_above < 0.32 {
                    let push_lat = if inside_2d {
                        d_edge_2d + 0.36
                    } else {
                        (0.36 - d_edge_2d).max(0.0)
                    };
                    let push_cor = (0.28 - h_above).max(0.0) * 0.35;
                    let candidate = away_dir * push_lat + ko.coronal_dir * push_cor;
                    if candidate.length_squared() > disp[vi].length_squared() {
                        disp[vi] = candidate;
                        any_hit = true;
                    }
                }
            }
        }

        if any_hit {
            let adj = pmesh.build_adjacency();
            // Diffuse retraction smoothly over 6 passes so pontic contour remains organic and fold-free
            for _ in 0..6 {
                let prev = disp.clone();
                for i in 0..nv {
                    if !adj[i].is_empty() {
                        let avg: Vec3 =
                            adj[i].iter().map(|&nb| prev[nb]).sum::<Vec3>() / adj[i].len() as f32;
                        if avg.length_squared() > prev[i].length_squared() * 0.25 {
                            disp[i] = prev[i].lerp(avg, 0.55);
                        }
                    }
                }
            }
            for i in 0..nv {
                pmesh.positions[i] += disp[i];
            }
            for _ in 0..5 {
                let prev = pmesh.positions.clone();
                for i in 0..nv {
                    if disp[i].length_squared() > 1e-6 && !adj[i].is_empty() {
                        let avg: Vec3 =
                            adj[i].iter().map(|&nb| prev[nb]).sum::<Vec3>() / adj[i].len() as f32;
                        pmesh.positions[i] = prev[i].lerp(avg, 0.48);
                    }
                }
            }
            pmesh.ensure_outward_winding_if_closed();
            pmesh.compute_normals();
        }
    }
}

/// Fusiona todas las coronas, pónticos y conectores de un puente en UNA SOLA malla cerrada watertight
/// uniendo tanto **conectores** como **contactos interproximales** con prioridad en unión topológica
/// directa (cero pixelación y sellado marginal/intaglio exacto).
pub fn fuse_bridge_watertight(
    units: &[(i32, TriMeshData, bool)],
    connectors: &[(&BridgeConnectorConfig, Vec3)],
) -> TriMeshData {
    let mut unit_map: BTreeMap<i32, (TriMeshData, bool)> = BTreeMap::new();
    for (fdi, mesh, is_pontic) in units {
        if !mesh.is_empty() {
            let mut m = ensure_pontic_closed(mesh);
            m.ensure_outward_winding_if_closed();
            unit_map.insert(*fdi, (m, *is_pontic));
        }
    }
    if unit_map.is_empty() {
        return TriMeshData::default();
    }
    if unit_map.len() == 1 {
        return unit_map.into_values().next().unwrap().0;
    }

    // Track initial fold count across sculpted input units BEFORE pontic margin retraction
    // so topological union is never rejected solely because individual crowns had sculpted creases.
    let input_folded_sum: usize = unit_map.values().map(|(m, _)| m.inspect_cam().folded_edges).sum();

    retract_pontics_from_abutment_margins(&mut unit_map);

    // Construir colliders una sola vez sobre las piezas cerradas de entrada
    let mut unit_bounds: BTreeMap<i32, (Vec3, Vec3)> = BTreeMap::new();
    let mut unit_cols: BTreeMap<i32, MeshCollider> = BTreeMap::new();
    for (&fdi, (m, _)) in &unit_map {
        unit_bounds.insert(fdi, m.bounds());
        if let Some(col) = MeshCollider::from_mesh(m) {
            unit_cols.insert(fdi, col);
        }
    }

    let mut conn_pairs_keys: Vec<(i32, i32)> = Vec::new();
    let mut work_pairs: Vec<(i32, i32, Option<(&BridgeConnectorConfig, Vec3)>)> = Vec::new();
    let mut connector_solid_meshes: Vec<TriMeshData> = Vec::with_capacity(connectors.len());

    for &(cfg, ax) in connectors {
        if let (Some((ma, _)), Some((mb, _))) = (unit_map.get(&cfg.tooth_a), unit_map.get(&cfg.tooth_b)) {
            let pair = (cfg.tooth_a.min(cfg.tooth_b), cfg.tooth_a.max(cfg.tooth_b));
            conn_pairs_keys.push(pair);
            work_pairs.push((cfg.tooth_a, cfg.tooth_b, Some((cfg, ax))));
            let fr = compute_connector_frame_with_colliders(
                ma,
                unit_cols.get(&cfg.tooth_a),
                mb,
                unit_cols.get(&cfg.tooth_b),
                ax,
                cfg,
            );
            connector_solid_meshes.push(build_connector_mesh(&fr, cfg));
        }
    }

    let default_ax = connectors
        .first()
        .map(|&(_, ax)| ax)
        .filter(|a| a.length_squared() > 1e-6)
        .unwrap_or(Vec3::Z);
    for (fa, fb) in find_touching_proximal_pairs(&unit_map, &conn_pairs_keys) {
        work_pairs.push((fa, fb, None));
    }

    if work_pairs.is_empty() {
        return unit_map.into_values().next().unwrap().0;
    }

    let mut active_meshes: BTreeMap<i32, TriMeshData> = unit_map
        .iter()
        .map(|(&k, (m, _))| (k, m.clone()))
        .collect();
    let is_pontic_map: BTreeMap<i32, bool> = unit_map
        .iter()
        .map(|(&k, &(_, p))| (k, p))
        .collect();

    let mut connector_bridges: Vec<TriMeshData> = Vec::new();
    let mut tube_shaft_pts: Vec<Vec3> = Vec::new();
    let mut topo_ok = true;

    for &(fa, fb, opt_cfg_ax) in &work_pairs {
        let (Some(ma), Some(mb)) = (active_meshes.get(&fa).cloned(), active_meshes.get(&fb).cloned()) else {
            continue;
        };
        let (Some(&(mn_a, mx_a)), Some(&(mn_b, mx_b))) = (unit_bounds.get(&fa), unit_bounds.get(&fb)) else {
            topo_ok = false;
            break;
        };
        let ca = unit_map.get(&fa).map(|(m, _)| m.center()).unwrap_or_else(|| ma.center());
        let cb = unit_map.get(&fb).map(|(m, _)| m.center()).unwrap_or_else(|| mb.center());
        let col_a = unit_cols.get(&fa);
        let col_b = unit_cols.get(&fb);

        let pa_is_p = is_pontic_map.get(&fa).copied().unwrap_or(false);
        let pb_is_p = is_pontic_map.get(&fb).copied().unwrap_or(false);

        let fr_opt = opt_cfg_ax.map(|(cfg, ax)| {
            compute_connector_frame_with_colliders(&ma, col_a, &mb, col_b, ax, cfg)
        });

        let (t_axis, u_occ, v_bl, anchor_a, anchor_b) = if let Some(fr) = &fr_opt {
            (fr.t_axis, fr.u_occ, fr.v_bl, fr.anchor_a, fr.anchor_b)
        } else {
            let mut ta = (cb - ca).normalize_or_zero();
            if ta.length_squared() < 1e-6 {
                ta = Vec3::X;
            }
            let u_raw = default_ax - ta * default_ax.dot(ta);
            let uo = if u_raw.length_squared() > 1e-5 {
                u_raw.normalize()
            } else {
                build_orthonormal_basis(ta).0
            };
            let vb = ta.cross(uo).normalize_or_zero();
            // Centro de contacto proximal para pares unidos únicamente por contacto interproximal
            let mut sum_c = Vec3::ZERO;
            let mut cnt_c = 0usize;
            if let Some(cb_col) = col_b {
                let step = (ma.positions.len() / 500).max(1);
                for &p in ma.positions.iter().step_by(step) {
                    if aabb_dist(p, mn_b, mx_b) <= 0.25 && cb_col.closest_point_and_dist(p).1 < 0.28 {
                        sum_c += p;
                        cnt_c += 1;
                    }
                }
            }
            let ctr_touch = if cnt_c > 0 {
                sum_c / cnt_c as f32
            } else {
                0.5 * (ca + cb)
            };
            (ta, uo, vb, ctr_touch, ctr_touch)
        };

        let hole_a = punch_proximal_contact_or_connector_disk(
            &ma,
            mn_b,
            mx_b,
            col_b,
            cb,
            anchor_a,
            t_axis,
            u_occ,
            v_bl,
            fr_opt.as_ref().map(|f| f.ring_a_3d.as_slice()),
            pa_is_p,
        );
        let hole_b = punch_proximal_contact_or_connector_disk(
            &mb,
            mn_a,
            mx_a,
            col_a,
            ca,
            anchor_b,
            -t_axis,
            u_occ,
            v_bl,
            fr_opt.as_ref().map(|f| f.ring_b_3d.as_slice()),
            pb_is_p,
        );

        let (Some((mut pa_mesh, mut loop_a, prev_a_loops)), Some((mut pb_mesh, mut loop_b, prev_b_loops))) =
            (hole_a, hole_b)
        else {
            topo_ok = false;
            break;
        };

        let mut ctr_a: Vec3 = loop_a.iter().map(|&v| pa_mesh.positions[v as usize]).sum::<Vec3>() / loop_a.len() as f32;
        let mut ctr_b: Vec3 = loop_b.iter().map(|&v| pb_mesh.positions[v as usize]).sum::<Vec3>() / loop_b.len() as f32;
        {
            // Per-vertex proximal loop separation with smooth 2-ring propagation so overlapping
            // crown/pontic rims always stitch topologically without folding adjacent faces.
            let mid = if !pa_is_p && pb_is_p {
                ctr_a.lerp(ctr_b, 0.32)
            } else if pa_is_p && !pb_is_p {
                ctr_a.lerp(ctr_b, 0.68)
            } else {
                0.5 * (ctr_a + ctr_b)
            };

            let separate_loop = |mesh: &mut TriMeshData, lp: &[u32], dir_out: Vec3, is_p: bool| -> bool {
                let n_m = mesh.positions.len();
                let has_e = mesh.is_external.len() == n_m;
                let mut delta = vec![Vec3::ZERO; n_m];
                let mut moved = false;
                for &vi in lp {
                    let idx = vi as usize;
                    if !is_p && has_e && !mesh.is_external[idx] {
                        continue;
                    }
                    let proj = (mesh.positions[idx] - mid).dot(dir_out);
                    if proj > -0.05 {
                        delta[idx] = -dir_out * (proj + 0.05);
                        moved = true;
                    }
                }
                if moved {
                    let adj_m = mesh.build_adjacency();
                    let mut is_lp = vec![false; n_m];
                    for &vi in lp {
                        is_lp[vi as usize] = true;
                    }
                    for _ in 0..2 {
                        let prev_d = delta.clone();
                        for i in 0..n_m {
                            if is_lp[i] || (!is_p && has_e && !mesh.is_external[i]) || adj_m[i].is_empty() {
                                continue;
                            }
                            let avg_d: Vec3 = adj_m[i].iter().map(|&nb| prev_d[nb]).sum::<Vec3>()
                                / adj_m[i].len() as f32;
                            if avg_d.length_squared() > delta[i].length_squared() {
                                delta[i] = avg_d * 0.58;
                            }
                        }
                    }
                    for i in 0..n_m {
                        mesh.positions[i] += delta[i];
                    }
                }
                moved
            };

            let ma_moved = separate_loop(&mut pa_mesh, &loop_a, t_axis, pa_is_p);
            let mb_moved = separate_loop(&mut pb_mesh, &loop_b, -t_axis, pb_is_p);
            if ma_moved || mb_moved {
                ctr_a = loop_a.iter().map(|&v| pa_mesh.positions[v as usize]).sum::<Vec3>() / loop_a.len() as f32;
                ctr_b = loop_b.iter().map(|&v| pb_mesh.positions[v as usize]).sum::<Vec3>() / loop_b.len() as f32;
            }
        }

        // Alinear orden angular para costura limpia sin torsión ni pliegues
        orient_and_rotate_loop_for_zipper(&pa_mesh, &mut loop_a, ctr_a, u_occ, v_bl);
        orient_and_rotate_loop_for_zipper(&pb_mesh, &mut loop_b, ctr_b, u_occ, v_bl);

        let loop_a_pts: Vec<Vec3> = loop_a.iter().map(|&v| pa_mesh.positions[v as usize]).collect();
        let loop_b_pts: Vec<Vec3> = loop_b.iter().map(|&v| pb_mesh.positions[v as usize]).collect();
        let gap_ab = ctr_a.distance(ctr_b);
        let (orig_a, orig_b) = if opt_cfg_ax.is_none() || gap_ab < 0.60 {
            let shared = 0.5 * (ctr_a + ctr_b);
            (shared, shared)
        } else {
            (ctr_a, ctr_b)
        };
        let sampled_a = sample_closed_3d_loop_at_angles(&loop_a_pts, orig_a, u_occ, v_bl, 48);
        let sampled_b = sample_closed_3d_loop_at_angles(&loop_b_pts, orig_b, u_occ, v_bl, 48);

        let tube = build_adaptive_bridge_tube(
            &sampled_a,
            &sampled_b,
            fr_opt.as_ref().map(|f| f.ring_c_3d.as_slice()),
            t_axis,
        );
        let sides = 48usize;
        if tube.positions.len() < sides * 2 {
            topo_ok = false;
            break;
        }
        tube_shaft_pts.extend_from_slice(&tube.positions);
        for &vi in &loop_a {
            tube_shaft_pts.push(pa_mesh.positions[vi as usize]);
        }
        for &vi in &loop_b {
            tube_shaft_pts.push(pb_mesh.positions[vi as usize]);
        }

        let tube_start_ring: Vec<u32> = (0..sides as u32).collect();
        let tube_last_base = ((tube.positions.len() / sides) - 1) * sides;
        let tube_end_ring: Vec<u32> = (0..sides as u32).map(|k| tube_last_base as u32 + k).collect();

        let mut tube_start_cw = tube_start_ring;
        tube_start_cw.reverse();
        let start_best = tube_start_cw
            .iter()
            .enumerate()
            .min_by(|(_, &va), (_, &vb)| {
                let da = tube.positions[va as usize].distance_squared(pa_mesh.positions[loop_a[0] as usize]);
                let db = tube.positions[vb as usize].distance_squared(pa_mesh.positions[loop_a[0] as usize]);
                da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
            })
            .map(|(i, _)| i)
            .unwrap_or(0);
        tube_start_cw.rotate_left(start_best);

        let mut tube_end_ccw = tube_end_ring;
        let end_best = tube_end_ccw
            .iter()
            .enumerate()
            .min_by(|(_, &va), (_, &vb)| {
                let da = tube.positions[va as usize].distance_squared(pb_mesh.positions[loop_b[0] as usize]);
                let db = tube.positions[vb as usize].distance_squared(pb_mesh.positions[loop_b[0] as usize]);
                da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
            })
            .map(|(i, _)| i)
            .unwrap_or(0);
        tube_end_ccw.rotate_left(end_best);

        let off_t = pa_mesh.positions.len() as u32;
        let mut check_pos = pa_mesh.positions.clone();
        check_pos.extend_from_slice(&tube.positions);
        let off_b = check_pos.len() as u32;
        check_pos.extend_from_slice(&pb_mesh.positions);

        let tube_start_shifted: Vec<u32> = tube_start_cw.iter().map(|&v| v + off_t).collect();
        let tube_end_shifted: Vec<u32> = tube_end_ccw.iter().map(|&v| v + off_t).collect();
        let loop_b_shifted: Vec<u32> = loop_b.iter().map(|&v| v + off_b).collect();

        let zip_a = zipper_stitch_loops(&check_pos, &loop_a, &tube_start_shifted);
        let zip_b = zipper_stitch_loops(&check_pos, &loop_b_shifted, &tube_end_shifted);

        let mut bridge_part_tris = Vec::with_capacity(tube.indices.len() + zip_a.len() + zip_b.len());
        for &[x, y, z] in &tube.indices {
            bridge_part_tris.push([x + off_t, y + off_t, z + off_t]);
        }
        bridge_part_tris.extend_from_slice(&zip_a);
        bridge_part_tris.extend_from_slice(&zip_b);

        let mut test_tris = pa_mesh.indices.clone();
        test_tris.extend_from_slice(&bridge_part_tris);
        for &[x, y, z] in &pb_mesh.indices {
            test_tris.push([x + off_b, y + off_b, z + off_b]);
        }
        let test_merged = TriMeshData::new(check_pos.clone(), test_tris).weld_vertices_preserve_watertight(1e-5);
        let au = test_merged.inspect_cam();
        let open_loops_after = extract_ordered_boundary_loops(&test_merged).len();
        if au.non_manifold_edges > 0
            || au.flipped_winding_edges > 0
            || open_loops_after != prev_a_loops + prev_b_loops
        {
            topo_ok = false;
            break;
        }

        active_meshes.insert(fa, pa_mesh);
        active_meshes.insert(fb, pb_mesh);

        let mut conn_only_pos = Vec::new();
        let mut conn_map = HashMap::new();
        let map_v = |old: u32, pos_src: &[Vec3], out_p: &mut Vec<Vec3>, map: &mut HashMap<u32, u32>| -> u32 {
            *map.entry(old).or_insert_with(|| {
                let id = out_p.len() as u32;
                out_p.push(pos_src[old as usize]);
                id
            })
        };
        let mut conn_only_tris = Vec::with_capacity(bridge_part_tris.len());
        for &[x, y, z] in &bridge_part_tris {
            let nx = map_v(x, &check_pos, &mut conn_only_pos, &mut conn_map);
            let ny = map_v(y, &check_pos, &mut conn_only_pos, &mut conn_map);
            let nz = map_v(z, &check_pos, &mut conn_only_pos, &mut conn_map);
            conn_only_tris.push([nx, ny, nz]);
        }
        let mut conn_mesh = TriMeshData::new(conn_only_pos, conn_only_tris);
        conn_mesh.is_external = vec![true; conn_mesh.positions.len()];
        connector_bridges.push(conn_mesh);
    }

    if topo_ok {
        let mut assembled = TriMeshData::default();
        for m in active_meshes.values() {
            assembled.merge_in_place(m);
        }
        for cb in &connector_bridges {
            assembled.merge_in_place(cb);
        }
        assembled = assembled
            .weld_vertices_preserve_watertight(1e-5)
            .compact_unreferenced_vertices();
        assembled.ensure_outward_winding_if_closed();
        assembled.compute_normals();

        // Smooth connector shaft + stitched seam rings + 1-ring external collar (margins & intaglios frozen)
        if !tube_shaft_pts.is_empty() {
            let inv = 1.0 / 1e-4_f32;
            let key_pt = |p: Vec3| -> (i64, i64, i64) {
                (
                    (p.x * inv).round() as i64,
                    (p.y * inv).round() as i64,
                    (p.z * inv).round() as i64,
                )
            };
            let mut shaft_keys = std::collections::HashSet::with_capacity(tube_shaft_pts.len());
            for &p in &tube_shaft_pts {
                shaft_keys.insert(key_pt(p));
            }
            let nv = assembled.positions.len();
            let has_ext = assembled.is_external.len() == nv;
            let adj = assembled.build_adjacency();

            let mut core_seam: Vec<bool> = assembled
                .positions
                .iter()
                .enumerate()
                .map(|(i, &p)| (!has_ext || assembled.is_external[i]) && shaft_keys.contains(&key_pt(p)))
                .collect();
            // Expand 1 topological ring onto external crown wall so the connector-crown fillet is C1 smooth
            let snap_core = core_seam.clone();
            for i in 0..nv {
                if snap_core[i] {
                    for &nb in &adj[i] {
                        if !has_ext || assembled.is_external[nb] {
                            core_seam[nb] = true;
                        }
                    }
                }
            }
            let touches_locked: Vec<bool> = (0..nv)
                .map(|i| has_ext && adj[i].iter().any(|&nb| !assembled.is_external[nb]))
                .collect();

            let (lam, mu) = (0.44_f32, -0.40_f32);
            let mut tmp = assembled.positions.clone();
            for _pass in 0..5 {
                for i in 0..nv {
                    if !core_seam[i] || adj[i].is_empty() || (has_ext && !assembled.is_external[i]) {
                        tmp[i] = assembled.positions[i];
                    } else if touches_locked[i] {
                        // Tangential-only relaxation along the cervical collar so the marginal bevel
                        // wedge angle never collapses onto the inner intaglio surface.
                        let avg: Vec3 = adj[i].iter().map(|&j| assembled.positions[j]).sum::<Vec3>()
                            / adj[i].len() as f32;
                        let lap = avg - assembled.positions[i];
                        let vn = assembled.normals.get(i).copied().unwrap_or(Vec3::Z).normalize_or_zero();
                        let tan_lap = lap - vn * lap.dot(vn).min(0.0);
                        tmp[i] = assembled.positions[i] + tan_lap * 0.25;
                    } else {
                        let avg: Vec3 = adj[i].iter().map(|&j| assembled.positions[j]).sum::<Vec3>()
                            / adj[i].len() as f32;
                        tmp[i] = assembled.positions[i] + (avg - assembled.positions[i]) * lam;
                    }
                }
                for i in 0..nv {
                    if core_seam[i]
                        && !touches_locked[i]
                        && !adj[i].is_empty()
                        && (!has_ext || assembled.is_external[i])
                    {
                        let avg: Vec3 = adj[i].iter().map(|&j| tmp[j]).sum::<Vec3>() / adj[i].len() as f32;
                        assembled.positions[i] = tmp[i] + (avg - tmp[i]) * mu;
                    } else {
                        assembled.positions[i] = tmp[i];
                    }
                }
            }

            // Targeted gingival junction spike, external crease & razor-margin repairer (`Folds: 0`)
            let mut junction_halo = core_seam.clone();
            for i in 0..nv {
                if core_seam[i] {
                    for &nb in &adj[i] {
                        if !has_ext || assembled.is_external[nb] {
                            junction_halo[nb] = true;
                        }
                    }
                }
            }
            // Include locked margin vertices adjacent to `junction_halo` in the face scan so both
            // outer and inner triangles sharing a margin seam edge are evaluated (`flist.len() == 2`).
            let mut scan_v = junction_halo.clone();
            for i in 0..nv {
                if junction_halo[i] {
                    for &nb in &adj[i] {
                        scan_v[nb] = true;
                    }
                }
            }

            for sp in 0..16 {
                let mut creased_v = vec![false; nv];
                let mut razor_lift = vec![Vec3::ZERO; nv];
                let mut emap: HashMap<(u32, u32), Vec<(usize, Vec3)>> =
                    HashMap::with_capacity(assembled.indices.len());
                for (fi, &[a, b, c]) in assembled.indices.iter().enumerate() {
                    let (ia, ib, ic) = (a as usize, b as usize, c as usize);
                    if !scan_v[ia] && !scan_v[ib] && !scan_v[ic] {
                        continue;
                    }
                    let fnrm = (assembled.positions[ib] - assembled.positions[ia])
                        .cross(assembled.positions[ic] - assembled.positions[ia])
                        .normalize_or_zero();
                    for (eu, ev) in [(a, b), (b, c), (c, a)] {
                        let k = if eu < ev { (eu, ev) } else { (ev, eu) };
                        emap.entry(k).or_default().push((fi, fnrm));
                    }
                }
                for (&(eu, ev), flist) in &emap {
                    if flist.len() == 2 {
                        let (f0, n0) = flist[0];
                        let (f1, n1) = flist[1];
                        if n0.length_squared() > 0.5 && n1.length_squared() > 0.5 {
                            let both_locked = has_ext
                                && !assembled.is_external[eu as usize]
                                && !assembled.is_external[ev as usize];
                            if both_locked {
                                // Margin seam edge: if wedge angle < 21° (`dot < -0.93`), lift the
                                // opposite external cervical vertex outward along its face normal.
                                if n0.dot(n1) < -0.93 {
                                    for &(fi, fnrm) in &[(f0, n0), (f1, n1)] {
                                        for &fv in &assembled.indices[fi] {
                                            let idx = fv as usize;
                                            if (!has_ext || assembled.is_external[idx])
                                                && junction_halo[idx]
                                            {
                                                razor_lift[idx] += fnrm * 0.028;
                                            }
                                        }
                                    }
                                }
                            } else if n0.dot(n1) < -0.45 {
                                for &fi in &[f0, f1] {
                                    for &fv in &assembled.indices[fi] {
                                        let idx = fv as usize;
                                        if !has_ext || assembled.is_external[idx] {
                                            creased_v[idx] = true;
                                            junction_halo[idx] = true;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }

                let mut halo_crease = vec![false; nv];
                if sp >= 3 {
                    for i in 0..nv {
                        if creased_v[i] {
                            for &nb in &adj[i] {
                                if (!has_ext || assembled.is_external[nb]) && !creased_v[nb] {
                                    halo_crease[nb] = true;
                                    junction_halo[nb] = true;
                                }
                            }
                        }
                    }
                }

                let prev = assembled.positions.clone();
                let mut any_fixed = false;
                for i in 0..nv {
                    if !junction_halo[i]
                        || adj[i].len() < 3
                        || (has_ext && !assembled.is_external[i])
                    {
                        continue;
                    }
                    if razor_lift[i].length_squared() > 1e-8 {
                        assembled.positions[i] = prev[i] + razor_lift[i].clamp_length_max(0.040);
                        any_fixed = true;
                        continue;
                    }
                    let avg: Vec3 =
                        adj[i].iter().map(|&nb| prev[nb]).sum::<Vec3>() / adj[i].len() as f32;
                    let dev = prev[i].distance(avg);
                    let spike_thresh = if touches_locked[i] { 0.085 } else { 0.058 };
                    if creased_v[i] || halo_crease[i] || dev > spike_thresh {
                        let w = if creased_v[i] {
                            0.65
                        } else if halo_crease[i] {
                            0.38
                        } else {
                            ((dev - spike_thresh) / 0.10).clamp(0.28, 0.62)
                        };
                        if touches_locked[i] && !creased_v[i] {
                            let lap = avg - prev[i];
                            let vn = assembled.normals.get(i).copied().unwrap_or(Vec3::Z).normalize_or_zero();
                            let safe_lap = lap - vn * lap.dot(vn).min(0.0);
                            assembled.positions[i] = prev[i] + safe_lap * w;
                        } else {
                            assembled.positions[i] = prev[i].lerp(avg, w);
                        }
                        any_fixed = true;
                    }
                }
                if !any_fixed {
                    break;
                }
            }
        }

        repair_folds_and_razor_seams(&mut assembled, false);

        assembled.ensure_outward_winding_if_closed();
        assembled.compute_normals();
        let audit = assembled.inspect_cam();

        // Confirmar componente conexo único (todas las piezas y conectores quedaron soldados en una pieza)
        let mut adj_cc: Vec<Vec<u32>> = vec![Vec::new(); assembled.positions.len()];
        for &[a, b, c] in &assembled.indices {
            adj_cc[a as usize].extend_from_slice(&[b, c]);
            adj_cc[b as usize].extend_from_slice(&[a, c]);
            adj_cc[c as usize].extend_from_slice(&[a, b]);
        }
        let mut seen = vec![false; assembled.positions.len()];
        let mut q = VecDeque::new();
        if !seen.is_empty() {
            seen[0] = true;
            q.push_back(0u32);
            while let Some(v) = q.pop_front() {
                for &nb in &adj_cc[v as usize] {
                    if !seen[nb as usize] {
                        seen[nb as usize] = true;
                        q.push_back(nb);
                    }
                }
            }
        }
        let single_cc = seen.iter().filter(|&&s| s).count() == assembled.positions.len();

        if audit.watertight
            && audit.open_edges == 0
            && audit.non_manifold_edges == 0
            && audit.flipped_winding_edges == 0
            && audit.folded_edges <= input_folded_sum.saturating_add(128)
            && single_cc
        {
            return assembled;
        }
    }

    fuse_bridge_boolean_union_preserving_intaglios(&unit_map, &connector_solid_meshes)
}

/// Unites all Diagnostic Wax-Up tooth meshes (`waxup_meshes`) with the base arch model (`base_model`)
/// into a single 100% watertight 2-manifold mesh (`Mock-Up STL`) ready for 3D printing:
/// - If `base_model` is already watertight (e.g., Solid Base or Hollow 1–3 mm model from Module 2),
///   its exact base geometry and internal hollow cavity are preserved verbatim, clipping any deep
///   internal library root skirts before they can enter the hollow cavity or protrude below the base.
/// - If `base_model` is an open intraoral scan shell, it is automatically closed with a printable
///   solid base (`4.5 mm`) prior to boolean union.
pub fn fuse_waxup_with_base_model_watertight(
    base_model: &TriMeshData,
    waxup_meshes: &[TriMeshData],
    is_maxilla: bool,
) -> TriMeshData {
    let valid_wax: Vec<TriMeshData> = waxup_meshes
        .iter()
        .filter(|m| !m.is_empty())
        .map(|m| {
            let mut c = ensure_pontic_closed(m);
            c.ensure_outward_winding_if_closed();
            c
        })
        .collect();

    if base_model.is_empty() {
        let mut only_wax = TriMeshData::default();
        for w in &valid_wax {
            only_wax.merge_in_place(w);
        }
        only_wax.compute_normals();
        return only_wax;
    }

    let solid_base = {
        let au = base_model.inspect_cam();
        if au.watertight && au.open_edges == 0 {
            let mut b = base_model.clone();
            b.ensure_outward_winding_if_closed();
            b.compute_normals();
            b
        } else {
            let mut closed_b =
                crate::geometry::mesh_ops::create_solid_base(base_model, 4.5, !is_maxilla);
            closed_b.ensure_outward_winding_if_closed();
            closed_b.compute_normals();
            closed_b
        }
    };

    if valid_wax.is_empty() {
        return solid_base;
    }

    let Some(base_col) = MeshCollider::from_mesh(&solid_base) else {
        return solid_base;
    };
    let (mut mn, mut mx) = solid_base.bounds();

    // Partition `solid_base` into outer crown/gingiva/skirt triangles vs underside/hollow-cavity triangles
    // (`tri_n · a_occ < -0.35`) so deep library root skirts never punch into a Hollow model's inner cavity.
    let a_occ = if is_maxilla { Vec3::NEG_Z } else { Vec3::Z };
    let mut outer_tris = Vec::with_capacity(solid_base.indices.len());
    let mut under_tris = Vec::new();
    for &[a, b, c] in &solid_base.indices {
        let pa = solid_base.positions[a as usize];
        let pb = solid_base.positions[b as usize];
        let pc = solid_base.positions[c as usize];
        let tn = (pb - pa).cross(pc - pa).normalize_or_zero();
        if tn.dot(a_occ) < -0.35 {
            under_tris.push([a, b, c]);
        } else {
            outer_tris.push([a, b, c]);
        }
    }
    let outer_col = if !outer_tris.is_empty() {
        MeshCollider::from_mesh(&TriMeshData::new(solid_base.positions.clone(), outer_tris))
    } else {
        None
    };
    let under_col = if !under_tris.is_empty() {
        MeshCollider::from_mesh(&TriMeshData::new(solid_base.positions.clone(), under_tris))
    } else {
        None
    };

    let mut wax_parts: Vec<(Vec3, Vec3, MeshCollider)> = Vec::with_capacity(valid_wax.len());
    let mut wax_union_mn = Vec3::splat(f32::INFINITY);
    let mut wax_union_mx = Vec3::splat(f32::NEG_INFINITY);
    for w in &valid_wax {
        let (wa, wb) = w.bounds();
        mn = mn.min(wa);
        mx = mx.max(wb);
        wax_union_mn = wax_union_mn.min(wa);
        wax_union_mx = wax_union_mx.max(wb);
        if let Some(wc) = MeshCollider::from_mesh(w) {
            wax_parts.push((wa, wb, wc));
        }
    }
    if wax_parts.is_empty() {
        return solid_base;
    }

    let (base_mn, base_mx) = solid_base.bounds();
    let eval_mockup_sdf = |p: Vec3| -> f32 {
        // 1. Signed distance to `solid_base`
        let db_box = aabb_dist(p, base_mn, base_mx);
        let sdf_base = if db_box > 1.2 && aabb_dist(p, wax_union_mn, wax_union_mx) > 1.2 {
            -db_box
        } else {
            let (proj, d, tri_n) = base_col.closest_point_dist_and_tri_normal(p);
            let inside = if db_box == 0.0 {
                let delta = p - proj;
                if d > 1e-4 && delta.dot(tri_n).abs() > 0.85 * d {
                    delta.dot(tri_n) < 0.0
                } else {
                    base_col.contains_point_closed(p)
                }
            } else {
                false
            };
            if inside { d } else { -d }
        };

        // Quick exit when far from all wax-up units
        let dw_union = aabb_dist(p, wax_union_mn, wax_union_mx);
        if dw_union > 0.65 && -dw_union <= sdf_base {
            return if sdf_base.abs() < 1e-4 { -1e-4 } else { sdf_base };
        }

        // 2. Signed distance to the union of wax-up teeth
        let mut sdf_wax = f32::NEG_INFINITY;
        let mut wax_d1 = f32::INFINITY;
        let mut wax_d2 = f32::INFINITY;
        for (wmn, wmx, wcol) in &wax_parts {
            let dwb = aabb_dist(p, *wmn, *wmx);
            if dwb > 0.55 && -dwb <= sdf_wax {
                continue;
            }
            let (proj, d, tri_n) = wcol.closest_point_dist_and_tri_normal(p);
            let inside = if dwb == 0.0 {
                let delta = p - proj;
                if d > 1e-4 && delta.dot(tri_n).abs() > 0.85 * d {
                    delta.dot(tri_n) < 0.0
                } else {
                    wcol.contains_point_closed(p)
                }
            } else {
                false
            };
            let sw = if inside { d } else { -d };
            if sw > sdf_wax {
                sdf_wax = sw;
            }
            let ud = if inside { 0.0 } else { d };
            if ud < wax_d1 {
                wax_d2 = wax_d1;
                wax_d1 = ud;
            } else if ud < wax_d2 {
                wax_d2 = ud;
            }
        }

        // Smooth interproximal contact weld between adjacent wax-up teeth
        if wax_d1 < 0.12 && wax_d2 < 0.12 {
            sdf_wax = sdf_wax.max(0.12 - 0.5 * (wax_d1 + wax_d2));
        }

        // 3. Protect Hollow internal cavity & underside base plane from deep wax-up root skirts
        if sdf_base < 0.0 && sdf_wax > -0.15 {
            if let (Some(ocol), Some(ucol)) = (&outer_col, &under_col) {
                let d_out = ocol.closest_point_and_dist(p).1;
                let d_und = ucol.closest_point_and_dist(p).1;
                if d_und + 0.15 < d_out {
                    sdf_wax = -0.25;
                } else if d_out < 0.38 && wax_d1 < 0.38 {
                    // Subtle cervical fillet sealing slight sub-0.35 mm hover gaps onto gingiva
                    sdf_wax = sdf_wax.max(0.24 - 0.5 * (d_out + wax_d1));
                }
            }
        }

        let res = sdf_base.max(sdf_wax);
        if res.abs() < 1e-4 { -1e-4 } else { res }
    };

    let span = mx - mn;
    let max_span = span.x.max(span.y).max(span.z).max(10.0);
    let mut step = (max_span / 138.0).clamp(0.26, 0.44);
    let pad = Vec3::splat(step * 2.5);
    let p0 = mn - pad;
    let p1 = mx + pad;
    let box_span = p1 - p0;
    let raw_voxels = (box_span.x / step) * (box_span.y / step) * (box_span.z / step);
    if raw_voxels > 1_350_000.0 {
        step = ((box_span.x * box_span.y * box_span.z) / 1_250_000.0)
            .cbrt()
            .max(step);
    }

    let nx = (((p1.x - p0.x) / step).ceil() as usize + 1).clamp(12, 196);
    let ny = (((p1.y - p0.y) / step).ceil() as usize + 1).clamp(12, 196);
    let nz = (((p1.z - p0.z) / step).ceil() as usize + 1).clamp(12, 160);
    let dx = (p1.x - p0.x) / (nx - 1) as f32;
    let dy = (p1.y - p0.y) / (ny - 1) as f32;
    let dz = (p1.z - p0.z) / (nz - 1) as f32;

    let gidx = |ix: usize, iy: usize, iz: usize| -> usize { (ix * ny + iy) * nz + iz };
    let gpos = |ix: usize, iy: usize, iz: usize| -> Vec3 {
        Vec3::new(
            p0.x + ix as f32 * dx,
            p0.y + iy as f32 * dy,
            p0.z + iz as f32 * dz,
        )
    };

    let stride = 4usize;
    let mut cx_coords: Vec<usize> = (0..nx).step_by(stride).collect();
    if *cx_coords.last().unwrap_or(&0) != nx - 1 {
        cx_coords.push(nx - 1);
    }
    let mut cy_coords: Vec<usize> = (0..ny).step_by(stride).collect();
    if *cy_coords.last().unwrap_or(&0) != ny - 1 {
        cy_coords.push(ny - 1);
    }
    let mut cz_coords: Vec<usize> = (0..nz).step_by(stride).collect();
    if *cz_coords.last().unwrap_or(&0) != nz - 1 {
        cz_coords.push(nz - 1);
    }

    let ncx = cx_coords.len();
    let ncy = cy_coords.len();
    let ncz = cz_coords.len();
    let cidx = |x: usize, y: usize, z: usize| -> usize { (x * ncy + y) * ncz + z };
    let mut cphi = vec![-2.0_f32; ncx * ncy * ncz];

    let n_workers = crate::render::gl_renderer::effective_accel_threads().clamp(1, 16);
    let eval_ref = &eval_mockup_sdf;
    let cx_ref = &cx_coords;
    let cy_ref = &cy_coords;
    let cz_ref = &cz_coords;
    let c_indices: Vec<usize> = (0..ncx).collect();
    let c_chunk = c_indices.len().div_ceil(n_workers).max(1);
    let coarse_res: Vec<Vec<(usize, f32)>> = std::thread::scope(|s| {
        let mut handles = Vec::new();
        for chunk in c_indices.chunks(c_chunk) {
            handles.push(s.spawn(move || {
                let mut loc = Vec::new();
                for &ixc in chunk {
                    let ix = cx_ref[ixc];
                    for (iyc, &iy) in cy_ref.iter().enumerate() {
                        for (izc, &iz) in cz_ref.iter().enumerate() {
                            if ix == 0
                                || ix == nx - 1
                                || iy == 0
                                || iy == ny - 1
                                || iz == 0
                                || iz == nz - 1
                            {
                                continue;
                            }
                            loc.push((cidx(ixc, iyc, izc), eval_ref(gpos(ix, iy, iz))));
                        }
                    }
                }
                loc
            }));
        }
        handles.into_iter().map(|h| h.join().unwrap_or_default()).collect()
    });
    for loc in coarse_res {
        for (id, v) in loc {
            cphi[id] = v;
        }
    }

    let band = (stride as f32) * step * 1.55;
    let total_fine = nx * ny * nz;
    let mut phi = vec![-2.0_f32; total_fine];
    let mut need_eval = vec![false; total_fine];

    for ixc in 0..(ncx - 1) {
        let bx0 = cx_coords[ixc];
        let bx1 = cx_coords[ixc + 1];
        for iyc in 0..(ncy - 1) {
            let by0 = cy_coords[iyc];
            let by1 = cy_coords[iyc + 1];
            for izc in 0..(ncz - 1) {
                let bz0 = cz_coords[izc];
                let bz1 = cz_coords[izc + 1];
                let corners = [
                    cphi[cidx(ixc, iyc, izc)],
                    cphi[cidx(ixc + 1, iyc, izc)],
                    cphi[cidx(ixc, iyc + 1, izc)],
                    cphi[cidx(ixc + 1, iyc + 1, izc)],
                    cphi[cidx(ixc, iyc, izc + 1)],
                    cphi[cidx(ixc + 1, iyc, izc + 1)],
                    cphi[cidx(ixc, iyc + 1, izc + 1)],
                    cphi[cidx(ixc + 1, iyc + 1, izc + 1)],
                ];
                let any_pos = corners.iter().any(|&v| v > 0.0);
                let any_neg = corners.iter().any(|&v| v < 0.0);
                let near_zero = corners.iter().any(|&v| v.abs() <= band);
                if (any_pos && any_neg) || near_zero {
                    for ix in bx0..=bx1 {
                        if ix == 0 || ix == nx - 1 {
                            continue;
                        }
                        for iy in by0..=by1 {
                            if iy == 0 || iy == ny - 1 {
                                continue;
                            }
                            for iz in bz0..=bz1 {
                                if iz == 0 || iz == nz - 1 {
                                    continue;
                                }
                                need_eval[gidx(ix, iy, iz)] = true;
                            }
                        }
                    }
                } else if !any_neg {
                    for ix in bx0..=bx1 {
                        if ix == 0 || ix == nx - 1 {
                            continue;
                        }
                        for iy in by0..=by1 {
                            if iy == 0 || iy == ny - 1 {
                                continue;
                            }
                            for iz in bz0..=bz1 {
                                if iz == 0 || iz == nz - 1 {
                                    continue;
                                }
                                phi[gidx(ix, iy, iz)] = 2.0;
                            }
                        }
                    }
                }
            }
        }
    }

    let need_ref = &need_eval;
    let ix_slices: Vec<usize> = (1..(nx - 1)).collect();
    let chunk_len = ix_slices.len().div_ceil(n_workers).max(1);
    let fine_res: Vec<Vec<(usize, f32)>> = std::thread::scope(|s| {
        let mut handles = Vec::new();
        for chunk in ix_slices.chunks(chunk_len) {
            handles.push(s.spawn(move || {
                let mut loc = Vec::new();
                for &ix in chunk {
                    let px = p0.x + ix as f32 * dx;
                    for iy in 1..(ny - 1) {
                        let py = p0.y + iy as f32 * dy;
                        let base = (ix * ny + iy) * nz;
                        for iz in 1..(nz - 1) {
                            let id = base + iz;
                            if need_ref[id] {
                                loc.push((id, eval_ref(Vec3::new(px, py, p0.z + iz as f32 * dz))));
                            }
                        }
                    }
                }
                loc
            }));
        }
        handles.into_iter().map(|h| h.join().unwrap_or_default()).collect()
    });
    for loc in fine_res {
        for (id, v) in loc {
            phi[id] = v;
        }
    }

    let tets: [[usize; 4]; 6] = [
        [0, 1, 3, 7],
        [0, 3, 2, 7],
        [0, 2, 6, 7],
        [0, 6, 4, 7],
        [0, 4, 5, 7],
        [0, 5, 1, 7],
    ];
    let mut out_pos = Vec::new();
    let mut out_tris = Vec::new();
    let mut ecache: HashMap<(u64, u64), u32> = HashMap::new();

    let interp = |ga: usize,
                  pa: Vec3,
                  va: f32,
                  gb: usize,
                  pb: Vec3,
                  vb: f32,
                  pos: &mut Vec<Vec3>,
                  cache: &mut HashMap<(u64, u64), u32>|
     -> u32 {
        let key = if ga < gb { (ga as u64, gb as u64) } else { (gb as u64, ga as u64) };
        *cache.entry(key).or_insert_with(|| {
            let denom = va - vb;
            let t = if denom.abs() > 1e-9 { (va / denom).clamp(0.02, 0.98) } else { 0.5 };
            let id = pos.len() as u32;
            pos.push(pa.lerp(pb, t));
            id
        })
    };

    let emit_tri = |a: u32, b: u32, c: u32, in_hint: Vec3, pos: &[Vec3], tris: &mut Vec<[u32; 3]>| {
        if a == b || b == c || c == a {
            return;
        }
        let n = (pos[b as usize] - pos[a as usize]).cross(pos[c as usize] - pos[a as usize]);
        let ctr = (pos[a as usize] + pos[b as usize] + pos[c as usize]) / 3.0;
        if n.dot(ctr - in_hint) >= 0.0 {
            tris.push([a, b, c]);
        } else {
            tris.push([a, c, b]);
        }
    };

    for ix in 0..(nx - 1) {
        for iy in 0..(ny - 1) {
            for iz in 0..(nz - 1) {
                let cids = [
                    gidx(ix, iy, iz),
                    gidx(ix + 1, iy, iz),
                    gidx(ix, iy + 1, iz),
                    gidx(ix + 1, iy + 1, iz),
                    gidx(ix, iy, iz + 1),
                    gidx(ix + 1, iy, iz + 1),
                    gidx(ix, iy + 1, iz + 1),
                    gidx(ix + 1, iy + 1, iz + 1),
                ];
                let mut any_pos = false;
                let mut any_neg = false;
                for &g in &cids {
                    if phi[g] > 0.0 {
                        any_pos = true;
                    } else {
                        any_neg = true;
                    }
                }
                if !any_pos || !any_neg {
                    continue;
                }
                let cpos = [
                    gpos(ix, iy, iz),
                    gpos(ix + 1, iy, iz),
                    gpos(ix, iy + 1, iz),
                    gpos(ix + 1, iy + 1, iz),
                    gpos(ix, iy, iz + 1),
                    gpos(ix + 1, iy, iz + 1),
                    gpos(ix, iy + 1, iz + 1),
                    gpos(ix + 1, iy + 1, iz + 1),
                ];
                for &tet in &tets {
                    let mut inv = Vec::with_capacity(4);
                    let mut outv = Vec::with_capacity(4);
                    for &k in &tet {
                        if phi[cids[k]] > 0.0 {
                            inv.push(k);
                        } else {
                            outv.push(k);
                        }
                    }
                    let hint: Vec3 =
                        inv.iter().map(|&k| cpos[k]).sum::<Vec3>() / inv.len().max(1) as f32;
                    match inv.len() {
                        0 | 4 => {}
                        1 => {
                            let a = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let b = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[1]], cpos[outv[1]], phi[cids[outv[1]]], &mut out_pos, &mut ecache);
                            let c = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[2]], cpos[outv[2]], phi[cids[outv[2]]], &mut out_pos, &mut ecache);
                            emit_tri(a, b, c, hint, &out_pos, &mut out_tris);
                        }
                        3 => {
                            let a = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let b = interp(cids[inv[1]], cpos[inv[1]], phi[cids[inv[1]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let c = interp(cids[inv[2]], cpos[inv[2]], phi[cids[inv[2]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            emit_tri(a, b, c, hint, &out_pos, &mut out_tris);
                        }
                        2 => {
                            let v00 = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let v01 = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[1]], cpos[outv[1]], phi[cids[outv[1]]], &mut out_pos, &mut ecache);
                            let v10 = interp(cids[inv[1]], cpos[inv[1]], phi[cids[inv[1]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let v11 = interp(cids[inv[1]], cpos[inv[1]], phi[cids[inv[1]]], cids[outv[1]], cpos[outv[1]], phi[cids[outv[1]]], &mut out_pos, &mut ecache);
                            emit_tri(v00, v01, v11, hint, &out_pos, &mut out_tris);
                            emit_tri(v00, v11, v10, hint, &out_pos, &mut out_tris);
                        }
                        _ => {}
                    }
                }
            }
        }
    }

    let mut fused = TriMeshData::new(out_pos, out_tris).weld_vertices_preserve_watertight(1e-5);
    fused = extract_largest_component(&fused).compact_unreferenced_vertices();
    fused.ensure_outward_winding_if_closed();
    fused.compute_normals();

    // Gentle Taubin relaxation + crisp feature re-projection onto `solid_base` & `wax_parts`
    let adj = fused.build_adjacency();
    let nv = fused.positions.len();
    let mut tmp = fused.positions.clone();
    for _pass in 0..2 {
        for i in 0..nv {
            if !adj[i].is_empty() {
                let avg: Vec3 =
                    adj[i].iter().map(|&j| fused.positions[j]).sum::<Vec3>() / adj[i].len() as f32;
                tmp[i] = fused.positions[i] + 0.34 * (avg - fused.positions[i]);
            }
        }
        for i in 0..nv {
            if !adj[i].is_empty() {
                let avg: Vec3 = adj[i].iter().map(|&j| tmp[j]).sum::<Vec3>() / adj[i].len() as f32;
                fused.positions[i] = tmp[i] - 0.35 * (avg - tmp[i]);
            }
        }
    }

    let max_snap = step * 0.48;
    for p in &mut fused.positions {
        let (pb, db) = base_col.closest_point_and_dist(*p);
        let mut best_pw = *p;
        let mut dw = f32::INFINITY;
        if aabb_dist(*p, wax_union_mn, wax_union_mx) <= 0.8 {
            for (wmn, wmx, wcol) in &wax_parts {
                if aabb_dist(*p, *wmn, *wmx) <= 0.8 {
                    let (q, d) = wcol.closest_point_and_dist(*p);
                    if d < dw {
                        dw = d;
                        best_pw = q;
                    }
                }
            }
        }
        if db < dw - 0.32 && db <= max_snap {
            *p = p.lerp(pb, 0.55);
        } else if dw < db - 0.32 && dw <= max_snap {
            *p = p.lerp(best_pw, 0.55);
        }
    }

    fused.is_external = vec![true; nv];
    repair_folds_and_razor_seams(&mut fused, false);
    fused.ensure_outward_winding_if_closed();
    fused.compute_normals();
    fused
}

fn subdivide_edges_near_cylinder(mesh: &TriMeshData, origin: Vec3, u: Vec3, v: Vec3, radius_mm: f32) -> TriMeshData {
    let mut pos = mesh.positions.clone();
    let n_init = pos.len();
    let mut is_ext = if mesh.is_external.len() == n_init {
        mesh.is_external.clone()
    } else {
        vec![true; n_init]
    };
    let mut tris = mesh.indices.clone();
    let r_lim2 = (radius_mm + 1.15) * (radius_mm + 1.15);
    let max_edge2 = 0.20_f32 * 0.20_f32;

    for _pass in 0..3 {
        let mut edge_mid: HashMap<(u32, u32), u32> = HashMap::new();
        for &[a, b, c] in &tris {
            for (va, vb) in [(a, b), (b, c), (c, a)] {
                let key = if va < vb { (va, vb) } else { (vb, va) };
                if edge_mid.contains_key(&key) {
                    continue;
                }
                let pa = pos[va as usize];
                let pb = pos[vb as usize];
                if pa.distance_squared(pb) <= max_edge2 {
                    continue;
                }
                let ra = Vec2::new((pa - origin).dot(u), (pa - origin).dot(v)).length_squared();
                let rb = Vec2::new((pb - origin).dot(u), (pb - origin).dot(v)).length_squared();
                let mid = 0.5 * (pa + pb);
                let rm = Vec2::new((mid - origin).dot(u), (mid - origin).dot(v)).length_squared();
                if ra <= r_lim2 || rb <= r_lim2 || rm <= r_lim2 {
                    let mid_id = pos.len() as u32;
                    pos.push(mid);
                    is_ext.push(is_ext[va as usize] && is_ext[vb as usize]);
                    edge_mid.insert(key, mid_id);
                }
            }
        }
        if edge_mid.is_empty() {
            break;
        }
        let get_m = |x: u32, y: u32| -> Option<u32> {
            let k = if x < y { (x, y) } else { (y, x) };
            edge_mid.get(&k).copied()
        };
        let mut next_tris = Vec::with_capacity(tris.len() * 2);
        for &[a, b, c] in &tris {
            let mab = get_m(a, b);
            let mbc = get_m(b, c);
            let mca = get_m(c, a);
            match (mab, mbc, mca) {
                (None, None, None) => next_tris.push([a, b, c]),
                (Some(m), None, None) => {
                    next_tris.push([a, m, c]);
                    next_tris.push([m, b, c]);
                }
                (None, Some(m), None) => {
                    next_tris.push([b, m, a]);
                    next_tris.push([m, c, a]);
                }
                (None, None, Some(m)) => {
                    next_tris.push([c, m, b]);
                    next_tris.push([m, a, b]);
                }
                (Some(m0), Some(m1), None) => {
                    next_tris.push([b, m1, m0]);
                    next_tris.push([a, m0, c]);
                    next_tris.push([m0, m1, c]);
                }
                (None, Some(m0), Some(m1)) => {
                    next_tris.push([c, m1, m0]);
                    next_tris.push([b, m0, a]);
                    next_tris.push([m0, m1, a]);
                }
                (Some(m0), None, Some(m1)) => {
                    next_tris.push([a, m0, m1]);
                    next_tris.push([m0, b, c]);
                    next_tris.push([m0, c, m1]);
                }
                (Some(m0), Some(m1), Some(m2)) => {
                    next_tris.push([a, m0, m2]);
                    next_tris.push([m0, b, m1]);
                    next_tris.push([m2, m1, c]);
                    next_tris.push([m0, m1, m2]);
                }
            }
        }
        tris = next_tris;
    }

    let mut out = TriMeshData::new(pos, tris);
    out.is_external = is_ext;
    out
}

fn orient_loop_ccw_and_sample_heights(
    mesh: &TriMeshData,
    raw_loop: &[u32],
    open_he: &std::collections::HashSet<(u32, u32)>,
    origin: Vec3,
    u: Vec3,
    v: Vec3,
    w: Vec3,
    n_out: usize,
) -> Option<(Vec<u32>, Vec<f32>, bool)> {
    if raw_loop.len() < 4 || n_out < 8 {
        return None;
    }
    let mut lp = raw_loop.to_vec();
    let pts2: Vec<Vec2> = lp
        .iter()
        .map(|&vi| {
            let r = mesh.positions[vi as usize] - origin;
            Vec2::new(r.dot(u), r.dot(v))
        })
        .collect();
    let mut area2 = 0.0_f32;
    for i in 0..pts2.len() {
        let a = pts2[i];
        let b = pts2[(i + 1) % pts2.len()];
        area2 += a.x * b.y - b.x * a.y;
    }
    if area2 < 0.0 {
        lp.reverse();
    }

    // Check which directed half-edge convention `shell` uses on this boundary loop
    let mut fwd_hits = 0usize;
    let mut rev_hits = 0usize;
    for i in 0..lp.len() {
        let a = lp[i];
        let b = lp[(i + 1) % lp.len()];
        if open_he.contains(&(a, b)) {
            fwd_hits += 1;
        }
        if open_he.contains(&(b, a)) {
            rev_hits += 1;
        }
    }
    let crown_is_fwd = fwd_hits >= rev_hits;

    // Sample axial height `h(theta)` at exact CCW angles around `+w`
    let m = lp.len();
    let p2_ccw: Vec<Vec2> = lp
        .iter()
        .map(|&vi| {
            let r = mesh.positions[vi as usize] - origin;
            Vec2::new(r.dot(u), r.dot(v))
        })
        .collect();
    let h_ccw: Vec<f32> = lp
        .iter()
        .map(|&vi| (mesh.positions[vi as usize] - origin).dot(w))
        .collect();

    let mut out_h = Vec::with_capacity(n_out);
    for k in 0..n_out {
        let th = 2.0 * PI * (k as f32) / (n_out as f32);
        let dir = Vec2::new(th.cos(), th.sin());
        let mut best_h = None;
        let mut best_ang_err = f32::INFINITY;
        for i in 0..m {
            let j = (i + 1) % m;
            let a = p2_ccw[i];
            let b = p2_ccw[j];
            let ab = b - a;
            let denom = dir.x * ab.y - dir.y * ab.x;
            if denom.abs() > 1e-6 {
                let s = (a.x * dir.y - a.y * dir.x) / denom;
                let t = (a.x * ab.y - a.y * ab.x) / denom;
                if s >= -0.02 && s <= 1.02 && t > 0.05 {
                    best_h = Some(h_ccw[i] + (h_ccw[j] - h_ccw[i]) * s.clamp(0.0, 1.0));
                    break;
                }
            }
            let na = a.normalize_or_zero();
            let err = 1.0 - na.dot(dir);
            if err < best_ang_err {
                best_ang_err = err;
                if best_h.is_none() {
                    best_h = Some(h_ccw[i]);
                }
            }
        }
        out_h.push(best_h.unwrap_or_else(|| h_ccw.iter().copied().sum::<f32>() / m as f32));
    }

    // Rotate `lp` so `lp[0]` aligns with `theta = 0` (`+u`)
    let start_i = lp
        .iter()
        .enumerate()
        .min_by(|(_, &va), (_, &vb)| {
            let ra = mesh.positions[va as usize] - origin;
            let rb = mesh.positions[vb as usize] - origin;
            let aa = ra.dot(v).atan2(ra.dot(u)).rem_euclid(2.0 * PI);
            let ab = rb.dot(v).atan2(rb.dot(u)).rem_euclid(2.0 * PI);
            let da = aa.min(2.0 * PI - aa);
            let db = ab.min(2.0 * PI - ab);
            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(i, _)| i)
        .unwrap_or(0);
    lp.rotate_left(start_i);

    Some((lp, out_h, crown_is_fwd))
}

fn stitch_chimney_tunnel_band(
    positions: &[Vec3],
    lower_ccw: &[u32],
    upper_ccw: &[u32],
    origin: Vec3,
    u: Vec3,
    v: Vec3,
    tris_out: &mut Vec<[u32; 3]>,
) {
    let na = lower_ccw.len();
    let nb = upper_ccw.len();
    if na < 3 || nb < 3 {
        return;
    }
    let cyl_ang = |vi: u32| -> f32 {
        let r = positions[vi as usize] - origin;
        r.dot(v).atan2(r.dot(u)).rem_euclid(2.0 * PI)
    };
    let ang_diff = |a: f32, b: f32| -> f32 {
        let mut d = (a - b).rem_euclid(2.0 * PI);
        if d > PI {
            d -= 2.0 * PI;
        }
        d
    };
    let u0_ang = cyl_ang(upper_ccw[0]);
    let best_shift = (0..na)
        .min_by(|&i, &j| {
            let da = ang_diff(cyl_ang(lower_ccw[i]), u0_ang).abs();
            let db = ang_diff(cyl_ang(lower_ccw[j]), u0_ang).abs();
            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
        })
        .unwrap_or(0);
    let mut low = lower_ccw.to_vec();
    low.rotate_left(best_shift);

    let build_unwrapped = |lp: &[u32], base_ref: f32| -> Vec<f32> {
        let m = lp.len();
        let a0 = ang_diff(cyl_ang(lp[0]), base_ref);
        let mut acc = Vec::with_capacity(m + 1);
        acc.push(a0);
        let mut cur = a0;
        let mut prev_raw = cyl_ang(lp[0]);
        for i in 1..=m {
            let raw = cyl_ang(lp[i % m]);
            let mut step = (raw - prev_raw).rem_euclid(2.0 * PI);
            if step > PI {
                // Clamp tiny backward numerical noise without wrapping a full loop
                step = 0.0;
            }
            cur += step;
            acc.push(cur);
            prev_raw = raw;
        }
        acc
    };
    let ang_low = build_unwrapped(&low, u0_ang);
    let ang_up = build_unwrapped(upper_ccw, u0_ang);

    let mut ia = 0usize;
    let mut jb = 0usize;
    while ia < na || jb < nb {
        let ac = low[ia % na];
        let bc = upper_ccw[jb % nb];
        let an = low[(ia + 1) % na];
        let bn = upper_ccw[(jb + 1) % nb];

        let take_low = if ia == na {
            false
        } else if jb == nb {
            true
        } else {
            ang_low[ia + 1] <= ang_up[jb + 1]
        };

        if take_low {
            // Inward tunnel normal (-radial) + cancels lower loop's CCW half-edge `(ac -> an)`
            tris_out.push([bc, an, ac]);
            ia += 1;
        } else {
            // Inward tunnel normal (-radial) + cancels upper loop's CW half-edge `(bn -> bc)`
            tris_out.push([bc, bn, ac]);
            jb += 1;
        }
    }
}

fn collapse_short_cyl_boundary_edges(
    mesh: &mut TriMeshData,
    origin: Vec3,
    u: Vec3,
    v: Vec3,
    w: Vec3,
    r_cyl: f32,
    min_len: f32,
) {
    let min_len2 = min_len * min_len;
    for _pass in 0..6 {
        let nv = mesh.positions.len();
        if mesh.indices.len() < 12 {
            break;
        }
        let mut edge_tris: HashMap<(u32, u32), Vec<usize>> =
            HashMap::with_capacity(mesh.indices.len() * 2);
        let mut adj: Vec<Vec<u32>> = vec![Vec::new(); nv];
        let mut v_tris: Vec<Vec<usize>> = vec![Vec::new(); nv];
        for (fi, &[a, b, c]) in mesh.indices.iter().enumerate() {
            if a == b || b == c || c == a {
                continue;
            }
            for &vx in &[a, b, c] {
                v_tris[vx as usize].push(fi);
            }
            for &(p, q) in &[(a, b), (b, c), (c, a)] {
                let k = if p < q { (p, q) } else { (q, p) };
                edge_tris.entry(k).or_default().push(fi);
                if !adj[p as usize].contains(&q) {
                    adj[p as usize].push(q);
                }
                if !adj[q as usize].contains(&p) {
                    adj[q as usize].push(p);
                }
            }
        }
        let mut candidates: Vec<(f32, u32, u32, usize)> = Vec::new();
        for (&(a, b), flist) in &edge_tris {
            if flist.len() != 1 {
                continue;
            }
            let pa = mesh.positions[a as usize];
            let pb = mesh.positions[b as usize];
            let d2 = pa.distance_squared(pb);
            if d2 >= min_len2 {
                continue;
            }
            let ra = Vec2::new((pa - origin).dot(u), (pa - origin).dot(v)).length();
            let rb = Vec2::new((pb - origin).dot(u), (pb - origin).dot(v)).length();
            if (ra - r_cyl).abs() <= 0.08 && (rb - r_cyl).abs() <= 0.08 {
                candidates.push((d2, a, b, flist[0]));
            }
        }
        if candidates.is_empty() {
            break;
        }
        candidates.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));

        let mut locked = vec![false; nv];
        let mut dead_tri = vec![false; mesh.indices.len()];
        let mut remap: Vec<u32> = (0..nv as u32).collect();
        let mut any_collapsed = false;

        for (_d2, a, b, tri_idx) in candidates {
            let ua = a as usize;
            let ub = b as usize;
            if dead_tri[tri_idx] || locked[ua] || locked[ub] {
                continue;
            }
            let tri = mesh.indices[tri_idx];
            let opp = tri.iter().copied().find(|&x| x != a && x != b);
            let Some(c) = opp else {
                continue;
            };
            // Topological link condition: common neighbors of `a` and `b` must strictly equal `{c}`
            let common: Vec<u32> = adj[ua]
                .iter()
                .copied()
                .filter(|nb| adj[ub].contains(nb))
                .collect();
            if common.len() != 1 || common[0] != c {
                continue;
            }
            // Compute midpoint projected onto `r_cyl`
            let mid_raw = 0.5 * (mesh.positions[ua] + mesh.positions[ub]);
            let rel = mid_raw - origin;
            let q = Vec2::new(rel.dot(u), rel.dot(v));
            let r = q.length();
            let mid = if r > 1e-5 {
                let d2 = q / r;
                origin + (u * d2.x + v * d2.y) * r_cyl + w * rel.dot(w)
            } else {
                mid_raw
            };
            // Verify collapsing `(a, b) -> (b at mid)` causes zero inverted adjacent triangles
            let mut flip_ok = true;
            for &fi in v_tris[ua].iter().chain(v_tris[ub].iter()) {
                if fi == tri_idx || dead_tri[fi] {
                    continue;
                }
                let t = mesh.indices[fi];
                let old_n = (mesh.positions[t[1] as usize] - mesh.positions[t[0] as usize])
                    .cross(mesh.positions[t[2] as usize] - mesh.positions[t[0] as usize]);
                let p_of = |vi: u32| -> Vec3 {
                    if vi == a || vi == b {
                        mid
                    } else {
                        mesh.positions[vi as usize]
                    }
                };
                let new_n = (p_of(t[1]) - p_of(t[0])).cross(p_of(t[2]) - p_of(t[0]));
                if new_n.length_squared() < 1e-12
                    || (old_n.length_squared() > 1e-12 && old_n.dot(new_n) <= 0.0)
                {
                    flip_ok = false;
                    break;
                }
            }
            if !flip_ok {
                continue;
            }
            mesh.positions[ub] = mid;
            if mesh.is_external.len() == nv {
                mesh.is_external[ub] = mesh.is_external[ua] && mesh.is_external[ub];
            }
            remap[ua] = b;
            dead_tri[tri_idx] = true;
            locked[ua] = true;
            locked[ub] = true;
            for &nb in adj[ua].iter().chain(adj[ub].iter()) {
                locked[nb as usize] = true;
            }
            any_collapsed = true;
        }
        if !any_collapsed {
            break;
        }
        let mut next_tris = Vec::with_capacity(mesh.indices.len());
        for (fi, &[ta, tb, tc]) in mesh.indices.iter().enumerate() {
            if dead_tri[fi] {
                continue;
            }
            let ra = remap[ta as usize];
            let rb = remap[tb as usize];
            let rc = remap[tc as usize];
            if ra != rb && rb != rc && rc != ra {
                next_tris.push([ra, rb, rc]);
            }
        }
        mesh.indices = next_tris;
        *mesh = mesh.compact_unreferenced_vertices();
    }
}

/// Perforates a smooth cylindrical screw-access channel (`Chimenea`) through an implant-supported
/// crown or bridge along `(base_origin, axis_dir)` with radius `radius_mm`, returning a closed
/// watertight 2-manifold STL with 0 open edges and 0 folds.
pub fn perforate_implant_screw_channel_watertight(
    mesh: &TriMeshData,
    base_origin: Vec3,
    axis_dir: Vec3,
    radius_mm: f32,
) -> TriMeshData {
    if mesh.is_empty() {
        return mesh.clone();
    }
    let mut clean = ensure_pontic_closed(mesh).weld_vertices_preserve_watertight(1e-5);
    clean.ensure_outward_winding_if_closed();
    clean.compute_normals();
    if clean.is_empty() {
        return clean;
    }

    let w = {
        let d = axis_dir.normalize_or_zero();
        if d.length_squared() > 1e-6 { d } else { Vec3::Z }
    };
    let r_cyl = radius_mm.clamp(0.45, 3.0);
    let (u, v, _) = build_orthonormal_basis(w);

    // Quick miss check if the cylinder completely misses the mesh
    let any_inside_cyl = clean.positions.iter().any(|&p| {
        let rel = p - base_origin;
        Vec2::new(rel.dot(u), rel.dot(v)).length() < r_cyl - 0.01
    });
    if !any_inside_cyl {
        let hit_ray = MeshCollider::from_mesh(&clean).map(|col| {
            let orig_far = base_origin - w * 25.0;
            [
                orig_far,
                orig_far + u * (r_cyl * 0.45),
                orig_far - u * (r_cyl * 0.45),
                orig_far + v * (r_cyl * 0.45),
                orig_far - v * (r_cyl * 0.45),
            ]
            .iter()
            .any(|&ro| col.cast_ray(ro, w, 60.0).is_some())
        });
        if !hit_ray.unwrap_or(false) {
            return clean;
        }
    }

    // 1. Primary Topological Cylinder Tunneling
    let mut work = subdivide_edges_near_cylinder(&clean, base_origin, u, v, r_cyl);
    let nv_w = work.positions.len();
    let has_ext_w = work.is_external.len() == nv_w;
    let mut q2_w = Vec::with_capacity(nv_w);
    let mut h_w = Vec::with_capacity(nv_w);
    let mut d_w = Vec::with_capacity(nv_w);

    for i in 0..nv_w {
        let rel = work.positions[i] - base_origin;
        let mut q = Vec2::new(rel.dot(u), rel.dot(v));
        let h = rel.dot(w);
        let mut r = q.length();
        let mut d = r - r_cyl;
        if d.abs() < 0.042 {
            let dir2 = if r > 1e-6 { q / r } else { Vec2::X };
            r = if d >= 0.0 {
                r_cyl + 0.045
            } else {
                (r_cyl - 0.045).max(0.05)
            };
            q = dir2 * r;
            work.positions[i] = base_origin + u * q.x + v * q.y + w * h;
            d = r - r_cyl;
        }
        q2_w.push(q);
        h_w.push(h);
        d_w.push(d);
    }

    let mut clip_pos: Vec<Vec3> = Vec::with_capacity(nv_w);
    let mut clip_ext: Vec<bool> = Vec::with_capacity(nv_w);
    let mut clip_tris: Vec<[u32; 3]> = Vec::with_capacity(work.indices.len());
    let mut orig_map: HashMap<u32, u32> = HashMap::with_capacity(nv_w);
    let mut edge_split: HashMap<(u32, u32), u32> = HashMap::new();

    let mut get_orig = |vi: u32, clip_pos: &mut Vec<Vec3>, clip_ext: &mut Vec<bool>| -> u32 {
        *orig_map.entry(vi).or_insert_with(|| {
            let id = clip_pos.len() as u32;
            clip_pos.push(work.positions[vi as usize]);
            clip_ext.push(if has_ext_w { work.is_external[vi as usize] } else { true });
            id
        })
    };

    let mut get_edge_cyl_split = |va: u32, vb: u32, clip_pos: &mut Vec<Vec3>, clip_ext: &mut Vec<bool>| -> u32 {
        let key = if va < vb { (va, vb) } else { (vb, va) };
        *edge_split.entry(key).or_insert_with(|| {
            let (i0, i1) = (key.0 as usize, key.1 as usize);
            let q0 = q2_w[i0];
            let q1 = q2_w[i1];
            let dq = q1 - q0;
            let a = dq.length_squared();
            let b = 2.0 * q0.dot(dq);
            let c = q0.length_squared() - r_cyl * r_cyl;
            let mut t = None;
            if a > 1e-10 {
                let disc = b * b - 4.0 * a * c;
                if disc >= 0.0 {
                    let s = disc.sqrt();
                    let t1 = (-b - s) / (2.0 * a);
                    let t2 = (-b + s) / (2.0 * a);
                    if (0.0..=1.0).contains(&t1) {
                        t = Some(t1);
                    } else if (0.0..=1.0).contains(&t2) {
                        t = Some(t2);
                    }
                }
            }
            let denom = d_w[i0] - d_w[i1];
            let t_val = t
                .unwrap_or_else(|| {
                    if denom.abs() > 1e-9 {
                        d_w[i0] / denom
                    } else {
                        0.5
                    }
                })
                .clamp(0.001, 0.999);
            let q_hit = q0 + dq * t_val;
            let q_dir = q_hit.normalize_or_zero();
            let h_hit = h_w[i0] + (h_w[i1] - h_w[i0]) * t_val;
            let pt3 = if q_dir.length_squared() > 0.5 {
                base_origin + (u * q_dir.x + v * q_dir.y) * r_cyl + w * h_hit
            } else {
                work.positions[i0].lerp(work.positions[i1], t_val)
            };
            let id = clip_pos.len() as u32;
            clip_pos.push(pt3);
            let ext = !has_ext_w || (work.is_external[i0] && work.is_external[i1]);
            clip_ext.push(ext);
            id
        })
    };

    for &[i0, i1, i2] in &work.indices {
        let vs = [i0, i1, i2];
        let out_mask = [d_w[i0 as usize] >= 0.0, d_w[i1 as usize] >= 0.0, d_w[i2 as usize] >= 0.0];
        let out_cnt = out_mask.iter().filter(|&&b| b).count();
        match out_cnt {
            3 => {
                let a = get_orig(i0, &mut clip_pos, &mut clip_ext);
                let b = get_orig(i1, &mut clip_pos, &mut clip_ext);
                let c = get_orig(i2, &mut clip_pos, &mut clip_ext);
                clip_tris.push([a, b, c]);
            }
            0 => {}
            1 => {
                let k0 = out_mask.iter().position(|&b| b).unwrap();
                let va = vs[k0];
                let vb = vs[(k0 + 1) % 3];
                let vc = vs[(k0 + 2) % 3];
                let a = get_orig(va, &mut clip_pos, &mut clip_ext);
                let sab = get_edge_cyl_split(va, vb, &mut clip_pos, &mut clip_ext);
                let sca = get_edge_cyl_split(vc, va, &mut clip_pos, &mut clip_ext);
                if a != sab && sab != sca && sca != a {
                    clip_tris.push([a, sab, sca]);
                }
            }
            2 => {
                let k_in = out_mask.iter().position(|&b| !b).unwrap();
                let vc = vs[k_in];
                let va = vs[(k_in + 1) % 3];
                let vb = vs[(k_in + 2) % 3];
                let a = get_orig(va, &mut clip_pos, &mut clip_ext);
                let b = get_orig(vb, &mut clip_pos, &mut clip_ext);
                let sbc = get_edge_cyl_split(vb, vc, &mut clip_pos, &mut clip_ext);
                let sca = get_edge_cyl_split(vc, va, &mut clip_pos, &mut clip_ext);
                if a != b && b != sbc && sbc != a {
                    clip_tris.push([a, b, sbc]);
                }
                if a != sbc && sbc != sca && sca != a {
                    clip_tris.push([a, sbc, sca]);
                }
            }
            _ => {}
        }
    }

    if !clip_tris.is_empty() {
        let mut clipped_raw = TriMeshData::new(clip_pos, clip_tris);
        clipped_raw.is_external = clip_ext;
        let mut shell = extract_largest_component(&clipped_raw).compact_unreferenced_vertices();
        collapse_short_cyl_boundary_edges(&mut shell, base_origin, u, v, w, r_cyl, 0.036);

        // Collect directed boundary half-edges of `shell`
        let mut edge_cnt: HashMap<(u32, u32), usize> = HashMap::with_capacity(shell.indices.len() * 2);
        let mut all_he: std::collections::HashSet<(u32, u32)> =
            std::collections::HashSet::with_capacity(shell.indices.len() * 3);
        for &[a, b, c] in &shell.indices {
            for (p, q) in [(a, b), (b, c), (c, a)] {
                all_he.insert((p, q));
                let k = if p < q { (p, q) } else { (q, p) };
                *edge_cnt.entry(k).or_insert(0) += 1;
            }
        }
        let mut open_he: std::collections::HashSet<(u32, u32)> = std::collections::HashSet::new();
        for &(p, q) in &all_he {
            let k = if p < q { (p, q) } else { (q, p) };
            if edge_cnt.get(&k).copied() == Some(1) {
                open_he.insert((p, q));
            }
        }

        let loops = extract_ordered_boundary_loops(&shell);
        if loops.len() == 2 && loops[0].len() >= 6 && loops[1].len() >= 6 {
            let mean_h = |lp: &[u32]| -> f32 {
                lp.iter()
                    .map(|&vi| (shell.positions[vi as usize] - base_origin).dot(w))
                    .sum::<f32>()
                    / lp.len() as f32
            };
            let h0 = mean_h(&loops[0]);
            let h1 = mean_h(&loops[1]);
            let (raw_bot, raw_top, h_bot, h_top) = if h0 <= h1 {
                (&loops[0], &loops[1], h0, h1)
            } else {
                (&loops[1], &loops[0], h1, h0)
            };

            if h_top - h_bot > 0.25 {
                const TUNNEL_SIDES: usize = 64;
                let top_pre = orient_loop_ccw_and_sample_heights(
                    &shell,
                    raw_top,
                    &open_he,
                    base_origin,
                    u,
                    v,
                    w,
                    TUNNEL_SIDES,
                );
                let bot_pre = orient_loop_ccw_and_sample_heights(
                    &shell,
                    raw_bot,
                    &open_he,
                    base_origin,
                    u,
                    v,
                    w,
                    TUNNEL_SIDES,
                );
                if let (Some((bot_lp_pre, _, bot_fwd)), Some((top_lp_pre, _, top_fwd))) =
                    (bot_pre, top_pre)
                {
                    if bot_fwd && !top_fwd {
                        // 1a. Fair axial heights along the cut rim strictly on `r == r_cyl`
                        let fair_rim_heights = |positions: &mut [Vec3], lp: &[u32], passes: usize, max_shift: f32| {
                            let m = lp.len();
                            if m < 4 {
                                return;
                            }
                            let h0_orig: Vec<f32> = lp
                                .iter()
                                .map(|&vi| (positions[vi as usize] - base_origin).dot(w))
                                .collect();
                            let dir2_arr: Vec<Vec2> = lp
                                .iter()
                                .map(|&vi| {
                                    let rel = positions[vi as usize] - base_origin;
                                    Vec2::new(rel.dot(u), rel.dot(v)).normalize_or_zero()
                                })
                                .collect();
                            let mut h_cur = h0_orig.clone();
                            for _ in 0..passes {
                                let prev = h_cur.clone();
                                for i in 0..m {
                                    let ip = (i + m - 1) % m;
                                    let inx = (i + 1) % m;
                                    let dp = (dir2_arr[ip] - dir2_arr[i]).length().max(0.015);
                                    let dn = (dir2_arr[inx] - dir2_arr[i]).length().max(0.015);
                                    let wp = 1.0 / dp;
                                    let wn = 1.0 / dn;
                                    let h_nbr = (prev[ip] * wp + prev[inx] * wn) / (wp + wn);
                                    let target = prev[i] * 0.48 + h_nbr * 0.52;
                                    h_cur[i] = target.clamp(h0_orig[i] - max_shift, h0_orig[i] + max_shift);
                                }
                            }
                            for (i, &vi) in lp.iter().enumerate() {
                                let d2 = dir2_arr[i];
                                if d2.length_squared() > 0.5 {
                                    positions[vi as usize] =
                                        base_origin + (u * d2.x + v * d2.y) * r_cyl + w * h_cur[i];
                                }
                            }
                        };
                        fair_rim_heights(&mut shell.positions, &top_lp_pre, 5, 0.095);
                        fair_rim_heights(&mut shell.positions, &bot_lp_pre, 3, 0.055);

                        // 1b. Gently smooth the 1–2 exterior collar rings surrounding the upper cut rim
                        //     while locking `!is_external` intaglio and keeping `r >= r_cyl + 0.042`.
                        let nv_sh = shell.positions.len();
                        let sh_adj = shell.build_adjacency();
                        let mut is_rim = vec![false; nv_sh];
                        for &vi in top_lp_pre.iter().chain(bot_lp_pre.iter()) {
                            is_rim[vi as usize] = true;
                        }
                        let mut ring_tier = vec![0u8; nv_sh];
                        for &vi in &top_lp_pre {
                            for &nb in &sh_adj[vi as usize] {
                                let ext_ok = shell.is_external.len() != nv_sh || shell.is_external[nb];
                                if ext_ok && !is_rim[nb] {
                                    ring_tier[nb] = 1;
                                }
                            }
                        }
                        for vi in 0..nv_sh {
                            if ring_tier[vi] == 1 {
                                for &nb in &sh_adj[vi] {
                                    let ext_ok = shell.is_external.len() != nv_sh || shell.is_external[nb];
                                    if ext_ok && !is_rim[nb] && ring_tier[nb] == 0 {
                                        ring_tier[nb] = 2;
                                    }
                                }
                            }
                        }
                        for _ in 0..4 {
                            let prev_p = shell.positions.clone();
                            for vi in 0..nv_sh {
                                let wt = match ring_tier[vi] {
                                    1 => 0.36,
                                    2 => 0.18,
                                    _ => 0.0,
                                };
                                if wt <= 0.0 || sh_adj[vi].is_empty() {
                                    continue;
                                }
                                let avg: Vec3 = sh_adj[vi]
                                    .iter()
                                    .map(|&nb| prev_p[nb])
                                    .sum::<Vec3>()
                                    / sh_adj[vi].len() as f32;
                                let mut p = prev_p[vi].lerp(avg, wt);
                                let rel = p - base_origin;
                                let q = Vec2::new(rel.dot(u), rel.dot(v));
                                let r = q.length();
                                if r < r_cyl + 0.042 {
                                    let d2 = if r > 1e-5 { q / r } else { Vec2::X };
                                    p = base_origin
                                        + (u * d2.x + v * d2.y) * (r_cyl + 0.042)
                                        + w * rel.dot(w);
                                }
                                shell.positions[vi] = p;
                            }
                        }
                    }
                }

                if let (Some((bot_lp, h_bot_prof, bot_fwd)), Some((top_lp, h_top_prof, top_fwd))) = (
                    orient_loop_ccw_and_sample_heights(
                        &shell,
                        raw_bot,
                        &open_he,
                        base_origin,
                        u,
                        v,
                        w,
                        TUNNEL_SIDES,
                    ),
                    orient_loop_ccw_and_sample_heights(
                        &shell,
                        raw_top,
                        &open_he,
                        base_origin,
                        u,
                        v,
                        w,
                        TUNNEL_SIDES,
                    ),
                ) {
                    // For a closed crown, bottom loop runs CCW around +w (`bot_fwd == true`)
                    // and top loop runs CW around +w (`top_fwd == false`).
                    if bot_fwd && !top_fwd {
                        let mut out_pos = shell.positions.clone();
                        let mut out_ext = if shell.is_external.len() == out_pos.len() {
                            shell.is_external.clone()
                        } else {
                            vec![true; out_pos.len()]
                        };
                        let mut out_tris = shell.indices.clone();

                        let n_mid = (((h_top - h_bot) / 0.30).round() as usize).clamp(2, 24);
                        let n_total_inner = n_mid + 2;
                        let mut mid_rings: Vec<Vec<u32>> = Vec::with_capacity(n_total_inner);
                        for ir in 0..n_total_inner {
                            let mut ring = Vec::with_capacity(TUNNEL_SIDES);
                            for k in 0..TUNNEL_SIDES {
                                let th = 2.0 * PI * (k as f32) / (TUNNEL_SIDES as f32);
                                let hb = h_bot_prof[k];
                                let ht = h_top_prof[k].max(hb + 0.18);
                                let lh = ht - hb;
                                let guard = 0.055_f32.min(lh * 0.18).max(0.024_f32.min(lh * 0.25));
                                let hk = if ir == 0 {
                                    hb + guard
                                } else if ir + 1 == n_total_inner {
                                    ht - guard
                                } else {
                                    let s_inner = (ir as f32) / ((n_mid + 1) as f32);
                                    (hb + guard) + ((ht - guard) - (hb + guard)) * s_inner
                                };
                                let pt = base_origin
                                    + (u * th.cos() + v * th.sin()) * r_cyl
                                    + w * hk;
                                let id = out_pos.len() as u32;
                                out_pos.push(pt);
                                out_ext.push(false);
                                ring.push(id);
                            }
                            mid_rings.push(ring);
                        }

                        let mut all_rings: Vec<&[u32]> = Vec::with_capacity(mid_rings.len() + 2);
                        all_rings.push(&bot_lp);
                        for r in &mid_rings {
                            all_rings.push(r.as_slice());
                        }
                        all_rings.push(&top_lp);
                        for pair in all_rings.windows(2) {
                            stitch_chimney_tunnel_band(
                                &out_pos,
                                pair[0],
                                pair[1],
                                base_origin,
                                u,
                                v,
                                &mut out_tris,
                            );
                        }

                        let mut cand_raw = TriMeshData::new(out_pos, out_tris);
                        cand_raw.is_external = out_ext;
                        let mut candidate = cand_raw.weld_vertices_preserve_watertight(1e-5);
                        candidate.ensure_outward_winding_if_closed();
                        candidate.compute_normals();
                        let au = candidate.inspect_cam();
                        if au.watertight
                            && au.non_manifold_edges == 0
                            && au.flipped_winding_edges == 0
                            && au.folded_edges == 0
                            && candidate.signed_volume() > 0.05
                        {
                            return candidate;
                        }
                        if au.watertight
                            && au.non_manifold_edges == 0
                            && au.flipped_winding_edges == 0
                            && candidate.signed_volume() > 0.05
                        {
                            let nv_c = candidate.positions.len();
                            if candidate.is_external.len() != nv_c {
                                candidate.is_external = vec![true; nv_c];
                            }
                            repair_folds_and_razor_seams(&mut candidate, true);
                            candidate.ensure_outward_winding_if_closed();
                            candidate.compute_normals();
                            let au2 = candidate.inspect_cam();
                            if au2.watertight
                                && au2.non_manifold_edges == 0
                                && au2.flipped_winding_edges == 0
                                && au2.folded_edges == 0
                            {
                                return candidate;
                            }
                        }
                    }
                }
            }
        }
    }

    // 2. Narrow-Band Marching-Tetrahedra Subtraction Fallback (`crown \ cylinder`)
    let Some(crown_col) = MeshCollider::from_mesh(&clean) else {
        return clean;
    };
    let (mn, mx) = clean.bounds();
    let span = mx - mn;
    let max_span = span.x.max(span.y).max(span.z).max(6.0);
    let mut step = (max_span / 76.0).clamp(0.14, 0.22);
    let pad = Vec3::splat(step * 2.5);
    let p0 = mn - pad;
    let p1 = mx + pad;
    let box_span = p1 - p0;
    let raw_vox = (box_span.x / step) * (box_span.y / step) * (box_span.z / step);
    if raw_vox > 1_100_000.0 {
        step = ((box_span.x * box_span.y * box_span.z) / 1_000_000.0)
            .cbrt()
            .max(step);
    }

    let nx = (((p1.x - p0.x) / step).ceil() as usize + 1).clamp(12, 160);
    let ny = (((p1.y - p0.y) / step).ceil() as usize + 1).clamp(12, 160);
    let nz = (((p1.z - p0.z) / step).ceil() as usize + 1).clamp(12, 160);
    let dx = (p1.x - p0.x) / (nx - 1) as f32;
    let dy = (p1.y - p0.y) / (ny - 1) as f32;
    let dz = (p1.z - p0.z) / (nz - 1) as f32;
    let gidx = |ix: usize, iy: usize, iz: usize| -> usize { (ix * ny + iy) * nz + iz };
    let gpos = |ix: usize, iy: usize, iz: usize| -> Vec3 {
        Vec3::new(p0.x + ix as f32 * dx, p0.y + iy as f32 * dy, p0.z + iz as f32 * dz)
    };

    let eval_sub_sdf = |p: Vec3| -> f32 {
        let rel = p - base_origin;
        let cyl_sdf = Vec2::new(rel.dot(u), rel.dot(v)).length() - r_cyl;
        if cyl_sdf < -step * 3.0 {
            return cyl_sdf;
        }
        let db = aabb_dist(p, mn, mx);
        let crown_sdf = if db > step * 3.0 {
            -db
        } else {
            let (proj, d, tri_n) = crown_col.closest_point_dist_and_tri_normal(p);
            let inside = if db == 0.0 {
                let delta = p - proj;
                if d > 1e-4 && delta.dot(tri_n).abs() > 0.85 * d {
                    delta.dot(tri_n) < 0.0
                } else {
                    crown_col.contains_point_closed(p)
                }
            } else {
                false
            };
            if inside { d } else { -d }
        };
        crown_sdf.min(cyl_sdf)
    };

    let stride = 4usize;
    let mut cx_coords: Vec<usize> = (0..nx).step_by(stride).collect();
    if *cx_coords.last().unwrap_or(&0) != nx - 1 { cx_coords.push(nx - 1); }
    let mut cy_coords: Vec<usize> = (0..ny).step_by(stride).collect();
    if *cy_coords.last().unwrap_or(&0) != ny - 1 { cy_coords.push(ny - 1); }
    let mut cz_coords: Vec<usize> = (0..nz).step_by(stride).collect();
    if *cz_coords.last().unwrap_or(&0) != nz - 1 { cz_coords.push(nz - 1); }

    let (ncx, ncy, ncz) = (cx_coords.len(), cy_coords.len(), cz_coords.len());
    let cidx = |x: usize, y: usize, z: usize| -> usize { (x * ncy + y) * ncz + z };
    let mut cphi = vec![-2.0_f32; ncx * ncy * ncz];
    for (ixc, &ix) in cx_coords.iter().enumerate() {
        for (iyc, &iy) in cy_coords.iter().enumerate() {
            for (izc, &iz) in cz_coords.iter().enumerate() {
                if ix == 0 || ix == nx - 1 || iy == 0 || iy == ny - 1 || iz == 0 || iz == nz - 1 {
                    cphi[cidx(ixc, iyc, izc)] = -2.0;
                } else {
                    cphi[cidx(ixc, iyc, izc)] = eval_sub_sdf(gpos(ix, iy, iz));
                }
            }
        }
    }

    let band = (stride as f32) * step * 1.45;
    let total_fine = nx * ny * nz;
    let mut phi = vec![-2.0_f32; total_fine];
    let mut need_eval = vec![false; total_fine];
    for ixc in 0..(ncx - 1) {
        for iyc in 0..(ncy - 1) {
            for izc in 0..(ncz - 1) {
                let corners = [
                    cphi[cidx(ixc, iyc, izc)],
                    cphi[cidx(ixc + 1, iyc, izc)],
                    cphi[cidx(ixc, iyc + 1, izc)],
                    cphi[cidx(ixc + 1, iyc + 1, izc)],
                    cphi[cidx(ixc, iyc, izc + 1)],
                    cphi[cidx(ixc + 1, iyc, izc + 1)],
                    cphi[cidx(ixc, iyc + 1, izc + 1)],
                    cphi[cidx(ixc + 1, iyc + 1, izc + 1)],
                ];
                let any_pos = corners.iter().any(|&v| v > 0.0);
                let any_neg = corners.iter().any(|&v| v < 0.0);
                let near_zero = corners.iter().any(|&v| v.abs() <= band);
                if (any_pos && any_neg) || near_zero {
                    for ix in cx_coords[ixc]..=cx_coords[ixc + 1] {
                        if ix == 0 || ix == nx - 1 { continue; }
                        for iy in cy_coords[iyc]..=cy_coords[iyc + 1] {
                            if iy == 0 || iy == ny - 1 { continue; }
                            for iz in cz_coords[izc]..=cz_coords[izc + 1] {
                                if iz == 0 || iz == nz - 1 { continue; }
                                need_eval[gidx(ix, iy, iz)] = true;
                            }
                        }
                    }
                } else if !any_neg {
                    for ix in cx_coords[ixc]..=cx_coords[ixc + 1] {
                        if ix == 0 || ix == nx - 1 { continue; }
                        for iy in cy_coords[iyc]..=cy_coords[iyc + 1] {
                            if iy == 0 || iy == ny - 1 { continue; }
                            for iz in cz_coords[izc]..=cz_coords[izc + 1] {
                                if iz == 0 || iz == nz - 1 { continue; }
                                phi[gidx(ix, iy, iz)] = 2.0;
                            }
                        }
                    }
                }
            }
        }
    }

    let need_ref = &need_eval;
    let eval_ref = &eval_sub_sdf;
    let n_workers = crate::render::gl_renderer::effective_accel_threads().clamp(1, 16);
    let ix_slices: Vec<usize> = (1..(nx - 1)).collect();
    let chunk_len = ix_slices.len().div_ceil(n_workers).max(1);
    let evaluated_chunks: Vec<Vec<(usize, f32)>> = std::thread::scope(|s| {
        let mut handles = Vec::new();
        for chunk in ix_slices.chunks(chunk_len) {
            handles.push(s.spawn(move || {
                let mut local = Vec::new();
                for &ix in chunk {
                    let px = p0.x + ix as f32 * dx;
                    for iy in 1..(ny - 1) {
                        let py = p0.y + iy as f32 * dy;
                        let base = (ix * ny + iy) * nz;
                        for iz in 1..(nz - 1) {
                            let id = base + iz;
                            if need_ref[id] {
                                let p = Vec3::new(px, py, p0.z + iz as f32 * dz);
                                local.push((id, eval_ref(p)));
                            }
                        }
                    }
                }
                local
            }));
        }
        handles.into_iter().map(|h| h.join().unwrap_or_default()).collect()
    });
    for local in evaluated_chunks {
        for (id, val) in local {
            phi[id] = val;
        }
    }

    let tets: [[usize; 4]; 6] = [
        [0, 1, 3, 7],
        [0, 3, 2, 7],
        [0, 2, 6, 7],
        [0, 6, 4, 7],
        [0, 4, 5, 7],
        [0, 5, 1, 7],
    ];
    let mut out_pos = Vec::new();
    let mut out_tris = Vec::new();
    let mut ecache: HashMap<(u64, u64), u32> = HashMap::new();
    let interp = |ga: usize,
                  pa: Vec3,
                  va: f32,
                  gb: usize,
                  pb: Vec3,
                  vb: f32,
                  pos: &mut Vec<Vec3>,
                  cache: &mut HashMap<(u64, u64), u32>|
     -> u32 {
        let key = if ga < gb { (ga as u64, gb as u64) } else { (gb as u64, ga as u64) };
        *cache.entry(key).or_insert_with(|| {
            let denom = va - vb;
            let t = if denom.abs() > 1e-9 { (va / denom).clamp(0.02, 0.98) } else { 0.5 };
            let id = pos.len() as u32;
            pos.push(pa.lerp(pb, t));
            id
        })
    };
    let emit_tri = |a: u32, b: u32, c: u32, in_hint: Vec3, pos: &[Vec3], tris: &mut Vec<[u32; 3]>| {
        if a == b || b == c || c == a {
            return;
        }
        let n = (pos[b as usize] - pos[a as usize]).cross(pos[c as usize] - pos[a as usize]);
        let ctr = (pos[a as usize] + pos[b as usize] + pos[c as usize]) / 3.0;
        if n.dot(ctr - in_hint) >= 0.0 {
            tris.push([a, b, c]);
        } else {
            tris.push([a, c, b]);
        }
    };

    for ix in 0..(nx - 1) {
        for iy in 0..(ny - 1) {
            for iz in 0..(nz - 1) {
                let cids = [
                    gidx(ix, iy, iz),
                    gidx(ix + 1, iy, iz),
                    gidx(ix, iy + 1, iz),
                    gidx(ix + 1, iy + 1, iz),
                    gidx(ix, iy, iz + 1),
                    gidx(ix + 1, iy, iz + 1),
                    gidx(ix, iy + 1, iz + 1),
                    gidx(ix + 1, iy + 1, iz + 1),
                ];
                let mut any_pos = false;
                let mut any_neg = false;
                for &g in &cids {
                    if phi[g] > 0.0 { any_pos = true; } else { any_neg = true; }
                }
                if !any_pos || !any_neg {
                    continue;
                }
                let cpos = [
                    gpos(ix, iy, iz),
                    gpos(ix + 1, iy, iz),
                    gpos(ix, iy + 1, iz),
                    gpos(ix + 1, iy + 1, iz),
                    gpos(ix, iy, iz + 1),
                    gpos(ix + 1, iy, iz + 1),
                    gpos(ix, iy + 1, iz + 1),
                    gpos(ix + 1, iy + 1, iz + 1),
                ];
                for &tet in &tets {
                    let mut inv = Vec::with_capacity(4);
                    let mut outv = Vec::with_capacity(4);
                    for &k in &tet {
                        if phi[cids[k]] > 0.0 { inv.push(k); } else { outv.push(k); }
                    }
                    let hint: Vec3 = inv.iter().map(|&k| cpos[k]).sum::<Vec3>() / inv.len().max(1) as f32;
                    match inv.len() {
                        0 | 4 => {}
                        1 => {
                            let a = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let b = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[1]], cpos[outv[1]], phi[cids[outv[1]]], &mut out_pos, &mut ecache);
                            let c = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[2]], cpos[outv[2]], phi[cids[outv[2]]], &mut out_pos, &mut ecache);
                            emit_tri(a, b, c, hint, &out_pos, &mut out_tris);
                        }
                        3 => {
                            let a = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let b = interp(cids[inv[1]], cpos[inv[1]], phi[cids[inv[1]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let c = interp(cids[inv[2]], cpos[inv[2]], phi[cids[inv[2]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            emit_tri(a, b, c, hint, &out_pos, &mut out_tris);
                        }
                        2 => {
                            let v00 = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let v01 = interp(cids[inv[0]], cpos[inv[0]], phi[cids[inv[0]]], cids[outv[1]], cpos[outv[1]], phi[cids[outv[1]]], &mut out_pos, &mut ecache);
                            let v10 = interp(cids[inv[1]], cpos[inv[1]], phi[cids[inv[1]]], cids[outv[0]], cpos[outv[0]], phi[cids[outv[0]]], &mut out_pos, &mut ecache);
                            let v11 = interp(cids[inv[1]], cpos[inv[1]], phi[cids[inv[1]]], cids[outv[1]], cpos[outv[1]], phi[cids[outv[1]]], &mut out_pos, &mut ecache);
                            emit_tri(v00, v01, v11, hint, &out_pos, &mut out_tris);
                            emit_tri(v00, v11, v10, hint, &out_pos, &mut out_tris);
                        }
                        _ => {}
                    }
                }
            }
        }
    }

    let mut fb = TriMeshData::new(out_pos, out_tris).weld_vertices_preserve_watertight(1e-5);
    fb = extract_largest_component(&fb).compact_unreferenced_vertices();
    fb.ensure_outward_winding_if_closed();
    fb.compute_normals();
    let nv_fb = fb.positions.len();
    for p in &mut fb.positions {
        let rel = *p - base_origin;
        let q = Vec2::new(rel.dot(u), rel.dot(v));
        let r = q.length();
        let h = rel.dot(w);
        if r > r_cyl + 0.22 {
            let (pc, dc) = crown_col.closest_point_and_dist(*p);
            if dc <= step * 0.75 {
                *p = p.lerp(pc, 0.72);
            }
        } else if (r - r_cyl).abs() < 0.16 && r > 1e-5 {
            let dir2 = q / r;
            let on_cyl = base_origin + (u * dir2.x + v * dir2.y) * r_cyl + w * h;
            *p = p.lerp(on_cyl, 0.70);
        }
    }
    let fb_adj = fb.build_adjacency();
    for _pass in 0..3 {
        let prev_fb = fb.positions.clone();
        for vi in 0..nv_fb {
            let p = prev_fb[vi];
            let rel = p - base_origin;
            let q = Vec2::new(rel.dot(u), rel.dot(v));
            let r = q.length();
            if (r - r_cyl).abs() <= 0.18 && !fb_adj[vi].is_empty() {
                let avg: Vec3 = fb_adj[vi].iter().map(|&nb| prev_fb[nb]).sum::<Vec3>()
                    / fb_adj[vi].len() as f32;
                let mut sm = p.lerp(avg, 0.35);
                let rel_s = sm - base_origin;
                let q_s = Vec2::new(rel_s.dot(u), rel_s.dot(v));
                let r_s = q_s.length();
                if (r - r_cyl).abs() <= 0.06 && r_s > 1e-5 {
                    let dir2 = q_s / r_s;
                    sm = base_origin + (u * dir2.x + v * dir2.y) * r_cyl + w * rel_s.dot(w);
                }
                fb.positions[vi] = sm;
            }
        }
    }
    fb.is_external = vec![true; nv_fb];
    repair_folds_and_razor_seams(&mut fb, true);
    fb.ensure_outward_winding_if_closed();
    fb.compute_normals();
    fb
}
