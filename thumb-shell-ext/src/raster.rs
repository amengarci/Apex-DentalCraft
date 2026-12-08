use crate::mesh_loader::ThumbMesh;
use glam::{Mat3, Vec3};

/// Renderiza una miniatura 3D de alta calidad con fondo **100% transparente** (`alpha = 0`),
/// antialiasing 2x2 SSAA y color RGB real (para `.PLY` / `.OBJ`) en formato **BGRA premultiplicado**
/// (fila superior primero, listo para `HBITMAP` `WTSAT_ARGB` en el Explorador de Windows).
pub fn render_thumbnail_bgra_premul(mesh: &ThumbMesh, size: u32) -> Vec<u8> {
    let sz = size.clamp(16, 512) as usize;
    if mesh.is_empty() {
        return vec![0u8; sz * sz * 4];
    }

    let ss_w = sz * 2;
    let ss_h = sz * 2;
    let mut zbuf = vec![f32::NEG_INFINITY; ss_w * ss_h];
    let mut rgba_ss = vec![[0.0_f32; 4]; ss_w * ss_h];

    // 1. Calcular caja delimitadora y elegir la mejor vista 3/4 según la anatomía del modelo
    let mut mn = Vec3::splat(f32::INFINITY);
    let mut mx = Vec3::splat(f32::NEG_INFINITY);
    for &p in &mesh.positions {
        mn = mn.min(p);
        mx = mx.max(p);
    }
    let center = 0.5 * (mn + mx);
    let ext = (mx - mn).max(Vec3::splat(0.1));

    // Si la extensión vertical en Y es claramente menor que X y Z (modelos exportados con Y-up), orientar arriba=+Y
    let hint_up = if ext.y < ext.z * 0.72 && ext.y < ext.x * 0.72 {
        Vec3::Y
    } else {
        Vec3::Z
    };
    let forward_ref = if hint_up == Vec3::Y { Vec3::Z } else { -Vec3::Y };
    let side_ref = forward_ref.cross(hint_up).normalize_or_zero();

    // Ángulo de vista 3/4 clínico limpio (ligeramente elevado + rotación frontal suave)
    let view_dir = (forward_ref * 0.76 + hint_up * 0.54 + side_ref * 0.36).normalize_or_zero();
    let mut cam_r = hint_up.cross(view_dir).normalize_or_zero();
    if cam_r.length_squared() < 1e-4 {
        cam_r = Vec3::X;
    }
    let cam_u = view_dir.cross(cam_r).normalize_or_zero();
    let basis = Mat3::from_cols(cam_r, cam_u, view_dir).transpose();

    // Proyectar todos los vértices al espacio ortográfico de cámara `(cx, cy, depth)`
    let n_v = mesh.positions.len();
    let mut cam_pts = Vec::with_capacity(n_v);
    let mut min_x = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut min_y = f32::INFINITY;
    let mut max_y = f32::NEG_INFINITY;
    for &p in &mesh.positions {
        let cp = basis * (p - center);
        min_x = min_x.min(cp.x);
        max_x = max_x.max(cp.x);
        min_y = min_y.min(cp.y);
        max_y = max_y.max(cp.y);
        cam_pts.push(cp);
    }

    let span_x = (max_x - min_x).max(0.01);
    let span_y = (max_y - min_y).max(0.01);
    let mid_x = 0.5 * (min_x + max_x);
    let mid_y = 0.5 * (min_y + max_y);
    // Margen transparente elegante (7% por lado = modelo grande y legible dentro de Windows Explorer)
    let avail = (ss_w.min(ss_h) as f32) * 0.86;
    let scale = avail / span_x.max(span_y);
    let cx_scr = ss_w as f32 * 0.5;
    let cy_scr = ss_h as f32 * 0.5;

    // 3 luces de estudio dental (en espacio de cámara: Z > 0 apunta hacia la cámara)
    let key_l = Vec3::new(0.42, 0.58, 0.70).normalize();
    let fill_l = Vec3::new(-0.55, 0.25, 0.79).normalize();
    let rim_l = Vec3::new(0.10, -0.58, 0.81).normalize();
    let view_v = Vec3::Z;
    let half_v = (key_l + view_v).normalize();
    let spec_strength = if mesh.has_color { 0.14_f32 } else { 0.24_f32 };

    // Rasterización por triángulos con z-buffer y sombreado suave interpolado
    let n_tri = mesh.indices.len();
    let tri_step = if n_tri > 220_000 { 2 } else { 1 };
    let wf = (ss_w - 1) as i32;
    let hf = (ss_h - 1) as i32;

    for &[i0, i1, i2] in mesh.indices.iter().step_by(tri_step) {
        let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
        if a >= n_v || b >= n_v || c >= n_v {
            continue;
        }
        let pa = cam_pts[a];
        let pb = cam_pts[b];
        let pc = cam_pts[c];

        let sx0 = cx_scr + (pa.x - mid_x) * scale;
        let sy0 = cy_scr - (pa.y - mid_y) * scale;
        let sx1 = cx_scr + (pb.x - mid_x) * scale;
        let sy1 = cy_scr - (pb.y - mid_y) * scale;
        let sx2 = cx_scr + (pc.x - mid_x) * scale;
        let sy2 = cy_scr - (pc.y - mid_y) * scale;

        let area = (sx1 - sx0) * (sy2 - sy0) - (sx2 - sx0) * (sy1 - sy0);
        if area.abs() < 1e-4 {
            continue;
        }
        let inv_area = 1.0 / area;

        let ix_min = sx0.min(sx1).min(sx2).floor().max(0.0) as i32;
        let ix_max = sx0.max(sx1).max(sx2).ceil().min(wf as f32) as i32;
        let iy_min = sy0.min(sy1).min(sy2).floor().max(0.0) as i32;
        let iy_max = sy0.max(sy1).max(sy2).ceil().min(hf as f32) as i32;
        if ix_min > ix_max || iy_min > iy_max {
            continue;
        }

        let na = basis * mesh.normals.get(a).copied().unwrap_or(view_dir);
        let nb = basis * mesh.normals.get(b).copied().unwrap_or(view_dir);
        let nc = basis * mesh.normals.get(c).copied().unwrap_or(view_dir);

        let ca = mesh.colors.get(a).copied().unwrap_or([0.93, 0.90, 0.84]);
        let cb = mesh.colors.get(b).copied().unwrap_or([0.93, 0.90, 0.84]);
        let cc = mesh.colors.get(c).copied().unwrap_or([0.93, 0.90, 0.84]);

        for py in iy_min..=iy_max {
            let yf = py as f32 + 0.5;
            let row_off = (py as usize) * ss_w;
            for px in ix_min..=ix_max {
                let xf = px as f32 + 0.5;
                let w0 = ((sx1 - xf) * (sy2 - yf) - (sx2 - xf) * (sy1 - yf)) * inv_area;
                let w1 = ((sx2 - xf) * (sy0 - yf) - (sx0 - xf) * (sy2 - yf)) * inv_area;
                let w2 = 1.0 - w0 - w1;
                if w0 < -1e-4 || w1 < -1e-4 || w2 < -1e-4 {
                    continue;
                }
                let depth = pa.z * w0 + pb.z * w1 + pc.z * w2;
                let idx = row_off + (px as usize);
                if depth <= zbuf[idx] {
                    continue;
                }
                zbuf[idx] = depth;

                let mut n = (na * w0 + nb * w1 + nc * w2).normalize_or_zero();
                if n.z < 0.0 {
                    n = -n;
                }
                let base_rgb = [
                    (ca[0] * w0 + cb[0] * w1 + cc[0] * w2).clamp(0.0, 1.0),
                    (ca[1] * w0 + cb[1] * w1 + cc[1] * w2).clamp(0.0, 1.0),
                    (ca[2] * w0 + cb[2] * w1 + cc[2] * w2).clamp(0.0, 1.0),
                ];

                let ndl1 = n.dot(key_l).max(0.0);
                let ndl2 = n.dot(fill_l).max(0.0);
                let ndl3 = n.dot(rim_l).max(0.0);
                let spec = n.dot(half_v).max(0.0).powf(28.0) * spec_strength;

                let lit = 0.25 + 0.58 * ndl1 + 0.22 * ndl2 + 0.08 * ndl3;
                let r = (base_rgb[0] * lit + spec).clamp(0.0, 1.0);
                let g = (base_rgb[1] * lit + spec).clamp(0.0, 1.0);
                let b = (base_rgb[2] * lit + spec * 1.04).clamp(0.0, 1.0);
                rgba_ss[idx] = [r, g, b, 1.0];
            }
        }
    }

    // Downsample 2x2 SSAA a BGRA premultiplicado (WTSAT_ARGB = 2 en Windows HBITMAP)
    let mut out = vec![0u8; sz * sz * 4];
    for y in 0..sz {
        let sy = y * 2;
        for x in 0..sz {
            let sx = x * 2;
            let p00 = rgba_ss[sy * ss_w + sx];
            let p10 = rgba_ss[sy * ss_w + sx + 1];
            let p01 = rgba_ss[(sy + 1) * ss_w + sx];
            let p11 = rgba_ss[(sy + 1) * ss_w + sx + 1];

            let a_sum = p00[3] + p10[3] + p01[3] + p11[3];
            if a_sum <= 1e-4 {
                continue; // fondo 100% transparente [0, 0, 0, 0]
            }
            let a_avg = (a_sum * 0.25).clamp(0.0, 1.0);
            let r_pm = ((p00[0] + p10[0] + p01[0] + p11[0]) * 0.25).clamp(0.0, a_avg);
            let g_pm = ((p00[1] + p10[1] + p01[1] + p11[1]) * 0.25).clamp(0.0, a_avg);
            let b_pm = ((p00[2] + p10[2] + p01[2] + p11[2]) * 0.25).clamp(0.0, a_avg);

            let dst = (y * sz + x) * 4;
            out[dst] = (b_pm * 255.0).round().clamp(0.0, 255.0) as u8;
            out[dst + 1] = (g_pm * 255.0).round().clamp(0.0, 255.0) as u8;
            out[dst + 2] = (r_pm * 255.0).round().clamp(0.0, 255.0) as u8;
            out[dst + 3] = (a_avg * 255.0).round().clamp(0.0, 255.0) as u8;
        }
    }

    out
}
