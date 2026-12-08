use glam::Vec3;
use std::collections::HashMap;
use std::fs;
use std::io::{BufRead, BufReader, Cursor, Read};
use std::path::Path;

const MAX_INPUT_BYTES: usize = 256 * 1024 * 1024;
const DEFAULT_STONE_RGB: [f32; 3] = [0.93, 0.90, 0.84];

#[derive(Clone, Debug, Default)]
pub struct ThumbMesh {
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub colors: Vec<[f32; 3]>,
    pub indices: Vec<[u32; 3]>,
    pub has_color: bool,
}

impl ThumbMesh {
    pub fn is_empty(&self) -> bool {
        self.positions.is_empty() || self.indices.is_empty()
    }

    pub fn load_from_path(path: &Path) -> Result<Self, String> {
        let meta = fs::metadata(path).map_err(|e| e.to_string())?;
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        if ext == "stl" && meta.len() > 16 * 1024 * 1024 {
            if let Ok(m) = Self::load_binary_stl_streaming(path, meta.len()) {
                return Ok(m);
            }
            if let Ok(m) = Self::load_ascii_stl_streaming(path, meta.len()) {
                return Ok(m);
            }
        }
        if meta.len() as usize > MAX_INPUT_BYTES {
            return Err("Archivo 3D demasiado grande para miniatura (>256 MB).".to_string());
        }
        let bytes = fs::read(path).map_err(|e| e.to_string())?;
        if ext == "obj" {
            return Self::load_obj_bytes(&bytes, path.parent());
        }
        Self::load_from_bytes(&bytes, path.file_name().and_then(|s| s.to_str()), path.parent())
    }

    fn load_binary_stl_streaming(path: &Path, file_len: u64) -> Result<Self, String> {
        let mut f = fs::File::open(path).map_err(|e| e.to_string())?;
        let mut hdr = [0u8; 84];
        f.read_exact(&mut hdr).map_err(|e| e.to_string())?;
        let tri_count = u32::from_le_bytes([hdr[80], hdr[81], hdr[82], hdr[83]]) as usize;
        if tri_count == 0 || 84u64 + (tri_count as u64) * 50u64 != file_len {
            return Err("No es un STL binario estándar.".to_string());
        }

        let face_step = (tri_count / 120_000).max(1);
        let est_kept = (tri_count + face_step - 1) / face_step;
        let mut positions = Vec::with_capacity(est_kept * 3);
        let mut normals = Vec::with_capacity(est_kept * 3);
        let mut indices = Vec::with_capacity(est_kept);

        const BATCH_TRIS: usize = 8192;
        let mut buf = vec![0u8; BATCH_TRIS * 50];
        let mut tri_idx = 0usize;
        while tri_idx < tri_count {
            let chunk_tris = (tri_count - tri_idx).min(BATCH_TRIS);
            let slice = &mut buf[..chunk_tris * 50];
            f.read_exact(slice).map_err(|e| e.to_string())?;
            for local_i in 0..chunk_tris {
                if (tri_idx + local_i) % face_step == 0 {
                    let rec = &slice[local_i * 50..local_i * 50 + 50];
                    let read_f32 = |off: usize| -> f32 {
                        f32::from_le_bytes([rec[off], rec[off + 1], rec[off + 2], rec[off + 3]])
                    };
                    let pa = Vec3::new(read_f32(12), read_f32(16), read_f32(20));
                    let pb = Vec3::new(read_f32(24), read_f32(28), read_f32(32));
                    let pc = Vec3::new(read_f32(36), read_f32(40), read_f32(44));
                    if pa.is_finite() && pb.is_finite() && pc.is_finite() {
                        let n = (pb - pa).cross(pc - pa).normalize_or_zero();
                        let n = if n.length_squared() > 0.2 { n } else { Vec3::Z };
                        let base = positions.len() as u32;
                        positions.extend_from_slice(&[pa, pb, pc]);
                        normals.extend_from_slice(&[n, n, n]);
                        indices.push([base, base + 1, base + 2]);
                    }
                }
            }
            tri_idx += chunk_tris;
        }
        if indices.is_empty() {
            return Err("El STL binario no contiene triángulos válidos.".to_string());
        }
        let colors = vec![DEFAULT_STONE_RGB; positions.len()];
        Ok(Self {
            positions,
            normals,
            colors,
            indices,
            has_color: false,
        })
    }

    fn load_ascii_stl_streaming(path: &Path, file_len: u64) -> Result<Self, String> {
        let f = fs::File::open(path).map_err(|e| e.to_string())?;
        let mut reader = BufReader::with_capacity(256 * 1024, f);
        let mut line_buf: Vec<u8> = Vec::with_capacity(256);

        // Verificar encabezado "solid" en la primera línea no vacía
        let mut saw_solid = false;
        for _ in 0..8 {
            line_buf.clear();
            let n = reader.read_until(b'\n', &mut line_buf).map_err(|e| e.to_string())?;
            if n == 0 {
                break;
            }
            let trim_start = line_buf
                .iter()
                .position(|b| !b.is_ascii_whitespace())
                .unwrap_or(line_buf.len());
            let t = &line_buf[trim_start..];
            if t.is_empty() {
                continue;
            }
            if t.len() >= 5 && t[..5].eq_ignore_ascii_case(b"solid") {
                saw_solid = true;
            }
            break;
        }
        if !saw_solid {
            return Err("No es un STL ASCII válido.".to_string());
        }

        let est_facets = (file_len / 220).max(1) as usize;
        let face_step = (est_facets / 120_000).max(1);
        let est_kept = (est_facets / face_step).min(180_000);
        let mut positions = Vec::with_capacity(est_kept * 3);
        let mut normals = Vec::with_capacity(est_kept * 3);
        let mut indices = Vec::with_capacity(est_kept);

        let starts_kw = |buf: &[u8], kw: &[u8]| -> bool {
            buf.len() > kw.len()
                && buf[..kw.len()].eq_ignore_ascii_case(kw)
                && buf[kw.len()].is_ascii_whitespace()
        };

        let mut facet_idx = 0usize;
        let mut keep_facet = false;
        let mut tri_pts = [Vec3::ZERO; 3];
        let mut v_count = 0usize;

        loop {
            line_buf.clear();
            let n = reader.read_until(b'\n', &mut line_buf).map_err(|e| e.to_string())?;
            if n == 0 {
                break;
            }
            let start = line_buf
                .iter()
                .position(|b| !b.is_ascii_whitespace())
                .unwrap_or(line_buf.len());
            let t = &line_buf[start..];
            if starts_kw(t, b"facet") || (t.len() == 5 && t.eq_ignore_ascii_case(b"facet")) {
                facet_idx += 1;
                keep_facet = (facet_idx % face_step == 0) && indices.len() < 180_000;
                v_count = 0;
            } else if keep_facet && starts_kw(t, b"vertex") {
                if let Ok(s) = std::str::from_utf8(&t[7..]) {
                    let mut it = s.split_ascii_whitespace();
                    if let (Some(sx), Some(sy), Some(sz)) = (it.next(), it.next(), it.next()) {
                        if let (Ok(x), Ok(y), Ok(z)) =
                            (sx.parse::<f32>(), sy.parse::<f32>(), sz.parse::<f32>())
                        {
                            tri_pts[v_count] = Vec3::new(x, y, z);
                            v_count += 1;
                            if v_count == 3 {
                                let [pa, pb, pc] = tri_pts;
                                if pa.is_finite() && pb.is_finite() && pc.is_finite() {
                                    let fnrm = (pb - pa).cross(pc - pa).normalize_or_zero();
                                    let fnrm = if fnrm.length_squared() > 0.2 {
                                        fnrm
                                    } else {
                                        Vec3::Z
                                    };
                                    let base = positions.len() as u32;
                                    positions.extend_from_slice(&[pa, pb, pc]);
                                    normals.extend_from_slice(&[fnrm, fnrm, fnrm]);
                                    indices.push([base, base + 1, base + 2]);
                                }
                                v_count = 0;
                                keep_facet = false;
                            }
                        }
                    }
                }
            }
        }

        if indices.is_empty() {
            return Err("El STL ASCII no contiene triángulos válidos.".to_string());
        }
        let colors = vec![DEFAULT_STONE_RGB; positions.len()];
        Ok(Self {
            positions,
            normals,
            colors,
            indices,
            has_color: false,
        })
    }

    pub fn load_from_bytes(
        bytes: &[u8],
        hint_name: Option<&str>,
        base_dir: Option<&Path>,
    ) -> Result<Self, String> {
        if bytes.is_empty() || bytes.len() > MAX_INPUT_BYTES {
            return Err("Tamaño de flujo inválido para miniatura 3D.".to_string());
        }
        let ext = hint_name
            .and_then(|n| Path::new(n).extension().and_then(|s| s.to_str()))
            .unwrap_or("")
            .to_ascii_lowercase();

        if Self::looks_like_off(bytes) || matches!(ext.as_str(), "eoff" | "off") {
            if let Ok(m) = Self::load_off_eoff_bytes(bytes) {
                return Ok(m);
            }
        }
        if Self::looks_like_ply(bytes) || ext == "ply" {
            if let Ok(m) = Self::load_ply_bytes(bytes) {
                return Ok(m);
            }
        }
        if ext == "obj" || Self::looks_like_obj(bytes) {
            if let Ok(m) = Self::load_obj_bytes(bytes, base_dir) {
                return Ok(m);
            }
        }
        Self::load_stl_bytes(bytes)
    }

    fn looks_like_off(bytes: &[u8]) -> bool {
        let head_len = bytes.len().min(24);
        let head = String::from_utf8_lossy(&bytes[..head_len]);
        let trimmed = head.trim_start_matches(|c: char| c.is_ascii_whitespace() || c == '\u{feff}');
        let up = trimmed.to_ascii_uppercase();
        up.starts_with("OFF") || up.starts_with("COFF") || up.starts_with("NOFF") || up.starts_with("CNOFF")
    }

    fn looks_like_ply(bytes: &[u8]) -> bool {
        let head_len = bytes.len().min(32);
        let head = String::from_utf8_lossy(&bytes[..head_len]);
        head.trim_start().starts_with("ply")
    }

    fn looks_like_obj(bytes: &[u8]) -> bool {
        let scan_len = bytes.len().min(2048);
        let Ok(s) = std::str::from_utf8(&bytes[..scan_len]) else {
            return false;
        };
        let mut saw_v = false;
        let mut saw_mtllib = false;
        for line in s.lines().take(24) {
            let t = line.trim_start();
            if t.starts_with("solid ") {
                return false;
            }
            if t.starts_with("v ") {
                saw_v = true;
            } else if t.starts_with("mtllib ") || t.starts_with("#MRGB ") || t.starts_with("vn ") || t.starts_with("vt ") {
                saw_mtllib = true;
            }
        }
        saw_v || saw_mtllib
    }

    fn finalize_normals_and_colors(mut self, prefer_smooth: bool) -> Self {
        let n_v = self.positions.len();
        if n_v == 0 || self.indices.is_empty() {
            return Self::default();
        }
        if self.colors.len() != n_v {
            self.colors = vec![DEFAULT_STONE_RGB; n_v];
            self.has_color = false;
        }
        self.normals = vec![Vec3::ZERO; n_v];
        for &[i0, i1, i2] in &self.indices {
            let (a, b, c) = (i0 as usize, i1 as usize, i2 as usize);
            if a >= n_v || b >= n_v || c >= n_v {
                continue;
            }
            let fnrm = (self.positions[b] - self.positions[a])
                .cross(self.positions[c] - self.positions[a]);
            self.normals[a] += fnrm;
            self.normals[b] += fnrm;
            self.normals[c] += fnrm;
        }
        for n in &mut self.normals {
            let len2 = n.length_squared();
            if len2 > 1e-18 && len2.is_finite() {
                *n /= len2.sqrt();
            } else {
                *n = Vec3::Z;
            }
        }
        let _ = prefer_smooth;
        self
    }

    pub fn load_stl_bytes(bytes: &[u8]) -> Result<Self, String> {
        let mut cur = Cursor::new(bytes);
        let stl = stl_io::read_stl(&mut cur).map_err(|e| format!("Error STL: {}", e))?;
        if stl.faces.is_empty() {
            return Err("El archivo STL no contiene triángulos.".to_string());
        }

        // Decimar suavemente mallas gigantes únicamente si superan 260K caras para mantener latencia < 40 ms
        let total_faces = stl.faces.len();
        let face_step = if total_faces > 260_000 { 2 } else { 1 };
        let use_weld = total_faces <= 35_000;

        if use_weld {
            let mut positions: Vec<Vec3> = Vec::with_capacity(stl.vertices.len());
            let mut vert_map: HashMap<[i32; 3], u32> = HashMap::with_capacity(stl.vertices.len());
            let mut remap = Vec::with_capacity(stl.vertices.len());
            for v in &stl.vertices {
                let p = Vec3::new(v[0], v[1], v[2]);
                let key = [
                    (p.x * 5000.0).round() as i32,
                    (p.y * 5000.0).round() as i32,
                    (p.z * 5000.0).round() as i32,
                ];
                let idx = *vert_map.entry(key).or_insert_with(|| {
                    let id = positions.len() as u32;
                    positions.push(p);
                    id
                });
                remap.push(idx);
            }
            let mut indices = Vec::with_capacity(total_faces);
            for f in &stl.faces {
                let a = remap[f.vertices[0]];
                let b = remap[f.vertices[1]];
                let c = remap[f.vertices[2]];
                if a != b && b != c && a != c {
                    indices.push([a, b, c]);
                }
            }
            let colors = vec![DEFAULT_STONE_RGB; positions.len()];
            return Ok(Self {
                positions,
                normals: Vec::new(),
                colors,
                indices,
                has_color: false,
            }
            .finalize_normals_and_colors(true));
        }

        let n_kept = (total_faces + face_step - 1) / face_step;
        let mut positions = Vec::with_capacity(n_kept * 3);
        let mut normals = Vec::with_capacity(n_kept * 3);
        let mut indices = Vec::with_capacity(n_kept);
        for f in stl.faces.iter().step_by(face_step) {
            let va = stl.vertices[f.vertices[0]];
            let vb = stl.vertices[f.vertices[1]];
            let vc = stl.vertices[f.vertices[2]];
            let pa = Vec3::new(va[0], va[1], va[2]);
            let pb = Vec3::new(vb[0], vb[1], vb[2]);
            let pc = Vec3::new(vc[0], vc[1], vc[2]);
            let n = (pb - pa).cross(pc - pa).normalize_or_zero();
            let n = if n.length_squared() > 0.2 { n } else { Vec3::Z };
            let base = positions.len() as u32;
            positions.extend_from_slice(&[pa, pb, pc]);
            normals.extend_from_slice(&[n, n, n]);
            indices.push([base, base + 1, base + 2]);
        }
        let colors = vec![DEFAULT_STONE_RGB; positions.len()];
        Ok(Self {
            positions,
            normals,
            colors,
            indices,
            has_color: false,
        })
    }

    pub fn load_obj_bytes(bytes: &[u8], base_dir: Option<&Path>) -> Result<Self, String> {
        let reader = BufReader::new(Cursor::new(bytes));
        let mut positions: Vec<Vec3> = Vec::new();
        let mut inline_vcols: Vec<Option<[f32; 3]>> = Vec::new();
        let mut mrgb_cols: Vec<[f32; 3]> = Vec::new();
        let mut texcoords: Vec<[f32; 2]> = Vec::new();
        let mut indices: Vec<[u32; 3]> = Vec::new();
        let mut face_corner_cols: Vec<Option<[f32; 3]>> = Vec::new();

        // material name -> (Kd_rgb, optional decoded RGBA image (w, h, rgba_bytes))
        let mut materials: HashMap<String, ([f32; 3], Option<(u32, u32, Vec<u8>)>)> = HashMap::new();
        let mut current_mtl: Option<String> = None;

        let parse_mtl = |mtl_path: &Path,
                         out_mats: &mut HashMap<String, ([f32; 3], Option<(u32, u32, Vec<u8>)>)>| {
            let Ok(mf) = fs::File::open(mtl_path) else {
                return;
            };
            let mtl_dir = mtl_path.parent();
            let mr = BufReader::new(mf);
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

            for mline in mr.lines().map_while(Result::ok) {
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
                    let tex_rel = rest
                        .split_whitespace()
                        .last()
                        .unwrap_or(rest.trim())
                        .trim_matches('"');
                    if let Some(dir) = mtl_dir {
                        let tex_path = dir.join(tex_rel);
                        if let Ok(img_bytes) = fs::read(&tex_path) {
                            if let Ok(dyn_img) = image::load_from_memory(&img_bytes) {
                                let rgba_img = dyn_img.to_rgba8();
                                let (w, h) = rgba_img.dimensions();
                                if w > 0 && h > 0 {
                                    cur_tex = Some((w, h, rgba_img.into_raw()));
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
            let v = 1.0 - uv[1].rem_euclid(1.0);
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
                if let Some(dir) = base_dir {
                    let mtl_rel = rest.trim().trim_matches('"');
                    let candidate = dir.join(mtl_rel);
                    if candidate.exists() {
                        parse_mtl(&candidate, &mut materials);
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
                        for &(_, vt_opt) in &tri_c {
                            let c_opt = mat_entry.map(|(kd, tex_opt)| {
                                if let (Some(tex), Some(vt_i)) = (tex_opt, vt_opt) {
                                    if let Some(&uv) = texcoords.get(vt_i) {
                                        return sample_tex_rgb(tex, uv, *kd);
                                    }
                                }
                                *kd
                            });
                            face_corner_cols.push(c_opt);
                        }
                    }
                }
            }
        }

        if positions.is_empty() || indices.is_empty() {
            return Err("OBJ vacío o sin geometría.".to_string());
        }

        let has_inline = inline_vcols.iter().any(|c| c.is_some());
        let has_mrgb = mrgb_cols.len() == positions.len();
        let has_mtl = face_corner_cols.iter().any(|c| c.is_some());

        // Si usa materiales por cara (`usemtl`) o texturas UV sin color inline, preservar nitidez por esquina de cara
        if has_mtl && !has_inline && !has_mrgb {
            let mut out_pos = Vec::with_capacity(indices.len() * 3);
            let mut out_cols = Vec::with_capacity(indices.len() * 3);
            let mut out_idx = Vec::with_capacity(indices.len());
            for (fi, &[a, b, c]) in indices.iter().enumerate() {
                let (ia, ib, ic) = (a as usize, b as usize, c as usize);
                if ia >= positions.len() || ib >= positions.len() || ic >= positions.len() {
                    continue;
                }
                let base = out_pos.len() as u32;
                out_pos.extend_from_slice(&[positions[ia], positions[ib], positions[ic]]);
                for slot in 0..3 {
                    let col = face_corner_cols
                        .get(fi * 3 + slot)
                        .and_then(|x| *x)
                        .unwrap_or(DEFAULT_STONE_RGB);
                    out_cols.push(col);
                }
                out_idx.push([base, base + 1, base + 2]);
            }
            return Ok(Self {
                positions: out_pos,
                normals: Vec::new(),
                colors: out_cols,
                indices: out_idx,
                has_color: true,
            }
            .finalize_normals_and_colors(false));
        }

        let colors = if has_inline || has_mrgb {
            (0..positions.len())
                .map(|i| {
                    inline_vcols
                        .get(i)
                        .and_then(|c| *c)
                        .or_else(|| mrgb_cols.get(i).copied())
                        .unwrap_or(DEFAULT_STONE_RGB)
                })
                .collect()
        } else {
            vec![DEFAULT_STONE_RGB; positions.len()]
        };

        Ok(Self {
            positions,
            normals: Vec::new(),
            colors,
            indices,
            has_color: has_inline || has_mrgb,
        }
        .finalize_normals_and_colors(true))
    }

    pub fn load_ply_bytes(bytes: &[u8]) -> Result<Self, String> {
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

        let mut reader = BufReader::new(Cursor::new(bytes));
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
            return Err("Encabezado PLY inválido.".to_string());
        };
        let is_le = ply_fmt == PlyFormat::BinaryLe;

        let normalize_rgb = |r: f32, g: f32, b: f32, is_u8_col: bool, is_u16_col: bool| -> [f32; 3] {
            let scale = if is_u8_col || r.max(g).max(b) > 1.001 {
                if is_u16_col || r.max(g).max(b) > 255.5 {
                    1.0 / 65535.0
                } else {
                    1.0 / 255.0
                }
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
        let mut vert_has_rgb = false;
        let mut indices: Vec<[u32; 3]> = Vec::new();
        let mut face_colors: Vec<Option<[f32; 3]>> = Vec::new();

        for el in &elements {
            let is_vert = el.name == "vertex";
            let is_face = el.name == "face";

            let mut v_ix = (None, None, None, None, None, None);
            let mut v_u8 = false;
            let mut v_u16 = false;
            let mut f_col_idx = (None, None, None);
            let mut f_u8 = false;
            let mut f_u16 = false;

            for (pi, p) in el.props.iter().enumerate() {
                if let PlyProp::Scalar(nm, st) = p {
                    if is_vert {
                        match nm.as_str() {
                            "x" => v_ix.0 = Some(pi),
                            "y" => v_ix.1 = Some(pi),
                            "z" => v_ix.2 = Some(pi),
                            "red" | "r" | "diffuse_red" => {
                                v_ix.3 = Some(pi);
                                v_u8 |= st.is_u8();
                                v_u16 |= st.is_u16();
                            }
                            "green" | "g" | "diffuse_green" => {
                                v_ix.4 = Some(pi);
                                v_u8 |= st.is_u8();
                                v_u16 |= st.is_u16();
                            }
                            "blue" | "b" | "diffuse_blue" => {
                                v_ix.5 = Some(pi);
                                v_u8 |= st.is_u8();
                                v_u16 |= st.is_u16();
                            }
                            _ => {}
                        }
                    } else if is_face {
                        match nm.as_str() {
                            "red" | "r" | "diffuse_red" => {
                                f_col_idx.0 = Some(pi);
                                f_u8 |= st.is_u8();
                                f_u16 |= st.is_u16();
                            }
                            "green" | "g" | "diffuse_green" => {
                                f_col_idx.1 = Some(pi);
                                f_u8 |= st.is_u8();
                                f_u16 |= st.is_u16();
                            }
                            "blue" | "b" | "diffuse_blue" => {
                                f_col_idx.2 = Some(pi);
                                f_u8 |= st.is_u8();
                                f_u16 |= st.is_u16();
                            }
                            _ => {}
                        }
                    }
                }
            }

            if is_vert {
                positions.reserve(el.count.min(2_000_000));
                if v_ix.3.is_some() && v_ix.4.is_some() && v_ix.5.is_some() {
                    vert_has_rgb = true;
                    vert_colors.reserve(el.count.min(2_000_000));
                }
            } else if is_face {
                indices.reserve(el.count.min(4_000_000));
            }

            for _ in 0..el.count {
                if ply_fmt == PlyFormat::Ascii {
                    let mut sline = String::new();
                    let nr = reader.read_line(&mut sline).map_err(|e| e.to_string())?;
                    if nr == 0 {
                        break;
                    }
                    let toks: Vec<&str> = sline.split_whitespace().collect();
                    if toks.is_empty() {
                        continue;
                    }
                    if is_vert {
                        let (Some(ix), Some(iy), Some(iz)) = (v_ix.0, v_ix.1, v_ix.2) else {
                            continue;
                        };
                        let x = toks.get(ix).and_then(|s| s.parse::<f32>().ok()).unwrap_or(0.0);
                        let y = toks.get(iy).and_then(|s| s.parse::<f32>().ok()).unwrap_or(0.0);
                        let z = toks.get(iz).and_then(|s| s.parse::<f32>().ok()).unwrap_or(0.0);
                        positions.push(Vec3::new(x, y, z));
                        if let (Some(ir), Some(ig), Some(ib)) = (v_ix.3, v_ix.4, v_ix.5) {
                            let r = toks.get(ir).and_then(|s| s.parse::<f32>().ok()).unwrap_or(230.0);
                            let g = toks.get(ig).and_then(|s| s.parse::<f32>().ok()).unwrap_or(224.0);
                            let b = toks.get(ib).and_then(|s| s.parse::<f32>().ok()).unwrap_or(210.0);
                            vert_colors.push(normalize_rgb(r, g, b, v_u8, v_u16));
                        }
                    } else if is_face {
                        let mut cur = 0usize;
                        let mut poly: Vec<u32> = Vec::new();
                        let mut f_rgb = [None, None, None];
                        for (pi, p) in el.props.iter().enumerate() {
                            match p {
                                PlyProp::Scalar(_, _) => {
                                    let val = toks.get(cur).and_then(|s| s.parse::<f32>().ok()).unwrap_or(0.0);
                                    if f_col_idx.0 == Some(pi) { f_rgb[0] = Some(val); }
                                    if f_col_idx.1 == Some(pi) { f_rgb[1] = Some(val); }
                                    if f_col_idx.2 == Some(pi) { f_rgb[2] = Some(val); }
                                    cur += 1;
                                }
                                PlyProp::List(nm, _, _) => {
                                    let cnt = toks.get(cur).and_then(|s| s.parse::<usize>().ok()).unwrap_or(0);
                                    cur += 1;
                                    if nm.contains("vertex") || poly.is_empty() {
                                        for k in 0..cnt {
                                            if let Some(vi) = toks.get(cur + k).and_then(|s| s.parse::<u32>().ok()) {
                                                poly.push(vi);
                                            }
                                        }
                                    }
                                    cur += cnt;
                                }
                            }
                        }
                        let fc = match (f_rgb[0], f_rgb[1], f_rgb[2]) {
                            (Some(r), Some(g), Some(b)) => Some(normalize_rgb(r, g, b, f_u8, f_u16)),
                            _ => None,
                        };
                        if poly.len() >= 3 {
                            for k in 1..(poly.len() - 1) {
                                indices.push([poly[0], poly[k], poly[k + 1]]);
                                face_colors.push(fc);
                            }
                        }
                    }
                } else {
                    let mut scalars: Vec<f64> = vec![0.0; el.props.len()];
                    let mut poly: Vec<u32> = Vec::new();
                    for (pi, p) in el.props.iter().enumerate() {
                        match p {
                            PlyProp::Scalar(_, st) => {
                                scalars[pi] = st.read_bin(&mut reader, is_le)?;
                            }
                            PlyProp::List(nm, ct, it) => {
                                let cnt = (ct.read_bin(&mut reader, is_le)? as i64).max(0) as usize;
                                let take_poly = is_face && (nm.contains("vertex") || poly.is_empty());
                                for _ in 0..cnt {
                                    let v = it.read_bin(&mut reader, is_le)?;
                                    if take_poly && v >= 0.0 {
                                        poly.push(v as u32);
                                    }
                                }
                            }
                        }
                    }
                    if is_vert {
                        let (Some(ix), Some(iy), Some(iz)) = (v_ix.0, v_ix.1, v_ix.2) else {
                            continue;
                        };
                        positions.push(Vec3::new(scalars[ix] as f32, scalars[iy] as f32, scalars[iz] as f32));
                        if let (Some(ir), Some(ig), Some(ib)) = (v_ix.3, v_ix.4, v_ix.5) {
                            vert_colors.push(normalize_rgb(
                                scalars[ir] as f32,
                                scalars[ig] as f32,
                                scalars[ib] as f32,
                                v_u8,
                                v_u16,
                            ));
                        }
                    } else if is_face && poly.len() >= 3 {
                        let fc = match (f_col_idx.0, f_col_idx.1, f_col_idx.2) {
                            (Some(ir), Some(ig), Some(ib)) => Some(normalize_rgb(
                                scalars[ir] as f32,
                                scalars[ig] as f32,
                                scalars[ib] as f32,
                                f_u8,
                                f_u16,
                            )),
                            _ => None,
                        };
                        for k in 1..(poly.len() - 1) {
                            indices.push([poly[0], poly[k], poly[k + 1]]);
                            face_colors.push(fc);
                        }
                    }
                }
            }
        }

        if positions.is_empty() || indices.is_empty() {
            return Err("PLY vacío o sin caras.".to_string());
        }

        let mut final_cols = Vec::new();
        let mut has_color = false;
        if vert_has_rgb && vert_colors.len() == positions.len() {
            final_cols = vert_colors;
            has_color = true;
        } else if face_colors.iter().any(|c| c.is_some()) {
            let mut acc = vec![Vec3::ZERO; positions.len()];
            let mut cnt = vec![0usize; positions.len()];
            for (&[a, b, c], col_opt) in indices.iter().zip(face_colors.iter()) {
                if let Some(col) = col_opt {
                    let cv = Vec3::from_array(*col);
                    for vi in [a as usize, b as usize, c as usize] {
                        if vi < positions.len() {
                            acc[vi] += cv;
                            cnt[vi] += 1;
                        }
                    }
                }
            }
            final_cols = (0..positions.len())
                .map(|i| {
                    if cnt[i] > 0 {
                        (acc[i] / cnt[i] as f32).to_array()
                    } else {
                        DEFAULT_STONE_RGB
                    }
                })
                .collect();
            has_color = true;
        }

        Ok(Self {
            positions,
            normals: Vec::new(),
            colors: final_cols,
            indices,
            has_color,
        }
        .finalize_normals_and_colors(true))
    }

    pub fn load_off_eoff_bytes(bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() < 12 {
            return Err("Archivo OFF/EOFF demasiado pequeño.".to_string());
        }
        let nl_pos = bytes
            .iter()
            .position(|&b| b == b'\n')
            .unwrap_or_else(|| bytes.len().min(64));
        let hdr = std::str::from_utf8(&bytes[..nl_pos])
            .unwrap_or("")
            .trim_matches(|c: char| c.is_ascii_whitespace() || c == '\u{feff}')
            .to_ascii_uppercase();

        if hdr.contains("BINARY") && hdr.contains("OFF") {
            let body = nl_pos + 1;
            if body + 12 > bytes.len() {
                return Err("OFF BINARY incompleto.".to_string());
            }
            let r_i32 = |o: usize| i32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]]);
            let r_u32 = |o: usize| u32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]]);
            let r_u16 = |o: usize| u16::from_le_bytes([bytes[o], bytes[o + 1]]);
            let r_f32 = |o: usize| f32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]]);

            let nv = r_i32(body);
            let nf = r_i32(body + 4);
            if nv <= 0 || nf <= 0 || body + 12 + (nv as usize).saturating_mul(12) > bytes.len() {
                return Err("Conteos OFF BINARY inválidos.".to_string());
            }
            let nv = nv as usize;
            let nf = nf as usize;
            let mut pos = body + 12;
            let mut positions = Vec::with_capacity(nv);
            for _ in 0..nv {
                positions.push(Vec3::new(r_f32(pos), r_f32(pos + 4), r_f32(pos + 8)));
                pos += 12;
            }
            let face_step = (nf / 180_000).max(1);
            let mut indices = Vec::with_capacity((nf / face_step).min(240_000));
            let mut poly = Vec::with_capacity(8);
            for fi in 0..nf {
                if pos + 2 > bytes.len() {
                    break;
                }
                let vc = r_u16(pos) as usize;
                pos += 2;
                if vc == 0 || pos + vc.saturating_mul(4) > bytes.len() {
                    break;
                }
                if fi % face_step == 0 {
                    poly.clear();
                    for _ in 0..vc {
                        poly.push(r_u32(pos));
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
                } else {
                    pos += vc * 4;
                }
            }
            if positions.is_empty() || indices.is_empty() {
                return Err("OFF BINARY sin triángulos válidos.".to_string());
            }

            // Bloques opcionales IGD_EXTENSION (UV + textura embebida o colores)
            let mut uvs: Option<Vec<[f32; 2]>> = None;
            let mut tex: Option<(u32, u32, usize, &[u8])> = None;
            let mut colors: Vec<[f32; 3]> = Vec::new();
            let mut has_color = false;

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
                let plen = r_u32(pos + 50) as usize;
                let pstart = pos + 54;
                let pend = pstart.saturating_add(plen);
                if pend > bytes.len() {
                    break;
                }
                let payload = &bytes[pstart..pend];
                if tag == "TEXTURE_COORDINATES" && payload.len() >= nv * 8 {
                    let stride = if payload.len() >= nv * 12 { 12 } else { 8 };
                    let mut out_uv = Vec::with_capacity(nv);
                    for i in 0..nv {
                        let o = i * stride;
                        let u = f32::from_le_bytes([payload[o], payload[o + 1], payload[o + 2], payload[o + 3]]);
                        let v = f32::from_le_bytes([payload[o + 4], payload[o + 5], payload[o + 6], payload[o + 7]]);
                        out_uv.push([u, v]);
                    }
                    uvs = Some(out_uv);
                } else if tag == "TEXTURE_IMAGE" && payload.len() >= 12 {
                    let w = u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]);
                    let h = u32::from_le_bytes([payload[4], payload[5], payload[6], payload[7]]);
                    let bpp = u32::from_le_bytes([payload[8], payload[9], payload[10], payload[11]]);
                    let ch = (bpp / 8) as usize;
                    let exp = (w as usize).saturating_mul(h as usize).saturating_mul(ch);
                    if w > 0 && h > 0 && matches!(ch, 3 | 4) && exp > 0 && payload.len() >= 12 + exp {
                        tex = Some((w, h, ch, &payload[payload.len() - exp..]));
                    }
                }
                pos = pend.saturating_add(25);
            }

            if let (Some(uv_list), Some((w, h, ch, pixels))) = (uvs, tex) {
                let mut cols = Vec::with_capacity(nv);
                let mut any_nz = false;
                for uv in &uv_list {
                    let u = if uv[0].is_finite() { uv[0].rem_euclid(1.0) } else { 0.0 };
                    let v = if uv[1].is_finite() { uv[1].rem_euclid(1.0) } else { 0.0 };
                    let px = ((u * (w as f32 - 1.0)).round() as u32).min(w - 1) as usize;
                    let py = (((1.0 - v) * (h as f32 - 1.0)).round() as u32).min(h - 1) as usize;
                    let off = (py * (w as usize) + px) * ch;
                    if off + 2 < pixels.len() {
                        let (r, g, b) = if ch == 4 {
                            (pixels[off + 2], pixels[off + 1], pixels[off])
                        } else {
                            (pixels[off], pixels[off + 1], pixels[off + 2])
                        };
                        if r > 4 || g > 4 || b > 4 {
                            any_nz = true;
                        }
                        cols.push([r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0]);
                    } else {
                        cols.push(DEFAULT_STONE_RGB);
                    }
                }
                if any_nz && cols.len() == nv {
                    colors = cols;
                    has_color = true;
                }
            }

            return Ok(Self {
                positions,
                normals: Vec::new(),
                colors,
                indices,
                has_color,
            }
            .finalize_normals_and_colors(true));
        }

        // Respaldo OFF ASCII / COFF
        let text = std::str::from_utf8(bytes).map_err(|_| "OFF no es UTF-8 ni binario.".to_string())?;
        let mut lines = text
            .lines()
            .map(|l| l.split('#').next().unwrap_or("").trim())
            .filter(|l| !l.is_empty());
        let first = lines.next().ok_or_else(|| "OFF vacío.".to_string())?.trim_start_matches('\u{feff}');
        let first_up = first.to_ascii_uppercase();
        let has_col_hdr = first_up.contains("COFF");
        let has_nrm_hdr = first_up.contains("NOFF");
        let counts = if first_up.ends_with("OFF") {
            lines.next().ok_or_else(|| "Sin conteos OFF.".to_string())?
        } else {
            return Err("Encabezado OFF inválido.".to_string());
        };
        let mut ct = counts.split_whitespace();
        let nv: usize = ct.next().and_then(|s| s.parse().ok()).ok_or_else(|| "nv OFF inválido.".to_string())?;
        let nf: usize = ct.next().and_then(|s| s.parse().ok()).ok_or_else(|| "nf OFF inválido.".to_string())?;
        let mut positions = Vec::with_capacity(nv);
        let mut vcols = Vec::new();
        let c_off = if has_nrm_hdr { 6 } else { 3 };
        for _ in 0..nv {
            let Some(l) = lines.next() else { break };
            let vals: Vec<f32> = l.split_whitespace().filter_map(|t| t.parse::<f32>().ok()).collect();
            if vals.len() >= 3 {
                positions.push(Vec3::new(vals[0], vals[1], vals[2]));
                if (has_col_hdr || vals.len() >= c_off + 3) && vals.len() >= c_off + 3 {
                    let (r, g, b) = (vals[c_off], vals[c_off + 1], vals[c_off + 2]);
                    let sc = if r.max(g).max(b) > 1.001 { 1.0 / 255.0 } else { 1.0 };
                    vcols.push([(r * sc).clamp(0.0, 1.0), (g * sc).clamp(0.0, 1.0), (b * sc).clamp(0.0, 1.0)]);
                }
            }
        }
        let mut indices = Vec::with_capacity(nf);
        let n_pos = positions.len();
        for _ in 0..nf {
            let Some(l) = lines.next() else { break };
            let mut toks = l.split_whitespace();
            let Some(vc) = toks.next().and_then(|s| s.parse::<usize>().ok()) else { continue };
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
            return Err("OFF ASCII sin triángulos válidos.".to_string());
        }
        let has_color = vcols.len() == positions.len();
        Ok(Self {
            positions,
            normals: Vec::new(),
            colors: if has_color { vcols } else { Vec::new() },
            indices,
            has_color,
        }
        .finalize_normals_and_colors(true))
    }
}
