use apex_3d_thumb::mesh_loader::ThumbMesh;
use apex_3d_thumb::raster::render_thumbnail_bgra_premul;
use std::path::{Path, PathBuf};
use std::process;

fn decode_percent_utf8(s: &str) -> String {
    let bytes = s.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' && i + 2 < bytes.len() {
            if let Ok(hex) = std::str::from_utf8(&bytes[i + 1..i + 3]) {
                if let Ok(val) = u8::from_str_radix(hex, 16) {
                    out.push(val);
                    i += 3;
                    continue;
                }
            }
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8(out).unwrap_or_else(|e| String::from_utf8_lossy(e.as_bytes()).into_owned())
}

fn parse_input_path(raw: &str) -> PathBuf {
    let lower = raw.to_ascii_lowercase();
    if lower.starts_with("file://") {
        let mut rest = &raw[7..];
        if rest.to_ascii_lowercase().starts_with("localhost/") {
            rest = &rest[9..];
        }
        let decoded = decode_percent_utf8(rest);
        let b = decoded.as_bytes();
        if cfg!(windows) && b.len() >= 3 && b[0] == b'/' && b[1].is_ascii_alphabetic() && b[2] == b':' {
            return PathBuf::from(&decoded[1..]);
        }
        return PathBuf::from(decoded);
    }
    PathBuf::from(raw)
}

fn premul_bgra_to_rgba(bgra: &[u8]) -> Vec<u8> {
    let mut rgba = Vec::with_capacity(bgra.len());
    for px in bgra.chunks_exact(4) {
        let a = px[3];
        if a == 0 {
            rgba.extend_from_slice(&[0, 0, 0, 0]);
        } else if a == 255 {
            rgba.extend_from_slice(&[px[2], px[1], px[0], 255]);
        } else {
            let af = a as f32 / 255.0;
            let r = ((px[2] as f32 / af).round()).clamp(0.0, 255.0) as u8;
            let g = ((px[1] as f32 / af).round()).clamp(0.0, 255.0) as u8;
            let b = ((px[0] as f32 / af).round()).clamp(0.0, 255.0) as u8;
            rgba.extend_from_slice(&[r, g, b, a]);
        }
    }
    rgba
}

fn run() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut pos: Vec<String> = Vec::new();
    let mut size: u32 = 256;
    let mut i = 0;
    while i < args.len() {
        let a = &args[i];
        if a == "-s" || a == "--size" {
            let Some(val) = args.get(i + 1) else {
                return Err(format!("Falta valor numérico después de {}", a));
            };
            size = val
                .parse::<u32>()
                .map_err(|_| format!("Tamaño inválido '{}'", val))?;
            i += 2;
        } else if let Some(val) = a.strip_prefix("--size=") {
            size = val
                .parse::<u32>()
                .map_err(|_| format!("Tamaño inválido '{}'", val))?;
            i += 1;
        } else {
            pos.push(a.clone());
            i += 1;
        }
    }

    if pos.len() < 2 {
        return Err(
            "Uso: apex-3d-thumb <archivo_o_uri_3d> <salida.png> [tamano_px | -s tamano_px]"
                .to_string(),
        );
    }
    if let Some(s_arg) = pos.get(2) {
        size = s_arg
            .parse::<u32>()
            .map_err(|_| format!("Tamaño inválido '{}'", s_arg))?;
    }
    let sz = size.clamp(16, 512);

    let input_path = parse_input_path(&pos[0]);
    let output_path = Path::new(&pos[1]);

    let mesh = ThumbMesh::load_from_path(&input_path)?;
    if mesh.is_empty() {
        return Err("La malla 3D no contiene geometría válida.".to_string());
    }
    let bgra = render_thumbnail_bgra_premul(&mesh, sz);
    if bgra.len() != (sz as usize) * (sz as usize) * 4 {
        return Err("Buffer de miniatura con tamaño inesperado.".to_string());
    }
    let rgba = premul_bgra_to_rgba(&bgra);

    if let Some(par) = output_path.parent() {
        if !par.as_os_str().is_empty() {
            let _ = std::fs::create_dir_all(par);
        }
    }
    let img = image::RgbaImage::from_raw(sz, sz, rgba)
        .ok_or_else(|| "No se pudo construir la imagen RGBA de la miniatura.".to_string())?;
    img.save(output_path)
        .map_err(|e| format!("Error guardando PNG '{}': {}", output_path.display(), e))?;
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("apex-3d-thumb: {}", e);
        process::exit(1);
    }
}
