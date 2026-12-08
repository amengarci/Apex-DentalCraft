//! Integración nativa de **Apex 3D Viewer** con Windows ("Abrir con...") y utilidades de
//! captura PNG sin dependencias externas (100% offline, sin privilegios de administrador).

use std::path::{Path, PathBuf};

/// Enlace oficial para apoyar el proyecto en Ko-fi.
pub const KOFI_DONATE_URL: &str = "https://ko-fi.com/amg12";
/// Enlace oficial de invitación a la comunidad en Discord.
pub const DISCORD_INVITE_URL: &str = "https://discord.com/invite/PMJrQudxeN";

/// Abre de forma segura un enlace web externo en el navegador predeterminado del sistema
/// sin requerir dependencias adicionales ni mostrar ventanas emergentes de consola.
pub fn open_external_url(url: &str) {
    let clean = url.trim();
    if !clean.starts_with("https://") && !clean.starts_with("http://") {
        return;
    }
    #[cfg(target_os = "windows")]
    {
        use std::os::windows::process::CommandExt;
        use std::process::Command;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        let _ = Command::new("rundll32.exe")
            .args(["url.dll,FileProtocolHandler", clean])
            .creation_flags(CREATE_NO_WINDOW)
            .spawn();
    }
    #[cfg(target_os = "macos")]
    {
        let _ = std::process::Command::new("open").arg(clean).spawn();
    }
    #[cfg(all(unix, not(target_os = "macos")))]
    {
        let _ = std::process::Command::new("xdg-open").arg(clean).spawn();
    }
}

/// Localiza el ejecutable independiente `Apex3DViewer.exe` junto al binario actual.
pub fn find_standalone_viewer_exe() -> Option<PathBuf> {
    let cur = std::env::current_exe().ok()?;
    let cur_name = cur
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if cur_name.contains("viewer") {
        return Some(cur);
    }
    let dir = cur.parent()?;
    for cand in [
        "Apex3DViewer.exe",
        "apex-3d-viewer.exe",
        "apex-3d-viewer",
        "Apex3DViewer",
    ] {
        let p = dir.join(cand);
        if p.exists() {
            return Some(p);
        }
    }
    None
}

/// CLSID del proveedor nativo por flujo (`.STL` / `.PLY`) con miniaturas 3D transparentes.
pub const CLSID_APEX_STREAM_THUMB: &str = "{7A4E9C10-5B2F-4D81-9E3A-1C6F8B204A01}";
/// CLSID del proveedor nativo por archivo (`.OBJ` + `.MTL` / texturas) con miniaturas 3D transparentes.
pub const CLSID_APEX_OBJ_THUMB: &str = "{7A4E9C10-5B2F-4D81-9E3A-1C6F8B204A02}";

#[cfg(target_os = "windows")]
const THUMBNAIL_PROVIDER_IID: &str = "{E357FCCD-A995-4576-B01F-234630154E96}";

/// Localiza la extensión de miniaturas 3D `Apex3DThumb.dll` junto a `viewer_exe` o al binario actual.
pub fn find_thumbnail_dll(viewer_exe: &Path) -> Option<PathBuf> {
    let mut dirs: Vec<PathBuf> = Vec::new();
    if let Some(d) = viewer_exe.parent() {
        dirs.push(d.to_path_buf());
    }
    if let Ok(cur) = std::env::current_exe() {
        if let Some(d) = cur.parent() {
            dirs.push(d.to_path_buf());
        }
    }
    for d in dirs {
        for cand in ["Apex3DThumb.dll", "apex_3d_thumb.dll"] {
            let p = d.join(cand);
            if p.is_file() {
                return Some(p);
            }
        }
    }
    None
}

/// Registra `Apex3DThumb.dll` en `HKCU\Software\Classes` (sin requerir privilegios de administrador)
/// para mostrar miniaturas 3D con fondo transparente y color real (`.PLY` / `.OBJ`) en el Explorador de Windows.
#[cfg(target_os = "windows")]
pub fn register_windows_thumbnail_provider(thumb_dll: &Path) -> Result<(), String> {
    use std::os::windows::process::CommandExt;
    use std::process::Command;

    const CREATE_NO_WINDOW: u32 = 0x0800_0000;
    const SHCNE_ASSOCCHANGED: i32 = 0x0800_0000;
    const SHCNF_IDLIST: u32 = 0x0000;
    const SHCNF_FLUSH: u32 = 0x1000;

    #[link(name = "shell32")]
    extern "system" {
        fn SHChangeNotify(
            w_event_id: i32,
            u_flags: u32,
            dw_item1: *const std::ffi::c_void,
            dw_item2: *const std::ffi::c_void,
        );
    }

    let dll_str = thumb_dll
        .canonicalize()
        .unwrap_or_else(|_| thumb_dll.to_path_buf())
        .to_string_lossy()
        .trim_start_matches(r"\\?\")
        .to_string();

    let run_reg = |args: &[&str]| -> Result<(), String> {
        let out = Command::new("reg.exe")
            .args(args)
            .creation_flags(CREATE_NO_WINDOW)
            .output()
            .map_err(|e| format!("No se pudo ejecutar reg.exe: {}", e))?;
        if !out.status.success() {
            let err = String::from_utf8_lossy(&out.stderr);
            return Err(format!("Error registrando miniatura 3D: {}", err.trim()));
        }
        Ok(())
    };

    // Asegurar permiso Read+Execute para AppContainer (*S-1-15-2-1) sobre Apex3DThumb.dll
    let _ = Command::new("icacls.exe")
        .args([&dll_str, "/grant", "*S-1-15-2-1:(RX)"])
        .creation_flags(CREATE_NO_WINDOW)
        .output();

    // 1. Clases COM en HKCU\Software\Classes\CLSID (ambas con DisableProcessIsolation=1)
    for (clsid, desc) in [
        (
            CLSID_APEX_STREAM_THUMB,
            "Apex 3D Transparent Thumbnail Provider (STL/PLY)",
        ),
        (
            CLSID_APEX_OBJ_THUMB,
            "Apex 3D Transparent Thumbnail Provider (OBJ/MTL)",
        ),
    ] {
        let base = format!(r"HKCU\Software\Classes\CLSID\{}", clsid);
        let inproc = format!(r"{}\InprocServer32", base);
        run_reg(&["add", &base, "/ve", "/d", desc, "/f"])?;
        run_reg(&["add", &base, "/v", "Treatment", "/t", "REG_DWORD", "/d", "0", "/f"])?;
        run_reg(&[
            "add",
            &base,
            "/v",
            "DisableProcessIsolation",
            "/t",
            "REG_DWORD",
            "/d",
            "1",
            "/f",
        ])?;
        run_reg(&["add", &inproc, "/ve", "/d", &dll_str, "/f"])?;
        run_reg(&["add", &inproc, "/v", "ThreadingModel", "/t", "REG_SZ", "/d", "Apartment", "/f"])?;
    }

    // 2. Asociaciones ShellEx + ThumbnailCutoff=0 + Treatment=0 + TypeOverlay="" (proveedor unificado CLSID_APEX_OBJ_THUMB)
    for ext in [".stl", ".ply", ".obj", ".eoff", ".off"] {
        let ext_key = format!(r"HKCU\Software\Classes\{}", ext);
        let sfa_key = format!(r"HKCU\Software\Classes\SystemFileAssociations\{}", ext);
        run_reg(&[
            "add",
            &format!(r"{}\ShellEx\{}", ext_key, THUMBNAIL_PROVIDER_IID),
            "/ve",
            "/d",
            CLSID_APEX_OBJ_THUMB,
            "/f",
        ])?;
        run_reg(&[
            "add",
            &format!(r"{}\ShellEx\{}", sfa_key, THUMBNAIL_PROVIDER_IID),
            "/ve",
            "/d",
            CLSID_APEX_OBJ_THUMB,
            "/f",
        ])?;
        run_reg(&["add", &ext_key, "/v", "ThumbnailCutoff", "/t", "REG_DWORD", "/d", "0", "/f"])?;
        run_reg(&["add", &ext_key, "/v", "Treatment", "/t", "REG_DWORD", "/d", "0", "/f"])?;
        run_reg(&["add", &ext_key, "/v", "TypeOverlay", "/t", "REG_SZ", "/d", "", "/f"])?;
        run_reg(&["add", &sfa_key, "/v", "ThumbnailCutoff", "/t", "REG_DWORD", "/d", "0", "/f"])?;
        run_reg(&["add", &sfa_key, "/v", "Treatment", "/t", "REG_DWORD", "/d", "0", "/f"])?;
        run_reg(&["add", &sfa_key, "/v", "TypeOverlay", "/t", "REG_SZ", "/d", "", "/f"])?;
    }

    // Registrar explícitamente ShellEx en ProgId ApexDentalCraft.3DModel (resuelve AssocQueryString por ProgId)
    let prog_key = r"HKCU\Software\Classes\ApexDentalCraft.3DModel";
    run_reg(&[
        "add",
        &format!(r"{}\ShellEx\{}", prog_key, THUMBNAIL_PROVIDER_IID),
        "/ve",
        "/d",
        CLSID_APEX_OBJ_THUMB,
        "/f",
    ])?;
    run_reg(&["add", prog_key, "/v", "ThumbnailCutoff", "/t", "REG_DWORD", "/d", "0", "/f"])?;
    run_reg(&["add", prog_key, "/v", "Treatment", "/t", "REG_DWORD", "/d", "0", "/f"])?;
    run_reg(&["add", prog_key, "/v", "TypeOverlay", "/t", "REG_SZ", "/d", "", "/f"])?;

    unsafe {
        SHChangeNotify(
            SHCNE_ASSOCCHANGED,
            SHCNF_IDLIST | SHCNF_FLUSH,
            std::ptr::null(),
            std::ptr::null(),
        );
    }
    let _ = Command::new("ie4uinit.exe")
        .args(["-show"])
        .creation_flags(CREATE_NO_WINDOW)
        .output();
    Ok(())
}

/// Registra `Apex3DViewer.exe` en el registro de usuario de Windows (`HKCU\Software\Classes`)
/// para que aparezca de inmediato en clic derecho → **"Abrir con → Apex 3D Viewer (DentalCraft)"**
/// y active miniaturas 3D con fondo transparente para `.stl`, `.obj` y `.ply` (sin requerir administrador).
#[cfg(target_os = "windows")]
pub fn register_windows_open_with(viewer_exe: &Path, set_default_stl: bool) -> Result<String, String> {
    use std::os::windows::process::CommandExt;
    use std::process::Command;

    const CREATE_NO_WINDOW: u32 = 0x0800_0000;

    let exe_str = viewer_exe
        .canonicalize()
        .unwrap_or_else(|_| viewer_exe.to_path_buf())
        .to_string_lossy()
        .trim_start_matches(r"\\?\")
        .to_string();
    let exe_name = viewer_exe
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("Apex3DViewer.exe");
    let open_cmd = format!("\"{}\" \"%1\"", exe_str);
    let icon_val = format!("\"{}\",0", exe_str);
    let prog_id = "ApexDentalCraft.3DModel";

    let run_reg = |args: &[&str]| -> Result<(), String> {
        let out = Command::new("reg.exe")
            .args(args)
            .creation_flags(CREATE_NO_WINDOW)
            .output()
            .map_err(|e| format!("No se pudo ejecutar reg.exe: {}", e))?;
        if !out.status.success() {
            let err = String::from_utf8_lossy(&out.stderr);
            return Err(format!("Error registrando asociación: {}", err.trim()));
        }
        Ok(())
    };

    // 1. ProgID dedicado con icono y comando de apertura
    run_reg(&["add", &format!(r"HKCU\Software\Classes\{}", prog_id), "/ve", "/d", "Modelo Dental 3D (Apex 3D Viewer)", "/f"])?;
    run_reg(&["add", &format!(r"HKCU\Software\Classes\{}\DefaultIcon", prog_id), "/ve", "/d", &icon_val, "/f"])?;
    run_reg(&["add", &format!(r"HKCU\Software\Classes\{}\shell\open\command", prog_id), "/ve", "/d", &open_cmd, "/f"])?;

    // 2. Entrada en Applications\<exe> para el menú contextual "Abrir con..."
    let app_key = format!(r"HKCU\Software\Classes\Applications\{}", exe_name);
    run_reg(&["add", &app_key, "/v", "FriendlyAppName", "/t", "REG_SZ", "/d", "Apex 3D Viewer (DentalCraft)", "/f"])?;
    run_reg(&["add", &format!(r"{}\DefaultIcon", app_key), "/ve", "/d", &icon_val, "/f"])?;
    run_reg(&["add", &format!(r"{}\shell\open", app_key), "/v", "FriendlyAppName", "/t", "REG_SZ", "/d", "Apex 3D Viewer (DentalCraft)", "/f"])?;
    run_reg(&["add", &format!(r"{}\shell\open\command", app_key), "/ve", "/d", &open_cmd, "/f"])?;

    // 3. Registrar formatos admitidos (.stl, .obj, .ply, .eoff, .off, .apexscene y proyectos/escenas CAD) en OpenWithProgids y SupportedTypes
    for ext in [
        ".stl",
        ".obj",
        ".ply",
        ".eoff",
        ".off",
        ".apexscene",
        ".dentalproject",
        ".constructioninfo",
        ".dentalcad",
        ".partialcad",
        ".partialinfo",
    ] {
        run_reg(&["add", &format!(r"{}\SupportedTypes", app_key), "/v", ext, "/t", "REG_SZ", "/d", "", "/f"])?;
        run_reg(&["add", &format!(r"HKCU\Software\Classes\{}\OpenWithProgids", ext), "/v", prog_id, "/t", "REG_NONE", "/f"])?;
        if set_default_stl && ext == ".stl" {
            run_reg(&["add", r"HKCU\Software\Classes\.stl", "/ve", "/d", prog_id, "/f"])?;
        }
    }

    // 4. Registrar proveedor nativo de miniaturas 3D transparentes si Apex3DThumb.dll está presente
    let mut thumb_note = "";
    if let Some(thumb_dll) = find_thumbnail_dll(viewer_exe) {
        register_windows_thumbnail_provider(&thumb_dll)?;
        thumb_note = " + miniaturas 3D transparentes (.STL/.PLY/.OBJ/.EOFF/.OFF)";
    }

    if set_default_stl {
        Ok(format!(
            "✔ '{}' registrado en Windows para .STL/.OBJ/.PLY/.EOFF/.OFF y escenas dentales{}.",
            exe_name, thumb_note
        ))
    } else {
        Ok(format!(
            "✔ '{}' añadido al menú 'Abrir con...' de Windows para mallas 3D y escenas dentales{}.",
            exe_name, thumb_note
        ))
    }
}

#[cfg(not(target_os = "windows"))]
pub fn register_windows_open_with(viewer_exe: &Path, _set_default_stl: bool) -> Result<String, String> {
    let home = std::env::var("HOME").map_err(|_| "No se encontró la variable HOME.".to_string())?;
    let share_dir = PathBuf::from(&home).join(".local").join("share");
    let apps_dir = share_dir.join("applications");
    std::fs::create_dir_all(&apps_dir)
        .map_err(|e| format!("No se pudo crear '{}': {}", apps_dir.display(), e))?;

    let appimage_env = std::env::var("APPIMAGE").ok().filter(|s| !s.trim().is_empty());
    let exec_cmd = if let Some(ref appimage) = appimage_env {
        format!("\"{}\" --viewer %f", appimage)
    } else {
        format!("\"{}\" %f", viewer_exe.display())
    };

    // Copiar icono al tema local de hicolor si APPDIR está disponible
    if let Ok(appdir) = std::env::var("APPDIR") {
        let icon_src = PathBuf::from(&appdir).join("apex-dentalcraft.png");
        if icon_src.is_file() {
            let icon_dst_dir = share_dir
                .join("icons")
                .join("hicolor")
                .join("256x256")
                .join("apps");
            let _ = std::fs::create_dir_all(&icon_dst_dir);
            let _ = std::fs::copy(&icon_src, icon_dst_dir.join("apex-dentalcraft.png"));
        }
    }

    let desktop_body = format!(
        "[Desktop Entry]\n\
         Type=Application\n\
         Name=Apex 3D Viewer (DentalCraft)\n\
         Comment=Visor 3D Dental para archivos STL, OBJ, PLY, EOFF, OFF y escenas dentales\n\
         Exec={}\n\
         Icon=apex-dentalcraft\n\
         Terminal=false\n\
         Categories=Graphics;3DGraphics;Science;MedicalSoftware;\n\
         MimeType=model/stl;application/sla;model/ply;application/x-ply;model/obj;application/x-tgif;model/x-off;model/x-eoff;\n",
        exec_cmd
    );
    let desktop_file = apps_dir.join("apex-3d-viewer.desktop");
    std::fs::write(&desktop_file, desktop_body)
        .map_err(|e| format!("No se pudo escribir '{}': {}", desktop_file.display(), e))?;
    let _ = std::process::Command::new("update-desktop-database")
        .arg(&apps_dir)
        .output();

    // Registrar tipos MIME locales para .stl, .ply y .obj
    let mime_dir = share_dir.join("mime");
    let mime_pkg_dir = mime_dir.join("packages");
    let _ = std::fs::create_dir_all(&mime_pkg_dir);
    let mime_xml = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
<mime-info xmlns=\"http://www.freedesktop.org/standards/shared-mime-info\">\n\
  <mime-type type=\"model/stl\">\n\
    <comment>Modelo 3D STL</comment>\n\
    <glob pattern=\"*.stl\"/>\n\
  </mime-type>\n\
  <mime-type type=\"model/ply\">\n\
    <comment>Malla 3D PLY con color</comment>\n\
    <glob pattern=\"*.ply\"/>\n\
  </mime-type>\n\
  <mime-type type=\"model/obj\">\n\
    <comment>Malla 3D OBJ</comment>\n\
    <glob pattern=\"*.obj\"/>\n\
  </mime-type>\n\
  <mime-type type=\"model/x-off\">\n\
    <comment>Malla 3D OFF</comment>\n\
    <glob pattern=\"*.off\"/>\n\
  </mime-type>\n\
  <mime-type type=\"model/x-eoff\">\n\
    <comment>Malla 3D EOFF</comment>\n\
    <glob pattern=\"*.eoff\"/>\n\
  </mime-type>\n\
</mime-info>\n";
    let _ = std::fs::write(mime_pkg_dir.join("apex-dentalcraft-3d.xml"), mime_xml);
    let _ = std::process::Command::new("update-mime-database")
        .arg(&mime_dir)
        .output();

    // Registrar proveedor FreeDesktop de miniaturas 3D transparentes (.STL/.PLY/.OBJ)
    let mut thumb_note = "";
    let thumb_entry = if let Some(ref appimage) = appimage_env {
        Some((appimage.clone(), format!("\"{}\" --thumbnailer %i %o %s", appimage)))
    } else {
        let mut cands = Vec::new();
        if let Some(par) = viewer_exe.parent() {
            cands.push(par.join("apex-3d-thumb"));
        }
        if let Ok(appdir) = std::env::var("APPDIR") {
            cands.push(PathBuf::from(appdir).join("usr").join("bin").join("apex-3d-thumb"));
        }
        cands.into_iter().find(|p| p.is_file()).map(|p| {
            let s = p.to_string_lossy().to_string();
            (s.clone(), format!("\"{}\" %i %o %s", s))
        })
    };

    if let Some((try_exec, thumb_exec)) = thumb_entry {
        let thumb_dir = share_dir.join("thumbnailers");
        let _ = std::fs::create_dir_all(&thumb_dir);
        let thumb_body = format!(
            "[Thumbnailer Entry]\n\
             TryExec={}\n\
             Exec={}\n\
             MimeType=model/stl;application/sla;model/vnd.ms-pki.stl;model/x.stl-ascii;model/x.stl-binary;model/ply;application/x-ply;model/obj;application/x-tgif;model/x-off;model/x-eoff;\n",
            try_exec, thumb_exec
        );
        if std::fs::write(thumb_dir.join("apex-3d-models.thumbnailer"), thumb_body).is_ok() {
            thumb_note = " + miniaturas 3D transparentes (.STL/.PLY/.OBJ/.EOFF/.OFF)";
        }
    }

    Ok(format!(
        "✔ Acceso directo, MIME{} registrados en Linux ({}).",
        thumb_note,
        desktop_file.display()
    ))
}

/// Codificador PNG estándar 100% puro en Rust (RGBA8, bloques zlib sin compresión, CRC32 + Adler32)
/// para guardar capturas clínicas del visor 3D sin dependencias externas.
pub fn write_png_rgba(path: &Path, width: u32, height: u32, rgba: &[u8]) -> Result<(), String> {
    if width == 0 || height == 0 || rgba.len() < (width as usize * height as usize * 4) {
        return Err("Imagen de captura vacía o inválida.".to_string());
    }
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }

    let crc32 = |data: &[u8]| -> u32 {
        let mut crc = 0xFFFF_FFFFu32;
        for &b in data {
            crc ^= b as u32;
            for _ in 0..8 {
                if (crc & 1) != 0 {
                    crc = (crc >> 1) ^ 0xEDB8_8320;
                } else {
                    crc >>= 1;
                }
            }
        }
        !crc
    };

    let push_chunk = |out: &mut Vec<u8>, tag: &[u8; 4], payload: &[u8]| {
        out.extend_from_slice(&(payload.len() as u32).to_be_bytes());
        let start = out.len();
        out.extend_from_slice(tag);
        out.extend_from_slice(payload);
        let c = crc32(&out[start..]);
        out.extend_from_slice(&c.to_be_bytes());
    };

    // Construir filas filtradas (filtro 0 = None por fila)
    let row_bytes = width as usize * 4;
    let mut raw = Vec::with_capacity(height as usize * (1 + row_bytes));
    for y in 0..height as usize {
        raw.push(0u8);
        let s = y * row_bytes;
        raw.extend_from_slice(&rgba[s..s + row_bytes]);
    }

    // Stream zlib válido con bloques DEFLATE almacenados (BTYPE = 00) + Adler32
    let mut zlib = Vec::with_capacity(raw.len() + (raw.len() / 65535 + 1) * 5 + 6);
    zlib.push(0x78);
    zlib.push(0x01);
    let mut pos = 0usize;
    while pos < raw.len() {
        let len = (raw.len() - pos).min(65535);
        let is_final = if pos + len >= raw.len() { 1u8 } else { 0u8 };
        zlib.push(is_final);
        let l16 = len as u16;
        zlib.extend_from_slice(&l16.to_le_bytes());
        zlib.extend_from_slice(&(!l16).to_le_bytes());
        zlib.extend_from_slice(&raw[pos..pos + len]);
        pos += len;
    }
    let mut a = 1u32;
    let mut b = 0u32;
    for &byte in &raw {
        a = (a + byte as u32) % 65521;
        b = (b + a) % 65521;
    }
    let adler = (b << 16) | a;
    zlib.extend_from_slice(&adler.to_be_bytes());

    let mut png = Vec::with_capacity(zlib.len() + 64);
    png.extend_from_slice(&[137, 80, 78, 71, 13, 10, 26, 10]);

    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&width.to_be_bytes());
    ihdr.extend_from_slice(&height.to_be_bytes());
    ihdr.push(8); // bit depth
    ihdr.push(6); // RGBA
    ihdr.push(0); // compression
    ihdr.push(0); // filter
    ihdr.push(0); // interlace
    push_chunk(&mut png, b"IHDR", &ihdr);
    push_chunk(&mut png, b"IDAT", &zlib);
    push_chunk(&mut png, b"IEND", &[]);

    std::fs::write(path, &png).map_err(|e| format!("No se pudo guardar captura PNG: {}", e))
}
