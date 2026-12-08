//! Sistema de Auto-Actualización Multiplataforma (**Apex DentalCraft** y **Apex 3D Viewer**)
//!
//! - Consulta GitHub Releases (`amengarci/Apex-DentalCraft`) en segundo plano sin bloquear el arranque
//!   ni afectar el modo 100% offline.
//! - Detecta automáticamente la distribución en ejecución:
//!   - **Windows Portable** (`.zip` o `.7z` — extracción nativa en Rust puro sin requerir 7-Zip).
//!   - **Linux AppImage** (`.AppImage` matching arquitectura `x86_64` / `aarch64`).
//!   - **macOS Apple Silicon (ARM64 — M1/M2/M3/M4/Neo)** y Intel (`.zip` / `.tar.gz` / `.dmg`).
//! - Al confirmar: guarda el trabajo activo, descarga el paquete correspondiente con barra de progreso,
//!   verifica integridad, extrae preservando `Casos/`, `Librerias/` y `settings.json`, elimina archivos
//!   temporales/sobrantes y reinicia el programa automáticamente.

use crate::core::i18n::tr;
use serde::Deserialize;
use std::fs;
use std::io::Read;
use std::path::{Component, Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// Versión actual del binario sincronizada con `Cargo.toml`.
pub const CURRENT_APP_VERSION: &str = env!("CARGO_PKG_VERSION");

/// URL de la API oficial de GitHub Releases para el repositorio del proyecto.
pub const GITHUB_RELEASES_API_LATEST: &str =
    "https://api.github.com/repos/amengarci/Apex-DentalCraft/releases/latest";
pub const GITHUB_RELEASES_API_LIST: &str =
    "https://api.github.com/repos/amengarci/Apex-DentalCraft/releases?per_page=5";
/// Página pública de lanzamientos en GitHub.
pub const GITHUB_RELEASES_PAGE_URL: &str =
    "https://github.com/amengarci/Apex-DentalCraft/releases";

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DistributionKind {
    WindowsPortable {
        install_dir: PathBuf,
        exe_name: String,
        arch: String,
    },
    LinuxAppImage {
        appimage_path: PathBuf,
        arch: String,
    },
    LinuxStandalone {
        install_dir: PathBuf,
        exe_name: String,
        arch: String,
    },
    MacOsAppBundle {
        app_bundle_path: PathBuf,
        exe_name: String,
        arch: String,
    },
}

impl DistributionKind {
    /// Detecta automáticamente en qué plataforma y tipo de paquete se está ejecutando el binario.
    pub fn detect_current() -> Self {
        let arch = std::env::consts::ARCH.to_string();
        let cur_exe = std::env::current_exe().unwrap_or_else(|_| PathBuf::from("ApexDentalCraft"));
        let exe_name = cur_exe
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("ApexDentalCraft")
            .to_string();
        let install_dir = cur_exe
            .parent()
            .map(|p| p.to_path_buf())
            .unwrap_or_else(|| PathBuf::from("."));

        #[cfg(target_os = "windows")]
        {
            Self::WindowsPortable {
                install_dir,
                exe_name,
                arch,
            }
        }
        #[cfg(target_os = "macos")]
        {
            let mut bundle_path = install_dir.clone();
            for anc in cur_exe.ancestors() {
                if anc
                    .extension()
                    .and_then(|e| e.to_str())
                    .map(|e| e.eq_ignore_ascii_case("app"))
                    .unwrap_or(false)
                {
                    bundle_path = anc.to_path_buf();
                    break;
                }
            }
            Self::MacOsAppBundle {
                app_bundle_path: bundle_path,
                exe_name,
                arch,
            }
        }
        #[cfg(all(unix, not(target_os = "macos")))]
        {
            if let Some(appimg) = std::env::var_os("APPIMAGE") {
                let p = PathBuf::from(appimg);
                if !p.as_os_str().is_empty() {
                    return Self::LinuxAppImage {
                        appimage_path: p,
                        arch,
                    };
                }
            }
            Self::LinuxStandalone {
                install_dir,
                exe_name,
                arch,
            }
        }
    }

    pub fn display_label(&self) -> String {
        match self {
            Self::WindowsPortable { arch, .. } => format!("Windows Portable ({})", arch),
            Self::LinuxAppImage { arch, .. } => format!("Linux AppImage ({})", arch),
            Self::LinuxStandalone { arch, .. } => format!("Linux ({})", arch),
            Self::MacOsAppBundle { arch, .. } => {
                if arch == "aarch64" || arch == "arm64" {
                    "macOS Apple Silicon (ARM64)".to_string()
                } else {
                    format!("macOS ({})", arch)
                }
            }
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
pub struct ReleaseAsset {
    pub name: String,
    pub browser_download_url: String,
    #[serde(default)]
    pub size: u64,
}

#[derive(Debug, Clone, Deserialize)]
pub struct GitHubRelease {
    pub tag_name: String,
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub body: String,
    #[serde(default)]
    pub html_url: String,
    #[serde(default)]
    pub prerelease: bool,
    #[serde(default)]
    pub draft: bool,
    #[serde(default)]
    pub assets: Vec<ReleaseAsset>,
}

#[derive(Debug, Clone)]
pub struct ReleaseUpdateInfo {
    pub current_version: String,
    pub latest_version: String,
    pub release_title: String,
    pub release_notes: String,
    pub html_url: String,
    pub distribution: DistributionKind,
    pub matched_asset: Option<ReleaseAsset>,
}

#[derive(Debug, Clone)]
pub enum UpdaterPhase {
    Idle,
    Checking,
    UpToDate {
        latest_version: String,
    },
    UpdateAvailable(ReleaseUpdateInfo),
    Downloading {
        info: ReleaseUpdateInfo,
        downloaded_bytes: u64,
        total_bytes: u64,
    },
    Extracting {
        info: ReleaseUpdateInfo,
    },
    InstallingAndRestarting {
        info: ReleaseUpdateInfo,
    },
    Error {
        message: String,
        fallback_url: String,
    },
}

#[derive(Debug, Clone)]
pub struct UpdaterSnapshot {
    pub phase: UpdaterPhase,
    pub last_checked_ok: bool,
    pub should_request_app_close: bool,
}

impl Default for UpdaterSnapshot {
    fn default() -> Self {
        Self {
            phase: UpdaterPhase::Idle,
            last_checked_ok: false,
            should_request_app_close: false,
        }
    }
}

#[derive(Clone)]
pub struct UpdaterController {
    state: Arc<Mutex<UpdaterSnapshot>>,
    in_flight: Arc<AtomicBool>,
}

impl Default for UpdaterController {
    fn default() -> Self {
        Self {
            state: Arc::new(Mutex::new(UpdaterSnapshot::default())),
            in_flight: Arc::new(AtomicBool::new(false)),
        }
    }
}

impl UpdaterController {
    pub fn snapshot(&self) -> UpdaterSnapshot {
        self.state
            .lock()
            .map(|g| g.clone())
            .unwrap_or_default()
    }

    pub fn update_available_info(&self) -> Option<ReleaseUpdateInfo> {
        match self.snapshot().phase {
            UpdaterPhase::UpdateAvailable(info)
            | UpdaterPhase::Downloading { info, .. }
            | UpdaterPhase::Extracting { info }
            | UpdaterPhase::InstallingAndRestarting { info } => Some(info),
            _ => None,
        }
    }

    /// Comprueba en segundo plano si existe una versión más reciente en GitHub Releases.
    /// Con `silent_errors = true` (arranque automático) no muestra errores si el equipo está offline.
    pub fn check_in_background(&self, silent_errors: bool) {
        if self
            .in_flight
            .compare_exchange(false, true, Ordering::SeqCst, Ordering::SeqCst)
            .is_err()
        {
            return;
        }
        if !silent_errors {
            if let Ok(mut st) = self.state.lock() {
                st.phase = UpdaterPhase::Checking;
            }
        }
        let state = Arc::clone(&self.state);
        let in_flight = Arc::clone(&self.in_flight);
        std::thread::spawn(move || {
            let dist = DistributionKind::detect_current();
            let res = check_for_updates_sync(CURRENT_APP_VERSION, &dist);
            if let Ok(mut st) = state.lock() {
                match res {
                    Ok(Some(info)) => {
                        st.phase = UpdaterPhase::UpdateAvailable(info);
                        st.last_checked_ok = true;
                    }
                    Ok(None) => {
                        st.phase = UpdaterPhase::UpToDate {
                            latest_version: CURRENT_APP_VERSION.to_string(),
                        };
                        st.last_checked_ok = true;
                    }
                    Err(e) => {
                        if silent_errors {
                            if matches!(st.phase, UpdaterPhase::Checking) {
                                st.phase = UpdaterPhase::Idle;
                            }
                        } else {
                            st.phase = UpdaterPhase::Error {
                                message: e,
                                fallback_url: GITHUB_RELEASES_PAGE_URL.to_string(),
                            };
                        }
                    }
                }
            }
            in_flight.store(false, Ordering::SeqCst);
        });
    }

    /// Inicia la descarga, extracción, preservación de datos y reinicio automático en segundo plano.
    /// El llamador debe haber guardado el trabajo en curso antes de invocar este método.
    pub fn start_update_in_background(&self, info: ReleaseUpdateInfo) {
        if self
            .in_flight
            .compare_exchange(false, true, Ordering::SeqCst, Ordering::SeqCst)
            .is_err()
        {
            return;
        }
        let total = info
            .matched_asset
            .as_ref()
            .map(|a| a.size)
            .unwrap_or(0);
        if let Ok(mut st) = self.state.lock() {
            st.phase = UpdaterPhase::Downloading {
                info: info.clone(),
                downloaded_bytes: 0,
                total_bytes: total,
            };
        }
        let state = Arc::clone(&self.state);
        let in_flight = Arc::clone(&self.in_flight);
        std::thread::spawn(move || {
            let outcome = execute_download_and_install(&info, &state);
            if let Ok(mut st) = state.lock() {
                match outcome {
                    Ok(()) => {
                        st.phase = UpdaterPhase::InstallingAndRestarting { info: info.clone() };
                        st.should_request_app_close = true;
                    }
                    Err(err_msg) => {
                        st.phase = UpdaterPhase::Error {
                            message: err_msg,
                            fallback_url: if info.html_url.is_empty() {
                                GITHUB_RELEASES_PAGE_URL.to_string()
                            } else {
                                info.html_url.clone()
                            },
                        };
                    }
                }
            }
            in_flight.store(false, Ordering::SeqCst);
        });
    }
}

// ============================================================================
// 1. Comparación de versiones SemVer y selección exacta del paquete por SO/arch
// ============================================================================

/// Extrae una tupla `(major, minor, patch)` desde etiquetas como `"0.6.5"`, `"v0.6.6"` o `"Release 1.2.0"`.
pub fn parse_semver(raw: &str) -> Option<(u32, u32, u32)> {
    let mut nums = Vec::new();
    let mut cur = String::new();
    let mut started = false;
    for ch in raw.chars() {
        if ch.is_ascii_digit() {
            started = true;
            cur.push(ch);
        } else if ch == '.' && started {
            if !cur.is_empty() {
                nums.push(cur.parse::<u32>().ok()?);
                cur.clear();
            }
        } else if started {
            break;
        }
    }
    if !cur.is_empty() {
        nums.push(cur.parse::<u32>().ok()?);
    }
    if nums.len() < 2 {
        return None;
    }
    Some((nums[0], nums[1], nums.get(2).copied().unwrap_or(0)))
}

/// Devuelve `true` si `remote_tag` representa una versión estrictamente mayor que `local_ver`.
pub fn is_newer_version(local_ver: &str, remote_tag: &str) -> bool {
    match (parse_semver(local_ver), parse_semver(remote_tag)) {
        (Some(l), Some(r)) => r > l,
        _ => false,
    }
}

/// Selecciona automáticamente el asset de GitHub Releases que coincide con el sistema operativo,
/// arquitectura y formato (Portable Windows `.zip`/`.7z`, Linux `.AppImage`, macOS ARM64 `.zip`/`.dmg`/`.tar.gz`).
pub fn select_matching_asset(
    assets: &[ReleaseAsset],
    dist: &DistributionKind,
) -> Option<ReleaseAsset> {
    let mut best: Option<(i32, &ReleaseAsset)> = None;

    for asset in assets {
        let name = asset.name.to_ascii_lowercase();
        if name.ends_with(".sha256")
            || name.ends_with(".txt")
            || name.ends_with(".sig")
            || name.ends_with(".asc")
        {
            continue;
        }

        let is_appimage = name.ends_with(".appimage");
        let is_dmg = name.ends_with(".dmg");
        let is_zip = name.ends_with(".zip");
        let is_7z = name.ends_with(".7z");
        let is_targz = name.ends_with(".tar.gz") || name.ends_with(".tgz");
        let is_exe = name.ends_with(".exe");

        let mentions_mac = name.contains("macos")
            || name.contains("darwin")
            || name.contains("apple")
            || name.contains("osx")
            || name.contains("-mac")
            || name.contains("_mac")
            || is_dmg;
        let mentions_linux = name.contains("linux") || is_appimage;
        let mentions_win = name.contains("win") || name.contains("portable") || is_exe;
        let mentions_arm64 = name.contains("arm64")
            || name.contains("aarch64")
            || name.contains("apple-silicon")
            || name.contains("applesilicon")
            || name.contains("m1");
        let mentions_x64 = name.contains("x86_64") || name.contains("amd64") || name.contains("x64");

        let score: i32 = match dist {
            DistributionKind::WindowsPortable { arch, .. } => {
                if is_appimage || is_dmg || mentions_mac || mentions_linux {
                    -100
                } else if is_zip || is_7z {
                    let mut s = 50;
                    if mentions_win {
                        s += 30;
                    }
                    if name.contains("portable") {
                        s += 25;
                    }
                    if is_zip {
                        s += 5; // Preferir .zip si existen ambos .zip y .7z, pero soporta .7z al 100%
                    }
                    if arch == "aarch64" && mentions_arm64 {
                        s += 20;
                    } else if arch == "x86_64" && !mentions_arm64 {
                        s += 10;
                    }
                    s
                } else if is_exe {
                    20
                } else {
                    -100
                }
            }
            DistributionKind::LinuxAppImage { arch, .. } => {
                if !is_appimage {
                    -100
                } else {
                    let mut s = 80;
                    if arch == "x86_64" && (mentions_x64 || !mentions_arm64) {
                        s += 25;
                    } else if arch == "aarch64" && mentions_arm64 {
                        s += 25;
                    } else if (arch == "x86_64" && mentions_arm64)
                        || (arch == "aarch64" && mentions_x64)
                    {
                        s -= 150;
                    }
                    s
                }
            }
            DistributionKind::LinuxStandalone { arch, .. } => {
                if mentions_mac || is_dmg || is_exe || name.contains("portable_usb") {
                    -100
                } else if is_appimage || (mentions_linux && (is_targz || is_zip)) {
                    let mut s = if is_appimage { 60 } else { 70 };
                    if arch == "x86_64" && mentions_arm64 {
                        s -= 150;
                    } else if arch == "aarch64" && mentions_x64 {
                        s -= 150;
                    }
                    s
                } else {
                    -100
                }
            }
            DistributionKind::MacOsAppBundle { arch, .. } => {
                if is_appimage || is_exe || is_7z || mentions_linux || name.contains("portable_usb") {
                    -100
                } else if mentions_mac && (is_zip || is_targz || is_dmg) {
                    let mut s = 60;
                    if is_zip {
                        s += 15; // .zip se extrae en Rust puro sin montar volumen
                    } else if is_targz {
                        s += 12;
                    } else if is_dmg {
                        s += 8;
                    }
                    let want_arm = arch == "aarch64" || arch == "arm64";
                    if want_arm {
                        if mentions_arm64 || name.contains("universal") {
                            s += 35;
                        } else if mentions_x64 {
                            s -= 150;
                        }
                    } else if mentions_x64 || name.contains("universal") {
                        s += 35;
                    } else if mentions_arm64 {
                        s -= 150;
                    }
                    s
                } else {
                    -100
                }
            }
        };

        if score > 0 {
            if best.map(|(bs, _)| score > bs).unwrap_or(true) {
                best = Some((score, asset));
            }
        }
    }

    best.map(|(_, a)| a.clone())
}

// ============================================================================
// 2. Consulta HTTP a GitHub API y descarga con progreso
// ============================================================================

fn http_get_text(url: &str) -> Result<String, String> {
    let ua = format!("Apex-DentalCraft/{}", CURRENT_APP_VERSION);
    #[cfg(target_os = "windows")]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        let curl_res = Command::new("curl.exe")
            .args([
                "-L",
                "-sS",
                "--fail",
                "--connect-timeout",
                "10",
                "--max-time",
                "20",
                "-H",
                &format!("User-Agent: {}", ua),
                "-H",
                "Accept: application/vnd.github+json",
                url,
            ])
            .creation_flags(CREATE_NO_WINDOW)
            .output();
        if let Ok(out) = curl_res {
            if out.status.success() {
                return Ok(String::from_utf8_lossy(&out.stdout).to_string());
            }
        }
        // Respaldo PowerShell si curl.exe no está disponible
        let ps_cmd = format!(
            "[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12; \
             (Invoke-WebRequest -UseBasicParsing -TimeoutSec 20 -Headers @{{'User-Agent'='{0}';'Accept'='application/vnd.github+json'}} -Uri '{1}').Content",
            ua, url
        );
        let out = Command::new("powershell.exe")
            .args(["-NoProfile", "-ExecutionPolicy", "Bypass", "-Command", &ps_cmd])
            .creation_flags(CREATE_NO_WINDOW)
            .output()
            .map_err(|e| format!("No se pudo consultar actualizaciones: {}", e))?;
        if out.status.success() {
            Ok(String::from_utf8_lossy(&out.stdout).to_string())
        } else {
            Err("Sin conexión con GitHub Releases.".to_string())
        }
    }
    #[cfg(not(target_os = "windows"))]
    {
        let out = Command::new("curl")
            .args([
                "-L",
                "-sS",
                "--fail",
                "--connect-timeout",
                "10",
                "--max-time",
                "20",
                "-H",
                &format!("User-Agent: {}", ua),
                "-H",
                "Accept: application/vnd.github+json",
                url,
            ])
            .output()
            .map_err(|e| format!("No se pudo ejecutar curl: {}", e))?;
        if out.status.success() {
            Ok(String::from_utf8_lossy(&out.stdout).to_string())
        } else {
            Err("Sin conexión con GitHub Releases.".to_string())
        }
    }
}

pub fn check_for_updates_sync(
    current_version: &str,
    dist: &DistributionKind,
) -> Result<Option<ReleaseUpdateInfo>, String> {
    let release: GitHubRelease = match http_get_text(GITHUB_RELEASES_API_LATEST)
        .and_then(|txt| serde_json::from_str::<GitHubRelease>(&txt).map_err(|e| e.to_string()))
    {
        Ok(r) if !r.draft => r,
        _ => {
            let txt = http_get_text(GITHUB_RELEASES_API_LIST)?;
            let list: Vec<GitHubRelease> =
                serde_json::from_str(&txt).map_err(|e| format!("JSON inválido de GitHub: {}", e))?;
            list.into_iter()
                .find(|r| !r.draft)
                .ok_or_else(|| "No hay lanzamientos publicados en GitHub.".to_string())?
        }
    };

    if !is_newer_version(current_version, &release.tag_name) {
        return Ok(None);
    }

    let matched_asset = select_matching_asset(&release.assets, dist);
    Ok(Some(ReleaseUpdateInfo {
        current_version: current_version.to_string(),
        latest_version: release.tag_name.trim_start_matches(['v', 'V']).to_string(),
        release_title: if release.name.trim().is_empty() {
            format!("Apex DentalCraft {}", release.tag_name)
        } else {
            release.name
        },
        release_notes: release.body,
        html_url: release.html_url,
        distribution: dist.clone(),
        matched_asset,
    }))
}

fn download_file_with_progress(
    url: &str,
    dest: &Path,
    expected_total: u64,
    info: &ReleaseUpdateInfo,
    state: &Arc<Mutex<UpdaterSnapshot>>,
) -> Result<(), String> {
    let ua = format!("Apex-DentalCraft/{}", CURRENT_APP_VERSION);
    let done_flag = Arc::new(AtomicBool::new(false));

    // Hilo monitor ligero que reporta progreso real en bytes cada 80 ms
    let watch_done = Arc::clone(&done_flag);
    let watch_dest = dest.to_path_buf();
    let watch_state = Arc::clone(state);
    let watch_info = info.clone();
    let watcher = std::thread::spawn(move || {
        while !watch_done.load(Ordering::Relaxed) {
            let bytes = fs::metadata(&watch_dest).map(|m| m.len()).unwrap_or(0);
            if let Ok(mut st) = watch_state.lock() {
                st.phase = UpdaterPhase::Downloading {
                    info: watch_info.clone(),
                    downloaded_bytes: bytes,
                    total_bytes: expected_total.max(bytes),
                };
            }
            std::thread::sleep(Duration::from_millis(80));
        }
    });

    let status_res: Result<(), String> = (|| {
        #[cfg(target_os = "windows")]
        {
            use std::os::windows::process::CommandExt;
            const CREATE_NO_WINDOW: u32 = 0x0800_0000;
            let dest_str = dest.to_string_lossy().to_string();
            let curl_out = Command::new("curl.exe")
                .args([
                    "-L",
                    "-sS",
                    "--fail",
                    "--retry",
                    "2",
                    "--connect-timeout",
                    "15",
                    "--max-time",
                    "600",
                    "-H",
                    &format!("User-Agent: {}", ua),
                    "-o",
                    &dest_str,
                    url,
                ])
                .creation_flags(CREATE_NO_WINDOW)
                .output();
            if let Ok(o) = curl_out {
                if o.status.success() {
                    return Ok(());
                }
            }
            let ps_cmd = format!(
                "[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12; \
                 Invoke-WebRequest -UseBasicParsing -TimeoutSec 600 -Headers @{{'User-Agent'='{0}'}} -Uri '{1}' -OutFile '{2}'",
                ua,
                url,
                dest_str.replace('\'', "''")
            );
            let ps_out = Command::new("powershell.exe")
                .args(["-NoProfile", "-ExecutionPolicy", "Bypass", "-Command", &ps_cmd])
                .creation_flags(CREATE_NO_WINDOW)
                .output()
                .map_err(|e| format!("Error iniciando descarga: {}", e))?;
            if ps_out.status.success() {
                Ok(())
            } else {
                Err(format!(
                    "Error descargando actualización: {}",
                    String::from_utf8_lossy(&ps_out.stderr).trim()
                ))
            }
        }
        #[cfg(not(target_os = "windows"))]
        {
            let dest_str = dest.to_string_lossy().to_string();
            let out = Command::new("curl")
                .args([
                    "-L",
                    "-sS",
                    "--fail",
                    "--retry",
                    "2",
                    "--connect-timeout",
                    "15",
                    "--max-time",
                    "600",
                    "-H",
                    &format!("User-Agent: {}", ua),
                    "-o",
                    &dest_str,
                    url,
                ])
                .output()
                .map_err(|e| format!("Error ejecutando curl: {}", e))?;
            if out.status.success() {
                Ok(())
            } else {
                Err(format!(
                    "Error descargando actualización: {}",
                    String::from_utf8_lossy(&out.stderr).trim()
                ))
            }
        }
    })();

    done_flag.store(true, Ordering::Relaxed);
    let _ = watcher.join();
    status_res
}

// ============================================================================
// 3. Extracción segura en Rust puro (.zip y .7z) + limpieza y preservación de datos
// ============================================================================

/// Extrae un archivo `.zip` en `out_dir` con protección contra path traversal (zip-slip).
pub fn extract_zip_archive(archive_path: &Path, out_dir: &Path) -> Result<(), String> {
    let file = fs::File::open(archive_path).map_err(|e| format!("No se pudo abrir ZIP: {}", e))?;
    let mut zip =
        zip::ZipArchive::new(file).map_err(|e| format!("Archivo ZIP inválido: {}", e))?;
    fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;

    for i in 0..zip.len() {
        let mut entry = zip.by_index(i).map_err(|e| e.to_string())?;
        let Some(rel_path) = entry.enclosed_name().map(|p| p.to_path_buf()) else {
            continue;
        };
        let target = out_dir.join(&rel_path);
        if entry.is_dir() {
            fs::create_dir_all(&target).map_err(|e| e.to_string())?;
        } else {
            if let Some(parent) = target.parent() {
                fs::create_dir_all(parent).map_err(|e| e.to_string())?;
            }
            let mut out_f = fs::File::create(&target).map_err(|e| e.to_string())?;
            std::io::copy(&mut entry, &mut out_f).map_err(|e| e.to_string())?;
            #[cfg(unix)]
            if let Some(mode) = entry.unix_mode() {
                use std::os::unix::fs::PermissionsExt;
                let _ = fs::set_permissions(&target, fs::Permissions::from_mode(mode));
            }
        }
    }
    Ok(())
}

/// Extrae un archivo `.7z` en `out_dir` usando `sevenz-rust` puro en Rust (con respaldo `tar`).
pub fn extract_7z_archive(archive_path: &Path, out_dir: &Path) -> Result<(), String> {
    fs::create_dir_all(out_dir).map_err(|e| e.to_string())?;
    if sevenz_rust::decompress_file(archive_path, out_dir).is_ok() {
        return Ok(());
    }
    // Respaldo con tar del sistema (Windows 11 bsdtar soporta .7z nativamente)
    let out = Command::new("tar")
        .args([
            "-xf",
            &archive_path.to_string_lossy(),
            "-C",
            &out_dir.to_string_lossy(),
        ])
        .output()
        .map_err(|e| format!("No se pudo extraer archivo .7z: {}", e))?;
    if out.status.success() {
        Ok(())
    } else {
        Err(format!(
            "Error extrayendo paquete .7z: {}",
            String::from_utf8_lossy(&out.stderr).trim()
        ))
    }
}

/// Desenvuelve una carpeta raíz única (p. ej. `ApexDentalCraft_Portable_USB/`) y elimina
/// carpetas/archivos innecesarios para no sobrescribir nunca `Casos/`, `Librerias/` ni `settings.json`.
pub fn prepare_extracted_payload_dir(extracted_root: &Path) -> PathBuf {
    let mut payload = extracted_root.to_path_buf();

    // Limpiar metadatos de empaquetado (__MACOSX, .DS_Store, Thumbs.db)
    let _ = fs::remove_dir_all(payload.join("__MACOSX"));
    let _ = fs::remove_file(payload.join(".DS_Store"));
    let _ = fs::remove_file(payload.join("Thumbs.db"));

    // Si el archivo comprimido envolvía todo en una única carpeta (y no es un .app), entrar en ella
    if let Ok(entries) = fs::read_dir(&payload) {
        let items: Vec<PathBuf> = entries
            .flatten()
            .map(|e| e.path())
            .filter(|p| {
                p.file_name()
                    .and_then(|s| s.to_str())
                    .map(|n| !n.starts_with('.') && n != "__MACOSX")
                    .unwrap_or(false)
            })
            .collect();
        if items.len() == 1 && items[0].is_dir() {
            let is_app = items[0]
                .extension()
                .and_then(|e| e.to_str())
                .map(|e| e.eq_ignore_ascii_case("app"))
                .unwrap_or(false);
            if !is_app {
                payload = items[0].clone();
            }
        }
    }

    // Nunca sobrescribir carpetas ni archivos de trabajo del usuario
    for protected in ["Casos", "Librerias", "settings.json", "LabCAD_Local"] {
        let p = payload.join(protected);
        if p.is_dir() {
            let _ = fs::remove_dir_all(&p);
        } else if p.is_file() {
            let _ = fs::remove_file(&p);
        }
    }
    payload
}

fn verify_downloaded_magic(path: &Path, asset_name: &str) -> Result<(), String> {
    let meta = fs::metadata(path).map_err(|e| format!("Archivo descargado inaccesible: {}", e))?;
    if meta.len() < 128 * 1024 {
        return Err("El archivo descargado parece incompleto (< 128 KB).".to_string());
    }
    let mut head = [0u8; 8];
    let mut f = fs::File::open(path).map_err(|e| e.to_string())?;
    f.read_exact(&mut head).map_err(|e| e.to_string())?;

    let low = asset_name.to_ascii_lowercase();
    if low.ends_with(".appimage") && &head[..4] != b"\x7fELF" {
        return Err("El archivo AppImage descargado no tiene encabezado ELF válido.".to_string());
    }
    if low.ends_with(".zip") && &head[..2] != b"PK" {
        return Err("El paquete .zip descargado no es un archivo ZIP válido.".to_string());
    }
    if low.ends_with(".7z") && &head[..6] != b"7z\xbc\xaf\x27\x1c" {
        return Err("El paquete .7z descargado no es un archivo 7-Zip válido.".to_string());
    }
    Ok(())
}

fn execute_download_and_install(
    info: &ReleaseUpdateInfo,
    state: &Arc<Mutex<UpdaterSnapshot>>,
) -> Result<(), String> {
    let Some(asset) = info.matched_asset.as_ref() else {
        return Err(format!(
            "{} ({}).",
            tr(
                "No se encontró un paquete compatible en GitHub Releases para",
                "No matching package was found in GitHub Releases for",
                "Nenhum pacote compatível foi encontrado no GitHub Releases para",
            ),
            info.distribution.display_label()
        ));
    };

    let pid = std::process::id();
    let stage_dir = std::env::temp_dir().join(format!("apex_dentalcraft_update_{}", pid));
    let _ = fs::remove_dir_all(&stage_dir);
    fs::create_dir_all(&stage_dir).map_err(|e| format!("No se pudo crear carpeta temporal: {}", e))?;

    let safe_asset_name: String = asset
        .name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '.' | '-' | '_') {
                c
            } else {
                '_'
            }
        })
        .collect();
    let downloaded_path = stage_dir.join(&safe_asset_name);

    // 1. Descargar paquete con barra de progreso en vivo
    download_file_with_progress(
        &asset.browser_download_url,
        &downloaded_path,
        asset.size,
        info,
        state,
    )?;
    verify_downloaded_magic(&downloaded_path, &asset.name)?;

    if let Ok(mut st) = state.lock() {
        st.phase = UpdaterPhase::Extracting { info: info.clone() };
    }

    // 2. Aplicar actualización y lanzar script de reemplazo + limpieza + reinicio según distribución
    match &info.distribution {
        DistributionKind::WindowsPortable {
            install_dir,
            exe_name,
            ..
        } => {
            let extracted_dir = stage_dir.join("extracted");
            let low = asset.name.to_ascii_lowercase();
            if low.ends_with(".zip") {
                extract_zip_archive(&downloaded_path, &extracted_dir)?;
            } else if low.ends_with(".7z") {
                extract_7z_archive(&downloaded_path, &extracted_dir)?;
            } else if low.ends_with(".exe") {
                fs::create_dir_all(&extracted_dir).map_err(|e| e.to_string())?;
                fs::copy(&downloaded_path, extracted_dir.join(exe_name))
                    .map_err(|e| e.to_string())?;
            } else {
                return Err(format!("Formato de paquete no soportado en Windows: {}", asset.name));
            }
            let payload_dir = prepare_extracted_payload_dir(&extracted_dir);
            spawn_windows_swap_and_restart(
                pid,
                &stage_dir,
                &payload_dir,
                install_dir,
                exe_name,
            )?;
        }
        DistributionKind::LinuxAppImage { appimage_path, .. } => {
            let staged_new = appimage_path.with_extension("AppImage.new");
            fs::copy(&downloaded_path, &staged_new)
                .map_err(|e| format!("No se pudo preparar nuevo AppImage: {}", e))?;
            #[cfg(unix)]
            {
                use std::os::unix::fs::PermissionsExt;
                let _ = fs::set_permissions(&staged_new, fs::Permissions::from_mode(0o755));
            }
            spawn_linux_appimage_swap_and_restart(pid, &stage_dir, &staged_new, appimage_path)?;
        }
        DistributionKind::LinuxStandalone {
            install_dir,
            exe_name,
            ..
        } => {
            let low = asset.name.to_ascii_lowercase();
            if low.ends_with(".appimage") {
                let target_appimg = install_dir.join(&safe_asset_name);
                fs::copy(&downloaded_path, &target_appimg).map_err(|e| e.to_string())?;
                #[cfg(unix)]
                {
                    use std::os::unix::fs::PermissionsExt;
                    let _ = fs::set_permissions(&target_appimg, fs::Permissions::from_mode(0o755));
                }
                spawn_linux_appimage_swap_and_restart(pid, &stage_dir, &target_appimg, &target_appimg)?;
            } else {
                let extracted_dir = stage_dir.join("extracted");
                if low.ends_with(".zip") {
                    extract_zip_archive(&downloaded_path, &extracted_dir)?;
                } else {
                    fs::create_dir_all(&extracted_dir).map_err(|e| e.to_string())?;
                    let out = Command::new("tar")
                        .args([
                            "-xf",
                            &downloaded_path.to_string_lossy(),
                            "-C",
                            &extracted_dir.to_string_lossy(),
                        ])
                        .output()
                        .map_err(|e| e.to_string())?;
                    if !out.status.success() {
                        return Err("No se pudo extraer el paquete de actualización.".to_string());
                    }
                }
                let payload_dir = prepare_extracted_payload_dir(&extracted_dir);
                spawn_unix_dir_swap_and_restart(pid, &stage_dir, &payload_dir, install_dir, exe_name)?;
            }
        }
        DistributionKind::MacOsAppBundle {
            app_bundle_path,
            exe_name,
            ..
        } => {
            let extracted_dir = stage_dir.join("extracted");
            let low = asset.name.to_ascii_lowercase();
            if low.ends_with(".zip") {
                extract_zip_archive(&downloaded_path, &extracted_dir)?;
            } else if low.ends_with(".tar.gz") || low.ends_with(".tgz") {
                fs::create_dir_all(&extracted_dir).map_err(|e| e.to_string())?;
                let out = Command::new("tar")
                    .args([
                        "-xzf",
                        &downloaded_path.to_string_lossy(),
                        "-C",
                        &extracted_dir.to_string_lossy(),
                    ])
                    .output()
                    .map_err(|e| e.to_string())?;
                if !out.status.success() {
                    return Err("Error extrayendo .tar.gz en macOS.".to_string());
                }
            } else if low.ends_with(".dmg") {
                extract_macos_dmg(&downloaded_path, &extracted_dir)?;
            } else {
                return Err(format!("Formato de paquete no soportado en macOS: {}", asset.name));
            }
            let new_app = find_app_bundle_in_dir(&extracted_dir)
                .ok_or_else(|| "No se encontró el paquete .app dentro de la actualización de macOS.".to_string())?;
            spawn_macos_app_swap_and_restart(pid, &stage_dir, &new_app, app_bundle_path, exe_name)?;
        }
    }

    Ok(())
}

#[allow(dead_code)]
fn find_app_bundle_in_dir(dir: &Path) -> Option<PathBuf> {
    if let Ok(entries) = fs::read_dir(dir) {
        for e in entries.flatten() {
            let p = e.path();
            if p.is_dir() {
                if p.extension()
                    .and_then(|s| s.to_str())
                    .map(|s| s.eq_ignore_ascii_case("app"))
                    .unwrap_or(false)
                {
                    return Some(p);
                }
                if let Some(sub) = find_app_bundle_in_dir(&p) {
                    return Some(sub);
                }
            }
        }
    }
    None
}

#[allow(dead_code)]
fn extract_macos_dmg(dmg_path: &Path, out_dir: &Path) -> Result<(), String> {
    let mount_pt = out_dir.join("_dmg_mount");
    fs::create_dir_all(&mount_pt).map_err(|e| e.to_string())?;
    let attach = Command::new("hdiutil")
        .args([
            "attach",
            "-nobrowse",
            "-readonly",
            "-mountpoint",
            &mount_pt.to_string_lossy(),
            &dmg_path.to_string_lossy(),
        ])
        .output()
        .map_err(|e| format!("No se pudo montar DMG: {}", e))?;
    if !attach.status.success() {
        return Err("No se pudo montar la imagen .dmg descargada.".to_string());
    }
    let copy_res = (|| {
        let app = find_app_bundle_in_dir(&mount_pt)
            .ok_or_else(|| "La imagen .dmg no contiene una aplicación .app.".to_string())?;
        let app_name = app
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("ApexDentalCraft.app");
        let dst = out_dir.join(app_name);
        let cp = Command::new("ditto")
            .args([app.as_os_str(), dst.as_os_str()])
            .output()
            .map_err(|e| e.to_string())?;
        if !cp.status.success() {
            return Err("Error copiando aplicación desde DMG.".to_string());
        }
        Ok(())
    })();
    let _ = Command::new("hdiutil")
        .args(["detach", &mount_pt.to_string_lossy(), "-force"])
        .output();
    let _ = fs::remove_dir_all(&mount_pt);
    copy_res
}

fn spawn_windows_swap_and_restart(
    pid: u32,
    stage_dir: &Path,
    payload_dir: &Path,
    install_dir: &Path,
    exe_name: &str,
) -> Result<(), String> {
    #[cfg(target_os = "windows")]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        const DETACHED_PROCESS: u32 = 0x0000_0008;

        let script_path = stage_dir.join("apply_apex_update.ps1");
        let esc = |p: &Path| p.to_string_lossy().replace('\'', "''");
        let relaunch_exe = install_dir.join(exe_name);

        let ps = format!(
            r#"$ErrorActionPreference = 'SilentlyContinue'
$oldPid = {pid}
for ($i = 0; $i -lt 60; $i++) {{
    if (-not (Get-Process -Id $oldPid -ErrorAction SilentlyContinue)) {{ break }}
    Start-Sleep -Milliseconds 250
}}
Start-Sleep -Milliseconds 350

$src = '{src}'
$dst = '{dst}'
$stage = '{stage}'
$protected = @('Casos', 'Librerias', 'settings.json', 'LabCAD_Local')

Get-ChildItem -Path $src -Force | ForEach-Object {{
    if ($protected -contains $_.Name) {{ return }}
    $target = Join-Path $dst $_.Name
    if ($_.PSIsContainer) {{
        if (-not (Test-Path $target)) {{ New-Item -ItemType Directory -Path $target -Force | Out-Null }}
        Copy-Item -Path (Join-Path $_.FullName '*') -Destination $target -Recurse -Force
    }} else {{
        for ($retry = 0; $retry -lt 12; $retry++) {{
            try {{
                Copy-Item -Path $_.FullName -Destination $target -Force -ErrorAction Stop
                break
            }} catch {{
                Start-Sleep -Milliseconds 300
            }}
        }}
    }}
}}

# Limpiar residuos temporales antiguos en el directorio de instalación
Get-ChildItem -Path $dst -Filter '*.old' -File | Remove-Item -Force
Get-ChildItem -Path $dst -Filter '*.tmp' -File | Remove-Item -Force

# Relanzar la versión recién actualizada
$exe = '{exe}'
if (Test-Path $exe) {{
    Start-Process -FilePath $exe -WorkingDirectory $dst
}}

# Eliminar el paquete descargado y toda la carpeta temporal
Start-Sleep -Milliseconds 500
Remove-Item -Path $stage -Recurse -Force
"#,
            pid = pid,
            src = esc(payload_dir),
            dst = esc(install_dir),
            stage = esc(stage_dir),
            exe = esc(&relaunch_exe),
        );
        fs::write(&script_path, ps).map_err(|e| format!("No se pudo crear script actualizador: {}", e))?;

        Command::new("powershell.exe")
            .args([
                "-NoProfile",
                "-ExecutionPolicy",
                "Bypass",
                "-WindowStyle",
                "Hidden",
                "-File",
                &script_path.to_string_lossy(),
            ])
            .creation_flags(CREATE_NO_WINDOW | DETACHED_PROCESS)
            .spawn()
            .map_err(|e| format!("No se pudo iniciar el proceso actualizador: {}", e))?;
        Ok(())
    }
    #[cfg(not(target_os = "windows"))]
    {
        let _ = (pid, stage_dir, payload_dir, install_dir, exe_name);
        Err("Actualizador Windows solo disponible en Windows.".to_string())
    }
}

#[allow(dead_code)]
fn shell_quote(s: &str) -> String {
    format!("'{}'", s.replace('\'', "'\\''"))
}

fn spawn_linux_appimage_swap_and_restart(
    pid: u32,
    stage_dir: &Path,
    new_appimage: &Path,
    target_appimage: &Path,
) -> Result<(), String> {
    let script = format!(
        "#!/bin/sh\n\
         i=0\n\
         while kill -0 {pid} 2>/dev/null && [ $i -lt 60 ]; do sleep 0.25; i=$((i+1)); done\n\
         sleep 0.3\n\
         if [ {new_p} != {dst_p} ]; then mv -f {new_p} {dst_p}; fi\n\
         chmod 0755 {dst_p}\n\
         rm -rf {stage}\n\
         nohup {dst_p} >/dev/null 2>&1 &\n",
        pid = pid,
        new_p = shell_quote(&new_appimage.to_string_lossy()),
        dst_p = shell_quote(&target_appimage.to_string_lossy()),
        stage = shell_quote(&stage_dir.to_string_lossy()),
    );
    let script_path = stage_dir.join("apply_apex_update.sh");
    fs::write(&script_path, script).map_err(|e| e.to_string())?;
    Command::new("/bin/sh")
        .arg(&script_path)
        .spawn()
        .map_err(|e| format!("No se pudo lanzar actualizador AppImage: {}", e))?;
    Ok(())
}

fn spawn_unix_dir_swap_and_restart(
    pid: u32,
    stage_dir: &Path,
    payload_dir: &Path,
    install_dir: &Path,
    exe_name: &str,
) -> Result<(), String> {
    let relaunch = install_dir.join(exe_name);
    let script = format!(
        "#!/bin/sh\n\
         i=0\n\
         while kill -0 {pid} 2>/dev/null && [ $i -lt 60 ]; do sleep 0.25; i=$((i+1)); done\n\
         sleep 0.3\n\
         cp -rf {src}/. {dst}/\n\
         chmod 0755 {exe} 2>/dev/null || true\n\
         rm -rf {stage}\n\
         nohup {exe} >/dev/null 2>&1 &\n",
        pid = pid,
        src = shell_quote(&payload_dir.to_string_lossy()),
        dst = shell_quote(&install_dir.to_string_lossy()),
        exe = shell_quote(&relaunch.to_string_lossy()),
        stage = shell_quote(&stage_dir.to_string_lossy()),
    );
    let script_path = stage_dir.join("apply_apex_update.sh");
    fs::write(&script_path, script).map_err(|e| e.to_string())?;
    Command::new("/bin/sh")
        .arg(&script_path)
        .spawn()
        .map_err(|e| format!("No se pudo lanzar actualizador Unix: {}", e))?;
    Ok(())
}

fn spawn_macos_app_swap_and_restart(
    pid: u32,
    stage_dir: &Path,
    new_app_bundle: &Path,
    target_app_bundle: &Path,
    exe_name: &str,
) -> Result<(), String> {
    let is_bundle = target_app_bundle
        .extension()
        .and_then(|e| e.to_str())
        .map(|e| e.eq_ignore_ascii_case("app"))
        .unwrap_or(false);

    let script = if is_bundle {
        let backup = target_app_bundle.with_extension("app.old");
        format!(
            "#!/bin/sh\n\
             i=0\n\
             while kill -0 {pid} 2>/dev/null && [ $i -lt 60 ]; do sleep 0.25; i=$((i+1)); done\n\
             sleep 0.4\n\
             rm -rf {bak}\n\
             mv {dst} {bak} && mv {src} {dst} && rm -rf {bak}\n\
             xattr -dr com.apple.quarantine {dst} 2>/dev/null || true\n\
             rm -rf {stage}\n\
             open -n {dst}\n",
            pid = pid,
            src = shell_quote(&new_app_bundle.to_string_lossy()),
            dst = shell_quote(&target_app_bundle.to_string_lossy()),
            bak = shell_quote(&backup.to_string_lossy()),
            stage = shell_quote(&stage_dir.to_string_lossy()),
        )
    } else {
        // Caso binario suelto fuera de un bundle .app
        let new_bin = new_app_bundle.join("Contents").join("MacOS").join(exe_name);
        let dst_bin = target_app_bundle.join(exe_name);
        format!(
            "#!/bin/sh\n\
             i=0\n\
             while kill -0 {pid} 2>/dev/null && [ $i -lt 60 ]; do sleep 0.25; i=$((i+1)); done\n\
             sleep 0.4\n\
             cp -f {src} {dst}\n\
             chmod 0755 {dst}\n\
             rm -rf {stage}\n\
             nohup {dst} >/dev/null 2>&1 &\n",
            pid = pid,
            src = shell_quote(&new_bin.to_string_lossy()),
            dst = shell_quote(&dst_bin.to_string_lossy()),
            stage = shell_quote(&stage_dir.to_string_lossy()),
        )
    };

    let script_path = stage_dir.join("apply_apex_update.sh");
    fs::write(&script_path, script).map_err(|e| e.to_string())?;
    Command::new("/bin/sh")
        .arg(&script_path)
        .spawn()
        .map_err(|e| format!("No se pudo lanzar actualizador macOS: {}", e))?;
    Ok(())
}

/// Comprueba si un camino relativo es seguro (sin `..`).
#[allow(dead_code)]
fn is_safe_rel_path(p: &Path) -> bool {
    !p.components()
        .any(|c| matches!(c, Component::ParentDir | Component::RootDir | Component::Prefix(_)))
}
