#!/usr/bin/env bash
# ==============================================================================
# Apex DentalCraft — Generador nativo de AppImage (Linux x86_64)
# Uso desde Linux:
#   chmod +x scripts/build_appimage.sh
#   ./scripts/build_appimage.sh
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CRATE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
REPO_ROOT="$(cd "${CRATE_DIR}/.." && pwd)"
VERSION="${APEX_VERSION:-0.6.2}"
ARCH="x86_64"
BUILD_DIR="${CRATE_DIR}/target/appimage_build"
APPDIR="${BUILD_DIR}/ApexDentalCraft.AppDir"
OUT_APPIMAGE="${REPO_ROOT}/ApexDentalCraft-${VERSION}-${ARCH}.AppImage"

echo "=== [1/4] Compilando Apex DentalCraft + Apex 3D Viewer + Thumbnailer (release) ==="
cargo build --release --manifest-path "${CRATE_DIR}/Cargo.toml" --bins
cargo build --release --manifest-path "${CRATE_DIR}/thumb-shell-ext/Cargo.toml" --bin apex-3d-thumb

echo "=== [2/4] Estructurando AppDir (${APPDIR}) ==="
rm -rf "${APPDIR}"
mkdir -p "${APPDIR}/usr/bin"
mkdir -p "${APPDIR}/usr/share/applications"
mkdir -p "${APPDIR}/usr/share/icons/hicolor/256x256/apps"
mkdir -p "${APPDIR}/usr/share/apex-dentalcraft/libraries"

cp "${CRATE_DIR}/target/release/apex-dentalcraft" "${APPDIR}/usr/bin/apex-dentalcraft"
cp "${CRATE_DIR}/target/release/apex-3d-viewer"  "${APPDIR}/usr/bin/apex-3d-viewer"
cp "${CRATE_DIR}/thumb-shell-ext/target/release/apex-3d-thumb" "${APPDIR}/usr/bin/apex-3d-thumb"
chmod 0755 "${APPDIR}/usr/bin/apex-dentalcraft" "${APPDIR}/usr/bin/apex-3d-viewer" "${APPDIR}/usr/bin/apex-3d-thumb"

cp "${CRATE_DIR}/assets/apex_dentalcraft.png" "${APPDIR}/apex-dentalcraft.png"
cp "${CRATE_DIR}/assets/apex_dentalcraft.png" "${APPDIR}/usr/share/icons/hicolor/256x256/apps/apex-dentalcraft.png"
ln -sf "apex-dentalcraft.png" "${APPDIR}/.DirIcon"

# Copiar librerías anatómicas incluidas si existen
if [ -d "${REPO_ROOT}/ApexDentalCraft_Portable_USB/libraries" ]; then
    cp -r "${REPO_ROOT}/ApexDentalCraft_Portable_USB/libraries/"* "${APPDIR}/usr/share/apex-dentalcraft/libraries/"
elif [ -d "${REPO_ROOT}/libraries" ]; then
    cp -r "${REPO_ROOT}/libraries/"* "${APPDIR}/usr/share/apex-dentalcraft/libraries/"
fi

cat > "${APPDIR}/apex-dentalcraft.desktop" << 'EOF'
[Desktop Entry]
Type=Application
Name=Apex DentalCraft
GenericName=Dental CAD/CAM Suite
Comment=Suite CAD/CAM Dental y Visor 3D (STL / OBJ / PLY / APEXSCENE)
Exec=apex-dentalcraft %F
Icon=apex-dentalcraft
Terminal=false
Categories=Graphics;3DGraphics;Science;MedicalSoftware;
MimeType=model/stl;application/sla;model/ply;application/x-ply;model/obj;
StartupWMClass=Apex DentalCraft
EOF
cp "${APPDIR}/apex-dentalcraft.desktop" "${APPDIR}/usr/share/applications/apex-dentalcraft.desktop"

cat > "${APPDIR}/AppRun" << 'EOF'
#!/bin/sh
HERE="$(dirname "$(readlink -f "${0}")")"
export APPDIR="${HERE}"
export PATH="${HERE}/usr/bin:${PATH}"

# Permitir generar miniaturas 3D FreeDesktop pasando --thumbnailer
if [ "${1:-}" = "--thumbnailer" ]; then
    shift
    exec "${HERE}/usr/bin/apex-3d-thumb" "$@"
fi

# Permitir lanzar directamente el Visor 3D independiente pasando --viewer
if [ "${1:-}" = "--viewer" ]; then
    shift
    exec "${HERE}/usr/bin/apex-3d-viewer" "$@"
fi

exec "${HERE}/usr/bin/apex-dentalcraft" "$@"
EOF
chmod 0755 "${APPDIR}/AppRun"

echo "=== [3/4] Descargando appimagetool si no está presente ==="
mkdir -p "${BUILD_DIR}"
APPIMAGETOOL="${BUILD_DIR}/appimagetool-${ARCH}.AppImage"
if [ ! -x "${APPIMAGETOOL}" ]; then
    curl -fsSL "https://github.com/AppImage/appimagetool/releases/download/continuous/appimagetool-${ARCH}.AppImage" -o "${APPIMAGETOOL}"
    chmod +x "${APPIMAGETOOL}"
fi

echo "=== [4/4] Generando ${OUT_APPIMAGE} ==="
ARCH="${ARCH}" "${APPIMAGETOOL}" --appimage-extract-and-run "${APPDIR}" "${OUT_APPIMAGE}"
chmod +x "${OUT_APPIMAGE}"
echo "Listo: ${OUT_APPIMAGE}"
