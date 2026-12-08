<div align="center">

# APEX DENTALCRAFT

**Suite CAD/CAM Dental Nativa en Rust / OpenGL y Visor 3D (`v0.6.6`)**

Ultra-rápida · 100% Offline · Portable · Windows · Linux AppImage · macOS Apple Silicon (ARM64)

[Español](#español) · [English](#english) · [Português](#português) · [Manifest JSON (`apex_manifest.json`)](./apex_manifest.json)

[![GitHub Releases](https://img.shields.io/badge/GitHub-Releases_v0.6.6-34D399?style=for-the-badge)](https://github.com/amengarci/Apex-DentalCraft/releases)
[![Discord](https://img.shields.io/badge/Discord-Comunidad-5865F2?style=for-the-badge)](https://discord.com/invite/PMJrQudxeN)
[![Ko-fi](https://img.shields.io/badge/Ko--fi-Donar-FF5E5B?style=for-the-badge)](https://ko-fi.com/amg12)

</div>

---

## Descargas (`v0.6.6`) / Downloads

Todas las descargas oficiales se publican en **[GitHub Releases](https://github.com/amengarci/Apex-DentalCraft/releases)** y los metadatos estructurados del proyecto se mantienen sincronizados en **[`apex_manifest.json`](./apex_manifest.json)**.

| Plataforma | Arquitectura | Archivo | Tamaño | Incluye |
| :--- | :--- | :--- | :---: | :--- |
| **Windows 10 / 11 Portable** | `x86_64` | `0.6.6_ApexDentalCraft_Portable_USB.zip` | ~26.3 MB | `ApexDentalCraft.exe`, `Apex3DViewer.exe`, `Apex3DThumb.dll` (miniaturas 3D transparentes), librerías dentales |
| **Linux AppImage** | `x86_64` | `ApexDentalCraft-0.6.6-x86_64.AppImage` | ~30.7 MB | `apex-dentalcraft`, `apex-3d-viewer`, `apex-3d-thumb` (miniaturas 3D FreeDesktop), librerías dentales |
| **macOS Apple Silicon (M1 / M2 / M3 / M4 / Neo)** | `ARM64` (`aarch64`) | `ApexDentalCraft-0.6.6-macOS-arm64.zip` | ~25.2 MB | `ApexDentalCraft.app` (CAD + 3D Viewer nativos ARM64 firmados ad-hoc, icono HiDPI Retina, librerías dentales) |

> **Auto-actualización integrada:** desde la barra superior (junto a **Discord** y **Donar**), el programa detecta automáticamente si corres en Windows Portable (`.zip`/`.7z`), Linux AppImage o macOS ARM64. Al confirmar actualización, guarda todo tu trabajo en curso, descarga el paquete compatible, limpia archivos temporales conservando `Casos/`, `Librerias/` y `settings.json`, y reinicia la aplicación automáticamente.

---

<a id="español"></a>

## Español

### Descripción General

**Apex DentalCraft** es una suite CAD/CAM dental y visor 3D **100% nativa en Rust y OpenGL 3.3 Core (`glow`) + `parry3d` BVH**, diseñada para máxima velocidad, bajo consumo de memoria y operación **100% offline y portable** sin depender de Python ni runtimes pesados.

### Funcionalidades Principales (`v0.6.6`)

- **Auto-Actualizador Inteligente**: aviso automático en la barra superior cuando existe una nueva versión en GitHub Releases; detecta tu plataforma, guarda el caso/escena activos, descarga y descomprime (`.zip`, `.7z`, `.AppImage`, `.tar.gz`, `.dmg`), limpia temporales preservando tus casos y librerías, y reinicia solo.
- **Interoperabilidad Abierta de Mallas, Librerías y Escenas**:
  - **Mallas 3D**: `.stl` (binario/ASCII), `.obj` (color por vértice, `#MRGB` y texturas `.mtl`/`map_Kd`), `.ply` (binario/ASCII con color real), **`.eoff`** (`OFF BINARY` + extensiones `IGD_EXTENSION` con etiquetas, UVs y texturas embebidas) y **`.off`** (`OFF`/`COFF`/`NOFF`).
  - **Librerías Dentales**: importación directa de carpetas FDI, Universal, Palmer y estructuras `upperjaw/1..8` + `lowerjaw/1..8` (con espejo contralateral automático para las 32 piezas) e importación por lotes de carpetas con múltiples librerías.
  - **Proyectos y Escenas Portables**: apertura e importación de `.apexscene`, `.dentalProject`, `.constructionInfo`, `.dentalCAD`, `.partialCAD`, `.partialInfo`, `.scanInfo`, `.matrix4` y `.implantPosition`.
- **Módulo 1 — Casos y Odontograma FDI**: coronas, pilares/pónticos de puente con conectores (`●`), carillas, inlays, onlays, cofias, encerado de diagnóstico (Wax-Up), coronas sobre implante, tonos VITA y 7 presets clínicos de materiales CAD/CAM.
- **Módulo 2 — Modelo 3D, Recorte, Zócalo y Oclusión**: plano de recorte libre, zócalos sólidos y huecos (1–3 mm) imprimibles, y **Gizmo de Alineación Oclusal 3D** con mapa de proximidad y deshacer.
- **Módulo 3 — Margen Cervical y Eje de Inserción Libre**: trazado magnético del margen, arrastre libre del eje de inserción 3D con **mapa de socavados en tiempo real**, auto-eje y fijación desde vista.
- **Módulo 4 y 5 — Diseño Anatómico, Esculpido y Puente Final**: generación watertight con espacio de cemento, rampa, compensación de fresa, grosor mínimo, bisel marginal configurable, chimenea de implante, gizmo 3D, morphing, pinceles de esculpido, 5 herramientas inteligentes, botón de colores reales PLY/OBJ/EOFF y unión topológica de puentes con etapa dedicada de esculpido final.
- **Módulo 6 — Exportación CAM y Escena Autocontenida**: auditoría geométrica watertight y exportación en un clic a `Casos/<case_id>/` (`.apexscene`, restauraciones, muñón, antagonista, mordida y ficha de laboratorio).
- **Apex 3D Viewer Independiente y Miniaturas 3D Transparentes**: visor ultra-ligero con mapas de grosor, distancia oclusal, socavados, curvatura, plano de corte GPU, regla 3D y goniómetro; además genera **miniaturas 3D con fondo transparente y color real** en el Explorador de Windows (`Apex3DThumb.dll`) y gestores de archivos de Linux (`apex-3d-thumb`) para `.stl`, `.obj`, `.ply`, `.eoff` y `.off`.
- **Multi-idioma y Temas**: Español, Inglés y Portugués, modo Oscuro y Claro, y enlaces rápidos en la barra superior a **Discord** y **Donar (Ko-fi)**.

### Uso Rápido por Plataforma

- **Windows**: extrae `0.6.6_ApexDentalCraft_Portable_USB.zip` en cualquier carpeta o USB y ejecuta `ApexDentalCraft.exe` o `Apex3DViewer.exe`.
- **Linux**: otorga permisos de ejecución y ejecuta:
  ```bash
  chmod +x ApexDentalCraft-0.6.6-x86_64.AppImage
  ./ApexDentalCraft-0.6.6-x86_64.AppImage
  ```
- **macOS (Apple Silicon M1 / M2 / M3 / M4 / Neo)**: descomprime `ApexDentalCraft-0.6.6-macOS-arm64.zip` y arrastra `ApexDentalCraft.app` a `/Applications` (o a tu USB). En el primer arranque, haz clic derecho → **Abrir** o ejecuta en Terminal:
  ```bash
  xattr -dr com.apple.quarantine ApexDentalCraft.app
  ```

### Historial Reciente
- **`v0.6.6` (2026-12-06)**: soporte completo `.eoff`/`.off`, librerías `upperjaw`/`lowerjaw`, lector de proyectos XML y escenas (`.dentalProject`, `.constructionInfo`, `.dentalCAD`, `.partialCAD`, `.partialInfo`, `.scanInfo`, `.matrix4`, `.implantPosition`), **auto-actualizador en la barra superior** (Windows/Linux/macOS) y compilación nativa **macOS Apple Silicon ARM64**.
- **`v0.6.5` (2026-12-06)**: eje de inserción libre con mapa de socavados en vivo, colores reales PLY/OBJ con interruptor, miniaturas 3D transparentes en Windows y Linux, y botones Discord/Ko-fi en la barra superior.
- **`v0.6.2` (2026-12-02)**: primer AppImage nativo para Linux x86_64, mejoras de Wax-Up y alineación oclusal 3D.

---

<a id="english"></a>

## English

### Overview

**Apex DentalCraft** is a **100% native Rust / OpenGL 3.3 Core (`glow`) + `parry3d` BVH** dental CAD/CAM suite and 3D mesh viewer designed for high speed, low memory usage, and **completely offline, portable operation** across **Windows**, **Linux AppImage**, and **macOS Apple Silicon (ARM64 — M1/M2/M3/M4/Neo)**.

### Key Features (`v0.6.6`)

- **Built-In Auto-Updater**: Title-bar update notifier next to **Discord** & **Donate**; detects Windows Portable (`.zip`/`.7z`), Linux AppImage, or macOS ARM64, auto-saves active work, downloads with live progress, extracts while preserving `Casos/`, `Librerias/` & `settings.json`, cleans temporary files, and restarts automatically.
- **Open Dental Format Interoperability**:
  - **3D Meshes**: `.stl`, `.obj` (`#MRGB` / `.mtl` + textures), `.ply` (vertex/face RGB), **`.eoff`** (`OFF BINARY` + `IGD_EXTENSION` UVs & embedded textures), and **`.off`** (`OFF`/`COFF`/`NOFF`).
  - **Tooth Libraries**: FDI / Universal / Palmer and standard `upperjaw/1..8` + `lowerjaw/1..8` folders with automatic contralateral mirroring and batch multi-library folder import.
  - **Portable Projects & Scenes**: `.apexscene`, `.dentalProject`, `.constructionInfo`, `.dentalCAD`, `.partialCAD`, `.partialInfo`, `.scanInfo`, `.matrix4`, and `.implantPosition`.
- **Full 6-Module CAD/CAM Workflow**: FDI odontogram, model trimmer & solid/hollow printable bases, 3D occlusion alignment gizmo, magnetic margin tracing & free 3D insertion axis with live undercut map, watertight crown/bridge/veneer/inlay/onlay/implant/wax-up design, sculpting, topological bridge union, and watertight CAM export.
- **Standalone Apex 3D Viewer & Transparent 3D Thumbnails**: Fast multi-layer viewer with wall-thickness, occlusion, undercut & curvature maps, GPU clip plane, 3D ruler & goniometer, plus transparent 3D file thumbnails on Windows (`Apex3DThumb.dll`) and Linux (`apex-3d-thumb`) for `.stl`, `.obj`, `.ply`, `.eoff`, and `.off`.

### Build from Source

```bash
cd apex-dentalcraft-rs
cargo test --release --bin apex-dentalcraft
cargo build --release --bin apex-dentalcraft --bin apex-3d-viewer
```

---

<a id="português"></a>

## Português

### Visão Geral

**Apex DentalCraft (`v0.6.6`)** é uma suíte CAD/CAM odontológica e visualizador 3D **100% nativa em Rust / OpenGL**, offline e portátil para **Windows**, **Linux (AppImage)** e **macOS Apple Silicon (ARM64 — M1/M2/M3/M4/Neo)**. Inclui atualização automática pela barra superior, interoperabilidade aberta (`.stl`, `.obj`, `.ply`, `.eoff`, `.off`, `.apexscene`, `.dentalProject`, `.constructionInfo`, `.dentalCAD`, `.partialCAD`, `.partialInfo`, `.matrix4`, `.implantPosition`), miniaturas 3D transparentes com cor real e fluxo completo de 6 módulos CAD/CAM.

---

### Licencia / License

Distribuido bajo licencia **GNU General Public License v3.0 (GPLv3)** — ver [LICENSE](./LICENSE).

> **AVISO CLÍNICO / CLINICAL DISCLAIMER**: Apex DentalCraft es una herramienta experimental de diseño geométrico CAD/CAM e inspección 3D y **no** es un dispositivo médico certificado (FDA, CE, COFEPRIS, ANVISA). Toda validación clínica, ajuste, espesor y responsabilidad final corresponden exclusivamente al técnico dental u odontólogo licenciado.
