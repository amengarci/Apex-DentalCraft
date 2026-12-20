<div align="center">

# APEX DENTALCRAFT

**Suite CAD/CAM Dental Nativa en Rust / OpenGL y Visor 3D (`v0.6.7`)**

Ultra-rápida · 100% Offline · Portable · Windows · Linux AppImage · macOS Apple Silicon (ARM64)

[Español](#español) · [English](#english) · [Português](#português) · [Manifest JSON (`apex_manifest.json`)](./apex_manifest.json)

[![GitHub Releases](https://img.shields.io/badge/GitHub-Releases_v0.6.7-34D399?style=for-the-badge)](https://github.com/amengarci/Apex-DentalCraft/releases)
[![Discord](https://img.shields.io/badge/Discord-Comunidad-5865F2?style=for-the-badge)](https://discord.com/invite/PMJrQudxeN)
[![Ko-fi](https://img.shields.io/badge/Ko--fi-Donar-FF5E5B?style=for-the-badge)](https://ko-fi.com/amg12)

</div>

---

## Descargas (`v0.6.7`) / Downloads

Todas las descargas oficiales se publican en **[GitHub Releases](https://github.com/amengarci/Apex-DentalCraft/releases)** y los metadatos estructurados del proyecto se mantienen sincronizados en **[`apex_manifest.json`](./apex_manifest.json)**.

| Plataforma | Arquitectura | Archivo | Tamaño | Incluye |
| :--- | :--- | :--- | :---: | :--- |
| **Windows 10 / 11 Portable** | `x86_64` | `0.6.7_ApexDentalCraft_Portable_USB.zip` | ~26.6 MB | `ApexDentalCraft.exe`, `Apex3DViewer.exe`, `Apex3DThumb.dll` (miniaturas 3D transparentes), librerías dentales |
| **Linux AppImage** | `x86_64` | `ApexDentalCraft-0.6.7-x86_64.AppImage` | ~30.9 MB | `apex-dentalcraft`, `apex-3d-viewer`, `apex-3d-thumb` (miniaturas 3D FreeDesktop), librerías dentales |
| **macOS Apple Silicon (M1 / M2 / M3 / M4 / Neo)** | `ARM64` (`aarch64`) | `ApexDentalCraft-0.6.7-macOS-arm64.zip` | ~25.4 MB | `ApexDentalCraft.app` (CAD + 3D Viewer nativos ARM64 firmados ad-hoc, icono HiDPI Retina, librerías dentales) |

> **Auto-actualización integrada:** desde la barra superior (junto a las **pestañas de casos**, **Discord** y **Donar**), el programa detecta automáticamente si corres en Windows Portable (`.zip`/`.7z`), Linux AppImage o macOS ARM64. Al confirmar actualización, guarda todo tu trabajo en curso, descarga el paquete compatible, limpia archivos temporales conservando `Casos/`, `Librerias/` y `settings.json`, y reinicia la aplicación automáticamente.

---

<a id="español"></a>

## Español

### Descripción General

**Apex DentalCraft** es una suite CAD/CAM dental y visor 3D **100% nativa en Rust y OpenGL 3.3 Core (`glow`) + `parry3d` BVH**, diseñada para máxima velocidad, bajo consumo de memoria y operación **100% offline y portable** sin depender de Python ni runtimes pesados.

### Funcionalidades Principales (`v0.6.7`)

- **Cutback Anterior, Núcleos Anatómicos y Módulo Unificado `5. Diseño Libre`**:
  - **Módulo 1**: nueva casilla **`✂ Cutback`** junto a **`🔩 Sobre implante`** para coronas anteriores (`#13–#23`, `#43–#33`) destinadas a estratificación cerámica sobre zirconia/estructuras, nuevo tipo de proceso **`Núcleo Anatómico`** seleccionable directamente al crear el caso, y botón **`↺ Reiniciar Orden`** con diálogo de confirmación de seguridad (conservar escaneos originales o dejar la orden completa en blanco).
  - **Módulo `5. Diseño Libre`** (entre `4. Diseño` y `6. Exportar`): se activa automáticamente ante cualquier puente, corona con **Cutback**, **Núcleo Anatómico** o casos combinados con múltiples procesos a la vez; aplica el recorte vestibular/incisal protegiendo el collar palatino/lingual y cervical, la reducción orgánica suavizada a núcleo (con control interactivo **`Suavizado` `0%–100%`** que elimina esquinas afiladas manteniendo la malla cerrada y apta para CAM) o la unión topológica de puentes, con controles de profundidad/collar y herramientas completas de esculpido, morphing y Smart Tools antes de exportar.
  - **Módulo `Exportar` con escena completa y preservación de malla pura en Diseño**: al entrar al módulo de exportación se visualizan por defecto **ambos modelos** (mandíbula y maxilar) junto con **todas las restauraciones activas en escena** con deslizadores independientes de visibilidad y opacidad; además, visitar el Módulo 2 únicamente para ajustar colores conserva la malla dental pura (`_trimmed`) intacta en los Módulos 3–5.
- **Preservación de Detalle y Surcos HD al Adaptar al Margen**: subdivisión conforme `1→4` sobre la anatomía coronal (y vestibular/incisal en **Carillas**) con re-proyección directa a la malla original de la librería, manteniendo íntegros los surcos, fosas y anatomía labial sin alterar la precisión del intaglio ni el bisel marginal.
- **Motor de Carillas Estéticas Unificado con Contención Exacta en Márgenes Ondulados**: las **Carillas** utilizan el mismo motor de adaptación 3D HD con parámetros ultra-finos (`bisel 0.01 mm`, ángulo `25°`, grosor mínimo `0.35 mm`, cemento `0.030 mm`, banda `0.50 mm`) más contención 2D escalonada dentro del margen, envolvente monótona ascendente y cobertura exacta `+Z` de **Grosor Mínimo** sobre la rejilla estructurada `out_grid` (cero abultamientos laterales en márgenes tipo "montaña rusa"); asimismo se eliminó el bisel horizontal grueso de protección en **Coronas** (`bisel 0.02 mm`, ángulo `28°` y emergencia cervical en curva S rasante al muñón).
- **Pinceles `Agregar` y `Suavizar` con Difuminado Central, Anillo Circular Indeformable y Reparación Activa de Pliegues**: `Agregar` y `Quitar` aplican concentración máxima en el punto central y difuminado periférico $C^2$ para modelar sin boquetes junto con calibración fina de fuerza (`0.005–0.240 mm` a 3 decimales y deslizamiento limpio desde el margen sin bloqueos ni pellizcos). Antes de cada trazo, el motor detecta y despliega localmente caras invertidas, pliegues agudos y triángulos aguja bajo el pincel (`repair_local_mesh_defects_under_brush`), manteniendo 100% fija la línea de margen, mientras el cursor circular proyectado axialmente conserva su geometría limpia sin colapsos sobre pliegues o bordes marginales.
- **Compatibilidad Plug-and-Play con Tabletas Gráficas (One by Wacom y Similares) y Precisión Progresiva**: captura nativa **Windows Ink (`WM_POINTER` / `PT_PEN` con `GetPointerPenInfoHistory` sin requerir controladores extra)** protegida contra reseteos por eventos sintéticos de ratón y auto-calibración del piso mínimo de contacto, eventos multiplataforma en macOS/Linux y soporte dinámico **`wintab32.dll` (WinTab)**. Incorpora curva cúbica-cuadrática progresiva al primer contacto, modulación en **Fuerza** y **Radio** (`curve_gamma` `0.40–2.20`, predeterminado `1.20`), avance y rampa diferencial en el mismo punto, controles rápidos **`🖊 P→Fuerza / P→Radio`** en Módulos 2, 4 y 5, medidor en vivo en **⚙ Configuración** y navegación 3D con lápiz (`Alt+Lápiz` rotar, `Espacio+Lápiz` mover, `Ctrl+Alt+Lápiz` zoom).
- **Botones Sutiles de Deshacer y Rehacer con Flechas Circulares Vectoriales**: barra discreta en el **centro inferior** de los **Módulos 2, 3, 4 y 5 (`Diseño Libre`)** con iconos vectoriales nítidos (flecha circular a la izquierda para Deshacer, a la derecha para Rehacer), sincronizados con `Ctrl+Z`, `Ctrl+Y` y `Ctrl+Shift+Z`.
- **Módulo 2 — Modelo 3D Mejorado (Gizmo de Recorte, Flujo Automático, Zócalo+Hollow Unificado y Reinicio)**:
  - **Gizmo 3D en el Plano de Recorte**: flecha vertical para subir/bajar y perillas de inclinación (`Tilt X / Tilt Y`) directamente en 3D con indicador en milímetros (`↕ ±X.XX mm`) y altura conservada para arcada superior e inferior.
  - **Avance Automático de Recorte**: al aplicar recorte en una arcada (ej. Mandíbula), pasa automáticamente a la arcada contraria, invierte el plano por sí solo y cierra la herramienta de recorte automáticamente al completar ambas arcadas.
  - **Zócalo y Ahuecado (`Hollow 1–3 mm`) Unificados** en un solo flujo de construcción y nuevo botón **`↺ Reiniciar Modelo`** con diálogo de confirmación de seguridad para volver a los escaneos originales sin rehacer el caso.
  - **Transparencias al 100% por defecto** tanto en el Módulo 2 como en el **Apex 3D Viewer** independiente.
- **Pestañas Multi-Caso / Multi-Escena en la Barra Superior**: abre, cambia y cierra múltiples casos o escenas simultáneamente dentro de la misma ventana (`+` nueva pestaña, `×` cerrar), sincronizando automáticamente al cambiar de pestaña.
- **Menú Color Personalizado (Módulos 2, 4 y 5)**:
  - **Módulo 4 y 5 (Estética → `Personalizado`)**: ventana emergente **Menú Color** con muestras dentales y selector RGB libre aplicable a **todas las piezas** o **solo a la selección actual (`#FDI`)**.
  - **Módulo 2 (Transparencias → `Menú Color de Modelos`)**: personaliza los colores de **Mandíbula**, **Maxilar** y **Mordida** para lograr alto contraste en **Tema Claro** y **Tema Oscuro**, con persistencia en `settings.json` y propagación a los Módulos 2–6.
- **Ventanas Flotantes Redimensionables en Altura**: tirador inferior en todas las ventanas flotantes CAD para alargar o acortar verticalmente cada panel (doble clic restaura la altura automática), manteniendo ancho uniforme y apilado inteligente.
- **Perfiles de Navegación de Cámara 3D (`Apexcraft`, `Exocraft`, `Shapecraft`)**: seleccionables en **⚙ Configuración** tanto en Apex DentalCraft como en Apex 3D Viewer.
- **Auto-Actualizador Inteligente**: aviso automático en la barra superior con descarga, extracción segura (`.zip`, `.7z`, `.AppImage`, `.tar.gz`, `.dmg`) conservando `Casos/`, `Librerias/` y `settings.json`, y reinicio automático.
- **Interoperabilidad Abierta de Mallas, Librerías y Escenas**:
  - **Mallas 3D**: `.stl` (binario/ASCII), `.obj` (RGB por vértice, `#MRGB` y texturas `.mtl`/`map_Kd`), `.ply` (binario/ASCII con color real), **`.eoff`** (`OFF BINARY` + `IGD_EXTENSION` con etiquetas, UVs y texturas embebidas) y **`.off`** (`OFF`/`COFF`/`NOFF`).
  - **Librerías Dentales**: carpetas FDI, Universal, Palmer y estructuras `upperjaw/1..8` + `lowerjaw/1..8` (con espejo contralateral automático) e importación por lotes de carpetas con múltiples librerías.
  - **Proyectos y Escenas Portables**: `.apexscene`, `.dentalProject`, `.constructionInfo`, `.dentalCAD`, `.partialCAD`, `.partialInfo`, `.scanInfo`, `.matrix4` y `.implantPosition`.
- **Apex 3D Viewer Independiente y Miniaturas 3D Transparentes**: mapas de grosor, distancia oclusal, socavados y curvatura, plano de corte GPU, regla 3D y goniómetro; además genera **miniaturas 3D con fondo transparente y color real** en Windows (`Apex3DThumb.dll`) y Linux (`apex-3d-thumb`) para `.stl`, `.obj`, `.ply`, `.eoff` y `.off`.
- **Multi-idioma y Temas**: Español, Inglés y Portugués, modo Oscuro y Claro, y enlaces directos en la barra superior a **Discord** y **Donar (Ko-fi)**.

### Uso Rápido por Plataforma

- **Windows**: extrae `0.6.7_ApexDentalCraft_Portable_USB.zip` en cualquier carpeta o USB y ejecuta `ApexDentalCraft.exe` o `Apex3DViewer.exe`.
- **Linux**: otorga permisos de ejecución y ejecuta:
  ```bash
  chmod +x ApexDentalCraft-0.6.7-x86_64.AppImage
  ./ApexDentalCraft-0.6.7-x86_64.AppImage
  ```
- **macOS (Apple Silicon M1 / M2 / M3 / M4 / Neo)**: descomprime `ApexDentalCraft-0.6.7-macOS-arm64.zip` y arrastra `ApexDentalCraft.app` a `/Applications` (o a tu USB). En el primer arranque, haz clic derecho → **Abrir** o ejecuta en Terminal:
  ```bash
  xattr -dr com.apple.quarantine ApexDentalCraft.app
  ```

### Historial Reciente
- **`v0.6.7` (2026-12-15)**: reparación integral de **Carillas Estéticas** (contención 2D escalonada en márgenes tipo "montaña rusa" sin abultamientos laterales ni ganchos en J, cobertura exacta `+Z` de **Grosor Mínimo**, anatomía vertical sin aplastamiento y adaptación HD continua `1→4`), pinceles **`Agregar`** y **`Suavizar`** desbloqueados en abultamientos y crestas cervicales sobre colisionador continuo del intaglio con espaciado fino, picking tolerante a silueta y reparador exterior de halo de 3 anillos, **compatibilidad plug-and-play con tabletas gráficas (One by Wacom y similares)** con captura nativa Windows Ink `WM_POINTER` sin drivers extra + `wintab32.dll` + curva progresiva de precisión al primer contacto, **Cutback anterior** y **Núcleo Anatómico** desde el Módulo 1, módulo unificado **`5. Diseño Libre`** (Cutback + Núcleos con **suavizado orgánico y control `Suavizado`** sin esquinas afiladas + Puentes), preservación de la malla pura (`_trimmed`) en Módulos 3–5 al cambiar colores en el Módulo 2, escena completa por defecto en **Exportar** (**ambos modelos + restauraciones**), preservación HD de surcos y anatomía al adaptar al margen, botones sutiles de **Undo/Redo** en Módulos 2–5, **Gizmo 3D en el plano de recorte** con indicador en mm, avance automático con inversión y cierre automático, **zócalo + hollow unificados**, botón **Reiniciar Modelo** con confirmación, transparencias al **100%** por defecto, pestañas multi-caso en la barra superior, **Menú Color personalizado** en Módulos 2/4/5, redimensionado vertical de ventanas flotantes y perfiles de cámara (`Apexcraft`, `Exocraft`, `Shapecraft`). Incluye corrección del flujo de **Núcleo Anatómico** y recentrado automático de coronas colocadas fuera del muñón.
- **Corrección posterior de esculpido (2026-12-17, PR #7)**: `Agregar` utiliza una franja fija de protección marginal de **0.10 mm**, independiente del tamaño del pincel, y evita sumar el relleno de grosor mínimo al trazo junto al margen.
- **Precisión de Esculpido, Sensibilidad Fina de Tableta y Anillo Indeformable (`v0.6.7`, 2026-12-17)**: perfil de difuminado central $C^2$ sin boquetes (`sculpt_feathered_kernel`), calibración fina de fuerza (`0.005–0.240 mm` a 3 decimales) y paso diferencial de presión, auto-calibración de contacto + protección contra reseteos de ratón sintético en Windows Ink + curva cúbica progresiva, reparación activa de polígonos plegados/invertidos bajo el pincel y cursor circular de proyección axial inmune a pliegues y márgenes. **Verificación local:** `cargo test --release` (**69/69 pruebas aprobadas: 6 librería + 63 binario, 0 fallidas, 0 advertencias**) y compilación release Windows (`apex-dentalcraft.exe` + `apex-3d-viewer.exe` + paquete portable USB).
- **Ajuste fino de Carillas y control de `Suavizar` (`v0.6.7`, 2026-12-19)**: la pared exterior de la **Carilla** sigue ahora el rayo radial de la carta estereográfica hasta `margin_local` (se eliminó la mezcla axial que plegaba la banda cervical y dejaba un escalón de ~0.7 mm en el borde); el domo del intaglio muestrea el **colisionador completo de la preparación** en vez del parche vestibular parcial (cuyos huecos producían un hundimiento falso que rompía el **Grosor Mínimo** y acercaba la malla a la pared palatina). Verificado: **0 pliegues**, malla estanca y sin envolver la pared palatina. **`Suavizar`** escala de forma continua con la intensidad: se quitó el piso interno de `0.45` y el umbral discreto de 2.º micro-ciclo; el segundo ciclo se desvanece suavemente entre `0.02` y `0.08 mm` de fuerza (toque leve proporcional). **Verificación local:** `cargo test --release` **69/69** (6 librería + 63 binario, 0 fallidas, 0 advertencias); 2/2 en `thumb_shell_ext`; ejecutables release Windows y paquete portable USB regenerados.
- **Continuación experimental `v0.6.7` (2026-12-19)**: refina el contorno de Carillas, el control gradual de `Suavizar`, la reparación de malla bajo el pincel y la respuesta de presión de tableta. **Pruebas actuales:** `cargo test` (perfil debug), **70/70** (6 de biblioteca + 64 del binario, 0 fallidas).
- **`v0.6.6` (2026-12-06)**: soporte `.eoff`/`.off`, librerías `upperjaw`/`lowerjaw`, lector de proyectos XML y escenas, **auto-actualizador en la barra superior** (Windows/Linux/macOS) y compilación nativa **macOS Apple Silicon ARM64**.
- **`v0.6.5` (2026-12-06)**: eje de inserción libre con mapa de socavados en vivo, colores reales PLY/OBJ con interruptor, miniaturas 3D transparentes en Windows y Linux, y botones Discord/Ko-fi.
- **`v0.6.2` (2026-12-02)**: primer AppImage nativo para Linux x86_64, mejoras de Wax-Up y alineación oclusal 3D.

---

<a id="english"></a>

## English

### Overview

**Apex DentalCraft** is a **100% native Rust / OpenGL 3.3 Core (`glow`) + `parry3d` BVH** dental CAD/CAM suite and 3D mesh viewer designed for high speed, low memory usage, and **completely offline, portable operation** across **Windows**, **Linux AppImage**, and **macOS Apple Silicon (ARM64 — M1/M2/M3/M4/Neo)**.

### Experimental `v0.6.7` Follow-up (2026-12-19)

This continuation refines veneer contours, gradual `Smooth` control, local mesh repair under the brush, and tablet pressure response. **Current tests:** `cargo test` (debug profile), **70/70** (6 library + 64 binary, 0 failed).

### Key Features (`v0.6.7`)

- **Anterior Crown Cutback, Anatomical Cores & Unified Module `5. Free Design`**:
  - **Module 1**: New **`✂ Cutback`** checkbox right beside **`🔩 Implant`** for anterior crowns (`#13–#23`, `#43–#33`) designed for porcelain layering over zirconia/frameworks, **`Anatomical Core`** (`Núcleo Anatómico`) selectable directly in Module 1, and **`↺ Reset Order`** button with a safety confirmation dialog (keep raw scans or clear the entire order to blank).
  - **Module `5. Free Design`** (between `4. Design` and `6. Export`): Activates automatically whenever a case includes bridges, anterior Cutback crowns, Anatomical Cores, or multi-process combinations of all three — applies organic multi-pass smoothing with an interactive **`Suavizado` (`0%–100%`)** control for sharp-corner-free Anatomical Cores, depth/collar sliders, full sculpting/morphing/Smart Tools, custom Color Menu, and watertight CAM export.
  - **Full-Scene `Export` View & Pure Mesh Preservation**: **Export** now displays **both models** (mandible + maxilla) alongside **all active restorations** in the scene by default with independent visibility and opacity sliders, and visiting Module 2 solely to customize model colors preserves the pure trimmed design mesh across Modules 3–5.
- **High-Resolution Occlusal & Labial HD Preservation on Margin Adaptation**: Conforming `1→4` subdivision with direct HD library re-projection keeps library occlusal grooves and veneer labial contours crisp while preserving exact intaglio fit and cervical bevel.
- **Complete Veneer Engine Overhaul & Roller-Coaster Margin Containment**: Eliminated labio-palatal depth compression and cervical bulges/mushroom overhangs on undulating "roller-coaster" margins via structured `out_grid` `s`-graded 2D margin containment, bottom-up monotone `Z` envelope, and exact `+Z` `Min Thickness` coverage without radial flaring.
- **Center-Focused Feathered Sculpting, Unstoppable Mesh Repair & Fold-Proof Ring Cursor**: `Add` and `Remove` use a smooth center-peaked $C^2$ falloff (`sculpt_feathered_kernel`) to sculpt organically without abrupt pits, paired with finely scaled strength sliders (`0.005–0.240 mm` at 3-decimal precision), active per-dab repair of inverted/folded/sliver triangles under the brush, and an axially projected circular ribbon cursor with smoothed surface normals that never collapses across margin cliffs or folds.
- **Veneer Rim & Smooth Control Refinement (`v0.6.7`, 2026-12-19)**: the veneer outer wall now follows the stereographic chart radial ray all the way to `margin_local` (the axial blend that folded the cervical band and left a ~0.7 mm rim step was removed), and the intaglio dome samples the **full preparation collider** instead of the partial labial patch (whose holes produced a false deep dent that broke **Min Thickness** and brought the mesh close to the palatal wall). Verified: **0 folded edges**, watertight, no palatal wall wrap. **`Smooth`** now scales continuously with strength: removed the internal `0.45` floor and the discrete second-cycle threshold; the second micro-cycle fades smoothly between `0.02` and `0.08 mm` (whisper-touch proportional). **Local verification:** `cargo test --release` **69/69** (6 library + 63 binary, 0 failed, 0 warnings); 2/2 in `thumb_shell_ext`; Windows release executables and portable USB package rebuilt.
- **Plug-and-Play Graphics Tablet & Whisper-Touch Pen Pressure Compatibility**: Works out-of-the-box on graphics tablets via native Windows Ink (`WM_POINTER` / `PT_PEN` + `GetPointerPenInfoHistory`) protected against synthetic mouse resets with automatic contact-floor calibration, cross-platform touch events, and dynamic runtime `wintab32.dll` (WinTab); features a progressive cubic-quadratic pressure curve (`curve_gamma` `0.40–2.20`, default `1.20`), single-sample 120/144 Hz tracking, differential pressure ramps, quick **`🖊 P→Strength / P→Radius`** toggles across Modules 2, 4 & 5, live pressure meter in **Settings**, and stylus 3D navigation (`Alt+Pen` Orbit, `Space+Pen` Pan, `Ctrl+Alt+Pen` Zoom).
- **Subtle Bottom-Center Undo & Redo Vector Controls**: Compact bottom-center Undo/Redo bar in **Modules 2, 3, 4, and 5 (`Free Design`)** with custom vector circular arrow icons (left circular arrow for Undo, right circular arrow for Redo) paired with `Ctrl+Z`, `Ctrl+Y`, and `Ctrl+Shift+Z`.
- **Module 2 — Upgraded 3D Model Prep**:
  - Interactive **3D Clip Plane Gizmo** (vertical arrow + Tilt X/Y knobs) with live millimeter displacement (`↕ ±X.XX mm`) and kept-height indicators for both arches.
  - **Auto-Advance Trimming Flow**: Applying a trim automatically switches to the opposing arch, inverts the clip plane automatically, and auto-closes the clip tool once both arches are trimmed.
  - **Unified Solid Base + Hollow (`1–3 mm`) Builder** and **`↺ Reset Model`** button with safety confirmation dialog to revert to untouched original scans.
  - **100% default mesh opacity** across Module 2 and standalone **Apex 3D Viewer**.
- **Multi-Case / Multi-Scene Title-Bar Tabs**: Open, switch, and close multiple cases or scenes within a single window (`+` new tab, `×` close) with automatic disk sync.
- **Custom Color Menu (Modules 2, 4 & 5)**, **Vertically Resizable Floating Module Windows**, and **Selectable 3D Camera Presets (`Apexcraft`, `Exocraft`, `Shapecraft`)**.
- **Built-In Auto-Updater & Open Dental Format Interoperability**: `.stl`, `.obj` (`#MRGB`/`.mtl`), `.ply`, `.eoff`, `.off`, FDI/`upperjaw`/`lowerjaw` tooth libraries, `.apexscene`, `.dentalProject`, `.constructionInfo`, `.dentalCAD`, `.partialCAD`, `.partialInfo`, `.scanInfo`, `.matrix4`, `.implantPosition`, plus transparent 3D file thumbnails on Windows (`Apex3DThumb.dll`) and Linux (`apex-3d-thumb`).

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

**Apex DentalCraft (`v0.6.7`)** é uma suíte CAD/CAM odontológica e visualizador 3D **100% nativa em Rust / OpenGL**, offline e portátil para **Windows**, **Linux (AppImage)** e **macOS Apple Silicon (ARM64 — M1/M2/M3/M4/Neo)**. Inclui revisão completa do fluxo de **Facetas / Carillas Estéticas** (posicionamento vertical sem achatamento, contenção 2D escalonada em márgenes ondulados sem ressaltos laterais nem ganchos em J e cobertura exata `+Z` de espessura mínima), esculpido com concentração central e difuminado $C^2$ (`0.005–0.240 mm`), reparo local ativo de polígonos dobrados, anel circular indeformável sobre dobras e margens, **compatibilidade plug-and-play com mesas digitalizadoras (Windows Ink `WM_POINTER` protegido contra eventos sintéticos de mouse + auto-calibração do contato + `wintab32.dll` + curva cúbica progressiva)**, **Cutback anterior** e **Núcleo Anatômico** (com **suavização orgânica e controle `Suavizado`** sem cantos vivos) desde o Módulo 1, módulo unificado **`5. Design Livre`** (Cutback + Núcleos + Pontes), preservação da malha pura nos Módulos 3–5 ao alterar cores no Módulo 2, cena completa por padrão em **Exportar** (**ambos os modelos + restaurações**), preservação HD dos sulcos anatômicos ao adaptar ao término, botões sutis de **Desfazer/Refazer** nos Módulos 2–5, **Gizmo 3D no plano de recorte** com leitura em mm, avanço e inversão automáticos entre arcadas, base sólida/oca unificada, botão **Reiniciar Modelo** com confirmação, opacidade padrão em **100%**, abas multi-caso, **Menu de Cor personalizado**, janelas redimensionáveis em altura, perfis de câmera (`Apexcraft`, `Exocraft`, `Shapecraft`), atualização automática e interoperabilidade aberta (`.stl`, `.obj`, `.ply`, `.eoff`, `.off`, `.apexscene`, `.dentalProject`, `.constructionInfo`, `.dentalCAD`, `.partialCAD`, `.partialInfo`, `.scanInfo`, `.matrix4`, `.implantPosition`).

---

### Licencia / License

Distribuido bajo licencia **GNU General Public License v3.0 (GPLv3)** — ver [LICENSE](./apex-dentalcraft-rs/LICENSE).

> **AVISO CLÍNICO / CLINICAL DISCLAIMER**: Apex DentalCraft es una herramienta experimental de diseño geométrico CAD/CAM e inspección 3D y **no** es un dispositivo médico certificado (FDA, CE, COFEPRIS, ANVISA). Toda validación clínica, ajuste, espesor y responsabilidad final corresponden exclusivamente al técnico dental u odontólogo licenciado.
