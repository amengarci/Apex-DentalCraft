//! Módulo de Interoperabilidad Abierta de Proyectos y Escenas Dentales CAD (`cad_interop`)
//!
//! Implementación limpia y autocontenida en Rust puro (sin dependencias externas adicionales)
//! para leer y portear casos, proyectos, metadatos de construcción, matrices, posiciones de
//! implantes y escenas dentales abiertas hacia **Apex DentalCraft** y **Apex 3D Viewer**:
//!
//! - `.dentalProject` (XML `<Treatment>`): paciente, clínica, notas, piezas FDI, tipos de
//!   restauración, conectores mesiales de puente, tono y parámetros clínicos.
//! - `.constructionInfo` (XML `<ConstuctionInfo>` / `<ConstructionInfo>`): ejes de inserción,
//!   márgenes cervicales, matrices de transformación, lista de escaneos y archivos construidos.
//! - `.scanInfo` (XML `<ScanInfo>`): referencias de escaneos por pieza/arcada.
//! - `.partialInfo` (XML `<PartialInfo>`): mallas de estructura parcial y sus matrices 4×4.
//! - `.matrix4` (XML `<Matrix4>`): matriz rígida 4×4 (`_00`..`_33`).
//! - `.implantPosition` (XML `<ImplantPosition>`): matriz de geometría, librería y tipo de implante.
//! - `.dentalCAD` (flujo binario estándar `[MS-NRBF]`): metadatos de caso/odontograma, ejes,
//!   matrices de arcadas, lista de objetos de escena y archivos XML embebidos, vinculados con
//!   los escaneos y mallas de construcción de la carpeta del caso.
//! - `.partialCAD` (cabecera FWP + vínculo automático con `.partialInfo` y mallas del caso).

use crate::core::case_manager::{
    find_material_preset, CaseManager, DentalCase, ToothRestorationUnit, APEX_MATERIAL_PRESETS,
    DIAGNOSTIC_WAXUP_PROCESS, VITA_SHADES,
};
use crate::geometry::mesh::TriMeshData;
use glam::{Mat4, Vec3};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};

/// Extensiones de malla 3D individuales soportadas por Apex DentalCraft y Apex 3D Viewer.
pub const SUPPORTED_MESH_EXTENSIONS: &[&str] = &["stl", "obj", "ply", "eoff", "off"];

/// Extensiones de proyecto, construcción y escena dental portables soportadas.
pub const PORTABLE_DENTAL_CASE_EXTENSIONS: &[&str] = &[
    "dentalproject",
    "constructioninfo",
    "dentalcad",
    "partialcad",
    "partialinfo",
    "scaninfo",
];

pub fn is_supported_mesh_path(path: &Path) -> bool {
    path.is_file()
        && path
            .extension()
            .and_then(|e| e.to_str())
            .map(|s| {
                let low = s.to_ascii_lowercase();
                SUPPORTED_MESH_EXTENSIONS.contains(&low.as_str())
            })
            .unwrap_or(false)
}

pub fn is_portable_dental_case_path(path: &Path) -> bool {
    path.is_file()
        && path
            .extension()
            .and_then(|e| e.to_str())
            .map(|s| {
                let low = s.to_ascii_lowercase();
                PORTABLE_DENTAL_CASE_EXTENSIONS.contains(&low.as_str())
            })
            .unwrap_or(false)
}

pub fn is_matrix_or_implant_path(path: &Path) -> bool {
    path.is_file()
        && path
            .extension()
            .and_then(|e| e.to_str())
            .map(|s| matches!(s.to_ascii_lowercase().as_str(), "matrix4" | "implantposition"))
            .unwrap_or(false)
}

// ============================================================================
// 1. Analizador XML ligero en Rust puro (UTF-8, BOM, comentarios, CDATA, entidades)
// ============================================================================

#[derive(Debug, Clone, Default)]
pub struct XmlNode {
    pub tag: String,
    pub text: String,
    pub children: Vec<XmlNode>,
}

impl XmlNode {
    pub fn child(&self, name: &str) -> Option<&XmlNode> {
        self.children
            .iter()
            .find(|c| c.tag.eq_ignore_ascii_case(name))
    }

    pub fn children_named<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a XmlNode> {
        self.children
            .iter()
            .filter(move |c| c.tag.eq_ignore_ascii_case(name))
    }

    pub fn child_text(&self, name: &str) -> Option<String> {
        self.child(name)
            .map(|n| n.text.trim().to_string())
            .filter(|s| !s.is_empty())
    }

    pub fn parse_vec3(&self) -> Option<Vec3> {
        let x = self.child_text("x")?.parse::<f32>().ok()?;
        let y = self.child_text("y")?.parse::<f32>().ok()?;
        let z = self.child_text("z")?.parse::<f32>().ok()?;
        if x.is_finite() && y.is_finite() && z.is_finite() {
            Some(Vec3::new(x, y, z))
        } else {
            None
        }
    }

    pub fn parse_mat4(&self) -> Option<Mat4> {
        let get = |k: &str| -> Option<f32> {
            self.child_text(k)?.parse::<f32>().ok().filter(|v| v.is_finite())
        };
        let m00 = get("_00")?;
        let m01 = get("_01")?;
        let m02 = get("_02")?;
        let m03 = get("_03")?;
        let m10 = get("_10")?;
        let m11 = get("_11")?;
        let m12 = get("_12")?;
        let m13 = get("_13")?;
        let m20 = get("_20")?;
        let m21 = get("_21")?;
        let m22 = get("_22")?;
        let m23 = get("_23")?;
        let m30 = get("_30")?;
        let m31 = get("_31")?;
        let m32 = get("_32")?;
        let m33 = get("_33")?;

        // Convención estándar de archivos XML dentales: _30,_31,_32 almacenan la traslación
        // (formato column-major / vector-fila), mientras _03,_13,_23 son 0.
        let col_trans = m30.abs() + m31.abs() + m32.abs();
        let row_trans = m03.abs() + m13.abs() + m23.abs();
        if row_trans > 1e-4 && col_trans < 1e-5 {
            Some(Mat4::from_cols_array(&[
                m00, m10, m20, m30, m01, m11, m21, m31, m02, m12, m22, m32, m03, m13, m23, m33,
            ]))
        } else {
            Some(Mat4::from_cols_array(&[
                m00, m01, m02, m03, m10, m11, m12, m13, m20, m21, m22, m23, m30, m31, m32, m33,
            ]))
        }
    }
}

fn decode_xml_entities(input: &str) -> String {
    if !input.contains('&') {
        return input.to_string();
    }
    let mut out = String::with_capacity(input.len());
    let mut rest = input;
    while let Some(amp) = rest.find('&') {
        out.push_str(&rest[..amp]);
        let after = &rest[amp + 1..];
        if let Some(semi) = after.find(';') {
            let ent = &after[..semi];
            match ent {
                "amp" => out.push('&'),
                "lt" => out.push('<'),
                "gt" => out.push('>'),
                "quot" => out.push('"'),
                "apos" => out.push('\''),
                _ if ent.starts_with("#x") || ent.starts_with("#X") => {
                    if let Ok(code) = u32::from_str_radix(&ent[2..], 16) {
                        if let Some(ch) = char::from_u32(code) {
                            out.push(ch);
                        }
                    }
                }
                _ if ent.starts_with('#') => {
                    if let Ok(code) = ent[1..].parse::<u32>() {
                        if let Some(ch) = char::from_u32(code) {
                            out.push(ch);
                        }
                    }
                }
                _ => {
                    out.push('&');
                    out.push_str(ent);
                    out.push(';');
                }
            }
            rest = &after[semi + 1..];
        } else {
            out.push('&');
            rest = after;
        }
    }
    out.push_str(rest);
    out
}

pub fn parse_xml(raw: &str) -> Result<XmlNode, String> {
    let s = raw.trim_start_matches('\u{feff}');
    let bytes = s.as_bytes();
    let len = bytes.len();
    let mut pos = 0usize;
    let mut stack: Vec<XmlNode> = Vec::new();
    let mut root: Option<XmlNode> = None;

    while pos < len {
        if bytes[pos] == b'<' {
            if s[pos..].starts_with("<!--") {
                if let Some(end) = s[pos + 4..].find("-->") {
                    pos += 4 + end + 3;
                } else {
                    break;
                }
            } else if s[pos..].starts_with("<![CDATA[") {
                if let Some(end) = s[pos + 9..].find("]]>") {
                    let cdata = &s[pos + 9..pos + 9 + end];
                    if let Some(top) = stack.last_mut() {
                        top.text.push_str(cdata);
                    }
                    pos += 9 + end + 3;
                } else {
                    break;
                }
            } else if s[pos..].starts_with("<?") {
                if let Some(end) = s[pos + 2..].find("?>") {
                    pos += 2 + end + 2;
                } else {
                    break;
                }
            } else if s[pos..].starts_with("<!") {
                if let Some(end) = s[pos + 2..].find('>') {
                    pos += 2 + end + 1;
                } else {
                    break;
                }
            } else if s[pos..].starts_with("</") {
                let Some(gt) = s[pos + 2..].find('>') else {
                    break;
                };
                let close_tag = s[pos + 2..pos + 2 + gt].trim();
                pos += 2 + gt + 1;

                // Cerrar nodo en la pila (tolerando etiquetas mal anidadas menores)
                if let Some(match_idx) = stack
                    .iter()
                    .rposition(|n| n.tag.eq_ignore_ascii_case(close_tag))
                {
                    while stack.len() > match_idx {
                        let popped = stack.pop().unwrap();
                        if let Some(parent) = stack.last_mut() {
                            parent.children.push(popped);
                        } else {
                            root = Some(popped);
                        }
                    }
                }
            } else {
                // Etiqueta de apertura o autocierre <Tag attr="..."> / <Tag/>
                let mut i = pos + 1;
                let mut in_quote: Option<u8> = None;
                while i < len {
                    let b = bytes[i];
                    if let Some(q) = in_quote {
                        if b == q {
                            in_quote = None;
                        }
                    } else if b == b'"' || b == b'\'' {
                        in_quote = Some(b);
                    } else if b == b'>' {
                        break;
                    }
                    i += 1;
                }
                if i >= len {
                    break;
                }
                let inner = s[pos + 1..i].trim();
                pos = i + 1;
                let self_closing = inner.ends_with('/');
                let inner_clean = if self_closing {
                    inner[..inner.len() - 1].trim()
                } else {
                    inner
                };
                let tag_name = inner_clean
                    .split_whitespace()
                    .next()
                    .unwrap_or("")
                    .to_string();
                if tag_name.is_empty() {
                    continue;
                }
                // Quitar prefijo de espacio de nombres si existe
                let simple_tag = tag_name
                    .rsplit_once(':')
                    .map(|(_, t)| t.to_string())
                    .unwrap_or(tag_name);

                let node = XmlNode {
                    tag: simple_tag,
                    text: String::new(),
                    children: Vec::new(),
                };
                if self_closing {
                    if let Some(parent) = stack.last_mut() {
                        parent.children.push(node);
                    } else if root.is_none() {
                        root = Some(node);
                    }
                } else {
                    stack.push(node);
                }
            }
        } else {
            let next_lt = s[pos..].find('<').map(|d| pos + d).unwrap_or(len);
            let txt = &s[pos..next_lt];
            if !txt.trim().is_empty() {
                if let Some(top) = stack.last_mut() {
                    top.text.push_str(&decode_xml_entities(txt));
                }
            }
            pos = next_lt;
        }
    }

    while let Some(popped) = stack.pop() {
        if let Some(parent) = stack.last_mut() {
            parent.children.push(popped);
        } else if root.is_none() {
            root = Some(popped);
        }
    }

    root.ok_or_else(|| "Documento XML vacío o sin elemento raíz válido.".to_string())
}

// ============================================================================
// 2. Estructuras de datos portables (Project, ConstructionInfo, Partial, Scene)
// ============================================================================

#[derive(Debug, Clone, Default)]
pub struct ImportedToothSpec {
    pub fdi: i32,
    pub reconstruction_type: String,
    pub implant_type: String,
    pub connect_to_mesial: bool,
    pub shade: String,
    pub material_hint: String,
    pub insertion_axis: Option<Vec3>,
    pub center: Option<Vec3>,
    pub margin_points: Vec<Vec3>,
    pub params: BTreeMap<String, f32>,
    pub tooth_model_filename: Option<String>,
    pub tooth_model_matrix: Option<Mat4>,
}

#[derive(Debug, Clone)]
pub struct ImportedMeshEntry {
    pub label: String,
    pub path: PathBuf,
    pub role: ImportedMeshRole,
    pub tint: [f32; 3],
    pub opacity: f32,
    pub visible: bool,
    pub transform: Mat4,
    pub tooth_numbers: Vec<i32>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImportedMeshRole {
    MaxillaScan,
    MandibleScan,
    BiteScan,
    PreopScan,
    Gingiva,
    Restoration,
    Framework,
    Auxiliary,
}

#[derive(Debug, Clone, Default)]
pub struct ParsedDentalProject {
    pub patient_name: String,
    pub doctor_name: String,
    pub notes: String,
    pub default_shade: String,
    pub antagonist_type: String,
    pub teeth: BTreeMap<i32, ImportedToothSpec>,
}

#[derive(Debug, Clone, Default)]
pub struct ParsedConstructionFile {
    pub filename: String,
    pub part_name: String,
    pub part_type: String,
    pub material_name: String,
    pub material_color: String,
    pub tooth_numbers: Vec<i32>,
}

#[derive(Debug, Clone, Default)]
pub struct ParsedScanFileRef {
    pub filename: String,
    pub transform: Mat4,
}

#[derive(Debug, Clone, Default)]
pub struct ParsedConstructionInfo {
    pub notes: String,
    pub matrix_to_scan: Option<Mat4>,
    pub teeth: BTreeMap<i32, ImportedToothSpec>,
    pub construction_files: Vec<ParsedConstructionFile>,
    pub scan_files: Vec<ParsedScanFileRef>,
}

#[derive(Debug, Clone, Default)]
pub struct ParsedPartialFile {
    pub filename: String,
    pub transform: Mat4,
}

#[derive(Debug, Clone, Default)]
pub struct ParsedPartialInfo {
    pub files: Vec<ParsedPartialFile>,
}

#[derive(Debug, Clone, Default)]
pub struct ParsedImplantPosition {
    pub library: String,
    pub implant_type: String,
    pub matrix: Mat4,
}

#[derive(Debug, Clone, Default)]
pub struct ParsedDentalCadScene {
    pub patient_name: String,
    pub doctor_name: String,
    pub notes: String,
    pub project_filename: String,
    pub preselected_library: String,
    pub upper_jaw_matrix: Option<Mat4>,
    pub lower_jaw_matrix: Option<Mat4>,
    pub teeth: BTreeMap<i32, ImportedToothSpec>,
    pub viewer_object_names: Vec<String>,
    pub embedded_files: Vec<(String, Vec<u8>)>,
}

#[derive(Debug, Clone, Default)]
pub struct ExternalSceneBundle {
    pub title: String,
    pub source_kind: String,
    pub patient_name: String,
    pub doctor_name: String,
    pub notes: String,
    pub default_shade: String,
    pub teeth: BTreeMap<i32, ImportedToothSpec>,
    pub meshes: Vec<ImportedMeshEntry>,
    pub primary_margin_curve: Vec<Vec3>,
    pub upper_jaw_matrix: Mat4,
    pub lower_jaw_matrix: Mat4,
    pub implant_positions: Vec<ParsedImplantPosition>,
}

// ============================================================================
// 3. Parsers XML específicos (.dentalProject, .constructionInfo, .partialInfo, .matrix4, .implantPosition, .scanInfo)
// ============================================================================

pub fn parse_matrix4_xml(xml_text: &str) -> Result<Mat4, String> {
    let root = parse_xml(xml_text)?;
    root.parse_mat4()
        .or_else(|| root.child("Matrix4").and_then(|n| n.parse_mat4()))
        .ok_or_else(|| "No se encontraron coeficientes _00.._33 en el archivo .matrix4.".to_string())
}

pub fn parse_implant_position_xml(xml_text: &str) -> Result<ParsedImplantPosition, String> {
    let root = parse_xml(xml_text)?;
    let mat = root
        .child("MatrixImplantGeometry")
        .and_then(|n| n.parse_mat4())
        .or_else(|| root.child("Matrix").and_then(|n| n.parse_mat4()))
        .unwrap_or(Mat4::IDENTITY);
    Ok(ParsedImplantPosition {
        library: root.child_text("Library").unwrap_or_default(),
        implant_type: root.child_text("Type").unwrap_or_default(),
        matrix: mat,
    })
}

pub fn parse_partial_info_xml(xml_text: &str) -> Result<ParsedPartialInfo, String> {
    let root = parse_xml(xml_text)?;
    let mut files = Vec::new();
    if let Some(list) = root.child("PartialFileList") {
        for pf in list.children_named("PartialFile") {
            if let Some(fname) = pf.child_text("FileName").or_else(|| pf.child_text("Filename")) {
                let mat = pf
                    .child("TransformationMatrix")
                    .and_then(|m| m.parse_mat4())
                    .unwrap_or(Mat4::IDENTITY);
                files.push(ParsedPartialFile {
                    filename: fname,
                    transform: mat,
                });
            }
        }
    }
    Ok(ParsedPartialInfo { files })
}

fn extract_margin_points_from_node(tooth_node: &XmlNode) -> Vec<Vec3> {
    for tag in ["Margin", "PreparationMargin", "MarginLine", "MarginCurve"] {
        if let Some(mnode) = tooth_node.child(tag) {
            let pts_container = mnode.child("Points").unwrap_or(mnode);
            let mut pts = Vec::new();
            for ch in &pts_container.children {
                if let Some(v) = ch.parse_vec3() {
                    pts.push(v);
                }
            }
            if pts.len() >= 4 {
                return pts;
            }
        }
    }
    Vec::new()
}

pub fn parse_dental_project_xml(xml_text: &str) -> Result<ParsedDentalProject, String> {
    let root = parse_xml(xml_text)?;
    let mut proj = ParsedDentalProject::default();

    if let Some(pat) = root.child("Patient") {
        let first = pat.child_text("PatientFirstName").unwrap_or_default();
        let last = pat.child_text("PatientName").unwrap_or_default();
        proj.patient_name = format!("{} {}", first, last).trim().to_string();
    }
    if let Some(prac) = root.child("Practice") {
        proj.doctor_name = prac.child_text("PracticeName").unwrap_or_default();
    }
    proj.notes = root.child_text("Notes").unwrap_or_default();
    proj.default_shade = root.child_text("ToothColor").unwrap_or_default();
    proj.antagonist_type = root.child_text("AntagonistType").unwrap_or_default();

    if let Some(teeth_node) = root.child("Teeth") {
        for t in teeth_node.children_named("Tooth") {
            let Some(fdi) = t.child_text("Number").and_then(|s| s.parse::<i32>().ok()) else {
                continue;
            };
            if !is_valid_fdi_tooth(fdi) {
                continue;
            }
            let mut spec = ImportedToothSpec {
                fdi,
                reconstruction_type: t.child_text("ReconstructionType").unwrap_or_default(),
                implant_type: t.child_text("ImplantType").unwrap_or_default(),
                connect_to_mesial: t
                    .child_text("MesialConnector")
                    .map(|s| s.eq_ignore_ascii_case("true"))
                    .unwrap_or(false),
                shade: t
                    .child_text("ToothColor")
                    .unwrap_or_else(|| proj.default_shade.clone()),
                material_hint: t
                    .child_text("MaterialName")
                    .or_else(|| t.child_text("Material"))
                    .unwrap_or_default(),
                ..Default::default()
            };
            if let Some(params) = t.child("Parameters") {
                for p in params.children_named("Parameter") {
                    if let (Some(k), Some(v)) = (
                        p.child_text("Type"),
                        p.child_text("Value").and_then(|s| s.parse::<f32>().ok()),
                    ) {
                        if v.is_finite() {
                            spec.params.insert(k, v);
                        }
                    }
                }
            }
            proj.teeth.insert(fdi, spec);
        }
    }

    Ok(proj)
}

pub fn parse_construction_info_xml(xml_text: &str) -> Result<ParsedConstructionInfo, String> {
    let root = parse_xml(xml_text)?;
    let mut info = ParsedConstructionInfo {
        notes: root.child_text("Notes").unwrap_or_default(),
        matrix_to_scan: root
            .child("MatrixToScanDataFiles")
            .and_then(|m| m.parse_mat4()),
        ..Default::default()
    };

    if let Some(teeth_node) = root.child("Teeth") {
        for t in teeth_node.children_named("Tooth") {
            let Some(fdi) = t.child_text("Number").and_then(|s| s.parse::<i32>().ok()) else {
                continue;
            };
            if !is_valid_fdi_tooth(fdi) {
                continue;
            }
            let spec = ImportedToothSpec {
                fdi,
                reconstruction_type: t.child_text("ReconstructionType").unwrap_or_default(),
                implant_type: t.child_text("ImplantType").unwrap_or_default(),
                connect_to_mesial: t
                    .child_text("IsConnectToMesialNeighbor")
                    .or_else(|| t.child_text("MesialConnector"))
                    .map(|s| s.eq_ignore_ascii_case("true"))
                    .unwrap_or(false),
                shade: t.child_text("ToothColor").unwrap_or_default(),
                material_hint: String::new(),
                insertion_axis: t.child("Axis").and_then(|a| a.parse_vec3()),
                center: t.child("Center").and_then(|c| c.parse_vec3()),
                margin_points: extract_margin_points_from_node(t),
                params: BTreeMap::new(),
                tooth_model_filename: t.child_text("ToothModelFilename"),
                tooth_model_matrix: t.child("ToothModelMatrix").and_then(|m| m.parse_mat4()),
            };
            info.teeth.insert(fdi, spec);
        }
    }

    if let Some(cf_list) = root.child("ConstructionFileList") {
        for cf in cf_list.children_named("ConstructionFile") {
            let Some(fname) = cf.child_text("Filename").or_else(|| cf.child_text("FileName")) else {
                continue;
            };
            let mut nums = Vec::new();
            if let Some(tn) = cf.child("ToothNumbers") {
                for ch in &tn.children {
                    if let Ok(n) = ch.text.trim().parse::<i32>() {
                        nums.push(n);
                    }
                }
            }
            info.construction_files.push(ParsedConstructionFile {
                filename: fname,
                part_name: cf.child_text("PartName").unwrap_or_default(),
                part_type: cf.child_text("PartType").unwrap_or_default(),
                material_name: cf
                    .child_text("MaterialName")
                    .or_else(|| cf.child_text("Material"))
                    .unwrap_or_default(),
                material_color: cf.child_text("MaterialColor").unwrap_or_default(),
                tooth_numbers: nums,
            });
        }
    }

    if let Some(sf_list) = root.child("ScanFiles") {
        for sf in sf_list.children_named("ScanFile") {
            if let Some(fname) = sf.child_text("FileName").or_else(|| sf.child_text("Filename")) {
                let mat = sf
                    .child("TransformationMatrix")
                    .and_then(|m| m.parse_mat4())
                    .unwrap_or(Mat4::IDENTITY);
                info.scan_files.push(ParsedScanFileRef {
                    filename: fname,
                    transform: mat,
                });
            }
        }
    }

    Ok(info)
}

pub fn parse_scan_info_xml(xml_text: &str) -> Result<Vec<String>, String> {
    let root = parse_xml(xml_text)?;
    let mut files = Vec::new();
    fn collect_scan_names(node: &XmlNode, out: &mut Vec<String>) {
        if node.tag.eq_ignore_ascii_case("FileName")
            || node.tag.eq_ignore_ascii_case("Filename")
            || node.tag.eq_ignore_ascii_case("ScanFileName")
        {
            let t = node.text.trim();
            if !t.is_empty() {
                out.push(t.to_string());
            }
        }
        for ch in &node.children {
            collect_scan_names(ch, out);
        }
    }
    collect_scan_names(&root, &mut files);
    Ok(files)
}

// ============================================================================
// 4. Lector limpio [MS-NRBF] para escenas binarias `.dentalCAD`
// ============================================================================

#[derive(Debug, Clone)]
enum NrbfVal {
    Null,
    Bool(bool),
    Int(i64),
    Float(f64),
    Str(String),
    Ref(i32),
    Bytes(Vec<u8>),
    #[allow(dead_code)]
    Array(Vec<NrbfVal>),
    Object {
        class_name: String,
        fields: HashMap<String, NrbfVal>,
    },
}

#[derive(Debug, Clone)]
struct NrbfClassMeta {
    name: String,
    members: Vec<String>,
    bin_types: Vec<u8>,
    prim_types: Vec<u8>,
}

struct NrbfReader<'a> {
    data: &'a [u8],
    pos: usize,
    classes: HashMap<i32, NrbfClassMeta>,
    objects: HashMap<i32, NrbfVal>,
}

impl<'a> NrbfReader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            pos: 0,
            classes: HashMap::new(),
            objects: HashMap::new(),
        }
    }

    fn read_u8(&mut self) -> Result<u8, String> {
        if self.pos >= self.data.len() {
            return Err("EOF inesperado en flujo binario de escena.".to_string());
        }
        let b = self.data[self.pos];
        self.pos += 1;
        Ok(b)
    }

    fn read_i16(&mut self) -> Result<i16, String> {
        if self.pos + 2 > self.data.len() {
            return Err("EOF leyendo i16.".to_string());
        }
        let v = i16::from_le_bytes([self.data[self.pos], self.data[self.pos + 1]]);
        self.pos += 2;
        Ok(v)
    }

    fn read_u16(&mut self) -> Result<u16, String> {
        if self.pos + 2 > self.data.len() {
            return Err("EOF leyendo u16.".to_string());
        }
        let v = u16::from_le_bytes([self.data[self.pos], self.data[self.pos + 1]]);
        self.pos += 2;
        Ok(v)
    }

    fn read_i32(&mut self) -> Result<i32, String> {
        if self.pos + 4 > self.data.len() {
            return Err("EOF leyendo i32.".to_string());
        }
        let v = i32::from_le_bytes([
            self.data[self.pos],
            self.data[self.pos + 1],
            self.data[self.pos + 2],
            self.data[self.pos + 3],
        ]);
        self.pos += 4;
        Ok(v)
    }

    fn read_u32(&mut self) -> Result<u32, String> {
        if self.pos + 4 > self.data.len() {
            return Err("EOF leyendo u32.".to_string());
        }
        let v = u32::from_le_bytes([
            self.data[self.pos],
            self.data[self.pos + 1],
            self.data[self.pos + 2],
            self.data[self.pos + 3],
        ]);
        self.pos += 4;
        Ok(v)
    }

    fn read_i64(&mut self) -> Result<i64, String> {
        if self.pos + 8 > self.data.len() {
            return Err("EOF leyendo i64.".to_string());
        }
        let v = i64::from_le_bytes(self.data[self.pos..self.pos + 8].try_into().unwrap());
        self.pos += 8;
        Ok(v)
    }

    fn read_f32(&mut self) -> Result<f32, String> {
        if self.pos + 4 > self.data.len() {
            return Err("EOF leyendo f32.".to_string());
        }
        let v = f32::from_le_bytes([
            self.data[self.pos],
            self.data[self.pos + 1],
            self.data[self.pos + 2],
            self.data[self.pos + 3],
        ]);
        self.pos += 4;
        Ok(v)
    }

    fn read_f64(&mut self) -> Result<f64, String> {
        if self.pos + 8 > self.data.len() {
            return Err("EOF leyendo f64.".to_string());
        }
        let v = f64::from_le_bytes(self.data[self.pos..self.pos + 8].try_into().unwrap());
        self.pos += 8;
        Ok(v)
    }

    fn read_7bit_len(&mut self) -> Result<usize, String> {
        let mut count = 0usize;
        let mut shift = 0u32;
        loop {
            let b = self.read_u8()?;
            count |= ((b & 0x7F) as usize) << shift;
            shift += 7;
            if (b & 0x80) == 0 || shift >= 35 {
                break;
            }
        }
        Ok(count)
    }

    fn read_lp_string(&mut self) -> Result<String, String> {
        let len = self.read_7bit_len()?;
        if self.pos + len > self.data.len() {
            return Err("Cadena fuera de límites en flujo binario.".to_string());
        }
        let s = String::from_utf8_lossy(&self.data[self.pos..self.pos + len]).to_string();
        self.pos += len;
        Ok(s)
    }

    fn prim_fixed_size(pt: u8) -> Option<usize> {
        match pt {
            1 | 2 | 10 => Some(1),
            7 | 14 => Some(2),
            8 | 11 | 15 => Some(4),
            6 | 9 | 12 | 13 | 16 => Some(8),
            _ => None,
        }
    }

    fn read_primitive(&mut self, pt: u8) -> Result<NrbfVal, String> {
        match pt {
            1 => Ok(NrbfVal::Bool(self.read_u8()? != 0)),
            2 => Ok(NrbfVal::Int(self.read_u8()? as i64)),
            3 => {
                let b = self.read_u8()?;
                let extra = if (b & 0x80) == 0 {
                    0
                } else if (b & 0xE0) == 0xC0 {
                    1
                } else if (b & 0xF0) == 0xE0 {
                    2
                } else {
                    3
                };
                self.pos = (self.pos + extra).min(self.data.len());
                Ok(NrbfVal::Int(b as i64))
            }
            5 | 18 => Ok(NrbfVal::Str(self.read_lp_string()?)),
            6 => Ok(NrbfVal::Float(self.read_f64()?)),
            7 => Ok(NrbfVal::Int(self.read_i16()? as i64)),
            8 => Ok(NrbfVal::Int(self.read_i32()? as i64)),
            9 | 12 | 13 => Ok(NrbfVal::Int(self.read_i64()?)),
            10 => Ok(NrbfVal::Int(self.read_u8()? as i8 as i64)),
            11 => Ok(NrbfVal::Float(self.read_f32()? as f64)),
            14 => Ok(NrbfVal::Int(self.read_u16()? as i64)),
            15 => Ok(NrbfVal::Int(self.read_u32()? as i64)),
            16 => Ok(NrbfVal::Int(self.read_i64()?)),
            _ => Err(format!("Tipo primitivo binario no soportado: {}", pt)),
        }
    }

    fn is_interesting_class(name: &str) -> bool {
        name.contains("SceneFile")
            || name.ends_with(".Jaw")
            || name.ends_with(".Scene")
            || name.ends_with(".Tooth")
            || name.ends_with(".ToothPart")
            || name.ends_with(".Vec3")
            || name.ends_with(".Matrix4")
            || name.contains("LoadedFile")
            || name.contains("ReconstructionType")
            || name.contains("ImplantType")
            || name.starts_with("System.Collections.Generic.List`1")
            || name.starts_with("System.Nullable`1")
    }

    fn read_member_values(
        &mut self,
        meta: &NrbfClassMeta,
        depth: usize,
    ) -> Result<HashMap<String, NrbfVal>, String> {
        let keep = Self::is_interesting_class(&meta.name);
        let mut fields = if keep {
            HashMap::with_capacity(meta.members.len())
        } else {
            HashMap::new()
        };
        for i in 0..meta.members.len() {
            let bt = meta.bin_types[i];
            let val = if bt == 0 {
                self.read_primitive(meta.prim_types[i])?
            } else {
                self.read_record(depth + 1)?.unwrap_or(NrbfVal::Null)
            };
            if keep {
                fields.insert(meta.members[i].clone(), val);
            }
        }
        Ok(fields)
    }

    fn read_record(&mut self, depth: usize) -> Result<Option<NrbfVal>, String> {
        if self.pos >= self.data.len() || depth > 256 {
            return Ok(None);
        }
        let rec_type = self.read_u8()?;
        match rec_type {
            0 => {
                // SerializedStreamHeader
                let _ = self.read_i32()?;
                let _ = self.read_i32()?;
                let _ = self.read_i32()?;
                let _ = self.read_i32()?;
                Ok(Some(NrbfVal::Null))
            }
            1 => {
                // ClassWithId
                let obj_id = self.read_i32()?;
                let meta_id = self.read_i32()?;
                let meta = self
                    .classes
                    .get(&meta_id)
                    .cloned()
                    .ok_or_else(|| format!("Metadatos de clase desconocidos ({})", meta_id))?;
                let fields = self.read_member_values(&meta, depth)?;
                let val = NrbfVal::Object {
                    class_name: meta.name.clone(),
                    fields,
                };
                if Self::is_interesting_class(&meta.name) {
                    self.objects.insert(obj_id, val.clone());
                }
                Ok(Some(val))
            }
            4 | 5 => {
                // SystemClassWithMembersAndTypes / ClassWithMembersAndTypes
                let obj_id = self.read_i32()?;
                let name = self.read_lp_string()?;
                let mc = self.read_i32()?.max(0) as usize;
                let mut members = Vec::with_capacity(mc);
                for _ in 0..mc {
                    members.push(self.read_lp_string()?);
                }
                let mut bin_types = Vec::with_capacity(mc);
                for _ in 0..mc {
                    bin_types.push(self.read_u8()?);
                }
                let mut prim_types = vec![0u8; mc];
                for i in 0..mc {
                    match bin_types[i] {
                        0 | 7 => prim_types[i] = self.read_u8()?,
                        3 => {
                            let _ = self.read_lp_string()?;
                        }
                        4 => {
                            let _ = self.read_lp_string()?;
                            let _ = self.read_i32()?;
                        }
                        _ => {}
                    }
                }
                if rec_type == 5 {
                    let _lib_id = self.read_i32()?;
                }
                let meta = NrbfClassMeta {
                    name: name.clone(),
                    members,
                    bin_types,
                    prim_types,
                };
                self.classes.insert(obj_id, meta.clone());
                let fields = self.read_member_values(&meta, depth)?;
                let val = NrbfVal::Object {
                    class_name: name.clone(),
                    fields,
                };
                if Self::is_interesting_class(&name) {
                    self.objects.insert(obj_id, val.clone());
                }
                Ok(Some(val))
            }
            6 => {
                // BinaryObjectString
                let obj_id = self.read_i32()?;
                let s = self.read_lp_string()?;
                let val = NrbfVal::Str(s);
                self.objects.insert(obj_id, val.clone());
                Ok(Some(val))
            }
            7 => {
                // BinaryArray
                let obj_id = self.read_i32()?;
                let arr_type = self.read_u8()?;
                let rank = self.read_i32()?.max(0) as usize;
                let mut total = 1usize;
                for _ in 0..rank {
                    let l = self.read_i32()?.max(0) as usize;
                    total = total.saturating_mul(l);
                }
                if matches!(arr_type, 3 | 4 | 5) {
                    for _ in 0..rank {
                        let _ = self.read_i32()?;
                    }
                }
                let elem_type = self.read_u8()?;
                let mut elem_prim = 0u8;
                let mut elem_cls = String::new();
                match elem_type {
                    0 | 7 => elem_prim = self.read_u8()?,
                    3 => elem_cls = self.read_lp_string()?,
                    4 => {
                        elem_cls = self.read_lp_string()?;
                        let _ = self.read_i32()?;
                    }
                    _ => {}
                }
                if elem_type == 0 {
                    if let Some(sz) = Self::prim_fixed_size(elem_prim) {
                        let byte_len = total.saturating_mul(sz);
                        if self.pos + byte_len > self.data.len() {
                            return Err("BinaryArray fuera de límites.".to_string());
                        }
                        self.pos += byte_len;
                    } else {
                        for _ in 0..total {
                            let _ = self.read_primitive(elem_prim)?;
                        }
                    }
                    Ok(Some(NrbfVal::Null))
                } else {
                    let keep = elem_cls.contains("Tooth")
                        || elem_cls.contains("LoadedFile")
                        || elem_cls.contains("ViewerObject");
                    let mut items = if keep {
                        Vec::with_capacity(total.min(4096))
                    } else {
                        Vec::new()
                    };
                    let mut i = 0usize;
                    while i < total {
                        if self.pos >= self.data.len() {
                            break;
                        }
                        let peek = self.data[self.pos];
                        if peek == 13 {
                            self.pos += 1;
                            let n = self.read_u8()? as usize;
                            i += n;
                            continue;
                        }
                        if peek == 14 {
                            self.pos += 1;
                            let n = self.read_i32()?.max(0) as usize;
                            i += n;
                            continue;
                        }
                        let v = self.read_record(depth + 1)?.unwrap_or(NrbfVal::Null);
                        if keep {
                            items.push(v);
                        }
                        i += 1;
                    }
                    let val = NrbfVal::Array(items);
                    if keep {
                        self.objects.insert(obj_id, val.clone());
                    }
                    Ok(Some(val))
                }
            }
            8 => {
                // MemberPrimitiveTyped
                let pt = self.read_u8()?;
                Ok(Some(self.read_primitive(pt)?))
            }
            9 => {
                // MemberReference
                let id_ref = self.read_i32()?;
                Ok(Some(NrbfVal::Ref(id_ref)))
            }
            10 => Ok(Some(NrbfVal::Null)),
            11 => Ok(None), // MessageEnd
            12 => {
                // BinaryLibrary
                let _lib_id = self.read_i32()?;
                let _lib_name = self.read_lp_string()?;
                Ok(Some(NrbfVal::Null))
            }
            13 => {
                let _ = self.read_u8()?;
                Ok(Some(NrbfVal::Null))
            }
            14 => {
                let _ = self.read_i32()?;
                Ok(Some(NrbfVal::Null))
            }
            15 => {
                // ArraySinglePrimitive
                let obj_id = self.read_i32()?;
                let len = self.read_i32()?.max(0) as usize;
                let pt = self.read_u8()?;
                if let Some(sz) = Self::prim_fixed_size(pt) {
                    let byte_len = len.saturating_mul(sz);
                    if self.pos + byte_len > self.data.len() {
                        return Err("ArraySinglePrimitive fuera de límites.".to_string());
                    }
                    // Conservar arreglos de bytes pequeños (< 2 MB, ej. XML embebidos en _LoadedFiles)
                    // y omitir los bloques pesados de renderizado (> 2 MB) en O(1).
                    let val = if pt == 2 && byte_len <= 2 * 1024 * 1024 {
                        let b = self.data[self.pos..self.pos + byte_len].to_vec();
                        let v = NrbfVal::Bytes(b);
                        self.objects.insert(obj_id, v.clone());
                        v
                    } else {
                        NrbfVal::Null
                    };
                    self.pos += byte_len;
                    Ok(Some(val))
                } else {
                    for _ in 0..len {
                        let _ = self.read_primitive(pt)?;
                    }
                    Ok(Some(NrbfVal::Null))
                }
            }
            16 | 17 => {
                // ArraySingleObject / ArraySingleString
                let _obj_id = self.read_i32()?;
                let len = self.read_i32()?.max(0) as usize;
                let mut i = 0usize;
                while i < len {
                    if self.pos >= self.data.len() {
                        break;
                    }
                    let peek = self.data[self.pos];
                    if peek == 13 {
                        self.pos += 1;
                        i += self.read_u8()? as usize;
                        continue;
                    }
                    if peek == 14 {
                        self.pos += 1;
                        i += self.read_i32()?.max(0) as usize;
                        continue;
                    }
                    let _ = self.read_record(depth + 1)?;
                    i += 1;
                }
                Ok(Some(NrbfVal::Null))
            }
            _ => Err(format!(
                "Registro binario no reconocido ({}) en offset {}.",
                rec_type, self.pos
            )),
        }
    }

    fn resolve<'b>(&'b self, val: &'b NrbfVal) -> &'b NrbfVal {
        let mut cur = val;
        for _ in 0..8 {
            if let NrbfVal::Ref(id) = cur {
                if let Some(target) = self.objects.get(id) {
                    cur = target;
                    continue;
                }
            }
            break;
        }
        cur
    }

    fn get_str(&self, fields: &HashMap<String, NrbfVal>, key: &str) -> Option<String> {
        let v = fields.get(key)?;
        match self.resolve(v) {
            NrbfVal::Str(s) if !s.trim().is_empty() => Some(s.trim().to_string()),
            _ => None,
        }
    }

    fn get_bool(&self, fields: &HashMap<String, NrbfVal>, key: &str) -> Option<bool> {
        let v = fields.get(key)?;
        match self.resolve(v) {
            NrbfVal::Bool(b) => Some(*b),
            _ => None,
        }
    }

    fn get_int(&self, fields: &HashMap<String, NrbfVal>, key: &str) -> Option<i64> {
        let v = fields.get(key)?;
        match self.resolve(v) {
            NrbfVal::Int(i) => Some(*i),
            NrbfVal::Object { fields: sub, .. } => self.get_int(sub, "value__"),
            _ => None,
        }
    }

    fn get_vec3(&self, fields: &HashMap<String, NrbfVal>, key: &str) -> Option<Vec3> {
        let v = fields.get(key)?;
        let target = match self.resolve(v) {
            NrbfVal::Object {
                class_name,
                fields: sub,
            } if class_name.starts_with("System.Nullable") => {
                if !self.get_bool(sub, "hasValue").unwrap_or(false) {
                    return None;
                }
                self.resolve(sub.get("value")?)
            }
            other => other,
        };
        if let NrbfVal::Object { fields: sub, .. } = target {
            let f = |k: &str| -> Option<f32> {
                match self.resolve(sub.get(k)?) {
                    NrbfVal::Float(x) if x.is_finite() => Some(*x as f32),
                    _ => None,
                }
            };
            let v3 = Vec3::new(f("x")?, f("y")?, f("z")?);
            if v3.length_squared() > 1e-8 {
                return Some(v3);
            }
        }
        None
    }

    fn get_mat4(&self, fields: &HashMap<String, NrbfVal>, key: &str) -> Option<Mat4> {
        let v = fields.get(key)?;
        if let NrbfVal::Object { fields: sub, .. } = self.resolve(v) {
            let f = |k: &str| -> Option<f32> {
                match self.resolve(sub.get(k)?) {
                    NrbfVal::Float(x) if x.is_finite() => Some(*x as f32),
                    _ => None,
                }
            };
            let m00 = f("_00")?;
            let m01 = f("_01")?;
            let m02 = f("_02")?;
            let m03 = f("_03")?;
            let m10 = f("_10")?;
            let m11 = f("_11")?;
            let m12 = f("_12")?;
            let m13 = f("_13")?;
            let m20 = f("_20")?;
            let m21 = f("_21")?;
            let m22 = f("_22")?;
            let m23 = f("_23")?;
            let m30 = f("_30")?;
            let m31 = f("_31")?;
            let m32 = f("_32")?;
            let m33 = f("_33")?;
            let col_trans = m30.abs() + m31.abs() + m32.abs();
            let row_trans = m03.abs() + m13.abs() + m23.abs();
            let mat = if row_trans > 1e-4 && col_trans < 1e-5 {
                Mat4::from_cols_array(&[
                    m00, m10, m20, m30, m01, m11, m21, m31, m02, m12, m22, m32, m03, m13, m23, m33,
                ])
            } else {
                Mat4::from_cols_array(&[
                    m00, m01, m02, m03, m10, m11, m12, m13, m20, m21, m22, m23, m30, m31, m32, m33,
                ])
            };
            if mat.determinant().abs() > 1e-6 {
                return Some(mat);
            }
        }
        None
    }
}

pub fn parse_dental_cad_scene_bytes(bytes: &[u8]) -> Result<ParsedDentalCadScene, String> {
    if bytes.len() < 17 || bytes[0] != 0 || bytes[1] != 1 {
        return Err("El archivo .dentalCAD no tiene una cabecera de flujo binario válida.".to_string());
    }
    let mut reader = NrbfReader::new(bytes);
    let mut safety = 0usize;
    while reader.pos < bytes.len() && safety < 200_000 {
        safety += 1;
        match reader.read_record(0) {
            Ok(Some(_)) => {}
            Ok(None) => break,
            Err(_) => break, // Conservar todos los metadatos ya extraídos aunque haya registros finales desconocidos
        }
    }

    let mut scene = ParsedDentalCadScene::default();
    let mut obj_ids: Vec<i32> = reader.objects.keys().copied().collect();
    obj_ids.sort_unstable();

    for oid in obj_ids {
        let Some(NrbfVal::Object { class_name, fields }) = reader.objects.get(&oid) else {
            continue;
        };
        if class_name.ends_with(".Jaw") {
            let first = reader.get_str(fields, "PatientNameFirst").unwrap_or_default();
            let last = reader.get_str(fields, "PatientName").unwrap_or_default();
            let full = format!("{} {}", first, last).trim().to_string();
            if !full.is_empty() {
                scene.patient_name = full;
            }
            if let Some(p) = reader.get_str(fields, "PracticeName") {
                scene.doctor_name = p;
            }
            if let Some(n) = reader.get_str(fields, "m_Notes") {
                scene.notes = n;
            }
            if let Some(pf) = reader
                .get_str(fields, "m_ProjectFile")
                .or_else(|| reader.get_str(fields, "m_ProjectFileOriginallyLoaded"))
            {
                scene.project_filename = pf;
            }
            if let Some(lib) = reader.get_str(fields, "PreselectedToothLibrary") {
                scene.preselected_library = lib;
            }
            if let Some(m) = reader.get_mat4(fields, "_currentJawTransformationUpperJaw") {
                scene.upper_jaw_matrix = Some(m);
            }
            if let Some(m) = reader.get_mat4(fields, "_currentJawTransformationLowerJaw") {
                scene.lower_jaw_matrix = Some(m);
            }
        } else if class_name.ends_with(".Tooth") {
            let fdi_opt = reader
                .get_int(fields, "m_Number")
                .or_else(|| reader.get_int(fields, "m_ToothNumber"))
                .or_else(|| reader.get_int(fields, "Number"));
            if let Some(fdi_raw) = fdi_opt {
                let fdi = fdi_raw as i32;
                if is_valid_fdi_tooth(fdi) {
                    let axis = reader.get_vec3(fields, "m_AxisInsertion");
                    let center = reader.get_vec3(fields, "m_EstimatedCenter");
                    let connect = reader.get_bool(fields, "m_connectToMesial").unwrap_or(false);
                    let entry = scene.teeth.entry(fdi).or_insert_with(|| ImportedToothSpec {
                        fdi,
                        ..Default::default()
                    });
                    if axis.is_some() {
                        entry.insertion_axis = axis;
                    }
                    if center.is_some() {
                        entry.center = center;
                    }
                    if connect {
                        entry.connect_to_mesial = true;
                    }
                }
            }
        } else if class_name.ends_with(".ToothPart") {
            if let Some(nm) = reader
                .get_str(fields, "ViewerObject+m_NameDuringLastSerialization")
                .or_else(|| reader.get_str(fields, "ViewerObject+m_NameShort"))
            {
                if !scene.viewer_object_names.contains(&nm) {
                    scene.viewer_object_names.push(nm);
                }
            }
        } else if class_name.contains("LoadedFile") {
            if let (Some(fname), Some(val)) = (
                reader.get_str(fields, "_Filename"),
                fields.get("_FileContent"),
            ) {
                if let NrbfVal::Bytes(b) = reader.resolve(val) {
                    if !b.is_empty() {
                        scene.embedded_files.push((fname, b.clone()));
                    }
                }
            }
        }
    }

    Ok(scene)
}

// ============================================================================
// 5. Resolución de escena completa + importación directa a `CaseManager`
// ============================================================================

fn is_valid_fdi_tooth(fdi: i32) -> bool {
    let q = fdi / 10;
    let u = fdi % 10;
    (1..=4).contains(&q) && (1..=8).contains(&u)
}

fn mesial_neighbor_fdi(fdi: i32) -> Option<i32> {
    let q = fdi / 10;
    let u = fdi % 10;
    if !(1..=4).contains(&q) || !(1..=8).contains(&u) {
        return None;
    }
    if u > 1 {
        Some(q * 10 + (u - 1))
    } else {
        // Línea media: 11 <-> 21, 41 <-> 31
        match q {
            1 => Some(21),
            2 => Some(11),
            3 => Some(41),
            4 => Some(31),
            _ => None,
        }
    }
}

fn map_reconstruction_type_to_apex(raw: &str, connected: bool) -> Option<&'static str> {
    let lo = raw.trim().to_ascii_lowercase();
    if lo.is_empty()
        || lo == "none"
        || lo == "antagonist"
        || lo == "adjacenttooth"
        || lo == "missingtooth"
        || lo == "healthytooth"
        || lo == "missing"
    {
        return None;
    }
    if lo.contains("pontic") {
        return Some("Póntico de Puente");
    }
    if lo.contains("veneer") || lo.contains("facet") {
        return Some("Carilla Estética (Veneer)");
    }
    if lo.contains("inlay") && !lo.contains("onlay") {
        return Some("Incrustación Inlay");
    }
    if lo.contains("onlay") || lo.contains("overlay") {
        return Some("Incrustación Onlay");
    }
    if lo.contains("waxup") || lo.contains("wax-up") {
        return Some(DIAGNOSTIC_WAXUP_PROCESS);
    }
    if lo.contains("coping")
        || lo.contains("partial")
        || lo.contains("framework")
        || lo.contains("bar")
        || lo.contains("splint")
        || lo.contains("telescope")
    {
        return Some("Cofia / Estructura");
    }
    if lo.contains("crown") || lo.contains("abutment") || lo.contains("implant") {
        if connected {
            return Some("Pilar de Puente");
        }
        return Some("Corona Individual");
    }
    Some(if connected {
        "Pilar de Puente"
    } else {
        "Corona Individual"
    })
}

fn map_material_hint_to_apex(hint: &str) -> &'static str {
    let lo = hint.to_ascii_lowercase();
    if lo.contains("emax") || lo.contains("e.max") || lo.contains("lithium") || lo.contains("disilic") {
        return APEX_MATERIAL_PRESETS[2].name;
    }
    if lo.contains("pmma") || lo.contains("temp") || lo.contains("provis") {
        return APEX_MATERIAL_PRESETS[3].name;
    }
    if lo.contains("resin") || lo.contains("print") || lo.contains("3d") {
        return APEX_MATERIAL_PRESETS[4].name;
    }
    if lo.contains("wax") || lo.contains("cera") || lo.contains("cast") {
        return APEX_MATERIAL_PRESETS[5].name;
    }
    if lo.contains("metal")
        || lo.contains("cocr")
        || lo.contains("np")
        || lo.contains("ti")
        || lo.contains("slm")
        || lo.contains("framework")
    {
        return APEX_MATERIAL_PRESETS[6].name;
    }
    if lo.contains("transl") || lo.contains("multi") || lo.contains("estet") {
        return APEX_MATERIAL_PRESETS[1].name;
    }
    if !lo.is_empty() {
        return find_material_preset(hint).name;
    }
    APEX_MATERIAL_PRESETS[0].name
}

fn map_shade_to_vita(raw: &str) -> &'static str {
    let up = raw.trim().to_ascii_uppercase();
    for &s in VITA_SHADES {
        if up == s {
            return s;
        }
    }
    "A2"
}

fn is_non_identity_mat4(m: Mat4) -> bool {
    let id = Mat4::IDENTITY.to_cols_array();
    m.to_cols_array()
        .iter()
        .zip(id.iter())
        .any(|(a, b)| (a - b).abs() > 1e-4)
}

fn classify_mesh_filename(fname: &str) -> (ImportedMeshRole, [f32; 3], f32, bool) {
    let lo = fname.to_ascii_lowercase();
    if lo.contains("gingiva") || lo.contains("gum") {
        (ImportedMeshRole::Gingiva, [0.88, 0.58, 0.64], 0.85, true)
    } else if lo.contains("partialframework") || lo.contains("framework") || lo.contains("bar") {
        (ImportedMeshRole::Framework, [0.70, 0.74, 0.78], 1.00, true)
    } else if lo.contains("_cad.")
        || lo.contains("-cad.")
        || lo.contains("bridge")
        || lo.contains("crown")
        || lo.contains("pontic")
        || lo.contains("coping")
        || lo.contains("veneer")
        || lo.contains("inlay")
        || lo.contains("onlay")
        || lo.contains("toothmodel")
        || lo.contains("abutment")
    {
        (ImportedMeshRole::Restoration, [0.96, 0.94, 0.87], 1.00, true)
    } else if lo.contains("bite") || lo.contains("buccal") || lo.contains("occlus") {
        (ImportedMeshRole::BiteScan, [0.78, 0.84, 0.90], 0.45, false)
    } else if lo.contains("preop") || lo.contains("situ") || lo.contains("waxup") {
        (ImportedMeshRole::PreopScan, [0.75, 0.88, 0.84], 0.55, false)
    } else if lo.contains("upperjaw") || lo.contains("upper") || lo.contains("maxil") {
        (ImportedMeshRole::MaxillaScan, [0.89, 0.84, 0.78], 0.85, true)
    } else if lo.contains("lowerjaw") || lo.contains("lower") || lo.contains("mandib") {
        (ImportedMeshRole::MandibleScan, [0.91, 0.85, 0.75], 0.85, true)
    } else if lo.contains("antag") {
        (ImportedMeshRole::MaxillaScan, [0.85, 0.80, 0.90], 0.55, true)
    } else {
        (ImportedMeshRole::Auxiliary, [0.90, 0.86, 0.80], 0.85, true)
    }
}

fn merge_tooth_spec(dst: &mut ImportedToothSpec, src: &ImportedToothSpec) {
    if dst.reconstruction_type.is_empty() && !src.reconstruction_type.is_empty() {
        dst.reconstruction_type = src.reconstruction_type.clone();
    }
    if dst.implant_type.is_empty() && !src.implant_type.is_empty() {
        dst.implant_type = src.implant_type.clone();
    }
    dst.connect_to_mesial |= src.connect_to_mesial;
    if dst.shade.is_empty() && !src.shade.is_empty() {
        dst.shade = src.shade.clone();
    }
    if dst.material_hint.is_empty() && !src.material_hint.is_empty() {
        dst.material_hint = src.material_hint.clone();
    }
    if dst.insertion_axis.is_none() && src.insertion_axis.is_some() {
        dst.insertion_axis = src.insertion_axis;
    }
    if dst.center.is_none() && src.center.is_some() {
        dst.center = src.center;
    }
    if dst.margin_points.is_empty() && !src.margin_points.is_empty() {
        dst.margin_points = src.margin_points.clone();
    }
    for (k, &v) in &src.params {
        dst.params.entry(k.clone()).or_insert(v);
    }
    if dst.tooth_model_filename.is_none() && src.tooth_model_filename.is_some() {
        dst.tooth_model_filename = src.tooth_model_filename.clone();
    }
    if dst.tooth_model_matrix.is_none() && src.tooth_model_matrix.is_some() {
        dst.tooth_model_matrix = src.tooth_model_matrix;
    }
}

/// Recolecta metadatos completos y todas las mallas de escena asociadas a un archivo portable
/// (`.dentalProject`, `.constructionInfo`, `.dentalCAD`, `.partialCAD`, `.partialInfo`, `.scanInfo`).
pub fn collect_external_scene_bundle(entry_path: &Path) -> Result<ExternalSceneBundle, String> {
    if !entry_path.is_file() {
        return Err(format!("El archivo no existe: {:?}", entry_path));
    }
    let dir = entry_path
        .parent()
        .ok_or_else(|| "No se pudo determinar la carpeta del archivo.".to_string())?;
    let ext = entry_path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let stem = entry_path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("Caso_Importado")
        .to_string();

    let mut bundle = ExternalSceneBundle {
        title: stem.clone(),
        source_kind: ext.clone(),
        upper_jaw_matrix: Mat4::IDENTITY,
        lower_jaw_matrix: Mat4::IDENTITY,
        ..Default::default()
    };

    // Descubrir archivos compañeros en la misma carpeta del caso
    let mut sibling_projects: Vec<PathBuf> = Vec::new();
    let mut sibling_cinfos: Vec<PathBuf> = Vec::new();
    let mut sibling_pinfos: Vec<PathBuf> = Vec::new();
    let mut sibling_sinfos: Vec<PathBuf> = Vec::new();
    let mut sibling_matrices: Vec<PathBuf> = Vec::new();
    let mut sibling_implants: Vec<PathBuf> = Vec::new();
    let mut sibling_meshes: Vec<PathBuf> = Vec::new();

    if let Ok(entries) = fs::read_dir(dir) {
        for e in entries.flatten() {
            let p = e.path();
            if !p.is_file() {
                continue;
            }
            let pext = p
                .extension()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            match pext.as_str() {
                "dentalproject" => sibling_projects.push(p),
                "constructioninfo" => sibling_cinfos.push(p),
                "partialinfo" => sibling_pinfos.push(p),
                "scaninfo" => sibling_sinfos.push(p),
                "matrix4" => sibling_matrices.push(p),
                "implantposition" => sibling_implants.push(p),
                "stl" | "obj" | "ply" | "eoff" | "off" => sibling_meshes.push(p),
                _ => {}
            }
        }
    }
    sibling_projects.sort();
    sibling_cinfos.sort();
    sibling_pinfos.sort();
    sibling_sinfos.sort();
    sibling_matrices.sort();
    sibling_implants.sort();
    sibling_meshes.sort();

    // 1. Si el archivo de entrada es .dentalCAD, leer su flujo binario [MS-NRBF]
    if ext == "dentalcad" {
        if let Ok(bytes) = fs::read(entry_path) {
            if let Ok(cad) = parse_dental_cad_scene_bytes(&bytes) {
                if !cad.patient_name.is_empty() {
                    bundle.patient_name = cad.patient_name;
                }
                if !cad.doctor_name.is_empty() {
                    bundle.doctor_name = cad.doctor_name;
                }
                if !cad.notes.is_empty() {
                    bundle.notes = cad.notes;
                }
                if let Some(m) = cad.upper_jaw_matrix {
                    bundle.upper_jaw_matrix = m;
                }
                if let Some(m) = cad.lower_jaw_matrix {
                    bundle.lower_jaw_matrix = m;
                }
                for (fdi, spec) in &cad.teeth {
                    let dst = bundle.teeth.entry(*fdi).or_insert_with(|| ImportedToothSpec {
                        fdi: *fdi,
                        ..Default::default()
                    });
                    merge_tooth_spec(dst, spec);
                }
                // Si el .dentalCAD embebe una copia del .dentalProject en _LoadedFiles, aprovecharla!
                for (ef_name, ef_bytes) in &cad.embedded_files {
                    if ef_name.to_ascii_lowercase().ends_with(".dentalproject") {
                        if let Ok(txt) = std::str::from_utf8(ef_bytes) {
                            if let Ok(proj) = parse_dental_project_xml(txt) {
                                apply_project_to_bundle(&mut bundle, &proj);
                            }
                        }
                    }
                }
            }
        }
    } else if ext == "partialcad" {
        // Verificar cabecera de texto plano FreeStyle Workspace (FWP)
        if let Ok(mut f) = fs::File::open(entry_path) {
            use std::io::Read;
            let mut head = [0u8; 512];
            if let Ok(n) = f.read(&mut head) {
                let txt = String::from_utf8_lossy(&head[..n]);
                if let Some(ver) = txt.lines().find(|l| l.starts_with("version ")) {
                    if bundle.notes.is_empty() {
                        bundle.notes = format!("Espacio de trabajo parcial ({})", ver.trim());
                    }
                }
            }
        }
    }

    // 2. Leer .dentalProject (el archivo seleccionado o el compañero en la carpeta)
    let project_path = if ext == "dentalproject" {
        Some(entry_path.to_path_buf())
    } else {
        sibling_projects.first().cloned()
    };
    if let Some(pp) = project_path {
        if let Ok(txt) = fs::read_to_string(&pp) {
            if let Ok(proj) = parse_dental_project_xml(&txt) {
                apply_project_to_bundle(&mut bundle, &proj);
            }
        }
    }

    // 3. Leer .constructionInfo (el seleccionado o el compañero)
    let mut cinfo_parsed: Option<ParsedConstructionInfo> = None;
    let cinfo_path = if ext == "constructioninfo" {
        Some(entry_path.to_path_buf())
    } else {
        sibling_cinfos.first().cloned()
    };
    if let Some(cp) = cinfo_path {
        if let Ok(txt) = fs::read_to_string(&cp) {
            if let Ok(ci) = parse_construction_info_xml(&txt) {
                if bundle.notes.is_empty() && !ci.notes.is_empty() {
                    bundle.notes = ci.notes.clone();
                }
                for (fdi, spec) in &ci.teeth {
                    let dst = bundle.teeth.entry(*fdi).or_insert_with(|| ImportedToothSpec {
                        fdi: *fdi,
                        ..Default::default()
                    });
                    merge_tooth_spec(dst, spec);
                    if bundle.primary_margin_curve.is_empty() && spec.margin_points.len() >= 4 {
                        bundle.primary_margin_curve = spec.margin_points.clone();
                    }
                }
                cinfo_parsed = Some(ci);
            }
        }
    }

    // 4. Leer .partialInfo (el seleccionado o todos los compañeros)
    let mut partial_files: Vec<ParsedPartialFile> = Vec::new();
    let pinfo_targets: Vec<PathBuf> = if ext == "partialinfo" {
        vec![entry_path.to_path_buf()]
    } else {
        sibling_pinfos.clone()
    };
    for pip in &pinfo_targets {
        if let Ok(txt) = fs::read_to_string(pip) {
            if let Ok(pi) = parse_partial_info_xml(&txt) {
                partial_files.extend(pi.files);
            }
        }
    }

    // 5. Leer .scanInfo si fue el archivo seleccionado o compañero
    let mut scaninfo_refs: Vec<String> = Vec::new();
    let sinfo_path = if ext == "scaninfo" {
        Some(entry_path.to_path_buf())
    } else {
        sibling_sinfos.first().cloned()
    };
    if let Some(sp) = sinfo_path {
        if let Ok(txt) = fs::read_to_string(&sp) {
            if let Ok(refs) = parse_scan_info_xml(&txt) {
                scaninfo_refs = refs;
            }
        }
    }

    // 6. Leer matrices auxiliares (.matrix4) y posiciones de implantes (.implantPosition)
    let mut named_matrices: HashMap<String, Mat4> = HashMap::new();
    for mp in &sibling_matrices {
        if let Ok(txt) = fs::read_to_string(mp) {
            if let Ok(mat) = parse_matrix4_xml(&txt) {
                if let Some(st) = mp.file_stem().and_then(|s| s.to_str()) {
                    named_matrices.insert(st.to_ascii_lowercase(), mat);
                }
            }
        }
    }
    for ip in &sibling_implants {
        if let Ok(txt) = fs::read_to_string(ip) {
            if let Ok(imp) = parse_implant_position_xml(&txt) {
                bundle.implant_positions.push(imp);
            }
        }
    }

    // 7. Resolver todas las mallas 3D de la escena evitando duplicados
    let mut added_paths: HashSet<PathBuf> = HashSet::new();
    let mut push_mesh = |path: PathBuf,
                         label: String,
                         role: ImportedMeshRole,
                         tint: [f32; 3],
                         opacity: f32,
                         visible: bool,
                         transform: Mat4,
                         tooth_numbers: Vec<i32>| {
        let canon = fs::canonicalize(&path).unwrap_or_else(|_| path.clone());
        if !path.is_file() || !added_paths.insert(canon) {
            return;
        }
        bundle.meshes.push(ImportedMeshEntry {
            label,
            path,
            role,
            tint,
            opacity,
            visible,
            transform,
            tooth_numbers,
        });
    };

    // 7a. Archivos construidos explícitamente en .constructionInfo
    if let Some(ref ci) = cinfo_parsed {
        for cf in &ci.construction_files {
            let p = dir.join(&cf.filename);
            if p.is_file() {
                let (default_role, default_tint, default_op, default_vis) =
                    classify_mesh_filename(&cf.filename);
                let pt_lo = cf.part_type.to_ascii_lowercase();
                let (role, tint, op) = if pt_lo.contains("gingiva") {
                    (ImportedMeshRole::Gingiva, [0.88, 0.58, 0.64], 0.85)
                } else if pt_lo.contains("partial") || pt_lo.contains("framework") {
                    (ImportedMeshRole::Framework, [0.70, 0.74, 0.78], 1.00)
                } else if pt_lo.contains("bridge")
                    || pt_lo.contains("crown")
                    || pt_lo.contains("pontic")
                    || pt_lo.contains("coping")
                {
                    (ImportedMeshRole::Restoration, [0.96, 0.94, 0.87], 1.00)
                } else {
                    (default_role, default_tint, default_op)
                };
                let label = if !cf.part_name.is_empty() {
                    cf.part_name.clone()
                } else {
                    cf.filename.clone()
                };
                push_mesh(
                    p,
                    label,
                    role,
                    tint,
                    op,
                    default_vis,
                    Mat4::IDENTITY,
                    cf.tooth_numbers.clone(),
                );
            }
        }
        // 7b. Escaneos listados en .constructionInfo
        for sf in &ci.scan_files {
            let p = dir.join(&sf.filename);
            if p.is_file() {
                let (role, tint, op, vis) = classify_mesh_filename(&sf.filename);
                push_mesh(
                    p,
                    sf.filename.clone(),
                    role,
                    tint,
                    op,
                    vis,
                    sf.transform,
                    Vec::new(),
                );
            }
        }
    }

    // 7c. Archivos listados en .partialInfo con sus matrices 4×4 exactas
    for pf in &partial_files {
        let p = dir.join(&pf.filename);
        if p.is_file() {
            let (role, tint, op, vis) = classify_mesh_filename(&pf.filename);
            push_mesh(
                p,
                pf.filename.clone(),
                role,
                tint,
                op,
                vis,
                pf.transform,
                Vec::new(),
            );
        }
    }

    // 7d. Referencias de .scanInfo
    for sref in &scaninfo_refs {
        let p = dir.join(sref);
        if p.is_file() && is_supported_mesh_path(&p) {
            let (role, tint, op, vis) = classify_mesh_filename(sref);
            push_mesh(
                p,
                sref.clone(),
                role,
                tint,
                op,
                vis,
                Mat4::IDENTITY,
                Vec::new(),
            );
        }
    }

    // 7e. Resto de mallas 3D en la carpeta del caso (escaneos upper/lower/antagonist/mallas CAD)
    for mp in &sibling_meshes {
        let fname = mp
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("Malla.stl")
            .to_string();
        let mstem_lo = mp
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        let (role, tint, op, vis) = classify_mesh_filename(&fname);
        let mat = named_matrices
            .get(&mstem_lo)
            .copied()
            .unwrap_or(Mat4::IDENTITY);
        push_mesh(mp.clone(), fname, role, tint, op, vis, mat, Vec::new());
    }

    if bundle.patient_name.is_empty() {
        bundle.patient_name = stem;
    }

    Ok(bundle)
}

fn apply_project_to_bundle(bundle: &mut ExternalSceneBundle, proj: &ParsedDentalProject) {
    if bundle.patient_name.is_empty() && !proj.patient_name.is_empty() {
        bundle.patient_name = proj.patient_name.clone();
    }
    if bundle.doctor_name.is_empty() && !proj.doctor_name.is_empty() {
        bundle.doctor_name = proj.doctor_name.clone();
    }
    if bundle.notes.is_empty() && !proj.notes.is_empty() {
        bundle.notes = proj.notes.clone();
    }
    if bundle.default_shade.is_empty() && !proj.default_shade.is_empty() {
        bundle.default_shade = proj.default_shade.clone();
    }
    for (fdi, spec) in &proj.teeth {
        let dst = bundle.teeth.entry(*fdi).or_insert_with(|| ImportedToothSpec {
            fdi: *fdi,
            ..Default::default()
        });
        merge_tooth_spec(dst, spec);
    }
}

/// Importa un proyecto o escena dental portable (`.dentalProject`, `.constructionInfo`,
/// `.dentalCAD`, `.partialCAD`, `.partialInfo`, `.scanInfo`) creando un `DentalCase`
/// completamente editable en `CaseManager` (odontograma, puente, parámetros, escaneos, ejes y márgenes).
pub fn import_external_case_into_case_manager(
    entry_path: &Path,
    case_manager: &CaseManager,
) -> Result<(DentalCase, ExternalSceneBundle), String> {
    let bundle = collect_external_scene_bundle(entry_path)?;

    // Construir mapa de conexiones de puente a partir de `connect_to_mesial`
    let mut adjacency: BTreeMap<i32, Vec<i32>> = BTreeMap::new();
    for (&fdi, spec) in &bundle.teeth {
        if spec.connect_to_mesial {
            if let Some(mes) = mesial_neighbor_fdi(fdi) {
                if bundle.teeth.contains_key(&mes) {
                    let e1 = adjacency.entry(fdi).or_default();
                    if !e1.contains(&mes) {
                        e1.push(mes);
                    }
                    let e2 = adjacency.entry(mes).or_default();
                    if !e2.contains(&fdi) {
                        e2.push(fdi);
                    }
                }
            }
        }
    }

    // Construir unidades FDI editables
    let mut units: BTreeMap<i32, ToothRestorationUnit> = BTreeMap::new();
    for (&fdi, spec) in &bundle.teeth {
        let mut conn = adjacency.get(&fdi).cloned().unwrap_or_default();
        conn.sort_unstable();
        let Some(proc_type) = map_reconstruction_type_to_apex(&spec.reconstruction_type, !conn.is_empty()) else {
            continue;
        };
        let mat_name = map_material_hint_to_apex(&spec.material_hint);
        let shade = map_shade_to_vita(if spec.shade.is_empty() {
            &bundle.default_shade
        } else {
            &spec.shade
        });
        let mut u = ToothRestorationUnit::from_material_preset(fdi, proc_type, mat_name, shade, conn);

        // Aplicar parámetros clínicos importados cuando estén presentes
        if let Some(&cg) = spec.params.get("CementGap") {
            u.design_params.cement_gap_mm = cg.clamp(0.0, 0.25);
        }
        if let Some(&mt) = spec.params.get("MinThickness") {
            u.design_params.min_thickness_mm = mt.clamp(0.25, 2.5);
        }
        if let Some(&da) = spec.params.get("DistanceToAntagonist") {
            u.design_params.occlusal_contact_offset_mm = da.clamp(-0.5, 1.5);
        }
        if let Some(&dn) = spec.params.get("DistanceToNeighbor") {
            u.design_params.proximal_contact_offset_mm = dn.clamp(-0.5, 1.0);
        }
        if !spec.implant_type.is_empty() && !spec.implant_type.eq_ignore_ascii_case("none") {
            if u.supports_implant_channel() {
                u.implant_config.enabled = true;
            }
        }
        if let Some(ax) = spec.insertion_axis {
            let n = ax.normalize_or_zero();
            if n.length_squared() > 0.5 {
                u.insertion_axis = [n.x, n.y, n.z];
                u.insertion_axis_set = true;
            }
        }
        if spec.margin_points.len() >= 4 {
            u.margin_points = spec.margin_points.iter().map(|p| [p.x, p.y, p.z]).collect();
            let stride = (spec.margin_points.len() / 16).max(1);
            u.margin_control_points = spec
                .margin_points
                .iter()
                .step_by(stride)
                .map(|p| [p.x, p.y, p.z])
                .collect();
        }
        units.insert(fdi, u);
    }

    // Si no había piezas restaurables (ej. caso solo de escaneo o parcial puro), crear unidad por defecto
    let has_upper_scan = bundle
        .meshes
        .iter()
        .any(|m| m.role == ImportedMeshRole::MaxillaScan);
    let has_lower_scan = bundle
        .meshes
        .iter()
        .any(|m| m.role == ImportedMeshRole::MandibleScan);

    if units.is_empty() {
        let default_fdi = if has_upper_scan && !has_lower_scan { 16 } else { 36 };
        let u = ToothRestorationUnit::from_material_preset(
            default_fdi,
            "Corona Individual",
            APEX_MATERIAL_PRESETS[0].name,
            map_shade_to_vita(&bundle.default_shade),
            Vec::new(),
        );
        units.insert(default_fdi, u);
    }

    let primary_fdi = *units.keys().next().unwrap_or(&36);
    let rest_desc = units
        .get(&primary_fdi)
        .map(|u| format!("{} — {}", u.process_type, u.material))
        .unwrap_or_else(|| "Corona Individual".to_string());
    let shade = map_shade_to_vita(&bundle.default_shade);

    let mut case = case_manager.create_case(
        &bundle.patient_name,
        &bundle.doctor_name,
        primary_fdi,
        &rest_desc,
        shade,
        &bundle.notes,
        units,
    )?;

    // Importar escaneos resueltos (maxilla, mandible, bite), aplicando matriz si no es identidad
    let mut imported_max = false;
    let mut imported_mand = false;
    let mut imported_bite = false;

    for entry in &bundle.meshes {
        let target_key = match entry.role {
            ImportedMeshRole::MaxillaScan if !imported_max => {
                imported_max = true;
                Some("maxilla")
            }
            ImportedMeshRole::MandibleScan if !imported_mand => {
                imported_mand = true;
                Some("mandible")
            }
            ImportedMeshRole::BiteScan if !imported_bite => {
                imported_bite = true;
                Some("bite")
            }
            _ => None,
        };
        if let Some(scan_key) = target_key {
            let _ = import_transformed_scan(case_manager, &mut case, scan_key, &entry.path, entry.transform);
        }
    }

    // Si solo había una malla auxiliar (ej. `<case>.stl` sin sufijo upper/lower), importarla en el arco de trabajo
    if !imported_max && !imported_mand {
        if let Some(aux) = bundle
            .meshes
            .iter()
            .find(|m| m.role == ImportedMeshRole::Auxiliary)
            .or_else(|| bundle.meshes.first())
        {
            let target_key = if primary_fdi < 30 { "maxilla" } else { "mandible" };
            let _ = import_transformed_scan(case_manager, &mut case, target_key, &aux.path, aux.transform);
        }
    }

    // Guardar matrices de arcadas si la escena contenía alineación específica
    if is_non_identity_mat4(bundle.upper_jaw_matrix) {
        case.occlusion_config
            .set_arch_mat4("maxilla", bundle.upper_jaw_matrix);
    }
    if is_non_identity_mat4(bundle.lower_jaw_matrix) {
        case.occlusion_config
            .set_arch_mat4("mandible", bundle.lower_jaw_matrix);
    }

    case.set_active_tooth(primary_fdi);
    case_manager.save_case(&mut case)?;
    Ok((case, bundle))
}

fn import_transformed_scan(
    case_manager: &CaseManager,
    case: &mut DentalCase,
    scan_key: &str,
    source_path: &Path,
    transform: Mat4,
) -> Result<(), String> {
    if !is_non_identity_mat4(transform) {
        case_manager.import_scan(case, scan_key, source_path)?;
        return Ok(());
    }
    let mut mesh = TriMeshData::load_from_path(source_path)?;
    mesh.transform_mat4(transform);
    let case_dir = case_manager.get_case_dir(&case.case_id);
    let (raw_rel, work_rel) = if mesh.has_vertex_colors() {
        let r = format!("raw/{}.ply", scan_key);
        let w = format!("working/{}_work.ply", scan_key);
        mesh.save_ply_binary(&case_dir.join(&r))?;
        mesh.save_ply_binary(&case_dir.join(&w))?;
        (r, w)
    } else {
        let r = format!("raw/{}.stl", scan_key);
        let w = format!("working/{}_work.stl", scan_key);
        mesh.save_stl_binary(&case_dir.join(&r))?;
        mesh.save_stl_binary(&case_dir.join(&w))?;
        (r, w)
    };
    case.scans_raw.insert(scan_key.to_string(), Some(raw_rel));
    case.scans_working.insert(scan_key.to_string(), Some(work_rel));
    case.scans_trimmed.insert(scan_key.to_string(), None);
    Ok(())
}
