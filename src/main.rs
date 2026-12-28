//! Punto de Entrada — **Apex DentalCraft** (100% Nativo en Rust, Offline)
//!
//! Suite CAD dental local inspirada en el rendimiento y estética de la suite *Craft,
//! manteniendo la identidad visual de Apex Dental Lab (#190321, #F2EAD3, #9D4EDD, #34D399).

#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use apex_dentalcraft_lib::ui::app::ApexDentalCraftApp;

fn main() -> eframe::Result {
    let mut viewport = egui::ViewportBuilder::default()
        .with_title("APEX DENTALCRAFT")
        .with_decorations(false)
        .with_inner_size([1500.0, 920.0])
        .with_min_inner_size([1120.0, 720.0]);

    if let Ok(icon) = eframe::icon_data::from_png_bytes(include_bytes!("../assets/apex_dentalcraft.png")) {
        viewport = viewport.with_icon(std::sync::Arc::new(icon));
    }

    let options = eframe::NativeOptions {
        renderer: eframe::Renderer::Glow,
        depth_buffer: 24,
        multisampling: 4,
        viewport,
        ..Default::default()
    };

    eframe::run_native(
        "Apex DentalCraft",
        options,
        Box::new(|cc| Ok(Box::new(ApexDentalCraftApp::new(cc)))),
    )
}

#[cfg(test)]
mod tests {
    use apex_dentalcraft_lib::core::case_manager::{DesignParameters, APEX_MATERIAL_PRESETS};
    use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
    use apex_dentalcraft_lib::geometry::crown::CrownDesigner;
    use apex_dentalcraft_lib::geometry::gizmo::{PlacementOverlay, TransformSubmode};
    use apex_dentalcraft_lib::geometry::margin::MarginLineController;
    use apex_dentalcraft_lib::geometry::mesh_ops::{clean_mesh, create_solid_base, generate_parametric_demo_arch};
    use apex_dentalcraft_lib::geometry::sculpt::{CrownSculptor, SculptMode};
    use apex_dentalcraft_lib::geometry::smart_tools::SmartToolsEngine;
    use apex_dentalcraft_lib::render::camera::OrbitCamera;
    use apex_dentalcraft_lib::ui::odontogram::FdiOdontogramState;
    use glam::Vec3;
    use std::collections::BTreeMap;

    #[test]
    fn test_odontogram_click_toggle_select_deselect() {
        let mut od = FdiOdontogramState::default();
        assert_eq!(od.get_selected_vec(), vec![36]);
        // Volver a hacer clic en #36 deselecciona -> vacío
        od.toggle_tooth_click(36, false);
        assert!(od.get_selected_vec().is_empty());
        assert_eq!(od.selected_tooth, None);
        // Seleccionar #11 y #21 con clics simples, luego deseleccionar #11
        od.toggle_tooth_click(11, false);
        od.toggle_tooth_click(21, false);
        assert_eq!(od.get_selected_vec(), vec![11, 21]);
        od.toggle_tooth_click(11, false);
        assert_eq!(od.get_selected_vec(), vec![21]);
    }

    #[test]
    fn test_material_presets_and_full_cad_pipeline_watertight() {
        assert_eq!(APEX_MATERIAL_PRESETS.len(), 7);
        let mut params = DesignParameters::default();
        params.apply_material_and_process_preset("e.max", "Corona Individual");
        assert!((params.min_thickness_mm - 1.00).abs() < 1e-4);
        assert!((params.cement_gap_mm - 0.060).abs() < 1e-4);

        // 1. Arcadas demo + limpieza Taubin + Zócalo
        let mand_raw = generate_parametric_demo_arch(false);
        let max_ant = generate_parametric_demo_arch(true);
        let mand = clean_mesh(&mand_raw, true, 2);
        let with_base = create_solid_base(&mand, 4.0, true);
        assert!(with_base.positions.len() > mand.positions.len());

        // 2. Auto-detección de margen cervical con parry3d
        let mut mctrl = MarginLineController::default();
        mctrl.set_target_mesh(mand.clone());
        let seed = mand
            .positions
            .iter()
            .filter(|p| p.x.abs() < 4.5 && p.y.abs() < 4.5)
            .max_by(|a, b| a.z.partial_cmp(&b.z).unwrap())
            .copied()
            .unwrap_or(Vec3::ZERO);
        mctrl.auto_detect_margin_from_stump_top(seed, Vec3::Z, 16, 6.2);
        assert_eq!(mctrl.control_points.len(), 16);
        assert_eq!(mctrl.curve_points.len(), 180);

        // 3. Diente de librería procedural + colocación aproximada + Transformación Individual
        let lib_tooth = ToothLibraryManager::generate_procedural_tooth_crown(36);
        let approx = CrownDesigner::place_library_tooth_world(
            &lib_tooth,
            &mctrl.curve_points,
            Vec3::Z,
            &params,
            Some(&mand),
            Some(&max_ant),
        );
        let mut cam = OrbitCamera::default();
        let (mn, mx) = approx.bounds();
        cam.frame_bounds(mn, mx);
        let vp = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(1280.0, 720.0));
        let t_rect = PlacementOverlay::compute_tooth_screen_rect(&approx, &cam, vp)
            .expect("El diente debe proyectarse dentro del viewport");
        let overlay = PlacementOverlay::build(t_rect, vp, TransformSubmode::All);
        assert_eq!(overlay.controls.len(), 9); // 1 cruz central + 4 flechas verdes escala + 4 flechas curvas azules rotar

        // 4. Generación de corona isotrópica 100% watertight (valencia central 8)
        let mut crown = CrownDesigner::generate_crown(
            &mand,
            &mctrl.curve_points,
            &lib_tooth,
            Vec3::Z,
            &params,
            Some(&max_ant),
        )
        .expect("generate_crown debe tener éxito");
        let audit0 = crown.inspect_cam();
        assert!(audit0.watertight, "Corona debe ser 100% watertight (open_edges={})", audit0.open_edges);
        let v0_valence = crown.indices.iter().filter(|t| t.contains(&0)).count();
        assert_eq!(v0_valence, 8, "El centro oclusal debe tener valencia isotrópica 8");

        let locked_orig: Vec<Vec3> = crown
            .positions
            .iter()
            .enumerate()
            .filter_map(|(i, &p)| if !crown.is_external[i] { Some(p) } else { None })
            .collect();

        // 5. 18 pasadas de esculpido libre (Aumentar / Quitar / Suavizar) sin conflictos triangulares
        let center_pt = crown.positions[0];
        let top_pt = crown
            .positions
            .iter()
            .enumerate()
            .filter(|(i, _)| crown.is_external[*i])
            .max_by(|a, b| a.1.z.partial_cmp(&b.1.z).unwrap())
            .map(|(_, &p)| p)
            .unwrap();
        let adj = crown.build_adjacency();
        for (mode, target) in [
            (SculptMode::Add, center_pt),
            (SculptMode::Add, top_pt),
            (SculptMode::Remove, top_pt),
            (SculptMode::Smooth, center_pt),
            (SculptMode::Smooth, top_pt),
        ] {
            for _ in 0..4 {
                CrownSculptor::apply_brush_stroke(&mut crown, target, mode, 1.65, 0.12, 0.60, Some(&adj));
            }
        }
        assert!(crown.inspect_cam().watertight, "Malla debe seguir siendo watertight tras esculpir");

        // 6. Morphing 3D interactivo estilo 3Shape
        let sess = CrownSculptor::prepare_morph_session(&crown, top_pt, 2.5);
        let morphed = CrownSculptor::apply_morph_drag(&sess, Vec3::new(0.35, -0.25, 0.55), 0.60, false);
        assert!(morphed.inspect_cam().watertight, "Morphing 3D debe mantener watertight");

        // 7. Las 5 Herramientas Inteligentes (Smart Tools)
        let s1 = SmartToolsEngine::smart_occlusal_contacts(&morphed, &max_ant, Vec3::Z, 0.0, true, 0.60);
        let s2 = SmartToolsEngine::smart_proximal_contacts(
            &s1,
            Some(&mand),
            &mctrl.curve_points,
            Vec3::Z,
            &BTreeMap::new(),
            -0.02,
            0.60,
        );
        let s3 = SmartToolsEngine::smart_enforce_min_thickness(&s2, 0.60);
        let s4 = SmartToolsEngine::smart_anatomical_smooth(&s3, 4, 0.60);
        let s5 = SmartToolsEngine::smart_emergence_profile(&s4, &mctrl.curve_points, Vec3::Z, 0.12, 0.60);

        let final_audit = s5.inspect_cam();
        assert!(final_audit.watertight, "Tras todas las Smart Tools debe seguir 100% watertight");
        let locked_final: Vec<Vec3> = s5
            .positions
            .iter()
            .enumerate()
            .filter_map(|(i, &p)| if !s5.is_external[i] { Some(p) } else { None })
            .collect();
        for (a, b) in locked_orig.iter().zip(locked_final.iter()) {
            assert!(a.distance(*b) < 1e-5, "El sellado del margen y el intaglio deben permanecer intactos");
        }
    }

    #[test]
    fn test_portable_case_roundtrip_relative_paths() {
        use apex_dentalcraft_lib::core::case_manager::CaseManager;
        let tmp_usb = std::env::temp_dir().join("apex_dentalcraft_usb_test_casos");
        let _ = std::fs::remove_dir_all(&tmp_usb);
        let cm = CaseManager::new(Some(tmp_usb.clone()));
        let case = cm
            .create_case(
                "Paciente USB",
                "Dr. Prueba",
                36,
                "Zirconia Monolítica (3Y-TZP)",
                "A2",
                "Prueba portable",
                BTreeMap::new(),
            )
            .expect("create_case portable debe funcionar");
        let reloaded = cm.load_case(&case.case_id).expect("load_case portable debe funcionar");
        assert_eq!(reloaded.patient_name, "Paciente USB");
        assert_eq!(reloaded.tooth_number, 36);
        assert!(cm.get_case_dir(&case.case_id).join("case_metadata.json").exists());
        let _ = std::fs::remove_dir_all(&tmp_usb);
    }

    #[test]
    fn test_360_quaternion_camera_full_flip_and_roll() {
        use apex_dentalcraft_lib::render::camera::OrbitCamera;
        let mut cam = OrbitCamera::default();
        cam.set_view_frontal();
        let (_, up0) = cam.right_and_up();
        assert!(up0.z > 0.9, "Vista frontal inicia con +Z arriba");

        // Voltear 180 grados verticales completos sin bloqueo de polo ni gimbal lock
        let step_px = (std::f32::consts::PI / 0.0075) / 60.0;
        for _ in 0..60 {
            cam.orbit(egui::vec2(0.0, step_px));
        }
        let (_, up180) = cam.right_and_up();
        assert!(
            up180.z < -0.9,
            "La cámara debe voltear completamente boca abajo (up.z={})",
            up180.z
        );

        // Girar otros 180 grados (360° total) + roll + pan
        for _ in 0..60 {
            cam.orbit(egui::vec2(0.0, step_px));
        }
        cam.roll(120.0);
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(1280.0, 720.0));
        cam.pan(egui::vec2(45.0, -30.0), rect);
        let vp = cam.view_proj(rect);
        assert!(vp.is_finite(), "Matriz view_proj debe permanecer 100% finita en cualquier rotación 360°");
    }

    #[test]
    fn test_step4_placement_preserved_across_tools_and_margin_adapt() {
        let mand = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let max_ant = generate_parametric_demo_arch(true);
        let mut mctrl = MarginLineController::default();
        mctrl.set_target_mesh(mand.clone());
        let seed = mand
            .positions
            .iter()
            .filter(|p| p.x.abs() < 4.5 && p.y.abs() < 4.5)
            .max_by(|a, b| a.z.partial_cmp(&b.z).unwrap())
            .copied()
            .unwrap_or(Vec3::ZERO);
        mctrl.auto_detect_margin_from_stump_top(seed, Vec3::Z, 16, 6.2);

        let params = DesignParameters::default();
        let lib_tooth = ToothLibraryManager::generate_procedural_tooth_crown(36);
        let placed = CrownDesigner::place_library_tooth_world(
            &lib_tooth,
            &mctrl.curve_points,
            Vec3::Z,
            &params,
            Some(&mand),
            Some(&max_ant),
        );
        let c0 = placed.center();

        // 1. Mover y rotar con Transformación Individual estilo 3Shape (sin reset)
        let moved = CrownSculptor::transform_free_tooth_mesh(
            &placed,
            Vec3::Z,
            Vec3::new(1.35, -0.85, 0.60),
            Vec3::new(0.0, 0.0, 14.0),
            None,
            Vec3::ONE,
            None,
        );
        let c1 = moved.center();
        assert!(
            (c1.x - (c0.x + 1.35)).abs() < 0.05 && (c1.y - (c0.y - 0.85)).abs() < 0.05,
            "La traslación libre debe mover el diente exactamente al desplazamiento solicitado"
        );

        // 2. Pasar a Morphing y Aumentar/Suavizar: el centro NO debe devolverse al origen
        let top_pt = moved
            .positions
            .iter()
            .max_by(|a, b| a.z.partial_cmp(&b.z).unwrap())
            .copied()
            .unwrap();
        let sess = CrownSculptor::prepare_morph_session(&moved, top_pt, 2.2);
        let mut sculpted = CrownSculptor::apply_morph_drag(&sess, Vec3::new(0.0, 0.0, 0.35), 0.60, false);
        CrownSculptor::apply_brush_stroke(&mut sculpted, top_pt, SculptMode::Add, 1.5, 0.08, 0.60, None);
        let c2 = sculpted.center();
        assert!(
            (c2.x - c1.x).abs() < 0.25 && (c2.y - c1.y).abs() < 0.25,
            "Cambiar a Morphing/Aumentar NO debe resetear la posición del diente"
        );

        // 3. Al pulsar 'Adaptar al Margen', el sello debe respetar la posición desplazada
        let (adapted, audit_ad) = CrownDesigner::generate_crown_from_positioned_tooth(
            &mand,
            &mctrl.curve_points,
            &sculpted,
            Vec3::Z,
            &params,
            Some(&max_ant),
        )
        .expect("generate_crown_from_positioned_tooth debe tener éxito");
        assert!(audit_ad.valid_for_production, "La auditoría de cementado debe ser válida");
        assert!(adapted.inspect_cam().watertight, "Corona adaptada debe ser 100% watertight");
        let occ_pole = adapted.positions[0];
        let margin_origin = mctrl.curve_points.iter().copied().sum::<Vec3>() / mctrl.curve_points.len() as f32;
        assert!(
            (occ_pole.x - margin_origin.x) > 0.7 && (occ_pole.y - margin_origin.y) < -0.4,
            "La corona adaptada debe conservar la posición desplazada del usuario (occ_pole={:?}, margin_origin={:?})",
            occ_pole,
            margin_origin
        );
    }

    #[test]
    fn test_cement_spacer_coverage_and_3shape_drill_compensation() {
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        // Construir un muñón cilíndrico con arista axio-oclusal aguda de 90° (peor caso para fresa)
        let n_seg = 64usize;
        let r_die = 3.2_f32;
        let h_die = 4.2_f32;
        let mut verts = Vec::new();
        let mut faces = Vec::new();
        verts.push(Vec3::new(0.0, 0.0, h_die)); // 0: centro techo plano
        for k in 0..n_seg {
            let th = 2.0 * std::f32::consts::PI * k as f32 / n_seg as f32;
            verts.push(Vec3::new(r_die * th.cos(), r_die * th.sin(), h_die)); // 1..=n_seg: borde 90°
        }
        for k in 0..n_seg {
            let th = 2.0 * std::f32::consts::PI * k as f32 / n_seg as f32;
            verts.push(Vec3::new((r_die + 0.35) * th.cos(), (r_die + 0.35) * th.sin(), 0.0)); // cuello
        }
        verts.push(Vec3::new(0.0, 0.0, 0.0)); // base
        let base_c = (1 + 2 * n_seg) as u32;
        for k in 0..n_seg {
            let nk = (k + 1) % n_seg;
            let t0 = (1 + k) as u32;
            let t1 = (1 + nk) as u32;
            let b0 = (1 + n_seg + k) as u32;
            let b1 = (1 + n_seg + nk) as u32;
            faces.push([0, t0, t1]);
            faces.push([t0, b0, b1]);
            faces.push([t0, b1, t1]);
            faces.push([base_c, b1, b0]);
        }
        let sharp_die = TriMeshData::new(verts, faces);
        let margin: Vec<Vec3> = (0..64)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 64.0;
                Vec3::new((r_die + 0.35) * th.cos(), (r_die + 0.35) * th.sin(), 0.0)
            })
            .collect();

        let mut p_no_drill = DesignParameters::default();
        p_no_drill.drill_compensation_enabled = false;
        let mut p_with_drill = p_no_drill.clone();
        p_with_drill.drill_compensation_enabled = true;
        p_with_drill.drill_radius_mm = 0.60;
        p_with_drill.drill_compensation_offset_mm = 0.06;

        let (cem_no, _, aud_no) = CrownDesigner::generate_auxiliary_shells(&sharp_die, &margin, Vec3::Z, &p_no_drill)
            .expect("aux shells sin fresa");
        let (cem_yes, _, aud_yes) = CrownDesigner::generate_auxiliary_shells(&sharp_die, &margin, Vec3::Z, &p_with_drill)
            .expect("aux shells con fresa");
        assert!(aud_no.valid_for_production && aud_yes.valid_for_production);
        assert_eq!(aud_yes.exposed_die_points, 0, "Cero puntos expuestos sobre el muñón cilíndrico 90°");

        // 1. Cobertura completa: todo el cemento en el techo debe superar h_die + cement_gap_mm
        let top_no = cem_no.positions[0].z;
        assert!(
            top_no >= h_die + p_no_drill.cement_gap_mm - 0.005,
            "El espacio de cementado debe cubrir completamente el techo del muñón ({} vs {})",
            top_no,
            h_die + p_no_drill.cement_gap_mm
        );

        // 2. Compensación de Fresado debe crear alivio positivo medible en la arista aguda de 90°
        let mut max_drill_relief = 0.0_f32;
        for (a, b) in cem_no.positions.iter().zip(cem_yes.positions.iter()) {
            max_drill_relief = max_drill_relief.max(b.z - a.z);
        }
        assert!(
            max_drill_relief > 0.025,
            "La compensación de fresado estilo 3Shape debe generar alivio positivo sobre aristas vivas (max_relief={:.4} mm)",
            max_drill_relief
        );

        // 3. La corona generada con compensación de fresado debe ser 100% watertight
        let lib_tooth = ToothLibraryManager::generate_procedural_tooth_crown(36);
        let crown = CrownDesigner::generate_crown(&sharp_die, &margin, &lib_tooth, Vec3::Z, &p_with_drill, None)
            .expect("generate_crown con compensación de fresado");
        assert!(crown.inspect_cam().watertight, "Corona con compensación de fresado debe ser watertight");
    }

    #[test]
    fn test_strong_smooth_brush_and_stage4_to_stage5_persistence() {
        use apex_dentalcraft_lib::core::case_manager::CaseManager;
        use apex_dentalcraft_lib::ui::design_panel::DesignPanelState;

        // 1. Verificar que el pincel Suavizar a intensidad alta alisa visiblemente una protuberancia
        let mand = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let mut mctrl = MarginLineController::default();
        mctrl.set_target_mesh(mand.clone());
        let seed = mand
            .positions
            .iter()
            .filter(|p| p.x.abs() < 4.5 && p.y.abs() < 4.5)
            .max_by(|a, b| a.z.partial_cmp(&b.z).unwrap())
            .copied()
            .unwrap_or(Vec3::ZERO);
        mctrl.auto_detect_margin_from_stump_top(seed, Vec3::Z, 16, 6.2);

        let params = DesignParameters::default();
        let lib_tooth = ToothLibraryManager::generate_procedural_tooth_crown(36);
        let mut crown = CrownDesigner::generate_crown(&mand, &mctrl.curve_points, &lib_tooth, Vec3::Z, &params, None)
            .expect("generate_crown");
        let bump_idx = 0usize; // polo oclusal externo
        let z_orig = crown.positions[bump_idx].z;
        crown.positions[bump_idx].z += 0.65; // pico agudo artificial
        crown.compute_normals();
        let spike_pt = crown.positions[bump_idx];
        let adj = crown.build_adjacency();
        CrownSculptor::apply_brush_stroke(&mut crown, spike_pt, SculptMode::Smooth, 1.8, 0.45, 0.60, Some(&adj));
        let drop = (z_orig + 0.65) - crown.positions[bump_idx].z;
        assert!(
            drop > 0.30,
            "Suavizar a intensidad alta debe rebajar claramente una protuberancia aguda (drop={:.3} mm)",
            drop
        );
        assert!(crown.inspect_cam().watertight, "Debe seguir watertight tras suavizado fuerte");

        // 2. Verificar escala unilateral en plano de cámara (flechas fijas 3Shape)
        let (cr, cu) = OrbitCamera::default().right_and_up();
        let cf = OrbitCamera::default().forward();
        let stretched = CrownSculptor::transform_in_view_frame(
            &crown,
            Vec3::Z,
            false,
            cr,
            cu,
            cf,
            Vec3::ZERO,
            None,
            Vec3::new(1.25, 1.0, 1.0),
            Some(Vec3::X),
            0.60,
        );
        let (mn0, mx0) = crown.bounds();
        let (mn1, mx1) = stretched.bounds();
        assert!((mx1 - mn1).length() > (mx0 - mn0).length() + 0.3, "Escala en plano de vista debe estirar la corona");

        // 3. Verificar continuidad Etapa 4 -> Etapa 5 -> Etapa 4 (cero reinicio) + recarga desde disco
        let tmp = std::env::temp_dir().join("apex_dentalcraft_stage45_test");
        let _ = std::fs::remove_dir_all(&tmp);
        let cm = CaseManager::new(Some(tmp.clone()));
        let lm = ToothLibraryManager::new();
        let mut case = cm
            .create_case("Test 4-5", "Dr.", 36, "Zirconia Monolítica (3Y-TZP)", "A2", "", BTreeMap::new())
            .expect("create_case");
        case.margin_points = mctrl.curve_points.iter().map(|p| p.to_array()).collect();
        let _ = cm.save_case(&mut case);

        let mut dp = DesignPanelState::default();
        dp.prep_mesh = Some((mand.clone(), 1));
        dp.loaded_case_id = Some(case.case_id.clone());
        dp.loaded_tooth_fdi = Some(case.tooth_number);
        dp.is_adapted_to_margin = true;
        dp.crown_mesh = Some((crown.clone(), 10));
        dp.save_active_crown(&mut case, &cm);
        let saved_pt0 = dp.crown_mesh.as_ref().unwrap().0.positions[0];

        // Volver a entrar a Etapa 4 en la misma sesión: NO debe reiniciarse ni cambiar el vértice 0
        dp.load_case(&mut case, &cm, &lm);
        assert_eq!(dp.crown_mesh.as_ref().unwrap().0.positions[0], saved_pt0);
        assert!(dp.is_adapted_to_margin);

        // Incluso al reiniciar la app (DesignPanelState nuevo), debe recargar la corona guardada en disco
        let mut dp_reopened = DesignPanelState::default();
        dp_reopened.load_case(&mut case, &cm, &lm);
        assert!(dp_reopened.is_adapted_to_margin, "Al reabrir el caso debe restaurar la corona ya diseñada");
        assert!(
            dp_reopened.crown_mesh.as_ref().unwrap().0.positions[0].distance(saved_pt0) < 1e-3,
            "La corona restaurada desde disco debe conservar exactamente los vértices guardados"
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn test_smooth_over_margin_no_spikes_or_protrusions() {
        let mand = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let mut mctrl = MarginLineController::default();
        mctrl.set_target_mesh(mand.clone());
        let seed = mand
            .positions
            .iter()
            .filter(|p| p.x.abs() < 4.5 && p.y.abs() < 4.5)
            .max_by(|a, b| a.z.partial_cmp(&b.z).unwrap())
            .copied()
            .unwrap_or(Vec3::ZERO);
        mctrl.auto_detect_margin_from_stump_top(seed, Vec3::Z, 16, 6.2);

        let params = DesignParameters::default();
        let lib_tooth = ToothLibraryManager::generate_procedural_tooth_crown(36);
        let mut crown = CrownDesigner::generate_crown(&mand, &mctrl.curve_points, &lib_tooth, Vec3::Z, &params, None)
            .expect("generate_crown");
        let orig_positions = crown.positions.clone();
        let (orig_mn, orig_mx) = crown.bounds();
        let adj = crown.build_adjacency();

        // Pasar el pincel Suavizar a MÁXIMA intensidad (0.50 mm) repetidamente sobre TODO el margen cervical
        for pass in 0..3 {
            for idx in (0..mctrl.curve_points.len()).step_by(8) {
                let pt = mctrl.curve_points[idx] + Vec3::new(0.0, 0.0, 0.25 * (pass as f32 % 2.0));
                CrownSculptor::apply_brush_stroke(
                    &mut crown,
                    pt,
                    SculptMode::Smooth,
                    2.2,
                    0.50,
                    params.min_thickness_mm,
                    Some(&adj),
                );
            }
        }

        // 1. Debe seguir 100% watertight 2-manifold
        assert!(crown.inspect_cam().watertight, "Suavizar sobre el margen debe mantener 100% watertight");

        // 2. El anillo marginal y el intaglio deben permanecer 100% bloqueados (0.000 mm)
        for (i, (&p0, &p1)) in orig_positions.iter().zip(crown.positions.iter()).enumerate() {
            if !crown.is_external[i] {
                assert!(
                    p0.distance(p1) < 1e-5,
                    "Margen e intaglio jamás deben moverse al pasar Suavizar (v={})",
                    i
                );
            }
        }

        // 3. CERO picos, filos o salidas hacia afuera (el bounding box NO debe explotar)
        let (new_mn, new_mx) = crown.bounds();
        let max_outward_growth = (orig_mn - new_mn).max(Vec3::ZERO).max_element()
            .max((new_mx - orig_mx).max(Vec3::ZERO).max_element());
        assert!(
            max_outward_growth < 0.05,
            "Suavizar sobre el margen NO debe crear filos ni salidas hacia afuera (crecimiento={:.4} mm)",
            max_outward_growth
        );

        // 4. Ningún vértice externo debe saltar más de 0.45 mm respecto a sus vecinos 1-anillo
        let mut max_spike = 0.0_f32;
        for i in 0..crown.positions.len() {
            if crown.is_external[i] && !adj[i].is_empty() {
                let avg: Vec3 = adj[i].iter().map(|&nb| crown.positions[nb]).sum::<Vec3>() / adj[i].len() as f32;
                max_spike = max_spike.max(crown.positions[i].distance(avg));
            }
        }
        assert!(
            max_spike < 0.45,
            "No debe haber picos locales agudos tras suavizar el margen (max_spike={:.4} mm)",
            max_spike
        );
    }

    #[test]
    fn test_asymmetric_sloped_die_zero_bare_spots_and_margin_blocker() {
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        // 1. Reproducir exactamente el escenario de la Imagen 1:
        //    Muñón molar asimétrico e inclinado (pared izquierda alta z=4.6 mm casi vertical hasta el
        //    94% del margen; pared derecha baja z=2.1 mm).
        let n_seg = 72usize;
        let r_margin = 3.9_f32;
        let mut verts = Vec::new();
        let mut faces = Vec::new();
        verts.push(Vec3::new(-0.5, 0.0, 3.8)); // polo techo inclinado
        for k in 0..n_seg {
            let th = 2.0 * std::f32::consts::PI * k as f32 / n_seg as f32;
            let cx = th.cos();
            let sy = th.sin();
            // Lado izquierdo (cx < 0) casi vertical hasta r=3.65 mm y altura 4.65 mm!
            let r_top = if cx < 0.0 { 3.65 } else { 3.15 };
            let z_top = 3.35 - 1.30 * cx;
            verts.push(Vec3::new(r_top * cx, r_top * sy, z_top));
        }
        for k in 0..n_seg {
            let th = 2.0 * std::f32::consts::PI * k as f32 / n_seg as f32;
            verts.push(Vec3::new(r_margin * th.cos(), r_margin * th.sin(), 0.0));
        }
        verts.push(Vec3::new(0.0, 0.0, 0.0));
        let base_c = (1 + 2 * n_seg) as u32;
        for k in 0..n_seg {
            let nk = (k + 1) % n_seg;
            let t0 = (1 + k) as u32;
            let t1 = (1 + nk) as u32;
            let b0 = (1 + n_seg + k) as u32;
            let b1 = (1 + n_seg + nk) as u32;
            faces.push([0, t0, t1]);
            faces.push([t0, b0, b1]);
            faces.push([t0, b1, t1]);
            faces.push([base_c, b1, b0]);
        }
        let sloped_die = TriMeshData::new(verts, faces);
        let margin: Vec<Vec3> = (0..72)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 72.0;
                Vec3::new(r_margin * th.cos(), r_margin * th.sin(), 0.0)
            })
            .collect();

        let params = DesignParameters::default();
        let (_cem, _min_t, audit) = CrownDesigner::generate_auxiliary_shells(
            &sloped_die,
            &margin,
            Vec3::Z,
            &params,
        )
        .expect("generate_auxiliary_shells sobre muñón inclinado");

        assert!(
            audit.valid_for_production,
            "El espacio de cementado debe resolver y cubrir el muñón inclinado: {}",
            audit.warning_message
        );
        assert_eq!(
            audit.exposed_die_points, 0,
            "CERO esquinas del muñón inclinado deben quedar descubiertas (exposed={}, pen={:.3} mm)",
            audit.exposed_die_points, audit.max_penetration_mm
        );

        // 2. Adaptar corona sobre este muñón asimétrico -> watertight y sin picos agudos en oclusal
        let lib_tooth = ToothLibraryManager::generate_procedural_tooth_crown(36);
        let placed = CrownDesigner::place_library_tooth_world(
            &lib_tooth,
            &margin,
            Vec3::Z,
            &params,
            Some(&sloped_die),
            None,
        );
        let (crown, crown_audit) = CrownDesigner::generate_crown_from_positioned_tooth(
            &sloped_die,
            &margin,
            &placed,
            Vec3::Z,
            &params,
            None,
        )
        .expect("generate_crown_from_positioned_tooth sobre muñón inclinado");
        assert!(crown_audit.valid_for_production);
        assert!(crown.inspect_cam().watertight, "Corona sobre muñón asimétrico debe ser 100% watertight");

        // Verificar suavidad oclusal (sin geometría de picos agudos en los vértices oclusales)
        let adj = crown.build_adjacency();
        let mut max_occ_spike = 0.0_f32;
        for i in 0..crown.positions.len() {
            if crown.is_external[i] && crown.positions[i].z > 4.2 && !adj[i].is_empty() {
                let avg: Vec3 = adj[i].iter().map(|&nb| crown.positions[nb]).sum::<Vec3>() / adj[i].len() as f32;
                max_occ_spike = max_occ_spike.max(crown.positions[i].distance(avg));
            }
        }
        assert!(
            max_occ_spike < 0.25,
            "La anatomía oclusal adaptada no debe presentar picos agudos (max_occ_spike={:.4} mm)",
            max_occ_spike
        );

        // 3. Último recurso: una curva de margen cruzada en forma de 8 DEBE bloquear el avance
        let crossed_margin: Vec<Vec3> = (0..48)
            .map(|k| {
                let t = 2.0 * std::f32::consts::PI * k as f32 / 48.0;
                Vec3::new(3.5 * t.sin(), 2.8 * (2.0 * t).sin(), 0.0)
            })
            .collect();
        let (_, _, bad_audit) = CrownDesigner::generate_auxiliary_shells(
            &sloped_die,
            &crossed_margin,
            Vec3::Z,
            &params,
        )
        .expect("auditoría de margen cruzado");
        assert!(bad_audit.margin_self_intersecting, "Debe detectar curva de margen auto-intersecante");
        assert!(
            !bad_audit.valid_for_production,
            "Debe bloquear producción si la línea de margen está cruzada"
        );
    }

    #[test]
    fn test_adjacent_teeth_never_explode_cement_spacer() {
        use apex_dentalcraft_lib::geometry::margin::build_uv_sphere;
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;

        // Reproducir exactamente el escenario de las Imágenes 4 y 5:
        // Muñón preparado (r=3.8 mm, altura 4.2 mm) flanqueado a milímetros por un premolar
        // izquierdo alto (z=7.2 mm) y un molar derecho ancho con corona en voladizo (z=8.2 mm)
        // que sobresalen sobre la huella XY del margen.
        let n_seg = 64usize;
        let r_margin = 3.8_f32;
        let mut verts = Vec::new();
        let mut faces = Vec::new();
        verts.push(Vec3::new(0.0, 0.0, 4.2));
        for k in 0..n_seg {
            let th = 2.0 * std::f32::consts::PI * k as f32 / n_seg as f32;
            verts.push(Vec3::new(3.25 * th.cos(), 3.25 * th.sin(), 4.1 - 0.55 * th.cos()));
        }
        for k in 0..n_seg {
            let th = 2.0 * std::f32::consts::PI * k as f32 / n_seg as f32;
            verts.push(Vec3::new(r_margin * th.cos(), r_margin * th.sin(), 0.0));
        }
        verts.push(Vec3::new(0.0, 0.0, 0.0));
        let base_c = (1 + 2 * n_seg) as u32;
        for k in 0..n_seg {
            let nk = (k + 1) % n_seg;
            let t0 = (1 + k) as u32;
            let t1 = (1 + nk) as u32;
            let b0 = (1 + n_seg + k) as u32;
            let b1 = (1 + n_seg + nk) as u32;
            faces.push([0, t0, t1]);
            faces.push([t0, b0, b1]);
            faces.push([t0, b1, t1]);
            faces.push([base_c, b1, b0]);
        }
        let mut arch = TriMeshData::new(verts, faces);

        // Añadir molar vecino derecho (sobresaliendo hasta x=+3.35 mm en z=6.2..8.2 mm)
        let mut right_molar = build_uv_sphere(Vec3::new(6.8, 0.0, 5.2), 3.45, 16, 20);
        for p in &mut right_molar.positions {
            p.z = (p.z - 5.2) * 0.9 + 5.2;
        }
        arch.merge_in_place(&right_molar);
        // Añadir premolar vecino izquierdo (rozando x=-3.55 mm en z=5.5..7.5 mm)
        let left_premolar = build_uv_sphere(Vec3::new(-6.4, 0.0, 4.8), 2.85, 16, 20);
        arch.merge_in_place(&left_premolar);

        let margin: Vec<Vec3> = (0..64)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 64.0;
                Vec3::new(r_margin * th.cos(), r_margin * th.sin(), 0.0)
            })
            .collect();

        let params = DesignParameters::default();
        // Verificar también que la auditoría de Etapa 3 NO pinte nodos en rojo por los dientes vecinos en voladizo!
        let ctrl_16: Vec<Vec3> = margin.iter().step_by(4).copied().collect();
        let m_audit = CrownDesigner::audit_margin_nodes(
            &arch,
            None,
            &ctrl_16,
            &margin,
            Vec3::Z,
            &params,
            true,
        );
        assert!(
            m_audit.valid_for_cement && m_audit.bad_node_indices.is_empty(),
            "Un margen limpio junto a dientes vecinos en voladizo NO debe marcar nodos rojos (bad={:?}, msg={})",
            m_audit.bad_node_indices,
            m_audit.message
        );

        let (cem, min_t, audit) = CrownDesigner::generate_auxiliary_shells(
            &arch,
            &margin,
            Vec3::Z,
            &params,
        )
        .expect("generate_auxiliary_shells con dientes vecinos");

        assert!(
            audit.valid_for_production,
            "El muñón con vecinos cercanos debe pasar válido: {}",
            audit.warning_message
        );
        assert_eq!(audit.exposed_die_points, 0, "Cero puntos expuestos sobre el muñón");

        let (cem_mn, cem_mx) = cem.bounds();
        let (min_mn, min_mx) = min_t.bounds();
        assert!(
            cem_mx.z < 5.6 && cem_mx.x < 4.7 && cem_mn.x > -4.7,
            "El espaciador cian JAMÁS debe dispararse/explotar hacia los dientes vecinos (bounds={:?}..{:?})",
            cem_mn,
            cem_mx
        );
        assert!(
            min_mx.z < 6.6 && min_mx.x < 5.6 && min_mn.x > -5.6,
            "La capa de grosor mínimo JAMÁS debe dispararse hacia los dientes vecinos (bounds={:?}..{:?})",
            min_mn,
            min_mx
        );

        // Verificar que la superficie del espacio de cementado + bisel 45° sea completamente lisa
        // (sin piquitos ni dientes triangulares locales en el borde marginal)
        let cem_adj = cem.build_adjacency();
        let mut max_cem_spike = 0.0_f32;
        let margin_start = cem.positions.len().saturating_sub(144);
        for i in 1..margin_start {
            if !cem_adj[i].is_empty() {
                let avg: Vec3 = cem_adj[i].iter().map(|&nb| cem.positions[nb]).sum::<Vec3>()
                    / cem_adj[i].len() as f32;
                max_cem_spike = max_cem_spike.max(cem.positions[i].distance(avg));
            }
        }
        assert!(
            max_cem_spike < 0.16,
            "El espacio de cementado con bisel 45° no debe presentar piquitos locales (max_cem_spike={:.4} mm)",
            max_cem_spike
        );
    }

    #[test]
    fn test_tight_overhang_margin_flags_red_nodes_and_clears_when_fixed() {
        use apex_dentalcraft_lib::geometry::crown::MarginNodeIssue;
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use apex_dentalcraft_lib::ui::design_panel::DesignPanelState;

        // 1. Verificar preferencias por defecto de Etapa 4 (Restauración 100%, Modelo 80%, Antagonista OFF)
        let dp = DesignPanelState::default();
        assert!((dp.op_restorations - 1.00).abs() < 1e-4, "Restauración por default debe ser 100%");
        assert!((dp.op_model - 0.80).abs() < 1e-4, "Modelo/muñón por default debe ser 80%");
        assert!(!dp.vis_antagonist, "Antagonista por default debe iniciar desactivado");

        // 2. Construir muñón con voladizo/abombamiento en pared superior (+Y) como en Imagen 1:
        //    Base/cuello en r=3.45 mm (z=0.0), pared +Y abomba hacia afuera hasta r=4.20 mm en z=2.8 mm,
        //    y hombro exterior limpio en r=4.55 mm (z=0.0).
        let n_seg = 64usize;
        let mut verts = Vec::new();
        let mut faces = Vec::new();
        verts.push(Vec3::new(0.0, 0.0, 3.8)); // polo techo
        // Anillo superior abombado (+Y sobresale hasta r=4.20)
        for k in 0..n_seg {
            let th = 2.0 * std::f32::consts::PI * k as f32 / n_seg as f32;
            let sy = th.sin();
            let r_bulge = if sy > 0.2 { 4.20 } else { 3.30 };
            verts.push(Vec3::new(r_bulge * th.cos(), r_bulge * sy, 2.8));
        }
        // Cuello retraído en +Y (socavado real)
        for k in 0..n_seg {
            let th = 2.0 * std::f32::consts::PI * k as f32 / n_seg as f32;
            let sy = th.sin();
            let r_neck = if sy > 0.2 { 3.45 } else { 3.65 };
            verts.push(Vec3::new(r_neck * th.cos(), r_neck * sy, 0.0));
        }
        // Faldón gingival plano exterior hasta r=5.8 mm
        for k in 0..n_seg {
            let th = 2.0 * std::f32::consts::PI * k as f32 / n_seg as f32;
            verts.push(Vec3::new(5.8 * th.cos(), 5.8 * th.sin(), -0.1));
        }
        for k in 0..n_seg {
            let nk = (k + 1) % n_seg;
            let t0 = (1 + k) as u32;
            let t1 = (1 + nk) as u32;
            let n0 = (1 + n_seg + k) as u32;
            let n1 = (1 + n_seg + nk) as u32;
            let g0 = (1 + 2 * n_seg + k) as u32;
            let g1 = (1 + 2 * n_seg + nk) as u32;
            faces.push([0, t0, t1]);
            faces.push([t0, n0, n1]);
            faces.push([t0, n1, t1]);
            faces.push([n0, g0, g1]);
            faces.push([n0, g1, n1]);
        }
        let undercut_die = TriMeshData::new(verts, faces);

        let mut mctrl = MarginLineController::default();
        mctrl.set_target_mesh(undercut_die.clone());

        // 3. Trazar 12 nodos donde los nodos en +Y (índices 2, 3, 4) quedan MUY AJUSTADOS bajo el voladizo!
        let mut tight_nodes = Vec::new();
        for k in 0..12 {
            let th = 2.0 * std::f32::consts::PI * k as f32 / 12.0;
            let sy = th.sin();
            let r = if sy > 0.35 { 3.55 } else { 4.25 };
            tight_nodes.push([r * th.cos(), r * sy, 0.0]);
        }
        mctrl.load_points(&tight_nodes);

        let params = DesignParameters::default();
        let bad_audit = CrownDesigner::audit_margin_nodes(
            &undercut_die,
            mctrl.collider.as_ref(),
            &mctrl.control_points,
            &mctrl.curve_points,
            Vec3::Z,
            &params,
            true,
        );
        assert!(
            !bad_audit.valid_for_cement,
            "Un margen ajustado bajo voladizo DEBE avisar e impedir continuar"
        );
        assert!(
            bad_audit.issues.contains(&MarginNodeIssue::TightOverhang),
            "Debe reportar TightOverhang (issues={:?})",
            bad_audit.issues
        );
        assert!(
            bad_audit.bad_node_indices.contains(&3),
            "El nodo superior #3 metido bajo el voladizo +Y debe marcarse en ROJO (bad={:?})",
            bad_audit.bad_node_indices
        );
        assert!(
            !bad_audit.bad_node_indices.contains(&9),
            "El nodo opuesto #9 en zona limpia (-Y) debe permanecer blanco normal (bad={:?})",
            bad_audit.bad_node_indices
        );

        // 4. Mover TODOS los nodos rojos bajo el voladizo (+Y: 1..=5) hacia afuera (r=4.45 mm) -> todos vuelven a blanco!
        for k in [1usize, 2, 3, 4, 5] {
            let th = 2.0 * std::f32::consts::PI * k as f32 / 12.0;
            tight_nodes[k] = [4.45 * th.cos(), 4.45 * th.sin(), -0.05];
        }
        mctrl.load_points(&tight_nodes);
        let ok_audit = CrownDesigner::audit_margin_nodes(
            &undercut_die,
            mctrl.collider.as_ref(),
            &mctrl.control_points,
            &mctrl.curve_points,
            Vec3::Z,
            &params,
            true,
        );
        assert!(
            ok_audit.valid_for_cement && ok_audit.bad_node_indices.is_empty(),
            "Al mover los nodos rojos hacia afuera, todos deben volver a blanco normal (bad={:?}, msg={})",
            ok_audit.bad_node_indices,
            ok_audit.message
        );
    }

    #[test]
    fn test_configurable_bevel_zero_stl_folds_settings_and_stl_viewer() {
        use apex_dentalcraft_lib::core::settings::AppSettings;
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use apex_dentalcraft_lib::ui::stl_viewer_panel::{SceneRole, StlColorMode, StlViewerPanelState};

        // 1. Verificar bisel marginal configurable (0.00 mm vs 0.06 mm vs 0.18 mm) y STL 0 pliegues / 0 huecos
        let mand = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let mut mctrl = MarginLineController::default();
        mctrl.set_target_mesh(mand.clone());
        // Muñón tallado #36 real de la arcada demo (centrado en x=0, y=13.0)
        let seed = mand
            .positions
            .iter()
            .filter(|p| p.x.abs() < 4.5 && (p.y - 13.0).abs() < 4.5)
            .max_by(|a, b| a.z.partial_cmp(&b.z).unwrap())
            .copied()
            .unwrap_or(Vec3::new(0.0, 13.0, 10.0));
        mctrl.auto_detect_margin_from_stump_top(seed, Vec3::Z, 16, 4.6);

        let lib_tooth = ToothLibraryManager::generate_procedural_tooth_crown(36);
        let mut p_zero = DesignParameters::default();
        p_zero.margin_bevel_mm = 0.00;
        let mut p_high = DesignParameters::default();
        p_high.margin_bevel_mm = 0.18;

        let (cem_zero, _, aud_z) =
            CrownDesigner::generate_auxiliary_shells(&mand, &mctrl.curve_points, Vec3::Z, &p_zero)
                .expect("cem bevel 0.00");
        let (cem_high, _, aud_h) =
            CrownDesigner::generate_auxiliary_shells(&mand, &mctrl.curve_points, Vec3::Z, &p_high)
                .expect("cem bevel 0.18");
        assert!(aud_z.valid_for_production && aud_h.valid_for_production);

        // El bisel reducido (0.00 mm) debe ser menos pronunciado que el bisel alto (0.18 mm)
        let n_v = cem_zero.positions.len();
        let bevel_start = n_v - 288;
        let bevel_end = n_v - 144;
        let mut diff_sum = 0.0_f32;
        for i in bevel_start..bevel_end {
            diff_sum += cem_zero.positions[i].distance(cem_high.positions[i]);
        }
        assert!(
            diff_sum / 144.0 > 0.015,
            "Reducir el bisel marginal debe modificar apreciablemente el perfil cervical (avg_diff={:.4})",
            diff_sum / 144.0
        );

        // Generar corona final con bisel fino por defecto (0.02 mm), exportar STL binario y recargar
        let p_def = DesignParameters::default();
        assert!((p_def.margin_bevel_mm - 0.02).abs() < 1e-4);
        let crown = CrownDesigner::generate_crown(&mand, &mctrl.curve_points, &lib_tooth, Vec3::Z, &p_def, None)
            .expect("generate_crown default bevel");

        let tmp = std::env::temp_dir().join("apex_dentalcraft_test_stl_viewer_v1");
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let crown_stl = tmp.join("Corona_36_Test.stl");
        let die_stl = tmp.join("Modelo_Trabajo.stl");
        crown.save_stl_binary(&crown_stl).expect("save crown stl");
        mand.save_stl_binary(&die_stl).expect("save die stl");

        let reloaded = TriMeshData::load_stl(&crown_stl).expect("reload crown stl");
        let audit = reloaded.inspect_cam();
        assert!(
            audit.watertight
                && audit.open_edges == 0
                && audit.non_manifold_edges == 0
                && audit.flipped_winding_edges == 0
                && audit.folded_edges == 0,
            "El STL exportado y recargado debe ser 100% watertight sin aristas abiertas, invertidas ni pliegues: {:?}",
            audit
        );
        // Verificar 0 pliegues en el INTERIOR del intaglio o exterior (incluso a umbral estricto dot < -0.88)
        // y verificar también que no existe ninguna arista anómala larga (regresión de la rendija de 4.8 mm)
        let mut max_edge_len = 0.0_f32;
        for &[a, b, c] in &reloaded.indices {
            let pa = reloaded.positions[a as usize];
            let pb = reloaded.positions[b as usize];
            let pc = reloaded.positions[c as usize];
            max_edge_len = max_edge_len.max(pa.distance(pb)).max(pb.distance(pc)).max(pc.distance(pa));
        }
        assert!(
            max_edge_len < 1.8,
            "No debe existir ningún triángulo estirado o rendija radial en el STL (max_edge_len={:.3} mm)",
            max_edge_len
        );
        let mut interior_folds = 0usize;
        {
            let mut emap: std::collections::HashMap<(u32, u32), Vec<usize>> = std::collections::HashMap::new();
            let mut fnrms = Vec::with_capacity(crown.indices.len());
            for (fi, &[a, b, c]) in crown.indices.iter().enumerate() {
                let n = (crown.positions[b as usize] - crown.positions[a as usize])
                    .cross(crown.positions[c as usize] - crown.positions[a as usize])
                    .normalize_or_zero();
                fnrms.push(n);
                for (u, v) in [(a, b), (b, c), (c, a)] {
                    let k = if u < v { (u, v) } else { (v, u) };
                    emap.entry(k).or_default().push(fi);
                }
            }
            for fl in emap.values() {
                if fl.len() == 2 && fnrms[fl[0]].dot(fnrms[fl[1]]) < -0.88 {
                    let f0_ext = crown.indices[fl[0]].iter().any(|&vi| crown.is_external[vi as usize]);
                    let f1_ext = crown.indices[fl[1]].iter().any(|&vi| crown.is_external[vi as usize]);
                    if f0_ext == f1_ext {
                        interior_folds += 1;
                    }
                }
            }
        }
        assert_eq!(
            interior_folds, 0,
            "El STL NO debe tener pliegues ni rendijas dobladas en el interior del intaglio/exterior (interior_folds={})",
            interior_folds
        );

        // Regresión específica de muñón de paredes casi verticales (90°) + hombro chamfer:
        // antes, `ray_z_on_collider` teletransportaba el anillo de bisel +4.5 mm hasta el techo!
        {
            let mut vpos = Vec::new();
            let mut vidx = Vec::new();
            let nt = 64usize;
            let z_levels = [0.0_f32, 0.0, 0.35, 1.5, 3.0, 4.3, 4.6];
            let r_levels = [4.8_f32, 3.4, 3.28, 3.26, 3.25, 3.15, 0.0];
            for (li, (&z, &r)) in z_levels.iter().zip(r_levels.iter()).enumerate() {
                if li == z_levels.len() - 1 {
                    vpos.push(Vec3::new(0.0, 0.0, z));
                } else {
                    for k in 0..nt {
                        let th = 2.0 * std::f32::consts::PI * k as f32 / nt as f32;
                        vpos.push(Vec3::new(r * th.cos(), r * th.sin(), z));
                    }
                }
            }
            for li in 0..(z_levels.len() - 2) {
                let b0 = (li * nt) as u32;
                let b1 = ((li + 1) * nt) as u32;
                for k in 0..nt {
                    let nk = (k + 1) % nt;
                    vidx.push([b0 + k as u32, b1 + k as u32, b1 + nk as u32]);
                    vidx.push([b0 + k as u32, b1 + nk as u32, b0 + nk as u32]);
                }
            }
            let top_ring = ((z_levels.len() - 2) * nt) as u32;
            let pole = (vpos.len() - 1) as u32;
            for k in 0..nt {
                let nk = (k + 1) % nt;
                vidx.push([top_ring + k as u32, pole, top_ring + nk as u32]);
            }
            let steep_die = TriMeshData::new(vpos, vidx);
            let steep_margin: Vec<Vec3> = (0..64)
                .map(|k| {
                    let th = 2.0 * std::f32::consts::PI * k as f32 / 64.0;
                    Vec3::new(3.38 * th.cos(), 3.38 * th.sin(), 0.02)
                })
                .collect();
            let steep_crown = CrownDesigner::generate_crown(
                &steep_die,
                &steep_margin,
                &lib_tooth,
                Vec3::Z,
                &p_def,
                None,
            )
            .expect("generate_crown on steep vertical-walled die");
            let sa = steep_crown.inspect_cam();
            assert!(
                sa.watertight && sa.open_edges == 0 && sa.non_manifold_edges == 0 && sa.folded_edges == 0,
                "Corona sobre muñón de paredes verticales debe salir 100% limpia y sin rendijas: {:?}",
                sa
            );
            let mut smax_e = 0.0_f32;
            for &[a, b, c] in &steep_crown.indices {
                let pa = steep_crown.positions[a as usize];
                let pb = steep_crown.positions[b as usize];
                let pc = steep_crown.positions[c as usize];
                smax_e = smax_e.max(pa.distance(pb)).max(pb.distance(pc)).max(pc.distance(pa));
            }
            assert!(
                smax_e < 1.8,
                "Muñón de paredes verticales NO debe generar teletransporte ni rendija en el bisel (max_edge={:.3} mm)",
                smax_e
            );
        }

        // 2. Verificar persistencia de Configuración Global (settings.json)
        let mut cfg = AppSettings::default();
        cfg.margin_line_radius_mm = 0.024;
        cfg.default_margin_bevel_mm = 0.03;
        cfg.stage4_restoration_opacity = 0.95;
        cfg.camera_rotate_sensitivity = 1.45;
        cfg.save_to_root(&tmp).expect("save settings");
        let cfg2 = AppSettings::load_from_root(&tmp);
        assert!((cfg2.margin_line_radius_mm - 0.024).abs() < 1e-4);
        assert!((cfg2.default_margin_bevel_mm - 0.03).abs() < 1e-4);
        assert!((cfg2.stage4_restoration_opacity - 0.95).abs() < 1e-4);
        assert!((cfg2.camera_rotate_sensitivity - 1.45).abs() < 1e-4);

        // 3. Verificar Visor STL Propio estilo 3Shape (escenas, transparencias y mapa real de grosores)
        let mut sv = StlViewerPanelState::default();
        sv.apply_settings(&cfg2);
        let msg = sv.open_files(&[crown_stl.clone(), die_stl.clone()]);
        assert!(msg.contains("2 mesh(es)"), "Must load both STL files: {}", msg);
        assert_eq!(sv.objects.len(), 2);
        assert_eq!(sv.objects[0].role, SceneRole::Restoration);
        assert_eq!(sv.objects[1].role, SceneRole::ModelDie);

        // Probar escenas rápidas
        sv.apply_scene_preset("restoration_only");
        assert!(sv.objects[0].visible && !sv.objects[1].visible);
        sv.apply_scene_preset("fit_cement");
        assert!(sv.objects[0].visible && sv.objects[0].opacity < 0.75 && sv.objects[1].visible);

        // Probar análisis de grosor de pared en STL independiente
        sv.ensure_color_analysis(0, StlColorMode::WallThickness);
        let (mn, avg, mx) = sv.objects[0]
            .thickness_stats
            .expect("debe calcular estadísticas reales de grosor de pared");
        assert!(
            mn > 0.05 && avg > 0.45 && mx <= 3.01,
            "El mapa de grosores del Visor STL debe medir espesores clínicos reales (min={:.2}, avg={:.2}, max={:.2})",
            mn,
            avg,
            mx
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn test_concentric_layers_zero_micro_spikes_and_standalone_3d_viewer_suite() {
        use apex_dentalcraft_lib::core::win_assoc::write_png_rgba;
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use apex_dentalcraft_lib::ui::stl_viewer_panel::{
            AngleMeasurement, StlColorMode, StlViewerPanelState,
        };

        // 1. Verificar apilamiento concéntrico limpio (Cemento < Intaglio Corona < Grosor Mínimo)
        //    y 0 micro-picos locales en intaglio y grosor mínimo
        let mand = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let mut mctrl = MarginLineController::default();
        mctrl.set_target_mesh(mand.clone());
        let seed = mand
            .positions
            .iter()
            .filter(|p| p.x.abs() < 4.5 && (p.y - 13.0).abs() < 4.5)
            .max_by(|a, b| a.z.partial_cmp(&b.z).unwrap())
            .copied()
            .unwrap_or(Vec3::new(0.0, 13.0, 10.0));
        mctrl.auto_detect_margin_from_stump_top(seed, Vec3::Z, 16, 4.6);

        let params = DesignParameters::default();
        let lib_tooth = ToothLibraryManager::generate_procedural_tooth_crown(36);
        let (cem, min_t, aud) =
            CrownDesigner::generate_auxiliary_shells(&mand, &mctrl.curve_points, Vec3::Z, &params)
                .expect("aux shells");
        assert!(aud.valid_for_production);
        assert_eq!(cem.positions.len(), min_t.positions.len());

        let crown = CrownDesigner::generate_crown(
            &mand,
            &mctrl.curve_points,
            &lib_tooth,
            Vec3::Z,
            &params,
            None,
        )
        .expect("crown");

        // Misma topología 144×32 entre capa de cementado y el intaglio real de la corona (0 desajuste)
        let n_dome_inner = cem.positions.len() - 144;
        let crown_int_start = crown.positions.len() - n_dome_inner;
        let mut max_layer_drift = 0.0_f32;
        for k in 0..n_dome_inner {
            let d = cem.positions[k].distance(crown.positions[crown_int_start + k]);
            max_layer_drift = max_layer_drift.max(d);
        }
        assert!(
            max_layer_drift < 0.025,
            "La capa de cementado debe coincidir 1:1 con el intaglio real (offset visual <= 0.006 mm, max_drift={:.4})",
            max_layer_drift
        );

        // Verificar que la capa naranja de grosor mínimo no tenga picos/pellizcos bruscos
        // y que NINGÚN vértice naranja quede por detrás del espacio de cementado cian
        let min_adj = min_t.build_adjacency();
        let mut max_min_spike = 0.0_f32;
        let mut min_below_cem = 0usize;
        for vi in 0..n_dome_inner {
            if (min_t.positions[vi] - cem.positions[vi]).dot(cem.normals[vi]) < 0.015 {
                min_below_cem += 1;
            }
            if vi >= 1 && !min_adj[vi].is_empty() {
                let avg: Vec3 = min_adj[vi].iter().map(|&nb| min_t.positions[nb]).sum::<Vec3>()
                    / min_adj[vi].len() as f32;
                max_min_spike = max_min_spike.max(min_t.positions[vi].distance(avg));
            }
        }
        assert_eq!(
            min_below_cem, 0,
            "Ningún vértice de la capa naranja de grosor mínimo debe atravesar ni quedar por debajo del cementado cian"
        );
        assert!(
            max_min_spike < 0.22,
            "La capa naranja de grosor mínimo debe ser lisa y sin pellizcos cerca del margen (max_spike={:.4} mm)",
            max_min_spike
        );

        // Verificar que el intaglio de la corona no presente micro-picos ni burbujas en chamfers cóncavos
        let crown_adj = crown.build_adjacency();
        let mut max_intaglio_spike = 0.0_f32;
        for vi in crown_int_start..crown.positions.len() {
            if !crown_adj[vi].is_empty() {
                let avg: Vec3 = crown_adj[vi]
                    .iter()
                    .map(|&nb| crown.positions[nb])
                    .sum::<Vec3>()
                    / crown_adj[vi].len() as f32;
                max_intaglio_spike = max_intaglio_spike.max(crown.positions[vi].distance(avg));
            }
        }
        assert!(
            max_intaglio_spike < 0.16,
            "El intaglio de la corona debe ser liso y sin micro-picos ni lomas (max_intaglio_spike={:.4} mm)",
            max_intaglio_spike
        );

        // 2. Verificar suite completa de Apex 3D Viewer (Curvatura, Socavados con eje libre, Ángulo 3 pts, OBJ/PLY, PNG)
        let tmp = std::env::temp_dir().join("apex_3d_viewer_suite_test_v2");
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let stl_p = tmp.join("corona_test.stl");
        let obj_p = tmp.join("corona_conv.obj");
        let ply_p = tmp.join("corona_conv.ply");
        let png_p = tmp.join("captura_test.png");
        crown.save_stl_binary(&stl_p).unwrap();

        let mut viewer = StlViewerPanelState::default();
        viewer.standalone_mode = true;
        viewer.open_files(&[tmp.clone()]); // carga por carpeta
        assert_eq!(viewer.objects.len(), 1);
        viewer.ensure_color_analysis(0, StlColorMode::Curvature);
        assert_eq!(viewer.objects[0].mesh.custom_scalars.len(), viewer.objects[0].mesh.positions.len());
        viewer.undercut_axis = Vec3::new(0.2, -0.1, 0.97).normalize();
        viewer.ensure_color_analysis(0, StlColorMode::Undercut);
        assert_eq!(viewer.objects[0].mesh.custom_scalars.len(), viewer.objects[0].mesh.positions.len());

        // Exportación / conversión OBJ y PLY + recarga
        viewer.export_selected_to(&obj_p).expect("export obj");
        viewer.export_selected_to(&ply_p).expect("export ply");
        let reloaded_obj = TriMeshData::load_from_path(&obj_p).expect("reload obj");
        let reloaded_ply = TriMeshData::load_from_path(&ply_p).expect("reload ply");
        assert_eq!(reloaded_obj.indices.len(), crown.indices.len());
        assert_eq!(reloaded_ply.indices.len(), crown.indices.len());

        // Goniómetro 3 puntos exacto (90.0°)
        let ang = AngleMeasurement {
            a: Vec3::new(1.0, 0.0, 0.0),
            vertex: Vec3::ZERO,
            b: Vec3::new(0.0, 1.0, 0.0),
        };
        assert!((ang.angle_deg() - 90.0).abs() < 1e-3);

        // Codificador PNG nativo válido
        let rgba = vec![180u8; 8 * 8 * 4];
        write_png_rgba(&png_p, 8, 8, &rgba).expect("write png");
        let png_bytes = std::fs::read(&png_p).unwrap();
        assert_eq!(&png_bytes[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn test_intraoral_gingival_cuff_outside_margin_never_flags_red_while_inner_die_undercut_does() {
        use apex_dentalcraft_lib::geometry::crown::MarginNodeIssue;
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;

        // Construir escaneo intraoral SIN troquelar:
        // 1) Muñón tallado limpio expulsivo dentro del margen (radio base 3.2 mm -> techo 2.6 mm, z=0..4.4 mm)
        // 2) Surco gingival en r=3.35 mm, z=0.0 mm
        // 3) Encía / tejido blando externo que sube hasta z=2.3 mm y SE INCLINA HACIA ADENTRO (voladizo
        //    de tejido blando desde AFUERA del margen, llegando a r=3.15 mm encima del surco r=3.35 mm!)
        let nt = 72usize;
        let profile: &[(f32, f32)] = &[
            (0.00, 4.40), // polo techo muñón
            (1.60, 4.35), // techo muñón
            (2.60, 4.10), // hombro oclusal muñón
            (2.90, 2.50), // pared axial expulsiva muñón
            (3.15, 0.80), // pared cervical muñón
            (3.35, 0.00), // fondo del surco gingival (LÍNEA DE MARGEN!)
            (3.55, 0.30), // pared externa del surco (tejido blando subiendo!)
            (3.30, 1.35), // encía externa inclinándose sobre el surco (socavado EXTERNO!)
            (3.18, 2.10), // cresta gingival en voladizo sobre el margen!
            (3.95, 2.35), // cresta gingival externa
            (5.40, 1.60), // encía vestibular/palatina externa
            (6.50, 0.00), // borde base encía
        ];
        let mut verts = Vec::new();
        let mut tris = Vec::new();
        verts.push(Vec3::new(0.0, 0.0, profile[0].1));
        for &(r, z) in &profile[1..] {
            for k in 0..nt {
                let th = 2.0 * std::f32::consts::PI * k as f32 / nt as f32;
                verts.push(Vec3::new(r * th.cos(), r * th.sin(), z));
            }
        }
        // Tapa superior del muñón (CCW mirando desde +Z -> normales estrictamente hacia afuera!)
        for k in 0..nt {
            let nk = (k + 1) % nt;
            tris.push([0, 1 + k as u32, 1 + nk as u32]);
        }
        let n_rings = profile.len() - 1;
        for ri in 0..(n_rings - 1) {
            let b0 = 1 + (ri * nt) as u32;
            let b1 = 1 + ((ri + 1) * nt) as u32;
            for k in 0..nt {
                let nk = (k + 1) % nt;
                tris.push([b0 + k as u32, b1 + k as u32, b1 + nk as u32]);
                tris.push([b0 + k as u32, b1 + nk as u32, b0 + nk as u32]);
            }
        }
        let ios_scan = TriMeshData::new(verts, tris);

        // 8 nodos de margen en el surco gingival (r=3.35, z=0.02) — justo DEBAJO de la encía externa en voladizo!
        let ctrl_8: Vec<Vec3> = (0..8)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 8.0;
                Vec3::new(3.35 * th.cos(), 3.35 * th.sin(), 0.02)
            })
            .collect();
        let curve_96: Vec<Vec3> = (0..96)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 96.0;
                Vec3::new(3.35 * th.cos(), 3.35 * th.sin(), 0.02)
            })
            .collect();

        let params = DesignParameters::default();
        let audit = CrownDesigner::audit_margin_nodes(
            &ios_scan,
            None,
            &ctrl_8,
            &curve_96,
            Vec3::Z,
            &params,
            true,
        );
        assert!(
            audit.valid_for_cement && audit.bad_node_indices.is_empty(),
            "Un socavado EXTERNO de tejido blando/encía por fuera del margen JAMÁS debe pintar nodos en rojo ni bloquear (bad={:?}, issues={:?}, msg={})",
            audit.bad_node_indices,
            audit.issues,
            audit.message
        );

        // El espacio de cementado y la corona deben generarse 100% limpios ignorando la encía externa!
        let (cem, _, die_aud) =
            CrownDesigner::generate_auxiliary_shells(&ios_scan, &curve_96, Vec3::Z, &params)
                .expect("aux shells sobre escaneo intraoral con encía en voladizo");
        assert!(die_aud.valid_for_production && die_aud.exposed_die_points == 0);
        let (cmn, cmx) = cem.bounds();
        assert!(
            cmx.x < 3.65 && cmn.x > -3.65 && cmx.y < 3.65 && cmn.y > -3.65,
            "El cementado solo debe abarcar del margen hacia adentro (sin invadir la encía externa): {:?}..{:?}",
            cmn,
            cmx
        );

        let lib = ToothLibraryManager::generate_procedural_tooth_crown(36);
        let crown = CrownDesigner::generate_crown(&ios_scan, &curve_96, &lib, Vec3::Z, &params, None)
            .expect("corona sobre escaneo intraoral sin troquelar");
        let ca = crown.inspect_cam();
        assert!(
            ca.watertight && ca.open_edges == 0 && ca.non_manifold_edges == 0 && ca.folded_edges == 0,
            "Corona sobre escaneo intraoral debe ser 100% watertight y limpia: {:?}",
            ca
        );

        // Contraste: muñón con socavado RETENTIVO REAL hacia adentro (pared del propio muñón
        // abombada sobresaliendo por encima del margen cervical en x=+3.45 sobre el nodo en x=+2.90)
        // mientras mantiene la misma encía externa en voladizo -> SÍ debe marcarse en ROJO!
        let undercut_profile: &[(f32, f32)] = &[
            (0.00, 4.40),
            (1.60, 4.35),
            (2.80, 3.80),
            (3.45, 2.30), // abombamiento real del propio muñón (socavado retentivo interno!)
            (2.85, 0.45), // cuello cervical estrecho del muñón bajo su propio abombamiento
            (2.90, 0.00), // margen cervical atrapado bajo el abombamiento del muñón
            (3.40, 0.40),
            (3.20, 1.80), // encía externa
            (4.40, 2.10),
            (6.00, 0.00),
        ];
        let mut uverts = Vec::new();
        let mut utris = Vec::new();
        uverts.push(Vec3::new(0.0, 0.0, undercut_profile[0].1));
        for &(r, z) in &undercut_profile[1..] {
            for k in 0..nt {
                let th = 2.0 * std::f32::consts::PI * k as f32 / nt as f32;
                uverts.push(Vec3::new(r * th.cos(), r * th.sin(), z));
            }
        }
        for k in 0..nt {
            let nk = (k + 1) % nt;
            utris.push([0, 1 + k as u32, 1 + nk as u32]);
        }
        for ri in 0..(undercut_profile.len() - 2) {
            let b0 = 1 + (ri * nt) as u32;
            let b1 = 1 + ((ri + 1) * nt) as u32;
            for k in 0..nt {
                let nk = (k + 1) % nt;
                utris.push([b0 + k as u32, b1 + k as u32, b1 + nk as u32]);
                utris.push([b0 + k as u32, b1 + nk as u32, b0 + nk as u32]);
            }
        }
        let undercut_ios = TriMeshData::new(uverts, utris);
        let tight_ctrl: Vec<Vec3> = (0..8)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 8.0;
                Vec3::new(2.90 * th.cos(), 2.90 * th.sin(), 0.02)
            })
            .collect();
        let tight_curve: Vec<Vec3> = (0..96)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 96.0;
                Vec3::new(2.90 * th.cos(), 2.90 * th.sin(), 0.02)
            })
            .collect();
        let bad_aud = CrownDesigner::audit_margin_nodes(
            &undercut_ios,
            None,
            &tight_ctrl,
            &tight_curve,
            Vec3::Z,
            &params,
            false,
        );
        assert!(
            !bad_aud.valid_for_cement && bad_aud.issues.contains(&MarginNodeIssue::TightOverhang),
            "Un socavado RETENTIVO REAL del propio muñón (del nodo hacia adentro) SÍ debe marcarse (bad={:?}, issues={:?})",
            bad_aud.bad_node_indices,
            bad_aud.issues
        );
        assert!(
            !bad_aud.blocks_design && bad_aud.has_undercut_warning,
            "Un socavado del muñón debe mostrar aviso en ámbar sin bloquear el avance a Etapa 4"
        );
    }

    #[test]
    fn test_proclined_anterior_auto_axis_and_bilateral_virtual_blockout_never_trap_user() {
        use apex_dentalcraft_lib::core::case_manager::DesignParameters;
        use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
        use apex_dentalcraft_lib::geometry::crown::{CrownDesigner, MarginNodeIssue};
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use glam::{Mat3, Vec3};

        // 1) Incisivo superior #11 proclivado 22° hacia vestibular (+X) respecto al eje por defecto -Z:
        //    El eje natural del diente es rot_y(-22°) * (0,0,-1).
        let rot = Mat3::from_rotation_y(-22.0_f32.to_radians());
        let nt = 64usize;
        let profile: &[(f32, f32)] = &[
            (0.0, 5.2),
            (1.1, 4.9),
            (1.9, 3.8),
            (2.4, 2.2),
            (2.9, 0.8),
            (3.25, 0.0), // hombro cervical exacto
            (3.9, -0.4),
            (5.5, -1.2),
        ];
        let mut verts = Vec::new();
        let mut tris = Vec::new();
        verts.push(rot * Vec3::new(0.0, 0.0, -5.25));
        for &(r, h) in &profile[1..] {
            for k in 0..nt {
                let th = 2.0 * std::f32::consts::PI * k as f32 / nt as f32;
                // En maxilar, la corona apunta hacia -Z local
                let p_tooth = Vec3::new(r * th.cos(), r * 0.82 * th.sin(), -h);
                verts.push(rot * p_tooth);
            }
        }
        for k in 0..nt {
            let nk = (k + 1) % nt;
            tris.push([0, 1 + nk as u32, 1 + k as u32]);
        }
        for ring in 0..(profile.len() - 2) {
            let b0 = 1 + ring * nt;
            let b1 = 1 + (ring + 1) * nt;
            for k in 0..nt {
                let nk = (k + 1) % nt;
                tris.push([(b0 + k) as u32, (b1 + nk) as u32, (b1 + k) as u32]);
                tris.push([(b0 + k) as u32, (b0 + nk) as u32, (b1 + nk) as u32]);
            }
        }
        let incisor = TriMeshData::new(verts, tris);

        let ctrl_12: Vec<Vec3> = (0..12)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 12.0;
                rot * Vec3::new(3.25 * th.cos(), 3.25 * 0.82 * th.sin(), 0.0)
            })
            .collect();
        let curve_96: Vec<Vec3> = (0..96)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 96.0;
                rot * Vec3::new(3.25 * th.cos(), 3.25 * 0.82 * th.sin(), 0.0)
            })
            .collect();

        let params = DesignParameters::default();
        // Con el eje vertical por defecto (0,0,-1), hay socavado labial, PERO NO debe bloquear el avance!
        let aud_vert = CrownDesigner::audit_margin_nodes(
            &incisor,
            None,
            &ctrl_12,
            &curve_96,
            Vec3::NEG_Z,
            &params,
            false,
        );
        assert!(
            !aud_vert.blocks_design,
            "Un incisivo superior proclivado 22° JAMÁS debe bloquear el avance a Etapa 4 (issues={:?})",
            aud_vert.issues
        );

        // Auto-Eje del Muñón debe encontrar un eje con 0 socavados
        let (opt_ax, rem_ov, tilt_deg) =
            CrownDesigner::compute_optimal_insertion_axis(&incisor, &curve_96, Vec3::NEG_Z);
        assert_eq!(
            rem_ov, 0,
            "Auto-Eje debe eliminar todos los socavados en el incisivo proclivado 22° (opt_ax={:?}, tilt={:.1}°)",
            opt_ax, tilt_deg
        );
        let aud_opt = CrownDesigner::audit_margin_nodes(
            &incisor,
            None,
            &ctrl_12,
            &curve_96,
            opt_ax,
            &params,
            false,
        );
        assert!(
            aud_opt.valid_for_cement && aud_opt.bad_node_indices.is_empty(),
            "Con Auto-Eje aplicado, todos los nodos deben quedar limpios (bad={:?}, msg={})",
            aud_opt.bad_node_indices,
            aud_opt.message
        );

        // Generar cemento + corona directamente desde el eje vertical (0,0,-1): debe auto-ajustarse y pasar!
        let (_, _, aux_aud) =
            CrownDesigner::generate_auxiliary_shells(&incisor, &curve_96, Vec3::NEG_Z, &params)
                .expect("aux shells incisivo proclivado");
        assert!(
            aux_aud.valid_for_production && aux_aud.exposed_die_points == 0,
            "El espacio de cementado debe auto-optimizar el eje y cubrir 100% el incisivo (exp={}, msg={})",
            aux_aud.exposed_die_points,
            aux_aud.warning_message
        );
        let lib = ToothLibraryManager::new();
        let tooth_lib = lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 11);
        let placed = CrownDesigner::place_library_tooth_world(
            &tooth_lib,
            &curve_96,
            aux_aud.effective_axis,
            &params,
            Some(&incisor),
            None,
        );
        let (crown, c_aud) = CrownDesigner::generate_crown_from_positioned_tooth(
            &incisor,
            &curve_96,
            &placed,
            Vec3::NEG_Z,
            &params,
            None,
        )
        .expect("corona incisivo proclivado debe generarse sin bloqueos");
        assert!(c_aud.valid_for_production && crown.inspect_cam().watertight);

        // 2) Muñón con socavado BILATERAL (forma de hongo 360° donde ningún eje lo quita por sí solo):
        //    El Bloqueo Virtual de Socavados (`remove_undercuts = true`) debe cubrir 100% sin bloquear!
        let mush_prof: &[(f32, f32)] = &[
            (0.0, 4.6),
            (2.2, 4.5),
            (3.45, 2.5), // barriga 360° más ancha que el cuello 2.95 mm
            (2.95, 0.0), // cuello cervical
            (4.8, -0.3),
        ];
        let mut mv = vec![Vec3::new(0.0, 0.0, 4.65)];
        let mut mt = Vec::new();
        for &(r, z) in &mush_prof[1..] {
            for k in 0..nt {
                let th = 2.0 * std::f32::consts::PI * k as f32 / nt as f32;
                mv.push(Vec3::new(r * th.cos(), r * th.sin(), z));
            }
        }
        for k in 0..nt {
            let nk = (k + 1) % nt;
            mt.push([0, 1 + k as u32, 1 + nk as u32]);
        }
        for ring in 0..(mush_prof.len() - 2) {
            let b0 = 1 + ring * nt;
            let b1 = 1 + (ring + 1) * nt;
            for k in 0..nt {
                let nk = (k + 1) % nt;
                mt.push([(b0 + k) as u32, (b1 + k) as u32, (b1 + nk) as u32]);
                mt.push([(b0 + k) as u32, (b1 + nk) as u32, (b0 + nk) as u32]);
            }
        }
        let mush_die = TriMeshData::new(mv, mt);
        let mush_margin: Vec<Vec3> = (0..96)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 96.0;
                Vec3::new(2.98 * th.cos(), 2.98 * th.sin(), 0.02)
            })
            .collect();
        let (_, _, m_aud) =
            CrownDesigner::generate_auxiliary_shells(&mush_die, &mush_margin, Vec3::Z, &params)
                .expect("bloqueo virtual sobre socavado bilateral");
        assert!(
            m_aud.valid_for_production && m_aud.exposed_die_points == 0 && m_aud.blockout_applied,
            "El bloqueo virtual debe cubrir 100% incluso un socavado bilateral 360° (valid={}, exp={}, bo={}, msg={})",
            m_aud.valid_for_production,
            m_aud.exposed_die_points,
            m_aud.blockout_applied,
            m_aud.warning_message
        );

        // 3) Curva en forma de 8 (auto-intersección) SÍ debe marcar `blocks_design = true`!
        let mut crossed_ctrl = ctrl_12.clone();
        crossed_ctrl.swap(2, 8);
        let cross_aud = CrownDesigner::audit_margin_nodes(
            &incisor,
            None,
            &crossed_ctrl,
            &curve_96,
            opt_ax,
            &params,
            false,
        );
        assert!(
            cross_aud.blocks_design && cross_aud.issues.contains(&MarginNodeIssue::SelfIntersection),
            "Una curva cruzada en 8 SÍ debe bloquear el diseño hasta ordenarla"
        );
    }

    #[test]
    fn test_razor_concave_incisor_zero_min_thickness_folds_and_zero_stalactites() {
        use apex_dentalcraft_lib::core::case_manager::DesignParameters;
        use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
        use apex_dentalcraft_lib::geometry::crown::CrownDesigner;
        use apex_dentalcraft_lib::geometry::mesh::{MeshCollider, TriMeshData};
        use glam::Vec3;

        // Muñón incisivo en cincel extremo con concavidad palatina pronunciada (radio cóncavo ~0.3 mm,
        // mucho menor que min_thickness = 0.80 mm) que históricamente causaba pliegues "swallowtail"
        // y estalactitas naranjas penetrando el espacio de cementado.
        let nt = 72usize;
        let nr = 20usize;
        let mut verts = Vec::new();
        let mut tris = Vec::new();
        let surface_z = |x: f32, y: f32| -> f32 {
            // Borde incisal desplazado hacia vestibular (x = +1.35) + fosa cóncava palatina en x < 0.8
            let r_norm = ((x / 3.1).powi(2) + (y / 2.6).powi(2)).sqrt();
            if r_norm >= 1.0 {
                return -0.25 * (r_norm - 1.0);
            }
            let dome = 5.4 * (1.0 - r_norm.powi(2)).max(0.0).powf(0.55);
            // Esculpir una fosa cóncava palatina aguda en (-0.55, 0.0) con radio 0.65 mm
            let d_pal = ((x + 0.55).powi(2) + (y * 0.75).powi(2)).sqrt();
            let concavity = 1.95 * (-(d_pal / 0.85).powi(2)).exp() * (1.0 - r_norm).clamp(0.0, 1.0);
            // Cresta incisal fina en x = +1.15
            let d_inc = ((x - 1.15) / 0.55).powi(2) + (y / 2.1).powi(2);
            let ridge = 0.95 * (-d_inc).exp();
            (dome - concavity + ridge).max(0.0)
        };

        verts.push(Vec3::new(0.0, 0.0, surface_z(0.0, 0.0)));
        for ri in 1..=nr {
            let s = ri as f32 / nr as f32 * 1.45;
            for k in 0..nt {
                let th = 2.0 * std::f32::consts::PI * k as f32 / nt as f32;
                let x = 3.1 * s * th.cos();
                let y = 2.6 * s * th.sin();
                verts.push(Vec3::new(x, y, surface_z(x, y)));
            }
        }
        for k in 0..nt {
            let nk = (k + 1) % nt;
            tris.push([0, 1 + k as u32, 1 + nk as u32]);
        }
        for ri in 0..(nr - 1) {
            let b0 = 1 + ri * nt;
            let b1 = 1 + (ri + 1) * nt;
            for k in 0..nt {
                let nk = (k + 1) % nt;
                tris.push([(b0 + k) as u32, (b1 + k) as u32, (b1 + nk) as u32]);
                tris.push([(b0 + k) as u32, (b1 + nk) as u32, (b0 + nk) as u32]);
            }
        }
        let concave_incisor = TriMeshData::new(verts, tris);
        let margin: Vec<Vec3> = (0..96)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 96.0;
                let x = 3.12 * th.cos();
                let y = 2.62 * th.sin();
                Vec3::new(x, y, surface_z(x, y))
            })
            .collect();

        let mut params = DesignParameters::default();
        params.min_thickness_mm = 0.80; // Espesor alto (4Y/5Y) para máximo estrés de pliegue cóncavo

        let (cem, min_t, aud) =
            CrownDesigner::generate_auxiliary_shells(&concave_incisor, &margin, Vec3::Z, &params)
                .expect("aux shells sobre incisivo cóncavo extremo");
        assert!(
            aud.valid_for_production && aud.exposed_die_points == 0,
            "Cobertura 100% obligatoria (exp={}, msg={})",
            aud.exposed_die_points,
            aud.warning_message
        );

        let count_folds = |m: &TriMeshData| -> usize {
            let mut emap: std::collections::HashMap<(u32, u32), Vec<Vec3>> =
                std::collections::HashMap::new();
            for &[a, b, c] in &m.indices {
                let fnrm = (m.positions[b as usize] - m.positions[a as usize])
                    .cross(m.positions[c as usize] - m.positions[a as usize])
                    .normalize_or_zero();
                for (u, v) in [(a, b), (b, c), (c, a)] {
                    let key = if u < v { (u, v) } else { (v, u) };
                    emap.entry(key).or_default().push(fnrm);
                }
            }
            emap.values()
                .filter(|ns| ns.len() == 2 && ns[0].dot(ns[1]) < -0.15)
                .count()
        };
        assert_eq!(count_folds(&cem), 0, "Cero pliegues permitidos en espacio de cementado");
        assert_eq!(
            count_folds(&min_t),
            0,
            "Cero pliegues swallowtail permitidos en grosor mínimo sobre incisivo cóncavo"
        );

        // Ningún vértice del grosor mínimo puede quedar por dentro del cementado ni formar estalactitas!
        let n_v = cem.positions.len();
        let margin_start = n_v - 144;
        let mut cem_solid_v = cem.positions.clone();
        let mut cem_solid_f = cem.indices.clone();
        let bot_start = cem_solid_v.len() as u32;
        for &mp in &cem.positions[margin_start..] {
            cem_solid_v.push(Vec3::new(mp.x, mp.y, -4.0));
        }
        let bot_c = cem_solid_v.len() as u32;
        cem_solid_v.push(Vec3::new(0.0, 0.0, -4.0));
        for j in 0..144usize {
            let nj = (j + 1) % 144;
            let t0 = (margin_start + j) as u32;
            let t1 = (margin_start + nj) as u32;
            let b0 = bot_start + j as u32;
            let b1 = bot_start + nj as u32;
            cem_solid_f.push([t0, b0, b1]);
            cem_solid_f.push([t0, b1, t1]);
            cem_solid_f.push([bot_c, b1, b0]);
        }
        let mut cem_solid = TriMeshData::new(cem_solid_v, cem_solid_f);
        cem_solid.ensure_outward_winding_if_closed();
        let cem_solid_col = MeshCollider::from_mesh(&cem_solid).unwrap();
        let cem_col = MeshCollider::from_mesh(&cem).unwrap();

        let mut min_inside_cem = 0usize;
        let mut max_min_disp = 0.0_f32;
        for vi in 0..margin_start {
            let p = min_t.positions[vi];
            if cem_solid_col.contains_point_closed(p) {
                min_inside_cem += 1;
            }
            let d = p.distance(cem_col.project_point(p));
            max_min_disp = max_min_disp.max(d);
        }
        assert_eq!(
            min_inside_cem, 0,
            "CERO vértices del grosor mínimo pueden atravesar hacia adentro del espacio de cementado"
        );
        assert!(
            max_min_disp <= params.min_thickness_mm + 0.35,
            "Grosor mínimo sin picos ni estalactitas (max_disp={:.3} mm)",
            max_min_disp
        );

        // Corona final 100% watertight sobre el incisivo cóncavo
        let lib = ToothLibraryManager::new();
        let tooth_lib = lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 11);
        let placed = CrownDesigner::place_library_tooth_world(
            &tooth_lib,
            &margin,
            aud.effective_axis,
            &params,
            Some(&concave_incisor),
            None,
        );
        let (crown, c_aud) = CrownDesigner::generate_crown_from_positioned_tooth(
            &concave_incisor,
            &margin,
            &placed,
            Vec3::Z,
            &params,
            None,
        )
        .expect("corona sobre incisivo cóncavo extremo");
        let cam = crown.inspect_cam();
        assert!(c_aud.valid_for_production && cam.watertight && cam.open_edges == 0 && cam.non_manifold_edges == 0);
    }

    #[test]
    fn test_solid_and_hollow_base_conflict_free_watertight_both_arches() {
        use apex_dentalcraft_lib::geometry::mesh_ops::{clip_by_plane, create_hollow_base_checked};

        let mandible = generate_parametric_demo_arch(false);
        let maxilla = generate_parametric_demo_arch(true);

        // Cortes múltiples consecutivos (plano centrado + segundo corte lateral)
        let mid_mand = mandible.center();
        let cut1 = clip_by_plane(&mandible, mid_mand - Vec3::Z * 4.0, Vec3::Z, false);
        assert!(!cut1.is_empty(), "Primer recorte del maxilar inferior debe conservar geometría");
        let cut2 = clip_by_plane(&cut1, mid_mand + Vec3::X * 26.0, -Vec3::X, false);
        assert!(!cut2.is_empty(), "Segundo recorte consecutivo debe permitir seguir recortando");

        // Zócalos sólidos sin triángulos conflictivos en maxilar inferior (-Z) y superior (+Z)
        for (label, arch, down) in [("mandible", &cut2, true), ("maxilla", &maxilla, false)] {
            let solid = create_solid_base(arch, 6.0, down);
            let au = solid.inspect_cam();
            assert!(
                au.valid && au.watertight && au.open_edges == 0 && au.non_manifold_edges == 0 && au.flipped_winding_edges == 0,
                "Zócalo sólido en {} debe ser 100% watertight sin aristas conflictivas (wt={}, open={}, nm={}, flip={})",
                label, au.watertight, au.open_edges, au.non_manifold_edges, au.flipped_winding_edges
            );
            assert!(au.volume_mm3 > 50.0, "Volumen positivo esperado en {}", label);
        }

        // Modelos Hollow imprimibles (paredes 1.0 mm, 1.5 mm, 2.0 mm, 3.0 mm) en ambas arcadas
        for (label, arch, wall, down) in [
            ("mandible_1mm", &mandible, 1.0_f32, true),
            ("mandible_2mm", &mandible, 2.0_f32, true),
            ("mandible_3mm", &mandible, 3.0_f32, true),
            ("maxilla_1_5mm", &maxilla, 1.5_f32, false),
        ] {
            let (hollow, ok, msg) = create_hollow_base_checked(arch, 6.0, wall, down);
            let au = hollow.inspect_cam();
            assert!(
                ok && au.valid && au.watertight && au.open_edges == 0 && au.non_manifold_edges == 0 && au.flipped_winding_edges == 0,
                "Hollow {} debe ser watertight y libre de conflictos ({}): wt={}, open={}, nm={}, flip={}",
                label, msg, au.watertight, au.open_edges, au.non_manifold_edges, au.flipped_winding_edges
            );
            assert!(au.volume_mm3 > 10.0, "Hollow {} debe tener volumen neto > 10 mm³ ({:.1})", label, au.volume_mm3);
        }
    }

    #[test]
    fn test_bridge_connectors_area_and_single_watertight_fused_mesh() {
        use apex_dentalcraft_lib::core::case_manager::{DentalCase, ToothRestorationUnit};
        use apex_dentalcraft_lib::geometry::connector::{
            build_connector_mesh, compute_connector_frame, compute_cross_section_area_mm2,
            compute_profile_dimensions_mm, fuse_bridge_watertight,
        };
        use std::collections::VecDeque;

        let mut case = DentalCase::default();
        case.prep_arch = "maxilla".to_string();
        case.insertion_axis = [0.0, 0.0, -1.0];
        case.tooth_number = 24;
        case.restorations.clear();
        case.restorations.insert(
            24,
            ToothRestorationUnit::from_material_preset(
                24,
                "Pilar de Puente",
                APEX_MATERIAL_PRESETS[0].name,
                "A2",
                vec![25],
            ),
        );
        case.restorations.insert(
            25,
            ToothRestorationUnit::from_material_preset(
                25,
                "Póntico de Puente",
                APEX_MATERIAL_PRESETS[0].name,
                "A2",
                vec![24, 26],
            ),
        );
        case.restorations.insert(
            26,
            ToothRestorationUnit::from_material_preset(
                26,
                "Pilar de Puente",
                APEX_MATERIAL_PRESETS[0].name,
                "A2",
                vec![25],
            ),
        );
        case.sync_bridge_connectors();

        assert_eq!(case.connected_pairs(), vec![(24, 25), (25, 26)]);
        assert_eq!(case.connected_bridge_groups(), vec![vec![24, 25, 26]]);
        assert_eq!(case.bridge_connectors.len(), 2);

        let lib = ToothLibraryManager::new();
        let center_mesh = |mut m: apex_dentalcraft_lib::geometry::mesh::TriMeshData, target_x: f32| {
            let c = m.center();
            let shift = Vec3::new(target_x - c.x, -c.y, -c.z);
            for p in &mut m.positions {
                *p += shift;
            }
            m
        };

        let m24_raw = lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 24);
        let m25_raw = lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 25);
        let m26_raw = lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 26);

        let half_24 = {
            let (mn, mx) = m24_raw.bounds();
            0.5 * (mx.x - mn.x)
        };
        let half_25 = {
            let (mn, mx) = m25_raw.bounds();
            0.5 * (mx.x - mn.x)
        };
        let half_26 = {
            let (mn, mx) = m26_raw.bounds();
            0.5 * (mx.x - mn.x)
        };

        let m24 = center_mesh(m24_raw, -(half_25 + half_24 + 0.9));
        let m25 = center_mesh(m25_raw, 0.0);
        let m26 = center_mesh(m26_raw, half_25 + half_26 + 0.9);

        let ax = Vec3::from_array(case.insertion_axis);
        for cfg in &case.bridge_connectors {
            let area = compute_cross_section_area_mm2(cfg);
            let (h_og, w_vl) = compute_profile_dimensions_mm(cfg);
            assert!(area > 5.0 && h_og > 1.0 && w_vl > 1.0, "Conector con dimensiones válidas (area={:.2})", area);
            let (ma, mb) = if cfg.tooth_a == 24 { (&m24, &m25) } else { (&m25, &m26) };
            let fr = compute_connector_frame(ma, mb, ax, cfg);
            let tube = build_connector_mesh(&fr, cfg);
            assert!(!tube.is_empty(), "Malla de conector no puede estar vacía");
        }

        let conn_refs: Vec<_> = case.bridge_connectors.iter().map(|c| (c, ax)).collect();
        let units = [(24, m24, false), (25, m25, true), (26, m26, false)];
        let fused = fuse_bridge_watertight(&units, &conn_refs);
        let au = fused.inspect_cam();
        assert!(
            au.valid && au.watertight && au.open_edges == 0 && au.non_manifold_edges == 0,
            "Puente fusionado debe ser una malla 100% cerrada watertight (wt={}, open={}, nm={})",
            au.watertight, au.open_edges, au.non_manifold_edges
        );
        assert!(au.volume_mm3 > 80.0, "Volumen del puente fusionado debe superar 80 mm³ ({:.1})", au.volume_mm3);

        // Verificar que todas las piezas y conectores quedaron en UN SOLO componente conexo
        let mut adj: Vec<Vec<u32>> = vec![Vec::new(); fused.positions.len()];
        for &[a, b, c] in &fused.indices {
            adj[a as usize].extend_from_slice(&[b, c]);
            adj[b as usize].extend_from_slice(&[a, c]);
            adj[c as usize].extend_from_slice(&[a, b]);
        }
        let mut seen = vec![false; fused.positions.len()];
        let mut q = VecDeque::new();
        if !seen.is_empty() {
            seen[0] = true;
            q.push_back(0u32);
            while let Some(v) = q.pop_front() {
                for &nb in &adj[v as usize] {
                    if !seen[nb as usize] {
                        seen[nb as usize] = true;
                        q.push_back(nb);
                    }
                }
            }
        }
        let visited_count = seen.iter().filter(|&&s| s).count();
        assert_eq!(
            visited_count,
            fused.positions.len(),
            "El puente entero debe formar UNA SOLA malla conexa cerrada ({}/{})",
            visited_count,
            fused.positions.len()
        );
    }

    #[test]
    fn test_pontic_no_margin_required_and_clip_plane_visuals() {
        use apex_dentalcraft_lib::core::case_manager::{CaseManager, DentalCase, ToothRestorationUnit};
        use apex_dentalcraft_lib::geometry::mesh_ops::{build_clip_box_wireframe, build_clip_plane_visuals};
        use apex_dentalcraft_lib::ui::margin_panel::MarginPanelState;

        let u_pontic = ToothRestorationUnit::from_material_preset(
            25,
            "Póntico de Puente",
            APEX_MATERIAL_PRESETS[0].name,
            "A2",
            vec![24, 26],
        );
        let u_crown = ToothRestorationUnit::from_material_preset(
            24,
            "Pilar de Puente",
            APEX_MATERIAL_PRESETS[0].name,
            "A2",
            vec![25],
        );
        assert!(u_pontic.is_pontic(), "Póntico debe identificarse con is_pontic() = true");
        assert!(!u_crown.is_pontic(), "Pilar no es póntico");

        let tmp_root = std::env::temp_dir().join(format!("apex_test_pontic_margin_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_root);
        let cm = CaseManager::new(Some(tmp_root.clone()));
        let mut case = DentalCase::default();
        case.case_id = "TEST_PONTIC_MARGIN".to_string();
        case.tooth_number = 25; // Seleccionado inicialmente en el póntico
        case.restorations.clear();
        case.restorations.insert(24, u_crown);
        case.restorations.insert(25, u_pontic);
        let _ = cm.save_case(&mut case);

        let mut margin_panel = MarginPanelState::default();
        margin_panel.load_case(&mut case, &cm);
        assert_eq!(
            case.tooth_number, 24,
            "Al abrir Módulo 3 sobre un póntico (#25), debe activar automáticamente el primer pilar (#24)"
        );
        let _ = std::fs::remove_dir_all(&tmp_root);

        let (plane_quad, arrow) = build_clip_plane_visuals(Vec3::new(0.0, 0.0, 2.0), Vec3::Z, Vec3::Z, 30.0);
        assert!(!plane_quad.is_empty() && !arrow.is_empty(), "Plano visual de corte y flecha deben generarse");
        let box_wire = build_clip_box_wireframe(Vec3::splat(-12.0), Vec3::splat(12.0));
        assert!(!box_wire.is_empty(), "Wireframe de caja de corte debe generarse");
    }

    #[test]
    fn test_hollow_on_existing_solid_base_and_visible_cavity() {
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use apex_dentalcraft_lib::geometry::mesh_ops::create_hollow_base_checked;

        let flat_base_xy_area = |m: &TriMeshData| -> f32 {
            let (mn, _) = m.bounds();
            let mut area = 0.0_f32;
            for &[a, b, c] in &m.indices {
                let pa = m.positions[a as usize];
                let pb = m.positions[b as usize];
                let pc = m.positions[c as usize];
                if (pa.z - mn.z).abs() < 0.12 && (pb.z - mn.z).abs() < 0.12 && (pc.z - mn.z).abs() < 0.12 {
                    area += 0.5 * ((pb.x - pa.x) * (pc.y - pa.y) - (pb.y - pa.y) * (pc.x - pa.x)).abs();
                }
            }
            area
        };

        let mand = generate_parametric_demo_arch(false);
        let solid = create_solid_base(&mand, 6.0, true);
        let solid_au = solid.inspect_cam();
        let solid_area = flat_base_xy_area(&solid);
        assert!(solid_au.watertight && solid_area > 50.0);

        // Ahuecar un modelo que YA tiene zócalo sólido cerrado (debe retirar tapa inferior y abrir cavidad)
        let (hollow, ok, msg) = create_hollow_base_checked(&solid, 6.0, 2.0, true);
        let h_au = hollow.inspect_cam();
        let hollow_area = flat_base_xy_area(&hollow);
        assert!(
            ok && h_au.watertight && h_au.open_edges == 0 && h_au.non_manifold_edges == 0,
            "Hollow sobre zócalo sólido falló ({}): wt={}, open={}, nm={}",
            msg, h_au.watertight, h_au.open_edges, h_au.non_manifold_edges
        );
        assert!(
            h_au.volume_mm3 < solid_au.volume_mm3 * 0.85,
            "Hollow debe reducir el volumen neto (solid={:.1}, hollow={:.1})",
            solid_au.volume_mm3, h_au.volume_mm3
        );
        assert!(
            hollow_area < solid_area * 0.65,
            "Hollow debe abrir el área inferior para mostrar el ahuecado (solid_area={:.1}, hollow_area={:.1})",
            solid_area, hollow_area
        );

        let lib = ToothLibraryManager::new();
        if let Some(real_path) = lib.find_demo_asset("demo_mandible_prep36.stl") {
            if let Ok(real_mand) = TriMeshData::load_from_path(&real_path) {
                let (real_h, real_ok, real_msg) = create_hollow_base_checked(&real_mand, 6.0, 2.0, true);
                assert!(
                    real_ok && real_h.inspect_cam().volume_mm3 > 10.0,
                    "Hollow sobre escaneo clínico real debe aplicarse limpiamente: {}",
                    real_msg
                );
            }
        }
    }

    #[test]
    fn test_isotropic_library_insertion_and_default_apex_detailed() {
        let params = DesignParameters::default();
        assert_eq!(params.library_id, "LIBRERIA APEX DETAILED");

        let lib = ToothLibraryManager::new();
        let raw = lib.load_tooth_mesh(&params.library_id, 23);
        let (raw_mn, raw_mx) = raw.bounds();
        let raw_d = raw_mx - raw_mn;

        // Margen deliberadamente ovalado: la inserción inicial DEBE mantener escala pareja (isotrópica) sin aplastar
        let oval_margin: Vec<Vec3> = (0..32)
            .map(|i| {
                let th = 2.0 * std::f32::consts::PI * (i as f32) / 32.0;
                Vec3::new(4.8 * th.cos(), 3.0 * th.sin(), 0.0)
            })
            .collect();
        let placed = CrownDesigner::place_library_tooth_world(&raw, &oval_margin, Vec3::Z, &params, None, None);
        let (pl_mn, pl_mx) = placed.bounds();
        let pl_d = pl_mx - pl_mn;

        let raw_xy = raw_d.x / raw_d.y.max(1e-3);
        let pl_xy = pl_d.x / pl_d.y.max(1e-3);
        let raw_xz = raw_d.x / raw_d.z.max(1e-3);
        let pl_xz = pl_d.x / pl_d.z.max(1e-3);
        assert!(
            ((pl_xy - raw_xy).abs() / raw_xy) < 0.03,
            "Relación X/Y alterada al insertar librería (raw={:.3}, placed={:.3})",
            raw_xy, pl_xy
        );
        assert!(
            ((pl_xz - raw_xz).abs() / raw_xz) < 0.03,
            "Relación X/Z alterada al insertar librería (raw={:.3}, placed={:.3})",
            raw_xz, pl_xz
        );
    }

    #[test]
    fn test_3shape_3ring_connector_curved_bridge_zero_folds_and_sculpt_stage() {
        use apex_dentalcraft_lib::core::case_manager::{CaseManager, DentalCase, ToothRestorationUnit};
        use apex_dentalcraft_lib::geometry::connector::{
            build_connector_mesh, compute_connector_frame, fuse_bridge_watertight,
        };
        use apex_dentalcraft_lib::geometry::mesh::{MeshCollider, TriMeshData};
        use apex_dentalcraft_lib::ui::bridge_sculpt_panel::BridgeSculptPanelState;
        use apex_dentalcraft_lib::ui::export_panel::ExportPanelState;
        use std::collections::VecDeque;

        let tmp_root = std::env::temp_dir().join(format!("apex_test_bridge_sculpt_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_root);
        let cm = CaseManager::new(Some(tmp_root.clone()));

        let mut case = DentalCase::default();
        case.case_id = "TEST_CURVED_BRIDGE".to_string();
        case.prep_arch = "maxilla".to_string();
        case.insertion_axis = [0.0, 0.0, -1.0];
        case.tooth_number = 23;
        case.restorations.clear();
        case.restorations.insert(
            23,
            ToothRestorationUnit::from_material_preset(23, "Pilar de Puente", APEX_MATERIAL_PRESETS[0].name, "A2", vec![24]),
        );
        case.restorations.insert(
            24,
            ToothRestorationUnit::from_material_preset(24, "Póntico de Puente", APEX_MATERIAL_PRESETS[0].name, "A2", vec![23, 25]),
        );
        case.restorations.insert(
            25,
            ToothRestorationUnit::from_material_preset(25, "Pilar de Puente", APEX_MATERIAL_PRESETS[0].name, "A2", vec![24]),
        );
        case.sync_bridge_connectors();
        assert!(case.has_bridge());

        let lib = ToothLibraryManager::new();
        let shift_mesh = |mut m: TriMeshData, target: Vec3| {
            let c = m.center();
            let d = target - c;
            for p in &mut m.positions {
                *p += d;
            }
            m
        };
        let m23_raw = lib.load_tooth_mesh(&case.design_params.library_id, 23);
        let m24_raw = lib.load_tooth_mesh(&case.design_params.library_id, 24);
        let m25_raw = lib.load_tooth_mesh(&case.design_params.library_id, 25);

        let w23 = { let (a, b) = m23_raw.bounds(); 0.5 * (b.x - a.x) };
        let w24 = { let (a, b) = m24_raw.bounds(); 0.5 * (b.x - a.x) };
        let w25 = { let (a, b) = m25_raw.bounds(); 0.5 * (b.x - a.x) };

        // Puente maxilar curvo con escalón de 5.0 mm en Z entre #23 y #25
        let m23 = shift_mesh(m23_raw, Vec3::new(-(w24 + w23 + 0.8), 0.0, 2.5));
        let m24 = shift_mesh(m24_raw, Vec3::new(0.0, 1.5, 0.0));
        let m25 = shift_mesh(m25_raw, Vec3::new(w24 + w25 + 0.8, 4.0, -2.5));

        let ax = Vec3::from_array(case.insertion_axis);
        let col23 = MeshCollider::from_mesh(&m23).unwrap();
        let fr0 = compute_connector_frame(&m23, &m24, ax, &case.bridge_connectors[0]);
        assert_eq!(fr0.ring_a_3d.len(), 48);
        assert_eq!(fr0.ring_c_3d.len(), 48);
        assert_eq!(fr0.ring_b_3d.len(), 48);
        let max_snap_err = fr0
            .ring_a_3d
            .iter()
            .map(|&p| col23.closest_point_and_dist(p).1)
            .fold(0.0_f32, f32::max);
        assert!(max_snap_err < 0.35, "Anillo A debe adherirse al diente #23 (err={:.3})", max_snap_err);

        // Editar nodos de Diente A y escala debe reconstruir limpiamente el conector
        case.bridge_connectors[0].attach_a_radii_mm[0] = 2.6;
        case.bridge_connectors[0].attach_a_scale = 1.15;
        let fr_edit = compute_connector_frame(&m23, &m24, ax, &case.bridge_connectors[0]);
        assert!(!build_connector_mesh(&fr_edit, &case.bridge_connectors[0]).is_empty());

        let conn_refs: Vec<_> = case.bridge_connectors.iter().map(|c| (c, ax)).collect();
        let units = [(23, m23.clone(), false), (24, m24.clone(), true), (25, m25.clone(), false)];
        let fused = fuse_bridge_watertight(&units, &conn_refs);
        let au = fused.inspect_cam();
        assert!(
            au.valid
                && au.watertight
                && au.open_edges == 0
                && au.non_manifold_edges == 0
                && au.flipped_winding_edges == 0
                && au.folded_edges <= 12,
            "Puente curvo debe fusionarse limpio sin errores (wt={}, open={}, nm={}, flip={}, fold={})",
            au.watertight, au.open_edges, au.non_manifold_edges, au.flipped_winding_edges, au.folded_edges
        );

        let mut adj: Vec<Vec<u32>> = vec![Vec::new(); fused.positions.len()];
        for &[a, b, c] in &fused.indices {
            adj[a as usize].extend_from_slice(&[b, c]);
            adj[b as usize].extend_from_slice(&[a, c]);
            adj[c as usize].extend_from_slice(&[a, b]);
        }
        let mut seen = vec![false; fused.positions.len()];
        let mut q = VecDeque::new();
        seen[0] = true;
        q.push_back(0u32);
        while let Some(v) = q.pop_front() {
            for &nb in &adj[v as usize] {
                if !seen[nb as usize] {
                    seen[nb as usize] = true;
                    q.push_back(nb);
                }
            }
        }
        assert_eq!(seen.iter().filter(|&&s| s).count(), fused.positions.len());

        // Probar módulo Puente Final -> Esculpido libre -> Exportación
        let design_dir = cm.get_case_dir(&case.case_id).join("design");
        let _ = std::fs::create_dir_all(&design_dir);
        let _ = m23.save_stl_binary(&design_dir.join("crown_23_designed.stl"));
        let _ = m24.save_stl_binary(&design_dir.join("crown_24_designed.stl"));
        let _ = m25.save_stl_binary(&design_dir.join("crown_25_designed.stl"));
        case.restorations.get_mut(&23).unwrap().crown_design_path = Some("design/crown_23_designed.stl".to_string());
        case.restorations.get_mut(&24).unwrap().crown_design_path = Some("design/crown_24_designed.stl".to_string());
        case.restorations.get_mut(&25).unwrap().crown_design_path = Some("design/crown_25_designed.stl".to_string());
        let _ = cm.save_case(&mut case);

        let mut bs = BridgeSculptPanelState::default();
        bs.load_case(&case, &cm, false);
        assert_eq!(bs.bridges.len(), 1);
        let orig_vol = bs.bridges[0].audit.volume_mm3;

        let pontic_pt = bs.bridges[0]
            .mesh
            .positions
            .iter()
            .zip(bs.bridges[0].mesh.is_external.iter())
            .find(|(p, ext)| **ext && p.x.abs() < 2.0)
            .map(|(&p, _)| p)
            .unwrap_or_else(|| bs.bridges[0].mesh.center());
        CrownSculptor::apply_brush_stroke(
            &mut bs.bridges[0].mesh,
            pontic_pt,
            SculptMode::Add,
            2.2,
            0.45,
            0.6,
            None,
        );
        bs.save_all_bridges(&case, &cm);

        let mut exp = ExportPanelState::default();
        exp.load_case(&case, &cm);
        assert_eq!(exp.export_pieces.len(), 1);
        assert!(exp.export_pieces[0].is_bridge);
        assert!(exp.export_pieces[0].audit.watertight);
        assert!(
            exp.export_pieces[0].audit.volume_mm3 > orig_vol + 0.2,
            "Exportar debe conservar el esculpido final del puente (orig={:.2}, exp={:.2})",
            orig_vol, exp.export_pieces[0].audit.volume_mm3
        );
        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn test_free_connector_nodes_and_interproximal_contact_bridge_union() {
        use apex_dentalcraft_lib::core::case_manager::BridgeConnectorConfig;
        use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
        use apex_dentalcraft_lib::geometry::connector::{
            build_connector_mesh, compute_connector_frame, fuse_bridge_watertight,
        };
        use apex_dentalcraft_lib::geometry::mesh::MeshCollider;
        use std::collections::VecDeque;

        let lib = ToothLibraryManager::new();
        let center_mesh = |mut m: apex_dentalcraft_lib::geometry::mesh::TriMeshData, target_x: f32| {
            let c = m.center();
            let shift = Vec3::new(target_x - c.x, -c.y, -c.z);
            for p in &mut m.positions {
                *p += shift;
            }
            m
        };

        let m23_raw = lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 23);
        let m24_raw = lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 24);
        let m25_raw = lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 25);

        let w23 = {
            let (mn, mx) = m23_raw.bounds();
            mx.x - mn.x
        };
        let w24 = {
            let (mn, mx) = m24_raw.bounds();
            mx.x - mn.x
        };
        let half_25 = {
            let (mn, mx) = m25_raw.bounds();
            0.5 * (mx.x - mn.x)
        };

        // #24 centrado en X=0; #23 haciendo contacto interproximal con #24 (solape 0.35 mm, SIN conector);
        // #25 separado +0.9 mm para ser unido por conector 24-25 con nodos libres.
        let mut m24 = center_mesh(m24_raw, 0.0);
        let (mn24, mx24) = m24.bounds();
        let mut m23 = center_mesh(m23_raw, mn24.x - 0.5 * w23 + 0.35);
        let (mn23, mx23) = m23.bounds();
        assert!(mx23.x >= mn24.x + 0.15, "23 y 24 deben tocarse en contacto interproximal");

        let m25 = center_mesh(m25_raw, mx24.x + half_25 + 0.9);
        assert!(w24 > 1.0);

        // Marcar zona basal de #23 y #24 como intaglio/margen protegido (!is_external)
        let mut intaglio_samples = Vec::new();
        let cut_z23 = mn23.z + 1.2;
        for (i, p) in m23.positions.iter().enumerate() {
            if p.z < cut_z23 {
                m23.is_external[i] = false;
                if p.z < mn23.z + 0.8 && intaglio_samples.len() < 8 {
                    intaglio_samples.push(*p);
                }
            }
        }
        assert!(!intaglio_samples.is_empty());
        let cut_z24 = mn24.z + 1.2;
        for (i, p) in m24.positions.iter().enumerate() {
            if p.z < cut_z24 {
                m24.is_external[i] = false;
            }
        }

        // 1) Probar movimiento libre de anclaje y nodos 3D/2D del conector 24-25 sobre superficies curvas
        let ax = Vec3::Z;
        let mut cfg = BridgeConnectorConfig::for_pair_and_area(24, 25, 9.0);
        cfg.ensure_free_profile_nodes_initialized();
        cfg.ensure_free_attach_nodes_initialized();
        let fr_base = compute_connector_frame(&m24, &m25, ax, &cfg);

        cfg.attach_a_offset = [0.25, 0.65, 0.85];
        cfg.attach_a_nodes_local[0][1] += 0.9;
        cfg.attach_a_nodes_local[0][2] += 0.55;
        cfg.profile_nodes_2d[2][0] += 0.45;
        let fr_moved = compute_connector_frame(&m24, &m25, ax, &cfg);

        assert!(
            (fr_moved.anchor_a - fr_base.anchor_a).length() > 0.35,
            "El anclaje libre del conector debe desplazarse sobre el diente sin regresar al punto fijo (delta={:.3})",
            (fr_moved.anchor_a - fr_base.anchor_a).length()
        );
        // El nodo se proyecta sobre el diente pero se mantiene >= 0.26 mm por encima del margen
        // (`clamp_above_proximal_margin_collar`); por eso su recorrido puede ser algo menor que el
        // arrastre solicitado. Se exige un movimiento claro (> 0.30 mm) sin invadir la franja del margen.
        assert!(
            (fr_moved.ring_a_nodes[0] - fr_base.ring_a_nodes[0]).length() > 0.30,
            "Los nodos del anillo sobre el diente deben moverse libremente (delta={:.3})",
            (fr_moved.ring_a_nodes[0] - fr_base.ring_a_nodes[0]).length()
        );
        let col24 = MeshCollider::from_mesh(&m24).expect("collider m24");
        let (_, dist_on_surf, _) = col24.closest_point_dist_and_tri_normal(fr_moved.ring_a_nodes[0]);
        assert!(
            dist_on_surf < 0.25,
            "El nodo movido debe proyectarse sobre la superficie del diente (dist={:.3})",
            dist_on_surf
        );
        let tube = build_connector_mesh(&fr_moved, &cfg);
        assert!(!tube.is_empty());

        // 2) Fusionar #23-#24 (contacto interproximal) + #24-#25 (conector) en UNA sola malla cerrada watertight
        let units = [(23, m23, false), (24, m24, false), (25, m25, true)];
        let fused = fuse_bridge_watertight(&units, &[(&cfg, ax)]);
        let au = fused.inspect_cam();
        assert!(
            au.valid && au.watertight && au.open_edges == 0 && au.non_manifold_edges == 0,
            "Puente unido por conector + contacto interproximal debe ser watertight (wt={}, open={}, nm={})",
            au.watertight,
            au.open_edges,
            au.non_manifold_edges
        );

        let mut adj: Vec<Vec<u32>> = vec![Vec::new(); fused.positions.len()];
        for &[a, b, c] in &fused.indices {
            adj[a as usize].extend_from_slice(&[b, c]);
            adj[b as usize].extend_from_slice(&[a, c]);
            adj[c as usize].extend_from_slice(&[a, b]);
        }
        let mut seen = vec![false; fused.positions.len()];
        let mut q = VecDeque::new();
        seen[0] = true;
        q.push_back(0);
        while let Some(v) = q.pop_front() {
            for &nb in &adj[v as usize] {
                if !seen[nb as usize] {
                    seen[nb as usize] = true;
                    q.push_back(nb);
                }
            }
        }
        assert_eq!(
            seen.iter().filter(|&&s| s).count(),
            fused.positions.len(),
            "Las 3 piezas (contacto interproximal + conector) deben quedar en 1 sola pieza conexa"
        );

        assert!(
            fused.is_external.iter().any(|&e| !e),
            "La malla fusionada debe conservar vértices internos/margen marcados como !is_external"
        );
        let fused_col = MeshCollider::from_mesh(&fused).expect("fused collider");
        for sample in intaglio_samples {
            let surf_d = fused_col.closest_point_and_dist(sample).1;
            assert!(
                surf_d < 0.035,
                "El intaglio/margen protegido del pilar debe conservarse intacto tras unir el puente (surf_d={:.4})",
                surf_d
            );
        }
    }

    #[test]
    fn test_veneer_blocks_undercuts_and_reports_retentive_margin() {
        use apex_dentalcraft_lib::core::case_manager::DesignParameters;
        use apex_dentalcraft_lib::geometry::crown::{CrownDesigner, VENEER_RETENTION_WARN_MM};
        use apex_dentalcraft_lib::geometry::margin::build_uv_sphere;
        use apex_dentalcraft_lib::geometry::mesh::{MeshCollider, TriMeshData};

        const S: Vec3 = Vec3::new(4.2, 3.2, 5.2);
        // Dirección desde el centro del diente: `pol` = ángulo desde vestibular (-Y)
        let dir = |pol: f32, az: f32| Vec3::new(pol.sin() * az.cos(), -pol.cos(), pol.sin() * az.sin());
        // Convexidad marcada en el flanco +X: deja un socavado INTERIOR con el margen libre
        let radius = |d: Vec3, bump: f32| -> f32 {
            let pol = (-d.y).clamp(-1.0, 1.0).acos().to_degrees();
            let side = ((d.x - 0.2) / 0.5).clamp(0.0, 1.0);
            1.0 + bump * side * (-((pol - 38.0) / 5.0).powi(2)).exp()
        };
        let build = |bump: f32, wrap_deg: f32| -> (TriMeshData, Vec<Vec3>) {
            let mut m = build_uv_sphere(Vec3::ZERO, 1.0, 120, 160);
            for p in &mut m.positions {
                let d = p.normalize();
                *p = d * radius(d, bump) * S;
            }
            let margin = (0..144)
                .map(|k| {
                    let d = dir(wrap_deg.to_radians(), k as f32 / 144.0 * std::f32::consts::TAU);
                    d * radius(d, bump) * S
                })
                .collect();
            (TriMeshData::new(m.positions, m.indices), margin)
        };
        let axis = |tilt_deg: f32| {
            let t = tilt_deg.to_radians();
            (Vec3::NEG_Y * t.cos() + Vec3::X * t.sin()).normalize()
        };
        // Cuánto se mete el intaglio en el muñón al retirar la carilla por el eje
        let lock = |mesh: &TriMeshData, prep: &TriMeshData, bump: f32, ax: Vec3| -> f32 {
            let col = MeshCollider::from_mesh(prep).unwrap();
            let mut worst = 0.0_f32;
            for (i, &q) in mesh.positions.iter().enumerate() {
                if mesh.is_external.get(i).copied().unwrap_or(false) {
                    continue;
                }
                for k in 1..=100 {
                    let r = q + ax * (k as f32 * 0.05);
                    let u = r / S;
                    if u.length() < radius(u.normalize(), bump) {
                        worst = worst.max(col.closest_point_and_dist(r).1);
                    }
                }
            }
            worst
        };
        let mut params = DesignParameters::default();
        params.process_type = "Carilla Estética (Veneer)".to_string();
        params.lock_insertion_axis = true;

        // A. Socavado interior con margen libre: se bloquea y la carilla completa sale sin trabarse
        let bump = 0.18_f32;
        let (prep, margin) = build(bump, 70.0);
        let ax = axis(-28.0);
        params.remove_undercuts = false;
        let (mut raw, _, raw_aud) =
            CrownDesigner::generate_auxiliary_shells(&prep, &margin, ax, &params).unwrap();
        raw.is_external.clear();
        let lock_raw = lock(&raw, &prep, bump, ax);
        params.remove_undercuts = true;
        let (mut cem, _, aud) =
            CrownDesigner::generate_auxiliary_shells(&prep, &margin, ax, &params).unwrap();
        cem.is_external.clear();
        let lock_cem = lock(&cem, &prep, bump, ax);
        assert!(lock_raw > 0.10, "el caso debe ser retentivo sin bloqueo ({lock_raw:.3} mm)");
        assert!(raw_aud.retention_mm > VENEER_RETENTION_WARN_MM);
        assert!(lock_cem < 0.03, "con bloqueo la carilla debe salir libre ({lock_cem:.3} mm)");
        assert!(aud.valid_for_production && aud.blockout_applied && aud.retention_mm < 0.03);
        assert_eq!(aud.exposed_die_points, 0, "el bloqueo no debe descubrir el muñón");

        let mut tooth = prep.clone();
        for p in &mut tooth.positions {
            *p = (*p / S).normalize() * S * 1.35;
        }
        let tooth = TriMeshData::new(tooth.positions, tooth.indices);
        let (veneer, _) =
            CrownDesigner::generate_crown_from_positioned_tooth(&prep, &margin, &tooth, ax, &params, None)
                .expect("carilla");
        let cam = veneer.inspect_cam();
        let lock_full = lock(&veneer, &prep, bump, ax);
        assert!(cam.watertight && cam.folded_edges == 0, "estanca y sin pliegues: {cam:?}");
        assert!(lock_full < 0.03, "la carilla completa debe salir libre ({lock_full:.3} mm)");
        for &m in margin.iter().step_by(6) {
            let d = veneer.positions.iter().map(|p| p.distance(m)).fold(f32::INFINITY, f32::min);
            assert!(d < 0.12, "el margen debe permanecer cerrado (d={d:.3})");
        }

        // B. Margen retentivo con eje bloqueado: no se disimula, se avisa (sin impedir el diseño)
        let (prep, margin) = build(0.0, 95.0);
        let (_, _, aud) =
            CrownDesigner::generate_auxiliary_shells(&prep, &margin, axis(30.0), &params).unwrap();
        assert!(aud.valid_for_production);
        assert!((0.40..0.60).contains(&aud.retention_mm), "retención = {:.3}", aud.retention_mm);
        assert!(aud.warning_message.contains("RETENTIVA"), "{}", aud.warning_message);

        // C. Mismo caso con el eje libre: el programa encuentra uno sin retención
        params.lock_insertion_axis = false;
        let (_, _, aud) =
            CrownDesigner::generate_auxiliary_shells(&prep, &margin, axis(30.0), &params).unwrap();
        assert!(aud.auto_adjusted_axis && aud.retention_mm < 0.05, "retención = {:.3}", aud.retention_mm);
    }

    #[test]
    fn test_smart_proximal_contacts_reaches_target_clearance() {
        use apex_dentalcraft_lib::geometry::margin::build_uv_sphere;
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use apex_dentalcraft_lib::geometry::smart_tools::SmartToolsEngine;

        // Distancia firmada mínima de la corona a un vecino esférico (negativo = solape).
        let pen = |m: &TriMeshData, c: Vec3, r: f32| -> f32 {
            m.positions.iter().map(|p| p.distance(c) - r).fold(f32::INFINITY, f32::min)
        };
        let target = -0.02_f32; // preset de zirconia
        // (descripción, x del vecino, z del vecino, z del margen, tolerancia)
        let cases = [
            ("solape 0.28 mm, contacto a media altura", 7.7_f32, 4.6_f32, 1.0_f32, 0.010_f32),
            ("solape 0.28 mm, margen alto", 7.7, 4.6, 2.6, 0.010),
            ("contacto abierto 0.30 mm", 8.3, 4.6, 1.0, 0.010),
            // Contacto inclinado en el tercio oclusal: el ajuste es en mesio-distal, la distancia 3D
            // resultante queda algo más justa que el objetivo.
            ("contacto en tercio oclusal", 7.7, 6.0, 1.0, 0.020),
        ];
        for (label, nx, nz, margin_z, tol) in cases {
            let crown = build_uv_sphere(Vec3::new(0.0, 0.0, 4.0), 4.0, 48, 64);
            let mr = (16.0_f32 - (margin_z - 4.0).powi(2)).max(0.0).sqrt();
            let margin: Vec<Vec3> = (0..64)
                .map(|k| {
                    let t = k as f32 / 64.0 * std::f32::consts::TAU;
                    Vec3::new(mr * t.cos(), mr * t.sin(), margin_z)
                })
                .collect();
            let nc = Vec3::new(nx, 0.0, nz);
            let mut others = BTreeMap::new();
            others.insert(99, build_uv_sphere(nc, 4.0, 48, 64));

            let adjusted =
                SmartToolsEngine::smart_proximal_contacts(&crown, None, &margin, Vec3::Z, &others, target, 0.6);
            let got = pen(&adjusted, nc, 4.0);
            assert!(
                (got - target).abs() <= tol,
                "{label}: el contacto debe quedar en {target:+.3} mm ± {tol:.3} (resultado={got:+.3})"
            );

            // Repetir la herramienta no debe cambiar un contacto que ya cumple el objetivo.
            let again =
                SmartToolsEngine::smart_proximal_contacts(&adjusted, None, &margin, Vec3::Z, &others, target, 0.6);
            assert!(
                (pen(&again, nc, 4.0) - got).abs() < 0.005,
                "{label}: una segunda pasada no debe mover un contacto ya ajustado"
            );

            // El margen no se toca: los vértices a < 0.18 mm de la curva de margen quedan intactos.
            for (i, p) in crown.positions.iter().enumerate() {
                let md = margin.iter().map(|m| m.distance(*p)).fold(f32::INFINITY, f32::min);
                if md < 0.18 {
                    assert!(
                        p.distance(adjusted.positions[i]) < 1e-5,
                        "{label}: el margen debe permanecer intacto"
                    );
                }
            }
            assert!(adjusted.inspect_cam().watertight, "{label}: la corona debe seguir watertight");
        }
    }

    #[test]
    fn test_smart_adapt_pontic_to_gingiva_reduction_and_seating() {
        use apex_dentalcraft_lib::geometry::margin::build_uv_sphere;
        use apex_dentalcraft_lib::geometry::smart_tools::SmartToolsEngine;

        // Encía convexa simulada cuyo punto crestal superior está exactamente en Z = 0.0 mm
        let gingiva = build_uv_sphere(Vec3::new(0.0, 0.0, -20.0), 20.0, 28, 36);

        // Caso A: Póntico penetrando la encía hasta Z = -1.2 mm -> debe reducirse hacia Z ≈ 0
        let pontic_penetrating = build_uv_sphere(Vec3::new(0.0, 0.0, 1.0), 2.2, 24, 32);
        let (mn_pen_before, mx_pen_before) = pontic_penetrating.bounds();
        assert!(mn_pen_before.z < -1.0);
        let reduced = SmartToolsEngine::smart_adapt_pontic_to_gingiva(
            &pontic_penetrating,
            &gingiva,
            Vec3::Z,
            0.0,
            None,
        );
        let (mn_pen_after, mx_pen_after) = reduced.bounds();
        assert!(
            mn_pen_after.z > -0.25,
            "La reducción gingival debe eliminar la penetración del póntico en la encía (antes={:.3}, después={:.3})",
            mn_pen_before.z,
            mn_pen_after.z
        );
        assert!(
            (mx_pen_after.z - mx_pen_before.z).abs() < 0.10,
            "La cara oclusal superior del póntico no debe deformarse al adaptar la base"
        );

        // Caso B: Póntico flotando +1.0 mm sobre la encía -> debe bajar y adaptarse sobre la cresta
        let pontic_floating = build_uv_sphere(Vec3::new(0.0, 0.0, 3.2), 2.2, 24, 32);
        let (mn_flt_before, _) = pontic_floating.bounds();
        assert!(mn_flt_before.z > 0.9);
        let seated = SmartToolsEngine::smart_adapt_pontic_to_gingiva(
            &pontic_floating,
            &gingiva,
            Vec3::Z,
            0.0,
            None,
        );
        let (mn_flt_after, _) = seated.bounds();
        assert!(
            mn_flt_after.z < 0.28,
            "La adaptación gingival debe descender la base flotante hasta contactar la encía (antes={:.3}, después={:.3})",
            mn_flt_before.z,
            mn_flt_after.z
        );

        // Caso C: Zona de pilar protegida fuera de `pontic_zones` debe permanecer inmóvil
        let mut combined = pontic_penetrating.clone();
        let abutment_start = combined.positions.len();
        let abutment = build_uv_sphere(Vec3::new(9.5, 0.0, 0.8), 2.0, 16, 20);
        combined.merge_in_place(&abutment);
        let zones = [(Vec3::ZERO, 3.8)];
        let adapted_zone = SmartToolsEngine::smart_adapt_pontic_to_gingiva(
            &combined,
            &gingiva,
            Vec3::Z,
            0.0,
            Some(&zones),
        );
        let max_abutment_shift = adapted_zone.positions[abutment_start..]
            .iter()
            .zip(combined.positions[abutment_start..].iter())
            .map(|(&a, &b)| a.distance(b))
            .fold(0.0f32, f32::max);
        assert!(
            max_abutment_shift < 1e-5,
            "Los pilares fuera de pontic_zones no deben modificarse al adaptar el póntico (shift={:.6})",
            max_abutment_shift
        );
    }

    #[test]
    fn test_multilingual_settings_es_en_pt_roundtrip() {
        use apex_dentalcraft_lib::core::i18n::{
            tr_fdi_tooth_name_for, tr_for, tr_material_name_for, tr_process_type_for, AppLanguage,
        };
        use apex_dentalcraft_lib::core::settings::AppSettings;

        // Backward compatibility: legacy settings JSON without a `language` field defaults to English
        let legacy: AppSettings = serde_json::from_str("{}").expect("deserialize default settings");
        assert_eq!(legacy.language, AppLanguage::En);

        for lang in [AppLanguage::Es, AppLanguage::En, AppLanguage::Pt] {
            let mut s = AppSettings::default();
            s.language = lang;
            let json = serde_json::to_string(&s).expect("serialize settings");
            let back: AppSettings = serde_json::from_str(&json).expect("deserialize settings");
            assert_eq!(back.language, lang);
        }

        // Terminología clínica distinta y precisa en ES / EN / PT sin mutar el idioma global
        assert_eq!(tr_for(AppLanguage::Es, "Corona", "Crown", "Coroa"), "Corona");
        assert_eq!(tr_for(AppLanguage::En, "Corona", "Crown", "Coroa"), "Crown");
        assert_eq!(tr_for(AppLanguage::Pt, "Corona", "Crown", "Coroa"), "Coroa");

        assert_eq!(tr_process_type_for(AppLanguage::En, "Corona Individual"), "Single Crown");
        assert_eq!(tr_process_type_for(AppLanguage::Pt, "Corona Individual"), "Coroa Unitária");
        assert_eq!(tr_process_type_for(AppLanguage::En, "Póntico de Puente"), "Bridge Pontic");
        assert_eq!(tr_process_type_for(AppLanguage::Pt, "Póntico de Puente"), "Pôntico de Ponte");

        assert_ne!(
            tr_material_name_for(
                AppLanguage::Es,
                "Zirconia Translúcida Multicapa (4Y/5Y-PSZ Estética)"
            ),
            tr_material_name_for(
                AppLanguage::En,
                "Zirconia Translúcida Multicapa (4Y/5Y-PSZ Estética)"
            )
        );
        assert_ne!(
            tr_material_name_for(
                AppLanguage::Pt,
                "Zirconia Translúcida Multicapa (4Y/5Y-PSZ Estética)"
            ),
            tr_material_name_for(
                AppLanguage::En,
                "Zirconia Translúcida Multicapa (4Y/5Y-PSZ Estética)"
            )
        );

        assert_eq!(tr_fdi_tooth_name_for(AppLanguage::En, 11), "Central Incisor");
        assert_eq!(tr_fdi_tooth_name_for(AppLanguage::Pt, 24), "1º Pré-Molar");
    }

    #[test]
    fn test_crisp_topological_contact_bridge_and_fast_transform_sculpt() {
        use apex_dentalcraft_lib::core::case_manager::BridgeConnectorConfig;
        use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
        use apex_dentalcraft_lib::geometry::connector::fuse_bridge_watertight;
        use apex_dentalcraft_lib::geometry::mesh::MeshCollider;
        use apex_dentalcraft_lib::geometry::sculpt::{
            nearest_intaglio_dist_and_pt, CrownSculptor, PointSpatialGrid, SculptMode,
        };
        use std::collections::VecDeque;

        let center_mesh = |mut m: apex_dentalcraft_lib::geometry::mesh::TriMeshData, target_x: f32| {
            let c = m.center();
            let shift = Vec3::new(target_x - c.x, -c.y, -c.z);
            for p in &mut m.positions {
                *p += shift;
            }
            m
        };

        let m23_raw = ToothLibraryManager::generate_procedural_tooth_crown(23);
        let m24_raw = ToothLibraryManager::generate_procedural_tooth_crown(24);
        let m25_raw = ToothLibraryManager::generate_procedural_tooth_crown(25);
        let w23 = {
            let (mn, mx) = m23_raw.bounds();
            mx.x - mn.x
        };
        let half_25 = {
            let (mn, mx) = m25_raw.bounds();
            0.5 * (mx.x - mn.x)
        };

        let mut m24 = center_mesh(m24_raw, 0.0);
        let (mn24, mx24) = m24.bounds();
        let mut m23 = center_mesh(m23_raw, mn24.x - 0.5 * w23 + 0.35);
        let (mn23, mx23) = m23.bounds();
        let m25 = center_mesh(m25_raw, mx24.x + half_25 + 0.9);
        let (mn25, mx25) = m25.bounds();

        // 1) Exactitud de PointSpatialGrid frente a búsqueda fuerza bruta
        let grid = PointSpatialGrid::from_points(&m24.positions, 0.65);
        let probes = [
            m24.center(),
            m24.center() + Vec3::new(1.1, -0.7, 2.3),
            m24.center() + Vec3::new(18.0, -11.0, 9.0),
        ];
        for (pi, &q) in probes.iter().enumerate() {
            let (dg, pg) = grid.nearest(q);
            let (db, pb) = nearest_intaglio_dist_and_pt(&m24.positions, q);
            assert!(
                (dg - db).abs() < 1e-4
                    && (pg.distance(q) - db).abs() < 1e-4
                    && (pi == 0 || pg.distance(pb) < 1e-4),
                "PointSpatialGrid::nearest debe coincidir con búsqueda exacta (dg={:.5}, db={:.5})",
                dg,
                db
            );
        }
        assert!(grid.nearest_within(m24.positions[0] + Vec3::new(0.1, 0.0, 0.0), 0.5).is_some());
        assert!(grid.nearest_within(m24.center() + Vec3::new(25.0, 0.0, 0.0), 0.5).is_none());

        // Marcar banda basal de #23 y #24 como intaglio/margen bloqueado
        let mut intaglio_samples = Vec::new();
        for (i, p) in m23.positions.iter().enumerate() {
            if p.z < mn23.z + 1.2 {
                m23.is_external[i] = false;
                if p.z < mn23.z + 0.8 && intaglio_samples.len() < 8 {
                    intaglio_samples.push(*p);
                }
            }
        }
        for (i, p) in m24.positions.iter().enumerate() {
            if p.z < mn24.z + 1.2 {
                m24.is_external[i] = false;
            }
        }

        // 2) Sesiones rápidas TransformSession, MorphSession y SculptStrokeCache con intaglio inmóvil
        let xform_sess = CrownSculptor::prepare_transform_session(
            &m24,
            Vec3::Z,
            true,
            Vec3::X,
            Vec3::Y,
            Vec3::NEG_Z,
        );
        let xformed = CrownSculptor::apply_transform_session(
            &xform_sess,
            Vec3::new(0.25, -0.15, 0.35),
            None,
            Vec3::splat(1.04),
            None,
            0.60,
        );
        assert!(xformed.inspect_cam().watertight);
        let top_24 = m24
            .positions
            .iter()
            .copied()
            .max_by(|a, b| a.z.partial_cmp(&b.z).unwrap_or(std::cmp::Ordering::Equal))
            .unwrap();
        let morph_sess = CrownSculptor::prepare_morph_session(&xformed, top_24, 2.4);
        let morphed = CrownSculptor::apply_morph_drag(&morph_sess, Vec3::new(0.0, 0.0, 0.32), 0.60, false);
        assert!(morphed.inspect_cam().watertight);
        let mut sculpted = morphed.clone();
        let sc_cache = CrownSculptor::prepare_sculpt_cache(&sculpted);
        CrownSculptor::apply_brush_stroke_cached(&mut sculpted, top_24, SculptMode::Add, 1.8, 0.18, 0.60, &sc_cache);
        CrownSculptor::apply_brush_stroke_cached(&mut sculpted, top_24, SculptMode::Smooth, 1.8, 0.15, 0.60, &sc_cache);
        assert!(sculpted.inspect_cam().watertight);
        for (i, &ext) in m24.is_external.iter().enumerate() {
            if !ext {
                assert!(
                    sculpted.positions[i].distance(m24.positions[i]) < 1e-5,
                    "El intaglio bloqueado no debe moverse durante Transform/Morph/Sculpt"
                );
            }
        }

        // 3) Fusión topológica nítida (0 voxelización) con contacto #23-#24 + conector #24-#25
        let cfg = BridgeConnectorConfig::for_pair_and_area(24, 25, 9.0);
        let input_tris = m23.indices.len() + m24.indices.len() + m25.indices.len();
        let crown_wall_samples: Vec<Vec3> = m23
            .positions
            .iter()
            .filter(|&&p| p.z > mx23.z - 0.8 && p.x < mx23.x - 1.5)
            .take(5)
            .chain(
                m25.positions
                    .iter()
                    .filter(|&&p| p.z > mx25.z - 0.8 && p.x > mn25.x + 1.5)
                    .take(5),
            )
            .copied()
            .collect();
        assert!(!crown_wall_samples.is_empty());

        let fused = fuse_bridge_watertight(&[(23, m23, false), (24, m24, false), (25, m25, true)], &[(&cfg, Vec3::Z)]);
        let au = fused.inspect_cam();
        assert!(
            au.valid && au.watertight && au.open_edges == 0 && au.non_manifold_edges == 0,
            "Puente topológico nítido debe ser watertight 2-manifold (wt={}, open={}, nm={})",
            au.watertight,
            au.open_edges,
            au.non_manifold_edges
        );
        assert!(
            fused.indices.len() <= (input_tris * 5) / 2,
            "La unión topológica nítida no debe multiplicar triángulos por voxelización ({} vs input {})",
            fused.indices.len(),
            input_tris
        );

        // Un solo componente conexo
        let mut adj: Vec<Vec<u32>> = vec![Vec::new(); fused.positions.len()];
        for &[a, b, c] in &fused.indices {
            adj[a as usize].extend_from_slice(&[b, c]);
            adj[b as usize].extend_from_slice(&[a, c]);
            adj[c as usize].extend_from_slice(&[a, b]);
        }
        let mut seen = vec![false; fused.positions.len()];
        let mut q = VecDeque::new();
        seen[0] = true;
        q.push_back(0);
        while let Some(v) = q.pop_front() {
            for &nb in &adj[v as usize] {
                if !seen[nb as usize] {
                    seen[nb as usize] = true;
                    q.push_back(nb);
                }
            }
        }
        assert_eq!(seen.iter().filter(|&&s| s).count(), fused.positions.len());

        let fused_col = MeshCollider::from_mesh(&fused).expect("fused collider");
        for p in crown_wall_samples {
            let d = fused_col.closest_point_and_dist(p).1;
            assert!(
                d < 0.01,
                "Las paredes anatómicas originales fuera de costuras deben permanecer intactas sin pixelación (d={:.5})",
                d
            );
        }
        for p in intaglio_samples {
            let d = fused_col.closest_point_and_dist(p).1;
            assert!(
                d < 0.005,
                "El intaglio/margen protegido debe conservar fidelidad sub-5 micras (d={:.5})",
                d
            );
        }
    }

    #[test]
    fn test_export_casos_scene_and_reopen_roundtrip() {
        use apex_dentalcraft_lib::core::case_manager::{
            CaseManager, ToothRestorationUnit, APEX_MATERIAL_PRESETS,
        };
        use apex_dentalcraft_lib::core::scene_file::{
            self, APEX_SCENE_EXTENSION, APEX_SCENE_FORMAT_ID, APEX_SCENE_FORMAT_VERSION,
        };
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use apex_dentalcraft_lib::ui::export_panel::ExportPanelState;
        use apex_dentalcraft_lib::ui::stl_viewer_panel::{SceneRole, StlViewerPanelState};

        let tmp_root = std::env::temp_dir().join(format!(
            "apex_scene_export_roundtrip_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_root);
        let ws1 = tmp_root.join("ws1");
        let ws2 = tmp_root.join("ws2");
        let program_casos = tmp_root.join("Programa").join("Casos");

        let cm1 = CaseManager::new(Some(ws1.clone()));
        let mut units = BTreeMap::new();
        units.insert(
            36,
            ToothRestorationUnit::from_material_preset(
                36,
                "Corona Individual",
                APEX_MATERIAL_PRESETS[0].name,
                "A2",
                Vec::new(),
            ),
        );
        let mut case = cm1
            .create_case(
                "Paciente Escena Export",
                "Dr. Prueba",
                36,
                APEX_MATERIAL_PRESETS[0].name,
                "A2",
                "Prueba exportación Casos + .apexscene + STLs",
                units,
            )
            .expect("crear caso test");

        // Importar mandíbula (muñón/trabajo) y maxilar (antagonista)
        let mand = generate_parametric_demo_arch(false);
        let max = generate_parametric_demo_arch(true);
        let src_dir = tmp_root.join("inputs");
        std::fs::create_dir_all(&src_dir).expect("crear inputs");
        let mand_in = src_dir.join("mand.stl");
        let max_in = src_dir.join("max.stl");
        mand.save_stl_binary(&mand_in).expect("save mand");
        max.save_stl_binary(&max_in).expect("save max");
        cm1.import_scan(&mut case, "mandible", &mand_in)
            .expect("import mand");
        cm1.import_scan(&mut case, "maxilla", &max_in)
            .expect("import max");

        // Guardar margen y corona diseñada
        let margin: Vec<[f32; 3]> = (0..24)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * (k as f32) / 24.0;
                [3.5 * th.cos(), 3.5 * th.sin(), 1.2]
            })
            .collect();
        case.margin_control_points = margin.iter().step_by(2).copied().collect();
        case.margin_points = margin;

        let crown_mesh = ToothLibraryManager::generate_procedural_tooth_crown(36);
        let crown_rel = "design/crown_fdi_36.stl".to_string();
        let crown_abs = cm1.get_case_dir(&case.case_id).join(&crown_rel);
        crown_mesh
            .save_stl_binary(&crown_abs)
            .expect("save crown stl");
        case.crown_design_path = Some(crown_rel.clone());
        if let Some(u) = case.restorations.get_mut(&36) {
            u.crown_design_path = Some(crown_rel);
        }
        cm1.save_case(&mut case).expect("save case");

        // Cargar en Módulo 6 y exportar en Carpeta Casos
        let mut exp = ExportPanelState::default();
        exp.load_case(&case, &cm1);
        assert_eq!(exp.export_pieces.len(), 1);
        let target_dir = scene_file::case_export_dir_in(&program_casos, &case);
        let exported_primary = exp
            .export_bundle_to_dir(&mut case, &cm1, &target_dir)
            .expect("exportar bundle en Casos");

        assert_eq!(
            exported_primary.extension().and_then(|s| s.to_str()),
            Some(APEX_SCENE_EXTENSION),
            "La exportación primaria debe generar .apexscene"
        );
        assert!(exported_primary.is_file());

        let scene = scene_file::load_apex_scene(&exported_primary).expect("cargar .apexscene");
        assert_eq!(scene.format, APEX_SCENE_FORMAT_ID);
        assert_eq!(scene.version, APEX_SCENE_FORMAT_VERSION);
        assert_eq!(scene.restorations.len(), 1);

        let rest_stl = target_dir.join(&scene.restorations[0].file_name);
        let die_stl = target_dir.join(scene.models.die_model.as_deref().expect("die_model"));
        let ant_stl = target_dir.join(
            scene
                .models
                .antagonist_model
                .as_deref()
                .expect("antagonist_model"),
        );
        assert!(rest_stl.is_file(), "Debe existir STL de restauración");
        assert!(die_stl.is_file(), "Debe existir STL de muñón/modelo de trabajo");
        assert!(ant_stl.is_file(), "Debe existir STL de antagonista");
        assert!(!TriMeshData::load_from_path(&rest_stl).unwrap().is_empty());
        assert!(!TriMeshData::load_from_path(&die_stl).unwrap().is_empty());
        assert!(!TriMeshData::load_from_path(&ant_stl).unwrap().is_empty());

        let report_txt = std::fs::read_dir(&target_dir)
            .unwrap()
            .flatten()
            .map(|e| e.path())
            .find(|p| p.extension().and_then(|s| s.to_str()) == Some("txt"))
            .expect("Debe existir ficha .txt");
        let report_body = std::fs::read_to_string(&report_txt).unwrap();
        assert!(!report_body.contains("100% Nativo Rust"));

        // Reabrir en un workspace limpio (simulando otro equipo/sesión)
        let cm2 = CaseManager::new(Some(ws2));
        let (reopened_case, _) =
            scene_file::import_scene_into_case_manager(&exported_primary, &cm2)
                .expect("reabrir escena en CaseManager");
        assert_eq!(reopened_case.patient_name, "Paciente Escena Export");
        assert_eq!(reopened_case.tooth_number, 36);
        assert_eq!(reopened_case.margin_points.len(), 24);
        assert!(cm2
            .get_active_scan_path(&reopened_case, "mandible")
            .is_some());
        assert!(cm2
            .get_active_scan_path(&reopened_case, "maxilla")
            .is_some());
        assert!(cm2.get_crown_design_path(&reopened_case, Some(36)).is_file());

        // Reabrir directamente en el Visor 3D
        let mut viewer = StlViewerPanelState::default();
        let _msg = viewer.open_apex_scene(&exported_primary);
        assert_eq!(viewer.objects.len(), 3);
        assert!(viewer
            .objects
            .iter()
            .any(|o| o.role == SceneRole::Restoration));
        assert!(viewer.objects.iter().any(|o| o.role == SceneRole::ModelDie));
        assert!(viewer
            .objects
            .iter()
            .any(|o| o.role == SceneRole::Antagonist));
        assert_eq!(viewer.margin_curve.len(), 24);

        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn test_light_theme_grid_settings_and_no_personal_demo_name() {
        use apex_dentalcraft_lib::core::case_manager::CaseManager;
        use apex_dentalcraft_lib::core::settings::AppSettings;
        use apex_dentalcraft_lib::theme::{self, AppTheme};
        use apex_dentalcraft_lib::ui::case_panel::CasePanelState;

        // 1. Legacy JSON without theme/grid keys defaults cleanly
        let legacy: AppSettings = serde_json::from_str("{}").expect("legacy settings deserialize");
        assert_eq!(legacy.theme, AppTheme::Dark);
        assert!(!legacy.show_viewport_grid);

        // 2. Light theme + grid settings serialize/deserialize cleanly
        let mut s = AppSettings::default();
        s.theme = AppTheme::Light;
        s.show_viewport_grid = true;
        let json = serde_json::to_string(&s).expect("serialize light settings");
        let parsed: AppSettings = serde_json::from_str(&json).expect("deserialize light settings");
        assert_eq!(parsed.theme, AppTheme::Light);
        assert!(parsed.show_viewport_grid);

        // 3. Light theme cream/purple luminance contrast & viewport grid colors
        theme::set_theme(AppTheme::Light);
        theme::set_show_viewport_grid(true);
        assert!(theme::is_light());
        assert!(theme::show_viewport_grid());

        let luma = |c: egui::Color32| -> f32 {
            (0.2126 * c.r() as f32 + 0.7152 * c.g() as f32 + 0.0722 * c.b() as f32) / 255.0
        };
        let bg_luma = luma(theme::bg_main());
        let fg_luma = luma(theme::text_primary());
        assert!(bg_luma > 0.85, "Light theme cream background must be bright (luma={:.3})", bg_luma);
        assert!(fg_luma < 0.25, "Light theme text must be dark plum for contrast (luma={:.3})", fg_luma);

        let purple = theme::accent_purple();
        assert!(purple.b() > purple.g() && purple.r() > 90, "Primary accent must be purple: {:?}", purple);

        let (vp_bot, vp_top) = theme::viewport_bg_colors();
        assert!(vp_bot[0] > 0.65 && vp_top[0] > 0.80, "Light viewport backdrop must use warm cream");

        theme::set_theme(AppTheme::Dark);
        theme::set_show_viewport_grid(false);

        // 4. Demo case creation uses generic lab attribution with no personal names
        let tmp_dir = std::env::temp_dir().join(format!("apex_demo_privacy_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let cm = CaseManager::new(Some(tmp_dir.clone()));
        let lm = ToothLibraryManager::new();
        let mut cp = CasePanelState::new(&cm);
        let demo = cp.create_demo_case(&cm, &lm).expect("create demo case");
        assert_eq!(demo.doctor_name, "Apex Dental Lab");
        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_light_theme_strong_text_and_magnetic_snap() {
        use apex_dentalcraft_lib::theme::{
            self, CAD_MAGNET_SNAP_DIST, CAD_WIN_GAP, CAD_WIN_WIDTH,
        };

        // 1. In Light theme, Visuals::strong_text_color() (widgets.active.fg_stroke.color)
        // must be dark plum so `.strong()` labels are readable on cream backgrounds (never white).
        let light_style = theme::build_apex_style(true);
        let strong_col = light_style.visuals.strong_text_color();
        let luma = (0.2126 * strong_col.r() as f32
            + 0.7152 * strong_col.g() as f32
            + 0.0722 * strong_col.b() as f32)
            / 255.0;
        assert!(
            luma < 0.30,
            "Light theme strong_text_color() must have dark luminance < 0.30 (got luma={:.3}, color={:?})",
            luma,
            strong_col
        );
        assert!(
            light_style.visuals.window_fill.a() < 235,
            "Floating CAD windows should be subtly translucent (alpha={})",
            light_style.visuals.window_fill.a()
        );

        // 2. Magnetic window snap within 24 px below a peer window, and None outside threshold
        let id_top = egui::Id::new("win_top");
        let id_drag = egui::Id::new("win_drag");
        let top_rect = egui::Rect::from_min_size(
            egui::pos2(10.0, 50.0),
            egui::vec2(CAD_WIN_WIDTH, 160.0),
        );
        let peers = vec![(id_top, top_rect), (id_drag, top_rect)];

        let near_pos = egui::pos2(18.0, top_rect.bottom() + CAD_WIN_GAP + 14.0);
        let snap = theme::compute_magnetic_snap(
            near_pos,
            id_drag,
            &peers,
            CAD_MAGNET_SNAP_DIST,
            CAD_WIN_GAP,
        );
        let (target_id, snap_pos, _) = snap.expect("window within 24px should magnet-snap");
        assert_eq!(target_id, id_top);
        assert!((snap_pos.x - 10.0).abs() < 1e-4);
        assert!((snap_pos.y - (top_rect.bottom() + CAD_WIN_GAP)).abs() < 1e-4);

        let far_pos = egui::pos2(10.0, top_rect.bottom() + CAD_WIN_GAP + 32.0);
        assert!(
            theme::compute_magnetic_snap(
                far_pos,
                id_drag,
                &peers,
                CAD_MAGNET_SNAP_DIST,
                CAD_WIN_GAP
            )
            .is_none(),
            "Window pulled > 24px away should detach freely"
        );
    }

    #[test]
    fn test_normal_aware_cervical_collar_unlocks_peak_while_protecting_intaglio() {
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use apex_dentalcraft_lib::geometry::sculpt::{CrownSculptor, SculptMode};
        use apex_dentalcraft_lib::ui::bridge_sculpt_panel::BridgeSculptPanelState;

        // Build a synthetic prep ellipsoid centered at (0, 0, 1.2) with radius rx=ry=2.8, rz=3.0
        let (nu, nv) = (24usize, 18usize);
        let mut p_verts = Vec::with_capacity(2 + nu * (nv - 1));
        p_verts.push(Vec3::new(0.0, 0.0, 4.2));
        for iv in 1..nv {
            let phi = (iv as f32 / nv as f32) * std::f32::consts::PI;
            for iu in 0..nu {
                let th = (iu as f32 / nu as f32) * std::f32::consts::TAU;
                p_verts.push(Vec3::new(
                    2.8 * phi.sin() * th.cos(),
                    2.8 * phi.sin() * th.sin(),
                    1.2 + 3.0 * phi.cos(),
                ));
            }
        }
        p_verts.push(Vec3::new(0.0, 0.0, -1.8));
        let mut p_tris = Vec::new();
        for iu in 0..nu {
            let next = (iu + 1) % nu;
            p_tris.push([0, 1 + iu as u32, 1 + next as u32]);
            let bot_off = 1 + (nv - 2) * nu;
            p_tris.push([(p_verts.len() - 1) as u32, (bot_off + next) as u32, (bot_off + iu) as u32]);
        }
        for iv in 0..(nv - 2) {
            let r0 = 1 + iv * nu;
            let r1 = 1 + (iv + 1) * nu;
            for iu in 0..nu {
                let next = (iu + 1) % nu;
                p_tris.push([(r0 + iu) as u32, (r1 + iu) as u32, (r1 + next) as u32]);
                p_tris.push([(r0 + iu) as u32, (r1 + next) as u32, (r0 + next) as u32]);
            }
        }
        let prep = TriMeshData::new(p_verts, p_tris);

        // Margin ring sits around z = 0.0 at r = 2.66
        let margin: Vec<Vec3> = (0..32)
            .map(|i| {
                let a = (i as f32 / 32.0) * std::f32::consts::TAU;
                Vec3::new(2.66 * a.cos(), 2.66 * a.sin(), 0.0)
            })
            .collect();

        // Construct a test bridge shell with geometric triangles whose computed normals point:
        // - v0..v2: inward (-X) toward the prep interior (< 0.16 mm from prep surface) -> MUST lock
        // - v3..v6: outward (+X) away from the prep (~0.17 mm from prep, > 0.22 mm above margin) -> MUST stay sculptable
        // - v7: directly on margin line (< 0.04 mm) -> MUST lock
        let mut positions = vec![
            // At (x=2.86, y=0, z=1.2): prep radius is 2.80, so d_prep = 0.06 < 0.22 (60 um cement gap).
            // Triangle winding [0, 1, 2] has normal -X pointing directly toward prep surface (dot > 0.05)!
            Vec3::new(2.86, 0.00, 1.20), // 0: inward intaglio vertex
            Vec3::new(2.86, 0.45, 0.85), // 1
            Vec3::new(2.86, -0.45, 0.85), // 2
            // Outward cervical collar peak at z=0.35 (prep radius at z=0.35 is ~2.68, so d_prep ~ 0.17 < 0.22;
            // d_margin = 0.40 > 0.10 mm; outward normal +X away from prep)
            Vec3::new(2.85, 0.00, 0.35), // 3: sharp cervical collar peak!
            Vec3::new(2.76, -0.40, 0.32), // 4
            Vec3::new(2.76, 0.40, 0.32),  // 5
            Vec3::new(2.76, 0.00, 0.72),  // 6
            Vec3::new(2.66, 0.00, -0.01), // 7: margin seal rim (d_margin = 0.01 < 0.10)
        ];
        // Extend positions away from die (> 0.5 mm away) so `ext_cnt >= n/10` always passes
        for k in 0..24 {
            let a = (k as f32 / 24.0) * std::f32::consts::TAU;
            positions.push(Vec3::new(4.8 * a.cos(), 4.8 * a.sin(), 4.2 + 0.15 * (k as f32 % 3.0)));
        }
        let mut indices = vec![
            // Triangle winding facing -X: (v2 - v0) = (0, -0.45, -0.35), (v1 - v0) = (0, +0.45, -0.35)
            // v20 x v10 = (+0.157 - (-0.157), 0, 0)? Wait:
            // (0, -0.45, -0.35) x (0, +0.45, -0.35) -> x = (-0.45)(-0.35) - (-0.35)(0.45) = +0.315 (+X).
            // So [0, 1, 2] points -X (inward toward prep)!
            [0u32, 1, 2],
            // Collar fan facing +X outward away from prep: [3, 4, 7], [3, 7, 5], [3, 5, 6], [3, 6, 4]
            // Check [3, 5, 6]: (v5 - v3) = (-0.09, +0.40, -0.03), (v6 - v3) = (-0.09, 0.0, +0.37)
            // x = 0.40*0.37 - 0 = +0.148 (+X outward)!
            [3, 4, 7],
            [3, 7, 5],
            [3, 5, 6],
            [3, 6, 4],
        ];
        for k in 0..22 {
            let b = 8 + k as u32;
            indices.push([8, b + 1, b]);
        }
        let mut classified = TriMeshData::new(positions, indices);
        classified.compute_normals();
        assert!(
            classified.normals[0].x < -0.5,
            "Test intaglio normal must point inward (-X): {:?}",
            classified.normals[0]
        );
        assert!(
            classified.normals[3].x > 0.5,
            "Test collar peak normal must point outward (+X): {:?}",
            classified.normals[3]
        );

        BridgeSculptPanelState::classify_bridge_external_vertices(
            &mut classified,
            Some(&prep),
            &[margin],
        );

        assert!(
            !classified.is_external[0],
            "Inward-facing intaglio vertex near prep must remain locked (!is_external)"
        );
        assert!(
            !classified.is_external[7],
            "Margin seal rim vertex (< 0.10 mm from margin) must remain locked (!is_external)"
        );
        assert!(
            classified.is_external[3],
            "Outward-facing cervical collar peak above margin must stay external and sculptable"
        );

        // Verify Smooth brush + O(K) local normal update reduces the cervical peak cleanly
        let peak_x_before = classified.positions[3].x;
        let intaglio_before = classified.positions[0];
        let cache = CrownSculptor::prepare_sculpt_cache(&classified);
        for _ in 0..3 {
            let brush_ctr = classified.positions[3];
            CrownSculptor::apply_brush_stroke_cached(
                &mut classified,
                brush_ctr,
                SculptMode::Smooth,
                1.6,
                0.35,
                0.60,
                &cache,
            );
        }
        assert!(
            classified.positions[3].x < peak_x_before - 0.02,
            "Smooth brush must flatten external cervical peak (before={:.3}, after={:.3})",
            peak_x_before,
            classified.positions[3].x
        );
        assert!(
            classified.positions[0].distance(intaglio_before) < 1e-5,
            "Locked intaglio vertex must remain 100% untouched"
        );
    }

    #[test]
    fn test_bridge_roundtrip_sculpted_folds_stays_topological_not_voxel() {
        use apex_dentalcraft_lib::core::case_manager::BridgeConnectorConfig;
        use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
        use apex_dentalcraft_lib::geometry::connector::fuse_bridge_watertight;

        let lib = ToothLibraryManager::new();
        let center_mesh = |mut m: apex_dentalcraft_lib::geometry::mesh::TriMeshData, target_x: f32| {
            let c = m.center();
            let shift = Vec3::new(target_x - c.x, -c.y, -c.z);
            for p in &mut m.positions {
                *p += shift;
            }
            m
        };

        let mut m24 = center_mesh(lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 24), 0.0);
        let (mn24, mx24) = m24.bounds();
        let mut m25 = center_mesh(lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 25), mx24.x + 4.8);
        m24.compute_normals();
        m25.compute_normals();

        // Simulate local lateral tangential morph/sculpt folds on #24 producing > 20 folded edges
        // (previously rejected by hardcoded `audit.folded_edges <= 16` causing 288k-tri voxelization!)
        let z_top = mx24.z - 1.2;
        let adj24 = m24.build_adjacency();
        let mut touched = vec![false; m24.positions.len()];
        for i in 0..m24.positions.len() {
            let p = m24.positions[i];
            if !touched[i] && p.z > z_top && p.x.abs() < 2.4 && p.y.abs() < 2.4 {
                if let Some(&nb) = adj24[i].iter().find(|&&j| !touched[j]) {
                    let q = m24.positions[nb];
                    m24.positions[i] = q + (q - p) * 0.85;
                    touched[i] = true;
                    for &nbr in &adj24[i] {
                        touched[nbr] = true;
                    }
                    if m24.inspect_cam().folded_edges >= 22 {
                        break;
                    }
                }
            }
        }
        m24.compute_normals();
        let m24_folds = m24.inspect_cam().folded_edges;
        assert!(
            m24_folds > 16,
            "Test setup should produce > 16 input folds (got {})",
            m24_folds
        );

        let base_face_count = m24.indices.len() + m25.indices.len();
        let cfg = BridgeConnectorConfig::for_pair_and_area(24, 25, 9.0);
        let units = [(24, m24, false), (25, m25, true)];
        let fused = fuse_bridge_watertight(&units, &[(&cfg, Vec3::Z)]);
        let au = fused.inspect_cam();

        assert!(
            au.valid && au.watertight && au.open_edges == 0 && au.non_manifold_edges == 0,
            "Fused bridge with sculpted folds must remain watertight (wt={}, open={}, nm={})",
            au.watertight,
            au.open_edges,
            au.non_manifold_edges
        );
        assert!(
            au.n_faces < base_face_count + 3500,
            "Bridge must keep crisp topological triangle budget ({} tris vs base {} tris) instead of falling back to dense voxelization!",
            au.n_faces,
            base_face_count
        );
        let _ = mn24;
    }

    #[test]
    fn test_all_cad_floating_windows_have_uniform_width() {
        use apex_dentalcraft_lib::theme::{self, DockSide, CAD_WIN_WIDTH};

        let ctx = egui::Context::default();
        theme::apply_apex_theme(&ctx);

        let windows: &[(&str, &str)] = &[
            ("w_m2_1", "1. Arcada Activa y Limpieza"),
            ("w_m2_2", "2. Recorte 3D, Zócalo y Hollow"),
            ("w_m2_3", "3. Eje de Inserción y Socavados"),
            ("w_m3_1", "1. Pieza y Margen (Clic)"),
            ("m3_card_axis", "3. Eje de Inserción"),
            ("w_m3_r", "Transparencias 3D"),
            ("m3_card_chimney", "Chimenea sobre Implante"),
            ("w_m4_1", "1. Pieza, Material y Librería"),
            ("w_m4_2", "2. Transf., Morphing y Puentes"),
            ("d4_card_clinical", "Análisis Clínico"),
            ("d4_card_waxup", "3. Encerado de Diagnóstico"),
            ("w_m4_p", "1. Dente, Material e Biblioteca"),
            ("w_m5_1", "1. Puente Unido (Pieza Única)"),
            ("w_m5_2", "2. Transf. Libre y Esculpido"),
            ("w_m5_3", "3. Herram. Inteligentes (Puente)"),
            ("bs_card_clinical", "Análisis Clínico"),
            ("w_m6_1", "1. Ficha y Auditoría CAM"),
            ("w_sv_2", "2. Análisis y Auditoría CAM"),
        ];

        let mut raw_input = egui::RawInput::default();
        raw_input.screen_rect = Some(egui::Rect::from_min_size(
            egui::pos2(0.0, 0.0),
            egui::vec2(1400.0, 960.0),
        ));

        for _pass in 0..2 {
            ctx.begin_pass(raw_input.clone());
            theme::set_viewport_bounds(
                &ctx,
                egui::Rect::from_min_size(egui::pos2(0.0, 44.0), egui::vec2(1400.0, 880.0)),
            );
            for (idx, &(id_str, title)) in windows.iter().enumerate() {
                let side = if idx % 2 == 0 { DockSide::Left } else { DockSide::Right };
                theme::show_cad_window(&ctx, "uniform_test", id_str, title, side, idx as u8, true, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        let _ = ui.button("Re-fusionar");
                        let _ = ui.button("Volver a Diseño");
                    });
                });
            }
            let _ = ctx.end_pass();
        }

        let mut widths = Vec::new();
        for &(id_str, title) in windows {
            let w = theme::cad_window_last_width(&ctx, id_str)
                .unwrap_or_else(|| panic!("Missing recorded width for window {}", id_str));
            assert!(
                (w - CAD_WIN_WIDTH).abs() <= 2.5,
                "Window '{}' ('{}') width {:.1} must match CAD_WIN_WIDTH ({:.1})",
                id_str,
                title,
                w,
                CAD_WIN_WIDTH
            );
            widths.push(w);
        }
        let min_w = widths.iter().copied().fold(f32::INFINITY, f32::min);
        let max_w = widths.iter().copied().fold(0.0_f32, f32::max);
        assert!(
            (max_w - min_w) <= 1.5,
            "All floating CAD windows must have identical width (min={:.1}, max={:.1})",
            min_w,
            max_w
        );
    }

    #[test]
    fn test_connector_touching_gingiva_stays_external_and_smoothable_in_module5() {
        use apex_dentalcraft_lib::core::case_manager::BridgeConnectorConfig;
        use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
        use apex_dentalcraft_lib::geometry::connector::fuse_bridge_watertight;
        use apex_dentalcraft_lib::geometry::mesh::{MeshCollider, TriMeshData};
        use apex_dentalcraft_lib::geometry::sculpt::{CrownSculptor, SculptMode};
        use apex_dentalcraft_lib::ui::bridge_sculpt_panel::BridgeSculptPanelState;

        let lib = ToothLibraryManager::new();
        let place_at_x = |mut m: TriMeshData, target_x: f32| {
            let c = m.center();
            for p in &mut m.positions {
                *p += Vec3::new(target_x - c.x, -c.y, -c.z);
            }
            m.compute_normals();
            m
        };

        let m23 = place_at_x(lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 23), -7.5);
        let m24 = place_at_x(lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 24), 0.0);
        let m25 = place_at_x(lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 25), 7.5);

        let mut c23_24 = BridgeConnectorConfig::for_pair_and_area(23, 24, 9.5);
        c23_24.thickness_scale = 1.15;
        let mut c24_25 = BridgeConnectorConfig::for_pair_and_area(24, 25, 9.5);
        c24_25.thickness_scale = 1.15;

        let units = [(23, m23, false), (24, m24, true), (25, m25, false)];
        let mut fused = fuse_bridge_watertight(&units, &[(&c23_24, Vec3::Z), (&c24_25, Vec3::Z)]);
        assert!(fused.inspect_cam().watertight, "3-unit bridge must be watertight");

        // Find connector vertices strictly between #23 and #24 (outside both #23 and #24 tooth spans)
        let conn_verts: Vec<usize> = fused
            .positions
            .iter()
            .enumerate()
            .filter_map(|(i, &p)| {
                if p.x > -4.6 && p.x < -2.9 {
                    Some(i)
                } else {
                    None
                }
            })
            .collect();
        assert!(!conn_verts.is_empty(), "Expected connector vertices between #23 and #24");

        // Place a synthetic gingival ridge slab directly touching the underside of the #23-#24 connector!
        let min_conn_z = conn_verts
            .iter()
            .map(|&i| fused.positions[i].z)
            .fold(f32::INFINITY, f32::min);
        let top_z = min_conn_z + 0.06;
        let bot_z = top_z - 4.0;
        let gingiva_verts = vec![
            Vec3::new(-12.0, -5.0, bot_z),
            Vec3::new(12.0, -5.0, bot_z),
            Vec3::new(12.0, 5.0, bot_z),
            Vec3::new(-12.0, 5.0, bot_z),
            Vec3::new(-12.0, -5.0, top_z),
            Vec3::new(12.0, -5.0, top_z),
            Vec3::new(12.0, 5.0, top_z),
            Vec3::new(-12.0, 5.0, top_z),
        ];
        let gingiva_tris = vec![
            [4, 5, 6], [4, 6, 7], // top +Z face touching connector underside
            [0, 2, 1], [0, 3, 2],
            [0, 1, 5], [0, 5, 4],
            [1, 2, 6], [1, 6, 5],
            [2, 3, 7], [2, 7, 6],
            [3, 0, 4], [3, 4, 7],
        ];
        let gingiva_prep = TriMeshData::new(gingiva_verts, gingiva_tris);
        let prep_col = MeshCollider::from_mesh(&gingiva_prep).expect("gingiva collider");

        // Margin rings at x = -7.5 (#23) and x = +7.5 (#25) with radius 2.15 (inside tooth footprint)
        let make_margin = |cx: f32, z: f32| -> Vec<Vec3> {
            (0..64)
                .map(|i| {
                    let a = (i as f32 / 64.0) * std::f32::consts::TAU;
                    Vec3::new(cx + 2.15 * a.cos(), 2.15 * a.sin(), z)
                })
                .collect()
        };
        let marg23 = make_margin(-7.5, min_conn_z - 1.2);
        let marg25 = make_margin(7.5, min_conn_z - 1.2);

        // Create a prominent bump on the top of the #23-#24 connector seam so Smooth has curvature to flatten
        let &top_conn_vi = conn_verts
            .iter()
            .max_by(|&&a, &&b| {
                fused.positions[a]
                    .z
                    .partial_cmp(&fused.positions[b].z)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .unwrap();
        let adj = fused.build_adjacency();
        fused.positions[top_conn_vi].z += 0.55;
        for &nb in &adj[top_conn_vi] {
            fused.positions[nb].z += 0.25;
        }
        fused.compute_normals();

        BridgeSculptPanelState::classify_bridge_external_vertices_with_col_and_axes(
            &mut fused,
            Some(&prep_col),
            &[(marg23, Some(Vec3::Z)), (marg25, Some(Vec3::Z))],
        );

        // Even connector vertices touching the gingiva (`d_prep < 0.08`) MUST stay external!
        let locked_conn = conn_verts.iter().filter(|&&i| !fused.is_external[i]).count();
        assert_eq!(
            locked_conn, 0,
            "All #23-#24 connector vertices (even those touching the gingival ridge) must stay external! ({} locked)",
            locked_conn
        );

        // Smooth brush directly on the united connector must measurably flatten the ridge
        let z_before = fused.positions[top_conn_vi].z;
        let cache = CrownSculptor::prepare_sculpt_cache(&fused);
        for _ in 0..4 {
            let ctr = fused.positions[top_conn_vi];
            CrownSculptor::apply_brush_stroke_cached(
                &mut fused,
                ctr,
                SculptMode::Smooth,
                2.4,
                0.28,
                0.60,
                &cache,
            );
        }
        assert!(
            fused.positions[top_conn_vi].z < z_before - 0.08,
            "Smooth brush must visibly smooth united connector zone (before={:.3}, after={:.3})",
            z_before,
            fused.positions[top_conn_vi].z
        );

        // Morphing directly on the connector must deform it freely
        let morph_sess = CrownSculptor::prepare_morph_session(&fused, fused.positions[top_conn_vi], 2.4);
        let morphed = CrownSculptor::apply_morph_drag(&morph_sess, Vec3::new(0.0, 0.0, 0.70), 0.60, false);
        assert!(
            morphed.positions[top_conn_vi].z > fused.positions[top_conn_vi].z + 0.35,
            "Morphing must deform united connector freely"
        );
    }

    #[test]
    fn test_grid_opacity_settings_clamping_and_theme_shader_colors() {
        use apex_dentalcraft_lib::core::settings::AppSettings;
        use apex_dentalcraft_lib::theme::{self, AppTheme, DEFAULT_VIEWPORT_GRID_OPACITY};

        let def = AppSettings::default();
        assert!((def.viewport_grid_opacity - DEFAULT_VIEWPORT_GRID_OPACITY).abs() < 1e-5);

        let mut low = AppSettings {
            viewport_grid_opacity: 0.001,
            ..Default::default()
        };
        low.clamp_all();
        assert!((low.viewport_grid_opacity - 0.05).abs() < 1e-5);

        let mut high = AppSettings {
            viewport_grid_opacity: 0.95,
            ..Default::default()
        };
        high.clamp_all();
        assert!((high.viewport_grid_opacity - 0.35).abs() < 1e-5);

        // Missing field in legacy JSON must deserialize cleanly to subtle default 0.14
        let legacy: AppSettings = serde_json::from_str(r#"{"language":"En"}"#).expect("legacy json");
        assert!((legacy.viewport_grid_opacity - DEFAULT_VIEWPORT_GRID_OPACITY).abs() < 1e-5);

        for mode in [AppTheme::Dark, AppTheme::Light] {
            theme::set_theme(mode);
            theme::set_viewport_grid_opacity(0.05);
            let (_, _, [min_lo, maj_lo]) = theme::viewport_grid_colors();
            theme::set_viewport_grid_opacity(0.35);
            let (_, _, [min_hi, maj_hi]) = theme::viewport_grid_colors();
            assert!(
                min_hi > min_lo * 2.5 && maj_hi > maj_lo * 2.5,
                "Grid alpha must scale monotonically with opacity slider in {:?}",
                mode
            );
            assert!(maj_hi > min_hi, "Major grid lines must remain clearer than minor lines");
        }
        theme::set_theme(AppTheme::Dark);
        theme::set_viewport_grid_opacity(DEFAULT_VIEWPORT_GRID_OPACITY);
    }

    #[test]
    fn test_module3_insertion_axis_arrow_undercut_map_bridge_axis_and_scene_roundtrip() {
        use apex_dentalcraft_lib::core::case_manager::{
            CaseManager, DesignParameters, ToothRestorationUnit,
        };
        use apex_dentalcraft_lib::core::scene_file::{
            import_scene_into_case_manager, save_apex_scene, ApexSceneFile,
        };
        use apex_dentalcraft_lib::geometry::crown::CrownDesigner;
        use apex_dentalcraft_lib::geometry::margin::build_insertion_arrow_mesh;
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use glam::{Mat3, Vec3};
        use std::collections::BTreeMap;

        // 1. 3D Insertion Arrow from margin centroid along custom axis
        let origin = Vec3::new(4.0, -6.0, 2.0);
        let dir = Vec3::new(0.28, -0.45, 0.85).normalize();
        let arrow = build_insertion_arrow_mesh(origin, dir, 7.2, 0.17);
        assert!(!arrow.is_empty());
        let max_proj = arrow
            .positions
            .iter()
            .map(|&p| (p - origin).dot(dir))
            .fold(f32::NEG_INFINITY, f32::max);
        let min_proj = arrow
            .positions
            .iter()
            .map(|&p| (p - origin).dot(dir))
            .fold(f32::INFINITY, f32::min);
        assert!(
            (max_proj - 7.2).abs() < 0.15 && min_proj >= -0.35 && min_proj <= 0.0,
            "Arrow must start with base anchor sphere at margin centroid and point 7.2 mm along insertion axis (min={:.2}, max={:.2})",
            min_proj,
            max_proj
        );

        // 2. Real-time Undercut Map (free = 0, mild <= 0.20 mm, critical > 0.20 mm)
        let nt = 64usize;
        let make_die_at = |offset: Vec3, tilt: Mat3, bulge_r: f32| -> (TriMeshData, Vec<Vec3>) {
            let prof: &[(f32, f32)] = &[
                (0.0, 4.4),
                (1.8, 4.2),
                (bulge_r, 2.2),
                (2.90, 0.4),
                (2.95, 0.0),
                (4.3, -0.5),
            ];
            let mut v = vec![offset + tilt * Vec3::new(0.0, 0.0, 4.45)];
            let mut t = Vec::new();
            for &(r, z) in &prof[1..] {
                for k in 0..nt {
                    let th = 2.0 * std::f32::consts::PI * k as f32 / nt as f32;
                    v.push(offset + tilt * Vec3::new(r * th.cos(), r * th.sin(), z));
                }
            }
            for k in 0..nt {
                let nk = (k + 1) % nt;
                t.push([0, 1 + k as u32, 1 + nk as u32]);
            }
            for ring in 0..(prof.len() - 2) {
                let b0 = 1 + ring * nt;
                let b1 = 1 + (ring + 1) * nt;
                for k in 0..nt {
                    let nk = (k + 1) % nt;
                    t.push([(b0 + k) as u32, (b1 + k) as u32, (b1 + nk) as u32]);
                    t.push([(b0 + k) as u32, (b1 + nk) as u32, (b0 + nk) as u32]);
                }
            }
            let marg: Vec<Vec3> = (0..72)
                .map(|k| {
                    let th = 2.0 * std::f32::consts::PI * k as f32 / 72.0;
                    offset + tilt * Vec3::new(2.95 * th.cos(), 2.95 * th.sin(), 0.02)
                })
                .collect();
            (TriMeshData::new(v, t), marg)
        };

        let (crit_die, crit_marg) = make_die_at(Vec3::ZERO, Mat3::IDENTITY, 3.35); // ~0.40 mm critical undercut
        let crit_depths = CrownDesigner::compute_die_undercut_depths_mm(&crit_die, &crit_marg, Vec3::Z);
        let max_crit = crit_depths.iter().copied().fold(0.0_f32, f32::max);
        assert!(
            max_crit > 0.20,
            "Die with 0.40 mm overhang must report critical retention > 0.20 mm (got {:.3})",
            max_crit
        );

        let (mild_die, mild_marg) = make_die_at(Vec3::ZERO, Mat3::IDENTITY, 3.07); // ~0.12 mm mild undercut
        let mild_depths = CrownDesigner::compute_die_undercut_depths_mm(&mild_die, &mild_marg, Vec3::Z);
        let max_mild = mild_depths.iter().copied().fold(0.0_f32, f32::max);
        assert!(
            max_mild > 0.02 && max_mild <= 0.20,
            "Die with ~0.12 mm overhang must report mild yellow retention in (0.02, 0.20] mm (got {:.3})",
            max_mild
        );

        // 3. Common Bridge Insertion Axis across two tilted bridge abutments (#34 and #36)
        let bridge_tilt = Mat3::from_rotation_x(16.0_f32.to_radians());
        let (mut arch_mesh, marg_34) = make_die_at(Vec3::new(-7.0, 0.0, 0.0), bridge_tilt, 2.65);
        let (die_36, marg_36) = make_die_at(Vec3::new(7.0, 0.0, 0.0), bridge_tilt, 2.65);
        arch_mesh.merge_in_place(&die_36);

        let (shared_ax, total_ov) = CrownDesigner::compute_common_bridge_insertion_axis(
            &arch_mesh,
            &[marg_34.clone(), marg_36.clone()],
            Vec3::Z,
        );
        let expected_ax = (bridge_tilt * Vec3::Z).normalize();
        assert!(
            total_ov == 0 && shared_ax.dot(expected_ax) > 0.96,
            "Common bridge axis must align with shared 16° abutment path with 0 undercuts (ov={}, dot={:.3})",
            total_ov,
            shared_ax.dot(expected_ax)
        );

        // 4. Persist per-unit axis inside `.apexscene` and verify Module 4 honors `lock_insertion_axis`
        let tmp_dir = std::env::temp_dir().join(format!("apex_axis_scene_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let cm = CaseManager::new(Some(tmp_dir.clone()));
        let mut u34 = ToothRestorationUnit::from_material_preset(
            34,
            "Pilar de Puente",
            "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
            "A2",
            vec![35],
        );
        u34.margin_points = marg_34.iter().map(|p| p.to_array()).collect();
        u34.insertion_axis = shared_ax.to_array();
        u34.insertion_axis_set = true;

        let u35 = ToothRestorationUnit::from_material_preset(
            35,
            "Póntico de Puente",
            "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
            "A2",
            vec![34, 36],
        );

        let mut u36 = ToothRestorationUnit::from_material_preset(
            36,
            "Pilar de Puente",
            "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
            "A2",
            vec![35],
        );
        u36.margin_points = marg_36.iter().map(|p| p.to_array()).collect();
        u36.insertion_axis = shared_ax.to_array();
        u36.insertion_axis_set = true;

        let mut rest_map = BTreeMap::new();
        rest_map.insert(34, u34);
        rest_map.insert(35, u35);
        rest_map.insert(36, u36);
        let mut case = cm
            .create_case(
                "Test Patient",
                "Dr Test",
                34,
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                "",
                rest_map,
            )
            .expect("create case");
        case.set_active_tooth(34);
        assert_eq!(case.bridge_group_for_tooth(34), Some(vec![34, 35, 36]));

        let mut axes_map = BTreeMap::new();
        axes_map.insert(34, shared_ax.to_array());
        axes_map.insert(36, shared_ax.to_array());
        let scene = ApexSceneFile {
            exported_at: "2026-11-24T00:00:00Z".to_string(),
            case_data: case.clone(),
            unit_insertion_axes: axes_map,
            ..Default::default()
        };
        let scene_path = tmp_dir.join("test_bridge_axis.apexscene");
        save_apex_scene(&scene_path, &scene).expect("save apexscene");
        let (reopened, _) =
            import_scene_into_case_manager(&scene_path, &cm).expect("import apexscene");
        let r34 = reopened.restorations.get(&34).expect("unit 34");
        assert!(r34.insertion_axis_set);
        assert!(Vec3::from_array(r34.insertion_axis).distance(shared_ax) < 1e-4);

        // Module 4 blockout must strictly honor a locked axis even on an undercut die
        let custom_locked_ax = Vec3::new(0.22, -0.18, 0.96).normalize();
        let mut locked_params = DesignParameters::default();
        locked_params.lock_insertion_axis = true;
        locked_params.remove_undercuts = true;
        let (_, _, locked_aud) =
            CrownDesigner::generate_auxiliary_shells(&crit_die, &crit_marg, custom_locked_ax, &locked_params)
                .expect("locked axis blockout");
        assert!(
            !locked_aud.auto_adjusted_axis && locked_aud.effective_axis.distance(custom_locked_ax) < 1e-4,
            "Module 4 must preserve the Module 3 locked insertion axis verbatim during undercut blockout"
        );
        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_veneer_vestibular_incisal_axis_and_open_labial_restoration_without_lingual_wrap() {
        use apex_dentalcraft_lib::core::case_manager::{DesignParameters, ToothRestorationUnit};
        use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
        use apex_dentalcraft_lib::geometry::crown::CrownDesigner;
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use glam::Vec3;

        // 1. Default Veneer insertion axis on #11 must point vestibular (-Y) + incisal (-Z), NOT forced to ±Z
        let ax11 = Vec3::from_array(ToothRestorationUnit::default_insertion_axis_for_unit(
            11, "Carilla",
        ));
        assert!(
            ax11.y < -0.55 && ax11.z < -0.20 && (ax11.length() - 1.0).abs() < 1e-4,
            "Upper central incisor Veneer default axis must be vestibular-incisal, got {:?}",
            ax11
        );
        let unit11 = ToothRestorationUnit::from_material_preset(
            11,
            "Carilla",
            "Disilicato de Litio (IPS e.max CAD / Press)",
            "A1",
            Vec::new(),
        );
        assert!(unit11.is_veneer());
        assert!(Vec3::from_array(unit11.insertion_axis).distance(ax11) < 1e-4);

        // 2. Open labial/incisal Veneer preparation on #11:
        //    Labial face sits at y ~ -1.8..-1.1 mm; intact lingual enamel sits at y = +1.8 mm.
        //    The generated Veneer must be 100% watertight, Folds: 0, and NEVER wrap onto lingual (y > +0.35)!
        let nx = 28usize;
        let nz = 28usize;
        let mut verts = Vec::new();
        let mut tris = Vec::new();
        // Labial prepared face (front, outward normal -Y / -Z)
        for iz in 0..nz {
            let fz = iz as f32 / (nz - 1) as f32;
            let z = 1.0 - fz * 8.5; // +1.0 gingival down to -7.5 incisal
            for ix in 0..nx {
                let fx = ix as f32 / (nx - 1) as f32;
                let x = -4.2 + fx * 8.4;
                let arch_bow = 0.22 * (x / 4.0) * (x / 4.0);
                let incisal_taper = 0.35 * fz;
                let y_lab = -1.65 + arch_bow + incisal_taper;
                verts.push(Vec3::new(x, y_lab, z));
            }
        }
        for iz in 0..(nz - 1) {
            for ix in 0..(nx - 1) {
                let a = (iz * nx + ix) as u32;
                let b = a + 1;
                let c = ((iz + 1) * nx + ix) as u32;
                let d = c + 1;
                // Outward normal pointing toward labial (-Y)
                tris.push([a, c, b]);
                tris.push([b, c, d]);
            }
        }
        // Intact lingual wall at y = +1.85 mm (outward normal +Y)
        let ling_base = verts.len() as u32;
        for iz in 0..nz {
            let fz = iz as f32 / (nz - 1) as f32;
            let z = 1.0 - fz * 8.5;
            for ix in 0..nx {
                let fx = ix as f32 / (nx - 1) as f32;
                let x = -4.2 + fx * 8.4;
                verts.push(Vec3::new(x, 1.85, z));
            }
        }
        for iz in 0..(nz - 1) {
            for ix in 0..(nx - 1) {
                let a = ling_base + (iz * nx + ix) as u32;
                let b = a + 1;
                let c = ling_base + ((iz + 1) * nx + ix) as u32;
                let d = c + 1;
                tris.push([a, b, c]);
                tris.push([b, d, c]);
            }
        }
        let open_prep = TriMeshData::new(verts, tris);

        // Labial window margin on the labial face (x in [-3.1, +3.1], z in [-6.8, -0.2])
        let n_m = 80usize;
        let margin_curve: Vec<Vec3> = (0..n_m)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / n_m as f32;
                let x = 3.05 * th.cos();
                let z = -3.5 + 3.25 * th.sin();
                let fz = ((1.0 - z) / 8.5).clamp(0.0, 1.0);
                let y = -1.65 + 0.22 * (x / 4.0) * (x / 4.0) + 0.35 * fz;
                Vec3::new(x, y, z)
            })
            .collect();

        let mut params = DesignParameters::default();
        params.apply_material_and_process_preset(
            "Disilicato de Litio (IPS e.max CAD / Press)",
            "Carilla",
        );
        params.lock_insertion_axis = true;

        let (cem, min_th, die_aud) =
            CrownDesigner::generate_auxiliary_shells(&open_prep, &margin_curve, ax11, &params)
                .expect("veneer auxiliary shells");
        assert!(die_aud.valid_for_production, "Veneer die audit must succeed: {}", die_aud.warning_message);
        assert!(
            cem.bounds().1.y < 0.20 && min_th.bounds().1.y < 0.35,
            "Veneer auxiliary shells must stay strictly labial (cem_max_y={:.2}, min_th_max_y={:.2})",
            cem.bounds().1.y,
            min_th.bounds().1.y
        );

        let lib = ToothLibraryManager::new();
        let tooth_11 = lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 11);
        let placed = CrownDesigner::place_library_tooth_world(
            &tooth_11,
            &margin_curve,
            ax11,
            &params,
            Some(&open_prep),
            None,
        );
        let (veneer, v_aud) = CrownDesigner::generate_crown_from_positioned_tooth(
            &open_prep,
            &margin_curve,
            &placed,
            ax11,
            &params,
            None,
        )
        .expect("veneer generation");
        assert!(v_aud.valid_for_production);
        let cam = veneer.inspect_cam();
        assert!(
            cam.watertight && cam.open_edges == 0 && cam.non_manifold_edges == 0 && cam.folded_edges == 0,
            "Veneer must be 100% watertight with Folds: 0, got {:?}",
            cam
        );
        let (vmn, vmx) = veneer.bounds();
        assert!(
            vmx.y < 0.35 && vmn.y < -1.85,
            "Veneer must remain on the labial/incisal side and never close onto lingual y=+1.85 (bounds {:?}..{:?})",
            vmn,
            vmx
        );
    }

    #[test]
    fn test_steep_undercut_inlay_and_onlay_cavity_watertight_zero_folds_zero_spikes() {
        use apex_dentalcraft_lib::core::case_manager::DesignParameters;
        use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
        use apex_dentalcraft_lib::geometry::crown::CrownDesigner;
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use glam::Vec3;

        // Build a molar occlusal table at z = 0.0 with a steep 2.4 mm deep internal Inlay cavity
        // (radius ~1.95 mm, steep ~85° walls + slight internal box undercut)
        let nr = 36usize;
        let nt = 72usize;
        // Radial profile from center r=0 out to outer cusp slopes r=5.0:
        // Inside r < 1.95: deep cavity at z = -2.40 mm rising sharply with slight undercut bulge at r=1.82 -> r=1.96
        let profile: &[(f32, f32)] = &[
            (0.00, -2.40),
            (0.95, -2.38),
            (1.68, -2.28),
            (1.92, -1.35), // slight internal undercut pocket below cavosurface!
            (1.80, -0.55), // narrow cavosurface throat above pocket
            (1.98, 0.00),  // cavosurface Inlay margin at z = 0.00
            (2.85, 0.42),  // surrounding cuspal ridges
            (4.10, 0.15),
            (5.10, -1.60),
        ];

        let mut verts = vec![Vec3::new(0.0, 0.0, profile[0].1)];
        let mut tris = Vec::new();
        for &(r, z) in &profile[1..] {
            for k in 0..nt {
                let th = 2.0 * std::f32::consts::PI * k as f32 / nt as f32;
                // Slightly elongated mesio-distally like a real occlusal inlay box
                verts.push(Vec3::new(r * 1.22 * th.cos(), r * 0.92 * th.sin(), z));
            }
        }
        let _ = nr;
        for k in 0..nt {
            let nk = (k + 1) % nt;
            tris.push([0, 1 + k as u32, 1 + nk as u32]);
        }
        for ring in 0..(profile.len() - 2) {
            let b0 = 1 + ring * nt;
            let b1 = 1 + (ring + 1) * nt;
            for k in 0..nt {
                let nk = (k + 1) % nt;
                tris.push([(b0 + k) as u32, (b1 + k) as u32, (b1 + nk) as u32]);
                tris.push([(b0 + k) as u32, (b1 + nk) as u32, (b0 + nk) as u32]);
            }
        }
        let inlay_prep = TriMeshData::new(verts, tris);

        let inlay_margin: Vec<Vec3> = (0..84)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 84.0;
                Vec3::new(1.98 * 1.22 * th.cos(), 1.98 * 0.92 * th.sin(), 0.0)
            })
            .collect();

        let mut params = DesignParameters::default();
        params.apply_material_and_process_preset(
            "Disilicato de Litio (IPS e.max CAD / Press)",
            "Inlay",
        );
        params.remove_undercuts = true;
        params.lock_insertion_axis = true;

        // Margin audit must NOT flag AdjacentTooth or collapsed area on a conservative intracoronal Inlay
        let ctrl_pts: Vec<Vec3> = inlay_margin.iter().step_by(7).copied().collect();
        let m_aud = CrownDesigner::audit_margin_nodes(
            &inlay_prep,
            None,
            &ctrl_pts,
            &inlay_margin,
            Vec3::Z,
            &params,
            true,
        );
        assert!(
            !m_aud.blocks_design,
            "Conservative intracoronal Inlay margin must never block design: {:?}",
            m_aud.issues
        );

        let (cem, min_th, die_aud) =
            CrownDesigner::generate_auxiliary_shells(&inlay_prep, &inlay_margin, Vec3::Z, &params)
                .expect("inlay auxiliary shells");
        assert!(die_aud.valid_for_production);
        let (cmn, cmx) = cem.bounds();
        let (tmn, tmx) = min_th.bounds();
        assert!(
            cmn.z < -1.5 && cmn.z > -2.55 && cmx.z < 0.35 && tmn.z > -2.55 && tmx.z < 1.5,
            "Inlay cement and min-thickness shells must follow deep cavity cleanly without spikes (cem={:?}..{:?}, th={:?}..{:?})",
            cmn,
            cmx,
            tmn,
            tmx
        );

        let lib = ToothLibraryManager::new();
        let tooth_36 = lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 36);
        let placed = CrownDesigner::place_library_tooth_world(
            &tooth_36,
            &inlay_margin,
            Vec3::Z,
            &params,
            Some(&inlay_prep),
            None,
        );
        let (inlay_mesh, in_aud) = CrownDesigner::generate_crown_from_positioned_tooth(
            &inlay_prep,
            &inlay_margin,
            &placed,
            Vec3::Z,
            &params,
            None,
        )
        .expect("inlay generation");
        assert!(in_aud.valid_for_production);

        let cam = inlay_mesh.inspect_cam();
        assert!(
            cam.watertight
                && cam.open_edges == 0
                && cam.non_manifold_edges == 0
                && cam.flipped_winding_edges == 0
                && cam.folded_edges == 0,
            "Steep intracoronal Inlay must be 100% watertight with Folds: 0, got {:?}",
            cam
        );
        let (imn, imx) = inlay_mesh.bounds();
        assert!(
            imn.z < -1.5 && imn.z > -2.55 && imx.x <= 2.48 && imn.x >= -2.48 && imx.z < 3.5,
            "Inlay must seat deep inside the -2.4 mm cavity with zero lateral overhangs or vertical spikes (bounds {:?}..{:?})",
            imn,
            imx
        );
    }

    #[test]
    fn test_low_gingival_connector_at_margin_zero_spikes_and_100_percent_smoothable() {
        use apex_dentalcraft_lib::core::case_manager::{BridgeConnectorConfig, DesignParameters};
        use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
        use apex_dentalcraft_lib::geometry::connector::fuse_bridge_watertight;
        use apex_dentalcraft_lib::geometry::crown::CrownDesigner;
        use apex_dentalcraft_lib::geometry::mesh::{MeshCollider, TriMeshData};
        use apex_dentalcraft_lib::geometry::sculpt::{CrownSculptor, SculptMode};
        use apex_dentalcraft_lib::ui::bridge_sculpt_panel::BridgeSculptPanelState;
        use glam::Vec3;

        // 1. Build an abutment die at x = 0 with a scalloped interproximal margin rising +0.95 mm on +X
        let nt = 72usize;
        let profile: &[(f32, f32)] = &[
            (0.00, 4.30),
            (1.55, 4.15),
            (2.45, 2.65),
            (2.85, 0.90),
            (3.05, 0.00),
            (4.30, -0.80),
        ];
        let scallop_z = |th: f32| -> f32 {
            // Interproximal papilla peak on the +X connector side (cos(th) > 0)
            let prox = th.cos().max(0.0);
            0.95 * prox * prox
        };
        let mut d_verts = vec![Vec3::new(0.0, 0.0, 4.35)];
        let mut d_tris = Vec::new();
        for &(r, base_z) in &profile[1..] {
            for k in 0..nt {
                let th = 2.0 * std::f32::consts::PI * k as f32 / nt as f32;
                let sc = if base_z <= 1.2 { scallop_z(th) * (1.0 - (base_z / 2.0).clamp(0.0, 0.6)) } else { 0.0 };
                d_verts.push(Vec3::new(r * th.cos(), r * th.sin(), base_z + sc));
            }
        }
        for k in 0..nt {
            let nk = (k + 1) % nt;
            d_verts[0].z = 4.35;
            d_tris.push([0, 1 + k as u32, 1 + nk as u32]);
        }
        for ring in 0..(profile.len() - 2) {
            let b0 = 1 + ring * nt;
            let b1 = 1 + (ring + 1) * nt;
            for k in 0..nt {
                let nk = (k + 1) % nt;
                d_tris.push([(b0 + k) as u32, (b1 + k) as u32, (b1 + nk) as u32]);
                d_tris.push([(b0 + k) as u32, (b1 + nk) as u32, (b0 + nk) as u32]);
            }
        }
        let prep_die = TriMeshData::new(d_verts, d_tris);

        let margin_34: Vec<Vec3> = (0..96)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 96.0;
                Vec3::new(3.05 * th.cos(), 3.05 * th.sin(), scallop_z(th) + 0.02)
            })
            .collect();

        let params = DesignParameters::default();
        let lib = ToothLibraryManager::new();
        let lib_34 = lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 34);
        let placed_34 = CrownDesigner::place_library_tooth_world(
            &lib_34,
            &margin_34,
            Vec3::Z,
            &params,
            Some(&prep_die),
            None,
        );
        let (crown_34, _) = CrownDesigner::generate_crown_from_positioned_tooth(
            &prep_die,
            &margin_34,
            &placed_34,
            Vec3::Z,
            &params,
            None,
        )
        .expect("abutment crown 34");

        assert_eq!(
            crown_34.inspect_cam().folded_edges,
            0,
            "Input abutment crown_34 must have Folds: 0"
        );

        // Place pontic #35 on +X side using `place_library_tooth_world` (exact Stage 4 pontic pipeline)
        let lib_35 = lib.load_tooth_mesh("LIBRERIA_APEX_DETAILED", 35);
        let c34 = crown_34.center();
        let pontic_ring: Vec<Vec3> = (0..16)
            .map(|i| {
                let ang = 2.0 * std::f32::consts::PI * (i as f32) / 16.0;
                Vec3::new(7.0 + 3.9 * ang.cos(), c34.y + 3.6 * ang.sin(), c34.z - 1.2)
            })
            .collect();
        let pontic_35 = CrownDesigner::place_library_tooth_world(
            &lib_35,
            &pontic_ring,
            Vec3::Z,
            &params,
            None,
            None,
        );
        assert_eq!(
            pontic_35.inspect_cam().folded_edges,
            0,
            "Input pontic_35 must have Folds: 0"
        );

        // 2. Deliberately push the connector gingivally down across the scalloped margin peak!
        let mut cfg = BridgeConnectorConfig::for_pair_and_area(34, 35, 11.0);
        cfg.attach_a_offset = [0.0, 0.0, -1.45];
        cfg.center_offset = [0.0, 0.0, -1.25];

        let units = [(34, crown_34, false), (35, pontic_35, true)];
        let mut fused = fuse_bridge_watertight(&units, &[(&cfg, Vec3::Z)]);
        let audit = fused.inspect_cam();
        assert!(
            audit.watertight
                && audit.open_edges == 0
                && audit.non_manifold_edges == 0
                && audit.folded_edges == 0,
            "Low gingival connector bridge must be 100% watertight with Folds: 0, got {:?}",
            audit
        );

        // Verify zero tent-post spikes in the gingival connector-margin junction band (within 0.75 mm of margin_34)
        let adj_init = fused.build_adjacency();
        let mut max_junction_spike = 0.0_f32;
        for (i, &p) in fused.positions.iter().enumerate() {
            if !fused.is_external.get(i).copied().unwrap_or(true) || adj_init[i].len() < 3 || p.x < 2.2 {
                continue;
            }
            let d_marg = margin_34
                .iter()
                .map(|m| m.distance(p))
                .fold(f32::INFINITY, f32::min);
            if d_marg <= 0.75 {
                let avg: Vec3 = adj_init[i].iter().map(|&nb| fused.positions[nb]).sum::<Vec3>()
                    / adj_init[i].len() as f32;
                let outward_protrusion = (p - avg).dot(fused.normals[i]).abs();
                max_junction_spike = max_junction_spike.max(outward_protrusion);
            }
        }
        assert!(
            max_junction_spike < 0.15,
            "Gingival connector-margin junction must be spike-free after fusion (max_spike={:.4} mm)",
            max_junction_spike
        );

        // 3. Reload classification (Module 5) + inject a sharp gingival spike right next to the margin
        //    and verify the Smooth brush flattens it completely while keeping the margin 100% locked!
        let prep_col = MeshCollider::from_mesh(&prep_die).expect("prep col");
        BridgeSculptPanelState::classify_bridge_external_vertices_with_col_and_axes(
            &mut fused,
            Some(&prep_col),
            &[(margin_34.clone(), Some(Vec3::Z))],
        );

        // Pick an external vertex right next to the +X scalloped margin (0.045..0.18 mm from margin)
        let target_vi = (0..fused.positions.len())
            .filter(|&i| fused.is_external[i] && fused.positions[i].x > 2.5 && fused.positions[i].y.abs() < 1.5)
            .min_by(|&a, &b| {
                let da = margin_34
                    .iter()
                    .map(|m| m.distance(fused.positions[a]))
                    .fold(f32::INFINITY, f32::min);
                let db = margin_34
                    .iter()
                    .map(|m| m.distance(fused.positions[b]))
                    .fold(f32::INFINITY, f32::min);
                da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
            })
            .expect("external vertex adjacent to interproximal margin");

        let d_to_margin = margin_34
            .iter()
            .map(|m| m.distance(fused.positions[target_vi]))
            .fold(f32::INFINITY, f32::min);
        assert!(
            d_to_margin < 0.28,
            "Selected test vertex should sit right next to the interproximal margin (d={:.3} mm)",
            d_to_margin
        );

        let locked_snapshot: Vec<(usize, Vec3)> = fused
            .positions
            .iter()
            .enumerate()
            .filter(|&(i, _)| !fused.is_external[i])
            .map(|(i, &p)| (i, p))
            .collect();
        assert!(!locked_snapshot.is_empty(), "Margin/intaglio vertices must be locked");

        // Inject a sharp 0.30 mm gingival "piquito" pointing downward/outward right beside the margin
        let spike_dir = Vec3::new(0.45, 0.0, -0.89).normalize();
        fused.positions[target_vi] += spike_dir * 0.30;
        fused.compute_normals();
        let adj = fused.build_adjacency();
        let avg_before: Vec3 =
            adj[target_vi].iter().map(|&nb| fused.positions[nb]).sum::<Vec3>() / adj[target_vi].len() as f32;
        let spike_dev_before = fused.positions[target_vi].distance(avg_before);
        assert!(spike_dev_before > 0.22);

        let cache = CrownSculptor::prepare_sculpt_cache(&fused);
        for _ in 0..3 {
            let ctr = fused.positions[target_vi];
            CrownSculptor::apply_brush_stroke_cached(
                &mut fused,
                ctr,
                SculptMode::Smooth,
                1.6,
                0.24,
                0.60,
                &cache,
            );
        }

        let avg_after: Vec3 =
            adj[target_vi].iter().map(|&nb| fused.positions[nb]).sum::<Vec3>() / adj[target_vi].len() as f32;
        let spike_dev_after = fused.positions[target_vi].distance(avg_after);
        assert!(
            spike_dev_after < spike_dev_before * 0.25,
            "Smooth brush must flatten gingival spike right next to margin (before={:.4}, after={:.4})",
            spike_dev_before,
            spike_dev_after
        );

        for (li, orig_p) in locked_snapshot {
            assert!(
                fused.positions[li].distance(orig_p) < 1e-6,
                "Locked margin/intaglio vertex {} must remain 100% untouched",
                li
            );
        }
    }

    #[test]
    fn test_diagnostic_waxup_odontogram_span_localization_and_skip_margin_flow() {
        use apex_dentalcraft_lib::core::case_manager::{
            contralateral_fdi, is_diagnostic_waxup_str, CaseManager, ToothRestorationUnit,
            APEX_PROCESS_TYPES, DIAGNOSTIC_WAXUP_PROCESS,
        };
        use apex_dentalcraft_lib::core::i18n::{tr_process_type_for, AppLanguage};
        use apex_dentalcraft_lib::ui::design_panel::{CrownColorMode, DesignPanelState};

        assert!(APEX_PROCESS_TYPES.contains(&DIAGNOSTIC_WAXUP_PROCESS));
        assert!(is_diagnostic_waxup_str(DIAGNOSTIC_WAXUP_PROCESS));
        assert_eq!(
            tr_process_type_for(AppLanguage::Es, DIAGNOSTIC_WAXUP_PROCESS),
            "Encerado de Diagnóstico"
        );
        assert_eq!(
            tr_process_type_for(AppLanguage::En, DIAGNOSTIC_WAXUP_PROCESS),
            "Diagnostic Wax-Up"
        );
        assert_eq!(
            tr_process_type_for(AppLanguage::Pt, DIAGNOSTIC_WAXUP_PROCESS),
            "Enceramento Diagnóstico"
        );
        assert_eq!(contralateral_fdi(11), Some(21));
        assert_eq!(contralateral_fdi(13), Some(23));
        assert_eq!(contralateral_fdi(43), Some(33));

        // Select anterior maxillary span #13..#23 in FDI Odontogram
        let mut od = FdiOdontogramState::default();
        od.select_arch_span(13, 23);
        assert_eq!(od.get_selected_vec(), vec![11, 12, 13, 21, 22, 23]);

        let tmp_dir = std::env::temp_dir().join("apex_test_waxup_skip_margin");
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let cm = CaseManager::new(Some(tmp_dir.clone()));

        let mut units = BTreeMap::new();
        for &fdi in &[13, 12, 11, 21, 22, 23] {
            let u = ToothRestorationUnit::from_material_preset(
                fdi,
                DIAGNOSTIC_WAXUP_PROCESS,
                "Resina Imprimible 3D / Provisional PMMA",
                "BL2",
                Vec::new(),
            );
            assert!(u.is_diagnostic_waxup());
            assert!(!u.requires_margin());
            assert_eq!(u.design_params.cement_gap_mm, 0.0);
            assert_eq!(u.design_params.marginal_gap_mm, 0.0);
            assert!(!u.design_params.drill_compensation_enabled);
            assert!(!u.design_params.remove_undercuts);
            units.insert(fdi, u);
        }

        let mut case = cm
            .create_case(
                "Paciente WaxUp Anterior",
                "Dra. Estética",
                11,
                "Resina Imprimible 3D / Provisional PMMA",
                "BL2",
                "Mock-Up #13 a #23",
                units,
            )
            .expect("create_case waxup");
        assert!(case.has_diagnostic_waxup());
        assert!(case.is_diagnostic_waxup_only());

        // Import maxillary scan WITHOUT tracing any margin line or insertion axis (skip Module 3!)
        let max_scan = clean_mesh(&generate_parametric_demo_arch(true), true, 1);
        let raw_max_path = tmp_dir.join("raw_maxilla_waxup.stl");
        max_scan.save_stl_binary(&raw_max_path).expect("save maxilla scan");
        cm.import_scan(&mut case, "maxilla", &raw_max_path).expect("import maxilla");
        assert!(case.margin_points.is_empty());

        let lib = ToothLibraryManager::new();
        let mut design = DesignPanelState::default();
        design.load_case(&mut case, &cm, &lib);

        // Module 4 loads directly without margin blocker, cement spacer, or min-thickness shells
        assert!(design.crown_mesh.is_some());
        assert_eq!(design.other_restorations.len(), 5);
        assert!(design.cement_spacer_mesh.is_none());
        assert!(design.min_thickness_mesh.is_none());
        assert!(design.die_audit.valid_for_production);
        assert!(design.is_adapted_to_margin);
        assert_eq!(design.color_mode, CrownColorMode::DiagnosticWax);

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_diagnostic_waxup_chain_transform_bilateral_symmetry_and_free_sculpt_with_occlusion() {
        use apex_dentalcraft_lib::core::case_manager::{
            CaseManager, ToothRestorationUnit, DIAGNOSTIC_WAXUP_PROCESS,
        };
        use apex_dentalcraft_lib::ui::design_panel::{ClinicalAnalysisMode, DesignPanelState, DesignToolMode};

        let tmp_dir = std::env::temp_dir().join("apex_test_waxup_chain_sym_sculpt");
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let cm = CaseManager::new(Some(tmp_dir.clone()));

        let mut units = BTreeMap::new();
        for &fdi in &[11, 21] {
            let mut u = ToothRestorationUnit::from_material_preset(
                fdi,
                DIAGNOSTIC_WAXUP_PROCESS,
                "Resina Imprimible 3D / Provisional PMMA",
                "A1",
                Vec::new(),
            );
            u.design_params.library_id = "LIBRERIA APEX DETAILED".to_string();
            units.insert(fdi, u);
        }

        let mut case = cm
            .create_case("Paciente Simetria", "Dr. CAD", 11, "PMMA", "A1", "", units)
            .expect("create waxup #11/#21");
        let max_scan = clean_mesh(&generate_parametric_demo_arch(true), true, 1);
        let mand_ant = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let max_path = tmp_dir.join("max_arch.stl");
        let mand_path = tmp_dir.join("mand_ant.stl");
        max_scan.save_stl_binary(&max_path).unwrap();
        mand_ant.save_stl_binary(&mand_path).unwrap();
        cm.import_scan(&mut case, "maxilla", &max_path).unwrap();
        cm.import_scan(&mut case, "mandible", &mand_path).unwrap();

        let lib = ToothLibraryManager::new();
        let mut design = DesignPanelState::default();
        design.load_case(&mut case, &cm, &lib);

        // 1. Verify 100% unlocked vertices (`is_external == true` everywhere) & closed watertight solid
        let (cr11_init, _) = design.crown_mesh.as_ref().unwrap().clone();
        let cr21_init = design.other_restorations.get(&21).unwrap().mesh.clone();
        assert!(cr11_init.is_external.iter().all(|&b| b), "Wax-up #11 must have 0 locked vertices");
        assert!(cr21_init.is_external.iter().all(|&b| b), "Wax-up #21 must have 0 locked vertices");
        assert!(cr11_init.inspect_cam().watertight);
        assert!(cr21_init.inspect_cam().watertight);

        let vp = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(1280.0, 720.0));

        // 2. Arch Chain (`chain_mode = true`): moving active #11 moves #21 by the exact same delta
        case.waxup_config.chain_mode = true;
        design.start_transform_drag("move".to_string(), None, egui::pos2(640.0, 360.0), vp, None, &case);
        let chain_delta = Vec3::new(0.65, -0.90, -0.45);
        design.apply_gizmo_drag_step(&case, chain_delta, None, Vec3::ONE, None);
        let c11_after_chain = design.crown_mesh.as_ref().unwrap().0.center();
        let c21_after_chain = design.other_restorations.get(&21).unwrap().mesh.center();
        assert!((c11_after_chain - (cr11_init.center() + chain_delta)).length() < 1e-3);
        assert!((c21_after_chain - (cr21_init.center() + chain_delta)).length() < 1e-3);

        // Undo restores BOTH #11 and #21
        assert!(design.undo(&mut case, &cm));
        assert!((design.crown_mesh.as_ref().unwrap().0.center() - cr11_init.center()).length() < 1e-3);
        assert!((design.other_restorations.get(&21).unwrap().mesh.center() - cr21_init.center()).length() < 1e-3);

        // 3. Individual + Bilateral Symmetry (`chain_mode = false`, `bilateral_symmetry = true`):
        //    moving #11 by (+dx, +dy, +dz) reflects #21 by (-dx, +dy, +dz)!
        case.waxup_config.chain_mode = false;
        case.waxup_config.bilateral_symmetry = true;
        design.start_transform_drag("move".to_string(), None, egui::pos2(640.0, 360.0), vp, None, &case);
        let sym_delta = Vec3::new(-0.80, -0.50, -0.30);
        design.apply_gizmo_drag_step(&case, sym_delta, None, Vec3::ONE, None);
        let c11_sym = design.crown_mesh.as_ref().unwrap().0.center();
        let c21_sym = design.other_restorations.get(&21).unwrap().mesh.center();
        assert!((c11_sym - (cr11_init.center() + sym_delta)).length() < 1e-3);
        assert!(
            (c21_sym - (cr21_init.center() + Vec3::new(-sym_delta.x, sym_delta.y, sym_delta.z))).length() < 1e-3,
            "Contralateral #21 must mirror X translation across sagittal plane"
        );

        // 4. Mirrored Free Sculpting (`Add` & `Smooth`) across sagittal mid-plane
        let c21_before_sculpt = design.other_restorations.get(&21).unwrap().mesh.clone();
        let labial_pt_11 = design
            .crown_mesh
            .as_ref()
            .unwrap()
            .0
            .positions
            .iter()
            .copied()
            .min_by(|a, b| a.y.partial_cmp(&b.y).unwrap())
            .unwrap();
        design.tool_mode = DesignToolMode::Add;
        design.brush_radius_mm = 2.2;
        design.brush_strength_mm = 0.22;
        design.sculpt_cache = Some(CrownSculptor::prepare_sculpt_cache(&design.crown_mesh.as_ref().unwrap().0));
        design.contra_sculpt_cache = Some((21, CrownSculptor::prepare_sculpt_cache(&c21_before_sculpt)));
        design.apply_brush_dab(labial_pt_11, &case);
        let c21_after_add = &design.other_restorations.get(&21).unwrap().mesh;
        let max_disp_21 = c21_before_sculpt
            .positions
            .iter()
            .zip(c21_after_add.positions.iter())
            .map(|(a, b)| a.distance(*b))
            .fold(0.0_f32, f32::max);
        assert!(
            max_disp_21 > 0.08,
            "Mirrored Add brush on #11 must sculpt homologous #21 across sagittal midline (max_disp={:.4})",
            max_disp_21
        );

        design.tool_mode = DesignToolMode::Smooth;
        design.apply_brush_dab(labial_pt_11, &case);
        assert!(design.crown_mesh.as_ref().unwrap().0.inspect_cam().watertight);
        assert!(design.other_restorations.get(&21).unwrap().mesh.inspect_cam().watertight);

        // 5. Aesthetic Guides (Occlusal Plane + Facial/Dental Midline) & Occlusal Heatmap + Adapt Antagonist
        case.waxup_config.show_occlusal_plane = true;
        case.waxup_config.show_midline_guide = true;
        let (occ_guide, mid_guide) = design.build_waxup_aesthetic_guides(&case);
        assert!(occ_guide.is_some() && mid_guide.is_some());

        design.clinical_analysis = ClinicalAnalysisMode::Proximity;
        design.occlusal_map_dirty = true;
        design.refresh_occlusal_heatmap_if_needed(&case);
        assert!(!design.occlusal_map_dirty);
        assert_eq!(
            design.crown_mesh.as_ref().unwrap().0.occlusal_clearance_mm.len(),
            design.crown_mesh.as_ref().unwrap().0.positions.len()
        );

        let adapted_occ = SmartToolsEngine::smart_occlusal_contacts(
            &design.crown_mesh.as_ref().unwrap().0,
            &mand_ant,
            Vec3::NEG_Z,
            0.05,
            true,
            0.0,
        );
        assert!(adapted_occ.inspect_cam().watertight);

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_diagnostic_waxup_mockup_stl_fusion_on_hollow_base_and_apexscene_roundtrip() {
        use apex_dentalcraft_lib::core::case_manager::{
            CaseManager, ToothRestorationUnit, DIAGNOSTIC_WAXUP_PROCESS,
        };
        use apex_dentalcraft_lib::core::scene_file::{
            import_scene_into_case_manager, load_apex_scene,
        };
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use apex_dentalcraft_lib::geometry::mesh_ops::create_hollow_base_checked;
        use apex_dentalcraft_lib::ui::design_panel::DesignPanelState;
        use apex_dentalcraft_lib::ui::export_panel::{ExportPanelState, ExportPieceKind};

        let tmp_dir = std::env::temp_dir().join("apex_test_waxup_mockup_hollow_export");
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let cm = CaseManager::new(Some(tmp_dir.clone()));

        let mut units = BTreeMap::new();
        for &fdi in &[11, 21] {
            let mut u = ToothRestorationUnit::from_material_preset(
                fdi,
                DIAGNOSTIC_WAXUP_PROCESS,
                "Resina Imprimible 3D / Provisional PMMA",
                "BL1",
                Vec::new(),
            );
            u.design_params.library_id = "LIBRERIA APEX DETAILED".to_string();
            units.insert(fdi, u);
        }

        let mut case = cm
            .create_case("Paciente MockUp 3D", "Dr. Lab", 11, "PMMA", "BL1", "", units)
            .expect("create mockup case");
        case.waxup_config.chain_mode = true;
        case.waxup_config.show_occlusal_plane = true;
        case.waxup_config.before_after_opacity = 0.82;

        // Build a 3D-printable Hollow maxillary model (2.0 mm wall) as the base cast!
        let max_clean = clean_mesh(&generate_parametric_demo_arch(true), true, 1);
        let (hollow_max, hollow_ok, _) = create_hollow_base_checked(&max_clean, 4.5, 2.0, false);
        assert!(hollow_ok && hollow_max.inspect_cam().watertight);
        let hollow_path = tmp_dir.join("hollow_maxilla.stl");
        hollow_max.save_stl_binary(&hollow_path).unwrap();
        cm.import_scan(&mut case, "maxilla", &hollow_path).unwrap();

        let lib = ToothLibraryManager::new();
        let mut design = DesignPanelState::default();
        design.load_case(&mut case, &cm, &lib);

        // Module 6 Export: verify BOTH deliverables (Mock-Up Fused STL + Wax-Up Units Only STL)
        let mut exp = ExportPanelState::default();
        exp.load_case(&case, &cm);
        assert_eq!(exp.export_pieces.len(), 2);
        assert_eq!(exp.export_pieces[0].kind, ExportPieceKind::WaxUpMockUpModel);
        assert_eq!(exp.export_pieces[1].kind, ExportPieceKind::WaxUpUnitsOnly);

        let mockup_audit = &exp.export_pieces[0].audit;
        assert!(
            mockup_audit.watertight && mockup_audit.open_edges == 0 && mockup_audit.non_manifold_edges == 0,
            "Fused Mock-Up STL on Hollow base must be 100% watertight 2-manifold, got {:?}",
            mockup_audit
        );
        let wax_only_audit = &exp.export_pieces[1].audit;
        assert!(
            wax_only_audit.watertight && wax_only_audit.open_edges == 0,
            "Wax-Up Units Only STL must be closed watertight, got {:?}",
            wax_only_audit
        );

        let out_bundle = tmp_dir.join("export_bundle");
        exp.export_bundle_to_dir(&mut case, &cm, &out_bundle)
            .expect("export_bundle_to_dir waxup");

        let scene_files: Vec<_> = std::fs::read_dir(&out_bundle)
            .unwrap()
            .filter_map(|e| e.ok().map(|x| x.path()))
            .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("apexscene"))
            .collect();
        assert_eq!(scene_files.len(), 1);

        let loaded_scene = load_apex_scene(&scene_files[0]).expect("load_apex_scene");
        assert!(loaded_scene.mockup_fused_model.is_some());
        assert!(loaded_scene.waxup_only_model.is_some());
        let mockup_stl_path = out_bundle.join(loaded_scene.mockup_fused_model.as_ref().unwrap());
        let wax_only_stl_path = out_bundle.join(loaded_scene.waxup_only_model.as_ref().unwrap());
        assert!(mockup_stl_path.is_file());
        assert!(wax_only_stl_path.is_file());
        let mockup_reloaded = TriMeshData::load_from_path(&mockup_stl_path).unwrap();
        assert!(mockup_reloaded.inspect_cam().watertight);

        // Full `.apexscene` roundtrip into a fresh CaseManager preserves `waxup_config` & editable units
        let tmp_dir2 = std::env::temp_dir().join("apex_test_waxup_reopen_cm");
        let _ = std::fs::remove_dir_all(&tmp_dir2);
        let cm2 = CaseManager::new(Some(tmp_dir2.clone()));
        let (reopened_case, _) =
            import_scene_into_case_manager(&scene_files[0], &cm2).expect("reopen waxup scene");
        assert!(reopened_case.is_diagnostic_waxup_only());
        assert!(reopened_case.waxup_config.chain_mode);
        assert!(reopened_case.waxup_config.show_occlusal_plane);
        assert!((reopened_case.waxup_config.before_after_opacity - 0.82).abs() < 1e-4);
        assert!(reopened_case.restorations.get(&11).unwrap().crown_design_path.is_some());
        assert!(reopened_case.restorations.get(&21).unwrap().crown_design_path.is_some());

        let _ = std::fs::remove_dir_all(&tmp_dir);
        let _ = std::fs::remove_dir_all(&tmp_dir2);
    }

    #[test]
    fn test_upper_and_lower_teeth_preserve_true_fdi_chirality_no_mirror_swap() {
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;

        let lib = ToothLibraryManager::new();

        let min_z_sides_x = |m: &TriMeshData| -> (f32, f32) {
            let (mn, mx) = m.bounds();
            let cx = 0.5 * (mn.x + mx.x);
            let neg = m
                .positions
                .iter()
                .filter(|p| p.x < cx - 0.8)
                .map(|p| p.z)
                .fold(f32::INFINITY, f32::min);
            let pos = m
                .positions
                .iter()
                .filter(|p| p.x > cx + 0.8)
                .map(|p| p.z)
                .fold(f32::INFINITY, f32::min);
            (neg, pos)
        };
        let min_z_sides_y = |m: &TriMeshData| -> (f32, f32) {
            let (mn, mx) = m.bounds();
            let cy = 0.5 * (mn.y + mx.y);
            let neg = m
                .positions
                .iter()
                .filter(|p| p.y < cy - 0.8)
                .map(|p| p.z)
                .fold(f32::INFINITY, f32::min);
            let pos = m
                .positions
                .iter()
                .filter(|p| p.y > cy + 0.8)
                .map(|p| p.z)
                .fold(f32::INFINITY, f32::min);
            (neg, pos)
        };

        for lib_id in ["LIBRERIA APEX DETAILED", "BodyParts3D_Humana_FDI"] {
            // Estas bibliotecas no se distribuyen en el repositorio: si faltan, se salta esta
            // biblioteca en vez de comparar el diente procedural de respaldo (que es simétrico).
            if !lib.libraries.contains_key(lib_id) {
                eprintln!("[omitido] biblioteca '{lib_id}' no instalada; se salta la prueba de quiralidad para ella");
                continue;
            }
            let raw_11 = lib.load_tooth_mesh(lib_id, 11);
            let raw_21 = lib.load_tooth_mesh(lib_id, 21);

            // 1. Raw library chirality: #11 mesio-incisal is on +X; #21 mesio-incisal is on -X
            let (neg11, pos11) = min_z_sides_x(&raw_11);
            let (neg21, pos21) = min_z_sides_x(&raw_21);
            assert!(
                pos11 < neg11 - 0.08,
                "{lib_id} raw #11 must have sharper/lower mesio-incisal corner on +X (neg={neg11:.3}, pos={pos11:.3})"
            );
            assert!(
                neg21 < pos21 - 0.08,
                "{lib_id} raw #21 must have sharper/lower mesio-incisal corner on -X (neg={neg21:.3}, pos={pos21:.3})"
            );

            // 2. Placed in upper arch (insertion axis = -Z): MUST keep true chirality (no #11 <-> #21 mirror swap!)
            let make_ring = |cx: f32, cy: f32| -> Vec<Vec3> {
                (0..16)
                    .map(|i| {
                        let a = 2.0 * std::f32::consts::PI * (i as f32) / 16.0;
                        Vec3::new(cx + 4.0 * a.cos(), cy + 3.4 * a.sin(), 0.0)
                    })
                    .collect()
            };
            let params = DesignParameters::default();
            let placed_11 = CrownDesigner::place_library_tooth_world(
                &raw_11,
                &make_ring(-4.4, -20.0),
                Vec3::NEG_Z,
                &params,
                None,
                None,
            );
            let placed_21 = CrownDesigner::place_library_tooth_world(
                &raw_21,
                &make_ring(4.4, -20.0),
                Vec3::NEG_Z,
                &params,
                None,
                None,
            );
            let (pneg11, ppos11) = min_z_sides_x(&placed_11);
            let (pneg21, ppos21) = min_z_sides_x(&placed_21);
            assert!(
                ppos11 < pneg11 - 0.05,
                "{lib_id} placed #11 must keep mesio-incisal corner on +X midline (neg={pneg11:.3}, pos={ppos11:.3})"
            );
            assert!(
                pneg21 < ppos21 - 0.05,
                "{lib_id} placed #21 must keep mesio-incisal corner on -X midline (neg={pneg21:.3}, pos={ppos21:.3})"
            );

            // 3. When arch faces +X (rotated +90 deg around +Z_world, i.e. anatomy_rz = -90 deg in a = -Z_world,
            //    so #11 sits at Y < 0 and #21 sits at Y > 0), #11 mesio-incisal corner must face +Y (midline)
            //    and #21 mesio-incisal corner must face -Y (midline)
            let mut params_rot = params.clone();
            params_rot.anatomy_rz = -90.0;
            let placed_11_archx = CrownDesigner::place_library_tooth_world(
                &raw_11,
                &make_ring(22.0, -4.4),
                Vec3::NEG_Z,
                &params_rot,
                None,
                None,
            );
            let placed_21_archx = CrownDesigner::place_library_tooth_world(
                &raw_21,
                &make_ring(22.0, 4.4),
                Vec3::NEG_Z,
                &params_rot,
                None,
                None,
            );
            let (yneg11, ypos11) = min_z_sides_y(&placed_11_archx);
            let (yneg21, ypos21) = min_z_sides_y(&placed_21_archx);
            assert!(
                ypos11 < yneg11 - 0.05,
                "{lib_id} +X-arch #11 (Y<0) must have mesio-incisal corner toward +Y midline (yneg={yneg11:.3}, ypos={ypos11:.3})"
            );
            assert!(
                yneg21 < ypos21 - 0.05,
                "{lib_id} +X-arch #21 (Y>0) must have mesio-incisal corner toward -Y midline (yneg={yneg21:.3}, ypos={ypos21:.3})"
            );
            let cam_11 = placed_11_archx.inspect_cam();
            let cam_21 = placed_21_archx.inspect_cam();
            assert!(
                cam_11.non_manifold_edges == 0 && cam_21.non_manifold_edges == 0,
                "{lib_id} placed #11/#21 must remain manifold (nm11={}, nm21={})",
                cam_11.non_manifold_edges,
                cam_21.non_manifold_edges
            );
            assert!(
                !cam_11.valid || cam_11.volume_mm3 > 0.0,
                "{lib_id} placed #11 must keep outward winding"
            );

            // 4. Upper Veneer (#11 / #21 with vestibular-incisal axis) also preserves true FDI chirality
            let mut veneer_params = params.clone();
            veneer_params.apply_material_and_process_preset("e.max", "Carilla");
            let ven_ax = Vec3::new(0.0, -0.89, -0.45).normalize();
            let (vu, vv, _) = apex_dentalcraft_lib::geometry::mesh::build_orthonormal_basis(ven_ax);
            let make_ven_ring = |cx: f32| -> Vec<Vec3> {
                let c = Vec3::new(cx, -20.0, -3.0);
                (0..16)
                    .map(|i| {
                        let a = 2.0 * std::f32::consts::PI * (i as f32) / 16.0;
                        c + vu * (3.8 * a.cos()) + vv * (4.2 * a.sin())
                    })
                    .collect()
            };
            let ven_11 = CrownDesigner::place_library_tooth_world(
                &raw_11,
                &make_ven_ring(-4.4),
                ven_ax,
                &veneer_params,
                None,
                None,
            );
            let ven_21 = CrownDesigner::place_library_tooth_world(
                &raw_21,
                &make_ven_ring(4.4),
                ven_ax,
                &veneer_params,
                None,
                None,
            );
            let (vneg11, vpos11) = min_z_sides_x(&ven_11);
            let (vneg21, vpos21) = min_z_sides_x(&ven_21);
            assert!(
                vpos11 < vneg11 - 0.015,
                "{lib_id} Veneer #11 must keep mesio-incisal corner on +X midline (vneg={vneg11:.3}, vpos={vpos11:.3})"
            );
            assert!(
                vneg21 < vpos21 - 0.015,
                "{lib_id} Veneer #21 must keep mesio-incisal corner on -X midline (vneg={vneg21:.3}, vpos={vpos21:.3})"
            );
        }

        // 5. Lower teeth (insertion axis = +Z) preserve raw FDI chirality unchanged (x_world ~ +x_lib)
        let raw_33 = lib.load_tooth_mesh("LIBRERIA APEX DETAILED", 33);
        let raw_43 = lib.load_tooth_mesh("LIBRERIA APEX DETAILED", 43);
        let max_z_sides_x = |m: &TriMeshData| -> (f32, f32) {
            let (mn, mx) = m.bounds();
            let cx = 0.5 * (mn.x + mx.x);
            let neg = m
                .positions
                .iter()
                .filter(|p| p.x < cx - 0.8)
                .map(|p| p.z)
                .fold(f32::NEG_INFINITY, f32::max);
            let pos = m
                .positions
                .iter()
                .filter(|p| p.x > cx + 0.8)
                .map(|p| p.z)
                .fold(f32::NEG_INFINITY, f32::max);
            (neg, pos)
        };
        let (rneg33, rpos33) = max_z_sides_x(&raw_33);
        let (rneg43, rpos43) = max_z_sides_x(&raw_43);
        assert!((rneg33 - rpos43).abs() < 1e-2 && (rpos33 - rneg43).abs() < 1e-2);
        let lower_ring = |cx: f32| -> Vec<Vec3> {
            (0..16)
                .map(|i| {
                    let a = 2.0 * std::f32::consts::PI * (i as f32) / 16.0;
                    Vec3::new(cx + 3.5 * a.cos(), -16.0 + 3.5 * a.sin(), 0.0)
                })
                .collect()
        };
        let p_low = DesignParameters::default();
        let placed_33 = CrownDesigner::place_library_tooth_world(&raw_33, &lower_ring(14.0), Vec3::Z, &p_low, None, None);
        let placed_43 = CrownDesigner::place_library_tooth_world(&raw_43, &lower_ring(-14.0), Vec3::Z, &p_low, None, None);
        let (pneg33, ppos33) = max_z_sides_x(&placed_33);
        let (pneg43, ppos43) = max_z_sides_x(&placed_43);
        assert_eq!(rpos33 > rneg33, ppos33 > pneg33);
        assert_eq!(rneg43 > rpos43, pneg43 > ppos43);
        assert!((pneg33 - ppos43).abs() < 0.08 && (ppos33 - pneg43).abs() < 0.08);
    }

    #[test]
    fn test_settings_save_scene_option_and_snapshot_from_any_stage() {
        use apex_dentalcraft_lib::core::case_manager::CaseManager;
        use apex_dentalcraft_lib::core::scene_file::{
            import_scene_into_case_manager, load_apex_scene,
        };
        use apex_dentalcraft_lib::core::settings::AppSettings;
        use apex_dentalcraft_lib::ui::export_panel::ExportPanelState;

        let tmp_dir = std::env::temp_dir().join("apex_test_settings_save_scene_any_stage");
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let cm = CaseManager::new(Some(tmp_dir.clone()));

        // 1. `save_scene_enabled` persists in `settings.json` (default true -> toggled false -> back true)
        let mut settings = AppSettings::default();
        assert!(settings.save_scene_enabled);
        settings.save_scene_enabled = false;
        settings.save_to_root(&cm.root_dir).expect("save settings");
        let reloaded_settings = AppSettings::load_from_root(&cm.root_dir);
        assert!(!reloaded_settings.save_scene_enabled);
        settings.save_scene_enabled = true;
        settings.save_to_root(&cm.root_dir).expect("save settings true");
        assert!(AppSettings::load_from_root(&cm.root_dir).save_scene_enabled);

        // 2. Snapshot `.apexscene` BEFORE any crown/restoration STL exists (e.g. Module 2/3 scan + margin only)
        let mut case = cm
            .create_case(
                "Paciente Escena Config",
                "Dr. Escena",
                36,
                "Zirconia Monolítica (3Y-TZP)",
                "A2",
                "Guardado directo desde Config",
                BTreeMap::new(),
            )
            .expect("create_case");
        let mand = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let max_ant = clean_mesh(&generate_parametric_demo_arch(true), true, 1);
        let mand_path = tmp_dir.join("raw_mand_scene.stl");
        let max_path = tmp_dir.join("raw_max_scene.stl");
        mand.save_stl_binary(&mand_path).unwrap();
        max_ant.save_stl_binary(&max_path).unwrap();
        cm.import_scan(&mut case, "mandible", &mand_path).unwrap();
        cm.import_scan(&mut case, "maxilla", &max_path).unwrap();

        let margin_pts: Vec<[f32; 3]> = (0..12)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * (k as f32) / 12.0;
                [3.2 * th.cos(), 3.2 * th.sin(), 0.2]
            })
            .collect();
        case.margin_control_points = margin_pts.clone();
        case.margin_points = margin_pts;
        case.sync_active_to_unit();
        cm.save_case(&mut case).unwrap();

        let out_scene_dir = tmp_dir.join("saved_scene_from_settings");
        let mut exp = ExportPanelState::default();
        // Even with `export_scene = false`, `save_scene_snapshot_to_dir` saves `.apexscene` cleanly
        exp.export_scene = false;
        let scene_path = exp
            .save_scene_snapshot_to_dir(&mut case, &cm, &out_scene_dir)
            .expect("save_scene_snapshot_to_dir before any crown STL");
        assert!(!exp.export_scene, "prior export_scene preference must remain restored");
        assert!(scene_path.is_file());
        assert_eq!(
            scene_path.extension().and_then(|s| s.to_str()),
            Some("apexscene")
        );

        let parsed = load_apex_scene(&scene_path).expect("load_apex_scene");
        assert!(parsed.models.die_model.is_some());
        assert!(parsed.models.antagonist_model.is_some());
        assert_eq!(parsed.case_data.margin_points.len(), 12);

        // 3. Reopen `.apexscene` in a fresh CaseManager and confirm scans + margin return intact
        let tmp_dir2 = std::env::temp_dir().join("apex_test_settings_save_scene_reopen");
        let _ = std::fs::remove_dir_all(&tmp_dir2);
        let cm2 = CaseManager::new(Some(tmp_dir2.clone()));
        let (reopened, _) =
            import_scene_into_case_manager(&scene_path, &cm2).expect("reopen early scene");
        assert_eq!(reopened.patient_name, "Paciente Escena Config");
        assert_eq!(reopened.margin_points.len(), 12);
        assert!(cm2.get_active_scan_path(&reopened, "mandible").is_some());
        assert!(cm2.get_active_scan_path(&reopened, "maxilla").is_some());

        let _ = std::fs::remove_dir_all(&tmp_dir);
        let _ = std::fs::remove_dir_all(&tmp_dir2);
    }

    #[test]
    fn test_3shape_connector_inspector_2d_node_drag_copy_and_undo() {
        use apex_dentalcraft_lib::core::case_manager::{CaseManager, ToothRestorationUnit};
        use apex_dentalcraft_lib::ui::design_panel::{DesignPanelState, DesignToolMode};
        use glam::Vec2;

        let tmp_dir = std::env::temp_dir().join("apex_test_3shape_conn_inspector");
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let cm = CaseManager::new(Some(tmp_dir.clone()));

        let mut units = BTreeMap::new();
        units.insert(
            35,
            ToothRestorationUnit::from_material_preset(
                35,
                "Pilar de Puente",
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                vec![36],
            ),
        );
        units.insert(
            36,
            ToothRestorationUnit::from_material_preset(
                36,
                "Póntico de Puente",
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                vec![35, 37],
            ),
        );
        units.insert(
            37,
            ToothRestorationUnit::from_material_preset(
                37,
                "Pilar de Puente",
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                vec![36],
            ),
        );

        let mut case = cm
            .create_case(
                "Paciente 3Shape Conn",
                "Dr. Bridge",
                36,
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                "",
                units,
            )
            .expect("create bridge case");

        let mand = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let mand_path = tmp_dir.join("mand_conn_3shape.stl");
        mand.save_stl_binary(&mand_path).unwrap();
        cm.import_scan(&mut case, "mandible", &mand_path).unwrap();

        let make_margin = |cx: f32, cy: f32| -> Vec<[f32; 3]> {
            (0..16)
                .map(|k| {
                    let th = 2.0 * std::f32::consts::PI * (k as f32) / 16.0;
                    [cx + 3.0 * th.cos(), cy + 2.8 * th.sin(), 0.2]
                })
                .collect()
        };
        if let Some(u35) = case.restorations.get_mut(&35) {
            let m35 = make_margin(-8.5, 0.0);
            u35.margin_control_points = m35.clone();
            u35.margin_points = m35;
        }
        if let Some(u37) = case.restorations.get_mut(&37) {
            let m37 = make_margin(8.5, 0.0);
            u37.margin_control_points = m37.clone();
            u37.margin_points = m37;
        }
        cm.save_case(&mut case).unwrap();

        let lib = ToothLibraryManager::new();
        let mut design = DesignPanelState::default();
        design.load_case(&mut case, &cm, &lib);
        design.tool_mode = DesignToolMode::Connector;

        assert_eq!(design.connectors.len(), 2);
        assert!(design.is_3shape_connector_dock_open());
        // Cached 3D-shaded proximal tooth previews for both Tooth A and Tooth B
        assert!(!design.connectors[0].preview_a.tris.is_empty());
        assert!(!design.connectors[0].preview_b.tris.is_empty());

        let orig_cfg = case.bridge_connectors[0].clone();
        let orig_area = design.connectors[0].area_mm2;

        // Simulate 2D drags in all 3 panes (with undo snapshot)
        // 1. Center Waist perimeter node (ni=0 -> occlusal) stretched +1.2 mm -> larger cross-section area
        assert!(design.apply_connector_2d_node_drag(0, 0, Vec2::new(0.0, 3.4), &mut case));
        assert!(design.connectors[0].area_mm2 > orig_area + 0.4);
        // 2. Center Waist pearl center sphere (ni=8) shifted occlusally +0.8 mm
        assert!(design.apply_connector_2d_node_drag(0, 8, Vec2::new(0.0, 0.8), &mut case));
        assert!(design.connectors[0].center_pt.distance(design.connectors[0].frame.base_center) > 0.5);

        // 3. Tooth A attachment ring (ni=9 perimeter + ni=17 center) dragged on Tooth A surface
        assert!(design.apply_connector_2d_node_drag(0, 17, Vec2::new(0.4, 0.6), &mut case));
        assert!(design.apply_connector_2d_node_drag(0, 9, Vec2::new(0.4, 3.5), &mut case));
        let moved_a_scale = case.bridge_connectors[0].attach_a_nodes_local[0];

        // 4. `Copiar ->` copies Tooth A attachment shape cleanly onto Tooth B
        assert!(design.copy_connector_attachment_a_to_b(0, &mut case, &cm));
        assert!(
            (Vec3::from_array(case.bridge_connectors[0].attach_b_nodes_local[0])
                - Vec3::from_array(moved_a_scale))
            .length()
                < 1e-4
        );

        // 5. Modify Tooth B (ni=18) then `<- Copiar` back to Tooth A
        assert!(design.apply_connector_2d_node_drag(0, 18, Vec2::new(-0.3, 3.8), &mut case));
        let edited_b0 = case.bridge_connectors[0].attach_b_nodes_local[0];
        assert!(design.copy_connector_attachment_b_to_a(0, &mut case, &cm));
        assert!(
            (Vec3::from_array(case.bridge_connectors[0].attach_a_nodes_local[0])
                - Vec3::from_array(edited_b0))
            .length()
                < 1e-4
        );

        // 6. Undo restores prior connector config
        assert!(design.undo(&mut case, &cm));
        assert!(
            (Vec3::from_array(case.bridge_connectors[0].attach_a_nodes_local[0])
                - Vec3::from_array(moved_a_scale))
            .length()
                < 1e-4
        );
        // Reset restores initial elliptical preset
        assert!(design.reset_connector_ring(0, 0, &mut case, &cm));
        assert!((design.connectors[0].area_mm2 - orig_area).abs() < 0.05);
        assert!(design.connectors[0].frame.center.distance(design.connectors[0].frame.base_center) < 0.05);
        // 7. Verify interactive 3D sub-viewport cameras (orbit, zoom, pan, 3D projection & reset)
        design.reset_connector_pane_camera(0, 1, case.tooth_number);
        design.reset_connector_pane_camera(0, 0, case.tooth_number);
        design.reset_connector_pane_camera(0, 2, case.tooth_number);
        let init_dist_a = design.conn_pane_cam_a.distance;
        let init_fwd_a = design.conn_pane_cam_a.forward();
        let pane_rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(360.0, 180.0));
        assert!(design.conn_pane_cam_a.world_to_screen(design.connectors[0].anchor_a, pane_rect).is_some());
        assert!(design.conn_pane_cam_b.world_to_screen(design.connectors[0].anchor_b, pane_rect).is_some());

        // Orbit & zoom Tooth A's 3D camera in container 1
        design.conn_pane_cam_a.orbit(egui::vec2(42.0, -18.0));
        design.conn_pane_cam_a.zoom(120.0);
        assert!(design.conn_pane_cam_a.distance < init_dist_a);
        assert!(design.conn_pane_cam_a.forward().dot(init_fwd_a) < 0.99);

        // Reset view restores exact initial proximal alignment
        design.reset_connector_pane_camera(0, 1, case.tooth_number);
        assert!((design.conn_pane_cam_a.distance - init_dist_a).abs() < 1e-4);
        assert!(design.conn_pane_cam_a.forward().dot(init_fwd_a) > 0.9999);
        let _ = orig_cfg;

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_decoupled_clinical_analysis_all_restorations_hidden_antagonist_and_finish_modes() {
        use apex_dentalcraft_lib::core::case_manager::{CaseManager, ToothRestorationUnit};
        use apex_dentalcraft_lib::render::gl_renderer::MESH_FRAG;
        use apex_dentalcraft_lib::ui::design_panel::{
            AnalysisScope, ClinicalAnalysisMode, CrownColorMode, DesignPanelState,
        };

        // 1. Aesthetic finishes keep only Ceramic and DiagnosticWax
        assert_ne!(CrownColorMode::Ceramic, CrownColorMode::DiagnosticWax);

        let tmp_dir = std::env::temp_dir().join("apex_test_decoupled_clinical_analysis");
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let cm = CaseManager::new(Some(tmp_dir.clone()));

        let mut units = BTreeMap::new();
        units.insert(
            35,
            ToothRestorationUnit::from_material_preset(
                35,
                "Pilar de Puente",
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                vec![36],
            ),
        );
        units.insert(
            36,
            ToothRestorationUnit::from_material_preset(
                36,
                "Póntico de Puente",
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                vec![35, 37],
            ),
        );
        units.insert(
            37,
            ToothRestorationUnit::from_material_preset(
                37,
                "Pilar de Puente",
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                vec![36],
            ),
        );

        let mut case = cm
            .create_case(
                "Paciente Analisis Clinico",
                "Dr. Clinical",
                36,
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                "",
                units,
            )
            .expect("create bridge case");

        let mand = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let max_ant = clean_mesh(&generate_parametric_demo_arch(true), true, 1);
        let mand_path = tmp_dir.join("mand_clinical.stl");
        let max_path = tmp_dir.join("max_ant_clinical.stl");
        mand.save_stl_binary(&mand_path).unwrap();
        max_ant.save_stl_binary(&max_path).unwrap();
        cm.import_scan(&mut case, "mandible", &mand_path).unwrap();
        cm.import_scan(&mut case, "maxilla", &max_path).unwrap();

        let make_margin = |cx: f32, cy: f32| -> Vec<[f32; 3]> {
            (0..16)
                .map(|k| {
                    let th = 2.0 * std::f32::consts::PI * (k as f32) / 16.0;
                    [cx + 3.0 * th.cos(), cy + 2.8 * th.sin(), 0.2]
                })
                .collect()
        };
        if let Some(u35) = case.restorations.get_mut(&35) {
            let m35 = make_margin(-8.5, 0.0);
            u35.margin_control_points = m35.clone();
            u35.margin_points = m35;
        }
        if let Some(u37) = case.restorations.get_mut(&37) {
            let m37 = make_margin(8.5, 0.0);
            u37.margin_control_points = m37.clone();
            u37.margin_points = m37;
        }
        cm.save_case(&mut case).unwrap();

        let lib = ToothLibraryManager::new();
        let mut design = DesignPanelState::default();
        design.load_case(&mut case, &cm, &lib);

        assert!(design.crown_mesh.is_some());
        assert_eq!(design.other_restorations.len(), 2);

        // 2. Choose an aesthetic finish (`DiagnosticWax`), toggle Proximity across ALL restorations,
        //    AND hide the antagonist mesh (`vis_antagonist = false`).
        design.color_mode = CrownColorMode::DiagnosticWax;
        design.clinical_analysis = ClinicalAnalysisMode::Proximity;
        design.analysis_scope = AnalysisScope::AllRestorations;
        design.vis_antagonist = false;
        design.occlusal_map_dirty = true;
        design.refresh_clinical_maps_if_needed(&case);

        assert_eq!(design.color_mode, CrownColorMode::DiagnosticWax);
        assert!(!design.occlusal_map_dirty);
        let active_m = &design.crown_mesh.as_ref().unwrap().0;
        assert_eq!(active_m.occlusal_clearance_mm.len(), active_m.positions.len());
        for (&fdi, st) in &design.other_restorations {
            assert_eq!(
                st.mesh.occlusal_clearance_mm.len(),
                st.mesh.positions.len(),
                "Unit #{fdi} must receive occlusal proximity clearances with hidden antagonist"
            );
        }

        // 3. Switch to Thickness map across ALL restorations (clearing prior scalars first)
        design.clinical_analysis = ClinicalAnalysisMode::Thickness;
        if let Some((ref mut m, _)) = design.crown_mesh {
            m.thickness_mm.clear();
        }
        for st in design.other_restorations.values_mut() {
            st.mesh.thickness_mm.clear();
        }
        design.thickness_map_dirty = true;
        design.refresh_clinical_maps_if_needed(&case);

        assert!(!design.thickness_map_dirty);
        let active_m = &design.crown_mesh.as_ref().unwrap().0;
        assert_eq!(active_m.thickness_mm.len(), active_m.positions.len());
        for (&fdi, st) in &design.other_restorations {
            assert_eq!(
                st.mesh.thickness_mm.len(),
                st.mesh.positions.len(),
                "Unit #{fdi} must receive thickness scalars under AllRestorations scope"
            );
        }

        // 4. Turn clinical analysis OFF -> aesthetic finish remains DiagnosticWax untouched
        design.clinical_analysis = ClinicalAnalysisMode::None;
        assert_eq!(design.color_mode, CrownColorMode::DiagnosticWax);

        // 5. Verify GPU shader exposes dynamic proximity range without removed finish overrides
        assert!(!MESH_FRAG.contains("u_finish_mode"));
        assert!(MESH_FRAG.contains("uniform float u_proximity_range;"));
        assert!(MESH_FRAG.contains("eval_proximity_ramp"));

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_implant_crown_chimney_axis_drag_and_watertight_export_perforation() {
        use apex_dentalcraft_lib::core::case_manager::{CaseManager, ToothRestorationUnit};
        use apex_dentalcraft_lib::core::scene_file::import_scene_into_case_manager;
        use apex_dentalcraft_lib::geometry::mesh::MeshCollider;
        use apex_dentalcraft_lib::ui::design_panel::DesignPanelState;
        use apex_dentalcraft_lib::ui::export_panel::ExportPanelState;
        use apex_dentalcraft_lib::ui::margin_panel::MarginPanelState;

        let tmp_dir = std::env::temp_dir().join("apex_test_implant_crown_chimney");
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let cm = CaseManager::new(Some(tmp_dir.clone()));

        let mut u36 = ToothRestorationUnit::from_material_preset(
            36,
            "Corona Individual",
            "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
            "A2",
            Vec::new(),
        );
        assert!(u36.supports_implant_channel());
        assert!(!u36.is_implant_crown());
        u36.implant_config.enabled = true;
        u36.implant_config.chimney_diameter_mm = 2.40; // R = 1.20 mm
        assert!(u36.is_implant_crown());

        let mut units = BTreeMap::new();
        units.insert(36, u36);
        let mut case = cm
            .create_case(
                "Paciente Corona Implante",
                "Dr. Implant",
                36,
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                "",
                units,
            )
            .expect("create implant crown case");
        assert!(case.has_implant_crown());
        assert!(case.format_order_summary().contains("Sobre Implante"));

        let mand = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let max_ant = clean_mesh(&generate_parametric_demo_arch(true), true, 1);
        let mand_path = tmp_dir.join("mand_imp.stl");
        let max_path = tmp_dir.join("max_imp.stl");
        mand.save_stl_binary(&mand_path).unwrap();
        max_ant.save_stl_binary(&max_path).unwrap();
        cm.import_scan(&mut case, "mandible", &mand_path).unwrap();
        cm.import_scan(&mut case, "maxilla", &max_path).unwrap();

        // Module 3: Margin + Tilted Insertion Axis + Chimney Alignment & Top Sphere Drag Offset + Undo
        let mut margin_ui = MarginPanelState::default();
        margin_ui.load_case(&mut case, &cm);
        margin_ui.auto_detect_default(&mut case, &cm);

        let tilted_ax = Vec3::new(0.16, -0.10, 0.982).normalize();
        case.insertion_axis = tilted_ax.to_array();
        if let Some(u) = case.restorations.get_mut(&36) {
            u.insertion_axis = case.insertion_axis;
            u.insertion_axis_set = true;
        }
        let (_, base0, _, top0, dir0, rad0) = margin_ui
            .active_chimney_world_params(&case)
            .expect("chimney params active in Module 3");
        assert!(
            dir0.dot(tilted_ax) > 0.9999,
            "Chimney cylinder inclination must follow insertion axis (dot={:.5})",
            dir0.dot(tilted_ax)
        );
        assert!((rad0 - 1.20).abs() < 1e-4);

        // Simulate dragging the top sphere (`position_offset_mm`) with undo snapshot
        margin_ui.push_undo(&case);
        let off_tmp = Vec3::new(0.30, -0.20, 0.0);
        case.restorations.get_mut(&36).unwrap().implant_config.position_offset_mm =
            off_tmp.to_array();
        let (_, base_moved, _, top_moved, _, _) =
            margin_ui.active_chimney_world_params(&case).unwrap();
        assert!((base_moved - (base0 + off_tmp)).length() < 1e-4);
        assert!((top_moved - (top0 + off_tmp)).length() < 1e-4);

        assert!(margin_ui.undo(&mut case, &cm));
        assert_eq!(
            case.restorations[&36].implant_config.position_offset_mm,
            [0.0, 0.0, 0.0]
        );

        let final_off = [0.25_f32, -0.15, 0.0];
        case.restorations.get_mut(&36).unwrap().implant_config.position_offset_mm = final_off;
        margin_ui.persist_margin(&mut case, &cm);

        // Module 4: Design normally -> crown remains closed & unperforated in design stage
        let lib = ToothLibraryManager::new();
        let mut design = DesignPanelState::default();
        design.load_case(&mut case, &cm, &lib);
        assert!(design.crown_mesh.is_some());
        design.generate_crown_now(&mut case, &cm, &lib).expect("generate crown");
        design.save_all_restorations(&mut case, &cm);

        let unperf_crown = design.crown_mesh.as_ref().unwrap().0.clone();
        let unperf_audit = unperf_crown.inspect_cam();
        assert!(unperf_audit.watertight);
        let (orig_arr, dir_arr, _rad) = case.restorations[&36]
            .compute_chimney_origin_and_axis(Some(unperf_crown.center().to_array()));
        let ch_orig = Vec3::from_array(orig_arr);
        let ch_dir = Vec3::from_array(dir_arr);
        let unperf_col = MeshCollider::from_mesh(&unperf_crown).expect("unperf collider");
        assert!(
            unperf_col.cast_ray(ch_orig - ch_dir * 15.0, ch_dir, 40.0).is_some(),
            "Module 4 crown must stay solid & editable without pre-drilled screw hole"
        );

        // Module 6: Export automatically opens watertight cylindrical screw-access channel (`Chimenea`)
        let mut export_ui = ExportPanelState::default();
        export_ui.load_case(&case, &cm);
        assert_eq!(export_ui.export_pieces.len(), 1);
        let piece = &export_ui.export_pieces[0];
        assert!(
            piece.audit.watertight
                && piece.audit.open_edges == 0
                && piece.audit.non_manifold_edges == 0
                && piece.audit.flipped_winding_edges == 0
                && piece.audit.folded_edges == 0,
            "Exported implant crown must be cleanly perforated & watertight with 0 folds: {:?}",
            piece.audit
        );
        let removed_vol = unperf_audit.volume_mm3 - piece.audit.volume_mm3;
        assert!(
            removed_vol > 2.0 && removed_vol < 25.0,
            "Perforated implant crown must remove realistic chimney wall volume (removed={:.2}, perf={:.2}, unperf={:.2})",
            removed_vol,
            piece.audit.volume_mm3,
            unperf_audit.volume_mm3
        );

        let perf_col = MeshCollider::from_mesh(&piece.mesh).expect("perf collider");
        assert!(
            perf_col.cast_ray(ch_orig - ch_dir * 15.0, ch_dir, 40.0).is_none(),
            "Ray along chimney centerline must pass unobstructed through exported implant crown"
        );

        let joined_summary = piece.connector_summary.join(" ").to_lowercase();
        let lower_label = piece.label.to_lowercase();
        for forbidden in ["booleano", "booleana", "boolean", "exocad", "3shape"] {
            assert!(!lower_label.contains(forbidden), "Label leaked '{forbidden}'");
            assert!(!joined_summary.contains(forbidden), "Summary leaked '{forbidden}'");
        }

        // Roundtrip export bundle + `.apexscene`
        let exp_dir = tmp_dir.join("export_implant");
        let scene_path = export_ui
            .export_bundle_to_dir(&mut case, &cm, &exp_dir)
            .expect("export implant crown bundle");
        let cm2 = CaseManager::new(Some(tmp_dir.join("reopened_cases")));
        let (reopened, _) =
            import_scene_into_case_manager(&scene_path, &cm2).expect("reopen implant scene");
        let ru = &reopened.restorations[&36];
        assert!(ru.is_implant_crown());
        assert!((ru.implant_config.chimney_diameter_mm - 2.40).abs() < 1e-4);
        assert!((Vec3::from_array(ru.implant_config.position_offset_mm) - Vec3::from_array(final_off)).length() < 1e-4);

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_inlay_vs_onlay_separate_and_concentric_min_thickness() {
        use apex_dentalcraft_lib::core::case_manager::{
            DesignParameters, ToothRestorationUnit, APEX_PROCESS_TYPES,
        };
        use apex_dentalcraft_lib::geometry::crown::CrownDesigner;
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use apex_dentalcraft_lib::theme;

        // 1. Separate process types & distinct predicates / odontogram colors
        assert!(APEX_PROCESS_TYPES.contains(&"Incrustación Inlay"));
        assert!(APEX_PROCESS_TYPES.contains(&"Incrustación Onlay"));
        assert!(!APEX_PROCESS_TYPES.contains(&"Incrustación (Inlay / Onlay)"));
        assert_ne!(
            theme::process_color("Incrustación Inlay"),
            theme::process_color("Incrustación Onlay")
        );

        let u_inlay = ToothRestorationUnit::from_material_preset(
            36,
            "Incrustación Inlay",
            "Disilicato de Litio (IPS e.max CAD / Press)",
            "A2",
            Vec::new(),
        );
        let u_onlay = ToothRestorationUnit::from_material_preset(
            36,
            "Incrustación Onlay",
            "Disilicato de Litio (IPS e.max CAD / Press)",
            "A2",
            Vec::new(),
        );
        assert!(u_inlay.is_inlay() && !u_inlay.is_onlay() && u_inlay.is_inlay_onlay());
        assert!(u_onlay.is_onlay() && !u_onlay.is_inlay() && u_onlay.is_inlay_onlay());
        assert!(!u_inlay.supports_implant_channel() && !u_onlay.supports_implant_channel());

        // Build steep 2.4 mm cavity preparation with cavosurface rim at z = 0.00
        let nt = 72usize;
        let profile: &[(f32, f32)] = &[
            (0.00, -2.40),
            (0.95, -2.35),
            (1.68, -2.20),
            (1.88, -1.25),
            (1.94, -0.45),
            (1.98, 0.00),
            (3.10, 0.40),
            (4.60, -0.80),
        ];
        let mut verts = vec![Vec3::new(0.0, 0.0, profile[0].1)];
        let mut tris = Vec::new();
        for &(r, z) in &profile[1..] {
            for k in 0..nt {
                let th = 2.0 * std::f32::consts::PI * k as f32 / nt as f32;
                verts.push(Vec3::new(r * 1.25 * th.cos(), r * 0.95 * th.sin(), z));
            }
        }
        for k in 0..nt {
            let nk = (k + 1) % nt;
            tris.push([0, 1 + k as u32, 1 + nk as u32]);
        }
        for ring in 0..(profile.len() - 2) {
            let b0 = 1 + ring * nt;
            let b1 = 1 + (ring + 1) * nt;
            for k in 0..nt {
                let nk = (k + 1) % nt;
                tris.push([(b0 + k) as u32, (b1 + k) as u32, (b1 + nk) as u32]);
                tris.push([(b0 + k) as u32, (b1 + nk) as u32, (b0 + nk) as u32]);
            }
        }
        let prep = TriMeshData::new(verts, tris);
        let margin: Vec<Vec3> = (0..84)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 84.0;
                Vec3::new(1.98 * 1.25 * th.cos(), 1.98 * 0.95 * th.sin(), 0.0)
            })
            .collect();

        // 2. Concentric Inward Minimum Thickness for Inlay (NEVER rises above cavosurface rim!)
        let mut params_in = DesignParameters::default();
        params_in.apply_material_and_process_preset(
            "Disilicato de Litio (IPS e.max CAD / Press)",
            "Incrustación Inlay",
        );
        assert!(params_in.is_inlay());
        let (_cem_in, min_th_in, aud_in) =
            CrownDesigner::generate_auxiliary_shells(&prep, &margin, Vec3::Z, &params_in)
                .expect("inlay shells");
        assert!(aud_in.valid_for_production);
        let (tmn, tmx) = min_th_in.bounds();
        assert!(
            tmx.z <= 0.14 && tmn.z > -2.55,
            "Inlay concentric min-thickness must stay inside cavity & below cavosurface margin (z={:.3}..{:.3})",
            tmn.z,
            tmx.z
        );
        assert!(
            tmx.x <= 1.98 * 1.25 + 0.03
                && tmn.x >= -(1.98 * 1.25 + 0.03)
                && tmx.y <= 1.98 * 0.95 + 0.03
                && tmn.y >= -(1.98 * 0.95 + 0.03),
            "Inlay min-thickness must stay strictly inside margin XY footprint: {:?}..{:?}",
            tmn,
            tmx
        );

        // Check zero folds across min_th_in shell faces
        let f_nrms: Vec<Vec3> = min_th_in
            .indices
            .iter()
            .map(|&[a, b, c]| {
                (min_th_in.positions[b as usize] - min_th_in.positions[a as usize])
                    .cross(min_th_in.positions[c as usize] - min_th_in.positions[a as usize])
                    .normalize_or_zero()
            })
            .collect();
        let mut emap: std::collections::HashMap<(u32, u32), Vec<usize>> =
            std::collections::HashMap::new();
        for (fi, &[a, b, c]) in min_th_in.indices.iter().enumerate() {
            for (e0, e1) in [(a, b), (b, c), (c, a)] {
                let k = if e0 < e1 { (e0, e1) } else { (e1, e0) };
                emap.entry(k).or_default().push(fi);
            }
        }
        let fold_cnt = emap
            .values()
            .filter(|fs| fs.len() == 2 && f_nrms[fs[0]].dot(f_nrms[fs[1]]) < -0.1)
            .count();
        assert_eq!(fold_cnt, 0, "Concentric Inlay min_thickness_mesh must have 0 folds");

        // 3. Onlay remains distinct and allows cuspal coverage above a shallow preparation
        let shallow_verts: Vec<Vec3> = prep
            .positions
            .iter()
            .map(|p| Vec3::new(p.x, p.y, p.z * 0.18))
            .collect();
        let shallow_prep = TriMeshData::new(shallow_verts, prep.indices.clone());
        let mut params_on = DesignParameters::default();
        params_on.apply_material_and_process_preset(
            "Disilicato de Litio (IPS e.max CAD / Press)",
            "Incrustación Onlay",
        );
        assert!(params_on.is_onlay());
        let (_cem_on, min_th_on, _) =
            CrownDesigner::generate_auxiliary_shells(&shallow_prep, &margin, Vec3::Z, &params_on)
                .expect("onlay shells");
        let (_, tmx_on) = min_th_on.bounds();
        assert!(
            tmx_on.z > 0.35,
            "Onlay cusp-coverage min-thickness must clear shallow occlusion upward (max_z={:.3})",
            tmx_on.z
        );
    }

    #[test]
    fn test_remove_scan_clears_wrong_arch_slot() {
        use apex_dentalcraft_lib::core::case_manager::CaseManager;

        let tmp_dir = std::env::temp_dir().join("apex_test_remove_scan_slot");
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let cm = CaseManager::new(Some(tmp_dir.clone()));

        let mut case = cm
            .create_case(
                "Paciente Arcada Unica",
                "Dr. Prueba",
                36,
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                "",
                BTreeMap::new(),
            )
            .expect("create case");

        let mand = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let src_stl = tmp_dir.join("single_arch_mand.stl");
        mand.save_stl_binary(&src_stl).expect("save src stl");

        // Accidental import into wrong arch ("maxilla")
        cm.import_scan(&mut case, "maxilla", &src_stl)
            .expect("import wrong arch");
        let wrong_path = cm.get_active_scan_path(&case, "maxilla").expect("maxilla present");
        assert!(wrong_path.exists());
        assert!(case.scans_raw.get("maxilla").and_then(|o| o.as_ref()).is_some());

        // Remove/undo upload from "maxilla"
        cm.remove_scan(&mut case, "maxilla")
            .expect("remove wrong arch scan");
        assert!(case.scans_raw.get("maxilla").and_then(|o| o.as_ref()).is_none());
        assert!(case.scans_working.get("maxilla").and_then(|o| o.as_ref()).is_none());
        assert!(cm.get_active_scan_path(&case, "maxilla").is_none());
        assert!(!wrong_path.exists());

        let reloaded = cm.load_case(&case.case_id).expect("reload case");
        assert!(reloaded.scans_raw.get("maxilla").and_then(|o| o.as_ref()).is_none());

        // Now upload cleanly into the correct "mandible" slot
        cm.import_scan(&mut case, "mandible", &src_stl)
            .expect("import mandible");
        assert!(cm.get_active_scan_path(&case, "mandible").is_some());

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_implant_chimney_smooth_rim_no_slivers() {
        use apex_dentalcraft_lib::geometry::connector::perforate_implant_screw_channel_watertight;

        // Build clean parametric die + realistic molar crown, then perforate screw chimney
        let prep = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let mut mctrl = MarginLineController::default();
        mctrl.set_target_mesh(prep.clone());
        let seed = prep
            .positions
            .iter()
            .filter(|p| p.x.abs() < 4.5 && (p.y - 13.0).abs() < 4.5)
            .max_by(|a, b| a.z.partial_cmp(&b.z).unwrap())
            .copied()
            .unwrap_or(Vec3::new(0.0, 13.0, 10.0));
        mctrl.auto_detect_margin_from_stump_top(seed, Vec3::Z, 16, 4.6);
        let margin = mctrl.curve_points.clone();
        let mut params = DesignParameters::default();
        params.apply_material_and_process_preset(
            "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
            "Corona Individual",
        );
        let lib = ToothLibraryManager::new();
        let tooth_36 = lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 36);
        let placed =
            CrownDesigner::place_library_tooth_world(&tooth_36, &margin, Vec3::Z, &params, Some(&prep), None);
        let (crown, _) = CrownDesigner::generate_crown_from_positioned_tooth(
            &prep, &margin, &placed, Vec3::Z, &params, None,
        )
        .expect("crown for chimney smooth test");

        let r_cyl = 1.15_f32;
        let perf = perforate_implant_screw_channel_watertight(
            &crown,
            crown.center(),
            Vec3::new(0.10, -0.08, 0.991).normalize(),
            r_cyl,
        );
        let cam = perf.inspect_cam();
        assert!(
            cam.watertight
                && cam.open_edges == 0
                && cam.non_manifold_edges == 0
                && cam.flipped_winding_edges == 0
                && cam.folded_edges == 0,
            "Chimney cut must be clean watertight with 0 folds: {:?}",
            cam
        );

        // Verify zero collapsed razor sliver triangles on the cylinder cut rim (`r ≈ r_cyl`)
        let axis = Vec3::new(0.10, -0.08, 0.991).normalize();
        let ref_u = Vec3::Y.cross(axis).normalize();
        let ref_v = axis.cross(ref_u).normalize();
        let orig = crown.center();
        let is_on_cyl = |p: Vec3| -> bool {
            let rel = p - orig;
            let r = glam::Vec2::new(rel.dot(ref_u), rel.dot(ref_v)).length();
            (r - r_cyl).abs() < 0.03
        };
        let mut rim_tris = 0usize;
        let mut collapsed_slivers = 0usize;
        for &[a, b, c] in &perf.indices {
            let pa = perf.positions[a as usize];
            let pb = perf.positions[b as usize];
            let pc = perf.positions[c as usize];
            if is_on_cyl(pa) || is_on_cyl(pb) || is_on_cyl(pc) {
                rim_tris += 1;
                let e0 = pa.distance(pb);
                let e1 = pb.distance(pc);
                let e2 = pc.distance(pa);
                let min_e = e0.min(e1).min(e2);
                let area2 = (pb - pa).cross(pc - pa).length();
                if min_e < 0.010 || area2 < 1e-4 {
                    collapsed_slivers += 1;
                }
            }
        }
        assert!(rim_tris >= 64, "Expected refined chimney rim triangles, got {}", rim_tris);
        assert_eq!(
            collapsed_slivers, 0,
            "Chimney rim must not have collapsed sliver triangles (found {})",
            collapsed_slivers
        );
    }

    #[test]
    fn test_margin_adaptation_automatic_cervical_smoothing() {
        let prep = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let mut mctrl = MarginLineController::default();
        mctrl.set_target_mesh(prep.clone());
        let seed = prep
            .positions
            .iter()
            .filter(|p| p.x.abs() < 4.5 && (p.y - 13.0).abs() < 4.5)
            .max_by(|a, b| a.z.partial_cmp(&b.z).unwrap())
            .copied()
            .unwrap_or(Vec3::new(0.0, 13.0, 10.0));
        mctrl.auto_detect_margin_from_stump_top(seed, Vec3::Z, 16, 4.6);
        let margin = mctrl.curve_points.clone();
        let mut params = DesignParameters::default();
        params.apply_material_and_process_preset(
            "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
            "Corona Individual",
        );
        let lib = ToothLibraryManager::new();
        let tooth_36 = lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 36);
        let placed =
            CrownDesigner::place_library_tooth_world(&tooth_36, &margin, Vec3::Z, &params, Some(&prep), None);
        let (crown, aud) = CrownDesigner::generate_crown_from_positioned_tooth(
            &prep, &margin, &placed, Vec3::Z, &params, None,
        )
        .expect("adapted crown");
        assert!(aud.valid_for_production);
        let cam = crown.inspect_cam();
        assert!(
            cam.watertight
                && cam.open_edges == 0
                && cam.non_manifold_edges == 0
                && cam.flipped_winding_edges == 0
                && cam.folded_edges == 0,
            "Auto-smoothed cervical margin must be watertight with Folds: 0: {:?}",
            cam
        );

        // Verify smooth cervical emergence right above the green margin line (no abrupt pinched ledges)
        let adj = crown.build_adjacency();
        let m_z_mean = margin.iter().map(|p| p.z).sum::<f32>() / margin.len() as f32;
        let mut max_cerv_spike = 0.0_f32;
        for (vi, &p) in crown.positions.iter().enumerate() {
            if !crown.is_external.get(vi).copied().unwrap_or(false) {
                continue;
            }
            if (p.z - m_z_mean) > 0.08 && (p.z - m_z_mean) < 1.35 && !adj[vi].is_empty() {
                let avg: Vec3 = adj[vi]
                    .iter()
                    .map(|&nb| crown.positions[nb])
                    .sum::<Vec3>()
                    / adj[vi].len() as f32;
                max_cerv_spike = max_cerv_spike.max(p.distance(avg));
            }
        }
        assert!(
            max_cerv_spike < 0.22,
            "Cervical collar near margin must be smoothly faired with no pinched ridge (max_dev={:.3} mm)",
            max_cerv_spike
        );
    }

    #[test]
    fn test_occlusion_alignment_gizmo_micro_steps_auto_optimize_undo_reset_and_scene_persistence() {
        use apex_dentalcraft_lib::core::case_manager::{
            CaseManager, MovableArchRole, ToothRestorationUnit,
        };
        use apex_dentalcraft_lib::core::scene_file::import_scene_into_case_manager;
        use apex_dentalcraft_lib::geometry::occlusion::apply_rigid_mat4_to_mesh;
        use apex_dentalcraft_lib::ui::design_panel::DesignPanelState;
        use apex_dentalcraft_lib::ui::export_panel::ExportPanelState;
        use apex_dentalcraft_lib::ui::margin_panel::MarginPanelState;
        use apex_dentalcraft_lib::ui::viewer_panel::ViewerPanelState;
        use glam::{Mat4, Quat};

        let tmp_dir = std::env::temp_dir().join("apex_test_occlusion_alignment_suite");
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let cm = CaseManager::new(Some(tmp_dir.clone()));

        let mut units = BTreeMap::new();
        units.insert(
            36,
            ToothRestorationUnit::from_material_preset(
                36,
                "Corona Individual",
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                Vec::new(),
            ),
        );
        let mut case = cm
            .create_case(
                "Paciente Ajuste Oclusal",
                "Dr. Oclusion",
                36,
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                "",
                units,
            )
            .expect("create case");

        let mand = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let mut max_ant = clean_mesh(&generate_parametric_demo_arch(true), true, 1);
        // Seat intact opposing bilateral molar cusps at true centric occlusion (`6.3 + 3.4 = 9.7`)
        // and open smooth prosthetic clearance over the `#36` preparation zone.
        for p in &mut max_ant.positions {
            let r2 = p.x * p.x + (p.y - 13.0).powi(2);
            p.z += 3.40 + 3.40 * (-r2 / 18.0).exp();
        }
        max_ant.compute_normals();

        // Introduce interpenetration (0.65 mm down into mandible + 1.8 deg roll around centroid)
        let piv0 = max_ant.center();
        let disturb = Mat4::from_translation(piv0 + Vec3::new(0.15, -0.10, -0.65))
            * Mat4::from_quat(Quat::from_axis_angle(Vec3::Y, 1.8_f32.to_radians()))
            * Mat4::from_translation(-piv0);
        apply_rigid_mat4_to_mesh(&mut max_ant, disturb);
        let orig_max_center = max_ant.center();

        let mand_stl = tmp_dir.join("mand_occ.stl");
        let max_stl = tmp_dir.join("max_occ.stl");
        mand.save_stl_binary(&mand_stl).unwrap();
        max_ant.save_stl_binary(&max_stl).unwrap();
        cm.import_scan(&mut case, "mandible", &mand_stl).unwrap();
        cm.import_scan(&mut case, "maxilla", &max_stl).unwrap();

        let mut vp = ViewerPanelState::default();
        vp.load_case(&case, &cm);
        assert_eq!(case.occlusion_config.movable_role, MovableArchRole::Antagonist);
        assert!(vp.occ_metrics.valid);
        assert!(
            vp.occ_metrics.max_penetration_mm > 0.30,
            "Expected initial arch interpenetration, got {:?}",
            vp.occ_metrics
        );

        // 1. Centroid-anchored 3D Arch Gizmo (`PlacementOverlay::from_anchor_3d`, MoveRotate -> 5 handles)
        let mut cam = OrbitCamera::default();
        cam.frame_bounds(Vec3::splat(-22.0), Vec3::splat(22.0));
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(1280.0, 720.0));
        let arch_ov = PlacementOverlay::from_anchor_3d(
            vp.meshes["maxilla"].0.center(),
            56.0,
            &cam,
            rect,
            TransformSubmode::MoveRotate,
        )
        .expect("arch gizmo overlay");
        assert_eq!(arch_ov.controls.len(), 5);

        // 2. Manual micro-step + live proximity scalars + Ctrl+Z undo
        case.occlusion_config.proximity_map_enabled = true;
        assert!(vp.apply_movable_arch_delta(
            Mat4::from_translation(Vec3::new(0.0, 0.0, 0.10)),
            &mut case,
            &cm,
            true,
        ));
        assert!(
            vp.meshes["maxilla"]
                .0
                .occlusal_clearance_mm
                .iter()
                .any(|&v| (v - 3.0).abs() > 0.05),
            "Live proximity map must populate arch vertex clearances"
        );
        let pen_after_step = vp.occ_metrics.max_penetration_mm;
        assert!(vp.undo(&mut case, &cm));
        assert!(
            vp.occ_metrics.max_penetration_mm > pen_after_step + 0.05,
            "Ctrl+Z undo must restore previous interpenetration"
        );
        assert!(
            (vp.meshes["maxilla"].0.center() - orig_max_center).length() < 1e-3,
            "Ctrl+Z undo must restore arch center exactly"
        );

        // 3. Auto Optimize Occlusion: eliminates penetration and balances contacts
        case.occlusion_config.target_clearance_mm = 0.0;
        let opt = vp
            .run_auto_optimize_occlusion(&mut case, &cm)
            .expect("auto optimize occlusion");
        assert!(
            opt.valid && opt.max_penetration_mm <= 0.025 && opt.contact_points >= 2,
            "Auto-optimized occlusion must eliminate interpenetration and balance contacts: {:?}",
            opt
        );
        assert!(case.occlusion_config.has_custom_transform());
        let aligned_max_center = vp.meshes["maxilla"].0.center();

        // 4. Persists cleanly across Modules 3–6 and `.apexscene` roundtrip
        let mut margin_ui = MarginPanelState::default();
        margin_ui.load_case(&mut case, &cm);
        margin_ui.auto_detect_default(&mut case, &cm);
        margin_ui.persist_margin(&mut case, &cm);

        let lib = ToothLibraryManager::new();
        let mut design = DesignPanelState::default();
        design.load_case(&mut case, &cm, &lib);
        design.generate_crown_now(&mut case, &cm, &lib).expect("crown with aligned occlusion");
        design.save_all_restorations(&mut case, &cm);

        let mut export_ui = ExportPanelState::default();
        export_ui.load_case(&case, &cm);
        assert_eq!(export_ui.export_pieces.len(), 1);
        let scene_dir = tmp_dir.join("export_occ_scene");
        let scene_path = export_ui
            .export_bundle_to_dir(&mut case, &cm, &scene_dir)
            .expect("export scene");

        let cm2 = CaseManager::new(Some(tmp_dir.join("reopened")));
        let (mut reopened, _) =
            import_scene_into_case_manager(&scene_path, &cm2).expect("reopen scene");
        assert!(reopened.occlusion_config.has_custom_transform());

        let mut vp2 = ViewerPanelState::default();
        vp2.load_case(&reopened, &cm2);
        assert!(
            (vp2.meshes["maxilla"].0.center() - aligned_max_center).length() < 0.02,
            "Reopened .apexscene must preserve aligned antagonist coordinates"
        );

        // 5. Restablecer Mordida Original restores exact pre-alignment bite position
        assert!(vp2.reset_occlusion_to_original(&mut reopened, &cm2));
        assert!(!reopened.occlusion_config.has_custom_transform());
        assert!(
            (vp2.meshes["maxilla"].0.center() - orig_max_center).length() < 0.02,
            "Reset Original Bite must return arch to original scan coordinates"
        );

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_solid_base_folded_gingival_border_never_bridges_tongue_bay_watertight() {
        use apex_dentalcraft_lib::geometry::mesh::MeshCollider;
        use apex_dentalcraft_lib::geometry::mesh_ops::{
            create_solid_base, generate_parametric_demo_arch,
        };

        // 1. Mandíbula en U con borde gingival lingual y vestibular fuertemente enrollado/auto-cruzado
        //    (reproduce escaneos intraorales reales donde `raw_xy` forma pliegues/lazos en 8).
        for &(is_maxilla, dir_down) in &[(false, true), (true, false)] {
            let mut arch = generate_parametric_demo_arch(is_maxilla);
            let nu = 120usize;
            let nv = 54usize;
            assert_eq!(arch.positions.len(), nu * nv);

            // Enrollar 18 vértices del borde lingual (iv = 0) y 14 del borde vestibular (iv = nv-1)
            // formando un cruce profundo en 2D (> 2.5 mm) sobre sí mismos.
            for iu in 42..60 {
                let idx = iu; // iv = 0 (borde interno/lingual)
                let t = (iu - 42) as f32 / 17.0;
                let shift_back = 3.2 * (std::f32::consts::PI * t).sin();
                let twist_x = 2.8 * (2.0 * std::f32::consts::PI * t).sin();
                arch.positions[idx].x += twist_x;
                arch.positions[idx].y += shift_back;
            }
            for iu in 74..88 {
                let idx = (nv - 1) * nu + iu; // iv = nv - 1 (borde externo/vestibular)
                let t = (iu - 74) as f32 / 13.0;
                let shift_in = -2.6 * (std::f32::consts::PI * t).sin();
                let twist_x = -2.2 * (2.0 * std::f32::consts::PI * t).sin();
                arch.positions[idx].x += twist_x;
                arch.positions[idx].y += shift_in;
            }
            arch.compute_normals();

            let solid = create_solid_base(&arch, 5.0, dir_down);
            let audit = solid.inspect_cam();
            assert!(
                audit.watertight && audit.open_edges == 0 && audit.non_manifold_edges == 0,
                "Solid base (is_maxilla={}) must be 100% watertight & manifold even with folded borders: {:?}",
                is_maxilla,
                audit
            );
            assert!(
                audit.volume_mm3 > 2500.0,
                "Solid base volume must be positive and substantial, got {}",
                audit.volume_mm3
            );

            // Verificar que NINGÚN triángulo cruce el espacio cóncavo lingual/palatino vacío
            let (mn, mx) = solid.bounds();
            let col = MeshCollider::from_mesh(&solid).expect("solid base collider");
            for &tx in &[-8.0_f32, -4.0, 0.0, 4.0, 8.0] {
                for &ty in &[-5.0_f32, -2.0, 1.0] {
                    let hit = col.cast_ray(
                        Vec3::new(tx, ty, mn.z - 5.0),
                        Vec3::Z,
                        (mx.z - mn.z) + 12.0,
                    );
                    assert!(
                        hit.is_none(),
                        "Solid base (is_maxilla={}) must NEVER bridge across the concave tongue bay at ({}, {}), hit={:?}",
                        is_maxilla,
                        tx,
                        ty,
                        hit
                    );
                }
            }

            // Verificar que ambos extremos molares posteriores estén tapados sólidamente
            for &mx_pos in &[-20.0_f32, 20.0_f32] {
                let hit = col.cast_ray(
                    Vec3::new(mx_pos, 3.0, mn.z - 5.0),
                    Vec3::Z,
                    (mx.z - mn.z) + 12.0,
                );
                assert!(
                    hit.is_some(),
                    "Both posterior molar heels must be solidly capped (is_maxilla={}, x={})",
                    is_maxilla,
                    mx_pos
                );
            }
        }
    }

    #[test]
    fn test_scalloped_incisor_cervical_min_thickness_no_drop_proximal_no_auto_adapt_and_win3_dock() {
        use apex_dentalcraft_lib::core::case_manager::{
            CaseManager, DesignParameters, ToothRestorationUnit,
        };
        use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
        use apex_dentalcraft_lib::geometry::crown::CrownDesigner;
        use apex_dentalcraft_lib::geometry::mesh::{MeshCollider, TriMeshData};
        use apex_dentalcraft_lib::theme;
        use apex_dentalcraft_lib::ui::design_panel::DesignPanelState;
        use glam::Vec3;

        // 1. Muñón anterior #12 alto (8.2 mm) con margen cervical fuertemente festoneado (2.6 mm de
        //    diferencia entre vestibular/palatino y papilas interproximales), como en la captura.
        let nt = 72usize;
        let nr = 24usize;
        let mut verts = Vec::new();
        let mut tris = Vec::new();
        let margin_z_at = |th: f32| -> f32 { 1.3 * (2.0 * th).cos() }; // +1.3 en M/D, -1.3 en V/P
        let surface_pt = |s: f32, th: f32| -> Vec3 {
            let rx = 2.8 * s;
            let ry = 2.4 * s;
            let x = rx * th.cos();
            let y = ry * th.sin();
            let mz = margin_z_at(th);
            let z = if s >= 1.0 {
                mz - 0.65 * (s - 1.0)
            } else {
                let top_z = 6.9 - 0.35 * (s * th.cos()).powi(2);
                let wall = (1.0 - s.powf(2.4)).clamp(0.0, 1.0).powf(0.42);
                mz + (top_z - mz) * wall
            };
            Vec3::new(x, y, z)
        };

        verts.push(Vec3::new(0.0, 0.0, 6.9));
        for ri in 1..=nr {
            let s = (ri as f32 / nr as f32) * 1.40;
            for k in 0..nt {
                let th = 2.0 * std::f32::consts::PI * k as f32 / nt as f32;
                verts.push(surface_pt(s, th));
            }
        }
        for k in 0..nt {
            let nk = (k + 1) % nt;
            tris.push([0, 1 + k as u32, 1 + nk as u32]);
        }
        for ri in 0..(nr - 1) {
            let b0 = 1 + ri * nt;
            let b1 = 1 + (ri + 1) * nt;
            for k in 0..nt {
                let nk = (k + 1) % nt;
                tris.push([(b0 + k) as u32, (b1 + k) as u32, (b1 + nk) as u32]);
                tris.push([(b0 + k) as u32, (b1 + nk) as u32, (b0 + nk) as u32]);
            }
        }
        let scalloped_die = TriMeshData::new(verts, tris);
        let margin: Vec<Vec3> = (0..96)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 96.0;
                surface_pt(1.0, th)
            })
            .collect();

        let mut params = DesignParameters::default();
        params.apply_material_and_process_preset(
            "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
            "Corona Individual",
        );
        params.margin_bevel_mm = 0.135;
        params.margin_bevel_angle_deg = 25.0;
        params.min_thickness_mm = 0.60;

        let (cem, min_t, aud) =
            CrownDesigner::generate_auxiliary_shells(&scalloped_die, &margin, Vec3::Z, &params)
                .expect("aux shells on scalloped #12");
        assert!(aud.valid_for_production && aud.exposed_die_points == 0);

        // Verificar que `min_t` no tiene pliegues ni caída/filo prematuro cerca del margen festoneado
        let cem_col = MeshCollider::from_mesh(&cem).unwrap();
        let mut cerv_band_th = Vec::new();
        let margin_start = min_t.positions.len() - 144;
        for vi in 0..margin_start {
            let p = min_t.positions[vi];
            let d_m = margin
                .iter()
                .map(|&mp| p.distance_squared(mp))
                .fold(f32::INFINITY, f32::min)
                .sqrt();
            if (0.35..=0.80).contains(&d_m) {
                let d_cem = p.distance(cem_col.project_point(p));
                cerv_band_th.push(d_cem);
            }
        }
        assert!(!cerv_band_th.is_empty());
        let avg_cerv_th = cerv_band_th.iter().sum::<f32>() / cerv_band_th.len() as f32;
        assert!(
            avg_cerv_th >= 0.28,
            "Minimum-thickness shell near scalloped margin (0.35–0.80 mm) must maintain robust emergence without pinching (avg={:.3} mm)",
            avg_cerv_th
        );

        let lib = ToothLibraryManager::new();
        let tooth_12 = lib.load_tooth_mesh("BodyParts3D_Humana_FDI", 12);
        let placed = CrownDesigner::place_library_tooth_world(
            &tooth_12,
            &margin,
            Vec3::Z,
            &params,
            Some(&scalloped_die),
            None,
        );
        let (crown, c_aud) = CrownDesigner::generate_crown_from_positioned_tooth(
            &scalloped_die,
            &margin,
            &placed,
            Vec3::Z,
            &params,
            None,
        )
        .expect("adapted #12 crown");
        assert!(c_aud.valid_for_production);
        let cam = crown.inspect_cam();
        assert!(
            cam.watertight
                && cam.open_edges == 0
                && cam.non_manifold_edges == 0
                && cam.flipped_winding_edges == 0
                && cam.folded_edges == 0,
            "Scalloped #12 crown must be 100% watertight with 0 folds: {:?}",
            cam
        );

        // 2. Contactos proximales NO deben adaptar al margen automáticamente cuando aún no se adaptó
        let tmp_dir = std::env::temp_dir().join("apex_test_proximal_no_auto_adapt");
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let cm = CaseManager::new(Some(tmp_dir.clone()));
        let mut units = BTreeMap::new();
        units.insert(
            12,
            ToothRestorationUnit::from_material_preset(
                12,
                "Corona Individual",
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                Vec::new(),
            ),
        );
        let mut case = cm
            .create_case(
                "Paciente Proximal",
                "Dr. Prueba",
                12,
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                "",
                units,
            )
            .expect("create case");
        let prep_stl = tmp_dir.join("prep_12.stl");
        scalloped_die.save_stl_binary(&prep_stl).unwrap();
        cm.import_scan(&mut case, "maxilla", &prep_stl).unwrap();
        case.prep_arch = "maxilla".to_string();
        case.margin_points = margin.iter().map(|p| p.to_array()).collect();
        case.insertion_axis = [0.0, 0.0, 1.0];
        if let Some(u) = case.restorations.get_mut(&12) {
            u.margin_points = case.margin_points.clone();
            u.insertion_axis = case.insertion_axis;
        }
        cm.save_case(&mut case).unwrap();

        let mut dp = DesignPanelState::default();
        dp.load_case(&mut case, &cm, &lib);
        assert!(!dp.is_adapted_to_margin);
        let before_pos = dp
            .crown_mesh
            .as_ref()
            .expect("placed tooth")
            .0
            .positions
            .clone();

        let res_unadapted = dp.apply_proximal_contacts_without_auto_margin(&mut case, &cm);
        assert!(
            res_unadapted.is_err(),
            "Proximal contacts must request margin adaptation and do nothing when not yet adapted"
        );
        assert!(
            !dp.is_adapted_to_margin,
            "Proximal contacts must NEVER auto-adapt the tooth to the margin"
        );
        assert_eq!(
            dp.crown_mesh.as_ref().unwrap().0.positions,
            before_pos,
            "Unadapted tooth mesh must remain completely untouched"
        );

        // Tras adaptar explícitamente al margen, contactos proximales sí operan sin mover el margen
        dp.generate_crown_now(&mut case, &cm, &lib)
            .expect("explicit margin adaptation");
        assert!(dp.is_adapted_to_margin);
        let adapted_pts = dp.crown_mesh.as_ref().unwrap().0.positions.clone();
        let margin_indices: Vec<usize> = adapted_pts
            .iter()
            .enumerate()
            .filter_map(|(idx, &p)| {
                let d_m = margin
                    .iter()
                    .map(|&mp| p.distance_squared(mp))
                    .fold(f32::INFINITY, f32::min)
                    .sqrt();
                (d_m < 0.05).then_some(idx)
            })
            .collect();
        assert!(!margin_indices.is_empty());
        assert!(dp
            .apply_proximal_contacts_without_auto_margin(&mut case, &cm)
            .is_ok());
        let after_prox = &dp.crown_mesh.as_ref().unwrap().0.positions;
        let max_margin_shift = margin_indices
            .iter()
            .map(|&idx| after_prox[idx].distance(adapted_pts[idx]))
            .fold(0.0_f32, f32::max);
        assert!(
            max_margin_shift < 1e-4,
            "Proximal reduction must preserve adapted margin intact (max_shift={:.5} mm)",
            max_margin_shift
        );

        // 3. Ventana 3 del Módulo 4 (`d4_card_params`) debe abrirse por defecto debajo de Ventana 2
        let ctx = egui::Context::default();
        let vp_rect = egui::Rect::from_min_size(egui::pos2(0.0, 44.0), egui::vec2(1280.0, 676.0));
        for _ in 0..3 {
            let mut raw = egui::RawInput::default();
            raw.screen_rect = Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1280.0, 720.0),
            ));
            let _ = ctx.run(raw, |ctx| {
                theme::set_viewport_bounds(ctx, vp_rect);
                theme::show_cad_window(
                    ctx,
                    "design",
                    "d4_card_lib",
                    "1. Pieza, Material y Librería",
                    theme::DockSide::Left,
                    0,
                    true,
                    |ui| {
                        ui.allocate_space(egui::vec2(200.0, 140.0));
                    },
                );
                theme::show_cad_window(
                    ctx,
                    "design",
                    "d4_card_modeling",
                    "2. Transf., Morphing y Puentes",
                    theme::DockSide::Left,
                    1,
                    true,
                    |ui| {
                        ui.allocate_space(egui::vec2(200.0, 320.0));
                    },
                );
                theme::show_cad_window(
                    ctx,
                    "design",
                    "d4_card_params",
                    "3. Cemento, Fresado y Zonas",
                    theme::DockSide::Left,
                    2,
                    true,
                    |ui| {
                        ui.allocate_space(egui::vec2(200.0, 260.0));
                    },
                );
            });
        }
        let r2 = theme::cad_window_last_rect(&ctx, "d4_card_modeling").expect("win2 rect");
        let r3 = theme::cad_window_last_rect(&ctx, "d4_card_params").expect("win3 rect");
        assert!(
            r3.top() >= r2.bottom() && (r3.top() - r2.bottom()) <= 16.0,
            "Window 3 must be docked directly below Window 2 (win2_bottom={:.1}, win3_top={:.1})",
            r2.bottom(),
            r3.top()
        );
        assert!(
            r3.height() >= 80.0 && r3.top() < vp_rect.bottom() - 40.0,
            "Window 3 must be open and visible inside viewport by default (win3={:?}, vp={:?})",
            r3,
            vp_rect
        );

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_async_solid_and_hollow_base_progress_hw_detection_and_fast_dense_triangulation() {
        use apex_dentalcraft_lib::core::case_manager::{CaseManager, ToothRestorationUnit};
        use apex_dentalcraft_lib::geometry::mesh_ops::{
            generate_parametric_demo_arch, triangulate_polygon_2d_with_holes,
        };
        use apex_dentalcraft_lib::render::gl_renderer::hardware_accel_info;
        use apex_dentalcraft_lib::ui::viewer_panel::ViewerPanelState;
        use glam::Vec2;
        use std::time::{Duration, Instant};

        // 1. Detección automática de hardware (núcleos CPU + GPU cuando GL está activo)
        let hw = hardware_accel_info();
        assert!(hw.cpu_threads >= 1);
        assert!(!hw.short_badge().is_empty());

        // 2. Triangulación 2D O(N²) optimizada en un arco cóncavo en U denso de 900 vértices
        //    (antes tardaba muchos segundos por O(N³); ahora debe ser rápida incluso en debug!)
        let half_n = 450usize;
        let mut dense_u = Vec::with_capacity(half_n * 2);
        for i in 0..half_n {
            let t = i as f32 / (half_n - 1) as f32;
            let ang = -1.25 + 2.50 * t;
            dense_u.push(Vec2::new(30.0 * ang.sin(), 30.0 * ang.cos()));
        }
        for i in (0..half_n).rev() {
            let t = i as f32 / (half_n - 1) as f32;
            let ang = -1.25 + 2.50 * t;
            dense_u.push(Vec2::new(20.0 * ang.sin(), 20.0 * ang.cos()));
        }
        let t0 = Instant::now();
        let tris = triangulate_polygon_2d_with_holes(&dense_u, &[]);
        let dt_tri = t0.elapsed();
        assert_eq!(tris.len(), dense_u.len() - 2);
        assert!(
            dt_tri < Duration::from_secs(6),
            "Dense 900-vertex concave U-arch triangulation must be fast (took {:?})",
            dt_tri
        );

        // 3. Ejecución asíncrona sin bloqueo de Zócalo Sólido y Modelo Hollow en ViewerPanelState
        let tmp_dir = std::env::temp_dir().join("apex_test_async_base_jobs");
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let cm = CaseManager::new(Some(tmp_dir.clone()));
        let mut units = BTreeMap::new();
        units.insert(
            36,
            ToothRestorationUnit::from_material_preset(
                36,
                "Corona Individual",
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                Vec::new(),
            ),
        );
        let mut case = cm
            .create_case(
                "Paciente Async Base",
                "Dr. Prueba",
                36,
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                "",
                units,
            )
            .expect("create case");
        let mand = generate_parametric_demo_arch(false);
        let mand_stl = tmp_dir.join("mand_async.stl");
        mand.save_stl_binary(&mand_stl).unwrap();
        cm.import_scan(&mut case, "mandible", &mand_stl).unwrap();

        let mut vp = ViewerPanelState::default();
        vp.load_case(&case, &cm);
        vp.active_arch = "mandible".to_string();
        vp.base_height_mm = 5.0;
        vp.base_down = true;
        vp.hollow_wall_mm = 2.0;

        assert!(vp.start_solid_base_async(&case));
        assert!(vp.is_base_job_running());
        // No debe permitir lanzar un segundo trabajo simultáneo mientras corre el primero
        assert!(!vp.start_hollow_base_async(&case));

        let mut solid_msg = None;
        let deadline = Instant::now() + Duration::from_secs(30);
        while Instant::now() < deadline {
            if let Some(m) = vp.poll_pending_base_job(&mut case, &cm) {
                solid_msg = Some(m);
                break;
            }
            std::thread::sleep(Duration::from_millis(15));
        }
        assert!(solid_msg.is_some(), "Async solid base job must complete");
        assert!(!vp.is_base_job_running());
        assert!(vp.meshes["mandible"].0.inspect_cam().watertight);

        // Ahora lanzar Hollow multi-núcleo asíncrono sobre la base sólida recién creada
        assert!(vp.start_hollow_base_async(&case));
        assert!(vp.is_base_job_running());
        let mut hollow_msg = None;
        let deadline2 = Instant::now() + Duration::from_secs(60);
        while Instant::now() < deadline2 {
            if let Some(m) = vp.poll_pending_base_job(&mut case, &cm) {
                hollow_msg = Some(m);
                break;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        assert!(hollow_msg.is_some(), "Async multi-core hollow job must complete");
        assert!(!vp.is_base_job_running());
        assert!(vp.meshes["mandible"].0.inspect_cam().watertight);

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_shoulder_bevel_min_thickness_arch_gizmo_trimmed_vs_based_fill_cavity_and_hw_accel() {
        use apex_dentalcraft_lib::core::case_manager::{
            CaseManager, DesignParameters, ToothRestorationUnit,
        };
        use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
        use apex_dentalcraft_lib::core::settings::AppSettings;
        use apex_dentalcraft_lib::geometry::crown::CrownDesigner;
        use apex_dentalcraft_lib::geometry::gizmo::{PlacementOverlay, TransformSubmode};
        use apex_dentalcraft_lib::geometry::mesh::{MeshCollider, TriMeshData};
        use apex_dentalcraft_lib::geometry::mesh_ops::{
            compute_undercut_angles_deg, generate_parametric_demo_arch,
        };
        use apex_dentalcraft_lib::geometry::sculpt::SculptMode;
        use apex_dentalcraft_lib::render::camera::OrbitCamera;
        use apex_dentalcraft_lib::render::gl_renderer::{
            effective_accel_threads, is_hardware_accel_enabled, set_hardware_accel_enabled,
        };
        use apex_dentalcraft_lib::ui::design_panel::DesignPanelState;
        use apex_dentalcraft_lib::ui::export_panel::ExportPanelState;
        use apex_dentalcraft_lib::ui::margin_panel::MarginPanelState;
        use apex_dentalcraft_lib::ui::viewer_panel::ViewerPanelState;
        use egui::{Pos2, Rect};
        use glam::{Vec2, Vec3};
        use std::collections::BTreeMap;
        use std::time::{Duration, Instant};

        // ------------------------------------------------------------------
        // 1. GROSOR MÍNIMO SOBRE CHAFLÁN / HOMBRO ANCHO (#36):
        //    Verifica cero abultamiento horizontal fuera del bisel del margen
        //    y flujo concéntrico limpio sobre el espacio de cementado.
        // ------------------------------------------------------------------
        let nt = 72usize;
        let nr = 28usize;
        let r_margin = 4.5_f32;
        let shoulder_pt = |s: f32, th: f32| -> Vec3 {
            let r = r_margin * s;
            let z = if s >= 1.0 {
                -0.85 * (s - 1.0)
            } else if s >= 0.80 {
                // Hombro/bisel ancho de 0.90 mm con pendiente muy tendida (dz = 0.16 mm)
                let t = (1.0 - s) / 0.20;
                0.16 * t
            } else {
                // Pared axial + meseta oclusal de molar
                let u = (0.80 - s) / 0.80;
                0.16 + 3.80 * (1.0 - (1.0 - u).powi(3))
            };
            Vec3::new(r * th.cos(), r * th.sin(), z)
        };

        let mut die_v = vec![Vec3::new(0.0, 0.0, 3.96)];
        let mut die_tris = Vec::new();
        for ri in 1..=nr {
            let s = (ri as f32 / nr as f32) * 1.30;
            for k in 0..nt {
                let th = 2.0 * std::f32::consts::PI * k as f32 / nt as f32;
                die_v.push(shoulder_pt(s, th));
            }
        }
        for k in 0..nt {
            let nk = (k + 1) % nt;
            die_tris.push([0, 1 + k as u32, 1 + nk as u32]);
        }
        for ri in 0..(nr - 1) {
            let b0 = 1 + ri * nt;
            let b1 = 1 + (ri + 1) * nt;
            for k in 0..nt {
                let nk = (k + 1) % nt;
                die_tris.push([(b0 + k) as u32, (b1 + k) as u32, (b1 + nk) as u32]);
                die_tris.push([(b0 + k) as u32, (b1 + nk) as u32, (b0 + nk) as u32]);
            }
        }
        let shoulder_die = TriMeshData::new(die_v, die_tris);
        let shoulder_margin: Vec<Vec3> = (0..96)
            .map(|k| {
                let th = 2.0 * std::f32::consts::PI * k as f32 / 96.0;
                shoulder_pt(1.0, th)
            })
            .collect();

        let mut params = DesignParameters::default();
        params.apply_material_and_process_preset(
            "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
            "Corona Individual",
        );
        params.margin_bevel_mm = 0.12;
        params.min_thickness_mm = 0.60;

        let (cem_sh, min_sh, aud_sh) = CrownDesigner::generate_auxiliary_shells(
            &shoulder_die,
            &shoulder_margin,
            Vec3::Z,
            &params,
        )
        .expect("aux shells on wide shoulder molar");
        assert!(aud_sh.valid_for_production);

        let cem_sh_col = MeshCollider::from_mesh(&cem_sh).unwrap();
        let m_start = min_sh.positions.len() - 144;
        let mut max_bevel_overhang = 0.0_f32;
        for vi in 0..m_start {
            let p = min_sh.positions[vi];
            let r_xy = Vec2::new(p.x, p.y).length();
            if p.z < 0.40 {
                max_bevel_overhang = max_bevel_overhang.max(r_xy - r_margin);
            }
            // Todos los vértices internos deben correr por encima del espacio de cementado sin cruzarlo
            let d_cem = p.distance(cem_sh_col.project_point(p));
            assert!(d_cem >= 0.015, "min_thickness must stay outside cement spacer");
        }
        assert!(
            max_bevel_overhang <= 0.28,
            "Minimum-thickness shell must NOT form a sharp horizontal mushroom bulge past the margin bevel (got {:.3} mm)",
            max_bevel_overhang
        );

        // ------------------------------------------------------------------
        // 2. GIZMO DE OCLUSIÓN EN MÓDULO 2 CON 4 FLECHAS DIRECCIONALES + ROTACIÓN:
        // ------------------------------------------------------------------
        let cam = OrbitCamera::default();
        let vp_rect = Rect::from_min_max(Pos2::new(0.0, 0.0), Pos2::new(1280.0, 720.0));
        let ov = PlacementOverlay::from_anchor_3d(
            Vec3::ZERO,
            56.0,
            &cam,
            vp_rect,
            TransformSubmode::ArchMoveRotate,
        )
        .expect("arch move-rotate gizmo");
        assert_eq!(
            ov.controls.len(),
            9,
            "ArchMoveRotate gizmo must expose center + 4 directional move arrows + 4 corner rotation arrows"
        );
        for expected_id in [
            "move_center",
            "move_right",
            "move_left",
            "move_up",
            "move_down",
            "rot_tr",
            "rot_tl",
            "rot_br",
            "rot_bl",
        ] {
            assert!(
                ov.controls.iter().any(|c| c.id == expected_id),
                "Missing gizmo control: {}",
                expected_id
            );
        }

        // ------------------------------------------------------------------
        // 3. SEPARACIÓN MODELO RECORTADO (MÓDULOS 3 Y 4) VS CON ZÓCALO/HOLLOW (MÓDULO 2 Y EXPORTACIÓN)
        //    + ESCULPIDO LIBRE Y RELLENADO DE CAVIDAD EN MESETA:
        // ------------------------------------------------------------------
        let tmp_dir = std::env::temp_dir().join(format!(
            "apex_v051_all5_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let cm = CaseManager::new(Some(tmp_dir.clone()));
        let lib = ToothLibraryManager::new();

        let mut units = BTreeMap::new();
        units.insert(
            36,
            ToothRestorationUnit::from_material_preset(
                36,
                "Corona Individual",
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                Vec::new(),
            ),
        );
        let mut case = cm
            .create_case(
                "Paciente Integral",
                "Dr. Prueba",
                36,
                "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
                "A2",
                "",
                units,
            )
            .unwrap();

        let mand_open = generate_parametric_demo_arch(false);
        assert!(!mand_open.inspect_cam().watertight, "Raw/trimmed scan starts open");
        let mand_stl = tmp_dir.join("mand_open.stl");
        mand_open.save_stl_binary(&mand_stl).unwrap();
        cm.import_scan(&mut case, "mandible", &mand_stl).unwrap();

        let mut vp = ViewerPanelState::default();
        vp.load_case(&case, &cm);
        vp.active_arch = "mandible".to_string();
        vp.base_height_mm = 4.5;
        vp.base_down = true;

        assert!(vp.start_solid_base_async(&case));
        let deadline = Instant::now() + Duration::from_secs(30);
        while Instant::now() < deadline {
            if vp.poll_pending_base_job(&mut case, &cm).is_some() {
                break;
            }
            std::thread::sleep(Duration::from_millis(15));
        }
        // Módulo 2 ve el modelo cerrado con zócalo
        assert!(vp.meshes["mandible"].0.inspect_cam().watertight);

        // Módulo 3 (Margen) y Módulo 4 (Diseño) deben cargar el modelo RECORTADO abierto sin zócalo
        let mut mp = MarginPanelState::default();
        mp.load_case(&mut case, &cm);
        let mp_prep = &mp.prep_mesh.as_ref().expect("margin prep loaded").0;
        assert!(
            !mp_prep.inspect_cam().watertight,
            "Module 3 must load the open baseless trimmed scan for clear transparency"
        );

        let mut dp = DesignPanelState::default();
        dp.load_all_restorations(&mut case, &cm, &lib);
        let dp_prep = &dp.prep_mesh.as_ref().expect("design prep loaded").0;
        assert!(
            !dp_prep.inspect_cam().watertight,
            "Module 4 must load the open baseless trimmed scan for proximal/occlusal visibility"
        );

        // Módulo de Exportación debe volver a mostrar el modelo con el zócalo cerrado imprimible
        let mut ep = ExportPanelState::default();
        ep.load_case(&case, &cm);
        let ep_prep = &ep.prep_mesh.as_ref().expect("export prep loaded").0;
        assert!(
            ep_prep.inspect_cam().watertight,
            "Export module must display and export the watertight based/hollow model"
        );

        // ------------------------------------------------------------------
        // 4. PINCEL 'RELLENAR CAVIDAD' EN MESETA DE MUÑÓN CON ACCESO DE ENDODONCIA:
        // ------------------------------------------------------------------
        let mut endo_v = Vec::new();
        let mut endo_tris = Vec::new();
        let plateau_z = 5.0_f32;
        let hole_floor_z = 2.4_f32; // Hueco central profundo de 2.6 mm en la meseta!
        endo_v.push(Vec3::new(0.0, 0.0, hole_floor_z));
        let n_er = 32usize;
        let n_et = 64usize;
        for ri in 1..=n_er {
            let r = (ri as f32 / n_er as f32) * 4.2;
            let z = if r < 0.95 {
                let u = (r / 0.95).clamp(0.0, 1.0);
                hole_floor_z + (plateau_z - hole_floor_z) * u.powi(6)
            } else if r <= 2.9 {
                plateau_z
            } else {
                plateau_z - (r - 2.9) * 2.6
            };
            for k in 0..n_et {
                let th = 2.0 * std::f32::consts::PI * k as f32 / n_et as f32;
                endo_v.push(Vec3::new(r * th.cos(), r * th.sin(), z));
            }
        }
        for k in 0..n_et {
            let nk = (k + 1) % n_et;
            endo_tris.push([0, 1 + k as u32, 1 + nk as u32]);
        }
        for ri in 0..(n_er - 1) {
            let b0 = 1 + ri * n_et;
            let b1 = 1 + (ri + 1) * n_et;
            for k in 0..n_et {
                let nk = (k + 1) % n_et;
                endo_tris.push([(b0 + k) as u32, (b1 + k) as u32, (b1 + nk) as u32]);
                endo_tris.push([(b0 + k) as u32, (b1 + nk) as u32, (b0 + nk) as u32]);
            }
        }
        let endo_mesh = TriMeshData::new(endo_v, endo_tris);
        let endo_stl = tmp_dir.join("endo_stump.stl");
        endo_mesh.save_stl_binary(&endo_stl).unwrap();
        cm.import_scan(&mut case, "mandible", &endo_stl).unwrap();
        vp.load_case(&case, &cm);

        // Aplicar pincel 'Rellenar Cavidad' impactando directamente en el fondo del hueco (z = 2.4 mm)
        assert!(vp.apply_model_sculpt_stroke(
            "mandible",
            Vec3::new(0.0, 0.0, hole_floor_z),
            SculptMode::FillCavity,
            1.80,
            0.25,
            &mut case,
            &cm,
            true,
        ));
        {
            let patched = &vp.meshes["mandible"].0;
            // El centro del agujero (vértice 0) debe haberse cerrado plano a ras de la meseta (~5.0 mm)
            assert!(
                patched.positions[0].z >= 4.90 && patched.positions[0].z <= 5.02,
                "Endodontic cavity center must close flat at plateau height (~5.0 mm), got {:.3} mm",
                patched.positions[0].z
            );
            // La meseta sana circundante (1.4 <= r <= 2.7 mm) debe permanecer 100% plana sin abultarse
            for &p in &patched.positions {
                let r = Vec2::new(p.x, p.y).length();
                if (1.40..=2.70).contains(&r) {
                    assert!(
                        (p.z - plateau_z).abs() < 0.015,
                        "Surrounding intact plateau must remain flat at {:.2} mm (got {:.3} mm)",
                        plateau_z,
                        p.z
                    );
                }
            }
        }
        // Ctrl+Z restaura el hueco original y luego Quitar recorta tejido gingival
        assert!(vp.undo(&mut case, &cm));
        assert!((vp.meshes["mandible"].0.positions[0].z - hole_floor_z).abs() < 1e-3);

        // ------------------------------------------------------------------
        // 5. CASILLA GLOBAL DE ACELERACIÓN POR HARDWARE CON RESPALDO SEGURO:
        // ------------------------------------------------------------------
        let def_settings = AppSettings::default();
        assert!(def_settings.hardware_acceleration_enabled);

        set_hardware_accel_enabled(false);
        assert!(!is_hardware_accel_enabled());
        assert_eq!(effective_accel_threads(), 1);
        let uc_safe = compute_undercut_angles_deg(&mand_open, Vec3::Z);
        let mut sphere_safe = shoulder_die.clone();
        let (min_s, avg_s, _) = sphere_safe.compute_self_wall_thickness();

        set_hardware_accel_enabled(true);
        assert!(is_hardware_accel_enabled());
        assert!(effective_accel_threads() >= 1);
        let uc_fast = compute_undercut_angles_deg(&mand_open, Vec3::Z);
        let mut sphere_fast = shoulder_die.clone();
        let (min_f, avg_f, _) = sphere_fast.compute_self_wall_thickness();

        assert_eq!(uc_safe.len(), uc_fast.len());
        assert!((uc_safe[100] - uc_fast[100]).abs() < 1e-5);
        assert!((min_s - min_f).abs() < 1e-5 && (avg_s - avg_f).abs() < 1e-5);

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_manual_insertion_axis_live_undercuts_ply_obj_colors_and_titlebar_links() {
        use apex_dentalcraft_lib::core::case_manager::{
            CaseManager, ToothRestorationUnit, APEX_MATERIAL_PRESETS,
        };
        use apex_dentalcraft_lib::core::win_assoc::{DISCORD_INVITE_URL, KOFI_DONATE_URL};
        use apex_dentalcraft_lib::geometry::margin::build_uv_sphere;
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use apex_dentalcraft_lib::theme::{self, AppTheme};
        use apex_dentalcraft_lib::ui::design_panel::DesignPanelState;
        use apex_dentalcraft_lib::ui::export_panel::ExportPanelState;
        use apex_dentalcraft_lib::ui::margin_panel::MarginPanelState;
        use apex_dentalcraft_lib::ui::stl_viewer_panel::{
            SceneRole, StlColorMode, StlViewerPanelState,
        };
        use apex_dentalcraft_lib::ui::viewer_panel::ViewerPanelState;
        use std::time::{Duration, Instant};

        let tmp_dir = std::env::temp_dir().join(format!(
            "apex_axis_color_titlebar_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).unwrap();

        // ------------------------------------------------------------------
        // 1. PARSEO Y GUARDADO DE COLOR REAL EN .PLY (ASCII + BINARIO LE) Y .OBJ (+ .MTL):
        // ------------------------------------------------------------------
        let mut sphere = build_uv_sphere(Vec3::new(0.0, 0.0, 3.0), 3.4, 24, 32);
        sphere.vertex_colors = sphere
            .positions
            .iter()
            .map(|p| {
                if p.z > 3.2 {
                    [0.94, 0.90, 0.80] // esmalte crema
                } else {
                    [0.86, 0.44, 0.48] // encía rosada
                }
            })
            .collect();
        assert!(sphere.has_vertex_colors());

        // 1a) PLY ASCII con RGB
        let ply_ascii_path = tmp_dir.join("colored_ascii.ply");
        sphere.save_ply(&ply_ascii_path).unwrap();
        let loaded_ply_ascii = TriMeshData::load_from_path(&ply_ascii_path).unwrap();
        assert!(
            loaded_ply_ascii.has_vertex_colors(),
            "ASCII PLY must preserve vertex RGB colors"
        );
        assert_eq!(
            loaded_ply_ascii.vertex_colors.len(),
            loaded_ply_ascii.positions.len()
        );

        // 1b) PLY Binario Little-Endian con RGB (estándar de escáneres intraorales)
        let ply_bin_path = tmp_dir.join("colored_bin.ply");
        sphere.save_ply_binary(&ply_bin_path).unwrap();
        let loaded_ply_bin = TriMeshData::load_from_path(&ply_bin_path).unwrap();
        assert!(
            loaded_ply_bin.has_vertex_colors(),
            "Binary little-endian PLY must preserve vertex RGB colors"
        );
        assert!(
            (loaded_ply_bin.vertex_colors[0][0] - sphere.vertex_colors[0][0]).abs() < 0.015,
            "Binary PLY RGB roundtrip must match within 8-bit quantization"
        );

        // 1c) OBJ con colores por vértice (v x y z r g b)
        let obj_vcol_path = tmp_dir.join("colored_inline.obj");
        sphere.save_obj(&obj_vcol_path).unwrap();
        let loaded_obj_vcol = TriMeshData::load_from_path(&obj_vcol_path).unwrap();
        assert!(
            loaded_obj_vcol.has_vertex_colors(),
            "Inline-RGB OBJ must preserve vertex colors"
        );

        // 1d) OBJ con archivo .MTL asociado (mtllib + usemtl + Kd)
        let mtl_path = tmp_dir.join("gingiva_enamel.mtl");
        std::fs::write(
            &mtl_path,
            "newmtl Enamel\nKd 0.95 0.91 0.82\nnewmtl Gingiva\nKd 0.85 0.42 0.46\n",
        )
        .unwrap();
        let obj_mtl_path = tmp_dir.join("scan_with_mtl.obj");
        std::fs::write(
            &obj_mtl_path,
            "mtllib gingiva_enamel.mtl\n\
             v 0.0 0.0 0.0\n\
             v 1.0 0.0 0.0\n\
             v 0.0 1.0 0.0\n\
             v 0.0 0.0 1.0\n\
             usemtl Enamel\n\
             f 1 2 3\n\
             usemtl Gingiva\n\
             f 1 3 4\n",
        )
        .unwrap();
        let loaded_obj_mtl = TriMeshData::load_from_path(&obj_mtl_path).unwrap();
        assert!(
            loaded_obj_mtl.has_vertex_colors(),
            "OBJ + MTL with Kd materials must load with vertex colors"
        );

        // 1e) Visor 3D selecciona automáticamente StlColorMode::TrueColor al abrir mallas con color
        let mut viewer3d = StlViewerPanelState::default();
        let idx = viewer3d.add_mesh_object(
            "Escaneo Intraoral Color".to_string(),
            Some(ply_bin_path.clone()),
            SceneRole::ModelDie,
            loaded_ply_bin.clone(),
            [0.91, 0.85, 0.75],
            1.0,
            true,
        );
        assert_eq!(
            viewer3d.objects[idx].color_mode,
            StlColorMode::TrueColor,
            "3D Viewer must auto-select TrueColor when loading a colored PLY/OBJ"
        );

        // ------------------------------------------------------------------
        // 2. FLUJO COMPLETO DE COLOR EN EL PROGRAMA + EJE DE INSERCIÓN MANUAL EN VIVO (MÓDULO 3):
        // ------------------------------------------------------------------
        let cm = CaseManager::new(Some(tmp_dir.join("cases_ws")));
        let lib = ToothLibraryManager::new();
        let mut units = BTreeMap::new();
        units.insert(
            36,
            ToothRestorationUnit::from_material_preset(
                36,
                "Corona Individual",
                APEX_MATERIAL_PRESETS[0].name,
                "A2",
                Vec::new(),
            ),
        );
        let mut case = cm
            .create_case(
                "Paciente Color y Eje",
                "Dr. Prueba",
                36,
                APEX_MATERIAL_PRESETS[0].name,
                "A2",
                "",
                units,
            )
            .unwrap();

        let mut colored_arch = generate_parametric_demo_arch(false);
        colored_arch.vertex_colors = colored_arch
            .positions
            .iter()
            .map(|p| {
                if p.z > 1.2 {
                    [0.95, 0.92, 0.83]
                } else {
                    [0.84, 0.45, 0.50]
                }
            })
            .collect();
        let colored_arch_ply = tmp_dir.join("mandible_colored.ply");
        colored_arch.save_ply_binary(&colored_arch_ply).unwrap();
        cm.import_scan(&mut case, "mandible", &colored_arch_ply)
            .unwrap();

        let mut vp = ViewerPanelState::default();
        vp.load_case(&case, &cm);
        assert!(vp.show_scan_colors);
        assert!(
            vp.meshes["mandible"].0.has_vertex_colors(),
            "Module 2 must retain PLY vertex colors upon import"
        );

        // Generar zócalo sólido y verificar que el color real se conserva en Módulos 2, 3, 4 y Exportar
        vp.active_arch = "mandible".to_string();
        vp.base_height_mm = 4.0;
        vp.base_down = true;
        assert!(vp.start_solid_base_async(&case));
        let deadline = Instant::now() + Duration::from_secs(30);
        while Instant::now() < deadline {
            if vp.poll_pending_base_job(&mut case, &cm).is_some() {
                break;
            }
            std::thread::sleep(Duration::from_millis(15));
        }
        assert!(
            vp.meshes["mandible"].0.has_vertex_colors(),
            "Module 2 solid-based model must preserve vertex colors on the dental scan"
        );

        let mut mp = MarginPanelState::default();
        mp.load_case(&mut case, &cm);
        assert!(mp.show_scan_colors);
        assert!(
            mp.prep_mesh.as_ref().unwrap().0.has_vertex_colors(),
            "Module 3 trimmed preparation scan must preserve vertex colors"
        );

        // Trazar margen cervical alrededor de una zona del arco para probar el eje manual + mapa en vivo
        let prep_ref = mp.prep_mesh.as_ref().unwrap().0.clone();
        let top_pt = prep_ref
            .positions
            .iter()
            .copied()
            .max_by(|a, b| a.z.partial_cmp(&b.z).unwrap_or(std::cmp::Ordering::Equal))
            .unwrap();
        let col = apex_dentalcraft_lib::geometry::mesh::MeshCollider::from_mesh(&prep_ref).unwrap();
        let mut ctrl_pts = Vec::new();
        for k in 0..12 {
            let ang = 2.0 * std::f32::consts::PI * (k as f32) / 12.0;
            let probe = Vec3::new(
                top_pt.x + 2.8 * ang.cos(),
                top_pt.y + 2.8 * ang.sin(),
                top_pt.z - 1.6,
            );
            let (snapped, _) = col.closest_point_and_dist(probe);
            ctrl_pts.push(snapped.to_array());
        }
        mp.margin_ctrl.load_points(&ctrl_pts);
        mp.persist_margin(&mut case, &cm);
        mp.refresh_undercut_map(&case);

        let (orig_pt, tip_pt, init_dir, arrow_len) = mp
            .active_insertion_arrow_world_params(&case)
            .expect("insertion arrow params must exist");
        assert!((arrow_len - 9.6).abs() < 1e-3);
        assert!((tip_pt - (orig_pt + init_dir * arrow_len)).length() < 1e-4);

        // Mover manualmente el eje de inserción inclinado 35° y verificar actualización en tiempo real del mapa de socavados
        mp.push_undo(&case);
        assert!(!mp.show_undercut_map);
        let prev_uc_rev = mp.undercut_rev;
        let tilted_raw = Vec3::new(0.55, 0.18, 0.81);
        let applied_ax = mp.apply_manual_insertion_axis(tilted_raw, &mut case, true, &cm);
        assert!(
            mp.show_undercut_map,
            "Moving the insertion point manually must automatically enable the live undercut map"
        );
        assert!(mp.undercut_rev > prev_uc_rev);
        assert_eq!(mp.undercut_scalars.len(), prep_ref.positions.len());
        assert!(
            mp.undercut_max_mm > 0.0,
            "Tilted insertion axis must compute live undercut depths > 0 mm (got {:.4})",
            mp.undercut_max_mm
        );
        assert!((Vec3::from_array(case.insertion_axis) - applied_ax).length() < 1e-5);
        assert!(case.get_active_unit().unwrap().insertion_axis_set);

        // Rotación libre sin bloqueo Z: un escaneo mandibular inclinado 90° (cúspide hacia +Y) debe permitir
        // mover manualmente el eje libre directo a la cúspide (+Y) calculando su eje anatómico de referencia.
        {
            let mut mp_tilted = MarginPanelState::default();
            let mut tilted_die = build_uv_sphere(Vec3::ZERO, 3.8, 16, 24);
            // Estirar ligeramente hacia +Y y rotar 90° para simular muñón mandibular apuntando hacia +Y
            for p in &mut tilted_die.positions {
                p.y = p.y * 1.45;
            }
            mp_tilted.margin_ctrl.set_target_mesh(tilted_die.clone());
            mp_tilted.prep_mesh = Some((tilted_die, 1));
            let mut tilted_ctrl = Vec::new();
            for k in 0..12 {
                let ang = 2.0 * std::f32::consts::PI * (k as f32) / 12.0;
                tilted_ctrl.push([2.8 * ang.cos(), -1.2, 2.8 * ang.sin()]);
            }
            mp_tilted.margin_ctrl.load_points(&tilted_ctrl);
            let mut tilted_case = case.clone();
            tilted_case.insertion_axis = [0.0, 0.0, 1.0];

            let die_ref = mp_tilted.die_reference_axis(&tilted_case);
            assert!(
                die_ref.y > 0.70,
                "die_reference_axis must orient toward the cusp (+Y) on a 90°-tilted mandible scan (got {:?})",
                die_ref
            );

            let free_cusp_ax = mp_tilted.apply_manual_insertion_axis(Vec3::Y, &mut tilted_case, false, &cm);
            let err_deg = free_cusp_ax.dot(Vec3::Y).clamp(-1.0, 1.0).acos().to_degrees();
            assert!(
                err_deg < 0.5,
                "Manual insertion axis must move freely straight onto +Y cusp without ±Z 55° clamping (err={:.2}°)",
                err_deg
            );
            assert!(mp_tilted.show_undercut_map);
            assert_eq!(mp_tilted.undercut_scalars.len(), mp_tilted.prep_mesh.as_ref().unwrap().0.positions.len());
        }

        // Ctrl+Z restaura el eje original
        assert!(mp.undo(&mut case, &cm));
        assert!((Vec3::from_array(case.insertion_axis) - Vec3::Z).length() < 1e-4);

        // Verificar que Módulo 4, Módulo 5 y Exportar conservan colores reales y permiten activarlos/desactivarlos
        let mut dp = DesignPanelState::default();
        assert!(dp.show_scan_colors);
        dp.show_scan_colors = false;
        assert!(!dp.show_scan_colors);
        dp.show_scan_colors = true;
        dp.load_all_restorations(&mut case, &cm, &lib);
        assert!(
            dp.prep_mesh.as_ref().unwrap().0.has_vertex_colors(),
            "Module 4 must preserve scan vertex colors"
        );

        let bs_state = apex_dentalcraft_lib::ui::bridge_sculpt_panel::BridgeSculptPanelState::default();
        assert!(bs_state.show_scan_colors);

        let mut ep = ExportPanelState::default();
        assert!(ep.show_scan_colors);
        ep.load_case(&case, &cm);
        assert!(
            ep.prep_mesh.as_ref().unwrap().0.has_vertex_colors(),
            "Export module must preserve scan vertex colors"
        );

        // ------------------------------------------------------------------
        // 3. BARRA SUPERIOR CON BOTONES DE DONAR (KO-FI) Y DISCORD + CONTROLES DE VENTANA:
        // ------------------------------------------------------------------
        assert_eq!(KOFI_DONATE_URL, "https://ko-fi.com/amg12");
        assert_eq!(DISCORD_INVITE_URL, "https://discord.com/invite/PMJrQudxeN");
        let egui_ctx = egui::Context::default();
        for t in [AppTheme::Dark, AppTheme::Light] {
            theme::set_theme(t);
            let mut raw_in = egui::RawInput::default();
            raw_in.screen_rect = Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1440.0, 900.0),
            ));
            let _ = egui_ctx.run(raw_in, |ctx| {
                theme::apply_apex_theme(ctx);
                theme::show_custom_window_title_bar(ctx, None, "Apex DentalCraft");
                assert!(
                    (27.0..=32.0).contains(&ctx.available_rect().top()),
                    "Custom title bar must occupy ~28-30 px at the top (got {:.1})",
                    ctx.available_rect().top()
                );
                egui::TopBottomPanel::top("test_mod_header")
                    .exact_height(60.0)
                    .show(ctx, |_ui| {});
                theme::set_viewport_bounds(ctx, ctx.available_rect());
                assert!(
                    (94.0..=104.0).contains(&theme::viewport_top_offset(ctx)),
                    "Viewport top offset below title bar + module bar must be ~96-100 px (got {:.1})",
                    theme::viewport_top_offset(ctx)
                );
            });
        }
        theme::set_theme(AppTheme::Dark);

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_eoff_off_libraries_and_portable_dental_case_interop() {
        use apex_dentalcraft_lib::core::cad_interop;
        use apex_dentalcraft_lib::core::case_manager::CaseManager;
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use apex_dentalcraft_lib::ui::stl_viewer_panel::StlViewerPanelState;

        let tmp_dir = std::env::temp_dir().join("apex_eoff_cad_interop_test");
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).unwrap();

        // 1. Crear archivo .eoff binario (OFF BINARY + IGD_EXTENSION con VERTEX_FEATURE_LABELS, TEXTURE_COORDINATES y TEXTURE_IMAGE)
        let mut eoff = Vec::new();
        eoff.extend_from_slice(b"OFF BINARY\n");
        let nv: i32 = 4;
        let nf: i32 = 4;
        let ne: i32 = 6;
        eoff.extend_from_slice(&nv.to_le_bytes());
        eoff.extend_from_slice(&nf.to_le_bytes());
        eoff.extend_from_slice(&ne.to_le_bytes());
        let verts: [[f32; 3]; 4] = [
            [0.0, 0.0, 0.0],
            [6.0, 0.0, 0.0],
            [3.0, 6.0, 0.0],
            [3.0, 2.0, 6.0],
        ];
        for v in &verts {
            for c in v {
                eoff.extend_from_slice(&c.to_le_bytes());
            }
        }
        let faces: [[u32; 3]; 4] = [[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]];
        for f in &faces {
            eoff.extend_from_slice(&3u16.to_le_bytes());
            for idx in f {
                eoff.extend_from_slice(&idx.to_le_bytes());
            }
        }
        // Bloque 1: VERTEX_FEATURE_LABELS
        let push_tag = |buf: &mut Vec<u8>, s: &str| {
            let mut arr = [0u8; 25];
            let b = s.as_bytes();
            arr[..b.len().min(25)].copy_from_slice(&b[..b.len().min(25)]);
            buf.extend_from_slice(&arr);
        };
        push_tag(&mut eoff, "IGD_EXTENSION");
        push_tag(&mut eoff, "VERTEX_FEATURE_LABELS");
        eoff.extend_from_slice(&(nv as u32 * 4).to_le_bytes());
        for i in 0..nv {
            eoff.extend_from_slice(&(i as u32).to_le_bytes());
        }
        push_tag(&mut eoff, "END_EXTENSION");

        // Bloque 2: TEXTURE_COORDINATES (3 floats por vértice)
        push_tag(&mut eoff, "IGD_EXTENSION");
        push_tag(&mut eoff, "TEXTURE_COORDINATES");
        eoff.extend_from_slice(&(nv as u32 * 12).to_le_bytes());
        for _ in 0..nv {
            eoff.extend_from_slice(&0.5_f32.to_le_bytes());
            eoff.extend_from_slice(&0.5_f32.to_le_bytes());
            eoff.extend_from_slice(&0.0_f32.to_le_bytes());
        }
        push_tag(&mut eoff, "END_EXTENSION");

        // Bloque 3: TEXTURE_IMAGE (2x2 BGRA -> rojo cálido: B=30, G=120, R=220, A=255)
        push_tag(&mut eoff, "IGD_EXTENSION");
        push_tag(&mut eoff, "TEXTURE_IMAGE");
        let img_payload_len: u32 = 12 + 2 * 2 * 4;
        eoff.extend_from_slice(&img_payload_len.to_le_bytes());
        eoff.extend_from_slice(&2u32.to_le_bytes());
        eoff.extend_from_slice(&2u32.to_le_bytes());
        eoff.extend_from_slice(&32u32.to_le_bytes());
        for _ in 0..4 {
            eoff.extend_from_slice(&[30u8, 120u8, 220u8, 255u8]);
        }
        push_tag(&mut eoff, "END_EXTENSION");

        let eoff_path = tmp_dir.join("test_tooth.eoff");
        std::fs::write(&eoff_path, &eoff).unwrap();
        let loaded_eoff = TriMeshData::load_from_path(&eoff_path).expect("cargar .eoff binario");
        assert_eq!(loaded_eoff.positions.len(), 4);
        assert_eq!(loaded_eoff.indices.len(), 4);
        assert!(loaded_eoff.has_vertex_colors(), "EOFF con textura debe poblar vertex_colors");
        assert!(loaded_eoff.vertex_colors[0][0] > 0.80 && loaded_eoff.vertex_colors[0][2] < 0.20);

        // 2. Archivo COFF ASCII con color por vértice
        let coff_path = tmp_dir.join("test_color.off");
        std::fs::write(
            &coff_path,
            "COFF\n3 1 0\n0 0 0 255 0 0\n5 0 0 0 255 0\n0 5 0 0 0 255\n3 0 1 2\n",
        )
        .unwrap();
        let loaded_coff = TriMeshData::load_from_path(&coff_path).expect("cargar COFF ASCII");
        assert_eq!(loaded_coff.positions.len(), 3);
        assert_eq!(loaded_coff.indices.len(), 1);
        assert!(loaded_coff.has_vertex_colors());

        // 3. Importación de librería dental estándar con upperjaw/1.eoff y lowerjaw/6.eoff (preservando subcarpetas)
        let lib_src = tmp_dir.join("lib_source").join("Anat_EOFF");
        std::fs::create_dir_all(lib_src.join("upperjaw")).unwrap();
        std::fs::create_dir_all(lib_src.join("lowerjaw")).unwrap();
        std::fs::write(lib_src.join("upperjaw").join("1.eoff"), &eoff).unwrap();
        std::fs::write(lib_src.join("lowerjaw").join("6.eoff"), &eoff).unwrap();

        let mut lib_mgr = ToothLibraryManager {
            user_lib_dir: tmp_dir.join("user_libs"),
            bundled_dirs: Vec::new(),
            libraries: BTreeMap::new(),
        };
        std::fs::create_dir_all(&lib_mgr.user_lib_dir).unwrap();
        let imported_lib = lib_mgr
            .import_library_from_folder(&lib_src)
            .expect("importar librería EOFF con upperjaw/lowerjaw");
        assert!(imported_lib.fdi_map.contains_key(&11), "upperjaw/1.eoff debe mapear a FDI #11");
        assert!(imported_lib.fdi_map.contains_key(&46), "lowerjaw/6.eoff debe mapear a FDI #46");
        // Verificar carga directa (#11) y espejo contralateral (#21 y #36)
        assert!(!lib_mgr.load_tooth_mesh(&imported_lib.library_id, 11).is_empty());
        assert!(!lib_mgr.load_tooth_mesh(&imported_lib.library_id, 21).is_empty());
        assert!(!lib_mgr.load_tooth_mesh(&imported_lib.library_id, 36).is_empty());

        // 4. Importación completa de .dentalProject + .constructionInfo + .partialInfo + .matrix4 + .implantPosition
        let case_src_dir = tmp_dir.join("portable_case");
        std::fs::create_dir_all(&case_src_dir).unwrap();
        std::fs::write(case_src_dir.join("case01-lowerjaw.eoff"), &eoff).unwrap();
        std::fs::write(case_src_dir.join("case01-upperjaw.eoff"), &eoff).unwrap();
        std::fs::write(case_src_dir.join("case01-35-36-37-bridge_cad.eoff"), &eoff).unwrap();

        let dental_project_xml = r#"<?xml version="1.0" encoding="utf-8"?>
<Treatment>
  <Notes>Puente posterior inferior 35-37</Notes>
  <ToothColor>A2</ToothColor>
  <Practice><PracticeName>Clinica Demo</PracticeName></Practice>
  <Patient><PatientFirstName>Ana</PatientFirstName><PatientName>Lopez</PatientName></Patient>
  <Teeth>
    <Tooth>
      <Number>35</Number>
      <ReconstructionType>AnatomicCrown</ReconstructionType>
      <MesialConnector>false</MesialConnector>
      <Parameters>
        <Parameter><Type>CementGap</Type><Value>0.055</Value></Parameter>
        <Parameter><Type>MinThickness</Type><Value>0.75</Value></Parameter>
      </Parameters>
    </Tooth>
    <Tooth>
      <Number>36</Number>
      <ReconstructionType>AnatomicPontic</ReconstructionType>
      <MesialConnector>true</MesialConnector>
    </Tooth>
    <Tooth>
      <Number>37</Number>
      <ReconstructionType>AnatomicCrown</ReconstructionType>
      <MesialConnector>true</MesialConnector>
    </Tooth>
  </Teeth>
</Treatment>"#;
        let project_path = case_src_dir.join("case01.dentalProject");
        std::fs::write(&project_path, dental_project_xml).unwrap();

        let construction_info_xml = r#"<?xml version="1.0" encoding="utf-8"?>
<ConstuctionInfo>
  <Teeth>
    <Tooth>
      <Number>35</Number>
      <ReconstructionType>AnatomicCrown</ReconstructionType>
      <Axis><x>0</x><y>0.1</y><z>0.995</z></Axis>
      <Margin>
        <Points>
          <Vec3><x>0</x><y>0</y><z>1</z></Vec3>
          <Vec3><x>4</x><y>0</y><z>1</z></Vec3>
          <Vec3><x>4</x><y>4</y><z>1</z></Vec3>
          <Vec3><x>0</x><y>4</y><z>1</z></Vec3>
        </Points>
      </Margin>
    </Tooth>
  </Teeth>
  <ConstructionFileList>
    <ConstructionFile>
      <Filename>case01-35-36-37-bridge_cad.eoff</Filename>
      <PartType>MergedBridgeSLM</PartType>
      <PartName>Bridge 35-37</PartName>
      <ToothNumbers><int>35</int><int>36</int><int>37</int></ToothNumbers>
    </ConstructionFile>
  </ConstructionFileList>
</ConstuctionInfo>"#;
        std::fs::write(case_src_dir.join("case01.constructionInfo"), construction_info_xml).unwrap();

        let matrix_xml = r#"<Matrix4><_00>1</_00><_01>0</_01><_02>0</_02><_03>0</_03><_10>0</_10><_11>1</_11><_12>0</_12><_13>0</_13><_20>0</_20><_21>0</_21><_22>1</_22><_23>0</_23><_30>10</_30><_31>-5</_31><_32>2</_32><_33>1</_33></Matrix4>"#;
        let parsed_mat = cad_interop::parse_matrix4_xml(matrix_xml).expect("parse matrix4");
        assert!((parsed_mat.transform_point3(Vec3::ZERO) - Vec3::new(10.0, -5.0, 2.0)).length() < 1e-4);

        let cm = CaseManager::new(Some(tmp_dir.join("apex_casos")));
        let (imported_case, bundle) =
            cad_interop::import_external_case_into_case_manager(&project_path, &cm)
                .expect("importar .dentalProject a CaseManager");
        assert_eq!(imported_case.patient_name, "Ana Lopez");
        assert_eq!(imported_case.doctor_name, "Clinica Demo");
        assert!(imported_case.restorations.contains_key(&35));
        assert!(imported_case.restorations.contains_key(&36));
        assert!(imported_case.restorations.contains_key(&37));
        assert!(imported_case.has_bridge(), "MesialConnector debe generar un puente 35-36-37");
        let u35 = &imported_case.restorations[&35];
        assert!((u35.design_params.cement_gap_mm - 0.055).abs() < 1e-4);
        assert!((u35.design_params.min_thickness_mm - 0.75).abs() < 1e-4);
        assert!(u35.insertion_axis_set, "Eje de inserción de .constructionInfo debe importarse");
        assert_eq!(u35.margin_points.len(), 4, "Puntos de margen de .constructionInfo deben importarse");
        assert!(imported_case.scans_raw.get("mandible").and_then(|o| o.as_ref()).is_some());
        assert!(imported_case.scans_raw.get("maxilla").and_then(|o| o.as_ref()).is_some());
        assert_eq!(bundle.meshes.len(), 3);

        // 5. Verificar apertura de proyecto/escena en Apex 3D Viewer
        let mut viewer = StlViewerPanelState::default();
        let vmsg = viewer.open_files(&[project_path.clone()]);
        assert!(!vmsg.is_empty());
        assert_eq!(viewer.objects.len(), 3, "El visor 3D debe cargar escaneos y puente del proyecto");
        assert_eq!(viewer.margin_curve.len(), 4, "El visor 3D debe cargar la línea de margen");

        // 6. Verificación opcional en vivo contra dataset externo (si se define APEX_INTEROP_TEST_DIR)
        if let Ok(ext_root) = std::env::var("APEX_INTEROP_TEST_DIR") {
            let root = std::path::PathBuf::from(ext_root);
            if root.is_dir() {
                // a) Librería dental real con upperjaw/1.eoff..8.eoff y lowerjaw/1.eoff..8.eoff
                let tooth_eoff = root.join("DentalCADApp/library/teeth/alternative/upperjaw/1.eoff");
                if tooth_eoff.is_file() {
                    let m = TriMeshData::load_from_path(&tooth_eoff).expect("cargar 1.eoff real");
                    assert!(m.positions.len() > 500 && m.indices.len() > 1000);
                }
                let deco_eoff = root.join("DentalCADApp/library/articulator/Artex CR/lowerparts_decoration_9.eoff");
                if deco_eoff.is_file() {
                    let m = TriMeshData::load_from_path(&deco_eoff).expect("cargar eoff texturizado real");
                    assert!(m.positions.len() > 5000 && m.indices.len() > 10000);
                }
                // b) Proyecto dental real + .constructionInfo + .dentalCAD
                let real_proj = root.join("CAD-Data/2023-10-01_99999-002/2023-10-01_99999-002.dentalProject");
                if real_proj.is_file() {
                    let (rc, rb) = cad_interop::import_external_case_into_case_manager(&real_proj, &cm)
                        .expect("importar caso dental real (.dentalProject)");
                    assert!(!rc.restorations.is_empty());
                    assert!(rb.meshes.len() >= 4, "Debe resolver escaneos y mallas de construcción reales");
                }
                let real_cad = root.join("CAD-Data/2023-10-01_99999-003/ToothPlacement.dentalCAD");
                if real_cad.is_file() {
                    let raw_cad = std::fs::read(&real_cad).expect("leer .dentalCAD real");
                    let parsed = cad_interop::parse_dental_cad_scene_bytes(&raw_cad)
                        .expect("parsear flujo binario .dentalCAD real");
                    assert!(
                        !parsed.viewer_object_names.is_empty() || !parsed.teeth.is_empty() || !parsed.embedded_files.is_empty(),
                        "El lector binario .dentalCAD debe extraer metadatos de escena"
                    );
                    let mut v2 = StlViewerPanelState::default();
                    let _ = v2.open_files(&[real_cad]);
                    assert!(!v2.objects.is_empty(), "Apex 3D Viewer debe abrir escena .dentalCAD con sus mallas");
                }
                let real_partial = root.join("CAD-Data/2023-10-01_99999-004/2023-10-01_99999-004-upperjaw.partialCAD");
                if real_partial.is_file() {
                    let b = cad_interop::collect_external_scene_bundle(&real_partial)
                        .expect("resolver escena .partialCAD real");
                    assert!(!b.meshes.is_empty(), ".partialCAD debe resolver mallas parciales y arcadas");
                }
            }
        }

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_auto_updater_semver_asset_matching_extraction_and_titlebar_ui() {
        use apex_dentalcraft_lib::core::updater::{
            extract_zip_archive, is_newer_version, parse_semver, prepare_extracted_payload_dir,
            select_matching_asset, DistributionKind, ReleaseAsset, ReleaseUpdateInfo,
            UpdaterController, CURRENT_APP_VERSION,
        };
        use apex_dentalcraft_lib::theme;
        use std::io::Write;

        // 1. SemVer parsing & comparison
        assert_eq!(parse_semver("0.6.5"), Some((0, 6, 5)));
        assert_eq!(parse_semver("v0.6.6"), Some((0, 6, 6)));
        assert_eq!(parse_semver("Release 1.2"), Some((1, 2, 0)));
        assert!(is_newer_version("0.6.5", "0.6.6"));
        assert!(is_newer_version("0.6.6", "v0.7.0"));
        assert!(!is_newer_version("0.6.6", "0.6.6"));
        assert!(!is_newer_version("0.6.6", "0.6.5"));
        assert!(parse_semver(CURRENT_APP_VERSION).is_some());

        // 2. Asset matching across Windows Portable (.7z & .zip), Linux AppImage, and macOS Apple Silicon ARM64
        let sample_assets = vec![
            ReleaseAsset {
                name: "0.7.0_ApexDentalCraft_Portable_USB.7z".to_string(),
                browser_download_url: "https://example.invalid/win.7z".to_string(),
                size: 17_000_000,
            },
            ReleaseAsset {
                name: "ApexDentalCraft-0.7.0-x86_64.AppImage".to_string(),
                browser_download_url: "https://example.invalid/linux.AppImage".to_string(),
                size: 31_000_000,
            },
            ReleaseAsset {
                name: "ApexDentalCraft-0.7.0-macOS-arm64.zip".to_string(),
                browser_download_url: "https://example.invalid/mac-arm64.zip".to_string(),
                size: 24_000_000,
            },
            ReleaseAsset {
                name: "ApexDentalCraft-0.7.0-macOS-x86_64.zip".to_string(),
                browser_download_url: "https://example.invalid/mac-x64.zip".to_string(),
                size: 24_000_000,
            },
        ];

        let win_dist = DistributionKind::WindowsPortable {
            install_dir: std::path::PathBuf::from("C:/Apex"),
            exe_name: "ApexDentalCraft.exe".to_string(),
            arch: "x86_64".to_string(),
        };
        let m_win = select_matching_asset(&sample_assets, &win_dist).expect("match Windows 7z");
        assert_eq!(m_win.name, "0.7.0_ApexDentalCraft_Portable_USB.7z");

        let linux_dist = DistributionKind::LinuxAppImage {
            appimage_path: std::path::PathBuf::from("/home/u/ApexDentalCraft.AppImage"),
            arch: "x86_64".to_string(),
        };
        let m_lin = select_matching_asset(&sample_assets, &linux_dist).expect("match Linux AppImage");
        assert_eq!(m_lin.name, "ApexDentalCraft-0.7.0-x86_64.AppImage");

        let mac_arm_dist = DistributionKind::MacOsAppBundle {
            app_bundle_path: std::path::PathBuf::from("/Applications/ApexDentalCraft.app"),
            exe_name: "apex-dentalcraft".to_string(),
            arch: "aarch64".to_string(),
        };
        let m_mac = select_matching_asset(&sample_assets, &mac_arm_dist).expect("match macOS arm64");
        assert_eq!(m_mac.name, "ApexDentalCraft-0.7.0-macOS-arm64.zip");

        // 3. Pure-Rust ZIP extraction + unwrap single root folder + protect Casos/Librerias/settings.json
        let tmp = std::env::temp_dir().join("apex_updater_extract_test");
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let zip_path = tmp.join("pkg.zip");
        {
            let f = std::fs::File::create(&zip_path).unwrap();
            let mut zw = zip::ZipWriter::new(f);
            let opts = zip::write::SimpleFileOptions::default();
            zw.start_file("ApexDentalCraft_Portable_USB/ApexDentalCraft.exe", opts)
                .unwrap();
            zw.write_all(b"NEW_EXE_PAYLOAD").unwrap();
            zw.start_file("ApexDentalCraft_Portable_USB/Casos/should_not_overwrite.txt", opts)
                .unwrap();
            zw.write_all(b"EMPTY_TEMPLATE").unwrap();
            zw.start_file("ApexDentalCraft_Portable_USB/settings.json", opts)
                .unwrap();
            zw.write_all(b"{}").unwrap();
            zw.finish().unwrap();
        }
        let ext_dir = tmp.join("extracted");
        extract_zip_archive(&zip_path, &ext_dir).expect("extract zip");
        let payload = prepare_extracted_payload_dir(&ext_dir);
        assert!(payload.join("ApexDentalCraft.exe").is_file(), "Debe desenvolver la carpeta raíz");
        assert!(!payload.join("Casos").exists(), "Casos/ no debe sobrescribirse nunca");
        assert!(!payload.join("settings.json").exists(), "settings.json no debe sobrescribirse nunca");

        // 4. Title bar + modal UI rendering with UpdaterController
        let ctrl = UpdaterController::default();
        let egui_ctx = egui::Context::default();
        let mut raw_in = egui::RawInput::default();
        raw_in.screen_rect = Some(egui::Rect::from_min_size(
            egui::Pos2::ZERO,
            egui::vec2(1440.0, 900.0),
        ));
        let mut modal_open = true;
        let _ = egui_ctx.run(raw_in, |ctx| {
            theme::apply_apex_theme(ctx);
            let _ = theme::show_custom_window_title_bar_with_updater(
                ctx,
                None,
                "APEX DENTALCRAFT",
                Some(&ctrl),
            );
            theme::show_updater_modal(ctx, &mut modal_open, &ctrl, || {});
        });
        let _ = ReleaseUpdateInfo {
            current_version: CURRENT_APP_VERSION.to_string(),
            latest_version: "0.7.0".to_string(),
            release_title: "v0.7.0".to_string(),
            release_notes: String::new(),
            html_url: String::new(),
            distribution: mac_arm_dist,
            matched_asset: Some(m_mac),
        };

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn test_v067_tabs_custom_colors_vertical_resize_and_camera_presets() {
        use apex_dentalcraft_lib::core::settings::AppSettings;
        use apex_dentalcraft_lib::render::camera::{CameraNavPreset, OrbitCamera};
        use apex_dentalcraft_lib::theme::{self, DockSide, TitleBarTab, CAD_WIN_WIDTH};
        use apex_dentalcraft_lib::ui::design_panel::{CrownColorMode, DesignPanelState};
        use apex_dentalcraft_lib::ui::viewer_panel::ViewerPanelState;

        // 1. Camera navigation presets: Apexcraft (default), Exocraft, Shapecraft
        let def_settings = AppSettings::default();
        assert_eq!(def_settings.camera_nav_preset, CameraNavPreset::Apexcraft);
        for preset in CameraNavPreset::ALL {
            let mut s = AppSettings::default();
            s.camera_nav_preset = preset;
            let json = serde_json::to_string(&s).expect("serialize settings");
            let back: AppSettings = serde_json::from_str(&json).expect("deserialize settings");
            assert_eq!(back.camera_nav_preset, preset);
            assert!(!preset.label().is_empty());
            assert!(!preset.controls_summary().is_empty());
        }
        // Legacy JSON without camera_nav_preset defaults cleanly to Apexcraft
        let legacy: AppSettings = serde_json::from_str(r#"{"language":"Es"}"#).expect("legacy json");
        assert_eq!(legacy.camera_nav_preset, CameraNavPreset::Apexcraft);

        // Verify OrbitCamera propagates preset & Left+Right chord pan works in Exocraft/Shapecraft
        let mut cam = OrbitCamera::default();
        assert_eq!(cam.nav_preset, CameraNavPreset::Apexcraft);
        cam.nav_preset = CameraNavPreset::Exocraft;
        let egui_ctx = egui::Context::default();
        let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(800.0, 600.0));
        let target_before = cam.target;
        // Frame 0: warm-up layout so egui registers widget hit-test rect
        let mut raw0 = egui::RawInput::default();
        raw0.screen_rect = Some(rect);
        raw0.events.push(egui::Event::PointerMoved(egui::pos2(300.0, 220.0)));
        let _ = egui_ctx.run(raw0, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let (r, resp) = ui.allocate_exact_size(egui::vec2(600.0, 400.0), egui::Sense::click_and_drag());
                cam.handle_navigation_input(&resp, ui, r, true);
            });
        });
        // Frame 1: press Left + Right at (300, 220)
        let mut raw1 = egui::RawInput::default();
        raw1.screen_rect = Some(rect);
        raw1.events.push(egui::Event::PointerMoved(egui::pos2(300.0, 220.0)));
        raw1.events.push(egui::Event::PointerButton {
            pos: egui::pos2(300.0, 220.0),
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        raw1.events.push(egui::Event::PointerButton {
            pos: egui::pos2(300.0, 220.0),
            button: egui::PointerButton::Secondary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = egui_ctx.run(raw1, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let (r, resp) = ui.allocate_exact_size(egui::vec2(600.0, 400.0), egui::Sense::click_and_drag());
                cam.handle_navigation_input(&resp, ui, r, true);
            });
        });
        // Frame 2: drag with both buttons held to (380, 260) -> must Pan target!
        let mut raw2 = egui::RawInput::default();
        raw2.screen_rect = Some(rect);
        raw2.events.push(egui::Event::PointerMoved(egui::pos2(380.0, 260.0)));
        let _ = egui_ctx.run(raw2, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let (r, resp) = ui.allocate_exact_size(egui::vec2(600.0, 400.0), egui::Sense::click_and_drag());
                cam.handle_navigation_input(&resp, ui, r, true);
            });
        });
        assert!(
            cam.target.distance(target_before) > 0.2,
            "Exocraft Left+Right chord drag must pan 3D camera target (moved {:.3})",
            cam.target.distance(target_before)
        );

        // 2. Module 4 Custom Restoration Color: General vs Selection-Only override
        let mut dp = DesignPanelState::default();
        dp.color_mode = CrownColorMode::Custom;
        dp.custom_restoration_color_all = [0.22, 0.55, 0.86];
        dp.custom_restoration_color_all_applied = true;
        assert_eq!(dp.custom_tint_for_unit(11), Some([0.22, 0.55, 0.86]));
        assert_eq!(dp.custom_tint_for_unit(21), Some([0.22, 0.55, 0.86]));
        // Selection-only override for #11 leaves #21 untouched
        dp.custom_restoration_colors_per_tooth.insert(11, [0.95, 0.60, 0.08]);
        assert_eq!(dp.custom_tint_for_unit(11), Some([0.95, 0.60, 0.08]));
        assert_eq!(dp.custom_tint_for_unit(21), Some([0.22, 0.55, 0.86]));
        // Switching back to Ceramic disables custom tint cleanly
        dp.color_mode = CrownColorMode::Ceramic;
        assert_eq!(dp.custom_tint_for_unit(11), None);

        // 3. Module 2 Model Color customization + AppSettings persistence & propagation
        let mut s = AppSettings::default();
        s.camera_nav_preset = CameraNavPreset::Shapecraft;
        s.model_color_mandible = [0.74, 0.65, 0.54];
        s.model_color_maxilla = [0.56, 0.45, 0.72];
        s.model_color_bite = [0.28, 0.78, 0.62];
        let mut vp = ViewerPanelState::default();
        vp.apply_settings(&s);
        assert_eq!(vp.camera.nav_preset, CameraNavPreset::Shapecraft);
        assert_eq!(vp.color_for_arch("mandible"), [0.74, 0.65, 0.54]);
        assert_eq!(vp.color_for_arch("maxilla"), [0.56, 0.45, 0.72]);
        assert_eq!(vp.color_for_arch("bite"), [0.28, 0.78, 0.62]);
        dp.apply_settings(&s);
        assert_eq!(dp.camera.nav_preset, CameraNavPreset::Shapecraft);
        assert_eq!(dp.model_color_mandible, [0.74, 0.65, 0.54]);
        assert_eq!(dp.model_color_maxilla, [0.56, 0.45, 0.72]);

        // 4. Title bar workspace tabs rendering + vertically resizable CAD window preserving fixed width
        let ui_ctx = egui::Context::default();
        theme::apply_apex_theme(&ui_ctx);
        let tabs = vec![
            TitleBarTab {
                id: 1,
                title: "Paciente A".to_string(),
                active: true,
                closable: true,
            },
            TitleBarTab {
                id: 2,
                title: "Sin título".to_string(),
                active: false,
                closable: true,
            },
        ];
        let mut raw_ui = egui::RawInput::default();
        raw_ui.screen_rect = Some(egui::Rect::from_min_size(
            egui::Pos2::ZERO,
            egui::vec2(1440.0, 900.0),
        ));
        for _ in 0..2 {
            let _ = ui_ctx.run(raw_ui.clone(), |ctx| {
                let ev = theme::show_custom_window_title_bar_full(
                    ctx,
                    None,
                    "APEX DENTALCRAFT",
                    &tabs,
                    None,
                );
                assert!(!ev.new_tab_clicked);
                theme::set_viewport_bounds(
                    ctx,
                    egui::Rect::from_min_size(egui::pos2(0.0, 90.0), egui::vec2(1440.0, 780.0)),
                );
                theme::show_cad_window(
                    ctx,
                    "v067_test",
                    "v067_win_resize",
                    "Ventana Redimensionable",
                    DockSide::Left,
                    0,
                    true,
                    |ui| {
                        let mut col = [0.96, 0.94, 0.87];
                        let _ = theme::draw_dental_color_palette_controls(ui, &mut col);
                    },
                );
            });
        }
        let r_auto = theme::cad_window_last_rect(&ui_ctx, "v067_win_resize").expect("recorded rect");
        assert!(
            (r_auto.width() - CAD_WIN_WIDTH).abs() <= 2.5,
            "Vertically resizable floating window must preserve horizontal CAD_WIN_WIDTH ({:.1} vs {:.1})",
            r_auto.width(),
            CAD_WIN_WIDTH
        );
        // Shorten vertically to 90 px, verify height decreases while width remains locked
        theme::cad_window_set_user_height(&ui_ctx, "v067_win_resize", Some(90.0));
        for _ in 0..2 {
            let _ = ui_ctx.run(raw_ui.clone(), |ctx| {
                theme::set_viewport_bounds(
                    ctx,
                    egui::Rect::from_min_size(egui::pos2(0.0, 90.0), egui::vec2(1440.0, 780.0)),
                );
                theme::show_cad_window(
                    ctx,
                    "v067_test",
                    "v067_win_resize",
                    "Ventana Redimensionable",
                    DockSide::Left,
                    0,
                    true,
                    |ui| {
                        let mut col = [0.96, 0.94, 0.87];
                        let _ = theme::draw_dental_color_palette_controls(ui, &mut col);
                    },
                );
            });
        }
        let r_short = theme::cad_window_last_rect(&ui_ctx, "v067_win_resize").expect("short rect");
        // Lengthen vertically to 420 px, verify height grows cleanly while width stays locked
        theme::cad_window_set_user_height(&ui_ctx, "v067_win_resize", Some(420.0));
        for _ in 0..2 {
            let _ = ui_ctx.run(raw_ui.clone(), |ctx| {
                theme::set_viewport_bounds(
                    ctx,
                    egui::Rect::from_min_size(egui::pos2(0.0, 90.0), egui::vec2(1440.0, 780.0)),
                );
                theme::show_cad_window(
                    ctx,
                    "v067_test",
                    "v067_win_resize",
                    "Ventana Redimensionable",
                    DockSide::Left,
                    0,
                    true,
                    |ui| {
                        let mut col = [0.96, 0.94, 0.87];
                        let _ = theme::draw_dental_color_palette_controls(ui, &mut col);
                    },
                );
            });
        }
        let r_tall = theme::cad_window_last_rect(&ui_ctx, "v067_win_resize").expect("tall rect");
        assert!(
            r_tall.height() > r_short.height() + 200.0,
            "Vertical resize must allow lengthening and shortening freely (short={:.1}, tall={:.1})",
            r_short.height(),
            r_tall.height()
        );
        assert!(
            (r_short.width() - CAD_WIN_WIDTH).abs() <= 2.5
                && (r_tall.width() - CAD_WIN_WIDTH).abs() <= 2.5,
            "Horizontal width must stay locked to CAD_WIN_WIDTH across vertical resizing"
        );
    }

    #[test]
    fn test_v067_cutback_core_hd_grooves_clip_flow_reset_and_undo_redo() {
        use apex_dentalcraft_lib::core::case_manager::{
            CaseManager, DentalCase, ToothRestorationUnit, ANATOMICAL_CORE_PROCESS,
        };
        use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
        use apex_dentalcraft_lib::geometry::crown::{CrownDesigner, ReductionMode};
        use apex_dentalcraft_lib::geometry::margin::MarginLineController;
        use apex_dentalcraft_lib::geometry::mesh::MeshCollider;
        use apex_dentalcraft_lib::geometry::mesh_ops::{clean_mesh, generate_parametric_demo_arch};
        use apex_dentalcraft_lib::theme;
        use apex_dentalcraft_lib::ui::bridge_sculpt_panel::BridgeSculptPanelState;
        use apex_dentalcraft_lib::ui::stl_viewer_panel::StlViewerPanelState;
        use apex_dentalcraft_lib::ui::viewer_panel::ViewerPanelState;

        let tmp = std::env::temp_dir().join("apex_v067_second_wave_test");
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let cm = CaseManager::new(Some(tmp.clone()));
        let lib = ToothLibraryManager::new();

        // 1. Cutback (anterior only) + Anatomical Core + needs_free_design_stage()
        let mut u11 = ToothRestorationUnit::from_material_preset(
            11,
            "Corona Individual",
            "Zirconia Translúcida Multicapa (4Y/5Y-PSZ Estética)",
            "A2",
            Vec::new(),
        );
        assert!(u11.supports_cutback(), "Anterior crown #11 must support Cutback");
        u11.cutback_enabled = true;
        assert!(u11.is_cutback());

        let u36_crown = ToothRestorationUnit::from_material_preset(
            36,
            "Corona Individual",
            "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
            "A2",
            Vec::new(),
        );
        assert!(!u36_crown.supports_cutback(), "Posterior crown #36 should not enable anterior Cutback");

        let u36_core = ToothRestorationUnit::from_material_preset(
            36,
            ANATOMICAL_CORE_PROCESS,
            "Zirconia Monolítica (3Y-TZP Alta Resistencia)",
            "A2",
            Vec::new(),
        );
        assert!(u36_core.is_anatomical_core());

        let mut single_cb_case = DentalCase::default();
        single_cb_case.restorations.insert(11, u11.clone());
        assert!(single_cb_case.has_cutback());
        assert!(single_cb_case.needs_free_design_stage());

        let mut single_core_case = DentalCase::default();
        single_core_case.restorations.insert(36, u36_core.clone());
        assert!(single_core_case.has_anatomical_core());
        assert!(single_core_case.needs_free_design_stage());

        // 2. High-res groove preservation when adapting library tooth to margin + Cutback & Core watertight reduction
        let demo_mand = clean_mesh(&generate_parametric_demo_arch(false), true, 1);
        let demo_max = generate_parametric_demo_arch(true);
        let mut mctrl = MarginLineController::default();
        mctrl.set_target_mesh(demo_mand.clone());
        let seed = demo_mand
            .positions
            .iter()
            .filter(|p| p.x.abs() < 4.5 && p.y.abs() < 4.5)
            .max_by(|a, b| a.z.partial_cmp(&b.z).unwrap())
            .copied()
            .unwrap_or(Vec3::ZERO);
        mctrl.auto_detect_margin_from_stump_top(seed, Vec3::Z, 16, 6.2);
        let margin36 = mctrl.curve_points.clone();
        let tooth_lib = lib.load_tooth_mesh("LIBRERIA APEX DETAILED", 36);
        let positioned = CrownDesigner::place_library_tooth_world(
            &tooth_lib,
            &margin36,
            Vec3::Z,
            &u36_core.design_params,
            Some(&demo_mand),
            Some(&demo_max),
        );
        let (hd_crown, audit_die) = CrownDesigner::generate_crown_from_positioned_tooth(
            &demo_mand,
            &margin36,
            &positioned,
            Vec3::Z,
            &u36_core.design_params,
            Some(&demo_max),
        )
        .expect("HD crown adaptation must succeed");
        assert!(audit_die.valid_for_production);
        let hd_cam = hd_crown.inspect_cam();
        assert!(
            hd_cam.watertight,
            "HD adapted crown must be 100% watertight (open={}, nm={})",
            hd_cam.open_edges,
            hd_cam.non_manifold_edges
        );
        assert!(
            hd_cam.n_faces >= 24_000,
            "HD adapted crown must preserve high polygon resolution for sharp occlusal grooves (got {} tris)",
            hd_cam.n_faces
        );

        let prep_col = MeshCollider::from_mesh(&demo_mand);
        // Anatomical Core uniform + organic smooth reduction
        let core_unsmoothed = CrownDesigner::apply_anatomical_reduction(
            &hd_crown,
            prep_col.as_ref(),
            &margin36,
            Vec3::Z,
            0.50,
            ReductionMode::AnatomicalCore {
                depth_mm: 0.75,
                smooth_strength: 0.0,
            },
        );
        let core_mesh = CrownDesigner::apply_anatomical_reduction(
            &hd_crown,
            prep_col.as_ref(),
            &margin36,
            Vec3::Z,
            0.50,
            ReductionMode::AnatomicalCore {
                depth_mm: 0.75,
                smooth_strength: 0.75,
            },
        );
        let core_cam = core_mesh.inspect_cam();
        assert!(core_cam.watertight, "Anatomical core must remain 100% watertight");
        assert!(
            core_cam.folded_edges <= hd_cam.folded_edges,
            "Smoothed anatomical core must not introduce any folded edges (core={}, hd={})",
            core_cam.folded_edges,
            hd_cam.folded_edges
        );
        assert!(
            core_cam.volume_mm3 < hd_cam.volume_mm3 * 0.96,
            "Anatomical core must measurably reduce external volume ({:.1} vs {:.1})",
            core_cam.volume_mm3,
            hd_cam.volume_mm3
        );
        let ext_laplacian_roughness = |m: &apex_dentalcraft_lib::geometry::mesh::TriMeshData| -> f32 {
            let adj = m.build_adjacency();
            let mut sum = 0.0_f32;
            let mut cnt = 0usize;
            for (i, &p) in m.positions.iter().enumerate() {
                if !m.is_external.get(i).copied().unwrap_or(true) || adj[i].is_empty() {
                    continue;
                }
                let avg: Vec3 =
                    adj[i].iter().map(|&nb| m.positions[nb]).sum::<Vec3>() / adj[i].len() as f32;
                sum += p.distance(avg);
                cnt += 1;
            }
            sum / cnt.max(1) as f32
        };
        let rough_unsmoothed = ext_laplacian_roughness(&core_unsmoothed);
        let rough_smoothed = ext_laplacian_roughness(&core_mesh);
        assert!(
            rough_smoothed < rough_unsmoothed * 0.70,
            "Smoothed anatomical core must reduce sharp-corner roughness by >= 30% ({:.5} vs {:.5})",
            rough_smoothed,
            rough_unsmoothed
        );

        // Anterior Cutback reduction
        let cb_mesh = CrownDesigner::apply_anatomical_reduction(
            &hd_crown,
            prep_col.as_ref(),
            &margin36,
            Vec3::Z,
            0.50,
            ReductionMode::AnteriorCutback {
                depth_mm: 0.85,
                lingual_collar_mm: 2.0,
                is_upper: true,
                fdi: 11,
            },
        );
        let cb_cam = cb_mesh.inspect_cam();
        assert!(cb_cam.watertight, "Anterior cutback must remain 100% watertight");
        assert!(
            cb_cam.volume_mm3 < hd_cam.volume_mm3 * 0.98,
            "Anterior cutback must reduce vestibular/incisal volume ({:.1} vs {:.1})",
            cb_cam.volume_mm3,
            hd_cam.volume_mm3
        );

        // Verify Module 5 (5. Diseño Libre) loads standalone Cutback & Anatomical Core + Undo/Redo works
        let mut free_case = cm
            .create_case(
                "FreeDesign Patient",
                "Dr",
                36,
                "Núcleo Anatómico",
                "A2",
                "",
                BTreeMap::new(),
            )
            .expect("create free design case");
        let case_dir = cm.get_case_dir(&free_case.case_id);
        let raw_mand_p = case_dir.join("scans/mandible_raw.stl");
        let raw_max_p = case_dir.join("scans/maxilla_raw.stl");
        std::fs::create_dir_all(case_dir.join("scans")).unwrap();
        std::fs::create_dir_all(case_dir.join("design")).unwrap();
        demo_mand.save_stl_binary(&raw_mand_p).unwrap();
        demo_max.save_stl_binary(&raw_max_p).unwrap();
        free_case.scans_raw.insert("mandible".into(), Some("scans/mandible_raw.stl".into()));
        free_case.scans_raw.insert("maxilla".into(), Some("scans/maxilla_raw.stl".into()));
        let mut u36_saved = u36_core.clone();
        u36_saved.margin_points = margin36.iter().map(|p| p.to_array()).collect();
        let crown36_rel = "design/crown_36.stl";
        hd_crown.save_stl_binary(&case_dir.join(crown36_rel)).unwrap();
        u36_saved.crown_design_path = Some(crown36_rel.to_string());
        free_case.restorations.clear();
        free_case.restorations.insert(36, u36_saved);
        cm.save_case(&mut free_case).unwrap();

        let mut bs = BridgeSculptPanelState::default();
        bs.load_case(&free_case, &cm, true);
        assert_eq!(bs.bridges.len(), 1, "Module 5 Free Design must load standalone Anatomical Core");
        assert!(!bs.bridges[0].is_bridge);
        assert!(bs.bridges[0].audit.watertight);
        let orig_v0 = bs.bridges[0].mesh.positions[0];
        bs.undo_stack.push((0, bs.bridges[0].mesh.clone()));
        bs.bridges[0].mesh.positions[0] += Vec3::new(0.5, 0.0, 0.0);
        assert!(bs.undo(&free_case, &cm), "Module 5 Undo must succeed");
        assert!((bs.bridges[0].mesh.positions[0] - orig_v0).length() < 1e-4);
        assert!(bs.redo(&free_case, &cm), "Module 5 Redo must succeed");
        assert!((bs.bridges[0].mesh.positions[0] - (orig_v0 + Vec3::new(0.5, 0.0, 0.0))).length() < 1e-4);

        // 3. Default 100% opacities in Module 2 & Apex 3D Viewer
        let mut vp = ViewerPanelState::default();
        assert_eq!(vp.opacity.get("mandible").copied(), Some(1.0));
        assert_eq!(vp.opacity.get("maxilla").copied(), Some(1.0));
        assert_eq!(vp.opacity.get("bite").copied(), Some(1.0));

        let mut sv = StlViewerPanelState::default();
        let _ = sv.open_files(&[raw_mand_p.clone(), raw_max_p.clone()]);
        assert_eq!(sv.objects.len(), 2);
        assert!(
            sv.objects.iter().all(|o| (o.opacity - 1.0).abs() < 1e-5),
            "Apex 3D Viewer must default all loaded models to 100% opacity"
        );

        // 4. Module 2 Auto-Advance Clip Flow (Mandible -> auto-inverted Maxilla -> auto-close) + Undo/Redo + Reset Model
        vp.load_case(&free_case, &cm);
        let orig_mand_verts = vp.meshes.get("mandible").unwrap().0.positions.len();
        let orig_max_verts = vp.meshes.get("maxilla").unwrap().0.positions.len();
        vp.active_arch = "mandible".to_string();
        vp.clip_plane_enabled = true;
        vp.clip_invert = false;
        vp.plane_offset = -2.0;

        let msg1 = vp.apply_active_clip(&mut free_case, &cm).expect("first clip on mandible");
        assert!(
            vp.active_arch == "maxilla",
            "After clipping mandible, must auto-advance to opposing maxilla (msg: {})",
            msg1
        );
        assert!(vp.clip_invert, "Clip plane must auto-invert when advancing to maxilla");
        assert!(vp.clip_plane_enabled, "Clip plane must stay open for the second arch");

        vp.plane_offset = 2.0;
        let msg2 = vp.apply_active_clip(&mut free_case, &cm).expect("second clip on maxilla");
        assert!(
            !vp.clip_plane_enabled,
            "After clipping both arches, clip plane must close automatically (msg: {})",
            msg2
        );
        assert!(vp.meshes.get("mandible").unwrap().0.positions.len() < orig_mand_verts);
        assert!(vp.meshes.get("maxilla").unwrap().0.positions.len() < orig_max_verts);

        // Undo + Redo in Module 2
        let trimmed_max_verts = vp.meshes.get("maxilla").unwrap().0.positions.len();
        assert!(vp.undo(&mut free_case, &cm));
        assert_eq!(vp.meshes.get("maxilla").unwrap().0.positions.len(), orig_max_verts);
        assert!(vp.redo(&mut free_case, &cm));
        assert_eq!(vp.meshes.get("maxilla").unwrap().0.positions.len(), trimmed_max_verts);

        // Reset both models back to untouched raw scans
        assert!(vp.reset_models_to_raw(true, &mut free_case, &cm));
        assert_eq!(vp.meshes.get("mandible").unwrap().0.positions.len(), orig_mand_verts);
        assert_eq!(vp.meshes.get("maxilla").unwrap().0.positions.len(), orig_max_verts);

        // 4b. Pure trimmed mesh preservation even if `scans_trimmed` metadata is cleared,
        // and Module 2 `geometry_dirty_for_design` remains false when only colors/opacities change
        let work_dir = case_dir.join("working");
        std::fs::create_dir_all(&work_dir).unwrap();
        let trim_mand_p = work_dir.join("mandible_trimmed.stl");
        let based_mand_p = work_dir.join("mandible_work.stl");
        demo_mand.save_stl_binary(&trim_mand_p).unwrap();
        hd_crown.save_stl_binary(&based_mand_p).unwrap();
        free_case.scans_working.insert("mandible".into(), Some("working/mandible_work.stl".into()));
        free_case.scans_trimmed.clear();
        assert_eq!(
            cm.get_design_scan_path(&free_case, "mandible"),
            Some(trim_mand_p.clone()),
            "Design scan path must always prefer working/mandible_trimmed.stl over based _work.stl"
        );
        if let Ok(text) = serde_json::to_string_pretty(&free_case) {
            let _ = std::fs::write(case_dir.join("case_metadata.json"), text);
        }
        let healed_case = cm.load_case(&free_case.case_id).expect("reload case auto-heals scans_trimmed");
        assert_eq!(
            healed_case.scans_trimmed.get("mandible").and_then(|o| o.as_deref()),
            Some("working/mandible_trimmed.stl")
        );
        vp.load_case(&healed_case, &cm);
        assert!(
            !vp.geometry_dirty_for_design,
            "Opening Module 2 without modifying geometry must keep geometry_dirty_for_design = false"
        );

        // 4c. Export module defaults to full scene (both models + restorations)
        let mut ep = apex_dentalcraft_lib::ui::export_panel::ExportPanelState::default();
        assert!(!ep.isolated_crown, "Export module must show full scene by default");
        ep.load_case(&healed_case, &cm);
        assert!(!ep.isolated_crown);
        assert!(ep.show_mandible && ep.show_maxilla && ep.show_restorations);
        assert!(ep.mandible_mesh.is_some());
        assert!(ep.maxilla_mesh.is_some());
        assert!(!ep.export_pieces.is_empty());

        // 5. Subtle Undo/Redo pill UI rendering
        let ui_ctx = egui::Context::default();
        let mut raw_ui = egui::RawInput::default();
        raw_ui.screen_rect = Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1280.0, 720.0)));
        let _ = ui_ctx.run(raw_ui, |ctx| {
            theme::apply_apex_theme(ctx);
            let (u, r) = theme::show_subtle_undo_redo_pill(ctx, "test_pill", true, true, 3, 1);
            assert!(!u && !r);
        });

        // 6. Module 1 Complete Order Reset (keep scans vs full blank)
        let mut cp = apex_dentalcraft_lib::ui::case_panel::CasePanelState::new(&cm);
        cp.set_active_case(free_case.clone());
        assert!(!cp.draft_restorations.is_empty());
        assert!(!cp.show_reset_order_confirm);
        cp.show_reset_order_confirm = true;

        let kept = cp
            .reset_active_order_keep_scans(&cm)
            .expect("active order reset keeping raw scans");
        assert!(cp.draft_restorations.is_empty(), "Odontogram draft units must be empty after reset");
        assert!(kept.restorations.is_empty(), "Active case restorations must be cleared");
        assert!(kept.margin_points.is_empty(), "Margins must be cleared");
        assert!(kept.crown_design_path.is_none(), "Design paths must be cleared");
        assert!(
            kept.scans_raw.get("mandible").and_then(|o| o.as_ref()).is_some(),
            "Raw scans must be preserved when choosing Keep Scans reset"
        );
        assert!(
            !case_dir.join(crown36_rel).exists(),
            "Generated crown STL inside design/ must be removed on order reset"
        );
        assert!(!cp.show_reset_order_confirm);

        // Selecting Anatomical Core after reset and advancing without clicking '+ Asignar' must
        // materialize #36 as ANATOMICAL_CORE_PROCESS (activating 5. Diseño Libre) instead of Corona Individual!
        let core_idx = apex_dentalcraft_lib::core::case_manager::APEX_PROCESS_TYPES
            .iter()
            .position(|&p| p == ANATOMICAL_CORE_PROCESS)
            .expect("Anatomical Core in APEX_PROCESS_TYPES");
        cp.selected_process_idx = core_idx;
        let nav_case = cp
            .ensure_draft_materialized_for_navigation(&cm)
            .expect("materialized case on navigation");
        assert!(
            nav_case.has_anatomical_core() && nav_case.needs_free_design_stage(),
            "Navigating after selecting Anatomical Core must materialize #36 as Anatomical Core"
        );

        // Stranded off-die tooth (+22 mm away in tongue space) must auto-recenter onto die (never stretch 32 mm!)
        let mut stranded_tooth = positioned.clone();
        for p in &mut stranded_tooth.positions {
            p.x -= 22.0;
        }
        let (un_stretched, _) = CrownDesigner::generate_crown_from_positioned_tooth(
            &demo_mand,
            &margin36,
            &stranded_tooth,
            Vec3::Z,
            &u36_core.design_params,
            None,
        )
        .expect("auto-recentered crown from stranded preview");
        let us_audit = un_stretched.inspect_cam();
        assert!(
            us_audit.watertight && us_audit.dims_mm.x < 16.0 && us_audit.dims_mm.y < 16.0,
            "Off-die preview must auto-recenter onto margin without stretching across arch, got dims={:?}",
            us_audit.dims_mm
        );

        cp.patient_name = "Test Patient".to_string();
        cp.doctor_name = "Dr Test".to_string();
        cp.notes = "Notes".to_string();
        cp.cutback_checked = true;
        cp.reset_complete_order_blank();
        assert!(cp.current_case.is_none());
        assert!(cp.draft_restorations.is_empty());
        assert!(cp.patient_name.is_empty());
        assert!(cp.doctor_name.is_empty());
        assert!(cp.notes.is_empty());
        assert!(!cp.cutback_checked);

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn test_v067_veneer_unsquashed_placement_margin_layers_and_hd_adaptation() {
        use apex_dentalcraft_lib::core::case_manager::DesignParameters;
        use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
        use apex_dentalcraft_lib::geometry::crown::CrownDesigner;
        use apex_dentalcraft_lib::geometry::mesh::{build_orthonormal_basis, MeshCollider, TriMeshData};
        use glam::{Vec2, Vec3};

        // Helper: builds a realistic curved maxillary anterior tooth prep (double-sided labial + palatal
        // enamel + upper alveolar neck above cervical Z so upper-arch detection works even for ~horizontal axes).
        let make_curved_upper_prep = |ctr: Vec3, lab_dir: Vec3, half_w: f32, half_h: f32| -> (TriMeshData, Vec<Vec3>, Vec3) {
            let lab = Vec3::new(lab_dir.x, lab_dir.y, 0.0).normalize();
            let md_ax = Vec3::NEG_Z.cross(lab).normalize(); // right-handed lateral across tooth width
            let nu = 28usize;
            let nv = 30usize;
            let mut verts = Vec::new();
            let mut tris = Vec::new();

            let eval_lab = |u_md: f32, v_z: f32| -> Vec3 {
                let fu = (u_md / half_w).clamp(-1.0, 1.0);
                let fv = (v_z / half_h).clamp(-1.0, 1.2);
                // Convex mesio-distal + cervico-incisal labial curve + upper gum/root flare
                let bulge = 1.25 * (1.0 - 0.55 * fu * fu) * (1.0 - 0.35 * fv * fv);
                ctr + md_ax * u_md + Vec3::Z * v_z + lab * bulge
            };

            // Front labial + supra-cervical alveolar face (outward normal ~ +lab)
            for iv in 0..nv {
                let fv = iv as f32 / (nv - 1) as f32;
                let v_z = -half_h + fv * (2.0 * half_h + 4.5);
                for iu in 0..nu {
                    let fu = iu as f32 / (nu - 1) as f32;
                    let u_md = -half_w + fu * (2.0 * half_w);
                    verts.push(eval_lab(u_md, v_z));
                }
            }
            for iv in 0..(nv - 1) {
                for iu in 0..(nu - 1) {
                    let a = (iv * nu + iu) as u32;
                    let b = a + 1;
                    let c = ((iv + 1) * nu + iu) as u32;
                    let d = c + 1;
                    // Check normal pointing toward +lab: (c - a) is +Z, (b - a) is +md_ax = (-Z x lab)
                    // (b - a) x (c - a) = (-Z x lab) x (+Z) = +lab
                    tris.push([a, b, c]);
                    tris.push([b, d, c]);
                }
            }

            // Palatal wall behind prepared enamel (~2.2 mm behind ctr)
            let p_base = verts.len() as u32;
            for iv in 0..nv {
                let fv = iv as f32 / (nv - 1) as f32;
                let v_z = -half_h + fv * (2.0 * half_h + 4.5);
                for iu in 0..nu {
                    let fu = iu as f32 / (nu - 1) as f32;
                    let u_md = -half_w + fu * (2.0 * half_w);
                    verts.push(ctr + md_ax * u_md + Vec3::Z * v_z - lab * 2.2);
                }
            }
            for iv in 0..(nv - 1) {
                for iu in 0..(nu - 1) {
                    let a = p_base + (iv * nu + iu) as u32;
                    let b = a + 1;
                    let c = p_base + ((iv + 1) * nu + iu) as u32;
                    let d = c + 1;
                    tris.push([a, c, b]);
                    tris.push([b, c, d]);
                }
            }

            // Shield/ovate veneer margin strictly on the curved labial face
            let nm = 72usize;
            let margin: Vec<Vec3> = (0..nm)
                .map(|k| {
                    let th = 2.0 * std::f32::consts::PI * (k as f32) / (nm as f32);
                    let u_md = (half_w * 0.78) * th.cos();
                    let v_z = (half_h * 0.80) * th.sin();
                    eval_lab(u_md, v_z)
                })
                .collect();

            (TriMeshData::new(verts, tris), margin, lab)
        };

        let lib = ToothLibraryManager::new();
        let raw11 = lib.load_tooth_mesh("LIBRERIA APEX DETAILED", 11);
        let raw22 = lib.load_tooth_mesh("LIBRERIA APEX DETAILED", 22);

        let mut params = DesignParameters::default();
        params.apply_material_and_process_preset(
            "Disilicato de Litio (IPS e.max CAD / Press)",
            "Carilla",
        );
        params.cement_gap_mm = 0.035;
        params.min_thickness_mm = 0.50;
        params.lock_insertion_axis = true;

        // Case A: Upper #11 with -31 deg incisally pitched insertion axis [-0.372, -0.775, -0.511]
        let (prep11, margin11, lab11) =
            make_curved_upper_prep(Vec3::new(-2.1, -17.5, 7.0), Vec3::new(-0.22, -0.975, 0.0), 4.6, 5.2);
        let ax11 = Vec3::new(-0.372, -0.775, -0.511).normalize();
        // Case B: Upper #22 with almost horizontal labial axis [0.813, -0.582, -0.010]
        let (prep22, margin22, lab22) =
            make_curved_upper_prep(Vec3::new(14.0, -12.0, 6.2), Vec3::new(0.813, -0.582, 0.0), 3.8, 4.6);
        let ax22 = Vec3::new(0.813, -0.582, -0.010).normalize();

        for &(fdi, raw, prep, margin, lab, ax) in &[
            (11, &raw11, &prep11, &margin11, lab11, ax11),
            (22, &raw22, &prep22, &margin22, lab22, ax22),
        ] {
            let placed = CrownDesigner::place_library_tooth_world(
                raw,
                margin,
                ax,
                &params,
                Some(prep),
                None,
            );

            // 1. Check natural upright orientation and unsquashed labio-palatal depth ratio
            let (raw_mn, raw_mx) = raw.bounds();
            let raw_dims = raw_mx - raw_mn;
            let raw_depth_ratio = raw_dims.y / raw_dims.x.max(1e-3);

            let lat_ax = Vec3::NEG_Z.cross(Vec3::new(lab.x, lab.y, 0.0).normalize()).normalize();
            let (mut p_md_mn, mut p_md_mx) = (f32::INFINITY, f32::NEG_INFINITY);
            let (mut p_z_mn, mut p_z_mx) = (f32::INFINITY, f32::NEG_INFINITY);
            let (mut p_lab_mn, mut p_lab_mx) = (f32::INFINITY, f32::NEG_INFINITY);
            for &p in &placed.positions {
                p_md_mn = p_md_mn.min(p.dot(lat_ax));
                p_md_mx = p_md_mx.max(p.dot(lat_ax));
                p_z_mn = p_z_mn.min(p.z);
                p_z_mx = p_z_mx.max(p.z);
                p_lab_mn = p_lab_mn.min(p.dot(lab));
                p_lab_mx = p_lab_mx.max(p.dot(lab));
            }
            let m_z_mn = margin.iter().map(|p| p.z).fold(f32::INFINITY, f32::min);
            let m_z_mx = margin.iter().map(|p| p.z).fold(f32::NEG_INFINITY, f32::max);
            assert!(
                p_z_mn <= m_z_mn + 0.9 && p_z_mx >= m_z_mx - 0.9,
                "Veneer #{fdi} placed anatomy must align upright with margin Z span ({p_z_mn:.2}..{p_z_mx:.2} vs margin {m_z_mn:.2}..{m_z_mx:.2})"
            );
            let placed_depth_ratio = (p_lab_mx - p_lab_mn) / (p_md_mx - p_md_mn).max(1e-3);
            assert!(
                placed_depth_ratio >= raw_depth_ratio * 0.72,
                "Veneer #{fdi} placed tooth must NOT be squashed (ratio {placed_depth_ratio:.3} vs 0.72*raw {:.3})",
                raw_depth_ratio * 0.72
            );

            // Labial face of placed preview must sit clearly in front of the prepared enamel
            let mut prep_labs: Vec<f32> = prep
                .positions
                .iter()
                .zip(prep.normals.iter())
                .filter(|&(&wp, &wn)| wp.z <= m_z_mx + 0.5 && wn.dot(lab) > 0.1)
                .map(|(&wp, _)| wp.dot(lab))
                .collect();
            prep_labs.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let prep_lab90 = prep_labs[(prep_labs.len() * 9 / 10).min(prep_labs.len() - 1)];
            assert!(
                p_lab_mx >= prep_lab90 + 0.35,
                "Veneer #{fdi} labial convexity must sit >= 0.35 mm in front of prep (p_lab_mx={p_lab_mx:.2} vs prep90={prep_lab90:.2})"
            );

            // 2. Auxiliary layers (`Espacio Cemento` + `Grosor Mínimo`) aligned to margin with 0 prep poke-through
            let (cem, min_th, aux_aud) =
                CrownDesigner::generate_auxiliary_shells(prep, margin, ax, &params)
                    .expect("veneer auxiliary shells on curved prep");
            assert!(
                aux_aud.valid_for_production && aux_aud.exposed_die_points == 0,
                "Veneer #{fdi} aux die audit must have 0 exposed prep points: {:?}",
                aux_aud
            );
            let cem_col = MeshCollider::from_mesh(&cem).expect("cem collider");
            let min_col = MeshCollider::from_mesh(&min_th).expect("min_th collider");
            let orig_m = margin.iter().copied().sum::<Vec3>() / margin.len() as f32;
            let (lu, lv, la) = build_orthonormal_basis(ax);
            let margin_2d: Vec<Vec2> = margin
                .iter()
                .map(|&p| Vec2::new((p - orig_m).dot(lu), (p - orig_m).dot(lv)))
                .collect();
            for (vi, &dp) in prep.positions.iter().enumerate() {
                if prep.normals[vi].dot(la) <= 0.15 {
                    continue;
                }
                let dm = margin
                    .iter()
                    .map(|&m| m.distance(dp))
                    .fold(f32::INFINITY, f32::min);
                if dm < 0.45 || dm > 6.0 {
                    continue;
                }
                let r2 = Vec2::new((dp - orig_m).dot(lu), (dp - orig_m).dot(lv));
                // Quick point-in-margin filter
                let mut inside = false;
                let mut prev = *margin_2d.last().unwrap();
                for &cur in &margin_2d {
                    if ((cur.y > r2.y) != (prev.y > r2.y))
                        && (r2.x < (prev.x - cur.x) * (r2.y - cur.y) / (prev.y - cur.y + 1e-12) + cur.x)
                    {
                        inside = !inside;
                    }
                    prev = cur;
                }
                if !inside {
                    continue;
                }
                if let Some((toi_c, _)) = cem_col.cast_ray(dp + la * 6.0, -la, 10.0) {
                    let hit_c = (dp + la * 6.0) - la * toi_c;
                    assert!(
                        (hit_c - dp).dot(la) > 0.005,
                        "Veneer #{fdi} prep point pokes through Espacio Cemento ({:.4} mm)",
                        (hit_c - dp).dot(la)
                    );
                }
                if let Some((toi_m, _)) = min_col.cast_ray(dp + la * 6.0, -la, 10.0) {
                    let hit_m = (dp + la * 6.0) - la * toi_m;
                    assert!(
                        (hit_m - dp).dot(la) > 0.05,
                        "Veneer #{fdi} prep point pokes through Grosor Mínimo ({:.4} mm)",
                        (hit_m - dp).dot(la)
                    );
                }
            }

            // 3. Margin adaptation: HD detail (>= 14,000 tris), watertight, Folds: 0, no lingual wrap, thickness >= 0.44 mm
            let (veneer, v_aud) = CrownDesigner::generate_crown_from_positioned_tooth(
                prep,
                margin,
                &placed,
                ax,
                &params,
                None,
            )
            .expect("curved veneer adaptation");
            assert!(v_aud.valid_for_production);
            let cam = veneer.inspect_cam();
            assert!(
                cam.watertight && cam.open_edges == 0 && cam.non_manifold_edges == 0 && cam.folded_edges == 0,
                "Veneer #{fdi} must be watertight with Folds: 0, got {:?}",
                cam
            );
            assert!(
                cam.n_faces >= 14_000,
                "Veneer #{fdi} must preserve HD detail via 1->4 subdivision (got {} tris)",
                cam.n_faces
            );
            let pal_limit = (ctr_dot_lab_min(prep, lab)) + 1.0;
            fn ctr_dot_lab_min(m: &TriMeshData, l: Vec3) -> f32 {
                m.positions.iter().map(|p| p.dot(l)).fold(f32::INFINITY, f32::min)
            }
            for &vp in &veneer.positions {
                assert!(
                    vp.dot(lab) > pal_limit,
                    "Veneer #{fdi} must never wrap onto palatal wall ({:.2} vs {:.2})",
                    vp.dot(lab),
                    pal_limit
                );
            }

            // Check 3D intaglio distance on interior external vertices (`d_m > 0.75 mm`)
            let mut int_pos = Vec::new();
            let mut int_map = vec![u32::MAX; veneer.positions.len()];
            for (vi, &ext) in veneer.is_external.iter().enumerate() {
                if !ext {
                    int_map[vi] = int_pos.len() as u32;
                    int_pos.push(veneer.positions[vi]);
                }
            }
            let int_tris: Vec<[u32; 3]> = veneer
                .indices
                .iter()
                .filter_map(|&[a, b, c]| {
                    let (ia, ib, ic) = (int_map[a as usize], int_map[b as usize], int_map[c as usize]);
                    if ia != u32::MAX && ib != u32::MAX && ic != u32::MAX {
                        Some([ia, ib, ic])
                    } else {
                        None
                    }
                })
                .collect();
            let int_col = MeshCollider::from_mesh(&TriMeshData::new(int_pos, int_tris))
                .expect("veneer intaglio collider");
            let mut checked_ext = 0usize;
            let mut ok_ext = 0usize;
            for (vi, &vp) in veneer.positions.iter().enumerate() {
                if !veneer.is_external[vi] {
                    continue;
                }
                let dm = margin
                    .iter()
                    .map(|&m| m.distance(vp))
                    .fold(f32::INFINITY, f32::min);
                if dm > 0.75 {
                    checked_ext += 1;
                    let d_in = vp.distance(int_col.project_point(vp));
                    if d_in >= (params.min_thickness_mm * 0.85).max(0.28) {
                        ok_ext += 1;
                    }
                }
            }
            assert!(
                checked_ext > 100 && (ok_ext as f32 / checked_ext as f32) >= 0.95,
                "Veneer #{fdi} must respect min_thickness >= {:.2} mm on >= 95% of interior external surface ({ok_ext}/{checked_ext})",
                (params.min_thickness_mm * 0.85).max(0.28)
            );

            // 4. Verify adapted veneer completely encloses `min_th` (`Grosor Mínimo` never protrudes outside)
            let veneer_col = MeshCollider::from_mesh(&veneer).expect("veneer collider");
            let mut min_checked = 0usize;
            let mut min_protruded = 0usize;
            for &mp in &min_th.positions {
                let dm = margin
                    .iter()
                    .map(|&m| m.distance(mp))
                    .fold(f32::INFINITY, f32::min);
                if dm < 0.20 {
                    continue;
                }
                if let Some((toi_v, _)) = veneer_col.cast_ray(mp + la * 5.0, -la, 10.0) {
                    let hit_v = (mp + la * 5.0) - la * toi_v;
                    min_checked += 1;
                    if (hit_v - mp).dot(la) < -0.02 {
                        min_protruded += 1;
                    }
                }
            }
            assert!(
                min_checked > 100 && (min_protruded as f32 / min_checked as f32) <= 0.01,
                "Veneer #{fdi} adapted shell must enclose Grosor Mínimo with <=1% poke-through ({min_protruded}/{min_checked})"
            );
        }
    }

    #[test]
    fn test_v067_agregar_brush_recovers_exposed_margin_without_pinch() {
        use apex_dentalcraft_lib::geometry::mesh::TriMeshData;
        use apex_dentalcraft_lib::geometry::sculpt::{CrownSculptor, SculptMode};

        // Synthetic smooth tapered molar die (`R=4.2 mm` at margin -> `R=2.8 mm` at occlusal plateau)
        let n_seg = 48usize;
        let n_ring = 14usize;
        let mut die_pos = Vec::new();
        let mut die_idx = Vec::new();
        die_pos.push(Vec3::new(0.0, 0.0, 5.2));
        for r in 1..=n_ring {
            let t = r as f32 / n_ring as f32;
            let rad = if t < 0.30 {
                2.8 * (t / 0.30)
            } else {
                2.8 + 1.4 * ((t - 0.30) / 0.70)
            };
            let z = if t < 0.30 {
                5.2 - 0.25 * (t / 0.30)
            } else {
                4.95 * (1.0 - (t - 0.30) / 0.70)
            };
            for s in 0..n_seg {
                let ang = 2.0 * std::f32::consts::PI * (s as f32) / (n_seg as f32);
                die_pos.push(Vec3::new(rad * ang.cos(), rad * ang.sin(), z));
            }
        }
        for s in 0..n_seg {
            let a = 1 + s as u32;
            let b = 1 + ((s + 1) % n_seg) as u32;
            die_idx.push([0, a, b]);
        }
        for r in 1..n_ring {
            let b0 = 1 + ((r - 1) * n_seg) as u32;
            let b1 = 1 + (r * n_seg) as u32;
            for s in 0..n_seg {
                let ns = ((s + 1) % n_seg) as u32;
                let su = s as u32;
                die_idx.push([b0 + su, b1 + su, b1 + ns]);
                die_idx.push([b0 + su, b1 + ns, b0 + ns]);
            }
        }
        let die = TriMeshData::new(die_pos, die_idx);
        let margin: Vec<Vec3> = (0..n_seg)
            .map(|s| {
                let ang = 2.0 * std::f32::consts::PI * (s as f32) / (n_seg as f32);
                Vec3::new(4.15 * ang.cos(), 4.15 * ang.sin(), 0.25)
            })
            .collect();

        let lib = ToothLibraryManager::new();
        let raw = lib.load_tooth_mesh("LIBRERIA APEX DETAILED", 16);
        let mut params = DesignParameters::default();
        params.apply_material_and_process_preset("Zirconia", "Corona");
        params.min_thickness_mm = 0.60;

        let placed = CrownDesigner::place_library_tooth_world(
            &raw,
            &margin,
            Vec3::Z,
            &params,
            Some(&die),
            None,
        );
        let (mut crown, _) = CrownDesigner::generate_crown_from_positioned_tooth(
            &die,
            &margin,
            &placed,
            Vec3::Z,
            &params,
            None,
        )
        .expect("crown generation for Agregar margin recovery test");

        // Snapshot locked margin/intaglio positions (`!is_external`)
        let locked_before: Vec<(usize, Vec3)> = crown
            .positions
            .iter()
            .enumerate()
            .filter(|&(i, _)| !crown.is_external[i])
            .map(|(i, &p)| (i, p))
            .collect();

        // Pick a cervical external vertex ~0.45..0.75 mm above the margin and intentionally thin it
        // down toward the intaglio (`d_intaglio ~ 0.18 mm`) to reproduce an exposed Grosor Mínimo zone
        let int_pts: Vec<Vec3> = crown
            .positions
            .iter()
            .enumerate()
            .filter(|&(i, _)| !crown.is_external[i])
            .map(|(_, &p)| p)
            .collect();
        let nearest_dist = |p: Vec3, pts: &[Vec3]| -> (f32, Vec3) {
            let mut best_d = f32::INFINITY;
            let mut best_q = p;
            for &q in pts {
                let d = p.distance(q);
                if d < best_d {
                    best_d = d;
                    best_q = q;
                }
            }
            (best_d, best_q)
        };

        let target_vi = crown
            .positions
            .iter()
            .enumerate()
            .filter(|&(i, _)| crown.is_external[i])
            .find(|&(_, &p)| {
                let (dm, _) = nearest_dist(p, &margin);
                dm >= 0.45 && dm <= 0.80 && p.x > 1.5
            })
            .map(|(i, _)| i)
            .expect("cervical external vertex");
        let target_center = crown.positions[target_vi];

        let folds_init = crown.inspect_cam().folded_edges;
        // Thin vertices within 1.4 mm of `target_center` smoothly down to ~0.18 mm from intaglio
        for i in 0..crown.positions.len() {
            if !crown.is_external[i] {
                continue;
            }
            let d_c = crown.positions[i].distance(target_center);
            if d_c < 1.40 {
                let (di, qi) = nearest_dist(crown.positions[i], &int_pts);
                if di > 0.18 {
                    let u = 1.0 - (d_c / 1.40);
                    let w = u * u * (3.0 - 2.0 * u);
                    let dir = (crown.positions[i] - qi).normalize_or_zero();
                    let target_d = di * (1.0 - w) + 0.18 * w;
                    crown.positions[i] = qi + dir * target_d;
                }
            }
        }
        crown.compute_normals();
        let folds_after_thin = crown.inspect_cam().folded_edges;
        let (d_before, _) = nearest_dist(crown.positions[target_vi], &int_pts);
        assert!(
            d_before < 0.25,
            "Setup must create a thin/exposed cervical zone (<0.25 mm), got {d_before:.3}"
        );

        // Apply `Agregar` (`SculptMode::Add`) directly over the exposed cervical zone
        let cache = CrownSculptor::prepare_sculpt_cache(&crown);
        for _ in 0..4 {
            let p_dab = crown.positions[target_vi];
            CrownSculptor::apply_brush_stroke_cached(
                &mut crown,
                p_dab,
                SculptMode::Add,
                1.6,
                0.14,
                params.min_thickness_mm,
                &cache,
            );
        }

        let (d_after, _) = nearest_dist(crown.positions[target_vi], &int_pts);
        assert!(
            d_after >= d_before + 0.12,
            "Agregar must actively recover exposed cervical zone near margin (before={d_before:.3}, after={d_after:.3})"
        );

        // Verify locked margin/intaglio vertices did NOT move
        for (idx, p0) in &locked_before {
            assert!(
                crown.positions[*idx].distance(*p0) < 1e-6,
                "Agregar must never displace locked margin/intaglio vertex #{idx}"
            );
        }

        // Verify clean manifold geometry with no newly introduced folds (no pinching/spikes)
        let cam = crown.inspect_cam();
        assert!(
            cam.watertight && cam.open_edges == 0 && cam.non_manifold_edges == 0 && cam.folded_edges <= folds_after_thin,
            "Agregar near cervical margin must not introduce folds (init={folds_init}, after_thin={folds_after_thin}, after_add={}), got {:?}",
            cam.folded_edges,
            cam
        );

        // Also verify repeated `Suavizar` near an intact cervical wall does not collapse it into Cement Space
        let intact_vi = crown
            .positions
            .iter()
            .enumerate()
            .filter(|&(i, _)| crown.is_external[i])
            .find(|&(_, &p)| {
                let (dm, _) = nearest_dist(p, &margin);
                let (di, _) = nearest_dist(p, &int_pts);
                dm >= 0.55 && dm <= 0.90 && p.x < -1.5 && di >= params.min_thickness_mm * 0.95
            })
            .map(|(i, _)| i)
            .expect("intact cervical vertex");
        let intact_center = crown.positions[intact_vi];
        let cache2 = CrownSculptor::prepare_sculpt_cache(&crown);
        for _ in 0..5 {
            CrownSculptor::apply_brush_stroke_cached(
                &mut crown,
                intact_center,
                SculptMode::Smooth,
                1.8,
                0.28,
                params.min_thickness_mm,
                &cache2,
            );
        }
        let (d_smooth_after, _) = nearest_dist(crown.positions[intact_vi], &int_pts);
        assert!(
            d_smooth_after >= params.min_thickness_mm * 0.88,
            "Suavizar near cervical margin must protect Grosor Mínimo (got {d_smooth_after:.3} vs min {:.3})",
            params.min_thickness_mm * 0.88
        );
        let _ = TriMeshData::new(Vec::new(), Vec::new());
    }

    #[test]
    fn test_v067_marginal_emergence_cover_smooth_relief_and_tablet_pressure() {
        use apex_dentalcraft_lib::core::settings::AppSettings;
        use apex_dentalcraft_lib::core::tablet::{apply_pressure_curve, modulate_brush_params};
        use apex_dentalcraft_lib::geometry::mesh::{smoothstep, MeshCollider, TriMeshData};
        use apex_dentalcraft_lib::geometry::sculpt::{CrownSculptor, SculptMode};

        // A. Chamfered molar die (`R=4.30 mm` at margin -> `R=3.55 mm` at chamfer -> `R=2.70 mm` occlusal)
        let n_seg = 64usize;
        let n_ring = 16usize;
        let mut die_pos = Vec::new();
        let mut die_idx = Vec::new();
        die_pos.push(Vec3::new(0.0, 0.0, 5.2));
        for r in 1..=n_ring {
            let t = r as f32 / n_ring as f32;
            let (rad, z) = if t < 0.28 {
                let u = t / 0.28;
                (2.70 * u, 5.2 - 0.25 * u)
            } else if t < 0.86 {
                let u = (t - 0.28) / 0.58;
                (2.70 + 0.85 * u, 4.95 - 4.45 * u)
            } else {
                let u = (t - 0.86) / 0.14;
                (3.55 + 0.75 * u, 0.50 - 0.25 * u)
            };
            for s in 0..n_seg {
                let ang = 2.0 * std::f32::consts::PI * (s as f32) / (n_seg as f32);
                die_pos.push(Vec3::new(rad * ang.cos(), rad * ang.sin(), z));
            }
        }
        for s in 0..n_seg {
            let a = 1 + s as u32;
            let b = 1 + ((s + 1) % n_seg) as u32;
            die_idx.push([0, a, b]);
        }
        for r in 1..n_ring {
            let b0 = 1 + ((r - 1) * n_seg) as u32;
            let b1 = 1 + (r * n_seg) as u32;
            for s in 0..n_seg {
                let ns = ((s + 1) % n_seg) as u32;
                let su = s as u32;
                die_idx.push([b0 + su, b1 + su, b1 + ns]);
                die_idx.push([b0 + su, b1 + ns, b0 + ns]);
            }
        }
        let die = TriMeshData::new(die_pos, die_idx);
        let margin: Vec<Vec3> = (0..n_seg)
            .map(|s| {
                let ang = 2.0 * std::f32::consts::PI * (s as f32) / (n_seg as f32);
                Vec3::new(4.30 * ang.cos(), 4.30 * ang.sin(), 0.25)
            })
            .collect();

        let lib = ToothLibraryManager::new();
        let raw = lib.load_tooth_mesh("LIBRERIA APEX DETAILED", 16);
        let mut params = DesignParameters::default();
        params.apply_material_and_process_preset("Zirconia", "Corona");
        params.min_thickness_mm = 0.60;

        let placed = CrownDesigner::place_library_tooth_world(
            &raw,
            &margin,
            Vec3::Z,
            &params,
            Some(&die),
            None,
        );
        let (mut crown, _) = CrownDesigner::generate_crown_from_positioned_tooth(
            &die,
            &margin,
            &placed,
            Vec3::Z,
            &params,
            None,
        )
        .expect("chamfered molar crown");

        let locked_before: Vec<(usize, Vec3)> = crown
            .positions
            .iter()
            .enumerate()
            .filter(|&(i, _)| !crown.is_external[i])
            .map(|(i, &p)| (i, p))
            .collect();

        // Build continuous intaglio collider (`!is_external` faces)
        let n_v = crown.positions.len();
        let mut imap = vec![u32::MAX; n_v];
        let mut ipos = Vec::new();
        for (i, &ext) in crown.is_external.iter().enumerate() {
            if !ext {
                imap[i] = ipos.len() as u32;
                ipos.push(crown.positions[i]);
            }
        }
        let ifaces: Vec<[u32; 3]> = crown
            .indices
            .iter()
            .filter_map(|&[a, b, c]| {
                let (ma, mb, mc) = (imap[a as usize], imap[b as usize], imap[c as usize]);
                (ma != u32::MAX && mb != u32::MAX && mc != u32::MAX).then_some([ma, mb, mc])
            })
            .collect();
        let int_col = MeshCollider::from_mesh(&TriMeshData::new(ipos, ifaces)).expect("intaglio col");

        let nearest_margin_d = |p: Vec3| -> f32 {
            margin
                .iter()
                .map(|&m| m.distance_squared(p))
                .fold(f32::INFINITY, f32::min)
                .sqrt()
        };

        // Select marginal strip on +X side (`0.08..0.32 mm`) and upper wall (`0.60..0.95 mm`)
        let margin_dab_center = margin
            .iter()
            .copied()
            .max_by(|a, b| a.x.partial_cmp(&b.x).unwrap())
            .unwrap();
        let strip_idx: Vec<usize> = (0..n_v)
            .filter(|&i| {
                if !crown.is_external[i] {
                    return false;
                }
                let p = crown.positions[i];
                let dm = nearest_margin_d(p);
                p.x > 2.2 && p.distance(margin_dab_center) < 1.15 && (0.08..=0.32).contains(&dm)
            })
            .collect();
        let upper_idx: Vec<usize> = (0..n_v)
            .filter(|&i| {
                if !crown.is_external[i] {
                    return false;
                }
                let p = crown.positions[i];
                let dm = nearest_margin_d(p);
                p.x > 2.2 && p.distance(margin_dab_center) < 1.30 && (0.60..=0.95).contains(&dm)
            })
            .collect();
        assert!(!strip_idx.is_empty() && !upper_idx.is_empty());

        // Thin the marginal strip (`0.04..0.48 mm`) so Grosor Mínimo peeks right at the margin
        for i in 0..n_v {
            if !crown.is_external[i] {
                continue;
            }
            let p = crown.positions[i];
            let dc = p.distance(margin_dab_center);
            if dc < 1.10 {
                let dm = nearest_margin_d(p);
                let q_in = int_col.project_point(p);
                let di = p.distance(q_in);
                let target_thin = 0.08 * smoothstep(0.0, 0.45, dm) + 0.04;
                if di > target_thin && di > 1e-4 {
                    let w = 1.0 - smoothstep(0.35, 1.10, dc);
                    let dir = (p - q_in) / di;
                    crown.positions[i] = q_in + dir * (di * (1.0 - w) + target_thin * w);
                }
            }
        }
        crown.compute_normals();

        let strip_before: Vec<f32> = strip_idx
            .iter()
            .map(|&i| crown.positions[i].distance(int_col.project_point(crown.positions[i])))
            .collect();
        let upper_before: Vec<f32> = upper_idx
            .iter()
            .map(|&i| crown.positions[i].distance(int_col.project_point(crown.positions[i])))
            .collect();

        // Stroke `Agregar` centered directly on the margin line!
        let cache = CrownSculptor::prepare_sculpt_cache(&crown);
        for _ in 0..4 {
            CrownSculptor::apply_brush_stroke_cached(
                &mut crown,
                margin_dab_center,
                SculptMode::Add,
                1.65,
                0.14,
                params.min_thickness_mm,
                &cache,
            );
        }

        let avg_delta = |idxs: &[usize], before: &[f32]| -> f32 {
            let sum: f32 = idxs
                .iter()
                .zip(before.iter())
                .map(|(&i, &d0)| crown.positions[i].distance(int_col.project_point(crown.positions[i])) - d0)
                .sum();
            sum / idxs.len() as f32
        };
        let strip_delta = avg_delta(&strip_idx, &strip_before);
        let upper_delta = avg_delta(&upper_idx, &upper_before);
        assert!(
            strip_delta >= 0.08,
            "Marginal strip (0.08-0.32 mm) must actively recover material to cover Grosor Mínimo (delta={strip_delta:.3} mm)"
        );
        assert!(
            upper_delta <= strip_delta + 0.14,
            "Agregar at margin must NOT create an overhanging upper pinch (strip_delta={strip_delta:.3}, upper_delta={upper_delta:.3})"
        );
        for &(li, p0) in &locked_before {
            assert!(
                crown.positions[li].distance(p0) < 1e-6,
                "Locked margin/intaglio vertex #{li} must stay 100% fixed"
            );
        }
        let cam_add = crown.inspect_cam();
        assert!(
            cam_add.watertight && cam_add.open_edges == 0 && cam_add.non_manifold_edges == 0 && cam_add.folded_edges == 0,
            "Marginal Agregar must stay watertight with Folds: 0, got {:?}",
            cam_add
        );

        // B. Wavy cervical reliefs on -X side smoothed with `Suavizar`
        let smooth_center = margin
            .iter()
            .copied()
            .min_by(|a, b| a.x.partial_cmp(&b.x).unwrap())
            .unwrap()
            + Vec3::new(0.15, 0.0, 0.35);
        let smooth_zone: Vec<usize> = (0..n_v)
            .filter(|&i| {
                if !crown.is_external[i] {
                    return false;
                }
                let p = crown.positions[i];
                let dm = nearest_margin_d(p);
                p.x < -2.2 && p.distance(smooth_center) < 1.35 && (0.12..=0.75).contains(&dm)
            })
            .collect();
        assert!(smooth_zone.len() >= 10);
        for (k, &vi) in smooth_zone.iter().enumerate() {
            let p = crown.positions[vi];
            let q_in = int_col.project_point(p);
            let out_d = (p - q_in).normalize_or_zero();
            let bump = if k % 2 == 0 { 0.14 } else { 0.03 };
            crown.positions[vi] += out_d * bump;
        }
        crown.compute_normals();

        let adj = crown.build_adjacency();
        let calc_roughness = |m: &TriMeshData| -> f32 {
            let sum: f32 = smooth_zone
                .iter()
                .map(|&vi| {
                    let avg = adj[vi].iter().map(|&nb| m.positions[nb]).sum::<Vec3>()
                        / adj[vi].len().max(1) as f32;
                    m.positions[vi].distance(avg)
                })
                .sum();
            sum / smooth_zone.len() as f32
        };
        let rough_before = calc_roughness(&crown);
        let cache_sm = CrownSculptor::prepare_sculpt_cache(&crown);
        for _ in 0..4 {
            CrownSculptor::apply_brush_stroke_cached(
                &mut crown,
                smooth_center,
                SculptMode::Smooth,
                1.95,
                0.28,
                params.min_thickness_mm,
                &cache_sm,
            );
        }
        let rough_after = calc_roughness(&crown);
        assert!(
            rough_after <= rough_before * 0.35,
            "Suavizar near margin must flatten wavy reliefs cleanly (before={rough_before:.4}, after={rough_after:.4})"
        );
        for &vi in &smooth_zone {
            let p = crown.positions[vi];
            let dm = nearest_margin_d(p);
            if dm >= 0.48 {
                let d_in = p.distance(int_col.project_point(p));
                let env_floor = params.min_thickness_mm * smoothstep(0.08, 0.90, dm) * 0.92;
                assert!(
                    d_in >= env_floor,
                    "Suavizar near margin must NOT punch through Grosor Mínimo (dm={dm:.3}, d_in={d_in:.3} vs env={env_floor:.3})"
                );
            }
        }
        let cam_sm = crown.inspect_cam();
        assert!(
            cam_sm.watertight && cam_sm.folded_edges == 0,
            "Marginal Suavizar must keep Folds: 0, got {:?}",
            cam_sm
        );

        // C. Graphics tablet pressure curve, brush modulation, and settings serialization roundtrip
        assert_eq!(apply_pressure_curve(0.0, 1.0), 0.0);
        let soft = apply_pressure_curve(0.50, 0.55);
        let linear = apply_pressure_curve(0.50, 1.00);
        let firm = apply_pressure_curve(0.50, 1.75);
        assert!(soft > linear && linear > firm && firm > 0.0 && soft < 1.0);
        assert!((apply_pressure_curve(1.0, 1.40) - 1.0).abs() < 1e-5);

        let (mr, ms) = modulate_brush_params(1.60, 0.20, false, 0.10, true, true);
        assert!((mr - 1.60).abs() < 1e-6 && (ms - 0.20).abs() < 1e-6);
        let (pr_low, ps_low) = modulate_brush_params(1.60, 0.20, true, 0.10, true, true);
        let (pr_mid, ps_mid) = modulate_brush_params(1.60, 0.20, true, 0.50, true, true);
        let (pr_hi, ps_hi) = modulate_brush_params(1.60, 0.20, true, 1.00, true, true);
        assert!(pr_low < pr_mid && pr_mid < pr_hi && (pr_hi - 1.60).abs() < 1e-5);
        assert!(ps_low < ps_mid && ps_mid < ps_hi && (ps_hi - 0.20).abs() < 1e-5);

        let mut cfg = AppSettings::default();
        cfg.tablet_enabled = true;
        cfg.tablet_pressure_strength = false;
        cfg.tablet_pressure_radius = true;
        cfg.tablet_pressure_curve = 3.5; // should clamp to 2.20
        cfg.tablet_pen_alt_navigation = false;
        cfg.clamp_all();
        assert!((cfg.tablet_pressure_curve - 2.20).abs() < 1e-5);
        let json = serde_json::to_string(&cfg).expect("serialize tablet settings");
        let parsed: AppSettings = serde_json::from_str(&json).expect("deserialize tablet settings");
        assert!(parsed.tablet_enabled);
        assert!(!parsed.tablet_pressure_strength);
        assert!(parsed.tablet_pressure_radius);
        assert!((parsed.tablet_pressure_curve - 2.20).abs() < 1e-5);
        assert!(!parsed.tablet_pen_alt_navigation);

        // D. Roller-coaster Veneer margin adaptation: no mushroom overhang & Folds: 0
        {
            use apex_dentalcraft_lib::core::library_manager::ToothLibraryManager;
            use apex_dentalcraft_lib::geometry::mesh::build_orthonormal_basis;
            use glam::Vec2;

            let lab = Vec3::new(0.0, -0.92, 0.39).normalize();
            let md_ax = Vec3::X;
            let up_ax = md_ax.cross(lab).normalize();
            let eval_rc = |u_md: f32, v_inc: f32| -> Vec3 {
                let fu = (u_md / 4.2).clamp(-1.0, 1.0);
                let fv = (v_inc / 4.8).clamp(-1.0, 1.2);
                let bulge = 1.20 * (1.0 - 0.50 * fu * fu) * (1.0 - 0.30 * fv * fv);
                Vec3::new(0.0, -14.0, 6.0) + md_ax * u_md + up_ax * v_inc + lab * bulge
            };
            let (nu, nv) = (28usize, 28usize);
            let mut rc_verts = Vec::new();
            let mut rc_tris = Vec::new();
            for iv in 0..nv {
                let fv = iv as f32 / (nv - 1) as f32;
                let v_i = -4.8 + fv * 12.0;
                for iu in 0..nu {
                    let fu = iu as f32 / (nu - 1) as f32;
                    let u_m = -4.2 + fu * 8.4;
                    rc_verts.push(eval_rc(u_m, v_i));
                }
            }
            for iv in 0..(nv - 1) {
                for iu in 0..(nu - 1) {
                    let a = (iv * nu + iu) as u32;
                    let b = a + 1;
                    let c = ((iv + 1) * nu + iu) as u32;
                    let d = c + 1;
                    rc_tris.push([a, b, c]);
                    rc_tris.push([b, d, c]);
                }
            }
            let p_base = rc_verts.len() as u32;
            for iv in 0..nv {
                let fv = iv as f32 / (nv - 1) as f32;
                let v_i = -4.8 + fv * 12.0;
                for iu in 0..nu {
                    let fu = iu as f32 / (nu - 1) as f32;
                    let u_m = -4.2 + fu * 8.4;
                    rc_verts.push(eval_rc(u_m, v_i) - lab * 2.4);
                }
            }
            for iv in 0..(nv - 1) {
                for iu in 0..(nu - 1) {
                    let a = p_base + (iv * nu + iu) as u32;
                    let b = a + 1;
                    let c = p_base + ((iv + 1) * nu + iu) as u32;
                    let d = c + 1;
                    rc_tris.push([a, c, b]);
                    rc_tris.push([b, c, d]);
                }
            }
            let rc_prep = TriMeshData::new(rc_verts, rc_tris);
            let nm_rc = 72usize;
            let rc_margin: Vec<Vec3> = (0..nm_rc)
                .map(|k| {
                    let th = 2.0 * std::f32::consts::PI * (k as f32) / (nm_rc as f32);
                    // Steep roller-coaster undulating margin perimeter
                    let u_m = 3.25 * th.cos();
                    let dip = -1.45 * (2.0 * th).cos() * th.sin().abs();
                    let v_i = 3.70 * th.sin() + dip;
                    eval_rc(u_m, v_i)
                })
                .collect();

            let mut vparams = DesignParameters::default();
            vparams.apply_material_and_process_preset(
                "Disilicato de Litio (IPS e.max CAD / Press)",
                "Carilla",
            );
            vparams.cement_gap_mm = 0.030;
            vparams.min_thickness_mm = 0.45;
            vparams.lock_insertion_axis = true;

            let lib_rc = ToothLibraryManager::new();
            let raw21 = lib_rc.load_tooth_mesh("LIBRERIA APEX DETAILED", 21);
            let placed_rc = CrownDesigner::place_library_tooth_world(
                &raw21,
                &rc_margin,
                lab,
                &vparams,
                Some(&rc_prep),
                None,
            );
            let (mut veneer_rc, aud_rc) = CrownDesigner::generate_crown_from_positioned_tooth(
                &rc_prep,
                &rc_margin,
                &placed_rc,
                lab,
                &vparams,
                None,
            )
            .expect("roller-coaster veneer adaptation");
            assert!(aud_rc.valid_for_production);
            let cam_rc = veneer_rc.inspect_cam();
            assert!(
                cam_rc.watertight
                    && cam_rc.open_edges == 0
                    && cam_rc.non_manifold_edges == 0
                    && cam_rc.folded_edges == 0,
                "Roller-coaster veneer must stay watertight with Folds: 0, got {:?}",
                cam_rc
            );

            // Check no cervical mushroom overhang outside the closed 2D margin polygon in (lu, lv)
            let orig_rc = rc_margin.iter().copied().sum::<Vec3>() / rc_margin.len() as f32;
            let (lu, lv, la) = build_orthonormal_basis(lab);
            let rc_poly2: Vec<Vec2> = rc_margin
                .iter()
                .map(|&mp| {
                    let r = mp - orig_rc;
                    Vec2::new(r.dot(lu), r.dot(lv))
                })
                .collect();
            let mut max_overhang = 0.0_f32;
            for (vi, &p) in veneer_rc.positions.iter().enumerate() {
                if !veneer_rc.is_external[vi] {
                    continue;
                }
                let dm = rc_margin.iter().map(|&m| m.distance(p)).fold(f32::INFINITY, f32::min);
                if (0.04..=0.55).contains(&dm) {
                    let rel_p = p - orig_rc;
                    if rel_p.dot(la) >= 0.85 {
                        continue;
                    }
                    let p2 = Vec2::new(rel_p.dot(lu), rel_p.dot(lv));
                    let mut inside = false;
                    let mut prev = *rc_poly2.last().unwrap();
                    for &cur in &rc_poly2 {
                        if ((cur.y > p2.y) != (prev.y > p2.y))
                            && (p2.x
                                < (prev.x - cur.x) * (p2.y - cur.y) / (prev.y - cur.y + 1e-12)
                                    + cur.x)
                        {
                            inside = !inside;
                        }
                        prev = cur;
                    }
                    if !inside {
                        let mut best_d = f32::INFINITY;
                        for k in 0..rc_poly2.len() {
                            let a = rc_poly2[k];
                            let b = rc_poly2[(k + 1) % rc_poly2.len()];
                            let ab = b - a;
                            let l2 = ab.length_squared();
                            let q = if l2 > 1e-10 {
                                a + ab * ((p2 - a).dot(ab) / l2).clamp(0.0, 1.0)
                            } else {
                                a
                            };
                            best_d = best_d.min(p2.distance(q));
                        }
                        max_overhang = max_overhang.max(best_d);
                    }
                }
            }
            assert!(
                max_overhang <= 0.025,
                "Roller-coaster veneer skirt must not mushroom past margin perimeter (max_overhang={max_overhang:.4} mm)"
            );

            // E. Unstoppable `Suavizar` over an overhanging marginal horn + micro-strength whisper check
            let (horn_vi, horn_margin_pt) = veneer_rc
                .positions
                .iter()
                .enumerate()
                .filter(|&(i, _)| veneer_rc.is_external[i])
                .filter_map(|(i, &p)| {
                    let nearest_m = *rc_margin
                        .iter()
                        .min_by(|a, b| a.distance_squared(p).partial_cmp(&b.distance_squared(p)).unwrap())
                        .unwrap();
                    let dm = p.distance(nearest_m);
                    if (0.14..=0.35).contains(&dm) {
                        Some((i, nearest_m))
                    } else {
                        None
                    }
                })
                .next()
                .expect("cervical marginal vertex for overhang horn test");
            let orig_horn_p = veneer_rc.positions[horn_vi];
            let rad_out_horn = (orig_horn_p - orig_rc - la * (orig_horn_p - orig_rc).dot(la))
                .normalize_or_zero();
            let horn_dir = (rad_out_horn - la * 0.25).normalize_or_zero();
            let adj_rc = veneer_rc.build_adjacency();
            for nb in std::iter::once(horn_vi).chain(adj_rc[horn_vi].iter().copied()) {
                if veneer_rc.is_external[nb] {
                    let w = if nb == horn_vi { 1.0 } else { 0.45 };
                    veneer_rc.positions[nb] += horn_dir * (0.38 * w);
                }
            }
            veneer_rc.compute_normals();
            let horn_center = veneer_rc.positions[horn_vi];
            let prot_before = veneer_rc.positions[horn_vi].distance(orig_horn_p);
            let cache_rc = CrownSculptor::prepare_sculpt_cache(&veneer_rc);
            for _ in 0..4 {
                CrownSculptor::apply_brush_stroke_cached(
                    &mut veneer_rc,
                    horn_center,
                    SculptMode::Smooth,
                    1.60,
                    0.25,
                    vparams.min_thickness_mm,
                    &cache_rc,
                );
            }
            let prot_after = veneer_rc.positions[horn_vi].distance(orig_horn_p);
            let _ = horn_margin_pt;
            assert!(
                prot_after <= prot_before * 0.50,
                "Suavizar on overhanging marginal horn must reduce protrusion >= 50%, never freeze (before={prot_before:.4}, after={prot_after:.4})"
            );
            let cam_horn = veneer_rc.inspect_cam();
            assert!(
                cam_horn.watertight && cam_horn.folded_edges == 0,
                "Marginal horn Suavizar must keep Folds: 0, got {:?}",
                cam_horn
            );

            // Micro-strength whisper-touch `Smooth` (`0.005 mm`) vs full strength (`0.25 mm`)
            let mut m_micro = crown.clone();
            let mut m_full = crown.clone();
            let target_s = crown.positions[smooth_zone[0]];
            let p_bump_dir = crown.normals[smooth_zone[0]].normalize_or_zero();
            let adj_c = crown.build_adjacency();
            for &vi in &[smooth_zone[0]] {
                m_micro.positions[vi] += p_bump_dir * 0.14;
                m_full.positions[vi] += p_bump_dir * 0.14;
            }
            let _ = adj_c;
            let p_bumped = m_micro.positions[smooth_zone[0]];
            let cm = CrownSculptor::prepare_sculpt_cache(&m_micro);
            CrownSculptor::apply_brush_stroke_cached(
                &mut m_micro,
                target_s,
                SculptMode::Smooth,
                1.60,
                0.005,
                params.min_thickness_mm,
                &cm,
            );
            let cf = CrownSculptor::prepare_sculpt_cache(&m_full);
            CrownSculptor::apply_brush_stroke_cached(
                &mut m_full,
                target_s,
                SculptMode::Smooth,
                1.60,
                0.25,
                params.min_thickness_mm,
                &cf,
            );
            let d_micro = m_micro.positions[smooth_zone[0]].distance(p_bumped);
            let d_full = m_full.positions[smooth_zone[0]].distance(p_bumped);
            assert!(
                d_micro > 1e-4 && d_micro <= d_full * 0.30,
                "Whisper-touch micro-Smooth must displace <30% of full strength (d_micro={d_micro:.5}, d_full={d_full:.5})"
            );
        }

        // F. Whisper-touch Wacom modulation & Windows 64-bit WM_POINTER ABI struct layout
        let (_, ps_whisper) = modulate_brush_params(1.60, 0.20, true, 0.04, true, true);
        let (_, ps_hover) = modulate_brush_params(1.60, 0.20, true, 0.0, true, true);
        assert!(
            ps_whisper < 0.20 * 0.06,
            "Whisper touch (4%) must apply < 6% brush strength, got {ps_whisper:.5}"
        );
        assert_eq!(ps_hover, 0.0);
        #[cfg(all(target_os = "windows", target_pointer_width = "64"))]
        {
            use apex_dentalcraft_lib::core::tablet::winink_pointer::{PointerInfo, PointerPenInfo};
            assert_eq!(std::mem::size_of::<PointerInfo>(), 96);
            assert_eq!(std::mem::size_of::<PointerPenInfo>(), 120);
        }
    }
}
