//! Soporte multiplataforma para Tabletas Gráficas y Lápiz Digital con Sensibilidad de Presión.
//!
//! - **Windows Ink / Lápiz nativo (`PT_PEN`)**, **macOS** y **Linux (X11/Wayland)**: lee
//!   directamente `egui::Event::Touch` con fuerza normalizada (`force: Option<f32>`) y muestras
//!   sub-cuadro de alta frecuencia.
//! - **WinTab clásico (`wintab32.dll` en Windows)**: carga dinámica en tiempo de ejecución sin
//!   dependencias ni fallos cuando el controlador de tableta gráfica (Wacom / Huion / XP-Pen)
//!   no está instalado o trabaja con Windows Ink desactivado.

#[derive(Debug, Clone, Copy)]
pub struct TabletStrokeSample {
    pub pos: egui::Pos2,
    pub pressure: f32,
}

#[derive(Debug, Clone)]
pub struct TabletFrameSnapshot {
    pub pen_active: bool,
    pub backend_name: &'static str,
    pub raw_pressure: f32,
    pub effective_pressure: f32,
    pub stroke_samples: Vec<TabletStrokeSample>,
}

impl Default for TabletFrameSnapshot {
    fn default() -> Self {
        Self {
            pen_active: false,
            backend_name: "Mouse",
            raw_pressure: 0.0,
            effective_pressure: 1.0,
            stroke_samples: Vec::new(),
        }
    }
}

/// Remapea la presión bruta `[0..1]` con zona muerta inicial y exponente gamma (`0.40..=2.20`).
/// - `curve_gamma < 1.0`: respuesta suave (alcanza presión alta con toque ligero).
/// - `curve_gamma == 1.0`: respuesta lineal 1:1.
/// - `curve_gamma > 1.0`: respuesta firme (mayor control fino antes de presión máxima).
#[inline]
pub fn apply_pressure_curve(raw_pressure: f32, curve_gamma: f32) -> f32 {
    if !raw_pressure.is_finite() {
        return 0.0;
    }
    let p = ((raw_pressure - 0.005) / 0.985).clamp(0.0, 1.0);
    if p <= 0.0 {
        0.0
    } else {
        p.powf(curve_gamma.clamp(0.40, 2.20))
    }
}

/// Convierte intensidad intuitiva en porcentaje (`1.0..=100.0`) a parámetro interno de fuerza (`mm`),
/// concentrando resolución fina en el rango bajo (`1–35%`) y un flujo natural en el tramo medio (`35–60%`).
#[inline]
pub fn percent_to_strength_mm(pct: f32) -> f32 {
    let u = (pct.clamp(1.0, 100.0) / 100.0).powf(1.65);
    0.0025 + 0.125 * u
}

/// Convierte fuerza interna (`mm`) a porcentaje intuitivo (`1.0..=100.0`) para los deslizadores UI.
#[inline]
pub fn strength_mm_to_percent(mm: f32) -> f32 {
    let norm = ((mm - 0.0025).max(0.0) / 0.125).clamp(0.0, 1.0);
    (norm.powf(1.0 / 1.65) * 100.0).clamp(1.0, 100.0)
}

/// Modula radio y fuerza del pincel según presión del lápiz cuando `pen_active == true`.
/// Con ratón tradicional (`pen_active == false`), devuelve los parámetros base sin cambios.
#[inline]
pub fn modulate_brush_params(
    base_radius_mm: f32,
    base_strength_mm: f32,
    pen_active: bool,
    effective_pressure: f32,
    affect_strength: bool,
    affect_radius: bool,
) -> (f32, f32) {
    if !pen_active {
        return (base_radius_mm, base_strength_mm);
    }
    if effective_pressure <= 1e-4 {
        let r_hover = if affect_radius {
            (base_radius_mm * 0.25).max(0.10)
        } else {
            base_radius_mm
        };
        return (r_hover, 0.0);
    }
    let p = effective_pressure.clamp(0.002, 1.0);
    let r = if affect_radius {
        (base_radius_mm * (0.25 + 0.75 * p.powf(0.75))).max(0.10)
    } else {
        base_radius_mm
    };
    let s = if affect_strength {
        let p_s = 0.08 * p + 0.34 * p * p + 0.58 * p * p * p;
        (base_strength_mm * (0.006 + 0.994 * p_s)).max(0.0005)
    } else {
        base_strength_mm
    };
    (r, s)
}

#[cfg(target_os = "windows")]
#[allow(dead_code)]
pub mod winink_pointer {
    use std::ffi::c_void;
    use std::mem::size_of;
    use std::sync::{Mutex, OnceLock};

    const WM_MOUSEMOVE: u32 = 0x0200;
    const WM_LBUTTONDOWN: u32 = 0x0201;
    const WM_POINTERUPDATE: u32 = 0x0245;
    const WM_POINTERDOWN: u32 = 0x0246;
    const WM_POINTERUP: u32 = 0x0247;
    const WM_POINTERENTER: u32 = 0x0249;
    const WM_POINTERLEAVE: u32 = 0x024A;

    const POINTER_FLAG_INRANGE: u32 = 0x0002;
    const POINTER_FLAG_INCONTACT: u32 = 0x0004;
    const PEN_MASK_PRESSURE: u32 = 0x0001;
    const MI_WP_MASK: u32 = 0xFFFF_FF00;
    const MI_WP_SIGNATURE: u32 = 0xFF51_5700;
    const SUBCLASS_UID: usize = 0xA9E4_7AB1;

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    pub struct PointI32 {
        pub x: i32,
        pub y: i32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    pub struct PointerInfo {
        pub pointer_type: u32,
        pub pointer_id: u32,
        pub frame_id: u32,
        pub pointer_flags: u32,
        pub source_device: isize,
        pub hwnd_target: isize,
        pub pt_pixel_location: PointI32,
        pub pt_himetric_location: PointI32,
        pub pt_pixel_location_raw: PointI32,
        pub pt_himetric_location_raw: PointI32,
        pub dw_time: u32,
        pub history_count: u32,
        pub input_data: i32,
        pub dw_key_states: u32,
        pub performance_count: u64,
        pub button_change_type: i32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    pub struct PointerPenInfo {
        pub pointer_info: PointerInfo,
        pub pen_flags: u32,
        pub pen_mask: u32,
        pub pressure: u32,
        pub rotation: u32,
        pub tilt_x: i32,
        pub tilt_y: i32,
    }

    type FnGetPointerPenInfo = unsafe extern "system" fn(u32, *mut PointerPenInfo) -> i32;
    type FnGetPointerPenInfoHistory =
        unsafe extern "system" fn(u32, *mut u32, *mut PointerPenInfo) -> i32;
    type FnScreenToClient = unsafe extern "system" fn(isize, *mut PointI32) -> i32;
    type FnGetMessageExtraInfo = unsafe extern "system" fn() -> isize;
    type FnGetActiveWindow = unsafe extern "system" fn() -> isize;
    type SubclassProc =
        unsafe extern "system" fn(isize, u32, usize, isize, usize, usize) -> isize;
    type FnSetWindowSubclass =
        unsafe extern "system" fn(isize, SubclassProc, usize, usize) -> i32;
    type FnDefSubclassProc =
        unsafe extern "system" fn(isize, u32, usize, isize) -> isize;

    #[link(name = "kernel32")]
    extern "system" {
        fn LoadLibraryA(lp_lib_file_name: *const u8) -> isize;
        fn GetProcAddress(h_module: isize, lp_proc_name: *const u8) -> *const c_void;
    }

    struct WinInkApi {
        get_pen_info: FnGetPointerPenInfo,
        get_pen_history: Option<FnGetPointerPenInfoHistory>,
        screen_to_client: FnScreenToClient,
        get_extra_info: Option<FnGetMessageExtraInfo>,
        get_active_window: FnGetActiveWindow,
        set_window_subclass: FnSetWindowSubclass,
        def_subclass_proc: FnDefSubclassProc,
    }

    struct WinInkState {
        hooked_hwnd: isize,
        in_range: bool,
        in_contact: bool,
        pen_recent_ticks: u8,
        current_pressure: f32,
        min_contact_raw: f32,
        last_pointer_time: Option<std::time::Instant>,
        samples: Vec<(f32, f32, f32)>,
    }

    impl Default for WinInkState {
        fn default() -> Self {
            Self {
                hooked_hwnd: 0,
                in_range: false,
                in_contact: false,
                pen_recent_ticks: 0,
                current_pressure: 0.0,
                min_contact_raw: 0.10,
                last_pointer_time: None,
                samples: Vec::new(),
            }
        }
    }

    static API: OnceLock<Option<WinInkApi>> = OnceLock::new();
    static STATE: OnceLock<Mutex<WinInkState>> = OnceLock::new();

    fn get_api() -> Option<&'static WinInkApi> {
        API.get_or_init(|| unsafe {
            let user32 = LoadLibraryA(b"user32.dll\0".as_ptr());
            let comctl32 = LoadLibraryA(b"comctl32.dll\0".as_ptr());
            if user32 == 0 || comctl32 == 0 {
                return None;
            }
            let p_pen = GetProcAddress(user32, b"GetPointerPenInfo\0".as_ptr());
            let p_hist = GetProcAddress(user32, b"GetPointerPenInfoHistory\0".as_ptr());
            let p_stc = GetProcAddress(user32, b"ScreenToClient\0".as_ptr());
            let p_extra = GetProcAddress(user32, b"GetMessageExtraInfo\0".as_ptr());
            let p_act = GetProcAddress(user32, b"GetActiveWindow\0".as_ptr());
            let p_sub = GetProcAddress(comctl32, b"SetWindowSubclass\0".as_ptr());
            let p_def = GetProcAddress(comctl32, b"DefSubclassProc\0".as_ptr());
            if p_pen.is_null()
                || p_stc.is_null()
                || p_act.is_null()
                || p_sub.is_null()
                || p_def.is_null()
            {
                return None;
            }
            Some(WinInkApi {
                get_pen_info: std::mem::transmute(p_pen),
                get_pen_history: if p_hist.is_null() {
                    None
                } else {
                    Some(std::mem::transmute(p_hist))
                },
                screen_to_client: std::mem::transmute(p_stc),
                get_extra_info: if p_extra.is_null() {
                    None
                } else {
                    Some(std::mem::transmute(p_extra))
                },
                get_active_window: std::mem::transmute(p_act),
                set_window_subclass: std::mem::transmute(p_sub),
                def_subclass_proc: std::mem::transmute(p_def),
            })
        })
        .as_ref()
    }

    fn state_lock() -> &'static Mutex<WinInkState> {
        STATE.get_or_init(|| Mutex::new(WinInkState::default()))
    }

    unsafe extern "system" fn pointer_subclass_proc(
        hwnd: isize,
        msg: u32,
        wparam: usize,
        lparam: isize,
        _uid: usize,
        _ref_data: usize,
    ) -> isize {
        let Some(api) = get_api() else {
            return 0;
        };

        match msg {
            WM_POINTERENTER | WM_POINTERLEAVE | WM_POINTERUPDATE | WM_POINTERDOWN
            | WM_POINTERUP => {
                let pointer_id = (wparam as u32) & 0xFFFF;
                let mut pen_info = PointerPenInfo::default();
                if (api.get_pen_info)(pointer_id, &mut pen_info) != 0 {
                    if let Ok(mut st) = state_lock().lock() {
                        st.last_pointer_time = Some(std::time::Instant::now());
                        if msg == WM_POINTERLEAVE {
                            st.in_range = false;
                            st.in_contact = false;
                            st.current_pressure = 0.0;
                        } else if msg == WM_POINTERUP {
                            st.in_range = (pen_info.pointer_info.pointer_flags
                                & POINTER_FLAG_INRANGE)
                                != 0;
                            st.in_contact = false;
                            st.current_pressure = 0.0;
                            st.pen_recent_ticks = 45;
                        } else {
                            let flags = pen_info.pointer_info.pointer_flags;
                            let in_range = (flags & POINTER_FLAG_INRANGE) != 0;
                            let in_contact = (flags & POINTER_FLAG_INCONTACT) != 0;
                            let mut cal_floor = 0.0_f32;
                            let raw_p = if !in_contact {
                                0.0
                            } else if (pen_info.pen_mask & PEN_MASK_PRESSURE) != 0 {
                                let hw_raw = (pen_info.pressure as f32 / 1024.0).clamp(0.001, 1.0);
                                st.min_contact_raw = st.min_contact_raw.min(hw_raw).clamp(0.001, 0.20);
                                cal_floor = (st.min_contact_raw * 0.82).clamp(0.0, 0.16);
                                ((hw_raw - cal_floor) / (1.0 - cal_floor)).clamp(0.002, 1.0)
                            } else {
                                0.5
                            };
                            st.in_range = in_range;
                            st.in_contact = in_contact;
                            st.current_pressure = raw_p;
                            st.pen_recent_ticks = 45;

                            if (msg == WM_POINTERDOWN || msg == WM_POINTERUPDATE) && in_contact {
                                let hist_req =
                                    (pen_info.pointer_info.history_count as usize).clamp(1, 32);
                                let mut pushed = false;
                                if let Some(fn_hist) = api.get_pen_history {
                                    if hist_req > 1 {
                                        let mut buf = [PointerPenInfo::default(); 32];
                                        let mut cnt = hist_req as u32;
                                        if (fn_hist)(pointer_id, &mut cnt, buf.as_mut_ptr()) != 0
                                            && cnt > 0
                                        {
                                            let n = (cnt as usize).min(32);
                                            for idx in (0..n).rev() {
                                                let item = buf[idx];
                                                let mut pt =
                                                    item.pointer_info.pt_pixel_location;
                                                let _ = (api.screen_to_client)(hwnd, &mut pt);
                                                let item_p = if (item.pen_mask & PEN_MASK_PRESSURE)
                                                    != 0
                                                {
                                                    let hw_i = (item.pressure as f32 / 1024.0)
                                                        .clamp(0.001, 1.0);
                                                    ((hw_i - cal_floor) / (1.0 - cal_floor))
                                                        .clamp(0.002, 1.0)
                                                } else {
                                                    raw_p
                                                };
                                                st.samples.push((
                                                    pt.x as f32,
                                                    pt.y as f32,
                                                    item_p,
                                                ));
                                            }
                                            pushed = true;
                                        }
                                    }
                                }
                                if !pushed {
                                    let mut pt = pen_info.pointer_info.pt_pixel_location;
                                    let _ = (api.screen_to_client)(hwnd, &mut pt);
                                    st.samples.push((pt.x as f32, pt.y as f32, raw_p));
                                }
                                if st.samples.len() > 64 {
                                    let drop_n = st.samples.len() - 64;
                                    st.samples.drain(0..drop_n);
                                }
                            }
                        }
                    }
                }
            }
            WM_MOUSEMOVE | WM_LBUTTONDOWN => {
                if let Some(fn_extra) = api.get_extra_info {
                    let extra = (fn_extra)() as usize;
                    if ((extra as u32) & MI_WP_MASK) != MI_WP_SIGNATURE {
                        if let Ok(mut st) = state_lock().lock() {
                            let recent_pen = st.in_contact
                                || st.in_range
                                || st
                                    .last_pointer_time
                                    .map(|t| t.elapsed().as_millis() < 350)
                                    .unwrap_or(false);
                            if !recent_pen {
                                st.in_range = false;
                                st.in_contact = false;
                                st.pen_recent_ticks = 0;
                                st.current_pressure = 0.0;
                                st.samples.clear();
                            }
                        }
                    }
                }
            }
            _ => {}
        }

        let _ = size_of::<PointerPenInfo>();
        (api.def_subclass_proc)(hwnd, msg, wparam, lparam)
    }

    pub fn ensure_hooked() {
        let Some(api) = get_api() else {
            return;
        };
        let hwnd = unsafe { (api.get_active_window)() };
        if hwnd == 0 {
            return;
        }
        if let Ok(mut st) = state_lock().lock() {
            if st.hooked_hwnd == hwnd {
                return;
            }
            let ok = unsafe {
                (api.set_window_subclass)(hwnd, pointer_subclass_proc, SUBCLASS_UID, 0)
            };
            if ok != 0 {
                st.hooked_hwnd = hwnd;
            }
        }
    }

    pub fn poll_frame(
        pixels_per_point: f32,
        curve_gamma: f32,
    ) -> Option<(bool, bool, f32, Vec<super::TabletStrokeSample>)> {
        let ppp = pixels_per_point.max(0.5);
        let Ok(mut st) = state_lock().lock() else {
            return None;
        };
        if !st.in_range && !st.in_contact && st.pen_recent_ticks > 0 {
            st.pen_recent_ticks -= 1;
        }
        let active = st.in_contact || st.in_range || st.pen_recent_ticks > 0;
        let samples = std::mem::take(&mut st.samples)
            .into_iter()
            .map(|(px, py, raw_p)| super::TabletStrokeSample {
                pos: egui::pos2(px / ppp, py / ppp),
                pressure: super::apply_pressure_curve(raw_p, curve_gamma),
            })
            .collect();
        if !active {
            return None;
        }
        Some((st.in_contact, true, st.current_pressure, samples))
    }
}

#[cfg(target_os = "windows")]
#[allow(dead_code)]
mod wintab_win {
    use std::ffi::c_void;
    use std::mem::{size_of, MaybeUninit};

    const WTI_DEFCONTEXT: u32 = 3;
    const WTI_DEFSYSCTX: u32 = 4;
    const WTI_DEVICES: u32 = 100;
    const DVC_NPRESSURE: u32 = 15;
    const CXO_SYSTEM: u32 = 0x0001;
    const PK_BUTTONS: u32 = 0x0040;
    const PK_NORMAL_PRESSURE: u32 = 0x0400;

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct WtAxis {
        ax_min: i32,
        ax_max: i32,
        ax_units: u32,
        ax_resolution: u32,
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct LogContextA {
        lc_name: [u8; 40],
        lc_options: u32,
        lc_status: u32,
        lc_locks: u32,
        lc_msg_base: u32,
        lc_device: u32,
        lc_pkt_rate: u32,
        lc_pkt_data: u32,
        lc_pkt_mode: u32,
        lc_move_mask: u32,
        lc_btn_dn_mask: u32,
        lc_btn_up_mask: u32,
        lc_in_org_x: i32,
        lc_in_org_y: i32,
        lc_in_org_z: i32,
        lc_in_ext_x: i32,
        lc_in_ext_y: i32,
        lc_in_ext_z: i32,
        lc_out_org_x: i32,
        lc_out_org_y: i32,
        lc_out_org_z: i32,
        lc_out_ext_x: i32,
        lc_out_ext_y: i32,
        lc_out_ext_z: i32,
        lc_sens_x: u32,
        lc_sens_y: u32,
        lc_sens_z: u32,
        lc_sys_mode: i32,
        lc_sys_org_x: i32,
        lc_sys_org_y: i32,
        lc_sys_ext_x: i32,
        lc_sys_ext_y: i32,
        lc_sys_sens_x: u32,
        lc_sys_sens_y: u32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct WtPacket {
        pk_buttons: u32,
        pk_normal_pressure: u32,
    }

    type FnWtInfoA = unsafe extern "system" fn(u32, u32, *mut c_void) -> u32;
    type FnWtOpenA = unsafe extern "system" fn(isize, *const LogContextA, i32) -> isize;
    type FnWtClose = unsafe extern "system" fn(isize) -> i32;
    type FnWtPacketsGet = unsafe extern "system" fn(isize, i32, *mut c_void) -> i32;

    #[link(name = "kernel32")]
    extern "system" {
        fn LoadLibraryA(lp_lib_file_name: *const u8) -> isize;
        fn FreeLibrary(h_lib_module: isize) -> i32;
        fn GetProcAddress(h_module: isize, lp_proc_name: *const u8) -> *const c_void;
    }

    #[link(name = "user32")]
    extern "system" {
        fn GetActiveWindow() -> isize;
    }

    pub struct WinTabState {
        dll: isize,
        hctx: isize,
        tried_hwnd: isize,
        min_pressure: i32,
        pressure_span: i32,
        wt_info: FnWtInfoA,
        wt_open: FnWtOpenA,
        wt_close: FnWtClose,
        wt_packets_get: FnWtPacketsGet,
    }

    impl WinTabState {
        pub fn try_load() -> Option<Self> {
            unsafe {
                let dll = LoadLibraryA(b"wintab32.dll\0".as_ptr());
                if dll == 0 {
                    return None;
                }
                let p_info = GetProcAddress(dll, b"WTInfoA\0".as_ptr());
                let p_open = GetProcAddress(dll, b"WTOpenA\0".as_ptr());
                let p_close = GetProcAddress(dll, b"WTClose\0".as_ptr());
                let p_pkts = GetProcAddress(dll, b"WTPacketsGet\0".as_ptr());
                if p_info.is_null() || p_open.is_null() || p_close.is_null() || p_pkts.is_null() {
                    let _ = FreeLibrary(dll);
                    return None;
                }
                let wt_info: FnWtInfoA = std::mem::transmute(p_info);
                let wt_open: FnWtOpenA = std::mem::transmute(p_open);
                let wt_close: FnWtClose = std::mem::transmute(p_close);
                let wt_packets_get: FnWtPacketsGet = std::mem::transmute(p_pkts);

                let mut axis = MaybeUninit::<WtAxis>::zeroed();
                let ok_axis = wt_info(WTI_DEVICES, DVC_NPRESSURE, axis.as_mut_ptr() as *mut c_void);
                let (min_pressure, pressure_span) = if ok_axis >= size_of::<WtAxis>() as u32 {
                    let ax = axis.assume_init();
                    (ax.ax_min, (ax.ax_max - ax.ax_min).max(1))
                } else {
                    (0, 1023)
                };

                let mut st = Self {
                    dll,
                    hctx: 0,
                    tried_hwnd: 0,
                    min_pressure,
                    pressure_span,
                    wt_info,
                    wt_open,
                    wt_close,
                    wt_packets_get,
                };
                st.ensure_open();
                Some(st)
            }
        }

        fn ensure_open(&mut self) {
            if self.hctx != 0 {
                return;
            }
            unsafe {
                let hwnd = GetActiveWindow();
                if hwnd == 0 || hwnd == self.tried_hwnd {
                    return;
                }
                self.tried_hwnd = hwnd;

                let mut lc = MaybeUninit::<LogContextA>::zeroed();
                let mut got = (self.wt_info)(WTI_DEFSYSCTX, 0, lc.as_mut_ptr() as *mut c_void);
                if got < size_of::<LogContextA>() as u32 {
                    got = (self.wt_info)(WTI_DEFCONTEXT, 0, lc.as_mut_ptr() as *mut c_void);
                }
                if got < size_of::<LogContextA>() as u32 {
                    return;
                }
                let mut ctx = lc.assume_init();
                ctx.lc_options |= CXO_SYSTEM;
                ctx.lc_pkt_data = PK_BUTTONS | PK_NORMAL_PRESSURE;
                ctx.lc_pkt_mode = 0;
                ctx.lc_move_mask = PK_BUTTONS | PK_NORMAL_PRESSURE;
                self.hctx = (self.wt_open)(hwnd, &ctx, 1);
            }
        }

        /// Drena paquetes pendientes y devuelve `Some((pressure_0_1, any_button_or_tip_down))` si hubo datos.
        pub fn poll_latest(&mut self) -> Option<(f32, bool)> {
            self.ensure_open();
            if self.hctx == 0 {
                return None;
            }
            let mut pkts = [WtPacket::default(); 32];
            let count = unsafe {
                (self.wt_packets_get)(self.hctx, pkts.len() as i32, pkts.as_mut_ptr() as *mut c_void)
            };
            if count <= 0 {
                return None;
            }
            let n = (count as usize).min(pkts.len());
            let last = pkts[n - 1];
            let p_norm = ((last.pk_normal_pressure as i32 - self.min_pressure) as f32
                / self.pressure_span as f32)
                .clamp(0.0, 1.0);
            let active = last.pk_buttons != 0 || p_norm > 0.015;
            Some((p_norm, active))
        }
    }

    impl Drop for WinTabState {
        fn drop(&mut self) {
            unsafe {
                if self.hctx != 0 {
                    let _ = (self.wt_close)(self.hctx);
                    self.hctx = 0;
                }
                if self.dll != 0 {
                    let _ = FreeLibrary(self.dll);
                    self.dll = 0;
                }
            }
        }
    }
}

pub struct TabletInputManager {
    touch_stroke_active: bool,
    last_touch_pressure: f32,
    wintab_stroke_active: bool,
    last_wintab_pressure: f32,
    saw_touch_force: bool,
    saw_wintab_data: bool,
    #[cfg(target_os = "windows")]
    wintab: Option<wintab_win::WinTabState>,
    #[cfg(target_os = "windows")]
    wintab_probed: bool,
}

impl Default for TabletInputManager {
    fn default() -> Self {
        Self {
            touch_stroke_active: false,
            last_touch_pressure: 0.0,
            wintab_stroke_active: false,
            last_wintab_pressure: 0.0,
            saw_touch_force: false,
            saw_wintab_data: false,
            #[cfg(target_os = "windows")]
            wintab: None,
            #[cfg(target_os = "windows")]
            wintab_probed: false,
        }
    }
}

impl TabletInputManager {
    pub fn begin_frame(
        &mut self,
        ctx: &egui::Context,
        enabled: bool,
        curve_gamma: f32,
    ) -> TabletFrameSnapshot {
        if !enabled {
            self.touch_stroke_active = false;
            self.wintab_stroke_active = false;
            self.last_touch_pressure = 0.0;
            self.last_wintab_pressure = 0.0;
            #[cfg(target_os = "windows")]
            {
                let _ = winink_pointer::poll_frame(ctx.pixels_per_point(), curve_gamma);
            }
            return TabletFrameSnapshot::default();
        }

        #[cfg(target_os = "windows")]
        {
            winink_pointer::ensure_hooked();
            if !self.wintab_probed {
                self.wintab_probed = true;
                self.wintab = wintab_win::WinTabState::try_load();
            }
        }

        let (events, primary_down, primary_released) = ctx.input(|i| {
            (
                i.events.clone(),
                i.pointer.primary_down(),
                i.pointer.primary_released(),
            )
        });

        let mut stroke_samples = Vec::new();
        let mut frame_touch_force: Option<f32> = None;
        let mut touch_ended_only = false;

        for ev in &events {
            if let egui::Event::Touch {
                phase, pos, force, ..
            } = ev
            {
                match phase {
                    egui::TouchPhase::Start | egui::TouchPhase::Move => {
                        if let Some(f) = *force {
                            self.saw_touch_force = true;
                            let raw = f.clamp(0.0, 1.0);
                            self.touch_stroke_active = true;
                            self.last_touch_pressure = raw;
                            frame_touch_force = Some(raw);
                            stroke_samples.push(TabletStrokeSample {
                                pos: *pos,
                                pressure: apply_pressure_curve(raw, curve_gamma),
                            });
                        }
                    }
                    egui::TouchPhase::End | egui::TouchPhase::Cancel => {
                        touch_ended_only = true;
                    }
                }
            }
        }

        if touch_ended_only || (primary_released && frame_touch_force.is_none()) || !primary_down && frame_touch_force.is_none() {
            if touch_ended_only || !primary_down {
                self.touch_stroke_active = false;
                self.last_touch_pressure = 0.0;
            }
        }

        #[cfg(target_os = "windows")]
        let winink_poll = winink_pointer::poll_frame(ctx.pixels_per_point(), curve_gamma);
        #[cfg(not(target_os = "windows"))]
        let winink_poll: Option<(bool, bool, f32, Vec<TabletStrokeSample>)> = None;

        #[cfg(target_os = "windows")]
        let wintab_poll = self.wintab.as_mut().and_then(|wt| wt.poll_latest());
        #[cfg(not(target_os = "windows"))]
        let wintab_poll: Option<(f32, bool)> = None;

        if let Some((wt_p, wt_active)) = wintab_poll {
            if wt_active || wt_p > 0.015 {
                self.saw_wintab_data = true;
                self.wintab_stroke_active = primary_down || wt_p > 0.015;
                self.last_wintab_pressure = wt_p;
            } else if !primary_down {
                self.wintab_stroke_active = false;
                self.last_wintab_pressure = 0.0;
            }
        } else if !primary_down || primary_released {
            self.wintab_stroke_active = false;
            self.last_wintab_pressure = 0.0;
        }

        let (pen_active, raw_pressure, backend_name, in_contact_now) =
            if let Some(raw) = frame_touch_force {
                let bname = if cfg!(target_os = "windows") {
                    "Windows Ink"
                } else {
                    "Stylus"
                };
                (true, raw, bname, true)
            } else if self.touch_stroke_active && primary_down {
                let bname = if cfg!(target_os = "windows") {
                    "Windows Ink"
                } else {
                    "Stylus"
                };
                (true, self.last_touch_pressure, bname, true)
            } else if let Some((ink_contact, _ink_active, ink_raw, ink_samples)) = winink_poll {
                self.saw_touch_force = true;
                let has_samples = !ink_samples.is_empty();
                if stroke_samples.is_empty() {
                    stroke_samples = ink_samples;
                }
                let in_contact_now = ink_contact || has_samples;
                let eff_raw = if ink_contact {
                    ink_raw
                } else if let Some(last) = stroke_samples.last() {
                    last.pressure
                } else {
                    0.0
                };
                (true, eff_raw, "Windows Ink", in_contact_now)
            } else if self.wintab_stroke_active {
                (true, self.last_wintab_pressure, "WinTab", true)
            } else {
                let idle_backend = if self.saw_touch_force {
                    if cfg!(target_os = "windows") {
                        "Windows Ink"
                    } else {
                        "Stylus"
                    }
                } else if self.saw_wintab_data {
                    "WinTab"
                } else {
                    "Mouse"
                };
                (false, 0.0, idle_backend, false)
            };

        let effective_pressure = if pen_active {
            if in_contact_now {
                apply_pressure_curve(raw_pressure, curve_gamma)
            } else {
                0.0
            }
        } else {
            1.0
        };

        TabletFrameSnapshot {
            pen_active,
            backend_name,
            raw_pressure,
            effective_pressure,
            stroke_samples,
        }
    }
}

/// Dibuja controles compactos de sensibilidad de presión en los paneles de esculpido 3D.
/// Devuelve `true` si el usuario activó o desactivó `press_strength` o `press_radius`.
pub fn draw_brush_tablet_controls(
    ui: &mut egui::Ui,
    snapshot: &TabletFrameSnapshot,
    enabled: bool,
    press_strength: &mut bool,
    press_radius: &mut bool,
) -> bool {
    if !enabled {
        return false;
    }
    let mut changed = false;
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 6.0;
        let lbl_col = if snapshot.pen_active {
            crate::theme::accent_emerald()
        } else {
            crate::theme::text_muted()
        };
        let tag = if snapshot.pen_active {
            let pct = (snapshot.effective_pressure * 100.0).clamp(0.0, 100.0);
            if pct < 10.0 {
                format!("🖊 {:.1}%", pct)
            } else {
                format!("🖊 {:.0}%", pct)
            }
        } else {
            "🖊".to_string()
        };
        ui.label(egui::RichText::new(tag).strong().size(10.0).color(lbl_col))
            .on_hover_text(crate::core::i18n::tr(
                "Sensibilidad de presión de tableta gráfica (Windows Ink / WinTab).",
                "Graphics tablet pen pressure sensitivity (Windows Ink / WinTab).",
                "Sensibilidade de pressão da mesa digitalizadora (Windows Ink / WinTab).",
            ));
        changed |= ui
            .checkbox(
                press_strength,
                crate::core::i18n::tr("P→Fuerza", "P→Strength", "P→Força"),
            )
            .changed();
        changed |= ui
            .checkbox(
                press_radius,
                crate::core::i18n::tr("P→Radio", "P→Radius", "P→Raio"),
            )
            .changed();
    });
    changed
}
