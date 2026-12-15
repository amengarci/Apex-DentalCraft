//! Visual identity of **Apex DentalCraft** supporting Dark (Imperial Plum / Cream)
//! and Light (Warm Cream / Royal Purple accent) themes.

use crate::core::i18n::tr;
use egui::{Color32, CornerRadius, Margin, Stroke, Style, Visuals};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum AppTheme {
    #[default]
    Dark,
    Light,
}

impl AppTheme {
    pub const ALL: [AppTheme; 2] = [AppTheme::Dark, AppTheme::Light];

    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => AppTheme::Light,
            _ => AppTheme::Dark,
        }
    }

    pub fn as_u8(self) -> u8 {
        match self {
            AppTheme::Dark => 0,
            AppTheme::Light => 1,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            AppTheme::Dark => tr(
                "🌙 Oscuro (Ciruela / Crema)",
                "🌙 Dark (Plum / Cream)",
                "🌙 Escuro (Ameixa / Creme)",
            ),
            AppTheme::Light => tr(
                "☀ Claro (Crema / Morado)",
                "☀ Light (Cream / Purple)",
                "☀ Claro (Creme / Roxo)",
            ),
        }
    }
}

/// Subtle default background grid opacity in `[0.05, 0.35]`.
pub const DEFAULT_VIEWPORT_GRID_OPACITY: f32 = 0.14;

static ACTIVE_THEME: AtomicU8 = AtomicU8::new(0);
static SHOW_VIEWPORT_GRID: AtomicBool = AtomicBool::new(false);
static VIEWPORT_GRID_OPACITY_BITS: AtomicU32 = AtomicU32::new(0.14_f32.to_bits());

pub fn set_theme(theme: AppTheme) {
    ACTIVE_THEME.store(theme.as_u8(), Ordering::Relaxed);
}

pub fn current_theme() -> AppTheme {
    AppTheme::from_u8(ACTIVE_THEME.load(Ordering::Relaxed))
}

#[inline]
pub fn is_light() -> bool {
    current_theme() == AppTheme::Light
}

pub fn set_show_viewport_grid(show: bool) {
    SHOW_VIEWPORT_GRID.store(show, Ordering::Relaxed);
}

#[inline]
pub fn show_viewport_grid() -> bool {
    SHOW_VIEWPORT_GRID.load(Ordering::Relaxed)
}

pub fn set_viewport_grid_opacity(opacity: f32) {
    let clamped = opacity.clamp(0.05, 0.35);
    VIEWPORT_GRID_OPACITY_BITS.store(clamped.to_bits(), Ordering::Relaxed);
}

#[inline]
pub fn viewport_grid_opacity() -> f32 {
    f32::from_bits(VIEWPORT_GRID_OPACITY_BITS.load(Ordering::Relaxed)).clamp(0.05, 0.35)
}

// Legacy fixed Dark-theme palette constants kept for backwards compatibility
pub const BG_DEEP: Color32 = Color32::from_rgb(0x12, 0x02, 0x18);
pub const BG_MAIN: Color32 = Color32::from_rgb(0x19, 0x03, 0x21);
pub const BG_PANEL: Color32 = Color32::from_rgb(0x23, 0x06, 0x2E);
pub const BG_CARD: Color32 = Color32::from_rgb(0x2B, 0x07, 0x38);
pub const BG_WIDGET: Color32 = Color32::from_rgb(0x31, 0x0A, 0x40);
pub const BG_WIDGET_HOVER: Color32 = Color32::from_rgb(0x43, 0x10, 0x57);
pub const BORDER_PLUM: Color32 = Color32::from_rgb(0x4E, 0x18, 0x64);

pub const CREAM: Color32 = Color32::from_rgb(0xF2, 0xEA, 0xD3);
pub const CREAM_MUTED: Color32 = Color32::from_rgb(0xC9, 0xBE, 0xA3);
pub const AMETHYST: Color32 = Color32::from_rgb(0x9D, 0x4E, 0xDD);
pub const AMETHYST_BRIGHT: Color32 = Color32::from_rgb(0xC7, 0x7D, 0xFF);
pub const AMETHYST_DARK: Color32 = Color32::from_rgb(0x6B, 0x21, 0xA8);
pub const EMERALD: Color32 = Color32::from_rgb(0x34, 0xD3, 0x99);
pub const TEAL: Color32 = Color32::from_rgb(0x14, 0xB8, 0xA6);
pub const AMBER: Color32 = Color32::from_rgb(0xF5, 0x9E, 0x0B);
pub const CYAN: Color32 = Color32::from_rgb(0x38, 0xBD, 0xF8);
pub const DANGER_BG: Color32 = Color32::from_rgb(0x58, 0x15, 0x28);
pub const DANGER_FG: Color32 = Color32::from_rgb(0xFE, 0xCD, 0xD3);

pub const VIEWPORT_BG_BOTTOM: [f32; 3] = [0x12 as f32 / 255.0, 0x02 as f32 / 255.0, 0x18 as f32 / 255.0];
pub const VIEWPORT_BG_TOP: [f32; 3] = [0x2C as f32 / 255.0, 0x08 as f32 / 255.0, 0x38 as f32 / 255.0];

// Dynamic theme-aware colors (Dark: Plum + Cream | Light: Warm Cream + Purple Accent)
#[inline]
pub fn bg_deep() -> Color32 {
    if is_light() { Color32::from_rgb(0xED, 0xE4, 0xD0) } else { BG_DEEP }
}

#[inline]
pub fn bg_main() -> Color32 {
    if is_light() { Color32::from_rgb(0xF6, 0xF0, 0xE2) } else { BG_MAIN }
}

#[inline]
pub fn bg_panel() -> Color32 {
    if is_light() { Color32::from_rgb(0xFB, 0xF7, 0xEE) } else { BG_PANEL }
}

#[inline]
pub fn bg_card() -> Color32 {
    if is_light() { Color32::from_rgb(0xEF, 0xE6, 0xD2) } else { BG_CARD }
}

#[inline]
pub fn bg_widget() -> Color32 {
    if is_light() { Color32::from_rgb(0xE6, 0xDA, 0xC2) } else { BG_WIDGET }
}

#[inline]
pub fn bg_widget_hover() -> Color32 {
    if is_light() { Color32::from_rgb(0xE2, 0xD0, 0xF2) } else { BG_WIDGET_HOVER }
}

#[inline]
pub fn border_plum() -> Color32 {
    if is_light() { Color32::from_rgb(0xB4, 0x8E, 0xD2) } else { BORDER_PLUM }
}

#[inline]
pub fn topbar_border() -> Color32 {
    if is_light() { Color32::from_rgb(0x9B, 0x6A, 0xC4) } else { Color32::from_rgb(0x57, 0x1B, 0x6E) }
}

#[inline]
pub fn widget_stroke() -> Color32 {
    if is_light() { Color32::from_rgb(0xA4, 0x7A, 0xC8) } else { Color32::from_rgb(0x57, 0x1C, 0x70) }
}

#[inline]
pub fn text_primary() -> Color32 {
    if is_light() { Color32::from_rgb(0x26, 0x09, 0x34) } else { CREAM }
}

#[inline]
pub fn text_muted() -> Color32 {
    if is_light() { Color32::from_rgb(0x5E, 0x44, 0x6E) } else { CREAM_MUTED }
}

#[inline]
pub fn accent_purple() -> Color32 {
    if is_light() { Color32::from_rgb(0x7B, 0x2C, 0xBF) } else { AMETHYST }
}

#[inline]
pub fn accent_purple_bright() -> Color32 {
    if is_light() { Color32::from_rgb(0x6B, 0x21, 0xA8) } else { AMETHYST_BRIGHT }
}

#[inline]
pub fn accent_emerald() -> Color32 {
    if is_light() { Color32::from_rgb(0x0D, 0x8A, 0x62) } else { EMERALD }
}

#[inline]
pub fn accent_cyan() -> Color32 {
    if is_light() { Color32::from_rgb(0x02, 0x77, 0xBD) } else { CYAN }
}

#[inline]
pub fn accent_amber() -> Color32 {
    if is_light() { Color32::from_rgb(0xB4, 0x53, 0x09) } else { AMBER }
}

/// Uniform width for collapsible floating tool windows across CAD modules.
pub const CAD_WIN_WIDTH: f32 = 276.0;
/// Vertical gap between auto-stacked or magnetically snapped floating windows.
pub const CAD_WIN_GAP: f32 = 6.0;
/// Distance threshold (in UI points) for magnetic edge-to-edge snapping.
pub const CAD_MAGNET_SNAP_DIST: f32 = 24.0;

#[inline]
pub fn floating_bar_fill() -> Color32 {
    if is_light() {
        Color32::from_rgba_unmultiplied(0xFB, 0xF7, 0xEE, 218)
    } else {
        Color32::from_rgba_unmultiplied(0x1E, 0x05, 0x28, 214)
    }
}

#[inline]
pub fn overlay_pill_fill() -> Color32 {
    if is_light() {
        Color32::from_rgba_unmultiplied(0xFB, 0xF7, 0xEE, 224)
    } else {
        Color32::from_rgba_unmultiplied(0x16, 0x04, 0x1E, 216)
    }
}

/// Normalized RGB bottom/top gradient colors for the OpenGL 3D viewport background.
pub fn viewport_bg_colors() -> ([f32; 3], [f32; 3]) {
    if is_light() {
        (
            [0xD5 as f32 / 255.0, 0xC8 as f32 / 255.0, 0xB3 as f32 / 255.0],
            [0xF2 as f32 / 255.0, 0xEA as f32 / 255.0, 0xD9 as f32 / 255.0],
        )
    } else {
        (VIEWPORT_BG_BOTTOM, VIEWPORT_BG_TOP)
    }
}

/// Normalized RGB minor/major colors and alpha weights `[minor_alpha, major_alpha]` for the GPU background grid.
pub fn viewport_grid_colors() -> ([f32; 3], [f32; 3], [f32; 2]) {
    let op = viewport_grid_opacity();
    if is_light() {
        (
            [0.48, 0.17, 0.75],
            [0.38, 0.10, 0.62],
            [(op * 0.56).clamp(0.02, 0.30), (op * 1.15).clamp(0.05, 0.44)],
        )
    } else {
        (
            [0.65, 0.38, 0.90],
            [0.82, 0.56, 1.00],
            [(op * 0.60).clamp(0.02, 0.32), (op * 1.25).clamp(0.06, 0.46)],
        )
    }
}

/// Builds the Apex DentalCraft `egui::Style` for the requested Light or Dark mode.
pub fn build_apex_style(light: bool) -> Style {
    let mut visuals = if light { Visuals::light() } else { Visuals::dark() };

    let fg = if light { Color32::from_rgb(0x26, 0x09, 0x34) } else { CREAM };
    let p_fill = if light { Color32::from_rgb(0xFB, 0xF7, 0xEE) } else { BG_PANEL };
    let w_fill = if light { Color32::from_rgb(0xE6, 0xDA, 0xC2) } else { BG_WIDGET };
    let w_hover = if light { Color32::from_rgb(0xE2, 0xD0, 0xF2) } else { BG_WIDGET_HOVER };
    let border = if light { Color32::from_rgb(0xB4, 0x8E, 0xD2) } else { BORDER_PLUM };
    let purple = if light { Color32::from_rgb(0x7B, 0x2C, 0xBF) } else { AMETHYST };
    let purple_bright = if light { Color32::from_rgb(0x6B, 0x21, 0xA8) } else { AMETHYST_BRIGHT };
    let main_fill = if light { Color32::from_rgb(0xF6, 0xF0, 0xE2) } else { BG_MAIN };
    let deep_fill = if light { Color32::from_rgb(0xED, 0xE4, 0xD0) } else { BG_DEEP };
    let card_fill = if light { Color32::from_rgb(0xEF, 0xE6, 0xD2) } else { BG_CARD };
    let w_stroke = if light { Color32::from_rgb(0xA4, 0x7A, 0xC8) } else { Color32::from_rgb(0x57, 0x1C, 0x70) };
    let emerald = if light { Color32::from_rgb(0x0D, 0x8A, 0x62) } else { EMERALD };
    let amber = if light { Color32::from_rgb(0xB4, 0x53, 0x09) } else { AMBER };

    visuals.override_text_color = Some(fg);
    visuals.panel_fill = main_fill;
    visuals.window_fill = if light {
        Color32::from_rgba_unmultiplied(0xFB, 0xF7, 0xEE, 218)
    } else {
        Color32::from_rgba_unmultiplied(0x1E, 0x05, 0x28, 214)
    };
    visuals.window_stroke = Stroke::new(1.0_f32, border);
    visuals.window_corner_radius = CornerRadius::same(8);
    visuals.window_shadow.blur = 10;
    visuals.extreme_bg_color = if light { Color32::WHITE } else { BG_DEEP };
    visuals.faint_bg_color = p_fill;
    visuals.code_bg_color = deep_fill;
    visuals.selection.bg_fill = if light { purple } else { AMETHYST_DARK };
    visuals.selection.stroke = Stroke::new(1.2_f32, if light { Color32::WHITE } else { CREAM });
    visuals.hyperlink_color = emerald;
    visuals.warn_fg_color = amber;
    visuals.error_fg_color = if light {
        Color32::from_rgb(0xB9, 0x1C, 0x1C)
    } else {
        Color32::from_rgb(0xF8, 0x71, 0x71)
    };

    visuals.widgets.noninteractive.bg_fill = p_fill;
    visuals.widgets.noninteractive.weak_bg_fill = p_fill;
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0_f32, border);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, fg);
    visuals.widgets.noninteractive.corner_radius = CornerRadius::same(6);

    visuals.widgets.inactive.bg_fill = w_fill;
    visuals.widgets.inactive.weak_bg_fill = w_fill;
    visuals.widgets.inactive.bg_stroke = Stroke::new(1.0_f32, w_stroke);
    visuals.widgets.inactive.fg_stroke = Stroke::new(1.0_f32, fg);
    visuals.widgets.inactive.corner_radius = CornerRadius::same(6);

    visuals.widgets.hovered.bg_fill = w_hover;
    visuals.widgets.hovered.weak_bg_fill = w_hover;
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.1_f32, purple);
    visuals.widgets.hovered.fg_stroke = Stroke::new(1.2_f32, if light { fg } else { Color32::WHITE });
    visuals.widgets.hovered.corner_radius = CornerRadius::same(6);

    // Note: in egui 0.31, `Visuals::strong_text_color()` returns `widgets.active.fg_stroke.color`.
    // Keeping it dark plum in Light mode prevents `.strong()` labels from rendering white-on-cream.
    visuals.widgets.active.bg_fill = if light {
        Color32::from_rgb(0xDC, 0xC6, 0xF5)
    } else {
        AMETHYST_DARK
    };
    visuals.widgets.active.weak_bg_fill = visuals.widgets.active.bg_fill;
    visuals.widgets.active.bg_stroke = Stroke::new(1.3_f32, if light { purple } else { CREAM });
    visuals.widgets.active.fg_stroke = Stroke::new(1.5_f32, if light { fg } else { Color32::WHITE });
    visuals.widgets.active.corner_radius = CornerRadius::same(6);

    visuals.widgets.open.bg_fill = card_fill;
    visuals.widgets.open.weak_bg_fill = card_fill;
    visuals.widgets.open.bg_stroke = Stroke::new(1.1_f32, purple_bright);
    visuals.widgets.open.fg_stroke = Stroke::new(1.1_f32, fg);
    visuals.widgets.open.corner_radius = CornerRadius::same(6);

    let mut style = Style::default();
    style.visuals = visuals;
    style.spacing.item_spacing = egui::vec2(5.0, 4.0);
    style.spacing.button_padding = egui::vec2(6.5, 3.0);
    style.spacing.window_margin = Margin::symmetric(8, 6);
    style.spacing.slider_width = 112.0;

    let mut scroll = egui::style::ScrollStyle::floating();
    scroll.bar_width = 5.0;
    scroll.floating_width = 2.5;
    scroll.floating_allocated_width = 4.0;
    scroll.dormant_handle_opacity = 0.55;
    scroll.dormant_background_opacity = 0.10;
    scroll.bar_inner_margin = 2.0;
    scroll.bar_outer_margin = 2.0;
    style.spacing.scroll = scroll;

    style
}

/// Applies the active Apex DentalCraft theme (Dark or Light) to the `egui` context.
pub fn apply_apex_theme(ctx: &egui::Context) {
    ctx.set_style(build_apex_style(is_light()));
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DockSide {
    Left,
    Right,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CadWinMode {
    Docked,
    Snapped(egui::Id),
    Free,
}

#[derive(Clone, Debug)]
struct CadWinEntry {
    module_tag: &'static str,
    side: DockSide,
    order: u8,
    last_rect: egui::Rect,
    mode: CadWinMode,
    was_dragging: bool,
    last_seen_frame: u64,
    user_height: Option<f32>,
}

#[derive(Clone, Default)]
struct CadWinManager {
    entries: HashMap<egui::Id, CadWinEntry>,
}

/// Records the active 3D viewport bounds so floating CAD windows stack and clamp inside it cleanly.
pub fn set_viewport_bounds(ctx: &egui::Context, rect: egui::Rect) {
    ctx.data_mut(|d| d.insert_temp(egui::Id::new("apex_cad_viewport_rect"), rect));
}

fn viewport_bounds(ctx: &egui::Context) -> egui::Rect {
    ctx.data(|d| d.get_temp::<egui::Rect>(egui::Id::new("apex_cad_viewport_rect")))
        .filter(|r| r.width() > 100.0 && r.height() > 100.0)
        .unwrap_or_else(|| ctx.screen_rect().shrink2(egui::vec2(0.0, 44.0)))
}

/// Computes whether a dragged window's top-left corner lies within `snap_dist` below any peer window.
/// Returns `(target_id, snapped_top_left, target_rect)` for the closest candidate.
pub fn compute_magnetic_snap(
    drag_pos: egui::Pos2,
    self_id: egui::Id,
    peers: &[(egui::Id, egui::Rect)],
    snap_dist: f32,
    gap: f32,
) -> Option<(egui::Id, egui::Pos2, egui::Rect)> {
    let mut best: Option<(f32, egui::Id, egui::Pos2, egui::Rect)> = None;
    for &(pid, prect) in peers {
        if pid == self_id || prect.width() <= 1.0 || prect.height() <= 1.0 {
            continue;
        }
        let target_pos = egui::pos2(prect.left(), prect.bottom() + gap);
        let dx = (drag_pos.x - target_pos.x).abs();
        let dy = (drag_pos.y - target_pos.y).abs();
        if dx <= snap_dist && dy <= snap_dist {
            let d2 = dx * dx + dy * dy;
            if best.is_none_or(|b| d2 < b.0) {
                best = Some((d2, pid, target_pos, prect));
            }
        }
    }
    best.map(|(_, pid, pos, rect)| (pid, pos, rect))
}

fn would_create_snap_cycle(entries: &HashMap<egui::Id, CadWinEntry>, candidate: egui::Id, self_id: egui::Id) -> bool {
    let mut cur = candidate;
    for _ in 0..16 {
        if cur == self_id {
            return true;
        }
        match entries.get(&cur).map(|e| e.mode) {
            Some(CadWinMode::Snapped(next)) => cur = next,
            _ => return false,
        }
    }
    true
}

/// Returns the last recorded outer width of a CAD floating window tracked by `show_cad_window`.
pub fn cad_window_last_width(ctx: &egui::Context, id_str: &str) -> Option<f32> {
    cad_window_last_rect(ctx, id_str).map(|r| r.width())
}

/// Returns the last recorded outer rect of a CAD floating window tracked by `show_cad_window`.
pub fn cad_window_last_rect(ctx: &egui::Context, id_str: &str) -> Option<egui::Rect> {
    let win_id = egui::Id::new(id_str);
    ctx.data(|d| {
        d.get_temp::<CadWinManager>(egui::Id::new("apex_cad_win_mgr"))
            .and_then(|mgr| mgr.entries.get(&win_id).map(|e| e.last_rect))
    })
}

/// Sets or resets (`None` = auto) the custom vertical content height of a CAD floating window.
pub fn cad_window_set_user_height(ctx: &egui::Context, id_str: &str, height: Option<f32>) {
    let win_id = egui::Id::new(id_str);
    let mut mgr = ctx
        .data(|d| d.get_temp::<CadWinManager>(egui::Id::new("apex_cad_win_mgr")))
        .unwrap_or_default();
    if let Some(entry) = mgr.entries.get_mut(&win_id) {
        entry.user_height = height;
    }
    ctx.data_mut(|d| d.insert_temp(egui::Id::new("apex_cad_win_mgr"), mgr));
}

/// Shows a compact, translucent, uniform-width floating CAD window with automatic vertical
/// docking, free dragging, edge-to-edge magnetic snapping, and an automatic slim vertical
/// scrollbar whenever screen vertical space runs out.
#[allow(clippy::too_many_arguments)]
pub fn show_cad_window(
    ctx: &egui::Context,
    module_tag: &'static str,
    id_str: &str,
    title: &str,
    side: DockSide,
    order: u8,
    default_open: bool,
    add_contents: impl FnOnce(&mut egui::Ui),
) {
    let win_id = egui::Id::new(id_str);
    let vp = viewport_bounds(ctx);
    let cur_frame = ctx.cumulative_pass_nr();

    let mut mgr = ctx
        .data(|d| d.get_temp::<CadWinManager>(egui::Id::new("apex_cad_win_mgr")))
        .unwrap_or_default();

    let col_x = match side {
        DockSide::Left => vp.left() + 8.0,
        DockSide::Right => (vp.right() - CAD_WIN_WIDTH - 8.0).max(vp.left() + 8.0),
    };
    let clamp_pos = |p: egui::Pos2| -> egui::Pos2 {
        let min_x = vp.left() + 4.0;
        let max_x = (vp.right() - CAD_WIN_WIDTH - 4.0).max(min_x);
        let min_y = vp.top() + 4.0;
        let max_y = (vp.bottom() - 42.0).max(min_y);
        egui::pos2(p.x.clamp(min_x, max_x), p.y.clamp(min_y, max_y))
    };

    // Determine preceding docked bottom in the same (module_tag, side) stack
    let mut stack_y = vp.top() + 8.0;
    let mut best_prev_order: Option<u8> = None;
    for (&eid, entry) in &mgr.entries {
        if eid != win_id
            && entry.module_tag == module_tag
            && entry.side == side
            && entry.mode == CadWinMode::Docked
            && entry.order < order
            && entry.last_seen_frame + 1 >= cur_frame
            && entry.last_rect.width() > 1.0
            && best_prev_order.is_none_or(|po| entry.order > po)
        {
            best_prev_order = Some(entry.order);
            stack_y = entry.last_rect.bottom() + CAD_WIN_GAP;
        }
    }
    let docked_pos = clamp_pos(egui::pos2(col_x, stack_y));

    let prev_entry = mgr.entries.get(&win_id).cloned();
    let was_dragging = prev_entry.as_ref().is_some_and(|e| e.was_dragging);
    let mut mode = prev_entry.as_ref().map_or(CadWinMode::Docked, |e| e.mode);

    let snapped_pos = if let CadWinMode::Snapped(target_id) = mode {
        if let Some(target) = mgr.entries.get(&target_id) {
            if target.module_tag == module_tag
                && target.last_seen_frame + 1 >= cur_frame
                && target.last_rect.width() > 1.0
            {
                Some(clamp_pos(egui::pos2(
                    target.last_rect.left(),
                    target.last_rect.bottom() + CAD_WIN_GAP,
                )))
            } else {
                mode = CadWinMode::Docked;
                None
            }
        } else {
            mode = CadWinMode::Docked;
            None
        }
    } else {
        None
    };

    let forced_pos = if !was_dragging {
        match mode {
            CadWinMode::Docked => Some(docked_pos),
            CadWinMode::Snapped(_) => snapped_pos.or(Some(docked_pos)),
            CadWinMode::Free => {
                // Keep free windows reachable if viewport shrinks below them
                prev_entry.as_ref().and_then(|e| {
                    let cur = e.last_rect.min;
                    let c = clamp_pos(cur);
                    if (cur.x - c.x).abs() > 2.0 || (cur.y - c.y).abs() > 2.0 {
                        Some(c)
                    } else {
                        None
                    }
                })
            }
        }
    } else {
        None
    };

    let win_top = forced_pos
        .or_else(|| prev_entry.as_ref().map(|e| e.last_rect.min))
        .unwrap_or(docked_pos)
        .y
        .max(vp.top() + 4.0);
    // Reserve visible space below when additional docked windows stack beneath this one
    // (e.g. Module 4 Window 3 `3. Cemento, Fresado y Zonas` below Window 2).
    let later_docked_cnt = if mode == CadWinMode::Docked {
        mgr.entries
            .iter()
            .filter(|(&eid, entry)| {
                eid != win_id
                    && entry.module_tag == module_tag
                    && entry.side == side
                    && entry.mode == CadWinMode::Docked
                    && entry.order > order
                    && entry.last_seen_frame + 1 >= cur_frame
            })
            .count()
    } else {
        0
    };
    let bottom_reserve = 56.0 + 164.0 * (later_docked_cnt as f32).min(2.0);
    let avail_h = (vp.bottom() - win_top - bottom_reserve).max(96.0);
    let max_user_h = (vp.bottom() - win_top - 48.0).max(avail_h.max(160.0));
    let mut user_h = prev_entry.as_ref().and_then(|e| e.user_height);
    let scroll_max_h = user_h
        .map(|h| h.clamp(64.0, max_user_h))
        .unwrap_or(avail_h);

    // egui's default Window title uses 18pt Heading, whose minimum bar width overrides
    // `min_width`/`max_width` on longer titles. Using compact 11.5pt strong text keeps
    // every floating window in all modules strictly locked to `CAD_WIN_WIDTH`, while the
    // bottom vertical resize bar lets the user lengthen or shorten any window freely.
    let title_rt = egui::RichText::new(title).size(11.5).strong();
    let frame_inner_w = (CAD_WIN_WIDTH - 18.0).max(164.0);
    let scroll_content_w = (frame_inner_w - 4.0).max(160.0);

    let mut win = egui::Window::new(title_rt)
        .id(win_id)
        .default_pos(docked_pos)
        .min_width(frame_inner_w)
        .max_width(frame_inner_w)
        .default_width(frame_inner_w)
        .default_open(default_open)
        .collapsible(true)
        .resizable(false);

    if let Some(pos) = forced_pos {
        win = win.current_pos(pos);
    }

    let prev_outer_h = prev_entry
        .as_ref()
        .map(|e| e.last_rect.height())
        .unwrap_or(scroll_max_h + 44.0);

    let inner = win.show(ctx, |ui| {
        let mut sa = egui::ScrollArea::vertical()
            .id_salt(win_id.with("_cad_scroll"))
            .max_width(frame_inner_w)
            .max_height(scroll_max_h)
            .auto_shrink([false, user_h.is_none()]);
        if let Some(uh) = user_h {
            let clamped_uh = uh.clamp(64.0, max_user_h);
            sa = sa.min_scrolled_height(clamped_uh);
        }
        sa.show(ui, |ui| {
            ui.set_min_width(scroll_content_w);
            ui.set_max_width(scroll_content_w);
            if let Some(uh) = user_h {
                ui.set_min_height((uh.clamp(64.0, max_user_h) - 4.0).max(40.0));
            }
            add_contents(ui);
        });

        // Tirador inferior horizontal de ancho completo para alargar / acortar verticalmente la ventana
        let (grip_rect, grip_resp) = ui.allocate_exact_size(
            egui::vec2(scroll_content_w, 8.0),
            egui::Sense::click_and_drag(),
        );
        let active_grip = grip_resp.hovered() || grip_resp.dragged();
        if active_grip {
            ctx.set_cursor_icon(egui::CursorIcon::ResizeVertical);
        }
        let pill_col = if grip_resp.dragged() {
            accent_cyan()
        } else if grip_resp.hovered() {
            accent_purple_bright()
        } else {
            border_plum().gamma_multiply(0.75)
        };
        let pill_rect = egui::Rect::from_center_size(
            grip_rect.center(),
            egui::vec2(if active_grip { 44.0 } else { 30.0 }, 2.6),
        );
        ui.painter()
            .rect_filled(pill_rect, CornerRadius::same(2), pill_col);

        if grip_resp.dragged() {
            let base_h = user_h.unwrap_or_else(|| (prev_outer_h - 46.0).clamp(64.0, max_user_h));
            let next_h = (base_h + grip_resp.drag_delta().y).clamp(64.0, max_user_h);
            user_h = Some(next_h);
            ctx.request_repaint();
        } else if grip_resp.double_clicked() {
            user_h = None;
            ctx.request_repaint();
        }
        grip_resp.on_hover_text(crate::core::i18n::tr(
            "Arrastra arriba/abajo para alargar o acortar esta ventana (doble clic: altura automática)",
            "Drag up/down to lengthen or shorten this window (double-click: auto height)",
            "Arraste para cima/baixo para alongar ou encurtar esta janela (duplo clique: altura automática)",
        ));
    });

    if let Some(ir) = inner {
        let win_rect = ir.response.rect;
        let is_dragging = ir.response.dragged();
        let prev_min = prev_entry.as_ref().map(|e| e.last_rect.min).unwrap_or(docked_pos);

        if is_dragging && (mode == CadWinMode::Free || (win_rect.min - prev_min).length() > 3.5) {
            mode = CadWinMode::Free;
        }

        // Collect live visible peers in the same module for magnetic snapping
        let peers: Vec<(egui::Id, egui::Rect)> = mgr
            .entries
            .iter()
            .filter_map(|(&eid, e)| {
                if eid != win_id
                    && e.module_tag == module_tag
                    && e.last_seen_frame + 1 >= cur_frame
                    && !would_create_snap_cycle(&mgr.entries, eid, win_id)
                {
                    Some((eid, e.last_rect))
                } else {
                    None
                }
            })
            .collect();

        if is_dragging {
            if let Some((_, _, target_rect)) = compute_magnetic_snap(
                win_rect.min,
                win_id,
                &peers,
                CAD_MAGNET_SNAP_DIST,
                CAD_WIN_GAP,
            ) {
                let painter = ctx.layer_painter(egui::LayerId::new(
                    egui::Order::Foreground,
                    egui::Id::new("apex_cad_snap_guide"),
                ));
                let y_line = target_rect.bottom() + CAD_WIN_GAP * 0.5;
                painter.line_segment(
                    [
                        egui::pos2(target_rect.left() + 4.0, y_line),
                        egui::pos2(target_rect.right() - 4.0, y_line),
                    ],
                    Stroke::new(2.5_f32, accent_purple()),
                );
            }
        } else if was_dragging && !is_dragging {
            if let Some((target_id, _, _)) = compute_magnetic_snap(
                win_rect.min,
                win_id,
                &peers,
                CAD_MAGNET_SNAP_DIST,
                CAD_WIN_GAP,
            ) {
                mode = CadWinMode::Snapped(target_id);
                ctx.request_repaint();
            } else if (win_rect.left() - col_x).abs() <= 24.0
                && ((win_rect.top() - docked_pos.y).abs() <= 28.0
                    || (order == 0 && (win_rect.top() - (vp.top() + 8.0)).abs() <= 24.0))
            {
                mode = CadWinMode::Docked;
                ctx.request_repaint();
            }
        }

        mgr.entries.insert(
            win_id,
            CadWinEntry {
                module_tag,
                side,
                order,
                last_rect: win_rect,
                mode,
                was_dragging: is_dragging,
                last_seen_frame: cur_frame,
                user_height: user_h,
            },
        );
        ctx.data_mut(|d| d.insert_temp(egui::Id::new("apex_cad_win_mgr"), mgr));
    }
}

/// Draws the stylized Apex DentalCraft tooth emblem adapting cleanly to Dark or Light themes.
pub fn draw_apex_tooth_emblem(painter: &egui::Painter, rect: egui::Rect) {
    let p = |fx: f32, fy: f32| egui::pos2(rect.left() + rect.width() * fx, rect.top() + rect.height() * fy);
    let cubic = |p0: egui::Pos2, p1: egui::Pos2, p2: egui::Pos2, p3: egui::Pos2, steps: usize, out: &mut Vec<egui::Pos2>| {
        for i in 1..=steps {
            let t = i as f32 / steps as f32;
            let u = 1.0 - t;
            let pt = p0.to_vec2() * (u * u * u)
                + p1.to_vec2() * (3.0 * u * u * t)
                + p2.to_vec2() * (3.0 * u * t * t)
                + p3.to_vec2() * (t * t * t);
            out.push(pt.to_pos2());
        }
    };

    let mut pts = Vec::with_capacity(64);
    let s0 = p(0.50, 0.21);
    pts.push(s0);
    cubic(s0, p(0.36, 0.08), p(0.14, 0.14), p(0.17, 0.39), 10, &mut pts);
    cubic(p(0.17, 0.39), p(0.19, 0.56), p(0.24, 0.74), p(0.32, 0.90), 10, &mut pts);
    cubic(p(0.32, 0.90), p(0.37, 0.94), p(0.42, 0.73), p(0.50, 0.62), 10, &mut pts);
    cubic(p(0.50, 0.62), p(0.58, 0.73), p(0.63, 0.94), p(0.68, 0.90), 10, &mut pts);
    cubic(p(0.68, 0.90), p(0.76, 0.74), p(0.81, 0.56), p(0.83, 0.39), 10, &mut pts);
    cubic(p(0.83, 0.39), p(0.86, 0.14), p(0.64, 0.08), s0, 10, &mut pts);

    painter.add(egui::Shape::convex_polygon(
        pts.clone(),
        Color32::from_rgba_unmultiplied(0x9D, 0x4E, 0xDD, 48),
        Stroke::NONE,
    ));
    painter.add(egui::Shape::closed_line(pts, Stroke::new(2.2_f32, text_primary())));
}

/// Identifying color in the Odontogram for each prosthetic process.
pub fn process_color(process_type: &str) -> Color32 {
    match process_type {
        "Corona Individual" => accent_purple(),
        "Pilar de Puente" => Color32::from_rgb(0x0D, 0x94, 0x88),
        "Póntico de Puente" => if is_light() {
            Color32::from_rgb(0x0F, 0x76, 0x6E)
        } else {
            Color32::from_rgb(0x2D, 0xD4, 0xBF)
        },
        "Carilla Estética (Veneer)" => accent_amber(),
        "Incrustación Inlay" => Color32::from_rgb(0xE1, 0x1D, 0x48),
        "Incrustación Onlay" => Color32::from_rgb(0xF9, 0x73, 0x16),
        "Incrustación (Inlay / Onlay)" => Color32::from_rgb(0xE1, 0x1D, 0x48),
        "Cofia / Estructura" => Color32::from_rgb(0x4F, 0x46, 0xE5),
        s if crate::core::case_manager::is_anatomical_core_str(s) => {
            if is_light() {
                Color32::from_rgb(0x43, 0x38, 0xCA)
            } else {
                Color32::from_rgb(0x81, 0x8C, 0xF8)
            }
        }
        s if crate::core::case_manager::is_diagnostic_waxup_str(s) => {
            if is_light() {
                Color32::from_rgb(0x9A, 0x6B, 0x08)
            } else {
                Color32::from_rgb(0xEB, 0xC4, 0x54)
            }
        }
        _ => accent_purple(),
    }
}

/// Primary styled CTA button (Dark: Cream fill / Plum text | Light: Royal Purple fill / Cream text).
pub fn primary_button(ui: &mut egui::Ui, label: &str) -> egui::Response {
    if is_light() {
        ui.add(
            egui::Button::new(egui::RichText::new(label).strong().color(Color32::from_rgb(0xFB, 0xF7, 0xEE)))
                .fill(Color32::from_rgb(0x6B, 0x21, 0xA8))
                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x4C, 0x1D, 0x95)))
                .corner_radius(CornerRadius::same(6)),
        )
    } else {
        ui.add(
            egui::Button::new(egui::RichText::new(label).strong().color(Color32::from_rgb(0x23, 0x03, 0x2E)))
                .fill(CREAM)
                .stroke(Stroke::new(1.0_f32, Color32::WHITE))
                .corner_radius(CornerRadius::same(6)),
        )
    }
}

/// Secondary accent CAD button (Purple fill / bright cream text).
pub fn accent_button(ui: &mut egui::Ui, label: &str) -> egui::Response {
    if is_light() {
        ui.add(
            egui::Button::new(egui::RichText::new(label).strong().color(Color32::from_rgb(0xFB, 0xF7, 0xEE)))
                .fill(Color32::from_rgb(0x7B, 0x2C, 0xBF))
                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x5B, 0x21, 0xB6)))
                .corner_radius(CornerRadius::same(6)),
        )
    } else {
        ui.add(
            egui::Button::new(egui::RichText::new(label).strong().color(CREAM))
                .fill(Color32::from_rgb(0x7B, 0x2C, 0xBF))
                .stroke(Stroke::new(1.0_f32, AMETHYST_BRIGHT))
                .corner_radius(CornerRadius::same(6)),
        )
    }
}

/// Emerald Smart Tool accent button.
#[allow(dead_code)]
pub fn emerald_button(ui: &mut egui::Ui, label: &str) -> egui::Response {
    ui.add(
        egui::Button::new(egui::RichText::new(label).strong().color(Color32::from_rgb(0x0B, 0x22, 0x1B)))
            .fill(EMERALD)
            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0xA7, 0xF3, 0xD0)))
            .corner_radius(CornerRadius::same(6)),
    )
}

/// Devuelve el desplazamiento vertical superior (`Y`) recomendado para barras flotantes centradas
/// dentro del área activa de trabajo 3D (debajo de la barra de título y de la barra de módulos).
pub fn viewport_top_offset(ctx: &egui::Context) -> f32 {
    viewport_bounds(ctx).top() + 8.0
}

/// Dibuja un icono vectorial nítido de flecha circular (izquierda = Deshacer, derecha = Rehacer)
/// mediante `egui::Painter` (independiente de fuentes del sistema, 0 glifos faltantes).
fn paint_circular_undo_redo_icon(
    painter: &egui::Painter,
    rect: egui::Rect,
    is_redo: bool,
    color: Color32,
) {
    let c = rect.center() + egui::vec2(0.0, 0.5);
    let r = 5.4_f32;
    let sign = if is_redo { -1.0_f32 } else { 1.0_f32 };

    // En coordenadas de pantalla (+X derecha, +Y abajo):
    // Para Deshacer (`sign = +1`): recorre de +82° (abajo-derecha) -> 0° (derecha) -> -90° (arriba) -> -132° (arriba-izquierda).
    // Para Rehacer (`sign = -1`): espejo horizontal exacto apuntando a la derecha.
    let deg_start = 82.0_f32.to_radians();
    let deg_end = -132.0_f32.to_radians();
    let steps = 18usize;
    let mut arc_pts = Vec::with_capacity(steps + 1);
    for k in 0..=steps {
        let t = k as f32 / steps as f32;
        let a = deg_start + (deg_end - deg_start) * t;
        let dx = sign * r * a.cos();
        let dy = r * a.sin();
        arc_pts.push(egui::pos2(c.x + dx, c.y + dy));
    }
    painter.add(egui::Shape::line(arc_pts, Stroke::new(1.75_f32, color)));

    // Punta de flecha triangular nítida alineada con la tangente final
    let tip_angle = deg_end;
    let tip = egui::pos2(c.x + sign * r * tip_angle.cos(), c.y + r * tip_angle.sin());
    // Derivada respecto a ángulo decreciente: d/d(-a) [sign*cos(a), sin(a)] = [sign*sin(a), -cos(a)]
    let tan_dir = egui::vec2(sign * tip_angle.sin(), -tip_angle.cos()).normalized();
    let perp = egui::vec2(-tan_dir.y, tan_dir.x);
    let head_tip = tip + tan_dir * 1.3;
    let base_ctr = head_tip - tan_dir * 4.4;
    let wing_a = base_ctr + perp * 2.55;
    let wing_b = base_ctr - perp * 2.55;
    painter.add(egui::Shape::convex_polygon(
        vec![head_tip, wing_a, wing_b],
        color,
        Stroke::new(0.6_f32, color),
    ));
}

/// Botones sutiles y compactos de Deshacer (flecha circular izquierda) y Rehacer (flecha circular derecha)
/// anclados en el centro inferior de los visores 3D de Módulos 2, 3, 4 y 5 (Diseño Libre).
/// Devuelve `(undo_clicked, redo_clicked)`.
pub fn show_subtle_undo_redo_pill(
    ctx: &egui::Context,
    id_salt: &str,
    can_undo: bool,
    can_redo: bool,
    undo_count: usize,
    redo_count: usize,
) -> (bool, bool) {
    show_subtle_undo_redo_pill_offset(ctx, id_salt, can_undo, can_redo, undo_count, redo_count, -34.0)
}

/// Variante con desplazamiento vertical configurable (`y_offset`) para elevarse automáticamente
/// si el módulo muestra un panel acoplado en el centro inferior (ej. inspector de conectores o alerta).
pub fn show_subtle_undo_redo_pill_offset(
    ctx: &egui::Context,
    id_salt: &str,
    can_undo: bool,
    can_redo: bool,
    undo_count: usize,
    redo_count: usize,
    y_offset: f32,
) -> (bool, bool) {
    use crate::core::i18n::tr;
    let mut undo_clicked = false;
    let mut redo_clicked = false;
    let light = is_light();
    let subtle_fill = if light {
        Color32::from_rgba_unmultiplied(0xF8, 0xF2, 0xE6, 224)
    } else {
        Color32::from_rgba_unmultiplied(0x1D, 0x07, 0x29, 208)
    };
    let subtle_stroke = Stroke::new(1.0_f32, border_plum().gamma_multiply(0.82));

    egui::Area::new(egui::Id::new(id_salt))
        .anchor(egui::Align2::CENTER_BOTTOM, egui::vec2(0.0, y_offset))
        .order(egui::Order::Foreground)
        .show(ctx, |ui| {
            egui::Frame::NONE
                .fill(subtle_fill)
                .stroke(subtle_stroke)
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::symmetric(6, 3))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        let u_tip = if undo_count > 0 {
                            format!(
                                "{} (Ctrl+Z) · {}",
                                tr("Deshacer", "Undo", "Desfazer"),
                                undo_count
                            )
                        } else {
                            format!("{} (Ctrl+Z)", tr("Deshacer", "Undo", "Desfazer"))
                        };
                        let r_tip = if redo_count > 0 {
                            format!(
                                "{} (Ctrl+Y) · {}",
                                tr("Rehacer", "Redo", "Refazer"),
                                redo_count
                            )
                        } else {
                            format!("{} (Ctrl+Y)", tr("Rehacer", "Redo", "Refazer"))
                        };

                        // Botón izquierdo: Deshacer (flecha circular a la izquierda)
                        let (u_rect, u_resp) = ui.allocate_exact_size(
                            egui::vec2(26.0, 22.0),
                            if can_undo {
                                egui::Sense::click()
                            } else {
                                egui::Sense::hover()
                            },
                        );
                        if can_undo && u_resp.hovered() {
                            ui.painter().rect_filled(
                                u_rect,
                                CornerRadius::same(5),
                                accent_purple().gamma_multiply(if light { 0.16 } else { 0.30 }),
                            );
                        }
                        let u_col = if can_undo {
                            if u_resp.hovered() {
                                if light { accent_purple() } else { CREAM }
                            } else {
                                text_primary()
                            }
                        } else {
                            text_muted().gamma_multiply(0.40)
                        };
                        paint_circular_undo_redo_icon(ui.painter(), u_rect, false, u_col);
                        if u_resp.on_hover_text(u_tip).clicked() && can_undo {
                            undo_clicked = true;
                        }

                        // Separador sutil central
                        let (sep_rect, _) =
                            ui.allocate_exact_size(egui::vec2(1.0, 14.0), egui::Sense::hover());
                        ui.painter().line_segment(
                            [sep_rect.center_top(), sep_rect.center_bottom()],
                            Stroke::new(1.0_f32, border_plum().gamma_multiply(0.70)),
                        );

                        // Botón derecho: Rehacer (flecha circular a la derecha)
                        let (r_rect, r_resp) = ui.allocate_exact_size(
                            egui::vec2(26.0, 22.0),
                            if can_redo {
                                egui::Sense::click()
                            } else {
                                egui::Sense::hover()
                            },
                        );
                        if can_redo && r_resp.hovered() {
                            ui.painter().rect_filled(
                                r_rect,
                                CornerRadius::same(5),
                                accent_purple().gamma_multiply(if light { 0.16 } else { 0.30 }),
                            );
                        }
                        let r_col = if can_redo {
                            if r_resp.hovered() {
                                if light { accent_purple() } else { CREAM }
                            } else {
                                text_primary()
                            }
                        } else {
                            text_muted().gamma_multiply(0.40)
                        };
                        paint_circular_undo_redo_icon(ui.painter(), r_rect, true, r_col);
                        if r_resp.on_hover_text(r_tip).clicked() && can_redo {
                            redo_clicked = true;
                        }
                    });
                });
        });
    (undo_clicked, redo_clicked)
}

/// Paleta dental compartida para el "Menú Color" (restauraciones en Módulo 4, modelos en Módulo 2 y Visor 3D).
pub const DENTAL_COLOR_SWATCHES: &[(&str, [f32; 3])] = &[
    ("Cerámica A2", [0.96, 0.94, 0.87]),
    ("Zirconia A1", [0.98, 0.98, 0.99]),
    ("Yeso / Muñón", [0.91, 0.85, 0.75]),
    ("Yeso Contraste (Tema Claro)", [0.74, 0.65, 0.54]),
    ("Antagonista Lila", [0.85, 0.80, 0.90]),
    ("Lavanda Profunda", [0.56, 0.45, 0.72]),
    ("Cemento Cian", [0.06, 0.78, 0.88]),
    ("Grosor Ámbar", [0.95, 0.60, 0.08]),
    ("Encía Rosa", [0.88, 0.58, 0.64]),
    ("Metal CoCr", [0.70, 0.74, 0.78]),
    ("Cera Azul", [0.22, 0.55, 0.86]),
    ("Cera Diagnóstica", [0.90, 0.81, 0.60]),
    ("Resina Modelo", [0.64, 0.58, 0.52]),
    ("Verde Menta", [0.28, 0.78, 0.62]),
];

/// Dibuja la cuadrícula de muestras dentales + selector RGB libre del **Menú Color**.
/// Devuelve `true` cuando el usuario modifica el color.
pub fn draw_dental_color_palette_controls(ui: &mut egui::Ui, color: &mut [f32; 3]) -> bool {
    use crate::core::i18n::tr;
    let mut changed = false;
    ui.label(
        egui::RichText::new(tr(
            "Muestras rápidas:",
            "Quick swatches:",
            "Amostras rápidas:",
        ))
        .size(10.0)
        .color(text_muted()),
    );
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = egui::vec2(4.0, 4.0);
        for &(lbl, rgb) in DENTAL_COLOR_SWATCHES {
            let c32 = Color32::from_rgb(
                (rgb[0] * 255.0).round() as u8,
                (rgb[1] * 255.0).round() as u8,
                (rgb[2] * 255.0).round() as u8,
            );
            let is_sel = (color[0] - rgb[0]).abs() < 0.02
                && (color[1] - rgb[1]).abs() < 0.02
                && (color[2] - rgb[2]).abs() < 0.02;
            let stroke = if is_sel {
                Stroke::new(2.0_f32, accent_emerald())
            } else {
                Stroke::new(1.0_f32, border_plum())
            };
            if ui
                .add(
                    egui::Button::new(egui::RichText::new("●").size(13.0).color(c32))
                        .fill(bg_deep())
                        .stroke(stroke)
                        .corner_radius(CornerRadius::same(5))
                        .min_size(egui::vec2(24.0, 22.0)),
                )
                .on_hover_text(lbl)
                .clicked()
            {
                *color = rgb;
                changed = true;
            }
        }
    });
    ui.add_space(4.0);
    ui.horizontal(|ui| {
        ui.label(
            egui::RichText::new(tr("Color RGB libre:", "Custom RGB:", "Cor RGB livre:"))
                .size(10.5)
                .color(text_primary()),
        );
        if ui.color_edit_button_rgb(color).changed() {
            changed = true;
        }
    });
    changed
}

/// Pestaña de caso o escena abierta en la barra superior de ventana.
#[derive(Debug, Clone)]
pub struct TitleBarTab {
    pub id: u64,
    pub title: String,
    pub active: bool,
    pub closable: bool,
}

/// Eventos interactivos emitidos por la barra superior (pestañas + botón de actualización).
#[derive(Debug, Clone, Default)]
pub struct TitleBarEvents {
    pub update_clicked: bool,
    pub switch_tab: Option<u64>,
    pub close_tab: Option<u64>,
    pub new_tab_clicked: bool,
}

/// Renderiza la barra superior de ventana personalizada (donde viven Minimizar, Expandir y Cerrar)
/// integrando de forma discreta los botones **Actualizaciones**, **Discord** y **Donar (`Ko-fi`)**.
pub fn show_custom_window_title_bar(
    ctx: &egui::Context,
    icon_tex: Option<&egui::TextureHandle>,
    window_title: &str,
) {
    let _ = show_custom_window_title_bar_full(ctx, icon_tex, window_title, &[], None);
}

/// Variante de la barra superior que además muestra el indicador/botón interactivo de actualización
/// de GitHub Releases junto a **Discord** y **Donar**. Devuelve `true` cuando el usuario hace clic.
pub fn show_custom_window_title_bar_with_updater(
    ctx: &egui::Context,
    icon_tex: Option<&egui::TextureHandle>,
    window_title: &str,
    updater: Option<&crate::core::updater::UpdaterController>,
) -> bool {
    show_custom_window_title_bar_full(ctx, icon_tex, window_title, &[], updater).update_clicked
}

/// Barra superior completa con gestión de **pestañas de casos/escenas**, botón de **Actualizaciones**,
/// **Discord**, **Donar (`Ko-fi`)** y controles nativos de ventana.
pub fn show_custom_window_title_bar_full(
    ctx: &egui::Context,
    icon_tex: Option<&egui::TextureHandle>,
    window_title: &str,
    tabs: &[TitleBarTab],
    updater: Option<&crate::core::updater::UpdaterController>,
) -> TitleBarEvents {
    use crate::core::i18n::tr;
    use crate::core::updater::{UpdaterPhase, CURRENT_APP_VERSION};
    use crate::core::win_assoc::{open_external_url, DISCORD_INVITE_URL, KOFI_DONATE_URL};

    let mut events = TitleBarEvents::default();
    let is_maximized = ctx.input(|i| i.viewport().maximized.unwrap_or(false));

    // Bordes y esquinas de redimensionado nativo (5 px) cuando la ventana no está maximizada
    if !is_maximized {
        let scr = ctx.screen_rect();
        let border = 5.0_f32;
        if let Some(pos) = ctx.input(|i| i.pointer.hover_pos()) {
            let left = pos.x <= scr.left() + border;
            let right = pos.x >= scr.right() - border;
            let top = pos.y <= scr.top() + border;
            let bottom = pos.y >= scr.bottom() - border;

            let resize_dir = match (left, right, top, bottom) {
                (true, _, true, _) => Some((egui::ResizeDirection::NorthWest, egui::CursorIcon::ResizeNwSe)),
                (_, true, true, _) => Some((egui::ResizeDirection::NorthEast, egui::CursorIcon::ResizeNeSw)),
                (true, _, _, true) => Some((egui::ResizeDirection::SouthWest, egui::CursorIcon::ResizeNeSw)),
                (_, true, _, true) => Some((egui::ResizeDirection::SouthEast, egui::CursorIcon::ResizeNwSe)),
                (true, _, _, _) => Some((egui::ResizeDirection::West, egui::CursorIcon::ResizeHorizontal)),
                (_, true, _, _) => Some((egui::ResizeDirection::East, egui::CursorIcon::ResizeHorizontal)),
                (_, _, true, _) => Some((egui::ResizeDirection::North, egui::CursorIcon::ResizeVertical)),
                (_, _, _, true) => Some((egui::ResizeDirection::South, egui::CursorIcon::ResizeVertical)),
                _ => None,
            };
            if let Some((dir, cur_icon)) = resize_dir {
                ctx.set_cursor_icon(cur_icon);
                if ctx.input(|i| i.pointer.primary_pressed()) {
                    ctx.send_viewport_cmd(egui::ViewportCommand::BeginResize(dir));
                }
            }
        }
    }

    let bar_h = 28.0_f32;
    let light = is_light();
    let bar_bg = if light {
        Color32::from_rgb(0xEC, 0xE2, 0xCF)
    } else {
        Color32::from_rgb(0x11, 0x01, 0x17)
    };
    let bar_border = if light {
        Color32::from_rgb(0xD2, 0xC1, 0xDF)
    } else {
        Color32::from_rgb(0x3B, 0x11, 0x52)
    };

    egui::TopBottomPanel::top("apex_window_title_bar")
        .exact_height(bar_h)
        .frame(
            egui::Frame::NONE
                .fill(bar_bg)
                .stroke(Stroke::new(1.0_f32, bar_border))
                .inner_margin(Margin::ZERO),
        )
        .show(ctx, |ui| {
            let full_rect = ui.max_rect();
            ui.horizontal_centered(|ui| {
                ui.add_space(10.0);
                if let Some(tex) = icon_tex {
                    ui.add(
                        egui::Image::from_texture(tex)
                            .fit_to_exact_size(egui::vec2(15.0, 15.0)),
                    );
                } else {
                    let (er, _) = ui.allocate_exact_size(egui::vec2(15.0, 15.0), egui::Sense::hover());
                    draw_apex_tooth_emblem(ui.painter(), er);
                }
                ui.add_space(4.0);
                ui.label(
                    egui::RichText::new(window_title)
                        .size(11.0)
                        .strong()
                        .color(text_muted()),
                );

                // Pestañas de casos / escenas abiertas dentro de la barra superior
                if !tabs.is_empty() {
                    ui.add_space(6.0);
                    let sep_l = ui.cursor().left();
                    ui.painter().line_segment(
                        [
                            egui::pos2(sep_l, full_rect.top() + 6.0),
                            egui::pos2(sep_l, full_rect.bottom() - 6.0),
                        ],
                        Stroke::new(1.0_f32, bar_border),
                    );
                    ui.add_space(6.0);

                    let max_tabs_w = (full_rect.width() - 560.0).clamp(160.0, 720.0);
                    egui::ScrollArea::horizontal()
                        .id_salt("apex_titlebar_tabs_scroll")
                        .max_width(max_tabs_w)
                        .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysHidden)
                        .show(ui, |ui| {
                            ui.horizontal_centered(|ui| {
                                ui.spacing_mut().item_spacing.x = 4.0;
                                let per_tab_max_w = ((max_tabs_w - 30.0) / (tabs.len() as f32).max(1.0))
                                    .clamp(74.0, 148.0);
                                for tab in tabs {
                                    let tab_bg = if tab.active {
                                        if light {
                                            Color32::from_rgb(0xFB, 0xF7, 0xEE)
                                        } else {
                                            Color32::from_rgb(0x2D, 0x0E, 0x3D)
                                        }
                                    } else if light {
                                        Color32::from_rgb(0xE2, 0xD6, 0xBF)
                                    } else {
                                        Color32::from_rgb(0x1B, 0x05, 0x24)
                                    };
                                    let tab_stroke = if tab.active {
                                        Stroke::new(1.1_f32, accent_purple_bright())
                                    } else {
                                        Stroke::new(1.0_f32, bar_border)
                                    };
                                    let txt_col = if tab.active {
                                        text_primary()
                                    } else {
                                        text_muted()
                                    };

                                    egui::Frame::NONE
                                        .fill(tab_bg)
                                        .stroke(tab_stroke)
                                        .corner_radius(CornerRadius::same(5))
                                        .inner_margin(Margin::symmetric(6, 2))
                                        .show(ui, |ui| {
                                            ui.horizontal_centered(|ui| {
                                                ui.spacing_mut().item_spacing.x = 4.0;
                                                let short_title: String = if tab.title.chars().count() > 16 {
                                                    format!("{}…", tab.title.chars().take(15).collect::<String>())
                                                } else {
                                                    tab.title.clone()
                                                };
                                                let lbl_w = (per_tab_max_w - if tab.closable { 26.0 } else { 12.0 }).max(42.0);
                                                let btn_resp = ui
                                                    .add(
                                                        egui::Button::new(
                                                            egui::RichText::new(short_title)
                                                                .size(10.0)
                                                                .strong()
                                                                .color(txt_col),
                                                        )
                                                        .frame(false)
                                                        .min_size(egui::vec2(lbl_w.min(96.0), 16.0)),
                                                    )
                                                    .on_hover_text(&tab.title);
                                                if btn_resp.clicked() && !tab.active {
                                                    events.switch_tab = Some(tab.id);
                                                }
                                                if tab.closable {
                                                    let x_resp = ui
                                                        .add(
                                                            egui::Button::new(
                                                                egui::RichText::new("×")
                                                                    .size(11.0)
                                                                    .color(text_muted()),
                                                            )
                                                            .frame(false)
                                                            .min_size(egui::vec2(14.0, 16.0)),
                                                        )
                                                        .on_hover_text(tr(
                                                            "Cerrar pestaña",
                                                            "Close tab",
                                                            "Fechar aba",
                                                        ));
                                                    if x_resp.clicked() {
                                                        events.close_tab = Some(tab.id);
                                                    }
                                                }
                                            });
                                        });
                                }

                                if ui
                                    .add(
                                        egui::Button::new(
                                            egui::RichText::new("+")
                                                .strong()
                                                .size(12.0)
                                                .color(text_primary()),
                                        )
                                        .fill(bg_card())
                                        .stroke(Stroke::new(1.0_f32, bar_border))
                                        .corner_radius(CornerRadius::same(5))
                                        .min_size(egui::vec2(22.0, 20.0)),
                                    )
                                    .on_hover_text(tr(
                                        "Nueva pestaña de caso / escena",
                                        "New case / scene tab",
                                        "Nova aba de caso / cena",
                                    ))
                                    .clicked()
                                {
                                    events.new_tab_clicked = true;
                                }
                            });
                        });
                }

                // Controles de la derecha: [Actualizaciones] [Discord] [Donar] | [─] [□] [✕]
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.spacing_mut().item_spacing.x = 0.0;

                    // 1. Botón Cerrar (✕)
                    let (close_rect, close_resp) =
                        ui.allocate_exact_size(egui::vec2(40.0, bar_h), egui::Sense::click());
                    if close_resp.hovered() {
                        ui.painter().rect_filled(
                            close_rect,
                            CornerRadius::ZERO,
                            Color32::from_rgb(0xE8, 0x11, 0x23),
                        );
                    }
                    let close_fg = if close_resp.hovered() {
                        Color32::WHITE
                    } else {
                        text_primary()
                    };
                    let cc = close_rect.center();
                    let d = 4.5_f32;
                    ui.painter().line_segment(
                        [egui::pos2(cc.x - d, cc.y - d), egui::pos2(cc.x + d, cc.y + d)],
                        Stroke::new(1.4_f32, close_fg),
                    );
                    ui.painter().line_segment(
                        [egui::pos2(cc.x - d, cc.y + d), egui::pos2(cc.x + d, cc.y - d)],
                        Stroke::new(1.4_f32, close_fg),
                    );
                    if close_resp
                        .on_hover_text(tr("Cerrar", "Close", "Fechar"))
                        .clicked()
                    {
                        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                    }

                    // 2. Botón Expandir / Restaurar (□ / ❐)
                    let (max_rect, max_resp) =
                        ui.allocate_exact_size(egui::vec2(38.0, bar_h), egui::Sense::click());
                    if max_resp.hovered() {
                        let hov_bg = if light {
                            Color32::from_rgba_unmultiplied(0x6B, 0x21, 0xA8, 28)
                        } else {
                            Color32::from_rgba_unmultiplied(0xFF, 0xFF, 0xFF, 22)
                        };
                        ui.painter().rect_filled(max_rect, CornerRadius::ZERO, hov_bg);
                    }
                    let mc = max_rect.center();
                    let icon_stroke = Stroke::new(1.3_f32, text_primary());
                    if is_maximized {
                        let back_r = egui::Rect::from_center_size(
                            egui::pos2(mc.x + 1.5, mc.y - 1.5),
                            egui::vec2(7.5, 7.5),
                        );
                        let front_r = egui::Rect::from_center_size(
                            egui::pos2(mc.x - 1.5, mc.y + 1.5),
                            egui::vec2(7.5, 7.5),
                        );
                        ui.painter().rect_stroke(back_r, 0.5, icon_stroke, egui::StrokeKind::Inside);
                        ui.painter().rect_filled(front_r, 0.5, bar_bg);
                        ui.painter().rect_stroke(front_r, 0.5, icon_stroke, egui::StrokeKind::Inside);
                    } else {
                        let sq = egui::Rect::from_center_size(mc, egui::vec2(9.2, 9.2));
                        ui.painter().rect_stroke(sq, 0.5, icon_stroke, egui::StrokeKind::Inside);
                    }
                    if max_resp
                        .on_hover_text(if is_maximized {
                            tr("Restaurar tamaño", "Restore down", "Restaurar tamanho")
                        } else {
                            tr("Expandir / Maximizar", "Maximize", "Maximizar")
                        })
                        .clicked()
                    {
                        ctx.send_viewport_cmd(egui::ViewportCommand::Maximized(!is_maximized));
                    }

                    // 3. Botón Minimizar (─)
                    let (min_rect, min_resp) =
                        ui.allocate_exact_size(egui::vec2(38.0, bar_h), egui::Sense::click());
                    if min_resp.hovered() {
                        let hov_bg = if light {
                            Color32::from_rgba_unmultiplied(0x6B, 0x21, 0xA8, 28)
                        } else {
                            Color32::from_rgba_unmultiplied(0xFF, 0xFF, 0xFF, 22)
                        };
                        ui.painter().rect_filled(min_rect, CornerRadius::ZERO, hov_bg);
                    }
                    let mnc = min_rect.center();
                    ui.painter().line_segment(
                        [egui::pos2(mnc.x - 5.0, mnc.y), egui::pos2(mnc.x + 5.0, mnc.y)],
                        Stroke::new(1.4_f32, text_primary()),
                    );
                    if min_resp
                        .on_hover_text(tr("Minimizar", "Minimize", "Minimizar"))
                        .clicked()
                    {
                        ctx.send_viewport_cmd(egui::ViewportCommand::Minimized(true));
                    }

                    ui.add_space(6.0);
                    let sep_x = ui.cursor().right();
                    ui.painter().line_segment(
                        [
                            egui::pos2(sep_x, full_rect.top() + 6.0),
                            egui::pos2(sep_x, full_rect.bottom() - 6.0),
                        ],
                        Stroke::new(1.0_f32, bar_border),
                    );
                    ui.add_space(8.0);

                    // 4. Botón Donar (Ko-fi)
                    let kofi_fill = if light {
                        Color32::from_rgb(0xFF, 0xED, 0xE8)
                    } else {
                        Color32::from_rgb(0x36, 0x12, 0x1E)
                    };
                    let kofi_border = Color32::from_rgb(0xFF, 0x5E, 0x5B);
                    let kofi_txt = if light {
                        Color32::from_rgb(0xB9, 0x1C, 0x1C)
                    } else {
                        Color32::from_rgb(0xFF, 0xB4, 0xB0)
                    };
                    if ui
                        .add(
                            egui::Button::new(
                                egui::RichText::new(tr("☕ Donar", "☕ Donate", "☕ Doar"))
                                    .strong()
                                    .size(10.2)
                                    .color(kofi_txt),
                            )
                            .fill(kofi_fill)
                            .stroke(Stroke::new(1.0_f32, kofi_border))
                            .corner_radius(CornerRadius::same(5))
                            .min_size(egui::vec2(66.0, 20.0)),
                        )
                        .on_hover_text(format!(
                            "{} ({})",
                            tr(
                                "Apoyar el desarrollo en Ko-fi",
                                "Support development on Ko-fi",
                                "Apoiar o desenvolvimento no Ko-fi",
                            ),
                            KOFI_DONATE_URL
                        ))
                        .clicked()
                    {
                        open_external_url(KOFI_DONATE_URL);
                    }

                    ui.add_space(6.0);

                    // 5. Botón Unirse a Discord
                    let disc_fill = if light {
                        Color32::from_rgb(0xE8, 0xEB, 0xFF)
                    } else {
                        Color32::from_rgb(0x1B, 0x1E, 0x3B)
                    };
                    let disc_border = Color32::from_rgb(0x58, 0x65, 0xF2);
                    let disc_txt = if light {
                        Color32::from_rgb(0x37, 0x30, 0xA3)
                    } else {
                        Color32::from_rgb(0xC7, 0xD2, 0xFE)
                    };
                    if ui
                        .add(
                            egui::Button::new(
                                egui::RichText::new(tr("💬 Discord", "💬 Discord", "💬 Discord"))
                                    .strong()
                                    .size(10.2)
                                    .color(disc_txt),
                            )
                            .fill(disc_fill)
                            .stroke(Stroke::new(1.0_f32, disc_border))
                            .corner_radius(CornerRadius::same(5))
                            .min_size(egui::vec2(74.0, 20.0)),
                        )
                        .on_hover_text(format!(
                            "{} ({})",
                            tr(
                                "Unirse a la comunidad oficial en Discord",
                                "Join the official Discord community",
                                "Entrar na comunidade oficial no Discord",
                            ),
                            DISCORD_INVITE_URL
                        ))
                        .clicked()
                    {
                        open_external_url(DISCORD_INVITE_URL);
                    }

                    // 6. Botón / Aviso de Actualización (GitHub Releases)
                    if let Some(upd) = updater {
                        ui.add_space(6.0);
                        let snap = upd.snapshot();
                        let (lbl, fill, border_col, txt_col, hover_tip) = match &snap.phase {
                            UpdaterPhase::UpdateAvailable(info) => (
                                format!(
                                    "⬆ {} v{}",
                                    tr("Actualizar", "Update", "Atualizar"),
                                    info.latest_version
                                ),
                                if light {
                                    Color32::from_rgb(0xD1, 0xFA, 0xE5)
                                } else {
                                    Color32::from_rgb(0x0B, 0x3B, 0x2C)
                                },
                                accent_emerald(),
                                if light {
                                    Color32::from_rgb(0x06, 0x5F, 0x46)
                                } else {
                                    Color32::from_rgb(0xA7, 0xF3, 0xD0)
                                },
                                format!(
                                    "{} v{} → v{} ({})",
                                    tr(
                                        "Nueva versión disponible:",
                                        "New version available:",
                                        "Nova versão disponível:",
                                    ),
                                    info.current_version,
                                    info.latest_version,
                                    info.distribution.display_label()
                                ),
                            ),
                            UpdaterPhase::Downloading {
                                downloaded_bytes,
                                total_bytes,
                                ..
                            } => {
                                ctx.request_repaint_after(std::time::Duration::from_millis(100));
                                let pct = if *total_bytes > 0 {
                                    ((*downloaded_bytes as f64 / *total_bytes as f64) * 100.0)
                                        .clamp(0.0, 100.0)
                                } else {
                                    0.0
                                };
                                (
                                    format!("⬇ {:.0}%", pct),
                                    if light {
                                        Color32::from_rgb(0xE0, 0xF2, 0xFE)
                                    } else {
                                        Color32::from_rgb(0x0B, 0x2F, 0x42)
                                    },
                                    accent_cyan(),
                                    if light {
                                        Color32::from_rgb(0x03, 0x69, 0xA1)
                                    } else {
                                        Color32::from_rgb(0xBA, 0xE6, 0xFD)
                                    },
                                    tr(
                                        "Descargando actualización...",
                                        "Downloading update...",
                                        "Baixando atualização...",
                                    )
                                    .to_string(),
                                )
                            }
                            UpdaterPhase::Extracting { .. }
                            | UpdaterPhase::InstallingAndRestarting { .. } => {
                                ctx.request_repaint_after(std::time::Duration::from_millis(100));
                                (
                                    format!("⚙ {}", tr("Instalando...", "Installing...", "Instalando...")),
                                    if light {
                                        Color32::from_rgb(0xFE, 0xF3, 0xC7)
                                    } else {
                                        Color32::from_rgb(0x3B, 0x26, 0x0B)
                                    },
                                    accent_amber(),
                                    if light {
                                        Color32::from_rgb(0x92, 0x40, 0x0E)
                                    } else {
                                        Color32::from_rgb(0xFD, 0xE6, 0x8A)
                                    },
                                    tr(
                                        "Aplicando actualización y reiniciando...",
                                        "Applying update and restarting...",
                                        "Aplicando atualização e reiniciando...",
                                    )
                                    .to_string(),
                                )
                            }
                            UpdaterPhase::Checking => {
                                ctx.request_repaint_after(std::time::Duration::from_millis(150));
                                (
                                    format!("⟳ {}", tr("Buscando...", "Checking...", "Verificando...")),
                                    bg_card(),
                                    accent_purple_bright(),
                                    text_muted(),
                                    tr(
                                        "Consultando GitHub Releases...",
                                        "Checking GitHub Releases...",
                                        "Consultando GitHub Releases...",
                                    )
                                    .to_string(),
                                )
                            }
                            _ => (
                                format!("🔄 v{}", CURRENT_APP_VERSION),
                                if light {
                                    Color32::from_rgb(0xE8, 0xDF, 0xCC)
                                } else {
                                    Color32::from_rgb(0x23, 0x09, 0x31)
                                },
                                bar_border,
                                text_muted(),
                                tr(
                                    "Buscar actualizaciones en GitHub Releases",
                                    "Check for updates on GitHub Releases",
                                    "Verificar atualizações no GitHub Releases",
                                )
                                .to_string(),
                            ),
                        };
                        if ui
                            .add(
                                egui::Button::new(
                                    egui::RichText::new(lbl)
                                        .strong()
                                        .size(10.0)
                                        .color(txt_col),
                                )
                                .fill(fill)
                                .stroke(Stroke::new(1.0_f32, border_col))
                                .corner_radius(CornerRadius::same(5))
                                .min_size(egui::vec2(68.0, 20.0)),
                            )
                            .on_hover_text(hover_tip)
                            .clicked()
                        {
                            events.update_clicked = true;
                        }
                    }

                    // Zona central libre arrastrable para mover la ventana o maximizar con doble clic
                    let drag_rect = ui.available_rect_before_wrap();
                    if drag_rect.width() > 8.0 {
                        let drag_resp = ui.interact(
                            drag_rect,
                            egui::Id::new("apex_title_drag_zone"),
                            egui::Sense::click_and_drag(),
                        );
                        if drag_resp.double_clicked() {
                            ctx.send_viewport_cmd(egui::ViewportCommand::Maximized(!is_maximized));
                        } else if drag_resp.drag_started_by(egui::PointerButton::Primary) {
                            ctx.send_viewport_cmd(egui::ViewportCommand::StartDrag);
                        }
                    }
                });
            });
        });

    events
}

/// Ventana modal de confirmación y progreso del auto-actualizador (Windows Portable, Linux AppImage y macOS ARM64).
pub fn show_updater_modal<F: FnOnce()>(
    ctx: &egui::Context,
    open: &mut bool,
    updater: &crate::core::updater::UpdaterController,
    on_save_before_update: F,
) {
    use crate::core::i18n::tr;
    use crate::core::updater::{
        DistributionKind, UpdaterPhase, CURRENT_APP_VERSION, GITHUB_RELEASES_PAGE_URL,
    };
    use crate::core::win_assoc::open_external_url;

    let snap = updater.snapshot();
    if snap.should_request_app_close {
        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        return;
    }
    if !*open {
        return;
    }

    let mut is_open = *open;
    let mut close_requested = false;
    let mut confirm_info = None;
    let mut trigger_recheck = false;
    let mut open_url: Option<String> = None;

    egui::Window::new(tr(
        "⬆ Actualización — Apex DentalCraft",
        "⬆ Software Update — Apex DentalCraft",
        "⬆ Atualização — Apex DentalCraft",
    ))
    .id(egui::Id::new("apex_auto_updater_modal"))
    .open(&mut is_open)
    .collapsible(false)
    .resizable(false)
    .default_width(470.0)
    .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
    .show(ctx, |ui| {
        match &snap.phase {
            UpdaterPhase::Checking => {
                ctx.request_repaint_after(std::time::Duration::from_millis(120));
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label(tr(
                        "Consultando la última versión en GitHub Releases...",
                        "Checking latest release on GitHub Releases...",
                        "Verificando a versão mais recente no GitHub Releases...",
                    ));
                });
            }
            UpdaterPhase::UpToDate { latest_version } => {
                let dist = DistributionKind::detect_current();
                ui.label(
                    egui::RichText::new(format!(
                        "✔ {} (v{})",
                        tr(
                            "Tu versión está completamente al día",
                            "You are running the latest version",
                            "Sua versão está totalmente atualizada",
                        ),
                        latest_version
                    ))
                    .strong()
                    .size(13.0)
                    .color(accent_emerald()),
                );
                ui.add_space(4.0);
                ui.label(
                    egui::RichText::new(format!(
                        "{}: {}",
                        tr("Paquete detectado", "Detected package", "Pacote detectado"),
                        dist.display_label()
                    ))
                    .size(11.0)
                    .color(text_muted()),
                );
                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    if ui
                        .button(tr("🔄 Buscar de nuevo", "🔄 Check again", "🔄 Verificar novamente"))
                        .clicked()
                    {
                        trigger_recheck = true;
                    }
                    if ui
                        .button(tr("🌐 Ver Releases en GitHub", "🌐 View GitHub Releases", "🌐 Ver Releases no GitHub"))
                        .clicked()
                    {
                        open_url = Some(GITHUB_RELEASES_PAGE_URL.to_string());
                    }
                });
            }
            UpdaterPhase::UpdateAvailable(info) => {
                ui.label(
                    egui::RichText::new(format!(
                        "✨ {} v{}  (actual: v{})",
                        tr(
                            "Nueva versión disponible:",
                            "New version available:",
                            "Nova versão disponível:",
                        ),
                        info.latest_version,
                        info.current_version
                    ))
                    .strong()
                    .size(13.5)
                    .color(accent_emerald()),
                );
                ui.add_space(4.0);
                ui.label(
                    egui::RichText::new(format!(
                        "• {}: {}",
                        tr("Paquete detectado", "Detected package", "Pacote detectado"),
                        info.distribution.display_label()
                    ))
                    .size(11.0)
                    .color(text_primary()),
                );
                if let Some(ref asset) = info.matched_asset {
                    ui.label(
                        egui::RichText::new(format!(
                            "• {}: {} ({:.2} MB)",
                            tr("Archivo compatible", "Matching package", "Arquivo compatível"),
                            asset.name,
                            asset.size as f64 / 1_048_576.0
                        ))
                        .size(11.0)
                        .color(accent_cyan()),
                    );
                } else {
                    ui.label(
                        egui::RichText::new(tr(
                            "⚠ No se encontró un paquete directo para esta arquitectura en este lanzamiento.",
                            "⚠ No direct package matching this platform was found in this release.",
                            "⚠ Nenhum pacote direto compatível com esta plataforma foi encontrado.",
                        ))
                        .size(11.0)
                        .color(accent_amber()),
                    );
                }

                ui.add_space(6.0);
                egui::Frame::NONE
                    .fill(bg_deep())
                    .stroke(Stroke::new(1.0_f32, accent_emerald()))
                    .corner_radius(CornerRadius::same(6))
                    .inner_margin(Margin::symmetric(9, 7))
                    .show(ui, |ui| {
                        ui.label(
                            egui::RichText::new(tr(
                                "💾 Al pulsar Actualizar:\n\
                                 1. Se guardará automáticamente tu caso y trabajo actual.\n\
                                 2. Se descargará y descomprimirá la nueva versión.\n\
                                 3. Se eliminarán los archivos temporales sobrantes conservando intactos todos tus Casos, Librerías y configuración.\n\
                                 4. El programa se reiniciará automáticamente.",
                                "💾 When you click Update:\n\
                                 1. Your active case and work will be saved automatically.\n\
                                 2. The matching update package will be downloaded & extracted.\n\
                                 3. Temporary files will be cleaned up while preserving all Cases, Libraries & settings.\n\
                                 4. The application will restart automatically.",
                                "💾 Ao clicar em Atualizar:\n\
                                 1. Seu caso e trabalho atual serão salvos automaticamente.\n\
                                 2. O pacote compatível será baixado e extraído.\n\
                                 3. Arquivos temporários serão limpos preservando Casos, Bibliotecas e configurações.\n\
                                 4. O programa será reiniciado automaticamente.",
                            ))
                            .size(10.5)
                            .color(text_primary()),
                        );
                    });

                if !info.release_notes.trim().is_empty() {
                    ui.add_space(6.0);
                    ui.label(
                        egui::RichText::new(tr("Novedades:", "Release Notes:", "Novidades:"))
                            .strong()
                            .size(11.0),
                    );
                    egui::ScrollArea::vertical().max_height(120.0).show(ui, |ui| {
                        let preview: String = info.release_notes.chars().take(1200).collect();
                        ui.label(egui::RichText::new(preview).size(10.2).color(text_muted()));
                    });
                }

                ui.add_space(10.0);
                ui.horizontal(|ui| {
                    if info.matched_asset.is_some() {
                        if primary_button(
                            ui,
                            tr(
                                "⬇ Guardar, Actualizar y Reiniciar",
                                "⬇ Save, Update & Restart",
                                "⬇ Salvar, Atualizar e Reiniciar",
                            ),
                        )
                        .clicked()
                        {
                            confirm_info = Some(info.clone());
                        }
                    } else if primary_button(
                        ui,
                        tr("🌐 Abrir descarga en GitHub", "🌐 Open GitHub Download", "🌐 Abrir download no GitHub"),
                    )
                    .clicked()
                    {
                        open_url = Some(if info.html_url.is_empty() {
                            GITHUB_RELEASES_PAGE_URL.to_string()
                        } else {
                            info.html_url.clone()
                        });
                    }

                    if ui.button(tr("Ahora no", "Not now", "Agora não")).clicked() {
                        close_requested = true;
                    }
                });
            }
            UpdaterPhase::Downloading {
                info,
                downloaded_bytes,
                total_bytes,
            } => {
                ctx.request_repaint_after(std::time::Duration::from_millis(80));
                let frac = if *total_bytes > 0 {
                    (*downloaded_bytes as f32 / *total_bytes as f32).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                ui.label(
                    egui::RichText::new(format!(
                        "⬇ {} v{}...",
                        tr("Descargando Apex DentalCraft", "Downloading Apex DentalCraft", "Baixando Apex DentalCraft"),
                        info.latest_version
                    ))
                    .strong()
                    .color(accent_cyan()),
                );
                ui.add_space(6.0);
                ui.add(
                    egui::ProgressBar::new(frac)
                        .show_percentage()
                        .animate(true),
                );
                ui.label(
                    egui::RichText::new(format!(
                        "{:.2} MB / {:.2} MB",
                        *downloaded_bytes as f64 / 1_048_576.0,
                        *total_bytes as f64 / 1_048_576.0
                    ))
                    .size(10.5)
                    .color(text_muted()),
                );
            }
            UpdaterPhase::Extracting { info } => {
                ctx.request_repaint_after(std::time::Duration::from_millis(80));
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label(
                        egui::RichText::new(format!(
                            "📦 {} v{}...",
                            tr(
                                "Descomprimiendo y preparando actualización",
                                "Extracting and preparing update",
                                "Extraindo e preparando atualização",
                            ),
                            info.latest_version
                        ))
                        .strong()
                        .color(accent_amber()),
                    );
                });
            }
            UpdaterPhase::InstallingAndRestarting { info } => {
                ctx.request_repaint_after(std::time::Duration::from_millis(80));
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label(
                        egui::RichText::new(format!(
                            "🚀 {} v{}...",
                            tr(
                                "Instalando, limpiando archivos temporales y reiniciando",
                                "Installing, cleaning temporary files & restarting",
                                "Instalando, limpando temporários e reiniciando",
                            ),
                            info.latest_version
                        ))
                        .strong()
                        .color(accent_emerald()),
                    );
                });
            }
            UpdaterPhase::Error {
                message,
                fallback_url,
            } => {
                ui.label(
                    egui::RichText::new(format!("⚠ {}", message))
                        .size(11.0)
                        .color(accent_amber()),
                );
                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    if ui
                        .button(tr("🔄 Reintentar", "🔄 Retry", "🔄 Tentar novamente"))
                        .clicked()
                    {
                        trigger_recheck = true;
                    }
                    if ui
                        .button(tr("🌐 Abrir GitHub Releases", "🌐 Open GitHub Releases", "🌐 Abrir GitHub Releases"))
                        .clicked()
                    {
                        open_url = Some(fallback_url.clone());
                    }
                });
            }
            UpdaterPhase::Idle => {
                ui.label(format!(
                    "{}: v{}",
                    tr("Versión actual", "Current version", "Versão atual"),
                    CURRENT_APP_VERSION
                ));
                if primary_button(
                    ui,
                    tr("🔄 Buscar actualizaciones ahora", "🔄 Check for updates now", "🔄 Verificar atualizações agora"),
                )
                .clicked()
                {
                    trigger_recheck = true;
                }
            }
        }
    });

    *open = is_open && !close_requested;
    if let Some(url) = open_url {
        open_external_url(&url);
    }
    if trigger_recheck {
        updater.check_in_background(false);
    }
    if let Some(info) = confirm_info {
        on_save_before_update();
        updater.start_update_in_background(info);
    }
}

/// Destructive / delete action button adapting to Dark or Light themes.
pub fn danger_button(ui: &mut egui::Ui, label: &str) -> egui::Response {
    if is_light() {
        ui.add(
            egui::Button::new(egui::RichText::new(label).strong().color(Color32::from_rgb(0x88, 0x13, 0x37)))
                .fill(Color32::from_rgb(0xFE, 0xE2, 0xE2))
                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0xE1, 0x1D, 0x48)))
                .corner_radius(CornerRadius::same(6)),
        )
    } else {
        ui.add(
            egui::Button::new(egui::RichText::new(label).strong().color(DANGER_FG))
                .fill(DANGER_BG)
                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x9F, 0x12, 0x39)))
                .corner_radius(CornerRadius::same(6)),
        )
    }
}
