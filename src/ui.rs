use std::f32::consts::PI;
use std::sync::{Arc, Mutex};

use eframe::egui::{
    self, Align2, Color32, CursorIcon, FontId, Pos2, Rect, Rounding, Sense, Stroke, Vec2,
};

use crate::sim::{
    match_gear_for_speed, BenchMode, BORE_M, CLEARANCE_VOL_M3, CONROD_M, CRANK_RADIUS_M,
    DISP_VOL_M3, DYNO_BINS, DYNO_MAX_RPM, DYNO_MIN_RPM, EXHAUST_CLOSES_DEG,
    EXHAUST_OPENS_DEG, HOLD_RPM_RANGE, INTAKE_CLOSES_DEG, INTAKE_OPENS_DEG, KNOCK_LAMBDA,
    KNOCK_SPARK_OFFSET_DEG, LAMBDA_RANGE, PV_POINTS, SCOPE_LEN, SharedControls, SPARK_OFFSET_RANGE_DEG,
    STROKE_M, StrokePhase, TelemetrySnapshot, TRUMPET_MAX_M, TRUMPET_MIN_M, V_ANGLE_DEG,
};

// 2000s F1 Telemetry Workstation Palette (Machined Gunmetal & Phosphor CRT/LCD)
const BG_CANVAS: Color32 = Color32::from_rgb(7, 10, 14);
const BG_WELL: Color32 = Color32::from_rgb(5, 9, 13);
const BG_HEADER: Color32 = Color32::from_rgb(20, 26, 35);
const BG_PILL: Color32 = Color32::from_rgb(16, 21, 29);
const BORDER_SUBTLE: Color32 = Color32::from_rgb(34, 43, 56);
const BORDER_HI: Color32 = Color32::from_rgb(56, 69, 88);
const BORDER_LO: Color32 = Color32::from_rgb(8, 11, 16);
const TEXT_PRIMARY: Color32 = Color32::from_rgb(230, 238, 246);
const TEXT_MUTED: Color32 = Color32::from_rgb(118, 132, 150);
const ACCENT_GREEN: Color32 = Color32::from_rgb(62, 214, 128);
const ACCENT_AMBER: Color32 = Color32::from_rgb(238, 166, 52);
const ACCENT_RED: Color32 = Color32::from_rgb(228, 72, 68);
const ACCENT_CYAN: Color32 = Color32::from_rgb(68, 198, 242);

#[inline]
fn bg_card() -> Color32 {
    Color32::from_rgba_unmultiplied(12, 16, 22, 228)
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum DiagnosticPlot {
    PvDiagram,
    PortPressure,
    Waveform,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum EnginePart {
    None,
    CylinderBlock,
    PneumaticHeads,
    SparkPlugs,
    CrankHubStarter,
    IntakeTrumpets,
    FlywheelHandCrank,
}

pub struct FormulaApp {
    controls: Arc<Mutex<SharedControls>>,
    telemetry: Arc<Mutex<TelemetrySnapshot>>,
    diag_plot: DiagnosticPlot,
    visuals_applied: bool,
    space_was_down: bool,

    // 3D Orbit Camera
    cam_yaw: f32,
    cam_pitch: f32,
    cam_zoom: f32,
    orbiting: bool,
    track_cam_blend: f32,
    wheel_angle_rad: f32,
    track_scroll_m: f32,
    last_shown_gear: usize,
    gear_flash_timer: f32,

    // Direct 3D / Slider Interaction State
    active_drag_part: EnginePart,
    last_hovered_part: EnginePart,
    holding_starter: bool,
    dragging_throttle_bar: bool,
    last_crank_pointer_angle: Option<f32>,
}

impl FormulaApp {
    pub fn new(
        controls: Arc<Mutex<SharedControls>>,
        telemetry: Arc<Mutex<TelemetrySnapshot>>,
    ) -> Self {
        Self {
            controls,
            telemetry,
            diag_plot: DiagnosticPlot::PvDiagram,
            visuals_applied: false,
            space_was_down: false,
            cam_yaw: -0.62,
            cam_pitch: 0.34,
            cam_zoom: 1.0,
            orbiting: false,
            track_cam_blend: 0.0,
            wheel_angle_rad: 0.0,
            track_scroll_m: 0.0,
            last_shown_gear: 0,
            gear_flash_timer: 0.0,
            active_drag_part: EnginePart::None,
            last_hovered_part: EnginePart::None,
            holding_starter: false,
            dragging_throttle_bar: false,
            last_crank_pointer_angle: None,
        }
    }

    fn apply_obsidian_style(&mut self, ctx: &egui::Context) {
        if self.visuals_applied {
            return;
        }
        self.visuals_applied = true;

        // Replace default programmer fonts with DIN/Tahoma proportional + Consolas tabular monospace
        let mut fonts = egui::FontDefinitions::default();
        let mut loaded_custom = false;
        if let Ok(bytes) = std::fs::read(r"C:\Windows\Fonts\bahnschrift.ttf")
            .or_else(|_| std::fs::read(r"C:\Windows\Fonts\tahoma.ttf"))
            .or_else(|_| std::fs::read(r"C:\Windows\Fonts\segoeui.ttf"))
        {
            fonts
                .font_data
                .insert("din".to_owned(), egui::FontData::from_owned(bytes));
            if let Some(fam) = fonts.families.get_mut(&egui::FontFamily::Proportional) {
                fam.insert(0, "din".to_owned());
            }
            loaded_custom = true;
        }
        if let Ok(bytes) = std::fs::read(r"C:\Windows\Fonts\consola.ttf")
            .or_else(|_| std::fs::read(r"C:\Windows\Fonts\lucon.ttf"))
            .or_else(|_| std::fs::read(r"C:\Windows\Fonts\cour.ttf"))
        {
            fonts
                .font_data
                .insert("mono".to_owned(), egui::FontData::from_owned(bytes));
            if let Some(fam) = fonts.families.get_mut(&egui::FontFamily::Monospace) {
                fam.insert(0, "mono".to_owned());
            }
            loaded_custom = true;
        }
        if loaded_custom {
            ctx.set_fonts(fonts);
        }

        let mut style = (*ctx.style()).clone();
        style.visuals.window_fill = BG_CANVAS;
        style.visuals.panel_fill = BG_CANVAS;
        style.visuals.extreme_bg_color = BG_WELL;
        style.visuals.faint_bg_color = BG_PILL;
        style.visuals.widgets.noninteractive.bg_fill = Color32::TRANSPARENT;
        style.visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0_f32, BORDER_SUBTLE);
        style.visuals.widgets.noninteractive.rounding = Rounding::ZERO;
        style.visuals.widgets.inactive.bg_fill = BG_PILL;
        style.visuals.widgets.inactive.bg_stroke = Stroke::new(1.0_f32, BORDER_SUBTLE);
        style.visuals.widgets.inactive.rounding = Rounding::ZERO;
        style.visuals.widgets.hovered.bg_fill = BG_HEADER;
        style.visuals.widgets.hovered.bg_stroke = Stroke::new(1.0_f32, BORDER_HI);
        style.visuals.widgets.hovered.rounding = Rounding::ZERO;
        style.visuals.widgets.active.bg_fill = Color32::from_rgb(30, 38, 50);
        style.visuals.widgets.active.bg_stroke = Stroke::new(1.0_f32, ACCENT_CYAN);
        style.visuals.widgets.active.rounding = Rounding::ZERO;
        style.visuals.selection.bg_fill = Color32::from_rgb(24, 58, 44);
        style.visuals.selection.stroke = Stroke::new(1.0_f32, ACCENT_GREEN);
        style.spacing.item_spacing = Vec2::new(6.0, 4.0);
        ctx.set_style(style);
    }

    fn handle_keyboard(
        &mut self,
        ctx: &egui::Context,
        ctrl: &mut SharedControls,
        snap: &TelemetrySnapshot,
    ) {
        let dt = ctx.input(|i| i.unstable_dt).clamp(0.001, 0.05) as f64;
        ctx.input(|i| {
            let space = i.key_down(egui::Key::Space);
            if space {
                ctrl.throttle = 1.0;
                self.space_was_down = true;
            } else if self.space_was_down {
                ctrl.throttle = 0.0;
                self.space_was_down = false;
            }

            if i.key_down(egui::Key::ArrowUp) || i.key_down(egui::Key::W) {
                ctrl.throttle = (ctrl.throttle + 1.8 * dt).clamp(0.0, 1.0);
            }
            if i.key_down(egui::Key::ArrowDown) || i.key_down(egui::Key::S) {
                ctrl.throttle = (ctrl.throttle - 2.2 * dt).clamp(0.0, 1.0);
            }
            if i.key_pressed(egui::Key::ArrowRight) || i.key_pressed(egui::Key::X) {
                // Paddling up during the auto lap hands the car over to the player
                if ctrl.bench_mode != BenchMode::TrackManualGearbox {
                    let was_lap = ctrl.bench_mode == BenchMode::MonzaHotlapAuto;
                    ctrl.bench_mode = BenchMode::TrackManualGearbox;
                    ctrl.requested_gear = if was_lap {
                        (snap.gear + 1).clamp(1, 7)
                    } else {
                        match_gear_for_speed(snap.speed_kmh)
                    };
                } else {
                    ctrl.requested_gear = (ctrl.requested_gear + 1).min(7);
                }
            }
            if i.key_pressed(egui::Key::ArrowLeft) || i.key_pressed(egui::Key::Z) {
                if matches!(
                    ctrl.bench_mode,
                    BenchMode::TrackManualGearbox | BenchMode::MonzaHotlapAuto
                ) {
                    if ctrl.requested_gear <= 1 && snap.speed_kmh < 25.0 {
                        ctrl.bench_mode = BenchMode::FreeRev;
                    } else {
                        ctrl.bench_mode = BenchMode::TrackManualGearbox;
                        ctrl.requested_gear = ctrl.requested_gear.saturating_sub(1).max(1);
                    }
                }
            }
            if i.key_pressed(egui::Key::N) {
                ctrl.bench_mode = BenchMode::FreeRev;
            }
            if i.key_pressed(egui::Key::M) {
                ctrl.muted = !ctrl.muted;
            }
            if i.key_pressed(egui::Key::Q) {
                ctrl.request_quick_start();
            }
            if i.modifiers.ctrl && i.key_pressed(egui::Key::F) {
                ctrl.coolant_heater_on = true;
                ctrl.oil_heater_on = true;
                ctrl.n2_pressure_bar = 165.0;
                ctrl.fuel_pump_on = true;
                ctrl.ignition_on = true;
                ctrl.starter_active = false;
                ctrl.bench_mode = BenchMode::FreeRev;
                ctrl.throttle = 0.0;
                ctrl.birthday_trigger = true;
            }
            if i.key_pressed(egui::Key::R) {
                self.cam_yaw = -0.62;
                self.cam_pitch = 0.34;
                self.cam_zoom = 1.0;
            }
            if i.key_pressed(egui::Key::Escape) {
                ctrl.coolant_heater_on = false;
                ctrl.oil_heater_on = false;
                ctrl.fuel_pump_on = false;
                ctrl.ignition_on = false;
                ctrl.starter_active = false;
                ctrl.n2_pressure_bar = 0.0;
                ctrl.throttle = 0.0;
                ctrl.bench_mode = BenchMode::FreeRev;
                ctrl.requested_gear = 1;
                ctrl.reset_repair_trigger = true;
                self.cam_yaw = -0.62;
                self.cam_pitch = 0.34;
                self.cam_zoom = 1.0;
            }
        });
    }
}

impl eframe::App for FormulaApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.apply_obsidian_style(ctx);
        ctx.request_repaint();

        let snap = { self.telemetry.lock().unwrap().clone() };
        let mut ctrl = { *self.controls.lock().unwrap() };
        let orig_mode = ctrl.bench_mode;
        let orig_gear = ctrl.requested_gear;

        self.handle_keyboard(ctx, &mut ctrl, &snap);

        egui::CentralPanel::default()
            .frame(egui::Frame::none().fill(BG_CANVAS))
            .show(ctx, |ui| {
                let full_rect = ui.max_rect();
                let painter = ui.painter_at(full_rect);
                draw_viewport_backdrop(&painter, full_rect, 58.0, 24.0);

                let arena_center = Pos2::new(
                    full_rect.left() + full_rect.width() * 0.45,
                    full_rect.top() + full_rect.height() * 0.55,
                );
                let arena_scale_base = (full_rect.height() * 0.88).min(full_rect.width() * 0.58);

                // 1. CAMERA ORBIT (Middle Mouse Button Drag + Secondary Fallback + Wheel Zoom)
                ctx.input(|i| {
                    let mmb_or_rmb = i.pointer.button_down(egui::PointerButton::Middle)
                        || i.pointer.button_down(egui::PointerButton::Secondary);
                    if mmb_or_rmb {
                        let delta = i.pointer.delta();
                        if self.orbiting || delta.length_sq() > 0.0 {
                            self.orbiting = true;
                            self.cam_yaw += delta.x * 0.0085;
                            self.cam_pitch = (self.cam_pitch + delta.y * 0.0070).clamp(-1.25, 1.35);
                        }
                    } else {
                        self.orbiting = false;
                    }

                    let scroll_y = i.raw_scroll_delta.y;
                    if scroll_y.abs() > 0.1 {
                        self.cam_zoom = (self.cam_zoom * (1.0 + scroll_y * 0.0012)).clamp(0.45, 3.20);
                    }
                });

                let dt = ctx.input(|i| i.unstable_dt).clamp(0.001, 0.05);
                if snap.gear != self.last_shown_gear {
                    self.last_shown_gear = snap.gear;
                    self.gear_flash_timer = 0.18;
                } else {
                    self.gear_flash_timer = (self.gear_flash_timer - dt).max(0.0);
                }
                let target_blend = if ctrl.track_drag_enabled { 1.0 } else { 0.0 };
                self.track_cam_blend += (target_blend - self.track_cam_blend) * (7.0 * dt).min(1.0);
                if self.track_cam_blend < 0.002 && target_blend == 0.0 {
                    self.track_cam_blend = 0.0;
                } else if self.track_cam_blend > 0.998 && target_blend == 1.0 {
                    self.track_cam_blend = 1.0;
                }
                let speed_ms = (snap.speed_kmh as f32 / 3.6).max(0.0);
                self.wheel_angle_rad = (self.wheel_angle_rad + (speed_ms / 0.33) * dt) % (2.0 * PI);
                self.track_scroll_m = (self.track_scroll_m + speed_ms * dt) % 1.0;

                // 2. HUD LAYOUT RECTS
                let throttle_h = (full_rect.height() * 0.44).clamp(240.0, 380.0);
                let throttle_top = full_rect.center().y - throttle_h * 0.52;
                let throttle_bar_rect =
                    Rect::from_min_size(Pos2::new(full_rect.left() + 28.0, throttle_top), Vec2::new(24.0, throttle_h));
                let throttle_hit_rect = throttle_bar_rect.expand2(Vec2::new(14.0, 10.0));

                let right_w = 332.0_f32;
                let right_hud_rect = Rect::from_min_max(
                    Pos2::new(full_rect.right() - right_w - 18.0, full_rect.top() + 68.0),
                    Pos2::new(full_rect.right() - 18.0, full_rect.bottom() - 32.0),
                );

                let ecu_rect = Rect::from_min_size(
                    Pos2::new(full_rect.left() + 18.0, full_rect.bottom() - 32.0 - ECU_CARD_SIZE.y),
                    ECU_CARD_SIZE,
                );

                let pointer_pos = ctx.input(|i| i.pointer.interact_pos());
                let hover_pos = ctx.input(|i| i.pointer.hover_pos());
                let pos_over_hud = |p: Pos2| {
                    throttle_hit_rect.contains(p)
                        || right_hud_rect.contains(p)
                        || ecu_rect.contains(p)
                        || p.y < full_rect.top() + 58.0
                        || p.y > full_rect.bottom() - 24.0
                };

                // 3. BUILD & RENDER LOW-POLY 3D V10 (single-pass with cached hover highlight)
                let cam_dist = 1.55 + self.track_cam_blend * 2.75;
                let vib_amp = if snap.is_running {
                    (1.0 - self.track_cam_blend) * 0.0010 * (0.25 + snap.effective_throttle as f32 * 0.75)
                } else {
                    0.0
                };
                let vib_phase = (snap.crank_angle_rad as f32) * 5.0;
                let cam_target = [
                    vib_phase.sin() * vib_amp,
                    0.11 + self.track_cam_blend * 0.12 + vib_phase.cos() * vib_amp * 0.6,
                    -0.58 * self.track_cam_blend,
                ];
                let hit_scale = self.cam_zoom * (1.55 / cam_dist);
                let cam = Camera3D::new(
                    arena_center,
                    arena_scale_base * self.cam_zoom,
                    self.cam_yaw,
                    self.cam_pitch,
                    cam_dist,
                    cam_target,
                );

                let active_highlight = if self.active_drag_part != EnginePart::None {
                    self.active_drag_part
                } else {
                    self.last_hovered_part
                };
                let mut scene = Scene3D::default();
                let hits = build_v10_scene_3d(&cam, &mut scene, &snap, &ctrl, active_highlight);
                if self.track_cam_blend > 0.01 {
                    push_wireframe_f1_car(
                        &cam,
                        &mut scene,
                        self.track_cam_blend,
                        self.wheel_angle_rad,
                        self.track_scroll_m,
                        speed_ms,
                    );
                }
                scene.render(&painter);

                let hovered_part = hover_pos
                    .filter(|p| !pos_over_hud(*p))
                    .map(|p| hits.hit_test(p, hit_scale))
                    .unwrap_or(EnginePart::None);
                self.last_hovered_part = hovered_part;

                // 4. DIRECT 3D ENGINE INTERACTION LAYER
                let engine_resp = ui.interact(
                    full_rect,
                    ui.id().with("engine_3d_space"),
                    Sense::click_and_drag(),
                );

                if engine_resp.drag_started_by(egui::PointerButton::Primary) {
                    if let Some(pos) = pointer_pos.filter(|p| !pos_over_hud(*p)) {
                        let part = hits.hit_test(pos, hit_scale);
                        self.active_drag_part = part;
                        if part == EnginePart::FlywheelHandCrank {
                            let d = pos - hits.front_pulley_pos;
                            self.last_crank_pointer_angle = Some(d.y.atan2(d.x));
                        } else if part == EnginePart::CrankHubStarter {
                            self.holding_starter = true;
                        }
                    }
                }
                if engine_resp.dragged_by(egui::PointerButton::Primary) {
                    match self.active_drag_part {
                        EnginePart::IntakeTrumpets => {
                            let dy = engine_resp.drag_delta().y as f64;
                            ctrl.throttle = (ctrl.throttle - dy / 160.0).clamp(0.0, 1.0);
                        }
                        EnginePart::FlywheelHandCrank => {
                            if let Some(pos) = pointer_pos {
                                let d = pos - hits.front_pulley_pos;
                                let ang = d.y.atan2(d.x);
                                if let Some(prev) = self.last_crank_pointer_angle {
                                    let mut delta = ang - prev;
                                    if delta > PI {
                                        delta -= 2.0 * PI;
                                    } else if delta < -PI {
                                        delta += 2.0 * PI;
                                    }
                                    ctrl.manual_crank_delta_rad += delta as f64;
                                }
                                self.last_crank_pointer_angle = Some(ang);
                            }
                        }
                        _ => {}
                    }
                }
                if !ctx.input(|i| i.pointer.primary_down()) {
                    self.active_drag_part = EnginePart::None;
                    self.holding_starter = false;
                    self.last_crank_pointer_angle = None;
                }

                if engine_resp.clicked() {
                    if let Some(pos) = pointer_pos.filter(|p| !pos_over_hud(*p)) {
                        match hits.hit_test(pos, hit_scale) {
                            EnginePart::CylinderBlock => ctrl.set_preheat(!ctrl.preheat_on()),
                            EnginePart::PneumaticHeads => ctrl.toggle_pneumatics(),
                            EnginePart::SparkPlugs => ctrl.toggle_arm(),
                            _ => {}
                        }
                    }
                }

                let mut starter_down = self.holding_starter;
                if engine_resp.is_pointer_button_down_on()
                    && ctx.input(|i| i.pointer.primary_down())
                {
                    if let Some(pos) = pointer_pos.filter(|p| !pos_over_hud(*p)) {
                        if hits.hit_test(pos, hit_scale) == EnginePart::CrankHubStarter {
                            self.holding_starter = true;
                            starter_down = true;
                        }
                    }
                }
                ctrl.starter_active = starter_down;

                if self.orbiting {
                    ctx.set_cursor_icon(CursorIcon::Grabbing);
                } else if active_highlight != EnginePart::None {
                    let show_grab = matches!(
                        active_highlight,
                        EnginePart::IntakeTrumpets | EnginePart::FlywheelHandCrank
                    );
                    ctx.set_cursor_icon(if show_grab {
                        CursorIcon::Grab
                    } else {
                        CursorIcon::PointingHand
                    });
                }

                // 5. TOP OPEN-SPACE TACHOMETER & SHIFT LIGHTS (clean, buttonless top bar)
                let gear_flash = (self.gear_flash_timer / 0.18).clamp(0.0, 1.0);
                draw_top_hud(&painter, full_rect, &snap, &ctrl, gear_flash);

                // 6. LEFT VERTICAL THROTTLE SLIDER + KEYBIND MARKINGS
                draw_vertical_throttle_slider(
                    ui,
                    &painter,
                    throttle_bar_rect,
                    throttle_hit_rect,
                    &snap,
                    &mut ctrl,
                    &mut self.dragging_throttle_bar,
                );

                // 6b. ECU TUNING & RPM-HOLD CARD
                draw_ecu_card(ui, &painter, ecu_rect, &snap, &mut ctrl);

                // 7. RIGHT-SIDE CLEAN TELEMETRY GRAPHS
                draw_right_hud(ui, right_hud_rect, &snap, &mut ctrl, &mut self.diag_plot);

                // 8. DOCKED BOTTOM TELEMETRY STATUS RAIL
                draw_footer_prompt(
                    ui,
                    &painter,
                    full_rect,
                    &snap,
                    &ctrl,
                    active_highlight,
                    &mut self.cam_yaw,
                    &mut self.cam_pitch,
                    &mut self.cam_zoom,
                );
            });

        let ui_changed_mode = ctrl.bench_mode != orig_mode;
        let ui_changed_gear = ctrl.requested_gear != orig_gear;
        {
            let mut guard = self.controls.lock().unwrap();
            let sim_mode = guard.bench_mode;
            let sim_gear = guard.requested_gear;
            *guard = ctrl;
            if !ui_changed_mode {
                guard.bench_mode = sim_mode;
            }
            if !ui_changed_gear {
                guard.requested_gear = sim_gear;
            }
        }
    }
}

// ============================================================================
// 3D CAMERA & BLINN-PHONG BACKFACE-CULLED LOW-POLY RENDERER
// ============================================================================

struct Camera3D {
    origin_2d: Pos2,
    scale_px: f32,
    cam_dist: f32,
    right: [f32; 3],
    up: [f32; 3],
    fwd: [f32; 3],
    target: [f32; 3],
    cam_pos: [f32; 3],
}

impl Camera3D {
    fn new(
        origin_2d: Pos2,
        scale_px: f32,
        yaw: f32,
        pitch: f32,
        cam_dist: f32,
        target: [f32; 3],
    ) -> Self {
        let cy = yaw.cos();
        let sy = yaw.sin();
        let cp = pitch.cos();
        let sp = pitch.sin();

        let fwd = [-sy * cp, -sp, cy * cp];
        let right = [cy, 0.0, sy];
        let up = [
            fwd[1] * right[2] - fwd[2] * right[1],
            fwd[2] * right[0] - fwd[0] * right[2],
            fwd[0] * right[1] - fwd[1] * right[0],
        ];
        let cam_pos = sub3(target, mul3(fwd, cam_dist));

        Self {
            origin_2d,
            scale_px,
            cam_dist,
            right,
            up,
            fwd,
            target,
            cam_pos,
        }
    }

    #[inline]
    fn project(&self, p: [f32; 3]) -> Option<(Pos2, f32, f32)> {
        let rel = [
            p[0] - self.target[0],
            p[1] - self.target[1],
            p[2] - self.target[2],
        ];
        let x_cam = rel[0] * self.right[0] + rel[1] * self.right[1] + rel[2] * self.right[2];
        let y_cam = rel[0] * self.up[0] + rel[1] * self.up[1] + rel[2] * self.up[2];
        let z_cam = self.cam_dist + (rel[0] * self.fwd[0] + rel[1] * self.fwd[1] + rel[2] * self.fwd[2]);
        if z_cam < 0.35 {
            return None;
        }
        let persp = self.scale_px / z_cam;
        let sx = self.origin_2d.x + x_cam * persp;
        let sy = self.origin_2d.y - y_cam * persp;
        if !sx.is_finite() || !sy.is_finite() || sx.abs() > 8000.0 || sy.abs() > 8000.0 {
            return None;
        }
        Some((Pos2::new(sx, sy), z_cam, persp))
    }
}

#[inline]
fn sub3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn add3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
fn mul3(a: [f32; 3], s: f32) -> [f32; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
fn dot3(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn norm3(a: [f32; 3]) -> [f32; 3] {
    let l = dot3(a, a).sqrt().max(1e-6);
    [a[0] / l, a[1] / l, a[2] / l]
}

#[inline]
fn tint_mix(a: Color32, b: Color32, t: f32) -> Color32 {
    let u = t.clamp(0.0, 1.0);
    Color32::from_rgba_unmultiplied(
        ((a.r() as f32) * (1.0 - u) + (b.r() as f32) * u) as u8,
        ((a.g() as f32) * (1.0 - u) + (b.g() as f32) * u) as u8,
        ((a.b() as f32) * (1.0 - u) + (b.b() as f32) * u) as u8,
        a.a(),
    )
}

#[derive(Clone, Copy)]
struct Material {
    base: Color32,
    spec: f32,
    shininess: f32,
    double_sided: bool,
}

impl Material {
    #[inline]
    fn matte(base: Color32) -> Self {
        Self { base, spec: 0.08, shininess: 12.0, double_sided: false }
    }

    #[inline]
    fn metal(base: Color32) -> Self {
        Self { base, spec: 0.34, shininess: 28.0, double_sided: false }
    }

    #[inline]
    fn inconel(base: Color32) -> Self {
        Self { base, spec: 0.28, shininess: 24.0, double_sided: false }
    }

    #[inline]
    fn glass(base: Color32) -> Self {
        Self { base, spec: 0.0, shininess: 8.0, double_sided: true }
    }
}

#[inline]
fn shade_material(mat: Material, normal: [f32; 3], world_c: [f32; 3], cam_pos: [f32; 3]) -> Color32 {
    let n = norm3(normal);
    let key = norm3([-0.42, 0.84, -0.34]);
    let rim = norm3([0.55, 0.25, 0.80]);
    let under = norm3([0.15, -0.92, -0.25]);

    let (k, r, u, spec_l) = if mat.double_sided {
        (dot3(n, key).abs(), dot3(n, rim).abs(), dot3(n, under).abs(), 0.0)
    } else {
        let k = dot3(n, key).max(0.0);
        let r = dot3(n, rim).max(0.0);
        let u = dot3(n, under).max(0.0);
        let view = norm3(sub3(cam_pos, world_c));
        let half_v = norm3(add3(key, view));
        let sp = if mat.spec > 0.0 {
            dot3(n, half_v).max(0.0).powf(mat.shininess) * mat.spec
        } else {
            0.0
        };
        (k, r, u, sp)
    };

    let gain = 0.34 + 0.56 * k + 0.16 * r + 0.08 * u;
    let spec_px = 255.0 * spec_l;
    Color32::from_rgba_unmultiplied(
        ((mat.base.r() as f32 * gain + spec_px).min(255.0)) as u8,
        ((mat.base.g() as f32 * gain + spec_px).min(255.0)) as u8,
        ((mat.base.b() as f32 * gain + spec_px + r * 8.0).min(255.0)) as u8,
        mat.base.a(),
    )
}

enum Prim3D {
    Poly {
        pts: Vec<Pos2>,
        fill: Color32,
    },
    Line {
        a: Pos2,
        b: Pos2,
        stroke: Stroke,
    },
    Circle {
        c: Pos2,
        r: f32,
        fill: Color32,
    },
}

struct DrawItem3D {
    depth: f32,
    prim: Prim3D,
}

#[derive(Default)]
struct Scene3D {
    items: Vec<DrawItem3D>,
}

impl Scene3D {
    /// Push an oriented, backface-culled, strokeless 3D convex polygon
    fn push_poly_oriented(
        &mut self,
        cam: &Camera3D,
        world_pts: &[[f32; 3]],
        out_normal: [f32; 3],
        mat: Material,
    ) {
        let n_verts = world_pts.len();
        if n_verts < 3 {
            return;
        }
        let mut center = [0.0_f32; 3];
        for &wp in world_pts {
            center = add3(center, wp);
        }
        center = mul3(center, 1.0 / n_verts as f32);

        if !mat.double_sided && dot3(out_normal, sub3(cam.cam_pos, center)) <= 0.0 {
            return;
        }

        let mut pts = Vec::with_capacity(n_verts);
        let mut depth_sum = 0.0_f32;
        for &wp in world_pts {
            if let Some((p2, z, _)) = cam.project(wp) {
                pts.push(p2);
                depth_sum += z;
            } else {
                return;
            }
        }

        // Signed 2D area guard: cull slivers and normalize CCW winding
        let mut area2 = 0.0_f32;
        for i in 0..n_verts {
            let a = pts[i];
            let b = pts[(i + 1) % n_verts];
            area2 += a.x * b.y - b.x * a.y;
        }
        if area2.abs() < 1.8 {
            return;
        }
        if area2 < 0.0 {
            pts.reverse();
        }

        let final_fill = if mat.spec <= 0.0 && mat.double_sided {
            mat.base
        } else {
            shade_material(mat, out_normal, center, cam.cam_pos)
        };

        self.items.push(DrawItem3D {
            depth: depth_sum / n_verts as f32,
            prim: Prim3D::Poly { pts, fill: final_fill },
        });
    }

    fn push_box_3d(
        &mut self,
        cam: &Camera3D,
        center: [f32; 3],
        ax_x: [f32; 3],
        ax_y: [f32; 3],
        ax_z: [f32; 3],
        hx: f32,
        hy: f32,
        hz: f32,
        mat: Material,
    ) {
        let vx = mul3(ax_x, hx);
        let vy = mul3(ax_y, hy);
        let vz = mul3(ax_z, hz);

        let p000 = sub3(sub3(sub3(center, vx), vy), vz);
        let p100 = sub3(sub3(add3(center, vx), vy), vz);
        let p110 = sub3(add3(add3(center, vx), vy), vz);
        let p010 = sub3(add3(sub3(center, vx), vy), vz);
        let p001 = add3(sub3(sub3(center, vx), vy), vz);
        let p101 = add3(sub3(add3(center, vx), vy), vz);
        let p111 = add3(add3(add3(center, vx), vy), vz);
        let p011 = add3(add3(sub3(center, vx), vy), vz);

        let nx = norm3(ax_x);
        let ny = norm3(ax_y);
        let nz = norm3(ax_z);
        let faces = [
            ([p000, p100, p110, p010], mul3(nz, -1.0)),
            ([p001, p011, p111, p101], nz),
            ([p000, p010, p011, p001], mul3(nx, -1.0)),
            ([p100, p101, p111, p110], nx),
            ([p000, p001, p101, p100], mul3(ny, -1.0)),
            ([p010, p110, p111, p011], ny),
        ];
        for (f, n) in &faces {
            self.push_poly_oriented(cam, f, *n, mat);
        }
    }

    /// 3D shaded segment rendered safely (falls back to disc cap when viewed head-on to avoid line normal glitches)
    fn push_rod(&mut self, cam: &Camera3D, a_w: [f32; 3], b_w: [f32; 3], radius_m: f32, col: Color32) {
        if let (Some((pa, za, s_a)), Some((pb, zb, s_b))) = (cam.project(a_w), cam.project(b_w)) {
            let r_px = (radius_m * 0.5 * (s_a + s_b)).clamp(0.7, 14.0);
            let len_sq = (pb - pa).length_sq();
            if len_sq < 1.5 {
                self.items.push(DrawItem3D {
                    depth: 0.5 * (za + zb),
                    prim: Prim3D::Circle { c: pa, r: r_px, fill: col },
                });
            } else {
                self.items.push(DrawItem3D {
                    depth: 0.5 * (za + zb),
                    prim: Prim3D::Line {
                        a: pa,
                        b: pb,
                        stroke: Stroke::new(r_px * 2.0, col),
                    },
                });
            }
        }
    }

    fn push_line_3d(&mut self, cam: &Camera3D, a_w: [f32; 3], b_w: [f32; 3], stroke: Stroke) {
        if let (Some((pa, za, _)), Some((pb, zb, _))) = (cam.project(a_w), cam.project(b_w)) {
            if (pb - pa).length_sq() >= 1.2 {
                self.items.push(DrawItem3D {
                    depth: 0.5 * (za + zb),
                    prim: Prim3D::Line { a: pa, b: pb, stroke },
                });
            }
        }
    }

    fn push_disc_3d(
        &mut self,
        cam: &Camera3D,
        center: [f32; 3],
        u_dir: [f32; 3],
        v_dir: [f32; 3],
        out_normal: [f32; 3],
        radius: f32,
        segs: usize,
        mat: Material,
    ) {
        let mut pts = Vec::with_capacity(segs);
        for k in 0..segs {
            let a = (k as f32 / segs as f32) * 2.0 * PI;
            pts.push(add3(
                center,
                add3(mul3(u_dir, a.cos() * radius), mul3(v_dir, a.sin() * radius)),
            ));
        }
        self.push_poly_oriented(cam, &pts, out_normal, mat);
    }

    fn push_cylinder_3d(
        &mut self,
        cam: &Camera3D,
        p0: [f32; 3],
        p1: [f32; 3],
        u_dir: [f32; 3],
        v_dir: [f32; 3],
        r0: f32,
        r1: f32,
        segs: usize,
        mat: Material,
        cap_ends: bool,
    ) {
        let axis_vec = sub3(p1, p0);
        let h = dot3(axis_vec, axis_vec).sqrt().max(1e-5);
        let w_dir = mul3(axis_vec, 1.0 / h);
        let slope = (r0 - r1) / h;

        for k in 0..segs {
            let a0 = (k as f32 / segs as f32) * 2.0 * PI;
            let a1 = ((k + 1) as f32 / segs as f32) * 2.0 * PI;
            let n0 = add3(mul3(u_dir, a0.cos()), mul3(v_dir, a0.sin()));
            let n1 = add3(mul3(u_dir, a1.cos()), mul3(v_dir, a1.sin()));
            let n_mid = norm3(add3(n0, n1));
            let out_n = norm3(add3(n_mid, mul3(w_dir, slope)));
            let q = [
                add3(p0, mul3(n0, r0)),
                add3(p1, mul3(n0, r1)),
                add3(p1, mul3(n1, r1)),
                add3(p0, mul3(n1, r0)),
            ];
            self.push_poly_oriented(cam, &q, out_n, mat);
        }
        if cap_ends {
            self.push_disc_3d(cam, p0, u_dir, v_dir, mul3(w_dir, -1.0), r0, segs, mat);
            self.push_disc_3d(cam, p1, u_dir, v_dir, w_dir, r1, segs, mat);
        }
    }

    /// Curved 3D tubular chain with parallel-transport framing (for sculpted tubular headers)
    fn push_tube_chain_3d(
        &mut self,
        cam: &Camera3D,
        pts: &[[f32; 3]],
        radii: &[f32],
        segs: usize,
        mat: Material,
    ) {
        let n_pts = pts.len();
        if n_pts < 2 || radii.len() != n_pts {
            return;
        }
        let mut tangents = Vec::with_capacity(n_pts);
        for i in 0..n_pts {
            let d = if i == 0 {
                sub3(pts[1], pts[0])
            } else if i + 1 == n_pts {
                sub3(pts[n_pts - 1], pts[n_pts - 2])
            } else {
                sub3(pts[i + 1], pts[i - 1])
            };
            tangents.push(norm3(d));
        }

        let seed = if tangents[0][1].abs() < 0.85 {
            [0.0, 1.0, 0.0]
        } else {
            [1.0, 0.0, 0.0]
        };
        let mut u_cur = norm3(sub3(seed, mul3(tangents[0], dot3(seed, tangents[0]))));
        let mut v_cur = norm3(cross3(tangents[0], u_cur));

        let mut rings: Vec<Vec<[f32; 3]>> = Vec::with_capacity(n_pts);
        for i in 0..n_pts {
            if i > 0 {
                let t = tangents[i];
                u_cur = norm3(sub3(u_cur, mul3(t, dot3(u_cur, t))));
                v_cur = norm3(cross3(t, u_cur));
            }
            let r = radii[i];
            let mut ring = Vec::with_capacity(segs);
            for k in 0..segs {
                let a = (k as f32 / segs as f32) * 2.0 * PI;
                let off = add3(mul3(u_cur, a.cos() * r), mul3(v_cur, a.sin() * r));
                ring.push(add3(pts[i], off));
            }
            rings.push(ring);
        }

        for i in 0..(n_pts - 1) {
            let seg_vec = sub3(pts[i + 1], pts[i]);
            let seg_len = dot3(seg_vec, seg_vec).sqrt().max(1e-5);
            let seg_dir = mul3(seg_vec, 1.0 / seg_len);
            let slope = (radii[i] - radii[i + 1]) / seg_len;
            for k in 0..segs {
                let k2 = (k + 1) % segs;
                let p00 = rings[i][k];
                let p01 = rings[i][k2];
                let p10 = rings[i + 1][k];
                let p11 = rings[i + 1][k2];
                let mid0 = mul3(add3(p00, p01), 0.5);
                let mid1 = mul3(add3(p10, p11), 0.5);
                let radial = norm3(sub3(mul3(add3(mid0, mid1), 0.5), mul3(add3(pts[i], pts[i + 1]), 0.5)));
                let out_n = norm3(add3(radial, mul3(seg_dir, slope)));
                self.push_poly_oriented(cam, &[p00, p10, p11, p01], out_n, mat);
            }
        }
    }

    fn push_spark(&mut self, cam: &Camera3D, c_w: [f32; 3], radius_m: f32, fill: Color32) {
        if let Some((pc, zc, s)) = cam.project(c_w) {
            self.items.push(DrawItem3D {
                depth: zc,
                prim: Prim3D::Circle {
                    c: pc,
                    r: (radius_m * s).clamp(2.0, 26.0),
                    fill,
                },
            });
        }
    }

    fn render(&mut self, p: &egui::Painter) {
        self.items
            .sort_by(|a, b| b.depth.partial_cmp(&a.depth).unwrap_or(std::cmp::Ordering::Equal));
        for item in &self.items {
            match &item.prim {
                Prim3D::Poly { pts, fill } => {
                    p.add(egui::Shape::convex_polygon(pts.clone(), *fill, Stroke::NONE));
                }
                Prim3D::Line { a, b, stroke } => {
                    p.line_segment([*a, *b], *stroke);
                }
                Prim3D::Circle { c, r, fill } => {
                    p.circle_filled(*c, *r, *fill);
                }
            }
        }
    }
}

struct HitTargets3D {
    preheat_pts: Vec<Pos2>,
    n2_pts: Vec<Pos2>,
    rail_pts: Vec<Pos2>,
    starter_pos: Pos2,
    front_pulley_pos: Pos2,
    trumpet_pts: Vec<Pos2>,
}

impl HitTargets3D {
    fn hit_test(&self, pos: Pos2, cam_zoom: f32) -> EnginePart {
        let z = cam_zoom.clamp(0.65, 2.0);
        if (pos - self.starter_pos).length() < 36.0 * z {
            return EnginePart::CrankHubStarter;
        }
        if (pos - self.front_pulley_pos).length() < 38.0 * z {
            return EnginePart::FlywheelHandCrank;
        }
        for &p in &self.n2_pts {
            if (pos - p).length() < 26.0 * z {
                return EnginePart::PneumaticHeads;
            }
        }
        for &p in &self.rail_pts {
            if (pos - p).length() < 24.0 * z {
                return EnginePart::SparkPlugs;
            }
        }
        for &p in &self.trumpet_pts {
            if (pos - p).length() < 26.0 * z {
                return EnginePart::IntakeTrumpets;
            }
        }
        for &p in &self.preheat_pts {
            if (pos - p).length() < 30.0 * z {
                return EnginePart::CylinderBlock;
            }
        }
        EnginePart::None
    }
}

fn build_v10_scene_3d(
    cam: &Camera3D,
    scene: &mut Scene3D,
    snap: &TelemetrySnapshot,
    ctrl: &SharedControls,
    highlight: EnginePart,
) -> HitTargets3D {
    let bore = BORE_M as f32;
    let r_crank = CRANK_RADIUS_M as f32;
    let l_rod = CONROD_M as f32;
    let stroke = STROKE_M as f32;
    let half_v = (V_ANGLE_DEG as f32 * 0.5).to_radians();
    let throw_spacing = 0.112_f32;
    let z_front = -2.0 * throw_spacing - 0.055;
    let z_rear = 2.0 * throw_spacing + 0.055;
    let bay_hz = throw_spacing * 0.48;

    let tdc_wrist = r_crank + l_rod;
    let piston_h = bore * 0.28;
    let crown_offset = piston_h * 0.46;
    let head_dist = tdc_wrist + crown_offset + stroke * 0.14;
    let cyl_bot_dist = l_rod - r_crank - piston_h * 0.26;
    let mid_dist = 0.5 * (head_dist + cyl_bot_dist);
    let trumpet_len_m = (snap.trumpet_length_mm as f32) * 0.001;
    let min_temp = snap.coolant_temp_c.min(snap.oil_temp_c);

    // 0. Test-Cell Mounting Stand & Ground Cradle (hidden when mounted in the F1 car on track)
    if !ctrl.track_drag_enabled {
        let stand_mat = Material::matte(Color32::from_rgb(20, 23, 30));
        let leg_mat = Material::metal(Color32::from_rgb(38, 43, 54));
        for &sx in &[-1.0_f32, 1.0_f32] {
            scene.push_box_3d(
                cam,
                [sx * 0.155, -0.105, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                0.014,
                0.008,
                z_rear + 0.06,
                stand_mat,
            );
        }
        for &z_bar in &[z_front - 0.02, z_rear + 0.02] {
            scene.push_box_3d(
                cam,
                [0.0, -0.105, z_bar],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                0.165,
                0.008,
                0.014,
                stand_mat,
            );
            for &sx in &[-1.0_f32, 1.0_f32] {
                scene.push_box_3d(
                    cam,
                    [sx * 0.132, -0.056, z_bar],
                    norm3([1.0, 0.28 * sx, 0.0]),
                    norm3([-0.28 * sx, 1.0, 0.0]),
                    [0.0, 0.0, 1.0],
                    0.012,
                    0.048,
                    0.012,
                    leg_mat,
                );
            }
        }
    }

    // 1. Finned Dry-Sump Oil Pan, Cooling Ribs & Flared Crankcase Bedplate
    let sump_mat = Material::matte(Color32::from_rgb(26, 30, 39));
    let rib_mat = Material::metal(Color32::from_rgb(42, 48, 60));
    for bay in 0..5 {
        let zb = (bay as f32 - 2.0) * throw_spacing;
        scene.push_box_3d(
            cam,
            [0.0, -0.044, zb],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            0.132,
            0.018,
            bay_hz,
            sump_mat,
        );
        scene.push_box_3d(
            cam,
            [0.0, -0.064, zb],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            0.095,
            0.007,
            bay_hz * 0.92,
            sump_mat,
        );
    }
    for &rx in &[-0.065_f32, 0.0, 0.065_f32] {
        scene.push_box_3d(
            cam,
            [rx, -0.072, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            0.006,
            0.005,
            z_rear,
            rib_mat,
        );
    }

    // Front Timing Tower & Rear Bellhousing Bulkhead Plates
    let bulkhead_mat = Material::matte(Color32::from_rgb(34, 40, 52));
    scene.push_box_3d(
        cam,
        [0.0, 0.044, z_front],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        0.128,
        0.070,
        0.011,
        bulkhead_mat,
    );
    scene.push_box_3d(
        cam,
        [0.0, 0.048, z_rear],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        0.138,
        0.076,
        0.013,
        bulkhead_mat,
    );

    // Main Crankshaft Core Journal
    scene.push_cylinder_3d(
        cam,
        [0.0, 0.0, z_front - 0.042],
        [0.0, 0.0, z_rear + 0.042],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        0.018,
        0.018,
        12,
        Material::metal(Color32::from_rgb(108, 118, 136)),
        false,
    );

    // 2. Lower Block Thermal Pre-Heater Manifolds (Click Step 1)
    let mut block_col = if min_temp >= 60.0 {
        Color32::from_rgb(56, 136, 92)
    } else if ctrl.preheat_on() {
        Color32::from_rgb(208, 132, 46)
    } else {
        Color32::from_rgb(56, 63, 76)
    };
    if highlight == EnginePart::CylinderBlock {
        block_col = tint_mix(block_col, ACCENT_AMBER, 0.45);
    }
    let block_mat = Material::metal(block_col);
    let mut preheat_pts = Vec::new();
    for &sx in &[-1.0_f32, 1.0_f32] {
        let hx = sx * 0.146;
        let hy = 0.036;
        for bay in 0..5 {
            let zb = (bay as f32 - 2.0) * throw_spacing;
            scene.push_box_3d(
                cam,
                [hx, hy, zb],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                0.015,
                0.017,
                bay_hz,
                block_mat,
            );
            if let Some((p2, _, _)) = cam.project([hx, hy, zb]) {
                preheat_pts.push(p2);
            }
        }
    }

    // 3. Sculpted DOHC Twin-Cam Head Castings + Pneumatic Towers (Click Step 2)
    let mut pneu_col = if ctrl.n2_pressure_bar >= 100.0 {
        Color32::from_rgb(56, 112, 162)
    } else {
        Color32::from_rgb(48, 56, 70)
    };
    if highlight == EnginePart::PneumaticHeads {
        pneu_col = tint_mix(pneu_col, ACCENT_CYAN, 0.45);
    }
    let pneu_mat = Material::metal(pneu_col);
    let cam_housing_mat = Material::metal(tint_mix(pneu_col, Color32::from_rgb(28, 34, 44), 0.35));
    let mut n2_pts = Vec::new();
    for &bank_ang in &[-half_v, half_v] {
        let u_axis = [bank_ang.sin(), bank_ang.cos(), 0.0];
        let u_perp = [bank_ang.cos(), -bank_ang.sin(), 0.0];
        let u_z = [0.0, 0.0, 1.0];

        let in_sign = if bank_ang < 0.0 { 1.0 } else { -1.0 };
        let valley_wall_base = add3(mul3(u_axis, mid_dist), mul3(u_perp, in_sign * bore * 0.56));
        let outer_skirt_base = add3(mul3(u_axis, cyl_bot_dist + 0.018), mul3(u_perp, -in_sign * bore * 0.56));
        let cam_in_base = add3(mul3(u_axis, head_dist + bore * 0.38), mul3(u_perp, in_sign * bore * 0.25));
        let cam_ex_base = add3(mul3(u_axis, head_dist + bore * 0.38), mul3(u_perp, -in_sign * bore * 0.25));
        let cover_center = mul3(u_axis, head_dist + bore * 0.44);

        for bay in 0..5 {
            let zb = (bay as f32 - 2.0) * throw_spacing;
            // Inner valley crankcase web + outer tapered deck skirt
            scene.push_box_3d(
                cam,
                [valley_wall_base[0], valley_wall_base[1], zb],
                u_perp,
                u_axis,
                u_z,
                0.010,
                0.5 * (head_dist - cyl_bot_dist),
                bay_hz,
                Material::matte(Color32::from_rgb(30, 35, 44)),
            );
            scene.push_box_3d(
                cam,
                [outer_skirt_base[0], outer_skirt_base[1], zb],
                u_perp,
                u_axis,
                u_z,
                0.008,
                0.022,
                bay_hz * 0.92,
                rib_mat,
            );
            // Twin DOHC cam lobes housings (intake & exhaust camshafts)
            scene.push_box_3d(
                cam,
                [cam_in_base[0], cam_in_base[1], zb],
                u_perp,
                u_axis,
                u_z,
                bore * 0.18,
                0.018,
                bay_hz,
                cam_housing_mat,
            );
            scene.push_box_3d(
                cam,
                [cam_ex_base[0], cam_ex_base[1], zb],
                u_perp,
                u_axis,
                u_z,
                bore * 0.18,
                0.018,
                bay_hz,
                pneu_mat,
            );
            // Twin pneumatic valve-spring actuator domes per bay
            for &dz_t in &[-bore * 0.16, bore * 0.16] {
                let tw0 = add3([cam_ex_base[0], cam_ex_base[1], zb + dz_t], mul3(u_axis, 0.016));
                let tw1 = add3(tw0, mul3(u_axis, 0.013));
                scene.push_cylinder_3d(cam, tw0, tw1, u_perp, u_z, 0.011, 0.009, 8, pneu_mat, true);
            }
            if let Some((p2, _, _)) = cam.project([cover_center[0], cover_center[1], zb]) {
                n2_pts.push(p2);
            }
        }
    }

    // Carbon V-Valley Airbox Baseplate & Seals
    let carbon_mat = Material::matte(Color32::from_rgb(20, 23, 29));
    scene.push_box_3d(
        cam,
        [0.0, head_dist * 0.98, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        0.088,
        0.007,
        z_rear - 0.01,
        carbon_mat,
    );

    // 4. Longitudinal 5-into-1 Collector Manifolds & Slash-Cut Rear Tails
    let ex_col = header_glow_color(snap.egt_c);
    let ex_mat = Material::inconel(ex_col);
    let col_z_a = z_front + 0.04;
    let col_z_b = z_rear + 0.04;
    for &sx in &[-1.0_f32, 1.0_f32] {
        let col_x = sx * 0.270;
        let col_y = 0.118;
        scene.push_cylinder_3d(
            cam,
            [col_x, col_y, col_z_a],
            [col_x, col_y, col_z_b],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            0.018,
            0.027,
            12,
            ex_mat,
            true,
        );
        let tail_tip = [col_x * 0.95, col_y + 0.008, col_z_b + 0.145];
        scene.push_cylinder_3d(
            cam,
            [col_x, col_y, col_z_b],
            tail_tip,
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            0.027,
            0.031,
            12,
            ex_mat,
            false,
        );
        let inner_glow = ((snap.egt_c - 650.0) / 400.0).clamp(0.0, 1.0) as f32;
        let throat_col = Color32::from_rgb(
            (14.0 + inner_glow * 235.0) as u8,
            (16.0 + inner_glow * 96.0) as u8,
            (22.0 + inner_glow * 18.0) as u8,
        );
        scene.push_disc_3d(
            cam,
            tail_tip,
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            0.025,
            10,
            Material::glass(throat_col),
        );
        if snap.exhaust_flame > 0.04 {
            let f = snap.exhaust_flame.clamp(0.0, 1.0);
            let flame_len = 0.07 + 0.22 * f;
            let outer_tip = [tail_tip[0], tail_tip[1] + 0.004, tail_tip[2] + flame_len];
            let core_tip = [tail_tip[0], tail_tip[1] + 0.002, tail_tip[2] + flame_len * 0.56];
            let outer_alpha = (75.0 + 130.0 * f).min(210.0) as u8;
            let core_alpha = (110.0 + 125.0 * f).min(235.0) as u8;
            scene.push_cylinder_3d(
                cam,
                tail_tip,
                outer_tip,
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                0.024,
                0.004,
                10,
                Material::glass(Color32::from_rgba_unmultiplied(255, 138, 36, outer_alpha)),
                false,
            );
            scene.push_cylinder_3d(
                cam,
                tail_tip,
                core_tip,
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                0.014,
                0.002,
                8,
                Material::glass(Color32::from_rgba_unmultiplied(165, 224, 255, core_alpha)),
                false,
            );
        }
    }

    // 5. All 10 Cylinders, Pistons, Double-Cheek Crank Throws, H-Beam Conrods, Valves, Trumpets & Curved Headers
    let mut trumpet_pts = Vec::new();
    let piston_mat = Material::metal(Color32::from_rgb(176, 184, 200));
    let ring_mat = Material::matte(Color32::from_rgb(44, 48, 56));
    let conrod_mat = Material::metal(Color32::from_rgb(142, 152, 170));
    let web_mat = Material::metal(Color32::from_rgb(58, 65, 78));

    for throw_idx in 0..5 {
        let zt = (throw_idx as f32 - 2.0) * throw_spacing;
        let cyl_l_idx = throw_idx;
        let cyl_r_idx = throw_idx + 5;

        let pin_angle = (snap.cylinders[cyl_l_idx].local_angle_rad as f32) - half_v;
        let pin_dir = [pin_angle.sin(), pin_angle.cos(), 0.0];
        let pin_perp = [pin_angle.cos(), -pin_angle.sin(), 0.0];
        let pin_pos = [pin_dir[0] * r_crank, pin_dir[1] * r_crank, zt];

        // Double-Cheek Counterweight Webs + Machined Crankpin Journal
        let cw_c_base = [-pin_dir[0] * r_crank * 0.56, -pin_dir[1] * r_crank * 0.56];
        for &cz in &[zt - 0.024, zt + 0.024] {
            scene.push_box_3d(
                cam,
                [cw_c_base[0], cw_c_base[1], cz],
                pin_perp,
                pin_dir,
                [0.0, 0.0, 1.0],
                r_crank * 1.18,
                r_crank * 0.96,
                0.0055,
                web_mat,
            );
        }
        scene.push_cylinder_3d(
            cam,
            [pin_pos[0], pin_pos[1], zt - 0.022],
            [pin_pos[0], pin_pos[1], zt + 0.022],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            0.0095,
            0.0095,
            10,
            Material::metal(ACCENT_AMBER),
            true,
        );

        for &(cyl_idx, bank_ang, ex_bank_x) in &[
            (cyl_l_idx, -half_v, -0.270_f32),
            (cyl_r_idx, half_v, 0.270_f32),
        ] {
            let cyl = &snap.cylinders[cyl_idx];
            let z_cyl = zt + if bank_ang < 0.0 { -0.011 } else { 0.011 };
            let u_axis = [bank_ang.sin(), bank_ang.cos(), 0.0];
            let u_perp = [bank_ang.cos(), -bank_ang.sin(), 0.0];
            let u_z = [0.0, 0.0, 1.0];

            // Kinematic slider-crank wrist pin
            let d = [pin_pos[0], pin_pos[1], 0.0];
            let proj = dot3(d, u_axis);
            let perp = dot3(d, u_perp);
            let wrist_dist = proj + (l_rod * l_rod - perp * perp).max(0.0001).sqrt();
            let wrist_pos = add3([0.0, 0.0, z_cyl], mul3(u_axis, wrist_dist));

            // 3D H-Beam Titanium Conrod + Big-End Cap
            let pin_cyl = [pin_pos[0], pin_pos[1], z_cyl];
            let rod_vec = sub3(wrist_pos, pin_cyl);
            let rod_len = dot3(rod_vec, rod_vec).sqrt().max(1e-4);
            let rod_dir = mul3(rod_vec, 1.0 / rod_len);
            let rod_perp = norm3(cross3(rod_dir, u_z));
            let rod_mid = mul3(add3(pin_cyl, wrist_pos), 0.5);
            scene.push_box_3d(
                cam,
                rod_mid,
                rod_perp,
                rod_dir,
                u_z,
                0.0068,
                rod_len * 0.44,
                0.0046,
                conrod_mat,
            );
            scene.push_cylinder_3d(
                cam,
                sub3(pin_cyl, [0.0, 0.0, 0.006]),
                add3(pin_cyl, [0.0, 0.0, 0.006]),
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                0.0135,
                0.0135,
                10,
                conrod_mat,
                true,
            );

            // Low-Poly 14-Facet Forged Piston + Dual Compression Ring Lands
            let crown_dist = wrist_dist + crown_offset;
            let skirt_dist = wrist_dist - piston_h * 0.45;
            scene.push_cylinder_3d(
                cam,
                add3([0.0, 0.0, z_cyl], mul3(u_axis, skirt_dist)),
                add3([0.0, 0.0, z_cyl], mul3(u_axis, crown_dist - 0.0045)),
                u_perp,
                u_z,
                bore * 0.44,
                bore * 0.44,
                14,
                piston_mat,
                true,
            );
            scene.push_cylinder_3d(
                cam,
                add3([0.0, 0.0, z_cyl], mul3(u_axis, crown_dist - 0.0045)),
                add3([0.0, 0.0, z_cyl], mul3(u_axis, crown_dist - 0.0022)),
                u_perp,
                u_z,
                bore * 0.45,
                bore * 0.45,
                14,
                ring_mat,
                false,
            );
            scene.push_cylinder_3d(
                cam,
                add3([0.0, 0.0, z_cyl], mul3(u_axis, crown_dist - 0.0022)),
                add3([0.0, 0.0, z_cyl], mul3(u_axis, crown_dist)),
                u_perp,
                u_z,
                bore * 0.445,
                bore * 0.445,
                14,
                piston_mat,
                true,
            );

            // Combustion Gas Charge Cylinder
            if head_dist > crown_dist + 0.0015 {
                let g_col = gas_color(cyl);
                scene.push_cylinder_3d(
                    cam,
                    add3([0.0, 0.0, z_cyl], mul3(u_axis, crown_dist)),
                    add3([0.0, 0.0, z_cyl], mul3(u_axis, head_dist)),
                    u_perp,
                    u_z,
                    bore * 0.43,
                    bore * 0.43,
                    12,
                    Material::glass(g_col),
                    false,
                );
            }

            // Cutaway Translucent Cylinder Sleeve (2 axial bands for clean depth sorting)
            let sleeve_col = if highlight == EnginePart::CylinderBlock {
                Color32::from_rgba_unmultiplied(210, 148, 68, 52)
            } else {
                Color32::from_rgba_unmultiplied(68, 82, 104, 34)
            };
            let sleeve_mat = Material::glass(sleeve_col);
            let sleeve_c0 = add3([0.0, 0.0, z_cyl], mul3(u_axis, cyl_bot_dist));
            let sleeve_mid = add3([0.0, 0.0, z_cyl], mul3(u_axis, mid_dist));
            let sleeve_c1 = add3([0.0, 0.0, z_cyl], mul3(u_axis, head_dist));
            scene.push_cylinder_3d(cam, sleeve_c0, sleeve_mid, u_perp, u_z, bore * 0.49, bore * 0.49, 12, sleeve_mat, false);
            scene.push_cylinder_3d(cam, sleeve_mid, sleeve_c1, u_perp, u_z, bore * 0.49, bore * 0.49, 12, sleeve_mat, false);

            let head_c = add3([0.0, 0.0, z_cyl], mul3(u_axis, head_dist));
            let block_mid = add3([0.0, 0.0, z_cyl], mul3(u_axis, mid_dist));
            if let Some((p2, _, _)) = cam.project(block_mid) {
                preheat_pts.push(p2);
            }

            // Valves (2 intake + 2 exhaust stems AND 3D circular valve heads)
            let in_sign = if bank_ang < 0.0 { 1.0 } else { -1.0 };
            let ex_sign = -in_sign;
            let in_port = add3(head_c, mul3(u_perp, in_sign * bore * 0.22));
            let ex_port = add3(head_c, mul3(u_perp, ex_sign * bore * 0.22));

            let in_travel = (cyl.intake_lift_norm as f32) * (bore * 0.14);
            let ex_travel = (cyl.exhaust_lift_norm as f32) * (bore * 0.14);
            let valve_in_mat = Material::metal(Color32::from_rgb(130, 200, 245));
            let valve_ex_mat = Material::metal(Color32::from_rgb(240, 140, 95));
            for &vz in &[-bore * 0.16, bore * 0.16] {
                let seat_in = add3(add3(in_port, [0.0, 0.0, vz]), mul3(u_axis, -in_travel));
                let stem_in = add3(seat_in, mul3(u_axis, bore * 0.32));
                scene.push_rod(cam, seat_in, stem_in, 0.0022, Color32::from_rgb(130, 200, 245));
                scene.push_disc_3d(cam, seat_in, u_perp, u_z, mul3(u_axis, -1.0), bore * 0.11, 8, valve_in_mat);

                let seat_ex = add3(add3(ex_port, [0.0, 0.0, vz]), mul3(u_axis, -ex_travel));
                let stem_ex = add3(seat_ex, mul3(u_axis, bore * 0.32));
                scene.push_rod(cam, seat_ex, stem_ex, 0.0022, Color32::from_rgb(240, 140, 95));
                scene.push_disc_3d(cam, seat_ex, u_perp, u_z, mul3(u_axis, -1.0), bore * 0.095, 8, valve_ex_mat);
            }

            if cyl.spark_firing {
                scene.push_spark(cam, head_c, 0.015, Color32::from_rgb(130, 232, 255));
                scene.push_spark(cam, head_c, 0.007, Color32::WHITE);
            }

            // 2-Stage Flared Velocity Stack (Throttle Housing + Telescopic Flared Bellmouth)
            let stack_col = if highlight == EnginePart::IntakeTrumpets {
                Color32::from_rgb(98, 118, 148)
            } else {
                Color32::from_rgb(72, 82, 98)
            };
            let stack_mat = Material::metal(stack_col);
            let tb_mat = Material::matte(Color32::from_rgb(38, 43, 52));
            let runner_base = add3(in_port, mul3(u_axis, 0.016));
            let stack_dir = norm3(add3(mul3(u_axis, 0.92), mul3(u_perp, in_sign * 0.26)));
            let stack_u = norm3(cross3(stack_dir, u_z));
            let tb_top = add3(runner_base, mul3(stack_dir, 0.032));
            let bell_neck = add3(runner_base, mul3(stack_dir, 0.026 + trumpet_len_m * 0.72));
            let trumpet_top = add3(runner_base, mul3(stack_dir, 0.034 + trumpet_len_m));

            scene.push_cylinder_3d(cam, runner_base, tb_top, stack_u, u_z, bore * 0.21, bore * 0.20, 12, tb_mat, false);
            scene.push_cylinder_3d(cam, tb_top, bell_neck, stack_u, u_z, bore * 0.195, bore * 0.215, 12, stack_mat, false);
            scene.push_cylinder_3d(cam, bell_neck, trumpet_top, stack_u, u_z, bore * 0.215, bore * 0.295, 14, stack_mat, false);
            scene.push_disc_3d(cam, trumpet_top, stack_u, u_z, stack_dir, bore * 0.245, 12, Material::matte(Color32::from_rgb(10, 12, 16)));

            // Billet Fuel Injector Nozzle Pod
            let inj_p = add3(tb_top, mul3(u_perp, in_sign * 0.014));
            scene.push_box_3d(cam, inj_p, stack_u, stack_dir, u_z, 0.006, 0.008, 0.006, Material::metal(ACCENT_CYAN));

            let tps_ang = (snap.effective_throttle as f32) * 1.48;
            let butterfly_c = add3(runner_base, mul3(stack_dir, 0.025));
            let plate_dir = add3(mul3(stack_u, tps_ang.cos()), mul3(stack_dir, tps_ang.sin()));
            scene.push_line_3d(
                cam,
                sub3(butterfly_c, mul3(plate_dir, bore * 0.16)),
                add3(butterfly_c, mul3(plate_dir, bore * 0.16)),
                Stroke::new(2.4_f32, ACCENT_AMBER),
            );
            if cyl.fuel_injecting {
                scene.push_line_3d(
                    cam,
                    add3(runner_base, mul3(stack_dir, 0.018)),
                    add3(in_port, mul3(u_axis, -0.010)),
                    Stroke::new(2.2_f32, Color32::from_rgba_unmultiplied(92, 180, 230, 175)),
                );
            }
            if let Some((p2, _, _)) = cam.project(trumpet_top) {
                trumpet_pts.push(p2);
            }

            // Curved Tubular Inconel Exhaust Primary + Head Flange Collar
            let p_port_exit = add3(ex_port, mul3(u_perp, ex_sign * 0.016));
            let p_bend1 = add3(add3(p_port_exit, mul3(u_axis, 0.012)), mul3(u_perp, ex_sign * 0.042));
            let p_bend2 = [ex_bank_x * 0.90, 0.155, (z_cyl + 0.016).clamp(col_z_a, col_z_b)];
            let p_col = [ex_bank_x, 0.118, (z_cyl + 0.042).clamp(col_z_a, col_z_b)];
            scene.push_box_3d(cam, p_port_exit, u_perp, u_axis, u_z, 0.006, 0.016, 0.018, rib_mat);
            scene.push_tube_chain_3d(
                cam,
                &[p_port_exit, p_bend1, p_bend2, p_col],
                &[0.013, 0.014, 0.014, 0.015],
                8,
                ex_mat,
            );
        }
    }

    // 6. Central V-Valley High-Pressure Fuel Rail & Ignition Coil Pack (Click Step 3)
    let mut rail_col = if ctrl.armed() {
        ACCENT_GREEN
    } else {
        Color32::from_rgb(76, 84, 98)
    };
    if highlight == EnginePart::SparkPlugs {
        rail_col = tint_mix(rail_col, ACCENT_GREEN, 0.50);
    }
    let rail_mat = Material::metal(rail_col);
    let coil_mat = Material::matte(tint_mix(rail_col, Color32::from_rgb(32, 38, 48), 0.35));
    let rail_y = head_dist * 0.94 + 0.046;
    let mut rail_pts = Vec::new();
    for t in 0..5 {
        let zt = (t as f32 - 2.0) * throw_spacing;
        scene.push_cylinder_3d(
            cam,
            [0.0, rail_y, zt - bay_hz],
            [0.0, rail_y, zt + bay_hz],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            0.011,
            0.011,
            8,
            rail_mat,
            true,
        );
        let cp = [0.0, rail_y + 0.011, zt];
        scene.push_box_3d(
            cam,
            cp,
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            0.017,
            0.009,
            0.016,
            coil_mat,
        );
        if let Some((p2, _, _)) = cam.project(cp) {
            rail_pts.push(p2);
        }
    }

    // 7. Side High-Pressure N2 Pneumatic Accumulator Bottle & Braided Mounts (Click Step 2)
    let bot_a = [0.236_f32, 0.022_f32, -0.095_f32];
    let bot_b = [0.236_f32, 0.022_f32, 0.175_f32];
    let mut bottle_col = if ctrl.n2_pressure_bar >= 100.0 {
        ACCENT_CYAN
    } else {
        Color32::from_rgb(58, 70, 88)
    };
    if highlight == EnginePart::PneumaticHeads {
        bottle_col = tint_mix(bottle_col, ACCENT_CYAN, 0.50);
    }
    let bottle_mat = Material::metal(bottle_col);
    scene.push_cylinder_3d(cam, bot_a, bot_b, [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 0.032, 0.032, 14, bottle_mat, true);
    scene.push_cylinder_3d(
        cam,
        bot_b,
        [bot_b[0], bot_b[1], bot_b[2] + 0.018],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        0.026,
        0.014,
        12,
        rib_mat,
        true,
    );
    for &bp in &[bot_a, [0.236, 0.022, 0.04], bot_b] {
        if let Some((p2, _, _)) = cam.project(bp) {
            n2_pts.push(p2);
        }
    }

    // 8. Front Spoked Harmonic Damper Pulley (Drag when stopped to hand-crank)
    let front_c0 = [0.0, 0.0, z_front - 0.028];
    let front_c1 = [0.0, 0.0, z_front - 0.048];
    let pulley_r = r_crank * 2.65;
    let pulley_col = if highlight == EnginePart::FlywheelHandCrank {
        Color32::from_rgb(76, 88, 108)
    } else {
        Color32::from_rgb(48, 55, 68)
    };
    scene.push_cylinder_3d(
        cam,
        front_c0,
        front_c1,
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        pulley_r,
        pulley_r * 0.94,
        16,
        Material::metal(pulley_col),
        true,
    );
    let ca = snap.crank_angle_rad as f32;
    for s in 0..3 {
        let ang = ca + (s as f32) * (2.0 * PI / 3.0);
        let col = if s == 0 { ACCENT_AMBER } else { Color32::from_rgb(96, 106, 124) };
        scene.push_line_3d(
            cam,
            [0.0, 0.0, front_c1[2] - 0.002],
            [ang.sin() * pulley_r * 0.85, ang.cos() * pulley_r * 0.85, front_c1[2] - 0.002],
            Stroke::new(2.8_f32, col),
        );
    }
    let front_pulley_pos = cam.project(front_c1).map(|(p, _, _)| p).unwrap_or(Pos2::ZERO);

    // 9. Rear Stepped Multi-Plate Carbon Clutch Pack + Pneumatic Starter Gun (Click & Hold Step 4)
    let fw_c0 = [0.0, 0.0, z_rear + 0.026];
    let fw_c1 = [0.0, 0.0, z_rear + 0.046];
    let cl_c2 = [0.0, 0.0, z_rear + 0.068];
    let fw_r = r_crank * 3.95;
    scene.push_cylinder_3d(
        cam,
        fw_c0,
        fw_c1,
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        fw_r,
        fw_r,
        18,
        Material::metal(Color32::from_rgb(36, 42, 52)),
        true,
    );
    scene.push_cylinder_3d(
        cam,
        fw_c1,
        cl_c2,
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        fw_r * 0.68,
        fw_r * 0.62,
        16,
        carbon_mat,
        true,
    );
    scene.push_line_3d(
        cam,
        [ca.sin() * (-fw_r * 0.60), ca.cos() * (-fw_r * 0.60), cl_c2[2] + 0.002],
        [ca.sin() * (fw_r * 0.60), ca.cos() * (fw_r * 0.60), cl_c2[2] + 0.002],
        Stroke::new(2.4_f32, Color32::from_rgb(122, 132, 150)),
    );

    let starter_pos = if ctrl.track_drag_enabled && snap.is_running {
        Pos2::new(-9999.0, -9999.0)
    } else {
        let ready_to_crank = min_temp >= 60.0 && ctrl.n2_pressure_bar >= 100.0 && ctrl.armed() && !snap.is_running;
        let mut starter_col = if ctrl.starter_active {
            ACCENT_AMBER
        } else if ready_to_crank {
            ACCENT_GREEN
        } else {
            Color32::from_rgb(88, 96, 112)
        };
        if highlight == EnginePart::CrankHubStarter {
            starter_col = tint_mix(starter_col, ACCENT_AMBER, 0.45);
        }
        let starter_mat = Material::metal(starter_col);
        let starter_a = [0.0, 0.0, z_rear + 0.070];
        let starter_mid = [0.0, 0.0, z_rear + 0.135];
        let starter_b = [0.0, 0.0, z_rear + 0.185];
        scene.push_cylinder_3d(cam, starter_a, starter_mid, [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 0.024, 0.032, 12, starter_mat, true);
        scene.push_cylinder_3d(cam, starter_mid, starter_b, [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 0.034, 0.036, 12, starter_mat, true);
        cam.project(starter_b).map(|(p, _, _)| p).unwrap_or(Pos2::ZERO)
    };

    HitTargets3D {
        preheat_pts,
        n2_pts,
        rail_pts,
        starter_pos,
        front_pulley_pos,
        trumpet_pts,
    }
}

fn push_loft_wireframe(
    scene: &mut Scene3D,
    cam: &Camera3D,
    sections: &[Vec<[f32; 3]>],
    closed: bool,
    ring_stroke: Stroke,
    long_stroke: Stroke,
) {
    for ring in sections {
        let n = ring.len();
        if n < 2 {
            continue;
        }
        let segs = if closed { n } else { n - 1 };
        for i in 0..segs {
            scene.push_line_3d(cam, ring[i], ring[(i + 1) % n], ring_stroke);
        }
    }
    for w in sections.windows(2) {
        let a = &w[0];
        let b = &w[1];
        let n = a.len().min(b.len());
        for i in 0..n {
            scene.push_line_3d(cam, a[i], b[i], long_stroke);
        }
    }
}

fn push_wireframe_f1_car(
    cam: &Camera3D,
    scene: &mut Scene3D,
    alpha: f32,
    wheel_angle: f32,
    track_scroll_m: f32,
    speed_ms: f32,
) {
    let a = alpha.clamp(0.0, 1.0);
    let s_halo = Stroke::new(
        3.0_f32,
        Color32::from_rgba_unmultiplied(40, 195, 255, (42.0 * a) as u8),
    );
    let s_bright = Stroke::new(
        1.35_f32,
        Color32::from_rgba_unmultiplied(64, 224, 255, (205.0 * a) as u8),
    );
    let s_mid = Stroke::new(
        1.0_f32,
        Color32::from_rgba_unmultiplied(36, 172, 240, (125.0 * a) as u8),
    );
    let s_mesh = Stroke::new(
        0.8_f32,
        Color32::from_rgba_unmultiplied(24, 128, 215, (68.0 * a) as u8),
    );
    let s_grid = Stroke::new(
        0.8_f32,
        Color32::from_rgba_unmultiplied(24, 118, 195, (42.0 * a) as u8),
    );
    let push_glow = |scene: &mut Scene3D, p0: [f32; 3], p1: [f32; 3]| {
        scene.push_line_3d(cam, p0, p1, s_halo);
        scene.push_line_3d(cam, p0, p1, s_bright);
    };

    let y_ground = -0.115_f32;
    let y_floor = -0.085_f32;

    // Helper for 8-point rounded fuselage cross-section (CW from bottom center)
    let make_body_ring = |z: f32, y_bot: f32, y_top: f32, hw_bot: f32, hw_mid: f32, hw_top: f32| -> Vec<[f32; 3]> {
        let y_lo = y_bot + (y_top - y_bot) * 0.24;
        let y_mid = y_bot + (y_top - y_bot) * 0.62;
        vec![
            [0.0, y_bot, z],
            [hw_bot, y_lo, z],
            [hw_mid, y_mid, z],
            [hw_top, y_top, z],
            [0.0, y_top + 0.015, z],
            [-hw_top, y_top, z],
            [-hw_mid, y_mid, z],
            [-hw_bot, y_lo, z],
        ]
    };

    // 1. Nosecone & Forward Monocoque Tub (z = -2.84 .. -1.24)
    let nose_sections = vec![
        make_body_ring(-2.84, 0.01, 0.06, 0.025, 0.032, 0.020),
        make_body_ring(-2.55, 0.03, 0.14, 0.055, 0.068, 0.048),
        make_body_ring(-2.18, 0.04, 0.24, 0.092, 0.112, 0.084),
        make_body_ring(-1.82, 0.01, 0.34, 0.135, 0.162, 0.128),
        make_body_ring(-1.50, -0.04, 0.42, 0.185, 0.220, 0.175),
        make_body_ring(-1.24, -0.07, 0.46, 0.215, 0.255, 0.215),
    ];
    push_loft_wireframe(scene, cam, &nose_sections, true, s_mid, s_mid);
    // Dorsal nose ridge + keel + CAD diagonal bracing
    for (idx, w) in nose_sections.windows(2).enumerate() {
        push_glow(scene, w[0][4], w[1][4]);
        scene.push_line_3d(cam, w[0][0], w[1][0], s_mesh);
        if idx % 2 == 0 {
            scene.push_line_3d(cam, w[0][1], w[1][2], s_grid);
            scene.push_line_3d(cam, w[0][7], w[1][6], s_grid);
        } else {
            scene.push_line_3d(cam, w[0][2], w[1][3], s_grid);
            scene.push_line_3d(cam, w[0][6], w[1][5], s_grid);
        }
    }

    // 2. Open Cockpit Tub Sides + Coaming + Firewall (z = -1.24 .. -0.34)
    let make_cockpit_u = |z: f32, hw_outer: f32, hw_inner: f32, y_rail: f32| -> Vec<[f32; 3]> {
        vec![
            [-hw_inner, y_rail, z],
            [-hw_outer, y_rail - 0.02, z],
            [-hw_outer * 0.92, -0.06, z],
            [0.0, -0.075, z],
            [hw_outer * 0.92, -0.06, z],
            [hw_outer, y_rail - 0.02, z],
            [hw_inner, y_rail, z],
        ]
    };
    let cockpit_sections = vec![
        make_cockpit_u(-1.24, 0.255, 0.145, 0.46),
        make_cockpit_u(-0.98, 0.268, 0.178, 0.465),
        make_cockpit_u(-0.72, 0.268, 0.180, 0.475),
        make_cockpit_u(-0.48, 0.255, 0.160, 0.505),
        make_cockpit_u(-0.34, 0.238, 0.130, 0.525),
    ];
    push_loft_wireframe(scene, cam, &cockpit_sections, false, s_mid, s_mid);
    for ring in &cockpit_sections {
        push_glow(scene, ring[0], ring[1]);
        push_glow(scene, ring[5], ring[6]);
    }
    // Cockpit rim coaming, steering wheel ring, driver helmet & cockpit wing mirrors
    push_glow(scene, [-0.145, 0.46, -1.24], [0.145, 0.46, -1.24]);
    let wheel_c = [0.0_f32, 0.34, -1.04];
    scene.push_line_3d(cam, [0.0, 0.26, -1.24], wheel_c, s_mid);
    for k in 0..10 {
        let a0 = (k as f32 / 10.0) * 2.0 * PI;
        let a1 = ((k + 1) as f32 / 10.0) * 2.0 * PI;
        let p0 = [wheel_c[0] + a0.cos() * 0.105, wheel_c[1] + a0.sin() * 0.075, wheel_c[2]];
        let p1 = [wheel_c[0] + a1.cos() * 0.105, wheel_c[1] + a1.sin() * 0.075, wheel_c[2]];
        scene.push_line_3d(cam, p0, p1, s_bright);
    }
    let helm_c = [0.0_f32, 0.56, -0.66];
    let helm_r = 0.125_f32;
    for k in 0..12 {
        let a0 = (k as f32 / 12.0) * 2.0 * PI;
        let a1 = ((k + 1) as f32 / 12.0) * 2.0 * PI;
        // Horizontal & sagittal helmet meridian rings
        scene.push_line_3d(
            cam,
            [helm_c[0] + a0.cos() * helm_r * 0.88, helm_c[1], helm_c[2] + a0.sin() * helm_r],
            [helm_c[0] + a1.cos() * helm_r * 0.88, helm_c[1], helm_c[2] + a1.sin() * helm_r],
            s_mid,
        );
        scene.push_line_3d(
            cam,
            [helm_c[0], helm_c[1] + a0.sin() * helm_r, helm_c[2] + a0.cos() * helm_r],
            [helm_c[0], helm_c[1] + a1.sin() * helm_r, helm_c[2] + a1.cos() * helm_r],
            s_bright,
        );
    }
    for &sx in &[-1.0_f32, 1.0_f32] {
        // Wing mirrors on cockpit flanks (z = -0.96, x = ±0.34, y = 0.49)
        scene.push_line_3d(cam, [sx * 0.255, 0.465, -0.98], [sx * 0.34, 0.49, -0.96], s_mid);
        let mir = [
            [sx * 0.305, 0.474, -0.96],
            [sx * 0.375, 0.474, -0.96],
            [sx * 0.375, 0.510, -0.95],
            [sx * 0.305, 0.510, -0.95],
        ];
        for i in 0..4 {
            scene.push_line_3d(cam, mir[i], mir[(i + 1) % 4], s_bright);
        }
    }

    // 3. Overhead Airbox / Roll Hoop, T-Cam Pod & Sweeping Engine Cover (z = -0.46 .. +1.00)
    // Open inverted-U cowl ribs so the V10 trumpets inside remain clearly visible
    let make_cowl_arch = |z: f32, hw_base: f32, hw_mid: f32, y_base: f32, y_peak: f32| -> Vec<[f32; 3]> {
        let ym = y_base + (y_peak - y_base) * 0.56;
        vec![
            [-hw_base, y_base, z],
            [-hw_mid, ym, z],
            [-hw_mid * 0.42, y_peak - 0.04, z],
            [0.0, y_peak, z],
            [hw_mid * 0.42, y_peak - 0.04, z],
            [hw_mid, ym, z],
            [hw_base, y_base, z],
        ]
    };
    let cover_sections = vec![
        make_cowl_arch(-0.46, 0.22, 0.16, 0.52, 0.82),
        make_cowl_arch(-0.22, 0.24, 0.165, 0.36, 0.78),
        make_cowl_arch(0.06, 0.25, 0.155, 0.22, 0.68),
        make_cowl_arch(0.36, 0.22, 0.120, 0.14, 0.52),
        make_cowl_arch(0.68, 0.16, 0.082, 0.09, 0.34),
        make_cowl_arch(1.00, 0.09, 0.045, 0.06, 0.18),
    ];
    push_loft_wireframe(scene, cam, &cover_sections, false, s_mesh, s_mid);
    for w in cover_sections.windows(2) {
        push_glow(scene, w[0][3], w[1][3]);
        scene.push_line_3d(cam, w[0][1], w[1][2], s_grid);
        scene.push_line_3d(cam, w[0][5], w[1][4], s_grid);
    }
    // Inner Airbox Intake Oval Mouth + Roll-Hoop T-Cam Pod at z = -0.46..-0.44
    let intake_c = [0.0_f32, 0.69, -0.46];
    for k in 0..12 {
        let a0 = (k as f32 / 12.0) * 2.0 * PI;
        let a1 = ((k + 1) as f32 / 12.0) * 2.0 * PI;
        let p0 = [intake_c[0] + a0.cos() * 0.095, intake_c[1] + a0.sin() * 0.085, intake_c[2]];
        let p1 = [intake_c[0] + a1.cos() * 0.095, intake_c[1] + a1.sin() * 0.085, intake_c[2]];
        push_glow(scene, p0, p1);
    }
    scene.push_line_3d(cam, [0.0, 0.82, -0.44], [0.0, 0.89, -0.44], s_bright);
    push_glow(scene, [-0.13, 0.89, -0.44], [0.13, 0.89, -0.44]);
    for &sx in &[-1.0_f32, 1.0_f32] {
        scene.push_line_3d(cam, [sx * 0.13, 0.875, -0.47], [sx * 0.13, 0.905, -0.47], s_bright);
        scene.push_line_3d(cam, [sx * 0.13, 0.875, -0.41], [sx * 0.13, 0.905, -0.41], s_bright);
        scene.push_line_3d(cam, [sx * 0.13, 0.89, -0.47], [sx * 0.13, 0.89, -0.41], s_bright);
    }

    // 4. Sculpted Sidepods (Left & Right, Coke-bottle taper around V10) + Bargeboards
    for &sx in &[-1.0_f32, 1.0_f32] {
        let pod_ring = |z: f32, x_in: f32, x_out: f32, y_lo: f32, y_hi: f32| -> Vec<[f32; 3]> {
            vec![
                [sx * x_in, y_lo, z],
                [sx * (x_out * 0.88), y_lo + 0.02, z],
                [sx * x_out, y_lo + (y_hi - y_lo) * 0.55, z],
                [sx * (x_out * 0.86), y_hi, z],
                [sx * x_in, y_hi + 0.03, z],
            ]
        };
        let pod_sections = vec![
            pod_ring(-0.82, 0.25, 0.56, -0.02, 0.36),
            pod_ring(-0.55, 0.25, 0.66, -0.05, 0.38),
            pod_ring(-0.20, 0.24, 0.64, -0.06, 0.35),
            pod_ring(0.15, 0.22, 0.54, -0.06, 0.29),
            pod_ring(0.45, 0.16, 0.36, -0.05, 0.22),
            pod_ring(0.68, 0.11, 0.20, -0.03, 0.15),
        ];
        push_loft_wireframe(scene, cam, &pod_sections, false, s_mesh, s_mid);
        // Radiator intake mouth lip
        for i in 0..4 {
            scene.push_line_3d(cam, pod_sections[0][i], pod_sections[0][i + 1], s_bright);
        }
        scene.push_line_3d(cam, pod_sections[0][0], pod_sections[0][4], s_bright);
        // Inner radiator core diag + outer shoulder highlight
        scene.push_line_3d(cam, [sx * 0.28, 0.02, -0.76], [sx * 0.56, 0.33, -0.76], s_grid);
        scene.push_line_3d(cam, [sx * 0.28, 0.33, -0.76], [sx * 0.56, 0.02, -0.76], s_grid);
        for w in pod_sections.windows(2) {
            scene.push_line_3d(cam, w[0][2], w[1][2], s_bright);
        }

        // Bargeboard vane ahead of sidepod (z = -1.14 .. -0.86)
        let bb = [
            [sx * 0.30, y_floor + 0.01, -1.14],
            [sx * 0.44, y_floor + 0.01, -0.86],
            [sx * 0.42, 0.22, -0.88],
            [sx * 0.28, 0.16, -1.12],
        ];
        for i in 0..4 {
            scene.push_line_3d(cam, bb[i], bb[(i + 1) % 4], s_mid);
        }
    }

    // 5. Flat Floor, Reference Plank & 3-Channel Rear Diffuser (y = -0.085)
    let floor_pts = [
        [-0.64, y_floor, -0.95],
        [0.64, y_floor, -0.95],
        [0.66, y_floor, 0.28],
        [0.48, y_floor, 0.72],
        [0.48, y_floor, 1.16],
        [-0.48, y_floor, 1.16],
        [-0.48, y_floor, 0.72],
        [-0.66, y_floor, 0.28],
    ];
    for i in 0..floor_pts.len() {
        scene.push_line_3d(cam, floor_pts[i], floor_pts[(i + 1) % floor_pts.len()], s_mid);
    }
    // Subtle floor cross/longitudinal mesh
    for &x_str in &[-0.40_f32, -0.20, 0.0, 0.20, 0.40] {
        scene.push_line_3d(cam, [x_str, y_floor, -0.95], [x_str, y_floor, 1.16], s_grid);
    }
    for &z_str in &[-0.55_f32, -0.15, 0.25, 0.65] {
        scene.push_line_3d(cam, [-0.58, y_floor, z_str], [0.58, y_floor, z_str], s_grid);
    }
    // Upturned rear diffuser strakes (z = +0.86 .. +1.18)
    for &x_diff in &[-0.42_f32, -0.18, 0.18, 0.42] {
        scene.push_line_3d(cam, [x_diff, y_floor, 0.86], [x_diff, 0.055, 1.18], s_bright);
    }
    scene.push_line_3d(cam, [-0.42, 0.055, 1.18], [0.42, 0.055, 1.18], s_bright);

    // 6. Gearbox Casing & Rear Crash Structure (z = +0.35 .. +1.28 behind V10 clutch)
    let gbx_sections = vec![
        vec![
            [-0.14, -0.05, 0.35],
            [0.14, -0.05, 0.35],
            [0.11, 0.13, 0.35],
            [-0.11, 0.13, 0.35],
        ],
        vec![
            [-0.11, -0.03, 0.88],
            [0.11, -0.03, 0.88],
            [0.08, 0.12, 0.88],
            [-0.08, 0.12, 0.88],
        ],
        vec![
            [-0.05, 0.00, 1.28],
            [0.05, 0.00, 1.28],
            [0.04, 0.08, 1.28],
            [-0.04, 0.08, 1.28],
        ],
    ];
    push_loft_wireframe(scene, cam, &gbx_sections, true, s_mid, s_mid);

    // 7. Multi-Element Front Wing & Endplates (z = -2.76 .. -2.36, x = ±0.74)
    let fw_x = 0.74_f32;
    let draw_wing_span = |scene: &mut Scene3D, z0: f32, z1: f32, y0: f32, y1: f32, hw: f32, st: Stroke| {
        scene.push_line_3d(cam, [-hw, y0, z0], [hw, y0, z0], st);
        scene.push_line_3d(cam, [-hw, y1, z1], [hw, y1, z1], st);
        for &xr in &[-hw, -hw * 0.5, 0.0, hw * 0.5, hw] {
            scene.push_line_3d(cam, [xr, y0, z0], [xr, y1, z1], s_mesh);
        }
    };
    draw_wing_span(scene, -2.76, -2.56, -0.045, -0.015, fw_x, s_bright);
    draw_wing_span(scene, -2.54, -2.36, 0.005, 0.085, fw_x, s_mid);
    for &sx in &[-1.0_f32, 1.0_f32] {
        // Nose pillars
        scene.push_line_3d(cam, [sx * 0.06, 0.03, -2.58], [sx * 0.08, -0.02, -2.58], s_bright);
        scene.push_line_3d(cam, [sx * 0.08, 0.07, -2.44], [sx * 0.08, 0.00, -2.44], s_mid);
        // Sculpted front wing endplates
        let ep = [
            [sx * fw_x, -0.05, -2.78],
            [sx * fw_x, -0.05, -2.32],
            [sx * fw_x, 0.16, -2.34],
            [sx * fw_x, 0.04, -2.76],
        ];
        for i in 0..4 {
            push_glow(scene, ep[i], ep[(i + 1) % 4]);
        }
        scene.push_line_3d(cam, ep[0], ep[2], s_mesh);
    }

    // 8. Tall Dual-Plane Rear Wing, Beam Wing & Endplates (z = +1.08 .. +1.48)
    let rw_x = 0.50_f32;
    draw_wing_span(scene, 1.08, 1.24, 0.22, 0.26, rw_x * 0.88, s_mid);
    draw_wing_span(scene, 1.12, 1.34, 0.62, 0.68, rw_x, s_bright);
    draw_wing_span(scene, 1.32, 1.48, 0.70, 0.79, rw_x, s_bright);
    // Central support swan-neck/pillar
    scene.push_line_3d(cam, [0.0, 0.08, 1.22], [0.0, 0.64, 1.22], s_mid);
    for &sx in &[-1.0_f32, 1.0_f32] {
        let rep = [
            [sx * rw_x, 0.18, 1.04],
            [sx * rw_x, 0.18, 1.49],
            [sx * rw_x, 0.79, 1.49],
            [sx * rw_x, 0.79, 1.12],
        ];
        for i in 0..4 {
            push_glow(scene, rep[i], rep[(i + 1) % 4]);
        }
        scene.push_line_3d(cam, [sx * rw_x, 0.48, 1.08], [sx * rw_x, 0.48, 1.49], s_mesh);
    }

    // 9. 4 Rotating F1 Slick Wheels + Brakes + Double-Wishbone Suspension
    let z_front_axle = -2.18_f32;
    let z_rear_axle = 0.92_f32;
    let y_axle = y_ground + 0.33; // matches WHEEL_RADIUS_M = 0.33
    let track_x = 0.74_f32;
    let rim_blur_stroke = Stroke::new(
        2.2_f32,
        Color32::from_rgba_unmultiplied(64, 224, 255, (55.0 * a) as u8),
    );

    let draw_wheel = |scene: &mut Scene3D, cx: f32, cy: f32, cz: f32, width: f32, is_right: bool| {
        let r_outer = 0.33_f32;
        let r_sh = 0.305_f32;
        let r_rim = 0.175_f32;
        let r_brake = 0.132_f32;
        let hw = width * 0.5;
        let hw_sh = width * 0.42;
        let segs = 18usize;
        let x_rings = [cx - hw, cx - hw_sh, cx + hw_sh, cx + hw];
        let r_rings = [r_sh, r_outer, r_outer, r_sh];

        let mut rings: Vec<Vec<[f32; 3]>> = Vec::with_capacity(4);
        for (&xr, &rr) in x_rings.iter().zip(r_rings.iter()) {
            let mut pts = Vec::with_capacity(segs);
            for k in 0..segs {
                let th = wheel_angle + (k as f32 / segs as f32) * 2.0 * PI;
                pts.push([xr, cy + th.sin() * rr, cz + th.cos() * rr]);
            }
            rings.push(pts);
        }
        // Coaxial tire sidewall + shoulder rings (with outer halo glow)
        for (idx, pts) in rings.iter().enumerate() {
            if idx == 0 || idx == 3 {
                for k in 0..segs {
                    push_glow(scene, pts[k], pts[(k + 1) % segs]);
                }
            } else {
                for k in 0..segs {
                    scene.push_line_3d(cam, pts[k], pts[(k + 1) % segs], s_mid);
                }
            }
        }
        // Axial rotating tire ribs
        for k in 0..segs {
            scene.push_line_3d(cam, rings[0][k], rings[1][k], s_mesh);
            scene.push_line_3d(cam, rings[1][k], rings[2][k], s_mid);
            scene.push_line_3d(cam, rings[2][k], rings[3][k], s_mesh);
        }

        // Rim barrel & 10 rotating spokes (outer face) + high-speed rim motion-blur ring
        let x_face = if is_right { cx + hw * 0.72 } else { cx - hw * 0.72 };
        let x_in_rim = if is_right { cx - hw * 0.72 } else { cx + hw * 0.72 };
        for k in 0..14 {
            let th0 = wheel_angle + (k as f32 / 14.0) * 2.0 * PI;
            let th1 = wheel_angle + ((k + 1) as f32 / 14.0) * 2.0 * PI;
            let po0 = [x_face, cy + th0.sin() * r_rim, cz + th0.cos() * r_rim];
            let po1 = [x_face, cy + th1.sin() * r_rim, cz + th1.cos() * r_rim];
            let pi0 = [x_in_rim, cy + th0.sin() * r_rim, cz + th0.cos() * r_rim];
            let pi1 = [x_in_rim, cy + th1.sin() * r_rim, cz + th1.cos() * r_rim];
            scene.push_line_3d(cam, po0, po1, s_bright);
            scene.push_line_3d(cam, pi0, pi1, s_mesh);
            if speed_ms > 28.0 {
                let r_blur = r_rim * 1.18;
                let b0 = [x_face, cy + th0.sin() * r_blur, cz + th0.cos() * r_blur];
                let b1 = [x_face, cy + th1.sin() * r_blur, cz + th1.cos() * r_blur];
                scene.push_line_3d(cam, b0, b1, rim_blur_stroke);
            }
        }
        for k in 0..10 {
            let th = wheel_angle + (k as f32 / 10.0) * 2.0 * PI;
            let p_hub = [x_face, cy + th.sin() * 0.045, cz + th.cos() * 0.045];
            let p_rim = [x_face, cy + th.sin() * r_rim, cz + th.cos() * r_rim];
            scene.push_line_3d(cam, p_hub, p_rim, s_bright);
        }
        // Carbon brake rotor ring on inner upright side
        let x_rotor = if is_right { cx - hw * 0.25 } else { cx + hw * 0.25 };
        for k in 0..12 {
            let th0 = wheel_angle + (k as f32 / 12.0) * 2.0 * PI;
            let th1 = wheel_angle + ((k + 1) as f32 / 12.0) * 2.0 * PI;
            let pr0 = [x_rotor, cy + th0.sin() * r_brake, cz + th0.cos() * r_brake];
            let pr1 = [x_rotor, cy + th1.sin() * r_brake, cz + th1.cos() * r_brake];
            scene.push_line_3d(cam, pr0, pr1, s_mesh);
        }
    };

    for &sx in &[-1.0_f32, 1.0_f32] {
        let is_right = sx > 0.0;
        let wx = sx * track_x;
        // Front wheel + double wishbone + pushrod
        draw_wheel(scene, wx, y_axle, z_front_axle, 0.32, is_right);
        let f_up_top = [wx - sx * 0.14, y_axle + 0.09, z_front_axle];
        let f_up_bot = [wx - sx * 0.14, y_axle - 0.09, z_front_axle];
        scene.push_line_3d(cam, [sx * 0.09, 0.23, z_front_axle - 0.18], f_up_top, s_bright);
        scene.push_line_3d(cam, [sx * 0.11, 0.22, z_front_axle + 0.22], f_up_top, s_bright);
        scene.push_line_3d(cam, [sx * 0.09, 0.06, z_front_axle - 0.22], f_up_bot, s_mid);
        scene.push_line_3d(cam, [sx * 0.11, 0.06, z_front_axle + 0.22], f_up_bot, s_mid);
        scene.push_line_3d(cam, f_up_bot, [sx * 0.09, 0.26, z_front_axle + 0.08], s_bright);

        // Rear wheel + double wishbone + pull/pushrod to gearbox
        draw_wheel(scene, wx, y_axle, z_rear_axle, 0.36, is_right);
        let r_up_top = [wx - sx * 0.15, y_axle + 0.09, z_rear_axle];
        let r_up_bot = [wx - sx * 0.15, y_axle - 0.09, z_rear_axle];
        scene.push_line_3d(cam, [sx * 0.09, 0.12, z_rear_axle - 0.26], r_up_top, s_bright);
        scene.push_line_3d(cam, [sx * 0.06, 0.10, z_rear_axle + 0.22], r_up_top, s_bright);
        scene.push_line_3d(cam, [sx * 0.10, -0.02, z_rear_axle - 0.26], r_up_bot, s_mid);
        scene.push_line_3d(cam, [sx * 0.07, -0.02, z_rear_axle + 0.22], r_up_bot, s_mid);
        scene.push_line_3d(cam, r_up_top, [sx * 0.09, 0.02, z_rear_axle - 0.18], s_bright);
    }

    // 10. Subtle Scrolling Track Speed Lines at y_ground
    for &xg in &[-1.35_f32, -0.90, 0.90, 1.35] {
        scene.push_line_3d(cam, [xg, y_ground, -3.4], [xg, y_ground, 2.0], s_grid);
    }
    let mut z_tick = -3.4 + track_scroll_m;
    while z_tick <= 2.0 {
        scene.push_line_3d(cam, [-1.35, y_ground, z_tick], [-0.92, y_ground, z_tick], s_grid);
        scene.push_line_3d(cam, [0.92, y_ground, z_tick], [1.35, y_ground, z_tick], s_grid);
        z_tick += 1.0;
    }
}

// ============================================================================
// 2000s F1 TELEMETRY INSTRUMENTATION & PRECISION HARDWARE PRIMITIVES
// ============================================================================

#[inline]
fn draw_bevel_panel(p: &egui::Painter, rect: Rect, fill: Color32) {
    p.rect_filled(rect, Rounding::ZERO, fill);
    p.line_segment([rect.left_top(), rect.right_top()], Stroke::new(1.0_f32, BORDER_HI));
    p.line_segment([rect.left_top(), rect.left_bottom()], Stroke::new(1.0_f32, BORDER_HI));
    p.line_segment([rect.left_bottom(), rect.right_bottom()], Stroke::new(1.0_f32, BORDER_LO));
    p.line_segment([rect.right_top(), rect.right_bottom()], Stroke::new(1.0_f32, BORDER_LO));
}

#[inline]
fn draw_inset_well(p: &egui::Painter, rect: Rect, fill: Color32) {
    p.rect_filled(rect, Rounding::ZERO, fill);
    p.line_segment([rect.left_top(), rect.right_top()], Stroke::new(1.0_f32, BORDER_LO));
    p.line_segment([rect.left_top(), rect.left_bottom()], Stroke::new(1.0_f32, BORDER_LO));
    p.line_segment([rect.left_bottom(), rect.right_bottom()], Stroke::new(1.0_f32, BORDER_HI));
    p.line_segment([rect.right_top(), rect.right_bottom()], Stroke::new(1.0_f32, BORDER_HI));
}

fn draw_hw_button(
    p: &egui::Painter,
    rect: Rect,
    label: &str,
    active: bool,
    hovered: bool,
    led_col: Option<Color32>,
) {
    if active {
        draw_inset_well(p, rect, Color32::from_rgb(12, 18, 25));
    } else {
        draw_bevel_panel(p, rect, if hovered { BG_HEADER } else { BG_PILL });
    }
    if let Some(col) = led_col {
        let led_rect = Rect::from_center_size(
            Pos2::new(rect.left() + 6.5, rect.center().y),
            Vec2::new(3.0, 7.0),
        );
        p.rect_filled(led_rect, Rounding::ZERO, col);
        if active {
            p.line_segment(
                [led_rect.left_top(), led_rect.right_top()],
                Stroke::new(1.0_f32, tint_mix(col, Color32::WHITE, 0.45)),
            );
        }
    }
    let txt_x = if led_col.is_some() {
        rect.center().x + 3.0
    } else {
        rect.center().x
    };
    let txt_col = if active || hovered { TEXT_PRIMARY } else { TEXT_MUTED };
    p.text(
        Pos2::new(txt_x, rect.center().y),
        Align2::CENTER_CENTER,
        label,
        FontId::monospace(9.5),
        txt_col,
    );
}

fn draw_module_header(p: &egui::Painter, card_rect: Rect, tag: &str, title: &str) -> Rect {
    let hdr = Rect::from_min_max(
        Pos2::new(card_rect.left() + 1.0, card_rect.top() + 1.0),
        Pos2::new(card_rect.right() - 1.0, card_rect.top() + 21.0),
    );
    p.rect_filled(hdr, Rounding::ZERO, BG_HEADER);
    p.rect_filled(
        Rect::from_min_size(Pos2::new(hdr.left() + 6.0, hdr.center().y - 5.0), Vec2::new(2.0, 10.0)),
        Rounding::ZERO,
        ACCENT_CYAN,
    );
    p.text(
        Pos2::new(hdr.left() + 12.0, hdr.center().y),
        Align2::LEFT_CENTER,
        tag,
        FontId::monospace(9.0),
        TEXT_MUTED,
    );
    p.text(
        Pos2::new(hdr.left() + 48.0, hdr.center().y),
        Align2::LEFT_CENTER,
        title,
        FontId::proportional(10.5),
        TEXT_PRIMARY,
    );
    p.line_segment([hdr.left_bottom(), hdr.right_bottom()], Stroke::new(1.0_f32, BORDER_LO));
    p.line_segment(
        [Pos2::new(hdr.left(), hdr.bottom() + 1.0), Pos2::new(hdr.right(), hdr.bottom() + 1.0)],
        Stroke::new(1.0_f32, BORDER_SUBTLE),
    );
    hdr
}

fn draw_viewport_backdrop(p: &egui::Painter, full_rect: Rect, top_h: f32, bottom_h: f32) {
    let vp = Rect::from_min_max(
        Pos2::new(full_rect.left() + 12.0, full_rect.top() + top_h + 10.0),
        Pos2::new(full_rect.right() - 12.0, full_rect.bottom() - bottom_h - 10.0),
    );
    let cross_stroke = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(70, 130, 175, 16));
    let step = 64.0_f32;
    let mut x = vp.left() + step;
    while x < vp.right() - 16.0 {
        let mut y = vp.top() + step * 0.5;
        while y < vp.bottom() - 16.0 {
            p.line_segment([Pos2::new(x - 3.0, y), Pos2::new(x + 3.0, y)], cross_stroke);
            p.line_segment([Pos2::new(x, y - 3.0), Pos2::new(x, y + 3.0)], cross_stroke);
            y += step;
        }
        x += step;
    }

    let br_col = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(68, 198, 242, 48));
    let arm = 12.0_f32;
    // Top-left, Top-right, Bottom-left, Bottom-right calibration brackets
    p.line_segment([vp.left_top(), Pos2::new(vp.left() + arm, vp.top())], br_col);
    p.line_segment([vp.left_top(), Pos2::new(vp.left(), vp.top() + arm)], br_col);
    p.line_segment([vp.right_top(), Pos2::new(vp.right() - arm, vp.top())], br_col);
    p.line_segment([vp.right_top(), Pos2::new(vp.right(), vp.top() + arm)], br_col);
    p.line_segment([vp.left_bottom(), Pos2::new(vp.left() + arm, vp.bottom())], br_col);
    p.line_segment([vp.left_bottom(), Pos2::new(vp.left(), vp.bottom() - arm)], br_col);
    p.line_segment([vp.right_bottom(), Pos2::new(vp.right() - arm, vp.bottom())], br_col);
    p.line_segment([vp.right_bottom(), Pos2::new(vp.right(), vp.bottom() - arm)], br_col);
}

fn draw_top_hud(
    p: &egui::Painter,
    full_rect: Rect,
    snap: &TelemetrySnapshot,
    ctrl: &SharedControls,
    gear_flash: f32,
) {
    let top_bar = Rect::from_min_max(full_rect.min, Pos2::new(full_rect.right(), full_rect.top() + 58.0));
    p.rect_filled(top_bar, Rounding::ZERO, Color32::from_rgba_unmultiplied(11, 15, 21, 240));
    p.line_segment(
        [Pos2::new(top_bar.left(), top_bar.bottom() - 1.0), Pos2::new(top_bar.right(), top_bar.bottom() - 1.0)],
        Stroke::new(1.0_f32, BORDER_HI),
    );
    p.line_segment([top_bar.left_bottom(), top_bar.right_bottom()], Stroke::new(1.0_f32, BORDER_LO));

    // Top-left unit serial & spec plate
    p.rect_filled(
        Rect::from_min_size(Pos2::new(top_bar.left() + 16.0, top_bar.top() + 14.0), Vec2::new(3.0, 14.0)),
        Rounding::ZERO,
        ACCENT_CYAN,
    );
    p.rect_filled(
        Rect::from_min_size(Pos2::new(top_bar.left() + 16.0, top_bar.top() + 30.0), Vec2::new(3.0, 14.0)),
        Rounding::ZERO,
        ACCENT_AMBER,
    );
    p.text(
        Pos2::new(top_bar.left() + 25.0, top_bar.top() + 13.0),
        Align2::LEFT_TOP,
        "F1 V10 // 3.0L",
        FontId::proportional(13.5),
        TEXT_PRIMARY,
    );
    p.text(
        Pos2::new(top_bar.left() + 25.0, top_bar.top() + 31.0),
        Align2::LEFT_TOP,
        "SPEC-04  72° NA",
        FontId::monospace(9.0),
        TEXT_MUTED,
    );

    // Center recessed 15-LED shift light trough
    let center_x = top_bar.center().x;
    let trough = Rect::from_min_max(
        Pos2::new(center_x - 122.0, top_bar.top() + 7.0),
        Pos2::new(center_x + 122.0, top_bar.top() + 19.0),
    );
    draw_inset_well(p, trough, BG_WELL);
    let bar_left = center_x - 118.0;
    for i in 0..15 {
        let frac = i as f64 / 14.0;
        let thresh = 13_500.0 + frac * (19_500.0 - 13_500.0);
        let lit = snap.rpm >= thresh;
        let col = if !lit {
            Color32::from_rgb(15, 21, 28)
        } else if i < 5 {
            ACCENT_GREEN
        } else if i < 10 {
            ACCENT_AMBER
        } else {
            ACCENT_CYAN
        };
        let seg = Rect::from_min_size(Pos2::new(bar_left + i as f32 * 15.9, trough.top() + 2.0), Vec2::new(13.0, 8.0));
        p.rect_filled(seg, Rounding::ZERO, col);
        if lit {
            p.line_segment(
                [seg.left_top(), seg.right_top()],
                Stroke::new(1.0_f32, tint_mix(col, Color32::WHITE, 0.35)),
            );
        }
    }

    // Tabular monospace primary telemetry columns + recessed GEAR LCD well
    let gear_str = if snap.gear == 0 {
        "N".to_string()
    } else {
        format!("{}", snap.gear)
    };
    let torque_col = if snap.torque_nm < -8.0 {
        ACCENT_CYAN
    } else {
        ACCENT_AMBER
    };
    let torque_str = if snap.torque_nm.abs() < 0.5 {
        "0 Nm".to_string()
    } else {
        format!("{:+.0} Nm", snap.torque_nm)
    };
    let cols: [(&str, String, Color32, f32, bool); 5] = [
        ("RPM", format!("{:5.0}", snap.rpm), TEXT_PRIMARY, center_x - 185.0, false),
        ("POWER", format!("{:3.0} BHP", snap.power_bhp.max(0.0)), ACCENT_GREEN, center_x - 92.0, false),
        ("TORQUE", torque_str, torque_col, center_x + 4.0, false),
        ("GEAR", gear_str, if snap.gear == 0 { ACCENT_AMBER } else { ACCENT_CYAN }, center_x + 96.0, true),
        ("SPEED", format!("{:3.0} km/h", snap.speed_kmh), TEXT_PRIMARY, center_x + 178.0, false),
    ];
    for &div_x in &[center_x - 138.0, center_x - 44.0, center_x + 54.0, center_x + 134.0] {
        p.line_segment(
            [Pos2::new(div_x, top_bar.top() + 24.0), Pos2::new(div_x, top_bar.bottom() - 6.0)],
            Stroke::new(1.0_f32, BORDER_SUBTLE),
        );
    }
    for (lbl, val, c, x, is_gear) in &cols {
        p.text(Pos2::new(*x, top_bar.top() + 22.0), Align2::CENTER_TOP, *lbl, FontId::monospace(8.5), TEXT_MUTED);
        if *is_gear {
            let gear_well = Rect::from_center_size(Pos2::new(*x, top_bar.top() + 42.5), Vec2::new(30.0, 20.0));
            draw_inset_well(p, gear_well, BG_WELL);
            if gear_flash > 0.05 {
                p.rect_stroke(
                    gear_well,
                    Rounding::ZERO,
                    Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(68, 198, 242, (200.0 * gear_flash) as u8)),
                );
            }
            p.text(gear_well.center(), Align2::CENTER_CENTER, val, FontId::monospace(14.5), *c);
        } else {
            p.text(Pos2::new(*x, top_bar.top() + 34.0), Align2::CENTER_TOP, val, FontId::monospace(14.5), *c);
        }
    }

    // Top-right recessed annunciator lamp
    let min_temp = snap.coolant_temp_c.min(snap.oil_temp_c);
    let (st_txt, st_col) = if snap.cold_seized {
        ("COLD SEIZED", ACCENT_RED)
    } else if snap.knock_active {
        ("DETONATION", ACCENT_RED)
    } else if snap.valve_float_active {
        ("VALVE FLOAT", ACCENT_AMBER)
    } else if snap.birthday_active {
        ("HAPPY BDAY", ACCENT_AMBER)
    } else if snap.gear > 0 && snap.torque_nm < -12.0 && ctrl.throttle < 0.03 {
        ("ENG BRAKE", ACCENT_CYAN)
    } else if snap.is_running {
        ("RUNNING", ACCENT_GREEN)
    } else if ctrl.starter_active {
        ("CRANKING", ACCENT_AMBER)
    } else if min_temp >= 60.0 && ctrl.n2_pressure_bar >= 100.0 && ctrl.armed() {
        ("READY", ACCENT_GREEN)
    } else if ctrl.preheat_on() && min_temp < 60.0 {
        ("PRE-HEAT", ACCENT_AMBER)
    } else {
        ("OFFLINE", TEXT_MUTED)
    };
    let lamp_well = Rect::from_min_max(
        Pos2::new(top_bar.right() - 148.0, top_bar.top() + 17.0),
        Pos2::new(top_bar.right() - 16.0, top_bar.top() + 41.0),
    );
    draw_inset_well(p, lamp_well, BG_WELL);
    let led_sq = Rect::from_center_size(Pos2::new(lamp_well.left() + 11.0, lamp_well.center().y), Vec2::new(6.0, 6.0));
    p.rect_filled(led_sq, Rounding::ZERO, st_col);
    p.line_segment(
        [led_sq.left_top(), led_sq.right_top()],
        Stroke::new(1.0_f32, tint_mix(st_col, Color32::WHITE, 0.35)),
    );
    p.text(
        Pos2::new(lamp_well.left() + 22.0, lamp_well.center().y),
        Align2::LEFT_CENTER,
        st_txt,
        FontId::monospace(10.5),
        st_col,
    );
}

fn draw_vertical_throttle_slider(
    ui: &mut egui::Ui,
    p: &egui::Painter,
    bar_rect: Rect,
    hit_rect: Rect,
    snap: &TelemetrySnapshot,
    ctrl: &mut SharedControls,
    dragging_bar: &mut bool,
) {
    p.text(
        Pos2::new(bar_rect.left(), bar_rect.top() - 10.0),
        Align2::LEFT_BOTTOM,
        format!("TPS {:3.0}%", ctrl.throttle * 100.0),
        FontId::monospace(11.0),
        TEXT_PRIMARY,
    );

    let resp = ui.interact(hit_rect, ui.id().with("vert_throttle"), Sense::click_and_drag());
    if resp.drag_started() || resp.clicked() || resp.is_pointer_button_down_on() {
        *dragging_bar = true;
    }
    if !ui.ctx().input(|i| i.pointer.primary_down()) {
        *dragging_bar = false;
    }
    if *dragging_bar {
        if let Some(pos) = ui.ctx().input(|i| i.pointer.interact_pos()) {
            let norm = 1.0 - ((pos.y - bar_rect.top()) / bar_rect.height()).clamp(0.0, 1.0);
            ctrl.throttle = norm as f64;
        }
    }
    if resp.hovered() || *dragging_bar {
        ui.ctx().set_cursor_icon(CursorIcon::ResizeVertical);
    }

    draw_inset_well(p, bar_rect, BG_WELL);

    // 20 discrete segmented LED bar blocks inside recessed potentiometer well
    let inner = bar_rect.shrink(3.0);
    let segs = 20usize;
    let slot_h = inner.height() / segs as f32;
    let lit_segs = ((ctrl.throttle as f32) * segs as f32).round() as usize;
    for s in 0..segs {
        let seg_top = inner.bottom() - (s + 1) as f32 * slot_h + 1.0;
        let seg_bot = inner.bottom() - s as f32 * slot_h - 1.0;
        if seg_bot <= seg_top {
            continue;
        }
        let seg_r = Rect::from_min_max(
            Pos2::new(inner.left(), seg_top),
            Pos2::new(inner.right() - 4.0, seg_bot),
        );
        let col = if s >= lit_segs {
            Color32::from_rgb(13, 18, 25)
        } else if s < 14 {
            ACCENT_GREEN
        } else if s < 18 {
            ACCENT_AMBER
        } else {
            ACCENT_CYAN
        };
        p.rect_filled(seg_r, Rounding::ZERO, col);
    }

    // Thin right-edge cyan bar showing actual ECU effective_throttle
    let eff_h = (snap.effective_throttle as f32) * inner.height();
    if eff_h > 1.0 {
        let eff_r = Rect::from_min_max(
            Pos2::new(inner.right() - 2.5, inner.bottom() - eff_h),
            Pos2::new(inner.right(), inner.bottom()),
        );
        p.rect_filled(eff_r, Rounding::ZERO, Color32::from_rgba_unmultiplied(68, 198, 242, 165));
    }

    // Machined beveled metallic fader thumb
    let req_h = (ctrl.throttle as f32) * bar_rect.height();
    let handle_y = bar_rect.bottom() - req_h;
    let cap = Rect::from_center_size(
        Pos2::new(bar_rect.center().x, handle_y),
        Vec2::new(bar_rect.width() + 8.0, 6.0),
    );
    draw_bevel_panel(p, cap, BG_HEADER);
    p.line_segment(
        [Pos2::new(cap.left() + 2.0, handle_y), Pos2::new(cap.right() - 2.0, handle_y)],
        Stroke::new(1.0_f32, TEXT_PRIMARY),
    );

    // Calibrated vernier graduation ticks (5% minor, 25% major with labels)
    for step in 0..=20 {
        let frac = step as f32 / 20.0;
        let ty = bar_rect.bottom() - frac * bar_rect.height();
        let major = step % 5 == 0;
        let tick_w = if major { 9.0 } else { 4.0 };
        p.line_segment(
            [Pos2::new(bar_rect.right() + 2.0, ty), Pos2::new(bar_rect.right() + 2.0 + tick_w, ty)],
            Stroke::new(1.0_f32, if major { BORDER_HI } else { BORDER_SUBTLE }),
        );
    }

    let marks = [
        (1.00_f32, "100% [SPC]", ACCENT_GREEN),
        (0.75_f32, "75%  [W/↑]", TEXT_MUTED),
        (0.50_f32, "50%", TEXT_MUTED),
        (0.25_f32, "25%  [S/↓]", TEXT_MUTED),
        (0.00_f32, "0%   IDLE", TEXT_MUTED),
    ];
    for &(frac, label, col) in &marks {
        let ty = bar_rect.bottom() - frac * bar_rect.height();
        p.text(
            Pos2::new(bar_rect.right() + 14.0, ty),
            Align2::LEFT_CENTER,
            label,
            FontId::monospace(9.5),
            col,
        );
    }

    p.text(
        Pos2::new(bar_rect.left(), bar_rect.bottom() + 14.0),
        Align2::LEFT_TOP,
        "[Z/X] SHIFT  [N] NEUT  [Q] START  [M] MUTE  [ESC] RST",
        FontId::monospace(9.5),
        TEXT_MUTED,
    );
}

const ECU_CARD_SIZE: Vec2 = Vec2::new(306.0, 122.0);
const PV_MAX_BAR: f32 = 150.0; // full spark advance peaks near 140 bar
const PORT_MAX_BAR: f32 = 3.0;

fn draw_ecu_card(
    ui: &mut egui::Ui,
    p: &egui::Painter,
    card_rect: Rect,
    snap: &TelemetrySnapshot,
    ctrl: &mut SharedControls,
) {
    draw_bevel_panel(p, card_rect, bg_card());
    let hdr = draw_module_header(p, card_rect, "CH.03", "ECU");

    let base_rect = Rect::from_min_size(Pos2::new(hdr.right() - 43.0, hdr.top() + 2.0), Vec2::new(39.0, 16.0));
    if ecu_button(ui, p, base_rect, "ecu_base", "BASE", false, None) {
        ctrl.reset_ecu_tune();
    }

    let row = |i: usize| {
        Rect::from_min_size(
            Pos2::new(card_rect.left() + 10.0, hdr.bottom() + 4.0 + i as f32 * 24.0),
            Vec2::new(card_rect.width() - 20.0, 22.0),
        )
    };

    let lambda_txt = format!("{:.2}", ctrl.lambda_target);
    if let Some(v) =
        ecu_slider(ui, p, row(0), "LAMBDA", &lambda_txt, ctrl.lambda_target, LAMBDA_RANGE, Some(KNOCK_LAMBDA), true)
    {
        ctrl.lambda_target = (v * 100.0).round() / 100.0;
    }

    let spark_txt = format!("{:+.1}°", ctrl.spark_offset_deg);
    if let Some(v) = ecu_slider(
        ui,
        p,
        row(1),
        "SPARK",
        &spark_txt,
        ctrl.spark_offset_deg,
        SPARK_OFFSET_RANGE_DEG,
        Some(KNOCK_SPARK_OFFSET_DEG),
        true,
    ) {
        ctrl.spark_offset_deg = (v * 2.0).round() / 2.0;
    }

    // Trumpets: dragging the fader takes manual control, [AUTO] hands it back to the ECU
    let shown_mm = if ctrl.trumpets_auto {
        snap.trumpet_length_mm
    } else {
        ctrl.manual_trumpet_mm
    };
    let trumpet_range = (TRUMPET_MIN_M * 1000.0, TRUMPET_MAX_M * 1000.0);
    let trumpet_txt = format!("{shown_mm:.0} mm");
    if let Some(v) =
        ecu_slider(ui, p, row(2), "TRUMPET", &trumpet_txt, shown_mm, trumpet_range, None, !ctrl.trumpets_auto)
    {
        ctrl.trumpets_auto = false;
        ctrl.manual_trumpet_mm = v.round();
    }
    let auto_led = if ctrl.trumpets_auto { ACCENT_GREEN } else { Color32::from_rgb(24, 62, 42) };
    if ecu_button(ui, p, ecu_button_rect(row(2)), "ecu_auto", "AUTO", ctrl.trumpets_auto, Some(auto_led)) {
        ctrl.trumpets_auto = !ctrl.trumpets_auto;
        ctrl.manual_trumpet_mm = snap.trumpet_length_mm.round();
    }

    // Dyno brake RPM hold: pins engine speed so tuning changes show up directly in BHP
    let hold_on = ctrl.bench_mode == BenchMode::DynoRpmHold;
    let hold_txt = format!("{:.1}k", ctrl.dyno_hold_rpm * 0.001);
    if let Some(v) =
        ecu_slider(ui, p, row(3), "RPM HOLD", &hold_txt, ctrl.dyno_hold_rpm, HOLD_RPM_RANGE, None, hold_on)
    {
        ctrl.dyno_hold_rpm = (v / 100.0).round() * 100.0;
    }
    let hold_led = if hold_on { ACCENT_CYAN } else { Color32::from_rgb(24, 52, 68) };
    if ecu_button(ui, p, ecu_button_rect(row(3)), "ecu_hold", "HOLD", hold_on, Some(hold_led)) {
        if hold_on {
            ctrl.bench_mode = BenchMode::FreeRev;
        } else {
            if !snap.is_running {
                ctrl.request_quick_start();
            }
            ctrl.bench_mode = BenchMode::DynoRpmHold;
        }
    }
}

/// Slot at the right end of an ECU row for its optional toggle button
fn ecu_button_rect(row: Rect) -> Rect {
    Rect::from_center_size(Pos2::new(row.right() - 23.0, row.center().y), Vec2::new(46.0, 18.0))
}

fn ecu_button(
    ui: &mut egui::Ui,
    p: &egui::Painter,
    rect: Rect,
    id: &str,
    label: &str,
    active: bool,
    led: Option<Color32>,
) -> bool {
    let resp = ui.interact(rect, ui.id().with(id), Sense::click());
    if resp.hovered() {
        ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
    }
    draw_hw_button(p, rect, label, active, resp.hovered(), led);
    resp.clicked()
}

/// Labelled horizontal fader. Values past `danger_from` are marked red. Returns the new value while dragged.
#[allow(clippy::too_many_arguments)]
fn ecu_slider(
    ui: &mut egui::Ui,
    p: &egui::Painter,
    row: Rect,
    label: &str,
    value_txt: &str,
    value: f64,
    (min, max): (f64, f64),
    danger_from: Option<f64>,
    active: bool,
) -> Option<f64> {
    let cy = row.center().y;
    let well = Rect::from_min_max(Pos2::new(row.left() + 58.0, cy - 5.0), Pos2::new(row.right() - 104.0, cy + 5.0));
    let track = well.shrink2(Vec2::new(4.0, 2.0));
    let to_x = |v: f64| track.left() + ((v - min) / (max - min)).clamp(0.0, 1.0) as f32 * track.width();

    let resp = ui.interact(well.expand2(Vec2::new(4.0, 5.0)), ui.id().with(("ecu", label)), Sense::click_and_drag());
    if resp.hovered() || resp.dragged() {
        ui.ctx().set_cursor_icon(CursorIcon::ResizeHorizontal);
    }

    let in_danger = danger_from.is_some_and(|d| value > d);
    p.text(Pos2::new(row.left(), cy), Align2::LEFT_CENTER, label, FontId::monospace(9.5), TEXT_MUTED);
    draw_inset_well(p, well, BG_WELL);
    if let Some(d) = danger_from {
        let zone = Rect::from_min_max(Pos2::new(to_x(d), track.top()), track.right_bottom());
        p.rect_filled(zone, Rounding::ZERO, Color32::from_rgb(78, 26, 26));
    }
    let thumb_col = if in_danger {
        ACCENT_RED
    } else if active {
        ACCENT_CYAN
    } else {
        TEXT_MUTED
    };
    let thumb = Rect::from_center_size(Pos2::new(to_x(value), cy), Vec2::new(5.0, 14.0));
    draw_bevel_panel(p, thumb, thumb_col);
    p.text(
        Pos2::new(well.right() + 8.0, cy),
        Align2::LEFT_CENTER,
        value_txt,
        FontId::monospace(10.0),
        if in_danger { ACCENT_RED } else { TEXT_PRIMARY },
    );

    if !(resp.clicked() || resp.dragged()) {
        return None;
    }
    let pos = resp.interact_pointer_pos()?;
    let norm = ((pos.x - track.left()) / track.width()).clamp(0.0, 1.0) as f64;
    Some(min + norm * (max - min))
}

#[allow(clippy::too_many_arguments)]
fn draw_footer_prompt(
    ui: &mut egui::Ui,
    p: &egui::Painter,
    full_rect: Rect,
    snap: &TelemetrySnapshot,
    ctrl: &SharedControls,
    highlight: EnginePart,
    cam_yaw: &mut f32,
    cam_pitch: &mut f32,
    cam_zoom: &mut f32,
) {
    let rail = Rect::from_min_max(
        Pos2::new(full_rect.left(), full_rect.bottom() - 24.0),
        full_rect.right_bottom(),
    );
    p.rect_filled(rail, Rounding::ZERO, Color32::from_rgba_unmultiplied(11, 15, 21, 240));
    p.line_segment([rail.left_top(), rail.right_top()], Stroke::new(1.0_f32, BORDER_HI));

    let min_temp = snap.coolant_temp_c.min(snap.oil_temp_c);
    let warm_ok = min_temp >= 60.0;
    let pneu_ok = ctrl.n2_pressure_bar >= 100.0;
    let armed_ok = ctrl.armed();

    let (msg, col) = if highlight != EnginePart::None {
        let m = match highlight {
            EnginePart::CylinderBlock => "3D CYLINDER BLOCK PRE-HEATER — CLICK TO TOGGLE PRE-HEAT (22°C -> 60°C)",
            EnginePart::PneumaticHeads => "3D N2 ACCUMULATOR & CAM COVERS — CLICK TO PRESSURIZE VALVE SPRINGS (165 BAR)",
            EnginePart::SparkPlugs => "3D V-VALLEY FUEL RAIL & COILS — CLICK TO ARM FUEL & IGNITION",
            EnginePart::CrankHubStarter => "3D REAR PNEUMATIC AIR STARTER — CLICK & HOLD TO CRANK V10",
            EnginePart::IntakeTrumpets => "3D INTAKE TRUMPETS — DRAG UP / DOWN TO MODULATE THROTTLE",
            EnginePart::FlywheelHandCrank => "3D FRONT CRANK PULLEY — DRAG CIRCULARLY WHEN STOPPED TO HAND-CRANK",
            EnginePart::None => "",
        };
        (m.to_string(), TEXT_PRIMARY)
    } else if snap.cold_seized {
        ("FAULT: COLD SEIZED (<60°C) — CLICK 3D BLOCK PRE-HEATERS TO WARM FLUIDS FIRST".to_string(), ACCENT_RED)
    } else if !warm_ok && !ctrl.preheat_on() {
        (
            format!("STEP 1/4: CLICK 3D LOWER BLOCK MANIFOLDS TO PRE-HEAT ({:.0}°C -> 60°C)  |  OR [Q] AUTO START", min_temp),
            ACCENT_AMBER,
        )
    } else if !warm_ok {
        (format!("STEP 1/4: WARMING BLOCK & OIL ({:.0}°C / 60°C)...", min_temp), ACCENT_AMBER)
    } else if !pneu_ok {
        ("STEP 2/4: CLICK 3D N2 CYLINDER OR CAM COVERS TO PRESSURIZE (165 BAR)".to_string(), ACCENT_AMBER)
    } else if !armed_ok {
        ("STEP 3/4: CLICK 3D V-VALLEY FUEL RAIL TO ARM FUEL & IGNITION".to_string(), ACCENT_AMBER)
    } else if !snap.is_running {
        ("STEP 4/4: CLICK & HOLD 3D REAR AIR STARTER TO CRANK V10".to_string(), ACCENT_GREEN)
    } else if snap.knock_active {
        ("DETONATION: BACK OFF SPARK, RICHEN LAMBDA OR LIFT — THE BORES ARE WEARING".to_string(), ACCENT_RED)
    } else if snap.bore_health < 0.80 {
        (
            format!("ENGINE WORN ({:.0}% HEALTH): DOWN ON POWER — [ESC] TO REBUILD", snap.bore_health * 100.0),
            ACCENT_RED,
        )
    } else if ctrl.bench_mode == BenchMode::MonzaHotlapAuto {
        (
            format!(
                "MONZA AUTO LAP: {} ({:.0} m)  |  [Z/X] TAKE OVER  |  [N] STOP",
                snap.monza_sector_name.to_uppercase(),
                snap.monza_dist_m
            ),
            ACCENT_CYAN,
        )
    } else {
        ("MMB DRAG: ORBIT 3D VIEW  |  SCROLL: ZOOM  |  [R] RESET VIEW  |  [ESC] RESET RIG".to_string(), TEXT_MUTED)
    };

    let pip = Rect::from_center_size(Pos2::new(rail.left() + 18.0, rail.center().y), Vec2::new(5.0, 5.0));
    p.rect_filled(pip, Rounding::ZERO, col);
    p.text(
        Pos2::new(rail.left() + 28.0, rail.center().y),
        Align2::LEFT_CENTER,
        msg,
        FontId::monospace(10.0),
        col,
    );

    // Compact camera view preset switches on bottom-right rail
    let cy = rail.center().y;
    let r_top = Rect::from_center_size(Pos2::new(rail.right() - 29.0, cy), Vec2::new(34.0, 16.0));
    let r_side = Rect::from_center_size(Pos2::new(rail.right() - 68.0, cy), Vec2::new(38.0, 16.0));
    let r_3q = Rect::from_center_size(Pos2::new(rail.right() - 107.0, cy), Vec2::new(34.0, 16.0));
    p.text(
        Pos2::new(r_3q.left() - 8.0, cy),
        Align2::RIGHT_CENTER,
        "CAM",
        FontId::monospace(9.0),
        TEXT_MUTED,
    );

    let resp_3q = ui.interact(r_3q, ui.id().with("cam_3q"), Sense::click());
    let resp_side = ui.interact(r_side, ui.id().with("cam_side"), Sense::click());
    let resp_top = ui.interact(r_top, ui.id().with("cam_top"), Sense::click());
    if resp_3q.clicked() {
        *cam_yaw = -0.62;
        *cam_pitch = 0.34;
        *cam_zoom = 1.0;
    }
    if resp_side.clicked() {
        *cam_yaw = -PI * 0.5;
        *cam_pitch = 0.04;
        *cam_zoom = 1.0;
    }
    if resp_top.clicked() {
        *cam_yaw = -PI * 0.5;
        *cam_pitch = 1.25;
        *cam_zoom = 1.0;
    }
    if resp_3q.hovered() || resp_side.hovered() || resp_top.hovered() {
        ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
    }

    let is_3q = (*cam_yaw + 0.62).abs() < 0.08 && (*cam_pitch - 0.34).abs() < 0.08;
    let is_side = (*cam_yaw + PI * 0.5).abs() < 0.08 && (*cam_pitch - 0.04).abs() < 0.08;
    let is_top = (*cam_yaw + PI * 0.5).abs() < 0.08 && (*cam_pitch - 1.25).abs() < 0.08;
    draw_hw_button(p, r_3q, "3/4", is_3q, resp_3q.hovered(), None);
    draw_hw_button(p, r_side, "SIDE", is_side, resp_side.hovered(), None);
    draw_hw_button(p, r_top, "TOP", is_top, resp_top.hovered(), None);
}

fn draw_right_hud(
    ui: &mut egui::Ui,
    rect: Rect,
    snap: &TelemetrySnapshot,
    ctrl: &mut SharedControls,
    diag_plot: &mut DiagnosticPlot,
) {
    ui.allocate_new_ui(egui::UiBuilder::new().max_rect(rect), |ui| {
        draw_dyno_card(ui, snap, ctrl);
        ui.add_space(8.0);
        draw_diag_card(ui, snap, diag_plot);
        ui.add_space(8.0);
        draw_vitals_strip(ui, snap, ctrl);
        ui.add_space(8.0);
        draw_rig_mode_strip(ui, snap, ctrl);
        ui.add_space(8.0);
        draw_audio_strip(ui, ctrl);
    });
}

#[inline]
fn catmull_rom_scalar(p0: f32, p1: f32, p2: f32, p3: f32, t: f32) -> f32 {
    let t2 = t * t;
    let t3 = t2 * t;
    0.5 * ((2.0 * p1)
        + (-p0 + p2) * t
        + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
        + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3)
}

fn draw_dyno_card(ui: &mut egui::Ui, snap: &TelemetrySnapshot, ctrl: &mut SharedControls) {
    let card_h = 232.0_f32;
    let card_w = ui.available_width().max(290.0);
    let (card_rect, _) = ui.allocate_exact_size(Vec2::new(card_w, card_h), Sense::hover());
    let p = ui.painter_at(card_rect);
    draw_bevel_panel(&p, card_rect, bg_card());
    let hdr = draw_module_header(&p, card_rect, "CH.01", "DYNO");

    let (peak_bhp, peak_bhp_rpm, peak_nm, peak_nm_rpm) = compute_dyno_peaks(snap);

    // Hardware [PULL] and [CLR] switches docked inside CH.01 header bar
    let pull_rect = Rect::from_min_size(Pos2::new(hdr.right() - 84.0, hdr.top() + 2.0), Vec2::new(46.0, 16.0));
    let clr_rect = Rect::from_min_size(Pos2::new(hdr.right() - 35.0, hdr.top() + 2.0), Vec2::new(31.0, 16.0));
    let pull_resp = ui.interact(pull_rect, ui.id().with("dyno_pull"), Sense::click());
    let clr_resp = ui.interact(clr_rect, ui.id().with("dyno_clr"), Sense::click());
    if pull_resp.clicked() {
        if !ctrl.armed() || ctrl.n2_pressure_bar < 100.0 || !ctrl.preheat_on() {
            ctrl.coolant_heater_on = true;
            ctrl.oil_heater_on = true;
            ctrl.n2_pressure_bar = 165.0;
            ctrl.fuel_pump_on = true;
            ctrl.ignition_on = true;
            ctrl.starter_active = false;
        }
        ctrl.bench_mode = BenchMode::DynoSweep;
        ctrl.start_dyno_sweep = true;
    }
    if clr_resp.clicked() {
        ctrl.clear_dyno_trace = true;
    }
    if pull_resp.hovered() || clr_resp.hovered() {
        ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
    }
    let pull_led = if snap.dyno_sweep_running {
        ACCENT_GREEN
    } else {
        Color32::from_rgb(24, 62, 42)
    };
    draw_hw_button(
        &p,
        pull_rect,
        if snap.dyno_sweep_running { "RUN" } else { "PULL" },
        snap.dyno_sweep_running,
        pull_resp.hovered(),
        Some(pull_led),
    );
    draw_hw_button(&p, clr_rect, "CLR", false, clr_resp.hovered(), None);

    // Dual Y-axes: Left Green (Power 0..1000 BHP), Right Amber (Torque 0..500 Nm)
    let pad = Rect::from_min_max(
        Pos2::new(card_rect.left() + 34.0, card_rect.top() + 42.0),
        Pos2::new(card_rect.right() - 34.0, card_rect.bottom() - 20.0),
    );
    draw_inset_well(&p, pad, BG_WELL);

    let max_bhp = 1000.0_f32;
    let max_nm = 500.0_f32;
    let rpm_span = (DYNO_MAX_RPM - DYNO_MIN_RPM) as f32;

    for &(frac, bhp_lbl, nm_lbl) in &[
        (0.25_f32, "250", "125"),
        (0.50_f32, "500", "250"),
        (0.75_f32, "750", "375"),
        (1.00_f32, "1000", "500"),
    ] {
        let y = pad.bottom() - frac * pad.height();
        p.line_segment(
            [Pos2::new(pad.left() + 1.0, y), Pos2::new(pad.right() - 1.0, y)],
            Stroke::new(0.6_f32, Color32::from_rgb(16, 23, 31)),
        );
        p.text(Pos2::new(pad.left() - 4.0, y), Align2::RIGHT_CENTER, bhp_lbl, FontId::monospace(8.5), ACCENT_GREEN);
        p.text(Pos2::new(pad.right() + 4.0, y), Align2::LEFT_CENTER, nm_lbl, FontId::monospace(8.5), ACCENT_AMBER);
    }

    for &(rpm_tick, lbl) in &[
        (6000.0_f32, "6k"),
        (8000.0_f32, "8k"),
        (10000.0_f32, "10k"),
        (12000.0_f32, "12k"),
        (14000.0_f32, "14k"),
        (16000.0_f32, "16k"),
        (18000.0_f32, "18k"),
        (20000.0_f32, "20k"),
    ] {
        let nx = ((rpm_tick - DYNO_MIN_RPM as f32) / rpm_span).clamp(0.0, 1.0);
        let x = pad.left() + nx * pad.width();
        p.line_segment(
            [Pos2::new(x, pad.top() + 1.0), Pos2::new(x, pad.bottom() - 1.0)],
            Stroke::new(0.6_f32, Color32::from_rgb(16, 23, 31)),
        );
        p.text(Pos2::new(x, pad.bottom() + 4.0), Align2::CENTER_TOP, lbl, FontId::monospace(8.5), TEXT_MUTED);
    }

    // Gather smoothed recorded data samples (rpm, bhp, nm)
    let mut rec_samples: Vec<(f32, f32, f32)> = Vec::new();
    for i in 0..DYNO_BINS {
        let pt = snap.dyno_curve[i];
        if pt.recorded {
            let mut sum_p = pt.power_bhp;
            let mut sum_t = pt.torque_nm;
            let mut w = 1.0_f32;
            if i > 0 && snap.dyno_curve[i - 1].recorded {
                sum_p += 0.5 * snap.dyno_curve[i - 1].power_bhp;
                sum_t += 0.5 * snap.dyno_curve[i - 1].torque_nm;
                w += 0.5;
            }
            if i + 1 < DYNO_BINS && snap.dyno_curve[i + 1].recorded {
                sum_p += 0.5 * snap.dyno_curve[i + 1].power_bhp;
                sum_t += 0.5 * snap.dyno_curve[i + 1].torque_nm;
                w += 0.5;
            }
            rec_samples.push((pt.rpm, (sum_p / w).max(0.0), (sum_t / w).max(0.0)));
        }
    }

    // Build smooth Catmull-Rom curve points
    let mut spline_data: Vec<(f32, f32, f32)> = Vec::new();
    let mut bhp_pts: Vec<Pos2> = Vec::new();
    let mut nm_pts: Vec<Pos2> = Vec::new();
    if rec_samples.len() >= 2 {
        let n = rec_samples.len();
        for i in 0..(n - 1) {
            let s0 = rec_samples[i.saturating_sub(1)];
            let s1 = rec_samples[i];
            let s2 = rec_samples[i + 1];
            let s3 = rec_samples[(i + 2).min(n - 1)];
            let sub_steps = if i + 2 == n { 5 } else { 4 };
            let limit = if i + 2 == n { sub_steps } else { sub_steps - 1 };
            for step in 0..=limit {
                let t = step as f32 / 4.0;
                let rpm = catmull_rom_scalar(s0.0, s1.0, s2.0, s3.0, t).clamp(DYNO_MIN_RPM as f32, DYNO_MAX_RPM as f32);
                let bhp = catmull_rom_scalar(s0.1, s1.1, s2.1, s3.1, t).clamp(0.0, max_bhp);
                let nm = catmull_rom_scalar(s0.2, s1.2, s2.2, s3.2, t).clamp(0.0, max_nm);
                let x = pad.left() + ((rpm - DYNO_MIN_RPM as f32) / rpm_span).clamp(0.0, 1.0) * pad.width();
                let y_bhp = pad.bottom() - (bhp / max_bhp).clamp(0.0, 1.0) * pad.height();
                let y_nm = pad.bottom() - (nm / max_nm).clamp(0.0, 1.0) * pad.height();
                spline_data.push((rpm, bhp, nm));
                bhp_pts.push(Pos2::new(x, y_bhp));
                nm_pts.push(Pos2::new(x, y_nm));
            }
        }
    }

    if bhp_pts.len() >= 2 {
        let bhp_area = Color32::from_rgba_unmultiplied(62, 214, 128, 22);
        let nm_area = Color32::from_rgba_unmultiplied(238, 166, 52, 12);
        for w in nm_pts.windows(2) {
            if (w[1].x - w[0].x).abs() > 0.4 && (pad.bottom() - w[0].y).max(pad.bottom() - w[1].y) > 0.4 {
                p.add(egui::Shape::convex_polygon(
                    vec![w[0], w[1], Pos2::new(w[1].x, pad.bottom()), Pos2::new(w[0].x, pad.bottom())],
                    nm_area,
                    Stroke::NONE,
                ));
            }
        }
        for w in bhp_pts.windows(2) {
            if (w[1].x - w[0].x).abs() > 0.4 && (pad.bottom() - w[0].y).max(pad.bottom() - w[1].y) > 0.4 {
                p.add(egui::Shape::convex_polygon(
                    vec![w[0], w[1], Pos2::new(w[1].x, pad.bottom()), Pos2::new(w[0].x, pad.bottom())],
                    bhp_area,
                    Stroke::NONE,
                ));
            }
        }
        p.add(egui::Shape::line(nm_pts, Stroke::new(1.6_f32, ACCENT_AMBER)));
        p.add(egui::Shape::line(bhp_pts, Stroke::new(2.0_f32, ACCENT_GREEN)));

        if peak_bhp > 1.0 {
            let px = pad.left() + ((peak_bhp_rpm - DYNO_MIN_RPM as f32) / rpm_span).clamp(0.0, 1.0) * pad.width();
            let py = pad.bottom() - (peak_bhp / max_bhp).clamp(0.0, 1.0) * pad.height();
            p.circle_stroke(Pos2::new(px, py), 3.8, Stroke::new(1.3_f32, ACCENT_GREEN));
        }
        if peak_nm > 1.0 {
            let tx = pad.left() + ((peak_nm_rpm - DYNO_MIN_RPM as f32) / rpm_span).clamp(0.0, 1.0) * pad.width();
            let ty = pad.bottom() - (peak_nm / max_nm).clamp(0.0, 1.0) * pad.height();
            p.circle_stroke(Pos2::new(tx, ty), 3.4, Stroke::new(1.2_f32, ACCENT_AMBER));
        }
    }

    // Hover crosshair readout OR live RPM cursor
    let hover_pos = ui.ctx().input(|i| i.pointer.hover_pos());
    let mut header_summary = if peak_bhp < 1.0 {
        "NO PULL RECORDED — CLICK [PULL]".to_string()
    } else {
        format!(
            "PK {:.0} BHP@{:.1}k | {:.0} Nm@{:.1}k",
            peak_bhp,
            peak_bhp_rpm * 0.001,
            peak_nm,
            peak_nm_rpm * 0.001
        )
    };
    let mut hovering_curve = false;

    if let Some(hp) = hover_pos.filter(|pos| pad.contains(*pos)) {
        let nx = ((hp.x - pad.left()) / pad.width()).clamp(0.0, 1.0);
        let h_rpm = DYNO_MIN_RPM as f32 + nx * rpm_span;
        p.line_segment(
            [Pos2::new(hp.x, pad.top() + 1.0), Pos2::new(hp.x, pad.bottom() - 1.0)],
            Stroke::new(0.9_f32, Color32::from_rgba_unmultiplied(230, 238, 246, 90)),
        );
        if let Some((i_bhp, i_nm)) = sample_dyno_at_rpm(&spline_data, h_rpm) {
            let cy_bhp = pad.bottom() - (i_bhp / max_bhp).clamp(0.0, 1.0) * pad.height();
            let cy_nm = pad.bottom() - (i_nm / max_nm).clamp(0.0, 1.0) * pad.height();
            p.circle_filled(Pos2::new(hp.x, cy_bhp), 3.2, ACCENT_GREEN);
            p.circle_filled(Pos2::new(hp.x, cy_nm), 3.2, ACCENT_AMBER);
            header_summary = format!("{:.0} RPM | {:.0} BHP | {:.0} Nm", h_rpm, i_bhp, i_nm);
            hovering_curve = true;
        }
    } else if snap.rpm >= DYNO_MIN_RPM as f64 {
        let nx = (((snap.rpm as f32) - DYNO_MIN_RPM as f32) / rpm_span).clamp(0.0, 1.0);
        let x = pad.left() + nx * pad.width();
        let y_bhp = pad.bottom() - ((snap.power_bhp as f32) / max_bhp).clamp(0.0, 1.0) * pad.height();
        let y_nm = pad.bottom() - ((snap.torque_nm as f32) / max_nm).clamp(0.0, 1.0) * pad.height();
        p.line_segment(
            [Pos2::new(x, pad.top() + 1.0), Pos2::new(x, pad.bottom() - 1.0)],
            Stroke::new(0.8_f32, Color32::from_rgba_unmultiplied(230, 238, 246, 52)),
        );
        p.circle_filled(Pos2::new(x, y_nm), 2.6, ACCENT_AMBER);
        p.circle_filled(Pos2::new(x, y_bhp), 3.2, TEXT_PRIMARY);
    }

    p.text(
        Pos2::new(card_rect.left() + 10.0, hdr.bottom() + 4.5),
        Align2::LEFT_TOP,
        header_summary,
        FontId::monospace(9.5),
        if peak_bhp < 1.0 && !hovering_curve { TEXT_MUTED } else { TEXT_PRIMARY },
    );
}

fn sample_dyno_at_rpm(samples: &[(f32, f32, f32)], target_rpm: f32) -> Option<(f32, f32)> {
    if samples.len() < 2 {
        return None;
    }
    if target_rpm < samples.first()?.0 || target_rpm > samples.last()?.0 {
        return None;
    }
    for w in samples.windows(2) {
        let (r0, p0, t0) = w[0];
        let (r1, p1, t1) = w[1];
        if target_rpm >= r0 && target_rpm <= r1 && (r1 - r0) > 1e-3 {
            let u = (target_rpm - r0) / (r1 - r0);
            return Some((p0 + (p1 - p0) * u, t0 + (t1 - t0) * u));
        }
    }
    None
}

fn draw_diag_card(ui: &mut egui::Ui, snap: &TelemetrySnapshot, diag_plot: &mut DiagnosticPlot) {
    let card_h = 180.0_f32;
    let card_w = ui.available_width().max(290.0);
    let (card_rect, _) = ui.allocate_exact_size(Vec2::new(card_w, card_h), Sense::hover());
    let p = ui.painter_at(card_rect);
    draw_bevel_panel(&p, card_rect, bg_card());
    let hdr = draw_module_header(&p, card_rect, "CH.02", "SCOPE");

    let tab1 = Rect::from_min_size(Pos2::new(hdr.right() - 149.0, hdr.top() + 2.0), Vec2::new(44.0, 16.0));
    let tab_gas = Rect::from_min_size(Pos2::new(hdr.right() - 102.0, hdr.top() + 2.0), Vec2::new(44.0, 16.0));
    let tab2 = Rect::from_min_size(Pos2::new(hdr.right() - 55.0, hdr.top() + 2.0), Vec2::new(51.0, 16.0));
    let r_gas = ui.interact(tab_gas, ui.id().with("tab_gas"), Sense::click());
    let r_pv = ui.interact(tab1, ui.id().with("tab_pv"), Sense::click());
    let r_wave = ui.interact(tab2, ui.id().with("tab_wave"), Sense::click());
    if r_pv.clicked() {
        *diag_plot = DiagnosticPlot::PvDiagram;
    }
    if r_wave.clicked() {
        *diag_plot = DiagnosticPlot::Waveform;
    }
    if r_gas.clicked() {
        *diag_plot = DiagnosticPlot::PortPressure;
    }
    if r_pv.hovered() || r_wave.hovered() || r_gas.hovered() {
        ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
    }
    let pv_on = *diag_plot == DiagnosticPlot::PvDiagram;
    let gas_on = *diag_plot == DiagnosticPlot::PortPressure;
    let wave_on = *diag_plot == DiagnosticPlot::Waveform;
    draw_hw_button(
        &p,
        tab1,
        "P-V",
        pv_on,
        r_pv.hovered(),
        Some(if pv_on { ACCENT_CYAN } else { Color32::from_rgb(24, 52, 68) }),
    );
    draw_hw_button(
        &p,
        tab_gas,
        "GAS",
        gas_on,
        r_gas.hovered(),
        Some(if gas_on { ACCENT_CYAN } else { Color32::from_rgb(24, 52, 68) }),
    );
    draw_hw_button(
        &p,
        tab2,
        "WAVE",
        wave_on,
        r_wave.hovered(),
        Some(if wave_on { ACCENT_CYAN } else { Color32::from_rgb(24, 52, 68) }),
    );

    let (mode_lbl, readout) = match *diag_plot {
        DiagnosticPlot::PortPressure => (
            "CYL 01 PORT PRESSURE (bar)",
            format!("VE {:.0}%", snap.ve_percent),
        ),
        DiagnosticPlot::PvDiagram | DiagnosticPlot::Waveform => (
            if pv_on { "CYL 01 P-V LOOP" } else { "EXHAUST MONOPOLE L/R" },
            format!("{:.1} bar | {:.0} K", snap.cylinders[0].pressure_bar, snap.cylinders[0].temp_k),
        ),
    };
    p.text(
        Pos2::new(card_rect.left() + 10.0, hdr.bottom() + 4.5),
        Align2::LEFT_TOP,
        mode_lbl,
        FontId::monospace(9.0),
        TEXT_MUTED,
    );
    p.text(
        Pos2::new(card_rect.right() - 10.0, hdr.bottom() + 4.5),
        Align2::RIGHT_TOP,
        readout,
        FontId::monospace(9.5),
        TEXT_PRIMARY,
    );

    let pad = Rect::from_min_max(
        Pos2::new(card_rect.left() + 30.0, card_rect.top() + 38.0),
        Pos2::new(card_rect.right() - 10.0, card_rect.bottom() - 12.0),
    );
    draw_inset_well(&p, pad, BG_WELL);

    // Subtle Tektronix center-axis reticle ticks
    let cx = pad.center().x;
    let cy = pad.center().y;
    let reticle_col = Stroke::new(0.7_f32, Color32::from_rgb(22, 32, 44));
    p.line_segment([Pos2::new(cx, pad.top() + 1.0), Pos2::new(cx, pad.bottom() - 1.0)], reticle_col);
    for i in 1..8 {
        let tx = pad.left() + (i as f32 / 8.0) * pad.width();
        p.line_segment([Pos2::new(tx, cy - 3.0), Pos2::new(tx, cy + 3.0)], reticle_col);
        let ty = pad.top() + (i as f32 / 8.0) * pad.height();
        p.line_segment([Pos2::new(cx - 3.0, ty), Pos2::new(cx + 3.0, ty)], reticle_col);
    }

    match *diag_plot {
        DiagnosticPlot::PvDiagram => {
            for &(pr_tick, lbl) in &[(50.0_f32, "50"), (100.0_f32, "100"), (150.0_f32, "150")] {
                let y = pad.bottom() - (pr_tick / PV_MAX_BAR) * pad.height();
                p.line_segment(
                    [Pos2::new(pad.left() + 1.0, y), Pos2::new(pad.right() - 1.0, y)],
                    Stroke::new(0.6_f32, Color32::from_rgb(16, 23, 31)),
                );
                p.text(Pos2::new(pad.left() - 4.0, y), Align2::RIGHT_CENTER, lbl, FontId::monospace(8.5), TEXT_MUTED);
            }

            let v_min = (CLEARANCE_VOL_M3 * 1e6) as f32 * 0.9;
            let v_max = ((CLEARANCE_VOL_M3 + DISP_VOL_M3) * 1e6) as f32 * 1.03;
            let map_pt = |v: f32, pr: f32| -> Pos2 {
                let nx = ((v - v_min) / (v_max - v_min)).clamp(0.0, 1.0);
                let ny = (pr / PV_MAX_BAR).clamp(0.0, 1.0);
                Pos2::new(pad.left() + nx * pad.width(), pad.bottom() - ny * pad.height())
            };
            let pts: Vec<Pos2> = snap.pv_trace.iter().map(|&(v, pr)| map_pt(v, pr)).collect();
            let plot = p.with_clip_rect(pad);

            // Shade the power loop: expansion stroke (0..180 deg) down to the compression stroke at the
            // same piston position, which is the mirrored crank angle (720 - theta)
            let mut fill = egui::Mesh::default();
            let fill_col = Color32::from_rgba_unmultiplied(68, 198, 242, 40);
            for i in 0..PV_POINTS / 4 {
                fill.colored_vertex(pts[i], fill_col);
                fill.colored_vertex(pts[PV_POINTS - 1 - i], fill_col);
                if i > 0 {
                    let k = 2 * i as u32;
                    fill.add_triangle(k - 2, k - 1, k);
                    fill.add_triangle(k - 1, k + 1, k);
                }
            }
            plot.add(egui::Shape::mesh(fill));

            // Separate segments: a joined polyline grows long miter spikes where the loop folds back at TDC/BDC
            for i in 0..PV_POINTS {
                plot.line_segment([pts[i], pts[(i + 1) % PV_POINTS]], Stroke::new(1.7_f32, ACCENT_CYAN));
            }
            let cur_v = ((CLEARANCE_VOL_M3 + snap.cylinders[0].piston_norm * DISP_VOL_M3) * 1e6) as f32;
            p.circle_filled(map_pt(cur_v, snap.cylinders[0].pressure_bar as f32), 3.2, ACCENT_AMBER);
        }
        DiagnosticPlot::PortPressure => {
            let y_at = |bar: f32| pad.bottom() - (bar / PORT_MAX_BAR).clamp(0.0, 1.0) * pad.height();
            let x_at = |deg: f32| pad.left() + deg / 720.0 * pad.width();
            for bar in [1.0_f32, 2.0, 3.0] {
                let col = if bar == 1.0 { Color32::from_rgb(44, 58, 74) } else { Color32::from_rgb(16, 23, 31) };
                p.line_segment(
                    [Pos2::new(pad.left() + 1.0, y_at(bar)), Pos2::new(pad.right() - 1.0, y_at(bar))],
                    Stroke::new(0.7_f32, col),
                );
                p.text(
                    Pos2::new(pad.left() - 4.0, y_at(bar)),
                    Align2::RIGHT_CENTER,
                    format!("{bar:.0}"),
                    FontId::monospace(8.5),
                    TEXT_MUTED,
                );
            }
            // When each valve is open: a wave only helps if it arrives inside its bar
            let plot = p.with_clip_rect(pad);
            for (opens, closes, col, lbl, row) in [
                (EXHAUST_OPENS_DEG, EXHAUST_CLOSES_DEG, ACCENT_AMBER, "EX OPEN", 0.0_f32),
                (INTAKE_OPENS_DEG, INTAKE_CLOSES_DEG, ACCENT_CYAN, "IN OPEN", 1.0),
            ] {
                let top = pad.top() + 3.0 + row * 11.0;
                let bar = Rect::from_min_max(
                    Pos2::new(x_at(opens as f32), top),
                    Pos2::new(x_at(closes as f32), top + 9.0),
                );
                plot.rect_filled(bar, 0.0, col.gamma_multiply(0.22));
                plot.text(bar.center(), Align2::CENTER_CENTER, lbl, FontId::monospace(7.5), col);
            }
            let deg_per_pt = 720.0 / PV_POINTS as f32;
            for i in 1..PV_POINTS {
                let (a, b) = (snap.port_trace[i - 1], snap.port_trace[i]);
                let (xa, xb) = (x_at((i as f32 - 0.5) * deg_per_pt), x_at((i as f32 + 0.5) * deg_per_pt));
                plot.line_segment(
                    [Pos2::new(xa, y_at(a.1)), Pos2::new(xb, y_at(b.1))],
                    Stroke::new(1.5_f32, ACCENT_AMBER),
                );
                plot.line_segment(
                    [Pos2::new(xa, y_at(a.0)), Pos2::new(xb, y_at(b.0))],
                    Stroke::new(1.7_f32, ACCENT_CYAN),
                );
            }
        }
        DiagnosticPlot::Waveform => {
            p.line_segment(
                [Pos2::new(pad.left() + 1.0, cy), Pos2::new(pad.right() - 1.0, cy)],
                Stroke::new(0.8_f32, Color32::from_rgb(24, 34, 46)),
            );
            let mut pts_l = Vec::with_capacity(SCOPE_LEN);
            let mut pts_r = Vec::with_capacity(SCOPE_LEN);
            let mut pts_a = Vec::with_capacity(SCOPE_LEN);
            let amp = pad.height() * 0.45;
            for i in 0..SCOPE_LEN {
                let x = pad.left() + (i as f32 / (SCOPE_LEN - 1) as f32) * pad.width();
                pts_l.push(Pos2::new(x, cy - snap.scope_left[i].clamp(-1.0, 1.0) * amp));
                pts_r.push(Pos2::new(x, cy - snap.scope_right[i].clamp(-1.0, 1.0) * amp));
                pts_a.push(Pos2::new(x, cy - snap.scope_audio[i].clamp(-1.0, 1.0) * amp));
            }
            p.add(egui::Shape::line(pts_l, Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(68, 198, 242, 90))));
            p.add(egui::Shape::line(pts_r, Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(238, 166, 52, 90))));
            p.add(egui::Shape::line(pts_a, Stroke::new(1.5_f32, ACCENT_GREEN)));
            p.text(Pos2::new(pad.left() + 6.0, pad.top() + 4.0), Align2::LEFT_TOP, "L", FontId::monospace(8.0), ACCENT_CYAN);
            p.text(Pos2::new(pad.left() + 18.0, pad.top() + 4.0), Align2::LEFT_TOP, "R", FontId::monospace(8.0), ACCENT_AMBER);
            p.text(Pos2::new(pad.left() + 30.0, pad.top() + 4.0), Align2::LEFT_TOP, "MIX", FontId::monospace(8.0), ACCENT_GREEN);
        }
    }
}

fn draw_vitals_strip(ui: &mut egui::Ui, snap: &TelemetrySnapshot, ctrl: &SharedControls) {
    let strip_w = ui.available_width().max(290.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(strip_w, 46.0), Sense::hover());
    let p = ui.painter_at(rect);
    draw_bevel_panel(&p, rect, bg_card());

    let cells = [
        ("BLOCK", format!("{:.0}°C", snap.coolant_temp_c), snap.coolant_temp_c > 112.0),
        ("EGT", format!("{:.0}°C", snap.egt_c), snap.egt_c > 1020.0),
        ("VALVE N2", format!("{:.0} b", ctrl.n2_pressure_bar), snap.valve_float_active),
        ("TRUMPET", format!("{:.0} mm", snap.trumpet_length_mm), false),
        ("HEALTH", format!("{:.0}%", snap.bore_health * 100.0), snap.bore_health < 0.80),
    ];
    let inner = rect.shrink2(Vec2::new(4.0, 4.0));
    let cw = inner.width() / cells.len() as f32;
    for (i, (lbl, val, warn)) in cells.iter().enumerate() {
        let cell_rect = Rect::from_min_max(
            Pos2::new(inner.left() + i as f32 * cw + 2.0, inner.top()),
            Pos2::new(inner.left() + (i + 1) as f32 * cw - 2.0, inner.bottom()),
        );
        draw_inset_well(&p, cell_rect, BG_WELL);
        p.text(
            Pos2::new(cell_rect.left() + 5.0, cell_rect.top() + 4.0),
            Align2::LEFT_TOP,
            *lbl,
            FontId::monospace(8.0),
            TEXT_MUTED,
        );
        let pip = Rect::from_min_size(Pos2::new(cell_rect.right() - 7.0, cell_rect.top() + 4.5), Vec2::new(3.5, 3.5));
        p.rect_filled(
            pip,
            Rounding::ZERO,
            if *warn { ACCENT_RED } else { Color32::from_rgb(24, 34, 46) },
        );
        p.text(
            Pos2::new(cell_rect.center().x, cell_rect.bottom() - 5.0),
            Align2::CENTER_BOTTOM,
            val,
            FontId::monospace(11.0),
            if *warn { ACCENT_RED } else { TEXT_PRIMARY },
        );
    }
}

fn draw_rig_mode_strip(ui: &mut egui::Ui, snap: &TelemetrySnapshot, ctrl: &mut SharedControls) {
    let strip_w = ui.available_width().max(290.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(strip_w, 30.0), Sense::hover());
    let p = ui.painter_at(rect);
    draw_bevel_panel(&p, rect, bg_card());

    let cy = rect.center().y;
    p.rect_filled(
        Rect::from_min_size(Pos2::new(rect.left() + 8.0, cy - 5.0), Vec2::new(2.0, 10.0)),
        Rounding::ZERO,
        ACCENT_AMBER,
    );
    p.text(
        Pos2::new(rect.left() + 15.0, cy),
        Align2::LEFT_CENTER,
        "RIG MODE",
        FontId::monospace(9.5),
        TEXT_MUTED,
    );

    let lap_rect = Rect::from_center_size(Pos2::new(rect.right() - 176.0, cy), Vec2::new(64.0, 20.0));
    let lap_resp = ui.interact(lap_rect, ui.id().with("monza_auto_lap"), Sense::click());
    let lap_on = ctrl.bench_mode == BenchMode::MonzaHotlapAuto;
    if lap_resp.clicked() {
        if lap_on {
            ctrl.bench_mode = BenchMode::FreeRev;
        } else {
            if !snap.is_running {
                ctrl.request_quick_start();
            }
            ctrl.bench_mode = BenchMode::MonzaHotlapAuto;
            ctrl.requested_gear = match_gear_for_speed(snap.speed_kmh);
            ctrl.track_drag_enabled = true;
        }
    }
    if lap_resp.hovered() {
        ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
    }
    draw_hw_button(
        &p,
        lap_rect,
        "MONZA",
        lap_on,
        lap_resp.hovered(),
        Some(if lap_on { ACCENT_AMBER } else { Color32::from_rgb(70, 50, 20) }),
    );

    let bench_rect = Rect::from_center_size(Pos2::new(rect.right() - 108.0, cy), Vec2::new(64.0, 20.0));
    let track_rect = Rect::from_center_size(Pos2::new(rect.right() - 40.0, cy), Vec2::new(64.0, 20.0));
    let bench_resp = ui.interact(bench_rect, ui.id().with("load_on_bench"), Sense::click());
    let track_resp = ui.interact(track_rect, ui.id().with("load_on_track"), Sense::click());
    if bench_resp.clicked() {
        ctrl.track_drag_enabled = false;
    }
    if track_resp.clicked() {
        ctrl.track_drag_enabled = true;
    }
    if bench_resp.hovered() || track_resp.hovered() {
        ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
    }

    let bench_on = !ctrl.track_drag_enabled;
    let track_on = ctrl.track_drag_enabled;
    draw_hw_button(
        &p,
        bench_rect,
        "BENCH",
        bench_on,
        bench_resp.hovered(),
        Some(if bench_on { ACCENT_GREEN } else { Color32::from_rgb(24, 62, 42) }),
    );
    draw_hw_button(
        &p,
        track_rect,
        "TRACK",
        track_on,
        track_resp.hovered(),
        Some(if track_on { ACCENT_CYAN } else { Color32::from_rgb(24, 52, 68) }),
    );
}

fn draw_audio_strip(ui: &mut egui::Ui, ctrl: &mut SharedControls) {
    let strip_w = ui.available_width().max(290.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(strip_w, 30.0), Sense::hover());
    let p = ui.painter_at(rect);
    draw_bevel_panel(&p, rect, bg_card());

    let cy = rect.center().y;
    p.rect_filled(
        Rect::from_min_size(Pos2::new(rect.left() + 8.0, cy - 5.0), Vec2::new(2.0, 10.0)),
        Rounding::ZERO,
        ACCENT_CYAN,
    );
    p.text(
        Pos2::new(rect.left() + 15.0, cy),
        Align2::LEFT_CENTER,
        "AUDIO",
        FontId::monospace(9.5),
        TEXT_MUTED,
    );

    let mute_rect = Rect::from_center_size(Pos2::new(rect.right() - 154.0, cy), Vec2::new(46.0, 20.0));
    let mute_resp = ui.interact(mute_rect, ui.id().with("audio_mute_btn"), Sense::click());
    if mute_resp.clicked() {
        ctrl.muted = !ctrl.muted;
    }
    if mute_resp.hovered() {
        ui.ctx().set_cursor_icon(CursorIcon::PointingHand);
    }
    draw_hw_button(
        &p,
        mute_rect,
        if ctrl.muted { "MUTE" } else { "LIVE" },
        ctrl.muted,
        mute_resp.hovered(),
        Some(if ctrl.muted { ACCENT_RED } else { ACCENT_GREEN }),
    );

    let vol_well = Rect::from_min_max(
        Pos2::new(rect.right() - 126.0, cy - 7.0),
        Pos2::new(rect.right() - 42.0, cy + 7.0),
    );
    let vol_resp = ui.interact(
        vol_well.expand2(Vec2::new(2.0, 4.0)),
        ui.id().with("audio_vol_bar"),
        Sense::click_and_drag(),
    );
    if vol_resp.clicked() || vol_resp.dragged() {
        if let Some(pos) = ui.ctx().input(|i| i.pointer.interact_pos()) {
            let norm = ((pos.x - vol_well.left()) / vol_well.width()).clamp(0.0, 1.0);
            ctrl.master_volume = norm;
            if ctrl.muted && norm > 0.01 {
                ctrl.muted = false;
            }
        }
    }
    if vol_resp.hovered() || vol_resp.dragged() {
        ui.ctx().set_cursor_icon(CursorIcon::ResizeHorizontal);
    }

    draw_inset_well(&p, vol_well, BG_WELL);
    let inner = vol_well.shrink(2.0);
    let bars = 10usize;
    let step_w = inner.width() / bars as f32;
    let lit = if ctrl.muted {
        0
    } else {
        (ctrl.master_volume * bars as f32).round() as usize
    };
    for b in 0..bars {
        let bx0 = inner.left() + b as f32 * step_w + 0.8;
        let bx1 = inner.left() + (b + 1) as f32 * step_w - 0.8;
        let br = Rect::from_min_max(Pos2::new(bx0, inner.top()), Pos2::new(bx1, inner.bottom()));
        let col = if b >= lit {
            Color32::from_rgb(13, 18, 25)
        } else if b >= 8 {
            ACCENT_AMBER
        } else {
            ACCENT_GREEN
        };
        p.rect_filled(br, Rounding::ZERO, col);
    }

    let vol_txt = if ctrl.muted {
        "MUTE".to_string()
    } else {
        format!("{:3.0}%", ctrl.master_volume * 100.0)
    };
    p.text(
        Pos2::new(rect.right() - 8.0, cy),
        Align2::RIGHT_CENTER,
        vol_txt,
        FontId::monospace(9.5),
        if ctrl.muted { ACCENT_RED } else { TEXT_PRIMARY },
    );
}

fn compute_dyno_peaks(snap: &TelemetrySnapshot) -> (f32, f32, f32, f32) {
    let mut pb = 0.0f32;
    let mut pb_r = 0.0f32;
    let mut pt = 0.0f32;
    let mut pt_r = 0.0f32;
    for d in &snap.dyno_curve {
        if d.recorded {
            if d.power_bhp > pb {
                pb = d.power_bhp;
                pb_r = d.rpm;
            }
            if d.torque_nm > pt {
                pt = d.torque_nm;
                pt_r = d.rpm;
            }
        }
    }
    (pb, pb_r, pt, pt_r)
}

fn gas_color(cyl: &crate::sim::CylinderSnapshot) -> Color32 {
    if cyl.spark_firing || cyl.combustion_intensity > 0.85 {
        return Color32::from_rgba_unmultiplied(255, 224, 120, 210);
    }
    match cyl.phase {
        StrokePhase::Intake => Color32::from_rgba_unmultiplied(72, 170, 235, (65.0 + cyl.pressure_bar as f32 * 45.0).clamp(55.0, 150.0) as u8),
        StrokePhase::Compression => {
            let pf = (cyl.pressure_bar as f32 / 35.0).clamp(0.0, 1.0);
            Color32::from_rgba_unmultiplied((80.0 + pf * 165.0) as u8, (150.0 - pf * 20.0) as u8, (215.0 - pf * 165.0) as u8, 170)
        }
        StrokePhase::Power => {
            let i = cyl.combustion_intensity as f32;
            Color32::from_rgba_unmultiplied(250, (95.0 + i * 140.0) as u8, (30.0 + i * 105.0) as u8, (130.0 + i * 95.0) as u8)
        }
        StrokePhase::Exhaust => Color32::from_rgba_unmultiplied(210, 65, 48, 110),
    }
}

fn header_glow_color(egt_c: f64) -> Color32 {
    let t = ((egt_c - 320.0) / 650.0).clamp(0.0, 1.0) as f32;
    Color32::from_rgb(
        (58.0 + t * 188.0) as u8,
        (62.0 + t * 88.0) as u8,
        (70.0 - t * 44.0) as u8,
    )
}
