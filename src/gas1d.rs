//! One-dimensional unsteady compressible gas dynamics for the intake and exhaust pipes.
//!
//! Every pipe is split into short cells and the Euler equations (mass, momentum, energy) are solved
//! between them, so pressure waves really do travel, reflect off open and closed ends, steepen and
//! interact. Intake ramming and exhaust scavenging come out of that; nothing here is tuned to an RPM.
//!
//! Scheme: finite volume, 2nd-order MUSCL-Hancock reconstruction with an HLLC flux, quasi-1D area
//! changes, wall friction and wall heat transfer. All pipes live in one set of flat `f32` arrays so
//! the whole network is stepped by a single vectorised loop. Pipe ends are supplied by the caller
//! (valves, throttles, junctions, open ends) through the characteristic relations below.

use crate::sim::{gas_gamma, h_spec, orifice_flow_cda, temp_from_h_spec, CV_A, CV_B, R_AIR};

/// Total cells in the network, including one inert spacer cell after each pipe
pub const NET_CELLS: usize = 376;
const NET_FACES: usize = NET_CELLS + 1;

const T_MIN: f32 = 150.0;
const T_MAX: f32 = 3400.0;
const RHO_MIN: f32 = 0.01;
/// Fanning friction factor for turbulent flow in a smooth-ish F1 duct
const FANNING_F: f32 = 0.005;
/// Stanton number for heat transfer to the pipe wall: the smooth-pipe value (~0.003-0.004) raised to
/// account for how much strongly pulsating engine flow stirs the boundary layer
const STANTON: f32 = 0.009;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum End {
    Left,
    Right,
}

#[derive(Clone, Copy, Default)]
pub struct Pipe {
    start: usize,
    len: usize,
}

/// Gas state just inside a pipe end. `u_out` is positive when gas is leaving the pipe.
#[derive(Clone, Copy)]
pub struct EndState {
    pub rho: f64,
    pub u_out: f64,
    pub p: f64,
    pub t: f64,
    pub c: f64,
    pub area: f64,
}

impl EndState {
    /// Pressure this end would rise (or fall) to if its flow were brought to rest
    #[inline]
    pub fn stopped_pressure(&self) -> f64 {
        (self.p + self.rho * self.c * self.u_out).max(1_000.0)
    }
}

/// Solver passes for a flow-controlling restriction, and for an end that is simply open
pub const VALVE_PASSES: usize = 3;
pub const OPEN_PASSES: usize = 1;

/// Steady volume of gas on the far side of a valve or open end
#[derive(Clone, Copy)]
pub struct Reservoir {
    pub p: f64,
    pub t: f64,
}

/// Solution at a pipe end: mass flow out of the pipe (kg/s), face pressure and density, and the
/// stagnation enthalpy carried across
#[derive(Clone, Copy, Default)]
pub struct EndFlow {
    pub m_out: f64,
    pub p_face: f64,
    pub rho: f64,
    pub h: f64,
}

pub struct PipeNet {
    // Conserved variables per unit volume
    rho: [f32; NET_CELLS],
    mom: [f32; NET_CELLS],
    ene: [f32; NET_CELLS],
    // Primitive variables derived from them
    vel: [f32; NET_CELLS],
    prs: [f32; NET_CELLS],
    tmp: [f32; NET_CELLS],
    snd: [f32; NET_CELLS],
    inv_rho: [f32; NET_CELLS],
    // Geometry
    inv_dx: [f32; NET_CELLS],
    face_area: [f32; NET_FACES],
    /// 1 / cell area in real cells, 0 in spacers (which therefore never change)
    inv_area: [f32; NET_CELLS],
    /// 1 where a cell has a neighbour on both sides (slopes are only built there)
    inner: [f32; NET_CELLS],
    four_over_d: [f32; NET_CELLS],
    t_wall: [f32; NET_CELLS],
    // Flux per unit area through the left face of each cell
    f_rho: [f32; NET_FACES],
    f_mom: [f32; NET_FACES],
    f_ene: [f32; NET_FACES],
    used: usize,
}

#[inline(always)]
fn fmin(a: f32, b: f32) -> f32 {
    if a < b { a } else { b }
}

#[inline(always)]
fn fmax(a: f32, b: f32) -> f32 {
    if a > b { a } else { b }
}

/// Monotonised-central limited slope
#[inline(always)]
fn limited_slope(l: f32, m: f32, r: f32) -> f32 {
    let a = m - l;
    let b = r - m;
    let mag = fmin(0.5 * (a + b).abs(), 2.0 * fmin(a.abs(), b.abs()));
    let s = if a + b >= 0.0 { mag } else { -mag };
    if a * b > 0.0 { s } else { 0.0 }
}

impl PipeNet {
    pub fn new() -> Self {
        let (p, t) = (101_325.0_f32, 298.15_f32);
        let r = R_AIR as f32;
        let rho = p / (r * t);
        let e = rho * (CV_A as f32 * t + 0.5 * CV_B as f32 * t * t);
        Self {
            rho: [rho; NET_CELLS],
            mom: [0.0; NET_CELLS],
            ene: [e; NET_CELLS],
            vel: [0.0; NET_CELLS],
            prs: [p; NET_CELLS],
            tmp: [t; NET_CELLS],
            snd: [346.0; NET_CELLS],
            inv_dx: [50.0; NET_CELLS],
            face_area: [0.002; NET_FACES],
            inv_area: [0.0; NET_CELLS],
            inv_rho: [1.0 / rho; NET_CELLS],
            inner: [0.0; NET_CELLS],
            four_over_d: [0.0; NET_CELLS],
            t_wall: [t; NET_CELLS],
            f_rho: [0.0; NET_FACES],
            f_mom: [0.0; NET_FACES],
            f_ene: [0.0; NET_FACES],
            used: 0,
        }
    }

    /// Add a pipe of `cells` cells whose area varies along its length (`area_at` takes 0..=1)
    pub fn add_pipe(&mut self, length_m: f64, cells: usize, area_at: impl Fn(f64) -> f64) -> Pipe {
        let pipe = Pipe { start: self.used, len: cells };
        self.used += cells + 1;
        assert!(self.used <= NET_CELLS, "NET_CELLS is too small for the pipe network");
        for k in 0..=cells {
            self.face_area[pipe.start + k] = area_at(k as f64 / cells as f64) as f32;
        }
        for k in 0..cells {
            let i = pipe.start + k;
            let a_mid = area_at((k as f64 + 0.5) / cells as f64);
            self.inv_area[i] = 2.0 / (self.face_area[i] + self.face_area[i + 1]);
            self.inner[i] = if k > 0 && k + 1 < cells { 1.0 } else { 0.0 };
            self.four_over_d[i] = (4.0 / (4.0 * a_mid / std::f64::consts::PI).sqrt()) as f32;
        }
        self.set_length(pipe, length_m);
        pipe
    }

    /// Stretch or shrink a pipe (telescopic trumpets). Gas state is kept, air enters at the open end.
    pub fn set_length(&mut self, pipe: Pipe, length_m: f64) {
        let inv = (pipe.len as f64 / length_m) as f32;
        self.inv_dx[pipe.start..pipe.start + pipe.len].fill(inv);
    }

    pub fn set_wall_temp(&mut self, pipe: Pipe, t_wall: f64) {
        self.t_wall[pipe.start..pipe.start + pipe.len].fill(t_wall as f32);
    }

    /// Fill a pipe with still gas
    pub fn fill(&mut self, pipe: Pipe, p: f64, t: f64) {
        let rho = p / (R_AIR * t);
        let e = rho * (CV_A * t + 0.5 * CV_B * t * t);
        for i in pipe.start..pipe.start + pipe.len {
            self.rho[i] = rho as f32;
            self.inv_rho[i] = (1.0 / rho) as f32;
            self.mom[i] = 0.0;
            self.ene[i] = e as f32;
            self.vel[i] = 0.0;
            self.prs[i] = p as f32;
            self.tmp[i] = t as f32;
            self.snd[i] = (gas_gamma(t) * R_AIR * t).sqrt() as f32;
        }
    }

    #[inline]
    fn cell(&self, pipe: Pipe, end: End) -> usize {
        match end {
            End::Left => pipe.start,
            End::Right => pipe.start + pipe.len - 1,
        }
    }

    #[inline]
    pub fn end_state(&self, pipe: Pipe, end: End) -> EndState {
        let i = self.cell(pipe, end);
        let (sign, face) = match end {
            End::Left => (-1.0, i),
            End::Right => (1.0, i + 1),
        };
        EndState {
            rho: self.rho[i] as f64,
            u_out: sign * self.vel[i] as f64,
            p: self.prs[i] as f64,
            t: self.tmp[i] as f64,
            c: self.snd[i] as f64,
            area: self.face_area[face] as f64,
        }
    }

    /// Release heat (J) into a pipe's first few cells (late burning of leftover fuel)
    pub fn add_heat(&mut self, pipe: Pipe, joules: f64) {
        const CELLS: usize = 4;
        let i0 = pipe.start;
        let vol = (self.face_area[i0] / self.inv_dx[i0]) as f64 * CELLS as f64;
        for e in &mut self.ene[i0..i0 + CELLS] {
            *e += (joules / vol) as f32;
        }
    }

    /// Temperature (K) and mass flux (kg/s per m^2, either direction) halfway along a pipe
    #[inline]
    pub fn midpoint_flow(&self, pipe: Pipe) -> (f64, f64) {
        let i = pipe.start + pipe.len / 2;
        (self.tmp[i] as f64, self.mom[i].abs() as f64)
    }

    /// Heat the gas is giving the pipe wall, averaged along the pipe (W per m^2 of wall)
    pub fn wall_heat_flux(&self, pipe: Pipe) -> f64 {
        let cp = 1.15 * (CV_A + R_AIR) as f32;
        let q: f32 = (pipe.start..pipe.start + pipe.len)
            .map(|i| STANTON * cp * self.mom[i].abs() * (self.tmp[i] - self.t_wall[i]))
            .sum();
        q as f64 / pipe.len as f64
    }

    #[cfg(test)]
    pub fn mean_pressure(&self, pipe: Pipe) -> f64 {
        let cells = &self.prs[pipe.start..pipe.start + pipe.len];
        cells.iter().map(|&p| p as f64).sum::<f64>() / pipe.len as f64
    }

    /// Impose the flow at a pipe end. Must be called for every end between `compute_fluxes` and `advance`.
    #[inline]
    pub fn set_end_flow(&mut self, pipe: Pipe, end: End, flow: &EndFlow) {
        let i = self.cell(pipe, end);
        let (sign, face) = match end {
            End::Left => (-1.0, i),
            End::Right => (1.0, i + 1),
        };
        let area = self.face_area[face] as f64;
        let g_out = flow.m_out / area;
        self.f_rho[face] = (sign * g_out) as f32;
        self.f_mom[face] = (flow.p_face + g_out * g_out / flow.rho.max(0.02)) as f32;
        self.f_ene[face] = (sign * g_out * flow.h) as f32;
    }

    /// Interior face fluxes for a step of `dt` seconds
    #[inline]
    pub fn compute_fluxes(&mut self, dt: f64) {
        #[cfg(target_arch = "x86_64")]
        if std::is_x86_feature_detected!("avx2") && std::is_x86_feature_detected!("fma") {
            // SAFETY: the required CPU features were just checked
            unsafe { self.compute_fluxes_avx2(dt as f32) };
            return;
        }
        self.compute_fluxes_impl(dt as f32);
    }

    /// Update every cell from the face fluxes
    #[inline]
    pub fn advance(&mut self, dt: f64) {
        #[cfg(target_arch = "x86_64")]
        if std::is_x86_feature_detected!("avx2") && std::is_x86_feature_detected!("fma") {
            // SAFETY: the required CPU features were just checked
            unsafe { self.advance_avx2(dt as f32) };
            return;
        }
        self.advance_impl(dt as f32);
    }

    #[cfg(target_arch = "x86_64")]
    #[target_feature(enable = "avx2,fma")]
    unsafe fn compute_fluxes_avx2(&mut self, dt: f32) {
        self.compute_fluxes_impl(dt);
    }

    #[cfg(target_arch = "x86_64")]
    #[target_feature(enable = "avx2,fma")]
    unsafe fn advance_avx2(&mut self, dt: f32) {
        self.advance_impl(dt);
    }

    #[inline(always)]
    fn compute_fluxes_impl(&mut self, dt: f32) {
        const N: usize = NET_CELLS;
        let (inv_r_air, cv_a, cv_b) = (1.0 / R_AIR as f32, CV_A as f32, CV_B as f32);
        // Left (`_m`) and right (`_p`) edge states of every cell, half a step ahead in time
        let mut rho_m = [0.0_f32; N];
        let mut rho_p = [0.0_f32; N];
        let mut vel_m = [0.0_f32; N];
        let mut vel_p = [0.0_f32; N];
        let mut prs_m = [0.0_f32; N];
        let mut prs_p = [0.0_f32; N];
        {
            let (rho, vel, prs) = (&self.rho, &self.vel, &self.prs);
            for i in 1..N - 1 {
                let mask = self.inner[i];
                let dr = mask * limited_slope(rho[i - 1], rho[i], rho[i + 1]);
                let dv = mask * limited_slope(vel[i - 1], vel[i], vel[i + 1]);
                let dp = mask * limited_slope(prs[i - 1], prs[i], prs[i + 1]);
                let (r, v, p, c) = (rho[i], vel[i], prs[i], self.snd[i]);
                let k = 0.5 * dt * self.inv_dx[i];
                let r_h = r - k * (v * dr + r * dv);
                let v_h = v - k * (v * dv + dp * self.inv_rho[i]);
                let p_h = p - k * (v * dp + r * c * c * dv);
                rho_m[i] = fmax(r_h - 0.5 * dr, RHO_MIN);
                rho_p[i] = fmax(r_h + 0.5 * dr, RHO_MIN);
                vel_m[i] = v_h - 0.5 * dv;
                vel_p[i] = v_h + 0.5 * dv;
                prs_m[i] = fmax(p_h - 0.5 * dp, 500.0);
                prs_p[i] = fmax(p_h + 0.5 * dp, 500.0);
            }
            rho_m[0] = rho[0];
            rho_p[0] = rho[0];
            vel_m[0] = vel[0];
            vel_p[0] = vel[0];
            prs_m[0] = prs[0];
            prs_p[0] = prs[0];
            rho_m[N - 1] = rho[N - 1];
            rho_p[N - 1] = rho[N - 1];
            vel_m[N - 1] = vel[N - 1];
            vel_p[N - 1] = vel[N - 1];
            prs_m[N - 1] = prs[N - 1];
            prs_p[N - 1] = prs[N - 1];
        }

        // HLLC flux through face j, between cells j-1 and j
        for j in 1..N {
            let (rl, ul, pl, cl) = (rho_p[j - 1], vel_p[j - 1], prs_p[j - 1], self.snd[j - 1]);
            let (rr, ur, pr, cr) = (rho_m[j], vel_m[j], prs_m[j], self.snd[j]);
            let sl = fmin(ul - cl, ur - cr);
            let sr = fmax(ul + cl, ur + cr);
            let ml = rl * (sl - ul);
            let mr = rr * (sr - ur);
            let s_star = (pr - pl + ml * ul - mr * ur) / (ml - mr);

            let from_left = s_star >= 0.0;
            let r = if from_left { rl } else { rr };
            let u = if from_left { ul } else { ur };
            let p = if from_left { pl } else { pr };
            let s = if from_left { sl } else { sr };
            let s_clip = if from_left { fmin(sl, 0.0) } else { fmax(sr, 0.0) };
            // One division yields 1/r, 1/(s - u) and 1/(s - s_star)
            let (d_u, d_star) = (s - u, s - s_star);
            let inv_all = 1.0 / (r * d_u * d_star);
            let t = p * (d_u * d_star * inv_all) * inv_r_air;
            let e = r * (t * (cv_a + 0.5 * cv_b * t) + 0.5 * u * u);

            let ratio = d_u * (r * d_u * inv_all);
            let r_star = r * ratio;
            let e_star = ratio * (e + (s_star - u) * (r * s_star + p * (r * d_star * inv_all)));
            self.f_rho[j] = r * u + s_clip * (r_star - r);
            self.f_mom[j] = r * u * u + p + s_clip * (r_star * s_star - r * u);
            self.f_ene[j] = u * (e + p) + s_clip * (e_star - e);
        }
    }

    #[inline(always)]
    fn advance_impl(&mut self, dt: f32) {
        let (r_air, cv_a, cv_b) = (R_AIR as f32, CV_A as f32, CV_B as f32);
        for i in 0..NET_CELLS {
            let (al, ar) = (self.face_area[i], self.face_area[i + 1]);
            let k = dt * self.inv_dx[i] * self.inv_area[i];
            let p0 = self.prs[i];
            let mut r = self.rho[i] - k * (ar * self.f_rho[i + 1] - al * self.f_rho[i]);
            let mut m = self.mom[i]
                - k * (ar * (self.f_mom[i + 1] - p0) - al * (self.f_mom[i] - p0));
            let mut e = self.ene[i] - k * (ar * self.f_ene[i + 1] - al * self.f_ene[i]);
            r = fmax(r, RHO_MIN);

            // Wall friction and heat transfer (the Reynolds analogy ties one to the other)
            let inv_r = 1.0 / r;
            let wall = dt * self.four_over_d[i] * (m * inv_r).abs();
            m *= fmax(1.0 - 0.5 * FANNING_F * wall, 0.0);
            let cp = 1.15 * (cv_a + r_air);
            e += STANTON * wall * r * cp * (self.t_wall[i] - self.tmp[i]);

            // Recover primitives with the same temperature-dependent cv as the cylinders
            let v = m * inv_r;
            let u_int = e * inv_r - 0.5 * v * v;
            let root = fmax(cv_a * cv_a + 2.0 * cv_b * u_int, 1.0).sqrt();
            let t_raw = (root - cv_a) * (1.0 / cv_b);
            let t = fmin(fmax(t_raw, T_MIN), T_MAX);
            let c = ((1.0 + r_air / root) * r_air * t).sqrt();

            // No signal may cross a whole cell in one step. Cells are sized so this never acts in normal
            // running; it stops a freak pulse from destabilising the pipe.
            let v_lim = fmax(0.95 / (dt * self.inv_dx[i]) - c, 0.0);
            let v_ok = fmin(fmax(v, -v_lim), v_lim);
            e = if t_raw == t && v_ok == v { e } else { r * (t * (cv_a + 0.5 * cv_b * t) + 0.5 * v_ok * v_ok) };

            self.rho[i] = r;
            self.inv_rho[i] = inv_r;
            self.mom[i] = r * v_ok;
            self.ene[i] = e;
            self.vel[i] = v_ok;
            self.tmp[i] = t;
            self.prs[i] = r * r_air * t;
            self.snd[i] = c;
        }
    }
}

/// Mass flow through a restriction (valve, throttle, open end) between two places whose pressures
/// respond to the flow they pass. Returns (mass flow kg/s, upstream face Pa, downstream face Pa).
///
/// Each pipe end moves along its characteristic: the upstream face sags by `z_up * m`, the downstream
/// one rises as entering gas pushes the pipe's gas away (`push` Pa^2 per kg/s). Reservoirs pass 0 for both.
/// `k_recover` is the upstream dynamic head. The orifice law supplies choking and compressibility, and
/// solving the resulting quadratic for `m` keeps the coupling stable at any time step. One pass treats
/// the gas as incompressible, which is plenty for wide-open ends; valves and throttles need `VALVE_PASSES`.
#[inline]
fn solve_restriction(
    p_up: f64,
    t_up: f64,
    z_up: f64,
    k_recover: f64,
    p_dn: f64,
    push: f64,
    cda: f64,
    m_max: f64,
    passes: usize,
) -> (f64, f64, f64) {
    let drive = p_up - p_dn;
    if cda <= 1e-10 || drive <= 0.0 {
        return (0.0, p_up, p_dn);
    }
    let mut k = R_AIR * t_up / (2.0 * p_up * cda * cda);
    let (mut m, mut p_up_face, mut p_dn_face) = (0.0, p_up, p_dn);
    for pass in 0..passes {
        if pass > 0 {
            let p_up_total = p_up_face + k_recover * m * m;
            let dp = (p_up_total - p_dn_face).max(1.0);
            let g = orifice_flow_cda(p_up_total, t_up, p_up_total - dp, cda);
            k = dp / (g * g).max(1e-16);
        }
        let z = z_up + push / p_dn_face;
        let k_net = (k - k_recover).max(0.0);
        m = (2.0 * drive / (z + (z * z + 4.0 * k_net * drive).sqrt())).min(m_max);
        p_up_face = (p_up - z_up * m).max(500.0);
        // Exact root of p = p_dn + push * m / p for the face pressure at this flow
        p_dn_face = 0.5 * (p_dn + (p_dn * p_dn + 4.0 * push * m).sqrt());
    }
    (m, p_up_face, p_dn_face)
}

/// Pressure needed to squeeze flow `m` at temperature `t` into a pipe no faster than the speed of sound
#[inline]
fn choked_entry_pressure(m: f64, t: f64, area: f64) -> f64 {
    m / area * (R_AIR * t / gas_gamma(t)).sqrt()
}

/// Pipe end opening into a reservoir through an effective area `cda_out` (leaving the pipe) or `cda_in`
#[inline]
pub fn end_to_reservoir(end: &EndState, res: &Reservoir, cda_out: f64, cda_in: f64, passes: usize) -> EndFlow {
    let p_stop = end.stopped_pressure();
    if p_stop >= res.p {
        let k_rec = 0.5 / (end.rho * end.area * end.area);
        let m_max = end.rho * end.c * end.area;
        let (m, p_face, _) =
            solve_restriction(p_stop, end.t, end.c / end.area, k_rec, res.p, 0.0, cda_out, m_max, passes);
        let u = m / (end.rho * end.area);
        EndFlow { m_out: m, p_face, rho: end.rho, h: h_spec(end.t) + 0.5 * u * u }
    } else {
        let push = end.rho * end.c * R_AIR * res.t / end.area;
        let (m, _, p_face) =
            solve_restriction(res.p, res.t, 0.0, 0.0, p_stop, push, cda_in, f64::INFINITY, passes);
        let p_face = p_face.max(choked_entry_pressure(m, res.t, end.area));
        EndFlow { m_out: -m, p_face, rho: p_face / (R_AIR * res.t), h: h_spec(res.t) }
    }
}

/// Two pipe ends joined through a restriction (the throttle). Returns the flows for `a` and `b`.
#[inline]
pub fn end_to_end(a: &EndState, b: &EndState, cda: f64, passes: usize) -> (EndFlow, EndFlow) {
    let (pa, pb) = (a.stopped_pressure(), b.stopped_pressure());
    let a_feeds = pa >= pb;
    let (up, dn, p_up, p_dn) = if a_feeds { (a, b, pa, pb) } else { (b, a, pb, pa) };
    let k_rec = 0.5 / (up.rho * up.area * up.area);
    let push = dn.rho * dn.c * R_AIR * up.t / dn.area;
    let m_max = up.rho * up.c * up.area;
    let (m, p_up_face, p_dn_face) =
        solve_restriction(p_up, up.t, up.c / up.area, k_rec, p_dn, push, cda, m_max, passes);
    let p_dn_face = p_dn_face.max(choked_entry_pressure(m, up.t, dn.area));
    let u = m / (up.rho * up.area);
    let h = h_spec(up.t) + 0.5 * u * u;
    let f_up = EndFlow { m_out: m, p_face: p_up_face, rho: up.rho, h };
    let f_dn = EndFlow { m_out: -m, p_face: p_dn_face, rho: p_dn_face / (R_AIR * up.t), h };
    if a_feeds { (f_up, f_dn) } else { (f_dn, f_up) }
}

/// Closed end: a solid wall
#[inline]
pub fn wall(end: &EndState) -> EndFlow {
    EndFlow { m_out: 0.0, p_face: end.stopped_pressure(), rho: end.rho, h: 0.0 }
}

/// Constant-pressure junction of several pipes (the 5-into-1 collector). Conserves mass and energy.
#[inline]
pub fn junction<const K: usize>(ends: &[EndState; K]) -> [EndFlow; K] {
    let (mut num, mut den) = (0.0, 0.0);
    for e in ends {
        let y = e.area / (e.rho * e.c);
        num += y * e.stopped_pressure();
        den += y;
    }
    let p_j = num / den;
    let mut out = [EndFlow::default(); K];
    let (mut m_in, mut h_in, mut leaving) = (0.0, 0.0, 0.0);
    for (e, f) in ends.iter().zip(out.iter_mut()) {
        let u = ((e.stopped_pressure() - p_j) / (e.rho * e.c)).clamp(-e.c, e.c);
        f.m_out = e.rho * u * e.area;
        f.p_face = p_j;
        f.rho = e.rho;
        if u > 0.0 {
            f.h = h_spec(e.t) + 0.5 * u * u;
            m_in += f.m_out;
            h_in += f.m_out * f.h;
        } else {
            leaving += -u * e.area;
        }
    }
    let h_mix = if m_in > 0.0 { h_in / m_in } else { h_spec(ends[0].t) };
    let rho_mix = p_j / (R_AIR * temp_from_h_spec(h_mix));
    // Share what arrived between the receiving pipes by volume flow
    for (e, f) in ends.iter().zip(out.iter_mut()) {
        if f.m_out <= 0.0 {
            let q = -f.m_out / e.rho;
            f.h = h_mix;
            f.rho = rho_mix;
            f.m_out = if leaving > 0.0 { -m_in * q / leaving } else { 0.0 };
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const P0: f64 = 101_325.0;
    const T0: f64 = 298.15;

    fn total(net: &PipeNet, pipe: Pipe, field: &[f32]) -> f64 {
        (pipe.start..pipe.start + pipe.len)
            .map(|i| {
                let area = 0.5 * (net.face_area[i] + net.face_area[i + 1]) as f64;
                field[i] as f64 * area / net.inv_dx[i] as f64
            })
            .sum()
    }

    fn step_closed(net: &mut PipeNet, pipe: Pipe, dt: f64) {
        net.compute_fluxes(dt);
        for end in [End::Left, End::Right] {
            let flow = wall(&net.end_state(pipe, end));
            net.set_end_flow(pipe, end, &flow);
        }
        net.advance(dt);
    }

    #[test]
    fn still_gas_stays_still_in_a_tapered_pipe() {
        let mut net = PipeNet::new();
        let pipe = net.add_pipe(0.3, 20, |x| 0.002 + 0.003 * x * x);
        for _ in 0..20_000 {
            step_closed(&mut net, pipe, 1.0 / 96_000.0);
        }
        for i in 0..20 {
            assert!(net.vel[i].abs() < 0.05, "Spurious flow of {} m/s", net.vel[i]);
            assert!((net.prs[i] as f64 - P0).abs() < 60.0);
        }
    }

    #[test]
    fn shock_tube_matches_the_exact_solution() {
        // Cold air at 3 bar bursting into 1 bar: exact Riemann solution for gamma = 1.4
        let mut net = PipeNet::new();
        let pipe = net.add_pipe(2.0, 200, |_| 0.002);
        for i in 0..200 {
            let p = if i < 100 { 3.0e5 } else { 1.0e5 };
            let rho = p / (R_AIR * T0);
            net.rho[i] = rho as f32;
            net.inv_rho[i] = (1.0 / rho) as f32;
            net.prs[i] = p as f32;
            net.ene[i] = (rho * (CV_A * T0 + 0.5 * CV_B * T0 * T0)) as f32;
        }
        let dt = 1.0e-5;
        for _ in 0..200 {
            step_closed(&mut net, pipe, dt);
        }
        // Solve f(p*) for the contact pressure and velocity
        let (g, c) = (1.4, (1.4 * R_AIR * T0).sqrt());
        let u_shock = |p: f64| c / g * (p / 1e5 - 1.0) * (2.0 * g / ((g + 1.0) * p / 1e5 + g - 1.0)).sqrt();
        let u_fan = |p: f64| 2.0 * c / (g - 1.0) * (1.0 - (p / 3e5_f64).powf((g - 1.0) / (2.0 * g)));
        let (mut lo, mut hi) = (1e5, 3e5);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if u_shock(mid) < u_fan(mid) { lo = mid } else { hi = mid }
        }
        let (p_star, u_star) = (lo, u_shock(lo));
        let shock_speed = c * ((g + 1.0) / (2.0 * g) * (p_star / 1e5 - 1.0) + 1.0).sqrt();
        let t = 200.0 * dt;

        let mid = pipe.start + 100 + (u_star * t / 0.01 * 0.5) as usize;
        assert!((net.prs[mid] as f64 / p_star - 1.0).abs() < 0.02, "{} vs {}", net.prs[mid], p_star);
        assert!((net.vel[mid] as f64 / u_star - 1.0).abs() < 0.03, "{} vs {}", net.vel[mid], u_star);
        let half = 0.5 * (p_star + 1e5) as f32;
        let front = (100..200).rev().find(|&i| net.prs[i] > half).unwrap();
        let x = (front as f64 + 0.5 - 99.5) * 0.01;
        assert!((x - shock_speed * t).abs() < 0.02, "Shock at {x:.3} m, exact {:.3} m", shock_speed * t);
    }

    #[test]
    fn open_pipe_rings_at_its_quarter_wave_frequency() {
        let mut net = PipeNet::new();
        let len = 0.25;
        let pipe = net.add_pipe(len, 14, |_| 0.002);
        net.fill(pipe, P0 * 1.02, T0);
        let dt = 1.0 / 96_000.0;
        let atm = Reservoir { p: P0, t: T0 };
        let mut crossings = Vec::new();
        let mut prev = 1.0;
        for n in 0..9_600 {
            net.compute_fluxes(dt);
            let closed = wall(&net.end_state(pipe, End::Left));
            net.set_end_flow(pipe, End::Left, &closed);
            let open = end_to_reservoir(&net.end_state(pipe, End::Right), &atm, 0.002, 0.002, OPEN_PASSES);
            net.set_end_flow(pipe, End::Right, &open);
            net.advance(dt);
            let p = net.prs[pipe.start] as f64 - P0;
            if prev < 0.0 && p >= 0.0 {
                crossings.push(n as f64 * dt);
            }
            prev = p;
        }
        let freq = 3.0 / (crossings[3] - crossings[0]);
        let exact = (1.4 * R_AIR * T0).sqrt() / (4.0 * len);
        assert!((freq / exact - 1.0).abs() < 0.02, "Rings at {freq:.1} Hz, theory {exact:.1} Hz");
    }

    #[test]
    fn pipes_junctions_and_throttles_conserve_mass_and_energy() {
        let mut net = PipeNet::new();
        let a = net.add_pipe(0.4, 12, |_| 0.0018);
        let b = net.add_pipe(0.3, 10, |_| 0.0018);
        let c = net.add_pipe(0.5, 16, |x| 0.006 - 0.002 * x);
        let d = net.add_pipe(0.2, 8, |_| 0.002);
        // No wall losses, so energy must balance exactly
        net.four_over_d.fill(0.0);
        net.fill(a, 3.0e5, 1100.0);
        net.fill(d, 0.5e5, 400.0);
        let pipes = [a, b, c, d];
        let sum = |net: &PipeNet, f: &[f32]| pipes.iter().map(|&p| total(net, p, f)).sum::<f64>();
        let (m0, e0) = (sum(&net, &net.rho), sum(&net, &net.ene));
        let dt = 1.0 / 96_000.0;
        for _ in 0..4_000 {
            net.compute_fluxes(dt);
            let joined = junction(&[
                net.end_state(a, End::Right),
                net.end_state(b, End::Right),
                net.end_state(c, End::Left),
            ]);
            for ((p, end), f) in [(a, End::Right), (b, End::Right), (c, End::Left)].iter().zip(&joined) {
                net.set_end_flow(*p, *end, f);
            }
            let (fc, fd) =
                end_to_end(&net.end_state(c, End::Right), &net.end_state(d, End::Left), 0.001, VALVE_PASSES);
            net.set_end_flow(c, End::Right, &fc);
            net.set_end_flow(d, End::Left, &fd);
            for (p, end) in [(a, End::Left), (b, End::Left), (d, End::Right)] {
                let f = wall(&net.end_state(p, end));
                net.set_end_flow(p, end, &f);
            }
            net.advance(dt);
        }
        let (m1, e1) = (sum(&net, &net.rho), sum(&net, &net.ene));
        assert!((m1 / m0 - 1.0).abs() < 1e-3, "Mass drifted from {m0} to {m1}");
        assert!((e1 / e0 - 1.0).abs() < 1e-3, "Energy drifted from {e0} to {e1}");
    }

    #[test]
    fn steady_flow_through_an_open_restriction_matches_the_orifice_law() {
        // Long-settled flow: reservoir -> pipe -> reservoir through a small hole
        let mut net = PipeNet::new();
        let pipe = net.add_pipe(0.2, 8, |_| 0.002);
        net.four_over_d.fill(0.0);
        let (hi, lo) = (Reservoir { p: 2.0e5, t: T0 }, Reservoir { p: 1.2e5, t: T0 });
        let dt = 1.0 / 96_000.0;
        let mut m = 0.0;
        for _ in 0..40_000 {
            net.compute_fluxes(dt);
            let inlet = end_to_reservoir(&net.end_state(pipe, End::Left), &hi, 0.002, 0.002, OPEN_PASSES);
            net.set_end_flow(pipe, End::Left, &inlet);
            let outlet = end_to_reservoir(&net.end_state(pipe, End::Right), &lo, 2.0e-4, 2.0e-4, VALVE_PASSES);
            net.set_end_flow(pipe, End::Right, &outlet);
            net.advance(dt);
            m = outlet.m_out;
        }
        let exact = orifice_flow_cda(2.0e5, T0, 1.2e5, 2.0e-4);
        assert!((m / exact - 1.0).abs() < 0.03, "Flow {m:.5} kg/s, orifice law {exact:.5} kg/s");
    }
}
