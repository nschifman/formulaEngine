//! Turns the gas moving at the open pipe ends into what someone standing behind the engine hears.
//!
//! 1. An open pipe end is a small pulsating source: the pressure it radiates is proportional to how fast
//!    the volume of gas it pushes out is changing. The engine note is exactly that, with no filtering.
//! 2. Fast gas tears at the air around it. That jet noise grows with the fourth power of gas speed, so
//!    it swells inside every exhaust pulse and all but vanishes off throttle.
//! 3. The sound reaches each ear directly, off the ground and off nearby walls, then as a fading tail.

/// What one bank's pipe ends are doing during a sample
#[derive(Clone, Copy, Default)]
pub struct BankFlow {
    /// Gas leaving the tailpipe (m^3/s, as hot as it is) and its speed (m/s)
    pub tail_m3_s: f64,
    pub tail_m_s: f64,
    /// Gas leaving the trumpet mouths (m^3/s); negative while the engine breathes in
    pub mouth_m3_s: f64,
}

/// Positions in metres: x across the car, y behind the tailpipes, z up
const TAILPIPES: [[f64; 3]; 2] = [[-0.27, 0.0, 0.45], [0.27, 0.0, 0.45]];
const EARS: [[f64; 3]; 2] = [[2.6, 3.6, 1.55], [2.76, 3.48, 1.55]];
/// Walls either side (x), such as a pit wall and a garage front
const WALLS_X: [f64; 2] = [7.5, -9.0];
const GROUND_REFLECTION: f64 = 0.35;
const WALL_REFLECTION: f64 = 0.55;
const SPEED_OF_SOUND: f64 = 343.0;

/// Intake roar relative to exhaust: the trumpets face away, inside the airbox
const INTAKE_LEVEL: f64 = 0.35;
/// Jet noise (as equivalent m^3/s per s) at a gas speed of `JET_REF_M_S`
const JET_LEVEL: f32 = 24_000.0;
const JET_REF_M_S: f64 = 300.0;
const REVERB_LEVEL: f32 = 0.16;
/// Scale from radiated pressure to digital level, before the automatic level
const OUTPUT_GAIN: f32 = 1.5e-4;

const HISTORY: usize = 8192;
/// The automatic level sees this far ahead, so a throttle stab cannot overshoot before it reacts
const LOOKAHEAD_S: f64 = 0.004;

#[derive(Clone, Copy, Default)]
struct OnePole {
    y: f32,
    k: f32,
}

impl OnePole {
    fn new(cutoff_hz: f64, sample_rate: f64) -> Self {
        Self { y: 0.0, k: (1.0 - (-2.0 * std::f64::consts::PI * cutoff_hz / sample_rate).exp()) as f32 }
    }

    #[inline]
    fn low(&mut self, x: f32) -> f32 {
        self.y += self.k * (x - self.y);
        self.y
    }
}

/// One route from a tailpipe to an ear
#[derive(Clone, Copy)]
struct Path {
    delay: usize,
    gain: f32,
}

/// One bank's own sound, before it reaches the room
struct BankVoice {
    prev_flow: f64,
    rumble: OnePole,
    hiss: [OnePole; 2],
    history: Vec<f32>,
}

/// Four recirculating delays: the diffuse tail after the distinct echoes
struct Reverb {
    lines: [Vec<f32>; 4],
    pos: [usize; 4],
    damp: [OnePole; 4],
    feedback: [f32; 4],
}

impl Reverb {
    fn new(sample_rate: f64) -> Self {
        const DELAYS_S: [f64; 4] = [0.0297, 0.0371, 0.0411, 0.0533];
        const DECAY_S: f64 = 0.8;
        Self {
            lines: DELAYS_S.map(|d| vec![0.0; (d * sample_rate) as usize]),
            pos: [0; 4],
            damp: [OnePole::new(5_000.0, sample_rate); 4],
            feedback: DELAYS_S.map(|d| 0.001_f64.powf(d / DECAY_S) as f32),
        }
    }

    #[inline]
    fn process(&mut self, x: f32) -> [f32; 2] {
        let mut out = [0.0_f32; 4];
        for i in 0..4 {
            out[i] = self.feedback[i] * self.damp[i].low(self.lines[i][self.pos[i]]);
        }
        // A Householder matrix passes each line's energy to all the others without loss
        let half_sum = 0.5 * (out[0] + out[1] + out[2] + out[3]);
        for i in 0..4 {
            self.lines[i][self.pos[i]] = x + out[i] - half_sum;
            self.pos[i] = (self.pos[i] + 1) % self.lines[i].len();
        }
        [out[0] + out[2], out[1] + out[3]]
    }
}

pub struct EngineSound {
    sample_rate: f64,
    banks: [BankVoice; 2],
    write: usize,
    /// [ear][bank]: straight and off the ground; and via the walls
    near: [[[Path; 2]; 2]; 2],
    walls: [[[Path; 4]; 2]; 2],
    wall_absorb: [OnePole; 2],
    reverb: Reverb,
    lookahead: Vec<[f32; 2]>,
    lookahead_pos: usize,
    loudness: f32,
    gain: f32,
    rng: u32,
}

/// Stereo output plus each bank on its own for the oscilloscope
pub struct Heard {
    pub ears: [f32; 2],
    pub banks: [f32; 2],
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

impl EngineSound {
    pub fn new(sample_rate: f64) -> Self {
        // Mirror-image sources stand in for reflections. The shared part of the delay is dropped.
        let nearest = EARS
            .iter()
            .flat_map(|&e| TAILPIPES.iter().map(move |&t| distance(e, t)))
            .fold(f64::INFINITY, f64::min);
        let path = |ear: [f64; 3], src: [f64; 3], strength: f64| {
            let d = distance(ear, src);
            let delay = ((d - nearest) / SPEED_OF_SOUND * sample_rate).round() as usize;
            Path { delay: delay.min(HISTORY - 1), gain: (strength * nearest / d) as f32 }
        };
        let below = |[x, y, z]: [f64; 3]| [x, y, -z];
        let beyond = |[x, y, z]: [f64; 3], wall: f64| [2.0 * wall - x, y, z];
        let near = EARS.map(|e| {
            TAILPIPES.map(|t| [path(e, t, 1.0), path(e, below(t), GROUND_REFLECTION)])
        });
        let walls = EARS.map(|e| {
            TAILPIPES.map(|t| {
                let (a, b) = (beyond(t, WALLS_X[0]), beyond(t, WALLS_X[1]));
                let both = WALL_REFLECTION * GROUND_REFLECTION;
                [
                    path(e, a, WALL_REFLECTION),
                    path(e, below(a), both),
                    path(e, b, WALL_REFLECTION),
                    path(e, below(b), both),
                ]
            })
        });
        Self {
            sample_rate,
            banks: std::array::from_fn(|_| BankVoice {
                prev_flow: 0.0,
                rumble: OnePole::new(500.0, sample_rate),
                hiss: [OnePole::new(1_800.0, sample_rate), OnePole::new(10_000.0, sample_rate)],
                history: vec![0.0; HISTORY],
            }),
            write: 0,
            near,
            walls,
            wall_absorb: [OnePole::new(6_000.0, sample_rate); 2],
            reverb: Reverb::new(sample_rate),
            lookahead: vec![[0.0; 2]; (LOOKAHEAD_S * sample_rate) as usize],
            lookahead_pos: 0,
            loudness: 0.0,
            gain: 1.0,
            rng: 0x2545_F491,
        }
    }

    /// White noise, -1..1
    #[inline]
    fn noise(&mut self) -> f32 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 17;
        self.rng ^= self.rng << 5;
        self.rng as i32 as f32 / i32::MAX as f32
    }

    /// One sample of sound. `turning` fades the engine out as it comes to rest (0..1).
    pub fn process(&mut self, flows: &[BankFlow; 2], turning: f32) -> Heard {
        let mut voices = [0.0_f32; 2];
        for b in 0..2 {
            let white = self.noise();
            let bank = &mut self.banks[b];
            let flow = flows[b].tail_m3_s + INTAKE_LEVEL * flows[b].mouth_m3_s;
            let note = ((flow - bank.prev_flow) * self.sample_rate) as f32;
            bank.prev_flow = flow;

            let speed = (flows[b].tail_m_s / JET_REF_M_S).clamp(0.0, 1.6) as f32;
            // Peaks near 1 kHz (0.2 x speed / pipe diameter), then falls steadily as jet noise does
            let band = white - bank.rumble.low(white);
            let smooth = bank.hiss[0].low(band);
            let jet = JET_LEVEL * speed.powi(4) * bank.hiss[1].low(smooth);

            voices[b] = turning * OUTPUT_GAIN * (note + jet);
            bank.history[self.write] = voices[b];
        }

        let heard = |banks: &[BankVoice; 2], write: usize, paths: &[Path], b: usize| -> f32 {
            paths
                .iter()
                .map(|p| p.gain * banks[b].history[(write + HISTORY - p.delay) % HISTORY])
                .sum()
        };
        let tail = self.reverb.process(0.5 * (voices[0] + voices[1]));
        let mut ears = [0.0_f32; 2];
        for e in 0..2 {
            let (mut near, mut wall) = (0.0, 0.0);
            for b in 0..2 {
                near += heard(&self.banks, self.write, &self.near[e][b], b);
                wall += heard(&self.banks, self.write, &self.walls[e][b], b);
            }
            ears[e] = near + self.wall_absorb[e].low(wall) + REVERB_LEVEL * tail[e];
        }
        self.write = (self.write + 1) % HISTORY;

        let gain = self.level(ears);
        let ears = std::mem::replace(&mut self.lookahead[self.lookahead_pos], ears);
        self.lookahead_pos = (self.lookahead_pos + 1) % self.lookahead.len();
        Heard { ears: ears.map(|x| gain * x), banks: voices.map(|x| gain * x) }
    }

    /// Automatic level that halves the loudness range (in dB) rather than flattening it, so idle can be
    /// heard and full throttle still hits hard
    #[inline]
    fn level(&mut self, ears: [f32; 2]) -> f32 {
        const TARGET: f32 = 0.30;
        let power = 0.5 * (ears[0] * ears[0] + ears[1] * ears[1]);
        let seconds = if power > self.loudness { 0.004 } else { 0.35 };
        self.loudness += (power - self.loudness) * (1.0 / (seconds * self.sample_rate as f32));
        let want = (TARGET / self.loudness.sqrt().max(1e-5)).sqrt().min(6.0);
        self.gain += (want - self.gain) * (1.0 / (0.002 * self.sample_rate as f32));
        self.gain
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SR: f64 = 48_000.0;

    /// RMS at the ears, with the automatic level undone
    fn raw_rms(samples: usize, mut flow: impl FnMut(f64) -> BankFlow) -> f32 {
        let mut sound = EngineSound::new(SR);
        let mut sum = 0.0;
        for i in 0..samples {
            let f = flow(i as f64 / SR);
            let heard = sound.process(&[f, f], 1.0);
            assert!(heard.ears.iter().all(|x| x.is_finite()));
            if i >= samples / 2 {
                sum += (heard.banks[0] / sound.gain).powi(2);
            }
        }
        (sum / (samples / 2) as f32).sqrt()
    }

    #[test]
    fn only_changing_flow_makes_a_note() {
        let steady = raw_rms(24_000, |_| BankFlow { tail_m3_s: 1.0, ..Default::default() });
        let pulsing = raw_rms(24_000, |t| BankFlow {
            tail_m3_s: 1.0 + 0.3 * (4_700.0 * t).sin(),
            ..Default::default()
        });
        assert!(steady < 1e-6, "Steady flow through a pipe end is silent, got {steady}");
        assert!(pulsing > 0.05, "Pulsing flow should sound, got {pulsing}");
    }

    #[test]
    fn jet_noise_grows_with_the_fourth_power_of_speed() {
        let jet = |speed: f64| raw_rms(48_000, |_| BankFlow { tail_m_s: speed, ..Default::default() });
        let ratio = jet(300.0) / jet(150.0);
        assert!((ratio - 16.0).abs() < 1.5, "Doubling the speed raised jet noise {ratio:.1}x, expected 16x");
    }

    #[test]
    fn echoes_die_away() {
        let mut sound = EngineSound::new(SR);
        let mut late = 0.0_f32;
        for i in 0..96_000 {
            let burst = if i < 480 { (i as f64 * 0.3).sin() } else { 0.0 };
            let heard = sound.process(&[BankFlow { tail_m3_s: burst, ..Default::default() }; 2], 1.0);
            if i > 90_000 {
                late = late.max(heard.ears[0].abs() / sound.gain);
            }
        }
        assert!(late < 1e-3, "Echo still at {late} after two seconds");
    }
}
