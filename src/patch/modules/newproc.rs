//! (v0.8.139) New analog processors: slew limiter, differentiator /
//! integrator, divider / logic (Processors), sequential switch (Mixers).
//! (v0.8.140: placed by the owner, "You can classify all those modules under
//! their respective section. They are okay."; they were in "New, unclassified".)

use super::{desc, Blk, Kernel, Simple};
use crate::patch::{port, Category, Module, Raster, Tick};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;

/// Op-amp rails of the integrator and differentiator (V): where a real one,
/// scaled to the 1 V video world, saturates.
const RAIL: f32 = 4.0;

// ---------------------------------------------------------------------------
// Slew limiter
// ---------------------------------------------------------------------------

/// The slope comparators' threshold (V): Rising / Falling are 1 while the
/// input is more than this above / below the output.
const SLEW_EPS: f64 = 1e-3;

/// Slew limiter: the output follows the input no faster than the rise and
/// fall settings — linear (seconds per volt: a capacitor charged by a
/// constant current, the inverse of a slew rate) or exponential (an RC lag:
/// the time constant), rising and falling set apart, with Rising / Falling
/// gates from slope comparators (as the Befaco Rampage; the Doepfer A-170's
/// lower section also sets rise and fall apart). The state is f64: in f32 a
/// slow setting's step per sample falls under the output's last bit and the
/// output stalls short of the input.
#[derive(Clone)]
struct Slew {
    y: f64,
    fs: f64,
    dt: f64,
    /// Per-sample step up / down (linear: volts per sample) or the RC
    /// fraction (exponential), each for its key (knob bits, exponential).
    up: f64,
    dn: f64,
    kup: (u32, bool),
    kdn: (u32, bool),
    /// Rising / Falling patched (`outputs_used`; true when not told).
    gates: bool,
}

impl Slew {
    fn new() -> Self {
        Slew { y: 0.0, fs: 0.0, dt: 0.0, up: 0.0, dn: 0.0, kup: (u32::MAX, false), kdn: (u32::MAX, false), gates: true }
    }
    fn coef(t: f32, exp: bool, dt: f64) -> f64 {
        let r = (t as f64).max(1e-12);
        if exp {
            1.0 - (-dt / r).exp()
        } else {
            dt / r
        }
    }
    /// The coefficients for the knobs, each remade only when its own knob
    /// (or the response) changed.
    #[inline(always)]
    fn coeffs(&mut self, rise: f32, fall: f32, exp: bool) {
        if (rise.to_bits(), exp) != self.kup {
            self.kup = (rise.to_bits(), exp);
            self.up = Self::coef(rise, exp, self.dt);
        }
        if (fall.to_bits(), exp) != self.kdn {
            self.kdn = (fall.to_bits(), exp);
            self.dn = Self::coef(fall, exp, self.dt);
        }
    }
    /// The output after input `x` from `y`. Linear: a step the rate allows
    /// lands on the input exactly; exponential: settled (within 1 nV), the
    /// input itself. A NaN input holds the output; ±∞ drives it to a rail.
    #[inline(always)]
    fn next(y: f64, x: f32, up: f64, dn: f64, exp: bool) -> f64 {
        let x = x as f64;
        let d = x - y;
        let v = if !exp {
            let s = d.clamp(-dn, up);
            if s == d {
                x
            } else {
                y + s
            }
        } else if d.abs() < 1e-9 {
            x
        } else {
            y + d * if x > y { up } else { dn }
        };
        if v.is_nan() {
            y
        } else {
            v.clamp(-RAIL as f64, RAIL as f64)
        }
    }
    /// Rising / Falling for input `x` against the output before it.
    #[inline(always)]
    fn gates(y: f64, x: f32) -> (f32, f32) {
        let d = x as f64 - y;
        ((d > SLEW_EPS) as u8 as f32, (d < -SLEW_EPS) as u8 as f32)
    }
}

impl Kernel for Slew {
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {
        if self.fs != std.fs {
            self.fs = std.fs;
            self.dt = 1.0 / std.fs;
            (self.kup, self.kdn) = ((u32::MAX, false), (u32::MAX, false));
        }
        if !self.y.is_finite() {
            self.y = 0.0;
        }
        // (the 1-sample loop path does not report its patched outputs)
        self.gates = true;
    }
    fn reset(&mut self, std: &Standard) {
        *self = Slew::new();
        self.fs = std.fs;
        self.dt = 1.0 / std.fs;
    }
    fn outputs_used(&mut self, used: &[bool]) {
        self.gates = used.get(1).copied().unwrap_or(true) || used.get(2).copied().unwrap_or(true);
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let exp = t.p[2] >= 0.5;
        self.coeffs(t.p[0], t.p[1], exp);
        let x = t.ins[0];
        let (r, f) = Self::gates(self.y, x);
        self.y = Self::next(self.y, x, self.up, self.dn, exp);
        t.outs[0] = self.y as f32;
        t.outs[1] = r;
        t.outs[2] = f;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    fn block(&mut self, _b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let exp = p[2] >= 0.5;
        self.coeffs(p[0], p[1], exp);
        let (up, dn) = (self.up, self.dn);
        let n = i[0].len();
        let x = &i[0][..n];
        let [o0, o1, o2, ..] = o else { return };
        let o0 = &mut o0[..n];
        let mut y = self.y;
        if self.gates {
            let (o1, o2) = (&mut o1[..n], &mut o2[..n]);
            for j in 0..n {
                let (r, f) = Self::gates(y, x[j]);
                y = Self::next(y, x[j], up, dn, exp);
                o0[j] = y as f32;
                o1[j] = r;
                o2[j] = f;
            }
        } else {
            for j in 0..n {
                y = Self::next(y, x[j], up, dn, exp);
                o0[j] = y as f32;
            }
        }
        self.y = y;
    }
}

pub fn slew() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "slew",
            Category::Process,
            "Slew limiter: the output follows the input no faster than Rise and Fall allow, set apart (as the Befaco Rampage; the Doepfer A-170's lower section too). Linear: a time per volt — a capacitor charged by a constant current (the inverse of a slew rate): edges become ramps; with Rise and Fall apart a bright object streaks one way and falls off the other. Exponential: an RC lag with that time constant. Rising / Falling: slope comparators' gates, 1 while the input is more than 1 mV above / below the output (the output moving up / down). The output stops at the ±4 V rails.",
            &[port("in", "In")],
            &[port("out", "Out"), port("rising", "Rising"), port("falling", "Falling")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::log("rise", "Rise", 1e-7, 10.0, 3e-7, "s"),
            Param::log("fall", "Fall", 1e-7, 10.0, 3e-7, "s"),
            Param::choice("shape", "Response", &["Linear (s / V)", "Exponential (RC)"], 0),
        ]),
        Slew::new(),
    ))
}

// ---------------------------------------------------------------------------
// Differentiator / integrator
// ---------------------------------------------------------------------------

/// Op-amp differentiator and integrator (the differentiator as in Sandin's
/// Image Processor: edges as outlines), each modelled as its circuit:
///
/// * d/dt: the input through a capacitor C and series resistor Rs into the
///   virtual ground, Rf in the feedback — d/dt time τd = Rf·C, the series
///   resistor's corner τs = Rs·C (d/dt bandwidth). The capacitor's voltage
///   v is the state: dv/dt = (x − v)/τs while the op-amp holds its virtual
///   ground, the output τd·dv/dt (each sample: the charge moved in it ÷ dt,
///   so a pulse's area is τd × the step, at any setting). An output that
///   would pass a rail saturates: the virtual ground is lost, the capacitor
///   charges through Rs + Rf toward x ± rail (slower), and the output stays
///   at the rail until the circuit can hold it again — a long, flat-topped
///   pulse on an overdriven edge, as a real one gives.
/// * ∫: the input (+ bias) into Ri, the capacitor in the feedback, the leak
///   resistor across it, a reset switch across both: τi = Ri·C, leak
///   τL = RL·C. The capacitor's voltage u is the state (exact for an input
///   held over a sample: the leak's DC gain τL / τi at any rate). At a rail
///   the output stays there while u goes on charging (the inverting input
///   off its virtual ground: dV/dt = (x − V−)/τi − u/τL): it leaves the rail
///   only once u comes back — windup, as a real integrator's.
///
/// The states are f64 (an f32 integrator stalls once its step is under the
/// last bit of its voltage).
#[derive(Clone)]
struct DiffInt {
    v: f64,
    u: f64,
    fs: f64,
    dt: f64,
    /// Knobs → coefficients, each for its own key: d/dt (τd, τs) → the
    /// linear and saturated decays and the gain; ∫ (τi, τL) → leak, input
    /// gain, the saturated decay and its 1 / τ.
    kd_key: (u32, u32),
    ki_key: (u32, u32),
    td: f64,
    a_lin: f64,
    a_sat: f64,
    g: f64,
    ti: f64,
    leak: f64,
    ki: f64,
    a_ws: f64,
    w_inf: f64,
    /// d/dt, ∫ patched (`outputs_used`; both when not told).
    used: [bool; 2],
}

/// DiffInt parameter order.
const DI_DT: usize = 0;
const DI_BW: usize = 1;
const DI_RECT: usize = 2;
const DI_IT: usize = 3;
const DI_LEAK: usize = 4;
const DI_RST: usize = 5;
const DI_BIAS: usize = 6;

impl DiffInt {
    fn new() -> Self {
        DiffInt {
            v: 0.0,
            u: 0.0,
            fs: 0.0,
            dt: 0.0,
            kd_key: (u32::MAX, 0),
            ki_key: (u32::MAX, 0),
            td: 0.0,
            a_lin: 0.0,
            a_sat: 0.0,
            g: 0.0,
            ti: 1.0,
            leak: 1.0,
            ki: 0.0,
            a_ws: 1.0,
            w_inf: 0.0,
            used: [true; 2],
        }
    }
    #[inline(always)]
    fn coeffs(&mut self, p: &[f32]) {
        let kd = (p[DI_DT].to_bits(), p[DI_BW].to_bits());
        if kd != self.kd_key {
            self.kd_key = kd;
            let td = (p[DI_DT] as f64).max(1e-12);
            let ts = 1.0 / (2.0 * std::f64::consts::PI * (p[DI_BW] as f64).max(1.0));
            self.td = td;
            self.g = td / ts;
            self.a_lin = (-self.dt / ts).exp();
            self.a_sat = (-self.dt / (ts + td)).exp();
        }
        let ki = (p[DI_IT].to_bits(), p[DI_LEAK].to_bits());
        if ki != self.ki_key {
            self.ki_key = ki;
            let (ti, tl) = ((p[DI_IT] as f64).max(1e-12), (p[DI_LEAK] as f64).max(1e-12));
            self.ti = ti;
            // zero-order hold: u' = u·e^(−dt/τL) + x·(τL/τi)(1 − e^(−dt/τL))
            self.leak = (-self.dt / tl).exp();
            self.ki = tl / ti * -(-self.dt / tl).exp_m1();
            // at a rail: u' = −u (1/τi + 1/τL) + (x ± rail)/τi
            let w = 1.0 / ti + 1.0 / tl;
            self.a_ws = (-self.dt * w).exp();
            self.w_inf = 1.0 / (ti * w);
        }
    }
    /// The differentiator's output for input `x` (and its state on).
    #[inline(always)]
    fn diff(&mut self, x: f32) -> f64 {
        let x = x as f64;
        let r = RAIL as f64;
        let d = x - self.v;
        if (self.g * d).abs() <= r {
            // the virtual ground holds: the charge moved over the sample
            let v = x - d * self.a_lin;
            let out = self.td * (v - self.v) * self.fs;
            self.v = v;
            out.clamp(-r, r)
        } else {
            // saturated: charging through Rs + Rf toward x ± rail
            let s = r.copysign(d);
            self.v = x + s - (x + s - self.v) * self.a_sat;
            s
        }
    }
    /// The integrator's output for input `x` + bias (`held`: the reset
    /// switch closed).
    #[inline(always)]
    fn int(&mut self, x: f32, bias: f32, held: bool) -> f64 {
        let r = RAIL as f64;
        if held {
            self.u = 0.0;
            return 0.0;
        }
        let x = x as f64 + bias as f64;
        if self.u.abs() <= r {
            self.u = self.u * self.leak + x * self.ki;
        } else {
            // at the rail: the inverting input leaves 0 (V− = u ∓ rail)
            let s = r.copysign(self.u);
            let inf = (x + s) * self.w_inf;
            self.u = inf + (self.u - inf) * self.a_ws;
        }
        self.u.clamp(-r, r)
    }
    #[inline(always)]
    fn rect(d: f64, mode: u8) -> f32 {
        (match mode {
            0 => d,
            1 => d.abs(),
            2 => d.max(0.0),
            _ => (-d).max(0.0),
        }) as f32
    }
    #[inline(always)]
    fn held(r: &Raster, line: usize, xp: usize, mode: u8, rst: f32) -> bool {
        match mode {
            1 => r.blank[line * r.spl + xp] != 0,
            2 => r.row_of_line[line] < 0,
            3 => rst > 0.5,
            _ => false,
        }
    }
}

impl Kernel for DiffInt {
    fn begin(&mut self, std: &Standard, _r: &Raster, _abs: u64, _frame: u64, _p: &ParamSet) {
        if self.fs != std.fs {
            self.fs = std.fs;
            self.dt = 1.0 / std.fs;
            (self.kd_key, self.ki_key) = ((u32::MAX, 0), (u32::MAX, 0));
        }
        // (a non-finite input sample: start again)
        if !(self.v.is_finite() && self.u.is_finite()) {
            (self.v, self.u) = (0.0, 0.0);
        }
        // (the 1-sample loop path does not report its patched outputs)
        self.used = [true; 2];
    }
    fn reset(&mut self, std: &Standard) {
        *self = DiffInt::new();
        self.fs = std.fs;
        self.dt = 1.0 / std.fs;
    }
    fn outputs_used(&mut self, used: &[bool]) {
        self.used = [used.first().copied().unwrap_or(true), used.get(1).copied().unwrap_or(true)];
    }
    fn sample(&mut self, t: &mut Tick, r: &Raster) {
        self.coeffs(&t.p);
        let held = Self::held(r, t.line, t.x, t.p[DI_RST].round() as u8, t.ins[1]);
        let d = self.diff(t.ins[0]);
        t.outs[0] = Self::rect(d, t.p[DI_RECT].round() as u8);
        t.outs[1] = self.int(t.ins[0], t.p[DI_BIAS], held) as f32;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    /// The same arithmetic as `sample`; an unpatched output's chain is
    /// skipped (d/dt: its capacitor waits — a short settling when patched
    /// again; ∫ only where the reset clears it every line or field before
    /// it is read).
    fn block(&mut self, b: &Blk, _h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        self.coeffs(p);
        let (rect, mode, bias) = (p[DI_RECT].round() as u8, p[DI_RST].round() as u8, p[DI_BIAS]);
        let n = i[0].len();
        let (x, rst) = (&i[0][..n], &i[1][..n]);
        let [o0, o1, ..] = o else { return };
        let (o0, o1) = (&mut o0[..n], &mut o1[..n]);
        let do_d = self.used[0];
        let do_i = self.used[1] || !(mode == 1 || mode == 2);
        if do_d {
            for j in 0..n {
                o0[j] = Self::rect(self.diff(x[j]), rect);
            }
        }
        if do_i {
            b.each(n, |j, line, xp| {
                let held = Self::held(b.r, line, xp, mode, rst[j]);
                o1[j] = self.int(x[j], bias, held) as f32;
            });
        }
    }
}

pub fn diffint() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "diffint",
            Category::Process,
            "Differentiator / integrator, as op-amp circuits. d/dt: the input's rate of change × the d/dt time — edges as outline pulses (as the differentiator of Sandin's Image Processor) — its gain limited above d/dt BW (the series resistor a real one needs); an edge too steep for the rails saturates it: a flat-topped pulse that lasts while the capacitor catches up (as a real one). Rectified if set (full wave: every edge bright). ∫: the input (+ bias) summed over time ÷ the ∫ time, losing charge through the leak (DC gain leak ÷ ∫ time); at a rail it stays there until the charge it went on taking runs out (windup). The reset switch holds it at 0 in the blanking (every line builds from the picture's left edge: a constant makes a ramp, brightness accumulates across the line), in the vertical blanking (across the field) or while Reset is above 0.5 V. Both rails: ±4 V.",
            &[port("in", "In"), port("reset", "Reset")],
            &[port("diff", "d/dt"), port("int", "∫")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::log("dtime", "d/dt time", 1e-9, 1e-3, 1e-7, "s"),
            Param::log("dbw", "d/dt BW", 1e4, 8e6, 4e6, "Hz"),
            Param::choice("rect", "d/dt rectify", &["Off", "Full wave", "Positive", "Negative"], 0),
            Param::log("itime", "∫ time", 1e-8, 10.0, 5e-5, "s"),
            Param::log("leak", "∫ leak", 1e-7, 100.0, 100.0, "s"),
            Param::choice("ireset", "∫ reset", &["Off", "Each line (blanking)", "Each field (vertical blanking)", "Reset input"], 1),
            Param::float("bias", "∫ bias", -2.0, 2.0, 0.0, "V"),
        ]),
        DiffInt::new(),
    ))
}

// ---------------------------------------------------------------------------
// Divider / logic
// ---------------------------------------------------------------------------

/// Schmitt-trigger inputs (as CMOS counters' clock inputs, 74HC14-type):
/// the threshold ± this band (V), about 10 % of a 1 V logic swing — one
/// clean edge from a slow or noisy crossing.
const SCHMITT: f32 = 0.05;

/// A Schmitt input's next state: high above thr + band, low below
/// thr − band, held between; an unpatched input stays low.
#[inline(always)]
fn schmitt(state: bool, x: f32, thr: f32, patched: bool) -> bool {
    patched && if state { x > thr - SCHMITT } else { x > thr + SCHMITT }
}

/// Counters and gates (74HC161 / 163-type presettable counters: rising
/// edge, fast enough for any clock here; 74HC-type gates): each clock
/// divided by its N — Square: high for the last ⌈N/2⌉ of every N clocks (a
/// binary counter's output for N = 2, 4, 8…: ÷N exactly); Pulse: the
/// decoded count 0, high for one whole clock period in every N (a CD4017's
/// Q0) — and the two divided signals combined by a gate. Resets act on
/// their level, as a counter's master reset: held at 0 while high, clocks
/// ignored. Clock B and Reset B follow A's when unpatched (normalled).
#[derive(Clone)]
struct Logic {
    cnt: [u32; 2],
    /// Schmitt states of the clocks and resets; the states taken yet (no
    /// edge from the first sample after a reset of the module).
    clk: [bool; 2],
    rst: [bool; 2],
    primed: bool,
}

/// Logic's knobs decoded: N per counter, square (else pulse), gate, threshold.
#[derive(Clone, Copy)]
struct LogicK {
    n: [u32; 2],
    square: bool,
    op: usize,
    thr: f32,
}

impl LogicK {
    fn of(p: &[f32]) -> Self {
        let n = |v: f32| v.round().clamp(1.0, 65536.0) as u32;
        LogicK { n: [n(p[0]), n(p[1])], square: p[2] < 0.5, op: p[3].round().clamp(0.0, 5.0) as usize, thr: p[4] }
    }
}

/// Truth tables of AND, OR, XOR, NAND, NOR, XNOR (bit a + 2b).
const LOGIC_TT: [u8; 6] = [0b1000, 0b1110, 0b0110, 0b0111, 0b0001, 0b1001];

impl Logic {
    fn new() -> Self {
        Logic { cnt: [0; 2], clk: [false; 2], rst: [false; 2], primed: false }
    }
    /// One sample: inputs (clock A, clock B, reset A, reset B) and which are
    /// patched (B's normalled to A's) → the states move on.
    #[inline(always)]
    fn step(&mut self, x: [f32; 4], h: [bool; 4], k: LogicK) {
        let ca = schmitt(self.clk[0], x[0], k.thr, h[0]);
        let cb = if h[1] { schmitt(self.clk[1], x[1], k.thr, true) } else { ca };
        let ra = schmitt(self.rst[0], x[2], k.thr, h[2]);
        let rb = if h[3] { schmitt(self.rst[1], x[3], k.thr, true) } else { ra };
        if !self.primed {
            (self.clk, self.primed) = ([ca, cb], true);
        }
        for (i, (c, r)) in [(ca, ra), (cb, rb)].into_iter().enumerate() {
            if r {
                self.cnt[i] = 0;
            } else if c && !self.clk[i] {
                let (m, n) = (self.cnt[i] + 1, k.n[i]);
                // (a count above a lowered N wraps at the next clock)
                self.cnt[i] = if m < n { m } else if m == n { 0 } else { m % n };
            }
        }
        (self.clk, self.rst) = ([ca, cb], [ra, rb]);
    }
    /// The outputs for the present state (N = 1: the clock itself).
    #[inline(always)]
    fn outs(&self, k: LogicK) -> [f32; 3] {
        let q = |i: usize| -> bool {
            let n = k.n[i];
            if n == 1 {
                self.clk[i]
            } else if k.square {
                self.cnt[i] >= n / 2
            } else {
                self.cnt[i] == 0
            }
        };
        let (a, b) = (q(0), q(1));
        let g = LOGIC_TT[k.op] >> (a as u8 | (b as u8) << 1) & 1;
        [a as u8 as f32, b as u8 as f32, g as f32]
    }
    /// Would sample `x` move any Schmitt input (or is the module unprimed)?
    #[inline(always)]
    fn moves(&self, x: [f32; 4], h: [bool; 4], thr: f32) -> bool {
        !self.primed
            || (h[0] && schmitt(self.clk[0], x[0], thr, true) != self.clk[0])
            || (h[1] && schmitt(self.clk[1], x[1], thr, true) != self.clk[1])
            || (h[2] && schmitt(self.rst[0], x[2], thr, true) != self.rst[0])
            || (h[3] && schmitt(self.rst[1], x[3], thr, true) != self.rst[1])
    }
}

impl Kernel for Logic {
    fn reset(&mut self, _std: &Standard) {
        *self = Logic::new();
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let k = LogicK::of(&t.p);
        self.step([t.ins[0], t.ins[1], t.ins[2], t.ins[3]], [t.has_in[0], t.has_in[1], t.has_in[2], t.has_in[3]], k);
        let o = self.outs(k);
        t.outs[..3].copy_from_slice(&o);
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    /// The state only moves where an input crosses its Schmitt band: the
    /// outputs are filled between those samples, the state machine runs on
    /// them alone (the values the per-sample path gives).
    fn block(&mut self, _b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let k = LogicK::of(p);
        let n = i[0].len();
        let hh = [h[0], h[1], h[2], h[3]];
        let x = [&i[0][..n], &i[1][..n], &i[2][..n], &i[3][..n]];
        let [o0, o1, o2, ..] = o else { return };
        let (o0, o1, o2) = (&mut o0[..n], &mut o1[..n], &mut o2[..n]);
        let mut j = 0;
        while j < n {
            // the next sample that moves an input
            let mut e = j;
            while e < n && !self.moves([x[0][e], x[1][e], x[2][e], x[3][e]], hh, k.thr) {
                e += 1;
            }
            let v = self.outs(k);
            o0[j..e].fill(v[0]);
            o1[j..e].fill(v[1]);
            o2[j..e].fill(v[2]);
            if e < n {
                self.step([x[0][e], x[1][e], x[2][e], x[3][e]], hh, k);
                let v = self.outs(k);
                (o0[e], o1[e], o2[e]) = (v[0], v[1], v[2]);
            }
            j = e + 1;
        }
    }
}

pub fn logic() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "logic",
            Category::Process,
            "Divider / logic (74HC161-type counters, 74HC-type gates). Each clock — rising through Threshold, Schmitt-trigger inputs (± 0.05 V) — divided by its N: Square, high for the last half of every N clocks (N = 2, 4, 8…: a binary counter's outputs); Pulse, one whole clock period in every N (the decoded count 0, as a CD4017's Q0). N = 1: the clock itself. The gate combines the two divided signals (AND, OR, XOR, NAND, NOR, XNOR). Reset holds its counter at 0 while high (clocks ignored, as a counter's master reset). Clock B and Reset B follow A's when unpatched. Oscillator into A, H sync into Reset A: bars that start at the same place every line; H sync into B, V sync into Reset B: stripes of N lines that stay put; their XOR: a checkerboard. For the Sync splitter's sync pulses (below black) set Threshold to about −0.15 V.",
            &[port("clka", "Clock A"), port("clkb", "Clock B"), port("reseta", "Reset A"), port("resetb", "Reset B")],
            &[port("a", "A ÷ N"), port("b", "B ÷ N"), port("gate", "Logic")],
            None,
        ),
        ParamSet::new(vec![
            Param::int("na", "A ÷", 1, 256, 4),
            Param::int("nb", "B ÷", 1, 256, 16),
            Param::choice("mode", "Divide", &["Square (÷ N)", "Pulse (1 of N)"], 0),
            Param::choice("op", "Gate", &["AND", "OR", "XOR", "NAND", "NOR", "XNOR"], 2),
            Param::float("thr", "Threshold", -1.0, 2.0, 0.5, "V"),
        ]),
        Logic::new(),
    ))
}

// ---------------------------------------------------------------------------
// Sequential switch
// ---------------------------------------------------------------------------

/// Sequential switch (as the Doepfer A-151, CMOS switches): each rising
/// clock edge steps to the next of 2–4 positions — Out takes that step's
/// input (4 → 1); the Common input goes out on that step's own output
/// (1 → 4), the others at 0 (open switches into grounded inputs). Reset's
/// rising edge returns to step 1 at once (over a clock edge in the same
/// sample); fewer steps than the position: back to step 1 (the counter's
/// end-of-count reset). Beyond the A-151 (which steps up only): Down and
/// Pendulum (an up / down counter), and Step, the position as a voltage (a
/// resistor DAC on the counter: 0, ⅓, ⅔, 1 V). Clock and Reset are Schmitt
/// inputs; unpatched, they stay low.
#[derive(Clone)]
struct SeqSwitch {
    step: usize,
    dir_up: bool,
    clk: bool,
    rst: bool,
    primed: bool,
}

impl SeqSwitch {
    fn new() -> Self {
        SeqSwitch { step: 0, dir_up: true, clk: false, rst: false, primed: false }
    }
    #[inline(always)]
    fn advance(&mut self, n: usize, mode: usize) {
        match mode {
            0 => self.step = (self.step + 1) % n,
            1 => self.step = (self.step + n - 1) % n,
            _ => {
                // pendulum: 1 2 3 4 3 2 1 2…
                if self.dir_up && self.step + 1 >= n {
                    self.dir_up = false;
                } else if !self.dir_up && self.step == 0 {
                    self.dir_up = true;
                }
                self.step = if self.dir_up { self.step + 1 } else { self.step - 1 };
            }
        }
    }
    /// The clock and reset inputs at one sample (`h`: patched) → the state.
    #[inline(always)]
    fn update(&mut self, clk: f32, rst: f32, h: [bool; 2], n: usize, mode: usize, thr: f32) {
        if self.step >= n {
            (self.step, self.dir_up) = (0, true);
        }
        let c = schmitt(self.clk, clk, thr, h[0]);
        let r = schmitt(self.rst, rst, thr, h[1]);
        if !self.primed {
            (self.clk, self.rst, self.primed) = (c, r, true);
        }
        if r && !self.rst {
            (self.step, self.dir_up) = (0, true);
        } else if c && !self.clk {
            self.advance(n, mode);
        }
        (self.clk, self.rst) = (c, r);
    }
    /// Would this sample move the clock or reset (or is the switch unprimed,
    /// or past a lowered step count)?
    #[inline(always)]
    fn moves(&self, clk: f32, rst: f32, h: [bool; 2], n: usize, thr: f32) -> bool {
        !self.primed || self.step >= n || (h[0] && schmitt(self.clk, clk, thr, true) != self.clk) || (h[1] && schmitt(self.rst, rst, thr, true) != self.rst)
    }
}

/// Sequential switch knobs: steps, direction, threshold.
#[inline(always)]
fn seq_knobs(p: &[f32]) -> (usize, usize, f32) {
    (p[0].round().clamp(2.0, 4.0) as usize, p[1].round().clamp(0.0, 2.0) as usize, p[2])
}

impl Kernel for SeqSwitch {
    fn reset(&mut self, _std: &Standard) {
        *self = SeqSwitch::new();
    }
    fn sample(&mut self, t: &mut Tick, _r: &Raster) {
        let (n, mode, thr) = seq_knobs(&t.p);
        self.update(t.ins[4], t.ins[5], [t.has_in[4], t.has_in[5]], n, mode, thr);
        let s = self.step;
        let com = t.ins[6];
        t.outs[0] = t.ins[s];
        for k in 0..4 {
            t.outs[1 + k] = if k == s { com } else { 0.0 };
        }
        t.outs[5] = s as f32 / 3.0;
    }
    fn has_block(&self, _p: &[f32], _h: &[bool]) -> bool {
        true
    }
    /// The position only moves where Clock or Reset crosses its Schmitt
    /// band: between those samples Out is a copy of the selected input, the
    /// selected Out k a copy of Common, the others 0.
    fn block(&mut self, _b: &Blk, h: &[bool], i: &[&[f32]], p: &[f32], o: &mut [&mut [f32]]) {
        let (n, mode, thr) = seq_knobs(p);
        let len = i[0].len();
        let hh = [h[4], h[5]];
        let (clk, rst) = (&i[4][..len], &i[5][..len]);
        let mut j = 0;
        while j < len {
            if self.moves(clk[j], rst[j], hh, n, thr) {
                self.update(clk[j], rst[j], hh, n, mode, thr);
            }
            let mut e = j + 1;
            while e < len && !self.moves(clk[e], rst[e], hh, n, thr) {
                e += 1;
            }
            let s = self.step;
            o[0][j..e].copy_from_slice(&i[s][j..e]);
            for k in 0..4 {
                if k == s {
                    o[1 + k][j..e].copy_from_slice(&i[6][j..e]);
                } else {
                    o[1 + k][j..e].fill(0.0);
                }
            }
            o[5][j..e].fill(s as f32 / 3.0);
            j = e;
        }
    }
}

pub fn seqswitch() -> Box<dyn Module> {
    Box::new(Simple::new(
        desc(
            "seqswitch",
            Category::Mix,
            "Sequential switch (as the Doepfer A-151): each clock rising through Threshold (a Schmitt input, ± 0.05 V) steps to the next of 2–4 positions. Out: that step's input (4 → 1). Out 1–4: Common sent to that step's output, the others at 0 (1 → 4). Reset (rising) returns to step 1 at once; fewer Steps than the position: back to step 1. Beyond the A-151 (up only): Down and Pendulum, and Step — the position as a voltage (0, ⅓, ⅔, 1 V). Clocked by H sync, lines cycle through the inputs; by V sync, fields; by a divider, bands of lines. For the Sync splitter's sync pulses (below black) set Threshold to about −0.15 V.",
            &[port("in1", "In 1"), port("in2", "In 2"), port("in3", "In 3"), port("in4", "In 4"), port("clock", "Clock"), port("reset", "Reset"), port("common", "Common")],
            &[port("out", "Out"), port("out1", "Out 1"), port("out2", "Out 2"), port("out3", "Out 3"), port("out4", "Out 4"), port("step", "Step")],
            Some(0),
        ),
        ParamSet::new(vec![
            Param::int("steps", "Steps", 2, 4, 4),
            Param::choice("dir", "Direction", &["Up", "Down", "Pendulum"], 0),
            Param::float("thr", "Threshold", -1.0, 2.0, 0.5, "V"),
        ]),
        SeqSwitch::new(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::standard::System;

    /// Runs `k` over `x` with knobs `p` as the block path and as the sample path (one Tick
    /// per sample, inputs `has`); the outputs (`nout` of them) must agree bit for bit.
    fn both_paths<K: Kernel + Clone>(k: &K, x: &[Vec<f32>], has: &[bool], p: &[f32], nout: usize, std: &Standard) -> Vec<Vec<f32>> {
        let r = Raster::new(std);
        let n = x[0].len();
        let (mut kb, mut ks) = (k.clone(), k.clone());
        kb.begin(std, &r, 0, 0, &ParamSet::default());
        ks.begin(std, &r, 0, 0, &ParamSet::default());
        let mut out = vec![vec![0.0f32; n]; nout];
        for c in (0..n).step_by(700) {
            let e = (c + 700).min(n);
            let ins: Vec<&[f32]> = x.iter().map(|v| &v[c..e]).collect();
            let mut o: Vec<Vec<f32>> = vec![vec![0.0; e - c]; nout];
            {
                let mut om: Vec<&mut [f32]> = o.iter_mut().map(|v| &mut v[..]).collect();
                let b = Blk::new(&r, c % (r.spl * r.lines), c as u64);
                kb.block(&b, has, &ins, p, &mut om);
            }
            for j in c..e {
                let mut t = Tick::default();
                for (i, v) in x.iter().enumerate() {
                    t.ins[i] = v[j];
                    t.has_in[i] = has[i];
                }
                t.p[..p.len()].copy_from_slice(p);
                t.abs = j as u64;
                let q = j % (r.spl * r.lines);
                (t.line, t.x) = (q / r.spl, q % r.spl);
                ks.sample(&mut t, &r);
                for k in 0..nout {
                    assert_eq!(t.outs[k].to_bits(), o[k][j - c].to_bits(), "output {k} sample {j}");
                    out[k][j] = o[k][j - c];
                }
            }
        }
        out
    }

    /// Slew: 1 µs / V up and 4 µs / V down at the NTSC rate take 1 and 4 µs a volt (± a
    /// sample); RC τ = 1 µs gives 1 − e^(−t/τ); slow settings reach their targets (f64: PAL
    /// at 1 s / V passes 1 V; τ 0.1 s within 1 mV of 0.7 V after 1 s); a step the rate allows
    /// lands exactly, with no opposite gate after it; NaN holds; the paths agree.
    #[test]
    fn slew_rates() {
        let std = Standard::new(System::NtscM);
        let mut s = Slew::new();
        s.reset(&std);
        let run = |s: &mut Slew, x: f32, n: usize, exp: bool| -> Vec<[f32; 3]> {
            (0..n)
                .map(|_| {
                    let (r, f) = Slew::gates(s.y, x);
                    s.y = Slew::next(s.y, x, s.up, s.dn, exp);
                    [s.y as f32, r, f]
                })
                .collect()
        };
        s.coeffs(1e-6, 4e-6, false);
        let up = run(&mut s, 1.0, 40, false);
        let n_up = up.iter().position(|v| v[0] >= 1.0).unwrap() + 1;
        assert!((n_up as f64 - 1e-6 * std.fs).abs() <= 1.0, "rise took {n_up} samples");
        let dn = run(&mut s, 0.0, 80, false);
        let n_dn = dn.iter().position(|v| v[0] <= 0.0).unwrap() + 1;
        assert!((n_dn as f64 - 4e-6 * std.fs).abs() <= 1.0, "fall took {n_dn} samples");
        s.coeffs(1e-6, 1e-6, true);
        s.y = 0.0;
        let e = run(&mut s, 1.0, 14, true);
        let want = 1.0 - (-14.0 / (1e-6 * std.fs)).exp();
        assert!((e[13][0] as f64 - want).abs() < 1e-6, "RC after 14 samples {} wanted {want}", e[13][0]);
        // slow settings, f64
        let pal = Standard::new(System::PalBG);
        let mut s = Slew::new();
        s.reset(&pal);
        s.coeffs(1.0, 1.0, false);
        let y = run(&mut s, 1.2, (1.1 * pal.fs) as usize, false).last().unwrap()[0];
        assert!(y > 1.09, "1 s / V after 1.1 s: {y}");
        s.y = 0.0;
        s.coeffs(0.1, 0.1, true);
        let y = run(&mut s, 0.7, pal.fs as usize, true).last().unwrap()[0];
        assert!((y - 0.7).abs() < 1e-3, "τ 0.1 s after 1 s: {y}");
        // an allowed step lands exactly; no gate the other way after it
        let mut s = Slew::new();
        s.reset(&std);
        s.coeffs(1e-7, 1e-7, false);
        s.y = 0.714_285_7;
        let v = run(&mut s, 0.053_571_43, 3, false);
        assert_eq!(v[0][0], 0.053_571_43, "landed");
        assert_eq!((v[1][1], v[1][2]), (0.0, 0.0), "no gate after landing");
        // NaN holds the output
        let h = run(&mut s, f32::NAN, 2, false);
        assert_eq!(h[1][0], 0.053_571_43);
        // the paths
        let x: Vec<f32> = (0..5000).map(|k| ((k / 300) % 2) as f32 * 0.8 + (k as f32 * 0.37).sin() * 0.05).collect();
        for shape in [0.0f32, 1.0] {
            both_paths(&Slew::new(), &[x.clone()], &[true], &[1e-6, 3e-6, shape], 3, &std);
        }
    }

    /// Integrator: reset each line, bias 1 V, ∫ time = the active line → 1 V at its end; a
    /// long setting keeps integrating (f64: ∫ time 1 s, 0.5 V, 2 s → 0.99 V with the 100 s
    /// leak); at the rail it winds up (+1 V into 10 µs for 100 µs, then −1 V: off the rail
    /// τ·ln 2 later). Differentiator: a 0.1 V step's pulse has the area τd × 0.1 V; a 1 V
    /// step into 10 µs saturates for 2.2 µs (the capacitor charging through Rs + Rf), its
    /// area ~9 µV·s. NaN: `begin` starts again. The paths agree.
    #[test]
    fn integrator_and_differentiator() {
        let std = Standard::new(System::NtscM);
        let r = Raster::new(&std);
        let dt = 1.0 / std.fs;
        let mk = |p: &[f32]| {
            let mut k = DiffInt::new();
            k.reset(&std);
            k.coeffs(p);
            k
        };
        let act = (r.act1 - r.act0) as f64 / std.fs;
        let mut k = mk(&[1e-7, 4e6, 0.0, act as f32, 100.0, 1.0, 1.0]);
        let mut last = 0.0;
        for x in 0..r.act1 {
            last = k.int(0.0, 1.0, DiffInt::held(&r, 100, x, 1, 0.0));
        }
        assert!((last - 1.0).abs() < 2e-3, "ramp ends at {last}");
        let mut k = mk(&[1e-7, 4e6, 0.0, 1.0, 100.0, 0.0, 0.0]);
        for _ in 0..(2.0 * std.fs) as usize {
            last = k.int(0.5, 0.0, false);
        }
        let want = 0.5 * 100.0 * (1.0 - (-2.0f64 / 100.0).exp());
        assert!((last - want).abs() < 1e-3, "2 s at 1 s: {last}, wanted {want}");
        let mut k = mk(&[1e-7, 4e6, 0.0, 1e-5, 100.0, 0.0, 0.0]);
        for _ in 0..(100e-6 * std.fs) as usize {
            k.int(1.0, 0.0, false);
        }
        let off = (0..2000).position(|_| k.int(-1.0, 0.0, false) < 4.0).unwrap() as f64 * dt;
        assert!((off - 1e-5 * 2f64.ln()).abs() < 2.0 * dt, "off the rail after {off:e} s");
        let mut k = mk(&[1e-7, 4e6, 0.0, 1.0, 100.0, 0.0, 0.0]);
        let area: f64 = (0..200).map(|_| k.diff(0.1) * dt).sum();
        assert!((area - 1e-8).abs() < 1e-10, "pulse area {area:e}");
        let mut k = mk(&[1e-5, 4e6, 0.0, 1.0, 100.0, 0.0, 0.0]);
        let d: Vec<f64> = (0..3000).map(|_| k.diff(1.0)).collect();
        let held = d.iter().take_while(|v| **v >= RAIL as f64).count();
        let area: f64 = d.iter().sum::<f64>() * dt;
        assert!((29..=34).contains(&held), "at the rail {held} samples");
        assert!((area - 9.0e-6).abs() < 0.3e-6, "saturated pulse area {area:e}");
        // NaN, then begin
        let mut k = mk(&[1e-7, 4e6, 0.0, 1e-5, 100.0, 0.0, 0.0]);
        k.diff(f32::NAN);
        k.int(f32::NAN, 0.0, false);
        k.begin(&std, &r, 0, 0, &ParamSet::default());
        assert!(k.diff(0.0).is_finite() && k.int(0.0, 0.0, false).is_finite());
        let n = 3 * r.spl;
        let x: Vec<f32> = (0..n).map(|j| ((j / 37) % 3) as f32 * 0.4).collect();
        let rst: Vec<f32> = (0..n).map(|j| ((j / 500) % 2) as f32).collect();
        for mode in [0.0f32, 1.0, 3.0] {
            both_paths(&DiffInt::new(), &[x.clone(), rst.clone()], &[true, true], &[2e-6, 2e6, 1.0, 2e-5, 1e-3, mode, 0.2], 2, &std);
        }
    }

    /// Clock pulses (0 / 1 V, 2 samples high, 2 low) → the rising edges at 0, 4, 8…
    fn clocks(n: usize) -> Vec<f32> {
        (0..n).map(|j| if j % 4 < 2 { 1.0 } else { 0.0 }).collect()
    }

    /// Divider: Square ÷4 — low for clocks 1–2, high for 3–4 (a binary counter's Q2); Pulse ÷3
    /// — high for the whole first clock period of every three; every gate's truth table; the
    /// reset holds while high (clocks ignored, none counted at its release); Clock B follows A
    /// unpatched; a noisy ramp makes one edge (Schmitt inputs); the paths agree.
    #[test]
    fn divider_counts() {
        let std = Standard::new(System::NtscM);
        let z = vec![0.0f32; 48];
        let c = clocks(48);
        let has = [true, false, false, false];
        let o = both_paths(&Logic::new(), &[c.clone(), z.clone(), z.clone(), z.clone()], &has, &[4.0, 4.0, 0.0, 0.0, 0.5], 3, &std);
        // (the first sample primes: its edge is not counted)
        let a: Vec<f32> = (0..12).map(|i| o[0][4 * i + 1]).collect();
        assert_eq!(a, vec![0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0], "÷4 square");
        assert_eq!(o[1], o[0], "B normalled to A");
        let o = both_paths(&Logic::new(), &[c.clone(), z.clone(), z.clone(), z.clone()], &has, &[3.0, 3.0, 1.0, 0.0, 0.5], 3, &std);
        let a: Vec<f32> = (0..12).map(|i| o[0][4 * i + 1]).collect();
        assert_eq!(a, vec![1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0], "÷3 pulse");
        // truth tables: A ÷2 square against B ÷4 square (A: 0 1 0 1, B: 0 0 1 1 per clock)
        for (op, want) in [(0, [0, 0, 0, 1]), (1, [0, 1, 1, 1]), (2, [0, 1, 1, 0]), (3, [1, 1, 1, 0]), (4, [1, 0, 0, 0]), (5, [1, 0, 0, 1])] {
            let o = both_paths(&Logic::new(), &[c.clone(), z.clone(), z.clone(), z.clone()], &has, &[2.0, 4.0, 0.0, op as f32, 0.5], 3, &std);
            let g: Vec<u8> = (4..8).map(|i| o[2][4 * i + 1] as u8).collect();
            assert_eq!(g, want.to_vec(), "gate {op}");
        }
        // reset held over clocks 3–6, the clock high when it lets go
        let rst: Vec<f32> = (0..48).map(|j| if (12..26).contains(&j) { 1.0 } else { 0.0 }).collect();
        let o = both_paths(&Logic::new(), &[c.clone(), z.clone(), rst, z.clone()], &[true, false, true, false], &[2.0, 2.0, 0.0, 0.0, 0.5], 3, &std);
        let a: Vec<f32> = (0..12).map(|i| o[0][4 * i + 1]).collect();
        assert_eq!(a, vec![0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0], "reset holds");
        // a slow noisy ramp through the threshold: one count
        let ramp: Vec<f32> = (0..4000).map(|j| j as f32 / 4000.0 + [0.02, -0.02, 0.0][j % 3]).collect();
        let z4 = vec![0.0f32; 4000];
        let o = both_paths(&Logic::new(), &[ramp, z4.clone(), z4.clone(), z4], &has, &[1.0, 1.0, 0.0, 0.0, 0.5], 3, &std);
        let edges = o[0].windows(2).filter(|w| w[0] < 0.5 && w[1] > 0.5).count();
        assert_eq!(edges, 1, "one edge from a noisy ramp");
    }

    /// Sequential switch: four steps up, Out the step's input, the step's Out carries Common,
    /// Step 0, ⅓, ⅔, 1 V; a reset and a clock in the same sample: step 1; fewer steps than the
    /// position: step 1; a clock high at the start is no edge; pendulum and down; the paths
    /// agree.
    #[test]
    fn sequential_switch_steps() {
        let std = Standard::new(System::NtscM);
        let n = 40;
        let ins: Vec<Vec<f32>> = (1..=4).map(|k| vec![10.0 * k as f32; n]).collect();
        let com = vec![7.0f32; n];
        let z = vec![0.0f32; n];
        let mut c = clocks(n);
        c[0] = 1.0;
        let all = |clk: &Vec<f32>, rst: &Vec<f32>| -> Vec<Vec<f32>> { ins.iter().cloned().chain([clk.clone(), rst.clone(), com.clone()]).collect() };
        let has = [true; 7];
        let o = both_paths(&SeqSwitch::new(), &all(&c, &z), &has, &[4.0, 0.0, 0.5], 6, &std);
        let outs: Vec<f32> = (0..6).map(|i| o[0][4 * i + 1]).collect();
        assert_eq!(outs, vec![10.0, 20.0, 30.0, 40.0, 10.0, 20.0], "up (no edge at the start)");
        assert_eq!((o[2][5], o[1][5], o[5][5]), (7.0, 0.0, 1.0 / 3.0), "Common on Out 2, Step ⅓");
        // reset together with a clock edge
        let rst: Vec<f32> = (0..n).map(|j| if (16..18).contains(&j) { 1.0 } else { 0.0 }).collect();
        let o = both_paths(&SeqSwitch::new(), &all(&c, &rst), &has, &[4.0, 0.0, 0.5], 6, &std);
        assert_eq!(o[0][17], 10.0, "reset wins");
        // steps lowered under the position
        let mut s = SeqSwitch::new();
        for j in 0..14 {
            s.update(c[j], 0.0, [true, true], 4, 0, 0.5);
        }
        assert_eq!(s.step, 3);
        s.update(0.0, 0.0, [true, true], 2, 0, 0.5);
        assert_eq!(s.step, 0, "back to step 1");
        for (mode, want) in [(2.0f32, vec![10.0, 20.0, 30.0, 20.0, 10.0, 20.0]), (1.0, vec![10.0, 30.0, 20.0, 10.0, 30.0, 20.0])] {
            let o = both_paths(&SeqSwitch::new(), &all(&c, &z), &has, &[3.0, mode, 0.5], 6, &std);
            let outs: Vec<f32> = (0..6).map(|i| o[0][4 * i + 1]).collect();
            assert_eq!(outs, want, "direction {mode}");
        }
    }
}
