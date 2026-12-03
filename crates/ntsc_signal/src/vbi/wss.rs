//! Wide Screen Signalling, ETSI EN 300 294 (625-line, line 23 first half).
//!
//! 5 MHz elementary clock (200 ns elements), 500 mV, starting 11.0 µs after
//! 0H: 29-element run-in, 24-element start code, 14 data bits b0..b13 each
//! bi-phase coded in 6 elements ('1' = 111000, '0' = 000111). Total 137
//! elements = 27.4 µs. Edges are raised-cosine with a full transition
//! width of one element (spectrum ≲ 5 MHz).

use super::{sample_times, Pulse};
use ntsc_base::dsp::rc_step;
use ntsc_base::standard::Standard;

pub const RUN_IN: u32 = 0x1F1C_71C7; // 29 elements, MSB first
pub const START: u32 = 0x1E_3C1F; // 24 elements, MSB first
/// b0..b13: group 1 = 0001 ("4:3 full format", b3 = odd parity), rest 0
/// (camera mode, standard PAL, no helper, no subtitles, no surround,
/// no copyright assertion, copying not restricted).
pub const DATA_4_3: [u8; 14] = [0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];

pub fn elements(data: &[u8; 14]) -> Vec<u8> {
    let mut e = Vec::with_capacity(137);
    for i in (0..29).rev() {
        e.push(((RUN_IN >> i) & 1) as u8);
    }
    for i in (0..24).rev() {
        e.push(((START >> i) & 1) as u8);
    }
    for &b in data {
        let pat = if b != 0 { [1, 1, 1, 0, 0, 0] } else { [0, 0, 0, 1, 1, 1] };
        e.extend_from_slice(&pat);
    }
    e
}

pub struct WssTmpl {
    wave: Pulse,
}

impl WssTmpl {
    pub fn build(std: &Standard) -> Self {
        let te = 200e-9;
        let t_start = 11.0e-6;
        let amp = 0.5 * std.v_white as f64 / 0.7;
        let rise = 0.59 * te; // full raised-cosine transition = one element
        let el = elements(&DATA_4_3);
        let ts = sample_times(std);
        let mut v = vec![0f32; std.spl];
        // sum of level changes at element boundaries
        let mut prev = 0u8;
        let mut edges: Vec<(f64, f64)> = Vec::new();
        for (j, &b) in el.iter().chain(std::iter::once(&0u8)).enumerate() {
            if b != prev {
                edges.push((t_start + j as f64 * te, b as f64 - prev as f64));
                prev = b;
            }
        }
        for (o, &t) in v.iter_mut().zip(&ts) {
            let mut s = 0.0;
            for &(te0, d) in &edges {
                s += d * rc_step(t - te0, rise);
            }
            *o = (amp * s) as f32;
        }
        WssTmpl { wave: Pulse::from_line(&v) }
    }
    pub fn render(&self, line: &mut [f32]) {
        self.wave.add_to(line);
    }
}
