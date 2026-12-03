//! Broadcast standard definitions: timing, levels, line structure, RF plan.
//!
//! Every time value is in seconds relative to 0H (the 50% point of the
//! leading edge of the line's horizontal sync). Levels are volts into 75 ohm
//! (blanking = 0 V).

#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum System {
    NtscM,
    NtscJ,
    Ntsc443,
    PalBG,
    PalI,
    PalM,
    PalN,
    SecamBG,
    SecamDK,
    SecamL,
}

impl System {
    pub const ALL: [System; 10] = [
        System::NtscM,
        System::NtscJ,
        System::Ntsc443,
        System::PalBG,
        System::PalI,
        System::PalM,
        System::PalN,
        System::SecamBG,
        System::SecamDK,
        System::SecamL,
    ];
    pub fn label(self) -> &'static str {
        match self {
            System::NtscM => "NTSC-M",
            System::NtscJ => "NTSC-J",
            System::Ntsc443 => "NTSC-4.43",
            System::PalBG => "PAL-B/G",
            System::PalI => "PAL-I",
            System::PalM => "PAL-M",
            System::PalN => "PAL-N (Nc)",
            System::SecamBG => "SECAM-B/G",
            System::SecamDK => "SECAM-D/K",
            System::SecamL => "SECAM-L",
        }
    }

    /// A system from a typed name: the label ("PAL-N (Nc)"), case and
    /// punctuation ignored, or one of its short forms ("PAL-N", "PAL-Nc",
    /// "PAL-BG", "pal-b", "secam-k"), or a prefix that names only one
    /// ("ntsc4" → NTSC-4.43). Err: the valid names.
    pub fn parse(name: &str) -> Result<System, String> {
        let norm = |s: &str| s.chars().filter(|c| c.is_ascii_alphanumeric()).collect::<String>().to_ascii_lowercase();
        let q = norm(name);
        // short forms: "X-A/B" → X-A, X-B; "X-N (Nc)" → X-N, X-Nc
        let forms = |sys: System| -> Vec<String> {
            let l = sys.label();
            let mut v = vec![norm(l)];
            if let Some((base, rest)) = l.split_once('-') {
                let rest = rest.replace(')', "");
                for part in rest.split(['/', '(']) {
                    v.push(norm(&format!("{base}{part}")));
                }
            }
            v
        };
        if !q.is_empty() {
            if let Some(&s) = System::ALL.iter().find(|&&s| forms(s).contains(&q)) {
                return Ok(s);
            }
            let pre: Vec<System> = System::ALL.iter().copied().filter(|&s| norm(s.label()).starts_with(&q)).collect();
            if pre.len() == 1 {
                return Ok(pre[0]);
            }
            if pre.len() > 1 {
                let names: Vec<&str> = pre.iter().map(|s| s.label()).collect();
                return Err(format!("ambiguous system {name:?}: {}", names.join(", ")));
            }
        }
        let names: Vec<&str> = System::ALL.iter().map(|s| s.label()).collect();
        Err(format!("unknown system {name:?}; valid: {}", names.join(", ")))
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ColorSystem {
    Ntsc,
    Pal,
    Secam,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Scan {
    L525,
    L625,
}

/// Pulse at the start of a half-line.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Pulse {
    None = 0,
    HSync = 1,
    Eq = 2,
    Broad = 3,
}

/// Active-video gate type.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Gate {
    Full = 0,
    FirstHalf = 1,
    SecondHalf = 2,
}

#[derive(Clone, Copy, Debug)]
pub struct LineInfo {
    pub first: Pulse,
    pub second: Pulse,
    /// Colour burst (NTSC/PAL) or back-porch rest carrier (SECAM) present.
    pub burst: bool,
    /// (output image row, gate)
    pub video: Option<(usize, Gate)>,
}

#[derive(Clone, Debug)]
pub struct Standard {
    pub system: System,
    pub color: ColorSystem,
    pub scan: Scan,
    pub name: &'static str,
    /// Lines per frame (525 / 625).
    pub lines: usize,
    /// Samples per line (even, so half-lines are integer).
    pub spl: usize,
    /// Samples in a line buffer before 0H (front porch tail).
    pub lead: usize,
    pub fs: f64,
    pub fh: f64,
    pub fsc: f64,
    /// Subcarrier cycles per sample = sc_num / sc_den (exact rational).
    pub sc_num: u64,
    pub sc_den: u64,
    pub frame_rate: f64,
    pub field_rate: f64,
    pub hsync_w: f64,
    pub eq_w: f64,
    pub broad_w: f64,
    pub sync_rise: f64,
    pub blank_rise: f64,
    pub burst_start: f64,
    pub burst_cycles: f64,
    pub burst_rise: f64,
    pub active_start: f64,
    pub active_end: f64,
    /// Rec.601 pixel 0 time and pixel clock.
    pub pix_start: f64,
    pub pix_rate: f64,
    pub width: usize,
    pub height: usize,
    pub v_sync: f32,
    pub v_black: f32,
    pub v_white: f32,
    /// Default setup (pedestal) as a fraction of white (0.075 for 7.5 IRE).
    pub setup: f32,
    /// Burst peak amplitude (V).
    pub burst_amp: f32,
    pub luma_bw: f64,
    /// I (NTSC) or U/V (PAL) bandwidth.
    pub chroma_bw_wide: f64,
    /// SECAM rest frequencies (Db line, Dr line) and deviations.
    pub secam_fob: f64,
    pub secam_for: f64,
    pub secam_dfob: f64,
    pub secam_dfor: f64,
    /// Lines between comb taps with inverted subcarrier (1 NTSC, 2 PAL, 0 none).
    pub comb_lines: usize,
    /// Half-line index (0-based from line 1) of the first broad pulse, per field.
    pub broad_h: [usize; 2],
    /// First line with a normal H sync after vertical sync, per field.
    pub first_hsync_line: [usize; 2],
    /// Active lines per field: (first, last, row offset); row = 2*(L-first)+off.
    pub active: [(usize, usize, usize); 2],
    /// Output row = half-lines since the first broad pulse of the field - row_base_half.
    pub row_base_half: f64,
    // ---- RF plan (relative to the vision carrier) ----
    pub sound_offset: f64,
    pub sound_fm: bool,
    pub sound_dev: f64,
    /// Audio pre-emphasis time constant (s).
    pub sound_preemph: f64,
    pub vsb_lower: f64,
    pub rf_video_bw: f64,
    pub channel_width: f64,
    pub positive_mod: bool,
}

/// Exact rational helper.
fn gcd(a: u128, b: u128) -> u128 {
    if b == 0 { a } else { gcd(b, a % b) }
}

fn ratio(num: u128, den: u128) -> (u64, u64) {
    let g = gcd(num, den);
    let (n, d) = (num / g, den / g);
    // Fits in u64 for every standard defined here.
    (n as u64, d as u64)
}

impl Standard {
    pub fn new(system: System) -> Self {
        let (scan, color) = match system {
            System::NtscM | System::NtscJ | System::Ntsc443 => (Scan::L525, ColorSystem::Ntsc),
            System::PalM => (Scan::L525, ColorSystem::Pal),
            System::PalBG | System::PalI | System::PalN => (Scan::L625, ColorSystem::Pal),
            System::SecamBG | System::SecamDK | System::SecamL => (Scan::L625, ColorSystem::Secam),
        };
        let mut s = match scan {
            Scan::L525 => Self::base_525(),
            Scan::L625 => Self::base_625(),
        };
        s.system = system;
        s.color = color;
        s.name = system.label();

        // fH as a rational (Hz), fs = spl * fH.
        let (fhn, fhd): (u128, u128) = match scan {
            Scan::L525 => (4_500_000, 286),
            Scan::L625 => (15_625, 1),
        };
        let spl = s.spl as u128;
        // Subcarrier: either k*fH (kn/kd) or absolute (an/ad Hz).
        enum Sc {
            Mul(u128, u128),
            Abs(u128, u128),
        }
        let sc = match system {
            System::NtscM | System::NtscJ => Sc::Mul(455, 2),
            System::PalM => Sc::Mul(909, 4),
            System::Ntsc443 | System::PalBG | System::PalI => Sc::Abs(17_734_475, 4),
            System::PalN => Sc::Abs(14_328_225, 4),
            System::SecamBG | System::SecamDK | System::SecamL => Sc::Abs(4_250_000, 1),
        };
        let (n, d) = match sc {
            Sc::Mul(kn, kd) => ratio(kn, kd * spl),
            Sc::Abs(an, ad) => ratio(an * fhd, ad * spl * fhn),
        };
        s.sc_num = n;
        s.sc_den = d;
        s.fsc = s.fs * n as f64 / d as f64;

        match system {
            System::NtscM => {}
            System::NtscJ => s.setup = 0.0,
            System::Ntsc443 => {
                s.burst_cycles = 10.0;
                // NTSC-4.43 only exists as the output of multi-standard
                // VCRs / players in PAL countries; their RF modulator puts
                // it on a B/G channel (5 MHz video, 5.5 MHz FM sound) — an
                // M channel (4.2 MHz) would cut the 4.43 MHz chroma off.
                s.luma_bw = 5.0e6;
                s.sound_offset = 5.5e6;
                s.sound_dev = 50e3;
                s.sound_preemph = 50e-6;
                s.vsb_lower = 0.75e6;
                s.rf_video_bw = 5.0e6;
                s.channel_width = 7.0e6;
            }
            System::PalM => {
                // 525 IRE levels and 20 IRE burst kept from base_525.
                s.burst_start = 5.8e-6;
                s.burst_cycles = 9.0;
                s.comb_lines = 2;
            }
            System::PalBG => {}
            System::PalI => {
                s.luma_bw = 5.5e6;
                // (v0.8.136, critic) BT.470: 5.9996 MHz ± 0.5 kHz (exactly 384 fH at 6.0 MHz,
                // which froze the sound's beat pattern on the picture)
                s.sound_offset = 5.9996e6;
                s.vsb_lower = 1.25e6;
                s.rf_video_bw = 5.5e6;
                s.channel_width = 8.0e6;
            }
            System::PalN => {
                s.luma_bw = 4.2e6;
                s.burst_cycles = 9.0;
                s.sound_offset = 4.5e6;
                s.sound_dev = 25e3;
                s.sound_preemph = 75e-6;
                s.rf_video_bw = 4.2e6;
                s.channel_width = 6.0e6;
            }
            System::SecamBG => {}
            System::SecamDK => {
                s.luma_bw = 6.0e6;
                s.sound_offset = 6.5e6;
                s.rf_video_bw = 6.0e6;
                s.channel_width = 8.0e6;
            }
            System::SecamL => {
                s.luma_bw = 6.0e6;
                s.sound_offset = 6.5e6;
                s.sound_fm = false;
                s.vsb_lower = 1.25e6;
                s.rf_video_bw = 6.0e6;
                s.channel_width = 8.0e6;
                s.positive_mod = true;
            }
        }
        if color == ColorSystem::Secam {
            s.comb_lines = 0;
        }
        if color == ColorSystem::Ntsc && system == System::Ntsc443 {
            s.comb_lines = 0; // 4.43 MHz is not a half-line multiple of 525-line fH
        }
        s.set_setup(s.setup);
        s
    }

    fn base_525() -> Self {
        let fh = 4.5e6 / 286.0;
        let spl = 910usize;
        let fs = fh * spl as f64;
        let ire = 1.0f32 / 140.0;
        let h = 1.0 / fh;
        Standard {
            system: System::NtscM,
            color: ColorSystem::Ntsc,
            scan: Scan::L525,
            name: "NTSC-M",
            lines: 525,
            spl,
            lead: 12,
            fs,
            fh,
            fsc: 0.0,
            sc_num: 1,
            sc_den: 4,
            frame_rate: fh / 525.0,
            field_rate: fh / 262.5,
            hsync_w: 4.7e-6,
            eq_w: 2.3e-6,
            broad_w: h / 2.0 - 4.7e-6,
            sync_rise: 140e-9,
            blank_rise: 140e-9,
            burst_start: 5.3e-6,
            burst_cycles: 9.0,
            burst_rise: 300e-9,
            active_start: 9.4e-6,
            active_end: h - 1.5e-6,
            pix_start: 122.0 / 13.5e6,
            pix_rate: 13.5e6,
            width: 720,
            height: 480,
            v_sync: -40.0 * ire,
            v_black: 7.5 * ire,
            v_white: 100.0 * ire,
            setup: 0.075,
            burst_amp: 20.0 * ire,
            luma_bw: 4.2e6,
            chroma_bw_wide: 1.3e6,
            secam_fob: 4.25e6,
            secam_for: 4.40625e6,
            secam_dfob: 230e3,
            secam_dfor: 280e3,
            comb_lines: 1,
            broad_h: [6, 531],
            first_hsync_line: [10, 273],
            active: [(23, 262, 1), (285, 524, 0)],
            row_base_half: 37.0,
            sound_offset: 4.5e6,
            sound_fm: true,
            sound_dev: 25e3,
            sound_preemph: 75e-6,
            vsb_lower: 0.75e6,
            rf_video_bw: 4.2e6,
            channel_width: 6.0e6,
            positive_mod: false,
        }
    }

    fn base_625() -> Self {
        let fh = 15625.0;
        let spl = 1136usize;
        let fs = fh * spl as f64;
        let h = 1.0 / fh;
        Standard {
            system: System::PalBG,
            color: ColorSystem::Pal,
            scan: Scan::L625,
            name: "PAL-B/G",
            lines: 625,
            spl,
            lead: 12,
            fs,
            fh,
            fsc: 0.0,
            sc_num: 1,
            sc_den: 4,
            frame_rate: 25.0,
            field_rate: 50.0,
            hsync_w: 4.7e-6,
            eq_w: 2.35e-6,
            broad_w: h / 2.0 - 4.7e-6,
            sync_rise: 200e-9,
            blank_rise: 300e-9,
            burst_start: 5.6e-6,
            burst_cycles: 10.0,
            burst_rise: 300e-9,
            active_start: 10.4e-6,
            active_end: h - 1.65e-6,
            pix_start: 132.0 / 13.5e6,
            pix_rate: 13.5e6,
            width: 720,
            height: 576,
            v_sync: -0.3,
            v_black: 0.0,
            v_white: 0.7,
            setup: 0.0,
            burst_amp: 0.15,
            luma_bw: 5.0e6,
            chroma_bw_wide: 1.3e6,
            secam_fob: 4.25e6,
            secam_for: 4.40625e6,
            secam_dfob: 230e3,
            secam_dfor: 280e3,
            comb_lines: 2,
            broad_h: [0, 625],
            first_hsync_line: [6, 319],
            active: [(23, 310, 0), (336, 623, 1)],
            row_base_half: 44.0,
            sound_offset: 5.5e6,
            sound_fm: true,
            sound_dev: 50e3,
            sound_preemph: 50e-6,
            vsb_lower: 0.75e6,
            rf_video_bw: 5.0e6,
            channel_width: 7.0e6,
            positive_mod: false,
        }
    }

    /// Set the pedestal (fraction of white) and recompute the black level.
    pub fn set_setup(&mut self, setup: f32) {
        self.setup = setup;
        self.v_black = setup * self.v_white;
    }

    pub fn samples_per_frame(&self) -> usize {
        self.spl * self.lines
    }

    pub fn samples_per_field(&self) -> f64 {
        self.samples_per_frame() as f64 * 0.5
    }

    /// Exact subcarrier phase (fraction of a cycle, 0..1) at absolute sample n.
    #[inline]
    pub fn sc_phase(&self, n: u64) -> f64 {
        let r = (n as u128 * self.sc_num as u128) % self.sc_den as u128;
        r as f64 / self.sc_den as f64
    }

    /// Time (s) of sample k within a line buffer, relative to 0H.
    #[inline]
    pub fn t_of(&self, k: f64) -> f64 {
        (k - self.lead as f64) / self.fs
    }

    /// Line alternation (+1/-1): PAL V-switch, SECAM Db/Dr sequence.
    #[inline]
    pub fn pal_vswitch(&self, frame: u64, line_idx: usize) -> f32 {
        if (frame * self.lines as u64 + line_idx as u64).is_multiple_of(2) { 1.0 } else { -1.0 }
    }

    fn half_pulse(&self, h: usize) -> Pulse {
        match self.scan {
            Scan::L525 => match h {
                0..=5 | 12..=17 | 525..=530 | 537..=542 => Pulse::Eq,
                6..=11 | 531..=536 => Pulse::Broad,
                543 => Pulse::None,
                _ if h.is_multiple_of(2) => Pulse::HSync,
                _ => Pulse::None,
            },
            Scan::L625 => match h {
                1245..=1249 | 5..=9 | 620..=624 | 630..=634 => Pulse::Eq,
                0..=4 | 625..=629 => Pulse::Broad,
                635 => Pulse::None,
                _ if h.is_multiple_of(2) => Pulse::HSync,
                _ => Pulse::None,
            },
        }
    }

    /// Output row for line L (1-based), if it carries picture.
    pub fn row_of(&self, l: usize) -> Option<usize> {
        for &(a, b, off) in &self.active {
            if l >= a && l <= b {
                return Some(2 * (l - a) + off);
            }
        }
        None
    }

    /// Field (0/1) a line belongs to.
    pub fn field_of(&self, l: usize) -> usize {
        match self.scan {
            Scan::L525 => if (4..=265).contains(&l) { 0 } else { 1 },
            Scan::L625 => if l <= 312 { 0 } else { 1 },
        }
    }

    /// Line structure of a frame. `frame_parity` selects the PAL Bruch
    /// burst-blanking pattern (4-field sequence).
    pub fn line_table(&self, frame_parity: u64) -> Vec<LineInfo> {
        (1..=self.lines)
            .map(|l| {
                let h0 = 2 * (l - 1);
                let burst = match (self.scan, self.color) {
                    (_, ColorSystem::Secam) => (23..=310).contains(&l) || (336..=623).contains(&l),
                    (Scan::L525, ColorSystem::Ntsc) => (10..=263).contains(&l) || (273..=525).contains(&l),
                    (Scan::L525, _) => {
                        // PAL-M Bruch blanking (approximation of the 4-field sequence)
                        if frame_parity.is_multiple_of(2) {
                            !(l <= 9 || (260..=272).contains(&l))
                        } else {
                            !(l <= 10 || (261..=273).contains(&l))
                        }
                    }
                    (Scan::L625, _) => {
                        if frame_parity.is_multiple_of(2) {
                            !(l <= 6 || (310..=318).contains(&l) || l >= 623)
                        } else {
                            !(l <= 5 || (311..=319).contains(&l) || l >= 622)
                        }
                    }
                };
                let video = self.row_of(l).map(|r| {
                    let g = match (self.scan, l) {
                        (Scan::L625, 23) => Gate::SecondHalf,
                        (Scan::L625, 623) => Gate::FirstHalf,
                        _ => Gate::Full,
                    };
                    (r, g)
                });
                LineInfo { first: self.half_pulse(h0), second: self.half_pulse(h0 + 1), burst, video }
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Typed system names: labels, short forms, unique prefixes; an
    /// ambiguous or unknown name lists the valid ones.
    #[test]
    fn system_parse_aliases() {
        for s in System::ALL {
            assert_eq!(System::parse(s.label()), Ok(s));
            assert_eq!(System::parse(&s.label().to_lowercase()), Ok(s));
        }
        assert_eq!(System::parse("PAL-N"), Ok(System::PalN));
        assert_eq!(System::parse("pal-nc"), Ok(System::PalN));
        assert_eq!(System::parse("PAL-BG"), Ok(System::PalBG));
        assert_eq!(System::parse("pal-g"), Ok(System::PalBG));
        assert_eq!(System::parse("SECAM-K"), Ok(System::SecamDK));
        assert_eq!(System::parse("ntsc4"), Ok(System::Ntsc443));
        let e = System::parse("PAL").unwrap_err();
        assert!(e.contains("ambiguous") && e.contains("PAL-N (Nc)") && !e.contains("NTSC-M"), "{e}");
        let e = System::parse("foo").unwrap_err();
        assert!(e.contains("PAL-N (Nc)") && e.contains("NTSC-M"), "{e}");
        assert!(System::parse("").is_err());
        assert!(System::parse("SECAM-X").is_err());
    }
}
