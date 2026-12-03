//! EIA-608 / CEA-608 line-21 closed captions (47 CFR 15.119).
//!
//! Waveform (relative to 0H, T = 1/(32·fH) = 1.986 µs, 503.5 kbit/s):
//! * clock run-in: 7 cycles of an inverted-cosine sinusoid at 32·fH between
//!   blanking and 50 IRE; the 50 % point of its first rising edge is at
//!   10.5 µs (so it starts at 10.5 µs − T/4), the 50 % point of its last
//!   falling edge 12.91 µs (6.5 T) later;
//! * two '0' start bits (3.972 µs) and the '1' start bit whose leading edge
//!   is at 27.382 µs (= 10.5 µs + 8.5 T);
//! * 2 bytes, each 7 data bits LSB first + odd parity, NRZ, '1' = 50 IRE,
//!   '0' = blanking, raised-cosine edges (240 ns 10–90 %).
//!
//! Content: roll-up (RU3) captions of the configured text, CC1 (field 1).
//! Per caption row: RU3, CR, PAC(row 15, indent 0) — each sent twice in
//! consecutive frames like broadcast encoders do — then the text at two
//! characters per frame, then a few null pairs; the script repeats forever.

use super::{odd_parity, sample_times, Pulse};
use ntsc_base::dsp::rc_step;
use ntsc_base::standard::Standard;
use std::f64::consts::PI;

const RISE: f64 = 240e-9;

fn bit_t(std: &Standard) -> f64 {
    1.0 / (32.0 * std.fh)
}

/// Start of the run-in (its first trough), s after 0H.
fn runin_start(std: &Standard) -> f64 {
    10.5e-6 - 0.25 * bit_t(std)
}

pub struct CcTmpl {
    runin: Pulse,
    /// start bit + 16 data bits
    cells: Vec<Pulse>,
}

impl CcTmpl {
    pub fn build(std: &Standard) -> Self {
        let tt = bit_t(std);
        let hi = 0.5 * std.v_white as f64; // 50 IRE
        let ts = runin_start(std);
        let times = sample_times(std);
        let runin: Vec<f32> = times
            .iter()
            .map(|&t| {
                let u = t - ts;
                if u > 0.0 && u < 7.0 * tt {
                    (0.5 * hi * (1.0 - (2.0 * PI * u / tt).cos())) as f32
                } else {
                    0.0
                }
            })
            .collect();
        let tb = 10.5e-6 + 8.5 * tt;
        let cells = (0..17)
            .map(|j| {
                let (e0, e1) = (tb + j as f64 * tt, tb + (j + 1) as f64 * tt);
                let v: Vec<f32> =
                    times.iter().map(|&t| (hi * (rc_step(t - e0, RISE) - rc_step(t - e1, RISE))) as f32).collect();
                Pulse::from_line(&v)
            })
            .collect();
        CcTmpl { runin: Pulse::from_line(&runin), cells }
    }

    /// Render a byte pair (bytes already carry their parity bit).
    pub fn render(&self, line: &mut [f32], pair: (u8, u8)) {
        self.runin.add_to(line);
        self.cells[0].add_to(line);
        for i in 0..8 {
            if (pair.0 >> i) & 1 != 0 {
                self.cells[1 + i].add_to(line);
            }
            if (pair.1 >> i) & 1 != 0 {
                self.cells[9 + i].add_to(line);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// character sets

/// Special characters, 0x11 0x30..0x3F (index 9 = transparent space).
const SPECIAL: [char; 16] = ['®', '°', '½', '¿', '™', '¢', '£', '♪', 'à', '\u{a0}', 'è', 'â', 'ê', 'î', 'ô', 'û'];
/// Extended Spanish/French/misc, 0x12 0x20..0x3F.
const EXT12: [char; 32] = [
    'Á', 'É', 'Ó', 'Ú', 'Ü', 'ü', '‘', '¡', '*', '\'', '—', '©', '℠', '•', '“', '”', 'À', 'Â', 'Ç', 'È', 'Ê', 'Ë',
    'ë', 'Î', 'Ï', 'ï', 'Ô', 'Ù', 'ù', 'Û', '«', '»',
];
/// Extended Portuguese/German/Danish, 0x13 0x20..0x3F.
const EXT13: [char; 32] = [
    'Ã', 'ã', 'Í', 'Ì', 'ì', 'Ò', 'ò', 'Õ', 'õ', '{', '}', '\\', '^', '_', '|', '~', 'Ä', 'ä', 'Ö', 'ö', 'ß', '¥',
    '¤', '│', 'Å', 'å', 'Ø', 'ø', '┌', '┐', '└', '┘',
];

/// Basic character set code (0x20..0x7F) -> char.
fn basic_char(c: u8) -> char {
    match c {
        0x2A => 'á',
        0x5C => 'é',
        0x5E => 'í',
        0x5F => 'ó',
        0x60 => 'ú',
        0x7B => 'ç',
        0x7C => '÷',
        0x7D => 'Ñ',
        0x7E => 'ñ',
        0x7F => '█',
        _ => c as char,
    }
}

enum Tok {
    Basic(u8),
    /// control-range character pair (special / extended), with a basic
    /// fallback character sent first for extended ones
    Pair(u8, u8, Option<u8>),
}

fn tok_of(ch: char) -> Tok {
    if ch.is_ascii() && (ch as u8) >= 0x20 && !matches!(ch, '*' | '\\' | '^' | '_' | '`' | '{' | '|' | '}' | '~' | '\x7F') {
        return Tok::Basic(ch as u8);
    }
    for c in 0x20u8..=0x7F {
        if !(c as char).is_ascii_alphanumeric() && basic_char(c) == ch && basic_char(c) != c as char {
            return Tok::Basic(c);
        }
    }
    if let Some(i) = SPECIAL.iter().position(|&c| c == ch) {
        return Tok::Pair(0x11, 0x30 + i as u8, None);
    }
    let fallback = |ch: char| -> u8 {
        match ch {
            '_' => b'-',
            '\\' => b'/',
            '{' | '«' => b'(',
            '}' | '»' => b')',
            '|' | '│' => b'!',
            '*' | '•' => b'.',
            '‘' | '\'' => b'\'',
            '“' | '”' => b'"',
            c if c.is_alphabetic() => {
                // crude accent stripping for Latin letters
                let up = c.is_uppercase();
                let base = match c.to_lowercase().next().unwrap_or(c) {
                    'á' | 'à' | 'â' | 'ä' | 'ã' | 'å' => 'a',
                    'é' | 'è' | 'ê' | 'ë' => 'e',
                    'í' | 'ì' | 'î' | 'ï' => 'i',
                    'ó' | 'ò' | 'ô' | 'ö' | 'õ' | 'ø' => 'o',
                    'ú' | 'ù' | 'û' | 'ü' => 'u',
                    'ç' => 'c',
                    'ß' => 's',
                    o => o,
                };
                let b = if up { base.to_ascii_uppercase() } else { base };
                if b.is_ascii() { b as u8 } else { b' ' }
            }
            _ => b' ',
        }
    };
    if let Some(i) = EXT12.iter().position(|&c| c == ch) {
        return Tok::Pair(0x12, 0x20 + i as u8, Some(fallback(ch)));
    }
    if let Some(i) = EXT13.iter().position(|&c| c == ch) {
        return Tok::Pair(0x13, 0x20 + i as u8, Some(fallback(ch)));
    }
    Tok::Basic(b'?')
}

/// Word-wrap into caption rows of at most 32 columns.
fn wrap(text: &str) -> Vec<Vec<char>> {
    let mut rows: Vec<Vec<char>> = Vec::new();
    for para in text.split('\n') {
        let mut cur: Vec<char> = Vec::new();
        for word in para.split_whitespace() {
            let w: Vec<char> = word.chars().collect();
            for chunk in w.chunks(32) {
                if !cur.is_empty() && cur.len() + 1 + chunk.len() > 32 {
                    rows.push(std::mem::take(&mut cur));
                }
                if !cur.is_empty() {
                    cur.push(' ');
                }
                cur.extend_from_slice(chunk);
            }
        }
        if !cur.is_empty() {
            rows.push(cur);
        }
    }
    rows
}

const RU3: (u8, u8) = (0x14, 0x26);
const CR: (u8, u8) = (0x14, 0x2D);
const PAC15: (u8, u8) = (0x14, 0x70); // row 15, indent 0
const NULL: (u8, u8) = (0, 0);

/// The caption script (7-bit bytes, without parity), one pair per frame.
pub fn script(text: &str) -> Vec<(u8, u8)> {
    let rows = wrap(text);
    if rows.is_empty() {
        return vec![NULL];
    }
    let mut s = Vec::new();
    for row in rows {
        for c in [RU3, RU3, CR, CR, PAC15, PAC15] {
            s.push(c);
        }
        let mut pend: Option<u8> = None;
        let basic = |s: &mut Vec<(u8, u8)>, pend: &mut Option<u8>, b: u8| {
            if let Some(p) = pend.take() {
                s.push((p, b));
            } else {
                *pend = Some(b);
            }
        };
        for ch in row {
            match tok_of(ch) {
                Tok::Basic(b) => basic(&mut s, &mut pend, b),
                Tok::Pair(b1, b2, fb) => {
                    if let Some(f) = fb {
                        basic(&mut s, &mut pend, f);
                    }
                    if let Some(p) = pend.take() {
                        s.push((p, 0));
                    }
                    s.push((b1, b2));
                    s.push((b1, b2));
                }
            }
        }
        if let Some(p) = pend.take() {
            s.push((p, 0));
        }
        s.extend(std::iter::repeat_n(NULL, 4));
    }
    s
}

/// Byte pair (with odd parity) transmitted on line 21 of frame `frame`.
pub fn pair_for_frame(text: &str, frame: u64) -> (u8, u8) {
    let s = script(text);
    let (a, b) = s[(frame % s.len() as u64) as usize];
    (odd_parity(a), odd_parity(b))
}

// ---------------------------------------------------------------------------
// decoder

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Mode {
    None,
    PopOn,
    PaintOn,
    RollUp(usize),
    Text,
}

type Mem = [[char; 32]; 15];

/// EIA-608 caption decoder fed with field-1 line-21 waveforms.
pub struct CcDecoder {
    text: String,
    mode: Mode,
    base_row: usize,
    row: usize,
    col: usize,
    disp: Box<Mem>,
    nd: Box<Mem>,
    last_ctrl: Option<(u8, u8)>,
    chan: u8,
    /// Lines with a valid run-in / start bit, and pairs with a parity error.
    pub lines_ok: u64,
    pub parity_errors: u64,
    /// Erase rules (47 CFR 15.119(f): loss of valid data erases both
    /// memories). `loss_s`: continuous loss of the line-21 waveform before
    /// the memories are erased (Zilog Z86229 auto-blanks after 1.5 s);
    /// `erase_s`: no caption data for the selected channel for this long
    /// erases them too (Z86229 / CEA-608 C.9: 16 s, never less; 0 = off).
    pub loss_s: f64,
    pub erase_s: f64,
    /// Seconds since the last valid waveform / the last caption data.
    since_wave: f64,
    since_data: f64,
}

impl Default for CcDecoder {
    fn default() -> Self {
        CcDecoder {
            text: String::new(),
            mode: Mode::None,
            base_row: 15,
            row: 15,
            col: 0,
            disp: Box::new([[' '; 32]; 15]),
            nd: Box::new([[' '; 32]; 15]),
            last_ctrl: None,
            chan: 0,
            lines_ok: 0,
            parity_errors: 0,
            loss_s: 1.5,
            erase_s: 16.0,
            since_wave: 0.0,
            since_data: 0.0,
        }
    }
}

impl CcDecoder {
    pub fn new() -> Self {
        Self::default()
    }

    /// `samples`: the line's samples; `t0`: fractional index of 0H in
    /// `samples`; `blank`: measured blanking level (V); `white`: nominal
    /// white − blanking at the input (V; the receiver's AGC applied: only
    /// for the slicer's sensitivity floor). The slicing level is the
    /// run-in's mean (midway between blanking and 50 IRE).
    pub fn feed_line(&mut self, std: &Standard, samples: &[f32], t0: f64, blank: f32, white: f32) {
        if let Some((b1, b2)) = slice_line(std, samples, t0, blank, white) {
            self.lines_ok += 1;
            // valid data (both bytes with odd parity) keeps the captions:
            // a line that merely passed the run-in test does not hold off
            // the loss-of-data erase (47 CFR 15.119(f))
            if b1.count_ones() % 2 == 1 && b2.count_ones() % 2 == 1 {
                self.since_wave = 0.0;
            }
            self.feed_pair(b1, b2);
        }
    }

    /// Erase both caption memories and the display (channel / input
    /// change, loss of valid data). The caption mode is kept (Z86229: "the
    /// current display mode is not changed").
    pub fn erase(&mut self) {
        *self.disp = [[' '; 32]; 15];
        *self.nd = [[' '; 32]; 15];
        self.last_ctrl = None;
        self.text.clear();
        self.since_wave = 0.0;
        self.since_data = 0.0;
    }

    /// One field has passed (`dt` s; called for every field, with or
    /// without a caption line): the data-loss timers.
    pub fn end_field(&mut self, dt: f64) {
        self.since_wave += dt;
        self.since_data += dt;
        let lost = self.since_wave >= self.loss_s;
        let idle = self.erase_s > 0.0 && self.since_data >= self.erase_s;
        if (lost || idle) && !self.is_blank() {
            self.erase();
        }
    }

    /// Both memories empty?
    fn is_blank(&self) -> bool {
        let empty = |m: &Mem| m.iter().all(|r| r.iter().all(|&c| c == ' '));
        empty(&self.disp) && empty(&self.nd)
    }

    /// Feed one received byte pair (with parity bits).
    pub fn feed_pair(&mut self, b1raw: u8, b2raw: u8) {
        let p1 = b1raw.count_ones() % 2 == 1;
        let p2 = b2raw.count_ones() % 2 == 1;
        if !p1 || !p2 {
            self.parity_errors += 1;
        }
        let (b1, b2) = (b1raw & 0x7F, b2raw & 0x7F);
        if b1 == 0 && b2 == 0 {
            return;
        }
        if (0x10..=0x1F).contains(&b1) {
            if !p1 || !p2 {
                self.last_ctrl = None;
                return;
            }
            if self.last_ctrl == Some((b1, b2)) {
                // redundant second transmission
                self.last_ctrl = None;
                return;
            }
            self.last_ctrl = Some((b1, b2));
            self.control(b1, b2);
            if self.chan == 0 {
                self.since_data = 0.0;
            }
        } else {
            self.last_ctrl = None;
            if self.chan != 0 {
                return;
            }
            self.since_data = 0.0;
            if b1 >= 0x20 {
                self.put(if p1 { basic_char(b1) } else { '█' });
            }
            if b2 >= 0x20 {
                self.put(if p2 { basic_char(b2) } else { '█' });
            }
        }
        self.update_text();
    }

    /// Current caption text (last few rows, '\n'-separated).
    pub fn text(&self) -> &str {
        &self.text
    }

    fn control(&mut self, b1: u8, b2: u8) {
        self.chan = (b1 >> 3) & 1;
        if self.chan != 0 {
            return;
        }
        let c = b1 & !0x08;
        match (c, b2) {
            (0x14 | 0x15, 0x20..=0x2F) => self.misc(b2),
            (0x17, 0x21..=0x23) => self.col = (self.col + (b2 - 0x20) as usize).min(31),
            (0x11, 0x20..=0x2F) => self.put(' '), // mid-row attribute: shown as a space
            (0x11, 0x30..=0x3F) => self.put(SPECIAL[(b2 - 0x30) as usize]),
            (0x12 | 0x13, 0x20..=0x3F) => {
                // extended char replaces the preceding fallback character
                self.col = self.col.saturating_sub(1);
                let t = if c == 0x12 { &EXT12 } else { &EXT13 };
                self.put(t[(b2 - 0x20) as usize]);
            }
            (0x10..=0x17, 0x40..=0x7F) => self.pac(c, b2),
            _ => {}
        }
    }

    fn misc(&mut self, b2: u8) {
        match b2 {
            0x20 => self.mode = Mode::PopOn,
            0x21 => {
                if self.col > 0 {
                    self.col -= 1;
                    let (r, c) = (self.row, self.col);
                    if let Some(m) = self.target() {
                        m[r - 1][c] = ' ';
                    }
                }
            }
            0x24 => {
                let (r, c) = (self.row, self.col.min(32));
                if let Some(m) = self.target() {
                    m[r - 1][c..].fill(' ');
                }
            }
            0x25..=0x27 => {
                let n = (b2 - 0x23) as usize;
                if !matches!(self.mode, Mode::RollUp(_)) {
                    *self.disp = [[' '; 32]; 15];
                    *self.nd = [[' '; 32]; 15];
                    self.base_row = 15;
                    self.row = 15;
                    self.col = 0;
                }
                self.mode = Mode::RollUp(n);
                if self.base_row < n {
                    self.base_row = n;
                    self.row = n;
                }
            }
            0x29 => self.mode = Mode::PaintOn,
            0x2A | 0x2B => self.mode = Mode::Text,
            0x2C => *self.disp = [[' '; 32]; 15],
            0x2D => {
                if let Mode::RollUp(n) = self.mode {
                    let b = self.base_row;
                    let top = b + 1 - n;
                    for r in top..b {
                        self.disp[r - 1] = self.disp[r];
                    }
                    self.disp[b - 1] = [' '; 32];
                    for r in 1..top {
                        self.disp[r - 1] = [' '; 32];
                    }
                    self.row = b;
                    self.col = 0;
                }
            }
            0x2E => *self.nd = [[' '; 32]; 15],
            0x2F => {
                std::mem::swap(&mut self.disp, &mut self.nd);
                self.mode = Mode::PopOn;
            }
            _ => {}
        }
    }

    fn pac(&mut self, c: u8, b2: u8) {
        let lo = b2 & 0x20 == 0;
        let row = match c {
            0x11 => if lo { 1 } else { 2 },
            0x12 => if lo { 3 } else { 4 },
            0x15 => if lo { 5 } else { 6 },
            0x16 => if lo { 7 } else { 8 },
            0x17 => if lo { 9 } else { 10 },
            0x10 => 11,
            0x13 => if lo { 12 } else { 13 },
            0x14 => if lo { 14 } else { 15 },
            _ => return,
        };
        let a = b2 & 0x1F;
        let indent = if a & 0x10 != 0 { ((a >> 1) & 7) as usize * 4 } else { 0 };
        if let Mode::RollUp(n) = self.mode {
            let nb = row.max(n);
            if nb != self.base_row {
                let old = *self.disp;
                *self.disp = [[' '; 32]; 15];
                for i in 0..n {
                    let (src, dst) = (self.base_row - i, nb - i);
                    if src >= 1 && dst >= 1 {
                        self.disp[dst - 1] = old[src - 1];
                    }
                }
                self.base_row = nb;
            }
            self.row = nb;
        } else {
            self.row = row;
        }
        self.col = indent;
    }

    fn target(&mut self) -> Option<&mut Mem> {
        match self.mode {
            Mode::PopOn => Some(&mut self.nd),
            Mode::PaintOn | Mode::RollUp(_) => Some(&mut self.disp),
            _ => None,
        }
    }

    fn put(&mut self, ch: char) {
        let (r, c) = (self.row, self.col.min(31));
        if let Some(m) = self.target() {
            m[r - 1][c] = ch;
            self.col = (c + 1).min(32);
        }
    }

    fn update_text(&mut self) {
        let rows: Vec<String> = self
            .disp
            .iter()
            .map(|r| r.iter().map(|&c| if c == '\u{a0}' { ' ' } else { c }).collect::<String>().trim_end().to_string())
            .filter(|s| !s.trim().is_empty())
            .collect();
        let n = rows.len();
        self.text = rows[n.saturating_sub(4)..].join("\n");
    }
}

/// The run-in's 32·fH tone must stand out of the window's AC power
/// (fitted sinusoid power / total ≥ this; white noise alone gives ≈ 2 /
/// samples ≈ 0.01, a clean run-in ≈ 0.9, one at 20 dB CNR ≈ 0.4): noise, a
/// blank line or picture content has no coherent 503 kHz tone over 6
/// cycles. A real line-21 decoder locks its data clock to the run-in
/// (frequency and phase over the 7 cycles) and only then looks for the
/// start bits.
const RUNIN_COH: f64 = 0.15;
/// ... with the same phase in both halves of the run-in (within ±60°): a
/// tone, not a burst of noise that happens to fit.
const RUNIN_DPH: f64 = std::f64::consts::FRAC_PI_3;
/// ... and above the slicer's sensitivity (fitted tone amplitude, of
/// nominal white − blanking: the nominal run-in is 25 IRE peak = 0.25; the
/// floor is 0.08 = −10 dB, a weak or badly levelled signal still decodes).
const RUNIN_MIN: f64 = 0.08;

/// Slice one line-21 waveform; returns the two raw bytes (with parity).
/// Qualification, as a line-21 decoder IC does before it accepts data:
/// 1. the clock run-in: a least-squares fit of a 32·fH sinusoid over its 6
///    central cycles; the tone must be coherent (`RUNIN_COH`, the same
///    phase in both halves, `RUNIN_DPH`), above the sensitivity floor
///    (`RUNIN_MIN`) and sit on the right pedestal (its mean, 25 IRE, about
///    one tone amplitude above blanking);
/// 2. the start bits 0, 0, 1 at their places after the run-in (clock from
///    the run-in's phase);
/// then the 16 data bits are sliced at the bit centres (3-point average)
/// against the run-in's mean.
fn slice_line(std: &Standard, x: &[f32], t0: f64, blank: f32, white: f32) -> Option<(u8, u8)> {
    let fs = std.fs;
    let tt = bit_t(std);
    let ts_nom = runin_start(std);
    if x.len() < 2 {
        return None;
    }
    let at = |t: f64| -> f32 {
        let p = t0 + t * fs;
        if p < 0.0 || p >= (x.len() - 1) as f64 {
            return blank;
        }
        let i = p as usize;
        let f = (p - i as f64) as f32;
        x[i] + (x[i + 1] - x[i]) * f
    };
    // run-in: least-squares fit of 6 central cycles at 32·fH
    let (ta, tb) = (ts_nom + 0.5 * tt, ts_nom + 6.5 * tt);
    let i0 = (t0 + ta * fs).ceil().max(0.0) as usize;
    let i1 = ((t0 + tb * fs).floor().max(0.0) as usize).min(x.len());
    if i1 <= i0 + 8 {
        return None;
    }
    let n = (i1 - i0) as f64;
    let m = x[i0..i1].iter().map(|&v| v as f64).sum::<f64>() / n;
    // (fit per half of the window: the halves' phases must agree)
    let (mut c, mut s, mut pw) = ([0.0f64; 2], [0.0f64; 2], 0.0);
    let w = 2.0 * PI / tt;
    let mid = (t0 + (ts_nom + 3.5 * tt) * fs).round() as usize;
    for (i, &v) in x[i0..i1].iter().enumerate() {
        let u = ((i0 + i) as f64 - t0) / fs - ts_nom;
        let (sn, cs) = (w * u).sin_cos();
        let d = v as f64 - m;
        let h = (i0 + i >= mid) as usize;
        c[h] += d * cs;
        s[h] += d * sn;
        pw += d * d;
    }
    let (ct, st) = (c[0] + c[1], s[0] + s[1]);
    let amp = 2.0 * (ct * ct + st * st).sqrt() / n; // ≈ 25 IRE
    // (the window spans whole cycles of the tone: its power is amp²/2)
    let ped = m - blank as f64;
    let dph = ((c[0] * s[1] - s[0] * c[1]).atan2(c[0] * c[1] + s[0] * s[1])).abs();
    if amp < RUNIN_MIN * white as f64 || 0.5 * amp * amp < RUNIN_COH * pw / n || dph > RUNIN_DPH || ped < 0.4 * amp || ped > 2.0 * amp {
        return None;
    }
    let (c, s) = (ct, st);
    // v - m = -amp·cos(w(u - δ))  ->  phase of (-c, -s)
    let delta = (-s).atan2(-c) / w;
    let ts = ts_nom + delta;
    let thr = m as f32;
    let bit = |k: f64| -> bool {
        let t = ts + k * tt;
        (at(t - tt / 6.0) + at(t) + at(t + tt / 6.0)) / 3.0 > thr
    };
    // two '0' start bits, then the '1' start bit
    if bit(7.25) || bit(8.25) || !bit(9.25) {
        return None;
    }
    let mut b = [0u8; 2];
    for k in 0..16 {
        if bit(10.25 + k as f64) {
            b[k / 8] |= 1 << (k % 8);
        }
    }
    Some((b[0], b[1]))
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::standard::System;
    use crate::vbi::{render_line, VbiSettings};

    fn run(text: &str, frames: u64, gain: f32, offset: f32, noise: f32, shift: f64) -> CcDecoder {
        let std = Standard::new(System::NtscM);
        let cfg = VbiSettings { cc: true, cc_text: text.into(), ..Default::default() };
        let mut dec = CcDecoder::new();
        let mut rng = ntsc_base::dsp::Rng(12345);
        let step = std.fsc / std.fs;
        for f in 0..frames {
            let mut line = vec![0f32; std.spl];
            render_line(&std, &cfg, f, 21, &mut line, 0.0, step);
            // receiver view: gain/offset error, noise, 0H not on a sample
            let n = std.spl;
            let mut rx = vec![offset; n];
            for k in 0..n {
                let p = k as f64 - shift;
                let i = p.floor().clamp(0.0, (n - 2) as f64) as usize;
                let fr = (p - i as f64) as f32;
                rx[k] += gain * (line[i] + (line[i + 1] - line[i]) * fr) + noise * rng.gauss();
            }
            dec.feed_line(&std, &rx, std.lead as f64 + shift, offset, std.v_white);
        }
        dec
    }

    /// Item 8 (pass 2): a line 21 without captions (blanking + noise,
    /// band-limited as after an RF link or not, with a pedestal error) is
    /// never taken for caption data — the run-in must be a coherent 503 kHz
    /// tone of plausible amplitude and the start bits 0 0 1 must follow;
    /// before, ~1 line in 8 of plain noise passed and its "characters" went
    /// to the screen. Real captions with as much noise still decode.
    #[test]
    fn cc_noise_not_data() {
        let std = Standard::new(System::NtscM);
        let mut rng = ntsc_base::dsp::Rng(777);
        for &sigma in &[0.005f32, 0.02, 0.05, 0.1] {
            for &lp in &[1usize, 3, 6] {
                let mut dec = CcDecoder::new();
                for k in 0..400 {
                    let off = 0.01 * ((k % 7) as f32 - 3.0);
                    let raw: Vec<f32> = (0..std.spl + lp).map(|_| sigma * rng.gauss()).collect();
                    // moving average over `lp` samples: noise band-limited
                    let x: Vec<f32> = (0..std.spl).map(|i| off + raw[i..i + lp].iter().sum::<f32>() / (lp as f32).sqrt()).collect();
                    dec.feed_line(&std, &x, std.lead as f64, 0.0, std.v_white);
                }
                assert_eq!(dec.lines_ok, 0, "noise σ {sigma} lp {lp}: {} lines taken as captions ({:?})", dec.lines_ok, dec.text());
                assert_eq!(dec.text(), "");
            }
        }
        // captions under 0.05 V of noise (a snowy picture) still decode
        let t = "HELLO WORLD - CC TEST 123";
        let d = run(t, 60, 1.0, 0.0, 0.05, 0.0);
        assert!(d.lines_ok >= 55, "{} lines", d.lines_ok);
        assert!(d.text().contains(t), "decoded {:?}", d.text());
    }

    #[test]
    fn cc_round_trip_clean() {
        let t = "HELLO WORLD - CC TEST 123";
        let d = run(t, 60, 1.0, 0.0, 0.0, 0.0);
        assert_eq!(d.parity_errors, 0);
        assert_eq!(d.lines_ok, 60);
        assert!(d.text().contains(t), "decoded {:?}", d.text());
    }

    #[test]
    fn cc_round_trip_degraded_multirow() {
        let t = "The quick brown fox jumps over the lazy dog. Café ♪ 50% * done_ok";
        let s = script(t);
        let d = run(t, 2 * s.len() as u64, 0.8, 0.02, 0.01, 3.37);
        assert_eq!(d.parity_errors, 0);
        let txt = d.text().to_string();
        assert!(txt.contains("The quick brown fox jumps over"), "decoded {txt:?}");
        assert!(txt.contains("the lazy dog. Café ♪ 50% *"), "decoded {txt:?}");
        assert!(txt.ends_with("done_ok"), "decoded {txt:?}");
        assert!(txt.lines().count() <= 3);
    }

    /// Loss of valid data erases the captions (47 CFR 15.119(f)): the
    /// line-21 waveform gone for `loss_s` (1.5 s), or no caption data
    /// (null pairs only) for `erase_s` (16 s); an explicit erase (channel /
    /// input change) at once. Nulls within those times keep the text.
    #[test]
    fn cc_erased_on_loss_of_data() {
        let t = "HELLO WORLD - CC TEST 123";
        let field = 1001.0 / 60000.0;
        // waveform lost: kept for 1.4 s, erased by 1.6 s
        let mut d = run(t, 60, 1.0, 0.0, 0.0, 0.0);
        assert!(d.text().contains(t));
        for _ in 0..(1.4 / field) as usize {
            d.end_field(field);
        }
        assert!(d.text().contains(t), "erased too early");
        for _ in 0..(0.2 / field) as usize + 1 {
            d.end_field(field);
        }
        assert_eq!(d.text(), "", "not erased after waveform loss");
        // waveform present but only nulls: erased after 16 s, not before
        let mut d = run(t, 60, 1.0, 0.0, 0.0, 0.0);
        let nulls = |d: &mut CcDecoder, secs: f64| {
            for f in 0..(secs / field) as usize {
                if f % 2 == 0 {
                    d.since_wave = 0.0; // (a valid line-21 waveform each frame)
                    d.feed_pair(0x80, 0x80);
                }
                d.end_field(field);
            }
        };
        nulls(&mut d, 15.0);
        assert!(d.text().contains(t), "erased before 16 s of nulls");
        nulls(&mut d, 1.5);
        assert_eq!(d.text(), "", "not erased after 16 s without data");
        // explicit erase
        let mut d = run(t, 60, 1.0, 0.0, 0.0, 0.0);
        d.erase();
        assert_eq!(d.text(), "");
    }

    #[test]
    fn cc_timing_matches_spec() {
        // start bit leading edge (50 %) at 27.382 µs, 50 IRE
        let std = Standard::new(System::NtscM);
        let t = CcTmpl::build(&std);
        let mut line = vec![0f32; std.spl];
        t.render(&mut line, (0x80, 0x80));
        let hi = 0.5 * std.v_white;
        let k = (0..std.spl).find(|&k| std.t_of(k as f64) > 25.0e-6 && line[k] > 0.5 * hi).unwrap();
        let te = std.t_of(k as f64);
        assert!((te - 27.382e-6).abs() < 1.0 / std.fs, "start bit at {te}");
        // run-in first rising 50 % point at 10.5 µs
        let k = (0..std.spl).find(|&k| line[k] > 0.5 * hi).unwrap();
        assert!((std.t_of(k as f64) - 10.5e-6).abs() < 1.0 / std.fs);
        let peak = line.iter().cloned().fold(0.0, f32::max);
        assert!((peak - hi).abs() < 0.01 * hi);
    }
}
