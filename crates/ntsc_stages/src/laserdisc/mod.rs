//! LaserDisc stage: physical model of LaserVision — mastering the composite
//! signal onto an optical disc, the disc itself (tracks, crosstalk, noise,
//! defects) and a player reading it back (optics, RF equaliser, FM
//! demodulation, dropout compensation, time base, analog sound).
//!
//! LaserDisc records the composite signal DIRECTLY (no colour-under): the
//! full-bandwidth composite frequency-modulates a carrier (NTSC 7.6 MHz sync
//! tip … 9.3 MHz peak white; PAL 6.76 … 7.9 MHz) with pre-emphasis. Two FM
//! sound carriers (NTSC 2.3/2.8 MHz, PAL 0.68/1.07 MHz) and, on later discs,
//! the EFM digital-audio signal (0–1.75 MHz) are added to it and the sum is
//! HARD-LIMITED to drive the cutting laser: the pits are a two-level
//! pulse-width-modulated pattern. This nonlinearity is kept (see `disc.rs`):
//! it is how the sound reaches the player and what produces the
//! characteristic intermodulation products.
//!
//! The RF path runs oversampled (3× for 525-line, 2× for 625-line: see
//! `os_factor`) — the 9.3 MHz carrier and its sidebands exceed the Nyquist
//! limit of the video sample rate.
//!
//! ## Model summary
//! mastering (pre-emphasis, Lanczos interpolation to the RF rate, FM, sound
//! FM (CX-encoded) + EFM, hard-limited pit pattern, cutting-clock wander; the
//! vertical interval's codes cut with the picture) → disc ring (6.25 frames of
//! programme; defects stored by disc position, across the tracks they lie on)
//! → pickup (radial track profile, crosstalk from ±1 revolution, MTF, tilt,
//! tracking, time-base error) → RF noise (the disc's through the optics, the
//! electronics' floor) → equalised analytic band-pass → FM demodulator →
//! de-emphasis → DOC → (NTSC colour framing of a still) → composite out;
//! baseband readout (every track's) → FM sound receiver → CX expander →
//! block.audio / audio_r, or the EFM's CD master.
//!
//! ## Known limits
//! * The simulator sees only the past: the outer neighbour track is the
//!   track two revolutions back (three on CAV, for the colour sequence)
//!   unless `lookahead`; scan "forward" cycles through the last 2–3
//!   revolutions of programme held in the disc buffer.
//! * Harmonics n ≥ 2 of the pit pattern are not modelled (n = 2's lower
//!   sidebands reach the RF band's edge at −28 dBc; its upper ones would fold
//!   in the base-rate analytic filter: `disc.rs`).
//! * The weak video-FM-sideband → sound-carrier crosstalk is not modelled
//!   (the sound receiver reads the baseband readout only); PAL's sound noise is
//!   calibrated to the published figures (`snd_cal`).
//! * EFM is a statistically EFM-like channel signal (spectrum, run lengths),
//!   not real CIRC-coded audio; the digital sound is the programme's CD master
//!   (20 kHz, 16 bits, dither), error-free (CIRC corrects a LaserDisc's
//!   dropouts: a 0.9 ms burst at 10 m/s is ~9 mm of track; errors at a poor
//!   EFM C/N — interpolation, mutes — are not modelled).
//! * The sound's FM deviation holds each 48 kHz sample (no interpolation).
//! * A PAL still / frame memory breaks the colour sequence (90° and the V
//!   switch a repeat); NTSC's 180° is inverted back as the players did.
//! * The frame memory is a frame store (CLD-3080: 4fsc, 8 bits); field mode
//!   (LD-V8000) is not modelled, nor its re-clocking of an analog-servo frame.
//! * Film-sourced (3:2) CAV discs' white flag (the first field of each film
//!   frame) is not cut: every frame's first field carries it.
//! * Not cut: the NTSC FM code (lines 10 / 273), lead-in / lead-out codes.
//! * The EQ is velocity-adaptive (quantised to 0.5 m/s; moving `position`
//!   rebuilds a noise table, ~0.1 s).
//!
//! Files: `spec.rs` (carrier plan, disc geometry, optical MTF), `disc.rs`
//! (mastering, the disc ring buffer, defects), `player.rs` (geometry,
//! readout, video demodulation, DOC, time base), `audio.rs` (FM sound
//! receiver), `cx.rs` (CX), `vbi.rs` (the disc's codes), `../filt.rs` (DSP kit
//! shared with the VCR model).
//!
//! ## Parameters
//! Disc
//! * `format` — CAV (1 frame per revolution, 30/36 min per side; still/scan
//!   possible; crosstalk = previous/next frame) or CLV (constant linear
//!   velocity, ≈55/65 min per side at 1.67 µm; revolution length 1 … 2.6
//!   frames, crosstalk from a different picture position → beat patterns).
//! * `position` — radius of the play position (0 = inner 55 mm, 1 = outer
//!   145 mm). CAV: linear velocity grows 2.6× → better MTF / C/N outward.
//!   CLV: revolution length grows; disc warp (tilt) grows outward.
//! * `vcnr` — RF carrier-to-noise of disc + pickup: the carrier at blanking
//!   at the nominal CLV velocity against the noise at its frequency in 30
//!   kHz (dB; real discs 58–63, Pioneer). The noise: the disc's, white on the
//!   disc and read through the optics, over the electronics' floor.
//! * `crosstalk` — adjacent-track readout level when on track (dB).
//! * `digital` — disc carries EFM digital audio (PAL: replaces the analog
//!   carriers; NTSC: added under them).
//! * `lookahead` — read the true outer neighbour by delaying the programme
//!   a whole number of lines at least a revolution long (otherwise the outer
//!   neighbour is approximated by an earlier track: no extra latency).
//! * `vbi` — the codes in the vertical interval (programme status code,
//!   picture number / time, chapter, CLV code, NTSC white flag).
//! * `cx` — CX noise reduction on the analog sound (flagged in the status code).
//! Defects
//! * `dropouts` (/s at the nominal velocity), `dropout_len` (µs there):
//!   defects of the reflective layer — things on the disc, across tracks.
//! * `rot` — laser rot 0…1: patches fixed on the disc (and the edges): C/N
//!   falls there (the carrier weaker, more noise), specks of short dropouts
//!   ("sparkles" — FM clicks) and growing dropouts.
//! * `scratches`, `scratch_w`: radial scratches on the surface, out of focus
//!   → an RF dip once per revolution at a fixed disc angle (CAV: fixed place
//!   in the picture); a dropout only when wide (~0.35 mm).
//! Player
//! * `mode` — Play / Still frame (CAV: a track jump back each revolution;
//!   CLV: the frame memory, or a pause) / Scan (multi-track jumps).
//! * `scan_n` — tracks per scan jump.
//! * `tbc` — "Analog (mirror / CCD servo)" leaves residual time-base error;
//!   "Digital TBC" re-clocks the output (no jitter).
//! * `jitter` — residual time-base error of the analog servo (ns).
//! * `tracking` — tracking offset (track pitches): crosstalk rises; the
//!   neighbours' sound carriers interfere.
//! * `tilt` — radial tilt / skew (degrees): coma → MTF loss, asymmetric crosstalk.
//! * `eq` — RF equaliser (compensates the pickup MTF).
//! * `doc` — dropout compensator: substitutes the composite signal of the
//!   line 2H above (525-line: as it is, the subcarrier in step; 625-line: its
//!   chroma inverted).
//! * `memory` — a digital frame memory: a CLV still from the last frame.
//! Audio
//! * `audio_out` — analog FM sound, digital (EFM) sound, or Auto (digital
//!   when the disc has it; a PAL disc with digital sound has no analog
//!   carriers: the player plays digital anyway).
//! * `cx_dec` — the CX expander: Auto (the disc's status code), On, Off.

/// Compile a hot loop for AVX2+FMA when the CPU has it (runtime-detected),
/// with a baseline fallback (same as `filt.rs`'s `multiversion!`).
macro_rules! simd_dispatch {
    ($(#[$m:meta])* $vis:vis fn $name:ident($($a:ident : $t:ty),* $(,)?) $body:block) => {
        $(#[$m])*
        $vis fn $name($($a: $t),*) {
            #[inline(always)]
            fn imp($($a: $t),*) $body
            #[cfg(target_arch = "x86_64")]
            {
                #[target_feature(enable = "avx2,fma")]
                unsafe fn v3($($a: $t),*) { imp($($a),*) }
                if std::arch::is_x86_feature_detected!("avx2") && std::arch::is_x86_feature_detected!("fma") {
                    // SAFETY: the CPU supports the enabled target features.
                    return unsafe { v3($($a),*) };
                }
            }
            imp($($a),*)
        }
    };
}

mod audio;
mod cx;
mod disc;
mod player;
mod spec;
mod vbi;

use ntsc_base::stage::{Block, Ctx, Param, ParamSet, Stage};
use ntsc_base::standard::Standard;
use disc::{Disc, WriteCfg};
use player::{Mode, PlayCfg, Player};
use spec::LdSpec;

/// RF oversampling factor. 525-line: 3 (fs·3 = 12 fsc = 43 MHz) — at 2×
/// (8 fsc = 28.6 MHz) the second FM sideband of saturated chroma
/// (f_v + 2 fsc ≈ 16 MHz) aliases onto the first upper sideband (f_v + fsc)
/// and beats visibly. 625-line: 2 (35.5 MHz; f_v + 2 fsc < 17.75 MHz). Both
/// give ~1.43 M RF samples per frame.
fn os_factor(std: &Standard) -> usize {
    if std.scan == ntsc_base::standard::Scan::L525 { 3 } else { 2 }
}
/// Lines per processing strip (cache blocking).
const STRIP_LINES: usize = 128;
/// (v0.8.127) The sound receiver's noise against the noise model's at its carriers (the disc's
/// noise through the optics, the electronics' floor: `Player::noise_density_raw`; DECISIONS
/// 343). NTSC 1: the model gives the published sound (critic: ~56 dB re the 0 dB reference
/// without CX — Immink et al.: NTSC ≈ 70 dB with CX's 15 dB, the CLD-V2400 72 dB CX on;
/// Pioneer: ACNR 25–35 dB). PAL: Immink's sound "approximately 10 dB superior" to NTSC, which the
/// model at PAL's weaker carriers (−26 dB) does not give by itself: a calibration to that.
fn snd_cal(std: &Standard) -> f32 {
    if std.scan == ntsc_base::standard::Scan::L525 {
        1.0
    } else {
        SND_PAL
    }
}
/// (PAL: the sound 12 dB less noisy than the model's, ~67 dB re the 0 dB reference: Immink's 10
/// dB over NTSC's published ~57.)
const SND_PAL: f32 = 0.25;
/// Disc ring length in frames (enough for two CLV-outer revolutions + margins).
const RING_FRAMES: f64 = 6.25;

const MODES: &[&str] = &["Play", "Still frame", "Scan"];

struct Inner {
    os: usize,
    spec: LdSpec,
    disc: Disc,
    player: Player,
    audio: audio::AudioRx,
    next_abs: u64,
    mute_a: f32,
    al: Vec<f32>,
    ar: Vec<f32>,
    /// baseband readout at the video rate (sound receiver input)
    bbd: Vec<f32>,
    /// global 48 kHz sample index of this block's first programme-audio sample
    audio_abs: i64,
    /// (v0.8.127) The last frame played (a CLV disc) and its frame number (the output's);
    /// in a CLV still the frame memory's 8-bit copy of it, or the paused screen made of it (no
    /// memory: its picture black, its syncs and burst kept), shown again each frame.
    last: Vec<f32>,
    last_frame: u64,
    held: Vec<f32>,
    in_still: bool,
    /// (v0.8.127) The digital sound's CD master: 20 kHz, 16 bits with dither.
    cd: CdMaster,
    /// (v0.8.127) The face's live values (`live`), taken by `readout`.
    live: Option<Vec<f32>>,
    /// (v0.8.127) Dropouts a second for the face: the detector's count and the programme time
    /// (s) since the last figure, the figure (NaN before the first).
    drop_ev0: u64,
    drop_t: f64,
    drop_rate: f32,
}

/// (v0.8.127) The face's live values (`Stage::readout`), in this order.
pub mod live {
    /// What the player does: 0 play, 1 still (CAV: the track jump), 2 still on CLV with no
    /// frame memory (paused: a black screen, synced), 3 still from the frame memory, 4 scan, 5
    /// still on CLV with the frame memory empty (no frame played since the start).
    pub const MODE: usize = 0;
    /// What is heard: 0 nothing (muted: still / scan / pause), 1 the analog FM tracks, 2
    /// digital (EFM), 3 nothing takes the module's sound (the receiver rests).
    pub const HEARD: usize = 1;
    /// 1: the analog sound is CX-expanded.
    pub const CX: usize = 2;
    /// The frame played (from 0), as the disc's code counts it.
    pub const FRAME: usize = 3;
    /// Dropouts the player's detector finds a second (over the last half second; NaN before):
    /// what the DOC conceals, or with it off lets through.
    pub const DROPS: usize = 4;
    /// The values' count. ((v0.8.129) 5: the revolution played, laser rot's ring and the
    /// scratches' angles — the face's disc map's —; (v0.8.130) 6 … the RF spectrum and its noise
    /// floors (`rfscope.rs`, measured on the readout for the face's spectrum): gone with them.)
    pub const LEN: usize = DROPS + 1;
}

pub struct Laserdisc {
    p: ParamSet,
    std: Standard,
    inner: Option<Inner>,
    /// Noise salt (`Stage::set_salt`).
    salt: u64,
}

impl Laserdisc {
    pub fn new(std: &Standard) -> Self {
        Laserdisc {
            p: ParamSet::new(vec![
                Param::choice("format", "Disc format", &["CAV (standard play)", "CLV (extended play)"], 1).in_group("Disc"),
                Param::float("position", "Disc position (inner -> outer)", 0.0, 1.0, 0.3, "").in_group("Disc"),
                // ((v0.8.127) "vcnr": in 30 kHz, as disc figures are (was "cnr", in 15 MHz: + 27 dB;
                // presets migrate))
                Param::float("vcnr", "RF C/N (disc + pickup, carrier at blanking, 30 kHz)", 40.0, 75.0, 62.0, "dB").in_group("Disc"),
                Param::float("crosstalk", "Adjacent-track crosstalk (on track)", -60.0, -15.0, -38.0, "dB").in_group("Disc"),
                Param::toggle("digital", "Digital audio (EFM) on disc", false).in_group("Disc"),
                Param::toggle("lookahead", "True outer neighbour (+1 revolution delay)", false).in_group("Disc"),
                // (v0.8.127) the disc's codes in the vertical interval (Philips code, white flag)
                // and CX on its analog sound tracks
                Param::toggle("vbi", "Codes in the vertical interval (picture number / time, white flag)", true).in_group("Disc"),
                Param::toggle("cx", "CX noise reduction on the analog sound", true).in_group("Disc"),
                Param::float("dropouts", "Dropout rate", 0.0, 2000.0, 0.0, "/s").in_group("Defects"),
                Param::log("dropout_len", "Dropout length (typical)", 0.3, 50.0, 3.0, "µs").in_group("Defects"),
                Param::float("rot", "Laser rot", 0.0, 1.0, 0.0, "").in_group("Defects"),
                Param::int("scratches", "Radial scratches", 0, 8, 0).in_group("Defects"),
                Param::log("scratch_w", "Scratch width", 10.0, 1000.0, 150.0, "µm").in_group("Defects"),
                Param::choice("mode", "Player mode", MODES, 0).in_group("Player"),
                Param::int("scan_n", "Scan jump (tracks)", 1, 6, 2).in_group("Player"),
                Param::choice("tbc", "Time base", &["Analog (mirror / CCD servo)", "Digital TBC"], 1).in_group("Player"),
                // ((v0.8.127) 10 ns: an H-sync and burst servo's residue (critic: Olympus
                // US4468709, 5–10 ns with the burst loop; 40 ns gave a 10° rms hue wander))
                Param::float("jitter", "Residual jitter (analog servo)", 0.0, 500.0, 10.0, "ns").in_group("Player"),
                Param::float("tracking", "Tracking offset", -0.5, 0.5, 0.0, "track").in_group("Player"),
                Param::float("tilt", "Radial tilt (skew)", -1.5, 1.5, 0.0, "°").in_group("Player"),
                Param::toggle("eq", "RF equaliser", true).in_group("Player"),
                Param::toggle("doc", "Dropout compensator", true).in_group("Player"),
                // (v0.8.127) a player with a digital frame store (late-1980s on): still on CLV
                Param::toggle("memory", "Digital frame memory (still on CLV)", false).in_group("Player"),
                // ((v0.8.127) Auto: the digital sound when the disc has it, as players' "Auto Digital")
                Param::choice("audio_out", "Audio output", &["Analog FM", "Digital (EFM)", "Auto (digital when on the disc)"], 2).in_group("Audio"),
                // (v0.8.127) the player's CX expander: from the disc's code, forced on or off
                Param::choice("cx_dec", "CX decoder", &["Auto (disc code)", "On", "Off"], 0).in_group("Audio"),
            ]),
            std: std.clone(),
            inner: None,
            salt: 0,
        }
    }

    fn build(&self) -> Inner {
        let std = &self.std;
        let spec = LdSpec::new(std);
        let fs = std.fs;
        let fl = std.samples_per_frame();
        let os = os_factor(std);
        let len = (RING_FRAMES * (fl * os) as f64) as usize;
        let span = std.v_white - std.v_sync;
        let kf = (spec.f_white - spec.f_sync) / span as f64;
        let f0 = spec.f_sync - std.v_sync as f64 * kf;
        let vclip = (std.v_sync - (spec.clip_lo / kf) as f32, std.v_white + (spec.clip_hi / kf) as f32);
        let salt = self.salt;
        let mut disc = Disc::new(fs, os, len, (f0, kf), vclip, (spec.emph_tz, spec.emph_tp), spec.f_audio, spec.audio_dev, spec.audio_tau, (spec.amp_audio, spec.amp_efm), ntsc_base::dsp::salted(0x1A5E_D15C, salt));
        disc.salt = salt;
        let mut player = Player::new(std, spec.clone(), os, ntsc_base::dsp::salted(0x0B5E_55ED, salt));
        player.salt = salt;
        let audio = audio::AudioRx::new(spec.f_audio_fh, std.spl, fs, spec.audio_dev, spec.audio_tau, salt);
        Inner { os, spec, disc, player, audio, next_abs: u64::MAX, mute_a: 0.0, al: Vec::new(), ar: Vec::new(), bbd: Vec::new(), audio_abs: i64::MIN, last: Vec::new(), last_frame: 0, held: Vec::new(), in_still: false, cd: CdMaster::new(salt), live: None, drop_ev0: 0, drop_t: 0.0, drop_rate: f32::NAN }
    }
}

impl Stage for Laserdisc {
    /// Mastering interpolator + player filters (base-rate samples).
    fn latency(&self) -> usize {
        self.inner.as_ref().map_or(0, |i| i.player.latency)
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.std = std.clone();
        self.inner = None;
    }
    fn set_salt(&mut self, salt: u64) {
        self.salt = salt;
        self.inner = None;
    }
    fn readout(&mut self) -> Option<Vec<f32>> {
        self.inner.as_mut().and_then(|i| i.live.take())
    }
    fn process(&mut self, ctx: &Ctx, b: &mut Block) {
        if ctx.std.name != self.std.name {
            self.reset(ctx.std);
        }
        let n = b.video.len();
        if n == 0 {
            return;
        }
        // a gap in the stream (stage re-enabled): start from a blank disc
        if self.inner.as_ref().is_some_and(|i| i.next_abs != u64::MAX && i.next_abs != ctx.abs_start) {
            self.inner = None;
        }
        if self.inner.is_none() {
            self.inner = Some(self.build());
        }
        let p = &self.p;
        let std = &self.std;
        let inn = self.inner.as_mut().unwrap();
        inn.next_abs = ctx.abs_start + n as u64;

        // ---- derived disc/player configuration
        let cav = p.idx("format") == 0;
        let u = p.get("position") as f64;
        let r = spec::radius(u);
        let os = inn.os;
        let fs_os = std.fs * os as f64;
        let (t_rev, v_lin) = if cav {
            ((std.samples_per_frame() * os) as f64, 2.0 * std::f64::consts::PI * r * std.frame_rate)
        } else {
            (2.0 * std::f64::consts::PI * r / inn.spec.v_clv * fs_os, inn.spec.v_clv)
        };
        let mode = match p.idx("mode") {
            1 => Mode::Still,
            2 => Mode::Scan,
            _ => Mode::Play,
        };
        let digital = p.on("digital");
        let analog_audio = !(digital && inn.spec.efm_replaces_analog);
        let tilt = p.get("tilt") as f64;
        let clv_still = mode == Mode::Still && !cav;
        let pc = PlayCfg {
            mode: if clv_still { Mode::Play } else { mode },
            t_rev,
            pos_u: u,
            tracking: p.get("tracking") as f64,
            tilt,
            xt_db: p.get("crosstalk") as f64,
            lookahead: p.on("lookahead"),
            tbc: p.idx("tbc") == 1,
            jitter_ns: p.get("jitter") as f64,
            scan_n: p.idx("scan_n") as i64,
            cnr_db: p.get("vcnr") as f64,
            rot: p.get("rot") as f64,
            doc: p.on("doc"),
            cav,
            ntsc: std.color == ntsc_base::standard::ColorSystem::Ntsc,
            radius: r,
        };
        let wc = WriteCfg {
            analog_audio,
            digital,
            cx: p.on("cx"),
            drop_rate: p.get("dropouts") as f64,
            drop_len_us: p.get("dropout_len") as f64,
            rot: pc.rot,
            scratches: p.idx("scratches"),
            scratch_um: p.get("scratch_w") as f64,
            t_rev,
            v_lin,
            v_clv: inn.spec.v_clv,
            radius: r,
        };
        // optical conditions: average tilt includes the mean disc warp
        inn.player.update_filters(v_lin, tilt.abs() + 0.25 * u, p.on("eq"));
        inn.player.set_still(mode == Mode::Still && cav, &inn.disc);
        let frozen = inn.player.frozen.is_some();

        // ---- programme audio copies (the block's audio is replaced by the player's)
        let na = b.audio.len();
        // global index of this block's first audio sample, from the same
        // time mapping the mastering uses (a cumulative 1601/1602 count can
        // disagree by one sample through rounding and would slip a block)
        inn.audio_abs = (ctx.abs_start as f64 * ntsc_base::stage::AUDIO_RATE / std.fs + 1e-7).floor() as i64;
        inn.al.clone_from(&b.audio);
        inn.ar.clone_from(if b.audio_r.len() == na { &b.audio_r } else { &b.audio });

        // RF noise sigma for the audio receiver at each carrier, at the video rate, against the
        // raw readout ((v0.8.127) the noise model's — the disc's noise through the optics, the
        // electronics' floor — over the MTF there, `snd_cal`; laser rot's, each strip's, below)
        let t_opt = tilt.abs() + 0.25 * u;
        let sig: [f32; 2] = std::array::from_fn(|c| {
            let d = inn.player.noise_density_raw(pc.cnr_db, inn.spec.f_audio[c], v_lin, t_opt);
            (d * std.fs / 2.0).sqrt() as f32 * snd_cal(std)
        });
        let a_exp = inn.disc.amp_audio / std::f32::consts::PI;

        // ((v0.8.127) a CLV still: the programme's frame, for the pause screen's syncs and burst)
        let prog = clv_still.then(|| b.video.clone());

        // ---- (v0.8.127) the disc's codes in the vertical interval, cut with the picture
        let vbi_on = p.on("vbi");
        if vbi_on && !frozen {
            vbi::insert(&mut b.video, std, ctx.abs_start, cav, &vbi::Status { cx: p.on("cx"), analog: analog_audio });
        }
        if frozen {
            inn.disc.cx_idle(&inn.al, &inn.ar);
        }
        inn.player.inv_runs.clear();

        // ---- strips: master → read → demodulate
        let strip = STRIP_LINES * std.spl;
        let mut a = 0;
        while a < n {
            let mut e = (a + strip).min(n);
            if n - e < strip / 4 {
                e = n;
            }
            let abs = (ctx.abs_start + a as u64) as i64;
            if !frozen {
                inn.disc.write(&b.video[a..e], abs, &inn.al, &inn.ar, inn.audio_abs, &wc);
            }
            inn.player.read(abs, e - a, &inn.disc, &pc);
            inn.bbd.clear();
            if na > 0 {
                inn.bbd.extend(inn.player.bb.iter().step_by(os));
            }
            // sound receiver (mostly sequential recursions) runs alongside
            // the video demodulator (data parallel): independent paths
            let nrot = inn.player.noise_pow().sqrt();
            let sig_s = sig.map(|x| x * nrot);
            let (audio, player, bbd) = (&mut inn.audio, &mut inn.player, &inn.bbd);
            let video = &mut b.video[a..e];
            // ((v0.8.127) no programme sound in the block: nothing takes the module's sound (the
            // patch's sound on demand) — the receiver rests, ~15 % of the stage)
            if na > 0 {
                rayon::join(|| audio.feed(bbd, abs as u64, sig_s, a_exp), || player.demod(video, abs, &pc));
            } else {
                player.demod(video, abs, &pc);
            }
            a = e;
        }
        // ---- (v0.8.127) NTSC colour framing on a CAV still / scan: the frames read an odd
        // number of frames off the sequence get their chroma inverted back
        if !inn.player.inv_runs.is_empty() {
            let a0 = ctx.abs_start as i64;
            let runs: Vec<(usize, usize)> = inn.player.inv_runs.iter().map(|&(s, e)| ((s - a0).clamp(0, n as i64) as usize, (e - a0).clamp(0, n as i64) as usize)).filter(|r| r.0 < r.1).collect();
            let runs = intersect(&runs, &colour_windows(std, ctx.abs_start, n, inn.player.latency));
            invert_chroma(&mut b.video, &runs, &inn.player.cbp);
        }

        // ---- CLV still: a turn is not a frame, the player cannot hold one off the disc. With a
        // digital frame memory ((v0.8.127): a 4fsc 8-bit store, CLD-3080) it shows the last frame
        // played — the disc playing on, its sound heard (CLD-3080: "still frame with sound");
        // without, it pauses: the picture black, its syncs and burst kept (CLD-1200: "just the
        // colour screen display"; critic: 0 V lost the TV's sync), the sound muted. NTSC: the
        // frame shown again an odd number of frames on has its chroma inverted (colour framing).
        // ((v0.8.127) The pause screen is the programme's frame each frame — its syncs and burst
        // clean and in sequence, on the output's timing —: from the last frame played it kept
        // that frame's damage (a tracking error's broken syncs, picture on the vertical interval's
        // lines: the TV rolled), and with nothing played it was 0 V; found at the knobs' extremes.)
        let memory = p.on("memory");
        let fl = std.samples_per_frame();
        let frame_no = ctx.abs_start / fl as u64;
        let held_ok = clv_still && inn.last.len() == n;
        if clv_still {
            if !inn.in_still && held_ok && memory {
                let (lo, span) = (std.v_sync - 0.1 * (std.v_white - std.v_sync), 1.2 * (std.v_white - std.v_sync));
                inn.held = inn.last.iter().map(|&v| lo + span * (((v - lo) / span).clamp(0.0, 1.0) * 255.0).round() / 255.0).collect();
            }
            inn.in_still = true;
            let lat = inn.player.latency;
            if memory && inn.held.len() == n {
                b.video.copy_from_slice(&inn.held);
                if pc.ntsc && (frame_no.wrapping_sub(inn.last_frame)) % 2 == 1 {
                    invert_chroma(&mut b.video, &colour_windows(std, ctx.abs_start, n, lat), &inn.player.cbp);
                }
            } else if let Some(mut late) = prog.filter(|_| n == fl && ctx.abs_start % fl as u64 == 0) {
                // the pause, or an empty memory (nothing played yet): black
                late.rotate_right(lat % n);
                let v = paused_screen(&late, std, lat);
                b.video.copy_from_slice(&v);
            } else {
                b.video.fill(0.0);
            }
        } else {
            inn.in_still = false;
            inn.held.clear();
            // (the last frame played, for a still: CLV discs, whole frames)
            if !cav && n == fl {
                inn.last.clone_from(&b.video);
                inn.last_frame = frame_no;
            } else {
                inn.last.clear();
            }
        }
        let mem_still = clv_still && memory && inn.held.len() == n;

        // ---- sound: analog FM receiver or EFM (digital) output; muted in still/scan
        // ((v0.8.127) the CX expander: as the disc's code says, or forced)
        // ((v0.8.127) Auto reads the programme status code: a disc with no codes cut says
        // nothing, the expander stays off)
        let cx_on = match p.idx("cx_dec") {
            1 => true,
            2 => false,
            _ => p.on("cx") && vbi_on,
        };
        let digital_out = digital && (p.idx("audio_out") != 0 || !analog_audio);
        if na > 0 {
            let mut l = Vec::with_capacity(na);
            let mut rr = Vec::with_capacity(na);
            inn.audio.output(na, &mut l, &mut rr, cx_on);
            // digital sound when selected, or automatically when the disc has
            // no analog carriers (the player reads that from the lead-in code)
            if digital_out {
                // the disc's 16-bit PCM (error-free EFM decoding assumed)
                l = inn.cd.run(&inn.al, 0);
                rr = inn.cd.run(&inn.ar, 1);
            } else {
                // (the CD master's filter keeps its history: switching to it brings no edge)
                inn.cd.keep(&inn.al, 0);
                inn.cd.keep(&inn.ar, 1);
            }
            let ta = if mode == Mode::Play || mem_still { 1.0 } else { 0.0 };
            let m0 = inn.mute_a;
            for i in 0..na {
                let g = m0 + (ta - m0) * (i as f32 / na as f32);
                l[i] *= g;
                rr[i] *= g;
            }
            inn.mute_a = ta;
            b.audio = l;
            b.audio_r = rr;
        }
        if na > 0 {
            inn.disc.aprev = [inn.al[na - 1], inn.ar[na - 1]];
        }
        // ---- (v0.8.127) the face's live values
        let mode_now = match mode {
            Mode::Play => 0.0,
            Mode::Still if cav => 1.0,
            Mode::Still if mem_still => 3.0,
            Mode::Still if memory && inn.held.len() != n => 5.0,
            Mode::Still => 2.0,
            Mode::Scan => 4.0,
        };
        let heard = if na == 0 {
            3.0
        } else if !(mode == Mode::Play || mem_still) {
            0.0
        } else if digital_out {
            2.0
        } else {
            1.0
        };
        // dropouts a second, over half a second of programme
        inn.drop_t += n as f64 / std.fs;
        if inn.drop_t >= 0.5 {
            inn.drop_rate = ((inn.player.drop_events - inn.drop_ev0) as f64 / inn.drop_t) as f32;
            inn.drop_ev0 = inn.player.drop_events;
            inn.drop_t = 0.0;
        }
        let mut v = vec![f32::NAN; live::LEN];
        v[live::MODE] = mode_now;
        v[live::HEARD] = heard;
        v[live::CX] = (heard == 1.0 && cx_on) as u8 as f32;
        // (the frame the pickup reads — a still's, a scan's, look-ahead's; a CLV still with a
        // memory: the frame it holds)
        if let Some(pos) = inn.player.main_pos() {
            let u0 = pos.div_euclid(os as i64) - disc::UP_DELAY as i64;
            v[live::FRAME] = if mem_still { inn.last_frame as f32 } else { u0.div_euclid(fl as i64).max(0) as f32 };
        }
        v[live::DROPS] = inn.drop_rate;
        inn.live = Some(v);
    }
}

/// (v0.8.127) What the module's face shows of the settings, worked out with the stage's own
/// figures (`spec.rs`): the disc at the play position, the carriers, the pickup.
pub struct Figures {
    pub cav: bool,
    /// Radius (m), linear velocity (m/s), turns a minute, frames a revolution at the position;
    /// the CLV velocity (the nominal one the C/N is set at).
    pub radius: f64,
    pub v_lin: f64,
    pub v_clv: f64,
    pub rpm: f64,
    pub frames_rev: f64,
    /// Playing time of a side (s): CAV one frame a track over the programme area, CLV the
    /// spiral's length at the constant velocity.
    pub side_s: f64,
    /// Video FM: sync tip, blanking, peak white (Hz).
    pub f_sync: f64,
    pub f_blank: f64,
    pub f_white: f64,
    /// The analog sound carriers (Hz), their deviation; whether the disc has them.
    pub f_audio: [f64; 2],
    pub audio_dev: f64,
    pub analog_audio: bool,
    /// EFM digital sound on the disc, and whether it replaces the analog carriers (PAL).
    pub digital: bool,
    pub efm_replaces_analog: bool,
    /// The pickup's optical cut-off (Hz) at the play position and its MTF at the carrier at
    /// blanking and at the chroma sideband (blanking + subcarrier); the tilt counted (with the
    /// disc's mean warp, as the player has it).
    pub f_cut: f64,
    pub mtf_blank: f64,
    pub mtf_chroma: f64,
    /// The carrier-to-noise ratio at the play position (dB, 15 MHz): the `cnr` setting (the
    /// carrier at blanking at the nominal CLV velocity) moved by the MTF here (and the tilt).
    pub cnr_here: f64,
    /// The player's RF channel (Hz) and video bandwidth.
    pub rf_lo: f64,
    pub rf_hi: f64,
    pub video_bw: f64,
    pub fsc: f64,
}

pub fn figures(p: &ParamSet, std: &Standard) -> Figures {
    let sp = LdSpec::new(std);
    let cav = p.idx("format") == 0;
    let u = p.get("position") as f64;
    let r = spec::radius(u);
    let v_lin = if cav { 2.0 * std::f64::consts::PI * r * std.frame_rate } else { sp.v_clv };
    let rev_s = 2.0 * std::f64::consts::PI * r / v_lin;
    let pitch = 1.67e-6;
    let side_s = if cav {
        (spec::R_OUT - spec::R_IN) / pitch / std.frame_rate
    } else {
        std::f64::consts::PI * (spec::R_OUT * spec::R_OUT - spec::R_IN * spec::R_IN) / pitch / sp.v_clv
    };
    let digital = p.on("digital");
    let tilt = (p.get("tilt") as f64).abs() + 0.25 * u;
    let f_blank = sp.f_blank(std);
    Figures {
        cav,
        radius: r,
        v_lin,
        v_clv: sp.v_clv,
        rpm: 60.0 / rev_s,
        frames_rev: rev_s * std.frame_rate,
        side_s,
        f_sync: sp.f_sync,
        f_blank,
        f_white: sp.f_white,
        f_audio: sp.f_audio,
        audio_dev: sp.audio_dev,
        analog_audio: !(digital && sp.efm_replaces_analog),
        digital,
        efm_replaces_analog: sp.efm_replaces_analog,
        f_cut: spec::NU_C * v_lin,
        mtf_blank: spec::mtf(f_blank, v_lin, tilt),
        mtf_chroma: spec::mtf(f_blank + std.fsc, v_lin, tilt),
        cnr_here: cnr_here(p, std, &sp, v_lin, tilt),
        rf_lo: sp.rf_lo,
        rf_hi: sp.rf_hi,
        video_bw: sp.video_bw,
        fsc: std.fsc,
    }
}

/// (v0.8.127) The C/N (dB, 30 kHz) at blanking at the play position for the settings.
fn cnr_here(p: &ParamSet, std: &Standard, sp: &LdSpec, v_lin: f64, tilt: f64) -> f64 {
    let f_b = sp.f_blank(std);
    player::cnr_at(p.get("vcnr") as f64, spec::mtf(f_b, sp.v_clv, 0.0), spec::mtf(f_b, v_lin, tilt), sp.v_clv / v_lin)
}

/// (v0.8.127) Where a line carries colour: from just before its burst to just after its
/// picture (as sources make it: Rec.601's 720 samples), on the lines with a burst (the sample
/// ranges of a block from `abs0`, `n` long), in the stage's output, `lat` samples late on the
/// line grid (`Stage::latency`; (v0.8.127) found at the knobs' extremes: the grid's own windows
/// cut the sync's trailing edge and left the picture's last 2.8 µs uninverted). The chroma
/// inversion stays there: the sync edges keep their shape.
fn colour_windows(std: &Standard, abs0: u64, n: usize, lat: usize) -> Vec<(usize, usize)> {
    let spl = std.spl as u64;
    let tab = std.line_table(0);
    let k = |t: f64| (std.lead as f64 + t * std.fs).round().max(0.0) as u64 + lat as u64;
    // (late by the latency, a window can end in the next line's front porch, before its sync)
    let (a, e) = (k(std.burst_start - 0.2e-6), k(std.active_end.max(pix_end(std)) + 0.2e-6));
    let mut out = Vec::new();
    // (the line before the block's: its window can reach into the block)
    let mut l0 = (abs0 / spl).saturating_sub(1);
    while l0 * spl < abs0 + n as u64 {
        let line = (l0 % std.lines as u64) as usize;
        if tab[line].burst {
            let (s0, s1) = ((l0 * spl + a).max(abs0), (l0 * spl + e).min(abs0 + n as u64));
            if s0 < s1 {
                out.push(((s0 - abs0) as usize, (s1 - abs0) as usize));
            }
        }
        l0 += 1;
    }
    out
}

/// The ranges both lists cover (each sorted, not overlapping).
fn intersect(a: &[(usize, usize)], b: &[(usize, usize)]) -> Vec<(usize, usize)> {
    let (mut i, mut j, mut out) = (0, 0, Vec::new());
    while i < a.len() && j < b.len() {
        let (s, e) = (a[i].0.max(b[j].0), a[i].1.min(b[j].1));
        if s < e {
            out.push((s, e));
        }
        if a[i].1 < b[j].1 {
            i += 1;
        } else {
            j += 1;
        }
    }
    out
}

/// (v0.8.127) Inverts the chroma of `v` over the sample ranges: `v − 2 · bp(v)`, the band-pass
/// `h` (linear phase, odd length) centred on each sample, the samples beyond the block's ends
/// held (they lie in the vertical interval).
fn invert_chroma(v: &mut [f32], ranges: &[(usize, usize)], h: &[f32]) {
    use rayon::prelude::*;
    let n = v.len();
    let k = h.len() / 2;
    for &(a, e) in ranges {
        let (a, e) = (a.min(n), e.min(n));
        if a >= e {
            continue;
        }
        let lo = a.saturating_sub(k);
        let src: Vec<f32> = v[lo..(e + k).min(n)].to_vec();
        let last = src.len() as isize - 1;
        v[a..e].par_chunks_mut(8192).enumerate().for_each(|(ci, ch)| {
            for (j, o) in ch.iter_mut().enumerate() {
                let i = (a + ci * 8192 + j) as isize - lo as isize;
                let c: f32 = h.iter().enumerate().map(|(t, &w)| w * src[(i + t as isize - k as isize).clamp(0, last) as usize]).sum();
                *o -= 2.0 * c;
            }
        });
    }
}

/// The end of Rec.601's 720 samples (s from the line's H sync): the picture as sources make it.
fn pix_end(std: &Standard) -> f64 {
    std.pix_start + std.width as f64 / std.pix_rate
}

/// (v0.8.127) A paused CLV player's screen without a frame memory: a frame (the programme's,
/// made as late as the stage's output) with its picture taken to black (the vertical interval's
/// codes to blanking), its syncs, burst and blanking kept — a synced screen, as the players' own
/// put out. `frame` is `lat` samples late on the line grid: the windows are as late (the last
/// line's wraps to the frame's start).
fn paused_screen(frame: &[f32], std: &Standard, lat: usize) -> Vec<f32> {
    use ntsc_base::standard::Pulse;
    let mut v = frame.to_vec();
    let len = v.len();
    let spl = std.spl;
    let k = |t: f64| ((std.lead as f64 + t * std.fs).round() as usize).min(spl);
    // (the picture as the sources make it: Rec.601's 720 samples reach past the standard's
    // active window — its edges were left as fringes of colour)
    let (a, e) = (k(std.active_start.min(std.pix_start)), k(std.active_end.max(pix_end(std))));
    let mid = k(0.5 / std.fh - 1.5e-6);
    let ramp = ((0.15e-6 * std.fs).round() as usize).max(1);
    // (SECAM: a black picture still carries the line's rest carrier — continued from its back
    // porch (the stretch before the picture: its frequency, Db or Dr, its phase and level); flat
    // black made the TV's discriminator ring at the picture's start: a magenta band)
    let secam = std.color == ntsc_base::standard::ColorSystem::Secam;
    let (bs, be) = (k(std.burst_start + 0.4e-6), k(std.active_start.min(std.pix_start) - 0.4e-6));
    for (l, li) in std.line_table(0).iter().enumerate() {
        if li.first != Pulse::HSync || (l + 1) * spl > v.len() {
            continue;
        }
        let end = if li.second == Pulse::None { e } else { mid };
        let lvl = if li.video.is_some() { std.v_black } else { 0.0 };
        let at = |i: usize| (l * spl + i + lat) % len;
        let rest = (secam && li.burst && li.video.is_some() && be > bs + 8).then(|| {
            let m = (bs..be).map(|i| v[at(i)]).sum::<f32>() / (be - bs) as f32;
            let corr = |f: f64| {
                let om = 2.0 * std::f64::consts::PI * f / std.fs;
                (bs..be).fold((0f64, 0f64), |(c, s), i| {
                    let x = (v[at(i)] - m) as f64;
                    (c + x * (om * i as f64).cos(), s - x * (om * i as f64).sin())
                })
            };
            let ((c, s), f) = [std.secam_fob, std.secam_for].iter().map(|&f| (corr(f), f)).max_by(|x, y| x.0 .0.hypot(x.0 .1).total_cmp(&y.0 .0.hypot(y.0 .1))).unwrap();
            (2.0 * std::f64::consts::PI * f / std.fs, 2.0 * c.hypot(s) / (be - bs) as f64, s.atan2(c))
        });
        for i in a..end {
            // (short ramps at the window's edges)
            let w = ((i - a).min(end - 1 - i) as f32 / ramp as f32).min(1.0);
            let target = lvl + rest.map_or(0.0, |(om, amp, th)| (amp * (om * i as f64 + th).cos()) as f32);
            let j = at(i);
            v[j] += (target - v[j]) * w;
        }
    }
    v
}

/// (v0.8.127) The digital sound as a CD master holds it (`audio_out` digital): band-limited to
/// 20 kHz — the 44.1 kHz format's anti-alias filter; the programme stays at 48 kHz here — and
/// quantised to 16 bits with triangular dither (critic: the 48 kHz programme rounded to 16
/// bits passed 20–24 kHz). The filter's delay, 1 ms, is the sound's.
struct CdMaster {
    h: Vec<f32>,
    hist: [Vec<f32>; 2],
    rng: ntsc_base::dsp::Rng,
}

impl CdMaster {
    fn new(salt: u64) -> Self {
        let h = ntsc_base::dsp::lowpass_kaiser(21.0e3, ntsc_base::stage::AUDIO_RATE, 97, 8.0);
        let t = h.len() - 1;
        CdMaster { h, hist: [vec![0.0; t], vec![0.0; t]], rng: ntsc_base::dsp::Rng(ntsc_base::dsp::salted(0xCD_0D17, salt) | 1) }
    }

    /// One channel's block (`c` 0 / 1): filtered, dithered, quantised.
    fn run(&mut self, x: &[f32], c: usize) -> Vec<f32> {
        let t = self.h.len() - 1;
        let mut ext = std::mem::take(&mut self.hist[c]);
        ext.extend_from_slice(x);
        let q = 32767.0f32;
        let out = (0..x.len())
            .map(|i| {
                let y: f32 = self.h.iter().zip(&ext[i..i + t + 1]).map(|(&w, &s)| w * s).sum();
                let d = self.rng.uniform() - self.rng.uniform();
                ((y * q + d).round().clamp(-q, q)) / q
            })
            .collect();
        let l = ext.len();
        self.hist[c] = ext[l - t..].to_vec();
        out
    }

    /// One channel's block not wanted: its history only.
    fn keep(&mut self, x: &[f32], c: usize) {
        let t = self.h.len() - 1;
        let h = &mut self.hist[c];
        h.extend_from_slice(x);
        let l = h.len();
        h.drain(..l - t);
    }
}

/// (v0.8.127) The CAV picture number of frame `f` (from 0), as the disc's code has it.
pub fn picture_number(f: u64) -> u32 {
    vbi::picture_number(f)
}

/// (v0.8.127) The CLV programme time of frame `f` (from 0) as the disc's code counts it:
/// (hours, minutes, seconds, frame in its second).
pub fn clv_time(std: &Standard, f: u64) -> (u64, u64, u64, u64) {
    vbi::clv_time(std, f)
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::stage::AUDIO_RATE;
    use ntsc_base::standard::System;

    /// A frame of composite: line syncs, a ramp, a bar moving with `k`; no vertical sync (the
    /// disc and the player need none).
    fn frame(std: &Standard, k: usize) -> Vec<f32> {
        let mut v = vec![0.0f32; std.samples_per_frame()];
        let sw = (std.hsync_w * std.fs) as usize;
        let (a, e) = ((std.active_start * std.fs) as usize, (std.active_end * std.fs) as usize);
        for line in v.chunks_exact_mut(std.spl) {
            line[std.lead..std.lead + sw].fill(std.v_sync);
            for (i, x) in line[std.lead + a..std.lead + e].iter_mut().enumerate() {
                let bar = (i / 40 + k) % 7 == 0;
                *x = std.v_black + (std.v_white - std.v_black) * if bar { 0.9 } else { i as f32 / (e - a) as f32 * 0.6 };
            }
        }
        v
    }

    /// Runs `frames` frames (`moving`: the bar moves) through a LaserDisc set by `set`; the
    /// programme sound `snd` (L = R) at 48 kHz. Returns the frames and the sound out (L, R).
    fn run(sys: System, set: &[(&str, f32)], frames: usize, moving: bool, snd: &dyn Fn(usize) -> f32) -> (Vec<Vec<f32>>, Vec<f32>, Vec<f32>) {
        let std = Standard::new(sys);
        let mut ld = Laserdisc::new(&std);
        for &(k, x) in set {
            ld.p.set(k, x);
        }
        let n = std.samples_per_frame() as u64;
        let (mut out, mut l, mut r) = (Vec::new(), Vec::new(), Vec::new());
        for f in 0..frames as u64 {
            let ctx = Ctx { std: &std, frame: f, abs_start: f * n };
            let a0 = (f as f64 * n as f64 * AUDIO_RATE / std.fs).floor() as usize;
            let a1 = ((f + 1) as f64 * n as f64 * AUDIO_RATE / std.fs).floor() as usize;
            let audio: Vec<f32> = (a0..a1).map(snd).collect();
            let mut b = Block { video: frame(&std, if moving { f as usize } else { 0 }), audio: audio.clone(), audio_r: audio, ..Block::new() };
            ld.process(&ctx, &mut b);
            out.push(b.video);
            l.extend(b.audio);
            r.extend(b.audio_r);
        }
        (out, l, r)
    }

    /// (v0.8.127) The disc's codes come off the disc through the player: line 17 of each frame
    /// played reads its picture number (CAV) — the code read as a player's decoder reads it,
    /// the level at each half cell's middle, after the stage's latency.
    #[test]
    fn vbi_codes_come_off_the_disc() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let (out, ..) = run(sys, &[("format", 0.0)], 6, true, &|_| 0.0);
            let mut ld = Laserdisc::new(&std);
            ld.p.set("format", 0.0);
            // (the latency once built)
            let ctx = Ctx { std: &std, frame: 0, abs_start: 0 };
            let mut b = Block { video: frame(&std, 0), ..Block::new() };
            ld.process(&ctx, &mut b);
            let lat = ld.latency();
            for (k, v) in out.iter().enumerate().skip(2) {
                let l0 = 16 * std.spl + std.lead + lat;
                let thr = 0.5 * std.v_white;
                let code = (0..24).fold(0u32, |acc, b| {
                    let at = |h: f64| v[l0 + ((0.188 / std.fh + h * 1e-6) * std.fs).round() as usize] > thr;
                    (acc << 1) | (!at(2.0 * b as f64 + 0.5) && at(2.0 * b as f64 + 1.5)) as u32
                });
                let want = 0xF00000 | (((k + 1) / 10 % 10) << 4) as u32 | ((k + 1) % 10) as u32;
                assert_eq!(code, want, "{sys:?} frame {k}");
            }
        }
    }

    /// (v0.8.127) Still on CLV: with a frame memory the player shows the last frame played
    /// (8-bit) — on NTSC with its chroma inverted on the odd frames after (colour framing) — and
    /// its sound plays on; without one it pauses: the picture black, its syncs kept, the sound
    /// muted. On CAV the track jump repeats a frame from the disc: the moving bar stands still,
    /// the picture there.
    #[test]
    fn still_frames() {
        let sys = System::NtscM;
        let std = Standard::new(sys);
        let n = std.samples_per_frame() as u64;
        let tone = |i: usize| 0.3 * (2.0 * std::f32::consts::PI * 997.0 * i as f32 / 48000.0).sin();
        let rms = |x: &[f32]| (x.iter().map(|v| v * v).sum::<f32>() / x.len().max(1) as f32).sqrt();
        for memory in [true, false] {
            let mut ld = Laserdisc::new(&std);
            ld.p.set("memory", memory as u8 as f32);
            let mut last = Vec::new();
            for f in 0..9u64 {
                if f == 5 {
                    ld.p.set("mode", 1.0);
                }
                let ctx = Ctx { std: &std, frame: f, abs_start: f * n };
                let a0 = (f as f64 * n as f64 * AUDIO_RATE / std.fs).floor() as usize;
                let a1 = ((f + 1) as f64 * n as f64 * AUDIO_RATE / std.fs).floor() as usize;
                let au: Vec<f32> = (a0..a1).map(tone).collect();
                let mut b = Block { video: frame(&std, f as usize), audio: au.clone(), audio_r: au, ..Block::new() };
                ld.process(&ctx, &mut b);
                if f == 4 {
                    last = b.video.clone();
                }
                if f < 6 {
                    continue;
                }
                let sound = rms(&b.audio);
                if memory {
                    // (the odd frames after: against the last frame with its chroma inverted)
                    let mut want = last.clone();
                    if (f - 4) % 2 == 1 {
                        let wins = colour_windows(&std, f * n, n as usize, ld.latency());
                        invert_chroma(&mut want, &wins, &ld.inner.as_ref().unwrap().player.cbp);
                    }
                    let d = b.video.iter().zip(&want).map(|(a, b)| (a - b).abs()).fold(0f32, f32::max);
                    assert!(d < 0.01 * (std.v_white - std.v_sync), "frame {f}: the memory still differs by {d}");
                    assert!(sound > 0.1, "frame {f}: the sound goes on in a memory still ({sound})");
                } else {
                    // the picture lines' active part black; the syncs there (the output is the
                    // stage's latency late)
                    let l = 100 * std.spl + ld.latency();
                    let k = |t: f64| l + std.lead + (t * std.fs) as usize;
                    let pic = &b.video[k(20e-6)..k(40e-6)];
                    assert!(pic.iter().all(|&v| (v - std.v_black).abs() < 1e-3), "frame {f}: paused, the picture black");
                    assert!((b.video[k(2e-6)] - std.v_sync).abs() < 0.05 * (std.v_white - std.v_sync), "frame {f}: the line sync kept");
                    assert!(sound < 1e-3, "frame {f}: paused, the sound muted ({sound})");
                }
            }
        }
        // CAV still: frames of the same parity after the jump alike though the input moves, and
        // carrying the picture
        let mut ld = Laserdisc::new(&std);
        ld.p.set("format", 0.0);
        let mut outs = Vec::new();
        for f in 0..10u64 {
            if f == 5 {
                ld.p.set("mode", 1.0);
            }
            let ctx = Ctx { std: &std, frame: f, abs_start: f * n };
            let mut b = Block { video: frame(&std, f as usize), ..Block::new() };
            ld.process(&ctx, &mut b);
            outs.push(b.video);
        }
        let diff = |a: &[f32], b: &[f32]| a.iter().zip(b).map(|(x, y)| (x - y).abs()).sum::<f32>() / a.len() as f32;
        let (still, moving) = (diff(&outs[7], &outs[9]), diff(&outs[2], &outs[4]));
        assert!(still < 0.2 * moving, "CAV still {still}, play {moving}");
        let (r_still, r_play) = (rms(&outs[9]), rms(&outs[3]));
        assert!((20.0 * (r_still / r_play).log10()).abs() < 1.0, "CAV still: the picture there ({r_still} against {r_play})");
    }

    /// (v0.8.127) The NTSC colour framing and the pause screen line up with the stage's output
    /// (its latency late on the line grid; found at the knobs' extremes): a CAV still's frames
    /// alternate their chroma as the signal does — burst and picture, to the picture's right
    /// edge —; a CLV pause is black over the whole picture, its syncs and burst kept.
    #[test]
    fn colour_framing_lines_up() {
        let std = Standard::new(System::NtscM);
        let n = std.samples_per_frame();
        // the flat field with a burst and a flat colour to the picture's edges, the subcarrier
        // running on (180° a frame, as NTSC's does)
        let field = |f: usize| {
            let mut v = flat(&std);
            let (bs, be) = ((std.burst_start * std.fs) as usize, ((std.burst_start + 2.5e-6) * std.fs) as usize);
            let (a, e) = ((std.active_start * std.fs) as usize, (std.active_end * std.fs) as usize);
            for (li, line) in v.chunks_exact_mut(std.spl).enumerate() {
                for i in (bs..be).chain(a..e) {
                    let t = ((f * n + li * std.spl + std.lead + i) as f64) / std.fs;
                    line[std.lead + i] += 0.15 * (2.0 * std::f64::consts::PI * std.fsc * t).sin() as f32;
                }
            }
            v
        };
        let rms = |x: &[f32]| {
            let m = x.iter().sum::<f32>() / x.len() as f32;
            (x.iter().map(|v| (v - m) * (v - m)).sum::<f32>() / x.len() as f32).sqrt()
        };
        // CAV still from frame 3: frames 6, 7, 8 the same frame off the disc
        let mut ld = Laserdisc::new(&std);
        ld.p.set("format", 0.0);
        ld.p.set("vcnr", 75.0);
        let mut outs = Vec::new();
        for f in 0..9usize {
            if f == 3 {
                ld.p.set("mode", 1.0);
            }
            let ctx = Ctx { std: &std, frame: f as u64, abs_start: (f * n) as u64 };
            let mut b = Block { video: field(f), ..Block::new() };
            ld.process(&ctx, &mut b);
            outs.push(b.video);
        }
        let lat = ld.latency();
        let at = |t: f64| 100 * std.spl + std.lead + lat + (t * std.fs) as usize;
        for (what, t0, t1) in [("burst", std.burst_start + 0.5e-6, std.burst_start + 2.0e-6), ("picture", 30e-6, 32e-6), ("its right edge", std.active_end - 2.4e-6, std.active_end - 0.4e-6)] {
            for m in [6, 7] {
                let (x, y) = (&outs[m][at(t0)..at(t1)], &outs[m + 1][at(t0)..at(t1)]);
                let sum: Vec<f32> = x.iter().zip(y).map(|(a, b)| a + b).collect();
                let dif: Vec<f32> = x.iter().zip(y).map(|(a, b)| a - b).collect();
                assert!(rms(&sum) < 0.2 * rms(&dif), "CAV still, frames {m}/{}: the {what}'s chroma not alternating ({} against {})", m + 1, rms(&sum), rms(&dif));
            }
        }
        // CLV pause from frame 3 (no memory): line 100 black over the whole picture, the burst and
        // the sync there
        let mut ld = Laserdisc::new(&std);
        ld.p.set("vcnr", 75.0);
        let mut burst_play = 0.0;
        for f in 0..6usize {
            if f == 3 {
                ld.p.set("mode", 1.0);
            }
            let ctx = Ctx { std: &std, frame: f as u64, abs_start: (f * n) as u64 };
            let mut b = Block { video: field(f), ..Block::new() };
            ld.process(&ctx, &mut b);
            let v = &b.video;
            let burst = rms(&v[at(std.burst_start + 0.5e-6)..at(std.burst_start + 2.0e-6)]);
            if f == 2 {
                burst_play = burst;
            }
            if f >= 4 {
                let pic = &v[at(std.active_start + 0.3e-6)..at(std.active_end - 0.3e-6)];
                let worst = pic.iter().map(|&x| (x - std.v_black).abs()).fold(0f32, f32::max);
                assert!(worst < 1e-3, "frame {f}: paused, the picture not black ({worst})");
                assert!(burst > 0.7 * burst_play, "frame {f}: paused, the burst {burst} (played {burst_play})");
                assert!((v[at(2e-6)] - std.v_sync).abs() < 0.05 * (std.v_white - std.v_sync), "frame {f}: paused, the sync");
            }
        }
    }

    /// A flat 50 IRE field with its line syncs, and a quiet stereo programme sound.
    fn flat(std: &Standard) -> Vec<f32> {
        let mut v = vec![0.0f32; std.samples_per_frame()];
        let sw = (std.hsync_w * std.fs) as usize;
        let (a, e) = ((std.active_start * std.fs) as usize, (std.active_end * std.fs) as usize);
        let mid = std.v_black + 0.5 * (std.v_white - std.v_black);
        for line in v.chunks_exact_mut(std.spl) {
            line[std.lead..std.lead + sw].fill(std.v_sync);
            line[std.lead + a..std.lead + e].fill(mid);
        }
        v
    }

    /// The video S/N the way spec sheets take it: a flat 50 IRE field, the composite out,
    /// unweighted (each line's mean taken off; the player's 4.6 MHz video filter), against 100
    /// IRE; lines 40–200 of frames 8 … `frames`.
    fn video_sn(sys: System, set: &[(&str, f32)], frames: u64) -> f64 {
        let std = Standard::new(sys);
        let mut ld = Laserdisc::new(&std);
        for &(k, x) in set {
            ld.p.set(k, x);
        }
        let n = std.samples_per_frame() as u64;
        let (a, e) = ((std.active_start * std.fs) as usize, (std.active_end * std.fs) as usize);
        let (mut acc, mut cnt) = (0f64, 0usize);
        for f in 0..frames {
            let ctx = Ctx { std: &std, frame: f, abs_start: f * n };
            let mut b = Block { video: flat(&std), ..Block::new() };
            ld.process(&ctx, &mut b);
            if f >= 8 {
                let lat = ld.latency();
                for l in 40..200 {
                    let s0 = l * std.spl + std.lead + lat;
                    let x = &b.video[s0 + a + 40..s0 + e - 40];
                    let m = x.iter().sum::<f32>() / x.len() as f32;
                    acc += x.iter().map(|&v| ((v - m) as f64).powi(2)).sum::<f64>();
                    cnt += x.len();
                }
            }
        }
        20.0 * (std.v_white as f64 / (acc / cnt as f64).sqrt()).log10()
    }

    /// (v0.8.127) The video S/N against the published figures (DECISIONS 343): at the typical
    /// disc's C/N (62 dB in 30 kHz) a CLV disc inside Pioneer's 38–43 dB, a CAV disc's outer
    /// tracks better (the faster track: the MTF up, the disc's noise spread thinner), within
    /// the spec sheets' 45–51 dB (CAV test discs).
    #[test]
    fn video_sn_published() {
        let clv = video_sn(System::NtscM, &[], 14);
        let cav = video_sn(System::NtscM, &[("format", 0.0), ("position", 0.95)], 14);
        assert!((38.0..43.0).contains(&clv), "CLV {clv:.1} dB");
        assert!((43.0..51.0).contains(&cav) && cav > clv + 3.0, "CAV outer {cav:.1} dB (CLV {clv:.1})");
    }

    /// (v0.8.127) The dropout compensator: a 2 µs loss of the reflective layer is hidden from
    /// its start (the line 2H above — on a flat field, the field) and counted; a 0.1 µs speck
    /// (with the spot's edges, ~0.25 µs of low RF) is shorter than the detector's 0.3 µs: it
    /// passes, an FM click, and is not counted.
    #[test]
    fn doc_hides_dropouts_not_specks() {
        let std = Standard::new(System::NtscM);
        let mut ld = Laserdisc::new(&std);
        ld.p.set("vcnr", 75.0);
        let n = std.samples_per_frame();
        let mid = std.v_black + 0.5 * (std.v_white - std.v_black);
        let os = os_factor(&std) as f64;
        let mut out = Vec::new();
        for f in 0..6u64 {
            if f == 3 {
                // on frame 5's line 100 at 25 µs (2 µs) and line 120 at 25 µs (0.1 µs): the disc
                // position the player reads for those output samples
                let inn = ld.inner.as_mut().unwrap();
                let at = |l: usize| ((5 * n + l * std.spl + std.lead) as f64 + 25e-6 * std.fs - inn.player.d0 as f64) * os;
                let (p1, p2) = (at(100), at(120));
                inn.disc.push_defect(p1, 2e-6 * std.fs * os, 0.0);
                inn.disc.push_defect(p2, 0.1e-6 * std.fs * os, 0.0);
            }
            let ctx = Ctx { std: &std, frame: f, abs_start: f * n as u64 };
            let ev0 = ld.inner.as_ref().map_or(0, |i| i.player.drop_events);
            let mut b = Block { video: flat(&std), ..Block::new() };
            ld.process(&ctx, &mut b);
            if f == 5 {
                assert_eq!(ld.inner.as_ref().unwrap().player.drop_events - ev0, 1, "one dropout counted");
                out = b.video;
            }
        }
        let lat = ld.latency();
        let dev = |l: usize| {
            let s0 = l * std.spl + std.lead + lat + (23e-6 * std.fs) as usize;
            out[s0..s0 + (6e-6 * std.fs) as usize].iter().map(|&v| (v - mid).abs()).fold(0f32, f32::max)
        };
        let span = std.v_white - std.v_sync;
        assert!(dev(100) < 0.03 * span, "the 2 µs dropout hidden: {:.3}", dev(100) / span);
        assert!(dev(120) > 0.05 * span, "the 0.1 µs speck passes: {:.3}", dev(120) / span);
    }

    /// (v0.8.127) A loss longer than 2H: the DOC substitutes lines it substituted (PAL: each
    /// through its chroma inversion again). The picture stays in the signal's range however long
    /// the loss: the pickup 0.45 track off (the RF low most of the time), a CAV scan of 6 tracks,
    /// the look-ahead's first CLV turn (nothing cut there yet) — found blown up to 10²⁴ on PAL at
    /// the knobs' extremes (`chroma_bp`'s ripple gained ~1.5 % a pass); the PAL DOC's band-pass
    /// within [0, 1] at every frequency.
    #[test]
    fn long_dropouts_stay_bounded() {
        let pal = Standard::new(System::PalBG);
        let h = player::doc_bp(&pal);
        let c = (h.len() / 2) as f64;
        for k in 0..=4096 {
            let w = std::f64::consts::PI * k as f64 / 4096.0;
            let a: f64 = h.iter().enumerate().map(|(i, &x)| x as f64 * (w * (i as f64 - c)).cos()).sum();
            assert!((-1e-6..=1.0).contains(&a), "the band-pass at {:.2} MHz: {a}", w / std::f64::consts::PI * 0.5 * pal.fs / 1e6);
        }
        let sets: [(System, &[(&str, f32)]); 4] = [
            (System::PalBG, &[("tracking", 0.45)]),
            (System::NtscM, &[("tracking", 0.45)]),
            (System::PalBG, &[("mode", 2.0), ("scan_n", 6.0), ("format", 0.0)]),
            (System::PalBG, &[("lookahead", 1.0), ("position", 1.0)]),
        ];
        for (sys, set) in sets {
            let std = Standard::new(sys);
            let mut ld = Laserdisc::new(&std);
            for &(k, x) in set {
                ld.p.set(k, x);
            }
            let n = std.samples_per_frame();
            // the flat field with a band of subcarrier in its middle third (the chroma the PAL DOC
            // inverts)
            let mut v = flat(&std);
            let (a, e) = ((std.active_start * std.fs) as usize, (std.active_end * std.fs) as usize);
            for (li, line) in v.chunks_exact_mut(std.spl).enumerate() {
                for i in a + (e - a) / 3..a + 2 * (e - a) / 3 {
                    let t = ((li * std.spl + std.lead + i) as f64) / std.fs;
                    line[std.lead + i] += 0.2 * (2.0 * std::f64::consts::PI * std.fsc * t).sin() as f32;
                }
            }
            let mut big = 0f32;
            for f in 0..8u64 {
                let ctx = Ctx { std: &std, frame: f, abs_start: f * n as u64 };
                let mut b = Block { video: v.clone(), ..Block::new() };
                ld.process(&ctx, &mut b);
                big = b.video.iter().fold(big, |m, &x| if x.is_finite() { m.max(x.abs()) } else { f32::INFINITY });
            }
            assert!(big < 3.0, "{sys:?} {set:?}: the picture reached {big}");
        }
    }

    /// (v0.8.127) Prints the video S/N the way spec sheets take it (a flat 50 IRE field, the
    /// composite out, unweighted: each line's mean taken off, against 100 IRE) and the analog
    /// sound's (silence, no CX, re the 0 dB reference) for formats and positions.
    /// `cargo test ... measure_sn -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn measure_sn() {
        for sys in [System::NtscM, System::PalBG] {
            for (fmt, pos) in [(1.0, 0.3), (0.0, 0.3), (0.0, 0.95)] {
                let std = Standard::new(sys);
                let mut ld = Laserdisc::new(&std);
                ld.p.set("format", fmt);
                ld.p.set("position", pos);
                ld.p.set("cx", 0.0);
                if let Ok(c) = std::env::var("LD_VCNR") {
                    ld.p.set("vcnr", c.parse().unwrap());
                }
                if let Ok(c) = std::env::var("LD_XT") {
                    ld.p.set("crosstalk", c.parse().unwrap());
                }
                let n = std.samples_per_frame() as u64;
                let sw = (std.hsync_w * std.fs) as usize;
                let (a, e) = ((std.active_start * std.fs) as usize, (std.active_end * std.fs) as usize);
                let mid = std.v_black + 0.5 * (std.v_white - std.v_black);
                let (mut acc, mut cnt, mut snd) = (0f64, 0usize, Vec::new());
                for f in 0..24u64 {
                    let mut v = vec![0.0f32; n as usize];
                    for line in v.chunks_exact_mut(std.spl) {
                        line[std.lead..std.lead + sw].fill(std.v_sync);
                        line[std.lead + a..std.lead + e].fill(mid);
                    }
                    let ctx = Ctx { std: &std, frame: f, abs_start: f * n };
                    let a0 = (f as f64 * n as f64 * AUDIO_RATE / std.fs).floor() as usize;
                    let a1 = ((f + 1) as f64 * n as f64 * AUDIO_RATE / std.fs).floor() as usize;
                    let mut b = Block { video: v, audio: vec![0.0; a1 - a0], audio_r: vec![0.0; a1 - a0], ..Block::new() };
                    ld.process(&ctx, &mut b);
                    if f >= 8 {
                        let lat = ld.latency();
                        for l in 40..200 {
                            let s0 = l * std.spl + std.lead + lat;
                            let x = &b.video[s0 + a + 40..s0 + e - 40];
                            let m = x.iter().sum::<f32>() / x.len() as f32;
                            acc += x.iter().map(|&v| ((v - m) as f64).powi(2)).sum::<f64>();
                            cnt += x.len();
                        }
                        snd.extend_from_slice(&b.audio);
                    }
                }
                let sn = 20.0 * (std.v_white as f64 / (acc / cnt as f64).sqrt()).log10();
                let m = snd.iter().sum::<f32>() / snd.len() as f32;
                let r = (snd.iter().map(|v| (v - m) * (v - m)).sum::<f32>() / snd.len() as f32).sqrt();
                let asn = 20.0 * (0.4 / 2f32.sqrt() / r.max(1e-9)).log10();
                eprintln!("{sys:?} {} pos {pos}: video S/N {sn:.1} dB, C/N here {:.1} dB, sound S/N {asn:.1} dB", if fmt == 0.0 { "CAV" } else { "CLV" }, figures(&ld.p, &std).cnr_here);
            }
        }
    }

    /// (v0.8.127) The analog sound's hiss (silence, 20 Hz – 20 kHz) against the 0 dB
    /// reference (40 % modulation): about 60 dB as the AES figures give for a typical disc, 14
    /// dB less with CX on the disc and in the player; the digital sound is the programme's
    /// 16-bit PCM.
    #[test]
    fn sound_noise_cx_and_digital() {
        let quiet: &dyn Fn(usize) -> f32 = &|_| 0.0;
        let snr = |x: &[f32]| {
            // (the last half: settled; 20 Hz high-pass by a running mean)
            let y = &x[x.len() / 2..];
            let m = y.iter().sum::<f32>() / y.len() as f32;
            let r = (y.iter().map(|v| (v - m) * (v - m)).sum::<f32>() / y.len() as f32).sqrt();
            20.0 * (0.4 / 2f32.sqrt() / r.max(1e-9)).log10()
        };
        let (_, l0, _) = run(System::NtscM, &[("cx", 0.0)], 40, false, quiet);
        let (_, l1, _) = run(System::NtscM, &[], 40, false, quiet);
        let (a, b) = (snr(&l0), snr(&l1));
        assert!((55.0..63.0).contains(&a), "no CX: {a} dB");
        assert!((b - a - 14.0).abs() < 2.5, "CX: {b} dB against {a}");
        // (PAL: Immink's ~10 dB better than NTSC)
        let (_, lp, _) = run(System::PalBG, &[("cx", 0.0)], 34, false, quiet);
        let pa = snr(&lp);
        assert!((pa - a - 10.0).abs() < 2.5, "PAL {pa} dB against NTSC {a}");
        // the CX mismatches the face warns of: a CX disc not decoded plays a quiet tone 14 dB
        // up; a disc without CX decoded, 14 dB down (−40 dB re the reference, 1 kHz)
        let q = |i: usize| 0.4 * 0.01 * (2.0 * std::f32::consts::PI * 1000.0 * i as f32 / 48000.0).sin();
        let lvl = |x: &[f32]| 20.0 * (x[x.len() / 2..].iter().map(|v| v * v).sum::<f32>() / (x.len() / 2) as f32).sqrt().log10();
        let (_, t0, _) = run(System::NtscM, &[("cx", 0.0), ("cx_dec", 2.0)], 20, false, &q);
        let (_, t1, _) = run(System::NtscM, &[("cx", 1.0), ("cx_dec", 2.0)], 20, false, &q);
        let (_, t2, _) = run(System::NtscM, &[("cx", 0.0), ("cx_dec", 1.0)], 20, false, &q);
        let (r0, r1, r2) = (lvl(&t0), lvl(&t1), lvl(&t2));
        assert!((r1 - r0 - 14.0).abs() < 1.5, "CX disc undecoded: {:.1} dB", r1 - r0);
        assert!((r2 - r0 + 14.0).abs() < 1.5, "plain disc decoded: {:.1} dB", r2 - r0);
        let tone = |i: usize| 0.3 * (2.0 * std::f32::consts::PI * 997.0 * i as f32 / 48000.0).sin();
        let (_, d, _) = run(System::NtscM, &[("digital", 1.0), ("audio_out", 1.0)], 6, false, &tone);
        // (after the first block: the player fades its sound in; the CD master's 20 kHz filter
        // delays it 48 samples, its dither ±1 LSB)
        let err = d.iter().enumerate().skip(1602).map(|(i, &v)| (v - tone(i - 48)).abs()).fold(0f32, f32::max);
        assert!(err < 2e-4, "digital sound off by {err}");
    }
}
