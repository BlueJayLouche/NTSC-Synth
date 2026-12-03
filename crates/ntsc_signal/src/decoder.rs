//! Receiver: rebuilds the picture from the composite waveform alone.
//!
//! Structure follows a real TV set:
//! 1. Sync separator: boxcar-filtered slicer at 50 % of the measured sync
//!    amplitude (sync AGC, levels re-acquired from the sync tip), sub-sample
//!    edge timing on a lightly filtered signal, pulse classification.
//! 2. Vertical: either an ideal digital vsync detector or an analog RC
//!    integrator + a V oscillator free-running below the field rate,
//!    triggered early within its pull-in range (V hold: can lose lock, roll).
//! 3. Horizontal: digital = ideal line-locked timebase (each line on its own
//!    sync); analog = free-running H oscillator (H hold) held by a φ1
//!    flywheel AFC (sawtooth comparator, lag-lead filter, hold-in range,
//!    coincidence detector: lock indicator, fast while out of lock).
//! 4. Raster: every H line is placed vertically by its time since the last
//!    vertical retrace, so interlace, rolling, VBI bars etc. emerge naturally.
//! 5. Per line: DC restore (back-porch / sync-tip clamp or none), sync AGC,
//!    Y/C separation (notch / comb), synchronous demodulation with a burst PLL
//!    (crystal error, hue drift), ACC, colour killer, PAL V-switch ident,
//!    SECAM FM discriminator + Db/Dr delay line, luma peaking.

use ntsc_base::dsp::{bandpass, carrier_tables, design_from_response, fir, fir2, fir_mag, hilbert, lerp_many, lowpass, wrap_pi, Biquad, Rng};
use ntsc_base::stage::{wire, Block, Param, ParamSet};
use ntsc_base::standard::{ColorSystem, Scan, Standard};
use crate::vbi::{CcDecoder, VbiMonitor, VbiStatus};
use rayon::prelude::*;
use std::collections::VecDeque;
use std::f64::consts::PI;

/// The picture lift at Brightness 0 (fraction of white): with the setup
/// removed exactly, the darkest greys of a picture would be crushed into
/// black on a set at its default settings ("Standard" setup).
pub const BRIGHT_ZERO: f32 = 0.01;

/// Quality of the CRT driver's low-pass (`crt_bw`): 2 % step overshoot, as
/// the TDA6107JF's (ζ 0.78).
const CRT_Q: f64 = 0.64;


/// Receiver parameter set (UI / presets).
pub fn decoder_params() -> ParamSet {
    ParamSet::new(vec![
        Param::choice("input", "Input", &["Composite", "S-Video (Y/C)", "Component (YPbPr)", "RGB (sync on green)"], 0)
            .in_group("Input"),
        // Digital (ideal): a line-locked timebase (every line starts on its
        // own sync edge; the H AFC settings below do not act) and an ideal
        // V detector. Analog (CRT): free-running H and V oscillators locked
        // by a flywheel AFC (φ1) and a triggered V oscillator. Analog by
        // default (v0.8.113, owner: a TV's own sync); saved receivers keep
        // theirs.
        Param::choice("sync_mode", "Sync", &["Digital (ideal)", "Analog (CRT)"], 1).in_group("Sync / deflection"),
        // φ1 loop speed (analog): the share of a line's phase error
        // corrected per line (critically damped loop: time constant ≈ 2 /
        // gain lines). 0.14 ≈ 14 lines (≈ 0.9 ms): the "long" constant of
        // 10–20 lines of a normal broadcast set (Sony US3873766); 1 = no
        // flywheel (every line on its own pulse; the default before v0.8.92).
        Param::log("h_lock", "H AFC gain (analog, per line)", 0.005, 1.0, 0.14, "").in_group("Sync / deflection"),
        // free-running line oscillator: the hold knob / the set's own
        // tolerance (analog; the digital timebase free-runs here too when
        // there is no sync). TDA2595: adjustment range ±10 %; the default
        // is a set adjusted close to, not exactly on, the line rate.
        Param::float("h_hold", "H hold (free-run offset, + = slower)", -10.0, 10.0, 0.5, "%").in_group("Sync / deflection"),
        // the oscillator's control range around its free-running frequency
        // (analog): a source further off tears. TDA2579 ±700–800 Hz, TDA2595
        // ±680 Hz: ≈ ±5 % of the line rate.
        Param::float("h_range", "H hold-in range (±, analog)", 0.5, 10.0, 5.0, "%").in_group("Sync / deflection"),
        // φ1 loop's static gain (frequency change per µs of phase error;
        // TDA2579: 2 / 5 / 3 kHz/µs slow / normal / fast): the picture shift
        // an off-tune H hold leaves while locked (5 kHz/µs: 0.03 µs per %).
        // One per time constant (`afc_speed`, the coincidence switch and the
        // vertical-blanking switch choose which is in use).
        Param::log("afc_sens", "H AFC static gain, normal (analog)", 0.3, 20.0, 5.0, "kHz/µs").in_group("Sync / deflection"),
        // V oscillator (analog): free-running a little below the field rate
        // (TDA1170 test circuit: 48.5 Hz for 50 Hz, 97 %; a signal without V
        // sync rolls slowly) and triggered early by the integrated V sync,
        // up to `v_range` of the field rate above its free-running frequency
        // (TDA1170: 14 Hz at 50 Hz). The V hold moves the free-running
        // frequency: the picture locks from −(100 − free-run) % (faster:
        // rolls up beyond) to about +(range − (100 − free-run)) % (slower).
        Param::float("v_hold", "V hold (analog; + = slower)", -15.0, 40.0, 0.0, "%").in_group("Sync / deflection"),
        // (the range: a wider one pulls in further but lets noise trigger
        // the retrace earlier; 15 % opens the acceptance window at 0.89 of
        // a field, as before v0.8.93; TDA1170 at most 14 Hz of 50)
        Param::float("v_range", "V sync pull-in range (analog, above the free-running frequency)", 5.0, 40.0, 15.0, "%").in_group("Sync / deflection"),
        Param::float("v_free", "V free-running frequency at hold 0 (of the field rate)", 80.0, 100.0, 97.0, "%").in_group("Sync / deflection"),
        // The separator only (both sync modes): 0 = cheap old set (no noise
        // filter: noise spikes pass as sync, any pulse feeds the AFC; slow
        // to re-acquire its levels), 0.5 = typical set, 1 = studio monitor
        // (also rejects short spikes).
        Param::float("sync_q", "Sync separator quality (0 cheap · 0.5 typical · 1 studio)", 0.0, 1.0, 0.5, "")
            .in_group("Sync / deflection"),
        // The separator's level memory (both sync modes): how fast its
        // stored black level and sync-tip reference follow a level change
        // (hum, a DC step, a weaker sync). Its input is clamped at line rate
        // (sync-tip clamp: a level drop is followed at once, a rise and the
        // keyed black level over this time constant; TDA2579 pins 6 / 7),
        // so 50 / 60 Hz hum moves it by only a few mV per line. 0 = by the
        // quality: cheap self-biasing transistor 10 lines (strong hum still
        // tears it), typical 3, studio 2.
        Param::float("sync_tau", "Sync separator level time constant (0 = by quality)", 0.0, 100.0, 0.0, "lines")
            .in_group("Sync / deflection"),
        // In heavy noise the sync separator's filter widens (as an
        // integrating separator's RC) so it keeps finding the pulses: a
        // snowy but locked / rolling picture down to a few dB; Fixed keeps
        // the set's own filter (loses sync around 15 dB).
        Param::choice("sync_nf", "Sync noise filter", &["Adaptive (widens in noise)", "Fixed"], 0).in_group("Sync / deflection"),
        Param::float("sync_nf_max", "Sync noise filter: longest", 0.5, 4.0, 2.5, "µs").in_group("Sync / deflection"),
        Param::float("sync_nf_thr", "Sync noise filter: from noise (of sync)", 5.0, 100.0, 25.0, "%").in_group("Sync / deflection"),
        // the weakest sync the separator slices (its comparator's offset and
        // hysteresis): TDA2579C sync pulse amplitude 0.05 … 1 V at pin 5; a
        // weaker sync is not separated — no lock
        Param::float("sync_min", "Sync separator: weakest sync it slices", 0.0, 150.0, 50.0, "mV").in_group("Sync / deflection"),
        // H AFC switch (analog; some sets: "VTR / TV"): the φ1 loop's
        // speed. Normal = the AFC gain; Slow (TV) = × slow factor with the
        // φ1 detector gated to a 7.5 µs window while in sync (noise immune
        // broadcast setting, TDA2579 / TDA2595); Fast (VCR) = × fast factor
        // (follows a VCR's timebase errors: less skew and flagging, more
        // jitter on noise). With the coincidence switch the set itself runs
        // fast while out of lock (catching; TDA2579, TDA2595).
        Param::choice("afc_speed", "H AFC time constant (analog)", &["Normal", "Slow (TV)", "Fast (VCR)"], 0).in_group("Sync / deflection"),
        Param::log("afc_slow_x", "Slow AFC gain ×", 0.02, 1.0, 0.25, "").in_group("Sync / deflection"),
        Param::log("afc_fast_x", "Fast AFC gain ×", 1.0, 20.0, 4.0, "").in_group("Sync / deflection"),
        Param::toggle("afc_auto", "H AFC fast while out of lock (coincidence detector, analog)", true).in_group("Sync / deflection"),
        // TDA2579: the normal time constant is switched to fast during the
        // vertical blanking (from the equalising pulses to the end of
        // blanking), so a VCR's head-switch timing jump just before the V
        // sync is caught before the top of the picture (Slow / gated: not)
        Param::toggle("afc_vbl", "H AFC fast during vertical blanking (TDA2579, analog)", true).in_group("Sync / deflection"),
        Param::log("afc_sens_slow", "H AFC static gain, slow (analog)", 0.3, 20.0, 2.0, "kHz/µs").in_group("Sync / deflection"),
        Param::log("afc_sens_fast", "H AFC static gain, fast (analog)", 0.3, 20.0, 3.0, "kHz/µs").in_group("Sync / deflection"),
        // Second AFC loop (φ2): the horizontal output stage's delay grows
        // with the beam current it supplies; φ2 compares the flyback with
        // the oscillator and cancels it. Less than 100 %: bright parts of
        // the picture shift / bend sideways.
        Param::float("afc2", "φ2 flyback correction", 0.0, 100.0, 100.0, "%").in_group("Sync / deflection"),
        Param::float("afc2_shift", "Picture shift at full white (+ = right)", -3.0, 3.0, 0.6, "µs").in_group("Sync / deflection"),
        Param::log("afc2_tau", "Beam-current time constant", 10.0, 20000.0, 300.0, "µs").in_group("Sync / deflection"),
        // Interlace pairing (analog V only): noise and mains hum on the
        // vertical integrator, and a fixed offset of one field, move the
        // retrace; 100 % of the line pitch = one field's lines on the
        // other's (fully paired; gradually with "Lines between rows").
        Param::float("il_pair", "Interlace pairing error (analog V)", -100.0, 100.0, 0.0, "%").in_group("Sync / deflection"),
        Param::float("il_noise", "V integrator noise jitter (analog V)", 0.0, 100.0, 0.0, "%").in_group("Sync / deflection"),
        Param::float("il_hum", "V integrator mains hum (analog V)", 0.0, 100.0, 0.0, "%").in_group("Sync / deflection"),
        // the mains the set runs on: Auto = 60 Hz with a 525-line system,
        // 50 Hz with a 625-line one (NTSC 59.94 fields against 60 Hz mains:
        // the hum beats slowly), or the value below. The mains is not tied
        // to the station's field rate: its phase is arbitrary and its
        // frequency wanders around the nominal (grids: ±0.1–0.2 Hz), so the
        // hum moves the picture slowly up and down on 625 lines too.
        Param::choice("il_mains", "Mains frequency", &["Auto (60 Hz for 525 lines, 50 Hz for 625)", "Manual"], 0)
            .in_group("Sync / deflection"),
        Param::float("il_hum_hz", "Mains frequency (manual)", 45.0, 65.0, 60.0, "Hz").in_group("Sync / deflection"),
        Param::float("il_mains_dev", "Mains frequency wander (rms)", 0.0, 0.5, 0.1, "Hz").in_group("Sync / deflection"),
        // (analog V) a line that falls between two rows lights both, by
        // how far it is from each: pairing shows gradually (line structure
        // grows), not only at 50 %
        Param::toggle("sub_line", "Lines between rows (gradual pairing, analog V)", true).in_group("Sync / deflection"),
        // DC restore at the video input (the input clamp). The clamps
        // have memory: the coupling capacitor moves 1 − e^(−1/`clamp_tau`)
        // of the way per line, so the porch noise of one line does not
        // shift that whole line (no streaks in snow) while hum and DC steps
        // go within a few lines. Back porch: keyed by the line timebase
        // (sandcastle burst key, TDA2579; the clamp pulse from ~1 µs into
        // it, TDA4670, to its end: 6.05–8.6 µs after 0H, over the burst —
        // the luma path has the chroma trapped out, US4811087 samples over
        // the colour burst); the gate's mean over whole subcarrier cycles. Sync tip: a
        // self-keyed peak clamp (the most negative excursion of the last
        // line: works without H lock). Component / RGB: the wire with sync
        // is sync-tip clamped at −300 mV, the others (no sync) always at
        // their back porch. None = AC coupled: a series capacitor, no clamp
        // — the static DC is blocked and the black level floats with the
        // picture's average (time constant `ac_tau`; right at the APL
        // "Picture level with no shift").
        Param::choice("clamp", "DC restore (input clamp)", &["Back-porch clamp", "Sync-tip clamp", "None (AC coupled)"], 0)
            .in_group("DC restore / ABL"),
        // (default 3 lines: 60 Hz hum −23 dB, 50 Hz −24 dB — a keyed
        // first-order loop rejects hum by ~1 / (2π f τ); before v0.8.93 5
        // lines, −18 / −20 dB, on a 0.8 µs NTSC porch window; the 2.5 µs
        // gate's mean is less noisy, so the streaks in snow are no worse
        // than before on PAL and lower on NTSC)
        Param::log("clamp_tau", "Input clamp time constant (0.3 = hard clamp)", 0.3, 300.0, 3.0, "lines").in_group("DC restore / ABL"),
        // US4516042: a noise detector on the clamp's porch sample slows the
        // clamp as the noise rises (up to the time constant below at a
        // porch noise of 25 % of the sync amplitude). Its transient
        // detector keeps a large deviation (a DC step, an impulse) out of
        // the noise measurement for a short time — unless such deviations
        // come too often (> 25 % of the lines: that is noise); it does not
        // speed the clamp up: in heavy noise a DC step is followed at the
        // slow time constant too.
        Param::choice("clamp_nf", "Input clamp in noise", &["Fixed time constant", "Slower in noise (US4516042)"], 0)
            .in_group("DC restore / ABL"),
        // (the noise detector only slows the clamp: a value below the
        // normal time constant acts as it — the label says so; before
        // v0.8.98 it was raised silently)
        Param::log("clamp_tau_max", "Input clamp time constant in heavy noise (at least the normal one)", 1.0, 3000.0, 100.0, "lines").in_group("DC restore / ABL"),
        Param::log("ac_tau", "Input coupling time constant (DC restore: None)", 1.0, 3000.0, 100.0, "ms").in_group("DC restore / ABL"),
        // Partial DC restoration (after the clamp: the video output stage
        // to the tube): only this share of the picture's DC reaches the
        // tube; the rest floats with the average picture level (dark scenes
        // greyish, bright scenes crush the blacks), over its own coupling
        // time constant. `dc_ref` is the no-shift point of both couplings
        // (this one and the AC-coupled input).
        Param::float("dc_ratio", "DC transmission (to the tube)", 0.0, 100.0, 100.0, "%").in_group("DC restore / ABL"),
        Param::log("dc_tau", "Tube coupling time constant (DC transmission < 100 %)", 1.0, 3000.0, 100.0, "ms").in_group("DC restore / ABL"),
        Param::float("dc_ref", "Picture level with no shift (APL; tube coupling, AC-coupled input)", 0.0, 100.0, 40.0, "%")
            .in_group("DC restore / ABL"),
        // Beam-current limiter: above a threshold of average beam current
        // the contrast and brightness are pulled down (fast attack, slow
        // release; a feedback loop on the measured current).
        Param::toggle("abl", "Beam-current limiter (ABL)", false).in_group("DC restore / ABL"),
        Param::float("abl_thr", "ABL threshold (of full white)", 5.0, 100.0, 45.0, "%").in_group("DC restore / ABL"),
        Param::float("abl_strength", "ABL strength", 0.0, 8.0, 1.5, "").in_group("DC restore / ABL"),
        Param::log("abl_attack", "ABL attack", 0.1, 300.0, 10.0, "ms").in_group("DC restore / ABL"),
        Param::log("abl_release", "ABL release", 10.0, 5000.0, 300.0, "ms").in_group("DC restore / ABL"),
        Param::float("abl_bright", "ABL brightness share", 0.0, 1.0, 0.3, "").in_group("DC restore / ABL"),
        // Y/C separation (indices 0 and 1 are the pre-v0.8.87 choices):
        // Notch = the luma trap of a good set (a steep 4th-order LC band-stop
        // at the subcarrier, "Luma notch width"; rings after an edge only);
        // No trap = cheap set, the whole chroma stays in the luma (dots
        // everywhere); Ceramic trap = a 2nd-order trap of finite depth and
        // width, can be detuned (dot crawl residue); comb filters on a
        // delay line of a fixed whole number of half subcarrier cycles
        // (NTSC 1H = 227.5 cycles, PAL 2H = 567.5: the subcarrier inverts
        // over it): 2-line (hanging dots on vertical colour edges), 3-line
        // (the line before and after), adaptive 3-line (chooses the matching
        // line per pixel). NTSC-4.43 has no comb (its subcarrier does not
        // invert from line to line): the notch is used (status says so).
        Param::choice(
            "yc",
            "Y/C separation",
            &[
                "Notch",
                "Comb 2-line (NTSC 1H · PAL 2H delay)",
                "No trap (cheap set)",
                "Ceramic trap",
                "Comb 3-line (NTSC ±1H · PAL ±2H)",
                "Adaptive comb (3-line)",
            ],
            0,
        )
        .in_group("Luma / chroma"),
        // the notch's half-width at −3 dB. 1.0 MHz: chroma 3.58 ± 0.5 MHz
        // down ≥ 12 dB (US4677462 traps that band; at 0.6 the 4th-order
        // band-stop gave only −5 dB there, leaving hard hanging dots at
        // every colour edge), luma −3 dB at ~2.6 MHz NTSC — a notch set
        // extracts chroma over ~2.5–4.5 MHz (Intersil/Renesas AN9644)
        Param::float("notch_bw", "Luma notch width (± at −3 dB, NTSC / PAL)", 0.3, 1.5, 1.0, "MHz").in_group("Luma / chroma"),
        // SECAM's FM carrier swings over 3.9–4.756 MHz (and further on
        // the anti-bell's peaks): its trap ("Notch", at the bell's centre
        // 4.286 MHz) is wider (TDA8310A trap: Q 2 ≈ ±1.07 MHz); narrower
        // leaves the carrier's dots in saturated colours, wider softens luma
        Param::float("secam_trap_bw", "SECAM luma notch width (± at −3 dB)", 0.3, 1.5, 1.0, "MHz").in_group("Luma / chroma"),
        // the comb's delay line off its nominal length (glass delay line
        // tolerance / temperature): chroma no longer cancels exactly
        // (dot residue, a hue / saturation error)
        Param::float("comb_err", "Comb delay-line error", -40.0, 40.0, 0.0, "ns").in_group("Luma / chroma"),
        Param::float("trap_depth", "Ceramic trap depth", 3.0, 40.0, 20.0, "dB").in_group("Luma / chroma"),
        Param::float("trap_bw", "Ceramic trap width (±)", 0.2, 1.5, 0.6, "MHz").in_group("Luma / chroma"),
        Param::float("trap_detune", "Ceramic trap detuning", -600.0, 600.0, 0.0, "kHz").in_group("Luma / chroma"),
        // the luma amplifier's bandwidth on the no-trap / ceramic-trap sets
        // (they rely on it to soften the dots; 0 = flat)
        Param::float("y_roll", "Luma roll-off (no-trap / trap sets)", 0.0, 6.0, 3.0, "MHz").in_group("Luma / chroma"),
        // luma path delay line that does not match the chroma path's delay
        // (+ = the luma arrives late: the picture sits right of its colour)
        Param::float("y_delay", "Luma delay error (+ = luma late)", -1000.0, 1000.0, 0.0, "ns").in_group("Luma / chroma"),
        // (every chroma bandwidth below: the −3 dB point of the whole
        // chroma channel, band-pass before the demodulator × low-pass after)
        Param::float("chroma_bw", "Chroma bandwidth", 0.3, 2.0, 1.3, "MHz").in_group("Luma / chroma"),
        // luma aperture corrector (delay-line peaking): a band boost of
        // 1 + peaking at the centre (1 = +6 dB), back to flat at twice the
        // centre; symmetric pre- / overshoot 1 / (2·centre) wide
        Param::float("peaking", "Sharpness (peaking)", 0.0, 2.0, 0.0, "").in_group("Luma / chroma"),
        Param::float("peak_freq", "Peaking centre", 1.0, 4.0, 2.5, "MHz").in_group("Luma / chroma"),
        // PAL only (composite / S-Video): the 1H (64 µs) delay line that
        // averages the chroma of two lines (phase errors become saturation
        // errors: no Hanover bars). Most PAL sets from ~1970 have it (PAL-D);
        // off = PAL-S (simple PAL). NTSC, SECAM, component and RGB: no effect.
        Param::toggle("chroma_avg", "Chroma line averaging (PAL-D delay line; PAL only)", true).in_group("Luma / chroma"),
        // Colour demodulator (NTSC / PAL QAM): which axes the two synchronous
        // detectors use, their bandwidths, and the matrix after them.
        // Ideal = U/V at "Chroma bandwidth"; I/Q = the 1954 NTSC receiver
        // (wide I, narrow Q); equiband = R-Y/B-Y both narrow (most consumer
        // sets); wide-angle = detectors skewed toward the flesh axis with
        // unequal gains and no correction (70s–80s US sets: warm, stable
        // flesh tones, greens turn bluish); custom = every knob below.
        Param::choice(
            "demod",
            "Colour demodulator",
            &["Ideal U/V", "I/Q (wide I, narrow Q)", "R-Y/B-Y equiband (narrow)", "Wide-angle (flesh-biased)", "Custom axes"],
            0,
        )
        .in_group("Colour demodulator"),
        Param::float("dm_i_bw", "I bandwidth", 0.3, 2.0, 1.3, "MHz").in_group("Colour demodulator"),
        Param::float("dm_q_bw", "Q bandwidth", 0.2, 1.5, 0.5, "MHz").in_group("Colour demodulator"),
        Param::float("dm_eq_bw", "Equiband / wide-angle bandwidth", 0.2, 1.5, 0.5, "MHz").in_group("Colour demodulator"),
        Param::float("dm_by_ang", "B-Y detector angle", -45.0, 45.0, -8.0, "°").in_group("Colour demodulator"),
        Param::float("dm_ry_ang", "R-Y detector angle", 45.0, 150.0, 108.0, "°").in_group("Colour demodulator"),
        Param::float("dm_by_gain", "B-Y detector gain", 0.3, 2.0, 0.85, "").in_group("Colour demodulator"),
        Param::float("dm_ry_gain", "R-Y detector gain", 0.3, 2.0, 1.0, "").in_group("Colour demodulator"),
        Param::float("dm_by_bw", "B-Y channel bandwidth (custom)", 0.2, 2.0, 0.5, "MHz").in_group("Colour demodulator"),
        Param::float("dm_ry_bw", "R-Y channel bandwidth (custom)", 0.2, 2.0, 0.5, "MHz").in_group("Colour demodulator"),
        Param::toggle("dm_matrix", "Matrix corrects the axes (custom)", false).in_group("Colour demodulator"),
        // Automatic flesh-tone correction after the demodulator: hues near
        // the flesh axis are pulled toward it (window, RCA-type restricted
        // range), or the colour across the flesh axis line is reduced over
        // the whole circle (auto tint, as the demodulator-spreading / Q-
        // reduction circuits: hues move toward the flesh axis and its
        // opposite: greens toward cyan / blue, purples and yellow-greens
        // lose saturation).
        Param::choice("ft_mode", "Flesh-tone correction", &["Off", "Flesh window (pull to axis)", "Whole circle (auto tint)"], 0)
            .in_group("Flesh tone / VIR"),
        // (whole circle: the across-axis colour × (1 − 0.7·strength))
        Param::float("ft_strength", "Flesh correction strength", 0.0, 1.0, 0.5, "").in_group("Flesh tone / VIR"),
        Param::float("ft_axis", "Flesh axis", 90.0, 160.0, 123.0, "°").in_group("Flesh tone / VIR"),
        Param::float("ft_range", "Flesh window (±)", 5.0, 90.0, 30.0, "°").in_group("Flesh tone / VIR"),
        Param::float("ft_sat", "Saturation of corrected colours", -60.0, 60.0, 0.0, "%").in_group("Flesh tone / VIR"),
        // VIR (vertical interval reference, NTSC line 19/282): the set
        // measures the reference chroma (burst phase and amplitude on a
        // 70 IRE pedestal) and steers its hue and colour so it decodes right
        // (GE "VIR Broadcast Controlled Color", 1977). No VIR in the signal:
        // manual controls.
        Param::toggle("vir", "VIR automatic hue / colour", false).in_group("Flesh tone / VIR"),
        Param::log("vir_tau", "VIR loop time constant", 0.05, 20.0, 0.5, "s").in_group("Flesh tone / VIR"),
        Param::toggle("vir_pref", "VIR keeps the user hue / colour (preference)", false).in_group("Flesh tone / VIR"),
        // the loop's correction range: hue ±45° (US4344083: "a phase
        // correction range of about ninety degrees"), colour gain ± this
        // (no patent gives it; a colour control's typical span). A VCR's
        // playback comb halves the line-19 reference (averaged with the
        // burst-only lines 18 / 20): −6 dB, so a VIR set over-saturates a
        // tape up to this limit (GE's own VCRs blanked line 19 for that)
        Param::float("vir_range", "VIR colour correction range (±)", 0.0, 12.0, 6.0, "dB").in_group("Flesh tone / VIR"),
        Param::float("vir_hue_range", "VIR hue correction range (±)", 0.0, 180.0, 45.0, "°").in_group("Flesh tone / VIR"),
        // Burst PLL (APC loop: crystal VCO, burst-gated phase detector, lag-
        // lead filter; runs on every line the burst gate is keyed, VBI too):
        // its speed ≈ the phase correction per line of a nominal burst (the
        // loop's poles at radius √(1 − speed) per line; 0.1: natural
        // frequency ≈ 180 Hz, catches ±800 Hz within a field; 0.5 was the
        // default before v0.8.92, a ~2-line loop), damping (of the poles,
        // below gain 1: at 1 the loop is dead-beat — both poles at 0, it
        // settles in a line and has no ringing for a damping to shape),
        // static gain (the steady phase error a frequency
        // offset leaves: TDA3565 ≤ 5° for ±400 Hz = 80 Hz/°; a static gain
        // too low for a fast loop makes it a plain lag filter, slower) and
        // the VCO's control (hold) range: a subcarrier further off is not
        // held (hue rotates, killer off). PAL: the loop filter averages the
        // ±45° swinging burst (the detector's output over line pairs:
        // the mean phase, whatever the V-switch flip-flop does); no fH/2
        // ripple (it made a fixed hue / saturation error the delay line
        // cannot cancel).
        Param::log("burst_lock", "Burst PLL gain (loop speed, per line)", 0.01, 1.0, 0.1, "").in_group("Colour"),
        Param::float("apc_damp", "Burst PLL damping (below gain 1)", 0.3, 2.0, 0.7, "").in_group("Colour"),
        Param::log("apc_dc", "Burst PLL static gain", 5.0, 1000.0, 80.0, "Hz/°").in_group("Colour"),
        Param::log("apc_hold", "Colour oscillator hold range (±)", 50.0, 5000.0, 800.0, "Hz").in_group("Colour"),
        Param::toggle("color_killer", "Colour killer", true).in_group("Colour"),
        // The burst gate (key) comes from the line oscillator (flyback):
        // without sync it slides over the line and the burst loop / killer
        // read whatever chroma passes under it (a flat colour field can
        // keep the colour on); or it is also gated by the sync coincidence
        // (the H loop's coincidence detector, TDA2579 / TDA2595): only lines
        // whose sync is where the oscillator expects it key the burst
        // detectors — no sync or a tearing picture: no burst, colour off.
        Param::choice("burst_key", "Burst gate", &["Line oscillator (flyback)", "Line oscillator, only with sync in coincidence"], 1)
            .in_group("Colour"),
        // Colour killer and ACC realism. The killer senses the burst
        // synchronously (NTSC: the burst in phase with the locked oscillator;
        // PAL: the ident, the burst's line-alternating component): noise
        // averages out, an unlocked oscillator reads no burst. Per field
        // (whole picture on / off) or fast (per line, colour comes and goes
        // in bands); threshold with hysteresis and a delay in fields
        // (flicker near the threshold). The default 10 % ≈ −20 dB (TDA3565:
        // 30 mV minimum burst; NTE1813: −22 dB; 30 % before v0.8.92). ACC:
        // which detector (synchronous on the burst axis, an average
        // (envelope) detector: noise reads as burst, or a peak detector:
        // noise spikes pull the colour down, then it recovers: pumping),
        // range (TDA3565 > 30 dB) and time constants.
        Param::choice("killer_mode", "Killer speed", &["Per field", "Fast (per line, colour bands)"], 0).in_group("Killer / ACC"),
        Param::float("killer_thr", "Killer threshold (of nominal burst)", 2.0, 90.0, 10.0, "%").in_group("Killer / ACC"),
        // (defaults: TDA3565 colour-off 3.2 V / colour-on 3.5 V on its ACC /
        // killer pin ≈ 3 dB; the RC killer of US4133002 (~500 ms) never
        // passes a single field: 2 fields)
        Param::float("killer_hyst", "Killer hysteresis", 0.0, 12.0, 3.0, "dB").in_group("Killer / ACC"),
        Param::int("killer_delay", "Killer delay (fields)", 0, 60, 2).in_group("Killer / ACC"),
        Param::log("killer_tau", "Killer time constant (fast)", 0.1, 200.0, 2.0, "ms").in_group("Killer / ACC"),
        // SECAM line identification: the Db / Dr flip-flop toggles every
        // line; the back-porch rest carrier (Db 4.25 / Dr 4.406 MHz) read by
        // the FM discriminator, synchronous with the flip-flop, charges the
        // ident capacitor (this time constant), which corrects the flip-flop
        // when it reads the wrong sign and is the SECAM killer's input
        // (noise is not synchronous with the flip-flop: it averages out)
        Param::log("secam_id_tau", "SECAM ident time constant", 0.1, 50.0, 2.0, "ms").in_group("Killer / ACC"),
        // PAL ident: the burst's V component synchronous with the flip-flop
        // charges this filter (US4133002: a sample-and-hold with "a relatively
        // long identification time constant"); a wrong-sign reading holds
        // the flip-flop while the ident charges back toward neutral (it
        // re-phases, retrying if it came out wrong), noise or a missing
        // burst only lets it decay. Long enough to average the beat of an
        // oscillator off its hold range (≥ ~100 Hz): unlocked → no ident,
        // colour off (was 0.5 ms: the flip-flop rectified the beat, colour
        // on with beat colours)
        Param::log("pal_id_tau", "PAL ident time constant", 0.1, 100.0, 10.0, "ms").in_group("Killer / ACC"),
        Param::choice("acc_det", "ACC detector", &["Synchronous (burst axis)", "Average detector", "Peak detector"], 0)
            .in_group("Killer / ACC"),
        Param::log("acc_range", "ACC range (max gain ×)", 1.0, 16.0, 4.0, "").in_group("Killer / ACC"),
        Param::log("acc_tau", "ACC time constant", 0.1, 2000.0, 60.0, "ms").in_group("Killer / ACC"),
        Param::log("acc_attack", "ACC peak attack", 0.01, 50.0, 0.2, "ms").in_group("Killer / ACC"),
        Param::float("acc_strength", "ACC regulation (0 none · 1 full)", 0.0, 1.0, 1.0, "").in_group("Killer / ACC"),
        Param::float("xtal_ppm", "Subcarrier crystal error", -100.0, 100.0, 0.0, "ppm").in_group("Colour"),
        // Hue drift of an ageing set: a slow thermal / ageing wander of the
        // decoder's reference phase (a random walk smoothed twice over its
        // time scale: minutes, no field-to-field jitter); the amount is its
        // limit (rms ≈ 0.4 of it). Before v0.8.98 a per-field random walk
        // of ~7 s: 0.4–1.5° between fields at 30°.
        Param::float("hue_drift", "Hue drift (aging set)", 0.0, 30.0, 0.0, "°").in_group("Colour"),
        Param::log("hue_drift_tau", "Hue drift time scale", 1.0, 1000.0, 60.0, "s").in_group("Colour"),
        Param::float("hue", "Hue / tint", -180.0, 180.0, 0.0, "°").in_group("Picture"),
        Param::float("saturation", "Saturation", 0.0, 3.0, 1.0, "").in_group("Picture"),
        // The colour control acts on the colour-difference signals ahead of
        // the RGB matrix (TDA3505: "linear saturation control acting on the
        // colour difference signals"; contrast and brightness "operating on
        // both the inserted and matrixed RGB signals"): an RGB input,
        // inserted after it, gets contrast and brightness only. "Yes": a
        // set that matrixes its RGB input to YUV ahead of the colour
        // control. (Before v0.8.98 always on: saturation 0 turned an RGB
        // picture grey.) Component (YPbPr) enters ahead of it: the knob acts.
        Param::choice("rgb_sat", "Saturation on the RGB input", &["No (RGB inserted after the colour control)", "Yes (RGB matrixed to YUV)"], 0)
            .in_group("Picture"),
        Param::float("contrast", "Contrast", 0.2, 2.5, 1.0, "").in_group("Picture"),
        Param::float("brightness", "Brightness", -0.5, 0.5, 0.0, "").in_group("Picture"),
        Param::choice("black_ref", "Expected setup", &["Standard", "0 IRE", "7.5 IRE"], 0).in_group("Picture"),
        // Most TV sets have no gain control on a baseband video input (the
        // AGC is in the RF tuner/IF): a low-level signal (e.g. a VCR copy of
        // a copy-protected tape, recorded through the VCR's fooled AGC)
        // shows dark and with weak sync. "Sync-referenced" scales the
        // picture by the measured sync amplitude (studio monitors / some sets).
        Param::choice("video_agc", "Video gain", &["Fixed (no AGC)", "Sync-referenced AGC"], 0).in_group("Picture"),
        // the AGC's detector: the sync amplitude (back porch − sync tip)
        // keyed on every H pulse into a filter of this time constant (an
        // RC: the gain moves smoothly through the field; copy-protection
        // pulses on a few lines move it a little, gradually)
        Param::log("agc_tau", "Video AGC time constant", 0.5, 1000.0, 10.0, "ms").in_group("Picture"),
        // Lines the beam has not redrawn for more than a frame (a field cut
        // short by an early V retrace, the other field of a broken
        // interlace) fade like phosphor instead of staying on the screen.
        // Default 1 ms: a colour tube's P22 phosphors decay within ~1 ms
        // (1/e: Y2O2S:Eu red ~0.2 ms, ZnS:Cu,Al green ~10 µs, ZnS:Ag blue
        // ~1 µs; US5760542) — nothing of a line is left a field later.
        // (Before v0.8.98 15 ms: a third of the light still there after a
        // field.) Longer values: long-persistence monochrome / radar tubes.
        Param::log("persist_ms", "Screen persistence (lines not redrawn)", 1.0, 5000.0, 1.0, "ms").in_group("Picture"),
        // The video output stage driving the tube's cathodes (after the RGB
        // processor: every input, RGB included): a 2nd-order low-pass of
        // this −3 dB point, Q 0.64 (2 % overshoot). TDA6107JF: 5.5 MHz small
        // signal (60 V p-p), 4.5 MHz large signal (100 V p-p, about full
        // drive), rise / fall 91 ns, overshoot 2 %; the flash-protection
        // resistor lowers it in circuit: 5 MHz. On the screen only — the
        // set's video outputs (TV Composite out, Decoder R, G, B) are taken
        // before it. 0 = an ideal stage. (Before v0.8.98 none: the screen's
        // luma was flat to 5 MHz.)
        Param::float("crt_bw", "Video output stage bandwidth (CRT driver; 0 = ideal)", 0.0, 6.5, 5.0, "MHz").in_group("Picture"),
        // Line-21 caption decoder erase rules (47 CFR 15.119(f): loss of
        // valid data, a channel / input change erase both memories). Times
        // of the Zilog Z86229: the waveform lost for 1.5 s; no caption data
        // for the channel for 16 s (CEA-608 C.9: never under 16 s).
        Param::float("cc_loss", "Captions: erase after waveform loss", 0.1, 10.0, 1.5, "s").in_group("Closed captions"),
        Param::float("cc_erase", "Captions: erase after no data (0 off)", 0.0, 60.0, 16.0, "s").in_group("Closed captions"),
    ])
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Kind {
    Eq,
    H,
    Broad,
}

#[derive(Clone, Copy, Debug)]
struct SyncPulse {
    t: f64,
    kind: Kind,
    /// Width at the slicing level (samples): the charge it gives the φ1
    /// detector.
    w: f64,
}

#[derive(Clone, Copy, Debug)]
struct VEvent {
    /// Effective retrace time (aligned to the first broad pulse edge).
    t: f64,
    locked: bool,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct DecoderStatus {
    pub v_locked: bool,
    /// With `v_locked`: signal fields per set field — 1 normally; 2 when the
    /// V oscillator (free-running near half the field rate: hold far off)
    /// is triggered by every second V sync only: a steady picture, but two
    /// fields per sweep, squeezed. 0: not locked. See `v_text`.
    pub v_div: u8,
    pub h_lock_ratio: f32,
    /// Burst amplitude (V, ≥ 0): the magnitude of the burst's vector
    /// average over the field's picture lines against the colour
    /// oscillator (synchronous: noise and the fast beat of an unheld
    /// oscillator average out; PAL: against the ±45° switched reference;
    /// SECAM: the rest carrier, signed by the ident). 0 with `no_burst`.
    pub burst_amp: f32,
    /// The burst's phase against the oscillator's reference (degrees; 0 =
    /// locked in phase; ±180: a slow beat caught in anti-phase, the killer
    /// sees a negative burst; SECAM 0 / 180: ident right / wrong).
    pub burst_phase: f32,
    /// Colour on (killer open on any picture line); component / RGB
    /// (`no_burst`): colour-difference signals present.
    pub color_on: bool,
    /// Share of the field's picture lines decoded in colour (per-field
    /// killer: 0 or 1; fast killer: colour in bands).
    pub color_share: f32,
    /// The input has no burst (component / RGB): `color_on` tells whether
    /// colour-difference signals are present, `burst_amp` is n/a.
    pub no_burst: bool,
    /// The chosen comb cannot work on this system (NTSC-4.43: the
    /// subcarrier does not invert from line to line; SECAM, `yc_secam`: FM
    /// chroma, no line-to-line cancellation): the notch is used.
    pub yc_fallback: bool,
    pub yc_secam: bool,
    pub fields: u64,
    pub last_field: u8,
    pub apl: f32,
    /// Selected input connector (the `input` choice: 0 composite,
    /// 1 S-Video, 2 component, 3 RGB).
    pub input: u8,
    /// Pins of the selected connector with no cable patched (they carry
    /// 0 V; e.g. after an RF link or VCR, which only carry composite): bit 0
    /// the sync-carrying pin (Video / Y / Y / G), bits 1, 2 the others (C;
    /// Pb, Pr; R, B). See `open_pins`.
    pub input_open: u8,
    /// VBI data reception (CC / teletext / VITC), see `vbi::VbiMonitor`.
    pub vbi: VbiStatus,
}

/// Receiver input connector.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Input {
    Composite,
    SVideo,
    Component,
    Rgb,
}

impl Input {
    /// (sync-carrying wire, auxiliary wires)
    fn wires(self) -> (&'static str, &'static [&'static str]) {
        match self {
            Input::Composite => (wire::VIDEO, &[]),
            Input::SVideo => (wire::Y, &[wire::C]),
            Input::Component => (wire::Y_COMP, &[wire::PB, wire::PR]),
            Input::Rgb => (wire::G, &[wire::R, wire::B]),
        }
    }
}

impl DecoderStatus {
    /// The vertical state as text: "locked", "locked to every 2nd field
    /// (half rate)" (`v_div`), "free-run".
    pub fn v_text(&self) -> String {
        match (self.v_locked, self.v_div) {
            (false, _) => "free-run".into(),
            (true, 0 | 1) => "locked".into(),
            (true, 2) => "locked to every 2nd field (half rate)".into(),
            (true, n) => format!("locked to every {n}th field"),
        }
    }

    /// The colour state as text: killer "on" / "killed"; component / RGB
    /// (no burst): colour-difference signals "present" / "none".
    pub fn colour_text(&self) -> String {
        match (self.no_burst, self.color_on) {
            (false, true) if self.color_share < 0.995 => format!("on ({:.0} % of lines)", self.color_share * 100.0),
            (false, true) => "on".into(),
            (false, false) => "killed".into(),
            (true, true) => "present".into(),
            (true, false) => "none".into(),
        }
    }

    /// The burst as text (mV, synchronous; its phase when off by more than
    /// 20°; "n/a" without burst).
    pub fn burst_text(&self) -> String {
        if self.no_burst {
            "n/a (component / RGB)".to_string()
        } else if self.burst_phase.abs() > 20.0 && self.burst_amp > 0.0 {
            format!("{:.0} mV at {:+.0}° (not in phase)", self.burst_amp * 1000.0, self.burst_phase)
        } else {
            format!("{:.0} mV", self.burst_amp * 1000.0)
        }
    }

    /// A note when the chosen Y/C separation cannot work on this system.
    pub fn yc_note(&self) -> Option<&'static str> {
        if self.yc_secam {
            return self.yc_fallback.then_some("Comb filter not possible in SECAM (FM chroma, Db / Dr on alternate lines: nothing cancels from line to line; SECAM sets had a trap): notch used");
        }
        self.yc_fallback.then_some("Comb filter not possible on NTSC-4.43 (the 4.43 MHz subcarrier does not invert from line to line on 525 lines; such sets had a notch): notch used")
    }

    /// The selected connector's unpatched pins as text, e.g.
    /// "S-Video: C not connected"; None when every pin has a cable.
    pub fn open_pins(&self) -> Option<String> {
        let (conn, pins): (&str, [&str; 3]) = match self.input {
            1 => ("S-Video", ["Y", "C", ""]),
            2 => ("Component", ["Y", "Pb", "Pr"]),
            3 => ("RGB", ["G (sync)", "R", "B"]),
            _ => ("Composite", ["Video", "", ""]),
        };
        let open: Vec<&str> = (0..3).filter(|&i| self.input_open & (1 << i) != 0 && !pins[i].is_empty()).map(|i| pins[i]).collect();
        (!open.is_empty()).then(|| format!("{conn}: {} not connected", open.join(", ")))
    }
}

/// Cached, derived receiver configuration.
#[derive(Clone, Copy)]
struct Cfg {
    analog: bool,
    h_lock: f64,
    /// Free-running line period (samples), the hold-in range (fraction of
    /// it) and the φ1 static gain (Hz of line frequency per s of phase error).
    h_free: f64,
    h_range: f64,
    afc_sens: f64,
    /// φ1 static gain with the slow and the fast time constant (Hz/s).
    afc_sens_slow: f64,
    afc_sens_fast: f64,
    /// Fast φ1 during the vertical blanking (normal time constant).
    afc_vbl: bool,
    /// V oscillator: free-running frequency (fraction of the field rate)
    /// and the sync's pull-in range (fraction of the field rate).
    v_free: f64,
    v_range: f64,
    clamp: usize,
    /// Clamp memory: time constant (lines), the slowest one in noise
    /// (adaptive: `clamp_nf`), input coupling time constant (s; None).
    clamp_tau: f64,
    clamp_nf: bool,
    clamp_tau_max: f64,
    ac_tau: f64,
    /// Y/C mode as the `yc` choice (0 notch, 1 comb 2-line, 2 no trap,
    /// 3 ceramic trap, 4 comb 3-line, 5 adaptive comb); combs fall back to
    /// the notch where the standard has no comb (`comb_lines` 0), and
    /// `yc_fallback` says so (status).
    yc: usize,
    yc_fallback: bool,
    /// Comb delay line (samples, fractional): the whole number of half
    /// subcarrier cycles over `comb_lines` lines at the nominal subcarrier
    /// (NTSC 227.5 cycles = 910 samples; PAL 567.5 cycles), plus its error.
    comb_d: f64,
    /// Ceramic trap: luma = composite − `trap_k` · trap band-pass.
    trap_k: f32,
    /// Luma delay error (samples, + = luma late).
    y_delay: f64,
    /// Colour demodulator choice (0 = ideal: the original path).
    demod: usize,
    /// Detector angles (rad) and gains of the two detectors, and the
    /// matrix from their outputs to (U, V) (non-ideal demodulators).
    dm_ang: [f64; 2],
    dm_gain: [f64; 2],
    dm_mat: [[f32; 2]; 2],
    /// Flesh-tone correction: mode, strength, axis (rad), window (rad),
    /// saturation change of corrected colours (fraction).
    ft_mode: usize,
    ft_k: f32,
    ft_axis: f32,
    ft_range: f32,
    ft_sat: f32,
    vir: bool,
    vir_tau: f64,
    vir_pref: bool,
    /// Burst gate also needs the line's sync in coincidence (`burst_key` 1).
    burst_coin: bool,
    /// Colour killer: fast (per line) mode, threshold (fraction of the
    /// nominal burst), hysteresis factor (on = thr·h, off = thr/h), delay
    /// (fields), fast time constant (s).
    killer_fast: bool,
    killer_thr: f64,
    killer_h: f64,
    killer_delay: u32,
    killer_tau: f64,
    /// SECAM ident detector's time constant (s).
    secam_id_tau: f64,
    /// ACC: detector (0 = burst PLL magnitude), max gain, time constant,
    /// peak attack (s), regulation exponent.
    acc_det: usize,
    acc_max: f64,
    acc_tau: f64,
    acc_attack: f64,
    acc_strength: f64,
    /// H AFC (φ1) gain factor from the speed switch, and the switch
    /// (0 normal, 1 slow, 2 fast); the fast factor and whether the
    /// coincidence detector selects it while out of lock (normal mode).
    afc_x: f64,
    afc_mode: usize,
    afc_fast: f64,
    afc_auto: bool,
    /// φ2 residual (1 − correction) × shift at full white (samples), and
    /// the beam-current time constant (s).
    afc2_dx: f64,
    afc2_tau: f64,
    /// Interlace: pairing offset, noise and hum amplitudes (samples), hum
    /// frequency (Hz).
    il_pair: f64,
    il_noise: f64,
    il_hum: f64,
    il_hum_hz: f64,
    /// Mains frequency wander (rms Hz of the OU walk, the grid's slow deviation).
    il_mains_dev: f64,
    /// Lines placed between rows (gradual pairing), analog V.
    sub_line: bool,
    /// Partial DC restore: lost share (1 − ratio), time constant (s),
    /// reference APL.
    dc_loss: f64,
    dc_tau: f64,
    dc_ref: f64,
    abl: bool,
    abl_thr: f64,
    abl_k: f64,
    abl_attack: f64,
    abl_release: f64,
    abl_bright: f64,
    peaking: f32,
    chroma_avg: bool,
    /// Burst PLL per line (a passive lag-lead fed by a gated voltage-output
    /// detector): proportional gain (the R2 drop, on the detector output
    /// less the capacitor's voltage), integral gain and the capacitor's
    /// leak toward the detector's output (the finite DC gain: static gain
    /// `apc_g` = ki / eps, rad per line per rad), the VCO hold range and its
    /// free-running offset (crystal error) (rad per sample).
    apc_kp: f64,
    apc_ki: f64,
    apc_eps: f64,
    apc_g: f64,
    /// PAL ident filter's time constant (s).
    pal_id_tau: f64,
    /// VIR correction range: colour gain (±, factor) and hue (± rad).
    vir_gmax: f64,
    vir_pmax: f64,
    apc_hold: f64,
    xtal_w: f64,
    killer: bool,
    hue_drift: f64,
    hue_drift_tau: f64,
    hue: f64,
    sat: f32,
    /// The colour control acts on the RGB input too (`rgb_sat`).
    rgb_sat: bool,
    contrast: f32,
    bright: f32,
    v_black: f32,
    sync_agc: bool,
    /// Video AGC detector's time constant (s).
    agc_tau: f64,
    /// Sync separator quality 0..1 (0.5 = the reference behaviour).
    sync_q: f64,
    /// Adaptive slicer noise filter, and its longest (s).
    sync_nf_auto: bool,
    sync_nf_max: f64,
    /// Noise (rms, of the sync amplitude) above which it widens.
    sync_nf_thr: f32,
    /// the separator's least hysteresis (V): 0.45 × the weakest sync it
    /// slices (`sync_min`), so a sync below ~that is not separated
    sync_hyst_min: f32,
    /// Separator level memory: the time constant (lines) of its keyed
    /// black level and of the sync-tip clamp's rise (`sync_tau`).
    sync_tau: f64,
    /// Pulse-width gate before the V integrator (samples; studio
    /// separators: a noise spike does not charge it) and the noise
    /// inverter's depth below the sync tip (of the sync amplitude; None:
    /// none), both from the quality.
    vint_gate: f64,
    inv_depth: Option<f32>,
}

impl Cfg {
    fn from(p: &ParamSet, s: &Standard) -> Cfg {
        let fs = s.fs;
        let rad = |k: &str| (p.get(k) as f64).to_radians();
        let yc_sel = p.idx("yc").min(5);
        // combs need a standard whose subcarrier inverts over comb_lines
        let yc_fallback = matches!(yc_sel, 1 | 4 | 5) && s.comb_lines == 0;
        let yc = if yc_fallback { 0 } else { yc_sel };
        // comb delay: a fixed delay line (glass, or a CCD clocked at 4 fsc)
        // of a whole number of half cycles, not the measured line period
        // (a VCR's line period wanders; its chroma stays subcarrier-locked)
        let comb_cyc = (2.0 * s.fsc / s.fh * s.comb_lines as f64).round() * 0.5;
        let comb_d = comb_cyc * fs / s.fsc + p.get("comb_err") as f64 * 1e-9 * fs;
        // Burst PLL, discrete per line (the burst samples the loop once a
        // line), a passive lag-lead: during the burst gate the detector's
        // output pd charges the capacitor W (W' = (1 − eps)·W + ki·pd: it
        // charges toward G·pd, G = ki/eps the static gain) and the current's
        // drop across R2 steps the phase by kp·(pd − W/G); between bursts
        // the VCO runs at W. Locked to a frequency offset the capacitor
        // holds it, no current flows: a static phase error Δω·T/G and no hue
        // ramp along the line (the old form stepped kp·pd every line and
        // ran the VCO off frequency by that much: a ramp). Characteristic
        // z² − (2 − eps − kp − ki)·z + (1 − eps − kp): the poles are placed
        // where a continuous 2nd-order loop of damping ζ maps (z = e^{sT}),
        // radius √(1 − burst_lock): stable over every setting (before, ki =
        // (kp/2ζ)² went unstable above ki = 4 − 2kp, e.g. gain 1, ζ 0.3).
        let line_t = s.spl as f64 / fs;
        let kp = (p.get("burst_lock") as f64).clamp(0.001, 1.0);
        let zeta = (p.get("apc_damp") as f64).max(0.05);
        let kdc = 2.0 * PI * line_t * p.get("apc_dc").max(0.1) as f64 * (180.0 / PI);
        let (apc_kp, apc_ki, apc_eps) = apc_coeffs(kp, zeta, kdc);
        let demod = p.idx("demod").min(4);
        let (dm_ang, dm_gain) = match demod {
            // I at 123°, Q at 33° (U/V plane)
            1 => ([123f64.to_radians(), 33f64.to_radians()], [1.0, 1.0]),
            2 => ([0.0, PI / 2.0], [1.0, 1.0]),
            _ => ([rad("dm_by_ang"), rad("dm_ry_ang")], [p.get("dm_by_gain") as f64, p.get("dm_ry_gain") as f64]),
        };
        // detector k gives g_k (U cos a_k + V sin a_k); the matrix maps the
        // two outputs back to (U, V): the exact inverse where the set
        // corrects its axes (I/Q, equiband, custom with "matrix"), the
        // identity where it uses them as B-Y and R-Y (wide-angle)
        let inv = || {
            let m = [
                [dm_gain[0] * dm_ang[0].cos(), dm_gain[0] * dm_ang[0].sin()],
                [dm_gain[1] * dm_ang[1].cos(), dm_gain[1] * dm_ang[1].sin()],
            ];
            let det = m[0][0] * m[1][1] - m[0][1] * m[1][0];
            if det.abs() < 1e-6 {
                return [[1.0, 0.0], [0.0, 1.0]];
            }
            // (U, V) = M⁻¹ (d1, d2)
            [[(m[1][1] / det) as f32, (-m[0][1] / det) as f32], [(-m[1][0] / det) as f32, (m[0][0] / det) as f32]]
        };
        let dm_mat = match demod {
            1 | 2 => inv(),
            4 if p.on("dm_matrix") => inv(),
            _ => [[1.0, 0.0], [0.0, 1.0]],
        };
        let half_line = s.spl as f64 * 0.5;
        let v_range = (p.get("v_range") as f64 / 100.0).clamp(0.01, 0.6);
        Cfg {
            analog: p.idx("sync_mode") == 1,
            h_lock: p.get("h_lock") as f64,
            // (+ = longer period, lower frequency; as before v0.8.92)
            h_free: s.spl as f64 * (1.0 + p.get("h_hold") as f64 / 100.0),
            h_range: (p.get("h_range") as f64 / 100.0).clamp(0.001, 0.2),
            afc_sens: p.get("afc_sens").max(0.01) as f64 * 1e9,
            afc_sens_slow: p.get("afc_sens_slow").max(0.01) as f64 * 1e9,
            afc_sens_fast: p.get("afc_sens_fast").max(0.01) as f64 * 1e9,
            afc_vbl: p.on("afc_vbl"),
            // the free-running frequency at knob 0 (a little below the field
            // rate), moved by the knob (+ = lower frequency, as H hold)
            v_free: (p.get("v_free") as f64 / 100.0 - p.get("v_hold") as f64 / 100.0).max(0.3),
            v_range,
            clamp: p.idx("clamp"),
            clamp_tau: p.get("clamp_tau").max(0.01) as f64,
            clamp_nf: p.idx("clamp_nf") == 1,
            clamp_tau_max: (p.get("clamp_tau_max") as f64).max(p.get("clamp_tau").max(0.01) as f64),
            ac_tau: p.get("ac_tau").max(0.1) as f64 * 1e-3,
            yc,
            yc_fallback,
            comb_d,
            trap_k: 1.0 - 10f32.powf(-p.get("trap_depth") / 20.0),
            y_delay: p.get("y_delay") as f64 * 1e-9 * fs,
            demod,
            dm_ang,
            dm_gain,
            dm_mat,
            ft_mode: p.idx("ft_mode").min(2),
            ft_k: p.get("ft_strength").clamp(0.0, 1.0),
            ft_axis: p.get("ft_axis").to_radians(),
            ft_range: p.get("ft_range").to_radians().max(1e-3),
            ft_sat: p.get("ft_sat") / 100.0,
            vir: p.on("vir"),
            vir_tau: p.get("vir_tau").max(0.01) as f64,
            vir_pref: p.on("vir_pref"),
            burst_coin: p.idx("burst_key") == 1,
            killer_fast: p.idx("killer_mode") == 1,
            killer_thr: p.get("killer_thr") as f64 / 100.0,
            killer_h: if p.get("killer_hyst") > 0.0 { 10f64.powf(p.get("killer_hyst") as f64 / 40.0) } else { 1.0 },
            killer_delay: p.get("killer_delay").max(0.0) as u32,
            killer_tau: p.get("killer_tau").max(0.01) as f64 * 1e-3,
            secam_id_tau: p.get("secam_id_tau").max(0.01) as f64 * 1e-3,
            acc_det: p.idx("acc_det").min(2),
            acc_max: p.get("acc_range").max(1.0) as f64,
            acc_tau: p.get("acc_tau").max(0.01) as f64 * 1e-3,
            acc_attack: p.get("acc_attack").max(0.001) as f64 * 1e-3,
            acc_strength: p.get("acc_strength").clamp(0.0, 1.0) as f64,
            afc_mode: p.idx("afc_speed").min(2),
            afc_x: match p.idx("afc_speed") {
                1 => p.get("afc_slow_x") as f64,
                2 => p.get("afc_fast_x") as f64,
                _ => 1.0,
            },
            afc_fast: p.get("afc_fast_x") as f64,
            afc_auto: p.on("afc_auto"),
            afc2_dx: (1.0 - p.get("afc2") as f64 / 100.0).clamp(0.0, 1.0) * p.get("afc2_shift") as f64 * 1e-6 * fs,
            afc2_tau: p.get("afc2_tau").max(1.0) as f64 * 1e-6,
            il_pair: p.get("il_pair") as f64 / 100.0 * half_line,
            il_noise: p.get("il_noise") as f64 / 100.0 * half_line,
            il_hum: p.get("il_hum") as f64 / 100.0 * half_line,
            il_hum_hz: match p.idx("il_mains") {
                0 => if s.scan == Scan::L525 { 60.0 } else { 50.0 },
                _ => p.get("il_hum_hz") as f64,
            },
            il_mains_dev: p.get("il_mains_dev").max(0.0) as f64,
            sub_line: p.on("sub_line"),
            dc_loss: (1.0 - p.get("dc_ratio") as f64 / 100.0).clamp(0.0, 1.0),
            dc_tau: p.get("dc_tau").max(0.1) as f64 * 1e-3,
            dc_ref: p.get("dc_ref") as f64 / 100.0,
            abl: p.on("abl"),
            abl_thr: p.get("abl_thr") as f64 / 100.0,
            abl_k: p.get("abl_strength") as f64,
            abl_attack: p.get("abl_attack").max(0.01) as f64 * 1e-3,
            abl_release: p.get("abl_release").max(1.0) as f64 * 1e-3,
            abl_bright: p.get("abl_bright").clamp(0.0, 1.0) as f64,
            peaking: p.get("peaking"),
            chroma_avg: p.on("chroma_avg"),
            apc_kp,
            apc_ki,
            apc_eps,
            apc_g: kdc,
            pal_id_tau: p.get("pal_id_tau").max(0.01) as f64 * 1e-3,
            vir_gmax: 10f64.powf(p.get("vir_range").clamp(0.0, 20.0) as f64 / 20.0),
            vir_pmax: p.get("vir_hue_range").clamp(0.0, 180.0).to_radians() as f64,
            apc_hold: 2.0 * PI * p.get("apc_hold").max(1.0) as f64 / fs,
            xtal_w: 2.0 * PI * p.get("xtal_ppm") as f64 * 1e-6 * s.fsc / fs,
            killer: p.on("color_killer"),
            hue_drift: p.get("hue_drift") as f64,
            hue_drift_tau: (p.get("hue_drift_tau") as f64).max(0.1),
            hue: (p.get("hue") as f64).to_radians(),
            sat: p.get("saturation"),
            rgb_sat: p.idx("rgb_sat") == 1,
            contrast: p.get("contrast"),
            bright: p.get("brightness") + BRIGHT_ZERO,
            v_black: match p.idx("black_ref") {
                1 => 0.0,
                2 => 0.075 * s.v_white,
                _ => s.v_black,
            },
            sync_agc: p.idx("video_agc") == 1,
            agc_tau: p.get("agc_tau").max(0.01) as f64 * 1e-3,
            sync_q: p.get("sync_q").clamp(0.0, 1.0) as f64,
            sync_nf_auto: p.idx("sync_nf") == 0,
            sync_nf_max: p.get("sync_nf_max") as f64 * 1e-6,
            sync_nf_thr: p.get("sync_nf_thr") / 100.0,
            sync_hyst_min: 0.45e-3 * p.get("sync_min").max(0.0),
            sync_tau: {
                let q = p.get("sync_q").clamp(0.0, 1.0) as f64;
                let t = p.get("sync_tau") as f64;
                if t > 0.0 {
                    t.max(0.5)
                } else if q < 0.5 {
                    // cheap (self-biasing transistor: its coupling capacitor
                    // and bias resistor) 10 lines … typical (keyed) 3
                    10.0 - 14.0 * q
                } else {
                    3.0 - 2.0 * (q - 0.5)
                }
            },
            // studio half (q > 0.5): a pulse-width gate before the V
            // integrator, up to the 1 µs of a noise-immune separator, and a
            // noise inverter that turns impulses far below the sync tip
            // (3 sync amplitudes at 0.5 … 1 at 1) into blanking
            // (TDA2579 pin 5 noise inverter; studio sync separators)
            vint_gate: {
                let q = p.get("sync_q").clamp(0.0, 1.0) as f64;
                if q > 0.5 { 2.0 * (q - 0.5) * 1.0e-6 * fs } else { 0.0 }
            },
            inv_depth: {
                let q = p.get("sync_q").clamp(0.0, 1.0);
                (q > 0.5).then(|| 3.0 - 4.0 * (q - 0.5))
            },
        }
    }

    /// Does the beam pass (partial DC restore, ABL, φ2 shift) change anything?
    fn beam_on(&self) -> bool {
        self.dc_loss > 0.0 || self.abl || self.afc2_dx != 0.0
    }
}

/// One screen picture: (RGBA, row parity of its newest field's lines
/// (0 = even rows, 1 = odd rows), APL, row ages). Row ages: per picture
/// row, how long before the picture's instant it last changed — the newest
/// line that lit it was drawn (its 0H), or (by time) a line left the
/// picture's window — in field periods, 0..2 (2: nothing lit it in the
/// window); empty: not known (frame pairs, the capture card's
/// pictures, black). A beam-scan display puts each row in at its own time
/// (`present::Presenter`, v0.8.97).
pub type ScreenPic = (Vec<u8>, u8, f32, Vec<f32>);

/// CRTX (v0.8.104, DECISIONS 295): one set field's drive for a simulated
/// tube (`crt_core::Crt`), everything a receiver chassis sends its
/// deflection output stages and cathodes. Times are stream samples of this
/// decoder (`fs`; sub-sample), in time order. Made with `want_drive`.
#[derive(Clone, Debug, Default)]
pub struct DriveField {
    /// H drive: every line's 0H as the H oscillator (AFC) puts it, the
    /// vertical interval's too, less the φ2 flyback-delay residual (the
    /// beam-current picture shift reaches the tube as drive timing).
    pub hdrive: Vec<f64>,
    /// V drive: the V oscillator's retrace trigger of this field.
    pub vdrive: f64,
    /// The picture lines' cathode drive (rows 0..height: the receiver's
    /// vertical blanking decides which lines carry picture).
    pub lines: Vec<DriveLine>,
    /// The next field's retrace: the drive is complete up to here (later H
    /// drives come with the next field).
    pub end: f64,
}

/// One picture line's cathode drive: `rgb[k]` at stream time
/// `t0 + k·pitch`, gamma-encoded R'G'B' after contrast, brightness, the
/// beam limiter and (with `crt_bw`) the video output stage's low-pass;
/// 0 = black level, 1 = peak white, not clipped to 0…1 (below black the gun
/// cuts off, the tube follows overdrive to 1.5): kept within −1…1.5, the
/// drive amplifier's swing.
#[derive(Clone, Debug, Default)]
pub struct DriveLine {
    pub t0: f64,
    pub pitch: f64,
    pub rgb: Vec<[f32; 3]>,
}

/// One field's light on the screen: its lines as RGBA (`w` pixels
/// each, in `valid` order) and what they lit: (row, line, weight).
#[derive(Default)]
struct FieldLight {
    w: usize,
    px: Vec<u8>,
    c: Vec<(u32, u32, f32)>,
    /// Per line slot: its 0H (stream sample), in time order.
    lt: Vec<f64>,
    /// Per picture row: the slot of the line that stays on it (the woven
    /// frame's: last line of the row, or a gap row's nearest), u32::MAX: none.
    own: Vec<u32>,
    /// Per picture row: the 0H of the last line that lit it (weight ≥ 0.04;
    /// −∞: none) — a row's light fades from then — and the light it got in
    /// this field (sum of weights, ≤ 1: lines between rows light it less).
    lit_t: Vec<f64>,
    lit_w: Vec<f32>,
    /// Set-field number (consecutive), its retrace and its end (stream
    /// samples), the row parity of its lines and its APL.
    n: u64,
    t0: f64,
    t1: f64,
    parity: u8,
    apl: f32,
}

struct LineOut {
    /// (Y, U, V) per pixel; for SECAM (Y, D, 0) with `secam_db` telling which.
    yuv: Vec<[f32; 3]>,
    secam_db: Option<bool>,
}

/// Per-line parameters from the sequential burst/clamp pass.
#[derive(Clone, Copy)]
struct LineParams {
    t: f64,
    row: i64,
    /// Hue rotation after the demodulator (hue, drift, VIR; rad).
    rot: f64,
    /// Colour oscillator: its phase against the nominal subcarrier at the
    /// line's 0H (`t`) and its frequency offset (rad per sample): the
    /// demodulator's reference is nominal + ph + dw·(n − t).
    ph: f64,
    dw: f64,
    vsw: f32,
    acc: f32,
    clamp: f32,
    /// Video AGC gain at this line (`agc_at`; 1 without AGC).
    agc: f32,
    secam_db: Option<bool>,
    /// Picture shift to the right (samples): φ2 residual of the flyback
    /// delay (beam current).
    dx: f64,
    /// Per-line picture adjustments (beam pass): luma offset before the
    /// contrast (partial DC restore), contrast / colour factor and
    /// brightness offset (ABL). Identity: 0, 1, 0.
    yo: f32,
    yg: f32,
    yb: f32,
}

impl LineParams {
    fn new(t: f64, row: i64, rot: f64, vsw: f32, acc: f32, clamp: f32, secam_db: Option<bool>) -> Self {
        LineParams { t, row, rot, ph: 0.0, dw: 0.0, vsw, acc, clamp, agc: 1.0, secam_db, dx: 0.0, yo: 0.0, yg: 1.0, yb: 0.0 }
    }
}

/// Receiver state that follows the picture over time: partial DC restore,
/// ABL, φ2 beam current, colour killer, ACC detector, VIR loop.
#[derive(Clone, Copy, Default)]
struct Track {
    /// Time of the last line through the beam pass (samples).
    beam_t: Option<f64>,
    /// AC-coupled average picture level (None: the coupling not charged
    /// yet — the first field charges it to its own APL).
    dc_apl: Option<f64>,
    /// ABL: filtered beam current and the resulting contrast factor.
    abl_s: f64,
    abl_g: f64,
    /// Beam current low-passed for the flyback delay (φ2).
    fb: f64,
    /// Killer: state, fields wanting the other state, fast filter.
    killer_on: bool,
    killer_cnt: u32,
    killer_f: Option<f64>,
    /// Fast killer: the same filter run on the standard's burst / SECAM
    /// rest-carrier pattern (its alignment).
    killer_r: Option<f64>,
    /// ACC detector output (fraction of the nominal burst), the same filter
    /// run on the standard's burst pattern on the keyed lines, and its
    /// mean over the last field's picture lines (the alignment).
    acc_d: Option<f64>,
    acc_r: Option<f64>,
    acc_cal: Option<f64>,
    /// VIR loop: hue correction (rad), colour gain, fields since a VIR
    /// line was seen (None: never).
    vir_rot: f64,
    vir_g: f64,
    vir_miss: Option<u32>,
    /// VIR seen (level checks passed) in the last 5 fields (bit 0: this one).
    vir_seen: u8,
}

/// Input DC restore (`clamp_pass`): the keyed clamp's stored levels and
/// porch noise, or the AC coupling's charge.
#[derive(Clone, Copy, Default)]
struct ClampState {
    /// Clamp level per wire (V; main, aux 0, aux 1): None before the first line.
    lvl: Option<[f64; 3]>,
    /// Porch noise power (V², smoothed over lines: the adaptive clamp),
    /// the transient detector's hold (lines) and its last 16 lines (bit
    /// set: the noise detector's input was held).
    nse: f64,
    hold: u8,
    duty: u16,
    /// AC coupling: the wires' average level (V) and the last line's 0H.
    ac: Option<[f64; 3]>,
    ac_t: f64,
}

pub struct Decoder {
    pub std: Standard,
    params: ParamSet,
    cfg: Cfg,
    buf: Vec<f32>,
    buf_start: u64,
    scan: u64,
    below: bool,
    fall_t: f64,
    /// the studio noise gate's last impulse sample (None: none yet)
    imp_last: Option<u64>,
    /// keying inhibited until (stream sample): the vertical sync (from the
    /// V integrator's trigger or a broad pulse, 6 lines on)
    key_off: f64,
    pulses: VecDeque<SyncPulse>,
    tip: f32,
    blank: f32,
    /// The slicing level (V): follows the middle of `tip` and `blank`.
    slice: f32,
    nbox: usize,
    /// The slicer filter's own length (samples) and the noise widening of
    /// it (`set_boost`), and the porch noise measured on H pulses.
    nbox_base: f64,
    /// Edge-timing filter (samples): the edge is timed on a lightly
    /// filtered signal, the noise filter (`nbox`) only decides whether a
    /// pulse is there.
    ntime: usize,
    nboost: f32,
    porch_sd: f32,
    /// Noise measured on the raw signal (V rms, when sync was scarce).
    noise_est: f32,
    /// Blocks in a row with scarce sync in noise.
    noisy_run: u32,
    /// Level re-seeds left before the candidate search runs again (it
    /// found nothing last time: no sync in the signal; saves its cost).
    seed_skip: u32,
    /// Separator input clamp: the previous line-long stretch's minimum
    /// (the sync tip it holds), and the slicing level per such stretch
    /// (end sample, V) for the luma clamp's V-interval gate.
    prev_lmin: Option<f32>,
    lmin_hist: [f32; 8],
    h_last_chunk: u32,
    slice_log: VecDeque<(f64, f32)>,
    /// Video AGC (`video_agc`, `agc_tau`): the detector's stored sync
    /// amplitude (V; 0 before the first H pulse) and the gain after each
    /// H pulse (time, gain): every line is decoded with the gain of its
    /// own time, not the block end's.
    agc_span: f32,
    agc_log: VecDeque<(f64, f32)>,
    /// Separated V sync starts (samples) for the φ1 vertical-blanking
    /// switch (`afc_vbl`), kept until their blanking has passed.
    vbl_trig: VecDeque<f64>,
    /// Mains for the V integrator's hum: phase (rad), time (samples) and
    /// the frequency wander's state (units of `il_mains_dev`); own noise.
    mains: Option<[f64; 3]>,
    mrng: Rng,
    vint: f32,
    vint_a: f32,
    vint_armed: bool,
    vtrig: VecDeque<f64>,
    vevents: VecDeque<VEvent>,
    v_cur: Option<VEvent>,
    last_broad: bool,
    h_t: f64,
    h_period: f64,
    h_started: bool,
    h_miss: u32,
    /// Analog φ1 loop: the filter's integrating part (period offset from
    /// the free-running period, samples), the coincidence detector's
    /// output (0..1, low-passed per line) and its time-constant switch
    /// (fast while out of lock).
    h_int: f64,
    /// The loop's proportional gain and static gain on the last line.
    h_kp: Option<(f64, f64)>,
    h_coin: f64,
    h_fast: bool,
    /// Consecutive blocks with bad sync (slicer re-acquisition delay).
    bad_blocks: u32,
    lines: VecDeque<(f64, bool)>,
    /// Burst PLL (colour oscillator): phase against the nominal subcarrier
    /// (rad) at absolute sample `pll_n` (the last burst), and the integral
    /// path's frequency correction (rad per sample, within ± hold range).
    pll_ph: f64,
    pll_n: f64,
    pll_w: f64,
    /// PAL: the V-switch flip-flop (±1, toggled every line) and the ident
    /// detector (the burst's line-alternating component, synchronous with
    /// the flip-flop; low-passed; < 0: the flip-flop is in the wrong phase).
    pal_sw: f32,
    pal_id: f64,
    /// PAL: the last keyed line's APC detector output against its own
    /// oscillator (stream sample of its burst, in-phase −U part, quadrature,
    /// burst magnitude): the line-pair average that takes the swing out.
    pal_apc: Option<(f64, f64, f64, f64)>,
    /// PAL: the burst's own swing against the flip-flop (line-pair cross
    /// product, ~3 lines): the APC reference's swing follows it when it
    /// reads the wrong sign.
    pal_ff: f64,
    /// Oscillator per line of the last pass (0H time, phase at it, rad per
    /// sample): the VIR measurement uses its own line's reference.
    osc_log: Vec<(f64, f64, f64)>,
    /// ACC gain (chroma amplifier).
    acc: f64,
    /// Share of the lines that carry a burst (the standard's line table):
    /// the averaging ACC detectors' first alignment (`Track::acc_cal`), and
    /// per line number (1-based; PAL's Bruch blanking averaged over the
    /// frame parities) whether a standard signal has a burst there.
    burst_share: f64,
    burst_nom: Vec<f32>,
    /// Hue drift: the smoothed walk (−1…1 of `hue_drift`) and its first stage.
    drift: f64,
    drift1: f64,
    rng: Rng,
    base_s: Vec<f32>,
    base_c: Vec<f32>,
    /// Chroma band-pass before the demodulator (composite chroma, S-Video
    /// C, comb output): follows the chroma bandwidth settings (`chroma_
    /// filters`); the ideal demodulator's low-pass; what they were designed
    /// for. SECAM keeps its own low-pass (`secam_lpf`, chroma_bw, 41 taps).
    bpf: Vec<f32>,
    lpf: Vec<f32>,
    flt_key: [f32; 7],
    secam_lpf: Vec<f32>,
    lpf_bw: f32,
    /// Luma notch (Y/C "Notch"): 4th-order band-stop at the subcarrier as
    /// its impulse response (causal FIR, reversed for `fir`, cut where it has
    /// rung down: the same filter, run vectorised), and its half-width.
    notch: Vec<f32>,
    notch_key: f32,
    peak_d: Vec<f32>,
    peak_f: f32,
    /// Non-ideal demodulator: the two detector channels' low-passes (same
    /// length; `chroma_filters`).
    dm_lp: [Vec<f32>; 2],
    /// Ceramic trap: a resonator (2nd-order band-pass, subtracted from the
    /// luma; its own phase response rings like the real part) and its
    /// design (centre offset, width).
    trap_bq: Biquad,
    /// Luma roll-off of the no-trap / ceramic-trap sets (None: off).
    y_roll: Option<Biquad>,
    /// The CRT driver's low-pass at the pixel rate (`crt_bw`; None: ideal)
    /// and its impulse response (the FIR `row_px` runs on the screen's lines; empty: ideal).
    crt_lp: Option<Biquad>,
    crt_h: Vec<f32>,
    /// The luma's resampler to the pixel grid, with its anti-alias cut at
    /// the pixels' Nyquist (`dsp::sinc_cut`: 6.75 MHz; a set's video
    /// amplifier and spot attenuate what lies above, they do not fold it).
    sinc_y: ntsc_base::dsp::Sinc,
    trap_key: (f32, f32),
    /// The composite luma path's own delay (samples, its low-frequency
    /// group delay: the causal notch, ceramic trap, roll-off), which the
    /// receiver's luma delay line takes out (`luma_comp`).
    y_comp: f64,
    y_comp_key: [f32; 5],
    trk: Track,
    /// Input clamp / coupling state and this field's levels per line of
    /// the timebase: (0H, [main wire, aux 0, aux 1]), in time order.
    clamp_st: ClampState,
    clamps: Vec<(f64, [f32; 3])>,
    /// Noise for the V integrator jitter (own generator: the other noise
    /// sequences stay the same).
    vrng: Rng,
    hilb: Vec<f32>,
    pub frame: Vec<u8>,
    /// The screen's woven frame: `frame`'s rows through the CRT driver
    /// (`crt_bw`; empty: no screen or an ideal stage — the screen uses
    /// `frame`).
    scr_frame: Vec<u8>,
    /// The field's lines before the CRT driver (with one: the woven frame's
    /// source; kept for its capacity).
    raw_px: Vec<u8>,
    pub status: DecoderStatus,
    cc: CcDecoder,
    vbi_mon: VbiMonitor,
    /// One entry per screen picture: (screen snapshot, row parity of its
    /// newest field's lines (0 = even rows, 1 = odd rows), APL). One per
    /// decoded field, or with `screen` and `by_time` one per nominal field
    /// period (see `by_time`). Drained by the caller.
    pub fields_out: Vec<ScreenPic>,
    /// With `want_times`: per entry in `fields_out`, the stream sample (from
    /// the first sample fed) where the field's vertical retrace began (by
    /// time: the picture's instant).
    pub fields_t: Vec<f64>,
    pub want_times: bool,
    /// (v0.8.157) Make the screen pictures (`fields_out`, `fields_t`; default on). Off for a
    /// caller that drops them (a Decoder module, a TV not shown): the picture of every field
    /// was made and thrown away. Nothing else depends on them (the woven frame, the light
    /// and the pictures' timing go on as before).
    pub want_pictures: bool,
    /// A screen (the TV): rows not redrawn for more than a frame fade in
    /// the output snapshots (`persist_ms`). Off for converters / decoders.
    pub screen: bool,
    /// Per picture row: fields since it was last drawn.
    row_age: Vec<u32>,
    /// Screen pictures by time (with `screen`; default on): one picture per
    /// nominal field period of the signal (2 per frame, the display's
    /// rate), each the light of the lines drawn in the two field periods
    /// before its instant — as a camera at the display rate sees a CRT,
    /// whatever the set's V does (off-rate: the roll moves on every
    /// picture). Off: one picture per field of the set (its V retraces;
    /// slow motion, which draws each set field as the beam does).
    pub by_time: bool,
    /// The light of the last fields, oldest first (2 per set field without
    /// `by_time`; with it, those the next pictures can still reach), and
    /// spare buffers for the next fields.
    light: VecDeque<FieldLight>,
    light_spare: Vec<FieldLight>,
    light_n: u64,
    /// The screen's rows from the fields that left `light`: the last line
    /// drawn on each row (RGBA), the 0H of the last line that lit it
    /// (stream sample) and the light it got then (`FieldLight::lit_w`).
    scr_base: Vec<u8>,
    scr_base_t: Vec<f64>,
    scr_base_w: Vec<f32>,
    /// `by_time`: instant of the next picture (stream sample; None: from
    /// the next field) and the length of the last set field (samples).
    scr_next: Option<f64>,
    scr_len: f64,
    /// `by_time`: the set's fields were in step with the signal's at the
    /// last picture (hysteresis), and that picture's instant
    scr_step: bool,
    scr_last: Option<f64>,
    /// With `want_raw`: per field in `fields_out` (by time: per set field),
    /// its composite samples (one field period from the field's start), for
    /// the slow-motion scope.
    pub fields_raw: Vec<Vec<f32>>,
    pub want_raw: bool,
    /// With `want_vbi`: the received vertical-interval lines as a set's
    /// CVBS out carries them (see `store_vbi`), per frame line number
    /// (1-based; index 0 unused): (field count when received, samples of
    /// one line with 0H at `std.lead`, blanking = 0 V, the receiver's
    /// video AGC applied). Empty: not received.
    pub vbi_pass: Vec<(u64, Vec<f32>)>,
    pub want_vbi: bool,
    /// Frame store (TV Composite out, Decoder module): with `want_pair`,
    /// `pair_frame` / `pair_vbi` are `frame` / `vbi_pass` as they were when
    /// the last frame's second field was complete (`last_field` 1), so the
    /// re-encoded picture carries both fields of one frame in their order,
    /// one frame late, its VBI with it (before v0.8.98 the woven frame was
    /// taken at the block end: field 1 of frame n with field 2 of n − 1).
    pub want_pair: bool,
    /// CRTX (v0.8.104): with `want_drive` every closed field's tube drive
    /// goes to `drive_out` (drained by the caller), the fields without
    /// enough lines to decode too (their H / V drive, no picture).
    pub want_drive: bool,
    pub drive_out: Vec<DriveField>,
    /// The 2D screen picture (default on): the RGBA rows, the woven frame,
    /// the screen's light and pictures. Off while a simulated tube is the
    /// display and nothing records it (`want_drive`): the work stops at the
    /// drive (`frame`, `fields_out` stay as they were).
    pub picture: bool,
    pub pair_frame: Vec<u8>,
    pub pair_vbi: Vec<(u64, Vec<f32>)>,
    pair_last: Option<u8>,
    /// Active input connector (resolved, after fallback).
    input: Input,
    /// Auxiliary wires (S-Video C, component Pb/Pr, RGB R/B), sample-aligned
    /// with `buf` (same `buf_start`).
    aux: Vec<(&'static str, Vec<f32>)>,
}

/// Integrator time constant of the analog vertical sync separator.
const VINT_TAU: f64 = 12e-6;
/// Delay from broad-pulse start to the integrator's 60 % crossing, taken
/// off the trigger time: from rest 1 − e^(−t/τ) = 0.6 at t = τ·ln 2.5 =
/// 0.916 τ (the equalising pulses before leave < 2 % charge). The analog
/// retrace then lines up with the first broad pulse's edge, as the
/// digital detector's (0.81 τ before v0.8.92: 1.2 µs late).
const VINT_DELAY: f64 = 0.916_290_731_874_155 * VINT_TAU;
/// φ1 phase comparator (analog): linear over ±`PD_LIN` around the
/// oscillator's sync position (the steep part of a flyback-derived
/// sawtooth, ~12 µs), then back to 0 at ±half a line: a pulse half a line
/// away (equalising pulses) gives ~no error, as on a real sawtooth AFC.
const PD_LIN: f64 = 6e-6;
/// φ1 keying window of the gated (Slow / TV) detector (TDA2595: 7.5 µs).
const PD_GATE: f64 = 7.5e-6;
/// Coincidence detector: per-line smoothing (1/64: ~a quarter field) and
/// the hysteresis of the time-constant switch it drives.
const COIN_A: f64 = 1.0 / 64.0;
const COIN_LOST: f64 = 0.5;
const COIN_LOCK: f64 = 0.8;
/// Burst phase detector saturation (multiples of a nominal, regulated burst).
const PD_MAX: f64 = 1.5;
/// Burst phase detector DC offset (of a nominal output; ≈ 0.1° static error).
const PD_OFFSET: f64 = 2e-3;
/// PAL ident detector: the wrong-polarity level (of a nominal ident after
/// the ACC amplifier) below which it holds the V-switch flip-flop (the
/// ident then charges toward neutral and releases it: re-phased; its time
/// constant is `pal_id_tau`). Noise on burst-less lines (the filter only
/// decays there) does not reach it.
const PAL_ID_FLIP: f64 = 0.05;
/// PAL APC: the burst swing detector's level (of a nominal burst after the ACC) below
/// which the switched reference takes the other swing (a break in the line
/// sequence; noise on burst-less lines rarely reaches it, and there the
/// reference's sign does not matter).
const PAL_FF_WRONG: f64 = 0.7;
/// SECAM: the receiver's bell (cloche) filter, centre and Q (TDA9141:
/// 4.29 MHz, 268 kHz at −3 dB); the rest carrier after it (of black to
/// white; the encoder's 0.115); the ident level (of a nominal ident) at
/// which a wrong-sign ident corrects the Db / Dr flip-flop.
const SECAM_BELL_F: f64 = 4.286e6;
const SECAM_BELL_Q: f64 = 16.0;
const SECAM_REST: f64 = 0.115;
const SECAM_ID_FLIP: f64 = 0.02;

impl Decoder {
    pub fn new(std: Standard) -> Self {
        let (base_s, base_c) = carrier_tables(std.sc_num, std.sc_den, std.spl * 2);
        let bpf = bandpass(std.fsc, 1.0e6, std.fs, 41);
        let params = decoder_params();
        let mut d = Decoder {
            buf: Vec::with_capacity(std.samples_per_frame() * 2),
            buf_start: 0,
            scan: 1,
            below: false,
            fall_t: 0.0,
            imp_last: None,
            key_off: f64::NEG_INFINITY,
            pulses: VecDeque::new(),
            tip: std.v_sync,
            blank: 0.0,
            slice: 0.5 * std.v_sync,
            nbox: ((0.5e-6 * std.fs).round() as usize) | 1,
            nbox_base: 0.5e-6 * std.fs,
            ntime: 1,
            nboost: 1.0,
            porch_sd: 0.0,
            noise_est: 0.0,
            noisy_run: 0,
            seed_skip: 0,
            prev_lmin: None,
            lmin_hist: [f32::MAX; 8],
            h_last_chunk: 0,
            slice_log: VecDeque::new(),
            agc_span: 0.0,
            agc_log: VecDeque::new(),
            vbl_trig: VecDeque::new(),
            mains: None,
            mrng: Rng(0x3A1E_5F00_0050_0060),
            vint: 0.0,
            vint_a: (1.0 - (-1.0 / (VINT_TAU * std.fs)).exp()) as f32,
            vint_armed: true,
            vtrig: VecDeque::new(),
            vevents: VecDeque::new(),
            v_cur: None,
            last_broad: false,
            h_t: 0.0,
            h_period: std.spl as f64,
            h_started: false,
            h_miss: 0,
            h_int: 0.0,
            h_kp: None,
            h_coin: 0.0,
            h_fast: true,
            bad_blocks: 0,
            lines: VecDeque::new(),
            pll_ph: 0.0,
            pll_n: 0.0,
            pll_w: 0.0,
            pal_sw: 1.0,
            pal_id: 0.0,
            pal_apc: None,
            pal_ff: 0.0,
            osc_log: Vec::new(),
            acc: 1.0,
            burst_share: {
                let t = [std.line_table(0), std.line_table(1)];
                let n = t.iter().map(|x| x.len()).sum::<usize>().max(1);
                (t.iter().flatten().filter(|l| l.burst).count() as f64 / n as f64).max(0.5)
            },
            burst_nom: {
                let t = [std.line_table(0), std.line_table(1)];
                std::iter::once(1.0).chain((0..std.lines).map(|i| 0.5 * (t[0][i].burst as u8 + t[1][i].burst as u8) as f32)).collect()
            },
            drift: 0.0,
            drift1: 0.0,
            rng: Rng(0x1234_5678_9ABC_DEF1),
            base_s,
            base_c,
            bpf,
            lpf: Vec::new(),
            flt_key: [-1.0; 7],
            secam_lpf: Vec::new(),
            lpf_bw: -1.0,
            notch: Vec::new(),
            notch_key: -1.0,
            peak_d: Vec::new(),
            peak_f: -1.0,
            dm_lp: [Vec::new(), Vec::new()],
            trap_bq: Biquad::default(),
            y_roll: None,
            crt_lp: None,
            crt_h: Vec::new(),
            sinc_y: ntsc_base::dsp::sinc_cut(std.pix_rate / std.fs),
            trap_key: (f32::NAN, f32::NAN),
            y_comp: 0.0,
            y_comp_key: [f32::NAN; 5],
            trk: Track { abl_g: 1.0, vir_g: 1.0, ..Default::default() },
            clamp_st: ClampState::default(),
            clamps: Vec::new(),
            vrng: Rng(0x5EED_1A7E_C0DE_0001),
            // `fir` is a correlation, so the antisymmetric Hilbert kernel is negated
            hilb: hilbert(31).iter().map(|v| -v).collect(),
            frame: vec![0u8; std.width * std.height * 4],
            scr_frame: Vec::new(),
            raw_px: Vec::new(),
            status: DecoderStatus::default(),
            cc: CcDecoder::new(),
            vbi_mon: VbiMonitor::new(),
            fields_out: Vec::new(),
            fields_t: Vec::new(),
            want_times: false,
            want_pictures: true,
            screen: false,
            row_age: Vec::new(),
            by_time: true,
            light: VecDeque::new(),
            light_spare: Vec::new(),
            light_n: 0,
            scr_base: Vec::new(),
            scr_base_t: Vec::new(),
            scr_base_w: Vec::new(),
            scr_next: None,
            scr_len: 0.0,
            scr_step: false,
            scr_last: None,
            fields_raw: Vec::new(),
            want_raw: false,
            vbi_pass: Vec::new(),
            want_vbi: false,
            want_pair: false,
            want_drive: false,
            drive_out: Vec::new(),
            picture: true,
            pair_frame: Vec::new(),
            pair_vbi: Vec::new(),
            pair_last: None,
            input: Input::Composite,
            aux: Vec::new(),
            cfg: Cfg::from(&params, &std),
            params: params.clone(),
            std,
        };
        d.set_params(&params);
        d
    }

    pub fn cc_text(&self) -> &str {
        self.cc.text()
    }

    pub fn set_params(&mut self, p: &ParamSet) {
        let s = &self.std;
        self.params.copy_values(p);
        let p = &self.params;
        self.cfg = Cfg::from(p, s);
        self.cc.loss_s = p.get("cc_loss") as f64;
        self.cc.erase_s = p.get("cc_erase") as f64;
        let c = &self.cfg;
        let key = [
            c.demod as f32,
            p.get("chroma_bw"),
            p.get("dm_i_bw"),
            p.get("dm_q_bw"),
            p.get("dm_eq_bw"),
            p.get("dm_by_bw"),
            p.get("dm_ry_bw"),
        ];
        if key != self.flt_key {
            let (bpf, lpf, dm) = Self::chroma_filters(s, c.demod, p);
            (self.bpf, self.lpf) = (bpf, lpf);
            if let Some(dm) = dm {
                self.dm_lp = dm;
            }
            self.flt_key = key;
        }
        let nb = p.get(if s.color == ColorSystem::Secam { "secam_trap_bw" } else { "notch_bw" });
        if nb != self.notch_key {
            let f0 = Self::trap_centre(s);
            let b = (nb as f64 * 1e6).clamp(0.05e6, 0.45 * f0);
            let [mut n1, mut n2] = Biquad::bandstop4(f0 - b, f0 + b, s.fs);
            // impulse response until it stays below 1e-3 for a subcarrier
            // cycle (≈ 35–43 taps at ±0.6 MHz, fewer at the default ±1 MHz; a narrow notch rings longer)
            let mut h: Vec<f32> = Vec::new();
            let mut quiet = 0usize;
            let cyc = (s.fs / f0).ceil() as usize;
            for k in 0..256 {
                let v = n2.tick(n1.tick(if k == 0 { 1.0 } else { 0.0 }));
                h.push(v);
                quiet = if v.abs() < 1e-3 { quiet + 1 } else { 0 };
                if quiet > cyc && k > 8 {
                    break;
                }
            }
            h.truncate(h.len() - quiet);
            h.reverse();
            self.notch = h;
            self.notch_key = nb;
        }
        let yl = p.get("y_roll") as f64 * 1e6;
        // (Q 0.6: a gentle RC / LC roll-off, little overshoot; its −3 dB
        // point at the setting — before v0.8.98 f0 was the setting, where
        // a Q 0.6 section is −4.4 dB down)
        self.y_roll = (matches!(c.yc, 2 | 3) && yl > 0.0).then(|| Biquad::lowpass_3db(yl.min(0.4 * s.fs), 0.6, s.fs));
        let cb = p.get("crt_bw") as f64 * 1e6;
        self.crt_lp = (cb > 0.0).then(|| Biquad::lowpass_matched_3db(cb.min(0.48 * s.pix_rate), CRT_Q, s.pix_rate));
        // (its impulse response until the tail is below 1e-3 — the taps
        // left out sum to < 0.1 code at full swing: 4 taps at 5 MHz, ~20 at
        // 1 MHz; at most 96 — normalised to a DC gain of 1)
        self.crt_h.clear();
        if let Some(mut bq) = self.crt_lp {
            let mut quiet = 0;
            for i in 0..96 {
                let v = bq.tick(if i == 0 { 1.0 } else { 0.0 });
                self.crt_h.push(v);
                quiet = if v.abs() < 1e-3 { quiet + 1 } else { 0 };
                if quiet >= 3 {
                    break;
                }
            }
            self.crt_h.truncate(self.crt_h.len() - quiet);
            let sum: f32 = self.crt_h.iter().sum();
            self.crt_h.iter_mut().for_each(|v| *v /= sum);
        }
        if c.yc == 3 {
            let k = (p.get("trap_detune"), p.get("trap_bw"));
            if k != self.trap_key {
                // ±width at −3 dB: Q = f0 / (2·width)
                let f0 = Self::trap_centre(s) + k.0 as f64 * 1e3;
                self.trap_bq = Biquad::bandpass(f0, f0 / (2.0 * k.1.max(0.05) as f64 * 1e6), s.fs);
                self.trap_key = k;
            }
        }
        // slicer noise filter: none on a cheap set, 0.5 µs from a typical
        // one up (a longer box than the sync edge slows the edge more than
        // it averages white noise: the edge timing gets worse; before
        // v0.8.92 it grew to 1 µs at quality 1, which was then the worst)
        let q = self.cfg.sync_q;
        let scale = if q < 0.5 { 0.15 + 1.7 * q } else { 1.0 };
        self.nbox_base = (0.5e-6 * s.fs * scale).max(1.0);
        let b = if self.cfg.sync_nf_auto { self.nboost } else { 1.0 };
        self.nboost = b;
        self.nbox = ((self.nbox_base * b as f64).round() as usize).max(1) | 1;
        let bw = p.get("chroma_bw");
        if bw != self.lpf_bw {
            // SECAM's colour-difference low-pass after the discriminator:
            // −3 dB at `chroma_bw` like the NTSC / PAL channel (a windowed
            // sinc is −6 dB at its cut-off: SECAM was 0.5 at the setting)
            let b = bw.max(0.1) as f64 * 1e6;
            let (mut lo, mut hi) = (0.3 * b, b + 3e6);
            for _ in 0..40 {
                let mid = 0.5 * (lo + hi);
                if fir_mag(&lowpass(mid, s.fs, 41), b, s.fs) < std::f64::consts::FRAC_1_SQRT_2 {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            self.secam_lpf = lowpass(hi, s.fs, 41);
            self.lpf_bw = bw;
        }
        // (only when the luma path changed: it filters a test edge)
        let yk = [c.yc as f32, self.notch_key, self.trap_key.0, self.trap_key.1, if self.y_roll.is_some() { yl as f32 } else { 0.0 }];
        if yk != self.y_comp_key {
            self.y_comp = self.luma_comp();
            self.y_comp_key = yk;
        }
        let pf = p.get("peak_freq");
        if pf != self.peak_f {
            self.peak_d = peaking_detail(pf as f64 * 1e6, s.fs);
            self.peak_f = pf;
        }
        self.set_boost(self.nboost);
    }

    /// Chroma channel filters from the bandwidth settings: every bandwidth
    /// is the −3 dB point of the whole channel (band-pass × the detector's
    /// low-pass). Band-pass: symmetric around the subcarrier, −1 dB at the
    /// widest channel's bandwidth; for I/Q the 1954 receiver's asymmetric
    /// one (≈ 2–4.2 MHz): symmetric to the Q bandwidth, then the upper side
    /// falls to 0 by +0.2 MHz while the lower side rises to 2× (vestigial-
    /// sideband compensation: the wide I has only its lower sideband above
    /// ~0.6 MHz in a 4.2 MHz channel; the sum of the two sides stays 2, so a
    /// double- or single-sideband I decodes flat to the I bandwidth).
    fn chroma_filters(s: &Standard, demod: usize, p: &ParamSet) -> (Vec<f32>, Vec<f32>, Option<[Vec<f32>; 2]>) {
        let (fs, fsc) = (s.fs, s.fsc);
        let mhz = |k: &str| p.get(k).max(0.1) as f64 * 1e6;
        let bw = match demod {
            0 => [mhz("chroma_bw"); 2],
            1 => [mhz("dm_i_bw"), mhz("dm_q_bw")],
            2 | 3 => [mhz("dm_eq_bw"); 2],
            _ => [mhz("dm_by_bw"), mhz("dm_ry_bw")],
        };
        let bmax = bw[0].max(bw[1]);
        // the band-pass and its demodulated response at Δ from the carrier
        let (bpf, dsb): (Vec<f32>, Box<dyn Fn(&[f32], f64) -> f64>) = if demod == 1 {
            let (ib, sb) = (bw[0], bw[1].clamp(0.3e6, bw[0].max(0.3e6)));
            let rc = |x: f64| 0.5 + 0.5 * (PI * x.clamp(0.0, 1.0)).cos();
            let (v, t) = (0.2e6, 0.6e6);
            let h = move |f: f64| {
                let d = f.abs() - fsc;
                let g = if d < 0.0 { (2.0 - rc((-d - sb) / v)) * rc((-d - ib) / t) } else { rc((d - sb) / v) };
                (g, 0.0)
            };
            let bp = design_from_response(h, fs, 81).0;
            (bp, Box::new(move |h: &[f32], d: f64| 0.5 * (fir_mag(h, fsc - d, fs) + fir_mag(h, fsc + d, fs))))
        } else {
            let taps = if bmax >= 0.8e6 { 41 } else { 61 };
            // half-width giving −1 dB at the widest channel's bandwidth
            let at = |hb: f64| fir_mag(&bandpass(fsc, hb, fs, taps), fsc - bmax, fs);
            let (mut lo, mut hi) = (0.05e6, bmax + 3e6);
            for _ in 0..40 {
                let mid = 0.5 * (lo + hi);
                if at(mid) < 0.891 {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            (bandpass(fsc, hi, fs, taps), Box::new(move |h: &[f32], d: f64| fir_mag(h, fsc - d, fs)))
        };
        // a low-pass whose product with the band-pass is −3 dB at `b`
        let lp3 = |b: f64, taps: usize| {
            let g = dsb(&bpf, b).max(0.75);
            let (mut lo, mut hi) = (0.2 * b, b + 3e6);
            for _ in 0..40 {
                let mid = 0.5 * (lo + hi);
                if g * fir_mag(&lowpass(mid, fs, taps), b, fs) < std::f64::consts::FRAC_1_SQRT_2 {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            lowpass(hi, fs, taps)
        };
        let lpf = lp3(bw[0], 41);
        // non-ideal demodulator channel low-passes: long enough for the
        // narrowest band (a 41-tap filter cannot make 0.5 MHz at 4 fsc)
        let dm = (demod != 0).then(|| {
            let lo = bw[0].min(bw[1]);
            let taps = ((2.2 * fs / lo).round() as usize).clamp(41, 121) | 1;
            bw.map(|b| lp3(b, taps))
        });
        (bpf, lpf, dm)
    }

    // ------------------------------------------------------------------
    // sample access
    // ------------------------------------------------------------------

    #[inline]
    fn at(&self, abs: u64) -> f32 {
        if abs < self.buf_start {
            return 0.0;
        }
        *self.buf.get((abs - self.buf_start) as usize).unwrap_or(&0.0)
    }

    /// Copy absolute range [a, a+len) (zero-padded outside the buffer).
    /// Keep this field's vertical-interval lines for the TV's Composite
    /// out (`vbi_pass`): a set's CVBS / monitor output carries the received
    /// video, VBI data included (teletext, captions, test lines, WSS — a
    /// recorder fed from it records them), not data of its own. Each line
    /// as the receiver's timebase found it (its 0H moved onto the sample
    /// grid, band-limited interpolation), clamped to blanking and scaled by
    /// the receiver's video AGC (an IF demodulator delivers a standard
    /// level). `lines`: (0H, frame line number) of the lines above the
    /// picture and 625-line line 23 (WSS in its first half).
    fn store_vbi(&mut self, lines: &[(f64, usize)]) {
        let std = self.std.clone();
        let n = std.lines + 1;
        if self.vbi_pass.len() != n {
            self.vbi_pass = vec![(0, Vec::new()); n];
        }
        let fc = self.status.fields;
        let spl = std.spl;
        const M: usize = 8; // interpolation margin (samples)
        let mut s = vec![0.0f32; spl + 2 * M];
        let sinc = ntsc_base::dsp::sinc();
        for &(t, ln) in lines {
            if ln >= n {
                continue;
            }
            let a = t.floor() as i64 - std.lead as i64 - M as i64;
            self.range(a, &mut s);
            let (clamp, agc) = (self.clamp_level(t), self.agc_at(t));
            // s[j] is sample a + j; 0H (t) at j = lead + M + frac
            let fr = t - t.floor();
            let e = &mut self.vbi_pass[ln];
            e.0 = fc;
            e.1.resize(spl, 0.0);
            for (k, o) in e.1.iter_mut().enumerate() {
                *o = (sinc.at(&s, (k + M) as f64 + fr) - clamp) * agc;
            }
        }
    }

    fn range(&self, a: i64, out: &mut [f32]) {
        copy_padded(&self.buf, self.buf_start, a, out);
    }

    /// Like `range` but from auxiliary wire `i` (zero-padded).
    fn range_aux(&self, i: usize, a: i64, out: &mut [f32]) {
        let Some((_, buf)) = self.aux.get(i) else {
            out.fill(0.0);
            return;
        };
        copy_padded(buf, self.buf_start, a, out);
    }

    #[inline]
    fn at_aux(&self, i: usize, abs: u64) -> f32 {
        if abs < self.buf_start {
            return 0.0;
        }
        self.aux.get(i).and_then(|(_, b)| b.get((abs - self.buf_start) as usize)).copied().unwrap_or(0.0)
    }

    #[inline]
    fn filt(&self, k: u64) -> f32 {
        let nb = self.nbox as u64;
        // ((v0.8.157) inside the buffer — every call but at its very start — the samples
        // k, k − 1, … as a slice read backwards: the same sum in the same order)
        if let Some(w) = self.window((k + 1).wrapping_sub(nb), k + 1) {
            return w.iter().rev().copied().sum::<f32>() / nb as f32;
        }
        (0..nb).map(|i| self.at(k.saturating_sub(i))).sum::<f32>() / nb as f32
    }

    /// (v0.8.157) The buffer's samples [a, b) (absolute) when all of them are in it (a ≤ b).
    #[inline]
    fn window(&self, a: u64, b: u64) -> Option<&[f32]> {
        let bs = self.buf_start;
        (a >= bs && a <= b && b - bs <= self.buf.len() as u64).then(|| &self.buf[(a - bs) as usize..(b - bs) as usize])
    }

    /// Falling-edge time at `thr` on the edge-timing filter (`ntime`),
    /// near `tb` (the noise filter's estimate, delay removed): the crossing
    /// closest to it within a few samples; `tb` if none (or the same filter).
    fn edge_time(&self, tb: f64, thr: f32) -> f64 {
        let nt = self.ntime;
        if nt == self.nbox {
            return tb;
        }
        let d = (nt as f64 - 1.0) * 0.5;
        let f = |k: u64| (0..nt as u64).map(|i| self.at(k.saturating_sub(i))).sum::<f32>() / nt as f32;
        let c = (tb + d).round() as i64;
        let r = (self.nbox / 2 + 3) as i64;
        let mut best: Option<f64> = None;
        for k in (c - r).max((self.buf_start + nt as u64 + 1) as i64)..=(c + r) {
            let (a, b) = (f(k as u64 - 1), f(k as u64));
            if a >= thr && b < thr {
                let x = (k - 1) as f64 + ((a - thr) / (a - b)) as f64 - d;
                if best.is_none_or(|y| (x - tb).abs() < (y - tb).abs()) {
                    best = Some(x);
                }
            }
        }
        best.unwrap_or(tb)
    }

    fn crossing(&self, n: u64, thr: f32, falling: bool) -> f64 {
        let mut k = n;
        let lim = n.saturating_sub(8).max(self.buf_start + self.nbox as u64);
        while k > lim && ((self.filt(k - 1) < thr) == falling) {
            k -= 1;
        }
        let (a, b) = (self.filt(k - 1), self.filt(k));
        let f = if a != b { ((thr - a) / (b - a)) as f64 } else { 0.0 };
        (k - 1) as f64 + f.clamp(0.0, 1.0)
    }

    fn mean_abs(&self, a: f64, b: f64) -> f32 {
        let (a, b) = (a.max(0.0) as u64, b.max(0.0) as u64);
        if b <= a {
            return 0.0;
        }
        // ((v0.8.157) inside the buffer: its slice, the same sum in the same order)
        if let Some(w) = self.window(a, b) {
            return w.iter().copied().sum::<f32>() / (b - a) as f32;
        }
        (a..b).map(|k| self.at(k)).sum::<f32>() / (b - a) as f32
    }

    /// The separator's keyed black-level window (samples from the H pulse's
    /// leading edge): the back porch after the burst (`porch_window`);
    /// SECAM: the burst key's gate (`clamp_window`), whose mean the
    /// zero-mean porch carrier leaves at blanking, as the keyed AGC / black
    /// level reads it behind the luma trap. (Before v0.8.98 SECAM's
    /// breezeway, 5.0–5.5 µs: 0.3 µs after the sync's trailing edge — with a
    /// slow edge (1 µs) it read the edge, the sync AGC saw less sync and
    /// lifted the picture +13 codes.)
    fn level_window(&self) -> (f64, f64) {
        if self.std.color == ColorSystem::Secam {
            self.clamp_window()
        } else {
            self.porch_window()
        }
    }

    /// Back-porch window (blanking only, no burst), in samples relative to 0H.
    /// (SECAM: the breezeway before the porch carrier, the porch noise only;
    /// its black level: `level_window`.)
    fn porch_window(&self) -> (f64, f64) {
        let s = &self.std;
        let burst_end = s.burst_start + s.burst_cycles / s.fsc;
        let (a, b) = if s.color == ColorSystem::Secam {
            (s.hsync_w + 0.3e-6, s.burst_start - 0.1e-6)
        } else {
            (burst_end + 0.5e-6, s.active_start - 0.3e-6)
        };
        (a * s.fs, b * s.fs)
    }

    /// Is the H pulse starting at `t0` no sync this separator can see:
    /// less deep below what follows it (its "porch") than 0.9 × `sync_min`
    /// (less 3σ of the readings' noise) — a sync weaker than the chip's
    /// minimum (TDA2579C 50 mV)? Then it is not passed on. (Before v0.8.98
    /// a 14 mV sync locked on a picture with setup: the whole blanking
    /// interval below the black, ~11 µs, was sliced as the pulse — its
    /// depth below the black before it is the sync plus the setup, under
    /// twice the minimum.) A pulse deep below what precedes it is kept: a
    /// sync whose porch window a filter's undershoot or tilt pulls down (a
    /// strong EQ).
    fn too_weak(&self, t0: f64) -> bool {
        let fs = self.std.fs;
        let tip = self.mean_abs(t0 + 1.0e-6 * fs, t0 + 3.5e-6 * fs);
        let (a, b) = self.level_window();
        let blank = self.mean_abs(t0 + a, t0 + b);
        let front = self.mean_abs(t0 - 1.2e-6 * fs, t0 - 0.3e-6 * fs);
        // (the readings' noise: a real sync is never refused, even in
        // very heavy noise)
        let sm = self.porch_sd / ((b - a).max(1.0) as f32).sqrt();
        let weak = 2.0 * self.cfg.sync_hyst_min - 3.0 * sm;
        blank - tip < weak && front - tip < 2.0 * weak
    }

    /// Keyed levels of the H pulse starting at `t0`.
    fn measure_levels(&mut self, t0: f64) {
        let fs = self.std.fs;
        let tip = self.mean_abs(t0 + 1.0e-6 * fs, t0 + 3.5e-6 * fs);
        let (a, b) = self.level_window();
        let blank = self.mean_abs(t0 + a, t0 + b);
        // keyed black level (stored per line: TDA2579 pin 7) within the
        // separator's time constant, so hum and slow DC wander are followed
        // line by line; the sync amplitude, whose middle is the slicing
        // level (pin 6), averaged over ~10 pulses (before v0.8.93 both at
        // 0.1 per pulse, and the slicing level held for a whole block)
        let ka = self.slice_k();
        let span = self.blank - self.tip;
        let span = span + 0.1 * ((blank - tip) - span);
        // (the storage capacitor's charging current is limited: at most 15 %
        // of the sync amplitude per line — 60 Hz hum of 300 mV moves ~7 mV
        // per line — so an impulse on the porch does not throw the level)
        let lim = 0.15 * span.abs().max(0.02);
        let d = (ka * (blank - self.blank)).clamp(-lim, lim);
        self.blank += d;
        self.tip = self.blank - span;
        // (a level shift moves the whole coupled signal, the slicing level
        // with it: one time constant. Before v0.8.98 the slicing level
        // followed only its own RC behind the black level's — twice the
        // lag: hum rising ~17 mV per line, 200 mV with harmonics, left it
        // within the hysteresis of the sync tip and the pulses were lost)
        self.slice += d;
        // the video AGC's detector (`agc_tau`): this pulse's sync amplitude
        // (porch − tip) into an RC over many lines; a reading counts at
        // most ½…2× the stored one (the detector's limited charging
        // current: an impulse on one porch does not throw the gain). The
        // first pulse charges it (a set that has been on this signal).
        let raw = blank - tip;
        if raw.is_finite() {
            if self.agc_span <= 0.0 {
                self.agc_span = raw.max(0.02);
            } else {
                let ka = (1.0 - (-(self.std.spl as f64 / fs) / self.cfg.agc_tau).exp()) as f32;
                self.agc_span += ka * (raw.clamp(0.5 * self.agc_span, 2.0 * self.agc_span) - self.agc_span);
            }
            let g = self.agc_gain(self.agc_span);
            self.agc_log.push_back((t0, g));
        }
        // the porch's noise (rms around its mean): the slicer filter's
        // widening and the input clamp's noise allowance (SECAM: the
        // breezeway before the porch carrier, its own mean)
        let (a, b) = self.porch_window();
        let (pa, pb) = ((t0 + a).max(0.0) as u64, (t0 + b).max(0.0) as u64);
        if pb > pa {
            let pm = if self.std.color == ColorSystem::Secam { self.mean_abs(t0 + a, t0 + b) } else { blank };
            // ((v0.8.157) inside the buffer: its slice, the same sum in the same order)
            let ss: f32 = match self.window(pa, pb) {
                Some(w) => w.iter().map(|&v| (v - pm).powi(2)).sum(),
                None => (pa..pb).map(|k| (self.at(k) - pm).powi(2)).sum(),
            };
            let sd = (ss / (pb - pa) as f32).sqrt();
            if sd.is_finite() {
                self.porch_sd += 0.1 * (sd - self.porch_sd);
            }
        }
    }

    /// Separator input clamp, once per line-long stretch of the filtered
    /// signal with its minimum `m` (every such stretch holds a sync tip):
    /// a sync-tip clamp. A level drop (two stretches in a row well below
    /// the stored tip: an impulse is not followed) recharges the coupling
    /// capacitor at once — the whole signal moves; a sync tip that no
    /// longer reaches the stored tip (DC rise, weaker sync) is followed by
    /// the tip reference within the separator's time constant, so the
    /// slicing level stays between tip and black (before v0.8.93 a sync
    /// weaker than ~65 % of nominal was not sliced until the slow level
    /// re-seed). The keyed levels (`measure_levels`) refine both; while
    /// they work (`keyed`: an H pulse was measured over these two
    /// stretches) the clamp leaves them alone — in noise a line's minimum
    /// is a noise peak, not the tip.
    fn sep_clamp(&mut self, m: f32, keyed: bool, nf: usize) {
        // (minima over two stretches: one always holds a sync tip, even
        // when the lines are longer than nominal or one sync is missing)
        let Some(m1) = self.prev_lmin.replace(m) else { return };
        let m = m.min(m1);
        let mins = &mut self.lmin_hist;
        mins.rotate_right(1);
        mins[0] = m;
        let p = mins[1];
        if keyed || p == f32::MAX {
            return;
        }
        // a sync tip holds a steady level from line to line, or moves
        // smoothly (hum, a DC ramp: the minima step evenly); minima that
        // scatter are noise peaks (no clamp action: the block's level
        // re-seed handles a noisy start). (Before v0.8.98 the minima's
        // own range was tested: 200 mV of hum with harmonics, ~18 mV per
        // line, froze the clamp through the vertical interval — no H
        // pulses keyed there — and the V sync was lost.)
        let span = (self.blank - self.tip).abs().max(0.02);
        if mins.contains(&f32::MAX) {
            return;
        }
        let (a, b) = mins.windows(2).fold((f32::MAX, f32::MIN), |(a, b), w| (a.min(w[0] - w[1]), b.max(w[0] - w[1])));
        let spread = b - a;
        if !(spread < (0.1 * span).min(0.02)) {
            return;
        }
        // the expected minimum of a noisy line: ~3σ of the filtered noise
        // (from the porch, or from the minima's own scatter: the range of
        // 8 line minima ≈ 1.1σ, of their 7 steps ≈ 1.6σ)
        let sf = (self.porch_sd / (nf as f32).sqrt()).max(spread / 1.6);
        let exp_min = self.tip - 3.0 * sf;
        let (lo, hi) = (p.max(m), p.min(m));
        if lo < exp_min - 0.3 * span - 2.0 * sf {
            let d = 0.7 * (lo - exp_min);
            self.tip += d;
            self.blank += d;
            self.slice += d;
        } else if hi > exp_min + 0.15 * span + 2.0 * sf && hi < self.blank - 0.05 {
            let ka = (1.0 - (-1.0 / self.cfg.sync_tau).exp()) as f32;
            // (no sync weaker than the noise or than 50 mV is believed:
            // TDA2579 sync input 50 mV … 1 V; the burst's residue after the
            // clamp's filter, ~20 mV, is not taken for a sync tip; nor a
            // minimum above the stored black level: lines without sync)
            let top = self.blank - (6.0 * sf).max(0.05);
            let t0 = self.tip;
            self.tip = (self.tip + ka * (hi - exp_min)).min(top).max(self.tip);
            // minima still rising line after line (hum, a DC ramp — not the
            // one step of a weaker sync): the whole signal is moving. A
            // keyed separator (typical and better: TDA2579, its black level
            // keyed by the line oscillator, which runs on through the
            // vertical interval) follows it there: black and slicing level
            // move with the tip (a weaker sync moves the tip reference
            // alone). Before v0.8.98 the tip alone rose: through the
            // vertical interval (no H pulses) rising hum left the slicing
            // level below the returning syncs and V was lost. The cheap
            // self-biasing separator has no keying (entry 25: strong hum
            // still tears it).
            if self.cfg.sync_q >= 0.5 && (self.lmin_hist[0] - self.lmin_hist[7]) > 7.0 * (0.002f32).max(0.5 * sf) {
                self.blank += self.tip - t0;
                self.slice += self.tip - t0;
            }
        }
    }

    /// The keyed levels' rate per line (`sync_tau`; in noise — porch noise
    /// from 5 % to 15 % of the sync amplitude — no faster than 0.1, the
    /// pre-v0.8.93 rate: single porch readings are noisy).
    fn slice_k(&self) -> f32 {
        let ka = (1.0 - (-1.0 / self.cfg.sync_tau).exp()) as f32;
        let nz = ((self.porch_sd / (self.blank - self.tip).abs().max(0.02) - 0.05) / 0.1).clamp(0.0, 1.0);
        ka + (ka.min(0.1) - ka) * nz
    }

    /// Slicer noise filter widened by `b` (1 = the set's own, `nbox_base`).
    fn set_boost(&mut self, b: f32) {
        self.nboost = b.max(1.0);
        self.nbox = ((self.nbox_base * self.nboost as f64).round() as usize).max(1) | 1;
        // edge timing: ~0.15 µs (the TDA2579's 1 kΩ / 150 pF input filter;
        // about the sync edge's own rise time), widened with the noise
        // filter, never longer than it. (A filter longer than the edge
        // slows the edge more than it averages white noise: timing on the
        // 0.5 µs noise filter, as before v0.8.92, jittered more, and the
        // filterless cheap set timed best.)
        let nt = (0.15e-6 * self.std.fs * self.nboost as f64).round() as usize;
        self.ntime = nt.clamp(1, self.nbox);
    }

    /// The nominal subcarrier's phase (cycles) at absolute sample n: the
    /// demodulator's grid. The colour oscillator's own phase against it
    /// (crystal error, burst PLL) is `LineParams::ph` / `dw`.
    #[inline]
    fn lo_phase(&self, n: i64) -> f64 {
        self.std.sc_phase(n.max(0) as u64)
    }

    // ------------------------------------------------------------------
    // streaming front end
    // ------------------------------------------------------------------

    /// Feed one block of the signal chain output. The input connector
    /// (receiver param "input") selects which wires are used, always: like a
    /// real set's input selector there is no falling back to another jack.
    /// A pin with no cable carries nothing (0 V): S-Video Y alone is a
    /// monochrome picture, C alone has no sync (no lock), RGB G alone a
    /// locked green picture, R / B without G no sync. The unpatched pins are
    /// reported in `status.input_open` (the status panel names them).
    pub fn feed_block(&mut self, b: &Block) -> bool {
        self.feed_wires(b.video.len(), b.video_open, |name| b.wire(name))
    }

    /// (v0.8.157) `feed_block` with the block's wires looked up by name (`wire`, as
    /// `Block::wire`: the composite wire always, of `n` samples — the block's length —, the
    /// others when patched): a caller holding the wires as slices feeds them without copying
    /// them into a Block first.
    pub fn feed_wires<'a>(&mut self, n: usize, video_open: bool, wire: impl Fn(&str) -> Option<&'a [f32]>) -> bool {
        let input = match self.params.idx("input") {
            1 => Input::SVideo,
            2 => Input::Component,
            3 => Input::Rgb,
            _ => Input::Composite,
        };
        let (prim, auxn) = input.wires();
        // (the composite wire always exists in a block: 0 V when unpatched,
        // and it gives the block length, `n`)
        let mut open = 0u8;
        // (the composite wire always exists in a block: its jack is open
        // when the block says so)
        if wire(prim).is_none() || (input == Input::Composite && video_open) {
            open |= 1;
        }
        for (i, a) in auxn.iter().enumerate() {
            if wire(a).is_none() {
                open |= 2 << i;
            }
        }
        self.status.input = input as u8;
        self.status.input_open = open;
        if input != self.input {
            // re-align auxiliary buffers with the primary buffer
            self.input = input;
            let nb = self.buf.len();
            self.aux = auxn.iter().map(|&a| (a, vec![0.0; nb])).collect();
            // switching inputs is a channel change for the caption decoder
            // (47 CFR 15.119(f): its memories are erased)
            self.cc.erase();
        }
        for (name, buf) in self.aux.iter_mut() {
            // (non-finite samples as 0: running sums would keep them for ever)
            match wire(name) {
                Some(w) => buf.extend(w.iter().map(|&v| if v.is_finite() { v } else { 0.0 })),
                None => buf.resize(buf.len() + n, 0.0),
            }
        }
        match wire(prim) {
            Some(w) => self.feed(w),
            // no cable on the sync-carrying pin: 0 V (no sync, no picture)
            None => self.feed(&vec![0.0; n]),
        }
    }

    /// Feed primary-wire samples. Returns true if at least one field was output.
    pub fn feed(&mut self, x: &[f32]) -> bool {
        let mut pm = ntsc_base::prof::start();
        // non-finite samples (a broken patch) as 0: the sync slicer's running
        // sums and the burst loop would keep them for ever
        self.buf.extend(x.iter().map(|&v| if v.is_finite() { v } else { 0.0 }));
        let end = self.buf_start + self.buf.len() as u64;
        self.slice_sync(end);
        pm.lap(30, "dec slice_sync");
        self.run_h(end as f64);
        pm.lap(31, "dec run_h");
        self.run_v(end as f64);
        pm.lap(32, "dec run_v");
        let mut done = false;
        while let Some(&ev) = self.vevents.front() {
            if self.h_t <= ev.t + 2.0 * self.std.spl as f64 {
                break; // line timing not generated up to this retrace yet
            }
            self.vevents.pop_front();
            if let Some(cur) = self.v_cur {
                done |= self.close_field(cur, ev.t);
            }
            self.status.v_locked = ev.locked;
            // (how many of the signal's field periods this set field took:
            // a V triggered by every second sync is locked, at half rate —
            // before v0.8.98 the status said "locked" and nothing more)
            let nom = 0.5 * self.std.samples_per_frame() as f64;
            self.status.v_div = match (ev.locked, self.v_cur) {
                (true, Some(cur)) => ((ev.t - cur.t) / nom).round().clamp(1.0, 9.0) as u8,
                (true, None) => 1,
                _ => 0,
            };
            self.v_cur = Some(ev);
        }
        let spl = self.std.spl as f64;
        let mut pm = ntsc_base::prof::start();
        let mut keep = match self.v_cur {
            Some(v) => (v.t - 3.0 * spl).max(0.0) as u64,
            None => end.saturating_sub(self.std.samples_per_frame() as u64),
        };
        if let Some(l) = self.lines.front() {
            keep = keep.min((l.0 - 3.0 * spl).max(0.0) as u64);
        }
        // never keep more than ~2 frames (lost lock)
        keep = keep.max(end.saturating_sub(2 * self.std.samples_per_frame() as u64));
        // no field open (before the first field, or no line timing yet):
        // nothing consumes the line list, so drop lines older than the buffer
        if self.v_cur.is_none() {
            while self.lines.front().is_some_and(|l| l.0 < keep as f64) {
                self.lines.pop_front();
            }
        }
        self.trim_to(keep);
        pm.lap(37, "dec trim");
        done
    }

    fn slice_sync(&mut self, end: u64) {
        let fs = self.std.fs;
        // slicing level and hysteresis: re-derived whenever the levels move
        // (every H pulse, every line's clamp), not held for the block
        // (the slicing level itself is a stored voltage, TDA2579 pin 6:
        // it follows the middle of tip and black once per line, over the
        // separator's time constant — noise on single porch readings does
        // not move it pulse by pulse)
        let lv = |d: &Decoder| -> (f32, f32, f32) {
            let span = (d.blank - d.tip).abs();
            // (the hysteresis never below the comparator's own: a sync weaker
            // than `sync_min` — TDA2579C 50 mV — is not sliced; before
            // v0.8.98 a 14 mV sync still locked)
            (d.slice, (0.15 * span.max(0.02)).max(d.cfg.sync_hyst_min), d.tip - 0.3 * span.max(0.05))
        };
        let (mut thr, mut hyst, mut deep) = lv(self);
        // shortest pulse taken as sync: a cheap separator also fires on
        // noise spikes; a good one ignores anything under ~1 µs
        let q = self.cfg.sync_q;
        // (above the typical set the same 0.8 µs: a longer minimum rejects
        // the noise-split pieces of real sync pulses in heavy noise and so
        // times later pieces — worse; before v0.8.93 0.96 µs at quality 1)
        let min_w = 0.8e-6 * fs * if q < 0.5 { 0.4 + 1.2 * q } else { 1.0 };
        let eq_max = 3.5e-6 * fs;
        let h_max = 12e-6 * fs;
        let nb = self.nbox;
        let delay = (nb as f64 - 1.0) * 0.5;
        let mut n = self.scan.max(self.buf_start + nb as u64);
        let scan0 = n;
        // the input clamp's own filter (~0.5 µs: the coupling network's;
        // a set with a shorter slicer filter — the cheap one — still does
        // not clamp on the burst's or noise's peaks); the slicer's when
        // that is as long
        let nc = (((0.5e-6 * fs).round() as usize) | 1).min(n.saturating_sub(self.buf_start) as usize).max(1);
        let own_c = nc > nb;
        let ncf = nc as f32;
        // Noise gate (studio half of the quality; TDA2579 pin 5 noise
        // inverter): a sample further below the sync tip than `inv_depth`
        // sync amplitudes (never within 5σ of the porch noise: white noise
        // on the tip is not an impulse) is an impulse; the separator holds
        // the last good sample through it, so a spike neither makes a pulse
        // nor breaks one. The gated samples go through a ring (the filters'
        // sums take them out as they were put in).
        // (an impulse rings both ways: anything as far above the peak
        // white — 1.2 V above black — is one too, and the gate stays shut
        // for 0.3 µs after the last such sample, over the ringing's zero
        // crossings)
        let inv_of = |d: &Decoder| -> (f32, f32) {
            match d.cfg.inv_depth {
                Some(k) => {
                    let span = (d.blank - d.tip).abs().max(0.02);
                    (d.tip - (k * span).max(5.0 * d.porch_sd), d.blank + (1.2 + 5.0 * d.porch_sd).max(k * span))
                }
                None => (f32::NEG_INFINITY, f32::INFINITY),
            }
        };
        let gate = self.cfg.inv_depth.is_some();
        let (mut inv, mut inv_hi) = inv_of(self);
        let tail = (0.3e-6 * fs).round() as u32;
        let mut shut = 0u32;
        // (a power-of-two ring, indexed by the sample number's low bits)
        let rn = nb.max(nc).next_power_of_two();
        let rmask = rn as u64 - 1;
        let mut ring: Vec<f32> = Vec::new();
        let mut held = self.blank;
        // gated sample: (value, held value, gate counter) -> value
        let gated = |x: f32, held: &mut f32, shut: &mut u32, inv: f32, inv_hi: f32| -> f32 {
            if x < inv || x > inv_hi {
                *shut = tail;
            } else if *shut > 0 {
                *shut -= 1;
            } else {
                *held = x;
                return x;
            }
            *held
        };
        if gate {
            ring = vec![0.0; rn];
            for k in n - rn as u64..n {
                let p = gated(self.at(k), &mut held, &mut shut, inv, inv_hi);
                ring[(k & rmask) as usize] = p;
            }
        }
        let past = |ring: &Vec<f32>, k: u64| ring[(k & rmask) as usize];
        let mut acc: f32 = if gate { (1..=nb as u64).map(|i| past(&ring, n - i)).sum() } else { (0..nb as u64).map(|i| self.at(n - 1 - i)).sum() };
        let mut acc_c: f32 = match (own_c, gate) {
            (false, _) => 0.0,
            (true, true) => (1..=nc as u64).map(|i| past(&ring, n - i)).sum(),
            (true, false) => (0..nc as u64).map(|i| self.at(n - 1 - i)).sum(),
        };
        let va = self.vint_a;
        // V integrator's pulse-width gate (samples; 0 = none) and the
        // trigger's delay from the broad pulse's edge
        let vgate = self.cfg.vint_gate;
        let vdel = VINT_DELAY * fs + vgate;
        let (mut vmin, mut vsum, mut cnt, mut nh) = (f32::MAX, 0.0f64, 0usize, 0usize);
        // samples well below the believed sync tip (`deep`: a real sync tip
        // there means the slicer levels are wrong, e.g. after a large DC shift)
        let mut ndeep = 0usize;
        // per-line minima: their median is a noise-robust sync-tip estimate
        // (every line has a sync tip; a noise burst only spoils a few lines)
        let spl = self.std.spl;
        let mut lmins: Vec<f32> = Vec::with_capacity(((end.saturating_sub(n)) as usize) / spl + 1);
        let mut lmin = f32::MAX;
        let mut lk = 0usize;
        // H pulses measured in the previous and this line-long stretch
        let mut h_chunk = [self.h_last_chunk, 0u32];
        // hot loop: state in locals, the buffer indexed directly (n − nb ≥
        // buf_start and n < end = buffer end, so `at` never pads here)
        let bs = self.buf_start;
        let mut vint = self.vint;
        let mut vint_armed = self.vint_armed;
        let mut below = self.below;
        let nbf = nb as f32;
        // (v0.8.157) The plain separator (no noise gate, no V-integrator width gate): the
        // quiet samples — no line end, no slicer crossing, no V trigger or re-arm: only the
        // filters', the integrator's and the block statistics' running values move — go
        // through `slice_quiet` (its own loop: the state in registers, no ring, no bounds
        // checks; the same arithmetic in the same order), up to the next sample with
        // anything more to do, which the loop below takes as before.
        let quiet = !gate && vgate == 0.0;
        while n < end {
            if quiet {
                // (the run stops before the line end: lk reaches spl on that sample)
                let len = ((end - n) as usize).min(spl - 1 - lk);
                let a = (n - bs) as usize;
                let buf = &self.buf[..];
                let (xs, os) = (&buf[a..a + len], &buf[a - nb..a - nb + len]);
                let oc: &[f32] = if own_c { &buf[a - nc..a - nc + len] } else { &[] };
                let qk = QuietK { nbf, ncf, deep, lo: thr - hyst, hi: thr + hyst, armed: vint_armed, va };
                let mut st = Quiet { acc, acc_c, vmin, lmin, vsum, ndeep, vint };
                let k = match (own_c, below) {
                    (false, false) => slice_quiet::<false, false>(xs, os, oc, &qk, &mut st),
                    (false, true) => slice_quiet::<false, true>(xs, os, oc, &qk, &mut st),
                    (true, false) => slice_quiet::<true, false>(xs, os, oc, &qk, &mut st),
                    (true, true) => slice_quiet::<true, true>(xs, os, oc, &qk, &mut st),
                };
                Quiet { acc, acc_c, vmin, lmin, vsum, ndeep, vint } = st;
                (n, lk, cnt) = (n + k as u64, lk + k, cnt + k);
                if n >= end {
                    break;
                }
            }
            let buf = &self.buf;
            let x = buf[(n - bs) as usize];
            let (xin, out_b, out_c) = if gate {
                if x < inv || x > inv_hi {
                    self.imp_last = Some(n);
                }
                let p = gated(x, &mut held, &mut shut, inv, inv_hi);
                let (ob, oc) = (past(&ring, n - nb as u64), past(&ring, n - nc as u64));
                ring[(n & rmask) as usize] = p;
                (p, ob, oc)
            } else {
                (x, buf[(n - nb as u64 - bs) as usize], if own_c { buf[(n - nc as u64 - bs) as usize] } else { 0.0 })
            };
            acc += xin - out_b;
            let v = acc / nbf;
            vmin = vmin.min(v);
            if own_c {
                acc_c += xin - out_c;
                lmin = lmin.min(acc_c / ncf);
            } else {
                lmin = lmin.min(v);
            }
            lk += 1;
            if lk == spl {
                lmins.push(lmin);
                self.sep_clamp(lmin, h_chunk[0] + h_chunk[1] > 0, nc.max(nb));
                self.slice += self.slice_k() * (0.5 * (self.tip + self.blank) - self.slice);
                h_chunk = [h_chunk[1], 0];
                (thr, hyst, deep) = lv(self);
                self.slice_log.push_back((n as f64 - delay, thr));
                // (the gate's levels follow the separator's)
                (inv, inv_hi) = inv_of(self);
                lmin = f32::MAX;
                lk = 0;
            }
            ndeep += (v < deep) as usize;
            vsum += v as f64;
            cnt += 1;
            // analog vertical integrator (RC on the separated sync; with
            // the width gate a pulse charges it only once it has lasted
            // `vgate`: noise spikes do not)
            let s = if below && (vgate == 0.0 || n as f64 - delay - self.fall_t >= vgate) { 1.0 } else { 0.0 };
            vint += va * (s - vint);
            if vint_armed && vint > 0.6 {
                vint_armed = false;
                self.key_off = n as f64 - delay + 6.0 * spl as f64;
                self.vtrig.push_back(n as f64 - delay - vgate);
                self.vbl_trig.push_back(n as f64 - delay - vdel);
            } else if !vint_armed && vint < 0.3 {
                vint_armed = true;
            }
            if !below {
                if v < thr - hyst {
                    self.fall_t = self.crossing(n, thr, true) - delay;
                    below = true;
                }
            } else if v > thr + hyst {
                let rise_t = self.crossing(n, thr, false) - delay;
                let w = rise_t - self.fall_t;
                below = false;
                // Studio separator: a pulse an impulse touched (the gate held
                // the signal within the slicer filter's reach of its leading
                // edge, or during it) has no trustworthy timing: an impulse
                // just before the edge delays it by the hold, one inside
                // stretches it. It is not used — the flywheel coasts over
                // it, like a studio sync separator / genlock that blanks its
                // phase detector on detected noise. (Before v0.8.98 such
                // pulses went to the timebase displaced, and the studio
                // separator tore more rows with RF impulses than the typical
                // one, which has no gate.) Broad pulses still count (V sync).
                let hit = gate && self.imp_last.is_some_and(|k| k + tail as u64 + 2 * nb as u64 >= (self.fall_t + delay) as u64);
                if w >= min_w && !(hit && w < h_max) {
                    // (the pulse is classed on the noise filter's times; its
                    // start is timed on the edge-timing filter, only for
                    // pulses: picture or chroma crossings that are not
                    // cost nothing)
                    self.fall_t = self.edge_time(self.fall_t, thr);
                    let kind = if w < eq_max {
                        Kind::Eq
                    } else if w < h_max {
                        Kind::H
                    } else {
                        Kind::Broad
                    };
                    // (scarce keyed H pulses in noise are what widens the
                    // noise filter)
                    // No keying (black level, amplitude) through the
                    // vertical sync: a real separator's key comes from the
                    // line oscillator and is inhibited there (TDA2579), it
                    // is not taken from every pulse separated. Heavy noise
                    // cuts a 27 µs broad pulse into H-wide pieces with sync
                    // level on both sides: keyed, they read the sync tip as
                    // black — before v0.8.98 every field's pieces pulled
                    // the stored black level and sync amplitude down, and
                    // in 525-line noise of 0.6–0.8 × the sync amplitude (RF
                    // 17.5–19 dB) that ran away: sync lost for good. (Not
                    // counted either.)
                    let in_v = self.fall_t < self.key_off;
                    let weak = kind == Kind::H && self.too_weak(self.fall_t);
                    let keyed = kind == Kind::H && !weak && !in_v;
                    if keyed {
                        self.measure_levels(self.fall_t);
                        (thr, hyst, deep) = lv(self);
                        nh += 1;
                        h_chunk[1] += 1;
                    }
                    // (too weak a sync: not separated)
                    if !weak {
                        if kind == Kind::Broad && !self.last_broad && !self.cfg.analog {
                            self.vevents.push_back(VEvent { t: self.fall_t, locked: true });
                        }
                        self.last_broad = kind == Kind::Broad;
                        if kind == Kind::Broad {
                            self.key_off = self.key_off.max(self.fall_t + 6.0 * spl as f64);
                        }
                        self.pulses.push_back(SyncPulse { t: self.fall_t, kind, w });
                    }
                }
            }
            n += 1;
        }
        self.h_last_chunk = h_chunk[0];
        self.vint = vint;
        self.vint_armed = vint_armed;
        self.below = below;
        self.scan = end;
        // Sync AGC re-acquisition: if (almost) no H pulses were found over a
        // large block, re-seed the slicer levels from the signal itself (weak,
        // crushed or offset sync), like a sync-tip peak detector would.
        // Also re-seed when H pulses are scarce (< 75 % of lines) while a
        // sizeable part of the signal (≥ 3 %; sync pulses are ~7 %) lies well
        // below the believed tip: the slicer has locked onto picture edges
        // instead of sync (large DC offset, e.g. after AC coupling).
        let lines = cnt / self.std.spl;
        // A cheap set's sync AGC takes up to ~1 s of bad signal before it
        // re-acquires (picture stays torn / rolling meanwhile).
        // Noise: few H pulses while the levels are plausible and the
        // signal does not sit well below the tip (no DC shift) — the
        // slicer's noise filter widens (an integrating sync separator's RC)
        // instead of re-seeding the levels from noise-pulled extremes; it
        // narrows again once the sync is clean (porch noise low).
        let nominal_span = self.std.v_sync.abs();
        let span_now = (self.blank - self.tip).abs();
        let plausible = (0.5 * nominal_span..=2.0 * nominal_span).contains(&span_now);
        let scarce = lines >= 50 && nh < lines * 3 / 4;
        // is the signal really noisy: the median sample-to-sample step of
        // the raw signal (robust: picture edges, impulses, echoes and hum
        // hardly move it) against the sync amplitude
        // (needed where it decides: noise filter widening, or whether
        // scarce-but-present pulses mean wrong levels)
        let mut noise_high = false;
        if scarce && (nh >= lines / 4 || (plausible && ndeep * 33 <= cnt)) {
            let (b0, b1) = (scan0.max(self.buf_start + 1), end);
            let mut d: Vec<f32> = (b0..b1).step_by(7).map(|k| (self.at(k) - self.at(k - 1)).abs()).collect();
            if d.len() > 100 {
                let m = d.len() / 2;
                let med = *d.select_nth_unstable_by(m, |a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal)).1;
                self.noise_est = med / (0.6745 * std::f32::consts::SQRT_2);
                let span_ref = if plausible { span_now } else { nominal_span };
                noise_high = self.noise_est > self.cfg.sync_nf_thr * span_ref;
            }
        }
        let noisy = scarce && ndeep * 33 <= cnt && plausible && noise_high;
        if lines >= 50 {
            if noisy {
                self.noisy_run += 1;
            } else if nh * 4 >= lines * 3 {
                self.noisy_run = 0;
            }
        }
        if self.cfg.sync_nf_auto && lines >= 50 {
            let max = (self.cfg.sync_nf_max / 0.5e-6).max(1.0) as f32;
            // (only once the levels' re-seeding below has had its chances:
            // a start-up or a level jump is fixed by that, noise is not)
            if noisy && self.noisy_run >= 3 && self.nboost < max {
                self.set_boost((self.nboost * 1.5).min(max));
            }
            if self.nboost > 1.0 && nh * 10 > lines * 9 && self.porch_sd < 0.08 * span_now.max(1e-3) {
                self.set_boost((self.nboost / 1.25).max(1.0));
            }
        }
        // bad: (almost) no H pulses; or scarce ones while the signal lies
        // well below the tip (DC shift), or while it is not noisy (the
        // levels are wrong: e.g. a crushed sync on a dark picture, where
        // only some lines still cross the slicer; before v0.8.92 those
        // stayed wrong for good)
        let bad = lines >= 50 && (nh < lines / 4 || (scarce && (ndeep * 33 > cnt || !noise_high)));
        self.bad_blocks = if bad { self.bad_blocks + 1 } else { 0 };
        let need = if q < 0.5 { 1 + ((0.5 - q) * 60.0).round() as u32 } else { 1 };
        if bad && self.bad_blocks >= need {
            self.bad_blocks = 0;
            let mean = (vsum / cnt as f64) as f32;
            let nominal = self.std.v_sync.abs(); // blanking is 0 V
            let mut span = (self.blank - self.tip).abs();
            if !(0.3 * nominal..=3.0 * nominal).contains(&span) {
                span = nominal;
            }
            let tip = if lmins.len() >= 8 {
                lmins.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                lmins[lmins.len() / 2]
            } else {
                vmin
            };
            // Candidate levels, tried on this block: the present ones, the
            // tip with the mean level (capped one sync height above it), and
            // the tip with blanking at fractions of the nominal sync height
            // above it. A sync-tip-referenced separator: the tip is found
            // (the per-line minima), the slicing level is where H pulses
            // come out at the line rate — a crushed sync (~0.1 V) on a dark
            // picture, whose mean level lies above blanking, is sliced too.
            let mut cands: Vec<(f32, f32)> = vec![(self.tip, self.blank), (tip, mean.min(tip + span))];
            for f in [0.15f32, 0.25, 0.4, 0.6, 0.8, 1.0, 1.3] {
                cands.push((tip, tip + f * nominal));
            }
            let searched = self.seed_skip == 0;
            let n = if searched {
                self.count_h_pulses(scan0, end, &cands)
            } else {
                self.seed_skip -= 1;
                vec![0; cands.len()]
            };
            let max = n.iter().copied().max().unwrap_or(0);
            if searched && max < lines / 4 {
                self.seed_skip = 7;
            }
            let pick = if max < lines / 4 {
                1
            } else if n[0] * 10 >= max * 9 {
                0
            } else if n[1] * 10 >= max * 9 {
                1
            } else {
                // the largest height that gives the most pulses (margin
                // against noise)
                (2..cands.len()).rev().find(|&i| n[i] == max).unwrap_or(1)
            };
            (self.tip, self.blank) = cands[pick];
            self.slice = 0.5 * (self.tip + self.blank);
        }
    }

    /// H-width pulses (3.5–12 µs) at the line rate (one line ± 4 % after
    /// the previous one) the slicer would find in [a, b) with each
    /// candidate (tip, blanking) pair (the same filter, threshold and
    /// hysteresis; times to 2 samples). Picture content sliced as pulses
    /// does not count.
    fn count_h_pulses(&self, a: u64, b: u64, cands: &[(f32, f32)]) -> Vec<usize> {
        let fs = self.std.fs;
        let (w_lo, w_hi) = (3.5e-6 * fs, 12e-6 * fs);
        let nb = self.nbox as u64;
        let a = a.max(self.buf_start + nb);
        let b = b.min(self.buf_start + self.buf.len() as u64);
        let lv: Vec<(f32, f32)> = cands
            .iter()
            .map(|&(tip, blank)| (0.5 * (tip + blank), (0.15 * (blank - tip).abs().max(0.02)).max(self.cfg.sync_hyst_min)))
            .collect();
        let spl = self.std.spl as f64;
        let mut below = vec![false; cands.len()];
        let mut fall = vec![0u64; cands.len()];
        // previous H-width pulse's start (None: none yet)
        let mut prev: Vec<Option<u64>> = vec![None; cands.len()];
        let mut n = vec![0usize; cands.len()];
        if b <= a {
            return n;
        }
        let bs = self.buf_start;
        let mut acc: f32 = (0..nb).map(|i| self.at(a - 1 - i)).sum();
        for k in a..b {
            acc += self.buf[(k - bs) as usize] - self.buf[(k - nb - bs) as usize];
            // (every 2nd sample: at 4 fsc a stride of 4 would sample any
            // chroma left after the filter at one phase, i.e. as DC)
            if k % 2 != 0 {
                continue;
            }
            let v = acc / nb as f32;
            for (j, &(thr, hy)) in lv.iter().enumerate() {
                if !below[j] {
                    if v < thr - hy {
                        below[j] = true;
                        fall[j] = k;
                    }
                } else if v > thr + hy {
                    below[j] = false;
                    let w = (k - fall[j]) as f64;
                    if (w_lo..w_hi).contains(&w) {
                        if prev[j].is_some_and(|p| ((fall[j] - p) as f64 - spl).abs() < 0.04 * spl) {
                            n[j] += 1;
                        }
                        prev[j] = Some(fall[j]);
                    }
                }
            }
        }
        n
    }

    /// Horizontal timebase: generate line start (0H) times, each with
    /// whether the line is in lock (the lock indicator): analog, its sync
    /// in coincidence with the oscillator; digital, the line started on a
    /// sync pulse of its own.
    fn run_h(&mut self, end: f64) {
        let c = self.cfg;
        if !self.h_started {
            match self.pulses.iter().find(|p| p.kind == Kind::H) {
                Some(p) => {
                    self.h_t = p.t;
                    self.h_period = c.h_free;
                    self.h_int = 0.0;
                    self.h_started = true;
                }
                // An analog set's H oscillator runs with or without sync: no
                // pulse anywhere in the received block -> start free-running
                // (the AFC pulls it in if sync shows up later).
                // A digital set free-runs too once a whole field has come in
                // without any H sync (no signal: it shows the noise, like the
                // analog one, instead of a black screen).
                None if c.analog || end - self.buf_start as f64 >= self.std.samples_per_field() => {
                    self.h_t = self.buf_start as f64;
                    self.h_period = c.h_free;
                    self.h_int = 0.0;
                    self.h_started = true;
                }
                None => return,
            }
        }
        if c.analog {
            self.run_h_afc(end);
        } else {
            self.run_h_ideal(end);
        }
    }

    /// Digital (ideal) timebase: every line starts on its own sync edge
    /// (the nearest pulse in a ±6 % window around the expected time); the
    /// period follows the measured one and carries the timing over missing
    /// pulses. After a run of lines with nothing in the window (the sync
    /// jumped: switch, tape delay, edit) it snaps to the next H sync, like
    /// a TBC / sync generator re-locking. With no sync it free-runs at the
    /// H hold period. The AFC settings do not act here.
    fn run_h_ideal(&mut self, end: f64) {
        let spl = self.std.spl as f64;
        let c = self.cfg;
        let tol = 0.06 * spl;
        // re-acquisition: a cheap separator takes longer (a better one does
        // not jump sooner: in noise a shorter wait only re-snaps more often;
        // before v0.8.93 quality 1 waited 4 lines and jittered more)
        let q = c.sync_q;
        let miss_max = if q < 0.5 { 8 + ((0.5 - q) * 400.0) as u32 } else { 8 };
        while self.h_t + tol + 2.0 * spl < end {
            let t = self.h_t;
            let i = self.pulses.partition_point(|p| p.t < t - tol);
            let mut best: Option<f64> = None;
            for p in self.pulses.range(i..) {
                if p.t > t + tol {
                    break;
                }
                if best.is_none_or(|b| (p.t - t).abs() < (b - t).abs()) {
                    best = Some(p.t);
                }
            }
            if best.is_none() {
                self.h_miss += 1;
            } else {
                self.h_miss = 0;
            }
            if self.h_miss >= miss_max {
                if let Some(p) = self.pulses.iter().find(|p| p.kind == Kind::H && p.t > t - 0.5 * spl) {
                    if p.t + tol + 2.0 * spl < end {
                        self.h_t = p.t;
                        self.h_period = c.h_free;
                        self.h_miss = 0;
                        continue;
                    }
                }
            }
            // (line start, the next line's anchor)
            let (t_out, anchor) = match best {
                Some(tp) => {
                    // The line starts on its pulse; the period and the next
                    // line's expected time follow it fully only while it is
                    // near the expected time (≤ 1 % of a line: jitter, a
                    // VCR's timebase error). A pulse further off (a false
                    // one: impulse, noise-split piece; or a real jump) is
                    // taken half for the next expectation and its period
                    // step limited to 2 % of a line: a false pulse costs
                    // its own line only, a real jump is followed within a
                    // few lines. (Before v0.8.98 the false pulse's whole
                    // error went into the anchor and a quarter into the
                    // period: the next real pulses fell outside the window
                    // and up to 8 lines slid sideways until the re-snap.)
                    let d = tp - t;
                    let lim = 0.02 * spl;
                    self.h_period += 0.25 * d.clamp(-lim, lim);
                    (tp, if d.abs() > 0.01 * spl { t + 0.5 * d } else { tp })
                }
                None => {
                    self.h_period += 0.002 * (c.h_free - self.h_period);
                    (t, t)
                }
            };
            self.h_period = self.h_period.clamp(spl * 0.97, spl * 1.03);
            // (in lock = on its own sync: the line starts on the pulse it
            // found, so the burst gate keyed from it finds the burst)
            self.lines.push_back((t_out, best.is_some()));
            self.h_t = anchor + self.h_period;
        }
    }

    /// Analog line oscillator + φ1 AFC (flywheel sync). The oscillator
    /// free-runs at the H hold period; per line the phase comparator gives
    /// the error of every sync pulse it sees (a sawtooth characteristic:
    /// linear ±`PD_LIN`, back to 0 at ±half a line; weighted by the pulse's
    /// width, i.e. its charge: an equalising pulse counts half, a noise
    /// spike little; φ1 is inhibited during the broad pulses, as on the
    /// TDA2579). The loop filter (lag-lead) = a proportional part (`kp`:
    /// the H AFC gain × the speed switch; the line's phase moves by kp × the
    /// error) and an integrating part (kp²/4: critically damped) with a
    /// leak that sets the static gain (`afc_sens`: an off-tune hold leaves
    /// a small phase shift). The oscillator's control range is ±`h_range`
    /// (hold-in range): a source further off tears (phase slips). A
    /// coincidence detector (sync within half a sync width of the
    /// oscillator) is the lock indicator and switches the loop to its fast
    /// constant while out of lock (catching), and gates the Slow (TV)
    /// detector only while in lock.
    fn run_h_afc(&mut self, end: f64) {
        let spl = self.std.spl as f64;
        let fs = self.std.fs;
        let c = self.cfg;
        let coin = 0.5 * self.std.hsync_w * fs;
        let hw = self.std.hsync_w * fs;
        let half = 0.5 * spl;
        let lin = (PD_LIN * fs).min(0.4 * spl);
        // sawtooth comparator characteristic (samples of error)
        let saw = |d: f64| -> f64 {
            let a = d.abs();
            let v = if a <= lin { a } else { lin * ((half - a) / (half - lin)).max(0.0) };
            v.copysign(d)
        };
        // static (DC) loop gain: period change per unit of phase error
        // (afc_sens [Hz/s] × line period² [s²]), per time constant
        // (TDA2579: slow 2, normal 5, fast 3 kHz/µs: the slow and fast
        // loops are under- / over-compensated)
        let t2 = (c.h_free / fs).powi(2);
        let range = c.h_range * c.h_free;
        // vertical blanking around each separated V sync: from the
        // equalising pulses before it (3 lines) to the first picture line
        let (vb0, vb1) = (3.0 * spl, self.std.row_base_half * half);
        let noisy = self.porch_sd > 0.28 * (self.blank - self.tip).abs();
        while self.h_t + half + 2.0 * spl < end {
            let t = self.h_t;
            while self.vbl_trig.front().is_some_and(|&v| v + vb1 < t) {
                self.vbl_trig.pop_front();
            }
            // (TDA2579: only with a clean signal; its noise detector puts a
            // noisy one on the slow, gated constant. S/N at the sync ≤ 19 dB
            // after its ~1 MHz input filter ≈ porch noise > 28 % of the sync
            // amplitude over the full video band)
            let in_vbl = c.afc_vbl && !noisy && self.vbl_trig.iter().any(|&v| t >= v - vb0 && t <= v + vb1);
            // the coincidence detector selects the fast constant while out
            // of lock in every mode (TDA2579 / TDA2595: slow only while in
            // coincidence; before v0.8.93 the Slow switch stayed slow), and
            // the normal one is fast during the vertical blanking (TDA2579);
            // Slow (gated, a noisy signal) stays slow there
            // (the blanking switch raises the loop's speed only: its static
            // gain stays the normal one, so the picture's steady position
            // does not move from blanking to picture)
            let gated = c.afc_mode == 1 && !self.h_fast;
            let fast = c.afc_mode == 2 || (c.afc_auto && self.h_fast);
            let (x, sens) = if fast {
                (c.afc_fast, c.afc_sens_fast)
            } else if in_vbl && c.afc_mode == 0 {
                (c.afc_fast, c.afc_sens)
            } else if c.afc_mode == 1 {
                (c.afc_x, c.afc_sens_slow)
            } else {
                (c.afc_x, c.afc_sens)
            };
            let kdc = sens * t2;
            let kp = (c.h_lock * x).clamp(0.001, 1.0);
            let ki = kp * kp * 0.25;
            let leak = if kdc > kp + 1e-9 { (ki / (kdc - kp)).min(1.0) } else { 1.0 };
            // A time-constant switch keeps the oscillator's frequency: in
            // steady state its correction is shared between the integrator
            // ((kdc − kp)·e) and the proportional step (kp·e); the
            // integrator takes over the step's share that the new kp no
            // longer gives (the TDA2579 eases the end of its blanking switch
            // for the same reason). Without it every switch back from fast
            // left a slow transient at the top of the picture with an
            // off-tune H hold. (A different static gain then settles to its
            // own phase error.)
            if let Some((kp0, kdc0)) = self.h_kp.filter(|&(a, b)| a != kp || b != kdc) {
                if kdc0 > kp0 + 1e-9 {
                    let e_ss = self.h_int / (kdc0 - kp0);
                    self.h_int = (self.h_int + (kp0 - kp) * e_ss).clamp(-range, range);
                }
            }
            self.h_kp = Some((kp, kdc));
            // Slow (TV): the detector keyed to a window around the expected
            // sync while in lock (noise outside it is not seen)
            let win = if gated { 0.5 * PD_GATE * fs } else { half };
            let i = self.pulses.partition_point(|p| p.t < t - win);
            let mut e = 0.0;
            let mut near: Option<f64> = None;
            for p in self.pulses.range(i..) {
                let d = p.t - t;
                if d > win {
                    break;
                }
                if p.kind == Kind::Broad {
                    continue;
                }
                e += (p.w / hw).min(1.0) * saw(d);
                if near.is_none_or(|n| d.abs() < n.abs()) {
                    near = Some(d);
                }
            }
            let coincident = near.is_some_and(|d| d.abs() <= coin);
            self.h_coin += COIN_A * (if coincident { 1.0 } else { 0.0 } - self.h_coin);
            if self.h_coin < COIN_LOST {
                self.h_fast = true;
            } else if self.h_coin > COIN_LOCK {
                self.h_fast = false;
            }
            // integrating part (leaky), then the proportional phase step;
            // together within the oscillator's control range. The error is
            // measured at this line's sync, while the line is already being
            // scanned: the correction moves the next flyback (the line
            // itself starts where the oscillator put it; before v0.8.93 its
            // own sync corrected it)
            self.h_int = (self.h_int + ki * e - leak * self.h_int).clamp(-range, range);
            let step = (kp * e).clamp(-range - self.h_int, range - self.h_int);
            self.lines.push_back((t, coincident));
            self.h_period = c.h_free + self.h_int;
            self.h_t = t + step + self.h_period;
        }
    }

    /// Vertical timing: analog oscillator, or flywheel for the digital detector.
    fn run_v(&mut self, end: f64) {
        let field = self.std.samples_per_field();
        let fs = self.std.fs;
        if self.cfg.analog {
            // triggered V oscillator: free-running at `v_free` of the field
            // rate; a sync pulse can fire it early, at most up to a
            // frequency `v_range` (of the field rate) above that: the
            // acceptance window opens at v_free / (v_free + v_range) of
            // the free-running period
            let period = field / self.cfg.v_free;
            let open = self.cfg.v_free / (self.cfg.v_free + self.cfg.v_range);
            loop {
                let last = match self.vevents.back().or(self.v_cur.as_ref()) {
                    Some(v) => v.t,
                    None => match self.vtrig.pop_front() {
                        Some(tt) => {
                            self.vevents.push_back(VEvent { t: tt - VINT_DELAY * fs, locked: true });
                            continue;
                        }
                        // no vertical sync in the received block: the V
                        // oscillator free-runs (rolling picture) until one comes
                        None if self.h_started && end - (self.buf_start as f64) >= field => {
                            self.vevents.push_back(VEvent { t: self.buf_start as f64, locked: false });
                            continue;
                        }
                        None => return,
                    },
                };
                let free = last + period;
                let window = last + period * open;
                while self.vtrig.front().is_some_and(|&tt| tt - VINT_DELAY * fs < window) {
                    self.vtrig.pop_front(); // outside the sync acceptance window
                }
                let (t, locked) = match self.vtrig.front().map(|&tt| tt - VINT_DELAY * fs) {
                    Some(tt) if tt <= free => (tt, true),
                    _ => (free, false),
                };
                if t + 1.0 > end - VINT_DELAY * fs - 1.0 && !locked {
                    return; // can't decide yet whether a trigger will arrive
                }
                if t > end {
                    return;
                }
                if locked {
                    self.vtrig.pop_front();
                }
                // interlace pairing: noise / hum / field offset on the
                // integrator move the triggered retrace (not the free-running one)
                let t = if locked { t + self.v_jitter(t) } else { t };
                self.vevents.push_back(VEvent { t, locked });
            }
        } else {
            self.vtrig.clear();
            // never had a vertical sync: once the line timing runs and more
            // than a field came in, the flywheel starts free-running (no
            // signal shows the noise instead of a black screen)
            if self.vevents.is_empty() && self.v_cur.is_none() && self.h_started && end - (self.buf_start as f64) >= field * 1.25 {
                self.vevents.push_back(VEvent { t: self.buf_start as f64, locked: false });
            }
            loop {
                let last = self.vevents.back().or(self.v_cur.as_ref()).map(|v| v.t);
                match last {
                    Some(l) if end > l + field * 1.25 => {
                        self.vevents.push_back(VEvent { t: l + field, locked: false });
                    }
                    _ => break,
                }
            }
            let mut prev = self.v_cur.map(|v| v.t);
            let mut out = VecDeque::with_capacity(self.vevents.len());
            for e in self.vevents.drain(..) {
                if let Some(p) = prev {
                    if e.t - p < field * 0.75 {
                        continue;
                    }
                }
                prev = Some(e.t);
                out.push_back(e);
            }
            self.vevents = out;
        }
    }

    fn trim_to(&mut self, abs: u64) {
        if abs <= self.buf_start {
            return;
        }
        let d = ((abs - self.buf_start) as usize).min(self.buf.len());
        self.buf.drain(..d);
        for (_, a) in self.aux.iter_mut() {
            let k = d.min(a.len());
            a.drain(..k);
        }
        self.buf_start += d as u64;
        let bs = self.buf_start as f64;
        while self.pulses.front().is_some_and(|p| p.t < bs) {
            self.pulses.pop_front();
        }
        while self.vtrig.front().is_some_and(|&t| t < bs - self.std.samples_per_frame() as f64) {
            self.vtrig.pop_front();
        }
        while self.slice_log.len() > 1 && self.slice_log[1].0 < bs {
            self.slice_log.pop_front();
        }
        while self.agc_log.len() > 1 && self.agc_log[1].0 < bs {
            self.agc_log.pop_front();
        }
        while self.vbl_trig.front().is_some_and(|&t| t < bs - self.std.samples_per_frame() as f64) {
            self.vbl_trig.pop_front();
        }
    }

    // ------------------------------------------------------------------
    // field assembly
    // ------------------------------------------------------------------

    fn close_field(&mut self, v: VEvent, t_end: f64) -> bool {
        let std = self.std.clone();
        let half = std.spl as f64 * 0.5;
        let h = std.height as i64;
        let row_min: i64 = if std.scan == Scan::L525 { -4 } else { 0 };
        let mut sel: Vec<(f64, i64, bool)> = Vec::new();
        // vertical-interval lines the VBI monitor reads: (0H time, line no.)
        let mut vbi_lines: Vec<(f64, usize)> = Vec::new();
        let mut pass_lines: Vec<(f64, usize)> = Vec::new();
        // VIR lines (19 / 282) for the VIR hue / colour loop
        // (only with V locked: line 19 is counted from the vertical sync,
        // US4198651; a free-running V's "line 19" is any picture line —
        // before v0.8.98 an unlocked V took picture content as the
        // reference: hue pinned at +45°, colour ×1.28 with no VIR sent)
        let want_vir = self.cfg.vir && std.color == ColorSystem::Ntsc && std.scan == Scan::L525 && v.locked;
        let mut vir_lines: Vec<f64> = Vec::new();
        let mut phis: Vec<f32> = Vec::new();
        // every line of the timebase (0H, picture line?): the burst gate is
        // keyed on all of them (the burst PLL, ACC and PAL flip-flop run
        // through the vertical interval too)
        let mut all: Vec<(f64, bool, bool)> = Vec::new();
        while let Some(&(t, found)) = self.lines.front() {
            if t >= t_end {
                break;
            }
            self.lines.pop_front();
            if t < v.t {
                all.push((t, false, found));
                continue;
            }
            let pos = (t - v.t) / half - std.row_base_half + 0.5;
            let row = pos.floor() as i64;
            all.push((t, row >= row_min - 2 && row < h, found));
            // (for the Composite out: every vertical-interval line, and
            // 625-line line 23 with WSS)
            if self.want_vbi && (row < 0 || (row == 0 && std.scan == Scan::L625)) {
                if let Some(ln) = VbiMonitor::line_of_row(&std, row).filter(|&ln| row < 0 || ln == 23) {
                    pass_lines.push((t, ln));
                }
            }
            if row < 0 {
                let ln = VbiMonitor::line_of_row(&std, row);
                if let Some(ln) = ln.filter(|&ln| VbiMonitor::wants(&std, ln)) {
                    vbi_lines.push((t, ln));
                }
                if want_vir && matches!(ln, Some(19 | 282)) {
                    vir_lines.push(t);
                }
            }
            if row >= row_min - 2 && row < h {
                sel.push((t, row, found));
                // (how far off its row's centre the line lies, in rows)
                phis.push((pos - row as f64 - 0.5) as f32);
            }
        }
        // caption data-loss timers: every field, caption line or not (the
        // field's own duration: a free-running V gives its own rate)
        self.cc.end_field(((t_end - v.t) / std.fs).clamp(0.0, 0.1));
        if sel.len() < 4 {
            // (CRTX: the deflection is still driven — every line's H drive
            // with the last φ2 shift, the retrace — with black on the guns)
            if self.want_drive {
                let dx = self.dx_now();
                self.drive_out.push(DriveField { hdrive: all.iter().map(|a| a.0 - dx).collect(), vdrive: v.t, lines: Vec::new(), end: t_end });
            }
            return false;
        }
        // lock indicator: the share of lines whose sync was in coincidence
        // with the timebase (`run_h`), not merely somewhere in the line
        let found = sel.iter().filter(|s| s.2).count();
        self.status.h_lock_ratio = found as f32 / sel.len() as f32;
        let vis: Vec<_> = sel.iter().filter(|s| s.1 >= 0).collect();
        let odd = vis.iter().filter(|s| s.1 % 2 == 1).count() * 2 > vis.len();
        self.status.last_field = match std.scan {
            Scan::L525 => if odd { 0 } else { 1 },
            Scan::L625 => if odd { 1 } else { 0 },
        };

        if self.cfg.hue_drift > 0.0 {
            // two Ornstein–Uhlenbeck stages of time constant τ: white noise
            // → x1 → x (smooth; stationary rms of x = σ/√2 = 0.4); one step
            // per field
            let a = (1.0 / (std.field_rate * self.cfg.hue_drift_tau)).min(1.0);
            let sig = 0.4 * std::f64::consts::SQRT_2;
            self.drift1 += -a * self.drift1 + sig * (2.0 * a).sqrt() * self.rng.gauss() as f64;
            self.drift += a * (self.drift1 - self.drift);
            self.drift = self.drift.clamp(-1.0, 1.0);
        }
        let drift = self.drift * self.cfg.hue_drift.to_radians();
        let mut pm = ntsc_base::prof::start();
        self.clamp_pass(&all, v.t);
        // the standard's burst pattern on these lines (line number from the
        // half-line count since the first broad pulse: field 1's at half
        // line 6 (525) / 0 (625), field 2's at 531 / 625, as `VbiMonitor`)
        let nomb: Vec<f32> = {
            let (hb1, hb2) = if std.scan == Scan::L525 { (6i64, 531i64) } else { (0, 625) };
            let nl = std.lines as i64;
            all.iter()
                .map(|&(t, _, _)| {
                    let d = ((t - v.t) / half).round() as i64;
                    let hb = if (hb1 + d).rem_euclid(2) == 0 { hb1 } else { hb2 };
                    let l = ((hb + d) / 2 + 1 - 1).rem_euclid(nl) + 1;
                    self.burst_nom.get(l as usize).copied().unwrap_or(1.0)
                })
                .collect()
        };
        let mut lp = self.line_params(&sel, &all, &nomb, drift);
        for l in lp.iter_mut() {
            l.agc = self.agc_at(l.t);
        }
        self.vir_update(&vir_lines, drift);
        pm.lap(33, "dec line_params");

        // closed captions: field-1 line 21 = row -3
        if std.scan == Scan::L525 {
            if let Some(l) = lp.iter().find(|l| l.row == -3) {
                let mut s = vec![0.0f32; std.spl];
                let a = l.t.floor() as i64 - std.lead as i64;
                self.range(a, &mut s);
                let (n_ok, n_par) = (self.cc.lines_ok, self.cc.parity_errors);
                self.cc.feed_line(&std, &s, l.t - a as f64, l.clamp, std.v_white / l.agc);
                let found = self.cc.lines_ok > n_ok;
                self.vbi_mon.feed_cc(found, found && self.cc.parity_errors == n_par, &std);
            }
        }
        if self.want_vbi {
            self.store_vbi(&pass_lines);
        }
        // VITC / teletext statistics on the selected VBI lines
        // (only with V locked: an unlocked field's line numbers are not
        // the lines' own, and the teletext line history starts again)
        if !v.locked {
            self.vbi_mon.unlocked();
        } else if !vbi_lines.is_empty() {
            let mut s = vec![0.0f32; std.spl];
            for &(t, ln) in &vbi_lines {
                let a = t.floor() as i64 - std.lead as i64;
                self.range(a, &mut s);
                let clamp = self.clamp_level(t);
                let white = std.v_white / self.agc_at(t);
                self.vbi_mon.feed_line(&std, ln, &s, t - a as f64, clamp, white);
            }
        }
        self.vbi_mon.end_field(&std);
        self.status.vbi = self.vbi_mon.status;
        pm.lap(34, "dec vbi");

        let me = &*self;
        // Line demodulation runs with denormals flushed to zero: dark or
        // blank lines make the chroma filters' tiny tails subnormal (< 1e-38),
        // which costs the CPU ~100 cycles per operation. Such values are far
        // below one 8-bit step, so the decoded picture is the same.
        let outs: Vec<LineOut> = if std.color == ColorSystem::Secam && matches!(me.input, Input::Composite | Input::SVideo) {
            // SECAM FM chroma (S-Video carries it on C: the same FM decoder,
            // not the QAM one), two lines at a time (decode_lines_secam)
            lp.par_chunks(2).flat_map_iter(|c| ntsc_base::dsp::flush_denormals(|| me.decode_lines_secam(c))).collect()
        } else {
            lp.par_iter()
                .map_init(DlScratch::default, |sc, l| ntsc_base::dsp::flush_denormals(|| {
                    if matches!(me.input, Input::Component | Input::Rgb) {
                        me.decode_line_rgb_like(l)
                    } else {
                        me.decode_line(l, sc)
                    }
                }))
                .collect()
        };
        pm.lap(35, "dec decode_line");
        // beam current of the decoded lines: partial DC restore, ABL, φ2
        let mut lp = lp;
        self.beam_pass(&mut lp, &outs);
        let lp = lp;

        let w = std.width;
        let c = self.cfg;
        let secam = std.color == ColorSystem::Secam && matches!(self.input, Input::Composite | Input::SVideo);
        // the PAL-D delay line sits in the composite / S-Video chroma path
        // of a PAL decoder only
        let pal_dl = c.chroma_avg && std.color == ColorSystem::Pal && matches!(self.input, Input::Composite | Input::SVideo);
        self.status.yc_fallback = c.yc_fallback && self.input == Input::Composite;
        self.status.yc_secam = std.color == ColorSystem::Secam;
        if matches!(self.input, Input::Component | Input::Rgb) {
            // colour present = colour-difference signals somewhere on the
            // picture lines: 16-pixel blocks whose mean (U, V) is over 1 %
            // of white (≈ 2.5 codes; the block mean averages wire noise
            // down), at least 4 of them and 0.2 % of the blocks (a small
            // saturated logo counts; before: the picture's mean |U, V|,
            // a 40 × 40 red square on grey read "none")
            let (mut hit, mut n) = (0usize, 0usize);
            for (o, l) in outs.iter().zip(&lp) {
                if l.row >= 0 {
                    for b in o.yuv.chunks_exact(16) {
                        let (su, sv) = b.iter().fold((0.0f32, 0.0f32), |a, p| (a.0 + p[1], a.1 + p[2]));
                        hit += ((su / 16.0).hypot(sv / 16.0) > 0.01) as usize;
                        n += 1;
                    }
                }
            }
            self.status.color_on = n > 0 && hit >= 4 && hit * 500 >= n;
            self.status.color_share = if self.status.color_on { 1.0 } else { 0.0 };
        }
        let sat = self.sat_knob();
        // one row of RGBA from line i; leaves the row's luma (clipped) in
        // `sc.ys` for its mean (`rows4`). Each colour path is its own
        // branch-free loop (vectorises).
        // (`sc`: the worker's row buffers, kept from row to row)
        // (`raw`: with a CRT driver, the line before it — the woven frame's
        // — while `px` gets the screen's, through it)
        let crt_h: &[f32] = if self.screen { &self.crt_h } else { &[] };
        // line i's Y, U, V on the pixel grid (the SECAM / PAL delay line
        // applied) into the worker's scratch rows
        let fill_yuv = |i: usize, sc: &mut RowScratch| {
            let cur = &outs[i];
            let prv = if i > 0 { &outs[i - 1] } else { cur };
            let RowScratch { ys, us, vs, .. } = sc;
            ys.resize(w, 0.0);
            us.resize(w, 0.0);
            vs.resize(w, 0.0);
            let (ys, us, vs) = (&mut ys[..w], &mut us[..w], &mut vs[..w]);
            // ((v0.8.157) the lines' pixels as slices of length w, taken first — every decoded
            // line has w — so the loops have no bounds checks; the same values)
            let cy = &cur.yuv[..w];
            for x in 0..w {
                ys[x] = cy[x][0];
            }
            if secam {
                // Db/Dr delay line: one component from this line, the other from the previous
                let order = match (cur.secam_db, prv.secam_db) {
                    (Some(true), Some(false)) => Some(true),
                    (Some(false), Some(true)) => Some(false),
                    _ => None,
                };
                let py = &prv.yuv[..w];
                for x in 0..w {
                    let (db, dr) = match order {
                        Some(true) => (cy[x][1], py[x][1]),
                        Some(false) => (py[x][1], cy[x][1]),
                        None => (0.0, 0.0),
                    };
                    us[x] = 0.492 * db / 1.505;
                    vs[x] = 0.877 * (-dr / 1.902);
                }
            } else if pal_dl {
                let py = &prv.yuv[..w];
                for x in 0..w {
                    us[x] = 0.5 * (cy[x][1] + py[x][1]);
                    vs[x] = 0.5 * (cy[x][2] + py[x][2]);
                }
            } else {
                for x in 0..w {
                    us[x] = cy[x][1];
                    vs[x] = cy[x][2];
                }
            }
        };
        let row_px = |i: usize, px: &mut [u8], raw: Option<&mut [u8]>, sc: &mut RowScratch| {
            fill_yuv(i, sc);
            let RowScratch { ys, us, vs, packed, rgb, acc, tmp } = sc;
            packed.resize(w, 0);
            let (ys, us, vs, packed) = (&mut ys[..w], &mut us[..w], &mut vs[..w], &mut packed[..w]);
            // (per-line partial DC offset, ABL contrast / brightness)
            let l = &lp[i];
            // φ2 residual: the line's picture shifted right by dx samples
            if l.dx != 0.0 {
                let dpx = (l.dx * std.pix_rate / std.fs) as f32;
                shift_row(ys, dpx, tmp);
                shift_row(us, dpx, tmp);
                shift_row(vs, dpx, tmp);
            }
            let ct = c.contrast * l.yg;
            let br = c.bright + l.yb;
            let cs = sat * c.contrast * l.yg;
            // 0…1 -> 0…255 rounded; NaN -> 0 as `as u8` does (the value is
            // in [0.5, 255.5] otherwise, so the unchecked conversion is exact)
            #[inline(always)]
            fn q8(v: f32) -> u8 {
                let s = v.clamp(0.0, 1.0) * 255.0 + 0.5;
                if s.is_nan() {
                    0
                } else {
                    // SAFETY: 0.5 <= s <= 255.5 truncates into 0..=255
                    unsafe { s.to_int_unchecked::<u8>() }
                }
            }
            // whole RGBA pixels packed as u32 (vectorises), then stored
            let k = crt_h.len().saturating_sub(1);
            match raw {
                Some(raw) if !crt_h.is_empty() => {
                    // (the drives also kept as planes, clipped: the RGB
                    // processor's output, after k samples of lead-in)
                    for pl in rgb.iter_mut() {
                        pl.resize(w + k, 0.0);
                    }
                    let [pr, pg, pb] = rgb;
                    let (pr, pg, pb) = (&mut pr[k..k + w], &mut pg[k..k + w], &mut pb[k..k + w]);
                    for x in 0..w {
                        let y = (ys[x] + l.yo) * ct + br;
                        let (u, v) = (us[x] * cs, vs[x] * cs);
                        let r = y + 1.139_83 * v;
                        let g = y - 0.394_65 * u - 0.580_60 * v;
                        let b = y + 2.032_11 * u;
                        packed[x] = u32::from_le_bytes([q8(r), q8(g), q8(b), 255]);
                        pr[x] = r.clamp(0.0, 1.0);
                        pg[x] = g.clamp(0.0, 1.0);
                        pb[x] = b.clamp(0.0, 1.0);
                        ys[x] = y.clamp(0.0, 1.0);
                    }
                    for (o, p) in raw.chunks_exact_mut(4).zip(packed.iter()) {
                        o.copy_from_slice(&p.to_le_bytes());
                    }
                    // the video output stage to the cathodes (`crt_bw`):
                    // each gun's drive through its low-pass, causal, settled
                    // on the line's first pixel (blanking) — `crt_h`, the
                    // biquad's impulse response
                    for pl in rgb.iter_mut() {
                        let x0 = pl[k];
                        pl[..k].fill(x0);
                    }
                    acc.resize(3 * w, 0.0);
                    acc.fill(0.0);
                    for (ci, pl) in rgb.iter().enumerate() {
                        let a = &mut acc[ci * w..(ci + 1) * w];
                        for (j, &hj) in crt_h.iter().enumerate() {
                            for (a, &v) in a.iter_mut().zip(&pl[k - j..k - j + w]) {
                                *a += hj * v;
                            }
                        }
                    }
                    let (ar, rest) = acc.split_at(w);
                    let (ag, ab) = rest.split_at(w);
                    for x in 0..w {
                        packed[x] = u32::from_le_bytes([q8(ar[x]), q8(ag[x]), q8(ab[x]), 255]);
                    }
                }
                _ => {
                    for x in 0..w {
                        let y = (ys[x] + l.yo) * ct + br;
                        let (u, v) = (us[x] * cs, vs[x] * cs);
                        let r = y + 1.139_83 * v;
                        let g = y - 0.394_65 * u - 0.580_60 * v;
                        let b = y + 2.032_11 * u;
                        packed[x] = u32::from_le_bytes([q8(r), q8(g), q8(b), 255]);
                        ys[x] = y.clamp(0.0, 1.0);
                    }
                }
            }
            for (o, p) in px.chunks_exact_mut(4).zip(packed.iter()) {
                o.copy_from_slice(&p.to_le_bytes());
            }
        };
        // (v0.8.157) `row_px` for up to G rows (`rows`, their pixels `dst` / `raw` one after
        // the other) and their mean lumas: each row's sum still a sequential sum in pixel
        // order from 0 — the same bits —, the G sums side by side (independent chains: one
        // row's sum alone waited on each addition). Entries past `rows.len()`: unused.
        const G: usize = 4;
        let rows4 = |sc: &mut (RowScratch, Vec<f32>), dst: &mut [u8], mut raw: Option<&mut [u8]>, rows: &[usize]| -> [f32; G] {
            let (sc, yb) = sc;
            yb.resize(G * w, 0.0);
            for (k, (&i, d)) in rows.iter().zip(dst.chunks_mut(w * 4)).enumerate() {
                let r = raw.as_deref_mut().map(|r| &mut r[k * w * 4..(k + 1) * w * 4]);
                row_px(i, d, r, sc);
                yb[k * w..(k + 1) * w].copy_from_slice(&sc.ys[..w]);
            }
            let mut ysum = [0.0f32; G];
            for x in 0..w {
                for k in 0..G {
                    ysum[k] += yb[k * w + x];
                }
            }
            ysum.map(|v| v / w as f32)
        };
        // lines landing on a picture row; the last one for a row is the one
        // that stays in the woven frame (`self.frame`).
        let valid: Vec<usize> = (0..outs.len()).filter(|&i| lp[i].row >= 0 && lp[i].row < h).collect();
        // CRTX: the tube's drive. Each picture line's R'G'B' as `row_px`
        // computes it, without the φ2 shift (the H drive carries it) and not
        // clipped to 0…1, through the video output stage's low-pass when
        // there is one (`crt_bw`: settled on the first pixel, as `row_px`);
        // the H drive of every line of the timebase, the V drive.
        let mut drive_field: Option<DriveField> = None;
        let mut drive_apl = 0.0f32;
        if self.want_drive {
            let (pitch, t_pix) = (std.fs / std.pix_rate, std.pix_start * std.fs);
            let crt_k = &self.crt_h;
            let rows: Vec<(DriveLine, f32)> = valid
                .par_iter()
                .map_init(RowScratch::default, |sc, &i| {
                    fill_yuv(i, sc);
                    let l = &lp[i];
                    let (ct, br, cs) = (c.contrast * l.yg, c.bright + l.yb, sat * c.contrast * l.yg);
                    let k = crt_k.len().saturating_sub(1);
                    let RowScratch { ys, us, vs, rgb, acc, .. } = sc;
                    for pl in rgb.iter_mut() {
                        pl.resize(w + k, 0.0);
                    }
                    let mut ysum = 0.0f32;
                    {
                        let [pr, pg, pb] = rgb;
                        let (pr, pg, pb) = (&mut pr[k..k + w], &mut pg[k..k + w], &mut pb[k..k + w]);
                        for x in 0..w {
                            let y = (ys[x] + l.yo) * ct + br;
                            let (u, v) = (us[x] * cs, vs[x] * cs);
                            pr[x] = y + 1.139_83 * v;
                            pg[x] = y - 0.394_65 * u - 0.580_60 * v;
                            pb[x] = y + 2.032_11 * u;
                            ysum += y.clamp(0.0, 1.0);
                        }
                    }
                    let mut out = vec![[0.0f32; 3]; w];
                    // (the drive amplifier's swing; NaN → black)
                    let sw = |v: f32| if v.is_nan() { 0.0 } else { v.clamp(-1.0, 1.5) };
                    if crt_k.is_empty() {
                        for (x, o) in out.iter_mut().enumerate() {
                            *o = [sw(rgb[0][x]), sw(rgb[1][x]), sw(rgb[2][x])];
                        }
                    } else {
                        for pl in rgb.iter_mut() {
                            let x0 = pl[k];
                            pl[..k].fill(x0);
                        }
                        acc.resize(3 * w, 0.0);
                        acc.fill(0.0);
                        for (ci, pl) in rgb.iter().enumerate() {
                            let a = &mut acc[ci * w..(ci + 1) * w];
                            for (j, &hj) in crt_k.iter().enumerate() {
                                for (a, &v) in a.iter_mut().zip(&pl[k - j..k - j + w]) {
                                    *a += hj * v;
                                }
                            }
                        }
                        for (x, o) in out.iter_mut().enumerate() {
                            *o = [sw(acc[x]), sw(acc[w + x]), sw(acc[2 * w + x])];
                        }
                    }
                    (DriveLine { t0: l.t + t_pix, pitch, rgb: out }, ysum / w as f32)
                })
                .collect();
            if !rows.is_empty() {
                drive_apl = rows.iter().map(|r| r.1).sum::<f32>() / rows.len() as f32;
            }
            // H drive: each line less its φ2 shift (a line of the vertical
            // interval: the last decoded line's before it)
            let mut hdrive = Vec::with_capacity(all.len());
            let (mut j, mut dx) = (0usize, lp.first().map_or(0.0, |l| l.dx));
            for &(t, _, _) in &all {
                while j < lp.len() && lp[j].t <= t {
                    dx = lp[j].dx;
                    j += 1;
                }
                hdrive.push(t - dx);
            }
            drive_field = Some(DriveField { hdrive, vdrive: v.t, lines: rows.into_iter().map(|r| r.0).collect(), end: t_end });
        }
        if !self.picture {
            // (CRTX alone: no 2D screen work)
            self.drive_out.extend(drive_field);
            self.status.apl = drive_apl;
            self.status.fields += 1;
            pm.lap(36, "dec drive");
            return true;
        }
        let mut last_of_row = vec![usize::MAX; h as usize];
        for &i in &valid {
            last_of_row[lp[i].row as usize] = i;
        }
        // (analog V, "Lines between rows": every line lights the two rows
        // it falls between; otherwise each line lights its own row)
        let sub = self.cfg.analog && self.cfg.sub_line;
        let hu = h as usize;
        let mut filled = vec![false; hu];
        if !sub && self.row_age.len() == hu && hu > 4 {
            // Rows no line has reached for two fields while the rows next
            // to them are drawn: the lines lie a little further apart than
            // the rows (an off-standard line rate or timing: e.g. 1 % slow,
            // one row in ~100 left out). A CRT shows those lines slightly
            // spread, without a gap: the row takes this field's nearest
            // line. (Where every other row is empty — paired interlace — the
            // gaps are real and stay.) With lines between rows the spread
            // is drawn as it is (`light`).
            let lor = last_of_row.clone();
            let lit = |r: usize| lor[r] != usize::MAX || self.row_age[r] == 0;
            for r in 2..hu - 2 {
                // (both neighbours drawn, and not the middle of a run of
                // alternate empty rows: two gaps two rows apart do fill)
                if lit(r) || !(lit(r - 1) && lit(r + 1) && (lit(r - 2) || lit(r + 2))) {
                    continue;
                }
                // distance (rows) from row r's centre to the line on row n
                let dist = |n: usize| {
                    let i = lor[n];
                    (n as f64 + phis.get(i).copied().unwrap_or(0.0) as f64 - r as f64).abs()
                };
                let src = [r - 1, r + 1]
                    .into_iter()
                    .filter(|&n| lor[n] != usize::MAX)
                    .min_by(|&a, &b| dist(a).total_cmp(&dist(b)));
                if let Some(n) = src {
                    last_of_row[r] = lor[n];
                    filled[r] = true;
                }
            }
        }
        // every line of the field as RGBA (in parallel; a line's index in
        // `valid` is its slot), then the woven frame's rows from them
        let mut slot = vec![usize::MAX; outs.len()];
        for (k, &i) in valid.iter().enumerate() {
            slot[i] = k;
        }
        let mut cur = self.light_spare.pop().unwrap_or_default();
        cur.px.resize(valid.len() * w * 4, 0);
        cur.c.clear();
        // With a CRT driver (`crt_bw`, a screen) the field's lines go to the
        // screen (`cur.px`, the light) through it and to the woven frame —
        // the set's video outputs, taken before it — from `raw_px`;
        // `scr_frame` is the screen's woven frame.
        let crt = !crt_h.is_empty();
        let mut raw_px = std::mem::take(&mut self.raw_px);
        // ((v0.8.157) G rows per task, `rows4`)
        let row_apl: Vec<[f32; G]> = if crt {
            raw_px.resize(valid.len() * w * 4, 0);
            cur.px
                .par_chunks_mut(G * w * 4)
                .zip(raw_px.par_chunks_mut(G * w * 4))
                .zip(valid.par_chunks(G))
                .map_init(Default::default, |sc, ((dst, raw), rows)| rows4(sc, dst, Some(raw), rows))
                .collect()
        } else {
            cur.px.par_chunks_mut(G * w * 4).zip(valid.par_chunks(G)).map_init(Default::default, |sc, (dst, rows)| rows4(sc, dst, None, rows)).collect()
        };
        let row_apl: Vec<f32> = row_apl.into_iter().flatten().take(valid.len()).collect();
        let src: &[u8] = if crt { &raw_px } else { &cur.px };
        for (r, &i) in last_of_row.iter().enumerate() {
            if i != usize::MAX {
                let k = slot[i];
                self.frame[r * w * 4..(r + 1) * w * 4].copy_from_slice(&src[k * w * 4..(k + 1) * w * 4]);
            }
        }
        if crt {
            if self.scr_frame.len() != self.frame.len() {
                self.scr_frame.clone_from(&self.frame);
            }
            for (r, &i) in last_of_row.iter().enumerate() {
                if i != usize::MAX {
                    let k = slot[i];
                    self.scr_frame[r * w * 4..(r + 1) * w * 4].copy_from_slice(&cur.px[k * w * 4..(k + 1) * w * 4]);
                }
            }
        } else {
            self.scr_frame.clear();
        }
        self.raw_px = raw_px;
        if !row_apl.is_empty() {
            self.status.apl = row_apl.iter().sum::<f32>() / row_apl.len() as f32;
        }
        pm.lap(36, "dec rgb rows");
        self.status.fields += 1;
        // Frame store (`want_pair`): the woven frame (and the VBI lines)
        // as they stand when a frame's second field is complete — both
        // fields of one frame, in their order. A non-interlaced signal
        // (every field the same parity) completes a "frame" every field.
        if self.want_pair {
            let lf = self.status.last_field;
            if lf == 1 || self.pair_last == Some(lf) {
                self.pair_frame.clone_from(&self.frame);
                if self.want_vbi {
                    self.pair_vbi.clone_from(&self.vbi_pass);
                }
            }
            self.pair_last = Some(lf);
        }
        let parity = if odd { 1 } else { 0 };
        // The light each row got in this field: (row, line slot, weight).
        // Lines between rows (analog V: interlace pairing, jitter, an
        // off-standard line rate): a line's light goes to the two rows it
        // lies between (weights 1 − |φ| and |φ|), all lines of the field
        // add up. Otherwise the row's own (last) line, or the nearest line
        // of a gap row.
        if sub {
            for (k, &i) in valid.iter().enumerate() {
                let r = lp[i].row as usize;
                let phi = phis.get(i).copied().unwrap_or(0.0);
                if phi.abs() > 0.04 {
                    cur.c.push((r as u32, k as u32, 1.0 - phi.abs()));
                    let rn = if phi > 0.0 { r + 1 } else { r.wrapping_sub(1) };
                    if rn < hu {
                        cur.c.push((rn as u32, k as u32, phi.abs()));
                    }
                } else {
                    cur.c.push((r as u32, k as u32, 1.0));
                }
            }
        } else {
            for (r, &i) in last_of_row.iter().enumerate() {
                if i != usize::MAX {
                    cur.c.push((r as u32, slot[i] as u32, 1.0));
                }
            }
        }
        // row ages: drawn now -> 0, the others one field older
        if self.row_age.len() != hu {
            self.row_age = vec![0; hu];
        }
        let mut drawn = vec![false; hu];
        for &(r, _, wt) in &cur.c {
            if wt >= 0.04 {
                drawn[r as usize] = true;
            }
        }
        for (r, a) in self.row_age.iter_mut().enumerate() {
            *a = if drawn[r] { 0 } else { a.saturating_add(1) };
        }
        let _ = filled;
        // when the lines were drawn, which line stays on each row
        cur.w = w;
        cur.lt.clear();
        cur.lt.extend(valid.iter().map(|&i| lp[i].t));
        cur.own.clear();
        cur.own.extend(last_of_row.iter().map(|&i| if i == usize::MAX { u32::MAX } else { slot[i] as u32 }));
        cur.lit_t.clear();
        cur.lit_t.resize(hu, f64::NEG_INFINITY);
        cur.lit_w.clear();
        cur.lit_w.resize(hu, 0.0);
        for &(r, k, wt) in &cur.c {
            let r = r as usize;
            cur.lit_w[r] = (cur.lit_w[r] + wt).min(1.0);
            if wt >= 0.04 {
                cur.lit_t[r] = cur.lit_t[r].max(cur.lt[k as usize]);
            }
        }
        self.light_n += 1;
        cur.n = self.light_n;
        (cur.t0, cur.t1, cur.parity, cur.apl) = (v.t, t_end, parity, self.status.apl);
        self.light.push_back(cur);
        let by_time = self.by_time && self.screen;
        if by_time {
            self.pictures_by_time(v.t, t_end);
            // (the slow-motion scope's composite: per set field)
            if self.want_raw && self.fields_raw.len() < 8 {
                let mut raw = vec![0.0f32; std.samples_per_field() as usize];
                self.range(v.t.floor() as i64, &mut raw);
                self.fields_raw.push(raw);
            }
        } else {
            self.scr_next = None;
            if self.fields_out.len() < 8 {
                // ((v0.8.157) `want_pictures`)
                if self.want_pictures {
                    let pic = self.screen_pic(None, false);
                    self.fields_out.push(pic);
                    if self.want_times {
                        self.fields_t.push(v.t);
                    }
                }
                if self.want_raw {
                    let mut raw = vec![0.0f32; std.samples_per_field() as usize];
                    self.range(v.t.floor() as i64, &mut raw);
                    self.fields_raw.push(raw);
                }
            }
        }
        // fields no picture can reach any more leave `light` (per set
        // field: all but the last two; by time: those ending before the
        // next picture's window, at most 8 kept)
        let p2 = 2.0 * std.samples_per_field();
        // (the eye's integral of an off-step picture reaches one set frame
        // further back: 2 field periods + 2 set fields)
        let reach = p2 + 2.0 * self.scr_len.max(0.5 * p2);
        while self.light.len() > 2 && (!by_time || self.light.len() > 8 || self.scr_next.is_some_and(|t| self.light[0].t1 <= t - reach)) {
            self.fold_light();
        }
        pm.lap(38, "dec screen pictures");
        self.drive_out.extend(drive_field);
        true
    }

    /// `by_time`: the screen pictures whose instants this field (retrace
    /// at `t0`, ending at `t1`, stream samples) completes. The picture at T
    /// needs every line drawn before T: this field's (to t1), and the next
    /// field's picture rows start `row_base_half` half-lines after its
    /// retrace (t1), so instants up to there are complete — pictures come
    /// at most one set field late. The instants are exactly one nominal
    /// field period apart (2 per frame: the display's rate). While the
    /// set's fields have the signal's field period (V locked: the last two
    /// within 3 lines of it, together within 2; 4 and 2⅔ to stay in step)
    /// the instant is put 4 lines into the next field's vertical interval:
    /// the picture is the light of this field and the one before, the same
    /// as one per set field. An off-rate V (rolling) leaves the instants
    /// where they are: the pictures take the raster wherever it is at their
    /// time, each row as bright as the eye sees it (`screen_pic` smooth).
    fn pictures_by_time(&mut self, t0: f64, t1: f64) {
        let p = self.std.samples_per_field();
        let line = self.std.spl as f64;
        let len = t1 - t0;
        // (the eye's integral only with two field lengths known to be off:
        // not for the first pictures after a start)
        let known = self.scr_len > 0.0;
        // (in step within 3 lines, out beyond 4: a field length near the
        // limit does not flip the instants between snapped and free)
        let k = if self.scr_step { 4.0 / 3.0 } else { 1.0 };
        let in_step = (len - p).abs() < 3.0 * k * line && (self.scr_len - p).abs() < 3.0 * k * line && (len + self.scr_len - 2.0 * p).abs() < 2.0 * k * line;
        self.scr_step = in_step;
        self.scr_len = len;
        let ready = t1 + (self.std.row_base_half - 1.5) * 0.5 * line;
        let mut t = match self.scr_next {
            Some(t) if !in_step => t,
            _ => t1 + 4.0 * line,
        };
        // Pictures never go back in time: entering the step, the snapped
        // instant can lie before the last free one (that one up to
        // ~(row_base_half − 1.5) / 2 lines after the previous field's end);
        // then this field's picture is skipped and the next one snaps.
        // (Before v0.8.98 the next picture could be ~15 lines older.)
        if let Some(l) = self.scr_last {
            if t <= l + 0.5 * p {
                t = if in_step { t + p } else { l + p };
            }
        }
        // (far behind — no field closed for a long time: the last few)
        if t < ready - 4.0 * p {
            t += (((ready - t) / p).floor() - 3.0) * p;
        }
        while t <= ready {
            // ((v0.8.157) `want_pictures`)
            if self.want_pictures && self.fields_out.len() < 8 {
                let pic = self.screen_pic(Some(t), !in_step && known);
                self.fields_out.push(pic);
                if self.want_times {
                    self.fields_t.push(t);
                }
            }
            self.scr_last = Some(t);
            t += p;
        }
        self.scr_next = Some(t);
    }

    /// The oldest field leaves `light`: the lines staying on its rows go on
    /// the screen's base (what rows no newer field reached show).
    fn fold_light(&mut self) {
        let Some(f) = self.light.pop_front() else { return };
        let (w, h) = (self.std.width, self.std.height);
        if self.screen && f.w == w && f.own.len() == h {
            if self.scr_base.len() != w * h * 4 || self.scr_base_t.len() != h || self.scr_base_w.len() != h {
                self.scr_base = vec![0; w * h * 4];
                self.scr_base_t = vec![f64::NEG_INFINITY; h];
                self.scr_base_w = vec![0.0; h];
            }
            for (r, &k) in f.own.iter().enumerate() {
                if k != u32::MAX {
                    let k = k as usize;
                    self.scr_base[r * w * 4..(r + 1) * w * 4].copy_from_slice(&f.px[k * w * 4..(k + 1) * w * 4]);
                }
                if let Some(&t) = f.lit_t.get(r).filter(|&&t| t > f64::NEG_INFINITY) {
                    self.scr_base_t[r] = t;
                    self.scr_base_w[r] = f.lit_w[r];
                }
            }
        }
        if self.light_spare.len() < 2 {
            self.light_spare.push(f);
        }
    }

    /// One screen picture: (RGBA, row parity of its newest field's lines,
    /// that field's APL, row ages — see `ScreenPic`). `at` None: after the newest field, from the light
    /// of the newest two fields (one picture per set field). Some(T): at
    /// stream sample T, from the lines drawn in the two nominal field
    /// periods before T (`by_time`). `smooth` (by time, the set's fields
    /// not in step with the signal's: a rolling or off-rate V): each row's
    /// brightness is the eye's time integral, see below.
    fn screen_pic(&self, at: Option<f64>, smooth: bool) -> ScreenPic {
        let std = &self.std;
        let (w, hu) = (std.width, std.height);
        let sub = self.cfg.analog && self.cfg.sub_line;
        let nf = self.light.len();
        let p2 = 2.0 * std.samples_per_field();
        // the window [a, b) (stream samples) and the fields taking part
        let (a, b, first) = match at {
            None => (f64::NEG_INFINITY, f64::INFINITY, nf.saturating_sub(2)),
            Some(t) => (t - p2, t, 0),
        };
        // The screen over two fields (one frame): a row shows the light of
        // every line that fell on it there. A normal interlace lights each
        // row once per frame (the row's own line); paired lines (pairing, a
        // 240p signal: both fields on the same rows) light their rows twice
        // and the rows between not at all: the average brightness is
        // unchanged, the line structure shows (before v0.8.93 only the last
        // line was kept: the screen went half as bright). Per row only the
        // newest two fields whose beam passed over it before the instant
        // count (one frame of the raster): a V faster than the signal
        // scans a row a third time within two field periods — the same
        // scan position redrawn, which replaces the oldest pass instead of
        // adding light (a bright band, also where the passes' lines fall
        // between rows). A field passed the rows from its first to its
        // latest line before the instant.
        let pass: Vec<Option<(u32, u32)>> = self
            .light
            .iter()
            .map(|f| {
                let (mut lo, mut hi) = (u32::MAX, 0u32);
                if f.w == w {
                    for &(r, k, _) in &f.c {
                        if (r as usize) < hu && f.lt[k as usize] < b {
                            lo = lo.min(r);
                            hi = hi.max(r);
                        }
                    }
                }
                (lo <= hi).then_some((lo, hi))
            })
            .collect();
        // per row: the oldest field number taken (the second newest pass;
        // 0 = any, fewer passes known)
        let thr: Vec<u64> = (0..hu as u32)
            .map(|r| {
                let mut it = (first..nf).rev().filter(|&fi| pass[fi].is_some_and(|(lo, hi)| lo <= r && r <= hi));
                it.next().and(it.next()).map_or(0, |fi| self.light[fi].n)
            })
            .collect();
        // (taken contributions: (row, field index, line slot, weight); the
        // newest field contributing to each row)
        let mut kmax = vec![0u64; hu];
        let mut cs: Vec<(u32, u32, u32, f32)> = Vec::new();
        for fi in (first..nf).rev() {
            let f = &self.light[fi];
            if f.w != w {
                continue; // (another picture size)
            }
            for &(r, k, wt) in &f.c {
                let ru = r as usize;
                if ru >= hu || f.n < thr[ru] {
                    continue;
                }
                if at.is_some() {
                    let t = f.lt[k as usize];
                    if t < a || t >= b {
                        continue;
                    }
                }
                kmax[ru] = kmax[ru].max(f.n);
                cs.push((r, fi as u32, k, wt));
            }
        }
        // grouped by row (flat): (field index, line slot, weight)
        let mut start = vec![0u32; hu + 1];
        let mut lit = vec![false; hu];
        for &(r, _, _, wt) in &cs {
            start[r as usize + 1] += 1;
            lit[r as usize] |= wt >= 0.04;
        }
        for r in 0..hu {
            start[r + 1] += start[r];
        }
        let mut fill = start.clone();
        let mut flat = vec![(0u32, 0u32, 0f32); cs.len()];
        for &(r, fi, k, wt) in &cs {
            flat[fill[r as usize] as usize] = (fi, k, wt);
            fill[r as usize] += 1;
        }
        // Rolling / off-rate V (`smooth`): what the eye sees. A row's
        // passes come once per set field (P_v ≠ P), so a box of two field
        // periods holds one, two or three of them by where the instant
        // falls — pictures alternating ~1× / ~1.4× with half-bright bands
        // travelling (before v0.8.98; a camera's 1/30 s exposure sees
        // that, the eye does not). The eye integrates the light smoothly:
        // each line counts with g(τ) = |[t, t + D) ∩ [T − 2P, T)| / D, the
        // two-period box smoothed over D = the set's frame (2 P_v; τ =
        // T − t). Its sum over passes repeating every D (one parity) or
        // every P_v (lines between rows: every field) is exactly 2P / D =
        // P / P_v for any instant: an even raster whose brightness follows
        // the scan rate (a slow V dims), the same as the box when locked.
        // A V faster than the signal counts as locked (entry 115: no
        // brighter; its third pass replaces the oldest). The detail stays
        // the box's newest passes; only their brightness is the integral's
        // (sg / the box's own sum per row).
        let mut sg = vec![0f32; if smooth { hu } else { 0 }];
        let mut gs: Vec<(u32, u32, u32, f32)> = Vec::new();
        if smooth {
            for (fi, f) in self.light.iter().enumerate() {
                if f.w != w {
                    continue;
                }
                // (D: this field and the one before — a V near its pull-in
                // edge alternates long and short fields; a row's same-parity
                // passes are one such pair apart)
                let pv = (f.t1 - f.t0).max(1.0);
                let d = match fi.checked_sub(1).map(|i| &self.light[i]) {
                    Some(q) if (q.t1 - f.t0).abs() < 1.0 => pv + (q.t1 - q.t0).max(1.0),
                    _ => 2.0 * pv,
                };
                let rho = (pv / (0.5 * p2)).min(1.0) as f32;
                for &(r, k, wt) in &f.c {
                    let tau = b - f.lt[k as usize];
                    if (r as usize) >= hu || tau <= 0.0 {
                        continue;
                    }
                    let g = ((tau.min(d) - (tau - p2).max(0.0)).max(0.0) / d) as f32;
                    if g > 0.0 {
                        sg[r as usize] += wt * g * rho;
                        gs.push((r, fi as u32, k, wt * g * rho));
                    }
                }
            }
            for &(r, _, _, x) in &gs {
                lit[r as usize] |= x >= 0.02;
            }
        }
        // (rows with no box content: the integral's lines themselves)
        let mut gstart = vec![0u32; if smooth { hu + 1 } else { 0 }];
        let mut gflat = vec![(0u32, 0u32, 0f32); gs.len()];
        if smooth {
            for &(r, _, _, _) in &gs {
                gstart[r as usize + 1] += 1;
            }
            for r in 0..hu {
                gstart[r + 1] += gstart[r];
            }
            let mut gfill = gstart.clone();
            for &(r, fi, k, x) in &gs {
                gflat[gfill[r as usize] as usize] = (fi, k, x);
                gfill[r as usize] += 1;
            }
        }
        // Light above full white (a row lit twice — paired lines, 240p —
        // at more than half white) is not clipped: it spreads half to each
        // neighbour row, as the beam's spot (wider than a row) spreads it,
        // so the mean brightness stays (before v0.8.98 a white 240p picture
        // came out at half brightness: rows 255 and 0, the excess lost).
        let mut ovf: Vec<u16> = Vec::new();
        // A row no line lit in the window (by time): the last line drawn on
        // it before T; when one of its newest two passes last lit it before
        // T (0H; its light fades from then — a row those passes went over
        // without lighting, lines between rows, stays dark) and how much
        // light it got then
        let base_ok = self.scr_base.len() == w * hu * 4 && self.scr_base_t.len() == hu && self.scr_base_w.len() == hu;
        let before = |r: usize, t: f64| -> Option<&[u8]> {
            for f in self.light.iter().rev() {
                if f.w != w || f.own.len() != hu {
                    continue;
                }
                let k = f.own[r];
                if k != u32::MAX && f.lt[k as usize] < t {
                    let k = k as usize;
                    return Some(&f.px[k * w * 4..(k + 1) * w * 4]);
                }
            }
            base_ok.then(|| &self.scr_base[r * w * 4..(r + 1) * w * 4])
        };
        let lit_before = |r: usize, t: f64| -> (f64, f32) {
            for f in self.light.iter().rev().filter(|f| f.n >= thr[r]) {
                if f.w == w && f.lit_t.len() == hu && f.lit_t[r] < t && f.lit_t[r] > f64::NEG_INFINITY {
                    return (f.lit_t[r], f.lit_w[r]);
                }
            }
            if base_ok && thr[r] == 0 {
                (self.scr_base_t[r], self.scr_base_w[r])
            } else {
                (f64::NEG_INFINITY, 0.0)
            }
        };
        // (per set field the woven frame holds those rows already — the
        // screen's, through the CRT driver, when it has one)
        let mut snap = match at {
            None if self.scr_frame.len() == self.frame.len() => self.scr_frame.clone(),
            None => self.frame.clone(),
            Some(_) => vec![0u8; w * hu * 4],
        };
        let src = |&(fi, k, _): &(u32, u32, f32)| -> &[u8] {
            let f = &self.light[fi as usize];
            &f.px[k as usize * w * 4..(k as usize + 1) * w * 4]
        };
        // (RGBA, all four summed: a plain stride the compiler vectorises)
        let mut acc = vec![0u32; w * 4];
        let mut keep: Vec<(u32, u32, f32)> = Vec::new();
        // Row ages (field periods before the instant; per set field: before
        // the newest field's end), for a beam-scan display (`ScreenPic`):
        // when the row last changed — the newest line that lit it (its 0H)
        // or, by time, a line leaving the window (2 field periods after it
        // was drawn: a rolling V's rows have 2–3 passes in the window, and
        // the oldest one leaving changes the row's light without a new line
        // on it). A row nothing lit in the window: 2.
        let p1 = std.samples_per_field();
        let t_ref = match at {
            Some(t) => t,
            None => self.light.back().map_or(0.0, |f| f.t1),
        };
        let mut t_out = vec![f64::NEG_INFINITY; hu];
        if at.is_some() {
            for f in self.light.iter().filter(|f| f.w == w) {
                for &(r, k, wt) in &f.c {
                    let t = f.lt[k as usize];
                    if (r as usize) < hu && wt >= 0.04 && t < a && t > t_out[r as usize] {
                        t_out[r as usize] = t;
                    }
                }
            }
        }
        let mut age = vec![2.0f32; hu];
        for (r, row) in snap.chunks_exact_mut(w * 4).enumerate() {
            let cs0 = &flat[start[r] as usize..start[r + 1] as usize];
            let t_new = cs0.iter().filter(|x| x.2 >= 0.04).map(|x| self.light[x.0 as usize].lt[x.1 as usize]).fold(f64::NEG_INFINITY, f64::max);
            if t_new > f64::NEG_INFINITY {
                age[r] = ((t_ref - t_new.max(t_out[r] + p2)) / p1).clamp(0.0, 2.0) as f32;
            }
            // (smooth: the row's brightness from the integral; scale on the
            // box's own sum, or the integral's lines where the box has none)
            let (cs0, scale) = if smooth {
                let sb: f32 = cs0.iter().map(|x| x.2).sum();
                if sb >= 0.04 {
                    (cs0, sg[r] / sb)
                } else {
                    (&gflat[gstart[r] as usize..gstart[r + 1] as usize], 1.0)
                }
            } else {
                (cs0, 1.0)
            };
            if cs0.is_empty() {
                if at.is_some() {
                    if let Some(s) = before(r, b) {
                        row.copy_from_slice(s);
                    }
                }
                continue;
            }
            // Without lines between rows, a row lit by both fields whose
            // neighbours are lit too is an off-rate line meeting the other
            // field's (a ~1 % raster slips a row every ~100): the latest
            // line, no bright row.
            let newest = |x: &(u32, u32, f32)| self.light[x.0 as usize].n == kmax[r];
            let (cs, scale): (&[(u32, u32, f32)], f32) = if !sub && cs0.iter().any(newest) && !cs0.iter().all(newest) && r > 0 && r + 1 < hu && lit[r - 1] && lit[r + 1] {
                keep.clear();
                keep.extend(cs0.iter().filter(|x| newest(x)));
                (&keep, scale.min(1.0))
            } else {
                (cs0, scale)
            };
            if cs.len() == 1 && cs[0].2 == 1.0 && scale == 1.0 {
                row.copy_from_slice(src(&cs[0]));
                continue;
            }
            acc.fill(0);
            let mut wsum = 0u32;
            for x in cs.iter() {
                let wi = (x.2 * scale * 256.0) as u32;
                wsum += wi;
                for (a, &p) in acc.iter_mut().zip(src(x)) {
                    *a += p as u32 * wi;
                }
            }
            for (px, &a) in row.iter_mut().zip(acc.iter()) {
                *px = (a >> 8).min(255) as u8;
            }
            for px in row.chunks_exact_mut(4) {
                px[3] = 255;
            }
            // (weights summing to at most 1: no colour above white)
            if wsum > 256 && acc.chunks_exact(4).any(|a| a[0].max(a[1]).max(a[2]) > 255 << 8) {
                if ovf.is_empty() {
                    ovf = vec![0; w * hu * 4];
                }
                for (i, (o, a)) in ovf[r * w * 4..(r + 1) * w * 4].iter_mut().zip(acc.iter()).enumerate() {
                    if i % 4 != 3 {
                        *o = ((a >> 8).saturating_sub(255)).min(u16::MAX as u32) as u16;
                    }
                }
            }
        }
        if self.screen {
            // rows no line lit fade with the phosphor time constant; a
            // normal interlaced picture never has any. Per set field: rows
            // older than a frame (2 fields), by their age in fields. By
            // time: by the time from the last line that lit the row to the
            // window's start (its afterglow in the window; continuous across
            // the window's edge), times the light it got then
            let tf = 1.0 / std.field_rate;
            let tau = (self.params.get("persist_ms") as f64 * 1e-3).max(1e-4);
            for (r, row) in snap.chunks_exact_mut(w * 4).enumerate() {
                if lit[r] {
                    continue;
                }
                let g = match at {
                    None => {
                        let age = self.row_age.get(r).copied().unwrap_or(0);
                        if age < 2 {
                            continue;
                        }
                        (-((age - 1) as f64) * tf / tau).exp()
                    }
                    Some(_) => {
                        let (t, lw) = lit_before(r, b);
                        lw as f64 * (-((a - t) / std.fs).max(0.0) / tau).exp()
                    }
                };
                let gi = (g * 256.0) as u32;
                if gi >= 256 {
                    continue;
                }
                for px in row.chunks_exact_mut(4) {
                    for c in &mut px[..3] {
                        *c = ((*c as u32 * gi) >> 8) as u8;
                    }
                }
            }
        }
        // (the excess above white onto the neighbour rows, after their own
        // fade: it is this window's light)
        if !ovf.is_empty() {
            for r in 0..hu {
                for (x, &e) in ovf[r * w * 4..(r + 1) * w * 4].iter().enumerate() {
                    if e == 0 {
                        continue;
                    }
                    for rn in [r.wrapping_sub(1), r + 1] {
                        if rn < hu {
                            let v = &mut snap[rn * w * 4 + x];
                            *v = (*v as u32 + (e as u32).div_ceil(2)).min(255) as u8;
                        }
                    }
                }
            }
        }
        // the newest field with a line before the picture's instant
        let last = match at {
            None => self.light.back(),
            Some(t) => self.light.iter().rev().find(|f| f.w == w && f.lt.first().is_some_and(|&l| l < t)).or(self.light.back()),
        };
        let (parity, apl) = last.map_or((0, self.status.apl), |f| (f.parity, f.apl));
        (snap, parity, apl, age)
    }

    /// Sequential per-line pass: clamp level, burst, burst PLL, ACC, colour
    /// killer, PAL ident, SECAM line ident. `sel`: the picture lines (0H,
    /// row, sync in coincidence); `all`: every line of the timebase in
    /// order (0H, is it in `sel`, sync in coincidence).
    fn line_params(&mut self, sel: &[(f64, i64, bool)], all: &[(f64, bool, bool)], nomb: &[f32], drift: f64) -> Vec<LineParams> {
        let std = self.std.clone();
        let c = self.cfg;
        let fs = std.fs;
        let a_nom = std.burst_amp as f64;
        let mut out = Vec::with_capacity(sel.len());
        let mut amp_sum = 0.0;
        let mut nb = 0usize;
        // the burst's vector average over the field against the oscillator
        // (status: its magnitude and phase) and the picture lines decoded
        // in colour (fast killer: status)
        let (mut vs_i, mut vs_q) = (0.0f64, 0.0f64);
        let mut n_col = 0usize;
        self.status.no_burst = false;
        self.status.burst_phase = 0.0;
        if matches!(self.input, Input::Component | Input::Rgb) {
            // colour-difference / RGB interfaces: no subcarrier, no burst
            // (whether colour is present: close_field, from the decoded lines)
            self.status.burst_amp = 0.0;
            self.status.no_burst = true;
            return sel
                .iter()
                .map(|&(t, row, _)| LineParams::new(t, row, 0.0, 1.0, 1.0, self.clamp_level(t), None))
                .collect();
        }
        if std.color == ColorSystem::Secam && matches!(self.input, Input::Composite | Input::SVideo) {
            return self.line_params_secam(sel, all, nomb);
        }
        let ntsc = std.color == ColorSystem::Ntsc;
        let fsc_spl = fs / std.fsc;
        // Burst gate (keyed by the line timebase, on every line): a whole
        // number of subcarrier cycles from 1.5 cycles after the burst start
        // (its rise and fall left out), so DC — blanking or sync on a line
        // without burst, a gate sliding over the picture — gives no output.
        let bs_t = std.burst_start + 1.5 / std.fsc;
        let bn = (((std.burst_cycles - 2.5).floor().max(1.0) * fsc_spl).round() as usize).min(self.base_s.len());
        // (one subcarrier cycle, in samples: the envelope detector's step)
        let cyc_n = fsc_spl.round().max(2.0) as usize;
        let env_det = c.acc_det != 0;
        // per-line filter coefficients (one line = 1 / fH)
        let spl = std.spl as f64;
        let lt = spl / fs;
        let a_acc = 1.0 - (-lt / c.acc_tau).exp();
        let a_att = 1.0 - (-lt / c.acc_attack).exp();
        let a_kill = 1.0 - (-lt / c.killer_tau).exp();
        let a_id = 1.0 - (-lt / c.pal_id_tau).exp();
        // (the APC's swing detector: 3 lines)
        let a_ff = 1.0 - (-1.0f64 / 3.0).exp();
        // the averaging ACC detectors also average the keyed lines without
        // burst (V sync, PAL Bruch blanking): the set is aligned on a
        // standard signal, so their nominal reading is what the same filter
        // reads there over the picture lines — `acc_r` runs the filter on
        // the standard's burst pattern (`nomb`) on the lines keyed here
        // (coincidence keying skips the V-sync lines; a fast ACC reads the
        // full burst on picture lines), `acc_cal` its mean over the last
        // field's picture lines (a fixed alignment: the ACC ripples through
        // the V interval as on a real set)
        let acc_cal = self.trk.acc_cal.unwrap_or(self.burst_share);
        let (mut cal_s, mut cal_n) = (0.0f64, 0usize);
        // the killer and the status read the burst on its own axis, in
        // fractions of the nominal burst (PAL: ±45° off −U, so its
        // line-alternating V component, the ident, is cos 45°)
        let axis = if ntsc { 1.0 } else { std::f64::consts::SQRT_2 };
        // (× the line's own AGC gain, below: the sync AGC sits in the
        // composite path ahead of the Y/C separation, so the burst and the
        // chroma pass it — the ACC reads the burst after it and the
        // demodulated chroma gets the same gain, `decode_line`. S-Video: the
        // AGC detects the sync on the Y wire and acts on Y; C reaches the
        // chroma decoder on its own wire and its ACC alone sets its level.
        // Before v0.8.98 the ACC read the burst × the AGC gain but the
        // chroma was never multiplied by it: colour ×G with the AGC on at
        // a gain G of the signal, S-Video Y at 0.5 halved the colour)
        let gk0 = 1.0 / a_nom;
        let agc_c = self.input != Input::SVideo;
        // VIR loop (only while a VIR line is being received)
        let vir = c.vir && self.trk.vir_miss.is_some();
        let (vir_rot, vir_g) = if vir { (self.trk.vir_rot, self.trk.vir_g) } else { (0.0, 1.0) };
        // (VIR in control without *preference*: the hue knob is out of the
        // loop, as the colour knob — before v0.8.98 it stayed in the
        // rotation and the loop had to take it out within its ±45° range:
        // hue 90 → +45°, 180 → +135°)
        let rot = (if vir && !c.vir_pref { 0.0 } else { c.hue }) + drift + vir_rot;
        self.osc_log.clear();
        let mut pic = sel.iter();
        for (li, &(t, in_sel, coin)) in all.iter().enumerate() {
            let clamp = self.clamp_level(t);
            let gk = if agc_c { gk0 * self.agc_at(t) as f64 } else { gk0 };
            let n0 = (t + bs_t * fs).round() as i64;
            // Is the gate keyed on this line? (`burst_key` 1: only with the
            // sync in coincidence.) Not keyed: the phase detector and the
            // ACC detector get no burst key and hold (no charge on their
            // filters), the killer sees no burst.
            let keyed = !(c.burst_coin && !coin);
            // the burst against the nominal subcarrier (synchronous detector)
            let (s0, c0) = (2.0 * PI * self.lo_phase(n0)).sin_cos();
            let (mut bu, mut bv) = (0.0f64, 0.0f64);
            // (phase-blind ACC detectors: the burst's envelope, cycle by
            // cycle — a rectifier does not care about the phase, so a burst
            // partly phase-inverted (colorstripe) reads at full amplitude)
            let (mut env, mut cu, mut cv, mut cn) = (0.0f64, 0.0f64, 0.0f64, 0usize);
            for j in (0..bn).take_while(|_| keyed) {
                let k = (n0 + j as i64).max(0) as u64;
                // S-Video: the burst is on the chroma wire (no DC there)
                let x = if self.input == Input::SVideo { self.at_aux(0, k) as f64 } else { (self.at(k) - clamp) as f64 };
                let (sb, cb) = (self.base_s[j] as f64, self.base_c[j] as f64);
                let (du, dv) = (x * (s0 * cb + c0 * sb), x * (c0 * cb - s0 * sb));
                bu += du;
                bv += dv;
                if env_det {
                    (cu, cv, cn) = (cu + du, cv + dv, cn + 1);
                    if cn == cyc_n {
                        env += cu.hypot(cv) * 2.0 / cn as f64;
                        (cu, cv, cn) = (0.0, 0.0, 0);
                    }
                }
            }
            bu *= 2.0 / bn as f64;
            bv *= 2.0 / bn as f64;
            let env = env / (bn / cyc_n).max(1) as f64;
            // (a non-finite burst — inf in the signal — must not latch the
            // loop: it would stay NaN for ever)
            if !(bu.is_finite() && bv.is_finite()) {
                (bu, bv) = (0.0, 0.0);
            }
            // PAL V-switch: a flip-flop toggled by every line's flyback. The
            // ident reading the wrong sign DISABLEs it (US4133002): held,
            // and while it is held the ident detector samples every burst —
            // both swings — so the ident capacitor charges toward their mean,
            // the neutral level (below); at the level it is released, in the
            // right phase "with a fifty percent likelihood", and a wrong one
            // repeats the cycle. The level is of the ident after the ACC
            // amplifier (the ident detector, as the APC, is fed with the
            // regulated burst): a weak burst within the ACC range re-phases
            // too. Before v0.8.98 the held flip-flop's ident read −sin of the
            // static phase error (a crystal error of 4.5–6.5° held it below
            // the level for ever: V-switch frozen, colour killed), and the
            // level was 5 % of the nominal burst whatever the ACC (a 5 %
            // burst never re-phased).
            let held = !ntsc && self.pal_id * self.acc < -PAL_ID_FLIP;
            if !ntsc && !held {
                self.pal_sw = -self.pal_sw;
            }
            let sw = if ntsc { 1.0 } else { self.pal_sw as f64 };
            // the colour oscillator at the burst: free-running (crystal
            // error) plus the loop's frequency correction since the last one
            let w = c.xtal_w + self.pll_w;
            let ph = wrap_pi(self.pll_ph + w * (n0 as f64 - self.pll_n));
            // the burst against it: in phase with the expected −U axis (bi)
            // and in quadrature (bq = A sin(phase error))
            let (sp, cp) = ph.sin_cos();
            let (bi, bq) = (-(bu * cp + bv * sp), -(bv * cp - bu * sp));
            let mag = (bu * bu + bv * bv).sqrt();
            // the APC detector's output (in-phase part for the synchronous
            // ACC and the status, quadrature for the loop). NTSC: the burst
            // against −U. PAL: the burst swings ±45° line by line and a real
            // set's loop filter averages the swing (US4133002). While the
            // ident confirms the flip-flop (`pal_id · acc` over the level)
            // the detector's reference is switched ±45° with it (v0.8.93:
            // the averaging loop's mean, with the swing's own SNR — the
            // plain burst's quadrature is cos 45° of it); the burst's own
            // swing (`pal_ff`, ~3 lines) reading the wrong sign switches it
            // the other way at once (v0.8.98: a break in the line sequence — a
            // delay step, a tape's field break — showed the loop the burst
            // ±90° alternating until the slow ident re-phased the
            // flip-flop: dragged > 90° off, the synchronous ACC reading ~0,
            // +26 % colour). Unconfirmed (start, a held flip-flop, ident
            // decayed): the plain detector output averaged over this and
            // the previous keyed line (the line-pair mean of +45° and −45°
            // is −U at cos 45°, whatever the flip-flop does: no swing
            // ripple, no false lock 90° off); a line with no keyed line
            // with a similar burst before it charges the pair but does not
            // step the loop. (A plain per-line detector let the swing step
            // the oscillator toward each line's own burst: an fH/2 ripple,
            // +2° at gain 0.1, +9° and +28 % saturation at 0.5, that the
            // PAL delay line does not cancel.)
            let pal_sw_ref = !ntsc && self.pal_id * self.acc > PAL_ID_FLIP;
            let (pi, pq, pmag, apc_on) = if ntsc {
                (bi, bq, mag, true)
            } else {
                let r2 = std::f64::consts::SQRT_2;
                // (a pair needs two adjacent keyed lines with a burst of
                // about the same size: at the edge of a burst-less stretch
                // the one line's swing would step the loop and charge its
                // integrator — 28° drift over 140 burst-less lines)
                let pair = self.pal_apc.filter(|q| {
                    keyed && (n0 as f64 - q.0 - spl).abs() < 0.25 * spl && (mag - q.3).abs() <= 0.5 * mag.max(q.3)
                });
                if keyed {
                    self.pal_apc = Some((n0 as f64, bi, bq, mag));
                }
                // the burst's own swing: from the previous line to this one
                // the burst turns by −s·90° (s = this line's swing, +1 where
                // the flip-flop expects +1): the cross product of the pair,
                // against the flip-flop, regulated (≈ +1 in phase, −1 out of
                // phase; it does not depend on the oscillator — an unheld
                // one's beat — nor on the slow ident's memory), low-passed
                // over ~3 lines: reading the wrong sign, the reference takes
                // the other swing at once. (Noise alone on burst-less lines
                // moves it at random; there the reference's sign does not
                // matter.)
                if keyed {
                    let x = pair.map_or(0.0, |q| -(q.1 * bq - q.2 * bi) * sw * (gk * self.acc).powi(2));
                    self.pal_ff += a_ff * (x.clamp(-1.5, 1.5) - self.pal_ff);
                }
                let wrong = self.pal_ff < -PAL_FF_WRONG;
                let s = if wrong { -sw } else { sw };
                // (the other swing only with the oscillator within 90° of
                // the burst — the line pair's in-phase part positive —
                // beyond it the line pair: a flip-flop the ident re-phased
                // wrongly while an unheld oscillator beats is not given the
                // full swing torque, its beat stays even and the ident
                // averages to ~0, entry 55; a phase step with the break is
                // pulled in by the pair, then switched)
                let fwd = pair.is_some_and(|q| bi + q.1 > 0.0);
                if pal_sw_ref && !(wrong && !fwd) {
                    let h = std::f64::consts::FRAC_1_SQRT_2;
                    (h * (bi - s * bq), h * (bq + s * bi), mag, true)
                } else {
                    match pair {
                        Some((_, i0, q0, m0)) => (r2 * 0.5 * (bi + i0), r2 * 0.5 * (bq + q0), 0.5 * (mag + m0), true),
                        // (the −U and V parts of one line's burst are cos 45° of it)
                        None => (r2 * bi, r2 * bq, mag, false),
                    }
                }
            };
            // phase detector: a multiplier fed with the burst after the ACC
            // amplifier (≈ sin of the error for a regulated burst; weaker
            // below the ACC range; it saturates); plus its small phase
            // imbalance (≈ 0.1°: a burst exactly 180° off — a source's phase
            // step — does not sit on the detector's unstable null for ever),
            // which is a share of the burst: no burst, no output (it was a
            // fixed DC: integrated on burst-less lines, the oscillator ran
            // off — −4° … −20° over 140 lines without burst)
            let pd = ((pq + PD_OFFSET * pmag) * gk * self.acc).clamp(-PD_MAX, PD_MAX);
            // lag-lead loop (`apc_coeffs`): the capacitor W (rad per line)
            // charges toward G·pd, the R2 drop steps the phase by
            // kp·(pd − W/G); the VCO limited to its hold range (the step is
            // a frequency excursion of the same VCO over the line)
            if keyed && apc_on {
                let hold = c.apc_hold;
                let wl = self.pll_w * spl;
                let step = (c.apc_kp * (pd - wl / c.apc_g)).clamp((-hold - self.pll_w) * spl, (hold - self.pll_w) * spl);
                self.pll_ph = wrap_pi(ph + step);
                self.pll_n = n0 as f64;
                self.pll_w = ((wl * (1.0 - c.apc_eps) + c.apc_ki * pd) / spl).clamp(-hold, hold);
            }
            let w = c.xtal_w + self.pll_w;
            // the line's reference at its 0H
            let ph_t = wrap_pi(self.pll_ph + w * (t - self.pll_n));
            self.osc_log.push((t, ph_t, w));
            // PAL ident: the burst's V component synchronous with the
            // flip-flop (a detector of its own on the V axis), low-passed;
            // its level is the PAL killer's input. Held flip-flop: the
            // detector samples both swings, their mean is the neutral level.
            // NTSC killer: the burst in phase with the oscillator.
            let mut kd = bi * gk;
            if !ntsc {
                let idv = if held { 0.0 } else { -bq * gk * axis * sw };
                if keyed {
                    self.pal_id += a_id * (idv - self.pal_id);
                }
                kd = idv;
            }
            // ACC detector (fraction of the nominal burst): synchronous on the
            // burst axis (noise averages out; a partly inverted burst —
            // colorstripe — reads low: the colour rises, as US7545937
            // describes for synchronous ACC loops), or phase-blind average /
            // peak of the burst envelope (noise reads as burst; colorstripe
            // does not move it)
            let magk = env * gk;
            let a_acc = if keyed { a_acc } else { 0.0 };
            let a_att = if keyed { a_att } else { 0.0 };
            let nom = nomb.get(li).copied().unwrap_or(1.0) as f64;
            let r = self.trk.acc_r.get_or_insert(acc_cal);
            *r += a_acc * (nom - *r);
            let det = match c.acc_det {
                0 => {
                    let d = self.trk.acc_d.get_or_insert(acc_cal);
                    *d += a_acc * (pi * gk - *d);
                    *d / acc_cal
                }
                m => {
                    let d = self.trk.acc_d.get_or_insert(acc_cal);
                    let a = if m == 2 && magk > *d { a_att } else { a_acc };
                    *d += a * (magk - *d);
                    if m == 1 { *d / acc_cal } else { *d }
                }
            };
            let g = 1.0 / det.max(1e-6);
            let g = if c.acc_strength < 1.0 { g.powf(c.acc_strength) } else { g };
            self.acc = if g.is_finite() { g.clamp(1.0 / c.acc_max, c.acc_max) } else { c.acc_max };
            // fast colour killer: per line, its own filter and hysteresis.
            // Its level is aligned on a standard signal, as the averaging ACC
            // (entry 39): the reading over the same filter run on the
            // standard's burst pattern (`nom`) on the keyed lines, so the 9
            // burst-less lines of every V interval (a dip to ×0.75 at 2 ms)
            // do not take the hysteresis away (before v0.8.98 a burst held
            // at 0.09–0.11 went off and came back only at 0.115: ≈ 0.5 dB
            // instead of 3). (A picture line not keyed — no coincidence —
            // reads no burst where the standard has one: colour goes off.)
            let mut line_on = true;
            if c.killer_fast {
                let f = self.trk.killer_f.get_or_insert(kd);
                *f += a_kill * (kd - *f);
                let f = if f.is_finite() { *f } else { 0.0 };
                let r = self.trk.killer_r.get_or_insert(1.0);
                *r += a_kill * (nom - *r);
                let f = f / r.max(0.05);
                self.trk.killer_on = if self.trk.killer_on { f > c.killer_thr / c.killer_h } else { f > c.killer_thr * c.killer_h };
                line_on = !c.killer || self.trk.killer_on;
            }
            if !in_sel {
                continue;
            }
            let Some(&(_, row, _)) = pic.next() else { continue };
            if row >= 0 {
                amp_sum += kd;
                nb += 1;
                vs_i += pi * gk;
                vs_q += pq * gk;
                n_col += line_on as usize;
                cal_s += self.trk.acc_r.unwrap_or(acc_cal);
                cal_n += 1;
            }
            let acc = if vir { self.acc * vir_g } else { self.acc };
            let mut l = LineParams::new(t, row, rot, sw as f32, if line_on { acc as f32 } else { 0.0 }, clamp, None);
            (l.ph, l.dw) = (ph_t, w);
            out.push(l);
        }
        if cal_n > 0 {
            self.trk.acc_cal = Some((cal_s / cal_n as f64).max(0.05));
        }
        let nbf = nb.max(1) as f64;
        let mean = amp_sum / nbf;
        // per-field killer: threshold with hysteresis, switching only after
        // `killer_delay` fields that all want the other state
        let state = if c.killer_fast {
            self.trk.killer_on
        } else {
            let k = &mut self.trk;
            let want = if k.killer_on { mean > c.killer_thr / c.killer_h } else { mean > c.killer_thr * c.killer_h };
            if want != k.killer_on {
                k.killer_cnt += 1;
                if k.killer_cnt > c.killer_delay {
                    k.killer_on = want;
                    k.killer_cnt = 0;
                }
            } else {
                k.killer_cnt = 0;
            }
            k.killer_on
        };
        // status: the burst's magnitude (vector average: noise and an
        // unheld oscillator's beat average out) and its phase against the
        // oscillator's reference (0 = locked in phase); colour on when any
        // picture line is decoded in colour, and the share of those lines
        // (fast killer: colour in bands; before, the last line's state)
        let (mi, mq) = (vs_i / nbf, vs_q / nbf);
        self.status.burst_amp = ((mi * mi + mq * mq).sqrt() * a_nom) as f32;
        self.status.burst_phase = if mi == 0.0 && mq == 0.0 { 0.0 } else { mq.atan2(mi).to_degrees() as f32 };
        let share = if !c.killer {
            1.0
        } else if c.killer_fast {
            n_col as f32 / nb.max(1) as f32
        } else if state {
            1.0
        } else {
            0.0
        };
        self.status.color_share = share;
        self.status.color_on = share > 0.0;
        if !c.killer_fast && c.killer && !state {
            out.iter_mut().for_each(|l| l.acc = 0.0);
        }
        out
    }

    /// The composite luma path's delay (samples) on an edge: where a
    /// smooth luma step (tanh, ≈ 0.2 µs 10–90 %) through the causal notch
    /// FIR, or through the ceramic trap and the roll-off (resonators run
    /// causally), crosses its middle, less where the input does; combs
    /// take the luma as composite − zero-phase chroma: none. A real set's
    /// luma delay line is cut to match its chroma path (here zero-phase),
    /// so luma and chroma line up; before, the luma lagged the colour by
    /// 30–120 ns (notch ~30 ns, no-trap roll-off ~75, trap ~85). `y_delay`
    /// is the set's error on top.
    fn luma_comp(&self) -> f64 {
        let c = &self.cfg;
        let secam = self.std.color == ColorSystem::Secam;
        let n = 1024usize;
        let k0 = 256.0;
        let tau = 0.1e-6 * self.std.fs;
        let x: Vec<f32> = (0..n).map(|k| (0.5 + 0.5 * ((k as f64 - k0) / tau).tanh()) as f32).collect();
        let y: Vec<f32> = match c.yc {
            2 | 3 => {
                let mut y: Vec<f32> = if c.yc == 3 {
                    let mut bq = self.trap_bq;
                    let k = c.trap_k;
                    x.iter().map(|&v| v - k * bq.tick(v)).collect()
                } else {
                    x.clone()
                };
                if let Some(mut lp) = self.y_roll {
                    lp.process(&mut y);
                }
                y
            }
            1 | 4 | 5 if !secam => return 0.0,
            _ => {
                // (`notch` is stored reversed for `fir`: y[i] = Σ x[i + k − (len − 1)]·notch[k])
                let h = &self.notch;
                let m = h.len();
                (0..n).map(|i| (0..m).filter(|&k| i + k + 1 >= m).map(|k| x[i + k + 1 - m] * h[k]).sum()).collect()
            }
        };
        // first crossing of ½ from k0 − 8 on
        let i = ((k0 as usize - 8)..n - 1).find(|&i| y[i] < 0.5 && y[i + 1] >= 0.5);
        match i {
            Some(i) => (i as f64 + (0.5 - y[i] as f64) / (y[i + 1] - y[i]) as f64 - k0).max(0.0),
            None => 0.0,
        }
    }

    /// Where the luma traps (notch, ceramic trap) are tuned: the
    /// subcarrier; SECAM: the bell's centre 4.286 MHz (between the Db / Dr
    /// rest carriers, where the FM carrier spends most of its time).
    fn trap_centre(s: &Standard) -> f64 {
        if s.color == ColorSystem::Secam { SECAM_BELL_F } else { s.fsc }
    }

    /// SECAM line identification and colour killer, per line of the
    /// timebase in order (`line_params`' arguments). The Db / Dr switch is
    /// a flip-flop toggled by every line's flyback (`pal_sw`: +1 = a Db line
    /// expected). On each keyed line (`burst_key` as NTSC / PAL) the
    /// back-porch rest carrier goes through the bell filter and the FM
    /// discriminator (a frequency reading over the gate, independent of the
    /// amplitude, as after the limiter); its deviation from the mid
    /// frequency signed by the flip-flop is the ident (+1: a nominal carrier
    /// in the expected sequence). It charges the ident capacitor (`pal_id`,
    /// `secam_id_tau`); a wrong-sign ident skips one toggle (US4240102,
    /// US4357623: the flip-flop is stopped until the phasing is right). So
    /// one noisy line is never decoded with the other line's carrier: noise
    /// gives short streaks ("fire"), not whole lines in the wrong colour.
    /// The killer reads the same synchronous ident: noise or a B&W
    /// programme's empty porch is not synchronous with the flip-flop and
    /// averages to 0 (no amplitude peak is used). The ident's limiter knee
    /// is the nominal rest carrier: below it the reading falls with the
    /// carrier (killer_thr 10 % ≈ −20 dB; TDA9141: SECAM killer −23 dB).
    /// Only line identification: the encoder sends no field-ident "bottles"
    /// (lines 7–15 / 320–328, dropped from transmissions; TDA9141 /
    /// TDA8395 identify by line only).
    fn line_params_secam(&mut self, sel: &[(f64, i64, bool)], all: &[(f64, bool, bool)], nomb: &[f32]) -> Vec<LineParams> {
        let std = self.std.clone();
        let c = self.cfg;
        let fs = std.fs;
        // S-Video: the rest carrier is on the chroma wire (no DC)
        let sv = self.input == Input::SVideo;
        // nominal rest carrier after the receiver's bell (V peak): the
        // encoder's 0.115 of black-to-white (its HF pre-emphasis, which
        // lifts Db / Dr by 0.3 / 2.5 dB, is undone by the bell)
        let a_nom = SECAM_REST * (std.v_white - std.v_black) as f64;
        let (fob, fo_r) = (std.secam_fob, std.secam_for);
        // the bell's input from just after the sync (its edge left out),
        // the discriminator's gate from 1.5 µs after the carrier starts
        // (the bell has built up: τ = 2Q/ω0 = 1.19 µs) to just before the
        // picture (samples from 0H)
        let b0 = (std.burst_start - 0.4e-6) * fs;
        let (g0, g1) = ((std.burst_start + 1.5e-6) * fs, (std.active_start - 0.3e-6) * fs);
        let nb = (g1 - b0).round().max(4.0) as usize;
        let skip = ((g0 - b0).round() as usize).min(nb - 3);
        let lt = std.spl as f64 / fs;
        let a_id = 1.0 - (-lt / c.secam_id_tau).exp();
        let a_kill = 1.0 - (-lt / c.killer_tau).exp();
        let bell = Biquad::secam_bell(SECAM_BELL_F, SECAM_BELL_Q, fs);
        let mut xb = vec![0.0f32; nb];
        // the ident aligned on a standard signal: what the discriminator
        // reads over the gate on the nominal Db / Dr rest carriers (after
        // the transmitter's anti-bell; the bell is still building up there:
        // both read a little toward its centre, and a little low) is ±1
        let nominal = |f0: f64, xb: &mut [f32]| {
            let (t0, rise) = (0.4e-6 * fs, std.burst_rise * fs);
            let mut pre = Biquad::secam_antibell(SECAM_BELL_F, fs);
            for (k, v) in xb.iter_mut().enumerate() {
                let e = ((k as f64 - t0) / rise.max(1.0)).clamp(0.0, 1.0);
                *v = e as f32 * pre.tick((a_nom * (2.0 * PI * f0 * k as f64 / fs).cos()) as f32);
            }
            secam_porch(xb, skip, bell, fs).unwrap_or((f0, a_nom))
        };
        let (rb, rr) = (nominal(fob, &mut xb), nominal(fo_r, &mut xb));
        let (fc, fk) = (0.5 * (rb.0 + rr.0), 0.5 * (rb.0 - rr.0));
        let a_ref = 0.5 * (rb.1 + rr.1);
        let mut out = Vec::with_capacity(sel.len());
        let mut pic = sel.iter();
        let (mut sum, mut n) = (0.0f64, 0usize);
        // (status: the carrier's level unlimited, signed by the ident; the
        // picture lines decoded in colour)
        let (mut lvl, mut n_col) = (0.0f64, 0usize);
        for (li, &(t, in_sel, coin)) in all.iter().enumerate() {
            let clamp = self.clamp_level(t);
            // (S-Video: the C wire does not pass the Y wire's sync AGC, as
            // NTSC / PAL `line_params`)
            let agc = if sv { 1.0 } else { self.agc_at(t) as f64 };
            // the flip-flop toggles on every flyback
            self.pal_sw = -self.pal_sw;
            // the gate keyed on this line? (not keyed: the ident capacitor
            // holds, the killer sees no ident)
            let keyed = !(c.burst_coin && !coin);
            // (this line is decoded as the flip-flop stands now; a
            // correction from its ident skips the next toggle)
            let sw = self.pal_sw;
            let mut r = 0.0f64;
            let mut rl = 0.0f64;
            if keyed {
                let k0 = (t + b0).round() as i64;
                if sv {
                    self.range_aux(0, k0, &mut xb);
                } else {
                    self.range(k0, &mut xb);
                }
                if !sv {
                    xb.iter_mut().for_each(|v| *v -= clamp);
                }
                if let Some((f, amp)) = secam_porch(&mut xb, skip, bell, fs) {
                    // +1 Db, −1 Dr (as aligned on a standard signal); the
                    // limiter's knee at the nominal carrier
                    let d = ((f - fc) / fk).clamp(-2.0, 2.0);
                    r = self.pal_sw as f64 * d * (amp * agc / a_ref).min(1.0);
                    rl = self.pal_sw as f64 * d.clamp(-1.0, 1.0) * amp * agc / a_ref;
                }
                self.pal_id += a_id * (r - self.pal_id);
                if self.pal_id < -SECAM_ID_FLIP {
                    self.pal_sw = -self.pal_sw;
                    self.pal_id = -self.pal_id;
                }
            }
            // fast colour killer: per line, its own filter and hysteresis,
            // aligned on the standard's carrier pattern as NTSC / PAL's
            let mut line_on = true;
            if c.killer_fast {
                let f = self.trk.killer_f.get_or_insert(r);
                *f += a_kill * (r - *f);
                let f = if f.is_finite() { *f } else { 0.0 };
                let nom = nomb.get(li).copied().unwrap_or(1.0) as f64;
                let k = self.trk.killer_r.get_or_insert(1.0);
                *k += a_kill * (nom - *k);
                let f = f / k.max(0.05);
                self.trk.killer_on = if self.trk.killer_on { f > c.killer_thr / c.killer_h } else { f > c.killer_thr * c.killer_h };
                line_on = !c.killer || self.trk.killer_on;
            }
            if !in_sel {
                continue;
            }
            let Some(&(_, row, _)) = pic.next() else { continue };
            if row >= 0 {
                sum += r;
                n += 1;
                lvl += rl;
                n_col += line_on as usize;
            }
            let db = line_on.then_some(sw > 0.0);
            out.push(LineParams::new(t, row, 0.0, 1.0, 1.0, clamp, db));
        }
        let mean = sum / n.max(1) as f64;
        // per-field killer: threshold with hysteresis, switching only after
        // `killer_delay` fields that all want the other state
        let state = if c.killer_fast {
            self.trk.killer_on
        } else {
            let k = &mut self.trk;
            let want = if k.killer_on { mean > c.killer_thr / c.killer_h } else { mean > c.killer_thr * c.killer_h };
            if want != k.killer_on {
                k.killer_cnt += 1;
                if k.killer_cnt > c.killer_delay {
                    k.killer_on = want;
                    k.killer_cnt = 0;
                }
            } else {
                k.killer_cnt = 0;
            }
            k.killer_on
        };
        // status: the rest carrier's level (V; the killer's input is
        // limited at the nominal carrier, the status is not: it read 83 mV
        // for a carrier ×2), 180° when it reads with the wrong ident;
        // colour on any picture line, and the share (fast killer)
        let lv = lvl / n.max(1) as f64;
        self.status.burst_amp = (lv.abs() * a_nom) as f32;
        self.status.burst_phase = if lv < 0.0 { 180.0 } else { 0.0 };
        let share = if !c.killer {
            1.0
        } else if c.killer_fast {
            n_col as f32 / n.max(1) as f32
        } else if state {
            1.0
        } else {
            0.0
        };
        self.status.color_share = share;
        self.status.color_on = share > 0.0;
        if c.killer && !state && !c.killer_fast {
            out.iter_mut().for_each(|l| l.secam_db = None);
        }
        out
    }

    /// VIR (NTSC line 19 / 282): measure the chroma reference as the
    /// picture would decode it (this field's burst reference, hue, ACC and
    /// the loop's own correction) and steer the hue / colour correction
    /// toward it (burst phase, burst amplitude). `lines`: 0H times of the
    /// VIR lines received in this field (V locked). Present after 2 of 5
    /// fields, absent (manual) after 4 fields without.
    fn vir_update(&mut self, lines: &[f64], drift: f64) {
        let c = self.cfg;
        if !c.vir || self.std.color != ColorSystem::Ntsc {
            self.trk.vir_miss = None;
            return;
        }
        let std = &self.std;
        let fs = std.fs;
        let a_nom = std.burst_amp as f64;
        // 14–34 µs of the 12–36 µs reference, whole subcarrier cycles
        let cyc = (20e-6 * std.fsc).floor();
        let n = ((cyc * fs / std.fsc).round() as usize).min(self.base_s.len());
        let mut found = None;
        for &t in lines {
            // the colour oscillator on this line (burst PLL pass)
            let Some(&(_, ph_t, w)) = self.osc_log.iter().find(|o| o.0 == t) else { continue };
            let clamp = self.clamp_level(t) as f64;
            let agc = self.agc_at(t) as f64;
            let n0 = (t + 14e-6 * fs).round() as i64;
            let x: Vec<f64> = (0..n).map(|j| self.at((n0 + j as i64).max(0) as u64) as f64 - clamp).collect();
            let ped = x.iter().sum::<f64>() / n.max(1) as f64;
            // a 70 IRE pedestal, the 50 IRE luminance reference (36–48 µs)
            // and the 7.5 IRE black reference (48–60 µs) — US4198651 checks
            // the luminance and black references (not picture, not another
            // test line)
            let lvl = |a: f64, b: f64| {
                let (k0, k1) = ((t + a * 1e-6 * fs).round() as i64, (t + b * 1e-6 * fs).round() as i64);
                let m = (k0..k1).map(|k| self.at(k.max(0) as u64) as f64 - clamp).sum::<f64>() / (k1 - k0).max(1) as f64;
                m * agc / std.v_white as f64
            };
            if !(0.5..0.9).contains(&(ped * agc / std.v_white as f64))
                || !(0.4..0.6).contains(&lvl(37.0, 47.0))
                || !(-0.05..0.15).contains(&lvl(49.0, 59.0))
            {
                continue;
            }
            let (s0, c0) = (2.0 * PI * self.lo_phase(n0)).sin_cos();
            let (mut bu, mut bv) = (0.0f64, 0.0f64);
            for (j, &xv) in x.iter().enumerate() {
                let (sb, cb) = (self.base_s[j] as f64, self.base_c[j] as f64);
                let xv = xv - ped;
                bu += xv * (s0 * cb + c0 * sb);
                bv += xv * (c0 * cb - s0 * sb);
            }
            bu *= 2.0 / n as f64;
            bv *= 2.0 / n as f64;
            // (the hue knob only with *preference*: else it is out of the loop)
            let hue = if c.vir_pref { c.hue } else { 0.0 };
            let rot = -(ph_t + w * (n0 as f64 - t)) + hue + drift + self.trk.vir_rot;
            let (sr, cr) = rot.sin_cos();
            let (u, v) = (bu * cr - bv * sr, bu * sr + bv * cr);
            // 1 = decodes at burst amplitude
            let mag = (u * u + v * v).sqrt() * self.acc * self.trk.vir_g / a_nom;
            if (0.25..4.0).contains(&mag) && mag.is_finite() {
                // hue from the burst phase (−U): 0 = decodes as the burst
                found = Some(((-v).atan2(-u), mag));
            }
        }
        // present after VIR in 2 of the last 5 fields, absent after 4
        // fields in a row without it (US4198651: no flicker between VIR and
        // manual control on a weak or noisy signal; was: at once / 30 fields)
        let k = &mut self.trk;
        k.vir_seen = ((k.vir_seen << 1) | found.is_some() as u8) & 0x1f;
        let present = k.vir_miss.is_some() || k.vir_seen.count_ones() >= 2;
        match found {
            Some(_) if !present => {}
            Some((ang, mag)) => {
                let kf = 1.0 - (-1.0 / (std.field_rate * c.vir_tau)).exp();
                // the user's hue stays as a preference, or the loop takes it out
                let target = if c.vir_pref { c.hue } else { 0.0 };
                // (the loop's control range: `vir_hue_range`, `vir_range`)
                k.vir_rot = wrap_pi(k.vir_rot - kf * wrap_pi(ang - target)).clamp(-c.vir_pmax, c.vir_pmax);
                k.vir_g = (k.vir_g * mag.powf(-kf)).clamp(1.0 / c.vir_gmax, c.vir_gmax);
                k.vir_miss = Some(0);
            }
            None => match k.vir_miss {
                Some(m) if m < 3 => k.vir_miss = Some(m + 1),
                _ => {
                    k.vir_miss = None;
                    k.vir_rot = 0.0;
                    k.vir_g = 1.0;
                }
            },
        }
    }

    /// Is the VIR loop in control (the colour knob is out of the loop)?
    fn vir_locked(&self) -> bool {
        self.cfg.vir && !self.cfg.vir_pref && self.trk.vir_miss.is_some() && self.std.color == ColorSystem::Ntsc
    }

    /// Per-line beam-current pass (in line order, after `line_params`):
    /// partial DC restore (the AC-coupled average picture level shifts the
    /// black level), the beam-current limiter (a feedback loop on the
    /// beam current: contrast and brightness down) and the φ2 residual
    /// (flyback delay with beam current: the line shifts sideways). A
    /// line's brightness and beam current come from its decoded pixels.
    fn beam_pass(&mut self, lp: &mut [LineParams], outs: &[LineOut]) {
        let c = self.cfg;
        if !c.beam_on() {
            self.trk.beam_t = None;
            return;
        }
        let std = &self.std;
        let fs = std.fs;
        let secam = std.color == ColorSystem::Secam && matches!(self.input, Input::Composite | Input::SVideo);
        // per decoded line (in parallel): its mean luma (the AC coupling
        // sees the video) and its beam current — the three guns' drive
        // (R + G + B) / 3 at the set's contrast / brightness / colour,
        // cut off below black (SECAM: the luma; its colour comes from the
        // line pair). Both over the active picture only (the decoded
        // width reaches a few pixels into the blanking): 1 = full white,
        // and a flat field's mean is its level (`dc_ref`, `abl_thr`).
        let (ct, br, cs) = (c.contrast, c.bright, self.sat_knob() * c.contrast);
        let px0 = (((std.active_start - std.pix_start) * std.pix_rate).ceil().max(0.0) as usize).min(std.width);
        let px1 = (((std.active_end - std.pix_start) * std.pix_rate).floor().max(0.0) as usize).clamp(px0, std.width);
        let means: Vec<(f64, f64)> = outs
            .par_iter()
            .map(|o| {
                let (mut sy, mut sb) = (0.0f32, 0.0f32);
                let act = &o.yuv[px0.min(o.yuv.len())..px1.min(o.yuv.len())];
                for p in act {
                    sy += p[0];
                    let y = p[0] * ct + br;
                    if secam {
                        sb += y.max(0.0);
                    } else {
                        let (u, v) = (p[1] * cs, p[2] * cs);
                        let r = (y + 1.139_83 * v).max(0.0);
                        let g = (y - 0.394_65 * u - 0.580_60 * v).max(0.0);
                        let b = (y + 2.032_11 * u).max(0.0);
                        sb += (r + g + b) * (1.0 / 3.0);
                    }
                }
                let n = act.len().max(1) as f32;
                let (m, b) = ((sy / n) as f64, (sb / n) as f64);
                (if m.is_finite() { m } else { 0.0 }, if b.is_finite() { b } else { 0.0 })
            })
            .collect();
        let mut tr = self.trk;
        // The APL (partial DC restore) and the ABL's beam current average
        // the picture lines: each one stands for an equal share of the
        // field's time, so the time constants are real time and the
        // vertical interval (no picture lines; the rows above the
        // picture are VBI) adds no weight to the line after it (before:
        // the first line after the gap carried the whole gap — ~9 % of
        // the DC passed at 0 % transmission).
        let lt = std.spl as f64 / fs;
        let n_pic = lp.iter().filter(|l| l.row >= 0).count().max(1);
        let dt_pic = std.samples_per_field() / fs / n_pic as f64;
        // (this field's mean over its picture lines: the tube coupling's
        // first charge)
        let field_apl = lp.iter().zip(&means).filter(|(l, _)| l.row >= 0).map(|(_, m)| m.0).sum::<f64>() / n_pic as f64;
        for (l, &(m, bnom)) in lp.iter_mut().zip(&means) {
            let dt = match tr.beam_t {
                Some(p) => ((l.t - p) / fs).clamp(0.0, 0.25),
                None => lt,
            };
            tr.beam_t = Some(l.t);
            let pic = l.row >= 0;
            let mut yo = 0.0;
            if c.dc_loss > 0.0 {
                // (the tube coupling starts charged to the first field's APL,
                // as a set that has been on this signal a while — the input
                // coupling likewise, entry 69; before v0.8.98 it started
                // discharged, at 0 %: at 0 % DC transmission a 50 % field
                // began at 196 instead of 105 and took dc_tau to settle,
                // 3 s: 139 after 120 frames)
                let apl = match tr.dc_apl {
                    Some(a) if pic => Some(a + (1.0 - (-dt_pic / c.dc_tau).exp()) * (m - a)),
                    None if pic => Some(field_apl),
                    a => a,
                };
                tr.dc_apl = apl;
                yo = -c.dc_loss * (apl.unwrap_or(c.dc_ref) - c.dc_ref);
            }
            let (mut yg, mut yb) = (1.0, 0.0);
            if c.abl {
                let g = tr.abl_g;
                yg = 1.0 - (1.0 - g) * (1.0 - c.abl_bright);
                yb = -(1.0 - g) * c.abl_bright;
            }
            // beam current of this line (1 = full white): the drive at the
            // set's settings, with this line's DC shift and ABL. A pixel
            // shows (y + yo)·ct·yg + br + yb and bnom = mean(y·ct + br),
            // so the line's mean drive is bnom·yg + br·(1 − yg) + yo·ct·yg
            // + yb: the loop sees its own contrast and brightness
            // reduction (at abl_bright = 1 all of it is brightness)
            let beam = (bnom * yg + c.bright as f64 * (1.0 - yg) + yo * c.contrast as f64 * yg + yb).max(0.0);
            if c.abl && pic {
                let tau = if beam > tr.abl_s { c.abl_attack } else { c.abl_release };
                tr.abl_s += (1.0 - (-dt_pic / tau).exp()) * (beam - tr.abl_s);
                tr.abl_g = 1.0 / (1.0 + c.abl_k * (tr.abl_s - c.abl_thr).max(0.0));
            }
            if c.afc2_dx != 0.0 {
                // (the flyback delay follows the beam in real time: blanked
                // — no current — over a gap between decoded lines, then
                // this line)
                tr.fb *= (-(dt - lt).max(0.0) / c.afc2_tau).exp();
                tr.fb += (1.0 - (-dt.min(lt) / c.afc2_tau).exp()) * (beam - tr.fb);
                l.dx = c.afc2_dx * tr.fb;
            }
            l.yo = yo as f32;
            l.yg = yg as f32;
            l.yb = yb as f32;
        }
        self.trk = tr;
    }

    /// The φ2 picture shift (samples) the beam pass would give a line now:
    /// the flyback delay's beam-current state (0 without the beam pass or φ2).
    fn dx_now(&self) -> f64 {
        let c = &self.cfg;
        if c.beam_on() && c.afc2_dx != 0.0 {
            c.afc2_dx * self.trk.fb
        } else {
            0.0
        }
    }

    /// Vertical-integrator timing error of a triggered retrace at `t`
    /// (samples): the fixed pairing offset of the field whose retrace
    /// falls mid-line, noise, mains hum.
    fn v_jitter(&mut self, t: f64) -> f64 {
        let c = self.cfg;
        let mut j = 0.0;
        if c.il_pair != 0.0 {
            let ph = ((t - self.h_t) / self.h_period.max(1.0)).rem_euclid(1.0);
            if (0.25..0.75).contains(&ph) {
                j += c.il_pair;
            }
        }
        if c.il_noise != 0.0 {
            j += c.il_noise * self.vrng.gauss() as f64;
        }
        if c.il_hum != 0.0 {
            j += c.il_hum * self.mains_at(t).sin();
        }
        j
    }

    /// Phase (rad) of the set's mains at sample `t`: an arbitrary start
    /// phase (the mains is not tied to the station's field rate nor to the
    /// stream's start) and a frequency wandering slowly around the nominal
    /// by `il_mains_dev` rms (an Ornstein–Uhlenbeck walk, ~1 min
    /// correlation: grid frequency deviations last minutes). Before
    /// v0.8.93 the phase ran from sample 0 at exactly 50 Hz, the 625-line
    /// field rate: the hum did nothing there.
    fn mains_at(&mut self, t: f64) -> f64 {
        const TAU: f64 = 60.0;
        let fs = self.std.fs;
        let c = self.cfg;
        let [mut ph, t0, mut u] = match self.mains {
            Some(m) => m,
            None => {
                let ph = 2.0 * PI * self.mrng.uniform() as f64;
                let u = (self.mrng.gauss() as f64).clamp(-2.0, 2.0);
                [ph, t, u]
            }
        };
        // (≤ 1 s per step: a long gap restarts the walk's step, not its phase)
        let dt = ((t - t0) / fs).clamp(0.0, 1.0);
        if dt > 0.0 {
            u += -u * dt / TAU + (2.0 * dt / TAU).sqrt() * self.mrng.gauss() as f64;
            ph = (ph + 2.0 * PI * (c.il_hum_hz + c.il_mains_dev * u) * dt).rem_euclid(2.0 * PI);
        }
        self.mains = Some([ph, t.max(t0), u]);
        ph
    }

    /// DC-restore reference level of the main wire for the line at `t`
    /// (`clamp_pass`; a line it did not see: that line's own porch / tip).
    fn clamp_level(&self, t: f64) -> f32 {
        match self.clamp_of(t) {
            Some(v) => v[0],
            None => match self.cfg.clamp {
                0 => {
                    let (a, b) = self.clamp_window();
                    self.mean_abs(t + a, t + b)
                }
                1 => (self.tip_self(t).0 - self.sync_level() as f64 / self.agc_at(t) as f64) as f32,
                _ => 0.0,
            },
        }
    }

    /// The input clamp's back-porch gate (samples from 0H): keyed by the
    /// sandcastle's burst key (TDA2579C: from 2.7 µs after the sync's
    /// middle, 3.65 µs long; TDA3565 clamps on the same pulse), the clamp
    /// pulse's leading edge ~1 µs into it (TDA4670) — clear of the sync's
    /// trailing edge and its ringing — to the burst key's end: over the
    /// burst, which the luma path has trapped out before its clamp
    /// (US4811087 also samples over the colour burst). Here a whole number
    /// of subcarrier cycles (NTSC 9, PAL 12: the burst sums to nothing;
    /// SECAM's zero-mean porch carrier: not rounded), ending at least
    /// 0.3 µs before the picture. (Before v0.8.93 the porch after the
    /// burst only: 0.8 µs on NTSC, 1.55 µs on PAL — noisier, more hum or
    /// noise streaks for a given time constant.)
    fn clamp_window(&self) -> (f64, f64) {
        let s = &self.std;
        let key = 0.5 * s.hsync_w + 2.7e-6;
        let a = key + 1.0e-6;
        let mut len = key + 3.65e-6 - a;
        if s.color != ColorSystem::Secam {
            len = (len * s.fsc).round() / s.fsc;
        }
        let b = (a + len).min(s.active_start - 0.3e-6);
        (a * s.fs, b * s.fs)
    }

    /// The sync-tip clamp's reading for the line at 0H `t`: (mean, variance)
    /// of the lowest 1 µs of the main wire over the line and a quarter
    /// before this line's picture. A sync-tip clamp is self-keyed (a peak
    /// clamp: the diode on the coupling capacitor conducts on the most
    /// negative excursion, the sync tip), so it holds without H lock —
    /// at any line rate within ±25 % the stretch holds a sync tip
    /// (before v0.8.93 keyed 0.6–2 µs after the timebase's 0H: a torn
    /// picture went black). In noise the lowest mean sits a little below
    /// the tip (the diode charges on the noise peaks), as a real one.
    fn tip_self(&self, t: f64) -> (f64, f64) {
        let fs = self.std.fs;
        let spl = self.std.spl as f64;
        let bs = self.buf_start as i64;
        let b = ((t + self.std.active_start * fs).floor() as i64).min(bs + self.buf.len() as i64);
        let a = ((b as f64 - 1.25 * spl) as i64).max(bs);
        let nb = ((1.0e-6 * fs).round() as usize).max(1);
        if b - a < nb as i64 {
            return (0.0, 0.0);
        }
        // (cost: a 1 µs running sum over 4-sample block sums, then the
        // exact window within ±4 samples of the lowest; the variance only
        // of that window)
        let x = &self.buf[(a - bs) as usize..(b - bs) as usize];
        let q: Vec<f32> = x.chunks_exact(4).map(|c| c[0] + c[1] + c[2] + c[3]).collect();
        let m4 = (nb / 4).max(1);
        let mut at = 0usize;
        if q.len() > m4 {
            let mut s1: f32 = q[..m4].iter().sum();
            let mut best = s1;
            for k in m4..q.len() {
                s1 += q[k] - q[k - m4];
                if s1 < best {
                    (best, at) = (s1, 4 * (k + 1 - m4));
                }
            }
        }
        let (lo, hi) = (at.saturating_sub(4), (at + 4).min(x.len() - nb));
        let at = (lo..=hi)
            .map(|k| (x[k..k + nb].iter().sum::<f32>(), k))
            .fold((f32::MAX, lo), |m, v| if v.0 < m.0 { v } else { m })
            .1;
        let w = &x[at..at + nb];
        let n = nb as f64;
        let m = w.iter().map(|&v| v as f64).sum::<f64>() / n;
        let var = w.iter().map(|&v| (v as f64 - m).powi(2)).sum::<f64>() / n;
        (m, var)
    }

    /// The clamp levels of the line at 0H `t` (from `clamp_pass`).
    fn clamp_of(&self, t: f64) -> Option<[f32; 3]> {
        let i = self.clamps.partition_point(|e| e.0 < t);
        self.clamps.get(i).filter(|e| e.0 == t).map(|e| e.1)
    }

    /// Nominal sync-tip level below blanking (V) of the main wire: the
    /// composite sync of the system, or the bi-level −300 mV of the
    /// component / RGB interfaces (on Y / G).
    fn sync_level(&self) -> f32 {
        match self.input {
            Input::Component | Input::Rgb => -0.3,
            _ => self.std.v_sync,
        }
    }

    /// Mean and variance of the samples [a, b) (absolute, rounded down)
    /// of the main wire (`aux` None) or an auxiliary one.
    fn win_stats(&self, aux: Option<usize>, a: f64, b: f64) -> (f64, f64) {
        let (a, b) = (a.max(0.0) as u64, b.max(0.0) as u64);
        if b <= a {
            return (0.0, 0.0);
        }
        let (mut s, mut s2) = (0.0f64, 0.0f64);
        for k in a..b {
            let v = match aux {
                None => self.at(k),
                Some(i) => self.at_aux(i, k),
            } as f64;
            s += v;
            s2 += v * v;
        }
        let n = (b - a) as f64;
        let m = s / n;
        (m, (s2 / n - m * m).max(0.0))
    }

    /// Average level of each wire (V) that the input coupling settles to
    /// on a standard signal whose picture sits at the APL `dc_ref`
    /// (blanking 0 V; the sync pulses of a frame, the active picture):
    /// the AC-coupled input's no-shift point.
    fn ac_ref(&self) -> [f64; 3] {
        use ntsc_base::standard::{Gate, Pulse};
        let s = &self.std;
        let comp = matches!(self.input, Input::Component | Input::Rgb);
        let (black, white) = if comp { (0.0, 0.7) } else { (s.v_black as f64, s.v_white as f64) };
        let act = s.active_end - s.active_start;
        let (mut ts, mut tp) = (0.0f64, 0.0f64);
        for li in s.line_table(0) {
            for p in [li.first, li.second] {
                ts += match p {
                    Pulse::HSync => s.hsync_w,
                    Pulse::Eq => s.eq_w,
                    Pulse::Broad => s.broad_w,
                    Pulse::None => 0.0,
                };
            }
            if let Some((_, g)) = li.video {
                tp += if g == Gate::Full { act } else { 0.5 * act };
            }
        }
        let tf = (s.lines * s.spl) as f64 / s.fs;
        let pic = tp / tf * (black + self.cfg.dc_ref * (white - black));
        let main = ts / tf * self.sync_level() as f64 + pic;
        // R / B: the picture alone; Pb / Pr: 0 on a grey picture
        let aux = if self.input == Input::Rgb { pic } else { 0.0 };
        [main, aux, aux]
    }

    /// Input DC restore over every line of the timebase, in order, with
    /// memory from field to field (`clamps`). Back porch / sync tip: a
    /// clamp with memory — each line's porch (`clamp_window`) or sync tip
    /// (`tip_self`) reading moves the coupling capacitor's charge
    /// 1 − e^(−1/τ) of the way (τ = `clamp_tau` lines; adaptive: longer
    /// as the porch noise rises, US4516042). Sync tip: the reading less
    /// the nominal sync depth at the line's AGC gain (the AGC'd sync tip
    /// sits at the nominal depth below black: before v0.8.93 the nominal
    /// depth at the wire, so a sync AGC moved the black level).
    /// Component / RGB: the wires without sync at their back porch.
    /// None: AC coupled — every wire's level follows its own average
    /// (whole lines, sync included) with `ac_tau`, referred to `ac_ref`.
    /// `v_t`: this field's vertical sync (its broad pulses follow).
    fn clamp_pass(&mut self, all: &[(f64, bool, bool)], v_t: f64) {
        let c = self.cfg;
        let fs = self.std.fs;
        let (pa, pb) = self.porch_window();
        // aux wires with DC to restore: component Pb / Pr, RGB R / B (the
        // S-Video C wire is chroma only)
        let comp = matches!(self.input, Input::Component | Input::Rgb);
        let mut st = self.clamp_st;
        let mut out = std::mem::take(&mut self.clamps);
        out.clear();
        if c.clamp == 2 {
            let r = self.ac_ref();
            let spl = self.std.spl as f64;
            let means: Vec<[f64; 3]> = all
                .iter()
                .map(|&(t, _, _)| {
                    let m = |aux| self.win_stats(aux, t, t + spl).0;
                    if comp {
                        [m(None), m(Some(0)), m(Some(1))]
                    } else {
                        [m(None), 0.0, 0.0]
                    }
                })
                .collect();
            if st.ac.is_none() && !means.is_empty() {
                // (first field: the capacitor charged on this signal, as
                // a set that has been on it a while — to the wires' mean
                // over the field-long stretch up to this field's last line,
                // so a V sync's broad pulses count as they do later; the
                // timebase lines' means alone, before v0.8.93, left them
                // out: the picture started ~2 codes dark and took ~ac_tau
                // to settle)
                let t1 = all[all.len() - 1].0 + spl;
                let t0 = (t1 - 0.5 * self.std.samples_per_frame() as f64).max(self.buf_start as f64);
                let m = |aux| self.win_stats(aux, t0, t1).0;
                let a = if comp { [m(None), m(Some(0)), m(Some(1))] } else { [m(None), 0.0, 0.0] };
                st.ac = Some(a);
                st.ac_t = all[0].0;
            }
            if let Some(ac) = st.ac.as_mut() {
                for (&(t, _, _), m) in all.iter().zip(&means) {
                    let dt = ((t - st.ac_t) / fs).clamp(0.0, 0.25);
                    st.ac_t = t;
                    let a = 1.0 - (-dt / c.ac_tau).exp();
                    // (the no-shift point is the amplifier's bias, after
                    // the coupling and the AGC: at the wire it is the
                    // reference ÷ the line's gain, as the sync-tip clamp's
                    // depth — before v0.8.98 the reference at the wire, so
                    // a sync AGC at any gain but 1 moved black: NTSC ×0.5
                    // +66 codes, ×1.5 −31)
                    let g = self.agc_at(t) as f64;
                    let mut v = [0.0f32; 3];
                    for i in 0..3 {
                        ac[i] += a * (m[i] - ac[i]);
                        v[i] = (ac[i] - r[i] / g) as f32;
                    }
                    if !comp {
                        v[1] = 0.0;
                        v[2] = 0.0;
                    }
                    out.push((t, v));
                }
            }
        } else {
            let sync = self.sync_level() as f64;
            let a_fast = 1.0 - (-1.0 / c.clamp_tau).exp();
            // the adaptive clamp's noise reference: 25 % of the sync
            // amplitude at the wire's level (the slowest time constant)
            let s_full = 0.25 * sync.abs() / self.agc() as f64;
            let spl = self.std.spl as f64;
            let (ca, cb) = self.clamp_window();
            // (the separator's own slicing level at the line: independent
            // of the clamp)
            let mut si = 0usize;
            for &(t, _, _) in all {
                while si + 1 < self.slice_log.len() && self.slice_log[si + 1].0 <= t {
                    si += 1;
                }
                let slice = self.slice_log.get(si).map_or(self.slice, |e| e.1) as f64;
                // the reading, its noise (variance) and how many samples it
                // averages: the porch gate's mean (its noise from the porch
                // after the burst), or the sync tip's
                let (m0, var, nw) = if c.clamp == 1 {
                    let (m, v) = self.tip_self(t);
                    (m - sync / self.agc_at(t) as f64, v, 1.0e-6 * fs)
                } else {
                    let m = self.win_stats(None, t + ca, t + cb).0;
                    let v = if c.clamp_nf { self.win_stats(None, t + pa, t + pb).1 } else { 0.0 };
                    (m, v, cb - ca)
                };
                let m = if comp {
                    [m0, self.win_stats(Some(0), t + ca, t + cb).0, self.win_stats(Some(1), t + ca, t + cb).0]
                } else {
                    [m0, 0.0, 0.0]
                };
                let lvl = st.lvl.get_or_insert(m);
                // a back-porch gate on a broad pulse (lines at the field's
                // V sync whose window is at sync level, nearer the
                // separator's tip level than its blanking level): a gate
                // keyed from the separated sync's trailing edge (LM1881)
                // lands on the serration — blanking — so the clamp keeps
                // its level (it would otherwise be pulled toward sync and
                // recover only in the picture)
                let in_v = t >= v_t - 0.5 * spl && t <= v_t + 4.0 * spl;
                if c.clamp == 0 && in_v && m0 < slice {
                    let v = lvl.map(|x| x as f32);
                    out.push((t, v));
                    continue;
                }
                let mut a = a_fast;
                if c.clamp_nf {
                    // US4516042: the transient detector — a reading further
                    // from the stored level than the noise explains (4σ of
                    // the window's mean, band-limited samples: one
                    // independent in two, + 3 % of sync) opens the noise
                    // detector's input for a short fixed time (this line
                    // and the next), unless the detector fired on more
                    // than 25 % of the last 16 lines (frequent "transients"
                    // are noise: measured after all). The clamp's time
                    // constant stays the noise detector's: no fast clamp on
                    // a step (before v0.8.93 a step switched to the fast
                    // constant — a single noisy line threw the clamp, and
                    // the rest then decayed at the slow one).
                    let sd = st.nse.sqrt();
                    let trans = (m0 - lvl[0]).abs() > 4.0 * sd / (0.5 * nw).max(1.0).sqrt() + 0.03 * sync.abs();
                    if trans {
                        st.hold = 2;
                    }
                    let blocked = st.hold > 0;
                    st.hold = st.hold.saturating_sub(1);
                    st.duty = (st.duty << 1) | blocked as u16;
                    // (not in the vertical interval — the lines above the
                    // picture, by the set's own V: their porch window may
                    // hold data. Teletext's run-in starts at ~9.9 µs
                    // nominal, EN 300 706 §6.3: 12.0 µs +0.4 / −1.0 to the
                    // penultimate run-in '1'; the noise window ends 0.3 µs
                    // before the picture, 10.1 µs on 625. Before v0.8.98 the
                    // run-in read as porch noise: with `clamp_nf` the clamp
                    // ran slow into the picture, 100 mV hum +2.6 codes on
                    // the top 50 rows. The noise is held over those lines,
                    // as the picture lines left it.)
                    let vbi = (t - v_t) / (0.5 * spl) - self.std.row_base_half + 0.5 < 0.0;
                    if (!blocked || st.duty.count_ones() > 4) && !vbi {
                        st.nse += 0.0625 * (var - st.nse);
                    }
                    let r = (st.nse.sqrt() / s_full).min(1.0);
                    let tau = c.clamp_tau + (c.clamp_tau_max - c.clamp_tau) * r;
                    a = 1.0 - (-1.0 / tau).exp();
                }
                let mut v = [0.0f32; 3];
                for i in 0..3 {
                    lvl[i] += a * (m[i] - lvl[i]);
                    v[i] = lvl[i] as f32;
                }
                out.push((t, v));
            }
        }
        self.clamp_st = st;
        self.clamps = out;
    }

    /// Sync-AGC gain for a measured sync amplitude `span` (V): nominal /
    /// measured (component / RGB: the bi-level −300 mV sync of those
    /// interfaces), within the AGC's range ×0.25…4.
    fn agc_gain(&self, span: f32) -> f32 {
        let nominal = match self.input {
            Input::Component | Input::Rgb => 0.3,
            _ => self.std.v_sync.abs(),
        };
        (nominal / span.abs().max(1e-3)).clamp(0.25, 4.0)
    }

    /// Sync-AGC gain now (the detector's state; 1 with the AGC off).
    fn agc(&self) -> f32 {
        if !self.cfg.sync_agc {
            return 1.0;
        }
        let span = if self.agc_span > 0.0 { self.agc_span } else { self.blank - self.tip };
        self.agc_gain(span)
    }

    /// The colour (saturation) knob's factor: out of the loop with VIR in
    /// control, and on the RGB input unless `rgb_sat` (inserted after the
    /// colour control, TDA3505).
    fn sat_knob(&self) -> f32 {
        if self.vir_locked() || (self.input == Input::Rgb && !self.cfg.rgb_sat) {
            1.0
        } else {
            self.cfg.sat
        }
    }

    /// Sync-AGC gain at the line whose 0H is `t` (samples): the gain after
    /// the last H pulse before it (before v0.8.93 every line of a block
    /// had the block end's gain).
    fn agc_at(&self, t: f64) -> f32 {
        if !self.cfg.sync_agc {
            return 1.0;
        }
        let i = self.agc_log.partition_point(|e| e.0 <= t);
        match (i, self.agc_log.front()) {
            (0, Some(e)) => e.1,
            (0, None) => self.agc(),
            _ => self.agc_log[i - 1].1,
        }
    }

    /// Luma peaking: y + k·D(y) (`peaking_detail`: a band boost of 1 + k
    /// at the centre); input aligned array, output len − 2m.
    fn peak(&self, y: &[f32]) -> Vec<f32> {
        let m = self.peak_d.len() / 2;
        let n = y.len() - 2 * m;
        let mut d = vec![0.0; n];
        fir(y, &self.peak_d, &mut d);
        let k = self.cfg.peaking;
        (0..n).map(|i| y[i + m] + k * d[i]).collect()
    }

    /// NTSC / PAL line demodulation.
    fn decode_line(&self, l: &LineParams, sc: &mut DlScratch) -> LineOut {
        let DlScratch { x, xp, xn, xt, c, yv, lx, du, dv, u, v, bp, bn, eu, ed, los, loc, yi } = sc;
        let std = &self.std;
        let cf = &self.cfg;
        let w = std.width;
        let dm = cf.demod != 0;
        let lp_u: &[f32] = if dm { &self.dm_lp[0] } else { &self.lpf };
        let ml = lp_u.len() / 2;
        let mb = self.bpf.len() / 2;
        let mp = self.peak_d.len() / 2;
        let step = std.fs / std.pix_rate;
        let p0 = l.t + std.pix_start * std.fs;
        // (6 samples of margin either side: the luma's band-limited
        // interpolator reaches ±5 samples)
        let i0 = p0.floor() as i64 - 6;
        let n = (w as f64 * step).ceil() as usize + 12;
        // (the luma delay error and the delay line's compensation of the
        // luma filters reach further along the line)
        let ycomp = if self.input == Input::SVideo { 0.0 } else { self.y_comp };
        let ydl = cf.y_delay - ycomp;
        let yd = ydl.abs().ceil() as usize;
        let cm = ml.max(mp + yd);
        let nc = n + 2 * cm;
        let nx = nc + 2 * mb;
        let xa = i0 - (cm + mb) as i64;
        let mut pm = ntsc_base::prof::start();

        // (scratch buffers kept per worker: every one is written in full
        // before it is read, so they are only resized)
        x.resize(nx, 0.0);
        self.range(xa, x);
        let x: &[f32] = x;
        let svideo = self.input == Input::SVideo;
        let yc = if svideo { 0 } else { cf.yc };
        // comb filters: the signal one delay line before / after (the same
        // chroma inverted). A fixed delay (`comb_d`), not this line's
        // measured period; a fractional delay (`comb_err`) through the
        // 10-tap band-limited interpolator (flat within 0.15 dB over the
        // chroma band: a glass / CCD line passes the chroma at its own
        // gain whatever its delay error). Before v0.8.98 a 4-point
        // Lagrange: its own loss at fsc (×0.95 at a 0.14-sample fraction,
        // ×0.88 at ½) on top of the comb's phase-error loss.
        let fetch = |d: f64, v: &mut Vec<f32>, xt: &mut Vec<f32>| {
            v.resize(nx, 0.0);
            let k = d.floor();
            let mu = d - k;
            if mu < 1e-4 || mu > 1.0 - 1e-4 {
                self.range(xa + d.round() as i64, v);
                return;
            }
            const B: usize = ntsc_base::dsp::SINC_T / 2 - 1;
            let w = ntsc_base::dsp::sinc_row(mu);
            xt.resize(nx + ntsc_base::dsp::SINC_T - 1, 0.0);
            self.range(xa + k as i64 - B as i64, xt);
            for (i, o) in v.iter_mut().enumerate() {
                let x = &xt[i..i + ntsc_base::dsp::SINC_T];
                let mut q = [0.0f32; 2];
                for j in 0..ntsc_base::dsp::SINC_T / 2 {
                    q[0] += w[2 * j] * x[2 * j];
                    q[1] += w[2 * j + 1] * x[2 * j + 1];
                }
                *o = q[0] + q[1];
            }
        };
        let dly = cf.comb_d;
        // chroma path input: the composite itself (no copy), the S-Video C
        // wire, or the comb filter's line difference
        let adaptive = !svideo && yc == 5;
        let cin: &[f32] = if svideo {
            // S-Video: chroma arrives on its own wire — no Y/C separation needed
            xp.resize(nx, 0.0);
            self.range_aux(0, xa, xp);
            xp
        } else if yc == 1 {
            fetch(-dly, xp, xt);
            for (q, &c) in xp.iter_mut().zip(x) {
                *q = 0.5 * (c - *q);
            }
            xp
        } else if yc == 4 {
            // 3-line: [−¼, ½, −¼] over the line before, this one, the one after
            fetch(-dly, xp, xt);
            fetch(dly, xn, xt);
            for ((q, &c), &nn) in xp.iter_mut().zip(x).zip(xn.iter()) {
                *q = 0.5 * c - 0.25 * (*q + nn);
            }
            xp
        } else {
            if adaptive {
                fetch(-dly, xp, xt);
                fetch(dly, xn, xt);
            }
            x
        };
        pm.lap(41, "dl fetch");
        c.resize(nc, 0.0);
        fir(cin, &self.bpf, c);
        if adaptive {
            // adaptive 3-line comb: band-passed line before / after; where
            // one of them does not match this line's chroma (a vertical
            // colour edge) the other one is used, where both match the
            // 3-line average. Match = |this + that| (chroma inverts from
            // line to line), smoothed over one subcarrier cycle.
            bp.resize(nc, 0.0);
            bn.resize(nc, 0.0);
            fir(xp, &self.bpf, bp);
            fir(xn, &self.bpf, bn);
            let cyc = (std.fs / std.fsc).round().max(1.0) as usize;
            let (mut su, mut sd) = (0.0f32, 0.0f32);
            eu.resize(nc, 0.0);
            ed.resize(nc, 0.0);
            for j in 0..nc {
                su += (c[j] + bp[j]).abs();
                sd += (c[j] + bn[j]).abs();
                if j >= cyc {
                    su -= (c[j - cyc] + bp[j - cyc]).abs();
                    sd -= (c[j - cyc] + bn[j - cyc]).abs();
                }
                eu[j] = su.max(0.0);
                ed[j] = sd.max(0.0);
            }
            let h = cyc / 2;
            for j in 0..nc {
                let k = (j + h).min(nc - 1);
                let (u, d) = (eu[k], ed[k]);
                let wu = (d + 1e-6) / (u + d + 2e-6);
                c[j] = wu * 0.5 * (c[j] - bp[j]) + (1.0 - wu) * 0.5 * (c[j] - bn[j]);
            }
        }
        pm.lap(27, "dl bpf");
        // c[j] <-> absolute sample ca + j
        let ca = i0 - cm as i64;
        let agc = l.agc;
        let vb = cf.v_black;
        let span = std.v_white - vb;
        yv.clear();
        // ((v0.8.157) the luma maps read slices of length nc taken first — no bounds checks
        // per sample, so they vectorise; the same expressions, the division kept: x / span
        // is not x · (1 / span))
        let lum = |v: f32| ((v - l.clamp) * agc - vb) / span;
        match yc {
            _ if svideo => yv.extend(x[mb..mb + nc].iter().map(|&v| lum(v))),
            // no trap (the chroma stays in the luma) / ceramic trap (finite
            // depth, its own width and tuning), then the luma amplifier's
            // roll-off (the resonator and the roll-off settle over the
            // fetched lead-in before the picture)
            2 | 3 => {
                lx.clear();
                if yc == 3 {
                    let mut bq = self.trap_bq;
                    let k = cf.trap_k;
                    lx.extend(x.iter().map(|&v| v - k * bq.tick(v)));
                } else {
                    lx.extend_from_slice(x);
                }
                if let Some(mut lp) = self.y_roll {
                    lp.process(lx);
                }
                yv.extend(lx[mb..mb + nc].iter().map(|&v| lum(v)));
            }
            // notch: the luma trap (4th-order band-stop, causal: it rings
            // after an edge, settled over the lead-in before the picture)
            0 => {
                // (the causal FIR needs its own history: fetched from
                // len − 1 samples before x)
                // ((v0.8.157) only the nc outputs read, lx[mb..mb + nc], from the samples they
                // take — before, all nx = nc + 2·mb: every output is its own sum, the same bits)
                let nh = self.notch.len();
                xt.resize(nc + nh - 1, 0.0);
                self.range(xa - (nh as i64 - 1) + mb as i64, xt);
                lx.resize(nc, 0.0);
                fir(xt, &self.notch, lx);
                yv.extend(lx[..nc].iter().map(|&v| lum(v)));
            }
            // combs: composite − the comb's band-passed chroma
            _ => yv.extend(x[mb..mb + nc].iter().zip(&c[..nc]).map(|(&v, &cv)| lum(v - cv))),
        };
        let peaked: Vec<f32>;
        let (y, y_off): (&[f32], usize) = if cf.peaking > 0.0 {
            peaked = self.peak(yv);
            (&peaked, mp)
        } else {
            (yv, 0)
        };

        pm.lap(28, "dl luma");
        // the colour oscillator: the nominal subcarrier grid (tables) turned
        // by its phase at ca, and — off frequency (crystal error, a source
        // off frequency the loop follows) — advancing against the grid by
        // dw per sample (no hue ramp along the line)
        let ph0 = 2.0 * PI * self.lo_phase(ca) + l.ph + l.dw * (ca as f64 - l.t);
        // (turning by under 2e-3 rad (0.1°) over the line: a fixed phase,
        // the one at the middle, ≤ 0.06° off; else the LO per sample)
        let ramp = (l.dw * nc as f64).abs() >= 2e-3;
        let (s0, c0) = {
            let p = if ramp { ph0 } else { ph0 + 0.5 * l.dw * nc as f64 };
            (p.sin() as f32, p.cos() as f32)
        };
        if ramp {
            // (the offset turned in by a recursive rotation)
            los.resize(nc, 0.0);
            loc.resize(nc, 0.0);
            let (sw, cw) = l.dw.sin_cos();
            let (mut s0, mut c0) = ph0.sin_cos();
            for j in 0..nc {
                let (sb, cb) = (self.base_s[j] as f64, self.base_c[j] as f64);
                los[j] = (s0 * cb + c0 * sb) as f32;
                loc[j] = (c0 * cb - s0 * sb) as f32;
                (s0, c0) = (s0 * cw + c0 * sw, c0 * cw - s0 * sw);
            }
        }
        let (los, loc): (&[f32], &[f32]) = (los, loc);
        du.resize(nc, 0.0);
        dv.resize(nc, 0.0);
        // ((v0.8.157) every array of the products below as a slice of length nc, taken once:
        // the loops then have no bounds checks and vectorise — the same expressions)
        let (c, bs_, bc_): (&[f32], &[f32], &[f32]) = (&c[..nc], &self.base_s[..nc], &self.base_c[..nc]);
        let (du, dv) = (&mut du[..nc], &mut dv[..nc]);
        let (los, loc) = if ramp { (&los[..nc], &loc[..nc]) } else { (los, loc) };
        let (sr, cr) = (l.rot.sin() as f32, l.rot.cos() as f32);
        if dm {
            // two detectors at their own angles (hue rotation and PAL
            // V-switch folded in): d_k = g_k (U cos a_k + V sin a_k) of the
            // rotated chroma = a mix of the sin / cos products; each
            // channel then gets its own low-pass
            let vs = l.vsw;
            let co = |k: usize| {
                let (sa, ca_) = (cf.dm_ang[k].sin() as f32, cf.dm_ang[k].cos() as f32);
                let g = 2.0 * cf.dm_gain[k] as f32;
                (g * (cr * ca_ + vs * sr * sa), g * (-sr * ca_ + vs * cr * sa))
            };
            let ((p1, q1), (p2, q2)) = (co(0), co(1));
            if ramp {
                for j in 0..nc {
                    let sn = c[j] * los[j];
                    let cs = c[j] * loc[j];
                    du[j] = p1 * sn + q1 * cs;
                    dv[j] = p2 * sn + q2 * cs;
                }
            } else {
                for j in 0..nc {
                    let (sb, cb) = (bs_[j], bc_[j]);
                    let sn = c[j] * (s0 * cb + c0 * sb);
                    let cs = c[j] * (c0 * cb - s0 * sb);
                    du[j] = p1 * sn + q1 * cs;
                    dv[j] = p2 * sn + q2 * cs;
                }
            }
        } else if ramp {
            for j in 0..nc {
                du[j] = 2.0 * c[j] * los[j];
                dv[j] = 2.0 * c[j] * loc[j];
            }
        } else {
            for j in 0..nc {
                let (sb, cb) = (bs_[j], bc_[j]);
                let sn = s0 * cb + c0 * sb;
                let cs = c0 * cb - s0 * sb;
                du[j] = 2.0 * c[j] * sn;
                dv[j] = 2.0 * c[j] * cs;
            }
        }
        pm.lap(29, "dl demod");
        let nu = nc - 2 * ml;
        u.resize(nu, 0.0);
        v.resize(nu, 0.0);
        if dm {
            fir(du, &self.dm_lp[0], u);
            fir(dv, &self.dm_lp[1], v);
        } else {
            fir2(du, dv, &self.lpf, u, v);
        }
        let (u, v): (&[f32], &[f32]) = (u, v);
        pm.lap(25, "dl lpf");

        // (the chroma through the sync AGC as the burst the ACC read:
        // composite only, see `line_params`)
        let cg = if svideo { l.acc } else { l.acc * agc } / span;
        let base = p0 - ca as f64;
        let (yo, uo) = (y_off as f64, ml as f64);
        let plain = !dm && cf.ft_mode == 0 && cf.y_delay == 0.0;
        // the luma at the pixels: band-limited interpolation (flat to
        // 5 MHz; a linear one's sinc² lost 1.3 dB at 3 MHz, 2.6 at 4.2);
        // late by y_delay: the luma from earlier on the line
        yi.resize(w, 0.0);
        self.sinc_y.line(y, base - yo - ydl, step, yi);
        let yi: &[f32] = yi;
        let yuv = if plain {
            // per pixel: its position, the colour's interpolations (the
            // same arithmetic as the general path below), hue rotation and
            // gain — one pass, no position arrays
            (0..w)
                .map(|px| {
                    let pos = base + px as f64 * step;
                    let (ur, vr) = ntsc_base::dsp::lerp2_at(u, v, pos - uo);
                    [yi[px], (ur * cr - vr * sr) * cg, (ur * sr + vr * cr) * cg * l.vsw]
                })
                .collect()
        } else {
            let m = cf.dm_mat;
            let ft = Flesh::new(cf);
            let mut yuv = (0..w)
                .map(|px| {
                    let pos = base + px as f64 * step;
                    let yy = yi[px];
                    let (ur, vr) = ntsc_base::dsp::lerp2_at(u, v, pos - uo);
                    let (uu, vv) = if dm {
                        ((m[0][0] * ur + m[0][1] * vr) * cg, (m[1][0] * ur + m[1][1] * vr) * cg)
                    } else {
                        ((ur * cr - vr * sr) * cg, (ur * sr + vr * cr) * cg * l.vsw)
                    };
                    [yy, uu, vv]
                })
                .collect::<Vec<_>>();
            if let Some(f) = ft {
                // (its own loop: branch-free, vectorises)
                for p in yuv.iter_mut() {
                    let (uu, vv) = f.apply(p[1], p[2]);
                    p[1] = uu;
                    p[2] = vv;
                }
            }
            yuv
        };
        pm.lap(15, "dl resample");
        LineOut { yuv, secam_db: None }
    }

    /// Component (Y'PbPr) or RGB line: no subcarrier; every wire is clamped at
    /// its back porch and sampled directly (levels 0..700 mV). Component Y
    /// goes through the luma peaking (sets with YPbPr inputs switch them
    /// onto the YUV path ahead of the picture-improvement stage — TDA4670 /
    /// TDA9178 style, between the decoder and the RGB processor); SCART RGB
    /// is inserted after it, in the RGB processor (TDA3505 / TDA4580): no
    /// peaking. The luma delay (`y_delay`) matches the chroma filters'
    /// delay on composite / S-Video only: no effect here (Pb / Pr arrive
    /// with Y).
    fn decode_line_rgb_like(&self, l: &LineParams) -> LineOut {
        let std = &self.std;
        let w = std.width;
        let step = std.fs / std.pix_rate;
        let p0 = l.t + std.pix_start * std.fs;
        let i0 = p0.floor() as i64 - 6;
        let n = (w as f64 * step).ceil() as usize + 12;
        let agc = l.agc;
        let (pa, pb) = self.clamp_window();
        let rgb = self.input == Input::Rgb;
        // (component Y peaked: fetched with the peaking filter's margin;
        // the detail signal has no DC, so peaking before the clamp is the
        // same as after it)
        let mp = if self.cfg.peaking > 0.0 && !rgb { self.peak_d.len() / 2 } else { 0 };
        let mut prim = vec![0.0f32; n + 2 * mp];
        self.range(i0 - mp as i64, &mut prim);
        if mp > 0 {
            prim = self.peak(&prim);
        }
        let mut a1 = vec![0.0f32; n];
        let mut a2 = vec![0.0f32; n];
        self.range_aux(0, i0, &mut a1);
        self.range_aux(1, i0, &mut a2);
        // the wires without sync: back-porch clamped (`clamp_pass`; a line
        // it did not see: its own porch)
        let porch = |i: usize| -> f32 {
            let (a, b) = ((l.t + pa) as u64, (l.t + pb) as u64);
            if b <= a {
                return 0.0;
            }
            (a..b).map(|k| self.at_aux(i, k)).sum::<f32>() / (b - a) as f32
        };
        let (c1, c2) = match self.clamp_of(l.t) {
            Some(v) => (v[1], v[2]),
            None => (porch(0), porch(1)),
        };
        let k = agc / 0.7;
        let base = p0 - i0 as f64;
        // (every wire at full bandwidth: band-limited interpolation)
        let (mut ip, mut i1, mut i2) = (vec![0.0f32; w], vec![0.0f32; w], vec![0.0f32; w]);
        self.sinc_y.line3([&prim, &a1, &a2], base, step, [&mut ip, &mut i1, &mut i2]);
        let yuv = (0..w)
            .map(|px| {
                let p = (ip[px] - l.clamp) * k;
                let x1 = (i1[px] - c1) * k;
                let x2 = (i2[px] - c2) * k;
                if rgb {
                    // prim = G, aux0 = R, aux1 = B
                    let (r, g, b) = (x1, p, x2);
                    let y = 0.299 * r + 0.587 * g + 0.114 * b;
                    [y, 0.492 * (b - y), 0.877 * (r - y)]
                } else {
                    // Pb = (B'-Y')/1.772, Pr = (R'-Y')/1.402 (normalised)
                    [p, 0.492 * 1.772 * x1, 0.877 * 1.402 * x2]
                }
            })
            .collect();
        LineOut { yuv, secam_db: None }
    }

    /// SECAM line: luma via chroma trap; chroma via bell filter, quadrature
    /// FM discriminator (amplitude-normalised = limiter), LF de-emphasis.
    /// SECAM FM decoding of one or two lines (`ls`, consecutive). The two
    /// lines' serial IIR chains (bell filter + oscillator, de-emphasis) run
    /// interleaved in one loop, so the CPU overlaps them; every line gets
    /// exactly the arithmetic it would get alone.
    fn decode_lines_secam(&self, ls: &[LineParams]) -> Vec<LineOut> {
        let g = self.secam_geom();
        let fronts: Vec<SecamFront> = ls.iter().map(|l| self.secam_front(&g, l)).collect();
        let chroma: Vec<&SecamFront> = fronts.iter().filter(|f| f.db.is_some()).collect();
        let mut dls: Vec<Vec<f32>> = match chroma.len() {
            2 => self.secam_chroma::<2>(&g, [chroma[0], chroma[1]]).into(),
            1 => self.secam_chroma::<1>(&g, [chroma[0]]).into(),
            _ => Vec::new(),
        };
        dls.reverse();
        fronts.iter().map(|f| self.secam_back(&g, f, if f.db.is_some() { dls.pop() } else { None })).collect()
    }

    /// Net luma delay (samples, + = late) on the current input: the set's
    /// error `y_delay` less the luma filters' delay its delay line takes out.
    fn y_net(&self) -> f64 {
        self.cfg.y_delay - if self.input == Input::SVideo { 0.0 } else { self.y_comp }
    }

    /// Line geometry of the SECAM decoder (the same on every line).
    fn secam_geom(&self) -> SecamGeom {
        let std = &self.std;
        let fs = std.fs;
        let w = std.width;
        // (no fetch margin around the line: the luma filters are causal and
        // settle over the lead-in, the notch fetches its own history)
        let mb = 0;
        let mp = self.peak_d.len() / 2;
        let mh = self.hilb.len() / 2;
        let ml = self.secam_lpf.len() / 2;
        let step = fs / std.pix_rate;
        let n = (w as f64 * step).ceil() as usize + 12;
        let pre = (2.5e-6 * fs) as usize + mh + ml; // bell filter settling + filter margins
        // (the luma delay error and the luma filters' compensation reach
        // further along the line)
        let yd = self.y_net().abs().ceil() as usize;
        let cm = (mp + yd).max(pre);
        // the colour is read bell_gd later than the luma (the luma delay
        // line): margin for it, or the right-hand pixels hold the last value
        let bell_gd = secam_chroma_delay(fs, std.secam_fob, std.secam_for);
        let post = (mp + yd).max(mh + ml + 2 + bell_gd[0].max(bell_gd[1]).ceil() as usize);
        let nc = cm + n + post;
        SecamGeom { mb, mp, mh, ml, step, cm, bell_gd, nc, nq: nc - 2 * mh }
    }

    /// Luma (trap, peaking) and the bell filter's input of one line.
    fn secam_front(&self, g: &SecamGeom, l: &LineParams) -> SecamFront {
        let std = &self.std;
        let fs = std.fs;
        let (mb, nc) = (g.mb, g.nc);
        let p0 = l.t + std.pix_start * fs;
        let i0 = p0.floor() as i64 - 6;
        let nx = nc + 2 * mb;
        let ca = i0 - g.cm as i64;
        let mut x = vec![0.0f32; nx];
        self.range(ca - mb as i64, &mut x);
        let agc = l.agc;
        let vb = self.cfg.v_black;
        let span = std.v_white - vb;
        // S-Video: luma has no subcarrier to trap, the FM chroma is on C (no DC)
        let sv = self.input == Input::SVideo;
        let yv: Vec<f32> = if sv {
            (0..nc).map(|j| ((x[j + mb] - l.clamp) * agc - vb) / span).collect()
        } else {
            // the luma trap as on NTSC / PAL (`yc`), at the bell's centre
            // (combs: none in SECAM, the notch; status says so)
            let lx: Vec<f32> = match self.cfg.yc {
                // no trap (the FM carrier stays in the luma: moving dots,
                // brightest on saturated colours where the bell
                // pre-emphasis lifts it) / ceramic trap, then the luma
                // amplifier's roll-off (settled over the lead-in)
                yc @ (2 | 3) => {
                    let mut lx: Vec<f32> = if yc == 3 {
                        let mut bq = self.trap_bq;
                        let k = self.cfg.trap_k;
                        x.iter().map(|&v| v - k * bq.tick(v)).collect()
                    } else {
                        x.clone()
                    };
                    if let Some(mut lp) = self.y_roll {
                        lp.process(&mut lx);
                    }
                    lx
                }
                // notch: the 4th-order LC band-stop (causal FIR with its
                // own history: from len − 1 samples before x)
                _ => {
                    let nh = self.notch.len();
                    let mut xt = vec![0.0f32; nx + nh - 1];
                    self.range(ca - mb as i64 - (nh as i64 - 1), &mut xt);
                    let mut lx = vec![0.0f32; nx];
                    fir(&xt, &self.notch, &mut lx);
                    lx
                }
            };
            (0..nc).map(|j| ((lx[j + mb] - l.clamp) * agc - vb) / span).collect()
        };
        let (y, y_off) = if self.cfg.peaking > 0.0 { (self.peak(&yv), g.mp) } else { (yv, 0) };
        let base = p0 - ca as f64;
        let xc: Vec<f32> = match l.secam_db {
            None => Vec::new(),
            Some(_) if sv => {
                let mut xc = vec![0.0f32; nc];
                self.range_aux(0, ca, &mut xc);
                xc
            }
            Some(_) => (0..nc).map(|j| x[j + mb] - l.clamp).collect(),
        };
        SecamFront { y, y_off, base, xc, db: l.secam_db }
    }

    /// The FM chroma of K lines (K = 1 or 2) up to the low-passed
    /// discriminator output (Db or Dr), the serial filters interleaved.
    fn secam_chroma<const K: usize>(&self, g: &SecamGeom, fr: [&SecamFront; K]) -> [Vec<f32>; K] {
        let std = &self.std;
        let fs = std.fs;
        let (nc, nq, mh, ml) = (g.nc, g.nq, g.mh, g.ml);
        // the local oscillator at the Db/Dr rest frequency (a recursive
        // rotation with no data dependence: generated inside the bell loop
        // below, where its chain overlaps the filter's)
        let fdf = fr.map(|f| if f.db == Some(true) { (std.secam_fob, std.secam_dfob) } else { (std.secam_for, std.secam_dfor) });
        let rot = fdf.map(|(f0, _)| {
            let w0 = 2.0 * PI * f0 / fs;
            (w0.cos(), -w0.sin())
        });
        let mut lr = [1.0f64; K];
        let mut li = [0.0f64; K];
        let mut lo_r: [Vec<f32>; K] = std::array::from_fn(|_| vec![0.0f32; nq]);
        let mut lo_i: [Vec<f32>; K] = std::array::from_fn(|_| vec![0.0f32; nq]);
        let mut cb: [Vec<f32>; K] = std::array::from_fn(|_| vec![0.0f32; nc]);
        let bell = Biquad::secam_bell(SECAM_BELL_F, SECAM_BELL_Q, fs);
        // (the bell is a band-pass, b1 = 0: Biquad::tick less its 0·x term,
        // which changes at most the sign of an exact-zero output)
        let (b0, b2, a1, a2) = (bell.b0, bell.b2, bell.a1, bell.a2);
        debug_assert!(bell.b1 == 0.0);
        let (mut z1, mut z2) = ([0.0f32; K], [0.0f32; K]);
        let xc = fr.map(|f| &f.xc[..nc]);
        for j in 0..nc {
            for q in 0..K {
                let xv = xc[q][j];
                let yv = b0 * xv + z1[q];
                z1[q] = z2[q] - a1 * yv;
                z2[q] = b2 * xv - a2 * yv;
                cb[q][j] = yv;
            }
            if j < nq {
                for q in 0..K {
                    lo_r[q][j] = lr[q] as f32;
                    lo_i[q][j] = li[q] as f32;
                    let (sc, ss) = rot[q];
                    let (nr, ni) = (lr[q] * sc - li[q] * ss, lr[q] * ss + li[q] * sc);
                    lr[q] = nr;
                    li[q] = ni;
                }
            }
        }
        // Mix the analytic signal down by the rest frequency, then measure the
        // phase step between samples (small angles -> accurate, cheap atan2).
        // Array passes: the mix and the phase steps are independent per
        // sample (vectorised, branch-free); only the de-emphasis IIR is serial.
        let mut d: [Vec<f32>; K] = std::array::from_fn(|_| vec![0.0f32; nq]);
        let mut q = vec![0.0f32; nq];
        let mut br = vec![0.0f32; nq];
        let mut bi = vec![0.0f32; nq];
        for k in 0..K {
            fir(&cb[k], &self.hilb, &mut q);
            let iv = &cb[k][mh..mh + nq];
            let (lor, loi) = (&lo_r[k], &lo_i[k]);
            for j in 0..nq {
                let (zr, zi) = (iv[j], q[j]);
                br[j] = zr * lor[j] - zi * loi[j];
                bi[j] = zr * loi[j] + zi * lor[j];
            }
            let kd = (fs / (2.0 * PI * fdf[k].1)) as f32;
            let dk = &mut d[k];
            // (sample 0: the previous one is 0 -> no phase step, d = 0)
            for j in 1..nq {
                // conj(prev) * cur
                let (pr, pi) = (br[j - 1], bi[j - 1]);
                let cr = pr * br[j] + pi * bi[j];
                let ci = pr * bi[j] - pi * br[j];
                let dv = if cr * cr + ci * ci > 1e-12 { atan2_sel(ci, cr) * kd } else { 0.0 };
                dk[j] = dv.clamp(-2.5, 2.5);
            }
        }
        // de-emphasis, first order (Biquad::tick less its zero b2 / a2
        // terms), K lines interleaved
        let de = Biquad::lead_lag(255e3, 85e3, fs);
        debug_assert!(de.b2 == 0.0 && de.a2 == 0.0);
        let (e0, e1, ea1) = (de.b0, de.b1, de.a1);
        let mut ez = [0.0f32; K];
        for j in 0..nq {
            for k in 0..K {
                let xv = d[k][j];
                let yv = e0 * xv + ez[k];
                ez[k] = e1 * xv - ea1 * yv;
                d[k][j] = yv;
            }
        }
        let nd = nq - 2 * ml;
        d.map(|dk| {
            let mut dl = vec![0.0f32; nd];
            fir(&dk, &self.secam_lpf, &mut dl);
            dl
        })
    }

    /// Pixels of one line: luma, and the colour difference when decoded.
    fn secam_back(&self, g: &SecamGeom, f: &SecamFront, dl: Option<Vec<f32>>) -> LineOut {
        let w = self.std.width;
        let step = g.step;
        // the luma at the pixels (less the peaking delay; late by y_delay:
        // the luma from earlier on the line), band-limited
        let mut yy = vec![0.0f32; w];
        let yo = f.y_off as f64 + self.y_net();
        let Some(dl) = dl else {
            self.sinc_y.line(&f.y, f.base - yo, step, &mut yy);
            let yuv = yy.iter().map(|&v| [v, 0.0, 0.0]).collect();
            return LineOut { yuv, secam_db: None };
        };
        // the receiver's luma delay line matches the chroma path's delay
        // (the bell filter's, for this line's carrier: `secam_chroma_delay`)
        let d_off = (g.mh + g.ml) as f64 - g.bell_gd[if f.db == Some(true) { 0 } else { 1 }];
        let pd: Vec<f64> = (0..w).map(|px| f.base + px as f64 * step - d_off).collect();
        let mut dd = vec![0.0f32; w];
        // (luma band-limited; the colour difference is narrow: linear)
        self.sinc_y.line(&f.y, f.base - yo, step, &mut yy);
        lerp_many(&dl, &pd, &mut dd);
        let yuv = yy.iter().zip(&dd).map(|(&a, &b)| [a, b, 0.0]).collect();
        LineOut { yuv, secam_db: f.db }
    }
}

/// Per-worker row buffers of the RGB row conversion.
#[derive(Default)]
struct RowScratch {
    ys: Vec<f32>,
    us: Vec<f32>,
    vs: Vec<f32>,
    packed: Vec<u32>,
    /// R, G, B (0…1, clipped) with the CRT driver's lead-in, and its output.
    rgb: [Vec<f32>; 3],
    acc: Vec<f32>,
    /// (v0.8.157) `shift_row`'s copy of the row.
    tmp: Vec<f32>,
}

/// Per-worker scratch of `decode_line` (no allocations per line: the
/// buffers keep their capacity from line to line).
#[derive(Default)]
struct DlScratch {
    x: Vec<f32>,
    xp: Vec<f32>,
    xn: Vec<f32>,
    xt: Vec<f32>,
    c: Vec<f32>,
    yv: Vec<f32>,
    lx: Vec<f32>,
    du: Vec<f32>,
    dv: Vec<f32>,
    u: Vec<f32>,
    v: Vec<f32>,
    bp: Vec<f32>,
    bn: Vec<f32>,
    eu: Vec<f32>,
    ed: Vec<f32>,
    los: Vec<f32>,
    loc: Vec<f32>,
    /// the line's luma at the pixel positions
    yi: Vec<f32>,
}

/// `out[j]` = `buf`'s sample at absolute a + j (`buf` holding the samples from absolute `bs`
/// on), 0 outside it. ((v0.8.157) the zeros written only outside the copied span — before,
/// the whole of `out` zeroed first, then the span copied over it: the same values.)
fn copy_padded(buf: &[f32], bs: u64, a: i64, out: &mut [f32]) {
    let bs = bs as i64;
    let n = buf.len() as i64;
    let len = out.len() as i64;
    let lo = (bs - a).clamp(0, len) as usize;
    let hi = (bs + n - a).clamp(0, len) as usize;
    if hi > lo {
        let s = (a + lo as i64 - bs) as usize;
        out[..lo].fill(0.0);
        out[lo..hi].copy_from_slice(&buf[s..s + (hi - lo)]);
        out[hi..].fill(0.0);
    } else {
        out.fill(0.0);
    }
}

/// (v0.8.157) The sync slicer's running values `slice_quiet` carries on (`slice_sync`'s
/// locals of the same names).
#[derive(Clone, Copy)]
struct Quiet {
    acc: f32,
    acc_c: f32,
    vmin: f32,
    lmin: f32,
    vsum: f64,
    ndeep: usize,
    vint: f32,
}

/// (v0.8.157) What stays fixed over a run of quiet samples: the filters' lengths (as f32),
/// the deep level, the slicing level ∓ the hysteresis (`thr − hyst`, `thr + hyst`: the
/// same subtractions the loop makes per sample), the V integrator's arming and rate.
struct QuietK {
    nbf: f32,
    ncf: f32,
    deep: f32,
    lo: f32,
    hi: f32,
    armed: bool,
    va: f32,
}

/// (v0.8.157) `slice_sync`'s quiet samples: `xs` the samples in, `os` / `oc` those leaving
/// the noise filter / the clamp's own filter (OWN_C) at the same time; BELOW: the slicer is
/// in a pulse. Each sample gets the loop's arithmetic, in its order — the box sums, the
/// filtered value, its minima, the deep count and sum, the V integrator (in a pulse
/// vint + va·(1 − vint); outside it vint − va·vint, which is the loop's vint + va·(0 − vint)
/// bit for bit: 0 − x is −x exactly for x ≠ 0, a product's rounding is symmetric and
/// x + (−y) is x − y; vint = ±0 gives +0 both ways) — until a sample has more to do: the
/// slicer crossing out of its state (v < thr − hyst outside a pulse, v > thr + hyst in one)
/// or the integrator triggering (armed, > 0.6) or re-arming (< 0.3). That sample is left
/// untouched (the loop takes it whole). Returns the samples taken. (The caller keeps line
/// ends out of the run.)
#[inline(always)]
fn slice_quiet<const OWN_C: bool, const BELOW: bool>(xs: &[f32], os: &[f32], oc: &[f32], k: &QuietK, st: &mut Quiet) -> usize {
    let n = xs.len();
    let (os, oc) = (&os[..n], if OWN_C { &oc[..n] } else { oc });
    let mut s = *st;
    for i in 0..n {
        let x = xs[i];
        let acc = s.acc + (x - os[i]);
        let v = acc / k.nbf;
        let acc_c = if OWN_C { s.acc_c + (x - oc[i]) } else { s.acc_c };
        let vint = if BELOW { s.vint + k.va * (1.0 - s.vint) } else { s.vint - k.va * s.vint };
        let cross = if BELOW { v > k.hi } else { v < k.lo };
        let trig = if k.armed { vint > 0.6 } else { vint < 0.3 };
        if cross | trig {
            *st = s;
            return i;
        }
        s.acc = acc;
        s.vmin = s.vmin.min(v);
        if OWN_C {
            s.acc_c = acc_c;
            s.lmin = s.lmin.min(acc_c / k.ncf);
        } else {
            s.lmin = s.lmin.min(v);
        }
        s.ndeep += (v < k.deep) as usize;
        s.vsum += v as f64;
        s.vint = vint;
    }
    *st = s;
    n
}

/// Shift a row right by `d` pixels (band-limited interpolation; the edge
/// pixel repeats where the shift uncovers the row). ((v0.8.157) `tmp`: the
/// row's copy, a scratch kept by the worker; `line_unit`: `line` with step 1,
/// the same bits, the inner pixels side by side.)
fn shift_row(r: &mut [f32], d: f32, tmp: &mut Vec<f32>) {
    let n = r.len();
    if n < 2 {
        return;
    }
    tmp.clear();
    tmp.extend_from_slice(r);
    // (band-limited, as the decoder's resampling: no softening)
    ntsc_base::dsp::sinc().line_unit(tmp, -(d as f64), r);
}

/// Flesh-tone correction after the demodulator (precomputed per line).
/// Hues are measured from the flesh axis: the window mode pulls the hues
/// within ±range toward the axis (most at the axis, nothing at the
/// window's edge; RCA's restricted-range hue corrector, US3996608). The
/// whole-circle mode (auto tint) is the linear one of the 70s sets
/// (demodulator angles spread, the Q-like component reduced): the colour
/// across the flesh axis line is scaled by `q` = 1 − 0.7·strength, so every
/// hue moves toward the axis or toward its opposite (−I: cyan-blue) —
/// oranges and magentas toward flesh, greens toward cyan / blue, blues
/// toward cyan — and the colours across the axis (purple, yellow-green)
/// lose saturation; the circle never collapses (q ≥ 0.3).
struct Flesh {
    whole: bool,
    /// across-axis gain of the whole-circle mode
    q: f32,
    k: f32,
    range: f32,
    sat: f32,
    sa: f32,
    ca: f32,
}

impl Flesh {
    fn new(c: &Cfg) -> Option<Flesh> {
        (c.ft_mode != 0 && (c.ft_k > 0.0 || c.ft_sat != 0.0)).then(|| Flesh {
            whole: c.ft_mode == 2,
            q: 1.0 - 0.7 * c.ft_k,
            k: c.ft_k,
            range: c.ft_range,
            sat: c.ft_sat,
            sa: c.ft_axis.sin(),
            ca: c.ft_axis.cos(),
        })
    }

    /// Window: rotate (u, v) by the hue change (never more than 90°: sin /
    /// cos by short polynomials) and scale the saturation; no branches.
    /// Whole circle: scale the across-axis component.
    #[inline(always)]
    fn apply(&self, u: f32, v: f32) -> (f32, f32) {
        // axis coordinates: a along the flesh axis, b across it
        let a = u * self.ca + v * self.sa;
        let b = -u * self.sa + v * self.ca;
        if self.whole {
            // (corrected: by how much of the colour lies across the axis)
            let m2 = a * a + b * b;
            let wgt = if m2 > 1e-12 { b * b / m2 } else { 0.0 };
            let g = (1.0 + self.sat * wgt).max(0.0);
            let b = b * self.q;
            return ((a * self.ca - b * self.sa) * g, (a * self.sa + b * self.ca) * g);
        }
        let d = atan2_sel(b, a);
        let ad = d.abs();
        // how far the hue moves toward the axis (≥ 0) and how much the
        // colour counts as corrected (0…1)
        let wgt = (1.0 - ad / self.range).max(0.0);
        let dd = self.k * wgt * ad;
        // (toward the axis: against the sign of d)
        let r = -dd.copysign(d);
        // sin / cos for |r| ≤ π/2 (error < 1e-5)
        let r2 = r * r;
        let sn = r * (1.0 + r2 * (-1.0 / 6.0 + r2 * (1.0 / 120.0 + r2 * (-1.0 / 5040.0 + r2 / 362_880.0))));
        let cs = 1.0 + r2 * (-0.5 + r2 * (1.0 / 24.0 + r2 * (-1.0 / 720.0 + r2 * (1.0 / 40_320.0 - r2 / 3_628_800.0))));
        let g = (1.0 + self.sat * wgt).max(0.0);
        ((u * cs - v * sn) * g, (u * sn + v * cs) * g)
    }
}

/// SECAM decoder line geometry (samples).
struct SecamGeom {
    mb: usize,
    mp: usize,
    mh: usize,
    ml: usize,
    step: f64,
    cm: usize,
    /// Chroma path delay to compensate (samples): Db, Dr lines.
    bell_gd: [f64; 2],
    nc: usize,
    nq: usize,
}

/// One SECAM line after the luma path: luma samples, their peaking offset,
/// the first pixel's position, the bell filter's input (empty without
/// colour) and which colour difference the line carries.
struct SecamFront {
    y: Vec<f32>,
    y_off: usize,
    base: f64,
    xc: Vec<f32>,
    db: Option<bool>,
}

/// SECAM ident discriminator on one line's back porch: `x` (from just after
/// the sync, clamped) through the bell, then the frequency over the gate
/// (from `skip` on): cos ω = Σ x(k)·(x(k−1) + x(k+1)) / 2Σ x(k)² (exact for
/// a tone, amplitude-independent like a limiter + discriminator; noise
/// reads the bell's centre), and the carrier's amplitude (V peak).
fn secam_porch(x: &mut [f32], skip: usize, bell: Biquad, fs: f64) -> Option<(f64, f64)> {
    let mut bq = bell;
    for v in x.iter_mut() {
        *v = bq.tick(*v);
    }
    let g = &x[skip..];
    let (mut num, mut den) = (0.0f64, 0.0f64);
    for k in 1..g.len() - 1 {
        let v = g[k] as f64;
        num += v * (g[k - 1] + g[k + 1]) as f64;
        den += v * v;
    }
    if !(den > 1e-12 && num.is_finite() && den.is_finite()) {
        return None;
    }
    let f = (num / (2.0 * den)).clamp(-1.0, 1.0).acos() * fs / (2.0 * PI);
    Some((f, (2.0 * den / (g.len() - 2) as f64).sqrt()))
}

/// The SECAM chroma path's delay at the Db / Dr rest carriers (samples
/// at `fs`), which the luma delay line matches: the bell 1/(1 + j16F)
/// after the transmitter's anti-bell (1 + j16F)/(1 + j1.26F) leaves
/// 1/(1 + j1.26F), whose group delay is 1.26·(1 + f0²/f²)/(ω0·(1 +
/// (1.26F)²)) ≈ 0.09 µs (the bell alone: 2Q/ω0 = 1.19 µs at f0, 1.11 /
/// 0.66 µs at Db / Dr, and less the further the FM swings: no fixed luma
/// delay could match it). Measured on bars and steps: luma / chroma 50 %
/// points within 0.1 µs.
/// Detail signal of the luma peaking (aperture corrector) centred on `f0`:
/// the delay-line corrector y + k·[y − ½(y(t − τ) + y(t + τ))], τ =
/// 1 / (2 f0), boosts 1 + k(1 − cos 2πfτ)/2 — 1 + k at f0, back to 1 at
/// 2 f0 (TDA8366: centre 3 MHz, pre- / overshoot 160 ns wide = τ). Its
/// response repeats at 3 f0 (the delay line is a comb); the corrector's
/// band limit (a low-pass at 2.2 f0 on the detail) leaves ≤ 12 % of that
/// lobe (only within the band for centres below ~2.4 MHz NTSC, 3 MHz
/// PAL). Built in time: ½L(n) − ¼L(n − τ) − ¼L(n + τ), L the low-pass
/// (Kaiser-windowed sinc) at fractional offsets, each summing to 1 (no
/// DC: the peaking keeps the brightness). Symmetric: pre- and overshoot.
fn peaking_detail(f0: f64, fs: f64) -> Vec<f32> {
    // (the delay line's taps from the centre: within the setting's range
    // whatever the caller passes — at ≤ 0.02 MHz the kernel outgrew the
    // line: index out of bounds, at 0 a capacity overflow)
    let f0 = if f0.is_finite() { f0.clamp(1.0e6, 4.0e6) } else { 2.5e6 };
    let tau = fs / (2.0 * f0); // samples
    let fc = (2.2 * f0).min(0.48 * fs) / fs; // cycles per sample
    let wh = (2.6 / (2.0 * fc)).max(5.0); // low-pass half-width (samples)
    let beta = 3.0;
    let i0 = |x: f64| {
        let (mut s, mut t, mut k) = (1.0f64, 1.0f64, 1.0f64);
        while t > 1e-12 * s {
            t *= (x / (2.0 * k)).powi(2);
            s += t;
            k += 1.0;
        }
        s
    };
    let half = (tau + wh).ceil() as i64;
    let lp = |d: f64| -> Vec<f64> {
        let h: Vec<f64> = (-half..=half)
            .map(|n| {
                let t = n as f64 - d;
                let w = i0(beta * (1.0 - (t / wh).powi(2)).max(0.0).sqrt()) / i0(beta);
                let x = 2.0 * fc * t;
                let sinc = if x.abs() < 1e-12 { 1.0 } else { (PI * x).sin() / (PI * x) };
                2.0 * fc * sinc * w
            })
            .collect();
        let s: f64 = h.iter().sum();
        h.into_iter().map(|v| v / s).collect()
    };
    let (l0, lm, lp_) = (lp(0.0), lp(tau), lp(-tau));
    (0..l0.len()).map(|i| (0.5 * l0[i] - 0.25 * (lm[i] + lp_[i])) as f32).collect()
}

fn secam_chroma_delay(fs: f64, fob: f64, fo_r: f64) -> [f64; 2] {
    let f0 = SECAM_BELL_F;
    let k = 1.26;
    let gd = |f: f64| {
        let ff = f / f0 - f0 / f;
        k * (1.0 + (f0 / f).powi(2)) / (2.0 * PI * f0 * (1.0 + (k * ff).powi(2)))
    };
    [gd(fob) * fs, gd(fo_r) * fs]
}

/// Burst PLL coefficients (kp, ki, eps) of the discrete lag-lead loop for
/// a speed `kp` (pole radius √(1 − kp)), damping `zeta` and static gain
/// `kdc` (rad per line per rad): the target poles r·e^{±jθ} of a
/// continuous loop of damping ζ (ωn·T = −ln r / ζ, θ = ωn·T·√(1 − ζ²) ≤ π;
/// ζ ≥ 1: two real poles) give the characteristic's product P and sum Σ:
/// ki = 1 + P − Σ, eps = ki / kdc, kp' = 1 − P − eps. A static gain too low
/// for that speed (kp' < 0: the capacitor would have to leak faster than
/// the loop moves) leaves a plain lag filter (kp' = 0, eps = kp, ki =
/// kp·kdc): slower than asked, the static gain as set, still stable
/// (4 − 2kp − kp·kdc > 0 there).
fn apc_coeffs(kp: f64, zeta: f64, kdc: f64) -> (f64, f64, f64) {
    let r = (1.0 - kp).max(0.0).sqrt();
    let (prod, sum) = if r < 1e-9 {
        (0.0, 0.0)
    } else {
        let a = -r.ln() / zeta;
        if zeta < 1.0 {
            let th = (a * (1.0 - zeta * zeta).sqrt()).min(PI);
            (r * r, 2.0 * r * th.cos())
        } else {
            let d = a * (zeta * zeta - 1.0).sqrt();
            let (p1, p2) = ((-zeta * a + d).exp(), (-zeta * a - d).exp());
            (p1 * p2, p1 + p2)
        }
    };
    let ki = (1.0 + prod - sum).max(1e-9);
    let eps = ki / kdc;
    let kpp = 1.0 - prod - eps;
    if kpp >= 0.0 {
        (kpp, ki, eps)
    } else {
        (0.0, kp * kdc, kp)
    }
}

/// Fast atan2 (polynomial, max error ≈ 2e-4 rad) written with selects
/// instead of branches, for loops that vectorise.
#[inline(always)]
fn atan2_sel(y: f32, x: f32) -> f32 {
    use std::f32::consts::{FRAC_PI_2, PI};
    let ax = x.abs();
    let ay = y.abs();
    let swap = !(ax >= ay);
    let num = if swap { ax } else { ay };
    let den = if swap { ay } else { ax.max(1e-30) };
    let a = num / den;
    let s = a * a;
    let mut r = ((-0.046_496_47 * s + 0.159_314_22) * s - 0.327_622_76) * s * a + a;
    r = if swap { FRAC_PI_2 - r } else { r };
    r = if x < 0.0 { PI - r } else { r };
    if y < 0.0 {
        -r
    } else {
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::standard::{Standard, System};

    /// Encoder → `post` (frame index, composite of that frame) → decoder;
    /// returns the decoder, every field snapshot (the picture rows) and the
    /// status after each frame.
    fn sync_run(
        sys: System,
        pic: impl Fn(usize, usize) -> [u8; 3],
        dec: &[(&str, f32)],
        frames: usize,
        mut post: impl FnMut(usize, &mut Vec<f32>),
    ) -> (Decoder, Vec<Vec<u8>>, Vec<DecoderStatus>) {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(sys);
        let mut e = crate::encoder::Encoder::new(std.clone());
        let mut d = Decoder::new(std.clone());
        let ep = crate::encoder::encoder_params();
        let mut dp = decoder_params();
        for &(k, v) in dec {
            dp.set(k, v);
        }
        d.set_params(&dp);
        let (w, h) = (std.width, std.height);
        let px: Vec<u8> = (0..w * h).flat_map(|i| pic(i % w, i / w)).collect();
        let img = FieldImage::from_rgb8(w, h, &px);
        let mut block = Block::new();
        let (mut out, mut sts) = (Vec::new(), Vec::new());
        for f in 0..frames {
            e.encode_block([&img, &img], &mut block, &ep);
            post(f, &mut block.video);
            d.feed(&block.video.clone());
            out.extend(d.fields_out.drain(..).map(|x| x.0));
            sts.push(d.status);
        }
        (d, out, sts)
    }

    /// Per row: the first black→white crossing (R channel, sub-pixel) in
    /// columns [a, b); NaN where there is none.
    fn row_edges(std: &Standard, f: &[u8], a: usize, b: usize) -> Vec<f64> {
        let w = std.width;
        (0..std.height)
            .map(|r| {
                let px = |x: usize| f[(r * w + x) * 4] as f64;
                (a..b - 1).find(|&x| px(x) < 100.0 && px(x + 1) >= 100.0).map_or(f64::NAN, |x| {
                    x as f64 + (100.0 - px(x)) / (px(x + 1) - px(x))
                })
            })
            .collect()
    }

    /// Item 3: a sync crushed to ~0.1 V on a dark picture (window): the
    /// slicer re-acquires from the sync tip and both sync modes lock with
    /// the picture in place (before: the digital set never locked, the
    /// analog one displaced half the fields).
    #[test]
    fn crushed_sync_on_dark_picture_locks() {
        let std = Standard::new(System::NtscM);
        let (w, h) = (std.width, std.height);
        let win = move |x: usize, y: usize| if (w / 4..3 * w / 4).contains(&x) && (h / 4..3 * h / 4).contains(&y) { [235; 3] } else { [0; 3] };
        for mode in [0.0, 1.0] {
            let (_, r, _) = sync_run(System::NtscM, win, &[("sync_mode", mode)], 8, |_, _| {});
            let e0 = row_edges(&std, r.last().unwrap(), 0, w)[h / 2];
            let (d, f, _) = sync_run(System::NtscM, win, &[("sync_mode", mode)], 40, |_, v| {
                v.iter_mut().for_each(|x| *x = x.max(-0.10));
            });
            let st = d.status;
            assert!(st.v_locked && st.h_lock_ratio > 0.95, "mode {mode}: {st:?}");
            let e = row_edges(&std, f.last().unwrap(), 0, w);
            for r in h / 4 + 4..3 * h / 4 - 4 {
                assert!((e[r] - e0).abs() < 2.0, "mode {mode} row {r}: edge {} vs {e0}", e[r]);
            }
        }
    }

    /// Items 4, 19: the analog set's line oscillator is a flywheel. A 2 µs
    /// time-base step (a VCR head switch) is followed gradually (Fast
    /// sooner, Slow later; the digital set at once); the H hold acts within
    /// a ±5 % hold-in range, beyond it the picture tears and the lock
    /// indicator says so. (Before: AFC gain 1, every line on its own pulse:
    /// no step, Fast = Normal, locked at any hold.)
    #[test]
    fn analog_h_afc_is_a_flywheel_with_a_hold_range() {
        let std = Standard::new(System::NtscM);
        let (w, h) = (std.width, std.height);
        let edge = move |x: usize, _: usize| if x >= w / 2 { [200; 3] } else { [0; 3] };
        // displacement (px) summed over the rows after a 2 µs step in the
        // middle of frame 10's first field
        let step = |dec: &[(&str, f32)]| -> (f64, DecoderStatus) {
            let n = (2e-6 * std.fs).round() as usize;
            let at = (std.samples_per_field() * 0.5) as usize;
            let (d, f, _) = sync_run(System::NtscM, edge, dec, 14, |fr, v| {
                if fr == 10 {
                    v.splice(at..at, std::iter::repeat(0.0).take(n));
                }
            });
            let e0 = row_edges(&std, &f[f.len() - 1], w / 4, 3 * w / 4)[h / 2];
            let disp = f[f.len() - 8..]
                .iter()
                .map(|p| row_edges(&std, p, w / 4, 3 * w / 4).iter().filter(|x| x.is_finite()).map(|x| ((x - e0).abs() - 0.5).max(0.0)).sum::<f64>())
                .fold(0.0, f64::max);
            (disp, d.status)
        };
        // (colour off: the edges are timed on R, and the edge's cross-colour
        // — the chroma band-pass follows the 1.3 MHz bandwidth since v0.8.92
        // — moves them by a pixel from line to line)
        // (digital named: Analog is the default since v0.8.113)
        let (dig, _) = step(&[("sync_mode", 0.0), ("saturation", 0.0)]);
        let (norm, st) = step(&[("sync_mode", 1.0), ("saturation", 0.0)]);
        let (fast, _) = step(&[("sync_mode", 1.0), ("afc_speed", 2.0), ("saturation", 0.0)]);
        let (slow, _) = step(&[("sync_mode", 1.0), ("afc_speed", 1.0), ("saturation", 0.0)]);
        eprintln!("step response (px summed over rows): digital {dig:.1} slow {slow:.1} normal {norm:.1} fast {fast:.1}");
        assert!(st.v_locked && st.h_lock_ratio > 0.95, "{st:?}");
        // (digital: only the line the step falls in)
        assert!(dig < 90.0 && norm > 150.0, "digital {dig} normal {norm}");
        assert!(fast < 0.6 * norm && slow > 1.5 * norm, "slow {slow} normal {norm} fast {fast}");
        // hold-in range ±5 %
        for hold in [-4.0, 4.0] {
            let (d, _, _) = sync_run(System::NtscM, edge, &[("sync_mode", 1.0), ("h_hold", hold)], 8, |_, _| {});
            assert!(d.status.h_lock_ratio > 0.95, "hold {hold}: {:?}", d.status);
        }
        let (d, _, _) = sync_run(System::NtscM, edge, &[("sync_mode", 1.0), ("h_hold", 8.0)], 8, |_, _| {});
        assert!(d.status.h_lock_ratio < 0.3, "hold 8 %: {:?}", d.status);
    }

    /// Item 27: the cheapest separator (sync quality 0) on a perfect signal
    /// keeps the top of the field straight: the half-line equalising pulses
    /// meet the φ1 sawtooth near its zero (before: ±3.3 µs bends).
    #[test]
    fn cheap_separator_keeps_the_field_top_straight() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let w = std.width;
            let edge = move |x: usize, _: usize| if x >= w / 2 { [200; 3] } else { [0; 3] };
            let (_, f, _) = sync_run(sys, edge, &[("sync_mode", 1.0), ("sync_q", 0.0)], 10, |_, _| {});
            for p in &f[f.len() - 2..] {
                let e = row_edges(&std, p, w / 4, 3 * w / 4);
                let mut v: Vec<f64> = e.iter().copied().filter(|x| x.is_finite()).collect();
                v.sort_by(f64::total_cmp);
                let med = v[v.len() / 2];
                for (r, x) in e.iter().enumerate().skip(1).take(std.height / 2) {
                    assert!(!x.is_finite() || (x - med).abs() < 2.0, "{sys:?} row {r}: {x} vs {med}");
                }
            }
        }
    }

    /// Item 28: a better sync separator is never worse: line timing jitter
    /// in white noise (digital: each line on its own edge) does not grow
    /// with the quality (before: quality 1's longer filter jittered most).
    /// Jitter = √cov of a white bar's two edges per row (the edge
    /// estimates' own noise is independent).
    #[test]
    fn better_sync_separator_is_never_worse() {
        let std = Standard::new(System::NtscM);
        let (w, h) = (std.width, std.height);
        let bar = move |x: usize, _: usize| if (w / 3..2 * w / 3).contains(&x) { [200; 3] } else { [0; 3] };
        let jitter = |q: f32| {
            let mut rng = Rng(0x5EED_0000_0000_0028);
            // (colour off: the edges are read on R, which the chroma noise of
            // the 1.3 MHz chroma channel would scatter)
            let (_, f, _) = sync_run(System::NtscM, bar, &[("sync_q", q), ("saturation", 0.0)], 10, |_, v| {
                v.iter_mut().for_each(|x| *x += 0.1 * rng.gauss());
            });
            let p = f.last().unwrap();
            // count-based edge estimates in ±40 px windows (robust to noise)
            let est = |c: usize, rising: bool| -> Vec<f64> {
                (h / 8..7 * h / 8)
                    .map(|r| {
                        let n = (c - 40..c + 40).filter(|&x| p[(r * w + x) * 4] > 100).count() as f64;
                        if rising { (c + 40) as f64 - n } else { (c - 40) as f64 + n }
                    })
                    .collect()
            };
            let (a, b) = (est(w / 3, true), est(2 * w / 3, false));
            let (ma, mb) = (a.iter().sum::<f64>() / a.len() as f64, b.iter().sum::<f64>() / b.len() as f64);
            let cov = a.iter().zip(&b).map(|(x, y)| (x - ma) * (y - mb)).sum::<f64>() / a.len() as f64;
            cov.max(0.0).sqrt()
        };
        let (j0, j5, j1) = (jitter(0.0), jitter(0.5), jitter(1.0));
        eprintln!("jitter px: q 0 {j0:.3}, 0.5 {j5:.3}, 1 {j1:.3}");
        assert!(j1 <= j5 * 1.05 + 0.03 && j5 <= j0 * 1.05 + 0.03, "q0 {j0} q0.5 {j5} q1 {j1}");
    }

    /// The composite of `frames` frames of `pic`, time-stretched by `r`
    /// (> 1: every line and field longer, lower rates; linear
    /// interpolation), fed per frame; the field snapshots and the status
    /// after each frame.
    fn stretched_run(sys: System, pic: impl Fn(usize, usize) -> [u8; 3], r: f64, dec: &[(&str, f32)], frames: usize) -> (Decoder, Vec<Vec<u8>>, Vec<DecoderStatus>) {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(sys);
        let (w, h) = (std.width, std.height);
        let mut e = crate::encoder::Encoder::new(std.clone());
        let mut d = Decoder::new(std.clone());
        let mut dp = decoder_params();
        for &(k, v) in dec {
            dp.set(k, v);
        }
        d.set_params(&dp);
        let px: Vec<u8> = (0..w * h).flat_map(|i| pic(i % w, i / w)).collect();
        let img = FieldImage::from_rgb8(w, h, &px);
        let ep = crate::encoder::encoder_params();
        let mut block = Block::new();
        let mut src: Vec<f32> = Vec::new();
        let mut pos = 0.0f64;
        let (mut out, mut sts) = (Vec::new(), Vec::new());
        for _ in 0..frames {
            e.encode_block([&img, &img], &mut block, &ep);
            src.extend_from_slice(&block.video);
            let mut x = Vec::new();
            while pos + 1.0 < src.len() as f64 {
                let i = pos as usize;
                let f = (pos - i as f64) as f32;
                x.push(src[i] * (1.0 - f) + src[i + 1] * f);
                pos += 1.0 / r;
            }
            d.feed(&x);
            out.extend(d.fields_out.drain(..).map(|f| f.0));
            sts.push(d.status);
        }
        (d, out, sts)
    }

    /// Items 29 (v0.8.92), 6: a line rate off the standard puts the lines
    /// a little further apart or closer than the rows. The screen shows them
    /// spread or compressed, evenly bright: no dark gap rows and no bright
    /// rows (both sync modes, with and without lines between rows; before
    /// v0.8.93 lines between rows gave rows of 0.5 and 1.5 brightness at
    /// every off-rate but −1 %, 139 dark rows at +2 %).
    #[test]
    fn off_rate_line_spacing_leaves_no_gap_rows() {
        let std = Standard::new(System::NtscM);
        let (w, h) = (std.width, std.height);
        for r in [1.01, 0.99, 1.002, 0.998, 0.98, 1.03] {
            for dec in [&[("sync_mode", 0.0)][..], &[("sync_mode", 1.0)], &[("sync_mode", 1.0), ("sub_line", 0.0)]] {
                let (_, f, _) = stretched_run(System::NtscM, |_, _| [160; 3], r, dec, 14);
                let last = f.last().unwrap();
                let mean = |r: usize| (w / 4..3 * w / 4).map(|x| last[(r * w + x) * 4] as f64).sum::<f64>() / (w / 2) as f64;
                let rows: Vec<f64> = (12..h - 12).map(mean).collect();
                let mut s = rows.clone();
                s.sort_by(f64::total_cmp);
                let med = s[s.len() / 2];
                for (i, m) in rows.iter().enumerate() {
                    assert!((m / med - 1.0).abs() < 0.12, "rate {r} {dec:?}: row {} at {:.2} of the median", i + 12, m / med);
                }
            }
        }
    }

    /// Item 5: paired lines (interlace pairing, both fields on the same
    /// rows) light their rows twice: the screen's average brightness stays,
    /// the line structure shows (before v0.8.93 only the last line was
    /// kept: half as bright).
    #[test]
    fn paired_lines_keep_the_screen_brightness() {
        let std = Standard::new(System::NtscM);
        let (w, h) = (std.width, std.height);
        let rows = |pair: f32| {
            let f = round_trip(System::NtscM, |_, _| [100; 3], &[], &[("sync_mode", 1.0), ("il_pair", pair)], 12).1;
            let par = |p: usize| {
                let ys: Vec<usize> = (h / 4..3 * h / 4).filter(|y| y % 2 == p).collect();
                ys.iter().map(|&y| (w / 4..3 * w / 4).map(|x| f[(y * w + x) * 4 + 1] as f64).sum::<f64>()).sum::<f64>() / (ys.len() * w / 2) as f64
            };
            (par(0), par(1))
        };
        let (a0, b0) = rows(0.0);
        for pair in [100.0, -50.0, 50.0] {
            let (a, b) = rows(pair);
            let (m, m0) = (0.5 * (a + b), 0.5 * (a0 + b0));
            assert!((m / m0 - 1.0).abs() < 0.04, "il_pair {pair}: mean {m:.1} vs {m0:.1} ({a:.0} / {b:.0})");
            assert!((a - b).abs() > 0.5 * m, "il_pair {pair}: no line structure ({a:.0} / {b:.0})");
        }
    }

    /// Item 4: 60 Hz hum of 150 mV (more than half the sync amplitude), a
    /// ±100 mV 30 Hz square (DC steps) on the separator's input: the
    /// separator's levels follow line by line, the set stays locked with
    /// no black rows (before v0.8.93: the slicing level was held for a
    /// whole block — 63 black rows with the hum, 318 with the square). A
    /// cheap self-biasing separator (quality 0) is still torn by 300 mV of
    /// hum with harmonics.
    #[test]
    fn separator_follows_hum_and_dc_wander() {
        let std = Standard::new(System::NtscM);
        let (w, h) = (std.width, std.height);
        let fs = std.fs;
        let run = |dec: &[(&str, f32)], wave: &dyn Fn(f64) -> f64| {
            let mut n0 = 0usize;
            let (_, f, st) = sync_run(System::NtscM, |_, _| [128; 3], dec, 12, |_, v| {
                for (i, x) in v.iter_mut().enumerate() {
                    *x += wave((n0 + i) as f64 / fs) as f32;
                }
                n0 += v.len();
            });
            let last = f.last().unwrap().clone();
            let dark = (0..h).filter(|&r| (w / 4..3 * w / 4).map(|x| last[(r * w + x) * 4] as f64).sum::<f64>() / ((w / 2) as f64) < 40.0).count();
            let lock = st[6..].iter().map(|s| s.h_lock_ratio).sum::<f32>() / (st.len() - 6) as f32;
            (dark, lock, st.last().unwrap().v_locked)
        };
        let hum = |a: f64, hm: f64| move |t: f64| {
            let th = 2.0 * PI * 60.0 * t;
            a * (th.sin() + hm * (0.7 * (2.0 * th + 0.9).sin() + 0.5 * (3.0 * th + 2.1).sin()))
        };
        // (its steps 0.3 and 0.8 of a frame in: not on a V sync — a step
        // there also costs a real separator that field, before and after)
        let square = |t: f64| if (t * 29.97 + 0.3).fract() < 0.5 { 0.1 } else { -0.1 };
        for mode in [0.0, 1.0] {
            for (name, wave) in [("hum 150 mV", &hum(0.15, 0.0) as &dyn Fn(f64) -> f64), ("hum 300 mV", &hum(0.3, 0.0)), ("square ±100 mV", &square)] {
                let (dark, lock, v) = run(&[("sync_mode", mode)], wave);
                // (a 200 mV step darkens or brightens a few lines until the
                // keyed luma clamp has followed it)
                assert!(dark <= 10 && lock > 0.95 && v, "mode {mode} {name}: {dark} dark rows, h lock {lock:.3}, V {v}");
            }
        }
        let (_, lock, _) = run(&[("sync_mode", 1.0), ("sync_q", 0.0)], &hum(0.3, 0.5));
        assert!(lock < 0.8, "cheap separator, 300 mV hum with harmonics: h lock {lock:.3}");
    }

    /// Item 24: a weak sync (30–64 % of nominal) is sliced at once: the
    /// separator's tip reference follows the tip within lines, in every
    /// quality (before v0.8.93: below ~65 % nothing was sliced until the
    /// level re-seed — 2–5 frames, 32 on the cheap set).
    #[test]
    fn weak_sync_is_sliced_at_once() {
        for a in [0.3f32, 0.5, 0.64] {
            for q in [0.0, 0.5, 1.0] {
                for mode in [0.0, 1.0] {
                    let (_, _, st) = sync_run(System::NtscM, |_, _| [128; 3], &[("sync_mode", mode), ("sync_q", q)], 4, |_, v| {
                        v.iter_mut().for_each(|x| if *x < 0.0 { *x *= a });
                    });
                    let s = st[2];
                    assert!(s.h_lock_ratio > 0.95 && s.v_locked, "sync ×{a} quality {q} mode {mode}: {s:?}");
                }
            }
        }
    }

    /// Item 7: the Slow (TV) time constant switches to fast while out of
    /// lock (coincidence detector; TDA2579 / TDA2595): a source 3 % off
    /// locks within a few frames, as in Normal (before v0.8.93: ~30
    /// frames); without the coincidence switch it stays slow.
    #[test]
    fn slow_afc_catches_fast_while_out_of_lock() {
        let edge = |x: usize, _: usize| if x >= 360 { [200; 3] } else { [0; 3] };
        let first_lock = |dec: &[(&str, f32)]| {
            let (_, _, st) = stretched_run(System::NtscM, edge, 1.03, dec, 16);
            st.iter().skip(1).position(|s| s.h_lock_ratio > 0.95).map(|i| i + 1)
        };
        let auto = first_lock(&[("sync_mode", 1.0), ("afc_speed", 1.0)]);
        let fixed = first_lock(&[("sync_mode", 1.0), ("afc_speed", 1.0), ("afc_auto", 0.0)]);
        assert!(auto.is_some_and(|f| f <= 4), "slow + coincidence switch: locked at frame {auto:?}");
        assert!(fixed.is_none_or(|f| f > 6), "slow without the switch: locked at frame {fixed:?}");
    }

    /// Synthetic φ1 run: H pulses every `period` samples (from sample 2000),
    /// `n` of them, the ones from `jump_at` on `jump` samples later; returns
    /// the line starts the analog timebase generated.
    fn afc_lines(dec: &[(&str, f32)], period: f64, n: usize, jump_at: usize, jump: f64) -> Vec<f64> {
        let std = Standard::new(System::NtscM);
        let mut d = Decoder::new(std.clone());
        let mut p = decoder_params();
        p.set("sync_mode", 1.0);
        p.set("h_hold", 0.0);
        for &(k, v) in dec {
            p.set(k, v);
        }
        d.set_params(&p);
        let w = std.hsync_w * std.fs;
        for k in 0..n {
            let t = 2000.0 + k as f64 * period + if k >= jump_at { jump } else { 0.0 };
            d.pulses.push_back(SyncPulse { t, kind: Kind::H, w });
        }
        d.h_started = true;
        d.h_t = 2000.0;
        d.h_period = d.cfg.h_free;
        d.run_h_afc(2000.0 + n as f64 * period);
        d.lines.iter().map(|l| l.0).collect()
    }

    /// Item 28: the φ1 error is measured at a line's sync while that line is
    /// already being scanned: a timing jump moves the next line, not the
    /// one it happens on (before v0.8.93 the line moved by its own sync).
    #[test]
    fn afc_corrects_from_the_next_line() {
        let spl = Standard::new(System::NtscM).spl as f64;
        let l = afc_lines(&[], spl, 400, 300, 20.0);
        let nominal = |k: usize| 2000.0 + k as f64 * spl;
        assert!((l[300] - nominal(300)).abs() < 0.5, "jump line moved by {:.2}", l[300] - nominal(300));
        assert!(l[301] - nominal(301) > 1.0, "next line moved by {:.2}", l[301] - nominal(301));
    }

    /// Item 29: each time constant has its own static gain (TDA2579: slow
    /// 2, normal 5, fast 3 kHz/µs): a source 1 % off leaves a phase error
    /// inversely proportional to it (before v0.8.93 the same in every mode).
    #[test]
    fn afc_static_gain_per_time_constant() {
        let spl = Standard::new(System::NtscM).spl as f64;
        let period = spl * 0.99;
        let err = |speed: f32| {
            let n = 40000;
            let l = afc_lines(&[("afc_speed", speed)], period, n, n, 0.0);
            let k = l.len() - 10;
            // (pulse − line start: the static phase error, samples)
            2000.0 + k as f64 * period - l[k]
        };
        let (n, s, f) = (err(0.0), err(1.0), err(2.0));
        eprintln!("static phase error (samples): normal {n:.3} slow {s:.3} fast {f:.3}");
        assert!((s / n - 2.5).abs() < 0.25 && (f / n - 5.0 / 3.0).abs() < 0.17, "normal {n} slow {s} fast {f}");
    }

    /// Item 27: the normal φ1 constant is fast during the vertical blanking
    /// (TDA2579): a VCR head switch's 2 µs timing jump 6.5 lines before the
    /// V sync is caught before the picture starts — the top of the picture
    /// bends less than without the switch.
    #[test]
    fn afc_fast_in_vertical_blanking_straightens_the_top() {
        let std = Standard::new(System::NtscM);
        let (w, h) = (std.width, std.height);
        let edge = move |x: usize, _: usize| if x >= w / 2 { [200; 3] } else { [0; 3] };
        let n = (2e-6 * std.fs).round() as usize;
        let spl = std.spl;
        let top = |vbl: f32| {
            let mut odd = false;
            let (_, f, _) = sync_run(System::NtscM, edge, &[("sync_mode", 1.0), ("afc_vbl", vbl), ("saturation", 0.0)], 12, |_, v| {
                // the broad pulses' starts (runs below −0.2 V longer than 20 µs)
                let mut starts = Vec::new();
                let mut run = 0usize;
                for (i, &x) in v.iter().enumerate() {
                    run = if x < -0.2 { run + 1 } else { 0 };
                    if run == (20e-6 * std.fs) as usize && starts.last().is_none_or(|&s: &usize| i - s > 100 * spl) {
                        starts.push(i + 1 - run);
                    }
                }
                // head switch 6.5 lines before each: alternately 2 µs late / back
                for &s in starts.iter().rev() {
                    let at = s.saturating_sub(13 * spl / 2);
                    odd = !odd;
                    if odd {
                        v.splice(at..at, std::iter::repeat(0.0).take(n));
                    } else {
                        v.drain(at..at + n);
                    }
                }
            });
            let mut worst: f64 = 0.0;
            for p in &f[f.len() - 4..] {
                let e = row_edges(&std, p, w / 4, 3 * w / 4);
                let mut v: Vec<f64> = e.iter().copied().filter(|x| x.is_finite()).collect();
                v.sort_by(f64::total_cmp);
                let med = v[v.len() / 2];
                for x in e.iter().take(30).filter(|x| x.is_finite()) {
                    worst = worst.max((x - med).abs());
                }
            }
            worst
        };
        let (on, off) = (top(1.0), top(0.0));
        eprintln!("top of picture after a head switch: fast in blanking {on:.2} px, without {off:.2} px");
        assert!(on < 0.6 * off && off > 1.0, "with {on} without {off}");
        let _ = h;
    }

    /// Item 34 (v0.8.92), 30: the V oscillator free-runs a little below the
    /// field rate (97 %: a signal without V sync rolls slowly; before
    /// v0.8.93 87.5 %, ~7.5 rolls a second) and is pulled in from there up
    /// to the pull-in range: the hold locks a little on its faster side and
    /// well on its slower one, and re-locks after the sync was lost.
    #[test]
    fn v_hold_pulls_in_on_both_sides() {
        let std = Standard::new(System::NtscM);
        let w = std.width;
        assert!((Cfg::from(&decoder_params(), &std).v_free - 0.97).abs() < 1e-9);
        let edge = move |x: usize, _: usize| if x >= w / 2 { [200; 3] } else { [0; 3] };
        for (hold, lock) in [(0.0, true), (-2.0, true), (8.0, true), (-5.0, false), (20.0, false)] {
            let (_, _, st) = sync_run(System::NtscM, edge, &[("sync_mode", 1.0), ("v_hold", hold)], 80, |f, v| {
                if (8..12).contains(&f) {
                    v.iter_mut().for_each(|x| *x = 0.0);
                }
            });
            let n = st[65..].iter().filter(|s| s.v_locked).count();
            assert_eq!(n == 15, lock, "v_hold {hold}: locked {n} of the last 15 frames");
        }
    }

    /// A V oscillator free-running near half the field rate is triggered by
    /// every second V sync: steady, but the status says so (`v_div` 2, "locked
    /// to every 2nd field"), not just "locked" (before v0.8.98). Normal: 1.
    #[test]
    fn v_locked_to_every_second_field_is_reported() {
        let std = Standard::new(System::NtscM);
        let w = std.width;
        let edge = move |x: usize, _: usize| if x >= w / 2 { [200; 3] } else { [0; 3] };
        for (set, div) in [(vec![("sync_mode", 1.0)], 1u8), (vec![("sync_mode", 1.0), ("v_free", 80.0), ("v_hold", 38.0), ("v_range", 24.0)], 2)] {
            let (_, _, st) = sync_run(System::NtscM, edge, &set, 40, |_, _| {});
            let last = st.last().unwrap();
            assert!(last.v_locked, "{set:?}: not locked");
            assert_eq!(last.v_div, div, "{set:?}");
            assert_eq!(last.v_text().contains("2nd"), div == 2);
        }
    }

    /// Item 35 (v0.8.92): the V integrator's mains hum follows the system
    /// (60 Hz with 525 lines, 50 Hz with 625) unless set by hand.
    #[test]
    fn mains_frequency_follows_the_system() {
        let mut p = decoder_params();
        assert_eq!(Cfg::from(&p, &Standard::new(System::PalBG)).il_hum_hz, 50.0);
        assert_eq!(Cfg::from(&p, &Standard::new(System::NtscM)).il_hum_hz, 60.0);
        p.set("il_mains", 1.0);
        p.set("il_hum_hz", 55.0);
        assert_eq!(Cfg::from(&p, &Standard::new(System::PalBG)).il_hum_hz, 55.0);
    }

    /// Item 25: the V integrator's mains hum moves a 625-line picture too:
    /// the mains is not tied to the 50 Hz field rate (its own phase, a
    /// wandering frequency), so the retrace bounces slowly (before
    /// v0.8.93: 50 Hz from sample 0 hit every field at the same phase —
    /// bit-identical to no hum).
    #[test]
    fn mains_hum_moves_a_625_line_picture() {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(System::PalBG);
        let spread = |hum: f32| {
            let mut e = crate::encoder::Encoder::new(std.clone());
            let mut d = Decoder::new(std.clone());
            let mut dp = decoder_params();
            dp.set("sync_mode", 1.0);
            dp.set("il_hum", hum);
            d.set_params(&dp);
            d.want_times = true;
            let img = FieldImage::from_rgb8(std.width, std.height, &vec![128u8; std.width * std.height * 3]);
            let ep = crate::encoder::encoder_params();
            let mut block = Block::new();
            for _ in 0..60 {
                e.encode_block([&img, &img], &mut block, &ep);
                d.feed(&block.video.clone());
                d.fields_out.clear();
            }
            let field = std.samples_per_field();
            let t = &d.fields_t[10..];
            // retrace position against the field grid (samples)
            let off: Vec<f64> = t.iter().map(|&x| x - (x / field).round() * field).collect();
            let m = off.iter().sum::<f64>() / off.len() as f64;
            (off.iter().map(|x| (x - m).powi(2)).sum::<f64>() / off.len() as f64).sqrt()
        };
        let (a, b) = (spread(0.0), spread(100.0));
        eprintln!("retrace spread: no hum {a:.2}, hum {b:.2} samples");
        assert!(a < 0.5 && b > 20.0, "no hum {a}, hum {b}");
    }

    /// Item 26: the studio half of the separator quality gates impulse
    /// noise (noise gate on the input, width gate before the V integrator):
    /// a burst of impulses just before the V sync makes the typical set
    /// retrace early, not the studio one.
    #[test]
    fn studio_separator_gates_impulse_bursts() {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(System::NtscM);
        let field = std.samples_per_field();
        let jumps = |q: f32, mode: f32| {
            let mut e = crate::encoder::Encoder::new(std.clone());
            let mut d = Decoder::new(std.clone());
            let mut dp = decoder_params();
            dp.set("sync_mode", mode);
            dp.set("sync_q", q);
            d.set_params(&dp);
            d.want_times = true;
            let img = FieldImage::from_rgb8(std.width, std.height, &vec![128u8; std.width * std.height * 3]);
            let ep = crate::encoder::encoder_params();
            let mut block = Block::new();
            let us = std.fs * 1e-6;
            for f in 0..16 {
                e.encode_block([&img, &img], &mut block, &ep);
                if f >= 4 && f % 2 == 0 {
                    // 25 µs of impulse noise (−1.5 V with +1 V spikes of
                    // 0.2 µs every 3 µs) 20 lines before the second field's end
                    let a = (2.0 * field) as usize - 20 * std.spl;
                    for i in 0..(25.0 * us) as usize {
                        let ph = (i as f64 / us) % 3.0;
                        block.video[a + i] = if ph < 2.8 { -1.5 } else { 1.0 };
                    }
                }
                d.feed(&block.video.clone());
                d.fields_out.clear();
            }
            let t = &d.fields_t[4..];
            t.windows(2).filter(|p| ((p[1] - p[0]) - field).abs() > 2.0 * std.spl as f64).count()
        };
        for mode in [0.0, 1.0] {
            let (typ, studio) = (jumps(0.5, mode), jumps(1.0, mode));
            assert!(typ > 0 && studio == 0, "mode {mode}: field jumps typical {typ}, studio {studio}");
        }
    }

    /// The analog V retrace (integrator trigger minus its delay) lines up
    /// with the digital detector's (the first broad pulse's edge): within
    /// 0.2 µs (with 0.81 τ it was 1.2 µs late).
    #[test]
    fn analog_retrace_lines_up_with_the_broad_pulse() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let t = |mode: f32| sync_run(sys, |_, _| [128; 3], &[("sync_mode", mode)], 6, |_, _| {}).0.v_cur.unwrap().t;
            let (td, ta) = (t(0.0), t(1.0));
            let field = std.samples_per_field();
            let d = ((ta - td) / field - ((ta - td) / field).round()) * field;
            assert!(d.abs() < 0.2e-6 * std.fs, "{sys:?}: analog − digital {:.2} µs", d / std.fs * 1e6);
        }
    }

    /// No signal at all (noise): the digital set free-runs and shows the
    /// noise (fields come out) instead of a black screen.
    #[test]
    fn digital_set_shows_noise_without_sync() {
        let std = Standard::new(System::NtscM);
        let mut d = Decoder::new(std.clone());
        d.set_params(&decoder_params());
        let mut seed = 12345u32;
        let mut n = 0;
        for _ in 0..12 {
            let x: Vec<f32> = (0..std.samples_per_field() as usize / 2)
                .map(|_| {
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    (seed >> 8) as f32 / (1u32 << 24) as f32 * 0.6
                })
                .collect();
            d.feed(&x);
            n += d.fields_out.len();
            d.fields_out.clear();
        }
        assert!(n >= 3, "no fields from noise: {n}");
    }

    /// Encoder → receiver round trip of a still picture `pic(x, y) -> rgb`
    /// with encoder / receiver settings; returns the receiver and the last
    /// decoded field's frame (RGBA) and the field parities seen.
    fn round_trip(
        sys: System,
        pic: impl Fn(usize, usize) -> [u8; 3],
        enc: &[(&str, f32)],
        dec: &[(&str, f32)],
        frames: usize,
    ) -> (Decoder, Vec<u8>, Vec<u8>) {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(sys);
        let mut e = crate::encoder::Encoder::new(std.clone());
        let mut d = Decoder::new(std.clone());
        let mut ep = crate::encoder::encoder_params();
        for &(k, v) in enc {
            ep.set(k, v);
        }
        let mut dp = decoder_params();
        for &(k, v) in dec {
            dp.set(k, v);
        }
        d.set_params(&dp);
        let (w, h) = (std.width, std.height);
        let px: Vec<u8> = (0..w * h).flat_map(|i| pic(i % w, i / w)).collect();
        let img = FieldImage::from_rgb8(w, h, &px);
        let mut block = Block::new();
        let (mut last, mut par) = (Vec::new(), Vec::new());
        for _ in 0..frames {
            e.encode_block([&img, &img], &mut block, &ep);
            d.feed_block(&block);
            for f in d.fields_out.drain(..) {
                par.push(f.1);
                last = f.0;
            }
        }
        (d, last, par)
    }

    /// CRTX drive (v0.8.104): fed colour bars, every set field gives one
    /// `DriveField` — an H drive per line of the timebase one line period
    /// apart, the V drive a field period after the last, the picture rows'
    /// 720-pixel lines at the Rec.601 grid from `pix_start` after their 0H —
    /// and the drive is the 2D picture's pixel values before the 8-bit
    /// rounding (same contrast, colour and matrix; φ2 off here). With the
    /// picture off the drive is the same and no screen pictures come.
    #[test]
    fn crt_drive_matches_the_picture() {
        use ntsc_base::stage::{Block, FieldImage};
        for sys in [System::NtscM, System::PalBG, System::SecamBG] {
            let std = Standard::new(sys);
            let (w, h) = (std.width, std.height);
            let img = FieldImage::from_rgb8(w, h, &ntsc_base::pattern::color_bars(w, h, 0.0, false));
            let ep = crate::encoder::encoder_params();
            let run = |picture: bool, crt_bw: f32| {
                let mut e = crate::encoder::Encoder::new(std.clone());
                let mut d = Decoder::new(std.clone());
                let mut dp = decoder_params();
                // (no φ2 shift)
                dp.set("afc2_shift", 0.0);
                dp.set("crt_bw", crt_bw);
                d.set_params(&dp);
                d.screen = true;
                d.want_drive = true;
                d.picture = picture;
                let mut block = Block::new();
                let mut fields = Vec::new();
                let mut pics = 0;
                for _ in 0..12 {
                    e.encode_block([&img, &img], &mut block, &ep);
                    d.feed_block(&block);
                    fields.append(&mut d.drive_out);
                    pics += d.fields_out.drain(..).count();
                }
                (d, fields, pics)
            };
            let (d, fields, pics) = run(true, 0.0);
            assert!(fields.len() >= 20, "{sys:?}: {} drive fields", fields.len());
            assert!(pics > 0);
            let (spl, field) = (std.spl as f64, std.samples_per_field());
            for (k, f) in fields.iter().enumerate().skip(4) {
                // H drive: one per line, a line apart (locked: within a sample)
                let n = f.hdrive.len() as f64;
                assert!((n - field / spl).abs() <= 1.0, "{sys:?} field {k}: {n} H drives");
                for p in f.hdrive.windows(2) {
                    assert!((p[1] - p[0] - spl).abs() < 1.0, "{sys:?} field {k}: H drive step {}", p[1] - p[0]);
                }
                // V drive a field after the last; the field ends at the next one
                let prev = &fields[k - 1];
                assert!((f.vdrive - prev.vdrive - field).abs() < 2.0 * spl, "{sys:?} field {k}: V step {}", f.vdrive - prev.vdrive);
                assert!((prev.end - f.vdrive).abs() < 1e-6);
                assert!(f.hdrive[0] >= prev.end && *f.hdrive.last().unwrap() < f.end);
                // the picture lines: rows of this field's half of the raster
                assert!((f.lines.len() as i64 - h as i64 / 2).abs() <= 2, "{sys:?}: {} lines", f.lines.len());
                for l in &f.lines {
                    assert_eq!(l.rgb.len(), w);
                    assert!((l.pitch - std.fs / std.pix_rate).abs() < 1e-9);
                    // (each line's 0H is an H drive: φ2 off)
                    let t_h = l.t0 - std.pix_start * std.fs;
                    assert!(f.hdrive.iter().any(|&t| (t - t_h).abs() < 1e-6), "{sys:?}: line at {t_h} has no H drive");
                }
            }
            // the last field's lines against the woven frame's rows (the 2D
            // picture, with an ideal video output stage: the same values,
            // clipped and rounded to 8 bits)
            let last = fields.last().unwrap();
            let matched = last
                .lines
                .iter()
                .filter(|l| {
                    (0..h).any(|r| {
                        let px = &d.frame[r * w * 4..(r + 1) * w * 4];
                        (0..w).step_by(7).all(|x| (0..3).all(|c| (px[x * 4 + c] as f32 - l.rgb[x][c].clamp(0.0, 1.0) * 255.0).abs() <= 0.501))
                    })
                })
                .count();
            assert_eq!(matched, last.lines.len(), "{sys:?}: lines that are rows of the picture");
            // the default video output stage (5 MHz): the drive through it
            // too (its own lines, not clipped first: within a few levels)
            let (d5, f5, _) = run(true, 5.0);
            assert!(!d5.scr_frame.is_empty());
            let l5 = &f5.last().unwrap().lines;
            assert_eq!(l5.len(), last.lines.len());
            let dev = l5.iter().zip(&last.lines).map(|(a, b)| a.rgb.iter().zip(&b.rgb).map(|(p, q)| (0..3).map(|c| (p[c] - q[c]).abs()).fold(0.0f32, f32::max)).fold(0.0f32, f32::max)).fold(0.0f32, f32::max);
            assert!(dev > 0.005 && dev < 0.5, "{sys:?}: 5 MHz stage changes the drive by {dev}");
            // bars: white-ish, yellow, cyan… a 75 % bar reaches about 0.75 drive
            let mid = &last.lines[last.lines.len() / 3];
            let x = w / 14;
            assert!(mid.rgb[x].iter().all(|&v| (0.6..0.9).contains(&v)), "{sys:?}: grey bar {:?}", mid.rgb[x]);
            // the picture off: the same drive, no screen pictures
            let (_, f2, pics2) = run(false, 0.0);
            assert_eq!(pics2, 0);
            assert_eq!(f2.len(), fields.len());
            for (a, b) in fields.iter().zip(&f2) {
                assert_eq!(a.hdrive, b.hdrive);
                assert_eq!(a.lines.len(), b.lines.len());
                for (la, lb) in a.lines.iter().zip(&b.lines) {
                    assert_eq!(la.rgb, lb.rgb);
                }
            }
        }
    }

    /// A partly patched S-Video / RGB input decodes what is there (no
    /// fallback to the composite jack, which here carries the full colour
    /// signal): Y alone a locked monochrome picture, C alone no sync; RGB
    /// G alone a locked green picture, R / B alone no sync.
    #[test]
    fn partly_patched_input_decodes_its_own_pins() {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(System::NtscM);
        let (w, h) = (std.width, std.height);
        // a magenta-ish field (R and B strong, G weak)
        let px: Vec<u8> = (0..w * h).flat_map(|_| [200u8, 60, 180]).collect();
        let img = FieldImage::from_rgb8(w, h, &px);
        let run = |outputs: f32, input: f32, drop: &[&str]| -> (DecoderStatus, [f64; 3]) {
            let mut e = crate::encoder::Encoder::new(std.clone());
            let mut ep = crate::encoder::encoder_params();
            ep.set("outputs", outputs);
            let mut d = Decoder::new(std.clone());
            let mut dp = decoder_params();
            dp.set("input", input);
            d.set_params(&dp);
            let mut block = Block::new();
            let mut last = vec![0u8; w * h * 4];
            for _ in 0..8 {
                e.encode_block([&img, &img], &mut block, &ep);
                block.wires.retain(|x| !drop.contains(&x.0));
                d.feed_block(&block);
                if let Some(f) = d.fields_out.drain(..).last() {
                    last = f.0;
                }
            }
            (d.status, centre(&std, &last))
        };
        let sat = |c: [f64; 3]| c.iter().cloned().fold(0.0, f64::max) - c.iter().cloned().fold(255.0, f64::min);
        // S-Video, Y only: locked, monochrome
        let (st, c) = run(1.0, 1.0, &[wire::C]);
        assert!(st.v_locked && st.h_lock_ratio > 0.9, "{st:?}");
        assert!(sat(c) < 6.0 && c[1] > 60.0, "Y only: {c:?}");
        assert_eq!(st.open_pins().as_deref(), Some("S-Video: C not connected"));
        // S-Video, C only: no sync (no lock)
        let (st, _) = run(1.0, 1.0, &[wire::Y]);
        assert!(!st.v_locked && st.h_lock_ratio < 0.1, "C only: {st:?}");
        // and no colour: without H lock the burst gate finds no burst
        // (item 20; before, the free-running timebase lined up with the
        // source and showed the bars in colour)
        assert!(!st.color_on, "C only: {st:?}");
        // RGB, G only: a locked green picture
        let (st, c) = run(3.0, 3.0, &[wire::R, wire::B]);
        assert!(st.v_locked, "{st:?}");
        assert!(c[1] > 40.0 && c[0] < 10.0 && c[2] < 10.0, "G only: {c:?}");
        assert_eq!(st.open_pins().as_deref(), Some("RGB: R, B not connected"));
        // RGB, R and B without G: no sync
        let (st, _) = run(3.0, 3.0, &[wire::G]);
        assert!(!st.v_locked && st.h_lock_ratio < 0.1, "R/B only: {st:?}");
        // fully patched: nothing open
        let (st, c) = run(1.0, 1.0, &[]);
        assert!(st.open_pins().is_none() && sat(c) > 60.0, "{c:?}");
    }

    /// Item 42 (pass 2): the Composite input with no cable is reported
    /// ("Composite: Video not connected"), as the other connectors' open
    /// pins are; patched, nothing is.
    #[test]
    fn open_composite_jack_reported() {
        use ntsc_base::stage::Block;
        let std = Standard::new(System::NtscM);
        let mut d = Decoder::new(std.clone());
        let mut b = Block::new();
        b.video = vec![0.0; std.samples_per_frame()];
        b.video_open = true;
        d.feed_block(&b);
        assert_eq!(d.status.input_open & 1, 1);
        assert_eq!(d.status.open_pins().as_deref(), Some("Composite: Video not connected"));
        b.video_open = false;
        d.feed_block(&b);
        assert!(d.status.open_pins().is_none());
    }

    /// Item 38 (pass 2): a TV's Composite out with "VBI data" carries the
    /// received vertical interval (here: the source's captions, through a
    /// receiver and a second encoder whose own caption generator is off),
    /// not captions of its own.
    #[test]
    fn vbi_passed_on_to_composite_out() {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(System::NtscM);
        let (w, h) = (std.width, std.height);
        let img = FieldImage::from_rgb8(w, h, &vec![128u8; w * h * 3]);
        let mut e = crate::encoder::Encoder::new(std.clone());
        e.cc_text = "PASSED ON 42".into();
        let ep = crate::encoder::encoder_params();
        let mut rx = Decoder::new(std.clone());
        rx.want_vbi = true;
        // the TV's output encoder: its generators off, as `Tv` sets it
        let mut e2 = crate::encoder::Encoder::new(std.clone());
        let mut ep2 = crate::encoder::encoder_params();
        for k in ["vits", "cc", "teletext", "wss"] {
            ep2.set(k, 0.0);
        }
        let mut d2 = Decoder::new(std.clone());
        let (mut b, mut b2) = (Block::new(), Block::new());
        for _ in 0..150 {
            e.encode_block([&img, &img], &mut b, &ep);
            rx.feed_block(&b);
            e2.vbi_pass = rx.vbi_pass.iter().map(|(f, v)| if *f > 0 { v.clone() } else { Vec::new() }).collect();
            e2.encode_block([&img, &img], &mut b2, &ep2);
            d2.feed_block(&b2);
        }
        assert!(!rx.vbi_pass[21].1.is_empty(), "line 21 not kept");
        assert!(d2.cc_text().contains("PASSED ON 42"), "{:?}", d2.cc_text());
        assert_eq!(d2.status.vbi.cc, Some(1.0));
        // without the received lines: no captions at all (blank VBI)
        let mut d3 = Decoder::new(std.clone());
        e2.vbi_pass.clear();
        for _ in 0..60 {
            e2.encode_block([&img, &img], &mut b2, &ep2);
            d3.feed_block(&b2);
        }
        assert_eq!(d3.cc_text(), "");
        assert_eq!(d3.status.vbi.cc, None);
    }

    /// The frame store (`want_pair`, TV Composite out / Decoder module)
    /// holds both fields of one frame, in order: field 1 of frame k − 1 with
    /// field 2 of frame k − 1 after block k. Before v0.8.98 the woven frame
    /// at the block end paired field 1 of frame k with field 2 of k − 1
    /// (the order reversed on motion; VBI not delayed with it).
    #[test]
    fn frame_store_pairs_the_fields_of_one_frame() {
        use ntsc_base::stage::{Block, FieldImage};
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let (w, h) = (std.width, std.height);
            let s525 = std.scan == Scan::L525;
            let ep = crate::encoder::encoder_params();
            let mut e = crate::encoder::Encoder::new(std.clone());
            let mut rx = Decoder::new(std.clone());
            rx.want_pair = true;
            rx.want_vbi = true;
            let mut b = Block::new();
            // frame k: field 1 grey 40 + 12k, field 2 grey 46 + 12k (8-bit)
            let grey = |v: usize| FieldImage::from_rgb8(w, h, &vec![v as u8; w * h * 3]);
            for k in 0..12usize {
                e.encode_block([&grey(40 + 12 * k), &grey(46 + 12 * k)], &mut b, &ep);
                rx.feed_block(&b);
                if k < 6 {
                    continue;
                }
                // mean luma of field 1's and field 2's rows (centre column band)
                let lum = |f: &[u8], fld: usize| {
                    let (mut s, mut n) = (0.0f64, 0.0f64);
                    for r in (h / 4..3 * h / 4).filter(|&r| crate::encoder::row_field(s525, r) == fld) {
                        for x in w / 4..3 * w / 4 {
                            s += f[(r * w + x) * 4 + 1] as f64;
                            n += 1.0;
                        }
                    }
                    s / n
                };
                let (a, bb) = (lum(&rx.pair_frame, 0), lum(&rx.pair_frame, 1));
                // (same frame: field 2 a little brighter, by ~6 grey levels;
                // a frame apart it would be ~6 darker)
                assert!(bb - a > 3.0 && bb - a < 9.0, "{sys:?} block {k}: field 1 {a:.1}, field 2 {bb:.1}");
                // one frame late: field 1 of frame k − 1 (the live frame has k's)
                let live = lum(&rx.frame, 0);
                assert!(live - a > 8.0, "{sys:?} block {k}: store field 1 {a:.1}, live {live:.1}");
                // the VBI with it: the stored lines from the same fields
                assert!(!rx.pair_vbi.is_empty() && rx.pair_vbi.iter().all(|(f, _)| *f + 3 >= rx.status.fields || *f == 0));
            }
        }
    }

    /// The peaking kernel stays within a line at any centre frequency
    /// (≤ 0.02 MHz overran the line, 0 overflowed the allocation before
    /// v0.8.98): outside its range it acts as the range's end.
    #[test]
    fn peaking_is_safe_at_any_centre() {
        let fs = Standard::new(System::NtscM).fs;
        let lo = peaking_detail(1.0e6, fs).len();
        for f in [0.0, -1.0, 2.0e4] {
            assert_eq!(peaking_detail(f, fs).len(), lo, "{f}");
        }
        // (not a number: the default centre)
        for f in [f64::NAN, f64::NEG_INFINITY] {
            assert_eq!(peaking_detail(f, fs), peaking_detail(2.5e6, fs));
        }
        assert_eq!(peaking_detail(1.0e9, fs), peaking_detail(4.0e6, fs));
    }

    /// Mean RGB of the frame's centre (a quarter of each side in).
    fn centre(std: &Standard, f: &[u8]) -> [f64; 3] {
        let (w, h) = (std.width, std.height);
        let mut s = [0.0; 3];
        let mut n = 0.0;
        for y in h / 4..3 * h / 4 {
            for x in w / 4..3 * w / 4 {
                for c in 0..3 {
                    s[c] += f[(y * w + x) * 4 + c] as f64;
                }
                n += 1.0;
            }
        }
        s.map(|v| v / n)
    }

    fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
        (0..3).map(|i| (a[i] - b[i]).abs()).fold(0.0, f64::max)
    }

    /// Luma standard deviation along the centre rows (dots / crawl).
    fn luma_sd(std: &Standard, f: &[u8]) -> f64 {
        let (w, h) = (std.width, std.height);
        let ys: Vec<f64> = (h / 4..3 * h / 4)
            .flat_map(|y| (w / 4..3 * w / 4).map(move |x| (y, x)))
            .map(|(y, x)| {
                let i = (y * w + x) * 4;
                0.299 * f[i] as f64 + 0.587 * f[i + 1] as f64 + 0.114 * f[i + 2] as f64
            })
            .collect();
        let m = ys.iter().sum::<f64>() / ys.len() as f64;
        (ys.iter().map(|v| (v - m) * (v - m)).sum::<f64>() / ys.len() as f64).sqrt()
    }

    const FLESH: [u8; 3] = [210, 150, 120];

    /// Flesh-tone correction: a hue 20° off the axis moves toward it (by
    /// k·w·20° in the window, w = 1 − 20/30), the axis and hues outside
    /// the window stay; whole-circle mode moves every hue toward the axis
    /// and keeps the magnitude.
    #[test]
    fn flesh_correction_pulls_toward_the_axis() {
        let mut c = Cfg::from(&decoder_params(), &Standard::new(System::NtscM));
        c.ft_mode = 1;
        c.ft_k = 0.5;
        let f = Flesh::new(&c).unwrap();
        let ax = c.ft_axis;
        let at = |deg: f32| {
            let a = ax + deg.to_radians();
            let (u, v) = f.apply(0.3 * a.cos(), 0.3 * a.sin());
            (wrap_pi((v.atan2(u) - ax) as f64).to_degrees() as f32, (u * u + v * v).sqrt())
        };
        let (d, m) = at(20.0);
        let want = 20.0 * (1.0 - 0.5 * (1.0 - 20.0 / 30.0));
        assert!((d - want).abs() < 0.2 && (m - 0.3).abs() < 1e-4, "{d} {m}");
        let (d, _) = at(-20.0);
        assert!((d + want).abs() < 0.2, "{d}");
        assert!(at(0.0).0.abs() < 0.01 && (at(60.0).0 - 60.0).abs() < 0.01);
        c.ft_mode = 2;
        let f = Flesh::new(&c).unwrap();
        // the across-axis component × 0.65: toward the axis on its side,
        // toward the opposite (−I) behind it
        for deg in [30.0f32, 80.0, 120.0, 170.0, -100.0] {
            let a = ax + deg.to_radians();
            let (u, v) = f.apply(0.3 * a.cos(), 0.3 * a.sin());
            let d = wrap_pi((v.atan2(u) - ax) as f64).to_degrees() as f32;
            let r = deg.to_radians();
            let want = (0.65 * r.sin()).atan2(r.cos()).to_degrees();
            assert!((d - want).abs() < 0.3, "{deg}: {d} vs {want}");
        }
        // item 14: green (U/V 241°) moves toward cyan / blue (−I, 303°), not
        // toward yellow; full strength does not collapse the circle
        let hue = |f: &Flesh, deg: f32| {
            let a = deg.to_radians();
            let (u, v) = f.apply(0.3 * a.cos(), 0.3 * a.sin());
            v.atan2(u).to_degrees().rem_euclid(360.0)
        };
        let g = hue(&f, 241.0);
        assert!(g > 248.0 && g < 303.0, "green -> {g}");
        c.ft_k = 1.0;
        let f1 = Flesh::new(&c).unwrap();
        let (h60, h180) = (hue(&f1, 60.0), hue(&f1, 180.0));
        assert!(h180 - h60 > 40.0, "strength 1: 60° -> {h60}, 180° -> {h180}");
    }

    /// The I/Q and equiband demodulators decode a flat colour like the
    /// ideal one (they only differ in bandwidth); the wide-angle one shifts
    /// it (it does not correct its axes); custom axes with the correcting
    /// matrix decode it right again.
    #[test]
    fn demodulator_types() {
        let std = Standard::new(System::NtscM);
        let run = |dec: &[(&str, f32)]| centre(&std, &round_trip(System::NtscM, |_, _| FLESH, &[], dec, 6).1);
        let ideal = run(&[]);
        for m in [1.0, 2.0] {
            let c = run(&[("demod", m)]);
            assert!(dist(c, ideal) < 3.0, "demod {m}: {c:?} vs {ideal:?}");
        }
        // wide-angle: flesh stays (what it is made for), green shifts
        let wide = run(&[("demod", 3.0)]);
        assert!(dist(wide, ideal) < 8.0, "wide-angle flesh {wide:?} vs {ideal:?}");
        let green = |dec: &[(&str, f32)]| centre(&std, &round_trip(System::NtscM, |_, _| [60, 170, 60], &[], dec, 6).1);
        let (g0, g1) = (green(&[]), green(&[("demod", 3.0)]));
        assert!(dist(g0, g1) > 10.0, "wide-angle green {g1:?} vs {g0:?}");
        let fixed = run(&[("demod", 4.0), ("dm_matrix", 1.0)]);
        assert!(dist(fixed, ideal) < 3.0, "custom + matrix {fixed:?} vs {ideal:?}");
    }

    /// Y/C: no trap leaves the most chroma dots in the luma, the ceramic
    /// trap some (finite depth), the ideal notch / combs the least on a flat
    /// colour.
    #[test]
    fn luma_traps_and_combs() {
        let std = Standard::new(System::NtscM);
        let sd = |yc: f32, extra: &[(&str, f32)]| {
            let mut d = vec![("yc", yc)];
            d.extend_from_slice(extra);
            luma_sd(&std, &round_trip(System::NtscM, |_, _| [40, 170, 60], &[], &d, 4).1)
        };
        let (notch, none, trap, shallow) = (sd(0.0, &[]), sd(2.0, &[]), sd(3.0, &[]), sd(3.0, &[("trap_depth", 6.0)]));
        let (c2, c3, ad) = (sd(1.0, &[]), sd(4.0, &[]), sd(5.0, &[]));
        eprintln!("luma sd: notch {notch:.2} none {none:.2} trap {trap:.2} shallow {shallow:.2} comb2 {c2:.2} comb3 {c3:.2} adaptive {ad:.2}");
        assert!(none > 3.0 * notch.max(0.3), "no trap {none} vs notch {notch}");
        assert!(trap < none && shallow > trap, "trap {trap} shallow {shallow} none {none}");
        assert!(c2 < none && c3 < none && ad < none);
    }

    /// Adaptive comb: fewer hanging dots than the 1H comb on a horizontal
    /// colour edge (top red, bottom blue).
    #[test]
    fn adaptive_comb_reduces_hanging_dots() {
        let std = Standard::new(System::NtscM);
        let h = std.height;
        let edge = |yc: f32| {
            let f = round_trip(System::NtscM, |_, y| if y < h / 2 { [200, 30, 30] } else { [30, 30, 200] }, &[], &[("yc", yc)], 4).1;
            // luma ripple along the two rows at the edge
            let w = std.width;
            let mut e = 0.0;
            for y in h / 2 - 2..h / 2 + 2 {
                let ys: Vec<f64> = (w / 4..3 * w / 4)
                    .map(|x| {
                        let i = (y * w + x) * 4;
                        0.299 * f[i] as f64 + 0.587 * f[i + 1] as f64 + 0.114 * f[i + 2] as f64
                    })
                    .collect();
                e += ys.windows(2).map(|p| (p[1] - p[0]).abs()).sum::<f64>() / ys.len() as f64;
            }
            e
        };
        let (c1, ad) = (edge(1.0), edge(5.0));
        eprintln!("edge ripple: comb 1H {c1:.2} adaptive {ad:.2}");
        assert!(ad < 0.7 * c1, "adaptive {ad} vs 1H comb {c1}");
    }

    /// Luma delay error: a vertical luma edge moves right by the delay
    /// (+500 ns ≈ 6.75 pixels at 13.5 MHz).
    #[test]
    fn luma_delay_moves_the_luma() {
        let std = Standard::new(System::NtscM);
        let w = std.width;
        let edge = |ns: f32| {
            let f = round_trip(System::NtscM, |x, _| if x < w / 2 { [0, 0, 0] } else { [255, 255, 255] }, &[], &[("y_delay", ns)], 4).1;
            let y = std.height / 2;
            (w / 4..w).find(|&x| f[(y * w + x) * 4 + 1] >= 128).unwrap_or(0) as f64
        };
        let d = edge(500.0) - edge(0.0);
        let want = 500e-9 * std.pix_rate;
        assert!((d - want).abs() < 1.5, "moved {d} px, want {want}");
    }

    /// VIR: with the reference on line 19 the set takes out a hue error
    /// (here its own tint knob) and decodes the colour right; as a
    /// preference the knob stays; with no VIR in the signal it is manual.
    #[test]
    fn vir_corrects_hue() {
        let std = Standard::new(System::NtscM);
        let run = |enc: &[(&str, f32)], dec: &[(&str, f32)]| centre(&std, &round_trip(System::NtscM, |_, _| FLESH, enc, dec, 30).1);
        let right = run(&[], &[]);
        let tinted = run(&[], &[("hue", 40.0)]);
        assert!(dist(tinted, right) > 15.0);
        let vir = [("vir", 1.0), ("vir_tau", 0.1)];
        let fixed = run(&[("vir", 1.0)], &[&vir[..], &[("hue", 40.0), ("saturation", 1.8)]].concat());
        assert!(dist(fixed, right) < 4.0, "VIR {fixed:?} vs {right:?}");
        let pref = run(&[("vir", 1.0)], &[&vir[..], &[("hue", 40.0), ("vir_pref", 1.0)]].concat());
        assert!(dist(pref, tinted) < 4.0, "VIR preference {pref:?} vs {tinted:?}");
        let manual = run(&[], &[&vir[..], &[("hue", 40.0)]].concat());
        assert!(dist(manual, tinted) < 1.0, "no VIR in the signal {manual:?} vs {tinted:?}");
    }

    /// Encoder → split into luma (+ sync) and chroma (+ burst) (the colour
    /// encode less a monochrome one) → `post` (frame, luma, chroma) → their
    /// sum → decoder. Returns the decoder, every field snapshot and the
    /// status after each frame.
    fn yc_run(
        sys: System,
        pic: impl Fn(usize, usize) -> [u8; 3],
        enc: &[(&str, f32)],
        dec: &[(&str, f32)],
        frames: usize,
        mut post: impl FnMut(usize, &mut Vec<f32>, &mut Vec<f32>),
    ) -> (Decoder, Vec<Vec<u8>>, Vec<DecoderStatus>) {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(sys);
        let (mut e1, mut e2) = (crate::encoder::Encoder::new(std.clone()), crate::encoder::Encoder::new(std.clone()));
        let mut d = Decoder::new(std.clone());
        let mut ep = crate::encoder::encoder_params();
        for &(k, v) in enc {
            ep.set(k, v);
        }
        let mut em = ep.clone();
        em.set("color", 0.0);
        let mut dp = decoder_params();
        for &(k, v) in dec {
            dp.set(k, v);
        }
        d.set_params(&dp);
        let (w, h) = (std.width, std.height);
        let px: Vec<u8> = (0..w * h).flat_map(|i| pic(i % w, i / w)).collect();
        let img = FieldImage::from_rgb8(w, h, &px);
        let (mut b1, mut b2) = (Block::new(), Block::new());
        let (mut out, mut sts) = (Vec::new(), Vec::new());
        for f in 0..frames {
            e1.encode_block([&img, &img], &mut b1, &ep);
            e2.encode_block([&img, &img], &mut b2, &em);
            let mut y = b2.video.clone();
            let mut c: Vec<f32> = b1.video.iter().zip(&b2.video).map(|(a, b)| a - b).collect();
            post(f, &mut y, &mut c);
            let v: Vec<f32> = y.iter().zip(&c).map(|(a, b)| a + b).collect();
            d.feed(&v);
            out.extend(d.fields_out.drain(..).map(|x| x.0));
            sts.push(d.status);
        }
        (d, out, sts)
    }

    /// Mean RGB of each picture row (centre half of the width).
    fn row_rgb(std: &Standard, f: &[u8]) -> Vec<[f64; 3]> {
        let w = std.width;
        (0..std.height)
            .map(|y| {
                let mut s = [0.0; 3];
                for x in w / 4..3 * w / 4 {
                    for c in 0..3 {
                        s[c] += f[(y * w + x) * 4 + c] as f64;
                    }
                }
                s.map(|v| v / (w / 2) as f64)
            })
            .collect()
    }

    /// Item 1: the comb's delay line is a fixed number of half subcarrier
    /// cycles, not the measured line period. A VCR-like signal: the luma
    /// and sync of every third line one sample late (the line period 909 /
    /// 910 / 911 samples), the chroma locked to the subcarrier. Before, the
    /// comb took its delay from the line period: those lines' comb was a
    /// quarter cycle off (−45° hue, 0.71× saturation).
    #[test]
    fn comb_delay_is_a_fixed_delay_line() {
        let std = Standard::new(System::NtscM);
        let c = Cfg::from(&decoder_params(), &std);
        assert!((c.comb_d - 910.0).abs() < 1e-9, "NTSC 1H = {}", c.comb_d);
        let pal = Cfg::from(&decoder_params(), &Standard::new(System::PalBG));
        // 567.5 cycles at 17.75 MHz
        assert!((pal.comb_d - 567.5 * 17.75e6 / 4_433_618.75).abs() < 1e-6, "PAL 2H = {}", pal.comb_d);
        let spl = std.spl;
        let run = |jitter: bool| {
            let (_, f, _) = yc_run(System::NtscM, |_, _| FLESH, &[], &[("yc", 1.0)], 5, |_, y, _| {
                if jitter {
                    let src = y.clone();
                    for n in 1..y.len() {
                        if (n / spl) % 3 == 0 {
                            y[n] = src[n - 1];
                        }
                    }
                }
            });
            row_rgb(&std, f.last().unwrap())
        };
        let (a, b) = (run(false), run(true));
        let h = std.height;
        let worst = (h / 8..7 * h / 8).map(|r| dist(a[r], b[r])).fold(0.0, f64::max);
        assert!(worst < 6.0, "worst row {worst}");
    }

    /// Item 2: the PAL V-switch is a flip-flop toggled every line, the
    /// ident only corrects its phase. Before, each line decided its own
    /// switch from its burst against the reference: with the reference
    /// lagging (crystal error, slow loop) one line type flipped (alternate
    /// rows −180° / 52° for a 115° hue).
    #[test]
    fn pal_v_switch_is_a_flip_flop() {
        let std = Standard::new(System::PalBG);
        let run = |dec: &[(&str, f32)]| row_rgb(&std, round_trip(System::PalBG, |_, _| FLESH, &[], dec, 8).1.as_slice());
        let r = run(&[("chroma_avg", 0.0)]);
        let e = run(&[("chroma_avg", 0.0), ("xtal_ppm", 10.0), ("burst_lock", 0.05)]);
        let h = std.height;
        let worst = (h / 8..7 * h / 8).map(|i| dist(r[i], e[i])).fold(0.0, f64::max);
        assert!(worst < 8.0, "worst row {worst}");
    }

    /// Item 22: the burst PLL is a 2nd-order loop: a crystal error leaves
    /// a small static phase error (the static gain: 80 Hz/°), no hue ramp
    /// along the line (the oscillator runs at the tracked frequency); out
    /// of its hold range it slips and the killer (synchronous) cuts the
    /// colour. Before: 20 ppm at gain 0.05 → 28° hue error; a source 300 Hz
    /// off → a 5° ramp along each line.
    #[test]
    fn burst_pll_tracks_frequency_within_its_hold_range() {
        let std = Standard::new(System::NtscM);
        let w = std.width;
        let hue = |f: &[u8], x0: usize, x1: usize| {
            let (mut u, mut v) = (0.0, 0.0);
            for y in std.height / 4..3 * std.height / 4 {
                for x in x0..x1 {
                    let i = (y * w + x) * 4;
                    let (r, g, b) = (f[i] as f64, f[i + 1] as f64, f[i + 2] as f64);
                    let yy = 0.299 * r + 0.587 * g + 0.114 * b;
                    u += b - yy;
                    v += r - yy;
                }
            }
            (0.877 * v).atan2(0.492 * u).to_degrees()
        };
        let pic = |_: usize, _: usize| [200u8, 120, 90];
        let r = round_trip(System::NtscM, pic, &[], &[], 6).1;
        let h0 = hue(&r, w / 4, 3 * w / 4);
        let (_, f, _) = round_trip(System::NtscM, pic, &[], &[("xtal_ppm", 20.0), ("burst_lock", 0.05)], 6);
        let e = wrap_pi((hue(&f, w / 4, 3 * w / 4) - h0).to_radians()).to_degrees();
        assert!(e.abs() < 3.0, "20 ppm: {e}°");
        let (_, f, _) = round_trip(System::NtscM, pic, &[("sc_off", 300.0)], &[], 6);
        let ramp = hue(&f, 3 * w / 4, w - 20) - hue(&f, 20, w / 4);
        assert!(ramp.abs() < 1.0, "ramp {ramp}°");
        // 100 ppm = 358 Hz against a ±100 Hz VCO: no lock, colour killed
        let (d, _, _) = round_trip(System::NtscM, pic, &[], &[("xtal_ppm", 100.0), ("apc_hold", 100.0)], 6);
        assert!(!d.status.color_on && d.status.burst_amp.abs() < 0.2 * std.burst_amp, "{:?}", d.status);
    }

    /// Items 5, 15, 32: the burst PLL and ACC work at any burst level (no
    /// fixed 30 % gate; the ACC reaches its range), the ACC follows its time
    /// constant, and the killer / ACC sense the burst synchronously (noise
    /// alone reads as no burst).
    #[test]
    fn weak_burst_acc_range_and_synchronous_killer() {
        let std = Standard::new(System::NtscM);
        let sat = |f: &[u8]| {
            let c = centre(&std, f);
            c.iter().cloned().fold(0.0, f64::max) - c.iter().cloned().fold(255.0, f64::min)
        };
        let r = sat(&round_trip(System::NtscM, |_, _| FLESH, &[], &[], 6).1);
        // burst and chroma at 20 %: the ACC (range 8) brings the colour back
        // (before: the reference / ACC never updated below 30 %: 0.2×)
        let weak = |dec: &[(&str, f32)], frames| {
            yc_run(System::NtscM, |_, _| FLESH, &[], dec, frames, |_, _, c| c.iter_mut().for_each(|v| *v *= 0.2))
        };
        let (_, f, _) = weak(&[("killer_thr", 5.0), ("acc_range", 8.0)], 8);
        let s = sat(f.last().unwrap());
        assert!(s > 0.85 * r && s < 1.15 * r, "weak burst: {s} vs {r}");
        // ACC time constant: chroma and burst halve from frame 5; two frames
        // later a fast ACC has made up for it, a 2 s one has not
        let step = |tau: f32| {
            let (_, f, _) = yc_run(System::NtscM, |_, _| FLESH, &[], &[("acc_tau", tau)], 7, |k, _, c| {
                if k >= 5 {
                    c.iter_mut().for_each(|v| *v *= 0.5)
                }
            });
            sat(f.last().unwrap())
        };
        let (fast, slow) = (step(1.0), step(2000.0));
        assert!(fast > 0.85 * r && slow < 0.65 * r, "ACC step: fast {fast} slow {slow} (ref {r})");
        // no burst, 0.1 V noise: reads as no burst (before: 24 % of nominal)
        let mut rng = Rng(7);
        let (d, _, _) = yc_run(System::NtscM, |_, _| [128; 3], &[("color", 0.0)], &[], 6, |_, y, _| {
            y.iter_mut().for_each(|v| *v += 0.1 * rng.gauss())
        });
        assert!(d.status.burst_amp.abs() < 0.05 * std.burst_amp && !d.status.color_on, "{:?}", d.status);
    }

    /// Items 9, 24: the chroma band-pass and low-passes follow the
    /// bandwidth settings (−3 dB of the whole channel at the setting; I/Q:
    /// the vestigial-sideband band-pass, flat for the wide I); the luma
    /// notch's band-stop is −3 dB at its width (checked at ±0.6 MHz).
    #[test]
    fn chroma_filters_follow_the_settings() {
        let std = Standard::new(System::NtscM);
        let (fs, fsc) = (std.fs, std.fsc);
        let lpf_db = |p: &ParamSet, demod: usize, b: f64| {
            let (bpf, lpf, dm) = Decoder::chroma_filters(&std, demod, p);
            let lp = dm.map(|d| d[0].clone()).unwrap_or(lpf);
            0.5 * (fir_mag(&bpf, fsc - b, fs) + fir_mag(&bpf, fsc + b, fs)) * fir_mag(&lp, b, fs)
        };
        let mut p = decoder_params();
        for bw in [0.5f32, 1.3, 2.0] {
            p.set("chroma_bw", bw);
            let g = lpf_db(&p, 0, bw as f64 * 1e6);
            assert!((g - 0.707).abs() < 0.03, "chroma_bw {bw}: {g}");
        }
        p.set("dm_i_bw", 1.3);
        let g = lpf_db(&p, 1, 1.0e6);
        assert!(g > 0.85, "I at 1.0 MHz: {g}");
        assert!((lpf_db(&p, 1, 1.3e6) - 0.707).abs() < 0.05);
        let [n1, n2] = Biquad::bandstop4(fsc - 0.6e6, fsc + 0.6e6, fs);
        let m = |f: f64| n1.mag(f, fs) * n2.mag(f, fs);
        assert!((m(fsc - 0.6e6) - 0.707).abs() < 0.01 && m(fsc) < 1e-3 && m(2.0e6) > 0.97 && m(1.0) > 0.999, "{} {} {}", m(fsc - 0.6e6), m(fsc), m(2.0e6));
    }

    /// Items 21, 31, 33, 37, 38: the PAL-D delay line is the PAL default
    /// and acts on PAL composite only (not on component / RGB, not on
    /// NTSC); component / RGB report colour present from their colour-
    /// difference signals; a comb on NTSC-4.43 is reported as the notch;
    /// the comb labels name the PAL delays.
    #[test]
    fn colour_options_scope_and_status() {
        let p = decoder_params();
        assert!(p.on("chroma_avg"));
        let ntsc = |dec: &[(&str, f32)]| round_trip(System::NtscM, |x, _| if x % 64 < 32 { FLESH } else { [40, 90, 200] }, &[], dec, 4).1;
        assert_eq!(ntsc(&[("chroma_avg", 0.0)]), ntsc(&[("chroma_avg", 1.0)]));
        let std = Standard::new(System::NtscM);
        let (w, h) = (std.width, std.height);
        let img = ntsc_base::stage::FieldImage::from_rgb8(w, h, &(0..w * h).flat_map(|i| if (i / w) % 2 == 0 { FLESH } else { [40, 90, 200] }).collect::<Vec<u8>>());
        let comp = |input: f32, avg: f32, color: f32| {
            let mut e = crate::encoder::Encoder::new(std.clone());
            let mut ep = crate::encoder::encoder_params();
            ep.set("outputs", input);
            ep.set("color", color);
            let mut d = Decoder::new(std.clone());
            let mut dp = decoder_params();
            dp.set("input", input);
            dp.set("chroma_avg", avg);
            d.set_params(&dp);
            let mut block = ntsc_base::stage::Block::new();
            let mut last = Vec::new();
            for _ in 0..4 {
                e.encode_block([&img, &img], &mut block, &ep);
                if color == 0.0 {
                    // Y only patched: Pb / Pr (R / B) carry nothing
                    block.wires.retain(|x| ![wire::PB, wire::PR].contains(&x.0));
                }
                d.feed_block(&block);
                if let Some(f) = d.fields_out.drain(..).last() {
                    last = f.0;
                }
            }
            (last, d.status)
        };
        for input in [2.0, 3.0] {
            let (a, st) = comp(input, 0.0, 1.0);
            let (b, _) = comp(input, 1.0, 1.0);
            assert_eq!(a, b, "input {input}: chroma_avg must not act");
            assert!(st.no_burst && st.color_on, "{st:?}");
        }
        let (_, st) = comp(2.0, 1.0, 0.0);
        assert!(st.no_burst && !st.color_on, "component, Y only: {st:?}");
        let (d, _, _) = {
            let s = Standard::new(System::Ntsc443);
            let (d, f, p) = round_trip(System::Ntsc443, |_, _| FLESH, &[], &[("yc", 1.0)], 3);
            assert_eq!(s.comb_lines, 0);
            (d, f, p)
        };
        assert!(d.status.yc_fallback && d.status.yc_note().is_some());
        let yc = p.0.iter().find(|x| x.key == "yc").unwrap();
        let ntsc_base::stage::ParamKind::Choice(opts) = &yc.kind else { panic!() };
        assert!(opts[1].contains("PAL 2H") && opts[4].contains("PAL ±2H"));
    }

    /// Mean (hue °, saturation) of the picture centre (RGB → U, V).
    fn hue_sat(std: &Standard, f: &[u8]) -> (f64, f64) {
        let c = centre(std, f);
        let y = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2];
        let (u, v) = (0.492 * (c[2] - y), 0.877 * (c[0] - y));
        (v.atan2(u).to_degrees(), u.hypot(v))
    }
    /// Per-row hue (°) over the middle half of each row.
    fn row_hue(std: &Standard, f: &[u8]) -> Vec<f64> {
        row_rgb(std, f)
            .iter()
            .map(|c| {
                let y = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2];
                (0.877 * (c[0] - y)).atan2(0.492 * (c[2] - y)).to_degrees()
            })
            .collect()
    }
    /// Gaussian noise source for the yc_run post hooks.
    fn gauss_src(mut seed: u64) -> impl FnMut() -> f32 {
        move || {
            let mut uni = || {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                ((seed >> 11) as f64 + 0.5) / (1u64 << 53) as f64
            };
            let (u1, u2) = (uni(), uni());
            ((-2.0 * u1.ln()).sqrt() * (2.0 * PI * u2).cos()) as f32
        }
    }

    /// Findings 2 items 1, 15: the PAL APC detector's reference is switched
    /// ±45° with the flip-flop, so the swinging burst does not step the
    /// oscillator line by line (before: a fixed hue / saturation error the
    /// delay line cannot cancel: +9° and +28 % at gain 0.5, +24° at 1); at
    /// every loop speed the hue and saturation are those of a slow loop.
    #[test]
    fn pal_burst_loop_ignores_the_swinging_burst() {
        let std = Standard::new(System::PalBG);
        let run = |dec: &[(&str, f32)]| hue_sat(&std, &round_trip(System::PalBG, |_, _| FLESH, &[], dec, 6).1);
        let (h0, s0) = run(&[("burst_lock", 0.02)]);
        for bl in [0.1f32, 0.5, 1.0] {
            for avg in [1.0f32, 0.0] {
                let (h, s) = run(&[("burst_lock", bl), ("chroma_avg", avg)]);
                eprintln!("PAL gain {bl} avg {avg}: hue {h:.2} ({h0:.2}) sat {s:.2} ({s0:.2})");
                assert!((h - h0).abs() < 0.6 && (s / s0 - 1.0).abs() < 0.02, "gain {bl} avg {avg}: hue {h} vs {h0}, sat {s} vs {s0}");
            }
        }
    }

    /// The PAL loop has no false lock: from either flip-flop phase and any
    /// oscillator phase it locks with the ident right and the colour on
    /// (with the reference switched by an unconfirmed flip-flop, an
    /// out-of-phase flip-flop and the oscillator 90° off read ident 0:
    /// colour killed for good — seen on the `procamp_*_PALBG` patches).
    #[test]
    fn pal_loop_locks_from_any_start() {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(System::PalBG);
        let (w, h) = (std.width, std.height);
        let img = FieldImage::from_rgb8(w, h, &(0..w * h).flat_map(|_| FLESH).collect::<Vec<u8>>());
        for sw in [1.0f32, -1.0] {
            for ph in [0.0f64, 0.5 * PI, -0.5 * PI, PI] {
                for bl in [0.1f32, 1.0] {
                    let mut e = crate::encoder::Encoder::new(std.clone());
                    let ep = crate::encoder::encoder_params();
                    let mut d = Decoder::new(std.clone());
                    let mut dp = decoder_params();
                    dp.set("burst_lock", bl);
                    d.set_params(&dp);
                    let mut block = Block::new();
                    for f in 0..6 {
                        e.encode_block([&img, &img], &mut block, &ep);
                        if f == 0 {
                            (d.pal_sw, d.pll_ph) = (sw, ph);
                        }
                        d.feed_block(&block);
                    }
                    let st = d.status;
                    assert!(st.color_on && (st.burst_amp / std.burst_amp - 1.0).abs() < 0.05, "sw {sw} ph {ph} gain {bl}: {st:?}");
                }
            }
        }
    }

    /// Findings 2 item 3: the loop's poles lie inside the unit circle for
    /// every setting in the parameters' ranges, and the static gain is the
    /// one set (ki / eps) wherever the loop shape allows it. A fast,
    /// underdamped loop with a high static gain (gain 1, damping 0.3,
    /// 1000 Hz/°) keeps the colour (before: killed, or a ±14° line-to-line
    /// hue oscillation).
    #[test]
    fn burst_loop_is_stable_at_every_setting() {
        let line_t = 64e-6;
        for &kp in &[0.01, 0.05, 0.1, 0.3, 0.5, 0.8, 0.95, 1.0] {
            for &z in &[0.3, 0.5, 0.7, 1.0, 1.5, 2.0] {
                for &dc in &[5.0, 20.0, 80.0, 300.0, 1000.0] {
                    let kdc = 2.0 * PI * line_t * dc * (180.0 / PI);
                    let (kpp, ki, eps) = apc_coeffs(kp, z, kdc);
                    // z² − b z + c
                    let (b, c) = (2.0 - eps - kpp - ki, 1.0 - eps - kpp);
                    let disc = b * b - 4.0 * c;
                    let rmax = if disc >= 0.0 {
                        ((b.abs() + disc.sqrt()) / 2.0).abs()
                    } else {
                        c.sqrt()
                    };
                    assert!(rmax < 1.0 - 1e-6 && kpp >= 0.0, "kp {kp} ζ {z} dc {dc}: |z| {rmax} kp' {kpp}");
                    if kpp > 0.0 {
                        assert!((ki / eps / kdc - 1.0).abs() < 1e-9, "static gain");
                    }
                }
            }
        }
        let std = Standard::new(System::NtscM);
        let fast = [("burst_lock", 1.0), ("apc_damp", 0.3), ("apc_dc", 1000.0)];
        for hold in [800.0f32, 5000.0] {
            let mut dec = fast.to_vec();
            dec.push(("apc_hold", hold));
            let (d, f, _) = round_trip(System::NtscM, |_, _| FLESH, &[], &dec, 6);
            let hs = row_hue(&std, &f);
            let m = hs[std.height / 4..3 * std.height / 4].iter().sum::<f64>() / (std.height / 2) as f64;
            let sd = (hs[std.height / 4..3 * std.height / 4].iter().map(|h| (h - m).powi(2)).sum::<f64>() / (std.height / 2) as f64).sqrt();
            assert!(d.status.color_on && sd < 1.5, "hold {hold}: colour {} row hue SD {sd}", d.status.color_on);
        }
    }

    /// Findings 2 item 15: the static gain acts as labelled at any loop
    /// speed (100 ppm = 358 Hz at 20 Hz/°: 17.9°; before 11° with a 5° ramp
    /// along the line: the integrator was dropped, the proportional step
    /// ran the VCO off frequency between bursts) and the locked loop leaves
    /// no hue ramp.
    #[test]
    fn burst_loop_static_gain_without_ramp() {
        let std = Standard::new(System::NtscM);
        let w = std.width;
        let pic = |_: usize, _: usize| [200u8, 120, 90];
        let seg = |f: &[u8], x0: usize, x1: usize| {
            let (mut u, mut v) = (0.0, 0.0);
            for y in std.height / 4..3 * std.height / 4 {
                for x in x0..x1 {
                    let i = (y * w + x) * 4;
                    let (r, g, b) = (f[i] as f64, f[i + 1] as f64, f[i + 2] as f64);
                    let yy = 0.299 * r + 0.587 * g + 0.114 * b;
                    u += b - yy;
                    v += r - yy;
                }
            }
            (0.877 * v).atan2(0.492 * u).to_degrees()
        };
        let r = round_trip(System::NtscM, pic, &[], &[], 6).1;
        let h0 = seg(&r, w / 4, 3 * w / 4);
        for (bl, dc) in [(0.5f32, 20.0f32), (1.0, 80.0), (0.1, 80.0)] {
            let (_, f, _) = round_trip(System::NtscM, pic, &[], &[("burst_lock", bl), ("apc_dc", dc), ("xtal_ppm", 100.0)], 8);
            let e = h0 - seg(&f, w / 4, 3 * w / 4);
            let want = 100e-6 * std.fsc / dc as f64;
            let ramp = seg(&f, 3 * w / 4, w - 20) - seg(&f, 20, w / 4);
            eprintln!("gain {bl} {dc} Hz/°: error {e:.2}° (static {want:.2}°) ramp {ramp:.2}°");
            assert!((e - want).abs() < 1.0 && ramp.abs() < 0.5, "gain {bl} {dc}: {e}° vs {want}°, ramp {ramp}°");
        }
    }

    /// Findings 2 items 13, 14: keyed lines without a burst (the lower
    /// half of every field) leave the oscillator at its frequency (no
    /// detector offset or held PAL swing integrated: before PAL drifted
    /// 65 → 96°, NTSC −4° / −20° at gain 0.5) and the PAL ident only
    /// decays there: noise does not re-phase the V-switch (before: 30–46
    /// rows a field with V inverted).
    #[test]
    fn missing_burst_holds_oscillator_and_ident() {
        for (sys, noise) in [(System::PalBG, 0.0f32), (System::PalBG, 0.1), (System::NtscM, 0.0), (System::PalM, 0.0)] {
            let std = Standard::new(sys);
            let spl = std.spl;
            let (b0, b1) = (
                std.lead as f64 + (std.burst_start - 0.5e-6) * std.fs,
                std.lead as f64 + (std.burst_start + std.burst_cycles / std.fsc + 0.8e-6) * std.fs,
            );
            let half = std.lines / 2;
            let lower = |l: usize| {
                let k = if l > half { l - half } else { l };
                k > half / 2 + 10 && k < half - 8
            };
            let mut g = gauss_src(0x1234_5678_9abc_def1);
            // (noise: the default loop speed; a fast loop random-walks far
            // on the noise there, which also rotates V, see below)
            for bl in if noise > 0.0 { vec![0.1f32] } else { vec![0.1f32, 0.5] } {
                let (_, f, _) = yc_run(sys, |_, _| FLESH, &[], &[("burst_lock", bl), ("chroma_avg", 0.0)], 6, |_, y, c| {
                    for l in 1..=std.lines {
                        if lower(l) {
                            let a = (l - 1) * spl;
                            for k in (a + b0 as usize)..(a + b1 as usize).min(c.len()) {
                                c[k] = 0.0;
                            }
                        }
                    }
                    if noise > 0.0 {
                        y.iter_mut().for_each(|v| *v += noise * g());
                    }
                });
                let fr = f.last().unwrap();
                let hs = row_hue(&std, fr);
                let h = std.height;
                let top = hs[h / 8..3 * h / 8].iter().sum::<f64>() / (h / 4) as f64;
                let worst = hs[h / 8..7 * h / 8].iter().map(|x| wrap_pi((x - top).to_radians()).to_degrees().abs()).fold(0.0, f64::max);
                // V-switch: V of the flesh tone is positive on every row
                let rows = row_rgb(&std, fr);
                let vneg = rows[h / 8..7 * h / 8].iter().filter(|c| c[0] < 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2]).count();
                eprintln!("{sys:?} gain {bl} noise {noise}: worst hue {worst:.1}°, V inverted rows {vneg}");
                // (in noise the detector's noise output on the burst-less
                // lines random-walks the oscillator, as a real loop's: only
                // the V-switch is checked there)
                assert!((noise > 0.0 || worst < 3.0) && vneg == 0, "{sys:?} gain {bl} noise {noise}: hue {worst}°, {vneg} rows V inverted");
            }
        }
    }

    /// Findings 2 item 2: a PAL oscillator outside its hold range beats
    /// against the burst; the ident averages to ~0 and the killer cuts the
    /// colour (before: the flip-flop rectified the beat, colour on with
    /// beat colours); NTSC the same.
    #[test]
    fn unheld_oscillator_kills_the_colour() {
        for sys in [System::PalBG, System::PalM, System::NtscM] {
            for (xt, hold) in [(100.0f32, 300.0f32), (100.0, 50.0)] {
                let (d, _, _) = round_trip(sys, |_, _| FLESH, &[], &[("xtal_ppm", xt), ("apc_hold", hold)], 8);
                eprintln!("{sys:?} {xt} ppm hold {hold}: {:?}", (d.status.burst_amp, d.status.burst_phase, d.status.color_on));
                assert!(!d.status.color_on, "{sys:?} {xt} ppm, hold {hold} Hz: colour on");
            }
        }
    }

    /// PAL composite = luma + k × chroma (burst included), the V-switch
    /// flip-flop inverted before frame `flip` (a break in the line
    /// sequence: a delay step, a tape's field break); every field snapshot.
    fn pal_feed(sys: System, k: f32, dec: &[(&str, f32)], frames: usize, flip: Option<usize>) -> (Decoder, Vec<Vec<u8>>) {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(sys);
        let (mut e1, mut e2) = (crate::encoder::Encoder::new(std.clone()), crate::encoder::Encoder::new(std.clone()));
        let mut d = Decoder::new(std.clone());
        let ep = crate::encoder::encoder_params();
        let mut em = ep.clone();
        em.set("color", 0.0);
        let mut dp = decoder_params();
        for &(n, v) in dec {
            dp.set(n, v);
        }
        d.set_params(&dp);
        let (w, h) = (std.width, std.height);
        let img = FieldImage::from_rgb8(w, h, &(0..w * h).flat_map(|_| FLESH).collect::<Vec<u8>>());
        let (mut b1, mut b2) = (Block::new(), Block::new());
        let mut out = Vec::new();
        for f in 0..frames {
            e1.encode_block([&img, &img], &mut b1, &ep);
            e2.encode_block([&img, &img], &mut b2, &em);
            if flip == Some(f) {
                d.pal_sw = -d.pal_sw;
            }
            let v: Vec<f32> = b1.video.iter().zip(&b2.video).map(|(a, b)| b + k * (a - b)).collect();
            d.feed(&v);
            out.extend(d.fields_out.drain(..).map(|x| x.0));
        }
        (d, out)
    }

    /// Per row: (U, V) of the row's mean colour (0…1 RGB, BT.601).
    fn row_uv(std: &Standard, f: &[u8]) -> Vec<(f64, f64)> {
        row_rgb(std, f)
            .iter()
            .map(|c| {
                let y = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2];
                (0.492 * (c[2] - y) / 255.0, 0.877 * (c[0] - y) / 255.0)
            })
            .collect()
    }

    /// Findings 3 items 11, 13: the PAL V-switch never sticks. A static
    /// phase error (crystal ±100 / 150 ppm: 5.5–8°) leaves the colour on
    /// and right (before: the held flip-flop's ident read −sin of the
    /// error, below the level for ever: colour killed every frame, V
    /// inverted on alternate lines with the killer off); a 5 % burst
    /// within the ACC range re-phases it from either phase (before: its
    /// ident never reached the absolute 5 % level: V inverted for good).
    #[test]
    fn pal_v_switch_never_sticks() {
        for sys in [System::PalBG, System::PalM] {
            let std = Standard::new(sys);
            let h = std.height;
            let (h0, s0) = hue_sat(&std, &round_trip(sys, |_, _| FLESH, &[], &[], 6).1);
            for (xt, kill) in [(100.0f32, 1.0f32), (-100.0, 1.0), (150.0, 1.0), (100.0, 0.0)] {
                let dec = [("xtal_ppm", xt), ("color_killer", kill), ("chroma_avg", kill)];
                let (d, f, _) = round_trip(sys, |_, _| FLESH, &[], &dec, 8);
                let (hh, s) = hue_sat(&std, &f);
                let vneg = row_uv(&std, &f)[h / 8..7 * h / 8].iter().filter(|p| p.1 < 0.0).count();
                eprintln!("{sys:?} {xt} ppm killer {kill}: colour {} hue {hh:.1} ({h0:.1}) sat {s:.1} ({s0:.1}) V<0 rows {vneg}", d.status.color_on);
                assert!(d.status.color_on && vneg == 0 && (s / s0 - 1.0).abs() < 0.03 && (hh - h0).abs() < 10.0, "{sys:?} {xt} ppm killer {kill}");
            }
        }
        for flip in [None, Some(0)] {
            let std = Standard::new(System::PalBG);
            let (d, f) = pal_feed(System::PalBG, 0.05, &[("killer_thr", 2.0), ("acc_range", 16.0)], 20, flip);
            let uv = row_uv(&std, f.last().unwrap());
            let vneg = uv[std.height / 8..7 * std.height / 8].iter().filter(|p| p.1 < 0.0).count();
            eprintln!("5 % burst, flip {flip:?}: colour {} V<0 rows {vneg}", d.status.color_on);
            assert!(d.status.color_on && vneg == 0, "5 % burst, flip {flip:?}: colour {}, {vneg} rows V inverted", d.status.color_on);
        }
    }

    /// Findings 3 item 12: a break in the V-switch sequence (the flip-flop
    /// out of phase) inverts V only, until the ident re-phases it; the
    /// oscillator and the synchronous ACC do not see the flip-flop (the
    /// switched reference takes the burst's own swing). Before: the
    /// reference switched with the wrong flip-flop showed the loop the
    /// burst ±90° alternating — rows at hue 62° (U wrong), colour falling
    /// to 0 then +26 % for a few frames.
    #[test]
    fn pal_v_switch_break_leaves_the_loop_alone() {
        let std = Standard::new(System::PalBG);
        let h = std.height;
        for dec in [vec![], vec![("chroma_avg", 0.0)], vec![("burst_lock", 0.5)]] {
            let (_, r) = pal_feed(System::PalBG, 1.0, &dec, 6, None);
            let r = row_uv(&std, r.last().unwrap());
            let (u0, v0) = r[h / 2];
            let c0 = u0.hypot(v0);
            let (_, f) = pal_feed(System::PalBG, 1.0, &dec, 8, Some(4));
            // the fields from the break on (2 per frame, frames 4…7)
            let n = f.len();
            let (mut worst_u, mut worst_v, mut inv) = (0.0f64, 0.0f64, 0usize);
            for fr in &f[n - 8..] {
                for &(u, v) in &row_uv(&std, fr)[h / 8..7 * h / 8] {
                    worst_u = worst_u.max((u - u0).abs() / c0);
                    // (rows where the flip-flop is held: V cancels in the
                    // delay line; the others V right or inverted at its size)
                    if v.abs() > 0.5 * v0 {
                        worst_v = worst_v.max((v.abs() - v0).abs() / c0);
                    }
                    inv += (v < 0.0) as usize;
                }
            }
            let last = row_uv(&std, f.last().unwrap());
            let vneg = last[h / 8..7 * h / 8].iter().filter(|p| p.1 < 0.0).count();
            eprintln!("{dec:?}: worst U {worst_u:.3} |V| {worst_v:.3} (of the chroma), inverted rows {inv}, last frame {vneg}");
            assert!(worst_u < 0.06 && worst_v < 0.06 && inv > 0 && vneg == 0, "{dec:?}: U {worst_u} V {worst_v} inverted {inv} last {vneg}");
        }
    }

    /// Findings 2 item 17: the averaging ACC is aligned for the set's own
    /// keying and time constant (the same filter run on the standard's
    /// burst pattern), so the saturation does not depend on the sync mode,
    /// the burst gate's coincidence keying or the ACC speed (before 0.989
    /// with analog sync + coincidence keying, 0.97 with a 0.1 ms ACC).
    #[test]
    fn acc_alignment_follows_keying_and_speed() {
        let std = Standard::new(System::NtscM);
        let sat = |dec: &[(&str, f32)]| hue_sat(&std, &round_trip(System::NtscM, |_, _| FLESH, &[], dec, 8).1).1;
        let r = sat(&[("sync_mode", 0.0), ("burst_key", 0.0)]);
        for dec in [vec![("sync_mode", 1.0), ("burst_key", 1.0)], vec![("sync_mode", 1.0), ("burst_key", 0.0)], vec![("acc_tau", 0.1)], vec![("acc_det", 1.0)]] {
            let s = sat(&dec);
            eprintln!("{dec:?}: sat {s:.3} vs {r:.3}");
            assert!((s / r - 1.0).abs() < 0.006, "{dec:?}: {s} vs {r}");
        }
    }

    /// Findings 2 item 16: the VIR loop's correction is limited to its
    /// range (default ±6 dB, hue ±45°): a VIR chroma reference at a quarter
    /// of its level (−12 dB) raises the colour by 2×, not 4× (before
    /// 0.25 … 4). A VCR's playback comb halves the line-19 reference: such
    /// a set over-saturates the tape up to the limit, as real VIR sets did.
    #[test]
    fn vir_correction_is_limited_to_its_range() {
        let std = Standard::new(System::NtscM);
        // the VIR chroma reference (12–36 µs on its 70 IRE pedestal; the
        // encoder inserts it with colour off too: it is in `y`), scaled by k
        let (a0, a1) = (std.lead + (12.5e-6 * std.fs) as usize, std.lead + (35.5e-6 * std.fs) as usize);
        let run = |dec: &[(&str, f32)], k: f32| {
            let (_, f, _) = yc_run(System::NtscM, |_, _| FLESH, &[("vir", 1.0)], dec, 30, |_, y, c| {
                for l in [19usize, 282] {
                    let a = (l - 1) * std.spl;
                    let r = a + a0..a + a1;
                    let ped = r.clone().map(|i| (y[i] + c[i]) as f64).sum::<f64>() as f32 / r.len() as f32;
                    for i in r {
                        y[i] = ped + k * (y[i] + c[i] - ped);
                        c[i] = 0.0;
                    }
                }
            });
            hue_sat(&std, f.last().unwrap()).1
        };
        let s0 = run(&[], 1.0);
        let s = run(&[("vir", 1.0), ("vir_tau", 0.05)], 0.3);
        let s6 = run(&[("vir", 1.0), ("vir_tau", 0.05), ("vir_range", 3.0)], 0.3);
        eprintln!("VIR at −12 dB: sat ×{:.2} (±6 dB), ×{:.2} (±3 dB)", s / s0, s6 / s0);
        assert!((s / s0 - 2.0).abs() < 0.12 && (s6 / s0 - 1.41).abs() < 0.1, "{} {}", s / s0, s6 / s0);
    }

    /// Findings 2 item 22: colorstripe (part of the burst phase-inverted on
    /// 2 of 17 / 4 of 21 lines) lowers a synchronous ACC detector's mean
    /// reading, so the colour rises (US7545937: ACC gain modulated, over-
    /// saturation), while a phase-blind envelope (average / peak) ACC reads
    /// the burst's amplitude and is not moved (before, it read the burst's
    /// vector over the gate: a partly inverted burst read low there too).
    #[test]
    fn colorstripe_moves_only_a_synchronous_acc() {
        let std = Standard::new(System::NtscM);
        let sat = |cp: f32, det: f32| hue_sat(&std, &round_trip(System::NtscM, |_, _| FLESH, &[("cp_mode", cp)], &[("acc_det", det)], 8).1).1;
        for det in [0.0f32, 1.0, 2.0] {
            let s0 = sat(0.0, det);
            let (s2, s3) = (sat(2.0, det) / s0, sat(3.0, det) / s0);
            eprintln!("acc_det {det}: colorstripe 2-line ×{s2:.3}, 4-line ×{s3:.3}");
            if det == 0.0 {
                assert!(s2 > 1.1 && s3 > s2, "{s2} {s3}");
            } else {
                assert!((s2 - 1.0).abs() < 0.03 && (s3 - 1.0).abs() < 0.03, "{det}: {s2} {s3}");
            }
        }
    }

    /// Findings 2 item 18: SECAM's colour-difference low-pass is −3 dB at
    /// `chroma_bw` (a windowed sinc is −6 dB at its cut-off: it was 0.5).
    #[test]
    fn secam_chroma_bandwidth_is_minus_3_db() {
        let std = Standard::new(System::SecamL);
        for bw in [0.8f32, 1.3, 1.8] {
            let mut d = Decoder::new(std.clone());
            let mut p = decoder_params();
            p.set("chroma_bw", bw);
            d.set_params(&p);
            let g = fir_mag(&d.secam_lpf, bw as f64 * 1e6, std.fs);
            assert!((g - std::f64::consts::FRAC_1_SQRT_2).abs() < 0.01, "{bw} MHz: {g}");
        }
    }

    /// Findings 2 item 19: the receiver's luma delay line matches the luma
    /// filters' own delay (notch, ceramic trap, roll-off), so a luma edge
    /// sits where the S-Video (unfiltered) one does (before 30–120 ns late).
    #[test]
    fn luma_delay_line_matches_the_luma_filters() {
        for sys in [System::PalBG, System::SecamL, System::NtscM] {
            let std = Standard::new(sys);
            let w = std.width;
            let edge = |dec: &[(&str, f32)]| {
                // (the encoder's S-Video outputs too: the reference edge)
                let (_, f, _) = round_trip(sys, |x, _| if x < w / 2 { [60, 60, 60] } else { [190, 190, 190] }, &[("outputs", 1.0)], dec, 4);
                // the 50 % crossing, averaged over the middle rows
                let mut s = 0.0;
                let rows = std.height / 4..3 * std.height / 4;
                for y in rows.clone() {
                    let r = |x: usize| f[(y * w + x) * 4 + 1] as f64;
                    let (lo, hi) = (r(w / 2 - 20), r(w / 2 + 20));
                    let m = 0.5 * (lo + hi);
                    let x = (w / 2 - 15..w / 2 + 15).find(|&x| (r(x) - m) * (r(x + 1) - m) <= 0.0 && r(x) != r(x + 1)).unwrap();
                    s += x as f64 + (m - r(x)) / (r(x + 1) - r(x));
                }
                s / rows.len() as f64 * 1e9 / std.pix_rate
            };
            let sv = edge(&[("input", 1.0)]);
            for yc in [0.0f32, 2.0, 3.0] {
                let e = edge(&[("yc", yc)]) - sv;
                eprintln!("{sys:?} yc {yc}: luma {e:.1} ns vs S-Video");
                assert!(e.abs() < 15.0, "{sys:?} yc {yc}: {e} ns");
            }
        }
    }

    /// Findings 2 item 20: with the fast killer the status reports the
    /// field truthfully: colour on when any picture line is coloured, and
    /// the share of them (before: the last line's state).
    #[test]
    fn fast_killer_status_reports_the_coloured_share() {
        let std = Standard::new(System::PalBG);
        let mut g = gauss_src(0x9e37_79b9_7f4a_7c15);
        let (_, f, sts) = yc_run(
            System::PalBG,
            |_, _| FLESH,
            &[],
            // (digital sync, as when the test was made: Analog is the default
            // since v0.8.113)
            &[("sync_mode", 0.0), ("killer_mode", 1.0), ("killer_thr", 90.0), ("killer_tau", 0.1), ("killer_hyst", 0.0)],
            6,
            |_, y, _| y.iter_mut().for_each(|v| *v += 0.05 * g()),
        );
        let fr = f.last().unwrap();
        let rows = row_rgb(&std, fr);
        let col = rows.iter().filter(|c| (c[0] - c[2]).abs() > 12.0).count() as f32 / rows.len() as f32;
        let st = sts.last().unwrap();
        eprintln!("coloured rows {col:.2}, status {:?}", (st.color_on, st.color_share));
        assert!(col > 0.05 && col < 0.98, "test needs bands: {col}");
        assert!(st.color_on && (st.color_share - col).abs() < 0.25, "share {} vs {col}", st.color_share);
    }

    /// Findings 3 item 17: the fast killer keeps its hysteresis (default
    /// 3 dB about 10 %: off below 8.4 %, on above 11.9 %). Its reading is
    /// aligned on the standard's burst (SECAM: rest-carrier) pattern, so the
    /// burst-less lines of each V interval do not dip it (before: off at
    /// 9–11 %, on at 11.5 %; SECAM off at ≤ 10 %, bands at 11 %).
    #[test]
    fn fast_killer_keeps_its_hysteresis() {
        // (SECAM: the rest carrier's ident reads ~1.15 × its level here)
        for (sys, lv) in [(System::NtscM, [0.09f32, 0.08, 0.11, 0.13]), (System::PalBG, [0.09, 0.08, 0.11, 0.13]), (System::SecamL, [0.10, 0.06, 0.09, 0.14])] {
            // the burst (and chroma) from 1 to `b` at frame 3, or from 0
            let run = |from: f32, b: f32| {
                let (_, _, sts) = yc_run(sys, |_, _| FLESH, &[], &[("killer_mode", 1.0)], 8, |f, _, c| {
                    let k = if f >= 3 { b } else { from };
                    c.iter_mut().for_each(|v| *v *= k)
                });
                sts.last().unwrap().color_share
            };
            let (d_on, d_off, u_off, u_on) = (run(1.0, lv[0]), run(1.0, lv[1]), run(0.0, lv[2]), run(0.0, lv[3]));
            eprintln!("{sys:?} {lv:?}: down {d_on} {d_off}; up {u_off} {u_on}");
            assert!(d_on == 1.0 && d_off == 0.0 && u_off == 0.0 && u_on == 1.0, "{sys:?}: {:?}", (d_on, d_off, u_off, u_on));
        }
    }

    /// Findings 3 item 18: the comb's fractional delay error costs only
    /// the phase error's own loss (3-line comb: ½ + ½ cos 2π·fsc·τ; before,
    /// the 4-point Lagrange added its own: 10 ns 0.965 for 0.987, 40 ns
    /// 0.77 for 0.82).
    #[test]
    fn comb_delay_error_costs_only_its_phase_error() {
        let std = Standard::new(System::NtscM);
        let sat = |ns: f32| hue_sat(&std, &round_trip(System::NtscM, |_, _| FLESH, &[], &[("yc", 4.0), ("comb_err", ns)], 4).1).1;
        let s0 = sat(0.0);
        for ns in [5.0f32, 10.0, 25.0, 40.0] {
            let want = 0.5 + 0.5 * (2.0 * PI * std.fsc * ns as f64 * 1e-9).cos();
            let got = sat(ns) / s0;
            eprintln!("comb_err {ns} ns: {got:.4} (phase-error loss {want:.4})");
            assert!((got / want - 1.0).abs() < 0.01, "{ns} ns: {got} vs {want}");
        }
    }

    /// Findings 3 item 19: the luma roll-off is −3 dB at its setting (Q 0.6
    /// section; before: f0 = the setting, −4.4 dB there).
    #[test]
    fn luma_roll_off_is_minus_3_db_at_its_setting() {
        for sys in [System::NtscM, System::PalBG, System::SecamL] {
            let std = Standard::new(sys);
            for f in [2.0f32, 3.0, 4.0] {
                let mut d = Decoder::new(std.clone());
                let mut dp = decoder_params();
                dp.set("yc", 2.0);
                dp.set("y_roll", f);
                d.set_params(&dp);
                let lp = d.y_roll.expect("roll-off");
                let db = 20.0 * lp.mag(f as f64 * 1e6, std.fs).log10();
                assert!((db + 3.01).abs() < 0.05, "{sys:?} {f} MHz: {db:.2} dB");
            }
        }
    }

    /// Findings 3 items 15, 16: VIR works only on a locked V (line 19
    /// counted from the vertical sync; with a free-running V and no VIR
    /// sent the set stays on manual: before, picture content was taken as
    /// the reference — hue pinned +45°, colour ×1.28) and, in control
    /// without *preference*, the hue knob is out of the loop at any
    /// setting (before: hue 90 → +45°, 180 → +135°).
    #[test]
    fn vir_needs_a_locked_v_and_bypasses_the_hue_knob() {
        let std = Standard::new(System::NtscM);
        let pic = |_: usize, _: usize| FLESH;
        let right = centre(&std, &round_trip(System::NtscM, pic, &[], &[], 30).1);
        let vir = [("vir", 1.0), ("vir_tau", 0.1)];
        for hue in [60.0f32, 90.0, 180.0] {
            let got = centre(&std, &round_trip(System::NtscM, pic, &[("vir", 1.0)], &[&vir[..], &[("hue", hue)]].concat(), 30).1);
            assert!(dist(got, right) < 4.0, "VIR, hue knob {hue}: {got:?} vs {right:?}");
        }
        let unl = [("sync_mode", 1.0), ("v_hold", -12.0)];
        let (d, a, _) = round_trip(System::NtscM, pic, &[], &[&vir[..], &unl[..]].concat(), 30);
        let (_, b, _) = round_trip(System::NtscM, pic, &[], &unl, 30);
        assert!(!d.status.v_locked && d.trk.vir_miss.is_none() && a == b, "unlocked V: VIR {:?}", d.trk.vir_miss);
    }

    /// Findings 3 item 21: the hue drift of an ageing set wanders slowly
    /// (two smoothing stages over `hue_drift_tau`): no field-to-field jitter
    /// (before: a per-field random walk, 0.4–1.5° between fields at 30°).
    #[test]
    fn hue_drift_is_slow() {
        let run = |tau: f32| {
            use ntsc_base::stage::{Block, FieldImage};
            let std = Standard::new(System::NtscM);
            let mut e = crate::encoder::Encoder::new(std.clone());
            let mut d = Decoder::new(std.clone());
            let ep = crate::encoder::encoder_params();
            let mut dp = decoder_params();
            dp.set("hue_drift", 30.0);
            dp.set("hue_drift_tau", tau);
            d.set_params(&dp);
            let img = FieldImage::from_rgb8(std.width, std.height, &vec![128u8; std.width * std.height * 3]);
            let mut b = Block::new();
            let mut xs = vec![0.0f64];
            for _ in 0..40 {
                e.encode_block([&img, &img], &mut b, &ep);
                d.feed_block(&b);
                xs.push(d.drift * 30.0);
            }
            let step = xs.windows(2).map(|p| (p[1] - p[0]).abs()).fold(0.0, f64::max);
            let span = xs.iter().cloned().fold(f64::MIN, f64::max) - xs.iter().cloned().fold(f64::MAX, f64::min);
            (step, span)
        };
        let ((s60, _), (s1, span1)) = (run(60.0), run(1.0));
        eprintln!("hue drift per frame: τ 60 s {s60:.4}°, τ 1 s {s1:.4}° (span {span1:.2}°)");
        assert!(s60 < 0.02 && s1 < 1.5 && span1 > 0.2, "{s60} {s1} {span1}");
    }

    /// Findings 2 item 21: a monochrome picture in heavy noise never turns
    /// the colour on for a field (TDA3565 3 dB hysteresis, a 2-field delay:
    /// before, one field's noise mean over the threshold did).
    #[test]
    fn killer_ignores_noise_fields() {
        let mut g = gauss_src(0x0123_4567_89ab_cdef);
        let (_, _, sts) = yc_run(System::PalBG, |_, _| [128, 128, 128], &[("color", 0.0)], &[], 12, |_, y, _| {
            y.iter_mut().for_each(|v| *v += 0.3 * g())
        });
        assert!(sts.iter().all(|s| !s.color_on), "{:?}", sts.iter().map(|s| s.burst_amp).collect::<Vec<_>>());
    }

    /// Findings 2 item 39: component "colour present" finds a small
    /// saturated area (before: the picture's mean |U, V|: a 40 × 40 red
    /// square on grey read "none").
    #[test]
    fn component_colour_presence_finds_small_areas() {
        let std = Standard::new(System::NtscM);
        let (w, h) = (std.width, std.height);
        let st = |red: bool| {
            let img = ntsc_base::stage::FieldImage::from_rgb8(
                w,
                h,
                &(0..w * h)
                    .flat_map(|i| {
                        let (x, y) = (i % w, i / w);
                        if red && (300..340).contains(&x) && (200..240).contains(&y) { [220, 30, 30] } else { [128, 128, 128] }
                    })
                    .collect::<Vec<u8>>(),
            );
            let mut e = crate::encoder::Encoder::new(std.clone());
            let mut ep = crate::encoder::encoder_params();
            ep.set("outputs", 2.0);
            let mut d = Decoder::new(std.clone());
            let mut dp = decoder_params();
            dp.set("input", 2.0);
            d.set_params(&dp);
            let mut block = ntsc_base::stage::Block::new();
            for _ in 0..4 {
                e.encode_block([&img, &img], &mut block, &ep);
                d.feed_block(&block);
            }
            d.status
        };
        assert!(st(true).color_on && !st(false).color_on);
    }

    /// Findings 2 items 44, 45: the status burst is a magnitude (V, ≥ 0)
    /// with its phase against the oscillator; SECAM's is not limited at
    /// the nominal carrier (before: a carrier ×2 read 83 mV for 81 nominal;
    /// a beating oscillator read −130 mV).
    #[test]
    fn burst_status_is_a_magnitude() {
        let std = Standard::new(System::NtscM);
        let (d, _, _) = round_trip(System::NtscM, |_, _| FLESH, &[], &[], 4);
        assert!((d.status.burst_amp / std.burst_amp - 1.0).abs() < 0.05 && d.status.burst_phase.abs() < 5.0, "{:?}", d.status);
        for off in [205.0f32, 230.0] {
            let mut ok = true;
            let (_, _, sts) = yc_run(System::NtscM, |_, _| FLESH, &[("sc_off", off)], &[("apc_hold", 200.0)], 8, |_, _, _| {});
            for s in &sts {
                ok &= s.burst_amp >= 0.0;
            }
            assert!(ok, "{:?}", sts.iter().map(|s| s.burst_amp).collect::<Vec<_>>());
        }
        let ss = Standard::new(System::SecamL);
        let a = |k: f32| secam_feed(|_, _| FLESH, k, 0.0, &[], 6).0.status.burst_amp;
        let (a1, a2) = (a(1.0), a(2.0));
        assert!((a2 / a1 - 2.0).abs() < 0.1 && a1 > 0.5 * SECAM_REST as f32 * (ss.v_white - ss.v_black), "{a1} {a2}");
    }

    /// Colour killer: hysteresis keeps it off between its thresholds; the
    /// delay holds the colour off for that many fields.
    #[test]
    fn killer_hysteresis_and_delay() {
        let on = |dec: &[(&str, f32)], frames| round_trip(System::NtscM, |_, _| FLESH, &[], dec, frames).0.status.color_on;
        assert!(on(&[("killer_thr", 90.0), ("killer_hyst", 0.0)], 4));
        // on above 90·1.41 %, off below 90/1.41 %: starts off, stays off
        assert!(!on(&[("killer_thr", 90.0), ("killer_hyst", 6.0)], 6));
        assert!(!on(&[("killer_delay", 30.0)], 6));
        assert!(on(&[("killer_delay", 30.0)], 20));
        assert!(on(&[("killer_mode", 1.0)], 4));
        assert!(!on(&[("killer_mode", 1.0), ("killer_thr", 90.0), ("killer_hyst", 6.0)], 4));
        // defaults (findings 2 item 21): 3 dB, 2 fields
        let p = decoder_params();
        assert_eq!((p.get("killer_hyst"), p.get("killer_delay")), (3.0, 2.0));
        // SECAM: the same settings act on its ident level
        let secam = |dec: &[(&str, f32)]| round_trip(System::SecamL, |_, _| FLESH, &[], dec, 6).0.status.color_on;
        assert!(secam(&[]));
        eprintln!("SECAM ident {}", round_trip(System::SecamL, |_, _| FLESH, &[], &[], 6).0.status.burst_amp);
        assert!(!secam(&[("killer_thr", 90.0), ("killer_hyst", 12.0)]));
        assert!(!secam(&[("killer_delay", 30.0)]));
    }

    /// Partial DC restore lifts the black of a dark picture; the ABL dims a
    /// white one; the φ2 residual moves a bright line's picture right.
    #[test]
    fn dc_abl_and_flyback() {
        let std = Standard::new(System::NtscM);
        let run = |pic: [u8; 3], dec: &[(&str, f32)]| centre(&std, &round_trip(System::NtscM, |_, _| pic, &[], dec, 8).1)[1];
        let (blk, blk_ac) = (run([0, 0, 0], &[]), run([0, 0, 0], &[("dc_ratio", 30.0)]));
        assert!(blk_ac > blk + 40.0, "black {blk} -> {blk_ac}");
        let (wht, wht_ac) = (run([255; 3], &[]), run([255; 3], &[("dc_ratio", 30.0)]));
        assert!(wht_ac < wht - 20.0, "white {wht} -> {wht_ac}");
        let wht_abl = run([255; 3], &[("abl", 1.0)]);
        assert!(wht_abl < wht - 30.0, "ABL {wht} -> {wht_abl}");
        let w = std.width;
        let edge = |dec: &[(&str, f32)]| {
            let f = round_trip(System::NtscM, |x, _| if x < w / 2 { [255; 3] } else { [0; 3] }, &[], dec, 4).1;
            let y = std.height / 2;
            (w / 4..w).find(|&x| f[(y * w + x) * 4 + 1] < 128).unwrap_or(0) as f64
        };
        let d = edge(&[("afc2", 0.0), ("afc2_shift", 1.5)]) - edge(&[]);
        // about half the line white: ~0.5 · 1.5 µs · 13.5 px/µs
        assert!(d > 5.0 && d < 16.0, "shift {d}");
    }

    /// Heavy white noise (rms 1.6 × the sync amplitude, full bandwidth): the
    /// adaptive sync noise filter keeps the set locked; the fixed one does
    /// not.
    #[test]
    fn sync_survives_heavy_noise() {
        use ntsc_base::stage::{Block, FieldImage};
        let run = |fixed: bool| {
            let std = Standard::new(System::NtscM);
            let mut e = crate::encoder::Encoder::new(std.clone());
            let mut d = Decoder::new(std.clone());
            let ep = crate::encoder::encoder_params();
            let mut dp = decoder_params();
            dp.set("sync_nf", if fixed { 1.0 } else { 0.0 });
            d.set_params(&dp);
            let px: Vec<u8> = (0..std.width * std.height).flat_map(|i| [((i % std.width) * 255 / std.width) as u8; 3]).collect();
            let img = FieldImage::from_rgb8(std.width, std.height, &px);
            let mut block = Block::new();
            let mut rng = Rng(0xABCD_EF01_2345_6789);
            let sd = 1.6 * std.v_sync.abs();
            let mut lock = Vec::new();
            for _ in 0..30 {
                e.encode_block([&img, &img], &mut block, &ep);
                for v in block.video.iter_mut() {
                    *v += sd * rng.gauss();
                }
                d.feed_block(&block);
                d.fields_out.clear();
                lock.push(d.status.h_lock_ratio);
            }
            lock[20..].iter().sum::<f32>() / 10.0
        };
        let (a, f) = (run(false), run(true));
        eprintln!("h lock: adaptive {a:.3} fixed {f:.3}");
        assert!(a > 0.9 && f < 0.5, "adaptive {a} fixed {f}");
    }

    /// Gradual pairing: at 30 % one field's lines lean toward the other's
    /// rows — alternate rows differ in brightness (line structure); none
    /// with perfect interlace.
    #[test]
    fn gradual_pairing_shows_line_structure() {
        let std = Standard::new(System::NtscM);
        let rows = |pair: f32| {
            let f = round_trip(System::NtscM, |_, _| [120; 3], &[], &[("sync_mode", 1.0), ("il_pair", pair)], 12).1;
            let w = std.width;
            let mean = |par: usize| {
                let mut s = 0.0;
                let mut n = 0.0;
                for y in (std.height / 4..3 * std.height / 4).filter(|y| y % 2 == par) {
                    for x in w / 4..3 * w / 4 {
                        s += f[(y * w + x) * 4 + 1] as f64;
                        n += 1.0;
                    }
                }
                s / n
            };
            (mean(0), mean(1))
        };
        let (a, b) = rows(0.0);
        assert!((a - b).abs() < 2.0, "interlaced {a} {b}");
        let (a, b) = rows(30.0);
        assert!((a - b).abs() > 20.0, "30 % paired {a} {b}");
    }

    /// Interlace pairing (analog V): beyond half the line pitch one field
    /// lands on the other's rows (both fields the same row parity).
    #[test]
    fn interlace_pairing() {
        let par = |dec: &[(&str, f32)]| round_trip(System::NtscM, |_, _| FLESH, &[], dec, 12).2;
        let p = par(&[("sync_mode", 1.0)]);
        let n = p.len();
        assert!(p[n - 6..].windows(2).all(|q| q[0] != q[1]), "interlaced {p:?}");
        let p = par(&[("sync_mode", 1.0), ("il_pair", 80.0)]);
        let n = p.len();
        assert!(p[n - 6..].windows(2).all(|q| q[0] == q[1]), "paired {p:?}");
    }

    /// SECAM test feed: `pic` encoded with and without colour; the
    /// receiver gets the B&W signal plus `k` × the colour part (the FM
    /// carrier, porch and picture) plus white noise of `noise` V rms (fixed
    /// seed); `nosync`: the sync cut off (clipped at blanking). Returns the
    /// decoder and the last field snapshot (RGBA).
    fn secam_feed_x(pic: impl Fn(usize, usize) -> [u8; 3], k: f32, noise: f32, nosync: bool, dec: &[(&str, f32)], frames: usize) -> (Decoder, Vec<u8>) {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(System::SecamL);
        let (w, h) = (std.width, std.height);
        let px: Vec<u8> = (0..w * h).flat_map(|i| pic(i % w, i / w)).collect();
        let img = FieldImage::from_rgb8(w, h, &px);
        let (mut ec, mut eb) = (crate::encoder::Encoder::new(std.clone()), crate::encoder::Encoder::new(std.clone()));
        let pc = crate::encoder::encoder_params();
        let mut pb = crate::encoder::encoder_params();
        pb.set("color", 0.0);
        let mut d = Decoder::new(std.clone());
        let mut dp = decoder_params();
        for &(key, v) in dec {
            dp.set(key, v);
        }
        d.set_params(&dp);
        let (mut bc, mut bb) = (Block::new(), Block::new());
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut uni = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            ((seed >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        };
        let mut last = vec![0u8; w * h * 4];
        for _ in 0..frames {
            ec.encode_block([&img, &img], &mut bc, &pc);
            eb.encode_block([&img, &img], &mut bb, &pb);
            let mut v: Vec<f32> = bb.video.iter().zip(&bc.video).map(|(&b, &c)| b + k * (c - b)).collect();
            if noise > 0.0 {
                for x in v.iter_mut() {
                    let (u1, u2) = (uni(), uni());
                    *x += noise * ((-2.0 * u1.ln()).sqrt() * (2.0 * PI * u2).cos()) as f32;
                }
            }
            if nosync {
                v.iter_mut().for_each(|x| *x = x.max(0.0));
            }
            bb.video = v;
            d.feed_block(&bb);
            if let Some(f) = d.fields_out.drain(..).last() {
                last = f.0;
            }
        }
        (d, last)
    }

    fn secam_feed(pic: impl Fn(usize, usize) -> [u8; 3], k: f32, noise: f32, dec: &[(&str, f32)], frames: usize) -> (Decoder, Vec<u8>) {
        secam_feed_x(pic, k, noise, false, dec, frames)
    }

    /// Per row of the picture's middle: the mean (Y, U, V) (BT.601 from RGB).
    fn row_yuv(std: &Standard, f: &[u8]) -> Vec<[f64; 3]> {
        let (w, h) = (std.width, std.height);
        (40..h - 40)
            .map(|y| {
                let mut s = [0.0f64; 3];
                for x in 100..w - 100 {
                    let p = &f[(y * w + x) * 4..];
                    let (r, g, b) = (p[0] as f64 / 255.0, p[1] as f64 / 255.0, p[2] as f64 / 255.0);
                    let yy = 0.299 * r + 0.587 * g + 0.114 * b;
                    s[0] += yy;
                    s[1] += 0.492 * (b - yy);
                    s[2] += 0.877 * (r - yy);
                }
                s.map(|v| v / (w - 200) as f64)
            })
            .collect()
    }

    /// SECAM line ident in noise: the Db / Dr flip-flop (corrected by the
    /// ident averaged over many lines) keeps every line on its own carrier:
    /// a grey picture at 0.06 V noise has no row in a wrong colour (before
    /// v0.8.92, each line identified alone: 45 rows Db / Dr swapped,
    /// U +0.22 V +0.26).
    #[test]
    fn secam_ident_holds_in_noise() {
        let std = Standard::new(System::SecamL);
        for noise in [0.0, 0.06, 0.1] {
            let (d, f) = secam_feed(|_, _| [128, 128, 128], 1.0, noise, &[], 8);
            assert!(d.status.color_on, "noise {noise}: colour killed");
            let worst = row_yuv(&std, &f).iter().map(|p| p[1].hypot(p[2])).fold(0.0, f64::max);
            eprintln!("SECAM grey, noise {noise}: worst row chroma {worst:.4}");
            assert!(worst < 0.05, "noise {noise}: a row in colour ({worst})");
        }
        // a flip-flop knocked out of phase is put right within a few lines
        let (mut d, _) = secam_feed(|_, _| FLESH, 1.0, 0.0, &[], 4);
        let ok = centre(&std, &secam_feed(|_, _| FLESH, 1.0, 0.0, &[], 6).1);
        d.pal_sw = -d.pal_sw;
        let mut f = Vec::new();
        {
            // two more frames of the same signal
            use ntsc_base::stage::{Block, FieldImage};
            let (w, h) = (std.width, std.height);
            let px: Vec<u8> = (0..w * h).flat_map(|_| FLESH).collect();
            let img = FieldImage::from_rgb8(w, h, &px);
            let mut e = crate::encoder::Encoder::new(std.clone());
            let ep = crate::encoder::encoder_params();
            let mut b = Block::new();
            for _ in 0..2 {
                e.encode_block([&img, &img], &mut b, &ep);
                d.feed_block(&b);
                if let Some(x) = d.fields_out.drain(..).last() {
                    f = x.0;
                }
            }
        }
        let got = centre(&std, &f);
        assert!((0..3).all(|c| (got[c] - ok[c]).abs() < 3.0), "after a flip-flop error {got:?} vs {ok:?}");
    }

    /// SECAM killer: reads the synchronous ident, not porch peaks. A B&W
    /// programme with noise stays B&W (before v0.8.92: colour on, rows
    /// tinted at 0.03 V); a weak carrier keeps colour down to ≈ −20 dB
    /// (killer_thr 10 %; TDA9141: −23 dB) and is killed below.
    #[test]
    fn secam_killer_noise_and_level() {
        for noise in [0.0, 0.03, 0.07, 0.15] {
            let (d, _) = secam_feed(|_, _| [128, 128, 128], 0.0, noise, &[], 8);
            eprintln!("SECAM B&W noise {noise}: ident {} colour {}", d.status.burst_amp, d.status.color_on);
            assert!(!d.status.color_on, "B&W with noise {noise}: colour on");
        }
        let on = |k: f32| secam_feed(|_, _| FLESH, k, 0.0, &[], 6).0.status.color_on;
        for k in [1.0, 0.2, 0.12, 0.08, 0.05] {
            let d = secam_feed(|_, _| FLESH, k, 0.0, &[], 6).0;
            eprintln!("SECAM carrier ×{k}: ident {} colour {}", d.status.burst_amp, d.status.color_on);
        }
        assert!(on(1.0) && on(0.2), "colour killed on a −14 dB carrier");
        assert!(!on(0.05), "colour on with a −26 dB carrier");
        // the H out of lock (held off its hold-in range: no sync in
        // coincidence, burst_key 1): no ident, colour off
        let (d, _) = secam_feed(|_, _| FLESH, 1.0, 0.0, &[("sync_mode", 1.0), ("h_hold", 10.0), ("h_range", 0.5)], 6);
        assert!(!d.status.color_on && d.status.h_lock_ratio < 0.5, "H off lock ({}): colour on", d.status.h_lock_ratio);
    }

    /// SECAM chroma / luma timing: the transmitter's anti-bell and the
    /// receiver's bell leave ≈ 0.09 µs, which the luma delay matches: the
    /// 50 % points of Y, U (Db) and V (Dr) on colour steps within 0.1 µs
    /// (before v0.8.92: the encoder's pre-emphasis had no phase and the
    /// 1.19 µs compensation over-compensated: up to 0.5 µs early on bars).
    #[test]
    fn secam_chroma_luma_aligned() {
        let std = Standard::new(System::SecamL);
        let w = std.width;
        let cross = |s: &[f64]| -> f64 {
            let (lo, hi) = (w / 2 - 40, w / 2 + 40);
            let l = s[lo - 60..lo].iter().sum::<f64>() / 60.0;
            let r = s[hi..hi + 60].iter().sum::<f64>() / 60.0;
            let m = 0.5 * (l + r);
            (lo..hi).find(|&i| (s[i] - m) * (s[i + 1] - m) <= 0.0 && s[i] != s[i + 1]).map(|i| i as f64 + (m - s[i]) / (s[i + 1] - s[i])).unwrap()
        };
        for (a, b, comp) in [([90u8, 90, 90], [150u8, 130, 190], 1), ([90, 90, 90], [190, 130, 130], 2), ([60, 120, 60], [200, 90, 220], 1)] {
            let f = secam_feed(|x, _| if x < w / 2 { a } else { b }, 1.0, 0.0, &[], 6).1;
            let col = |c: usize| -> Vec<f64> {
                let (w, h) = (std.width, std.height);
                (0..w)
                    .map(|x| {
                        (h / 4..3 * h / 4)
                            .map(|y| {
                                let p = &f[(y * w + x) * 4..];
                                let (r, g, b) = (p[0] as f64 / 255.0, p[1] as f64 / 255.0, p[2] as f64 / 255.0);
                                let yy = 0.299 * r + 0.587 * g + 0.114 * b;
                                [yy, 0.492 * (b - yy), 0.877 * (r - yy)][c]
                            })
                            .sum::<f64>()
                    })
                    .collect()
            };
            let (y, c) = (cross(&col(0)), cross(&col(comp)));
            let dt = (c - y) / std.pix_rate * 1e6;
            eprintln!("SECAM step {a:?} -> {b:?}: {} − Y {dt:+.3} µs", ["", "U", "V"][comp]);
            assert!(dt.abs() < 0.1, "chroma {dt} µs from luma");
        }
        // the anti-bell (BT.470) and the bell (Q 16, 268 kHz wide) as
        // specified over the FM swing (within 6 %, bilinear warping
        // corrected), unity at 4.286 MHz
        let (g, b) = (ntsc_base::dsp::Biquad::secam_antibell(4.286e6, std.fs), ntsc_base::dsp::Biquad::secam_bell(4.286e6, 16.0, std.fs));
        for f in [3.9e6, 4.25e6, 4.286e6, 4.40625e6, 4.756e6] {
            let ff: f64 = f / 4.286e6 - 4.286e6 / f;
            let want = ((1.0 + (16.0 * ff).powi(2)) / (1.0 + (1.26 * ff).powi(2))).sqrt();
            let (gm, bm) = (g.mag(f, std.fs), b.mag(f, std.fs));
            eprintln!("{f}: anti-bell {gm:.3} (want {want:.3}), bell {bm:.4} (want {:.4})", 1.0 / (1.0 + (16.0 * ff).powi(2)).sqrt());
            assert!((gm / want - 1.0).abs() < 0.06 && (bm * (1.0 + (16.0 * ff).powi(2)).sqrt() - 1.0).abs() < 0.06);
        }
    }

    /// SECAM luma settings act as on NTSC / PAL: no trap leaves the FM
    /// carrier in the luma, the ceramic trap some of it (shallower: more),
    /// the notch the least; the roll-off softens the no-trap set's dots;
    /// the luma delay error moves the luma; a comb choice falls back to the
    /// notch and the status says why (before v0.8.92 all ignored).
    #[test]
    fn secam_luma_settings_act() {
        let std = Standard::new(System::SecamL);
        let sd = |dec: &[(&str, f32)]| {
            let f = secam_feed(|_, _| [0, 191, 191], 1.0, 0.0, dec, 4).1;
            let (w, h) = (std.width, std.height);
            let mut s = 0.0;
            for y in h / 4..3 * h / 4 {
                let v: Vec<f64> = (w / 4..3 * w / 4).map(|x| { let p = &f[(y * w + x) * 4..]; 0.299 * p[0] as f64 + 0.587 * p[1] as f64 + 0.114 * p[2] as f64 }).collect();
                let m = v.iter().sum::<f64>() / v.len() as f64;
                s += (v.iter().map(|q| (q - m).powi(2)).sum::<f64>() / v.len() as f64).sqrt();
            }
            s / (h / 2) as f64
        };
        let (notch, none, trap, shallow, flat) =
            (sd(&[]), sd(&[("yc", 2.0)]), sd(&[("yc", 3.0)]), sd(&[("yc", 3.0), ("trap_depth", 6.0)]), sd(&[("yc", 2.0), ("y_roll", 0.0)]));
        eprintln!("SECAM cyan luma sd: notch {notch:.2} ceramic {trap:.2} shallow {shallow:.2} none {none:.2} none, flat {flat:.2}");
        assert!(notch < trap && trap < shallow && shallow < flat && none < flat && notch < none);
        // luma delay: the luma edge moves by y_delay
        let edge = |ns: f32| {
            let f = secam_feed(|x, _| if x < std.width / 2 { [0, 0, 0] } else { [255, 255, 255] }, 1.0, 0.0, &[("y_delay", ns)], 4).1;
            let y = std.height / 2;
            (0..std.width).find(|&x| f[(y * std.width + x) * 4 + 1] > 128).unwrap() as f64
        };
        let dx = (edge(500.0) - edge(0.0)) / std.pix_rate * 1e9;
        assert!((dx - 500.0).abs() < 100.0, "luma moved {dx} ns");
        let (d, _) = secam_feed(|_, _| FLESH, 1.0, 0.0, &[("yc", 1.0)], 2);
        assert!(d.status.yc_fallback && d.status.yc_note().unwrap().contains("SECAM"));
    }

    /// `round_trip` with the composite changed before the decoder each
    /// frame (`f(frame, samples)`: noise, a DC offset).
    fn trip_with(
        sys: System,
        pic: impl Fn(usize, usize) -> [u8; 3],
        dec: &[(&str, f32)],
        frames: usize,
        mut f: impl FnMut(usize, &mut [f32]),
    ) -> (Decoder, Vec<u8>) {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(sys);
        let mut e = crate::encoder::Encoder::new(std.clone());
        let mut d = Decoder::new(std.clone());
        let ep = crate::encoder::encoder_params();
        let mut dp = decoder_params();
        for &(k, v) in dec {
            dp.set(k, v);
        }
        d.set_params(&dp);
        let (w, h) = (std.width, std.height);
        let px: Vec<u8> = (0..w * h).flat_map(|i| pic(i % w, i / w)).collect();
        let img = FieldImage::from_rgb8(w, h, &px);
        let mut block = Block::new();
        let mut last = Vec::new();
        for k in 0..frames {
            e.encode_block([&img, &img], &mut block, &ep);
            f(k, &mut block.video);
            d.feed_block(&block);
            if let Some(o) = d.fields_out.drain(..).last() {
                last = o.0;
            }
        }
        (d, last)
    }

    /// SD of the row means (G) of the frame's centre, less a 31-row
    /// moving average (the horizontal streaks of a clamp that follows the
    /// noise of each line's porch).
    fn streak_sd(std: &Standard, f: &[u8]) -> f64 {
        let (w, h) = (std.width, std.height);
        let rows: Vec<f64> = (h / 8..7 * h / 8).map(|y| (w / 8..7 * w / 8).map(|x| f[(y * w + x) * 4 + 1] as f64).sum::<f64>() / (6 * w / 8) as f64).collect();
        let n = rows.len();
        let d: Vec<f64> = (15..n - 15).map(|i| rows[i] - rows[i - 15..=i + 15].iter().sum::<f64>() / 31.0).collect();
        let m = d.iter().sum::<f64>() / d.len() as f64;
        (d.iter().map(|v| (v - m).powi(2)).sum::<f64>() / d.len() as f64).sqrt()
    }

    /// Item 23: the back-porch / sync-tip clamp has memory — in noise a
    /// line's own porch no longer shifts the whole line (streaks well under
    /// a hard clamp's at the default 3 lines; slower still with the
    /// noise-adaptive clamp), and a DC step is still followed within a
    /// few lines (the picture right again in the next frame) — by the
    /// noise-adaptive clamp at its noise-set (slow) time constant in noise
    /// (US4516042: the transient detector does not speed it up).
    #[test]
    fn clamp_memory_removes_noise_streaks() {
        let std = Standard::new(System::NtscM);
        let noisy = |dec: &[(&str, f32)]| {
            let mut rng = Rng(0x0123_4567_89AB_CDEF);
            let (_, f) = trip_with(System::NtscM, |_, _| [128; 3], dec, 6, |_, v| {
                for s in v.iter_mut() {
                    *s += 0.05 * rng.gauss();
                }
            });
            streak_sd(&std, &f)
        };
        let (hard, def, adapt) = (noisy(&[("clamp_tau", 0.3)]), noisy(&[]), noisy(&[("clamp_nf", 1.0)]));
        let (tip_hard, tip) = (noisy(&[("clamp", 1.0), ("clamp_tau", 0.3)]), noisy(&[("clamp", 1.0)]));
        eprintln!("streak sd: hard {hard:.2} default {def:.2} adaptive {adapt:.2}; sync tip hard {tip_hard:.2} default {tip:.2}");
        // (3 lines: a = 0.28, the line noise × √(a / (2 − a)) ≈ 0.4, plus
        // the pixels' own noise in the row means)
        assert!(def < 0.7 * hard && adapt < 0.7 * def && tip < 0.75 * tip_hard, "{hard} {def} {adapt} {tip_hard} {tip}");
        // a DC step of +0.1 V (from 30 % into frame 4 on): the fixed clamp
        // follows it within a few lines (20 → 90 %: 2.1 τ = 6 lines), in
        // noise as without; the adaptive one within a few lines without
        // noise, and at its noise-set constant in 0.02 V noise (0.02 V is
        // 28 % of its full-slow reference, 25 % of sync: τ = 3 + 97 × 0.28
        // ≈ 30 lines, 20 → 90 % in ~63). (Before v0.8.93 the adaptive clamp
        // switched to its fast constant on a step: 14 lines here, but a
        // single noisy line threw it as far — findings item 10.)
        for (dec, noise, n_min, n_max) in [
            (&[][..], 0.02f32, 2usize, 10usize),
            (&[("clamp_nf", 1.0)][..], 0.002, 2, 16),
            (&[("clamp_nf", 1.0)][..], 0.02, 40, 85),
        ] {
            use ntsc_base::stage::{Block, FieldImage};
            let mut e = crate::encoder::Encoder::new(std.clone());
            let mut d = Decoder::new(std.clone());
            let ep = crate::encoder::encoder_params();
            let mut dp = decoder_params();
            for &(k, v) in dec {
                dp.set(k, v);
            }
            d.set_params(&dp);
            let img = FieldImage::from_rgb8(std.width, std.height, &vec![128u8; std.width * std.height * 3]);
            let mut block = Block::new();
            let mut rng = Rng(7);
            let mut found = None;
            for k in 0..7 {
                e.encode_block([&img, &img], &mut block, &ep);
                let n = block.video.len();
                for (i, s) in block.video.iter_mut().enumerate() {
                    let on = k > 4 || (k == 4 && i * 10 >= n * 3);
                    *s += if on { 0.1 } else { 0.0 } + noise * rng.gauss();
                }
                d.feed_block(&block);
                d.fields_out.clear();
                // (the field's picture lines: in the vertical interval the
                // porch window falls on broad pulses and pulls the clamp —
                // it recovers before the picture, as a real keyed clamp)
                let lv: Vec<f32> = d.clamps.iter().skip(30).map(|c| c.1[0]).collect();
                if let (Some(i0), Some(i1)) = (lv.iter().position(|&v| v > 0.02), lv.iter().position(|&v| v > 0.09)) {
                    found = Some(i1 - i0);
                    break;
                }
            }
            let n = found.expect("step not seen");
            eprintln!("{dec:?} noise {noise}: 20 % -> 90 % of the step in {n} lines");
            assert!((n_min..=n_max).contains(&n), "{dec:?} noise {noise}: 20 % -> 90 % of the step in {n} lines");
        }
    }

    /// Findings pass 2, item 10: the noise-adaptive clamp (US4516042) is
    /// not thrown by one line far off (an impulse on one porch): its
    /// transient detector only keeps that line out of the noise
    /// measurement, the clamp moves at its noise-set time constant (before
    /// v0.8.93 the "step" switched it to the fast one: it jumped toward
    /// the outlier, then recovered at the slow one).
    #[test]
    fn adaptive_clamp_is_not_thrown_by_one_line() {
        let std = Standard::new(System::NtscM);
        let (spl, lead) = (std.spl, std.lead);
        let (j0, j1) = (lead + (4.9e-6 * std.fs) as usize, spl - (1.0e-6 * std.fs) as usize);
        let worst = |dec: &[(&str, f32)]| {
            let mut rng = Rng(11);
            let (d, _) = trip_with(System::NtscM, |_, _| [128; 3], dec, 6, |_, v| {
                for (i, s) in v.iter_mut().enumerate() {
                    // +0.3 V from the back porch on, on every 37th line
                    let j = i % spl;
                    *s += 0.02 * rng.gauss() + if (i / spl) % 37 == 20 && (j0..j1).contains(&j) { 0.3 } else { 0.0 };
                }
            });
            let lv: Vec<f32> = d.clamps.iter().skip(30).map(|c| c.1[0]).collect();
            let mut s = lv.clone();
            s.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let med = s[s.len() / 2];
            lv.iter().map(|v| (v - med).abs()).fold(0.0f32, f32::max)
        };
        let (fixed, adapt) = (worst(&[]), worst(&[("clamp_nf", 1.0)]));
        eprintln!("largest clamp excursion: fixed {fixed:.4} adaptive {adapt:.4} V");
        assert!(fixed > 0.06 && adapt < 0.025, "largest clamp excursion: fixed {fixed} adaptive {adapt}");
    }

    /// Findings pass 2, items 11, 12: with the sync AGC the sync-tip clamp
    /// keeps black at any input gain (the clamp sits the nominal sync depth
    /// ÷ the AGC gain above the tip; before v0.8.93 the nominal depth at
    /// the wire: ×0.5 crushed the lower half of a grey scale, ×2 lifted
    /// black 55 codes); and the AGC is a filter over many lines, each line
    /// decoded with its own gain: end-of-field back-porch pulses on 3
    /// lines move the picture ~1 % (before: the block end's gain for the
    /// whole block, −18 %), a gain step is followed along `agc_tau`.
    #[test]
    fn sync_agc_keeps_black_and_moves_gradually() {
        let std = Standard::new(System::NtscM);
        let agc = [("video_agc", 1.0), ("clamp", 1.0)];
        let grey = |g: f32| centre(&std, &trip_with(System::NtscM, |_, _| [60; 3], &agc, 6, |_, v| v.iter_mut().for_each(|s| *s *= g)).1)[1];
        let r = grey(1.0);
        for g in [0.5f32, 1.5, 2.0] {
            let v = grey(g);
            assert!((v - r).abs() < 2.0, "sync-tip clamp + AGC, gain {g}: {v} vs {r}");
        }
        let lvl = |enc: &[(&str, f32)]| centre(&std, &round_trip(System::NtscM, |_, _| [128; 3], enc, &[("video_agc", 1.0)], 8).1)[1];
        let (plain, bpp) = (lvl(&[]), lvl(&[("cp_mode", 1.0), ("cp_bpp", 1.0)]));
        assert!((plain - bpp).abs() < 0.03 * plain, "back-porch pulses: {plain} -> {bpp}");
        // ×1.25 from 30 % into frame 3: the gain after 20 lines has moved
        // ~3 % (10 ms ≈ 157 lines), after 300 lines most of the way to 0.8
        // (fed 10 lines at a time, the detector read after each)
        use ntsc_base::stage::{Block, FieldImage};
        let mut e = crate::encoder::Encoder::new(std.clone());
        let mut d = Decoder::new(std.clone());
        let mut dp = decoder_params();
        dp.set("video_agc", 1.0);
        d.set_params(&dp);
        let img = FieldImage::from_rgb8(std.width, std.height, &vec![128u8; std.width * std.height * 3]);
        let ep = crate::encoder::encoder_params();
        let mut block = Block::new();
        let spf = std.samples_per_frame();
        let step = 3 * spf + 3 * spf / 10;
        let mut gains: Vec<(usize, f32)> = Vec::new();
        for k in 0..4 {
            e.encode_block([&img, &img], &mut block, &ep);
            for (i, s) in block.video.iter_mut().enumerate() {
                if k * spf + i >= step {
                    *s *= 1.25;
                }
            }
            for (j, c) in block.video.chunks(10 * std.spl).enumerate() {
                d.feed(c);
                gains.push((k * spf + j * 10 * std.spl + c.len(), d.agc()));
            }
            d.fields_out.clear();
        }
        let g_at = |lines: usize| gains.iter().find(|g| g.0 >= step + lines * std.spl).map_or(0.0, |g| g.1);
        let g0 = gains.iter().rev().find(|g| g.0 < step).map_or(0.0, |g| g.1);
        let (g20, g300) = (g_at(20), g_at(300));
        eprintln!("AGC gain: before {g0:.3}, 20 lines after {g20:.3}, 300 after {g300:.3}");
        assert!((g0 - 1.0).abs() < 0.02 && g20 > 0.95 && g300 < 0.86, "AGC gain: {g0} {g20} {g300}");
    }

    /// Findings pass 2, item 23: the sync-tip clamp is self-keyed (a peak
    /// clamp on the most negative excursion) — a torn picture, line rate
    /// 7 % off (out of the H hold range), keeps its black level (before
    /// v0.8.93: keyed 0.6–2 µs after the timebase's 0H, the window slid
    /// over the picture and the screen went black).
    #[test]
    fn sync_tip_clamp_holds_without_h_lock() {
        let std = Standard::new(System::NtscM);
        let mean = |r: f64| {
            let (_, f, sts) = stretched_run(System::NtscM, |_, _| [180; 3], r, &[("sync_mode", 1.0), ("clamp", 1.0)], 6);
            (centre(&std, f.last().unwrap())[1], sts.last().unwrap().h_lock_ratio)
        };
        let ((locked, h1), (torn, h2)) = (mean(1.0), mean(1.0 / 0.93));
        eprintln!("sync-tip clamp: locked {locked:.1} (h {h1:.2}), torn {torn:.1} (h {h2:.2})");
        // (torn, the signal's blanking and sync intervals cross the picture
        // as black bars: ~40 % of the centre here, H and V; before v0.8.93
        // the torn centre was 0)
        assert!(torn > 0.45 * locked, "sync-tip clamp: locked {locked}, torn {torn}");
    }

    /// Findings pass 2, items 35, 36: the back-porch clamp's gate is in the
    /// burst key (2.5 µs over the burst, whole subcarrier cycles: the
    /// burst averages out): NTSC and PAL porch readings are about equally
    /// noisy (before v0.8.93 0.8 µs after the NTSC burst vs 1.55 µs on
    /// PAL — NTSC's streaks ~1.6× PAL's at a hard clamp; now ~1.25); and the default
    /// 3-line clamp rejects 60 Hz hum by ~23 dB (5 lines: ~18 dB).
    #[test]
    fn clamp_gate_spans_the_burst_and_rejects_hum() {
        let noisy = |sys: System| {
            let std = Standard::new(sys);
            let mut rng = Rng(5);
            streak_sd(&std, &trip_with(sys, |_, _| [128; 3], &[("clamp_tau", 0.3)], 5, |_, v| v.iter_mut().for_each(|s| *s += 0.03 * rng.gauss())).1)
        };
        let (n, p) = (noisy(System::NtscM), noisy(System::PalBG));
        eprintln!("hard clamp streak sd: NTSC {n:.2} PAL {p:.2}");
        // (2.5 µs on both: NTSC's 4fsc has fewer samples in it, √(48 / 36);
        // before ~1.6)
        assert!(n < 1.4 * p, "hard clamp streak sd: NTSC {n} PAL {p}");
        let std = Standard::new(System::NtscM);
        let hum = |dec: &[(&str, f32)]| {
            let mut k0 = 0usize;
            let f = trip_with(System::NtscM, |_, _| [128; 3], dec, 5, |_, v| {
                for (i, s) in v.iter_mut().enumerate() {
                    *s += 0.1 * (2.0 * PI * 60.0 * (k0 + i) as f64 / std.fs).sin() as f32;
                }
                k0 += v.len();
            })
            .1;
            let (w, h) = (std.width, std.height);
            let rows: Vec<f64> = (h / 8..7 * h / 8).map(|y| (w / 4..3 * w / 4).map(|x| f[(y * w + x) * 4 + 1] as f64).sum::<f64>() / (w / 2) as f64).collect();
            rows.iter().cloned().fold(f64::MIN, f64::max) - rows.iter().cloned().fold(f64::MAX, f64::min)
        };
        let (h3, h5) = (hum(&[]), hum(&[("clamp_tau", 5.0)]));
        eprintln!("60 Hz hum 0.2 V p-p left on the picture: default {h3:.1}, 5 lines {h5:.1} codes p-p");
        assert!(h3 < 0.75 * h5 && h3 < 7.0, "hum p-p: default {h3}, 5 lines {h5}");
    }

    /// Findings pass 2, item 33: sharpness acts on component Y (sets with
    /// YPbPr inputs switch them onto the YUV path ahead of the picture
    /// improvement) but not on RGB (inserted after it, in the RGB
    /// processor); the luma delay acts on neither (no chroma filter to
    /// match).
    #[test]
    fn peaking_on_component_not_rgb() {
        let pic = |x: usize, _: usize| if (x / 8) % 2 == 0 { [40u8; 3] } else { [200; 3] };
        for (outputs, input, acts) in [(2.0, 2.0, true), (3.0, 3.0, false)] {
            let run = |dec: &[(&str, f32)]| {
                let mut d = vec![("input", input)];
                d.extend_from_slice(dec);
                round_trip(System::NtscM, pic, &[("outputs", outputs)], &d, 4).1
            };
            let a = run(&[]);
            let diff = |b: &[u8]| a.iter().zip(b).map(|(&x, &y)| (x as f64 - y as f64).abs()).sum::<f64>() / a.len() as f64;
            let (pk, yd) = (diff(&run(&[("peaking", 2.0)])), diff(&run(&[("y_delay", 500.0)])));
            assert!((pk > 1.0) == acts && yd < 0.01, "input {input}: peaking changes {pk}, y_delay {yd}");
        }
    }

    /// Findings pass 2, item 37: the AC coupling starts charged to the
    /// signal's average over a whole field, V sync included: the second
    /// frame shows what the steady state does (before v0.8.93 the timebase
    /// lines' means alone, without the broad pulses: ~2 codes dark,
    /// settling over `ac_tau`).
    #[test]
    fn ac_coupling_starts_charged() {
        let std = Standard::new(System::NtscM);
        let lv = |n: usize, tau: f32| centre(&std, &round_trip(System::NtscM, |_, _| [128; 3], &[], &[("clamp", 2.0), ("ac_tau", tau)], n).1)[1];
        let (start, steady) = (lv(2, 3000.0), lv(30, 100.0));
        assert!((start - steady).abs() < 0.6, "AC coupling: frame 2 {start} vs steady {steady}");
    }

    /// Item 8: "None (AC coupled)" blocks a static DC offset (before: 0 V
    /// was an absolute reference, +0.1 V lifted the picture ~38 codes)
    /// and floats with the picture's average: a black field greyer, a
    /// white one darker than with a clamp.
    #[test]
    fn ac_coupled_input_blocks_dc_and_floats_with_apl() {
        let std = Standard::new(System::NtscM);
        let ac = [("clamp", 2.0)];
        let grey = |dc: f32| centre(&std, &trip_with(System::NtscM, |_, _| [128; 3], &ac, 10, |_, v| v.iter_mut().for_each(|s| *s += dc)).1)[1];
        let (g0, g1) = (grey(0.0), grey(0.1));
        assert!((g0 - g1).abs() < 1.5, "AC coupled: DC 0 -> {g0}, +0.1 V -> {g1}");
        let field = |pic: u8, dec: &[(&str, f32)]| centre(&std, &round_trip(System::NtscM, |_, _| [pic; 3], &[], dec, 10).1)[1];
        let (blk, blk_ac) = (field(0, &[]), field(0, &ac));
        let (wht, wht_ac) = (field(255, &[]), field(255, &ac));
        assert!(blk_ac > blk + 30.0 && wht_ac < wht - 30.0, "black {blk} -> {blk_ac}, white {wht} -> {wht_ac}");
    }

    /// Item 12: at 0 % DC transmission every flat field shows at the
    /// no-shift level `dc_ref` (before: the vertical-blanking gap gave the
    /// first line after it its whole weight and the blanked edge pixels
    /// counted: ~9 % of the DC passed, black / 50 % / 90 % 106 / 118 / 129).
    #[test]
    fn zero_dc_transmission_shows_every_flat_field_at_dc_ref() {
        let std = Standard::new(System::NtscM);
        let dec = [("dc_ratio", 0.0), ("dc_tau", 10.0)];
        let lv: Vec<f64> = [0u8, 128, 230].iter().map(|&p| centre(&std, &round_trip(System::NtscM, |_, _| [p; 3], &[], &dec, 12).1)[1]).collect();
        // the dc_ref level (40 %) on the screen, as a 40 % field shows it
        let r = centre(&std, &round_trip(System::NtscM, |_, _| [102; 3], &[], &[], 12).1)[1];
        for v in &lv {
            assert!((v - r).abs() < 2.0, "{lv:?} vs dc_ref {r}");
        }
    }

    /// Item 11: the ABL loop measures the beam current it leaves — at
    /// abl_bright = 1 (all of it a brightness reduction) the filtered
    /// current equals the drive on the screen (before: the brightness
    /// reduction ×(1 − yg) = 0 left the loop open).
    #[test]
    fn abl_measures_its_own_reduction() {
        let std = Standard::new(System::NtscM);
        for ab in [0.0f32, 0.3, 1.0] {
            let (d, f, _) = round_trip(System::NtscM, |_, _| [255; 3], &[], &[("abl", 1.0), ("abl_bright", ab)], 15);
            let shown = centre(&std, &f)[1] / 255.0;
            let s = d.trk.abl_s;
            assert!((s - shown).abs() < 0.03, "abl_bright {ab}: beam {s:.3} vs shown {shown:.3}");
        }
    }

    /// Item 13: the sync-tip clamp on component / RGB uses the −300 mV
    /// sync of those interfaces (before: the composite −286 mV of 525 —
    /// black ~5 codes high, G only on RGB).
    #[test]
    fn sync_tip_clamp_on_component_and_rgb() {
        let std = Standard::new(System::NtscM);
        for (outputs, input) in [(2.0, 2.0), (3.0, 3.0)] {
            let run = |clamp: f32| centre(&std, &round_trip(System::NtscM, |_, _| [16; 3], &[("outputs", outputs)], &[("input", input), ("clamp", clamp)], 8).1);
            let (bp, st) = (run(0.0), run(1.0));
            for c in 0..3 {
                assert!((bp[c] - st[c]).abs() < 1.0, "input {input}: porch {bp:?} vs sync tip {st:?}");
            }
        }
    }

    /// Item 10: the peaking is a band boost centred on "Peaking centre"
    /// (delay-line aperture corrector: 1 + k at f0, flat at DC and again
    /// at 2 f0), not a flat high-frequency shelf.
    #[test]
    fn peaking_is_a_band_boost() {
        for (sys, f0) in [(System::NtscM, 2.5e6), (System::NtscM, 1.0e6), (System::PalBG, 3.0e6), (System::PalBG, 4.0e6)] {
            let fs = Standard::new(sys).fs;
            let d = peaking_detail(f0, fs);
            let m = (d.len() / 2) as f64;
            let at = |f: f64| d.iter().enumerate().map(|(i, &h)| h as f64 * (2.0 * PI * f / fs * (i as f64 - m)).cos()).sum::<f64>();
            assert!(at(0.0).abs() < 1e-4, "DC {}", at(0.0));
            assert!((at(f0) - 1.0).abs() < 0.05, "{f0}: centre {}", at(f0));
            assert!((at(0.5 * f0) - 0.5).abs() < 0.05, "{f0}: half {}", at(0.5 * f0));
            if 2.0 * f0 < 0.5 * fs {
                assert!(at(2.0 * f0).abs() < 0.05, "{f0}: 2 f0 {}", at(2.0 * f0));
            }
            // the comb's repeat at 3 f0 mostly removed
            if 3.0 * f0 < 0.5 * fs {
                assert!(at(3.0 * f0).abs() < 0.15, "{f0}: 3 f0 {}", at(3.0 * f0));
            }
        }
    }

    /// Item 26: the resampling 13.5 MHz pixels → sample grid (encoder) and
    /// back (receiver) is band-limited: a 4 MHz luma detail arrives as
    /// strong as a 0.5 MHz one through S-Video (before: −2.3 dB, linear
    /// interpolation's sinc² twice).
    #[test]
    fn luma_resampling_is_flat_to_5_mhz() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let (w, h) = (std.width, std.height);
            let amp = |mhz: f64| {
                let k = 2.0 * PI * mhz / 13.5;
                let (_, f, _) = round_trip(
                    sys,
                    |x, _| [(128.0 + 70.0 * (k * x as f64).sin()).round() as u8; 3],
                    &[("outputs", 1.0), ("luma_bw", 8.0)],
                    &[("input", 1.0)],
                    4,
                );
                // least-squares sine / cosine fit over the middle of a row
                let (mut ss, mut sc, mut cc, mut ys, mut yc) = (0.0, 0.0, 0.0, 0.0, 0.0);
                for x in w / 4..3 * w / 4 {
                    let v = f[((h / 2) * w + x) * 4 + 1] as f64 - 128.0;
                    let (s, c) = (k * x as f64).sin_cos();
                    ss += s * s;
                    sc += s * c;
                    cc += c * c;
                    ys += v * s;
                    yc += v * c;
                }
                let det = ss * cc - sc * sc;
                let (a, b) = ((ys * cc - yc * sc) / det, (yc * ss - ys * sc) / det);
                a.hypot(b)
            };
            let db = 20.0 * (amp(4.0) / amp(0.5)).log10();
            assert!(db.abs() < 0.6, "{sys:?}: 4 MHz {db:.2} dB");
        }
    }

    /// Screen pictures (RGBA, parity, APL, row ages) through a TV screen receiver with
    /// `dec` settings, by time or one per set field, and how many came
    /// after each frame. The picture: stripes moving 3 rows down and 7
    /// pixels across per field (`moving`), or a still checkerboard.
    fn screen_run(sys: System, dec: &[(&str, f32)], by_time: bool, frames: usize, moving: bool) -> (Vec<usize>, Vec<ScreenPic>) {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(sys);
        let mut e = crate::encoder::Encoder::new(std.clone());
        let ep = crate::encoder::encoder_params();
        let mut d = Decoder::new(std.clone());
        let mut dp = decoder_params();
        for &(k, v) in dec {
            dp.set(k, v);
        }
        d.set_params(&dp);
        d.screen = true;
        d.by_time = by_time;
        let (w, h) = (std.width, std.height);
        let img = |n: usize| {
            let px: Vec<u8> = (0..w * h)
                .flat_map(|i| {
                    let (x, y) = (i % w, i / w);
                    let on = if moving { (y + 3 * n) % 60 < 20 || (x + 7 * n) % 90 < 30 } else { (x / 40 + y / 40) % 2 == 0 };
                    if on { [230, 200, 40] } else { [30, 60, 120] }
                })
                .collect();
            FieldImage::from_rgb8(w, h, &px)
        };
        let mut block = Block::new();
        let (mut per, mut out) = (Vec::new(), Vec::new());
        for f in 0..frames {
            let (a, b) = if moving { (img(2 * f), img(2 * f + 1)) } else { (img(0), img(0)) };
            e.encode_block([&a, &b], &mut block, &ep);
            d.feed(&block.video.clone());
            per.push(d.fields_out.len());
            out.extend(d.fields_out.drain(..));
        }
        (per, out)
    }

    /// v0.8.97 row ages (for the beam-scan display). Locked (by time): the
    /// newest field's rows were drawn top to bottom within the last field
    /// period (ages falling from ~0.9 to ~0.03 field periods: the instant
    /// is 4 lines into the next field), the other rows a field earlier
    /// (≥ 1). Rolling (V hold off): the newest rows are a band that moves
    /// from picture to picture — the beam is wherever the set's V has it.
    #[test]
    fn screen_row_ages() {
        for sys in [System::NtscM, System::PalBG] {
            let h = Standard::new(sys).height;
            let (per, pics) = screen_run(sys, &[], true, 12, true);
            let k0: usize = per[..4].iter().sum();
            for (i, (_, par, _, age)) in pics[k0..].iter().enumerate() {
                assert_eq!(age.len(), h, "{sys:?}: picture {i} has no row ages");
                let own: Vec<f32> = (*par as usize..h).step_by(2).map(|r| age[r]).collect();
                assert!(own.windows(2).all(|w| w[1] < w[0]), "{sys:?}: picture {i}: own rows not drawn top to bottom");
                assert!(own[0] < 1.0 && own[0] > 0.8 && *own.last().unwrap() < 0.1, "{sys:?}: picture {i}: ages {} … {}", own[0], own.last().unwrap());
                assert!((1 - *par as usize..h).step_by(2).all(|r| age[r] >= 1.0), "{sys:?}: picture {i}: the other field's rows are not older");
            }
        }
        // rolling: where the newest row is moves on every picture
        let dec = [("sync_mode", 1.0), ("v_hold", 30.0)];
        let (per, pics) = screen_run(System::NtscM, &dec, true, 30, false);
        let k0: usize = per[..4].iter().sum();
        let newest: Vec<usize> = pics[k0..].iter().map(|p| (0..p.3.len()).min_by(|&a, &b| p.3[a].total_cmp(&p.3[b])).unwrap()).collect();
        eprintln!("rolling: newest row per picture {newest:?}");
        // (the beam in the set's vertical interval: its last row, 477–479,
        // is the newest; an old pass leaving the window can be newer than
        // the beam's last line — the same row two pictures running —;
        // otherwise it moves on with the roll: one per picture locked)
        let mut d: Vec<usize> = newest.iter().copied().filter(|&r| r < 470).collect();
        let n = d.len();
        d.sort_unstable();
        d.dedup();
        assert!(n >= newest.len() / 2 && d.len() >= newest.len() / 3, "rolling: the newest row does not move: {newest:?}");
    }

    /// v0.8.96 screen pictures by time: with the set's V locked (digital
    /// and analog sync, with and without lines between rows, 525 and 625
    /// lines) they are exactly the pictures of one per set field — the same
    /// rows, weights and parity.
    #[test]
    fn screen_by_time_locked_is_per_field() {
        for sys in [System::NtscM, System::PalBG] {
            for dec in [&[][..], &[("sync_mode", 1.0)][..], &[("sync_mode", 1.0), ("sub_line", 0.0)][..]] {
                let (_, a) = screen_run(sys, dec, false, 12, true);
                let (_, b) = screen_run(sys, dec, true, 12, true);
                assert!(a.len() >= 20, "{sys:?} {dec:?}: {} pictures", a.len());
                assert_eq!(a.len(), b.len(), "{sys:?} {dec:?}: picture count");
                for (i, (x, y)) in a.iter().zip(&b).enumerate() {
                    assert_eq!(x.1, y.1, "{sys:?} {dec:?}: parity of picture {i}");
                    let n = x.0.iter().zip(&y.0).filter(|(p, q)| p != q).count();
                    assert_eq!(n, 0, "{sys:?} {dec:?}: picture {i} differs in {n} bytes");
                }
            }
        }
    }

    /// A V oscillator off the signal's field rate (analog, held far slower
    /// / faster: rolling): by time, the screen gives exactly 2 pictures per
    /// frame of signal, each different from the one before (a still
    /// picture: the roll moves on every one); one per set field, the count
    /// follows the set's V instead (the display then repeats / drops).
    #[test]
    fn screen_by_time_off_rate_v() {
        for (sys, hold) in [(System::NtscM, 30.0), (System::NtscM, -10.0), (System::PalBG, 30.0)] {
            let dec = [("sync_mode", 1.0), ("v_hold", hold)];
            let (per, pics) = screen_run(sys, &dec, true, 40, false);
            let (per_f, _) = screen_run(sys, &dec, false, 40, false);
            // (after start-up: frames 4…39)
            let n: usize = per[4..].iter().sum();
            let nf: usize = per_f[4..].iter().sum();
            assert!((n as i64 - 72).abs() <= 1, "{sys:?} hold {hold}: {n} pictures by time in 36 frames ({per:?})");
            assert!((nf as i64 - 72).abs() >= 4, "{sys:?} hold {hold}: the set's V is not off-rate ({nf} fields in 36 frames)");
            let k0: usize = per[..4].iter().sum();
            let same = pics[k0..].windows(2).filter(|p| p[0].0 == p[1].0).count();
            assert_eq!(same, 0, "{sys:?} hold {hold}: {same} pictures the same as the one before");
        }
    }

    /// v0.8.98 P3·1: noise that splits the broad V pulses into H-wide
    /// pieces (here: short spikes every 6 µs through each broad pulse, with
    /// white noise of half the sync amplitude) does not key the separator's
    /// levels (no keying through the vertical sync): the stored sync
    /// amplitude after each V interval stays above 65 % (before: down to
    /// 40–50 %), locked, both sync modes. Before, every field's pieces
    /// keyed the sync tip as black — the stored black level and amplitude
    /// ran down until the sync was lost for good (in 525-line
    /// white noise of 0.6–0.8 × the sync amplitude, RF 17.5–19 dB: a dead
    /// zone between noise that did and did not widen the filter).
    #[test]
    fn noise_split_broad_pulses_do_not_key_the_levels() {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(System::NtscM);
        let us = std.fs * 1e-6;
        let nominal = std.v_sync.abs();
        for mode in [0.0, 1.0] {
            let mut e = crate::encoder::Encoder::new(std.clone());
            let mut d = Decoder::new(std.clone());
            let ep = crate::encoder::encoder_params();
            let mut dp = decoder_params();
            dp.set("sync_mode", mode);
            d.set_params(&dp);
            let img = FieldImage::from_rgb8(std.width, std.height, &vec![128u8; std.width * std.height * 3]);
            let mut block = Block::new();
            let mut rng = Rng(0x5EED_0001_2345_6789);
            let (mut least, mut lock) = (f32::MAX, Vec::new());
            for f in 0..24 {
                e.encode_block([&img, &img], &mut block, &ep);
                let v = &mut block.video;
                // (broad pulses: runs > 20 µs below half the sync; spikes
                // 0.6 µs to blanking every 6 µs from 3 µs into each)
                let thr = 0.5 * std.v_sync;
                let mut i = 0;
                while i < v.len() {
                    let a = i;
                    while i < v.len() && v[i] < thr {
                        i += 1;
                    }
                    if (i - a) as f64 > 20.0 * us {
                        for j in a + (3.0 * us) as usize..i {
                            if ((j - a) as f64 / us - 3.0) % 6.0 < 0.6 {
                                v[j] = 0.0;
                            }
                        }
                    }
                    i += 1;
                }
                for x in v.iter_mut() {
                    *x += 0.5 * nominal * rng.gauss();
                }
                // (the frame in two parts: the separator's stored amplitude
                // just after the first field's vertical interval)
                let k = 12 * std.spl;
                d.feed(&v[..k].to_vec());
                if f >= 3 {
                    least = least.min(d.blank - d.tip);
                }
                d.feed(&v[k..].to_vec());
                d.fields_out.clear();
                lock.push(d.status.h_lock_ratio);
            }
            let l = lock[12..].iter().sum::<f32>() / 12.0;
            assert!(least > 0.65 * nominal && l > 0.95, "mode {mode}: stored sync amplitude down to {least:.3} V after the V interval (nominal {nominal:.3}), h lock {l:.3}");
        }
    }

    /// Synthetic RF impulse noise on the composite, as an envelope detector
    /// gives it: bursts 1–10 µs long, decaying, of complex Gaussian noise
    /// `amp` × the sync tip's carrier added to the carrier (negative
    /// modulation: sync tip = 100 %, white 12.5 %), `rate` per second.
    fn add_impulses(v: &mut [f32], std: &Standard, rng: &mut Rng, rate: f64, amp: f32) {
        let fs = std.fs;
        let s = std.v_sync.abs();
        let k = 0.875 / (std.v_white + s);
        let mut i = (-(rng.uniform().max(1e-7) as f64).ln() * fs / rate) as usize;
        while i < v.len() {
            let dur = ((1.0 + 9.0 * rng.uniform() as f64) * 1e-6 * fs) as usize;
            let a = amp * (0.4 + 0.6 * rng.uniform());
            let (mut nr, mut ni) = (0.0f32, 0.0f32);
            for j in 0..dur.min(v.len() - i) {
                let e = a * (-3.0 * j as f32 / dur as f32).exp();
                // (noise ~0.15 µs correlated: the IF's bandwidth)
                nr += 0.5 * (e * rng.gauss() - nr);
                ni += 0.5 * (e * rng.gauss() - ni);
                let c = 1.0 - (v[i + j] + s) * k;
                let env = ((c + nr).powi(2) + ni * ni).sqrt();
                v[i + j] = -s - (env - 1.0) / k;
            }
            i += (-(rng.uniform().max(1e-7) as f64).ln() * fs / rate) as usize + dur;
        }
    }

    /// v0.8.98 P3·4: the studio separator (its noise gate) is never worse
    /// with impulse noise than the typical one, analog and digital: a pulse
    /// the gate touched is not used for timing (the flywheel coasts; before,
    /// the gate's held samples displaced it and quality 0.75 / 1 tore 2–3 ×
    /// more rows than 0.5). P3·5: in digital mode one false pulse costs its
    /// own line only (before: up to 8 lines slid ~12 px per line).
    #[test]
    fn impulse_hit_pulses_are_not_timed() {
        let std = Standard::new(System::NtscM);
        let edge = |x: usize, _: usize| if x >= 360 { [200; 3] } else { [0; 3] };
        let torn = |mode: f32, q: f32| -> usize {
            let mut rng = Rng(0x1A2B_3C4D_5E6F_7081);
            let (_, f, _) = sync_run(System::NtscM, edge, &[("sync_mode", mode), ("sync_q", q), ("saturation", 0.0)], 30, |fr, v| {
                if fr >= 2 {
                    add_impulses(v, &std, &mut rng, 1000.0, 6.0);
                }
            });
            // (pictures of frames 8…29: rows whose edge is > 3 px off)
            f[16..].iter().map(|p| {
                let e = row_edges(&std, p, 200, 520);
                let mut v: Vec<f64> = e.iter().copied().filter(|x| x.is_finite()).collect();
                v.sort_by(f64::total_cmp);
                let med = v[v.len() / 2];
                e[10..e.len() - 10].iter().filter(|x| !x.is_finite() || (*x - med).abs() > 3.0).count()
            }).sum()
        };
        for mode in [1.0, 0.0] {
            let (t5, t75, t1) = (torn(mode, 0.5), torn(mode, 0.75), torn(mode, 1.0));
            eprintln!("impulses, mode {mode}: torn rows q 0.5 {t5}, 0.75 {t75}, 1 {t1}");
            assert!(t75 <= t5 && t1 <= t5, "mode {mode}: torn rows q 0.5 {t5}, 0.75 {t75}, 1 {t1}");
        }
        // one early pulse (an impulse merging with a sync 3.4 µs before it),
        // digital, typical separator: one line out of place
        let us = std.fs * 1e-6;
        let (_, f, _) = sync_run(System::NtscM, edge, &[("sync_mode", 0.0), ("saturation", 0.0)], 8, |fr, v| {
            if fr == 5 {
                let s = 140 * std.spl;
                let a = std.v_sync;
                // (the sync of line 140 found by its start: 0H)
                let t0 = (s..s + std.spl).find(|&i| v[i] < 0.5 * a).unwrap();
                for x in v[t0 - (3.4 * us) as usize..t0].iter_mut() {
                    *x = a;
                }
            }
        });
        let e = row_edges(&std, &f[11], 200, 520);
        let med = 360.0f64;
        let off = e.iter().filter(|x| x.is_finite() && (*x - med).abs() > 3.0).count();
        assert!(off <= 1, "one false pulse: {off} rows displaced ({:?})", e.iter().enumerate().filter(|(_, x)| (*x - med).abs() > 3.0).collect::<Vec<_>>());
    }

    /// v0.8.98 P3·6: 200 mV of 60 Hz hum with strong harmonics (~18 mV per
    /// line at its steepest) on the typical separator, both modes: locked,
    /// no black rows (before: the slicing level followed a level shift only
    /// over its own RC behind the black level's, and the separator clamp
    /// froze through the vertical interval — V lost).
    #[test]
    fn separator_follows_strong_hum_with_harmonics() {
        let std = Standard::new(System::NtscM);
        let (w, h) = (std.width, std.height);
        let fs = std.fs;
        for mode in [0.0, 1.0] {
            let mut n0 = 0usize;
            let (_, f, st) = sync_run(System::NtscM, |x, _| if x >= 360 { [200; 3] } else { [0; 3] }, &[("sync_mode", mode), ("saturation", 0.0)], 12, |_, v| {
                for (i, x) in v.iter_mut().enumerate() {
                    let th = 2.0 * PI * 60.0 * (n0 + i) as f64 / fs;
                    *x += (0.2 * (th.sin() + 0.7 * (2.0 * th + 0.9).sin() + 0.5 * (3.0 * th + 2.1).sin())) as f32;
                }
                n0 += v.len();
            });
            let last = f.last().unwrap();
            let dark = (0..h).filter(|&r| (w / 2 + 40..w - 40).map(|x| last[(r * w + x) * 4] as f64).sum::<f64>() / ((w / 2 - 80) as f64) < 40.0).count();
            let lock = st[6..].iter().map(|s| s.h_lock_ratio).sum::<f32>() / (st.len() - 6) as f32;
            let v = st[6..].iter().all(|s| s.v_locked);
            assert!(dark <= 4 && lock > 0.97 && v, "mode {mode}: {dark} dark rows, h lock {lock:.3}, V {v}");
        }
    }

    /// v0.8.98 P3·8: a sync weaker than the separator's minimum (`sync_min`,
    /// TDA2579C 50 mV) is not separated, in either mode, even on a picture
    /// with setup (where the blanking below the black would pass for a
    /// porch); 57 mV is. Before: 14 mV still locked.
    #[test]
    fn sync_below_the_chip_minimum_is_not_separated() {
        let win = |x: usize, y: usize| if (180..540).contains(&x) && (120..360).contains(&y) { [255; 3] } else { [0; 3] };
        for mode in [0.0, 1.0] {
            for (a, locks) in [(0.05f32, false), (0.1, false), (0.2, true)] {
                let (_, _, st) = sync_run(System::NtscM, win, &[("sync_mode", mode)], 10, |_, v| {
                    v.iter_mut().for_each(|x| if *x < 0.0 { *x *= a });
                });
                let l = st[6..].iter().map(|s| s.h_lock_ratio).sum::<f32>() / 4.0;
                assert!((l > 0.95) == locks, "mode {mode}, sync × {a} ({:.0} mV): h lock {l:.3}", a * 286.0);
            }
        }
    }

    /// v0.8.98 P3·3: light above full white is not clipped: a white picture
    /// with paired lines (both fields on the same rows) keeps its mean
    /// brightness (before: rows 255 / 0, half the light lost).
    #[test]
    fn paired_white_keeps_its_brightness() {
        let std = Standard::new(System::NtscM);
        let (w, h) = (std.width, std.height);
        let mean = |pair: f32| {
            let f = round_trip(System::NtscM, |_, _| [255; 3], &[], &[("sync_mode", 1.0), ("il_pair", pair)], 10).1;
            (h / 4..3 * h / 4).flat_map(|y| (w / 4..3 * w / 4).map(move |x| (y, x))).map(|(y, x)| f[(y * w + x) * 4 + 1] as f64).sum::<f64>() / (h / 2 * (w / 2)) as f64
        };
        let m0 = mean(0.0);
        for pair in [100.0, 50.0] {
            let m = mean(pair);
            assert!(m > 0.97 * m0, "il_pair {pair}: mean {m:.1} vs {m0:.1}");
        }
    }

    /// v0.8.98 P3·2 / P3·30: a rolling picture (analog V held 30 % slow) by
    /// time, as the eye sees it: each row's brightness steady from picture
    /// to picture (before: one, two or three passes in the two-period box —
    /// pictures alternating ~1× / ~1.4×, 64 % of the row pairs jumping by
    /// more than 30 % each picture) and dimmed by the scan rate. With the
    /// P22 persistence default (1 ms) no bands come back.
    #[test]
    fn rolling_picture_is_even_to_the_eye() {
        use ntsc_base::stage::{Block, FieldImage};
        assert!(decoder_params().get("persist_ms") <= 1.0, "persistence default is not P22's");
        let std = Standard::new(System::NtscM);
        let (w, h) = (std.width, std.height);
        let mut e = crate::encoder::Encoder::new(std.clone());
        let ep = crate::encoder::encoder_params();
        let mut d = Decoder::new(std.clone());
        let mut dp = decoder_params();
        dp.set("sync_mode", 1.0);
        dp.set("v_hold", 30.0);
        d.set_params(&dp);
        d.screen = true;
        d.by_time = true;
        let img = FieldImage::from_rgb8(w, h, &vec![128u8; w * h * 3]);
        let mut block = Block::new();
        let mut pics = Vec::new();
        for f in 0..40 {
            e.encode_block([&img, &img], &mut block, &ep);
            d.feed(&block.video.clone());
            if f >= 6 {
                pics.extend(d.fields_out.drain(..).map(|p| p.0));
            } else {
                d.fields_out.clear();
            }
        }
        // row-pair means (both rows of an interlaced pair: the eye does not
        // resolve them)
        let rp: Vec<Vec<f64>> = pics.iter().map(|p| (0..h / 2).map(|y| (2 * y..2 * y + 2).map(|r| (40..w - 40).map(|x| p[(r * w + x) * 4 + 1] as f64).sum::<f64>()).sum::<f64>() / (2 * (w - 80)) as f64).collect()).collect();
        let mut steps: Vec<f64> = rp.windows(2).flat_map(|q| q[0].iter().zip(&q[1]).map(|(a, b)| (a - b).abs()).collect::<Vec<_>>()).collect();
        let all: Vec<f64> = rp.iter().flatten().copied().collect();
        let m = all.iter().sum::<f64>() / all.len() as f64;
        let jump = steps.iter().filter(|&&s| s > 0.3 * m).count() as f64 / steps.len() as f64;
        steps.sort_by(f64::total_cmp);
        let med = steps[steps.len() / 2];
        let (lo, hi) = (0.6 * 130.0, 0.8 * 130.0);
        assert!(med < 0.05 * m && jump < 0.25, "rolling: median row step {med:.1} of {m:.1}, {:.0} % of row pairs jump", 100.0 * jump);
        assert!(m > lo && m < hi, "rolling 30 % slow: mean {m:.1} (locked ~130)");
    }

    /// v0.8.98 P3·9: picture instants by time never go back, also while the
    /// set's V pulls in from rolling into step (the snapped instant could
    /// lie before the last free one).
    #[test]
    fn screen_instants_never_go_back() {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(System::NtscM);
        let p = std.samples_per_field();
        for hold in [3.0, -2.0, 6.0, 9.0] {
            let mut e = crate::encoder::Encoder::new(std.clone());
            let ep = crate::encoder::encoder_params();
            let mut d = Decoder::new(std.clone());
            let mut dp = decoder_params();
            dp.set("sync_mode", 1.0);
            dp.set("v_hold", hold);
            d.set_params(&dp);
            d.screen = true;
            d.by_time = true;
            d.want_times = true;
            let img = FieldImage::from_rgb8(std.width, std.height, &vec![100u8; std.width * std.height * 3]);
            let mut block = Block::new();
            for _ in 0..40 {
                e.encode_block([&img, &img], &mut block, &ep);
                d.feed(&block.video.clone());
                d.fields_out.clear();
            }
            let t = &d.fields_t;
            assert!(t.windows(2).all(|x| x[1] - x[0] > 0.5 * p), "hold {hold}: instants {:?}", t.windows(2).map(|x| ((x[1] - x[0]) / p * 100.0).round() / 100.0).collect::<Vec<_>>());
        }
    }

    /// Pass 3 batch C: encode `pic` (encoder settings `enc`), let `f` change
    /// each block (frame k), decode with `dec` (`screen`: the decoder is a
    /// TV's screen); (decoder, last field's picture, decoded frame).
    fn trip_c(
        sys: System,
        pic: impl Fn(usize, usize) -> [u8; 3],
        enc: &[(&str, f32)],
        dec: &[(&str, f32)],
        frames: usize,
        screen: bool,
        mut f: impl FnMut(usize, &mut ntsc_base::stage::Block),
    ) -> (Decoder, Vec<u8>, Vec<u8>) {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(sys);
        let mut e = crate::encoder::Encoder::new(std.clone());
        let mut ep = crate::encoder::encoder_params();
        for &(k, v) in enc {
            ep.set(k, v);
        }
        let mut d = Decoder::new(std.clone());
        let mut dp = decoder_params();
        for &(k, v) in dec {
            dp.set(k, v);
        }
        d.set_params(&dp);
        d.screen = screen;
        let (w, h) = (std.width, std.height);
        let px: Vec<u8> = (0..w * h).flat_map(|i| pic(i % w, i / w)).collect();
        let img = FieldImage::from_rgb8(w, h, &px);
        let mut block = Block::new();
        let mut last = Vec::new();
        for k in 0..frames {
            e.encode_block([&img, &img], &mut block, &ep);
            f(k, &mut block);
            d.feed_block(&block);
            if let Some(o) = d.fields_out.drain(..).last() {
                last = o.0;
            }
        }
        let fr = d.frame.clone();
        (d, last, fr)
    }

    /// Findings pass 3, item 24: the sync AGC sits ahead of the Y/C
    /// separation — the chroma passes it as the burst the ACC reads: a
    /// signal at ×0.5 / ×1.5 shows the colour of ×1 (before: the ACC read
    /// the AGC'd burst, the chroma never got the gain — ×0.5 half the
    /// colour). S-Video: C does not pass the Y wire's AGC (Y alone at
    /// ×0.5: colour unchanged; before halved).
    #[test]
    fn sync_agc_acts_on_the_chroma_too() {
        let red = |_: usize, _: usize| [200u8, 60, 60];
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let sat = |g: f32| {
                let (_, f, _) = trip_c(sys, red, &[], &[("video_agc", 1.0)], 8, false, |_, b| b.video.iter_mut().for_each(|v| *v *= g));
                hue_sat(&std, &f)
            };
            let (h1, s1) = sat(1.0);
            for g in [0.5f32, 1.5] {
                let (h, s) = sat(g);
                assert!((s / s1 - 1.0).abs() < 0.03 && (h - h1).abs() < 1.0, "{sys:?} ×{g}: sat {s:.1} hue {h:.1} vs {s1:.1} {h1:.1}");
            }
            let sv = |g: f32| {
                let (_, f, _) = trip_c(sys, red, &[("outputs", 1.0)], &[("input", 1.0), ("video_agc", 1.0)], 8, false, |_, b| {
                    for (n, w) in b.wires.iter_mut() {
                        if *n == ntsc_base::stage::wire::Y {
                            w.iter_mut().for_each(|v| *v *= g);
                        }
                    }
                });
                hue_sat(&std, &f)
            };
            let ((_, a), (_, b)) = (sv(1.0), sv(0.5));
            assert!((b / a - 1.0).abs() < 0.03, "{sys:?} S-Video Y ×0.5: sat {b:.1} vs {a:.1}");
        }
    }

    /// Findings pass 3, item 25: AC coupling with the sync AGC — the no-shift
    /// point is the bias after the AGC, at the wire ÷ the gain: black where
    /// it is at ×1 at any gain (before: NTSC ×0.5 +66 codes, ×1.5 −31).
    #[test]
    fn ac_coupling_keeps_black_at_any_agc_gain() {
        for sys in [System::NtscM, System::PalBG, System::SecamL] {
            let std = Standard::new(sys);
            let lv = |g: f32| {
                let (_, f, _) = trip_c(sys, |_, _| [60u8; 3], &[("color", 0.0)], &[("video_agc", 1.0), ("clamp", 2.0)], 8, false, |_, b| b.video.iter_mut().for_each(|v| *v *= g));
                centre(&std, &f)[1]
            };
            let l1 = lv(1.0);
            for g in [0.5f32, 1.5] {
                let l = lv(g);
                assert!((l - l1).abs() < 1.5, "{sys:?} ×{g}: {l:.1} vs {l1:.1}");
            }
        }
    }

    /// Findings pass 3, item 26: the adaptive clamp's noise detector does not
    /// read the vertical interval's data (teletext's run-in from ~9.9 µs,
    /// in the porch window): with no noise, 100 mV 50 Hz hum shows the same
    /// with `clamp_nf` on as off (before: the top 50 rows +2.2…2.6 codes).
    #[test]
    fn adaptive_clamp_ignores_vbi_data() {
        let std = Standard::new(System::PalBG);
        let run = |nf: f32| {
            let mut k0 = 0usize;
            let (_, f, _) = trip_c(System::PalBG, |_, _| [128u8; 3], &[("color", 0.0), ("teletext", 1.0)], &[("clamp_nf", nf)], 6, false, |_, b| {
                for (i, s) in b.video.iter_mut().enumerate() {
                    *s += 0.05 * (2.0 * PI * 50.0 * (k0 + i) as f64 / std.fs).sin() as f32;
                }
                k0 += b.video.len();
            });
            f
        };
        let (a, b) = (run(0.0), run(1.0));
        let w = std.width;
        let d = (0..60).map(|y| (w / 8..7 * w / 8).map(|x| (a[(y * w + x) * 4 + 1] as f64 - b[(y * w + x) * 4 + 1] as f64).abs()).sum::<f64>() / (6 * w / 8) as f64).fold(0.0, f64::max);
        assert!(d < 0.5, "top rows clamp_nf on vs off: up to {d:.2} codes");
    }

    /// Findings pass 3, item 27: the tube coupling (DC transmission < 100 %)
    /// starts charged to the first field's APL: frame 2 shows the steady
    /// level even at a 3 s time constant (before: discharged, 230 at frame
    /// 2 vs 105).
    #[test]
    fn tube_coupling_starts_charged() {
        let std = Standard::new(System::NtscM);
        let lv = |n: usize, tau: f32| centre(&std, &round_trip(System::NtscM, |_, _| [128; 3], &[], &[("dc_ratio", 0.0), ("dc_tau", tau)], n).1)[1];
        let (start, steady) = (lv(2, 3000.0), lv(20, 10.0));
        assert!((start - steady).abs() < 1.0, "tube coupling: frame 2 {start} vs steady {steady}");
    }

    /// Findings pass 3, item 28: the saturation knob acts on the colour-
    /// difference signals (TDA3505): not on the RGB input (inserted after
    /// it) unless `rgb_sat`; on component (ahead of it) as on composite.
    #[test]
    fn saturation_knob_not_on_rgb() {
        let std = Standard::new(System::NtscM);
        let pic = |_: usize, _: usize| [200u8, 60, 60];
        let sat = |io: f32, dec: &[(&str, f32)]| {
            let mut d = vec![("input", io)];
            d.extend_from_slice(dec);
            hue_sat(&std, &round_trip(System::NtscM, pic, &[("outputs", io)], &d, 4).1).1
        };
        let (rgb, rgb0, rgb2) = (sat(3.0, &[]), sat(3.0, &[("saturation", 0.0)]), sat(3.0, &[("saturation", 2.0)]));
        assert!((rgb0 - rgb).abs() < 1.0 && (rgb2 - rgb).abs() < 1.0, "RGB: sat 0 {rgb0:.1}, 1 {rgb:.1}, 2 {rgb2:.1}");
        let m0 = sat(3.0, &[("saturation", 0.0), ("rgb_sat", 1.0)]);
        assert!(m0 < 2.0, "RGB matrixed to YUV: sat 0 still {m0:.1}");
        let c0 = sat(2.0, &[("saturation", 0.0)]);
        assert!(c0 < 2.0, "component: sat 0 still {c0:.1}");
    }

    /// Findings pass 3, item 29: the video output stage (CRT driver,
    /// `crt_bw` −3 dB) rolls the screen's luma off — −3 dB at its setting,
    /// little at 1 MHz — and only the screen: the decoded frame (the set's
    /// video outputs) stays flat to 5 MHz (entry 86); 0 = ideal (screen =
    /// frame).
    #[test]
    fn crt_driver_rolls_off_the_screen_only() {
        let sys = System::PalBG;
        let std = Standard::new(sys);
        let (w, h) = (std.width, std.height);
        let amp = |f: &[u8], k: f64| {
            let (mut ss, mut sc, mut cc, mut ys, mut yc) = (0.0, 0.0, 0.0, 0.0, 0.0);
            for y in [h / 2 - 1, h / 2] {
                for x in w / 4..3 * w / 4 {
                    let v = f[(y * w + x) * 4 + 1] as f64 - 128.0;
                    let (s, c) = (k * x as f64).sin_cos();
                    (ss, sc, cc, ys, yc) = (ss + s * s, sc + s * c, cc + c * c, ys + v * s, yc + v * c);
                }
            }
            let det = ss * cc - sc * sc;
            ((ys * cc - yc * sc) / det).hypot((yc * ss - ys * sc) / det)
        };
        let run = |mhz: f64, bw: f32| {
            let k = 2.0 * PI * mhz / 13.5;
            let (_, scr, fr) = trip_c(
                sys,
                |x, _| [(128.0 + 60.0 * (k * x as f64).sin()).round() as u8; 3],
                &[("outputs", 1.0), ("luma_bw", 8.0)],
                &[("input", 1.0), ("crt_bw", bw)],
                4,
                true,
                |_, _| {},
            );
            (20.0 * (amp(&scr, k) / amp(&fr, k)).log10(), scr == fr)
        };
        let (d1, _) = run(1.0, 5.0);
        let (d5, _) = run(5.0, 5.0);
        let (d3, _) = run(3.0, 3.0);
        let (_, same) = run(4.0, 0.0);
        assert!(d1.abs() < 0.3 && (d5 + 3.0).abs() < 0.5 && (d3 + 3.0).abs() < 0.5 && same, "screen / frame: 1 MHz {d1:.2}, 5 MHz {d5:.2} dB (5 MHz stage), 3 MHz {d3:.2} (3 MHz stage), ideal stage same {same}");
    }

    /// Findings pass 3, item 31: the SECAM keyed black level / AGC reads the
    /// burst key's gate, not the breezeway 0.3 µs after the sync: a slow
    /// (1 µs) sync edge leaves the AGC'd picture where it is without AGC
    /// (before: +13 codes).
    #[test]
    fn secam_agc_reads_the_porch_not_the_sync_edge() {
        let std = Standard::new(System::SecamL);
        let lv = |agc: f32| centre(&std, &round_trip(System::SecamL, |_, _| [128; 3], &[("color", 0.0), ("sync_rise", 1000.0)], &[("video_agc", agc)], 6).1)[1];
        let (a0, a1) = (lv(0.0), lv(1.0));
        assert!((a1 - a0).abs() < 1.5, "SECAM, 1 µs sync edge: AGC {a1:.1} vs fixed {a0:.1}");
    }
}
