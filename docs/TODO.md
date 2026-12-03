# To do

1. A follower TV window (sharing another receiver's decode) keeps its
   decoder idle: when its settings or signal start to differ it resumes
   from an old state (a few fields to re-lock in analog sync mode).
2. The audio-input tests (`audio_in_loops`, `audio_in_stereo`,
   `audio_in_reads_440`) wait a fixed time for ffmpeg: under full parallel
   test load they sometimes fail (pass alone). They should wait for the
   data instead.
3. Envelope follower: the face's TAP button is read once per frame (tap
   timing quantised to a frame, ±17 ms at 30 frames/s); the Tap input is
   sample-exact. Tempo detection is tuned on synthetic drum patterns
   (tests) and one live drum loop; music with weak percussion or swing
   is untested.
4. SDR decimation (measured v0.8.88, `scipy` study of the actual filters):
   * Sound receivers, one FIR of 4k + 1 Blackman taps ↓k to ~384 kHz
     (k = 75 … 185): 4 multiply-adds per input sample — already cheap — but
     its transition is ~530 kHz wide: signals 290–420 kHz from the tuned
     frequency alias into the ±96 kHz channel only ~22 dB down, and the
     channel edges droop 1.8 dB. Two plain FIR stages cost more (8–9 per
     input sample for the same response). A CIC (order 4, adds only) ↓k/4…8
     followed by a 25–49-tap FIR: ~0.2–0.4 multiply-adds per input sample
     (10–20× less), aliases ~40 dB down (18 dB better); the sound would
     change by up to 0.3–0.5 dB of gain at the channel edges (± 96 kHz) and
     less leakage from neighbours. k = 149 / 139 (NTSC / PAL ×4, ×3) are
     prime: k 150 / 140 would move the 384 kHz rate by ~0.7 %.
     **To do: build the CIC version** for the sound receivers (RX 2 / RX 3;
     not the picture path, RX 1 TV, where a CIC's droop across a 3 MHz
     channel is unsuitable). What it gives: 10–20× less work for that step;
     a station 290–420 kHz away from the tuned one bleeds in ~8× quieter
     (whistles / second station under the sound when tuned next to a strong
     carrier); WFM's loudest peaks see ≤ 0.5 dB less edge droop; AM / SSB /
     CW / NFM unchanged. The picture does not change. Measure first what
     share of the SDR's frame time the ↓k takes.
   * TV receiver ×4, one 47-tap quarter band (11.75 per input sample):
     half bands 15 ↓2 + 23 ↓2 (7 + 11 non-zero taps): 6.25 per input
     sample (47 % less), aliases −80 instead of −75 dB, gain within
     ±3.1 MHz differs by ≤ 0.002 dB (≈ 0.02 %: below an 8-bit step). ×3
     cannot be split (3 is prime).
5. VCR print-through ghost: the misregistration of the next layer's
   tracks is random per fragment (±20 lines, ±8 µs); the real geometry
   (track angle, the turn length against the track pitch) would place the
   fragments systematically.
6. Suspected bugs found in the v0.8.91 comment review (not fixed, not yet
   confirmed by a test):
   * Desktop audio capture errors are never shown (`DesktopIn::error` has
     no caller): a failed capture is silent.
   * Feedback loops (tick mode): `Kernel::phases` is not called, so the
     speed-driven motion of Bands, Matte, Wipe, Moire, Tunnel and Quad
     fader stops inside a 1-sample loop (`Simple::tick_begin`).
   * Lissajous: a patched Z at ≤ 0 gives full brightness instead of a
     blanked beam (0 reads as unpatched).
   * SDR RX 1 sound on Video out: the interpolation starts from this
     frame's last sample (`res_prev` already updated), a small step at each
     frame start.
   * Satellite impulse noise: event spacing sums uniform, not exponential,
     numbers (not Poisson; ~7 % too many at 500/s).
   * Media RAM estimate: a replaced clip is credited with the new framing's
     picture size (media.rs `replaced`).
   * Status tab text: the speaker buffer "eases back over ~10 min"; it comes
     down every RECOVER_S = 10 s.
7. Sync separator (v0.8.93): a DC step of ~200 mV that falls exactly on a
   field's V sync (e.g. a 30 Hz square wave in phase with the frame)
   still costs that field in both sync modes (the broad pulses are lifted
   above the slicing level before the line-rate clamp can follow; the
   separator's clamp waits for 16 steady lines). The same as before
   v0.8.93; a real separator would also lose that field's V sync, but
   the digital set then leaves one field's rows dark instead of
   coasting.
8. VCR playback and VIR (v0.8.93 findings item 16): a VCR's playback comb
   halves the line-19 VIR chroma (−6 dB), so a VIR receiver doubles the
   colour of a tape — realistic (US4400742), the receiver's correction
   range now limits it. Some VCRs re-inserted a clean reference on line 19
   during playback (US4400742's remedy: a CW at the burst's amplitude and
   phase) or blanked line 19; the VCR module has neither option yet.
9. TV Composite out "VBI data" (v0.8.93): the vertical interval is passed
   on at the receiver's line numbering. With V unlocked (rolling) the
   receiver's line numbers are not the signal's, so the passed lines are
   wrong ones (a real set's CVBS out carries the input unchanged however
   its own deflection runs). Passing the received composite through
   unaltered would need the TV out to carry the input's timing instead
   of the house raster.
10. SDR positive-modulation black-level AGC (v0.8.93): the transmitter's
   blanking level is exact here, so the slow peak-white loop that trims a
   real transmitter's black-level error (US 5272531) is not modelled.
11. Teletext off tape (v0.8.93, findings item 52): VHS, Betamax and now
   U-matic low band (3.2 MHz) give no teletext at all; S-VHS decodes
   almost clean. Real Betamax playback "sometimes displays mashed-up pages"
   on a TV's decoder (teletextarchaeologist.org FAQ), so the slicer's
   run-in qualification may be on the strict side for marginal tape
   playback (a partial, error-ridden decode is not reproduced). U-matic
   high band / SP are not modelled.
12. VCR forward search (findings item 53): with a live recording a true
   ×N forward read is impossible (no tape ahead of the record head), so
   Search keeps the constant-lag model (VITC advances 1×, consistent with
   the picture). A pre-recorded tape (a file played into the deck ahead of
   time) would be needed for ×N VITC in FF search.
13. Sync below the separator's minimum (v0.8.98, `sync_min`): such a sync
   is no longer separated (no H lock), but the slicer's level re-seed can
   still settle between blanking and picture black, so the V integrator /
   digital V detector may still trigger on the vertical blanking (V shown
   locked with H torn). A real separator's tip / black detectors would
   see no V either.
14. PAL VCR trick play (v0.8.98, rx_findings3 item 14, DECISIONS 160): in
   still / slow / search the deck breaks the PAL V-switch sequence every
   field, and the receiver shows each field's top ~110 lines V-inverted
   until its ident re-phases (realistic for a deck without a chroma
   corrector, US4258384). Professional VTRs / TBCs restore the sequence
   (1H delay or V inversion chosen against the reference colour field);
   the VCR module has no such option yet (a "PAL trick-play chroma
   correction" deck feature).
15. CRT driver (v0.8.98, `crt_bw`, rx_findings3 item 29): linear (its
   small-signal bandwidth). A real output stage is slew-limited at large
   swings (TDA6107JF: 5.5 MHz at 60 V p-p, 4.5 MHz at 100 V p-p): full-swing
   edges would soften a little more than small detail. On the 13.5 MHz
   pixel grid the difference is under a pixel; not modelled.
16. Separator / AGC porch window on NTSC / PAL (v0.8.98, DECISIONS 171,
   176): it runs from 0.5 µs after the burst to 0.3 µs before the picture,
   past the sandcastle's burst key (~8.7 µs) a real keyed detector uses. A
   1 µs blanking edge (out of spec) moves the AGC'd black 3–5 codes, and
   teletext inserted early within its tolerance (−1.0 µs: run-in from
   ~8.9 µs) would reach it; the adaptive clamp's noise skips the vertical
   interval, the separator's levels do not.
17. Standards converter VBI (v0.8.98, rx_findings3 item 36, DECISIONS 181): blanked, or (`vbi`)
   passed between standards of the same lines and colour system. Real
   converters with caption transcoding (EIA-608 line 21 ↔ teletext
   subtitles, VITC regenerated with the converted frame count) are not
   modelled; NTSC → PAL-M (same lines, other colour system) is blanked
   even with `vbi` on, though its captions would fit (the chroma of the
   passed lines cannot be re-phased across colour systems).
18. Radio-waves module after P1 (v0.9.x, `src/rf/`; P2–P7 per RF_DESIGN §G):
   * CPU tracer speed: brute-force casts over all primitives; big scenes need the uniform grid
     (Amanatides–Woo, as the design's compute fallback). Vertex fans dominate (1.4 M records for
     19 fans in a 58-wall office at max_trans 4) — a CPU fallback should lower fan rays / trans.
   * The FIR carries a 32-sample bulk delay (`Taps::pre`, precursor of band-limited impulses):
     P3's overlap-save must delay or compensate it consistently for every probe.
   * Pattern LUTs refine their frequency grid (up to 309 × 2193 complex = 10.8 MB for the LPDA):
     the GPU layout (P4) needs a non-uniform frequency axis or a capped grid.
   * The lossless MoM gives very high-Q coupled resonances (LPDA ~30 kHz wide at 73.44 MHz); a
     per-element loss resistance parameter (conductor loss ~0.1–1 Ω) would damp them realistically.
   * Shadow-boundary side override exists for first-order diffraction on refined paths only; the
     heatmap (P5) and second-order paths still decide by the angles (a heatmap cell exactly on an
     axis-aligned boundary may show the half-field step).
   * Horn below its guide cut-off: evanescent over half a cut-off wavelength (no mismatch model).
   * Environmental noise (B7), TEz (owner: later), Maliuzhinets wedge: not built.
   * After P2 (band cables): environmental noise belongs to the RF module's probes (ITU-R P.372
     F_a in dBm over the band, coloured by its slope; owner I.9: on by default) — the band cable's
     units (√mW) and the SDR's `ant_fs_dbm` are ready for it; P3 must check its absolute TX
     levels (dBm / W) through the 2D channel land at realistic dBm (2D spreading differs from 3D:
     a calibration choice for the owner).
   * The resampled band-in path is p/2 ≈ 4 µs late, the same-band path is not: a patch mixing
     both (an SDR receiving a station directly and through a resampled cable) sees them 4 µs apart.
     P3's RF module output at the SDR's own settings takes the direct path (no delay).
   * Band out with fading / tuner error / real anti-alias filter mixes every transmitter twice
     (+12 ms per frame here for 5 transmitters at ×3 NTSC); the RF module's own modulators (D3
     refactor, P3) will not need the SDR as an exciter.
   * The cable label assumes the reader's anti-alias setting is the SDR's `aa` key; P3's RF module
     (reader of band inputs) must keep the "start" / "rate" keys for `band_link_text`.
   * After P3 (RF field module on the CPU tracer, DECISIONS 217–227):
     * Band-edge accuracy: within 1.25 MHz of the band edges the FIR's 32-tap precursor leaves up
       to 0.3 dB (channel 2 sits there with the band at 54 MHz); a 512-tap precursor fixes it
       (< 0.02 dB) at a 7–18 µs bulk delay and a doubled FFT at ×3 NTSC — owner / orchestrator
       to decide (DECISIONS 219).
     * GPU tracer: done in P4 (below).
     * Heatmap: done in P5 (below). Editor: done in P6 (below). The rest of E3's example scenes
       (street canyon, city block with trees; the two-element array came with P5) are still not
       added (P6 kept the validated set).
     * Budget (P7): the module takes ≈ 0.6–1 core here for 1 TX → 1–2 probes (convolution is
       memory bound: 9.4 ms per PAL ×3 frame on 2 threads); occupied-bin MAC, frequency-domain
       upconversion of the modulators (C6.6), the CPU-cap governor, the `conv` GPU option. The
       update time in the app on this 2-core VM is 5 s for the office floor (1.5 s alone).
     * Crossfade: linear over a frame; a large step (≥ λ/2 between updates) passes through a null
       that real motion would not make — per-bin (magnitude / phase) interpolation later.
     * Modulators: no FM stereo pair (the SDR's st_l / st_r) on the RF field's sound feeds; video
       sound only from Audio 1–4.
     * Noise: P.372 deciles (time / location variability) and impulsive man-made noise are not
       modelled; a lossy probe antenna adds no thermal noise of its own.
     * Antenna auto-tuning (`f0` 0) follows the feed's carrier knob: an LFO on a carrier knob
       re-traces every frame (each frame a new LUT).
   * After P4 (GPU tracer, DECISIONS 228–235):
     * Windows / RTX 4070 never run here: check on the owner's machine that Auto picks Vulkan ray
       query and its self-test passes (inspector GPU line), and log update times per stage. DX12
       ray query needs dxcompiler.dll on the PATH (not shipped); DX12 compute (FXC) untested.
     * C_p (antenna LUTs × UTD × slabs per path and grid point) stays CPU f64 and is now the
       largest part of a big scene's channel time (office floor 0.4–0.6 s here on one tracer
       thread): a GPU C_p kernel (design C6.1) needs f32-safe ½H0 near x ≈ 12, the F(X) table,
       the LUTs on the device (up to 10.8 MB for an LPDA) — P7.
     * The f64 image method of every candidate and the vertex fans' incident fields stay on the
       CPU (DECISIONS 228): with many probes × vertices this is the next CPU cost on the GPU path.
     * Path sets differ from the CPU's only at exact endpoint coincidences (DECISIONS 230); P5's
       beams use the GPU records — their boundary-ray counts differ slightly (more on the GPU).
     * Design D6.5 / C7 not yet: TIMESTAMP_QUERY stage timing, ≤ 2 ms submissions (now one per
       depth level, tens of ms on lavapipe), the 30 % GPU duty cap, adaptive rays — P7.
     * The first trace includes the device start and self-tests (0.45 s here; the face's trace
       time shows it once). Device loss: recreated after 10 s, the channel stays the CPU's until
       the next scene change (a fallback trace is not cached, so the next job retries).
   * After P5 (heatmap, DECISIONS 236–248):
     * RTX / Windows never run here: check the GPU heatmap's time (face label "… ms") and that
       FLOAT32_BLENDABLE is taken (inspector GPU line: "heatmap: ok (float32 blending)"); the
       fixed-point fallback (no float blending) is tested here only by forcing it.
     * CPU heatmap of busy scenes: the office floor costs ~2.3 µs per cell evaluation (UTD per
       incident field, ~250 beams per cell); the 2 s budget drops the CPU raster to its floor of
       64 cells across here (1.25 m cells: the λ/2 standing-wave fringes alias) and the update still
       takes 3.1–3.2 s on the one tracer thread of this 2-core VM (4 threads on 16). Options for P7: a
       per-fan angular table of the UTD terms, sharing the channel's trace, more pool threads when
       the engine is idle.
     * Forced GPU tracer on lavapipe: the office floor takes 23 s per field update (the CPU cores);
       Auto never uses it.
     * Depth limits show: the office floor's right side has hard-edged dark wedges where the TX is
       reachable only through ≥ 5 walls (`trans` 4): truncation, not physics (design B8.4) — an
       amplitude-based limit instead of a count would end beams where they are weak.
     * The default levels (−90 … −10 dBm) leave the small example worlds mostly in the top colours
       (a 20 dBm TX gives −10 … −45 dBm over 160 m); an auto range could follow the field.
     * Residual CPU / GPU difference: 8 of 52 480 office cells > 1 dB (≤ 3.4 dB), within cm of walls
       at grazing incidence (rasteriser snapping on non-widened far edges).
     * The heatmap traces the scene again at its frequency (TX trees, incident fields, fans):
       sharing the channel's trace (same f_ref) would halve the CPU work — P7.
     * The heatmap runs only while the module runs (a probe output patched), as the channel.
     * TIMESTAMP_QUERY is requested when offered but unused (P7: stage timing, GPU duty cap).
     * The Wave view uploads the whole texture ~30 times a second in the UI thread (1.2 MB at 640 ×
       480): measure on the owner's machine.
     * P1's note "a heatmap cell exactly on an axis-aligned boundary may show the half-field step":
       solved by the exact edge test and the grid shift (DECISIONS 239–240).
   * After P5b (curved reflectors, DECISIONS 249–260):
     * P6: an editor tool for reflectors — done (vertex and axis handles on the map, the rest in
       the face's panel; no aperture / focal-length handles on the map).
     * One PO bounce per path: a dish lighting itself (facet → facet, deep dishes / corner
       reflectors made of chains), diffraction onto a reflector (vertex → facet) and a reflector's
       field diffracted at a wall edge (facet → vertex) are not built. Facet → facet is the next
       step if deep concave chains matter (cost: lit facets² legs).
     * A facet is lit or shadowed as a whole and the feed's pattern is taken at its centre: at VHF
       the λ/16 rule gives facets of ~1 λ, so an obstacle's shadow edge across a dish is resolved
       to a facet. Sub-facet visibility would need a leg test per piece.
     * The rim-to-rim line: a rim's order-1 diffracted field is shadowed by the other rim (0.5 dB
       step, 0.23 dB at order 2) — UTD's order limit, as for wall ends; slope diffraction would
       remove it.
     * P7: the CPU heatmap pays ~3–4 µs per facet per cell (PO with H0 and H1 at 3 points per
       piece): a dish of N lit facets costs N times a TX beam (the example's 5 facets 1.1 s at 256
       cells; forced to 64 facets 6.2 s); `hm_cpu_s` lowers the cells from the measured cost (its
       2 µs first guess is low for dish scenes: the first update may overrun the budget once).
       Facet counts far above the sag rule (up to 4096) also grow the GPU skip lists (chain² words)
       — a chain-id skip in the cast would keep them O(N). A per-facet angular table of the far-field PO pattern beyond ~10 facet
       lengths would make it nearly free.
     * The concrete flat-chain test leaves 2.5° of phase near grazing: Γ at the local-specular angle
       (reciprocal) vs GO's Γ at the specular angle differ at first order in 1/kρ; physical, not
       numerical.
   * After P6 (editor on the face, DECISIONS 261–270):
     * Manual check on the owner's machine (Windows, real mouse, RTX): every tool and shortcut
       (README *The editor*), the resize handle, wheel zoom / pan, the panel's combo boxes on the
       zoomed canvas (egui popups in a transformed layer), Ctrl+Z / Ctrl+Y vs the app, Delete on
       the face (must not delete the module), the drag feel with the GPU tracer (C7's 10–20
       updates per second), and how the face reads at the owner's canvas zoom.
     * CPU tracer on the office floor: a drag update takes 0.2 s (channel) + 0.33 s (heatmap) on
       this VM's single tracer thread; P7's governor (or more pool threads while the engine idles)
       for CPU-only machines. The dish's CPU heatmap (PO) is 129 ms even while dragging.
     * Not built: rubber-band multi-select, copy / paste, rotating walls / blocks as a whole,
       aperture / focal handles on the map, editing a block's corner count (add / remove a
       vertex), lossy-region and block material presets beyond the P.2040 list, the design's
       separate editor window (owner I.8: not wanted), street canyon / city block examples.
     * The path overlay shows at most 256 paths per pair (the strongest) and draws 200 within
       40 dB; the office floor's thousands of weak paths are only counted.
     * The probe chip sums the TX carriers (each at its own frequency): a TV transmitter's sync-tip
       power, not the mean power of the modulated signal (that is the status line's jack level).
     * Undo history is per session (not saved); presets are saved with the patch.
   * After P7 (budget and performance, DECISIONS 271–279) — the module is complete; what stays:
     * Owner to run on Windows / RTX 4070 (never run here): the performance log's "RF field"
       section (CPU share vs the 25 % cap, GPU duty vs 30 %, per-kernel GPU times: any trace
       level > 2 ms is not split), the face's chips while dragging the office floor, Auto's tracer
       / heatmap choice, the GPU convolution forced (`conv` GPU) and whether Auto ever switches.
     * The ignored measurement tests run their key configs in the suite (`rf_` with
       `--include-ignored`, all time-capped); the full tables need `RF_BENCH=1` (minutes each
       here): `rf_p7_cpu_per_scene` (every example), `rf_heatmap_cost_model` (office / array /
       dish rows), `rf_depth_default_measure` (128 cells, seven settings), `rf_p7_snapshots`
       (the office), `rf_precursor_error_vs_length` (six widths × eight lengths), and P3–P6's
       update-time benchmarks.
     * On a 2-core machine the engine side alone (one band feed convolved into one probe at ×2)
       takes ~14 % of the 25 % cap; the tracers then get ~11 %, so a heavy scene (the office
       floor: 4 CPU-s per full update) is mostly traced reduced while edited.
     * Not built: frequency-domain upconversion (C6.6), sharing the heatmap's trace with the
       channel's (N.2) — DECISIONS 279; trace levels as ≤ 2 ms parts; diffraction along a block's
       back face (third order: points deep behind a block ±6 dB vs the exact field, area means
       within 2.2 dB); slope diffraction for non-grazing cases (the rim-to-rim line).
     * The governor's first job of a new heavy scene runs at full quality (nothing measured yet;
       costs are per worker, not per scene): one update may overrun the 2.5 s target and run up
       a debt that the next updates repay. A per-scene cost estimate (walls × TX × depth) to seed
       the channel is not built (the heatmap's is: the channel's measured cost × a learned ratio).
     * Design C7's "full update under 2.5 s" does not hold at full quality for the office floor on
       a 2-core machine (one tracer thread: 3.8 CPU-s; full quality 10.5 s after a drag here, the
       bucket's debt first). Owner: accept, or let the post-drag pass also be levelled (C7's
       estimator would trace it at level 1, 1.6 s).
     * `conv` Auto's switch repeats (to the GPU) or drops (back) one frame; with the precursor at
       160 taps every probe carries a 2.3–5.6 µs bulk delay (set `pre_taps` 32 for the old 0.6 µs).
   * After P8 (robustness, the modulators on the face, DECISIONS 280–286):
     * Owner to confirm on Windows / RTX 4070: the wedge fixed (edit while the field computes, the
       owner's sequence); send `logs/rf_log.txt` (beside the program) if the field ever stops again —
       its last events name the job, stage and backend. The fix was reproduced here only through
       the mechanism (a 4-thread pool on lavapipe), never on a hardware GPU.
     * The watchdog cannot stop a stuck thread (none can): a job stuck for good keeps its pool
       thread; after `POOL_RENEW_MAX` (8) renewals the pool is no longer renewed.
     * With the engine side over the CPU cap the heatmap still waits up to 20 s per update (P7's
       order: its rate drops first); a heatmap that never fits stays reduced (its redo waits for
       half a bucket).
     * On this VM's software GPU the office floor settles ~20 s after an edit burst (the GPU's
       time is CPU time here, the governor waits for it); on a hardware GPU that time is ms.
     * The modulators: the absolute carrier is clamped to the band (a carrier outside the band
       cannot be set: the module simulates only the band); no per-modulator presets (TV channel
       numbers) yet; the |H(f)| ticks are drawn at the band-clamped carrier.
   * After P9 (performance, DECISIONS 287–292; behaviour unchanged):
     * Owner decisions (would change results): ~~approximate UTD arithmetic in the CPU heatmap
       raster~~ (done in v0.8.113 as the fans' tables, DECISIONS 302), a CPU heatmap floor below
       64 cells across, sharing the heatmap's trace with the channel's; pooling the GPU
       convolution's per-frame buffers (measure on the RTX first).
     * The parallel launch fans (CPU and GPU engine) only help a tracer pool of ≥ 2 threads: to
       be seen in the owner's performance log (never measured here: one tracer thread).
   * After v0.8.113 (DECISIONS 302–304):
     * The heatmap's remaining straight lines (GO beam edges without their diffraction): a field
       from outside a room passing its corner into the room (the shadow boundary in a junction's
       interior: the fan would need rays and terms there); second-order diffraction (a fan's own
       beam edges at other vertices; the order-2 setting exists, its cost not measured); the
       collinear wall lines (vertices in a row, each fan's grazing slope term steps at its
       ±4-step band); `slope_phi` bands with 2π periodicity for n ≠ 2.
     * The channel's paths without the junctions' transmission-boundary fields (the heatmap has
       them): a probe moved across such a line still steps.
     * The channel's C_p (~0.35 s of the owner's office update) and the trace's CPU parts are
       unchanged apart from the fans' pruning levels; the heatmap still traces at its own
       frequency (P9's (c)).
     * The RTX's heatmap time after the tables: to be read in the owner's RF log.
19. Hiccup recorder (DECISIONS 293): run on the owner's PC with the CRT simulator, read the
    dumps (`hiccup_log_*.txt`); then fix what they show. Not done: surface-acquire time alone
    (inside eframe), per-thread context-switch counts, the RF module's GPU time per frame,
    video-input waits as their own records (the performance log's Source lines have them).
    Windows-only parts (thread cycles, PDH GPU counters, the callback thread's CPU) were only
    compile-checked.
20. Workspace split, second part (DECISIONS 294): `rf` (radio-waves, ~20k lines incl. GPU code
    and 114 tests) and the patch engine / modules (~30k) are still one crate (`ntsc_core`), so
    editing a patch module recompiles rf and vice versa. Mutual uses to untangle first:
    `rf::module` (the patch module: `patch::{Module, band}`, `modules::{desc, sdr, rf_tx, viz}`),
    `rf::heatmap` → `viz::grad_rgb`, `patch` → `rf::heatmap::RfImage` / `rf::worker::Overlay`,
    `patch::engine` → `rf::scene_json` / `rf::test_cap` / `rf::worker::set_synchronous`,
    `patch::band` → `rf::test_cap`, `perflog` → `rf::budget` / `rf::diag`; rf tests p3/p5–p9 drive
    patches and presets, `tests_p5b` reads rf sources with `include_str!`. A possible cut:
    `ntsc_rf` = rf without `module.rs` (move `grad_rgb` down to it), the rf module + patch-driving
    tests staying above in `ntsc_core`; the rf test suite would then span two crates.


21. CRTX next steps (DECISIONS 295, 296): (a) record the CRTX view (the recorder takes the 2D
    picture); (b) CRTX for the other TVs' windows; (c) check on the RTX that the picture lights
    (`CRTX_TEST_LIT=1 cargo test -p ntsc_crtx -- --ignored`), that the child-window swapchain shows
    HDR, and that the RTX sound plays; (d) the readback path (direct drawing off) could use a shared
    Vulkan device instead. DLSS: not wanted (owner).
22. CRTX bright-picture cost (DECISIONS 298): the CRT Simulator merges beam runs within 1.2 % of
    peak gun current, so noise on a bright picture makes every drive sample its own beam entry
    (3.5 × the entries of a dark one; `advance` ~2 ×). A tolerance on the gamma-encoded drive would
    keep the count level-independent. That is a change in `crates/crt_core` (imported unmodified,
    295): the owner's decision, or a change in the CRT Simulator project copied in again.
23. CRTX virtual camera (DECISIONS 299), possible next steps: a camera body drawn in the room (the
    view does not show where it stands); a preview of its picture in the CRTX tab; the spot's
    narrowing with zoom following the closer camera; a shorter feedback loop (the drive queue's 8
    fields). Not run on the RTX: its cost there (a second emit, camera and glare at its size).
24. CRTX tube camera (DECISIONS 300): (a) its GPU time on the RTX, from the owner's hiccup logs
    (v0.8.123–124): 7.6 ms a field in NTSC, about 14.7 in PAL (optics and target); v0.8.125's
    target pass (three tubes an invocation, DECISIONS 339a: bit-identical, 1.75 × on llvmpipe)
    is not measured there — the `tubegpu` rows of a hiccup log are the check; the CRTX tab's Tube camera section shows it per pass since v0.8.111; (b) beam bending at highlight edges (trace in the charge pattern's field), the
    beam's space charge; (c) the old Camera (tube / CCD) module: archived in v0.8.116 (DECISIONS
    313; still loads in old patches); the CRTX camera's Video in (314) not run on the RTX;
    (d) a lens model stays out (owner); (e) v0.8.113's frame order fix (DECISIONS 300n) seen only
    in its test: the owner's minute-long run is the check; (f) v0.8.114's flash fix (300o): its
    test runs on llvmpipe; the owner's run is the check, and what made short frames more frequent
    in v0.8.113 on the RTX machine is not established; (g) done in v0.8.119 (DECISIONS 325: a
    frame's light per second of what it drew, the eye window by drawn time); checked by a CPU
    mirror of the arithmetic only — the owner's run on the RTX is the check.
25. Cable TV plant (DECISIONS 305–311): (a) the SECAM-L scramblers (Discret line shifting); (b)
    ingress carriers' places shown on the panel's spectrum (drawn as a band: their offsets come from
    the stage's salted generator); (c) the plans' locking (IRC / HRC) applied to 7 / 8 MHz rasters
    as the North American idea; (d) the sequential carrier loop (1.0 ms a frame here) is the
    detector's one part that does not spread over cores; (e) the panel was checked on Xvfb only;
    (f) the sound (308): A2 / NICAM over the plant (mono FM there now), the field-rate
    intercarrier buzz from the detector's AM-to-PM conversion, the scrambler's tag heard on AM
    sound, the BTSC decoder's 1 ms (sequential, the RF link's) — not done; (g) the critic's
    findings left to the owner (311 m–q): datasheet-like (CW) distortion references with a
    programme factor, XMOD from the interferers' whole envelopes, the sound decimated before
    the BTSC decoder, the editor's small text at fractional zoom, the decoder's stereo state on
    the panel.
26. VCR (DECISIONS 315–317, 320, 327, 329, 330): (g) the five critics after the sound (v0.8.120): done,
    DECISIONS 327, except (h): Beta I and Video8 measure softer than VHS at 3 MHz through the
    whole chain on a multiburst card (Video8 −16.6, Beta −13.9, VHS −9.4 dB), though their luma
    channels are sharper (`format_luma_response`): the luma the record notch moves into the
    colour channel returns through it; the playback comb cancels that leak for a synthetic burst
    but not for the encoder's — find why (the colour-under carriers' per-line phase against
    the burst-derived one?). (f) from the critic's review, not done: flagging is the TV's
    to show (its fast AFC in vertical blanking removes it); EP crosstalk beat on 2-head decks;
    wear and age cost noise, not luma detail; colour bleeds symmetrically (only shifted by the
    delay error); FM threshold clicks only where C/N falls very low (the band's look relies on
    the head-path bow); (a) done in v0.8.119 (DECISIONS 323: the Hi-Fi FM channel, U-matic's two
    linear tracks); left: the sound's edit points (pause-record clicks, the Hi-Fi gap), a
    stretched tape's wow on the linear track (crinkle), the picture's crosstalk into the Hi-Fi
    carriers (buzz with bright detail); (b) U-matic PAL low band's FM figures (sync tip / white) are the NTSC ones: no source for the
    625-line values was found; PAL Betamax speeds other than Beta I are not checked; (c) the
    opengbh simulator page's script was not read (the fetch tool drops scripts, the shell may not
    reach the site): its own numbers are unchecked beyond those its article states; (d) the panel
    was checked on Xvfb only; (e) cost left: FIR filtering (already vectorised), the tape ring's
    cache misses on the record write (a smaller ring would limit the transport modes); (i) the
    S-Video / component / RGB jacks and the analog NR (v0.8.121, DECISIONS 329, 330): done; the
    five critics on them (v0.8.122, DECISIONS 331): done, (h) extended — a composite recording
    turns a 3.13 MHz packet into a 2.99 MHz checkerboard (the colour-under's leak under the
    playback high-pass beating in the FM channel; measure against a real deck before changing).
27. Display (owner, v0.8.121: "s-video in the receiver is much smoother than composite"): one TV
    switched between composite and S-Video shows the same cadence (every field a new picture);
    TVs after the first (their windows, the grid) ignore the capture card (`ScreenRx::present`,
    pipeline.rs) and get beam scan on a monitor off the field rate. The owner to say whether the
    capture card should apply to every TV window.
28. CRTX virtual camera stutter: done in v0.8.124 (DECISIONS 336) — the owner's hiccup logs showed
    the tube camera reading too few fields (runs of frames ending none): its field bookkeeping
    lost fields when the CRT's frames ended on the camera's field boundaries. Left: the owner's
    check on the machine; the other two logs of that session showed audio under-runs with the
    patch waiting 248–342 ms for a Source's pictures (ffmpeg's input running dry, a file
    source) — another matter, not the camera: v0.8.125 decodes half a second ahead (DECISIONS
    340c).
29. 1-sample loops (DECISIONS 332): (a) modules with a memory (oscillators, LFO, filters, delays,
    S&H, the spatial modules, quad fade, stop motion, motion blur, ADSR, sync splitter) keep a
    loop in sequence — a module whose state is small (a phase, a filter state) could join the
    pieces with its state in the compared key; (b) the parallel run's speed-up was measured on
    2 threads only (Linux): the owner's machine (15 rayon threads) is the check; (c) Cosine
    palettes costs 3 cosines a sample (`cos_palette`, the same in its block path): a faster
    cosine would change every picture it makes.
30. VCR decks' TV systems (v0.8.124, DECISIONS 338): not modelled — (a) the unlocked record drum's
    phase loop sweeping at the frame-rate beat (~5 Hz: a picture bounce, a Hi-Fi warble; no
    figures for a phase loop's range found); (b) the capstan's speed while its phase loop cannot
    lock (the linear track's pitch stays); (c) a deck's luma notch at its own subcarrier on a
    foreign signal; (d) the playback deck's 1 H delay lines timed for its own line length on a
    tape played 1.2× / 0.83× (dropout compensation and line NR on mistimed lines); (e) a TV of
    the playback deck's system after the VCR (the patch's standards give the signal's); (f) live
    input played r× fast jumps half a second every few seconds (a tape would not).
31. Standard switch (v0.8.125, DECISIONS 340): the owner's patch took 320 ms for its first frame
    of the new system (3 ms on the patch thread); the module is not known (the bench's patch:
    86 ms on 2 cores). The sound's break is announced (no deeper buffer after it), the stall
    itself stays: the next hiccup log's "Long patch run" line names the modules.
32. Frame-perfect output (v0.8.126, DECISIONS 342): (a) the owner's check on the machine — the
    top bar's *Lost · repeated* and `frame_log.txt` with a 60 fps clock hand (tested on Linux
    only: the 60 fps index clip through the Source, 3600 pictures, none skipped or repeated); (b)
    at 60 Hz locked one refresh a field a window stall still loses the fields beyond the first
    (no refresh to spare; holding them would put the picture behind the sound for good) —
    counted, not avoided; (c) CRTX's own window (`ntsc_crtx::present`): the tube's frames to its
    swapchain are not counted; (d) a file at a rate far from the signal's (60 fps on PAL) is
    converted by dropping / repeating, counted — a motion-compensated or blended conversion is
    not offered; (e) the VCR's strips for more than 4 decks (DECISIONS 341b) measured on 2
    cores only: the 16-thread target is the check.
33. VCR dubs (v0.8.126, DECISIONS 341f): (a) each copy's sound runs the linear track's read delay
    behind its picture (256–640 samples at 48 kHz: 5–13 ms a copy; 43 ms over 8 copies at the
    defaults, up to 107 ms at the most wow and flutter) — a real dub adds none; compensating
    means holding the VCR's picture as long (a field store of up to 107 ms), not done without
    the owner; (b) the default picture with the noise reduction off reads 30.7 dB luma S/N (the
    tape's noise set for a deck with its canceller and HQ line NR on, DECISIONS 331): if the
    owner finds it too noisy, the canceller's and the line NR's improvements (8 / 3.6 dB here)
    are what to check against real decks (no figures found).
34. LaserDisc (v0.8.127, DECISIONS 343): not modelled — (a) the digital sound's errors: the EFM
    read at a poor C/N, CIRC's interpolation and mutes (the CD master's output is always clean);
    (b) the sound carriers' frequency steps once a 48 kHz sample (held, not interpolated: images
    of the programme at multiples of 48 kHz in their deviation, which the receiver's 22 kHz
    low-pass removes); (c) a PAL still's colour sequence (a frame repeated out of the 8-field
    sequence: the NTSC chroma inversion has no PAL counterpart here); (d) a field-mode frame
    memory (players that hold one field on a scan / still); (e) film discs' 3:2 white flags
    (every CAV frame's first field carries one); (f) the NTSC FM code on line 10. Optimisation left: the
    CDec's symmetric polyphase, the look-ahead's IIR, the receiver's per-carrier loops as
    structure-of-arrays; a CLV velocity setting (the disc's speed is fixed at the standard's).
    (g) A tracking offset of 0.4–0.5 track holds the pickup between tracks (a real servo slips
    to one): the RF under the DOC's threshold most of the time, the DOC repeats what it holds.
    The owner's check on the machine (tested on Linux only).
35. Satellite FM link (v0.8.130, DECISIONS 346): not modelled — (a) a threshold-extension
    demodulator (PLL / tracking filter: 2–3 dB lower threshold than the discriminator here); (b)
    the receiver's sound tuning (5.0–8.5 MHz), audio bandwidth (130 / 180 / 280 / 400 kHz) and its
    own de-emphasis switch (50 / 75 µs / J.17 / none): it demodulates exactly the subcarriers
    sent, ±70 kHz, with the uplink's emphasis; (c) a compander (Wegener Panda / DNR) on the stereo
    pair; (d) the receiver's baseband stages clipping (an interferer that captures the
    discriminator swings the video to the IF's edge); (e) the OMUX; the IMUX's group delay is an
    assumption (20 ns at the edges of a 36 MHz channel) — a published IMUX / transponder figure
    to check it against; (f) the interferer's spectrum beyond ±R/2 (dropped: outside the IF at
    Auto, inside it only with a large LNB offset); (g) the discriminator's 2 sub-steps undercount
    an unmodulated carrier's clicks at 7–8 dB (41–66 %; 3× / 4× oversampling closer). The owner's
    check on the machine (tested on Linux only).
36. Time-base corrector (v0.8.131, DECISIONS 347): not modelled — (a) a clean switch between
    inputs or references in the vertical interval (the units' hot switch): a change re-times at
    once; (b) component kept as Y / Pb / Pr through the store: it is encoded to Y / C at the input,
    so component in → out takes the chroma's bandwidth (±1.3 MHz); (c) the VCR's RF dropout pulse
    while the print-through rebuild's pre-echo blanks the picture (the pulse stays off); (d) the
    VCR's play-start lock-up ends a frame late (before this version too); (e) a freeze with colour
    correction off repeats the held frame's chroma against the output's four-field (PAL
    eight-field) sequence — hue errors on alternate frames, as the units in that mode; colour
    correction on puts it right; (f) the 3·fsc and 13.5 MHz clocks cost about twice the default's
    time (their resampling); (g) an RF envelope input for the dropout detector (it takes the
    deck's pulse, or the video's level). The owner's check on the machine (tested on Linux only).
37. Vision mixer (v0.8.133, DECISIONS 349): not modelled — (a) the inputs' clamping at the
    reference's back porch (a source's DC offset or hum passes into the mix as it comes); (b) an
    S-shaped auto transition (it runs at a constant rate); (c) a change of the wipe's pattern or
    modifiers, the key's settings or the mask's box takes effect for the whole frame — not at
    the switching point (vertical interval) nor at a hot cut's moment; (d) the take as a
    momentary button (*Auto take* is a switch: each change a press); (e) more than two inputs —
    buses of sources, a downstream keyer, a preview output, an external key input, frame-store
    effects; (f) the SECAM rest carrier made by the mixer (it comes with the picture of the
    source on air at the line's start); (g) a hot cut's T per field (it moves along the frame,
    as an analog control voltage). The owner's check on the machine (tested on Linux only).
