//! Every tube setting lives here.
//!
//! `TubeParams` describes how the tube was manufactured. Changing it means
//! re-running the factory calibration and rebuilding the phosphor screen, as
//! the real screen is printed through its own mask.
//! `LiveParams` are the knobs that can change while the set is running.

/// Mask style between the electron guns and the phosphor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MaskKind {
    /// Staggered vertical slots with tie bars. Standard 1990s TV tube.
    Slot,
    /// Continuous vertical wires (Trinitron style) on a cylindrical screen.
    ApertureGrille,
}

/// Width of the black border left on the inside of the glass, between the last phosphor and the
/// panel's opening. A tube's phosphor stops short of the opening, and this is seen through the
/// glass, on the same layer as the picture.
pub const BLACK_BORDER: f32 = 0.004;
/// How far the phosphor reaches past the nominal face: it stops the border's width short of the
/// panel's opening, which itself overlaps the face by 2 mm.
pub const COATED_MARGIN: f32 = -(BLACK_BORDER + 0.002);

/// Fixed tube construction. All lengths are metres.
#[derive(Clone, Debug, PartialEq)]
pub struct TubeParams {
    /// Visible picture diagonal in inches.
    pub diagonal_in: f32,
    pub aspect: f32,
    /// Corner radius of the visible tube face. Picture, phosphor and bezel all follow it.
    pub corner_radius: f32,
    /// Distance the picture geometry is set up to look straight from.
    pub design_view_distance: f32,
    /// Inner screen curvature radius, horizontal.
    pub radius_x: f32,
    /// Inner screen curvature radius, vertical. Infinite gives a cylinder.
    pub radius_y: f32,
    /// Outer glass radius as a multiple of the inner one. Above 1 is flatter.
    pub outer_flatness: f32,
    pub glass_thickness: f32,
    pub glass_ior: f32,
    pub mask: MaskKind,
    /// Horizontal slot pitch at the mask.
    pub mask_pitch: f32,
    /// Vertical slot pitch at the mask.
    pub slot_pitch_y: f32,
    /// Slot width as a fraction of `mask_pitch`.
    pub slot_width: f32,
    /// Slot height as a fraction of `slot_pitch_y`.
    pub slot_height: f32,
    /// Mask to phosphor distance on axis (the Q distance). Set by the factory
    /// calibration from the pitch and the gun geometry.
    pub q: f32,
    /// Growth of Q towards the edges: x^2, y^2, x^2 y^2, x^4, y^4 terms. Set by the calibration.
    pub q_grade: [f32; 8],
    /// In-line gun spacing.
    pub gun_spacing: f32,
    /// Full diagonal deflection angle in degrees.
    pub deflection_deg: f32,
    pub anode_kv: f32,
    /// Phosphor layer depth, the third dimension of each RGB volume.
    pub phosphor_depth: f32,
    /// Printed phosphor width as a fraction of one third of the screen pitch.
    pub phosphor_fill: f32,
    /// Raster overscan beyond the visible glass, 0.06 is 6%.
    pub overscan: f32,
    /// Effective magnetic length of the yoke.
    pub yoke_length: f32,
    /// Main lens to deflection centre distance.
    pub lens_to_yoke: f32,
    /// Works out the yoke's field from its wire paths instead of a smooth assumed curve.
    pub yoke_windings: bool,
}

impl Default for TubeParams {
    fn default() -> Self {
        Self {
            diagonal_in: 27.0,
            aspect: 4.0 / 3.0,
            corner_radius: 0.026,
            design_view_distance: 1.15,
            radius_x: 1.7,
            radius_y: 1.7,
            outer_flatness: 1.0,
            glass_thickness: 0.0135,
            glass_ior: 1.526,
            mask: MaskKind::Slot,
            mask_pitch: 0.00075,
            slot_pitch_y: 0.00072,
            slot_width: 0.24,
            slot_height: 0.74,
            q: 0.0125,
            q_grade: [0.0; 8],
            gun_spacing: 0.0065,
            deflection_deg: 110.0,
            anode_kv: 26.0,
            phosphor_depth: 2.5e-5,
            phosphor_fill: 0.62,
            overscan: 0.06,
            yoke_length: 0.085,
            lens_to_yoke: 0.115,
            yoke_windings: false,
        }
    }
}

impl TubeParams {
    /// Visible picture width.
    pub fn width(&self) -> f32 {
        self.diagonal_in * 0.0254 * self.aspect / (1.0 + self.aspect * self.aspect).sqrt()
    }
    /// Visible picture height.
    pub fn height(&self) -> f32 {
        self.width() / self.aspect
    }
    /// Distance from the deflection centre to the screen on axis. The rated
    /// angle applies at the raster corner, which sits back from the screen
    /// centre by the curvature sag.
    pub fn throw(&self) -> f32 {
        let half = (self.deflection_deg * 0.5).to_radians();
        let r = 1.0 + self.overscan;
        let (x, y) = (self.width() * 0.5 * r, self.height() * 0.5 * r);
        (x * x + y * y).sqrt() / half.tan() - self.z_in(x, y)
    }
    pub fn kx(&self) -> f32 {
        1.0 / self.radius_x.max(0.05)
    }
    pub fn ky(&self) -> f32 {
        if self.radius_y.is_finite() { 1.0 / self.radius_y.max(0.05) } else { 0.0 }
    }
    /// Inner glass surface height at (x, y). The screen centre is at z = 0.
    pub fn z_in(&self, x: f32, y: f32) -> f32 {
        -0.5 * (self.kx() * x * x + self.ky() * y * y)
    }
    /// Outer glass surface height at (x, y).
    pub fn z_out(&self, x: f32, y: f32) -> f32 {
        self.glass_thickness + self.z_in(x, y) / self.outer_flatness.max(0.2)
    }
    /// Shadow mask surface height at (x, y).
    pub fn z_mask(&self, x: f32, y: f32) -> f32 {
        self.z_in(x, y) - self.q * self.q_factor(x, y)
    }
    /// Local Q divided by Q at the centre.
    pub fn q_factor(&self, x: f32, y: f32) -> f32 {
        let (a, b) = (x * x, y * y);
        let g = &self.q_grade;
        1.0 + g[0] * a + g[1] * b + g[2] * a * b + g[3] * a * a + g[4] * b * b + g[5] * a * a * a + g[6] * b * b * b + g[7] * a * b * (a + b)
    }
    /// True when (x, y) lies inside the rounded tube face grown by `margin`.
    pub fn inside_face(&self, x: f32, y: f32, margin: f32) -> bool {
        let (hx, hy) = (self.width() * 0.5 + margin, self.height() * 0.5 + margin);
        let r = self.corner_radius + margin;
        let dx = (x.abs() - (hx - r)).max(0.0);
        let dy = (y.abs() - (hy - r)).max(0.0);
        x.abs() <= hx && y.abs() <= hy && dx * dx + dy * dy <= r * r
    }
    /// Screen triad pitch before Q is known, close enough to derive Q from.
    pub fn screen_pitch_nominal(&self) -> f32 {
        self.mask_pitch * 1.05
    }
    /// Screen triad pitch, enlarged from the mask pitch by the beam's divergence.
    pub fn screen_pitch(&self) -> f32 {
        let d = self.throw();
        self.mask_pitch * d / (d - self.q)
    }
    /// Half-size of the phosphor coated area.
    /// Half the height of a mask opening. A grille's slits run the full height.
    pub fn slot_half_height(&self) -> f32 {
        self.slot_pitch_y * 0.5 * if self.mask == MaskKind::ApertureGrille { 1.0 } else { self.slot_height }
    }

    /// Half-size of the screen light maps. Past the phosphor, because the light that spreads in the
    /// glass reaches the black border and the panel's edge too.
    pub fn map_half(&self) -> (f32, f32) {
        (self.width() * 0.5 + 0.006, self.height() * 0.5 + 0.006)
    }

    pub fn coated_half(&self) -> (f32, f32) {
        (self.width() * 0.5 + COATED_MARGIN, self.height() * 0.5 + COATED_MARGIN)
    }
}

/// The light besides the screen. Only one can be on. Neither has a model: each is
/// light alone, and uses no rays while it is off.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RoomLight {
    Off,
    Sun,
    Lamp,
}

/// Knobs that can change while the tube runs.
#[derive(Clone, Debug, PartialEq)]
pub struct LiveParams {
    // The gun. Contrast, brightness, the beam limiter and the video bandwidth belong to the
    // receiver's small-signal electronics: the host's, or the test chassis in crt_app.
    /// Drive (gain) of each gun, a service setting for grey-scale tracking.
    pub gun_gain: [f32; 3],
    /// Peak single-gun cathode current in amps at full drive.
    pub peak_current: f32,
    pub gamma: f32,
    /// Leaves the gun on during flyback, to show the retrace lines.
    pub show_retrace: bool,
    // Deflection controls.
    pub h_size: f32,
    pub v_size: f32,
    pub h_shift: f32,
    pub v_shift: f32,
    /// 1 is the correct S-capacitor, 0 is raw linear yoke current.
    pub s_correction: f32,
    /// 1 is the correct east-west and north-south raster correction.
    pub pincushion: f32,
    // Beam.
    /// Beam spot sigma at low current, metres.
    pub spot_sigma: f32,
    /// Spot blooming: extra sigma at peak current as a multiple of spot_sigma.
    pub spot_bloom: f32,
    /// Main lens beam radius, sets how much the spot grows when defocused.
    pub lens_sigma: f32,
    /// Static focus error. 1 is focused on the screen centre.
    pub focus: f32,
    /// Dynamic focus strength. 1 is a perfect focus for both axes across the screen.
    pub dynamic_focus: f32,
    /// EHT supply impedance in ohms. High current lowers the anode voltage.
    pub eht_impedance: f32,
    /// Dynamic convergence board. 1 is a perfectly set up board.
    pub dynamic_convergence: f32,
    /// Static misconvergence of the outer guns, radians.
    pub static_convergence: [f32; 2],
    /// Stray magnetic field in tesla (Earth field, nearby magnet).
    pub earth_field: [f32; 3],
    // Phosphor.
    pub persistence: f32,
    pub saturation: f32,
    /// Sideways spread of light scattering in the phosphor layer, sigma in metres.
    pub phosphor_scatter: f32,
    /// Mask thermal doming strength. 1 is a realistic steel mask.
    pub doming: f32,
    // Glass and cabinet.
    pub glass_tint: f32,
    pub bezel_albedo: [f32; 3],
    pub bezel_roughness: f32,
    pub room_light: f32,
    pub reflections: f32,
    // Light transport.
    /// Scatter in the eye or camera lens, the share of light spread as veiling glare.
    pub glare: f32,
    /// Fields of the picture the viewer's eye adds together, with equal weight. Two
    /// hold both interlaced fields. 0 shows raw single frames.
    pub eye_fields: f32,
    pub exposure: f32,
    pub xray: bool,
    /// What lights the set besides the screen.
    pub room_mode: RoomLight,
    /// Time of day for the sun, in hours.
    pub day_hour: f32,
    /// Which way the sun stands around the set, in degrees.
    pub sun_azimuth: f32,
    /// Strength of the screen's light on the plane and the set. 1 is the light the
    /// tube really sends out, which looks dim on a monitor that cannot show the screen
    /// at its real brightness. 2 stands in for an eye adapted to the dark.
    pub screen_light: f32,
    /// How fast the lamp's light pulses. A 60 Hz mains bulb really pulses at 120.
    pub lamp_hz: f32,
    /// Light a set shows at black, cd/m2. The guns never quite cut off, so a small
    /// beam current stays on during the picture and excites the phosphors.
    pub black_glow: f32,
    /// Electrons that bounce off the screen and the mask land elsewhere, as a haze.
    pub electron_scatter: bool,
    /// Draws scattered electrons' paths.
    pub show_scatter: bool,
    /// The yoke knocked off its factory position, in metres across the neck.
    pub yoke_shift: [f32; 2],
    /// The yoke turned round the neck, in degrees. Tilts the raster.
    pub yoke_rotation: f32,
    /// Four plaster walls around the set.
    pub room_walls: bool,
    /// Strength of the moire lines between the mask and the camera's pixels, 0 to 1.
    pub screen_moire: f32,
    /// Thin faint glow just outside the picture, 0 to 1. Adds nothing inside the picture.
    pub screen_edge_glow: f32,
    /// Sound by rays. Costs nothing unless something is playing.
    pub sound_on: bool,
    /// Something is playing. Set by the sound source, not a setting.
    pub sound_playing: bool,
    /// Centre of the listener's head.
    pub sound_head: [f32; 3],
    /// Head turned left, and tilted up, in degrees.
    pub sound_yaw: f32,
    pub sound_pitch: f32,
    /// Between the ears, through the head, in metres.
    pub sound_head_width: f32,
    /// The ears go where the camera goes.
    pub sound_follow_camera: bool,
    /// Carpet, curtains and furniture in the room, 0 bare to 1 well furnished.
    pub sound_softness: f32,
    pub sound_volume: f32,
    pub show_ears: bool,
    pub show_sound: bool,
    /// Which exact reflections to draw: 0 none, 1 to 3 that many bounces, 4 four or more, 5 all.
    pub show_echo_paths: u32,
    pub show_arrivals: bool,
    pub show_sound_graphs: bool,
    /// Which head: see `crt_audio::hrtf`.
    pub sound_head_set: usize,
    /// Ambisonic order of the room's first 80 ms, 0 to 5. Zero leaves direction out.
    pub sound_order: usize,
    /// Rays start at the head, with sound's reversibility, or else at the speakers.
    pub sound_from_ears: bool,
    /// The first mirror reflections are found exactly and heard through the head at their
    /// true direction, or else left to chance like the rest.
    pub sound_exact: bool,
    /// The first 80 ms are built from real echoes: three bounces exact, mirror paths from the
    /// rays one by one, and sparse arrivals for scattered sound. Off, it is all shaped noise.
    /// Most bounces of an exact reflection. Those with more are left to the rays.
    pub sound_bounces: u32,
    /// Echoes taken from the mirror paths the rays find.
    pub sound_traced: bool,
    /// The share of new paths kept for those echoes.
    pub sound_echo_share: f32,
    /// The fastest the sound's travel distance may change, in metres a second. Sound keeps its
    /// pitch at a walking pace, where a camera's speed would bend it. Direction doesn't wait.
    pub sound_ear_speed: f32,
    /// Sound that bends around the set's edges, as arrivals of their own.
    pub sound_edges: bool,
    /// How matte the outer face of the glass is, from clear to fully etched.
    pub screen_matte: f32,
    /// Glow round bright slots, as a share of the slot's own light at full brightness.
    /// Zero turns it off. Dim slots get none; see emit.comp.
    pub slot_glow: f32,
    /// Draw the phosphor on the screen by its exact share of each pixel, worked out per pixel
    /// in the camera pass, where a triad is 0.7 to 10 pixels wide. As many samples as it
    /// takes, for the cost of one: the stripes beat against the pixels the way a camera's
    /// sensor makes them, instead of the softer film.
    pub screen_exact_coverage: bool,
    /// For exact coverage and subpixel drawing: how much of a slow wave's brightness contrast is kept,
    /// from 0 (none: the even average) to 1 (all of it). See `waveKeep` in camera.comp.
    pub screen_wave_keep: f32,
    /// The same for the slow waves' colour changes: 0 none, 1 all of them.
    pub screen_wave_colour: f32,
    /// For exact coverage and subpixel drawing: fine vertical lines only. Rows are drawn even, and
    /// where a triad is under 2.5 pixels the stripes become plain lines a pixel apart with the
    /// stripes' own contrast, the same everywhere, so no rings can form. The two sliders above don't
    /// apply while it is on.
    pub screen_no_wide_waves: bool,
    /// Spot size follows the zoom. A spot much narrower than the scan line pitch beats against the
    /// mask's rows and columns, and from a distance that shows as waves and lozenges. With this on,
    /// the spot is `spot_sigma` where a triad is 4 pixels or less on the camera's image, and narrows
    /// smoothly (on a log scale) to `spot_sigma` x 0.10/0.42 where a triad is 16 pixels or more: at the
    /// default 0.42 mm, 0.10 mm up close. Measured where the camera looks on the screen.
    pub spot_follows_zoom: bool,
    /// Room at half resolution: the cabinet, the parts, the plane, the walls and the glass's
    /// reflections are shaded once per two by two pixels, and each pixel that sees the same
    /// surface (same object, depth within 2%, normal within 14 degrees) takes that. Edges, and
    /// everything that changes with the picture, stay per pixel.
    pub half_res_room: bool,
    /// Even brightness across columns. With a thin spot a scan line crosses one column's slots in
    /// the middle and the next column's (half a row away) on the bar between two slots, which lights
    /// only their ends, so columns alternate bright and dim. With this on, each column gets from the
    /// line what it would on average; the lit parts stay where they are and only their brightness
    /// changes (`beam.comp`). Little effect at the default spot.
    pub even_columns: bool,
    /// Draw the phosphor onto the display's own subpixels: 0 off, 1 RGB stripe, 2 BGR stripe,
    /// 3 RWBG (WOLED), 4 QD-OLED triangle (green on top, red and blue below). Each colour of the picture is worked out over its own subpixel's part
    /// of the pixel. Set by the host from the display; only right at a render size of 100%.
    pub subpixel_layout: u32,
    /// Sound from the back of the cones gets out through the shell.
    pub sound_leak: bool,
    /// How much of it, in dB against the worked out level.
    pub sound_leak_db: f32,
    /// Each fixed scatter slot keeps the paths that bring the most sound (reservoir resampling).
    pub sound_reuse: bool,
    /// For testing: new scatter paths every frame, kept by nobody.
    pub sound_path_roll: bool,
    /// The wave solver is heard through the head, from a sphere of points around it.
    pub sound_wave_head: bool,
    /// Makes the late sound as unlike between the ears as a diffuse room's is.
    pub sound_tail_spread: bool,
    /// The set's box shapes its speakers' sound by a pattern solved once as a wave.
    pub sound_cabinet_pattern: bool,
    /// The plastic case rings and radiates.
    pub sound_vibration: bool,
    /// The wave solver's walls absorb by frequency.
    pub sound_wave_walls: bool,
    /// The direct sound blends the nearest measured head filters.
    pub sound_blend_head: bool,
    /// Corrects the head filters for sound close to the head.
    pub sound_near_head: bool,
    /// The speaker's treble narrows as an oval cone's does.
    pub sound_oval: bool,
    /// The set's speakers sound like the small ones in a real CRT TV.
    pub sound_tv_speaker: bool,
    /// The bass goes through the GPU's wave solver instead of the rays.
    pub sound_wave: bool,
    /// Its level. At one it meets the sound above the crossover evenly.
    pub sound_bass_level: f32,
    /// Below this many Hz there is no bass at all.
    pub sound_lowest: f32,
    /// The level of the very low bass, around 60 Hz and under, in dB.
    pub sound_deep_db: f32,
    /// Which of `crt_audio::bass::GRIDS` it uses.
    pub sound_wave_grid: usize,
    /// The GPU traces the scattered part of the first 80 ms, not the CPU.
    pub sound_gpu_rest: bool,
    /// Fixed scatter points on the room's surfaces, with exact delays and directions.
    pub sound_points: bool,
    /// Sparse arrivals in place of smooth noise for the rest of the first 80 ms.
    pub sound_sparse: bool,
    /// Rays per frame for sound. Zero means the share of the budget.
    pub sound_rays: f32,
    /// How frosted the clear case is, 0 clear to 1 about as rough as frosted glass.
    pub case_frost: f32,
    /// What one wall of the clear case lets through, per channel.
    pub case_colour: [f32; 3],
    /// The front panel in the same plastic as the case.
    pub front_frosted: bool,
    /// Raises the electron haze so a checkerboard reads about 135:1, as measured on a real tube.
    pub haze_calibrated: bool,
    /// Floor and walls answer the phosphors and the lamp or sun by their real spectra.
    pub spectral_table: bool,
    /// A magnet near the set. It bends the beam, and magnetises the mask where it is strong.
    pub magnet_on: bool,
    /// Where it is, in metres from the middle of the screen. Positive z is in front.
    pub magnet_pos: [f32; 3],
    /// Its strength in A m2. A small neodymium magnet is about 3. Negative flips it.
    pub magnet_strength: f32,
    /// Draws the magnet and the rays that decide how much of it gets past the shield.
    pub show_magnet: bool,
    /// The degauss coil is running, clearing what the mask holds.
    pub degaussing: bool,
    /// In the X-ray view, each beam stops on the mask unless it finds a slot.
    pub xray_stops_on_mask: bool,
    /// Light trapped in the glass returns to the phosphor around bright areas.
    pub halation: bool,
    /// The screen lights and reflects in the panel's lip, by rays.
    pub ray_reflection: bool,
    /// Camera rays move inside the pixel each frame and average, while the camera holds still.
    pub edge_smoothing: bool,
}

/// The case's colour when it is left clear: very slightly warm-absorbing plastic.
pub const CASE_CLEAR: [f32; 3] = [0.968, 0.974, 0.978];

impl LiveParams {
    /// Defaults inside a host program, which owns the sound: the room's sound is off until the
    /// owner turns it on, so it adds nothing to the host's audio.
    pub fn hosted() -> Self {
        Self { sound_on: false, ..Self::default() }
    }
}

impl Default for LiveParams {
    fn default() -> Self {
        Self {
            gun_gain: [1.0, 1.0, 1.0],
            peak_current: 0.0014,
            gamma: 2.35,
            show_retrace: false,
            h_size: 0.925,
            v_size: 0.97,
            h_shift: 0.0,
            v_shift: 0.0,
            s_correction: 1.0,
            pincushion: 1.0,
            spot_sigma: 0.00042,
            spot_bloom: 0.0,
            lens_sigma: 0.00045,
            focus: 1.0,
            dynamic_focus: 0.93,
            eht_impedance: 1.2e6,
            dynamic_convergence: 0.985,
            static_convergence: [0.0, 0.0],
            earth_field: [0.0, 0.0, 0.0],
            persistence: 1.0,
            saturation: 1.0,
            phosphor_scatter: 0.00003,
            doming: 1.0,
            glass_tint: 1.0,
            bezel_albedo: [0.042, 0.042, 0.045],
            bezel_roughness: 0.6,
            room_light: 1.0,
            reflections: 1.0,
            glare: 0.04,
            eye_fields: 2.0,
            exposure: 2.0,
            xray: false,
            room_mode: RoomLight::Lamp,
            day_hour: 15.0,
            sun_azimuth: 25.0,
            screen_light: 7.5,
            lamp_hz: 60.0,
            black_glow: 0.3,
            halation: true,
            ray_reflection: true,
            electron_scatter: true,
            show_scatter: false,
            yoke_shift: [0.0, 0.0],
            yoke_rotation: 0.0,
            room_walls: true,
            screen_moire: 0.9,
            screen_edge_glow: 1.0,
            sound_on: true,
            sound_playing: false,
            sound_head: [0.0, 0.1, 1.8],
            sound_yaw: 0.0,
            sound_pitch: 0.0,
            sound_head_width: 0.175,
            sound_follow_camera: true,
            sound_softness: 0.5,
            sound_volume: 1.0,
            show_ears: false,
            show_sound: false,
            show_echo_paths: 0,
            show_arrivals: false,
            show_sound_graphs: false,
            sound_head_set: 2,
            sound_order: 5,
            sound_from_ears: true,
            sound_exact: true,
            sound_bounces: 12,
            sound_traced: true,
            sound_echo_share: 0.75,
            sound_ear_speed: 1.4,
            sound_edges: true,
            screen_matte: 0.0,
            slot_glow: 0.2,
            screen_exact_coverage: false,
            screen_wave_keep: 0.1,
            screen_wave_colour: 0.1,
            screen_no_wide_waves: false,
            spot_follows_zoom: true,
            half_res_room: false,
            even_columns: false,
            subpixel_layout: 0,
            sound_leak: true,
            sound_leak_db: 6.0,
            sound_reuse: true,
            sound_path_roll: false,
            sound_wave_head: true,
            sound_tail_spread: true,
            sound_cabinet_pattern: true,
            sound_vibration: true,
            sound_wave_walls: true,
            sound_blend_head: true,
            sound_near_head: true,
            sound_oval: true,
            sound_tv_speaker: true,
            sound_wave: true,
            sound_wave_grid: 0,
            sound_bass_level: 1.15,
            sound_lowest: 30.0,
            sound_deep_db: -17.0,
            sound_gpu_rest: true,
            sound_points: true,
            sound_sparse: true,
            sound_rays: 0.0,
            case_frost: 0.35,
            case_colour: CASE_CLEAR,
            front_frosted: false,
            haze_calibrated: true,
            spectral_table: true,
            magnet_on: false,
            magnet_pos: [0.1, 0.05, 0.12],
            magnet_strength: 3.0,
            show_magnet: false,
            degaussing: false,
            xray_stops_on_mask: false,
            edge_smoothing: true,
        }
    }
}
