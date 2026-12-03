//! Signals to listen to the room with, on the two speakers.

/// What the speakers play when there is no programme.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum TestSound {
    /// A click on each speaker in turn: echoes and left against right.
    Clicks,
    /// Bursts of pink noise on each speaker in turn.
    Noise,
    /// A plucked note on each speaker in turn.
    Pluck,
}

impl TestSound {
    pub const ALL: [TestSound; 3] = [TestSound::Clicks, TestSound::Noise, TestSound::Pluck];
    pub fn name(self) -> &'static str {
        match self {
            TestSound::Clicks => "Clicks, left then right",
            TestSound::Noise => "Noise bursts, left then right",
            TestSound::Pluck => "Plucked note, left then right",
        }
    }
}

/// Makes a test sound, sample by sample.
pub struct TestPlayer {
    sound: TestSound,
    rate: f32,
    n: u64,
    seed: u32,
    pink: [f32; 3],
    delay: Vec<f32>,
    at: usize,
    last: f32,
}

impl TestPlayer {
    pub fn new(sound: TestSound, rate: f32) -> Self {
        Self { sound, rate, n: 0, seed: 22222, pink: [0.0; 3], delay: vec![0.0; (rate / 196.0) as usize], at: 0, last: 0.0 }
    }

    fn white(&mut self) -> f32 {
        self.seed ^= self.seed << 13;
        self.seed ^= self.seed >> 17;
        self.seed ^= self.seed << 5;
        self.seed as f32 / u32::MAX as f32 * 2.0 - 1.0
    }

    /// The next left and right speaker samples.
    pub fn next(&mut self) -> [f32; 2] {
        let period = (self.rate * 1.5) as u64;
        let slot = self.n % (period * 2);
        let side = (slot >= period) as usize;
        let t = slot % period;
        self.n += 1;
        let v = match self.sound {
            TestSound::Clicks => {
                if t < 4 {
                    0.9
                } else {
                    0.0
                }
            }
            TestSound::Noise => {
                let w = self.white();
                self.pink[0] = 0.997 * self.pink[0] + 0.03 * w;
                self.pink[1] = 0.963 * self.pink[1] + 0.3 * w;
                self.pink[2] = 0.57 * self.pink[2] + 1.0 * w;
                let edge = (t as f32 / (self.rate * 0.01)).min(1.0) * ((self.rate * 0.3 - t as f32) / (self.rate * 0.01)).clamp(0.0, 1.0);
                (self.pink[0] + self.pink[1] + self.pink[2] * 0.3) * 0.12 * edge
            }
            TestSound::Pluck => {
                // Karplus and Strong's plucked string.
                if t == 0 {
                    for k in 0..self.delay.len() {
                        self.delay[k] = self.white() * 0.5;
                    }
                }
                let next = (self.at + 1) % self.delay.len();
                let v = 0.5 * (self.delay[self.at] + self.delay[next]) * 0.996;
                self.delay[self.at] = v;
                self.at = next;
                self.last = v;
                v
            }
        };
        let mut out = [0.0; 2];
        out[side] = v;
        out
    }
}
