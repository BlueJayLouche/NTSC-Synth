//! Fonts for the text modules: every font family installed on the computer
//! (scanned once, in the background on first use) plus two built-in
//! fallbacks, loaded as `fontdue` fonts and cached.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

/// Built-in families (always available, also when nothing is installed).
pub const BUILTIN_SANS: &str = "Ubuntu Light (built-in)";
pub const BUILTIN_MONO: &str = "Hack (built-in, monospace)";

/// A loaded face and whether it really is the bold / italic face asked for
/// (when not, the text module synthesises it).
#[derive(Clone)]
pub struct Face {
    pub font: Arc<fontdue::Font>,
    pub real_bold: bool,
    pub real_italic: bool,
    pub monospace: bool,
}

struct Store {
    db: fontdb::Database,
    families: Vec<String>,
    cache: HashMap<(String, bool, bool), Option<Face>>,
}

fn store() -> &'static Mutex<Store> {
    static S: OnceLock<Mutex<Store>> = OnceLock::new();
    S.get_or_init(|| {
        let mut db = fontdb::Database::new();
        db.load_system_fonts();
        let mut fam: Vec<String> = db.faces().filter_map(|f| f.families.first().map(|(n, _)| n.clone())).collect();
        fam.sort_by_key(|a| a.to_lowercase());
        fam.dedup();
        let mut families = vec![BUILTIN_SANS.to_string(), BUILTIN_MONO.to_string()];
        families.extend(fam);
        Mutex::new(Store { db, families, cache: HashMap::new() })
    })
}

/// All font family names (built-ins first, then installed ones A–Z).
pub fn families() -> Vec<String> {
    store().lock().unwrap().families.clone()
}

/// Start scanning the installed fonts in the background (so the first text
/// module or font menu doesn't wait for it).
pub fn preload() {
    std::thread::spawn(|| {
        let _ = store();
    });
}

fn builtin(bytes: &'static [u8], mono: bool) -> Option<Face> {
    let font = fontdue::Font::from_bytes(bytes, fontdue::FontSettings::default()).ok()?;
    Some(Face { font: Arc::new(font), real_bold: false, real_italic: false, monospace: mono })
}

/// The face of `family` closest to the style asked for (cached). Unknown
/// families fall back to the built-in sans.
pub fn face(family: &str, bold: bool, italic: bool) -> Face {
    let key = (family.to_string(), bold, italic);
    let mut s = store().lock().unwrap();
    if let Some(f) = s.cache.get(&key) {
        if let Some(f) = f {
            return f.clone();
        }
    } else {
        let loaded = if family == BUILTIN_MONO {
            builtin(epaint_default_fonts::HACK_REGULAR, true)
        } else if family == BUILTIN_SANS {
            builtin(epaint_default_fonts::UBUNTU_LIGHT, false)
        } else {
            let q = fontdb::Query {
                families: &[fontdb::Family::Name(family)],
                weight: if bold { fontdb::Weight::BOLD } else { fontdb::Weight::NORMAL },
                style: if italic { fontdb::Style::Italic } else { fontdb::Style::Normal },
                stretch: fontdb::Stretch::Normal,
            };
            s.db.query(&q).and_then(|id| {
                let info = s.db.face(id)?;
                let (real_bold, real_italic, mono) = (info.weight.0 >= 600, info.style != fontdb::Style::Normal, info.monospaced);
                let index = info.index;
                s.db.with_face_data(id, |data, _| {
                    let settings = fontdue::FontSettings { collection_index: index, ..Default::default() };
                    fontdue::Font::from_bytes(data, settings).ok()
                })
                .flatten()
                .map(|font| Face { font: Arc::new(font), real_bold: real_bold && bold, real_italic: real_italic && italic, monospace: mono })
            })
        };
        s.cache.insert(key.clone(), loaded);
        if let Some(Some(f)) = s.cache.get(&key) {
            return f.clone();
        }
    }
    drop(s);
    if family == BUILTIN_SANS {
        // cannot fail in practice (embedded font)
        return builtin(epaint_default_fonts::HACK_REGULAR, true).expect("built-in font");
    }
    face(BUILTIN_SANS, bold, italic)
}
