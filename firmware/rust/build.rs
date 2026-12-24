use std::{collections::BTreeSet, env, fmt::Write, fs, path::Path};

fn main() {
    if env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("none") {
        println!("cargo:rustc-link-arg-bin=bench=-Tlink.x");
    }
    println!("cargo:rerun-if-changed=limits.toml");
    let raw = fs::read("limits.toml").expect("read limits.toml");
    let out = Path::new(&env::var("OUT_DIR").unwrap()).join("limits.rs");
    fs::write(out, generate(&raw)).unwrap();
}

/// Compile limits.toml into one module per section. Accept only what the
/// dashboard's TOML reader would read identically: integers, decimals and
/// single-line arrays of either. Anything else stops the build.
fn generate(raw: &[u8]) -> String {
    let text = std::str::from_utf8(raw).expect("limits.toml must be UTF-8");
    let mut out = format!("pub const CRC: u32 = {};\n", crc32(raw));
    let mut section: Option<String> = None;
    let mut sections = BTreeSet::new();
    let mut keys = BTreeSet::new();
    for (n, line) in text.lines().enumerate() {
        let fail = |why: &str| -> ! { panic!("limits.toml line {}: {why}: {line}", n + 1) };
        let code = line.split('#').next().unwrap().trim();
        if code.is_empty() {
            continue;
        }
        if let Some(name) = code.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
            if !identifier(name) || !sections.insert(name.to_string()) {
                fail("expected a new [section]");
            }
            if section.is_some() {
                out.push_str("}\n");
            }
            writeln!(out, "pub mod {name} {{").unwrap();
            section = Some(name.to_string());
            keys.clear();
            continue;
        }
        let Some((key, value)) = code.split_once('=') else {
            fail("expected key = value")
        };
        let (key, value) = (key.trim(), value.trim());
        if section.is_none() || !identifier(key) || !keys.insert(key.to_string()) {
            fail("expected a new key inside a section");
        }
        let name = key.to_uppercase();
        let literal = if let Some(items) = value.strip_prefix('[').and_then(|s| s.strip_suffix(']'))
        {
            let items: Vec<_> = items.split(',').map(str::trim).collect();
            let kind = number(items[0]).unwrap_or_else(|| fail("expected numbers"));
            if items.iter().any(|x| number(x) != Some(kind)) {
                fail("expected numbers of one kind");
            }
            format!("[{kind}; {}] = [{}]", items.len(), items.join(", "))
        } else {
            let kind = number(value).unwrap_or_else(|| fail("expected a number"));
            format!("{kind} = {value}")
        };
        writeln!(out, "    pub const {name}: {literal};").unwrap();
    }
    if section.is_some() {
        out.push_str("}\n");
    }
    out
}

fn identifier(s: &str) -> bool {
    s.starts_with(|c: char| c.is_ascii_lowercase())
        && s.chars()
            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_')
}

/// i32 for integers, f32 for decimals with digits on both sides of the point.
fn number(s: &str) -> Option<&'static str> {
    let digits = s.strip_prefix('-').unwrap_or(s);
    let all = |p: &str| !p.is_empty() && p.bytes().all(|b| b.is_ascii_digit());
    match digits.split_once('.') {
        None if all(digits) => s.parse::<i32>().ok().map(|_| "i32"),
        Some((a, b)) if all(a) && all(b) => Some("f32"),
        _ => None,
    }
}

/// zlib's CRC-32, the same value as Python's zlib.crc32.
fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &byte in bytes {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xedb8_8320 & (crc & 1).wrapping_neg());
        }
    }
    !crc
}
