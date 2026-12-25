use std::{collections::BTreeSet, env, fmt::Write, fs, path::Path};

fn main() {
    if env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("none") {
        println!("cargo:rustc-link-arg-bin=bench=-Tlink.x");
    }
    let out = Path::new(&env::var("OUT_DIR").unwrap()).to_path_buf();
    let mut tables = Vec::new();
    for name in ["limits.toml", "protocol.toml"] {
        println!("cargo:rerun-if-changed={name}");
        tables.extend(fs::read(name).unwrap_or_else(|e| panic!("read {name}: {e}")));
    }
    let limits = fs::read("limits.toml").unwrap();
    let protocol = fs::read("protocol.toml").unwrap();
    // The board reports this so the dashboard can refuse a stale build.
    let mut code = format!("pub const CRC: u32 = {};\n", crc32(&tables));
    code.push_str(&numbers("limits.toml", &limits));
    fs::write(out.join("limits.rs"), code).unwrap();
    fs::write(out.join("protocol.rs"), positions(&protocol)).unwrap();
}

enum Value {
    Number(&'static str, String),
    Numbers(&'static str, Vec<String>),
    Names(Vec<String>),
}

/// Read the TOML subset both files use: [sections] of key = number, a list
/// of numbers of one kind or a list of quoted names. Lists may span lines.
/// Anything else stops the build, so the dashboard's TOML reader and this
/// one can never disagree.
fn parse(file: &str, raw: &[u8]) -> Vec<(String, Vec<(String, Value)>)> {
    let text = std::str::from_utf8(raw).unwrap_or_else(|_| panic!("{file} must be UTF-8"));
    let mut sections: Vec<(String, Vec<(String, Value)>)> = Vec::new();
    let mut seen = BTreeSet::new();
    let mut lines = text.lines().enumerate();
    while let Some((n, line)) = lines.next() {
        let fail = |why: &str| -> ! { panic!("{file} line {}: {why}: {line}", n + 1) };
        let code = strip(line);
        if code.is_empty() {
            continue;
        }
        if let Some(name) = code.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
            if !identifier(name) || !seen.insert(name.to_string()) {
                fail("expected a new [section]");
            }
            sections.push((name.to_string(), Vec::new()));
            continue;
        }
        let Some((key, value)) = code.split_once('=') else {
            fail("expected key = value")
        };
        let (key, mut value) = (key.trim().to_string(), value.trim().to_string());
        let Some((_, entries)) = sections.last_mut() else {
            fail("expected a [section] first")
        };
        if !identifier(&key) || entries.iter().any(|(k, _)| *k == key) {
            fail("expected a new key");
        }
        if value.starts_with('[') {
            while !value.ends_with(']') {
                let Some((_, more)) = lines.next() else {
                    fail("unterminated list")
                };
                value.push(' ');
                value.push_str(strip(more));
            }
            let items: Vec<String> = value[1..value.len() - 1]
                .split(',')
                .map(|x| x.trim().to_string())
                .filter(|x| !x.is_empty())
                .collect();
            if items.is_empty() {
                fail("expected a non-empty list");
            }
            let names: Option<Vec<String>> = items
                .iter()
                .map(|x| {
                    x.strip_prefix('"')
                        .and_then(|x| x.strip_suffix('"'))
                        .filter(|x| identifier(x))
                        .map(str::to_string)
                })
                .collect();
            if let Some(names) = names {
                if names.iter().collect::<BTreeSet<_>>().len() != names.len() {
                    fail("repeated name");
                }
                entries.push((key, Value::Names(names)));
                continue;
            }
            let kind = number(&items[0]).unwrap_or_else(|| fail("expected numbers or names"));
            if items.iter().any(|x| number(x) != Some(kind)) {
                fail("expected numbers of one kind");
            }
            entries.push((key, Value::Numbers(kind, items)));
        } else {
            let kind = number(&value).unwrap_or_else(|| fail("expected a number"));
            entries.push((key, Value::Number(kind, value)));
        }
    }
    sections
}

/// One module per section with a constant per key.
fn numbers(file: &str, raw: &[u8]) -> String {
    let mut out = String::new();
    for (section, entries) in parse(file, raw) {
        writeln!(out, "pub mod {section} {{").unwrap();
        for (key, value) in entries {
            let name = key.to_uppercase();
            match value {
                Value::Number(kind, v) => writeln!(out, "    pub const {name}: {kind} = {v};"),
                Value::Numbers(kind, v) => writeln!(
                    out,
                    "    pub const {name}: [{kind}; {}] = [{}];",
                    v.len(),
                    v.join(", ")
                ),
                Value::Names(_) => panic!("{file} [{section}] {key}: expected numbers"),
            }
            .unwrap();
        }
        out.push_str("}\n");
    }
    out
}

/// One module per section: the position of each named field, counted through
/// all of the section's lists, and their total. Compile the wire scales too.
fn positions(raw: &[u8]) -> String {
    let mut out = String::new();
    for (section, entries) in parse("protocol.toml", raw) {
        writeln!(out, "pub mod {section} {{").unwrap();
        if section == "scale" {
            for (key, value) in entries {
                let Value::Number(_, scale) = value else {
                    panic!("protocol.toml [scale] {key}: expected a number");
                };
                writeln!(
                    out,
                    "    pub const {}: f32 = {scale}_f32;",
                    key.to_uppercase()
                )
                .unwrap();
            }
            out.push_str("}\n");
            continue;
        }
        let mut len = 0;
        for (key, value) in entries {
            let Value::Names(names) = value else {
                panic!("protocol.toml [{section}] {key}: expected names");
            };
            for name in names {
                writeln!(out, "    pub const {}: usize = {len};", name.to_uppercase()).unwrap();
                len += 1;
            }
        }
        writeln!(out, "    pub const LEN: usize = {len};\n}}").unwrap();
    }
    out
}

fn strip(line: &str) -> &str {
    line.split('#').next().unwrap().trim()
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
