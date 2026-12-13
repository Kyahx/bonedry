//! Left/right side names, with Blender's rules (`BLI_string_flip_side_name`, blenlib `string_utils.cc`):
//! a trailing `.NNN` number is kept aside; then `<sep>L` / `<sep>R` at the end, `L<sep>` / `R<sep>` at the
//! start (separators `.`, space, `-`, `_`; case kept), else the words `left` / `right` at the start or end
//! (any case; the replacement copies the case style).

/// Side of a bone or track name.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    Left,
    Right,
}

impl Side {
    /// Parse a side marker as written in a script: `"_L"`, `".L"`, `"L"`, `"left"`, `"Right"`, ...
    #[must_use]
    pub fn from_marker(marker: &str) -> Option<Self> {
        let m = marker.trim_matches(is_sep).to_ascii_lowercase();
        match m.as_str() {
            "l" | "left" => Some(Side::Left),
            "r" | "right" => Some(Side::Right),
            _ => None,
        }
    }
}

fn is_sep(c: char) -> bool {
    matches!(c, '.' | ' ' | '-' | '_')
}

fn flip_letter(c: char) -> Option<(char, Side)> {
    match c {
        'l' => Some(('r', Side::Left)),
        'r' => Some(('l', Side::Right)),
        'L' => Some(('R', Side::Left)),
        'R' => Some(('L', Side::Right)),
        _ => None,
    }
}

/// Split off a trailing `.NNN` number (kept as is).
fn split_number(name: &str) -> (&str, &str) {
    if let Some(dot) = name.rfind('.') {
        let tail = &name[dot + 1..];
        if !tail.is_empty() && tail.bytes().all(|b| b.is_ascii_digit()) {
            return (&name[..dot], &name[dot..]);
        }
    }
    (name, "")
}

fn match_case(word: &str, like: &str) -> String {
    if like.chars().all(|c| c.is_ascii_uppercase()) {
        word.to_ascii_uppercase()
    } else if like.starts_with(|c: char| c.is_ascii_uppercase()) {
        let mut s = word.to_string();
        s[..1].make_ascii_uppercase();
        s
    } else {
        word.to_string()
    }
}

/// The side a name is on, and its name on the other side.
#[must_use]
pub fn side_and_flip(name: &str) -> Option<(Side, String)> {
    if name.chars().count() < 3 || !name.is_ascii() {
        return None;
    }
    let (body, number) = split_number(name);
    let b = body.as_bytes();
    let n = b.len();
    if n >= 2 && is_sep(b[n - 2] as char) {
        if let Some((to, side)) = flip_letter(b[n - 1] as char) {
            return Some((side, format!("{}{to}{number}", &body[..n - 1])));
        }
    }
    if n >= 2 && is_sep(b[1] as char) {
        if let Some((to, side)) = flip_letter(b[0] as char) {
            return Some((side, format!("{to}{}{number}", &body[1..])));
        }
    }
    if n > 5 {
        let lower = body.to_ascii_lowercase();
        // Blender tests only the first match of each word: at the start or at the end.
        for (word, other, side) in [("right", "left", Side::Right), ("left", "right", Side::Left)] {
            let w = word.len();
            let at = lower.find(word);
            if at == Some(0) {
                let rep = match_case(other, &body[..w]);
                return Some((side, format!("{rep}{}{number}", &body[w..])));
            }
            if at == Some(n - w) {
                let rep = match_case(other, &body[n - w..]);
                return Some((side, format!("{}{rep}{number}", &body[..n - w])));
            }
        }
    }
    None
}

/// `name` with its side flipped (`thigh.L` -> `thigh.R`, `leftFoot` -> `rightFoot`); unchanged if it has no side.
#[must_use]
pub fn flip_side_name(name: &str) -> String {
    side_and_flip(name).map_or_else(|| name.to_string(), |(_, f)| f)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blender_side_name_rules() {
        for (a, b) in [
            ("thigh_L", "thigh_R"),
            ("thigh.R", "thigh.L"),
            ("f_index.01.L", "f_index.01.R"),
            ("hand.l.001", "hand.r.001"),
            ("L_arm", "R_arm"),
            ("arm-l", "arm-r"),
            ("leftFoot", "rightFoot"),
            ("RightHand", "LeftHand"),
            ("shoulder_LEFT", "shoulder_RIGHT"),
            ("spine", "spine"),
            ("hips", "hips"),
            ("f_index.01", "f_index.01"),
            ("ball", "ball"),
            // Only the first "right" counts, and here it is in the middle: no flip (Blender).
            ("brightright", "brightright"),
        ] {
            assert_eq!(flip_side_name(a), b, "{a}");
        }
        assert_eq!(side_and_flip("eye.L").map(|s| s.0), Some(Side::Left));
        assert_eq!(side_and_flip("eye_R").map(|s| s.0), Some(Side::Right));
        assert_eq!(Side::from_marker("_L"), Some(Side::Left));
        assert_eq!(Side::from_marker(".R"), Some(Side::Right));
        assert_eq!(Side::from_marker("left"), Some(Side::Left));
        assert_eq!(Side::from_marker("x"), None);
    }
}
