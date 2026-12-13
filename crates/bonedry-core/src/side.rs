//! Left/right side names, flipped by Blender's rules (blenlib `BLI_string_flip_side_name`):
//! a final `l/r/L/R` after a separator (`.`, `_`, `-`, space), a leading one before a separator,
//! or the word `left`/`right` (any case) at the start or end. A `.123` number suffix is kept.
//! Shared by `mirror_bones` and the clip mirrors so every operator agrees on what a side is.

/// Body side named by a link or bone name.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    Left,
    Right,
}

impl Side {
    #[must_use]
    pub fn opposite(self) -> Self {
        match self {
            Self::Left => Self::Right,
            Self::Right => Self::Left,
        }
    }
}

fn is_sep(b: u8) -> bool {
    matches!(b, b'.' | b' ' | b'-' | b'_')
}

fn flip_letter(b: u8) -> Option<(Side, &'static str)> {
    match b {
        b'l' => Some((Side::Left, "r")),
        b'r' => Some((Side::Right, "l")),
        b'L' => Some((Side::Left, "R")),
        b'R' => Some((Side::Right, "L")),
        _ => None,
    }
}

/// The side `name` is on and its twin's name, or `None` for a centre name.
#[must_use]
pub fn flip_side(name: &str) -> Option<(Side, String)> {
    // Keep a Blender duplicate number such as `.001` out of the side test.
    let (stem, number) = match name.rfind('.') {
        Some(i) if name.as_bytes().last().is_some_and(u8::is_ascii_digit)
            && name.as_bytes().get(i + 1).is_some_and(u8::is_ascii_digit) =>
        {
            name.split_at(i)
        }
        _ => (name, ""),
    };
    let b = stem.as_bytes();
    let len = b.len();
    if name.len() < 3 || len < 2 {
        return None;
    }
    // `hand.L`, `hand_r`, `hand-L`, `hand L`
    if is_sep(b[len - 2]) {
        if let Some((side, rep)) = flip_letter(b[len - 1]) {
            return Some((side, format!("{}{rep}{number}", &stem[..len - 1])));
        }
    }
    // `L.hand`, `r_hand`
    if is_sep(b[1]) {
        if let Some((side, rep)) = flip_letter(b[0]) {
            return Some((side, format!("{rep}{}{number}", &stem[1..])));
        }
    }
    // `leftHand`, `Hand_Right`, `RIGHThand`: only the first match of each word counts.
    if len > 5 {
        let lower = stem.to_ascii_lowercase();
        for (word, side, lc, cap, up) in [
            ("right", Side::Right, "left", "Left", "LEFT"),
            ("left", Side::Left, "right", "Right", "RIGHT"),
        ] {
            if let Some(i) = lower.find(word) {
                if i == 0 || i == len - word.len() {
                    let rep = if b[i].is_ascii_lowercase() {
                        lc
                    } else if b[i + 1].is_ascii_uppercase() {
                        up
                    } else {
                        cap
                    };
                    let rest = &stem[i + word.len()..];
                    return Some((side, format!("{}{rep}{rest}{number}", &stem[..i])));
                }
            }
        }
    }
    None
}

/// The twin's name (`hand.L` -> `hand.R`), or `None` for a centre name.
#[must_use]
pub fn flip_side_name(name: &str) -> Option<String> {
    flip_side(name).map(|(_, n)| n)
}

/// Read a side tag such as `"_L"`, `".R"`, `"L"`, `"left"` or `"Right"`.
#[must_use]
pub fn parse_side(tag: &str) -> Option<Side> {
    match tag {
        "l" | "L" => Some(Side::Left),
        "r" | "R" => Some(Side::Right),
        _ => flip_side(&format!("bone{tag}")).map(|(s, _)| s),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flips_like_blender() {
        let cases = [
            ("hand.L", Some("hand.R")),
            ("hand_r", Some("hand_l")),
            ("hand-L", Some("hand-R")),
            ("hand L", Some("hand R")),
            ("upper_arm_L", Some("upper_arm_R")),
            ("thumb.01.L", Some("thumb.01.R")),
            ("hand.L.001", Some("hand.R.001")),
            ("_L.001", Some("_R.001")),
            ("L.hand", Some("R.hand")),
            ("r_hand", Some("l_hand")),
            ("leftHand", Some("rightHand")),
            ("LeftHand", Some("RightHand")),
            ("LEFTHAND", Some("RIGHTHAND")),
            ("hand_Right", Some("hand_Left")),
            ("handright", Some("handleft")),
            // Centre names.
            ("hips", None),
            ("apron_l_01", None),
            ("spine.001", None),
            (".L", None),
            ("eyelid", None),
            ("brightness", None),
            // Blender tests only the first "right": in the middle, so no flip.
            ("brightright", None),
        ];
        for (name, want) in cases {
            assert_eq!(flip_side_name(name).as_deref(), want, "{name}");
        }
        assert_eq!(flip_side("thigh.L").unwrap().0, Side::Left);
        assert_eq!(flip_side("RightFoot").unwrap().0, Side::Right);
    }

    #[test]
    fn flip_is_its_own_inverse() {
        for n in ["hand.L", "r_hand", "leftHand", "LEFT_eye", "toe-R.002"] {
            let twin = flip_side_name(n).unwrap();
            assert_eq!(flip_side_name(&twin).as_deref(), Some(n));
        }
    }

    #[test]
    fn parses_side_tags() {
        for (t, s) in [("_L", Side::Left), (".R", Side::Right), ("L", Side::Left), ("left", Side::Left), ("Right", Side::Right)] {
            assert_eq!(parse_side(t), Some(s), "{t}");
        }
        assert_eq!(parse_side("_X"), None);
        assert_eq!(parse_side(""), None);
    }
}
