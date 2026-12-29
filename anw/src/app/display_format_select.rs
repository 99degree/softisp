//! Runtime display output pattern selection.
//!
//! Precedence matches [`super::engine_select`] and [`super::profile_select`]:
//! the plain marker file first (`echo rgba > /sdcard/download/softisp-display-format`),
//! then `SOFTISP_DISPLAY_FORMAT` (environment) or
//! `debug.softisp.display_format` (Android property). The value is a number
//! `0`-`5` (`0`=rgba, `1`=bgra, `2`=argb, `3`=abgr, `4`=rgbx, `5`=xrgb) or
//! the pattern name, matched case-insensitively. With neither set — or with
//! an unknown value — the result is [`DisplayPattern::Bgra`], the layout
//! every engine emitted before the pattern existed: a typo never changes the
//! preview, it only fails to change it.

use cam_isp::blocks::DisplayPattern;

/// File naming the display pattern to use, see [`configured_pattern`].
const DISPLAY_FORMAT_FILE: &str = "/sdcard/download/softisp-display-format";
/// The flag pair behind the marker file, for the log line.
const DISPLAY_FORMAT_FLAG: &str = "SOFTISP_DISPLAY_FORMAT/debug.softisp.display_format";

/// Resolve the configured display pattern.
///
/// An unknown value is ignored with a warning: a typo must never leave the
/// preview without a pattern.
pub(super) fn configured_pattern() -> DisplayPattern {
    let marker = std::fs::read_to_string(DISPLAY_FORMAT_FILE).ok();
    let flag = crate::runtime_config::DISPLAY_FORMAT.value();
    let Some((value, source)) = resolve_pattern_source(marker.as_deref(), flag.as_deref()) else {
        return DisplayPattern::default();
    };
    match parse_pattern(&value) {
        Some(pattern) => pattern,
        None => {
            log::warn!(
                "ignoring unknown display format '{value}' from {source}; keeping {}",
                DisplayPattern::default().name()
            );
            DisplayPattern::default()
        }
    }
}

/// Pure precedence helper: a non-empty marker-file value wins over the flag.
///
/// Returns the trimmed value and its source, or `None` when neither is set.
fn resolve_pattern_source(
    marker: Option<&str>,
    flag: Option<&str>,
) -> Option<(String, &'static str)> {
    if let Some(value) = marker.map(str::trim).filter(|value| !value.is_empty()) {
        return Some((value.to_owned(), DISPLAY_FORMAT_FILE));
    }
    let value = flag.map(str::trim).filter(|value| !value.is_empty())?;
    Some((value.to_owned(), DISPLAY_FORMAT_FLAG))
}

/// Parse a pattern value case-insensitively: a number `0`-`5` or a name.
fn parse_pattern(value: &str) -> Option<DisplayPattern> {
    DisplayPattern::parse(value)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn marker_file_wins_over_the_flag() {
        let resolved = resolve_pattern_source(Some("rgba\n"), Some("1"));
        assert_eq!(resolved, Some(("rgba".to_owned(), DISPLAY_FORMAT_FILE)));
    }

    #[test]
    fn flag_is_used_without_a_marker() {
        let resolved = resolve_pattern_source(None, Some("  argb "));
        assert_eq!(resolved, Some(("argb".to_owned(), DISPLAY_FORMAT_FLAG)));
    }

    #[test]
    fn blank_values_are_ignored() {
        assert_eq!(
            resolve_pattern_source(Some("  \n"), Some("xrgb")),
            Some(("xrgb".to_owned(), DISPLAY_FORMAT_FLAG))
        );
        assert_eq!(resolve_pattern_source(Some(""), None), None);
        assert_eq!(resolve_pattern_source(None, Some(" ")), None);
        assert_eq!(resolve_pattern_source(None, None), None);
    }

    #[test]
    fn numbers_and_names_parse_case_insensitively() {
        for (value, expected) in [
            ("0", DisplayPattern::Rgba),
            ("1", DisplayPattern::Bgra),
            ("2", DisplayPattern::Argb),
            ("3", DisplayPattern::Abgr),
            ("4", DisplayPattern::Rgbx),
            ("5", DisplayPattern::Xrgb),
            ("rgba", DisplayPattern::Rgba),
            ("BGRA", DisplayPattern::Bgra),
            ("Argb", DisplayPattern::Argb),
            ("ABGR", DisplayPattern::Abgr),
            ("rgbx", DisplayPattern::Rgbx),
            ("XRGB", DisplayPattern::Xrgb),
        ] {
            assert_eq!(parse_pattern(value), Some(expected), "{value}");
        }
    }

    #[test]
    fn unknown_values_do_not_parse() {
        for value in ["", "6", "-1", "nope", "rgb", "x"] {
            assert_eq!(parse_pattern(value), None, "{value}");
        }
    }
}
