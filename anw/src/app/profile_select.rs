//! Runtime ISP pipeline profile selection.
//!
//! Precedence matches [`super::engine_select`]: the plain marker file first
//! (`echo LITE > /sdcard/download/softisp-profile`), then `SOFTISP_PROFILE`
//! (environment) or `debug.softisp.profile` (Android property). With neither
//! set, [`default_profile`] picks the baseline: FUSED for every engine that can
//! run it, demoted to YUV without RAW and to LITE on tract.

use cam_isp::profile::PipelineProfile;

/// File naming the profile to run, see [`configured_profile`].
const PROFILE_FILE: &str = "/sdcard/download/softisp-profile";
/// The flag pair behind the marker file, for the log line.
const PROFILE_FLAG: &str = "SOFTISP_PROFILE/debug.softisp.profile";

/// The requested profile and where its name came from, for the log line.
pub(super) struct RequestedProfile {
    pub(super) profile: PipelineProfile,
    pub(super) source: &'static str,
}

/// Resolve the runtime profile override, if any.
///
/// An unknown name is ignored with a warning: a typo must never leave the
/// preview without a profile.
pub(super) fn configured_profile() -> Option<RequestedProfile> {
    let marker = std::fs::read_to_string(PROFILE_FILE).ok();
    let flag = crate::runtime_config::PROFILE.value();
    let (name, source) = resolve_profile_name(marker.as_deref(), flag.as_deref())?;
    match parse_profile_name(&name) {
        Some(profile) => Some(RequestedProfile { profile, source }),
        None => {
            log::warn!("ignoring unknown profile '{name}' from {source}; keeping the default");
            None
        }
    }
}

/// Whether `profile` can run on the engine named `engine_name`.
///
/// tract executes the composed graph exactly as written, so it can only take
/// primitive chains: FUSED and UNIFIED emit `isp.*` custom ops that only MNN
/// (or burn's lowering of them) can run. LITE is the primitive chain tract's
/// type inference is validated on, and YUV is the primitive profile the auto
/// default itself hands tract on a camera without RAW. MED, HEAVY and PRO are
/// primitive too, but no tract run has validated their longer chains, so they
/// stay out until one does. Every other engine accepts every profile.
pub(super) fn profile_runs_on_engine(profile: PipelineProfile, engine_name: &str) -> bool {
    if !engine_name.starts_with("tract") {
        return true;
    }
    matches!(profile.label, "LITE" | "YUV")
}

/// The baseline profile for `engine_name` on a camera with or without RAW.
///
/// FUSED is the canonical default for every engine. It is demoted only when
/// required:
/// - a camera without RAW only produces YUV, so the YUV pipeline is the only
///   one that can consume it;
/// - an engine that cannot execute FUSED's `isp.*` custom ops (opset_mode 2)
///   keeps the primitive LITE chain it is validated on.
///
/// The reason is `Some` exactly when the result is a demotion from FUSED, so
/// the caller can log why.
pub(super) fn default_profile(
    engine_name: &str,
    has_raw: bool,
) -> (PipelineProfile, Option<&'static str>) {
    if !has_raw {
        return (
            PipelineProfile::YUV,
            Some("camera has no RAW support (YUV only)"),
        );
    }
    if !profile_runs_on_engine(PipelineProfile::FUSED, engine_name) {
        return (
            PipelineProfile::LITE,
            Some("engine cannot execute the fused isp.* graph"),
        );
    }
    (PipelineProfile::FUSED, None)
}

/// Apply a requested override to `default`.
///
/// An override the engine can run wins over the default; an incompatible one
/// is refused and handed back to the caller (for its warning) so the engine is
/// never given a chain it cannot execute.
pub(super) fn apply_override(
    default: PipelineProfile,
    engine_name: &str,
    requested: Option<PipelineProfile>,
) -> (PipelineProfile, Option<PipelineProfile>) {
    match requested {
        Some(profile) if profile_runs_on_engine(profile, engine_name) => (profile, None),
        Some(profile) => (default, Some(profile)),
        None => (default, None),
    }
}

/// Pure precedence helper: a non-empty marker-file value wins over the flag.
///
/// Returns the trimmed name and its source, or `None` when neither is set.
fn resolve_profile_name(
    marker: Option<&str>,
    flag: Option<&str>,
) -> Option<(String, &'static str)> {
    if let Some(name) = marker.map(str::trim).filter(|name| !name.is_empty()) {
        return Some((name.to_owned(), PROFILE_FILE));
    }
    let name = flag.map(str::trim).filter(|name| !name.is_empty())?;
    Some((name.to_owned(), PROFILE_FLAG))
}

/// Parse a profile name case-insensitively.
fn parse_profile_name(name: &str) -> Option<PipelineProfile> {
    match name.trim().to_ascii_uppercase().as_str() {
        "FUSED" => Some(PipelineProfile::FUSED),
        "LITE" => Some(PipelineProfile::LITE),
        "HEAVY" => Some(PipelineProfile::HEAVY),
        "MED" => Some(PipelineProfile::MED),
        "PRO" => Some(PipelineProfile::PRO),
        "UNIFIED" => Some(PipelineProfile::UNIFIED),
        "YUV" => Some(PipelineProfile::YUV),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn marker_file_wins_over_the_flag() {
        let resolved = resolve_profile_name(Some("LITE\n"), Some("FUSED"));
        assert_eq!(resolved, Some(("LITE".to_owned(), PROFILE_FILE)));
    }

    #[test]
    fn flag_is_used_without_a_marker() {
        let resolved = resolve_profile_name(None, Some("  heavy "));
        assert_eq!(resolved, Some(("heavy".to_owned(), PROFILE_FLAG)));
    }

    #[test]
    fn blank_values_are_ignored() {
        assert_eq!(
            resolve_profile_name(Some("  \n"), Some("PRO")),
            Some(("PRO".to_owned(), PROFILE_FLAG))
        );
        assert_eq!(resolve_profile_name(Some(""), None), None);
        assert_eq!(resolve_profile_name(None, Some(" ")), None);
        assert_eq!(resolve_profile_name(None, None), None);
    }

    #[test]
    fn every_accepted_name_parses_case_insensitively() {
        for (name, label) in [
            ("fused", "FUSED"),
            ("Lite", "LITE"),
            ("HEAVY", "HEAVY"),
            ("med", "MED"),
            ("Pro", "PRO"),
            ("unified", "UNIFIED"),
            ("yuv", "YUV"),
        ] {
            let profile = parse_profile_name(name).unwrap_or_else(|| panic!("{name}"));
            assert_eq!(profile.label, label, "{name}");
        }
    }

    #[test]
    fn unknown_names_do_not_parse() {
        for name in ["", "WHOLE", "HDR", "TEST", "nope"] {
            assert!(parse_profile_name(name).is_none(), "{name}");
        }
    }

    #[test]
    fn tract_only_runs_primitive_validated_profiles() {
        for (profile, allowed) in [
            (PipelineProfile::LITE, true),
            (PipelineProfile::YUV, true),
            (PipelineProfile::FUSED, false),
            (PipelineProfile::UNIFIED, false),
            (PipelineProfile::MED, false),
            (PipelineProfile::HEAVY, false),
            (PipelineProfile::PRO, false),
        ] {
            assert_eq!(
                profile_runs_on_engine(profile, "tract"),
                allowed,
                "{}",
                profile.label
            );
        }
    }

    #[test]
    fn other_engines_accept_every_profile() {
        for engine in ["burn", "mnn", "cpu", "vulkan"] {
            for profile in [
                PipelineProfile::LITE,
                PipelineProfile::YUV,
                PipelineProfile::FUSED,
                PipelineProfile::UNIFIED,
                PipelineProfile::MED,
                PipelineProfile::HEAVY,
                PipelineProfile::PRO,
            ] {
                assert!(
                    profile_runs_on_engine(profile, engine),
                    "{engine}/{}",
                    profile.label
                );
            }
        }
    }

    #[test]
    fn fused_is_the_default_for_every_capable_engine_with_raw() {
        for engine in ["burn", "mnn", "cpu", "vulkan", "direct_vulkan_a"] {
            let (profile, reason) = default_profile(engine, true);
            assert_eq!(profile.label, "FUSED", "{engine}");
            assert!(reason.is_none(), "{engine}");
        }
    }

    #[test]
    fn tract_is_demoted_to_the_primitive_chain() {
        let (profile, reason) = default_profile("tract", true);
        assert_eq!(profile.label, "LITE");
        assert!(reason.is_some(), "a demotion must carry its reason");
        assert!(profile_runs_on_engine(profile, "tract"));
    }

    #[test]
    fn cameras_without_raw_default_to_yuv_on_every_engine() {
        for engine in ["burn", "mnn", "cpu", "vulkan", "tract"] {
            let (profile, reason) = default_profile(engine, false);
            assert_eq!(profile.label, "YUV", "{engine}");
            assert!(reason.is_some(), "{engine}");
        }
    }

    #[test]
    fn an_override_wins_over_the_default_when_compatible() {
        // Compatible override replaces the default.
        let (profile, rejected) =
            apply_override(PipelineProfile::FUSED, "burn", Some(PipelineProfile::HEAVY));
        assert_eq!(profile.label, "HEAVY");
        assert!(rejected.is_none());

        // Incompatible override is refused and the default is kept.
        let (profile, rejected) =
            apply_override(PipelineProfile::LITE, "tract", Some(PipelineProfile::FUSED));
        assert_eq!(profile.label, "LITE");
        assert_eq!(rejected.map(|p| p.label), Some("FUSED"));

        // No override keeps the default.
        let (profile, rejected) = apply_override(PipelineProfile::FUSED, "mnn", None);
        assert_eq!(profile.label, "FUSED");
        assert!(rejected.is_none());
    }
}
