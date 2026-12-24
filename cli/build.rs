//! Build script for polyglot IPA test CLI.
//!
//! Produces an ELF that is both:
//!   - executable directly (has PT_INTERP + entry point)
//!   - dlopen-able as a shared library (exports `ipa_test_main`)
//!
//! Technique:
//!   - Build as cdylib (ET_DYN)
//!   - Custom entry point via -e linker flag pointing to `my_entry`
//!   - `.interp` section injected via linker script pointing to /system/bin/linker64
//!
//! Note: True polyglot (single .so that runs directly) requires the .interp
//! section which is platform-specific. On Android/Termux this is
//! /system/bin/linker64. The crate also builds a regular [[bin]] target
//! for straightforward execution.

fn main() {
    // Set custom entry point so the ELF can be executed directly.
    //
    // Scoped to the cdylib ONLY (`rustc-cdylib-link-arg`, not
    // `rustc-link-arg`): the generic form applies to every link target,
    // including the `--test` binary, whose entry point this would hijack -
    // the test binary would jump to `my_entry` -> `run_cli()` instead of the
    // libtest harness, so `cargo test -p cam-ipa-sk --lib` ran no tests and
    // silently "passed". The rlib needs no entry point, the `ipa_sk` bin uses
    // `main.rs`'s `main`, and the cdylib (the polyglot ELF) keeps `my_entry`.
    println!("cargo:rustc-cdylib-link-arg=-e");
    println!("cargo:rustc-cdylib-link-arg=my_entry");

    // Tell cargo to rerun if linker flags change
    println!("cargo:rerun-if-changed=build.rs");
}
