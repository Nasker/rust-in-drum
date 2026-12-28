//! Host-testable policies for the drum firmware.
//!
//! Shared framework pieces live in `rinsynth-fw`; this library adds the
//! drum command set and dispatch. ESP-IDF adapters come from
//! `rinsynth-esp32-hw`.

pub mod control;
pub mod midi_targets;

// Re-exported so `rinsynth_drum_esp32::` paths mirror the sibling firmwares.
pub use rinsynth_fw::{midi_input, ui_navigation, usb_role};
