//! Stable target IDs shared with MIDI_TARGETS on the drum web page.
//!
//! Each target maps to a `DrumCommand` built from a normalized `0.0..=1.0`
//! value, so MIDI-driven edits flow through the audio task's command arm
//! exactly like web `k=` commands — all clamping stays engine-side.
//!
//! Layout: `part*16 + field` for the 12 parts (fields 0..15), globals at
//! 192+, send-FX slots at 200 + slot*4 + which.

use crate::control::DrumCommand;
use rinsynth_drum::{EngineKind, FxChain, FxKind, PartParam, Transport, PART_COUNT};

const PP: [(u16, PartParam); 13] = [
    (0, PartParam::Tune),
    (1, PartParam::Decay),
    (2, PartParam::Tone),
    (3, PartParam::Level),
    (4, PartParam::Pan),
    (5, PartParam::Send),
    (6, PartParam::FxDst),
    (7, PartParam::FMode),
    (8, PartParam::FCut),
    (9, PartParam::FRes),
    (10, PartParam::DType),
    (11, PartParam::Drv),
    (12, PartParam::DMix),
];

/// Build the command for a normalized MIDI-mapped value, or `None` if the
/// target ID is unused.
pub fn apply_target(target: u16, norm: f32) -> Option<DrumCommand> {
    if !norm.is_finite() {
        return None;
    }
    let n = norm.clamp(0.0, 1.0);
    let steps = |max: f32| (n * max).round();
    let on = n >= 0.5;
    if target < (PART_COUNT as u16) * 16 {
        let part = (target / 16) as u8;
        let field = target % 16;
        if let Some((_, param)) = PP.iter().find(|(f, _)| *f == field) {
            let value = match param {
                PartParam::FxDst => steps(2.0),
                PartParam::FMode | PartParam::DType => steps(4.0),
                _ => n,
            };
            return Some(DrumCommand::PartParam {
                part,
                param: *param,
                value,
            });
        }
        return Some(match field {
            13 => DrumCommand::Mute { part, muted: on },
            14 => DrumCommand::Engine {
                part,
                kind: if on {
                    EngineKind::Sample
                } else {
                    EngineKind::Model
                },
            },
            15 => DrumCommand::Trigger {
                part,
                vel: (n * 127.0) as u8,
            },
            _ => return None,
        });
    }
    Some(match target {
        192 => DrumCommand::Bpm(30.0 + n * 270.0),
        193 => DrumCommand::Swing(n * 0.75),
        194 => DrumCommand::Drive(n),
        // Toggle/momentary curve flips play state; a continuous source
        // past 0.5 starts, below stops.
        195 => DrumCommand::Transport(if on {
            Transport::Start
        } else {
            Transport::Stop
        }),
        196 => DrumCommand::PatternSelect(steps(7.0) as u8),
        197 => DrumCommand::FxChain(steps(3.0) as u8),
        _ => return fx_target(target, n, steps, on),
    })
}

fn fx_target(target: u16, n: f32, steps: impl Fn(f32) -> f32, on: bool) -> Option<DrumCommand> {
    if !(200..212).contains(&target) {
        return None;
    }
    let slot = ((target - 200) / 4) as u8;
    match (target - 200) % 4 {
        0 => Some(DrumCommand::FxKind {
            slot,
            kind: fx_kind(steps(7.0) as u8),
        }),
        1 => Some(DrumCommand::FxParam {
            slot,
            which: 0,
            value: n,
        }),
        2 => Some(DrumCommand::FxParam {
            slot,
            which: 1,
            value: n,
        }),
        _ => Some(DrumCommand::FxSync { slot, on }),
    }
}

/// u8 → FxKind matching `kit_blob`'s wire order (off,delay,reverb,dist,
/// fuzz,crush,fold,chorus).
fn fx_kind(v: u8) -> FxKind {
    match v {
        1 => FxKind::Delay,
        2 => FxKind::Reverb,
        3 => FxKind::Distortion,
        4 => FxKind::Fuzz,
        5 => FxKind::Crush,
        6 => FxKind::Fold,
        7 => FxKind::Chorus,
        _ => FxKind::Off,
    }
}

// `FxChain::from_u8` exists engine-side; keep the mapping explicit so the
// target table documents the wire contract.
#[allow(dead_code)]
fn fx_chain(v: u8) -> FxChain {
    FxChain::from_u8(v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rinsynth_drum::{DrumEngine, Part};

    #[test]
    fn part_fields_map_and_discretes_step() {
        let Some(DrumCommand::PartParam { part: 5, param: PartParam::Tone, value }) =
            apply_target(5 * 16 + 2, 0.75)
        else {
            panic!()
        };
        assert!((value - 0.75).abs() < 1e-6);
        let Some(DrumCommand::PartParam { param: PartParam::FMode, value, .. }) =
            apply_target(5 * 16 + 7, 1.0)
        else {
            panic!()
        };
        assert_eq!(value, 4.0);
        let Some(DrumCommand::Mute { part: 5, muted: true }) = apply_target(5 * 16 + 13, 0.9)
        else {
            panic!()
        };
        let Some(DrumCommand::Trigger { part: 5, vel: 127 }) = apply_target(5 * 16 + 15, 1.0)
        else {
            panic!()
        };
    }

    #[test]
    fn mapped_commands_reach_engine() {
        let mut e = DrumEngine::new(44_100);
        for (tid, norm) in [
            (192, 1.0),                 // bpm → 300
            (194, 0.5),                 // drive → 3.5 raw
            (200, 0.15),                // fx slot 0 kind → Delay (step 1 of 0..7)
            (201, 0.4),                 // fx slot 0 p1
            (1 * 16 + 3, 0.9),          // part 1 level
        ] {
            let cmd = apply_target(tid, norm).unwrap();
            match cmd {
                DrumCommand::Bpm(v) => {
                    e.seq.set_bpm(v);
                    e.set_fx_bpm(v);
                }
                DrumCommand::Drive(v) => e.set_drive(v),
                DrumCommand::FxKind { slot, kind } => e.set_fx_kind(slot as usize, kind),
                DrumCommand::FxParam { slot, which, value } => {
                    e.set_fx_param(slot as usize, which, value)
                }
                DrumCommand::PartParam { part, param, value } => {
                    e.set_part_param(Part::from_index(part as usize).unwrap(), param, value)
                }
                _ => unreachable!(),
            }
        }
        assert!((e.seq.bpm() - 300.0).abs() < 0.01);
        assert!((e.drive() - 3.5).abs() < 0.01);
        assert_eq!(e.fx_kind(0), FxKind::Delay);
        assert!((e.part_params(Part::from_index(1).unwrap()).level - 0.9).abs() < 1e-4);
        assert!(apply_target(999, 0.5).is_none());
        assert!(apply_target(0, f32::NAN).is_none());
    }
}
