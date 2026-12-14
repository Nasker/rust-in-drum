//! Drum firmware command ring — Core 0 (web/UI) → Core 1 (audio task).
//! Same SPSC shape as the sibling firmwares' control layer.

use rinsynth_drum::{EngineKind, FxKind, PartParam, Transport};
use rinsynth_fw::control::queue::{Consumer, Queue};
use std::sync::Mutex;

/// Block-boundary drum commands.
#[derive(Clone, Copy)]
pub enum DrumCommand {
    /// Test pad / external trigger: part index + velocity.
    Trigger { part: u8, vel: u8 },
    /// Per-part sound/mixer param.
    PartParam {
        part: u8,
        param: PartParam,
        value: f32,
    },
    /// Model vs sample engine per part.
    Engine { part: u8, kind: EngineKind },
    /// Sequencer params + transport.
    Bpm(f32),
    Swing(f32),
    Transport(Transport),
    /// Pattern edit (current pattern) + pattern select.
    Step { part: u8, step: u8, vel: u8 },
    PatternSelect(u8),
    PatternClear,
    /// Persist / recall the 8-pattern bank (NVS).
    PatternsSave,
    PatternsLoad,
    /// Send-FX slots.
    FxKind { slot: u8, kind: FxKind },
    FxParam { slot: u8, which: u8, value: f32 },
    /// Master drive into the bus soft clip.
    Drive(f32),
}

const CMD_CAP: usize = 64;
static CMDS: Queue<DrumCommand, CMD_CAP> = Queue::new(DrumCommand::Bpm(120.0));

pub type CommandConsumer = Consumer<'static, DrumCommand, CMD_CAP>;

pub fn push_cmd(cmd: DrumCommand) {
    CMDS.push(cmd);
}

pub fn command_consumer() -> Option<CommandConsumer> {
    CMDS.take_consumer()
}

/// Pending sample uploads: `POST /sample?part=N` lands raw mono f32 data
/// here; the audio task installs it into the part's slot at a block edge.
/// One upload at a time — the UI serializes them anyway.
static UPLOAD: Mutex<Option<(u8, Vec<f32>)>> = Mutex::new(None);

pub fn stage_sample(part: u8, data: Vec<f32>) {
    if let Ok(mut g) = UPLOAD.lock() {
        *g = Some((part, data));
    }
}

pub fn take_upload() -> Option<(u8, Vec<f32>)> {
    UPLOAD.lock().ok().and_then(|mut g| g.take())
}

/// Pattern-bank mirror for `GET /grid`: the audio task owns the sequencer,
/// so it publishes the current pattern's steps + transport state here for
/// the web handler to serialize.
static GRID: Mutex<String> = Mutex::new(String::new());

pub fn publish_grid(json: String) {
    if let Ok(mut g) = GRID.lock() {
        *g = json;
    }
}

pub fn grid_json() -> String {
    GRID.lock().map(|g| g.clone()).unwrap_or_else(|_| "{}".into())
}
