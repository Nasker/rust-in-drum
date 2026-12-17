//! Drum firmware command ring — Core 0 (web/UI) → Core 1 (audio task).
//! Same SPSC shape as the sibling firmwares' control layer.

use rinsynth_drum::{EngineKind, FxKind, PartParam, Transport, STEPS};
use rinsynth_fw::control::queue::{Consumer, Queue};
use std::sync::atomic::{AtomicU32, Ordering};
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
    Mute { part: u8, muted: bool },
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

/// Persistence jobs for the Core-0 save worker: the audio task only
/// serializes/copies state and hands it off — flash programming suspends
/// the shared flash+PSRAM bus, so writes must not run on the render task.
/// The worker paces its own writes so each suspend stays under a block.
pub enum SaveJob {
    /// Small blob (kit.bin / pats.bin) → temp+rename.
    Blob(&'static str, Vec<u8>),
    /// Ready s16le payload (from POST /sample) → temp+rename.
    Sample(u8, Vec<u8>),
    /// f32 slot snapshot (from k=save bank sync) → convert + temp+rename.
    SampleData(u8, Vec<f32>),
    /// Remove the slot file for an empty sample bank entry.
    ClearSample(u8),
    /// Named preset pak → `/spiffs/prs_<name>.pak`.
    PresetWrite(String, Vec<u8>),
    /// Delete a named preset file.
    PresetDelete(String),
}

static SAVE_JOBS: Mutex<Vec<SaveJob>> = Mutex::new(Vec::new());

pub fn queue_save(job: SaveJob) {
    if let Ok(mut q) = SAVE_JOBS.lock() {
        q.push(job);
    }
}

/// Drain all pending jobs (worker side). FIFO — last job for a path wins.
pub fn take_save_jobs() -> Vec<SaveJob> {
    SAVE_JOBS
        .lock()
        .map(|mut q| q.drain(..).collect())
        .unwrap_or_default()
}

/// Named-preset ops staged by `GET /dpreset` for the audio task:
/// (op, name) — 1=save snapshot, 2=load into the engine. `del` goes
/// straight to the save worker (`PresetDelete`) since nothing is live.
static PRESET_REQ: Mutex<Option<(u8, String)>> = Mutex::new(None);

pub fn push_preset_op(op: u8, name: String) {
    if let Ok(mut g) = PRESET_REQ.lock() {
        *g = Some((op, name));
    }
}

pub fn take_preset_op() -> Option<(u8, String)> {
    PRESET_REQ.lock().ok().and_then(|mut g| g.take())
}

pub fn preset_names() -> Vec<String> {
    let mut names: Vec<String> = std::fs::read_dir("/spiffs")
        .into_iter()
        .flatten()
        .filter_map(Result::ok)
        .filter_map(|entry| {
            let name = entry.file_name();
            let name = name.to_str()?.strip_prefix("prs_")?.strip_suffix(".pak")?;
            (!name.is_empty()).then(|| name.to_owned())
        })
        .collect();
    names.sort_unstable();
    names
}

pub struct TransportState {
    pub bpm: f32,
    pub playing: bool,
    pub pattern: usize,
    pub step: usize,
}

static BPM: AtomicU32 = AtomicU32::new(120.0_f32.to_bits());
static PLAYHEAD: AtomicU32 = AtomicU32::new(0);

pub fn publish_transport(bpm: f32, playing: bool, pattern: usize, step: usize) {
    BPM.store(bpm.to_bits(), Ordering::Relaxed);
    let cell = (pattern * STEPS + step) as u32;
    PLAYHEAD.store((cell << 1) | u32::from(playing), Ordering::Relaxed);
}

pub fn transport_state() -> TransportState {
    let head = PLAYHEAD.load(Ordering::Relaxed);
    let cell = (head >> 1) as usize;
    TransportState {
        bpm: f32::from_bits(BPM.load(Ordering::Relaxed)),
        playing: head & 1 != 0,
        pattern: cell / STEPS,
        step: cell % STEPS,
    }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transport_snapshot_round_trips_last_pattern_and_step() {
        publish_transport(297.25, true, rinsynth_drum::PATTERN_COUNT - 1, STEPS - 1);
        let state = transport_state();
        assert_eq!(state.bpm, 297.25);
        assert!(state.playing);
        assert_eq!(state.pattern, rinsynth_drum::PATTERN_COUNT - 1);
        assert_eq!(state.step, STEPS - 1);
    }
}
