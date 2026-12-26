//! Drum firmware command ring — Core 0 (web/UI) → Core 1 (audio task).
//! Same SPSC shape as the sibling firmwares' control layer.

use rinsynth_drum::{
    EngineKind, FxKind, PartParam, PartParams, Transport, MAX_SAMPLES, PART_COUNT, PATTERN_COUNT,
    STEPS,
};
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
    /// Per-slot tempo sync (delay time follows the BPM/clock).
    FxSync { slot: u8, on: bool },
    /// Send-slot routing: 0=serial 1=parallel 2=1→2 3=2→3.
    FxChain(u8),
    /// Master drive into the bus soft clip.
    Drive(f32),
}

const CMD_CAP: usize = 64;
static CMDS: Queue<DrumCommand, CMD_CAP> = Queue::new(DrumCommand::Bpm(120.0));

pub type CommandConsumer = Consumer<'static, DrumCommand, CMD_CAP>;

pub fn push_cmd(cmd: DrumCommand) {
    if !CMDS.push(cmd) {
        rinsynth_fw::control::note_cmd_drop();
    }
}

pub fn command_consumer() -> Option<CommandConsumer> {
    CMDS.take_consumer()
}

/// Pending sample uploads: `POST /sample?part=N` lands mono i16 data
/// here; the audio task installs it into the part's slot at a block edge.
/// One upload at a time — the UI serializes them anyway.
static UPLOAD: Mutex<Option<(u8, Vec<i16>)>> = Mutex::new(None);

pub fn stage_sample(part: u8, data: Vec<i16>) {
    if let Ok(mut g) = UPLOAD.lock() {
        *g = Some((part, data));
    }
}

pub fn take_upload() -> Option<(u8, Vec<i16>)> {
    let mut slot = UPLOAD.lock().ok()?;
    if slot.is_some() && sample_retire_room(1) {
        slot.take()
    } else {
        None
    }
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
    /// PCM slot snapshot (from k=save bank sync) → encode LE + temp+rename.
    SampleData(u8, Vec<i16>),
    /// Reclaim a replaced PCM buffer off the audio core.
    DropSample(Vec<i16>),
    /// Remove the slot file for an empty sample bank entry.
    ClearSample(u8),
    /// Named preset pak → `/spiffs/prs_<name>.pak`.
    PresetWrite(String, Vec<u8>),
    PresetLoad(String),
    /// Delete a named preset file.
    PresetDelete(String),
}

static SAVE_JOBS: Mutex<Vec<SaveJob>> = Mutex::new(Vec::new());
const SAMPLE_DROP_CAP: usize = PART_COUNT * 2;
static SAMPLE_DROPS: Mutex<[Option<Vec<i16>>; SAMPLE_DROP_CAP]> =
    Mutex::new([const { None }; SAMPLE_DROP_CAP]);

pub fn queue_save(job: SaveJob) {
    if let SaveJob::DropSample(data) = job {
        let mut drops = SAMPLE_DROPS.lock().unwrap_or_else(|e| e.into_inner());
        // Mailbox full: free the buffer here rather than wedging the queue —
        // memory pressure beats persistence-bookkeeping purity.
        if let Some(slot) = drops.iter_mut().find(|slot| slot.is_none()) {
            *slot = Some(data);
        }
        return;
    }
    if let Ok(mut q) = SAVE_JOBS.lock() {
        q.push(job);
    }
}

/// The audio task is the only producer and checks space before each swap.
/// If full, leave the upload/recall staged until Core 0 drains the mailbox.
pub fn sample_retire_room(count: usize) -> bool {
    SAMPLE_DROPS
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .iter()
        .filter(|slot| slot.is_none())
        .count()
        >= count
}

pub fn take_sample_drops() -> [Option<Vec<i16>>; SAMPLE_DROP_CAP] {
    std::mem::take(&mut *SAMPLE_DROPS.lock().unwrap_or_else(|e| e.into_inner()))
}

/// Drain all pending jobs (worker side). FIFO — last job for a path wins.
pub fn take_save_jobs() -> Vec<SaveJob> {
    SAVE_JOBS
        .lock()
        .map(|mut q| q.drain(..).collect())
        .unwrap_or_default()
}

/// Save requests go to the audio task for a snapshot; load requests go
/// directly to the Core-0 worker (including requests from the OLED).
static PRESET_REQ: Mutex<Option<(u8, String)>> = Mutex::new(None);

pub fn push_preset_op(op: u8, name: String) {
    if op == 2 {
        queue_save(SaveJob::PresetLoad(name));
        return;
    }
    if let Ok(mut g) = PRESET_REQ.lock() {
        *g = Some((op, name));
    }
}

pub fn take_preset_op() -> Option<(u8, String)> {
    PRESET_REQ.lock().ok().and_then(|mut g| g.take())
}

pub const PRESET_MAGIC: &[u8; 4] = b"RDPK";
pub const PATS_BLOB_LEN: usize = PATTERN_COUNT * PART_COUNT * STEPS;
/// Per-part 43 B + 3 fx kinds + 4 drive + 24 fx params + 3 fx sync flags
/// + 12 per-part fx destinations + 1 fx chain mode. Older blobs ending
/// after the fx params still load (trailing sections optional).
pub const KIT_BLOB_LEN: usize = PART_COUNT * 43 + 3 + 4 + 24 + 3 + PART_COUNT + 1;

pub struct LoadedPreset {
    pub kit: Vec<u8>,
    pub pats: Vec<u8>,
    pub samples: Vec<(u8, Vec<i16>)>,
}

impl LoadedPreset {
    pub fn decode(mut pak: &[u8]) -> Option<Self> {
        fn take<'a>(input: &mut &'a [u8], len: usize) -> Option<&'a [u8]> {
            let (data, rest) = input.split_at_checked(len)?;
            *input = rest;
            Some(data)
        }
        fn read_len(input: &mut &[u8]) -> Option<usize> {
            Some(u32::from_le_bytes(take(input, 4)?.try_into().ok()?) as usize)
        }

        if take(&mut pak, 4)? != PRESET_MAGIC || take(&mut pak, 1)? != [1] {
            return None;
        }
        let kit_len = read_len(&mut pak)?;
        let kit = take(&mut pak, kit_len)?;
        let pats_len = read_len(&mut pak)?;
        let pats = take(&mut pak, pats_len)?;
        if kit.len() < KIT_BLOB_LEN - 24 || pats.len() < PATS_BLOB_LEN {
            return None;
        }
        let mask = u16::from_le_bytes(take(&mut pak, 2)?.try_into().ok()?);
        if mask >> PART_COUNT != 0 {
            return None;
        }
        let mut samples = Vec::with_capacity(mask.count_ones() as usize);
        for part in 0..PART_COUNT {
            if mask & (1 << part) != 0 {
                let frames = read_len(&mut pak)?;
                let bytes = take(&mut pak, frames.checked_mul(2)?)?;
                samples.push((part as u8, s16_to_i16(bytes)));
            }
        }
        Some(Self {
            kit: kit.to_vec(),
            pats: pats.to_vec(),
            samples,
        })
    }
}

pub fn s16_to_i16(bytes: &[u8]) -> Vec<i16> {
    bytes
        .chunks_exact(2)
        .take(MAX_SAMPLES)
        .map(|c| i16::from_le_bytes([c[0], c[1]]))
        .collect()
}

static LOADED_PRESET: Mutex<Option<LoadedPreset>> = Mutex::new(None);

pub fn stage_loaded_preset(preset: LoadedPreset) {
    if let Ok(mut slot) = LOADED_PRESET.lock() {
        *slot = Some(preset);
    }
}

pub fn take_loaded_preset() -> Option<LoadedPreset> {
    let mut slot = LOADED_PRESET.lock().ok()?;
    if slot.is_some() && sample_retire_room(PART_COUNT) {
        slot.take()
    } else {
        None
    }
}

static QUIET_BLOCKS: AtomicU32 = AtomicU32::new(0);

pub fn note_audio_activity() {
    QUIET_BLOCKS.store(0, Ordering::Relaxed);
}

pub fn inc_quiet_blocks() {
    let prev = QUIET_BLOCKS.load(Ordering::Relaxed);
    QUIET_BLOCKS.store(prev.saturating_add(1), Ordering::Relaxed);
}

pub fn audio_quiet_blocks() -> u32 {
    QUIET_BLOCKS.load(Ordering::Relaxed)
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

/// Plain-data mirror of everything `GET /grid` serves: captured on the
/// render core (~800 B memcpy), serialized on the Core-0 worker — building
/// JSON on the audio task stalls the I2S write and crackles on lever drags.
#[derive(Clone, Copy)]
pub struct GridSnapshot {
    pub bpm: f32,
    pub swing: f32,
    pub drive: f32,
    pub play: u8,
    pub pat: usize,
    pub step: usize,
    pub mute: u16,
    pub steps: [[u8; STEPS]; PART_COUNT],
    pub fx_names: [&'static str; 3],
    pub eng: [u8; PART_COUNT],
    pub params: [PartParams; PART_COUNT],
    pub fxp: [[f32; 2]; 3],
    pub fxs: [u8; 3],
    pub ext: u8,
    pub fxc: u8,
}

static GRID_SNAPSHOT: Mutex<Option<GridSnapshot>> = Mutex::new(None);

/// Audio task → worker mailbox: last-writer-wins, coalesces drags to the
/// newest state so at most one JSON build happens per worker tick.
pub fn queue_grid_snapshot(snap: GridSnapshot) {
    if let Ok(mut g) = GRID_SNAPSHOT.lock() {
        *g = Some(snap);
    }
}

pub fn take_grid_snapshot() -> Option<GridSnapshot> {
    GRID_SNAPSHOT.lock().ok().and_then(|mut g| g.take())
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

    #[test]
    fn preset_decode_validates_sections_and_preserves_signed_pcm() {
        let mut pak = PRESET_MAGIC.to_vec();
        pak.push(1);
        pak.extend_from_slice(&(KIT_BLOB_LEN as u32).to_le_bytes());
        pak.resize(pak.len() + KIT_BLOB_LEN, 0);
        pak.extend_from_slice(&(PATS_BLOB_LEN as u32).to_le_bytes());
        pak.resize(pak.len() + PATS_BLOB_LEN, 0);
        pak.extend_from_slice(&0x0801_u16.to_le_bytes());
        for sample in [i16::MIN, i16::MAX] {
            pak.extend_from_slice(&1_u32.to_le_bytes());
            pak.extend_from_slice(&sample.to_le_bytes());
        }
        let decoded = LoadedPreset::decode(&pak).unwrap();
        assert_eq!(decoded.kit.len(), KIT_BLOB_LEN);
        assert_eq!(decoded.pats.len(), PATS_BLOB_LEN);
        assert_eq!(decoded.samples, [(0, vec![i16::MIN]), (11, vec![i16::MAX])]);
        assert!(LoadedPreset::decode(&pak[..pak.len() - 1]).is_none());
        pak[5..9].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(LoadedPreset::decode(&pak).is_none());
    }

    #[test]
    fn audio_activity_resets_quiet_block_count() {
        note_audio_activity();
        inc_quiet_blocks();
        inc_quiet_blocks();
        assert_eq!(audio_quiet_blocks(), 2);
        note_audio_activity();
        assert_eq!(audio_quiet_blocks(), 0);
    }
}
