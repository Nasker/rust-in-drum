//! ESP-IDF audio task adapter for the drum firmware — Core 1 render loop.
//!
//! Drains the shared event ring (note-ons → parts) + realtime queue (clock/
//! transport → sequencer) + app command ring, renders blocks through the
//! framework BlockRenderer, publishes render stats and the `/grid` mirror.
//! Boots into a demo groove so a fresh flash announces itself; the first
//! live input or transport command takes over.

use std::collections::VecDeque;

use esp_idf_hal::i2s::{I2sDriver, I2sTx};
use esp_idf_sys::*;
use log::info;
use rinsynth_drum::{DrumEngine, EngineKind, FxChain, Part, Transport, MAX_SAMPLES, PART_COUNT};
use rinsynth_esp32_hw::status;
use rinsynth_drum_esp32::control::{
    self as app, DrumCommand, LoadedPreset, SaveJob, KIT_BLOB_LEN, PATS_BLOB_LEN, PRESET_MAGIC,
};
use rinsynth_fw::audio::{render::BlockRenderer, BLOCKS_PER_SEC, BLOCK_US, FRAMES, SAMPLE_RATE};
use rinsynth_fw::control;
use rinsynth_fw::midi_map;
use rinsynth_drum_esp32::midi_targets;
use rinsynth_model::event::SynthEventKind;

struct AudioTaskArgs {
    tx: I2sDriver<'static, I2sTx>,
}

/// Transfer driver ownership to a pinned FreeRTOS task before Wi-Fi startup.
pub fn start(tx: I2sDriver<'static, I2sTx>) {
    let ctx = Box::new(AudioTaskArgs { tx });
    unsafe {
        esp_idf_hal::task::create(
            audio_task_trampoline,
            c"rinsynth-drum-audio",
            // DrumEngine is small (~4 KB) but keep the headroom contract —
            // a stack overflow after mark_boot_valid() bricks OTA recovery.
            40 * 1024,
            Box::into_raw(ctx).cast(),
            10,
            Some(esp_idf_hal::cpu::Core::Core1),
        )
        .expect("create audio task");
    }
}

extern "C" fn audio_task_trampoline(arg: *mut core::ffi::c_void) {
    let args = unsafe { Box::from_raw(arg as *mut AudioTaskArgs) };
    if std::panic::catch_unwind(move || run(args.tx)).is_err() {
        log::error!("drum audio task panicked — restarting system");
        unsafe { esp_restart() }
    }
    unsafe { vTaskDelete(core::ptr::null_mut()) }
}

// ---------------------------------------------------------------------------
// Persistence — kit + patterns + samples live in SPIFFS `/spiffs/*.bin`;
// see `blob_write` for why NVS blobs were abandoned.
// ---------------------------------------------------------------------------

/// Kit/pattern blobs live in SPIFFS (`/spiffs/*.bin`), not NVS — NVS blob
/// writes were observed to report success yet roll back to an older entry
/// version across reboots on this unit, while file writes persist.
/// Write via temp+rename so a reboot mid-write can't leave a torn blob.
/// Filesystem outcome → `nvs_err` atomics (`0` = never attempted):
/// `(op<<24)|detail` — op 1=read-ok 2=read-err 3=short(len) 4=write-ok 5=write-err.
///
/// Runs ONLY on the Core-0 save worker: `write_all` is a synchronous
/// flash-program burst that suspends the shared flash+PSRAM bus, so
/// chunks are written 512 bytes at a time with a yield between to limit each
/// suspension.
///
/// Suspensions are unavoidable during write/erase (XIP code fetch AND PSRAM
/// sample reads both stall for the whole op — a GC erase is ~6-40 ms), so
/// writes wait for stopped transport and two seconds without playing voices.
fn wait_for_audio_idle(pending: &mut VecDeque<SaveJob>) {
    loop {
        service_worker_jobs(pending);
        if !app::transport_state().playing && app::audio_quiet_blocks() >= BLOCKS_PER_SEC * 2 {
            return;
        }
        std::thread::sleep(std::time::Duration::from_millis(50));
    }
}

fn blob_write(path: &str, blob: &[u8], pending: &mut VecDeque<SaveJob>) -> bool {
    use std::io::Write;
    // Identical blob already on flash → skip the write: a read costs no bus
    // suspend, while the write+rename costs programs and eventually an erase.
    if let Ok(cur) = std::fs::read(path) {
        if cur == blob {
            control::set_nvs_err(true, 4 << 24);
            return true;
        }
    }
    let tmp = format!("{path}.tmp");
    let res = (|| -> std::io::Result<()> {
        {
            wait_for_audio_idle(pending);
            let mut f = std::fs::File::create(&tmp)?;
            for chunk in blob.chunks(512) {
                wait_for_audio_idle(pending);
                f.write_all(chunk)?;
                // Sleeps quantize to the 10 ms tick — this bounds suspend
                // duty-cycle (~2 chunks/tick), not just chunk size.
                std::thread::sleep(std::time::Duration::from_millis(4));
            }
            wait_for_audio_idle(pending);
            f.flush()?;
        }
        // SPIFFS_rename refuses an existing destination (ERR_CONFLICTING_NAME)
        // — remove it first. The no-file window is one VFS call.
        wait_for_audio_idle(pending);
        let _ = std::fs::remove_file(path);
        std::fs::rename(&tmp, path)
    })();
    match res {
        Ok(()) => {
            control::set_nvs_err(true, 4 << 24);
            true
        }
        Err(e) => {
            control::set_nvs_err(true, (5 << 24) | e.raw_os_error().unwrap_or(0) as u32);
            log::error!("drum: {path} save failed: {e}");
            false
        }
    }
}

fn blob_read(path: &str, min_len: usize) -> Option<Vec<u8>> {
    match std::fs::read(path) {
        Ok(b) if b.len() >= min_len => {
            control::set_nvs_err(false, 1 << 24);
            Some(b)
        }
        Ok(b) => {
            control::set_nvs_err(false, (3 << 24) | b.len() as u32);
            None
        }
        Err(e) => {
            control::set_nvs_err(false, (2 << 24) | e.raw_os_error().unwrap_or(0) as u32);
            None
        }
    }
}

fn pats_blob(e: &DrumEngine) -> Vec<u8> {
    let mut blob = Vec::with_capacity(PATS_BLOB_LEN + 8);
    for pat in e.seq.patterns.iter() {
        for row in pat.steps.iter() {
            blob.extend_from_slice(row);
        }
    }
    blob.extend_from_slice(&e.seq.bpm().to_le_bytes());
    blob.extend_from_slice(&e.seq.swing().to_le_bytes());
    blob
}

fn pats_apply(e: &mut DrumEngine, blob: &[u8]) -> bool {
    if blob.len() < PATS_BLOB_LEN {
        return false;
    }
    let mut off = 0usize;
    for pat in e.seq.patterns.iter_mut() {
        for row in pat.steps.iter_mut() {
            row.copy_from_slice(&blob[off..off + rinsynth_drum::STEPS]);
            off += rinsynth_drum::STEPS;
        }
    }
    if blob.len() >= PATS_BLOB_LEN + 8 {
        e.seq
            .set_bpm(f32::from_le_bytes(blob[off..off + 4].try_into().unwrap()));
        e.seq.set_swing(f32::from_le_bytes(
            blob[off + 4..off + 8].try_into().unwrap(),
        ));
        e.set_fx_bpm(e.seq.bpm());
    }
    true
}

fn patterns_save(e: &DrumEngine) {
    app::queue_save(app::SaveJob::Blob("/spiffs/pats.bin", pats_blob(e)));
}

fn patterns_load(e: &mut DrumEngine) -> bool {
    let Some(blob) = blob_read("/spiffs/pats.bin", PATS_BLOB_LEN) else {
        return false;
    };
    pats_apply(e, &blob)
}

/// Kit blob (`/spiffs/kit.bin`): engine+fmode+dtype per part, then the ten
/// float params per part, then fx slot kinds + master drive. Layout is
/// explicit-field — survives struct changes.
fn fx_kind_u8(k: rinsynth_drum::FxKind) -> u8 {
    match k {
        rinsynth_drum::FxKind::Delay => 1,
        rinsynth_drum::FxKind::Reverb => 2,
        rinsynth_drum::FxKind::Distortion => 3,
        rinsynth_drum::FxKind::Fuzz => 4,
        rinsynth_drum::FxKind::Crush => 5,
        rinsynth_drum::FxKind::Fold => 6,
        rinsynth_drum::FxKind::Chorus => 7,
        rinsynth_drum::FxKind::Off => 0,
    }
}

fn fx_kind_from_u8(v: u8) -> rinsynth_drum::FxKind {
    match v {
        1 => rinsynth_drum::FxKind::Delay,
        2 => rinsynth_drum::FxKind::Reverb,
        3 => rinsynth_drum::FxKind::Distortion,
        4 => rinsynth_drum::FxKind::Fuzz,
        5 => rinsynth_drum::FxKind::Crush,
        6 => rinsynth_drum::FxKind::Fold,
        7 => rinsynth_drum::FxKind::Chorus,
        _ => rinsynth_drum::FxKind::Off,
    }
}

fn kit_blob(e: &DrumEngine) -> Vec<u8> {
    let mut blob = Vec::with_capacity(KIT_BLOB_LEN);
    for p in 0..rinsynth_drum::PART_COUNT {
        let part = Part::from_index(p).unwrap();
        let pp = e.part_params(part);
        blob.push((e.engine(part) == rinsynth_drum::EngineKind::Sample) as u8);
        blob.push(pp.fmode);
        blob.push(pp.dtype);
        for v in [
            pp.tune, pp.decay, pp.tone, pp.level, pp.pan, pp.send, pp.fcut, pp.fres, pp.drv,
            pp.dmix,
        ] {
            blob.extend_from_slice(&v.to_le_bytes());
        }
    }
    for s in 0..3 {
        blob.push(fx_kind_u8(e.fx_kind(s)));
    }
    blob.extend_from_slice(&e.drive().to_le_bytes());
    for s in 0..3 {
        for i in 0..2 {
            blob.extend_from_slice(&e.fx_param(s, i).to_le_bytes());
        }
    }
    for s in 0..3 {
        blob.push(e.fx_sync(s) as u8);
    }
    for p in 0..rinsynth_drum::PART_COUNT {
        blob.push(e.part_params(Part::from_index(p).unwrap()).fxdst);
    }
    blob.push(match e.fx_chain() {
        FxChain::Serial => 0,
        FxChain::Parallel => 1,
        FxChain::Chain12 => 2,
        FxChain::Chain23 => 3,
    });
    blob
}

fn kit_apply(e: &mut DrumEngine, blob: &[u8]) -> bool {
    // Min len = pre-fxp layout; the trailing 24 B of slot params is applied
    // only when present (set_fx_kind already installed kind defaults).
    if blob.len() < KIT_BLOB_LEN - 24 {
        return false;
    }
    let mut off = 0usize;
    for p in 0..rinsynth_drum::PART_COUNT {
        let part = Part::from_index(p).unwrap();
        e.set_engine(
            part,
            if blob[off] > 0 {
                rinsynth_drum::EngineKind::Sample
            } else {
                rinsynth_drum::EngineKind::Model
            },
        );
        let fmode = blob[off + 1];
        let dtype = blob[off + 2];
        off += 3;
        let floats = &blob[off..off + 40];
        off += 40;
        let f = |i: usize| f32::from_le_bytes(floats[i * 4..i * 4 + 4].try_into().unwrap());
        let mut pp = e.part_params(part);
        (pp.tune, pp.decay, pp.tone) = (f(0), f(1), f(2));
        (pp.level, pp.pan, pp.send) = (f(3), f(4), f(5));
        (pp.fcut, pp.fres, pp.drv, pp.dmix) = (f(6), f(7), f(8), f(9));
        pp.fmode = fmode;
        pp.dtype = dtype;
        e.set_params(part, pp);
    }
    for s in 0..3 {
        e.set_fx_kind(s, fx_kind_from_u8(blob[off]));
        off += 1;
    }
    e.set_drive_raw(f32::from_le_bytes(blob[off..off + 4].try_into().unwrap()));
    off += 4;
    if blob.len() >= off + 24 {
        for s in 0..3 {
            for i in 0..2 {
                let v = f32::from_le_bytes(blob[off..off + 4].try_into().unwrap());
                off += 4;
                e.set_fx_param(s, i, v);
            }
        }
    }
    if blob.len() >= off + 3 {
        for s in 0..3 {
            e.set_fx_sync(s, blob[off] != 0);
            off += 1;
        }
    }
    if blob.len() >= off + rinsynth_drum::PART_COUNT + 1 {
        for p in 0..rinsynth_drum::PART_COUNT {
            e.set_part_param(
                Part::from_index(p).unwrap(),
                rinsynth_drum::PartParam::FxDst,
                blob[off] as f32,
            );
            off += 1;
        }
        e.set_fx_chain(FxChain::from_u8(blob[off]));
    }
    true
}

fn kit_save(e: &DrumEngine) {
    app::queue_save(app::SaveJob::Blob("/spiffs/kit.bin", kit_blob(e)));
}

fn kit_load(e: &mut DrumEngine) -> bool {
    let Some(blob) = blob_read("/spiffs/kit.bin", KIT_BLOB_LEN - 24) else {
        return false;
    };
    kit_apply(e, &blob)
}

/// Sample slots → `/spiffs/p{N}.s16` (s16le mono). Save queues one job per
/// slot. The worker encodes the PCM snapshot as little-endian and writes it.
fn samples_save(e: &DrumEngine) {
    for p in 0..rinsynth_drum::PART_COUNT {
        let part = Part::from_index(p).unwrap();
        let data = e.sample_data(part);
        if data.is_empty() {
            app::queue_save(app::SaveJob::ClearSample(p as u8));
        } else {
            app::queue_save(app::SaveJob::SampleData(p as u8, data.to_vec()));
        }
    }
}

/// One slot's restore — the boot/k=load path calls this once per block so
/// big slot reads + PSRAM installs spread across ~12 render blocks instead
/// of landing as one long stall right as the groove starts.
fn samples_load_one(e: &mut DrumEngine, p: usize) {
    fn read_sample(p: usize) -> std::io::Result<Vec<i16>> {
        use std::io::Read;
        let mut file = std::fs::File::open(format!("/spiffs/p{p}.s16"))?;
        let frames = (file.metadata()?.len() / 2).min(MAX_SAMPLES as u64) as usize;
        let mut data = Vec::with_capacity(frames);
        let mut bytes = [0; 512];
        while data.len() < frames {
            let len = ((frames - data.len()) * 2).min(bytes.len());
            file.read_exact(&mut bytes[..len])?;
            data.extend(
                bytes[..len]
                    .chunks_exact(2)
                    .map(|c| i16::from_le_bytes([c[0], c[1]])),
            );
        }
        Ok(data)
    }

    let part = Part::from_index(p).unwrap();
    if let Ok(data) = read_sample(p) {
        let frames = data.len();
        install_sample(e, part, data);
        info!("drum: sample p{} restored ({} frames)", p, frames);
    }
    // Kit said "sample" but no payload survived → don't leave a mute part.
    if e.engine(part) == EngineKind::Sample && !e.has_sample(part) {
        e.set_engine(part, EngineKind::Model);
    }
}

fn install_sample(e: &mut DrumEngine, part: Part, data: Vec<i16>) {
    let old = e.load_sample_i16(part, data);
    if old.capacity() != 0 {
        app::queue_save(SaveJob::DropSample(old));
    }
}

// -- named presets ---------------------------------------------------------
// `/spiffs/prs_<name>.pak`: "RDPK" ver1 + kit blob + pats blob + sample mask
// + s16 payloads. One file per snapshot — save/delete/list stay trivial.

fn preset_path(name: &str) -> String {
    format!("/spiffs/prs_{name}.pak")
}

fn i16_to_s16(data: &[i16]) -> Vec<u8> {
    data.iter().flat_map(|s| s.to_le_bytes()).collect()
}

fn preset_save(e: &DrumEngine, name: &str) {
    let kit = kit_blob(e);
    let pats = pats_blob(e);
    let mut mask = 0u16;
    let mut payload = Vec::new();
    for p in 0..rinsynth_drum::PART_COUNT {
        let d = e.sample_data(Part::from_index(p).unwrap());
        if !d.is_empty() {
            mask |= 1 << p;
            payload.extend_from_slice(&(d.len() as u32).to_le_bytes());
            payload.extend(d.iter().flat_map(|s| s.to_le_bytes()));
        }
    }
    let mut pak = Vec::with_capacity(11 + kit.len() + pats.len() + payload.len());
    pak.extend_from_slice(PRESET_MAGIC);
    pak.push(1);
    pak.extend_from_slice(&(kit.len() as u32).to_le_bytes());
    pak.extend_from_slice(&kit);
    pak.extend_from_slice(&(pats.len() as u32).to_le_bytes());
    pak.extend_from_slice(&pats);
    pak.extend_from_slice(&mask.to_le_bytes());
    pak.extend_from_slice(&payload);
    app::queue_save(app::SaveJob::PresetWrite(name.to_string(), pak));
}

fn apply_loaded_preset(e: &mut DrumEngine, loaded: LoadedPreset) {
    if !kit_apply(e, &loaded.kit) || !pats_apply(e, &loaded.pats) {
        return;
    }
    let mut samples = loaded.samples.into_iter().peekable();
    for p in 0..PART_COUNT {
        let part = Part::from_index(p).unwrap();
        let data = if samples.peek().is_some_and(|(index, _)| *index as usize == p) {
            samples.next().unwrap().1
        } else {
            Vec::new()
        };
        install_sample(e, part, data);
        if e.engine(part) == EngineKind::Sample && !e.has_sample(part) {
            e.set_engine(part, EngineKind::Model);
        }
    }
    kit_save(e);
    patterns_save(e);
    samples_save(e);
}

/// Starter groove for a fresh boot / empty bank: four-on-the-floor kick,
/// clap on 2 & 4, offbeat open hat, steady closed hats.
fn starter_pattern(e: &mut DrumEngine) {
    for s in (0..16).step_by(4) {
        e.seq.set_step(Part::Bd as usize, s, 120);
    }
    for s in [4usize, 12] {
        e.seq.set_step(Part::Cp as usize, s, 110);
    }
    for s in (0..16).step_by(2) {
        e.seq.set_step(Part::Ch as usize, s, if s % 4 == 0 { 100 } else { 80 });
    }
    e.seq.set_step(Part::Oh as usize, 14, 90);
    e.seq.set_step(Part::Sd as usize, 4, 100);
    e.seq.set_step(Part::Sd as usize, 12, 100);
}

/// `/grid` mirror, stage 1 (render core): copy the whole mirror's inputs
/// into a plain-data snapshot — a flat memcpy, no formatting, no allocs.
fn grid_snapshot(e: &DrumEngine) -> app::GridSnapshot {
    app::GridSnapshot {
        bpm: e.seq.bpm(),
        swing: e.seq.swing(),
        drive: e.drive(),
        play: e.seq.playing() as u8,
        pat: e.seq.pattern_idx,
        step: e.seq.step(),
        mute: e.seq.mute_mask(),
        steps: e.seq.patterns[e.seq.pattern_idx].steps,
        fx_names: [e.fx_kind(0).name(), e.fx_kind(1).name(), e.fx_kind(2).name()],
        eng: std::array::from_fn(|p| {
            (e.engine(Part::from_index(p).unwrap()) == rinsynth_drum::EngineKind::Sample) as u8
        }),
        params: std::array::from_fn(|p| e.part_params(Part::from_index(p).unwrap())),
        fxp: std::array::from_fn(|s| [e.fx_param(s, 0), e.fx_param(s, 1)]),
        fxs: std::array::from_fn(|s| e.fx_sync(s) as u8),
        ext: e.seq.ext_sync() as u8,
        fxc: e.fx_chain() as u8,
    }
}

/// Apply a `DrumCommand` to the engine. Shared by the command-ring drain
/// and the MIDI-map evaluation path so mapped edits behave identically to
/// web `k=` commands (same clamping, same side effects).
fn apply_cmd(
    e: &mut DrumEngine,
    cmd: DrumCommand,
    triggered: &mut bool,
    demo_blocks_left: &mut u32,
    restore_part: &mut Option<u8>,
) {
    match cmd {
        DrumCommand::Trigger { part, vel } => {
            *triggered = true;
            app::note_audio_activity();
            if let Some(p) = Part::from_index(part as usize) {
                e.trigger(p, vel);
            }
        }
        DrumCommand::PartParam { part, param, value } => {
            if let Some(p) = Part::from_index(part as usize) {
                e.set_part_param(p, param, value);
            }
        }
        DrumCommand::Engine { part, kind } => {
            if let Some(p) = Part::from_index(part as usize) {
                e.set_engine(p, kind);
            }
        }
        DrumCommand::Bpm(v) => {
            e.seq.set_bpm(v);
            e.set_fx_bpm(v);
        }
        DrumCommand::Swing(v) => e.seq.set_swing(v),
        DrumCommand::Transport(t) => {
            e.seq.transport(t);
            *demo_blocks_left = 0;
        }
        DrumCommand::Step { part, step, vel } => {
            e.seq.set_step(part as usize, step as usize, vel)
        }
        DrumCommand::Mute { part, muted } => e.seq.set_muted(part as usize, muted),
        DrumCommand::PatternSelect(i) => {
            e.seq.pattern_idx = (i as usize) % rinsynth_drum::PATTERN_COUNT;
        }
        DrumCommand::PatternClear => e.seq.clear_pattern(),
        DrumCommand::PatternsSave => {
            patterns_save(e);
            kit_save(e);
            samples_save(e);
        }
        DrumCommand::PatternsLoad => {
            patterns_load(e);
            kit_load(e);
            *restore_part = Some(0);
        }
        DrumCommand::FxKind { slot, kind } => e.set_fx_kind(slot as usize, kind),
        DrumCommand::FxParam { slot, which, value } => {
            e.set_fx_param(slot as usize, which, value)
        }
        DrumCommand::FxSync { slot, on } => e.set_fx_sync(slot as usize, on),
        DrumCommand::FxChain(v) => e.set_fx_chain(FxChain::from_u8(v)),
        DrumCommand::Drive(v) => e.set_drive(v),
    }
}

/// `/grid` mirror, stage 2 (Core-0 worker): serialize the snapshot into
/// the JSON the page restores every control from. `format!` runs off the
/// render path — lever drags no longer stall the I2S write.
fn grid_json(s: &app::GridSnapshot) -> String {
    let mut j = String::with_capacity(1200);
    j.push_str(&format!(
        "{{\"bpm\":{},\"swing\":{},\"drive\":{},\"play\":{},\"pat\":{},\"step\":{},\"mute\":{},\"steps\":[",
        s.bpm,
        s.swing,
        (s.drive - 1.0) / 5.0,
        s.play,
        s.pat,
        s.step,
        s.mute,
    ));
    for (p, row) in s.steps.iter().enumerate() {
        if p > 0 {
            j.push(',');
        }
        j.push('[');
        for (i, v) in row.iter().enumerate() {
            if i > 0 {
                j.push(',');
            }
            j.push_str(&v.to_string());
        }
        j.push(']');
    }
    // FX slot kinds + per-part sends mirror the knobs the page edits, so a
    // reload restores UI state (and the values are remotely observable).
    j.push_str("],\"fx\":[");
    for (i, name) in s.fx_names.iter().enumerate() {
        if i > 0 {
            j.push(',');
        }
        j.push('"');
        j.push_str(name);
        j.push('"');
    }
    j.push_str("],\"send\":[");
    for (p, pp) in s.params.iter().enumerate() {
        if p > 0 {
            j.push(',');
        }
        j.push_str(&format!("{}", pp.send));
    }
    // Engine kind per part (0=model, 1=sample) — restores the UI select.
    j.push_str("],\"eng\":[");
    for (p, kind) in s.eng.iter().enumerate() {
        if p > 0 {
            j.push(',');
        }
        j.push_str(&format!("{}", kind));
    }
    // FX slot normalized params — restores the slot sliders on reload.
    j.push_str("],\"fxp\":[");
    for (i, pair) in s.fxp.iter().enumerate() {
        if i > 0 {
            j.push(',');
        }
        j.push_str(&format!("[{},{}]", pair[0], pair[1]));
    }
    // Channel strip per part: [fmode, fcut, fres, dtype, drv, dmix].
    j.push_str("],\"strip\":[");
    for (p, pp) in s.params.iter().enumerate() {
        if p > 0 {
            j.push(',');
        }
        j.push_str(&format!(
            "[{},{},{},{},{},{}]",
            pp.fmode, pp.fcut, pp.fres, pp.dtype, pp.drv, pp.dmix
        ));
    }
    // Full part-param mirror: [tune, decay, tone, level, pan, send] — the
    // main levers the UI re-syncs on every part selection.
    j.push_str("],\"pp\":[");
    for (p, pp) in s.params.iter().enumerate() {
        if p > 0 {
            j.push(',');
        }
        j.push_str(&format!(
            "[{},{},{},{},{},{},{}]",
            pp.tune, pp.decay, pp.tone, pp.level, pp.pan, pp.send, pp.fxdst
        ));
    }
    // Delay tempo-sync flags + external-clock status.
    j.push_str("],\"fxs\":[");
    for (i, on) in s.fxs.iter().enumerate() {
        if i > 0 {
            j.push(',');
        }
        j.push(if *on != 0 { '1' } else { '0' });
    }
    j.push_str(&format!("],\"ext\":{},\"fxc\":{}}}", s.ext, s.fxc));
    j
}

/// Queue a mirror refresh: capture on the render core, the Core-0 worker
/// serializes and publishes. Coalesces — drags collapse to the newest.
fn publish_grid(e: &DrumEngine) {
    app::queue_grid_snapshot(grid_snapshot(e));
}

/// Core-0 worker for PCM reclamation and paced SPIFFS persistence.
extern "C" fn save_worker_trampoline(_: *mut core::ffi::c_void) {
    save_worker();
    unsafe { vTaskDelete(core::ptr::null_mut()) }
}

fn service_worker_jobs(pending: &mut VecDeque<SaveJob>) {
    // Serialize the newest /grid mirror — mailbox coalesces drags, so at
    // most one JSON build per tick regardless of command rate.
    if let Some(snap) = app::take_grid_snapshot() {
        app::publish_grid(grid_json(&snap));
    }
    drop(app::take_sample_drops());
    for job in app::take_save_jobs() {
        match job {
            SaveJob::DropSample(data) => drop(data),
            SaveJob::PresetLoad(name) => {
                let loaded = std::fs::read(preset_path(&name))
                    .ok()
                    .and_then(|pak| LoadedPreset::decode(&pak));
                if let Some(loaded) = loaded {
                    app::stage_loaded_preset(loaded);
                    info!("drum: preset '{name}' staged");
                } else {
                    log::warn!("drum: preset '{name}' missing or invalid");
                }
            }
            write => pending.push_back(write),
        }
    }
}

fn save_worker() {
    let mut pending = VecDeque::new();
    // Sweep orphan .tmp files — residue of writes whose rename failed (the
    // old code hit ERR_CONFLICTING_NAME on every overwrite). The real file
    // always has a consistent (if older) blob; RAM holds the newest state.
    if let Ok(dir) = std::fs::read_dir("/spiffs") {
        for e in dir.flatten() {
            if e.file_name().to_string_lossy().ends_with(".tmp") {
                wait_for_audio_idle(&mut pending);
                let _ = std::fs::remove_file(e.path());
            }
        }
    }
    loop {
        service_worker_jobs(&mut pending);
        if let Some(job) = pending.pop_front() {
            match job {
                SaveJob::Blob(path, blob) => {
                    if blob_write(path, &blob, &mut pending) {
                        info!("drum: {path} saved ({})", blob.len());
                    }
                }
                SaveJob::Sample(part, raw) => {
                    let path = format!("/spiffs/p{part}.s16");
                    if blob_write(&path, &raw, &mut pending) {
                        info!("drum: sample p{} saved ({} frames)", part, raw.len() / 2);
                    }
                }
                SaveJob::SampleData(part, data) => {
                    let raw = i16_to_s16(&data);
                    let path = format!("/spiffs/p{part}.s16");
                    if blob_write(&path, &raw, &mut pending) {
                        info!("drum: sample p{} saved ({} frames)", part, data.len());
                    }
                }
                SaveJob::ClearSample(part) => {
                    wait_for_audio_idle(&mut pending);
                    let _ = std::fs::remove_file(format!("/spiffs/p{part}.s16"));
                }
                SaveJob::PresetWrite(name, pak) => {
                    if blob_write(&preset_path(&name), &pak, &mut pending) {
                        info!("drum: preset '{}' saved ({} B)", name, pak.len());
                    }
                }
                SaveJob::PresetDelete(name) => {
                    wait_for_audio_idle(&mut pending);
                    let _ = std::fs::remove_file(preset_path(&name));
                }
                // service_worker_jobs intercepts these before they reach
                // `pending`; if one ever slips through, lose the job — not
                // the worker (a panic takes the whole chip down anyway).
                SaveJob::PresetLoad(_) | SaveJob::DropSample(_) => {
                    log::error!("drum: non-write job reached the save queue — dropped")
                }
            }
        } else {
            std::thread::sleep(std::time::Duration::from_millis(30));
        }
    }
}

fn run(mut tx: I2sDriver<'static, I2sTx>) {
    // First boot on a fresh chip formats the SPIFFS partition inside the
    // mount call — ~30 s of bus-suspending erases. Hold silence until it
    // returns; the timeout means a broken mount can never mute the box.
    rinsynth_esp32_hw::web::wait_storage_ready(std::time::Duration::from_secs(60));
    // Channel starts READY — writes stall until the DMA clock runs.
    tx.tx_enable().expect("tx_enable");
    unsafe {
        esp_idf_hal::task::create(
            save_worker_trampoline,
            c"drum-save",
            12 * 1024,
            core::ptr::null_mut(),
            4,
            Some(esp_idf_hal::cpu::Core::Core0),
        )
        .expect("create save worker");
    }
    let mut events = control::event_receiver().expect("event receiver");
    let mut rt = control::rt_receiver().expect("rt receiver");
    let mut cmds = app::command_consumer().expect("drum command receiver");
    let mut engine = DrumEngine::new(SAMPLE_RATE);

    // Persistence restore is deferred until the web stack has mounted SPIFFS
    // (web::start owns it — a read before that races the mount). The starter
    // groove plays meanwhile; saved patterns land on top.
    starter_pattern(&mut engine);
    info!("drum: starter pattern written");
    let mut pats_loaded = false;
    // Chunked sample restore: after kit/pats land, one slot per block so
    // the file reads + PSRAM installs don't stall the demo groove.
    let mut restore_part: Option<u8> = None;
    // Boot demo: play the first pattern ~30 s or until live input.
    engine.seq.transport(Transport::Start);
    publish_grid(&engine);

    let mut renderer = BlockRenderer::default();
    let mut blocks: u32 = 0;
    let mut mon_next: u32 = (SAMPLE_RATE / FRAMES as u32) * 2;
    let mut demo_blocks_left: u32 = (SAMPLE_RATE / FRAMES as u32) * 30;
    let mut worst_us: i64 = 0;
    let mut sum_us: i64 = 0;
    let mut n_us = 0i64;
    let mut lates = 0u32;
    let mut grid_dirty = false;
    let mut last_clock_block: u32 = 0;
    let mut last_ext_bpm: f32 = 0.0;
    let mut step_buf = [rinsynth_model::types::StereoSample::ZERO; FRAMES];
    let mut midi_map = midi_map::MidiMapTable::new();

    loop {
        control::set_loop_stage(1);
        if let Some(table) = midi_map::take_active_table() {
            midi_map = table;
        }
        let was_playing = engine.seq.playing();
        let mut triggered = false;
        let mut mapped_dirty = false;
        while let Some(routed) = events.pop_routed() {
            if matches!(routed.event.kind, SynthEventKind::NoteOn) {
                status::notify(status::Event::MidiActivity);
            }
            let handled = midi_map.evaluate(routed.channel, &routed.event, |tid, norm| {
                if let Some(cmd) = midi_targets::apply_target(tid, norm) {
                    apply_cmd(
                        &mut engine,
                        cmd,
                        &mut triggered,
                        &mut demo_blocks_left,
                        &mut restore_part,
                    );
                    midi_map::push_feedback(tid, norm);
                    mapped_dirty = true;
                }
            });
            if !handled {
                if let SynthEventKind::NoteOn = routed.event.kind {
                    triggered = true;
                    app::note_audio_activity();
                    engine.note_on(routed.event.note, (routed.event.velocity * 127.0) as u8);
                    // Only the *boot demo* yields to live input — a user's
                    // own playing pattern keeps running under pad hits.
                    if demo_blocks_left > 0 {
                        demo_blocks_left = 0;
                        engine.seq.transport(Transport::Stop);
                    }
                }
            }
        }
        if mapped_dirty {
            grid_dirty = true;
        }
        control::set_loop_stage(2);
        while let Some(b) = rt.pop() {
            match b {
                0xF8 => {
                    engine.seq.midi_clock();
                    last_clock_block = blocks;
                }
                // External transport ends the boot demo like a UI press —
                // otherwise the demo's expiry would Stop a live sequence.
                0xFA => {
                    engine.seq.transport(Transport::Start);
                    demo_blocks_left = 0;
                }
                0xFB => {
                    engine.seq.transport(Transport::Continue);
                    demo_blocks_left = 0;
                }
                0xFC => {
                    engine.seq.transport(Transport::Stop);
                    demo_blocks_left = 0;
                }
                _ => {}
            }
        }
        // Tracked clock tempo → sequencer display + tempo-synced FX. The
        // grid mirror republishes only on a real tempo change.
        if let Some(bpm) = control::take_clock_bpm() {
            engine.seq.set_bpm(bpm);
            engine.set_fx_bpm(bpm);
            if (bpm - last_ext_bpm).abs() > 0.2 {
                last_ext_bpm = bpm;
                grid_dirty = true;
            }
        }
        // Clock-loss watchdog: a master clock can vanish without a Stop
        // byte (clock output muted, cable pulled). ~1.75 s without a
        // pulse while playing → fall back to the internal clock.
        if engine.seq.ext_sync()
            && engine.seq.playing()
            && blocks.wrapping_sub(last_clock_block) > 600
        {
            engine.seq.external_clock_lost();
            grid_dirty = true;
        }
        control::set_loop_stage(3);
        // Install staged uploads BEFORE draining commands: a `save` issued
        // right after `POST /sample` must see the new sample/engine.
        if let Some((part, data)) = app::take_upload() {
            if let Some(p) = Part::from_index(part as usize) {
                let frames = data.len();
                install_sample(&mut engine, p, data);
                engine.set_engine(p, EngineKind::Sample);
                info!("drum: part {part} sample loaded ({frames} frames)");
                kit_save(&engine);
            } else if data.capacity() != 0 {
                app::queue_save(SaveJob::DropSample(data));
            }
            grid_dirty = true;
        }
        if let Some(loaded) = app::take_loaded_preset() {
            apply_loaded_preset(&mut engine, loaded);
            restore_part = None;
            pats_loaded = true;
            grid_dirty = true;
        }
        if let Some((1, name)) = app::take_preset_op() {
            preset_save(&engine, &name);
        }
        while let Some(cmd) = cmds.pop() {
            grid_dirty = true;
            apply_cmd(
                &mut engine,
                cmd,
                &mut triggered,
                &mut demo_blocks_left,
                &mut restore_part,
            );
        }
        control::set_loop_stage(4);
        if !pats_loaded && control::web_ready() {
            pats_loaded = true;
            if patterns_load(&mut engine) {
                info!("drum: patterns loaded from /spiffs/pats.bin");
            }
            // Kit + sample restores run unconditionally — a missing kit blob
            // still leaves SPIFFS samples worth loading (and vice versa).
            if kit_load(&mut engine) {
                info!("drum: kit restored from /spiffs/kit.bin");
            }
            restore_part = Some(0);
            grid_dirty = true;
        }
        if let Some(p) = restore_part {
            if app::sample_retire_room(1) {
                samples_load_one(&mut engine, p as usize);
                restore_part = (p as usize + 1 < PART_COUNT).then_some(p + 1);
                grid_dirty = true;
            }
        }

        if demo_blocks_left > 0 {
            demo_blocks_left -= 1;
            if demo_blocks_left == 0 && engine.seq.playing() {
                engine.seq.transport(Transport::Stop);
                grid_dirty = true;
            }
        }

        control::set_loop_stage(5);
        let mut peak = 0.0f32;
        if engine.seq.playing() {
            app::note_audio_activity();
        }
        // OTA modal silence: flash sector erases stall XIP on both cores,
        // so rendering during an upload only produces crackle. Queues keep
        // draining so control state stays coherent; the DSP just sleeps —
        // same behavior as the sibling firmwares.
        let ota_mute = rinsynth_esp32_hw::ota::is_active();
        let t0 = unsafe { esp_timer_get_time() };
        if ota_mute {
            step_buf.fill(rinsynth_model::types::StereoSample::ZERO);
        } else {
            engine.process_block(&mut step_buf);
        }
        let mut i = 0usize;
        renderer.generate(&mut || {
            let s = step_buf[i];
            i += 1;
            s
        }, false, &mut peak);
        // Muted blocks aren't render work — don't poison the timing stats.
        let dt = if ota_mute {
            0
        } else {
            unsafe { esp_timer_get_time() - t0 }
        };
        if dt > worst_us {
            worst_us = dt;
        }
        sum_us += dt;
        n_us += 1;
        if dt > BLOCK_US as i64 {
            lates += 1;
            status::notify(status::Event::Overload);
        }
        let voices = engine.active_voices();
        if engine.seq.playing() || voices > 0 || triggered {
            app::note_audio_activity();
        } else {
            app::inc_quiet_blocks();
        }
        control::set_active_voices(voices);
        app::publish_transport(
            engine.seq.bpm(),
            engine.seq.playing(),
            engine.seq.pattern_idx,
            (engine.seq.step() + rinsynth_drum::STEPS - 1) % rinsynth_drum::STEPS,
        );

        control::set_loop_stage(6);
        if tx.write(renderer.bytes(), 1000).is_err() {
            control::note_tx_err();
            status::notify(status::Event::Overload);
        }
        blocks = blocks.wrapping_add(1);
        control::set_render_blocks(blocks);

        control::set_loop_stage(7);
        if grid_dirty || was_playing != engine.seq.playing() {
            publish_grid(&engine);
            grid_dirty = false;
        }
        if blocks >= mon_next {
            control::set_render_stats(
                if n_us > 0 { (sum_us / n_us) as u32 } else { 0 },
                worst_us as u32,
                lates,
                rinsynth_drum::PART_COUNT as u32,
            );
            info!(
                "mon: heap={} avg={}us worst={}us/{}us lates={} voices={} peak={:.2}",
                unsafe { esp_get_free_heap_size() },
                if n_us > 0 { sum_us / n_us } else { 0 },
                worst_us,
                BLOCK_US,
                lates,
                engine.active_voices(),
                peak,
            );
            mon_next = blocks.wrapping_add((SAMPLE_RATE / FRAMES as u32) * 10);
            sum_us = 0;
            n_us = 0;
            worst_us = 0;
            lates = 0;
        }
        control::set_loop_stage(0);
        esp_idf_hal::delay::FreeRtos::delay_ms(0);
    }
}
