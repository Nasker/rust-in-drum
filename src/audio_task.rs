//! ESP-IDF audio task adapter for the drum firmware — Core 1 render loop.
//!
//! Drains the shared event ring (note-ons → parts) + realtime queue (clock/
//! transport → sequencer) + app command ring, renders blocks through the
//! framework BlockRenderer, publishes render stats and the `/grid` mirror.
//! Boots into a demo groove so a fresh flash announces itself; the first
//! live input or transport command takes over.

use esp_idf_hal::i2s::{I2sDriver, I2sTx};
use esp_idf_sys::*;
use log::info;
use rinsynth_drum::{DrumEngine, Part, Transport};
use rinsynth_esp32_hw::status;
use rinsynth_drum_esp32::control::{self as app, DrumCommand};
use rinsynth_fw::audio::{render::BlockRenderer, BLOCK_US, FRAMES, SAMPLE_RATE};
use rinsynth_fw::control;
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
// NVS persistence — namespace "drum", key "pats": 8×12×16 bytes + bpm + swing.
// ---------------------------------------------------------------------------

const PATS_BLOB_LEN: usize = rinsynth_drum::PATTERN_COUNT * rinsynth_drum::PART_COUNT * rinsynth_drum::STEPS;

fn patterns_save(e: &DrumEngine) {
    let mut blob = Vec::with_capacity(PATS_BLOB_LEN + 8);
    for pat in e.seq.patterns.iter() {
        for row in pat.steps.iter() {
            blob.extend_from_slice(row);
        }
    }
    blob.extend_from_slice(&e.seq.bpm().to_le_bytes());
    blob.extend_from_slice(&e.seq.swing().to_le_bytes());
    unsafe {
        let mut h: nvs_handle_t = 0;
        if nvs_open(c"drum".as_ptr(), nvs_open_mode_t_NVS_READWRITE, &mut h) != ESP_OK {
            return;
        }
        let ok = nvs_set_blob(h, c"pats".as_ptr(), blob.as_ptr().cast(), blob.len())
            == ESP_OK
            && nvs_commit(h) == ESP_OK;
        nvs_close(h);
        info!("drum: patterns {} ({})", if ok { "saved" } else { "save failed" }, blob.len());
    }
}

fn patterns_load(e: &mut DrumEngine) -> bool {
    unsafe {
        let mut h: nvs_handle_t = 0;
        if nvs_open(c"drum".as_ptr(), nvs_open_mode_t_NVS_READONLY, &mut h) != ESP_OK {
            return false;
        }
        let mut len = 0usize;
        let mut blob = Vec::new();
        if nvs_get_blob(h, c"pats".as_ptr(), core::ptr::null_mut(), &mut len) == ESP_OK
            && len >= PATS_BLOB_LEN
        {
            blob.resize(len, 0u8);
            if nvs_get_blob(h, c"pats".as_ptr(), blob.as_mut_ptr().cast(), &mut len) != ESP_OK {
                nvs_close(h);
                return false;
            }
        } else {
            nvs_close(h);
            return false;
        }
        nvs_close(h);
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
        }
        true
    }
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

/// `/grid` mirror: current pattern + transport state.
fn publish_grid(e: &DrumEngine) {
    let mut j = String::with_capacity(600);
    j.push_str(&format!(
        "{{\"bpm\":{},\"swing\":{},\"play\":{},\"pat\":{},\"step\":{},\"steps\":[",
        e.seq.bpm(),
        e.seq.swing(),
        e.seq.playing() as u8,
        e.seq.pattern_idx,
        e.seq.step(),
    ));
    for (p, row) in e.seq.patterns[e.seq.pattern_idx].steps.iter().enumerate() {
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
    for s in 0..3 {
        if s > 0 {
            j.push(',');
        }
        j.push('"');
        j.push_str(e.fx_kind(s).name());
        j.push('"');
    }
    j.push_str("],\"send\":[");
    for p in 0..rinsynth_drum::PART_COUNT {
        if p > 0 {
            j.push(',');
        }
        j.push_str(&format!("{}", e.part_params(Part::from_index(p).unwrap()).send));
    }
    // Channel strip per part: [fmode, fcut, fres, dtype, drv, dmix].
    j.push_str("],\"strip\":[");
    for p in 0..rinsynth_drum::PART_COUNT {
        if p > 0 {
            j.push(',');
        }
        let pp = e.part_params(Part::from_index(p).unwrap());
        j.push_str(&format!(
            "[{},{},{},{},{},{}]",
            pp.fmode, pp.fcut, pp.fres, pp.dtype, pp.drv, pp.dmix
        ));
    }
    j.push_str("]}");
    app::publish_grid(j);
}

fn run(mut tx: I2sDriver<'static, I2sTx>) {
    // Channel starts READY — writes stall until the DMA clock runs.
    tx.tx_enable().expect("tx_enable");
    let mut events = control::event_receiver().expect("event receiver");
    let mut rt = control::rt_receiver().expect("rt receiver");
    let mut cmds = app::command_consumer().expect("drum command receiver");
    let mut engine = DrumEngine::new(SAMPLE_RATE);

    // NVS pattern load is deferred until the web stack has initialized the
    // NVS partition (web::start owns it — nvs_open before that races init).
    // The starter groove plays meanwhile; saved patterns land on top.
    starter_pattern(&mut engine);
    info!("drum: starter pattern written");
    let mut pats_loaded = false;
    publish_grid(&engine);
    // Boot demo: play the first pattern ~30 s or until live input.
    engine.seq.transport(Transport::Start);

    let mut renderer = BlockRenderer::default();
    let mut blocks: u32 = 0;
    let mut mon_next: u32 = (SAMPLE_RATE / FRAMES as u32) * 2;
    let mut demo_blocks_left: u32 = (SAMPLE_RATE / FRAMES as u32) * 30;
    let mut worst_us: i64 = 0;
    let mut sum_us: i64 = 0;
    let mut n_us = 0i64;
    let mut lates = 0u32;
    let mut grid_dirty = false;
    let mut step_buf = [rinsynth_model::types::StereoSample::ZERO; FRAMES];

    loop {
        control::set_loop_stage(1);
        while let Some(ev) = events.pop() {
            match ev.kind {
                SynthEventKind::NoteOn => {
                    status::notify(status::Event::MidiActivity);
                    engine.note_on(ev.note, (ev.velocity * 127.0) as u8);
                    // Only the *boot demo* yields to live input — a user's
                    // own playing pattern keeps running under pad hits.
                    if demo_blocks_left > 0 {
                        demo_blocks_left = 0;
                        engine.seq.transport(Transport::Stop);
                    }
                }
                _ => {}
            }
        }
        control::set_loop_stage(2);
        while let Some(b) = rt.pop() {
            match b {
                0xF8 => engine.seq.midi_clock(),
                0xFA => engine.seq.transport(Transport::Start),
                0xFB => engine.seq.transport(Transport::Continue),
                0xFC => engine.seq.transport(Transport::Stop),
                _ => {}
            }
        }
        control::set_loop_stage(3);
        while let Some(cmd) = cmds.pop() {
            grid_dirty = true;
            match cmd {
                DrumCommand::Trigger { part, vel } => {
                    if let Some(p) = Part::from_index(part as usize) {
                        engine.trigger(p, vel);
                    }
                }
                DrumCommand::PartParam { part, param, value } => {
                    if let Some(p) = Part::from_index(part as usize) {
                        engine.set_part_param(p, param, value);
                    }
                }
                DrumCommand::Engine { part, kind } => {
                    if let Some(p) = Part::from_index(part as usize) {
                        engine.set_engine(p, kind);
                    }
                }
                DrumCommand::Bpm(v) => engine.seq.set_bpm(v),
                DrumCommand::Swing(v) => engine.seq.set_swing(v),
                DrumCommand::Transport(t) => {
                    engine.seq.transport(t);
                    demo_blocks_left = 0;
                }
                DrumCommand::Step { part, step, vel } => {
                    engine.seq.set_step(part as usize, step as usize, vel)
                }
                DrumCommand::PatternSelect(i) => {
                    engine.seq.pattern_idx = (i as usize) % rinsynth_drum::PATTERN_COUNT;
                }
                DrumCommand::PatternClear => engine.seq.clear_pattern(),
                DrumCommand::PatternsSave => patterns_save(&engine),
                DrumCommand::PatternsLoad => {
                    patterns_load(&mut engine);
                }
                DrumCommand::FxKind { slot, kind } => {
                    engine.set_fx_kind(slot as usize, kind)
                }
                DrumCommand::FxParam { slot, which, value } => {
                    engine.set_fx_param(slot as usize, which, value)
                }
                DrumCommand::Drive(v) => engine.set_drive(v),
            }
        }
        control::set_loop_stage(4);
        if !pats_loaded && control::web_ready() {
            pats_loaded = true;
            if patterns_load(&mut engine) {
                info!("drum: patterns loaded from NVS");
                grid_dirty = true;
            }
        }
        if let Some((part, data)) = app::take_upload() {
            if let Some(p) = Part::from_index(part as usize) {
                engine.load_sample(p, &data);
                engine.set_engine(p, rinsynth_drum::EngineKind::Sample);
                info!("drum: part {} sample loaded ({} frames)", part, data.len());
            }
            grid_dirty = true;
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
        let t0 = unsafe { esp_timer_get_time() };
        engine.process_block(&mut step_buf);
        let mut i = 0usize;
        renderer.generate(&mut || {
            let s = step_buf[i];
            i += 1;
            s
        }, false, &mut peak);
        let dt = unsafe { esp_timer_get_time() } - t0;
        if dt > worst_us {
            worst_us = dt;
        }
        sum_us += dt;
        n_us += 1;
        if dt > BLOCK_US as i64 {
            lates += 1;
            status::notify(status::Event::Overload);
        }
        control::set_active_voices(engine.active_voices());

        control::set_loop_stage(6);
        if tx.write(renderer.bytes(), 1000).is_err() {
            status::notify(status::Event::Overload);
        }
        blocks = blocks.wrapping_add(1);
        control::set_render_blocks(blocks);

        control::set_loop_stage(7);
        if grid_dirty {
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
