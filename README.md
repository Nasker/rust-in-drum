# rinsynth-drum-esp32

ESP32-S3 standalone **808/909-style hybrid drum machine** in Rust — sibling
firmware to `rinsynth-esp32` (subtractive) and `rinsynth-fm-esp32` (DX7 FM).
Same hardware, same framework, rhythm brain.

## What's inside

- **12 parts** — BD SD LT MT HT CH OH CY RD CP RS CB — each mono, CH/OH choke
  each other
- **Two engines per part**: synthesized models (808↔909 character via
  tune/decay/tone) or a **user sample** uploaded per part (`POST /sample`,
  s16le mono, ≤ ~1.5 s, PSRAM-resident)
- **Mixer**: per-part level / pan / FX send → 3-slot serial send-FX chain
  (delay / reverb / distortion / chorus, wet-only) → master drive + soft clip
- **Internal step sequencer**: 8 patterns × 16 steps, per-step velocity,
  swing, sample-accurate triggering, internal BPM or 24 PPQN MIDI-clock sync
  (+start/stop/continue). NVS save/load.
- **Web UI**: step grid editor, transport, part params/mixer, FX, sample
  upload — sequencing lives in firmware, the site is the frontend
- **OLED**: transport face only (BPM/pattern/step) — all editing is web

## Control surface

MIDI notes (GM-ish map: 36 BD, 38 SD, 42 CH, 46 OH, …), velocity = accent.
Web `k=` keys: `hit`, `pp`, `eng`, `bpm`, `swing`, `drive`, `tr`, `pat`,
`step`, `clr`, `save`, `load`, `fx`, `fxp`. `GET /grid` mirrors the
sequencer; `GET /stats` shows render load.

## Build / flash

Same as the siblings:

```bash
cargo +esp build --release
espflash save-image --chip esp32s3 --flash-size 16mb \
  target/xtensa-esp32s3-espidf/release/rinsynth-drum-esp32 /tmp/drum.bin
curl --data-binary @/tmp/drum.bin http://<board>/ota
curl -X POST http://<board>/ota/reboot
```

DSP lives in `../audio-tools/crates/rinsynth-drum` — `cargo test -p
rinsynth-drum` for the host suite.
