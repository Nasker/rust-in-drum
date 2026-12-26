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
- **Mixer**: per-part level / pan / FX send → 3-slot send-FX chain
  (delay / reverb / distortion / chorus, wet-only) with ESX-style routing —
  serial / parallel / 1→2 / 2→3, plus a per-part `fxdst` destination bus →
  master drive + soft clip
- **Internal step sequencer**: 8 patterns × 16 steps, per-step velocity,
  swing, sample-accurate triggering, internal BPM or 24 PPQN MIDI-clock sync
  (+start/stop/continue, auto-fallback ~1.75 s after clock loss). Kit,
  patterns and samples persist as paced SPIFFS blobs (idle-gated writes).
- **Named presets**: `/spiffs/prs_<name>.pak` snapshots — kit + patterns +
  sample payloads in one file.
- **Web UI**: step grid editor, transport, part params/mixer, FX, sample
  upload — sequencing lives in firmware, the site is the frontend
- **Observability**: `GET /stats` (render µs/lates, heaps, `xerr`/`mdrp`/
  `cdrp`/`rtdr` drop counters, reset reason), `GET /log` (last 64 records),
  render-stall watchdog, OTA modal silence. The `/grid` mirror is a
  plain-data snapshot serialized off the render core — same crackle fix
  as the FM firmware
- **OLED**: transport face only (BPM/pattern/step) — all editing is web

## Control surface

MIDI notes (GM-ish map: 36 BD, 38 SD, 42 CH, 46 OH, …), velocity = accent.
Web `k=` keys: `hit`, `pp`, `eng`, `bpm`, `swing`, `drive`, `tr`, `pat`,
`step`, `clr`, `save`, `load`, `fx`, `fxp`, `fxs`, `fxc`, `fxdst`.
`GET /grid` mirrors the sequencer; `GET /stats` shows render load;
`GET /log` tails the UART log. `v=` values are finite-checked — `NaN`/`inf`
are rejected instead of poisoning DSP params.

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
