//! Drum firmware surface for the shared `rinsynth_esp32_hw::web` stack:
//! page bytes, the app-owned `k=` command keys, `POST /sample` uploads and
//! the `GET /grid` sequencer mirror.
//!
//! Shared keys (`on`/`off`/`usb`/`wstop`/`wpow`/`dl`) are handled by the
//! hardware crate before anything reaches `cmd` here.

use rinsynth_drum::{EngineKind, FxKind, PartParam, Transport};
use rinsynth_esp32_hw::web::{self, query_param, WebApp};
use rinsynth_drum_esp32::control::{self, push_cmd, DrumCommand};

const INDEX_HTML: &str = include_str!("index.html");

static WEBAPP: WebApp = WebApp {
    ap_ssid: "rinsynth-drum",
    hostname: Some("rindrum"),
    usb_name: Some("RUST IN DRUM"),
    index_html: INDEX_HTML,
    handle_cmd: cmd,
    syx_handler: None,
    sample_handler: Some(sample_upload),
    grid_handler: Some(grid_json),
    preset_handler: Some(dpreset),
    logo_svg: Some(include_bytes!("logo.svg")),
};

/// Boot-time registration: page + command table + grid handler.
pub fn init() {
    web::init_app(&WEBAPP);
}

fn grid_json() -> String {
    control::grid_json()
}

/// `GET /dpreset` — named kit+patterns+samples snapshots in `/spiffs/prs_*.pak`.
///   bare            → {"presets":[...]} (sorted)
///   op=save&n=name  → stage the snapshot on the audio task → SaveJob write
///   op=load&n=name  → stage the recall on the audio task
///   op=del&n=name   → worker unlink (no live state involved)
fn dpreset(uri: &str) -> String {
    let query = uri.split_once('?').map(|(_, q)| q).unwrap_or("");
    let op = query_param(query, "op").unwrap_or("list");
    let name = query_param(query, "n")
        .map(|n| {
            n.chars()
                .filter(|c| c.is_ascii_alphanumeric() || *c == '-' || *c == '_')
                .take(20)
                .collect::<String>()
        })
        .unwrap_or_default();
    match op {
        "save" if !name.is_empty() => {
            control::push_preset_op(1, name);
            "{\"ok\":true}".into()
        }
        "load" if !name.is_empty() => {
            control::queue_save(control::SaveJob::PresetLoad(name));
            "{\"ok\":true}".into()
        }
        "del" if !name.is_empty() => {
            control::queue_save(control::SaveJob::PresetDelete(name));
            "{\"ok\":true}".into()
        }
        "save" | "load" | "del" => "{\"ok\":false,\"err\":\"missing name\"}".into(),
        _ => {
            let list = control::preset_names()
                .iter()
                .map(|n| format!("\"{n}\""))
                .collect::<Vec<_>>()
                .join(",");
            format!("{{\"presets\":[{list}]}}")
        }
    }
}

/// `POST /sample?part=N` — raw signed 16-bit LE mono @ 44.1 kHz. The web
/// page decodes WAV client-side; the device only ever sees PCM.
fn sample_upload(uri: &str, body: &[u8]) -> (u16, String) {
    let query = uri.split_once('?').map(|(_, q)| q).unwrap_or("");
    let Some(part) = query_param(query, "part").and_then(|s| s.parse::<u8>().ok()) else {
        return (400, "{\"err\":\"missing part\"}".into());
    };
    if part >= rinsynth_drum::PART_COUNT as u8 {
        return (400, "{\"err\":\"bad part\"}".into());
    }
    if body.len() < 4 || body.len() % 2 != 0 {
        return (400, "{\"err\":\"need s16le pcm\"}".into());
    }
    // Persist via the save worker — direct fs::write here would still stall
    // the shared flash+PSRAM bus during playback. The body is already s16le
    // in the file's format; kit_save on install persists the engine kind.
    let raw = body[..body.len().min(rinsynth_drum::MAX_SAMPLES * 2)].to_vec();
    let pcm = control::s16_to_i16(&raw);
    control::queue_save(control::SaveJob::Sample(part, raw));
    let n = pcm.len();
    control::stage_sample(part, pcm);
    (200, format!("{{\"ok\":true,\"frames\":{n}}}"))
}

/// App-owned `k=` keys:
///   hit&p=N&v=0..127          test pad
///   pp&p=N&n=tune|decay|tone|level|pan|send&v=0..1
///   pp&p=N&n=fmode|fcut|fres|dtype|drv|dmix&v — channel strip (mode/type are 0..4)
///   eng&p=N&v=0|1             engine select (model|sample)
///   bpm / swing / drive
///   tr&v=0|1|2                stop | start | continue
///   pat&v=0..7                pattern select
///   step&p=N&s=0..15&v=0..127 pattern edit
///   clr / save / load         pattern ops
///   fx&s=0..2&k=off|delay|reverb|dist|chorus
///   fxp&s=0..2&i=0|1&v=0..1
///   fxs&s=0..2&v=0|1            tempo sync (delay time → beat divisions)
///   fxc&v=0..3                  FX chain: serial | parallel | 1→2 | 2→3
fn cmd(q: &str) -> bool {
    let k = query_param(q, "k").unwrap_or("");
    let v = || query_param(q, "v").and_then(|s| s.parse::<f32>().ok());
    let part = || query_param(q, "p").and_then(|s| s.parse::<u8>().ok());
    let send = |c| push_cmd(c);
    match k {
        "hit" => {
            let (Some(p), Some(v)) = (part(), v()) else { return true };
            send(DrumCommand::Trigger {
                part: p,
                vel: (v * 127.0).clamp(0.0, 127.0) as u8,
            });
        }
        "pp" => {
            let (Some(p), Some(n), Some(v)) = (
                part(),
                query_param(q, "n"),
                v(),
            ) else {
                return true;
            };
            if let Some(param) = PartParam::from_name(n) {
                send(DrumCommand::PartParam {
                    part: p,
                    param,
                    value: v,
                });
            }
        }
        "eng" => {
            let (Some(p), Some(v)) = (part(), v()) else { return true };
            send(DrumCommand::Engine {
                part: p,
                kind: if v >= 0.5 {
                    EngineKind::Sample
                } else {
                    EngineKind::Model
                },
            });
        }
        "bpm" => {
            if let Some(v) = v() {
                send(DrumCommand::Bpm(v));
            }
        }
        "swing" => {
            if let Some(v) = v() {
                send(DrumCommand::Swing(v));
            }
        }
        "drive" => {
            if let Some(v) = v() {
                send(DrumCommand::Drive(v));
            }
        }
        "tr" => {
            if let Some(v) = v() {
                let t = match v as i32 {
                    1 => Transport::Start,
                    2 => Transport::Continue,
                    _ => Transport::Stop,
                };
                send(DrumCommand::Transport(t));
            }
        }
        "pat" => {
            if let Some(v) = v() {
                send(DrumCommand::PatternSelect(v as u8));
            }
        }
        "step" => {
            let (Some(p), Some(s), Some(v)) = (
                part(),
                query_param(q, "s").and_then(|s| s.parse::<u8>().ok()),
                v(),
            ) else {
                return true;
            };
            send(DrumCommand::Step {
                part: p,
                step: s,
                vel: (v * 127.0).clamp(0.0, 127.0) as u8,
            });
        }
        "mute" => {
            if let (Some(p), Some(v)) = (part(), v()) {
                if (p as usize) < rinsynth_drum::PART_COUNT {
                    send(DrumCommand::Mute { part: p, muted: v != 0.0 });
                }
            }
        }
        "clr" => send(DrumCommand::PatternClear),
        "save" => send(DrumCommand::PatternsSave),
        "load" => send(DrumCommand::PatternsLoad),
        "fx" => {
            let (Some(s), Some(name)) = (
                query_param(q, "s").and_then(|s| s.parse::<u8>().ok()),
                query_param(q, "n"),
            ) else {
                return true;
            };
            send(DrumCommand::FxKind {
                slot: s,
                kind: FxKind::from_name(name),
            });
        }
        "fxp" => {
            let (Some(s), Some(i), Some(v)) = (
                query_param(q, "s").and_then(|s| s.parse::<u8>().ok()),
                query_param(q, "i").and_then(|s| s.parse::<u8>().ok()),
                v(),
            ) else {
                return true;
            };
            send(DrumCommand::FxParam {
                slot: s,
                which: i,
                value: v,
            });
        }
        "fxs" => {
            let (Some(s), Some(v)) = (
                query_param(q, "s").and_then(|s| s.parse::<u8>().ok()),
                v(),
            ) else {
                return true;
            };
            send(DrumCommand::FxSync { slot: s, on: v != 0.0 });
        }
        "fxc" => {
            if let Some(v) = v() {
                send(DrumCommand::FxChain(v as u8));
            }
        }
        _ => return false,
    }
    true
}
