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
    index_html: INDEX_HTML,
    handle_cmd: cmd,
    syx_handler: None,
    sample_handler: Some(sample_upload),
    grid_handler: Some(grid_json),
};

/// Boot-time registration: page + command table + grid handler.
pub fn init() {
    web::init_app(&WEBAPP);
}

fn grid_json() -> String {
    control::grid_json()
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
    // Persist verbatim — the body is already s16le in the file's format.
    // Writing here keeps the flash stall off the audio task (httpd has no
    // render deadline); kit_save on install persists the engine kind.
    let raw = &body[..body.len().min(rinsynth_drum::MAX_SAMPLES * 2)];
    if let Err(e) = std::fs::write(format!("/spiffs/p{part}.s16"), raw) {
        log::error!("drum: sample p{} persist failed: {e}", part);
    }
    let data: Vec<f32> = body
        .chunks_exact(2)
        .map(|c| i16::from_le_bytes([c[0], c[1]]) as f32 / 32768.0)
        .collect();
    let n = data.len();
    control::stage_sample(part, data);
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
        _ => return false,
    }
    true
}
