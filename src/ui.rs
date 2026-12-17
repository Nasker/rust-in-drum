//! Physical drum UI: transport, preset loader, and four live pads.

use esp_idf_hal::gpio::{InputPin, OutputPin};
use esp_idf_hal::spi::SpiAnyPins;
use log::{info, warn};
use rinsynth_drum::{Part, Transport, PART_COUNT, PATTERN_COUNT, STEPS};
use rinsynth_drum_esp32::control::{self as app, push_cmd, DrumCommand};
use rinsynth_esp32_hw::display::{Canvas, Display, Sh1106Spi, WIDTH};
use rinsynth_esp32_hw::input::{InputFrame, InputSource, PhysicalInputs};
use rinsynth_esp32_hw::status::{self, Status};
use rinsynth_fw::control;

const FPS_DELAY_MS: u32 = 40;
const SPLASH_FRAMES: u32 = 50; // ~2 s

#[derive(Clone, Copy, PartialEq)]
enum Screen {
    Home,
    Presets,
}

struct UiState {
    screen: Screen,
    presets: Vec<String>,
    preset_sel: usize,
    active_preset: Option<String>,
    frame: u32,
}

impl UiState {
    fn new() -> Self {
        Self {
            screen: Screen::Home,
            presets: Vec::new(),
            preset_sel: 0,
            active_preset: None,
            frame: 0,
        }
    }

    fn tick(&mut self, f: &InputFrame) {
        // Pads work from any screen.
        const PADS: [Part; 4] = [Part::Bd, Part::Sd, Part::Ch, Part::Cp];
        for (i, hit) in f.button_press.iter().enumerate() {
            if *hit {
                push_cmd(DrumCommand::Trigger {
                    part: PADS[i] as u8,
                    vel: 110,
                });
            }
        }

        let delta = f.encoder_delta + f.param_delta;
        match self.screen {
            Screen::Home => {
                let transport = app::transport_state();
                if f.encoder_dbl_click {
                    self.presets = app::preset_names();
                    self.preset_sel = self
                        .active_preset
                        .as_ref()
                        .and_then(|active| self.presets.iter().position(|name| name == active))
                        .unwrap_or(0);
                    self.screen = Screen::Presets;
                } else if f.encoder_long_press {
                    let pattern = (transport.pattern + 1) % PATTERN_COUNT;
                    push_cmd(DrumCommand::PatternSelect(pattern as u8));
                } else if f.encoder_click {
                    push_cmd(DrumCommand::Transport(if transport.playing {
                        Transport::Stop
                    } else {
                        Transport::Start
                    }));
                } else if delta != 0 {
                    let bpm = (transport.bpm + delta as f32).clamp(30.0, 300.0);
                    push_cmd(DrumCommand::Bpm(bpm));
                }
            }
            Screen::Presets => {
                if f.encoder_dbl_click {
                    self.screen = Screen::Home;
                } else if f.encoder_click {
                    if let Some(name) = self.presets.get(self.preset_sel).cloned() {
                        app::push_preset_op(2, name.clone());
                        self.active_preset = Some(name);
                        self.screen = Screen::Home;
                    }
                } else if delta != 0 && !self.presets.is_empty() {
                    self.preset_sel =
                        (self.preset_sel as i32 + delta).clamp(0, self.presets.len() as i32 - 1)
                            as usize;
                }
            }
        }
    }
}

const GLYPH_WIFI_ON: [u8; 8] = [
    0b00111100,
    0b01000010,
    0b10011001,
    0b00100100,
    0b01000010,
    0b00011000,
    0b00011000,
    0b00000000,
];

const GLYPH_WIFI_WAIT: [u8; 8] = [
    0b00100100,
    0b00000000,
    0b00011000,
    0b00000000,
    0b00000000,
    0b00011000,
    0b00011000,
    0b00000000,
];

const GLYPH_MIDI: [u8; 8] = [
    0b00111100,
    0b01011010,
    0b10100101,
    0b10000001,
    0b10100101,
    0b01000010,
    0b00111100,
    0b00000000,
];

const GLYPH_VOICE: [u8; 8] = [
    0b00001000,
    0b00011010,
    0b01111001,
    0b01111011,
    0b01111001,
    0b00011010,
    0b00001000,
    0b00000000,
];

fn render_home(st: &UiState, c: &mut Canvas) {
    let snap = status::snapshot();
    match snap.status {
        Status::Error => {
            c.fill_rect(1, 1, 29, 9, true);
            c.draw_str(3, 2, "!WEB", 1, false);
        }
        _ if control::web_ready() => {
            c.draw_icon8(2, 2, &GLYPH_WIFI_ON, true);
            c.draw_str(12, 2, "WEB", 1, true);
        }
        _ => {
            if (st.frame / 8) % 2 == 0 {
                c.draw_icon8(2, 2, &GLYPH_WIFI_WAIT, true);
            }
            c.draw_str(12, 2, "AP..", 1, true);
        }
    }

    if snap.midi_active {
        c.fill_rect(36, 1, 34, 9, true);
        c.draw_icon8(38, 2, &GLYPH_MIDI, false);
        c.draw_str(48, 2, "MIDI", 1, false);
    } else if control::midi_seen() {
        c.draw_icon8(38, 2, &GLYPH_MIDI, true);
        c.draw_str(48, 2, "MIDI", 1, true);
    } else {
        c.draw_icon8(38, 2, &GLYPH_MIDI, true);
        c.draw_str(48, 2, "--", 1, true);
    }

    let voices = control::active_voices();
    if snap.overload_active {
        c.fill_rect(76, 1, 51, 9, true);
        c.draw_str(80, 2, "!SHED!", 1, false);
    } else {
        c.draw_icon8(74, 2, &GLYPH_VOICE, true);
        c.draw_str(84, 2, &format!("{voices}/{PART_COUNT}"), 1, true);
    }
    c.hline(0, 11, WIDTH as i32, true);

    let transport = app::transport_state();
    let mut header = format!(
        "P{} · {} · ",
        transport.pattern + 1,
        if transport.playing { "PLAY" } else { "STOP" }
    );
    let available = (WIDTH + 1) / 6 - header.chars().count();
    header.extend(
        st.active_preset
            .as_deref()
            .unwrap_or("LIVE KIT")
            .chars()
            .take(available),
    );
    c.draw_str_centered(14, &header, 1, true);
    c.draw_str_centered(24, &format!("{:.0} BPM", transport.bpm), 2, true);
    c.hline(0, 40, WIDTH as i32, true);

    for step in 0..STEPS {
        let x = 1 + step as i32 * 8;
        if transport.playing && step == transport.step {
            c.fill_rect(x, 43, 6, 4, true);
        } else {
            c.rect(x, 43, 6, 4, true);
        }
    }
    c.draw_str(0, 52, "AP", 1, true);
    c.draw_str(13, 52, "rinsynth-drum", 1, true);
    let count = format!("v{voices}");
    c.draw_str(109 - Canvas::str_width(&count, 1), 52, &count, 1, true);
    c.draw_str(111, 52, "RDY", 1, true);
}

fn render_presets(st: &UiState, c: &mut Canvas) {
    c.draw_str_centered(2, "PRESETS", 1, true);
    c.hline(0, 10, WIDTH as i32, true);
    if st.presets.is_empty() {
        c.draw_str_centered(24, "(no presets)", 1, true);
        return;
    }
    let top = st.preset_sel.saturating_sub(3);
    for (row, name) in st.presets.iter().skip(top).take(4).enumerate() {
        let y = 14 + row as i32 * 12;
        let focused = top + row == st.preset_sel;
        if focused {
            c.fill_rect(0, y, WIDTH as i32, 11, true);
        }
        c.draw_str(4, y + 2, name, 1, !focused);
    }
}

fn render_ota(c: &mut Canvas) {
    let (rx, total) = rinsynth_esp32_hw::ota::progress();
    c.draw_str_centered(8, "FIRMWARE UPDATE", 1, true);
    c.draw_str_centered(20, "AUDIO MUTED", 1, true);
    let pct = if total > 0 { ((rx.min(total)) * 100 / total) as i32 } else { 0 };
    c.rect(8, 34, (WIDTH - 16) as i32, 12, true);
    if pct > 0 {
        c.fill_rect(9, 35, (WIDTH - 18) as i32 * pct / 100, 10, true);
    }
    let msg = if total > 0 {
        format!("RECV {}/{} KB", rx / 1024, total / 1024)
    } else {
        "RECEIVING...".to_string()
    };
    c.draw_str_centered(52, &msg, 1, true);
}

fn ui_task_loop(drv: &mut Sh1106Spi<'static>, inputs: &mut Option<PhysicalInputs<'static>>) {
    let mut canvas = Canvas::new();
    canvas.draw_str(1, 18, "RUST", 2, true);
    canvas.draw_str(53, 18, "IN", 2, true);
    canvas.draw_str(81, 18, "DRUM", 2, true);
    canvas.draw_str_centered(42, "808/909 HYBRID", 1, true);
    drv.flush(&canvas);
    let mut splash = 0u32;
    let mut st = UiState::new();
    loop {
        st.frame = st.frame.wrapping_add(1);
        if let Some(inp) = inputs.as_mut() {
            let f = inp.poll();
            if splash >= SPLASH_FRAMES {
                st.tick(&f);
            }
        }
        if splash < SPLASH_FRAMES {
            splash += 1;
        }
        let ota = rinsynth_esp32_hw::ota::is_active();
        if splash >= SPLASH_FRAMES || ota {
            canvas.clear();
            if ota {
                render_ota(&mut canvas);
            } else {
                match st.screen {
                    Screen::Home => render_home(&st, &mut canvas),
                    Screen::Presets => render_presets(&st, &mut canvas),
                }
            }
            drv.flush(&canvas);
        }
        esp_idf_hal::delay::FreeRtos::delay_ms(FPS_DELAY_MS);
    }
}

/// Initialize SPI OLED + encoder + pads, then spawn the UI task.
#[allow(clippy::too_many_arguments)]
pub fn init<SPI, SCLK, MOSI, RES, DC, CS>(
    spi: SPI,
    sclk: SCLK,
    mosi: MOSI,
    res: RES,
    dc: DC,
    cs: CS,
    btn0: impl InputPin + Send + 'static,
    btn1: impl InputPin + Send + 'static,
    btn2: impl InputPin + Send + 'static,
    btn3: impl InputPin + Send + 'static,
    enc_clk: impl InputPin + Send + 'static,
    enc_dt: impl InputPin + Send + 'static,
    enc_sw: impl InputPin + Send + 'static,
) where
    SPI: SpiAnyPins + Send + 'static,
    SCLK: OutputPin + Send + 'static,
    MOSI: OutputPin + Send + 'static,
    RES: OutputPin + Send + 'static,
    DC: OutputPin + Send + 'static,
    CS: OutputPin + Send + 'static,
{
    let mut inputs = match PhysicalInputs::new(btn0, btn1, btn2, btn3, enc_clk, enc_dt, enc_sw) {
        Ok(inp) => Some(inp),
        Err(e) => {
            warn!("drum-ui: physical inputs init failed: {e:?}");
            None
        }
    };
    match Sh1106Spi::new(spi, sclk, mosi, res, dc, cs) {
        Ok(mut drv) => {
            info!("drum-ui: SH1106 SPI + inputs initialized");
            if let Err(e) = std::thread::Builder::new()
                .stack_size(8 * 1024)
                .name("drum-ui".into())
                .spawn(move || ui_task_loop(&mut drv, &mut inputs))
            {
                warn!("drum-ui: failed to spawn task: {e}");
            }
        }
        Err(e) => warn!("drum-ui: SPI display init failed: {e:?}"),
    }
}
