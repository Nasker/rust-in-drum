//! Physical UI for the drum firmware — deliberately minimal. The web UI is
//! the editor; the OLED is a status face + a few pads.
//!
//! Home: status strip (WEB/MIDI/lates), big BPM, pattern + transport glyph,
//! 16 step dots with the live step lit. Encoder = BPM, click = play/stop,
//! double-click = part browser (encoder selects, click triggers), the four
//! FX buttons fire BD/SD/CH/CP from any screen.

use esp_idf_hal::gpio::{InputPin, OutputPin};
use esp_idf_hal::spi::SpiAnyPins;
use log::{info, warn};
use rinsynth_drum::{Part, Transport, PART_COUNT, PART_NAMES};
use rinsynth_drum_esp32::control::{push_cmd, DrumCommand};
use rinsynth_esp32_hw::display::{Canvas, Display, Sh1106Spi};
use rinsynth_esp32_hw::input::{InputFrame, InputSource, PhysicalInputs};
use rinsynth_fw::control;

const FPS_DELAY_MS: u32 = 40;
const SPLASH_FRAMES: u32 = 50; // ~2 s

#[derive(Clone, Copy, PartialEq)]
enum Screen {
    Home,
    Parts,
}

struct UiState {
    screen: Screen,
    bpm: f32,
    playing: bool,
    pattern: usize,
    part_sel: usize,
}

impl UiState {
    fn new() -> Self {
        Self {
            screen: Screen::Home,
            bpm: 120.0,
            playing: false,
            pattern: 0,
            part_sel: 0,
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

        if f.encoder_dbl_click {
            self.screen = match self.screen {
                Screen::Home => Screen::Parts,
                Screen::Parts => Screen::Home,
            };
            return;
        }
        if f.encoder_long_press {
            self.pattern = (self.pattern + 1) % rinsynth_drum::PATTERN_COUNT;
            push_cmd(DrumCommand::PatternSelect(self.pattern as u8));
            return;
        }
        if f.encoder_click {
            self.playing = !self.playing;
            push_cmd(DrumCommand::Transport(if self.playing {
                Transport::Start
            } else {
                Transport::Stop
            }));
            return;
        }
        let d = f.encoder_delta + f.param_delta;
        if d == 0 {
            return;
        }
        match self.screen {
            Screen::Home => {
                self.bpm = (self.bpm + d as f32).clamp(30.0, 300.0);
                push_cmd(DrumCommand::Bpm(self.bpm));
            }
            Screen::Parts => {
                let n = PART_COUNT as i32;
                self.part_sel = ((self.part_sel as i32 + d).rem_euclid(n)) as usize;
            }
        }
    }
}

fn render(st: &UiState, c: &mut Canvas) {
    c.clear();
    if rinsynth_esp32_hw::ota::is_active() {
        c.draw_str_centered(20, "OTA UPDATE", 2, true);
        c.draw_str_centered(44, "keep power on", 1, true);
        return;
    }

    // Status strip: WEB ready / MIDI seen / active voices.
    let mut strip = String::from(if control::web_ready() { "WEB" } else { "   " });
    strip.push_str(if control::midi_seen() { " MIDI" } else { "     " });
    strip.push_str(&format!(" v{:02}", control::active_voices()));
    c.draw_str(0, 0, &strip, 1, true);
    c.hline(0, 9, 128, true);

    match st.screen {
        Screen::Home => {
            c.draw_str(0, 14, &format!("{:.0}", st.bpm), 3, true);
            c.draw_str(46, 18, "BPM", 1, true);
            c.draw_str(
                72, 14,
                &format!(
                    "{} P{}",
                    if st.playing { ">" } else { "#" },
                    st.pattern + 1
                ),
                2,
                true,
            );
            // 16 step dots; read-back step index isn't mirrored (web edits
            // live) — the strip shows the pattern as a metronome instead.
            for s in 0..16 {
                let x = 4 + s * 8;
                c.rect(x, 50, 6, 6, true);
            }
        }
        Screen::Parts => {
            c.draw_str(0, 12, "PARTS", 1, true);
            // three-row window centered on the selection
            for row in -1i32..=1 {
                let idx = (st.part_sel as i32 + row).rem_euclid(PART_COUNT as i32) as usize;
                let y = 24 + (row + 1) * 12;
                let name = PART_NAMES[idx];
                if row == 0 {
                    c.fill_rect(0, y - 1, 128, 11, true);
                    c.draw_str(4, y, name, 1, false);
                } else {
                    c.draw_str(4, y, name, 1, true);
                }
            }
        }
    }
}

fn ui_task_loop(drv: &mut Sh1106Spi<'static>, inputs: &mut Option<PhysicalInputs<'static>>) {
    let mut canvas = Canvas::new();
    canvas.draw_str_centered(18, "RUST IN DRUM", 2, true);
    canvas.draw_str_centered(42, "808-909 HYBRID", 1, true);
    drv.flush(&canvas);
    let mut splash = 0u32;
    let mut st = UiState::new();
    loop {
        if let Some(inp) = inputs.as_mut() {
            let f = inp.poll();
            if splash < SPLASH_FRAMES {
                splash += 1;
            } else {
                st.tick(&f);
            }
        } else {
            splash += 1;
        }
        if splash >= SPLASH_FRAMES || rinsynth_esp32_hw::ota::is_active() {
            let mut c = Canvas::new();
            render(&st, &mut c);
            drv.flush(&c);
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
