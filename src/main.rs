//! ESP32-S3 drum firmware composition root — same hardware, same plumbing,
//! rhythm brain. 808/909-style hybrid engine + internal step sequencer.

use esp_idf_hal::i2s::config::{
    Config, DataBitWidth, SlotMode, StdClkConfig, StdConfig, StdGpioConfig, StdSlotConfig,
};
use esp_idf_hal::i2s::I2sDriver;
use esp_idf_hal::peripherals::Peripherals;
use log::info;
use rinsynth_esp32_hw::{ota, status, usb_device_midi, usb_midi, usb_role_store, web};
use rinsynth_fw::{audio::SAMPLE_RATE, usb_role::UsbRole};

mod audio_task;
mod ui;
mod webapp;

fn main() -> anyhow::Result<()> {
    esp_idf_sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    info!(
        "rinsynth-drum-esp32 {} — hybrid drum render",
        env!("CARGO_PKG_VERSION")
    );

    let p = Peripherals::take()?;

    status::init(p.pins.gpio48);

    // Pinout identical to the sibling firmwares — same hardware.
    // devboard: OLED SCK=41 SDA=40 RES=42 DC=2 CS=1 | enc 15/47/9
    // standard: OLED SCK=9 SDA=10 RES=11 DC=12 CS=13 | enc 38/39/40
    // devboard pads: GPIO8/18/17/16 | standard pads: GPIO41/42/2/1
    #[cfg(feature = "devboard")]
    ui::init(
        p.spi2,
        p.pins.gpio41,
        p.pins.gpio40,
        p.pins.gpio42,
        p.pins.gpio2,
        p.pins.gpio1,
        p.pins.gpio8,
        p.pins.gpio18,
        p.pins.gpio17,
        p.pins.gpio16,
        p.pins.gpio15,
        p.pins.gpio47,
        p.pins.gpio9,
    );
    #[cfg(not(feature = "devboard"))]
    ui::init(
        p.spi2,
        p.pins.gpio9,
        p.pins.gpio10,
        p.pins.gpio11,
        p.pins.gpio12,
        p.pins.gpio13,
        p.pins.gpio41,
        p.pins.gpio42,
        p.pins.gpio2,
        p.pins.gpio1,
        p.pins.gpio38,
        p.pins.gpio39,
        p.pins.gpio40,
    );
    // devboard: I2S BCK=21 DIN=0 MCLK=39 WS=45 | standard: BCK=6 DIN=5 MCLK=7 WS=4
    let std_cfg = StdConfig::new(
        Config::default(),
        StdClkConfig::from_sample_rate_hz(SAMPLE_RATE),
        StdSlotConfig::philips_slot_default(DataBitWidth::Bits16, SlotMode::Stereo),
        StdGpioConfig::default(),
    );
    let modem = p.modem;
    #[cfg(feature = "devboard")]
    let tx = I2sDriver::new_std_tx(
        p.i2s0,
        &std_cfg,
        p.pins.gpio21,
        p.pins.gpio0,
        Some(p.pins.gpio39),
        p.pins.gpio45,
    )?;
    #[cfg(not(feature = "devboard"))]
    let tx = I2sDriver::new_std_tx(
        p.i2s0,
        &std_cfg,
        p.pins.gpio6,
        p.pins.gpio5,
        Some(p.pins.gpio7),
        p.pins.gpio4,
    )?;

    webapp::init();
    audio_task::start(tx);

    if let Err(e) = web::start(modem) {
        log::error!("web: failed to start SoftAP/HTTP server: {:?}", e);
        status::set(status::Status::Error);
    } else {
        status::set(status::Status::Ready);
    }

    match usb_role_store::load_for_boot() {
        UsbRole::Host => usb_midi::start(),
        UsbRole::Device => usb_device_midi::start(),
    }

    // OTA health gate: mark the image valid only after the render path
    // has run a few seconds. A crash in early audio then keeps the image
    // pending-verify and the bootloader auto-reverts to the last good
    // slot — the only recovery path without a UART attached.
    let mut marked = false;
    loop {
        esp_idf_hal::delay::FreeRtos::delay_ms(if marked { 60_000 } else { 8_000 });
        if !marked {
            ota::mark_boot_valid();
            marked = true;
        }
    }
}
