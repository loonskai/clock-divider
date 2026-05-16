#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_rp::i2c::{self, I2c};
use embassy_rp::bind_interrupts;
use embassy_rp::peripherals::{I2C0, USB};
use embassy_rp::usb::{Driver, InterruptHandler as UsbInterruptHandler};
use embassy_usb::{Builder, Config as UsbConfig, UsbDevice};
use embassy_usb::class::midi::MidiClass;
use embassy_time::{Timer, Instant, Duration};
use embassy_sync::channel::Channel;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use defmt::info;
use panic_probe as _;
use defmt_rtt as _;
use static_cell::StaticCell;

use ssd1306::prelude::*;
use ssd1306::I2CDisplayInterface;
use ssd1306::Ssd1306;
use embedded_graphics::{
    mono_font::{ascii::FONT_6X10, MonoTextStyle},
    pixelcolor::BinaryColor,
    prelude::*,
    text::Text,
};

use embassy_rp::gpio::{Pull, Level, Output, Input};
use embassy_rp::adc::{Adc, Channel as AdcChannel, Config as AdcConfig, InterruptHandler as AdcInterruptHandler};
use core::fmt::Write;
use heapless::String;

bind_interrupts!(struct Irqs {
    I2C0_IRQ => i2c::InterruptHandler<I2C0>;
    ADC_IRQ_FIFO => AdcInterruptHandler;
    USBCTRL_IRQ => UsbInterruptHandler<USB>;
});

// MIDI task sends: number of ticks in this packet
static MIDI_TICKS: Channel<CriticalSectionRawMutex, u32, 8> = Channel::new();
static MIDI_TRANSPORT: Channel<CriticalSectionRawMutex, u8, 4> = Channel::new();

const RATIO_TABLE: [(u32, u32); 13] = [
    (1, 16), (1, 12), (1, 8), (1, 6), (1, 4), (1, 3), (1, 2),
    (1, 1),
    (2, 1), (3, 1), (4, 1), (8, 1), (16, 1),
];

const RATIO_NAMES: [&str; 13] = [
    "/16", "/12", "/8", "/6", "/4", "/3", "/2",
    "x1",
    "x2", "x3", "x4", "x8", "x16",
];

#[embassy_executor::task]
async fn usb_task(mut usb: UsbDevice<'static, Driver<'static, USB>>) {
    usb.run().await;
}

#[embassy_executor::task]
async fn midi_task(mut midi: MidiClass<'static, Driver<'static, USB>>) {
    midi.wait_connection().await;
    info!("MIDI connected!");

    loop {
        let mut buf = [0u8; 64];
        if let Ok(n) = midi.read_packet(&mut buf).await {
            let mut tick_count: u32 = 0;
            for chunk in buf[..n].chunks(4) {
                if chunk.len() >= 2 {
                    match chunk[1] {
                        0xF8 => { tick_count += 1; }
                        0xFA => { MIDI_TRANSPORT.try_send(0xFA).ok(); }
                        0xFB => { MIDI_TRANSPORT.try_send(0xFB).ok(); }
                        0xFC => { MIDI_TRANSPORT.try_send(0xFC).ok(); }
                        _ => {}
                    }
                }
            }
            if tick_count > 0 {
                MIDI_TICKS.try_send(tick_count).ok();
            }
        }
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    let driver = Driver::new(p.USB, Irqs);
    let mut usb_config = UsbConfig::new(0x1209, 0x0002);
    usb_config.product = Some("Pico Clock Divider");

    let mut builder = {
        static CONFIG_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
        static BOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
        static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
        Builder::new(
            driver,
            usb_config,
            CONFIG_DESCRIPTOR.init([0; 256]),
            BOS_DESCRIPTOR.init([0; 256]),
            &mut [],
            CONTROL_BUF.init([0; 64]),
        )
    };

    let midi = MidiClass::new(&mut builder, 1, 1, 64);
    let usb = builder.build();
    spawner.spawn(usb_task(usb)).unwrap();
    spawner.spawn(midi_task(midi)).unwrap();

    let mut clock1 = Output::new(p.PIN_10, Level::Low);
    let mut clock2 = Output::new(p.PIN_11, Level::Low);
    let mut clock3 = Output::new(p.PIN_12, Level::Low);
    let mut clock4 = Output::new(p.PIN_13, Level::Low);

    let clock_in = Input::new(p.PIN_18, Pull::Down);
    let mut clock_in_was_high = false;

    let select_btn = Input::new(p.PIN_16, Pull::Up);
    let mut btn_was_pressed = false;
    let mut selected: usize = 0;

    let mut step: u32 = 0;
    let mut last_tick = Instant::now();
    let mut last_ext_tick = Instant::now();
    let mut ext_interval_us: u64 = 125_000; // default 120 BPM sixteenth
    let mut display_bpm: u16 = 120;

    let mut clock_source: u8 = 0;
    let mut last_midi_activity = Instant::now();

    // MIDI BPM: count ticks per second
    let mut midi_total_ticks: u32 = 0;
    let mut midi_tick_count: u32 = 0; // running count for sixteenth firing
    let mut bpm_window_start = Instant::now();

    let mut ext_intervals: [u64; 4] = [500_000; 4];
    let mut ext_interval_idx: usize = 0;

    let mut ratio_indices: [usize; 4] = [7, 8, 10, 12];
    let mut div_counters: [u32; 4] = [0; 4];
    let mut sub_steps: [u32; 4] = [0; 4];
    let mut next_sub: [Instant; 4] = [Instant::now(); 4];

    let mut last_ratio_val: u16 = 0;
    let mut pot_picked_up = false;

    let mut running = true;

    let sda = p.PIN_4;
    let scl = p.PIN_5;
    let i2c = I2c::new_async(p.I2C0, scl, sda, Irqs, i2c::Config::default());
    let interface = I2CDisplayInterface::new(i2c);
    let mut display = Ssd1306::new(interface, DisplaySize128x64, DisplayRotation::Rotate0)
        .into_buffered_graphics_mode();
    display.init().unwrap();
    display.clear_buffer();
    let style = MonoTextStyle::new(&FONT_6X10, BinaryColor::On);

    let mut adc = Adc::new(p.ADC, Irqs, AdcConfig::default());
    let mut pot_bpm = AdcChannel::new_pin(p.PIN_26, Pull::None);
    let mut pot_ratio = AdcChannel::new_pin(p.PIN_27, Pull::None);

    info!("Clock Divider ready!");

    loop {
        let now = Instant::now();
        let mut fire_clock = false;

        // --- Transport ---
        if let Ok(msg) = MIDI_TRANSPORT.try_receive() {
            match msg {
                0xFA => {
                    running = true;
                    step = 0;
                    div_counters = [0; 4];
                    midi_tick_count = 0;
                    midi_total_ticks = 0;
                    bpm_window_start = now;
                }
                0xFB => {
                    running = true;
                }
                0xFC => {
                    running = false;
                    clock_source = 0;
                }
                _ => {}
            }
        }

        // --- Button ---
        if select_btn.is_low() && !btn_was_pressed {
            selected = (selected + 1) % 4;
            pot_picked_up = false;
        }
        btn_was_pressed = select_btn.is_low();

        // --- Ratio pot (pickup mode) ---
        let ratio_val = adc.read(&mut pot_ratio).await.unwrap();
        let current_ratio_val = (ratio_indices[selected] as u16 * 4095) / 12;

        if !pot_picked_up {
            let diff = (ratio_val as i32 - current_ratio_val as i32).abs();
            if diff < 200 {
                pot_picked_up = true;
                last_ratio_val = ratio_val;
            }
        } else {
            let diff = (ratio_val as i32 - last_ratio_val as i32).abs();
            if diff > 50 {
                last_ratio_val = ratio_val;
                let ratio_index = (ratio_val as usize * 12) / 4095;
                ratio_indices[selected] = ratio_index;
            }
        }

        // --- MIDI clock ---
        while let Ok(ticks) = MIDI_TICKS.try_receive() {
            clock_source = 2;
            last_midi_activity = now;

            let old_sixteenth = midi_tick_count / 6;
            midi_tick_count += ticks;
            midi_total_ticks += ticks;
            let new_sixteenth = midi_tick_count / 6;

            // Fire for each sixteenth note crossed
            if new_sixteenth > old_sixteenth {
                fire_clock = true;
            }

            // BPM: calculate every second
            let elapsed_ms = (now - bpm_window_start).as_millis();
            if elapsed_ms >= 1000 && midi_total_ticks > 0 {
                let new_bpm = ((midi_total_ticks as u64) * 60_000 / (elapsed_ms * 24)) as u16;
                if (new_bpm as i16 - display_bpm as i16).unsigned_abs() > 2 {
                    display_bpm = new_bpm;
                }
                ext_interval_us = 60_000_000 / (new_bpm as u64 * 4);
                ext_interval_us = 60_000_000 / (display_bpm as u64 * 4);
                midi_total_ticks = 0;
                bpm_window_start = now;
            }
        }

        // --- CV clock (second priority) ---
        if clock_source != 2 {
            let clock_in_high = clock_in.is_high();
            if clock_in_high && !clock_in_was_high {
                clock_source = 1;
                let new_interval = (now - last_ext_tick).as_micros();
                if new_interval > 10_000 && new_interval < 2_000_000 {
                    ext_intervals[ext_interval_idx] = new_interval;
                    ext_interval_idx = (ext_interval_idx + 1) % 4;
                    ext_interval_us = (ext_intervals[0] + ext_intervals[1] + ext_intervals[2] + ext_intervals[3]) / 4;
                    display_bpm = (60_000_000 / (ext_interval_us * 4)) as u16;
                }
                last_ext_tick = now;
                fire_clock = true;
            }
            clock_in_was_high = clock_in_high;
        }

        // --- Timeout ---
        if clock_source == 2 && (now - last_midi_activity) > Duration::from_secs(2) {
            clock_source = 0;
        }
        if clock_source == 1 && (now - last_ext_tick) > Duration::from_secs(2) {
            clock_source = 0;
        }

        // --- Internal clock ---
        if clock_source == 0 {
            running = true;
            let value = adc.read(&mut pot_bpm).await.unwrap();
            let bpm = 40 + (value as u32 * 200 / 4095) as u16;
            display_bpm = bpm;
            let interval_ms = 60_000 / bpm as u64 / 4;
            ext_interval_us = interval_ms * 1000;

            if now - last_tick >= Duration::from_millis(interval_ms) {
                last_tick = now;
                fire_clock = true;
            }
        }

        // --- Fire clocks ---
        if fire_clock && running {
            step += 1;

            for i in 0..4 {
                let (num, den) = RATIO_TABLE[ratio_indices[i]];
                if num > 1 {
                    // Multiplier: schedule sub-pulses, first one fires now
                    sub_steps[i] = 1;
                    next_sub[i] = now + Duration::from_micros(ext_interval_us / num as u64);
                }
                if num == 1 && den > 1 {
                    // Divider: count master ticks
                    div_counters[i] += 1;
                    if div_counters[i] >= den {
                        div_counters[i] = 0;
                    }
                }
            }

            // Determine which outputs fire on this master tick
            let fire0 = match RATIO_TABLE[ratio_indices[0]] { (n, d) => if d > 1 { div_counters[0] == 0 } else if n == 1 { true } else { true } };
            let fire1 = match RATIO_TABLE[ratio_indices[1]] { (n, d) => if d > 1 { div_counters[1] == 0 } else if n == 1 { true } else { true } };
            let fire2 = match RATIO_TABLE[ratio_indices[2]] { (n, d) => if d > 1 { div_counters[2] == 0 } else if n == 1 { true } else { true } };
            let fire3 = match RATIO_TABLE[ratio_indices[3]] { (n, d) => if d > 1 { div_counters[3] == 0 } else if n == 1 { true } else { true } };

            if fire0 { clock1.set_high(); }
            if fire1 { clock2.set_high(); }
            if fire2 { clock3.set_high(); }
            if fire3 { clock4.set_high(); }
            Timer::after_millis(5).await;
            clock1.set_low();
            clock2.set_low();
            clock3.set_low();
            clock4.set_low();
        }

        // --- Multiplier sub-pulses (re-check time!) ---
        if running {
            let sub_now = Instant::now(); // fresh timestamp after fire_clock delay
            for i in 0..4 {
                let (num, _den) = RATIO_TABLE[ratio_indices[i]];
                if num > 1 && sub_steps[i] > 0 && sub_steps[i] < num && sub_now >= next_sub[i] {
                    match i {
                        0 => { clock1.set_high(); Timer::after_millis(5).await; clock1.set_low(); }
                        1 => { clock2.set_high(); Timer::after_millis(5).await; clock2.set_low(); }
                        2 => { clock3.set_high(); Timer::after_millis(5).await; clock3.set_low(); }
                        3 => { clock4.set_high(); Timer::after_millis(5).await; clock4.set_low(); }
                        _ => {}
                    }
                    sub_steps[i] += 1;
                    next_sub[i] = next_sub[i] + Duration::from_micros(ext_interval_us / num as u64);
                }
            }
        }

        // --- Display ---
        display.clear_buffer();

        let mut line1: String<32> = String::new();
        let source_name = match clock_source {
            2 => "MIDI",
            1 => "CV",
            _ => "INT",
        };
        let run_indicator = if running { ">" } else { "||" };
        write!(line1, "{} {} BPM:{}", source_name, run_indicator, display_bpm).unwrap();
        Text::new(&line1, Point::new(0, 10), style)
            .draw(&mut display)
            .unwrap();

        for i in 0..4usize {
            let mut line: String<32> = String::new();
            let marker = if i == selected { ">" } else { " " };
            let pickup = if i == selected && !pot_picked_up { "~" } else { "" };
            write!(line, "{}CLK{}: {}{}", marker, i + 1, RATIO_NAMES[ratio_indices[i]], pickup).unwrap();
            Text::new(&line, Point::new(0, 24 + (i as i32 * 12)), style)
                .draw(&mut display)
                .unwrap();
        }

        display.flush().unwrap();
        Timer::after_millis(10).await;
    }
}
