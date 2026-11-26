#![no_std]
#![no_main]

mod bsec_state;
mod sensor;

use bsec::{
    Bsec, MAX_VIRTUAL_SENSORS, Output, OutputKind, RequiredInput, SampleRate,
    SubscriptionRequest, SubscriptionScratch, clock::Clock,
};
use bsec_state::BsecStateFlash;
use defmt::*;
use embassy_executor::Spawner;
use embassy_rp::bind_interrupts;
use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::i2c::{self, I2c};
use embassy_rp::peripherals::I2C1;
use embassy_time::Timer;
use sensor::{Bme680Sensor, EmbassyClock};
use {defmt_rtt as _, panic_probe as _};

use bme68x::blocking::Bme68x;
use bme68x::interface::{I2cAddress, I2cInterface};
use embassy_time::Delay;

#[derive(Default)]
struct Measurement {
    iaq: f64,
    iaq_accuracy: u8,
    temperature: f64,
    humidity: f64,
    pressure: f64,
    raw_temperature: f64,
    raw_humidity: f64,
    raw_pressure: f64,
    raw_gas: f64,
}

impl Measurement {
    fn update(&mut self, outputs: &[Output]) {
        for o in outputs {
            match o.sensor {
                OutputKind::Iaq => {
                    self.iaq = o.signal;
                    self.iaq_accuracy = o.accuracy as u8;
                }
                OutputKind::SensorHeatCompensatedTemperature => self.temperature = o.signal,
                OutputKind::SensorHeatCompensatedHumidity => self.humidity = o.signal,
                OutputKind::RawPressure => { self.pressure = o.signal; self.raw_pressure = o.signal; }
                OutputKind::RawTemperature => self.raw_temperature = o.signal,
                OutputKind::RawHumidity => self.raw_humidity = o.signal,
                OutputKind::RawGas => self.raw_gas = o.signal,
                _ => {}
            }
        }
    }
}

bind_interrupts!(struct Irqs {
    I2C1_IRQ => i2c::InterruptHandler<I2C1>;
});

const BSEC_CONFIG_IAQ_33V_3S_4D: &[u8] = {
    const FULL: &[u8] = include_bytes!("../bsec/bsec_iaq.config");
    // The .config file has a 4-byte LE size prefix before the 462-byte payload.
    unsafe { core::slice::from_raw_parts(FULL.as_ptr().add(4), FULL.len() - 4) }
};

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    let mut state_flash = BsecStateFlash::new(
        Flash::<_, Blocking, { bsec_state::FLASH_SIZE }>::new_blocking(p.FLASH),
    );

    let i2c = I2c::new_blocking(p.I2C1, p.PIN_7, p.PIN_6, i2c::Config::default());
    let iface = I2cInterface::new(i2c, I2cAddress::High);

    let dev = match Bme68x::new(iface, Delay) {
        Ok(d) => {
            info!("BME680 found");
            d
        }
        Err(e) => {
            error!("BME680 init failed: {:?}", defmt::Debug2Format(&e));
            return;
        }
    };

    let sensor = Bme680Sensor::new(dev);
    let clock = EmbassyClock::new();

    let mut bsec: Bsec<_, EmbassyClock, _> = match Bsec::init(sensor, &clock) {
        Ok(b) => b,
        Err(e) => {
            error!("BSEC init failed: {:?}", defmt::Debug2Format(&e));
            return;
        }
    };

    if let Err(e) = bsec.set_configuration(BSEC_CONFIG_IAQ_33V_3S_4D) {
        error!(
            "BSEC set_configuration failed: {:?}",
            defmt::Debug2Format(&e)
        );
        return;
    }

    let mut state_buf = [0u8; 155];
    match state_flash.load(&mut state_buf) {
        Some(state) => match bsec.set_state(state) {
            Ok(()) => info!("BSEC state restored ({} bytes)", state.len()),
            Err(e) => warn!("BSEC set_state failed: {:?}", defmt::Debug2Format(&e)),
        },
        None => info!("No saved BSEC state, starting fresh"),
    }

    let mut scratch = [SubscriptionScratch::default(); 7];
    let mut required = [RequiredInput::default(); 8];
    if let Err(e) = bsec.update_subscription(
        &[
            SubscriptionRequest { sample_rate: SampleRate::Lp, sensor: OutputKind::Iaq },
            SubscriptionRequest { sample_rate: SampleRate::Lp, sensor: OutputKind::SensorHeatCompensatedTemperature },
            SubscriptionRequest { sample_rate: SampleRate::Lp, sensor: OutputKind::SensorHeatCompensatedHumidity },
            SubscriptionRequest { sample_rate: SampleRate::Lp, sensor: OutputKind::RawTemperature },
            SubscriptionRequest { sample_rate: SampleRate::Lp, sensor: OutputKind::RawPressure },
            SubscriptionRequest { sample_rate: SampleRate::Lp, sensor: OutputKind::RawHumidity },
            SubscriptionRequest { sample_rate: SampleRate::Lp, sensor: OutputKind::RawGas },
        ],
        &mut scratch,
        &mut required,
    ) {
        error!("update_subscription failed: {:?}", defmt::Debug2Format(&e));
        return;
    }

    let mut output_buf = [Output::default(); MAX_VIRTUAL_SENSORS];
    let mut measurement = Measurement::default();
    let mut save_counter: u32 = 0;
    let mut last_saved_accuracy: u8 = 0;

    loop {
        let now_ns = clock.timestamp_ns();
        let next_ns = bsec.next_measurement();
        if next_ns > now_ns {
            let wait_us = ((next_ns - now_ns) as u64) / 1_000;
            Timer::after(embassy_time::Duration::from_micros(wait_us)).await;
        }

        let wait_duration = match bsec.start_next_measurement() {
            Ok(d) => d,
            Err(nb::Error::WouldBlock) => {
                Timer::after(embassy_time::Duration::from_millis(100)).await;
                continue;
            }
            Err(nb::Error::Other(e)) => {
                warn!("start_next_measurement: {:?}", defmt::Debug2Format(&e));
                Timer::after(embassy_time::Duration::from_secs(3)).await;
                continue;
            }
        };

        Timer::after(embassy_time::Duration::from_millis(
            wait_duration.as_millis() as u64,
        ))
        .await;

        let outputs = match bsec.process_last_measurement(&mut output_buf) {
            Ok(o) => o,
            Err(nb::Error::WouldBlock) => continue,
            Err(nb::Error::Other(e)) => {
                warn!("process_last_measurement: {:?}", defmt::Debug2Format(&e));
                Timer::after(embassy_time::Duration::from_secs(3)).await;
                continue;
            }
        };

        measurement.update(outputs);

        save_counter += 1;
        let accuracy_improved = measurement.iaq_accuracy > last_saved_accuracy;
        let hourly = save_counter >= 1200;
        if accuracy_improved || hourly {
            save_counter = 0;
            let mut state_buf = [0u8; 155];
            match bsec.get_state(&mut state_buf) {
                Ok(state) => {
                    if state_flash.save(state) {
                        info!("BSEC state saved ({} bytes)", state.len());
                        last_saved_accuracy = measurement.iaq_accuracy;
                    } else {
                        warn!("BSEC state save failed");
                    }
                }
                Err(e) => warn!("BSEC get_state failed: {:?}", defmt::Debug2Format(&e)),
            }
        }

        let iaq_accuracy = match measurement.iaq_accuracy {
            0 => "stabilizing",
            1 => "        low",
            2 => "     medium",
            3 => "       high",
            _ => "          ?",
        };

        macro_rules! pad {
            ($v:expr) => {
                match ($v as i32).abs() {
                    0..=9    => "   ",
                    10..=99  => "  ",
                    100..=999 => " ",
                    _        => "",
                }
            };
        }

        let iaq   = measurement.iaq as i32;
        let iaqf  = (measurement.iaq.abs()             * 100.0) as u32 % 100;
        let tmp   = measurement.temperature as i32;
        let tmpf  = (measurement.temperature.abs()     * 100.0) as u32 % 100;
        let hum   = measurement.humidity as i32;
        let humf  = (measurement.humidity.abs()        * 100.0) as u32 % 100;
        let pres  = measurement.pressure as i32;
        let presf = (measurement.pressure.abs()        * 100.0) as u32 % 100;
        let rtmp  = measurement.raw_temperature as i32;
        let rtmpf = (measurement.raw_temperature.abs() * 100.0) as u32 % 100;
        let rhum  = measurement.raw_humidity as i32;
        let rhumf = (measurement.raw_humidity.abs()    * 100.0) as u32 % 100;
        let rgas  = measurement.raw_gas as u32;

        info!(
            "IAQ:{}{}.{:02}({})  Tmp:{}{}.{:02}°C  Hum:{}{}.{:02}%  Pres:{}{}.{:02}hPa  RTmp:{}{}.{:02}°C  RHum:{}{}.{:02}%  RGas:{}Ω",
            pad!(iaq),  iaq,  iaqf, iaq_accuracy,
            pad!(tmp),  tmp,  tmpf,
            pad!(hum),  hum,  humf,
            pad!(pres), pres, presf,
            pad!(rtmp), rtmp, rtmpf,
            pad!(rhum), rhum, rhumf,
            rgas,
        );
    }
}
