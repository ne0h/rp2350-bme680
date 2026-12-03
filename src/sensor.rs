use bme68x::{
    Configuration, Filter, HeaterConfiguration, OperationMode, Oversampling, StandbyTime,
    blocking::Bme68x, interface::I2cInterface,
};
use bsec::{
    Input, InputKind,
    bme::{BmeSensor, BmeSettingsHandle},
    clock::Clock,
};
use core::time::Duration;
use embassy_rp::i2c::{self, I2c};
use embassy_rp::peripherals::I2C1;
use embassy_time::{Delay, Instant};

const TEMP_OFFSET: f32 = -2.0;

pub struct EmbassyClock {
    start: Instant,
}

impl EmbassyClock {
    pub fn new() -> Self {
        Self {
            start: Instant::now(),
        }
    }
}

impl Clock for EmbassyClock {
    fn timestamp_ns(&self) -> i64 {
        self.start.elapsed().as_micros() as i64 * 1_000
    }
}

pub type Bme680Dev = Bme68x<I2cInterface<I2c<'static, I2C1, i2c::Blocking>>, Delay>;

pub struct Bme680Sensor {
    pub dev: Bme680Dev,
}

impl Bme680Sensor {
    pub fn new(dev: Bme680Dev) -> Self {
        Self { dev }
    }
}

impl BmeSensor for Bme680Sensor {
    type Error = bme68x::Error<<I2cInterface<I2c<'static, I2C1, i2c::Blocking>> as bme68x::interface::RegisterInterface>::Error>;

    fn start_measurement(&mut self, settings: &BmeSettingsHandle) -> Result<Duration, Self::Error> {
        self.dev.set_configuration(&Configuration {
            temperature_oversampling: oversampling(settings.temperature_oversampling()),
            pressure_oversampling: oversampling(settings.pressure_oversampling()),
            humidity_oversampling: oversampling(settings.humidity_oversampling()),
            filter: Filter::Size3,
            standby_time: StandbyTime::None,
        })?;

        if settings.run_gas() {
            self.dev
                .set_heater_configuration(&HeaterConfiguration::Forced {
                    enabled: true,
                    temperature_celsius: settings.heater_temperature(),
                    duration_ms: settings.heating_duration(),
                })?;
        }

        self.dev.set_operation_mode(OperationMode::Forced)?;
        Ok(Duration::from_millis(200))
    }

    fn get_measurement(&mut self, outputs: &mut [Input]) -> nb::Result<usize, Self::Error> {
        let measurements = self
            .dev
            .measurements(OperationMode::Forced)
            .map_err(nb::Error::Other)?;

        let m = match measurements.as_slice().first() {
            Some(m) => m,
            None => return Err(nb::Error::WouldBlock),
        };

        let v = m.values;
        let inputs = [
            Input {
                sensor: InputKind::Temperature,
                signal: v.temperature_celsius() + TEMP_OFFSET,
            },
            Input {
                sensor: InputKind::Pressure,
                signal: v.pressure_hectopascals(),
            },
            Input {
                sensor: InputKind::Humidity,
                signal: v.humidity_percent(),
            },
            Input {
                sensor: InputKind::GasResistor,
                signal: v.gas_resistance_ohms(),
            },
            Input {
                sensor: InputKind::HeatSource,
                signal: 0.0,
            },
        ];

        let n = inputs.len().min(outputs.len());
        outputs[..n].copy_from_slice(&inputs[..n]);
        Ok(n)
    }
}

fn oversampling(raw: u8) -> Oversampling {
    match raw {
        1 => Oversampling::X1,
        2 => Oversampling::X2,
        3 => Oversampling::X4,
        4 => Oversampling::X8,
        5 => Oversampling::X16,
        _ => Oversampling::X1,
    }
}
