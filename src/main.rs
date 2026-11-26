#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]

use bme68x::blocking::Bme68x;
use bme68x::interface::{I2cAddress, I2cInterface};
use bsec::{
    Bsec, MAX_VIRTUAL_SENSORS, OutputKind, RequiredInput, SampleRate, SubscriptionRequest,
    SubscriptionScratch, clock::Clock,
};
use bsec_state::BsecStateFlash;
use core::cell::Cell;
use cyw43::Aligned;
use cyw43::JoinOptions;
use cyw43::aligned_bytes;
use cyw43_pio::PioSpi;
use cyw43_pio::RM2_CLOCK_DIVIDER;
use defmt::*;
use embassy_executor::Spawner;
use embassy_net::StackResources;
use embassy_rp::bind_interrupts;
use embassy_rp::clocks::RoscRng;
use embassy_rp::dma;
use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::gpio::Level;
use embassy_rp::gpio::Output;
use embassy_rp::i2c::{self, I2c};
use embassy_rp::peripherals::DMA_CH0;
use embassy_rp::peripherals::I2C1;
use embassy_rp::peripherals::PIO0;
use embassy_rp::pio::InterruptHandler;
use embassy_rp::pio::Pio;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::Delay;
use embassy_time::Timer;
use picoserve::AppBuilder;
use picoserve::AppRouter;
use picoserve::ResponseSent;
use picoserve::make_static;
use picoserve::response::IntoResponse;
use picoserve::response::Response;
use picoserve::response::StatusCode;
use picoserve::routing::get;
use sensor::{Bme680Sensor, EmbassyClock};
use static_cell::StaticCell;
use {defmt_rtt as _, panic_probe as _};

mod bsec_state;
mod sensor;

bind_interrupts!(struct Irqs {
    DMA_IRQ_0  => dma::InterruptHandler<DMA_CH0>;
    I2C1_IRQ => i2c::InterruptHandler<I2C1>;
    PIO0_IRQ_0 => InterruptHandler<PIO0>;
});

const WIFI_SSID: &str = env!("WIFI_SSID");
const WIFI_PASS: &str = env!("WIFI_PASS");

#[embassy_executor::task]
async fn wifi_task(
    runner: cyw43::Runner<'static, cyw43::SpiBus<Output<'static>, PioSpi<'static, PIO0, 0>>>,
) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn net_task(mut runner: embassy_net::Runner<'static, cyw43::NetDriver<'static>>) -> ! {
    runner.run().await
}

#[derive(Clone, Copy, Default, defmt::Format)]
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
    fn update(&mut self, outputs: &[bsec::Output]) {
        for o in outputs {
            match o.sensor {
                OutputKind::Iaq => {
                    self.iaq = o.signal;
                    self.iaq_accuracy = o.accuracy as u8;
                }
                OutputKind::SensorHeatCompensatedTemperature => self.temperature = o.signal,
                OutputKind::SensorHeatCompensatedHumidity => self.humidity = o.signal,
                OutputKind::RawPressure => {
                    self.pressure = o.signal;
                    self.raw_pressure = o.signal;
                }
                OutputKind::RawTemperature => self.raw_temperature = o.signal,
                OutputKind::RawHumidity => self.raw_humidity = o.signal,
                OutputKind::RawGas => self.raw_gas = o.signal,
                _ => {}
            }
        }
    }
}

static LATEST: Mutex<CriticalSectionRawMutex, Cell<Option<Measurement>>> =
    Mutex::new(Cell::new(None));

static SAVE_REQUEST: Signal<CriticalSectionRawMutex, ()> = Signal::new();

struct AppState {}

impl AppBuilder for AppState {
    type PathRouter = impl picoserve::routing::PathRouter;

    fn build_app(self) -> picoserve::Router<Self::PathRouter> {
        picoserve::Router::new()
            .route("/", get(handle))
            .route("/save", get(handle_save))
    }
}

const WEB_TASK_POOL_SIZE: usize = 1;

#[embassy_executor::task(pool_size = WEB_TASK_POOL_SIZE)]
async fn web_task(
    task_id: usize,
    stack: embassy_net::Stack<'static>,
    app: &'static AppRouter<AppState>,
    config: &'static picoserve::Config,
) -> ! {
    let port = 80;
    let mut tcp_rx_buffer = [0; 1024];
    let mut tcp_tx_buffer = [0; 1024];
    let mut http_buffer = [0; 2048];

    picoserve::Server::new(app, config, &mut http_buffer)
        .listen_and_serve(task_id, stack, port, &mut tcp_rx_buffer, &mut tcp_tx_buffer)
        .await
        .into_never()
}

struct MeasurementJson;

impl IntoResponse for MeasurementJson {
    async fn write_to<
        R: picoserve::io::Read,
        W: picoserve::response::ResponseWriter<Error = R::Error>,
    >(
        self,
        connection: picoserve::response::Connection<'_, R>,
        response_writer: W,
    ) -> Result<ResponseSent, W::Error> {
        match LATEST.lock(|c| c.get()) {
            None => {
                response_writer
                    .write_response(
                        connection,
                        Response::new(
                            StatusCode::SERVICE_UNAVAILABLE,
                            r#"{"error":"no measurement yet"}"#,
                        )
                        .with_headers(("content-type", "application/json")),
                    )
                    .await
            }
            Some(m) => {
                let mut buf = heapless::String::<256>::new();
                let _ = core::fmt::write(
                    &mut buf,
                    format_args!(
                        r#"{{"iaq":{iaq:.1},"iaq_accuracy":{acc},"temperature":{temp:.2},"pressure":{pres:.2},"humidity":{hum:.2},"gas":{gas:.0}}}"#,
                        iaq = m.iaq,
                        acc = m.iaq_accuracy,
                        temp = m.temperature,
                        pres = m.pressure,
                        hum = m.humidity,
                        gas = m.raw_gas,
                    ),
                );
                response_writer
                    .write_response(
                        connection,
                        Response::new(StatusCode::OK, buf)
                            .with_headers(("content-type", "application/json")),
                    )
                    .await
            }
        }
    }
}

async fn handle() -> MeasurementJson {
    MeasurementJson
}

struct SaveResponse(bool);

impl IntoResponse for SaveResponse {
    async fn write_to<
        R: picoserve::io::Read,
        W: picoserve::response::ResponseWriter<Error = R::Error>,
    >(
        self,
        connection: picoserve::response::Connection<'_, R>,
        response_writer: W,
    ) -> Result<ResponseSent, W::Error> {
        let (status, body) = if self.0 {
            (StatusCode::OK, r#"{"ok":true}"#)
        } else {
            (StatusCode::SERVICE_UNAVAILABLE, r#"{"ok":false}"#)
        };
        response_writer
            .write_response(
                connection,
                Response::new(status, body).with_headers(("content-type", "application/json")),
            )
            .await
    }
}

async fn handle_save() -> SaveResponse {
    if LATEST.lock(|c| c.get()).is_some() {
        SAVE_REQUEST.signal(());
        SaveResponse(true)
    } else {
        SaveResponse(false)
    }
}

const BSEC_CONFIG_IAQ_33V_3S_4D: &[u8] = {
    const FULL: &[u8] = include_bytes!("../3rdparty/bsec/bsec_iaq.config");
    // The .config file has a 4-byte LE size prefix before the 462-byte payload.
    unsafe { core::slice::from_raw_parts(FULL.as_ptr().add(4), FULL.len() - 4) }
};

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    //
    // Initialize network stack.
    //

    let mut rng = RoscRng;

    let fw = unsafe { core::slice::from_raw_parts(0x10100000 as *const u8, 230321) };
    let fw_aligned = unsafe { &*(fw as *const [u8] as *const Aligned<cyw43::A4, [u8]>) };
    let clm = unsafe { core::slice::from_raw_parts(0x10140000 as *const u8, 4752) };
    let nvram = aligned_bytes!("../3rdparty/cyw43-firmware/nvram_rp2040.bin");

    let pwr = Output::new(p.PIN_23, Level::Low);
    let cs = Output::new(p.PIN_25, Level::High);
    let mut pio = Pio::new(p.PIO0, Irqs);
    let dma_ch = dma::Channel::new(p.DMA_CH0, Irqs);
    let spi = PioSpi::new(
        &mut pio.common,
        pio.sm0,
        RM2_CLOCK_DIVIDER,
        pio.irq0,
        cs,
        p.PIN_24,
        p.PIN_29,
        dma_ch,
    );

    static STATE: StaticCell<cyw43::State> = StaticCell::new();
    let state = STATE.init(cyw43::State::new());
    let (net_device, mut control, runner) = cyw43::new(state, pwr, spi, fw_aligned, nvram).await;
    spawner.spawn(wifi_task(runner).unwrap());

    control.init(clm).await;
    control
        .set_power_management(cyw43::PowerManagementMode::PowerSave)
        .await;

    let config = embassy_net::Config::dhcpv4(Default::default());
    let seed = rng.next_u64();

    static RESOURCES: StaticCell<StackResources<3>> = StaticCell::new();
    let (stack, runner) = embassy_net::new(
        net_device,
        config,
        RESOURCES.init(StackResources::new()),
        seed,
    );
    spawner.spawn(net_task(runner).unwrap());

    loop {
        match control
            .join(WIFI_SSID, JoinOptions::new(WIFI_PASS.as_bytes()))
            .await
        {
            Ok(()) => break,
            Err(err) => info!("Join failed: {:?}", err),
        }
    }
    info!("Waiting for link ...");
    stack.wait_link_up().await;
    info!("Waiting for DHCP ...");
    stack.wait_config_up().await;
    info!("Stack is up!: {}", stack.config_v4());

    let app = make_static!(AppRouter<AppState>, (AppState {}).build_app());
    let config = make_static!(
        picoserve::Config,
        picoserve::Config::new(picoserve::Timeouts {
            start_read_request: embassy_time::Duration::from_secs(5),
            persistent_start_read_request: embassy_time::Duration::from_secs(1),
            read_request: embassy_time::Duration::from_secs(1),
            write: embassy_time::Duration::from_secs(1),
        })
        .keep_connection_alive()
    );

    for id in 0..WEB_TASK_POOL_SIZE {
        spawner.spawn(web_task(id, stack, app, config).unwrap());
    }

    //
    // Initialize BME680
    //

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

    const BSEC_SKIP_STATE: bool = match option_env!("BSEC_SKIP_STATE") {
        Some(_) => true,
        None => false,
    };
    let mut state_buf = [0u8; 155];
    if BSEC_SKIP_STATE {
        info!("BSEC_SKIP_STATE set, skipping flash state load");
    } else {
        match state_flash.load(&mut state_buf) {
            Some(state) => match bsec.set_state(state) {
                Ok(()) => info!("BSEC state restored ({} bytes)", state.len()),
                Err(e) => warn!("BSEC set_state failed: {:?}", defmt::Debug2Format(&e)),
            },
            None => info!("No saved BSEC state, starting fresh"),
        }
    }

    let mut scratch = [SubscriptionScratch::default(); 7];
    let mut required = [RequiredInput::default(); 8];
    if let Err(e) = bsec.update_subscription(
        &[
            SubscriptionRequest {
                sample_rate: SampleRate::Lp,
                sensor: OutputKind::Iaq,
            },
            SubscriptionRequest {
                sample_rate: SampleRate::Lp,
                sensor: OutputKind::SensorHeatCompensatedTemperature,
            },
            SubscriptionRequest {
                sample_rate: SampleRate::Lp,
                sensor: OutputKind::SensorHeatCompensatedHumidity,
            },
            SubscriptionRequest {
                sample_rate: SampleRate::Lp,
                sensor: OutputKind::RawTemperature,
            },
            SubscriptionRequest {
                sample_rate: SampleRate::Lp,
                sensor: OutputKind::RawPressure,
            },
            SubscriptionRequest {
                sample_rate: SampleRate::Lp,
                sensor: OutputKind::RawHumidity,
            },
            SubscriptionRequest {
                sample_rate: SampleRate::Lp,
                sensor: OutputKind::RawGas,
            },
        ],
        &mut scratch,
        &mut required,
    ) {
        error!("update_subscription failed: {:?}", defmt::Debug2Format(&e));
        return;
    }

    let mut output_buf = [bsec::Output::default(); MAX_VIRTUAL_SENSORS];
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

        LATEST.lock(|c| c.set(Some(measurement)));

        save_counter += 1;
        let accuracy_improved = measurement.iaq_accuracy > last_saved_accuracy;
        let hourly = save_counter >= 1200;
        if accuracy_improved || hourly || SAVE_REQUEST.signaled() {
            SAVE_REQUEST.reset();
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
                    0..=9 => "   ",
                    10..=99 => "  ",
                    100..=999 => " ",
                    _ => "",
                }
            };
        }

        let iaq = measurement.iaq as i32;
        let iaqf = (measurement.iaq.abs() * 100.0) as u32 % 100;
        let tmp = measurement.temperature as i32;
        let tmpf = (measurement.temperature.abs() * 100.0) as u32 % 100;
        let hum = measurement.humidity as i32;
        let humf = (measurement.humidity.abs() * 100.0) as u32 % 100;
        let pres = measurement.pressure as i32;
        let presf = (measurement.pressure.abs() * 100.0) as u32 % 100;
        let rtmp = measurement.raw_temperature as i32;
        let rtmpf = (measurement.raw_temperature.abs() * 100.0) as u32 % 100;
        let rhum = measurement.raw_humidity as i32;
        let rhumf = (measurement.raw_humidity.abs() * 100.0) as u32 % 100;
        let rgas = measurement.raw_gas as u32;

        info!(
            "IAQ:{}{}.{:02}({})  Tmp:{}{}.{:02}°C  Hum:{}{}.{:02}%  Pres:{}{}.{:02}hPa  RTmp:{}{}.{:02}°C  RHum:{}{}.{:02}%  RGas:{}Ω",
            pad!(iaq),
            iaq,
            iaqf,
            iaq_accuracy,
            pad!(tmp),
            tmp,
            tmpf,
            pad!(hum),
            hum,
            humf,
            pad!(pres),
            pres,
            presf,
            pad!(rtmp),
            rtmp,
            rtmpf,
            pad!(rhum),
            rhum,
            rhumf,
            rgas,
        );
    }
}
