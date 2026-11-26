# RP235x BME680

Reads IAQ, temperature, humidity, and pressure from a BME680 sensor on the Raspberry Pi Pico 2 (RP2350) using the Bosch BSEC library.

## Preparing

```bash
probe-rs download 3rdparty/cyw43-firmware/43439A0.bin --binary-format bin --chip RP235x --base-address 0x10100000
probe-rs download 3rdparty/cyw43-firmware/43439A0_clm.bin --binary-format bin --chip RP235x --base-address 0x10140000
```

## Wiring

The board needs extra power (5V at VBUS)!

| BME680 pin | Pico 2 pin   | Note         |
| ---------- | ------------ | ------------ |
| VCC        | 3V3 (pin 36) | 3.3 V supply |
| GND        | GND (pin 38) |              |
| SCL        | GP7 (pin 10) | I2C1 SCL     |
| SDA        | GP6 (pin 9)  | I2C1 SDA     |
| SDO        | 3V3 (pin 36) | Address 0x77 |

## BSEC library

The `3rdparty/bsec/` directory must contain the precompiled BSEC 1.x static library for Cortex-M33 **hard-float** (`Cortex_M33F`). Download the BSEC Software Package from:

https://www.bosch-sensortec.com/software-tools/software/bsec/

Copy the following files from the archive:

```
bsec_1-4-9-2_generic_release/
  algo/normal_version/bin/gcc/Cortex_M33F/
    libalgobsec.a                               → 3rdparty/bsec/libalgobsec.a

  config/generic_33v_3s_4d/
    bsec_iaq.config                             → 3rdparty/bsec/bsec_iaq.config
```

The library **must** be `Cortex_M33F` (hard-float, FPv5-D16). The plain `Cortex_M33` variant uses a soft-float ABI which is incompatible with `thumbv8m.main-none-eabihf` and produces corrupt sensor readings.

The config file encodes heat compensation coefficients for a 3.3 V supply at the LP sample rate (one measurement every 3 s). Without it, BSEC defaults to 1.8 V coefficients and outputs incorrect humidity and temperature values.

BSEC 2.x has a different API and is not compatible with this project.

## BSEC training state

BSEC builds an IAQ model over time. The training state (155 bytes) is persisted to the last 4 KB flash sector so it survives reboots. It is saved:

- **On each accuracy increase** — when IAQ accuracy advances from 0 → 1, 1 → 2, or 2 → 3, ensuring calibration milestones are not lost on a power cycle.
- **Hourly** — every 1200 measurements (~1 h at the 3 s LP rate) to keep the gas baseline current.

Full calibration (accuracy 3) takes up to 4 days of continuous operation per the `generic_33v_3s_4d` training window.

## Build and Run

```bash
# make sure that probe-rs is installed:
brew install probe-rs/probe-rs/probe-rs

# install toolchain etc.
rustup override set nightly
rustup target add thumbv8m.main-none-eabihf

# build and run
cargo run --release
```
