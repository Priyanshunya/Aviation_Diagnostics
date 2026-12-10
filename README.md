# Decentralized Edge-Native Diagnostic Digital Twin and Telemetry Optimization for Electric Aviation

Edge-native propulsion diagnostics node and system architecture for electric aviation.

![Propulsion Bench Rig](docs/images/bench_rig.jpg)

## Problem & Motivation

In electric aviation and multi-rotor propulsion setups, diagnostics are often handled centrally or logged offline for post-flight review. Loading a flight controller with high-rate diagnostic processing couples monitoring to a single compute point, while streaming continuous raw sensor samples over shared links adds bandwidth overhead. Post-flight log review does not support live in-flight fault alerts, and remote cloud analysis depends on network availability.

This project investigates placing local signal processing on motor-adjacent ESP32-S3 nodes to extract vibration and acoustic indicators and emit compact diagnostic summaries over serial or a shared bus.

> The diagnostic layer is designed to supplement flight-critical control and does not replace flight control or safety functions.

## Hardware & Sensing Architecture

The current bench rig pairs a propulsion test assembly with an ESP32-S3 diagnostic node:

* **Propulsion Rig:** BLDC motor, 5-inch tri-blade propeller, BLHeli 30A ESC, and LiPo battery pack mounted on the test frame
* **Current Baseline Node:** ESP32-S3 reading an MPU6050 accelerometer/gyroscope over I2C and an INMP441 I2S MEMS microphone for acoustic sensing (alongside baseline sensing references with MPU6050, INA219, and INMP441)
* **Planned Hardware Targets:** Moving toward LSM6DSOX (6-axis IMU), INA226 (bus voltage/current/power), ICS-43434 (I2S MEMS microphone), and SN65HVD230 transceivers over a 120 Ω terminated CAN 2.0B bus for multi-node health exchange

## Pin Configuration (ESP32-S3 Diagnostic Node)

| Interface / Sensor | Signal | ESP32-S3 GPIO | Notes |
| :--- | :--- | :---: | :--- |
| **MPU6050** (`I2C`) | `SDA` | `GPIO 9` | `0x68` address, `400 kHz` I2C clock, `+/-16g` full-scale range |
| **MPU6050** (`I2C`) | `SCL` | `GPIO 8` | Kept clear of flash/PSRAM strapping lines |
| **INMP441** (`I2S_NUM_0` RX) | `SCK` | `GPIO 4` | I2S bit clock (`16 kHz` mono left channel) |
| **INMP441** (`I2S_NUM_0` RX) | `WS` | `GPIO 5` | I2S word select |
| **INMP441** (`I2S_NUM_0` RX) | `SD` | `GPIO 6` | Serial audio data in (`L/R` strapped to `GND`)

## Firmware (`firmware/edge_diagnostic_s3/edge_diagnostic_s3.ino`)

The single-node firmware initializes the MPU6050 over Wire (`400 kHz`) and configures `I2S_NUM_0` in standard mono left RX mode (`16 kHz`, 32-bit slots with 24-bit left-aligned samples) using ESP-IDF's `driver/i2s_std.h`. Every `50 ms` (`256` audio samples per window), it computes:

* **Accelerometer magnitude (`vib_g`):** Euclidean norm of `+/-16g`-scaled X, Y, and Z acceleration in `g`
* **Acoustic RMS (`acous_rms`):** Normalized root-mean-square amplitude of the I2S microphone frame
* **Diagnostic index (`diag_idx`):** Weighted combination of dynamic acceleration (`|vib_g - 1.0|`) and acoustic RMS streamed over USB serial at `115200` baud as `vib_g,acous_rms,diag_idx`

## Development Status & Roadmap

1. **Completed:** Bench rig hardware assembly, baseline single-node vibration + acoustic firmware, and serial telemetry format
2. **Next Stages:** Integrate and bench-characterize target sensors (LSM6DSOX, INA226, ICS-43434), validate multi-node CAN 2.0B frame arbitration and latency, and train/evaluate quantized edge fault classifiers on labelled baseline and fault data
