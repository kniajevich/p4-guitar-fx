# p4-guitar-fx

Ultra-low-latency guitar and synthesizer DSP processor firmware for the **ESP32-P4** (400 MHz RISC-V with FPU) built on **ESP-IDF**, designed as a high-performance instrument DSP platform alongside `p4-audiophile-dac` and `p4-uac2`.

## Overview

`p4-guitar-fx` targets deterministic real-time audio processing for electric guitar and synth signals, pairing low-latency I2S DMA buffering with modular DSP stages suitable for live playing and direct hardware integration.

## Key Features

- **Ultra-Low Latency**: Deterministic **32–64 sample** block processing at **48 kHz** (~0.67–1.33 ms buffer latency).
- **DSP Signal Chain**:
  - **Noise Gate**: Threshold-based gate to clean up high-gain stages and idle noise floor.
  - **Padé Overdrive**: Asymmetric tube-style saturation using a Padé `tanh` approximation.
  - **DF2T EQ**: Direct Form II Transposed parametric equalizer stage.
  - **IR Cab Convolution**: Short impulse response (IR) cabinet simulation for speaker modeling.
- **Hardware Platform**:
  - **MCU**: ESP32-P4 (400 MHz RISC-V, FPU)
  - **Memory**: 32 MB PSRAM
  - **Audio I/O**: I2S DMA interface (with upcoming ES9038Q2M DAC hardware target supporting up to DSD512)

## Architecture & Build

- **Framework**: Espressif ESP-IDF with C++ DSP modules (`<cmath>` / fast approximations).
- **CI/CD**: Automated builds, tag-driven releases (`v*`), and artifact packaging via GitHub Actions.

## Repository Topics

`esp32-p4`, `esp-idf`, `risc-v`, `guitar-dsp`, `audio-dsp`, `dsp`, `faust`, `low-latency`, `guitar-effects`, `guitar-pedal`, `impulse-response`, `overdrive`, `audio-processing`, `embedded-audio`, `i2s`

## License

Licensed under the **GNU Affero General Public License v3.0 (AGPL-3.0)**. See the [LICENSE](LICENSE) file for full terms.
