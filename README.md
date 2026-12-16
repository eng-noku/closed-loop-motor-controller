
# Closed-Loop DC Motor Speed Controller (Teensy 4.0)

https://github.com/user-attachments/assets/50df09da-8580-4801-b647-08a38ccb4127

A real-time, closed-loop PI speed controller for a 6 V brushed DC gearmotor, built on a Teensy 4.0. The system reads an analogue speed demand from a potentiometer, measures shaft speed with an optical slotted encoder, and computes the PWM duty cycle using a discrete 50 Hz PI controller with static-friction compensation and anti-windup. The motor is driven by a low-side MOSFET power stage running 20 kHz PWM.

<!-- TODO: add your name/role and a one-line "My contribution" note here if this was a group project -->

## Table of Contents

- [System Architecture](#system-architecture)
- [Key Engineering Features](#key-engineering-features)
- [Hardware and Pinout](#hardware-and-pinout)
- [Repository Structure](#repository-structure)
- [Validation and Results](#validation-and-results)
- [Dependencies and Setup](#dependencies-and-setup)

## System Architecture

```text
[Potentiometer (0–3.3 V)] ──► 12-bit ADC (Pin 23 / A9)
                                      │
                                      ▼
                            Setpoint Slew-Rate Limiter
                                      │
                                      ▼
[Optical Encoder] ──► Level Shifter ──► FreqMeasure (Pin 22) ──► EMA Low-Pass Filter ──┐
                                                                                       │
                                                                                       ▼
[16x2 I2C LCD & Serial Plotter] ◄── Telemetry (20 Hz) ◄── Discrete PI Controller (50 Hz)
                                                                       │
                                                                       ▼
                                                  20 kHz PWM (Pin 11) ──► IRLZ44N MOSFET ──► 6 V DC Motor
```

## Key Engineering Features

### 20 kHz PWM Power Stage
Drives a low-side IRLZ44N logic-level N-channel MOSFET at 20 kHz, at the upper edge of human hearing, which removes the audible high-pitched motor whine you get at lower PWM frequencies.

### Hardware Period Capture and Multi-Stage Filtering
Uses the Teensy `FreqMeasure` hardware timer on Pin 22 to measure encoder pulse periods. The measurement is cleaned up with period averaging, high-frequency switching-spike rejection, and a first-order Exponential Moving Average (EMA) low-pass filter.

### Discrete 50 Hz PI Controller
- **Static-friction breakaway (`START_PWM`):** applies an initial breakaway duty cycle when starting from rest and pre-loads the integrator, so control hands over to the PI loop without stalling.
- **Sustaining floor (`MIN_PWM`):** prevents low-speed stalling during downward deceleration.
- **Setpoint slew-rate limiter:** ramps sudden potentiometer steps smoothly to limit inrush current spikes.
- **Integrator anti-windup:** clamps accumulated integral error within safe bounds when the output is saturated or the motor is stopped.

### Real-Time Telemetry
Displays live Set RPM, Actual RPM and PWM duty cycle on a 16x2 I2C LCD (Waveshare_LCD1602), while streaming CSV data (`Volts, Set_RPM, Act_RPM, PWM`) to the Arduino Serial Plotter.

## Hardware and Pinout

| Component | Teensy 4.0 Pin | Notes |
|---|---|---|
| Speed potentiometer (V/ADJ) | Pin 23 (A9) | 12-bit ADC resolution (0–4095, about 0.81 mV/step) |
| MOSFET gate drive (PWM) | Pin 11 | 100 Ω series gate resistor and 10 kΩ pull-down to GND; 20 kHz PWM |
| Optical encoder output | Pin 22 | Conditioned 0–3.3 V square wave via logic-level shifter |
| 16x2 I2C LCD (SDA / SCL) | Pins 18 / 19 | Powered via common GND rail |

<!-- TODO: add motor supply voltage, motor current, encoder slots per revolution, gearbox ratio, and whether a flyback diode is fitted across the motor -->

## Repository Structure

```text
├── src/
│   └── motor_speed_controller.ino   # Main Teensy 4.0 firmware
├── docs/
│   ├── oscilloscope_encoder.png     # Conditioned 0–3.3 V encoder waveform trace
│   ├── serial_plotter_response.png  # Set_RPM vs Act_RPM step-response validation
│   └── hardware_setup.jpg           # Breadboard and motor test rig
└── README.md
```

## Validation and Results

### Signal Conditioning
Oscilloscope capture of the raw optical encoder waveform (SENS_OUT, Channel 1) at 8.65 Hz (~519 RPM), confirming a clean 2.6 V peak-to-peak square-wave pulse train (0 V to -2.6 V, triggered at -1.73 V) prior to 3.3 V PNP level-shifting.

![Conditioned encoder signal on oscilloscope](docs/oscilloscope_encoder.png.jpeg)

### Closed-Loop Tracking
Serial Plotter capture during external shaft loading at a constant ~1,480 RPM setpoint (Set_RPM, orange). When mechanical friction stalls the rotor for longer than 250 ms, the stoppage timeout resets Act_RPM (green) to 0 RPM while the PI controller ramps PWM duty cycle (yellow) upward to restore rotation, recovering cleanly once the load is released.

![Set RPM vs Actual RPM step response](docs/serial_plotter.jpg)

<!-- TODO: add measured numbers, e.g. settling time, steady-state error, speed range, and your Kp / Ki values -->

## Dependencies and Setup

1. Install the Arduino IDE with the **Teensyduino** add-on (Board: Teensy 4.0).
2. Make sure the following libraries are available:
   - `FreqMeasure` (included with Teensyduino)
   - `Wire` (built-in I2C library)
   - `Waveshare_LCD1602` and `SN3193` (included in the project folder)
3. Upload `src/motor_speed_controller.ino`.
4. Open **Tools → Serial Plotter** at 9600 baud to view live `Set_RPM`, `Act_RPM` and `PWM` telemetry.
