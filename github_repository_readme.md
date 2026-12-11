# Closed-Loop DC Motor Speed Controller (Teensy 4.0)

A real-time, closed-loop PI speed controller for a 6 V brushed DC gearmotor built on a **Teensy 4.0**. The system reads an analogue speed demand from a potentiometer, measures shaft speed via an optical slotted encoder, computes PWM duty cycle using a discrete 50 Hz PI controller with static-friction compensation and anti-windup, and drives a low-side MOSFET power stage at 20 kHz ultrasonic PWM.

---

## System Architecture & Signal Flow

```text
  [Potentiometer (0–3.3 V)] ──► 12-Bit ADC (Pin 23 / A9)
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

---

## Key Engineering Features

* **Ultrasonic 20 kHz PWM Power Stage:** Drives a low-side **IRLZ44N** logic-level N-channel MOSFET above the human audible range, eliminating high-pitched motor whine while maintaining cool switching performance.
* **Hardware Period Capture & Multi-Stage Filtering:** Uses the Teensy `FreqMeasure` hardware timer on **Pin 22** to measure encoder pulse periods, combined with period averaging, high-frequency switching spike rejection, and a first-order Exponential Moving Average (EMA) low-pass filter.
* **Discrete 50 Hz PI Controller:**
  * **Static-Friction Breakaway (`START_PWM`):** Applies an initial breakaway duty cycle when starting from rest and pre-loads the integrator so control transfers seamlessly to the PI loop without stalling or overshooting.
  * **Sustaining Floor (`MIN_PWM`):** Prevents low-speed stalling during downward deceleration.
  * **Setpoint Slew-Rate Limiter:** Ramps sudden potentiometer steps smoothly to limit inrush current spikes.
  * **Integrator Anti-Windup:** Clamps accumulated integral error within safe bounds when saturated or stopped.
* **Real-Time Telemetry:** Displays live `Set` RPM, `Act` RPM, and `PWM` duty cycle on a 16x2 I2C LCD (`Waveshare_LCD1602`) while streaming CSV data (`Volts`, `Set_RPM`, `Act_RPM`, `PWM`) to the Arduino Serial Plotter.

---

## Hardware & Pinout

| Component | Teensy 4.0 Pin | Notes |
| :--- | :--- | :--- |
| Speed Potentiometer (`V/ADJ`) | **Pin 23 (`A9`)** | Configured at 12-bit ADC resolution (`0–4095`, `0.81 mV/step`) |
| MOSFET Gate Drive (`PWM`) | **Pin 11** | `100 Ω` series gate resistor + `10 kΩ` pull-down to `GND`; `20 kHz` PWM |
| Optical Encoder Output | **Pin 22** | Conditioned `0–3.3 V` square wave via logic-level shifter |
| 16x2 I2C LCD (`SDA` / `SCL`) | **Pins 18 / 19** | Powered via common `GND` rail |

---

## Repository Structure

```text
├── src/
│   └── motor_speed_controller.ino   # Main Teensy 4.0 firmware
├── docs/
│   ├── oscilloscope_encoder.png     # Conditioned 0–3.3 V encoder waveform trace
│   ├── serial_plotter_response.png  # Set_RPM vs. Act_RPM step-response validation
│   └── hardware_setup.jpg           # Breadboard & motor test rig
└── README.md
```

---

## Validation & Results

* **Signal Conditioning:** Oscilloscope verification confirmed a clean `0–3.23 V` square-wave encoder signal at Pin 22 with minimal switching noise coupling from the 20 kHz motor drive.
* **Closed-Loop Tracking:** Serial Plotter step tests confirmed smooth acceleration under slew-rate limiting, zero-overshoot settling via PI feedback, and reliable zero-speed cutoff below the `0.04 V` deadband.
* *(Add screenshots of your oscilloscope trace and Serial Plotter graph inside `/docs/` to display them here.)*

---

## Dependencies & Setup

1. Install **Arduino IDE** with the **Teensyduino** add-on (Board: `Teensy 4.0`).
2. Ensure the following libraries are available:
   * `FreqMeasure` (included with Teensyduino)
   * `Wire` (built-in I2C library)
   * `Waveshare_LCD1602` & `SN3193` (included in the project folder)
3. Upload `src/motor_speed_controller.ino` and open **Tools → Serial Plotter** at **9600 baud** to view live `Set_RPM`, `Act_RPM`, and `PWM` telemetry.