# Temperature-Controlled Fan with PID Speed Regulation

> **Embedded systems project report**
>
> An Arduino-based DC fan controller combining temperature-driven operation,
> manual speed selection, and tachometer feedback.

## Abstract

This project is an embedded controller for a DC fan. It offers two operating
modes: **AUTO**, which selects a target speed from a DHT11 temperature reading,
and **MANUAL**, which lets a user change the target with buttons. In both modes,
a tachometer measures fan rotation and a PID-based feedback loop adjusts the
PWM command sent to an H-bridge motor driver. A 16×2 I2C LCD displays the
current operating state, and Serial outputs status messages.

The implementation targets an Arduino Uno or Nano and demonstrates practical
integration of periodic sensor sampling, debounced inputs, interrupt-driven
pulse counting, feedback control, and embedded user-interface output. This
README documents the implementation and provides a repeatable evaluation plan.
It does not claim measured performance results: those must be collected using
the actual fan, sensor, driver, and power supply.

## 1. Introduction

Many small fans are controlled by applying a fixed motor command. That approach
does not account for changes in temperature or the difference between the
requested and actual fan speed. This project addresses those issues with a
temperature-dependent target and a speed-feedback loop.

The controller reads temperature, chooses a requested RPM, measures the fan's
rotation, and adjusts motor PWM based on the speed error. A manual mode is also
provided for direct target selection and demonstration. The display and button
interface make the system usable without a separate computer, while Serial
logging supports debugging and experiment recording.

### Problem statement

Design and implement a microcontroller-based fan controller that can:

1. Select a fan-speed target automatically from measured temperature.
2. Allow a user to select a target speed manually.
3. Measure fan speed and adjust motor output toward the selected target.
4. Report temperature, operating mode, target speed, measured speed, PWM
   command, and direction.

### Objectives

- Implement AUTO and MANUAL operating modes.
- Measure fan speed from tachometer pulses.
- Use a PID calculation to update the PWM command.
- Provide debounced POWER, MODE, DIRECTION, UP, and DOWN controls.
- Show operating status on an LCD and in the Serial Monitor.
- Keep timing parameters and control gains visible and configurable in the
  sketch.

## 2. System overview

<p align="center">
  <img src="docs/system-overview.svg" alt="Closed-loop system architecture of the temperature-controlled fan" width="900">
  <br>
  <sub><b>Figure 1.</b> <i>Closed-loop system architecture of the temperature-controlled fan controller.</i></sub>
</p>

The controller is organized around an Arduino microcontroller. The DHT11 and
buttons provide inputs; the tachometer provides feedback; the motor driver
controls the fan; and the LCD and Serial port report system state.

### Main components

| Component | Role |
|---|---|
| Arduino Uno or Nano | Reads inputs, selects the target, calculates RPM and PID output, and coordinates the system |
| DHT11 | Supplies temperature readings for AUTO mode |
| Tachometer | Produces pulses used to estimate fan RPM |
| L298N-style H-bridge | Applies PWM and direction signals to the motor |
| 16×2 I2C LCD | Displays temperature, mode, direction, target RPM, and measured RPM |
| Five push buttons | Control power, mode, direction, and manual target adjustments |

### Operating modes

| Mode | Target source | Implemented behavior |
|---|---|---|
| AUTO | Temperature lookup curve | The most recent valid temperature selects a stepped target RPM. Below 20 °C, the target is zero. |
| MANUAL | UP and DOWN buttons | The target changes in 100 RPM steps, from 500 RPM up to 1600 RPM, with a 3000 RPM boost setting. |

The manual target starts at 1200 RPM when entering MANUAL mode. Pressing UP
advances through the normal range and then selects the boost target; pressing
DOWN from boost returns to 1600 RPM. The target values are requests, not
guarantees that a particular fan can reach those speeds.

The DIRECTION button toggles the H-bridge direction pins. The POWER button
enables or stops the controller's motor output. Buttons are active-low and use
the Arduino's internal pull-up resistors.

## 3. Hardware design

### Pin assignment

| Signal | Arduino pin | Configuration / notes |
|---|---:|---|
| Tachometer output | D2 | External interrupt, `INPUT_PULLUP`, falling-edge pulse detection |
| DIRECTION button | D3 | Active-low input |
| UP button | D4 | Active-low input |
| DOWN button | D5 | Active-low input |
| MODE button | D6 | Active-low input |
| POWER button | D7 | Active-low input |
| DHT11 data | D8 | DHT11 temperature sensor |
| Motor driver enable | D9 | PWM output |
| Motor driver IN1 | D10 | Direction control |
| Motor driver IN2 | D11 | Direction control |
| LCD SDA / SCL | Board I2C pins | A4/A5 on Uno; check the board pinout for Nano variants |

### Wiring diagram

The physical wiring layout below matches the sketch configuration. Connect
Arduino and driver grounds together, and power the fan from a suitable motor
supply rather than an Arduino GPIO pin.

<p align="center">
  <img src="docs/wiring-schematic.svg" alt="Physical wiring layout connecting the Arduino, breadboard buttons, DHT11, I2C LCD, motor driver, and tachometer fan" width="1000">
  <br>
  <sub><b>Figure 2.</b> <i>Physical component layout and Arduino pin connections.</i></sub>
</p>

The LCD is configured as a 16×2 display at I2C address `0x27`. LCD backpacks
can use a different address, so confirm the address for the hardware in use.

### Electrical and mechanical considerations

- Power the motor from a supply appropriate for the fan and motor driver; do
  not power the fan from an Arduino GPIO pin.
- Connect the Arduino ground and motor-driver logic ground. Ensure the
  tachometer output has a valid signal reference to the Arduino.
- Check that the selected motor driver supports the fan's operating voltage
  and current.
- Verify that the fan is mechanically clear before enabling it, especially
  when testing reverse direction.
- Follow the sensor and driver manufacturers' wiring requirements. This
  repository does not specify a particular motor supply or fan model.

## 4. Software design and method

The implementation is contained in `thermofan-pid.ino`. Hardware pin
assignments, timing intervals, speed limits, and PID constants are grouped in
the `cfg` namespace near the start of the file.

### Scheduling and input handling

Each pass through `loop()` polls all five buttons. The `Button` class tracks
raw and stable readings and reports a press only after the state has remained
changed for the configured 30 ms debounce interval. Temperature sampling is
scheduled every 2000 ms; invalid DHT readings are ignored so that the last
valid temperature is retained. The LCD refresh is scheduled every 200 ms.

RPM measurement and PID updates occur once per 3000 ms window. These tasks use
`millis()`-based timing rather than repeated delays during normal operation.
Startup does include a 2000 ms splash-screen delay, and sensor-library calls
may take time to complete.

### Temperature-to-target mapping

AUTO mode checks the curve from hottest threshold to coolest and selects the
first matching target:

| Temperature interval | Target RPM |
|---|---:|
| Below 20 °C | 0 (stopped) |
| 20 °C to below 25 °C | 500 |
| 25 °C to below 28 °C | 800 |
| 28 °C to below 30 °C | 1000 |
| 30 °C to below 33 °C | 1300 |
| 33 °C and above | 1600 |

The curve is a step function. It does not interpolate between thresholds.
Because the initial stored temperature is 0 °C, a failed first sensor read
leaves the automatic target at zero until a valid reading is obtained.

### Tachometer measurement

The tachometer interrupt handler rejects pulses that arrive within the
configured 20 ms debounce interval, then increments a pulse counter. The main
loop atomically reads and clears that counter at the end of each RPM window.
For the configured assumption of one pulse per revolution:

```text
RPM = (pulse count / pulses per revolution) × (60 / window seconds)
```

With a three-second window and one pulse per revolution, the smallest non-zero
change in a single-window RPM estimate is 20 RPM. The measured resolution and
maximum usable speed depend on the tachometer's pulses per revolution and the
debounce interval. Confirm both for the fan being used.

### PID update

For each control update, the sketch calculates:

```text
error = target RPM - measured RPM
integral = clamp(integral + error × dt, -100, 100)
derivative = (error - previous error) / dt
correction = Kp × error + Ki × integral + Kd × derivative
duty = duty + correction
```

The configured gains are `Kp = 0.08`, `Ki = 0.02`, and `Kd = 0.005`, with a
three-second control interval. After the correction is accumulated, duty is
bounded by the sketch's output rules: values below the 50 PWM minimum are set
to zero, and values above 255 are capped at 255. Targets below 300 RPM are
treated as stopped and reset the control state.

These are implementation defaults, not universal tuning values. A different
fan, supply, driver, tachometer, or measurement window may require retuning.

### Output and reporting

When the target and duty indicate that the fan should run, the sketch writes
the selected direction and PWM command to the motor driver. Otherwise it stops
the motor output. The LCD presents temperature, mode, direction, target RPM,
and measured RPM. Serial status lines are emitted when a tracked state changes,
including meaningful measured-speed changes.

## 5. Build and operation

### Requirements

- Arduino Uno or Nano (or a compatible board with the required pins)
- Arduino IDE or another Arduino-compatible build/upload workflow
- A compatible DHT sensor library providing `DHT.h`
- A compatible I2C LCD library providing `LiquidCrystal_I2C.h`
- DHT11, tachometer-equipped DC fan, H-bridge, 16×2 I2C LCD, five buttons, and
  suitable power supplies

Library forks can differ in API and LCD initialization behavior; install
versions compatible with the sketch and verify the I2C address.

### Automated checks

GitHub Actions runs on pushes and pull requests. It compiles the control-logic
tests with the host C++ compiler, runs them, and compiles the sketch for an
Arduino Uno. The host tests cover AUTO temperature thresholds and MANUAL target
steps; they do not simulate sensors, motor behavior, or PID performance.

Run the host tests locally with:

```sh
g++ -std=c++11 -Wall -Wextra -Werror tests/control_logic_test.cpp -o control_logic_test
./control_logic_test
```

### Upload procedure

1. Open `thermofan-pid.ino` in the Arduino IDE.
2. Install the required DHT and `LiquidCrystal_I2C` libraries.
3. Select the correct board and serial port.
4. Confirm wiring, motor supply, common ground, and LCD I2C address.
5. Upload the sketch.
6. Open Serial Monitor at **9600 baud**.
7. Test the buttons and display before connecting or enabling the motor supply.
8. Test motor behavior at a conservative setting, then verify tachometer
   readings and tune the controller for the actual hardware.

The hardware assumptions, thresholds, timing values, limits, and gains can be
changed in the configuration section at the top of the sketch.

## 6. Evaluation plan

The following procedure can be used for a lab demonstration or assignment
report. Record observations from the physical setup; simulation or code
inspection alone does not establish real fan performance.

### Test matrix

| Test | Procedure | Expected observation |
|---|---|---|
| Startup | Power the board and observe the splash screen and outputs | Startup message appears; motor remains stopped until a valid target and PWM command permit operation |
| AUTO thresholds | Apply temperatures below and above each lookup threshold | Target changes to the corresponding stepped value |
| Invalid temperature read | Disconnect or interrupt the sensor data path briefly | Last valid temperature is retained; if no valid reading has been received, the initial target remains zero |
| Manual target steps | Enter MANUAL and press UP / DOWN at range boundaries | Target changes in 100 RPM steps; boost entry and exit follow the documented behavior |
| Speed feedback | Change the target while observing Serial output and tachometer RPM | Measured RPM responds to the target, subject to the fan and control-loop dynamics |
| POWER | Toggle power while the controller is operating | Motor output stops when powered off and the interface indicates system OFF |
| Direction | Toggle direction while the fan is stopped or under a controlled safe condition | H-bridge direction signals change; verify suitability for the specific fan |
| Button bounce | Press and release buttons repeatedly | A single physical press should produce one debounced press event |

### Results worksheet

Use the table below to record actual measurements. Repeat measurements where
possible and note the instruments and conditions used.

| Run | Mode | Temperature (°C) | Target (RPM) | Measured RPM | PWM | Notes |
|---:|---|---:|---:|---:|---:|---|
| 1 | AUTO | — | — | — | — | |
| 2 | AUTO | — | — | — | — | |
| 3 | MANUAL | — | — | — | — | |
| 4 | MANUAL | — | — | — | — | |

### Suggested analysis

For each run, calculate steady-state error as:

```text
steady-state error (RPM) = target RPM - measured RPM
```

Discuss the size and direction of the error, response time after a target
change, whether the speed oscillates, and whether the fan stalls near the
minimum PWM threshold. Relate observations to the three-second update interval,
tachometer resolution, motor characteristics, and PID gains. Report the fan
and driver models, supply voltage, tachometer pulse count per revolution, and
measurement method so another person can interpret or repeat the test.

No experiment values are filled in here because this repository does not
include measured results.

## 7. Limitations and future work

- **Stepped temperature response:** The target changes only at configured
  thresholds. A continuous curve or hysteresis could reduce abrupt target
  changes near a threshold.
- **Slow measurement window:** A three-second window makes RPM updates coarse
  and the control response relatively slow. A shorter or period-based
  measurement method could improve responsiveness.
- **Hardware-dependent tuning:** The included PID gains and PWM limits are
  starting values. They are not validated for every fan or motor driver.
- **Sensor scope:** The implementation uses a DHT11 and preserves the last
  valid reading after a read failure. It does not expose a persistent sensor
  fault warning.
- **Motor protection:** The sketch does not measure motor current or detect a
  blocked fan, disconnected motor, or driver fault.
- **Direction support:** Reverse control is provided through the H-bridge
  inputs, but not every fan is designed to operate in reverse.

Possible extensions include configurable thresholds, a smoother temperature
curve, fault indicators, current sensing, data logging, and comparison of
different RPM measurement and PID tuning methods.

## 8. Conclusion

The sketch combines automatic and manual target selection with tachometer
feedback and PWM motor control. Its modular classes and configuration section
make the main hardware and control parameters accessible for adaptation. The
included diagrams, wiring table, algorithm description, and evaluation plan
provide a basis for a project demonstration or a fuller lab report. Claims
about speed accuracy, thermal response, and stability should be based on
measurements from the completed hardware.
