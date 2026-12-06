# Illustrative Simulation Results

> **Important:** These files contain outputs from a mathematical model, not
> measurements from a physical fan. The assumed motor parameters have not been
> fitted to hardware, so the plots demonstrate the simulation method and the
> controller's behavior under those assumptions—not real-world performance.

## What is shown

[`controller_response.svg`](controller_response.svg) is the scalable figure;
[`controller_response.pdf`](controller_response.pdf) is suitable for print,
and [`controller_response.png`](controller_response.png) is a 300 DPI preview.
The four panels show:

1. The simulated DHT11 temperature input.
2. The AUTO target, modeled motor speed, and speed estimated from tach pulses.
3. The PWM command and the minimum PWM threshold used to run the motor.
4. The difference between the target and the tach-estimated speed.

The temperature input changes in four steps: 22 °C, 26 °C, 31 °C, and 34 °C.
The project's temperature lookup maps these to targets of 500, 800, 1300, and
1600 RPM, respectively.

## Model and assumptions

The script applies the project's current AUTO lookup, PID gains, PWM limits,
and three-second control/tachometer update period to a simple first-order motor
model:

```text
steady-state RPM = 2800 × PWM / 255
RPM change       = (steady-state RPM − current RPM) × (1 − exp(−dt / 1.5 s))
```

The motor is modeled as stopped if its target is below 300 RPM or its PWM is
below 50. Tachometer pulses are counted over three-second windows, assuming one
pulse per revolution, then converted to RPM. This makes the tach estimate
quantized in 20 RPM increments. The model does not include aerodynamic load,
current draw, electrical transients, fan direction effects, sensor noise, or
thermal dynamics.

The model predicts that the 500 RPM stage remains stopped: the first controller
correction falls below the 50-PWM starting threshold and the firmware resets
that command to zero. This is a result of the assumed model and current control
rules; confirm it on real hardware before drawing conclusions about a fan.

## Simulated stage summary

The reported mean is calculated from the final three tachometer samples within
each 30-second temperature stage. Error is defined as target minus mean
tach-estimated RPM.

| Temperature | Target | Mean estimated speed | Target minus mean |
|---:|---:|---:|---:|
| 22 °C | 500 RPM | 0.0 RPM | 500.0 RPM |
| 26 °C | 800 RPM | 826.7 RPM | −26.7 RPM |
| 31 °C | 1300 RPM | 1326.7 RPM | −26.7 RPM |
| 34 °C | 1600 RPM | 1620.0 RPM | −20.0 RPM |

These are deterministic model outputs, not repeated trials. They do not have
experimental uncertainty estimates, confidence intervals, or statistical
significance.

## Files in this directory

| File | Contents |
|---|---|
| `controller_response.svg` | Vector version of the four-panel figure |
| `controller_response.pdf` | Print-ready PDF version |
| `controller_response.png` | 300 DPI raster preview |
| `time_series.csv` | Simulated values at 0.1-second intervals |
| `stage_summary.csv` | Summary of the final three tach samples in each stage |
| `metadata.json` | Model parameters, inputs, and stated limitations |

## Reproduce the results

From the repository root, install the plotting dependency and run the
simulation:

```sh
python -m pip install -r simulation/requirements.txt
python simulation/run_simulation.py
```

The script rewrites the generated CSV, JSON, SVG, PDF, and PNG files in this
directory. The simulation source is
[`../run_simulation.py`](../run_simulation.py), and the root README describes
its place in the project evaluation plan. Do not describe these figures as
experimental or measured results.
