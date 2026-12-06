#!/usr/bin/env python3
"""Generate illustrative, assumption-based fan-controller simulation results."""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator


CONTROL_PERIOD_S = 3.0
SIMULATION_STEP_S = 0.1
SIMULATION_DURATION_S = 120.0
PULSES_PER_REVOLUTION = 1.0
TACH_WINDOW_S = 3.0
MIN_PWM = 50.0
MAX_PWM = 255.0
MIN_RUN_RPM = 300.0
MAX_FAN_RPM = 2800.0
MOTOR_TIME_CONSTANT_S = 1.5
KP = 0.08
KI = 0.02
KD = 0.005
INTEGRAL_LIMIT = 100.0

# These temperature changes exercise the existing AUTO lookup thresholds.
TEMPERATURE_STEPS = (
    (0.0, 22.0),
    (30.0, 26.0),
    (60.0, 31.0),
    (90.0, 34.0),
)

TEMP_TO_RPM = (
    (33.0, 1600),
    (30.0, 1300),
    (28.0, 1000),
    (25.0, 800),
    (20.0, 500),
)

COLORS = {
    "navy": "#234F70",
    "orange": "#D55E00",
    "green": "#009E73",
    "gray": "#59636E",
    "light": "#D9E2EA",
    "grid": "#D7DDE3",
}


def target_rpm_for_temperature(temp_c):
    for min_temp_c, target_rpm in TEMP_TO_RPM:
        if temp_c >= min_temp_c:
            return target_rpm
    return 0


def temperature_at(time_s):
    temperature = TEMPERATURE_STEPS[0][1]
    for start_s, next_temperature in TEMPERATURE_STEPS:
        if time_s < start_s:
            break
        temperature = next_temperature
    return temperature


def simulate():
    control_steps = round(CONTROL_PERIOD_S / SIMULATION_STEP_S)
    if not math.isclose(control_steps * SIMULATION_STEP_S, CONTROL_PERIOD_S):
        raise ValueError("Control period must be a multiple of simulation step.")

    sample_count = round(SIMULATION_DURATION_S / SIMULATION_STEP_S)
    rpm = 0.0
    duty = 0.0
    integral = 0.0
    previous_error = 0.0
    measured_rpm = 0.0
    tach_revolutions = 0.0
    rows = []
    control_samples = []

    for index in range(sample_count + 1):
        time_s = index * SIMULATION_STEP_S
        temp_c = temperature_at(time_s)
        target_rpm = target_rpm_for_temperature(temp_c)

        if index > 0:
            motor_running = target_rpm >= MIN_RUN_RPM and duty >= MIN_PWM
            steady_rpm = MAX_FAN_RPM * duty / MAX_PWM if motor_running else 0.0
            response_fraction = 1.0 - math.exp(
                -SIMULATION_STEP_S / MOTOR_TIME_CONSTANT_S
            )
            rpm += (steady_rpm - rpm) * response_fraction
            tach_revolutions += rpm * SIMULATION_STEP_S / 60.0

        if index > 0 and index % control_steps == 0:
            tach_pulses = int(tach_revolutions * PULSES_PER_REVOLUTION)
            tach_revolutions -= tach_pulses / PULSES_PER_REVOLUTION
            measured_rpm = (
                tach_pulses / PULSES_PER_REVOLUTION * 60.0 / TACH_WINDOW_S
            )

            if target_rpm < MIN_RUN_RPM:
                integral = 0.0
                previous_error = 0.0
                duty = 0.0
            else:
                error = target_rpm - measured_rpm
                integral = max(
                    -INTEGRAL_LIMIT,
                    min(INTEGRAL_LIMIT, integral + error * CONTROL_PERIOD_S),
                )
                derivative = (error - previous_error) / CONTROL_PERIOD_S
                previous_error = error
                duty += KP * error + KI * integral + KD * derivative

                if duty < MIN_PWM:
                    duty = 0.0
                elif duty > MAX_PWM:
                    duty = MAX_PWM

            control_samples.append(
                {
                    "time_s": time_s,
                    "temperature_c": temp_c,
                    "target_rpm": target_rpm,
                    "measured_rpm": measured_rpm,
                    "pwm": duty,
                }
            )

        rows.append(
            {
                "time_s": time_s,
                "temperature_c": temp_c,
                "target_rpm": target_rpm,
                "modeled_motor_rpm": rpm,
                "tach_estimated_rpm": measured_rpm,
                "tracking_error_rpm": target_rpm - measured_rpm,
                "pwm": duty,
                "motor_enabled": int(
                    target_rpm >= MIN_RUN_RPM and duty >= MIN_PWM
                ),
            }
        )

    return rows, control_samples


def write_csv(path, rows, fields):
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def summarize(control_samples):
    summary = []
    for index, (start_s, temp_c) in enumerate(TEMPERATURE_STEPS):
        end_s = (
            TEMPERATURE_STEPS[index + 1][0]
            if index + 1 < len(TEMPERATURE_STEPS)
            else SIMULATION_DURATION_S
        )
        target_rpm = target_rpm_for_temperature(temp_c)
        stage_samples = [
            row
            for row in control_samples
            if start_s <= row["time_s"] < end_s
        ]
        steady_samples = stage_samples[-3:]
        steady_mean = (
            sum(row["measured_rpm"] for row in steady_samples)
            / len(steady_samples)
            if steady_samples
            else 0.0
        )
        summary.append(
            {
                "stage_start_s": start_s,
                "stage_end_s": end_s,
                "temperature_c": temp_c,
                "target_rpm": target_rpm,
                "mean_last_3_samples_rpm": round(steady_mean, 1),
                "steady_state_error_rpm": round(target_rpm - steady_mean, 1),
                "pwm_at_stage_end": round(stage_samples[-1]["pwm"], 1)
                if stage_samples
                else 0.0,
            }
        )
    return summary


def style_axis(axis):
    axis.grid(True, color=COLORS["grid"], linewidth=0.7, alpha=0.75)
    axis.set_axisbelow(True)
    axis.spines["top"].set_visible(False)
    axis.spines["right"].set_visible(False)
    axis.spines["left"].set_color(COLORS["light"])
    axis.spines["bottom"].set_color(COLORS["light"])
    axis.tick_params(colors=COLORS["gray"], labelsize=9)


def make_figure(path, rows):
    time_s = [row["time_s"] for row in rows]
    temperatures = [row["temperature_c"] for row in rows]
    targets = [row["target_rpm"] for row in rows]
    modeled_rpm = [row["modeled_motor_rpm"] for row in rows]
    measured_rpm = [row["tach_estimated_rpm"] for row in rows]
    errors = [row["tracking_error_rpm"] for row in rows]
    pwm = [row["pwm"] for row in rows]

    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "font.size": 9,
            "axes.labelsize": 10,
            "axes.titlesize": 10,
            "legend.fontsize": 8,
            "svg.fonttype": "none",
        }
    )
    figure, axes = plt.subplots(2, 2, figsize=(11.7, 7.4), sharex=True)
    figure.suptitle(
        "ILLUSTRATIVE MODEL SIMULATION — NOT MEASURED HARDWARE DATA",
        fontsize=13,
        fontweight="bold",
        color="#9B3A2E",
        y=0.99,
    )
    figure.subplots_adjust(top=0.91, hspace=0.28, wspace=0.23)

    temperature_axis = axes[0, 0]
    temperature_axis.step(
        time_s,
        temperatures,
        where="post",
        color=COLORS["green"],
        linewidth=1.8,
        label="DHT11 temperature input",
    )
    temperature_axis.set_ylabel("Temperature (°C)")
    temperature_axis.set_title("(a) AUTO temperature input", loc="left")
    temperature_axis.xaxis.set_major_locator(MultipleLocator(15))
    temperature_axis.set_ylim(18, 38)
    temperature_axis.legend(loc="upper left", frameon=False)
    style_axis(temperature_axis)

    speed_axis = axes[0, 1]
    speed_axis.step(
        time_s,
        targets,
        where="post",
        color="#111827",
        linewidth=1.7,
        linestyle="--",
        label="Target",
    )
    speed_axis.plot(
        time_s,
        modeled_rpm,
        color=COLORS["orange"],
        linewidth=1.3,
        alpha=0.8,
        label="Modeled motor speed",
    )
    speed_axis.step(
        time_s,
        measured_rpm,
        where="post",
        color=COLORS["navy"],
        linewidth=1.7,
        label="3 s tach estimate",
    )
    speed_axis.set_title("(b) Speed response", loc="left")
    speed_axis.set_ylabel("Speed (RPM)")
    speed_axis.set_ylim(-50, 1800)
    speed_axis.yaxis.set_major_locator(MultipleLocator(300))
    speed_axis.legend(loc="upper left", frameon=False)
    style_axis(speed_axis)

    pwm_axis = axes[1, 0]
    pwm_axis.step(
        time_s,
        pwm,
        where="post",
        color=COLORS["orange"],
        linewidth=1.8,
        label="PWM command",
    )
    pwm_axis.axhline(
        MIN_PWM,
        color=COLORS["gray"],
        linewidth=1.0,
        linestyle=":",
        label=f"Minimum run PWM ({MIN_PWM})",
    )
    pwm_axis.set_title("(c) Controller output", loc="left")
    pwm_axis.set_ylabel("PWM (0–255)")
    pwm_axis.set_ylim(-8, 270)
    pwm_axis.legend(loc="upper left", frameon=False)
    style_axis(pwm_axis)

    error_axis = axes[1, 1]
    error_axis.axhline(0, color=COLORS["gray"], linewidth=1.0, linestyle=":")
    error_axis.step(
        time_s,
        errors,
        where="post",
        color=COLORS["navy"],
        linewidth=1.7,
    )
    error_axis.set_title("(d) Tachometer tracking error", loc="left")
    error_axis.set_ylabel("Target − measured (RPM)")
    error_axis.set_ylim(-250, 600)
    error_axis.yaxis.set_major_locator(MultipleLocator(100))
    style_axis(error_axis)

    for axis in axes[1, :]:
        axis.set_xlabel("Simulation time (s)")
        axis.set_xlim(0, SIMULATION_DURATION_S)
        axis.xaxis.set_major_locator(MultipleLocator(15))

    figure.text(
        0.5,
        0.015,
        "Assumed first-order motor model; fixed 3 s controller/tach window; one tach pulse per revolution.",
        ha="center",
        fontsize=8,
        color=COLORS["gray"],
    )
    svg_path = path.with_suffix(".svg")
    figure.savefig(svg_path, bbox_inches="tight")
    svg_content = svg_path.read_text(encoding="utf-8").splitlines()
    svg_path.write_text(
        "\n".join(line.rstrip() for line in svg_content) + "\n",
        encoding="utf-8",
    )
    figure.savefig(path.with_suffix(".png"), dpi=300, bbox_inches="tight")
    figure.savefig(path.with_suffix(".pdf"), bbox_inches="tight")
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path(__file__).parent / "results",
        help="Directory for generated CSV, metadata, and figures.",
    )
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    rows, control_samples = simulate()
    write_csv(
        args.output_dir / "time_series.csv",
        rows,
        [
            "time_s",
            "temperature_c",
            "target_rpm",
            "modeled_motor_rpm",
            "tach_estimated_rpm",
            "tracking_error_rpm",
            "pwm",
            "motor_enabled",
        ],
    )
    summary = summarize(control_samples)
    write_csv(
        args.output_dir / "stage_summary.csv",
        summary,
        [
            "stage_start_s",
            "stage_end_s",
            "temperature_c",
            "target_rpm",
            "mean_last_3_samples_rpm",
            "steady_state_error_rpm",
            "pwm_at_stage_end",
        ],
    )
    metadata = {
        "data_kind": "illustrative mathematical simulation; not measured hardware data",
        "plant_model": "first-order speed response to PWM; no current, load, or thermal model",
        "max_fan_speed_rpm": MAX_FAN_RPM,
        "motor_time_constant_s": MOTOR_TIME_CONSTANT_S,
        "minimum_pwm": MIN_PWM,
        "control_period_s": CONTROL_PERIOD_S,
        "tach_window_s": TACH_WINDOW_S,
        "pulses_per_revolution": PULSES_PER_REVOLUTION,
        "pid_gains": {"kp": KP, "ki": KI, "kd": KD},
        "temperature_steps": [
            {
                "time_s": time_s,
                "temperature_c": temp_c,
                "target_rpm": target_rpm_for_temperature(temp_c),
            }
            for time_s, temp_c in TEMPERATURE_STEPS
        ],
        "limitations": [
            "motor parameters are illustrative assumptions, not measured fan data",
            "tach feedback is quantized by the 3 s measurement window",
            "the model does not simulate electrical transients or fan aerodynamics",
        ],
    }
    (args.output_dir / "metadata.json").write_text(
        json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
    )
    make_figure(args.output_dir / "controller_response", rows)
    print(f"Generated model data and figures in {args.output_dir}")
    for row in summary:
        print(
            f"{row['temperature_c']:>4.0f} C -> {row['target_rpm']:>4} RPM target; "
            f"last-stage mean {row['mean_last_3_samples_rpm']:>6.1f} RPM; "
            f"PWM {row['pwm_at_stage_end']:>5.1f}"
        )


if __name__ == "__main__":
    main()
