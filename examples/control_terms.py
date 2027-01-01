"""Inspect post-anti-windup PID contributions in a step-and-return experiment.

Run normally for a short summary, or use --csv to export every sample for
plotting in a spreadsheet or notebook. No additional packages are required.
"""
import argparse
import csv
import sys
from math import exp

from pidstack import AntiWindup, Controller, PidConfig


def simulate(mode):
    controller = Controller(
        PidConfig(kp=2, ki=1, kd=0.1, gamma=0, tau_d=0.05),
        output_limits=(-1, 1),
        anti_windup=mode,
    )
    controller.reset(0, 0)
    dt, tau = 0.02, 0.5
    a = exp(-dt / tau)
    measurement = 0.0
    rows = []
    for i in range(500):
        target = 2.0 if i < 250 else 0.0
        controller.target = target
        terms = controller.update_with_terms(measurement, dt)
        assert terms.effective_bounds == (-1, 1)
        assert -1 <= terms.output <= 1
        rows.append({
            "time": i * dt,
            "target": target,
            "measurement": measurement,
            "proportional": terms.proportional,
            "integral": terms.integral,
            "derivative": terms.derivative,
            "feedforward": terms.feedforward,
            "unclamped_output": terms.unclamped_output,
            "output": terms.output,
        })
        # The plant receives only the adopted command.
        measurement = a * measurement + (1 - a) * terms.output
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", action="store_true", help="Write both runs to standard output as CSV")
    args = parser.parse_args()
    runs = {
        "none": simulate(AntiWindup.NONE),
        "partial_integration": simulate(AntiWindup.PARTIAL_INTEGRATION),
    }
    assert runs["none"][249]["integral"] > runs["partial_integration"][249]["integral"]
    if args.csv:
        writer = csv.DictWriter(sys.stdout, fieldnames=["anti_windup", *runs["none"][0]])
        writer.writeheader()
        for mode, rows in runs.items():
            writer.writerows({"anti_windup": mode, **row} for row in rows)
    else:
        for mode, rows in runs.items():
            print(f"{mode}: I before goal return = {rows[249]['integral']:.3f}, "
                  f"final measurement = {rows[-1]['measurement']:.3f}")


if __name__ == "__main__":
    main()
