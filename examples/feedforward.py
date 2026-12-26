"""Track a motion profile using PID and nominal inverse-model feedforward."""

import math

from pidstack import Controller, PidConfig, ProfileReference, TrapezoidalProfiler


def simulate(use_ff: bool) -> float:
    dt = 0.01
    tau = 0.4

    def ff(reference: ProfileReference, period: float) -> float:
        return reference.position + tau * reference.velocity

    controller = Controller(
        PidConfig(kp=2.0, ki=1.0),
        profiler=TrapezoidalProfiler(max_velocity=1.0, max_acceleration=2.0),
        feedforward=ff if use_ff else None,
        output_limits=(-3, 3),
    )
    controller.reset(0, 0)
    controller.target = 2
    position = 0.0
    squared_error = 0.0
    for _ in range(500):
        command = controller.update(position, dt)
        squared_error += (controller.reference.position - position) ** 2
        position += -math.expm1(-dt / tau) * (command - position)
    return math.sqrt(squared_error / 500)


if __name__ == "__main__":
    feedback = simulate(False)
    combined = simulate(True)
    print(f"Tracking RMSE: PID={feedback:.4f}, PID + FF={combined:.4f}")
    assert combined < feedback
