"""Track a trapezoidal position reference with a first-order plant."""
from math import exp

from pidstack import Controller, PidConfig, TrapezoidalProfiler

controller = Controller(
    PidConfig(kp=2.0, ki=1.0, gamma=0.0),
    profiler=TrapezoidalProfiler(max_velocity=0.8, max_acceleration=1.5),
    output_limits=(-2.0, 2.0),
)
controller.reset(0.0, 0.0)
controller.target = 1.0
position, dt = 0.0, 0.02
alpha = 1.0 - exp(-dt / 0.5)
for _ in range(500):
    command = controller.update(position, dt)
    position += alpha * (command - position)
reference = controller.reference
print(f"Final reference: {reference}")
print(f"Final position: {position:.4f}")
assert abs(position - 1.0) < 0.05
