"""Simulate a unit-gain first-order plant, with a 20 ms control period."""
from math import exp

from pidstack import AntiWindup, Controller, PidConfig

controller = Controller(
    PidConfig(kp=2.0, ki=1.0, gamma=0.0),
    output_limits=(-2.0, 2.0),
    anti_windup=AntiWindup.PARTIAL_INTEGRATION,
)
controller.reset(0.0, 0.0)
controller.target = 1.0
dt, tau = 0.02, 0.5
y = 0.0
a = exp(-dt / tau)
for _ in range(500):
    u = controller.update(y, dt)
    y = a * y + (1.0 - a) * u
print(f"Final position: {y:.4f}")
assert abs(y - 1.0) < 0.05
