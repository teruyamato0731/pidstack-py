"""The command slews toward a target with asymmetric rates."""

from pidstack import Controller, PidConfig, RateLimiterConfig

controller = Controller(
    PidConfig(kp=2.0),
    output_limits=(-2.0, 2.0),
    output_slew=RateLimiterConfig(rise_rate=1.0, fall_rate=2.0),
)
controller.reset(0.0, 0.0, previous_output=0.0)
controller.target = 2.0
for _ in range(4):
    print(f"{controller.update(0.0, 0.25):.2f}")
controller.target = -2.0
for _ in range(4):
    print(f"{controller.update(0.0, 0.25):.2f}")
