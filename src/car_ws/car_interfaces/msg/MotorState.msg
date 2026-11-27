# Wheel speed loop snapshot for tuning and calibration. Published only when the
# debug.motor_hz parameter is non-zero.
# Wheel order: M1 front-left, M2 rear-left, M3 front-right, M4 rear-right.
std_msgs/Header header

float32[4] target       # m/s, after the speed limit and reach scaling
float32[4] speed        # m/s, measured over the last 10 ms PID period
float32[4] output       # PWM ticks before the driver dead zone (feedforward + PID), +-200
float32[4] feedforward  # PWM ticks
float32 battery_voltage # V, low-pass filtered
float32 speed_scale     # common scale applied so every wheel stays within reach (1 = none)
