#!/usr/bin/env python3
"""In-air wheel calibration: per-motor feedforward and step-response matching.

THE ROBOT MUST BE LIFTED so that no wheel touches anything. The wheels spin up to the
largest speed in --speeds.

    python3 scripts/calib_wheels.py --yes-lifted                 # measure, report only
    python3 scripts/calib_wheels.py --yes-lifted --apply         # also write motor.ff_* params

What it does
 1. Feedforward off (pure PID). For each speed (forward and backward) all four wheels run at
    that speed; the steady PID output of each wheel is averaged over the last second.
 2. Per wheel, fit  |pwm| = offset + gain * |v|  and report the fit and the speed each motor
    can reach at the present battery voltage.
 3. Step response at --step m/s with the feedforward off and on: per-wheel 90 % rise time and
    the spread between wheels, which is what makes a mecanum chassis veer at start/stop.

With --apply the fitted gains/offsets and battery.v_nominal (= present voltage) are written
to the firmware, which stores them in flash.

The wheels see only bearing/gear friction in the air. On the floor the load is higher; the
speed PID covers the difference, and the ground run in calib_drive.py reports the steady
ground PWM per wheel for comparison.
"""
import argparse
import statistics
import sys

import chassis_common as cc

FF_NAMES = [f'motor.ff_gain_m{i}' for i in range(1, 5)] + \
           [f'motor.ff_offset_m{i}' for i in range(1, 5)]


def run_speed(node, v, hold, avg):
    node.motor.clear()
    node.spin_for(0.0)
    t_end = hold
    t = 0.0
    while t < t_end:
        node.send(vx=v)
        node.spin_for(0.05)
        t += 0.05
    samples = [m for _, m in node.motor[-int(avg * 100):]]
    node.stop(settle=0.6)
    if len(samples) < 20:
        raise RuntimeError('too few motor_state samples (is debug.motor_hz 100?)')
    out = [statistics.fmean(m.output[i] for m in samples) for i in range(4)]
    spd = [statistics.fmean(m.speed[i] for m in samples) for i in range(4)]
    batt = statistics.fmean(m.battery_voltage for m in samples)
    sat = [max(abs(m.output[i]) for m in samples) >= 199.0 for i in range(4)]
    return out, spd, batt, sat


def fit_line(xs, ys):
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    gain = sxy / sxx
    off = my - gain * mx
    res = [y - (off + gain * x) for x, y in zip(xs, ys)]
    rms = (sum(r * r for r in res) / n) ** 0.5
    return gain, off, rms


def step_test(node, v, duration=1.2):
    node.motor.clear()
    t = 0.0
    while t < duration:
        node.send(vx=v)
        node.spin_for(0.02)
        t += 0.02
    data = list(node.motor)
    node.stop(settle=0.8)
    if not data:
        raise RuntimeError('no motor_state samples')
    t0 = None
    for tm, m in data:
        if abs(m.target[0]) > 1e-3:
            t0 = tm
            break
    if t0 is None:
        raise RuntimeError('step not seen in motor_state')
    rise, overshoot, err = [], [], []
    for i in range(4):
        r = None
        for tm, m in data:
            if tm >= t0 and abs(m.speed[i]) >= 0.9 * abs(v):
                r = tm - t0
                break
        rise.append(r)
        tail = [m.speed[i] for tm, m in data if tm > t0 + 0.6]
        overshoot.append(max(abs(m.speed[i]) for tm, m in data if tm >= t0) / abs(v) - 1.0)
        err.append(statistics.fmean(tail) - v if tail else float('nan'))
    # Accumulated distance difference between wheels over the first 0.5 s (m): this is what
    # turns into heading / lateral error at the start of a run.
    dist = [0.0] * 4
    for tm, m in data:
        if t0 <= tm <= t0 + 0.5:
            for i in range(4):
                dist[i] += m.speed[i] * 0.01
    return rise, overshoot, err, dist


def print_step(label, res):
    rise, over, err, dist = res
    fmt = lambda r: f'{r * 1000:5.0f}' if r is not None else '  n/a'
    print(f'  {label}: rise90 ms ' + ' '.join(fmt(r) for r in rise) +
          f' | spread {max(r or 9 for r in rise) * 1000 - min(r or 9 for r in rise) * 1000:4.0f} ms'
          f' | overshoot % ' + ' '.join(f'{o * 100:4.0f}' for o in over) +
          f' | 0.5 s dist mm ' + ' '.join(f'{d * 1000:5.1f}' for d in dist) +
          f' (spread {(max(dist) - min(dist)) * 1000:4.1f})')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--yes-lifted', action='store_true', help='confirm the robot is lifted')
    ap.add_argument('--apply', action='store_true', help='write the fitted feedforward params')
    ap.add_argument('--speeds', default='0.1,0.2,0.3,0.4,0.5')
    ap.add_argument('--step', type=float, default=0.3)
    ap.add_argument('--hold', type=float, default=2.0)
    args = ap.parse_args()
    if not args.yes_lifted:
        print('Refusing to spin the wheels without --yes-lifted (robot must be off the ground).')
        return 2
    speeds = [float(s) for s in args.speeds.split(',')]

    cc.init()
    node = cc.Chassis('calib_wheels')
    try:
        if not node.wait_ready():
            print('firmware not ready (cmd_vel / parameter services / ekf_state)')
            return 1
        saved = node.get_params(FF_NAMES + ['debug.motor_hz', 'battery.v_nominal'])
        print('current feedforward:', {k: round(v, 2) for k, v in saved.items()})
        node.hold_pub.publish(cc.Bool(data=False))  # nothing to hold in the air
        node.set_params({'debug.motor_hz': 100})
        node.set_params({n: 0.0 for n in FF_NAMES})
        node.spin_for(0.5)

        print('\nsteady state, feedforward off (PWM ticks before the 200-tick driver dead zone)')
        print('   v m/s   ' + '  '.join(f'{w:>14s}' for w in cc.WHEELS) + '   batt V')
        xs = [[] for _ in range(4)]
        ys = [[] for _ in range(4)]
        batts = []
        for v in speeds:
            for sgn in (1, -1):
                out, spd, batt, sat = run_speed(node, sgn * v, args.hold, 1.0)
                batts.append(batt)
                cells = []
                for i in range(4):
                    cells.append(f'{out[i]:+7.1f}@{spd[i]:+.3f}' + ('*' if sat[i] else ' '))
                    if not sat[i] and abs(spd[i]) > 0.02:
                        xs[i].append(abs(spd[i]))
                        ys[i].append(abs(out[i]))
                print(f'  {sgn * v:+.2f}   ' + '  '.join(cells) + f'   {batt:.2f}')
        v_batt = statistics.fmean(batts)
        print('  (* = output saturated, excluded from the fit)')

        fit = {}
        print(f'\nfit |pwm| = offset + gain*|v|   (battery {v_batt:.2f} V)')
        for i in range(4):
            if len(xs[i]) < 3:
                print(f'  {cc.WHEELS[i]}: not enough unsaturated points')
                continue
            gain, off, rms = fit_line(xs[i], ys[i])
            reach = (0.9 * 200 - off) / gain if gain > 0 else float('nan')
            fit[i] = (gain, off)
            print(f'  {cc.WHEELS[i]}: gain {gain:7.1f} PWM/(m/s)  offset {off:+6.1f}  '
                  f'rms {rms:4.1f}  reach ~{reach:.2f} m/s')
        if fit:
            gains = [g for g, _ in fit.values()]
            print(f'  gain spread {(max(gains) / min(gains) - 1) * 100:.1f} % between motors')

        print(f'\nstep 0 -> {args.step} m/s, wheels ' + ' '.join(cc.WHEELS))
        print_step('ff off', step_test(node, args.step))
        if len(fit) == 4:
            trial = {}
            for i, (g, o) in fit.items():
                trial[f'motor.ff_gain_m{i + 1}'] = max(g, 0.0)
                trial[f'motor.ff_offset_m{i + 1}'] = min(max(o, -100.0), 150.0)
            trial['battery.v_nominal'] = round(v_batt, 2)
            node.set_params(trial)
            node.spin_for(0.3)
            print_step('ff on ', step_test(node, args.step))

        if args.apply and len(fit) == 4:
            print('\napplied (saved to flash by the firmware):')
            for k, v in trial.items():
                print(f'  ros2 param set {cc.FIRMWARE_NODE} {k} {v:.3f}')
            node.set_params({'debug.motor_hz': int(saved['debug.motor_hz'])})
        else:
            node.set_params({k: saved[k] for k in FF_NAMES + ['battery.v_nominal']})
            node.set_params({'debug.motor_hz': int(saved['debug.motor_hz'])})
            print('\nprevious feedforward restored (use --apply to keep the fit)')
        node.hold_pub.publish(cc.Bool(data=True))
        node.spin_for(0.2)
    finally:
        cc.shutdown(node)
    return 0


if __name__ == '__main__':
    sys.exit(main())
