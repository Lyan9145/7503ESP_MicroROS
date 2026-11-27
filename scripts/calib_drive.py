#!/usr/bin/env python3
"""Ground calibration of the mecanum kinematics against a tape measure.

THIS MOVES THE ROBOT. Clear at least target + 0.5 m in the driving direction.

    # 1. drive 2 m forward / 2 m left, closed loop on /ekf_state, cross axis left free
    python3 scripts/calib_drive.py run x 2.0 --yes-move
    python3 scripts/calib_drive.py run y 2.0 --yes-move
    # 2. after each run, measure where the robot really went (metres, start frame:
    #    x = start heading, y = left of it) and record it
    python3 scripts/calib_drive.py truth 1 1.982 -0.031
    # 3. solve the kinematics matrix from all runs that have a truth, optionally apply it
    python3 scripts/calib_drive.py solve [--apply]
    # 4. verify with the new parameters; --hold-line also closes the loop on the cross axis
    python3 scripts/calib_drive.py run x 2.0 --yes-move --hold-line
    python3 scripts/calib_drive.py list

Model (see components/params/params.h): true body velocity = M * encoder body velocity,
M = [[kin.scale_x, kin.x_per_y], [kin.y_per_x, kin.scale_y]]. Each run stores the encoder-only
displacement (wheel odometry with the active M removed, rotated by the gyro heading into the
start frame), so runs made with different parameters can be combined: solve finds M with
truth_k = M * enc_k in the least-squares sense.

Measuring: put a straight edge / tape line on the floor along the robot's start heading and
mark a reference point on the robot (e.g. the front-centre). The truth is the displacement of
that point. Heading hold keeps the yaw within a fraction of a degree, so the point you pick
barely matters, but use the same one every time.
"""
import argparse
import json
import math
import os
import statistics
import sys
import time

import chassis_common as cc

RUNS_FILE = os.path.expanduser('~/chassis_calib_runs.json')
KIN = ['kin.scale_x', 'kin.x_per_y', 'kin.y_per_x', 'kin.scale_y']
# Firmware wheel circumference (components/motor/motor.h). Stored with every run so encoder
# displacements recorded with an older constant can be rescaled; runs without the field were
# made with the original 150.8 mm.
WHEEL_CIRCLE_MM = 197.92
OLD_WHEEL_CIRCLE_MM = 150.8


def enc_now(r):
    """Encoder displacement of a run in the units of the current wheel constant."""
    k = WHEEL_CIRCLE_MM / r.get('wheel_circle_mm', OLD_WHEEL_CIRCLE_MM)
    return [r['enc'][0] * k, r['enc'][1] * k]


def load_runs():
    if os.path.exists(RUNS_FILE):
        with open(RUNS_FILE) as f:
            return json.load(f)
    return []


def save_runs(runs):
    # write a temp file and rename, so a failure can never truncate earlier runs
    tmp = RUNS_FILE + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(runs, f, indent=1, default=float)
    os.replace(tmp, RUNS_FILE)


def start_frame(m, x0, y0, c0, s0):
    dx, dy = m.x - x0, m.y - y0
    return c0 * dx + s0 * dy, -s0 * dx + c0 * dy


def drive(node, axis, target, vmax, accel, hold_line, timeout):
    e0 = node.last_ekf
    x0, y0, yaw0 = e0.x, e0.y, e0.yaw
    c0, s0 = math.cos(yaw0), math.sin(yaw0)
    sign = 1.0 if target >= 0 else -1.0
    dist = abs(target)
    v = 0.0
    t_start = time.monotonic()
    t_prev = t_start
    reason = 'timeout'
    while time.monotonic() - t_start < timeout:
        node.spin_for(0.02)
        now = time.monotonic()
        dt, t_prev = now - t_prev, now
        if now - node.last_ekf_time > 0.3:
            reason = 'ekf_state lost'
            break
        px, py = start_frame(node.last_ekf, x0, y0, c0, s0)
        along, cross = (px, py) if axis == 'x' else (py, -px)
        along *= sign
        rem = dist - along
        if rem <= 0.002:
            reason = 'reached'
            break
        v_brake = math.sqrt(2.0 * accel * rem)
        v = min(vmax, v_brake, v + accel * dt)
        v = max(v, min(0.03, vmax))
        vc = 0.0
        if hold_line:
            vc = max(-0.05, min(0.05, -1.5 * cross))
        if axis == 'x':
            node.send(vx=sign * v, vy=vc)
        else:
            node.send(vx=-vc, vy=sign * v)
    node.stop(settle=1.5)
    return reason, (x0, y0, yaw0)


def trace(node, origin):
    x0, y0, yaw0 = origin
    c0, s0 = math.cos(yaw0), math.sin(yaw0)
    if not node.ekf:
        return []
    t0 = cc.stamp_ns(node.ekf[0])
    out = []
    for m in node.ekf[::5]:
        px, py = start_frame(m, x0, y0, c0, s0)
        out.append([round((cc.stamp_ns(m) - t0) * 1e-9, 3), round(px, 4), round(py, 4),
                    round(math.degrees(cc.wrap(m.yaw - yaw0)), 2),
                    round(math.degrees(cc.wrap(m.heading_ref - yaw0)), 2),
                    round(m.wz_correction, 3), round(m.vx, 3), round(m.vy, 3)])
    return out


def encoder_displacement(node, origin, kin):
    """Encoder-only displacement in the start frame, heading from the EKF (gyro)."""
    x0, y0, yaw0 = origin
    a, b, c, d = kin['kin.scale_x'], kin['kin.x_per_y'], kin['kin.y_per_x'], kin['kin.scale_y']
    det = a * d - b * c
    yaw_by_stamp = {cc.stamp_ns(m): m.yaw for m in node.ekf}
    ex = ey = 0.0
    prev = None
    for m in node.wheel:
        t = cc.stamp_ns(m)
        if prev is None:
            prev = t
            continue
        dt = (t - prev) * 1e-9
        prev = t
        if dt <= 0 or dt > 0.1:
            continue
        yaw = yaw_by_stamp.get(t)
        if yaw is None:
            continue
        # remove the active calibration: v_enc = M^-1 v_wheel_odom
        vxe = (d * m.vx - b * m.vy) / det
        vye = (-c * m.vx + a * m.vy) / det
        r = cc.wrap(yaw - yaw0)
        ex += (vxe * math.cos(r) - vye * math.sin(r)) * dt
        ey += (vxe * math.sin(r) + vye * math.cos(r)) * dt
    return ex, ey


def cmd_run(args):
    if not args.yes_move:
        print('Refusing to move without --yes-move.')
        return 2
    cc.init()
    node = cc.Chassis('calib_drive')
    try:
        if not node.wait_ready():
            print('firmware not ready (cmd_vel / parameter services / ekf_state)')
            return 1
        params = node.get_params(KIN + ['kin.scale_yaw', 'motion.accel_limit', 'debug.motor_hz',
                                        'heading.kp', 'heading.ki'])
        node.hold_pub.publish(cc.Bool(data=True))
        node.set_params({'debug.motor_hz': 50})
        node.spin_for(1.0)
        node.clear()
        node.spin_for(0.3)
        timeout = abs(args.target) / args.vmax * 2.0 + 6.0
        reason, origin = drive(node, args.axis, args.target, args.vmax, args.accel,
                               args.hold_line, timeout)
        node.set_params({'debug.motor_hz': int(params['debug.motor_hz'])})
        e1 = node.ekf[-1]
        x0, y0, yaw0 = origin
        ekf_dx, ekf_dy = start_frame(e1, x0, y0, math.cos(yaw0), math.sin(yaw0))
        enc_dx, enc_dy = encoder_displacement(node, origin, params)
        yaw_end = math.degrees(cc.wrap(e1.yaw - yaw0))
        yaw_max = max(abs(math.degrees(cc.wrap(m.yaw - yaw0))) for m in node.ekf)
        cruise = [m for _, m in node.motor if all(abs(t) > 0.9 * args.vmax * 0.99
                                                   for t in m.target)]
        ground_pwm = [float(statistics.fmean(float(m.output[i]) for m in cruise)) for i in range(4)] \
            if cruise else None
        batt = float(node.motor[-1][1].battery_voltage) if node.motor else float('nan')

        runs = load_runs()
        rec = {
            'id': (max(r['id'] for r in runs) + 1) if runs else 1,
            'time': time.strftime('%Y-%m-%d %H:%M:%S'),
            'wheel_circle_mm': WHEEL_CIRCLE_MM,
            'axis': args.axis, 'target': args.target, 'vmax': args.vmax, 'accel': args.accel,
            'hold_line': args.hold_line, 'end': reason, 'params': params,
            'ekf': [ekf_dx, ekf_dy], 'enc': [enc_dx, enc_dy], 'yaw_end_deg': yaw_end,
            'yaw_max_deg': yaw_max, 'battery_v': batt, 'ground_pwm': ground_pwm,
            'truth': None,
            # 20 Hz trace for diagnosis: t, x, y (start frame), yaw deg, heading_ref deg,
            # wz_correction, vx, vy
            'trace': trace(node, origin),
            # message arrays arrive as numpy float32: convert to plain floats for JSON
            'motor_trace': [[round(tm - node.motor[0][0], 3)]
                            + [round(float(v), 3) for v in m.target]
                            + [round(float(v), 3) for v in m.speed]
                            + [round(float(v), 1) for v in m.output]
                            for tm, m in node.motor[::2]] if node.motor else [],
        }
        runs.append(rec)
        save_runs(runs)
        print(f'run {rec["id"]}: {reason}, battery {batt:.2f} V')
        print(f'  EKF displacement      x {ekf_dx:+.4f} m  y {ekf_dy:+.4f} m')
        print(f'  encoder-only (raw)    x {enc_dx:+.4f} m  y {enc_dy:+.4f} m')
        print(f'  heading change {yaw_end:+.2f} deg (max |.| {yaw_max:.2f} deg)')
        if ground_pwm:
            print('  cruise PWM per wheel ' + ' '.join(f'{w}:{p:+.0f}'
                                                    for w, p in zip(cc.WHEELS, ground_pwm)))
        print(f'Now measure the real displacement and run:\n'
              f'  python3 scripts/calib_drive.py truth {rec["id"]} <dx_m> <dy_m>')
    finally:
        cc.shutdown(node)
    return 0


def cmd_truth(args):
    runs = load_runs()
    for r in runs:
        if r['id'] == args.id:
            r['truth'] = [args.dx, args.dy]
            save_runs(runs)
            ex, ey = r['truth'][0] - r['ekf'][0], r['truth'][1] - r['ekf'][1]
            print(f'run {r["id"]}: truth ({args.dx:+.4f}, {args.dy:+.4f}) m, '
                  f'EKF error x {ex * 100:+.1f} cm  y {ey * 100:+.1f} cm')
            return 0
    print(f'no run {args.id}')
    return 1


def solve_matrix(runs):
    # M = (sum T E^T)(sum E E^T)^-1
    ste = [[0.0, 0.0], [0.0, 0.0]]
    see = [[0.0, 0.0], [0.0, 0.0]]
    for r in runs:
        t, e = r['truth'], enc_now(r)
        for i in range(2):
            for j in range(2):
                ste[i][j] += t[i] * e[j]
                see[i][j] += e[i] * e[j]
    det = see[0][0] * see[1][1] - see[0][1] * see[1][0]
    if abs(det) < 1e-6:
        return None
    inv = [[see[1][1] / det, -see[0][1] / det], [-see[1][0] / det, see[0][0] / det]]
    return [[sum(ste[i][k] * inv[k][j] for k in range(2)) for j in range(2)] for i in range(2)]


def cmd_solve(args):
    runs = [r for r in load_runs() if r['truth'] is not None and r['end'] == 'reached']
    if args.ids:
        ids = {int(i) for i in args.ids.split(',')}
        runs = [r for r in runs if r['id'] in ids]
    axes = {r['axis'] for r in runs}
    if axes != {'x', 'y'}:
        print(f'need runs with a truth along both x and y (have {sorted(axes)})')
        return 1
    M = solve_matrix(runs)
    if M is None:
        print('runs are degenerate')
        return 1
    new = {'kin.scale_x': M[0][0], 'kin.x_per_y': M[0][1],
           'kin.y_per_x': M[1][0], 'kin.scale_y': M[1][1]}
    print(f'from runs {[r["id"] for r in runs]}:')
    last = runs[-1]['params']
    for k in KIN:
        print(f'  {k:12s} {last[k]:+.4f} -> {new[k]:+.4f}')
    print('residual per run with the new matrix (truth - M*enc), cm:')
    for r in runs:
        e, t = enc_now(r), r['truth']
        px = M[0][0] * e[0] + M[0][1] * e[1]
        py = M[1][0] * e[0] + M[1][1] * e[1]
        print(f'  run {r["id"]} ({r["axis"]} {r["target"]:+.2f}): '
              f'x {(t[0] - px) * 100:+.2f}  y {(t[1] - py) * 100:+.2f}')
    if args.apply:
        cc.init()
        node = cc.Chassis('calib_solve')
        try:
            if not node.wait_ready():
                print('firmware not ready')
                return 1
            node.set_params({k: round(v, 5) for k, v in new.items()})
            print('applied; the firmware saves them to flash')
        finally:
            cc.shutdown(node)
    else:
        for k, v in new.items():
            print(f'  ros2 param set {cc.FIRMWARE_NODE} {k} {v:.5f}')
    return 0


def cmd_list(args):
    for r in load_runs():
        t = r['truth']
        err = ''
        if t:
            err = f' err x {(t[0] - r["ekf"][0]) * 100:+.1f} y {(t[1] - r["ekf"][1]) * 100:+.1f} cm'
        print(f'{r["id"]:3d} {r["time"]} {r["axis"]} {r["target"]:+.2f} '
              f'{"line " if r["hold_line"] else "free "}{r["end"]:8s} '
              f'ekf ({r["ekf"][0]:+.3f},{r["ekf"][1]:+.3f}) enc ({r["enc"][0]:+.3f},{r["enc"][1]:+.3f}) '
              f'truth {t if t else "-"}{err} yaw {r["yaw_end_deg"]:+.2f} batt {r["battery_v"]:.2f}')
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('run')
    p.add_argument('axis', choices=['x', 'y'])
    p.add_argument('target', type=float, help='m, signed (y positive = left)')
    p.add_argument('--vmax', type=float, default=0.2)
    p.add_argument('--accel', type=float, default=0.25)
    p.add_argument('--hold-line', action='store_true', help='close the loop on the cross axis')
    p.add_argument('--yes-move', action='store_true')
    p = sub.add_parser('truth')
    p.add_argument('id', type=int)
    p.add_argument('dx', type=float)
    p.add_argument('dy', type=float)
    p = sub.add_parser('solve')
    p.add_argument('--apply', action='store_true')
    p.add_argument('--ids', help='comma separated run ids to use (default: all with truth)')
    sub.add_parser('list')
    args = ap.parse_args()
    return {'run': cmd_run, 'truth': cmd_truth, 'solve': cmd_solve, 'list': cmd_list}[args.cmd](args)


if __name__ == '__main__':
    sys.exit(main())
