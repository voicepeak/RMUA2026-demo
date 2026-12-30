"""Offline waypoint tracking in the research simulator. No live flight interface."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from control.motor_allocator.allocator import MotorAllocator
from control.se3_controller.controller import Se3Controller
from estimation.imu_gps import ImuGpsEstimator
from interfaces.contracts import Health
from planning.spacetime_local.curve_timing import CurveTiming
from planning.spacetime_local.waypoint_curve import WaypointCurve
from tools.diagnostics.ol1_sim import build, ned_m, sha, ROOT, SCENE, PLATFORM, RADIUS_M

GUIDES = ROOT / 'docs/evidence/ol1_follow_20261230/hub_guides.json'
DT = .01
TOL = .5
CONFIG = ROOT / 'configs/vehicle_identification.json'
NOISE = dict(accel_m_s2=.025, gyro_rad_s=.001, gps_m=.03, attitude_rad=.002)


class Sensors:
    """Synthetic IMU at the control rate and GPS pose at 10 Hz for the ESKF."""
    def __init__(self, seed, gravity, dt=DT):
        self.dt = dt
        self.gps_ticks = round(.1/dt)
        self.rng = np.random.default_rng(seed)
        self.gravity = np.array([0., 0., gravity])
        self.filter = ImuGpsEstimator()

    def observe(self, frame, tick):
        rot = Rotation.from_quat(frame['quaternion_wxyz'][[1, 2, 3, 0]])
        stamp = 1. + tick*self.dt
        noise = lambda key: self.rng.normal(0, NOISE[key], 3)
        if tick % self.gps_ticks == 0:
            position = frame['position'] + noise('gps_m')
            attitude = (rot * Rotation.from_rotvec(noise('attitude_rad'))).as_quat()[[3, 0, 1, 2]]
        if tick == 0:
            self.filter.initialize(position, attitude)
            accel = -self.gravity
            omega = np.zeros(3)
        else:
            accel = self.previous_rot.inv().apply((frame['velocity']-self.previous_v)/self.dt - self.gravity)
            omega = (self.previous_rot.inv()*rot).as_rotvec()/self.dt
        self.previous_rot = rot
        self.previous_v = frame['velocity'].copy()
        self.filter.propagate(stamp, accel + noise('accel_m_s2'), omega + noise('gyro_rad_s'))
        if tick % self.gps_ticks == 0:
            self.filter.update_gps(stamp, position, attitude)
        return self.filter.snapshot()


def closest(points, actual):
    """Closest approach on recorded line segments, including between samples."""
    starts = actual[:-1]
    delta = np.diff(actual, axis=0)
    d2 = np.einsum('ij,ij->i', delta, delta)
    rows = []
    for point in points:
        rel = point-starts
        u = np.clip(np.einsum('ij,ij->i', rel, delta) / np.maximum(d2, 1e-24), 0, 1)
        errors = np.linalg.norm(rel - u[:, None]*delta, axis=1)
        i = int(np.argmin(errors))
        rows.append((float(i + u[i]), float(errors[i])))
    return rows


def waypoints(scene, route=None, outward=False, stage=None):
    """For stage tests use the main roads only, with no extra hub waypoints."""
    if stage is not None:
        if route is not None or outward:
            raise ValueError('choose either a main-road stage or one directed route')
        indices = [(leg['route'], i) for leg in scene['stages'][stage-1]['legs']
                   for i in leg['main_indices']]
    else:
        route = route or 1
        indices = [(route, i) for i in range(len(scene['routes'][str(route)]['roots']))]
        if not outward:
            indices.reverse()
    return indices, ned_m([scene['routes'][str(r)]['roots'][i] for r, i in indices])


def plan_inputs(indices, points, guided, guide_file=GUIDES):
    """Keep intermediate guides separate from the measured waypoint list."""
    if not guided:
        return points, np.arange(len(points))
    guides = json.loads(guide_file.read_bytes())
    inbound, outbound = str(indices[0][0]), str(indices[-1][0])
    split = indices.index((int(outbound), 0))
    via = ned_m(guides[inbound] + guides[outbound][::-1])
    measured = np.arange(len(points))
    measured[split:] += len(via)
    return np.vstack([points[:split], via, points[split:]]), measured


def run(args):
    sim, params, scene = build(args.platform)
    indices, points = waypoints(scene, args.route, args.outward, args.stage)
    guide_file = args.guide_file or GUIDES
    knots, measured = plan_inputs(indices, points, args.hub_guides, guide_file)
    plan = WaypointCurve(knots, cruise=args.speed)
    if args.curve_timing:
        plan = CurveTiming(plan, args.speed, accel=args.profile_accel)
    times = np.arange(math.ceil((plan.duration + 3.) / DT)+1)*DT
    pos, vel, acc = plan.sample(times)
    cfg = json.loads(CONFIG.read_bytes())
    # Preserve allocator signs and ceiling, use the same per-rotor model as PhysicsSim.
    rps2 = (cfg['max_rpm']/60.)**2
    cfg.update(thrust_coefficient_rps2=params.max_thrust/rps2,
               torque_coefficient_rps2=params.max_reaction_torque/rps2)
    allocator = MotorAllocator(cfg)
    ctrl = Se3Controller(cfg)
    sensors = Sensors(args.seed, params.gravity)
    hover = params.mass*params.gravity/(4*params.max_thrust)
    frame = sim.reset(dict(position=pos[0], rotor_signal=[hover]*4))
    events, ambiguous, log = [], [], []
    failure = None
    pwm = np.array([hover]*4)
    saturated = False
    for i, t in enumerate(times):
        est = sensors.observe(frame, i)
        log.append([frame['t'], *frame['position'], *frame['velocity'], *pos[i], *pwm])
        if est.health != Health.OK:
            failure = est.health.value
            break
        if np.linalg.norm(est.angular_velocity_body) > 1. or 1-2*sum(v*v for v in est.orientation_wxyz[1:3]) < math.cos(.35):
            failure = 'attitude or rate limit'
            break
        if i == len(times)-1:
            break
        wrench = ctrl.step(est, pos[i], vel[i], acc[i], dt=DT, allow_integral=not saturated,
                           attitude_gain_scale=3., rate_gain_scale=2.)
        allocation = allocator.allocate(wrench.thrust, wrench.moment)
        pwm = allocation.pwm
        saturated = allocation.saturated
        if saturated:
            failure = 'allocation saturated'
            break
        frame, info = sim.step(pwm, DT)
        events.extend(info['gate_events'])
        ambiguous.extend(info['ambiguous_gate_events'])
        if info['terminal']:
            failure = info['collision'] or 'terminal'
            log.append([frame['t'], *frame['position'], *frame['velocity'], *pos[i+1], *pwm])
            break
    data = np.asarray(log)
    actual = data[:, 1:4]
    tracking = np.linalg.norm(actual-data[:, 7:10], axis=1)
    speed = np.linalg.norm(data[:, 4:7], axis=1)
    approaches = closest(points, actual) if len(log) > 1 else []
    rows = [dict(route=r, index=k, time_s=float(np.interp(t, np.arange(len(log)), data[:, 0])),
                 error_m=e, speed_m_s=float(np.interp(t, np.arange(len(log)), speed)))
            for (r, k), (t, e) in zip(indices, approaches)]
    passed, last = 0, -1
    for row in rows:
        if row['error_m'] > TOL or row['time_s'] <= last:
            break
        last = row['time_s']
        passed += 1
    if failure is None:
        if passed != len(indices):
            failure = 'missed or out-of-order waypoint'
        elif tracking[-1] > TOL or speed[-1] >= .1:
            failure = 'failed final hold'
    success = failure is None
    expected = [(scene['routes'][str(r)]['name'], i) for r, i in indices]
    entered = [(e['track'], e['index']) for e in events]
    result = dict(stage_main_only=args.stage, hub_guides=args.hub_guides, route=None if args.stage else indices[0][0],
                  direction='inward-outward' if args.stage else ('outward' if args.outward else 'inward'),
                  exact_box_sequence=entered == expected and not ambiguous,
                  curve_timing=args.curve_timing, peak_reference_speed_m_s=float(np.linalg.norm(vel,axis=1).max()),
                  seed=args.seed, cruise_m_s=args.speed, duration_s=float(data[-1,0]),
                  success=bool(success), failure=failure, waypoint_count=len(indices),
                  passed_in_order=passed, tolerance_m=TOL, approaches=rows,
                  max_point_error_m=max((r['error_m'] for r in rows), default=None) if passed == len(indices) else None,
                  max_passed_error_m=max((r['error_m'] for r in rows[:passed]), default=None),
                  ref_interpolation_error_m=float(np.linalg.norm(plan.path(plan.stations[measured])-points,axis=1).max()),
                  max_tracking_error_m=float(tracking.max()), rms_tracking_m=float(np.sqrt(np.mean(tracking**2))),
                  final_error_m=float(tracking[-1]), peak_speed_m_s=float(speed.max()), final_speed_m_s=float(speed[-1]),
                  peak_reference_acceleration_m_s2=float(np.linalg.norm(acc,axis=1).max()),
                  traveled_m=float(np.linalg.norm(np.diff(actual,axis=0),axis=1).sum()),
                  box_entries=events, ambiguous_entries=ambiguous, gps_rejections=sensors.filter.rejections,
                  params=asdict(params), noise_std=NOISE, platform=PLATFORM, body_radius_m=RADIUS_M,
                  config=cfg, offline_only=True, hashes={p.name:sha(p) for p in
                      (Path(__file__), SCENE, CONFIG, Path(__file__).with_name('ol1_sim.py'),
                       ROOT/'planning/spacetime_local/waypoint_curve.py')})
    if args.hub_guides:
        result['hashes'][guide_file.name] = sha(guide_file)
    if args.curve_timing:
        result['profile_accel_m_s2'] = args.profile_accel
        result['hashes']['curve_timing.py'] = sha(ROOT/'planning/spacetime_local/curve_timing.py')
    np.savetxt(args.out/'flight.csv', data, fmt='%.8f', delimiter=',', comments='',
               header='t,n,e,d,vn,ve,vd,ref_n,ref_e,ref_d,pwm0,pwm1,pwm2,pwm3')
    (args.out/'summary.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(args.out, 'passed', passed, '/', len(indices), 'success', success, 'failure', failure,
          'max point error', result['max_point_error_m'], 'peak tracking error', tracking.max(),
          'entries', len(events), 'time', data[-1,0])
    return success


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--platform', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--route', type=int, choices=range(1, 13))
    p.add_argument('--stage', type=int, choices=range(1, 7), help='both main roads only, omit inspections')
    p.add_argument('--hub-guides', action='store_true', help='insert experimental junction opening guides')
    p.add_argument('--guide-file', type=Path, help='custom junction guide JSON, implies --hub-guides')
    p.add_argument('--curve-timing', action='store_true', help='arc length and curvature-based speed scheduling')
    p.add_argument('--profile-accel', type=float, help='acceleration budget for --curve-timing (default 1.35)')
    p.add_argument('--seed', type=int, default=123)
    p.add_argument('--speed', type=float, default=5.)
    p.add_argument('--outward', action='store_true')
    options = p.parse_args()
    if options.profile_accel is not None and not options.curve_timing:
        p.error('--profile-accel requires --curve-timing')
    if options.profile_accel is None:
        options.profile_accel = 1.35
    if options.guide_file:
        options.hub_guides = True
    if options.stage and (options.route or options.outward):
        p.error('--stage cannot be combined with --route or --outward')
    if options.hub_guides and not options.stage:
        p.error('--hub-guides requires --stage')
    options.out.mkdir(parents=True, exist_ok=False)
    sys.exit(0 if run(options) else 1)
