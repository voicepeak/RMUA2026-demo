"""Offline PWM migration and preparation of a small, relative simulator probe."""
import argparse
from dataclasses import asdict, replace
import json
from pathlib import Path

import numpy as np

from control.motor_allocator.allocator import MotorAllocator
from control.se3_controller.controller import Se3Controller
from control.trajectory_reference import SampledReference, bounded_round_trip
from interfaces.contracts import Health
from tools.diagnostics.follow_ol1 import (CONFIG, ROOT, SCENE, PLATFORM, Sensors, build, closest,
                                         CurveTiming, WaypointCurve, waypoints, plan_inputs, sha)

DT = 1/80
GUIDES = ROOT/'docs/evidence/ol1_speed_20261230/auto_guides.json'


def probe():
    """Vertical takeoff, 0.8 m along the first R1 chord, brake, reverse and hold."""
    _, points = waypoints(json.loads(SCENE.read_bytes()), route=1)
    axis = points[1]-points[0]
    axis /= np.linalg.norm(axis)
    t = np.linspace(0., 13., 1301)
    samples = np.zeros((len(t), 9))
    for start, duration, offset in [(0., 3., np.array([0., 0., -1.])),
                                     (4., 4., .8*axis), (9., 4., -.8*axis)]:
        u = np.clip((t-start)/duration, 0., 1.)[:, None]
        samples[:, :3] += offset*u**3*(10-15*u+6*u**2)
        samples[:, 3:6] += offset*30*u**2*(1-u)**2/duration
        samples[:, 6:] += offset*60*u*(1-u)*(1-2*u)/duration**2
    return bounded_round_trip(np.column_stack((t, samples)))


def reference(scene, profile):
    if profile == 'probe':
        return probe(), np.empty((0, 3))
    stage = profile == 'stage1'
    indices, points = waypoints(scene, stage=1 if stage else None)
    if profile == 'brake':
        points = points[:3]
    knots, _ = plan_inputs(indices, points, stage, GUIDES)
    curve = CurveTiming(WaypointCurve(knots), 20. if stage else 3., accel=1.15 if stage else .8)
    t = np.linspace(0., curve.duration, int(np.ceil(curve.duration/.01))+1)
    return SampledReference(np.column_stack((t, *curve.sample(t)))), points


def simulate(args):
    sim, params, scene = build(args.platform)
    from foundation.quad import Quad
    ref, points = reference(scene, args.profile)
    cfg = json.loads(CONFIG.read_bytes())
    allocator = MotorAllocator(cfg)
    controller = Se3Controller(cfg)
    if not args.mismatch:
        params = replace(params, max_thrust=allocator.max_thrust,
                         max_reaction_torque=float(abs(allocator.B[3, 0]))*allocator.max_thrust)
        sim.quad = Quad(params)
    sensors = Sensors(args.seed, params.gravity, DT)
    origin = ref.sample(0.)[0]
    if args.profile == 'probe':
        # Local rigid body has no ground response. Translate to a clear airborne
        # start at R1, keep all static contact checks active.
        origin = waypoints(scene, route=1)[1][0]
    translation = origin-ref.sample(0.)[0]
    hover = params.mass*params.gravity/(4*params.max_thrust)
    frame = sim.reset(dict(position=origin, rotor_signal=[hover]*4))
    events, rows, fault = [], [], None
    attitude, rate = (3., 2.) if args.gains == 'offline' else (1., 1.)
    for i in range(int(np.ceil((ref.duration+4.)/DT))+1):
        t = i*DT
        state = sensors.observe(frame, i)
        p, v, a = ref.sample(t)
        p += translation
        tilt_cos = 1-2*sum(x*x for x in state.orientation_wxyz[1:3])
        if state.health != Health.OK:
            fault = state.health.value
        elif tilt_cos < np.cos(.25) or np.linalg.norm(state.angular_velocity_body) > 1.:
            fault = 'tilt or angular rate'
        elif args.profile != 'stage1' and np.linalg.norm(state.velocity_ned) > 4.:
            fault = 'speed limit'
        elif args.profile == 'probe' and np.linalg.norm(state.position_ned-origin) > 1.8:
            fault = 'position limit'
        if fault:
            break
        wrench = controller.step(state, p, v, a, dt=DT, attitude_gain_scale=attitude, rate_gain_scale=rate)
        allocation = allocator.allocate(wrench.thrust, wrench.moment)
        rows.append([t, *frame['position'], *frame['velocity'], *p, *v, *a, *allocation.pwm])
        if allocation.saturated:
            fault = 'allocation saturated'
            break
        frame, info = sim.step(allocation.pwm, DT)
        events.extend(info['gate_events'])
        if info['terminal']:
            fault = info['collision'] or 'terminal'
            break
    x = np.asarray(rows)
    error = np.linalg.norm(x[:, 1:4]-x[:, 7:10], axis=1)
    speed = np.linalg.norm(x[:, 4:7], axis=1)
    approaches = closest(points, x[:, 1:4]) if len(x) > 1 else []
    passed = 0
    for j, (tick, dist) in enumerate(approaches):
        if dist > .5 or (j and tick <= approaches[j-1][0]):
            break
        passed += 1
    if not fault and (passed != len(points) or error[-1] > .5 or speed[-1] >= .1):
        fault = 'waypoint or final hold'
    result = dict(profile=args.profile, seed=args.seed, model_mismatch=args.mismatch, gains=args.gains,
                  dt_s=DT, offline_only=True, platform=PLATFORM, params=asdict(params),
                  config_sha256=sha(CONFIG), points=len(points), passed=passed,
                  duration_s=x[-1, 0], max_tracking_m=error.max(), final_error_m=error[-1],
                  peak_speed_m_s=speed.max(), final_speed_m_s=speed[-1], max_pwm=x[:, 16:].max(),
                  failure=fault, entries=len(events))
    if passed:
        result['worst_passed_m'] = max(e for _, e in approaches[:passed])
    if args.profile == 'brake' and not fault:
        start = np.flatnonzero(np.sum(x[:, 10:13]*x[:, 13:16],axis=1) < -.1)[-1]
        while start > 0 and np.dot(x[start-1,10:13],x[start-1,13:16]) < -.1:
            start -= 1
        stop = np.flatnonzero(speed[start:] < .1)[0]+start
        result.update(brake_start_speed_m_s=speed[start], brake_s=x[stop,0]-x[start,0],
                      brake_m=np.linalg.norm(np.diff(x[start:stop+1,1:4],axis=0),axis=1).sum())
    np.savetxt(args.out/'log.csv', x, delimiter=',', fmt='%.8f',
               header='t,n,e,d,vn,ve,vd,rn,re,rd,rvn,rve,rvd,ran,rae,rad,pwm0,pwm1,pwm2,pwm3',comments='')
    (args.out/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(args.out, fault, passed, 'peak error', error.max(), 'speed', speed.max())
    return int(bool(fault))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('profile', choices=('prepare','probe','brake','r1','stage1'))
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--platform', type=Path, default=Path('../rmua2026-platform'))
    parser.add_argument('--seed', type=int, default=123)
    parser.add_argument('--gains', choices=('stock','offline'), default='stock')
    parser.add_argument('--mismatch', action='store_true')
    args = parser.parse_args()
    if args.profile == 'prepare':
        with (args.out/'probe.npy').open('xb') as f:
            np.save(f, probe().rows)
    else:
        args.out.mkdir(parents=True, exist_ok=False)
        raise SystemExit(simulate(args))
