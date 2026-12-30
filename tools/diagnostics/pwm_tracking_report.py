"""Summarize bounded PWM simulator runs from logged estimates, without ground truth."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from evaluation.metrics.imu_control_latency import evaluate


def summarize(run):
    summary = json.loads((run/'pwm_summary.json').read_bytes())
    if summary['stage'] != 'LOCAL_PWM_BOUNDED_TRAJECTORY':
        raise ValueError('expected a bounded PWM trajectory experiment')
    telemetry = (run/'pwm_telemetry.jsonl').read_bytes()
    rows = [json.loads(row) for row in telemetry.splitlines()]
    if len(rows) != summary['commands']:
        raise ValueError('partial telemetry')
    result = dict(scene=run.name, seed=int(run.name.split('-')[2]), fault=summary['fault'],
                  official_result='UNKNOWN', commands=len(rows),
                  config=json.loads((run/'game_config.json').read_bytes()),
                  telemetry_sha256=hashlib.sha256(telemetry).hexdigest(),
                  inputs={Path(p).name:h for h,p in (line.split(maxsplit=1) for line in
                          (run/'inputs.sha256').read_text().splitlines())})
    if (run/'fault_observation.json').exists():
        result['guard_event'] = json.loads((run/'fault_observation.json').read_bytes())['rate_guard_event']
    if not rows:
        return result
    t = np.array([r['sim_elapsed'] for r in rows])
    ref = np.array([r['reference'] for r in rows])
    p = np.array([r['state']['position_ned'] for r in rows])
    v = np.array([r['state']['velocity_ned'] for r in rows])
    error = np.linalg.norm(p-ref,axis=1)
    origin = np.asarray(summary['origin_ned'])
    latency = evaluate(rows)
    if not latency['timing_complete'] or np.any(np.diff(t)<=0):
        raise ValueError('incomplete or nonmonotone timebase')
    result.update(elapsed_imu_s=t[-1], max_tracking_m=error.max(), rms_tracking_m=np.sqrt(np.mean(error**2)),
                  max_east_error_m=np.max(abs(p[:,1]-ref[:,1])),
                  max_radius_m=np.linalg.norm(p-origin,axis=1).max(),
                  peak_pwm=max(max(r['command']['values']) for r in rows),
                  saturated_ticks=sum(r['allocation']['saturated'] for r in rows),
                  peak_speed_m_s=np.linalg.norm(v,axis=1).max(),
                  callback_to_publish_ms_p50_p95_p99_max=(np.array(
                      latency['arrival_to_publish_end_p50_p95_p99_max_s'])*1000).tolist())
    if t[-1] >= summary['reference_duration_s']+1.:
        hold = t >= t[-1]-1.
        result.update(final_error_m=error[-1], final_speed_m_s=np.linalg.norm(v[-1]), last_second_max_error_m=error[hold].max(),
                      last_second_mean_speed_m_s=np.linalg.norm(v[hold],axis=1).mean(),
                      outbound_north_m=np.median(p[(t>=8)&(t<9),0])-origin[0],
                      return_north_m=np.median(p[hold,0])-origin[0])
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    args = parser.parse_args()
    print(json.dumps([summarize(run) for run in args.runs], indent=2, allow_nan=False))
