"""Summarize a saved 100 Hz capture. Reads files only; never opens CAN/ROS."""
import argparse
import gzip
import json
import math
from pathlib import Path


def summarize(path):
    with gzip.open(path,'rt',encoding='utf-8') as stream:rows=[json.loads(line) for line in stream]
    header,footer=rows[0],rows[-1];all_samples=[r for r in rows if r['type']=='sample']
    samples=[r for r in all_samples if r['goal']==header['goal']] or all_samples
    def stats(values):
        if not values:return None
        values=sorted(values)
        return dict(min=values[0],median=values[len(values)//2],p99=values[min(len(values)-1,int(len(values)*.99))],max=values[-1])
    result=dict(file=str(path),goal=header['goal'],kind=header.get('kind','trajectory'),
        status=(footer.get('result') or {}).get('status'),samples=len(samples),total_samples=footer['samples'],
        dropped=footer['dropped'],closed=footer['closed'],
        control_period_ms=stats([r['loop_ms'] for r in samples]),
        send_batch_ms=stats([r['send_batch_ms'] for r in samples]),
        max_feedback_age_ms=max((max(r['feedback_age_ms']) for r in samples),default=0),
        handover_delta_deg={n:math.degrees(v) for n,v in header.get('handover_delta',{}).items()},joints={})
    for i,n in enumerate(header['joint_names']):
        if not samples:continue
        actual=[r['v'][i] for r in samples];targets=[r['path_v'][i] for r in samples]
        stale=longest=0.
        for prev,cur in zip(samples,samples[1:]):
            if cur['feedback_seq'][i] is not None and cur['feedback_seq'][i]==prev['feedback_seq'][i]:
                stale+=cur['monotonic']-prev['monotonic'];longest=max(longest,stale)
            else:stale=0.
        result['joints'][n]=dict(max_error_deg=max(abs(math.degrees(r['target_q'][i]-r['q'][i])) for r in samples),
            peak_measured_velocity=max(map(abs,actual)),peak_path_velocity=max(map(abs,targets)),
            max_command_step_deg=max(abs(math.degrees(r['command_step'][i])) for r in samples),
            longest_unchanged_feedback_ms=1000*longest)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('capture',nargs='?');args=parser.parse_args()
    if args.capture:path=Path(args.capture)
    else:
        folder=Path(__file__).resolve().parents[1]/'openarm_motion_pc/log/experiments/control_traces'
        paths=list(folder.glob('*.jsonl.gz'))
        if not paths:parser.error('No completed control captures')
        path=max(paths,key=lambda f:f.stat().st_mtime)
    print(json.dumps(summarize(path),ensure_ascii=False,indent=2))
