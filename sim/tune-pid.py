#!/usr/bin/env python3
"""Simulator-only PID search for RW-Template PROS. Python 3 standard library only."""
import argparse
import json
import math
import random
import re
import statistics
import subprocess
import sys
import tempfile
from pathlib import Path

PROJECT = Path(__file__).resolve().parent.parent
BIN = PROJECT / 'sim/build/rw-sim'
KINDS = ('distance', 'turn', 'heading')
PREFIXES = ('distance', 'turn', 'heading_correction')
# Signed target, initial heading. Fresh simulation for each test.
TRAIN = {'distance': [(12,0),(-24,0),(36,0),(-60,0),(60,0)],
         'turn': [(15,0),(-45,0),(90,0),(-135,0),(180,0)],
         'heading': [(24,8),(48,-8),(-24,8),(-48,-8)]}
VALID = {'distance': [(18,0),(-36,0),(48,0),(-54,0)],
         'turn': [(-15,0),(45,0),(-90,0),(135,0),(-180,0)],
         'heading': [(30,-6),(42,12),(-30,-10),(-42,6)]}


def command(args, timeout=45):
    p = subprocess.run([str(a) for a in args], cwd=PROJECT, text=True,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout)
    if p.returncode:
        raise RuntimeError(f'Command failed ({p.returncode}): {args}\n{p.stdout}')
    return p.stdout


def read_replay(path):
    text = path.read_text(encoding='utf-8')
    marker = 'const SIM = '
    if marker not in text:
        raise RuntimeError('Replay does not contain SIM data')
    data, _ = json.JSONDecoder().raw_decode(text.split(marker, 1)[1].lstrip())
    if not isinstance(data, dict) or len(data.get('samples', [])) < 2:
        raise RuntimeError('Empty simulator replay')
    if any(len(s) < 13 or not all(math.isfinite(v) for v in s) for s in data['samples']):
        raise RuntimeError('Invalid sample in simulator replay')
    return data


def measure(data, kind, target):
    """Use true pose, not estimated pose. Scores are lower-is-better heuristics."""
    s = data['samples']
    x0, y0, h0 = s[0][1:4]
    # Unwrap true heading in case a future replay format wraps at 360 degrees.
    heading = [0.0]
    for a,b in zip(s,s[1:]):
        heading.append(heading[-1] + math.remainder(b[3]-a[3], 360))
    sign = 1 if target > 0 else -1
    turn = kind == 'turn'
    progress = [sign*v for v in heading] if turn else [sign*(a[2]-y0) for a in s]
    target_abs = abs(target)
    error = [abs(target_abs-v) for v in progress]
    cross = [abs(a[1]-x0) for a in s]
    angular = [abs(math.remainder(a[3],360)) for a in s]
    tol = 2.0 if turn else 1.5
    # Require a sustained final window in tolerance, not simply first crossing.
    good = [e <= tol and (cross[i] <= 2.5 if not turn else True) and
            (angular[i] <= 3 if not turn else True) for i,e in enumerate(error)]
    last_bad = max((i for i,ok in enumerate(good) if not ok), default=-1)
    duration = s[-1][0] - s[0][0]
    settled = last_bad + 1 < len(s) and s[-1][0] - s[last_bad+1][0] >= .25
    settle_time = s[last_bad+1][0] - s[0][0] if settled else duration
    overshoot = max(0.0, max(progress)-target_abs)
    integral = sum((error[i]+error[i-1])*.5*max(0,s[i][0]-s[i-1][0])
                   for i in range(1,len(s))) / target_abs
    motion_end = max((a[0] for a in s if a[7]), default=0.0)
    timeout = data.get('reason') != 'auton finished' or motion_end >= (3.48 if turn else 4.48)
    wall = any(max(abs(a[1]),abs(a[2])) >= data['half']-data['size']/2-.02 for a in s)
    failure = timeout or wall or not settled
    score = (2.0*error[-1]/tol + 1.5*overshoot/tol + settle_time + .45*integral
             + 12.0*int(failure))
    if not turn:
        score += .5*cross[-1] + .25*max(cross) + .25*angular[-1]
        if kind == 'heading':
            score += .08*statistics.mean(angular) + .15*max(0, max(angular)-abs(h0))
    else:
        score += .5*max(math.hypot(a[1]-x0,a[2]-y0) for a in s)
    return {'score': score, 'final_error':error[-1], 'overshoot':overshoot,
            'settle_s':settle_time, 'failed':bool(failure), 'timeout':bool(timeout),
            'wall':bool(wall), 'cross_track':cross[-1],
            'final_heading_error':error[-1] if turn else angular[-1]}


def suite(kind, validation=False, quick=False):
    cases = VALID[kind] if validation else TRAIN[kind]
    if quick:
        cases = cases[:2]
    seeds = (101, 307) if validation else (1, 19)
    if quick:
        seeds = seeds[:1]
    return [(kind, target, heading, seed) for target,heading in cases for seed in seeds]


class Evaluator:
    def __init__(self, profile_args, temp):
        self.profile_args = profile_args
        self.replay = Path(temp) / 'trial.html'
        self.cache = {}
        self.runs = 0

    def trial(self, gains, case):
        key = (tuple(gains), case)
        if key in self.cache:
            return self.cache[key]
        kind, target, heading, seed = case
        # Start far enough from the wall to permit either direction and overshoot.
        y = 0 if kind == 'turn' else -target/2
        if self.replay.exists():
            self.replay.unlink()
        args = [BIN, '--pid-test', kind, '--pid-target', str(target), '--start', f'0,{y},{heading}',
                '--walls', '--seed', str(seed), '--time', '8', '--out', self.replay,
                '--pid-gains', ','.join(f'{g:.12g}' for g in gains), *self.profile_args]
        command(args)
        metrics = measure(read_replay(self.replay), kind, target)
        self.runs += 1
        result = {'controller':kind, 'target':target, 'initial_heading':heading, 'seed':seed, **metrics}
        self.cache[key] = result
        return result

    def evaluate(self, gains, cases):
        results = [self.trial(gains,c) for c in cases]
        # Give poor cases weight rather than optimizing only the average.
        return {'score': statistics.mean(r['score'] for r in results) + .2*max(r['score'] for r in results),
                'failures': sum(r['failed'] for r in results), 'cases': results}


def search(ev, gains, kind, trials, tune_i, quick, rng):
    index = 3*KINDS.index(kind)
    # Heading gain changes also affect ordinary driveTo() tests.
    train = suite(kind, quick=quick)
    valid = suite(kind, validation=True, quick=quick)
    if kind == 'heading':
        train += suite('distance',quick=quick)
        valid += suite('distance',validation=True,quick=quick)
    start = list(gains)
    best = list(start)
    best_result = ev.evaluate(best, train)
    before = best_result['score']
    dims = [index, index+2] + ([index+1] if tune_i else [])
    # Bound search relative to current gains; positive fallback scales allow zero gains to be explored.
    reference = [max(start[j], (0.1 if j%3 == 0 else .001 if j%3 == 1 else 0.5)) for j in dims]
    limits = [(0.0, 4.0*v) for v in reference]
    print(f'\n{kind}: training baseline {before:.3f}', flush=True)
    for i in range(trials):
        candidate = best.copy()
        scale = .85*(1-i/max(1,trials))+.15
        if i < 2*len(dims):
            d = i//2
            j = dims[d]
            candidate[j] = start[j] + (-1 if i%2 == 0 else 1)*reference[d]*.5
        elif i%5 == 0:
            for j,ref in zip(dims,reference):
                candidate[j] = ref*math.exp(rng.uniform(-1.5,1.25))
        else:
            for j,ref in zip(dims,reference):
                if rng.random() < .7:
                    candidate[j] += rng.gauss(0,ref*scale*.5)
        for j,(lo,hi) in zip(dims,limits):
            candidate[j] = round(max(lo,min(hi,candidate[j])),8)
        result = ev.evaluate(candidate,train)
        if (result['failures'],result['score']) < (best_result['failures'],best_result['score']):
            best,best_result = candidate,result
            print(f'  candidate {i+1}/{trials}: score {result["score"]:.3f}, gains {best[index:index+3]}',flush=True)
    a,b = ev.evaluate(start,valid),ev.evaluate(best,valid)
    accept = b['failures'] <= a['failures'] and b['score'] < a['score']-1e-8
    print(f'  unseen validation: {a["score"]:.3f} -> {b["score"]:.3f}; {"accepted" if accept else "kept baseline"}',flush=True)
    return best if accept else start, {'controller':kind,'accepted':accept,'training_before':before,
                                         'training_after':best_result['score'], 'validation_before':a,
                                         'validation_candidate':b, 'candidate_gains':best}


def check_profile(path):
    # RW's loader silently ignores bad/missing keys, so catch incomplete calibration files here.
    values = {}
    for line in path.read_text(encoding='utf-8').splitlines():
        m = re.match(r'^\s*([A-Za-z_]+)\s*=\s*([^#]+)',line)
        if m:
            values[m[1]] = float(m[2].strip())
    positive = ('kV','kA','max_accel','traction_accel','brake_decel','coast_decel','tread_slip','turn_scrub')
    nonnegative = ('kS','lateral_skid')
    for k in positive+nonnegative:
        if k not in values or not math.isfinite(values[k]) or values[k] < 0 or (k in positive and values[k] == 0):
            raise ValueError(f'Invalid or missing profile value: {k}')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--controller',choices=(*KINDS,'all'),default='all')
    ap.add_argument('--trials',type=int,default=24,help='candidate gain sets per controller (default 24)')
    ap.add_argument('--profile',type=Path,help='fitted robot profile (default sim/robot-profile.txt)')
    ap.add_argument('--allow-default',action='store_true',help='allow generic drivetrain only if no profile exists')
    ap.add_argument('--tune-i',action='store_true',help='also vary integral gain; otherwise keep existing I')
    ap.add_argument('--quick',action='store_true',help='tiny smoke-test suite, not for real tuning')
    ap.add_argument('--seed',type=int,default=2027,help='optimizer random seed')
    ap.add_argument('--out',type=Path,help='JSON report path (default sim/out/pid-tuning.json)')
    args = ap.parse_args()
    if not 1 <= args.trials <= 2000:
        ap.error('--trials must be 1..2000')
    if not (PROJECT/'project.pros').exists():
        ap.error('Put this script in the standalone PROS project sim/ folder (next to project.pros).')
    profile = args.profile.resolve() if args.profile else PROJECT/'sim/robot-profile.txt'
    if profile.is_file():
        check_profile(profile)
        profile_args = ['--profile', str(profile)]
        print(f'Using fitted profile: {profile}',flush=True)
        profile_label = str(profile)
    elif args.allow_default and args.profile is None:
        profile_args = ['--no-profile']
        profile_label = 'DEFAULT (uncalibrated)'
        print('WARNING: using generic drivetrain. Results are not robot-specific.',flush=True)
    else:
        ap.error(f'No profile at {profile}. Run sh sim/fit-profile.sh rw_drive_log.csv from the project root first, or --allow-default for testing.')
    if args.quick:
        print('WARNING: quick smoke mode; do not use its results for real robot tuning.',flush=True)
    print('Compiling standalone simulator once...',flush=True)
    text = command(['sh','sim/run-sim.sh','--pid-current',*profile_args],timeout=600)
    m = re.search(r'^PID_GAINS=(\[.*\])$',text,re.M)
    if not m:
        raise RuntimeError('No PID_GAINS output; install the updated standalone sim-main.cpp first.\n'+text)
    original = json.loads(m[1]); gains = list(original)
    if len(original)!=9 or any(not math.isfinite(v) or v<0 for v in original):
        raise RuntimeError('Expected nine nonnegative finite configured PID gains')
    controllers = list(KINDS) if args.controller=='all' else [args.controller]
    check = list(controllers)
    if 'heading' in check and 'distance' not in check:
        check.append('distance')
    with tempfile.TemporaryDirectory(prefix='rw-pid-') as temp:
        ev = Evaluator(profile_args,temp)
        rng = random.Random(args.seed)
        stages = []
        for kind in controllers:
            gains, stage = search(ev,gains,kind,min(args.trials,4) if args.quick else args.trials,args.tune_i,args.quick,rng)
            stages.append(stage)
        # Recheck the combined result on validation cases: no selected/dependent suite may regress.
        comparison = {}
        for k in check:
            cases = suite(k,validation=True,quick=args.quick)
            a,b = ev.evaluate(original,cases),ev.evaluate(gains,cases)
            comparison[k] = {'baseline':a,'candidate':b}
        accepted = all(v['candidate']['failures']<=v['baseline']['failures'] and
                       v['candidate']['score']<=v['baseline']['score']+1e-8 for v in comparison.values())
        proposed = gains.copy()
        if not accepted:
            print('Combined gains regressed on validation. Keeping original gains.',flush=True)
            gains = original.copy()
        report = {'profile':profile_label,'quick':args.quick,'trials':min(args.trials,4) if args.quick else args.trials,
                  'seed':args.seed,'tune_i':args.tune_i,'simulator_runs':ev.runs,'original_gains':original,
                  'proposed_gains':proposed,'recommended_gains':gains,'combined_validation_passed':accepted,
                  'stages':stages,'validation':comparison,
                  'note':'Simulation-only recommendations; validation uses other motions/seeds, not physical data.'}
    path = args.out.resolve() if args.out else PROJECT/'sim/out/pid-tuning.json'
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print('\nValidation (lower score is better):')
    for k,v in comparison.items():
        a,b=v['baseline'],v['candidate'] if accepted else v['baseline']
        print(f'  {k}: {a["score"]:.3f} -> {b["score"]:.3f}; failures {a["failures"]} -> {b["failures"]}')
    print('\n'+('SMOKE TEST ONLY' if args.quick else 'Suggested gains for physical validation')+' (source files unchanged):')
    for i,prefix in enumerate(PREFIXES):
        p,integ,d=gains[3*i:3*i+3]
        print(f'double {prefix}_kp = {p:.8g}, {prefix}_ki = {integ:.8g}, {prefix}_kd = {d:.8g};')
    print(f'\n{report["simulator_runs"]} simulation runs. Report: {path}')


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError,ValueError,OSError,subprocess.TimeoutExpired) as exc:
        print(f'PID tuner error: {exc}',file=sys.stderr)
        sys.exit(1)
