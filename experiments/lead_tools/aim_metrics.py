#!/usr/bin/env python3
"""Impact-level aim metrics from bench evidence (lead tool, read-only).

For rotation runs: cluster Armor impacts by nearest plate centre in the target
local frame, decompose the miss vector into radial / tangential / vertical and
report hit-rate + control coverage from aim.jsonl. Impact-level statistics are
far less noisy than panel DPS (N=300 shots, sigma_tangential=2.4 cm -> SE 1.2 mm),
so they are the primary signal for aim/lead tuning.
"""
import argparse, glob, json, math, os, statistics as st, sys

R = 0.21  # plate centre radius in target local frame (sim training scene)
CENTERS = [(R * math.cos(k * math.pi / 2), R * math.sin(k * math.pi / 2)) for k in range(4)]


def pct(v, q):
    if not v:
        return float('nan')
    v = sorted(v)
    i = min(len(v) - 1, max(0, int(round(q * (len(v) - 1)))))
    return v[i]


def quantiles(values, name, out):
    if not values:
        out[name] = None
        return
    out[name] = {
        'n': len(values),
        'mean': sum(values) / len(values),
        'std': st.pstdev(values),
        'p10': pct(values, 0.10),
        'p50': pct(values, 0.50),
        'p90': pct(values, 0.90),
    }


def analyze_rotation(run_dir):
    hits = glob.glob(os.path.join(run_dir, 'hits.jsonl'))
    kinds, radial, tang, vert, absd, plates = {}, [], [], [], [], {}
    for f in hits:
        for line in open(f):
            try:
                d = json.loads(line)
            except json.JSONDecodeError:
                continue
            if d.get('event') != 'impact':
                continue
            k = d.get('kind')
            kinds[k] = kinds.get(k, 0) + 1
            loc = d.get('local')
            if k != 'Armor' or not loc or len(loc) < 3:
                continue
            lx, lz, ly = loc[0], loc[2], loc[1]
            best = min(range(4), key=lambda i: (lx - CENTERS[i][0]) ** 2 + (lz - CENTERS[i][1]) ** 2)
            dx, dz = lx - CENTERS[best][0], lz - CENTERS[best][1]
            c = CENTERS[best]
            n = math.hypot(*c) or 1.0
            ux, uz = c[0] / n, c[1] / n
            radial.append(dx * ux + dz * uz)
            tang.append(-dx * uz + dz * ux)
            vert.append(ly)
            absd.append(math.hypot(dx, dz))
            plates[best] = plates.get(best, 0) + 1
    out = {'run': os.path.basename(os.path.normpath(run_dir)), 'impact_kinds': kinds,
           'plates': plates}
    quantiles(radial, 'radial_m', out)
    quantiles(tang, 'tangential_m', out)
    quantiles(vert, 'vertical_m', out)
    quantiles(absd, 'abs_m', out)
    shots = sum(kinds.values()) - kinds.get('Armor', 0)
    out['non_armor_impacts'] = shots
    return out


def analyze_aim(run_dir):
    rows = []
    for f in glob.glob(os.path.join(run_dir, 'aim.jsonl')):
        for line in open(f):
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                pass
    if not rows:
        return None
    def frac(key, val=1):
        return sum(1 for r in rows if r.get(key) == val) / len(rows)
    ages = [r['age_ms'] for r in rows if 'age_ms' in r]
    proc = [r['processing_ms'] for r in rows if 'processing_ms' in r]
    diag = {}
    for r in rows:
        if r.get('control') != 1:
            key = (r.get('diagnostic') or '')[:48]
            diag[key] = diag.get(key, 0) + 1
    out = {'run': os.path.basename(os.path.normpath(run_dir)), 'frames': len(rows),
           'control_frac': frac('control'), 'shoot_frac': frac('shoot_request'),
           'rotation_used_frac': frac('rotation_used'), 'observed_frac': frac('observed')}
    if ages:
        out['age_ms'] = {'p50': pct(ages, 0.5), 'p90': pct(ages, 0.9), 'p99': pct(ages, 0.99)}
    if proc:
        out['processing_ms'] = {'p50': pct(proc, 0.5), 'p90': pct(proc, 0.9), 'p99': pct(proc, 0.99)}
    out['no_control_diagnostics'] = dict(sorted(diag.items(), key=lambda kv: -kv[1])[:6])
    return out


def analyze_scores(run_dir):
    result = {}
    for f in glob.glob(os.path.join(run_dir, '*_scores.json')):
        try:
            d = json.load(open(f))
        except Exception:
            continue
        result[os.path.basename(f).replace('_scores.json', '')] = {
            'shots': d.get('shots'), 'hits': d.get('hits'),
            'acc': d.get('accuracy_percent'), 'dps': d.get('dps')}
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs', nargs='+', help='bench run directories')
    ap.add_argument('--json-out', default=None)
    args = ap.parse_args()
    summary = []
    for run in args.runs:
        entry = {'run_dir': run, 'scores': analyze_scores(run)}
        aim = analyze_aim(run)
        if aim:
            entry['aim'] = aim
        rot = analyze_rotation(run)
        if rot['impact_kinds'].get('Armor'):
            entry['rotation_impacts'] = rot
        summary.append(entry)
    text = json.dumps(summary, indent=2, ensure_ascii=False)
    print(text)
    if args.json_out:
        open(args.json_out, 'w').write(text)


if __name__ == '__main__':
    main()
