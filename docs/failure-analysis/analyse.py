"""Describe archived windows and a separate session. Write aggregate results only."""
import argparse
from collections import Counter, defaultdict
from datetime import datetime, timezone
from glob import glob
import json
from pathlib import Path


def stream(patterns):
    for name in sorted({path for pattern in patterns for path in glob(pattern)}):
        with open(name, "rb") as f:
            for line in f:
                if line.strip():
                    yield json.loads(line)


def quantile(values, p):
    x = sorted(values)
    return x[min(len(x) - 1, int(p * len(x)))]


def label(e):
    if 'hp_drop_after_zero_hit_plan' in e['categories']:
        return 'zero'
    if 'hp_drop_after_hit_plan' in e['categories']:
        return 'positive'
    assert 'hp_drop_prediction_unknown' in e['categories']
    return 'unknown'


def typed(f):
    # Require an explicit match between the field and the selected command.
    kind = 2 if f.get('decision') == 1 else 1
    return bool(f.get('predictionValid') and f.get('predictionKind') == kind
                and not f.get('sourceUnavailable') and not f.get('limited')
                and f.get('predictedHits', -1) >= 0)


def incidents(events, archives):
    rows = sorted(stream([events]), key=lambda e: e['sampleEndUtcMs'])
    index, counts = {}, defaultdict(Counter)
    ages, margins = [], []
    previous = None
    for e in rows:
        t = e['sampleEndUtcMs']
        key = t, e['hpBefore'], e['hpAfter']
        assert key not in index and key[1] > key[2]
        index[key] = e
        s = e.get('matchingHpSample') or {}
        y = label(e)
        cats = e['categories']
        groups = ['all', 'day' + str(datetime.fromtimestamp(t/1000, timezone.utc).day)]
        if previous is None or t - previous >= 5000:
            groups.append('burst')
        if previous is not None and t - previous < 1000:
            groups.append('cluster')
        previous = t
        if 'prediction_sample_over_250ms_old' not in cats:
            groups.append('no_age_warning')
        if s:
            ages.append(s['ageBeforeDumpMs'])
            if ages[-1] <= 250:
                groups.append('fresh')
            if not s['hasIntent']:
                groups.append('no_input')
            if s['limited']:
                groups.append('limited_match')
            if typed(s):
                groups.append('typed')
            if y == 'zero' and 0 <= s['minMargin'] < 100:
                margins.append(s['minMargin'])
        else:
            groups.append('no_match')
        if key[1]-key[2] >= 50:
            groups.append('large')
        if 'planner_input_limited' in cats:
            groups.append('limited_window')
        if 'selected_plan_predicted_hit' in cats:
            groups.append('decision5_in_window')
        for k in groups:
            counts[k][y] += 1

    pairs = {gap: Counter() for gap in (125, 250, 500)}
    complete, paired_all, at_reference = set(), Counter(), Counter()
    for d in stream(archives):
        frames = d['frames']
        if not frames:
            continue
        key = frames[-1]['utcMs'], d['hpBefore'], d['hpAfter']
        if key not in index or key in complete:
            continue
        e = index[key]
        complete.add(key)
        old_hp = [r for r in frames if r['hp'] == key[1]]
        if not old_hp:
            assert not e.get('matchingHpSample')
            continue
        ref = old_hp[-1]
        s = e['matchingHpSample']
        assert all(ref[k] == s[k] for k in ('utcMs', 'predictedHits', 'decision'))
        if not typed(ref):
            continue
        current = int(ref['predictedHits'] > 0)
        assert label(e) == ('positive' if current else 'zero')
        seq = [current]
        for gap, matrix in pairs.items():
            at = ref['utcMs'] - gap
            match = min(frames, key=lambda f: abs(f['utcMs'] - at))
            if (abs(match['utcMs'] - at) > 60 or match['hp'] != key[1]
                    or not typed(match)):
                continue
            earlier = int(match['predictedHits'] > 0)
            matrix[f'{earlier}{current}'] += 1
            seq.append(earlier)
        if len(seq) == 1 + len(pairs):
            paired_all[''.join(map(str, seq))] += 1
            # Final lag in the loop is 500 ms. Test against the actual sample
            # separation so a forecast beyond the comparison window stays separate.
            assert gap == 500 and abs(ref['utcMs'] - match['utcMs'] - gap) <= 60
            if seq[-1] == 1:
                delay = match['firstHitMs']
                assert 0 <= delay < 1e8
                before = delay <= ref['utcMs'] - match['utcMs']
                at_reference[('zero' if current == 0 else 'positive')
                             + ('_by_ref' if before else '_later')] += 1
    assert complete == set(index), (len(complete), len(index))
    return dict(counts=counts, matched_archives=len(complete),
                age_ms=[quantile(ages, p) for p in (.5, .9)],
                margin_n=len(margins), margin_median=quantile(margins, .5),
                below_tenth=sum(x < .1 for x in margins),
                pairs=pairs, common=paired_all, forecast_time=at_reference)


def timing(v):
    return dict(n=len(v), p50=quantile(v,.5), p95=quantile(v,.95),
                p99=quantile(v,.99), peak=max(v),
                over_frame=sum(x > 1000/60 for x in v),
                over_16_7=sum(x > 16.7 for x in v))


def session(path):
    stamps, samples, ticks, flagged = [], defaultdict(list), [], Counter()
    trials = Counter()
    for d in stream([path]):
        stamps.append(d['utcMs'])
        tt = d['timing']
        ms = (tt['solveEndNs']-tt['solveBeginNs'])/1e6
        shots = d['shotCount']
        trials[d['dodgeTrialV1']] += 1
        samples['all'].append(ms)
        samples['0' if shots == 0 else '1-99' if shots<100 else
                '100-399' if shots<400 else '400+'].append(ms)
        if shots:
            samples['nonempty'].append(ms)
        capped = d['shotDrops']['capRemaining'] > 0
        flagged['limited'] += d['limited']
        flagged['primary_cap'] += capped
        flagged['limited_and_cap'] += capped and d['limited']
        flagged['only_other_limits'] += not capped and d['limited']
        flagged['enemy_cap'] += d['shotDrops']['enemyCap'] > 0
        flagged['overflow'] += d['tickLogOverflow']
        cols = {k:i for i,k in enumerate(d['tickDiagColumns'])}
        for row in d['tickDiag']:
            ticks.append(row[cols['solveMs']])
            for k in ('budgetLimited','stale'):
                flagged[k] += row[cols[k]] > 0
    assert len(set(stamps)) == len(stamps)
    return dict(duration_ms=max(stamps)-min(stamps), flags=flagged,
                trials=trials, snapshots={k:timing(v) for k,v in samples.items()},
                updates=timing(ticks))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--events', required=True)
    p.add_argument('--windows', nargs='+', required=True)
    p.add_argument('--session', required=True)
    a = p.parse_args()
    stats = dict(incidents=incidents(a.events, a.windows), session=session(a.session))
    Path('aggregates.json').write_text(json.dumps(stats, indent=2) + '\n')
