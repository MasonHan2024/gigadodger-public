"""Check the arithmetic in the paper without the private recordings."""
import json
from pathlib import Path

root = Path(__file__).resolve().parent
data = json.loads((root / 'aggregates.json').read_text())
inc, session = data['incidents'], data['session']
counts = inc['counts']
for k, expected in {'all': (1541, 253, 315), 'fresh': (1329, 202, 253),
                    'large': (1010, 164, 193), 'burst': (823, 103, 153),
                    'no_input': (450, 29, 124)}.items():
    row = counts[k]
    assert tuple(row[x] for x in ('zero', 'positive', 'unknown')) == expected
assert sum(counts['all'].values()) == inc['matched_archives'] == 2109
for status, n in counts['all'].items():
    assert sum(counts['day'+str(d)][status] for d in range(19,25)) == n
assert sum(counts['limited_window'].values()) == 515
assert sum(counts['limited_match'].values()) == 261
assert inc['margin_n'] == 1438 and inc['below_tenth'] == 334
assert counts['typed']['zero'] == 1465

# Four-bit sequences are ordered reference, -125, -250, -500 ms.
patterns = inc['common']
assert sum(patterns.values()) == 800
assert patterns['0000'] == 483 and patterns['1111'] == 35
assert sum(n for bits, n in patterns.items() if len(set(bits)) > 1) == 282
for col, lag, expected in [(0,0,(699,0,0,101)), (1,125,(652,37,47,64)),
                           (2,250,(620,45,79,56)), (3,500,(528,43,171,58))]:
    table = tuple(sum(n for bits, n in patterns.items() if bits[col]+bits[0] == ab)
                  for ab in ('00','01','10','11'))
    assert table == expected
    print(f'{lag:3} ms earlier: {sum(table[2:]):3} positive, {sum(table[1:3]):3} differences')
assert inc['forecast_time'] == dict(zero_by_ref=147, zero_later=24,
                                    positive_by_ref=53, positive_later=5)

s = session['snapshots']
bins = [s[k] for k in ('0', '1-99', '100-399', '400+')]
assert sum(b['n'] for b in bins) == s['all']['n'] == 31038
assert sum(b['n'] for b in bins[1:]) == s['nonempty']['n'] == 15239
assert sum(b['over_frame'] for b in bins) == s['all']['over_frame'] == 5
assert session['updates']['n'] == 105851 and session['updates']['over_frame'] == 14
flags = session['flags']
assert flags['limited_and_cap'] == flags['primary_cap'] == 464
assert flags['limited'] == 2311 and flags['overflow'] == 0
assert 28 + 960 + 473 == 1461

series = [tuple(map(float, line.split())) for line in
          (root / 'clear.dat').read_text().splitlines()[1:]]
assert len(series) == 94 and min(series, key=lambda r:r[1]) == (59, .0822)
assert (root / 'boxes.tex').read_text().count('rectangle') == 50
print('Incident, paired-window, timing and figure checks passed.')
