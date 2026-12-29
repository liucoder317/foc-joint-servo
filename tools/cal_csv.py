"""Strict reader for servo calibration exports. All analyses require NumPy."""

import csv
import json
import hashlib
import math
from dataclasses import dataclass
from html import escape
from pathlib import Path

import numpy as np


COLUMNS = 'bin,count,iq_mean_a,iq_std_a,vq_mean_v,speed_mean_rs,vbus_mean_v,id_mean_a,flags'.split(',')
META = ('run_id map_kind zero_counts zero_mech_abz dir_sign speed_rad_s cycles fit_limit_counts '
        'iq_limit_a deadtime_v ff_enabled sample_ticks finish_reason valid_samples fault_mask flags_summary').split()


PI_STATS = ('pi_pp_a', 'pi_rms_a')


def require(ok, message):
    if not ok:
        raise ValueError(message)


@dataclass
class Run:
    meta: dict
    count: np.ndarray
    iq: np.ndarray
    std: np.ndarray
    vq: np.ndarray
    speed: np.ndarray
    bus: np.ndarray
    id_a: np.ndarray

    @property
    def zero(self):
        # The multi-turn origin and the relative single-turn count are sampled together.
        return (self.meta['zero_counts'] - self.meta['zero_mech_abz']) % 4096

    def average(self, field):
        used = self.count > 0
        return float(np.average(field[used], weights=self.count[used]))

    def check_unique(self, seen):
        # Ignore file layout, identifiers and operator-editable metadata. Normalize NaN and signed zero.
        values = np.stack((self.count, self.iq, self.std, self.vq, self.speed, self.bus, self.id_a)).astype('<f8')
        values[np.isnan(values)] = np.nan
        values[values == 0] = 0.0
        fingerprint = hashlib.sha256(values.tobytes()).digest()
        uid = self.meta['run_id']
        require(uid not in seen, 'duplicate run_id')
        require(fingerprint not in seen, 'duplicate observations')
        seen.update((uid, fingerprint))


def read_run(path):
    lines = Path(path).read_text(encoding='utf-8-sig').splitlines()
    require(len(lines) == 261, f'{path}: incomplete or concatenated export')
    meta = {}
    for line in lines[:4]:
        require(line.startswith('# '), 'missing metadata')
        for entry in line[2:].split(','):
            key, value = entry.split('=')
            require((key in META or key in PI_STATS) and key not in meta, f'bad metadata key {key}')
            meta[key] = float(value) if key in PI_STATS + ('speed_rad_s', 'deadtime_v', 'iq_limit_a') else int(value)
    require(set(meta) in (set(META), set(META).union(PI_STATS)), 'missing metadata key')
    require(all(meta.get(k, 0) >= 0 for k in PI_STATS), 'negative PI ripple')
    require(all(math.isfinite(v) for v in meta.values()), 'nonfinite metadata')
    require(0 <= meta['zero_mech_abz'] < 4096 and -(2**63) <= meta['zero_counts'] < 2**63 and
            0 <= meta['run_id'] < 2**32 and meta['ff_enabled'] in (0, 1) and
            0 < meta['iq_limit_a'] <= 2 and meta['deadtime_v'] >= 0, 'invalid configuration')
    require(not any(meta[k] for k in ('flags_summary', 'fault_mask', 'finish_reason')), 'flagged or aborted run')
    rows = csv.reader(lines[4:])
    require(next(rows) == COLUMNS, 'unexpected column schema')
    data = []
    for i, row in enumerate(rows):
        require(len(row) == 9 and int(row[0]) == i and int(row[8]) == 0, f'invalid bin or flags at {i}')
        n = int(row[1])
        require(0 <= n <= 90000, f'invalid count at {i}')
        data.append([n, *(float(x) for x in row[2:8])])
    a = np.asarray(data)
    require(a.shape == (256, 7), 'truncated bin data')
    r = Run(meta, *a.T)
    require(0 < r.count.sum() == meta['valid_samples'] == meta['sample_ticks'], 'sample count mismatch')
    used = r.count > 0
    require(np.isnan(a[~used, 1:]).all(), 'empty bin must contain only NaN')
    require(np.isfinite(a[used][:, [1, 3, 4, 5, 6]]).all(), 'nonfinite mean')
    require(np.isnan(r.std[r.count == 1]).all(), 'singleton must have undefined standard deviation')
    std = r.std[r.count >= 2]
    require(np.isfinite(std).all() and np.all(std >= 0), 'invalid standard deviation')
    require(np.all((r.bus[used] >= 18) & (r.bus[used] <= 32)), 'invalid bus')
    require(np.all(np.abs(r.iq[used]) < 0.98 * meta['iq_limit_a']), 'current limit reached')
    return r


def full_run(r, cycles, samples, ff=0):
    m = r.meta
    require(m['map_kind'] == 0 and m['cycles'] == cycles and m['fit_limit_counts'] == 0 and
            m['ff_enabled'] == ff and r.count.min() >= samples, 'wrong full-turn acquisition')
    require(m['dir_sign'] in (-1, 1) and m['dir_sign'] * m['speed_rad_s'] > 0 and
            np.all(r.speed[r.count > 0] * m['dir_sign'] > 0), 'direction mismatch')
    require(abs(r.average(r.speed) / m['speed_rad_s'] - 1) <= 0.15, 'speed outside steady window')


def write_results(result, svg, title, xlabel, ylabel, traces):
    """Print machine-readable results and optionally save a standalone vector plot."""
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    if not svg:
        return
    xs = np.concatenate([x for _, x, _ in traces])
    ys = np.concatenate([y for _, _, y in traces])
    xmin, xmax = xs.min(), xs.max()
    ymax, ymin = ys.max(), ys.min()
    pad = max((ymax - ymin) * 0.08, 1e-8)
    ymax, ymin = ymax + pad, ymin - pad
    require(xmin < xmax, 'empty horizontal range')
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1024 566">',
             '<rect width="1024" height="566" fill="#f8fafc"/>',
             '<g font-family="Arial,sans-serif" font-size="14" fill="#23354a">',
             f'<text x="34" y="42" font-size="23" font-weight="bold">{escape(title)}</text>',
             f'<text x="92" y="109">{escape(ylabel)}</text>',
             f'<text x="533" y="545" text-anchor="middle">{escape(xlabel)}</text>']
    for i in range(6):
        x, y = 92 + 176*i, 480 - 71*i
        parts += [f'<path d="M92 {y}H972 M{x} 125V480" stroke="#dbe4ed"/>',
                  f'<text x="84" y="{y+5}" text-anchor="end">{ymin+(ymax-ymin)*i/5:.4g}</text>',
                  f'<text x="{x}" y="506" text-anchor="middle">{xmin+(xmax-xmin)*i/5:.4g}</text>']
    for i, (name, xs, ys) in enumerate(traces):
        color = ['#1262a3', '#db6422', '#008477', '#8339a5'][i % 4]
        points = ' '.join(f'{x:.2f},{y:.2f}' for x, y in zip(
            92 + 880*(xs-xmin)/(xmax-xmin), 480 - 355*(ys-ymin)/(ymax-ymin)))
        parts += [f'<text x="{92+i*220}" y="76" fill="{color}">{escape(name)}</text>',
                  f'<polyline points="{points}" stroke="{color}" stroke-width="2" fill="none"/>']
    with Path(svg).open('x', encoding='utf-8') as f:
        f.write('\n'.join(parts + ['</g></svg>']))
