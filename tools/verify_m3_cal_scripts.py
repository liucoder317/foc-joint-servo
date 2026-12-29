"""Offline positive and negative calibration fixtures, with the exact firmware CSV schema."""

import csv
import json
import subprocess
import sys
import tempfile
from pathlib import Path
from xml.etree import ElementTree

import numpy as np

import m3_cal as cal
from cal_csv import COLUMNS, META, read_run, require


KT = 0.042
THETA = (np.arange(256) + 0.5) * np.pi / 128


def emit(path, uid, speed, iq, *, cycles=0, dt=0.22, vq=0.1, id_a=0, ticks=2000,
         swing_mode=False, ff=0, measured=None, offset=617, flag=0, bins=None, pi=None,
         origin=None, finish_reason=0, fault_mask=0, valid_samples=None):
    if origin is None:
        origin = -100000 + uid
    direction = 0 if swing_mode else int(np.sign(speed))
    valid = ticks if valid_samples is None else valid_samples
    values = (uid, int(swing_mode), origin, (origin-offset) % 4096, direction, speed, cycles,
              796 if swing_mode else 0, 1.95 if swing_mode else 1.0, dt, ff, ticks,
              finish_reason, valid, fault_mask, flag)
    counts = np.full(256, ticks//256)
    counts[:ticks % 256] += 1
    if bins is not None:
        counts = bins
    require(counts.sum() == ticks, 'fixture count mismatch')
    with path.open('w', encoding='utf-8', newline='') as f:
        for k in range(0, 16, 4):
            extra = '' if pi is None or k >= 8 else (f',pi_pp_a={pi[0]}' if k == 0 else f',pi_rms_a={pi[1]}')
            f.write('# ' + ','.join(f'{key}={val}' for key, val in zip(META[k:k+4], values[k:k+4])) + extra + '\n')
        writer = csv.writer(f)
        writer.writerow(COLUMNS)
        means = (iq, vq, speed if measured is None else measured, 24, id_a)
        i, v, w, bus, d = [np.where(counts, x, np.nan) for x in means]
        std = np.where(counts >= 2, 1e-3, np.nan)
        writer.writerows(zip(range(256), counts, i, std, v, w, bus, d, np.zeros(256, dtype=int)))
    return path


def reject(fn, *args, **kwargs):
    try:
        fn(*args, **kwargs)
    except ValueError:
        return
    raise AssertionError(f'invalid fixture accepted: {fn.__name__}')


def invoke(command, *argv, expected=0):
    proc = subprocess.run([sys.executable, '-B', cal.__file__, command, *argv], capture_output=True)
    require(proc.returncode == expected, f'{command}: unexpected exit {proc.returncode}: {proc.stderr!r}')
    if expected == 2:
        require(b'error:' in proc.stderr and not proc.stdout, 'expected CLI input error without results')
        return None
    return json.loads(proc.stdout)


def cli(command, root, *argv):
    svg = root / (command + ('_compare' if '--compare' in argv else '') + '.svg')
    output = invoke(command, *argv, '--svg', svg)
    require(ElementTree.parse(svg).find('.//{*}polyline') is not None, 'empty plot')
    return output


def duplicates(paths, analyze, *args):
    originals = [path.read_bytes() for path in paths]
    raw = originals[0].decode('utf-8-sig').replace('\r\n', '\n')
    try:
        for path, data in zip(paths, [raw, raw.replace('\n', '\r\n'), '\ufeff'+raw]):
            path.write_bytes(data.encode())
        reject(analyze, *args)
        # New identifiers must not legitimize copies. Distinct data must not reuse an identifier either.
        first = raw.split(',', 1)[0]
        for path, original in zip(paths[1:], originals[1:]):
            path.write_bytes(raw.replace(first, original.decode().split(',', 1)[0]).encode())
        reject(analyze, *args)
        for path, original in zip(paths[1:], originals[1:]):
            path.write_bytes((first + ',' + original.decode().split(',', 1)[1]).encode())
        reject(analyze, *args)
    finally:
        for path, original in zip(paths, originals):
            path.write_bytes(original)


def test_bemf(root):
    paths, old = [], []
    for dt in [0.22, 0.0]:
        for rpm in [-1500, -1250, -1000, 1000, 1250, 1500]:
            w = rpm * np.pi / 30
            for rep in [-1, 0, 1]:
                uid = len(paths) + 1
                iq = np.sign(w)*(0.1+abs(rpm)/20000+0.001*rep)
                net = KT/1.5*w + (0.20-dt)*np.sign(w) + 0.01 + rep*0.001
                vq = net + 0.3171*iq + 4*w*350e-6*0.04
                counts = np.arange(2000, dtype=np.int64)*rpm*4096//60000
                bins = np.bincount((counts % 4096) >> 4, minlength=256)
                require(np.count_nonzero(bins) == 60000//abs(rpm), 'synchronous sampling geometry')
                paths.append(emit(root/f'b{uid}.csv', uid, w, iq, dt=dt, vq=vq, id_a=0.04, bins=bins))
                if dt == 0:
                    old.append((w, net))
    out = cli('bemf', root, *paths)
    for key in ['0.0', '0.22']:
        r = out[key]
        require(abs(r['kt']/KT-1) < 0.005 and r['kt_ci95'][0] < KT < r['kt_ci95'][1], 'bad BEMF fit')
    bias = np.polyfit(*np.array(old).T, 1)[0]*1.5/KT - 1
    require(bias > 0.05, 'wrong single-intercept control')
    duplicates(paths[:3], cal.analyze_bemf, paths)
    invoke('bemf', *paths[:-1], expected=2)
    reject(cal.analyze_bemf, paths[:-1])
    reject(cal.analyze_bemf, paths[:-1]+[paths[-2]])
    bad = emit(root/'flagged.csv', 45, 100, 0.1, flag=256)
    require(len(cal.analyze_bemf(paths+[bad])[0]['rejected']) == 1, 'bad run not excluded')
    print(f'[PASSED] BEMF joint fit (36 runs, Kt={out["0.0"]["kt"]:.6f}, legacy bias={bias:.3%})')


def test_swing(root):
    theta = (np.arange(128)+0.5-64)*796/64*np.pi/2048
    dirs = np.repeat([1, -1], 128)
    manifest = root/'runs.csv'
    with manifest.open('w', encoding='utf-8', newline='') as f:
        wr = csv.writer(f)
        wr.writerow(['setup', 'arm_mm', 'mass_g', 'repeat', 'csv'])
        for arm in (100, 50):
            for mass in (0, 50.1):
                for rep in (1, 2, 3):
                    amp = mass*arm*1e-6*9.788/KT*(1+0.001*(rep-2))
                    iq = (0.12 + 0.0001*rep + 0.00001*arm)*dirs + np.tile(0.08*np.sin(theta) + amp*np.sin(theta-0.02), 2)
                    path = root/f's{arm}_{mass}_{rep}.csv'
                    uid = arm * 10 + (5 if mass else 0) + rep
                    emit(path, uid, 0.5, iq, cycles=1, swing_mode=True, measured=0.5*dirs,
                         ticks=9700, origin=-100000 + arm * 10 + rep)
                    wr.writerow([f'set{arm}', arm, mass, rep, path.name])
    out = cli('swing', root, manifest)
    out_legacy = invoke('swing', manifest, '--alignment', 'legacy_relative')
    require(out['alignment'] == 'abs_linear' and out_legacy['alignment'] == 'legacy_relative', 'alignment field')
    for group, g_leg in zip(out['groups'], out_legacy['groups']):
        require(abs(group['kt']/KT-1) < 1e-4 and group['kt_ci95'][0] < KT < group['kt_ci95'][1], 'bad swing fit')
        require(abs(group['kt'] - g_leg['kt']) < 1e-12, 'zero-drift must match legacy identically')
        require(abs(group['runs'][0]['angle_rad']-0.02) < 1e-7, 'angle convention')
        require(group['runs'][0]['mech_shift_counts'] == 0 and group['runs'][0]['physical_overlap'] == 1.0, 'zero shift meta')
    files = [root/f's100_50.1_{n}.csv' for n in (1, 2, 3)]
    backup = files[0].read_bytes()
    duplicates(files, cal.analyze_swing, manifest)
    # One empty and several singleton bins, with all missing ticks redistributed.
    for missing in (5, 8):
        r = read_run(files[0])
        counts = np.full(256, 37)
        counts[:missing] = 1
        counts[0] = 0
        counts[-1] += 9700-counts.sum()
        emit(files[0], 1006, 0.5, np.nan_to_num(r.iq), cycles=1, swing_mode=True,
             measured=0.5*dirs, ticks=9700, bins=counts, origin=r.meta['zero_counts'])
        if missing == 5:
            partial, _ = cal.analyze_swing(manifest)
            coverage = next(g for g in partial['groups'] if g['arm_mm'] == 100)['runs'][0]['coverage']
            require(coverage == 123/128, '96% paired coverage')
        else:
            reject(cal.analyze_swing, manifest)
    files[0].write_bytes(backup)
    errors = dict(arm_mm=0.1, mass_g=0.01, angle_deg=0.2, current_gain_pct=0.3)
    reference = {'0.22': {'kt': KT}, '0.0': {'kt': 0.041}}
    cal.cross_check(out, reference, errors)
    require(out['meets_target'] and len(out['groups'][0]['budget_pct']) == 8, 'error budget')
    reference['0.22']['kt'] = 0.037
    cal.cross_check(out, reference, errors)
    require(not out['meets_target'], 'cross-method mismatch accepted')
    reject(cal.cross_check, out, reference, {})
    report, uncertainty = root/'reference.json', root/'errors.json'
    report.write_text(json.dumps(reference), encoding='utf-8')
    uncertainty.write_text(json.dumps(errors), encoding='utf-8')
    invoke('swing', manifest, '--bemf-report', report, expected=2)
    mismatch = invoke('swing', manifest, '--bemf-report', report, '--uncertainty', uncertainty, expected=1)
    require(not mismatch['meets_target'], 'CLI must report failed cross-check')
    manifest.write_text(manifest.read_text().replace('set50,50,0,', 'other,50,0,'))
    reject(cal.analyze_swing, manifest)
    print('[PASSED] bidirectional swing (two mounts, paired repeats, baseline isolation)')


def test_swing_alignment(root):
    """Verify absolute mechanical angle alignment across drifts, wrap-around, missing bins, and fault gates."""
    c_rel = ((np.arange(128, dtype=np.float64) + 0.5) / 64.0 - 1.0) * 796.0
    dirs = np.repeat([1.0, -1.0], 128)
    rad_per_cnt = 2.0 * np.pi / 4096.0
    grav_vert_counts = 2330.0
    uid_seq = [5000]

    def make_phys_swing(name, zero_mech, arm_mm, mass_g, *, offset=617, dt=0.22, bins=None,
                        measured=None, flag=0, finish_reason=0, fault_mask=0, valid_samples=None,
                        noise_arr=None, arm_true_mm=None):
        uid_seq[0] += 1
        abs_counts = zero_mech + c_rel
        th_abs = abs_counts * rad_per_cnt
        th_grav = (abs_counts - grav_vert_counts) * rad_per_cnt
        # Multi-order cogging (orders 4, 12, 24, 48 ~ 0.25 A p-p) + empty-arm gravity (0.202 A)
        cog = (0.040 * np.sin(4 * th_abs + 0.4) + 0.065 * np.cos(12 * th_abs - 0.7) +
               0.025 * np.sin(24 * th_abs + 1.1) + 0.015 * np.cos(48 * th_abs - 0.2))
        eff_arm = arm_mm if arm_true_mm is None else arm_true_mm
        load_amp = (mass_g * 1e-3 * 9.788 * eff_arm * 1e-3 / KT) if mass_g > 0 else 0.0
        sym = (0.202 + load_amp) * np.sin(th_grav) + cog
        coulomb = 0.131 + 0.010 * np.cos(2 * th_abs)  # angle-dependent symmetric friction cancels per-run
        iq = np.tile(sym, 2) + np.tile(coulomb, 2) * dirs
        if noise_arr is not None:
            iq = iq + noise_arr
        origin = zero_mech + offset
        path = root / f'{name}.csv'
        emit(path, uid_seq[0], 0.5, iq, cycles=1, dt=dt, swing_mode=True,
             measured=0.5 * dirs if measured is None else measured, ticks=9700,
             offset=offset, flag=flag, bins=bins, origin=origin,
             finish_reason=finish_reason, fault_mask=fault_mask, valid_samples=valid_samples)
        return path

    # 1. Zero drift: bit-for-bit agreement with legacy_relative
    b0 = read_run(make_phys_swing('al_base0', 2330, 84.5, 0.0))
    l0 = read_run(make_phys_swing('al_load0', 2330, 84.5, 20.0))
    r_abs0, _, _ = cal.fit_pair(b0, l0, 84.5, 20.0, alignment='abs_linear')
    r_leg0, _, _ = cal.fit_pair(b0, l0, 84.5, 20.0, alignment='legacy_relative')
    require(abs(r_abs0['kt'] - r_leg0['kt']) < 1e-12 and abs(r_abs0['r2'] - r_leg0['r2']) < 1e-12,
            'zero-drift abs vs legacy mismatch')
    require(abs(r_abs0['gravity_zero_mech_counts'] - grav_vert_counts) < 0.05, 'gravity vertical reference')

    # 2. Positive & negative drifts: +-2, +-5, +-10, +-12 deg (light 10g & heavy 100g)
    for shift_deg in (-12.0, -10.0, -5.0, -2.0, 2.0, 5.0, 10.0, 12.0):
        dz = int(round(shift_deg * 4096.0 / 360.0))
        z_load = (2330 + dz) % 4096
        ls = read_run(make_phys_swing(f'al_sh_{dz:+d}', z_load, 84.5, 10.0))
        ra, _, _ = cal.fit_pair(b0, ls, 84.5, 10.0, alignment='abs_linear')
        err_pct = abs(ra['kt'] / KT - 1.0) * 100.0
        require(err_pct < 0.05 and ra['r2'] >= 0.999, f'shift {shift_deg} deg failed: err={err_pct:.4f}%')
        require(ra['mech_shift_counts'] == dz, 'signed shift metadata mismatch')
        # Gravity vertical must stay anchored to physical vertical (< 0.15 deg), NOT drift with load start angle!
        require(abs(ra['gravity_zero_mech_counts'] - grav_vert_counts) < 1.5, 'gravity phase drifted with start angle')
        if abs(shift_deg) >= 10.0:
            # Verify legacy_relative actually fails on this large drift (anti-vacuity proof)
            reject(cal.fit_pair, b0, ls, 84.5, 10.0, alignment='legacy_relative')

    # 3. 0/4096 wrap-around (both directions: 4070->80 = +106 counts, 40->4010 = -126 counts)
    for tag, zb, zl, exp_dz in [('wrap_pos', 4070, 80, 106), ('wrap_neg', 40, 4010, -126)]:
        grav_vert_counts = float(zb)
        bw = read_run(make_phys_swing(f'{tag}_b', zb, 84.5, 20.0 * 0.0))
        lw = read_run(make_phys_swing(f'{tag}_l', zl, 84.5, 20.0))
        rw, _, _ = cal.fit_pair(bw, lw, 84.5, 20.0)
        require(rw['mech_shift_counts'] == exp_dz, f'{tag}: wrong wrapped dz')
        require(abs(rw['kt'] / KT - 1.0) * 100.0 < 0.05 and rw['r2'] >= 0.999, f'{tag}: bad Kt')
        delta_vert = ((rw['gravity_zero_mech_counts'] - zb + 2048.0) % 4096.0) - 2048.0
        require(abs(delta_vert) < 1.5, f'{tag}: wrapped gravity vertical drifted')
    grav_vert_counts = 2330.0

    # 4. Physical overlap boundary: < 85% rejected (+-250 counts -> 84.3%), >= 85% accepted (+228 -> 85.7%)
    for dz_bad in (250, -250):
        l_ov_bad = read_run(make_phys_swing(f'al_ovbad_{dz_bad:+d}', (2330 + dz_bad) % 4096, 84.5, 20.0))
        reject(cal.fit_pair, b0, l_ov_bad, 84.5, 20.0)
    l_ov_ok = read_run(make_phys_swing('al_ovok', (2330 + 228) % 4096, 84.5, 20.0))
    r_ov_ok, _, _ = cal.fit_pair(b0, l_ov_ok, 84.5, 20.0)
    require(r_ov_ok['physical_overlap'] >= 0.85 and abs(r_ov_ok['kt'] / KT - 1.0) < 5e-4, 'overlap boundary pass')

    # 5. Missing bins & consecutive missing bins: NO bridging across gaps, NO rescuing incomplete runs
    dz_frac = 57  # +5.0 deg (non-integer bin shift 4.583 bins)
    l_frac = read_run(make_phys_swing('al_frac_l', 2330 + dz_frac, 84.5, 20.0))
    # 5a. Single missing bin in base (bin 64): must exclude BOTH adjacent load bins (zero bridging!)
    cnt_1gap = np.full(256, 38)
    cnt_1gap[64] = 0
    cnt_1gap[0] += 9700 - cnt_1gap.sum()
    b_1gap = read_run(make_phys_swing('al_b_1gap', 2330, 84.5, 0.0, bins=cnt_1gap))
    r_1gap, _, _ = cal.fit_pair(b_1gap, l_frac, 84.5, 20.0)
    require(r_1gap['paired_bins'] == r_1gap['overlap_bins'] - 2, 'single missing base bin must not be bridged')
    # 5b. 6 consecutive missing bins in base inside overlap (base_completeness=95.3% >= 95%,
    #     but excludes 7 load bins out of 123 overlap bins -> 94.3% < 95% -> MUST REJECT)
    cnt_6con = np.full(256, 38)
    cnt_6con[60:66] = 0
    cnt_6con[0] += 9700 - cnt_6con.sum()
    b_6con = read_run(make_phys_swing('al_b_6con', 2330, 84.5, 0.0, bins=cnt_6con))
    reject(cal.fit_pair, b_6con, l_frac, 84.5, 20.0)
    # 5c. Incomplete single run (8 missing bins outside overlap in base -> base_completeness=93.75% < 95% -> REJECT)
    cnt_8out = np.full(256, 38)
    cnt_8out[:8] = 0  # outside overlap when dz = +100 (>8 bins)
    cnt_8out[-1] += 9700 - cnt_8out.sum()
    b_8out = read_run(make_phys_swing('al_b_8out', 2330, 84.5, 0.0, bins=cnt_8out))
    l_sh100 = read_run(make_phys_swing('al_l_sh100', 2330 + 100, 84.5, 20.0))
    reject(cal.fit_pair, b_8out, l_sh100, 84.5, 20.0)

    # 6-10. Electrical zero, deadtime, fault/flags, single-bin speed excursion, sample count mismatch
    reject(cal.fit_pair, b0, read_run(make_phys_swing('al_ez', 2330 + 57, 84.5, 20.0, offset=618)), 84.5, 20.0)
    reject(cal.fit_pair, b0, read_run(make_phys_swing('al_dt', 2330 + 57, 84.5, 20.0, dt=0.0)), 84.5, 20.0)
    for bad_kw in [dict(flag=64), dict(flag=4), dict(flag=8), dict(flag=1024),
                   dict(finish_reason=1), dict(fault_mask=16), dict(valid_samples=9699)]:
        reject(read_run, make_phys_swing(f'al_bad_{list(bad_kw.keys())[0]}_{list(bad_kw.values())[0]}',
                                         2330 + 57, 84.5, 20.0, **bad_kw))
    bad_sp = 0.5 * dirs
    bad_sp[50] = 0.58  # +16% single bin speed excursion
    reject(cal.fit_pair, b0, read_run(make_phys_swing('al_sp_hi', 2330 + 57, 84.5, 20.0, measured=bad_sp)), 84.5, 20.0)
    bad_sp2 = 0.5 * dirs
    bad_sp2[180] = -0.42  # -16% single bin speed excursion
    reject(cal.fit_pair, b0, read_run(make_phys_swing('al_sp_lo', 2330 + 57, 84.5, 20.0, measured=bad_sp2)), 84.5, 20.0)

    # 11. Separation of fixed systematic arm error (+0.5 mm on 84.5 mm) vs unbiased random bin noise
    l_sys = read_run(make_phys_swing('al_sys_arm', 2330 + 114, 84.5, 20.0, arm_true_mm=85.0))
    r_sys, _, _ = cal.fit_pair(b0, l_sys, 84.5, 20.0)
    expected_sys_pct = 100.0 * (84.5 / 85.0 - 1.0)  # -0.5882%
    require(abs((r_sys['kt'] / KT - 1.0) * 100.0 - expected_sys_pct) < 0.05, 'fixed systematic arm bias')
    rng = np.random.default_rng(2026)
    mc_errs = []
    for k in range(30):
        bn = read_run(make_phys_swing(f'al_mcb_{k}', 2330, 84.5, 0.0, noise_arr=rng.normal(0.0, 0.0045, 256)))
        ln = read_run(make_phys_swing(f'al_mcl_{k}', 2330 + 114, 84.5, 20.0, noise_arr=rng.normal(0.0, 0.0045, 256)))
        mc_errs.append(100.0 * (cal.fit_pair(bn, ln, 84.5, 20.0)[0]['kt'] / KT - 1.0))
    mc_sd = float(np.std(mc_errs, ddof=1))
    mc_se = mc_sd / np.sqrt(len(mc_errs))
    require(abs(float(np.mean(mc_errs))) < 3.0 * mc_se and mc_sd < 0.25, 'unbiased random repeatability')

    print('[PASSED] swing absolute mechanical angle alignment (drifts, wrap, no-bridge gaps, fault gates, sys vs rand)')


def test_cogging(root):
    target = 0.1*np.sin(48*THETA+0.33)
    base = 0.02 + target + 0.03*np.cos(62*THETA)
    a = emit(root/'plus.csv', 101, 2, base+0.16, cycles=3, ticks=9425)
    b = emit(root/'minus.csv', 102, -2, base-0.16, cycles=3, ticks=9425)
    table = root/'coeff.inc'
    out = cli('cogging', root, a, b, '--table', table)
    require(out['cal_zero_offset_counts'] == 617 and abs(out['coulomb_a']-0.16) < 1e-6, 'bad binding')
    require(np.max(np.abs(np.array(out['iq_0p1ma'])*1e-4-target)) <= 5.01e-5, 'FFT phase or amplitude')
    require('.cal_zero_offset_counts = 617' in table.read_text(), 'wrong initializer')
    invoke('cogging', a, b, '--table', table, expected=2)
    invoke('cogging', a, b, '--compare', '--table', root/'unused.inc', expected=2)
    reject(cal.analyze_cogging, a, a)
    reject(cal.analyze_cogging, a, emit(root/'wrong.csv', 103, -2, base-0.16, cycles=3, ticks=9425, offset=618))
    reject(read_run, emit(root/'sat.csv', 104, 2, 0.99))
    for col, value in [(1, '0'), (1, '1'), (2, 'NaN'), (8, '64'), (0, '1')]:
        lines = a.read_text().splitlines()
        fields = lines[5].split(',')
        fields[col] = value
        lines[5] = ','.join(fields)
        bad = root/'bad.csv'
        bad.write_text('\n'.join(lines))
        reject(read_run, bad)
    off = emit(root/'off.csv', 120, 2, 0.1, ticks=10000, pi=(0.4, 0.1), measured=2+target)
    on = emit(root/'on.csv', 121, 2, 0.1, ticks=10000, ff=1, pi=(0.2, 0.12), measured=2+0.6*target)
    metrics = cli('cogging', root, off, on, '--compare')
    feedback = metrics['pi_feedback']
    require(feedback['pp_reduction_pct'] == 50 and abs(feedback['rms_reduction_pct']+20) < 1e-6,
            'PI ripple must be independent of speed acceptance')
    require(metrics['meets_target'] and abs(metrics['pp_reduction_pct']-40) < 1e-6, 'A/B mismatch')
    require(not cal.compare_ripple(off, emit(on, 122, 2, 0.1, ticks=10000, ff=1,
                                      measured=2+0.8*target))[0]['meets_target'], 'false pass')
    require(not invoke('cogging', off, on, '--compare', expected=1)['meets_target'], 'CLI false pass')
    print('[PASSED] harmonics 1..48, binding, rejection cases and A/B ripple threshold')


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as tmp:
        for check in (test_bemf, test_swing, test_swing_alignment, test_cogging):
            check(Path(tmp))
