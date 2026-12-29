"""Fit back-EMF, swing torque or cogging from firmware CSV exports. Print JSON to stdout."""

import argparse
import csv
import json
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

from cal_csv import PI_STATS, full_run, read_run, require, write_results


def fit_bemf(runs):
    points = []
    slots = Counter()
    for run in runs:
        m = run.meta
        rpm = m['speed_rad_s'] * 30 / np.pi
        target = round(rpm / 250) * 250
        require(abs(target) in (1000, 1250, 1500) and abs(target - rpm) < 1 and
                m['sample_ticks'] == 2000, 'unexpected speed or duration')
        slots[target] += 1
        w, iq, vq, id_a = map(run.average, (run.speed, run.iq, run.vq, run.id_a))
        net = vq - 0.3171 * iq - 4 * w * 350e-6 * id_a
        points.append((w, net, abs(iq)))
    require(len(slots) == 6 and set(slots.values()) == {3}, 'need three independent runs per signed speed')
    w, y, current = np.array(sorted(points)).T
    design = np.column_stack((w, np.sign(w), np.ones_like(w)))
    beta, _, rank, _ = np.linalg.lstsq(design, y, rcond=None)
    ke, d, b = beta
    require(rank == 3 and ke > 0, 'nonphysical or rank-deficient fit')
    residual = y - design @ beta
    sse = residual @ residual
    df = len(w) - 3
    # Two-sided Student t(15), 97.5th percentile, fixed 18-run design.
    margin = 2.13144955 * np.sqrt(sse / df * np.linalg.inv(design.T @ design)[0, 0])
    slopes = [np.polyfit(w[k], y[k], 1)[0] for k in (w > 0, w < 0)]
    require(min(slopes) > 0, 'nonpositive directional slope')
    corr = (np.corrcoef(residual, current)[0, 1]
            if np.std(residual) > 1e-12 and np.std(current) > 1e-12 else None)
    r2 = 1 - sse / np.sum((y-y.mean())**2)
    require(r2 >= 0.99, 'linearity below 0.99')
    result = dict(ke=ke, kt=1.5*ke, kt_ci95=[1.5*(ke-margin), 1.5*(ke+margin)], df=df,
                  direction_v=d, bias_v=b, forward_ke=slopes[0], reverse_ke=slopes[1],
                  ke_difference=slopes[0]-slopes[1], residual_iq_correlation=corr,
                  residual_v=residual.tolist(), r2=r2)
    return result, w, y


def analyze_bemf(paths):
    groups = {0.0: [], 0.22: []}
    seen = set()
    rejected = []
    for path in paths:
        try:
            run = read_run(path)
            full_run(run, 0, 0)
        except ValueError as error:
            rejected.append(f'{Path(path).name}: {error}')
            continue
        run.check_unique(seen)
        dt = run.meta['deadtime_v']
        key = min(groups, key=lambda k: abs(k - dt))
        require(abs(dt-key) < 1e-5, 'unknown deadtime setting')
        groups[key].append(run)
    out, traces = {}, []
    for dt, runs in groups.items():
        result, w, y = fit_bemf(runs)
        out[str(dt)] = result
        for sign in (-1, 1):
            mask = w * sign > 0
            traces.append((f'{dt:.2f} V  {sign:+d}', w[mask], y[mask]))
    out['deadtime_ke_delta_pct'] = 100*(out['0.22']['ke']/out['0.0']['ke'] - 1)
    out['rejected'] = rejected
    return out, traces


SWING_BINS = 128
SWING_FIT_LIMIT_COUNTS = 796
SWING_CPR = 4096
SWING_MIN_PHYSICAL_OVERLAP = 0.85
SWING_MIN_COVERAGE = 0.95


def _circular_delta_counts(load_mech_abz, base_mech_abz):
    """Shortest signed mechanical count shift from base to load on the 4096-CPR circle."""
    return ((int(load_mech_abz) - int(base_mech_abz) + SWING_CPR // 2) % SWING_CPR) - SWING_CPR // 2


def check_swing(run):
    m = run.meta
    require(m['map_kind'] == 1 and m['dir_sign'] == 0 and not m['ff_enabled'] and
            m['fit_limit_counts'] == SWING_FIT_LIMIT_COUNTS and m['cycles'] == 1 and
            abs(m['speed_rad_s']-0.5) < 1e-5,
            'expected one bidirectional swing at 0.5 rad/s')
    expected = np.repeat([0.5, -0.5], SWING_BINS)
    used = run.count > 0
    require(np.all(np.abs(run.speed[used] / expected[used] - 1) <= 0.15), 'speed outside steady window')


def fit_pair(base, load, arm, mass, *, alignment='abs_linear'):
    require(alignment in ('abs_linear', 'legacy_relative'), f'unknown alignment mode: {alignment}')
    for run in (base, load):
        check_swing(run)
    require(base.zero == load.zero and base.meta['deadtime_v'] == load.meta['deadtime_v'],
            'different electrical origin or deadtime')
    base_valid = (base.count >= 3).reshape(2, SWING_BINS).all(axis=0)
    load_valid = (load.count >= 3).reshape(2, SWING_BINS).all(axis=0)
    base_completeness = float(base_valid.mean())
    load_completeness = float(load_valid.mean())
    dz_counts = _circular_delta_counts(load.meta['zero_mech_abz'], base.meta['zero_mech_abz'])
    overlap_lo = max(-float(SWING_FIT_LIMIT_COUNTS), dz_counts - float(SWING_FIT_LIMIT_COUNTS))
    overlap_hi = min(float(SWING_FIT_LIMIT_COUNTS), dz_counts + float(SWING_FIT_LIMIT_COUNTS))
    physical_overlap = max(0.0, overlap_hi - overlap_lo) / (2.0 * SWING_FIT_LIMIT_COUNTS)

    # Average forward and reverse passes within each run before alignment so symmetric friction cancels cleanly.
    yb = base.iq.reshape(2, SWING_BINS).mean(axis=0)
    yl = load.iq.reshape(2, SWING_BINS).mean(axis=0)
    c_rel = ((np.arange(SWING_BINS, dtype=np.float64) + 0.5) / 64.0 - 1.0) * SWING_FIT_LIMIT_COUNTS

    if alignment == 'legacy_relative':
        mask = base_valid & load_valid
        require(mask.mean() >= SWING_MIN_COVERAGE, 'insufficient paired coverage')
        u_fit = c_rel[mask]
        y = (yl - yb)[mask]
        overlap_bins = SWING_BINS
        paired_bins = int(mask.sum())
        overlap_coverage = float(mask.mean())
    else:
        require(base_completeness >= SWING_MIN_COVERAGE and load_completeness >= SWING_MIN_COVERAGE,
                'insufficient single-run sampling completeness')
        require(physical_overlap >= SWING_MIN_PHYSICAL_OVERLAP, 'insufficient angular overlap')
        bin_width = (2.0 * SWING_FIT_LIMIT_COUNTS) / SWING_BINS
        u_load = c_rel + dz_counts
        frac_idx = (u_load - c_rel[0]) / bin_width
        tol = 1e-9
        in_overlap = (frac_idx >= -tol) & (frac_idx <= (SWING_BINS - 1) + tol)
        overlap_bins = int(in_overlap.sum())
        require(overlap_bins > 0, 'insufficient angular overlap')

        # Strictly local linear interpolation on immediately adjacent valid base bins:
        # zero extrapolation beyond [c_rel[0], c_rel[-1]] and zero bridging across missing bins.
        u_list, y_list = [], []
        for i in np.flatnonzero(in_overlap):
            if not load_valid[i]:
                continue
            fi = float(frac_idx[i])
            nearest = int(round(fi))
            if abs(fi - nearest) <= tol:
                if 0 <= nearest < SWING_BINS and base_valid[nearest]:
                    u_list.append(float(u_load[i]))
                    y_list.append(float(yl[i] - yb[nearest]))
            else:
                j0 = int(np.floor(fi))
                j1 = j0 + 1
                if 0 <= j0 and j1 < SWING_BINS and base_valid[j0] and base_valid[j1]:
                    t = fi - j0
                    yb_interp = (1.0 - t) * float(yb[j0]) + t * float(yb[j1])
                    u_list.append(float(u_load[i]))
                    y_list.append(float(yl[i] - yb_interp))
        paired_bins = len(u_list)
        overlap_coverage = paired_bins / overlap_bins
        require(overlap_coverage >= SWING_MIN_COVERAGE, 'insufficient paired coverage in overlap')
        u_fit = np.asarray(u_list, dtype=np.float64)
        y = np.asarray(y_list, dtype=np.float64)

    # Fit in base's unwrapped mechanical frame so load start-angle drift does not shift gravity phase.
    x = u_fit * (np.pi / (SWING_CPR / 2))
    design = np.column_stack((np.sin(x), np.cos(x), np.ones_like(x)))
    beta = np.linalg.lstsq(design, y, rcond=None)[0]
    a, b, c = beta
    amplitude = float(np.hypot(a, b))
    ss = float(np.sum((y - y.mean()) ** 2))
    require(amplitude > 1e-8 and ss > 0, 'empty torque signal')
    r2 = 1.0 - float(np.sum((y - design @ beta) ** 2)) / ss
    require(r2 >= 0.99, 'linearity below 0.99')
    kt = mass * 1e-3 * 9.788 * arm * 1e-3 / amplitude
    angle_rad = float(np.arctan2(-b, a))
    gravity_zero_mech_counts = float((base.meta['zero_mech_abz'] + angle_rad * (SWING_CPR / (2.0 * np.pi))) % SWING_CPR)
    return dict(
        kt=float(kt),
        amplitude_a=amplitude,
        angle_rad=angle_rad,
        gravity_zero_mech_counts=gravity_zero_mech_counts,
        bias_a=float(c),
        coverage=float(overlap_coverage),
        overlap_coverage=float(overlap_coverage),
        physical_overlap=float(physical_overlap),
        base_completeness=base_completeness,
        load_completeness=load_completeness,
        paired_bins=paired_bins,
        overlap_bins=overlap_bins,
        mech_shift_counts=int(dz_counts),
        mech_shift_deg=float(dz_counts * 360.0 / SWING_CPR),
        alignment=alignment,
        r2=float(r2),
    ), np.degrees(x), y


def analyze_swing(manifest, fixed_pins=False, *, alignment='abs_linear'):
    require(alignment in ('abs_linear', 'legacy_relative'), f'unknown alignment mode: {alignment}')
    groups = defaultdict(dict)
    seen = set()
    with Path(manifest).open(encoding='utf-8-sig', newline='') as f:
        reader = csv.DictReader(f)
        require(reader.fieldnames == ['setup', 'arm_mm', 'mass_g', 'repeat', 'csv'], 'wrong manifest header')
        for row in reader:
            require(None not in row and None not in row.values(), 'incomplete or extra manifest fields')
            setup = row['setup'].strip()
            arm, mass = float(row['arm_mm']), float(row['mass_g'])
            rep = int(row['repeat'])
            require(setup and 0 < arm <= 200 and 0 <= mass <= 150 and rep in (1, 2, 3), 'invalid manifest')
            key = (setup, 0 if fixed_pins and not mass else arm, mass)
            path = Path(manifest).parent / row['csv']
            require(rep not in groups[key], 'duplicate repetition')
            run = read_run(path)
            run.check_unique(seen)
            groups[key][rep] = run
    out, traces = [], []
    for (setup, arm, mass), runs in sorted(groups.items()):
        require(len(runs) == 3, 'need three independent repeats per load and baseline')
        if mass == 0:
            continue
        baseline = groups.get((setup, 0 if fixed_pins else arm, 0))
        require(baseline and len(baseline) == 3, 'missing matching empty-arm baseline')
        fits = []
        for i in range(1, 4):
            result, x, y = fit_pair(baseline[i], runs[i], arm, mass, alignment=alignment)
            fits.append(result)
            if i == 1:
                traces.append((f'{arm:g} mm / {mass:g} g', x, y))
        kt = np.array([r['kt'] for r in fits])
        mean, sd = kt.mean(), kt.std(ddof=1)
        delta = 4.30265273 * sd / np.sqrt(3)  # Student t, df = 2
        out.append(dict(setup=setup, arm_mm=arm, mass_g=mass, runs=fits, kt=mean,
                        repeat_std=sd, kt_ci95=[mean-delta, mean+delta]))
    require(out, 'missing loaded group')
    arms = sorted({r['arm_mm'] for r in out})
    means = [np.mean([r['kt'] for r in out if r['arm_mm'] == arm]) for arm in arms]
    estimates = dict(groups=out, alignment=alignment, gravity_m_s2=9.788,
                     gravity_delta_pct=100*(9.80665/9.788-1),
                     between_arm_pct=100*np.ptp(means)/np.mean(means) if len(means) >= 2 else None)
    return estimates, traces


def cross_check(results, bemf, uncertainty):
    """Use measured uncertainties, in physical units. Do not assume independent systematic terms."""
    required = ('arm_mm', 'mass_g', 'angle_deg', 'current_gain_pct')
    require(all(k in uncertainty and np.isfinite(uncertainty[k]) and uncertainty[k] >= 0
                for k in required), 'need nonnegative arm_mm, mass_g, angle_deg, current_gain_pct')
    require(results['between_arm_pct'] is not None, 'cross-check needs both arms')
    reference = bemf['0.22']['kt']
    control = bemf['0.0']['kt']
    require(np.isfinite(reference) and np.isfinite(control) and min(reference, control) > 0,
            'missing or invalid BEMF estimate')
    differences = []
    for row in results['groups']:
        delta = 100 * (row['kt']/reference - 1)
        differences.append(abs(delta))
        row['bemf_delta_pct'] = delta
        # A constant zero error is absorbed by the sine/cosine fit. Report the
        # transverse vector displacement bound separately, never as a measured bias.
        row['budget_pct'] = dict(
            gravity=results['gravity_delta_pct'],
            arm=100 * uncertainty['arm_mm'] / row['arm_mm'],
            mass=100 * uncertainty['mass_g'] / row['mass_g'],
            angle_vector_bound=100 * np.radians(uncertainty['angle_deg']),
            current_gain=uncertainty['current_gain_pct'],
            deadtime_contrast=100 * abs(reference/control-1),
            arm_contrast=results['between_arm_pct'],
            repeat_ci95=50 * (row['kt_ci95'][1]-row['kt_ci95'][0]) / row['kt'])
    results['bemf_reference_kt'] = reference
    results['worst_delta_pct'] = max(differences)
    results['meets_target'] = bool(max(differences) <= 5)


ANGLE_DEG = (np.arange(256) + 0.5) * 360 / 256


def analyze_cogging(positive, negative):
    fwd, rev = read_run(positive), read_run(negative)
    for run, target in ((fwd, 2), (rev, -2)):
        full_run(run, 3, 5)
        require(abs(run.meta['speed_rad_s'] - target) < 1e-5, 'need +2 and -2 rad/s')
    require(fwd.zero == rev.zero and fwd.meta['deadtime_v'] == rev.meta['deadtime_v'],
            'zero offset or deadtime changed')
    cog = (fwd.iq + rev.iq) / 2
    friction = (fwd.iq - rev.iq) / 2
    coulomb = friction.mean()
    require(0 <= coulomb <= 0.35, 'friction outside allowed range')
    spectrum = np.fft.rfft(cog)
    spectrum[0] = 0
    spectrum[49:] = 0
    smooth = np.fft.irfft(spectrum, n=256)
    quant = np.rint(smooth * 10000)
    require(np.max(np.abs(quant)) <= 32767, 'table overflow')
    result = dict(cal_zero_offset_counts=fwd.zero, coulomb_a=coulomb, dc_a=cog.mean(),
                  iq_0p1ma=quant.astype(int).tolist(), max_ff_a=np.abs(quant).max()/10000+coulomb,
                  residual_rms_a=np.sqrt(np.mean((cog-cog.mean()-smooth)**2)))
    return result, [('Raw, DC removed', ANGLE_DEG, cog-cog.mean()), ('Orders 1..48', ANGLE_DEG, smooth)]


def compare_ripple(off, on):
    before, after = read_run(off), read_run(on)
    waves, metrics = [], []
    for ff, run in enumerate((before, after)):
        full_run(run, 0, 5, ff)
        require(run.meta['sample_ticks'] == 10000 and abs(abs(run.meta['speed_rad_s'])-2) < 0.01,
                'A/B requires 10 s at 2 rad/s')
        wave = run.speed - run.speed.mean()
        waves.append(('Enabled' if ff else 'Disabled', ANGLE_DEG, wave))
        metrics.append(np.array([np.ptp(wave), np.sqrt(np.mean(wave**2))]))
    require(before.zero == after.zero and all(before.meta[k] == after.meta[k] for k in
            ('speed_rad_s', 'dir_sign', 'deadtime_v', 'iq_limit_a')), 'A/B configuration mismatch')
    require(np.all(metrics[0] > 0), 'no baseline ripple')
    pp, rms = 100*(1 - metrics[1] / metrics[0])
    # Auxiliary 1 kHz feedback ripple. Legacy exports lack these measurements.
    feedback = None
    if all('pi_pp_a' in r.meta for r in (before, after)):
        pre, post = ([r.meta[key] for key in PI_STATS] for r in (before, after))
        drops = [100*(1 - y/x) if x > 0 else None for x, y in zip(pre, post)]
        feedback = dict(off_pp_rms_a=pre, on_pp_rms_a=post,
                        pp_reduction_pct=drops[0], rms_reduction_pct=drops[1])
    return dict(pi_feedback=feedback, pp_reduction_pct=pp, rms_reduction_pct=rms, meets_target=bool(min(pp, rms) >= 30),
                off_pp_rms_rad_s=metrics[0].tolist(), on_pp_rms_rad_s=metrics[1].tolist()), waves


def initializer(result):
    values = result['iq_0p1ma']
    rows = ['        ' + ', '.join(map(str, values[i:i+16])) + ',' for i in range(0, 256, 16)]
    return '\n'.join(['const FocCoggingTable_t g_foc_cogging_table = {', '    .iq_0p1ma = {',
                      *rows, '    },', f"    .cal_zero_offset_counts = {result['cal_zero_offset_counts']},",
                      f"    .coulomb_a = {result['coulomb_a']:.9e}f,", '    .valid = 1U', '};', ''])


def run_bemf(args):
    results, lines = analyze_bemf(args.csv)
    write_results(results, args.svg, 'Back-EMF by direction and deadtime',
                  'Mechanical speed (rad/s)', 'Net q voltage (V)', lines)
    return results


def run_swing(args):
    require(bool(args.bemf_report) == bool(args.uncertainty), 'supply both BEMF and uncertainty files')
    results, lines = analyze_swing(args.manifest, args.fixed_pins, alignment=args.alignment)
    if args.bemf_report:
        cross_check(results, json.loads(args.bemf_report.read_text(encoding='utf-8-sig')),
                    json.loads(args.uncertainty.read_text(encoding='utf-8-sig')))
    write_results(results, args.svg, 'Loaded minus empty arm | repeat 1',
                  'Mechanical angle (deg)', 'Mean current difference (A)', lines)
    return results


def run_cogging(args):
    if args.compare:
        results, lines = compare_ripple(args.first, args.second)
        write_results(results, args.svg, 'Periodic speed ripple', 'Mechanical angle (deg)',
                      'Speed deviation (rad/s)', lines)
    else:
        results, lines = analyze_cogging(args.first, args.second)
        if args.table:
            with args.table.open('x', encoding='utf-8') as f:
                f.write(initializer(results))
        write_results(results, args.svg, 'Cogging compensation', 'Mechanical angle (deg)',
                      'Current (A)', lines)
    return results


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True)

    def command(name, handler, summary):
        sub = commands.add_parser(name, help=summary, description=summary)
        sub.add_argument('--svg', type=Path, help='write plot to a new SVG file')
        sub.set_defaults(run=handler, parser=sub)
        return sub

    bemf = command('bemf', run_bemf, 'Joint back-EMF fit across two deadtime settings.')
    bemf.add_argument('csv', nargs='+', type=Path, help='36 independent SPEED exports')

    swing = command('swing', run_swing, 'Loaded minus empty-arm torque fit, one setup per mounting.')
    swing.add_argument('manifest', type=Path, help='setup,arm_mm,mass_g,repeat,csv (paths relative to manifest)')
    swing.add_argument('--fixed-pins', action='store_true', help='both pins stayed mounted; share baseline')
    swing.add_argument('--alignment', choices=('abs_linear', 'legacy_relative'), default='abs_linear',
                       help='angle alignment mode (default: abs_linear by zero_mech_abz)')
    swing.add_argument('--bemf-report', type=Path, help='JSON from the bemf command; requires --uncertainty')
    swing.add_argument('--uncertainty', type=Path,
                       help='JSON with arm_mm, mass_g, angle_deg, current_gain_pct tolerances')

    cog = command('cogging', run_cogging, 'Fit a 256-bin cogging table or compare speed ripple.')
    cog.add_argument('first', type=Path, help='positive scan or SPEED baseline')
    cog.add_argument('second', type=Path, help='negative scan or SPEED with feedforward')
    mode = cog.add_mutually_exclusive_group()
    mode.add_argument('--compare', action='store_true', help='compare baseline and enabled SPEED runs')
    mode.add_argument('--table', type=Path, help='write C initializer to a new file')

    args = parser.parse_args(argv)
    try:
        results = args.run(args)
    except (KeyError, TypeError, ValueError, OSError) as exc:
        args.parser.error(str(exc))
    return 0 if results.get('meets_target', True) else 1


if __name__ == '__main__':
    raise SystemExit(main())
