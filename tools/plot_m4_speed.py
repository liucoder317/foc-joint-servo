#!/usr/bin/env python3
"""Speed-loop step/ramp/regen CSV analyzer and strict validator for M4.3 Stage C."""

from __future__ import annotations

import argparse
import csv
import math
import pathlib
import sys

FLAG_TIMING_VALID = 1 << 0
FLAG_MOE_ENABLED = 1 << 1
FLAG_FAULT_ANY = 1 << 2
FLAG_PI_SAT = 1 << 3
FLAG_SPEED_MODE = 1 << 4
FLAG_REGEN_CLAMP = 1 << 5
FLAG_GAP = 1 << 6
FLAG_STEP_APPLIED = 1 << 7

PWM_TS_S = 50e-6
TIM1_HZ = 170e6
VALID_SPEED_DECIMS = {20, 40, 80, 200}
U32_MASK = 0xFFFFFFFF


def load_csv(path: pathlib.Path) -> list[dict[str, float | int]]:
    rows: list[dict[str, float | int]] = []
    with path.open("r", encoding="utf-8", errors="replace", newline="") as f:
        reader = csv.DictReader(f)
        required = {"seq", "id_ref", "id_meas", "iq_meas", "vd_req", "vd_eff", "vbus", "timing_ticks", "flags"}
        if reader.fieldnames is None or not required.issubset(set(reader.fieldnames)):
            raise ValueError(f"Missing required CSV columns in {path}")
        for raw in reader:
            rows.append(
                {
                    "seq": int(raw["seq"]),
                    "speed_ref_rpm": float(raw["id_ref"]),
                    "speed_meas_rpm": float(raw["id_meas"]),
                    "iq_meas_a": float(raw["iq_meas"]),
                    "iq_req_a": float(raw["vd_req"]),
                    "iq_eff_a": float(raw["vd_eff"]),
                    "vbus_v": float(raw["vbus"]),
                    "timing_ticks": int(raw["timing_ticks"]),
                    "flags": int(raw["flags"]),
                }
            )
    if len(rows) < 2:
        raise ValueError(f"CSV has fewer than 2 rows: {len(rows)}")
    return rows


def settled_tail_ms(
    rows: list[dict[str, float | int]], d_seqs: list[int], idx0: int, target: float, tol: float
) -> float:
    """Measure the final uninterrupted in-band interval, not a count of samples."""
    start = len(rows)
    for i in range(len(rows) - 1, idx0 - 1, -1):
        if not all(abs(rows[i][key] - target) <= tol for key in ("speed_ref_rpm", "speed_meas_rpm")):
            break
        start = i
    # d_seqs[i] spans samples i and i+1, including through a uint32 seq wrap.
    return sum(d_seqs[start:]) * PWM_TS_S * 1e3


def analyze(
    rows: list[dict[str, float | int]],
    expected_frames: int,
    expected_decim: int | None,
    target_rpm_arg: float | None,
    require_step: bool,
    vbus_max_limit: float,
    overshoot_max_pct: float,
    timing_max_ticks: int,
    settle_tol_pct: float = 5.0,
    settle_tol_rpm: float = 10.0,
    settle_hold_ms: float = 20.0,
) -> tuple[dict[str, float | int | bool], list[str]]:
    errors: list[str] = []
    if expected_frames > 0 and len(rows) != expected_frames:
        errors.append(f"frame count mismatch: expected {expected_frames}, got {len(rows)}")

    for i, row in enumerate(rows):
        invalid = [key for key, value in row.items() if not math.isfinite(value)]
        if invalid:
            errors.append(f"non-finite data at frame {i}: {', '.join(invalid)}")
            break
    if not all(math.isfinite(x) and x >= 0.0 for x in (
        vbus_max_limit, overshoot_max_pct, settle_tol_pct, settle_tol_rpm, settle_hold_ms
    )):
        errors.append("limits, tolerances and hold time must be finite and nonnegative")
    if target_rpm_arg is not None and not math.isfinite(target_rpm_arg):
        errors.append("--target-rpm must be finite")

    d_seqs = [((int(rows[i]["seq"]) - int(rows[i - 1]["seq"])) & U32_MASK) for i in range(1, len(rows))]
    min_dseq = min(d_seqs)
    max_dseq = max(d_seqs)
    total_ticks = sum(d_seqs)

    if min_dseq == 0 or max_dseq > 0x7FFFFFFF:
        errors.append(f"non-monotonic or invalid seq delta detected: [{min_dseq}, {max_dseq}]")
    if min_dseq != max_dseq:
        errors.append(f"non-uniform seq stride detected: [{min_dseq}, {max_dseq}]")
    elif min_dseq not in VALID_SPEED_DECIMS:
        errors.append(f"illegal speed-mode decim stride: {min_dseq} not in {sorted(VALID_SPEED_DECIMS)}")
    if expected_decim is not None and (min_dseq != expected_decim or max_dseq != expected_decim):
        errors.append(f"seq delta mismatch: expected {expected_decim}, got [{min_dseq}, {max_dseq}]")

    fault_frames = sum(1 for r in rows if (int(r["flags"]) & FLAG_FAULT_ANY) != 0)
    gap_frames = sum(1 for r in rows if (int(r["flags"]) & FLAG_GAP) != 0)
    speed_mode_frames = sum(1 for r in rows if (int(r["flags"]) & FLAG_SPEED_MODE) != 0)
    moe_frames = sum(1 for r in rows if (int(r["flags"]) & FLAG_MOE_ENABLED) != 0)
    regen_frames = sum(1 for r in rows if (int(r["flags"]) & FLAG_REGEN_CLAMP) != 0)
    step_indices = [i for i, r in enumerate(rows) if (int(r["flags"]) & FLAG_STEP_APPLIED) != 0]

    valid_vbus = [float(r["vbus_v"]) for r in rows if math.isfinite(float(r["vbus_v"]))]
    vbus_peak = max(valid_vbus) if valid_vbus else float("nan")
    valid_ticks = [
        int(r["timing_ticks"]) for r in rows
        if int(r["flags"]) & FLAG_TIMING_VALID and int(r["timing_ticks"]) > 0
    ]
    timing_invalid_frames = len(rows) - len(valid_ticks)
    peak_ticks = max(valid_ticks) if valid_ticks else 0
    peak_us = (peak_ticks / TIM1_HZ) * 1e6

    if speed_mode_frames != len(rows):
        errors.append(f"not all frames tagged FLAG_SPEED_MODE ({speed_mode_frames}/{len(rows)})")
    if moe_frames == 0:
        errors.append("no active MOE_ENABLED frames in capture (motor never enabled)")
    if fault_frames > 0:
        errors.append(f"fault flag present in {fault_frames} frame(s)")
    if gap_frames > 0:
        errors.append(f"GAP flag present in {gap_frames} frame(s)")
    if not valid_ticks or timing_invalid_frames > 0:
        errors.append(f"invalid/overrun timing in {timing_invalid_frames}/{len(rows)} frame(s)")
    if not math.isfinite(vbus_peak) or vbus_peak >= vbus_max_limit:
        errors.append(f"vbus_peak={vbus_peak:.3f} V exceeds limit < {vbus_max_limit:.2f} V")
    if peak_ticks > timing_max_ticks:
        errors.append(f"timing peak {peak_ticks} ticks ({peak_us:.2f} us) > {timing_max_ticks} ticks")

    overshoot_pct = float("nan")
    settled_ms = float("nan")
    need_step_check = require_step or (target_rpm_arg is not None) or bool(step_indices)
    if need_step_check:
        if len(step_indices) != 1:
            errors.append(f"expected exactly 1 STEP_APPLIED event frame, got {len(step_indices)}")
        else:
            idx0 = step_indices[0]
            if not all(int(r["flags"]) & FLAG_MOE_ENABLED for r in rows[idx0:]):
                errors.append("MOE_ENABLED interrupted at or after STEP_APPLIED")
            base_rpm = float(rows[max(0, idx0 - 1)]["speed_ref_rpm"])
            if target_rpm_arg is None:
                errors.append("step overshoot verification requires explicit --target-rpm")
            else:
                target_rpm = float(target_rpm_arg)
                delta_rpm = target_rpm - base_rpm
                tol = max(abs(delta_rpm) * (settle_tol_pct / 100.0), settle_tol_rpm)
                if not math.isfinite(delta_rpm) or not math.isfinite(tol):
                    errors.append("non-finite step delta or settling tolerance")
                elif abs(delta_rpm) <= 1.0:
                    errors.append(f"step delta too small: base={base_rpm:.2f} -> target={target_rpm:.2f} rpm")
                else:
                    post = [float(r["speed_meas_rpm"]) for r in rows[idx0:]]
                    peak_err = (max(post) - target_rpm) if delta_rpm > 0.0 else (target_rpm - min(post))
                    overshoot_pct = max(0.0, (peak_err / abs(delta_rpm)) * 100.0)
                    if not math.isfinite(overshoot_pct) or overshoot_pct > overshoot_max_pct:
                        errors.append(f"overshoot={overshoot_pct:.2f}% > {overshoot_max_pct:.2f}%")

                    settled_ms = settled_tail_ms(rows, d_seqs, idx0, target_rpm, tol)
                    for key in ("speed_ref_rpm", "speed_meas_rpm"):
                        if not abs(rows[-1][key] - target_rpm) <= tol:
                            errors.append(f"{key} ended outside {target_rpm:.2f} +/- {tol:.2f} rpm")
                    if settled_ms < settle_hold_ms:
                        errors.append(f"settled for {settled_ms:.3f} ms < {settle_hold_ms:.3f} ms")

    summary = {
        "frames": len(rows),
        "duration_ms": total_ticks * PWM_TS_S * 1e3,
        "min_dseq": min_dseq,
        "max_dseq": max_dseq,
        "vbus_peak_v": vbus_peak,
        "peak_ticks": peak_ticks,
        "peak_us": peak_us,
        "moe_frames": moe_frames,
        "regen_frames": regen_frames,
        "gap_frames": gap_frames,
        "fault_frames": fault_frames,
        "step_frame": step_indices[0] if step_indices else -1,
        "overshoot_pct": overshoot_pct,
        "settled_ms": settled_ms,
        "passed": len(errors) == 0,
    }
    return summary, errors


def maybe_plot(rows: list[dict[str, float | int]], out_svg: pathlib.Path) -> None:
    import matplotlib.pyplot as plt

    t_ms: list[float] = [0.0]
    acc_ticks = 0
    for i in range(1, len(rows)):
        acc_ticks += (int(rows[i]["seq"]) - int(rows[i - 1]["seq"])) & U32_MASK
        t_ms.append(acc_ticks * PWM_TS_S * 1e3)
    fig, axes = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True)

    axes[0].plot(t_ms, [float(r["speed_ref_rpm"]) for r in rows], label="speed_ramp_rpm", lw=1.6)
    axes[0].plot(t_ms, [float(r["speed_meas_rpm"]) for r in rows], label="enc_speed_rpm", lw=1.4)
    axes[0].set_ylabel("Speed (rpm)")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(loc="best")

    axes[1].plot(t_ms, [float(r["iq_req_a"]) for r in rows], label="iq_req (PI)", lw=1.2, ls="--")
    axes[1].plot(t_ms, [float(r["iq_eff_a"]) for r in rows], label="iq_applied", lw=1.5)
    axes[1].plot(t_ms, [float(r["iq_meas_a"]) for r in rows], label="iq_meas", lw=1.2)
    axes[1].set_ylabel("Iq (A)")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc="best")

    axes[2].plot(t_ms, [float(r["vbus_v"]) for r in rows], label="vbus_win_max (V)", color="tab:red", lw=1.5)
    axes[2].axhline(29.0, color="black", ls="--", lw=1.0, label="29.0 V guard")
    axes[2].set_ylabel("Vbus (V)")
    axes[2].set_xlabel("Time (ms)")
    axes[2].grid(True, alpha=0.3)
    axes[2].legend(loc="best")

    fig.tight_layout()
    out_svg.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_svg)
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description="Analyze M4.3 speed-loop scope CSV.")
    parser.add_argument("--csv", required=True, type=pathlib.Path)
    parser.add_argument("--out", type=pathlib.Path, default=None, help="Optional output SVG/PNG path")
    parser.add_argument("--expected-frames", type=int, default=256, help="Expected frame count (default 256)")
    parser.add_argument("--decim", type=int, default=None, help="Expected decimation stride")
    parser.add_argument("--target-rpm", type=float, default=None, help="Explicit step target speed (rpm)")
    parser.add_argument("--require-step", action="store_true", help="Require unique STEP_APPLIED event")
    parser.add_argument("--vbus-max", type=float, default=29.0)
    parser.add_argument("--overshoot-max", type=float, default=10.0)
    parser.add_argument("--timing-max-ticks", type=int, default=2380)
    parser.add_argument("--settle-tol-pct", type=float, default=5.0, help="Tolerance as %% of the step size")
    parser.add_argument("--settle-tol-rpm", type=float, default=10.0, help="Minimum tolerance in rpm")
    parser.add_argument("--settle-hold-ms", type=float, default=20.0, help="Minimum final in-band duration in ms")
    parser.add_argument("--strict", action="store_true")
    args = parser.parse_args()

    try:
        rows = load_csv(args.csv)
    except (OSError, TypeError, ValueError, csv.Error) as exc:
        print(f"[FAIL] invalid CSV: {exc}", file=sys.stderr)
        return 1
    summary, errors = analyze(
        rows,
        args.expected_frames,
        args.decim,
        args.target_rpm,
        args.require_step,
        args.vbus_max,
        args.overshoot_max,
        args.timing_max_ticks,
        args.settle_tol_pct,
        args.settle_tol_rpm,
        args.settle_hold_ms,
    )
    print(
        f"[M4_SPEED] frames={summary['frames']} dur={summary['duration_ms']:.1f} ms "
        f"dseq=[{summary['min_dseq']},{summary['max_dseq']}] "
        f"vbus_peak={summary['vbus_peak_v']:.3f} V timing_peak={summary['peak_ticks']} ticks "
        f"({summary['peak_us']:.2f} us) regen={summary['regen_frames']} gap={summary['gap_frames']} "
        f"fault={summary['fault_frames']} step_idx={summary['step_frame']} "
        f"overshoot={summary['overshoot_pct']:.2f}% settled={summary['settled_ms']:.3f} ms"
    )

    if args.out is not None:
        maybe_plot(rows, args.out)
        print(f"[PLOT] saved {args.out}")

    if errors:
        for e in errors:
            print(f"[FAIL] {e}", file=sys.stderr)
        return 1 if args.strict else 0
    print("[M4_SPEED] PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
