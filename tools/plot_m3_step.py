#!/usr/bin/env python3
"""锁轴电流环离散 RL + PI 仿真与实机 CSV 对标绘图工具（零第三方依赖）。

功能：
1. 离线仿真模式（不传 --csv）：按实板辨识 RL 参数与固件同款离散 PI + 电压圆抗饱和，
   采用精确分段解析 ZOH 递推（默认 0.5 拍波峰采→波谷更重载延迟 + 0.5 拍 ZOH = 1.0 Ts），
   生成 256 帧（前 32 帧稳态 + 后 224 帧阶跃）理想响应与 SVG 双子图。
2. 实机对标模式（传入 --csv）：解析串口 921600 导出的 256 帧 CSV
   (seq,id_ref,id_meas,iq_meas,vd_req,vd_eff,vbus,timing_ticks,flags)，
   自动对齐阶跃时刻、计算上升时间/超调/稳态误差/全段与上升段 RMSE 及 ISR 峰值耗时，并输出仿真 vs 实机叠图。
"""

from __future__ import annotations

import argparse
import csv
import html
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

INV_SQRT3 = 0.5773502691896258
BOARD_I_CMD_MAX_A = 2.2
BOARD_CURR_V_DEBUG_MAX_V = 11.1
FLAG_TIMING_VALID = 1 << 0
FLAG_MOE_ENABLED = 1 << 1
FLAG_FAULT_ANY = 1 << 2
FLAG_PI_SAT = 1 << 3


@dataclass
class TracePoint:
    seq: int
    t_ms: float
    id_ref: float
    id_val: float
    iq_val: float
    vd_req: float
    vd_eff: float
    vbus: float
    sat: bool
    moe_enabled: bool = True
    fault_any: bool = False
    timing_us: float = 0.0
    timing_valid: bool = False


def svpwm_max_voltage(vbus_v: float, d_max: float) -> float:
    if (vbus_v < 1.0) or (d_max <= 0.5) or (d_max > 1.0):
        return 0.0
    return vbus_v * INV_SQRT3 * (2.0 * d_max - 1.0)


def pi_should_freeze(v_excess: float, delta_i: float) -> bool:
    return (v_excess > 0.0 and delta_i > 0.0) or (v_excess < 0.0 and delta_i < 0.0)


def simulate_current_loop(
    id_ref_seq: Sequence[float],
    vbus_seq: Sequence[float],
    ts_s: float,
    r_ohm: float,
    l_h: float,
    kp: float,
    ki: float,
    d_max: float,
    v_debug_max: float,
    pwm_delay_ticks: float = 0.5,
) -> List[TracePoint]:
    """精确分段解析 ZOH 离散 RL 模型 + 与 firmware/foc/foc_pi.c 一致的条件积分抗饱和。

    物理时序（中心对齐 PWM）：
      - pwm_delay_ticks = 0.5 表示波峰采样计算、半拍后波谷影子寄存器重载生效，
        叠加 ZOH 自身 0.5 Ts 等效延迟后总数字延迟为 1.0 Ts（与 plot_bode.py 频域口径一致）。
      - 任意非负实数延迟 d 拆为整数拍 n_int = floor(d) 与小数拍 frac = d - n_int：
        每拍前半段 frac*Ts 沿用上一拍生效电压，后半段 (1-frac)*Ts 施加当前拍生效电压。
    """
    d_clamped = 0.0 if (not math.isfinite(pwm_delay_ticks) or pwm_delay_ticks < 0.0) else float(pwm_delay_ticks)
    n_int = int(math.floor(d_clamped))
    frac = d_clamped - n_int
    dt_pre = frac * ts_s
    dt_post = (1.0 - frac) * ts_s
    a_pre = math.exp(-r_ohm * dt_pre / l_h) if (r_ohm > 0.0 and l_h > 0.0 and dt_pre > 0.0) else 1.0
    a_post = math.exp(-r_ohm * dt_post / l_h) if (r_ohm > 0.0 and l_h > 0.0 and dt_post > 0.0) else 1.0

    integ_d = 0.0
    i_d = 0.0
    v_hist: List[float] = [0.0] * (n_int + 2)
    trace: List[TracePoint] = []

    v_dbg_clamped = 0.0 if (not math.isfinite(v_debug_max) or v_debug_max < 0.0) else min(v_debug_max, BOARD_CURR_V_DEBUG_MAX_V)

    for k, (raw_ref, vbus) in enumerate(zip(id_ref_seq, vbus_seq)):
        id_ref = 0.0 if not math.isfinite(raw_ref) else max(-BOARD_I_CMD_MAX_A, min(BOARD_I_CMD_MAX_A, raw_ref))
        v_mod_max = svpwm_max_voltage(vbus, d_max)
        v_lim = min(v_dbg_clamped, v_mod_max)

        if v_lim <= 0.0:
            # 与 firmware/foc/foc_pi.c 对齐：v_lim <= 0 返回 valid=false、输出全 0 且不改积分
            vd_req = 0.0
            vd_eff = 0.0
            sat = False
        else:
            err_d = id_ref - i_d
            p_d = kp * err_d
            delta_id = ki * err_d * ts_s
            integ_next = integ_d + delta_id
            vd_req = p_d + integ_next

            vd_eff = vd_req
            sat = False
            if abs(vd_req) > v_lim:
                vd_eff = math.copysign(v_lim, vd_req)
                sat = True

            if not pi_should_freeze(vd_req - vd_eff, delta_id):
                integ_d = integ_next

        trace.append(
            TracePoint(
                seq=k,
                t_ms=k * ts_s * 1000.0,
                id_ref=id_ref,
                id_val=i_d,
                iq_val=0.0,
                vd_req=vd_req,
                vd_eff=vd_eff,
                vbus=vbus,
                sat=sat,
            )
        )

        v_hist.append(vd_eff)
        v_curr = v_hist[-(1 + n_int)]
        v_prev = v_hist[-(2 + n_int)]

        if dt_pre > 0.0:
            if r_ohm > 0.0:
                i_d = a_pre * i_d + (1.0 - a_pre) * (v_prev / r_ohm)
            else:
                i_d += (v_prev / l_h) * dt_pre

        if dt_post > 0.0:
            if r_ohm > 0.0:
                i_d = a_post * i_d + (1.0 - a_post) * (v_curr / r_ohm)
            else:
                i_d += (v_curr / l_h) * dt_post

    return trace


def load_bench_csv(path: Path, ts_s: float, tim_clk_hz: float) -> List[TracePoint]:
    rows: List[TracePoint] = []
    with path.open("r", encoding="utf-8-sig", newline="") as fp:
        reader = csv.DictReader(fp)
        for idx, row in enumerate(reader):
            flags = int(row["flags"])
            ticks = int(row["timing_ticks"])
            rows.append(
                TracePoint(
                    seq=int(row["seq"]),
                    t_ms=idx * ts_s * 1000.0,
                    id_ref=float(row["id_ref"]),
                    id_val=float(row["id_meas"]),
                    iq_val=float(row["iq_meas"]),
                    vd_req=float(row["vd_req"]),
                    vd_eff=float(row["vd_eff"]),
                    vbus=float(row["vbus"]),
                    sat=bool(flags & FLAG_PI_SAT),
                    moe_enabled=bool(flags & FLAG_MOE_ENABLED),
                    fault_any=bool(flags & FLAG_FAULT_ANY),
                    timing_us=(ticks * 1e6 / tim_clk_hz) if (flags & FLAG_TIMING_VALID) else 0.0,
                    timing_valid=bool(flags & FLAG_TIMING_VALID),
                )
            )
    if not rows:
        raise ValueError(f"CSV 无有效数据行: {path}")
    return rows


def check_bench_quality(bench: Sequence[TracePoint]) -> List[str]:
    warnings: List[str] = []
    fault_frames = sum(1 for pt in bench if pt.fault_any)
    moe_off_frames = sum(1 for pt in bench if not pt.moe_enabled)
    timing_invalid_frames = sum(1 for pt in bench if not pt.timing_valid)
    seq_gaps = sum(1 for i in range(1, len(bench)) if bench[i].seq != (bench[i - 1].seq + 1))

    if fault_frames > 0:
        warnings.append(f"fault_frames={fault_frames}")
    if moe_off_frames > 0:
        warnings.append(f"moe_off_frames={moe_off_frames}")
    if timing_invalid_frames > 0:
        warnings.append(f"timing_invalid_frames={timing_invalid_frames}")
    if seq_gaps > 0:
        warnings.append(f"seq_gaps={seq_gaps}")
    return warnings


def detect_step_index(trace: Sequence[TracePoint]) -> int:
    if len(trace) < 2:
        return 0
    base = trace[0].id_ref
    for idx, pt in enumerate(trace):
        if abs(pt.id_ref - base) > 1e-3:
            return idx
    return 0


def compute_step_metrics(trace: Sequence[TracePoint], step_idx: int) -> dict:
    post = trace[step_idx:]
    if not post:
        return {}
    y0 = trace[max(0, step_idx - 1)].id_val
    target = post[-1].id_ref
    delta = target - y0
    sign = 1.0 if delta >= 0.0 else -1.0
    amp = abs(delta)

    t10: Optional[float] = None
    t90: Optional[float] = None
    peak_err = 0.0
    for pt in post:
        prog = (pt.id_val - y0) * sign
        if amp > 1e-6:
            if t10 is None and prog >= 0.1 * amp:
                t10 = pt.t_ms
            if t90 is None and prog >= 0.9 * amp:
                t90 = pt.t_ms
            if prog > peak_err:
                peak_err = prog

    rise_ms = (t90 - t10) if (t10 is not None and t90 is not None) else float("nan")
    overshoot_pct = max(0.0, (peak_err - amp) / amp * 100.0) if amp > 1e-6 else 0.0

    tail_n = min(32, len(post))
    ss_mean = sum(pt.id_val for pt in post[-tail_n:]) / tail_n
    ss_err = target - ss_mean
    sat_frames = sum(1 for pt in trace if pt.sat)
    valid_timings = [pt.timing_us for pt in trace if pt.timing_valid]
    max_timing_us: Optional[float] = max(valid_timings) if valid_timings else None

    return {
        "step_idx": step_idx,
        "target_a": target,
        "rise_ms": rise_ms,
        "overshoot_pct": overshoot_pct,
        "ss_mean_a": ss_mean,
        "ss_err_a": ss_err,
        "sat_frames": sat_frames,
        "max_vd_req": max(abs(pt.vd_req) for pt in trace),
        "max_vd_eff": max(abs(pt.vd_eff) for pt in trace),
        "max_timing_us": max_timing_us,
    }


def _bounds(values: Sequence[float], pad_ratio: float = 0.12, min_span: float = 0.2) -> Tuple[float, float]:
    lo = min(values)
    hi = max(values)
    if (hi - lo) < min_span:
        mid = 0.5 * (lo + hi)
        lo = mid - 0.5 * min_span
        hi = mid + 0.5 * min_span
    pad = (hi - lo) * pad_ratio
    return lo - pad, hi + pad


def _polyline(pts: Sequence[Tuple[float, float]], stroke: str, width: float, dash: str = "") -> str:
    coord = " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
    dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
    return f'<polyline fill="none" stroke="{stroke}" stroke-width="{width}"{dash_attr} points="{coord}"/>'


def render_svg(
    sim: Sequence[TracePoint],
    bench: Optional[Sequence[TracePoint]],
    title: str,
    subtitle: str,
    footer: str,
) -> str:
    w, h = 1100, 680
    left, right = 78, 1060
    plot_w = right - left
    t_max = max(sim[-1].t_ms, bench[-1].t_ms if bench else 0.0, 0.1)

    def map_x(t_ms: float) -> float:
        return left + (t_ms / t_max) * plot_w

    # Top panel: Current (A)
    y1_top, y1_bot = 86, 336
    curr_vals = [p.id_ref for p in sim] + [p.id_val for p in sim]
    if bench:
        curr_vals += [p.id_val for p in bench]
    c_lo, c_hi = _bounds(curr_vals, pad_ratio=0.14, min_span=0.5)

    def map_y1(v: float) -> float:
        return y1_bot - ((v - c_lo) / (c_hi - c_lo)) * (y1_bot - y1_top)

    # Bottom panel: Voltage (V)
    y2_top, y2_bot = 386, 606
    volt_vals = [p.vd_req for p in sim] + [p.vd_eff for p in sim]
    if bench:
        volt_vals += [p.vd_req for p in bench] + [p.vd_eff for p in bench]
    v_lo, v_hi = _bounds(volt_vals, pad_ratio=0.14, min_span=0.4)

    def map_y2(v: float) -> float:
        return y2_bot - ((v - v_lo) / (v_hi - v_lo)) * (y2_bot - y2_top)

    elems: List[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        f'<rect width="{w}" height="{h}" fill="#F8FAFC"/>',
        '<style>'
        'text{font-family:Segoe UI,Microsoft YaHei,sans-serif;fill:#0F172A}'
        '.muted{fill:#475569;font-size:12px}'
        '.axis{font-size:11px;fill:#64748B}'
        '.panel{font-size:13px;font-weight:600;fill:#1E293B}'
        '</style>',
        f'<text x="32" y="34" font-size="19" font-weight="700">{html.escape(title)}</text>',
        f'<text x="32" y="56" class="muted">{html.escape(subtitle)}</text>',
    ]

    # Panel backgrounds & gridlines
    for y_top, y_bot, lo, hi, label in (
        (y1_top, y1_bot, c_lo, c_hi, "Current Id (A)"),
        (y2_top, y2_bot, v_lo, v_hi, "Voltage Vd (V) & Saturation"),
    ):
        elems.append(
            f'<rect x="{left}" y="{y_top}" width="{plot_w}" height="{y_bot - y_top}" '
            'fill="#FFFFFF" stroke="#CBD5E1" stroke-width="1"/>'
        )
        elems.append(f'<text x="{left}" y="{y_top - 8}" class="panel">{html.escape(label)}</text>')
        for i in range(5):
            frac = i / 4.0
            yv = lo + frac * (hi - lo)
            yp = y_bot - frac * (y_bot - y_top)
            elems.append(f'<line x1="{left}" y1="{yp:.1f}" x2="{right}" y2="{yp:.1f}" stroke="#E2E8F0" stroke-width="1"/>')
            elems.append(f'<text x="{left - 8}" y="{yp + 4:.1f}" text-anchor="end" class="axis">{yv:.2f}</text>')
        for i in range(7):
            tv = t_max * i / 6.0
            xp = map_x(tv)
            elems.append(f'<line x1="{xp:.1f}" y1="{y_top}" x2="{xp:.1f}" y2="{y_bot}" stroke="#F1F5F9" stroke-width="1"/>')
            if y_top == y2_top:
                elems.append(f'<text x="{xp:.1f}" y="{y_bot + 18}" text-anchor="middle" class="axis">{tv:.1f} ms</text>')

    # Highlight SAT intervals on bottom panel
    sat_src = bench if bench is not None else sim
    dt_px = plot_w / max(1, len(sat_src) - 1)
    for pt in sat_src:
        if pt.sat:
            xp = map_x(pt.t_ms)
            elems.append(
                f'<rect x="{xp:.1f}" y="{y2_top}" width="{max(2.0, dt_px):.1f}" '
                f'height="{y2_bot - y2_top}" fill="#FED7AA" opacity="0.45"/>'
            )

    # Plot top panel series
    elems.append(_polyline([(map_x(p.t_ms), map_y1(p.id_ref)) for p in sim], "#64748B", 1.6, "6,4"))
    elems.append(_polyline([(map_x(p.t_ms), map_y1(p.id_val)) for p in sim], "#2563EB", 2.2))
    if bench:
        elems.append(_polyline([(map_x(p.t_ms), map_y1(p.id_val)) for p in bench], "#EA580C", 2.0))

    # Plot bottom panel series
    elems.append(_polyline([(map_x(p.t_ms), map_y2(p.vd_req)) for p in sim], "#93C5FD", 1.5, "5,4"))
    elems.append(_polyline([(map_x(p.t_ms), map_y2(p.vd_eff)) for p in sim], "#2563EB", 2.0))
    if bench:
        elems.append(_polyline([(map_x(p.t_ms), map_y2(p.vd_req)) for p in bench], "#FDBA74", 1.5, "5,4"))
        elems.append(_polyline([(map_x(p.t_ms), map_y2(p.vd_eff)) for p in bench], "#EA580C", 2.0))

    # Legends
    legend_y1 = y1_top + 18
    elems.append(f'<line x1="780" y1="{legend_y1}" x2="804" y2="{legend_y1}" stroke="#64748B" stroke-width="1.8" stroke-dasharray="6,4"/>')
    elems.append(f'<text x="810" y="{legend_y1 + 4}" class="axis">id_ref</text>')
    elems.append(f'<line x1="865" y1="{legend_y1}" x2="889" y2="{legend_y1}" stroke="#2563EB" stroke-width="2.2"/>')
    elems.append(f'<text x="895" y="{legend_y1 + 4}" class="axis">id_sim</text>')
    if bench:
        elems.append(f'<line x1="955" y1="{legend_y1}" x2="979" y2="{legend_y1}" stroke="#EA580C" stroke-width="2.2"/>')
        elems.append(f'<text x="985" y="{legend_y1 + 4}" class="axis">id_bench</text>')

    legend_y2 = y2_top + 18
    elems.append(f'<line x1="720" y1="{legend_y2}" x2="744" y2="{legend_y2}" stroke="#2563EB" stroke-width="2.0"/>')
    elems.append(f'<text x="750" y="{legend_y2 + 4}" class="axis">vd_eff (sim)</text>')
    if bench:
        elems.append(f'<line x1="840" y1="{legend_y2}" x2="864" y2="{legend_y2}" stroke="#EA580C" stroke-width="2.0"/>')
        elems.append(f'<text x="870" y="{legend_y2 + 4}" class="axis">vd_eff (bench)</text>')
    elems.append(f'<rect x="965" y="{legend_y2 - 6}" width="14" height="10" fill="#FED7AA" stroke="#FB923C"/>')
    elems.append(f'<text x="985" y="{legend_y2 + 4}" class="axis">SAT</text>')

    elems.append(f'<text x="32" y="658" class="muted">{html.escape(footer)}</text>')
    elems.append("</svg>")
    svg_text = "\n".join(elems)
    ET.fromstring(svg_text)
    return svg_text


def main() -> int:
    parser = argparse.ArgumentParser(description="锁轴电流环离散仿真与实机 CSV 对标工具")
    parser.add_argument("--csv", type=Path, default=None, help="实机串口导出的 256 帧 CSV 路径")
    parser.add_argument("--out", type=Path, default=Path("tests/build/m3_step_compare.svg"), help="输出 SVG 路径")
    parser.add_argument("--frames", type=int, default=256, help="离线仿真总帧数（默认 256）")
    parser.add_argument("--pre-frames", type=int, default=32, help="离线仿真前导稳态帧数（默认 32）")
    parser.add_argument("--step-id", type=float, default=1.0, help="离线仿真阶跃目标 Id (A)")
    parser.add_argument("--vbus", type=float, default=24.0, help="离线仿真母线电压 (V)")
    parser.add_argument("--ts-us", type=float, default=50.0, help="控制周期 (us，默认 50)")
    parser.add_argument("--r-ohm", type=float, default=0.317, help="实板辨识等效相电阻 (Ohm，默认 0.317)")
    parser.add_argument("--l-uh", type=float, default=350.0, help="实板辨识等效相电感 (uH，默认 350.0)")
    parser.add_argument("--kp", type=float, default=1.15, help="电流环 Kp (V/A，默认 1.15)")
    parser.add_argument("--ki", type=float, default=996.0, help="电流环 Ki (V/(A*s)，默认 996.0)")
    parser.add_argument("--d-max", type=float, default=0.90, help="SVPWM 占空比上限 (默认 0.90)")
    parser.add_argument("--v-debug-max", type=float, default=2.0, help="独立调试电压上限 (V)")
    parser.add_argument(
        "--pwm-delay",
        type=float,
        default=0.5,
        help="除 ZOH(0.5 Ts) 外的采样至影子更新纯延迟拍数（波峰采->波谷更默认 0.5，总延迟 1.0 Ts）",
    )
    parser.add_argument("--strict", action="store_true", help="实机 CSV 存在故障/断波/丢帧时返回非零退出码")
    args = parser.parse_args()

    ts_s = args.ts_us * 1e-6
    l_h = args.l_uh * 1e-6

    bench: Optional[List[TracePoint]] = None
    if args.csv is not None:
        bench = load_bench_csv(args.csv, ts_s=ts_s, tim_clk_hz=170e6)
        id_ref_seq = [pt.id_ref for pt in bench]
        vbus_seq = [pt.vbus for pt in bench]
    else:
        id_ref_seq = [0.0 if k < args.pre_frames else args.step_id for k in range(args.frames)]
        vbus_seq = [args.vbus] * args.frames

    sim = simulate_current_loop(
        id_ref_seq=id_ref_seq,
        vbus_seq=vbus_seq,
        ts_s=ts_s,
        r_ohm=args.r_ohm,
        l_h=l_h,
        kp=args.kp,
        ki=args.ki,
        d_max=args.d_max,
        v_debug_max=args.v_debug_max,
        pwm_delay_ticks=args.pwm_delay,
    )

    step_idx = detect_step_index(bench if bench is not None else sim)
    sim_m = compute_step_metrics(sim, step_idx)

    print(
        f"[SIM] target={sim_m['target_a']:+.2f} A | rise(10-90%)={sim_m['rise_ms']:.3f} ms | "
        f"overshoot={sim_m['overshoot_pct']:.2f}% | ss_err={sim_m['ss_err_a']:+.4f} A | "
        f"sat_frames={sim_m['sat_frames']} | max_vd_req={sim_m['max_vd_req']:.3f} V | max_vd_eff={sim_m['max_vd_eff']:.3f} V"
    )

    footer = (
        f"Model: R={args.r_ohm:.3f} Ohm, L={args.l_uh:.1f} uH, Kp={args.kp:.3f}, Ki={args.ki:.1f}, "
        f"delay={args.pwm_delay:.1f}Ts(+0.5Ts ZOH) | Sim rise={sim_m['rise_ms']:.3f} ms, OS={sim_m['overshoot_pct']:.1f}%"
    )
    exit_code = 0
    if bench is not None:
        quality_warns = check_bench_quality(bench)
        bm = compute_step_metrics(bench, step_idx)
        rmse = math.sqrt(sum((a.id_val - b.id_val) ** 2 for a, b in zip(sim, bench)) / len(bench))
        rise_end = min(len(bench), step_idx + max(1, int(round(0.002 / ts_s))))
        rise_n = max(1, rise_end - step_idx)
        rmse_rise = math.sqrt(
            sum((a.id_val - b.id_val) ** 2 for a, b in zip(sim[step_idx:rise_end], bench[step_idx:rise_end])) / rise_n
        )
        tmax_str = f"{bm['max_timing_us']:.2f} us" if bm["max_timing_us"] is not None else "N/A"
        print(
            f"[BENCH] target={bm['target_a']:+.2f} A | rise(10-90%)={bm['rise_ms']:.3f} ms | "
            f"overshoot={bm['overshoot_pct']:.2f}% | ss_err={bm['ss_err_a']:+.4f} A | "
            f"sat_frames={bm['sat_frames']} | max_timing={tmax_str} | "
            f"RMSE(all/rise2ms)={rmse:.4f}/{rmse_rise:.4f} A"
        )
        if quality_warns:
            print(f"[WARN] CSV 存在异常状态（不适合作为正常闭环验收）: {', '.join(quality_warns)}")
            if args.strict:
                exit_code = 2
        footer += f" | Bench rise={bm['rise_ms']:.3f} ms, OS={bm['overshoot_pct']:.1f}%, RMSE={rmse:.4f} A (rise {rmse_rise:.4f} A), Tmax={tmax_str}"
        title = "Locked-Axis Current Loop: Discrete Model vs Bench"
        subtitle = f"CSV: {args.csv.name} ({len(bench)} frames @ {1.0 / ts_s / 1000.0:.1f} kHz)"
    else:
        title = "Locked-Axis Current Loop: Discrete RL + PI Simulation"
        subtitle = f"Offline preview ({len(sim)} frames @ {1.0 / ts_s / 1000.0:.1f} kHz, step={args.step_id:+.2f} A, V_debug_max={args.v_debug_max:.2f} V)"

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(render_svg(sim, bench, title, subtitle, footer), encoding="utf-8")
    print(f"[OUT] {args.out}")
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
