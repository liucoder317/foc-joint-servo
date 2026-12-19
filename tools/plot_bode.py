#!/usr/bin/env python3
"""电流环片内正交锁相扫频（FRA）Bode 图分析与绘图工具（零第三方依赖）。

输入 CSV 格式（由固件 fra_cmd=2 在 MOE=0 安全态导出）：
    freq_hz,samples,ref_sin,ref_cos,meas_sin,meas_cos

输出：
  1. 逐频点闭环幅频 (dB) / 相频 (deg) 与反推开环 G_ol = T / (1 - T) 数值表；
  2. 闭环 -3 dB 带宽、谐振峰、开环 0 dB 穿越频率与相位裕度 (PM)；
  3. 叠加离散理论模型（RL + PI + PWM 延迟）的双子图 SVG Bode 图。
"""

from __future__ import annotations

import argparse
import cmath
import csv
import html
import math
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Sequence, Tuple


@dataclass
class FraPoint:
    freq_hz: float
    samples: int
    t_complex: complex
    mag_db: float
    phase_deg: float
    ol_mag_db: Optional[float]
    ol_phase_deg: Optional[float]


def unwrap_deg(phases: Sequence[float]) -> List[float]:
    if not phases:
        return []
    out = [phases[0]]
    for p in phases[1:]:
        cur = p
        while cur - out[-1] > 180.0:
            cur -= 360.0
        while cur - out[-1] < -180.0:
            cur += 360.0
        out.append(cur)
    return out


def discrete_model_closed_loop(
    freq_hz: float,
    r_ohm: float,
    l_uh: float,
    kp: float,
    ki: float,
    ts_s: float,
    pwm_delay_ticks: float,
) -> Tuple[complex, complex]:
    """计算固件同款离散电流环在频率 f 处的闭环 T(e^{jwTs}) 与开环 G_ol(e^{jwTs})。

    与 tools/plot_m3_step.py 使用完全同源的精确分段 ZOH 修正 Z 变换：
      - TIM1 中心对齐模式（RCR=0），波峰触发 ADC 采样，半拍（0.5 Ts）后波谷影子寄存器重载生效，
        叠加 ZOH 自身 0.5 Ts 等效平均延迟后总数字延迟为 1.0 Ts（50 us）。
      - 任意非负延迟 d = n_int + frac（n_int = floor(d), frac in [0, 1)）对应离散对象：
        i[k+1] = a * i[k] + ((1 - a_post) / R) * v[k - n_int] + (a_post * (1 - a_pre) / R) * v[k - n_int - 1]
    """
    w = 2.0 * math.pi * freq_hz
    z = cmath.exp(1j * w * ts_s)
    # 离散积分 PI（与 firmware/foc/foc_pi.c 对齐）: C(z) = Kp + Ki * Ts / (1 - z^-1)
    c_z = kp + (ki * ts_s) / (1.0 - 1.0 / z)
    l_h = l_uh * 1e-6
    d_clamped = 0.0 if (not math.isfinite(pwm_delay_ticks) or pwm_delay_ticks < 0.0) else float(pwm_delay_ticks)
    n_int = int(math.floor(d_clamped))
    frac = d_clamped - n_int
    if r_ohm > 0.0 and l_h > 0.0:
        a = math.exp(-(r_ohm / l_h) * ts_s)
        a_pre = math.exp(-(r_ohm / l_h) * (frac * ts_s))
        a_post = math.exp(-(r_ohm / l_h) * ((1.0 - frac) * ts_s))
        p_z = (((1.0 - a_post) + a_post * (1.0 - a_pre) / z) / r_ohm) / ((z ** n_int) * (z - a))
    else:
        dt_pre = frac * ts_s
        dt_post = (1.0 - frac) * ts_s
        p_z = ((dt_post + dt_pre / z) / l_h) / ((z ** n_int) * (z - 1.0))
    g_ol = c_z * p_z
    t_cl = g_ol / (1.0 + g_ol)
    return t_cl, g_ol


def load_fra_csv(csv_path: Path) -> List[FraPoint]:
    required_cols = ("freq_hz", "samples", "ref_sin", "ref_cos", "meas_sin", "meas_cos")
    raw_rows: List[Tuple[float, int, complex]] = []
    seen_freqs: set[float] = set()
    with csv_path.open("r", encoding="utf-8-sig", newline="") as fp:
        reader = csv.DictReader(fp)
        if not reader.fieldnames or any(col not in reader.fieldnames for col in required_cols):
            raise ValueError(f"FRA CSV 缺少必需列 {required_cols}，实际表头: {reader.fieldnames}")
        for line_no, row in enumerate(reader, start=2):
            if not row or all((v is None or not v.strip()) for v in row.values()):
                continue
            try:
                f = float(row["freq_hz"].strip())
                n_f = float(row["samples"].strip())
                n = int(n_f)
                rs = float(row["ref_sin"].strip())
                rc = float(row["ref_cos"].strip())
                ys = float(row["meas_sin"].strip())
                yc = float(row["meas_cos"].strip())
            except (ValueError, KeyError, AttributeError) as exc:
                raise ValueError(f"第 {line_no} 行格式非法: {row}") from exc

            if not all(math.isfinite(v) for v in (f, n_f, rs, rc, ys, yc)):
                raise ValueError(f"第 {line_no} 行包含 NaN/Inf")
            if f <= 0.0:
                raise ValueError(f"第 {line_no} 行频率非法: freq_hz={f}")
            if n <= 0 or float(n) != n_f:
                raise ValueError(f"第 {line_no} 行采样数非法: samples={row['samples']!r}（须为正整数）")
            freq_key = round(f, 3)
            if freq_key in seen_freqs:
                raise ValueError(f"第 {line_no} 行存在重复频点: freq_hz={f}")
            seen_freqs.add(freq_key)

            r_c = complex(rs, rc)
            y_c = complex(ys, yc)
            if abs(r_c) <= 1e-9:
                raise ValueError(f"第 {line_no} 行激励幅值过小（|ref|={abs(r_c):.3e}），无法计算传递函数")
            raw_rows.append((f, n, y_c / r_c))

    raw_rows.sort(key=lambda item: item[0])
    if len(raw_rows) < 2:
        raise ValueError(f"有效 FRA 频点不足（仅 {len(raw_rows)} 个），无法绘制 Bode 图")

    cl_raw_deg = [math.degrees(cmath.phase(t)) for _, _, t in raw_rows]
    # 低频起始点归一化到 (-180, +30] 附近避免从 +350 起跳
    if cl_raw_deg[0] > 90.0:
        cl_raw_deg[0] -= 360.0
    cl_deg = unwrap_deg(cl_raw_deg)

    ol_complex_list: List[Optional[complex]] = []
    ol_valid_phases: List[float] = []
    for _, _, t in raw_rows:
        denom = 1.0 - t
        if abs(denom) > 1e-4:
            g = t / denom
            ol_complex_list.append(g)
            ph = math.degrees(cmath.phase(g))
            if ph > 0.0:
                ph -= 360.0
            ol_valid_phases.append(ph)
        else:
            ol_complex_list.append(None)
    ol_unwrapped_valid = unwrap_deg(ol_valid_phases)
    ol_deg: List[Optional[float]] = []
    valid_pos = 0
    for g in ol_complex_list:
        if g is not None:
            ol_deg.append(ol_unwrapped_valid[valid_pos])
            valid_pos += 1
        else:
            ol_deg.append(None)

    points: List[FraPoint] = []
    for idx, (f, n, t) in enumerate(raw_rows):
        mag_db = 20.0 * math.log10(max(abs(t), 1e-9))
        g = ol_complex_list[idx]
        ol_mag_db = 20.0 * math.log10(max(abs(g), 1e-9)) if g is not None else None
        ol_ph = ol_deg[idx]
        points.append(
            FraPoint(
                freq_hz=f,
                samples=n,
                t_complex=t,
                mag_db=mag_db,
                phase_deg=cl_deg[idx],
                ol_mag_db=ol_mag_db,
                ol_phase_deg=ol_ph,
            )
        )
    return points


def interp_all_crossings_logf(
    xs: Sequence[float], ys: Sequence[float], target: float, falling_only: bool = False
) -> List[float]:
    """在所有穿过 target 的区间做对数频率线性插值，返回全部交点频率列表。"""
    crossings: List[float] = []
    for i in range(len(xs) - 1):
        y0, y1 = ys[i], ys[i + 1]
        if y0 == y1:
            continue
        is_fall = (y0 >= target) and (y1 <= target)
        is_rise = (y0 <= target) and (y1 >= target)
        if is_fall or (not falling_only and is_rise):
            frac = (target - y0) / (y1 - y0)
            logf = math.log10(xs[i]) + frac * (math.log10(xs[i + 1]) - math.log10(xs[i]))
            f_cross = 10.0 ** logf
            if not crossings or abs(f_cross - crossings[-1]) > 1e-6:
                crossings.append(f_cross)
    return crossings


def interp_crossing_logf(xs: Sequence[float], ys: Sequence[float], target: float) -> Optional[float]:
    """在单调下降穿过 target 的首个区间做对数频率线性插值。"""
    hits = interp_all_crossings_logf(xs, ys, target, falling_only=True)
    return hits[0] if hits else None


def interp_value_logf(xs: Sequence[float], ys: Sequence[float], freq_hz: float) -> Optional[float]:
    if not xs or freq_hz < xs[0] or freq_hz > xs[-1]:
        return None
    lf = math.log10(freq_hz)
    for i in range(len(xs) - 1):
        if xs[i] <= freq_hz <= xs[i + 1]:
            lf0, lf1 = math.log10(xs[i]), math.log10(xs[i + 1])
            frac = (lf - lf0) / (lf1 - lf0) if lf1 > lf0 else 0.0
            return ys[i] + frac * (ys[i + 1] - ys[i])
    return None


def render_bode_svg(
    points: Sequence[FraPoint],
    model_freqs: Sequence[float],
    model_mag_db: Sequence[float],
    model_phase_deg: Sequence[float],
    bw_hz: Optional[float],
    fc_ol_hz: Optional[float],
    pm_deg: Optional[float],
    out_path: Path,
) -> None:
    width, height = 840, 620
    ml, mr, mt, mb, gap = 78, 36, 62, 54, 44
    pw = width - ml - mr
    ph = (height - mt - mb - gap) / 2.0

    f_min = min(points[0].freq_hz, 40.0)
    f_max = max(points[-1].freq_hz, 2000.0)
    lf_min, lf_max = math.log10(f_min), math.log10(f_max)

    mag_min, mag_max = -18.0, 6.0
    ph_min, ph_max = -180.0, 15.0

    def sx(f: float) -> float:
        return ml + (math.log10(f) - lf_min) / (lf_max - lf_min) * pw

    def sy_mag(db: float) -> float:
        clamped = max(mag_min, min(mag_max, db))
        return mt + (mag_max - clamped) / (mag_max - mag_min) * ph

    def sy_ph(deg: float) -> float:
        clamped = max(ph_min, min(ph_max, deg))
        top2 = mt + ph + gap
        return top2 + (ph_max - clamped) / (ph_max - ph_min) * ph

    bw_txt = f"{bw_hz:.1f} Hz" if bw_hz is not None else "N/A"
    pm_txt = f"{pm_deg:.1f} deg (@ {fc_ol_hz:.0f} Hz)" if (pm_deg is not None and fc_ol_hz is not None) else "N/A"
    title = html.escape(f"Current Loop Closed-Loop Bode Plot | -3 dB BW = {bw_txt} | Open-Loop PM = {pm_txt}")

    top2 = mt + ph + gap
    elems: List[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        f'<text x="{width/2:.1f}" y="28" text-anchor="middle" font-family="Segoe UI, sans-serif" font-size="15" font-weight="600" fill="#0f172a">{title}</text>',
        f'<text x="{width/2:.1f}" y="47" text-anchor="middle" font-family="Segoe UI, sans-serif" font-size="11.5" fill="#475569">Blue solid: Bench FRA measurement (14 pts, 50-2000 Hz) | Gray dashed: Discrete RL+PI model</text>',
        f'<rect x="{ml}" y="{mt}" width="{pw}" height="{ph}" fill="#f8fafc" stroke="#cbd5e1"/>',
        f'<rect x="{ml}" y="{top2}" width="{pw}" height="{ph}" fill="#f8fafc" stroke="#cbd5e1"/>',
    ]

    # 对数频率网格线
    for tick_f in (50, 100, 200, 500, 1000, 2000):
        if f_min <= tick_f <= f_max:
            x = sx(float(tick_f))
            elems.append(f'<line x1="{x:.1f}" y1="{mt}" x2="{x:.1f}" y2="{mt+ph}" stroke="#e2e8f0"/>')
            elems.append(f'<line x1="{x:.1f}" y1="{top2}" x2="{x:.1f}" y2="{top2+ph}" stroke="#e2e8f0"/>')
            elems.append(
                f'<text x="{x:.1f}" y="{top2+ph+18}" text-anchor="middle" font-family="Segoe UI, sans-serif" font-size="11" fill="#475569">{tick_f}</text>'
            )

    # 幅频参考线（含 0 dB 与 -3 dB 带宽线）
    for db in (-18, -12, -6, -3, 0, 3, 6):
        y = sy_mag(float(db))
        stroke = "#f59e0b" if db == -3 else ("#94a3b8" if db == 0 else "#e2e8f0")
        dash = ' stroke-dasharray="5,3"' if db in (-3, 0) else ""
        elems.append(f'<line x1="{ml}" y1="{y:.1f}" x2="{ml+pw}" y2="{y:.1f}" stroke="{stroke}"{dash}/>')
        elems.append(
            f'<text x="{ml-8}" y="{y+4:.1f}" text-anchor="end" font-family="Segoe UI, sans-serif" font-size="10.5" fill="#475569">{db}</text>'
        )

    # 相频参考线
    for deg in (-180, -135, -90, -45, 0):
        y = sy_ph(float(deg))
        stroke = "#94a3b8" if deg in (-90, -180) else "#e2e8f0"
        dash = ' stroke-dasharray="5,3"' if deg in (-90, -180) else ""
        elems.append(f'<line x1="{ml}" y1="{y:.1f}" x2="{ml+pw}" y2="{y:.1f}" stroke="{stroke}"{dash}/>')
        elems.append(
            f'<text x="{ml-8}" y="{y+4:.1f}" text-anchor="end" font-family="Segoe UI, sans-serif" font-size="10.5" fill="#475569">{deg}</text>'
        )

    # 离散理论模型虚线
    m_mag_pts = " ".join(f"{sx(f):.1f},{sy_mag(m):.1f}" for f, m in zip(model_freqs, model_mag_db))
    m_ph_pts = " ".join(f"{sx(f):.1f},{sy_ph(p):.1f}" for f, p in zip(model_freqs, model_phase_deg))
    elems.append(f'<polyline fill="none" stroke="#64748b" stroke-width="1.8" stroke-dasharray="6,4" points="{m_mag_pts}"/>')
    elems.append(f'<polyline fill="none" stroke="#64748b" stroke-width="1.8" stroke-dasharray="6,4" points="{m_ph_pts}"/>')

    # 实测折线与散点
    b_mag_pts = " ".join(f"{sx(p.freq_hz):.1f},{sy_mag(p.mag_db):.1f}" for p in points)
    b_ph_pts = " ".join(f"{sx(p.freq_hz):.1f},{sy_ph(p.phase_deg):.1f}" for p in points)
    elems.append(f'<polyline fill="none" stroke="#2563eb" stroke-width="2.4" points="{b_mag_pts}"/>')
    elems.append(f'<polyline fill="none" stroke="#dc2626" stroke-width="2.4" points="{b_ph_pts}"/>')

    for p in points:
        elems.append(
            f'<circle cx="{sx(p.freq_hz):.1f}" cy="{sy_mag(p.mag_db):.1f}" r="4" fill="#1d4ed8" stroke="#ffffff" stroke-width="1.2"/>'
        )
        elems.append(
            f'<circle cx="{sx(p.freq_hz):.1f}" cy="{sy_ph(p.phase_deg):.1f}" r="4" fill="#b91c1c" stroke="#ffffff" stroke-width="1.2"/>'
        )

    if bw_hz is not None and f_min <= bw_hz <= f_max:
        xbw = sx(bw_hz)
        ybw = sy_mag(-3.0)
        elems.append(f'<line x1="{xbw:.1f}" y1="{mt}" x2="{xbw:.1f}" y2="{mt+ph}" stroke="#f59e0b" stroke-dasharray="4,3"/>')
        elems.append(f'<circle cx="{xbw:.1f}" cy="{ybw:.1f}" r="5" fill="#f59e0b" stroke="#ffffff" stroke-width="1.2"/>')
        elems.append(
            f'<text x="{xbw+8:.1f}" y="{ybw-8:.1f}" font-family="Segoe UI, sans-serif" font-size="11" font-weight="600" fill="#b45309">-3 dB: {bw_hz:.0f} Hz</text>'
        )

    elems.append(
        f'<text x="20" y="{mt + ph/2:.1f}" text-anchor="middle" transform="rotate(-90 20 {mt + ph/2:.1f})" font-family="Segoe UI, sans-serif" font-size="12" fill="#1e293b">Magnitude (dB)</text>'
    )
    elems.append(
        f'<text x="20" y="{top2 + ph/2:.1f}" text-anchor="middle" transform="rotate(-90 20 {top2 + ph/2:.1f})" font-family="Segoe UI, sans-serif" font-size="12" fill="#1e293b">Phase (deg)</text>'
    )
    elems.append(
        f'<text x="{width/2:.1f}" y="{height - 12}" text-anchor="middle" font-family="Segoe UI, sans-serif" font-size="12" fill="#1e293b">Frequency (Hz, log scale)</text>'
    )
    elems.append("</svg>")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(elems), encoding="utf-8")


DEFAULT_EXPECTED_FREQS_HZ: Tuple[float, ...] = (
    50.0,
    80.0,
    100.0,
    160.0,
    200.0,
    250.0,
    400.0,
    500.0,
    625.0,
    800.0,
    1000.0,
    1250.0,
    1600.0,
    2000.0,
)


def parse_expected_freqs(raw: str) -> List[float]:
    if not raw.strip():
        return []
    out: List[float] = []
    for tok in raw.split(","):
        tok = tok.strip()
        if not tok:
            continue
        val = float(tok)
        if not math.isfinite(val) or val <= 0.0:
            raise ValueError(f"非法预期频点: {tok!r}")
        out.append(val)
    return out


def find_missing_expected_freqs(
    measured_freqs: Sequence[float],
    expected_freqs: Sequence[float],
    tol_hz: float = 0.5,
) -> List[float]:
    missing: List[float] = []
    for target in expected_freqs:
        if not any(abs(f - target) <= tol_hz for f in measured_freqs):
            missing.append(target)
    return missing


def main() -> int:
    parser = argparse.ArgumentParser(description="电流环片内扫频 FRA CSV 分析与 Bode 图绘制")
    parser.add_argument("--csv", type=Path, required=True, help="固件 fra_cmd=2 导出的 FRA CSV 路径")
    parser.add_argument("--out", type=Path, default=Path("docs/images/m3_current_bode.svg"), help="输出 SVG 路径")
    parser.add_argument("--r-ohm", type=float, default=0.317, help="模型等效相电阻 (Ohm)")
    parser.add_argument("--l-uh", type=float, default=350.0, help="模型等效相电感 (uH)")
    parser.add_argument("--kp", type=float, default=1.15, help="模型电流环 Kp (V/A)")
    parser.add_argument("--ki", type=float, default=996.0, help="模型电流环 Ki (V/(A*s))")
    parser.add_argument("--ts-us", type=float, default=50.0, help="控制周期 (us)")
    parser.add_argument(
        "--pwm-delay",
        type=float,
        default=0.5,
        help="除 ZOH(0.5 Ts) 外的采样至影子更新纯延迟拍数（波峰采->波谷更默认 0.5，总延迟 1.0 Ts）",
    )
    parser.add_argument("--min-points", type=int, default=14, help="--strict 最低有效扫频点数（默认 14）")
    parser.add_argument(
        "--expected-freqs",
        type=str,
        default=",".join(f"{int(f)}" for f in DEFAULT_EXPECTED_FREQS_HZ),
        help="--strict 必须覆盖的逗号分隔频点列表 (Hz)，传空字符串可跳过",
    )
    parser.add_argument("--min-bw-hz", type=float, default=500.0, help="--strict 最低 -3 dB 带宽要求 (Hz)")
    parser.add_argument("--min-pm-deg", type=float, default=45.0, help="--strict 最低相位裕度要求 (deg)")
    parser.add_argument("--strict", action="store_true", help="未达完整性、规定频点、带宽或最坏相位裕度门槛时返回非零退出码")
    args = parser.parse_args()

    try:
        expected_freqs = parse_expected_freqs(args.expected_freqs)
        points = load_fra_csv(args.csv)
    except ValueError as exc:
        print(f"[FAIL] {exc}")
        return 1

    freqs = [p.freq_hz for p in points]
    mags = [p.mag_db for p in points]
    phases = [p.phase_deg for p in points]

    bw_hz = interp_crossing_logf(freqs, mags, -3.0) if mags[0] >= -3.0 else None
    peak_db = max(mags)

    # 仅在连续有效开环频点段内扫描所有 0 dB 穿越点并取最坏（最小）相位裕度，严禁跨 None 缺口插值
    missing_ol_freqs = [p.freq_hz for p in points if (p.ol_mag_db is None) or (p.ol_phase_deg is None)]
    ol_crossings: List[Tuple[float, float]] = []
    seg_freqs: List[float] = []
    seg_mags: List[float] = []
    seg_phases: List[float] = []
    for p in points:
        if (p.ol_mag_db is not None) and (p.ol_phase_deg is not None):
            seg_freqs.append(p.freq_hz)
            seg_mags.append(p.ol_mag_db)
            seg_phases.append(p.ol_phase_deg)
        else:
            if len(seg_freqs) >= 2:
                for fc in interp_all_crossings_logf(seg_freqs, seg_mags, 0.0, falling_only=False):
                    ol_ph_at_fc = interp_value_logf(seg_freqs, seg_phases, fc)
                    if ol_ph_at_fc is not None:
                        ol_crossings.append((fc, 180.0 + ol_ph_at_fc))
            seg_freqs, seg_mags, seg_phases = [], [], []
    if len(seg_freqs) >= 2:
        for fc in interp_all_crossings_logf(seg_freqs, seg_mags, 0.0, falling_only=False):
            ol_ph_at_fc = interp_value_logf(seg_freqs, seg_phases, fc)
            if ol_ph_at_fc is not None:
                ol_crossings.append((fc, 180.0 + ol_ph_at_fc))

    fc_ol_hz: Optional[float] = None
    pm_deg: Optional[float] = None
    if ol_crossings:
        fc_ol_hz, pm_deg = min(ol_crossings, key=lambda item: item[1])

    print(f"{'Freq(Hz)':>8} | {'N':>4} | {'CL_Mag(dB)':>10} | {'CL_Ph(deg)':>10} | {'OL_Mag(dB)':>10} | {'OL_Ph(deg)':>10}")
    print("-" * 68)
    for p in points:
        ol_m = f"{p.ol_mag_db:10.2f}" if p.ol_mag_db is not None else f"{'N/A':>10}"
        ol_p = f"{p.ol_phase_deg:10.2f}" if p.ol_phase_deg is not None else f"{'N/A':>10}"
        print(f"{p.freq_hz:8.1f} | {p.samples:4d} | {p.mag_db:10.2f} | {p.phase_deg:10.2f} | {ol_m} | {ol_p}")

    # 离散理论模型曲线（对数 120 点）
    f0, f1 = min(freqs[0], 40.0), max(freqs[-1], 2000.0)
    model_freqs = [10.0 ** (math.log10(f0) + (math.log10(f1) - math.log10(f0)) * i / 119.0) for i in range(120)]
    model_t = [
        discrete_model_closed_loop(f, args.r_ohm, args.l_uh, args.kp, args.ki, args.ts_us * 1e-6, args.pwm_delay)
        for f in model_freqs
    ]
    model_mag = [20.0 * math.log10(max(abs(t), 1e-9)) for t, _ in model_t]
    model_ph_raw = [math.degrees(cmath.phase(t)) for t, _ in model_t]
    if model_ph_raw[0] > 90.0:
        model_ph_raw[0] -= 360.0
    model_ph = unwrap_deg(model_ph_raw)
    model_bw = interp_crossing_logf(model_freqs, model_mag, -3.0)

    # 逐实测频点计算离散模型误差（幅值 dB 与相位 deg）
    pt_model_t = [
        discrete_model_closed_loop(p.freq_hz, args.r_ohm, args.l_uh, args.kp, args.ki, args.ts_us * 1e-6, args.pwm_delay)[0]
        for p in points
    ]
    pt_model_mag = [20.0 * math.log10(max(abs(t), 1e-9)) for t in pt_model_t]
    pt_model_ph_raw = [math.degrees(cmath.phase(t)) for t in pt_model_t]
    if pt_model_ph_raw[0] > 90.0:
        pt_model_ph_raw[0] -= 360.0
    pt_model_ph = unwrap_deg(pt_model_ph_raw)
    mag_errs = [abs(p.mag_db - m_db) for p, m_db in zip(points, pt_model_mag)]
    ph_errs = [abs(p.phase_deg - m_ph) for p, m_ph in zip(points, pt_model_ph)]
    mag_rmse = math.sqrt(sum(e * e for e in mag_errs) / len(mag_errs))
    ph_rmse = math.sqrt(sum(e * e for e in ph_errs) / len(ph_errs))
    max_mag_idx = max(range(len(points)), key=lambda idx: mag_errs[idx])
    max_ph_idx = max(range(len(points)), key=lambda idx: ph_errs[idx])

    print("-" * 68)
    print(f"[BODE] Model Params         : R={args.r_ohm:.3f} Ohm, L={args.l_uh:.1f} uH, Kp={args.kp:.3f}, Ki={args.ki:.1f}, delay={args.pwm_delay:.1f}Ts (+0.5Ts ZOH)")
    print(f"[BODE] Closed-Loop -3 dB BW : {bw_hz:.1f} Hz (Model: {model_bw:.1f} Hz)" if (bw_hz and model_bw) else f"[BODE] Closed-Loop -3 dB BW : {bw_hz} Hz")
    print(f"[BODE] Closed-Loop Peak     : {peak_db:+.2f} dB")
    print(
        f"[BODE] Model Fit Error      : Mag RMSE={mag_rmse:.2f} dB (max {mag_errs[max_mag_idx]:.2f} dB @ {points[max_mag_idx].freq_hz:.0f} Hz) | "
        f"Phase RMSE={ph_rmse:.2f} deg (max {ph_errs[max_ph_idx]:.2f} deg @ {points[max_ph_idx].freq_hz:.0f} Hz)"
    )
    if fc_ol_hz is not None and pm_deg is not None:
        print(f"[BODE] Open-Loop 0 dB fc    : {fc_ol_hz:.1f} Hz | Worst Phase Margin (PM) = {pm_deg:.1f} deg ({len(ol_crossings)} crossing(s))")
        if len(ol_crossings) > 1:
            detail = ", ".join(f"{fc:.1f} Hz -> PM={pm:.1f} deg" for fc, pm in ol_crossings)
            print(f"[BODE] All 0 dB Crossings   : {detail}")
    else:
        print("[BODE] Open-Loop 0 dB fc    : N/A")

    render_bode_svg(points, model_freqs, model_mag, model_ph, bw_hz, fc_ol_hz, pm_deg, args.out)
    print(f"[OUT] {args.out}")

    if args.strict:
        ok = True
        if len(points) < args.min_points:
            print(f"[FAIL] Valid FRA points ({len(points)}) < {args.min_points}")
            ok = False
        if expected_freqs:
            missing = find_missing_expected_freqs(freqs, expected_freqs)
            if missing:
                miss_str = ", ".join(f"{f:.1f}" for f in missing)
                print(f"[FAIL] Missing {len(missing)}/{len(expected_freqs)} required FRA freqs (Hz): {miss_str}")
                ok = False
        if missing_ol_freqs:
            miss_ol_str = ", ".join(f"{f:.1f}" for f in missing_ol_freqs)
            print(f"[FAIL] Open-loop inverse undefined (|1 - T| <= 1e-4) at {len(missing_ol_freqs)} freq(s) (Hz): {miss_ol_str}")
            ok = False
        if bw_hz is None or bw_hz < args.min_bw_hz:
            print(f"[FAIL] -3 dB BW ({bw_hz}) < {args.min_bw_hz} Hz")
            ok = False
        if pm_deg is None or pm_deg < args.min_pm_deg:
            print(f"[FAIL] Worst Phase Margin ({pm_deg}) < {args.min_pm_deg} deg")
            ok = False
        return 0 if ok else 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
