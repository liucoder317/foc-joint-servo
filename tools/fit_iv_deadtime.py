#!/usr/bin/env python3
"""4 点双极性锁轴 I-V 线性拟合工具（零第三方依赖）。

物理模型（theta_e = 0 锁轴，Ia = Id, Ib = Ic = -0.5 * Id）：
    Vd(Id) = R_eff * Id + V_dead_d * sign(Id)
其中：
  - 斜率 R_eff：台架真实等效相电阻（含电机相电阻 + 线束接触 + MOSFET 导通电阻），单位 Ohm；
  - 纵截距 V_dead_d：d 轴等效死区非线性压降，单位 V；
  - 单相桥臂死区补偿电压（直接填入 g_servo.deadtime_v_cmd）：
        V_leg = (3 / 4) * V_dead_d

用法示例：
  1. 直接传 Live Watch 读出的 (id_meas:vd_eff) 点对：
     python tools/fit_iv_deadtime.py --points "0.4:0.435,0.6:0.491,0.8:0.548,1.0:0.605,-0.4:-0.434,-0.6:-0.490,-0.8:-0.547,-1.0:-0.604"
  2. 从 CSV 读取（两列：id_meas,vd_eff）并导出 SVG 拟合图：
     python tools/fit_iv_deadtime.py --csv iv_points.csv --svg docs/images/iv_deadtime_fit.svg
"""

from __future__ import annotations

import argparse
import csv
import html
import math
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Sequence, Tuple


@dataclass
class IvPoint:
    id_a: float
    vd_v: float


@dataclass
class BranchFit:
    slope_ohm: float
    intercept_v: float
    r2: float
    max_err_v: float


@dataclass
class BipolarFit:
    r_eff_ohm: float
    v_dead_d_v: float
    v_leg_comp_v: float
    t_dead_eff_ns: float
    r2: float
    max_err_v: float
    pos_fit: Optional[BranchFit]
    neg_fit: Optional[BranchFit]


def parse_points_arg(raw: str) -> List[IvPoint]:
    pts: List[IvPoint] = []
    for token in raw.replace(";", ",").split(","):
        item = token.strip()
        if not item:
            continue
        if ":" not in item:
            raise ValueError(f"无效点对 '{item}'，请使用 'Id:Vd' 格式（如 '1.0:0.605'）")
        i_str, v_str = item.split(":", 1)
        pts.append(IvPoint(float(i_str.strip()), float(v_str.strip())))
    return pts


def load_points_csv(csv_path: Path) -> List[IvPoint]:
    pts: List[IvPoint] = []
    with csv_path.open("r", encoding="utf-8-sig", newline="") as fp:
        reader = csv.reader(fp)
        for row in reader:
            if not row or len(row) < 2:
                continue
            try:
                i_val = float(row[0].strip())
                v_val = float(row[1].strip())
            except ValueError:
                continue
            pts.append(IvPoint(i_val, v_val))
    return pts


def ols_line(xs: Sequence[float], ys: Sequence[float]) -> BranchFit:
    n = len(xs)
    if n < 2:
        raise ValueError("单分支线性拟合至少需要 2 个点")
    mx = sum(xs) / n
    my = sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx <= 1e-12:
        raise ValueError("电流自变量方差过小，无法拟合斜率")
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    slope = sxy / sxx
    intercept = my - slope * mx
    preds = [slope * x + intercept for x in xs]
    ss_res = sum((y - p) ** 2 for y, p in zip(ys, preds))
    ss_tot = sum((y - my) ** 2 for y in ys)
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 1e-12 else 1.0
    max_err = max(abs(y - p) for y, p in zip(ys, preds))
    return BranchFit(slope, intercept, r2, max_err)


def fit_bipolar_iv(points: Sequence[IvPoint], vbus_v: float, ts_us: float) -> BipolarFit:
    valid = [p for p in points if math.isfinite(p.id_a) and math.isfinite(p.vd_v) and abs(p.id_a) > 1e-6]
    if len(valid) < 2:
        raise ValueError("有效非零电流样本不足（至少需要 2 点，推荐正负各 4 点）")

    # 联合最小二乘：Vd = R_eff * Id + V_dead_d * sign(Id)
    # 法方程：
    # [ sum(I^2)      sum(|I|) ] [ R_eff    ] = [ sum(I * V)        ]
    # [ sum(|I|)      N        ] [ V_dead_d ]   [ sum(sign(I) * V)  ]
    n = float(len(valid))
    a11 = sum(p.id_a * p.id_a for p in valid)
    a12 = sum(abs(p.id_a) for p in valid)
    a22 = n
    b1 = sum(p.id_a * p.vd_v for p in valid)
    b2 = sum((1.0 if p.id_a > 0.0 else -1.0) * p.vd_v for p in valid)

    det = a11 * a22 - a12 * a12
    if abs(det) <= 1e-12:
        raise ValueError("样本电流幅值全部相同，无法分离斜率与截距，请至少提供 2 个不同电流幅值")

    r_eff = (b1 * a22 - b2 * a12) / det
    v_dead_d = (a11 * b2 - a12 * b1) / det
    v_leg = 0.75 * v_dead_d
    t_dead_ns = (v_leg / vbus_v) * ts_us * 1000.0 if vbus_v > 0.0 else 0.0

    preds = [r_eff * p.id_a + (v_dead_d if p.id_a > 0.0 else -v_dead_d) for p in valid]
    my = sum(p.vd_v for p in valid) / n
    ss_res = sum((p.vd_v - pr) ** 2 for p, pr in zip(valid, preds))
    ss_tot = sum((p.vd_v - my) ** 2 for p in valid)
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 1e-12 else 1.0
    max_err = max(abs(p.vd_v - pr) for p, pr in zip(valid, preds))

    pos_pts = [p for p in valid if p.id_a > 0.0]
    neg_pts = [p for p in valid if p.id_a < 0.0]
    pos_fit = ols_line([p.id_a for p in pos_pts], [p.vd_v for p in pos_pts]) if len(pos_pts) >= 2 else None
    neg_fit = ols_line([p.id_a for p in neg_pts], [p.vd_v for p in neg_pts]) if len(neg_pts) >= 2 else None

    return BipolarFit(
        r_eff_ohm=r_eff,
        v_dead_d_v=v_dead_d,
        v_leg_comp_v=v_leg,
        t_dead_eff_ns=t_dead_ns,
        r2=r2,
        max_err_v=max_err,
        pos_fit=pos_fit,
        neg_fit=neg_fit,
    )


def render_svg(points: Sequence[IvPoint], fit: BipolarFit, out_path: Path) -> None:
    width, height = 760, 460
    ml, mr, mt, mb = 78, 36, 54, 62
    pw, ph = width - ml - mr, height - mt - mb

    max_i = max(1.1, max(abs(p.id_a) for p in points) * 1.15)
    max_v = max(0.7, max(abs(p.vd_v) for p in points) * 1.2)

    def sx(x: float) -> float:
        return ml + (x + max_i) / (2.0 * max_i) * pw

    def sy(y: float) -> float:
        return mt + (max_v - y) / (2.0 * max_v) * ph

    elems: List[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        f'<text x="{width/2:.1f}" y="26" text-anchor="middle" font-family="Segoe UI, sans-serif" font-size="16" font-weight="600" fill="#1e293b">'
        f'Bipolar Lock-Axis I-V Fit: R_eff={fit.r_eff_ohm:.4f} Ohm, V_dead_d={fit.v_dead_d_v:.4f} V (V_leg={fit.v_leg_comp_v:.4f} V)</text>',
        f'<rect x="{ml}" y="{mt}" width="{pw}" height="{ph}" fill="#f8fafc" stroke="#cbd5e1" stroke-width="1"/>',
        f'<line x1="{sx(-max_i):.1f}" y1="{sy(0):.1f}" x2="{sx(max_i):.1f}" y2="{sy(0):.1f}" stroke="#94a3b8" stroke-dasharray="4,4"/>',
        f'<line x1="{sx(0):.1f}" y1="{sy(-max_v):.1f}" x2="{sx(0):.1f}" y2="{sy(max_v):.1f}" stroke="#94a3b8" stroke-dasharray="4,4"/>',
    ]

    # 正/负分支拟合直线（在 I=0 处清晰展示 2*V_dead_d 死区跳变）
    x_pos_end = max_i * 0.95
    y_pos_0 = fit.v_dead_d_v
    y_pos_end = fit.r_eff_ohm * x_pos_end + fit.v_dead_d_v
    elems.append(
        f'<line x1="{sx(0):.1f}" y1="{sy(y_pos_0):.1f}" x2="{sx(x_pos_end):.1f}" y2="{sy(y_pos_end):.1f}" '
        'stroke="#2563eb" stroke-width="2.2"/>'
    )
    x_neg_end = -x_pos_end
    y_neg_0 = -fit.v_dead_d_v
    y_neg_end = fit.r_eff_ohm * x_neg_end - fit.v_dead_d_v
    elems.append(
        f'<line x1="{sx(0):.1f}" y1="{sy(y_neg_0):.1f}" x2="{sx(x_neg_end):.1f}" y2="{sy(y_neg_end):.1f}" '
        'stroke="#dc2626" stroke-width="2.2"/>'
    )
    elems.append(
        f'<line x1="{sx(0):.1f}" y1="{sy(y_neg_0):.1f}" x2="{sx(0):.1f}" y2="{sy(y_pos_0):.1f}" '
        'stroke="#f59e0b" stroke-width="2.5" stroke-dasharray="5,3"/>'
    )

    for p in points:
        color = "#1d4ed8" if p.id_a >= 0.0 else "#b91c1c"
        elems.append(
            f'<circle cx="{sx(p.id_a):.1f}" cy="{sy(p.vd_v):.1f}" r="4.5" fill="{color}" stroke="#ffffff" stroke-width="1.2"/>'
        )

    for frac in (-1.0, -0.5, 0.0, 0.5, 1.0):
        xv = frac * max_i
        elems.append(
            f'<text x="{sx(xv):.1f}" y="{mt + ph + 20}" text-anchor="middle" font-family="Segoe UI, sans-serif" font-size="11" fill="#475569">{xv:.2f}</text>'
        )
        yv = frac * max_v
        elems.append(
            f'<text x="{ml - 10}" y="{sy(yv) + 4:.1f}" text-anchor="end" font-family="Segoe UI, sans-serif" font-size="11" fill="#475569">{yv:.2f}</text>'
        )

    elems.append(
        f'<text x="{width/2:.1f}" y="{height - 14}" text-anchor="middle" font-family="Segoe UI, sans-serif" font-size="12" fill="#334155">Id_meas (A)</text>'
    )
    elems.append(
        f'<text x="20" y="{mt + ph/2:.1f}" text-anchor="middle" transform="rotate(-90 20 {mt + ph/2:.1f})" font-family="Segoe UI, sans-serif" font-size="12" fill="#334155">Vd_eff (V)</text>'
    )
    summary = html.escape(
        f"R2={fit.r2:.5f} | MaxErr={fit.max_err_v*1000:.2f} mV | T_dead_eff={fit.t_dead_eff_ns:.0f} ns"
    )
    elems.append(
        f'<text x="{ml + 10}" y="{mt + 20}" font-family="Segoe UI, sans-serif" font-size="11" fill="#334155">{summary}</text>'
    )
    elems.append("</svg>")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(elems), encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description="4 点双极性锁轴 I-V 线性拟合与死区补偿参数计算")
    parser.add_argument("--points", type=str, default="", help="点对列表，如 '0.4:0.43,0.6:0.49,...'")
    parser.add_argument("--csv", type=Path, default=None, help="两列 CSV 文件路径 (id_meas,vd_eff)")
    parser.add_argument("--vbus", type=float, default=24.0, help="实测母线电压 (V)，默认 24.0")
    parser.add_argument("--ts-us", type=float, default=50.0, help="PWM 周期 (us)，默认 50.0 (20 kHz)")
    parser.add_argument("--bw-hz", type=float, default=500.0, help="目标电流环带宽 (Hz)，默认 500.0")
    parser.add_argument("--ls-uh", type=float, default=350.0, help="电机实板等效相电感 (uH)，默认 350.0")
    parser.add_argument("--svg", type=Path, default=None, help="可选：输出 I-V 拟合 SVG 图路径")
    args = parser.parse_args()

    points: List[IvPoint] = []
    if args.points:
        points.extend(parse_points_arg(args.points))
    if args.csv is not None:
        points.extend(load_points_csv(args.csv))
    if not points:
        parser.error("请通过 --points 或 --csv 提供至少 2 组 (Id, Vd) 实测数据")

    fit = fit_bipolar_iv(points, vbus_v=args.vbus, ts_us=args.ts_us)
    omega_c = 2.0 * math.pi * args.bw_hz
    kp_rec = (args.ls_uh * 1e-6) * omega_c
    ki_rec = fit.r_eff_ohm * omega_c

    print("=== 双极性 I-V 线性拟合结果 ===")
    print(f"样本数量              : {len(points)}")
    print(f"拟合等效相电阻 R_eff  : {fit.r_eff_ohm:.4f} Ohm")
    print(f"d 轴死区截距 V_dead_d : {fit.v_dead_d_v:.4f} V")
    print(f"单相桥臂补偿 V_leg    : {fit.v_leg_comp_v:.4f} V  <-- 填入 g_servo.deadtime_v_cmd")
    print(f"等效死区时间 T_dead   : {fit.t_dead_eff_ns:.1f} ns  (@ Vbus={args.vbus:.2f} V, Ts={args.ts_us:.1f} us)")
    print(f"拟合优度 R^2 / 最大残差: {fit.r2:.5f} / {fit.max_err_v * 1000.0:.2f} mV")
    if fit.pos_fit is not None:
        print(
            f"  [正向分支] R+={fit.pos_fit.slope_ohm:.4f} Ohm, V_dead+={fit.pos_fit.intercept_v:.4f} V, R^2={fit.pos_fit.r2:.5f}"
        )
    if fit.neg_fit is not None:
        print(
            f"  [反向分支] R-={fit.neg_fit.slope_ohm:.4f} Ohm, V_dead-={-fit.neg_fit.intercept_v:.4f} V, R^2={fit.neg_fit.r2:.5f}"
        )
    print(f"推荐 {args.bw_hz:.0f} Hz 零极点对消增益: Kp={kp_rec:.4f} V/A, Ki={ki_rec:.1f} V/(A*s)")

    if args.svg is not None:
        render_svg(points, fit, args.svg)
        print(f"[SVG] 已生成拟合图: {args.svg}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
