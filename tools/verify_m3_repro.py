#!/usr/bin/env python3
"""M3 电流环离线建模与实机 CSV 一键复算回归校验（零第三方依赖）。

验证三项闭环契约：
1. 默认参数统一：fit_iv_deadtime.py / plot_m3_step.py / plot_bode.py 共用同一组实板参数
   (R=0.317 Ohm, L=350.0 uH, Kp=1.15, Ki=996.0, Ts=50.0 us, pwm_delay=0.5 Ts + 0.5 Ts ZOH = 1.0 Ts)。
2. 时频数学同源：对 plot_m3_step.simulate_current_loop 注入线性区小信号正弦做正交锁相解调，
   校验在 d = 0.0 / 0.5 / 1.0 拍与 50~2000 Hz 频点上与 plot_bode.discrete_model_closed_loop 完全等价。
3. 公开资产一键复现：以 docs/assets/*.csv 跑通全部 3 个脚本（含 --strict），并核验输出 SVG
   与 docs/images/*.svg 逐字节 SHA-256 一致。
"""

from __future__ import annotations

import ast
import cmath
import hashlib
import math
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Dict

ROOT = Path(__file__).resolve().parent.parent
TOOLS_DIR = ROOT / "tools"
sys.path.insert(0, str(TOOLS_DIR))

import plot_bode  # noqa: E402
import plot_m3_step  # noqa: E402

EXPECTED_R_OHM = 0.317
EXPECTED_L_UH = 350.0
EXPECTED_KP = 1.15
EXPECTED_KI = 996.0
EXPECTED_TS_US = 50.0
EXPECTED_PWM_DELAY = 0.5


def extract_cli_defaults(script_path: Path) -> Dict[str, object]:
    tree = ast.parse(script_path.read_text(encoding="utf-8"), filename=str(script_path))
    defaults: Dict[str, object] = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "add_argument":
            if not node.args or not isinstance(node.args[0], ast.Constant) or not isinstance(node.args[0].value, str):
                continue
            flag = node.args[0].value
            for kw in node.keywords:
                if kw.arg == "default":
                    try:
                        defaults[flag] = ast.literal_eval(kw.value)
                    except (ValueError, SyntaxError):
                        pass
    return defaults


def check_unified_defaults() -> None:
    iv_def = extract_cli_defaults(TOOLS_DIR / "fit_iv_deadtime.py")
    step_def = extract_cli_defaults(TOOLS_DIR / "plot_m3_step.py")
    bode_def = extract_cli_defaults(TOOLS_DIR / "plot_bode.py")

    checks = [
        ("fit_iv_deadtime --ls-uh", iv_def.get("--ls-uh"), EXPECTED_L_UH),
        ("fit_iv_deadtime --ts-us", iv_def.get("--ts-us"), EXPECTED_TS_US),
        ("plot_m3_step --r-ohm", step_def.get("--r-ohm"), EXPECTED_R_OHM),
        ("plot_m3_step --l-uh", step_def.get("--l-uh"), EXPECTED_L_UH),
        ("plot_m3_step --kp", step_def.get("--kp"), EXPECTED_KP),
        ("plot_m3_step --ki", step_def.get("--ki"), EXPECTED_KI),
        ("plot_m3_step --ts-us", step_def.get("--ts-us"), EXPECTED_TS_US),
        ("plot_m3_step --pwm-delay", step_def.get("--pwm-delay"), EXPECTED_PWM_DELAY),
        ("plot_bode --r-ohm", bode_def.get("--r-ohm"), EXPECTED_R_OHM),
        ("plot_bode --l-uh", bode_def.get("--l-uh"), EXPECTED_L_UH),
        ("plot_bode --kp", bode_def.get("--kp"), EXPECTED_KP),
        ("plot_bode --ki", bode_def.get("--ki"), EXPECTED_KI),
        ("plot_bode --ts-us", bode_def.get("--ts-us"), EXPECTED_TS_US),
        ("plot_bode --pwm-delay", bode_def.get("--pwm-delay"), EXPECTED_PWM_DELAY),
    ]
    for label, actual, expected in checks:
        if actual != expected:
            raise AssertionError(f"Default mismatch for {label}: actual={actual!r}, expected={expected!r}")
    print("[PASSED] test_m3_unified_defaults")


def check_time_freq_equivalence() -> None:
    ts_s = EXPECTED_TS_US * 1e-6
    fs_hz = 1.0 / ts_s
    r_ohm = EXPECTED_R_OHM
    l_h = EXPECTED_L_UH * 1e-6
    kp = EXPECTED_KP
    ki = EXPECTED_KI
    max_mag_err = 0.0
    max_ph_err = 0.0

    for delay in (0.0, 0.5, 1.0):
        for freq_hz in (50.0, 200.0, 500.0, 1000.0, 2000.0):
            # 取整周期采样点数，先跳过足够长的瞬态再做正交解调
            samples_per_cycle = int(round(fs_hz / freq_hz))
            assert abs(fs_hz / samples_per_cycle - freq_hz) < 1e-9
            settle_cycles = max(8, int(math.ceil(0.025 * freq_hz)))
            meas_cycles = max(4, int(math.ceil(0.015 * freq_hz)))
            total_n = (settle_cycles + meas_cycles) * samples_per_cycle
            start_k = settle_cycles * samples_per_cycle

            w = 2.0 * math.pi * freq_hz
            refs = [0.5 + 0.2 * math.sin(w * k * ts_s) for k in range(total_n)]
            vbus = [24.0] * total_n
            trace = plot_m3_step.simulate_current_loop(
                id_ref_seq=refs,
                vbus_seq=vbus,
                ts_s=ts_s,
                r_ohm=r_ohm,
                l_h=l_h,
                kp=kp,
                ki=ki,
                d_max=0.90,
                v_debug_max=10.0,
                pwm_delay_ticks=delay,
            )
            if any(pt.sat for pt in trace):
                raise AssertionError(f"Unexpected saturation at delay={delay}, f={freq_hz}")

            ref_s = ref_c = meas_s = meas_c = 0.0
            for k in range(start_k, total_n):
                s = math.sin(w * k * ts_s)
                c = math.cos(w * k * ts_s)
                ref_s += trace[k].id_ref * s
                ref_c += trace[k].id_ref * c
                meas_s += trace[k].id_val * s
                meas_c += trace[k].id_val * c
            t_sim = complex(meas_s, meas_c) / complex(ref_s, ref_c)
            t_bode, _ = plot_bode.discrete_model_closed_loop(freq_hz, r_ohm, EXPECTED_L_UH, kp, ki, ts_s, delay)

            mag_err = abs(20.0 * math.log10(abs(t_sim)) - 20.0 * math.log10(abs(t_bode)))
            ph_diff = math.degrees(cmath.phase(t_sim / t_bode))
            ph_err = abs(ph_diff)
            max_mag_err = max(max_mag_err, mag_err)
            max_ph_err = max(max_ph_err, ph_err)
            if mag_err > 0.01 or ph_err > 0.05:
                raise AssertionError(
                    f"Time-freq mismatch at delay={delay}Ts, f={freq_hz}Hz: "
                    f"mag_err={mag_err:.4f} dB, ph_err={ph_err:.4f} deg"
                )

    print(
        f"[PASSED] test_m3_time_freq_equivalence "
        f"(d=0/0.5/1.0Ts, 50-2000Hz, max_err={max_mag_err:.5f} dB / {max_ph_err:.5f} deg)"
    )


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check_one_click_repro() -> None:
    with tempfile.TemporaryDirectory(prefix="m3_repro_") as tmp:
        tmp_dir = Path(tmp)
        cases = [
            (
                "fit_iv_deadtime",
                [
                    sys.executable,
                    str(TOOLS_DIR / "fit_iv_deadtime.py"),
                    "--csv",
                    str(ROOT / "docs/assets/m3_iv_deadtime_8pts.csv"),
                    "--svg",
                    str(tmp_dir / "iv_deadtime_fit.svg"),
                ],
                tmp_dir / "iv_deadtime_fit.svg",
                ROOT / "docs/images/iv_deadtime_fit.svg",
            ),
            (
                "plot_m3_step",
                [
                    sys.executable,
                    str(TOOLS_DIR / "plot_m3_step.py"),
                    "--csv",
                    str(ROOT / "docs/assets/m3_step_dt022_kp115_ki996.csv"),
                    "--out",
                    str(tmp_dir / "m3_step_dt_comp.svg"),
                    "--strict",
                ],
                tmp_dir / "m3_step_dt_comp.svg",
                ROOT / "docs/images/m3_step_dt_comp.svg",
            ),
            (
                "plot_bode",
                [
                    sys.executable,
                    str(TOOLS_DIR / "plot_bode.py"),
                    "--csv",
                    str(ROOT / "docs/assets/m3_fra_50_2000hz.csv"),
                    "--out",
                    str(tmp_dir / "m3_current_bode.svg"),
                    "--strict",
                ],
                tmp_dir / "m3_current_bode.svg",
                ROOT / "docs/images/m3_current_bode.svg",
            ),
        ]

        for name, cmd, gen_svg, ref_svg in cases:
            res = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True, check=False)
            if res.returncode != 0:
                raise AssertionError(f"{name} failed (exit={res.returncode}):\n{res.stdout}\n{res.stderr}")
            if not ref_svg.is_file():
                raise AssertionError(f"Missing reference SVG: {ref_svg}")
            if sha256_file(gen_svg) != sha256_file(ref_svg):
                raise AssertionError(f"SVG drift detected for {name}: {ref_svg.relative_to(ROOT)} != regenerated output")
    print("[PASSED] test_m3_one_click_csv_and_svg_repro (3/3 CSV -> SVG SHA-256 exact match)")


def main() -> int:
    check_unified_defaults()
    check_time_freq_equivalence()
    check_one_click_repro()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
