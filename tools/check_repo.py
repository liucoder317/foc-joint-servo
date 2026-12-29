#!/usr/bin/env python3
"""Repository architecture, safety boundary, and hygiene checker for foc-joint-servo."""

from __future__ import annotations

import argparse
import pathlib
import re
import shutil
import subprocess
import sys


ROOT = pathlib.Path(__file__).resolve().parent.parent

ALLOWED_FOC_STD_HEADERS = {
    "math.h",
    "stdint.h",
    "stdbool.h",
    "stddef.h",
    "string.h",
    "stdio.h",
    "float.h",
    "limits.h",
}

FORBIDDEN_HAL_HEADERS = {
    "main.h",
    "adc.h",
    "comp.h",
    "dac.h",
    "fdcan.h",
    "gpio.h",
    "opamp.h",
    "spi.h",
    "tim.h",
    "usart.h",
}

FORBIDDEN_HAL_PREFIXES = (
    "stm32g4",
    "stm32_",
    "core_cm",
    "cmsis_",
)

FORBIDDEN_TECH_PATTERNS = [
    ("MCSDK header", re.compile(r"\b(?:mc_api|motorcontrol)\.h\b", re.IGNORECASE)),
    (
        "CAN FD mode/BRS macro",
        re.compile(r"\b(?:FDCAN_FRAME_FD_BRS|FDCAN_FRAME_FD_NO_BRS|FDCAN_BRS_ON|FDCAN_MODE_FD)\b"),
    ),
]

DOUBLE_MATH_RE = re.compile(r"\b(?:sin|cos|tan|atan2|sqrt|fabs|fmod|hypot|pow)\s*\(")
BLOCK_COMMENT_RE = re.compile(r"/\*.*?\*/", re.DOTALL)
LINE_COMMENT_RE = re.compile(r"//[^\n]*")

FORBIDDEN_ARTIFACT_SUFFIXES = (
    ".o",
    ".d",
    ".crf",
    ".axf",
    ".hex",
    ".bin",
    ".map",
    ".lst",
    ".dep",
    ".lnp",
    ".htm",
    ".iex",
    ".exe",
)

FORBIDDEN_TRACKED_PATHS = {
    "CLAUDE.md",
    "CLAUDE.local.md",
    "firmware/MDK-ARM/build.log",
    "tools/build_keil.ps1",
    ".local_leak_patterns.txt",
}

FORBIDDEN_TRACKED_PREFIXES = (
    ".codex-tasks/",
    ".claude/",
    "datasheets/",
    "tests/build/",
    "firmware/MDK-ARM/firmware/",
)

LOCAL_LEAK_PATTERNS_FILE = ROOT / ".local_leak_patterns.txt"

INCLUDE_RE = re.compile(r'^\s*#\s*include\s*[<"]([^">]+)[">]')
USER_CODE_RE = re.compile(r"/\*\s*USER CODE (BEGIN|END)\s+([^\s*]+(?:\s+[^\s*]+)*)\s*\*/")
HUMAN_TODO_RE = re.compile(r"\bTODO\s*\(\s*human\s*\)", re.IGNORECASE)


def is_hal_or_cmsis_header(header: str) -> bool:
    name = pathlib.PurePosixPath(header.replace("\\", "/")).name.lower()
    if name in FORBIDDEN_HAL_HEADERS:
        return True
    return any(name.startswith(prefix) for prefix in FORBIDDEN_HAL_PREFIXES)


def check_can_tx_dependencies(errors: list[str]) -> None:
    bsp = ROOT / "firmware" / "bsp"
    adapter = strip_c_comments((bsp / "bsp_can.c").read_text(encoding="utf-8-sig"))
    if re.search(r"\b(?:HAL_FDCAN_GetTxFifoFreeLevel|FDCAN_TXFQS_TFFL\w*)\b", adapter):
        errors.append("[CAN-TX] queue capacity must not use the FIFO free level")
    for name in ("bsp_can_tx.h", "bsp_can_tx.c"):
        path = bsp / name
        if not path.is_file():
            errors.append(f"[LAYER-CAN-TX] missing {path.relative_to(ROOT)}")
            continue
        allowed = {"<stdbool.h>", "<stdint.h>", "<stddef.h>"}
        if path.suffix == ".c":
            allowed.add('"bsp_can_tx.h"')
        text = strip_c_comments(path.read_text(encoding="utf-8-sig").replace("\\\n", ""))
        for lineno, line in enumerate(text.splitlines(), 1):
            include = re.match(r"^\s*#\s*include(?:_next)?\b(.*)", line)
            if include and include.group(1).strip() not in allowed:
                errors.append(f"[LAYER-CAN-TX] {name}:{lineno}: forbidden include {include.group(1).strip()}")
            if re.search(r"\b(?:HAL_|__HAL_|LL_|FDCAN[0-9_]|CMSIS_|NVIC_|__DSB\b|__DMB\b|__ISB\b)", line):
                errors.append(f"[LAYER-CAN-TX] {name}:{lineno}: hardware dependency")


def check_layer_dependencies(errors: list[str], module=None) -> None:
    if module in (None, "can"):
        check_can_tx_dependencies(errors)
    foc_dir = ROOT / "firmware" / "foc"
    if module in (None, "foc") and foc_dir.is_dir():
        for path in sorted(foc_dir.iterdir()):
            if path.suffix not in {".c", ".h"}:
                continue
            for lineno, line in enumerate(path.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
                m = INCLUDE_RE.match(line)
                if not m:
                    continue
                inc = pathlib.PurePosixPath(m.group(1).replace("\\", "/")).name
                if inc not in ALLOWED_FOC_STD_HEADERS and not inc.startswith("foc_"):
                    errors.append(
                        f"[LAYER-FOC] {path.relative_to(ROOT)}:{lineno}: forbidden include '{m.group(1)}' "
                        "(foc/ must stay zero-HAL and zero-BSP)"
                    )

    servo_dir = ROOT / "firmware" / "servo"
    if module in (None, "servo") and servo_dir.is_dir():
        for path in sorted(servo_dir.iterdir()):
            if path.suffix not in {".c", ".h"}:
                continue
            for lineno, line in enumerate(path.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
                m = INCLUDE_RE.match(line)
                if not m:
                    continue
                inc = m.group(1)
                if is_hal_or_cmsis_header(inc):
                    errors.append(
                        f"[LAYER-SERVO] {path.relative_to(ROOT)}:{lineno}: forbidden HAL/Core include '{inc}'"
                    )

    comm_dir = ROOT / "firmware" / "comm"
    if module in (None, "comm") and comm_dir.is_dir():
        for path in sorted(comm_dir.iterdir()):
            if path.suffix not in {".c", ".h"}:
                continue
            for lineno, line in enumerate(path.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
                m = INCLUDE_RE.match(line)
                if not m:
                    continue
                inc = m.group(1)
                if is_hal_or_cmsis_header(inc) or pathlib.PurePosixPath(inc.replace("\\", "/")).name.startswith("bsp_"):
                    errors.append(
                        f"[LAYER-COMM] {path.relative_to(ROOT)}:{lineno}: forbidden HAL/BSP include '{inc}'"
                    )

    can_proto_dir = ROOT / "common" / "can_proto"
    if module in (None, "can") and can_proto_dir.is_dir():
        for path in sorted(can_proto_dir.iterdir()):
            if path.suffix not in {".c", ".h"}:
                continue
            for lineno, line in enumerate(path.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
                m = INCLUDE_RE.match(line)
                if not m:
                    continue
                inc = pathlib.PurePosixPath(m.group(1).replace("\\", "/")).name
                if inc not in ALLOWED_FOC_STD_HEADERS and not inc.startswith("motion_can_"):
                    errors.append(
                        f"[LAYER-CAN-PROTO] {path.relative_to(ROOT)}:{lineno}: forbidden include '{m.group(1)}' "
                        "(common/can_proto/ must stay zero-HAL and zero-platform)"
                    )


def extract_c_function_body(text: str, func_name: str) -> str | None:
    pattern = re.compile(rf"\bvoid\s+{re.escape(func_name)}\s*\(\s*void\s*\)\s*\{{", re.MULTILINE)
    m = pattern.search(text)
    if not m:
        return None
    depth = 1
    idx = m.end()
    while idx < len(text) and depth > 0:
        ch = text[idx]
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
        idx += 1
    if depth != 0:
        return None
    return text[m.start() : idx]


def check_fault_hard_disable(errors: list[str]) -> None:
    it_path = ROOT / "firmware" / "Core" / "Src" / "stm32g4xx_it.c"
    if not it_path.is_file():
        errors.append("[FAULT-HARD-DISABLE] missing firmware/Core/Src/stm32g4xx_it.c")
    else:
        it_text = it_path.read_text(encoding="utf-8", errors="replace")
        for handler in (
            "NMI_Handler",
            "HardFault_Handler",
            "MemManage_Handler",
            "BusFault_Handler",
            "UsageFault_Handler",
        ):
            body = extract_c_function_body(it_text, handler)
            if body is None:
                errors.append(f"[FAULT-HARD-DISABLE] {it_path.relative_to(ROOT)}: missing {handler}")
            elif "BSP_Power_EmergencyDisablePwm()" not in body:
                errors.append(
                    f"[FAULT-HARD-DISABLE] {it_path.relative_to(ROOT)}: {handler} must call BSP_Power_EmergencyDisablePwm()"
                )

    main_path = ROOT / "firmware" / "Core" / "Src" / "main.c"
    if not main_path.is_file():
        errors.append("[FAULT-HARD-DISABLE] missing firmware/Core/Src/main.c")
    else:
        main_text = main_path.read_text(encoding="utf-8", errors="replace")
        body = extract_c_function_body(main_text, "Error_Handler")
        if body is None:
            errors.append(f"[FAULT-HARD-DISABLE] {main_path.relative_to(ROOT)}: missing Error_Handler")
        elif "BSP_Power_EmergencyDisablePwm()" not in body:
            errors.append(
                f"[FAULT-HARD-DISABLE] {main_path.relative_to(ROOT)}: Error_Handler must call BSP_Power_EmergencyDisablePwm()"
            )


def check_forbidden_tech_and_cubemx_markers(errors: list[str]) -> None:
    scan_dirs = [ROOT / "firmware" / sub for sub in ("foc", "servo", "bsp", "comm", "Core")]
    scan_dirs.append(ROOT / "common" / "can_proto")
    for sub_dir in scan_dirs:
        if not sub_dir.is_dir():
            continue
        for path in sorted(sub_dir.rglob("*")):
            if path.suffix not in {".c", ".h"}:
                continue
            lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
            for lineno, line in enumerate(lines, 1):
                for label, rx in FORBIDDEN_TECH_PATTERNS:
                    if rx.search(line):
                        errors.append(f"[TECH-POLICY] {path.relative_to(ROOT)}:{lineno}: forbidden {label}")
                if HUMAN_TODO_RE.search(line):
                    errors.append(f"[TODO-HUMAN] {path.relative_to(ROOT)}:{lineno}: unresolved hand-written marker")

    core_dir = ROOT / "firmware" / "Core"
    if core_dir.is_dir():
        for path in sorted(core_dir.rglob("*")):
            if path.suffix not in {".c", ".h"}:
                continue
            stack: list[tuple[str, int]] = []
            lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
            for lineno, line in enumerate(lines, 1):
                m = USER_CODE_RE.search(line)
                if not m:
                    continue
                kind, tag = m.group(1), m.group(2).strip()
                if kind == "BEGIN":
                    stack.append((tag, lineno))
                else:
                    if not stack or stack[-1][0] != tag:
                        errors.append(
                            f"[CUBEMX-USER-CODE] {path.relative_to(ROOT)}:{lineno}: unmatched USER CODE END '{tag}'"
                        )
                    else:
                        stack.pop()
            for tag, lineno in stack:
                errors.append(
                    f"[CUBEMX-USER-CODE] {path.relative_to(ROOT)}:{lineno}: unclosed USER CODE BEGIN '{tag}'"
                )


def strip_c_comments(text: str) -> str:
    no_block = BLOCK_COMMENT_RE.sub(lambda m: "\n" * m.group(0).count("\n"), text)
    return LINE_COMMENT_RE.sub("", no_block)


def check_isr_and_float_discipline(errors: list[str], module=None) -> None:
    app_path = ROOT / "firmware" / "servo" / "servo_app.c"
    if module in (None, "servo") and app_path.is_file():
        app_text = strip_c_comments(app_path.read_text(encoding="utf-8", errors="replace"))
        for isr_fn in ("Servo_App_OnAdcIrq", "Servo_App_OnBreakIrq"):
            body = extract_c_function_body(app_text, isr_fn)
            if body and "BSP_Uart_WriteBlocking" in body:
                errors.append(f"[ISR-SAFETY] {app_path.relative_to(ROOT)}: {isr_fn} must not call BSP_Uart_WriteBlocking")

    float_dirs = [ROOT / "firmware" / "foc", ROOT / "firmware" / "servo", ROOT / "common" / "can_proto"]
    for sub_dir in float_dirs:
        if module and sub_dir.name != ("can_proto" if module == "can" else module):
            continue
        if not sub_dir.is_dir():
            continue
        for path in sorted(sub_dir.glob("*.c")):
            cleaned = strip_c_comments(path.read_text(encoding="utf-8", errors="replace"))
            for lineno, line in enumerate(cleaned.splitlines(), 1):
                m = DOUBLE_MATH_RE.search(line)
                if m:
                    errors.append(
                        f"[FLOAT-ONLY] {path.relative_to(ROOT)}:{lineno}: double-precision math '{m.group(0)}' "
                        "(use *f variant)"
                    )


def check_git_hygiene_and_leaks(errors: list[str]) -> None:
    lic_path = ROOT / "LICENSE"
    if not lic_path.is_file():
        errors.append("[LICENSE] missing root LICENSE file")
    else:
        lic_txt = lic_path.read_text(encoding="utf-8", errors="replace")
        if "MIT License" not in lic_txt or "liucoder317" not in lic_txt:
            errors.append("[LICENSE] LICENSE must retain MIT License and copyright holder liucoder317")

    if not (ROOT / ".git").exists():
        return

    diff_drivers = subprocess.run(
        ["git", "-C", str(ROOT), "status", "--porcelain", "--", "firmware/Drivers"],
        capture_output=True,
        text=True,
        check=False,
    )
    if diff_drivers.returncode == 0 and diff_drivers.stdout.strip():
        errors.append(
            "[DRIVERS-PROTECT] firmware/Drivers/ has modifications (ST files & license headers must stay untouched)"
        )

    ls_res = subprocess.run(
        ["git", "-C", str(ROOT), "ls-files"],
        capture_output=True,
        text=True,
        check=False,
    )
    if ls_res.returncode != 0:
        errors.append(f"[GIT] git ls-files failed: {ls_res.stderr.strip()}")
        return

    private_leak_strings: list[str] = []
    if LOCAL_LEAK_PATTERNS_FILE.is_file():
        for raw_ln in LOCAL_LEAK_PATTERNS_FILE.read_text(encoding="utf-8", errors="replace").splitlines():
            pat = raw_ln.strip()
            if pat and not pat.startswith("#"):
                private_leak_strings.append(pat)

    for rel in ls_res.stdout.splitlines():
        rel_norm = rel.replace("\\", "/")
        if rel_norm in FORBIDDEN_TRACKED_PATHS or any(rel_norm.startswith(p) for p in FORBIDDEN_TRACKED_PREFIXES):
            errors.append(f"[TRACKED-FORBIDDEN] '{rel_norm}' must not be tracked in git")
            continue
        if rel_norm.lower().endswith(FORBIDDEN_ARTIFACT_SUFFIXES):
            errors.append(f"[TRACKED-ARTIFACT] build artifact '{rel_norm}' must not be tracked in git")
            continue

        if not private_leak_strings:
            continue
        fpath = ROOT / rel_norm
        if not fpath.is_file() or fpath.suffix.lower() not in {".c", ".h", ".md", ".ps1", ".py", ".txt"}:
            continue
        content = fpath.read_text(encoding="utf-8", errors="replace")
        for lineno, line in enumerate(content.splitlines(), 1):
            for secret in private_leak_strings:
                if secret.lower() in line.lower():
                    errors.append(f"[PRIVATE-LEAK] {rel_norm}:{lineno}: leaked private reference '{secret}'")


PUBLIC_FUNC_DECL_RE = re.compile(
    r"^(?:const\s+)?[A-Za-z_]\w*\s*\*?\s*([A-Z][A-Za-z0-9_]*)\s*\("
)


def check_public_header_doxygen(errors: list[str], module=None) -> None:
    scan_dirs = [ROOT / "firmware" / sub for sub in ("foc", "servo", "bsp", "comm")]
    scan_dirs.append(ROOT / "common" / "can_proto")
    for sub_dir in scan_dirs:
        if module and sub_dir.name not in (("can_proto", "bsp") if module == "can" else (module,)):
            continue
        if not sub_dir.is_dir():
            continue
        for path in sorted(sub_dir.glob("*.h")):
            if path.name == "board_cfg.h":
                continue
            lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
            in_block = False
            for idx, raw in enumerate(lines):
                s = raw.strip()
                if s.startswith("/*"):
                    if "*/" not in s:
                        in_block = True
                    continue
                if in_block:
                    if "*/" in s:
                        in_block = False
                    continue
                if (
                    not s
                    or s.startswith("#")
                    or s.startswith("//")
                    or s.startswith("typedef")
                    or s.startswith("extern")
                    or s.startswith("}")
                ):
                    continue
                m = PUBLIC_FUNC_DECL_RE.match(s)
                if not m:
                    continue
                j = idx - 1
                while j >= 0 and not lines[j].strip():
                    j -= 1
                has_brief = False
                if j >= 0 and lines[j].strip().endswith("*/"):
                    k = j
                    found_dox_start = False
                    while k >= 0:
                        if "@brief" in lines[k]:
                            has_brief = True
                        if "/*" in lines[k]:
                            found_dox_start = "/**" in lines[k]
                            break
                        k -= 1
                    has_brief = has_brief and found_dox_start
                if not has_brief:
                    errors.append(
                        f"[DOXYGEN] {path.relative_to(ROOT)}:{idx + 1}: "
                        f"public API '{m.group(1)}' missing /** @brief ... */ comment"
                    )


def check_cppcheck(errors: list[str], module=None) -> None:
    cppcheck_bin = shutil.which("cppcheck")
    if not cppcheck_bin:
        errors.append("[CPPCHECK] cppcheck not found in PATH")
        return

    cmd = [
        cppcheck_bin,
        "--error-exitcode=1",
        "--enable=warning,performance,portability",
        "--inline-suppr",
        "--std=c11",
        "--suppress=missingIncludeSystem",
        "-Ifirmware/foc",
        "-Ifirmware/servo",
        "-Ifirmware/bsp",
    ]
    targets = {
        "foc": ["firmware/foc"],
        "servo": ["firmware/servo"],
        "can": ["firmware/bsp/bsp_can_tx.c", "common/can_proto"],
    }
    for subdir in ("firmware/comm", "common/can_proto"):
        if (ROOT / subdir).is_dir():
            cmd.append("-I" + subdir)
    if module:
        cmd.extend(targets[module])
    else:
        cmd.extend(["firmware/foc", "firmware/servo", "firmware/bsp/bsp_can_tx.c"])
        for subdir in ("firmware/comm", "common/can_proto"):
            if (ROOT / subdir).is_dir():
                cmd.append(subdir)

    res = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True, check=False)
    if res.returncode != 0:
        detail = (res.stdout + "\n" + res.stderr).strip()
        errors.append(f"[CPPCHECK] static analysis failed:\n{detail}")


def main() -> int:
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--module", choices=("foc", "servo", "can"))
    module = parser.parse_args().module
    errors: list[str] = []
    check_layer_dependencies(errors, module)
    if not module:
        check_fault_hard_disable(errors)
        check_forbidden_tech_and_cubemx_markers(errors)
        check_git_hygiene_and_leaks(errors)
    check_isr_and_float_discipline(errors, module)
    check_public_header_doxygen(errors, module)
    check_cppcheck(errors, module)

    if errors:
        for err in errors:
            print(err, file=sys.stderr)
        print(f"[CHECK_REPO] FAILED ({len(errors)} issue(s))", file=sys.stderr)
        return 1

    if module:
        print(f"[PARTIAL] {module}: module checks only, not repository acceptance")
    else:
        print("[CHECK_REPO] PASSED (layers, fault hard-disable, policy, CubeMX markers, doxygen, hygiene, cppcheck)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
