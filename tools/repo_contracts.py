#!/usr/bin/env python3
"""Executable contracts for rules that used to live in AGENTS.md prose.

Each check is intentionally small and deterministic.  `make check` runs this
script, so a rule that is listed here regresses as a failing check instead of
as a paragraph that future agents may or may not read.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parent.parent
CORE_SRC = ROOT / "Core" / "Src"
CORE_INC = ROOT / "Core" / "Inc"


class ContractFailure(Exception):
    pass


def text(rel: str) -> str:
    return (ROOT / rel).read_text(encoding="utf-8")


def rel(path: Path) -> str:
    return path.relative_to(ROOT).as_posix()


def makefile_var(source: str, name: str) -> str:
    match = re.search(
        r"(?m)^" + re.escape(name) + r"[ \t]*=[ \t]*((?:[^\n]*\\\n)*[^\n]*)",
        source,
    )
    if not match:
        raise ContractFailure("Makefile: missing %s" % name)
    return match.group(1).replace("\\\n", " ")


def expand_sources(value: str, canopen_sources: list[str]) -> list[str]:
    result: list[str] = []
    value = re.sub(
        r"\$\(wildcard\s+([^)]+)\)",
        lambda match: " ".join(
            rel(path) for path in sorted(ROOT.glob(match.group(1)))
        ),
        value,
    )
    for token in value.split():
        if token == "$(CANOPEN_SOURCES)":
            result.extend(canopen_sources)
        elif token.startswith("$"):
            raise ContractFailure("Makefile: unsupported source token %s" % token)
        else:
            result.append(token.replace("\\", "/"))
    return result


def strip_c(source: str) -> str:
    """Remove comments and literals, preserving line structure."""
    out: list[str] = []
    i = 0
    n = len(source)
    while i < n:
        ch = source[i]
        nxt = source[i + 1] if i + 1 < n else ""
        if ch == "/" and nxt == "/":
            i += 2
            while i < n and source[i] != "\n":
                i += 1
        elif ch == "/" and nxt == "*":
            i += 2
            while i + 1 < n and not (source[i] == "*" and source[i + 1] == "/"):
                if source[i] == "\n":
                    out.append("\n")
                i += 1
            i += 2
        elif ch in ('"', "'"):
            quote = ch
            out.append(quote)
            i += 1
            while i < n:
                if source[i] == "\\":
                    i += 2
                    continue
                if source[i] == quote:
                    out.append(quote)
                    i += 1
                    break
                if source[i] == "\n":
                    out.append("\n")
                i += 1
        else:
            out.append(ch)
            i += 1
    return "".join(out)


def function_body(code: str, name: str) -> str:
    """Return the body of a C function definition (code already stripped)."""
    for match in re.finditer(r"\b" + re.escape(name) + r"\s*\(", code):
        i = match.end()
        parens = 1
        while i < len(code) and parens:
            if code[i] == "(":
                parens += 1
            elif code[i] == ")":
                parens -= 1
            i += 1
        while i < len(code) and code[i].isspace():
            i += 1
        if i >= len(code) or code[i] != "{":
            continue
        start = i + 1
        depth = 1
        i += 1
        while i < len(code) and depth:
            if code[i] == "{":
                depth += 1
            elif code[i] == "}":
                depth -= 1
            i += 1
        if depth == 0:
            return code[start : i - 1]
    raise ContractFailure("C source: function definition not found: %s" % name)


KEYWORDS = {
    "if",
    "else",
    "for",
    "while",
    "do",
    "switch",
    "case",
    "return",
    "sizeof",
    "defined",
    "_Static_assert",
}


def calls_in(body: str) -> list[str]:
    return [
        name
        for name in re.findall(r"\b([A-Za-z_]\w*)\s*\(", body)
        if name not in KEYWORDS
    ]


def normalize_project_path(path: str) -> str:
    return path.replace("\\", "/").removeprefix("../")


def check_source_parity() -> list[str]:
    makefile = text("Makefile")
    canopen = makefile_var(makefile, "CANOPEN_SOURCES").split()
    c_sources = expand_sources(makefile_var(makefile, "C_SOURCES"), canopen)
    make_set = {normalize_project_path(item) for item in c_sources}

    tree = ET.parse(ROOT / "Keil" / "robot_mc.uvprojx")
    keil_set = {
        normalize_project_path(element.text.strip())
        for element in tree.iter()
        if element.tag == "FilePath"
        and element.text
        and element.text.strip().lower().endswith(".c")
    }

    issues = []
    missing_keil = sorted(make_set - keil_set)
    missing_make = sorted(keil_set - make_set)
    if missing_keil:
        issues.append("Makefile compiles files absent from Keil: " + ", ".join(missing_keil))
    if missing_make:
        issues.append("Keil compiles files absent from Makefile: " + ", ".join(missing_make))

    includes = set(
        normalize_project_path(token[2:])
        for token in makefile_var(makefile, "C_INCLUDES").split()
        if token.startswith("-I")
    )
    include_path = None
    for element in tree.iter():
        if element.tag == "IncludePath" and element.text and element.text.strip():
            include_path = element.text.strip()
            break
    if include_path is None:
        issues.append("Keil project has no IncludePath entry")
    else:
        keil_includes = {
            normalize_project_path(item)
            for item in include_path.split(";")
            if item.strip()
        }
        if includes - keil_includes:
            issues.append(
                "Makefile include paths absent from Keil: "
                + ", ".join(sorted(includes - keil_includes))
            )
    return issues


def check_legacy_removed() -> list[str]:
    issues = []
    forbidden_paths = [
        "motorcontrol.ioc",
        ".cproject",
        ".project",
        ".mxproject",
        "Core/Inc/stm32f4xx_hal_conf.h",
        "Drivers/CMSIS/device/startup/startup_n32h473_EWARM.s",
        "STM32F446RETX_FLASH.ld",
        "STM32F446RETX_RAM.ld",
    ]
    for path in forbidden_paths:
        if (ROOT / path).exists():
            issues.append("deleted upstream file restored: %s" % path)

    banned = [
        r"\bHAL_[A-Za-z0-9_]+\b",
        r"\bstm32f4[A-Za-z0-9_]*\b",
        r"\bDRV8323\b",
        r"\bdrv_enable_gd\b",
        r"\bdrv_disable_gd\b",
        r"\bTIM1\s*->\s*BDTR\b",
    ]
    for path in sorted(CORE_SRC.glob("*.c")) + sorted(CORE_INC.glob("*.h")):
        code = strip_c(path.read_text(encoding="utf-8", errors="replace"))
        for pattern in banned:
            found = re.search(pattern, code, flags=re.IGNORECASE if "stm32" in pattern else 0)
            if found:
                issues.append("%s: active legacy symbol %r" % (rel(path), found.group(0)))
    return issues


def check_isr_contract() -> list[str]:
    issues = []
    it_source = strip_c(text("Core/Src/n32h47x_48x_it.c"))
    handler = function_body(it_source, "ATIM1_UP_IRQHandler")
    calls = calls_in(handler)
    expected = [
        "ps_start_read",
        "IWDG_ReloadKey",
        "analog_sample",
        "check_faults",
        "ps_finish_sample",
        "ps_update_pll",
        "run_fsm",
        "can_tx_rx",
    ]
    positions = []
    for name in expected:
        if name not in calls:
            issues.append("ATIM1_UP_IRQHandler: missing call %s" % name)
        else:
            positions.append(calls.index(name))
    if positions != sorted(positions):
        issues.append("ATIM1_UP_IRQHandler: required call order changed")

    isr_functions = {
        "run_fsm": ("Core/Src/fsm.c",),
        "analog_sample": ("Core/Src/foc.c",),
        "check_faults": ("Core/Src/foc.c",),
        "commutate": ("Core/Src/foc.c",),
        "motion_control": ("Core/Src/motion.c",),
        "ps_sample": ("Core/Src/position_sensor.c",),
        "can_tx_rx": ("Core/Src/n32h47x_48x_it.c",),
        "can_busoff_service": ("Core/Src/can.c",),
    }
    banned = {
        "printf",
        "myprintf",
        "fprintf",
        "sprintf",
        "snprintf",
        "puts",
        "putchar",
        "save_preferences",
        "preference_writer_save",
        "preference_writer_erase",
        "FLASH_EraseOnePage",
        "FLASH_ProgramdoubleWord",
        "HAL_Delay",
    }
    cache: dict[str, str] = {}
    for name, paths in isr_functions.items():
        for path in paths:
            if path not in cache:
                cache[path] = strip_c(text(path))
            body = function_body(cache[path], name)
            for call in calls_in(body):
                if call in banned or call.startswith("FLASH_Program"):
                    issues.append("%s (%s): slow/non-ISR call %s" % (name, path, call))

    fault_body = function_body(it_source, "fault_shutdown")
    fault_calls = calls_in(fault_body)
    allowed_intrinsics = {"__NOP", "__DSB", "__ISB", "__DMB"}
    extra = [call for call in fault_calls if call not in allowed_intrinsics]
    if extra:
        issues.append(
            "fault_shutdown must be register-writes-only; found calls: "
            + ", ".join(extra)
        )
    if "ATIM1->BKDT" not in fault_body:
        issues.append("fault_shutdown no longer gates off ATIM1 via BKDT")
    return issues


def check_dfu_gate_pins_safe() -> list[str]:
    """进入 DFU / OpenBootloader 前必须把六路预驱输入主动拉低。"""
    issues = []
    hw = strip_c(text("Core/Inc/hw_config.h"))
    expected = {
        "GHS_U_Pin": "GPIO_PIN_8",
        "GHS_V_Pin": "GPIO_PIN_9",
        "GHS_W_Pin": "GPIO_PIN_10",
        "GLS_U_Pin": "GPIO_PIN_13",
        "GLS_V_Pin": "GPIO_PIN_14",
        "GLS_W_Pin": "GPIO_PIN_15",
        "GHS_GPIO_Port": "GPIOA",
        "GLS_U_GPIO_Port": "GPIOB",
        "GLS_VW_GPIO_Port": "GPIOB",
    }
    for name, value in expected.items():
        match = re.search(
            r"(?m)^#define\s+" + re.escape(name) + r"\s+(\S+)", hw
        )
        if not match or match.group(1) != value:
            issues.append("gate pin mapping changed: %s (want %s)" % (name, value))

    gpio = strip_c(text("Core/Src/gpio.c"))
    helper = function_body(gpio, "gate_driver_pins_pull_low")
    for pin in ("GHS_U_Pin", "GHS_V_Pin", "GHS_W_Pin",
                "GLS_U_Pin", "GLS_V_Pin", "GLS_W_Pin"):
        if pin not in helper:
            issues.append("gate_driver_pins_pull_low does not drive %s" % pin)
    for token in ("GPIO_MODE_OUTPUT_PP", "GPIO_ResetBits"):
        if token not in helper:
            issues.append("gate_driver_pins_pull_low missing %s" % token)

    gpio_init = function_body(gpio, "MX_GPIO_Init")
    for legacy in ("RM_EN", "MUX1"):
        if legacy in gpio_init:
            issues.append("MX_GPIO_Init still touches legacy %s (gate pin)" % legacy)
    if not re.search(r"\bgate_driver_pins_pull_low\s*\(", gpio_init):
        issues.append("MX_GPIO_Init does not pull gate pins low before PWM init")

    fsm = strip_c(text("Core/Src/fsm.c"))
    slow = function_body(fsm, "run_fsm_slow")
    for flag in ("dfu_pending", "bootloader_pending"):
        pattern = (
            r"if\s*\(\s*fsmstate->" + flag
            + r"\s*\)\s*\{[^{}]*gate_driver_pins_pull_low\s*\("
        )
        if not re.search(pattern, slow):
            issues.append("%s reset path does not pull gate pins low" % flag)
    if "NVIC_SystemReset" in function_body(fsm, "update_fsm"):
        issues.append("update_fsm still resets directly (must use pending path)")

    main = strip_c(text("Core/Src/main.c"))
    if not re.search(
        r"\bgate_driver_pins_pull_low\s*\(", function_body(main, "Jump_To_BOOT")
    ):
        issues.append("Jump_To_BOOT does not pull gate pins low before jumping")

    can_mit = strip_c(text("Core/Src/can_mit.c"))
    if "NVIC_SystemReset" in can_mit:
        issues.append("legacy CAN DFU path resets directly from the control ISR")
    if not re.search(r"state\s*\.\s*dfu_pending\s*=\s*1", can_mit):
        issues.append("legacy CAN DFU path does not use dfu_pending")
    return issues


def check_flash_ownership() -> list[str]:
    issues = []
    allowed = {"Core/Src/preference_writer.c", "Core/Src/flash_writer.c"}
    for path in sorted(CORE_SRC.glob("*.c")):
        code = strip_c(path.read_text(encoding="utf-8", errors="replace"))
        if re.search(r"\bFLASH_(?:Erase|Program)[A-Za-z0-9_]*\s*\(", code):
            if rel(path) not in allowed:
                issues.append("%s accesses flash directly" % rel(path))

    prefs = strip_c(text("Core/Src/preference_writer.c"))
    save = function_body(prefs, "preference_writer_save")
    if "IWDG_ReloadKey" not in save:
        issues.append("preference_writer_save: watchdog is not kicked")
    if "__disable_irq" not in save:
        issues.append("preference_writer_save: interrupts are not masked")
    return issues


def check_host_tests_wired() -> list[str]:
    issues = []
    makefile = text("Makefile")
    for path in sorted((ROOT / "tools").glob("test_*.c")):
        if path.name not in makefile:
            issues.append("%s is not wired into a Makefile target" % rel(path))
    for path in sorted((ROOT / "tools").glob("test_*.py")):
        if path.name not in makefile:
            issues.append("%s is not wired into a Makefile target" % rel(path))
    return issues


def check_memory_layout() -> list[str]:
    issues = []
    linker = text("N32H473CE_FLASH.ld")
    scatter = text("Keil/ODrive_N32.sct")
    system = text("Core/Src/system_n32h47x_48x.c")
    prefs = text("Core/Src/preference_writer.c")

    def region(source: str, name: str) -> tuple[int, int]:
        match = re.search(
            r"\b"
            + re.escape(name)
            + r"\s*\([^)]*\)\s*:\s*ORIGIN\s*=\s*(0x[0-9A-Fa-f]+),\s*LENGTH\s*=\s*(0x[0-9A-Fa-f]+)",
            source,
        )
        if not match:
            raise ContractFailure("linker: missing region %s" % name)
        return int(match.group(1), 16), int(match.group(2), 16)

    flash = region(linker, "FLASH")
    ram = region(linker, "RAM")
    noinit = region(linker, "NOINIT")

    def scatter_region(pattern: str) -> tuple[int, int]:
        match = re.search(pattern, scatter)
        if not match:
            raise ContractFailure("scatter: missing region pattern %s" % pattern)
        return int(match.group(1), 16), int(match.group(2), 16)

    irom = scatter_region(r"LR_IROM1\s+(0x[0-9A-Fa-f]+)\s+(0x[0-9A-Fa-f]+)")
    erom = scatter_region(r"ER_IROM1\s+(0x[0-9A-Fa-f]+)\s+(0x[0-9A-Fa-f]+)")
    sram = scatter_region(r"RW_IRAM1\s+(0x[0-9A-Fa-f]+)\s+(0x[0-9A-Fa-f]+)")
    snoinit = scatter_region(r"RW_IRAM3\s+(0x[0-9A-Fa-f]+)\s+UNINIT\s+(0x[0-9A-Fa-f]+)")

    if len({flash, irom, erom}) != 1:
        issues.append("linker/scatter app region differs: %r %r %r" % (flash, irom, erom))
    if flash[0] != 0x08008000:
        issues.append("app origin is not 0x08008000: %#x" % flash[0])
    if flash[0] + flash[1] != 0x0807C000:
        issues.append("app end is not the first config page (0x0807C000)")
    if ram != sram:
        issues.append("linker/scatter RAM region differs: %r %r" % (ram, sram))
    if noinit != snoinit:
        issues.append("linker/scatter NO_INIT region differs: %r %r" % (noinit, snoinit))
    if noinit != (0x20023FF0, 0x10):
        issues.append("NO_INIT region is not 0x20023FF0/16 bytes: %r" % (noinit,))

    vector = re.search(r"#define\s+VECT_TAB_OFFSET\s+(0x[0-9A-Fa-f]+)U?", system)
    if not vector or int(vector.group(1), 16) != flash[0] - 0x08000000:
        issues.append("VECT_TAB_OFFSET does not match app origin")

    sectors = re.search(
        r"sector_addr\[\s*N_SECTORS\s*\]\s*=\s*\{\s*(0x[0-9A-Fa-f]+)\s*,\s*(0x[0-9A-Fa-f]+)\s*\}",
        prefs,
    )
    if not sectors or (int(sectors.group(1), 16), int(sectors.group(2), 16)) != (
        0x0807C000,
        0x0807E000,
    ):
        issues.append("preference_writer sector addresses changed")
    if ".bss.NO_INIT" not in linker or ".bss.NO_INIT" not in scatter:
        issues.append("NO_INIT section is not linked in both linker and scatter files")
    if ".bss.NO_INIT" not in text("Core/Src/main.c"):
        issues.append("_reboot_cookie no longer uses .bss.NO_INIT")
    if "BOOTLOADER_MAGIC_VALUE" not in text("Core/Inc/main.h"):
        issues.append("BOOTLOADER_MAGIC_VALUE missing")
    return issues


def check_canopen_contract() -> list[str]:
    issues = []
    config = strip_c(text("Core/Inc/CO_driver_target.h"))
    if not re.search(r"#\s*define\s+CO_USE_GLOBALS\b", config):
        issues.append("CANopenNode must use static globals (CO_USE_GLOBALS)")
    zero = [
        "HB_CONS",
        "NODE_GUARDING",
        "SDO_CLI",
        "TIME",
        "LSS",
        "LEDS",
        "GFC",
        "SRDO",
        "GTW",
        "TRACE",
        "STORAGE",
    ]
    for name in zero:
        match = re.search(
            r"#\s*define\s+CO_CONFIG_" + name + r"\s+\(?0\)?",
            config,
        )
        if not match:
            issues.append("CO_CONFIG_%s is no longer explicitly disabled" % name)
    for name in ("NMT", "EM", "SDO_SRV", "SYNC", "PDO"):
        if not re.search(r"#\s*define\s+CO_CONFIG_" + name + r"\s+", config):
            issues.append("CO_CONFIG_%s missing" % name)
    if "CO_CONFIG_PDO_OD_IO_ACCESS" not in config:
        issues.append("CO_CONFIG_PDO_OD_IO_ACCESS must stay enabled")

    manifest_path = ROOT / "tools" / "canopen_vendor.sha256"
    if not manifest_path.exists():
        issues.append("missing tools/canopen_vendor.sha256")
        return issues
    entries: dict[str, str] = {}
    for line in manifest_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        digest, path = line.split(None, 1)
        entries[path.strip()] = digest
    vendor_root = ROOT / "third_party" / "CANopenNode"
    actual = {
        rel(path): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(vendor_root.rglob("*"))
        if path.is_file() and (path.suffix in {".c", ".h"} or path.name == "LICENSE")
    }
    for path in sorted(set(entries) - set(actual)):
        issues.append("vendored file missing: %s" % path)
    for path in sorted(set(actual) - set(entries)):
        issues.append("unexpected vendored file: %s" % path)
    for path in sorted(set(entries) & set(actual)):
        if entries[path] != actual[path]:
            issues.append("vendored file modified: %s" % path)
    return issues


def check_agent_instructions() -> list[str]:
    issues = []
    agents_path = ROOT / "AGENTS.md"
    if not agents_path.exists():
        return ["AGENTS.md is missing"]
    raw = agents_path.read_text(encoding="utf-8")
    if len(raw.encode("utf-8")) > 12000:
        issues.append(
            "AGENTS.md is %d bytes; cap is 12000 (use docs/ or executable checks)"
            % len(raw.encode("utf-8"))
        )

    makefile = text("Makefile")
    targets = set(re.findall(r"(?m)^([A-Za-z0-9_.-]+):", makefile))
    for match in re.finditer(r"\bmake\s+([A-Za-z0-9_.-]+)\b(?!\s*=)", raw):
        token = match.group(1)
        if token not in targets:
            issues.append("AGENTS.md references unknown make target: %s" % token)

    for match in re.finditer(r"`([^`\n]+)`", raw):
        token = match.group(1).strip()
        if token.startswith(("Core/", "Drivers/", "tools/", "docs/", "canopen/", "third_party/", "Keil/")):
            if any(char in token for char in " {}*:<>|"):
                continue
            if not (ROOT / token).exists():
                issues.append("AGENTS.md references missing path: %s" % token)
    return issues


def check_text_links() -> list[str]:
    """Relative markdown links in the agent docs must resolve."""
    issues = []
    docs = [
        ROOT / "AGENTS.md",
        ROOT / "README.md",
        ROOT / "docs" / "README.md",
        ROOT / "docs" / "DEV.md",
        ROOT / "docs" / "USER.md",
        ROOT / "tools" / "rmc" / "README.md",
        ROOT / "tools" / "rmc" / "web" / "README.md",
        ROOT / "tools" / "lerobot_robot_cyberbeast" / "README.md",
        ROOT / "tools" / "agent_audit" / "README.md",
    ]
    for path in docs:
        if not path.exists():
            continue
        source = path.read_text(encoding="utf-8")
        for match in re.finditer(r"\[[^\]]+\]\(([^)]+)\)", source):
            target = match.group(1).split("#", 1)[0]
            if not target or "://" in target or target.startswith("mailto:"):
                continue
            if not (path.parent / target).exists():
                issues.append("%s: broken link %s" % (rel(path), target))
    return issues


def check_docs_versions() -> list[str]:
    issues = []
    main = text("Core/Inc/main.h")
    hw = text("Core/Inc/hw_config.h")

    def macro(source: str, name: str) -> str:
        match = re.search(r"(?m)^#define\s+" + re.escape(name) + r"\s+(\S+)", source)
        if not match:
            raise ContractFailure("missing macro %s" % name)
        return match.group(1)

    fw = "%s.%s.%s" % (
        macro(main, "FW_VERSION_MAJOR"),
        macro(main, "FW_VERSION_MINOR"),
        macro(main, "FW_VERSION_REVISION"),
    )
    unreleased = macro(main, "FW_VERSION_UNRELEASED")
    hw_version = "%s.%s.%s" % (
        macro(hw, "HW_VERSION_MAJOR"),
        macro(hw, "HW_VERSION_MINOR"),
        macro(hw, "HW_VERSION_VARIANT"),
    )
    protocol = macro(text("Core/Inc/endpoint.h"), "EP_PROTOCOL_VERSION")
    schema = macro(text("Core/Inc/prefs_codec.h"), "PREFS_SCHEMA").rstrip("u")
    od = json.loads(text("canopen/od.json"))
    eds = od["device"]["eds_version"]
    params = json.loads(text("params.json"))
    visible = sum(1 for item in params["endpoints"] if not item.get("hidden"))
    crc_match = re.search(
        r"endpoint_json_crc\s*=\s*0x([0-9A-Fa-f]+)", text("Core/Src/endpoint_defs.c")
    )
    if not crc_match:
        raise ContractFailure("endpoint_defs.c: endpoint_json_crc missing")
    crc = int(crc_match.group(1), 16)

    readme = text("docs/README.md")
    expected = [
        "| 固件 | `%s`（`UNRELEASED=%s`" % (fw, unreleased),
        "| 硬件 | `%s`" % hw_version,
        "| CANopen EDS | `%s`" % eds,
        "| endpoint 协议 | `%s`" % protocol,
        "| 配置记录 schema | `%s`" % schema,
    ]
    for needle in expected:
        if needle not in readme:
            issues.append("docs/README.md is missing/stale: %s" % needle)

    rmc_version = re.search(
        r'__version__\s*=\s*"([^"]+)"', text("tools/rmc/rmc/version.py")
    )
    if not rmc_version:
        issues.append("tools/rmc/rmc/version.py: __version__ not found")
    else:
        rmc = rmc_version.group(1)
        rmc_readme = text("tools/rmc/README.md")
        if ("rmc %s — " % rmc) not in rmc_readme:
            issues.append("tools/rmc/README.md: shell version is stale")
        if ("fw=%s.%s" % (fw, unreleased)) not in rmc_readme:
            issues.append("tools/rmc/README.md: fw example is stale")
        web_readme = text("tools/rmc/web/README.md")
        if ("fw %s.%s" % (fw, unreleased)) not in web_readme:
            issues.append("tools/rmc/web/README.md: fw example is stale")
        if ("hw %s" % hw_version) not in web_readme:
            issues.append("tools/rmc/web/README.md: hw example is stale")
        count_text = "%d endpoints | CRC 0x%04X" % (visible, crc)
        if count_text not in rmc_readme:
            issues.append("tools/rmc/README.md: endpoint/CRC example is stale")
        web_count = "%d 个 endpoint，CRC 0x%04X" % (visible, crc)
        if web_count not in web_readme:
            issues.append("tools/rmc/web/README.md: endpoint/CRC example is stale")
    return issues


CHECKS = {
    "source-parity": check_source_parity,
    "legacy-removed": check_legacy_removed,
    "isr-contract": check_isr_contract,
    "dfu-gate-pins": check_dfu_gate_pins_safe,
    "flash-ownership": check_flash_ownership,
    "host-tests-wired": check_host_tests_wired,
    "memory-layout": check_memory_layout,
    "canopen-contract": check_canopen_contract,
    "agent-instructions": check_agent_instructions,
    "text-links": check_text_links,
    "docs-versions": check_docs_versions,
}


def refresh_vendor_manifest() -> None:
    vendor_root = ROOT / "third_party" / "CANopenNode"
    lines = []
    for path in sorted(vendor_root.rglob("*")):
        if path.is_file() and (path.suffix in {".c", ".h"} or path.name == "LICENSE"):
            lines.append(
                "%s  %s"
                % (hashlib.sha256(path.read_bytes()).hexdigest(), rel(path))
            )
    (ROOT / "tools" / "canopen_vendor.sha256").write_text(
        "\n".join(lines) + "\n", encoding="utf-8"
    )


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--refresh-vendor-manifest",
        action="store_true",
        help="rewrite tools/canopen_vendor.sha256 after an intentional re-vendor",
    )
    parser.add_argument("--list", action="store_true", help="list check names")
    args = parser.parse_args(argv)
    if args.list:
        print("\n".join(CHECKS))
        return 0
    if args.refresh_vendor_manifest:
        refresh_vendor_manifest()
        print("tools/canopen_vendor.sha256 refreshed")
        return 0

    failed = False
    for name, check in CHECKS.items():
        try:
            issues = check()
        except ContractFailure as exc:
            issues = [str(exc)]
        if issues:
            failed = True
            print("FAIL %s" % name)
            for issue in issues:
                print("  - %s" % issue)
        else:
            print("ok   %s" % name)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
