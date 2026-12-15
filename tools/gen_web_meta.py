#!/usr/bin/env python3
"""把 params.json 里给上位机看的中文说明导成网页版 rmc 的元数据。

设备描述符必须是纯 ASCII（JointSDK 的解析器不支持 \\uXXXX），所以中文 brief /
require 进不了描述符；网页版在运行时另外取这份 JSON 做工具提示与危险动作标记。

用法：
    python tools/gen_web_meta.py                  # 写 tools/rmc/web/data/params_meta.json
    python tools/gen_web_meta.py --check          # 只校验是否最新（make check 用）
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

DEFAULT_OUT = Path("tools/rmc/web/data/params_meta.json")

# 会改变设备状态、需要二次确认的动作（其余动作只提示 require）
DANGER_RE = re.compile(
    r"(reboot|erase_config|reset_config|enter_bootloader|enter_dfu|factory|calibrate)",
    re.IGNORECASE,
)


def build(params_path: Path) -> bytes:
    data = json.loads(params_path.read_text(encoding="utf-8"))
    meta = {}
    for ep in data.get("endpoints", []):
        name = ep["name"]
        entry = {}
        if ep.get("brief"):
            entry["brief"] = ep["brief"]
        if ep.get("require"):
            entry["require"] = ep["require"]
        if ep.get("unit"):
            entry["unit"] = ep["unit"]
        if ep.get("persist"):
            entry["persist"] = True
        if ep.get("type") in ("void", "function") and DANGER_RE.search(name):
            entry["danger"] = True
        if entry:
            meta[name] = entry
    payload = {
        "generated_from": str(params_path.as_posix()),
        "count": len(meta),
        "meta": meta,
    }
    text = json.dumps(payload, ensure_ascii=False, sort_keys=True, separators=(",", ":")) + "\n"
    return text.encode("utf-8")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="生成网页版 rmc 的参数元数据")
    parser.add_argument("--params", default="params.json")
    parser.add_argument("--out", default=str(DEFAULT_OUT))
    parser.add_argument("--check", action="store_true", help="只校验，不写文件")
    args = parser.parse_args(argv)

    params_path = Path(args.params)
    out_path = Path(args.out)
    if not params_path.is_file():
        print("找不到 %s（在仓库根目录运行）" % params_path, file=sys.stderr)
        return 2

    desired = build(params_path)
    if args.check:
        if not out_path.is_file():
            print("%s 不存在：运行 make web-meta" % out_path, file=sys.stderr)
            return 1
        if out_path.read_bytes() != desired:
            print("%s 过期：运行 make web-meta（params.json 改过）" % out_path, file=sys.stderr)
            return 1
        print("%s 是最新的" % out_path)
        return 0

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(desired)
    print("已写入 %s（%d 条）" % (out_path, json.loads(desired)["count"]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
