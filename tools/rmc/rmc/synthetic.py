"""合成描述符：给没有 JSON 描述符的协议（LEGACY / CANopen）用。

`Device` 只要求 link 提供 `fetch_descriptor()` / `read_value()` /
`write_value()` / `call_action()`；描述符本身是一份 JSON 列表。这里把
Python 里定义的端点表变成同样的 JSON，并算好 CRC16，于是 `tree/get/set/
monitor/backup/restore` 和 shell 的 `m0.xxx` 都能直接复用。

端点表里的 `_` 前缀字段（`_src` / `_action` / `_alias`）只给 link 用，
不会写进描述符。
"""

import json

from .protocol import crc16, type_size


def public_entry(entry):
    """去掉内部字段，只留描述符认得的键。"""
    return {key: value for key, value in entry.items() if not key.startswith("_")}


class DescriptorLink(object):
    """合成描述符的公共部分。子类实现 read/write/call 与 describe()。"""

    is_can = True

    def __init__(self, entries):
        self.entries = entries
        self.by_id = {entry["id"]: entry for entry in entries}
        self.raw = json.dumps([public_entry(entry) for entry in entries],
                              separators=(",", ":"), ensure_ascii=True).encode("ascii")
        self.crc = crc16(self.raw)

    def fetch_descriptor(self):
        return self.raw

    def describe(self):
        return "synthetic"

    def close(self):
        pass


def endpoint(ep_id, name, type_name, access, **meta):
    entry = {"id": ep_id, "name": name, "type": type_name, "access": access}
    entry.update(meta)
    return entry


def action(ep_id, name, action_name):
    return {"id": ep_id, "name": name, "type": "function", "access": "w",
            "_action": action_name}


def value_size(entry):
    return type_size(entry["type"])


__all__ = ["DescriptorLink", "public_entry", "endpoint", "action", "value_size"]
