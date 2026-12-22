#!/usr/bin/env python3
"""Generate the CANopenNode v4 object dictionary and the matching EDS.

Source of truth: canopen/od.json.  Outputs (all committed):

    Core/Inc/OD.h
    Core/Src/OD.c
    canopen/robot_mc.eds

Run after editing od.json:

    make canopen            # regenerate
    make canopen-check      # verify the committed files are current

od.json schema
--------------
One entry per sub-index, grouped by ``index``::

    {"index": 0x6040, "sub": 0, "name": "controlword",
     "type": "uint16", "access": "rw", "pdo": "rpdo", "default": 0}

    * ``count`` (with sub 0) declares an ARRAY; sub-index 0 becomes the count.
    * several entries with the same index declare a RECORD; sub-index 0
      becomes the highest sub-index.
    * optional ``object_name`` on a RECORD/ARRAY entry overrides the EDS
      section's ParameterName (the generated C identifiers still use ``name``).
    * optional ``note`` is emitted as a ``;`` comment in the EDS before that
      entry's section; used to document fixed-unit / unsupported-object rules.
    * optional ``eds_default`` overrides only the EDS DefaultValue (the runtime
      OD default stays ``default``); used for ``$NODEID+...`` COB-IDs.
    * ``type``: uint8/uint16/uint32/int8/int16/int32/real32/string
      (``string`` needs ``len``).
    * ``access``: ro / rw / wo / const.
    * ``pdo``: omitted | "tpdo" | "rpdo" | "both"  -> mapping whitelist.

Storage of the value, three mutually exclusive kinds:

    * default            - a variable inside the generated ``OD_RAM`` struct.
    * ``"ref": "VEL_GAIN"`` - points straight at an existing firmware
      variable/macro (no RAM copy, no glue code).
    * ``"io": true``     - application callback; the generated code exposes
      ``OD_ext_H<index>`` for ``OD_extension_init()`` (see canopen_app.c).

Device metadata (``od["device"]``) also drives the EDS header and identity:
``eds_version`` (SemVer, required), ``eds_date`` / ``eds_creation_date``
(ISO dates), and ``revision`` (also substituted for ``@DEVICE_REVISION@``
in defaults, keeping EDS ``RevisionNumber`` and OD ``0x1018:03`` in sync).

CANopenNode notes
-----------------
* ``OD.c`` must ``#define OD_DEFINITION`` before including
  ``301/CO_ODinterface.h`` (the OD definition types are guarded by it).
* ``ODA_TPDO`` / ``ODA_RPDO`` are only set for whitelisted entries; mapping
  anything else is rejected by the stack with abort 0x06040041.
"""

import argparse
import datetime
import json
import os
import re
import sys

TYPE_INFO = {
    "uint8": ("uint8_t", 1, "0x0005"),
    "uint16": ("uint16_t", 2, "0x0006"),
    "uint32": ("uint32_t", 4, "0x0007"),
    "int8": ("int8_t", 1, "0x0002"),
    "int16": ("int16_t", 2, "0x0003"),
    "int32": ("int32_t", 4, "0x0004"),
    "real32": ("float32_t", 4, "0x0008"),
    "string": ("char", 1, "0x0009"),
}

ACCESS_BITS = {"ro": "ODA_SDO_R", "const": "ODA_SDO_R", "rw": "ODA_SDO_RW", "wo": "ODA_SDO_WR"}
ACCESS_EDS = {"ro": "ro", "const": "const", "rw": "rw", "wo": "wo"}

OBJECT_COUNTERS = [
    ("NMT", 1),
    ("EM", 1),
    ("SYNC", 1),
    ("SYNC_PROD", 1),
    ("EM_PROD", 1),
    ("HB_PROD", 1),
    ("HB_CONS", 0),
    ("SDO_SRV", 1),
    ("SDO_CLI", 0),
    ("TIME", 0),
    ("STORAGE", 0),
]


def c_name(text):
    return re.sub(r"[^A-Za-z0-9_]", "_", text)


def type_size(entry):
    if entry["type"] == "string":
        return int(entry.get("len", 8))
    return TYPE_INFO[entry["type"]][1]


def attr_of(entry):
    bits = [ACCESS_BITS[entry.get("access", "ro")]]
    if entry["type"] == "string":
        bits.append("ODA_STR")
    elif type_size(entry) > 1:
        bits.append("ODA_MB")
    pdo = entry.get("pdo", "")
    if pdo in ("tpdo", "both"):
        bits.append("ODA_TPDO")
    if pdo in ("rpdo", "both"):
        bits.append("ODA_RPDO")
    return " | ".join(bits)


def storage_of(entry):
    if entry.get("ref"):
        return "ref"
    return "ram"


def has_io(entry):
    return bool(entry.get("io"))


def group(entries):
    by_index = {}
    order = []
    for e in entries:
        idx = int(e["index"])
        if idx not in by_index:
            by_index[idx] = []
            order.append(idx)
        by_index[idx].append(e)

    groups = []
    for idx in order:
        subs = sorted(by_index[idx], key=lambda x: int(x.get("sub", 0)))
        if len(subs) == 1 and int(subs[0].get("sub", 0)) == 0:
            groups.append((idx, "ARRAY", subs) if int(subs[0].get("count", 0)) > 0 else (idx, "VAR", subs))
        else:
            groups.append((idx, "RECORD", subs))
    return groups


def max_sub(groups_subs):
    return max(int(e["sub"]) for e in groups_subs)


def object_name_of(subs):
    """EDS 对象级 ParameterName：优先用显式的 object_name，否则沿用首个子索引名。"""
    for e in subs:
        if e.get("object_name"):
            return e["object_name"]
    return subs[0]["name"]


def sub0_value(idx, subs):
    """sub0 的语义：PDO 映射记录 = 有效映射条目数（CiA 301），其余 RECORD = 最高子索引。

    0x1600/0x1A00 这类对象在 od.json 里固定声明 8 个条目（主站要能重映射到 8 项），
    但默认只有 2~3 项非零；把 sub0 写成 8 会让"读 sub0 再逐条读"的主站读到 5 个
    无效条目，EDS 检查器也会报 HighestSubIndex 与内容不符。"""
    if (0x1600 <= idx <= 0x17FF) or (0x1A00 <= idx <= 0x1BFF):
        return sum(1 for e in subs if int(str(e.get("default", 0)), 0) != 0)
    return max_sub(subs)


# --------------------------------------------------------------------------- OD.h


def emit_header(od, groups):
    out = ["/*\n * OD.h - CANopen object dictionary (generated by tools/gen_canopen_od.py)\n"
           " *\n * Source of truth: canopen/od.json.  Do not edit this file by hand.\n */\n\n",
           "#ifndef OD_H\n#define OD_H\n\n",
           "#include <stdint.h>\n",
           '#include "301/CO_ODinterface.h"\n',
           '#include "CO_driver_target.h"\n\n',
           "/*******************************************************************************\n"
           "    Counters of OD objects\n"
           "*******************************************************************************/\n"]

    for name, value in OBJECT_COUNTERS:
        out.append("#define OD_CNT_%s %d\n" % (name, value))
    out.append("#define OD_CNT_RPDO %d\n" % len([g for g in groups if 0x1400 <= g[0] <= 0x15FF]))
    out.append("#define OD_CNT_TPDO %d\n" % len([g for g in groups if 0x1800 <= g[0] <= 0x19FF]))

    out.append("\n/*******************************************************************************\n"
               "    Sizes of OD arrays\n"
               "*******************************************************************************/\n")
    for idx, kind, subs in groups:
        if kind == "ARRAY":
            out.append("#define OD_CNT_ARR_%04X %d\n" % (idx, int(subs[0]["count"])))

    out.append("\n/*******************************************************************************\n"
               "    OD data declaration\n"
               "*******************************************************************************/\n")
    out.append("typedef struct {\n")
    for idx, kind, subs in groups:
        if (kind != "RECORD") and all(storage_of(e) != "ram" for e in subs):
            continue
        e0 = subs[0]
        if kind == "VAR":
            ctype = TYPE_INFO[e0["type"]][0]
            if e0["type"] == "string":
                out.append("    %s x%04X_%s[%d];\n"
                           % (ctype, idx, c_name(e0["name"]), type_size(e0)))
            else:
                out.append("    %s x%04X_%s;\n" % (ctype, idx, c_name(e0["name"])))
        elif kind == "ARRAY":
            ctype = TYPE_INFO[e0["type"]][0]
            out.append("    uint8_t x%04X_%s_sub0;\n" % (idx, c_name(e0["name"])))
            out.append("    %s x%04X_%s[%d];\n" % (ctype, idx, c_name(e0["name"]), int(e0["count"])))
        else:
            out.append("    struct {\n        uint8_t highestSub_indexSupported;\n")
            for e in subs:
                out.append("        %s %s;\n" % (TYPE_INFO[e["type"]][0], c_name(e["name"])))
            out.append("    } x%04X_%s;\n" % (idx, c_name(e0["name"])))
    out.append("} OD_RAM_t;\n\n")
    out.append("#ifndef OD_ATTR_RAM\n#define OD_ATTR_RAM\n#endif\n"
               "extern OD_ATTR_RAM OD_RAM_t OD_RAM;\n")

    io_entries = [g for g in groups if any(has_io(e) for e in g[2])]
    if io_entries:
        out.append("\n/* Application callback entries (register with OD_extension_init) */\n")
        for idx, _kind, _subs in io_entries:
            out.append("extern OD_extension_t OD_ext_H%04X;\n" % idx)

    out.append("\n/*******************************************************************************\n"
               "    OD entry macros\n"
               "*******************************************************************************/\n")
    for pos, (idx, _kind, _subs) in enumerate(groups):
        out.append("#define OD_ENTRY_H%04X &OD->list[%d]\n" % (idx, pos))
    out.append("\n#ifndef OD_ATTR_OD\n#define OD_ATTR_OD\n#endif\n"
               "extern OD_ATTR_OD OD_t *OD;\n\n#endif /* OD_H */\n")
    return "".join(out)


# --------------------------------------------------------------------------- OD.c


def emit_source(od, groups):
    c = ["/*\n * OD.c - CANopen object dictionary (generated by tools/gen_canopen_od.py)\n"
         " *\n * Source of truth: canopen/od.json.  Do not edit this file by hand.\n */\n\n",
         "#define OD_DEFINITION\n",
         '#include "301/CO_ODinterface.h"\n',
         '#include "OD.h"\n']
    # `ref` 条目直接指向固件变量，所以这里要包含声明它们的头文件；
    # od.json 的 "includes" 可以追加（例如 timing.h 提供 isr_timing）。
    for inc in od.get("includes", ["user_config.h"]):
        c.append('#include "%s"\n' % inc)
    c += ["\n",
          "/*******************************************************************************\n"
          "    OD data\n"
          "*******************************************************************************/\n",
          "OD_RAM_t OD_RAM = {\n"]

    for idx, kind, subs in groups:
        ram_subs = [e for e in subs if storage_of(e) == "ram"]
        if (kind != "RECORD") and not ram_subs:
            continue
        e0 = subs[0]
        name = c_name(e0["name"])
        if kind == "VAR":
            c.append("    .x%04X_%s = %s,\n" % (idx, name, e0.get("default", 0)))
        elif kind == "ARRAY":
            c.append("    .x%04X_%s_sub0 = %d,\n" % (idx, name, int(e0["count"])))
            vals = ", ".join([str(e0.get("default", 0))] * int(e0["count"]))
            c.append("    .x%04X_%s = {%s},\n" % (idx, name, vals))
        else:
            c.append("    .x%04X_%s = {\n" % (idx, name))
            c.append("        .highestSub_indexSupported = %d,\n" % sub0_value(idx, subs))
            for e in subs:
                if storage_of(e) != "ram":
                    continue
                c.append("        .%s = %s,\n" % (c_name(e["name"]), e.get("default", 0)))
            c.append("    },\n")
    c.append("};\n\n")

    # application callback extensions
    io_entries = [g for g in groups if any(has_io(e) for e in g[2])]
    for idx, _kind, _subs in io_entries:
        c.append("OD_extension_t OD_ext_H%04X;\n" % idx)
    if io_entries:
        c.append("\n")

    c.append("/*******************************************************************************\n"
             "    OD object descriptors\n"
             "*******************************************************************************/\n")
    c.append("typedef struct {\n")
    for idx, kind, subs in groups:
        field = "o_%04X_%s" % (idx, c_name(subs[0]["name"]))
        if kind == "VAR":
            c.append("    OD_obj_var_t %s;\n" % field)
        elif kind == "ARRAY":
            c.append("    OD_obj_array_t %s;\n" % field)
        else:
            c.append("    OD_obj_record_t %s[%d];\n" % (field, len(subs) + 1))
    c.append("} ODObjs_t;\n\n")

    c.append("static CO_PROGMEM ODObjs_t ODObjs = {\n")
    for idx, kind, subs in groups:
        e0 = subs[0]
        name = c_name(e0["name"])
        field = "o_%04X_%s" % (idx, name)
        if kind == "VAR":
            store = storage_of(e0)
            if store == "ref":
                orig = "&( %s )" % e0["ref"]
            elif store == "io":
                orig = "NULL"
            else:
                orig = "&OD_RAM.x%04X_%s" % (idx, name)
            c.append("    .%s = {\n" % field)
            c.append("        .dataOrig = %s,\n" % orig)
            c.append("        .attribute = %s,\n" % attr_of(e0))
            c.append("        .dataLength = %d\n" % type_size(e0))
            c.append("    },\n")
        elif kind == "ARRAY":
            c.append("    .%s = {\n" % field)
            c.append("        .dataOrig0 = &OD_RAM.x%04X_%s_sub0,\n" % (idx, name))
            c.append("        .dataOrig = &OD_RAM.x%04X_%s[0],\n" % (idx, name))
            c.append("        .attribute0 = ODA_SDO_R,\n")
            c.append("        .attribute = %s,\n" % attr_of(e0))
            c.append("        .dataElementLength = %d,\n" % type_size(e0))
            c.append("        .dataElementSizeof = sizeof(%s)\n" % TYPE_INFO[e0["type"]][0])
            c.append("    },\n")
        else:
            c.append("    .%s = {\n" % field)
            c.append("        {\n")
            c.append("            .dataOrig = &OD_RAM.x%04X_%s.highestSub_indexSupported,\n" % (idx, name))
            c.append("            .subIndex = 0,\n")
            c.append("            .attribute = ODA_SDO_R,\n")
            c.append("            .dataLength = 1\n")
            c.append("        },\n")
            for e in subs:
                c.append("        {\n")
                if storage_of(e) == "ref":
                    orig = "&( %s )" % e["ref"]
                else:
                    orig = "&OD_RAM.x%04X_%s.%s" % (idx, name, c_name(e["name"]))
                c.append("            .dataOrig = %s,\n" % orig)
                c.append("            .subIndex = %d,\n" % int(e["sub"]))
                c.append("            .attribute = %s,\n" % attr_of(e))
                c.append("            .dataLength = %d\n" % type_size(e))
                c.append("        },\n")
            c.append("    },\n")
    c.append("};\n")

    c.append("\n/*******************************************************************************\n"
             "    Object dictionary\n"
             "*******************************************************************************/\n")
    c.append("static OD_ATTR_OD OD_entry_t ODList[] = {\n")
    for idx, kind, subs in groups:
        field = "&ODObjs.o_%04X_%s" % (idx, c_name(subs[0]["name"]))
        if kind == "VAR":
            ext = "&OD_ext_H%04X" % idx if storage_of(subs[0]) == "io" else "NULL"
            c.append("    {0x%04X, 0x01, ODT_VAR, %s, %s},\n" % (idx, field, ext))
        elif kind == "ARRAY":
            c.append("    {0x%04X, 0x%02X, ODT_ARR, %s, NULL},\n" % (idx, int(subs[0]["count"]) + 1, field))
        else:
            c.append("    {0x%04X, 0x%02X, ODT_REC, %s, NULL},\n" % (idx, len(subs) + 1, field))
    c.append("    {0x0000, 0x00, 0, NULL, NULL}\n};\n\n")
    c.append("static OD_t _OD = {\n    (sizeof(ODList) / sizeof(ODList[0])) - 1,\n    &ODList[0]\n};\n\n")
    c.append("OD_t *OD = &_OD;\n")
    return "".join(c)


# --------------------------------------------------------------------------- EDS


def eds_value(entry, value):
    if isinstance(value, str):
        if len(value) >= 2 and value[0] == '"' and value[-1] == '"':
            return value[1:-1]
        if value.lower().startswith("0x"):
            try:
                return str(int(value, 16))
            except ValueError:
                return value
        return value
    return str(value)


def parse_eds_version(text):
    m = re.fullmatch(r"(\d+)\.(\d+)\.(\d+)", str(text).strip())
    if not m:
        raise SystemExit("device.eds_version 必须是 major.minor.patch：%r" % (text,))
    return int(m.group(1)), int(m.group(2)), int(m.group(3))


def eds_date_field(text, field):
    """od.json 用 ISO 日期，EDS 用 DD-MM-YYYY。"""
    try:
        d = datetime.date.fromisoformat(str(text).strip())
    except (TypeError, ValueError):
        raise SystemExit("device.%s 必须是 YYYY-MM-DD：%r" % (field, text))
    return d.strftime("%d-%m-%Y")


def emit_eds(od, groups):
    info = od.get("device", {})
    name = info.get("name", "robot_mc")
    vendor = info.get("vendor_name", "Cheetah")
    product = info.get("product_name", "robot_mc servo drive")
    description = info.get(
        "description",
        "CANopen CiA 301/402 device profile for the robot_mc FOC drive")
    if not info.get("eds_version"):
        raise SystemExit("od.json device.eds_version 缺失（EDS 版本管理需要）")
    eds_version = str(info["eds_version"])
    eds_major, eds_minor, _eds_patch = parse_eds_version(eds_version)
    description = "%s (EDS %s)" % (description, eds_version)
    if len(description) > 243:
        raise SystemExit("EDS Description 超过 243 字符：%d" % len(description))
    if not info.get("eds_date"):
        raise SystemExit("od.json device.eds_date 缺失（EDS 修改日期）")
    eds_date = eds_date_field(info["eds_date"], "eds_date")
    eds_creation_date = eds_date_field(
        info.get("eds_creation_date", info["eds_date"]), "eds_creation_date")
    vendor_id = int(info.get("vendor_id", 0))
    product_id = int(info.get("product_code", 0))
    revision = int(info.get("revision", 1))

    out = []
    out.append("[FileInfo]\n")
    out.append("FileName=%s.eds\n" % name)
    out.append("FileVersion=%d\nFileRevision=%d\nEDSVersion=4.0\n" % (
        eds_major, eds_minor))
    out.append("Description=%s\n" % description)
    out.append("CreationTime=12:00PM\nCreationDate=%s\n" % eds_creation_date)
    out.append("CreatedBy=gen_canopen_od.py\n")
    out.append("ModificationTime=12:00PM\nModificationDate=%s\n" % eds_date)
    out.append("ModifiedBy=gen_canopen_od.py\n\n")

    out.append("[DeviceInfo]\n")
    out.append("VendorName=%s\n" % vendor)
    out.append("VendorNumber=%d\n" % vendor_id)
    out.append("ProductName=%s\n" % product)
    out.append("ProductNumber=%d\n" % product_id)
    out.append("RevisionNumber=%d\n" % revision)
    out.append("OrderCode=%s\n" % name)
    out.append("BaudRate_50=1\nBaudRate_125=1\nBaudRate_250=1\nBaudRate_500=1\nBaudRate_1000=1\n")
    out.append("SimpleBootUpMaster=0\nSimpleBootUpSlave=1\nGranularity=8\n")
    out.append("DynamicChannelsSupported=0\nGroupMessaging=0\nNrOfRxPDO=4\nNrOfTxPDO=4\n")
    out.append("LSS_Supported=0\n\n")

    out.append("[DummyUsage]\n")
    for i in range(1, 8):
        out.append("Dummy%04d=1\n" % i)
    out.append("\n")

    mandatory = [g for g in groups if g[0] in (0x1000, 0x1001)]
    optional = [g for g in groups if 0x1000 <= g[0] <= 0x1FFF and g[0] not in (0x1000, 0x1001)]
    manufacturer = [g for g in groups if g[0] >= 0x2000]
    profile = [g for g in groups if 0x6000 <= g[0] <= 0x9FFF]
    # 0x1000..0x1FFF must be in OptionalObjects (mandatory list is only 1000/1001)
    optional = [g for g in optional if g[0] <= 0x1FFF]

    def index_list(title, items):
        out.append("[%s]\n" % title)
        for n, (idx, _k, _s) in enumerate(items):
            out.append("%d=0x%04X\n" % (n + 1, idx))
        out.append("\n")

    index_list("MandatoryObjects", mandatory)
    index_list("OptionalObjects", optional)
    index_list("ManufacturerObjects", manufacturer)
    index_list("ProfileObjects", profile)

    def emit_note(entry):
        text = entry.get("note")
        if text:
            for line in str(text).splitlines():
                out.append("; %s\n" % line)

    for idx, kind, subs in groups:
        e0 = subs[0]
        if kind == "VAR":
            emit_note(e0)
            out.append("[%04X]\n" % idx)
            out.append("ParameterName=%s\n" % object_name_of(subs))
            out.append("ObjectType=0x7\n")
            out.append("DataType=%s\n" % TYPE_INFO[e0["type"]][2])
            out.append("AccessType=%s\n" % ACCESS_EDS[e0.get("access", "ro")])
            out.append("DefaultValue=%s\n" % eds_value(
                e0, e0.get("eds_default", e0.get("default", 0))))
            out.append("PDOMapping=%d\n\n" % (1 if e0.get("pdo") else 0))
        elif kind == "ARRAY":
            emit_note(e0)
            out.append("[%04X]\n" % idx)
            out.append("ParameterName=%s\n" % object_name_of(subs))
            out.append("ObjectType=0x8\nSubNumber=0x%02X\n\n" % (int(e0["count"]) + 1))
            out.append("[%04Xsub0]\n" % idx)
            out.append("ParameterName=Number of entries\nObjectType=0x7\nDataType=0x0005\n")
            out.append("AccessType=ro\nDefaultValue=%d\nPDOMapping=0\n\n" % int(e0["count"]))
            for n in range(1, int(e0["count"]) + 1):
                out.append("[%04Xsub%X]\n" % (idx, n))
                out.append("ParameterName=%s\n" % e0["name"])
                out.append("ObjectType=0x7\nDataType=%s\n" % TYPE_INFO[e0["type"]][2])
                out.append("AccessType=%s\n" % ACCESS_EDS[e0.get("access", "ro")])
                out.append("DefaultValue=%s\n" % eds_value(
                    e0, e0.get("eds_default", e0.get("default", 0))))
                out.append("PDOMapping=%d\n\n" % (1 if e0.get("pdo") else 0))
        else:
            out.append("[%04X]\n" % idx)
            out.append("ParameterName=%s\n" % object_name_of(subs))
            out.append("ObjectType=0x9\nSubNumber=0x%02X\n\n" % (max_sub(subs) + 1))
            out.append("[%04Xsub0]\n" % idx)
            out.append("ParameterName=Highest sub-index supported\nObjectType=0x7\nDataType=0x0005\n")
            out.append("AccessType=ro\nDefaultValue=%d\nPDOMapping=0\n\n" % sub0_value(idx, subs))
            for e in subs:
                emit_note(e)
                out.append("[%04Xsub%X]\n" % (idx, int(e["sub"])))
                out.append("ParameterName=%s\n" % e["name"])
                out.append("ObjectType=0x7\nDataType=%s\n" % TYPE_INFO[e["type"]][2])
                out.append("AccessType=%s\n" % ACCESS_EDS[e.get("access", "ro")])
                out.append("DefaultValue=%s\n" % eds_value(
                    e, e.get("eds_default", e.get("default", 0))))
                out.append("PDOMapping=%d\n\n" % (1 if e.get("pdo") else 0))
    return "".join(out)


# ---- rmc 的 CANopen 参数表 -------------------------------------------------
#
# rmc 需要把 OD 的 index/sub 变成可读的路径。这里生成一份只包含名称/类型/
# 访问权限的小表（不含默认值），`rmc/canopen.py` 再把它变成合成描述符。
# 别名（alias）是给常用对象一个与 CYBERBEAST 一致的路径；两边都保留。

RMC_TYPE = {
    "uint8": "uint8", "uint16": "uint16", "uint32": "uint32",
    "int8": "int8", "int16": "int16", "int32": "int32",
    "real32": "float", "real64": "double",
    "bool": "bool",
}
RMC_ACCESS = {"ro": "r", "const": "r", "rw": "rw", "wo": "w"}

RMC_ALIASES = {
    (0x2000, 1): "config.ppairs",
    (0x2000, 2): "config.kt",
    (0x2000, 3): "config.r_phase",
    (0x2000, 4): "config.l_q",
    (0x2000, 5): "system.prefs_loaded",
    (0x2000, 6): "system.prefs_sequence",
    (0x2000, 7): "config.pre_calibrated",
    (0x2000, 8): "config.gr",
    (0x2000, 9): "config.i_max",
    (0x2001, 1): "config.e_zero",
    (0x2001, 2): "config.m_zero",
    (0x2001, 3): "config.phase_order",
    (0x2008, 1): "config.i_bw",
    (0x2008, 2): "telemetry.current_k_d",
    (0x2008, 3): "telemetry.current_k_q",
    (0x2008, 4): "telemetry.current_ki_d",
    (0x2008, 5): "telemetry.current_ki_q",
    (0x2008, 6): "config.vel_gain",
    (0x2008, 7): "config.vel_integrator_gain",
    (0x2008, 8): "config.pos_gain",
    (0x200A, 1): "config.fet_temp_lo",
    (0x200A, 2): "config.fet_temp_hi",
    (0x200A, 3): "config.mot_temp_lo",
    (0x200A, 4): "config.mot_temp_hi",
    (0x200A, 5): "config.vbus_ov_trip",
    (0x200A, 6): "config.vbus_uv_trip",
    (0x200C, 1): "timing.total_max",
    (0x200C, 2): "timing.seg_can_max",
    (0x200C, 3): "timing.seg_fsm_max",
    (0x200C, 4): "timing.seg_adc_max",
    (0x200C, 5): "timing.seg_enc_max",
    (0x200C, 6): "timing.seg_faults_max",
    (0x200C, 7): "timing.overrun",
    (0x200C, 8): "timing.count",
    (0x2012, 1): "telemetry.calibration_state",
    (0x2012, 2): "telemetry.cal_done_ordering",
    (0x2012, 3): "telemetry.cal_done_encoder",
    (0x2012, 4): "telemetry.cal_done_rl",
    (0x200E, 1): "config.can_id",
    (0x200E, 2): "config.can_baud",
    (0x200F, 1): "telemetry.can_tec",
    (0x200F, 2): "telemetry.can_rec",
    (0x200F, 3): "telemetry.can_lec",
    (0x200F, 4): "telemetry.can_ep_events",
    (0x200F, 5): "telemetry.can_tx_aborted",
    (0x603F, 0): "cia402.error_code",
    (0x6040, 0): "cia402.controlword",
    (0x6041, 0): "cia402.statusword",
    (0x6060, 0): "cia402.mode",
    (0x6061, 0): "cia402.mode_display",
    (0x6064, 0): "cia402.position",
    (0x606C, 0): "cia402.velocity",
    (0x6071, 0): "cia402.target_torque",
    (0x6077, 0): "cia402.torque_actual",
    (0x607A, 0): "cia402.target_position",
    (0x60FF, 0): "cia402.target_velocity",
}

# 固件里是整数/定点，rmc 的遥测习惯用 SI 单位；这些派生量在
# `rmc/canopen.py` 里换算（位置 rad、速度 rad/s、转矩 N·m、电压 V …）。
RMC_DERIVED = [
    ("telemetry.position", "float", "r", "position"),
    ("telemetry.velocity", "float", "r", "velocity"),
    ("telemetry.torque", "float", "r", "torque"),
    ("telemetry.v_bus", "float", "r", "v_bus"),
    ("telemetry.i_bus", "float", "r", "i_bus"),
    ("telemetry.mos_temp", "float", "r", "mos_temp"),
    ("telemetry.mot_temp", "float", "r", "mot_temp"),
    ("telemetry.mode", "uint8", "r", "mode"),
    ("telemetry.fault", "uint16", "r", "fault"),
    ("telemetry.gate_drive", "bool", "r", "gate_drive"),
]

# 这些对象写进 flash（backup/restore 用）；其余 OD 对象不进备份。
RMC_PERSIST = {
    "config.i_bw", "config.vel_gain", "config.vel_integrator_gain", "config.pos_gain",
}

RMC_ACTIONS = [
    ("action.save", "save"),
    ("action.reset_config", "reset_config"),
    ("action.erase_config", "erase_config"),
    ("action.calibrate", "calibrate"),
    ("action.reboot", "reboot"),
    ("action.clear_fault", "fault_reset"),
    ("action.nmt_start", "nmt_start"),
    ("action.nmt_stop", "nmt_stop"),
    ("action.motor_mode", "motor_mode"),
    ("action.idle_mode", "idle_mode"),
]


def _rmc_item(**kwargs):
    order = ("path", "index", "sub", "type", "access", "alias", "derive", "action",
             "persist")
    parts = []
    for key in order:
        if key not in kwargs:
            continue
        value = kwargs[key]
        if key in ("index", "sub"):
            parts.append("%r: 0x%04X" % (key, value))
        else:
            parts.append("%r: %r" % (key, value))
    return "{" + ", ".join(parts) + "}"


def emit_rmc_table(od, groups):
    out = ['"""rmc 的 CANopen 参数表（generated by tools/gen_canopen_od.py）。\n\n'
           "源文件是 canopen/od.json；不要手改。\n"
           '"""\n\nENTRIES = [\n']
    for idx, kind, subs in groups:
        if kind not in ("VAR", "RECORD"):
            continue
        for entry in subs:
            if entry["type"] not in RMC_TYPE:
                continue
            sub = int(entry.get("sub", 0))
            if kind == "RECORD" and sub == 0:
                continue
            item = {
                "path": "od.x%04X.%s" % (idx, c_name(entry["name"])),
                "index": idx,
                "sub": sub,
                "type": RMC_TYPE[entry["type"]],
                "access": RMC_ACCESS[entry.get("access", "ro")],
            }
            alias = RMC_ALIASES.get((idx, sub))
            if alias:
                item["alias"] = alias
                if alias in RMC_PERSIST:
                    item["persist"] = True
            out.append("    %s,\n" % _rmc_item(**item))
    for name, type_name, access, derive in RMC_DERIVED:
        out.append("    %s,\n" % _rmc_item(path=name, type=type_name,
                                           access=access, derive=derive))
    for name, action_name in RMC_ACTIONS:
        out.append("    %s,\n" % _rmc_item(path=name, action=action_name))
    out.append("]\n")
    return "".join(out)


def resolve_version_placeholders(od, root):
    """替换 od.json default 里的版本占位符。

    @FW_VERSION@ 来自 `Core/Inc/main.h`（唯一真源），@DEVICE_REVISION@ 来自
    `device.revision`；EDS/OD 的版本字段不能硬编码，否则会和固件/设备 revision
    脱节（`canopen_test.py odcheck` 会检出）。"""
    try:
        with open(os.path.join(root, "Core/Inc/main.h"), encoding="utf-8",
                  errors="replace") as f:
            src = f.read()
    except OSError as e:
        raise SystemExit("无法读取 Core/Inc/main.h（0x100A 需要固件版本）: %s" % e)
    parts = []
    for key in ("MAJOR", "MINOR", "REVISION"):
        m = re.search(r"#define\s+FW_VERSION_%s\s+(\d+)" % key, src)
        if not m:
            raise SystemExit("main.h 里找不到 FW_VERSION_%s（0x100A 需要固件版本）" % key)
        parts.append(m.group(1))
    text = ".".join(parts)
    try:
        device_revision = str(int(od.get("device", {}).get("revision", 1)))
    except (TypeError, ValueError):
        raise SystemExit("device.revision 必须是整数")
    for o in od["objects"]:
        d = o.get("default")
        if isinstance(d, str):
            if "@FW_VERSION@" in d:
                d = d.replace("@FW_VERSION@", text)
            if "@DEVICE_REVISION@" in d:
                d = d.replace("@DEVICE_REVISION@", device_revision)
            o["default"] = d
    # 占位符漏进 OD.c/EDS 会让主站读到 "@..." 这种垃圾字符串
    left = [o["name"] for o in od["objects"]
            if isinstance(o.get("default"), str)
            and ("@FW_VERSION@" in o["default"] or "@DEVICE_REVISION@" in o["default"])]
    if left:
        raise SystemExit("占位符未被替换：%s" % ", ".join(left))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--od", default="canopen/od.json")
    ap.add_argument("--out-h", default="Core/Inc/OD.h")
    ap.add_argument("--out-c", default="Core/Src/OD.c")
    ap.add_argument("--out-eds", default="canopen/robot_mc.eds")
    ap.add_argument("--out-rmc", default="tools/rmc/rmc/canopen_od.py")
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    od_path = args.od if os.path.isabs(args.od) else os.path.join(root, args.od)
    with open(od_path, encoding="utf-8") as f:
        od = json.load(f)

    resolve_version_placeholders(od, root)

    groups = group(od["objects"])
    outputs = [
        (args.out_h, emit_header(od, groups)),
        (args.out_c, emit_source(od, groups)),
        (args.out_eds, emit_eds(od, groups)),
        (args.out_rmc, emit_rmc_table(od, groups)),
    ]

    rc = 0
    for path, text in outputs:
        full = path if os.path.isabs(path) else os.path.join(root, path)
        if args.check:
            try:
                with open(full, encoding="utf-8", newline="") as f:
                    current = f.read()
            except FileNotFoundError:
                current = None
            if current != text:
                print("STALE: %s (run `make canopen`)" % path, file=sys.stderr)
                rc = 1
        else:
            os.makedirs(os.path.dirname(full), exist_ok=True)
            with open(full, "w", encoding="utf-8", newline="") as f:
                f.write(text)
            print("wrote %s (%d bytes)" % (path, len(text)))
    return rc


if __name__ == "__main__":
    sys.exit(main())
