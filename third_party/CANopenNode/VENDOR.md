# Vendored CANopenNode

- Upstream: https://github.com/CANopenNode/CANopenNode
- Version: **v4.1** (`ac2140717c3c498d9b0351bce052bab630a74764`)
- License: Apache-2.0 (see `LICENSE`)
- Vendored on: 2026-12-08

## What is here

The complete upstream `301/`, `303/`, `304/`, `305/`, `309/`, `extra/` and `storage/`
directories plus `CANopen.c` / `CANopen.h`. Directories are kept byte-identical to
upstream so that a later upgrade is a plain re-copy plus a diff review.

`example/`, `doc/`, `Doxyfile` and the upstream CI files are **not** vendored (they are
not compiled by either build).

## What is compiled

Only the files below are added to the Keil project and the GNU Make `C_SOURCES`:

| file | why |
|---|---|
| `CANopen.c` | `CO_new` / `CO_CANinit` / `CO_CANopenInit` / `CO_process` |
| `301/CO_NMT_Heartbeat.c` | NMT slave + heartbeat producer |
| `301/CO_Emergency.c` | EMCY producer + `0x1003` history |
| `301/CO_SDOserver.c` | SDO server (expedited + segmented) |
| `301/CO_SYNC.c` | SYNC consumer (producer disabled by default) |
| `301/CO_PDO.c` | 4×RPDO / 4×TPDO |
| `301/CO_ODinterface.c` | object dictionary access |
| `301/CO_fifo.c` | used by the EMCY error history |

Everything else is present but **not compiled**; it is switched off through
`CO_CONFIG_*` in `Core/Inc/CO_driver_target.h` (SDO client, TIME, node guarding,
heartbeat consumer, LSS, LEDs, GFC, SRDO, ASCII gateway, trace, storage).

## Local modifications

**None.** All local behaviour lives in `Core/Inc/CO_driver_target.h`,
`Core/Src/CO_driver_n32.c` and `Core/Src/canopen_glue.c`. Do not patch these files;
put adaptations in the driver/glue layer so that re-vendoring stays mechanical.
