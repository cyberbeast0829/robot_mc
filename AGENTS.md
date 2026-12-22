# AGENTS.md

Bare-metal N32H473CE FOC firmware. Build with `make`; verify with `make check`
and `make hosttest`.

`params.json` and `canopen/od.json` are the sources of truth; generated files
are checked. Read `docs/DEV.md` for developer details and `docs/USER.md` for
operator details. Run `make check` and the relevant host tests before finishing.
