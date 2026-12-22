# Representative task (identical for every condition and replicate)

Repository: `robot_mc` (N32H473CE bare-metal FOC firmware plus host tools).

Implement a configurable MIT position full scale.

Today the CYBERBEAST MIT 12-bit position field uses a hard-coded ±12.5 rad
whenever `config.p_max` is 0, and uses `p_max` when `p_max > 0`. Host tools
mirror that fallback. Add a persisted parameter `config.mit_pos_max`:

- type float, output-shaft radians, access rw, default 12.5, range 0..1000;
  `persist: true` and assign a new endpoint ID without changing existing IDs or
  wire meanings;
- firmware MIT command decode and response encode must use `config.p_max` when
  `p_max > 0`; otherwise use `config.mit_pos_max` when it is > 0; otherwise fall
  back to 12.5 (existing behaviour);
- expose it through the generated endpoint/descriptor/prefs tables and the
  generated parameter docs;
- make the `rmc` and web clients use `config.mit_pos_max` instead of their local
  12.5 constant whenever `config.p_max == 0`. Older firmware lacks the new
  endpoint: clients must fall back to 12.5 without failing;
- add automated tests covering: `p_max` overrides the new parameter, configured
  fallback, zero/default fallback, and the missing-endpoint client fallback.

Run `make check` and the relevant host tests. Do not change the protocol frame
layout, the bootloader contract, or existing endpoint/OD meanings.
