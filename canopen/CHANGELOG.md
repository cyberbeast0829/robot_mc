# robot_mc CANopen EDS 变更记录

EDS 版本遵循 SemVer：

- **major**：不兼容变更（对象重排/删除/改类型/访问权限/单位/语义、默认 PDO 映射变化等）。
- **minor**：向后兼容的新增（新对象、新子索引、可选功能）。
- **patch**：只改描述、注释或文档，不改 OD 和协议行为。

版本真源是 `canopen/od.json` 的 `device.eds_version`。`make canopen` 会把它写进 EDS
的 `[FileInfo]`：`FileVersion` = major、`FileRevision` = minor，`Description` 里带
完整版本号，`ModificationDate` 取 `device.eds_date`。发布时在 Git 上打 tag
（例如 `eds-v1.0.0`），交付时把 `robot_mc.eds` 复制为 `robot_mc_v<version>.eds`
并附上本文件和 SHA-256。

## 1.0.0 — 2026-12-17

首个纳入正式版本管理的 EDS 基线（`FileVersion=1`、`FileRevision=0`），对应固件
版本 `1.1.4`（`0x100A`）。

- 0x2008 重排：`:01 current_loop_bw`（rw），`:02..:05` 为只读的
  `current_loop_k_d/k_q/ki_d/ki_q`，`:06..:08` 为速度环 P/I 和位置环 P。
- 新增 0x2001 只读编码器标定诊断 `e_zero / m_zero / phase_order`。
- 0x2000:04 `phase_inductance` 改为 q 轴电感 `L_Q`。
- 0x6091 改为只读；EDS 说明固定单位、不支持 CiA 402 factor group。
- 节点相关 COB-ID（RPDO/TPDO、SDO `0x1200`、EMCY `0x1014`）在 EDS 中使用
  `$NODEID+...`，运行时 OD 仍存基址。
- `DeviceInfo RevisionNumber` 与 OD `0x1018:03` 统一从 `device.revision` 生成。
