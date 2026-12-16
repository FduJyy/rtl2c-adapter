---
status: accepted
---

# AXI4 复用 libsystemctlm-soc，APB3/APB4 采用自研轻量 Transactor

虽然 ADR-0001 选用了 `Xilinx/libsystemctlm-soc` 作为底层协议桥引擎，但其自带的 `tlm2apb_bridge` 偏重标准 APB3，缺少对 APB4 `PSTRB`（字节写使能）与 `PPROT`（保护属性）的原生支持，且不易统一接入多字事务自动拆拍与超时保护。鉴于 APB 协议仅有 IDLE / SETUP / ACCESS 三个状态、实现复杂度远低于 AXI4，我们决定 **AXI4 双向继续完全复用 `libsystemctlm-soc`**，而 **APB 由本仓库实现一个同时兼容 APB3 与 APB4 的轻量 `ApbTransactor`**（DUT 无 `PSTRB`/`PPROT` 时自动 **Tie-Off**）。

## Considered Options

- **直接复用 `libsystemctlm-soc` 的 `tlm2apb_bridge`**：代码量最少，但无法原生覆盖 APB4 的 `PSTRB`/`PPROT`，且定制超时与多字拆分受限。
- **AXI4 复用库 + APB 自研轻量 Transactor（已采用）**：避免重复造高风险的 AXI4 轮子，同时以百余行可控代码完整覆盖 APB3/APB4 与统一调试体验。
