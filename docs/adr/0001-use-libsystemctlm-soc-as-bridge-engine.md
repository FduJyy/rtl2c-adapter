---
status: accepted
---

# 采用 Xilinx/libsystemctlm-soc 作为底层协议桥引擎

`rtl2c-adapter` 需要为仅持有转换后产物的 pin 级 SystemC **DUT Model** 提供可靠的 AXI4 双向与 APB 协议驱动。我们决定以 MIT 协议的 `Xilinx/libsystemctlm-soc` 作为底层协议桥核心（复用其 `tlm2axi_bridge`、`axi2tlm_bridge`、APB 桥及协议检查器），对外延续其同步阻塞 `b_transport` 与外部注入时钟/复位的边界约定，而将本仓库重心放在引脚类型适配、便捷接线与工程化封装上。

## Considered Options

- **原生从零自研模板化 Transactor**：可通过编译期模板直接匹配 `bool`/`uint32_t`/`uint64_t`/`sc_bv` 引脚而无需类型转换层，但手写并验证完整的 AXI4 Full 双向状态机（burst、反压、窄传输、错误响应与边界时序）研发与排错成本极高。
- **复用 `Xilinx/libsystemctlm-soc`（已采用）**：工业界长期验证的成熟 AXI/APB 桥实现，MIT 协议无授权障碍，可大幅缩短达到协议级正确性的路径。

## Consequences

- `libsystemctlm-soc` 的多 bit 端口统一为 `sc_bv<W>`，而目标 **DUT Model** 是已转换产物（无法通过重新运行 Verilator `--pins-bv 2` 统一类型），因此 **Pin Adapter** 成为本仓库的一等核心组件。
- `libsystemctlm-soc` 的 APB 桥偏重标准 APB3，若目标 **DUT Model** 依赖 APB4 扩展信号（如 `PSTRB`/`PPROT`），需在本仓库做轻量扩展或独立补齐。
- 需通过现代 CMake 工程将其源码/头文件集成并隔离其老式构建风格。
