---
status: accepted
---

# 为已转换的异构端口模型提供同拍对齐的 Pin Adapter 层

目标 **DUT Model** 均为外部交付的已转换 SystemC 产物，无法通过重新执行 Verilator `--pins-bv 2` 来统一端口类型，其接口天然混用 `bool`、`uint32_t`、`uint64_t` 与 `sc_bv<W>`。我们决定在 `libsystemctlm-soc` 的 `sc_bv<W>` 桥接引脚与 **DUT Model** 端口之间建立一等 **Pin Adapter** 层：同类型同位宽零开销直连，异类型转换通过同一更新周期（同 delta-cycle）同步更新双类型视图，并在编译期禁止宽信号向窄整数静默截断、在调试期检查输入高位非零异常。

## Considered Options

- **要求上游统一以 `--pins-bv 2` 重新生成模型**：可彻底省去类型转换，但不满足“仅持有已转换模型”的硬约束。
- **使用普通 `SC_METHOD` 在两条 `sc_signal` 之间拷贝转换**：实现直观，但会为被转换的多 bit 信号引入额外的 delta-cycle 延迟，与直连的 1-bit `bool` 握手信号（如 `VALID`/`READY`）产生同沿错位风险。
- **同拍对齐的 Pin Adapter（已采用）**：保证转换后信号与直连 `bool` 信号在同一 delta-cycle 完成更新，消除错拍隐患，并用编译期位宽约束把接线错误提前拦截。
