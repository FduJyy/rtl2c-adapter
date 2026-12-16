# rtl2c-adapter

用于在 pin 级（bit 级 / 周期级）SystemC 模型外部封装标准 TLM-2.0 接口的适配层与协议转换基础设施。

## Language

### 模型与封装边界

**DUT Model**:
由 RTL 转换而来的周期级、pin 级 SystemC 模块，是被驱动与适配的核心硬件模型。
_Avoid_: RTL model, C model, core

**Adapter Wrapper**:
包裹在 **DUT Model** 外层的顶层 SystemC 模块，将内部总线引脚分别绑定到对应的 **Transactor**，对外暴露 TLM-2.0 socket、时钟复位接口及 **Sideband Signal**。
_Avoid_: harness, shell, testbench

**Sideband Signal**:
**DUT Model** 上不属于 AXI/APB 总线协议、也不属于时钟复位的独立功能引脚（如中断、使能、状态线）。
_Avoid_: misc pin, extra signal, GPIO

**Pin Adapter**:
位于 **Transactor** 规范化引脚与 **DUT Model** 异构端口之间、负责信号类型对齐与位宽转换的适配组件。
_Avoid_: type converter, glue logic, shim

**Tie-Off**:
当 **DUT Model** 未引出某些总线可选信号时，为 **Transactor** 对应未连接引脚提供协议合法默认常量或吸收端的绑定机制。
_Avoid_: dummy wire, stub, floating pin

### 协议转换与角色方向

**Transactor**:
位于 TLM-2.0 事务边界与周期级总线引脚之间的协议转换组件，按方向分为 **TLM-to-Pin Transactor** 与 **Pin-to-TLM Transactor**。
_Avoid_: bridge, BFM, converter

**TLM-to-Pin Transactor**:
对外暴露 **TLM Target** socket、对内连接并驱动 **DUT Model** 上 **Bus Slave** 引脚的 **Transactor**。
_Avoid_: slave bridge, target driver

**Pin-to-TLM Transactor**:
对内响应 **DUT Model** 上 **Bus Master** 引脚、对外通过 **TLM Initiator** socket 发起事务的 **Transactor**。
_Avoid_: master bridge, initiator monitor

**TLM Initiator**:
TLM-2.0 事务边界中主动发起事务调用的一侧。
_Avoid_: Master（用于 TLM 侧时）

**TLM Target**:
TLM-2.0 事务边界中接收并响应事务调用的一侧。
_Avoid_: Slave（用于 TLM 侧时）

**Bus Master**:
AMBA（AXI / APB）pin 级总线中主动发起握手传输的一侧。
_Avoid_: Initiator（用于 pin 侧时）

**Bus Slave**:
AMBA（AXI / APB）pin 级总线中响应握手传输的一侧。
_Avoid_: Target（用于 pin 侧时）
