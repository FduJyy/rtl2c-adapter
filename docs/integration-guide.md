# 接入已有 rtl2c SystemC 模型的完整指南

本文档说明如何将一个已经从 RTL 转换好的 bit 级 SystemC 模型（下文称 **DUT Model**）接入 `rtl2c-adapter`，完成 TLM-2.0 封装并端到端跑通。

完整可运行参考实现见 [examples/vec_accel/](../examples/vec_accel/)。

---

## 第 1 步：盘点你的 rtl2c 模型产物与端口清单

在写代码前，先确认以下两件事：

### 1.1 确认模型交付形式与 SystemC ABI
- **源码形式（推荐，如 `Vmy_ip.h` + `Vmy_ip*.cpp`）**：直接纳入本仓库 CMake，与内嵌的 SystemC `2.3.2` 使用同一套编译器和 C++14 标志编译，零 ABI 冲突。
  - 若由 Verilator 生成，别忘了把 Verilator 对应的运行时文件（如 `verilated.cpp`，以及开启多线程时的 `verilated_threads.cpp`）和 Verilator 头文件目录一并加入编译目标。
- **预编译二进制库形式（如 `Vmy_ip.h` + `libmy_ip.a` / `.so`）**：该库编译时所用的 SystemC 版本（`2.3.2`）与 `SC_CPLUSPLUS` 标准（`C++14`）必须与本仓库一致；若不一致，链接期或运行期会出现 ABI 崩溃，需保持版本一致或重新基于源码编译。

### 1.2 从顶层 `.h` 提取接口规格表
打开模型的顶层头文件（例如 `Vmy_ip.h`），整理出以下清单：

1. **时钟与复位**：
   - 有哪些时钟端口（单一 `clk`，还是 `pclk` / `aclk` 分离）？
   - 复位极性是 **低有效**（`rst_n` / `aresetn` / `presetn`）还是 **高有效**（`rst` / `reset`）？
2. **总线接口与位宽**：
   - **APB3 / APB4 Slave**：`ADDR_WIDTH`、`DATA_WIDTH`（8/16/32/64），是否引出了 `pstrb`/`pprot`/`pready`/`pslverr`。
   - **AXI4 Slave / Master**：`ADDR_WIDTH`、`DATA_WIDTH`、`ID_WIDTH`、`AxLEN_WIDTH`（默认 8）、`AWUSER/ARUSER/WUSER/RUSER/BUSER` 位宽（没引出填 `0`）。
   - **AXI3 Slave / Master**：`ADDR_WIDTH`、`DATA_WIDTH`、`ID_WIDTH`（默认 4-bit `AxLEN`、2-bit `AxLOCK`、支持 `WID`）。
   - **AXI4-Lite Slave / Master**：`ADDR_WIDTH`、`DATA_WIDTH`（32/64，无 burst/ID 引脚，`awprot`/`arprot`/`bresp`/`rresp` 缺省自动 Tie-Off）。
3. **非总线 Sideband 引脚**：
   - 中断输出（如 `irq`）、使能/模式输入（如 `en`、`test_mode`、`scan_en`）、状态输出等。

> 无需修改或统一模型端口的 C++ 类型——无论端口是 `bool`、`uint32_t`、`uint64_t`、`sc_bv<W>` 还是 `sc_uint<W>`，`Pin Adapter` 会自动完成零错拍类型适配。

---

## 第 2 步：把模型加入 CMake 工程

建议新建目录（例如 `examples/my_ip/`），目录结构如下：

```text
examples/my_ip/
├── CMakeLists.txt
├── Vmy_ip.h            # 你的 rtl2c 模型（或放在单独的 models/ 目录）
├── Vmy_ip.cpp          # 模型源码（或链接已有的 .a/.so）
├── my_ip_wrapper.h     # 第 3 步编写的 TLM-2.0 Adapter Wrapper
└── main.cpp            # 第 4 步编写的测试驱动与外部内存
```

编写 `examples/my_ip/CMakeLists.txt`：

```cmake
add_executable(my_ip_demo
    main.cpp
    Vmy_ip.cpp
    # 若为 Verilator 生成源码，补上：
    # /path/to/verilator/include/verilated.cpp
)

# 若为 Verilator 生成源码，补上 include 路径：
# target_include_directories(my_ip_demo PRIVATE /path/to/verilator/include)

# 若模型是预编译库，改为链接该库：
# target_link_libraries(my_ip_demo PRIVATE /path/to/libmy_ip.a)

target_link_libraries(my_ip_demo PRIVATE rtl2c::adapter)
```

然后在仓库根 [CMakeLists.txt](../CMakeLists.txt) 末尾加入：

```cmake
add_subdirectory(examples/my_ip)
```

---

## 第 3 步：编写 TLM-2.0 `Adapter Wrapper`

创建 `my_ip_wrapper.h`，按以下 5 个动作把 **DUT Model** 包起来（完整模板参考 [vec_accel_wrapper.h](../examples/vec_accel/vec_accel_wrapper.h)）：

```cpp
#pragma once
#include <systemc.h>
#include "rtl2c/rtl2c_adapter.h"
#include "Vmy_ip.h"

class MyIpWrapper : public sc_core::sc_module {
public:
    // 1) 暴露外部时钟、复位与需要观测的 Sideband 端口
    sc_core::sc_in<bool> pclk{"pclk"}, presetn{"presetn"};
    sc_core::sc_in<bool> aclk{"aclk"}, aresetn{"aresetn"};
    sc_core::sc_out<bool> irq{"irq"};

    // 2) 按模型真实协议与位宽实例化各总线适配器（用户侧没有的 *_USER 位宽默认为 0）
    //    - APB3/4    : rtl2c::ApbSlaveAdapter<ADDR_W, DATA_W>
    //    - AXI4 Full : rtl2c::AxiSlaveAdapter / rtl2c::AxiMasterAdapter
    //    - AXI3      : rtl2c::Axi3SlaveAdapter / rtl2c::Axi3MasterAdapter（含 WID / 4-bit AxLEN / 2-bit AxLOCK）
    //    - AXI4-Lite : rtl2c::AxiLiteSlaveAdapter / rtl2c::AxiLiteMasterAdapter
    //    若某条总线的复位是高有效，构造时传入 rtl2c::ResetPolarity::ActiveHigh
    rtl2c::ApbSlaveAdapter<32, 32> apb_s{"apb_s"};
    rtl2c::AxiSlaveAdapter<32, 64, 4> axi_s{"axi_s"};
    rtl2c::AxiMasterAdapter<32, 128, 4> axi_m{"axi_m"};

    Vmy_ip dut{"dut"};

    // 固定电平的辅助 Sideband 信号（例如 scan_en / test_mode）
    sc_core::sc_signal<bool> tie_low{"tie_low", false};

    explicit MyIpWrapper(sc_core::sc_module_name name) : sc_core::sc_module(name) {
        // 3) 连接时钟、复位与 Sideband
        apb_s.clk.bind(pclk);   apb_s.reset.bind(presetn);
        axi_s.clk.bind(aclk);   axi_s.reset.bind(aresetn);
        axi_m.clk.bind(aclk);   axi_m.reset.bind(aresetn);

        dut.pclk.bind(pclk);    dut.presetn.bind(presetn);
        dut.aclk.bind(aclk);    dut.aresetn.bind(aresetn);
        dut.irq.bind(irq);
        // dut.test_mode.bind(tie_low); // 如有未使用的输入引脚，务必绑成常量

        // 4) 连接总线引脚（DUT 没引出的可选信号直接不绑，会自动 Tie-Off）
        apb_s.bind_apb4(dut.psel, dut.penable, dut.pwrite, dut.paddr,
                        dut.pwdata, dut.pstrb, dut.pprot, dut.prdata,
                        dut.pready, dut.pslverr);
        // 如果 DUT 是 APB3（无 pstrb/pprot），改用 bind_apb3(...) 即可

        axi_s.bind_aw(dut.s_axi_awvalid, dut.s_axi_awready, dut.s_axi_awaddr,
                      dut.s_axi_awlen, dut.s_axi_awsize, dut.s_axi_awburst, dut.s_axi_awid);
        axi_s.bind_w(dut.s_axi_wvalid, dut.s_axi_wready, dut.s_axi_wdata,
                     dut.s_axi_wstrb, dut.s_axi_wlast);
        axi_s.bind_b(dut.s_axi_bvalid, dut.s_axi_bready, dut.s_axi_bresp, dut.s_axi_bid);
        axi_s.bind_ar(dut.s_axi_arvalid, dut.s_axi_arready, dut.s_axi_araddr,
                      dut.s_axi_arlen, dut.s_axi_arsize, dut.s_axi_arburst, dut.s_axi_arid);
        axi_s.bind_r(dut.s_axi_rvalid, dut.s_axi_rready, dut.s_axi_rdata,
                     dut.s_axi_rresp, dut.s_axi_rlast, dut.s_axi_rid);
        // 如有额外可选引脚（如 awprot/awcache/awqos/awlock/awuser），按需追加：
        // axi_s.bind_awprot(dut.s_axi_awprot);

        axi_m.bind_aw(dut.m_axi_awvalid, dut.m_axi_awready, dut.m_axi_awaddr,
                      dut.m_axi_awlen, dut.m_axi_awsize, dut.m_axi_awburst, dut.m_axi_awid);
        axi_m.bind_w(dut.m_axi_wvalid, dut.m_axi_wready, dut.m_axi_wdata,
                     dut.m_axi_wstrb, dut.m_axi_wlast);
        axi_m.bind_b(dut.m_axi_bvalid, dut.m_axi_bready, dut.m_axi_bresp, dut.m_axi_bid);
        axi_m.bind_ar(dut.m_axi_arvalid, dut.m_axi_arready, dut.m_axi_araddr,
                      dut.m_axi_arlen, dut.m_axi_arsize, dut.m_axi_arburst, dut.m_axi_arid);
        axi_m.bind_r(dut.m_axi_rvalid, dut.m_axi_rready, dut.m_axi_rdata,
                     dut.m_axi_rresp, dut.m_axi_rlast, dut.m_axi_rid);

        // 5) 首次联调强烈建议开启：协议检查器 + 防卡死 Watchdog
        axi_s.enable_protocol_checker(AXIPCConfig::all_enabled());
        axi_m.enable_protocol_checker(AXIPCConfig::all_enabled());
        axi_s.enable_watchdog(rtl2c::WatchdogConfig{200, true});
        axi_m.enable_watchdog(rtl2c::WatchdogConfig{200, true});
        apb_s.set_watchdog(rtl2c::WatchdogConfig{64, true});
    }

    // 对外暴露标准 TLM-2.0 Socket
    auto& apb_target_socket() { return apb_s.target_socket(); }
    auto& axi_slave_target_socket() { return axi_s.target_socket(); }
    auto& axi_master_initiator_socket() { return axi_m.initiator_socket(); }

    void enable_vcd(sc_core::sc_trace_file* tf) {
        apb_s.enable_vcd(tf, "my_ip.apb");
        axi_s.enable_vcd(tf, "my_ip.axi_s");
        axi_m.enable_vcd(tf, "my_ip.axi_m");
        sc_core::sc_trace(tf, irq, "my_ip.irq");
    }
};
```

---

## 第 4 步：编写顶层仿真驱动与外部内存

在 `main.cpp` 中完成以下组装（参考 [examples/vec_accel/main.cpp](../examples/vec_accel/main.cpp)）：

1. **时钟与复位**：实例化 `rtl2c::ClockResetGen crg{"crg", sc_core::sc_time(10, sc_core::SC_NS), 4};`（若 APB 与 AXI 频率不同，实例化两个 `ClockResetGen` 分别绑定）。
2. **外部 TLM 内存**：若 DUT 有 AXI4 Master，挂一个实现 `b_transport` 的 TLM 内存目标到 `wrapper.axi_master_initiator_socket()`。
3. **测试激励 `SC_THREAD`**：
   - 先等复位释放：`crg.wait_reset_release(); crg.wait_cycles(2);`
   - 构造 `tlm::tlm_generic_payload`，设置 `command / address / data_ptr / data_length / streaming_width`，调用 `b_transport(gp, delay)` 驱动 APB / AXI Slave。
   - 若需传递 AXI 特殊属性（如 `WRAP` burst、narrow `burst_width`、`non_secure`、`qos` 等），附加 `genattr_extension`；若需精确控制 APB4 `PPROT[2:0]`，附加 `rtl2c::ApbAttrExtension`。
   - 仿真结束调用 `sc_core::sc_stop()`，并在 `sc_main` 返回前调用 `sc_core::sc_close_vcd_trace_file(vcd_tf)` 确保 VCD 落盘。

---

## 第 5 步：编译与三阶段递增冒烟

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j$(nproc)
./build/examples/my_ip/my_ip_demo
```

建议严格按 **三阶段递增冒烟**，不要一上来就跑复杂业务：

1. **阶段 1 — 通电复位冒烟**：测试线程只跑 20 拍时钟然后 `sc_stop()`。验证无链接错误、无未绑定引脚、复位释放首拍无 AXI 协议违规。
2. **阶段 2 — 单拍寄存器读写冒烟**：通过 APB（或 AXI Slave）读取一个只读版本/ID 寄存器，再读写一个普通寄存器。验证时钟、复位极性、地址偏移、数据字节序和 `PREADY` 握手完全正确。
3. **阶段 3 — 数据通路与中断闭环**：跑 AXI4 burst、触发 DUT AXI4 Master DMA 访存、等待 `irq` Sideband、逐字节比对外部 TLM 内存结果。

---

## 第 6 步：首次联调常见问题速查

| 现象 / 报错 | 常见原因 | 处理方式 |
| --- | --- | --- |
| 编译报错：`PinAdapter: sc_bv<W> is wider than destination integer type` | 适配器模板位宽（如 `DATA_WIDTH=64`）大于 DUT 对应端口类型（如 `uint32_t`） | 核对 `Vmy_ip.h`，把适配器模板参数改回 DUT 真实位宽 |
| 运行报错：`Error: (E109) complete binding failed: port not bound` | DUT 有未连接的非总线引脚（如 `test_mode`、额外使能或状态口） | 在 Wrapper 中把多余输入绑成常量 `sc_signal`，多余输出绑到悬空 `sc_signal` |
| 运行告警：`PinAdapter '...': upper bits outside [W-1:0] are non-zero` | DUT 驱动了超出适配器模板位宽的比特（常见于 `ID_WIDTH` 填小了） | 按 DUT 真实位宽调大对应模板参数（如 `ID_WIDTH`） |
| Watchdog 报错：`AW / W / B_RESP / APB_PREADY stalled for N cycles` | DUT 未回握手响应 | 打开生成的 `.vcd`（GTKWave）重点查：① 复位极性是否配反导致 DUT 一直在复位；② 访问地址是否在 DUT 译码区间；③ 是否有使能类 Sideband 未拉高 |
| AXI Checker 报错：`Error response identified, bresp/rresp: 0x2` | DUT 返回了 `SLVERR` | 若为非预期错误，检查地址/权限/对齐；若是在故意测试错误注入，调用 `pc_cfg.check_axi_responses(false)` |
| 运行报错：`Error: (E115) sc_signal<T> cannot have more than one driver` | 同一 `sc_signal` 被两个不同 SystemC 进程写入 | 复位操作统一调用 `crg.pulse_reset()`，总线读写统一经 TLM `b_transport` 发起 |
