<img src="assets/icon.svg" width="64" height="64" alt="">

# rtl2c-adapter

用于在已转换的 pin 级（bit 级 / 周期级）SystemC **DUT Model** 外层封装标准 **TLM-2.0** 总线接口的 C++14 适配器库。

- **零外部依赖离线编译**：仓库内已内嵌 Accellera SystemC `2.3.2` 与 `Xilinx/libsystemctlm-soc`（MIT）源码，仅需 C++14 编译器与 CMake 即可编译运行。
- **异构端口零错拍适配（Pin Adapter）**：专为无法重跑 Verilator `--pins-bv 2` 的既成 SystemC 模型设计，原生支持 `bool`、`uint32_t`、`uint64_t`、`sc_bv<W>`、`sc_uint<W>` 混合引脚，同类型零开销直连，异类型同 delta-cycle 对齐更新，编译期防截断、调试期检查非法高位。
- **完整总线覆盖与自动 Tie-Off**：
  - **AXI4 Full**：`AxiSlaveAdapter`（TLM-to-Pin）/ `AxiMasterAdapter`（Pin-to-TLM，复用 `libsystemctlm-soc` `tlm2axi_bridge` / `axi2tlm_bridge`）
  - **AXI3**：`Axi3SlaveAdapter` / `Axi3MasterAdapter`（4-bit `AxLEN` 最大 16 beats、2-bit `AxLOCK`、`WID` 支持、自动拆拍与 AXI3 协议检查）
  - **AXI4-Lite**：`AxiLiteSlaveAdapter` / `AxiLiteMasterAdapter`（复用 `tlm2axilite_bridge` / `axilite2tlm_bridge` 与 `AXILiteProtocolChecker`，支持多字自动拆拍）
  - **APB3 / APB4**：`ApbSlaveAdapter`（自研轻量 APB3/APB4 Transactor，支持 `PSTRB`/`PPROT` 与多字自动拆拍）
  - DUT 未引出的可选总线信号在 elaboration 阶段自动按协议合法常量 **Tie-Off**。
- **内建排障工具**：可开关 VCD 波形导出、可开关挂载 AXI 协议检查器（`AXIProtocolChecker`）、可配置事务超时保护（`AxiWatchdog` / APB Watchdog）、以及每总线独立时钟域与高/低有效复位极性适配。

## 快速构建与测试

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure -V
```

## 接入一个已转换的 SystemC DUT Model

参考 [tests/test_mock_dut_e2e.cpp](tests/test_mock_dut_e2e.cpp) 中的 `MockDmaWrapper`：

```cpp
#include "rtl2c/rtl2c_adapter.h"

struct MyDutWrapper : sc_core::sc_module {
    sc_core::sc_in<bool> pclk{"pclk"}, presetn{"presetn"};
    sc_core::sc_in<bool> aclk{"aclk"}, aresetn{"aresetn"};
    sc_core::sc_out<bool> irq{"irq"};

    rtl2c::ApbSlaveAdapter<32, 32> apb_s{"apb_s"};
    rtl2c::AxiSlaveAdapter<32, 64, 4> axi_s{"axi_s"};
    rtl2c::AxiMasterAdapter<32, 128, 4> axi_m{"axi_m"};
    MyVerilatedDut dut{"dut"};

    explicit MyDutWrapper(sc_core::sc_module_name name) : sc_core::sc_module(name) {
        apb_s.clk.bind(pclk);  apb_s.reset.bind(presetn);
        axi_s.clk.bind(aclk);  axi_s.reset.bind(aresetn);
        axi_m.clk.bind(aclk);  axi_m.reset.bind(aresetn);
        dut.pclk.bind(pclk);   dut.presetn.bind(presetn);
        dut.aclk.bind(aclk);   dut.aresetn.bind(aresetn);
        dut.irq.bind(irq);

        // 端口可以是 bool / uint32_t / uint64_t / sc_bv<W> / sc_uint<W> 的任意组合
        apb_s.bind_apb4(dut.psel, dut.penable, dut.pwrite, dut.paddr,
                        dut.pwdata, dut.pstrb, dut.pprot, dut.prdata,
                        dut.pready, dut.pslverr);

        // 未绑定的可选信号（如 awqos / awregion / awcache / awuser 等）会自动 Tie-Off
        axi_s.bind_aw(dut.s_awvalid, dut.s_awready, dut.s_awaddr,
                      dut.s_awlen, dut.s_awsize, dut.s_awburst, dut.s_awid);
        axi_s.bind_w(dut.s_wvalid, dut.s_wready, dut.s_wdata, dut.s_wstrb, dut.s_wlast);
        axi_s.bind_b(dut.s_bvalid, dut.s_bready, dut.s_bresp, dut.s_bid);
        axi_s.bind_ar(dut.s_arvalid, dut.s_arready, dut.s_araddr,
                      dut.s_arlen, dut.s_arsize, dut.s_arburst, dut.s_arid);
        axi_s.bind_r(dut.s_rvalid, dut.s_rready, dut.s_rdata,
                     dut.s_rresp, dut.s_rlast, dut.s_rid);

        // 可选：启用协议检查与超时保护
        axi_s.enable_protocol_checker(AXIPCConfig::all_enabled());
        axi_s.enable_watchdog(rtl2c::WatchdogConfig{200, true});
    }
};
```

## 文档

- **完整接入步骤指南**：[docs/integration-guide.md](docs/integration-guide.md)
- 领域术语表：[GLOSSARY.md](GLOSSARY.md)
- 架构决策记录（ADR）：
  - [0001-use-libsystemctlm-soc-as-bridge-engine.md](docs/adr/0001-use-libsystemctlm-soc-as-bridge-engine.md)
  - [0002-zero-delta-pin-adapter-for-preconverted-models.md](docs/adr/0002-zero-delta-pin-adapter-for-preconverted-models.md)
  - [0003-native-apb34-transactor-with-libsystemctlm-axi4.md](docs/adr/0003-native-apb34-transactor-with-libsystemctlm-axi4.md)
  - [0004-vendor-systemc-and-libsystemctlm-in-repo.md](docs/adr/0004-vendor-systemc-and-libsystemctlm-in-repo.md)
