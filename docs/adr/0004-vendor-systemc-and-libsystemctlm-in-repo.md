---
status: accepted
---

# 将 SystemC 3.0.3 与 libsystemctlm-soc 以源码形式内嵌到仓库

为消除外部构建环境差异与 SystemC 常见的 `SC_CPLUSPLUS` C++ ABI 不匹配问题，我们将 Accellera SystemC `3.0.3` 与 `Xilinx/libsystemctlm-soc`（commit `788e8b24`）精简去噪后的完整源码直接内嵌至 `third_party/` 目录，通过根 `CMakeLists.txt` 统一以 C++17 静态链接编译。

## Considered Options

- **依赖本机预装 SystemC + CMake `FetchContent` 在线拉取**：仓库体积小，但对构建机环境与网络有强依赖，且本机预装 SystemC 版本/C++ 标准若与工程不一致极易在链接期或运行期崩溃。
- **源码内嵌至 `third_party/`（已采用）**：仅需标准 C++17 编译器与 CMake 即可离线开箱即编，彻底锁定 SystemC ABI 与桥接库版本；同时裁剪上游回归测试与 FPGA Verilog 目录将第三方体量控制在约 8 MB。
