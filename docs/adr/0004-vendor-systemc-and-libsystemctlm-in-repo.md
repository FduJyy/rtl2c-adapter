---
status: accepted
---

# 将 SystemC 2.3.2 与 libsystemctlm-soc 以源码形式内嵌到仓库并锁定 C++14

为消除外部构建环境差异与 SystemC 常见的 `SC_CPLUSPLUS` C++ ABI 不匹配问题（同时对齐工业界大量既有 rtl2c 模型所依赖的 SystemC 2.3.2 + C++14 ABI），我们将 Accellera SystemC `2.3.2` 与 `Xilinx/libsystemctlm-soc`（commit `788e8b24`）精简去噪后的完整源码直接内嵌至 `third_party/` 目录，通过根 `CMakeLists.txt` 统一以 **C++14** 静态链接编译。

## Considered Options

- **依赖本机预装 SystemC + CMake `FetchContent` 在线拉取**：仓库体积小，但对构建机环境与网络有强依赖，且本机预装 SystemC 版本/C++ 标准若与目标模型不一致极易在链接期或运行期崩溃。
- **内嵌 SystemC 3.0.x + C++17**：对新编译器更友好，但与基于 SystemC 2.3.2 + C++14 编译的既有 rtl2c 模型存在 ABI 不兼容风险。
- **内嵌 SystemC 2.3.2 + C++14（已采用）**：仅需标准 C++14 编译器与 CMake 即可离线开箱即编，直接对齐既有模型 ABI；同时裁剪上游 PDF 文档与示例目录将第三方体量控制在约 8.3 MB。
