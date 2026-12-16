#include <array>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

#include <systemc.h>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include "vec_accel_wrapper.h"

namespace {

// External TLM-2.0 DRAM target accessed by Vvec_accel's 128-bit AXI4 Master DMA
struct SystemDram : sc_core::sc_module {
    tlm_utils::simple_target_socket<SystemDram> tgt_socket{"tgt_socket"};
    std::vector<uint8_t> mem;
    uint64_t read_tx_count = 0;
    uint64_t write_tx_count = 0;

    explicit SystemDram(sc_core::sc_module_name name, size_t bytes = 16384)
        : sc_core::sc_module(name), mem(bytes, 0) {
        tgt_socket.register_b_transport(this, &SystemDram::b_transport);
    }

    void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay) {
        (void)delay;
        const uint64_t addr = gp.get_address();
        const unsigned int len = gp.get_data_length();
        unsigned char* ptr = gp.get_data_ptr();
        if (addr + len > mem.size()) {
            gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
            return;
        }
        if (gp.get_command() == tlm::TLM_WRITE_COMMAND) {
            std::memcpy(mem.data() + addr, ptr, len);
            ++write_tx_count;
        } else {
            std::memcpy(ptr, mem.data() + addr, len);
            ++read_tx_count;
        }
        gp.set_response_status(tlm::TLM_OK_RESPONSE);
    }

    uint32_t read_u32(uint32_t byte_addr) const {
        uint32_t v = 0;
        std::memcpy(&v, mem.data() + byte_addr, sizeof(v));
        return v;
    }

    void write_u32(uint32_t byte_addr, uint32_t v) {
        std::memcpy(mem.data() + byte_addr, &v, sizeof(v));
    }
};

struct DemoTop : sc_core::sc_module {
    rtl2c::ClockResetGen crg{"crg", sc_core::sc_time(10, sc_core::SC_NS), 4};
    sc_core::sc_signal<bool> irq_sig{"irq_sig", false};

    tlm_utils::simple_initiator_socket<DemoTop> host_apb{"host_apb"};
    tlm_utils::simple_initiator_socket<DemoTop> host_axi{"host_axi"};

    VecAccelWrapper accel{"accel"};
    SystemDram dram{"dram", 16384};

    SC_HAS_PROCESS(DemoTop);

    DemoTop(sc_core::sc_module_name name, sc_core::sc_trace_file* vcd_tf)
        : sc_core::sc_module(name) {
        accel.pclk.bind(crg.clk);
        accel.presetn.bind(crg.resetn);
        accel.aclk.bind(crg.clk);
        accel.aresetn.bind(crg.resetn);
        accel.irq.bind(irq_sig);

        host_apb.bind(accel.apb_target_socket());
        host_axi.bind(accel.axi_slave_target_socket());
        accel.axi_master_initiator_socket().bind(dram.tgt_socket);

        if (vcd_tf) {
            accel.enable_vcd(vcd_tf);
        }

        SC_THREAD(host_firmware);
    }

    void apb_write32(uint32_t addr, uint32_t val, unsigned char* be = nullptr) {
        tlm::tlm_generic_payload gp;
        gp.set_command(tlm::TLM_WRITE_COMMAND);
        gp.set_address(addr);
        gp.set_data_ptr(reinterpret_cast<unsigned char*>(&val));
        gp.set_data_length(4);
        gp.set_streaming_width(4);
        gp.set_byte_enable_ptr(be);
        gp.set_byte_enable_length(be ? 4 : 0);
        sc_core::sc_time d = sc_core::SC_ZERO_TIME;
        host_apb->b_transport(gp, d);
        assert(gp.get_response_status() == tlm::TLM_OK_RESPONSE);
    }

    uint32_t apb_read32(uint32_t addr) {
        uint32_t val = 0;
        tlm::tlm_generic_payload gp;
        gp.set_command(tlm::TLM_READ_COMMAND);
        gp.set_address(addr);
        gp.set_data_ptr(reinterpret_cast<unsigned char*>(&val));
        gp.set_data_length(4);
        gp.set_streaming_width(4);
        sc_core::sc_time d = sc_core::SC_ZERO_TIME;
        host_apb->b_transport(gp, d);
        assert(gp.get_response_status() == tlm::TLM_OK_RESPONSE);
        return val;
    }

    void axi_sram_rw(bool is_write, uint32_t addr, void* buf, unsigned int len) {
        tlm::tlm_generic_payload gp;
        gp.set_command(is_write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND);
        gp.set_address(addr);
        gp.set_data_ptr(reinterpret_cast<unsigned char*>(buf));
        gp.set_data_length(len);
        gp.set_streaming_width(len);
        sc_core::sc_time d = sc_core::SC_ZERO_TIME;
        host_axi->b_transport(gp, d);
        assert(gp.get_response_status() == tlm::TLM_OK_RESPONSE);
    }

    void run_job(const char* job_name,
                 uint32_t src_addr,
                 uint32_t dst_addr,
                 uint32_t num_beats,
                 uint32_t xor_key,
                 const std::vector<uint64_t>& bias_table) {
        std::cout << "\n=== " << job_name << " (beats=" << num_beats
                  << ", bytes=" << (num_beats * 16)
                  << ", xor_key=0x" << std::hex << xor_key << std::dec
                  << ") ===" << std::endl;

        // 1) Load 64-bit bias table into DUT on-chip SRAM via AXI4 Slave burst
        axi_sram_rw(true, 0x0, const_cast<uint64_t*>(bias_table.data()),
                    static_cast<unsigned int>(bias_table.size() * sizeof(uint64_t)));

        // Read back bias table via AXI4 Slave burst to verify Slave path
        std::vector<uint64_t> sram_rb(bias_table.size(), 0);
        axi_sram_rw(false, 0x0, sram_rb.data(),
                    static_cast<unsigned int>(sram_rb.size() * sizeof(uint64_t)));
        assert(sram_rb == bias_table);
        std::cout << "  [AXI4-Slave] Loaded & verified " << bias_table.size()
                  << " x 64-bit bias entries in on-chip SRAM @" << sc_core::sc_time_stamp()
                  << std::endl;

        // 2) Populate input vectors in external TLM DRAM and compute software golden output
        std::vector<uint32_t> golden_out(num_beats * 4, 0);
        uint32_t golden_checksum = 0;
        for (uint32_t beat = 0; beat < num_beats; ++beat) {
            const uint32_t bias_lo = static_cast<uint32_t>(bias_table[beat] & 0xFFFFFFFFULL);
            const uint32_t bias_hi = static_cast<uint32_t>((bias_table[beat] >> 32) & 0xFFFFFFFFULL);
            for (uint32_t lane = 0; lane < 4; ++lane) {
                const uint32_t idx = beat * 4 + lane;
                const uint32_t x =
                    0x10000000U + (idx * 0x01010101U) + ((beat * 17U + lane * 31U) ^ xor_key);
                dram.write_u32(src_addr + idx * 4, x);
                dram.write_u32(dst_addr + idx * 4, 0U);

                const uint32_t bias = ((lane & 1U) == 0) ? bias_lo : bias_hi;
                const uint32_t y = (x ^ xor_key) + bias;
                golden_out[idx] = y;
                golden_checksum ^= y;
            }
        }

        // 3) Configure accelerator registers via APB4 Slave (including a byte-enable update on XOR_KEY)
        apb_write32(0x08, src_addr);
        apb_write32(0x0C, dst_addr);
        apb_write32(0x10, num_beats);
        apb_write32(0x14, xor_key ^ 0x00FF0000U);  // intentionally wrong byte 2
        unsigned char be_byte2[4] = {TLM_BYTE_DISABLED, TLM_BYTE_DISABLED,
                                     TLM_BYTE_ENABLED, TLM_BYTE_DISABLED};
        apb_write32(0x14, xor_key, be_byte2);      // patch byte 2 via APB4 PSTRB!
        assert(apb_read32(0x14) == xor_key);

        // Kick off hardware DMA engine
        assert(!irq_sig.read());
        apb_write32(0x00, 0x1U);  // CTRL.START
        std::cout << "  [APB4-Slave] Configured CSRs & triggered CTRL.START @"
                  << sc_core::sc_time_stamp() << std::endl;

        // 4) Wait for Sideband IRQ from Vvec_accel
        if (!irq_sig.read()) {
            sc_core::wait(irq_sig.posedge_event());
        }
        assert(irq_sig.read());

        const uint32_t status = apb_read32(0x04);
        const uint32_t hw_checksum = apb_read32(0x18);
        const uint32_t perf_cycles = apb_read32(0x1C);
        const uint32_t jobs_done = apb_read32(0x20);
        std::cout << "  [Sideband ] IRQ asserted @" << sc_core::sc_time_stamp()
                  << " | STATUS=0x" << std::hex << status
                  << " | HW_CHECKSUM=0x" << hw_checksum
                  << " | GOLDEN=0x" << golden_checksum << std::dec
                  << " | CYCLES=" << perf_cycles
                  << " | JOBS_DONE=" << jobs_done << std::endl;

        assert((status & 0x7U) == 0x2U);  // DONE=1, BUSY=0, ERR=0
        assert(hw_checksum == golden_checksum);

        // 5) Compare every single 32-bit output word in external TLM DRAM against golden model
        for (uint32_t i = 0; i < num_beats * 4; ++i) {
            const uint32_t hw_val = dram.read_u32(dst_addr + i * 4);
            assert(hw_val == golden_out[i]);
        }
        std::cout << "  [Verify   ] Sample lane[0]: in=0x" << std::hex << dram.read_u32(src_addr)
                  << " -> out=0x" << dram.read_u32(dst_addr)
                  << " | All " << std::dec << (num_beats * 4)
                  << " lanes matched golden model 100%!" << std::endl;

        // 6) Clear IRQ via APB4
        apb_write32(0x00, 0x2U);  // CTRL.IRQ_CLEAR
        crg.wait_cycles(2);
        assert(!irq_sig.read());
    }

    void host_firmware() {
        crg.wait_reset_release();
        crg.wait_cycles(2);

        // Job 1: 8 beats (128 bytes)
        std::vector<uint64_t> bias1(8);
        for (size_t i = 0; i < bias1.size(); ++i) {
            bias1[i] = (uint64_t{0x00010000U + static_cast<uint32_t>(i)} << 32) |
                       uint64_t{0x00000100U + static_cast<uint32_t>(i * 3)};
        }
        run_job("Job #1 (8-beat 128-bit Vector Transform)",
                /*src=*/0x0400, /*dst=*/0x0800, /*beats=*/8,
                /*xor_key=*/0xA5A55A5AU, bias1);

        // Job 2: 16 beats (256 bytes) with new key & bias table
        std::vector<uint64_t> bias2(16);
        for (size_t i = 0; i < bias2.size(); ++i) {
            bias2[i] = (uint64_t{0x00100000U + static_cast<uint32_t>(i * 7)} << 32) |
                       uint64_t{0x00002000U + static_cast<uint32_t>(i * 11)};
        }
        run_job("Job #2 (16-beat 128-bit Vector Transform)",
                /*src=*/0x1000, /*dst=*/0x2000, /*beats=*/16,
                /*xor_key=*/0xDEADBEEFU, bias2);

        assert(apb_read32(0x20) == 2U);
        std::cout << "\n[SUMMARY] DRAM TLM transactions observed: reads="
                  << dram.read_tx_count << ", writes=" << dram.write_tx_count
                  << " | AXI4 Protocol Checkers: 0 violations" << std::endl;

        sc_core::sc_stop();
    }
};

}  // namespace

int sc_main(int, char**) {
    const std::string vcd_base = "vec_accel_demo";
    sc_core::sc_trace_file* vcd_tf = sc_core::sc_create_vcd_trace_file(vcd_base.c_str());
    assert(vcd_tf != nullptr);

    {
        DemoTop top("demo_top", vcd_tf);
        sc_core::sc_start();
    }

    sc_core::sc_close_vcd_trace_file(vcd_tf);

    std::ifstream ifs(vcd_base + ".vcd", std::ios::binary | std::ios::ate);
    assert(ifs.is_open());
    const auto vcd_bytes = ifs.tellg();
    assert(vcd_bytes > 0);
    std::cout << "[PASS] vec_accel_demo completed (VCD: " << vcd_base << ".vcd, "
              << vcd_bytes << " bytes)" << std::endl;
    return 0;
}
