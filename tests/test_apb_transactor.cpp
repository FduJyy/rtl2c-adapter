#include <array>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include "rtl2c/apb_transactor.h"
#include "rtl2c/clock_reset.h"

namespace {

int g_watchdog_warnings = 0;

void watchdog_handler(const sc_core::sc_report& report,
                      const sc_core::sc_actions& actions) {
    if (std::string(report.get_msg_type()) == "rtl2c/watchdog" &&
        report.get_severity() == sc_core::SC_WARNING) {
        ++g_watchdog_warnings;
        return;
    }
    sc_core::sc_report_handler::default_handler(report, actions);
}

// Mock APB4 slave with Verilator-like heterogeneous port types (bool + uint32_t)
struct MockApb4Slave : sc_core::sc_module {
    sc_core::sc_in<bool> pclk{"pclk"};
    sc_core::sc_in<bool> presetn{"presetn"};

    sc_core::sc_in<bool> psel{"psel"};
    sc_core::sc_in<bool> penable{"penable"};
    sc_core::sc_in<bool> pwrite{"pwrite"};
    sc_core::sc_in<uint32_t> paddr{"paddr"};
    sc_core::sc_in<uint32_t> pwdata{"pwdata"};
    sc_core::sc_in<uint32_t> pstrb{"pstrb"};
    sc_core::sc_in<uint32_t> pprot{"pprot"};

    sc_core::sc_out<uint32_t> prdata{"prdata"};
    sc_core::sc_out<bool> pready{"pready"};
    sc_core::sc_out<bool> pslverr{"pslverr"};

    std::array<uint32_t, 64> regs{};
    uint32_t wait_states = 0;
    bool hang_forever = false;
    uint32_t last_pprot = 0;
    uint32_t read_pstrb_violations = 0;

    SC_HAS_PROCESS(MockApb4Slave);

    explicit MockApb4Slave(sc_core::sc_module_name name) : sc_core::sc_module(name) {
        regs.fill(0);
        prdata.initialize(0);
        pready.initialize(false);
        pslverr.initialize(false);
        SC_METHOD(on_clk);
        sensitive << pclk.pos();
        dont_initialize();
    }

    void on_clk() {
        if (!presetn.read()) {
            m_wait_cnt = 0;
            pready.write(false);
            pslverr.write(false);
            prdata.write(0);
            return;
        }

        if (psel.read() && !penable.read()) {
            // SETUP phase: prepare response for ACCESS phase
            m_wait_cnt = 0;
            if (hang_forever || wait_states > 0) {
                pready.write(false);
                pslverr.write(false);
            } else {
                complete_access();
            }
        } else if (psel.read() && penable.read()) {
            if (pready.read()) {
                // Completed on this posedge
                pready.write(false);
                pslverr.write(false);
            } else if (!hang_forever) {
                ++m_wait_cnt;
                if (m_wait_cnt >= wait_states) {
                    complete_access();
                }
            }
        } else {
            m_wait_cnt = 0;
            pready.write(false);
            pslverr.write(false);
        }
    }

    void complete_access() {
        const uint32_t addr = paddr.read();
        const uint32_t idx = addr >> 2;
        last_pprot = pprot.read();

        if (idx >= regs.size()) {
            pready.write(true);
            pslverr.write(true);
            prdata.write(0xBAD0BAD0U);
            return;
        }

        if (pwrite.read()) {
            const uint32_t strb = pstrb.read();
            const uint32_t wdata = pwdata.read();
            uint32_t cur = regs[idx];
            for (int b = 0; b < 4; ++b) {
                if ((strb >> b) & 1U) {
                    const uint32_t mask = 0xFFU << (b * 8);
                    cur = (cur & ~mask) | (wdata & mask);
                }
            }
            regs[idx] = cur;
        } else {
            if (pstrb.read() != 0) {
                ++read_pstrb_violations;
            }
            prdata.write(regs[idx]);
        }
        pready.write(true);
        pslverr.write(false);
    }

    uint32_t m_wait_cnt = 0;
};

// Minimal APB2 slave: omits PSTRB, PPROT, PREADY, PSLVERR (tests auto Tie-Off)
// and uses Active-High reset (tests ResetPolarity::ActiveHigh).
struct MinimalApb2Slave : sc_core::sc_module {
    sc_core::sc_in<bool> pclk{"pclk"};
    sc_core::sc_in<bool> preset{"preset"};
    sc_core::sc_in<bool> psel{"psel"};
    sc_core::sc_in<bool> penable{"penable"};
    sc_core::sc_in<bool> pwrite{"pwrite"};
    sc_core::sc_in<uint32_t> paddr{"paddr"};
    sc_core::sc_in<uint32_t> pwdata{"pwdata"};
    sc_core::sc_out<uint32_t> prdata{"prdata"};

    std::array<uint32_t, 16> regs{};

    SC_HAS_PROCESS(MinimalApb2Slave);

    explicit MinimalApb2Slave(sc_core::sc_module_name name) : sc_core::sc_module(name) {
        regs.fill(0);
        prdata.initialize(0);
        SC_METHOD(on_clk);
        sensitive << pclk.pos();
        dont_initialize();
    }

    void on_clk() {
        if (preset.read()) {
            regs.fill(0);
            prdata.write(0);
            return;
        }
        if (psel.read() && !penable.read()) {
            const uint32_t idx = (paddr.read() >> 2) % regs.size();
            if (pwrite.read()) {
                regs[idx] = pwdata.read();
            } else {
                prdata.write(regs[idx]);
            }
        }
    }
};

struct ApbTestTop : sc_core::sc_module {
    rtl2c::ClockResetGen crg{"crg", sc_core::sc_time(10, sc_core::SC_NS), 3};

    tlm_utils::simple_initiator_socket<ApbTestTop> init_apb4{"init_apb4"};
    tlm_utils::simple_initiator_socket<ApbTestTop> init_apb2{"init_apb2"};

    rtl2c::ApbSlaveAdapter<32, 32> adapter4{"adapter4", rtl2c::ResetPolarity::ActiveLow};
    MockApb4Slave slave4{"slave4"};

    rtl2c::ApbSlaveAdapter<32, 32> adapter2{"adapter2", rtl2c::ResetPolarity::ActiveHigh};
    MinimalApb2Slave slave2{"slave2"};

    bool reset_abort_done = false;
    tlm::tlm_response_status reset_abort_status = tlm::TLM_INCOMPLETE_RESPONSE;

    SC_HAS_PROCESS(ApbTestTop);

    explicit ApbTestTop(sc_core::sc_module_name name) : sc_core::sc_module(name) {
        // Wire APB4 adapter + slave
        adapter4.clk.bind(crg.clk);
        adapter4.reset.bind(crg.resetn);
        slave4.pclk.bind(crg.clk);
        slave4.presetn.bind(crg.resetn);
        adapter4.bind_apb4(slave4.psel, slave4.penable, slave4.pwrite,
                           slave4.paddr, slave4.pwdata, slave4.pstrb,
                           slave4.pprot, slave4.prdata, slave4.pready,
                           slave4.pslverr);
        init_apb4.bind(adapter4.target_socket());

        // Wire minimal APB2 slave (only core pins; PSTRB/PPROT/PREADY/PSLVERR tied off)
        adapter2.clk.bind(crg.clk);
        adapter2.reset.bind(crg.reset);  // Active-High!
        slave2.pclk.bind(crg.clk);
        slave2.preset.bind(crg.reset);
        adapter2.bind_psel(slave2.psel);
        adapter2.bind_penable(slave2.penable);
        adapter2.bind_pwrite(slave2.pwrite);
        adapter2.bind_paddr(slave2.paddr);
        adapter2.bind_pwdata(slave2.pwdata);
        adapter2.bind_prdata(slave2.prdata);
        init_apb2.bind(adapter2.target_socket());

        SC_THREAD(test_thread);
    }

    template <typename ExtT = rtl2c::ApbAttrExtension>
    tlm::tlm_response_status tlm_rw(
        tlm_utils::simple_initiator_socket<ApbTestTop>& sock,
        bool is_write,
        uint64_t addr,
        void* buf,
        unsigned int len,
        unsigned char* be = nullptr,
        unsigned int be_len = 0,
        ExtT* ext = nullptr) {
        tlm::tlm_generic_payload gp;
        gp.set_command(is_write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND);
        gp.set_address(addr);
        gp.set_data_ptr(reinterpret_cast<unsigned char*>(buf));
        gp.set_data_length(len);
        gp.set_streaming_width(len);
        gp.set_byte_enable_ptr(be);
        gp.set_byte_enable_length(be_len);
        gp.set_dmi_allowed(false);
        gp.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
        if (ext) {
            gp.set_extension(ext);
        }
        sc_core::sc_time delay = sc_core::SC_ZERO_TIME;
        sock->b_transport(gp, delay);
        return gp.get_response_status();
    }

    void test_thread() {
        crg.wait_reset_release();

        // 1) Basic APB4 single-word write/read (0 wait states)
        uint32_t w = 0x12345678U, r = 0;
        assert(tlm_rw(init_apb4, true, 0x00, &w, 4) == tlm::TLM_OK_RESPONSE);
        assert(tlm_rw(init_apb4, false, 0x00, &r, 4) == tlm::TLM_OK_RESPONSE);
        assert(r == 0x12345678U);
        assert(slave4.read_pstrb_violations == 0);

        // 2) APB4 wait states (3 extra wait cycles on PREADY)
        slave4.wait_states = 3;
        w = 0xAABBCCDDU;
        const auto t0 = sc_core::sc_time_stamp();
        assert(tlm_rw(init_apb4, true, 0x04, &w, 4) == tlm::TLM_OK_RESPONSE);
        const auto elapsed = sc_core::sc_time_stamp() - t0;
        // At least 1 SETUP + 1 ACCESS + 3 wait states = 5 cycles (50 ns)
        assert(elapsed >= sc_core::sc_time(50, sc_core::SC_NS));
        assert(tlm_rw(init_apb4, false, 0x04, &r, 4) == tlm::TLM_OK_RESPONSE);
        assert(r == 0xAABBCCDDU);
        slave4.wait_states = 0;

        // 3) APB4 partial byte write via byte_enable -> PSTRB
        uint32_t patch = 0xFF99EE11U;
        unsigned char be[4] = {TLM_BYTE_DISABLED, TLM_BYTE_ENABLED,
                               TLM_BYTE_DISABLED, TLM_BYTE_ENABLED};
        assert(tlm_rw(init_apb4, true, 0x00, &patch, 4, be, 4) == tlm::TLM_OK_RESPONSE);
        assert(tlm_rw(init_apb4, false, 0x00, &r, 4) == tlm::TLM_OK_RESPONSE);
        // Original 0x12345678, bytes 1 and 3 replaced with 0xEE and 0xFF -> 0xFF34EE78
        assert(r == 0xFF34EE78U);

        // 4) Multi-word 16-byte burst auto-split across 4 APB transfers
        uint32_t burst_w[4] = {0x11111111U, 0x22222222U, 0x33333333U, 0x44444444U};
        uint32_t burst_r[4] = {0, 0, 0, 0};
        assert(tlm_rw(init_apb4, true, 0x10, burst_w, sizeof(burst_w)) == tlm::TLM_OK_RESPONSE);
        assert(tlm_rw(init_apb4, false, 0x10, burst_r, sizeof(burst_r)) == tlm::TLM_OK_RESPONSE);
        assert(std::memcmp(burst_w, burst_r, sizeof(burst_w)) == 0);

        // 5) APB4 PPROT propagation via ApbAttrExtension and genattr_extension
        assert(tlm_rw(init_apb4, false, 0x10, &r, 4, nullptr, 0,
                      new rtl2c::ApbAttrExtension(0x5)) == tlm::TLM_OK_RESPONSE);
        assert(slave4.last_pprot == 0x5U);

        auto* gext = new genattr_extension();
        gext->set_non_secure(true);
        assert(tlm_rw(init_apb4, false, 0x10, &r, 4, nullptr, 0, gext) == tlm::TLM_OK_RESPONSE);
        assert(slave4.last_pprot == 0x2U);

        // 6) PSLVERR -> TLM_GENERIC_ERROR_RESPONSE
        assert(tlm_rw(init_apb4, false, 0x200, &r, 4) == tlm::TLM_GENERIC_ERROR_RESPONSE);

        // 7) Minimal APB2 slave with auto Tie-Off + Active-High reset polarity
        w = 0xCAFE1234U;
        r = 0;
        assert(tlm_rw(init_apb2, true, 0x08, &w, 4) == tlm::TLM_OK_RESPONSE);
        assert(tlm_rw(init_apb2, false, 0x08, &r, 4) == tlm::TLM_OK_RESPONSE);
        assert(r == 0xCAFE1234U);

        // 8) APB Watchdog timeout when PREADY hangs
        sc_core::sc_report_handler::set_handler(watchdog_handler);
        g_watchdog_warnings = 0;
        adapter4.set_watchdog(rtl2c::WatchdogConfig{/*timeout_cycles=*/6, /*fatal=*/false});
        slave4.hang_forever = true;
        assert(tlm_rw(init_apb4, false, 0x00, &r, 4) == tlm::TLM_GENERIC_ERROR_RESPONSE);
        assert(adapter4.timed_out());
        assert(adapter4.timeout_count() == 1);
        assert(g_watchdog_warnings == 1);
        sc_core::sc_report_handler::set_handler(sc_core::sc_report_handler::default_handler);

        // 9) Mid-flight reset abort during stalled APB access (disable watchdog)
        adapter4.set_watchdog(rtl2c::WatchdogConfig{0, false});
        slave4.hang_forever = true;
        sc_core::sc_spawn([this]() {
            uint32_t dummy = 0;
            reset_abort_status = tlm_rw(init_apb4, false, 0x00, &dummy, 4);
            reset_abort_done = true;
        });
        crg.wait_cycles(4);
        assert(!reset_abort_done);
        crg.pulse_reset(3);
        crg.wait_cycles(2);
        assert(reset_abort_done);
        assert(reset_abort_status == tlm::TLM_GENERIC_ERROR_RESPONSE);

        // Verify clean recovery after reset
        slave4.hang_forever = false;
        w = 0x55AA55AAU;
        r = 0;
        assert(tlm_rw(init_apb4, true, 0x0C, &w, 4) == tlm::TLM_OK_RESPONSE);
        assert(tlm_rw(init_apb4, false, 0x0C, &r, 4) == tlm::TLM_OK_RESPONSE);
        assert(r == 0x55AA55AAU);
        assert(slave4.read_pstrb_violations == 0);

        sc_core::sc_stop();
    }
};

}  // namespace

int sc_main(int, char**) {
    ApbTestTop top("apb_test_top");
    sc_core::sc_start();
    std::cout << "[PASS] test_apb_transactor" << std::endl;
    return 0;
}
