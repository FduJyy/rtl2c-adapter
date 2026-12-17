#include <array>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include <systemc.h>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include "rtl2c/rtl2c_adapter.h"

namespace {

int g_watchdog_warnings = 0;

void watchdog_report_handler(const sc_core::sc_report& report,
                             const sc_core::sc_actions& actions) {
    if (std::string(report.get_msg_type()) == "rtl2c/watchdog" &&
        report.get_severity() == sc_core::SC_WARNING) {
        ++g_watchdog_warnings;
        return;
    }
    sc_core::sc_report_handler::default_handler(report, actions);
}

struct SimpleTlmRam : sc_core::sc_module {
    tlm_utils::simple_target_socket<SimpleTlmRam> tgt_socket{"tgt_socket"};
    std::vector<uint8_t> mem;

    explicit SimpleTlmRam(sc_core::sc_module_name name, size_t size = 4096)
        : sc_core::sc_module(name), mem(size, 0) {
        tgt_socket.register_b_transport(this, &SimpleTlmRam::b_transport);
    }

    void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay) {
        (void)delay;
        const uint64_t addr = gp.get_address();
        const unsigned int len = gp.get_data_length();
        unsigned char* ptr = gp.get_data_ptr();
        unsigned char* be = gp.get_byte_enable_ptr();
        const unsigned int be_len = gp.get_byte_enable_length();

        if (addr >= 0x2000) {
            gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
            return;
        }
        if (addr >= 0x1000 || addr + len > mem.size()) {
            gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
            return;
        }

        if (gp.get_command() == tlm::TLM_WRITE_COMMAND) {
            for (unsigned int i = 0; i < len; ++i) {
                if (!be || be_len == 0 || be[i % be_len] == TLM_BYTE_ENABLED) {
                    mem[addr + i] = ptr[i];
                }
            }
        } else if (gp.get_command() == tlm::TLM_READ_COMMAND) {
            for (unsigned int i = 0; i < len; ++i) {
                if (!be || be_len == 0 || be[i % be_len] == TLM_BYTE_ENABLED) {
                    ptr[i] = mem[addr + i];
                }
            }
        }
        gp.set_response_status(tlm::TLM_OK_RESPONSE);
    }
};

// Heterogeneous AXI4-Lite pin-level pipe (bool + uint32_t) with backpressure & hang injection
struct HeteroAxiLitePipe : sc_core::sc_module {
    sc_core::sc_in<bool> clk{"clk"};
    sc_core::sc_in<bool> resetn{"resetn"};

    // Slave side (from AxiLiteSlaveAdapter)
    sc_core::sc_in<bool> s_awvalid{"s_awvalid"};
    sc_core::sc_out<bool> s_awready{"s_awready"};
    sc_core::sc_in<uint32_t> s_awaddr{"s_awaddr"};
    sc_core::sc_in<uint32_t> s_awprot{"s_awprot"};

    sc_core::sc_in<bool> s_wvalid{"s_wvalid"};
    sc_core::sc_out<bool> s_wready{"s_wready"};
    sc_core::sc_in<uint32_t> s_wdata{"s_wdata"};
    sc_core::sc_in<uint32_t> s_wstrb{"s_wstrb"};

    sc_core::sc_out<bool> s_bvalid{"s_bvalid"};
    sc_core::sc_in<bool> s_bready{"s_bready"};
    sc_core::sc_out<uint32_t> s_bresp{"s_bresp"};

    sc_core::sc_in<bool> s_arvalid{"s_arvalid"};
    sc_core::sc_out<bool> s_arready{"s_arready"};
    sc_core::sc_in<uint32_t> s_araddr{"s_araddr"};
    sc_core::sc_in<uint32_t> s_arprot{"s_arprot"};

    sc_core::sc_out<bool> s_rvalid{"s_rvalid"};
    sc_core::sc_in<bool> s_rready{"s_rready"};
    sc_core::sc_out<uint32_t> s_rdata{"s_rdata"};
    sc_core::sc_out<uint32_t> s_rresp{"s_rresp"};

    // Master side (to AxiLiteMasterAdapter)
    sc_core::sc_out<bool> m_awvalid{"m_awvalid"};
    sc_core::sc_in<bool> m_awready{"m_awready"};
    sc_core::sc_out<uint32_t> m_awaddr{"m_awaddr"};
    sc_core::sc_out<uint32_t> m_awprot{"m_awprot"};

    sc_core::sc_out<bool> m_wvalid{"m_wvalid"};
    sc_core::sc_in<bool> m_wready{"m_wready"};
    sc_core::sc_out<uint32_t> m_wdata{"m_wdata"};
    sc_core::sc_out<uint32_t> m_wstrb{"m_wstrb"};

    sc_core::sc_in<bool> m_bvalid{"m_bvalid"};
    sc_core::sc_out<bool> m_bready{"m_bready"};
    sc_core::sc_in<uint32_t> m_bresp{"m_bresp"};

    sc_core::sc_out<bool> m_arvalid{"m_arvalid"};
    sc_core::sc_in<bool> m_arready{"m_arready"};
    sc_core::sc_out<uint32_t> m_araddr{"m_araddr"};
    sc_core::sc_out<uint32_t> m_arprot{"m_arprot"};

    sc_core::sc_in<bool> m_rvalid{"m_rvalid"};
    sc_core::sc_out<bool> m_rready{"m_rready"};
    sc_core::sc_in<uint32_t> m_rdata{"m_rdata"};
    sc_core::sc_in<uint32_t> m_rresp{"m_rresp"};

    bool enable_periodic_stall = false;
    bool force_aw_hang = false;
    uint32_t aw_handshakes = 0;
    uint32_t ar_handshakes = 0;

    SC_HAS_PROCESS(HeteroAxiLitePipe);

    explicit HeteroAxiLitePipe(sc_core::sc_module_name name) : sc_core::sc_module(name) {
        SC_METHOD(comb_forward);
        sensitive << s_awvalid << m_awready << s_awaddr << s_awprot
                  << s_wvalid << m_wready << s_wdata << s_wstrb
                  << m_bvalid << s_bready << m_bresp
                  << s_arvalid << m_arready << s_araddr << s_arprot
                  << m_rvalid << s_rready << m_rdata << m_rresp
                  << m_stall_gate << m_aw_sticky << m_w_sticky << m_ar_sticky;

        SC_METHOD(on_clk);
        sensitive << clk.pos();
        dont_initialize();
    }

    void on_clk() {
        if (!resetn.read()) {
            m_cycle = 0;
            m_stall_gate.write(false);
            m_aw_sticky.write(false);
            m_w_sticky.write(false);
            m_ar_sticky.write(false);
            return;
        }
        if (m_awvalid.read() && m_awready.read()) {
            ++aw_handshakes;
            m_aw_sticky.write(false);
        } else if (m_awvalid.read()) {
            m_aw_sticky.write(true);
        }
        if (m_wvalid.read() && m_wready.read()) {
            m_w_sticky.write(false);
        } else if (m_wvalid.read()) {
            m_w_sticky.write(true);
        }
        if (m_arvalid.read() && m_arready.read()) {
            ++ar_handshakes;
            m_ar_sticky.write(false);
        } else if (m_arvalid.read()) {
            m_ar_sticky.write(true);
        }
        ++m_cycle;
        m_stall_gate.write(enable_periodic_stall && ((m_cycle % 3) != 0));
    }

    void comb_forward() {
        const bool stall = m_stall_gate.read();
        // Never drop an already-asserted VALID before READY (AMBA A3.2.1)
        const bool block_aw = (force_aw_hang || stall) && !m_aw_sticky.read();
        const bool block_w = stall && !m_w_sticky.read();
        const bool block_ar = stall && !m_ar_sticky.read();

        m_awvalid.write(s_awvalid.read() && !block_aw);
        s_awready.write(m_awready.read() && !block_aw);
        m_awaddr.write(s_awaddr.read());
        m_awprot.write(s_awprot.read());

        m_wvalid.write(s_wvalid.read() && !block_w);
        s_wready.write(m_wready.read() && !block_w);
        m_wdata.write(s_wdata.read());
        m_wstrb.write(s_wstrb.read());

        s_bvalid.write(m_bvalid.read());
        m_bready.write(s_bready.read());
        s_bresp.write(m_bresp.read());

        m_arvalid.write(s_arvalid.read() && !block_ar);
        s_arready.write(m_arready.read() && !block_ar);
        m_araddr.write(s_araddr.read());
        m_arprot.write(s_arprot.read());

        s_rvalid.write(m_rvalid.read());
        m_rready.write(s_rready.read());
        s_rdata.write(m_rdata.read());
        s_rresp.write(m_rresp.read());
    }

    uint64_t m_cycle = 0;
    sc_core::sc_signal<bool> m_stall_gate{"stall_gate", false};
    sc_core::sc_signal<bool> m_aw_sticky{"aw_sticky", false};
    sc_core::sc_signal<bool> m_w_sticky{"w_sticky", false};
    sc_core::sc_signal<bool> m_ar_sticky{"ar_sticky", false};
};

// Minimal AXI4-Lite slave with Active-High reset and omitted awprot/arprot/bresp/rresp
// (exercises ResetPolarity::ActiveHigh + automatic Tie-Off).
struct MinimalAxiLiteSlave : sc_core::sc_module {
    sc_core::sc_in<bool> clk{"clk"};
    sc_core::sc_in<bool> rst{"rst"};  // Active-High

    sc_core::sc_in<bool> awvalid{"awvalid"};
    sc_core::sc_out<bool> awready{"awready"};
    sc_core::sc_in<uint32_t> awaddr{"awaddr"};

    sc_core::sc_in<bool> wvalid{"wvalid"};
    sc_core::sc_out<bool> wready{"wready"};
    sc_core::sc_in<uint32_t> wdata{"wdata"};
    sc_core::sc_in<uint32_t> wstrb{"wstrb"};

    sc_core::sc_out<bool> bvalid{"bvalid"};
    sc_core::sc_in<bool> bready{"bready"};

    sc_core::sc_in<bool> arvalid{"arvalid"};
    sc_core::sc_out<bool> arready{"arready"};
    sc_core::sc_in<uint32_t> araddr{"araddr"};

    sc_core::sc_out<bool> rvalid{"rvalid"};
    sc_core::sc_in<bool> rready{"rready"};
    sc_core::sc_out<uint32_t> rdata{"rdata"};

    std::array<uint32_t, 16> regs{};

    SC_HAS_PROCESS(MinimalAxiLiteSlave);

    explicit MinimalAxiLiteSlave(sc_core::sc_module_name name) : sc_core::sc_module(name) {
        regs.fill(0);
        awready.initialize(false);
        wready.initialize(false);
        bvalid.initialize(false);
        arready.initialize(false);
        rvalid.initialize(false);
        rdata.initialize(0);
        SC_METHOD(on_clk);
        sensitive << clk.pos();
        dont_initialize();
    }

    void on_clk() {
        if (rst.read()) {
            m_got_aw = false;
            m_got_w = false;
            awready.write(false);
            wready.write(false);
            bvalid.write(false);
            arready.write(false);
            rvalid.write(false);
            return;
        }

        // Write channel
        if (bvalid.read()) {
            if (bready.read()) {
                bvalid.write(false);
                awready.write(true);
                wready.write(true);
            }
        } else {
            if (!m_got_aw) {
                awready.write(true);
            }
            if (!m_got_w) {
                wready.write(true);
            }
            if (awvalid.read() && awready.read()) {
                m_waddr = awaddr.read();
                m_got_aw = true;
                awready.write(false);
            }
            if (wvalid.read() && wready.read()) {
                m_wdata = wdata.read();
                m_wstrb = wstrb.read();
                m_got_w = true;
                wready.write(false);
            }
            if (m_got_aw && m_got_w) {
                const uint32_t idx = (m_waddr >> 2) % regs.size();
                uint32_t cur = regs[idx];
                for (int b = 0; b < 4; ++b) {
                    if ((m_wstrb >> b) & 1U) {
                        const uint32_t mask = 0xFFU << (b * 8);
                        cur = (cur & ~mask) | (m_wdata & mask);
                    }
                }
                regs[idx] = cur;
                m_got_aw = false;
                m_got_w = false;
                bvalid.write(true);
            }
        }

        // Read channel
        if (rvalid.read()) {
            if (rready.read()) {
                rvalid.write(false);
                arready.write(true);
            }
        } else {
            arready.write(true);
            if (arvalid.read() && arready.read()) {
                const uint32_t idx = (araddr.read() >> 2) % regs.size();
                rdata.write(regs[idx]);
                arready.write(false);
                rvalid.write(true);
            }
        }
    }

    bool m_got_aw = false, m_got_w = false;
    uint32_t m_waddr = 0, m_wdata = 0, m_wstrb = 0;
};

struct AxiLiteTestTop : sc_core::sc_module {
    rtl2c::ClockResetGen crg{"crg", sc_core::sc_time(10, sc_core::SC_NS), 4};
    tlm_utils::simple_initiator_socket<AxiLiteTestTop> init_loop{"init_loop"};
    tlm_utils::simple_initiator_socket<AxiLiteTestTop> init_min{"init_min"};

    rtl2c::AxiLiteSlaveAdapter<32, 32> axil_s{"axil_s"};
    HeteroAxiLitePipe pipe{"pipe"};
    rtl2c::AxiLiteMasterAdapter<32, 32> axil_m{"axil_m"};
    SimpleTlmRam ram{"ram", 4096};

    rtl2c::AxiLiteSlaveAdapter<32, 32> min_s{"min_s", rtl2c::ResetPolarity::ActiveHigh};
    MinimalAxiLiteSlave min_slave{"min_slave"};

    bool hang_tx_done = false;
    tlm::tlm_response_status hang_tx_status = tlm::TLM_INCOMPLETE_RESPONSE;

    SC_HAS_PROCESS(AxiLiteTestTop);

    explicit AxiLiteTestTop(sc_core::sc_module_name name) : sc_core::sc_module(name) {
        // Loopback clocks & resets
        axil_s.clk.bind(crg.clk);
        axil_s.reset.bind(crg.resetn);
        pipe.clk.bind(crg.clk);
        pipe.resetn.bind(crg.resetn);
        axil_m.clk.bind(crg.clk);
        axil_m.reset.bind(crg.resetn);

        // Protocol checkers (note: call check_axi_responses(false) AFTER check_axi_handshakes)
        AXILitePCConfig pc_cfg = AXILitePCConfig::all_enabled();
        pc_cfg.check_axi_handshakes(true, 100);
        pc_cfg.check_axi_responses(false);
        axil_s.enable_protocol_checker(pc_cfg);
        axil_m.enable_protocol_checker(pc_cfg);
        axil_s.enable_watchdog(rtl2c::WatchdogConfig{/*timeout_cycles=*/12, /*fatal=*/false});

        // Bind AxiLiteSlaveAdapter -> HeteroAxiLitePipe
        axil_s.bind_aw(pipe.s_awvalid, pipe.s_awready, pipe.s_awaddr, pipe.s_awprot);
        axil_s.bind_w(pipe.s_wvalid, pipe.s_wready, pipe.s_wdata, pipe.s_wstrb);
        axil_s.bind_b(pipe.s_bvalid, pipe.s_bready, pipe.s_bresp);
        axil_s.bind_ar(pipe.s_arvalid, pipe.s_arready, pipe.s_araddr, pipe.s_arprot);
        axil_s.bind_r(pipe.s_rvalid, pipe.s_rready, pipe.s_rdata, pipe.s_rresp);

        // Bind HeteroAxiLitePipe -> AxiLiteMasterAdapter
        axil_m.bind_aw(pipe.m_awvalid, pipe.m_awready, pipe.m_awaddr, pipe.m_awprot);
        axil_m.bind_w(pipe.m_wvalid, pipe.m_wready, pipe.m_wdata, pipe.m_wstrb);
        axil_m.bind_b(pipe.m_bvalid, pipe.m_bready, pipe.m_bresp);
        axil_m.bind_ar(pipe.m_arvalid, pipe.m_arready, pipe.m_araddr, pipe.m_arprot);
        axil_m.bind_r(pipe.m_rvalid, pipe.m_rready, pipe.m_rdata, pipe.m_rresp);

        init_loop.bind(axil_s.target_socket());
        axil_m.initiator_socket().bind(ram.tgt_socket);

        // Minimal stripped Active-High AXI4-Lite slave (omits prot/bresp/rresp -> auto Tie-Off!)
        min_s.clk.bind(crg.clk);
        min_s.reset.bind(crg.reset);  // Active-High!
        min_slave.clk.bind(crg.clk);
        min_slave.rst.bind(crg.reset);
        min_s.bind_aw(min_slave.awvalid, min_slave.awready, min_slave.awaddr);
        min_s.bind_w(min_slave.wvalid, min_slave.wready, min_slave.wdata, min_slave.wstrb);
        min_s.bind_bvalid(min_slave.bvalid);
        min_s.bind_bready(min_slave.bready);
        min_s.bind_ar(min_slave.arvalid, min_slave.arready, min_slave.araddr);
        min_s.bind_rvalid(min_slave.rvalid);
        min_s.bind_rready(min_slave.rready);
        min_s.bind_rdata(min_slave.rdata);
        min_s.enable_protocol_checker(AXILitePCConfig::all_enabled());
        init_min.bind(min_s.target_socket());

        SC_THREAD(run_tests);
    }

    tlm::tlm_response_status do_tlm(
        tlm_utils::simple_initiator_socket<AxiLiteTestTop>& sock,
        bool is_write,
        uint64_t addr,
        void* data,
        unsigned int len,
        unsigned char* be = nullptr,
        unsigned int be_len = 0) {
        tlm::tlm_generic_payload gp;
        gp.set_command(is_write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND);
        gp.set_address(addr);
        gp.set_data_ptr(reinterpret_cast<unsigned char*>(data));
        gp.set_data_length(len);
        gp.set_streaming_width(len);
        gp.set_byte_enable_ptr(be);
        gp.set_byte_enable_length(be_len);
        gp.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
        sc_core::sc_time delay = sc_core::SC_ZERO_TIME;
        sock->b_transport(gp, delay);
        return gp.get_response_status();
    }

    void run_tests() {
        crg.wait_reset_release();
        crg.wait_cycles(2);

        // 1) Single 32-bit write/read
        uint32_t w32 = 0x12345678U, r32 = 0;
        assert(do_tlm(init_loop, true, 0x00, &w32, 4) == tlm::TLM_OK_RESPONSE);
        assert(do_tlm(init_loop, false, 0x00, &r32, 4) == tlm::TLM_OK_RESPONSE);
        assert(r32 == w32);

        // 2) Multi-word 16-byte payload -> auto-split into 4 single-beat AXI4-Lite transfers
        const uint32_t aw_before = pipe.aw_handshakes;
        const uint32_t ar_before = pipe.ar_handshakes;
        uint32_t burst_w[4] = {0x11112222U, 0x33334444U, 0x55556666U, 0x77778888U};
        uint32_t burst_r[4] = {0, 0, 0, 0};
        assert(do_tlm(init_loop, true, 0x20, burst_w, sizeof(burst_w)) == tlm::TLM_OK_RESPONSE);
        assert(do_tlm(init_loop, false, 0x20, burst_r, sizeof(burst_r)) == tlm::TLM_OK_RESPONSE);
        assert(std::memcmp(burst_w, burst_r, sizeof(burst_w)) == 0);
        assert(pipe.aw_handshakes - aw_before == 4U);
        assert(pipe.ar_handshakes - ar_before == 4U);

        // 3) Partial byte-enable (WSTRB) write
        uint32_t patch = 0xAABBCCDDU;
        unsigned char be[4] = {TLM_BYTE_ENABLED, TLM_BYTE_DISABLED,
                               TLM_BYTE_ENABLED, TLM_BYTE_DISABLED};
        assert(do_tlm(init_loop, true, 0x00, &patch, 4, be, 4) == tlm::TLM_OK_RESPONSE);
        assert(do_tlm(init_loop, false, 0x00, &r32, 4) == tlm::TLM_OK_RESPONSE);
        assert(r32 == 0x12BB56DDU);

        // 4) Heavy periodic backpressure stalls
        pipe.enable_periodic_stall = true;
        uint32_t sw[4] = {0xDEAD0001U, 0xDEAD0002U, 0xDEAD0003U, 0xDEAD0004U};
        uint32_t sr[4] = {0, 0, 0, 0};
        assert(do_tlm(init_loop, true, 0x40, sw, sizeof(sw)) == tlm::TLM_OK_RESPONSE);
        assert(do_tlm(init_loop, false, 0x40, sr, sizeof(sr)) == tlm::TLM_OK_RESPONSE);
        assert(std::memcmp(sw, sr, sizeof(sw)) == 0);
        pipe.enable_periodic_stall = false;

        // 5) SLVERR & DECERR propagation
        uint32_t err_v = 0x55AA55AAU;
        assert(do_tlm(init_loop, true, 0x1000, &err_v, 4) == tlm::TLM_GENERIC_ERROR_RESPONSE);
        assert(do_tlm(init_loop, false, 0x2000, &err_v, 4) == tlm::TLM_ADDRESS_ERROR_RESPONSE);

        // 6) Minimal Active-High AXI4-Lite slave with auto Tie-Off (no prot/bresp/rresp)
        w32 = 0xCAFE5678U;
        r32 = 0;
        assert(do_tlm(init_min, true, 0x0C, &w32, 4) == tlm::TLM_OK_RESPONSE);
        assert(do_tlm(init_min, false, 0x0C, &r32, 4) == tlm::TLM_OK_RESPONSE);
        assert(r32 == 0xCAFE5678U);

        // 7) Watchdog AW hang detection + warm reset abort & clean recovery
        sc_core::sc_report_handler::set_handler(watchdog_report_handler);
        g_watchdog_warnings = 0;
        pipe.force_aw_hang = true;
        sc_core::sc_spawn([this]() {
            uint32_t v = 0x99887766U;
            hang_tx_status = do_tlm(init_loop, true, 0x60, &v, 4);
            hang_tx_done = true;
        });

        sc_core::wait(axil_s.watchdog()->timeout_event());
        assert(axil_s.watchdog()->timed_out());
        assert(axil_s.watchdog()->last_stalled_channel() == rtl2c::WatchdogChannel::AW);
        assert(g_watchdog_warnings >= 1);
        assert(!hang_tx_done);

        pipe.force_aw_hang = false;
        crg.pulse_reset(4);
        crg.wait_cycles(3);
        assert(hang_tx_done);
        assert(hang_tx_status == tlm::TLM_GENERIC_ERROR_RESPONSE);
        sc_core::sc_report_handler::set_handler(sc_core::sc_report_handler::default_handler);

        // Verify post-reset recovery
        uint32_t post_w = 0xABCDEF01U, post_r = 0;
        assert(do_tlm(init_loop, true, 0x60, &post_w, 4) == tlm::TLM_OK_RESPONSE);
        assert(do_tlm(init_loop, false, 0x60, &post_r, 4) == tlm::TLM_OK_RESPONSE);
        assert(post_r == post_w);

        sc_core::sc_stop();
    }
};

}  // namespace

int sc_main(int, char**) {
    AxiLiteTestTop top("axilite_test_top");
    sc_core::sc_start();
    std::cout << "[PASS] test_axilite" << std::endl;
    return 0;
}
