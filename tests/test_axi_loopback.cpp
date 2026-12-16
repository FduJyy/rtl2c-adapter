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

// Simple TLM-2.0 RAM target with programmable error address windows:
// [0x0000, 0x0FFF]: normal RAM
// [0x1000, 0x1FFF]: returns TLM_GENERIC_ERROR_RESPONSE (-> AXI_SLVERR)
// [0x2000, ...   ]: returns TLM_ADDRESS_ERROR_RESPONSE (-> AXI_DECERR)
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

// Heterogeneous pin-level loopback interconnect simulating a pre-converted DUT
// boundary with mixed bool / uint32_t / uint64_t ports + injectable backpressure
// stalls on READY lines.
struct HeteroAxiPipe : sc_core::sc_module {
    sc_core::sc_in<bool> clk{"clk"};
    sc_core::sc_in<bool> resetn{"resetn"};

    // Slave side (receives from AxiSlaveAdapter / tlm2axi_bridge)
    sc_core::sc_in<bool> s_awvalid{"s_awvalid"};
    sc_core::sc_out<bool> s_awready{"s_awready"};
    sc_core::sc_in<uint32_t> s_awaddr{"s_awaddr"};
    sc_core::sc_in<uint32_t> s_awlen{"s_awlen"};
    sc_core::sc_in<uint32_t> s_awsize{"s_awsize"};
    sc_core::sc_in<uint32_t> s_awburst{"s_awburst"};
    sc_core::sc_in<uint32_t> s_awid{"s_awid"};
    sc_core::sc_in<uint32_t> s_awprot{"s_awprot"};
    sc_core::sc_in<uint32_t> s_awcache{"s_awcache"};

    sc_core::sc_in<bool> s_wvalid{"s_wvalid"};
    sc_core::sc_out<bool> s_wready{"s_wready"};
    sc_core::sc_in<uint64_t> s_wdata{"s_wdata"};
    sc_core::sc_in<uint32_t> s_wstrb{"s_wstrb"};
    sc_core::sc_in<bool> s_wlast{"s_wlast"};

    sc_core::sc_out<bool> s_bvalid{"s_bvalid"};
    sc_core::sc_in<bool> s_bready{"s_bready"};
    sc_core::sc_out<uint32_t> s_bresp{"s_bresp"};
    sc_core::sc_out<uint32_t> s_bid{"s_bid"};

    sc_core::sc_in<bool> s_arvalid{"s_arvalid"};
    sc_core::sc_out<bool> s_arready{"s_arready"};
    sc_core::sc_in<uint32_t> s_araddr{"s_araddr"};
    sc_core::sc_in<uint32_t> s_arlen{"s_arlen"};
    sc_core::sc_in<uint32_t> s_arsize{"s_arsize"};
    sc_core::sc_in<uint32_t> s_arburst{"s_arburst"};
    sc_core::sc_in<uint32_t> s_arid{"s_arid"};
    sc_core::sc_in<uint32_t> s_arprot{"s_arprot"};
    sc_core::sc_in<uint32_t> s_arcache{"s_arcache"};

    sc_core::sc_out<bool> s_rvalid{"s_rvalid"};
    sc_core::sc_in<bool> s_rready{"s_rready"};
    sc_core::sc_out<uint64_t> s_rdata{"s_rdata"};
    sc_core::sc_out<uint32_t> s_rresp{"s_rresp"};
    sc_core::sc_out<uint32_t> s_rid{"s_rid"};
    sc_core::sc_out<bool> s_rlast{"s_rlast"};

    // Master side (drives AxiMasterAdapter / axi2tlm_bridge)
    sc_core::sc_out<bool> m_awvalid{"m_awvalid"};
    sc_core::sc_in<bool> m_awready{"m_awready"};
    sc_core::sc_out<uint32_t> m_awaddr{"m_awaddr"};
    sc_core::sc_out<uint32_t> m_awlen{"m_awlen"};
    sc_core::sc_out<uint32_t> m_awsize{"m_awsize"};
    sc_core::sc_out<uint32_t> m_awburst{"m_awburst"};
    sc_core::sc_out<uint32_t> m_awid{"m_awid"};
    sc_core::sc_out<uint32_t> m_awprot{"m_awprot"};
    sc_core::sc_out<uint32_t> m_awcache{"m_awcache"};

    sc_core::sc_out<bool> m_wvalid{"m_wvalid"};
    sc_core::sc_in<bool> m_wready{"m_wready"};
    sc_core::sc_out<uint64_t> m_wdata{"m_wdata"};
    sc_core::sc_out<uint32_t> m_wstrb{"m_wstrb"};
    sc_core::sc_out<bool> m_wlast{"m_wlast"};

    sc_core::sc_in<bool> m_bvalid{"m_bvalid"};
    sc_core::sc_out<bool> m_bready{"m_bready"};
    sc_core::sc_in<uint32_t> m_bresp{"m_bresp"};
    sc_core::sc_in<uint32_t> m_bid{"m_bid"};

    sc_core::sc_out<bool> m_arvalid{"m_arvalid"};
    sc_core::sc_in<bool> m_arready{"m_arready"};
    sc_core::sc_out<uint32_t> m_araddr{"m_araddr"};
    sc_core::sc_out<uint32_t> m_arlen{"m_arlen"};
    sc_core::sc_out<uint32_t> m_arsize{"m_arsize"};
    sc_core::sc_out<uint32_t> m_arburst{"m_arburst"};
    sc_core::sc_out<uint32_t> m_arid{"m_arid"};
    sc_core::sc_out<uint32_t> m_arprot{"m_arprot"};
    sc_core::sc_out<uint32_t> m_arcache{"m_arcache"};

    sc_core::sc_in<bool> m_rvalid{"m_rvalid"};
    sc_core::sc_out<bool> m_rready{"m_rready"};
    sc_core::sc_in<uint64_t> m_rdata{"m_rdata"};
    sc_core::sc_in<uint32_t> m_rresp{"m_rresp"};
    sc_core::sc_in<uint32_t> m_rid{"m_rid"};
    sc_core::sc_in<bool> m_rlast{"m_rlast"};

    // Backpressure & fault controls
    bool enable_periodic_stall = false;
    bool force_aw_hang = false;

    SC_HAS_PROCESS(HeteroAxiPipe);

    explicit HeteroAxiPipe(sc_core::sc_module_name name) : sc_core::sc_module(name) {
        SC_METHOD(comb_forward);
        sensitive << s_awvalid << m_awready << s_awaddr << s_awlen << s_awsize
                  << s_awburst << s_awid << s_awprot << s_awcache
                  << s_wvalid << m_wready << s_wdata << s_wstrb << s_wlast
                  << m_bvalid << s_bready << m_bresp << m_bid
                  << s_arvalid << m_arready << s_araddr << s_arlen << s_arsize
                  << s_arburst << s_arid << s_arprot << s_arcache
                  << m_rvalid << s_rready << m_rdata << m_rresp << m_rid << m_rlast
                  << m_stall_gate;

        SC_METHOD(on_clk);
        sensitive << clk.pos();
        dont_initialize();
    }

    void on_clk() {
        if (!resetn.read()) {
            m_cycle = 0;
            m_stall_gate.write(false);
            return;
        }
        ++m_cycle;
        const bool stall_now = enable_periodic_stall && ((m_cycle % 3) != 0);
        m_stall_gate.write(stall_now);
    }

    void comb_forward() {
        const bool stall = m_stall_gate.read();
        const bool block_aw = force_aw_hang || stall;

        // AW: gate both valid and ready consistently so AXI handshake stays legal
        m_awvalid.write(s_awvalid.read() && !block_aw);
        s_awready.write(m_awready.read() && !block_aw);
        m_awaddr.write(s_awaddr.read());
        m_awlen.write(s_awlen.read());
        m_awsize.write(s_awsize.read());
        m_awburst.write(s_awburst.read());
        m_awid.write(s_awid.read());
        m_awprot.write(s_awprot.read());
        m_awcache.write(s_awcache.read());

        // W
        m_wvalid.write(s_wvalid.read() && !stall);
        s_wready.write(m_wready.read() && !stall);
        m_wdata.write(s_wdata.read());
        m_wstrb.write(s_wstrb.read());
        m_wlast.write(s_wlast.read());

        // B
        s_bvalid.write(m_bvalid.read());
        m_bready.write(s_bready.read());
        s_bresp.write(m_bresp.read());
        s_bid.write(m_bid.read());

        // AR
        m_arvalid.write(s_arvalid.read() && !stall);
        s_arready.write(m_arready.read() && !stall);
        m_araddr.write(s_araddr.read());
        m_arlen.write(s_arlen.read());
        m_arsize.write(s_arsize.read());
        m_arburst.write(s_arburst.read());
        m_arid.write(s_arid.read());
        m_arprot.write(s_arprot.read());
        m_arcache.write(s_arcache.read());

        // R
        s_rvalid.write(m_rvalid.read());
        m_rready.write(s_rready.read());
        s_rdata.write(m_rdata.read());
        s_rresp.write(m_rresp.read());
        s_rid.write(m_rid.read());
        s_rlast.write(m_rlast.read());
    }

    uint64_t m_cycle = 0;
    sc_core::sc_signal<bool> m_stall_gate{"stall_gate", false};
};

struct AxiLoopbackTop : sc_core::sc_module {
    rtl2c::ClockResetGen crg{"crg", sc_core::sc_time(10, sc_core::SC_NS), 4};
    tlm_utils::simple_initiator_socket<AxiLoopbackTop> init_sock{"init_sock"};

    rtl2c::AxiSlaveAdapter<32, 64, 4> axi_s{"axi_s"};
    HeteroAxiPipe pipe{"pipe"};
    rtl2c::AxiMasterAdapter<32, 64, 4> axi_m{"axi_m"};
    SimpleTlmRam ram{"ram", 4096};

    bool hang_tx_done = false;
    tlm::tlm_response_status hang_tx_status = tlm::TLM_INCOMPLETE_RESPONSE;

    SC_HAS_PROCESS(AxiLoopbackTop);

    explicit AxiLoopbackTop(sc_core::sc_module_name name) : sc_core::sc_module(name) {
        // Clocks & resets
        axi_s.clk.bind(crg.clk);
        axi_s.reset.bind(crg.resetn);
        pipe.clk.bind(crg.clk);
        pipe.resetn.bind(crg.resetn);
        axi_m.clk.bind(crg.clk);
        axi_m.reset.bind(crg.resetn);

        // Enable AXI Protocol Checker on the slave adapter (disable resp_check so
        // intentional SLVERR/DECERR tests pass cleanly while checking all timing/rules)
        AXIPCConfig pc_cfg = AXIPCConfig::all_enabled();
        pc_cfg.check_axi_responses(false);
        pc_cfg.check_axi_handshakes(true, 100);
        axi_s.enable_protocol_checker(pc_cfg);

        // Enable Watchdog (non-fatal warning so we can test timeout detection cleanly)
        axi_s.enable_watchdog(rtl2c::WatchdogConfig{/*timeout_cycles=*/12, /*fatal=*/false});

        // Bind AxiSlaveAdapter -> HeteroAxiPipe (bool / uint32_t / uint64_t ports!)
        axi_s.bind_aw(pipe.s_awvalid, pipe.s_awready, pipe.s_awaddr,
                      pipe.s_awlen, pipe.s_awsize, pipe.s_awburst, pipe.s_awid);
        axi_s.bind_awprot(pipe.s_awprot);
        axi_s.bind_awcache(pipe.s_awcache);
        axi_s.bind_w(pipe.s_wvalid, pipe.s_wready, pipe.s_wdata, pipe.s_wstrb, pipe.s_wlast);
        axi_s.bind_b(pipe.s_bvalid, pipe.s_bready, pipe.s_bresp, pipe.s_bid);
        axi_s.bind_ar(pipe.s_arvalid, pipe.s_arready, pipe.s_araddr,
                      pipe.s_arlen, pipe.s_arsize, pipe.s_arburst, pipe.s_arid);
        axi_s.bind_arprot(pipe.s_arprot);
        axi_s.bind_arcache(pipe.s_arcache);
        axi_s.bind_r(pipe.s_rvalid, pipe.s_rready, pipe.s_rdata,
                     pipe.s_rresp, pipe.s_rlast, pipe.s_rid);

        // Bind HeteroAxiPipe -> AxiMasterAdapter (omitted qos/region/lock auto tied off!)
        axi_m.bind_aw(pipe.m_awvalid, pipe.m_awready, pipe.m_awaddr,
                      pipe.m_awlen, pipe.m_awsize, pipe.m_awburst, pipe.m_awid);
        axi_m.bind_awprot(pipe.m_awprot);
        axi_m.bind_awcache(pipe.m_awcache);
        axi_m.bind_w(pipe.m_wvalid, pipe.m_wready, pipe.m_wdata, pipe.m_wstrb, pipe.m_wlast);
        axi_m.bind_b(pipe.m_bvalid, pipe.m_bready, pipe.m_bresp, pipe.m_bid);
        axi_m.bind_ar(pipe.m_arvalid, pipe.m_arready, pipe.m_araddr,
                      pipe.m_arlen, pipe.m_arsize, pipe.m_arburst, pipe.m_arid);
        axi_m.bind_arprot(pipe.m_arprot);
        axi_m.bind_arcache(pipe.m_arcache);
        axi_m.bind_r(pipe.m_rvalid, pipe.m_rready, pipe.m_rdata,
                     pipe.m_rresp, pipe.m_rlast, pipe.m_rid);

        // Connect TLM endpoints
        init_sock.bind(axi_s.target_socket());
        axi_m.initiator_socket().bind(ram.tgt_socket);

        SC_THREAD(run_tests);
    }

    tlm::tlm_response_status do_tlm(bool is_write,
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
        init_sock->b_transport(gp, delay);
        return gp.get_response_status();
    }

    void run_tests() {
        crg.wait_reset_release();
        crg.wait_cycles(2);

        // 1) Single-beat 64-bit write/read
        uint64_t w64 = 0x0123456789ABCDEFULL, r64 = 0;
        assert(do_tlm(true, 0x000, &w64, 8) == tlm::TLM_OK_RESPONSE);
        assert(do_tlm(false, 0x000, &r64, 8) == tlm::TLM_OK_RESPONSE);
        assert(r64 == w64);

        // 2) Multi-beat 128-byte INCR burst (16 x 64-bit beats)
        std::array<uint8_t, 128> wbuf{}, rbuf{};
        for (size_t i = 0; i < wbuf.size(); ++i) {
            wbuf[i] = static_cast<uint8_t>((i * 7 + 0x13) & 0xFF);
        }
        assert(do_tlm(true, 0x100, wbuf.data(), wbuf.size()) == tlm::TLM_OK_RESPONSE);
        assert(do_tlm(false, 0x100, rbuf.data(), rbuf.size()) == tlm::TLM_OK_RESPONSE);
        assert(wbuf == rbuf);

        // 3) Unaligned narrow transfer (offset 0x103, 5 bytes)
        std::array<uint8_t, 5> unaligned_w{0xDE, 0xAD, 0xBE, 0xEF, 0x42};
        std::array<uint8_t, 5> unaligned_r{};
        assert(do_tlm(true, 0x103, unaligned_w.data(), unaligned_w.size()) == tlm::TLM_OK_RESPONSE);
        assert(do_tlm(false, 0x103, unaligned_r.data(), unaligned_r.size()) == tlm::TLM_OK_RESPONSE);
        assert(unaligned_w == unaligned_r);
        // Neighbors must remain untouched
        assert(ram.mem[0x102] == wbuf[2]);
        assert(ram.mem[0x108] == wbuf[8]);

        // 4) Sparse WSTRB byte-enable write
        uint64_t base_val = 0x1122334455667788ULL;
        assert(do_tlm(true, 0x200, &base_val, 8) == tlm::TLM_OK_RESPONSE);
        uint64_t patch_val = 0xAABBCCDDEEFF0099ULL;
        unsigned char be[8] = {TLM_BYTE_ENABLED, TLM_BYTE_DISABLED, TLM_BYTE_ENABLED, TLM_BYTE_DISABLED,
                               TLM_BYTE_DISABLED, TLM_BYTE_ENABLED, TLM_BYTE_DISABLED, TLM_BYTE_ENABLED};
        assert(do_tlm(true, 0x200, &patch_val, 8, be, 8) == tlm::TLM_OK_RESPONSE);
        assert(do_tlm(false, 0x200, &r64, 8) == tlm::TLM_OK_RESPONSE);
        assert(r64 == 0xAA22CC4455FF7799ULL);

        // 5) Heavy backpressure stalls (2 out of every 3 cycles stalled)
        pipe.enable_periodic_stall = true;
        std::array<uint8_t, 64> stall_w{}, stall_r{};
        for (size_t i = 0; i < stall_w.size(); ++i) {
            stall_w[i] = static_cast<uint8_t>(0xA0 + i);
        }
        assert(do_tlm(true, 0x300, stall_w.data(), stall_w.size()) == tlm::TLM_OK_RESPONSE);
        assert(do_tlm(false, 0x300, stall_r.data(), stall_r.size()) == tlm::TLM_OK_RESPONSE);
        assert(stall_w == stall_r);
        pipe.enable_periodic_stall = false;

        // 6) SLVERR and DECERR propagation across PinAdapter + bridges
        uint64_t err_val = 0x12345678ULL;
        assert(do_tlm(true, 0x1000, &err_val, 8) == tlm::TLM_GENERIC_ERROR_RESPONSE);
        assert(do_tlm(false, 0x2000, &err_val, 8) == tlm::TLM_ADDRESS_ERROR_RESPONSE);

        // 7) AxiWatchdog AW stall detection + mid-flight warm reset abort & recovery
        sc_core::sc_report_handler::set_handler(watchdog_report_handler);
        g_watchdog_warnings = 0;
        pipe.force_aw_hang = true;
        sc_core::sc_spawn([this]() {
            uint64_t val = 0x5555666677778888ULL;
            hang_tx_status = do_tlm(true, 0x400, &val, 8);
            hang_tx_done = true;
        });

        // Wait until watchdog detects AW stall
        sc_core::wait(axi_s.watchdog()->timeout_event());
        assert(axi_s.watchdog()->timed_out());
        assert(axi_s.watchdog()->last_stalled_channel() == rtl2c::WatchdogChannel::AW);
        assert(g_watchdog_warnings >= 1);
        assert(!hang_tx_done);

        // Trigger warm reset to cleanly abort the hung AXI write
        pipe.force_aw_hang = false;
        crg.pulse_reset(4);
        crg.wait_cycles(3);
        assert(hang_tx_done);
        assert(hang_tx_status == tlm::TLM_GENERIC_ERROR_RESPONSE);
        sc_core::sc_report_handler::set_handler(sc_core::sc_report_handler::default_handler);

        // Verify full recovery after warm reset
        uint64_t post_w = 0xBEEFCAFE12345678ULL, post_r = 0;
        assert(do_tlm(true, 0x400, &post_w, 8) == tlm::TLM_OK_RESPONSE);
        assert(do_tlm(false, 0x400, &post_r, 8) == tlm::TLM_OK_RESPONSE);
        assert(post_r == post_w);

        sc_core::sc_stop();
    }
};

}  // namespace

int sc_main(int, char**) {
    AxiLoopbackTop top("axi_loopback_top");
    sc_core::sc_start();
    std::cout << "[PASS] test_axi_loopback" << std::endl;
    return 0;
}
