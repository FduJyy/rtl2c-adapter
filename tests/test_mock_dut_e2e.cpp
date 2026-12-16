#include <array>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <vector>

#include <systemc.h>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include "rtl2c/rtl2c_adapter.h"

namespace {

// -----------------------------------------------------------------------------
// MockDmaDut: simulates a pre-converted Verilator SystemC DUT Model with
// heterogeneous bit-level ports (`bool`, `uint32_t`, `uint64_t`, `sc_bv<128>`):
//
// 1) APB4 Slave CSR interface (`pclk`/`presetn`, `bool` + `uint32_t`):
//    - 0x00 CTRL    : [0]=START, [1]=IRQ_CLEAR
//    - 0x04 STATUS  : [0]=BUSY,  [1]=DONE, [2]=ERR
//    - 0x08 SRC_ADDR: source address in external TLM RAM
//    - 0x0C DST_ADDR: destination address in external TLM RAM
//    - 0x10 LENGTH  : transfer byte length (multiple of 16 bytes)
//    - 0x14 SCRATCH : general R/W register (tests APB4 PSTRB)
// 2) AXI4 Slave 64-bit Scratchpad SRAM (`aclk`/`aresetn`, `uint64_t` data,
//    omits awqos/awregion/awcache/awprot/awlock/awuser -> exercises Tie-Off)
// 3) AXI4 Master 128-bit DMA Engine (`aclk`/`aresetn`, `sc_bv<128>` data,
//    `uint32_t` addr/len/size/burst/id/wstrb/resp)
// 4) Sideband IRQ output (`sc_out<bool> irq`)
// -----------------------------------------------------------------------------
struct MockDmaDut : sc_core::sc_module {
    // Independent bus clock & reset domains
    sc_core::sc_in<bool> pclk{"pclk"};
    sc_core::sc_in<bool> presetn{"presetn"};
    sc_core::sc_in<bool> aclk{"aclk"};
    sc_core::sc_in<bool> aresetn{"aresetn"};

    // Sideband signal
    sc_core::sc_out<bool> irq{"irq"};

    // APB4 Slave ports (bool + uint32_t)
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

    // AXI4 Slave ports (64-bit uint64_t data, stripped optional signals)
    sc_core::sc_in<bool> s_awvalid{"s_awvalid"};
    sc_core::sc_out<bool> s_awready{"s_awready"};
    sc_core::sc_in<uint32_t> s_awaddr{"s_awaddr"};
    sc_core::sc_in<uint32_t> s_awlen{"s_awlen"};
    sc_core::sc_in<uint32_t> s_awsize{"s_awsize"};
    sc_core::sc_in<uint32_t> s_awburst{"s_awburst"};
    sc_core::sc_in<uint32_t> s_awid{"s_awid"};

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

    sc_core::sc_out<bool> s_rvalid{"s_rvalid"};
    sc_core::sc_in<bool> s_rready{"s_rready"};
    sc_core::sc_out<uint64_t> s_rdata{"s_rdata"};
    sc_core::sc_out<uint32_t> s_rresp{"s_rresp"};
    sc_core::sc_out<uint32_t> s_rid{"s_rid"};
    sc_core::sc_out<bool> s_rlast{"s_rlast"};

    // AXI4 Master DMA ports (128-bit sc_bv<128> data + uint32_t control)
    sc_core::sc_out<bool> m_awvalid{"m_awvalid"};
    sc_core::sc_in<bool> m_awready{"m_awready"};
    sc_core::sc_out<uint32_t> m_awaddr{"m_awaddr"};
    sc_core::sc_out<uint32_t> m_awlen{"m_awlen"};
    sc_core::sc_out<uint32_t> m_awsize{"m_awsize"};
    sc_core::sc_out<uint32_t> m_awburst{"m_awburst"};
    sc_core::sc_out<uint32_t> m_awid{"m_awid"};

    sc_core::sc_out<bool> m_wvalid{"m_wvalid"};
    sc_core::sc_in<bool> m_wready{"m_wready"};
    sc_core::sc_out<sc_dt::sc_bv<128>> m_wdata{"m_wdata"};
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

    sc_core::sc_in<bool> m_rvalid{"m_rvalid"};
    sc_core::sc_out<bool> m_rready{"m_rready"};
    sc_core::sc_in<sc_dt::sc_bv<128>> m_rdata{"m_rdata"};
    sc_core::sc_in<uint32_t> m_rresp{"m_rresp"};
    sc_core::sc_in<uint32_t> m_rid{"m_rid"};
    sc_core::sc_in<bool> m_rlast{"m_rlast"};

    SC_HAS_PROCESS(MockDmaDut);

    explicit MockDmaDut(sc_core::sc_module_name name) : sc_core::sc_module(name) {
        sram.fill(0);
        irq.initialize(false);
        prdata.initialize(0);
        pready.initialize(false);
        pslverr.initialize(false);

        s_awready.initialize(false);
        s_wready.initialize(false);
        s_bvalid.initialize(false);
        s_bresp.initialize(0);
        s_bid.initialize(0);
        s_arready.initialize(false);
        s_rvalid.initialize(false);
        s_rdata.initialize(0);
        s_rresp.initialize(0);
        s_rid.initialize(0);
        s_rlast.initialize(false);

        m_awvalid.initialize(false);
        m_wvalid.initialize(false);
        m_bready.initialize(false);
        m_arvalid.initialize(false);
        m_rready.initialize(false);

        SC_METHOD(apb_process);
        sensitive << pclk.pos();
        dont_initialize();

        SC_METHOD(axi_slave_process);
        sensitive << aclk.pos();
        dont_initialize();

        SC_THREAD(dma_master_thread);
    }

private:
    void apb_process() {
        if (!presetn.read()) {
            reg_src = 0;
            reg_dst = 0;
            reg_len = 0;
            reg_scratch = 0;
            reg_start_req = false;
            reg_irq = false;
            irq.write(false);
            pready.write(false);
            pslverr.write(false);
            prdata.write(0);
            return;
        }

        if (psel.read() && !penable.read()) {
            const uint32_t addr = paddr.read();
            pready.write(true);
            pslverr.write(false);
            if (pwrite.read()) {
                const uint32_t val = pwdata.read();
                const uint32_t strb = pstrb.read();
                switch (addr) {
                    case 0x00:
                        if (val & 0x1U) {
                            reg_start_req = true;
                            reg_done = false;
                            reg_err = false;
                            m_dma_kick.notify(sc_core::SC_ZERO_TIME);
                        }
                        if (val & 0x2U) {
                            reg_irq = false;
                        }
                        break;
                    case 0x08: reg_src = val; break;
                    case 0x0C: reg_dst = val; break;
                    case 0x10: reg_len = val; break;
                    case 0x14:
                        for (int b = 0; b < 4; ++b) {
                            if ((strb >> b) & 1U) {
                                const uint32_t mask = 0xFFU << (b * 8);
                                reg_scratch = (reg_scratch & ~mask) | (val & mask);
                            }
                        }
                        break;
                    default:
                        pslverr.write(true);
                        break;
                }
            } else {
                switch (addr) {
                    case 0x00: prdata.write(0); break;
                    case 0x04:
                        prdata.write((reg_busy ? 1U : 0U) |
                                     (reg_done ? 2U : 0U) |
                                     (reg_err ? 4U : 0U));
                        break;
                    case 0x08: prdata.write(reg_src); break;
                    case 0x0C: prdata.write(reg_dst); break;
                    case 0x10: prdata.write(reg_len); break;
                    case 0x14: prdata.write(reg_scratch); break;
                    default:
                        prdata.write(0);
                        pslverr.write(true);
                        break;
                }
            }
        } else {
            pready.write(false);
            pslverr.write(false);
        }
        irq.write(reg_irq);
    }

    // Simple synchronous AXI4 Slave serving 64-bit internal SRAM
    void axi_slave_process() {
        if (!aresetn.read()) {
            sw_state = SW_IDLE;
            sr_state = SR_IDLE;
            s_awready.write(false);
            s_wready.write(false);
            s_bvalid.write(false);
            s_arready.write(false);
            s_rvalid.write(false);
            s_rlast.write(false);
            return;
        }

        // Write FSM
        switch (sw_state) {
            case SW_IDLE:
                s_awready.write(true);
                s_wready.write(false);
                s_bvalid.write(false);
                if (s_awvalid.read() && s_awready.read()) {
                    sw_addr = s_awaddr.read();
                    sw_beats_left = s_awlen.read() + 1;
                    sw_id = s_awid.read();
                    s_awready.write(false);
                    s_wready.write(true);
                    sw_state = SW_DATA;
                }
                break;
            case SW_DATA:
                if (s_wvalid.read() && s_wready.read()) {
                    const uint64_t data = s_wdata.read();
                    const uint32_t strb = s_wstrb.read();
                    const uint32_t base = (sw_addr & ~7U) % sram.size();
                    for (uint32_t b = 0; b < 8; ++b) {
                        if ((strb >> b) & 1U) {
                            sram[base + b] = static_cast<uint8_t>((data >> (b * 8)) & 0xFFU);
                        }
                    }
                    sw_addr += 8;
                    --sw_beats_left;
                    if (s_wlast.read() || sw_beats_left == 0) {
                        s_wready.write(false);
                        s_bvalid.write(true);
                        s_bresp.write(0);
                        s_bid.write(sw_id);
                        sw_state = SW_RESP;
                    }
                }
                break;
            case SW_RESP:
                if (s_bvalid.read() && s_bready.read()) {
                    s_bvalid.write(false);
                    s_awready.write(true);
                    sw_state = SW_IDLE;
                }
                break;
        }

        // Read FSM
        switch (sr_state) {
            case SR_IDLE:
                s_arready.write(true);
                s_rvalid.write(false);
                s_rlast.write(false);
                if (s_arvalid.read() && s_arready.read()) {
                    sr_addr = s_araddr.read();
                    sr_beats_left = s_arlen.read() + 1;
                    sr_id = s_arid.read();
                    s_arready.write(false);
                    drive_sram_rbeat();
                    sr_state = SR_DATA;
                }
                break;
            case SR_DATA:
                if (s_rvalid.read() && s_rready.read()) {
                    if (sr_beats_left == 1) {
                        s_rvalid.write(false);
                        s_rlast.write(false);
                        s_arready.write(true);
                        sr_state = SR_IDLE;
                    } else {
                        --sr_beats_left;
                        sr_addr += 8;
                        drive_sram_rbeat();
                    }
                }
                break;
        }
    }

    void drive_sram_rbeat() {
        const uint32_t base = (sr_addr & ~7U) % sram.size();
        uint64_t val = 0;
        for (uint32_t b = 0; b < 8; ++b) {
            val |= static_cast<uint64_t>(sram[base + b]) << (b * 8);
        }
        s_rdata.write(val);
        s_rresp.write(0);
        s_rid.write(sr_id);
        s_rlast.write(sr_beats_left == 1);
        s_rvalid.write(true);
    }

    // AXI4 Master 128-bit DMA Engine thread
    void dma_master_thread() {
        while (true) {
            while (!aresetn.read()) {
                m_awvalid.write(false);
                m_wvalid.write(false);
                m_bready.write(false);
                m_arvalid.write(false);
                m_rready.write(false);
                reg_busy = false;
                sc_core::wait(aclk.posedge_event());
            }

            if (!reg_start_req) {
                sc_core::wait(m_dma_kick | aresetn.negedge_event());
                continue;
            }

            reg_start_req = false;
            reg_busy = true;
            const uint32_t total_beats = reg_len / 16;  // 128-bit = 16 bytes/beat
            assert(total_beats > 0 && (reg_len % 16) == 0);
            std::vector<sc_dt::sc_bv<128>> fifo(total_beats);

            // 1) Issue AXI4 Read Burst from SRC_ADDR
            sc_core::wait(aclk.posedge_event());
            m_araddr.write(reg_src);
            m_arlen.write(total_beats - 1);
            m_arsize.write(4);  // 2^4 = 16 bytes
            m_arburst.write(1); // INCR
            m_arid.write(3);
            m_arvalid.write(true);
            do {
                sc_core::wait(aclk.posedge_event());
            } while (!m_arready.read());
            m_arvalid.write(false);

            m_rready.write(true);
            for (uint32_t i = 0; i < total_beats; ++i) {
                do {
                    sc_core::wait(aclk.posedge_event());
                } while (!m_rvalid.read());
                fifo[i] = m_rdata.read();
                if (m_rresp.read() != 0) {
                    reg_err = true;
                }
                assert(m_rlast.read() == (i + 1 == total_beats));
            }
            m_rready.write(false);

            // 2) Issue AXI4 Write Burst to DST_ADDR
            m_awaddr.write(reg_dst);
            m_awlen.write(total_beats - 1);
            m_awsize.write(4);  // 16 bytes
            m_awburst.write(1); // INCR
            m_awid.write(5);
            m_awvalid.write(true);
            do {
                sc_core::wait(aclk.posedge_event());
            } while (!m_awready.read());
            m_awvalid.write(false);

            for (uint32_t i = 0; i < total_beats; ++i) {
                m_wdata.write(fifo[i]);
                m_wstrb.write(0xFFFFU);
                m_wlast.write(i + 1 == total_beats);
                m_wvalid.write(true);
                do {
                    sc_core::wait(aclk.posedge_event());
                } while (!m_wready.read());
            }
            m_wvalid.write(false);
            m_wlast.write(false);

            m_bready.write(true);
            do {
                sc_core::wait(aclk.posedge_event());
            } while (!m_bvalid.read());
            if (m_bresp.read() != 0) {
                reg_err = true;
            }
            m_bready.write(false);

            reg_busy = false;
            reg_done = true;
            reg_irq = true;
        }
    }

    enum { SW_IDLE, SW_DATA, SW_RESP } sw_state = SW_IDLE;
    enum { SR_IDLE, SR_DATA } sr_state = SR_IDLE;
    uint32_t sw_addr = 0, sw_beats_left = 0, sw_id = 0;
    uint32_t sr_addr = 0, sr_beats_left = 0, sr_id = 0;
    std::array<uint8_t, 512> sram{};

    uint32_t reg_src = 0, reg_dst = 0, reg_len = 0, reg_scratch = 0;
    bool reg_start_req = false, reg_busy = false, reg_done = false, reg_err = false;
    bool reg_irq = false;
    sc_core::sc_event m_dma_kick;
};

// -----------------------------------------------------------------------------
// MockDmaWrapper: Textbook Adapter Wrapper enclosing MockDmaDut
// -----------------------------------------------------------------------------
struct MockDmaWrapper : sc_core::sc_module {
    sc_core::sc_in<bool> pclk{"pclk"};
    sc_core::sc_in<bool> presetn{"presetn"};
    sc_core::sc_in<bool> aclk{"aclk"};
    sc_core::sc_in<bool> aresetn{"aresetn"};

    // Sideband signal exposed directly
    sc_core::sc_out<bool> irq{"irq"};

    rtl2c::ApbSlaveAdapter<32, 32> apb_s{"apb_s"};
    rtl2c::AxiSlaveAdapter<32, 64, 4> axi_s{"axi_s"};
    rtl2c::AxiMasterAdapter<32, 128, 4> axi_m{"axi_m"};
    MockDmaDut dut{"dut"};

    explicit MockDmaWrapper(sc_core::sc_module_name name) : sc_core::sc_module(name) {
        // Clocks & resets (per-bus independent binding)
        apb_s.clk.bind(pclk);
        apb_s.reset.bind(presetn);
        dut.pclk.bind(pclk);
        dut.presetn.bind(presetn);

        axi_s.clk.bind(aclk);
        axi_s.reset.bind(aresetn);
        axi_m.clk.bind(aclk);
        axi_m.reset.bind(aresetn);
        dut.aclk.bind(aclk);
        dut.aresetn.bind(aresetn);

        // Sideband
        dut.irq.bind(irq);

        // Bind APB4 Slave (bool + uint32_t)
        apb_s.bind_apb4(dut.psel, dut.penable, dut.pwrite, dut.paddr,
                        dut.pwdata, dut.pstrb, dut.pprot, dut.prdata,
                        dut.pready, dut.pslverr);

        // Bind AXI4 Slave (bool + uint32_t + uint64_t; omitted optional pins auto tied off!)
        axi_s.bind_aw(dut.s_awvalid, dut.s_awready, dut.s_awaddr,
                      dut.s_awlen, dut.s_awsize, dut.s_awburst, dut.s_awid);
        axi_s.bind_w(dut.s_wvalid, dut.s_wready, dut.s_wdata, dut.s_wstrb, dut.s_wlast);
        axi_s.bind_b(dut.s_bvalid, dut.s_bready, dut.s_bresp, dut.s_bid);
        axi_s.bind_ar(dut.s_arvalid, dut.s_arready, dut.s_araddr,
                      dut.s_arlen, dut.s_arsize, dut.s_arburst, dut.s_arid);
        axi_s.bind_r(dut.s_rvalid, dut.s_rready, dut.s_rdata,
                     dut.s_rresp, dut.s_rlast, dut.s_rid);

        // Bind AXI4 Master (bool + uint32_t + sc_bv<128>; omitted optional pins auto tied off!)
        axi_m.bind_aw(dut.m_awvalid, dut.m_awready, dut.m_awaddr,
                      dut.m_awlen, dut.m_awsize, dut.m_awburst, dut.m_awid);
        axi_m.bind_w(dut.m_wvalid, dut.m_wready, dut.m_wdata, dut.m_wstrb, dut.m_wlast);
        axi_m.bind_b(dut.m_bvalid, dut.m_bready, dut.m_bresp, dut.m_bid);
        axi_m.bind_ar(dut.m_arvalid, dut.m_arready, dut.m_araddr,
                      dut.m_arlen, dut.m_arsize, dut.m_arburst, dut.m_arid);
        axi_m.bind_r(dut.m_rvalid, dut.m_rready, dut.m_rdata,
                     dut.m_rresp, dut.m_rlast, dut.m_rid);

        // Enable protocol checkers and watchdogs on all buses
        axi_s.enable_protocol_checker(AXIPCConfig::all_enabled());
        axi_m.enable_protocol_checker(AXIPCConfig::all_enabled());
        axi_s.enable_watchdog(rtl2c::WatchdogConfig{100, true});
        axi_m.enable_watchdog(rtl2c::WatchdogConfig{100, true});
        apb_s.set_watchdog(rtl2c::WatchdogConfig{50, true});
    }

    auto& apb_target_socket() { return apb_s.target_socket(); }
    auto& axi_slave_target_socket() { return axi_s.target_socket(); }
    auto& axi_master_initiator_socket() { return axi_m.initiator_socket(); }

    void enable_vcd(sc_core::sc_trace_file* tf) {
        apb_s.enable_vcd(tf, "dut_wrap.apb");
        axi_s.enable_vcd(tf, "dut_wrap.axi_s");
        axi_m.enable_vcd(tf, "dut_wrap.axi_m");
        sc_core::sc_trace(tf, irq, "dut_wrap.irq");
    }
};

// External TLM-2.0 system memory accessed by the DUT's AXI4 Master DMA
struct ExternalTlmMemory : sc_core::sc_module {
    tlm_utils::simple_target_socket<ExternalTlmMemory> tgt_socket{"tgt_socket"};
    std::vector<uint8_t> mem;

    explicit ExternalTlmMemory(sc_core::sc_module_name name, size_t size = 8192)
        : sc_core::sc_module(name), mem(size, 0) {
        tgt_socket.register_b_transport(this, &ExternalTlmMemory::b_transport);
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
        } else {
            std::memcpy(ptr, mem.data() + addr, len);
        }
        gp.set_response_status(tlm::TLM_OK_RESPONSE);
    }
};

struct E2eTop : sc_core::sc_module {
    rtl2c::ClockResetGen crg{"crg", sc_core::sc_time(10, sc_core::SC_NS), 4};
    sc_core::sc_signal<bool> irq_sig{"irq_sig", false};

    tlm_utils::simple_initiator_socket<E2eTop> apb_init{"apb_init"};
    tlm_utils::simple_initiator_socket<E2eTop> axi_init{"axi_init"};

    MockDmaWrapper wrapper{"wrapper"};
    ExternalTlmMemory ext_mem{"ext_mem", 8192};

    SC_HAS_PROCESS(E2eTop);

    E2eTop(sc_core::sc_module_name name, sc_core::sc_trace_file* vcd_tf)
        : sc_core::sc_module(name) {
        wrapper.pclk.bind(crg.clk);
        wrapper.presetn.bind(crg.resetn);
        wrapper.aclk.bind(crg.clk);
        wrapper.aresetn.bind(crg.resetn);
        wrapper.irq.bind(irq_sig);

        apb_init.bind(wrapper.apb_target_socket());
        axi_init.bind(wrapper.axi_slave_target_socket());
        wrapper.axi_master_initiator_socket().bind(ext_mem.tgt_socket);

        if (vcd_tf) {
            wrapper.enable_vcd(vcd_tf);
        }

        SC_THREAD(run_e2e);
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
        apb_init->b_transport(gp, d);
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
        apb_init->b_transport(gp, d);
        assert(gp.get_response_status() == tlm::TLM_OK_RESPONSE);
        return val;
    }

    void axi_rw(bool is_write, uint32_t addr, void* buf, unsigned int len) {
        tlm::tlm_generic_payload gp;
        gp.set_command(is_write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND);
        gp.set_address(addr);
        gp.set_data_ptr(reinterpret_cast<unsigned char*>(buf));
        gp.set_data_length(len);
        gp.set_streaming_width(len);
        sc_core::sc_time d = sc_core::SC_ZERO_TIME;
        axi_init->b_transport(gp, d);
        assert(gp.get_response_status() == tlm::TLM_OK_RESPONSE);
    }

    void run_e2e() {
        crg.wait_reset_release();
        crg.wait_cycles(2);

        // 1) Test APB4 CSR register + PSTRB partial byte write
        apb_write32(0x14, 0x11223344U);
        assert(apb_read32(0x14) == 0x11223344U);
        unsigned char be[4] = {TLM_BYTE_ENABLED, TLM_BYTE_DISABLED,
                               TLM_BYTE_ENABLED, TLM_BYTE_DISABLED};
        apb_write32(0x14, 0xAA99BB88U, be);
        assert(apb_read32(0x14) == 0x11993388U);

        // 2) Test AXI4 Slave 64-bit SRAM burst write & readback
        std::array<uint8_t, 128> sram_w{}, sram_r{};
        for (size_t i = 0; i < sram_w.size(); ++i) {
            sram_w[i] = static_cast<uint8_t>(i ^ 0x5A);
        }
        axi_rw(true, 0x40, sram_w.data(), sram_w.size());
        axi_rw(false, 0x40, sram_r.data(), sram_r.size());
        assert(sram_w == sram_r);

        // 3) Populate External TLM Memory at SRC_ADDR = 0x200 with 256 bytes
        constexpr uint32_t kSrc = 0x200;
        constexpr uint32_t kDst = 0x600;
        constexpr uint32_t kLen = 256;  // 16 beats x 128-bit
        for (uint32_t i = 0; i < kLen; ++i) {
            ext_mem.mem[kSrc + i] = static_cast<uint8_t>((i * 13 + 0x29) & 0xFF);
            ext_mem.mem[kDst + i] = 0x00;
        }

        // 4) Configure DMA via APB4 and kick it off
        apb_write32(0x08, kSrc);
        apb_write32(0x0C, kDst);
        apb_write32(0x10, kLen);
        assert(!irq_sig.read());
        apb_write32(0x00, 0x1U);  // CTRL.START

        // 5) Wait for IRQ Sideband signal assertion from MockDmaDut
        if (!irq_sig.read()) {
            sc_core::wait(irq_sig.posedge_event());
        }
        assert(irq_sig.read());

        // 6) Verify STATUS.DONE == 1, BUSY == 0, ERR == 0
        const uint32_t status = apb_read32(0x04);
        assert((status & 0x7U) == 0x2U);

        // 7) Verify external TLM memory byte-for-byte across all 256 bytes
        assert(std::memcmp(ext_mem.mem.data() + kSrc,
                           ext_mem.mem.data() + kDst, kLen) == 0);

        // 8) Clear IRQ via APB4 and verify Sideband deassertion
        apb_write32(0x00, 0x2U);  // CTRL.IRQ_CLEAR
        crg.wait_cycles(2);
        assert(!irq_sig.read());

        sc_core::sc_stop();
    }
};

}  // namespace

int sc_main(int, char**) {
    const std::string vcd_base = "mock_dut_e2e";
    sc_core::sc_trace_file* vcd_tf = sc_core::sc_create_vcd_trace_file(vcd_base.c_str());
    assert(vcd_tf != nullptr);

    {
        E2eTop top("e2e_top", vcd_tf);
        sc_core::sc_start();
    }

    sc_core::sc_close_vcd_trace_file(vcd_tf);

    // Verify VCD waveform file was generated and non-empty
    std::ifstream ifs(vcd_base + ".vcd", std::ios::binary | std::ios::ate);
    assert(ifs.is_open());
    assert(ifs.tellg() > 0);

    std::cout << "[PASS] test_mock_dut_e2e (VCD size: " << ifs.tellg()
              << " bytes)" << std::endl;
    return 0;
}
