#pragma once

#include <systemc.h>

#include "rtl2c/rtl2c_adapter.h"
#include "Vvec_accel.h"

// -----------------------------------------------------------------------------
// VecAccelWrapper (Adapter Wrapper)
//
// Encloses the pure bit-level `Vvec_accel` DUT Model and exposes:
//   - apb_target_socket()         -> TLM-2.0 Target for CSR configuration
//   - axi_slave_target_socket()   -> TLM-2.0 Target for 64-bit bias SRAM access
//   - axi_master_initiator_socket()-> TLM-2.0 Initiator for 128-bit DMA traffic
//   - pclk / presetn, aclk / aresetn, irq (Sideband)
// -----------------------------------------------------------------------------
class VecAccelWrapper : public sc_core::sc_module {
public:
    sc_core::sc_in<bool> pclk{"pclk"};
    sc_core::sc_in<bool> presetn{"presetn"};
    sc_core::sc_in<bool> aclk{"aclk"};
    sc_core::sc_in<bool> aresetn{"aresetn"};

    sc_core::sc_out<bool> irq{"irq"};

    rtl2c::ApbSlaveAdapter<32, 32> apb_s{"apb_s"};
    rtl2c::AxiSlaveAdapter<32, 64, 4> axi_s{"axi_s"};
    rtl2c::AxiMasterAdapter<32, 128, 4> axi_m{"axi_m"};
    Vvec_accel dut{"dut"};

    explicit VecAccelWrapper(sc_core::sc_module_name name) : sc_core::sc_module(name) {
        // Clocks & resets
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

        // Sideband IRQ
        dut.irq.bind(irq);

        // APB4 Slave (bool + uint32_t)
        apb_s.bind_apb4(dut.psel, dut.penable, dut.pwrite, dut.paddr,
                        dut.pwdata, dut.pstrb, dut.pprot, dut.prdata,
                        dut.pready, dut.pslverr);

        // AXI4 Slave (64-bit uint64_t data; omitted qos/region/cache/prot/lock/user auto tied off)
        axi_s.bind_aw(dut.s_axi_awvalid, dut.s_axi_awready, dut.s_axi_awaddr,
                      dut.s_axi_awlen, dut.s_axi_awsize, dut.s_axi_awburst, dut.s_axi_awid);
        axi_s.bind_w(dut.s_axi_wvalid, dut.s_axi_wready, dut.s_axi_wdata,
                     dut.s_axi_wstrb, dut.s_axi_wlast);
        axi_s.bind_b(dut.s_axi_bvalid, dut.s_axi_bready, dut.s_axi_bresp, dut.s_axi_bid);
        axi_s.bind_ar(dut.s_axi_arvalid, dut.s_axi_arready, dut.s_axi_araddr,
                      dut.s_axi_arlen, dut.s_axi_arsize, dut.s_axi_arburst, dut.s_axi_arid);
        axi_s.bind_r(dut.s_axi_rvalid, dut.s_axi_rready, dut.s_axi_rdata,
                     dut.s_axi_rresp, dut.s_axi_rlast, dut.s_axi_rid);

        // AXI4 Master (128-bit sc_bv<128> data + uint32_t control; omitted optional pins auto tied off)
        axi_m.bind_aw(dut.m_axi_awvalid, dut.m_axi_awready, dut.m_axi_awaddr,
                      dut.m_axi_awlen, dut.m_axi_awsize, dut.m_axi_awburst, dut.m_axi_awid);
        axi_m.bind_w(dut.m_axi_wvalid, dut.m_axi_wready, dut.m_axi_wdata,
                     dut.m_axi_wstrb, dut.m_axi_wlast);
        axi_m.bind_b(dut.m_axi_bvalid, dut.m_axi_bready, dut.m_axi_bresp, dut.m_axi_bid);
        axi_m.bind_ar(dut.m_axi_arvalid, dut.m_axi_arready, dut.m_axi_araddr,
                      dut.m_axi_arlen, dut.m_axi_arsize, dut.m_axi_arburst, dut.m_axi_arid);
        axi_m.bind_r(dut.m_axi_rvalid, dut.m_axi_rready, dut.m_axi_rdata,
                     dut.m_axi_rresp, dut.m_axi_rlast, dut.m_axi_rid);

        // Turn on full AXI4 protocol checking & anti-hang watchdogs
        axi_s.enable_protocol_checker(AXIPCConfig::all_enabled());
        axi_m.enable_protocol_checker(AXIPCConfig::all_enabled());
        axi_s.enable_watchdog(rtl2c::WatchdogConfig{128, true});
        axi_m.enable_watchdog(rtl2c::WatchdogConfig{128, true});
        apb_s.set_watchdog(rtl2c::WatchdogConfig{64, true});
    }

    auto& apb_target_socket() { return apb_s.target_socket(); }
    auto& axi_slave_target_socket() { return axi_s.target_socket(); }
    auto& axi_master_initiator_socket() { return axi_m.initiator_socket(); }

    void enable_vcd(sc_core::sc_trace_file* tf) {
        apb_s.enable_vcd(tf, "vec_accel.apb");
        axi_s.enable_vcd(tf, "vec_accel.axi_s");
        axi_m.enable_vcd(tf, "vec_accel.axi_m");
        sc_core::sc_trace(tf, irq, "vec_accel.irq");
    }
};
