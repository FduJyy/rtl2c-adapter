#pragma once

#include <memory>
#include <string>

#include <systemc.h>
#include <tlm>

#include "checkers/config-axilite.h"
#include "checkers/pc-axilite.h"
#include "tlm-bridges/amba.h"
#include "tlm-bridges/axilite2tlm-bridge.h"
#include "tlm-bridges/tlm2axilite-bridge.h"

#include "rtl2c/clock_reset.h"
#include "rtl2c/pin_adapter.h"
#include "rtl2c/watchdog.h"

namespace rtl2c {

// -----------------------------------------------------------------------------
// AxiLiteSlaveAdapter (TLM-to-Pin Transactor for a DUT's AXI4-Lite Slave port)
//
// Wraps Xilinx/libsystemctlm-soc `tlm2axilite_bridge` with:
// - Zero-delta Pin Adapter supporting heterogeneous pre-converted DUT ports
// - Automatic multi-word TLM alignment/splitting via bridge's aligner
// - Automatic Tie-Off for optional signals (awprot / arprot / bresp / rresp)
// - Configurable reset polarity (ActiveLow / ActiveHigh)
// - Optional AXILiteProtocolChecker, AxiWatchdog, and VCD waveform tracing
// -----------------------------------------------------------------------------
template <int ADDR_WIDTH = 32, int DATA_WIDTH = 32>
class AxiLiteSlaveAdapter : public sc_core::sc_module {
public:
    using BridgeType = tlm2axilite_bridge<ADDR_WIDTH, DATA_WIDTH>;
    using CheckerType = AXILiteProtocolChecker<ADDR_WIDTH, DATA_WIDTH>;

    sc_core::sc_in<bool> clk;
    sc_core::sc_in<bool> reset;

    explicit AxiLiteSlaveAdapter(sc_core::sc_module_name name,
                                 ResetPolarity reset_polarity = ResetPolarity::ActiveLow,
                                 bool aligner_enable = true,
                                 bool strict_upper_bits = true)
        : sc_core::sc_module(name),
          clk("clk"),
          reset("reset"),
          m_reset_polarity(reset_polarity),
          m_strict_upper_bits(strict_upper_bits),
          m_bridge("tlm2axilite", aligner_enable),
          m_awvalid("awvalid", basename()),
          m_awready("awready", basename()),
          m_awaddr("awaddr", basename()),
          m_awprot("awprot", basename()),
          m_wvalid("wvalid", basename()),
          m_wready("wready", basename()),
          m_wdata("wdata", basename()),
          m_wstrb("wstrb", basename()),
          m_bvalid("bvalid", basename()),
          m_bready("bready", basename()),
          m_bresp("bresp", basename()),
          m_arvalid("arvalid", basename()),
          m_arready("arready", basename()),
          m_araddr("araddr", basename()),
          m_arprot("arprot", basename()),
          m_rvalid("rvalid", basename()),
          m_rready("rready", basename()),
          m_rdata("rdata", basename()),
          m_rresp("rresp", basename()) {
        m_bridge.clk.bind(clk);
        if (m_reset_polarity == ResetPolarity::ActiveLow) {
            m_bridge.resetn.bind(reset);
        } else {
            m_reset_inv = std::make_unique<ResetInverter>("reset_inv");
            m_resetn_sig = std::make_unique<sc_core::sc_signal<bool>>("resetn_norm", false);
            m_reset_inv->reset_in.bind(reset);
            m_reset_inv->resetn_out.bind(*m_resetn_sig);
            m_bridge.resetn.bind(*m_resetn_sig);
        }
    }

    tlm_utils::simple_target_socket<BridgeType>& target_socket() {
        return m_bridge.tgt_socket;
    }

    BridgeType& raw_bridge() { return m_bridge; }

    // -------------------------------------------------------------------------
    // Debug observability & safety controls (call before sc_start)
    // -------------------------------------------------------------------------
    void enable_protocol_checker(AXILitePCConfig cfg = AXILitePCConfig::all_enabled()) {
        m_checker_enabled = true;
        m_checker_cfg = cfg;
    }

    void enable_watchdog(WatchdogConfig cfg) {
        m_watchdog_cfg = cfg;
    }

    void enable_vcd(sc_core::sc_trace_file* tf, std::string prefix = "") {
        m_vcd_tf = tf;
        m_vcd_prefix = prefix.empty() ? std::string(name()) : std::move(prefix);
    }

    AxiWatchdog* watchdog() { return m_watchdog.get(); }
    CheckerType* protocol_checker() { return m_checker.get(); }

    // -------------------------------------------------------------------------
    // Per-pin binding helpers
    // -------------------------------------------------------------------------
    template <typename T> void bind_awvalid(sc_core::sc_in<T>& p) { m_awvalid.bind_from_bridge(m_bridge.awvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_awready(sc_core::sc_out<T>& p) { m_awready.bind_to_bridge(m_bridge.awready, p, m_strict_upper_bits); }
    template <typename T> void bind_awaddr(sc_core::sc_in<T>& p) { m_awaddr.bind_from_bridge(m_bridge.awaddr, p, m_strict_upper_bits); }
    template <typename T> void bind_awprot(sc_core::sc_in<T>& p) { m_awprot.bind_from_bridge(m_bridge.awprot, p, m_strict_upper_bits); }

    template <typename T> void bind_wvalid(sc_core::sc_in<T>& p) { m_wvalid.bind_from_bridge(m_bridge.wvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_wready(sc_core::sc_out<T>& p) { m_wready.bind_to_bridge(m_bridge.wready, p, m_strict_upper_bits); }
    template <typename T> void bind_wdata(sc_core::sc_in<T>& p) { m_wdata.bind_from_bridge(m_bridge.wdata, p, m_strict_upper_bits); }
    template <typename T> void bind_wstrb(sc_core::sc_in<T>& p) { m_wstrb.bind_from_bridge(m_bridge.wstrb, p, m_strict_upper_bits); }

    template <typename T> void bind_bvalid(sc_core::sc_out<T>& p) { m_bvalid.bind_to_bridge(m_bridge.bvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_bready(sc_core::sc_in<T>& p) { m_bready.bind_from_bridge(m_bridge.bready, p, m_strict_upper_bits); }
    template <typename T> void bind_bresp(sc_core::sc_out<T>& p) { m_bresp.bind_to_bridge(m_bridge.bresp, p, m_strict_upper_bits); }

    template <typename T> void bind_arvalid(sc_core::sc_in<T>& p) { m_arvalid.bind_from_bridge(m_bridge.arvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_arready(sc_core::sc_out<T>& p) { m_arready.bind_to_bridge(m_bridge.arready, p, m_strict_upper_bits); }
    template <typename T> void bind_araddr(sc_core::sc_in<T>& p) { m_araddr.bind_from_bridge(m_bridge.araddr, p, m_strict_upper_bits); }
    template <typename T> void bind_arprot(sc_core::sc_in<T>& p) { m_arprot.bind_from_bridge(m_bridge.arprot, p, m_strict_upper_bits); }

    template <typename T> void bind_rvalid(sc_core::sc_out<T>& p) { m_rvalid.bind_to_bridge(m_bridge.rvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_rready(sc_core::sc_in<T>& p) { m_rready.bind_from_bridge(m_bridge.rready, p, m_strict_upper_bits); }
    template <typename T> void bind_rdata(sc_core::sc_out<T>& p) { m_rdata.bind_to_bridge(m_bridge.rdata, p, m_strict_upper_bits); }
    template <typename T> void bind_rresp(sc_core::sc_out<T>& p) { m_rresp.bind_to_bridge(m_bridge.rresp, p, m_strict_upper_bits); }

    // -------------------------------------------------------------------------
    // Channel-grouped convenience binders
    // -------------------------------------------------------------------------
    template <typename V, typename R, typename A>
    void bind_aw(sc_core::sc_in<V>& awvalid, sc_core::sc_out<R>& awready,
                 sc_core::sc_in<A>& awaddr) {
        bind_awvalid(awvalid);
        bind_awready(awready);
        bind_awaddr(awaddr);
    }

    template <typename V, typename R, typename A, typename P>
    void bind_aw(sc_core::sc_in<V>& awvalid, sc_core::sc_out<R>& awready,
                 sc_core::sc_in<A>& awaddr, sc_core::sc_in<P>& awprot) {
        bind_aw(awvalid, awready, awaddr);
        bind_awprot(awprot);
    }

    template <typename V, typename R, typename D, typename ST>
    void bind_w(sc_core::sc_in<V>& wvalid, sc_core::sc_out<R>& wready,
                sc_core::sc_in<D>& wdata, sc_core::sc_in<ST>& wstrb) {
        bind_wvalid(wvalid);
        bind_wready(wready);
        bind_wdata(wdata);
        bind_wstrb(wstrb);
    }

    template <typename V, typename R, typename RS>
    void bind_b(sc_core::sc_out<V>& bvalid, sc_core::sc_in<R>& bready,
                sc_core::sc_out<RS>& bresp) {
        bind_bvalid(bvalid);
        bind_bready(bready);
        bind_bresp(bresp);
    }

    template <typename V, typename R, typename A>
    void bind_ar(sc_core::sc_in<V>& arvalid, sc_core::sc_out<R>& arready,
                 sc_core::sc_in<A>& araddr) {
        bind_arvalid(arvalid);
        bind_arready(arready);
        bind_araddr(araddr);
    }

    template <typename V, typename R, typename A, typename P>
    void bind_ar(sc_core::sc_in<V>& arvalid, sc_core::sc_out<R>& arready,
                 sc_core::sc_in<A>& araddr, sc_core::sc_in<P>& arprot) {
        bind_ar(arvalid, arready, araddr);
        bind_arprot(arprot);
    }

    template <typename V, typename R, typename D, typename RS>
    void bind_r(sc_core::sc_out<V>& rvalid, sc_core::sc_in<R>& rready,
                sc_core::sc_out<D>& rdata, sc_core::sc_out<RS>& rresp) {
        bind_rvalid(rvalid);
        bind_rready(rready);
        bind_rdata(rdata);
        bind_rresp(rresp);
    }

protected:
    void before_end_of_elaboration() override {
        m_awvalid.tie_off_output(m_bridge.awvalid, false);
        m_awready.tie_off_input(m_bridge.awready, true);
        m_awaddr.tie_off_output(m_bridge.awaddr);
        m_awprot.tie_off_output(m_bridge.awprot);

        m_wvalid.tie_off_output(m_bridge.wvalid, false);
        m_wready.tie_off_input(m_bridge.wready, true);
        m_wdata.tie_off_output(m_bridge.wdata);
        m_wstrb.tie_off_output(m_bridge.wstrb);

        m_bvalid.tie_off_input(m_bridge.bvalid, false);
        m_bready.tie_off_output(m_bridge.bready, false);
        m_bresp.tie_off_input(m_bridge.bresp, sc_dt::sc_bv<2>(AXI_OKAY));

        m_arvalid.tie_off_output(m_bridge.arvalid, false);
        m_arready.tie_off_input(m_bridge.arready, true);
        m_araddr.tie_off_output(m_bridge.araddr);
        m_arprot.tie_off_output(m_bridge.arprot);

        m_rvalid.tie_off_input(m_bridge.rvalid, false);
        m_rready.tie_off_output(m_bridge.rready, false);
        m_rdata.tie_off_input(m_bridge.rdata);
        m_rresp.tie_off_input(m_bridge.rresp, sc_dt::sc_bv<2>(AXI_OKAY));

        if (m_checker_enabled) {
            m_checker = std::make_unique<CheckerType>("axilite_checker", m_checker_cfg);
            m_checker->clk.bind(clk);
            bind_canonical_resetn(m_checker->resetn);

            m_checker->awvalid.bind(m_awvalid.bridge_in_if());
            m_checker->awready.bind(m_awready.bridge_in_if());
            m_checker->awaddr.bind(m_awaddr.bridge_in_if());
            m_checker->awprot.bind(m_awprot.bridge_in_if());

            m_checker->wvalid.bind(m_wvalid.bridge_in_if());
            m_checker->wready.bind(m_wready.bridge_in_if());
            m_checker->wdata.bind(m_wdata.bridge_in_if());
            m_checker->wstrb.bind(m_wstrb.bridge_in_if());

            m_checker->bvalid.bind(m_bvalid.bridge_in_if());
            m_checker->bready.bind(m_bready.bridge_in_if());
            m_checker->bresp.bind(m_bresp.bridge_in_if());

            m_checker->arvalid.bind(m_arvalid.bridge_in_if());
            m_checker->arready.bind(m_arready.bridge_in_if());
            m_checker->araddr.bind(m_araddr.bridge_in_if());
            m_checker->arprot.bind(m_arprot.bridge_in_if());

            m_checker->rvalid.bind(m_rvalid.bridge_in_if());
            m_checker->rready.bind(m_rready.bridge_in_if());
            m_checker->rdata.bind(m_rdata.bridge_in_if());
            m_checker->rresp.bind(m_rresp.bridge_in_if());
        }

        if (m_watchdog_cfg.timeout_cycles > 0) {
            m_const_rlast = std::make_unique<sc_core::sc_signal<bool>>("const_rlast", true);
            m_watchdog = std::make_unique<AxiWatchdog>(
                "axilite_watchdog", m_watchdog_cfg, std::string(name()));
            m_watchdog->clk.bind(clk);
            bind_canonical_resetn(m_watchdog->resetn);
            m_watchdog->awvalid.bind(m_awvalid.bridge_in_if());
            m_watchdog->awready.bind(m_awready.bridge_in_if());
            m_watchdog->wvalid.bind(m_wvalid.bridge_in_if());
            m_watchdog->wready.bind(m_wready.bridge_in_if());
            m_watchdog->bvalid.bind(m_bvalid.bridge_in_if());
            m_watchdog->bready.bind(m_bready.bridge_in_if());
            m_watchdog->arvalid.bind(m_arvalid.bridge_in_if());
            m_watchdog->arready.bind(m_arready.bridge_in_if());
            m_watchdog->rvalid.bind(m_rvalid.bridge_in_if());
            m_watchdog->rready.bind(m_rready.bridge_in_if());
            m_watchdog->rlast.bind(*m_const_rlast);
        }
    }

    void end_of_elaboration() override {
        if (!m_vcd_tf) {
            return;
        }
        sc_core::sc_trace(m_vcd_tf, clk, m_vcd_prefix + ".aclk");
        sc_core::sc_trace(m_vcd_tf, reset, m_vcd_prefix + ".areset");
        m_awvalid.trace(m_vcd_tf, m_vcd_prefix);
        m_awready.trace(m_vcd_tf, m_vcd_prefix);
        m_awaddr.trace(m_vcd_tf, m_vcd_prefix);
        m_awprot.trace(m_vcd_tf, m_vcd_prefix);
        m_wvalid.trace(m_vcd_tf, m_vcd_prefix);
        m_wready.trace(m_vcd_tf, m_vcd_prefix);
        m_wdata.trace(m_vcd_tf, m_vcd_prefix);
        m_wstrb.trace(m_vcd_tf, m_vcd_prefix);
        m_bvalid.trace(m_vcd_tf, m_vcd_prefix);
        m_bready.trace(m_vcd_tf, m_vcd_prefix);
        m_bresp.trace(m_vcd_tf, m_vcd_prefix);
        m_arvalid.trace(m_vcd_tf, m_vcd_prefix);
        m_arready.trace(m_vcd_tf, m_vcd_prefix);
        m_araddr.trace(m_vcd_tf, m_vcd_prefix);
        m_arprot.trace(m_vcd_tf, m_vcd_prefix);
        m_rvalid.trace(m_vcd_tf, m_vcd_prefix);
        m_rready.trace(m_vcd_tf, m_vcd_prefix);
        m_rdata.trace(m_vcd_tf, m_vcd_prefix);
        m_rresp.trace(m_vcd_tf, m_vcd_prefix);
    }

private:
    void bind_canonical_resetn(sc_core::sc_in<bool>& port) {
        if (m_reset_polarity == ResetPolarity::ActiveLow) {
            port.bind(reset);
        } else {
            port.bind(*m_resetn_sig);
        }
    }

    ResetPolarity m_reset_polarity;
    bool m_strict_upper_bits;
    std::unique_ptr<ResetInverter> m_reset_inv;
    std::unique_ptr<sc_core::sc_signal<bool>> m_resetn_sig;

    BridgeType m_bridge;

    ManagedPin<bool> m_awvalid;
    ManagedPin<bool> m_awready;
    ManagedPin<sc_dt::sc_bv<ADDR_WIDTH>> m_awaddr;
    ManagedPin<sc_dt::sc_bv<3>> m_awprot;

    ManagedPin<bool> m_wvalid;
    ManagedPin<bool> m_wready;
    ManagedPin<sc_dt::sc_bv<DATA_WIDTH>> m_wdata;
    ManagedPin<sc_dt::sc_bv<DATA_WIDTH / 8>> m_wstrb;

    ManagedPin<bool> m_bvalid;
    ManagedPin<bool> m_bready;
    ManagedPin<sc_dt::sc_bv<2>> m_bresp;

    ManagedPin<bool> m_arvalid;
    ManagedPin<bool> m_arready;
    ManagedPin<sc_dt::sc_bv<ADDR_WIDTH>> m_araddr;
    ManagedPin<sc_dt::sc_bv<3>> m_arprot;

    ManagedPin<bool> m_rvalid;
    ManagedPin<bool> m_rready;
    ManagedPin<sc_dt::sc_bv<DATA_WIDTH>> m_rdata;
    ManagedPin<sc_dt::sc_bv<2>> m_rresp;

    bool m_checker_enabled = false;
    AXILitePCConfig m_checker_cfg;
    std::unique_ptr<CheckerType> m_checker;

    WatchdogConfig m_watchdog_cfg;
    std::unique_ptr<sc_core::sc_signal<bool>> m_const_rlast;
    std::unique_ptr<AxiWatchdog> m_watchdog;

    sc_core::sc_trace_file* m_vcd_tf = nullptr;
    std::string m_vcd_prefix;
};

// -----------------------------------------------------------------------------
// AxiLiteMasterAdapter (Pin-to-TLM Transactor for a DUT's AXI4-Lite Master port)
//
// Wraps Xilinx/libsystemctlm-soc `axilite2tlm_bridge` with:
// - Zero-delta Pin Adapter supporting heterogeneous pre-converted DUT ports
// - Automatic protocol-legal Tie-Off (awprot/arprot=0, wstrb=all-1s, ready=1)
// - Configurable reset polarity (ActiveLow / ActiveHigh)
// - Optional AXILiteProtocolChecker, AxiWatchdog, and VCD waveform tracing
// -----------------------------------------------------------------------------
template <int ADDR_WIDTH = 32, int DATA_WIDTH = 32>
class AxiLiteMasterAdapter : public sc_core::sc_module {
public:
    using BridgeType = axilite2tlm_bridge<ADDR_WIDTH, DATA_WIDTH>;
    using CheckerType = AXILiteProtocolChecker<ADDR_WIDTH, DATA_WIDTH>;

    sc_core::sc_in<bool> clk;
    sc_core::sc_in<bool> reset;

    explicit AxiLiteMasterAdapter(sc_core::sc_module_name name,
                                  ResetPolarity reset_polarity = ResetPolarity::ActiveLow,
                                  bool strict_upper_bits = true)
        : sc_core::sc_module(name),
          clk("clk"),
          reset("reset"),
          m_reset_polarity(reset_polarity),
          m_strict_upper_bits(strict_upper_bits),
          m_bridge("axilite2tlm"),
          m_awvalid("awvalid", basename()),
          m_awready("awready", basename()),
          m_awaddr("awaddr", basename()),
          m_awprot("awprot", basename()),
          m_wvalid("wvalid", basename()),
          m_wready("wready", basename()),
          m_wdata("wdata", basename()),
          m_wstrb("wstrb", basename()),
          m_bvalid("bvalid", basename()),
          m_bready("bready", basename()),
          m_bresp("bresp", basename()),
          m_arvalid("arvalid", basename()),
          m_arready("arready", basename()),
          m_araddr("araddr", basename()),
          m_arprot("arprot", basename()),
          m_rvalid("rvalid", basename()),
          m_rready("rready", basename()),
          m_rdata("rdata", basename()),
          m_rresp("rresp", basename()) {
        m_bridge.clk.bind(clk);
        if (m_reset_polarity == ResetPolarity::ActiveLow) {
            m_bridge.resetn.bind(reset);
        } else {
            m_reset_inv = std::make_unique<ResetInverter>("reset_inv");
            m_resetn_sig = std::make_unique<sc_core::sc_signal<bool>>("resetn_norm", false);
            m_reset_inv->reset_in.bind(reset);
            m_reset_inv->resetn_out.bind(*m_resetn_sig);
            m_bridge.resetn.bind(*m_resetn_sig);
        }
    }

    tlm_utils::simple_initiator_socket<BridgeType>& initiator_socket() {
        return m_bridge.socket;
    }

    BridgeType& raw_bridge() { return m_bridge; }

    // -------------------------------------------------------------------------
    // Debug observability & safety controls (call before sc_start)
    // -------------------------------------------------------------------------
    void enable_protocol_checker(AXILitePCConfig cfg = AXILitePCConfig::all_enabled()) {
        m_checker_enabled = true;
        m_checker_cfg = cfg;
    }

    void enable_watchdog(WatchdogConfig cfg) {
        m_watchdog_cfg = cfg;
    }

    void enable_vcd(sc_core::sc_trace_file* tf, std::string prefix = "") {
        m_vcd_tf = tf;
        m_vcd_prefix = prefix.empty() ? std::string(name()) : std::move(prefix);
    }

    AxiWatchdog* watchdog() { return m_watchdog.get(); }
    CheckerType* protocol_checker() { return m_checker.get(); }

    // -------------------------------------------------------------------------
    // Per-pin binding helpers (DUT is Bus Master -> Bridge is Bus Slave)
    // -------------------------------------------------------------------------
    template <typename T> void bind_awvalid(sc_core::sc_out<T>& p) { m_awvalid.bind_to_bridge(m_bridge.awvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_awready(sc_core::sc_in<T>& p) { m_awready.bind_from_bridge(m_bridge.awready, p, m_strict_upper_bits); }
    template <typename T> void bind_awaddr(sc_core::sc_out<T>& p) { m_awaddr.bind_to_bridge(m_bridge.awaddr, p, m_strict_upper_bits); }
    template <typename T> void bind_awprot(sc_core::sc_out<T>& p) { m_awprot.bind_to_bridge(m_bridge.awprot, p, m_strict_upper_bits); }

    template <typename T> void bind_wvalid(sc_core::sc_out<T>& p) { m_wvalid.bind_to_bridge(m_bridge.wvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_wready(sc_core::sc_in<T>& p) { m_wready.bind_from_bridge(m_bridge.wready, p, m_strict_upper_bits); }
    template <typename T> void bind_wdata(sc_core::sc_out<T>& p) { m_wdata.bind_to_bridge(m_bridge.wdata, p, m_strict_upper_bits); }
    template <typename T> void bind_wstrb(sc_core::sc_out<T>& p) { m_wstrb.bind_to_bridge(m_bridge.wstrb, p, m_strict_upper_bits); }

    template <typename T> void bind_bvalid(sc_core::sc_in<T>& p) { m_bvalid.bind_from_bridge(m_bridge.bvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_bready(sc_core::sc_out<T>& p) { m_bready.bind_to_bridge(m_bridge.bready, p, m_strict_upper_bits); }
    template <typename T> void bind_bresp(sc_core::sc_in<T>& p) { m_bresp.bind_from_bridge(m_bridge.bresp, p, m_strict_upper_bits); }

    template <typename T> void bind_arvalid(sc_core::sc_out<T>& p) { m_arvalid.bind_to_bridge(m_bridge.arvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_arready(sc_core::sc_in<T>& p) { m_arready.bind_from_bridge(m_bridge.arready, p, m_strict_upper_bits); }
    template <typename T> void bind_araddr(sc_core::sc_out<T>& p) { m_araddr.bind_to_bridge(m_bridge.araddr, p, m_strict_upper_bits); }
    template <typename T> void bind_arprot(sc_core::sc_out<T>& p) { m_arprot.bind_to_bridge(m_bridge.arprot, p, m_strict_upper_bits); }

    template <typename T> void bind_rvalid(sc_core::sc_in<T>& p) { m_rvalid.bind_from_bridge(m_bridge.rvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_rready(sc_core::sc_out<T>& p) { m_rready.bind_to_bridge(m_bridge.rready, p, m_strict_upper_bits); }
    template <typename T> void bind_rdata(sc_core::sc_in<T>& p) { m_rdata.bind_from_bridge(m_bridge.rdata, p, m_strict_upper_bits); }
    template <typename T> void bind_rresp(sc_core::sc_in<T>& p) { m_rresp.bind_from_bridge(m_bridge.rresp, p, m_strict_upper_bits); }

    // -------------------------------------------------------------------------
    // Channel-grouped convenience binders
    // -------------------------------------------------------------------------
    template <typename V, typename R, typename A>
    void bind_aw(sc_core::sc_out<V>& awvalid, sc_core::sc_in<R>& awready,
                 sc_core::sc_out<A>& awaddr) {
        bind_awvalid(awvalid);
        bind_awready(awready);
        bind_awaddr(awaddr);
    }

    template <typename V, typename R, typename A, typename P>
    void bind_aw(sc_core::sc_out<V>& awvalid, sc_core::sc_in<R>& awready,
                 sc_core::sc_out<A>& awaddr, sc_core::sc_out<P>& awprot) {
        bind_aw(awvalid, awready, awaddr);
        bind_awprot(awprot);
    }

    template <typename V, typename R, typename D, typename ST>
    void bind_w(sc_core::sc_out<V>& wvalid, sc_core::sc_in<R>& wready,
                sc_core::sc_out<D>& wdata, sc_core::sc_out<ST>& wstrb) {
        bind_wvalid(wvalid);
        bind_wready(wready);
        bind_wdata(wdata);
        bind_wstrb(wstrb);
    }

    template <typename V, typename R, typename RS>
    void bind_b(sc_core::sc_in<V>& bvalid, sc_core::sc_out<R>& bready,
                sc_core::sc_in<RS>& bresp) {
        bind_bvalid(bvalid);
        bind_bready(bready);
        bind_bresp(bresp);
    }

    template <typename V, typename R, typename A>
    void bind_ar(sc_core::sc_out<V>& arvalid, sc_core::sc_in<R>& arready,
                 sc_core::sc_out<A>& araddr) {
        bind_arvalid(arvalid);
        bind_arready(arready);
        bind_araddr(araddr);
    }

    template <typename V, typename R, typename A, typename P>
    void bind_ar(sc_core::sc_out<V>& arvalid, sc_core::sc_in<R>& arready,
                 sc_core::sc_out<A>& araddr, sc_core::sc_out<P>& arprot) {
        bind_ar(arvalid, arready, araddr);
        bind_arprot(arprot);
    }

    template <typename V, typename R, typename D, typename RS>
    void bind_r(sc_core::sc_in<V>& rvalid, sc_core::sc_out<R>& rready,
                sc_core::sc_in<D>& rdata, sc_core::sc_in<RS>& rresp) {
        bind_rvalid(rvalid);
        bind_rready(rready);
        bind_rdata(rdata);
        bind_rresp(rresp);
    }

protected:
    void before_end_of_elaboration() override {
        sc_dt::sc_bv<DATA_WIDTH / 8> all_strb;
        all_strb = ~sc_dt::sc_bv<DATA_WIDTH / 8>(0);

        m_awvalid.tie_off_input(m_bridge.awvalid, false);
        m_awready.tie_off_output(m_bridge.awready, false);
        m_awaddr.tie_off_input(m_bridge.awaddr);
        m_awprot.tie_off_input(m_bridge.awprot);

        m_wvalid.tie_off_input(m_bridge.wvalid, false);
        m_wready.tie_off_output(m_bridge.wready, false);
        m_wdata.tie_off_input(m_bridge.wdata);
        m_wstrb.tie_off_input(m_bridge.wstrb, all_strb);

        m_bvalid.tie_off_output(m_bridge.bvalid, false);
        m_bready.tie_off_input(m_bridge.bready, true);
        m_bresp.tie_off_output(m_bridge.bresp);

        m_arvalid.tie_off_input(m_bridge.arvalid, false);
        m_arready.tie_off_output(m_bridge.arready, false);
        m_araddr.tie_off_input(m_bridge.araddr);
        m_arprot.tie_off_input(m_bridge.arprot);

        m_rvalid.tie_off_output(m_bridge.rvalid, false);
        m_rready.tie_off_input(m_bridge.rready, true);
        m_rdata.tie_off_output(m_bridge.rdata);
        m_rresp.tie_off_output(m_bridge.rresp);

        if (m_checker_enabled) {
            m_checker = std::make_unique<CheckerType>("axilite_checker", m_checker_cfg);
            m_checker->clk.bind(clk);
            bind_canonical_resetn(m_checker->resetn);

            m_checker->awvalid.bind(m_awvalid.bridge_in_if());
            m_checker->awready.bind(m_awready.bridge_in_if());
            m_checker->awaddr.bind(m_awaddr.bridge_in_if());
            m_checker->awprot.bind(m_awprot.bridge_in_if());

            m_checker->wvalid.bind(m_wvalid.bridge_in_if());
            m_checker->wready.bind(m_wready.bridge_in_if());
            m_checker->wdata.bind(m_wdata.bridge_in_if());
            m_checker->wstrb.bind(m_wstrb.bridge_in_if());

            m_checker->bvalid.bind(m_bvalid.bridge_in_if());
            m_checker->bready.bind(m_bready.bridge_in_if());
            m_checker->bresp.bind(m_bresp.bridge_in_if());

            m_checker->arvalid.bind(m_arvalid.bridge_in_if());
            m_checker->arready.bind(m_arready.bridge_in_if());
            m_checker->araddr.bind(m_araddr.bridge_in_if());
            m_checker->arprot.bind(m_arprot.bridge_in_if());

            m_checker->rvalid.bind(m_rvalid.bridge_in_if());
            m_checker->rready.bind(m_rready.bridge_in_if());
            m_checker->rdata.bind(m_rdata.bridge_in_if());
            m_checker->rresp.bind(m_rresp.bridge_in_if());
        }

        if (m_watchdog_cfg.timeout_cycles > 0) {
            m_const_rlast = std::make_unique<sc_core::sc_signal<bool>>("const_rlast", true);
            m_watchdog = std::make_unique<AxiWatchdog>(
                "axilite_watchdog", m_watchdog_cfg, std::string(name()));
            m_watchdog->clk.bind(clk);
            bind_canonical_resetn(m_watchdog->resetn);
            m_watchdog->awvalid.bind(m_awvalid.bridge_in_if());
            m_watchdog->awready.bind(m_awready.bridge_in_if());
            m_watchdog->wvalid.bind(m_wvalid.bridge_in_if());
            m_watchdog->wready.bind(m_wready.bridge_in_if());
            m_watchdog->bvalid.bind(m_bvalid.bridge_in_if());
            m_watchdog->bready.bind(m_bready.bridge_in_if());
            m_watchdog->arvalid.bind(m_arvalid.bridge_in_if());
            m_watchdog->arready.bind(m_arready.bridge_in_if());
            m_watchdog->rvalid.bind(m_rvalid.bridge_in_if());
            m_watchdog->rready.bind(m_rready.bridge_in_if());
            m_watchdog->rlast.bind(*m_const_rlast);
        }
    }

    void end_of_elaboration() override {
        if (!m_vcd_tf) {
            return;
        }
        sc_core::sc_trace(m_vcd_tf, clk, m_vcd_prefix + ".aclk");
        sc_core::sc_trace(m_vcd_tf, reset, m_vcd_prefix + ".areset");
        m_awvalid.trace(m_vcd_tf, m_vcd_prefix);
        m_awready.trace(m_vcd_tf, m_vcd_prefix);
        m_awaddr.trace(m_vcd_tf, m_vcd_prefix);
        m_awprot.trace(m_vcd_tf, m_vcd_prefix);
        m_wvalid.trace(m_vcd_tf, m_vcd_prefix);
        m_wready.trace(m_vcd_tf, m_vcd_prefix);
        m_wdata.trace(m_vcd_tf, m_vcd_prefix);
        m_wstrb.trace(m_vcd_tf, m_vcd_prefix);
        m_bvalid.trace(m_vcd_tf, m_vcd_prefix);
        m_bready.trace(m_vcd_tf, m_vcd_prefix);
        m_bresp.trace(m_vcd_tf, m_vcd_prefix);
        m_arvalid.trace(m_vcd_tf, m_vcd_prefix);
        m_arready.trace(m_vcd_tf, m_vcd_prefix);
        m_araddr.trace(m_vcd_tf, m_vcd_prefix);
        m_arprot.trace(m_vcd_tf, m_vcd_prefix);
        m_rvalid.trace(m_vcd_tf, m_vcd_prefix);
        m_rready.trace(m_vcd_tf, m_vcd_prefix);
        m_rdata.trace(m_vcd_tf, m_vcd_prefix);
        m_rresp.trace(m_vcd_tf, m_vcd_prefix);
    }

private:
    void bind_canonical_resetn(sc_core::sc_in<bool>& port) {
        if (m_reset_polarity == ResetPolarity::ActiveLow) {
            port.bind(reset);
        } else {
            port.bind(*m_resetn_sig);
        }
    }

    ResetPolarity m_reset_polarity;
    bool m_strict_upper_bits;
    std::unique_ptr<ResetInverter> m_reset_inv;
    std::unique_ptr<sc_core::sc_signal<bool>> m_resetn_sig;

    BridgeType m_bridge;

    ManagedPin<bool> m_awvalid;
    ManagedPin<bool> m_awready;
    ManagedPin<sc_dt::sc_bv<ADDR_WIDTH>> m_awaddr;
    ManagedPin<sc_dt::sc_bv<3>> m_awprot;

    ManagedPin<bool> m_wvalid;
    ManagedPin<bool> m_wready;
    ManagedPin<sc_dt::sc_bv<DATA_WIDTH>> m_wdata;
    ManagedPin<sc_dt::sc_bv<DATA_WIDTH / 8>> m_wstrb;

    ManagedPin<bool> m_bvalid;
    ManagedPin<bool> m_bready;
    ManagedPin<sc_dt::sc_bv<2>> m_bresp;

    ManagedPin<bool> m_arvalid;
    ManagedPin<bool> m_arready;
    ManagedPin<sc_dt::sc_bv<ADDR_WIDTH>> m_araddr;
    ManagedPin<sc_dt::sc_bv<3>> m_arprot;

    ManagedPin<bool> m_rvalid;
    ManagedPin<bool> m_rready;
    ManagedPin<sc_dt::sc_bv<DATA_WIDTH>> m_rdata;
    ManagedPin<sc_dt::sc_bv<2>> m_rresp;

    bool m_checker_enabled = false;
    AXILitePCConfig m_checker_cfg;
    std::unique_ptr<CheckerType> m_checker;

    WatchdogConfig m_watchdog_cfg;
    std::unique_ptr<sc_core::sc_signal<bool>> m_const_rlast;
    std::unique_ptr<AxiWatchdog> m_watchdog;

    sc_core::sc_trace_file* m_vcd_tf = nullptr;
    std::string m_vcd_prefix;
};

}  // namespace rtl2c
