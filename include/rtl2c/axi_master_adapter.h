#pragma once

#include <memory>
#include <string>

#include <systemc.h>
#include <tlm>

#include "checkers/config-axi.h"
#include "checkers/pc-axi.h"
#include "tlm-bridges/amba.h"
#include "tlm-bridges/axi2tlm-bridge.h"

#include "rtl2c/clock_reset.h"
#include "rtl2c/pin_adapter.h"
#include "rtl2c/watchdog.h"

namespace rtl2c {

// -----------------------------------------------------------------------------
// AxiMasterAdapter (Pin-to-TLM Transactor for a DUT's AXI4 or AXI3 Master port)
//
// Wraps Xilinx/libsystemctlm-soc `axi2tlm_bridge` with:
// - Zero-delta Pin Adapter supporting heterogeneous pre-converted DUT ports
//   (`bool`, `uint32_t`, `uint64_t`, `sc_bv<W>`, `sc_uint<W>`)
// - Automatic protocol-legal Tie-Off for any omitted optional AXI4/AXI3 signals
//   (e.g. INCR burst, full-width AxSIZE, all-ones WSTRB, WLAST=1)
// - Configurable reset polarity (ActiveLow / ActiveHigh)
// - Optional AXIProtocolChecker, AxiWatchdog, and VCD waveform tracing
// -----------------------------------------------------------------------------
template <int ADDR_WIDTH = 32,
          int DATA_WIDTH = 32,
          int ID_WIDTH = 4,
          int AxLEN_WIDTH = 8,
          int AxLOCK_WIDTH = 1,
          int AWUSER_WIDTH = 0,
          int ARUSER_WIDTH = 0,
          int WUSER_WIDTH = 0,
          int RUSER_WIDTH = 0,
          int BUSER_WIDTH = 0>
class AxiMasterAdapter : public sc_core::sc_module {
public:
    using BridgeType = axi2tlm_bridge<ADDR_WIDTH,
                                      DATA_WIDTH,
                                      ID_WIDTH,
                                      AxLEN_WIDTH,
                                      AxLOCK_WIDTH,
                                      AWUSER_WIDTH,
                                      ARUSER_WIDTH,
                                      WUSER_WIDTH,
                                      RUSER_WIDTH,
                                      BUSER_WIDTH>;
    using CheckerType = AXIProtocolChecker<ADDR_WIDTH,
                                           DATA_WIDTH,
                                           ID_WIDTH,
                                           AxLEN_WIDTH,
                                           AxLOCK_WIDTH,
                                           AWUSER_WIDTH,
                                           ARUSER_WIDTH,
                                           WUSER_WIDTH,
                                           RUSER_WIDTH,
                                           BUSER_WIDTH>;

    using IdSigT = AXISignal(ID_WIDTH);
    using LenSigT = AXISignal(AxLEN_WIDTH);
    using LockSigT = AXISignal(AxLOCK_WIDTH);
    using AwUserSigT = AXISignal(AWUSER_WIDTH);
    using ArUserSigT = AXISignal(ARUSER_WIDTH);
    using WUserSigT = AXISignal(WUSER_WIDTH);
    using RUserSigT = AXISignal(RUSER_WIDTH);
    using BUserSigT = AXISignal(BUSER_WIDTH);

    sc_core::sc_in<bool> clk;
    sc_core::sc_in<bool> reset;

    explicit AxiMasterAdapter(sc_core::sc_module_name name,
                              ResetPolarity reset_polarity = ResetPolarity::ActiveLow,
                              bool strict_upper_bits = true,
                              AXIVersion version = V_AXI4)
        : sc_core::sc_module(name),
          clk("clk"),
          reset("reset"),
          m_version(version),
          m_reset_polarity(reset_polarity),
          m_strict_upper_bits(strict_upper_bits),
          m_bridge("axi2tlm", version),
          // AW
          m_awvalid("awvalid", basename()),
          m_awready("awready", basename()),
          m_awaddr("awaddr", basename()),
          m_awprot("awprot", basename()),
          m_awuser("awuser", basename()),
          m_awregion("awregion", basename()),
          m_awqos("awqos", basename()),
          m_awcache("awcache", basename()),
          m_awburst("awburst", basename()),
          m_awsize("awsize", basename()),
          m_awlen("awlen", basename()),
          m_awid("awid", basename()),
          m_awlock("awlock", basename()),
          // W
          m_wid("wid", basename()),
          m_wvalid("wvalid", basename()),
          m_wready("wready", basename()),
          m_wdata("wdata", basename()),
          m_wstrb("wstrb", basename()),
          m_wuser("wuser", basename()),
          m_wlast("wlast", basename()),
          // B
          m_bvalid("bvalid", basename()),
          m_bready("bready", basename()),
          m_bresp("bresp", basename()),
          m_buser("buser", basename()),
          m_bid("bid", basename()),
          // AR
          m_arvalid("arvalid", basename()),
          m_arready("arready", basename()),
          m_araddr("araddr", basename()),
          m_arprot("arprot", basename()),
          m_aruser("aruser", basename()),
          m_arregion("arregion", basename()),
          m_arqos("arqos", basename()),
          m_arcache("arcache", basename()),
          m_arburst("arburst", basename()),
          m_arsize("arsize", basename()),
          m_arlen("arlen", basename()),
          m_arid("arid", basename()),
          m_arlock("arlock", basename()),
          // R
          m_rvalid("rvalid", basename()),
          m_rready("rready", basename()),
          m_rdata("rdata", basename()),
          m_rresp("rresp", basename()),
          m_ruser("ruser", basename()),
          m_rid("rid", basename()),
          m_rlast("rlast", basename()),
          m_checker_cfg(version) {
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

    AXIVersion axi_version() const { return m_version; }

    tlm_utils::simple_initiator_socket<BridgeType>& initiator_socket() {
        return m_bridge.socket;
    }

    BridgeType& raw_bridge() { return m_bridge; }

    // -------------------------------------------------------------------------
    // Debug observability & safety controls (call before sc_start)
    // -------------------------------------------------------------------------
    AXIPCConfig default_checker_config() const {
        AXIPCConfig cfg(m_version);
        cfg.enable_all_checks();
        return cfg;
    }

    void enable_protocol_checker() {
        m_checker_enabled = true;
        m_checker_cfg = default_checker_config();
    }

    void enable_protocol_checker(AXIPCConfig cfg) {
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
    // AW channel (DUT outputs -> Bridge inputs, except awready)
    template <typename T> void bind_awvalid(sc_core::sc_out<T>& p) { m_awvalid.bind_to_bridge(m_bridge.awvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_awready(sc_core::sc_in<T>& p) { m_awready.bind_from_bridge(m_bridge.awready, p, m_strict_upper_bits); }
    template <typename T> void bind_awaddr(sc_core::sc_out<T>& p) { m_awaddr.bind_to_bridge(m_bridge.awaddr, p, m_strict_upper_bits); }
    template <typename T> void bind_awprot(sc_core::sc_out<T>& p) { m_awprot.bind_to_bridge(m_bridge.awprot, p, m_strict_upper_bits); }
    template <typename T> void bind_awregion(sc_core::sc_out<T>& p) { m_awregion.bind_to_bridge(m_bridge.awregion, p, m_strict_upper_bits); }
    template <typename T> void bind_awqos(sc_core::sc_out<T>& p) { m_awqos.bind_to_bridge(m_bridge.awqos, p, m_strict_upper_bits); }
    template <typename T> void bind_awcache(sc_core::sc_out<T>& p) { m_awcache.bind_to_bridge(m_bridge.awcache, p, m_strict_upper_bits); }
    template <typename T> void bind_awburst(sc_core::sc_out<T>& p) { m_awburst.bind_to_bridge(m_bridge.awburst, p, m_strict_upper_bits); }
    template <typename T> void bind_awsize(sc_core::sc_out<T>& p) { m_awsize.bind_to_bridge(m_bridge.awsize, p, m_strict_upper_bits); }
    template <typename T> void bind_awlen(sc_core::sc_out<T>& p) { m_awlen.bind_to_bridge(m_bridge.awlen, p, m_strict_upper_bits); }
    template <typename T> void bind_awid(sc_core::sc_out<T>& p) { m_awid.bind_to_bridge(m_bridge.awid, p, m_strict_upper_bits); }
    template <typename T> void bind_awlock(sc_core::sc_out<T>& p) { m_awlock.bind_to_bridge(m_bridge.awlock, p, m_strict_upper_bits); }
    template <typename T> void bind_awuser(sc_core::sc_out<T>& p) {
        static_assert(AWUSER_WIDTH > 0, "AWUSER_WIDTH must be > 0 to bind awuser");
        m_awuser.bind_to_bridge(m_bridge.awuser, p, m_strict_upper_bits);
    }

    // W channel (DUT outputs -> Bridge inputs, except wready)
    template <typename T> void bind_wid(sc_core::sc_out<T>& p) {
        sc_assert(m_version == V_AXI3 && "wid is only present on AXI3 interfaces");
        m_wid.bind_to_bridge(m_bridge.wid, p, m_strict_upper_bits);
    }
    template <typename T> void bind_wvalid(sc_core::sc_out<T>& p) { m_wvalid.bind_to_bridge(m_bridge.wvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_wready(sc_core::sc_in<T>& p) { m_wready.bind_from_bridge(m_bridge.wready, p, m_strict_upper_bits); }
    template <typename T> void bind_wdata(sc_core::sc_out<T>& p) { m_wdata.bind_to_bridge(m_bridge.wdata, p, m_strict_upper_bits); }
    template <typename T> void bind_wstrb(sc_core::sc_out<T>& p) { m_wstrb.bind_to_bridge(m_bridge.wstrb, p, m_strict_upper_bits); }
    template <typename T> void bind_wlast(sc_core::sc_out<T>& p) { m_wlast.bind_to_bridge(m_bridge.wlast, p, m_strict_upper_bits); }
    template <typename T> void bind_wuser(sc_core::sc_out<T>& p) {
        static_assert(WUSER_WIDTH > 0, "WUSER_WIDTH must be > 0 to bind wuser");
        m_wuser.bind_to_bridge(m_bridge.wuser, p, m_strict_upper_bits);
    }

    // B channel (Bridge outputs -> DUT inputs, except bready)
    template <typename T> void bind_bvalid(sc_core::sc_in<T>& p) { m_bvalid.bind_from_bridge(m_bridge.bvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_bready(sc_core::sc_out<T>& p) { m_bready.bind_to_bridge(m_bridge.bready, p, m_strict_upper_bits); }
    template <typename T> void bind_bresp(sc_core::sc_in<T>& p) { m_bresp.bind_from_bridge(m_bridge.bresp, p, m_strict_upper_bits); }
    template <typename T> void bind_bid(sc_core::sc_in<T>& p) { m_bid.bind_from_bridge(m_bridge.bid, p, m_strict_upper_bits); }
    template <typename T> void bind_buser(sc_core::sc_in<T>& p) {
        static_assert(BUSER_WIDTH > 0, "BUSER_WIDTH must be > 0 to bind buser");
        m_buser.bind_from_bridge(m_bridge.buser, p, m_strict_upper_bits);
    }

    // AR channel (DUT outputs -> Bridge inputs, except arready)
    template <typename T> void bind_arvalid(sc_core::sc_out<T>& p) { m_arvalid.bind_to_bridge(m_bridge.arvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_arready(sc_core::sc_in<T>& p) { m_arready.bind_from_bridge(m_bridge.arready, p, m_strict_upper_bits); }
    template <typename T> void bind_araddr(sc_core::sc_out<T>& p) { m_araddr.bind_to_bridge(m_bridge.araddr, p, m_strict_upper_bits); }
    template <typename T> void bind_arprot(sc_core::sc_out<T>& p) { m_arprot.bind_to_bridge(m_bridge.arprot, p, m_strict_upper_bits); }
    template <typename T> void bind_arregion(sc_core::sc_out<T>& p) { m_arregion.bind_to_bridge(m_bridge.arregion, p, m_strict_upper_bits); }
    template <typename T> void bind_arqos(sc_core::sc_out<T>& p) { m_arqos.bind_to_bridge(m_bridge.arqos, p, m_strict_upper_bits); }
    template <typename T> void bind_arcache(sc_core::sc_out<T>& p) { m_arcache.bind_to_bridge(m_bridge.arcache, p, m_strict_upper_bits); }
    template <typename T> void bind_arburst(sc_core::sc_out<T>& p) { m_arburst.bind_to_bridge(m_bridge.arburst, p, m_strict_upper_bits); }
    template <typename T> void bind_arsize(sc_core::sc_out<T>& p) { m_arsize.bind_to_bridge(m_bridge.arsize, p, m_strict_upper_bits); }
    template <typename T> void bind_arlen(sc_core::sc_out<T>& p) { m_arlen.bind_to_bridge(m_bridge.arlen, p, m_strict_upper_bits); }
    template <typename T> void bind_arid(sc_core::sc_out<T>& p) { m_arid.bind_to_bridge(m_bridge.arid, p, m_strict_upper_bits); }
    template <typename T> void bind_arlock(sc_core::sc_out<T>& p) { m_arlock.bind_to_bridge(m_bridge.arlock, p, m_strict_upper_bits); }
    template <typename T> void bind_aruser(sc_core::sc_out<T>& p) {
        static_assert(ARUSER_WIDTH > 0, "ARUSER_WIDTH must be > 0 to bind aruser");
        m_aruser.bind_to_bridge(m_bridge.aruser, p, m_strict_upper_bits);
    }

    // R channel (Bridge outputs -> DUT inputs, except rready)
    template <typename T> void bind_rvalid(sc_core::sc_in<T>& p) { m_rvalid.bind_from_bridge(m_bridge.rvalid, p, m_strict_upper_bits); }
    template <typename T> void bind_rready(sc_core::sc_out<T>& p) { m_rready.bind_to_bridge(m_bridge.rready, p, m_strict_upper_bits); }
    template <typename T> void bind_rdata(sc_core::sc_in<T>& p) { m_rdata.bind_from_bridge(m_bridge.rdata, p, m_strict_upper_bits); }
    template <typename T> void bind_rresp(sc_core::sc_in<T>& p) { m_rresp.bind_from_bridge(m_bridge.rresp, p, m_strict_upper_bits); }
    template <typename T> void bind_rid(sc_core::sc_in<T>& p) { m_rid.bind_from_bridge(m_bridge.rid, p, m_strict_upper_bits); }
    template <typename T> void bind_rlast(sc_core::sc_in<T>& p) { m_rlast.bind_from_bridge(m_bridge.rlast, p, m_strict_upper_bits); }
    template <typename T> void bind_ruser(sc_core::sc_in<T>& p) {
        static_assert(RUSER_WIDTH > 0, "RUSER_WIDTH must be > 0 to bind ruser");
        m_ruser.bind_from_bridge(m_bridge.ruser, p, m_strict_upper_bits);
    }

    // -------------------------------------------------------------------------
    // Channel-grouped convenience binders
    // -------------------------------------------------------------------------
    template <typename V, typename R, typename A, typename L, typename S, typename B>
    void bind_aw(sc_core::sc_out<V>& awvalid, sc_core::sc_in<R>& awready,
                 sc_core::sc_out<A>& awaddr, sc_core::sc_out<L>& awlen,
                 sc_core::sc_out<S>& awsize, sc_core::sc_out<B>& awburst) {
        bind_awvalid(awvalid);
        bind_awready(awready);
        bind_awaddr(awaddr);
        bind_awlen(awlen);
        bind_awsize(awsize);
        bind_awburst(awburst);
    }

    template <typename V, typename R, typename A, typename L, typename S, typename B, typename ID>
    void bind_aw(sc_core::sc_out<V>& awvalid, sc_core::sc_in<R>& awready,
                 sc_core::sc_out<A>& awaddr, sc_core::sc_out<L>& awlen,
                 sc_core::sc_out<S>& awsize, sc_core::sc_out<B>& awburst,
                 sc_core::sc_out<ID>& awid) {
        bind_aw(awvalid, awready, awaddr, awlen, awsize, awburst);
        bind_awid(awid);
    }

    template <typename V, typename R, typename D, typename ST, typename LA>
    void bind_w(sc_core::sc_out<V>& wvalid, sc_core::sc_in<R>& wready,
                sc_core::sc_out<D>& wdata, sc_core::sc_out<ST>& wstrb,
                sc_core::sc_out<LA>& wlast) {
        bind_wvalid(wvalid);
        bind_wready(wready);
        bind_wdata(wdata);
        bind_wstrb(wstrb);
        bind_wlast(wlast);
    }

    // AXI3 W channel convenience binder including WID
    template <typename V, typename R, typename D, typename ST, typename LA, typename ID>
    void bind_w(sc_core::sc_out<V>& wvalid, sc_core::sc_in<R>& wready,
                sc_core::sc_out<D>& wdata, sc_core::sc_out<ST>& wstrb,
                sc_core::sc_out<LA>& wlast, sc_core::sc_out<ID>& wid) {
        bind_w(wvalid, wready, wdata, wstrb, wlast);
        bind_wid(wid);
    }

    template <typename V, typename R, typename RS>
    void bind_b(sc_core::sc_in<V>& bvalid, sc_core::sc_out<R>& bready,
                sc_core::sc_in<RS>& bresp) {
        bind_bvalid(bvalid);
        bind_bready(bready);
        bind_bresp(bresp);
    }

    template <typename V, typename R, typename RS, typename ID>
    void bind_b(sc_core::sc_in<V>& bvalid, sc_core::sc_out<R>& bready,
                sc_core::sc_in<RS>& bresp, sc_core::sc_in<ID>& bid) {
        bind_b(bvalid, bready, bresp);
        bind_bid(bid);
    }

    template <typename V, typename R, typename A, typename L, typename S, typename B>
    void bind_ar(sc_core::sc_out<V>& arvalid, sc_core::sc_in<R>& arready,
                 sc_core::sc_out<A>& araddr, sc_core::sc_out<L>& arlen,
                 sc_core::sc_out<S>& arsize, sc_core::sc_out<B>& arburst) {
        bind_arvalid(arvalid);
        bind_arready(arready);
        bind_araddr(araddr);
        bind_arlen(arlen);
        bind_arsize(arsize);
        bind_arburst(arburst);
    }

    template <typename V, typename R, typename A, typename L, typename S, typename B, typename ID>
    void bind_ar(sc_core::sc_out<V>& arvalid, sc_core::sc_in<R>& arready,
                 sc_core::sc_out<A>& araddr, sc_core::sc_out<L>& arlen,
                 sc_core::sc_out<S>& arsize, sc_core::sc_out<B>& arburst,
                 sc_core::sc_out<ID>& arid) {
        bind_ar(arvalid, arready, araddr, arlen, arsize, arburst);
        bind_arid(arid);
    }

    template <typename V, typename R, typename D, typename RS, typename LA>
    void bind_r(sc_core::sc_in<V>& rvalid, sc_core::sc_out<R>& rready,
                sc_core::sc_in<D>& rdata, sc_core::sc_in<RS>& rresp,
                sc_core::sc_in<LA>& rlast) {
        bind_rvalid(rvalid);
        bind_rready(rready);
        bind_rdata(rdata);
        bind_rresp(rresp);
        bind_rlast(rlast);
    }

    template <typename V, typename R, typename D, typename RS, typename LA, typename ID>
    void bind_r(sc_core::sc_in<V>& rvalid, sc_core::sc_out<R>& rready,
                sc_core::sc_in<D>& rdata, sc_core::sc_in<RS>& rresp,
                sc_core::sc_in<LA>& rlast, sc_core::sc_in<ID>& rid) {
        bind_r(rvalid, rready, rdata, rresp, rlast);
        bind_rid(rid);
    }

protected:
    void before_end_of_elaboration() override {
        const sc_dt::sc_bv<3> default_size(map_size_to_axsize_assert(DATA_WIDTH / 8));
        sc_dt::sc_bv<DATA_WIDTH / 8> all_strb;
        all_strb = ~sc_dt::sc_bv<DATA_WIDTH / 8>(0);

        // Automatic protocol-legal Tie-Off for any unbound AXI4/AXI3 signals
        m_awvalid.tie_off_input(m_bridge.awvalid, false);
        m_awready.tie_off_output(m_bridge.awready, false);
        m_awaddr.tie_off_input(m_bridge.awaddr);
        m_awprot.tie_off_input(m_bridge.awprot);
        m_awcache.tie_off_input(m_bridge.awcache);
        m_awburst.tie_off_input(m_bridge.awburst, sc_dt::sc_bv<2>(AXI_BURST_INCR));
        m_awsize.tie_off_input(m_bridge.awsize, default_size);
        m_awlen.tie_off_input(m_bridge.awlen);
        m_awid.tie_off_input(m_bridge.awid);
        m_awlock.tie_off_input(m_bridge.awlock);

        if (m_version == V_AXI4) {
            m_awregion.tie_off_input(m_bridge.awregion);
            m_awqos.tie_off_input(m_bridge.awqos);
            if (AWUSER_WIDTH > 0) {
                m_awuser.tie_off_input(m_bridge.awuser);
            }
        } else if (m_version == V_AXI3) {
            m_wid.tie_off_input(m_bridge.wid);
        }

        m_wvalid.tie_off_input(m_bridge.wvalid, false);
        m_wready.tie_off_output(m_bridge.wready, false);
        m_wdata.tie_off_input(m_bridge.wdata);
        m_wstrb.tie_off_input(m_bridge.wstrb, all_strb);
        m_wlast.tie_off_input(m_bridge.wlast, true);
        if (m_version == V_AXI4 && WUSER_WIDTH > 0) {
            m_wuser.tie_off_input(m_bridge.wuser);
        }

        m_bvalid.tie_off_output(m_bridge.bvalid, false);
        m_bready.tie_off_input(m_bridge.bready, true);
        m_bresp.tie_off_output(m_bridge.bresp);
        m_bid.tie_off_output(m_bridge.bid);
        if (m_version == V_AXI4 && BUSER_WIDTH > 0) {
            m_buser.tie_off_output(m_bridge.buser);
        }

        m_arvalid.tie_off_input(m_bridge.arvalid, false);
        m_arready.tie_off_output(m_bridge.arready, false);
        m_araddr.tie_off_input(m_bridge.araddr);
        m_arprot.tie_off_input(m_bridge.arprot);
        m_arcache.tie_off_input(m_bridge.arcache);
        m_arburst.tie_off_input(m_bridge.arburst, sc_dt::sc_bv<2>(AXI_BURST_INCR));
        m_arsize.tie_off_input(m_bridge.arsize, default_size);
        m_arlen.tie_off_input(m_bridge.arlen);
        m_arid.tie_off_input(m_bridge.arid);
        m_arlock.tie_off_input(m_bridge.arlock);

        if (m_version == V_AXI4) {
            m_arregion.tie_off_input(m_bridge.arregion);
            m_arqos.tie_off_input(m_bridge.arqos);
            if (ARUSER_WIDTH > 0) {
                m_aruser.tie_off_input(m_bridge.aruser);
            }
        }

        m_rvalid.tie_off_output(m_bridge.rvalid, false);
        m_rready.tie_off_input(m_bridge.rready, true);
        m_rdata.tie_off_output(m_bridge.rdata);
        m_rresp.tie_off_output(m_bridge.rresp);
        m_rid.tie_off_output(m_bridge.rid);
        m_rlast.tie_off_output(m_bridge.rlast, false);
        if (m_version == V_AXI4 && RUSER_WIDTH > 0) {
            m_ruser.tie_off_output(m_bridge.ruser);
        }

        // Attach optional AXI Protocol Checker
        if (m_checker_enabled) {
            m_checker = std::make_unique<CheckerType>("axi_checker", m_checker_cfg);
            m_checker->clk.bind(clk);
            bind_canonical_resetn(m_checker->resetn);

            m_checker->awvalid.bind(m_awvalid.bridge_in_if());
            m_checker->awready.bind(m_awready.bridge_in_if());
            m_checker->awaddr.bind(m_awaddr.bridge_in_if());
            m_checker->awprot.bind(m_awprot.bridge_in_if());
            m_checker->awcache.bind(m_awcache.bridge_in_if());
            m_checker->awburst.bind(m_awburst.bridge_in_if());
            m_checker->awsize.bind(m_awsize.bridge_in_if());
            m_checker->awlen.bind(m_awlen.bridge_in_if());
            m_checker->awid.bind(m_awid.bridge_in_if());
            m_checker->awlock.bind(m_awlock.bridge_in_if());

            if (m_version == V_AXI4) {
                m_checker->awregion.bind(m_awregion.bridge_in_if());
                m_checker->awqos.bind(m_awqos.bridge_in_if());
                if (AWUSER_WIDTH > 0) {
                    m_checker->awuser.bind(m_awuser.bridge_in_if());
                }
            } else if (m_version == V_AXI3) {
                m_checker->wid.bind(m_wid.bridge_in_if());
            }

            m_checker->wvalid.bind(m_wvalid.bridge_in_if());
            m_checker->wready.bind(m_wready.bridge_in_if());
            m_checker->wdata.bind(m_wdata.bridge_in_if());
            m_checker->wstrb.bind(m_wstrb.bridge_in_if());
            m_checker->wlast.bind(m_wlast.bridge_in_if());
            if (m_version == V_AXI4 && WUSER_WIDTH > 0) {
                m_checker->wuser.bind(m_wuser.bridge_in_if());
            }

            m_checker->bvalid.bind(m_bvalid.bridge_in_if());
            m_checker->bready.bind(m_bready.bridge_in_if());
            m_checker->bresp.bind(m_bresp.bridge_in_if());
            m_checker->bid.bind(m_bid.bridge_in_if());
            if (m_version == V_AXI4 && BUSER_WIDTH > 0) {
                m_checker->buser.bind(m_buser.bridge_in_if());
            }

            m_checker->arvalid.bind(m_arvalid.bridge_in_if());
            m_checker->arready.bind(m_arready.bridge_in_if());
            m_checker->araddr.bind(m_araddr.bridge_in_if());
            m_checker->arprot.bind(m_arprot.bridge_in_if());
            m_checker->arcache.bind(m_arcache.bridge_in_if());
            m_checker->arburst.bind(m_arburst.bridge_in_if());
            m_checker->arsize.bind(m_arsize.bridge_in_if());
            m_checker->arlen.bind(m_arlen.bridge_in_if());
            m_checker->arid.bind(m_arid.bridge_in_if());
            m_checker->arlock.bind(m_arlock.bridge_in_if());

            if (m_version == V_AXI4) {
                m_checker->arregion.bind(m_arregion.bridge_in_if());
                m_checker->arqos.bind(m_arqos.bridge_in_if());
                if (ARUSER_WIDTH > 0) {
                    m_checker->aruser.bind(m_aruser.bridge_in_if());
                }
            }

            m_checker->rvalid.bind(m_rvalid.bridge_in_if());
            m_checker->rready.bind(m_rready.bridge_in_if());
            m_checker->rdata.bind(m_rdata.bridge_in_if());
            m_checker->rresp.bind(m_rresp.bridge_in_if());
            m_checker->rid.bind(m_rid.bridge_in_if());
            m_checker->rlast.bind(m_rlast.bridge_in_if());
            if (m_version == V_AXI4 && RUSER_WIDTH > 0) {
                m_checker->ruser.bind(m_ruser.bridge_in_if());
            }
        }

        // Attach optional Watchdog
        if (m_watchdog_cfg.timeout_cycles > 0) {
            m_watchdog = std::make_unique<AxiWatchdog>(
                "axi_watchdog", m_watchdog_cfg, std::string(name()));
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
            m_watchdog->rlast.bind(m_rlast.bridge_in_if());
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
        m_awlen.trace(m_vcd_tf, m_vcd_prefix);
        m_awsize.trace(m_vcd_tf, m_vcd_prefix);
        m_awburst.trace(m_vcd_tf, m_vcd_prefix);
        m_awid.trace(m_vcd_tf, m_vcd_prefix);
        if (m_version == V_AXI3) {
            m_wid.trace(m_vcd_tf, m_vcd_prefix);
        }
        m_wvalid.trace(m_vcd_tf, m_vcd_prefix);
        m_wready.trace(m_vcd_tf, m_vcd_prefix);
        m_wdata.trace(m_vcd_tf, m_vcd_prefix);
        m_wstrb.trace(m_vcd_tf, m_vcd_prefix);
        m_wlast.trace(m_vcd_tf, m_vcd_prefix);
        m_bvalid.trace(m_vcd_tf, m_vcd_prefix);
        m_bready.trace(m_vcd_tf, m_vcd_prefix);
        m_bresp.trace(m_vcd_tf, m_vcd_prefix);
        m_bid.trace(m_vcd_tf, m_vcd_prefix);
        m_arvalid.trace(m_vcd_tf, m_vcd_prefix);
        m_arready.trace(m_vcd_tf, m_vcd_prefix);
        m_araddr.trace(m_vcd_tf, m_vcd_prefix);
        m_arlen.trace(m_vcd_tf, m_vcd_prefix);
        m_arsize.trace(m_vcd_tf, m_vcd_prefix);
        m_arburst.trace(m_vcd_tf, m_vcd_prefix);
        m_arid.trace(m_vcd_tf, m_vcd_prefix);
        m_rvalid.trace(m_vcd_tf, m_vcd_prefix);
        m_rready.trace(m_vcd_tf, m_vcd_prefix);
        m_rdata.trace(m_vcd_tf, m_vcd_prefix);
        m_rresp.trace(m_vcd_tf, m_vcd_prefix);
        m_rid.trace(m_vcd_tf, m_vcd_prefix);
        m_rlast.trace(m_vcd_tf, m_vcd_prefix);
    }

private:
    void bind_canonical_resetn(sc_core::sc_in<bool>& port) {
        if (m_reset_polarity == ResetPolarity::ActiveLow) {
            port.bind(reset);
        } else {
            port.bind(*m_resetn_sig);
        }
    }

    AXIVersion m_version;
    ResetPolarity m_reset_polarity;
    bool m_strict_upper_bits;
    std::unique_ptr<ResetInverter> m_reset_inv;
    std::unique_ptr<sc_core::sc_signal<bool>> m_resetn_sig;

    BridgeType m_bridge;

    // AW
    ManagedPin<bool> m_awvalid;
    ManagedPin<bool> m_awready;
    ManagedPin<sc_dt::sc_bv<ADDR_WIDTH>> m_awaddr;
    ManagedPin<sc_dt::sc_bv<3>> m_awprot;
    ManagedPin<AwUserSigT> m_awuser;
    ManagedPin<sc_dt::sc_bv<4>> m_awregion;
    ManagedPin<sc_dt::sc_bv<4>> m_awqos;
    ManagedPin<sc_dt::sc_bv<4>> m_awcache;
    ManagedPin<sc_dt::sc_bv<2>> m_awburst;
    ManagedPin<sc_dt::sc_bv<3>> m_awsize;
    ManagedPin<LenSigT> m_awlen;
    ManagedPin<IdSigT> m_awid;
    ManagedPin<LockSigT> m_awlock;

    // W
    ManagedPin<IdSigT> m_wid;
    ManagedPin<bool> m_wvalid;
    ManagedPin<bool> m_wready;
    ManagedPin<sc_dt::sc_bv<DATA_WIDTH>> m_wdata;
    ManagedPin<sc_dt::sc_bv<DATA_WIDTH / 8>> m_wstrb;
    ManagedPin<WUserSigT> m_wuser;
    ManagedPin<bool> m_wlast;

    // B
    ManagedPin<bool> m_bvalid;
    ManagedPin<bool> m_bready;
    ManagedPin<sc_dt::sc_bv<2>> m_bresp;
    ManagedPin<BUserSigT> m_buser;
    ManagedPin<IdSigT> m_bid;

    // AR
    ManagedPin<bool> m_arvalid;
    ManagedPin<bool> m_arready;
    ManagedPin<sc_dt::sc_bv<ADDR_WIDTH>> m_araddr;
    ManagedPin<sc_dt::sc_bv<3>> m_arprot;
    ManagedPin<ArUserSigT> m_aruser;
    ManagedPin<sc_dt::sc_bv<4>> m_arregion;
    ManagedPin<sc_dt::sc_bv<4>> m_arqos;
    ManagedPin<sc_dt::sc_bv<4>> m_arcache;
    ManagedPin<sc_dt::sc_bv<2>> m_arburst;
    ManagedPin<sc_dt::sc_bv<3>> m_arsize;
    ManagedPin<LenSigT> m_arlen;
    ManagedPin<IdSigT> m_arid;
    ManagedPin<LockSigT> m_arlock;

    // R
    ManagedPin<bool> m_rvalid;
    ManagedPin<bool> m_rready;
    ManagedPin<sc_dt::sc_bv<DATA_WIDTH>> m_rdata;
    ManagedPin<sc_dt::sc_bv<2>> m_rresp;
    ManagedPin<RUserSigT> m_ruser;
    ManagedPin<IdSigT> m_rid;
    ManagedPin<bool> m_rlast;

    bool m_checker_enabled = false;
    AXIPCConfig m_checker_cfg;
    std::unique_ptr<CheckerType> m_checker;

    WatchdogConfig m_watchdog_cfg;
    std::unique_ptr<AxiWatchdog> m_watchdog;

    sc_core::sc_trace_file* m_vcd_tf = nullptr;
    std::string m_vcd_prefix;
};

// Convenience specialization for AMBA AXI3 Master ports:
// AxLEN_WIDTH = 4 (max 16 beats), AxLOCK_WIDTH = 2, WID enabled, V_AXI3.
template <int ADDR_WIDTH = 32, int DATA_WIDTH = 32, int ID_WIDTH = 4>
class Axi3MasterAdapter
    : public AxiMasterAdapter<ADDR_WIDTH, DATA_WIDTH, ID_WIDTH, 4, 2, 0, 0, 0, 0, 0> {
public:
    using Base = AxiMasterAdapter<ADDR_WIDTH, DATA_WIDTH, ID_WIDTH, 4, 2, 0, 0, 0, 0, 0>;

    explicit Axi3MasterAdapter(sc_core::sc_module_name name,
                               ResetPolarity reset_polarity = ResetPolarity::ActiveLow,
                               bool strict_upper_bits = true)
        : Base(name, reset_polarity, strict_upper_bits, V_AXI3) {}
};

}  // namespace rtl2c
