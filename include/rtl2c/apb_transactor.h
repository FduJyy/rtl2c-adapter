#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <memory>
#include <sstream>
#include <string>

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include "tlm-extensions/genattr.h"

#include "rtl2c/clock_reset.h"
#include "rtl2c/pin_adapter.h"
#include "rtl2c/watchdog.h"

namespace rtl2c {

// Optional TLM extension for explicit 3-bit APB4 PPROT control.
// If absent, ApbTransactor falls back to genattr_extension (non-secure bit) or 0.
class ApbAttrExtension : public tlm::tlm_extension<ApbAttrExtension> {
public:
    explicit ApbAttrExtension(uint8_t pprot = 0) : m_pprot(pprot & 0x7U) {}

    uint8_t pprot() const { return m_pprot; }
    void set_pprot(uint8_t v) { m_pprot = v & 0x7U; }

    tlm::tlm_extension_base* clone() const override {
        return new ApbAttrExtension(*this);
    }

    void copy_from(const tlm::tlm_extension_base& ext) override {
        const auto& other = static_cast<const ApbAttrExtension&>(ext);
        m_pprot = other.m_pprot;
    }

private:
    uint8_t m_pprot = 0;
};

// -----------------------------------------------------------------------------
// ApbTransactor<ADDR_WIDTH, DATA_WIDTH>
//
// Native lightweight TLM-to-Pin Transactor supporting AMBA APB3 and APB4:
// - Clock-synchronous IDLE -> SETUP -> ACCESS state sequence
// - PREADY wait-state support and PSLVERR -> TLM_GENERIC_ERROR_RESPONSE
// - APB4 PSTRB (driven low on reads per AMBA APB4 spec) and PPROT
// - Automatic splitting of multi-word / sub-word TLM payloads into APB beats
// - Mid-flight active-low PRESETn abort and configurable PREADY Watchdog
// -----------------------------------------------------------------------------
template <int ADDR_WIDTH = 32, int DATA_WIDTH = 32>
class ApbTransactor : public sc_core::sc_module {
public:
    static_assert(ADDR_WIDTH >= 1 && ADDR_WIDTH <= 64,
                  "ApbTransactor: ADDR_WIDTH must be in [1, 64]");
    static_assert(DATA_WIDTH == 8 || DATA_WIDTH == 16 || DATA_WIDTH == 32 ||
                      DATA_WIDTH == 64,
                  "ApbTransactor: DATA_WIDTH must be 8, 16, 32, or 64");

    static constexpr uint32_t BUS_BYTES = DATA_WIDTH / 8;

    tlm_utils::simple_target_socket<ApbTransactor> tgt_socket;

    sc_core::sc_in<bool> pclk;
    sc_core::sc_in<bool> presetn;

    sc_core::sc_out<bool> psel;
    sc_core::sc_out<bool> penable;
    sc_core::sc_out<bool> pwrite;
    sc_core::sc_out<sc_dt::sc_bv<ADDR_WIDTH>> paddr;
    sc_core::sc_out<sc_dt::sc_bv<DATA_WIDTH>> pwdata;
    sc_core::sc_out<sc_dt::sc_bv<BUS_BYTES>> pstrb;
    sc_core::sc_out<sc_dt::sc_bv<3>> pprot;

    sc_core::sc_in<sc_dt::sc_bv<DATA_WIDTH>> prdata;
    sc_core::sc_in<bool> pready;
    sc_core::sc_in<bool> pslverr;

    SC_HAS_PROCESS(ApbTransactor);

    explicit ApbTransactor(sc_core::sc_module_name name,
                           WatchdogConfig watchdog_cfg = {})
        : sc_core::sc_module(name),
          tgt_socket("tgt_socket"),
          pclk("pclk"),
          presetn("presetn"),
          psel("psel"),
          penable("penable"),
          pwrite("pwrite"),
          paddr("paddr"),
          pwdata("pwdata"),
          pstrb("pstrb"),
          pprot("pprot"),
          prdata("prdata"),
          pready("pready"),
          pslverr("pslverr"),
          m_watchdog_cfg(watchdog_cfg) {
        tgt_socket.register_b_transport(this, &ApbTransactor::b_transport);
        psel.initialize(false);
        penable.initialize(false);
        pwrite.initialize(false);
        paddr.initialize(sc_dt::sc_bv<ADDR_WIDTH>(0));
        pwdata.initialize(sc_dt::sc_bv<DATA_WIDTH>(0));
        pstrb.initialize(sc_dt::sc_bv<BUS_BYTES>(0));
        pprot.initialize(sc_dt::sc_bv<3>(0));
        SC_THREAD(apb_driver_thread);
    }

    void set_watchdog(WatchdogConfig cfg) { m_watchdog_cfg = cfg; }
    const WatchdogConfig& watchdog() const { return m_watchdog_cfg; }
    bool timed_out() const { return m_timed_out; }
    uint64_t timeout_count() const { return m_timeout_count; }

private:
    struct PendingTx {
        tlm::tlm_generic_payload* gp = nullptr;
        sc_core::sc_event done_event;
    };

    void drive_idle() {
        psel.write(false);
        penable.write(false);
        pwrite.write(false);
        paddr.write(sc_dt::sc_bv<ADDR_WIDTH>(0));
        pwdata.write(sc_dt::sc_bv<DATA_WIDTH>(0));
        pstrb.write(sc_dt::sc_bv<BUS_BYTES>(0));
        pprot.write(sc_dt::sc_bv<3>(0));
    }

    uint8_t extract_pprot(const tlm::tlm_generic_payload& trans) const {
        ApbAttrExtension* apb_ext = nullptr;
        trans.get_extension(apb_ext);
        if (apb_ext) {
            return apb_ext->pprot();
        }
        genattr_extension* genattr = nullptr;
        trans.get_extension(genattr);
        if (genattr) {
            return genattr->get_non_secure() ? 0x2U : 0x0U;
        }
        return 0x0U;
    }

    void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay) {
        // Consume any upstream annotated delay while watching for reset.
        if (delay != sc_core::SC_ZERO_TIME) {
            sc_core::wait(delay, presetn.negedge_event());
            delay = sc_core::SC_ZERO_TIME;
        }

        // Disable DMI bypass: all accesses must traverse the pin-level DUT.
        trans.set_dmi_allowed(false);

        if (!presetn.read()) {
            trans.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
            return;
        }

        const auto cmd = trans.get_command();
        if (cmd != tlm::TLM_READ_COMMAND && cmd != tlm::TLM_WRITE_COMMAND) {
            trans.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE);
            return;
        }

        if (!trans.get_data_ptr() || trans.get_data_length() == 0) {
            trans.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
            return;
        }

        // Enqueue onto the single dedicated APB pin-driver thread so arbitrary
        // external TLM threads can safely call b_transport without E115 multi-driver errors.
        PendingTx req;
        req.gp = &trans;
        m_tx_fifo.write(&req);
        sc_core::wait(req.done_event);
    }

    void drain_fifo_on_reset() {
        while (m_tx_fifo.num_available() > 0) {
            PendingTx* req = m_tx_fifo.read();
            req->gp->set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
            req->done_event.notify(sc_core::SC_ZERO_TIME);
        }
    }

    void apb_driver_thread() {
        drive_idle();

        while (true) {
            // Wait for either a queued TLM request or reset assertion
            if (m_tx_fifo.num_available() == 0) {
                sc_core::wait(m_tx_fifo.data_written_event() | presetn.negedge_event());
            }

            if (!presetn.read()) {
                drive_idle();
                drain_fifo_on_reset();
                while (!presetn.read()) {
                    sc_core::wait(pclk.posedge_event() | presetn.posedge_event());
                }
                continue;
            }

            if (m_tx_fifo.num_available() == 0) {
                continue;
            }

            PendingTx* req = m_tx_fifo.read();
            execute_tx(*req->gp);
            req->done_event.notify(sc_core::SC_ZERO_TIME);

            if (!presetn.read()) {
                drain_fifo_on_reset();
            }
        }
    }

    void execute_tx(tlm::tlm_generic_payload& trans) {
        unsigned char* data_ptr = trans.get_data_ptr();
        const unsigned int total_len = trans.get_data_length();
        const unsigned char* be_ptr = trans.get_byte_enable_ptr();
        const unsigned int be_len = trans.get_byte_enable_length();
        const bool is_write = (trans.get_command() == tlm::TLM_WRITE_COMMAND);
        const uint8_t prot_val = extract_pprot(trans);

        uint64_t cur_addr = trans.get_address();
        unsigned int offset = 0;
        bool had_slverr = false;

        // Synchronize to the first rising clock edge before entering SETUP.
        sc_core::wait(pclk.posedge_event() | presetn.negedge_event());
        if (!presetn.read()) {
            drive_idle();
            trans.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
            return;
        }

        while (offset < total_len) {
            const uint64_t word_addr = cur_addr & ~uint64_t{BUS_BYTES - 1};
            const uint32_t lane_offset = static_cast<uint32_t>(cur_addr - word_addr);
            const uint32_t chunk = std::min<uint32_t>(
                total_len - offset, BUS_BYTES - lane_offset);

            uint64_t wdata_u64 = 0;
            uint32_t strb_mask = 0;
            if (is_write) {
                for (uint32_t i = 0; i < chunk; ++i) {
                    const uint32_t lane = lane_offset + i;
                    const bool byte_en =
                        (!be_ptr || be_len == 0) ||
                        (be_ptr[(offset + i) % be_len] == TLM_BYTE_ENABLED);
                    if (byte_en) {
                        wdata_u64 |= static_cast<uint64_t>(data_ptr[offset + i])
                                     << (lane * 8);
                        strb_mask |= (1U << lane);
                    }
                }
            }

            // SETUP phase: PSEL=1, PENABLE=0
            psel.write(true);
            penable.write(false);
            pwrite.write(is_write);
            paddr.write(sc_dt::sc_bv<ADDR_WIDTH>(static_cast<sc_dt::uint64>(word_addr)));
            pwdata.write(sc_dt::sc_bv<DATA_WIDTH>(static_cast<sc_dt::uint64>(wdata_u64)));
            // Per AMBA APB4, PSTRB must be 0 during reads.
            pstrb.write(sc_dt::sc_bv<BUS_BYTES>(is_write ? strb_mask : 0U));
            pprot.write(sc_dt::sc_bv<3>(prot_val));

            sc_core::wait(pclk.posedge_event() | presetn.negedge_event());
            if (!presetn.read()) {
                drive_idle();
                trans.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
                return;
            }

            // ACCESS phase: PSEL=1, PENABLE=1 until PREADY=1
            penable.write(true);
            uint64_t wait_cycles = 0;
            while (true) {
                sc_core::wait(pclk.posedge_event() | presetn.negedge_event());
                if (!presetn.read()) {
                    drive_idle();
                    trans.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
                    return;
                }
                if (pready.read()) {
                    if (pslverr.read()) {
                        had_slverr = true;
                    }
                    if (!is_write) {
                        const uint64_t rdata_u64 = prdata.read().to_uint64();
                        for (uint32_t i = 0; i < chunk; ++i) {
                            const uint32_t lane = lane_offset + i;
                            const bool byte_en =
                                (!be_ptr || be_len == 0) ||
                                (be_ptr[(offset + i) % be_len] == TLM_BYTE_ENABLED);
                            if (byte_en) {
                                data_ptr[offset + i] = static_cast<unsigned char>(
                                    (rdata_u64 >> (lane * 8)) & 0xFFU);
                            }
                        }
                    }
                    break;
                }

                ++wait_cycles;
                if (m_watchdog_cfg.timeout_cycles > 0 &&
                    wait_cycles >= m_watchdog_cfg.timeout_cycles) {
                    m_timed_out = true;
                    ++m_timeout_count;
                    drive_idle();
                    std::ostringstream oss;
                    oss << "APB Watchdog timeout on '" << name()
                        << "': PREADY remained low for " << wait_cycles
                        << " cycles at word_addr=0x" << std::hex << word_addr
                        << " at " << sc_core::sc_time_stamp();
                    if (m_watchdog_cfg.fatal_on_timeout) {
                        SC_REPORT_ERROR("rtl2c/watchdog", oss.str().c_str());
                    } else {
                        SC_REPORT_WARNING("rtl2c/watchdog", oss.str().c_str());
                    }
                    trans.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
                    return;
                }
            }

            cur_addr += chunk;
            offset += chunk;

            if (had_slverr) {
                break;
            }
        }

        // Return bus to IDLE.
        psel.write(false);
        penable.write(false);

        trans.set_response_status(
            had_slverr ? tlm::TLM_GENERIC_ERROR_RESPONSE : tlm::TLM_OK_RESPONSE);
    }

    sc_core::sc_fifo<PendingTx*> m_tx_fifo{16};
    WatchdogConfig m_watchdog_cfg;
    bool m_timed_out = false;
    uint64_t m_timeout_count = 0;
};

// -----------------------------------------------------------------------------
// ApbSlaveAdapter<ADDR_WIDTH, DATA_WIDTH>
//
// Ergonomic wrapper combining ApbTransactor + zero-delta Pin Adapter +
// automatic Tie-Off (PSTRB/PPROT/PREADY/PSLVERR) + configurable reset polarity
// + optional VCD tracing.
// -----------------------------------------------------------------------------
template <int ADDR_WIDTH = 32, int DATA_WIDTH = 32>
class ApbSlaveAdapter : public sc_core::sc_module {
public:
    static constexpr uint32_t BUS_BYTES = DATA_WIDTH / 8;

    sc_core::sc_in<bool> clk;
    sc_core::sc_in<bool> reset;

    explicit ApbSlaveAdapter(sc_core::sc_module_name name,
                             ResetPolarity reset_polarity = ResetPolarity::ActiveLow,
                             WatchdogConfig watchdog_cfg = {},
                             bool strict_upper_bits = true)
        : sc_core::sc_module(name),
          clk("clk"),
          reset("reset"),
          m_reset_polarity(reset_polarity),
          m_strict_upper_bits(strict_upper_bits),
          m_transactor("apb_transactor", watchdog_cfg),
          m_psel("psel", basename()),
          m_penable("penable", basename()),
          m_pwrite("pwrite", basename()),
          m_paddr("paddr", basename()),
          m_pwdata("pwdata", basename()),
          m_pstrb("pstrb", basename()),
          m_pprot("pprot", basename()),
          m_prdata("prdata", basename()),
          m_pready("pready", basename()),
          m_pslverr("pslverr", basename()) {
        m_transactor.pclk.bind(clk);
        if (m_reset_polarity == ResetPolarity::ActiveLow) {
            m_transactor.presetn.bind(reset);
        } else {
            m_reset_inv = std::make_unique<ResetInverter>("reset_inv");
            m_resetn_sig = std::make_unique<sc_core::sc_signal<bool>>("resetn_norm", false);
            m_reset_inv->reset_in.bind(reset);
            m_reset_inv->resetn_out.bind(*m_resetn_sig);
            m_transactor.presetn.bind(*m_resetn_sig);
        }
    }

    tlm_utils::simple_target_socket<ApbTransactor<ADDR_WIDTH, DATA_WIDTH>>&
    target_socket() {
        return m_transactor.tgt_socket;
    }

    void set_watchdog(WatchdogConfig cfg) { m_transactor.set_watchdog(cfg); }
    bool timed_out() const { return m_transactor.timed_out(); }
    uint64_t timeout_count() const { return m_transactor.timeout_count(); }

    void enable_vcd(sc_core::sc_trace_file* tf, std::string prefix = "") {
        m_vcd_tf = tf;
        m_vcd_prefix = prefix.empty() ? std::string(name()) : std::move(prefix);
    }

    // Per-pin binding helpers accepting heterogeneous DUT port types
    template <typename DutT>
    void bind_psel(sc_core::sc_in<DutT>& p) {
        m_psel.bind_from_bridge(m_transactor.psel, p, m_strict_upper_bits);
    }
    template <typename DutT>
    void bind_penable(sc_core::sc_in<DutT>& p) {
        m_penable.bind_from_bridge(m_transactor.penable, p, m_strict_upper_bits);
    }
    template <typename DutT>
    void bind_pwrite(sc_core::sc_in<DutT>& p) {
        m_pwrite.bind_from_bridge(m_transactor.pwrite, p, m_strict_upper_bits);
    }
    template <typename DutT>
    void bind_paddr(sc_core::sc_in<DutT>& p) {
        m_paddr.bind_from_bridge(m_transactor.paddr, p, m_strict_upper_bits);
    }
    template <typename DutT>
    void bind_pwdata(sc_core::sc_in<DutT>& p) {
        m_pwdata.bind_from_bridge(m_transactor.pwdata, p, m_strict_upper_bits);
    }
    template <typename DutT>
    void bind_pstrb(sc_core::sc_in<DutT>& p) {
        m_pstrb.bind_from_bridge(m_transactor.pstrb, p, m_strict_upper_bits);
    }
    template <typename DutT>
    void bind_pprot(sc_core::sc_in<DutT>& p) {
        m_pprot.bind_from_bridge(m_transactor.pprot, p, m_strict_upper_bits);
    }
    template <typename DutT>
    void bind_prdata(sc_core::sc_out<DutT>& p) {
        m_prdata.bind_to_bridge(m_transactor.prdata, p, m_strict_upper_bits);
    }
    template <typename DutT>
    void bind_pready(sc_core::sc_out<DutT>& p) {
        m_pready.bind_to_bridge(m_transactor.pready, p, m_strict_upper_bits);
    }
    template <typename DutT>
    void bind_pslverr(sc_core::sc_out<DutT>& p) {
        m_pslverr.bind_to_bridge(m_transactor.pslverr, p, m_strict_upper_bits);
    }

    // Channel-grouped convenience binders
    template <typename PselT, typename PenableT, typename PwriteT,
              typename PaddrT, typename PwdataT, typename PrdataT,
              typename PreadyT, typename PslverrT>
    void bind_apb3(sc_core::sc_in<PselT>& psel,
                   sc_core::sc_in<PenableT>& penable,
                   sc_core::sc_in<PwriteT>& pwrite,
                   sc_core::sc_in<PaddrT>& paddr,
                   sc_core::sc_in<PwdataT>& pwdata,
                   sc_core::sc_out<PrdataT>& prdata,
                   sc_core::sc_out<PreadyT>& pready,
                   sc_core::sc_out<PslverrT>& pslverr) {
        bind_psel(psel);
        bind_penable(penable);
        bind_pwrite(pwrite);
        bind_paddr(paddr);
        bind_pwdata(pwdata);
        bind_prdata(prdata);
        bind_pready(pready);
        bind_pslverr(pslverr);
    }

    template <typename PselT, typename PenableT, typename PwriteT,
              typename PaddrT, typename PwdataT, typename PstrbT,
              typename PprotT, typename PrdataT, typename PreadyT,
              typename PslverrT>
    void bind_apb4(sc_core::sc_in<PselT>& psel,
                   sc_core::sc_in<PenableT>& penable,
                   sc_core::sc_in<PwriteT>& pwrite,
                   sc_core::sc_in<PaddrT>& paddr,
                   sc_core::sc_in<PwdataT>& pwdata,
                   sc_core::sc_in<PstrbT>& pstrb,
                   sc_core::sc_in<PprotT>& pprot,
                   sc_core::sc_out<PrdataT>& prdata,
                   sc_core::sc_out<PreadyT>& pready,
                   sc_core::sc_out<PslverrT>& pslverr) {
        bind_apb3(psel, penable, pwrite, paddr, pwdata, prdata, pready, pslverr);
        bind_pstrb(pstrb);
        bind_pprot(pprot);
    }

protected:
    void before_end_of_elaboration() override {
        // Automatic Tie-Off for any optional/unbound APB pins
        m_psel.tie_off_output(m_transactor.psel, false);
        m_penable.tie_off_output(m_transactor.penable, false);
        m_pwrite.tie_off_output(m_transactor.pwrite, false);
        m_paddr.tie_off_output(m_transactor.paddr);
        m_pwdata.tie_off_output(m_transactor.pwdata);
        m_pstrb.tie_off_output(m_transactor.pstrb);
        m_pprot.tie_off_output(m_transactor.pprot);
        m_prdata.tie_off_input(m_transactor.prdata);
        m_pready.tie_off_input(m_transactor.pready, true);     // APB2 default: always ready
        m_pslverr.tie_off_input(m_transactor.pslverr, false);  // default: OKAY
    }

    void end_of_elaboration() override {
        if (!m_vcd_tf) {
            return;
        }
        sc_core::sc_trace(m_vcd_tf, clk, m_vcd_prefix + ".pclk");
        sc_core::sc_trace(m_vcd_tf, reset, m_vcd_prefix + ".preset");
        m_psel.trace(m_vcd_tf, m_vcd_prefix);
        m_penable.trace(m_vcd_tf, m_vcd_prefix);
        m_pwrite.trace(m_vcd_tf, m_vcd_prefix);
        m_paddr.trace(m_vcd_tf, m_vcd_prefix);
        m_pwdata.trace(m_vcd_tf, m_vcd_prefix);
        m_pstrb.trace(m_vcd_tf, m_vcd_prefix);
        m_pprot.trace(m_vcd_tf, m_vcd_prefix);
        m_prdata.trace(m_vcd_tf, m_vcd_prefix);
        m_pready.trace(m_vcd_tf, m_vcd_prefix);
        m_pslverr.trace(m_vcd_tf, m_vcd_prefix);
    }

private:
    ResetPolarity m_reset_polarity;
    bool m_strict_upper_bits;
    std::unique_ptr<ResetInverter> m_reset_inv;
    std::unique_ptr<sc_core::sc_signal<bool>> m_resetn_sig;

    ApbTransactor<ADDR_WIDTH, DATA_WIDTH> m_transactor;

    ManagedPin<bool> m_psel;
    ManagedPin<bool> m_penable;
    ManagedPin<bool> m_pwrite;
    ManagedPin<sc_dt::sc_bv<ADDR_WIDTH>> m_paddr;
    ManagedPin<sc_dt::sc_bv<DATA_WIDTH>> m_pwdata;
    ManagedPin<sc_dt::sc_bv<BUS_BYTES>> m_pstrb;
    ManagedPin<sc_dt::sc_bv<3>> m_pprot;
    ManagedPin<sc_dt::sc_bv<DATA_WIDTH>> m_prdata;
    ManagedPin<bool> m_pready;
    ManagedPin<bool> m_pslverr;

    sc_core::sc_trace_file* m_vcd_tf = nullptr;
    std::string m_vcd_prefix;
};

}  // namespace rtl2c
