#pragma once

#include <cstdint>
#include <sstream>
#include <string>

#include <systemc>

namespace rtl2c {

struct WatchdogConfig {
    // Number of stalled clock cycles before firing; 0 disables watchdog.
    uint64_t timeout_cycles = 0;
    // When true, emits SC_REPORT_ERROR (aborts simulation); when false, emits
    // SC_REPORT_WARNING and notifies timeout_event().
    bool fatal_on_timeout = true;
};

enum class WatchdogChannel {
    None,
    AW,
    W,
    B,
    AR,
    R,
    BRespMissing,
    RRespMissing,
    ApbPready,
};

inline const char* watchdog_channel_name(WatchdogChannel ch) {
    switch (ch) {
        case WatchdogChannel::None:
            return "NONE";
        case WatchdogChannel::AW:
            return "AW (AWVALID stalled without AWREADY)";
        case WatchdogChannel::W:
            return "W (WVALID stalled without WREADY)";
        case WatchdogChannel::B:
            return "B (BVALID stalled without BREADY)";
        case WatchdogChannel::AR:
            return "AR (ARVALID stalled without ARREADY)";
        case WatchdogChannel::R:
            return "R (RVALID stalled without RREADY)";
        case WatchdogChannel::BRespMissing:
            return "B_RESP (AW accepted but BVALID never arrived)";
        case WatchdogChannel::RRespMissing:
            return "R_RESP (AR accepted but RVALID/RLAST never arrived)";
        case WatchdogChannel::ApbPready:
            return "APB_PREADY (PSEL/PENABLE active without PREADY)";
    }
    return "UNKNOWN";
}

// Monitors AXI4 handshake channels and outstanding responses to diagnose hangs
// instead of allowing a TLM simulation to deadlock silently.
class AxiWatchdog : public sc_core::sc_module {
public:
    sc_core::sc_in<bool> clk;
    sc_core::sc_in<bool> resetn;

    sc_core::sc_in<bool> awvalid;
    sc_core::sc_in<bool> awready;
    sc_core::sc_in<bool> wvalid;
    sc_core::sc_in<bool> wready;
    sc_core::sc_in<bool> bvalid;
    sc_core::sc_in<bool> bready;
    sc_core::sc_in<bool> arvalid;
    sc_core::sc_in<bool> arready;
    sc_core::sc_in<bool> rvalid;
    sc_core::sc_in<bool> rready;
    sc_core::sc_in<bool> rlast;

    SC_HAS_PROCESS(AxiWatchdog);

    AxiWatchdog(sc_core::sc_module_name name,
                WatchdogConfig cfg = {},
                std::string label = "")
        : sc_core::sc_module(name),
          clk("clk"),
          resetn("resetn"),
          awvalid("awvalid"),
          awready("awready"),
          wvalid("wvalid"),
          wready("wready"),
          bvalid("bvalid"),
          bready("bready"),
          arvalid("arvalid"),
          arready("arready"),
          rvalid("rvalid"),
          rready("rready"),
          rlast("rlast"),
          m_cfg(cfg),
          m_label(label.empty() ? std::string(this->name()) : std::move(label)) {
        SC_METHOD(on_clock);
        sensitive << clk.pos();
        dont_initialize();
    }

    void set_config(WatchdogConfig cfg) { m_cfg = cfg; }
    const WatchdogConfig& config() const { return m_cfg; }

    bool timed_out() const { return m_timed_out; }
    uint64_t timeout_count() const { return m_timeout_count; }
    WatchdogChannel last_stalled_channel() const { return m_last_channel; }
    const sc_core::sc_event& timeout_event() const { return m_timeout_event; }

    void clear_timeout_status() {
        m_timed_out = false;
        m_last_channel = WatchdogChannel::None;
        m_timeout_count = 0;
    }

private:
    void reset_counters() {
        m_aw_stall = 0;
        m_w_stall = 0;
        m_b_stall = 0;
        m_ar_stall = 0;
        m_r_stall = 0;
        m_b_resp_wait = 0;
        m_r_resp_wait = 0;
        m_aw_pending = 0;
        m_ar_pending = 0;
    }

    bool check_stall(bool valid, bool ready, uint64_t& counter, WatchdogChannel ch) {
        if (valid && !ready) {
            ++counter;
            if (counter >= m_cfg.timeout_cycles) {
                trigger(ch, counter);
                counter = 0;
                return true;
            }
        } else {
            counter = 0;
        }
        return false;
    }

    void trigger(WatchdogChannel ch, uint64_t cycles) {
        m_timed_out = true;
        m_last_channel = ch;
        ++m_timeout_count;
        m_timeout_event.notify(sc_core::SC_ZERO_TIME);

        std::ostringstream oss;
        oss << "AXI Watchdog timeout on '" << m_label << "': "
            << watchdog_channel_name(ch) << " stalled for " << cycles
            << " cycles at " << sc_core::sc_time_stamp();
        if (m_cfg.fatal_on_timeout) {
            SC_REPORT_ERROR("rtl2c/watchdog", oss.str().c_str());
        } else {
            SC_REPORT_WARNING("rtl2c/watchdog", oss.str().c_str());
        }
    }

    void on_clock() {
        if (!resetn.read()) {
            reset_counters();
            return;
        }
        if (m_cfg.timeout_cycles == 0) {
            return;
        }

        const bool aw_v = awvalid.read();
        const bool aw_r = awready.read();
        const bool w_v = wvalid.read();
        const bool w_r = wready.read();
        const bool b_v = bvalid.read();
        const bool b_r = bready.read();
        const bool ar_v = arvalid.read();
        const bool ar_r = arready.read();
        const bool r_v = rvalid.read();
        const bool r_r = rready.read();
        const bool r_l = rlast.read();

        // Evaluate stalls in root-cause priority order so a downstream W stall
        // caused by an unaccepted AW doesn't overwrite the AW root-cause report.
        const bool aw_fired = check_stall(aw_v, aw_r, m_aw_stall, WatchdogChannel::AW);
        const bool ar_fired = check_stall(ar_v, ar_r, m_ar_stall, WatchdogChannel::AR);
        if (!aw_fired) {
            check_stall(w_v, w_r, m_w_stall, WatchdogChannel::W);
        } else {
            m_w_stall = 0;
        }
        check_stall(b_v, b_r, m_b_stall, WatchdogChannel::B);
        if (!ar_fired) {
            check_stall(r_v, r_r, m_r_stall, WatchdogChannel::R);
        } else {
            m_r_stall = 0;
        }

        // Track outstanding write transactions waiting for B response
        if (aw_v && aw_r) {
            ++m_aw_pending;
        }
        if (b_v && b_r) {
            if (m_aw_pending > 0) {
                --m_aw_pending;
            }
            m_b_resp_wait = 0;
        } else if (m_aw_pending > 0 && !w_v) {
            ++m_b_resp_wait;
            if (m_b_resp_wait >= m_cfg.timeout_cycles) {
                trigger(WatchdogChannel::BRespMissing, m_b_resp_wait);
                m_b_resp_wait = 0;
            }
        } else if (m_aw_pending == 0) {
            m_b_resp_wait = 0;
        }

        // Track outstanding read transactions waiting for R beats / RLAST
        if (ar_v && ar_r) {
            ++m_ar_pending;
        }
        if (r_v && r_r) {
            m_r_resp_wait = 0;
            if (r_l && m_ar_pending > 0) {
                --m_ar_pending;
            }
        } else if (m_ar_pending > 0) {
            ++m_r_resp_wait;
            if (m_r_resp_wait >= m_cfg.timeout_cycles) {
                trigger(WatchdogChannel::RRespMissing, m_r_resp_wait);
                m_r_resp_wait = 0;
            }
        } else {
            m_r_resp_wait = 0;
        }
    }

    WatchdogConfig m_cfg;
    std::string m_label;

    uint64_t m_aw_stall = 0;
    uint64_t m_w_stall = 0;
    uint64_t m_b_stall = 0;
    uint64_t m_ar_stall = 0;
    uint64_t m_r_stall = 0;
    uint64_t m_b_resp_wait = 0;
    uint64_t m_r_resp_wait = 0;
    uint64_t m_aw_pending = 0;
    uint64_t m_ar_pending = 0;

    bool m_timed_out = false;
    uint64_t m_timeout_count = 0;
    WatchdogChannel m_last_channel = WatchdogChannel::None;
    sc_core::sc_event m_timeout_event;
};

}  // namespace rtl2c
