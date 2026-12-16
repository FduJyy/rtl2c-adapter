#pragma once

#include <cstdint>
#include <systemc>

namespace rtl2c {

enum class ResetPolarity {
    ActiveLow,
    ActiveHigh,
};

// Lightweight standalone clock + reset generator helper for tests and simple
// single-domain harnesses. Exposes both active-low `resetn` and active-high `reset`.
class ClockResetGen : public sc_core::sc_module {
public:
    sc_core::sc_clock clk;
    sc_core::sc_signal<bool> resetn;
    sc_core::sc_signal<bool> reset;

    SC_HAS_PROCESS(ClockResetGen);

    ClockResetGen(sc_core::sc_module_name name,
                  sc_core::sc_time period = sc_core::sc_time(10, sc_core::SC_NS),
                  uint32_t initial_reset_cycles = 4)
        : sc_core::sc_module(name),
          clk("clk", period),
          resetn("resetn", false),
          reset("reset", true),
          m_initial_reset_cycles(initial_reset_cycles) {
        SC_THREAD(reset_driver_thread);
    }

    // Synchronously assert reset for `cycles` rising clock edges, then release.
    // Safe to call from any SC_THREAD without triggering SystemC multi-driver checks.
    void pulse_reset(uint32_t cycles) {
        m_req_cycles = cycles;
        m_req_pending = true;
        m_reset_req_event.notify(sc_core::SC_ZERO_TIME);
        sc_core::wait(m_reset_done_event);
    }

    void wait_cycles(uint32_t cycles) {
        for (uint32_t i = 0; i < cycles; ++i) {
            sc_core::wait(clk.posedge_event());
        }
    }

    void wait_reset_release() {
        while (!resetn.read()) {
            sc_core::wait(clk.posedge_event());
        }
    }

private:
    void reset_driver_thread() {
        resetn.write(false);
        reset.write(true);
        for (uint32_t i = 0; i < m_initial_reset_cycles; ++i) {
            sc_core::wait(clk.posedge_event());
        }
        resetn.write(true);
        reset.write(false);

        while (true) {
            if (!m_req_pending) {
                sc_core::wait(m_reset_req_event);
            }
            m_req_pending = false;
            const uint32_t cycles = m_req_cycles;

            sc_core::wait(clk.posedge_event());
            resetn.write(false);
            reset.write(true);
            for (uint32_t i = 0; i < cycles; ++i) {
                sc_core::wait(clk.posedge_event());
            }
            resetn.write(true);
            reset.write(false);
            m_reset_done_event.notify(sc_core::SC_ZERO_TIME);
        }
    }

    uint32_t m_initial_reset_cycles;
    uint32_t m_req_cycles = 0;
    bool m_req_pending = false;
    sc_core::sc_event m_reset_req_event;
    sc_core::sc_event m_reset_done_event;
};

// Internal helper that normalizes an external active-high reset into active-low.
class ResetInverter : public sc_core::sc_module {
public:
    sc_core::sc_in<bool> reset_in;
    sc_core::sc_out<bool> resetn_out;

    SC_HAS_PROCESS(ResetInverter);

    explicit ResetInverter(sc_core::sc_module_name name)
        : sc_core::sc_module(name),
          reset_in("reset_in"),
          resetn_out("resetn_out") {
        SC_METHOD(invert_method);
        sensitive << reset_in;
    }

private:
    void invert_method() { resetn_out.write(!reset_in.read()); }
};

}  // namespace rtl2c
