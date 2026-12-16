#include <cassert>
#include <cstdint>
#include <iostream>
#include <string>

#include <systemc>

#include "rtl2c/pin_adapter.h"

namespace {

int g_pin_warnings = 0;

void counting_report_handler(const sc_core::sc_report& report,
                             const sc_core::sc_actions& actions) {
    if (std::string(report.get_msg_type()) == "rtl2c/pin_adapter" &&
        report.get_severity() == sc_core::SC_WARNING) {
        ++g_pin_warnings;
        return;  // Suppress noisy warning during expected-warning test
    }
    sc_core::sc_report_handler::default_handler(report, actions);
}

// Verifies that DualTypedSignal updates in the exact same delta cycle as a
// native sc_signal<bool>, preventing handshake/payload skew.
struct DeltaAlignmentHarness : sc_core::sc_module {
    sc_core::sc_signal<bool> native_valid{"native_valid", false};
    rtl2c::DualTypedSignal<sc_dt::sc_bv<32>, uint32_t> adapted_data{"adapted_data"};
    rtl2c::DualTypedSignal<sc_dt::sc_bv<1>, bool> adapted_flag{"adapted_flag"};

    sc_core::sc_in<bool> rx_valid{"rx_valid"};
    sc_core::sc_in<uint32_t> rx_data{"rx_data"};
    sc_core::sc_in<bool> rx_flag{"rx_flag"};

    sc_dt::uint64 valid_delta = 0;
    sc_dt::uint64 data_delta = 0;
    sc_dt::uint64 flag_delta = 0;
    bool saw_simultaneous_events = false;
    bool saw_flag_posedge = false;
    bool saw_flag_negedge = false;

    SC_HAS_PROCESS(DeltaAlignmentHarness);

    explicit DeltaAlignmentHarness(sc_core::sc_module_name name)
        : sc_core::sc_module(name) {
        rx_valid.bind(native_valid);
        rx_data.bind(adapted_data.reader_if());
        rx_flag.bind(adapted_flag.reader_if());

        SC_METHOD(on_rx);
        sensitive << rx_valid << rx_data << rx_flag;
        dont_initialize();

        SC_METHOD(on_flag_pos);
        sensitive << rx_flag.pos();
        dont_initialize();

        SC_METHOD(on_flag_neg);
        sensitive << rx_flag.neg();
        dont_initialize();

        SC_THREAD(driver);
    }

    void on_rx() {
        const auto d = sc_core::sc_delta_count();
        if (rx_valid.event()) {
            valid_delta = d;
        }
        if (rx_data.event()) {
            data_delta = d;
        }
        if (rx_flag.event()) {
            flag_delta = d;
        }
        if (rx_valid.event() && rx_data.event() && rx_flag.event() &&
            rx_valid.read() && rx_data.read() == 0xCAFEBABEU && rx_flag.read()) {
            saw_simultaneous_events = true;
        }
    }

    void on_flag_pos() {
        if (rx_flag.posedge() && rx_flag.read()) {
            saw_flag_posedge = true;
        }
    }

    void on_flag_neg() {
        if (rx_flag.negedge() && !rx_flag.read()) {
            saw_flag_negedge = true;
        }
    }

    void driver() {
        sc_core::wait(10, sc_core::SC_NS);
        // Drive native bool + dual-typed signals on the exact same delta cycle
        native_valid.write(true);
        adapted_data.write(sc_dt::sc_bv<32>(0xCAFEBABEU));
        adapted_flag.write(sc_dt::sc_bv<1>(1));

        sc_core::wait(10, sc_core::SC_NS);
        assert(saw_simultaneous_events);
        assert(valid_delta == data_delta);
        assert(valid_delta == flag_delta);
        assert(saw_flag_posedge);
        assert(!rx_data.event());  // Must be false after the update delta

        // Drive negedge on sc_bv<1> -> bool
        adapted_flag.write(sc_dt::sc_bv<1>(0));
        sc_core::wait(10, sc_core::SC_NS);
        assert(saw_flag_negedge);
        sc_core::sc_stop();
    }
};

// Tests ManagedPin direct, dual-typed, and tie-off bindings
struct ManagedPinHarness : sc_core::sc_module {
    sc_core::sc_out<sc_dt::sc_bv<8>> br_awlen{"br_awlen"};
    sc_core::sc_in<uint32_t> dut_awlen{"dut_awlen"};

    sc_core::sc_out<uint64_t> dut_rdata{"dut_rdata"};
    sc_core::sc_in<sc_dt::sc_bv<64>> br_rdata{"br_rdata"};

    sc_core::sc_out<sc_dt::sc_bv<128>> br_wide{"br_wide"};
    sc_core::sc_in<sc_dt::sc_bv<128>> dut_wide{"dut_wide"};

    sc_core::sc_in<bool> br_tie_in{"br_tie_in"};
    sc_core::sc_out<sc_dt::sc_bv<4>> br_tie_out{"br_tie_out"};

    rtl2c::ManagedPin<sc_dt::sc_bv<8>> p_awlen{"awlen", "mp"};
    rtl2c::ManagedPin<sc_dt::sc_bv<64>> p_rdata{"rdata", "mp"};
    rtl2c::ManagedPin<sc_dt::sc_bv<128>> p_wide{"wide", "mp"};
    rtl2c::ManagedPin<bool> p_tie_in{"tie_in", "mp"};
    rtl2c::ManagedPin<sc_dt::sc_bv<4>> p_tie_out{"tie_out", "mp"};

    SC_HAS_PROCESS(ManagedPinHarness);

    explicit ManagedPinHarness(sc_core::sc_module_name name)
        : sc_core::sc_module(name) {
        p_awlen.bind_from_bridge(br_awlen, dut_awlen);
        p_rdata.bind_to_bridge(br_rdata, dut_rdata);
        p_wide.bind_from_bridge(br_wide, dut_wide);
        p_tie_in.tie_off_input(br_tie_in, true);
        p_tie_out.tie_off_output(br_tie_out);

        SC_THREAD(run);
    }

    void run() {
        assert(br_tie_in.read() == true);

        br_awlen.write(sc_dt::sc_bv<8>(0xAB));
        dut_rdata.write(0x1122334455667788ULL);

        sc_dt::sc_bv<128> wval = 0;
        wval.range(63, 0) = 0xDEADBEEFCAFEBABEULL;
        wval.range(127, 64) = 0x0123456789ABCDEFULL;
        br_wide.write(wval);
        br_tie_out.write(sc_dt::sc_bv<4>(0xA));

        sc_core::wait(sc_core::SC_ZERO_TIME);

        assert(dut_awlen.read() == 0xABU);
        assert(p_awlen.read().to_uint() == 0xABU);
        assert(br_rdata.read().to_uint64() == 0x1122334455667788ULL);
        assert(p_rdata.read().to_uint64() == 0x1122334455667788ULL);
        assert(dut_wide.read() == wval);
    }
};

void test_conversions() {
    using rtl2c::convert_pin;

    // sc_bv <-> uint32_t / uint64_t / bool / sc_uint
    assert((convert_pin<sc_dt::sc_bv<32>, uint32_t>(sc_dt::sc_bv<32>(0x12345678U)) == 0x12345678U));
    assert((convert_pin<uint32_t, sc_dt::sc_bv<32>>(0x89ABCDEFU).to_uint() == 0x89ABCDEFU));
    assert((convert_pin<sc_dt::sc_bv<64>, uint64_t>(sc_dt::sc_bv<64>(0xFEDCBA9876543210ULL)) == 0xFEDCBA9876543210ULL));
    assert((convert_pin<uint64_t, sc_dt::sc_bv<64>>(0x0102030405060708ULL).to_uint64() == 0x0102030405060708ULL));

    // Narrow sc_bv<3> <-> uint32_t
    assert((convert_pin<sc_dt::sc_bv<3>, uint32_t>(sc_dt::sc_bv<3>(5)) == 5U));
    assert((convert_pin<uint32_t, sc_dt::sc_bv<3>>(6U).to_uint() == 6U));

    // Zero-extension uint32_t -> sc_bv<64> and sc_bv<128>
    auto ext64 = convert_pin<uint32_t, sc_dt::sc_bv<64>>(0xABCD1234U);
    assert(ext64.to_uint64() == 0x00000000ABCD1234ULL);
    auto ext128 = convert_pin<uint32_t, sc_dt::sc_bv<128>>(0x55AA33CCU);
    assert(ext128.range(31, 0).to_uint() == 0x55AA33CCU);
    assert(ext128.range(127, 32).to_uint64() == 0ULL);

    // bool <-> sc_bv<1> and bool <-> uint32_t
    assert((convert_pin<sc_dt::sc_bv<1>, bool>(sc_dt::sc_bv<1>(1)) == true));
    assert((convert_pin<bool, sc_dt::sc_bv<1>>(true).to_uint() == 1U));
    assert((convert_pin<bool, uint32_t>(true) == 1U));
    assert((convert_pin<uint32_t, bool>(1U) == true));

    // sc_uint<16> <-> sc_bv<16> / uint32_t
    assert((convert_pin<sc_dt::sc_uint<16>, sc_dt::sc_bv<16>>(sc_dt::sc_uint<16>(0xBEEF)).to_uint() == 0xBEEFU));
    assert((convert_pin<sc_dt::sc_bv<16>, sc_dt::sc_uint<16>>(sc_dt::sc_bv<16>(0xCAFE)).to_uint() == 0xCAFEU));

    // Strict upper-bits check: writing 0x105 into 3-bit sc_bv<3> must warn & mask
    sc_core::sc_report_handler::set_handler(counting_report_handler);
    g_pin_warnings = 0;
    auto masked = convert_pin<uint32_t, sc_dt::sc_bv<3>>(0x105U, "test_awsize", true);
    assert(masked.to_uint() == 5U);
    assert(g_pin_warnings == 1);

    // Non-strict mode suppresses warning
    auto masked2 = convert_pin<uint32_t, sc_dt::sc_bv<3>>(0x105U, "test_awsize", false);
    assert(masked2.to_uint() == 5U);
    assert(g_pin_warnings == 1);
    sc_core::sc_report_handler::set_handler(sc_core::sc_report_handler::default_handler);
}

}  // namespace

int sc_main(int, char**) {
    test_conversions();

    DeltaAlignmentHarness delta_test("delta_test");
    ManagedPinHarness pin_test("pin_test");

    sc_core::sc_start();
    assert(delta_test.saw_simultaneous_events);
    assert(delta_test.saw_flag_posedge);
    assert(delta_test.saw_flag_negedge);

    std::cout << "[PASS] test_pin_adapter" << std::endl;
    return 0;
}
