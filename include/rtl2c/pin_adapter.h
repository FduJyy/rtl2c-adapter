#pragma once

#include <cstdint>
#include <memory>
#include <sstream>
#include <string>
#include <type_traits>
#include <typeinfo>

#include <systemc>

namespace rtl2c {

namespace detail {

template <typename T>
struct is_sc_bv : std::false_type {};

template <int W>
struct is_sc_bv<sc_dt::sc_bv<W>> : std::true_type {};

template <typename T>
inline constexpr bool is_sc_bv_v = is_sc_bv<T>::value;

template <typename T>
struct sc_bv_width : std::integral_constant<int, 0> {};

template <int W>
struct sc_bv_width<sc_dt::sc_bv<W>> : std::integral_constant<int, W> {};

template <typename T>
struct is_sc_uint : std::false_type {};

template <int W>
struct is_sc_uint<sc_dt::sc_uint<W>> : std::true_type {};

template <typename T>
inline constexpr bool is_sc_uint_v = is_sc_uint<T>::value;

template <typename T>
struct sc_uint_width : std::integral_constant<int, 0> {};

template <int W>
struct sc_uint_width<sc_dt::sc_uint<W>> : std::integral_constant<int, W> {};

template <typename T>
inline constexpr bool is_unsigned_int_v =
    std::is_integral_v<T> && std::is_unsigned_v<T> && !std::is_same_v<T, bool>;

inline void warn_nonzero_upper_bits(const char* sig_name,
                                    uint64_t raw_val,
                                    int dst_width) {
    std::ostringstream oss;
    oss << "PinAdapter '" << (sig_name ? sig_name : "unnamed")
        << "': upper bits outside [" << (dst_width - 1) << ":0] are non-zero (0x"
        << std::hex << raw_val << ")";
    SC_REPORT_WARNING("rtl2c/pin_adapter", oss.str().c_str());
}

inline uint64_t mask_for_width(int width) {
    if (width >= 64) {
        return ~uint64_t{0};
    }
    return (uint64_t{1} << width) - 1;
}

template <typename T>
inline bool to_bool_bit(const T& v) {
    if constexpr (std::is_same_v<T, bool>) {
        return v;
    } else if constexpr (is_sc_bv_v<T>) {
        return v.get_bit(0) != 0;
    } else if constexpr (is_sc_uint_v<T>) {
        return (v.to_uint64() & 1ULL) != 0;
    } else {
        return (static_cast<uint64_t>(v) & 1ULL) != 0;
    }
}

}  // namespace detail

// Convert between heterogeneous SystemC pin types with compile-time anti-truncation
// checks and optional runtime upper-bit checks when narrowing a wider integer
// (e.g. Verilator's uint32_t for 3-bit awsize) into sc_bv<W> or bool.
template <typename SrcT, typename DstT>
inline DstT convert_pin(const SrcT& src,
                        const char* sig_name = nullptr,
                        bool strict_upper_bits = true) {
    if constexpr (std::is_same_v<SrcT, DstT>) {
        return src;
    }
    // sc_bv<W> -> unsigned integer (uint8_t / uint16_t / uint32_t / uint64_t)
    else if constexpr (detail::is_sc_bv_v<SrcT> && detail::is_unsigned_int_v<DstT>) {
        constexpr int W = detail::sc_bv_width<SrcT>::value;
        constexpr int DstBits = static_cast<int>(sizeof(DstT) * 8);
        static_assert(W <= DstBits,
                      "PinAdapter: sc_bv<W> is wider than destination integer type; "
                      "refusing silent truncation");
        if constexpr (W <= 32) {
            return static_cast<DstT>(src.to_uint());
        } else {
            return static_cast<DstT>(src.to_uint64());
        }
    }
    // unsigned integer -> sc_bv<W>
    else if constexpr (detail::is_unsigned_int_v<SrcT> && detail::is_sc_bv_v<DstT>) {
        constexpr int W = detail::sc_bv_width<DstT>::value;
        constexpr int SrcBits = static_cast<int>(sizeof(SrcT) * 8);
        const uint64_t raw = static_cast<uint64_t>(src);
        if constexpr (W < SrcBits) {
            const uint64_t mask = detail::mask_for_width(W);
            if (strict_upper_bits && (raw & ~mask) != 0) {
                detail::warn_nonzero_upper_bits(sig_name, raw, W);
            }
            return DstT(static_cast<sc_dt::uint64>(raw & mask));
        } else if constexpr (W <= 64) {
            return DstT(static_cast<sc_dt::uint64>(raw));
        } else {
            DstT out = 0;
            out.range(SrcBits - 1, 0) = static_cast<sc_dt::uint64>(raw);
            return out;
        }
    }
    // sc_bv<1> -> bool
    else if constexpr (detail::is_sc_bv_v<SrcT> && std::is_same_v<DstT, bool>) {
        constexpr int W = detail::sc_bv_width<SrcT>::value;
        static_assert(W == 1,
                      "PinAdapter: only sc_bv<1> can convert to bool");
        return src.get_bit(0) != 0;
    }
    // bool -> sc_bv<1>
    else if constexpr (std::is_same_v<SrcT, bool> && detail::is_sc_bv_v<DstT>) {
        constexpr int W = detail::sc_bv_width<DstT>::value;
        static_assert(W == 1,
                      "PinAdapter: bool can only convert to sc_bv<1>");
        return DstT(src ? 1 : 0);
    }
    // bool -> unsigned integer
    else if constexpr (std::is_same_v<SrcT, bool> && detail::is_unsigned_int_v<DstT>) {
        return static_cast<DstT>(src ? 1 : 0);
    }
    // unsigned integer -> bool
    else if constexpr (detail::is_unsigned_int_v<SrcT> && std::is_same_v<DstT, bool>) {
        const uint64_t raw = static_cast<uint64_t>(src);
        if (strict_upper_bits && (raw & ~uint64_t{1}) != 0) {
            detail::warn_nonzero_upper_bits(sig_name, raw, 1);
        }
        return (raw & 1ULL) != 0;
    }
    // sc_bv<W1> -> sc_bv<W2>
    else if constexpr (detail::is_sc_bv_v<SrcT> && detail::is_sc_bv_v<DstT>) {
        constexpr int W1 = detail::sc_bv_width<SrcT>::value;
        constexpr int W2 = detail::sc_bv_width<DstT>::value;
        static_assert(W1 == W2,
                      "PinAdapter: sc_bv<W1> -> sc_bv<W2> width mismatch");
        return src;
    }
    // sc_uint<W> <-> sc_bv<W>
    else if constexpr (detail::is_sc_uint_v<SrcT> && detail::is_sc_bv_v<DstT>) {
        constexpr int W1 = detail::sc_uint_width<SrcT>::value;
        constexpr int W2 = detail::sc_bv_width<DstT>::value;
        static_assert(W1 == W2,
                      "PinAdapter: sc_uint<W> -> sc_bv<W> width mismatch");
        return DstT(src.to_uint64());
    } else if constexpr (detail::is_sc_bv_v<SrcT> && detail::is_sc_uint_v<DstT>) {
        constexpr int W1 = detail::sc_bv_width<SrcT>::value;
        constexpr int W2 = detail::sc_uint_width<DstT>::value;
        static_assert(W1 == W2,
                      "PinAdapter: sc_bv<W> -> sc_uint<W> width mismatch");
        return DstT(src.to_uint64());
    }
    // sc_uint<W> <-> unsigned integer
    else if constexpr (detail::is_sc_uint_v<SrcT> && detail::is_unsigned_int_v<DstT>) {
        constexpr int W = detail::sc_uint_width<SrcT>::value;
        constexpr int DstBits = static_cast<int>(sizeof(DstT) * 8);
        static_assert(W <= DstBits,
                      "PinAdapter: sc_uint<W> is wider than destination integer type");
        return static_cast<DstT>(src.to_uint64());
    } else if constexpr (detail::is_unsigned_int_v<SrcT> && detail::is_sc_uint_v<DstT>) {
        constexpr int W = detail::sc_uint_width<DstT>::value;
        constexpr int SrcBits = static_cast<int>(sizeof(SrcT) * 8);
        const uint64_t raw = static_cast<uint64_t>(src);
        if constexpr (W < SrcBits) {
            const uint64_t mask = detail::mask_for_width(W);
            if (strict_upper_bits && (raw & ~mask) != 0) {
                detail::warn_nonzero_upper_bits(sig_name, raw, W);
            }
            return DstT(raw & mask);
        } else {
            return DstT(raw);
        }
    }
    // unsigned integer <-> unsigned integer
    else if constexpr (detail::is_unsigned_int_v<SrcT> && detail::is_unsigned_int_v<DstT>) {
        constexpr int SrcBits = static_cast<int>(sizeof(SrcT) * 8);
        constexpr int DstBits = static_cast<int>(sizeof(DstT) * 8);
        static_assert(SrcBits <= DstBits,
                      "PinAdapter: integer narrowing conversion refused");
        return static_cast<DstT>(src);
    } else {
        static_assert(!std::is_same_v<SrcT, SrcT>,
                      "PinAdapter: unsupported pin type conversion");
        return DstT{};
    }
}

// -----------------------------------------------------------------------------
// DualTypedSignal<WriterT, ReaderT>
//
// Zero-delta-skew SystemC primitive channel that converts WriterT -> ReaderT
// inside sc_prim_channel::update(), ensuring converted multi-bit signals update
// in the exact same delta cycle as direct sc_signal<bool> handshake lines.
// -----------------------------------------------------------------------------
template <typename WriterT, typename ReaderT>
class DualTypedSignal : public sc_core::sc_prim_channel {
public:
    explicit DualTypedSignal(const char* name,
                             const WriterT& init_val = WriterT{},
                             bool strict_upper_bits = true)
        : sc_core::sc_prim_channel(name),
          m_cur_writer(init_val),
          m_new_writer(init_val),
          m_cur_reader(convert_pin<WriterT, ReaderT>(init_val, name, strict_upper_bits)),
          m_strict_upper_bits(strict_upper_bits),
          m_writer_proxy(*this),
          m_reader_proxy(*this) {}

    sc_core::sc_signal_inout_if<WriterT>& writer_if() { return m_writer_proxy; }
    const sc_core::sc_signal_in_if<WriterT>& writer_in_if() const { return m_writer_proxy; }

    sc_core::sc_signal_in_if<ReaderT>& reader_if() { return m_reader_proxy; }
    const sc_core::sc_signal_in_if<ReaderT>& reader_in_if() const { return m_reader_proxy; }

    const WriterT& read_writer() const { return m_cur_writer; }
    const ReaderT& read_reader() const { return m_cur_reader; }

    void write(const WriterT& val) {
        if (!(m_new_writer == val)) {
            m_new_writer = val;
            request_update();
        }
    }

    void trace_writer(sc_core::sc_trace_file* tf, const std::string& trace_name) const {
        if (tf) {
            sc_core::sc_trace(tf, m_cur_writer, trace_name);
        }
    }

    void trace_reader(sc_core::sc_trace_file* tf, const std::string& trace_name) const {
        if (tf) {
            sc_core::sc_trace(tf, m_cur_reader, trace_name);
        }
    }

    const char* kind() const override { return "rtl2c::DualTypedSignal"; }

protected:
    void update() override {
        if (!(m_new_writer == m_cur_writer)) {
            const bool old_bit = detail::to_bool_bit(m_cur_writer);
            const bool new_bit = detail::to_bool_bit(m_new_writer);

            m_cur_writer = m_new_writer;
            m_cur_reader = convert_pin<WriterT, ReaderT>(
                m_cur_writer, name(), m_strict_upper_bits);

            m_change_delta = sc_core::sc_delta_count() + 1;
            m_change_event.notify(sc_core::SC_ZERO_TIME);

            if constexpr (std::is_same_v<WriterT, bool> || std::is_same_v<ReaderT, bool>) {
                if (!old_bit && new_bit) {
                    m_posedge_delta = m_change_delta;
                    m_posedge_event.notify(sc_core::SC_ZERO_TIME);
                } else if (old_bit && !new_bit) {
                    m_negedge_delta = m_change_delta;
                    m_negedge_event.notify(sc_core::SC_ZERO_TIME);
                }
            }
        }
    }

private:
    bool event_now() const { return sc_core::sc_delta_count() == m_change_delta; }
    bool posedge_now() const { return sc_core::sc_delta_count() == m_posedge_delta; }
    bool negedge_now() const { return sc_core::sc_delta_count() == m_negedge_delta; }

    // Writer interface proxy (specialized for bool vs non-bool)
    template <typename T, typename Enable = void>
    class WriterProxy : public sc_core::sc_signal_inout_if<T> {
    public:
        explicit WriterProxy(DualTypedSignal& owner) : m_owner(owner) {}

        const sc_core::sc_event& default_event() const override {
            return m_owner.m_change_event;
        }
        const sc_core::sc_event& value_changed_event() const override {
            return m_owner.m_change_event;
        }
        const T& read() const override { return m_owner.m_cur_writer; }
        const T& get_data_ref() const override { return m_owner.m_cur_writer; }
        bool event() const override { return m_owner.event_now(); }
        void write(const T& val) override { m_owner.write(val); }

    private:
        DualTypedSignal& m_owner;
    };

    template <typename T>
    class WriterProxy<T, std::enable_if_t<std::is_same_v<T, bool>>>
        : public sc_core::sc_signal_inout_if<bool> {
    public:
        explicit WriterProxy(DualTypedSignal& owner) : m_owner(owner) {}

        const sc_core::sc_event& default_event() const override {
            return m_owner.m_change_event;
        }
        const sc_core::sc_event& value_changed_event() const override {
            return m_owner.m_change_event;
        }
        const sc_core::sc_event& posedge_event() const override {
            return m_owner.m_posedge_event;
        }
        const sc_core::sc_event& negedge_event() const override {
            return m_owner.m_negedge_event;
        }
        const bool& read() const override { return m_owner.m_cur_writer; }
        const bool& get_data_ref() const override { return m_owner.m_cur_writer; }
        bool event() const override { return m_owner.event_now(); }
        bool posedge() const override { return m_owner.posedge_now(); }
        bool negedge() const override { return m_owner.negedge_now(); }
        void write(const bool& val) override { m_owner.write(val); }

    private:
        DualTypedSignal& m_owner;
    };

    // Reader interface proxy (specialized for bool vs non-bool)
    template <typename T, typename Enable = void>
    class ReaderProxy : public sc_core::sc_signal_in_if<T> {
    public:
        explicit ReaderProxy(DualTypedSignal& owner) : m_owner(owner) {}

        const sc_core::sc_event& default_event() const override {
            return m_owner.m_change_event;
        }
        const sc_core::sc_event& value_changed_event() const override {
            return m_owner.m_change_event;
        }
        const T& read() const override { return m_owner.m_cur_reader; }
        const T& get_data_ref() const override { return m_owner.m_cur_reader; }
        bool event() const override { return m_owner.event_now(); }

    private:
        DualTypedSignal& m_owner;
    };

    template <typename T>
    class ReaderProxy<T, std::enable_if_t<std::is_same_v<T, bool>>>
        : public sc_core::sc_signal_in_if<bool> {
    public:
        explicit ReaderProxy(DualTypedSignal& owner) : m_owner(owner) {}

        const sc_core::sc_event& default_event() const override {
            return m_owner.m_change_event;
        }
        const sc_core::sc_event& value_changed_event() const override {
            return m_owner.m_change_event;
        }
        const sc_core::sc_event& posedge_event() const override {
            return m_owner.m_posedge_event;
        }
        const sc_core::sc_event& negedge_event() const override {
            return m_owner.m_negedge_event;
        }
        const bool& read() const override { return m_owner.m_cur_reader; }
        const bool& get_data_ref() const override { return m_owner.m_cur_reader; }
        bool event() const override { return m_owner.event_now(); }
        bool posedge() const override { return m_owner.posedge_now(); }
        bool negedge() const override { return m_owner.negedge_now(); }

    private:
        DualTypedSignal& m_owner;
    };

    WriterT m_cur_writer;
    WriterT m_new_writer;
    ReaderT m_cur_reader;
    bool m_strict_upper_bits;

    sc_core::sc_event m_change_event;
    sc_core::sc_event m_posedge_event;
    sc_core::sc_event m_negedge_event;

    sc_dt::uint64 m_change_delta = ~sc_dt::uint64{0};
    sc_dt::uint64 m_posedge_delta = ~sc_dt::uint64{0};
    sc_dt::uint64 m_negedge_delta = ~sc_dt::uint64{0};

    WriterProxy<WriterT> m_writer_proxy;
    ReaderProxy<ReaderT> m_reader_proxy;
};

// -----------------------------------------------------------------------------
// ManagedPin<BridgeT>
//
// Owns the channel connecting one Bridge-side port of canonical type BridgeT to
// a DUT-side port of arbitrary compatible type DutT, or provides an automatic
// Tie-Off when the DUT omits an optional signal.
//
// Always exposes `bridge_in_if()` (canonical sc_signal_in_if<BridgeT>) so
// protocol checkers and VCD tracing can tap any signal without extra deltas.
// -----------------------------------------------------------------------------
template <typename BridgeT>
class ManagedPin {
public:
    explicit ManagedPin(std::string name, std::string owner_prefix = "")
        : m_name(std::move(name)),
          m_channel_name(owner_prefix.empty() ? m_name : (owner_prefix + "_" + m_name)) {}

    bool is_bound() const { return m_link != nullptr; }
    const std::string& pin_name() const { return m_name; }

    // Bridge drives (sc_out<BridgeT>) -> DUT receives (sc_in<DutT>)
    template <typename DutT>
    void bind_from_bridge(sc_core::sc_out<BridgeT>& bridge_port,
                          sc_core::sc_in<DutT>& dut_port,
                          bool strict_upper_bits = true) {
        assert_not_bound();
        if constexpr (std::is_same_v<BridgeT, DutT>) {
            auto link = std::make_unique<DirectLink>(m_channel_name.c_str(), BridgeT{});
            bridge_port.bind(link->sig);
            dut_port.bind(link->sig);
            m_link = std::move(link);
        } else {
            auto link = std::make_unique<FromBridgeLink<DutT>>(
                m_channel_name.c_str(), BridgeT{}, strict_upper_bits);
            bridge_port.bind(link->sig.writer_if());
            dut_port.bind(link->sig.reader_if());
            m_link = std::move(link);
        }
    }

    // DUT drives (sc_out<DutT>) -> Bridge receives (sc_in<BridgeT>)
    template <typename DutT>
    void bind_to_bridge(sc_core::sc_in<BridgeT>& bridge_port,
                        sc_core::sc_out<DutT>& dut_port,
                        bool strict_upper_bits = true) {
        assert_not_bound();
        if constexpr (std::is_same_v<BridgeT, DutT>) {
            auto link = std::make_unique<DirectLink>(m_channel_name.c_str(), BridgeT{});
            dut_port.bind(link->sig);
            bridge_port.bind(link->sig);
            m_link = std::move(link);
        } else {
            auto link = std::make_unique<ToBridgeLink<DutT>>(
                m_channel_name.c_str(), DutT{}, strict_upper_bits);
            dut_port.bind(link->sig.writer_if());
            bridge_port.bind(link->sig.reader_if());
            m_link = std::move(link);
        }
    }

    // Tie-off for an unbound Bridge output (sink)
    void tie_off_output(sc_core::sc_out<BridgeT>& bridge_port,
                        const BridgeT& init_val = BridgeT{}) {
        if (m_link) {
            return;
        }
        auto link = std::make_unique<DirectLink>(
            (m_channel_name + "_tieoff").c_str(), init_val);
        bridge_port.bind(link->sig);
        m_link = std::move(link);
    }

    // Tie-off for an unbound Bridge input (constant legal default value)
    void tie_off_input(sc_core::sc_in<BridgeT>& bridge_port,
                       const BridgeT& const_val = BridgeT{}) {
        if (m_link) {
            return;
        }
        auto link = std::make_unique<DirectLink>(
            (m_channel_name + "_tieoff").c_str(), const_val);
        bridge_port.bind(link->sig);
        m_link = std::move(link);
    }

    // Canonical read-only interface on the Bridge side (used by AXIProtocolChecker)
    sc_core::sc_signal_in_if<BridgeT>& bridge_in_if() {
        sc_assert(m_link != nullptr && "ManagedPin must be bound or tied off first");
        return m_link->bridge_in_if();
    }

    const BridgeT& read() const {
        sc_assert(m_link != nullptr && "ManagedPin must be bound or tied off first");
        return m_link->bridge_in_if().read();
    }

    void trace(sc_core::sc_trace_file* tf, const std::string& prefix) const {
        if (tf && m_link) {
            m_link->trace(tf, prefix + "." + m_name);
        }
    }

private:
    struct LinkBase {
        virtual ~LinkBase() = default;
        virtual sc_core::sc_signal_in_if<BridgeT>& bridge_in_if() = 0;
        virtual void trace(sc_core::sc_trace_file* tf,
                           const std::string& trace_name) const = 0;
    };

    struct DirectLink final : LinkBase {
        sc_core::sc_signal<BridgeT> sig;
        DirectLink(const char* n, const BridgeT& init) : sig(n, init) {}
        sc_core::sc_signal_in_if<BridgeT>& bridge_in_if() override { return sig; }
        void trace(sc_core::sc_trace_file* tf,
                   const std::string& trace_name) const override {
            sc_core::sc_trace(tf, sig, trace_name);
        }
    };

    template <typename DutT>
    struct FromBridgeLink final : LinkBase {
        DualTypedSignal<BridgeT, DutT> sig;
        FromBridgeLink(const char* n, const BridgeT& init, bool strict)
            : sig(n, init, strict) {}
        sc_core::sc_signal_in_if<BridgeT>& bridge_in_if() override {
            return sig.writer_if();
        }
        void trace(sc_core::sc_trace_file* tf,
                   const std::string& trace_name) const override {
            sig.trace_writer(tf, trace_name);
        }
    };

    template <typename DutT>
    struct ToBridgeLink final : LinkBase {
        DualTypedSignal<DutT, BridgeT> sig;
        ToBridgeLink(const char* n, const DutT& init, bool strict)
            : sig(n, init, strict) {}
        sc_core::sc_signal_in_if<BridgeT>& bridge_in_if() override {
            return sig.reader_if();
        }
        void trace(sc_core::sc_trace_file* tf,
                   const std::string& trace_name) const override {
            sig.trace_reader(tf, trace_name);
        }
    };

    void assert_not_bound() const {
        if (m_link != nullptr) {
            std::ostringstream oss;
            oss << "ManagedPin '" << m_name << "' is already bound";
            SC_REPORT_ERROR("rtl2c/pin_adapter", oss.str().c_str());
        }
    }

    std::string m_name;
    std::string m_channel_name;
    std::unique_ptr<LinkBase> m_link;
};

}  // namespace rtl2c
