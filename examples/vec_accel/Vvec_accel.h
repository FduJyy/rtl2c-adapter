#pragma once

#include <array>
#include <cstdint>

#include <systemc>

// -----------------------------------------------------------------------------
// Vvec_accel: Pure bit-level, cycle-accurate SystemC hardware model simulating
// an RTL-to-SystemC (Verilator `--sc`) converted IP block.
//
// Zero TLM headers or transaction abstractions exist inside this module — every
// port is a raw bit-level pin with heterogeneous Verilator-style C++ types:
//   - 1-bit signals      -> bool
//   - 2..32-bit signals  -> uint32_t
//   - 33..64-bit signals -> uint64_t
//   - >64-bit signals    -> sc_dt::sc_bv<128>
//
// Hardware Function:
//   1. APB4 Slave (32-bit): configure DMA & compute parameters, inspect status,
//      hardware checksum, and cycle counter.
//        0x00 CTRL        [0]=START (W1P), [1]=IRQ_CLEAR (W1P)
//        0x04 STATUS      [0]=BUSY, [1]=DONE, [2]=ERR
//        0x08 SRC_ADDR    32-bit source address in external memory (16B aligned)
//        0x0C DST_ADDR    32-bit destination address in external memory (16B aligned)
//        0x10 NUM_BEATS   number of 128-bit beats to process (1..32)
//        0x14 XOR_KEY     32-bit XOR key applied to every 32-bit lane
//        0x18 CHECKSUM    32-bit XOR checksum of all transformed output lanes
//        0x1C PERF_CYCLES hardware cycle count of the last completed job
//        0x20 JOBS_DONE   cumulative completed job counter
//   2. AXI4 Slave (32-bit addr, 64-bit data, stripped optional signals):
//      loads/reads on-chip 64-bit per-beat bias table SRAM (32 x 64-bit entries).
//      Entry `b` supplies {bias_hi[63:32], bias_lo[31:0]} for beat `b`.
//   3. AXI4 Master (32-bit addr, 128-bit data):
//      fetches `NUM_BEATS` x 128-bit vectors from `SRC_ADDR`, computes per 32-bit
//      lane `k in [0..3]`:
//          y[k] = (x[k] ^ XOR_KEY) + ((k % 2 == 0) ? bias_lo : bias_hi)
//      accumulates `CHECKSUM ^= y[k]`, writes results back to `DST_ADDR`, and
//      asserts the `irq` Sideband pin upon completion.
// -----------------------------------------------------------------------------
class Vvec_accel : public sc_core::sc_module {
public:
    // Clocks & active-low resets (separate control/data bus domains)
    sc_core::sc_in<bool> pclk{"pclk"};
    sc_core::sc_in<bool> presetn{"presetn"};
    sc_core::sc_in<bool> aclk{"aclk"};
    sc_core::sc_in<bool> aresetn{"aresetn"};

    // Sideband interrupt output
    sc_core::sc_out<bool> irq{"irq"};

    // ---- APB4 Slave Interface (bool + uint32_t) ----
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

    // ---- AXI4 Slave Interface (64-bit uint64_t data; omits qos/region/cache/prot/lock/user) ----
    sc_core::sc_in<bool> s_axi_awvalid{"s_axi_awvalid"};
    sc_core::sc_out<bool> s_axi_awready{"s_axi_awready"};
    sc_core::sc_in<uint32_t> s_axi_awaddr{"s_axi_awaddr"};
    sc_core::sc_in<uint32_t> s_axi_awlen{"s_axi_awlen"};
    sc_core::sc_in<uint32_t> s_axi_awsize{"s_axi_awsize"};
    sc_core::sc_in<uint32_t> s_axi_awburst{"s_axi_awburst"};
    sc_core::sc_in<uint32_t> s_axi_awid{"s_axi_awid"};

    sc_core::sc_in<bool> s_axi_wvalid{"s_axi_wvalid"};
    sc_core::sc_out<bool> s_axi_wready{"s_axi_wready"};
    sc_core::sc_in<uint64_t> s_axi_wdata{"s_axi_wdata"};
    sc_core::sc_in<uint32_t> s_axi_wstrb{"s_axi_wstrb"};
    sc_core::sc_in<bool> s_axi_wlast{"s_axi_wlast"};

    sc_core::sc_out<bool> s_axi_bvalid{"s_axi_bvalid"};
    sc_core::sc_in<bool> s_axi_bready{"s_axi_bready"};
    sc_core::sc_out<uint32_t> s_axi_bresp{"s_axi_bresp"};
    sc_core::sc_out<uint32_t> s_axi_bid{"s_axi_bid"};

    sc_core::sc_in<bool> s_axi_arvalid{"s_axi_arvalid"};
    sc_core::sc_out<bool> s_axi_arready{"s_axi_arready"};
    sc_core::sc_in<uint32_t> s_axi_araddr{"s_axi_araddr"};
    sc_core::sc_in<uint32_t> s_axi_arlen{"s_axi_arlen"};
    sc_core::sc_in<uint32_t> s_axi_arsize{"s_axi_arsize"};
    sc_core::sc_in<uint32_t> s_axi_arburst{"s_axi_arburst"};
    sc_core::sc_in<uint32_t> s_axi_arid{"s_axi_arid"};

    sc_core::sc_out<bool> s_axi_rvalid{"s_axi_rvalid"};
    sc_core::sc_in<bool> s_axi_rready{"s_axi_rready"};
    sc_core::sc_out<uint64_t> s_axi_rdata{"s_axi_rdata"};
    sc_core::sc_out<uint32_t> s_axi_rresp{"s_axi_rresp"};
    sc_core::sc_out<uint32_t> s_axi_rid{"s_axi_rid"};
    sc_core::sc_out<bool> s_axi_rlast{"s_axi_rlast"};

    // ---- AXI4 Master Interface (128-bit sc_bv<128> data + uint32_t control) ----
    sc_core::sc_out<bool> m_axi_awvalid{"m_axi_awvalid"};
    sc_core::sc_in<bool> m_axi_awready{"m_axi_awready"};
    sc_core::sc_out<uint32_t> m_axi_awaddr{"m_axi_awaddr"};
    sc_core::sc_out<uint32_t> m_axi_awlen{"m_axi_awlen"};
    sc_core::sc_out<uint32_t> m_axi_awsize{"m_axi_awsize"};
    sc_core::sc_out<uint32_t> m_axi_awburst{"m_axi_awburst"};
    sc_core::sc_out<uint32_t> m_axi_awid{"m_axi_awid"};

    sc_core::sc_out<bool> m_axi_wvalid{"m_axi_wvalid"};
    sc_core::sc_in<bool> m_axi_wready{"m_axi_wready"};
    sc_core::sc_out<sc_dt::sc_bv<128>> m_axi_wdata{"m_axi_wdata"};
    sc_core::sc_out<uint32_t> m_axi_wstrb{"m_axi_wstrb"};
    sc_core::sc_out<bool> m_axi_wlast{"m_axi_wlast"};

    sc_core::sc_in<bool> m_axi_bvalid{"m_axi_bvalid"};
    sc_core::sc_out<bool> m_axi_bready{"m_axi_bready"};
    sc_core::sc_in<uint32_t> m_axi_bresp{"m_axi_bresp"};
    sc_core::sc_in<uint32_t> m_axi_bid{"m_axi_bid"};

    sc_core::sc_out<bool> m_axi_arvalid{"m_axi_arvalid"};
    sc_core::sc_in<bool> m_axi_arready{"m_axi_arready"};
    sc_core::sc_out<uint32_t> m_axi_araddr{"m_axi_araddr"};
    sc_core::sc_out<uint32_t> m_axi_arlen{"m_axi_arlen"};
    sc_core::sc_out<uint32_t> m_axi_arsize{"m_axi_arsize"};
    sc_core::sc_out<uint32_t> m_axi_arburst{"m_axi_arburst"};
    sc_core::sc_out<uint32_t> m_axi_arid{"m_axi_arid"};

    sc_core::sc_in<bool> m_axi_rvalid{"m_axi_rvalid"};
    sc_core::sc_out<bool> m_axi_rready{"m_axi_rready"};
    sc_core::sc_in<sc_dt::sc_bv<128>> m_axi_rdata{"m_axi_rdata"};
    sc_core::sc_in<uint32_t> m_axi_rresp{"m_axi_rresp"};
    sc_core::sc_in<uint32_t> m_axi_rid{"m_axi_rid"};
    sc_core::sc_in<bool> m_axi_rlast{"m_axi_rlast"};

    static constexpr uint32_t kMaxBeats = 32;

    SC_HAS_PROCESS(Vvec_accel);

    explicit Vvec_accel(sc_core::sc_module_name name) : sc_core::sc_module(name) {
        m_bias_sram.fill(0);

        irq.initialize(false);
        prdata.initialize(0);
        pready.initialize(false);
        pslverr.initialize(false);

        s_axi_awready.initialize(false);
        s_axi_wready.initialize(false);
        s_axi_bvalid.initialize(false);
        s_axi_bresp.initialize(0);
        s_axi_bid.initialize(0);
        s_axi_arready.initialize(false);
        s_axi_rvalid.initialize(false);
        s_axi_rdata.initialize(0);
        s_axi_rresp.initialize(0);
        s_axi_rid.initialize(0);
        s_axi_rlast.initialize(false);

        m_axi_awvalid.initialize(false);
        m_axi_awaddr.initialize(0);
        m_axi_awlen.initialize(0);
        m_axi_awsize.initialize(4);
        m_axi_awburst.initialize(1);
        m_axi_awid.initialize(0);
        m_axi_wvalid.initialize(false);
        m_axi_wdata.initialize(sc_dt::sc_bv<128>(0));
        m_axi_wstrb.initialize(0);
        m_axi_wlast.initialize(false);
        m_axi_bready.initialize(false);
        m_axi_arvalid.initialize(false);
        m_axi_araddr.initialize(0);
        m_axi_arlen.initialize(0);
        m_axi_arsize.initialize(4);
        m_axi_arburst.initialize(1);
        m_axi_arid.initialize(0);
        m_axi_rready.initialize(false);

        SC_METHOD(apb_clock_edge);
        sensitive << pclk.pos();
        dont_initialize();

        SC_METHOD(axi_clock_edge);
        sensitive << aclk.pos();
        dont_initialize();
    }

private:
    static uint32_t apply_pstrb(uint32_t cur, uint32_t wdata, uint32_t strb) {
        for (int b = 0; b < 4; ++b) {
            if ((strb >> b) & 1U) {
                const uint32_t mask = 0xFFU << (b * 8);
                cur = (cur & ~mask) | (wdata & mask);
            }
        }
        return cur;
    }

    // ---- Pure synchronous APB4 register bank + IRQ latch ----
    void apb_clock_edge() {
        if (!presetn.read()) {
            m_reg_src = 0;
            m_reg_dst = 0;
            m_reg_beats = 0;
            m_reg_xor_key = 0;
            m_start_toggle = false;
            m_done_seen = false;
            m_irq_pending = false;
            irq.write(false);
            pready.write(false);
            pslverr.write(false);
            prdata.write(0);
            return;
        }

        // Observe DMA completion edge from AXI domain
        if (m_done_toggle != m_done_seen) {
            m_done_seen = m_done_toggle;
            m_irq_pending = true;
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
                        if ((strb & 0x1U) && (val & 0x1U)) {
                            if (!m_dma_busy && m_reg_beats >= 1 && m_reg_beats <= kMaxBeats) {
                                m_start_toggle = !m_start_toggle;
                            } else {
                                pslverr.write(true);
                            }
                        }
                        if ((strb & 0x1U) && (val & 0x2U)) {
                            m_irq_pending = false;
                        }
                        break;
                    case 0x08: m_reg_src = apply_pstrb(m_reg_src, val, strb); break;
                    case 0x0C: m_reg_dst = apply_pstrb(m_reg_dst, val, strb); break;
                    case 0x10: m_reg_beats = apply_pstrb(m_reg_beats, val, strb); break;
                    case 0x14: m_reg_xor_key = apply_pstrb(m_reg_xor_key, val, strb); break;
                    default:
                        pslverr.write(true);
                        break;
                }
            } else {
                switch (addr) {
                    case 0x00: prdata.write(0); break;
                    case 0x04:
                        prdata.write((m_dma_busy ? 1U : 0U) |
                                     (m_dma_done ? 2U : 0U) |
                                     (m_dma_err ? 4U : 0U));
                        break;
                    case 0x08: prdata.write(m_reg_src); break;
                    case 0x0C: prdata.write(m_reg_dst); break;
                    case 0x10: prdata.write(m_reg_beats); break;
                    case 0x14: prdata.write(m_reg_xor_key); break;
                    case 0x18: prdata.write(m_reg_checksum); break;
                    case 0x1C: prdata.write(m_reg_perf_cycles); break;
                    case 0x20: prdata.write(m_reg_jobs_done); break;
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

        irq.write(m_irq_pending);
    }

    // ---- Pure synchronous AXI4 Slave SRAM + AXI4 Master Compute DMA FSM ----
    void axi_clock_edge() {
        if (!aresetn.read()) {
            // Reset AXI Slave
            m_sw_state = SwState::IDLE;
            m_sr_state = SrState::IDLE;
            s_axi_awready.write(false);
            s_axi_wready.write(false);
            s_axi_bvalid.write(false);
            s_axi_arready.write(false);
            s_axi_rvalid.write(false);
            s_axi_rlast.write(false);

            // Reset AXI Master DMA
            m_dma_state = DmaState::IDLE;
            m_dma_busy = false;
            m_dma_done = false;
            m_dma_err = false;
            m_start_seen = false;
            m_done_toggle = false;
            m_reg_checksum = 0;
            m_reg_perf_cycles = 0;
            m_reg_jobs_done = 0;

            m_axi_awvalid.write(false);
            m_axi_wvalid.write(false);
            m_axi_wlast.write(false);
            m_axi_bready.write(false);
            m_axi_arvalid.write(false);
            m_axi_rready.write(false);
            return;
        }

        tick_axi_slave_write();
        tick_axi_slave_read();
        tick_axi_master_dma();
    }

    void tick_axi_slave_write() {
        switch (m_sw_state) {
            case SwState::IDLE:
                s_axi_awready.write(true);
                s_axi_wready.write(false);
                s_axi_bvalid.write(false);
                if (s_axi_awvalid.read() && s_axi_awready.read()) {
                    m_sw_addr = s_axi_awaddr.read();
                    m_sw_beats_left = s_axi_awlen.read() + 1;
                    m_sw_id = s_axi_awid.read();
                    m_sw_err = false;
                    s_axi_awready.write(false);
                    s_axi_wready.write(true);
                    m_sw_state = SwState::DATA;
                }
                break;

            case SwState::DATA:
                if (s_axi_wvalid.read() && s_axi_wready.read()) {
                    const uint32_t word_idx = m_sw_addr >> 3;
                    if (word_idx < m_bias_sram.size()) {
                        const uint64_t wdata = s_axi_wdata.read();
                        const uint32_t wstrb = s_axi_wstrb.read();
                        uint64_t cur = m_bias_sram[word_idx];
                        for (uint32_t b = 0; b < 8; ++b) {
                            if ((wstrb >> b) & 1U) {
                                const uint64_t mask = uint64_t{0xFF} << (b * 8);
                                cur = (cur & ~mask) | (wdata & mask);
                            }
                        }
                        m_bias_sram[word_idx] = cur;
                    } else {
                        m_sw_err = true;
                    }
                    m_sw_addr += 8;
                    --m_sw_beats_left;
                    if (s_axi_wlast.read() || m_sw_beats_left == 0) {
                        s_axi_wready.write(false);
                        s_axi_bvalid.write(true);
                        s_axi_bresp.write(m_sw_err ? 2U : 0U);  // SLVERR or OKAY
                        s_axi_bid.write(m_sw_id);
                        m_sw_state = SwState::RESP;
                    }
                }
                break;

            case SwState::RESP:
                if (s_axi_bvalid.read() && s_axi_bready.read()) {
                    s_axi_bvalid.write(false);
                    s_axi_awready.write(true);
                    m_sw_state = SwState::IDLE;
                }
                break;
        }
    }

    void tick_axi_slave_read() {
        switch (m_sr_state) {
            case SrState::IDLE:
                s_axi_arready.write(true);
                s_axi_rvalid.write(false);
                s_axi_rlast.write(false);
                if (s_axi_arvalid.read() && s_axi_arready.read()) {
                    m_sr_addr = s_axi_araddr.read();
                    m_sr_beats_left = s_axi_arlen.read() + 1;
                    m_sr_id = s_axi_arid.read();
                    s_axi_arready.write(false);
                    drive_slave_rbeat();
                    m_sr_state = SrState::DATA;
                }
                break;

            case SrState::DATA:
                if (s_axi_rvalid.read() && s_axi_rready.read()) {
                    if (m_sr_beats_left == 1) {
                        s_axi_rvalid.write(false);
                        s_axi_rlast.write(false);
                        s_axi_arready.write(true);
                        m_sr_state = SrState::IDLE;
                    } else {
                        --m_sr_beats_left;
                        m_sr_addr += 8;
                        drive_slave_rbeat();
                    }
                }
                break;
        }
    }

    void drive_slave_rbeat() {
        const uint32_t word_idx = m_sr_addr >> 3;
        if (word_idx < m_bias_sram.size()) {
            s_axi_rdata.write(m_bias_sram[word_idx]);
            s_axi_rresp.write(0U);
        } else {
            s_axi_rdata.write(0ULL);
            s_axi_rresp.write(2U);  // SLVERR
        }
        s_axi_rid.write(m_sr_id);
        s_axi_rlast.write(m_sr_beats_left == 1);
        s_axi_rvalid.write(true);
    }

    void tick_axi_master_dma() {
        switch (m_dma_state) {
            case DmaState::IDLE:
                if (m_start_toggle != m_start_seen) {
                    m_start_seen = m_start_toggle;
                    m_dma_busy = true;
                    m_dma_done = false;
                    m_dma_err = false;
                    m_job_src = m_reg_src;
                    m_job_dst = m_reg_dst;
                    m_job_beats = m_reg_beats;
                    m_job_xor_key = m_reg_xor_key;
                    m_beat_idx = 0;
                    m_acc_checksum = 0;
                    m_cycle_cnt = 0;

                    // Launch AXI4 Read Burst
                    m_axi_araddr.write(m_job_src);
                    m_axi_arlen.write(m_job_beats - 1);
                    m_axi_arsize.write(4U);   // 16 bytes/beat (128-bit)
                    m_axi_arburst.write(1U);  // INCR
                    m_axi_arid.write(1U);
                    m_axi_arvalid.write(true);
                    m_dma_state = DmaState::AR_PHASE;
                }
                break;

            case DmaState::AR_PHASE:
                ++m_cycle_cnt;
                if (m_axi_arvalid.read() && m_axi_arready.read()) {
                    m_axi_arvalid.write(false);
                    m_axi_rready.write(true);
                    m_beat_idx = 0;
                    m_dma_state = DmaState::R_PHASE;
                }
                break;

            case DmaState::R_PHASE:
                ++m_cycle_cnt;
                if (m_axi_rvalid.read() && m_axi_rready.read()) {
                    const sc_dt::sc_bv<128> in_vec = m_axi_rdata.read();
                    const uint64_t bias64 = m_bias_sram[m_beat_idx % m_bias_sram.size()];
                    const uint32_t bias_lo = static_cast<uint32_t>(bias64 & 0xFFFFFFFFULL);
                    const uint32_t bias_hi = static_cast<uint32_t>((bias64 >> 32) & 0xFFFFFFFFULL);

                    sc_dt::sc_bv<128> out_vec = 0;
                    for (int lane = 0; lane < 4; ++lane) {
                        const uint32_t x = in_vec.range(lane * 32 + 31, lane * 32).to_uint();
                        const uint32_t bias = ((lane & 1) == 0) ? bias_lo : bias_hi;
                        const uint32_t y = (x ^ m_job_xor_key) + bias;
                        out_vec.range(lane * 32 + 31, lane * 32) = y;
                        m_acc_checksum ^= y;
                    }
                    m_line_buf[m_beat_idx] = out_vec;

                    if (m_axi_rresp.read() != 0U) {
                        m_dma_err = true;
                    }

                    if (m_axi_rlast.read() || (m_beat_idx + 1 == m_job_beats)) {
                        m_axi_rready.write(false);

                        // Launch AXI4 Write Burst
                        m_axi_awaddr.write(m_job_dst);
                        m_axi_awlen.write(m_job_beats - 1);
                        m_axi_awsize.write(4U);   // 16 bytes/beat
                        m_axi_awburst.write(1U);  // INCR
                        m_axi_awid.write(2U);
                        m_axi_awvalid.write(true);
                        m_dma_state = DmaState::AW_PHASE;
                    } else {
                        ++m_beat_idx;
                    }
                }
                break;

            case DmaState::AW_PHASE:
                ++m_cycle_cnt;
                if (m_axi_awvalid.read() && m_axi_awready.read()) {
                    m_axi_awvalid.write(false);
                    m_beat_idx = 0;
                    m_axi_wdata.write(m_line_buf[0]);
                    m_axi_wstrb.write(0xFFFFU);
                    m_axi_wlast.write(m_job_beats == 1);
                    m_axi_wvalid.write(true);
                    m_dma_state = DmaState::W_PHASE;
                }
                break;

            case DmaState::W_PHASE:
                ++m_cycle_cnt;
                if (m_axi_wvalid.read() && m_axi_wready.read()) {
                    if (m_beat_idx + 1 == m_job_beats) {
                        m_axi_wvalid.write(false);
                        m_axi_wlast.write(false);
                        m_axi_bready.write(true);
                        m_dma_state = DmaState::B_PHASE;
                    } else {
                        ++m_beat_idx;
                        m_axi_wdata.write(m_line_buf[m_beat_idx]);
                        m_axi_wstrb.write(0xFFFFU);
                        m_axi_wlast.write(m_beat_idx + 1 == m_job_beats);
                    }
                }
                break;

            case DmaState::B_PHASE:
                ++m_cycle_cnt;
                if (m_axi_bvalid.read() && m_axi_bready.read()) {
                    m_axi_bready.write(false);
                    if (m_axi_bresp.read() != 0U) {
                        m_dma_err = true;
                    }
                    m_reg_checksum = m_acc_checksum;
                    m_reg_perf_cycles = m_cycle_cnt;
                    ++m_reg_jobs_done;
                    m_dma_busy = false;
                    m_dma_done = true;
                    m_done_toggle = !m_done_toggle;
                    m_dma_state = DmaState::IDLE;
                }
                break;
        }
    }

    enum class SwState { IDLE, DATA, RESP };
    enum class SrState { IDLE, DATA };
    enum class DmaState { IDLE, AR_PHASE, R_PHASE, AW_PHASE, W_PHASE, B_PHASE };

    // On-chip 64-bit bias SRAM & 128-bit compute buffer
    std::array<uint64_t, kMaxBeats> m_bias_sram{};
    std::array<sc_dt::sc_bv<128>, kMaxBeats> m_line_buf{};

    // APB CSRs
    uint32_t m_reg_src = 0;
    uint32_t m_reg_dst = 0;
    uint32_t m_reg_beats = 0;
    uint32_t m_reg_xor_key = 0;
    uint32_t m_reg_checksum = 0;
    uint32_t m_reg_perf_cycles = 0;
    uint32_t m_reg_jobs_done = 0;
    bool m_irq_pending = false;

    // Cross-process toggle handshakes
    bool m_start_toggle = false;
    bool m_start_seen = false;
    bool m_done_toggle = false;
    bool m_done_seen = false;

    // AXI Slave FSM state
    SwState m_sw_state = SwState::IDLE;
    SrState m_sr_state = SrState::IDLE;
    uint32_t m_sw_addr = 0, m_sw_beats_left = 0, m_sw_id = 0;
    bool m_sw_err = false;
    uint32_t m_sr_addr = 0, m_sr_beats_left = 0, m_sr_id = 0;

    // AXI Master DMA FSM state
    DmaState m_dma_state = DmaState::IDLE;
    bool m_dma_busy = false;
    bool m_dma_done = false;
    bool m_dma_err = false;
    uint32_t m_job_src = 0, m_job_dst = 0, m_job_beats = 0, m_job_xor_key = 0;
    uint32_t m_beat_idx = 0;
    uint32_t m_acc_checksum = 0;
    uint32_t m_cycle_cnt = 0;
};
