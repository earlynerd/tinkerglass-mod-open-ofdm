/* SPDX-License-Identifier: MIT */
/*
 * targets/cp_sdr/main.c — Standalone bare-metal Sparrow2 CP SDR controller firmware.
 *
 * Replaces stock cp.img completely (loaded to CP ITCM @ global 0x70000000, zero stock CP
 * or DSP code required). Performs the full stock-compatible IPC ch 19/20 + hardware mailbox
 * (0x48112000) handshake with stock l1c.img, drives L1C directly into strictly RX-only AMT
 * mode (msg 0x01 + msg 0x12), and exposes mailbox commands to AP at CP DTCM 0x20000000
 * (global 0x70200000).
 */
#include <stdint.h>
#define S2_CUSTOM_HARDFAULT 1
#include "s2/s2_crt0.h"
#include "s2/s2_hw.h"
#include "s2/s2_cm7.h"
#include "s2/s2_build_info.h"
#include "s2/s2_ipc.h"
#include "s2/s2_l1c_amt.h"
#include "s2/s2_l1c_amt_lite.h"
#include "s2/s2_rxdfe.h"
#include "s2/s2_cp_mrc.h"

__attribute__((used))
static const char g_cp_build_tag[] = "S2BUILD:" S2_BUILD_ID;

__attribute__((section(".mailbox"), aligned(4)))
static struct s2_cp_mailbox g_mbox;

__attribute__((section(".mrc_ctrl"), aligned(4)))
static struct s2_cp_mrc_ctrl g_mrc_ctrl;

__attribute__((section(".csi_snap"), aligned(4)))
static struct s2_csi_snap g_csi_snap;

static struct s2_cp_mrc_engine g_mrc_eng;
static uint32_t g_mrc_last_seq;
static uint32_t g_mrc_pending_build;
static uint32_t g_mrc_pending_rebake;
static uint32_t g_mrc_abort_build;
static uint32_t g_mrc_pb_clip_mask;
static uint32_t g_mrc_pb_freq_khz;
static int32_t  g_mrc_pb_nco_hz;
static int32_t  g_mrc_pb_gain_db[4];
static uint32_t g_mrc_pb_rms[4];
static float    g_mrc_pb_noise[4];
static float    g_mrc_pb_avg_g;
static int32_t  g_mrc_pb_bake_acc;
static uint32_t g_mrc_pb_sym_idx;
static float    g_mrc_pb_pref_re[4][24];
static float    g_mrc_pb_pref_im[4][24];

/* CP-owned IPC ch 20 (L1C -> CP) descriptor & 1024 B ring in CP local DTCM (0x200xxxxx) */
static struct s2_ipc_desc g_ch20_desc __attribute__((aligned(8)));
static uint8_t            g_ch20_ring[1024] __attribute__((aligned(8)));

/* Peer L1C-owned IPC ch 19 (CP -> L1C) and ch 21 (L1C -> DSP sink) pointers */
static volatile struct s2_ipc_desc *g_ch19_desc;
static uint32_t                     g_ch19_ring_global;
static volatile struct s2_ipc_desc *g_ch21_desc;
static uint32_t                     g_ch21_ring_global;

/* Snapshotted stock L1C RXDFE digital filter & AGC tables (preserved across msg 0x12 tunes) */
static uint32_t g_coef_saved;
static uint8_t  g_coef_a[0x1cu];
static uint8_t  g_coef_b[0x48u];

/* AMT mode / gapless 0x73053f54 trampoline / gain state */
static uint32_t g_tramp_on;
static uint32_t g_amt_rx_state; /* 0=IDLE, 1=SEARCH (bw<=4 gapless 0xad), 2=DATA (bw=5 stock 0x99) */
static uint32_t g_filter_dirty; /* 1 after S2_CP_CMD_SET_RX_FILTER -> force IDLE bounce on next tune */
static uint16_t g_amt_nf;
static uint8_t  g_amt_bw;

static uint8_t  g_tx_pkt[304];
static uint8_t  g_rx_tmp[256];

void HardFault_Handler(void)
{
    g_mbox.fault_code = 0xdead0003u;
    cm7_dsb();
    for (;;) {
        cm7_wfi();
    }
}

static void snapshot_stock_l1c_coefs(void)
{
    if (g_coef_saved) return;
    const volatile uint8_t *ca = (const volatile uint8_t *)(uintptr_t)S2_L1C_RXDFE_COEF_A;
    const volatile uint8_t *cb = (const volatile uint8_t *)(uintptr_t)S2_L1C_RXDFE_COEF_B;
    for (uint32_t i = 0u; i < sizeof(g_coef_a); i++) g_coef_a[i] = ca[i];
    for (uint32_t i = 0u; i < sizeof(g_coef_b); i++) g_coef_b[i] = cb[i];
    g_coef_saved = 1u;
}

static void cp_ipc_init_ch20(void)
{
    uint8_t *p = (uint8_t *)&g_ch20_desc;
    for (uint32_t i = 0u; i < sizeof(g_ch20_desc); i++) p[i] = 0u;

    g_ch20_desc.magic        = S2_IPC_DESC_MAGIC;
    g_ch20_desc.src_core     = S2_CORE_L1C;
    g_ch20_desc.dst_core     = S2_CORE_CP;
    g_ch20_desc.channel_id   = S2_IPC_CH_L1C2CP_IND;
    g_ch20_desc.mode         = 1u;
    g_ch20_desc.channel_type = 3u;
    g_ch20_desc.ring_size    = sizeof(g_ch20_ring);
    g_ch20_desc.item_size    = sizeof(g_ch20_ring);
    g_ch20_desc.src_slot     = S2_MBOX_SLOT_L1C_CP;
    g_ch20_desc.src_notify   = 0u;
    g_ch20_desc.dst_slot     = S2_MBOX_SLOT_CP_L1C;
    g_ch20_desc.dst_notify   = 1u;
    g_ch20_desc.owner_core   = S2_CORE_CP;
    g_ch20_desc.tx_open      = 0u;
    g_ch20_desc.rx_open      = 1u;
    g_ch20_desc.prod         = 0u;
    g_ch20_desc.cons         = 0u;
    g_ch20_desc.buf_local    = (uint32_t)(uintptr_t)g_ch20_ring;

    /* Configure CP -> L1C mailbox TX slot (10) & publish ch20 descriptor to ipc.bin row 20 */
    s2_mbox_init_slot(S2_MBOX_SLOT_L1C_CP, S2_MBOX_SLOT_CP_L1C, S2_MBOX_SLOT_L1C_CP);
    cm7_dsb();
    S2_REG32(s2_ipc_desc_ptr_reg(S2_IPC_CH_L1C2CP_IND)) = (uint32_t)(uintptr_t)&g_ch20_desc;
    cm7_dsb();
}

static void cp_ipc_poll_handshake(void)
{
    if (g_mbox.ipc_ready) return;

    if (!g_ch19_desc) {
        uint32_t ch19_local = S2_REG32(s2_ipc_desc_ptr_reg(S2_IPC_CH_CP2L1C_PHY));
        if ((ch19_local & 0xff000000u) == 0x20000000u) {
            uint32_t ch19_global = s2_ipc_dtcm_to_global(S2_CORE_L1C, ch19_local);
            volatile struct s2_ipc_desc *d =
                (volatile struct s2_ipc_desc *)(uintptr_t)ch19_global;
            if (d->magic == S2_IPC_DESC_MAGIC && d->ring_size != 0u && d->buf_local != 0u) {
                g_ch19_desc        = d;
                g_ch19_ring_global = s2_ipc_dtcm_to_global(S2_CORE_L1C, d->buf_local);
                d->tx_open         = 1u;
                cm7_dsb();
            }
        }
    }

    if (g_ch19_desc &&
        g_ch19_desc->tx_open == 1u && g_ch19_desc->rx_open == 1u &&
        g_ch20_desc.tx_open == 1u  && g_ch20_desc.rx_open == 1u) {
        /* Once CP <-> L1C IPC is established, unblock L1C sched_init step 2 (0x7303769e),
         * which waits for ch 21 (L1C -> DSP) to report rx_open == 1. Clearing dst_notify
         * prevents L1C from stalling on an unacknowledged DSP mailbox doorbell, and
         * cp_ipc_drain_ch20() advances ch21->cons = prod so L1C's ch21 ring never fills. */
        uint32_t ch21_local = S2_REG32(s2_ipc_desc_ptr_reg(S2_IPC_CH_L1C_DSP_A));
        if ((ch21_local & 0xff000000u) == 0x20000000u) {
            volatile struct s2_ipc_desc *d21 =
                (volatile struct s2_ipc_desc *)(uintptr_t)s2_ipc_dtcm_to_global(S2_CORE_L1C, ch21_local);
            if (d21->magic == S2_IPC_DESC_MAGIC && d21->ring_size != 0u && d21->buf_local != 0u) {
                g_ch21_desc        = d21;
                g_ch21_ring_global = s2_ipc_dtcm_to_global(S2_CORE_L1C, d21->buf_local);
                d21->dst_notify    = 0u;
                d21->rx_open       = 1u;
                cm7_dsb();
            }
        }
        g_mbox.ipc_ready = 1u;
        cm7_dsb();
    }
}

static void cp_ipc_drain_ch21_dsp_sink(void)
{
    if (!g_ch21_desc) return;
    for (uint32_t iter = 0u; iter < 16u; iter++) {
        uint32_t avail = g_ch21_desc->prod - g_ch21_desc->cons;
        if (avail < sizeof(struct s2_cp2l1c_hdr)) break;

        struct s2_cp2l1c_hdr hdr;
        uint32_t got = s2_ipc_ring_read(g_ch21_desc, g_ch21_ring_global,
                                        (uint8_t *)&hdr, sizeof(hdr));
        if (got < sizeof(hdr)) break;

        uint32_t rem = (hdr.total_len > sizeof(hdr)) ? (hdr.total_len - sizeof(hdr)) : 0u;
        uint32_t copied = 0u;
        while (rem > 0u) {
            uint32_t chunk = (rem > sizeof(g_rx_tmp)) ? sizeof(g_rx_tmp) : rem;
            uint32_t n = s2_ipc_ring_read(g_ch21_desc, g_ch21_ring_global,
                                          g_rx_tmp, chunk);
            if (n == 0u) break;
            if (copied == 0u) copied = n;
            rem -= n;
        }

        /* L1C sched_init step 2 (0x7301c26c / 0x7301c360 -> 0x730572f4) sends a 28-byte
         * RF calibration request (msg_id=0xc492) on ch 21 and busy-waits up to 2 s per
         * point polling *(uint32_t *)done_flag_addr (payload+4, 0x733c9278) == 1. When
         * running without stock dsp.img, acknowledge with neutral zeroed cal results. */
        if (hdr.msg_id == 0x0000c492u && copied >= 12u) {
            uint32_t done_addr = (uint32_t)g_rx_tmp[4] |
                                 ((uint32_t)g_rx_tmp[5] << 8) |
                                 ((uint32_t)g_rx_tmp[6] << 16) |
                                 ((uint32_t)g_rx_tmp[7] << 24);
            uint32_t res_addr  = (uint32_t)g_rx_tmp[8] |
                                 ((uint32_t)g_rx_tmp[9] << 8) |
                                 ((uint32_t)g_rx_tmp[10] << 16) |
                                 ((uint32_t)g_rx_tmp[11] << 24);
            if (res_addr >= 0x73000000u && res_addr <= 0x733fff00u && (res_addr & 3u) == 0u) {
                /* Populate exact L1C identity IQ-cal values (matching stock L1C segment @ 0x730199fa):
                 *   w[0]=4 (shift), w[4]=0x01ff (FIR center tap), w[6]=0x0800 (Q unity gain).
                 * Zeroing w[4]/w[6] previously caused L1C to load Q_gain=0 into RXDFE! */
                for (uint32_t ant = 0u; ant < 2u; ant++) {
                    uint32_t base = res_addr + (ant << 5);
                    S2_REG32(base + 0x00u) = 4u;
                    S2_REG32(base + 0x04u) = 0u;
                    S2_REG32(base + 0x08u) = 0u;
                    S2_REG32(base + 0x0cu) = 0u;
                    S2_REG32(base + 0x10u) = 0x01ffu;
                    S2_REG32(base + 0x14u) = 0u;
                    S2_REG32(base + 0x18u) = 0x0800u;
                    S2_REG32(base + 0x1cu) = 0u;
                }
            }
            if (done_addr >= 0x73000000u && done_addr <= 0x733fff00u && (done_addr & 3u) == 0u) {
                cm7_dsb();
                S2_REG32(done_addr) = 1u;
                cm7_dsb();
            }
        }
    }
}

static void cp_ipc_drain_ch20(void)
{
    /* Service L1C -> DSP sink channel (ch 21) whenever stock DSP is omitted */
    cp_ipc_drain_ch21_dsp_sink();

    s2_mbox_ack_rx(S2_MBOX_SLOT_CP_L1C, S2_MBOX_SLOT_L1C_CP);

    for (uint32_t iter = 0u; iter < 8u; iter++) {
        uint32_t avail = g_ch20_desc.prod - g_ch20_desc.cons;
        if (avail < sizeof(struct s2_cp2l1c_hdr)) break;

        struct s2_cp2l1c_hdr hdr;
        uint32_t got = s2_ipc_ring_read(&g_ch20_desc, (uint32_t)(uintptr_t)g_ch20_ring,
                                        (uint8_t *)&hdr, sizeof(hdr));
        if (got < sizeof(hdr)) break;

        uint32_t rem = (hdr.total_len > sizeof(hdr)) ? (hdr.total_len - sizeof(hdr)) : 0u;
        while (rem > 0u) {
            uint32_t chunk = (rem > sizeof(g_rx_tmp)) ? sizeof(g_rx_tmp) : rem;
            uint32_t n = s2_ipc_ring_read(&g_ch20_desc, (uint32_t)(uintptr_t)g_ch20_ring,
                                          g_rx_tmp, chunk);
            if (n == 0u) break;
            rem -= n;
        }
        g_mbox.ch20_rx_msgs = g_mbox.ch20_rx_msgs + 1u;
        g_mbox.ch20_last_id = hdr.msg_id;
    }
}

static int cp_send_to_l1c(const uint8_t *pkt, uint32_t len)
{
    if (!g_mbox.ipc_ready || !g_ch19_desc) return -1;
    int rc = s2_ipc_ring_write(g_ch19_desc, g_ch19_ring_global, pkt, len, 1);
    if (rc == 0) {
        g_mbox.ch19_tx_msgs = g_mbox.ch19_tx_msgs + 1u;
        cm7_dsb();
    }
    return rc;
}

static void cp_delay_ms_drain(uint32_t ms)
{
    /* Live-calibrated against L1C's 10 ms AMT countdown (14 * 400k cycles = 10 ms -> ~560 MHz) */
    for (uint32_t i = 0u; i < ms; i++) {
        cp_ipc_drain_ch20();
        cm7_delay_cycles(560000u);
    }
}

static uint32_t cp_set_amt_mode_cfg(int enable, uint8_t cfg4, uint32_t *out_waited)
{
    if (out_waited) *out_waited = 0u;
    if (!g_mbox.ipc_ready) return 0xe0000006u;
    if (enable && !s2_l1c_is_rx_safe()) return 0xe0000005u;

    if (enable) {
        /* Wait up to 2 s for L1C sched_init (step 0..7) to finish before issuing msg 0x05/0x01 */
        for (uint32_t w = 0u; w < 2000u && S2_REG16(0x71204840u) < 7u; w++) {
            cp_ipc_drain_ch20();
            cm7_delay_cycles(400000u);
        }
        snapshot_stock_l1c_coefs();
        /* Clear DSP-less RX IQ-cal valid flags @ 0x731948f0 ONLY if uncalibrated (w6==0)
         * so L1C never loads Q_gain=0, while preserving host-programmed IQMC calibration! */
        for (uint32_t band = 0u; band < 3u; band++) {
            for (uint32_t ant = 0u; ant < 4u; ant++) {
                uint32_t entry = 0x731948f0u + band * 0x120u + ant * 0x24u;
                if (S2_REG16(entry + 0xa8u) == 0u) {
                    S2_REG16(entry + 0xb0u) = 0u;
                }
            }
        }
        cm7_dsb();
        if (!g_tramp_on && s2_l1c_amt_active() == 0u) {
            if (s2_l1c_tramp_install()) {
                g_tramp_on = 1u;
            }
        }
        if (g_tramp_on) {
            s2_l1c_tramp_set_ctl(0u);
        }
        /* Activate link 0 in L1C's 1 ms frame scheduler if not yet active (0x71204758) */
        if (S2_REG16(0x71204758u) == 0u) {
            uint32_t l5 = s2_l1c_build_msg_0x05_link_add(g_tx_pkt, 0u);
            if (cp_send_to_l1c(g_tx_pkt, l5) != 0) return 0xe0000007u;
            for (uint32_t w = 0u; w < 50u && S2_REG16(0x71204758u) == 0u; w++) {
                cp_ipc_drain_ch20();
                cm7_delay_cycles(400000u);
            }
        }
    } else if (g_amt_rx_state == 1u && g_tramp_on) {
        /* Cleanly close gapless 0xad SEARCH session via 0xae before exiting AMT */
        s2_l1c_tramp_set_ctl(0xaeu);
        cp_delay_ms_drain(12u);
        g_amt_rx_state = 0u;
    }

    uint32_t len = s2_l1c_build_msg_0x01_amt_cfg(g_tx_pkt, enable, cfg4);
    if (cp_send_to_l1c(g_tx_pkt, len) != 0) return 0xe0000007u;

    /* Poll up to ~400 ms for L1C amt_active + link_mode==0 (10 ms countdown complete) */
    uint32_t waited_ms = 0u;
    for (; waited_ms < 400u; waited_ms++) {
        cp_ipc_drain_ch20();
        uint8_t act = s2_l1c_amt_active();
        uint8_t lm  = s2_l1c_link_mode();
        if (enable ? (act == 1u && lm == 0u) : (act == 0u)) break;
        cm7_delay_cycles(400000u);
    }
    if (out_waited) *out_waited = waited_ms;

    uint8_t act = s2_l1c_amt_active();
    if (act == 0u) {
        g_amt_rx_state = 0u;
        if (g_tramp_on) {
            s2_l1c_tramp_uninstall();
            g_tramp_on = 0u;
        }
    } else if (enable && s2_l1c_link_mode() == 0u) {
        g_amt_rx_state = 0u;
    }
    return (enable ? (act == 1u) : (act == 0u)) ? 0u : 0xe0000003u;
}

static uint32_t cp_set_amt_mode(int enable, uint32_t *out_waited)
{
    return cp_set_amt_mode_cfg(enable, 0u, out_waited);
}

static void handle_command(uint32_t seq)
{
    uint32_t op   = g_mbox.cmd_op;
    uint32_t arg0 = g_mbox.cmd_arg0;
    uint32_t arg1 = g_mbox.cmd_arg1;
    uint32_t arg2 = g_mbox.cmd_arg2;
    uint32_t arg3 = g_mbox.cmd_arg3;

    g_mbox.rsp_status = 0u;
    g_mbox.rsp_val0   = 0u;
    g_mbox.rsp_val1   = 0u;
    g_mbox.rsp_val2   = 0u;
    g_mbox.rsp_val3   = 0u;

    switch (op) {
    case S2_CP_CMD_NOP:
        break;

    case S2_CP_CMD_PING:
        g_mbox.rsp_val0 = S2_REG32(CM7_SCB_CPUID);
        g_mbox.rsp_val1 = cm7_cycles();
        g_mbox.rsp_val2 = g_mbox.ipc_ready;
        g_mbox.rsp_val3 = ((uint32_t)s2_l1c_link_mode() << 8) | (uint32_t)s2_l1c_amt_active();
        break;

    case S2_CP_CMD_ECHO_XOR:
        g_mbox.rsp_val0 = arg0 ^ 0xa5a55a5au;
        g_mbox.rsp_val1 = arg1 ^ 0x5a5aa5a5u;
        break;

    case S2_CP_CMD_READ32:
        if ((arg0 & 3u) != 0u || s2_addr_is_tx_forbidden(arg0)) {
            g_mbox.rsp_status = 1u;
        } else {
            g_mbox.rsp_val0 = S2_REG32(arg0);
            g_mbox.rsp_val1 = arg0;
        }
        break;

    case S2_CP_CMD_AMT_MODE: {
        int enable = (arg0 != 0u) ? 1 : 0;
        uint32_t waited_ms = 0u;
        uint32_t st = cp_set_amt_mode(enable, &waited_ms);
        g_mbox.rsp_status = st;
        g_mbox.rsp_val0   = s2_l1c_amt_active();
        g_mbox.rsp_val1   = ((uint32_t)g_tramp_on << 8) | (uint32_t)s2_l1c_link_mode();
        g_mbox.rsp_val2   = waited_ms;
        g_mbox.rsp_val3   = g_ch19_desc ? g_ch19_desc->cons : 0u;
        break;
    }

    case S2_CP_CMD_AMT_RX_TUNE: {
        uint16_t nf       = (uint16_t)(arg0 & 0xffffu);
        uint8_t  bw       = (uint8_t)(arg1 & 0xffu);
        uint8_t  bw_flags = (uint8_t)((arg1 >> 8) & 0xffu); /* bit 0: 1=stock bw>=5 (CTL=0), 0=gapless (CTL=0x99) */
        uint8_t  ant_mask = (uint8_t)(arg2 & 0x0fu);
        int16_t  gain_db  = (int16_t)(int32_t)arg3;
        if (ant_mask == 0u) ant_mask = 0x0cu;
        if (bw < 3u || bw > 5u) {
            g_mbox.rsp_status = 0xe0000004u;
            break;
        }
        int b4_exp = s2_l1c_band4_is_expanded();
        uint16_t nf_min = b4_exp ? S2_BAND4_NF_MIN_EXP : S2_BAND4_NF_MIN_STOCK;
        uint16_t nf_max = b4_exp ? S2_BAND4_NF_MAX_EXP : S2_BAND4_NF_MAX_STOCK;
        if (nf < nf_min || nf > nf_max) {
            g_mbox.rsp_status = 0xe0000002u;
            g_mbox.rsp_val0   = (uint32_t)b4_exp;
            g_mbox.rsp_val1   = ((uint32_t)nf_max << 16) | nf_min;
            break;
        }
        if (!g_mbox.ipc_ready || !s2_l1c_is_rx_safe()) {
            g_mbox.rsp_status = 0xe0000005u;
            break;
        }

        /* Default for bw=3..6 is gapless SEARCH/0xad (cfg4=2 for bw>=5, cfg4=0/2 for bw<=4),
         * eliminating 0x97 TDD gaps on SF2/6 and enabling live 0xac per-antenna gain latch.
         * Passing bw_flags bit 0 = 1 selects stock DATA mode (cfg4=0, CTL=0x00) for A/B testing. */
        int use_stock_data = (bw >= 5u && (bw_flags & 1u));
        uint8_t want_cfg4  = use_stock_data ? 0u : ((bw >= 5u || (bw_flags & 8u)) ? 2u : 0u);
        /* Auto-enter AMT mode if not yet active (using requested cfg4: 0=DATA, 2=SEARCH) */
        if (s2_l1c_amt_active() != 1u) {
            uint32_t st = cp_set_amt_mode_cfg(1, want_cfg4, 0);
            if (st != 0u) {
                g_mbox.rsp_status = st;
                break;
            }
        }
        snapshot_stock_l1c_coefs();

        if (!use_stock_data) {
            /* Gapless SEARCH/0xad path (proven 16/16 14-symbol continuous RX + live 0xac gain latch
             * for bw=3..6; uses cfg4=2 for bw>=5 to prevent L1C assert 0x250:0x69b). */
            if (g_amt_rx_state == 2u || (g_amt_rx_state == 1u && (g_amt_bw != bw || g_filter_dirty)) ||
                (S2_REG8(S2_L1C_CFG4_ADDR) != want_cfg4)) {
                /* Clean IDLE bounce when switching bw, cfg4, filter settings, or leaving DATA mode */
                uint32_t st0 = cp_set_amt_mode(0, 0);
                if (st0 != 0u) { g_mbox.rsp_status = st0; break; }
                cp_delay_ms_drain(60u);
                uint32_t st1 = cp_set_amt_mode_cfg(1, want_cfg4, 0);
                if (st1 != 0u) { g_mbox.rsp_status = st1; break; }
                g_filter_dirty = 0u;
            } else if (g_amt_rx_state == 1u && g_tramp_on) {
                /* Close previous gapless SEARCH strobe cleanly before reprogramming PLL */
                s2_l1c_tramp_set_ctl(0xaeu);
                cp_delay_ms_drain(10u);
            }
            if (g_tramp_on) {
                s2_l1c_tramp_set_ctl(0xadu);
            }
            uint32_t len = s2_l1c_build_msg_0x12_rx_tune(g_tx_pkt, nf, bw, ant_mask, gain_db,
                                                         g_coef_a, g_coef_b);
            if (cp_send_to_l1c(g_tx_pkt, len) != 0) {
                g_mbox.rsp_status = 0xe0000007u;
                break;
            }
            cp_delay_ms_drain(25u);
            if (g_tramp_on) {
                for (uint32_t w = 0u; w < 120u && s2_l1c_link_mode() == 0u; w++) {
                    cp_ipc_drain_ch20();
                    cm7_delay_cycles(400000u);
                }
                /* Fire one-shot 0xac RFIC RX-ON + SPI gain latch, auto-returning to 16/16 gapless 0xad */
                uint32_t s0 = S2_REG32(S2_L1C_AMT_TRAMP_SHOTS);
                s2_l1c_tramp_set_ctl(S2_L1C_AMT_CTL_ONESHOT_AC);
                for (uint32_t w = 0u; w < 20u && S2_REG32(S2_L1C_AMT_TRAMP_SHOTS) == s0; w++) {
                    cp_ipc_drain_ch20();
                    cm7_delay_cycles(400000u);
                }
                cp_delay_ms_drain(8u);
            }
            g_amt_rx_state = 1u;
        } else {
            /* DATA path for bw == 5/6 (stock CTL=0x00 with 0x97 TDD gaps on SF2 & SF6):
             *   bw_flags bit 0: 1 = stock CTL=0x00, 0 = CTL=0x99
             *   bw_flags bit 1: 1 = live CTL toggle only (skip msg 0x12 if already in DATA at same bw) */
            if ((bw_flags & 2u) && g_amt_rx_state == 2u && g_amt_bw == bw) {
                if (g_tramp_on) {
                    s2_l1c_tramp_set_ctl((bw_flags & 1u) ? 0u : 0x99u);
                    cp_delay_ms_drain(15u);
                }
            } else {
                if (g_amt_rx_state != 0u) {
                    /* Always bounce cleanly through IDLE before issuing msg 0x12 for DATA mode */
                    uint32_t st0 = cp_set_amt_mode(0, 0);
                    if (st0 != 0u) { g_mbox.rsp_status = st0; break; }
                    cp_delay_ms_drain(60u);
                    uint32_t st1 = cp_set_amt_mode(1, 0);
                    if (st1 != 0u) { g_mbox.rsp_status = st1; break; }
                }
                if (g_tramp_on) {
                    s2_l1c_tramp_set_ctl((bw_flags & 1u) ? 0u : 0x99u);
                }
                uint32_t len = s2_l1c_build_msg_0x12_rx_tune(g_tx_pkt, nf, bw, ant_mask, gain_db,
                                                             g_coef_a, g_coef_b);
                if (cp_send_to_l1c(g_tx_pkt, len) != 0) {
                    g_mbox.rsp_status = 0xe0000007u;
                    break;
                }
                cp_delay_ms_drain(35u);
                g_amt_rx_state = 2u;
            }
        }

        g_amt_nf = nf;
        g_amt_bw = bw;
        g_filter_dirty = 0u;
        g_mbox.rsp_val0 = ((uint32_t)b4_exp << 24) | ((uint32_t)g_tramp_on << 20) |
                          ((uint32_t)g_amt_rx_state << 16) | (uint32_t)nf;
        g_mbox.rsp_val1 = ((uint32_t)s2_l1c_link_mode() << 8) | (uint32_t)s2_l1c_amt_active();
        g_mbox.rsp_val2 = g_ch19_desc ? g_ch19_desc->cons : 0u;
        g_mbox.rsp_val3 = S2_REG32(S2_L1C_AMT_TRAMP_CTL);
        break;
    }

    case S2_CP_CMD_SET_GAIN: {
        uint32_t ant_mask = arg0 & 0xffu;
        int16_t  gain_db  = (int16_t)(int32_t)arg1;
        s2_l1c_set_ant_gain_db(ant_mask, gain_db);
        if (g_amt_rx_state == 1u && g_tramp_on) {
            /* Latch live per-antenna RFIC RX gain via self-clearing one-shot 0x000100ac
             * (emits 0xac ONCE and auto-returns to gapless 0xad on the next 1 ms tick,
             * avoiding 15-slot event-table overflow in 2-antenna bw=5 mode!). */
            uint32_t s0 = S2_REG32(S2_L1C_AMT_TRAMP_SHOTS);
            s2_l1c_tramp_set_ctl(S2_L1C_AMT_CTL_ONESHOT_AC);
            for (uint32_t w = 0u; w < 20u && S2_REG32(S2_L1C_AMT_TRAMP_SHOTS) == s0; w++) {
                cp_ipc_drain_ch20();
                cm7_delay_cycles(400000u);
            }
            cp_delay_ms_drain(8u);
        } else {
            cp_delay_ms_drain(10u);
        }
        uint16_t g2 = (uint16_t)s2_l1c_read_ant_gain_db(2u);
        uint16_t g3 = (uint16_t)s2_l1c_read_ant_gain_db(3u);
        g_mbox.rsp_val0 = ((uint32_t)g3 << 16) | (uint32_t)g2;
        g_mbox.rsp_val1 = g_amt_rx_state;
        g_mbox.rsp_val2 = S2_REG16(S2_L1C_AMT_GAIN_EN);
        g_mbox.rsp_val3 = S2_REG32(S2_L1C_AMT_TRAMP_CTL);
        break;
    }

    case S2_CP_CMD_SET_RX_FILTER: {
        uint32_t lpf_mult    = arg0;
        uint32_t rxdfe_flags = arg1 & 0x7u;
        uint32_t r7_pair = 0u, rc_pair = 0u;
        int rc = s2_l1c_set_rx_filter(lpf_mult, rxdfe_flags, &r7_pair, &rc_pair);
        g_mbox.rsp_val0 = r7_pair;
        g_mbox.rsp_val1 = rc_pair;
        g_mbox.rsp_val2 = S2_REG32(0x710129c0u);
        g_mbox.rsp_val3 = S2_REG32(0x71015d44u);
        if (rc == 1) {
            g_filter_dirty = 1u;
            g_mbox.rsp_status = 0u;
        } else {
            g_mbox.rsp_status = (rc == -1) ? 0xe0000004u : 0xe0000009u;
        }
        break;
    }

    case S2_CP_CMD_RXDFE_CAP: {
        uint32_t ant_mask   = (arg0 & 0x0fu) ? (arg0 & 0x0fu) : 0x04u;
        uint32_t tap        = (arg1 == 0u) ? 0u : 1u;
        uint32_t ring_len   = (arg2 >= 0x10000u && arg2 <= S2_IQ_RING_SAFE_SIZE)
                              ? (arg2 & ~0xfffu) : 0x40000u;
        uint32_t measure_ms = arg3; /* 0 = legacy 16 ms cap; >0 = continuous DMA rate measure */
        uint32_t ring_base  = S2_IQ_RING_SAFE_BASE;

        /* Poison first 2 words so we prove fresh DMA writes */
        S2_REG32(ring_base + 0u) = 0x11223344u;
        S2_REG32(ring_base + 4u) = 0x55667788u;
        cm7_dsb();

        s2_rxdfe_arm_ring(ring_base, ring_len, ant_mask, tap);

        uint32_t wr0 = 0u, wr1 = 0u;
        for (uint32_t ms = 0u; ms < 200u; ms++) {
            cp_ipc_drain_ch20();
            uint32_t cur = s2_rxdfe_write_ptr();
            if (cur >= ring_base && cur < ring_base + ring_len) {
                if (wr0 == 0u) wr0 = cur;
                wr1 = cur;
                if (wr1 != wr0) break;
            }
            cm7_delay_cycles(400000u);
        }

        if (measure_ms > 0u && wr0 != 0u && wr1 != wr0) {
            if (measure_ms > 200u) measure_ms = 200u;
            /* Measure continuous RXDFE DMA byte rate & stall count over `measure_ms` ms
             * (CP clock = 400 MHz verified against 30.72 MSPS x 8 B/sample x 8/10 subframes). */
            uint32_t prev = s2_rxdfe_write_ptr();
            uint32_t t_start = cm7_cycles();
            uint32_t target_cyc = measure_ms * 400000u;
            uint32_t total_bytes = 0u;
            uint32_t max_stall_us = 0u;
            uint32_t last_move_cyc = t_start;
            while ((uint32_t)(cm7_cycles() - t_start) < target_cyc) {
                cp_ipc_drain_ch20();
                uint32_t cur = s2_rxdfe_write_ptr();
                if (cur >= ring_base && cur < ring_base + ring_len && cur != prev) {
                    uint32_t diff = (cur >= prev) ? (cur - prev) : (ring_len - (prev - cur));
                    total_bytes += diff;
                    prev = cur;
                    uint32_t stall_us = (uint32_t)(cm7_cycles() - last_move_cyc) / 400u;
                    if (stall_us > max_stall_us) max_stall_us = stall_us;
                    last_move_cyc = cm7_cycles();
                }
                cm7_delay_cycles(20000u); /* ~50 us poll -> catches any 1 ms 0x97 TDD gap cleanly */
            }
            uint32_t tail_stall_us = (uint32_t)(cm7_cycles() - last_move_cyc) / 400u;
            if (tail_stall_us > max_stall_us) max_stall_us = tail_stall_us;
            uint32_t elapsed_us = (uint32_t)(cm7_cycles() - t_start) / 400u;
            wr1 = prev;
            s2_rxdfe_stop();

            uint32_t rms = s2_rxdfe_rms_w0(ring_base, 1024u);
            g_mbox.rsp_val0   = total_bytes;
            g_mbox.rsp_val1   = elapsed_us;
            g_mbox.rsp_val2   = rms;
            g_mbox.rsp_val3   = (max_stall_us << 16) | ((wr1 - ring_base) >> 4);
            g_mbox.rsp_status = (total_bytes > 0u) ? 0u : 0xe0000008u;
            break;
        }

        if (wr0 == 0u || wr1 == wr0) {
            s2_rxdfe_stop();
            g_mbox.rsp_val0   = ((uint32_t)S2_REG8(S2_L1C_ASSERT_FLAG) << 24) |
                                (S2_REG32(0x610004e8u) & 0x00ffffffu); /* L1C assert mod */
            g_mbox.rsp_val1   = S2_REG32(0x610004ecu);                 /* L1C assert line */
            g_mbox.rsp_val2   = ((uint32_t)s2_l1c_amt_active() << 8) | (uint32_t)s2_l1c_link_mode();
            g_mbox.rsp_val3   = S2_REG32(S2_L1C_AMT_TRAMP_CTL);
            g_mbox.rsp_status = 0xe0000008u;
            break;
        }

        /* Legacy capture: let DMA fill ~16 ms more so RMS covers fresh samples */
        for (uint32_t ms = 0u; ms < 16u; ms++) {
            cp_ipc_drain_ch20();
            cm7_delay_cycles(400000u);
        }
        wr1 = s2_rxdfe_write_ptr();
        s2_rxdfe_stop();

        uint32_t rms = s2_rxdfe_rms_w0(ring_base, 1024u);
        g_mbox.rsp_val0   = wr0;
        g_mbox.rsp_val1   = wr1;
        g_mbox.rsp_val2   = rms;
        g_mbox.rsp_val3   = S2_REG32(ring_base);
        g_mbox.rsp_status = (wr0 != 0u && wr1 != wr0) ? 0u : 0xe0000008u;
        break;
    }

    default:
        g_mbox.rsp_status = 0xffffffffu;
        g_mbox.rsp_val0   = op;
        break;
    }

    cm7_dsb();
    g_mbox.rsp_seq = seq;
    cm7_dsb();
}

static void cp_mrc_snapshot_build_args(uint32_t flags)
{
    g_mrc_pending_build  = 1u;
    g_mrc_pending_rebake = ((flags & S2_CP_MRC_REQ_BUILD) == 0u) ? 1u : 0u;
    g_mrc_pb_clip_mask   = g_mrc_ctrl.req_clip_mask;
    g_mrc_pb_freq_khz    = g_mrc_ctrl.req_freq_khz;
    g_mrc_pb_nco_hz      = g_mrc_ctrl.req_nco_hz;
    g_mrc_pb_avg_g       = g_mrc_ctrl.req_avg_g;
    g_mrc_pb_bake_acc    = g_mrc_ctrl.req_bake_acc;
    g_mrc_pb_sym_idx     = g_mrc_ctrl.req_sym_in_end;
    for (uint32_t a = 0u; a < S2_CP_MRC_MAX_ANTS; a++) {
        g_mrc_pb_gain_db[a] = g_mrc_ctrl.req_gain_db[a];
        g_mrc_pb_rms[a]     = g_mrc_ctrl.req_rms[a];
        g_mrc_pb_noise[a]   = g_mrc_ctrl.req_noise[a];
        if (!g_mrc_pending_rebake) {
            for (int i = 0; i < 24; i++) {
                g_mrc_pb_pref_re[a][i] = g_mrc_ctrl.req_pref_re[a][i];
                g_mrc_pb_pref_im[a][i] = g_mrc_ctrl.req_pref_im[a][i];
            }
        }
    }
}

/* Cooperative fast-path ingest: safe to call both from main() and mid-build poll_cb!
 * Returns non-zero if a RESET/SHIFT_REF/FLUSH_RING aborted the active build so CP exits in <30 us. */
static int cp_mrc_poll_ingest(void *ctx)
{
    (void)ctx;
    uint32_t seq = g_mrc_ctrl.req_seq;
    if (seq == g_mrc_last_seq) return (int)g_mrc_abort_build;
    cm7_dsb();
    g_mrc_last_seq = seq;

    uint32_t flags = g_mrc_ctrl.req_flags;
    if (flags & S2_CP_MRC_REQ_RESET) {
        s2_cp_mrc_engine_reset(&g_mrc_eng,
                               g_mrc_ctrl.req_ants,
                               g_mrc_ctrl.req_sh,
                               g_mrc_ctrl.req_track,
                               g_mrc_ctrl.req_slip_mode,
                               g_mrc_ctrl.req_level_mode);
        g_mrc_abort_build   = 1u;
        g_mrc_pending_build = 0u;
    }
    if (flags & S2_CP_MRC_REQ_SHIFT_REF) {
        s2_cp_mrc_engine_shift_ref(&g_mrc_eng, g_mrc_ctrl.req_shift_samps);
        g_mrc_abort_build = 1u;
    }
    if (flags & S2_CP_MRC_REQ_FLUSH_RING) {
        s2_cp_mrc_engine_flush_ring(&g_mrc_eng);
        g_mrc_abort_build = 1u;
    }
    if (flags & S2_CP_MRC_REQ_INGEST) {
        uint32_t t0 = cm7_cycles();
        uint32_t b  = g_mrc_ctrl.req_bank;
        if (b >= S2_DEM_GPRE_SLOTS) b = 0u;
        uint32_t ns = g_mrc_ctrl.req_n_syms;
        if (ns > 4u) ns = 4u;
        uint32_t gpre_addr  = S2_DEM_SRAM_GPRE(b);
        uint32_t gpre_bytes = ns * s2_dem_gpre_sym_stride(g_mrc_eng.ants);
        cm7_dcache_invalidate_range(gpre_addr, gpre_bytes);
        uint32_t sym_idx[4];
        uint8_t  use_full[4], pred_ph[4], ph[4], good_in[4];
        float    c_in[4], g_in[4];
        for (uint32_t f = 0u; f < ns; f++) {
            sym_idx[f]  = g_mrc_ctrl.req_sym_idx[f];
            use_full[f] = g_mrc_ctrl.req_use_full[f];
            pred_ph[f]  = g_mrc_ctrl.req_pred_ph[f];
            ph[f]       = g_mrc_ctrl.req_ph[f];
            good_in[f]  = g_mrc_ctrl.req_good[f];
            c_in[f]     = g_mrc_ctrl.req_c[f];
            g_in[f]     = g_mrc_ctrl.req_g[f];
        }
        s2_cp_mrc_engine_ingest_bank_g(&g_mrc_eng, (const uint8_t *)(uintptr_t)gpre_addr,
                                       ns, sym_idx, use_full, pred_ph, ph, good_in, c_in, g_in);
        g_mrc_ctrl.last_ingest_cyc = cm7_cycles() - t0;
        g_mrc_ctrl.ingest_cnt      = g_mrc_ctrl.ingest_cnt + 1u;
    }
    if (flags & (S2_CP_MRC_REQ_BUILD | S2_CP_MRC_REQ_REBAKE)) {
        cp_mrc_snapshot_build_args(flags);
    }

    cm7_dsb();
    g_mrc_ctrl.gpre_done_seq = seq;
    if (!(flags & (S2_CP_MRC_REQ_BUILD | S2_CP_MRC_REQ_REBAKE))) {
        g_mrc_ctrl.ack_seq = seq;
    }
    cm7_dsb();
    return (int)g_mrc_abort_build;
}

static void cp_mrc_service(void)
{
    (void)cp_mrc_poll_ingest((void *)0);
    while (g_mrc_pending_build) {
        int      rebake    = (int)g_mrc_pending_rebake;
        uint32_t clip_mask = g_mrc_pb_clip_mask;
        uint32_t freq_khz  = g_mrc_pb_freq_khz;
        int32_t  nco_hz    = g_mrc_pb_nco_hz;
        float    avg_g     = g_mrc_pb_avg_g;
        int32_t  bake_acc  = g_mrc_pb_bake_acc;
        uint32_t sym_idx   = g_mrc_pb_sym_idx;
        int32_t  gain_db[4];
        uint32_t rms[4];
        float    noise[4];
        float    pref_re[4][24];
        float    pref_im[4][24];
        for (uint32_t a = 0u; a < S2_CP_MRC_MAX_ANTS; a++) {
            gain_db[a] = g_mrc_pb_gain_db[a];
            rms[a]     = g_mrc_pb_rms[a];
            noise[a]   = g_mrc_pb_noise[a];
            for (int i = 0; i < 24; i++) {
                pref_re[a][i] = g_mrc_pb_pref_re[a][i];
                pref_im[a][i] = g_mrc_pb_pref_im[a][i];
            }
        }
        g_mrc_pending_build = 0u;
        g_mrc_abort_build   = 0u;

        uint32_t next_slot = (g_mrc_ctrl.w_gen == 0u) ? 0u : (g_mrc_ctrl.w_slot ^ 1u);
        uint32_t w_addr    = S2_DEM_SRAM_WBUF(next_slot);
        uint32_t w_bytes   = g_mrc_eng.ants * 4096u;
        uint32_t t0        = cm7_cycles();

        g_mrc_ctrl.active_build = 1u;
        {
            /* Map live NCO offset to carrier index for optional DC-comb notch interpolation
             * using the actual ring sample rate (27 MS/s wide or 17 MS/s narrowband). */
            float fs_hz = 27000000.0f;
            if (s2_amt_lite_active()) {
                const volatile struct s2_amt_lite_mailbox *amb =
                    (const volatile struct s2_amt_lite_mailbox *)(uintptr_t)S2_AMT_LITE_MAILBOX_GLOBAL;
                if (amb->tune.resampler_step > 0x30000000u) fs_hz = 17000000.0f;
            } else if (S2_REG32(0x71015db8u) == 61440000u && S2_REG32(0x71015dc0u) == 15360000u) {
                const uint32_t hz = S2_REG32(0x71015dbcu);
                if (hz >= 15000000u && hz <= 40000000u) fs_hz = (float)hz;
            }
            float f_dc = (float)nco_hz * (1024.0f / fs_hz);
            float k_dc = f_dc - 1.0f - (float)g_mrc_eng.sh;
            while (k_dc >=  512.0f) k_dc -= 1024.0f;
            while (k_dc <  -512.0f) k_dc += 1024.0f;
            g_mrc_eng.dc_bin = (nco_hz != 0) ? k_dc : 999.0f;
        }
        s2_cp_mrc_engine_build_weights(&g_mrc_eng, rebake, avg_g, clip_mask, noise,
                                       pref_re, pref_im,
                                       (int16_t *)(uintptr_t)w_addr,
                                       cp_mrc_poll_ingest, (void *)0);
        g_mrc_ctrl.active_build = 0u;

        if (!g_mrc_abort_build) {
            cm7_dcache_clean_range(w_addr, w_bytes);
            if (cp_mrc_poll_ingest((void *)0)) continue;
            uint32_t cyc = cm7_cycles() - t0;
            uint32_t new_gen = g_mrc_ctrl.w_gen + 1u;

            if (!rebake && (new_gen <= 2u || (new_gen & 3u) == 1u)) {
                s2_cp_mrc_write_csi_snap(&g_csi_snap, &g_mrc_eng, new_gen, sym_idx,
                                         freq_khz, nco_hz, clip_mask, gain_db, noise, rms);
                if (cp_mrc_poll_ingest((void *)0)) continue;
            }

            g_mrc_ctrl.w_slot         = next_slot;
            g_mrc_ctrl.w_g_baked      = g_mrc_eng.g_baked;
            g_mrc_ctrl.w_bake_acc     = bake_acc;
            g_mrc_ctrl.w_sc_ratio     = g_mrc_eng.last_w_ratio;
            g_mrc_ctrl.w_mean_last    = g_mrc_eng.w_mean_last;
            g_mrc_ctrl.w_agree_coh    = g_mrc_eng.agree_coh;
            g_mrc_ctrl.w_used_mask    = g_mrc_eng.used_mask;
            g_mrc_ctrl.w_known_mode   = (uint32_t)g_mrc_eng.known_mode;
            for (uint32_t a = 0u; a < S2_CP_MRC_MAX_ANTS; a++) {
                g_mrc_ctrl.w_share[a] = g_mrc_eng.share[a];
            }
            g_mrc_ctrl.last_build_cyc = cyc;
            if (cyc > g_mrc_ctrl.max_build_cyc) g_mrc_ctrl.max_build_cyc = cyc;
            g_mrc_ctrl.build_cnt      = g_mrc_ctrl.build_cnt + 1u;
            cm7_dsb();
            g_mrc_ctrl.w_gen          = new_gen;
            g_mrc_ctrl.ack_seq        = g_mrc_last_seq;
            cm7_dsb();
        }
    }
}

int main(void)
{
    s2_cp_mpu_init_sdk();

    uint32_t *p = (uint32_t *)&g_mbox;
    for (uint32_t i = 0u; i < sizeof(g_mbox) / sizeof(uint32_t); i++) p[i] = 0u;
    uint32_t *mc = (uint32_t *)&g_mrc_ctrl;
    for (uint32_t i = 0u; i < sizeof(g_mrc_ctrl) / sizeof(uint32_t); i++) mc[i] = 0u;
    uint32_t *cs = (uint32_t *)&g_csi_snap;
    for (uint32_t i = 0u; i < sizeof(g_csi_snap) / sizeof(uint32_t); i++) cs[i] = 0u;

    cm7_dwt_init();

    /* Detect L1C AMT Lite mode: skip stock L1C IPC ch19/20/21 so CP never touches l1c_ofdm DTCM! */
    const uint32_t lite_mode = s2_amt_lite_active();
    if (!lite_mode) {
        cp_ipc_init_ch20();
    }

    g_mrc_ctrl.ready  = 1u;
    cm7_dsb();
    g_mrc_ctrl.magic  = S2_CP_MRC_MAGIC;
    g_csi_snap.magic  = S2_CSI_SNAP_MAGIC;
    g_csi_snap.version = S2_CSI_SNAP_VERSION;

    g_mbox.version    = 3u;
    g_mbox.heartbeat  = 1u;
    g_mbox.dwt_cyccnt = cm7_cycles();
    cm7_dsb();
    g_mbox.magic      = S2_CP_MAILBOX_MAGIC;
    cm7_dsb();

    uint32_t last_seq = 0u;
    for (;;) {
        cp_mrc_service();

        if (!lite_mode && !g_mrc_ctrl.active) {
            cp_ipc_poll_handshake();
            if (g_mbox.ipc_ready) {
                cp_ipc_drain_ch20();
            }
        } else if (!lite_mode && g_mbox.ipc_ready) {
            cp_ipc_drain_ch20();
        }

        uint32_t seq = g_mbox.cmd_seq;
        if (seq != last_seq) {
            last_seq = seq;
            handle_command(seq);
        }

        g_mbox.heartbeat  = g_mbox.heartbeat + 1u;
        g_mbox.dwt_cyccnt = cm7_cycles();
        cm7_dsb();
        if (!g_mrc_ctrl.active) {
            cm7_delay_cycles(4000u);
        }
    }
}
