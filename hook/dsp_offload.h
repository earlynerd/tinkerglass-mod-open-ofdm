/* SPDX-License-Identifier: MIT */
/*
 * dsp_offload.h — Clean-room Sparrow2 CEVA-XC Radio DSP ABI, boot/reset registers,
 * and persistent DMEM mailbox RPC interface shared by hook/hook.c (AP Cortex-M7)
 * and view/radio.c (host).
 *
 * Staging layout (inside the verified quiet SHARERAM window 0x732f0000..0x733bffff
 * so it never overlaps stock L1C's 0x73200000..0x732effff RXDMA region):
 *   - DSP_BOOT_ADDR  : 0x73340000 (clean-room bootstrap loader, 576 B)
 *   - DSP_STAGE_ADDR : 0x73350000 (clean-room dsp_rpc.bin container, ~46 KiB)
 *   - DSP_DMEM_GLOBAL: 0x72000000 (512 KiB local DSP DMEM, mapped via stock AP MPU R7)
 *   - DSP_MBOX_DMEM  : 0x00000100 (AP global 0x72000100, persistent RPC mailbox)
 *
 * Once the ~400 us bootstrap finishes loading PMEM/DMEM via PDMA/DDMA and jumps to
 * PMEM 0x000002d0, the DSP runs entirely out of internal PMEM/DMEM and never reads
 * 0x73340000 or 0x73350000 again, so the RXDFE capture ring may reuse SHARERAM freely.
 */
#ifndef TG_OPEN_OFDM_DSP_OFFLOAD_H
#define TG_OPEN_OFDM_DSP_OFFLOAD_H

#ifndef IQP_NO_STDINT
#include <stdint.h>
#endif

/* Sparrow2 DSP bus & staging addresses */
#define DSP_DMEM_GLOBAL         0x72000000u
#define DSP_DMEM_SIZE           0x00080000u  /* 512 KiB local DSP DMEM */
#define DSP_BOOT_ADDR           0x73340000u  /* 128-bit swizzled clean-room bootstrap */
#define DSP_BOOT_MAX            0x00001000u
#define DSP_STAGE_ADDR          0x73350000u  /* 32-byte section container (quiet SHARERAM) */
#define DSP_STAGE_MAX           0x00050000u  /* 320 KiB staging cap (ends 0x733a0000) */
#define DSP_STAGE_CHUNK         1024u        /* Max bytes per CMD_DSP_STAGE USB transfer */

/* Persistent RPC mailbox in DSP DMEM (matches dsp/build_dsp.py) */
#define DSP_MBOX_DMEM           0x00000100u
#define DSP_MBOX_GLOBAL         (DSP_DMEM_GLOBAL + DSP_MBOX_DMEM)
#define DSP_RPC_MAGIC           0x53325250u  /* "S2RP" */
#define DSP_RPC_STATUS_OK       0x53324f4bu  /* "S2OK" */

/* DSP boot / stall / reset / PMU clock control registers (receive DSP only) */
#define DSP_CTL_BASE            0x500d0000u
#define DSP_BOOT_VEC_REG        (DSP_CTL_BASE + 0x04u)
#define DSP_STALL_REG           (DSP_CTL_BASE + 0x08u)
#define DSP_KICK_REG            (DSP_CTL_BASE + 0x0cu)

#define DSP_RST_BASE            0x50013000u
#define DSP_RST_ASSERT0         (DSP_RST_BASE + 0x18u)
#define DSP_RST_ASSERT1         (DSP_RST_BASE + 0x1cu)
#define DSP_RST_REL0            (DSP_RST_BASE + 0x90u)
#define DSP_RST_REL1            (DSP_RST_BASE + 0x94u)

#define DSP_PMU_BASE            0x40004000u
#define DSP_PMU_UNLOCK_REG      (DSP_PMU_BASE + 0x008u)
#define DSP_PMU_UNLOCK_MAGIC    0x00736867u
#define DSP_PMU_PLL_CTRL        (DSP_PMU_BASE + 0x020u)
#define DSP_PMU_CLK_SEL         (DSP_PMU_BASE + 0x0fcu)
#define DSP_PMU_CLK_DIV         (DSP_PMU_BASE + 0x114u)

/* USB hook commands (extend hook/hook.c protocol) */
#define CMD_DSP_STAGE           20u  /* a0=dst_addr, a1=len (<=1024), payload follows odji_req */
#define CMD_DSP_CTL             21u  /* a0=DSP_CTL_*, a1=op, a2=arg0, a3=arg1, opt {arg2,arg3,arg4} */

#define DSP_CTL_STATUS          0u
#define DSP_CTL_BOOT            1u
#define DSP_CTL_RPC             2u
#define DSP_CTL_HALT            3u

/* Clean-room DSP RPC opcodes (1..27, matching dsp/build_dsp.py) */
#define DSP_OP_FFT64            1u
#define DSP_OP_FFT128           2u
#define DSP_OP_FFT256           3u
#define DSP_OP_FFT512           4u
#define DSP_OP_FFT1024          5u
#define DSP_OP_FFT2048          6u
#define DSP_OP_NOOP             7u
#define DSP_OP_CONJ             8u
#define DSP_OP_IFFT1024         9u
#define DSP_OP_POWER            10u
#define DSP_OP_VAVG             11u
#define DSP_OP_CMUL_CONJ        12u
#define DSP_OP_DDMA_IN          13u
#define DSP_OP_DDMA_OUT         14u
#define DSP_OP_DEINT_W0         15u
#define DSP_OP_CP_PROD          16u
#define DSP_OP_VSHL3_16         17u
#define DSP_OP_DEINT_2ANT       18u
#define DSP_OP_VADD16           19u
#define DSP_OP_OFDM_GATHER       20u
#define DSP_OP_OFDM_MRC_COMBINE  21u
#define DSP_OP_OFDM_ROT_SLICE    22u
#define DSP_OP_EXEC_BATCH       23u
#define DSP_OP_OFDM_FFT1024_2ANT 24u
#define DSP_OP_OFDM_NCO_MIX_2ANT 25u
#define DSP_OP_OFDM_UNPACK_4ANT  26u
#define DSP_OP_OFDM_MRC4_COMBINE 27u

typedef struct {
    volatile uint32_t magic;    /* +0x00: DSP writes "S2RP" once ready in poll loop */
    volatile uint32_t cmd_op;   /* +0x04: AP writes non-zero op; DSP clears to 0 on done */
    volatile uint32_t a0;       /* +0x08: arg0 (local DSP DMEM offset or ext addr) */
    volatile uint32_t a1;       /* +0x0c: arg1 */
    volatile uint32_t a2;       /* +0x10: arg2 */
    volatile uint32_t a3;       /* +0x14: arg3 */
    volatile uint32_t a4;       /* +0x18: arg4 / scalar return */
    volatile uint32_t status;   /* +0x1c: DSP writes "S2OK" before clearing cmd_op */
} dsp_rpc_mbox_t;

typedef struct {
    uint32_t w0;                /* STATUS/BOOT: magic, RPC: rc */
    uint32_t w1;                /* mbox->status */
    uint32_t cycles;            /* AP DWT cycle count */
    uint32_t a4;                /* mbox->a4 (or boot_cycles for STATUS) */
} dsp_ctl_rsp_t;

#endif /* TG_OPEN_OFDM_DSP_OFFLOAD_H */
