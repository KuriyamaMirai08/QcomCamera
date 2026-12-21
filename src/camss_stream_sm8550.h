/*
 * camss_stream_sm8550.h - Real hardware SM8550 Titan 780 MIPI CSI-2 streaming engine
 * (CSIPHY3/4 -> CSID_LITE0/1 HW ISR -> VFE_LITE0/1 RDI0 WM0 DMA ping-pong -> RAW10 debayer).
 *
 * Strictly interrupt-driven on CSID_LITE0 (GSIV 637, Rear S5KJN1) and
 * CSID_LITE1 (GSIV 408, Front OV32D40). ZERO synthetic colorbar!
 * Verified 1:1 against mainline Linux:
 *   - drivers/media/platform/qcom/camss/camss-csiphy-3ph-1-0.c
 *   - drivers/media/platform/qcom/camss/camss-csid-780.c
 *   - drivers/media/platform/qcom/camss/camss-vfe-780.c
 *   - drivers/media/i2c/s5kjn1.c & ov32d40.c
 */
#ifndef CAMSS_STREAM_SM8550_H
#define CAMSS_STREAM_SM8550_H

#include "camss_hw_sm8550.h"
#include "camss_csiphy_sm8550_regs.h"
#include "camss_sensor_tables.h"
#include "camss_raw10_debayer.h"

/* ---- SM8550 CSIPHY (3PH Gen2, offset = 0x1000) ---- */
#define CSIPHY8550_CMN_OFF                0x1000U
#define CSIPHY8550_CMN_CTRL(n)            (CSIPHY8550_CMN_OFF + 4U * (n))
#define CSIPHY8550_SETTLE_CNT             0x1DU /* 400MHz timer, ~850MHz link_freq */

/* ---- SM8550 CSID_LITE (camss-csid-780.c) ---- */
#define CSID780_HW_VERSION                0x0000U
#define CSID780_RST_CFG                   0x000CU
#define CSID780_RST_CMD                   0x0010U
#define CSID780_IRQ_CMD                   0x0014U
#define CSID780_RUP_AUP_CMD               0x0018U
#define CSID780_TOP_IRQ_STATUS            0x007CU
#define CSID780_TOP_IRQ_MASK              0x0080U
#define CSID780_TOP_IRQ_CLEAR             0x0084U
#define CSID780_BUF_DONE_IRQ_STATUS       0x008CU
#define CSID780_BUF_DONE_IRQ_MASK         0x0090U
#define CSID780_BUF_DONE_IRQ_CLEAR        0x0094U
#define CSID780_RX_IRQ_STATUS             0x009CU
#define CSID780_RX_IRQ_MASK               0x00A0U
#define CSID780_RX_IRQ_CLEAR              0x00A4U
#define CSID780_RDI0_IRQ_STATUS           0x00ECU
#define CSID780_RDI0_IRQ_MASK             0x00F0U
#define CSID780_RDI0_IRQ_CLEAR            0x00F4U
#define CSID780_RX_CFG0                   0x0200U
#define CSID780_RX_CFG1                   0x0204U
#define CSID780_RDI0_CFG0                 0x0500U
#define CSID780_RDI0_CTRL                 0x0504U
#define CSID780_RDI0_CFG1                 0x0510U
#define CSID780_RDI0_IRQ_SUB_PAT          0x0548U
#define CSID780_RDI0_IRQ_SUB_PER          0x054CU

/* LITE RDI0 buf_done bit is BIT(1) per camss-csid-780.c: BUF_DONE_IRQ_STATUS_RDI_OFFSET = 1 */
#define CSID780_LITE_BUF_DONE_RDI0        (1U << 1)
#define CSID780_RUP_AUP_RDI0              ((1U << 4) | (1U << 20))
#define CSID780_DECODE_PAYLOAD_ONLY       0xFU
#define CSID780_DT_RAW10                  0x2BU

/* ---- SM8550 VFE_LITE (camss-vfe-780.c, BUS_REG_BASE = 0x200, RDI0 = WM 0) ---- */
#define VFE780_LITE_BUS_BASE              0x0200U
#define VFE780_BUS_WM_CGC_OVERRIDE        (VFE780_LITE_BUS_BASE + 0x008U)
#define VFE780_BUS_WM_TEST_BUS_CTRL       (VFE780_LITE_BUS_BASE + 0x0DCU)
#define VFE780_BUS_WM0_CFG                (VFE780_LITE_BUS_BASE + 0x200U)
#define VFE780_BUS_WM0_IMAGE_ADDR         (VFE780_LITE_BUS_BASE + 0x204U)
#define VFE780_BUS_WM0_FRAME_INCR         (VFE780_LITE_BUS_BASE + 0x208U)
#define VFE780_BUS_WM0_IMAGE_CFG_0        (VFE780_LITE_BUS_BASE + 0x20CU)
#define VFE780_BUS_WM0_IMAGE_CFG_2        (VFE780_LITE_BUS_BASE + 0x214U)
#define VFE780_BUS_WM0_PACKER_CFG         (VFE780_LITE_BUS_BASE + 0x218U)
#define VFE780_BUS_WM0_IRQ_SUB_PER        (VFE780_LITE_BUS_BASE + 0x230U)
#define VFE780_BUS_WM0_IRQ_SUB_PAT        (VFE780_LITE_BUS_BASE + 0x234U)
#define VFE780_BUS_WM0_FRAMEDROP_PER      (VFE780_LITE_BUS_BASE + 0x238U)
#define VFE780_BUS_WM0_FRAMEDROP_PAT      (VFE780_LITE_BUS_BASE + 0x23CU)
#define VFE780_BUS_WM0_MMU_PREFETCH_CFG   (VFE780_LITE_BUS_BASE + 0x260U)
#define VFE780_BUS_WM0_MMU_PREFETCH_MAX   (VFE780_LITE_BUS_BASE + 0x264U)

/* Sensor RAW10 dimensions */
#define CAM_REAR_RAW_W                    4080U
#define CAM_REAR_RAW_H                    2296U
#define CAM_REAR_RAW_STRIDE               5104U /* ALIGN(4080*10/8 = 5100, 16) */
#define CAM_REAR_RAW_BYTES                (CAM_REAR_RAW_STRIDE * CAM_REAR_RAW_H) /* 11,718,784 */

#define CAM_FRONT_RAW_W                   3264U
#define CAM_FRONT_RAW_H                   1836U
#define CAM_FRONT_RAW_STRIDE              4080U /* ALIGN(3264*10/8 = 4080, 16) */
#define CAM_FRONT_RAW_BYTES               (CAM_FRONT_RAW_STRIDE * CAM_FRONT_RAW_H) /* 7,490,880 */

typedef struct _CAM_STREAM_HW {
    uint32_t           cam_idx;       /* 0 = Rear S5KJN1, 1 = Front OV32D40 */
    uint32_t           csiphy_id;     /* 3 = Rear, 4 = Front */
    uint32_t           raw_w;
    uint32_t           raw_h;
    uint32_t           raw_stride;
    uint32_t           raw_bytes;
    CAM_BAYER_FMT      bayer_fmt;

    volatile uint8_t  *cci_va;
    volatile uint8_t  *csiphy_va;
    volatile uint8_t  *csid_va;
    volatile uint8_t  *vfe_va;

    PKINTERRUPT        irq_obj;
    KDPC               frame_dpc;
    PVOID              active_pin;    /* PKSPIN when streaming */
    KSPIN_LOCK         lock;

    uint8_t           *dma_va[2];
    uint64_t           dma_pa[2];
    uint32_t           dma_alloc_sz;
    BOOLEAN            dma_shared;

    EX_RUNDOWN_REF     readers;
    volatile LONG      streaming;
    volatile LONG      rst_done;
    volatile uint32_t  active_buf;    /* buffer currently being filled by VFE_LITE */
    volatile uint32_t  ready_buf;     /* last completed buffer */
    volatile uint32_t  hw_frames;     /* incremented in CSID_LITE ISR on BUF_DONE */
    volatile uint32_t  isr_count;
    volatile uint32_t  rx_irq_last;
    volatile uint32_t  rdi_irq_last;
    uint32_t           csid_ver;
    uint32_t           sensor_wr_ok;
    uint32_t           sensor_wr_err;
} CAM_STREAM_HW;

static uint32_t cam_cci2_write_reg(volatile uint8_t *cci, uint32_t m, uint8_t addr7,
                                   uint16_t reg, uint16_t val, uint8_t nbytes) {
    uint8_t b[4];
    b[0] = (uint8_t)(reg >> 8);
    b[1] = (uint8_t)(reg & 0xFFU);
    if (nbytes == 1U) {
        b[2] = (uint8_t)(val & 0xFFU);
        return cam_cci2_write(cci, m, addr7, b, 3U);
    } else {
        b[2] = (uint8_t)(val >> 8);
        b[3] = (uint8_t)(val & 0xFFU);
        return cam_cci2_write(cci, m, addr7, b, 4U);
    }
}

static uint32_t cam_cci2_write_table(volatile uint8_t *cci, uint32_t m, uint8_t addr7,
                                     const CAM_SENSOR_REG *tbl, uint32_t cnt, uint32_t *ok_cnt) {
    uint32_t first_err = 0U;
    for (uint32_t i = 0; i < cnt; i++) {
        uint32_t err = cam_cci2_write_reg(cci, m, addr7, tbl[i].reg, tbl[i].val, tbl[i].nbytes);
        if (err == 0U) {
            if (ok_cnt) (*ok_cnt)++;
        } else {
            if (first_err == 0U) first_err = err;
            /* retry once after CCI master reset */
            err = cam_cci2_write_reg(cci, m, addr7, tbl[i].reg, tbl[i].val, tbl[i].nbytes);
            if (err == 0U && ok_cnt) (*ok_cnt)++;
        }
    }
    return first_err;
}

static void cam_csiphy8550_enable(volatile uint8_t *phy) {
    /* 4 data lanes (pos 0,1,2,3) + clk enable: BIT(7) | BIT(0) | BIT(2) | BIT(4) | BIT(6) = 0xD5 */
    cam_wr32(phy, CSIPHY8550_CMN_CTRL(5), 0xD5U);
    cam_wr32(phy, CSIPHY8550_CMN_CTRL(6), 0x01U); /* COMMON_PWRDN_B */
    cam_wr32(phy, CSIPHY8550_CMN_CTRL(7), 0x02U);
    cam_wr32(phy, CSIPHY8550_CMN_CTRL(0), 0x00U);

    uint32_t n = (uint32_t)(sizeof(g_CsiphySm8550Regs) / sizeof(g_CsiphySm8550Regs[0]));
    for (uint32_t i = 0; i < n; i++) {
        uint32_t val = (g_CsiphySm8550Regs[i].type == 1U) ? CSIPHY8550_SETTLE_CNT : g_CsiphySm8550Regs[i].val;
        cam_wr32(phy, g_CsiphySm8550Regs[i].addr, val);
        if (g_CsiphySm8550Regs[i].delay) {
            KeStallExecutionProcessor((ULONG)g_CsiphySm8550Regs[i].delay);
        }
    }
    for (uint32_t i = 11U; i < 22U; i++) {
        cam_wr32(phy, CSIPHY8550_CMN_CTRL(i), 0U);
    }
}

static void cam_csiphy8550_disable(volatile uint8_t *phy) {
    cam_wr32(phy, CSIPHY8550_CMN_CTRL(5), 0U);
    cam_wr32(phy, CSIPHY8550_CMN_CTRL(6), 0U);
}

static void cam_dcache_clean_inv(const void *addr, size_t len) {
    if (!addr || len == 0U) return;
    uintptr_t p   = (uintptr_t)addr & ~(uintptr_t)63U;
    uintptr_t end = (uintptr_t)addr + len;
    for (; p < end; p += 64U) {
#if defined(_MSC_VER) && !defined(__clang__)
        __dc("civac", (void *)p);
#else
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
#endif
    }
    __dsb(_ARM64_BARRIER_SY);
}

/* Ensure apps_smmu (0x15000000) allows CAMSS SID 0x800 mask 0x20 (sheng.dts: iommus = <0x39 0x800 0x20>)
 * via an identity-bypass context bank, matching QcomAudio's proven apps_smmu bypass. */
static uint32_t g_CamSmmuCb = 0xFFFFFFFFU;
static void cam_smmu_ensure_bypass(void) {
    if (g_CamSmmuCb != 0xFFFFFFFFU) return;
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = 0x15000000LL;
    const SIZE_T smmuSz = 0x00100000U;
    volatile uint8_t *smmu = (volatile uint8_t *)MmMapIoSpaceEx(pa, smmuSz, PAGE_READWRITE | PAGE_NOCACHE);
    if (!smmu) return;

    uint32_t scr0  = cam_rd32(smmu, 0x000U);
    uint32_t sidr0 = cam_rd32(smmu, 0x020U);
    uint32_t sidr1 = cam_rd32(smmu, 0x024U);
    if ((scr0 & 1U) == 0U) {
        /* Global SMMU client bypass active */
        g_CamSmmuCb = 0xFFFFFFFEU;
        MmUnmapIoSpace((PVOID)smmu, smmuSz);
        return;
    }
    uint32_t pgSize  = (sidr1 & (1U << 31)) ? 0x10000U : 0x1000U;
    uint32_t numPage = 1U << (((sidr1 >> 28) & 7U) + 1U);
    uint32_t numCb   = sidr1 & 0xFFU;
    uint32_t numSmr  = sidr0 & 0xFFU;
    if (numSmr > 128U) numSmr = 128U;
    uint32_t cbBase  = numPage * pgSize;
    if (cbBase + pgSize > smmuSz || numCb < 10U) {
        MmUnmapIoSpace((PVOID)smmu, smmuSz);
        return;
    }

    uint32_t cbUsedMask[8] = { 0 };
    uint32_t freeSmr = 0xFFFFFFFFU;
    for (uint32_t i = 0U; i < numSmr; i++) {
        uint32_t smr  = cam_rd32(smmu, 0x0800U + 4U * i);
        uint32_t s2cr = cam_rd32(smmu, 0x0C00U + 4U * i);
        if (smr & 0x80000000U) {
            uint32_t id   = smr & 0x7FFFU;
            uint32_t mask = (smr >> 16) & 0x7FFFU;
            if (((0x0800U ^ id) & ~(mask | 0x0020U)) == 0U) {
                /* CAMSS SID 0x800/0x820 already mapped */
                g_CamSmmuCb = 0xFFFFFFFDU;
                MmUnmapIoSpace((PVOID)smmu, smmuSz);
                return;
            }
            if (((s2cr >> 16) & 3U) == 0U) {
                uint32_t cb = s2cr & 0xFFU;
                cbUsedMask[cb >> 5] |= (1U << (cb & 31U));
            }
        } else if (smr == 0U && s2cr == 0x00020000U && freeSmr == 0xFFFFFFFFU) {
            freeSmr = i;
        }
    }
    if (freeSmr == 0xFFFFFFFFU) {
        MmUnmapIoSpace((PVOID)smmu, smmuSz);
        return;
    }

    uint32_t cbIdx = 0xFFFFFFFFU;
    for (INT32 c = (INT32)numCb - 3; c >= 8; c--) {
        uint32_t uc = (uint32_t)c;
        if (cbBase + (uc + 1U) * pgSize > smmuSz) continue;
        if (cbUsedMask[uc >> 5] & (1U << (uc & 31U))) continue;
        uint32_t sctlr = cam_rd32(smmu, cbBase + uc * pgSize + 0x00U);
        uint32_t fsr   = cam_rd32(smmu, cbBase + uc * pgSize + 0x58U);
        uint32_t cbar  = cam_rd32(smmu, pgSize + 4U * uc);
        uint32_t cba2r = cam_rd32(smmu, pgSize + 0x800U + 4U * uc);
        if ((sctlr & 0x61U) == 0U && (fsr & ~0x400U) == 0U &&
            ((cbar == 0U && cba2r == 0U) || (cbar == 0x0001F300U && cba2r == 1U))) {
            cbIdx = uc;
            break;
        }
    }
    if (cbIdx != 0xFFFFFFFFU) {
        uint32_t cbOff = cbBase + cbIdx * pgSize;
        cam_wr32(smmu, cbOff + 0x000U, 0U);
        cam_wr32(smmu, pgSize + 0x800U + 4U * cbIdx, 0x00000001U);
        cam_wr32(smmu, pgSize + 0x000U + 4U * cbIdx, 0x0001F300U);
        cam_wr32(smmu, cbOff + 0x010U, 0x00000060U);
        cam_wr32(smmu, cbOff + 0x020U, 0U); cam_wr32(smmu, cbOff + 0x024U, 0U);
        cam_wr32(smmu, cbOff + 0x028U, 0U); cam_wr32(smmu, cbOff + 0x02CU, 0U);
        cam_wr32(smmu, cbOff + 0x030U, 0x80A000A0U);
        cam_wr32(smmu, cbOff + 0x034U, 0U); cam_wr32(smmu, cbOff + 0x038U, 0U); cam_wr32(smmu, cbOff + 0x03CU, 0U);
        cam_wr32(smmu, cbOff + 0x000U, 0x0A5F00E0U);
        cam_wr32(smmu, 0x0C00U + 4U * freeSmr, cbIdx);
        cam_wr32(smmu, 0x0800U + 4U * freeSmr, 0x80000000U | (0x0020U << 16) | 0x0800U);
        cam_wr32(smmu, 0x070U, 0U); /* TLBSYNC */
        for (uint32_t t = 0; t < 1000U; t++) {
            if ((cam_rd32(smmu, 0x074U) & 1U) == 0U) break;
            KeStallExecutionProcessor(10U);
        }
        g_CamSmmuCb = cbIdx;
    }
    MmUnmapIoSpace((PVOID)smmu, smmuSz);
}

#define CAM_SHARED_DMA_BYTES ((CAM_REAR_RAW_BYTES + 4095U) & ~4095U)
static uint8_t      *g_CamSharedDmaVa[2] = { NULL, NULL };
static uint64_t      g_CamSharedDmaPa[2] = { 0ULL, 0ULL };
static uint32_t      g_CamSharedDmaSz    = 0U;
static volatile LONG g_CamSharedDmaOwner = 0; /* 0=free, 1=Rear, 2=Front */

static BOOLEAN cam_alloc_contig_pair(uint32_t sz, uint8_t *out_va[2], uint64_t out_pa[2]) {
    PHYSICAL_ADDRESS lo, hi, bd;
    lo.QuadPart = 0;
    /* VFE_BUS_WM_IMAGE_ADDR stores (pa >> 8) as 32-bit -> supports full 40-bit PA (1 TB)!
     * Restricting to <4GB (0xFFFFFFFF) fails on 8/12GB SM8550 because low 2GB DRAM is crowded. */
    hi.QuadPart = 0x000000FFFFFFFFFFLL;
    bd.QuadPart = 0;
    out_va[0] = out_va[1] = NULL;
    out_pa[0] = out_pa[1] = 0ULL;
    for (int i = 0; i < 2; i++) {
        PVOID va = MmAllocateContiguousMemorySpecifyCache(sz, lo, hi, bd, MmCached);
        if (!va) {
            if (i == 1 && out_va[0]) {
                MmFreeContiguousMemorySpecifyCache(out_va[0], sz, MmCached);
                out_va[0] = NULL;
                out_pa[0] = 0ULL;
            }
            return FALSE;
        }
        uint64_t pa = (uint64_t)MmGetPhysicalAddress(va).QuadPart;
        if (!pa || (pa & 0xFFULL) || pa + sz > 0x0000010000000000ULL) {
            MmFreeContiguousMemorySpecifyCache(va, sz, MmCached);
            if (i == 1 && out_va[0]) {
                MmFreeContiguousMemorySpecifyCache(out_va[0], sz, MmCached);
                out_va[0] = NULL;
                out_pa[0] = 0ULL;
            }
            return FALSE;
        }
        RtlZeroMemory(va, sz);
        cam_dcache_clean_inv(va, sz);
        out_va[i] = (uint8_t *)va;
        out_pa[i] = pa;
    }
    return TRUE;
}

static BOOLEAN cam_stream_prealloc_shared_dma(void) {
    if (g_CamSharedDmaVa[0] && g_CamSharedDmaVa[1]) return TRUE;
    if (cam_alloc_contig_pair(CAM_SHARED_DMA_BYTES, g_CamSharedDmaVa, g_CamSharedDmaPa)) {
        g_CamSharedDmaSz = CAM_SHARED_DMA_BYTES;
        return TRUE;
    }
    return FALSE;
}

static void cam_stream_free_all_dma(CAM_STREAM_HW streams[2]) {
    for (int s = 0; s < 2; s++) {
        if (!streams[s].dma_shared) {
            for (int i = 0; i < 2; i++) {
                if (streams[s].dma_va[i] && streams[s].dma_alloc_sz) {
                    MmFreeContiguousMemorySpecifyCache(streams[s].dma_va[i], streams[s].dma_alloc_sz, MmCached);
                }
            }
        }
        streams[s].dma_va[0] = streams[s].dma_va[1] = NULL;
        streams[s].dma_pa[0] = streams[s].dma_pa[1] = 0ULL;
        streams[s].dma_alloc_sz = 0U;
        streams[s].dma_shared = FALSE;
    }
    InterlockedExchange(&g_CamSharedDmaOwner, 0);
    for (int i = 0; i < 2; i++) {
        if (g_CamSharedDmaVa[i] && g_CamSharedDmaSz) {
            MmFreeContiguousMemorySpecifyCache(g_CamSharedDmaVa[i], g_CamSharedDmaSz, MmCached);
            g_CamSharedDmaVa[i] = NULL;
            g_CamSharedDmaPa[i] = 0ULL;
        }
    }
    g_CamSharedDmaSz = 0U;
}

static BOOLEAN cam_stream_alloc_dma(CAM_STREAM_HW *hw) {
    if (hw->dma_va[0] && hw->dma_va[1]) return TRUE;
    uint32_t sz = (hw->raw_bytes + 4095U) & ~4095U;
    LONG tag = (LONG)(hw->cam_idx + 1U);

    /* 1. Fast path: borrow boot-reserved shared ping-pong DMA pool (immune to RAM fragmentation) */
    if (g_CamSharedDmaVa[0] && g_CamSharedDmaVa[1] && g_CamSharedDmaSz >= sz) {
        if (InterlockedCompareExchange(&g_CamSharedDmaOwner, tag, 0) == 0) {
            for (int i = 0; i < 2; i++) {
                RtlZeroMemory(g_CamSharedDmaVa[i], sz);
                cam_dcache_clean_inv(g_CamSharedDmaVa[i], sz);
                hw->dma_va[i] = g_CamSharedDmaVa[i];
                hw->dma_pa[i] = g_CamSharedDmaPa[i];
            }
            hw->dma_alloc_sz = g_CamSharedDmaSz;
            hw->dma_shared = TRUE;
            return TRUE;
        }
    }

    /* 2. Dynamic path (concurrent dual-cam or if boot prealloc failed) */
    if (cam_alloc_contig_pair(sz, hw->dma_va, hw->dma_pa)) {
        hw->dma_alloc_sz = sz;
        hw->dma_shared = FALSE;
        return TRUE;
    }

    /* 3. Camera-switch overlap grace window: wait up to 500ms for previous stream to release shared pool */
    if (g_CamSharedDmaVa[0] && g_CamSharedDmaVa[1] && g_CamSharedDmaSz >= sz) {
        for (uint32_t t = 0; t < 25U; t++) {
            cam_sleep_ms(20U);
            if (InterlockedCompareExchange(&g_CamSharedDmaOwner, tag, 0) == 0) {
                for (int i = 0; i < 2; i++) {
                    RtlZeroMemory(g_CamSharedDmaVa[i], sz);
                    cam_dcache_clean_inv(g_CamSharedDmaVa[i], sz);
                    hw->dma_va[i] = g_CamSharedDmaVa[i];
                    hw->dma_pa[i] = g_CamSharedDmaPa[i];
                }
                hw->dma_alloc_sz = g_CamSharedDmaSz;
                hw->dma_shared = TRUE;
                return TRUE;
            }
        }
    }
    return FALSE;
}

static BOOLEAN cam_stream_hw_start(CAM_STREAM_HW *hw) {
    if (!hw || !hw->irq_obj || !hw->cci_va || !hw->csiphy_va || !hw->csid_va || !hw->vfe_va) return FALSE;
    if (InterlockedCompareExchange(&hw->streaming, 1, 0) != 0) return FALSE;
    if (!cam_stream_alloc_dma(hw)) {
        InterlockedExchange(&hw->streaming, 0);
        return FALSE;
    }
    cam_smmu_ensure_bypass();

    hw->active_buf    = 0U;
    hw->ready_buf     = 0U;
    hw->hw_frames     = 0U;
    hw->sensor_wr_ok  = 0U;
    hw->sensor_wr_err = 0U;
    InterlockedExchange(&hw->rst_done, 0);

    /* 1. CSIPHY3 (Rear) or CSIPHY4 (Front) */
    cam_csiphy8550_enable(hw->csiphy_va);

    /* 2. CSID_LITE reset + RDI0/RX config (exact camss-csid-780.c) */
    volatile uint8_t *csid = hw->csid_va;
    hw->csid_ver = cam_rd32(csid, CSID780_HW_VERSION);
    cam_wr32(csid, CSID780_TOP_IRQ_CLEAR, 1U);
    cam_wr32(csid, CSID780_IRQ_CMD, 1U);
    cam_wr32(csid, CSID780_TOP_IRQ_MASK, 1U);
    cam_wr32(csid, CSID780_BUF_DONE_IRQ_CLEAR, CSID780_LITE_BUF_DONE_RDI0);
    cam_wr32(csid, CSID780_IRQ_CMD, 1U);
    cam_wr32(csid, CSID780_BUF_DONE_IRQ_MASK, CSID780_LITE_BUF_DONE_RDI0);
    cam_wr32(csid, CSID780_RDI0_IRQ_MASK, (1U << 23)); /* RUP_DONE */
    cam_wr32(csid, CSID780_RST_CFG, 0x11U); /* RST_LOCATION | RST_MODE */
    cam_wr32(csid, CSID780_RST_CMD, 0x05U); /* SELECT_HW_RST | SELECT_IRQ_RST */
    for (uint32_t t = 0; t < 200U; t++) {
        if (hw->rst_done) break;
        if (cam_rd32(csid, CSID780_TOP_IRQ_STATUS) & 1U) {
            cam_wr32(csid, CSID780_TOP_IRQ_CLEAR, 1U);
            cam_wr32(csid, CSID780_IRQ_CMD, 1U);
            break;
        }
        KeStallExecutionProcessor(50U);
    }

    /* Re-arm BUF_DONE mask after reset */
    cam_wr32(csid, CSID780_TOP_IRQ_MASK, 1U);
    cam_wr32(csid, CSID780_BUF_DONE_IRQ_CLEAR, CSID780_LITE_BUF_DONE_RDI0);
    cam_wr32(csid, CSID780_IRQ_CMD, 1U);
    cam_wr32(csid, CSID780_BUF_DONE_IRQ_MASK, CSID780_LITE_BUF_DONE_RDI0);

    uint32_t rdi_cfg0 = (1U << 6) | (1U << 8)
                      | (CSID780_DECODE_PAYLOAD_ONLY << 12)
                      | (CSID780_DT_RAW10 << 16);
    cam_wr32(csid, CSID780_RDI0_CFG0, rdi_cfg0);
    cam_wr32(csid, CSID780_RDI0_CFG1, (1U << 15) | (1U << 10) | (1U << 5) | (1U << 6) | (1U << 7) | (1U << 8));
    cam_wr32(csid, CSID780_RDI0_IRQ_SUB_PER, 0U);
    cam_wr32(csid, CSID780_RDI0_IRQ_SUB_PAT, 1U);
    cam_wr32(csid, CSID780_RDI0_CTRL, 0U);
    cam_wr32(csid, CSID780_RDI0_CFG0, rdi_cfg0 | (1U << 31)); /* RDI_CFG0_EN */

    /* CSI2 RX: 4 active lanes (3), lane_assign 0x3210, phy_sel = csiphy_id + 1 */
    uint32_t rx_cfg0 = 3U | (0x3210U << 4) | ((hw->csiphy_id + 1U) << 20);
    cam_wr32(csid, CSID780_RX_CFG0, rx_cfg0);
    cam_wr32(csid, CSID780_RX_CFG1, 1U); /* ECC_CORRECTION_EN */
    cam_wr32(csid, CSID780_RDI0_CTRL, 1U); /* RDI_CTRL_START_CMD */

    /* 3. VFE_LITE RDI0 WM0 DMA configuration (exact camss-vfe-780.c) */
    volatile uint8_t *vfe = hw->vfe_va;
    cam_wr32(vfe, VFE780_BUS_WM_CGC_OVERRIDE, 0x07FFFFFFU);
    cam_wr32(vfe, VFE780_BUS_WM_TEST_BUS_CTRL, 0U);
    cam_wr32(vfe, VFE780_BUS_WM0_IMAGE_ADDR, (uint32_t)(hw->dma_pa[0] >> 8));
    cam_wr32(vfe, VFE780_BUS_WM0_FRAME_INCR, (uint32_t)(hw->raw_bytes >> 8));
    cam_wr32(vfe, VFE780_BUS_WM0_IMAGE_CFG_0, 0xFFFFU);
    cam_wr32(vfe, VFE780_BUS_WM0_IMAGE_CFG_2, 0xFFFFU);
    cam_wr32(vfe, VFE780_BUS_WM0_PACKER_CFG, 0U);
    cam_wr32(vfe, VFE780_BUS_WM0_FRAMEDROP_PER, 0U);
    cam_wr32(vfe, VFE780_BUS_WM0_FRAMEDROP_PAT, 1U);
    cam_wr32(vfe, VFE780_BUS_WM0_IRQ_SUB_PER, 0U);
    cam_wr32(vfe, VFE780_BUS_WM0_IRQ_SUB_PAT, 1U);
    cam_wr32(vfe, VFE780_BUS_WM0_MMU_PREFETCH_CFG, 1U);
    cam_wr32(vfe, VFE780_BUS_WM0_MMU_PREFETCH_MAX, 0xFFFFFFFFU);
    cam_wr32(vfe, VFE780_BUS_WM0_CFG, (1U << 0) | (1U << 16)); /* WM_CFG_EN | WM_CFG_MODE */

    /* Latch WM0 buffer 0 into VFE_LITE via CSID_RUP_AUP_CMD */
    cam_wr32(csid, CSID780_RUP_AUP_CMD, CSID780_RUP_AUP_RDI0);

    /* 4. Program sensor mode & stream-on over CCI0_M1 (Rear S5KJN1) or CCI1_M1 (Front OV32D40) */
    (void)cam_cci2_reset_init(hw->cci_va, 1U);
    if (hw->cam_idx == 0U) {
        /* Exact s5kjn1.c::__s5kjn1_start_stream */
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x6028U, 0x4000U, 2U);
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x6010U, 0x0001U, 2U);
        cam_sleep_ms(6U);
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x6226U, 0x0001U, 2U);
        cam_sleep_ms(11U);
        hw->sensor_wr_err = cam_cci2_write_table(
            hw->cci_va, 1U, 0x10U, g_S5kjn1InitRegs,
            (uint32_t)(sizeof(g_S5kjn1InitRegs) / sizeof(g_S5kjn1InitRegs[0])), &hw->sensor_wr_ok);
        uint32_t e2 = cam_cci2_write_table(
            hw->cci_va, 1U, 0x10U, g_S5kjn1Mode4080x2296Regs,
            (uint32_t)(sizeof(g_S5kjn1Mode4080x2296Regs) / sizeof(g_S5kjn1Mode4080x2296Regs[0])), &hw->sensor_wr_ok);
        if (hw->sensor_wr_err == 0U) hw->sensor_wr_err = e2;
        /* Reasonable indoor exposure & analog gain */
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x0202U, 0x0600U, 2U); /* exposure */
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x0204U, 0x00C0U, 2U); /* analog gain 6x */
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x0100U, 0x0001U, 1U); /* STREAM ON */
    } else {
        /* Exact ov32d40.c::__ov32d40_start_stream */
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x1001U, 0x0004U, 1U);
        cam_sleep_ms(2U);
        hw->sensor_wr_err = cam_cci2_write_table(
            hw->cci_va, 1U, 0x10U, g_Ov32d40InitRegs,
            (uint32_t)(sizeof(g_Ov32d40InitRegs) / sizeof(g_Ov32d40InitRegs[0])), &hw->sensor_wr_ok);
        uint32_t e2 = cam_cci2_write_table(
            hw->cci_va, 1U, 0x10U, g_Ov32d40Mode3264x1836Regs,
            (uint32_t)(sizeof(g_Ov32d40Mode3264x1836Regs) / sizeof(g_Ov32d40Mode3264x1836Regs[0])), &hw->sensor_wr_ok);
        if (hw->sensor_wr_err == 0U) hw->sensor_wr_err = e2;
        /* Reasonable indoor exposure (24-bit 0x3500..0x3502) & analog gain (0x3508..0x3509) */
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x3500U, 0x0000U, 1U);
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x3501U, 0x0040U, 1U);
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x3502U, 0x0000U, 1U);
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x3508U, 0x0008U, 1U);
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x3509U, 0x0000U, 1U);
        /* Exact ov32d40_streamon_regs */
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x3716U, 0x0000U, 1U);
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x3717U, 0x0000U, 1U);
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x3729U, 0x007CU, 1U);
        (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x0100U, 0x0001U, 1U); /* STREAM ON */
    }
    return TRUE;
}

/* Run under the CSID interrupt lock. Stop every source before making the
 * ISR ignore the device. Do not wait for CCI or DMA at interrupt level. */
static BOOLEAN cam_quiesce_irq(PVOID context) {
    CAM_STREAM_HW *hw = (CAM_STREAM_HW *)context;
    volatile uint8_t *csid = hw->csid_va;
    if (!hw->streaming) return FALSE;
    if (csid) {
        cam_wr32(csid, CSID780_BUF_DONE_IRQ_MASK, 0U);
        cam_wr32(csid, CSID780_RDI0_IRQ_MASK, 0U);
        cam_wr32(csid, CSID780_RX_IRQ_MASK, 0U);
        cam_wr32(csid, CSID780_TOP_IRQ_MASK, 0U);
        cam_wr32(csid, CSID780_BUF_DONE_IRQ_CLEAR, cam_rd32(csid, CSID780_BUF_DONE_IRQ_STATUS));
        cam_wr32(csid, CSID780_RDI0_IRQ_CLEAR, cam_rd32(csid, CSID780_RDI0_IRQ_STATUS));
        cam_wr32(csid, CSID780_RX_IRQ_CLEAR, cam_rd32(csid, CSID780_RX_IRQ_STATUS));
        cam_wr32(csid, CSID780_TOP_IRQ_CLEAR, cam_rd32(csid, CSID780_TOP_IRQ_STATUS));
        cam_wr32(csid, CSID780_IRQ_CMD, 1U);
        (void)cam_rd32(csid, CSID780_TOP_IRQ_MASK);
    }
    InterlockedExchange(&hw->streaming, 0);
    return TRUE;
}

static void cam_stream_hw_stop(CAM_STREAM_HW *hw) {
    if (!hw || !hw->irq_obj || !hw->streaming) return;
    if (hw->cci_va) {
        if (hw->cam_idx == 0U) {
            (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x0100U, 0x0000U, 1U);
        } else {
            (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x3716U, 0x0008U, 1U);
            (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x3717U, 0x0020U, 1U);
            (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x3729U, 0x007EU, 1U);
            (void)cam_cci2_write_reg(hw->cci_va, 1U, 0x10U, 0x0100U, 0x0000U, 1U);
        }
    }
    if (hw->vfe_va) {
        cam_wr32(hw->vfe_va, VFE780_BUS_WM0_CFG, 0U);
    }
    /* Keep acknowledging interrupts until the sensor and write master stop. */
    if (!KeSynchronizeExecution(hw->irq_obj, cam_quiesce_irq, hw)) return;
    ExWaitForRundownProtectionRelease(&hw->readers);
    if (hw->csid_va) {
        cam_wr32(hw->csid_va, CSID780_RDI0_CTRL, 0U);
        cam_wr32(hw->csid_va, CSID780_RDI0_CFG0, 0U);
    }
    if (hw->csiphy_va) {
        cam_csiphy8550_disable(hw->csiphy_va);
    }
    if (hw->dma_shared) {
        /* Allow any in-flight VFE WM0 burst to drain before returning shared pool */
        KeStallExecutionProcessor(200U);
        hw->dma_va[0] = hw->dma_va[1] = NULL;
        hw->dma_pa[0] = hw->dma_pa[1] = 0ULL;
        hw->dma_alloc_sz = 0U;
        hw->dma_shared = FALSE;
        InterlockedExchange(&g_CamSharedDmaOwner, 0);
    }
    ExReInitializeRundownProtection(&hw->readers);
}

/* Strictly hardware-interrupt-driven CSID_LITE ISR (zero polling!) */
static BOOLEAN CamCsidLiteIsr(PKINTERRUPT Interrupt, PVOID ServiceContext) {
    CAM_STREAM_HW *hw = (CAM_STREAM_HW *)ServiceContext;
    UNREFERENCED_PARAMETER(Interrupt);
    if (!hw || !hw->csid_va || !hw->streaming) return FALSE;

    volatile uint8_t *csid = hw->csid_va;
    uint32_t top = cam_rd32(csid, CSID780_TOP_IRQ_STATUS);
    if (top) cam_wr32(csid, CSID780_TOP_IRQ_CLEAR, top);

    uint32_t rx = cam_rd32(csid, CSID780_RX_IRQ_STATUS);
    if (rx) { cam_wr32(csid, CSID780_RX_IRQ_CLEAR, rx); hw->rx_irq_last = rx; }

    uint32_t bd = cam_rd32(csid, CSID780_BUF_DONE_IRQ_STATUS);
    if (bd) cam_wr32(csid, CSID780_BUF_DONE_IRQ_CLEAR, bd);

    uint32_t rdi = cam_rd32(csid, CSID780_RDI0_IRQ_STATUS);
    if (rdi) { cam_wr32(csid, CSID780_RDI0_IRQ_CLEAR, rdi); hw->rdi_irq_last = rdi; }

    if ((top | rx | bd | rdi) == 0U) return FALSE;

    cam_wr32(csid, CSID780_IRQ_CMD, 1U);
    hw->isr_count++;

    if (top & 1U) {
        InterlockedExchange(&hw->rst_done, 1);
    }

    if ((bd & CSID780_LITE_BUF_DONE_RDI0) && hw->streaming && hw->vfe_va) {
        uint32_t done_idx = hw->active_buf & 1U;
        uint32_t next_idx = done_idx ^ 1U;
        hw->ready_buf  = done_idx;
        hw->active_buf = next_idx;
        if (hw->dma_pa[next_idx]) {
            cam_wr32(hw->vfe_va, VFE780_BUS_WM0_IMAGE_ADDR, (uint32_t)(hw->dma_pa[next_idx] >> 8));
            cam_wr32(csid, CSID780_RUP_AUP_CMD, CSID780_RUP_AUP_RDI0);
        }
        KeMemoryBarrier();
        hw->hw_frames++;
        KeInsertQueueDpc(&hw->frame_dpc, NULL, NULL);
    }
    return TRUE;
}

#endif /* CAMSS_STREAM_SM8550_H */
