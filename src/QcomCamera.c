/*
 * WinQcomCamera.c - Mainline-based Qualcomm SM8550 Titan 780 CAMSS / CCI + Windows AVStream
 * Front & Rear Real Hardware Camera Driver for Xiaomi Pad 6S Pro (sheng, Windows 11 ARM64).
 *
 * Exposes two standard Windows AVStream Camera Capture Filters on ACPI\SHNG0005:
 *   - Filter 0 (Ref "Rear"):  Rear Main Camera  (Samsung S5KJN1 50MP, CCI0_M1@0x10, CSIPHY3 -> CSID_LITE0 -> VFE_LITE0)
 *   - Filter 1 (Ref "Front"): Front Camera      (OmniVision OV32D40 32MP, CCI1_M1@0x10, CSIPHY4 -> CSID_LITE1 -> VFE_LITE1)
 *
 * Strictly interrupt-driven on CSID_LITE0 (GSIV 637) & CSID_LITE1 (GSIV 408) with real
 * VFE_LITE RDI0 WM0 ping-pong DMA buffers & RAW10->NV12 Bayer debayer. ZERO synthetic colorbar!
 */
#include <ntddk.h>
#include <ntstrsafe.h>
#include <windef.h>
#define INITGUID
#include <guiddef.h>
#include <ks.h>
#include <ksmedia.h>

#include "camss_core.h"
#include "camss_hw_sm8550.h"
#include "camss_stream_sm8550.h"
#include "camss_power_sm.h"

#define CAM_POOL_TAG        'MACQ'
#define CAM_WIDTH           1280U
#define CAM_HEIGHT          720U
#define CAM_FPS             30U
#define CAM_FRAME_INTERVAL  333333LL /* 30 fps in 100ns units */
#define CAM_NV12_SIZE       ((CAM_WIDTH * CAM_HEIGHT * 3U) / 2U)
#define CAM_BITRATE         ((ULONG)((ULONGLONG)CAM_NV12_SIZE * 8ULL * CAM_FPS))

/* Standard Camera Interface GUIDs */
DEFINE_GUID(CAM_KSCATEGORY_VIDEO_CAMERA,
    0xE5323777, 0xF976, 0x4F5B, 0x9B, 0x55, 0xB9, 0x46, 0x99, 0xC4, 0x6E, 0x44);

DEFINE_GUID(CAM_MEDIASUBTYPE_NV12,
    0x3231564E, 0x0000, 0x0010, 0x80, 0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71);

DEFINE_GUID(CAM_REAR_FILTER_GUID,
    0x7A4B9011, 0x8550, 0x4C61, 0x81, 0x01, 0x53, 0x35, 0x4B, 0x4A, 0x4E, 0x31);
DEFINE_GUID(CAM_FRONT_FILTER_GUID,
    0x7A4B9012, 0x8550, 0x4C61, 0x81, 0x02, 0x4F, 0x56, 0x33, 0x32, 0x44, 0x34);

typedef struct _CAM_PIN_CTX {
    PKSPIN         Pin;
    BOOLEAN        IsFront;
    BOOLEAN        Running;
    ULONG          DeliveredFrames;
    uint8_t       *Snapshot;
    CAM_STREAM_HW *Hw;
} CAM_PIN_CTX;

static CAM_SM8550_BRINGUP g_CamBringup;
static CAM_STREAM_HW      g_CamStream[2]; /* 0 = Rear S5KJN1, 1 = Front OV32D40 */
static NTSTATUS           g_CamIrqConnectSt[2] = { STATUS_NOT_FOUND, STATUS_NOT_FOUND };
static ULONG              g_CamIrqVec[2] = { 0, 0 };
static KMUTEX             g_CamPowerLock;
static LONG               g_CamSyncInit = 0;
static BOOLEAN            g_CamSharedDmaPreallocOk = FALSE;
static CAM_POWER_SM       g_CamPowerSm;

static VOID CamWriteFileStr(PCWSTR Path, PCSTR Text, BOOLEAN Append)
{
    UNICODE_STRING path;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    HANDLE hFile = NULL;
    SIZE_T len = 0;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !Path || !Text) return;
    if (!NT_SUCCESS(RtlStringCbLengthA(Text, 4096, &len)) || len == 0) return;

    RtlInitUnicodeString(&path, Path);
    InitializeObjectAttributes(&oa, &path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    ACCESS_MASK access = Append ? (FILE_APPEND_DATA | SYNCHRONIZE) : (FILE_WRITE_DATA | SYNCHRONIZE);
    ULONG disp = Append ? FILE_OPEN_IF : FILE_OVERWRITE_IF;
    if (NT_SUCCESS(ZwCreateFile(&hFile, access, &oa, &iosb, NULL,
                                FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE,
                                disp, FILE_WRITE_THROUGH | FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
        LARGE_INTEGER off;
        off.QuadPart = 0;
        (VOID)ZwWriteFile(hFile, NULL, NULL, NULL, &iosb, (PVOID)Text, (ULONG)len, Append ? NULL : &off, NULL);
        (VOID)ZwClose(hFile);
    }
}

static VOID CamAppendCkpt(PCSTR Tag, uint32_t A, uint32_t B)
{
    UNREFERENCED_PARAMETER(Tag);
    UNREFERENCED_PARAMETER(A);
    UNREFERENCED_PARAMETER(B);
}

static VOID CamLogStreamState(PCSTR Ev, CAM_STREAM_HW *hw)
{
    CHAR line[320];
    if (!hw) return;
    if (NT_SUCCESS(RtlStringCbPrintfA(
            line, sizeof(line),
            "[CAM_STREAM] %s cam=%u uptime_ms=%llu wr_ok=%u wr_err=0x%08x isr=%u hw_frames=%u rx_irq=0x%08x rdi_irq=0x%08x\r\n",
            Ev, hw->cam_idx, KeQueryInterruptTime() / 10000ULL, hw->sensor_wr_ok, hw->sensor_wr_err,
            hw->isr_count, hw->hw_frames, hw->rx_irq_last, hw->rdi_irq_last))) {
        CamWriteFileStr(L"\\??\\C:\\Users\\Public\\winsheng_cam_stream.log", line, TRUE);
    }
}

static VOID CamInitStreamMetadata(VOID)
{
    /* Rear S5KJN1: CCI0 + CSIPHY3 + CSID_LITE0 + VFE_LITE0 */
    g_CamStream[0].cam_idx    = 0U;
    g_CamStream[0].csiphy_id  = 3U;
    g_CamStream[0].raw_w      = CAM_REAR_RAW_W;
    g_CamStream[0].raw_h      = CAM_REAR_RAW_H;
    g_CamStream[0].raw_stride = CAM_REAR_RAW_STRIDE;
    g_CamStream[0].raw_bytes  = CAM_REAR_RAW_BYTES;
    g_CamStream[0].bayer_fmt  = CAM_BAYER_GRBG;

    /* Front OV32D40: CCI1 + CSIPHY4 + CSID_LITE1 + VFE_LITE1 */
    g_CamStream[1].cam_idx    = 1U;
    g_CamStream[1].csiphy_id  = 4U;
    g_CamStream[1].raw_w      = CAM_FRONT_RAW_W;
    g_CamStream[1].raw_h      = CAM_FRONT_RAW_H;
    g_CamStream[1].raw_stride = CAM_FRONT_RAW_STRIDE;
    g_CamStream[1].raw_bytes  = CAM_FRONT_RAW_BYTES;
    g_CamStream[1].bayer_fmt  = CAM_BAYER_BGGR;
}

static VOID CamUnmapStreamingMmio(VOID)
{
    for (int i = 0; i < 2; i++) {
        volatile uint8_t *csid = g_CamStream[i].csid_va;
        g_CamStream[i].csid_va = NULL;
        KeMemoryBarrier();
        if (csid)                     { MmUnmapIoSpace((PVOID)csid, 0x1000U); }
        if (g_CamStream[i].cci_va)    { MmUnmapIoSpace((PVOID)g_CamStream[i].cci_va, SM8550_CAM_SZ_CCI); g_CamStream[i].cci_va = NULL; }
        if (g_CamStream[i].csiphy_va) { MmUnmapIoSpace((PVOID)g_CamStream[i].csiphy_va, 0x2000U); g_CamStream[i].csiphy_va = NULL; }
        if (g_CamStream[i].vfe_va)    { MmUnmapIoSpace((PVOID)g_CamStream[i].vfe_va, 0x1800U); g_CamStream[i].vfe_va = NULL; }
    }
}

static int CamMapStreamingMmio(VOID);
static int CamBringupHardwareLocked(VOID);

static int CamOpsPowerAndProbe(void *ctx)
{
    UNREFERENCED_PARAMETER(ctx);
    return CamBringupHardwareLocked();
}

static void CamOpsWakeSensors(void *ctx)
{
    UNREFERENCED_PARAMETER(ctx);
    cam_sm8550_wake_sensors();
}

static void CamOpsPowerDown(void *ctx)
{
    UNREFERENCED_PARAMETER(ctx);
    cam_sm8550_power_down();
}

static int CamOpsMapMmio(void *ctx)
{
    UNREFERENCED_PARAMETER(ctx);
    return CamMapStreamingMmio();
}

static void CamOpsUnmapMmio(void *ctx)
{
    UNREFERENCED_PARAMETER(ctx);
    CamUnmapStreamingMmio();
}

static const CAM_POWER_OPS g_CamPowerOps = {
    CamOpsPowerAndProbe,
    CamOpsWakeSensors,
    CamOpsPowerDown,
    CamOpsMapMmio,
    CamOpsUnmapMmio
};

static BOOLEAN CamPowerAcquire(VOID)
{
    if (!g_CamSyncInit) return FALSE;
    KeWaitForSingleObject(&g_CamPowerLock, Executive, KernelMode, FALSE, NULL);
    BOOLEAN ok = cam_power_sm_acquire(&g_CamPowerSm, &g_CamPowerOps, NULL) ? TRUE : FALSE;
    KeReleaseMutex(&g_CamPowerLock, FALSE);
    return ok;
}

static VOID CamPowerRelease(VOID)
{
    if (!g_CamSyncInit) return;
    KeWaitForSingleObject(&g_CamPowerLock, Executive, KernelMode, FALSE, NULL);
    CAM_HW_STATE prevState = g_CamPowerSm.hw_state;
    cam_power_sm_release(&g_CamPowerSm, &g_CamPowerOps, NULL);
    BOOLEAN enteredIdle = (prevState == CAM_HW_ACTIVE && g_CamPowerSm.hw_state == CAM_HW_IDLE_BUS_SAFE);
    KeReleaseMutex(&g_CamPowerLock, FALSE);
    if (enteredIdle) {
        CamWriteFileStr(L"\\??\\C:\\Users\\Public\\winsheng_cam.log",
                        "CAM_IDLE_STATE: sensors=RESET_N_LOW mclk=OFF (bus-safe)\r\n", TRUE);
    }
}

static VOID CamFrameDpc(PKDPC Dpc, PVOID DeferredContext, PVOID Arg1, PVOID Arg2)
{
    CAM_STREAM_HW *hw = (CAM_STREAM_HW *)DeferredContext;
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(Arg1);
    UNREFERENCED_PARAMETER(Arg2);

    PKSPIN pin = hw ? (PKSPIN)InterlockedCompareExchangePointer(&hw->active_pin, NULL, NULL) : NULL;
    if (pin && hw->streaming) {
        KsPinAttemptProcessing(pin, TRUE);
    }
}

static int CamMapStreamingMmio(VOID)
{
    PHYSICAL_ADDRESS pa;
    volatile uint8_t *csid0, *csid1;

    CamInitStreamMetadata();

    /* Rear S5KJN1: CCI0 + CSIPHY3 + CSID_LITE0 + VFE_LITE0 */
    pa.QuadPart = (LONGLONG)SM8550_CAM_PA_CCI0;       g_CamStream[0].cci_va    = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8550_CAM_SZ_CCI, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)SM8550_CAM_PA_CSIPHY3;    g_CamStream[0].csiphy_va = (volatile uint8_t *)MmMapIoSpaceEx(pa, 0x2000U, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)SM8550_CAM_PA_VFE_LITE0;  g_CamStream[0].vfe_va    = (volatile uint8_t *)MmMapIoSpaceEx(pa, 0x1800U, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)SM8550_CAM_PA_CSID_LITE0; csid0                    = (volatile uint8_t *)MmMapIoSpaceEx(pa, 0x1000U, PAGE_READWRITE | PAGE_NOCACHE);

    /* Front OV32D40: CCI1 + CSIPHY4 + CSID_LITE1 + VFE_LITE1 */
    pa.QuadPart = (LONGLONG)SM8550_CAM_PA_CCI1;       g_CamStream[1].cci_va    = (volatile uint8_t *)MmMapIoSpaceEx(pa, SM8550_CAM_SZ_CCI, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)SM8550_CAM_PA_CSIPHY4;    g_CamStream[1].csiphy_va = (volatile uint8_t *)MmMapIoSpaceEx(pa, 0x2000U, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)SM8550_CAM_PA_VFE_LITE1;  g_CamStream[1].vfe_va    = (volatile uint8_t *)MmMapIoSpaceEx(pa, 0x1800U, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)SM8550_CAM_PA_CSID_LITE1; csid1                    = (volatile uint8_t *)MmMapIoSpaceEx(pa, 0x1000U, PAGE_READWRITE | PAGE_NOCACHE);

    /* Publish csid_va last after barrier so CamCsidLiteIsr never sees half-initialized pointers. */
    KeMemoryBarrier();
    g_CamStream[0].csid_va = csid0;
    g_CamStream[1].csid_va = csid1;

    if (!g_CamStream[0].cci_va || !g_CamStream[0].csiphy_va || !g_CamStream[0].vfe_va || !g_CamStream[0].csid_va ||
        !g_CamStream[1].cci_va || !g_CamStream[1].csiphy_va || !g_CamStream[1].vfe_va || !g_CamStream[1].csid_va) {
        CamUnmapStreamingMmio();
        return 0;
    }
    return 1;
}

static VOID CamSavePgmPreview(PCWSTR Path, const uint8_t *nv12, uint32_t w, uint32_t h)
{
    /* Downsample 4x (320x180) grayscale Y plane to tiny 58 KB PGM for instant visual inspection */
    uint32_t pw = w / 4U, ph = h / 4U;
    uint32_t sz = 32U + pw * ph;
    uint8_t *buf = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sz, CAM_POOL_TAG);
    if (!buf) return;
    CHAR hdr[32];
    SIZE_T hlen = 0;
    if (!NT_SUCCESS(RtlStringCbPrintfA(hdr, sizeof(hdr), "P5\n%u %u\n255\n", pw, ph)) ||
        !NT_SUCCESS(RtlStringCbLengthA(hdr, sizeof(hdr), &hlen))) {
        ExFreePoolWithTag(buf, CAM_POOL_TAG);
        return;
    }
    RtlCopyMemory(buf, hdr, hlen);
    uint8_t *dst = buf + hlen;
    for (uint32_t y = 0; y < ph; y++) {
        const uint8_t *src = nv12 + (size_t)(y * 4U) * w;
        for (uint32_t x = 0; x < pw; x++) {
            dst[y * pw + x] = src[x * 4U];
        }
    }
    UNICODE_STRING path;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    HANDLE hFile = NULL;
    RtlInitUnicodeString(&path, Path);
    InitializeObjectAttributes(&oa, &path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (NT_SUCCESS(ZwCreateFile(&hFile, FILE_WRITE_DATA | SYNCHRONIZE, &oa, &iosb, NULL,
                                FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE,
                                FILE_OVERWRITE_IF, FILE_WRITE_THROUGH | FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
        LARGE_INTEGER off; off.QuadPart = 0;
        (VOID)ZwWriteFile(hFile, NULL, NULL, NULL, &iosb, buf, (ULONG)(hlen + pw * ph), &off, NULL);
        (VOID)ZwClose(hFile);
    }
    ExFreePoolWithTag(buf, CAM_POOL_TAG);
}

static uint64_t CamFnv64(const uint8_t *p, uint32_t n)
{
    uint64_t h = 14695981039346656037ULL;
    for (uint32_t i = 0; i < n; i += 31U) { h ^= p[i]; h *= 1099511628211ULL; }
    return h;
}

static VOID CamSelfTestOne(uint32_t idx)
{
    CAM_STREAM_HW *hw = &g_CamStream[idx];
    if (!cam_stream_hw_start(hw)) {
        CamLogStreamState("SELFTEST_START_FAIL", hw);
        return;
    }
    CamLogStreamState("SELFTEST_START_OK", hw);

    uint8_t *nv12 = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, CAM_NV12_SIZE, CAM_POOL_TAG);
    uint64_t h1 = 0, h2 = 0;
    uint32_t y_mean = 0, y_min = 255, y_max = 0, got_f1 = 0, got_f2 = 0;
    uint32_t waited_ms = 0;

    while (waited_ms < 2500U && hw->hw_frames < 3U) {
        if (!got_f1 && hw->hw_frames >= 1U && hw->dma_va[hw->ready_buf & 1U]) {
            h1 = CamFnv64(hw->dma_va[hw->ready_buf & 1U], hw->raw_bytes);
            got_f1 = 1U;
        }
        cam_sleep_ms(50U);
        waited_ms += 50U;
    }
    if (hw->hw_frames >= 1U && hw->dma_va[hw->ready_buf & 1U]) {
        const uint8_t *raw = hw->dma_va[hw->ready_buf & 1U];
        h2 = CamFnv64(raw, hw->raw_bytes);
        got_f2 = 1U;
        if (nv12) {
            cam_debayer_raw10_to_nv12(raw, hw->raw_w, hw->raw_h, hw->raw_stride,
                                      hw->bayer_fmt, nv12, CAM_WIDTH, CAM_HEIGHT);
            uint64_t sum = 0;
            uint32_t cnt = 0;
            for (uint32_t k = 0; k < CAM_WIDTH * CAM_HEIGHT; k += 16U) {
                uint8_t v = nv12[k];
                sum += v;
                if (v < y_min) y_min = v;
                if (v > y_max) y_max = v;
                cnt++;
            }
            if (cnt) y_mean = (uint32_t)(sum / cnt);
            CamSavePgmPreview(idx == 0U ? L"\\??\\D:\\WinShengDiag\\rear_frame.pgm"
                                        : L"\\??\\D:\\WinShengDiag\\front_frame.pgm",
                              nv12, CAM_WIDTH, CAM_HEIGHT);
        }
    }

    /* Read live CSID/VFE diagnostic registers before stopping */
    uint32_t csid_top = hw->csid_va ? cam_rd32(hw->csid_va, CSID780_TOP_IRQ_STATUS) : 0U;
    uint32_t csid_rx  = hw->csid_va ? cam_rd32(hw->csid_va, CSID780_RX_IRQ_STATUS) : 0U;
    uint32_t csid_bd  = hw->csid_va ? cam_rd32(hw->csid_va, CSID780_BUF_DONE_IRQ_STATUS) : 0U;
    uint32_t csid_rdi = hw->csid_va ? cam_rd32(hw->csid_va, CSID780_RDI0_IRQ_STATUS) : 0U;

    cam_stream_hw_stop(hw);
    if (nv12) ExFreePoolWithTag(nv12, CAM_POOL_TAG);

    CHAR line[420];
    if (NT_SUCCESS(RtlStringCbPrintfA(
            line, sizeof(line),
            "[CAM_SELFTEST] cam=%u hw_frames=%u isr=%u waited=%ums Y_mean=%u min=%u max=%u delta=%u h1=%08x h2=%08x csid_st=(top=0x%x rx=0x%x bd=0x%x rdi=0x%x)\r\n",
            idx, hw->hw_frames, hw->isr_count, waited_ms, y_mean, y_min, y_max,
            (got_f1 && got_f2 && h1 != h2) ? 1U : 0U,
            (uint32_t)h1, (uint32_t)h2, csid_top, csid_rx, csid_bd, csid_rdi))) {
        CamWriteFileStr(L"\\??\\C:\\Users\\Public\\winsheng_cam_stream.log", line, TRUE);
        CamWriteFileStr(L"\\??\\D:\\WinShengDiag\\cam_stream.log", line, TRUE);
    }
    CamLogStreamState("SELFTEST_STOP", hw);
}

static int CamBringupHardwareLocked(VOID)
{
    CHAR logBuf[1600];

    RtlZeroMemory(&g_CamBringup, sizeof(g_CamBringup));
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return 0;

    cam_sm8550_power_and_probe_ex(&g_CamBringup, CamAppendCkpt);

    BOOLEAN busOk = ((g_CamBringup.camnoc_axi & 0x80000001U) == 1U &&
                     (g_CamBringup.cpas_ahb & 0x80000001U) == 1U);
    BOOLEAN sharedDmaOk = g_CamSharedDmaPreallocOk ? TRUE : cam_stream_prealloc_shared_dma();
    g_CamSharedDmaPreallocOk = sharedDmaOk;

    BOOLEAN rearOk  = (g_CamBringup.rear_err == 0U && g_CamBringup.rear_id == 0x38E1U);
    BOOLEAN frontOk = (g_CamBringup.front_err == 0U && ((g_CamBringup.front_id >> 8) == 0x5632U));

    (VOID)RtlStringCbPrintfA(
        logBuf, sizeof(logBuf),
        "=== WinQcomCamera v4.4.5 (SM8550 Titan780 Real HW MIPI CSI-2 AVStream Lazy-Bringup + Boot-Prealloc Shared DMA + 40-bit PA + SMMU Bypass) ===\r\n"
        "LAZY_BRINGUP=1 BUS_OK=%u RPMH_MASK=0x%08x MMCX_HLVL=%u MXC_HLVL=%u\r\n"
        "GCC_BCR=0x%08x GCC_CAM_AHB=0x%08x GCC_CAM_XO=0x%08x GCC_HF_AXI=0x%08x\r\n"
        "TITAN_GDSC=0x%08x TITAN_CFG=0x%08x PLL0_MODE=0x%08x PLL2_MODE=0x%08x CCI_37M5=%u\r\n"
        "CPAS_AHB=0x%08x CAMNOC_AXI=0x%08x CCI0_CBCR=0x%08x CCI1_CBCR=0x%08x MCLK2=0x%08x MCLK4=0x%08x\r\n"
        "STREAM_CLKS: CSID=0x%08x IFE_LITE=0x%08x CSIPHY3=0x%08x CSIPHY4=0x%08x\r\n"
        "IRQ_CONNECT: CSID_LITE0(vec=0x%x)=0x%08x CSID_LITE1(vec=0x%x)=0x%08x\r\n"
        "SHARED_DMA: ok=%u sz=%u pa0=0x%llx pa1=0x%llx\r\n"
        "CCI0_VER=0x%08x(rst=%u) CCI1_VER=0x%08x(rst=%u)\r\n"
        "REAR_S5KJN1(CCI0_M1@0x10): probed=%u id=0x%04x err=0x%08x (exp=0x38E1)\r\n"
        "FRONT_OV32D40(CCI1_M1@0x10): probed=%u id=0x%06x err=0x%08x (exp=0x563244)\r\n"
        "AVSTREAM_FILTERS: Rear(1280x720 NV12 Real-HW) + Front(1280x720 NV12 Real-HW) REGISTERED\r\n",
        busOk ? 1u : 0u, g_CamBringup.rpmh_mask, g_CamBringup.mmcx_vlvl, g_CamBringup.mxc_vlvl,
        g_CamBringup.gcc_bcr, g_CamBringup.gcc_ahb, g_CamBringup.gcc_xo, g_CamBringup.gcc_hf_axi,
        g_CamBringup.titan_gdscr, g_CamBringup.titan_cfg,
        g_CamBringup.pll0_mode, g_CamBringup.pll2_mode, g_CamBringup.cci_clk_37m5,
        g_CamBringup.cpas_ahb, g_CamBringup.camnoc_axi,
        g_CamBringup.cci0_cbcr, g_CamBringup.cci1_cbcr, g_CamBringup.mclk2_cbcr, g_CamBringup.mclk4_cbcr,
        g_CamBringup.csid_cbcr, g_CamBringup.ife_lite_cbcr, g_CamBringup.csiphy3_cbcr, g_CamBringup.csiphy4_cbcr,
        g_CamIrqVec[0], (uint32_t)g_CamIrqConnectSt[0], g_CamIrqVec[1], (uint32_t)g_CamIrqConnectSt[1],
        sharedDmaOk ? 1u : 0u, g_CamSharedDmaSz,
        (unsigned long long)g_CamSharedDmaPa[0], (unsigned long long)g_CamSharedDmaPa[1],
        g_CamBringup.cci0_ver, g_CamBringup.cci0_rst_ok,
        g_CamBringup.cci1_ver, g_CamBringup.cci1_rst_ok,
        rearOk ? 1u : 0u, g_CamBringup.rear_id, g_CamBringup.rear_err,
        frontOk ? 1u : 0u, g_CamBringup.front_id, g_CamBringup.front_err);
    CamWriteFileStr(L"\\??\\C:\\Users\\Public\\winsheng_cam.log", logBuf, FALSE);

    return busOk ? 1 : 0;
}

/* ---- Windows AVStream Capture Pin (1280x720 NV12 Real Hardware MIPI CSI-2) ---- */

static NTSTATUS CamPinCreate(PKSPIN Pin, PIRP Irp)
{
    CAM_PIN_CTX *ctx;
    PKSFILTER filter = KsPinGetParentFilter(Pin);
    BOOLEAN isFront = FALSE;

    UNREFERENCED_PARAMETER(Irp);
    if (filter && filter->Descriptor && filter->Descriptor->ReferenceGuid) {
        if (RtlCompareMemory(filter->Descriptor->ReferenceGuid, &CAM_FRONT_FILTER_GUID, sizeof(GUID)) == sizeof(GUID)) {
            isFront = TRUE;
        }
    }

    ctx = (CAM_PIN_CTX *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*ctx), CAM_POOL_TAG);
    if (!ctx) return STATUS_INSUFFICIENT_RESOURCES;
    ctx->Pin = Pin;
    ctx->IsFront = isFront;
    ctx->Running = FALSE;
    ctx->DeliveredFrames = 0;
    ctx->Hw = &g_CamStream[isFront ? 1 : 0];
    ctx->Snapshot = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED,
        isFront ? CAM_FRONT_RAW_BYTES : CAM_REAR_RAW_BYTES, CAM_POOL_TAG);
    if (!ctx->Snapshot) {
        ExFreePoolWithTag(ctx, CAM_POOL_TAG);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    Pin->Context = ctx;
    CamLogStreamState("PIN_CREATE", ctx->Hw);
    return STATUS_SUCCESS;
}

static NTSTATUS CamPinClose(PKSPIN Pin, PIRP Irp)
{
    CAM_PIN_CTX *ctx = (CAM_PIN_CTX *)Pin->Context;
    UNREFERENCED_PARAMETER(Irp);
    if (ctx) {
        if (ctx->Running && ctx->Hw) {
            ctx->Running = FALSE;
            (void)InterlockedCompareExchangePointer(&ctx->Hw->active_pin, NULL, Pin);
            cam_stream_hw_stop(ctx->Hw);
            KeFlushQueuedDpcs();
            CamLogStreamState("CLOSE", ctx->Hw);
            CamPowerRelease();
        }
        ExFreePoolWithTag(ctx->Snapshot, CAM_POOL_TAG);
        ExFreePoolWithTag(ctx, CAM_POOL_TAG);
        Pin->Context = NULL;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS CamPinSetDeviceState(PKSPIN Pin, KSSTATE ToState, KSSTATE FromState)
{
    CAM_PIN_CTX *ctx = (CAM_PIN_CTX *)Pin->Context;
    if (!ctx || !ctx->Hw) return STATUS_SUCCESS;

    CamAppendCkpt("PIN_STATE", (ctx->IsFront ? 0x100U : 0U) | (uint32_t)FromState, (uint32_t)ToState);

    if (ToState == KSSTATE_RUN && !ctx->Running) {
        if (!CamPowerAcquire()) {
            return STATUS_DEVICE_NOT_READY;
        }
        ctx->DeliveredFrames = 0;
        if (InterlockedCompareExchangePointer(&ctx->Hw->active_pin, Pin, NULL) != NULL) {
            CamPowerRelease();
            return STATUS_DEVICE_BUSY;
        }
        ctx->Running = TRUE;
        BOOLEAN started = cam_stream_hw_start(ctx->Hw);
        CamLogStreamState(started ? "START" : "START_FAIL", ctx->Hw);
        if (!started) {
            ctx->Running = FALSE;
            (void)InterlockedCompareExchangePointer(&ctx->Hw->active_pin, NULL, Pin);
            CamPowerRelease();
            return STATUS_INSUFFICIENT_RESOURCES;
        }
    } else if (ToState != KSSTATE_RUN && ctx->Running) {
        ctx->Running = FALSE;
        (void)InterlockedCompareExchangePointer(&ctx->Hw->active_pin, NULL, Pin);
        cam_stream_hw_stop(ctx->Hw);
        KeFlushQueuedDpcs();
        CamLogStreamState("STOP", ctx->Hw);
        CamPowerRelease();
    }
    return STATUS_SUCCESS;
}

static NTSTATUS CamProcessFrame(PKSPIN Pin)
{
    CAM_PIN_CTX *ctx = (CAM_PIN_CTX *)Pin->Context;
    PKSSTREAM_POINTER leading;

    if (!ctx || !ctx->Running || !ctx->Hw || !ctx->Hw->streaming) return STATUS_PENDING;
    CAM_STREAM_HW *hw = ctx->Hw;

    /* STRICT REAL HARDWARE ONLY: wait until CSID_LITE ISR signals a real DMA frame! */
    uint32_t curHw = hw->hw_frames;
    if (curHw == 0U || curHw <= ctx->DeliveredFrames) {
        return STATUS_PENDING;
    }

    KeMemoryBarrier();
    uint32_t ridx = hw->ready_buf & 1U;
    if (!hw->dma_va[ridx]) return STATUS_PENDING;

    leading = KsPinGetLeadingEdgeStreamPointer(Pin, KSSTREAM_POINTER_STATE_LOCKED);
    if (!leading) return STATUS_PENDING;

    if (leading->OffsetOut.Remaining >= CAM_NV12_SIZE && leading->OffsetOut.Data != NULL) {
        cam_dcache_clean_inv(hw->dma_va[ridx], hw->raw_bytes);
        /* Only the copy must finish before DMA reclaims this slot. */
        RtlCopyMemory(ctx->Snapshot, hw->dma_va[ridx], hw->raw_bytes);
        KeMemoryBarrier();
        if (!hw->streaming || curHw != hw->hw_frames || ridx == hw->active_buf) {
            KsStreamPointerUnlock(leading, FALSE);
            return STATUS_PENDING;
        }
        cam_debayer_raw10_to_nv12(
            ctx->Snapshot, hw->raw_w, hw->raw_h, hw->raw_stride,
            hw->bayer_fmt, (uint8_t *)leading->OffsetOut.Data, CAM_WIDTH, CAM_HEIGHT);
        BOOLEAN first = (ctx->DeliveredFrames == 0U);
        ctx->DeliveredFrames = curHw;
        if (leading->StreamHeader != NULL) {
            PKSSTREAM_HEADER hdr = leading->StreamHeader;
            hdr->Duration = CAM_FRAME_INTERVAL;
            hdr->OptionsFlags = KSSTREAM_HEADER_OPTIONSF_SPLICEPOINT |
                                KSSTREAM_HEADER_OPTIONSF_DURATIONVALID;
            if (hdr->Size >= sizeof(KSSTREAM_HEADER) + sizeof(KS_FRAME_INFO)) {
                PKS_FRAME_INFO fi = (PKS_FRAME_INFO)(hdr + 1);
                fi->ExtendedHeaderSize = sizeof(KS_FRAME_INFO);
                fi->PictureNumber = (LONGLONG)curHw;
                fi->DropCount = 0;
                fi->dwFrameFlags = KS_VIDEO_FLAG_FRAME;
            }
        }
        /* NOTE: KsStreamPointerAdvanceOffsetsAndUnlock adds OutUsed to StreamHeader->DataUsed!
         * Do NOT pre-assign hdr->DataUsed = CAM_NV12_SIZE or DataUsed doubles (> FrameExtent)! */
        KsStreamPointerAdvanceOffsetsAndUnlock(leading, 0, CAM_NV12_SIZE, TRUE);
        if (first) CamLogStreamState("FIRST_MF_FRAME", hw);
        else if (curHw == 4U) CamLogStreamState("FOURTH_MF_FRAME", hw);
        return STATUS_SUCCESS;
    }
    KsStreamPointerUnlock(leading, FALSE);
    return STATUS_PENDING;
}

static NTSTATUS CamPinProcess(PKSPIN Pin)
{
    CAM_PIN_CTX *ctx = (CAM_PIN_CTX *)Pin->Context;
    CAM_STREAM_HW *hw = ctx ? ctx->Hw : NULL;
    if (!hw || !ctx->Running || !hw->streaming || !ExAcquireRundownProtection(&hw->readers))
        return STATUS_PENDING;
    NTSTATUS status = CamProcessFrame(Pin);
    ExReleaseRundownProtection(&hw->readers);
    return status;
}

static NTSTATUS CamPinIntersect(PVOID Context, PIRP Irp, PKSP_PIN PinInstance,
                                PKSDATARANGE CallerDataRange, PKSDATARANGE DescriptorDataRange,
                                ULONG BufferSize, PVOID Data, PULONG DataSize)
{
    const KS_DATARANGE_VIDEO *caller = (const KS_DATARANGE_VIDEO *)CallerDataRange;
    const KS_DATARANGE_VIDEO *desc   = (const KS_DATARANGE_VIDEO *)DescriptorDataRange;
    ULONG fmtSize = sizeof(KS_DATAFORMAT_VIDEOINFOHEADER);

    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(Irp);
    UNREFERENCED_PARAMETER(PinInstance);

    if (caller->DataRange.FormatSize < sizeof(KSDATARANGE)) return STATUS_NO_MATCH;
    *DataSize = fmtSize;
    if (BufferSize == 0) return STATUS_BUFFER_OVERFLOW;
    if (BufferSize < fmtSize) return STATUS_BUFFER_TOO_SMALL;

    KS_DATAFORMAT_VIDEOINFOHEADER *out = (KS_DATAFORMAT_VIDEOINFOHEADER *)Data;
    RtlZeroMemory(out, fmtSize);
    out->DataFormat = desc->DataRange;
    out->DataFormat.FormatSize = fmtSize;
    out->DataFormat.SampleSize = CAM_NV12_SIZE;
    out->VideoInfoHeader = desc->VideoInfoHeader;
    return STATUS_SUCCESS;
}

static const KS_DATARANGE_VIDEO g_CamFormatNV12 = {
    {
        sizeof(KS_DATARANGE_VIDEO),
        0,
        CAM_NV12_SIZE,
        0,
        STATICGUIDOF(KSDATAFORMAT_TYPE_VIDEO),
        { 0x3231564E, 0x0000, 0x0010, { 0x80, 0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71 } },
        STATICGUIDOF(KSDATAFORMAT_SPECIFIER_VIDEOINFO)
    },
    TRUE,
    TRUE,
    KS_VIDEOSTREAM_CAPTURE,
    0,
    {
        STATICGUIDOF(KSDATAFORMAT_SPECIFIER_VIDEOINFO),
        KS_AnalogVideo_None,
        { CAM_WIDTH, CAM_HEIGHT },
        { CAM_WIDTH, CAM_HEIGHT },
        { CAM_WIDTH, CAM_HEIGHT },
        1, 1,
        1, 1,
        { CAM_WIDTH, CAM_HEIGHT },
        { CAM_WIDTH, CAM_HEIGHT },
        1, 1,
        0, 0, 0, 0,
        CAM_FRAME_INTERVAL,
        CAM_FRAME_INTERVAL,
        CAM_BITRATE,
        CAM_BITRATE
    },
    {
        { 0, 0, CAM_WIDTH, CAM_HEIGHT },
        { 0, 0, CAM_WIDTH, CAM_HEIGHT },
        CAM_BITRATE,
        0,
        CAM_FRAME_INTERVAL,
        {
            sizeof(KS_BITMAPINFOHEADER),
            (LONG)CAM_WIDTH,
            (LONG)CAM_HEIGHT,
            1,
            12,
            0x3231564E,
            CAM_NV12_SIZE,
            0, 0, 0, 0
        }
    }
};

static const PKSDATARANGE g_CamPinFormats[] = {
    (PKSDATARANGE)&g_CamFormatNV12
};

static const KSPIN_DISPATCH g_CamPinDispatch = {
    CamPinCreate,
    CamPinClose,
    CamPinProcess,
    NULL,
    NULL,
    CamPinSetDeviceState,
    NULL,
    NULL,
    NULL,
    NULL
};

static DECLARE_SIMPLE_FRAMING_EX(
    g_CamPinFraming,
    STATICGUIDOF(KSMEMORY_TYPE_KERNEL_NONPAGED),
    KSALLOCATOR_REQUIREMENTF_SYSTEM_MEMORY | KSALLOCATOR_REQUIREMENTF_PREFERENCES_ONLY,
    4,
    0,
    CAM_NV12_SIZE,
    CAM_NV12_SIZE
);

static const KSPIN_DESCRIPTOR_EX g_CamPinDescriptors[] = {
    {
        &g_CamPinDispatch,
        NULL,
        {
            0, NULL,
            0, NULL,
            SIZEOF_ARRAY(g_CamPinFormats), g_CamPinFormats,
            KSPIN_DATAFLOW_OUT,
            KSPIN_COMMUNICATION_BOTH,
            &PINNAME_VIDEO_CAPTURE,
            &PINNAME_VIDEO_CAPTURE,
            0
        },
        KSPIN_FLAG_PROCESS_IN_RUN_STATE_ONLY | KSPIN_FLAG_ASYNCHRONOUS_PROCESSING,
        1, 1,
        &g_CamPinFraming,
        CamPinIntersect
    }
};

static const GUID g_CamFilterCategories[] = {
    { 0xE5323777, 0xF976, 0x4F5B, { 0x9B, 0x55, 0xB9, 0x46, 0x99, 0xC4, 0x6E, 0x44 } },
    STATICGUIDOF(KSCATEGORY_VIDEO),
    STATICGUIDOF(KSCATEGORY_CAPTURE)
};

static const KSFILTER_DESCRIPTOR g_RearFilterDesc = {
    NULL,
    NULL,
    KSFILTER_DESCRIPTOR_VERSION,
    0,
    &CAM_REAR_FILTER_GUID,
    DEFINE_KSFILTER_PIN_DESCRIPTORS(g_CamPinDescriptors),
    DEFINE_KSFILTER_CATEGORIES(g_CamFilterCategories),
    0, sizeof(KSNODE_DESCRIPTOR), NULL,
    0, NULL,
    NULL
};

static const KSFILTER_DESCRIPTOR g_FrontFilterDesc = {
    NULL,
    NULL,
    KSFILTER_DESCRIPTOR_VERSION,
    0,
    &CAM_FRONT_FILTER_GUID,
    DEFINE_KSFILTER_PIN_DESCRIPTORS(g_CamPinDescriptors),
    DEFINE_KSFILTER_CATEGORIES(g_CamFilterCategories),
    0, sizeof(KSNODE_DESCRIPTOR), NULL,
    0, NULL,
    NULL
};

static const PKSFILTER_DESCRIPTOR g_CamFilterDescs[] = {
    &g_RearFilterDesc,
    &g_FrontFilterDesc
};

static VOID CamConnectCsidIrqs(PCM_RESOURCE_LIST Translated)
{
    if (!Translated || Translated->Count == 0) return;
    PCM_PARTIAL_RESOURCE_LIST prl = &Translated->List[0].PartialResourceList;
    ULONG irqIdx = 0;

    for (ULONG i = 0; i < prl->Count && irqIdx < 2U; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR d = &prl->PartialDescriptors[i];
        if (d->Type != CmResourceTypeInterrupt) continue;

        CAM_STREAM_HW *hw = &g_CamStream[irqIdx];
        ExInitializeRundownProtection(&hw->readers);
        KeInitializeSpinLock(&hw->lock);
        KeInitializeDpc(&hw->frame_dpc, CamFrameDpc, hw);
        g_CamIrqVec[irqIdx] = d->u.Interrupt.Vector;
        KINTERRUPT_MODE mode = (d->Flags & CM_RESOURCE_INTERRUPT_LATCHED) ? Latched : LevelSensitive;
        g_CamIrqConnectSt[irqIdx] = IoConnectInterrupt(
            &hw->irq_obj,
            CamCsidLiteIsr,
            hw,
            &hw->lock,
            d->u.Interrupt.Vector,
            (KIRQL)d->u.Interrupt.Level,
            (KIRQL)d->u.Interrupt.Level,
            mode,
            (d->ShareDisposition == CmResourceShareShared) ? TRUE : FALSE,
            d->u.Interrupt.Affinity,
            FALSE);
        irqIdx++;
    }
}

static VOID CamDisconnectCsidIrqs(VOID)
{
    for (int i = 0; i < 2; i++) {
        if (g_CamStream[i].streaming) {
            (void)InterlockedExchangePointer(&g_CamStream[i].active_pin, NULL);
            cam_stream_hw_stop(&g_CamStream[i]);
        }
        if (g_CamStream[i].irq_obj) {
            IoDisconnectInterrupt(g_CamStream[i].irq_obj);
            g_CamStream[i].irq_obj = NULL;
        }
    }
    KeFlushQueuedDpcs();
}

static VOID CamDeviceStop(PKSDEVICE Device, PIRP Irp)
{
    UNREFERENCED_PARAMETER(Device);
    UNREFERENCED_PARAMETER(Irp);
    if (g_CamSyncInit) {
        KeWaitForSingleObject(&g_CamPowerLock, Executive, KernelMode, FALSE, NULL);
        cam_power_sm_mark_stopping(&g_CamPowerSm);
        KeReleaseMutex(&g_CamPowerLock, FALSE);
    }
    CamDisconnectCsidIrqs();
    if (g_CamSyncInit) {
        KeWaitForSingleObject(&g_CamPowerLock, Executive, KernelMode, FALSE, NULL);
        cam_power_sm_on_stop(&g_CamPowerSm, &g_CamPowerOps, NULL);
        KeReleaseMutex(&g_CamPowerLock, FALSE);
    } else {
        CamUnmapStreamingMmio();
    }
    cam_stream_free_all_dma(g_CamStream);
    g_CamSharedDmaPreallocOk = FALSE;
}

static VOID CamDeviceSetPower(PKSDEVICE Device, PIRP Irp, DEVICE_POWER_STATE To, DEVICE_POWER_STATE From)
{
    UNREFERENCED_PARAMETER(Device);
    UNREFERENCED_PARAMETER(Irp);
    UNREFERENCED_PARAMETER(From);
    if (!g_CamSyncInit) return;

    if (To != PowerDeviceD0) {
        KeWaitForSingleObject(&g_CamPowerLock, Executive, KernelMode, FALSE, NULL);
        cam_power_sm_mark_d3_begin(&g_CamPowerSm);
        KeReleaseMutex(&g_CamPowerLock, FALSE);

        for (int i = 0; i < 2; i++) {
            if (g_CamStream[i].streaming) {
                cam_stream_hw_stop(&g_CamStream[i]);
            }
        }
        KeFlushQueuedDpcs();

        KeWaitForSingleObject(&g_CamPowerLock, Executive, KernelMode, FALSE, NULL);
        cam_power_sm_on_d3(&g_CamPowerSm, &g_CamPowerOps, NULL);
        KeReleaseMutex(&g_CamPowerLock, FALSE);
    } else {
        KeWaitForSingleObject(&g_CamPowerLock, Executive, KernelMode, FALSE, NULL);
        cam_power_sm_on_d0(&g_CamPowerSm);
        KeReleaseMutex(&g_CamPowerLock, FALSE);
    }
}

static NTSTATUS CamDeviceStart(PKSDEVICE Device, PIRP Irp,
                               PCM_RESOURCE_LIST TranslatedResourceList,
                               PCM_RESOURCE_LIST UntranslatedResourceList)
{
    UNREFERENCED_PARAMETER(Device);
    UNREFERENCED_PARAMETER(Irp);
    UNREFERENCED_PARAMETER(UntranslatedResourceList);

    if (InterlockedCompareExchange(&g_CamSyncInit, 1, 0) == 0) {
        KeInitializeMutex(&g_CamPowerLock, 0U);
        RtlZeroMemory(g_CamStream, sizeof(g_CamStream));
        cam_power_sm_init(&g_CamPowerSm);
    }

    CamInitStreamMetadata();
    /* Preserve boot-time contiguous ping-pong DMA reservation without touching CAMSS hardware. */
    g_CamSharedDmaPreallocOk = cam_stream_prealloc_shared_dma();
    CamConnectCsidIrqs(TranslatedResourceList);

    KeWaitForSingleObject(&g_CamPowerLock, Executive, KernelMode, FALSE, NULL);
    cam_power_sm_on_start(&g_CamPowerSm);
    KeReleaseMutex(&g_CamPowerLock, FALSE);
    return STATUS_SUCCESS;
}

static const KSDEVICE_DISPATCH g_CamDeviceDispatch = {
    NULL,             /* Add */
    CamDeviceStart,   /* Start */
    NULL,             /* PostStart */
    NULL,             /* QueryStop */
    NULL,             /* CancelStop */
    CamDeviceStop,    /* Stop */
    NULL,             /* QueryRemove */
    NULL,             /* CancelRemove */
    CamDeviceStop,    /* Remove */
    NULL,             /* QueryCapabilities */
    CamDeviceStop,    /* SurpriseRemoval */
    NULL,             /* QueryPower */
    CamDeviceSetPower /* SetPower */
};

static const KSDEVICE_DESCRIPTOR g_CamDeviceDesc = {
    &g_CamDeviceDispatch,
    SIZEOF_ARRAY(g_CamFilterDescs),
    g_CamFilterDescs,
    KSDEVICE_DESCRIPTOR_VERSION,
    0
};

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath)
{
    KeInitializeMutex(&g_CamPowerLock, 0U);
    RtlZeroMemory(g_CamStream, sizeof(g_CamStream));
    cam_power_sm_init(&g_CamPowerSm);
    InterlockedExchange(&g_CamSyncInit, 1);
    return KsInitializeDriver(DriverObject, RegistryPath, &g_CamDeviceDesc);
}
