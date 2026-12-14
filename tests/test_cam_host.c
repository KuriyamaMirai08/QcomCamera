#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if defined(__linux__) || defined(__APPLE__)
#include <pthread.h>
#define CAM_HOST_HAS_PTHREAD 1
#else
#define CAM_HOST_HAS_PTHREAD 0
#endif
#include "../src/camss_core.h"
#include "../src/camss_power_sm.h"

typedef struct _MOCK_CAM_HW {
    int probe_calls;
    int wake_calls;
    int power_down_calls;
    int map_calls;
    int unmap_calls;
    int fail_next_probe;
    int fail_next_map;
} MOCK_CAM_HW;

static int mock_power_and_probe(void *ctx)
{
    MOCK_CAM_HW *hw = (MOCK_CAM_HW *)ctx;
    hw->probe_calls++;
    if (hw->fail_next_probe) {
        hw->fail_next_probe = 0;
        return 0;
    }
    return 1;
}

static void mock_wake_sensors(void *ctx)
{
    MOCK_CAM_HW *hw = (MOCK_CAM_HW *)ctx;
    hw->wake_calls++;
}

static void mock_power_down(void *ctx)
{
    MOCK_CAM_HW *hw = (MOCK_CAM_HW *)ctx;
    hw->power_down_calls++;
}

static int mock_map_mmio(void *ctx)
{
    MOCK_CAM_HW *hw = (MOCK_CAM_HW *)ctx;
    hw->map_calls++;
    if (hw->fail_next_map) {
        hw->fail_next_map = 0;
        return 0;
    }
    return 1;
}

static void mock_unmap_mmio(void *ctx)
{
    MOCK_CAM_HW *hw = (MOCK_CAM_HW *)ctx;
    hw->unmap_calls++;
}

static const CAM_POWER_OPS g_MockOps = {
    mock_power_and_probe,
    mock_wake_sensors,
    mock_power_down,
    mock_map_mmio,
    mock_unmap_mmio
};

static void test_lazy_power_sm_cold_boot_and_d3_unused(void)
{
    CAM_POWER_SM sm;
    MOCK_CAM_HW hw;
    memset(&hw, 0, sizeof(hw));
    cam_power_sm_init(&sm);
    cam_power_sm_on_start(&sm);

    /* Cold boot with camera never opened -> zero hardware touches */
    assert(sm.hw_state == CAM_HW_UNINITIALIZED);
    assert(hw.probe_calls == 0 && hw.wake_calls == 0 && hw.power_down_calls == 0);

    /* Modern Standby D3 -> D0 cycles before first camera use must NOT touch CAMCC/TLMM */
    for (int i = 0; i < 5; i++) {
        cam_power_sm_mark_d3_begin(&sm);
        assert(cam_power_sm_acquire(&sm, &g_MockOps, &hw) == 0);
        cam_power_sm_on_d3(&sm, &g_MockOps, &hw);
        assert(sm.hw_state == CAM_HW_UNINITIALIZED);
        cam_power_sm_on_d0(&sm);
    }
    assert(hw.probe_calls == 0 && hw.power_down_calls == 0 && hw.map_calls == 0);

    /* Stop/Remove before camera was ever used -> zero power_down / unmap */
    cam_power_sm_on_stop(&sm, &g_MockOps, &hw);
    assert(hw.probe_calls == 0 && hw.power_down_calls == 0 && hw.unmap_calls == 0);
}

static void test_lazy_power_sm_cycles_and_failure_recovery(void)
{
    CAM_POWER_SM sm;
    MOCK_CAM_HW hw;
    memset(&hw, 0, sizeof(hw));
    cam_power_sm_init(&sm);
    cam_power_sm_on_start(&sm);

    /* 1. First probe failure leaves state UNINITIALIZED so retry succeeds cleanly */
    hw.fail_next_probe = 1;
    assert(cam_power_sm_acquire(&sm, &g_MockOps, &hw) == 0);
    assert(sm.hw_state == CAM_HW_UNINITIALIZED);
    assert(sm.active_streams == 0U);
    assert(hw.probe_calls == 1 && hw.map_calls == 0 && hw.power_down_calls == 0);

    /* 2. Map MMIO failure parks sensors bus-safely in IDLE_BUS_SAFE without leaking active_streams */
    hw.fail_next_map = 1;
    assert(cam_power_sm_acquire(&sm, &g_MockOps, &hw) == 0);
    assert(sm.hw_state == CAM_HW_IDLE_BUS_SAFE);
    assert(sm.mmio_mapped == 0U);
    assert(hw.probe_calls == 2 && hw.map_calls == 1 && hw.power_down_calls == 1);

    /* 3. Next acquire maps MMIO & wakes sensors without re-probing CAMSS */
    assert(cam_power_sm_acquire(&sm, &g_MockOps, &hw) == 1);
    assert(sm.hw_state == CAM_HW_ACTIVE && sm.mmio_mapped == 1U && sm.active_streams == 1U);
    assert(hw.probe_calls == 2 && hw.map_calls == 2 && hw.wake_calls == 1);

    /* 4. Concurrent second stream (Rear + Front) reuses active HW without extra probe/wake */
    assert(cam_power_sm_acquire(&sm, &g_MockOps, &hw) == 1);
    assert(sm.active_streams == 2U);
    assert(hw.probe_calls == 2 && hw.wake_calls == 1);

    /* Closing first stream keeps second stream active */
    cam_power_sm_release(&sm, &g_MockOps, &hw);
    assert(sm.active_streams == 1U && sm.hw_state == CAM_HW_ACTIVE);
    assert(hw.power_down_calls == 1);

    /* Closing last stream enters bus-safe idle */
    cam_power_sm_release(&sm, &g_MockOps, &hw);
    assert(sm.active_streams == 0U && sm.hw_state == CAM_HW_IDLE_BUS_SAFE);
    assert(hw.power_down_calls == 2);

    /* 5. 20x Rear + 20x Front open/close cycles never re-run full boot probe */
    for (int i = 0; i < 40; i++) {
        assert(cam_power_sm_acquire(&sm, &g_MockOps, &hw) == 1);
        assert(sm.hw_state == CAM_HW_ACTIVE && sm.active_streams == 1U);
        cam_power_sm_release(&sm, &g_MockOps, &hw);
        assert(sm.hw_state == CAM_HW_IDLE_BUS_SAFE && sm.active_streams == 0U);
    }
    assert(hw.probe_calls == 2);
    assert(hw.wake_calls == 41);
    assert(hw.power_down_calls == 42);

    /* 6. D3 during active stream -> D0 -> new stream starts before old pin closes */
    assert(cam_power_sm_acquire(&sm, &g_MockOps, &hw) == 1); /* Pin A */
    cam_power_sm_on_d3(&sm, &g_MockOps, &hw);
    assert(sm.hw_state == CAM_HW_IDLE_BUS_SAFE && sm.active_streams == 1U);
    assert(cam_power_sm_acquire(&sm, &g_MockOps, &hw) == 0); /* Blocked while in D3 */
    cam_power_sm_on_d0(&sm);
    assert(cam_power_sm_acquire(&sm, &g_MockOps, &hw) == 1); /* Pin B wakes HW */
    assert(sm.hw_state == CAM_HW_ACTIVE && sm.active_streams == 2U);
    cam_power_sm_release(&sm, &g_MockOps, &hw); /* Old Pin A closes -> Pin B stays ACTIVE */
    assert(sm.hw_state == CAM_HW_ACTIVE && sm.active_streams == 1U);
    cam_power_sm_release(&sm, &g_MockOps, &hw); /* Pin B closes -> IDLE_BUS_SAFE */
    assert(sm.hw_state == CAM_HW_IDLE_BUS_SAFE && sm.active_streams == 0U);

    /* 7. PnP Stop -> Restart cycle unmaps MMIO and re-maps on next capture */
    cam_power_sm_on_stop(&sm, &g_MockOps, &hw);
    assert(sm.mmio_mapped == 0U && hw.unmap_calls == 1);
    assert(cam_power_sm_acquire(&sm, &g_MockOps, &hw) == 0); /* Blocked while stopped */
    cam_power_sm_on_start(&sm);
    assert(cam_power_sm_acquire(&sm, &g_MockOps, &hw) == 1);
    assert(sm.mmio_mapped == 1U && hw.map_calls == 3 && hw.probe_calls == 2);
    cam_power_sm_release(&sm, &g_MockOps, &hw);
    cam_power_sm_on_stop(&sm, &g_MockOps, &hw);
    assert(hw.unmap_calls == 2);
}

#if CAM_HOST_HAS_PTHREAD
typedef struct _CONCURRENT_CTX {
    pthread_mutex_t mu;
    CAM_POWER_SM    sm;
    MOCK_CAM_HW     hw;
} CONCURRENT_CTX;

static void *concurrent_worker(void *arg)
{
    CONCURRENT_CTX *c = (CONCURRENT_CTX *)arg;
    for (int i = 0; i < 200; i++) {
        pthread_mutex_lock(&c->mu);
        int ok = cam_power_sm_acquire(&c->sm, &g_MockOps, &c->hw);
        assert(ok == 1);
        assert(c->sm.hw_state == CAM_HW_ACTIVE);
        assert(c->sm.active_streams >= 1U);
        pthread_mutex_unlock(&c->mu);

        pthread_mutex_lock(&c->mu);
        cam_power_sm_release(&c->sm, &g_MockOps, &c->hw);
        pthread_mutex_unlock(&c->mu);
    }
    return NULL;
}

static void test_lazy_power_sm_concurrent_init(void)
{
    CONCURRENT_CTX c;
    memset(&c, 0, sizeof(c));
    pthread_mutex_init(&c.mu, NULL);
    cam_power_sm_init(&c.sm);
    cam_power_sm_on_start(&c.sm);

    pthread_t th[4];
    for (int i = 0; i < 4; i++) {
        assert(pthread_create(&th[i], NULL, concurrent_worker, &c) == 0);
    }
    for (int i = 0; i < 4; i++) {
        assert(pthread_join(th[i], NULL) == 0);
    }

    /* Across 4 concurrent threads x 200 cycles, full CAMSS bring-up executes EXACTLY once! */
    assert(c.hw.probe_calls == 1);
    assert(c.hw.map_calls == 1);
    assert(c.sm.bringup_successes == 1U);
    assert(c.sm.active_streams == 0U);
    assert(c.sm.hw_state == CAM_HW_IDLE_BUS_SAFE);
    pthread_mutex_destroy(&c.mu);
}
#endif

int main(void)
{
    /* 1. Verify exact sheng DT sensor descriptors */
    const SHENG_CAM_DESC *rear = camss_get_sensor_desc(SHENG_CAM_REAR_MAIN);
    const SHENG_CAM_DESC *front = camss_get_sensor_desc(SHENG_CAM_FRONT);
    const SHENG_CAM_DESC *depth = camss_get_sensor_desc(SHENG_CAM_REAR_DEPTH);
    assert(rear && rear->cci_idx == 0 && rear->cci_master == 1 && rear->i2c_addr7 == 0x10U && rear->reset_gpio == 118U);
    assert(front && front->cci_idx == 1 && front->cci_master == 1 && front->i2c_addr7 == 0x10U && front->reset_gpio == 120U);
    assert(depth && depth->cci_idx == 1 && depth->cci_master == 0 && depth->i2c_addr7 == 0x3CU && depth->reset_gpio == 117U);
    assert(camss_get_sensor_desc(SHENG_CAM_COUNT) == NULL);

    /* 2. Verify mainline CCI v2 command queue encoding for S5KJN1 / OV32D40 / OV02B1B */
    CCI_CMD_BUF q;
    assert(camss_cci_build_reg_read_seq(&q, rear->i2c_addr7, 0x0000U, 2U, 2U) == 0);
    assert(q.count == 4U);
    assert((q.words[0] & 0xFU) == CCI_CMD_SET_PARAM && ((q.words[0] >> 4) & 0x7FU) == 0x10U);
    assert((q.words[1] & 0xFFU) == (CCI_CMD_I2C_WRITE | (2U << 4)));
    assert((q.words[2] & 0xFU) == CCI_CMD_I2C_READ && ((q.words[2] >> 4) & 0xFFFFU) == 2U);
    assert((q.words[3] & 0xFU) == CCI_CMD_REPORT);

    assert(camss_cci_build_reg_read_seq(&q, front->i2c_addr7, 0x300AU, 2U, 3U) == 0);
    assert(((q.words[1] >> 8) & 0xFFU) == 0x30U && ((q.words[1] >> 16) & 0xFFU) == 0x0AU);
    assert(((q.words[2] >> 4) & 0xFFFFU) == 3U);

    assert(camss_cci_build_reg_read_seq(&q, depth->i2c_addr7, 0x02U, 1U, 2U) == 0);
    assert(((q.words[0] >> 4) & 0x7FU) == 0x3CU);
    assert(((q.words[1] >> 8) & 0xFFU) == 0x02U);

    /* 3. Verify sensor chip ID validation (positive & negative cases) */
    uint8_t s5k_id[2] = { 0x38, 0xE1 };
    uint8_t ov32_id[3] = { 0x56, 0x32, 0x44 };
    uint8_t ov02_id[2] = { 0x00, 0x2B };
    uint8_t bad_id[2] = { 0xFF, 0xFF };
    assert(camss_validate_chip_id(SHENG_CAM_REAR_MAIN,  s5k_id,  2) == 0);
    assert(camss_validate_chip_id(SHENG_CAM_FRONT,      ov32_id, 3) == 0);
    assert(camss_validate_chip_id(SHENG_CAM_REAR_DEPTH, ov02_id, 2) == 0);
    assert(camss_validate_chip_id(SHENG_CAM_REAR_MAIN,  bad_id,  2) < 0);

    /* 4. Verify NV12 buffer size & ASan-checked frame fill */
    size_t sz = camss_nv12_frame_bytes(1280U, 720U);
    assert(sz == 1280U * 720U * 3U / 2U);
    assert(camss_nv12_frame_bytes(1281U, 720U) == 0U);
    uint8_t *fb = (uint8_t *)malloc(sz);
    assert(fb != NULL);
    camss_fill_nv12_colorbar(fb, 1280U, 720U, 7U, 0U);
    camss_fill_nv12_colorbar(fb, 1280U, 720U, 8U, 1U);
    free(fb);

    /* 5. Verify lazy CAMSS bring-up state machine (cold boot, D3/D0, retries, 40 cycles, concurrency) */
    test_lazy_power_sm_cold_boot_and_d3_unused();
    test_lazy_power_sm_cycles_and_failure_recovery();
#if CAM_HOST_HAS_PTHREAD
    test_lazy_power_sm_concurrent_init();
#endif

    printf("PASS: SM8550 CAMSS CCI/ID/NV12 and lazy bring-up state-machine ASan+UBSan+pthread tests\n");
    return 0;
}
