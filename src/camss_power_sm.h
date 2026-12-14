/*
 * camss_power_sm.h - Thread-safe lazy CAMSS hardware bring-up state machine.
 *
 * Defers SM8550 Titan 780 CAMSS power/clocks/PLL/RPMh/sensor bring-up until the
 * first real AVStream capture request, while preserving boot-time contiguous DMA
 * preallocation and MMNOC hardware safety (never touching CAMCC/TLMM before first
 * bring-up, and never collapsing TITAN_TOP_GDSC/PLLs/shared RPMh rails on idle).
 *
 * All functions expect the caller to hold the device power mutex (g_CamPowerLock).
 */
#ifndef CAMSS_POWER_SM_H
#define CAMSS_POWER_SM_H

#include <stdint.h>

typedef enum _CAM_HW_STATE {
    CAM_HW_UNINITIALIZED = 0, /* PnP started, DMA prealloc done; zero CAMSS HW/RPMh touched */
    CAM_HW_ACTIVE        = 1, /* CAMSS brought up, MMIO mapped, sensors awake */
    CAM_HW_IDLE_BUS_SAFE = 2  /* CAMSS brought up previously; sensors RESET_N LOW & MCLK OFF */
} CAM_HW_STATE;

typedef struct _CAM_POWER_OPS {
    int  (*power_and_probe)(void *ctx); /* Full one-time CAMSS bring-up; returns non-zero on bus-ready */
    void (*wake_sensors)(void *ctx);    /* Bus-safe warm wake: MCLK2/4 ON + RESET_N HIGH */
    void (*power_down)(void *ctx);      /* Bus-safe idle: RESET_N LOW + MCLK2/4 OFF */
    int  (*map_mmio)(void *ctx);        /* Map CCI/CSIPHY/CSID/VFE MMIO; returns non-zero on success */
    void (*unmap_mmio)(void *ctx);      /* Unmap streaming MMIO */
} CAM_POWER_OPS;

typedef struct _CAM_POWER_SM {
    CAM_HW_STATE hw_state;
    uint32_t     active_streams;
    uint32_t     device_started;
    uint32_t     device_in_d3;
    uint32_t     mmio_mapped;
    uint32_t     bringup_attempts;
    uint32_t     bringup_successes;
} CAM_POWER_SM;

static inline void cam_power_sm_init(CAM_POWER_SM *sm) {
    if (!sm) return;
    sm->hw_state          = CAM_HW_UNINITIALIZED;
    sm->active_streams    = 0U;
    sm->device_started    = 0U;
    sm->device_in_d3      = 0U;
    sm->mmio_mapped       = 0U;
    sm->bringup_attempts  = 0U;
    sm->bringup_successes = 0U;
}

static inline void cam_power_sm_on_start(CAM_POWER_SM *sm) {
    if (!sm) return;
    sm->device_started = 1U;
    sm->device_in_d3   = 0U;
}

static inline void cam_power_sm_mark_d3_begin(CAM_POWER_SM *sm) {
    if (!sm) return;
    sm->device_in_d3 = 1U;
}

static inline void cam_power_sm_on_d3(CAM_POWER_SM *sm, const CAM_POWER_OPS *ops, void *ctx) {
    if (!sm) return;
    sm->device_in_d3 = 1U;
    /* Only touch sensor RESET_N / MCLK when CAMSS was actually brought up and is awake. */
    if (sm->hw_state == CAM_HW_ACTIVE) {
        if (ops && ops->power_down) {
            ops->power_down(ctx);
        }
        sm->hw_state = CAM_HW_IDLE_BUS_SAFE;
    }
}

static inline void cam_power_sm_on_d0(CAM_POWER_SM *sm) {
    if (!sm) return;
    sm->device_in_d3 = 0U;
}

static inline void cam_power_sm_mark_stopping(CAM_POWER_SM *sm) {
    if (!sm) return;
    sm->device_started = 0U;
}

static inline void cam_power_sm_on_stop(CAM_POWER_SM *sm, const CAM_POWER_OPS *ops, void *ctx) {
    if (!sm) return;
    sm->device_started = 0U;
    if (sm->hw_state == CAM_HW_ACTIVE) {
        if (ops && ops->power_down) {
            ops->power_down(ctx);
        }
        sm->hw_state = CAM_HW_IDLE_BUS_SAFE;
    }
    if (sm->mmio_mapped) {
        if (ops && ops->unmap_mmio) {
            ops->unmap_mmio(ctx);
        }
        sm->mmio_mapped = 0U;
    }
    sm->active_streams = 0U;
}

static inline int cam_power_sm_acquire(CAM_POWER_SM *sm, const CAM_POWER_OPS *ops, void *ctx) {
    if (!sm || !ops) return 0;
    if (!sm->device_started || sm->device_in_d3) {
        return 0;
    }

    if (sm->hw_state == CAM_HW_UNINITIALIZED) {
        sm->bringup_attempts++;
        if (!ops->power_and_probe || !ops->power_and_probe(ctx)) {
            return 0;
        }
        if (ops->map_mmio && !ops->map_mmio(ctx)) {
            /* Bus clocks came up, so park external sensors/MCLKs bus-safely before failing. */
            if (ops->power_down) {
                ops->power_down(ctx);
            }
            sm->hw_state = CAM_HW_IDLE_BUS_SAFE;
            return 0;
        }
        sm->mmio_mapped = 1U;
        sm->bringup_successes++;
        sm->hw_state = CAM_HW_ACTIVE;
    } else if (sm->hw_state == CAM_HW_IDLE_BUS_SAFE) {
        if (!sm->mmio_mapped && ops->map_mmio) {
            if (!ops->map_mmio(ctx)) {
                return 0;
            }
            sm->mmio_mapped = 1U;
        }
        if (ops->wake_sensors) {
            ops->wake_sensors(ctx);
        }
        sm->hw_state = CAM_HW_ACTIVE;
    }

    sm->active_streams++;
    return 1;
}

static inline void cam_power_sm_release(CAM_POWER_SM *sm, const CAM_POWER_OPS *ops, void *ctx) {
    if (!sm) return;
    if (sm->active_streams > 0U) {
        sm->active_streams--;
    }
    if (sm->active_streams == 0U && sm->hw_state == CAM_HW_ACTIVE) {
        if (ops && ops->power_down) {
            ops->power_down(ctx);
        }
        sm->hw_state = CAM_HW_IDLE_BUS_SAFE;
    }
}

#endif /* CAMSS_POWER_SM_H */
