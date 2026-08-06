/**
 * @file runtime_config.c
 * @brief 运行时可调参数实现
 */

#include "app/runtime_config.h"
#include "app/config.h"
#include <stdio.h>
#include <string.h>

/* ================ 参数表 (名称 ↔ 字段映射) ================ */

typedef struct {
    const char *name;
    float *field;
    float  min_val;
    float  max_val;
} config_entry_t;

static runtime_config_t g_cfg;

/* 默认值初始化 */
static void init_defaults(runtime_config_t *cfg)
{
    cfg->battery_warn_v       = CFG_BATTERY_WARNING_V;
    cfg->battery_crit_v       = CFG_BATTERY_CRITICAL_V;
    cfg->max_tilt_emergency   = CFG_QUAD_MAX_TILT_EMERGENCY;
    cfg->no_signal_timeout_s  = CFG_NO_SIGNAL_TIMEOUT_SEC;

    cfg->takeoff_throttle     = CFG_TAKEOFF_THROTTLE;
    cfg->hover_throttle       = CFG_HOVER_THROTTLE;
    cfg->takeoff_ramp_rate    = CFG_TAKEOFF_RAMP_RATE;
    cfg->landing_descent_rate = CFG_LANDING_DESCENT_RATE;

    cfg->max_angle            = CFG_QUAD_MAX_ANGLE;
    cfg->max_roll_rate        = CFG_QUAD_MAX_ROLL_RATE;
    cfg->max_pitch_rate       = CFG_QUAD_MAX_PITCH_RATE;
    cfg->max_yaw_rate         = CFG_QUAD_MAX_YAW_RATE;

    cfg->mixer_throttle_min   = CFG_MIXER_THROTTLE_MIN;
    cfg->mixer_throttle_max   = CFG_MIXER_THROTTLE_MAX;

    cfg->watchdog_timeout_ms  = CFG_WATCHDOG_TIMEOUT_MS;

    cfg->imu_debug_hz         = CFG_IMU_DEBUG_HZ;
    cfg->remote_debug_hz      = CFG_REMOTE_DEBUG_HZ;
}

/* 参数表 — 按字母排序方便二分查找 */
static const config_entry_t entries[] = {
    { "battery_crit_v",       &g_cfg.battery_crit_v,       3.0f,  25.2f },
    { "battery_warn_v",       &g_cfg.battery_warn_v,       3.0f,  25.2f },
    { "hover_throttle",       &g_cfg.hover_throttle,       0.1f,  1.0f  },
    { "imu_debug_hz",         NULL, /* uint8 特殊处理 */    1,     100   },
    { "landing_descent_rate", &g_cfg.landing_descent_rate, 0.01f, 1.0f  },
    { "max_angle",            &g_cfg.max_angle,            5,     90    },
    { "max_pitch_rate",       NULL, /* uint16 特殊处理 */   50,    720   },
    { "max_roll_rate",        NULL, /* uint16 特殊处理 */   50,    720   },
    { "max_tilt_emergency",   &g_cfg.max_tilt_emergency,   20,    90    },
    { "max_yaw_rate",         NULL, /* uint16 特殊处理 */   30,    500   },
    { "mixer_throttle_max",   &g_cfg.mixer_throttle_max,   0.5f,  1.0f  },
    { "mixer_throttle_min",   &g_cfg.mixer_throttle_min,   0.0f,  0.3f  },
    { "no_signal_timeout_s",  &g_cfg.no_signal_timeout_s,  0.1f,  5.0f  },
    { "remote_debug_hz",      NULL, /* uint8 特殊处理 */    1,     50    },
    { "takeoff_ramp_rate",    &g_cfg.takeoff_ramp_rate,    0.05f, 2.0f  },
    { "takeoff_throttle",     &g_cfg.takeoff_throttle,     0.2f,  1.0f  },
    { "watchdog_timeout_ms",  NULL, /* uint16 特殊处理 */   100,   2000  },
};

#define ENTRY_COUNT (sizeof(entries) / sizeof(entries[0]))

static const char *param_names[ENTRY_COUNT];

/* ================ 公开接口 ================ */

runtime_config_t *runtime_config_get(void)
{
    ensure_init();
    return &g_cfg;
}

void runtime_config_reset(void)
{
    init_defaults(&g_cfg);
    g_initialized = true;
}

int runtime_config_get_by_name(const char *name, float *out_val)
{
    ensure_init();
    for (uint32_t i = 0; i < ENTRY_COUNT; i++) {
        if (strcmp(entries[i].name, name) == 0) {
            if (entries[i].field) {
                *out_val = *entries[i].field;
            } else if (strcmp(name, "imu_debug_hz") == 0) {
                *out_val = (float)g_cfg.imu_debug_hz;
            } else if (strcmp(name, "remote_debug_hz") == 0) {
                *out_val = (float)g_cfg.remote_debug_hz;
            } else if (strcmp(name, "max_roll_rate") == 0) {
                *out_val = (float)g_cfg.max_roll_rate;
            } else if (strcmp(name, "max_pitch_rate") == 0) {
                *out_val = (float)g_cfg.max_pitch_rate;
            } else if (strcmp(name, "max_yaw_rate") == 0) {
                *out_val = (float)g_cfg.max_yaw_rate;
            } else if (strcmp(name, "watchdog_timeout_ms") == 0) {
                *out_val = (float)g_cfg.watchdog_timeout_ms;
            }
            return 0;
        }
    }
    return -1;
}

int runtime_config_set_by_name(const char *name, float val)
{
    ensure_init();
    for (uint32_t i = 0; i < ENTRY_COUNT; i++) {
        if (strcmp(entries[i].name, name) == 0) {
            /* 范围检查 (用整数比较避免浮点精度问题) */
            if (val < entries[i].min_val || val > entries[i].max_val)
                return -2;

            if (entries[i].field) {
                *entries[i].field = val;
            } else if (strcmp(name, "imu_debug_hz") == 0) {
                g_cfg.imu_debug_hz = (uint8_t)val;
            } else if (strcmp(name, "remote_debug_hz") == 0) {
                g_cfg.remote_debug_hz = (uint8_t)val;
            } else if (strcmp(name, "max_roll_rate") == 0) {
                g_cfg.max_roll_rate = (uint16_t)val;
            } else if (strcmp(name, "max_pitch_rate") == 0) {
                g_cfg.max_pitch_rate = (uint16_t)val;
            } else if (strcmp(name, "max_yaw_rate") == 0) {
                g_cfg.max_yaw_rate = (uint16_t)val;
            } else if (strcmp(name, "watchdog_timeout_ms") == 0) {
                g_cfg.watchdog_timeout_ms = (uint16_t)val;
            }
            return 0;
        }
    }
    return -1;
}

void runtime_config_print(void)
{
    ensure_init();
    float v;

    printf("\r\n");
    printf("=== Runtime Config (volatile, resets on reboot) ===\r\n");
    printf("--- Safety ---\r\n");
    runtime_config_get_by_name("battery_warn_v", &v);
    printf("  battery_warn_v     = %.1f V\r\n", v);
    runtime_config_get_by_name("battery_crit_v", &v);
    printf("  battery_crit_v     = %.1f V\r\n", v);
    runtime_config_get_by_name("max_tilt_emergency", &v);
    printf("  max_tilt_emergency = %.0f deg\r\n", v);
    runtime_config_get_by_name("no_signal_timeout_s", &v);
    printf("  no_signal_timeout  = %.1f s\r\n", v);

    printf("--- Flight ---\r\n");
    runtime_config_get_by_name("takeoff_throttle", &v);
    printf("  takeoff_throttle   = %.2f\r\n", v);
    runtime_config_get_by_name("hover_throttle", &v);
    printf("  hover_throttle     = %.2f\r\n", v);
    runtime_config_get_by_name("takeoff_ramp_rate", &v);
    printf("  takeoff_ramp_rate  = %.2f /s\r\n", v);
    runtime_config_get_by_name("landing_descent_rate", &v);
    printf("  landing_desc_rate  = %.2f /s\r\n", v);

    printf("--- Limits ---\r\n");
    runtime_config_get_by_name("max_angle", &v);
    printf("  max_angle          = %.0f deg\r\n", v);
    runtime_config_get_by_name("max_roll_rate", &v);
    printf("  max_roll_rate      = %.0f dps\r\n", v);
    runtime_config_get_by_name("max_pitch_rate", &v);
    printf("  max_pitch_rate     = %.0f dps\r\n", v);
    runtime_config_get_by_name("max_yaw_rate", &v);
    printf("  max_yaw_rate       = %.0f dps\r\n", v);

    printf("--- Mixer ---\r\n");
    runtime_config_get_by_name("mixer_throttle_min", &v);
    printf("  mixer_throttle_min = %.2f\r\n", v);
    runtime_config_get_by_name("mixer_throttle_max", &v);
    printf("  mixer_throttle_max = %.2f\r\n", v);

    printf("--- Debug ---\r\n");
    runtime_config_get_by_name("imu_debug_hz", &v);
    printf("  imu_debug_hz       = %d\r\n", (int)v);
    runtime_config_get_by_name("remote_debug_hz", &v);
    printf("  remote_debug_hz    = %d\r\n", (int)v);
    runtime_config_get_by_name("watchdog_timeout_ms", &v);
    printf("  watchdog_timeout   = %d ms (startup)\r\n", (int)v);
}

const char **runtime_config_get_names(uint32_t *count)
{
    ensure_init();
    for (uint32_t i = 0; i < ENTRY_COUNT; i++)
        param_names[i] = entries[i].name;
    *count = ENTRY_COUNT;
    return param_names;
}

/* ================ 模块初始化 ================ */

static bool g_initialized = false;

static void ensure_init(void)
{
    if (!g_initialized) {
        init_defaults(&g_cfg);
        g_initialized = true;
    }
}
