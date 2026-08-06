/**
 * @file runtime_config.h
 * @brief 运行时可调参数 — 替代部分编译时常量
 *
 * 原则:
 *   - 安全相关的参数优先
 *   - 不影响时序敏感的控制环频率
 *   - 断电不保存，重启恢复默认
 */

#ifndef PACER_RUNTIME_CONFIG_H
#define PACER_RUNTIME_CONFIG_H

#include <stdint.h>

typedef struct {
    /* 安全阈值 */
    float battery_warn_v;        /* 低压警告 (V) */
    float battery_crit_v;        /* 严重低压 (V) */
    float max_tilt_emergency;    /* 急停倾角 (度) */
    float no_signal_timeout_s;   /* 无信号超时 (s) */

    /* 飞行阶段 */
    float takeoff_throttle;      /* 起飞油门 */
    float hover_throttle;        /* 悬停油门 */
    float takeoff_ramp_rate;     /* 油门爬升率 (/s) */
    float landing_descent_rate;  /* 降落下降率 (/s) */

    /* 运动限制 */
    float max_angle;             /* 最大倾斜角 (度) */
    uint16_t max_roll_rate;      /* 最大 roll 角速度 (度/s) */
    uint16_t max_pitch_rate;     /* 最大 pitch 角速度 (度/s) */
    uint16_t max_yaw_rate;       /* 最大 yaw 角速度 (度/s) */

    /* 混控 */
    float mixer_throttle_min;    /* 最低油门 */
    float mixer_throttle_max;    /* 最高油门 */

    /* 看门狗 */
    uint16_t watchdog_timeout_ms;  /* IWDG 超时 (ms), 启动时生效 */

    /* 调试 (PLAIN_DEBUG 模式) */
    uint8_t imu_debug_hz;        /* IMU 调试输出频率 */
    uint8_t remote_debug_hz;     /* 遥控调试输出频率 */
} runtime_config_t;

/**
 * @brief 获取全局运行时配置 (可直接修改字段)
 */
runtime_config_t *runtime_config_get(void);

/**
 * @brief 恢复默认值
 */
void runtime_config_reset(void);

/**
 * @brief 按名称获取参数值
 * @return 0=成功, -1=未知参数
 */
int runtime_config_get_by_name(const char *name, float *out_val);

/**
 * @brief 按名称设置参数值
 * @return 0=成功, -1=未知参数, -2=值超出范围
 */
int runtime_config_set_by_name(const char *name, float val);

/**
 * @brief 打印所有运行时参数
 */
void runtime_config_print(void);

/**
 * @brief 参数名称列表 (供 tab 补全/帮助)
 */
const char **runtime_config_get_names(uint32_t *count);

#endif /* PACER_RUNTIME_CONFIG_H */
