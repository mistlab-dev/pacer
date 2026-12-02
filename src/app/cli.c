/**
 * @file cli.c
 * @brief 串口命令行接口 — PID 在线调参 + 状态查询
 *
 * 通过 USART2 (PA2/PA3, 115200) 接收命令行。
 * 中断接收 + 行缓冲，不阻塞控制任务。
 */

#include "app/cli.h"
#include "app/app.h"
#include "app/config.h"
#include "app/runtime_config.h"
#include "ctrl/attitude.h"
#include "ctrl/pid.h"
#include "sensor/imu.h"
#include "filter/filter.h"
#include "motor/motor.h"
#include "hal/led.h"
#include "hal/battery.h"
#include "hal/hal_i2c.h"
#include "hal/hal_tim.h"
#include "hal/dwt.h"
#include "remote/remote.h"
#include "usart_printf.h"
#include "stm32h7xx_hal.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define CLI_BUF_SIZE  128
#define MAX_ARGS       16
static char    cli_buf[CLI_BUF_SIZE];
static uint8_t cli_idx = 0;
uint8_t        cli_rx_byte;

static void cli_prompt(void)
{
    printf("\r\npacer> ");
}

static pacer_pid_t *pid_for_axis(attitude_ctrl_t *ac, int axis, int type)
{
    if (!ac) return NULL;

    if (type == 0) {
        switch (axis) {
        case 0: return &ac->pid_roll_rate;
        case 1: return &ac->pid_pitch_rate;
        case 2: return &ac->pid_yaw_rate;
        default: return NULL;
        }
    }

    switch (axis) {
    case 0: return &ac->pid_roll_angle;
    case 1: return &ac->pid_pitch_angle;
    default: return NULL;
    }
}

static void cmd_help(void)
{
    printf(
        "\r\n"
        "PACER CLI Commands:\r\n"
        "  ? / help          Show this help\r\n"
        "  dump              Full system snapshot\r\n"
        "  status            Show flight status\r\n"
        "  pid               Show PID parameters\r\n"
        "  set <axis> <type> <param> <val>  Set PID\r\n"
        "    axis: roll|pitch|yaw\r\n"
        "    type: rate|angle\r\n"
        "    param: kp|ki|kd\r\n"
        "    e.g: set roll rate kp 0.45\r\n"
        "  reset             Restore default PID\r\n"
        "  scan              Scan I2C bus for devices\r\n"
        "  sysinfo           MCU / clock / uptime info\r\n"
        "  mem               Memory stats\r\n"
        "  flash             Flash usage (code/rodata/free)\r\n"
        "  task              FreeRTOS task list\r\n"
        "  motor <ch> <pwr>  Set motor power (ch: 0~3, -1=all)\r\n"
        "  motor stop        Stop all motors\r\n"
        "  motor arm         Arm ESCs\r\n"
        "  motor disarm      Disarm ESCs\r\n"
        "  imu               Live IMU + attitude data\r\n"
        "  imu bias          Show/zero/calib/set gyro bias\r\n"
        "    imu bias show      Display offsets\r\n"
        "    imu bias zero      Clear to zero\r\n"
        "    imu bias calib     Re-sample gyro\r\n"
        "    imu bias set <gx> <gy> <gz>  Manual offsets\r\n"
        "  log [level]       Show/set log level\r\n"
        "    level: off|error|warn|info|debug\r\n"
        "  mode [rate|angle]  Flight mode\r\n"
        "  config [cmd]      Runtime parameters\r\n"
        "    config show          Show all params\r\n"
        "    config get <param>   Get one param\r\n"
        "    config set <param> <val>  Set one\r\n"
        "    config list          List all params\r\n"
        "    config reset         Reset defaults\r\n"
        "  telem [on|off|hz]  Telemetry streaming\r\n"
        "    telem           Show status\r\n"
        "    telem on [hz]   Enable CSV stream (default 10)\r\n"
        "    telem off       Disable stream\r\n"
        "    telem hz <n>    Set stream rate\r\n"
        "  calib             Re-calibrate gyro\r\n"
        "  reboot            System reset\r\n"
    );
}

static void cmd_status(void)
{
    const attitude_t *att = app_get_attitude();
    remote_stats_t rcst;
    remote_cmd_t rc;
    remote_get_stats(&rcst);
    remote_get_cmd(&rc);

    printf(
        "\r\n"
        "=== PACER Status ===\r\n"
        "  State:   %s%s%s\r\n"
        "  Attitude: R=%.2f P=%.2f Y=%.2f\r\n"
        "  Remote:  %s T=%.2f R=%.2f P=%.2f Y=%.2f\r\n"
        "  RC stat: frames=%lu drops=%lu\r\n"
        "  Battery:  %.2fV (%s)\r\n"
        "  Uptime:   %lu ms\r\n",
        app_is_armed() ? "ARMED" : "DISARMED",
        app_is_flying() ? " FLYING" : "",
        app_is_emergency() ? " EMERGENCY" : "",
        att->roll, att->pitch, att->yaw,
        rcst.connected ? "LINK" : "LOST",
        rc.throttle, rc.roll, rc.pitch, rc.yaw,
        (unsigned long)rcst.frame_count,
        (unsigned long)rcst.drop_count,
        battery_get_voltage(),
        battery_get_status() == BATTERY_OK ? "OK" :
        battery_get_status() == BATTERY_WARNING ? "WARN" : "CRIT",
        (unsigned long)HAL_GetTick()
    );
}

static void cmd_pid_show(void)
{
    attitude_ctrl_t *ac = app_get_att_ctrl();
    if (!ac) {
        printf("\r\n[ERR] controller not ready\r\n");
        return;
    }

    static const char *axis_names[] = {"Roll", "Pitch", "Yaw"};
    static const char *type_names[] = {"Rate ", "Angle"};

    printf("\r\n=== PID Parameters ===\r\n");
    for (int axis = 0; axis < 3; axis++) {
        for (int type = 0; type < 2; type++) {
            pacer_pid_t *pid = pid_for_axis(ac, axis, type);
            if (!pid) continue;
            printf("  %s %s: Kp=%.4f Ki=%.4f Kd=%.4f I=%.4f\r\n",
                   axis_names[axis], type_names[type],
                   pid->kp, pid->ki, pid->kd, pid->integral);
        }
    }
}

static void cmd_set_pid(int argc, char **argv)
{
    if (argc < 5) {
        printf("\r\n[ERR] usage: set <axis> <type> <param> <val>\r\n");
        return;
    }

    int axis = -1;
    if (strcmp(argv[1], "roll") == 0)  axis = 0;
    else if (strcmp(argv[1], "pitch") == 0) axis = 1;
    else if (strcmp(argv[1], "yaw") == 0)   axis = 2;
    if (axis < 0) {
        printf("\r\n[ERR] unknown axis: %s\r\n", argv[1]);
        return;
    }

    int type = -1;
    if (strcmp(argv[2], "rate") == 0)   type = 0;
    else if (strcmp(argv[2], "angle") == 0) type = 1;
    if (type < 0) {
        printf("\r\n[ERR] unknown type: %s\r\n", argv[2]);
        return;
    }

    const char *param = argv[3];
    float value = strtof(argv[4], NULL);
    if (value < 0.0f || value > 100.0f) {
        printf("\r\n[ERR] value out of range: %s\r\n", argv[4]);
        return;
    }

    attitude_ctrl_t *ac = app_get_att_ctrl();
    pacer_pid_t *pid = pid_for_axis(ac, axis, type);
    if (!pid) {
        printf("\r\n[ERR] no PID for %s %s\r\n", argv[1], argv[2]);
        return;
    }

    taskENTER_CRITICAL();
    if (strcmp(param, "kp") == 0)      pid->kp = value;
    else if (strcmp(param, "ki") == 0) pid->ki = value;
    else if (strcmp(param, "kd") == 0) pid->kd = value;
    else {
        taskEXIT_CRITICAL();
        printf("\r\n[ERR] unknown param: %s\r\n", param);
        return;
    }
    taskEXIT_CRITICAL();

    printf("\r\n[OK] %s %s %s = %.4f\r\n", argv[1], argv[2], param, value);
}

static void cmd_reset_pid(void)
{
    attitude_ctrl_t *ac = app_get_att_ctrl();
    if (!ac) {
        printf("\r\n[ERR] controller not ready\r\n");
        return;
    }

    taskENTER_CRITICAL();
    attitude_init(ac);
    attitude_enable(ac, app_is_armed());
    taskEXIT_CRITICAL();
    printf("\r\n[OK] PID reset to defaults\r\n");
}

static void cmd_calib(void)
{
    printf("\r\n[CALIB] keep quad level, calibrating gyro (500 samples)...\r\n");
    imu_calibrate_gyro(500);
    printf("[CALIB] done\r\n");
}

static void cmd_reboot(void)
{
    printf("\r\n[REBOOT] system reset in 100ms...\r\n");
    HAL_Delay(100);
    NVIC_SystemReset();
}

/* ================ mode — 姿态模式切换 ================ */

static void cmd_mode(int argc, char **argv)
{
    attitude_ctrl_t *ac = app_get_att_ctrl();

    if (argc < 2) {
        printf("\r\n[MODE] current: %s\r\n",
               ac->mode == ATT_MODE_RATE ? "RATE" : "ANGLE");
        printf("  rate  = acro / 角速度模式 (默认)\r\n");
        printf("  angle = self-level / 自稳模式\r\n");
        return;
    }

    if (strcmp(argv[1], "rate") == 0) {
        attitude_set_mode(ac, ATT_MODE_RATE);
        printf("\r\n[MODE] set to RATE (acro)\r\n");
    } else if (strcmp(argv[1], "angle") == 0) {
        attitude_set_mode(ac, ATT_MODE_ANGLE);
        printf("\r\n[MODE] set to ANGLE (self-level)\r\n");
    } else {
        printf("\r\n[ERR] usage: mode [rate|angle]\r\n");
    }
}

/* ================ scan — I2C 总线扫描 ================ */

static void cmd_scan(void)
{
    I2C_HandleTypeDef *hi2c = &hi2c1;
    uint8_t found = 0;

    printf("\r\n--- I2C1 scan (PB6/PB7) ---\r\n");
    for (uint8_t addr = 1; addr < 127; addr++) {
        if (HAL_I2C_IsDeviceReady(hi2c, (addr << 1), 1, 50) == HAL_OK) {
            printf("  0x%02X", addr);
            /* 常见设备标注 */
            if (addr == 0x68) printf(" [ICM20948/MPU6050]");
            else if (addr == 0x69) printf(" [ICM20948 AD0=1]");
            else if (addr == 0x76) printf(" [BMP280/SPL06]");
            else if (addr == 0x77) printf(" [BMP280 alt]");
            else if (addr == 0x48) printf(" [INA219/AHT20]");
            printf("\r\n");
            found++;
        }
    }
    if (found == 0) printf("  (no devices found)\r\n");
    printf("--- %d device(s) ---\r\n", found);
}

/* ================ sysinfo — 系统信息 ================ */

static void cmd_sysinfo(void)
{
    /* H743 固定 2MB Flash (H743VI), 无需读寄存器 */
    uint32_t flash_kb = 2048;

    printf(
        "\r\n=== System Info ===\r\n"
        "  MCU:     %s\r\n"
        "  Core:    %lu MHz\r\n"
        "  APB1:    64 MHz\r\n"
        "  APB2:    64 MHz\r\n"
        "  Flash:   %lu KB\r\n"
        "  DTCM:    128 KB (0x20000000)\r\n"
        "  AXI RAM: 512 KB (0x24000000)\r\n"
        "  Uptime:  %lu ms\r\n"
        "  DWT:     CYCCNT=%lu\r\n",
        TARGET_MCU,
        (unsigned long)(SystemCoreClock / 1000000UL),
        (unsigned long)flash_kb,
        (unsigned long)HAL_GetTick(),
        (unsigned long)DWT->CYCCNT
    );
}

/* ================ mem — 内存信息 ================ */

/* linker symbols */
extern char _end, _sbss, _ebss, _sdata, _edata;

static void cmd_mem(void)
{
    extern char _heap_limit;
    uint32_t bss_size  = (uint32_t)(&_ebss - &_sbss);
    uint32_t data_size = (uint32_t)(&_edata - &_sdata);
    uint32_t heap_used = (uint32_t)(&_end - &_sdata);

    printf(
        "\r\n=== Memory ===\r\n"
        "  .data:   %lu B\r\n"
        "  .bss:    %lu B\r\n"
        "  heap:    %lu B used (limit %lu B)\r\n",
        (unsigned long)data_size,
        (unsigned long)bss_size,
        (unsigned long)heap_used,
        (unsigned long)((uint32_t)&_heap_limit - (uint32_t)&_end)
    );

#if (configTOTAL_HEAP_SIZE > 0)
    printf(
        "  FreeRTOS: total=%lu B, free=%lu B\r\n",
        (unsigned long)configTOTAL_HEAP_SIZE,
        (unsigned long)xPortGetFreeHeapSize()
    );
#endif
}

/* ================ flash — Flash 占用 ================ */

/* 链接脚本符号 (见 cmake/stm32h743vi_flash.ld) */
extern char _etext;      /* 代码段(.text)结束地址 (Flash) */
extern char _sidata;     /* .data 初始化数据镜像的 Load 地址 (Flash) */
extern char _sdata, _edata;

static void cmd_flash(void)
{
    /* Flash 各段占用 (均位于 Flash, 地址即偏移) */
    uint32_t code_size    = (uint32_t)&_etext - 0x08000000UL;  /* isr_vector+text */
    uint32_t rodata_start = (uint32_t)&_etext;                  /* .rodata 紧随 .text */
    uint32_t rodata_size  = (uint32_t)&_sidata - rodata_start;
    uint32_t data_img     = (uint32_t)&_edata - (uint32_t)&_sdata;  /* .data 镜像 */
    uint32_t flash_total  = 2048UL * 1024UL;   /* H743 = 2MB */

    /* 全部写入 Flash 的内容 = [0x08000000 .. _sidata + data_img) */
    uint32_t flash_used = ((uint32_t)&_sidata + data_img) - 0x08000000UL;
    uint32_t flash_free = (flash_total > flash_used) ? (flash_total - flash_used) : 0;

    printf(
        "\r\n=== Flash (2MB @ 0x08000000) ===\r\n"
        "  vec+text: %6lu B  (0x%08lX - 0x%08lX)\r\n"
        "  rodata:   %6lu B\r\n"
        "  .data img:%6lu B  (load mirror)\r\n"
        "  ------------------------\r\n"
        "  used:     %6lu B  (%lu.%02lu %%)\r\n"
        "  free:     %6lu B\r\n",
        (unsigned long)code_size,
        (unsigned long)0x08000000UL,
        (unsigned long)(0x08000000UL + code_size - 1),
        (unsigned long)rodata_size,
        (unsigned long)data_img,
        (unsigned long)flash_used,
        (unsigned long)((uint64_t)flash_used * 100 / flash_total),
        (unsigned long)(((uint64_t)flash_used * 10000 / flash_total) % 100),
        (unsigned long)flash_free
    );
}

/* ================ task — FreeRTOS 任务列表 ================ */

/* 用 vTaskList 输出 (需 configUSE_TRACE_FACILITY + STATS_FORMATTING=1).
 * 列: 名称 / 状态 / 优先级 / 最小剩余栈 / 任务号.
 * (已开 run time stats 时会多一列 CPU 时间, 见 FreeRTOS 输出格式)
 */
static void cmd_task(void)
{
    /* vTaskList 需要足够大的缓冲: 每任务 ~40 字符 */
    static char task_buf[512];

    printf("\r\n=== FreeRTOS Tasks (heap free %lu B) ===\r\n",
           (unsigned long)xPortGetFreeHeapSize());

    vTaskList(task_buf);
    printf("%s", task_buf);

    /* 单独输出高水位, vTaskList 只给最小剩余栈, 这里补绝对值 */
    printf("\r\n  (栈高水位 = vTaskList 的 Min Free 列, 单位 word)\r\n");
}

/* ================ motor — 电机测试 ================ */

static void cmd_motor(int argc, char **argv)
{
    if (argc < 2) {
        printf("\r\n[ERR] usage: motor <cmd> [args]\r\n"
               "  motor stop\r\n"
               "  motor arm / disarm\r\n"
               "  motor <ch> <pwr>   ch: 0~3 (-1=all)\r\n"
               "  motor test         auto-sequence test\r\n"
               "  motor calib        ESC endpoint calibration\r\n");
        return;
    }

    if (strcmp(argv[1], "stop") == 0) {
        motor_stop_all();
        printf("\r\n[OK] motors stopped\r\n");
        return;
    }
    if (strcmp(argv[1], "arm") == 0) {
        motor_arm();
        printf("\r\n[OK] ESCs armed\r\n");
        return;
    }
    if (strcmp(argv[1], "disarm") == 0) {
        motor_disarm();
        printf("\r\n[OK] ESCs disarmed\r\n");
        return;
    }

    /* --- motor calib — ESC 行程校准 ---
     * 标准 BLHeli/SimonK 校准流程:
     *   1. 输出最高脉宽 (2000us) 让 ESC 记录上限
     *   2. 断电重上电后输出最低 (1000us) 记录下限
     *
     * 固件侧能做的是: 设置 max 脉宽, 提示用户断电重上电,
     * 重上电后设置 min 脉宽完成。
     */
    if (strcmp(argv[1], "calib") == 0) {
        printf("\r\n=== ESC CALIBRATION ===\r\n");
        printf("STEP 1: Sending MAX pulse (2000us) to all ESCs...\r\n");
        motor_calibrate_start();
        printf("  ESCs now hearing MAX.   Remove power NOW.\r\n");
        printf("  Remove power NOW, then re-apply power.\r\n");
        printf("  Auto-finishing (min pulse) in 10s...\r\n\r\n");
        printf("  (If ESCs beep after repower, endpoints captured.)\r\n");

        /* 等待 10s 内用户重上电; 结束后发 min 完成校准 */
        for (int i = 10; i > 0; i--) {
            printf("  %d...\r\n", i);
            HAL_Delay(1000);
        }
        printf("Finishing calibration (min pulse)...\r\n");
        motor_calibrate_finish();
        printf("[CALIB] done. ESCs should have recorded endpoints.\r\n");
        return;
    }

    if (strcmp(argv[1], "test") == 0) {
        if (!motor_is_armed()) {
            printf("\r\n[WARN] arming ESCs first...\r\n");
            motor_arm();
        }
        printf("\r\n[MOTOR TEST] starting in 3s, keep props OFF!\r\n");
        for (int i = 3; i > 0; i--) {
            printf("  %d...\r\n", i);
            HAL_Delay(1000);
        }
        /* 逐个电机低速测试 */
        static const char *names[] = {"FL", "FR", "RL", "RR"};
        for (int ch = 0; ch < 4; ch++) {
            printf("  Testing motor %s (ch%d)...\r\n", names[ch], ch);
            motor_set_all(0.0f);
            motor_set(ch, 0.15f);
            HAL_Delay(1500);
            motor_set(ch, 0.0f);
            HAL_Delay(500);
        }
        /* 全电机同步测试 */
        printf("  All motors 30%%...\r\n");
        motor_set_all(0.30f);
        HAL_Delay(2000);
        motor_set_all(0.0f);
        printf("[MOTOR TEST] done\r\n");
        return;
    }

    if (argc < 3) {
        printf("\r\n[ERR] usage: motor <ch> <power 0~1>\r\n");
        return;
    }

    int ch = atoi(argv[1]);
    float pwr = strtof(argv[2], NULL);
    if (pwr < 0.0f) pwr = 0.0f;
    if (pwr > 1.0f) pwr = 1.0f;

    if (!motor_is_armed()) {
        printf("\r\n[WARN] ESCs not armed, run 'motor arm' first\r\n");
        return;
    }

    if (ch == -1) {
        motor_set_all(pwr);
        printf("\r\n[OK] all motors = %.2f\r\n", pwr);
    } else if (ch >= 0 && ch < 4) {
        motor_set(ch, pwr);
        printf("\r\n[OK] motor[%d] = %.2f\r\n", ch, pwr);
    } else {
        printf("\r\n[ERR] channel must be 0~3 or -1\r\n");
    }
}

/* ================ imu — 实时 IMU 数据 ================ */

static void cmd_imu(void)
{
    imu_sample_t s;
    attitude_t att;
    uint32_t t0 = DWT->CYCCNT;

    if (imu_read(&s) != 0) {
        printf("\r\n[ERR] IMU read failed\r\n");
        return;
    }
    att = filter_get_attitude();
    uint32_t dt_us = dwt_cyc_to_us_u32(DWT->CYCCNT - t0);

    printf(
        "\r\n=== IMU (%lu us) ===\r\n"
        "  accel: %+7.3f %+7.3f %+7.3f g\r\n"
        "  gyro:  %+8.3f %+8.3f %+8.3f dps\r\n"
        "  mag:   %+7.2f %+7.2f %+7.2f uT\r\n"
        "  temp:  %.1f C\r\n"
        "  att:   R=%+7.2f  P=%+7.2f  Y=%+7.2f deg\r\n",
        (unsigned long)dt_us,
        s.accel.x, s.accel.y, s.accel.z,
        s.gyro.x, s.gyro.y, s.gyro.z,
        s.mag.x, s.mag.y, s.mag.z,
        s.temperature,
        att.roll, att.pitch, att.yaw
    );
}

/* ================ imu bias — 零偏管理 ================ */

static void cmd_imu_bias(int argc, char **argv)
{
    vec3_t gb, ab;
    imu_get_gyro_bias(&gb);
    imu_get_accel_bias(&ab);

    if (argc < 2) {
        printf("\r\n[IMU BIAS]\r\n"
               "  gyro:  %+8.4f  %+8.4f  %+8.4f dps\r\n"
               "  accel: %+8.4f  %+8.4f  %+8.4f m/s^2\r\n"
               "  usage: imu bias show / zero / calib\r\n"
               "  imu bias set <gx> <gy> <gz>\r\n",
               gb.x, gb.y, gb.z, ab.x, ab.y, ab.z);
        return;
    }

    if (strcmp(argv[1], "show") == 0) {
        printf("\r\n[IMU BIAS] gyro=%.4f,%.4f,%.4f  accel=%.4f,%.4f,%.4f\r\n",
               gb.x, gb.y, gb.z, ab.x, ab.y, ab.z);
        return;
    }

    if (strcmp(argv[1], "zero") == 0) {
        vec3_t z = {0, 0, 0};
        imu_set_gyro_bias(&z);
        imu_set_accel_bias(&z);
        printf("\r\n[IMU BIAS] zeroed\r\n");
        return;
    }

    if (strcmp(argv[1], "calib") == 0) {
        printf("\r\n[CALIB] keep quad still, sampling gyro...\r\n");
        imu_calibrate_gyro(500);
        printf("\r\n[IMU BIAS] gyro calibrated (500 samples)\r\n");
        return;
    }

    if (strcmp(argv[1], "set") == 0 && argc >= 5) {
        vec3_t b;
        b.x = strtof(argv[2], NULL);
        b.y = strtof(argv[3], NULL);
        b.z = strtof(argv[4], NULL);
        imu_set_gyro_bias(&b);
        printf("\r\n[IMU BIAS] set gyro = %.4f,%.4f,%.4f\r\n", b.x, b.y, b.z);
        return;
    }

    printf("\r\n[ERR] usage: imu bias [show|zero|calib|set <gx> <gy> <gz>]\r\n");
}

/* ================ dump — 完整系统快照 ================ */

static void cmd_dump(void)
{
    const attitude_t *att = app_get_attitude();
    const imu_sample_t *imu = app_get_imu();
    const attitude_debug_t *dbg = attitude_get_debug(app_get_att_ctrl());
    remote_stats_t rcst;
    remote_cmd_t rc;
    remote_get_stats(&rcst);
    remote_get_cmd(&rc);

    printf(
        "\r\n"
        "================ SYSTEM DUMP ================\r\n"
        "--- State ---\r\n"
        "  mode=%s  arm=%d  fly=%d  emg=%d  land=%d\r\n"
        "  uptime=%lu ms\r\n\r\n"
        "--- IMU ---\r\n"
        "  accel: %+7.3f %+7.3f %+7.3f g\r\n"
        "  gyro:  %+8.3f %+8.3f %+8.3f dps\r\n"
        "  mag:   %+7.2f %+7.2f %+7.2f uT\r\n"
        "  temp:  %.1f C\r\n\r\n"
        "--- Attitude ---\r\n"
        "  roll=%+7.2f  pitch=%+7.2f  yaw=%+7.2f deg\r\n\r\n"
        "--- RC Input ---\r\n"
        "  link=%d  T=%+.2f  R=%+.2f  P=%+.2f  Y=%+.2f\r\n"
        "  frames=%lu  drops=%lu\r\n\r\n"
        "--- PID Debug ---\r\n"
        "  target: R=%+.2f P=%+.2f Y=%+.2f (deg or dps)\r\n"
        "  actual: R_rate=%+.2f P_rate=%+.2f Y_rate=%+.2f dps\r\n"
        "  PID out: R=%+.3f P=%+.3f Y=%+.3f\r\n\r\n"
        "--- Motors ---\r\n"
        "  FL=%04luus  FR=%04luus  RL=%04luus  RR=%04luus\r\n"
        "  armed=%d\r\n\r\n"
        "--- Battery ---\r\n"
        "  voltage=%.2fV  status=%s\r\n\r\n"
        "--- System ---\r\n"
        "  MCU=%s  MHz=%lu  DWT=%lu\r\n"
        "  FreeRTOS heap: %lu/%lu B\r\n"
        "  Log level: %s\r\n"
        "================ END DUMP ================\r\n",
        app_is_armed() ? (app_is_flying() ? "FLY" : "ARM") : "DIS",
        app_is_armed(), app_is_flying(), app_is_emergency(),
        app_is_landing(),
        (unsigned long)HAL_GetTick(),
        imu->accel.x, imu->accel.y, imu->accel.z,
        imu->gyro.x, imu->gyro.y, imu->gyro.z,
        imu->mag.x, imu->mag.y, imu->mag.z,
        imu->temperature,
        att->roll, att->pitch, att->yaw,
        rcst.connected, rc.throttle, rc.roll, rc.pitch, rc.yaw,
        (unsigned long)rcst.frame_count, (unsigned long)rcst.drop_count,
        dbg->roll_target, dbg->pitch_target, dbg->yaw_target,
        dbg->roll_rate, dbg->pitch_rate, dbg->yaw_rate,
        dbg->roll, dbg->pitch, dbg->yaw_target,
        (unsigned long)hal_tim_pwm_get_pulse(0),
        (unsigned long)hal_tim_pwm_get_pulse(1),
        (unsigned long)hal_tim_pwm_get_pulse(2),
        (unsigned long)hal_tim_pwm_get_pulse(3),
        motor_is_armed(),
        battery_get_voltage(),
        battery_get_status() == BATTERY_OK ? "OK" :
        battery_get_status() == BATTERY_WARNING ? "WARN" : "CRIT",
        TARGET_MCU,
        (unsigned long)(SystemCoreClock / 1000000UL),
        (unsigned long)DWT->CYCCNT,
        (unsigned long)xPortGetFreeHeapSize(),
        (unsigned long)configTOTAL_HEAP_SIZE,
        log_level_name(log_get_level())
    );
}

/* ================ log — 运行时日志等级 ================ */

static void cmd_log(int argc, char **argv)
{
    if (argc < 2) {
        printf("\r\n[LOG] current level: %s\r\n", log_level_name(log_get_level()));
        printf("  usage: log <level>  (off|error|warn|info|debug)\r\n");
        return;
    }

    int level = log_level_from_str(argv[1]);
    if (level < 0) {
        printf("\r\n[ERR] invalid level: %s (off|error|warn|info|debug)\r\n", argv[1]);
        return;
    }

    log_set_level((log_level_t)level);
    printf("\r\n[LOG] level set to %s\r\n", log_level_name((log_level_t)level));
}

/* ================ config — 运行时参数 ================ */

static void cmd_config(int argc, char **argv)
{
    if (argc < 2 || strcmp(argv[1], "show") == 0) {
        runtime_config_print();
        return;
    }

    if (strcmp(argv[1], "reset") == 0) {
        runtime_config_reset();
        printf("\r\n[CONFIG] reset to defaults\r\n");
        return;
    }

    if (strcmp(argv[1], "get") == 0) {
        if (argc < 3) {
            printf("\r\n[ERR] usage: config get <param>\r\n");
            return;
        }
        float v;
        if (runtime_config_get_by_name(argv[2], &v) != 0) {
            printf("\r\n[ERR] unknown param: %s\r\n", argv[2]);
            return;
        }
        printf("\r\n%s = %.4f\r\n", argv[2], v);
        return;
    }

    if (strcmp(argv[1], "set") == 0) {
        if (argc < 4) {
            printf("\r\n[ERR] usage: config set <param> <value>\r\n");
            return;
        }
        char *end;
        float val = strtof(argv[3], &end);
        if (*end != '\0') {
            printf("\r\n[ERR] invalid number: %s\r\n", argv[3]);
            return;
        }
        int rc = runtime_config_set_by_name(argv[2], val);
        if (rc == -1) {
            printf("\r\n[ERR] unknown param: %s\r\n", argv[2]);
        } else if (rc == -2) {
            printf("\r\n[ERR] value out of range for %s\r\n", argv[2]);
        } else {
            printf("\r\n[OK] %s = %.4f\r\n", argv[2], val);
        }
        return;
    }

    if (strcmp(argv[1], "list") == 0) {
        uint32_t count;
        const char **names = runtime_config_get_names(&count);
        printf("\r\nAvailable params:\r\n");
        for (uint32_t i = 0; i < count; i++)
            printf("  %s\r\n", names[i]);
        return;
    }

    printf("\r\n[ERR] usage: config [show|get|set|list|reset]\r\n");
}

/* ================ telem — 遥测流式输出 ================ */

static void cmd_telem(int argc, char **argv)
{
    if (argc < 2) {
        printf("\r\n[TELEM] %s @ %u Hz\r\n",
               app_telem_is_enabled() ? "ON" : "OFF",
               (unsigned)app_telem_get_hz());
        printf("  telem on [hz]   Enable CSV stream\r\n");
        printf("  telem off      Disable stream\r\n");
        printf("  telem hz <n>   Set rate (1~100)\r\n");
        return;
    }

    if (strcmp(argv[1], "on") == 0) {
        if (argc >= 3) {
            int hz = atoi(argv[2]);
            if (hz >= 1 && hz <= 100) app_telem_set_hz((uint8_t)hz);
        }
        app_telem_set_enabled(true);
        printf("\r\n[TELEM] ON\r\n");
        return;
    }

    if (strcmp(argv[1], "off") == 0) {
        app_telem_set_enabled(false);
        printf("\r\n[TELEM] OFF\r\n");
        return;
    }

    if (strcmp(argv[1], "hz") == 0 && argc >= 3) {
        int hz = atoi(argv[2]);
        if (hz < 1 || hz > 100) {
            printf("\r\n[ERR] hz must be 1~100\r\n");
            return;
        }
        app_telem_set_hz((uint8_t)hz);
        printf("\r\n[OK] telem rate = %d Hz\r\n", hz);
        return;
    }

    printf("\r\n[ERR] usage: telem [on|off|hz <n>]\r\n");
}

/* ================ cmd dispatch ================ */

static void cli_process_line(char *line)
{
    char *argv[MAX_ARGS];
    int argc = 0;

    char *tok = strtok(line, " \t\r\n");
    while (tok && argc < MAX_ARGS) {
        argv[argc++] = tok;
        tok = strtok(NULL, " \t\r\n");
    }

    if (argc == 0) {
        cli_prompt();
        return;
    }

    if (strcmp(argv[0], "?") == 0 || strcmp(argv[0], "help") == 0) {
        cmd_help();
    } else if (strcmp(argv[0], "dump") == 0) {
        cmd_dump();
    } else if (strcmp(argv[0], "status") == 0) {
        cmd_status();
    } else if (strcmp(argv[0], "pid") == 0) {
        cmd_pid_show();
    } else if (strcmp(argv[0], "set") == 0) {
        cmd_set_pid(argc, argv);
    } else if (strcmp(argv[0], "reset") == 0) {
        cmd_reset_pid();
    } else if (strcmp(argv[0], "scan") == 0) {
        cmd_scan();
    } else if (strcmp(argv[0], "sysinfo") == 0) {
        cmd_sysinfo();
    } else if (strcmp(argv[0], "mem") == 0) {
        cmd_mem();
    } else if (strcmp(argv[0], "flash") == 0) {
        cmd_flash();
    } else if (strcmp(argv[0], "task") == 0) {
        cmd_task();
    } else if (strcmp(argv[0], "motor") == 0) {
        cmd_motor(argc, argv);
    } else if (strcmp(argv[0], "imu") == 0) {
        if (argc >= 2 && strcmp(argv[1], "bias") == 0) {
            cmd_imu_bias(argc, argv);
        } else {
            cmd_imu();
        }
    } else if (strcmp(argv[0], "log") == 0) {
        cmd_log(argc, argv);
    } else if (strcmp(argv[0], "mode") == 0) {
        cmd_mode(argc, argv);
    } else if (strcmp(argv[0], "config") == 0) {
        cmd_config(argc, argv);
    } else if (strcmp(argv[0], "telem") == 0) {
        cmd_telem(argc, argv);
    } else if (strcmp(argv[0], "calib") == 0) {
        cmd_calib();
    } else if (strcmp(argv[0], "reboot") == 0) {
        cmd_reboot();
    } else {
        printf("\r\n[ERR] unknown command: %s (type 'help')\r\n", argv[0]);
    }

    cli_prompt();
}

/* ---------- 公开命令执行入口 (供无线命令帧调用) ---------- */

void cli_exec_command(const char *line)
{
    if (!line) return;

    char saved[CLI_BUF_SIZE];
    strncpy(saved, line, CLI_BUF_SIZE - 1);
    saved[CLI_BUF_SIZE - 1] = '\0';

    /* 复用静态解析+执行 (输出走 printf) */
    cli_process_line(saved);
}

void cli_rx_byte_cb(uint8_t b)
{
    if (b == '\r' || b == '\n') {
        if (cli_idx > 0) {
            cli_buf[cli_idx] = '\0';
            cli_process_line(cli_buf);
            cli_idx = 0;
        } else {
            cli_prompt();
        }
        return;
    }

    if (b == 0x7F || b == '\b') {
        if (cli_idx > 0) cli_idx--;
        printf("\b \b");
        return;
    }

    if (cli_idx < CLI_BUF_SIZE - 1) {
        cli_buf[cli_idx++] = (char)b;
        HAL_UART_Transmit(get_debug_uart(), &b, 1, 10);
    }
}

void cli_init(void)
{
    cli_idx = 0;
    printf("\r\n=== PACER CLI ready (type 'help') ===\r\n");
    cli_prompt();

    usart_debug_nvic_enable();
    HAL_UART_Receive_IT(get_debug_uart(), &cli_rx_byte, 1);
}
