/**
 * @file panic.h
 * @brief 致命错误处理 — 统一 panic 接口
 *
 * 在无法恢复的错误时调用, 打印错误信息 + LED 指示 + 永久卡住。
 * 不返回调用者。
 */

#ifndef PACER_PANIC_H
#define PACER_PANIC_H

#include <stdint.h>

/**
 * @brief 致命错误处理 (不返回)
 * @param msg  错误描述字符串, NULL 表示无描述
 *
 * 行为:
 *   1. 打印错误信息到调试串口
 *   2. LED 双闪 (故障指示)
 *   3. 进入无限循环, 保持 CPU 空闲 (WFI)
 */
void panic(const char *msg) __attribute__((noreturn));

#endif /* PACER_PANIC_H */
