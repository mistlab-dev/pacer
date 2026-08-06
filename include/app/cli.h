/**
 * @file cli.h
 * @brief 串口命令行接口 — PID 在线调参 + 状态查询
 */

#ifndef PACER_CLI_H
#define PACER_CLI_H

#include <stdint.h>

void cli_init(void);
void cli_rx_byte_cb(uint8_t b);
extern uint8_t cli_rx_byte;

/**
 * @brief 执行一行命令 (无线命令帧 / 其他通道复用)
 * @param line  以 \0 结尾的命令字符串, 可为 const
 * @note 输出走 printf (USART1 + 无线镜像回传)
 */
void cli_exec_command(const char *line);

#endif /* PACER_CLI_H */
