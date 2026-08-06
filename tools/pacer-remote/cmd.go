// cmd.go — 无线命令帧 (电脑 → 飞控调试命令)
//
// 协议 (与 STM32 remote.c 一致):
//   [0]=0xAA [1]=0x5A [2]=命令文本长度N [3..3+N]=命令文本 [末位]=XOR(前 3+N)
//
// 用法:
//   pacer-remote -port /dev/ttyUSB0 -cmd "task"          # 发一条命令
//   pacer-remote -port /dev/ttyUSB0 -cmd "pid" -telem   # 发命令 + 看回传

package main

import (
	"fmt"
)

const (
	cmdFrameHdr2 = 0x5A
	cmdFrameMax  = 64
)

// EncodeCmdFrame 编码命令帧
func EncodeCmdFrame(command string) ([]byte, error) {
	if len(command) == 0 {
		return nil, fmt.Errorf("empty command")
	}
	if len(command) > cmdFrameMax {
		return nil, fmt.Errorf("command too long: %d > %d", len(command), cmdFrameMax)
	}

	// 总长 = 3 + N (len byte at [2]) + 1 XOR = 4 + N
	total := 4 + len(command)
	frame := make([]byte, total)
	frame[0] = 0xAA
	frame[1] = cmdFrameHdr2
	frame[2] = byte(len(command))
	copy(frame[3:3+len(command)], command)

	var crc byte
	for i := 0; i < 3+len(command); i++ {
		crc ^= frame[i]
	}
	frame[total-1] = crc
	return frame, nil
}

// SendCmdFrame 发送一条调试命令帧
func (rc *RemoteController) SendCmdFrame(command string) error {
	frame, err := EncodeCmdFrame(command)
	if err != nil {
		return err
	}
	n, err := rc.port.Write(frame)
	if err != nil {
		return fmt.Errorf("write cmd frame: %w", err)
	}
	if n != len(frame) {
		return fmt.Errorf("write cmd frame incomplete: %d/%d", n, len(frame))
	}
	return nil
}
