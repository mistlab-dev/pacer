package main

import (
	"bytes"
	"testing"
)

func TestEncodeCmdFrame(t *testing.T) {
	frame, err := EncodeCmdFrame("task")
	if err != nil {
		t.Fatalf("encode: %v", err)
	}
	// 期望: AA 5A 04 't' 'a' 's' 'k' <xor>
	want := []byte{0xAA, 0x5A, 0x04, 't', 'a', 's', 'k'}
	var crc byte
	for _, b := range want {
		crc ^= b
	}
	want = append(want, crc)

	if !bytes.Equal(frame, want) {
		t.Errorf("frame = % x, want % x", frame, want)
	}
}

func TestEncodeCmdFrameEmpty(t *testing.T) {
	if _, err := EncodeCmdFrame(""); err == nil {
		t.Errorf("empty cmd should error")
	}
}

func TestEncodeCmdFrameTooLong(t *testing.T) {
	long := make([]byte, cmdFrameMax+1)
	for i := range long {
		long[i] = 'x'
	}
	if _, err := EncodeCmdFrame(string(long)); err == nil {
		t.Errorf("oversized cmd should error")
	}
}

// 验证命令帧能被 STM32 侧的解析逻辑还原 (纯 C 模拟)
func TestCmdFrameParsable(t *testing.T) {
	frame, err := EncodeCmdFrame("pid")
	if err != nil {
		t.Fatal(err)
	}
	// 模拟 STM32 g_cmd 状态机: 检查帧头 + 长度 + XOR
	if frame[0] != 0xAA || frame[1] != 0x5A {
		t.Errorf("bad header % x", frame[:2])
	}
	n := int(frame[2])
	if n != 3 {
		t.Errorf("len = %d, want 3", n)
	}
	cmd := string(frame[3 : 3+n])
	if cmd != "pid" {
		t.Errorf("cmd = %q, want pid", cmd)
	}
	var crc byte
	for i := 0; i < 3+n; i++ {
		crc ^= frame[i]
	}
	if crc != frame[3+n] {
		t.Errorf("crc mismatch")
	}
}
