package main

import (
	"encoding/binary"
	"math"
	"testing"
)

// 复刻 telemetry.c 的 encode (C 侧) — 验证 Go 端 parse 一致
func encodeTelemetryC(roll, pitch, yaw float32, volt float32, thr float32, armed, flying, emg, imuOK bool) []byte {
	f := make([]byte, 20)
	f[0], f[1] = 0xAA, 0xA5
	var st byte
	if armed {
		st |= 1
	}
	if flying {
		st |= 2
	}
	if emg {
		st |= 4
	}
	if imuOK {
		st |= 8
	}
	f[2] = st
	binary.LittleEndian.PutUint32(f[3:7], math.Float32bits(roll))
	binary.LittleEndian.PutUint32(f[7:11], math.Float32bits(pitch))
	binary.LittleEndian.PutUint32(f[11:15], math.Float32bits(yaw))
	mv := uint16(volt * 100)
	f[15], f[16] = byte(mv&0xFF), byte(mv>>8)
	f[17] = byte(thr*255 + 0.5)
	f[18] = 0
	var crc byte
	for i := 0; i < 19; i++ {
		crc ^= f[i]
	}
	f[19] = crc
	return f
}

func TestParseTelemetry(t *testing.T) {
	frame := encodeTelemetryC(12.5, -3.2, 45.0, 11.55, 0.3, true, false, false, true)
	td, ok := parseTelemetry(frame)
	if !ok {
		t.Fatalf("parse failed")
	}
	if !td.armed || td.flying || td.emergency || !td.imuOK {
		t.Errorf("state flags wrong: %+v", td)
	}
	if math.Abs(float64(td.roll-12.5)) > 0.01 {
		t.Errorf("roll = %v, want 12.5", td.roll)
	}
	if math.Abs(float64(td.pitch-(-3.2))) > 0.01 {
		t.Errorf("pitch = %v, want -3.2", td.pitch)
	}
	if math.Abs(float64(td.yaw-45.0)) > 0.01 {
		t.Errorf("yaw = %v, want 45", td.yaw)
	}
	if math.Abs(float64(td.voltage-11.55)) > 0.01 {
		t.Errorf("voltage = %v, want 11.55", td.voltage)
	}
	if math.Abs(float64(td.throttle-0.3)) > 0.02 {
		t.Errorf("throttle = %v, want 0.3", td.throttle)
	}
}

func TestParseTelemetryBadCRC(t *testing.T) {
	frame := encodeTelemetryC(1, 2, 3, 4, 5, false, false, false, false)
	frame[19] ^= 0xFF // 弄坏 CRC
	if _, ok := parseTelemetry(frame); ok {
		t.Errorf("should reject bad CRC")
	}
}

// 测试流解析: 混入噪声字节 + 断帧, 仍能正确还原遥测
func TestStreamParsing(t *testing.T) {
	frame := encodeTelemetryC(9.9, 8.8, 7.7, 12.3, 0.1, true, false, false, false)
	stream := []byte{0x00, 0xFF, 0xAA, 0x11}
	stream = append(stream, frame[0:5]...)         // 半个帧
	stream = append(stream, []byte{0x77, 0x88}...) // 污染
	stream = append(stream, frame...)               // 完整帧

	p := newTelemParser()
	got := p.feed(stream, false)
	if got != 1 {
		t.Errorf("stream parse got %d telem frames, want 1", got)
	}
}

func TestParserCount(t *testing.T) {
	// 连续 3 个合法帧
	f1 := encodeTelemetryC(1, 2, 3, 11.0, 0, false, false, false, true)
	f2 := encodeTelemetryC(2, 3, 4, 11.1, 0, true, false, false, true)
	f3 := encodeTelemetryC(3, 4, 5, 11.2, 0, false, true, false, true)
	stream := append(f1, f2...)
	stream = append(stream, f3...)

	p := newTelemParser()
	got := p.feed(stream, false)
	if got != 3 {
		t.Errorf("expected 3 frames, got %d", got)
	}
}