// telemetry.go — 遥测读取与显示
//
// 从串口 (地面 ESP32 USB) 读取飞控回传的 20 字节二进制遥测帧 (0xAA 0xA5)
// 并格式化显示姿态/电压/状态。
//
// 帧格式 (telemetry.h):
//   [0]=0xAA [1]=0xA5 [2]=状态位 [3..6]=roll [7..10]=pitch [11..14]=yaw
//   [15..16]=电压(0.01V) [17]=油门(0..255) [18]=保留 [19]=CRC

package main

import (
	"encoding/binary"
	"fmt"
	"log"
	"math"
	"os"
)

// isPrintText 是否是可回显的文本字节 (命令输出/日志)
func isPrintText(b byte) bool {
	return b == '\n' || b == '\r' || (b >= 0x20 && b <= 0x7E)
}

const (
	telemHdr1   = 0xAA
	telemHdr2   = 0xA5
	telemSize   = 20

	telemStateArmed     = 0x01
	telemStateFlying    = 0x02
	telemStateEmergency = 0x04
	telemStateImuOK     = 0x08
)

type telemetryData struct {
	armed     bool
	flying    bool
	emergency bool
	imuOK     bool
	roll      float32
	pitch     float32
	yaw       float32
	voltage   float32
	throttle  float32
}

func parseTelemetry(frame []byte) (*telemetryData, bool) {
	if len(frame) != telemSize {
		return nil, false
	}
	if frame[0] != telemHdr1 || frame[1] != telemHdr2 {
		return nil, false
	}
	// CRC: 前 19 字节异或
	var crc byte
	for i := 0; i < telemSize-1; i++ {
		crc ^= frame[i]
	}
	if crc != frame[telemSize-1] {
		return nil, false
	}

	st := frame[2]
	mv := uint16(frame[15]) | uint16(frame[16])<<8

	return &telemetryData{
		armed:     st&telemStateArmed != 0,
		flying:    st&telemStateFlying != 0,
		emergency: st&telemStateEmergency != 0,
		imuOK:     st&telemStateImuOK != 0,
		roll:      math.Float32frombits(binary.LittleEndian.Uint32(frame[3:7])),
		pitch:     math.Float32frombits(binary.LittleEndian.Uint32(frame[7:11])),
		yaw:       math.Float32frombits(binary.LittleEndian.Uint32(frame[11:15])),
		voltage:   float32(mv) / 100.0,
		throttle:  float32(frame[17]) / 255.0,
	}, true
}

// readTelemetry 循环读串口遥测帧并显示 (goroutine)
// 设计为与遥控发送共用串口 (串口双向: 写遥控帧, 读遥测帧)
func readTelemetry(rc *RemoteController) {
	buf := make([]byte, 512)
	states := newTelemParser()

	for rc.running {
		n, err := rc.port.Read(buf)
		if err != nil {
			log.Printf("telem read error: %v", err)
			return
		}
		states.feed(buf[:n], true)
	}
}

// telemParser 遥测流解析状态机 (可单测)
type telemParser struct {
	frame [telemSize]byte
	have  int
	count int // 已解析有效帧数
}

func newTelemParser() *telemParser {
	return &telemParser{}
}

// feed 喂入字节流, 解析有效帧并打印 (可选), 返回有效帧数
func (p *telemParser) feed(data []byte, withPrint bool) int {
	for _, b := range data {
		p.pushByte(b, withPrint)
	}
	return p.count
}

func (p *telemParser) pushByte(b byte, withPrint bool) {
	/* 半帧残留时遇到新帧头起始字节 (0xAA): 重新对齐 */
	if p.have > 1 && p.have < telemSize && b == telemHdr1 {
		p.have = 0
	}

	/* 收集并回显遥测帧之外的文本字节 (CLI 命令输出/日志镜像) */
	if p.have == 0 && b != telemHdr1 {
		if withPrint && isPrintText(b) {
			os.Stdout.Write([]byte{b})
		}
		return
	}

	if p.have == 0 {
		if b == telemHdr1 {
			p.frame[0] = b
			p.have = 1
		}
		return
	}
	if p.have == 1 {
		if b != telemHdr2 {
			p.have = 0
			return
		}
	}
	p.frame[p.have] = b
	p.have++
	if p.have >= telemSize {
		if td, ok := parseTelemetry(p.frame[:]); ok {
			p.count++
			if withPrint {
				printTelemetry(td)
			}
		}
		p.have = 0
	}
}

func printTelemetry(td *telemetryData) {
	state := "DIS"
	if td.flying {
		state = "FLY"
	} else if td.armed {
		state = "ARM"
	}
	if td.emergency {
		state += "!EMG"
	}

	fmt.Printf("\r[TELEM] %-8s R=%6.1f P=%6.1f Y=%6.1f | %.2fV | T=%.2f | IMU:%s",
		state, td.roll, td.pitch, td.yaw, td.voltage, td.throttle,
		map[bool]string{true: "OK", false: "ERR"}[td.imuOK])
}