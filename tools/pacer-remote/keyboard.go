// keyboard.go — 键盘遥控模式 (raw 终端, 不回车)
//
// 用法:
//   pacer-remote -port COM6 -keyboard
//
// 键位映射:
//   W=油门↑   S=油门↓       (保持型: 松手停在当前值)
//   A=偏航左  D=偏航右
//   ↑=俯仰前  ↓=俯仰后     (松手回中)
//   ←=横滚左  →=横滚右     (松手回中)
//   TAB=解锁/上锁切换
//   SPACE=急停 (全通道归零 + 上锁)
//   ESC/Ctrl+C=退出 (发送清零帧)
//
// 按键检测用"按住超时"模型: 记录每键最后按下时刻,
// 超过 keyHoldMs 未再触发视为已松手 (兼容 raw 终端无 keyup 事件)。

package main

import (
	"fmt"
	"log"
	"os"
	"os/signal"
	"sync"
	"syscall"
	"time"

	"golang.org/x/term"
)

// 通道变化率 (每秒满量程倍数) 与按住判定阈值
const (
	throttleRate = 0.5
	rotRate      = 2.0
	keyHoldMs    = 300 // 超过此时长未再按 → 视为松手
)

type keyState struct {
	mu        sync.Mutex
	throttle  float32
	roll      float32
	pitch     float32
	yaw       float32
	armed     bool

	// 最后按下时刻 (UnixNano), 0=从未按下
	lastW, lastS  int64
	lastA, lastD  int64
	lastUp, lastDn int64 // 箭头 ↑↓
	lastLf, lastRt int64 // 箭头 ←→
}

func now() int64 { return time.Now().UnixNano() }

// 判断键是否按住: 距最后按下 < keyHoldMs
func held(last int64) bool {
	if last == 0 {
		return false
	}
	return float64(now()-last)/1e6 < keyHoldMs
}

func runKeyboardMode(rc *RemoteController) {
	oldState, err := term.MakeRaw(int(os.Stdin.Fd()))
	if err != nil {
		log.Fatalf("make raw terminal: %v", err)
	}
	defer term.Restore(int(os.Stdin.Fd()), oldState)

	ks := &keyState{}
	printKeyboardHelp()

	sigCh := make(chan os.Signal, 1)
	signal.Notify(sigCh, syscall.SIGINT, syscall.SIGTERM)

	ticker := time.NewTicker(20 * time.Millisecond)
	defer ticker.Stop()

	last := time.Now()
	quit := make(chan struct{})
	go readKeyboardLoop(ks, quit)

	for {
		select {
		case <-sigCh:
			emergencyStop(rc, ks)
			return
		case <-quit:
			rc.Reset()
			_ = rc.SendCmd()
			return
		case <-ticker.C:
			dt := float64(time.Since(last)) / float64(time.Second)
			last = time.Now()
			if dt > 0.1 {
				dt = 0.1
			}
			updateControls(ks, dt)
			applyToController(rc, ks)
			_ = rc.SendCmd()
			renderStatus(rc, ks)
		}
	}
}

func printKeyboardHelp() {
	fmt.Print("\033[2J\033[H")
	fmt.Print("\r\n=== PACER Keyboard Remote ===\r\n")
	fmt.Print("  W/S  = Throttle +/-\r\n")
	fmt.Print("  A/D  = Yaw left/right\r\n")
	fmt.Print("  ↑/↓  = Pitch fwd/back\r\n")
	fmt.Print("  ←/→  = Roll left/right\r\n")
	fmt.Print("  TAB  = Arm/Disarm\r\n")
	fmt.Print("  SPACE= Emergency stop\r\n")
	fmt.Print("  ESC  = Quit\r\n")
	fmt.Print("\r\n  Status: DISARMED  T=0.00\r\n")
}

func emergencyStop(rc *RemoteController, ks *keyState) {
	ks.mu.Lock()
	ks.throttle, ks.roll, ks.pitch, ks.yaw = 0, 0, 0, 0
	ks.armed = false
	ks.mu.Unlock()
	rc.Reset()
	_ = rc.SendCmd()
	fmt.Print("\r\n  [EMERGENCY STOP]\r\n")
}

func applyToController(rc *RemoteController, ks *keyState) {
	ks.mu.Lock()
	defer ks.mu.Unlock()
	rc.SetThrottle(ks.throttle)
	rc.SetRoll(ks.roll)
	rc.SetPitch(ks.pitch)
	rc.SetYaw(ks.yaw)
}

func renderStatus(rc *RemoteController, ks *keyState) {
	ks.mu.Lock()
	armStr := "DISARMED"
	if ks.armed {
		armStr = "ARMED   "
	}
	line := fmt.Sprintf("\r  Status: %s  T=%5.2f R=%5.2f P=%5.2f Y=%5.2f tx=%d",
		armStr, ks.throttle, ks.roll, ks.pitch, ks.yaw, rc.txCount)
	ks.mu.Unlock()
	os.Stdout.Write([]byte(line))
}

// readKeyboardLoop 读原始按键事件, 更新各键最后按下时刻
func readKeyboardLoop(ks *keyState, quit chan struct{}) {
	one := make([]byte, 1)
	for {
		n, err := os.Stdin.Read(one)
		if err != nil {
			close(quit)
			return
		}
		if n == 0 {
			continue
		}
		b := one[0]
		t := now()

		ks.mu.Lock()
		switch b {
		case 'w', 'W':
			ks.lastW = t
		case 's', 'S':
			ks.lastS = t
		case 'a', 'A':
			ks.lastA = t
		case 'd', 'D':
			ks.lastD = t
		case ' ':
			ks.throttle, ks.roll, ks.pitch, ks.yaw = 0, 0, 0, 0
			ks.armed = false
			ks.lastW, ks.lastS, ks.lastA, ks.lastD = 0, 0, 0, 0
			ks.lastUp, ks.lastDn, ks.lastLf, ks.lastRt = 0, 0, 0, 0
		case 0x09: // TAB
			ks.armed = !ks.armed
		case 0x03: // Ctrl+C
			ks.mu.Unlock()
			close(quit)
			return
		case 0x1b: // 可能是箭头序列
			ks.mu.Unlock()
			if !consumeArrow(ks) {
				close(quit)
				return
			}
			continue
		}
		ks.mu.Unlock()
	}
}

// consumeArrow 读 ESC 后续字节判断是否为箭头键. false=纯 ESC(退出)
func consumeArrow(ks *keyState) bool {
	t := now()
	two := make([]byte, 2)
	n, err := os.Stdin.Read(two)
	if err != nil || n < 2 || two[0] != '[' {
		return false // 纯 ESC
	}
	ks.mu.Lock()
	switch two[1] {
	case 'A':
		ks.lastUp = t
	case 'B':
		ks.lastDn = t
	case 'C':
		ks.lastRt = t
	case 'D':
		ks.lastLf = t
	}
	ks.mu.Unlock()
	return true
}

// updateControls 根据按住状态更新通道 (平滑)
func updateControls(ks *keyState, dt float64) {
	ks.mu.Lock()
	defer ks.mu.Unlock()

	// 油门: 保持型
	if held(ks.lastW) {
		ks.throttle += float32(throttleRate * dt)
	} else if held(ks.lastS) {
		ks.throttle -= float32(throttleRate * dt)
	}
	ks.throttle = clamp(ks.throttle, 0, 1)

	// 偏航 (A/D), 松手回中
	ks.yaw = axisMoveR(ks.yaw, held(ks.lastA), held(ks.lastD), float32(rotRate*dt))
	// 俯仰 (↑↓), 前=负
	ks.pitch = axisMoveR(ks.pitch, held(ks.lastUp), held(ks.lastDn), float32(rotRate*dt))
	// 横滚 (←→)
	ks.roll = axisMoveR(ks.roll, held(ks.lastLf), held(ks.lastRt), float32(rotRate*dt))
}

// axisMoveR 某轴: neg/pos 按住驱动, 都松则回中
func axisMoveR(cur float32, neg, pos bool, step float32) float32 {
	if neg {
		cur -= step
	} else if pos {
		cur += step
	} else {
		cur = decayToZero(cur, step)
	}
	return clamp(cur, -1, 1)
}

func decayToZero(v, step float32) float32 {
	if v > 0 {
		v -= step
		if v < 0 {
			v = 0
		}
	} else if v < 0 {
		v += step
		if v > 0 {
			v = 0
		}
	}
	return v
}
