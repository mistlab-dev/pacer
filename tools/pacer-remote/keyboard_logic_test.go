package main

import (
	"testing"
	"time"
)

// 测试油门保持型 + 平滑增长
func TestThrottleHold(t *testing.T) {
	ks := &keyState{}
	ks.lastW = now() // 按住 W
	// 模拟 1 秒按住 (20 次 50ms)
	for i := 0; i < 10; i++ {
		updateControls(ks, 0.1)
	}
	// 油门应约 +0.5
	if ks.throttle < 0.45 || ks.throttle > 0.55 {
		t.Errorf("throttle after 1s hold W = %v, want ~0.5", ks.throttle)
	}
	// 松手后油门保持 (不再增长)
	ks.lastW = 0
	updateControls(ks, 0.1)
	prev := ks.throttle
	// 从0往前挪: 模拟现在不再按
	ks.lastW = 0
	for i := 0; i < 5; i++ {
		updateControls(ks, 0.1)
	}
	if ks.throttle != prev {
		t.Errorf("throttle should hold after release, got %v -> %v", prev, ks.throttle)
	}
}

// 测试回中轴: 按住→有值, 松手→回零
func TestAxisReCenter(t *testing.T) {
	ks := &keyState{}
	ks.lastUp = now() // 箭头↑ 按住
	for i := 0; i < 5; i++ {
		updateControls(ks, 0.1)
	}
	if ks.pitch >= 0 {
		t.Errorf("pitch should be negative (forward), got %v", ks.pitch)
	}
	// 松手 500ms 后回中
	ks.lastUp = 0
	for i := 0; i < 10; i++ {
		updateControls(ks, 0.05)
	}
	if ks.pitch != 0 {
		t.Errorf("pitch should recenter, got %v", ks.pitch)
	}
}

// 测试 held 超时判断
func TestHeldTimeout(t *testing.T) {
	ks := &keyState{}
	ks.lastW = time.Now().Add(-time.Second).UnixNano() // 1 秒前按下 → 应视为松开
	if held(ks.lastW) {
		t.Errorf("key pressed 1s ago should not be held")
	}
	ks.lastW = now()
	if !held(ks.lastW) {
		t.Errorf("key just pressed should be held")
	}
}
