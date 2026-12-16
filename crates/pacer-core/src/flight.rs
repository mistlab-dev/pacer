//! 飞行状态机 + 安全链
//!
//! 状态: Disarmed → Armed → Flying → (LostLinkWait|Rth|Landing|Emergency)
//! 安全链 (ctrl/rx 双层):
//!   1. 倾斜保护: tilt > max_tilt_emergency → EMERGENCY 停机
//!   2. 电池低压: CRITICAL → 自动降落; WARNING → LED 快闪
//!   3. 信号丢失 (#7/#15/#23): 失联先进 LostLinkWait 悬停等待，
//!      等待时长 CFG_LOSTLINK_WAIT_SEC（Tian 未拍板，暂定）；超时后
//!      有定位反馈 → Rth 返航（飞回起飞点，复用 PosHoldCtrl）；无
//!      定位 → 继续等待（不降落）。等待/返航中遥控恢复 → 交回 Flying。
//!   4. 自动降落: 油门按 CFG_LANDING_DESCENT_RATE 递减 → 触地停机
//!   5. 摇杆解锁: 油门低位+yaw左满 持续 CFG_ARM_STICK_TIMEOUT_SEC (含 IMU/水平检查)
//!   6. 上锁: 油门低位+yaw右满
//!   7. 紧急恢复: 油门低位+yaw左满+pitch前推 保持 CFG_STICK_EMG_CLEAR_MS

#![allow(dead_code)]

use crate::config::*;
use crate::math_util::sqrtf;

/// 状态 LED 节奏 (#11)：飞手可分辨的三档，用频率区分不混淆。
/// phase = (tick / LED_TICK) % 20，LED_TICK 为 10Hz。
///   - IMU 失效: 5Hz 快闪 (0.1s 交替，最急)
///   - 电池 WARN/CRIT: 2.5Hz 双闪 (0.2s 亮 0.2s 灭，比慢闪急、比快闪慢；
///     CRIT 同时有自动降落动作，LED 强化"电池问题"这一语义)
///   - 正常: 0.5Hz 慢闪 (1s 亮 1s 灭)
/// 优先级: IMU 失效 > 电池异常 > 正常。
pub fn status_led_on(imu_ok: bool, battery: crate::battery::BatteryStatus, phase: u32) -> bool {
    if !imu_ok {
        return phase % 2 == 0;
    }
    let batt_bad = battery != crate::battery::BatteryStatus::Ok;
    if batt_bad {
        return phase % 4 < 2;
    }
    phase < 10
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightState {
    /// 未解锁
    Disarmed,
    /// 已解锁未起飞
    Armed,
    /// 飞行中
    Flying,
    /// #15：失联等待——遥控帧已停（#23 新鲜度判定），悬停保持，
    /// 等待遥控恢复；超过 CFG_LOSTLINK_WAIT_SEC 且有定位反馈则转 Rth
    LostLinkWait,
    /// #15：自动返航——位置控制接管，飞回起飞点（局部坐标原点）
    Rth,
    /// 自动降落中
    Landing,
    /// 紧急停机
    Emergency,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct RemoteCmd {
    pub throttle: f32,
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

/// 飞行管理器 (对应 C app.c 的 g 状态 + rx_task 摇杆逻辑 + check_safety)
#[derive(Debug, Clone)]
pub struct FlightManager {
    pub state: FlightState,
    pub land_throttle: f32,
    /// 降级开环慢降的切入刹车偏置是否已应用（首拍一次性）
    pub land_brake_applied: bool,
    /// Landing 状态累计时长（降级超时兜底用，参照 BF failsafe 超时）
    pub land_timer: f32,
    pub takeoff_throttle: f32,
    /// 当前摇杆输入 (rx 任务更新)
    pub rc: RemoteCmd,
    /// IMU 是否正常
    pub imu_ok: bool,
    /// 遥控是否已连接 (信号新鲜)
    pub remote_connected: bool,
    /// #15/#23：失联已上报（断开沿用）。失联后保持当前状态等待，
    /// 不降落；等待后的自动返航待 #14/#27/#24 接通后实现。
    pub remote_lost: bool,
    /// #15：LostLinkWait 状态累计时长（超 CFG_LOSTLINK_WAIT_SEC 且
    /// 有定位反馈 → 转 Rth；无定位继续等待）
    pub lostlink_timer: f32,
    /// #39：异常复位后未确认，禁止解锁（串口/摇杆都拦）
    pub arm_locked: bool,
}

impl Default for FlightManager {
    fn default() -> Self {
        Self::new()
    }
}

impl FlightManager {
    pub fn new() -> Self {
        FlightManager {
            state: FlightState::Disarmed,
            land_throttle: 0.0,
            land_brake_applied: false,
            land_timer: 0.0,
            takeoff_throttle: 0.0,
            rc: RemoteCmd::default(),
            imu_ok: false,
            remote_connected: false,
            remote_lost: false,
            lostlink_timer: 0.0,
            arm_locked: false,
        }
    }

    pub fn tilt(&self, roll: f32, pitch: f32) -> f32 {
        sqrtf(roll * roll + pitch * pitch)
    }

    /// 统一的降落切入：起始油门取当前实际油门 clamp [下限, 悬停]。
    /// 上限悬停：高于悬停的油门（如 0.6 巡航）切入时不再保持爬升注入能量
    /// （遗留 bug b 的降级路径镜像）；下限防第一拍空中断电误判触地。
    /// 刹车偏置不在此处应用——切入时尚不知道走闭环还是降级，由
    /// landing_step 首拍按需应用（land_brake_applied）。
    pub fn begin_landing(&mut self, current_throttle: f32) {
        self.land_timer = 0.0;
        self.land_throttle = crate::math_util::clampf(
            current_throttle,
            crate::config::CFG_LAND_START_THROTTLE_MIN,
            CFG_HOVER_THROTTLE,
        );
        self.land_brake_applied = false;
    }

    /// #15：等待超时且有定位反馈时由 control 层调用——转入 Rth 返航。
    /// 返航目标即起飞点：#27 的局部坐标以 home（起飞点）为原点，
    /// 所以目标位置是 (0,0)，由 control 层的 PosHoldCtrl 跟踪。
    /// 状态不是 LostLinkWait 时拒绝（不做隐式跳转），返回是否转入。
    pub fn begin_rth(&mut self) -> bool {
        if self.state != FlightState::LostLinkWait {
            return false;
        }
        self.state = FlightState::Rth;
        true
    }

    /// 安全检查 (对应 C check_safety) — 在控制环 400Hz 调用
    /// 返回 Some(事件) 供日志/LED
    pub fn check_safety(
        &mut self,
        roll: f32,
        pitch: f32,
        battery: crate::battery::BatteryStatus,
        max_tilt: f32,
        current_throttle: f32,
    ) -> Option<SafetyEvent> {
        /* 1. 倾斜保护：Flying **以及失联自主阶段（LostLinkWait/Rth）**
         * 都要生效——等待/返航时飞手不在杆，机体异常倾斜同样必须停机。
         * （#43 验收指出的缺口：此前的保护只挂在 Flying 分支，等待/
         * 返航状态绕过了安全链。） */
        if matches!(
            self.state,
            FlightState::Flying | FlightState::LostLinkWait | FlightState::Rth
        ) && self.tilt(roll, pitch) > max_tilt
        {
            self.state = FlightState::Emergency;
            return Some(SafetyEvent::TiltEmergency);
        }
        /* 2. 电池低压自动降落：同上，自主阶段同样生效（等待/返航中
         * 电量判死也要转入降落）。 */
        if battery == crate::battery::BatteryStatus::Critical
            && matches!(
                self.state,
                FlightState::Flying | FlightState::LostLinkWait | FlightState::Rth
            )
        {
            self.state = FlightState::Landing;
            self.begin_landing(current_throttle);
            return Some(SafetyEvent::BatteryCriticalLand);
        }
        /* 3. 信号丢失（#7/#15/#23 改造）：
         * 失联后不再原地保持 Flying，而是按 c-wind 对 #15 的架构要求
         * 进入显式的等待/返航两阶段状态机：
         *   Flying --失联沿--> LostLinkWait（悬停等待，不降落）
         *   LostLinkWait --超 CFG_LOSTLINK_WAIT_SEC 且有定位--> Rth
         *   LostLinkWait --超时但无定位--> 继续等待（返航不可行，
         *       不发明新的自主动作）
         *   LostLinkWait/Rth --遥控恢复--> Flying（飞手随时接管）
         *   Rth --定位丢失--> LostLinkWait（继续等待，不降落：
         *       #7"没遥控不能直接降落"对整个失联自主阶段成立）
         * 等待/返航全程倾斜/低压/IMU 三项安全链持续生效（见上面
         * 1/2/4 条——不再只挂在 Flying 分支，#43 验收修正）。
         * 等待时长 CFG_LOSTLINK_WAIT_SEC 为暂定值，Tian 未拍板。 */
        if self.remote_connected {
            self.remote_lost = false;
            self.lostlink_timer = 0.0;
            /* #15：等待/返航中遥控恢复 → 交回 Flying（飞手随时接管；
             * RTH 中恢复后位置环是否继续追原点由 control 层的飞手
             * 接管语义决定——推杆即交回手动）。 */
            if self.state == FlightState::LostLinkWait || self.state == FlightState::Rth {
                self.state = FlightState::Flying;
            }
        } else if self.state == FlightState::Flying {
            if !self.remote_lost {
                self.remote_lost = true;
                self.lostlink_timer = 0.0;
                self.state = FlightState::LostLinkWait;
                return Some(SafetyEvent::RemoteLostWait);
            }
        } else if self.state == FlightState::LostLinkWait {
            /* 等待中继续计时；转 Rth 与否由 control 层决定（需要
             * 定位反馈才可返航，core 不猜硬件）。遥控恢复在上面
             * remote_connected 分支已回 Flying。 */
            self.lostlink_timer += crate::config::CFG_CONTROL_DT;
        }
        /* 4. IMU 失效 (#12)：飞行中姿态反馈不可信时继续盲飞是
         * 无保护状态。降落的闭环/降级路径同样依赖姿态反馈，
         * IMU 没了"降落"不成立 → 进 Emergency（电机停、姿态
         * 控制禁用），与倾斜保护同级，需紧急恢复姿势解除。 */
        if !self.imu_ok
            && matches!(
                self.state,
                FlightState::Flying | FlightState::LostLinkWait | FlightState::Rth
            )
        {
            self.state = FlightState::Emergency;
            return Some(SafetyEvent::ImuFaultEmergency);
        }
        None
    }

    /// 自动降落油门递减 (对应 C update_landing) — 返回当前降落油门
    ///
    /// 安全语义（修 C 版继承缺陷：原实现油门耗尽即判触地 disarm，
    /// ToF 失效慢降 3s 就会在高空空中停桨自由落体）：
    /// 1. 油门递减到下限后保持怠速慢降，不再凭油门判定触地——
    ///    降级路径没有传感器，无法知道是否落地；
    /// 2. 真正的触地停机由闭环触地判据负责（ToF 恢复后 z<触地阈值
    ///    且不下降），或由降落超时兜底强制 disarm；
    /// 3. 超时兜底：Landing 持续超过 CFG_LAND_TIMEOUT_SEC 强制 disarm
    ///    （参照 Betaflight failsafe 60s 超时思路，防空中永久悬置）。
    pub fn landing_step(&mut self, dt: f32) -> f32 {
        if self.state != FlightState::Landing {
            return 0.0;
        }
        self.land_timer += dt;
        if self.land_timer > crate::config::CFG_LAND_TIMEOUT_SEC {
            self.state = FlightState::Disarmed;
            return 0.0;
        }
        /* 降级路径首拍：应用切入刹车偏置（有界向下加速度压制既有爬升）。
         * ToF 中途恢复→再失效会重新走降级，但那时已在下降，偏置只在
         * 切入后的首次降级执行，用标志控制。 */
        if !self.land_brake_applied {
            self.land_brake_applied = true;
            self.land_throttle -= crate::config::CFG_LAND_BRAKE_OFFSET;
            if self.land_throttle < crate::config::CFG_LANDING_THROTTLE_MIN {
                self.land_throttle = crate::config::CFG_LANDING_THROTTLE_MIN;
            }
        }
        self.land_throttle -= CFG_LANDING_DESCENT_RATE * dt;
        if self.land_throttle < CFG_LANDING_THROTTLE_MIN {
            self.land_throttle = CFG_LANDING_THROTTLE_MIN;
        }
        self.land_throttle
    }

    /// 起飞油门渐变 (对应 C ctrl_task takeoff ramp) — 返回有效油门
    pub fn takeoff_ramp(&mut self, user_throttle: f32, dt: f32) -> f32 {
        if self.takeoff_throttle < CFG_TAKEOFF_THROTTLE {
            self.takeoff_throttle += CFG_TAKEOFF_RAMP_RATE * dt;
            if self.takeoff_throttle > CFG_TAKEOFF_THROTTLE {
                self.takeoff_throttle = CFG_TAKEOFF_THROTTLE;
            }
        }
        user_throttle.max(self.takeoff_throttle)
    }

    /// 统一解锁入口（#13）：串口 motor arm 与摇杆解锁共用同一套
    /// 安全条件——IMU 正常、遥控已连接、电池非 Critical、机体水平。
    /// 状态不是 Disarmed 也拒绝（NotDisarmed），不做隐式状态跳转。
    pub fn try_arm(
        &mut self,
        tilt_deg: f32,
        battery: crate::battery::BatteryStatus,
    ) -> ArmResult {
        if self.state != FlightState::Disarmed {
            return ArmResult::Rejected(ArmRejectReason::NotDisarmed);
        }
        if self.arm_locked {
            return ArmResult::Rejected(ArmRejectReason::ResetLock);
        }
        if !self.imu_ok {
            return ArmResult::Rejected(ArmRejectReason::ImuFault);
        }
        if !self.remote_connected {
            return ArmResult::Rejected(ArmRejectReason::RemoteLost);
        }
        if battery == crate::battery::BatteryStatus::Critical {
            return ArmResult::Rejected(ArmRejectReason::BatteryCritical);
        }
        if tilt_deg > CFG_PREFLIGHT_LEVEL_DEG {
            return ArmResult::Rejected(ArmRejectReason::Tilted);
        }
        self.state = FlightState::Armed;
        self.takeoff_throttle = 0.0;
        ArmResult::Armed
    }

    /// 摇杆解锁/上锁/起飞/降落逻辑 (对应 C rx_task, 200Hz 调用)
    /// stick_hold_ms: 当前摇杆姿势已持续毫秒数 (由调用方计时)
    pub fn handle_sticks(
        &mut self,
        stick_hold_ms: u32,
        tilt_deg: f32,
        battery: crate::battery::BatteryStatus,
    ) -> Option<FlightEvent> {
        let rc = self.rc;

        /* #15：LostLinkWait/Rth 是失联自主阶段，本机杆量是最后一帧
         * 的陈旧值，不得再触发解锁/降落等动作；遥控恢复时 remote_connected
         * 分支已把状态交回 Flying，杆量从那时起才重新有效。 */
        if self.state == FlightState::LostLinkWait || self.state == FlightState::Rth {
            return None;
        }

        /* 解锁: 油门低位 + yaw 左满 + 持续 + IMU 正常 + 遥控已连接
         * + #39 异常复位锁未置位 */
        if self.state == FlightState::Disarmed
            && rc.throttle < CFG_STICK_THROTTLE_LOW
            && rc.yaw < CFG_STICK_YAW_LEFT
            && self.imu_ok
            && self.remote_connected
            && !self.arm_locked
            && battery != crate::battery::BatteryStatus::Critical
            && stick_hold_ms >= (CFG_ARM_STICK_TIMEOUT_SEC * 1000.0) as u32
        {
            if tilt_deg > CFG_PREFLIGHT_LEVEL_DEG {
                return Some(FlightEvent::ArmRejectedTilt);
            }
            self.state = FlightState::Armed;
            self.takeoff_throttle = 0.0;
            return Some(FlightEvent::Armed);
        }

        /* 上锁: 油门低位 + yaw 右满 (Armed 且未起飞) */
        if self.state == FlightState::Armed
            && rc.throttle < CFG_STICK_THROTTLE_LOW
            && rc.yaw > CFG_STICK_YAW_RIGHT
        {
            self.state = FlightState::Disarmed;
            return Some(FlightEvent::Disarmed);
        }

        /* 起飞: 油门高位且已解锁 */
        if self.state == FlightState::Armed && rc.throttle > CFG_STICK_THROTTLE_HIGH {
            self.state = FlightState::Flying;
            self.takeoff_throttle = 0.0;
            return Some(FlightEvent::Takeoff);
        }

        /* 降落: 油门空闲且飞行中 */
        if self.state == FlightState::Flying && rc.throttle < CFG_STICK_THROTTLE_IDLE {
            self.state = FlightState::Landing;
            self.begin_landing(self.rc.throttle);
            return Some(FlightEvent::Landing);
        }

        None
    }

    /// 紧急恢复 (对应 C emergency clear: 油门低位+yaw左满+pitch前推 保持)
    pub fn handle_emergency_clear(&mut self, stick_hold_ms: u32) -> bool {
        let rc = self.rc;
        if self.state == FlightState::Emergency
            && rc.throttle < CFG_STICK_THROTTLE_LOW
            && rc.yaw < CFG_STICK_YAW_LEFT
            && rc.pitch > CFG_STICK_PITCH_HALF
            && stick_hold_ms >= CFG_STICK_EMG_CLEAR_MS
        {
            self.state = FlightState::Disarmed;
            return true;
        }
        false
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SafetyEvent {
    TiltEmergency,
    BatteryCriticalLand,
    /// #15：遥控帧已停（#23 新鲜度判定），进入 LostLinkWait 悬停等待。
    /// 不降落（Tian：不能没遥控直接降落）；等待超时且有定位 → 返航。
    /// 事件只在进入沿出现一拍。
    RemoteLostWait,
    /// #15：等待超时（CFG_LOSTLINK_WAIT_SEC，暂定值）转入自动返航
    RthBegin,
    /// #15：返航中定位反馈丢失，无法继续位置闭环 → **退回
     /// LostLinkWait 继续悬停等待**（#43 验收修正：原实现转降落，
     /// 与 #7"没遥控不能直接降落"冲突；等待期定位恢复且计时满足
     /// → 自动再入 Rth）。
    RthGpsLost,
    /// #12：飞行中 IMU 连续失效（姿态反馈不可信，继续盲飞）。
    /// 进入 Emergency（电机停、姿态控制禁用），不走降落——
    /// 闭环/慢降路径同样依赖姿态反馈，IMU 没了降不了。
    ImuFaultEmergency,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightEvent {
    Armed,
    Disarmed,
    Takeoff,
    Landing,
    ArmRejectedTilt,
}

/// 串口/摇杆共用的解锁拒绝原因（#13：串口 motor arm 不得绕过
/// 摇杆解锁的安全条件，拒绝时要给出能看懂的原因）
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArmRejectReason {
    NotDisarmed,
    ImuFault,
    RemoteLost,
    BatteryCritical,
    Tilted,
    /// #39：上次异常复位（看门狗/HardFault）后未确认，禁止解锁
    ResetLock,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArmResult {
    Armed,
    Rejected(ArmRejectReason),
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::battery::BatteryStatus;

    fn flying() -> FlightManager {
        let mut f = FlightManager::new();
        f.state = FlightState::Flying;
        f.imu_ok = true;
        f.remote_connected = true;
        f
    }

    #[test]
    fn tilt_emergency() {
        let mut f = flying();
        // tilt = sqrt(55² + 35²) ≈ 65.2 > 60
        let ev = f.check_safety(55.0, 35.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5);
        assert_eq!(ev, Some(SafetyEvent::TiltEmergency));
        assert_eq!(f.state, FlightState::Emergency);
    }

    /// 回归：第二次降落不得继承上一次的 land_timer
    /// （不清零的话第一次累计 25s，二次切入 5s 就触发 30s 超时空中停桨）
    #[test]
    fn second_landing_resets_timer() {
        let mut f = flying();
        f.state = FlightState::Landing;
        f.land_timer = 25.0;
        // 第二次切入（真实流程：上一次降落结束→重新起飞→再切入）：
        // begin_landing 必须把计时清零
        f.begin_landing(0.5);
        assert_eq!(f.land_timer, 0.0);
        // 切入后跑满远小于 30s 的窗口不得触发超时
        let dt = CFG_CONTROL_DT;
        for _ in 0..((10.0 / dt) as usize) {
            let _ = f.landing_step(dt);
            assert_eq!(f.state, FlightState::Landing, "10s 内不得超时停桨");
        }
    }

    #[test]
    fn battery_critical_auto_land() {
        let mut f = flying();
        let ev = f.check_safety(0.0, 0.0, BatteryStatus::Critical, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5);
        assert_eq!(ev, Some(SafetyEvent::BatteryCriticalLand));
        assert_eq!(f.state, FlightState::Landing);
        assert!((f.land_throttle - CFG_HOVER_THROTTLE).abs() < 1e-6);
    }

    /// #7/#15：失联不得立刻降落（Tian：「不能没遥控直接降落啊」）。
    /// 断开沿进 LostLinkWait 悬停等待（不降落），事件只报一拍；
    /// 等待超时与否由 control 层决定（需定位反馈才可返航）。
    #[test]
    fn remote_lost_does_not_land() {
        let mut f = flying();
        f.remote_connected = false;
        let ev = f.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5);
        assert_eq!(ev, Some(SafetyEvent::RemoteLostWait));
        assert_eq!(f.state, FlightState::LostLinkWait, "失联不得立刻降落");
        // 失联持续：不再重复上报，状态保持等待
        let ev2 = f.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5);
        assert_eq!(ev2, None);
        assert_eq!(f.state, FlightState::LostLinkWait);
    }

    /// #15：失联恢复（遥控重新连接）→ 回 Flying 且等待计时清零；
    /// 再次失联能重新进入等待阶段
    #[test]
    fn remote_lost_reconnect_returns_to_flying_and_rearms() {
        let mut f = flying();
        f.remote_connected = false;
        assert_eq!(
            f.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5),
            Some(SafetyEvent::RemoteLostWait)
        );
        // 等待若干拍（推进计时）
        for _ in 0..100 {
            let _ = f.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5);
        }
        assert!(f.lostlink_timer > 0.0);
        f.remote_connected = true;
        assert_eq!(
            f.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5),
            None
        );
        assert_eq!(f.state, FlightState::Flying, "遥控恢复必须交回 Flying");
        assert_eq!(f.lostlink_timer, 0.0, "恢复后等待计时清零");
        f.remote_connected = false;
        assert_eq!(
            f.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5),
            Some(SafetyEvent::RemoteLostWait)
        );
    }

    /// #15：begin_rth 只接受 LostLinkWait → Rth，其它状态拒绝
    #[test]
    fn begin_rth_only_from_lostlink_wait() {
        let mut f = flying();
        assert!(!f.begin_rth(), "Flying 不能直接 begin_rth");
        assert_eq!(f.state, FlightState::Flying);
        f.remote_connected = false;
        assert_eq!(
            f.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5),
            Some(SafetyEvent::RemoteLostWait)
        );
        assert!(f.begin_rth());
        assert_eq!(f.state, FlightState::Rth);
    }

    /// #43 验收修正：安全链必须覆盖失联自主阶段（LostLinkWait/Rth）。
    /// 原实现只在 Flying 判倾斜/低压/IMU，等待/返航时飞手不在杆，
    /// 保护缺失（验收在仿真上实测 75° 倾斜仍保持等待、电机仍 0.5）。
    #[test]
    fn safety_chain_active_in_autonomous_phases() {
        // 倾斜 → Emergency（等待中）
        let mut f = flying();
        f.remote_connected = false;
        let _ = f.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5);
        assert_eq!(f.state, FlightState::LostLinkWait);
        let ev = f.check_safety(75.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5);
        assert_eq!(ev, Some(SafetyEvent::TiltEmergency));
        assert_eq!(f.state, FlightState::Emergency, "等待期倾斜必须停机");

        // 倾斜 → Emergency（返航中）
        let mut f = flying();
        f.remote_connected = false;
        let _ = f.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5);
        assert!(f.begin_rth());
        let ev = f.check_safety(0.0, 75.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5);
        assert_eq!(ev, Some(SafetyEvent::TiltEmergency));
        assert_eq!(f.state, FlightState::Emergency, "返航期倾斜必须停机");

        // 电池 Critical → Landing（等待中）
        let mut f = flying();
        f.remote_connected = false;
        let _ = f.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5);
        assert_eq!(f.state, FlightState::LostLinkWait);
        let ev = f.check_safety(0.0, 0.0, BatteryStatus::Critical, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5);
        assert_eq!(ev, Some(SafetyEvent::BatteryCriticalLand));
        assert_eq!(f.state, FlightState::Landing, "等待期低压必须转降落");

        // IMU 失效 → Emergency（返航中）
        let mut f = flying();
        f.remote_connected = false;
        let _ = f.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5);
        assert!(f.begin_rth());
        f.imu_ok = false;
        let ev = f.check_safety(0.0, 0.0, BatteryStatus::Ok, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5);
        assert_eq!(ev, Some(SafetyEvent::ImuFaultEmergency));
        assert_eq!(f.state, FlightState::Emergency, "返航期 IMU 失效必须停机");
    }

    #[test]
    fn normal_battery_no_event() {
        let mut f = flying();
        let ev = f.check_safety(5.0, 5.0, BatteryStatus::Warning, CFG_QUAD_MAX_TILT_EMERGENCY, 0.5);
        assert_eq!(ev, None);
        assert_eq!(f.state, FlightState::Flying);
    }

    #[test]
    fn landing_throttle_decays_and_holds_idle() {
        let mut f = flying();
        f.state = FlightState::Landing;
        f.land_throttle = CFG_HOVER_THROTTLE;
        f.begin_landing(CFG_HOVER_THROTTLE);
        f.land_brake_applied = true; // 不考察刹车偏置
        let dt = CFG_CONTROL_DT;
        /* 修后语义：油门递减到下限后保持怠速，不再凭油门判触地 disarm
         * （原缺陷：3s 油门耗尽即空中停桨自由落体） */
        for _ in 0..5000 {
            let thr = f.landing_step(dt);
            assert_eq!(f.state, FlightState::Landing, "油门耗尽不得空中 disarm");
            assert!(thr >= CFG_LANDING_THROTTLE_MIN - 1e-6);
        }
        assert!((f.land_throttle - CFG_LANDING_THROTTLE_MIN).abs() < 1e-6);
    }

    #[test]
    fn landing_timeout_forces_disarm() {
        let mut f = flying();
        f.state = FlightState::Landing;
        f.land_throttle = CFG_HOVER_THROTTLE;
        let dt = CFG_CONTROL_DT;
        let mut frames = (crate::config::CFG_LAND_TIMEOUT_SEC / dt) as usize + 100;
        let mut disarmed = false;
        while frames > 0 {
            frames -= 1;
            let _thr = f.landing_step(dt);
            if f.state == FlightState::Disarmed {
                disarmed = true;
                break;
            }
        }
        assert!(disarmed, "超时必须强制 disarm 兜底");
    }

    #[test]
    fn takeoff_ramp() {
        let mut f = flying();
        f.takeoff_throttle = 0.0;
        let dt = CFG_CONTROL_DT;
        let mut eff = 0.0;
        let frames = (CFG_TAKEOFF_THROTTLE / (CFG_TAKEOFF_RAMP_RATE * dt)) as usize + 10;
        for _ in 0..frames {
            eff = f.takeoff_ramp(0.3, dt);
        }
        /* ramp 达到 0.55 后取 max(user=0.3, 0.55) = 0.55 */
        assert!((eff - CFG_TAKEOFF_THROTTLE).abs() < 1e-4);
    }

    /// #11：状态 LED 三档节奏互不混淆，电池低压对飞手可见。
    #[test]
    fn status_led_rhythms_distinguishable() {
        // 正常: 1s 亮 1s 灭（phase 0-9 亮）
        assert!(status_led_on(true, BatteryStatus::Ok, 0));
        assert!(status_led_on(true, BatteryStatus::Ok, 9));
        assert!(!status_led_on(true, BatteryStatus::Ok, 10));
        assert!(!status_led_on(true, BatteryStatus::Ok, 19));

        // 电池 WARNING: 2.5Hz 双闪（0.2s 亮 0.2s 灭），不再等于正常慢闪
        assert!(status_led_on(true, BatteryStatus::Warning, 0));
        assert!(!status_led_on(true, BatteryStatus::Warning, 2));
        assert!(status_led_on(true, BatteryStatus::Warning, 4));
        assert!(!status_led_on(true, BatteryStatus::Warning, 18));
        // CRIT 同节奏（另有自动降落动作），属"电池问题"同一语义
        assert!(status_led_on(true, BatteryStatus::Critical, 0));
        assert!(!status_led_on(true, BatteryStatus::Critical, 2));

        // IMU 失效: 5Hz 快闪（0.1s 交替），优先级最高
        assert!(status_led_on(false, BatteryStatus::Ok, 0));
        assert!(!status_led_on(false, BatteryStatus::Ok, 1));
        assert!(status_led_on(false, BatteryStatus::Warning, 2));
        assert!(!status_led_on(false, BatteryStatus::Warning, 3));

        // 三档在 phase 1 上互不相同：快闪灭 / 双闪亮 / 慢闪亮
        assert!(!status_led_on(false, BatteryStatus::Ok, 1));
        assert!(status_led_on(true, BatteryStatus::Warning, 1));
        assert!(status_led_on(true, BatteryStatus::Ok, 1));
    }

    /// #13：串口 motor arm 必须走与摇杆解锁同一套安全条件，
    /// 不满足时拒绝并保持 Disarmed。
    #[test]
    fn try_arm_enforces_same_conditions_as_stick_arm() {
        let mut f = FlightManager::new();
        f.imu_ok = true;
        f.remote_connected = true;
        let dt = CFG_CONTROL_DT;
        let _ = dt;

        // IMU 故障 → 拒绝
        f.imu_ok = false;
        assert_eq!(
            f.try_arm(0.0, BatteryStatus::Ok),
            ArmResult::Rejected(ArmRejectReason::ImuFault)
        );
        assert_eq!(f.state, FlightState::Disarmed);
        f.imu_ok = true;

        // 遥控未连接 → 拒绝
        f.remote_connected = false;
        assert_eq!(
            f.try_arm(0.0, BatteryStatus::Ok),
            ArmResult::Rejected(ArmRejectReason::RemoteLost)
        );
        assert_eq!(f.state, FlightState::Disarmed);
        f.remote_connected = true;

        // 电池 Critical → 拒绝
        assert_eq!(
            f.try_arm(0.0, BatteryStatus::Critical),
            ArmResult::Rejected(ArmRejectReason::BatteryCritical)
        );
        assert_eq!(f.state, FlightState::Disarmed);

        // 机体不水平 → 拒绝（10° 门槛）
        assert_eq!(
            f.try_arm(CFG_PREFLIGHT_LEVEL_DEG + 1.0, BatteryStatus::Ok),
            ArmResult::Rejected(ArmRejectReason::Tilted)
        );
        assert_eq!(f.state, FlightState::Disarmed);

        // 全部满足 → 解锁
        assert_eq!(f.try_arm(2.0, BatteryStatus::Ok), ArmResult::Armed);
        assert_eq!(f.state, FlightState::Armed);

        // 已 Armed 再 arm → 拒绝（不做隐式状态跳转）
        assert_eq!(
            f.try_arm(0.0, BatteryStatus::Ok),
            ArmResult::Rejected(ArmRejectReason::NotDisarmed)
        );
        assert_eq!(f.state, FlightState::Armed);
    }

    fn arm_takeoff_land_sequence() {
        let mut f = FlightManager::new();
        f.imu_ok = true;
        f.remote_connected = true;
        f.rc = RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 0.0, yaw: -1.0 };
        /* 未满时间不解锁 */
        assert_eq!(f.handle_sticks(1000, 2.0, BatteryStatus::Ok), None);
        assert_eq!(f.state, FlightState::Disarmed);
        /* 满 3s 解锁 */
        assert_eq!(
            f.handle_sticks(3100, 2.0, BatteryStatus::Ok),
            Some(FlightEvent::Armed)
        );
        assert_eq!(f.state, FlightState::Armed);
        /* 油门高位起飞 */
        f.rc.throttle = 0.5;
        assert_eq!(
            f.handle_sticks(0, 2.0, BatteryStatus::Ok),
            Some(FlightEvent::Takeoff)
        );
        assert_eq!(f.state, FlightState::Flying);
        /* 油门空闲降落 */
        f.rc.throttle = 0.05;
        assert_eq!(
            f.handle_sticks(0, 2.0, BatteryStatus::Ok),
            Some(FlightEvent::Landing)
        );
        assert_eq!(f.state, FlightState::Landing);
    }

    #[test]
    fn arm_rejected_tilt() {
        let mut f = FlightManager::new();
        f.imu_ok = true;
        f.remote_connected = true;
        f.rc = RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 0.0, yaw: -1.0 };
        assert_eq!(
            f.handle_sticks(3100, 15.0, BatteryStatus::Ok),
            Some(FlightEvent::ArmRejectedTilt)
        );
        assert_eq!(f.state, FlightState::Disarmed);
    }

    #[test]
    fn arm_rejected_battery_critical() {
        let mut f = FlightManager::new();
        f.imu_ok = true;
        f.remote_connected = true;
        f.rc = RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 0.0, yaw: -1.0 };
        assert_eq!(f.handle_sticks(3100, 2.0, BatteryStatus::Critical), None);
        assert_eq!(f.state, FlightState::Disarmed);
    }

    #[test]
    fn disarm_stick() {
        let mut f = FlightManager::new();
        f.imu_ok = true;
        f.remote_connected = true;
        f.state = FlightState::Armed;
        f.rc = RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 0.0, yaw: 1.0 };
        assert_eq!(
            f.handle_sticks(0, 2.0, BatteryStatus::Ok),
            Some(FlightEvent::Disarmed)
        );
        assert_eq!(f.state, FlightState::Disarmed);
    }

    #[test]
    fn emergency_clear() {
        let mut f = FlightManager::new();
        f.state = FlightState::Emergency;
        f.rc = RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 1.0, yaw: -1.0 };
        /* 未满 2s 不恢复 */
        assert!(!f.handle_emergency_clear(1000));
        assert_eq!(f.state, FlightState::Emergency);
        /* 满 2s 恢复 */
        assert!(f.handle_emergency_clear(2100));
        assert_eq!(f.state, FlightState::Disarmed);
    }
}
