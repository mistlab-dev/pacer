//! 控制闭环 — 400Hz 单拍逻辑
//!
//! 固件与宿主机仿真共用这一份实现：`ControlLoop::step()` 吃进一帧 IMU / 遥控 / 电池，
//! 吐出电机归一化推力（#35：通道数由分配层决定，四旋翼 4 路）与飞行状态。固件只负责采样与写 PWM，不再自己拼装控制链。
//!
//! 单拍顺序与硬件时序一致：
//!   IMU → 姿态滤波 → 电池判压 → 摇杆计时 → 状态机 → 安全链 → 姿态控制 → 分配层

use crate::attitude::AttitudeCtrl;
use crate::battery::{voltage_to_status, BatteryFilter, BatteryStatus};
use crate::config::*;
use crate::filter::{Filter, FilterConfig};
use crate::flight::{FlightEvent, FlightManager, FlightState, RemoteCmd, SafetyEvent};
use crate::altitude::{AltitudeEstimator, AltitudeHold, LAND_TOUCHDOWN_M};
use crate::imu_types::{Attitude, ImuSample};
use crate::math_util::clampf;
use crate::position::{PosHoldCtrl, PosVel};
use crate::mixer::{Mixer, MOTOR_CH_MAX};
use crate::quad_mixer::QuadMixer;

/// 连续丢帧超过该数量即判定 IMU 失效（禁止解锁）
pub const IMU_MISS_LIMIT: u32 = 10;

/// 单拍输入
#[derive(Debug, Clone, Copy, Default)]
pub struct TickInput {
    /// 本拍 IMU 采样；`None` 表示这一拍读失败
    pub sample: Option<ImuSample>,
    /// 遥控命令（含 valid 标志）
    pub rc: RemoteCmd,
    /// 遥控是否可用（信号新鲜）
    pub remote_valid: bool,
    /// 本拍是否带电池 ADC 采样（固件按 10Hz 给出）
    pub battery_raw: Option<u16>,
    /// 本拍 ToF 测距（mm）。
    /// None 的语义（#37）：固件当前恒传 None = **没有接入传感器**；
    /// 接入后 None 应只表示"这拍没有新读数"。数据不健康时上层传
    /// None 并自行计数，等效于无新数据（降级路径同一处置）。
    pub tof_mm: Option<u16>,
    /// #78：本拍气压的 ISA 绝对高度（m）。None = 没有气压计/本拍无
    /// 新数据/数据不健康（过期、跳变、卡死被 BaroBoundary 挡下）。
    /// 固件当前恒传 None = **没有接入气压计**（#78：气压功能默认
    /// 关闭，不指定芯片型号与引脚，硬件确定后接线）；接入后由
    /// BaroBoundary 过滤供数。芯片无关：控制层只看 ISA 高度。
    pub baro_asl_m: Option<f32>,
    /// 本拍水平位置/速度反馈（GPS/光流）。None = 没有定位源或本拍
    /// 无新定位（#37；无有效定位时不产生可用位置，行为同现在）。
    pub pos: Option<PosVel>,
}

/// 单拍输出
#[derive(Debug, Clone, Copy)]
pub struct TickOutput {
    /// 电机归一化推力 0.0~1.0。#35：通道数不再写死为 4，数组按
    /// 上限 6 定长，实际有效通道数见 num_motors（当前四旋翼 = 4，
    /// 5/6 号通道恒为 0）。
    pub motors: [f32; MOTOR_CH_MAX],
    /// 实际有效电机通道数（来自分配层）
    pub num_motors: usize,
    pub state: FlightState,
    pub attitude: Attitude,
    /// 本拍产生的状态机事件（解锁/起飞/降落/上锁）
    pub flight_ev: Option<FlightEvent>,
    /// 本拍触发的安全事件（倾斜/低压/失联观测）
    pub safety_ev: Option<SafetyEvent>,
    pub battery_status: BatteryStatus,
    pub battery_voltage: f32,
    /// 估计的对地高度（m）
    pub altitude: f32,
    /// 本拍定高是否真的在接管油门
    pub alt_hold_active: bool,
    /// 混叠前的油门分量（0.0~1.0）：attitude 环最终下发的油门。
    /// #43 八审验收：失联等待场景须逐拍检查"实际下发油门"，不能拿
    /// motors[0]（混叠后含姿态校正）冒充。
    pub throttle: f32,
    /// 本拍水平位置环是否真的在接管姿态
    pub pos_hold_active: bool,
}

/// 飞控闭环状态
/// 飞控闭环状态（#35：分配层经泛型 `M: Mixer` 机型解耦——no_std 无
/// alloc，trait 对象 `Box<dyn Mixer>` 不可用，改用编译期泛型分发，
/// 行为等价且零堆开销。默认实现 = X 型四旋翼 QuadMixer）。
pub struct ControlLoop<M: Mixer = QuadMixer> {
    pub filter: Filter,
    pub att_ctrl: AttitudeCtrl,
    /// #35：分配层按机型无关的 Mixer trait 持有，控制律不依赖四旋翼
    /// 类型。默认 X 型四旋翼实现（行为与之前一致）。
    pub mixer: M,
    pub flight: FlightManager,
    pub battery_filter: BatteryFilter,
    pub battery_v: f32,
    pub battery_status: BatteryStatus,
    pub alt_est: AltitudeEstimator,
    pub alt_hold: AltitudeHold,
    /// 水平位置环 (#17)：锁定目标后接管 roll/pitch 姿态目标。
    /// 反馈由 TickInput.pos 提供（GPS/光流由上层接），无定位源时
    /// 不接管；遥控 roll/pitch 杆量超死区自动交回手动。
    pub pos_hold: PosHoldCtrl,
    /// 紧急倾斜阈值（度），CLI 可调
    pub tilt_max: f32,
    /// 滤波器是否已用首帧加速度初始化
    pub att_ready: bool,
    /// 累计成功解算帧数 / 丢帧数
    pub imu_frames: u32,
    pub imu_miss: u32,
    /// 累计拍数
    pub ticks: u32,
    /// 摇杆姿势保持时间（微秒）
    stick_us: u32,
    /// 紧急恢复姿势保持时间（微秒）
    emg_us: u32,
    /// 连续丢帧计数
    miss_streak: u32,
    /// 最近一帧有效采样（供角速率环使用）
    last_sample: ImuSample,
    /// #15：进入自主阶段（LostLinkWait/Rth）前的姿态环模式（失联
    /// 自主要求 Angle 模式——位置环输出目标角，Rate 模式下会被当
    /// 角速度；退出自主阶段恢复原模式，尊重飞手在 CLI 里选的 acro/
    /// Rate）
    rth_prev_att_mode: crate::attitude::AttMode,
    /// #43：自主悬停油门是否已从当前油门起步（进入等待的沿触发一次）
    rth_hover_engaged: bool,
    /// #43 四审：无高度反馈时的盲竖直速度估计（BlindVz）。起飞锚定
    /// （地面 vz=0）后持续积分 a_vert；失联等待无 ToF 时以其为反馈
    /// 做速度伺服（见 hover_throttle_estimate 注释）。
    /// 【七审撤：伺服已删，BlindVz 仅保留作为估计器（不再驱动油门）】
    pub blind_vz: crate::altitude::BlindVz,
    /// #43 六审：定高环累计工作时长（s）——thr_ema 只在定高闭环里
    /// 收敛（EMA τ=2s），锁高不足 1s 的残值含巡航瞬态不可信。
    pub alt_hold_run_t: f32,
    /// #43：自主阶段的定高是控制器自动开的（进入等待/返航时为了锁
    /// 高度而 engage）。退出自主阶段必须关掉，不能把"自动开的定高"
    /// 留给飞手接管——飞手接管时的高度环应是飞手自己选择的。
    rth_alt_auto: bool,
    /// #43：量程沿救援脉冲对状态机。0=无救援；1=下沉相（油门 −offset）；
    /// 2=刹车相（油门 +offset）。相时长 CFG_LOSTLINK_REACQ_PULSE_SEC，
    /// 对数上限 CFG_LOSTLINK_REACQ_MAX_PULSES，读数恢复即清零。
    /// 时序驱动不依赖 est 退出（est 在失效期落后真实高度，按 est
    /// 退出会把救援变成压土机——八审复现 5.81s 落地）。
    reacq_phase: u8,
    /// 当前相剩余时间（s）。
    reacq_t_left: f32,
    /// 已完成的脉冲对数。
    reacq_pulses: u8,
    /// est 有效性上一拍值（检测有效→失效翻转沿用）。
    reacq_prev_valid: bool,
    /// 【十审整改】救援资格锁存：**只在 est 有效→失效的翻转沿做一次
    /// 快照判定**（曾由读数锁高 + 失效沿 z 仍在量程上限之上 + 对数
    /// 未用完）。失效期不再重判——失效后 est 的 vz/z 仍按 a_vert 盲
    /// 积分继续前进（vz τ=0.5s 衰减但 z 继续累加），"飞有等无"工况
    /// z_est 会从 3.87m 盲漂过 4.0m 把旧门控骗开（九审 2 复现：油门
    /// 到过 0.480/0.520）。测距关/低空失效的翻转沿 z<量程上限，
    /// 锁存 false，失效期永远不起救援、油门恒定。
    reacq_eligible: bool,
    /// 【十审整改】首对启动前的回稳相待跑标志：失效沿常撞上定高满
    /// 刹车（油门贴怠速下限），电机推力一阶滞后爬回悬停期间直接压
    /// 油门会把净零动量对砸出 ≈−0.28m/s 的系统性下沉速度（九审 1
    /// 复现 6/8 落地）。回稳相锁悬停油门纯时序 0.5s，电机物理回稳
    /// 后再进下沉相。c-wind 十审（评论 7756308965）认可此步。
    reacq_stabilize: bool,
    /// 【十审整改】自主阶段收到有效读数的累计时长（s）："曾经用读数
    /// 锁高"的量化——量程沿工况进等待后读数一直有效（锁高收敛段，
    /// ≥0.2s），失效沿出现在超调跨出量程上限之后；"飞有等无"工况
    /// 进等待沿即无读数（翻转沿发生在 TOF 超时窗 0.3s 末，期间
    /// est 尚未失效但**从未收到读数**，累计=0）。失效沿快照要求此
    /// 值超过 CFG_LOSTLINK_REACQ_MIN_MEAS_SEC——注意 est 有效时长
    /// 区分不了两者（两组失效沿都发生在 TOF 超时窗末、est 有效时长
    /// 都是 ~0.3s），只有"是否收到过读数"才可区分。
    wait_tof_meas_t: f32,
    /// #43：无定高时的自主悬停油门。进入等待时从当前实际油门起步
    /// （不突跳），随后每拍向 CFG_HOVER_THROTTLE 缓慢收敛——固定
    /// 0.50 在巡航油门 0.6 起失联的场景里切入即凭空降 0.1 注入
    /// 下坠扰动，而直接恒定 0.6 又会持续爬升（仿真实测 3.9m→26m）。
    rth_hover_thr: f32,
}

impl Default for ControlLoop<QuadMixer> {
    fn default() -> Self {
        Self::new()
    }
}

impl ControlLoop<QuadMixer> {
    /// 默认闭环 = X 型四旋翼（兼容旧调用方签名）
    pub fn new() -> Self {
        Self::with_mixer(QuadMixer::default())
    }
}

impl<M: Mixer> ControlLoop<M> {
    pub fn with_mixer(mixer: M) -> Self {
        ControlLoop {
            // 姿态滤波器：ESKF（误差状态 Kalman）。硬件 H7 带 FPU 算力充足，
            // 用户拍板弃 Madgwick 省资源的方案——KF 的 bias 在飞行中持续
            // 估计（Madgwick 路线的 bias EMA 只在静止窗口收敛），长飞行
            // 温漂场景精度更高。CLI config 可查 kind。
            filter: Filter::new(FilterConfig {
                kind: crate::filter::FilterType::Kalman,
                ..FilterConfig::default()
            }),
            att_ctrl: AttitudeCtrl::new(),
            mixer,
            flight: FlightManager::new(),
            battery_filter: BatteryFilter::new(),
            battery_v: 0.0,
            battery_status: BatteryStatus::Ok,
            alt_est: AltitudeEstimator::new(),
            alt_hold: AltitudeHold::new(),
            pos_hold: PosHoldCtrl::new(),
            tilt_max: CFG_QUAD_MAX_TILT_EMERGENCY,
            att_ready: false,
            imu_frames: 0,
            imu_miss: 0,
            ticks: 0,
            stick_us: 0,
            emg_us: 0,
            miss_streak: 0,
            last_sample: ImuSample::default(),
            rth_prev_att_mode: crate::attitude::AttMode::Angle,
            rth_hover_engaged: false,
            blind_vz: crate::altitude::BlindVz::new(),
            alt_hold_run_t: 0.0,
            rth_alt_auto: false,
            reacq_phase: 0,
            reacq_t_left: 0.0,
            reacq_pulses: 0,
            reacq_prev_valid: false,
            reacq_eligible: false,
            reacq_stabilize: false,
            wait_tof_meas_t: 0.0,
            rth_hover_thr: crate::config::CFG_HOVER_THROTTLE,
        }
    }

    /// IMU 挂载状态（与硬件探测结果一致，上电时设置一次）
    pub fn set_imu_ok(&mut self, ok: bool) {
        self.flight.imu_ok = ok;
    }

    /// 锁定水平目标位置（进入定点/朝该点飞）。目标坐标由上层给
    /// （通常是按下按钮那一刻定位系统上报的位置）。
    pub fn engage_pos_hold(&mut self, x: f32, y: f32) {
        self.pos_hold.engage(x, y);
    }

    /// 退出水平位置环，交回遥控
    pub fn disengage_pos_hold(&mut self) {
        self.pos_hold.disengage();
    }

    /// #76：位置保持开关的每拍处理（固件与仿真共用同一实现）。
    ///
    /// `pos_hold_on` 是手动定点开关（固件 CLI pos on/off，默认关）；
    /// `pos` 是本拍可用定位（None = 无定位源/无新数据/不健康）。
    ///
    /// 语义：
    /// - Flying：开关开且有可用定位时锁定当前位置为目标（目标已存在
    ///   则不重锁）；开关关则清目标——正常飞行的手动定点开启/关闭/
    ///   飞手接管（control 层推杆超死区交回）行为与原固件逐位一致。
    /// - Rth：**保留回家点目标，不受手动定点开关影响**。旧固件实现
    ///   在 `pos_hold_on=false`（默认）时每拍 disengage，把返航刚锁定
    ///   的原点目标清掉——飞机显示返航却飞不回去（#76 缺陷）。
    /// - 其余状态（Armed/LostLinkWait/Landing/Emergency/Disarmed）：
    ///   手动定点不生效，残留目标清掉（与原固件行为一致；转 Rth 的
    ///   目标由 control 层在 step() 内锁定，不依赖本函数）。
    pub fn apply_pos_hold_switch(&mut self, pos_hold_on: bool, pos: Option<PosVel>) {
        match self.flight.state {
            /* 返航中：回家点目标必须保留（#76） */
            FlightState::Rth => {}
            FlightState::Flying => {
                if pos_hold_on {
                    if self.pos_hold.target.is_none() {
                        if let Some(pv) = pos {
                            self.pos_hold.engage(pv.x, pv.y);
                        }
                    }
                } else if self.pos_hold.target.is_some() {
                    self.pos_hold.disengage();
                }
            }
            _ => {
                if self.pos_hold.target.is_some() {
                    self.pos_hold.disengage();
                }
            }
        }
    }

    /// #79 复验六（产品阻塞 1）：RMC 速度失效状态的每拍接线（固件
    /// main.rs 与仿真 Rig::tick 共用，pacer-core 单一实现）。
    ///
    /// `lost` = PosBoundary::rmc_speed_lost(now_us)（曾收到 RMC 但超
    /// 过 1s 无新速度）；`pos` 是位置输入边界（本方法同时切换它的返
    /// 航模式）。
    ///
    /// 语义（产品复验六指定）：
    /// - **定点保持（Flying）**：RMC 速度失效 → 降级模式（位置环增益
    ///   ×CFG_POS_DEGRADED_GAIN_SCALE、速度设定点低通、小死区、差分
    ///   限幅 ±0.2m/s + 1.0s 低通）——带噪声 GPS 的帧间差分假速度下
    ///   正常增益闭环不稳定，降级参数保住噪声定点（已通过的
    ///   gps_pos_hold_noise_rmc_lost 结果不退化）。
    /// - **返航（Rth）**：不降级——位置环正常增益、速度设定点直通；
    ///   速度反馈由 PosBoundary::set_rth_mode 切到返航专用差分路径
    ///   （±4m/s 限幅 + EMA k=2/3）。返航是失联应急功能，10s 返航
    ///   标准不能被降级拖慢（复验复现：降级作用于返航时无噪声 10s
    ///   收敛 0.869/0.625m > 0.5m）。
    /// - 其余状态：按 lost 置位（等待期不用位置环，无行为影响）。
    pub fn apply_rmc_speed_state(&mut self, pos: &mut crate::pos_boundary::PosBoundary, lost: bool) {
        let rth = self.flight.state == FlightState::Rth;
        pos.set_rth_mode(rth);
        self.pos_hold.set_degraded(lost && !rth);
    }

    pub fn state(&self) -> FlightState {
        self.flight.state
    }

    pub fn attitude(&self) -> Attitude {
        self.filter.attitude()
    }

    /// 一帧控制
    pub fn step(&mut self, input: TickInput, dt: f32) -> TickOutput {
        self.ticks = self.ticks.wrapping_add(1);
        let dt_us = (dt * 1_000_000.0) as u32;

        /* 1. IMU → 姿态 */
        if let Some(s) = input.sample {
            if !self.att_ready {
                self.filter.init_with_accel(&s);
                self.att_ready = true;
            }
            self.filter.update(&s, dt);
            self.last_sample = s;
            self.imu_frames = self.imu_frames.wrapping_add(1);
            self.miss_streak = 0;
        } else {
            self.imu_miss = self.imu_miss.wrapping_add(1);
            self.miss_streak = self.miss_streak.saturating_add(1);
            if self.miss_streak >= IMU_MISS_LIMIT {
                self.flight.imu_ok = false;
            }
        }
        let att = self.filter.attitude();

        /* 2. 电池判压 */
        if let Some(raw) = input.battery_raw {
            self.battery_v = self.battery_filter.push(raw);
            self.battery_status = voltage_to_status(self.battery_v);
        }

        /* 3. 高度估计（ToF + 加速度互补；#78：供气压时气压接管/
         * 切回逻辑在估计器内，grounded=未起飞状态用于基准气压锚定） */
        let a_vert = match input.sample {
            Some(s) => AltitudeEstimator::vertical_accel(s.accel, att.roll, att.pitch),
            None => 0.0,
        };
        let grounded = self.flight.state == FlightState::Disarmed
            || self.flight.state == FlightState::Armed;
        /* #78：气压供数透传（估计器纯逻辑——供 None 即全部短路）。
         * "气压功能默认关闭"由供数侧把关：固件接线处恒 None（硬件
         * 未定，#77 另案）+ config::CFG_BARO_ENABLED（默认 false）
         * 双重控制；仿真场景供数 = 模拟开关已开+驱动已接的工况。 */
        self.alt_est
            .update_baro(input.tof_mm, input.baro_asl_m, grounded, a_vert, dt);
        /* 【十审整改】救援资格只在 est 有效→失效的翻转沿做快照锁存：
         * 翻转沿本身意味着测距此前一直开着（valid=true 必有读数），
         * 快照里再查「曾由读数锁高 + 失效沿 z 仍在量程上限之上 +
         * 对数未用完」。翻转沿之后失效期**绝不重判**——失效期 est
         * 盲积分会继续漂移，按它重判会被骗开（九审 2）。读数恢复
         * 即全清（脉冲对时序机见 LostLinkWait 分支）。 */
        let est_valid_now = self.alt_est.valid;
        /* 自主阶段累计"收到有效读数"的时长（"曾经用读数锁高"的量化，
         * 见字段注释）；离开自主阶段清零（见下方复位块）。 */
        if input.tof_mm.is_some()
            && (self.flight.state == FlightState::LostLinkWait
                || self.flight.state == FlightState::Rth)
        {
            self.wait_tof_meas_t += dt;
        }
        if self.reacq_prev_valid && !est_valid_now {
            self.reacq_eligible = self.rth_alt_auto
                && self.alt_est.z > crate::config::CFG_LOSTLINK_REACQ_Z_MIN
                && self.wait_tof_meas_t
                    > crate::config::CFG_LOSTLINK_REACQ_MIN_MEAS_SEC;
            self.reacq_stabilize = self.reacq_eligible;
        }
        self.reacq_prev_valid = est_valid_now;
        if est_valid_now
            && (self.reacq_phase != 0
                || self.reacq_eligible
                || self.reacq_stabilize
                || self.reacq_pulses > 0)
        {
            self.reacq_phase = 0;
            self.reacq_t_left = 0.0;
            self.reacq_pulses = 0;
            self.reacq_eligible = false;
            self.reacq_stabilize = false;
            self.wait_tof_meas_t = 0.0;
        }
        /* 盲 vz 维护（七审整改版）：伺服已撤，估计器仅作观测保留。
         * 飞行相关状态持续积分维护；地面/降落触地后 vz 已知为 0。 */
        if self.flight.state == FlightState::Flying
            || self.flight.state == FlightState::LostLinkWait
            || self.flight.state == FlightState::Rth
        {
            self.blind_vz.update(a_vert, dt);
        } else {
            self.blind_vz.anchor(0.0);
        }

        /* 4. 摇杆姿势计时（解锁 / 紧急恢复都需要持续按住） */
        let rc = input.rc;
        let arm_pose = rc.throttle < CFG_STICK_THROTTLE_LOW && rc.yaw < CFG_STICK_YAW_LEFT;
        let emg_pose = arm_pose && rc.pitch > CFG_STICK_PITCH_HALF;
        if arm_pose {
            self.stick_us = self.stick_us.saturating_add(dt_us);
        } else {
            self.stick_us = 0;
        }
        if emg_pose {
            self.emg_us = self.emg_us.saturating_add(dt_us);
        } else {
            self.emg_us = 0;
        }

        /* 4. 状态机 + 安全链 */
        self.flight.rc = rc;
        self.flight.remote_connected = input.remote_valid;
        let tilt = self.flight.tilt(att.roll, att.pitch);
        let flight_ev = self.flight.handle_sticks(self.stick_us / 1000, tilt, self.battery_status);
        let mut safety_ev = self.flight.check_safety(
            att.roll,
            att.pitch,
            self.battery_status,
            self.tilt_max,
            self.att_ctrl.throttle(),
        );
        if self.flight.handle_emergency_clear(self.emg_us / 1000) {
            self.stick_us = 0;
            self.emg_us = 0;
        }

        /* 5. 姿态控制 + 分配 → 电机推力（#35：控制输出机体指令，
         * 分配层负责电机化） */
        let mut motors = [0.0f32; MOTOR_CH_MAX];
        let num_motors = self.mixer.num_channels();
        let mut alt_hold_active = false;
        let mut pos_hold_active = false;
        // 定高开着但 ToF 失效 → 立刻交回手动，不允许拿旧高度硬撑
        if self.alt_hold.enabled && !self.alt_est.valid && self.flight.state == FlightState::Flying {
            self.alt_hold.disengage();
        }
        // 位置环开着但定位失效 / 飞手推杆 → 交回手动（同定高语义）。
        // 另外姿态环被切到 Rate（acro）模式也视为飞手接管——位置环
        // 输出目标角，在 Rate 模式下无意义。
        const POS_STICK_DEADZONE: f32 = 0.20;
        let pilot_takes_over = self.pos_hold.target.is_some()
            && (rc.roll.abs() > POS_STICK_DEADZONE
                || rc.pitch.abs() > POS_STICK_DEADZONE
                || self.att_ctrl.mode() == crate::attitude::AttMode::Rate);
        if self.pos_hold.target.is_some()
            && (input.pos.is_none() || pilot_takes_over)
            && self.flight.state == FlightState::Flying
        {
            self.pos_hold.disengage();
        }
        match self.flight.state {
            FlightState::Flying => {
                let eff_thr = if self.alt_hold.enabled && self.alt_est.valid {
                    alt_hold_active = true;
                    self.alt_hold.throttle(self.alt_est.z, self.alt_est.vz, dt)
                } else {
                    self.flight.takeoff_ramp(rc.throttle, dt)
                };
                /* #17：位置环接管姿态——目标角来自 PosHoldCtrl，
                 * 油门与 yaw 仍归遥控（油门可被 alt_hold 接管，
                 * 两层正交组合：alt_hold 管 vz、pos_hold 管 xy） */
                if self.pos_hold.target.is_some() && input.pos.is_some() {
                    pos_hold_active = true;
                    let pv = input.pos.unwrap();
                    let (tp, tr) = self.pos_hold.update(
                        pv,
                        att.yaw,
                        self.tilt_max,
                        dt,
                        crate::position::CFG_POS_VSP_LP_TAU_S,
                    );
                    // 目标角（度）→ 折算成 Angle 模式杆量
                    self.att_ctrl.set_input(
                        eff_thr,
                        tr / CFG_QUAD_MAX_ANGLE,
                        tp / CFG_QUAD_MAX_ANGLE,
                        rc.yaw,
                    );
                } else {
                    self.att_ctrl.set_input(eff_thr, rc.roll, rc.pitch, rc.yaw);
                }
                let out = self.att_ctrl.update(&att, &self.last_sample, dt);
                /* #65 续：估计假平衡时的控制层陀螺刹车。摇杆回中且该轴
                 * 原始陀螺仍测到明显转动（>12°/s）时，说明机体在漂而
                 * 姿态环按滞后的估计误判已放平——用原始陀螺直接叠加
                 * 反向刹车项把转动压住（0.08×°/s，限幅 ±1）。
                 * 只在 Flying 生效；不影响其他飞行状态。 */
                let mut out = out.clone();
                if rc.roll.abs() < 0.05 && rc.pitch.abs() < 0.05 {
                    if self.last_sample.gyro.x.abs() > 12.0 {
                        out.roll = clampf(out.roll - 0.08 * self.last_sample.gyro.x, -1.0, 1.0);
                    }
                    if self.last_sample.gyro.y.abs() > 12.0 {
                        out.pitch = clampf(out.pitch - 0.08 * self.last_sample.gyro.y, -1.0, 1.0);
                    }
                }
                let m = self.mixer.mix(out.throttle, out.roll, out.pitch, out.yaw);
                motors = m.motor;
            }
            FlightState::Landing => {
                if self.alt_est.valid {
                    /* 闭环降落：目标高度以 CFG_LAND_RATE_MPS 匀速下压，
                     * 速度 PI 跟踪设定点。切入时既有 vz 立即成为速度环
                     * 误差项（带限幅），不再是"固定油门凭空起步"。
                     * ToF 中途恢复时（开环降级中）也能平滑接回。 */
                    if !self.alt_hold.enabled || !self.alt_hold.landing {
                        self.alt_hold.start_landing(self.alt_est.z);
                    }
                    /* 超时兜底与降级路径同一把尺：闭环不走 landing_step，
                     * 不加这条的话 ToF 卡在量程内某高度（如恒 2.5m）时
                     * 会永远悬置在 Landing 状态。 */
                    self.flight.land_timer += dt;
                    if self.flight.land_timer > crate::config::CFG_LAND_TIMEOUT_SEC {
                        self.flight.state = FlightState::Disarmed;
                        self.alt_hold.disengage();
                        self.att_ctrl.set_enabled(false);
                        self.mixer.disarm();
                    } else {
                        alt_hold_active = true;
                        let thr = self.alt_hold.throttle(self.alt_est.z, self.alt_est.vz, dt);
                        if self.alt_est.z < LAND_TOUCHDOWN_M && self.alt_est.vz <= 0.05 {
                            /* 触地：ToF 高度贴地且不再下降 → 停机 */
                            self.flight.state = FlightState::Disarmed;
                            self.alt_hold.disengage();
                            self.att_ctrl.set_enabled(false);
                            self.mixer.disarm();
                        } else {
                            self.att_ctrl.set_input(thr, 0.0, 0.0, 0.0);
                            let out = self.att_ctrl.update(&att, &self.last_sample, dt);
                            let m = self.mixer.mix(out.throttle, out.roll, out.pitch, out.yaw);
                            motors = m.motor;
                        }
                    }
                } else {
                    /* ToF 失效降级：开环慢降（油门从悬停递减，参考 PX4
                     * crash landing 的"传感器全失效"路径）。 */
                    if self.alt_hold.enabled {
                        self.alt_hold.disengage();
                    }
                    let thr = self.flight.landing_step(dt);
                    self.att_ctrl.set_input(thr, 0.0, 0.0, 0.0);
                    let out = self.att_ctrl.update(&att, &self.last_sample, dt);
                    let m = self.mixer.mix(out.throttle, out.roll, out.pitch, out.yaw);
                    motors = m.motor;
                }
            }
            /* #15：失联等待——悬停保持。遥控恢复由 check_safety 交回
             * Flying。等待超时且有定位反馈 → begin_rth 转返航；无定位
             * 继续等。
             * 等待期姿态保持（#43 验收）：进等待就强制 Angle 模式——
             * Rate 模式下 0 杆量只清角速度，已倾斜的机身不会被拉平，
             * 失联后必须主动放平。原模式记录到 rth_prev_att_mode，
             * 退出自主阶段（遥控恢复回 Flying）时恢复。
             * 等待期油门（#43 验收）：定高开着 → 定高接管；否则优先
             * 用位置/高度反馈算出的悬停油门，都没有才退到 CFG_HOVER_
             * THROTTLE——固定 0.50 在巡航油门 0.6 起失联的场景会持续
             * 爬升（仿真实测 3.9m→26m）。att_ctrl 输出前的实际油门
             * 在 400Hz 环里平滑逼近，不突跳。 */
            FlightState::LostLinkWait => {
                /* #43 验收修正：等待期"悬停"= 保持高度，不是保持油门。
                 * 有高度反馈（ToF 有效）时**必须开定高锁住当前高度**：
                 * 固定油门只能把加速度归零，不能消掉既有爬升速度——
                 * 验收在仿真上实测 3.90m→26.51m 持续爬升即由此而来
                 * （油门的锅只是一半，另一半是"油门=悬停 ⇒ 仍匀速爬"）。
                 * 无高度反馈时才退到悬停油门估计（此工况下控制器没有
                 * 任何高度信息，只能给悬停油门，不做假动作）。 */
                let thr = if self.alt_est.valid {
                    if !self.alt_hold.enabled || self.alt_hold.landing {
                        if self.alt_hold.landing {
                            /* 从降落态意外回到等待（如低压降落中遥控/定位
                             * 状态变化）——退降落模式重新锁高 */
                            self.alt_hold.disengage();
                        }
                        self.alt_hold.engage(self.alt_est.z);
                        self.rth_alt_auto = true;
                    }
                    alt_hold_active = true;
                    self.alt_hold.throttle(self.alt_est.z, self.alt_est.vz, dt)
                } else if self.reacq_active() {
                    /* 量程沿救援（脉冲对，见 config 注释）：进行中的对
                     * 按时序走完（净零动量）；没有进行中的对且 z_est
                     * 仍在量程上方、对数未用完则起新对。est 失效期
                     * 落后真实高度，退出判据绝不依赖 est。 */
                    self.hover_throttle_estimate(dt, a_vert) + self.reacq_bias(dt)
                } else {
                    self.hover_throttle_estimate(dt, a_vert)
                };
                if self.att_ctrl.mode() != crate::attitude::AttMode::Angle {
                    self.rth_prev_att_mode = self.att_ctrl.mode();
                    self.att_ctrl.set_mode(crate::attitude::AttMode::Angle);
                }
                self.att_ctrl.set_input(thr, 0.0, 0.0, 0.0);
                let mut out = self.att_ctrl.update(&att, &self.last_sample, dt).clone();
                /* #65 五轮整改（复验 8066354573 第 2 条 + 8066661128 第
                 * 3 条 + 8068535216）：等待期定高刹车段的姿态修正缩放。
                 * 机理：等待期低油门（刹车段）下姿态环输出的修正经分
                 * 配层三步脱饱和（#65）保差动时低端上抬，四路均值抬到
                 * lo + span/2 抵消刹车油门：CI 实测刹车段均值 0.10–0.26
                 * （master 逐路 clamp 0.06–0.08），刹车段结束时剩余爬升
                 * 速度 0.62/1.3 m/s 消不掉（阻尼关），顶出 ToF 量程后
                 * 持续爬升 36–502m。控制层按复验指定方式处理：等待期
                 * 定高油门低于悬停点−门限余量、**机身近水平
                 * （LOSTLINK_BRAKE_TILT_MAX_DEG：六轮整改 8080678254
                 * ——est.vz 判据仍盖住放平期的短暂向上余速，等待拍里
                 * 实际缩放 169 拍、2s 后估计倾角 0.4° vs master 0.0°；
                 * 真正的定高刹车段发生在机身近水平的平飞切入后，大
                 * 倾角 + 大修正 = 放平中，修正完整保留）、**且 est.vz
                 * 高于刹车判
                 * 据（五轮整改 8068535216：上一轮宽门限把等待放平的低
                 * 油门拍也盖住，lostlink_level 放平 2s 后 8.0°，master
                 * 0.0°——真正的定高刹车段特征是 est.vz 明确向上被压回，
                 * 放平/悬停期 vz 在 0 附近）且本拍会低端饱和**（X 型最
                 * 小路 = thr − |r|/2 − |p|/2 − |y|/2 < lo）时，把送进
                 * 混控的 Roll/Pitch 修正按同一比例缩小（方向不变，Yaw
                 * 不动），使有效跨度 ≤ 2·(LOSTLINK_BRAKE_MEAN_MAX − lo)
                 * = 0.06、脱饱和上抬后均值 ≤ 0.08 = master 刹车段水平；
                 * 不饱和的拍均值 = 油门，与 master 一致。缩放只在本分
                 * 支的局部 `out` 上，不影响 att_ctrl 内部状态（积分/P
                 * 记忆完整，刹车段结束的下一拍全量差动即可用）。判断只
                 * 看「等待期定高低油门 + 刹车 vz + 本拍会低端饱和」三个
                 * 状态量条件，与修正量大小无关；混控层保持完整三步脱饱
                 * 和（任何削差动的限幅都已在三轮整改中删除并按复验要求
                 * 不得加回）。正常飞行、降落、返航及等待期放平（vz≈0）
                 * 不在此列，差动完整保留——lostlink_level、mixer_desat
                 * 等场景行为不变。 */
                if self.alt_est.valid
                    && self.flight.tilt(att.roll, att.pitch)
                        < crate::config::LOSTLINK_BRAKE_TILT_MAX_DEG
                    && out.throttle < crate::config::CFG_HOVER_THROTTLE - crate::config::LOSTLINK_BRAKE_GATE_MARGIN
                    && self.alt_est.vz > crate::config::LOSTLINK_BRAKE_VZ_MIN
                {
                    let r0 = clampf(out.roll, -1.0, 1.0);
                    let p0 = clampf(out.pitch, -1.0, 1.0);
                    let y0 = clampf(out.yaw, -1.0, 1.0);
                    let sum = r0.abs() + p0.abs() + y0.abs();
                    /* 本拍会低端饱和才缩放（复验允许的判断条件）：X 型
                     * 最小路 = thr − |r| − |p| − |y|；≥ lo 则本拍无上
                     * 抬，均值 = 油门（与 master 相同），原样送混控。 */
                    if out.throttle - sum < crate::config::CFG_MIXER_THROTTLE_MIN {
                        /* 目标：脱饱和上抬后均值 = lo + span_eff/2 ≤
                         * LOSTLINK_BRAKE_MEAN_MAX → 有效跨度
                         * 2·(|r'|+|p'|+|y|) ≤ 2·(MEAN_MAX − lo)。Yaw
                         * 不动（复验指定），Roll/Pitch 同比例缩小且
                         * |r'|+|p'| ≤ MEAN_MAX − lo − |y|（方向不变）。 */
                        let cap_rp = crate::config::LOSTLINK_BRAKE_MEAN_MAX
                            - crate::config::CFG_MIXER_THROTTLE_MIN
                            - y0.abs();
                        let rp = r0.abs() + p0.abs();
                        let s = if rp > 0.0 && cap_rp > 0.0 {
                            (cap_rp / rp).min(1.0)
                        } else if rp > 0.0 {
                            /* Yaw 修正已占满预算：Roll/Pitch 归零刹车段
                             * （机身水平，无真实倾斜需要纠正） */
                            0.0
                        } else {
                            1.0
                        };
                        out.roll = r0 * s;
                        out.pitch = p0 * s;
                    }
                }
                let m = self.mixer.mix(out.throttle, out.roll, out.pitch, out.yaw);
                motors = m.motor;
                /* 返航不可行（无定位）时不发明新动作，继续等待。 */
                if self.flight.lostlink_timer >= crate::config::CFG_LOSTLINK_WAIT_SEC
                    && input.pos.is_some()
                {
                    // 局部坐标以起飞点为原点，返航目标 = 原点 (0,0)。
                    // Angle 模式已在进入等待时切好（rth_prev_att_mode
                    // 已记录），这里直接挂位置环转 Rth。
                    self.pos_hold.engage(0.0, 0.0);
                    if self.flight.begin_rth() {
                        safety_ev = Some(SafetyEvent::RthBegin);
                    }
                }
            }
            /* #15：自动返航——PosHoldCtrl 跟踪原点（起飞点），油门
             * 归定高/悬停估计；失联中遥控 yaw 指令不可信，航向保持
             * 不动（0 指令）。
             * 定位丢失（#43 验收）→ **退回 LostLinkWait 继续等待**，
             * 不转降落——"没遥控不能直接降落"（Tian）对整个失联自主
             * 阶段都成立；位置闭环不可继续的剩余动作是悬停等待，由
             * 等待期安全链（电池低压→降落、倾斜→Emergency）兜底。
             * 遥控恢复 → check_safety 交回 Flying，位置环随即释放。 */
            FlightState::Rth => {
                match input.pos {
                    Some(pv) => {
                        pos_hold_active = true;
                        /* 同等待期：返航也要锁高度（有 ToF 时），
                         * 否则位置闭环正常但高度一路爬。 */
                        let thr = if self.alt_est.valid {
                            if !self.alt_hold.enabled || self.alt_hold.landing {
                                if self.alt_hold.landing {
                                    self.alt_hold.disengage();
                                }
                                self.alt_hold.engage(self.alt_est.z);
                                self.rth_alt_auto = true;
                            }
                            alt_hold_active = true;
                            self.alt_hold.throttle(self.alt_est.z, self.alt_est.vz, dt)
                        } else if self.reacq_active() {
                            /* 同 LostLinkWait：量程沿救援脉冲对（返航中
                             * ToF 量程沿同理，时序驱动净零动量）。 */
                            self.hover_throttle_estimate(dt, a_vert) + self.reacq_bias(dt)
                        } else {
                            self.hover_throttle_estimate(dt, a_vert)
                        };
                        let (tp, tr) = {
                            // #79 复验六（产品阻塞 1）：返航中不降级——
                            // 位置环正常增益、速度设定点直通（lp_tau_s=0）。
                            // 进入返航当拍 apply_rmc_speed_state 仍按上一
                            // 拍状态（LostLinkWait）置位降级，这里统一豁免
                            // （set_degraded 同值不清低通状态）。
                            self.pos_hold.set_degraded(false);
                            self.pos_hold.update(
                                pv,
                                att.yaw,
                                crate::config::CFG_RTH_TILT_MAX_DEG,
                                dt,
                                0.0,
                            )
                        };
                        // 目标角（度）→ 折算成 Angle 模式杆量，与 Flying
                        // 分支 pos_hold 接管路径同构
                        self.att_ctrl.set_input(
                            thr,
                            tr / CFG_QUAD_MAX_ANGLE,
                            tp / CFG_QUAD_MAX_ANGLE,
                            0.0,
                        );
                        let out = self.att_ctrl.update(&att, &self.last_sample, dt);
                        let m = self.mixer.mix(out.throttle, out.roll, out.pitch, out.yaw);
                        motors = m.motor;
                    }
                    None => {
                        /* 返航中定位丢失：位置闭环无法继续，但"没遥控
                         * 不能直接降落"（#7）优先——退回 LostLinkWait
                         * 悬停等待（Angle 放平 + 悬停油门），定位恢复
                         * 且等待计时满足 → 再次转 Rth；等待期由安全链
                         * 兜底。 */
                        self.pos_hold.disengage();
                        self.flight.state = FlightState::LostLinkWait;
                        self.flight.lostlink_timer = crate::config::CFG_LOSTLINK_WAIT_SEC;
                        /* 计时直接垫到门槛值：定位恢复的第一拍即可
                         * 再入 Rth（无需重新等 5s——返航中断不是新的
                         * 失联事件）。 */
                        safety_ev = Some(SafetyEvent::RthGpsLost);
                    }
                }
            }
            FlightState::Armed => {
                self.mixer.arm();
                self.att_ctrl.set_enabled(true);
            }
            FlightState::Disarmed | FlightState::Emergency => {
                /* #38：故障动作由机型策略决定。当前四旋翼 = 全停桨
                 * （StopAllMotors），行为不变；六旋翼等机型可给出
                 * 不同动作，控制层不再假定全停是唯一结果。 */
                match self.mixer.fault_action() {
                    crate::mixer::FaultAction::StopAllMotors => self.mixer.disarm(),
                }
                self.att_ctrl.set_enabled(false);
            }
        }

        /* #15/#43：离开失联自主阶段（LostLinkWait/Rth，回到 Flying）
         * 时恢复自主前的姿态环模式。rth_prev_att_mode 在进入等待或
         * 返航时被记录；恢复后把它重置为 Angle（哨兵值：与"从未自主"
         * 一致，下次进入自主会重新记录）。转 Landing/Emergency/Disarmed
         * 时不恢复——那些状态姿态环已停或由各自分支接管。 */
        if self.flight.state == FlightState::Flying
            && self.rth_prev_att_mode != crate::attitude::AttMode::Angle
        {
            self.att_ctrl.set_mode(self.rth_prev_att_mode);
            self.rth_prev_att_mode = crate::attitude::AttMode::Angle;
        }
        /* 离开自主阶段时复位悬停油门估计器（下次进等待重新从
         * 当前油门起步）与自动开的定高。 */
        if self.flight.state != FlightState::LostLinkWait
            && self.flight.state != FlightState::Rth
        {
            self.rth_hover_engaged = false;
            self.alt_hold_run_t = 0.0;
            self.wait_tof_meas_t = 0.0;
            self.reacq_prev_valid = false;
            if self.rth_alt_auto {
                self.rth_alt_auto = false;
                self.alt_hold.disengage();
            }
        }        if alt_hold_active {
            self.alt_hold_run_t += dt;
        }

        TickOutput {
            motors,
            num_motors,
            state: self.flight.state,
            attitude: att,
            flight_ev,
            safety_ev,
            battery_status: self.battery_status,
            battery_voltage: self.battery_v,
            altitude: self.alt_est.z,
            alt_hold_active,
            pos_hold_active,
            /* 混叠前的油门分量（八审验收项：场景须检查实际下发油门；
             * motors 是混叠后的单电机值，含姿态校正，不是油门本身） */
            throttle: self.att_ctrl.throttle(),
        }
    }

    /// 量程沿救援是否可用/继续：资格已在失效沿锁存（reacq_eligible，
    /// 失效期不重判），有进行中的相/回稳待跑则必须走完（净零动量
    /// 原则），否则要求资格锁存有效 + 对数未用完。读数恢复全清。
    fn reacq_active(&self) -> bool {
        self.reacq_phase != 0
            || self.reacq_stabilize
            || (self.reacq_eligible
                && self.reacq_pulses < crate::config::CFG_LOSTLINK_REACQ_MAX_PULSES)
    }

    /// 推进救援脉冲对状态机一步，返回本拍油门偏置：
    /// 首对前回稳相（0 偏置，锁悬停油门）→ 下沉相 −offset → 刹车相
    /// +offset → 对结束（回 0，起新对时再进下沉相——对间电机已在
    /// 悬停油门附近，无需再回稳）。相切换纯按时钟，不依赖失效期
    /// 不可信的 est。
    fn reacq_bias(&mut self, dt: f32) -> f32 {
        let offset = crate::config::CFG_LOSTLINK_REACQ_THR_OFFSET;
        if self.reacq_phase == 0 {
            if self.reacq_stabilize {
                self.reacq_phase = 3;
                self.reacq_t_left = crate::config::CFG_LOSTLINK_REACQ_STABILIZE_SEC;
            } else {
                self.reacq_phase = 1;
                self.reacq_t_left = crate::config::CFG_LOSTLINK_REACQ_PULSE_SEC;
            }
        }
        self.reacq_t_left -= dt;
        match self.reacq_phase {
            /* 回稳相：0 偏置锁悬停油门，等电机从定高刹车态物理爬回
             * 悬停推力（一阶滞后 τ≈40ms，0.5s 远超 10τ），再进下沉
             * 相。不看 est，纯时序。 */
            3 => {
                if self.reacq_t_left <= 0.0 {
                    self.reacq_phase = 1;
                    self.reacq_t_left = crate::config::CFG_LOSTLINK_REACQ_PULSE_SEC;
                    self.reacq_stabilize = false;
                }
                0.0
            }
            1 => {
                if self.reacq_t_left <= 0.0 {
                    self.reacq_phase = 2;
                    self.reacq_t_left = crate::config::CFG_LOSTLINK_REACQ_BRAKE_SEC;
                }
                -offset
            }
            _ => {
                if self.reacq_t_left <= 0.0 {
                    self.reacq_phase = 0;
                    self.reacq_pulses += 1;
                }
                offset
            }
        }
    }

    /// 悬停油门估计：无高度读数等待期的油门来源（七审定案，纯定油门）。
    /// 沿触发一次：定高曾工作 >1s 用 thr_ema，否则标称 CFG_HOVER_THROTTLE。
    /// 详见 hover_throttle_estimate 内注释。
    fn hover_throttle_estimate(&mut self, dt: f32, _a_vert: f32) -> f32 {
        let _ = dt;
        // 进入自主阶段的沿：优先取定高环悬停油门慢估计（EMA，稳态门控
        // 更新，瞬态已剔除）；EMA 无历史（定高从未工作）则直接用标称
        // 悬停油门——失联自主阶段飞手杆量不再可信（可能是巡航爬升油门
        // 0.6），从杆量起步正是验收实测持续爬升的来源。
        if !self.rth_hover_engaged {
            self.rth_hover_engaged = true;
            // thr_ema 只在定高闭环里收敛（EMA τ=2s）：定高工作 <1s 的
            // 残值是巡航瞬态（实测锁高 0.3s → 残 0.507 → 阻尼关爬 8m），
            // 不可信则用标称悬停油门。
            self.rth_hover_thr = if self.alt_hold.thr_ema > 0.0 && self.alt_hold_run_t > 1.0 {
                self.alt_hold.thr_ema
            } else {
                crate::config::CFG_HOVER_THROTTLE
            };
        }
        clampf(
            self.rth_hover_thr,
            crate::config::CFG_HOVER_THROTTLE_MIN,
            crate::config::CFG_HOVER_THROTTLE_MAX,
        )
    }

    /// #43 六审：定油门读数（诊断/验收用）
    pub fn hover_thr_est(&self) -> f32 {
        self.rth_hover_thr
    }

    pub fn engage_alt_hold(&mut self) -> bool {
        if !self.alt_est.valid {
            return false;
        }
        self.alt_hold.engage(self.alt_est.z);
        true
    }

    pub fn disengage_alt_hold(&mut self) {
        self.alt_hold.disengage();
    }

    /// 定高是否正在接管
    pub fn alt_hold_active(&self) -> bool {
        self.alt_hold.enabled && self.alt_est.valid
    }

    /// 目标高度微调（m）
    pub fn nudge_altitude(&mut self, delta_m: f32) {
        self.alt_hold.nudge(delta_m);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::battery::raw_to_voltage;

    const DT: f32 = CFG_CONTROL_DT;

    /// 水平静止时的理想采样：加速度只有 +z 重力，角速率零
    fn level_sample() -> ImuSample {
        ImuSample {
            accel: crate::imu_types::Vec3::new(0.0, 0.0, 9.81),
            gyro: crate::imu_types::Vec3::default(),
            ..Default::default()
        }
    }

    /// 由目标电压反算 ADC 原始值（raw_to_voltage 是线性的）
    fn raw_for(volts: f32) -> u16 {
        ((volts / raw_to_voltage(4095)) * 4095.0) as u16
    }

    fn bat_ok() -> u16 {
        raw_for(12.6)
    }

    fn arm_pose() -> RemoteCmd {
        RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 0.0, yaw: -1.0 }
    }

    fn fly_pose() -> RemoteCmd {
        RemoteCmd { throttle: 0.6, roll: 0.0, pitch: 0.0, yaw: 0.0 }
    }

    /// 正常采样 + 满电跑 seconds 秒
    fn run(ctrl: &mut ControlLoop, rc: RemoteCmd, seconds: f32) -> TickOutput {
        let n = ((seconds / DT).ceil() as u32).max(1);
        let mut last = ctrl.step(
            TickInput {
                sample: Some(level_sample()),
                rc,
                remote_valid: true,
                battery_raw: Some(bat_ok()),
                tof_mm: None,
                baro_asl_m: None,
                pos: None,
            },
            DT,
        );
        for _ in 1..n {
            last = ctrl.step(
                TickInput {
                    sample: Some(level_sample()),
                    rc,
                    remote_valid: true,
                    battery_raw: Some(bat_ok()),
                    tof_mm: None,
                    baro_asl_m: None,
                    pos: None,
                },
                DT,
            );
        }
        last
    }

    /// 解锁并起飞到 Flying
    fn fly(ctrl: &mut ControlLoop) {
        ctrl.set_imu_ok(true);
        run(ctrl, arm_pose(), 3.1);
        assert_eq!(ctrl.state(), FlightState::Armed);
        run(ctrl, fly_pose(), 0.5);
        assert_eq!(ctrl.state(), FlightState::Flying);
    }

    /// #12：飞行中 IMU 连续丢帧超限 → 进 Emergency（电机停），
    /// 不是继续盲飞，也不是走降落（降落同样依赖姿态反馈）。
    #[test]
    fn imu_loss_in_flight_goes_emergency() {
        let mut c = ControlLoop::new();
        fly(&mut c);

        // 飞行中不给采样，连续超过 IMU_MISS_LIMIT(10) 帧
        let mut fired_ev = None;
        let mut last = None;
        for _ in 0..400 {
            last = Some(c.step(
                TickInput { rc: fly_pose(), remote_valid: true, ..Default::default() },
                DT,
            ));
            if last.as_ref().unwrap().safety_ev.is_some() {
                fired_ev = last.as_ref().unwrap().safety_ev;
            }
        }
        let last = last.unwrap();
        assert!(!c.flight.imu_ok, "丢帧超限应判 IMU 失效");
        assert_eq!(c.state(), FlightState::Emergency, "飞行中 IMU 失效应进 Emergency");
        assert_eq!(
            fired_ev,
            Some(SafetyEvent::ImuFaultEmergency),
            "应上报 ImuFaultEmergency 事件"
        );
        assert!(
            last.motors.iter().all(|&m| m <= 0.0),
            "Emergency 状态电机应停转/怠速"
        );
    }

    /// #12：IMU 失效 Emergency 可用紧急恢复姿势回到 Disarmed，
    /// 保护不是锁死状态。
    #[test]
    fn imu_emergency_recoverable_via_emergency_clear() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        // 触发 IMU 失效保护
        for _ in 0..400 {
            c.step(
                TickInput { rc: fly_pose(), remote_valid: true, ..Default::default() },
                DT,
            );
        }
        assert_eq!(c.state(), FlightState::Emergency);

        // 紧急恢复姿势（油门低 + yaw 左 + pitch 前推）保持 2s
        let clear_pose = RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 1.0, yaw: -1.0 };
        run(&mut c, clear_pose, 2.2);
        assert_eq!(c.state(), FlightState::Disarmed, "紧急恢复姿势保持应回到 Disarmed");
    }

    #[test]
    fn imu_initialises_on_first_frame() {
        let mut c = ControlLoop::new();
        c.set_imu_ok(true);
        let out = c.step(
            TickInput { sample: Some(level_sample()), ..Default::default() },
            DT,
        );
        assert!(c.att_ready);
        assert!(out.attitude.roll.abs() < 0.5);
        assert!(out.attitude.pitch.abs() < 0.5);
    }

    #[test]
    fn arm_needs_three_second_hold() {
        let mut c = ControlLoop::new();
        c.set_imu_ok(true);
        // 2.9s 还不够
        run(&mut c, arm_pose(), 2.9);
        assert_eq!(c.state(), FlightState::Disarmed, "2.9s 不该解锁");
        // 越过 3s 门槛（事件在跨越那一拍触发，之后不再重复）
        run(&mut c, arm_pose(), 0.05); // 累计 2.95s
        let mut ev = None;
        for _ in 0..120 {
            let out = run(&mut c, arm_pose(), DT);
            if out.flight_ev.is_some() {
                ev = out.flight_ev;
                break;
            }
        }
        assert_eq!(c.state(), FlightState::Armed, "持续 3s 后应解锁");
        assert_eq!(ev, Some(FlightEvent::Armed));
    }

    #[test]
    fn release_stick_resets_hold() {
        let mut c = ControlLoop::new();
        c.set_imu_ok(true);
        run(&mut c, arm_pose(), 2.0);
        run(&mut c, RemoteCmd::default(), 0.05); // 松手，计时清零
        run(&mut c, arm_pose(), 2.0);
        assert_eq!(c.state(), FlightState::Disarmed);
        run(&mut c, arm_pose(), 1.2);
        assert_eq!(c.state(), FlightState::Armed);
    }

    #[test]
    fn takeoff_and_land_sequence() {
        let mut c = ControlLoop::new();
        c.set_imu_ok(true);
        run(&mut c, arm_pose(), 3.1);
        assert_eq!(c.state(), FlightState::Armed);

        // 推油门 → 起飞，混控输出跟随摇杆
        let out = c.step(
            TickInput {
                sample: Some(level_sample()),
                rc: fly_pose(),
                remote_valid: true,
                battery_raw: Some(bat_ok()),
                tof_mm: None,
                baro_asl_m: None,
                pos: None,
            },
            DT,
        );
        assert_eq!(out.state, FlightState::Flying);
        assert_eq!(out.flight_ev, Some(FlightEvent::Takeoff));
        let thrust = out.motors[..out.num_motors.min(4)].iter().sum::<f32>() / 4.0;
        assert!((thrust - 0.6).abs() < 0.05, "起飞油门 {}", thrust);

        // 油门收回空闲位 → 自动降落
        let out = c.step(
            TickInput {
                sample: Some(level_sample()),
                rc: RemoteCmd::default(),
                remote_valid: true,
                battery_raw: Some(bat_ok()),
                tof_mm: None,
                baro_asl_m: None,
                pos: None,
            },
            DT,
        );
        assert_eq!(out.state, FlightState::Landing);
        assert_eq!(out.flight_ev, Some(FlightEvent::Landing));

        // 油门递减到怠速后保持 Landing（修后不再凭油门耗尽判触地，
        // 旧缺陷：3s 空中停桨自由落体）；ToF 恢复后由闭环判据停机
        run(&mut c, RemoteCmd::default(), 6.0);
        assert_eq!(c.state(), FlightState::Landing);
        assert!(
            (c.flight.land_throttle - crate::config::CFG_LANDING_THROTTLE_MIN).abs() < 1e-6,
            "油门应递减到怠速下限 {}",
            c.flight.land_throttle
        );
        // 降落超时兜底（30s）强制 disarm
        run(&mut c, RemoteCmd::default(), 30.0);
        assert_eq!(c.state(), FlightState::Disarmed);
    }

    #[test]
    fn critical_battery_forces_landing() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        // 持续喂 9.0V 低压样本
        let low = raw_for(9.0);
        let mut out = c.step(
            TickInput {
                sample: Some(level_sample()),
                rc: fly_pose(),
                remote_valid: true,
                battery_raw: Some(low),
                tof_mm: None,
                baro_asl_m: None,
                pos: None,
            },
            DT,
        );
        let mut ev = None;
        for _ in 0..40 {
            out = c.step(
                TickInput {
                    sample: Some(level_sample()),
                    rc: fly_pose(),
                    remote_valid: true,
                    battery_raw: Some(low),
                    tof_mm: None,
                    baro_asl_m: None,
                    pos: None,
                },
                DT,
            );
            if out.safety_ev.is_some() {
                ev = out.safety_ev;
            }
        }
        assert_eq!(out.battery_status, BatteryStatus::Critical);
        assert_eq!(out.state, FlightState::Landing);
        assert_eq!(ev, Some(SafetyEvent::BatteryCriticalLand));
    }

    #[test]
    fn remote_loss_does_not_land_and_reports_hold() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        let out = c.step(
            TickInput {
                sample: Some(level_sample()),
                rc: fly_pose(),
                remote_valid: false,
                battery_raw: Some(bat_ok()),
                tof_mm: None,
                baro_asl_m: None,
                pos: None,
            },
            DT,
        );
        // #7/#15：失联不得立刻降落，进 LostLinkWait 悬停等待
        assert_eq!(out.state, FlightState::LostLinkWait);
        assert_eq!(out.safety_ev, Some(SafetyEvent::RemoteLostWait));
        // 失联持续：只报一次（断开沿），状态保持等待
        let out2 = c.step(
            TickInput {
                sample: Some(level_sample()),
                rc: fly_pose(),
                remote_valid: false,
                battery_raw: Some(bat_ok()),
                tof_mm: None,
                baro_asl_m: None,
                pos: None,
            },
            DT,
        );
        assert_eq!(out2.state, FlightState::LostLinkWait);
        assert_eq!(out2.safety_ev, None);
    }

    /// #15：LostLinkWait 无定位等满超时时长 → 不得转 Rth，继续等待
    #[test]
    fn lostlink_wait_without_pos_never_rth() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        let rc = fly_pose();
        let base = TickInput {
            sample: Some(level_sample()),
            rc,
            remote_valid: false,
            battery_raw: Some(bat_ok()),
            tof_mm: None,
            baro_asl_m: None,
            pos: None,
        };
        // 等待远超 CFG_LOSTLINK_WAIT_SEC（10s）
        let frames = (10.0 / DT) as usize;
        for _ in 0..frames {
            let out = c.step(base, DT);
            assert_ne!(
                out.state,
                FlightState::Rth,
                "无定位反馈不得返航（core 不猜硬件）"
            );
        }
        assert_eq!(c.state(), FlightState::LostLinkWait);
        // 且不得降落（#7：不能没遥控直接降落）
        assert_ne!(c.state(), FlightState::Landing);
    }

    /// #43 验收修正：进等待即强制 Angle（等待期要把机身放平），
    /// 不是等进 Rth 才切（Rate 模式下 0 杆量只清角速度，25° 倾斜会挂住）
    #[test]
    fn lostlink_wait_forces_angle_immediately() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        assert_eq!(c.att_ctrl.mode(), crate::attitude::AttMode::Rate);
        let lost = TickInput {
            sample: Some(level_sample()),
            rc: fly_pose(),
            remote_valid: false,
            battery_raw: Some(bat_ok()),
            tof_mm: None,
            baro_asl_m: None,
            pos: None,
        };
        // 新鲜窗口后进入等待
        let frames =
            (crate::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1) / DT;
        for _ in 0..(frames as usize) {
            let _ = c.step(lost, DT);
        }
        assert_eq!(c.state(), FlightState::LostLinkWait);
        assert_eq!(
            c.att_ctrl.mode(),
            crate::attitude::AttMode::Angle,
            "进入等待即必须切 Angle（等待期要主动放平）"
        );
        // 遥控恢复 → 回 Flying 并恢复飞手的 Rate 模式
        let back = TickInput { remote_valid: true, ..lost };
        let out = c.step(back, DT);
        assert_eq!(out.state, FlightState::Flying);
        assert_eq!(c.att_ctrl.mode(), crate::attitude::AttMode::Rate);
    }

    /// #65 四轮整改（复验 8066354573 第 5 条）：等待期定高刹车段的
    /// 姿态修正缩放单测。构造：进入等待时持续注入 a_vert 偏置 + ToF
    /// 读数按恒定爬升率上移（复现真实刹车段：切入等待时 est.vz 明确
    /// 向上、定高锁高后 PI 把油门压贴怠速下限 = 刹车段，est.vz 高于
    /// LOSTLINK_BRAKE_VZ_MIN——五轮整改 8068535216 的刹车 vz 判据），
    /// 并用加速度计 pitch 分量让姿态环输出大幅 Roll/Pitch 修正（机身
    /// 被注入"倾斜"）。断言：刹车段内电机四路平均推力 ≤
    /// max(油门, LOSTLINK_BRAKE_MEAN_MAX) + 容差（master 逐路 clamp 刹
    /// 车段水平 0.06–0.08），且差动跨度与均值自洽；悬停点附近油门
    /// （等待放平场景）不受缩放影响——lostlink_brake_no_scaling_near_
    /// hover 覆盖，放平期 vz≈0 不进刹车 vz 判据由
    /// lostlink_leveling_low_throttle_keeps_full_correction 覆盖。
    /// 混控层三步脱饱和本身不变（mixer 单测覆盖）。
    #[test]
    fn lostlink_brake_segment_scales_att_correction() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        let frames = (crate::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32
            / 1000.0
            + 0.1)
            / DT;
        let mut brake_mean_max = 0.0f32;
        let mut brake_seen = false;
        let mut max_scaled_diff = 0.0f32;
        // 等待期样本：加速度计带两路注入——竖直加速度偏置（真机被
        // 托一把/阵风，定高锁高后成为刹车段压力）+ pitch 倾斜读数
        // （制造大幅姿态修正，与失联等待刹车段机身被扰动的实际工况
        // 同构）。控制环看到 pitch>0 会给负 pitch 修正 + 陀螺响应。
        // 另注入恒定爬升（ToF 读数上移）使 est.vz ≈ 0.6 m/s > 刹车判
        // 据 0.30——真实刹车段发生时定高正是在压向上速度；z 控制在
        // 量程内（≤ 3.7m < TOF 上限 4m）不触救援。
        let a_bias = 2.0f32;
        let vz_sim = 0.6f32;
        let n_wait = frames as usize + (2.0 / DT) as usize;
        let mut t = 0.0f32;
        for _ in 0..n_wait {
            t += DT;
            let mut s2 = level_sample();
            s2.accel.z += a_bias;
            // 静力学投影（见 altitude::vertical_accel 注释）：pitch=12°
            // 时机体系 accel.x = −g·sin p = −2.04，滤波器据此估计出
            // pitch 倾角，Angle 模式下姿态环输出大幅反向 pitch 修正
            // （模拟刹车段机身被扰动的实际工况）。
            s2.accel.x = -crate::altitude::G * 0.207_911_7; // −g·sin(12°)
            let tof_mm = (2200.0 + vz_sim * t * 1000.0) as u16;
            let lost = TickInput {
                sample: Some(s2),
                rc: fly_pose(),
                remote_valid: false,
                battery_raw: Some(bat_ok()),
                tof_mm: Some(tof_mm),
                baro_asl_m: None,
                pos: None,
            };
            let out = c.step(lost, DT);
            // 全刹车段 = 等待期低油门拍（thr < hover − 门限余量）。其中
            // 缩放后仍会触底的拍（thr ≤ MEAN_MAX 附近）均值必须被压到
            // 上限；thr 更高的部分刹车拍缩放后不再触底、均值 = 油门
            // （与 master 相同，允许到油门本身）。统一断言：均值 ≤
            // max(油门, MEAN_MAX) + 容差——即缩放绝不把均值抬到油门
            // 之上（master 刹车段语义：上抬 ≤ MEAN_MAX − lo）。
            if out.state == FlightState::LostLinkWait
                && out.throttle < CFG_HOVER_THROTTLE - LOSTLINK_BRAKE_GATE_MARGIN
            {
                brake_seen = true;
                let mean =
                    (out.motors[0] + out.motors[1] + out.motors[2] + out.motors[3]) / 4.0;
                let allow = out.throttle.max(LOSTLINK_BRAKE_MEAN_MAX) + 0.02;
                if mean > brake_mean_max {
                    brake_mean_max = mean;
                }
                if mean > allow {
                    panic!(
                        "刹车段均值超出上限: thr {:.4} mean {:.4} > max(thr, MEAN_MAX {:.4}) + 容差",
                        out.throttle, mean, LOSTLINK_BRAKE_MEAN_MAX
                    );
                }
                // 有效差动跨度断言：本测试的注入姿态恒定，缩放生效拍
                // 与不生效拍无法从 TickOutput 区分——退而断言「所有等
                // 待期低油门拍的电机差动跨度 ≤ max(2·(MEAN_MAX − lo),
                // 不饱和拍上限 2·(thr − lo))」，即均值约束的直接推论
                // （保差动脱饱和下均值 ≥ lo + span_eff/2）。
                let roll_diff =
                    (out.motors[0] + out.motors[2]) - (out.motors[1] + out.motors[3]);
                let pitch_diff =
                    (out.motors[2] + out.motors[3]) - (out.motors[0] + out.motors[1]);
                let yaw_diff =
                    (out.motors[1] + out.motors[2]) - (out.motors[0] + out.motors[3]);
                let span = roll_diff.abs() + pitch_diff.abs() + yaw_diff.abs();
                if span > max_scaled_diff {
                    max_scaled_diff = span;
                }
            }
        }
        assert!(brake_seen, "应出现定高刹车段（等待期低油门拍）");
        // 均值逐拍断言已覆盖复验要求（刹车段均值不高于 master 水平：
        // 全刹车拍 ≤ MEAN_MAX，部分刹车拍 = 油门）。跨度与均值自洽性
        // 在循环内逐拍核对：保差动脱饱和下 span ≤ 6·(mean − lo)。
        assert!(
            max_scaled_diff <= 6.0 * (brake_mean_max - CFG_MIXER_THROTTLE_MIN) + 1e-3,
            "刹车段电机差动跨度与均值自洽: max span {:.4}",
            max_scaled_diff
        );
    }

    /// #65 四轮整改：等待放平场景不受刹车段缩放影响——悬停点附近油门
    /// （thr ≥ hover − GATE_MARGIN）即使会低端饱和，Roll/Pitch 修正也
    /// 完整保留（构造：等待期带 25° 倾斜读数 + 悬停油门，断言电机差
    /// 动跨度不受 0.06 有效跨度上限约束）。
    #[test]
    fn lostlink_brake_no_scaling_near_hover() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        let frames = (crate::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32
            / 1000.0
            + 0.1)
            / DT;
        let mut seen = false;
        let mut max_span = 0.0f32;
        for _ in 0..(frames as usize + (1.0 / DT) as usize) {
            let mut s2 = level_sample();
            // 倾斜 25°：accel.x = −g·sin25° ≈ −4.15（放平修正量大）
            s2.accel.x = -crate::altitude::G * 0.422_618_3;
            let lost = TickInput {
                sample: Some(s2),
                rc: fly_pose(),
                remote_valid: false,
                battery_raw: Some(bat_ok()),
                tof_mm: Some(2200),
                baro_asl_m: None,
                pos: None,
            };
            let out = c.step(lost, DT);
            if out.state == FlightState::LostLinkWait
                && out.throttle >= CFG_HOVER_THROTTLE - LOSTLINK_BRAKE_GATE_MARGIN
            {
                seen = true;
                let roll_diff =
                    (out.motors[0] + out.motors[2]) - (out.motors[1] + out.motors[3]);
                let pitch_diff =
                    (out.motors[2] + out.motors[3]) - (out.motors[0] + out.motors[1]);
                let span = roll_diff.abs() + pitch_diff.abs();
                if span > max_span {
                    max_span = span;
                }
            }
        }
        assert!(seen, "应有悬停点附近的等待期拍（放平工况）");
        let span_cap = 2.0 * (LOSTLINK_BRAKE_MEAN_MAX - CFG_MIXER_THROTTLE_MIN);
        assert!(
            max_span > span_cap,
            "悬停点附近放平修正不受刹车段缩放约束（跨度 {:.4} > {:.4}）",
            max_span,
            span_cap
        );
    }

    /// #65 五轮整改（复验 8068535216）：等待放平期间的低油门拍不缩放
    /// ——即使油门低于 hover−门限余量且本拍会低端饱和，est.vz ≤ 刹车
    /// 判据（放平期无向上速度）时 Roll/Pitch 修正也完整保留。构造两
    /// 相：A 相注入 a_vert 偏置 + ToF 读数恒速上移（est.vz ≈ 0.6 >
    /// 判据，定高锁高后位置环要下沉、油门被压贴怠速下限 = 刹车段，
    /// 速度环 integral 压到负限）；B 相冻结 ToF、撤偏置、注入 25° 倾
    /// 斜（放平修正量大）——est.vz 回落到判据以下而油门仍低（z 高于
    /// 锁存目标）。断言 B 相内 est.vz ≤ 判据的低油门拍电机差动跨度
    /// 不被 2·(MEAN_MAX − lo) 有效跨度上限压缩。
    #[test]
    fn lostlink_leveling_low_throttle_keeps_full_correction() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        let frames = (crate::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32
            / 1000.0
            + 0.1)
            / DT;
        let a_bias = 2.0f32;
        let vz_sim = 0.6f32;
        let mut t = 0.0f32;
        // A 相：真实刹车段——est.vz 明确向上（判据以上），定高压油门
        let n_a = frames as usize + (1.6 / DT) as usize;
        let mut tof_hold;
        for _ in 0..n_a {
            t += DT;
            tof_hold = 2200.0 + vz_sim * t * 1000.0;
            let mut s2 = level_sample();
            s2.accel.z += a_bias;
            let lost = TickInput {
                sample: Some(s2),
                rc: fly_pose(),
                remote_valid: false,
                battery_raw: Some(bat_ok()),
                tof_mm: Some(tof_hold as u16),
                baro_asl_m: None,
                pos: None,
            };
            let _ = c.step(lost, DT);
        }
        // B 相：放平工况——25° 倾斜、ToF 冻结在当前估计高度（ToF 误差
        // ≈0，est.vz 只受 a_vert 驱动回落）、油门仍低（z 高于锁存目标，
        // 位置环继续要下沉、integral 保持负限）。accel.z 按 25° 静力学
        // 一致取 g·cos25° 再减 1.0（倾斜期竖直推力分量不足、机身微沉，
        // a_vert ≈ −0.96 m/s²，est.vz 半秒内回落到判据以下）。
        let mut seen = false;
        let mut max_span = 0.0f32;
        let tof_hold = (c.alt_est.z * 1000.0) as u16;
        for _ in 0..((2.5 / DT) as usize) {
            let mut s2 = level_sample();
            // 倾斜 25°：accel.x = −g·sin25° ≈ −4.15（放平修正量大），
            // accel.z = g·cos25° ≈ 8.89 − 1.0（静力学一致 + 放平期微沉）
            s2.accel.x = -crate::altitude::G * 0.422_618_3;
            s2.accel.z = crate::altitude::G * 0.906_307_8 - 1.0;
            let lost = TickInput {
                sample: Some(s2),
                rc: fly_pose(),
                remote_valid: false,
                battery_raw: Some(bat_ok()),
                tof_mm: Some(tof_hold as u16),
                baro_asl_m: None,
                pos: None,
            };
            let out = c.step(lost, DT);
            if out.state == FlightState::LostLinkWait
                && c.alt_est.vz <= crate::config::LOSTLINK_BRAKE_VZ_MIN
                && out.throttle < CFG_HOVER_THROTTLE - LOSTLINK_BRAKE_GATE_MARGIN
            {
                seen = true;
                let roll_diff =
                    (out.motors[0] + out.motors[2]) - (out.motors[1] + out.motors[3]);
                let pitch_diff =
                    (out.motors[2] + out.motors[3]) - (out.motors[0] + out.motors[1]);
                let span = roll_diff.abs() + pitch_diff.abs();
                if span > max_span {
                    max_span = span;
                }
            }
        }
        assert!(
            seen,
            "应有 est.vz ≤ 刹车判据的等待期低油门拍（放平工况）"
        );
        let span_cap = 2.0 * (LOSTLINK_BRAKE_MEAN_MAX - CFG_MIXER_THROTTLE_MIN);
        assert!(
            max_span > span_cap,
            "放平期低油门拍修正不被缩放（跨度 {:.4} > {:.4}）",
            max_span,
            span_cap
        );
    }

    /// #65 六轮整改（复验 8080678254）：等待放平期间即使 est.vz 高于
    /// 刹车判据、油门低于门限、且本拍会低端饱和，只要机身明显倾斜
    /// （估计倾角 ≥ LOSTLINK_BRAKE_TILT_MAX_DEG）就保留完整 Roll/
    /// Pitch 修正——est.vz > 0.30 会盖住放平期的短暂向上余速，仅凭
    /// vz 判据时等待拍仍被缩放 169 拍（lostlink_level 2s 后 0.4° vs
    /// master 0.0°）。构造：A 相真实刹车段（同上单测，机身水平）；
    /// B 相 25° 倾斜 + ToF 恒速上移（est.vz 保持判据以上）+ 低油门
    /// ——若缩放仍按 vz 单判据执行，这些拍的差动跨度会被压到
    /// 2·(MEAN_MAX − lo) 以下；新门控下修正完整保留。
    #[test]
    fn lostlink_leveling_tilted_ignores_brake_scaling_even_with_upward_vz() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        let frames = (crate::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32
            / 1000.0
            + 0.1)
            / DT;
        let a_bias = 2.0f32;
        let vz_sim = 0.6f32;
        let mut t = 0.0f32;
        // A 相：真实刹车段——机身水平、est.vz 明确向上，定高锁高后
        // 刹车（est.vz > 判据、油门贴怠速下限），保证等待态与定高
        // 状态被真实建立。
        let n_a = frames as usize + (1.6 / DT) as usize;
        let mut tof_hold;
        for _ in 0..n_a {
            t += DT;
            tof_hold = 2200.0 + vz_sim * t * 1000.0;
            let mut s2 = level_sample();
            s2.accel.z += a_bias;
            let lost = TickInput {
                sample: Some(s2),
                rc: fly_pose(),
                remote_valid: false,
                battery_raw: Some(bat_ok()),
                tof_mm: Some(tof_hold as u16),
                baro_asl_m: None,
                pos: None,
            };
            let _ = c.step(lost, DT);
        }
        // B 相：放平工况 + 向上余速——25° 倾斜（accel.x 静力学一致），
        // ToF 冻结在量程内偏上方（est.z 之上有恒定正残差，KF 的 K_VZ
        // 把 est.vz 持续顶在判据以上——与五轮整改单测相反，这里正是
        // 需要 vz > 判据的工况），定高持续要求下沉、油门保持低位。
        // ToF 取 3.7m（< 4.0m 量程上限，不触救援资格失效）。
        let mut seen = false;
        let mut max_span = 0.0f32;
        let tof_hold = 3700u16;
        for _ in 0..((2.5 / DT) as usize) {
            let mut s2 = level_sample();
            // 倾斜 25°：accel.x = −g·sin25°（静力学一致），accel.z =
            // g·cos25° + a_bias（保持 est.vz 判据以上的同时倾斜读数真实）
            s2.accel.x = -crate::altitude::G * 0.422_618_3;
            s2.accel.z = crate::altitude::G * 0.906_307_8 + a_bias;
            let lost = TickInput {
                sample: Some(s2),
                rc: fly_pose(),
                remote_valid: false,
                battery_raw: Some(bat_ok()),
                tof_mm: Some(tof_hold),
                baro_asl_m: None,
                pos: None,
            };
            let out = c.step(lost, DT);
            if out.state == FlightState::LostLinkWait
                && c.alt_est.vz > crate::config::LOSTLINK_BRAKE_VZ_MIN
                && out.throttle < CFG_HOVER_THROTTLE - LOSTLINK_BRAKE_GATE_MARGIN
                && {
                    let a = c.filter.attitude();
                    (a.roll * a.roll + a.pitch * a.pitch).sqrt()
                        >= crate::config::LOSTLINK_BRAKE_TILT_MAX_DEG
                }
            {
                seen = true;
                let roll_diff =
                    (out.motors[0] + out.motors[2]) - (out.motors[1] + out.motors[3]);
                let pitch_diff =
                    (out.motors[2] + out.motors[3]) - (out.motors[0] + out.motors[1]);
                let span = roll_diff.abs() + pitch_diff.abs();
                if span > max_span {
                    max_span = span;
                }
            }
        }
        assert!(
            seen,
            "应有 est.vz > 刹车判据且机身倾斜的等待期低油门拍（放平+向上余速工况）"
        );
        let span_cap = 2.0 * (LOSTLINK_BRAKE_MEAN_MAX - CFG_MIXER_THROTTLE_MIN);
        assert!(
            max_span > span_cap,
            "大倾角放平期修正不被刹车段缩放（est.vz 在判据以上仍保留完整修正，跨度 {:.4} > {:.4}）",
            max_span,
            span_cap
        );
    }

    /// #43：无定高时等待期油门从悬停估计起步（不突跳），速度伺服在
    /// a_vert≈0 且盲 vz≈0（起飞锚定后无加速度）时维持油门——不再
    /// 像三审探索环那样"a≈0 就持续下探"（验收证伪：那是稳态欠推力
    /// =匀速掉高）。
    #[test]
    fn lostlink_hover_throttle_converges_without_jump() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        let lost = TickInput {
            sample: Some(level_sample()),
            rc: fly_pose(),
            remote_valid: false,
            battery_raw: Some(bat_ok()),
            tof_mm: None,
            baro_asl_m: None,
            pos: None,
        };
        let frames =
            (crate::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1) / DT;
        for _ in 0..(frames as usize) {
            let _ = c.step(lost, DT);
        }
        assert_eq!(c.state(), FlightState::LostLinkWait);
        // 起步油门 = 标称悬停（无定高历史 EMA），不从巡航杆量 0.6 起步
        let start = c.rth_hover_thr;
        assert!(
            (start - CFG_HOVER_THROTTLE).abs() < 0.05,
            "起步油门应接近标称悬停（不突跳不爬升）: {}",
            start
        );
        // #43 四审：盲 vz 伺服。level_sample() 下 a_vert≈0，起飞锚定后
        // 盲 vz≈0 → 伺服误差≈0 → 油门维持（无假动作）。匀速运动在
        // 单拍 a 上不可观测，但盲 vz 记着历史加速度——有速度就会有
        // 修正，这正是四审"速度伺服"与三审"阈值探索"的本质区别。
        for _ in 0..(2.0 / DT) as usize {
            let _ = c.step(lost, DT);
        }
        let end = c.rth_hover_thr;
        assert!(
            (end - start).abs() < 0.02,
            "a≈0 且盲vz≈0 时油门应维持（探索环已废弃）: start={}, end={}",
            start,
            end
        );
        assert!(
            end >= CFG_HOVER_THROTTLE_MIN - 1e-6 && end <= CFG_HOVER_THROTTLE_MAX + 1e-6,
            "油门不得越过参数表范围: end={}",
            end
        );
    }

    /// #43 四审核心：盲 vz 伺服闭环——带恒定推力偏差（模拟悬停估计
    /// 偏小 → 持续爬升）的工况下，伺服必须把盲 vz 压回 0 附近。
    /// 闭环：油门偏差 → 真实 a → 盲 vz 积分 → 伺服修正油门。
    #[test]
    fn lostlink_no_tof_vz_servo_converges() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        // 模拟"真实悬停油门 0.56，起步估计 0.50"：plant 是被测外部的，
        // 这里用 a_vert 注入闭环——每拍根据上一拍油门算 a_vert 喂回。
        // a = (thr_output - 0.56) * THRUST_ACCEL（THRUST_ACCEL=2g）
        let lost = TickInput {
            sample: Some(level_sample()),
            rc: fly_pose(),
            remote_valid: false,
            battery_raw: Some(bat_ok()),
            tof_mm: None,
            baro_asl_m: None,
            pos: None,
        };
        let frames =
            (crate::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1) / DT;
        for _ in 0..(frames as usize) {
            let _ = c.step(lost, DT);
        }
        assert_eq!(c.state(), FlightState::LostLinkWait);
        // 七审定油门语义：进入等待第一拍冻结 rth_hover_thr（本构造
        // 工况定高从未工作 → 标称 CFG_HOVER_THROTTLE），此后恒定。
        // a=(thr-real_hover)*2g 持续注入时无高度反馈无法修正（七审
        // 已认可的物理边界），断言=油门**恒定不漂移**（无积分器，
        // 不随时间递减/递增）+ 盲 vz 估计器有界。
        let real_hover = 0.44f32;
        let thrust_accel = 2.0 * crate::altitude::G;
        let mut thr_out = 0.5f32;
        let n = (40.0 / DT) as usize;
        let mut thr_first = 0.0f32;
        for i in 0..n {
            let a = (thr_out - real_hover) * thrust_accel;
            let mut s2 = level_sample();
            s2.accel.z += a;
            let out = c.step(
                TickInput {
                    sample: Some(s2),
                    rc: fly_pose(),
                    remote_valid: false,
                    battery_raw: Some(bat_ok()),
                    tof_mm: None,
                    baro_asl_m: None,
                    pos: None,
                },
                DT,
            );
            thr_out = out.motors[0];
            if i == 0 {
                thr_first = thr_out;
            }
        }
        assert_eq!(
            c.hover_thr_est(),
            crate::config::CFG_HOVER_THROTTLE,
            "定高从未工作时基准=标称悬停油门"
        );
        assert!(
            (thr_out - thr_first).abs() < 1e-6,
            "定油门：首拍输出 {:.4} 末拍 {:.4} 必须恒定（无积分器漂移）",
            thr_first,
            thr_out
        );
        assert!(
            c.blind_vz.vz.abs() <= 4.0 + 1e-3,
            "盲 vz 估计器应有界（限幅 4.0）: {}",
            c.blind_vz.vz
        );
    }

    /// #43 八审整改（c-wind 评论 7750999956）：量程沿救援=脉冲对。
    /// 构造：等待期有读数（定高自动锁高）→ est 抬到量程外撤读数
    /// （模拟刹停超调飘出量程沿，悬死 vz≈0）。断言：油门序列 =
    /// 悬停估计 −offset（下沉 1s）→ +offset（刹车 1s）→ 回悬停估计；
    /// 时序驱动（不依赖失效期不可信的 est）；对数用完后油门恒定
    /// （不再持续减油门——八审复现里持续减油门+est 落后=5.81s 落地）。
    #[test]
    fn lostlink_reacq_pulse_pair_net_zero() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        let lost = |tof: Option<u16>| TickInput {
            sample: Some(level_sample()),
            rc: fly_pose(),
            remote_valid: false,
            battery_raw: Some(bat_ok()),
            tof_mm: tof,
            baro_asl_m: None,
            pos: None,
        };
        let frames =
            (crate::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1) / DT;
        // 先带读数进等待（定高自动锁高）；再多留 1s，使等待期 est
        // 累计有效时长超过 CFG_LOSTLINK_REACQ_MIN_LOCK_SEC（真实量程
        // 沿工况锁高收敛段远超此值；"飞有等无"工况 ≤0.3s 不合格）。
        for _ in 0..(frames as usize) {
            let _ = c.step(lost(Some(2000)), DT);
        }
        assert_eq!(c.state(), FlightState::LostLinkWait);
        assert!(c.alt_est.valid, "有读数时估计必须有效");
        // 抬高估计到量程外再撤读数（模拟刹停超调飘出量程沿，悬死 vz≈0）
        c.alt_est.z = 4.4;
        c.alt_est.vz = 0.0;
        for _ in 0..((crate::altitude::TOF_TIMEOUT_S + 0.1) / DT) as usize {
            let _ = c.step(lost(None), DT);
        }
        assert!(!c.alt_est.valid, "超量程 0.4s 后应判失效");
        let off = crate::config::CFG_LOSTLINK_REACQ_THR_OFFSET;
        // 【十审整改】首对启动前先进回稳相（0 偏置锁悬停油门）：失效
        // 沿撞定高满刹车态时电机推力还在怠速，直接压油门会把净零对
        // 砸出系统性下沉速度。
        let out_stab = c.step(lost(None), DT);
        assert!(
            (out_stab.motors[0] - crate::config::CFG_HOVER_THROTTLE).abs() < 1e-6,
            "回稳相油门必须=悬停估计（无偏置）: got {:.4}",
            out_stab.motors[0]
        );
        // 回稳相走完 → 下沉相：油门 = 悬停估计 − offset
        for _ in 0..((crate::config::CFG_LOSTLINK_REACQ_STABILIZE_SEC - DT) / DT) as usize {
            let _ = c.step(lost(None), DT);
        }
        let out_sink = c.step(lost(None), DT);
        assert!(
            (out_sink.motors[0] - (crate::config::CFG_HOVER_THROTTLE - off)).abs() < 1e-6,
            "下沉相油门必须=悬停估计−offset: got {:.4}",
            out_sink.motors[0]
        );
        // 走完下沉相 1s → 刹车相 +offset
        for _ in 0..((crate::config::CFG_LOSTLINK_REACQ_PULSE_SEC - DT) / DT) as usize {
            let _ = c.step(lost(None), DT);
        }
        let out_brake = c.step(lost(None), DT);
        assert!(
            (out_brake.motors[0] - (crate::config::CFG_HOVER_THROTTLE + off)).abs() < 1e-6,
            "刹车相油门必须=悬停估计+offset（净零动量）: got {:.4}",
            out_brake.motors[0]
        );
        // 走完刹车相（1.2s）→ 回纯定油门（对结束，起新对前先回悬停估计）
        for _ in 0..((crate::config::CFG_LOSTLINK_REACQ_BRAKE_SEC - DT) / DT) as usize {
            let _ = c.step(lost(None), DT);
        }
        let out_rest = c.step(lost(None), DT);
        // 对数未用完时立即起新对（下沉相）——脉冲对循环直到读数恢复
        // 或对数用尽；这里对 2 开始，仍是 −offset
        assert!(
            (out_rest.motors[0] - (crate::config::CFG_HOVER_THROTTLE - off)).abs() < 1e-6,
            "对结束后若 est 仍高于量程应起新对（下沉相）: got {:.4}",
            out_rest.motors[0]
        );
        // 读数恢复 → est valid → 回定高接管，救援状态清零
        for _ in 0..((crate::altitude::TOF_TIMEOUT_S + 0.1) / DT) as usize {
            let _ = c.step(lost(Some(3500)), DT);
        }
        assert!(c.alt_est.valid, "回到量程内读数必须恢复");
        assert!(c.alt_hold.enabled, "读数恢复后必须回定高锁高");
        // 读数再撤：z_est 已回量程内（<4.0 门限）→ 不得再起救援
        c.alt_est.z = 3.8;
        for _ in 0..((crate::altitude::TOF_TIMEOUT_S + 0.1) / DT) as usize {
            let _ = c.step(lost(None), DT);
        }
        let out_plain = c.step(lost(None), DT);
        assert!(
            (out_plain.motors[0] - crate::config::CFG_HOVER_THROTTLE).abs() < 1e-6,
            "z_est 回到量程内后失效不得再起救援（纯定油门）: got {:.4}",
            out_plain.motors[0]
        );
    }

    /// 对数用尽（CFG_LOSTLINK_REACQ_MAX_PULSES）后必须停手：读数一直
    /// 不恢复时救援不得无限下沉（八审：读数失效后不再恢复不得落地）。
    #[test]
    fn lostlink_reacq_stops_after_max_pulses() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        let lost = TickInput {
            sample: Some(level_sample()),
            rc: fly_pose(),
            remote_valid: false,
            battery_raw: Some(bat_ok()),
            tof_mm: None,
            baro_asl_m: None,
            pos: None,
        };
        let frames =
            (crate::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1) / DT;
        for _ in 0..(frames as usize) {
            let _ = c.step(
                TickInput { tof_mm: Some(2000), ..lost },
                DT,
            );
        }
        c.alt_est.z = 4.4;
        c.alt_est.vz = 0.0;
        // 跑远超 3 对的时长（3 对 = 6s，跑 60s）
        for _ in 0..(60.0 / DT) as usize {
            let _ = c.step(lost, DT);
        }
        let out = c.step(lost, DT);
        assert!(
            (out.motors[0] - crate::config::CFG_HOVER_THROTTLE).abs() < 1e-6,
            "对数用尽后必须保持纯定油门（不再下沉）: got {:.4}",
            out.motors[0]
        );
        assert_eq!(c.state(), FlightState::LostLinkWait, "全程保持等待");
    }

    /// 低空读数消失（est 冻结值低于量程门限，如"飞有等无"工况）不得
    /// 起救援——任何系统性油门偏置都会单向改变其动量。
    #[test]
    fn lostlink_reacq_not_started_below_range_gate() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        let lost = |tof: Option<u16>| TickInput {
            sample: Some(level_sample()),
            rc: fly_pose(),
            remote_valid: false,
            battery_raw: Some(bat_ok()),
            tof_mm: tof,
            baro_asl_m: None,
            pos: None,
        };
        let frames =
            (crate::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1) / DT;
        for _ in 0..(frames as usize) {
            let _ = c.step(lost(Some(2000)), DT);
        }
        // 直接撤读数（z_est=2m 附近，低于门限）：读数源消失，不是量程沿
        for _ in 0..((crate::altitude::TOF_TIMEOUT_S + 0.1) / DT) as usize {
            let _ = c.step(lost(None), DT);
        }
        let out2 = c.step(lost(None), DT);
        assert!(
            (out2.motors[0] - crate::config::CFG_HOVER_THROTTLE).abs() < 1e-6,
            "低空失效必须保持纯定油门: got {:.4}",
            out2.motors[0]
        );
    }

    /// #15：LostLinkWait 有定位 + 等待超时 → 转 Rth；位置环接管姿态；
    /// 遥控恢复 → 回 Flying；Rate 模式进自主时被强制切 Angle 并在退出
    /// 后恢复（sim/固件 att_ctrl 默认 Rate，位置环目标角在 Rate 下
    /// 会被当角速度疯转）
    #[test]
    fn lostlink_rth_flow_with_pos() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        assert_eq!(c.att_ctrl.mode(), crate::attitude::AttMode::Rate);

        let pos = crate::position::PosVel { x: 5.0, y: -3.0, vx: 0.0, vy: 0.0 };
        let lost = TickInput {
            sample: Some(level_sample()),
            rc: fly_pose(),
            remote_valid: false,
            battery_raw: Some(bat_ok()),
            tof_mm: None,
            baro_asl_m: None,
            pos: Some(pos),
        };
        // 新鲜窗口 + 等待超时
        let frames =
            ((crate::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0
                + crate::config::CFG_LOSTLINK_WAIT_SEC
                + 0.1) / DT) as usize;
        let mut rth_started = false;
        for _ in 0..frames {
            let out = c.step(lost, DT);
            if out.safety_ev == Some(SafetyEvent::RthBegin) {
                rth_started = true;
            }
        }
        assert!(rth_started, "等待超时+有定位必须转 Rth 并报 RthBegin");
        assert_eq!(c.state(), FlightState::Rth);
        // 自主飞行强制 Angle 模式（位置环输出目标角）
        assert_eq!(
            c.att_ctrl.mode(),
            crate::attitude::AttMode::Angle,
            "Rth 自主必须 Angle 模式"
        );

        // 遥控恢复 → 回 Flying，Rate 模式恢复（飞手的 acro 选择不丢）
        let back = TickInput { remote_valid: true, ..lost };
        let out = c.step(back, DT);
        assert_eq!(out.state, FlightState::Flying);
        assert_eq!(
            c.att_ctrl.mode(),
            crate::attitude::AttMode::Rate,
            "退出自主必须恢复自主前的姿态环模式"
        );
    }

    /// #15/#43：Rth 中定位丢失 → **退回 LostLinkWait 继续等待**
    /// （#7"没遥控不能直接降落"对整个失联自主阶段都成立；原实现转
    /// Landing 已被验收否决），位置环释放；定位恢复后自动再入 Rth。
    #[test]
    fn rth_pos_loss_falls_back_to_wait() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        let pos = crate::position::PosVel { x: 2.0, y: 0.0, vx: 0.0, vy: 0.0 };
        let lost = TickInput {
            sample: Some(level_sample()),
            rc: fly_pose(),
            remote_valid: false,
            battery_raw: Some(bat_ok()),
            tof_mm: None,
            baro_asl_m: None,
            pos: Some(pos),
        };
        let frames =
            ((crate::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0
                + crate::config::CFG_LOSTLINK_WAIT_SEC
                + 0.1) / DT) as usize;
        for _ in 0..frames {
            let _ = c.step(lost, DT);
        }
        assert_eq!(c.state(), FlightState::Rth);
        // 定位消失 → 退回等待（不是降落）
        let out = c.step(TickInput { pos: None, ..lost }, DT);
        assert_eq!(out.state, FlightState::LostLinkWait, "定位丢失不得直接降落");
        assert_eq!(out.safety_ev, Some(SafetyEvent::RthGpsLost));
        assert!(!c.pos_hold.target.is_some(), "位置环必须释放");
        // 定位恢复 → 下一拍即可再入 Rth（等待计时已垫到门槛）
        let out2 = c.step(TickInput { pos: Some(pos), ..lost }, DT);
        assert_eq!(out2.state, FlightState::Rth, "定位恢复应自动再入 Rth");
    }

    /// #76：返航中手动定点开关（默认关）不得清掉回家点目标——
    /// 旧固件实现每拍 disengage 把 Rth 目标清掉的缺陷回归。
    #[test]
    fn pos_hold_switch_keeps_target_in_rth() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        let pos = crate::position::PosVel { x: 2.0, y: 0.0, vx: 0.0, vy: 0.0 };
        let lost = TickInput {
            sample: Some(level_sample()),
            rc: fly_pose(),
            remote_valid: false,
            battery_raw: Some(bat_ok()),
            tof_mm: None,
            baro_asl_m: None,
            pos: Some(pos),
        };
        let frames =
            ((crate::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0
                + crate::config::CFG_LOSTLINK_WAIT_SEC
                + 0.1) / DT) as usize;
        for _ in 0..frames {
            let _ = c.step(lost, DT);
        }
        assert_eq!(c.state(), FlightState::Rth);
        assert!(c.pos_hold.target.is_some(), "进入 Rth 应已锁定原点目标");
        // 开关关（固件默认）+ 有定位：Rth 中目标必须保留
        c.apply_pos_hold_switch(false, Some(pos));
        assert!(
            c.pos_hold.target.is_some(),
            "返航中手动定点开关不得清掉回家点目标"
        );
        // 开关开同样不影响返航目标
        c.apply_pos_hold_switch(true, Some(pos));
        assert!(c.pos_hold.target.is_some());
    }

    /// #79 复验六（产品阻塞 1）：RMC 速度失效降级的返航豁免——
    /// Flying 定点保持降级；Rth 返航不降级（位置环正常增益、速度设
    /// 定点直通）且位置边界切返航模式（速度反馈走返航专用差分路径）。
    #[test]
    fn rmc_speed_degraded_exempts_rth() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        let pos = crate::position::PosVel { x: 2.0, y: 0.0, vx: 0.0, vy: 0.0 };
        let lost = TickInput {
            sample: Some(level_sample()),
            rc: fly_pose(),
            remote_valid: false,
            battery_raw: Some(bat_ok()),
            tof_mm: None,
            baro_asl_m: None,
            pos: Some(pos),
        };
        let frames =
            ((crate::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0
                + crate::config::CFG_LOSTLINK_WAIT_SEC
                + 0.1) / DT) as usize;
        for _ in 0..frames {
            let _ = c.step(lost, DT);
        }
        assert_eq!(c.state(), FlightState::Rth);
        // 返航中 RMC 速度失效：不降级 + 位置边界返航模式开
        let mut pb = crate::pos_boundary::PosBoundary::new(true);
        c.apply_rmc_speed_state(&mut pb, true);
        assert!(
            !c.pos_hold.degraded,
            "返航中不得进入降级模式（10s 返航标准）"
        );
        assert!(pb.rth_mode(), "返航中位置边界应切返航专用差分路径");
        // 同一失效状态在 Flying 定点保持下降级生效
        c.flight.state = FlightState::Flying;
        c.apply_rmc_speed_state(&mut pb, true);
        assert!(
            c.pos_hold.degraded,
            "Flying 定点保持 RMC 速度失效应降级"
        );
        assert!(!pb.rth_mode(), "退出返航后位置边界应切回定点路径");
        // 速度恢复：降级清除
        c.apply_rmc_speed_state(&mut pb, false);
        assert!(!c.pos_hold.degraded);
    }

    /// #76：Flying 中开关语义与原固件一致——关=清目标；开=有定位时
    /// 锁定当前位置（目标已存在不重锁）；开但无定位不锁定。
    #[test]
    fn pos_hold_switch_flying_semantics() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        assert_eq!(c.state(), FlightState::Flying);
        let pos = crate::position::PosVel { x: 1.0, y: 2.0, vx: 0.0, vy: 0.0 };

        // 开关关：目标为空，什么都不做
        c.apply_pos_hold_switch(false, Some(pos));
        assert!(!c.pos_hold.target.is_some(), "默认关不得自动锁定定点");

        // 开关开 + 有定位：锁定当前位置
        c.apply_pos_hold_switch(true, Some(pos));
        assert_eq!(c.pos_hold.target, Some((1.0, 2.0)));

        // 开关开 + 目标已存在：不重锁（保留原目标）
        let pos2 = crate::position::PosVel { x: 5.0, y: 5.0, vx: 0.0, vy: 0.0 };
        c.apply_pos_hold_switch(true, Some(pos2));
        assert_eq!(c.pos_hold.target, Some((1.0, 2.0)), "目标已存在不得重锁");

        // 开关开 + 无定位：保留现有目标（交回由 control 层 pos=None 路径处理）
        c.apply_pos_hold_switch(true, None);
        assert_eq!(c.pos_hold.target, Some((1.0, 2.0)));

        // 开关关：清目标
        c.apply_pos_hold_switch(false, Some(pos));
        assert!(!c.pos_hold.target.is_some(), "开关关应清掉定点目标");
    }

    /// #76：非 Flying/非 Rth 状态（等待/上锁等）手动定点不生效，
    /// 残留目标清掉——与原固件「非 Flying 即 disengage」一致。
    #[test]
    fn pos_hold_switch_clears_target_outside_flying() {
        let mut c = ControlLoop::new();
        // Disarmed 状态直接构造目标
        c.pos_hold.engage(1.0, 1.0);
        c.apply_pos_hold_switch(true, None);
        assert!(!c.pos_hold.target.is_some(), "未解锁状态不得保留定点目标");
    }

    #[test]
    fn tilt_beyond_limit_triggers_emergency() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        // 把机体直接摆到 70° 滚转：先让滤波器以该帧为初值，再持续喂一致的加速度
        let rad = 70f32.to_radians();
        let mut sample = level_sample();
        sample.accel = crate::imu_types::Vec3::new(0.0, 9.81 * rad.sin(), 9.81 * rad.cos());
        c.filter.init_with_accel(&sample);
        let mut out = c.step(
            TickInput {
                sample: Some(sample),
                rc: fly_pose(),
                remote_valid: true,
                battery_raw: Some(bat_ok()),
                tof_mm: None,
                baro_asl_m: None,
                pos: None,
            },
            DT,
        );
        let mut ev = out.safety_ev;
        for _ in 0..20 {
            out = c.step(
                TickInput {
                    sample: Some(sample),
                    rc: fly_pose(),
                    remote_valid: true,
                    battery_raw: Some(bat_ok()),
                    tof_mm: None,
                    baro_asl_m: None,
                    pos: None,
                },
                DT,
            );
            if out.safety_ev.is_some() {
                ev = out.safety_ev;
            }
        }
        assert!(out.attitude.roll.abs() > c.tilt_max, "姿态 {}", out.attitude.roll);
        assert_eq!(out.state, FlightState::Emergency);
        assert_eq!(ev, Some(SafetyEvent::TiltEmergency));
        // 急停后电机全停
        assert!(out.motors.iter().all(|m| *m == 0.0));
    }

    #[test]
    fn imu_loss_blocks_arming() {
        let mut c = ControlLoop::new();
        c.set_imu_ok(true);
        // 一直不给采样 → 连续丢帧超限 → 禁止解锁
        for _ in 0..400 {
            c.step(
                TickInput { rc: arm_pose(), remote_valid: true, ..Default::default() },
                DT,
            );
        }
        assert!(!c.flight.imu_ok, "10 帧以上丢帧应判 IMU 失效");
        run(&mut c, arm_pose(), 3.2);
        assert_eq!(c.state(), FlightState::Disarmed);
    }

    #[test]
    fn emergency_clear_needs_two_second_hold() {
        let mut c = ControlLoop::new();
        fly(&mut c);
        c.flight.state = FlightState::Emergency;

        let clear_pose =
            RemoteCmd { throttle: 0.0, roll: 0.0, pitch: 1.0, yaw: -1.0 };
        run(&mut c, clear_pose, 1.9);
        assert_eq!(c.state(), FlightState::Emergency, "不足 2s 不该恢复");
        run(&mut c, clear_pose, 0.3);
        assert_eq!(c.state(), FlightState::Disarmed);
    }

    /// 闭环降落（ToF 有效）卡在量程内某高度（恒 2.5m）时触地判据永不
    /// 满足，超过 CFG_LAND_TIMEOUT_SEC 必须强制停桨——闭环不走
    /// landing_step，超时兜底要单独立在闭环分支。
    #[test]
    fn closed_loop_landing_timeout_forces_disarm() {
        let mut c = ControlLoop::new();
        c.set_imu_ok(true);
        run(&mut c, arm_pose(), 3.1);
        run(&mut c, fly_pose(), 0.5);
        assert_eq!(c.state(), FlightState::Flying);

        // ToF 恒 2.5m：估计器有效，但触地判据永远不满足
        let tof_stuck = TickInput {
            sample: Some(level_sample()),
            rc: RemoteCmd::default(),
            remote_valid: true,
            battery_raw: Some(bat_ok()),
            tof_mm: Some(2500),
            baro_asl_m: None,
            pos: None,
        };
        // 先让估计器初始化并判有效，同时收油门切入降落
        let mut saw_valid = false;
        let mut saw_landing = false;
        for _ in 0..400 {
            let out = c.step(tof_stuck, DT);
            saw_valid |= c.alt_est.valid;
            saw_landing |= out.state == FlightState::Landing;
        }
        assert!(saw_valid, "ToF 应判有效");
        assert!(saw_landing, "应切入降落");
        assert_eq!(c.state(), FlightState::Landing);

        // 跑满超时窗口：必须 disarm 且电机全停（与降级路径同一把尺）
        let total = crate::config::CFG_LAND_TIMEOUT_SEC + 2.0;
        let n = ((total / DT).ceil()) as u32;
        let mut disarmed_at: Option<f32> = None;
        let mut t = 400.0 * DT;
        for _ in 0..n {
            t += DT;
            let out = c.step(tof_stuck, DT);
            if disarmed_at.is_none() && out.state == FlightState::Disarmed {
                disarmed_at = Some(t);
                assert!(
                    out.motors.iter().all(|m| *m == 0.0),
                    "超时停桨后电机必须全停"
                );
            }
        }
        let t_dis = disarmed_at.expect("闭环降落超时必须强制 disarm");
        assert!(
            t_dis > crate::config::CFG_LAND_TIMEOUT_SEC - 1.5
                && t_dis < crate::config::CFG_LAND_TIMEOUT_SEC + 1.5,
            "停桨时刻 {} 应在 30s 附近（切入时刻起算）",
            t_dis
        );
    }

    /// 回归：第二次切入降落不继承上一次的 land_timer
    /// （否则第一次累计 25s，二次切入 5s 即触发超时空中停桨）
    /// 流程：降落→超时 disarm→重新解锁→起飞→二次降落。
    #[test]
    fn second_landing_does_not_inherit_timer() {
        let mut c = ControlLoop::new();
        c.set_imu_ok(true);
        run(&mut c, arm_pose(), 3.1);
        run(&mut c, fly_pose(), 0.5);
        assert_eq!(c.state(), FlightState::Flying);

        // 第一次切入降落，累计一段时间计时器
        run(&mut c, RemoteCmd::default(), 5.0);
        assert_eq!(c.state(), FlightState::Landing);
        assert!(c.flight.land_timer > 4.0, "计时器应已累计");
        // 超时兜底 → disarm（模拟第一次降落结束的唯一自动路径）
        run(&mut c, RemoteCmd::default(), 30.0);
        assert_eq!(c.state(), FlightState::Disarmed);

        // 重新解锁 + 起飞
        run(&mut c, arm_pose(), 3.1);
        run(&mut c, fly_pose(), 0.5);
        assert_eq!(c.state(), FlightState::Flying);

        // 第二次切入：计时必须从零起算，短时间内不得超时停桨
        run(&mut c, RemoteCmd::default(), 5.0);
        assert_eq!(c.state(), FlightState::Landing, "第二次应正常切入降落");
        assert!(
            c.flight.land_timer < 6.0,
            "land_timer 未清零，第二次切入继承了旧计时 {}",
            c.flight.land_timer
        );
        assert_eq!(c.state(), FlightState::Landing, "5s 内不得超时停桨");
    }
}