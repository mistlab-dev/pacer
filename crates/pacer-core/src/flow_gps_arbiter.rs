//! #86 第 6 条：光流 / GPS 位置源互斥仲裁（芯片无关软件层）。
//!
//! 光流与 GPS 同时启用时，同一时刻**只有一个活跃源**向控制器提供
//! 位置和速度（`TickInput.pos` 单一入口）。规则（议题第 6 条）：
//!
//! - 以**最近一次 Fresh 的源**为活跃源，并保持当前活跃源的稳定性
//!   （活跃源 Fresh 期间绝不切换）；
//! - 源切换必须经过与既有 `pos_boundary` 状态机一致的 Unhealthy /
//!   NoNewData 冷却——活跃源失效（Unhealthy/超时）后进入冷却期，
//!   冷却期内即使另一源 Fresh 也不切换（禁止两个 Fresh 源直接互
//!   换）；冷却期满且另一源 Fresh 才切换；
//! - 双向切换（光流 → GPS、GPS → 光流）同一套规则；
//! - 切换时把定点目标点重置为新源当前的位置（上层经
//!   `ControlLoop::apply_pos_hold_switch` 的重新锁定语义实现：切源
//!   沿清定点目标，之后 apply_pos_hold_switch 用新源当前位置重锁）；
//!   不做跨源坐标换算，不混合两个源的数据；
//! - 只有光流 / 只有 GPS / 两者都失效 / 一种不存在：退化为单源或
//!   无源，行为与既有链路一致（不影响手动飞行）。
//!
//! 坐标口径：两个源都产出世界系水平位置（x=北、y=东）——GPS 经
//! `local_pos_from_fix`（#27，相对家点），光流经积分器（切入基准 +
//! 相对位移，#86 第 7 条）。**两源坐标基准不同**（GPS=家点、光流=
//! 切入点），因此切换时必须重置定点目标为新源当前位置、绝不跨源
//! 换算——仲裁单测用两源坐标差别很大的数据证明这一点。
//!
//! 冷却时长 `CFG_FLOW_GPS_SWITCH_COOLDOWN_S`：与 pos_boundary 的
//! max_age（1.0s）同量级——失效源被判定 Unhealthy 需要超时窗，冷却
//! 期保证「失效 → 冷却 → 切换」的时序与既有 Unhealthy/NoNewData
//! 语义一致，且明显长于一次控制拍（2.5ms），杜绝同拍互换。

use crate::math_util::clampf;
use crate::position::PosVel;

/// 光流/GPS 位置源
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PosSourceKind {
    /// 未启用任何源
    None,
    /// GPS（#24 pos_boundary 链路）
    Gps,
    /// 光流（#86 A 部分：换算 + 积分 → pos_boundary 同族链路）
    Flow,
}

/// 仲裁配置
#[derive(Debug, Clone, Copy)]
pub struct FlowGpsArbiterConfig {
    /// 源切换冷却时长（s）。活跃源失效后至少等此时长才允许切到另一
    /// 源（与 pos_boundary Unhealthy/超时语义同量级；禁止 Fresh 直换）。
    pub switch_cooldown_s: f32,
    /// 活跃源失效判定窗（s）：活跃源超过此时长无 Fresh 输出即判失效
    /// （进入冷却）。与 PosHealthConfig::max_age_s 同量级。
    pub active_lost_s: f32,
}

impl Default for FlowGpsArbiterConfig {
    fn default() -> Self {
        FlowGpsArbiterConfig {
            switch_cooldown_s: crate::config::CFG_FLOW_GPS_SWITCH_COOLDOWN_S,
            active_lost_s: 1.0,
        }
    }
}

/// 光流 / GPS 位置源仲裁器
///
/// 每控制拍调用一次 [`FlowGpsArbiter::update`]：传入两个源本拍的
/// 可用输出（None = 未装/无新数据/不健康——与 `TickInput.pos` 的
/// None 语义一致），返回本拍应交给控制器的位置（活跃源的数据）。
#[derive(Debug, Clone, Copy)]
pub struct FlowGpsArbiter {
    cfg: FlowGpsArbiterConfig,
    /// 当前活跃源
    active: PosSourceKind,
    /// 活跃源最近一次 Fresh 的时刻（μs）
    active_fresh_us: Option<u64>,
    /// 冷却起始时刻（μs；None = 不在冷却期）
    cooldown_start_us: Option<u64>,
    /// 本拍是否发生了源切换（诊断/上层重置定点目标用）
    switched_this_tick: bool,
    /// 切换后的新活跃源（诊断可见；未切换时与 active 相同）
    last_switch_from: Option<PosSourceKind>,
}

impl FlowGpsArbiter {
    pub fn new() -> Self {
        Self::with_config(FlowGpsArbiterConfig::default())
    }

    pub fn with_config(cfg: FlowGpsArbiterConfig) -> Self {
        FlowGpsArbiter {
            cfg,
            active: PosSourceKind::None,
            active_fresh_us: None,
            cooldown_start_us: None,
            switched_this_tick: false,
            last_switch_from: None,
        }
    }

    pub fn active(&self) -> PosSourceKind {
        self.active
    }

    pub fn config(&self) -> &FlowGpsArbiterConfig {
        &self.cfg
    }

    /// 本拍是否发生源切换（上层据此重置定点目标为新源当前位置）
    pub fn switched_this_tick(&self) -> bool {
        self.switched_this_tick
    }

    /// 上一次切换的（旧源 → 新源）记录（诊断可见）
    pub fn last_switch(&self) -> Option<PosSourceKind> {
        self.last_switch_from
    }

    /// 每拍仲裁。
    ///
    /// * `gps`：GPS 源本拍输出（None = 未装/无新数据/不健康）。
    /// * `flow`：光流源本拍输出（同 None 语义）。
    /// * `now_us`：当前时刻（μs，与源数据时基一致）。
    ///
    /// 返回（本拍交给控制器的位置, 活跃源）。规则：
    /// 1. 无活跃源：任一源 Fresh → 直接建立（GPS 优先；初始建立/
    ///    全失效恢复不算「切换」，无需冷却）；
    /// 2. 活跃源 Fresh → 直接输出（稳定性优先，绝不切换）；
    /// 3. 活跃源 None/失效（超 active_lost_s 无 Fresh）→ 进入冷却；
    /// 4. 冷却期内：不切换（即使另一源 Fresh）——输出 None（上层
    ///    定点按既有语义断开交回手动）；
    /// 5. 冷却期满：另一源 Fresh → 切换（switched_this_tick=true）；
    ///    另一源也无 → 活跃源清空（None），输出 None。
    pub fn update(
        &mut self,
        gps: Option<PosVel>,
        flow: Option<PosVel>,
        now_us: u64,
    ) -> (Option<PosVel>, PosSourceKind) {
        self.switched_this_tick = false;
        let cooldown_us = (self.cfg.switch_cooldown_s * 1_000_000.0) as u64;
        let lost_us = (self.cfg.active_lost_s * 1_000_000.0) as u64;

        // 0. 无活跃源：任一源 Fresh → 直接建立（初始建立/全失效恢复
        //    不算「切换」，无需冷却——冷却只约束两个已建立源之间的
        //    互换）。GPS 优先（室外有 GPS 时以 GPS 为准）。
        if self.active == PosSourceKind::None {
            if let Some(pv) = gps {
                self.active = PosSourceKind::Gps;
                self.active_fresh_us = Some(now_us);
                self.cooldown_start_us = None;
                return (Some(pv), self.active);
            }
            if let Some(pv) = flow {
                self.active = PosSourceKind::Flow;
                self.active_fresh_us = Some(now_us);
                self.cooldown_start_us = None;
                return (Some(pv), self.active);
            }
            return (None, PosSourceKind::None);
        }

        // 1. 活跃源 Fresh：直接输出
        let (act_data, other) = match self.active {
            PosSourceKind::Gps => (gps, flow),
            PosSourceKind::Flow => (flow, gps),
            PosSourceKind::None => (None, None),
        };
        if let Some(pv) = act_data {
            self.active_fresh_us = Some(now_us);
            self.cooldown_start_us = None;
            return (Some(pv), self.active);
        }

        // 2. 活跃源本拍无数据：判失效（超窗）或仍在宽限
        let active_lost = match self.active_fresh_us {
            Some(t) => now_us.saturating_sub(t) > lost_us,
            None => true,
        };
        if !active_lost {
            // 宽限期内（短暂 NoNewData）：沿用既有边界语义——不输出
            // 新数据但也不切换（保持活跃源），交 None（与 pos_boundary
            // take() 过期语义一致：旧数据超窗后不再供应）。
            return (None, self.active);
        }

        // 3. 活跃源已失效：进入/延续冷却
        if self.cooldown_start_us.is_none() {
            self.cooldown_start_us = Some(now_us);
        }
        let in_cooldown = now_us
            .saturating_sub(self.cooldown_start_us.unwrap_or(now_us))
            < cooldown_us;
        if in_cooldown {
            // 冷却期内不切换（禁止两个 Fresh 源直接互换）
            return (None, self.active);
        }

        // 4. 冷却期满：另一源 Fresh → 切换；否则清活跃源
        if let Some(pv) = other {
            let from = self.active;
            self.active = match self.active {
                PosSourceKind::Gps => PosSourceKind::Flow,
                PosSourceKind::Flow => PosSourceKind::Gps,
                PosSourceKind::None => PosSourceKind::None,
            };
            if self.active != PosSourceKind::None {
                self.switched_this_tick = true;
                self.last_switch_from = Some(from);
                self.active_fresh_us = Some(now_us);
                self.cooldown_start_us = None;
                return (Some(pv), self.active);
            }
        }
        // 5. 无源可切：活跃源清空（下次任一源 Fresh 直接建立）
        self.active = PosSourceKind::None;
        self.active_fresh_us = None;
        self.cooldown_start_us = None;
        (None, PosSourceKind::None)
    }

    /// 上层在切源沿调用：清定点目标（之后 apply_pos_hold_switch 用
    /// 新源当前位置重锁——目标点=新源当前位置，不跨源换算）。
    /// 这里只提供语义说明与辅助判定，实际清目标由上层对
    /// `ControlLoop::pos_hold` 调 `disengage()` 完成。
    pub fn should_reset_hold_target(&self) -> bool {
        self.switched_this_tick
    }
}

/// 限幅（供上层对光流积分位置做防御性限幅；与 pos_boundary 差分
/// 限幅同族口径——正常定点漂移远小于此值）
pub const FLOW_POS_JUMP_LIMIT_M: f32 = 8.0;

/// 光流位置跳变防御：单拍位置增量超过限幅视为异常（积分器失效/
/// 垃圾数据），上层按 Unhealthy 处理。返回限幅后的位置。
pub fn clamp_flow_jump(prev: Option<(f32, f32)>, x: f32, y: f32) -> (f32, f32) {
    match prev {
        Some((px, py)) => {
            let dx = clampf(x - px, -FLOW_POS_JUMP_LIMIT_M, FLOW_POS_JUMP_LIMIT_M);
            let dy = clampf(y - py, -FLOW_POS_JUMP_LIMIT_M, FLOW_POS_JUMP_LIMIT_M);
            (px + dx, py + dy)
        }
        None => (x, y),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pv(x: f32, y: f32) -> Option<PosVel> {
        Some(PosVel { x, y, vx: 0.0, vy: 0.0 })
    }

    const S: u64 = 1_000_000;

    /// 双源互斥：同一时刻只有一个源的数据被输出。
    #[test]
    fn only_one_active_source() {
        let mut a = FlowGpsArbiter::new();
        // GPS 先建立活跃
        let (out, act) = a.update(pv(1.0, 1.0), None, 0);
        assert_eq!(act, PosSourceKind::Gps);
        assert!(out.is_some());
        // 下一拍两源同时 Fresh：仍只输出 GPS（活跃源稳定）
        let (out, act) = a.update(pv(1.1, 1.0), pv(100.0, 200.0), S / 100);
        assert_eq!(act, PosSourceKind::Gps);
        let o = out.expect("活跃源 Fresh 应输出");
        assert!((o.x - 1.1).abs() < 1e-4, "应输出 GPS 数据，got x={}", o.x);
    }

    /// 切换必须经过冷却：GPS 失效后（冷却期内）光流 Fresh 也不切换。
    #[test]
    fn switch_requires_cooldown() {
        let mut a = FlowGpsArbiter::new();
        a.update(pv(1.0, 1.0), None, 0);
        // GPS 失效 1.1s（超 active_lost_s），光流同拍 Fresh
        let t = 1_100_000;
        let (out, act) = a.update(None, pv(100.0, 200.0), t);
        assert_eq!(act, PosSourceKind::Gps, "冷却期内不得切换");
        assert!(out.is_none(), "冷却期内不输出另一源数据");
        // 冷却期满（再过 1.0s）且光流 Fresh → 切换
        let t2 = t + S;
        let (out, act) = a.update(None, pv(100.0, 200.0), t2);
        assert_eq!(act, PosSourceKind::Flow, "冷却期满应切换");
        assert!(a.switched_this_tick());
        let o = out.expect("切换后应输出新源数据");
        assert!((o.x - 100.0).abs() < 1e-4, "应输出光流数据");
    }

    /// 反向切换：光流 → GPS 同样经过冷却。
    #[test]
    fn reverse_switch_also_cooled() {
        let mut a = FlowGpsArbiter::new();
        a.update(None, pv(50.0, 50.0), 0);
        a.update(None, pv(50.0, 50.0), S / 100);
        // 光流失效超窗，GPS Fresh：冷却期内不切
        let (out, act) = a.update(pv(1.0, 1.0), None, 1_100_000);
        assert_eq!(act, PosSourceKind::Flow);
        assert!(out.is_none());
        // 冷却期满 → 切到 GPS
        let (out, act) = a.update(pv(1.0, 1.0), None, 2_100_000);
        assert_eq!(act, PosSourceKind::Gps);
        assert!(a.switched_this_tick());
        assert!(out.is_some());
    }

    /// 冷却期内不能直接互换：失效后立刻（同拍）两源都 Fresh 也不换。
    #[test]
    fn no_direct_swap_while_cooling() {
        let mut a = FlowGpsArbiter::new();
        a.update(pv(1.0, 1.0), None, 0);
        // GPS 失效已超窗（1.1s 无 Fresh），同拍光流 Fresh + 冷却期内
        let (out, act) = a.update(None, pv(9.0, 9.0), 1_100_000);
        assert_eq!(act, PosSourceKind::Gps);
        assert!(out.is_none());
    }

    /// 切换时目标点重置语义：switched_this_tick=true 供上层清定点
    /// 目标（重锁用新源当前位置）。这里断言标志与诊断记录。
    #[test]
    fn switch_flag_and_diagnostics() {
        let mut a = FlowGpsArbiter::new();
        a.update(pv(1.0, 1.0), None, 0);
        assert!(!a.switched_this_tick());
        let _ = a.update(None, pv(100.0, 200.0), 1_100_000);
        assert!(!a.switched_this_tick(), "冷却期不切换");
        let _ = a.update(None, pv(100.0, 200.0), 2_100_000);
        assert!(a.switched_this_tick());
        assert!(a.should_reset_hold_target());
        assert_eq!(a.last_switch(), Some(PosSourceKind::Gps), "记录旧源");
    }

    /// 只有光流：无 GPS 时光流独立建立活跃并持续供数（室内无 GPS
    /// 也能定点——#86 第 2 条）。
    #[test]
    fn flow_only_works() {
        let mut a = FlowGpsArbiter::new();
        for i in 0..10u64 {
            let (out, act) = a.update(None, pv(1.0 + i as f32 * 0.01, 2.0), i * S / 100);
            assert_eq!(act, PosSourceKind::Flow);
            assert!(out.is_some());
        }
    }

    /// 只有 GPS：行为与既有单 GPS 链路一致（光流 None 不影响）。
    #[test]
    fn gps_only_works() {
        let mut a = FlowGpsArbiter::new();
        for i in 0..10u64 {
            let (out, act) = a.update(pv(3.0, 4.0), None, i * S / 100);
            assert_eq!(act, PosSourceKind::Gps);
            assert!(out.is_some());
        }
    }

    /// 两者都失效：输出 None（不假装有位置），活跃源清空；任一源
    /// 恢复 Fresh 后重新建立（初始建立无需冷却、不算切换——冷却只
    /// 约束已建立源之间的互换）。
    #[test]
    fn both_lost_then_recover() {
        let mut a = FlowGpsArbiter::new();
        a.update(pv(1.0, 1.0), None, 0);
        // 双失效超窗：冷却期内保持旧活跃源标记（输出 None）
        let (out, act) = a.update(None, None, 3 * S);
        assert!(out.is_none());
        assert_eq!(act, PosSourceKind::Gps, "冷却期内保持旧源标记");
        // 冷却期满仍无源：活跃源清空
        let (out, act) = a.update(None, None, 4 * S);
        assert!(out.is_none());
        assert_eq!(act, PosSourceKind::None);
        // 光流恢复：直接建立（无冷却——冷却只约束已建立源间互换）
        let (out, act) = a.update(None, pv(7.0, 8.0), 5 * S);
        assert_eq!(act, PosSourceKind::Flow);
        assert!(out.is_some());
        assert!(!a.switched_this_tick(), "从 None 建立不算切换");
    }

    /// 一种传感器不存在或失效不影响其他传感器与手动飞行：GPS 未装
    /// （恒 None）、光流正常 → 光流供数；光流失效 → None（交回手动），
    /// 不产生任何假数据。
    #[test]
    fn missing_sensor_does_not_break_other() {
        let mut a = FlowGpsArbiter::new();
        // GPS 恒 None（未装）
        let (out, act) = a.update(None, pv(2.0, 2.0), 0);
        assert_eq!(act, PosSourceKind::Flow);
        assert!(out.is_some());
        // 光流失效：失效超窗 → 冷却期先保持旧活跃源标记（输出 None，
        // 手动飞行不受影响——上层 pos=None 走既有交回手动语义）；
        // 冷却期满无源可切 → 活跃源清空。
        let (out, _act) = a.update(None, None, 5 * S);
        assert!(out.is_none());
        let (out, act) = a.update(None, None, 6 * S);
        assert!(out.is_none());
        assert_eq!(act, PosSourceKind::None, "无源可切后活跃源清空");
    }

    /// 禁止跨源坐标换算：两源坐标差别很大（GPS 家点系 vs 光流切入
    /// 系），切换后输出的是新源自己的坐标（不做任何换算混合）。
    #[test]
    fn no_cross_source_coordinate_blending() {
        let mut a = FlowGpsArbiter::new();
        // GPS 家点系坐标 ~(1,1)
        a.update(pv(1.0, 1.0), None, 0);
        // 光流切入系坐标 ~(500, -300)：冷却后切换
        let _ = a.update(None, pv(500.0, -300.0), 1_100_000);
        let (out, act) = a.update(None, pv(500.5, -300.2), 2_100_000);
        assert_eq!(act, PosSourceKind::Flow);
        let o = out.expect("应有输出");
        assert!((o.x - 500.5).abs() < 1e-4 && (o.y + 300.2).abs() < 1e-4,
            "切换后必须输出光流系原坐标（不跨源换算），got ({},{})",
            o.x, o.y);
        // 反向切回 GPS：输出 GPS 家点系坐标
        let _ = a.update(pv(1.2, 1.3), None, 3_200_000 + 1_100_000);
        let (out, act) = a.update(pv(1.4, 1.5), None, 4_300_000 + 1_100_000);
        assert_eq!(act, PosSourceKind::Gps);
        let o = out.expect("应有输出");
        assert!((o.x - 1.4).abs() < 1e-4 && (o.y - 1.5).abs() < 1e-4,
            "切回 GPS 必须输出家点系原坐标，got ({},{})",
            o.x, o.y);
    }

    /// 活跃源短暂 NoNewData（宽限期内）：不切换、不输出（沿用既有
    /// 边界语义），恢复 Fresh 后继续。
    #[test]
    fn brief_nonewdata_keeps_active() {
        let mut a = FlowGpsArbiter::new();
        a.update(pv(1.0, 1.0), None, 0);
        // 宽限期内（< active_lost_s）GPS 无数据：不切换
        let (out, act) = a.update(None, pv(9.0, 9.0), 500_000);
        assert_eq!(act, PosSourceKind::Gps, "宽限期内保持活跃源");
        assert!(out.is_none());
        // 恢复 Fresh：继续
        let (out, act) = a.update(pv(1.2, 1.0), None, 600_000);
        assert_eq!(act, PosSourceKind::Gps);
        assert!(out.is_some());
    }

    /// 跳变限幅：超限增量被截断（防御积分器异常）。
    #[test]
    fn flow_jump_clamped() {
        let p = clamp_flow_jump(Some((0.0, 0.0)), 50.0, -50.0);
        assert!((p.0 - FLOW_POS_JUMP_LIMIT_M).abs() < 1e-4);
        assert!((p.1 + FLOW_POS_JUMP_LIMIT_M).abs() < 1e-4);
        let p0 = clamp_flow_jump(None, 50.0, -50.0);
        assert!((p0.0 - 50.0).abs() < 1e-6, "无前值不截断");
    }
}
