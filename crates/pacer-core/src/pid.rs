//! PID 控制器 — 抗积分饱和 + 输出限幅
//!
//! P — 比例 / I — 梯形积分 + 限幅 (防 windup) / D — 后向差分

use crate::math_util::clampf;

#[derive(Debug, Clone, Default)]
pub struct Pid {
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub integral_limit: f32,
    pub output_limit: f32,
    integral: f32,
    prev_error: f32,
    output: f32,
    /// D 项低通时间常数（s）
    pub d_tau: f32,
    /// D 项滤波状态
    d_state: f32,
}

impl Pid {
    /// 对应 C `pid_init`
    pub fn new(kp: f32, ki: f32, kd: f32, integral_limit: f32, output_limit: f32) -> Self {
        Pid {
            kp,
            ki,
            kd,
            integral_limit,
            output_limit,
            integral: 0.0,
            prev_error: 0.0,
            output: 0.0,
            d_tau: 0.02,
            d_state: 0.0,
        }
    }

    /// 对应 C `pid_compute`
    pub fn compute(&mut self, error: f32, dt: f32) -> f32 {
        /* P */
        let p = self.kp * error;

        /* I — 矩形积分 error*dt + 限幅 */
        self.integral += error * dt;
        if self.integral_limit > 0.0 {
            self.integral = clampf(self.integral, -self.integral_limit, self.integral_limit);
        }
        let i = self.ki * self.integral;

        /* D：后向差分 + PT1 低通 */
        //
        // 400Hz 上直接对陀螺噪声做纯差分，D 项会被噪声顶到限幅：仿真里四路电机每拍在 0
        // 和 1 之间继电器式抖振，平均推力比指令高出一大截（高度环因此被顶起来）。
        // 真机上同样的抖振会让电机和电调发热。所以 D 项必须低通。
        let d_raw = if dt > 1e-6 {
            self.kd * (error - self.prev_error) / dt
        } else {
            0.0
        };
        self.prev_error = error;
        let alpha = if self.d_tau > 1e-6 { dt / (self.d_tau + dt) } else { 1.0 };
        self.d_state += (d_raw - self.d_state) * alpha;
        let d = self.d_state;

        /* 合计 + 输出限幅 */
        let out = p + i + d;
        let out = if self.output_limit > 0.0 {
            clampf(out, -self.output_limit, self.output_limit)
        } else {
            out
        };
        self.output = out;
        out
    }

    /// 对应 C `pid_reset`
    pub fn reset(&mut self) {
        self.integral = 0.0;
        self.prev_error = 0.0;
        self.d_state = 0.0;
        self.output = 0.0;
    }

    /// 对应 C `pid_set_gains`
    pub fn set_gains(&mut self, kp: f32, ki: f32, kd: f32) {
        self.kp = kp;
        self.ki = ki;
        self.kd = kd;
    }

    pub fn output(&self) -> f32 {
        self.output
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn p_only() {
        let mut pid = Pid::new(2.0, 0.0, 0.0, 0.0, 10.0);
        assert_eq!(pid.compute(1.0, 0.01), 2.0);
    }

    #[test]
    fn integral_windup_limit() {
        let mut pid = Pid::new(0.0, 1.0, 0.0, 0.5, 10.0);
        for _ in 0..100 {
            pid.compute(1.0, 0.01);
        }
        // integral 钳位 0.5, i = 0.5
        assert_eq!(pid.output(), 0.5);
    }

    #[test]
    fn output_limit() {
        let mut pid = Pid::new(5.0, 0.0, 0.0, 0.0, 1.0);
        assert_eq!(pid.compute(1.0, 0.01), 1.0);
        assert_eq!(pid.compute(-1.0, 0.01), -1.0);
    }

    #[test]
    fn derivative() {
        let mut pid = Pid::new(0.0, 0.0, 1.0, 0.0, 10.0);
        pid.compute(0.0, 0.01);
        // d = (1-0)/0.01 = 100 → 输出限幅钳位到 10
        let out = pid.compute(1.0, 0.01);
        assert_eq!(out, 10.0);
    }
}
