/// 六审实验：定油门（开环，无积分）无 ToF 等待期 360s 对照。
/// 跑完删。输出四工况（阻尼开/关 × 多 seed）最高高度/结束高度/是否落地。
use pacer_sim::scenario::{bat_ok, fly_pose, Rig};

fn main() {
    let n: u32 = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(8);
    let dur: f32 = std::env::args().nth(2).and_then(|s| s.parse().ok()).unwrap_or(360.0);
    println!("seed | damping | thr_ema | peak | end | landed@");
    for seed in 1..=n {
        for damping in [true, false] {
            let mut r = Rig::new_with_seed(seed * 7919 + 13);
            r.plant.v_damping_on = damping;
            r.arm_and_takeoff();
            r.run(1.0, fly_pose(), true, bat_ok());
            // 真实工况：飞行期 ToF 有效（定高锁高 vz≈0）；先触发失联，
            // 等待沿第一拍再关 ToF（等待期无高度读数）
            r.rc_frame_period = None;
            let _ = r.run(
                pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
                fly_pose(), true, bat_ok(),
            );
            r.tof_on = false;
            let thr_ema = r.ctrl.hover_thr_est();
            let wait_alt = r.plant.altitude;
            let mut peak = wait_alt;
            let mut landed = None;
            for k in 0..(dur / 0.0025) as u32 {
                r.tick(fly_pose(), true, bat_ok());
                let t = k as f32 * 0.0025;
                if r.plant.altitude > peak { peak = r.plant.altitude; }
                if r.plant.altitude <= 0.0 && landed.is_none() {
                    landed = Some(t);
                    break;
                }
            }
            println!("{:>4} | {:>7} | {:>7.4} | {:>8.2} | {:>8.2} | {:>8}",
                seed, damping, thr_ema, peak, r.plant.altitude,
                landed.map(|t| format!("{:.0}s", t)).unwrap_or_else(|| "no".into()));
        }
    }
}
