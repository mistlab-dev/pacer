/// 临时实验（五审，跑完删）：盲悬停能撑多久——多 seed 生存时间统计
/// 失败判据：落地 或 偏离进入高度 >1.0m（2.19m 起步，1m 已是"明显失守"）
use pacer_sim::scenario::{bat_ok, fly_pose, Rig};

fn main() {
    let n: u32 = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(16);
    for damping in [true, false] {
        let mut times = Vec::new();
        for seed in 1..=n {
            let mut r = Rig::new_with_seed(seed * 104729 + 7);
            r.tof_on = false;
            r.plant.v_damping_on = damping;
            r.arm_and_takeoff();
            r.run(1.0, fly_pose(), true, bat_ok());
            r.rc_frame_period = None;
            let _ = r.run(
                pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
                fly_pose(), true, bat_ok(),
            );
            let enter = r.plant.altitude;
            let mut fail_t = 360.0;
            for k in 0..(360.0 / 0.0025) as u32 {
                r.tick(fly_pose(), true, bat_ok());
                let t = k as f32 * 0.0025;
                if r.plant.altitude <= 0.0
                    || (r.plant.altitude - enter).abs() > 1.0 {
                    fail_t = t;
                    break;
                }
            }
            times.push(fail_t);
        }
        times.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let med = times[(n as usize) / 2];
        println!("damping={} n={} 生存时间(偏离>1m或落地): 中位 {:.0}s  min {:.0}s  p25 {:.0}s  p75 {:.0}s  360s 全程 {:}/{}",
            damping, n, med, times[0], times[(n as usize)/4], times[3*(n as usize)/4],
            times.iter().filter(|&&t| t >= 360.0).count(), n);
    }
}
