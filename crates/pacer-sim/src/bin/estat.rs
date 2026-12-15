/// 临时统计实验（五审，跑完删）：多 seed 下 e 的均值/分布
use pacer_sim::scenario::{bat_ok, fly_pose, Rig};

fn main() {
    let n: u32 = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(8);
    println!("seed | damping | e@60 | e@120 | e@180 | e@240 | e@300 | min_alt | landed");
    for seed in 1..=n {
        for damping in [true, false] {
            let mut r = Rig::new_with_seed(seed * 7919 + 13);
            r.tof_on = false;
            r.plant.v_damping_on = damping;
            r.arm_and_takeoff();
            r.run(1.0, fly_pose(), true, bat_ok());
            r.rc_frame_period = None;
            let _ = r.run(
                pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
                fly_pose(), true, bat_ok(),
            );
            let mut es = [0f32; 5];
            let mut landed = None;
            let mut min_alt = r.plant.altitude;
            for k in 0..(360.0 / 0.0025) as u32 {
                r.tick(fly_pose(), true, bat_ok());
                let t = k as f32 * 0.0025;
                let e = r.ctrl.blind_vz.vz - r.plant.vz;
                for (i, &tt) in [60.0, 120.0, 180.0, 240.0, 300.0].iter().enumerate() {
                    if (t - tt).abs() < 0.0013 { es[i] = e; }
                }
                min_alt = min_alt.min(r.plant.altitude);
                if r.plant.altitude <= 0.0 && landed.is_none() {
                    landed = Some(t);
                    break;
                }
            }
            println!("{:>4} | {:>7} | {:>6.4} | {:>6.4} | {:>6.4} | {:>6.4} | {:>6.4} | {:>7.2} | {:?}",
                seed, damping, es[0], es[1], es[2], es[3], es[4], min_alt,
                landed.map(|t| format!("{:.0}s", t)).unwrap_or_else(|| format!("no alt={:.2}", r.plant.altitude)));
        }
    }
}
