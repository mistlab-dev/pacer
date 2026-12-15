/// 诊断：阻尼关时定油门爬升的来源——偏置 or 噪声？
use pacer_sim::scenario::{bat_ok, fly_pose, Rig};

fn main() {
    for seed in [1u32, 2, 3] {
        for zero_noise in [false, true] {
            let mut r = Rig::new_with_seed(seed * 7919 + 13);
            r.plant.v_damping_on = false;
            r.plant.noise_zero = zero_noise;
            r.arm_and_takeoff();
            r.run(1.0, fly_pose(), true, bat_ok());
            r.rc_frame_period = None;
            let _ = r.run(
                pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
                fly_pose(), true, bat_ok(),
            );
            r.tof_on = false;
            let mut sum_a = 0f32;
            let mut n = 0u32;
            print!("seed={} zero_noise={} |", seed, zero_noise);
            for k in 0..(360.0 / 0.0025) as u32 {
                r.tick(fly_pose(), true, bat_ok());
                let t = k as f32 * 0.0025;
                sum_a += r.plant.az_lin;
                n += 1;
                for tt in [60.0, 180.0, 360.0] {
                    if (t - tt).abs() < 0.0013 {
                        print!(" t={:.0} alt={:.2} vz={:+.4} mean_a={:+.5} |",
                            t, r.plant.altitude, r.plant.vz, sum_a / n as f32);
                    }
                }
            }
            println!();
        }
    }
}
