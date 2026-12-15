/// 临时实验（五审，跑完删）：零噪声下伺服是否稳在 0（切割伺服缺陷 vs 噪声游走）
use pacer_sim::scenario::{bat_ok, fly_pose, Rig};

fn main() {
    for damping in [true, false] {
        let mut r = Rig::new_with_seed(0x5EED);
        r.tof_on = false;
        r.plant.v_damping_on = damping;
        r.plant.noise_zero = true;
        r.arm_and_takeoff();
        r.run(1.0, fly_pose(), true, bat_ok());
        r.rc_frame_period = None;
        let _ = r.run(
            pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
            fly_pose(), true, bat_ok(),
        );
        println!("damping={} 进等待 alt={:.3}", damping, r.plant.altitude);
        let mut landed = None;
        for k in 0..(360.0 / 0.0025) as u32 {
            r.tick(fly_pose(), true, bat_ok());
            let t = k as f32 * 0.0025;
            if r.plant.altitude <= 0.0 && landed.is_none() { landed = Some(t); break; }
            if (t - 30.0).abs() < 0.0013 || (t - 60.0).abs() < 0.0013
                || (t - 120.0).abs() < 0.0013 || (t - 180.0).abs() < 0.0013
                || (t - 240.0).abs() < 0.0013 || (t - 300.0).abs() < 0.0013 {
                println!("  t={:.0}s alt={:.3} vz_true={:.5} blind={:.5} e={:.5} thr_i={:.4}",
                    t, r.plant.altitude, r.plant.vz, r.ctrl.blind_vz.vz,
                    r.ctrl.blind_vz.vz - r.plant.vz, r.ctrl.no_tof_thr_i);
            }
        }
        println!("damping={} landed_at={:?} final_alt={:.3}", damping, landed, r.plant.altitude);
    }
}
