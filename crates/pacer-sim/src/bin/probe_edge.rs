/// 诊断：刹停段内部状态
use pacer_sim::scenario::{bat_ok, fly_pose, Rig};

fn main() {
    for damping in [true, false] {
        let mut r = Rig::new_with_seed(7919 + 13);
        r.plant.v_damping_on = damping;
        r.arm_and_takeoff();
        r.run(1.0, fly_pose(), true, bat_ok());
        r.rc_frame_period = None;
        let _ = r.run(
            pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
            fly_pose(), true, bat_ok(),
        );
        r.tof_on = false;
        println!("=== damping={} ===", damping);
        for k in 0..(3.0 / 0.0025) as u32 {
            r.tick(fly_pose(), true, bat_ok());
            let t = k as f32 * 0.0025;
            if k % 160 == 0 {
                println!("t={:.3} alt={:.2} vz={:+.4} blind={:+.4} thr_i={:+.4}",
                    t, r.plant.altitude, r.plant.vz, r.ctrl.blind_vz.vz, r.ctrl.no_tof_thr_i);
            }
        }
    }
}
