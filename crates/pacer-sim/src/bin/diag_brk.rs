//! #43 六审验收：8 seeds × 四工况统计（有/无 ToF × 阻尼开/关）。
//! 复跑：cargo run -p pacer-sim --bin diag_brk
use pacer_sim::scenario::{bat_ok, fly_pose, Rig};

fn main() {
    for tof in [true, false] {
        for damping in [true, false] {
            let mut line = String::new();
            let mut ok = 0;
            for s in 1..=8u32 {
                let mut r = Rig::new_with_seed(s * 7919);
                r.tof_on = tof;
                r.plant.v_damping_on = damping;
                r.arm_and_takeoff();
                r.run(1.0, fly_pose(), true, bat_ok());
                r.rc_frame_period = None;
                let _ = r.run(
                    pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
                    fly_pose(), true, bat_ok(),
                );
                r.tof_on = false;
                let entry = r.plant.altitude;
                let mut peak = entry;
                let mut valley = entry;
                let mut landed = false;
                let mut landed_t = 0.0f32;
                for k in 0..(360.0 / 0.0025) as u32 {
                    r.tick(fly_pose(), false, bat_ok());
                    if r.plant.altitude > peak { peak = r.plant.altitude; }
                    if r.plant.altitude < valley { valley = r.plant.altitude; }
                    if !landed && r.plant.altitude <= 0.02 {
                        landed = true;
                        landed_t = k as f32 * 0.0025;
                    }
                }
                let tag = if landed { format!("L@{:.0}s", landed_t) } else { String::new() };
                let pass = !landed && r.plant.altitude > 0.5 && r.plant.altitude < entry + 2.5;
                if pass { ok += 1; }
                line.push_str(&format!("s{}:{}{:.1}/{:.1}{} ", s,
                    tag, peak, r.plant.altitude,
                    if pass { "" } else { "!" }));
            }
            println!("[{} 阻尼{}] {}/8 {}", if tof {"有ToF"} else {"无ToF"}, if damping {"开"} else {"关"}, ok, line);
        }
    }
}
