/// 临时实验（五审，跑完删）：LPF β 对比——β 能否延长盲悬停可撑时间
use pacer_sim::scenario::{bat_ok, fly_pose, Rig};

fn run_one(seed: u32, beta: f32, damping: bool) -> (Option<f32>, f32, f32) {
    let mut r = Rig::new_with_seed(seed);
    r.ctrl.blind_vz.beta = beta;
    r.tof_on = false;
    r.plant.v_damping_on = damping;
    r.arm_and_takeoff();
    r.run(1.0, fly_pose(), true, bat_ok());
    r.rc_frame_period = None;
    let _ = r.run(
        pacer_core::remote_fsm::CFG_REMOTE_FRESHNESS_WINDOW_MS as f32 / 1000.0 + 0.1,
        fly_pose(), true, bat_ok(),
    );
    let mut landed = None;
    let enter_alt = r.plant.altitude;
    let mut max_excursion = 0.0f32;
    for k in 0..(360.0 / 0.0025) as u32 {
        r.tick(fly_pose(), true, bat_ok());
        let t = k as f32 * 0.0025;
        let dev = (r.plant.altitude - enter_alt).abs();
        max_excursion = max_excursion.max(dev);
        if r.plant.altitude <= 0.0 && landed.is_none() { landed = Some(t); break; }
    }
    (landed, max_excursion, r.plant.altitude)
}

fn main() {
    for beta in [0.04, 0.01, 0.002] {
        let mut land_cnt = 0; let mut climb_cnt = 0; let mut ok_cnt = 0;
        let mut sum_exc = 0.0;
        for seed in 1..=8u32 {
            for damping in [true, false] {
                let (landed, exc, alt) = run_one(seed * 7919 + 13, beta, damping);
                if landed.is_some() { land_cnt += 1; }
                else if alt > 6.0 { climb_cnt += 1; }
                else { ok_cnt += 1; }
                sum_exc += exc;
            }
        }
        println!("beta={:<6} 落地 {}/16  爬飞(>6m) {}/16  合格 {}/16  平均最大偏差 {:.2}m",
            beta, land_cnt, climb_cnt, ok_cnt, sum_exc / 16.0);
    }
}
