//! pacer-sim 命令行：跑场景、打表、给结论
//!
//! 用法：
//!   cargo run -p pacer-sim            跑全部场景
//!   cargo run -p pacer-sim -- balance 只跑指定场景
//!   cargo run -p pacer-sim -- -v      带逐帧表
//!   cargo run -p pacer-sim -- --csv nominal > nominal.csv

use pacer_sim::scenario::{self, Report};
use std::env;
use std::process::ExitCode;

fn print_table(r: &Report) {
    if r.frames.is_empty() {
        return;
    }
    println!(
        "  {:>6}  {:<10} {:>8} {:>8} {:>7} {:>7} {:>8} {:>5}",
        "t[s]", "state", "est[°]", "roll[°]", "thr", "alt[m]", "alt_est", "hold"
    );
    let mut last_t = -1.0f32;
    for f in &r.frames {
        // 每 0.25s 打一行，避免刷屏
        if f.t - last_t < 0.24 {
            continue;
        }
        last_t = f.t;
        println!(
            "  {:>6.2}  {:<10} {:>8.2} {:>8.2} {:>7.3} {:>7.2} {:>8.2} {:>5}",
            f.t,
            format!("{:?}", f.state),
            f.roll,
            f.plant_roll,
            f.thrust,
            f.altitude,
            f.alt_est,
            if f.hold { "on" } else { "-" }
        );
    }
}

fn print_csv(r: &Report) {
    println!("t,state,est_roll_deg,plant_roll_deg,thrust,altitude_m,alt_est_m,alt_hold");
    for f in &r.frames {
        println!(
            "{:.3},{:?},{:.3},{:.3},{:.4},{:.3},{:.3},{}",
            f.t, f.state, f.roll, f.plant_roll, f.thrust, f.altitude, f.alt_est, f.hold
        );
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let csv = args.iter().any(|a| a == "--csv");
    let verbose = args.iter().any(|a| a == "-v" || a == "--verbose");
    let names: Vec<String> = args.iter().filter(|a| !a.starts_with('-')).cloned().collect();

    if std::env::args().any(|a| a == "--diag-360") {
        scenario::diag_360s();
        std::process::exit(0);
    }
    let scenarios = scenario::all();
    let mut failed = 0;
    let mut ran = 0;

    for f in scenarios {
        let r = f();
        if !names.is_empty() && !names.iter().any(|n| n == r.name) {
            continue;
        }
        ran += 1;
        if csv {
            print_csv(&r);
            continue;
        }
        println!("\n=== {} ===", r.name);
        if verbose {
            print_table(&r);
        }
        println!("{}", r.line());
        if !r.ok {
            failed += 1;
        }
    }

    if !csv {
        println!("\n{} 个场景, {} 通过, {} 失败", ran, ran - failed, failed);
    }
    if failed > 0 {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    }
}