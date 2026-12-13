use std::env;
use std::fs::File;
use std::io::Write;
use std::path::PathBuf;

fn main() {
    // 将 memory.x 放到 OUT_DIR 并加入链接搜索路径 (cortex-m-rt link.x INCLUDE memory.x)
    let out = &PathBuf::from(env::var_os("OUT_DIR").unwrap());
    File::create(out.join("memory.x"))
        .unwrap()
        .write_all(include_bytes!("memory.x"))
        .unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    // 这里再声明一次 -Tlink.x：RUSTFLAGS 一旦被外部设置（CI 的 -D warnings、各种工具），
    // 会整体盖掉 .cargo/config.toml 里的 target.rustflags；链接脚本丢失后 rust-lld 仍会
    // "成功"产出一个没有入口点的镜像。build script 的 link-arg 不受 RUSTFLAGS 影响。
    println!("cargo:rustc-link-arg=-Tlink.x");
    println!("cargo:rerun-if-changed=memory.x");
}
