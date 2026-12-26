use std::{env, path::PathBuf};

fn main() {
    println!("cargo:rerun-if-env-changed=WMX3C_LIB_DIR");
    let dir = env::var_os("WMX3C_LIB_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            let build = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../build");
            if env::var("CARGO_CFG_TARGET_OS").unwrap() == "windows" {
                build.join("Release")
            } else {
                build
            }
        });
    println!("cargo:rustc-link-search=native={}", dir.display());
    println!("cargo:rustc-link-lib=dylib=wmx3c");
}
