// Compiles the C++ shim and links the WMX3 SDK. Core Motion is deliberately not linked:
// the ladder can only reach I/O and user memory.
fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    #[cfg(feature = "wmx3")]
    wmx3();
}

#[cfg(feature = "wmx3")]
fn wmx3() {
    println!("cargo:rerun-if-env-changed=WMX3_ROOT");
    println!("cargo:rerun-if-changed=shim/wmx_shim.cpp");
    let windows = std::env::var("CARGO_CFG_WINDOWS").is_ok();
    let sdk = std::env::var("WMX3_ROOT").unwrap_or_else(|_| {
        if windows { r"C:\Program Files\SoftServo\WMX3_37u0".into() } else { "/opt/wmx3".into() }
    });
    let include = std::path::Path::new(&sdk).join("include");
    assert!(include.join("WMX3Api.h").exists(), "WMX3 SDK not found in {sdk}. Set WMX3_ROOT.");

    let msvc = std::env::var("CARGO_CFG_TARGET_ENV").is_ok_and(|e| e == "msvc");
    let mut build = cc::Build::new();
    if msvc {
        build.flag("/EHsc");
        // The other samples also give WMX3 a larger stack than the 1 MB default.
        println!("cargo:rustc-link-arg=/STACK:8388608");
    }
    build.cpp(true).std("c++17").file("shim/wmx_shim.cpp")
        .include(&include).warnings(false).compile("wmx_shim");

    println!("cargo:rustc-link-search=native={sdk}/lib");
    let libs: &[&str] = if windows {
        &["SimuApi", "IOApi", "UserMemoryApi", "WMX3Api", "IMDll",
          "legacy_stdio_definitions", "legacy_stdio_wide_specifiers"]
    } else {
        &["static=simuapi", "static=ioapi", "static=usermemoryapi", "static=wmx3api",
          "dylib=imdll", "dylib=stdc++", "dylib=dl", "dylib=rt", "dylib=pthread"]
    };
    for lib in libs {
        println!("cargo:rustc-link-lib={lib}");
    }
    if windows {
        // Put the SDK's DLL next to the executable: OUT_DIR is <profile>/build/<package>/..., below the profile.
        let out = std::path::PathBuf::from(std::env::var("OUT_DIR").unwrap());
        let profile = std::env::var("PROFILE").unwrap();
        let target = out.ancestors().find(|p| p.ends_with(&profile)).expect("target directory");
        std::fs::copy(format!("{sdk}/lib/IMDll.dll"), target.join("IMDll.dll")).expect("copy IMDll.dll");
    } else {
        println!("cargo:rustc-link-arg=-Wl,-rpath,{sdk}/lib");
    }
}
