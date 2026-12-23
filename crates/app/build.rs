//! Gives the Windows exe its icon and version information. Does nothing elsewhere.

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=../../packaging/icon/kutta3d.ico");
    #[cfg(windows)]
    if std::env::var("CARGO_CFG_TARGET_OS").is_ok_and(|os| os == "windows") {
        let here = std::env::var("CARGO_MANIFEST_DIR").expect("cargo sets it");
        let mut exe = winresource::WindowsResource::new();
        exe.set_icon(&format!("{here}/../../packaging/icon/kutta3d.ico"))
            .set("ProductName", "Kutta 3D")
            .set("FileDescription", "Kutta 3D")
            .set("OriginalFilename", "kutta3d.exe")
            .set("LegalCopyright", "MIT License");
        // Without the Windows SDK the program still builds, only without an icon.
        if let Err(e) = exe.compile() {
            println!("cargo:warning=no icon in the exe: {e}");
        }
    }
}
