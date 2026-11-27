//! Embeds the "Nodo Eterodina" icon and version metadata in the Windows
//! executable. Explorer, the taskbar and Alt-Tab take the icon from the PE
//! resources, which is where `winres` writes it.

fn main() {
    println!("cargo:rerun-if-changed=assets/icon.ico");

    #[cfg(windows)]
    {
        let mut res = winres::WindowsResource::new();
        res.set_icon("assets/icon.ico");
        res.set("ProductName", "Heterodyne");
        res.set("FileDescription", "Heterodyne SDR receiver");
        // A missing resource compiler (no Windows SDK) must not break the build:
        // the window icon still comes from `include_bytes!` in main.rs.
        if let Err(error) = res.compile() {
            println!("cargo:warning=could not embed the Windows icon: {error}");
        }
    }
}
