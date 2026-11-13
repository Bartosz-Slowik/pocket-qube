fn main() {
    embuild::espidf::sysenv::output();
    // rustc hands the linker its arguments in a response file only when they pass 6 KB. Below
    // that, ldproxy inlines ESP-IDF's ~30 KB `@linker_args.txt` into gcc's command line, which
    // breaks Windows' 32 KB limit ("The filename or extension is too long"). This define does
    // nothing when linking; it keeps rustc's arguments over 6 KB however few objects we have.
    if cfg!(windows) {
        println!("cargo:rustc-link-arg=-DLINK_ARGS_PADDING={}", "x".repeat(2048));
    }
}
