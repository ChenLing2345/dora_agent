fn main() {
    let dora_source_dir = std::env::var("DORA_SOURCE_DIR").unwrap_or_else(|_| {
        let home = std::env::var("HOME").expect("HOME is not set");
        format!("{home}/dora-main")
    });

    println!("cargo:rerun-if-env-changed=DORA_SOURCE_DIR");
    println!("cargo:rustc-link-search=native={dora_source_dir}/target/release");
    println!("cargo:rustc-link-lib=static=dora_node_api_c");
    println!("cargo:rustc-link-lib=m");
    println!("cargo:rustc-link-lib=rt");
    println!("cargo:rustc-link-lib=dl");
    println!("cargo:rustc-link-lib=pthread");
}
