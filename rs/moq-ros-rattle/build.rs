use std::{env, fs, path::Path, process::Command};

const CRATES: [&str; 3] = ["ros_schema", "ros_bridge", "ros_cdr"];

fn main() {
    println!("cargo:rustc-check-cfg=cfg(mir2rs_scalar)");
    println!("cargo:rustc-check-cfg=cfg(mir2rs_test_sets)");
    println!("cargo:rerun-if-changed=../../snek.toml");
    for crate_name in CRATES {
        println!("cargo:rerun-if-changed=../../rattle/{crate_name}/snek.toml");
        emit_watch_path(&Path::new("../../rattle").join(crate_name).join("mir"));
    }
    emit_watch_path(Path::new("../../rattle/sha256/mir"));
    let manifest_dir_value = env::var_os("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR");
    let out_dir_value = env::var_os("OUT_DIR").expect("OUT_DIR");
    let manifest_dir = Path::new(&manifest_dir_value);
    let out_dir = Path::new(&out_dir_value);

    for crate_name in CRATES {
        let materialized = manifest_dir
            .join("src")
            .join("generated")
            .join(crate_name)
            .join("lib.rs");
        let output = out_dir.join(crate_name);
        fs::create_dir_all(&output).expect("create generated output directory");
        if materialized.is_file() {
            emit_watch_path(
                materialized
                    .parent()
                    .expect("materialized source has a parent"),
            );
            copy_generated(&materialized, &output, crate_name);
        } else {
            run_snek(manifest_dir, &["fetch", crate_name]);
            run_snek(
                manifest_dir,
                &[
                    "rs",
                    "emit",
                    crate_name,
                    "--out",
                    output.to_str().expect("generated output is valid UTF-8"),
                ],
            );
            rewrite_generated(&output, crate_name);
        }
    }
}

fn emit_watch_path(path: &Path) {
    println!("cargo:rerun-if-changed={}", path.display());
    if path.is_dir() {
        for entry in fs::read_dir(path).expect("read watched directory") {
            emit_watch_path(&entry.expect("read watched entry").path());
        }
    }
}

fn copy_generated(lib: &Path, output: &Path, crate_name: &str) {
    let source_dir = lib.parent().expect("materialized lib has a parent");
    for entry in fs::read_dir(source_dir).expect("read materialized generated directory") {
        let entry = entry.expect("read materialized generated entry");
        let destination = output.join(entry.file_name());
        if entry
            .file_type()
            .expect("inspect materialized entry")
            .is_file()
        {
            fs::copy(entry.path(), destination).expect("copy materialized generated file");
        }
    }
    rewrite_generated(output, crate_name);
}

fn rewrite_generated(output: &Path, crate_name: &str) {
    let mut files = Vec::new();
    collect_rust_files(output, &mut files);
    for path in files {
        let source = fs::read_to_string(&path).expect("read generated Rust source");
        let source = source
            .replace(
                "crate::{rt, simd}",
                &format!("crate::{crate_name}::{{rt, simd}}"),
            )
            .replace("crate::mir", &format!("crate::{crate_name}::mir"))
            .replace("crate::rt", &format!("crate::{crate_name}::rt"))
            .replace("crate::simd", &format!("crate::{crate_name}::simd"));
        fs::write(path, source).expect("write generated Rust source");
    }
}

fn collect_rust_files(directory: &Path, files: &mut Vec<std::path::PathBuf>) {
    for entry in fs::read_dir(directory).expect("read generated output directory") {
        let path = entry.expect("read generated output entry").path();
        if path.is_dir() {
            collect_rust_files(&path, files);
        } else if path.extension().is_some_and(|extension| extension == "rs") {
            files.push(path);
        }
    }
}

fn run_snek(manifest_dir: &Path, args: &[&str]) {
    let status = Command::new("snek")
        .args(args)
        .current_dir(manifest_dir)
        .status()
        .unwrap_or_else(|error| panic!("failed to run snek {:?}: {error}", args));
    assert!(status.success(), "snek {:?} exited with {status}", args);
}
