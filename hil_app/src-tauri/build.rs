fn main() {
    println!("cargo:rerun-if-changed=../../interface_package/proto");
    // the protos of the nodes, client side only
    let dir = "../../interface_package/proto";
    tonic_prost_build::configure()
        .build_server(false)
        .compile_protos(
            &[
                "../../interface_package/proto/hardware.proto",
                "../../interface_package/proto/rw_control.proto",
                "../../interface_package/proto/amb_control.proto",
            ],
            &[dir],
        )
        .expect("compile the node protos");
    tauri_build::build()
}
