use std::path::Path;

const SOURCES: [&str; 10] = [
    "design.c",
    "kernels.c",
    "link.c",
    "speed.c",
    "speed_board.c",
    "timebase.c",
    "tx_queue.c",
    "rx_front.c",
    "rx_board.c",
    "pair.c",
];

fn main() {
    let dsp = Path::new("../dsp");
    let mut build = cc::Build::new();
    build
        .std("gnu11")
        .opt_level(3)
        .extra_warnings(true)
        .include(dsp.join("include"));
    for source in SOURCES {
        let shared = dsp.join("src").join(source);
        let path = if shared.exists() {
            shared
        } else {
            Path::new("src").join(source)
        };
        println!("cargo::rerun-if-changed={}", path.display());
        build.file(path);
    }
    println!("cargo::rerun-if-changed={}", dsp.join("include").display());
    build.compile("iqb");
}
