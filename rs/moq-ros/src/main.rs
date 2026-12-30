use std::{env, process::ExitCode};

const HELP: &str = "moq-ros — ROS 2 over Media over QUIC

Usage: moq-ros [--help | --version]

  --help       Show this help
  --version    Print the version";

fn main() -> ExitCode {
    let mut args = env::args_os().skip(1);
    match (args.next().as_deref(), args.next()) {
        (None, _) => println!("{HELP}"),
        (Some(flag), None) if flag == "--help" => println!("{HELP}"),
        (Some(flag), None) if flag == "--version" => {
            println!("moq-ros {}", env!("CARGO_PKG_VERSION"))
        }
        _ => {
            eprintln!("Unexpected arguments. Try moq-ros --help.");
            return ExitCode::from(2);
        }
    }
    ExitCode::SUCCESS
}
