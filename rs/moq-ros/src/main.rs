use std::env;
use std::process::ExitCode;

fn main() -> ExitCode {
    match moq_ros::parse_args(env::args().skip(1)) {
        Ok(command) => match moq_ros::execute(command) {
            Ok(output) => {
                println!("{output}");
                ExitCode::SUCCESS
            }
            Err(error) => {
                eprintln!("moq-ros: {error}");
                ExitCode::from(2)
            }
        },
        Err(error) => {
            eprintln!("moq-ros: {error}");
            eprintln!("Try moq-ros --help.");
            ExitCode::from(2)
        }
    }
}
