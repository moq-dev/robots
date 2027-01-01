use std::env;
use std::process::ExitCode;
use std::time::Duration;

/// How long a command that ended may hold the process for its blocking work. An Action server gets this long to take the
/// cancellation of a goal, as for any other DDS call, and may refuse it for minutes. Docker kills after 10 seconds.
const SHUTDOWN: Duration = Duration::from_secs(5);

fn main() -> ExitCode {
    let runtime = tokio::runtime::Runtime::new().expect("start the async runtime");
    let code = runtime.block_on(run());
    runtime.shutdown_timeout(SHUTDOWN);
    code
}

async fn run() -> ExitCode {
    match moq_ros::parse_args(env::args().skip(1)) {
        Ok(command) => match moq_ros::run(command).await {
            Ok(()) => ExitCode::SUCCESS,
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
