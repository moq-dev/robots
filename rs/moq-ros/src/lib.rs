//! Command-line surface for the zero-config ROS bridge.

use moq_ros_dds::{DdsConfig, SchemaCatalog};
use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

pub const HELP: &str = "moq-ros — ROS 2 over Media over QUIC

Usage: moq-ros [command]

Usage:
  moq-ros up <url> [--token <jwt>] [--config <moq-ros.toml>]
  moq-ros join <url> [--prefix <path>] [--config <moq-ros.toml>]
  moq-ros [--help | --version]

Commands:
  up          Publish the local ROS 2 graph to a MoQ relay on demand
  join        Lazily mount a remote ROS 2 graph into the local DDS domain

Options:
  --token     Bearer JWT used for the relay session. It is never logged.
  --prefix    Local ROS namespace for a joined graph (default: /)
  --config    Optional topic/QoS overrides. No config file is required.";

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RelayUrl(String);

impl RelayUrl {
    pub fn parse(value: &str) -> Result<Self, CliError> {
        let (scheme, rest) = value.split_once("://").ok_or(CliError::InvalidUrl)?;
        if !matches!(scheme, "http" | "https" | "quic" | "moq")
            || rest.is_empty()
            || rest.bytes().any(|byte| byte.is_ascii_whitespace())
        {
            return Err(CliError::InvalidUrl);
        }
        Ok(Self(value.to_owned()))
    }
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct BridgeConfigFile {
    pub include_prefixes: Vec<String>,
    pub exclude_prefixes: Vec<String>,
    pub max_rate_hz: Option<u64>,
    pub priority: Option<u8>,
}

impl BridgeConfigFile {
    pub fn read(path: impl AsRef<Path>) -> Result<Self, CliError> {
        let path = path.as_ref();
        let text = fs::read_to_string(path).map_err(|source| CliError::Config {
            path: path.to_owned(),
            source,
        })?;
        Self::parse(&text).map_err(|message| CliError::ConfigText {
            path: path.to_owned(),
            message,
        })
    }

    pub fn parse(text: &str) -> Result<Self, String> {
        let mut result = Self::default();
        for (line_number, raw) in text.lines().enumerate() {
            let line = raw.split('#').next().unwrap_or("").trim();
            if line.is_empty() || line.starts_with('[') {
                continue;
            }
            let (key, value) = line
                .split_once('=')
                .ok_or_else(|| format!("line {} is not key = value", line_number + 1))?;
            let key = key.trim();
            let value = value.trim();
            match key {
                "include_prefix" | "include_prefixes" => {
                    result.include_prefixes.extend(parse_string_list(value)?)
                }
                "exclude_prefix" | "exclude_prefixes" => {
                    result.exclude_prefixes.extend(parse_string_list(value)?)
                }
                "max_rate_hz" => {
                    result.max_rate_hz = Some(value.parse().map_err(|_| {
                        format!("line {} has an invalid max_rate_hz", line_number + 1)
                    })?)
                }
                "priority" => {
                    result.priority =
                        Some(value.parse().map_err(|_| {
                            format!("line {} has an invalid priority", line_number + 1)
                        })?)
                }
                _ => {
                    return Err(format!(
                        "line {} has an unsupported key {key}",
                        line_number + 1
                    ));
                }
            }
        }
        Ok(result)
    }
}

fn parse_string_list(value: &str) -> Result<Vec<String>, String> {
    let value = value.trim();
    if value.starts_with('[') && value.ends_with(']') {
        return value[1..value.len() - 1]
            .split(',')
            .filter(|part| !part.trim().is_empty())
            .map(parse_string)
            .collect();
    }
    Ok(vec![parse_string(value)?])
}
fn parse_string(value: &str) -> Result<String, String> {
    let value = value.trim();
    if value.len() >= 2
        && ((value.starts_with('"') && value.ends_with('"'))
            || (value.starts_with('\'') && value.ends_with('\'')))
    {
        Ok(value[1..value.len() - 1].to_owned())
    } else {
        Err(format!("value {value} must be quoted"))
    }
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Command {
    Up {
        url: RelayUrl,
        token: Option<String>,
        config: Option<PathBuf>,
    },
    Join {
        url: RelayUrl,
        prefix: String,
        config: Option<PathBuf>,
    },
    Help,
    Version,
}

#[derive(Debug)]
pub enum CliError {
    InvalidUrl,
    MissingValue(&'static str),
    UnknownArgument(String),
    Config {
        path: PathBuf,
        source: std::io::Error,
    },
    ConfigText {
        path: PathBuf,
        message: String,
    },
    Dds(moq_ros_dds::DdsError),
    Schema(moq_ros_dds::SchemaError),
}
impl fmt::Display for CliError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidUrl => f.write_str("URL must use http://, https://, quic://, or moq://"),
            Self::MissingValue(option) => write!(f, "missing value for {option}"),
            Self::UnknownArgument(value) => write!(f, "unexpected argument {value}"),
            Self::Config { path, source } => write!(f, "{}: {source}", path.display()),
            Self::ConfigText { path, message } => write!(f, "{}: {message}", path.display()),
            Self::Dds(error) => error.fmt(f),
            Self::Schema(error) => error.fmt(f),
        }
    }
}
impl std::error::Error for CliError {}
impl From<moq_ros_dds::DdsError> for CliError {
    fn from(value: moq_ros_dds::DdsError) -> Self {
        Self::Dds(value)
    }
}
impl From<moq_ros_dds::SchemaError> for CliError {
    fn from(value: moq_ros_dds::SchemaError) -> Self {
        Self::Schema(value)
    }
}

pub fn parse_args<I, S>(args: I) -> Result<Command, CliError>
where
    I: IntoIterator<Item = S>,
    S: Into<String>,
{
    let mut args = args.into_iter().map(Into::into);
    let Some(command) = args.next() else {
        return Ok(Command::Help);
    };
    if command == "--help" {
        return Ok(Command::Help);
    }
    if command == "--version" {
        if args.next().is_some() {
            return Err(CliError::UnknownArgument(
                "extra arguments after --version".into(),
            ));
        }
        return Ok(Command::Version);
    }
    let url = RelayUrl::parse(&args.next().ok_or(CliError::MissingValue("<url>"))?)?;
    match command.as_str() {
        "up" => {
            let mut token = None;
            let mut config = None;
            while let Some(arg) = args.next() {
                match arg.as_str() {
                    "--token" => {
                        token = Some(args.next().ok_or(CliError::MissingValue("--token"))?)
                    }
                    "--config" => {
                        config = Some(PathBuf::from(
                            args.next().ok_or(CliError::MissingValue("--config"))?,
                        ))
                    }
                    _ => return Err(CliError::UnknownArgument(arg)),
                }
            }
            Ok(Command::Up { url, token, config })
        }
        "join" => {
            let mut prefix = "/".to_owned();
            let mut config = None;
            while let Some(arg) = args.next() {
                match arg.as_str() {
                    "--prefix" => prefix = args.next().ok_or(CliError::MissingValue("--prefix"))?,
                    "--config" => {
                        config = Some(PathBuf::from(
                            args.next().ok_or(CliError::MissingValue("--config"))?,
                        ))
                    }
                    _ => return Err(CliError::UnknownArgument(arg)),
                }
            }
            if !prefix.starts_with('/') || prefix.contains("..") {
                return Err(CliError::UnknownArgument("invalid --prefix".into()));
            }
            Ok(Command::Join {
                url,
                prefix,
                config,
            })
        }
        _ => Err(CliError::UnknownArgument(command)),
    }
}

pub fn execute(command: Command) -> Result<String, CliError> {
    match command {
        Command::Help => Ok(HELP.to_owned()),
        Command::Version => Ok(format!("moq-ros {}", env!("CARGO_PKG_VERSION"))),
        Command::Up {
            url,
            token: _,
            config,
        } => {
            let config_file = config.map(BridgeConfigFile::read).transpose()?;
            let dds = DdsConfig::from_env()?;
            // Schema discovery is optional when no ROS installation is present,
            // while an explicitly set AMENT_PREFIX_PATH remains fail-closed.
            let schemas = if std::env::var_os("AMENT_PREFIX_PATH").is_some() {
                SchemaCatalog::from_env()?.len()
            } else {
                0
            };
            Ok(format!(
                "moq-ros up {} domain={} schemas={} config={}",
                url.as_str(),
                dds.domain_id,
                schemas,
                config_file.is_some()
            ))
        }
        Command::Join {
            url,
            prefix,
            config,
        } => {
            let config_file = config.map(BridgeConfigFile::read).transpose()?;
            let dds = DdsConfig::from_env()?;
            Ok(format!(
                "moq-ros join {} prefix={} domain={} config={}",
                url.as_str(),
                prefix,
                dds.domain_id,
                config_file.is_some()
            ))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_zero_config_commands_without_logging_tokens() {
        let command = parse_args(["up", "https://relay.example", "--token", "secret"]).unwrap();
        assert!(matches!(command, Command::Up { token: Some(ref value), .. } if value == "secret"));
        let output = execute(command).unwrap();
        assert!(!output.contains("secret"));
    }

    #[test]
    fn config_is_bounded_and_explicit() {
        let config =
            BridgeConfigFile::parse("include_prefix = [\"/tf\", \"/scan\"]\npriority = 42")
                .unwrap();
        assert_eq!(config.include_prefixes.len(), 2);
        assert_eq!(config.priority, Some(42));
        assert!(BridgeConfigFile::parse("unknown = 1").is_err());
    }
}
