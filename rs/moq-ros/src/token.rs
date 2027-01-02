//! Relay client defaults, session shutdown, and live token-file rotation.

use crate::{CliError, session_error};
use std::fs::File;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::time::Duration;

/// Product token advertised in MoQ `SETUP` `implementation` parameters.
pub(crate) const IMPLEMENTATION: &str = concat!("moq-ros/", env!("CARGO_PKG_VERSION"));

/// Maximum bytes read from a `--token-file` (64 KiB).
pub(crate) const MAX_TOKEN_FILE_BYTES: u64 = 64 * 1024;

/// Polling cadence for token-file rotation in addition to `SIGHUP` on Unix.
const RELOAD_INTERVAL: Duration = Duration::from_secs(1);

/// Optional CLI bearer-token configuration (`--token` or `--token-file`).
pub(crate) struct Auth {
    pub(crate) token: Option<String>,
    pub(crate) token_file: Option<PathBuf>,
}

/// Default `moq-tokio` client config tagged with `moq-ros/<version>`.
pub(crate) fn client_config() -> moq_tokio::connect::Config {
    let mut config = moq_tokio::connect::Config::default();
    config.implementation = Some(IMPLEMENTATION.to_owned());
    config
}

/// Reject explicit `--token` + `--token-file` together, and fall back to
/// `MOQ_TOKEN` only when neither flag was passed.
pub(crate) fn default_env_token(
    token: Option<String>,
    token_file: Option<&Path>,
) -> Result<Option<String>, CliError> {
    if token.is_some() && token_file.is_some() {
        return Err(CliError::Session(
            "--token and --token-file cannot both be set".into(),
        ));
    }
    if token.is_none() && token_file.is_none() {
        return Ok(std::env::var("MOQ_TOKEN").ok());
    }
    Ok(token)
}

/// Read one or more bearer tokens (one per non-empty line) from `path`.
///
/// Reads at most `MAX_TOKEN_FILE_BYTES + 1` bytes so oversized files or streams
/// cannot exhaust memory. Error messages never include token contents.
pub(crate) fn read_token_file(path: &Path) -> Result<Vec<moq_net::auth::Token>, CliError> {
    let file = File::open(path).map_err(|error| {
        CliError::Session(format!(
            "failed to open token file {}: {error}",
            path.display()
        ))
    })?;
    let mut bytes = Vec::new();
    file.take(MAX_TOKEN_FILE_BYTES + 1)
        .read_to_end(&mut bytes)
        .map_err(|error| {
            CliError::Session(format!(
                "failed to read token file {}: {error}",
                path.display()
            ))
        })?;
    if bytes.len() as u64 > MAX_TOKEN_FILE_BYTES {
        return Err(CliError::Session(format!(
            "token file {} exceeds {MAX_TOKEN_FILE_BYTES} bytes",
            path.display()
        )));
    }
    let text = std::str::from_utf8(&bytes).map_err(|_| {
        CliError::Session(format!("token file {} is not valid UTF-8", path.display()))
    })?;
    let mut tokens = Vec::new();
    for line in text.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        if trimmed
            .bytes()
            .any(|byte| byte.is_ascii_whitespace() || byte.is_ascii_control())
        {
            return Err(CliError::Session(format!(
                "token file {} contains an invalid token",
                path.display()
            )));
        }
        let token = moq_net::auth::Token::try_from(trimmed.to_owned()).map_err(|_| {
            CliError::Session(format!(
                "token file {} contains an empty token",
                path.display()
            ))
        })?;
        tokens.push(token);
    }
    if tokens.is_empty() {
        return Err(CliError::Session(format!(
            "token file {} is empty",
            path.display()
        )));
    }
    Ok(tokens)
}

/// Resolve initial credentials from either `--token` or `--token-file`.
pub(crate) fn resolve_credentials(
    token: Option<String>,
    token_file: Option<&Path>,
) -> Result<Option<Vec<moq_net::auth::Token>>, CliError> {
    if token.is_some() && token_file.is_some() {
        return Err(CliError::Session(
            "--token and --token-file cannot both be set".into(),
        ));
    }
    match token_file {
        Some(path) => Ok(Some(read_token_file(path)?)),
        None => crate::token_credentials(token),
    }
}

fn apply_tokens(
    tokens: &moq_net::auth::Tokens,
    current: &mut Vec<moq_net::auth::Token>,
    next: Vec<moq_net::auth::Token>,
) -> bool {
    if next == *current {
        return false;
    }
    tokens.set(next.clone());
    *current = next;
    true
}

/// Reload `path` once and update `tokens` in band if the token list changed.
#[cfg(test)]
pub(crate) fn reload_once(
    path: &Path,
    tokens: &moq_net::auth::Tokens,
    current: &mut Vec<moq_net::auth::Token>,
) -> Result<bool, CliError> {
    let next = read_token_file(path)?;
    Ok(apply_tokens(tokens, current, next))
}

/// Background watcher that reloads `--token-file` into `Connection::tokens()`
/// on `SIGHUP` (Unix) and on a periodic poll. Aborts automatically on drop.
pub(crate) struct TokenReloader(Option<tokio::task::JoinHandle<()>>);

impl TokenReloader {
    pub(crate) fn none() -> Self {
        Self(None)
    }

    pub(crate) fn spawn(
        path: PathBuf,
        tokens: moq_net::auth::Tokens,
        mut current: Vec<moq_net::auth::Token>,
    ) -> Self {
        let handle = tokio::spawn(async move {
            let mut interval = tokio::time::interval(RELOAD_INTERVAL);
            interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
            // Skip the immediate first tick; initial credentials were already loaded.
            interval.tick().await;
            #[cfg(unix)]
            let mut hup =
                tokio::signal::unix::signal(tokio::signal::unix::SignalKind::hangup()).ok();
            let mut last_error: Option<String> = None;
            loop {
                #[cfg(unix)]
                let forced = {
                    if let Some(signal) = hup.as_mut() {
                        tokio::select! {
                            _ = interval.tick() => false,
                            _ = signal.recv() => true,
                        }
                    } else {
                        interval.tick().await;
                        false
                    }
                };
                #[cfg(not(unix))]
                let forced = {
                    interval.tick().await;
                    false
                };
                let read_path = path.clone();
                let read = tokio::task::spawn_blocking(move || read_token_file(&read_path)).await;
                match read {
                    Ok(Ok(next)) => {
                        last_error = None;
                        let _ = apply_tokens(&tokens, &mut current, next);
                    }
                    Ok(Err(error)) => {
                        let text = error.to_string();
                        if forced || last_error.as_deref() != Some(text.as_str()) {
                            eprintln!("moq-ros: token reload failed: {text}");
                            last_error = Some(text);
                        }
                    }
                    Err(error) => {
                        let text = error.to_string();
                        if forced || last_error.as_deref() != Some(text.as_str()) {
                            eprintln!("moq-ros: token reload task failed: {text}");
                            last_error = Some(text);
                        }
                    }
                }
            }
        });
        Self(Some(handle))
    }
}

impl Drop for TokenReloader {
    fn drop(&mut self) {
        if let Some(handle) = self.0.take() {
            handle.abort();
        }
    }
}

/// Owns a `moq-tokio` `Client`, its live `Connection`, and any optional
/// `--token-file` reloader so shutdown always closes both session and transport.
pub(crate) struct RelaySession {
    client: moq_tokio::Client,
    pub(crate) connection: moq_tokio::Connection,
    _reloader: TokenReloader,
}

impl RelaySession {
    pub(crate) fn new(
        client: moq_tokio::Client,
        connection: moq_tokio::Connection,
        reloader: TokenReloader,
    ) -> Self {
        Self {
            client,
            connection,
            _reloader: reloader,
        }
    }

    pub(crate) async fn close(self) {
        drop(self._reloader);
        let _ = self.connection.close().await;
        self.client.close().await;
    }

    pub(crate) async fn drain(self, timeout: Duration) -> Result<(), CliError> {
        drop(self._reloader);
        let drained = self.connection.drain(timeout).await.map_err(session_error);
        self.client.close().await;
        drained
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::RelayUrl;
    use std::fs;

    #[test]
    fn relay_url_matches_moq_tokio_schemes() {
        for valid in [
            "http://127.0.0.1:4443/anon",
            "https://relay.example.com/bot",
            "moql://relay.example.com:4443/bot",
            "moqt://127.0.0.1:4443/bot",
            "ws://127.0.0.1:4443/bot",
            "wss://relay.example.com/bot",
            "tcp://127.0.0.1:4443/bot",
            "tls://relay.example.com:4443/bot",
            "unix:///run/kixel/relay.sock",
            "unix:///run/kixel/relay.sock?path=/bot",
        ] {
            let parsed = RelayUrl::parse(valid).unwrap_or_else(|err| panic!("{valid}: {err}"));
            assert_eq!(parsed.as_str(), valid);
        }

        assert_eq!(
            RelayUrl::parse("unix:///run/kixel/relay.sock?path=/bot?jwt=secret")
                .unwrap()
                .redacted(),
            "unix:///run/kixel/relay.sock"
        );

        for invalid in [
            "quic://relay.example.com:4443/bot",
            "moq://relay.example.com:4443/bot",
            "ftp://relay.example.com/bot",
            "https://",
            "unix://",
            "unix:///",
            "unix://?path=/bot",
            "unix://localhost",
            "https://relay.example.com/bot with space",
            "no-scheme",
        ] {
            assert!(
                matches!(RelayUrl::parse(invalid), Err(CliError::InvalidUrl)),
                "expected {invalid:?} to be rejected"
            );
        }
    }

    #[test]
    fn read_token_file_bounds_input_and_never_leaks_secrets() {
        let dir = tempfile::tempdir().unwrap();
        let secret = "super-secret-jwt-payload-9999";

        let valid = dir.path().join("valid.jwt");
        fs::write(&valid, format!("\n  {secret}  \n\nsecond-token\n")).unwrap();
        let loaded = read_token_file(&valid).unwrap();
        assert_eq!(loaded.len(), 2);
        assert_eq!(loaded[0].as_str(), secret);
        assert_eq!(loaded[1].as_str(), "second-token");

        let missing = dir.path().join("missing.jwt");
        let err = read_token_file(&missing).unwrap_err().to_string();
        assert!(err.contains("failed to open token file"));

        let empty = dir.path().join("empty.jwt");
        fs::write(&empty, "  \n\t\r\n").unwrap();
        let err = read_token_file(&empty).unwrap_err().to_string();
        assert!(err.contains("is empty"));

        let oversized = dir.path().join("oversized.jwt");
        fs::write(
            &oversized,
            format!("{secret}{}", "x".repeat(MAX_TOKEN_FILE_BYTES as usize)),
        )
        .unwrap();
        let err = read_token_file(&oversized).unwrap_err().to_string();
        assert!(err.contains("exceeds"));
        assert!(!err.contains(secret));

        let bad_utf8 = dir.path().join("binary.jwt");
        fs::write(&bad_utf8, [0xff, 0xfe, 0xfd]).unwrap();
        let err = read_token_file(&bad_utf8).unwrap_err().to_string();
        assert!(err.contains("not valid UTF-8"));

        let bad_whitespace = dir.path().join("bad.jwt");
        fs::write(&bad_whitespace, format!("{secret} extra\n")).unwrap();
        let err = read_token_file(&bad_whitespace).unwrap_err().to_string();
        assert!(err.contains("invalid token"));
        assert!(!err.contains(secret));

        assert!(resolve_credentials(Some(secret.into()), Some(&valid)).is_err());
    }

    #[test]
    fn reload_once_updates_tokens_and_preserves_current_on_error() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("rotate.jwt");
        fs::write(&path, "tok-1\n").unwrap();
        let mut current = read_token_file(&path).unwrap();
        let tokens = moq_net::auth::Tokens::new(current.clone());

        assert!(!reload_once(&path, &tokens, &mut current).unwrap());

        fs::write(&path, "tok-2\n").unwrap();
        assert!(reload_once(&path, &tokens, &mut current).unwrap());
        assert_eq!(current[0].as_str(), "tok-2");

        // An empty or oversized file must fail without clearing the active token set.
        fs::write(&path, "\n").unwrap();
        assert!(reload_once(&path, &tokens, &mut current).is_err());
        assert_eq!(current[0].as_str(), "tok-2");
    }
}
