# Contributing

## Development

Install [Nix with flakes](https://nixos.org/download/) and [Quest](https://github.com/kixel-ai/quest/blob/main/SETUP.md).
The flake pins the development tools. Check the tasks affected by your branch or run every gate for your host.

```sh
nix develop --command just ci
nix develop --command just ci --all
```

For docs, quest links, formatting, policy guards, and workflow linting, run `nix develop .#check --command just check`.
Run `nix develop --command just test` for the CLI and binding tests. This generates the WASM package and TypeScript declarations before Bun checks and runs the workspace tests.

### Proving Rattle crates

Rattle proofs run on `linux/x86_64` or `linux/aarch64`. macOS (`macos/aarch64`) fetches published MIR from `https://mir.moq.dev` and runs Rust (`mir2rs`) and WebAssembly (`snek js`) tests against it.

After changing a Rattle crate, regenerate its MIR hashes on Linux, commit every updated `rattle/*/mir/` directory and publish the missing packages. For example, in `nix develop` run

```sh
snek prove --write --affected ros_smoke
just test-crate ros_smoke
just upload
just prove
```

`just upload` uses `SNEK_R2_*` when exported or loads them unprinted via `bws exec`. Only the upload needs write credentials; CI verifies public availability with `snek upload --check`.

## Commits and PRs

PRs target `main` and land as squash commits, so the PR title becomes the commit subject.

- Use conventional-commit PR titles (`feat: ...`, `fix: ...`, `chore: ...`, `docs: ...`).
- Never commit compiled binaries or build output.
- Include **Validation** showing what was proven vs. tested.
- PR branches run no CI; run local checks before pushing. The merge queue runs `just ci` on `linux/aarch64` and lands a PR only once `Queue / Check` passes.
