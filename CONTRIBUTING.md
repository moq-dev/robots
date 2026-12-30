# Contributing

## Development

Install [Nix with flakes](https://nixos.org/download/) and [Quest](https://github.com/kixel-ai/quest/blob/main/SETUP.md).
Once `quest/m0/toolchain-and-ci.md` lands, `flake.lock` pins the Quest shell, `snek`, Rust, and Bun toolchains:

```sh
nix develop --command just ci
```

For quest-only or documentation edits, run `quest check` (or `nix develop .#check --command just check` once wired).

### Proving Rattle crates

Rattle proofs run on `linux/x86_64` or `linux/aarch64`. macOS (`macos/aarch64`) fetches published MIR from `https://mir.moq.dev` and runs Rust (`mir2rs`) and WebAssembly (`snek js`) tests against it.

After changing a `.rt` crate, regenerate MIR hashes on Linux, commit every updated `rattle/*/mir/` directory, and upload missing packages with `snek upload`.

## Commits and PRs

PRs target `main` and land as squash commits, so the PR title becomes the commit subject.

- Use conventional-commit PR titles (`feat: ...`, `fix: ...`, `chore: ...`, `docs: ...`).
- Never commit compiled binaries or build output.
- Keep PR bodies structured with **Problem**, **Approach**, **Impact**, **Alternatives**, and **Follow-ups**, plus **Validation** showing what was proven vs. tested.
- PR branches run no CI; run local checks before pushing.
