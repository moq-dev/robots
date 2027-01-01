# snek's cache holding the proven MIR of every crate under `rattle/`, so that `snek` translates it without a network.
# Git commits the SHA-256 of each package, which is the hash Nix checks: a new proof needs no edit here.
{
  lib,
  fetchurl,
  runCommand,
  zstd,
}:
let
  url = (builtins.fromTOML (builtins.readFile ../snek.toml)).mir-url;
  rattle = ../rattle;
  digestOf =
    crate:
    let
      lines = lib.splitString "\n" (builtins.readFile (rattle + "/${crate}/mir/rpkg.sha256"));
      line = lib.findFirst (lib.hasSuffix "  rpkg.json") (throw "${crate} has no rpkg.json digest") lines;
    in
    lib.removeSuffix "  rpkg.json" line;
  # A library that other crates compile into theirs, such as `sha256`, has no MIR of its own.
  crates = lib.filter (crate: builtins.pathExists (rattle + "/${crate}/mir")) (
    lib.attrNames (builtins.readDir rattle)
  );
  package =
    crate:
    let
      digest = digestOf crate;
    in
    {
      inherit digest;
      # The store serves it compressed, and the digest is of what is inside.
      mir = fetchurl {
        name = "${crate}-rpkg.json";
        url = "${url}/${digest}.rpkg.zst";
        sha256 = digest;
        downloadToTemp = true;
        nativeBuildInputs = [ zstd ];
        postFetch = ''zstd -dc "$downloadedFile" > "$out"'';
      };
    };
in
runCommand "moq-ros-mir" { nativeBuildInputs = [ zstd ]; } ''
  mkdir -p "$out/snek/mir"
  ${lib.concatMapStrings (
    { digest, mir }:
    ''
      zstd -q ${mir} -o "$out/snek/mir/${digest}.rpkg.zst"
    ''
  ) (map package crates)}
''
