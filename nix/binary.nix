# The `moq-ros` that releases ship, which runs outside Nix: it may refer to nothing in the store.
{
  lib,
  stdenv,
  makeRustPlatform,
  callPackage,
  rustToolchain,
  snek,
  git,
  nasm,
  zig,
  cargo-zigbuild,
  cctools,
  libiconv,
  darwin,
}:
let
  inherit (stdenv.hostPlatform) isLinux isDarwin;
  inherit (stdenv.hostPlatform.rust) rustcTarget;
  rustPlatform = makeRustPlatform {
    cargo = rustToolchain;
    rustc = rustToolchain;
  };
  manifest = builtins.fromTOML (builtins.readFile ../Cargo.toml);
  # The oldest Linux it runs on: JetPack 5 and Ubuntu 20.04.
  glibc = "2.31";
  # zig links that glibc's symbols and its own static libc++, whatever the builder has.
  build = if isLinux then "zigbuild" else "build";
  target = if isLinux then "${rustcTarget}.${glibc}" else rustcTarget;
in
rustPlatform.buildRustPackage {
  pname = "moq-ros-binary";
  inherit (manifest.workspace.package) version;

  src = lib.fileset.toSource {
    root = ../.;
    fileset = lib.fileset.unions [
      ../Cargo.toml
      ../Cargo.lock
      ../rs
      ../rattle
      ../schemas
      ../snek.toml
    ];
  };
  cargoLock.lockFile = ../Cargo.lock;

  nativeBuildInputs = [
    snek
    git
  ]
  ++ lib.optional stdenv.hostPlatform.isx86_64 nasm
  ++ lib.optionals isLinux [
    zig
    cargo-zigbuild
  ]
  ++ lib.optionals isDarwin [
    cctools
    darwin.autoSignDarwinBinariesHook
  ];

  # `snek` lists a crate's sources through Git, and writes beside the MIR that it reads.
  #
  # nixpkgs has crates such as `zstd-sys` and `aws-lc-sys` link the store's C libraries. Theirs go where the binary does.
  preBuild = ''
    unset ZSTD_SYS_USE_PKG_CONFIG AWS_LC_SYS_USE_SYSTEM
    git init -q
    export XDG_CACHE_HOME=$TMPDIR/cache
    cp -rL --no-preserve=mode ${callPackage ./mir.nix { }} "$XDG_CACHE_HOME"
    export ZIG_GLOBAL_CACHE_DIR=$TMPDIR/zig ZIG_LOCAL_CACHE_DIR=$TMPDIR/zig
    export CARGO_ZIGBUILD_CACHE_DIR=$TMPDIR/zigbuild
  '';
  buildPhase = ''
    runHook preBuild
    cargo ${build} --offline --locked --release --target ${target} -p moq-ros --bin moq-ros
    runHook postBuild
  '';
  # The merge queue runs the tests.
  doCheck = false;

  installPhase = ''
    runHook preInstall
    install -Dm755 target/${rustcTarget}/release/moq-ros "$out/bin/moq-ros"
    runHook postInstall
  '';
  # macOS has its own libiconv.
  postInstall = lib.optionalString isDarwin ''
    install_name_tool -change ${lib.getLib libiconv}/lib/libiconv.2.dylib /usr/lib/libiconv.2.dylib "$out/bin/moq-ros"
  '';
  stripAllList = lib.optional isLinux "bin";
  # Patching would point the binary at this store.
  dontPatchELF = true;
  allowedReferences = [ ];

  passthru = { inherit glibc; };
}
