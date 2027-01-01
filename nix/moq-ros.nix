# The released binary on Nix's own libraries.
{
  lib,
  stdenv,
  autoPatchelfHook,
  libva,
  binary,
  # Find the GPU's encoder on the host.
  hardware ? true,
}:
let
  inherit (stdenv.hostPlatform) isLinux;
in
stdenv.mkDerivation {
  pname = "moq-ros";
  inherit (binary) version;
  dontUnpack = true;

  nativeBuildInputs = lib.optional isLinux autoPatchelfHook;
  # The codecs are only ever opened at runtime, so a host without them still runs it.
  appendRunpaths = lib.optionals (isLinux && hardware) [
    "${lib.getLib libva}/lib"
    "/run/opengl-driver/lib"
  ];

  installPhase = ''
    runHook preInstall
    install -Dm755 ${binary}/bin/moq-ros "$out/bin/moq-ros"
    runHook postInstall
  '';
  # Signed already on macOS.
  dontStrip = true;

  doInstallCheck = true;
  installCheckPhase = ''
    runHook preInstallCheck
    test "$("$out/bin/moq-ros" --version)" = "moq-ros ${binary.version}"
    runHook postInstallCheck
  '';

  meta = {
    description = "ROS 2 over Media over QUIC";
    homepage = "https://github.com/moq-dev/robots";
    license = with lib.licenses; [
      mit
      asl20
    ];
    mainProgram = "moq-ros";
  };
}
