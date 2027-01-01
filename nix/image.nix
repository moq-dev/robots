# The OCI image: `moq-ros`, the libc that it links, and CA certificates.
{
  dockerTools,
  cacert,
  moq-ros,
}:
let
  image = moq-ros.override { hardware = false; };
in
dockerTools.buildLayeredImage {
  # Nix tags it with its own hash, so loading it never takes the name of a published image. The release names it.
  name = "localhost/moq-ros";
  contents = [ dockerTools.fakeNss ];
  extraCommands = "mkdir -m 1777 tmp";
  config = {
    Entrypoint = [ "${image}/bin/moq-ros" ];
    Cmd = [ "--help" ];
    Env = [ "SSL_CERT_FILE=${cacert}/etc/ssl/certs/ca-bundle.crt" ];
    Labels = {
      "org.opencontainers.image.source" = "https://github.com/moq-dev/robots";
      "org.opencontainers.image.version" = image.version;
      "org.opencontainers.image.licenses" = "MIT OR Apache-2.0";
    };
  };
}
