# The GitHub release asset of this platform, and its checksum.
{
  stdenv,
  runCommand,
  binary,
}:
let
  os = if stdenv.hostPlatform.isDarwin then "darwin" else "linux";
  name = "moq-ros-${os}-${stdenv.hostPlatform.parsed.cpu.name}";
in
runCommand "${name}.tar.gz" { } ''
  mkdir ${name} "$out"
  cp ${binary}/bin/moq-ros ${name}/
  cp ${../LICENSE-APACHE} ${name}/LICENSE-APACHE
  cp ${../LICENSE-MIT} ${name}/LICENSE-MIT
  tar --sort=name --mtime=@1 --owner=0 --group=0 --numeric-owner --mode=u=rwX,go=rX -c ${name} |
    gzip -9n > "$out/${name}.tar.gz"
  cd "$out"
  sha256sum ${name}.tar.gz > ${name}.tar.gz.sha256
''
