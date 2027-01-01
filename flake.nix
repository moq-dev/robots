{
  description = "MoQ ROS 2 robotics development and proof tools";

  nixConfig = {
    extra-substituters = [ "https://nix.kixel.quest" ];
    extra-trusted-public-keys = [ "nix.kixel.quest-2:VxG5pPqlpBKsAoH+pudaBvTehL5DRBbkMtblKZnK8qY=" ];
  };

  inputs = {
    nixpkgs.follows = "quest/nixpkgs";
    quest.url = "github:kixel-ai/quest";
    snek = {
      url = "github:kixel-ai/snek/snek-v0.3.0";
      inputs.quest.follows = "quest";
    };
  };

  outputs =
    {
      self,
      nixpkgs,
      quest,
      snek,
    }:
    quest.lib.mkFlake {
      inherit self nixpkgs;
      rust.extensions = [ ];
      fmt.programs.taplo.enable = true;
      perSystem =
        {
          pkgs,
          system,
          rustToolchain,
          ...
        }:
        let
          snekTool = snek.packages.${system}.snek;
          llvm = snek.devShells.${system}.llvm;
          # The released relay that the live tests run against.
          relayTarget =
            {
              x86_64-linux = {
                triple = "x86_64-unknown-linux-gnu";
                sha256 = "469488d3eb38123565f27c93f1fbdfa33c0db43892fd1d030daf4430633387de";
              };
              aarch64-linux = {
                triple = "aarch64-unknown-linux-gnu";
                sha256 = "47a36af4264b48926f5aa9fdb32ace33c4b20b660dfed3e82194ce2cda3dbc55";
              };
              aarch64-darwin = {
                triple = "aarch64-apple-darwin";
                sha256 = "1fc5ed8e9c28374dbb399149855912189e89893d5a0b25036f8e69dfc52a6bf9";
              };
            }
            .${system};
          relay = pkgs.stdenvNoCC.mkDerivation rec {
            pname = "moq-relay";
            version = "0.22.6";
            src = pkgs.fetchurl {
              url = "https://github.com/moq-dev/moq/releases/download/moq-relay-v${version}/moq-relay-v${version}-${relayTarget.triple}.tar.gz";
              inherit (relayTarget) sha256;
            };
            nativeBuildInputs = pkgs.lib.optional pkgs.stdenv.hostPlatform.isLinux pkgs.autoPatchelfHook;
            buildInputs = pkgs.lib.optional pkgs.stdenv.hostPlatform.isLinux pkgs.stdenv.cc.cc.lib;
            installPhase = "install -Dm755 bin/moq-relay $out/bin/moq-relay";
          };
          # What a release ships. All of it is this one binary.
          binary = pkgs.callPackage ./nix/binary.nix {
            inherit rustToolchain;
            snek = snekTool;
          };
          moq-ros = pkgs.callPackage ./nix/moq-ros.nix { inherit binary; };
        in
        {
          packages = {
            inherit moq-ros;
            default = moq-ros;
            tarball = pkgs.callPackage ./nix/tarball.nix { inherit binary; };
          }
          // pkgs.lib.optionalAttrs pkgs.stdenv.hostPlatform.isLinux {
            image = pkgs.callPackage ./nix/image.nix { inherit moq-ros; };
          };
          devShells.check = pkgs.mkShell {
            inputsFrom = [ self.devShells.${system}.lint ];
            packages = [
              pkgs.rust-bin.stable.${(builtins.fromTOML (builtins.readFile ./rust-toolchain.toml)).toolchain.channel}.rustfmt
              pkgs.just
              pkgs.biome
              pkgs.python3
            ];
          };
          shell = {
            inputsFrom = [ llvm ];
            inherit (llvm) MIR2LLVM_CLANG;
            packages = [
              snekTool
              relay
              pkgs.binaryen
              pkgs.nodejs_24
              pkgs.pkg-config
              pkgs.python3
            ];
          };
        };
    };
}
