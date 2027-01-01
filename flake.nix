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
        { pkgs, system, ... }:
        let
          snekTool = snek.packages.${system}.snek;
          llvm = snek.devShells.${system}.llvm;
        in
        {
          devShells.check = pkgs.mkShell {
            inputsFrom = [ self.devShells.${system}.lint ];
            packages = [
              pkgs.rust-bin.stable.${(builtins.fromTOML (builtins.readFile ./rust-toolchain.toml)).toolchain.channel}.rustfmt
              pkgs.just
              pkgs.biome
            ];
          };
          shell = {
            inputsFrom = [ llvm ];
            inherit (llvm) MIR2LLVM_CLANG;
            packages = [
              snekTool
              pkgs.binaryen
              pkgs.nodejs_24
              pkgs.pkg-config
            ];
          };
        };
    };
}
