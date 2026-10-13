{
  description = "scenario-weaver development environment";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-26.05";

  outputs = { self, nixpkgs }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" "aarch64-darwin" "x86_64-darwin" ];
      forAll = f: nixpkgs.lib.genAttrs systems (s: f nixpkgs.legacyPackages.${s});
    in {
      devShells = forAll (pkgs: {
        default = pkgs.mkShell {
          packages = with pkgs; [
            cargo rustc clippy rustfmt rust-analyzer
            cargo-mutants
            cargo-nextest    # test runner used by scripts/check.sh
            cargo-tarpaulin  # coverage step of scripts/release-check.sh
            cargo-audit      # RUSTSEC step of scripts/release-check.sh
            rustup           # MSRV step of scripts/release-check.sh (rustup run <version>)
            pkg-config
            libxml2       # required by a build script (opendrive/openscenario deps)
            z3            # system Z3 (z3 crate is used without static linking)
            clang         # bindgen for z3-sys
          ];
          LIBCLANG_PATH = "${pkgs.libclang.lib}/lib";
          RUST_SRC_PATH = "${pkgs.rustPlatform.rustLibSrc}";
          # z3-sys looks for these when linking against the system library
          Z3_SYS_Z3_HEADER = "${pkgs.z3.dev}/include/z3.h";
          LD_LIBRARY_PATH = pkgs.lib.makeLibraryPath [ pkgs.z3.lib ];
        };
      });
    };
}
