{
  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-26.05";
  };

  outputs = {
    self,
    nixpkgs,
  }: let
    supportedSystems = [
      "x86_64-linux"
      "aarch64-linux"
      "aarch64-darwin"
    ];
    forAllSystems = nixpkgs.lib.genAttrs supportedSystems;
  in {
    devShells = forAllSystems (system: let
      pkgs = nixpkgs.legacyPackages.${system};
      # Keep the validated lint/format baseline independent of channel bumps.
      # LLVM 21 adds diagnostics that need a separate source-baseline migration.
      llvm = pkgs.llvmPackages_19;
    in {
      default = pkgs.mkShell {
        buildInputs = with pkgs; [
          git
          pkg-config
          cmake
          python3
          # CI and release builds use this compiler. Name the major version so
          # lock refreshes cannot change it: the unversioned attribute is 15.x
          # today. ESC flashing is proven on hardware with GCC 13 and failed in
          # the field after a release build moved to GCC 14. Change it only
          # with an ESC flashing test on a real ROV.
          gcc-arm-embedded-13
          picotool
          llvm.clang
          llvm.clang-tools
          picocom
          pre-commit
        ];
        # Darwin's stdenv puts a newer clang-format/clang-tidy first on PATH.
        CLANG_FORMAT = "${llvm.clang-tools}/bin/clang-format";
        CLANG_TIDY = "${llvm.clang-tools}/bin/clang-tidy";
        # CMake fetches the same pinned SDK as CI; nixpkgs' SDK can lag behind.
        # Do not export PICO_SDK_PATH and silently bypass pico_sdk_import.cmake.
        # CMake also fetches SDK-matched build-time UF2 tooling.
      };
    });
  };
}
