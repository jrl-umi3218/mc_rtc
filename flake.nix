{
  description = " mc_rtc is an interface for simulated and real robotic systems suitable for real-time control";

  inputs = {
    mc-rtc-nix.url = "github:mc-rtc/nixpkgs";
    flake-parts.follows = "mc-rtc-nix/flake-parts";
    systems.follows = "mc-rtc-nix/systems";
    gepetto.follows = "mc-rtc-nix/gepetto";

    ccache-trigger.follows = "mc-rtc-nix/ccache-trigger";
    with-ros-trigger.follows = "mc-rtc-nix/with-ros-trigger";

    sch-core.url = "github:jrl-umi3218/sch-core";
    sch-core.inputs.mc-rtc-nix.follows = "mc-rtc-nix";
  };

  outputs =
    inputs:
    inputs.mc-rtc-nix.lib.mkMcRtcModule inputs (
      { lib, ... }:
      {
        mc-rtc-nix = {
          with-ros = inputs.with-ros-trigger.value;
          overlays.ccache = inputs.ccache-trigger.value;
        };
        mc-rtc-superbuild =
          { ... }:
          {
            enable = true;
            shells.defaultShells.release = true;
            shells.defaultShells.devel = false;
          };
        flakoboros =
          let
            cppStandards = [
              "11"
              "17"
              "20"
            ];
            mkCppOverlay = std: _final: prev: {
              sch-core = prev.sch-core.overrideAttrs {
                cmakeFlags = prev.sch-core.cmakeFlags ++ [ "-DCMAKE_CXX_STANDARD=${std}" ];
              };
              mc-rtc = prev.mc-rtc.overrideAttrs {
                cmakeFlags = prev.mc-rtc.cmakeFlags ++ [ "-DCMAKE_CXX_STANDARD=${std}" ];
              };
            };
          in
          {
            overrideAttrs.tasks = { pkgs-final, ... }: {
              src = pkgs-final.fetchFromGitHub {
                owner = "jrl-umi3218";
                repo = "Tasks";
                tag = "v1.9.2";
                hash = "sha256-afZbxXd2uQVpDL97sXyxIrbFqa76JGc0s0ZAPzHcpsQ=";
              };

            };
            overrideAttrs.sch-core = { drv-prev, ... }: {
              src = inputs.sch-core;
              cmakeFlags = (drv-prev.cmakeFlags or [ ]) ++ [ (lib.cmakeBool "BUILD_TESTING" false) ];
            };
            overrideAttrs.mc-rtc =
              { drv-prev, pkgs-final, ... }:
              {
                src = lib.cleanSource ./.;
                # FIXME: enable testing:
                # - testing fails in nix build
                # - testRobotModule fails in nix devel
                cmakeFlags = (drv-prev.cmakeFlags or [ ]) ++ [
                  (lib.cmakeBool "BUILD_TESTING" true)
                  "-GNinja"
                  "-DUSE_SYSTEM_QHULL=ON"
                ];
                nativeBuildInputs = drv-prev.nativeBuildInputs ++ [ pkgs-final.ninja ];
                nativeCheckInputs = [
                  # workaround for some tests trying to write to /homeless-shelter
                  pkgs-final.writableTmpDirAsHomeHook
                ];
                doCheck = false;

                shellHook = ''
                  echo "To build the documentation, use:"
                  echo "$ bundle install"
                  echo "$ bundle exec jekyll serve"
                '';
              };
            extends = lib.foldl' (acc: std: acc // { "cpp${std}" = mkCppOverlay std; }) { } cppStandards;
          };
      }
    );
}
