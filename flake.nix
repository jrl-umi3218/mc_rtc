{
  description = " mc_rtc is an interface for simulated and real robotic systems suitable for real-time control";

  inputs = {
    mc-rtc-nix.url = "github:mc-rtc/nixpkgs";
    # mc-rtc-nix.url = "github:mc-rtc/nixpkgs/pull/33/head";
    # mc-rtc-nix.url = "path:/home/arnaud/devel/mc-rtc-nix/nixpkgs";

    flake-parts.follows = "mc-rtc-nix/flake-parts";
    systems.follows = "mc-rtc-nix/systems";
    gepetto.follows = "mc-rtc-nix/gepetto";

    ccache-trigger.follows = "mc-rtc-nix/ccache-trigger";
    with-ros-trigger.follows = "mc-rtc-nix/with-ros-trigger";

    # For unrelase cpp20 support
    sch-core.url = "github:jrl-umi3218/sch-core";
    sch-core.inputs.mc-rtc-nix.follows = "mc-rtc-nix";

    sch-core-python.url = "github:jrl-umi3218/sch-core-python";
    sch-core-python.flake = false;

    mesh-sampling.url = "github:jrl-umi3218/mesh_sampling";
    mesh-sampling.inputs.mc-rtc-nix.follows = "mc-rtc-nix";

    # For nanobind
    spacevecalg.url = "github:jrl-umi3218/SpaceVecAlg/pull/74/head";
    spacevecalg.inputs.mc-rtc-nix.follows = "mc-rtc-nix";
    rbdyn.url = "github:jrl-umi3218/RBDyn/pull/143/head";
    rbdyn.inputs.mc-rtc-nix.follows = "mc-rtc-nix";
    # rbdyn.url = "/home/arnaud/devel/mc-rtc-nix/workspace/RBDyn";

  };

  outputs =
    inputs:
    inputs.mc-rtc-nix.lib.mkMcRtcModule inputs (
      { lib, ... }:
      {
        mc-rtc-nix = {
          with-ros = inputs.with-ros-trigger.value;
          overlays.ccache = false; # inputs.ccache-trigger.value;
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
            overlays = [
              inputs.spacevecalg.overlays.flakoboros
              inputs.rbdyn.overlays.flakoboros
            ];

            extraPackages = [
              "ninja"
              "ccache"
            ];
            extraPyPackages = [
              "spacevecalg"
              "tasks"
              "rbdyn"
              "mc-rtc"
            ];
            overrideAttrs.spacevecalg = {
              dontWrapQtApps = true;
            }; # FIXME
            overrides.tasks = {
              with-python = false;
            };
            overrideAttrs.tasks = { pkgs-final, ... }: {
              src = pkgs-final.fetchFromGitHub {
                owner = "jrl-umi3218";
                repo = "Tasks";
                tag = "v1.9.2";
                hash = "sha256-afZbxXd2uQVpDL97sXyxIrbFqa76JGc0s0ZAPzHcpsQ=";
              };
            };
            overrideAttrs.mesh-sampling = { drv-prev, ... }: {
              pname = "mesh-sampling-no-legacy";
              src = inputs.mesh-sampling;
              cmakeFlags = (drv-prev.mesh-sampling.cmakeFlags or [ ]) ++ [
                (lib.cmakeBool "USE_LEGACY_QHULL_STREAM" true)
                (lib.cmakeBool "USE_SYSTEM_QHULL" true)
              ];
            };

            overrideAttrs.mc-rtc =
              { pkgs-final, drv-prev, ... }:
              {
                src = lib.cleanSource ./.;
                nativeBuildInputs =
                  with pkgs-final;
                  [
                    jrl-cmakemodulesv2
                    ninja
                    python3Packages.python
                    python3Packages.setuptools
                  ]
                  ++ drv-prev.nativeBuildInputs;

                propagatedBuildInputs =
                  with pkgs-final;
                  [
                    qhull
                    python3Packages.nanoeigenpy
                    python3Packages.nanobind
                  ]
                  ++ drv-prev.propagatedBuildInputs;
                # FIXME: enable testing:
                # - testing fails in nix build
                # - testRobotModule fails in nix devel
                doCheck = false;
                cmakeFlags = [
                  (lib.cmakeBool "BUILD_TESTING" true)
                  (lib.cmakeBool "NANOBIND_BINDINGS" true)
                  "-GNinja"
                  (lib.cmakeBool "USE_SYSTEM_QHULL" true)
                ];
                nativeCheckInputs = [
                  # workaround for some tests trying to write to /homeless-shelter
                  pkgs-final.writableTmpDirAsHomeHook
                ];
                shellHook = ''
                  echo "To build the documentation, use:"
                  echo "$ bundle install"
                  echo "$ bundle exec jekyll serve"
                '';
              };
            overrideAttrs.sch-core = { drv-prev, ... }: {
              src = inputs.sch-core;
              cmakeFlags = (drv-prev.cmakeFlags or [ ]) ++ [ (lib.cmakeBool "BUILD_TESTING" false) ];
            };
            overrideAttrs.sch-core-python = {
              src = inputs.sch-core-python;
            };
            extends = lib.foldl' (acc: std: acc // { "cpp${std}" = mkCppOverlay std; }) { } cppStandards;
          };
      }
    );
}
