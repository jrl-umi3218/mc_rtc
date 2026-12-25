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

    eigen-qld.url = "github:jrl-umi3218/eigen-qld";
    eigen-qld.inputs.mc-rtc-nix.follows = "mc-rtc-nix";

    eigen-quadprog.url = "github:jrl-umi3218/eigen-quadprog";
    eigen-quadprog.inputs.mc-rtc-nix.follows = "mc-rtc-nix";

    # For unrelase cpp20 support
    sch-core.url = "github:jrl-umi3218/sch-core";
    sch-core.inputs.mc-rtc-nix.follows = "mc-rtc-nix";

    mesh-sampling.url = "github:jrl-umi3218/mesh_sampling";
    mesh-sampling.inputs.mc-rtc-nix.follows = "mc-rtc-nix";

    # For nanobind
    spacevecalg.url = "github:jrl-umi3218/SpaceVecAlg";
    spacevecalg.inputs.mc-rtc-nix.follows = "mc-rtc-nix";
    rbdyn.url = "github:jrl-umi3218/RBDyn";
    rbdyn.inputs.mc-rtc-nix.follows = "mc-rtc-nix";
    # rbdyn.url = "/home/arnaud/devel/mc-rtc-nix/workspace/RBDyn";

    jrl-cmakemodulesv2.url = "github:arntanguy/jrl-cmakemodules?ref=dependent-components";
    jrl-cmakemodulesv2.inputs.gepetto.follows = "mc-rtc-nix/gepetto";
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
            # Excluded from every package source:
            # - .github/ and repository automation/configuration files
            # - .clang-format,
            # - .mergify.yml
            # - .pre-commit-config.yaml
            # - mc-rtc uses .gitignore in CMakeModules/ListAllFiles.cmake so we keep it
            ignoredSourceFiles = [
              ".clang-format"
              ".mergify.yml"
              ".pre-commit-config.yaml"
            ];
            baseSourceFilter =
              path: type:
              let
                relativePath = lib.removePrefix "${toString ./.}/" (toString path);
                ignored =
                  relativePath == ".github"
                  || lib.hasPrefix ".github/" relativePath
                  || builtins.elem relativePath ignoredSourceFiles;
              in
              !ignored && lib.cleanSourceFilter path type;
            sourceFilter =
              path: type:
              let
                relativePath = lib.removePrefix "${toString ./.}/" (toString path);
              in
              # Used by the mc-rtc derivation:
              # - excludes everything in baseSourceFilter
              # - additionally excludes doc/
              # - additionally excludes binding/nanobind/docs/
              # This keeps compiled packages independent from documentation
              # changes.
              relativePath != "doc"
              && !lib.hasPrefix "doc/" relativePath
              && relativePath != "binding/nanobind/docs"
              && !lib.hasPrefix "binding/nanobind/docs/" relativePath
              && baseSourceFilter path type;
            docPackages =
              let
                mkDocSite =
                  {
                    mc-rtc,
                    python3,
                    bundlerEnv,
                    stdenv,
                    cmake,
                    doxygen,
                    doxygen-awesome-css,
                    spacevecalg,
                    rbdyn,
                    tasks,
                    eigen,
                    lib,
                    online,
                    name ? "all",
                    withYAML ? true,
                    withDoxygen ? true,
                    withPython ? false,
                  }:
                  let
                    jekyllEnv = bundlerEnv {
                      name = "mc-rtc-jekyll";
                      gemdir = ./doc;
                    };
                    docBaseUrl =
                      let
                        configured = builtins.getEnv "MC_RTC_DOC_BASEURL";
                      in
                      if configured == "" then "/mc_rtc" else configured;
                    pythonDocEnv = python3.withPackages (ps: [
                      ps.sphinx
                      ps.furo
                    ]);
                  in
                  stdenv.mkDerivation {
                    pname = if online then "mc-rtc-doc-online-${name}" else "mc-rtc-doc-${name}";
                    version = "2.17.1";
                    src = lib.cleanSourceWith {
                      src = ./.;
                      filter = baseSourceFilter;
                    };
                    nativeBuildInputs = [
                      python3
                      jekyllEnv
                    ]
                    ++ lib.optionals withDoxygen [
                      cmake
                      doxygen
                      doxygen-awesome-css
                    ]
                    ++ lib.optionals withPython [
                      pythonDocEnv
                      mc-rtc
                    ];
                    # This is intentionally a documentation-only derivation:
                    # installPhase invokes CMake in script mode to configure the
                    # shared Doxygen file, then runs Doxygen directly over the
                    # source headers. It never configures or builds mc_rtc.
                    dontConfigure = true;
                    dontBuild = true;
                    installPhase =
                      let
                        dependencyUrls =
                          if online then
                            {
                              sva = "https://jrl-umi3218.github.io/SpaceVecAlg/doxygen/HEAD/";
                              rbdyn = "https://jrl-umi3218.github.io/RBDyn/doxygen/HEAD/";
                              tasks = "https://jrl-umi3218.github.io/Tasks/doxygen/HEAD/";
                              eigen = "https://eigen.tuxfamily.org/dox/";
                            }
                          else
                            {
                              sva = "../../dependencies/SpaceVecAlg/html/";
                              rbdyn = "../../dependencies/RBDyn/html/";
                              tasks = "../../dependencies/Tasks/html/";
                              eigen = "../../dependencies/Eigen/html/";
                            };
                      in
                      ''
                        set -euo pipefail

                        source="$TMPDIR/mc_rtc-doc"
                        doxygen="$TMPDIR/mc_rtc-doxygen"
                        doxygenTheme="$TMPDIR/doxygen-awesome-css"
                        dependencies="$TMPDIR/mc_rtc-dependencies"
                        pythonDoc="$TMPDIR/mc_rtc-python-doc"
                        site="$out/share/doc/mc_rtc/site"
                        mkdir -p "$source/_plugins" "$site"
                        ${lib.optionalString withDoxygen ''
                          mkdir -p "$doxygen" "$dependencies"
                        ''}
                        ${lib.optionalString withPython ''
                          mkdir -p "$pythonDoc"
                          export MC_RTC_PYTHON_SITE_PACKAGES="${mc-rtc}/${python3.sitePackages}"
                          ${pythonDocEnv}/bin/sphinx-build \
                            -b html \
                            "$src/binding/nanobind/docs/source" \
                            "$pythonDoc"
                        ''}
                        ${lib.optionalString withDoxygen ''
                          mkdir -p "$doxygenTheme"
                          cp -r "${doxygen-awesome-css}/share/doxygen-awesome-css/." "$doxygenTheme/"
                          doxygenHeader="$TMPDIR/doxygen-header.html"
                          ${doxygen}/bin/doxygen -w html \
                            "$doxygenHeader" "$TMPDIR/doxygen-footer.html" "$TMPDIR/doxygen-style.css" \
                            >/dev/null
                          ${python3}/bin/python3 - "$doxygenHeader" <<'PY'
                          import sys
                          from pathlib import Path

                          path = Path(sys.argv[1])
                          text = path.read_text()
                          scripts = """
                          <style>
                          doxygen-awesome-dark-mode-toggle {
                            display: none !important;
                          }
                          </style>
                          <script type="text/javascript">
                          function setDoxygenTheme(dark) {
                            document.documentElement.classList.toggle("dark-mode", dark)
                            document.documentElement.classList.toggle("light-mode", !dark)
                          }
                          const systemDark = window.matchMedia("(prefers-color-scheme: dark)").matches
                          const storedLight = localStorage.getItem("prefers-light-mode-in-dark-mode")
                          const storedDark = localStorage.getItem("prefers-dark-mode-in-light-mode")
                          setDoxygenTheme((systemDark && !storedLight) || (!systemDark && storedDark))
                          window.addEventListener("message", function(event) {
                            if (event.data && event.data.type === "mc_rtc-theme") {
                              setDoxygenTheme(Boolean(event.data.dark))
                            }
                          })
                          new MutationObserver(function() {
                            window.parent.postMessage({
                              type: "mc_rtc-theme",
                              dark: document.documentElement.classList.contains("dark-mode")
                            }, "*")
                          }).observe(document.documentElement, { attributes: true, attributeFilter: ["class"] })
                          </script>
                          """
                          path.write_text(text.replace("</head>", scripts + "</head>", 1))
                          PY
                        ''}
                        ${lib.optionalString withDoxygen ''
                          mkdir -p \
                            "$dependencies/SpaceVecAlg" \
                            "$dependencies/RBDyn" \
                            "$dependencies/Tasks" \
                            "$dependencies/Eigen"
                        ''}
                        cp -r "$src/doc/." "$source/"
                        chmod -R u+w "$source"

                        cp "$src/doc/_plugins/data_page_generator.rb" "$source/_plugins/"
                        cp "$src/doc/_plugins/include_raw.rb" "$source/_plugins/"
                        cp "$src/doc/_plugins/link.rb" "$source/_plugins/"
                        cp "$src/doc/_plugins/pretty_json.rb" "$source/_plugins/"
                        sed \
                          "s#@CMAKE_INSTALL_PREFIX@/share/doc/mc_rtc/doxygen-html#$doxygen/doxygen-html#g" \
                          "$src/doc/_plugins/doxygen.in.rb" \
                          > "$source/_plugins/doxygen.rb"

                        ${lib.optionalString withDoxygen ''
                          cat > "$TMPDIR/sva_aliases.h" <<'EOF'
                          namespace sva {
                          using PTransformd = PTransform<double>;
                          using MotionVecd = MotionVec<double>;
                          using ForceVecd = ForceVec<double>;
                          using ImpedanceVecd = ImpedanceVec<double>;
                          using AdmittanceVecd = AdmittanceVec<double>;
                          using RBInertiad = RBInertia<double>;
                          using ABInertiad = ABInertia<double>;
                          }
                          EOF

                          generate_tagfile() {
                            name="$1"
                            input="$2"
                            dependency_output="$3"
                            tagfile="$TMPDIR/$name.doxytag"
                            cat > "$TMPDIR/$name.Doxyfile" <<EOF
                          PROJECT_NAME = $name
                          INPUT = $input
                          RECURSIVE = YES
                          EXTRACT_ALL = YES
                          EXTRACT_STATIC = YES
                          HIDE_UNDOC_MEMBERS = NO
                          GENERATE_HTML = ${if online then "NO" else "YES"}
                          OUTPUT_DIRECTORY = $dependency_output
                          HTML_OUTPUT = html
                          GENERATE_XML = NO
                          GENERATE_LATEX = NO
                          USE_MATHJAX = YES
                          GENERATE_TAGFILE = $tagfile
                          QUIET = YES
                          EOF
                            ${doxygen}/bin/doxygen "$TMPDIR/$name.Doxyfile"
                          if [ "$name" = SpaceVecAlg ]; then
                            ${python3}/bin/python3 - "$tagfile" <<'PY'
                          import sys
                          import xml.etree.ElementTree as ET

                          tagfile = sys.argv[1]
                          tree = ET.parse(tagfile)
                          root = tree.getroot()
                          targets = {
                            "PTransformd": "classsva_1_1PTransform.html",
                            "MotionVecd": "classsva_1_1MotionVec.html",
                            "ForceVecd": "classsva_1_1ForceVec.html",
                            "ImpedanceVecd": "classsva_1_1ImpedanceVec.html",
                            "AdmittanceVecd": "classsva_1_1AdmittanceVec.html",
                            "RBInertiad": "classsva_1_1RBInertia.html",
                            "ABInertiad": "classsva_1_1ABInertia.html",
                          }
                          for compound in root.findall("compound"):
                            if compound.findtext("name") != "sva":
                                continue
                            for member in compound.findall("member[@kind='typedef']"):
                                name = member.findtext("name")
                                if name in targets:
                                    member.find("anchorfile").text = targets[name]
                                    member.find("anchor").text = ""
                          tree.write(tagfile, encoding="utf-8", xml_declaration=True)
                          PY
                          elif [ "$name" = Eigen ]; then
                            ${python3}/bin/python3 - "$tagfile" <<'PY'
                          import sys
                          import xml.etree.ElementTree as ET

                          tagfile = sys.argv[1]
                          tree = ET.parse(tagfile)
                          root = tree.getroot()
                          targets = {
                            "MatrixXd": "classEigen_1_1Matrix.html",
                            "MatrixXf": "classEigen_1_1Matrix.html",
                            "MatrixXi": "classEigen_1_1Matrix.html",
                            "MatrixXcd": "classEigen_1_1Matrix.html",
                            "MatrixXcf": "classEigen_1_1Matrix.html",
                            "VectorXd": "classEigen_1_1Matrix.html",
                            "VectorXf": "classEigen_1_1Matrix.html",
                            "VectorXi": "classEigen_1_1Matrix.html",
                            "VectorXcd": "classEigen_1_1Matrix.html",
                            "VectorXcf": "classEigen_1_1Matrix.html",
                            "Vector2d": "classEigen_1_1Matrix.html",
                            "Vector3d": "classEigen_1_1Matrix.html",
                            "Vector4d": "classEigen_1_1Matrix.html",
                            "Vector6d": "classEigen_1_1Matrix.html",
                            "RowVectorXd": "classEigen_1_1Matrix.html",
                            "RowVectorXf": "classEigen_1_1Matrix.html",
                            "RowVectorXi": "classEigen_1_1Matrix.html",
                            "Quaterniond": "classEigen_1_1Quaternion.html",
                            "Quaternionf": "classEigen_1_1Quaternion.html",
                            "AngleAxisd": "classEigen_1_1AngleAxis.html",
                            "AngleAxisf": "classEigen_1_1AngleAxis.html",
                            "Isometry2d": "classEigen_1_1Transform.html",
                            "Isometry3d": "classEigen_1_1Transform.html",
                            "Affine2d": "classEigen_1_1Transform.html",
                            "Affine3d": "classEigen_1_1Transform.html",
                            "Projective2d": "classEigen_1_1Transform.html",
                            "Projective3d": "classEigen_1_1Transform.html",
                            "Translation2d": "classEigen_1_1Translation.html",
                            "Translation3d": "classEigen_1_1Translation.html",
                          }
                          namespace = next(
                              compound for compound in root.findall("compound")
                              if compound.get("kind") == "namespace"
                              and compound.findtext("name") == "Eigen"
                          )
                          members = {
                              member.findtext("name"): member
                              for member in namespace.findall("member[@kind='typedef']")
                          }
                          for name, anchorfile in targets.items():
                              member = members.get(name)
                              if member is None:
                                  member = ET.SubElement(namespace, "member", kind="typedef")
                                  ET.SubElement(member, "name").text = name
                                  ET.SubElement(member, "anchorfile")
                                  ET.SubElement(member, "anchor")
                              member.find("anchorfile").text = anchorfile
                              member.find("anchor").text = ""
                          tree.write(tagfile, encoding="utf-8", xml_declaration=True)
                          PY
                          fi
                            printf '%s\n' "$tagfile"
                          }

                          sva_tagfile="$(generate_tagfile SpaceVecAlg "${spacevecalg}/include $TMPDIR/sva_aliases.h" "$dependencies/SpaceVecAlg")"
                          rbdyn_tagfile="$(generate_tagfile RBDyn ${rbdyn}/include "$dependencies/RBDyn")"
                          tasks_tagfile="$(generate_tagfile Tasks ${tasks}/include "$dependencies/Tasks")"
                          eigen_tagfile="$(generate_tagfile Eigen ${eigen}/include/eigen3 "$dependencies/Eigen")"

                          cmake -DMC_RTC_DOCUMENTATION_TEMPLATE="$src/doc/Doxyfile.extra.in" \
                            -DMC_RTC_DOXYFILE="$TMPDIR/mc_rtc.Doxyfile" \
                            -DDOXYGEN_EXECUTABLE="${doxygen}/bin/doxygen" \
                            -DPROJECT_SOURCE_DIR="$src" \
                            -DPROJECT_VERSION=2.17.1 \
                            -DMC_RTC_DOXYGEN_OUTPUT_DIRECTORY="$doxygen" \
                            -DMC_RTC_DOXYGEN_HTML_OUTPUT=doxygen-html \
                            -DMC_RTC_DOXYGEN_GENERATE_TAGFILE="$doxygen/doxygen-html/mc_rtc.doxytag" \
                            -DMC_RTC_DOXYGEN_HTML_HEADER="$doxygenHeader" \
                            -DMC_RTC_DOXYGEN_EXTRA_STYLESHEET="$doxygenTheme/doxygen-awesome.css $doxygenTheme/doxygen-awesome-sidebar-only.css" \
                            -DMC_RTC_DOXYGEN_EXTRA_FILES="$doxygenTheme/doxygen-awesome-fragment-copy-button.js $doxygenTheme/doxygen-awesome-paragraph-link.js $doxygenTheme/doxygen-awesome-interactive-toc.js $doxygenTheme/doxygen-awesome-tabs.js" \
                            -DMC_RTC_DOXYGEN_TAGFILES="$sva_tagfile=${dependencyUrls.sva} $rbdyn_tagfile=${dependencyUrls.rbdyn} $tasks_tagfile=${dependencyUrls.tasks} $eigen_tagfile=${dependencyUrls.eigen}" \
                            -DMC_RTC_DOXYGEN_PREDEFINED="PTransformd=PTransform<double> MotionVecd=MotionVec<double> ForceVecd=ForceVec<double> ImpedanceVecd=ImpedanceVec<double> AdmittanceVecd=AdmittanceVec<double> RBInertiad=RBInertia<double> ABInertiad=ABInertia<double>" \
                            -P "$src/doc/GenerateDoxygen.cmake"
                        ''}

                        export LANG=C.UTF-8
                        export LC_ALL=C.UTF-8
                        export BUNDLE_FORCE_RUBY_PLATFORM=true
                        export MC_RTC_DOXYGEN_TAGFILE="$doxygen/doxygen-html/mc_rtc.doxytag"
                        extraConfig="$TMPDIR/extra-config.yml"
                        : > "$extraConfig"
                        ${lib.optionalString withPython ''
                          echo "python_api: true" >> "$extraConfig"
                        ''}
                        ${lib.optionalString online ''
                          echo "baseurl: ${docBaseUrl}" >> "$extraConfig"
                        ''}
                        ${lib.optionalString (!withYAML) ''
                          export MC_RTC_JEKYLL_SKIP_JSON_SCHEMAS=1
                        ''}
                        ${jekyllEnv}/bin/jekyll build \
                          --source "$source" \
                          --destination "$site" \
                          --config "$source/_config.yml,$extraConfig"
                        ${lib.optionalString withPython ''
                          mkdir -p "$site/python-api"
                          cp -r "$pythonDoc/." "$site/python-api/"
                        ''}
                        ${lib.optionalString withDoxygen ''
                          mkdir -p "$site/dependencies"
                          cp -r "$dependencies/." "$site/dependencies/"
                          mkdir -p "$site/doxygen/HEAD"
                          cp -r "$doxygen/doxygen-html/." "$site/doxygen/HEAD/"
                        ''}
                      '';
                  };
                mkDocPackage =
                  config:
                  {
                    mc-rtc,
                    python3,
                    bundlerEnv,
                    stdenv,
                    cmake,
                    doxygen,
                    doxygen-awesome-css,
                    spacevecalg,
                    rbdyn,
                    tasks,
                    eigen,
                    lib,
                  }:
                  mkDocSite (
                    {
                      inherit
                        mc-rtc
                        python3
                        bundlerEnv
                        stdenv
                        cmake
                        doxygen
                        doxygen-awesome-css
                        spacevecalg
                        rbdyn
                        tasks
                        eigen
                        lib
                        ;
                    }
                    // config
                  );
              in
              {
                mc-rtc-doc = mkDocPackage {
                  online = false;
                  name = "all";
                  withYAML = true;
                  withDoxygen = true;
                  withPython = true;
                };
                mc-rtc-doc-online = mkDocPackage {
                  online = true;
                  name = "all";
                  withYAML = true;
                  withDoxygen = true;
                  withPython = true;
                };
                mc-rtc-doc-yaml = mkDocPackage {
                  online = false;
                  name = "yaml";
                  withYAML = true;
                  withDoxygen = false;
                  withPython = false;
                };
                mc-rtc-doc-online-yaml = mkDocPackage {
                  online = true;
                  name = "yaml";
                  withYAML = true;
                  withDoxygen = false;
                  withPython = false;
                };
                mc-rtc-doc-doxygen = mkDocPackage {
                  online = false;
                  name = "doxygen";
                  withYAML = false;
                  withDoxygen = true;
                  withPython = false;
                };
                mc-rtc-doc-online-doxygen = mkDocPackage {
                  online = true;
                  name = "doxygen";
                  withYAML = false;
                  withDoxygen = true;
                  withPython = false;
                };
                mc-rtc-doc-python = mkDocPackage {
                  online = false;
                  name = "python";
                  withYAML = false;
                  withDoxygen = false;
                  withPython = true;
                };
                mc-rtc-doc-online-python = mkDocPackage {
                  online = true;
                  name = "python";
                  withYAML = false;
                  withDoxygen = false;
                  withPython = true;
                };
                mc-rtc-doc-all = mkDocPackage {
                  online = false;
                  name = "all";
                  withYAML = true;
                  withDoxygen = true;
                  withPython = true;
                };
                mc-rtc-doc-online-all = mkDocPackage {
                  online = true;
                  name = "all";
                  withYAML = true;
                  withDoxygen = true;
                  withPython = true;
                };
              };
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
            packages = docPackages;

            overlays = [
              inputs.eigen-qld.overlays.flakoboros
              inputs.eigen-quadprog.overlays.flakoboros
              inputs.spacevecalg.overlays.flakoboros
              inputs.rbdyn.overlays.flakoboros
              inputs.jrl-cmakemodulesv2.overlays.flakoboros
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
            overrideAttrs.ndcurves = { drv-prev, pkgs-final, ... }: {
              pname = "ndcurves-no-pinocchio";
              cmakeFlags = (drv-prev.cmakeFlags or [ ]) ++ [
                (lib.cmakeBool "CURVES_WITH_PINOCCHIO_SUPPORT" false)
                (lib.cmakeBool "BUILD_TESTING" false)
              ];
              doCheck = false;
              propagatedBuildInputs = [
                pkgs-final.eigen
                pkgs-final.boost
              ]; # remove pinocchio
            };
            overrides.ndcurves.pythonSupport = false;
            overrideAttrs.rbdyn = { drv-prev, ... }: {
              doCheck = false;
              nativeBuildInputs = lib.filter (input: !(lib.hasInfix "pytest" (input.pname or ""))) (
                drv-prev.nativeBuildInputs or [ ]
              );
              cmakeFlags = (drv-prev.cmakeFlags or [ ]) ++ [
                (lib.cmakeBool "BUILD_TESTING" false)
                (lib.cmakeBool "BENCHMARKS" false)
              ];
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
              let
                jekyllEnv = pkgs-final.bundlerEnv {
                  name = "mc-rtc-jekyll";
                  gemdir = ./doc;
                };
              in
              {
                outputs = [
                  "out"
                  "doc"
                ];
                src = lib.cleanSourceWith {
                  src = ./.;
                  filter = sourceFilter;
                };
                nativeBuildInputs =
                  with pkgs-final;
                  [
                    ninja
                    doxygen
                    doxygen-awesome-css
                    python3Packages.python
                    python3Packages.setuptools
                    jekyllEnv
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
                doCheck = true;
                enableParallelChecking = false;
                cmakeFlags = [
                  (lib.cmakeBool "BUILD_TESTING" true)
                  (lib.cmakeBool "BUILD_DOCUMENTATION" false)
                  (lib.cmakeBool "PYTHON_BINDING" true)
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
                postBuild = ''
                  doxygenHeader="$TMPDIR/doxygen-header.html"
                  ${pkgs-final.doxygen}/bin/doxygen -w html \
                    "$doxygenHeader" "$TMPDIR/doxygen-footer.html" "$TMPDIR/doxygen-style.css" \
                    >/dev/null
                  ${pkgs-final.python3}/bin/python3 - "$doxygenHeader" <<'PY'
                  import sys
                  from pathlib import Path

                  path = Path(sys.argv[1])
                  text = path.read_text()
                  scripts = """
                  <style>
                  doxygen-awesome-dark-mode-toggle {
                    display: none !important;
                  }
                  </style>
                  <script type="text/javascript">
                  function setDoxygenTheme(dark) {
                    document.documentElement.classList.toggle("dark-mode", dark)
                    document.documentElement.classList.toggle("light-mode", !dark)
                  }
                  const systemDark = window.matchMedia("(prefers-color-scheme: dark)").matches
                  const storedLight = localStorage.getItem("prefers-light-mode-in-dark-mode")
                  const storedDark = localStorage.getItem("prefers-dark-mode-in-light-mode")
                  setDoxygenTheme((systemDark && !storedLight) || (!systemDark && storedDark))
                  window.addEventListener("message", function(event) {
                  if (event.data && event.data.type === "mc_rtc-theme") {
                    setDoxygenTheme(Boolean(event.data.dark))
                  }
                  })
                  new MutationObserver(function() {
                  window.parent.postMessage({
                    type: "mc_rtc-theme",
                    dark: document.documentElement.classList.contains("dark-mode")
                  }, "*")
                  }).observe(document.documentElement, { attributes: true, attributeFilter: ["class"] })
                  </script>
                  """
                  path.write_text(text.replace("</head>", scripts + "</head>", 1))
                  PY
                  cmake -DMC_RTC_DOCUMENTATION_TEMPLATE="$src/doc/Doxyfile.extra.in" \
                    -DMC_RTC_DOXYFILE="$PWD/doc/Doxyfile" \
                    -DDOXYGEN_EXECUTABLE="${pkgs-final.doxygen}/bin/doxygen" \
                    -DPROJECT_SOURCE_DIR="$src" \
                    -DPROJECT_VERSION=2.17.1 \
                    -DMC_RTC_DOXYGEN_OUTPUT_DIRECTORY="$PWD/doc" \
                    -DMC_RTC_DOXYGEN_HTML_OUTPUT=doxygen-html \
                    -DMC_RTC_DOXYGEN_GENERATE_TAGFILE="$PWD/doc/doxygen-html/mc_rtc.doxytag" \
                    -DMC_RTC_DOXYGEN_HTML_HEADER="$doxygenHeader" \
                    -DMC_RTC_DOXYGEN_EXTRA_STYLESHEET="${pkgs-final.doxygen-awesome-css}/share/doxygen-awesome-css/doxygen-awesome.css ${pkgs-final.doxygen-awesome-css}/share/doxygen-awesome-css/doxygen-awesome-sidebar-only.css" \
                    -DMC_RTC_DOXYGEN_EXTRA_FILES="${pkgs-final.doxygen-awesome-css}/share/doxygen-awesome-css/doxygen-awesome-fragment-copy-button.js ${pkgs-final.doxygen-awesome-css}/share/doxygen-awesome-css/doxygen-awesome-paragraph-link.js ${pkgs-final.doxygen-awesome-css}/share/doxygen-awesome-css/doxygen-awesome-interactive-toc.js ${pkgs-final.doxygen-awesome-css}/share/doxygen-awesome-css/doxygen-awesome-tabs.js" \
                    -P "$src/doc/GenerateDoxygen.cmake"
                '';
                postInstall = ''
                    site="$out/share/doc/mc_rtc/site"
                    source="$TMPDIR/mc_rtc-doc"
                  doxygen="$out/share/doc/mc_rtc/doxygen-html"
                    mkdir -p "$site"
                  mkdir -p "$doxygen"
                  cp -r doc/doxygen-html/. "$doxygen/"
                    cp -r "$src/doc/." "$source"
                    chmod -R u+w "$source"
                    cp "$out/share/doc/mc_rtc/jekyll/plugins/"*.rb "$source/_plugins/"
                    export LANG=C.UTF-8
                    export LC_ALL=C.UTF-8
                    export BUNDLE_FORCE_RUBY_PLATFORM=true
                    export MC_RTC_DOXYGEN_TAGFILE="$doxygen/mc_rtc.doxytag"
                    jekyll build \
                      --source "$source" \
                      --destination "$site"
                    mkdir -p "$site/json/schemas"
                    cp -r "$source/_data/schemas/." "$site/json/schemas/"
                    for file in $(find "$site" -type f); do
                      sed -i \
                        -e "s#$doc/share/doc/SpaceVecAlg/doxygen-html/#https://jrl-umi3218.github.io/SpaceVecAlg/doxygen/HEAD/#g" \
                        -e "s#$doc/share/doc/RBDyn/doxygen-html/#https://jrl-umi3218.github.io/RBDyn/doxygen/HEAD/#g" \
                        -e "s#$doc/share/doc/Tasks/doxygen-html/#https://jrl-umi3218.github.io/Tasks/doxygen/HEAD/#g" \
                        -e "s#$doc/share/doc/sch-core/doxygen-html/#https://jrl-umi3218.github.io/sch-core/doxygen/HEAD/#g" \
                        -e "s#$doc/share/doc/mc_rbdyn_urdf/doxygen-html/#https://jrl-umi3218.github.io/mc_rbdyn_urdf/doxygen/HEAD/#g" \
                        -e "s#$doc/share/doc/TVM/doxygen-html/#https://jrl-umi3218.github.io/tvm/doxygen/HEAD/#g" \
                        -e "s#/usr/local/share/doc/SpaceVecAlg/doxygen-html/#https://jrl-umi3218.github.io/SpaceVecAlg/doxygen/HEAD/#g" \
                        -e "s#/usr/local/share/doc/RBDyn/doxygen-html/#https://jrl-umi3218.github.io/RBDyn/doxygen/HEAD/#g" \
                        -e "s#/usr/local/share/doc/Tasks/doxygen-html/#https://jrl-umi3218.github.io/Tasks/doxygen/HEAD/#g" \
                        -e "s#/usr/local/share/doc/sch-core/doxygen-html/#https://jrl-umi3218.github.io/sch-core/doxygen/HEAD/#g" \
                        -e "s#/usr/local/share/doc/mc_rbdyn_urdf/doxygen-html/#https://jrl-umi3218.github.io/mc_rbdyn_urdf/doxygen/HEAD/#g" \
                        -e "s#/usr/local/share/doc/TVM/doxygen-html/#https://jrl-umi3218.github.io/tvm/doxygen/HEAD/#g" \
                        "$file"
                    done
                    mkdir -p "$site/doxygen"
                    if [ -d "$doxygen" ]; then
                      cp -r "$doxygen" "$site/doxygen/HEAD"
                    else
                      echo "warning: mc_rtc Doxygen output was not generated"
                    fi
                '';
              };
            overrideAttrs.sch-core = { drv-prev, ... }: {
              src = inputs.sch-core;
              cmakeFlags = (drv-prev.cmakeFlags or [ ]) ++ [ (lib.cmakeBool "BUILD_TESTING" false) ];
            };
            extends = lib.foldl' (acc: std: acc // { "cpp${std}" = mkCppOverlay std; }) { } cppStandards;
          };
      }
    );
}
