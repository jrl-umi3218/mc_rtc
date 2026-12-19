import os

# Configuration file for the Sphinx documentation builder.
#
# For the full list of built-in configuration values, see the documentation:
# https://www.sphinx-doc.org/en/master/usage/configuration.html

# -- Project information -----------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#project-information

project = "mc_rtc"
copyright = "2025, CNRS-AIST JRL, LIRMM"
author = "CNRS-AIST JRL, LIRMM"
release = "2.17.1"

# -- General configuration ---------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#general-configuration
extensions = [
    "sphinx.ext.autodoc",
    # "sphinx.ext.napoleon",  # For Google/NumPy docstring support
]

templates_path = ["_templates"]
exclude_patterns = []

# autodoc options
autodoc_typehints = "description"
autodoc_default_options = {
    "members": True,
    "undoc-members": True,
    "show-inheritance": True,
}
autoapi_dirs = [
    # "/home/vscode/workspace/install/mc-rtc-venv/lib/python3.12/site-packages/mc_rtc",
    # "/home/vscode/workspace/install/mc-rtc-venv/lib/python3.12/site-packages/sva",
    # "/home/vscode/workspace/install/mc-rtc-venv/lib/python3.12/site-packages/rbdyn",
    "/home/arnaud/devel/mc-rtc-nix/workspace/mc_rtc/build/lib/site-packages/mc_rtc",
    "/home/arnaud/devel/mc-rtc-nix/workspace/SpaceVecAlg/build/lib/site-packages/sva",
    "/home/vscode/workspace/install/mc-rtc-venv/lib/python3.12/site-packages/sva",
    "/home/vscode/workspace/install/mc-rtc-venv/lib/python3.12/site-packages/rbdyn",
]
autoapi_file_patterns = ["*.pyi", "*.py"]
autoapi_python_class_content = "both"


# -- Options for HTML output -------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#options-for-html-output

# html_theme = 'alabaster'
# html_theme = "furo"

html_theme = "furo"
html_theme_options = {
    "repository_url": "https://github.com/jrl-umi3218/mc_rtc",
    "use_repository_button": True,
    "use_download_button": False,
}
html_title = ""
html_logo = "_static/images/mc_rtc_logo.png"

html_static_path = ["_static"]
html_css_files = ["mc_rtc_theme.css"]
html_js_files = ["mc_rtc_theme.js"]

python_site_packages = os.environ.get("MC_RTC_PYTHON_SITE_PACKAGES")
if python_site_packages:
    autoapi_dirs = [python_site_packages]
else:
    autoapi_dirs = []
