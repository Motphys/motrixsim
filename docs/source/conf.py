# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# ==============================================================================

# Configuration file for the Sphinx documentation builder.
#
# For the full list of built-in configuration values, see the documentation:
# https://www.sphinx-doc.org/en/master/usage/configuration.html

import os
import shutil
import site
import subprocess
import sys
from pathlib import Path

project_root = Path(__file__).parents[2].resolve()
workspace_root = project_root.parent
motrixsim_path = None

# 优先检查项目目录中的包
pkg_candidate = workspace_root / "motrixsim-core" / "motrixsim"
if (pkg_candidate / "__init__.py").exists():
    motrixsim_path = pkg_candidate
else:
    # 检查site-packages目录
    for site_path in map(Path, site.getsitepackages()):
        candidate = site_path / "motrixsim"
        if (candidate / "__init__.py").exists():
            motrixsim_path = candidate
            break

print(f"MotrixSim Package Path: {motrixsim_path}")

if not motrixsim_path:
    raise ImportError(
        "motrixsim package not found in:\n"
        f"- Project directory: {project_root}\n"
        f"- Site-packages: {site.getsitepackages()}"
    )

# 确保路径唯一性且优先加载。源码树里存在构建好的扩展模块时，必须插入包的
# 父目录：插入包目录本身会让 `import motrixsim` 命中目录里的扩展模块
# （无 `__path__`），导致 `motrixsim.gpu` 等子包无法导入。CI 使用 wheel
# 安装（源码树没有扩展模块），此时保持插入包目录，让 import 落到 wheel。
local_extension = next(
    (p for p in motrixsim_path.iterdir() if p.suffix in {".so", ".pyd", ".dylib"}),
    None,
)
sys_path_entry = motrixsim_path.parent if local_extension is not None else motrixsim_path
if str(sys_path_entry) not in sys.path:
    sys.path.insert(0, str(sys_path_entry))

__version__ = "0.1.0"

# -- Project information -----------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#project-information

project = "MotrixSim"
copyright = "2025, Motphys"
author = "Motphys"
release = __version__
version = __version__
language = "zh_CN"


def setup(app):
    app.connect("builder-inited", maybe_generate_agent_api_docs)
    app.connect("builder-inited", copy_file_by_language)
    app.connect("html-page-context", add_home_navigation, priority=700)
    app.connect("html-page-context", add_examples_gallery)


def add_examples_gallery(app, pagename, templatename, context, doctree):
    """Expose the original example paths behind Sphinx's hashed download URLs."""
    if pagename != "user_guide/overview/examples":
        return

    import json

    from bs4 import BeautifulSoup
    from pygments import lex
    from pygments.lexers import PythonLexer
    from pygments.token import STANDARD_TYPES
    from sphinx import addnodes
    from sphinx.util.osutil import relative_uri

    paths = {}
    for node in doctree.findall(addnodes.download_reference):
        target = node.get("reftarget", "")
        if target.startswith("../../../../examples/") and target.endswith(".py") and node.get("filename"):
            paths[str(node["filename"])] = target.removeprefix("../../../../")

    # Lazy-load token classes and text, not HTML, so source is never executed in the browser.
    lexer = PythonLexer(stripnl=False, ensurenl=False)
    body = BeautifulSoup(context["body"], "html.parser")
    for link in body.select("a.download[href]"):
        filename = link["href"].partition("_downloads/")[2]
        if filename not in paths:
            continue
        path = paths[filename]
        link["data-example"] = path
        source = (project_root / path).resolve()
        if not source.is_relative_to((project_root / "examples").resolve()) or not source.is_file():
            continue
        tokens = [(STANDARD_TYPES.get(kind, ""), text) for kind, text in lex(source.read_text(encoding="utf-8"), lexer)]
        asset = f"_static/example-source/{filename}.json"
        output = Path(app.outdir) / asset
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(tokens, ensure_ascii=False), encoding="utf-8")
        link["data-tokens"] = relative_uri(app.builder.get_target_uri(pagename), asset)
    context["body"] = str(body)
    app.add_css_file("css/examples.css")
    app.add_js_file("js/examples.js", defer="defer")


def add_home_navigation(app, pagename, templatename, context, doctree):
    """Render the guide's grouped navigation with links relative to the home page."""
    context["home_title"] = app.env.titles[app.config.root_doc].astext()
    if pagename != app.config.root_doc:
        return

    from bs4 import BeautifulSoup
    from pydata_sphinx_theme.toctree import add_collapse_checkboxes, get_nonroot_toctree
    from sphinx.environment.adapters.toctree import TocTree

    tree = get_nonroot_toctree(
        app,
        pagename,
        "user_guide/index",
        TocTree(app.env),
        maxdepth=int(context["theme_navigation_depth"]),
        collapse=False,
        includehidden=True,
        titles_only=True,
    )
    if tree is not None:
        nav = BeautifulSoup(app.builder.render_partial(tree)["fragment"], "html.parser")
        for group in nav.find_all("ul", recursive=False):
            group["class"] = ["nav", "bd-sidenav"]
        add_collapse_checkboxes(nav)
        context["guide_tree"] = str(nav)
        # The root now has a navigation tree, so keep PyData’s native collapse control.
        context["suppress_sidebar_toctree"] = lambda **kwargs: False


def maybe_generate_agent_api_docs(app):
    """Optionally generate agent API docs during Sphinx build."""
    if os.environ.get("MOTRIXSIM_BUILD_AGENT_API_DOCS") != "1":
        return

    script = project_root / "scripts" / "gen_agent_api_docs.py"
    print(f"Generating agent API docs via {script}")
    subprocess.run([sys.executable, str(script)], cwd=project_root, check=True)


def copy_file_by_language(app):
    """根据语言配置复制语言目录"""
    lang = app.config.language
    srcdir = Path(app.srcdir)

    # Copy shared (language-neutral) content first
    shared_dir = srcdir / "_shared"
    if shared_dir.exists() and shared_dir.is_dir():
        shutil.copytree(shared_dir, srcdir, dirs_exist_ok=True, copy_function=shutil.copy2)
        print(f"Copied shared directory: {shared_dir} -> {srcdir}")

    # Then copy language-specific content (can override shared files)
    lang_dir = srcdir / lang
    if lang_dir.exists() and lang_dir.is_dir():
        shutil.copytree(lang_dir, srcdir, dirs_exist_ok=True, copy_function=shutil.copy2)
        print(f"Copied language directory: {lang_dir} -> {srcdir}")
    else:
        print(f"[WARNING] Language directory not found: {lang_dir}")


# -- General configuration ---------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#general-configuration

extensions = [
    # Include documentation from docstrings
    "sphinx.ext.autodoc",
    # Support for NumPy and Google style docstrings
    "sphinx.ext.napoleon",
    # Generate autodoc summaries
    "sphinx.ext.autosummary",
    # Extending your autodoc API docs with a summary
    "autodocsumm",
    "sphinx.ext.mathjax",
    "sphinx.ext.viewcode",
    "sphinx.ext.intersphinx",
    "sphinx_copybutton",
    "myst_parser",
    "sphinx_subfigure",
    "sphinxcontrib.video",
    "sphinx_togglebutton",
    "sphinx_design",
]

# https://sphinx-design.readthedocs.io/en/pydata-theme/get_started.html#usage
myst_enable_extensions = ["colon_fence", "deflist"]

### Autodoc configurations ###
# put type hints inside the signature instead of the description (easier to maintain)
autodoc_typehints = "both"
# Define the order in which automodule and autoclass members are listed
autodoc_member_order = "groupwise"
# default autodoc settings
autodoc_default_options = {
    "autosummary": True,
}

autodoc_typehints_description_target = "all"
autodoc_default_flags = ["members", "show-inheritance", "undoc-members"]


# generate autosummary even if no references
autosummary_generate = True
autosummary_generate_overwrite = False

# Add any paths that contain templates here, relative to this directory.
templates_path = ["_templates"]
# List of patterns, relative to source directory, that match files and
# directories to ignore when looking for source files.
# This pattern also affects html_static_path and html_extra_path.
exclude_patterns = ["index_*.md", "api_reference/low**", "zh_CN/**", "en/**", "_shared/**"]

# https://myst-parser.readthedocs.io/en/latest/syntax/optional.html
myst_enable_extensions = ["colon_fence", "dollarmath"]
# https://github.com/executablebooks/MyST-Parser/issues/519#issuecomment-1037239655
myst_heading_anchors = 4

# -- Options for HTML output -------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#options-for-html-output
html_title = "MotrixSim Documentation"
html_theme = "pydata_sphinx_theme"
html_sidebars = {
    "index": ["sidebar-collapse.html", "home-navigation.html"],
    "user_guide/**": ["sidebar-collapse.html", "home-navigation.html"],
    "user_guide/getting_started/mjcf_reference": [],
}
html_static_path = ["_static"]
html_logo = "_static/Motphys_logo_Black.svg"
html_favicon = "_static/Motphys_Logo_only_Black_100x100px.svg"
html_show_copyright = True
html_show_sphinx = False
html_last_updated_fmt = ""  # to reveal the build date in the pages meta

html_theme_options = {
    # https://pydata-sphinx-theme.readthedocs.io/en/stable/user_guide/navigation.html
    "show_nav_level": 1,
    "show_toc_level": 5,
    # https://pydata-sphinx-theme.readthedocs.io/en/stable/user_guide/source-buttons.html#add-an-edit-button
    "use_edit_page_button": False,
    # https://pydata-sphinx-theme.readthedocs.io/en/stable/user_guide/indices.html#add-indices-links
    "primary_sidebar_end": ["indices.html"],
    "logo": {
        "text": "MotrixSim Docs",
        "image_light": "_static/Motphys_logo_Black.svg",
        "image_dark": "_static/Motphys_logo_White.svg",
    },
    # https://pydata-sphinx-theme.readthedocs.io/en/stable/user_guide/layout.html#configure-the-navbar-center-alignment
    "navbar_start": ["navbar-logo"],
    "navbar_center": ["navbar-nav"],  # "version-switcher"
    "navbar_persistent": ["search-button-field.html"],
    "navbar_end": ["navbar-icon-links", "theme-switcher"],
    # https://pydata-sphinx-theme.readthedocs.io/en/stable/user_guide/layout.html#configure-the-navbar-center-alignment
    "navbar_align": "content",
    # https://pydata-sphinx-theme.readthedocs.io/en/stable/user_guide/page-toc.html#per-page-secondary-sidebar-content
    "secondary_sidebar_items": ["page-toc", "sidebar-ethical-ads"],
    # https://pydata-sphinx-theme.readthedocs.io/en/stable/user_guide/layout.html#footer-content
    "show_prev_next": True,
    # https://pydata-sphinx-theme.readthedocs.io/en/stable/user_guide/announcements.html#version-warning-banners
    "show_version_warning_banner": False,
    # https://pydata-sphinx-theme.readthedocs.io/en/stable/user_guide/layout.html#footer-content
    "footer_start": ["copyright", "sphinx-version"],
    "footer_end": ["theme-version"],
    # https://pydata-sphinx-theme.readthedocs.io/en/stable/user_guide/header-links.html#navigation-bar-external-links
    "header_links_before_dropdown": 10,
    # https://pydata-sphinx-theme.readthedocs.io/en/stable/user_guide/header-links.html#icon-links
    # Issue/Discussion links live here (navbar_end, right-aligned) instead of
    # external_links so they don't crowd the primary Reference navbar.
    "icon_links": [
        {
            # Label for this link
            "name": "GitHub",
            # URL where the link will redirect
            "url": "https://github.com/Motphys/motrixsim-docs",  # required
            # Icon class (if "type": "fontawesome"), or path to local image (if "type": "local")
            "icon": "fa-brands fa-github",
            "type": "fontawesome",
        },
        {
            "name": "Issues",
            "url": "https://github.com/Motphys/motrixsim-docs/issues",
            "icon": "fa-regular fa-circle-question",
            "type": "fontawesome",
        },
        {
            "name": "Discussions",
            "url": "https://github.com/Motphys/motrixsim-docs/discussions",
            "icon": "fa-regular fa-comments",
            "type": "fontawesome",
        },
        {
            "name": "About Motphys",
            "url": "https://www.motphys.com",
            "icon": "fa-solid fa-building",
            "type": "fontawesome",
        },
    ],
}
project_version = os.environ.get("READTHEDOCS_VERSION")
if project_version is None:
    project_version = __version__

# Single source of truth for the "contact Motphys for a commercial/academic license"
# link. Referenced from many places (hand-written guides and the auto-generated MJCF
# reference), so it is configured once here and injected into every page as a global
# JS variable via `_templates/layout.html`; `_static/js/custom.js` then wires it onto
# every `<a class="pro-license-btn">`.
pro_license_url = "https://www.motphys.com/zh/motrixsim/#compare"

html_context = {
    "pro_license_url": pro_license_url,
}
html_css_files = [
    "css/custom.css",
    "css/python-api.css",
]
html_js_files = [
    "js/custom.js",
    "js/python-api.js",
]
