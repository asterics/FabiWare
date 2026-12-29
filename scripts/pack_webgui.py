"""
Packs the web GUI into a C++ header, so that the device can host it (see src/webserver.h).

Only files which are used by webgui/index.html are included: starting from this page, all references in html, js and css files are followed.
They are joined to one compressed html file, because loading many files via Wi-Fi is slow and fails if one of them gets lost.

Used by PlatformIO before the build (see platformio.ini), or manually: python3 scripts/pack_webgui.py <folder for webgui_files.h>
"""
import base64
import gzip
import hashlib
import json
import os
import re
import subprocess
import sys
import time

START_PAGE = "index.html"
HEADER_NAME = "webgui_files.h"
VERSION_PLACEHOLDER = "C.GUI_VERSION = 'development';"      # in js_new/constantsGeneric.js
TEXT_FILES = (".html", ".js", ".css", ".svg")
CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8",
    ".svg": "image/svg+xml", ".ico": "image/x-icon", ".png": "image/png"
}


def find_references(path, text):
    """@return paths of the files (relative to the web GUI folder) which are used by the given file"""
    folder = os.path.dirname(path)
    found = []
    if path.endswith(".html"):
        found += [os.path.join(folder, name) for name in re.findall(r'(?:src|href)="([^"]+)"', text)]
    if path.endswith((".html", ".js")):
        # (imports from other servers are only needed for the connection via USB)
        found += [os.path.join(folder, name) for name in re.findall(r"""(?:from|import)\s*['"](\.[^'"]+)['"]""", text)]
        found += re.findall(r"img/[\w-]+\.\w+", text)
        # names of icons, see FaIcon.js
        if re.search(r"\bfa[bsr] \$\{", text):
            raise ValueError(f"web GUI: {path} contains an incomplete icon name, e.g. \"far ${{name}}\". Please use complete names like 'far eye'.")
        icons = [f"lib/fa-svgs/{style}/{icon}.svg" for style, icon in re.findall(r"\b(fa[bsr]) ([a-z0-9-]+)", text)]
        found += [icon for icon in icons if os.path.isfile(os.path.join(WEBGUI, icon))]
    if path.endswith(".css"):
        found += [os.path.join(folder, name) for name in re.findall(r"""url\(["']?([^)"']+)""", text) if not name.startswith("data:")]
    return [os.path.normpath(name).replace(os.sep, "/") for name in found]


def collect_files():
    files = {}
    todo = [START_PAGE]
    while todo:
        path = todo.pop()
        if path in files:
            continue
        # must never be part of a firmware file: API keys, and anything outside of the web GUI
        if "secrets" in path.lower() and not path.endswith(".js") or path.startswith(".."):
            raise ValueError(f"web GUI: {path} must not be packed")
        if os.path.splitext(path)[1] not in CONTENT_TYPES:
            raise ValueError(f"web GUI: unknown file type of {path}")
        with open(os.path.join(WEBGUI, path), "rb") as f:
            files[path] = f.read()
        if path.endswith(TEXT_FILES):     # must not depend on the settings of git
            files[path] = files[path].replace(b"\r\n", b"\n")
        if path.endswith((".html", ".js", ".css")):
            todo += find_references(path, files[path].decode("utf-8-sig"))
    return files


IMPORT = re.compile(r"""^[ \t]*import\s+(?:([^'";]+?)\s+from\s+)?['"](\.[^'"]+)['"][ \t]*;?""", re.M)
EXPORT_LIST = re.compile(r"\bexport\s*\{([^}]*)\}\s*;?\s*$")
EXPORT_DEFAULT = re.compile(r"(^|;)[ \t]*export\s+default\s+", re.M)


class Bundle:
    """
    Joins JavaScript modules to one script. Every module becomes a function; exported names are variables outside of these functions, so that
    all modules can use them, even if they import each other. Therefore exported names must be unique and imports can't rename them.
    """

    def __init__(self, files):
        self.files = files
        self.exports = {}      # name -> path of the module
        self.done = set()
        self.code = []

    def export(self, path, name):
        if self.exports.setdefault(name, path) != path:
            raise ValueError(f"web GUI: {path} and {self.exports[name]} export the same name {name}")
        return f"$set_{name}({{}});"

    def default_name(self, path):
        return re.sub(r"\W", "_", os.path.basename(path).split(".")[0])

    def add(self, path, text=None):
        """Adds a module after all modules which it needs, this is the same order as in the browser"""
        if path in self.done:
            return
        self.done.add(path)
        if text is None:
            text = self.files[path].decode("utf-8-sig")
        text = text.replace("\r\n", "\n")
        for names, target in IMPORT.findall(text):
            target = os.path.normpath(os.path.join(os.path.dirname(path), target)).replace(os.sep, "/")
            self.add(target)
            self.check_import(path, names.strip(), target)
        text = IMPORT.sub("", text)

        def export_list(match):
            result = ""
            for item in filter(None, (item.strip() for item in match.group(1).split(","))):
                local, _, name = item.partition(" as ")
                result += self.export(path, (name or local).strip()).format(local.strip())
            return "\n" + result
        text = EXPORT_LIST.sub(export_list, text.rstrip())
        if EXPORT_DEFAULT.search(text):
            name = self.default_name(path)
            text = EXPORT_DEFAULT.sub(r"\1const $default = ", text) + "\n" + self.export(path, name).format("$default")
        if re.search(r"(^|;)[ \t]*(import|export)\b(?!\s*\()", text, re.M):
            raise ValueError(f"web GUI: {path} contains an import or export which is not supported by scripts/pack_webgui.py")
        self.code.append(f"// {path}\n(function () {{\n{text}\n}})();\n")

    def check_import(self, path, names, target):
        wanted = [name.strip() for name in names.strip("{}").split(",") if name.strip()]
        for name in wanted:
            if not re.fullmatch(r"[\w$]+", name):
                raise ValueError(f"web GUI: import of {name} in {path} is not supported by scripts/pack_webgui.py")
            if not names.startswith("{") and name != self.default_name(target):
                raise ValueError(f"web GUI: {path} has to use the name {self.default_name(target)} for the import of {target}")

    def script(self):
        names = sorted(self.exports)
        return ('"use strict";\n(function () {\n' + f"let {', '.join(names)};\n" +
                "".join(f"const $set_{name} = value => {{ {name} = value; }};\n" for name in names) + "".join(self.code) + "})();\n")


def data_url(path, data):
    return f"data:{CONTENT_TYPES[os.path.splitext(path)[1]].split(';')[0]};base64,{base64.b64encode(data).decode()}"


def inline_css(files, path):
    def image(match):
        name = os.path.normpath(os.path.join(os.path.dirname(path), match.group(1))).replace(os.sep, "/")
        return f"url({data_url(name, files[name])})"
    return re.sub(r"""url\(["']?((?!data:)[^)"']+)["']?\)""", image, files[path].decode("utf-8-sig"))


def create_page(files):
    """@return the web GUI as one html file: the device can only process a few connections at the same time"""
    page = files[START_PAGE].decode("utf-8-sig").replace("\r\n", "\n")
    bundle = Bundle(files)

    def script(match):
        attributes, content = match.groups()
        source = re.search(r'src="([^"]+)"', attributes)
        if 'type="module"' not in attributes:
            return "<script>" + (files[source.group(1)].decode("utf-8-sig") if source else content) + "</script>"
        bundle.add(source.group(1) if source else START_PAGE, None if source else content)
        return ""
    page = re.sub(r"<script([^>]*)>(.*?)</script>", script, page, flags=re.S)
    page = re.sub(r'<link rel="stylesheet" href="([^"]+)">', lambda match: f"<style>\n{inline_css(files, match.group(1))}\n</style>", page)
    page = re.sub(r'<link rel="shortcut icon"[^>]*>', '<link rel="icon" href="data:,">', page)

    images = {path: data_url(path, data) for path, data in files.items() if not path.endswith((".html", ".js", ".css", ".ico"))}
    code = f"window.EMBEDDED_IMAGES = {json.dumps(images)};\n" + bundle.script()
    if "</script" in code or page.count("</body>") != 1:
        raise ValueError("web GUI: can't embed the script")
    return page.replace("</body>", f'<script type="module">\n{code}</script>\n</body>').encode()


def git(*arguments):
    """@return output of a git command for the FabiWare repository, None if not available (e.g. source code from a zip file)"""
    try:
        return subprocess.run(["git", *arguments], cwd=PROJECT, check=True, capture_output=True, text=True, encoding="utf-8").stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def get_date():
    """@return date of the last change of the web GUI, today if there are changes which are not committed yet"""
    changes = git("status", "--porcelain", "--", "webgui")
    if changes is None:
        return ""
    return (time.strftime("%Y-%m-%d") if changes else git("log", "-1", "--format=%cs", "--", "webgui")) or ""


def set_version(text, version):
    if text.count(VERSION_PLACEHOLDER) != 1:
        raise ValueError(f"web GUI: {VERSION_PLACEHOLDER} not found")
    return text.replace(VERSION_PLACEHOLDER, f"C.GUI_VERSION = '{version}';")


def get_version(text):
    """@return (date, code) of a copy of the web GUI, code is "" if it has no version"""
    match = re.search(r"C\.GUI_VERSION = '(?:([\d-]+) )?([0-9a-f]{8})';", text)
    return (match.group(1) or "", match.group(2)) if match else ("", "")


def create_versioned_page():
    """@return web GUI as one html file, its version: date and a code which only depends on the content, so that all copies can be compared"""
    page = create_page(collect_files())
    version = f"{get_date()} {hashlib.sha256(page).hexdigest()[:8]}".strip()
    return set_version(page.decode(), version).encode(), version


def compress(page):
    return gzip.compress(page, 9, mtime=0)


def pack(out_dir):
    page, version = create_versioned_page()
    data = compress(page)
    text = "\n".join([
        "// created by scripts/pack_webgui.py, do not edit", "", f'#define WEBGUI_VERSION "{hashlib.sha256(page).hexdigest()[:10]}"', "",
        f"static const uint8_t webPage[] = {{{','.join(map(str, data))}}};    // gzip", ""])

    os.makedirs(out_dir, exist_ok=True)
    header = os.path.join(out_dir, HEADER_NAME)
    if os.path.isfile(header):
        with open(header, encoding="utf-8") as f:
            if f.read() == text:
                return     # not written again, so that it is not compiled again
    with open(header, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    print(f"web GUI: version {version}, {len(page) // 1024} KB, compressed {len(data) // 1024} KB")


try:
    Import("env")  # noqa: F821 (called by PlatformIO)
    PROJECT = env["PROJECT_DIR"]  # noqa: F821
    OUT_DIR = os.path.join(env.subst("$PROJECT_BUILD_DIR"), env["PIOENV"], "webgui")  # noqa: F821
except NameError:
    env = None
    PROJECT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    OUT_DIR = sys.argv[1] if __name__ == "__main__" else None     # otherwise used by scripts/webgui_copies.py

WEBGUI = os.path.join(PROJECT, "webgui")
if OUT_DIR:
    pack(OUT_DIR)
if env:
    env.Append(CPPPATH=[OUT_DIR])
