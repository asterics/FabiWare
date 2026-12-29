#!/usr/bin/env python3
"""
Compares the copies of the web GUI in other repositories with the source (folder webgui of this repository), and updates them on request.

usage: webgui_copies.py                    shows which copies are up to date (exit code 1 if at least one is not)
       webgui_copies.py update esp32       updates the web GUI in the firmware of the FLipMouse's Bluetooth module (ESP32)
       webgui_copies.py update website     updates the files in the repository of the public website

options: --esp32 <folder>, --website <folder>: location of these repositories, by default they are searched next to this one

Only files on this computer are changed: nothing is committed, pushed or published, and no files are deleted. API keys (secrets.txt) are never
copied. The web GUI of the FABI needs no update, it is packed whenever the firmware is built.
See "Changing and publishing the web GUI" in doc/architecture.md
"""
import argparse
import glob
import gzip
import os
import subprocess
import sys

sys.dont_write_bytecode = True
import pack_webgui as gui  # noqa: E402

PROJECT = os.path.abspath(gui.PROJECT)
PACKED_PAGE = os.path.join("main", "webgui.html.gz")
VERSION_FILE = "webgui/js_new/constantsGeneric.js"
PUBLIC_BRANCH = "origin/main"


def git(folder, *arguments):
    """@return output, None if the command failed"""
    result = subprocess.run(["git", "-C", folder, *arguments], capture_output=True)
    return result.stdout.decode("utf-8", "replace") if result.returncode == 0 else None


def find_repository(patterns, wanted):
    """@return all folders next to this repository which contain the wanted file"""
    found = [folder for pattern in patterns for folder in sorted(glob.glob(os.path.join(PROJECT, "..", pattern)))]
    return [os.path.abspath(folder) for folder in found if os.path.isfile(os.path.join(folder, wanted))]


def choose(folder, patterns, wanted, name, option):
    """@return folder of a repository, None if there is none"""
    if folder:
        if not os.path.isfile(os.path.join(folder, wanted)):
            sys.exit(f"error: {folder} is not the repository of the {name}, {wanted} not found")
        return os.path.abspath(folder)
    found = find_repository(patterns, wanted)
    if len(found) > 1:
        sys.exit(f"error: several folders found for the {name}, please choose one with {option}:\n  " + "\n  ".join(found))
    return found[0] if found else None


def read(path):
    with open(path, "rb") as f:
        return f.read()


def normalise(path, data):
    """Line endings can differ, depending on the settings of git"""
    return data.replace(b"\r\n", b"\n") if b"\0" not in data else data


def describe(version):
    return " ".join(filter(None, version)) if version[1] else "without version code (older copy)"


#
#  Packed page in the firmware of the ESP32
#

def check_esp32(folder, source_version):
    try:
        version = gui.get_version(gzip.decompress(read(os.path.join(folder, PACKED_PAGE))).decode())
    except (OSError, EOFError, UnicodeDecodeError):
        version = ("", "")
    current = version[1] == source_version[1]
    print(f"ESP32 firmware (FLipMouse): {'up to date' if current else 'OUTDATED'}, {describe(version)}\n    {folder}")
    if not current:
        print("    update: python3 scripts/webgui_copies.py update esp32")
    return current


def update_esp32(folder, page):
    with open(os.path.join(folder, PACKED_PAGE), "wb") as f:
        f.write(gui.compress(page))
    print("Updated. Next steps: build the ESP32 firmware (idf.py build), test it on a FLipMouse, commit main/webgui.html.gz.\n")


#
#  Files of the website
#

def source_files(version):
    """@return {path: content} of all files of the web GUI, except those which are ignored by git, e.g. secrets.txt"""
    names = git(PROJECT, "ls-files", "-co", "--exclude-standard", "-z", "--", "webgui")
    if names is None:
        sys.exit("error: git is necessary for comparing the website")
    files = {}
    for name in sorted(set(filter(None, names.split("\0")))):
        path = os.path.join(PROJECT, name)
        if not os.path.isfile(path):
            continue                                   # deleted, but not committed yet
        if os.path.basename(name) == "secrets.txt":
            sys.exit(f"error: {name} is not ignored by git, it must never be published")
        files[name] = normalise(name, read(path))
    files[VERSION_FILE] = gui.set_version(files[VERSION_FILE].decode(), version).encode()
    return files


def changed_files(folder, files):
    """@return names of files which are missing or different. The date of the version is ignored."""
    def content(name, data):
        data = normalise(name, data)
        if name == VERSION_FILE:
            version = " ".join(filter(None, gui.get_version(data.decode("utf-8", "replace"))))
            data = data.replace(f"'{version}'".encode(), f"'{version[-8:]}'".encode()) if version else data
        return data
    changed = []
    for name, data in files.items():
        path = os.path.join(folder, name)
        if not os.path.isfile(path) or content(name, read(path)) != content(name, data):
            changed.append(name)
    return changed


def version_of(text):
    return gui.get_version(text or "")


def check_website(folder, files, source_version):
    changed = changed_files(folder, files)
    branch = (git(folder, "branch", "--show-current") or "").strip() or "unknown"
    path = os.path.join(folder, VERSION_FILE)
    version = version_of(read(path).decode("utf-8", "replace") if os.path.isfile(path) else "")
    print(f"Website (files in branch {branch}): " + (f"OUTDATED, {len(changed)} files are missing or different" if changed else "up to date") + f", {describe(version)}\n    {folder}")
    if changed:
        print("    update: python3 scripts/webgui_copies.py update website")
    public = version_of(git(folder, "show", f"{PUBLIC_BRANCH}:{VERSION_FILE}"))
    print(f"    published ({PUBLIC_BRANCH}, when it was fetched last time): {describe(public)}{', same as the source' if public[1] == source_version[1] else ''}")

    names = (git(folder, "ls-files", "-z", "--", "webgui") or "").split("\0")
    extra = [name for name in names if name and name not in files]
    if extra:
        groups = sorted({"/".join(name.split("/")[:2]) + ("/..." if name.count("/") > 1 else "") for name in extra})
        print(f"    {len(extra)} additional files of the website are not part of the source: {', '.join(groups)}")
    existing = {name.lower(): name for name in extra}
    for name in files:
        if name.lower() in existing:
            print(f"    warning: {existing[name.lower()]} and {name} only differ in upper and lower case, this fails on Windows")
    return not changed


def update_website(folder, files):
    changes = git(folder, "status", "--porcelain", "--", "webgui")
    if changes is None or changes.strip():
        sys.exit(f"error: {folder} contains changes of the web GUI which are not committed yet, nothing was changed")
    changed = changed_files(folder, files)
    for name in changed:
        path = os.path.join(folder, name)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "wb") as f:
            f.write(files[name])
    print(f"{len(changed)} files updated. Next steps: check them (git diff), commit. Publishing: only after the release of the firmware, by pushing the branch main.\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter, usage=argparse.SUPPRESS, add_help=False)
    parser.add_argument("-h", "--help", action="help", help=argparse.SUPPRESS)
    parser.add_argument("command", nargs="?", choices=["update"], help=argparse.SUPPRESS)
    parser.add_argument("copy", nargs="?", choices=["esp32", "website"], help=argparse.SUPPRESS)
    parser.add_argument("--esp32", help=argparse.SUPPRESS)
    parser.add_argument("--website", help=argparse.SUPPRESS)
    options = parser.parse_args()
    if options.command and not options.copy:
        sys.exit("error: please choose a copy: update esp32, or update website")

    page, version = gui.create_versioned_page()
    source_version = gui.get_version(page.decode())
    uncommitted = bool(gui.git("status", "--porcelain", "--", "webgui"))
    print(f"Source: {version}{' (contains changes which are not committed yet)' if uncommitted else ''}\n    {os.path.join(PROJECT, 'webgui')}\n")

    # (a website without index.html is not a copy of the web GUI)
    esp32 = choose(options.esp32, ["esp32_mouse_keyboard*", "esp32_mouse_keyboard*.worktrees/*"], PACKED_PAGE, "ESP32 firmware", "--esp32")
    website = choose(options.website, ["Addon-Bluetooth-WebGUI"], "webgui/index.html", "website", "--website")
    files = source_files(version) if website else None
    if options.copy and not {"esp32": esp32, "website": website}[options.copy]:
        sys.exit(f"error: repository not found, please use --{options.copy} <folder>")
    if options.copy == "esp32":
        update_esp32(esp32, page)
    if options.copy == "website":
        update_website(website, files)

    current = True
    if esp32:
        current = check_esp32(esp32, source_version) and current
    else:
        print("ESP32 firmware (FLipMouse): repository not found, please use --esp32 <folder>")
    print()
    if website:
        current = check_website(website, files, source_version) and current
    else:
        print("Website: repository not found, please use --website <folder>")
    return 0 if current else 1


if __name__ == "__main__":
    sys.exit(main())
