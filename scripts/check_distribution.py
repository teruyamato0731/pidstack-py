"""Verify exact release artifact coverage and required package files."""

import argparse
from email.parser import BytesParser
from hashlib import sha256
from pathlib import Path
import re
import tarfile
import tomllib
import zipfile


def check(directory: Path) -> None:
    project = tomllib.loads(Path("pyproject.toml").read_text())["project"]
    name, version = project["name"], project["version"]
    prefix = f"{name}-{version}"
    wheels = sorted(directory.glob("*.whl"))
    expected_platforms = {
        "manylinux_2_28_x86_64", "manylinux_2_28_aarch64",
        "macosx_12_0_x86_64", "macosx_12_0_arm64", "win_amd64",
    }
    platforms = set()
    root = f"{prefix}.dist-info/"
    license_files = set(project["license-files"])
    required = {
        "pidstack/__init__.py", "pidstack/_native.pyi", "pidstack/py.typed",
        root + "METADATA", root + "WHEEL",
    } | {root + "licenses/" + name for name in license_files}
    if len(wheels) != len(expected_platforms):
        raise ValueError(f"expected {len(expected_platforms)} wheels, got {len(wheels)}")
    for path in wheels:
        match = re.fullmatch(re.escape(prefix) + r"-cp310-abi3-(.+)\.whl", path.name)
        if match is None:
            raise ValueError(f"unexpected wheel filename: {path.name}")
        platform = match[1]
        if platform not in expected_platforms or platform in platforms:
            raise ValueError(f"unexpected or duplicate platform: {platform}")
        platforms.add(platform)
        with zipfile.ZipFile(path) as archive:
            names = set(archive.namelist())
            if missing := required - names:
                raise ValueError(f"{path.name} missing {missing}")
            native_files = {
                candidate for candidate in names
                if re.search(r"\.(?:so(?:\..*)?|dylib|dll|pyd)$", candidate, re.IGNORECASE)
            }
            if (len(native_files) != 1 or
                    not next(iter(native_files)).startswith("pidstack/_native.")):
                raise ValueError(f"unexpected bundled native libraries: {path.name}: {native_files}")
            if archive.testzip() is not None:
                raise ValueError(f"corrupt wheel {path.name}")
            metadata = BytesParser().parsebytes(archive.read(root + "METADATA"))
            tags = BytesParser().parsebytes(archive.read(root + "WHEEL")).get_all("Tag")
            if metadata["Name"] != name or metadata["Version"] != version:
                raise ValueError(f"version/name mismatch: {path.name}")
            if metadata["Requires-Python"] != project["requires-python"]:
                raise ValueError(f"unexpected Python requirement: {path.name}")
            if metadata.get_all("Requires-Dist"):
                raise ValueError(f"unexpected runtime dependency: {path.name}")
            if tags != [f"cp310-abi3-{platform}"]:
                raise ValueError(f"unexpected wheel tags: {tags}")
            if set(metadata.get_all("License-File") or []) != license_files:
                raise ValueError(f"license metadata mismatch: {path.name}")
            for license_file in license_files:
                expected = Path(license_file).read_bytes().replace(b"\r\n", b"\n")
                actual = archive.read(root + "licenses/" + license_file).replace(b"\r\n", b"\n")
                if actual != expected:
                    raise ValueError(f"license mismatch: {path.name}: {license_file}")
    if platforms != expected_platforms:
        raise ValueError(f"platforms differ: {platforms}")
    sdists = sorted(directory.glob("*.tar.gz"))
    if len(sdists) != 1 or sdists[0].name != f"{prefix}.tar.gz":
        raise ValueError("source distribution missing or unexpected")
    with tarfile.open(sdists[0], "r:gz") as archive:
        names = set(archive.getnames())
        info = archive.extractfile(f"{prefix}/PKG-INFO")
        if info is None:
            raise ValueError("missing source distribution metadata")
        metadata = BytesParser().parsebytes(info.read())
        if set(metadata.get_all("License-File") or []) != license_files:
            raise ValueError("source distribution license metadata mismatch")
        for source in {
            "Cargo.toml", "Cargo.lock", "pyproject.toml", "README.md", "LICENSE",
            "src/lib.rs", "src/profile.rs", "src/slew.rs", "src/feedforward.rs", "src/terms.rs",
            "python/pidstack/__init__.py", "python/pidstack/_native.pyi",
            "python/pidstack/py.typed",
        } | license_files:
            member = f"{prefix}/{source}"
            if member not in names:
                raise ValueError(f"source distribution missing {source}")
            if source == "Cargo.lock" or source in license_files:
                fp = archive.extractfile(member)
                if fp is None or fp.read() != Path(source).read_bytes():
                    raise ValueError(f"source distribution differs: {source}")
    files = sorted(wheels + sdists)
    lines = [f"{sha256(path.read_bytes()).hexdigest()}  {path.name}" for path in files]
    (directory / "SHA256SUMS").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    check(parser.parse_args().directory)
