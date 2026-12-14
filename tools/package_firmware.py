"""Collect the actual ESP-IDF flash set for one project, including OTA metadata."""
import argparse
import hashlib
import json
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile


def package(build: Path, output: Path) -> None:
    build = build.resolve()
    flash = json.loads((build / "flasher_args.json").read_text(encoding="utf-8"))
    images = sorted((int(offset, 0), name) for offset, name in flash["flash_files"].items())
    if not images:
        raise ValueError("Empty flash set")
    size = flash["flash_settings"]["flash_size"]
    limit = int(size[:-2]) * 1024 * 1024 if size.endswith("MB") else None
    files = ["flash_args", "flasher_args.json"]
    end = 0
    for offset, name in images:
        source = (build / name).resolve()
        if not source.is_relative_to(build) or Path(name).is_absolute():
            raise ValueError(f"Unexpected image path {name}")
        length = source.stat().st_size
        if not length or offset < end:
            raise ValueError(f"Empty or overlapping image {name}")
        end = offset + length
        if limit and end > limit:
            raise ValueError(f"Image {name} exceeds {size}")
        files.append(name)
    checksums = []
    output.parent.mkdir(parents=True, exist_ok=True)
    with ZipFile(output, "w", compression=ZIP_DEFLATED) as archive:
        for name in files:
            data = (build / name).read_bytes()
            archive.writestr(name, data)
            checksums.append(f"{hashlib.sha256(data).hexdigest()}  {name}")
        lock = build.parent / "dependencies.lock"
        if lock.exists():
            archive.write(lock, "dependencies.lock")
        archive.writestr("SHA256SUMS", "\n".join(checksums) + "\n")
    print(f"{output} contains {len(images)} flash images")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    package(args.build, args.output)
