"""Download and verify the RoboCasa365 assets used by the local simulator."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import fcntl
import hashlib
from pathlib import Path
import subprocess
import time
from zipfile import ZipFile


CACHE = Path(__file__).resolve().parents[1] / ".cache/openrua"
ASSETS = CACHE / "src/robocasa-921c9a5736a8d0ea5589657898aadcfa55a6a195/robocasa/models/assets"
DOWNLOADS = CACHE / "assets"
OFFICIAL = "robocasa/robocasa-assets/resolve/1b92c3d02ca4354984fec961357db0bff7b32166"

# SHA-256 values from the pinned Hugging Face dataset revisions.
ARCHIVES = (
    (OFFICIAL, "textures.zip", "ba3a4dcef96e199cbd601c7cdb7eb46077fb6672611b7ac74c25a191bf0be392", ""),
    (OFFICIAL, "generative_textures.zip", "bc05095af306222d9a799a9b0b5b16662aa546998622ee8fd3072566ea4c31ec", ""),
    ("IIFAN/robocasa365-lightwheel-fixtures/resolve/0cf51d45ab07fce13c4733ee1fe20bb01399768c",
     "fixtures_lightwheel.zip", "62c1c87776edda9b7c42dda7b00781a1e5a7f90acc3e49d06c39c9545cbd6c3e", ""),
    ("IIFAN/robocasa365-lightwheel-objects/resolve/3f7f7aee8ef4367dfdc85a86778467cf8527f8fb",
     "objects_lightwheel.zip", "a1db739b0e80fc4d56d4be27d89dba3aa60000e9648c5607874700e0f14b7955", "objects"),
    (OFFICIAL, "objaverse.zip", "66a7eebef3bac855301964d35d905fc2cb44d691f007f97af08d96e83db5cc08", "objects"),
    (OFFICIAL, "aigen_objs.zip", "1f88792322ccce79f775e88482626c324c6e07d002adf23320a124b72764dd19", "objects"),
)


def fetch(entry: tuple[str, str, str, str]) -> None:
    with (DOWNLOADS / f".{entry[1]}.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        fetch_locked(entry)


def fetch_locked(entry: tuple[str, str, str, str]) -> None:
    repo, name, expected, subdir = entry
    archive = DOWNLOADS / name
    partial = archive.with_suffix(".zip.part")
    marker = ASSETS / f".{name}.sha256"
    if marker.is_file() and marker.read_text().strip() == expected:
        return
    if not archive.is_file():
        print(f"Downloading {name}", flush=True)
        for attempt in range(4):
            url = f"https://huggingface.co/datasets/{repo}/{name}?download=true&request={time.time_ns()}"
            result = subprocess.run([
                "curl", "--fail", "--silent", "--show-error", "--location",
                "--connect-timeout", "20", "--speed-time", "60", "--speed-limit", "1024",
                "--continue-at", "-", "--output", str(partial), url,
            ])
            if result.returncode == 0:
                break
            if attempt == 3:
                result.check_returncode()
            print(f"Retrying {name} from the partial download", flush=True)
            time.sleep(2)
        partial.rename(archive)

    digest = hashlib.sha256()
    with archive.open("rb") as stream:
        while chunk := stream.read(8 * 1024 * 1024):
            digest.update(chunk)
    if digest.hexdigest() != expected:
        archive.rename(archive.with_suffix(".zip.invalid"))
        raise RuntimeError(f"checksum mismatch for {name}")

    print(f"Extracting {name}", flush=True)
    with ZipFile(archive) as files:
        files.extractall(ASSETS / subdir)
    marker.write_text(expected + "\n")
    print(f"Ready {name}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", action="append", choices=[entry[1] for entry in ARCHIVES],
                        help="download a selected archive, repeatable")
    args = parser.parse_args()
    selected = [entry for entry in ARCHIVES if not args.archive or entry[1] in args.archive]
    if not ASSETS.is_dir():
        raise SystemExit("RoboCasa365 source must be installed before downloading assets")
    DOWNLOADS.mkdir(parents=True, exist_ok=True)
    with ThreadPoolExecutor(max_workers=len(selected)) as pool:
        list(pool.map(fetch, selected))
