"""Fetch pinned upstream assets; every file stays under this project."""
from __future__ import annotations
import hashlib
import json
from pathlib import Path
import shutil
import sys
import urllib.request
import zipfile

ROOT = Path(__file__).resolve().parents[1]
SOURCES = {
    "microduck_rl": {
        "repository": "https://github.com/pollen-robotics/microduck_rl",
        "revision": "cb70b792312d559a4da09064d92009079671815f",
        "archive_sha256": "973d1220d323a83ef2d47741ee106a20222e08a86deec74641799a6849f1211c",
    },
    "bam": {
        "repository": "https://github.com/Rhoban/bam",
        "revision": "62bd8ce12154340be97e06f7f41a0ca8f116d967",
        "archive_sha256": "d5a6dd3cbda26e729b72245d6bd16bc390efa5973ce1e39dd77ac51c3d73b8ff",
    },
}
POLICY_REVISION = "1b56c39"
POLICIES = {
    "velstand.onnx": "1c659be55da94bc5753b707de5c6a3e7c49931e05ca3b6991615cef1a8ba9a45",
}


def sha256(path: Path) -> str:
    with path.open("rb") as source:
        return hashlib.file_digest(source, "sha256").hexdigest()


def download(url: str, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    partial = destination.with_suffix(destination.suffix + ".part")
    print(f"Downloading {url}", flush=True)
    request = urllib.request.Request(url, headers={"User-Agent": "Microduck-local-simulator/1.0"})
    try:
        with urllib.request.urlopen(request, timeout=30) as response, partial.open("wb") as output:
            shutil.copyfileobj(response, output)
        partial.replace(destination)
    finally:
        partial.unlink(missing_ok=True)


def extract_archive(archive: Path, destination: Path) -> None:
    destination.mkdir(parents=True, exist_ok=True)
    root = destination.resolve()
    with zipfile.ZipFile(archive) as bundle:
        for member in bundle.infolist():
            parts = Path(member.filename).parts[1:]
            if not parts:
                continue
            target = destination.joinpath(*parts)
            if not target.resolve().is_relative_to(root):
                raise ValueError(f"Unsafe archive entry: {member.filename}")
            if member.is_dir():
                target.mkdir(parents=True, exist_ok=True)
            else:
                target.parent.mkdir(parents=True, exist_ok=True)
                with bundle.open(member) as source, target.open("wb") as output:
                    shutil.copyfileobj(source, output)


def main() -> None:
    for name, source in SOURCES.items():
        archive = ROOT / ".cache" / f"{name}-{source['revision']}.zip"
        repo = source["repository"].removeprefix("https://github.com/")
        if not archive.exists():
            download(f"https://codeload.github.com/{repo}/zip/{source['revision']}", archive)
        if sha256(archive) != source["archive_sha256"]:
            raise ValueError(f"Archive hash mismatch: {archive}")
        destination = ROOT / "vendor" / name
        marker = destination / ".source-revision"
        if not marker.exists() or marker.read_text().strip() != source["revision"]:
            extract_archive(archive, destination)
            marker.write_text(source["revision"], encoding="utf-8")
        print(f"Ready: {name} @ {source['revision']}", flush=True)

    inference = ROOT / "vendor/microduck_rl/scripts/infer_policy.py"
    text = inference.read_text(encoding="utf-8")
    for name in ("termios", "tty"):
        text = text.replace(f"\nimport {name}\n", f'\nif os.name != "nt":\n    import {name}\n')
    inference.write_text(text, encoding="utf-8")
    SOURCES["microduck_rl"]["local_patch"] = (
        "Guard termios and tty imports on Windows; duck_viewer supplies native window input."
    )
    SOURCES["microduck_rl"]["patched_infer_sha256"] = sha256(inference)

    artifacts = {}
    for name, expected_hash in POLICIES.items():
        target = ROOT / "policies" / name
        official = f"https://huggingface.co/pollen-robotics/microduck-policies/resolve/{POLICY_REVISION}/{name}"
        mirror = official.replace("huggingface.co", "hf-mirror.com")
        downloaded_from = "existing file (hash verified)"
        if not target.exists() or sha256(target) != expected_hash:
            errors = []
            for url in (official, mirror):
                try:
                    download(url, target)
                    if sha256(target) != expected_hash:
                        raise ValueError("Downloaded policy SHA256 mismatch")
                    downloaded_from = url
                    break
                except Exception as error:
                    errors.append(f"{url}: {error}")
            else:
                raise RuntimeError("Policy download failed:\n" + "\n".join(errors))
        artifacts[name] = {"sha256": expected_hash, "official_url": official,
                           "mirror_url": mirror, "downloaded_from": downloaded_from}
        print(f"Ready: {name}", flush=True)
    SOURCES["policies"] = {
        "repository": "https://huggingface.co/pollen-robotics/microduck-policies",
        "revision": POLICY_REVISION, "files": artifacts,
    }
    (ROOT / "sources.json").write_text(json.dumps(SOURCES, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(f"Setup failed: {error}", file=sys.stderr)
        sys.exit(1)
