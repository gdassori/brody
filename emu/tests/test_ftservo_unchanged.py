"""The maker's library under third_party/ is used unchanged: the hashes of SHA256SUMS say what that means."""
import hashlib
import pathlib

ROOT = pathlib.Path(__file__).resolve().parents[2] / "third_party" / "FTServo_Python"


def test_vendored_files_are_the_listed_ones_and_unedited():
    # README.md is ours, not copied; every other file must be listed and unedited
    listed = {}
    for line in (ROOT / "SHA256SUMS").read_text().splitlines():
        digest, name = line.split(maxsplit=1)
        listed[name.strip()] = digest
    found = {
        str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
        for p in ROOT.rglob("*")
        if p.is_file() and p.name not in ("SHA256SUMS", "README.md") and "__pycache__" not in p.parts
    }
    assert sorted(found) == sorted(listed), "files added or removed under third_party/FTServo_Python"
    edited = [n for n in found if found[n] != listed[n]]
    assert not edited, "edited: %s" % edited
