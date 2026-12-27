"""Check publication integrity; no serial access or FPGA tools are run."""
from pathlib import Path
from urllib.parse import unquote
import ast
import hashlib
import json
import re

ROOT = Path(__file__).resolve().parents[1]
manifest = json.loads((ROOT / "docs/publication-manifest.json").read_text(encoding="utf-8"))
errors = []
for item in manifest["copied_files"]:
    path = (ROOT / item["path"]).resolve()
    if not path.is_relative_to(ROOT) or not path.is_file():
        errors.append(f"Missing or invalid copied file: {item['path']}")
        continue
    data = path.read_bytes()
    if len(data) != item["bytes"] or hashlib.sha256(data).hexdigest() != item["sha256"]:
        errors.append(f"Copied file changed: {item['path']}")
for path in ROOT.rglob("*.json"):
    if ".git" not in path.parts:
        json.loads(path.read_text(encoding="utf-8"))
for path in ROOT.rglob("*.py"):
    if ".git" not in path.parts:
        ast.parse(path.read_text(encoding="utf-8-sig"), filename=str(path))
for path in ROOT.rglob("*.md"):
    if ".git" in path.parts:
        continue
    for link in re.findall(r"\]\(([^\s)]+)(?:\s+[^)]*)?\)", path.read_text(encoding="utf-8")):
        if link.startswith(("http://", "https://", "mailto:", "#")):
            continue
        target = unquote(link.split("#", 1)[0])
        if target and not (path.parent / target).exists():
            errors.append(f"Broken link in {path.relative_to(ROOT)}: {link}")
if errors:
    raise SystemExit("\n".join(errors))
print(f"PASS: {len(manifest['copied_files'])} copied files match SHA-256; local links, JSON and Python syntax checked.")
print("No simulation, synthesis, hardware access or physical timing validation was performed.")
