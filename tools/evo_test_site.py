#!/usr/bin/env python3
"""Builds the download and flashing page for EVO test firmware.

Usage: evo_test_site.py ARTIFACTS OUTPUT COMMIT BUILT

ARTIFACTS has one folder per board, named test-firmware-<BOARD>, with
bootloader.bin, partition-table.bin, micropython.bin, firmware.bin (all three
merged) and flasher_args.json from the ESP-IDF build.
"""

import hashlib
import json
import shutil
import sys
from pathlib import Path

PARTS = (("bootloader.bin", 0x0), ("partition-table.bin", 0x8000), ("micropython.bin", 0x10000))
NAMES = {"EVOX1E": "EVO X1E", "EVOX1P": "EVO X1P", "EVOX1EV2": "EvolutionX1E V4.0"}


def describe(path, offset):
    data = path.read_bytes()
    return {
        "file": path.name,
        "offset": offset,
        "size": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
    }


def build(artifacts, output, commit, built):
    latest = output / "latest"
    boards = {}
    for source in sorted(artifacts.glob("test-firmware-*")):
        board = source.name[len("test-firmware-") :]
        target = latest / board
        target.mkdir(parents=True)
        for name in [name for name, _ in PARTS] + ["firmware.bin"]:
            shutil.copy(source / name, target / name)
        args = json.loads((source / "flasher_args.json").read_text())
        boards[board] = {
            "name": NAMES.get(board, board),
            "chip": "esp32s3",
            "flash": args["flash_settings"],
            "merged": describe(target / "firmware.bin", 0),
            "parts": [describe(target / name, offset) for name, offset in PARTS],
        }
        # For ESP Web Tools. Flashing the parts keeps saved settings and programs.
        web = {
            "name": "EVO MicroPython TEST " + boards[board]["name"],
            "version": commit[:7],
            "new_install_prompt_erase": True,
            "builds": [
                {
                    "chipFamily": "ESP32-S3",
                    "parts": [{"path": name, "offset": offset} for name, offset in PARTS],
                }
            ],
        }
        (target / "web-manifest.json").write_text(json.dumps(web, indent=2))
    if not boards:
        raise SystemExit("no test-firmware-* folders found")

    manifest = {
        "schema_version": 1,
        "channel": "test",
        "version": commit[:7],
        "commit": commit,
        "built": built,
        "boards": boards,
    }
    (latest / "manifest.json").write_text(json.dumps(manifest, indent=2))

    sections = "".join(
        """
    <section>
      <h2>{name}</h2>
      <esp-web-install-button manifest="latest/{board}/web-manifest.json">
        <button slot="activate">Flash {name}</button>
        <span slot="unsupported">Use Chrome or Edge on a computer to flash from this page.</span>
      </esp-web-install-button>
      <p>Files: <a href="latest/{board}/firmware.bin" download>firmware.bin</a> (write at 0x0),
      or <a href="latest/{board}/bootloader.bin" download>bootloader.bin</a> at 0x0,
      <a href="latest/{board}/partition-table.bin" download>partition-table.bin</a> at 0x8000 and
      <a href="latest/{board}/micropython.bin" download>micropython.bin</a> at 0x10000.</p>
    </section>""".format(board=board, name=info["name"])
        for board, info in boards.items()
    )
    (output / "index.html").write_text(
        """<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>EVO test firmware</title>
  <script type="module" src="https://unpkg.com/esp-web-tools@10/dist/web/install-button.js?module"></script>
  <style>
    body {{ font-family: system-ui, sans-serif; max-width: 40rem; margin: 0 auto; padding: 1rem; }}
    .warning {{ border: 2px solid #c60; border-radius: 6px; padding: 0 1rem; }}
  </style>
</head>
<body>
  <h1>EVO test firmware</h1>
  <div class="warning">
    <p><strong>This is a test build, not a release.</strong> Build {version}, {built}.</p>
    <p>Lift the wheels off the table before the first start: a program saved on the board runs
    again, and movement functions have changed.</p>
  </div>
  <p>Connect the board by USB, press Flash and pick its port. Leave "Erase device" unticked to
  keep saved programs and settings.</p>{sections}
  <p><a href="latest/manifest.json">manifest.json</a></p>
</body>
</html>
""".format(version=commit[:7], built=built, sections=sections)
    )


if __name__ == "__main__":
    build(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3], sys.argv[4])
