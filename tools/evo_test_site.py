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
NAMES = {"EVOX1E": "EVO X1E", "EVOX1P": "EVO X1P", "EVOX1EV2": "EvoX1EV2"}


# Runs evo.firmware on the board over USB, through the raw REPL. Braces are not
# escaped: this is inserted into the page as it is.
MOTOR_CONTROLLER = """
    <section id="rp">
      <h2>EvoX1EV2 motor controller</h2>
      <p>The EvoX1EV2 has a second chip that drives the motors, with its own firmware. Flash the
      board first, close any other program using its port, then check.</p>
      <p><button id="rp-check">Check version</button>
      <label><input type="checkbox" id="rp-lifted"> The wheels are off the ground</label>
      <button id="rp-update" disabled>Update</button></p>
      <p id="rp-status" role="status"></p>
    </section>
    <script>
    (() => {
      const status = document.getElementById("rp-status");
      const check = document.getElementById("rp-check");
      const update = document.getElementById("rp-update");
      const lifted = document.getElementById("rp-lifted");
      let available = false, busy = false, port = null;
      const refresh = () => {
        check.disabled = busy;
        update.disabled = busy || !available || !lifted.checked;
      };
      lifted.onchange = refresh;
      if (!navigator.serial) {
        status.textContent = "Use Chrome or Edge on a computer.";
        check.disabled = true;
        return;
      }
      const show = (data) => {
        if (data.event === "progress") {
          status.textContent = data.stage === "write"
            ? "Sending: " + data.percent + "%. Keep the power on." : "Restarting. Keep the power on.";
          return;
        }
        if (data.event === "status") {
          available = data.update_available;
          status.textContent = data.error ? data.message
            : "Installed " + data.installed + ", this build has " + data.bundled + ". "
              + (data.update_required ? "Update needed." : available ? "Update available." : "No update needed.");
        } else {
          available = false;
          status.textContent = !data.ok ? data.message
            : data.updated ? "Updated to " + data.installed + "." : "Already up to date.";
        }
      };
      async function run(call) {
        port = port || await navigator.serial.requestPort();
        await port.open({ baudRate: 115200 });
        const writer = port.writable.getWriter(), reader = port.readable.getReader();
        const send = (text) => writer.write(new TextEncoder().encode(text));
        const decoder = new TextDecoder();
        let buffer = "", timer = 0, answered = false;
        const until = async (mark, ms) => {
          while (!buffer.includes(mark)) {
            clearTimeout(timer);
            timer = setTimeout(() => reader.cancel(), ms);
            const { value, done } = await reader.read();
            if (done) throw new Error("The board did not answer.");
            buffer += decoder.decode(value, { stream: true });
          }
          const at = buffer.indexOf(mark), head = buffer.slice(0, at);
          buffer = buffer.slice(at + mark.length);
          return head;
        };
        try {
          await send("\\r\\x03\\x03");
          await new Promise((done) => setTimeout(done, 300));
          await send("\\r\\x01");
          await until("raw REPL; CTRL-B to exit\\r\\n>", 3000);
          await send("from evo import firmware\\n" + call + "\\n\\x04");
          await until("OK", 3000);
          // The raw REPL sends the output, Ctrl-D, any error, Ctrl-D and ">".
          let output = "";
          const take = (line) => {
            output += line + "\\n";
            if (!line.startsWith("EVOFW ")) return;
            const data = JSON.parse(line.slice(6));
            show(data);
            answered = answered || data.event !== "progress";
          };
          for (;;) {
            const newline = buffer.indexOf("\\n"), end = buffer.indexOf("\\x04>");
            if (newline >= 0 && (end < 0 || newline < end)) {
              take(await until("\\n", 0));
              continue;
            }
            if (end >= 0) {
              (await until("\\x04>", 0)).split("\\x04").forEach(take);
              break;
            }
            clearTimeout(timer);
            timer = setTimeout(() => reader.cancel(), 30000);
            const { value, done } = await reader.read();
            if (done) throw new Error("The board stopped answering.");
            buffer += decoder.decode(value, { stream: true });
          }
          await send("\\x02");
          if (!answered) {
            throw new Error(output.includes("ImportError")
              ? "This firmware on the board cannot check it. Flash this build first." : "The check failed.");
          }
        } finally {
          clearTimeout(timer);
          reader.releaseLock();
          writer.releaseLock();
          await port.close();
        }
      }
      async function start(call, message) {
        busy = true;
        refresh();
        status.textContent = message;
        try {
          await run(call);
        } catch (error) {
          available = false;
          port = null;
          status.textContent = error.message;
        }
        busy = false;
        refresh();
      }
      check.onclick = () => start('firmware.tool("check")', "Checking...");
      update.onclick = () => start('firmware.tool("update", wheels_off_ground=True)', "Starting the update...");
    })();
    </script>"""


def describe(path, offset):
    data = path.read_bytes()
    return {
        "file": path.name,
        "offset": offset,
        "size": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
    }


def build(artifacts, output, commit, built, version=None):
    version = version or commit[:7]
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
            "version": version,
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
        "version": version,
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
    if "EVOX1EV2" in boards:
        sections += MOTOR_CONTROLLER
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
""".format(
            version="%s (%s)" % (version, commit[:7]) if version != commit[:7] else version,
            built=built,
            sections=sections,
        )
    )


if __name__ == "__main__":
    build(Path(sys.argv[1]), Path(sys.argv[2]), *sys.argv[3:6])
