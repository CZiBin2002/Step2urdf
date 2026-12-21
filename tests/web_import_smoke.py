"""Run with Playwright Chromium against a disposable Web instance after npm run build.

    python tests/web_import_smoke.py --url http://127.0.0.1:18765
"""
import argparse
import json
import os
import socket
import subprocess
import tempfile
import time
import urllib.request
from pathlib import Path

from playwright.sync_api import sync_playwright, expect


def check(url, cli=None):
    with sync_playwright() as pw:
        browser = pw.chromium.launch(executable_path=os.getenv("CHROMIUM_EXECUTABLE"),
                                     args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1320, "height": 800})
        errors = []
        page.on("pageerror", lambda error: errors.append(str(error)))
        page.add_init_script("""
            window.dialogs = [];
            const show = HTMLDialogElement.prototype.showModal;
            HTMLDialogElement.prototype.showModal = function() {
                window.dialogs.push(this.id);
                return show.call(this);
            };
        """)
        page.goto(url)
        expect(page.locator("#startProject")).to_be_visible()
        assert not page.request.get(url + "/api/projects").json(), "Use a fresh test cache"
        page.evaluate("""() => {
            window.dropRobot = (target, name) => {
                const dt = new DataTransfer();
                const robot = '<robot name="' + name + '"><link name="base"><visual><geometry>' +
                              '<box size="1 1 1"/></geometry></visual></link></robot>';
                dt.items.add(new File([robot], name + '.urdf', {type: 'application/xml'}));
                document.querySelector(target).dispatchEvent(new DragEvent('drop', {
                    dataTransfer: dt, bubbles: true, cancelable: true
                }));
            };
        }""")
        for selector, name in [("#startProject", "First"), ("#canvasHost", "Second")]:
            page.evaluate("([target, name]) => window.dropRobot(target, name)", [selector, name])
            expect(page.locator("#projectName")).to_have_text(name, timeout=20000)
            expect(page.locator("#busy")).to_be_hidden()
            assert page.evaluate("window.dialogs.splice(0)") == ["busy"]
        page.reload()
        expect(page.locator("#startProject")).to_be_visible()
        expect(page.locator("#projectName")).to_have_text("未打开工程")
        page.locator("#startImport").click()
        expect(page.locator("#dialog")).to_be_visible()
        page.locator('[data-demo="arm"]').click()
        expect(page.locator("#projectName")).to_have_text("Atlas_R6")
        if cli:
            def run(*args):
                result = subprocess.check_output([cli, "--url", url, *args, "--json"])
                return json.loads(result)

            assert run("project", "current")["name"] == "Atlas_R6"
            run("project", "set", "--name", "FromTerminal")
            expect(page.locator("#projectName")).to_have_text("FromTerminal")
            page.locator("#undo").click()
            expect(page.locator("#projectName")).to_have_text("Atlas_R6")
            assert run("project", "current")["name"] == "Atlas_R6"
            print("PASS: GUI to CLI, CLI to GUI, undo")
        assert not errors, errors
        browser.close()
        print("PASS: empty start, direct drop, second drop, no model picker, reload, manual demo")


def check_bundle(root):
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = str(sock.getsockname()[1])
    url = "http://127.0.0.1:" + port
    with tempfile.TemporaryDirectory() as tmp:
        process = subprocess.Popen(
            [root / "engine/runtime/python.exe", "-B", "-X", "utf8", "-m", "uvicorn",
             "workbench.server:app", "--port", port],
            cwd=root / "engine",
            env=dict(os.environ, STEP2URDF_PROJECTS=tmp),
        )
        try:
            for _ in range(90):
                if process.poll() is not None:
                    raise RuntimeError("Cannot start packaged engine")
                try:
                    with urllib.request.urlopen(url, timeout=1):
                        break
                except OSError:
                    time.sleep(.2)
            else:
                raise TimeoutError("Packaged engine did not respond")
            check(url, root / 'bin/step2urdf.exe')
        finally:
            process.terminate()
            process.wait(timeout=10)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--url")
    source.add_argument("--stage", type=Path)
    args = parser.parse_args()
    if args.stage:
        check_bundle(args.stage.resolve())
    else:
        check(args.url.rstrip("/"))
