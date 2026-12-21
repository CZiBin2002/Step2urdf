import asyncio
import json
import os
import tempfile
from pathlib import Path

import httpx

from . import operations as ops


def home():
    default = Path(os.getenv("LOCALAPPDATA", Path.home())) / "Step2URDF"
    return Path(os.getenv("STEP2URDF_HOME", default))


def connection(url=None):
    if url:
        return url, {}
    try:
        session = json.loads((home() / "session.json").read_bytes())
    except (FileNotFoundError, ValueError):
        raise RuntimeError("请打开 Step2URDF，或用 --url 连接 Web 工作台，或用 -b 指定本地文件。") from None
    return ("http://127.0.0.1:" + str(int(session["port"])),
            {"Authorization": "Bearer " + session["token"]})


_current = None


def current_project():
    if _current is None:
        raise RuntimeError("请通过 step2urdf -P 执行脚本，或使用 with Session() as robot。")
    return _current


class Session:
    """Synchronous SDK. Offline sessions use the same FastAPI routes in-process."""

    def __init__(self, url=None, *, background=False, job=None):
        self.job = job
        self.background = background
        self.url = url

    def __enter__(self):
        if self.background:
            from workbench import server
            self.temp = tempfile.TemporaryDirectory(prefix="s2u-")
            self.previous = server.CACHE, server.active_job
            server.CACHE, server.active_job = Path(self.temp.name), None
            self.client = httpx.AsyncClient(transport=httpx.ASGITransport(app=server.app),
                                            base_url="http://local")
        else:
            url, headers = connection(self.url)
            self.client = httpx.AsyncClient(base_url=url, headers=headers, trust_env=False,
                                            timeout=httpx.Timeout(600, connect=5))
        self.runner = asyncio.Runner()
        self.token = ops.transport.set(self.client)
        return self

    def __exit__(self, *_):
        self.runner.run(self.client.aclose())
        self.runner.close()
        ops.transport.reset(self.token)
        if self.background:
            from workbench import server
            server.CACHE, server.active_job = self.previous
            server.reach_cache = None
            self.temp.cleanup()

    def run(self, *args):
        """Run a CLI command with unquoted arguments and return its Python result."""
        from .commands import execute
        result = self.runner.run(execute(list(map(str, args)), job=self.job))
        if args and (args[0] in ("demo", "import") or args[:2] == ("project", "use")):
            self.job = result["job"]
        return result

    def call(self, operation, **kwargs):
        """Call an operation by its MCP name without using an MCP server."""
        func = ops.operations[operation]
        if operation not in {"create_demo", "list_projects", "import_model"}:
            kwargs.setdefault("job", self.job or self.run("project", "current")["job"])
        result = self.runner.run(func(**kwargs))
        if operation in {"create_demo", "import_model"}:
            self.job = result["job"]
        return result

    def script(self, filename, arguments):
        import runpy
        import sys
        global _current
        previous = _current, sys.argv, sys.path[:]
        _current = self
        sys.argv = [filename, *arguments]
        sys.path.insert(0, str(Path(filename).resolve().parent))
        try:
            runpy.run_path(filename, run_name="__main__")
        finally:
            _current, sys.argv, sys.path[:] = previous
