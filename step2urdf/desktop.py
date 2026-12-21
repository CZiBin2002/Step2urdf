"""Tauri-owned, loopback-only workbench. Stdin EOF means the window has gone."""
import asyncio
import hmac
import os
import runpy
import secrets
import shlex
import socket
import sys
import threading
from pathlib import Path

import httpx
import uvicorn
from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import JSONResponse
from starlette.datastructures import Headers, QueryParams

from .commands import execute
from . import operations
from .session import home


class DesktopMCP:
    """Optional, authenticated MCP bridge. Do not take over the Web MCP port."""
    def __init__(self, url, token):
        self.url = url
        self.auth = token
        self.port = 18768
        self.server = self.thread = None
        self.lock = threading.Lock()
        key = home() / "mcp-token"
        if not key.exists():
            key.write_text(secrets.token_hex(32))
        self.secret = key.read_text().strip()
        if not self.secret:
            raise RuntimeError("MCP Token 为空。")

    def change(self, action):
        with self.lock:
            running = bool(self.thread and self.thread.is_alive())
            if action == "start" and not running:
                with_socket = socket.socket()
                try:
                    with_socket.bind(("127.0.0.1", self.port))
                    os.environ.update(WORKBENCH_URL=self.url, STEP2URDF_SESSION_TOKEN=self.auth,
                                      MCP_TOKEN=self.secret, DATA_DIR=str(home() / "data"))
                    bridge = runpy.run_path(str(Path(__file__).resolve().parents[1] / "mcp/server.py"))
                    self.server = uvicorn.Server(uvicorn.Config(
                        bridge["app"], log_level="warning", timeout_graceful_shutdown=2))
                    self.thread = threading.Thread(target=self.server.run, kwargs={"sockets": [with_socket]},
                                                   daemon=True)
                    self.thread.start()
                    for _ in range(200):
                        if self.server.started or not self.thread.is_alive():
                            break
                        self.thread.join(.05)
                    if not self.server.started:
                        raise RuntimeError("MCP 启动失败。")
                except Exception as exc:
                    with_socket.close()
                    raise HTTPException(409, str(exc)) from exc
            elif action == "stop" and running:
                self.server.should_exit = True
                self.thread.join(4)
            elif action not in ("status", "start", "stop"):
                raise HTTPException(400, "无效的 MCP 操作。")
            running = bool(self.thread and self.thread.is_alive())
            return {"running": running, "url": f"http://127.0.0.1:{self.port}/mcp",
                    "token": self.secret if running else ""}


def serve():
    import msvcrt
    home().mkdir(parents=True, exist_ok=True)
    lock = (home() / "desktop.lock").open("a+b")
    msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
    os.environ["STEP2URDF_PROJECTS"] = str(home() / "projects")
    operations.DATA_DIR = home() / "data"
    operations.EXPORT_DIR = operations.DATA_DIR / "exports"
    operations.IMPORT_DIR = operations.DATA_DIR / "in"
    from workbench import server, storage

    sock = socket.socket()
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    url = f"http://127.0.0.1:{port}"
    token = secrets.token_urlsafe(32)
    auth = "Bearer " + token
    mcp = DesktopMCP(url, token)
    server.app.state.desktop = True
    app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None)

    @app.post("/api/desktop/mcp/{action}")
    def manage_mcp(action: str):
        return mcp.change(action)

    @app.post("/api/desktop/console")
    async def console(request: Request):
        body = await request.json()
        if body.get("job") != server.active_job:
            raise HTTPException(409, "工程已切换，请重试。")
        async with httpx.AsyncClient(base_url=url, headers={"Authorization": auth},
                                     timeout=600, trust_env=False) as client:
            context = operations.transport.set(client)
            try:
                return await execute(shlex.split(body["line"]), job=body["job"], console=True)
            except (ValueError, RuntimeError, TypeError, httpx.HTTPError) as error:
                raise HTTPException(422, str(error)) from error
            finally:
                operations.transport.reset(context)

    app.mount("/", server.app)

    async def private(scope, receive, send):
        if scope["type"] == "http":
            headers = Headers(scope=scope)
            path = scope["path"]
            if headers.get("host") != f"127.0.0.1:{port}" or headers.get("origin", url) != url:
                return await JSONResponse({}, 403)(scope, receive, send)
            if path != "/" and not path.startswith("/assets/"):
                supplied = headers.get("authorization", "")
                if path == "/api/events":
                    supplied = "Bearer " + QueryParams(scope["query_string"]).get("session", "")
                if not hmac.compare_digest(supplied.encode(), auth.encode()):
                    return await JSONResponse({"detail": "未授权"}, 401)(scope, receive, send)
        await app(scope, receive, send)

    async def run():
        # Mounted FastAPI apps don't receive lifespan events from the outer app.
        await server.remember_event_loop()
        instance = uvicorn.Server(uvicorn.Config(private, log_level="warning", access_log=False,
                                                timeout_graceful_shutdown=2))
        task = asyncio.create_task(instance.serve(sockets=[sock]))
        while not instance.started:
            if task.done():
                return await task
            await asyncio.sleep(.02)
        session = home() / "session.json"
        storage.write_json(session, {"token": token, "port": port})
        print(url + "/#desktop=" + token, flush=True)
        sys.stdout = sys.stderr
        try:
            await asyncio.to_thread(sys.stdin.buffer.read, 1)
        finally:
            session.unlink(missing_ok=True)
            instance.should_exit = True
            await asyncio.to_thread(mcp.change, "stop")
            await task

    asyncio.run(run())


if __name__ == "__main__":
    serve()
