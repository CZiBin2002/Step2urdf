"""Step2URDF MCP 服务：把 workbench REST API 包装成 MCP tools，供 AI 客户端调用。

环境变量：
  WORKBENCH_URL  workbench 服务地址，默认 http://workbench:18765
  DATA_DIR       共享数据目录，默认 /data（导入看 /data/in，导出写 /data/exports）
  MCP_HOST/MCP_PORT 监听地址，默认 0.0.0.0:18766
  MCP_TOKEN      可选。设置后要求客户端携带 Authorization: Bearer <token>
"""

from __future__ import annotations

import os
import sys
from pathlib import Path
from functools import wraps
from typing import Literal  # Used by FastMCP for postponed annotations.

import httpx
from mcp.server.fastmcp import FastMCP
from starlette.middleware.base import BaseHTTPMiddleware
from starlette.responses import JSONResponse

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from step2urdf.operations import operations, transport

WORKBENCH_URL = os.environ.get("WORKBENCH_URL", "http://workbench:18765").rstrip("/")
MCP_HOST = os.environ.get("MCP_HOST", "0.0.0.0")
MCP_PORT = int(os.environ.get("MCP_PORT", "18766"))
MCP_TOKEN = os.environ.get("MCP_TOKEN", "")
client = httpx.AsyncClient(base_url=WORKBENCH_URL, timeout=httpx.Timeout(600.0, connect=10.0))
if os.getenv("STEP2URDF_SESSION_TOKEN"):
    client.headers["Authorization"] = "Bearer " + os.environ["STEP2URDF_SESSION_TOKEN"]
mcp = FastMCP(
    "step2urdf",
    instructions=(
        "Step2URDF：按用户的具体要求操作当前工程。长度单位米，角度单位弧度（30°≈0.524）。"
        "工作台页面已打开，修改会直接显示出来。"
    ),
)


def register(operation):
    @wraps(operation)
    async def tool(*args, **kwargs):
        token = transport.set(client)
        try:
            return await operation(*args, **kwargs)
        finally:
            transport.reset(token)

    mcp.tool()(tool)


for operation in operations.values():
    register(operation)


# ---------------------------------------------------------------- HTTP 服务


@mcp.custom_route("/healthz", methods=["GET"])
async def healthz(request):
    return JSONResponse({"status": "ok", "workbench": WORKBENCH_URL})


class TokenMiddleware(BaseHTTPMiddleware):
    async def dispatch(self, request, call_next):
        if MCP_TOKEN and request.url.path != "/healthz":
            if request.headers.get("authorization") != f"Bearer {MCP_TOKEN}":
                return JSONResponse({"detail": "未授权。请携带 Authorization: Bearer <token>。"}, status_code=401)
        return await call_next(request)


app = mcp.streamable_http_app()
app.add_middleware(TokenMiddleware)

if __name__ == "__main__":
    import uvicorn

    uvicorn.run(app, host=MCP_HOST, port=MCP_PORT, log_level="info")
