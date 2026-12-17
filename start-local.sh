#!/usr/bin/env bash
# Launch the two loopback services inside WSL with systemd enabled.
set -euo pipefail
cd -- "$(dirname -- "$0")"
python="$PWD/.venv/bin/python"
if [[ ! -x "$python" || ! -f dist/index.html ]]; then
    echo "请先安装 .venv 依赖并运行 npm run build，详见 README.md。" >&2
    exit 1
fi
start_service() {
    local unit="$1" url="$2"
    shift 2
    if ! systemctl --user is-active --quiet "$unit.service"; then
        systemd-run --user --collect --unit="$unit" --working-directory="$PWD" "$@"
    fi
    for _ in {1..60}; do
        if curl --noproxy '*' -fs --max-time 2 "$url" >/dev/null; then return 0; fi
        sleep .5
    done
    journalctl --user -u "$unit.service" -n 12 --no-pager >&2
    return 1
}
base=http://127.0.0.1:18765
start_service step2urdf-local "$base/" "$python" -m uvicorn workbench.server:app \
    --host 127.0.0.1 --port 18765 --timeout-graceful-shutdown 4
start_service step2urdf-mcp-local http://127.0.0.1:18766/healthz \
    -E WORKBENCH_URL="$base" -E DATA_DIR="$PWD/data" -E MCP_HOST=127.0.0.1 \
    -E MCP_PORT=18766 "$python" "$PWD/mcp/server.py"
echo "Step2URDF  $base/"
echo "MCP        http://127.0.0.1:18766/mcp"
