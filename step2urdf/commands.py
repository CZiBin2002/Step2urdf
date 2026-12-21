"""The desktop console and external CLI share this command set. No shell evaluation."""
import argparse
import base64
import math
from pathlib import Path

from . import operations as ops

HELP = """step2urdf [--url URL | -b FILE] [--job ID] COMMAND [--json]
  project list | current | use ID | set --name NAME [--world-rpy X Y Z]
  parts list | link list | joint list | structure
  link create NAME --parts ID ... | update LINK --density N | delete LINK
  link assign LINK --parts ID ... | link suggest
  joint create NAME --parent LINK --child LINK [--axis X Y Z --anchor X Y Z]
  joint update JOINT [--lower N --upper N] | delete JOINT
  joint set JOINT --angle 30deg | pose get | pose reset
  view fit | view top | undo | redo | mass | validate [--format urdf mjcf usd]
  grasp check --height 100 --angle 20 [--distance 300]
  demo arm | demo rover
终端专用
  import FILE | save -o robot.cad2urdf.json | view screenshot -o model.png
  export --format urdf [--merge --simplify] -o robot.zip
  -b FILE --export urdf -o robot.zip | -P script.py [-- script-args]
  mcp status | mcp start | mcp stop
"""


class Parser(argparse.ArgumentParser):
    def error(self, message):
        raise ValueError(message)


def identify(items, ref):
    matches = [item["id"] for item in items if item["id"] == ref]
    if not matches:
        matches = [item["id"] for item in items if item["name"] == ref]
    if len(matches) != 1:
        raise ValueError(f"名称不存在或不唯一，请使用 ID：{ref}")
    return matches[0]


def write_file(path, data):
    if not path:
        raise ValueError("请用 -o 指定输出文件。")
    target = Path(path).resolve()
    target.parent.mkdir(exist_ok=True, parents=True)
    with target.open("xb") as stream:
        stream.write(data)
    return {"file": str(target), "size_bytes": len(data)}


def options(command, argv):
    p = Parser(prog=command, add_help=False, allow_abbrev=False, argument_default=argparse.SUPPRESS)
    if command in ("export", "validate"):
        p.add_argument("--format", dest="formats", choices=ops.FORMATS, nargs="+", default=["urdf"])
        p.add_argument("--simplify", dest="simplify_urdf", action="store_true")
        p.add_argument("--merge", action="store_true")
        if command == "export":
            p.add_argument("--training", choices=("isaac", "mjlab"))
    if command in ("save", "export", "view screenshot"):
        p.add_argument("-o", "--output", required=True)
    if command == "grasp check":
        for key in ("height", "lift", "inset", "distance", "angle"):
            p.add_argument("--" + key, type=float if key == "angle" else int)
    if command == "project set":
        p.add_argument("--name")
        p.add_argument("--world-rpy", nargs=3, type=float)
        p.add_argument("--world-origin", nargs=3, type=float)
        p.add_argument("--fixed-base", action=argparse.BooleanOptionalAction)
    if command.startswith(("link ", "joint ")) and command not in ("link list", "joint list", "link suggest"):
        group, action = command.split()
        p.add_argument("name" if action == "create" else group + "_id")
        if action == "update":
            p.add_argument("--name")
        if command == "joint set":
            p.add_argument("--angle", required=True)
        if command in ("link create", "link assign"):
            p.add_argument("--parts", dest="part_ids", nargs="+", required=True)
        if group == "link" and action in ("create", "update"):
            p.add_argument("--density", type=float)
            p.add_argument("--collision", choices=("mesh", "none", "box"))
            p.add_argument("--origin", nargs=3, type=float)
            p.add_argument("--rpy", nargs=3, type=float)
        if group == "joint" and action in ("create", "update"):
            if action == "create":
                p.add_argument("--parent", required=True)
                p.add_argument("--child", required=True)
            p.add_argument("--type", choices=("fixed", "revolute", "continuous", "ball", "prismatic"))
            for key in ("axis", "anchor"):
                p.add_argument("--" + key, type=float, nargs=3)
            for key in ("lower", "upper", "effort", "velocity", "damping", "friction"):
                p.add_argument("--" + key, type=float)
    return vars(p.parse_args(argv))


EDIT = {
    "project set": "update_project", "link create": "create_link", "link update": "update_link",
    "link assign": "assign_parts", "link delete": "delete_link", "joint create": "create_joint",
    "joint update": "update_joint", "joint delete": "delete_joint", "link suggest": "suggest_links",
    "mass": "compute_mass", "validate": "validate", "grasp check": "check_grasp", "structure": "get_structure",
}
VIEW = {"view fit": "fit", "view top": "top", "view screenshot": "screenshot", "joint set": "pose",
        "pose reset": "reset", "pose get": "get", "undo": "undo", "redo": "redo"}
TERMINAL = {"view screenshot", "save", "export", "import", "mcp start", "mcp status", "mcp stop"}


async def execute(argv, *, job=None, console=False):
    if not argv or argv[0] in ("help", "--help", "-h"):
        return HELP
    count = 2 if argv[0] in ("project", "link", "parts", "joint", "pose", "view", "grasp", "mcp") else 1
    command, args = " ".join(argv[:count]), argv[count:]
    if console and command in TERMINAL:
        raise ValueError("该操作需要在外部终端执行。")
    if command == "demo" and len(args) == 1 and args[0] in ("arm", "rover"):
        return await ops.create_demo(args[0])
    if command == "import" and len(args) == 1:
        path = Path(args[0])
        with path.open("rb") as file:
            result = await ops.api("POST", "/api/import?compact=true",
                                   files={"files": (path.name, file, "application/octet-stream")})
        return ops.summary(result.json())
    if command == "project list" and not args:
        return await ops.list_projects()
    if command == "project use" and len(args) == 1:
        job = args[0] if ops.JOB_PATTERN.fullmatch(args[0]) else identify(await ops.list_projects(), args[0])
        return (await ops.api("POST", "/api/session/active/" + job)).json()
    if command.startswith("mcp ") and command in TERMINAL and not args:
        return (await ops.api("POST", "/api/desktop/mcp/" + argv[1])).json()
    if command not in {*EDIT, *VIEW, "export", "save", "project current", "parts list", "joint list", "link list"}:
        raise ValueError("未知命令。输入 help 查看用法。")
    kwargs = options(command, args)
    job = job or (await ops.api("GET", "/api/session")).json()["job"]
    if not job:
        raise ValueError("请先打开工程或指定 --job ID。")
    payload = await ops.load_job(job)
    project = payload["project"]
    if command == "project current":
        return ops.summary(payload)
    if command == "parts list":
        return [ops.part_view(part) for part in payload["parts"].values()]
    if command in ("joint list", "link list"):
        return project[argv[0] + "s"]
    for key in ("parent", "child", "link_id", "joint_id"):
        if key in kwargs:
            kwargs[key] = identify(project["joints" if key == "joint_id" else "links"], kwargs[key])
    if command in EDIT:
        if command == "project set" and not kwargs:
            raise ValueError("请提供要修改的字段，例如 --name Robot。")
        return await ops.operations[EDIT[command]](job, **kwargs)
    path = "/api/projects/" + job
    if command in VIEW:
        body = {"action": VIEW[command]}
        if command == "joint set":
            raw = kwargs["angle"]
            if ops.find_joint(project, kwargs["joint_id"])["type"] == "prismatic" and raw.endswith(("rad", "deg")):
                raise ValueError("滑动关节使用米，请去掉角度单位。")
            value = math.radians(float(raw[:-3])) if raw.endswith("deg") else float(raw.removesuffix("rad"))
            body.update(joint=kwargs["joint_id"], value=value)
        result = (await ops.api("POST", path + "/view", json=body)).json()
        if command == "view screenshot":
            return write_file(kwargs["output"], base64.b64decode(result["png"], validate=True))
        return result
    output = kwargs.pop("output")
    if command == "export":
        response = await ops.api("POST", path + "/export", json={"project": project, **kwargs})
    else:
        response = await ops.api("GET", path)
    return write_file(output, response.content)
