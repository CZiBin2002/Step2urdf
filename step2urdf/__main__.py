import argparse
import json
import sys

from .commands import HELP
from .session import Session


def main(argv):
    parser = argparse.ArgumentParser(prog="step2urdf", add_help=False, allow_abbrev=False)
    parser.add_argument("--url")
    parser.add_argument("--job")
    parser.add_argument("-b", "--background", metavar="FILE")
    parser.add_argument("-P", "--python", metavar="SCRIPT")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--export", choices=("urdf", "mjcf", "usd"))
    split = argv.index("--") if "--" in argv else len(argv)
    flags, args = parser.parse_known_args(argv[:split])
    if flags.export:
        args = ["export", "--format", flags.export, *args]
    if (not args and not flags.python and not flags.background) or args == ["help"] or "--help" in args or "-h" in args:
        print(HELP)
        return 0
    if flags.background and (flags.url or flags.job):
        parser.error("-b 与 --url、--job 不能同时使用。")
    try:
        with Session(flags.url, background=bool(flags.background), job=flags.job) as robot:
            if flags.background:
                robot.run("demo", "arm") if flags.background == ":demo:" else robot.run("import", flags.background)
            if flags.python:
                robot.script(flags.python, argv[split+1:])
                if not args:
                    return 0
            result = robot.run(*(args or ["project", "current"]))
            print(json.dumps(result, ensure_ascii=False, indent=None if flags.json else 2, allow_nan=False))
            return 1 if isinstance(result, dict) and result.get("errors") else 0
    except Exception as exc:
        print(json.dumps({"error": str(exc)}, ensure_ascii=False) if flags.json else str(exc), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
