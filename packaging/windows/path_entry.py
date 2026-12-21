"""Add our CLI on install. Preserve other entries, variable references and registry type."""
import ctypes
import sys
import winreg
from pathlib import Path


def change(install):
    bin_dir = Path(__file__).resolve().parent.parent / "bin"
    marker = Path(__file__).with_name(".added-path")
    if not install and not marker.exists():
        return
    with winreg.OpenKey(winreg.HKEY_CURRENT_USER, "Environment", 0,
                        winreg.KEY_QUERY_VALUE | winreg.KEY_SET_VALUE) as env:
        try:
            old, kind = winreg.QueryValueEx(env, "Path")
        except FileNotFoundError:
            old, kind = "", winreg.REG_EXPAND_SZ
        entries = old.split(";") if old else []
        if install:
            if any(Path(item) == bin_dir for item in entries):
                return
            entries.append(str(bin_dir))
            marker.touch()
        else:
            entries = [item for item in entries if item != str(bin_dir)]
            marker.unlink()
        winreg.SetValueEx(env, "Path", 0, kind, ";".join(entries))
    ctypes.windll.user32.SendMessageTimeoutW(0xFFFF, 0x001A, 0, "Environment", 2, 2000, None)


if __name__ == "__main__":
    change(sys.argv[1] == "install")
