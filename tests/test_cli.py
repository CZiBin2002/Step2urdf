import tempfile
import unittest
from pathlib import Path
from zipfile import ZipFile

from step2urdf import Session, operations
from step2urdf.commands import execute


class CliTests(unittest.TestCase):
    def test_isolated_roundtrip(self):
        with tempfile.TemporaryDirectory() as tmp:
            backup = Path(tmp) / "机械臂.cad2urdf.json"
            output = Path(tmp) / "exports" / "a.zip"
            with Session(background=True) as robot:
                robot.run("demo", "arm")
                robot.run("joint", "update", "base_yaw", "--lower", "-1.1")
                robot.call("update_project", name="TestArm")
                robot.run("save", "-o", backup)
            with Session(background=True) as robot:
                robot.run("import", backup)
                self.assertEqual(robot.run("project", "current")["name"], "TestArm")
                self.assertEqual(robot.run("joint", "list")[0]["lower"], -1.1)
                self.assertFalse(robot.run("validate")["errors"])
                robot.run("export", "--simplify", "-o", output)
                with ZipFile(output) as archive:
                    self.assertIn("TestArm.urdf", archive.namelist())
                    self.assertIsNone(archive.testzip())
                with self.assertRaises(FileExistsError):
                    robot.run("save", "-o", backup)

    def test_conflicting_writer(self):
        with Session(background=True) as robot:
            robot.run("demo", "arm")
            stale = robot.runner.run(operations.load_job(robot.job))
            robot.run("project", "set", "--name", "New")
            with self.assertRaisesRegex(RuntimeError, "409"):
                robot.runner.run(operations.save_job(robot.job, stale))
            self.assertEqual(robot.run("project", "current")["name"], "New")

    def test_console_is_not_a_shell(self):
        with Session(background=True) as robot:
            for cmd in [["-P", "hello.py"], ["import", "x"], ["export", "-o", "x"],
                        ["view", "screenshot", "-o", "x"], ["save", "-o", "x"], ["mcp", "start"]]:
                with self.assertRaises(ValueError):
                    robot.runner.run(execute(cmd, console=True))

    def test_view_requires_a_window(self):
        with Session(background=True) as robot:
            robot.run("demo", "arm")
            with self.assertRaisesRegex(RuntimeError, "409"):
                robot.run("joint", "set", "base_yaw", "--angle", "30deg")
