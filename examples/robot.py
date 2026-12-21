"""Run with step2urdf -b :demo: -P robot.py, or omit -b to edit the active project."""
from step2urdf import current_project

robot = current_project()
print(robot.run("project", "current")["name"])
robot.call("update_project", name="Atlas_Test")
report = robot.run("validate", "--format", "urdf")
if report["errors"]:
    raise ValueError(report["errors"])
print(robot.run("export", "--format", "urdf", "-o", "Atlas_Test.zip"))
