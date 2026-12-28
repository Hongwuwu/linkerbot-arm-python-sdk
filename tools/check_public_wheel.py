"""Check packaged Python and robot descriptions without importing the SDK."""

import sys
from pathlib import Path
from xml.etree import ElementTree
from zipfile import ZipFile

src = Path(__file__).resolve().parents[1] / "src"
package = src / "linkerbot_arm"
(wheel,) = Path(sys.argv[1]).glob("linkerbot_arm-*.whl")
models = {
    f"{model}__{side}.urdf"
    for model in ("a7", "a7_lite", "p7", "h75", "h75_pro")
    for side in ("left", "right")
}
with ZipFile(wheel) as archive:
    for path in [
        package / "py.typed",
        *package.rglob("*.py"),
        *package.rglob("*.urdf"),
    ]:
        name = path.relative_to(src).as_posix()
        data = archive.read(name)
        assert data == path.read_bytes(), name
        if path.suffix == ".py":
            compile(data, name, "exec")
        elif path.suffix == ".urdf":
            robot = ElementTree.fromstring(data)
            movable = [j for j in robot.findall("joint") if j.get("type") != "fixed"]
            assert len(movable) == 7, name
            models.discard(path.name)
    assert not models, f"Missing robot descriptions: {models}"
print(f"{wheel.name}: Python sources, type marker and seven-axis URDFs verified")
