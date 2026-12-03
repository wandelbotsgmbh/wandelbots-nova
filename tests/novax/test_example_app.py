import importlib.util
from pathlib import Path

from nova import api
from nova.cell.simulation import SimulatedRobotCell
from nova.program.runner import PythonProgramRunner

_PROGRAMS = Path(__file__).parents[2] / "examples" / "your-nova-app" / "app" / "programs"


def _load(name: str):
    spec = importlib.util.spec_from_file_location(f"your_nova_app_{name}", _PROGRAMS / f"{name}.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_example_program_returns_typed_output():
    p2 = _load("start_here").p2

    assert p2.output_json_schema["required"] == ["message", "count"]

    runner = PythonProgramRunner(p2, inputs={"count": 1}, robot_cell_override=SimulatedRobotCell())
    runner.start(sync=True)

    assert runner.state == api.models.ProgramRunState.COMPLETED
    assert runner.program_run.output == {"message": "Hello World", "count": 1}
