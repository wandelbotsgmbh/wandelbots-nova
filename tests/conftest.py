import pytest

from nova.cell.movement_controller.policy import ExecutionPolicy, set_default_execution_policy


@pytest.fixture(autouse=True)
def _default_execution_policy(request: pytest.FixtureRequest):
    """Pin the process-wide execution policy to the shipped default (``robust``).

    The unit tests check what users get: debounced standstill (a rest frame counts once
    the controller has repeated it), RUNNING at rest fails, one resume retry. Tests of
    the other presets pass their policy explicitly. Pinning it also keeps a developer's
    ``NOVA_EXECUTION_POLICY`` / ``NOVA_STANDSTILL_*`` out of the unit run.

    Integration tests read the environment (``robust`` unless ``NOVA_EXECUTION_POLICY``
    is set), so the live run checks the same default against a real controller.
    """
    if request.node.get_closest_marker("integration") is not None:
        yield
        return
    set_default_execution_policy(ExecutionPolicy.robust())
    yield
    set_default_execution_policy(None)
