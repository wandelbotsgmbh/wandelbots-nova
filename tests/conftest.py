import pytest

from nova.cell.movement_controller.policy import ExecutionPolicy, set_default_execution_policy


@pytest.fixture(autouse=True)
def _strict_execution_policy(request: pytest.FixtureRequest):
    """Pin the process-wide execution policy to ``strict`` for the unit tests.

    ``strict`` reads the raw ``standstill`` flag and fails on contradicting frames —
    the rules the existing unit tests were written against, so the suite passing under
    it proves the policy switch changes nothing there. Tests of the robust behaviour
    pass their policy explicitly (or set the default themselves).

    Integration tests run the shipped default (``robust``, or ``NOVA_EXECUTION_POLICY``),
    so the live run checks what users get against a real controller.
    """
    if request.node.get_closest_marker("integration") is not None:
        yield
        return
    set_default_execution_policy(ExecutionPolicy.strict_policy())
    yield
    set_default_execution_policy(None)
