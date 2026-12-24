# wandelbots-nova examples

Examples on how to use the wandelbots-nova library.

## Examples

1. [Starter program](start_here.py)
2. [Plan and execute a command routine](plan_and_execute.py)
3. [Move multiple robots](move_multiple_robots.py)
4. [Coordinate multiple motion groups](multi_motion_group.py)
5. [Multi-step collision free movement](multi_step_movement_with_collision_free.py)
6. [Cycle events](cycle_events.py)
7. [Serialize program](serialize_program.py)
8. [Merge trajectories with blending](merge_trajectories.py)
9. [Kinematic configuration](kinematic_configuration.py)
10. [Path triggers (IO writes between motions)](path_triggers.py)
11. [Use datasets in a program](datasets.py)
12. [Blend between motion commands](blending.py)
13. [Palletizing with a dataset frame](palletizing.py)
14. [Pose transformations with `@` and `~`](pose_transformations.py)
15. [Robot-robot interlock: two robots, one shared zone](interlock_two_robots.py)
16. [Plan and execute trajectories with direction constraints on the TCP](direction_constrained.py)
17. [Run a CommandRoutine from a dataset](command_routine.py)

## Usage

Run an example by executing the following command:

```bash
PYTHONPATH=. uv run python examples/<file>.py
```

For example:

```bash
PYTHONPATH=. uv run python examples/01_basic.py
```
