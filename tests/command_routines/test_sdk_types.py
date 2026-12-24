"""Routines take the SDK's ``Pose`` and ``MotionSettings``, like action lists."""

from datetime import timedelta

import pytest

from nova import actions, api
from nova.command_routines import (
    CommandRoutine,
    after_start,
    before_target,
    command_routine,
    generated_motion,
    joint_position,
    motion,
    move_cartesian_ptp,
    move_circular,
    move_joint_ptp,
    move_linear,
    path_joint_ptp,
    path_line,
    set_io,
    with_settings,
)
from nova.types import MotionSettings, Pose

_P = Pose((100, 200, 300, 0, 0, 0))
_Q = Pose((150, 200, 300, 0, 0, 0))


def _routine(*commands, tcp: str | None = "Flange", **kwargs):
    return command_routine("r", tcp=tcp, commands=list(commands), **kwargs)


class TestPoseTargets:
    def test_a_pose_target_is_an_inline_world_pose_with_the_routines_tcp(self):
        [command] = _routine(move_linear(_P)).commands

        target = command.target
        assert type(target) is api.models.InlinePose
        assert target.pose == _P.to_api_model()
        assert isinstance(target.frame, api.models.WorldFrameReference)
        assert target.tcp == "Flange"
        assert isinstance(
            target.kinematic_configuration, api.models.UnspecifiedKinematicConfiguration
        )

    def test_a_motion_can_name_its_own_tcp(self):
        routine = _routine(move_cartesian_ptp(_P, tcp="camera"), move_linear(_Q))

        assert [c.target.tcp for c in routine.commands] == ["camera", "Flange"]

    def test_a_circle_completes_target_and_via_pose(self):
        [command] = _routine(move_circular(_Q, via_pose=_P)).commands

        assert command.target.tcp == "Flange"
        assert type(command.path_type.via_pose) is api.models.InlinePose
        assert command.path_type.via_pose.tcp == "Flange"

    def test_the_poses_kinematic_configuration_selects_the_branch(self):
        branch = api.models.KinematicBranch(
            shoulder_branch=api.models.KinematicBranchShoulder.FRONT,
            elbow_branch=api.models.KinematicBranchElbow.UP,
            wrist_branch=api.models.KinematicBranchWrist.FLIP,
        )
        pose = Pose(
            _P.to_tuple(),
            kinematic_configuration=api.models.KinematicConfiguration(kinematic_branch=branch),
        )

        [command] = _routine(move_cartesian_ptp(pose)).commands

        configuration = command.target.kinematic_configuration
        assert isinstance(configuration, api.models.SpecifiedKinematicConfiguration)
        assert configuration.kinematic_branch == branch

    def test_a_pose_without_any_tcp_is_refused_naming_the_command(self):
        with pytest.raises(ValueError, match="Command 1 moves to a Pose but names no TCP"):
            _routine(move_joint_ptp([0.0] * 6), move_linear(_P), tcp=None)

    def test_a_routine_built_directly_gives_its_poses_the_routines_tcp(self):
        routine = CommandRoutine(
            command_routine="r",
            motion_group_setup=None,
            tcp="Flange",
            commands=[move_linear(_P), move_circular(_Q, _P)],
        )

        sent = api.models.CommandRoutine.model_validate_json(routine.model_dump_json())
        assert [c.target.tcp for c in sent.commands] == ["Flange", "Flange"]
        assert sent.commands[1].path_type.via_pose.tcp == "Flange"

    def test_tcp_applies_to_pose_targets_only(self):
        with pytest.raises(ValueError, match="Pose target only"):
            move_linear("pick", tcp="camera")
        with pytest.raises(ValueError, match="Pose target only"):
            generated_motion(
                [0.0] * 6,
                api.models.MotionGenerator(algorithm=api.models.RRTConnectAlgorithm()),
                tcp="camera",
            )

    def test_an_api_pose_is_sent_as_it_is(self):
        inline = api.models.InlinePose(
            pose=_P.to_api_model(),
            frame=api.models.WorldFrameReference(),
            tcp="camera",
            kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
        )

        [command] = _routine(move_linear(inline)).commands

        assert command.target == inline

    def test_a_generated_motion_takes_a_pose_or_joints(self):
        generator = api.models.MotionGenerator(algorithm=api.models.RRTConnectAlgorithm())

        to_pose, to_joints = _routine(
            generated_motion(_P, generator), generated_motion((0.0,) * 6, generator)
        ).commands

        assert to_pose.target.tcp == "Flange"
        assert to_joints.target == joint_position([0.0] * 6)

    def test_motion_and_generated_motion_take_the_same_targets(self):
        generator = api.models.MotionGenerator(algorithm=api.models.RRTConnectAlgorithm())

        for target, expected in [
            ("pick", api.models.LocalPoseReference(dataset_pose="pick")),
            ((0.0,) * 6, joint_position([0.0] * 6)),
        ]:
            assert motion(target, path_joint_ptp()).target == expected
            assert generated_motion(target, generator).target == expected
        to_pose = _routine(motion(_P, path_line(), tcp="camera"), generated_motion(_P, generator))
        assert [c.target.tcp for c in to_pose.commands] == ["camera", "Flange"]
        with pytest.raises(ValueError, match="Pose target only"):
            motion([0.0] * 6, path_joint_ptp(), tcp="camera")

    def test_changing_the_routines_tcp_leaves_its_poses_tcp(self):
        routine = _routine(move_linear(_P))

        # Poses carry their TCP once the routine is built: a copy only changes the routine's
        changed = routine.model_copy(update={"tcp": "camera"})
        assert changed.commands[0].target.tcp == "Flange"
        revalidated = CommandRoutine.model_validate({**routine.model_dump(), "tcp": "camera"})
        assert revalidated.commands[0].target.tcp == "Flange"
        # Building the routine with the other TCP reaches its poses with it
        rebuilt = _routine(move_linear(_P), tcp="camera")
        assert rebuilt.commands[0].target.tcp == "camera"

    def test_joints_may_be_a_tuple_like_motion_group_joints(self):
        routine = _routine(move_joint_ptp((0.1,) * 6), start_joint_position=(0.0,) * 6)

        assert routine.commands[0].target.joints == [0.1] * 6
        assert routine.start_joint_position == [0.0] * 6

    def test_the_built_routine_is_what_nova_takes(self):
        routine = _routine(move_linear(_P))

        assert all(type(c.target) is api.models.InlinePose for c in routine.commands)
        sent = api.models.CommandRoutine.model_validate_json(routine.model_dump_json())
        assert sent.model_dump() == routine.model_dump()


class TestSdkMotionSettings:
    def test_only_the_fields_set_are_sent(self):
        auto = api.models.BlendingAuto(min_velocity_in_percent=30)

        [command] = _routine(move_linear(_P, settings=MotionSettings(blending=auto))).commands

        # The SDK's default TCP velocity of action lists is not sent: the routine's default applies
        assert command.motion_settings == api.models.MotionSettings(blending=auto)

    def test_limits_become_a_limits_override(self):
        settings = MotionSettings(tcp_velocity_limit=10, joint_velocity_limits=(1.0, 2.0))

        [command] = _routine(move_linear(_P, settings=settings)).commands

        assert command.motion_settings == api.models.MotionSettings(
            limits_override=api.models.LimitsOverride(
                tcp_velocity_limit=10, joint_velocity_limits=[1.0, 2.0]
            )
        )

    def test_deprecated_blending_fields_still_blend(self):
        settings = MotionSettings(blending_radius=5)

        [command] = _routine(move_linear(_P, settings=settings)).commands

        assert command.motion_settings.blending == api.models.BlendingPosition(
            position_zone_radius=5
        )

    def test_a_copy_keeps_what_was_set(self):
        fast = MotionSettings(tcp_velocity_limit=250)

        [command] = _routine(
            move_linear(_P, settings=fast.model_copy(update={"tcp_acceleration_limit": 500}))
        ).commands

        assert command.motion_settings.limits_override == api.models.LimitsOverride(
            tcp_velocity_limit=250, tcp_acceleration_limit=500
        )

    def test_routine_defaults_and_with_settings_take_them(self):
        routine = _routine(
            *with_settings(
                MotionSettings(tcp_velocity_limit=10), [move_linear(_P), set_io("o", True)]
            ),
            default_motion_settings=MotionSettings(tcp_velocity_limit=250),
        )

        assert routine.default_motion_settings == api.models.MotionSettings(
            limits_override=api.models.LimitsOverride(tcp_velocity_limit=250)
        )
        assert routine.commands[0].motion_settings.limits_override.tcp_velocity_limit == 10
        assert routine.commands[1].type == "set_io"

    def test_settings_without_any_field_set_send_empty_settings(self):
        [command] = _routine(move_linear(_P, settings=MotionSettings())).commands

        assert command.motion_settings == api.models.MotionSettings()


class TestTriggers:
    def test_after_start_and_before_target_are_the_action_lists(self):
        assert actions.after_start is after_start
        assert actions.before_target is before_target

    def test_they_count_from_the_motions_start_or_back_from_its_target(self):
        assert after_start(seconds=timedelta(milliseconds=300)) == api.models.TimeTrigger(
            seconds=0.3, reference=api.models.AtReference.PREVIOUS
        )
        assert before_target(millimeters=50) == api.models.DistanceTrigger(
            millimeters=50, reference=api.models.AtReference.NEXT
        )
        with pytest.raises(ValueError, match="exactly one"):
            after_start()
