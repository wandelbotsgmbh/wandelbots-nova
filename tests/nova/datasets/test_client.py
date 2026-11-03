"""Unit tests for the dataset convenience helpers in `nova.datasets`."""

import datetime
import json
from pathlib import Path
from unittest.mock import AsyncMock, Mock

import pytest

from nova import api
from nova import datasets as ds
from nova.command_routines import command_routine, move_joint_ptp
from nova.core.nova import Nova
from nova.datasets import DatasetError, DatasetNotFoundError, LoadLocalDatasetRequest
from nova.types import Pose

_TIMESTAMP = datetime.datetime(2026, 1, 1, tzinfo=datetime.timezone.utc)


def _dataset_response(dataset_id: str = "source-set") -> api.models.GetDatasetResponse:
    """Build a dataset response with one entry in each nested collection."""
    return api.models.GetDatasetResponse(
        dataset=dataset_id,
        name="Source set",
        revision=1,
        created_at=_TIMESTAMP,
        updated_at=_TIMESTAMP,
        poses=[
            api.models.DatasetPose(
                pose=api.models.Pose(position=[1, 2, 3], orientation=[0, 0, 0]),
                dataset_pose="pick",
                dataset=dataset_id,
                frame=api.models.WorldFrameReference(),
                tcp="Flange",
                kinematic_configuration=api.models.UnspecifiedKinematicConfiguration(),
            )
        ],
        frames=[
            api.models.DatasetFrame(
                frame="fixture",
                pose=api.models.Pose(position=[0, 0, 0], orientation=[0, 0, 0]),
                dataset=dataset_id,
            )
        ],
        command_routines=[],
    )


def _nova_mock(**api_returns) -> Nova:
    """A Nova whose `datasets_api` methods return the given values.

    A value that is an `Exception` instance is raised instead of returned, so
    callers can simulate a failing API call.

    Deliberately leaves `is_connected` unstubbed: dataset operations go over plain HTTP
    through `ApiGateway`, so none of them may depend on the NATS connection state.
    """
    nova = Mock(spec=Nova)
    nova.cell.return_value = Mock(id="cell")
    datasets_api = Mock()
    for name, value in api_returns.items():
        if isinstance(value, Exception):
            setattr(datasets_api, name, AsyncMock(side_effect=value))
        else:
            setattr(datasets_api, name, AsyncMock(return_value=value))
    nova.api = Mock(datasets_api=datasets_api)
    return nova


class TestFetchDataset:
    async def test_fetches_from_the_instance(self):
        nova_mock = _nova_mock(get_dataset=_dataset_response("default"))

        result = await ds.fetch(nova_mock, "default", revision=2)

        assert result.dataset == "default"
        nova_mock.api.datasets_api.get_dataset.assert_awaited_once_with(
            cell="cell", dataset="default", revision=2
        )

    async def test_missing_dataset_raises_not_found(self):
        nova_mock = _nova_mock(
            get_dataset=api.exceptions.NotFoundException(status=404, reason="not found")
        )

        with pytest.raises(DatasetNotFoundError):
            await ds.fetch(nova_mock, "missing")

    async def test_server_error_raises_dataset_error(self):
        nova_mock = _nova_mock(get_dataset=api.ApiException(status=500, reason="boom"))

        with pytest.raises(DatasetError):
            await ds.fetch(nova_mock, "default")

    async def test_dataset_from_a_server_older_than_26_9_names_the_minimum_version(self):
        """Before NOVA 26.9 poses come without `tcp` and with null `frame` and
        `kinematic_configuration`; the API client rejects that while reading the response."""
        old_format = {
            "dataset": "default",
            "name": "default",
            "revision": 1,
            "created_at": "2026-01-01T00:00:00Z",
            "updated_at": "2026-01-01T00:00:00Z",
            "poses": [
                {
                    "dataset_pose": "pick",
                    "dataset": "default",
                    "pose": {"position": [1, 2, 3], "orientation": [0, 0, 0]},
                    "frame": None,
                    "kinematic_configuration": None,
                }
            ],
            "frames": [],
            "command_routines": [],
        }
        with pytest.raises(Exception) as validation:
            api.models.GetDatasetResponse.model_validate(old_format)
        nova_mock = _nova_mock(get_dataset=validation.value)

        with pytest.raises(DatasetError, match="needs NOVA 26.9 or newer"):
            await ds.fetch(nova_mock, "default")


class TestResolveCommandRoutine:
    async def test_returns_the_routine_resolved_by_the_instance(self):
        # GIVEN
        resolved = command_routine("pick-and-place", commands=[move_joint_ptp([0.0] * 6)])
        nova_mock = _nova_mock(resolve_dataset_command_routine=resolved)

        # WHEN
        result = await ds.resolve_command_routine(
            nova_mock, "default", "pick-and-place", revision=2
        )

        # THEN
        assert result == resolved
        nova_mock.api.datasets_api.resolve_dataset_command_routine.assert_awaited_once_with(
            cell="cell", dataset="default", command_routine="pick-and-place", revision=2
        )

    async def test_missing_routine_raises_not_found(self):
        # GIVEN
        nova_mock = _nova_mock(
            resolve_dataset_command_routine=api.exceptions.NotFoundException(
                status=404, reason="not found"
            )
        )

        # WHEN
        # THEN
        with pytest.raises(DatasetNotFoundError):
            await ds.resolve_command_routine(nova_mock, "default", "missing")

    async def test_unresolvable_pose_raises_dataset_error_naming_it(self):
        # GIVEN
        nova_mock = _nova_mock(
            resolve_dataset_command_routine=api.exceptions.UnprocessableEntityException(
                status=422, body='{"message": "pose \'slot\' cannot be resolved"}'
            )
        )

        # WHEN
        # THEN
        with pytest.raises(DatasetError, match="slot"):
            await ds.resolve_command_routine(nova_mock, "default", "pick-and-place")


class TestReadDataset:
    async def test_reads_from_disk(self, tmp_path: Path):
        path = tmp_path / "dataset.json"
        path.write_text(_dataset_response("source-set").model_dump_json())

        result = await ds.read(path, base_dir=None)

        assert result.dataset == "source-set"
        assert [pose.dataset for pose in result.poses.values()] == ["source-set"]
        assert result.poses["pick"].pose == Pose((1, 2, 3, 0, 0, 0))

    async def test_resolves_a_relative_path_against_base_path(self, tmp_path: Path):
        path = tmp_path / "dataset.json"
        path.write_text(_dataset_response("source-set").model_dump_json())

        result = await ds.read(path=Path("dataset.json"), base_dir=tmp_path)

        assert result.dataset == "source-set"

    async def test_missing_file_raises(self, tmp_path: Path):
        with pytest.raises(DatasetNotFoundError):
            await ds.read(path=tmp_path / "nope.json", base_dir=None)

    async def test_malformed_json_raises(self, tmp_path: Path):
        path = tmp_path / "dataset.json"
        path.write_text(json.dumps({"dataset": "source-set"}))

        with pytest.raises(DatasetError):
            await ds.read(LoadLocalDatasetRequest(path=path).path, base_dir=None)


class TestDeprecatedTransforms:
    """Kept working so the release stays non-breaking; superseded by `as_world()`."""

    _WIRE_POSE = api.models.Pose(position=(1, 2, 3), orientation=(0, 0, 0))

    async def test_to_frame_still_calls_the_api(self):
        nova_mock = _nova_mock(localize_dataset_frame_pose=[self._WIRE_POSE])

        with pytest.warns(DeprecationWarning, match="as_world"):
            result = await ds.transform_to_frame(
                nova_mock, "default", [self._WIRE_POSE], frame="fixture"
            )

        assert result == [self._WIRE_POSE]
        nova_mock.api.datasets_api.localize_dataset_frame_pose.assert_awaited_once_with(
            cell="cell", dataset="default", revision=None, frame="fixture", poses=[self._WIRE_POSE]
        )

    async def test_to_world_still_calls_the_api(self):
        nova_mock = _nova_mock(resolve_dataset_frame_pose=[self._WIRE_POSE])

        with pytest.warns(DeprecationWarning, match="as_world"):
            result = await ds.transform_to_world(
                nova_mock, "default", [self._WIRE_POSE], frame="fixture"
            )

        assert result == [self._WIRE_POSE]

    async def test_empty_input_short_circuits(self):
        nova_mock = _nova_mock()

        with pytest.warns(DeprecationWarning):
            assert await ds.transform_to_frame(nova_mock, "default", [], frame="fixture") == []

        nova_mock.api.datasets_api.localize_dataset_frame_pose.assert_not_called()
