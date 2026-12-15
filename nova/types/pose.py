from __future__ import annotations

from typing import Sequence, Sized

import numpy as np
import pydantic
import pydantic.json_schema
import pydantic_core
from scipy.spatial.transform import Rotation

from nova import api
from nova.types.vector3d import Vector3d

_POSE_EQUALITY_PRECISION = 6


class _PoseWireFormat(pydantic.BaseModel):
    """JSON schema of `Pose` as it is validated and dumped: arrays, like `api.models.Pose`."""

    model_config = pydantic.ConfigDict(title="Pose")

    position: api.models.Vector3d
    orientation: api.models.RotationVector
    kinematic_configuration: api.models.KinematicConfiguration | None = None


def _pose_from_args(
    args: tuple, kinematic_configuration: api.models.KinematicConfiguration | None
) -> Pose:
    """Resolve the positional constructor arguments of `Pose` into a `Pose` instance.

    Dispatches to the appropriate factory classmethod based on the shape of `args`.
    Raises `ValueError` if `args` does not match any supported form, or if `args` carries
    its own `kinematic_configuration` that conflicts with an explicitly passed one.
    """
    if len(args) == 1 and args[0] is None:
        return Pose.from_tuple((0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    if len(args) == 1 and isinstance(args[0], Pose):
        pose = args[0]
        if pose.kinematic_configuration is not None and kinematic_configuration is not None:
            raise ValueError(
                "Cannot specify kinematic_configuration when passing a Pose with a "
                "kinematic_configuration"
            )
        return pose
    if len(args) == 1 and isinstance(args[0], api.models.ConfiguredPose):
        configured_pose = args[0]
        if (
            configured_pose.kinematic_configuration is not None
            and kinematic_configuration is not None
        ):
            raise ValueError(
                "Cannot specify kinematic_configuration when passing a ConfiguredPose "
                "with a kinematic_configuration"
            )
        pose = Pose.from_dataset_pose(configured_pose)
        if kinematic_configuration is not None:
            # The pose has none of its own (checked above): use the explicit one.
            return Pose.from_api_model(
                configured_pose.pose, kinematic_configuration=kinematic_configuration
            )
        return pose
    if len(args) == 1 and isinstance(args[0], api.models.AnchoredPose):
        anchored_pose = args[0]
        if (
            isinstance(
                anchored_pose.kinematic_configuration, api.models.SpecifiedKinematicConfiguration
            )
            and kinematic_configuration is not None
        ):
            raise ValueError(
                "Cannot specify kinematic_configuration when passing an AnchoredPose or "
                "DatasetPose with a specified kinematic_configuration"
            )
        # from_dataset_pose also rejects a pose that is not in world.
        pose = Pose.from_dataset_pose(anchored_pose)
        if kinematic_configuration is not None:
            # Its own configuration is unspecified (checked above): use the explicit one.
            return Pose.from_api_model(
                anchored_pose.pose, kinematic_configuration=kinematic_configuration
            )
        return pose
    if len(args) == 1 and isinstance(args[0], api.models.Pose):
        return Pose.from_api_model(args[0], kinematic_configuration=kinematic_configuration)
    if (
        len(args) == 1
        and isinstance(args[0], (Sequence, np.ndarray))
        and not isinstance(args[0], str)
        and len(args[0]) in (3, 6)
    ):
        return Pose.from_tuple(tuple(args[0]), kinematic_configuration=kinematic_configuration)
    if len(args) in (3, 6):
        return Pose.from_tuple(args, kinematic_configuration=kinematic_configuration)
    raise ValueError(f"Cannot construct Pose from arguments: {args!r}")


class Pose(pydantic.BaseModel, Sized):
    """A pose (position and orientation)

    Example:
    >>> Pose(position=Vector3d(x=10, y=20, z=30), orientation=Vector3d(x=1, y=2, z=3))
    Pose(position=Vector3d(x=10, y=20, z=30), orientation=Vector3d(x=1, y=2, z=3), kinematic_configuration=None)
    """

    position: Vector3d
    orientation: Vector3d
    kinematic_configuration: api.models.KinematicConfiguration | None = None

    def __init__(self, *args, **kwargs):
        """Parse a tuple into a dict

        Examples:
        >>> Pose((1, 2, 3, 4, 5, 6))
        Pose(position=Vector3d(x=1, y=2, z=3), orientation=Vector3d(x=4, y=5, z=6), kinematic_configuration=None)
        >>> Pose((1, 2, 3))
        Pose(position=Vector3d(x=1, y=2, z=3), orientation=Vector3d(x=0, y=0, z=0), kinematic_configuration=None)
        >>> Pose(api.models.Pose(position=(1, 2, 3), orientation=(4, 5, 6)))
        Pose(position=Vector3d(x=1.0, y=2.0, z=3.0), orientation=Vector3d(x=4.0, y=5.0, z=6.0), kinematic_configuration=None)
        >>> Pose(api.models.Pose(position=(1, 2, 3), orientation=(4, 5, 6)))
        Pose(position=Vector3d(x=1.0, y=2.0, z=3.0), orientation=Vector3d(x=4.0, y=5.0, z=6.0), kinematic_configuration=None)
        >>> pose = Pose((1, 2, 3, 4, 5, 6))
        >>> new_pose = Pose.model_validate(pose.model_dump())
        >>> pose == new_pose
        True
        >>> Pose(api.models.Pose(position=None, orientation=None))
        Pose(position=Vector3d(x=0.0, y=0.0, z=0.0), orientation=Vector3d(x=0.0, y=0.0, z=0.0), kinematic_configuration=None)
        >>> Pose(api.models.Pose(position=(1, 2, 3), orientation=None))
        Pose(position=Vector3d(x=1.0, y=2.0, z=3.0), orientation=Vector3d(x=0.0, y=0.0, z=0.0), kinematic_configuration=None)
        >>> Pose(api.models.Pose(position=None, orientation=(4, 5, 6)))
        Pose(position=Vector3d(x=0.0, y=0.0, z=0.0), orientation=Vector3d(x=4.0, y=5.0, z=6.0), kinematic_configuration=None)
        >>> Pose(None)
        Pose(position=Vector3d(x=0.0, y=0.0, z=0.0), orientation=Vector3d(x=0.0, y=0.0, z=0.0), kinematic_configuration=None)
        >>> kc = api.models.KinematicConfiguration(kinematic_branch=api.models.KinematicBranch(shoulder_branch='FRONT', elbow_branch='UP', wrist_branch='NO_FLIP'))
        >>> Pose((1, 2, 3, 4, 5, 6), kinematic_configuration=kc).kinematic_configuration == kc
        True
        >>> lr = api.models.LimitRange(lower_limit=-3.14, upper_limit=3.14)
        >>> ar = [api.models.AxisRange(axis=0, range=lr), api.models.AxisRange(axis=5, range=lr)]
        >>> kb = api.models.KinematicBranch(shoulder_branch='FRONT', elbow_branch='UP', wrist_branch='NO_FLIP')
        >>> kc2 = api.models.KinematicConfiguration(kinematic_branch=kb, axis_ranges=ar)
        >>> Pose((1, 2, 3, 4, 5, 6), kinematic_configuration=kc2).kinematic_configuration == kc2
        True
        >>> world = api.models.WorldFrameReference()
        >>> unspecified = api.models.UnspecifiedKinematicConfiguration()
        >>> Pose(api.models.DatasetPose(dataset_pose='p1', dataset='d1', pose=api.models.Pose(position=[1, 2, 3], orientation=[4, 5, 6]), frame=world, tcp='Flange', kinematic_configuration=unspecified))
        Pose(position=Vector3d(x=1.0, y=2.0, z=3.0), orientation=Vector3d(x=4.0, y=5.0, z=6.0), kinematic_configuration=None)
        >>> kc = api.models.KinematicConfiguration(kinematic_branch=api.models.KinematicBranch(shoulder_branch='FRONT', elbow_branch='UP', wrist_branch='NO_FLIP'))
        >>> specified = api.models.SpecifiedKinematicConfiguration(**kc.model_dump())
        >>> Pose(api.models.DatasetPose(dataset_pose='p2', dataset='d1', pose=api.models.Pose(position=[1, 2, 3], orientation=[4, 5, 6]), frame=world, tcp='Flange', kinematic_configuration=specified)).kinematic_configuration == kc
        True
        """
        if not args:
            super().__init__(**kwargs)
            return

        kinematic_configuration = kwargs.pop("kinematic_configuration", None)
        pose = _pose_from_args(args, kinematic_configuration)
        super().__init__(
            position=pose.position,
            orientation=pose.orientation,
            kinematic_configuration=pose.kinematic_configuration or kinematic_configuration,
        )

    def __str__(self):
        return str(round(self).to_tuple())

    def __eq__(self, other):
        """Check equality of two poses.

        Note: Two poses are only equal if position, orientation AND kinematic_configuration
        all match.
        """
        if not isinstance(other, Pose):
            return NotImplemented

        first_val = tuple(round(val, _POSE_EQUALITY_PRECISION) for val in self.to_tuple())
        second_val = tuple(round(val, _POSE_EQUALITY_PRECISION) for val in other.to_tuple())
        return (
            first_val == second_val
            and self.kinematic_configuration == other.kinematic_configuration
        )

    def __round__(self, n=None):
        if n is not None:
            raise NotImplementedError("Setting precision is not supported yet")
        pos_and_rot_vector = self.to_tuple()
        return Pose(
            tuple(
                [round(a, 1) for a in pos_and_rot_vector[:3]]
                + [round(a, 3) for a in pos_and_rot_vector[3:]]
            )
        )

    def __len__(self):
        return 6

    def __iter__(self):
        """Iterate over the pose

        Examples:
        >>> p = Pose((1, 2, 3, 0, 0, 0))
        >>> list(p)
        [1, 2, 3, 0, 0, 0]
        >>> tuple(p)
        (1, 2, 3, 0, 0, 0)
        """
        return iter(self.to_tuple())

    def __invert__(self) -> Pose:
        """
        Return the inverse of this pose.
        In terms of 4x4 homogeneous matrices, this is T^-1 where T = R|p
                                                                     0|1
        i.e. T^-1 = R^T | -R^T p
                     0  |   1

        Returns:
            Pose: the inverse of the current pose

        Examples:
        >>> p = Pose((1, 2, 3, 0, 0, np.pi/2))  # rotate 90° about Z
        >>> inv_p = ~p
        >>> identity_approx = p @ inv_p
        >>> np.allclose(identity_approx.position.to_tuple(), (0, 0, 0), atol=1e-7)
        True
        """
        # Invert the homogeneous transformation matrix
        inv_matrix = np.linalg.inv(self.matrix)
        # Convert back to a Pose
        return self._matrix_to_pose(inv_matrix)

    def __getitem__(self, item):
        return self.to_tuple()[item]

    def to_tuple(self) -> tuple[float, float, float, float, float, float]:
        """Return the pose as a tuple

        Example:
        >>> Pose(position=Vector3d(x=10, y=20, z=30), orientation=Vector3d(x=1, y=2, z=3)).to_tuple()
        (10, 20, 30, 1, 2, 3)
        """
        return self.position.to_tuple() + self.orientation.to_tuple()  # ty: ignore[invalid-return-type]

    def to_api_model(self) -> api.models.Pose:
        """Convert to wandelbots_api_client Pose

        Note: kinematic_configuration is not included in the result since api.models.Pose
        does not support it. It is handled separately by motion actions (e.g. CartesianPTP).

        Examples:
        >>> Pose(position=Vector3d(x=10, y=20, z=30), orientation=Vector3d(x=1, y=2, z=3)).to_api_model()
        Pose(position=(10.0, 20.0, 30.0), orientation=(1.0, 2.0, 3.0))
        """
        return api.models.Pose(
            position=(self.position.x, self.position.y, self.position.z),
            orientation=(self.orientation.x, self.orientation.y, self.orientation.z),
        )

    def __matmul__(self, other: Pose) -> Pose:
        """
        Pose concatenation combines two poses into a single pose that represents the cumulative effect of both
        transformations applied sequentially.

        Note: kinematic_configuration is NOT propagated — the result always has
        kinematic_configuration=None.

        Returns:
            Pose: the result of the concatenation

        Examples:
        >>> Pose((1, 2, 3, 0, 0, 0)) @ Pose((1, 2, 3, 0, 0, 0))
        Pose(position=Vector3d(x=2.0, y=4.0, z=6.0), orientation=Vector3d(x=0.0, y=0.0, z=0.0), kinematic_configuration=None)
        >>> Pose((1, 2, 3, 0, 0, 0)) @ Pose(api.models.DatasetPose(dataset_pose='p1', dataset='d1', pose=api.models.Pose(position=[1, 2, 3], orientation=[0, 0, 0]), frame=api.models.WorldFrameReference(), tcp='Flange', kinematic_configuration=api.models.UnspecifiedKinematicConfiguration()))
        Pose(position=Vector3d(x=2.0, y=4.0, z=6.0), orientation=Vector3d(x=0.0, y=0.0, z=0.0), kinematic_configuration=None)
        """

        transformed_matrix = np.dot(self.matrix, other.matrix)
        return self._matrix_to_pose(transformed_matrix)

    def __array__(self, dtype=None):
        """Convert Pose to a 6-element numpy array: [pos.x, pos.y, pos.z, ori.x, ori.y, ori.z].

        Examples:
        >>> p1 = Pose((1.0, 2.0, 3.0, 4.0, 5.0, 6.0))
        >>> p2 = Pose((1.001, 2.0, 3.0, 3.9995, 5.0, 6.0))
        >>> np.isclose(p1, p2, atol=1e-3)
        array([ True,  True,  True,  True,  True,  True])
        """
        # The `to_tuple()` method already returns (x, y, z, rx, ry, rz)
        return np.array(self.to_tuple(), dtype=dtype)

    def transform(self, other) -> Pose:
        return self @ other

    @pydantic.model_serializer
    def serialize_model(self):
        """
        Serializes the pose including kinematic_configuration if set.

        Examples:
        >>> Pose(position=Vector3d(x=10, y=20, z=30), orientation=Vector3d(x=1, y=2, z=3)).model_dump()
        {'position': (10.0, 20.0, 30.0), 'orientation': (1.0, 2.0, 3.0)}

        >>> from nova import api
        >>> kc = api.models.KinematicConfiguration(kinematic_branch=api.models.KinematicBranch(shoulder_branch='FRONT', elbow_branch='UP', wrist_branch='NO_FLIP'))
        >>> p = Pose((1, 2, 3, 4, 5, 6), kinematic_configuration=kc)
        >>> d = p.model_dump()
        >>> 'kinematic_configuration' in d
        True
        >>> Pose.model_validate(d) == p
        True
        """
        result = self.to_api_model().model_dump()
        if self.kinematic_configuration is not None:
            result["kinematic_configuration"] = self.kinematic_configuration.model_dump()
        return result

    @classmethod
    def __get_pydantic_json_schema__(
        cls, core_schema: pydantic_core.CoreSchema, handler: pydantic.GetJsonSchemaHandler
    ) -> pydantic.json_schema.JsonSchemaValue:
        """Describe the wire format (position and orientation as arrays), not the attributes.

        Examples:
        >>> schema = Pose.model_json_schema()
        >>> schema["properties"]["position"]
        {'$ref': '#/$defs/Vector3d'}
        >>> schema["$defs"]["Vector3d"]["type"]
        'array'
        >>> schema["required"]
        ['position', 'orientation']
        """
        return handler(_PoseWireFormat.__pydantic_core_schema__)

    @pydantic.model_validator(mode="before")
    @classmethod
    def model_validator(cls, data):
        """Transform the data that is passed into model validator to match what we return in the model_dump.

        Accepts a `Pose` or an `api.models.Pose` as well, so a `Pose` field can be populated
        straight from the wire model - see `nova.datasets.DatasetPose`.

        Handles optional kinematic_configuration for roundtrip serialization.

        Examples:
        >>> Pose.model_validate(api.models.Pose(position=(1, 2, 3), orientation=(4, 5, 6)))
        Pose(position=Vector3d(x=1.0, y=2.0, z=3.0), orientation=Vector3d(x=4.0, y=5.0, z=6.0), kinematic_configuration=None)
        >>> Pose.model_validate(api.models.Pose(position=None, orientation=None))
        Pose(position=Vector3d(x=0.0, y=0.0, z=0.0), orientation=Vector3d(x=0.0, y=0.0, z=0.0), kinematic_configuration=None)
        """
        if isinstance(data, (Pose, api.models.Pose)):
            pose = Pose(data)
            return {
                "position": pose.position,
                "orientation": pose.orientation,
                "kinematic_configuration": pose.kinematic_configuration,
            }
        if not isinstance(data, dict):
            raise ValueError("model_validator only accepts dicts")
        pos = data["position"]
        ori = data["orientation"]
        result: dict[str, object] = {
            "position": Vector3d(x=pos[0], y=pos[1], z=pos[2]),
            "orientation": Vector3d(x=ori[0], y=ori[1], z=ori[2]),
        }
        kc = data.get("kinematic_configuration")
        if kc is not None:
            result["kinematic_configuration"] = api.models.KinematicConfiguration.model_validate(kc)
        return result

    def _to_homogenous_transformation_matrix(self):
        """Converts the pose (position and rotation vector) to a 4x4 homogeneous transformation matrix."""
        rotation_vec = [self.orientation.x, self.orientation.y, self.orientation.z]
        rotation_matrix = Rotation.from_rotvec(rotation_vec).as_matrix()
        mat = np.eye(4)
        mat[:3, :3] = rotation_matrix
        mat[:3, 3] = [self.position.x, self.position.y, self.position.z]
        return mat

    def _matrix_to_pose(self, matrix: np.ndarray) -> Pose:
        """Converts a homogeneous transformation matrix to a Pose."""
        rotation_matrix = matrix[:3, :3]
        position = matrix[:3, 3]
        rotation_vec = Rotation.from_matrix(rotation_matrix).as_rotvec()
        return Pose(
            (
                position[0],
                position[1],
                position[2],
                rotation_vec[0],
                rotation_vec[1],
                rotation_vec[2],
            )
        )

    @classmethod
    def from_tuple(
        cls, values: tuple, kinematic_configuration: api.models.KinematicConfiguration | None = None
    ) -> Pose:
        """Create a Pose from a 3-tuple (position only) or 6-tuple (position + orientation).

        Examples:
        >>> Pose.from_tuple((1, 2, 3, 4, 5, 6))
        Pose(position=Vector3d(x=1, y=2, z=3), orientation=Vector3d(x=4, y=5, z=6), kinematic_configuration=None)
        >>> Pose.from_tuple((1, 2, 3))
        Pose(position=Vector3d(x=1, y=2, z=3), orientation=Vector3d(x=0, y=0, z=0), kinematic_configuration=None)
        """
        if len(values) == 6:
            x1, y1, z1, x2, y2, z2 = values
            return cls(
                position=Vector3d(x=x1, y=y1, z=z1),
                orientation=Vector3d(x=x2, y=y2, z=z2),
                kinematic_configuration=kinematic_configuration,
            )
        if len(values) == 3:
            x1, y1, z1 = values
            return cls(
                position=Vector3d(x=x1, y=y1, z=z1),
                orientation=Vector3d(x=0, y=0, z=0),
                kinematic_configuration=kinematic_configuration,
            )
        raise ValueError("Pose.from_tuple expects 3 or 6 values")

    @classmethod
    def from_api_model(
        cls,
        pose: api.models.Pose,
        kinematic_configuration: api.models.KinematicConfiguration | None = None,
    ) -> Pose:
        """Create a Pose from a wandelbots_api_client Pose model.

        Example:
        >>> Pose.from_api_model(api.models.Pose(position=(1, 2, 3), orientation=(4, 5, 6)))
        Pose(position=Vector3d(x=1.0, y=2.0, z=3.0), orientation=Vector3d(x=4.0, y=5.0, z=6.0), kinematic_configuration=None)
        """
        pos = pose.position if pose.position is not None else [0.0, 0.0, 0.0]
        ori = pose.orientation if pose.orientation is not None else [0.0, 0.0, 0.0]
        return cls(
            position=Vector3d(x=pos[0], y=pos[1], z=pos[2]),
            orientation=Vector3d(x=ori[0], y=ori[1], z=ori[2]),
            kinematic_configuration=kinematic_configuration,
        )

    @classmethod
    def from_dataset_pose(
        cls, dataset_pose: api.models.AnchoredPose | api.models.ConfiguredPose
    ) -> Pose:
        """Create a Pose from an AnchoredPose (e.g. a DatasetPose) or a ConfiguredPose,
        preserving its kinematic configuration.

        An `unspecified` kinematic configuration maps to `None`. The anchored pose's `tcp` is not
        part of a `Pose`; read it from the anchored pose itself.

        Example:
        >>> dp = api.models.DatasetPose(dataset_pose='p1', dataset='d1', pose=api.models.Pose(position=[1, 2, 3], orientation=[4, 5, 6]), frame=api.models.WorldFrameReference(), tcp='Flange', kinematic_configuration=api.models.UnspecifiedKinematicConfiguration())
        >>> Pose.from_dataset_pose(dp)
        Pose(position=Vector3d(x=1.0, y=2.0, z=3.0), orientation=Vector3d(x=4.0, y=5.0, z=6.0), kinematic_configuration=None)

        A pose that is taught relative to a dataset frame is not a world pose, so it cannot be
        used as a motion target without resolving the frame first:
        >>> dp = api.models.DatasetPose(dataset_pose='p1', dataset='d1', frame=api.models.DatasetFrameReference(frame='fixture'), pose=api.models.Pose(position=[1, 2, 3], orientation=[4, 5, 6]), tcp='Flange', kinematic_configuration=api.models.UnspecifiedKinematicConfiguration())
        >>> Pose.from_dataset_pose(dp)
        Traceback (most recent call last):
        ValueError: Pose 'p1' is expressed in frame 'fixture', not in world. Call as_world() on the dataset pose to resolve it.

        The same holds for a pose relative to a coordinate system configured on a controller:
        >>> dp = api.models.DatasetPose(dataset_pose='p1', dataset='d1', frame=api.models.ControllerCoordinateSystemReference(controller='kuka', coordinate_system='base1'), pose=api.models.Pose(position=[1, 2, 3], orientation=[4, 5, 6]), tcp='Flange', kinematic_configuration=api.models.UnspecifiedKinematicConfiguration())
        >>> Pose.from_dataset_pose(dp)
        Traceback (most recent call last):
        ValueError: Pose 'p1' is expressed in coordinate system 'base1' of controller 'kuka', not in world. Resolving controller coordinate systems is not supported yet.
        """
        frame = getattr(dataset_pose, "frame", None)
        if isinstance(frame, api.models.DatasetFrameReference):
            name = getattr(dataset_pose, "dataset_pose", None)
            subject = f"Pose '{name}'" if name else "Pose"
            raise ValueError(
                f"{subject} is expressed in frame '{frame.frame}', not in world. "
                "Call as_world() on the dataset pose to resolve it."
            )
        if isinstance(frame, api.models.ControllerCoordinateSystemReference):
            name = getattr(dataset_pose, "dataset_pose", None)
            subject = f"Pose '{name}'" if name else "Pose"
            raise ValueError(
                f"{subject} is expressed in coordinate system '{frame.coordinate_system}' of "
                f"controller '{frame.controller}', not in world. Resolving controller coordinate "
                "systems is not supported yet."
            )
        configuration = dataset_pose.kinematic_configuration
        if isinstance(configuration, api.models.UnspecifiedKinematicConfiguration):
            configuration = None
        elif isinstance(configuration, api.models.SpecifiedKinematicConfiguration):
            configuration = api.models.KinematicConfiguration.model_validate(
                configuration.model_dump(exclude={"type"})
            )
        return cls(dataset_pose.pose, kinematic_configuration=configuration)

    @classmethod
    def from_euler(
        cls,
        position: Vector3d | tuple | list,
        euler_angles: tuple | list,
        convention: str = "xyz",
        degrees: bool = False,
    ) -> Pose:
        """
        Create a Pose from a position and Euler angles.

        Args:
            position: The position as a Vector3d, tuple, or list of 3 floats.
            euler_angles: The Euler angles (e.g., roll, pitch, yaw) as a tuple or list of 3 floats.
            convention: The Euler angle convention (e.g., 'xyz', 'zyx'). Defaults to 'xyz'.
            degrees: Whether the provided Euler angles are in degrees. Defaults to False (radians).

        Returns:
            A new Pose object.

        Example:
        >>> pose = Pose.from_euler(position=(1, 2, 3), euler_angles=(0, 0, 90), degrees=True)
        >>> np.allclose(pose.orientation.to_tuple(), (0, 0, np.pi/2))
        True
        """
        if not isinstance(position, Vector3d):
            position = Vector3d.from_tuple(tuple(position))

        # convert eulerangles to rotation vector
        rotation = Rotation.from_euler(convention, euler_angles, degrees=degrees)
        rotation_vector = rotation.as_rotvec()

        orientation = Vector3d.from_tuple(tuple(rotation_vector))

        return cls(position=position, orientation=orientation)

    def orientation_to_quaternion(self):
        values = np.asarray(self.orientation)
        half_angle = np.linalg.norm(values) / 2
        return np.concatenate([np.cos(half_angle)[None], values * np.sinc(half_angle / np.pi) / 2])

    @property
    def matrix(self) -> np.ndarray:
        """Returns the homogeneous transformation matrix."""
        return self._to_homogenous_transformation_matrix()
