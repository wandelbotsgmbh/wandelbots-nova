"""Abstract base class for Nova program viewers."""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import TYPE_CHECKING, Sequence

if TYPE_CHECKING:
    from nova.actions import Action
    from nova.api import models
    from nova.cell.motion_group import MotionGroup
    from nova.core.nova import Nova
    from nova.viewers.plan import PlannedMotion


class Viewer(ABC):
    """Abstract base class for Nova program viewers."""

    @abstractmethod
    def configure(self, nova: Nova) -> None:
        """Configure the viewer for program execution."""
        pass

    async def setup_after_preconditions(self) -> None:
        """Setup viewer components after preconditions are satisfied.

        Override this method in subclasses that need to wait for preconditions
        like active controllers before setting up visualization components.
        """
        pass

    @abstractmethod
    def cleanup(self) -> None:
        """Clean up the viewer after program execution."""
        pass

    async def log_plan(self, plan: PlannedMotion) -> None:
        """Show a plan, of an action list or of a command routine, successful or failed.

        Override this to show both. The default only keeps viewers working that override the
        deprecated :meth:`log_planning_success` and :meth:`log_planning_failure`: it passes a
        plan of an action list on to them (``plan.actions`` is set for this) and ignores the
        plans of command routines.

        Args:
            plan: The plan; ``plan.error`` is set when planning failed
        """
        if plan.actions is None:
            return
        if plan.error is not None:
            await self.log_planning_failure(
                actions=plan.actions, error=plan.error, tcp=plan.tcp, motion_group=plan.motion_group
            )
        elif plan.trajectory is not None:
            await self.log_planning_success(
                actions=plan.actions,
                trajectory=plan.trajectory,
                tcp=plan.tcp,
                motion_group=plan.motion_group,
            )

    async def log_planning_success(
        self,
        actions: Sequence[Action],
        trajectory: models.JointTrajectory,
        tcp: str | None,
        motion_group: MotionGroup,
    ) -> None:
        """Log successful planning results of an action list.

        .. deprecated::
            Override :meth:`log_plan` instead, which also shows command routines.

        Args:
            actions: List of actions that were planned
            trajectory: The resulting trajectory
            tcp: TCP used for planning, or None if no TCP was used
            motion_group: The motion group used for planning
        """
        pass

    async def log_planning_failure(
        self,
        actions: Sequence[Action],
        error: Exception,
        tcp: str | None,
        motion_group: MotionGroup,
    ) -> None:
        """Log planning failure results of an action list.

        .. deprecated::
            Override :meth:`log_plan` instead, which also shows command routines.

        Args:
            actions: List of actions that failed to plan
            error: The planning error that occurred
            tcp: TCP used for planning, or None if no TCP was used
            motion_group: The motion group used for planning
        """
        pass
