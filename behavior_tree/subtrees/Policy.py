import json

import numpy as np
import py_trees
from action_msgs.msg import GoalStatus

from riro_srvs.srv import StringGoalStatus

from . import Move
from .MoveBlend import (
    OVERLAP_DISPATCH_ON_START_PARAM,
    OVERLAP_THRESHOLD_PARAM,
    MoveBlend,
)


# Use a small positive latch threshold when a v2 dispatch floor is zero.
LATCH_FLOOR = 1e-3


class MOVEBYPOLICY(Move.MOVE):
    """
    Execute policy through complex_action_client.
    """

    def __init__(self, name, action_client, action_goal=None, timeout=5.0,
                 robot_name=None, end_handover=None, early_retreat=False,
                 switch=None):
        """Configure a policy goal and its successor dispatch rule.

        For v1, still_from permits dispatch and progress_threshold sets the seam.

        For v2, the resolved switch progress includes the lead time.

        Args:
            name (:obj:`str`): Behavior name.
            action_client (:class:`~rclpy.client.Client`): Robot command client.
            action_goal (:obj:`dict`): Policy command payload with its skill ID.
            timeout (:obj:`float` or callable): Command timeout in seconds.
            robot_name (:obj:`str` or None): Optional robot namespace for commands and blackboard keys.
            end_handover (:obj:`dict` or None): V1 motion and seam thresholds from the skill facts.
            early_retreat (:obj:`bool`): Permit the next motion before the policy reaches a terminal state.
            switch (:obj:`dict` or None): V2 switch settings with the resolved dispatch progress.
        """
        super(MOVEBYPOLICY, self).__init__(
            name=name,
            action_client=action_client,
            action_goal=action_goal,
            timeout=timeout,
            robot_name=robot_name,
        )

        self.end_handover = dict(end_handover) if end_handover else None
        self.early_retreat = bool(early_retreat)
        self.switch = dict(switch) if switch else None

        # Track whether this episode has reported progress below its dispatch floor.
        self._seen_below_floor = False

        # Match streamed policy status by goal ID on the mixer slots.

        self.logger.debug("%s.__init__()" % self.__class__.__name__)

    #: Only a failure status from the plain channel can finish this policy step.
    CHANNEL_FAILURES = (
        GoalStatus.STATUS_ABORTED,
        GoalStatus.STATUS_CANCELING,
        GoalStatus.STATUS_CANCELED,
    )

    def current_goal_status(self):
        """Read this policy's status by goal ID.

        Prefer the terminal ledger, then the active mixer slot. Use the matched
        plain channel only for failures and cancellation.
        """
        terminal = self.terminal_status()
        if terminal is not None:
            return terminal
        slot = self._owning_slot()
        if slot is not None:
            return self._read(self.slot_keys[slot]["goal_status"])
        channel = self._owning_channel()
        if channel is not None:
            status = self._read(self.channel_keys[channel]["goal_status"])
            return status if status in self.CHANNEL_FAILURES else None
        # Leave the step waiting when no status source matches its goal ID.
        return None

    def dispatch_floor(self):
        """Return the next-motion dispatch floor, or None when no floor is declared.

        Use the resolved v2 switch progress. Otherwise, use still_from or the
        skill's handover threshold.
        """
        switch = getattr(self, "switch", None)
        if switch:
            return float(switch["dispatch_progress"])
        declared = getattr(self, "end_handover", None)
        if not declared:
            return None
        floor = declared.get("still_from")
        if floor is None:
            floor = declared.get("progress_threshold")
        return None if floor is None else float(floor)

    def ready_for_successor(self, threshold, dispatch_on_start=False):
        """Allow the successor after success or a permitted early retreat.

        Time-based v2 policies use the dispatch floor. Other policies also
        need an explicit handover signal. Ignore the generic early-dispatch flag.
        """
        if self.status == py_trees.common.Status.SUCCESS:
            return True
        if not self.early_retreat:
            return False
        floor = self.dispatch_floor()
        if floor is None:
            return False
        progress = self._observe_progress(floor)
        if progress is None:
            return False
        if progress < floor:
            return False
        if not getattr(self, "_seen_below_floor", False):
            # Require fresh progress because slot values can still describe the previous goal.
            return False
        if getattr(self, "switch", None):
            # A time-based v2 switch does not require a handover flag.
            return True
        # Require an explicit true signal for policies that publish handover readiness.
        return self.handover_ready() is True

    def _observe_progress(self, floor):
        """Observe whether this episode has reported progress below its dispatch floor.

        Update the latch on each tick, even when the parent is not polling readiness.
        """
        if floor is None:
            return None
        progress = self.current_progress()
        latch = (max(floor, LATCH_FLOOR) if getattr(self, "switch", None)
                 else floor)
        if progress is not None and progress < latch:
            self._seen_below_floor = True
        return progress

    def initialise(self):
        """A fresh episode has not been seen running yet."""
        super(MOVEBYPOLICY, self).initialise()
        self._seen_below_floor = False

    def update(self):
        """
        Send the policy command and wait for the matching goal status.

        Returns:
            :class:`~py_trees.common.Status`: behaviour status.
        """
        self.logger.debug("%s.update()" % self.__class__.__name__)

        self._observe_progress(self.dispatch_floor())

        if self.cmd_req is None:
            self.feedback_message = "no action client, did you call setup() on your tree?"
            return py_trees.common.Status.FAILURE

        if not self.sent_goal:
            self.goal_uuid_des = np.random.randint(0, 255, size=16, dtype=np.uint8)
            cmd_str = json.dumps(
                {
                    "action_type": "moveByPolicy",
                    "goal": self.action_goal,
                    "uuid": self.goal_uuid_des.tolist(),
                    "timeout": self.timeout,
                    "enable_wait": False,
                }
            )
            req = StringGoalStatus.Request(data=cmd_str)
            self.future = self.cmd_req.call_async(req)

            self.sent_goal = True
            self.feedback_message = "Sending a policy goal"
            return py_trees.common.Status.RUNNING

        # Use the motion watchdog while waiting for policy status.
        if self.current_goal_id() is None:
            return self.still_waiting()

        if not self.goal_matches_blackboard():
            return self.still_waiting()

        status = self.current_goal_status()
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.feedback_message = "SUCCESSFUL"
            self.logger.debug("%s.update()[%s->%s][%s]" % \
                                  (self.__class__.__name__, \
                                   self.status, \
                                   py_trees.common.Status.SUCCESS, \
                                   self.feedback_message))
            return py_trees.common.Status.SUCCESS

        if status in [
            GoalStatus.STATUS_ABORTED,
            GoalStatus.STATUS_CANCELING,
            GoalStatus.STATUS_CANCELED,
        ]:
            self.feedback_message = "FAILURE"
            self.logger.debug("%s.update()[%s->%s][%s]" % \
                                  (self.__class__.__name__, \
                                   self.status, \
                                   py_trees.common.Status.FAILURE, \
                                   self.feedback_message))
            return py_trees.common.Status.FAILURE

        self.feedback_message = "running"
        return self.still_waiting()

    def make_command(self, uuid=None, enable_wait=False):
        """
        Export this policy execution as a complex action client command dictionary.
        """
        # Encode policy execution for MoveBlend composition.
        return self._make_command(
            "moveByPolicy", self.action_goal, uuid=uuid, enable_wait=enable_wait,
        )


def create_subtree(action_client, step_goal, **kwargs):
    """Create the subtree for one policy step.

    Wrap the policy in MoveBlend so its parent can read progress and readiness.

    Args:
        action_client (:class:`~rclpy.client.Client`): Client used to dispatch the policy.
        step_goal (:obj:`dict`): Policy command payload, including skill_id and optional timeout.
        kwargs: Optional robot_name, end_handover, early_retreat, and switch settings.

    Returns:
        :class:`~py_trees.behaviour.Behaviour`: Root of the policy subtree.
    """
    root = MoveBlend(
        name="Policy",
        threshold_param=OVERLAP_THRESHOLD_PARAM,
        dispatch_param=OVERLAP_DISPATCH_ON_START_PARAM,
        progress_threshold=1.0,
        # Give the policy wrapper the same arm as its child for chain validation.
        robot_name=kwargs.get("robot_name"),
    )
    run_policy = MOVEBYPOLICY(
        name="MoveByPolicy",
        action_client=action_client,
        action_goal=step_goal,
        timeout=float(step_goal.get("timeout", 5.0)),
        robot_name=kwargs.get("robot_name"),
        # Use skill handover settings when the step permits early retreat.
        end_handover=kwargs.get("end_handover"),
        early_retreat=kwargs.get("early_retreat", False),
        switch=kwargs.get("switch"),
    )
    root.add_child(run_policy)
    return root
