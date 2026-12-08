import json

import numpy as np
import py_trees
from action_msgs.msg import GoalStatus

from riro_srvs.srv import StringGoalStatus

from . import Policy


# Both arms share one policy status topic and one blackboard namespace.
DUAL_NAMESPACE = "dual"


class MOVEBYPOLICYDUAL(Policy.MOVEBYPOLICY):
    """Execute one policy for both arms using the supplied command client.

    Read goal status from the tree's shared dual blackboard namespace.
    """

    def __init__(self, name, action_client, action_goal=None, timeout=5.0, robot_name=None):
        """Configure the shared dual-arm policy behavior.

        Args:
            name (:obj:`str`): Behavior name.
            action_client (:class:`~rclpy.client.Client`): Client used to dispatch the dual-arm policy.
            action_goal (:obj:`dict`): Policy command payload.
            timeout (:obj:`float`): Command timeout in seconds.
            robot_name (:obj:`str` or None): Optional robot namespace passed to the base behavior.
        """
        super(MOVEBYPOLICYDUAL, self).__init__(
            name=name,
            action_client=action_client,
            action_goal=action_goal,
            timeout=timeout,
            robot_name=robot_name,
        )

        # Read the status from the tree's shared dual namespace.
        self.blackboard = self.attach_blackboard_client(
            name=self.name,
            namespace=DUAL_NAMESPACE,
        )
        self.blackboard.register_key(
            key=self.goal_id_key,
            access=py_trees.common.Access.READ,
        )
        self.blackboard.register_key(
            key=self.goal_status_key,
            access=py_trees.common.Access.READ,
        )
        self.logger.debug("%s.__init__()" % self.__class__.__name__)


def create_subtree(action_client, step_goal, **kwargs):
    """
    Create a dual-arm policy execution subtree for one grounding step.

    Args:
        action_client (:class:`~rclpy.client.Client`): dual command client.
        step_goal (:obj:`dict`): policy command payload (``skill_id`` + ``timeout``).

    Returns:
       :class:`~py_trees.behaviour.Behaviour`: subtree root
    """
    root = py_trees.composites.Sequence(name="PolicyDual", memory=True)
    run_policy = MOVEBYPOLICYDUAL(
        name="MoveByPolicyDual",
        action_client=action_client,
        action_goal=step_goal,
        timeout=float(step_goal.get("timeout", 5.0)),
        robot_name=kwargs.get("robot_name"),
    )
    root.add_child(run_policy)
    return root
