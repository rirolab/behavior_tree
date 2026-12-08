import json

import py_trees
import py_trees.console as console
import std_msgs.msg as std_msgs

from . import base_job
from behavior_tree.utils.validation_utils import StepValidationResult
from behavior_tree.subtrees import Policy


class Move(base_job.BaseJob):
    """Build the subtree for a single-arm policy step."""

    def __init__(self, node):
        super(Move, self).__init__(node)

    def acceptable_step(self, step):
        """Check whether this job handles the policy execution step.

        Args:
            step (:obj:`dict`): One step from the grounding plan.

        Returns:
            :obj:`bool`: Whether the action and robot count match this job.
        """
        # Check if the primitive action is policy_execute
        if step.get("primitive_action") != "policy_execute":
            return False

        # Check if the step has the number of robots required for this job
        elif not self.check_robot_count(step, num_robot_required=1):
            return False

        else:
            return True

    def validate_step(self, step):
        """Validate the policy execution step.

        The policy_execute step needs a skill_id.

        Args:
            step (:obj:`dict`): One step from the grounding plan.

        Returns:
            :class:`StepValidationResult`: Accept, reject, or ignore the step for this job.
        """
        # Check if the step has the required parameters for policy execution
        if self.acceptable_step(step):
            if bool(step.get("skill_id")):
                return StepValidationResult.ACCEPT_GOAL
            else:
                return StepValidationResult.REJECT_GOAL
        else:
            return StepValidationResult.NOT_APPLICABLE

    def incoming(self, msg):
        """Store the plan if it contains a step for this job and no goal is pending.

        Args:
            msg (:class:`~std_msgs.msg.String`): Grounding message with a JSON plan in data.
        """
        if self.goal:
            self._node.get_logger().error("policy_job: rejecting new goal, previous still in the pipeline")
        else:
            grounding = json.loads(msg.data)["params"]
            for i in range(len(grounding.keys())):
                step = grounding.get(str(i + 1))
                if step is None:
                    continue
                if self.acceptable_step(step):
                    self.goal = grounding
                    break

    def create_root(self, action_client, idx="1", goal=std_msgs.Empty(), robot_name=None, **kwargs):
        """Build a subtree for one policy execution step.

        The policy wrapper exposes its progress to the parent sequence.

        Args:
            action_client (:class:`~rclpy.client.Client`): Arm command client passed by the job interface.
            idx (:obj:`str`): Key of the step in goal.
            goal (:obj:`dict`): Grounding plan keyed by step index.
            robot_name (:obj:`str` or None): Robot namespace for commands and blackboard keys.
            kwargs: policy_action_client holds the required policy command client.

        Returns:
            :class:`~py_trees.behaviour.Behaviour` or None if this job does not build the step.
        """
        # Check if the step is acceptable
        if not self.acceptable_step(goal[idx]):
            return None

        # Use the policy command client supplied by the tree.
        policy_action_client = kwargs.get("policy_action_client")
        if policy_action_client is None:
            self._node.get_logger().error(
                "policy_job: no policy_action_client provided, cannot build subtree"
            )
            return None

        # Use the shared policy subtree so the parent can read its progress.
        return Policy.create_subtree(
            policy_action_client, goal[idx], robot_name=robot_name
        )
