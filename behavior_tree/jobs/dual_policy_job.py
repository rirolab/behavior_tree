import json

import py_trees
import std_msgs.msg as std_msgs

from . import base_job
from behavior_tree.subtrees import PolicyDual
from behavior_tree.utils.parameter_utils import make_string_list
from behavior_tree.utils.validation_utils import StepValidationResult


# Robots a dual-arm policy step must name (order-insensitive).
DUAL_ARM_ROBOTS = {"left_arm", "right_arm"}


class Move(base_job.BaseJob):
    """Run one policy for both arms.

    A dual_policy_execute step names left_arm and right_arm, one policy_name,
    and an optional timeout_sec.
    """

    def __init__(self, node):
        super(Move, self).__init__(node)

    def acceptable_step(self, step):
        """Check whether this job handles a dual_policy_execute step.

        Args:
            step (:obj:`dict`): One step from the grounding plan.

        Returns:
            :obj:`bool`: Whether the action and two-robot requirement match.
        """
        # Check if the primitive action is dual_policy_execute
        if step.get("primitive_action") != "dual_policy_execute":
            return False

        # Check if the step has the number of robots required for this job
        elif not self.check_robot_count(step, num_robot_required=2):
            return False

        else:
            return True

    def validate_step(self, step):
        """Validate the policy inputs and robot assignments.

        Supply policy_name and both arm names.

        Args:
            step (:obj:`dict`): One step from the grounding plan.

        Returns:
            :class:`StepValidationResult`: Accept, reject, or ignore the step for this job.
        """
        # Ignore steps that are not dual policy executions.
        if step.get("primitive_action") != "dual_policy_execute":
            return StepValidationResult.NOT_APPLICABLE

        # Require a policy name and both arms for a dual-arm step.
        if bool(step.get("policy_name")) and (
            set(make_string_list(step.get("robot", []))) == DUAL_ARM_ROBOTS
        ):
            return StepValidationResult.ACCEPT_GOAL
        else:
            return StepValidationResult.REJECT_GOAL

    def incoming(self, msg):
        """Store the plan when this job can handle a step and no goal is pending.

        Args:
            msg (:class:`~std_msgs.msg.String`): Grounding message with a JSON plan in data.
        """
        if self.goal:
            self._node.get_logger().error(
                "dual_policy_job: rejecting new goal, previous still in the pipeline"
            )
        else:
            grounding = json.loads(msg.data)["params"]
            for i in range(len(grounding.keys())):
                step = grounding.get(str(i + 1))
                if step is None:
                    continue
                if self.acceptable_step(step):
                    self.goal = grounding
                    break

    def create_root(
        self,
        action_client,
        idx="1",
        goal=std_msgs.Empty(),
        robot_names=None,
        **kwargs,
    ):
        """Build one policy behavior for both arms.

        Args:
            action_client (:obj:`dict`): Per-arm clients passed by the multi-robot tree.
            idx (:obj:`str`): Key of the step in goal.
            goal (:obj:`dict`): Grounding plan keyed by step index.
            robot_names (:obj:`list` or None): Robot names supplied by the multi-robot tree.
            kwargs: policy_action_client holds the shared policy command client.

        Returns:
            :class:`~py_trees.behaviour.Behaviour` or None if this job does not build the step.
        """
        # Check if the step is acceptable
        if not self.acceptable_step(goal[idx]):
            return None

        # Send the dual-arm policy through the supplied policy command client.
        policy_action_client = kwargs.get("policy_action_client")
        if policy_action_client is None:
            self._node.get_logger().error(
                "dual_policy_job: no policy_action_client provided, cannot build subtree"
            )
            return None

        step = goal[idx]
        action_goal = {
            "skill_id": step["policy_name"],
            "timeout": step.get("timeout_sec", 30.0),
        }

        root = py_trees.composites.Sequence(name="PolicyDual", memory=True)
        run_policy = PolicyDual.MOVEBYPOLICYDUAL(
            name="MoveByPolicyDual",
            action_client=policy_action_client,
            action_goal=action_goal,
            timeout=float(step.get("timeout_sec", 30.0)),
            robot_name=None,
        )
        root.add_child(run_policy)
        return root
