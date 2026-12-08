import json

import py_trees
import std_msgs.msg as std_msgs

from . import base_job
from behavior_tree.subtrees import MoveParallel, Policy
from behavior_tree.utils.parameter_utils import make_string_list
from behavior_tree.utils.validation_utils import StepValidationResult


# Robots a parallel-policy step must name (order-insensitive).
PARALLEL_ARM_ROBOTS = {"left_arm", "right_arm"}


class Move(base_job.BaseJob):
    """Run one independent policy per arm in parallel.

    A parallel_policy_execute step names left_arm and right_arm. Each arm's
    object supplies its skill_id and can set a timeout.
    """

    def __init__(self, node):
        super(Move, self).__init__(node)

    def acceptable_step(self, step):
        """Check whether this job handles a parallel_policy_execute step.

        Args:
            step (:obj:`dict`): One step from the grounding plan.

        Returns:
            :obj:`bool`: Whether the action and two-robot requirement match.
        """
        if step.get("primitive_action") != "parallel_policy_execute":
            return False
        elif not self.check_robot_count(step, num_robot_required=2):
            return False
        else:
            return True

    def _robot_skill_id(self, step, robot_name):
        """Read a robot's policy skill_id from its per-arm block, or None."""
        robot_block = step.get(robot_name) or {}
        skill_id = robot_block.get("skill_id")
        return skill_id if bool(skill_id) else None

    def validate_step(self, step):
        """Validate the policy inputs and robot assignments.

        Supply both arm names and a skill_id in each arm's settings.

        Args:
            step (:obj:`dict`): One step from the grounding plan.

        Returns:
            :class:`StepValidationResult`: Accept, reject, or ignore the step for this job.
        """
        # Ignore steps that are not parallel policy executions.
        if step.get("primitive_action") != "parallel_policy_execute":
            return StepValidationResult.NOT_APPLICABLE

        # Require a skill ID for each of the two requested arms.
        robot_names = make_string_list(step.get("robot", []))
        if set(robot_names) != PARALLEL_ARM_ROBOTS:
            return StepValidationResult.REJECT_GOAL
        for robot_name in robot_names:
            if self._robot_skill_id(step, robot_name) is None:
                return StepValidationResult.REJECT_GOAL

        return StepValidationResult.ACCEPT_GOAL

    def incoming(self, msg):
        """Store the plan when this job can handle a step and no goal is pending.

        Args:
            msg (:class:`~std_msgs.msg.String`): Grounding message with a JSON plan in data.
        """
        if self.goal:
            self._node.get_logger().error(
                "parallel_policy_job: rejecting new goal, previous still in the pipeline"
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
        """Build one policy behavior per arm and run them in parallel.

        Args:
            action_client (:obj:`dict`): Per-arm clients passed by the multi-robot tree.
            idx (:obj:`str`): Key of the step in goal.
            goal (:obj:`dict`): Grounding plan keyed by step index.
            robot_names (:obj:`list` or None): Robot names supplied by the multi-robot tree.
            kwargs: policy_action_client holds the shared policy command client.

        Returns:
            :class:`~py_trees.behaviour.Behaviour` or None if this job does not build the step.
        """
        if not self.acceptable_step(goal[idx]):
            return None

        # Send both goals through the supplied policy command client.
        policy_action_client = kwargs.get("policy_action_client")
        if policy_action_client is None:
            self._node.get_logger().error(
                "parallel_policy_job: no policy_action_client provided, cannot build subtree"
            )
            return None

        step = goal[idx]
        grounded_robot_names = make_string_list(step.get("robot", []))

        run_policy_parallel = MoveParallel.MoveParallel(name="RunPolicyParallel")
        for robot_name in grounded_robot_names:
            skill_id = self._robot_skill_id(step, robot_name)
            if skill_id is None:
                self._node.get_logger().error(
                    f"parallel_policy_job: missing skill_id for robot [{robot_name}]"
                )
                return None

            robot_block = step.get(robot_name) or {}
            timeout = float(robot_block.get("timeout", step.get("timeout_sec", 30.0)))
            run_policy = Policy.MOVEBYPOLICY(
                name=f"{robot_name}_MoveByPolicy",
                action_client=policy_action_client,
                action_goal={"skill_id": skill_id, "timeout": timeout},
                timeout=timeout,
                robot_name=robot_name,
            )
            run_policy_parallel.add_child(run_policy)

        return run_policy_parallel
