import ast
import copy, sys
import py_trees, py_trees_ros
import rclpy
from rclpy.node import Node
import threading
import json

import std_msgs.msg as std_msgs
from behavior_tree.utils.parameter_utils import make_string_list
from behavior_tree.utils.validation_utils import StepValidationResult

BLACKBOARD_PARAMETER_BLACKLIST = [
    "use_sim_time",
    "default_snapshot_stream",
    "default_snapshot_period",
    "default_snapshot_blackboard_data",
    "default_snapshot_blackboard_activity",
    "setup_timeout",
]

##############################################################################
# Behaviours
##############################################################################


class BaseJob(object):
    """Base class for a job that builds a behavior subtree from a grounding plan."""

    def __init__(self, node):
        """Subscribe to grounding requests for this job.

        Args:
            node (:class:`~rclpy.node.Node`): Tree node that owns the subscription.
        """
        self._node: Node = node
        self._grounding_channel = "symbol_grounding"

        self._subscriber = self._node.create_subscription(std_msgs.String, \
                                                          self._grounding_channel,
                                                          self.receive_grounding, 10)
        self._goal = None
        self._lock = threading.Lock()

        self.blackboard = py_trees.blackboard.Client()

    def check_grounding(self, step, num_robot_required):
        """Check robot names and the required robot count.

        Args:
            step (:obj:`dict`): One step from the grounding plan.
            num_robot_required (:obj:`int`): Number of robots needed for the job.

        Returns:
            :obj:`bool`: Whether the robot assignment is valid.
        """

        bt_robot_names = getattr(self._node, "robot_names", [])
        grounding_robot_names = make_string_list(step.get("robot"))

        # Case: single-tree node without configured robot names.
        # TODO: consider multi_dynamic_behavior_trees with no robot names
        if not bt_robot_names:
            return True

        # Case: one configured robot in BT
        if len(bt_robot_names) == 1:

            # Case: A missing robot field is accepted in grounding msg if a single robot is configured.
            # If the robot field is present, it must match the configured robot.
            if num_robot_required == 1:
                if not grounding_robot_names:
                    return True
                else:
                    return (
                        len(grounding_robot_names) == 1
                        and grounding_robot_names[0] == bt_robot_names[0]
                    )

            # Case: A multi-robot job requires multiple robots in BT.
            else:
                return False

        # Case: multiple configured robots in BT
        else:
            # Case: multi-robot tree requires the grounding step.
            if not grounding_robot_names:
                return False

            # Case: single-robot job in a multi-robot tree accepts one robot if it matches one of the configured robots.
            if num_robot_required == 1:
                return len(grounding_robot_names) == 1 and grounding_robot_names[0] in bt_robot_names

            # Case: multi-robot job in a multi-robot tree
            else:
                # Case: reject grounding if it contains robots not in the tree configuration.
                if not set(grounding_robot_names).issubset(set(bt_robot_names)):
                    return False

                # Case: multi-robot job requires the expected number of robots.
                return len(grounding_robot_names) == num_robot_required

    def check_robot_count(self, step, num_robot_required):
        """Check the number of robots requested for this step.

        The tree checks robot names separately.

        Args:
            step (:obj:`dict`): One step from the grounding plan.
            num_robot_required (:obj:`int`): Number of robots needed for the job.

        Returns:
            :obj:`bool`: Whether the request has the required count.
        """
        bt_robot_names = getattr(self._node, "robot_names", [])
        grounding_robot_names = make_string_list(step.get("robot"))

        # Allow a missing robot field when the job and tree each use one robot.
        if not grounding_robot_names:
            return num_robot_required == 1 and len(bt_robot_names) <= 1

        # Single-robot jobs accept exactly one requested robot.
        if num_robot_required == 1:
            return len(grounding_robot_names) == 1

        # Multi-robot jobs accept the expected number of requested robots.
        return len(grounding_robot_names) == num_robot_required

    def validate_step(self, step):
        """
        Validate whether one step should reject the whole goal for this job.

        Returns:
            :class:`StepValidationResult`: validation outcome for this job.
        """
        return StepValidationResult.NOT_APPLICABLE

    def acceptable_step(self, step):
        """
        Check whether this job can register one grounding step.

        Subclasses should override this to keep the incoming-goal filter and the
        subtree-build filter aligned.
        """
        return False

    def init_blackboard_parameters(self):
        """
        Write node parameters to the blackboard namespaces used by this job.
        """
        all_parameters = self._node.get_parameters_by_prefix("")
        parameter_names = all_parameters.keys()
        robot_names = getattr(self._node, "robot_names", [])

        # Set up global parameters in the global blackboard namespace.
        global_blackboard = py_trees.blackboard.Client()
        global_parameter_keys = {
            parameter_name
            for parameter_name in parameter_names
            if "." not in parameter_name
            and parameter_name not in BLACKBOARD_PARAMETER_BLACKLIST
        }
        for key in sorted(global_parameter_keys):
            global_blackboard.register_key(key=key, access=py_trees.common.Access.WRITE)
            global_blackboard.set(
                key,
                all_parameters[key].value,
            )

        # Set up parameters for each robot namespace.
        for robot_name in robot_names:
            blackboard = py_trees.blackboard.Client(namespace=robot_name)
            robot_parameters = self._node.get_parameters_by_prefix(robot_name)
            parameter_keys = {
                key
                for key in robot_parameters.keys()
                if key not in BLACKBOARD_PARAMETER_BLACKLIST
            }
            for key in sorted(parameter_keys):
                blackboard.register_key(key=key, access=py_trees.common.Access.WRITE)
                blackboard.set(
                    key,
                    robot_parameters[key].value,
                )

    def _read_optional_config(self, robot_name, key):
        """Read an optional parameter from the robot's blackboard.

        Args:
            robot_name (:obj:`str` or None): Robot namespace, or None for the global namespace.
            key (:obj:`str`): Blackboard key to read.

        Returns:
            The parameter value, or None if the key is absent or unset.
        """
        blackboard = py_trees.blackboard.Client(namespace=robot_name)
        blackboard.register_key(key=key, access=py_trees.common.Access.READ)
        try:
            value = blackboard.get(key)
        except KeyError:
            return None
        if value is None:
            return None
        if isinstance(value, str):
            # Read YAML list values encoded as strings with literal_eval.
            try:
                value = ast.literal_eval(value)
            except (ValueError, SyntaxError):
                pass
        return value

    @property
    def goal(self):
        """Read the pending goal under its lock."""
        with self._lock:
            g = copy.copy(self._goal) or self._goal
        return g

    @goal.setter
    def goal(self, value):
        """Update the pending goal under its lock."""
        with self._lock:
            self._goal = value

    def receive_grounding(self, msg):
        # Filter before dispatch so job-specific incoming overrides cannot replay retries.
        if "request_id" not in json.loads(msg.data):
            self.incoming(msg)

    def incoming(self, msg):
        """Store a nonempty grounding plan when no goal is pending.

        Args:
            msg (:class:`~std_msgs.msg.String`): Grounding message with a JSON plan in data.
        """
        if self.goal:
            self._node.get_logger().error("JOB: rejecting new goal, previous still in the pipeline")
        else:
            grounding = json.loads(msg.data)['params']
            for i in range(len(grounding.keys())):
                self.goal = grounding
                break

    @staticmethod
    def create_root(node, action_client, idx="1", goal=std_msgs.Empty(), **kwargs):
        """Build the subtree for one grounding step.

        Args:
            node (:class:`~rclpy.node.Node`): Tree node that owns the job.
            action_client (:class:`~rclpy.client.Client`): Robot command client.
            idx (:obj:`str`): Key of the requested step.
            goal (:obj:`dict`): Grounding plan keyed by step index.

        Returns:
            :class:`~py_trees.behaviour.Behaviour` or None if this job does not build the step.
        """
        return None
