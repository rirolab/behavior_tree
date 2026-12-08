"""Build a behavior subtree from a chain file.

Resolve the steps against the active robot and skill configuration. Dispatch
commands in file order and report the result when the chain ends.
"""

import copy
import json
import os
import sys
import time

import geometry_msgs.msg
import py_trees
import std_msgs.msg as std_msgs

from . import base_job
from behavior_tree.utils.arm_trace import ArmTrace
from behavior_tree.utils import skill_registry_utils
from behavior_tree.utils.skill_registry_utils import skill_facts, skill_init_pose
from behavior_tree.utils.validation_utils import StepValidationResult
from behavior_tree.subtrees import Gripper, MoveJoint, MovePose, Policy
from behavior_tree.subtrees.MoveBlend import MoveBlend


def _import_chain_spec():
    """Import chain_spec from the install or the source checkout."""
    try:
        import chain_spec                                      # noqa: F401
    except ImportError:
        here = os.path.dirname(os.path.abspath(__file__))
        # .../src/behaviors/behavior_tree/behavior_tree/jobs
        src = os.path.abspath(os.path.join(here, *([os.pardir] * 4)))
        pkg = os.path.join(src, "utils", "chain_spec")
        if pkg not in sys.path:
            sys.path.insert(0, pkg)
        import chain_spec                                      # noqa: F401
    return chain_spec


chain_spec = _import_chain_spec()


class ChainJobError(RuntimeError):
    """Describe a chain the current deployment cannot run."""

    def __init__(self, message, task=None, steps=0):
        super(ChainJobError, self).__init__(message)
        self.task = task
        self.steps = steps


def _task_of(path):
    """Use the filename when a refused chain has no parsed task name."""
    return os.path.splitext(os.path.basename(str(path or "")))[0] or "unknown"


# Check the requested composition against the running mixer configuration.
COMPOSITION_PARAM = "mixer_composition"

# Read the dispatch rule once per chain.
DISPATCH_PARAM = "chain_dispatch_on_start"
POLICY_REGISTRY_PARAM = "policy_registry"

# Require a retreat threshold after an early-retreating policy when enabled.
REQUIRE_RETREAT_PARAM = "chain_require_retreat_threshold"

# The arm client divides joint and straight-motion timeouts by timeout_scale.
PACING_PARAMS = (("chain_timeout", 4.0),
                 ("chain_speed", None),
                 ("chain_gripper_speed", 0.4),
                 ("chain_min_step", 1.0))
TIMEOUT_SCALE_PARAM = "timeout_scale"
DEFAULT_TIMEOUT_SCALE = 0.5

# Hybrid pacing uses the arm's hand speed, joint cap, and duration floor.
# Deployments allow only joint pacing unless they opt in to hybrid pacing.
HYBRID_PARAMS = (("chain_hand_speed", 0.20),
                 ("chain_joint_speed_cap", 0.8),
                 ("chain_min_duration", 1.0))
PACING_ALLOWED_PARAM = "chain_pacing_allowed"
DEFAULT_PACING_ALLOWED = ("joint",)
# Ask the arm client whether its planner supports hybrid pacing.
PACING_SERVICE = "arm_client/pacing"
PACING_SERVICE_TIMEOUT = 3.0


def _claim_for(step):
    """Return the step's optional claim fields for the motion request."""
    claim = {}
    if step.get("threshold") is not None:
        claim["claim_progress_threshold"] = float(step["threshold"])
    # Send a gripper ramp only when the step supplies a gripper target.
    if step.get("gripper") is not None:
        if step.get("ramp") is not None:
            claim["passthrough_ramp"] = float(step["ramp"])
        elif step.get("ramp_fraction") is not None:
            claim["passthrough_ramp_fraction"] = float(step["ramp_fraction"])
    # Attach the outgoing seam to the gripper step that grants it.
    if step.get("out_at") is not None:
        claim["claim_out_at"] = float(step["out_at"])
    return claim or None


def _is_v2(entry):
    """Report whether the skill facts came from a v2 manifest."""
    return isinstance(entry, dict) and entry.get("kind") == "v2"


class PlanFromPolicy(object):
    """Resolve the predecessor's policy goal ID when the successor is sent."""

    def __init__(self, policy, at_s, skill_id, digest):
        self.policy = policy
        self.at_s = float(at_s)
        self.skill_id = skill_id
        self.digest = digest

    def __call__(self):
        goal = getattr(self.policy, "goal_uuid_des", None)
        if goal is None:
            return None
        return {"goal": [int(b) for b in list(goal)], "at_s": self.at_s,
                "skill": self.skill_id, "manifest": self.digest}


def _v2_switch(entry, step):
    """Read the v2 switch time from the manifest or a validated step override."""
    manifest = entry.get("manifest")
    if not hasattr(manifest, "switch"):
        raise ValueError(
            "[{}] is a v2 skill and the tree has no manifest for it: its facts "
            "came from policy_manager's get_skill, which a v2 switch cannot be "
            "built from. Give the tree the stack's policy registry "
            "(`policy_registry`)".format(entry.get("id")))
    return manifest.switch(at_s=step.get("switch_at_s"))


def _claim_after_policy(claim, step, previous, facts, policy=None):
    """Resolve the claim for a step that follows a policy.

    A v1 successor plans from the measured arm. Its explicit threshold takes
    precedence over the policy's handover threshold. A v2 successor plans
    from the policy window at its switch time.
    """
    if previous is None or previous["kind"] != "policy":
        return claim
    entry = facts.get(previous["skill_id"])
    if _is_v2(entry):
        # Plan from the v2 policy window rather than the measured arm.
        if not previous.get("early_retreat") or not step.get(
                "early_retreat", True):
            return claim
        switch = _v2_switch(entry, previous)
        claim = dict(claim or {})
        claim["claim_progress_threshold"] = float(switch["progress"])
        claim.pop("plan_from_arm", None)
        claim["plan_from_policy"] = PlanFromPolicy(
            policy, switch["at_s"], previous["skill_id"], entry.get("digest"))
        return claim
    handover = (entry or {}).get("end_handover") or {}
    threshold = handover.get("progress_threshold")
    if step.get("threshold_explicit") and step.get("threshold") is not None:
        threshold = float(step["threshold"])
    if threshold is not None and step.get("early_retreat", True):
        claim = dict(claim or {})
        claim["claim_progress_threshold"] = float(threshold)
        claim["plan_from_arm"] = True
    return claim


def _inline_pose(values):
    """The seven numbers a straight step states -> the `Pose` MOVES carries.

    Inline rather than through the blackboard: a chain file's pose is written
    down and has no producer to read it from. `behavior_to_pose_goal` already
    takes a `Pose` object for exactly this case.
    """
    pose = geometry_msgs.msg.Pose()
    pose.position.x = float(values[0])
    pose.position.y = float(values[1])
    pose.position.z = float(values[2])
    pose.orientation.x = float(values[3])
    pose.orientation.y = float(values[4])
    pose.orientation.z = float(values[5])
    pose.orientation.w = float(values[6])
    return pose


def chain_timeouts(resolved, args, scale, origin, gripper_origin, trace=None):
    """Return the request timeout for each resolved step in file order.

    Scale joint and straight-motion durations by timeout_scale. The gripper
    client takes unscaled seconds. Policy steps keep their own timeout.
    Measure the origin at dispatch if the preceding step has no joint endpoint.
    """
    timings = chain_spec.schedule_with_speeds(
        resolved, origin, gripper_origin, args, scale)
    out = []
    for step, (duration, _reason, measured) in zip(resolved, timings):
        if step["kind"] == "straight":
            # Measure the joint origin at dispatch after a Cartesian step.
            out.append(float(step["duration"]) * scale)
        elif step["kind"] != "prim":
            out.append(None)
        elif measured:
            out.append(_measured_timeout(step, args, scale, trace))
        elif step.get("gripper_only"):
            out.append(duration)
        else:
            out.append(duration * scale)
    return out


def chain_hybrid(resolved, profile, scale, origin, gripper_origin,
                 trace=None, fixed=4.0):
    """Return the request timeouts and pace fields for a hybrid chain.

    Arm steps carry a scaled joint-cap fallback. The planner applies the pace
    fields using its own origin. After an unknown endpoint, measure the origin
    and jaw term at dispatch. Straight and jaw-only steps have no pace fields.
    """
    timings = chain_spec.schedule_hybrid(
        resolved, origin, gripper_origin, profile, scale)
    timeouts, paces = [], []
    for step, (duration, _reason, measured, pace) in zip(resolved, timings):
        if step["kind"] == "policy":
            timeouts.append(None)
            paces.append(None)
        elif pace is None and step["kind"] == "straight":
            timeouts.append(float(step["duration"]) * scale)
            paces.append(None)
        elif pace is None:
            # Gripper-only: seconds, not scaled (see `chain_timeouts`).
            timeouts.append(duration)
            paces.append(None)
        elif measured:
            timeout, grip = _measured_hybrid(step, pace, scale, trace, fixed)
            timeouts.append(timeout)
            fields = chain_spec.pace_fields(pace, 0.0)
            fields["pace_grip_duration"] = grip
            paces.append(fields)
        else:
            timeouts.append(duration * scale)
            paces.append(chain_spec.pace_fields(pace, pace["grip_duration"]))
    return timeouts, paces


def _measured_hybrid(step, pace, scale, trace, fixed):
    """Build the timeout and jaw-term callbacks for a measured hybrid step."""
    target = step.get("target")

    def jaw():
        grip = None if trace is None else trace.current_gripper()
        if step.get("gripper") is None or grip is None:
            return None
        return abs(step["gripper"] - grip)

    def timeout():
        try:
            here = None if trace is None else trace.current_config()
            if target is not None and (here is None
                                       or len(here) != len(target)):
                return float(fixed)
            value, _why = chain_spec.hybrid_fallback(
                here if target is not None else None, target, jaw(), pace)
            return value * scale
        except Exception:
            return float(fixed)

    def grip_duration():
        try:
            return chain_spec.gripper_duration(jaw(), pace["gripper_speed"])
        except Exception:
            return 0.0

    return timeout, grip_duration


def _stamps(child, attribute):
    """Every `attribute` a behaviour or its descendants carries, non-None.

    A step is one behaviour or a subtree of them -- a policy step is a wrapper
    around its motion -- so the step's own instants are the instants of the
    motions inside it.
    """
    try:
        nodes = list(child.iterate())
    except Exception:
        nodes = [child]
    return [value for value in (getattr(n, attribute, None) for n in nodes)
            if value is not None]


def _first_stamp(child, attribute):
    """The earliest of them: when this step STARTED doing whatever it does."""
    found = _stamps(child, attribute)
    return min(found) if found else None


def _last_stamp(child, attribute):
    """The latest of them: when the whole step was done with it."""
    found = _stamps(child, attribute)
    return max(found) if found else None


def _measured_timeout(step, args, scale, trace):
    """Compute the next step's timeout from the arm pose at dispatch."""
    fixed = float(args.timeout)

    def resolve():
        try:
            return _paced()
        except Exception:
            # Use the fixed timeout if dispatch-time pacing cannot be computed.
            return fixed

    def _paced():
        here = None if trace is None else trace.current_config()
        if here is None or len(here) != len(step["target"]):
            # Use the fixed timeout when the measured pose is missing or has the wrong width.
            return fixed
        grip = None if trace is None else trace.current_gripper()
        local = args
        speed = step.get("speed")
        if speed is not None and speed != args.speed:
            local = copy.copy(args)
            local.speed = speed
        distance = max(abs(a - b) for a, b in zip(here, step["target"]))
        jaw = (abs(step["gripper"] - grip)
               if step["gripper"] is not None and grip is not None else None)
        duration, _why = chain_spec.step_duration(distance, jaw, local, scale)
        return duration * scale

    return resolve


def build_children(resolved, action_client, policy_action_client,
                   robot_name=None, timeout=4.0, facts=None, timeouts=None,
                   paces=None):
    """Build one behavior for each resolved step.

    Args:
        resolved (:obj:`list`): Resolved chain steps in file order.
        action_client (:class:`~rclpy.client.Client`): Arm command client.
        policy_action_client (:class:`~rclpy.client.Client` or None): Command client for policy steps.
        robot_name (:obj:`str` or None): Robot namespace for status lookup.
        timeout (:obj:`float`): Default request timeout in seconds.
        facts (:obj:`dict` or None): Policy skill facts keyed by skill ID.
        timeouts (:obj:`list` or None): Optional request timeouts or dispatch-time callbacks.
        paces (:obj:`list` or None): Optional hybrid pacing fields indexed by step.

    Returns:
        :obj:`list`: Behavior subtrees in chain order.
    """
    facts = facts or {}
    children = []
    previous = None
    policy = None  # Track the preceding policy behavior for the next step.
    for index, step in enumerate(resolved):
        # Use the paced timeout when available. Policies use their own timeout.
        paced = None if timeouts is None else timeouts[index]
        step_timeout = timeout if paced is None else paced
        pace = None if paces is None else paces[index]
        if step["kind"] == "policy":
            skill_id = step["skill_id"]
            entry = facts.get(skill_id)
            handover = (entry or {}).get("end_handover")
            goal = {"skill_id": skill_id, "timeout": timeout}
            switch = None
            if _is_v2(entry):
                # Pass the manifest digest and the resolved switch settings to the runner.
                goal["manifest"] = entry.get("digest")
                if step.get("switch_at_s") is not None:
                    goal["switch_at_s"] = float(step["switch_at_s"])
                switch = _v2_switch(entry, step)
                handover = None
            # Send the step's threshold with the policy request.
            if step.get("threshold") is not None:
                goal["claim_progress_threshold"] = float(step["threshold"])
            child = Policy.create_subtree(
                policy_action_client,
                goal,
                robot_name=robot_name,
                end_handover=handover,
                early_retreat=bool(step.get("early_retreat")),
                switch=switch,
            )
            child.name = step["label"]
            policy = child.children[0] if child.children else None
        elif step["gripper_only"]:
            # Dispatch the gripper step with its own claim and unscaled timeout.
            # Use the next step's threshold for the seam out of the gripper step.
            child = Gripper.GOTO(
                name=step["label"], action_client=action_client,
                action_goal=step["gripper"], timeout=step_timeout,
                robot_name=robot_name, claim=_claim_for(step),
                enable_wait=False)
        elif step["kind"] == "straight":
            # Send the Cartesian line with the same claim fields as a joint motion.
            child = MovePose.MOVES(
                name=step["label"], action_client=action_client,
                action_goal={"pose": _inline_pose(step["pose"])},
                # Omit an unspecified gripper target to maintain the current grip.
                gripper=step.get("gripper"),
                # Use the step's filter size. A size of 1 leaves the line ends unrounded.
                filter_size=step.get("filter_size"),
                timeout=step_timeout, robot_name=robot_name,
                claim=_with_pace(_claim_after_policy(
                    _claim_for(step), step, previous, facts, policy=policy),
                    pace))
        else:
            claim = _with_pace(_claim_after_policy(
                _claim_for(step), step, previous, facts, policy=policy), pace)
            child = MoveJoint.MOVEJ(
                name=step["label"], action_client=action_client,
                action_goal=list(step["target"]),
                # Omit the gripper target when the step has no jaw command.
                gripper=step.get("gripper"),
                timeout=step_timeout, robot_name=robot_name, claim=claim)
        children.append(child)
        previous = step
    return children


_PACING_CLIENT = {}


def _ask_pacing(robot_name, timeout=PACING_SERVICE_TIMEOUT):
    """Query the arm client's pacing service on a separate ROS node."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_srvs.srv import Trigger

    if not rclpy.ok():
        return False, "rclpy is not initialised"
    service = ("/{}/{}".format(robot_name, PACING_SERVICE) if robot_name
               else PACING_SERVICE)
    node = _PACING_CLIENT.get("node")
    if node is None:
        node = rclpy.create_node("chain_pacing_client")
        _PACING_CLIENT["node"] = node
    clients = _PACING_CLIENT.setdefault("clients", {})
    client = clients.get(service)
    if client is None:
        client = node.create_client(Trigger, service)
        clients[service] = client
    if not client.wait_for_service(timeout_sec=timeout):
        return False, "no {} -- an arm client from before hybrid " \
            "pacing".format(service)
    future = client.call_async(Trigger.Request())
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin_until_future_complete(future, timeout_sec=timeout)
    finally:
        executor.remove_node(node)
    if not future.done() or future.result() is None:
        return False, "{} did not answer in {:.0f} s".format(service, timeout)
    answer = future.result()
    return bool(answer.success), str(answer.message)


def _with_pace(claim, pace):
    """Add hybrid pace fields to the claim when the step has them."""
    if not pace:
        return claim
    merged = dict(claim or {})
    merged.update(pace)
    return merged


def build_chain_root(resolved, action_client, policy_action_client,
                     robot_name=None, timeout=4.0, facts=None, name="Chain",
                     timeouts=None, dispatch_on_start=True, paces=None):
    """Build a MoveBlend for the complete chain.

    Use the run's dispatch rule throughout the chain. A disabled rule waits
    for each step's terminal before sending the next step.
    """
    root = MoveBlend(name=name, progress_threshold=1.0,
                     dispatch_on_start=bool(dispatch_on_start),
                     robot_name=robot_name)
    root.add_children(build_children(
        resolved, action_client, policy_action_client,
        robot_name=robot_name, timeout=timeout, facts=facts,
        timeouts=timeouts, paces=paces))
    return root


class Move(base_job.BaseJob):
    """Build a subtree from a chain file for one robot.

    A chain grounding step uses primitive_action set to chain and supplies chain_file.

    The optional side field chooses the side used to resolve poses in the file.
    """

    def __init__(self, node):
        super(Move, self).__init__(node)
        self.init_blackboard_parameters()
        # Declare the run's dispatch rule for launch files and live parameter writes.
        try:
            if not node.has_parameter(DISPATCH_PARAM):
                node.declare_parameter(DISPATCH_PARAM, True)
        except Exception:
            # A node without the parameter API uses the default dispatch rule.
            pass
        # Declare the optional v2 policy registry path.
        try:
            if not node.has_parameter(POLICY_REGISTRY_PARAM):
                node.declare_parameter(POLICY_REGISTRY_PARAM, "")
        except Exception:
            pass
        # Store chain details for post_tick result reporting.
        self._task = None
        self._steps = 0
        self._started_at = None
        self._reported = False
        self._gripper_in_file = False
        # Use the configured open target to identify the gripper release.
        self._gripper_open = None
        self._root = None
        self._resolved = []
        self._timeouts = None
        self._pacing = None
        self._trace = None
        # Subscribe at setup so the first goal can read the current arm pose.
        self._traces = {}
        for robot_name in (getattr(node, "robot_names", None) or [None]):
            trace = self.build_trace(robot_name)
            if trace is not None:
                self._traces[robot_name] = trace
        # Record each v2 runner's switch event by goal ID for the result.
        self._switches = {}
        self._switch_subs = []
        for robot_name in (getattr(node, "robot_names", None) or []):
            self._subscribe_switch(robot_name)

    def _subscribe_switch(self, robot_name):
        try:
            from rclpy.qos import (QoSDurabilityPolicy, QoSProfile,
                                   QoSReliabilityPolicy)
            from std_msgs.msg import String
            topic = "/{}/policy_runner/switch".format(robot_name)
            self._switch_subs.append(self._node.create_subscription(
                String, topic, self._on_switch,
                QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE,
                           durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)))
        except Exception:
            # Skip switch events when the node has no subscription API.
            pass

    def _on_switch(self, msg):
        try:
            info = json.loads(msg.data)
            self._switches[str(info["goal"])] = info
        except Exception:
            pass

    def switch_fields(self, root):
        """`(switch_s, switch_at)` lists for the RESULT line, or `(None,
        None)` when no early-retreating v2 policy is in the chain."""
        if root is None:
            return None, None
        declared, actual = [], []
        for index, step in enumerate(self._resolved):
            if step["kind"] != "policy" or not step.get("early_retreat"):
                continue
            child = root.children[index] if index < len(root.children) else None
            behaviour = (child.children[0] if child is not None
                         and getattr(child, "children", None) else None)
            switch = getattr(behaviour, "switch", None)
            if not switch:
                continue
            declared.append(switch["at_s"])
            goal = getattr(behaviour, "goal_uuid_des", None)
            info = None if goal is None else self._switches.get(
                "".join("{:02x}".format(int(b) & 0xff) for b in list(goal)))
            actual.append(None if info is None else info.get("actual_s"))
        if not declared:
            return None, None
        return declared, actual

    # ------------------------------------------------------------------
    # Goal handling

    def acceptable_step(self, step):
        """Check whether this job can handle the chain step.

        Args:
            step (:obj:`dict`): One step from the grounding plan.

        Returns:
            :obj:`bool`: Whether the action is chain and the robot count is valid.
        """
        if step.get("primitive_action") != "chain":
            return False
        if not self.check_robot_count(step, num_robot_required=1):
            return False
        return True

    def validate_step(self, step):
        """Check that a chain step supplies a file.

        Args:
            step (:obj:`dict`): One step from the grounding plan.

        Returns:
            :class:`StepValidationResult`: Accept, reject, or ignore the step for this job.
        """
        if not self.acceptable_step(step):
            return StepValidationResult.NOT_APPLICABLE
        if bool(step.get("chain_file")):
            return StepValidationResult.ACCEPT_GOAL
        return StepValidationResult.REJECT_GOAL

    def incoming(self, msg):
        """Store a grounding plan that contains a chain step.

        Args:
            msg (:class:`~std_msgs.msg.String`): Grounding message with a JSON plan in data.
        """
        if self.goal:
            self._node.get_logger().error(
                "chain_job: rejecting new goal, previous still in the pipeline")
            return
        grounding = json.loads(msg.data)["params"]
        for i in range(len(grounding.keys())):
            step = grounding.get(str(i + 1))
            if step is None:
                continue
            if self.acceptable_step(step):
                self.goal = grounding
                break

    # ------------------------------------------------------------------
    # The deployment's own numbers

    def limits_for(self, robot_name):
        """`(limits, width)` for `chain_spec.load`, from `bt_config`.

        Stated as three flat lists rather than one nested one because ROS 2
        parameters have no nested arrays; `position_limit` in the mixer's yaml
        is the same information in the shape that file can hold. Required: a
        chain file is checked against the bounds the deployment enforces, and
        this tree holds no table of its own.
        """
        lower = self._read_optional_config(robot_name, "joint_limit_lower")
        upper = self._read_optional_config(robot_name, "joint_limit_upper")
        if not lower or not upper:
            raise ChainJobError(
                "chain_job: {} states no joint_limit_lower/joint_limit_upper. "
                "A chain file is validated against this robot's own bounds, "
                "and there is no default -- a built-in table would check an "
                "FR3 pose against another arm's limits.".format(
                    robot_name or "the tree"))
        if len(lower) != len(upper):
            raise ChainJobError(
                "chain_job: {} states {} lower joint limits and {} upper "
                "ones".format(robot_name or "the tree", len(lower), len(upper)))
        limits = [(float(lo), float(hi)) for lo, hi in zip(lower, upper)]
        # An unset gripper limit means the arm has no gripper column.
        width = self._read_optional_config(robot_name, "gripper_limit")
        width = tuple(float(v) for v in width) if width else None
        return limits, width

    def pacing_for(self, robot_name):
        """Read this arm's pacing inputs and request timeout scale."""
        values = {}
        for key, fallback in PACING_PARAMS:
            value = self._read_optional_config(robot_name, key)
            # An unset chain_speed uses a fixed timeout.
            values[key] = fallback if value is None else float(value)
        args = chain_spec.PacingArgs(
            timeout=values["chain_timeout"],
            speed=values["chain_speed"],
            gripper_speed=values["chain_gripper_speed"],
            min_step=values["chain_min_step"])
        scale = self._read_optional_config(robot_name, TIMEOUT_SCALE_PARAM)
        if scale is None:
            # Warn when using the default arm-client timeout scale.
            self._node.get_logger().warning(
                "chain_job: {} states no {}; pacing this chain at {} , which "
                "is what the arm client's own parameter defaults to. A "
                "deployment configured for another scale plans every step at "
                "the wrong length.".format(robot_name or "the tree",
                                           TIMEOUT_SCALE_PARAM,
                                           DEFAULT_TIMEOUT_SCALE))
            scale = DEFAULT_TIMEOUT_SCALE
        scale = float(scale)
        if scale <= 0.0:
            raise ChainJobError(
                "chain_job: {} is {}; the arm client divides by it, so it must "
                "be positive.".format(TIMEOUT_SCALE_PARAM, scale))
        return args, scale

    def hybrid_for(self, robot_name, args):
        """Build this arm's hybrid pacing profile from its configured limits."""
        values = {}
        for key, fallback in HYBRID_PARAMS:
            value = self._read_optional_config(robot_name, key)
            values[key] = fallback if value is None else value
        cap = values["chain_joint_speed_cap"]
        cap = ([float(c) for c in cap] if isinstance(cap, (list, tuple))
               else float(cap))
        try:
            return chain_spec.HybridProfile(
                hand_speed=float(values["chain_hand_speed"]), joint_cap=cap,
                min_duration=float(values["chain_min_duration"]),
                gripper_speed=args.gripper_speed, min_step=args.min_step)
        except ValueError as err:
            raise ChainJobError("chain_job: {}: {}".format(
                robot_name or "the tree", err))

    def pacing_allowed(self, robot_name):
        """Read the pacing modes allowed by this deployment. Default to joint pacing."""
        value = self._read_optional_config(robot_name, PACING_ALLOWED_PARAM)
        if value is None:
            return list(DEFAULT_PACING_ALLOWED)
        if isinstance(value, str):
            value = [part.strip() for part in value.split(",")]
        return [str(v) for v in value if str(v)]

    # The arm client's answer, swappable: a unit test states it, a run asks.
    _pacing_answer = staticmethod(_ask_pacing)

    def check_pacing(self, spec, robot_name):
        """Reject hybrid pacing unless the deployment and arm client both allow it."""
        mode = chain_spec.pacing_of(spec)
        if mode == chain_spec.PACING_JOINT:
            return
        allowed = self.pacing_allowed(robot_name)
        if mode not in allowed:
            raise ChainJobError(
                "chain_job: the file asks for `pacing: {}` and this "
                "deployment allows {} ({} of {}). A hybrid file runs only "
                "where the gates passed; that deployment says so in its "
                "config.".format(mode, allowed, PACING_ALLOWED_PARAM,
                                 robot_name or "the tree"),
                task=spec.get("task"), steps=len(spec["steps"]))
        yes, said = self._pacing_answer(robot_name)
        if not yes:
            raise ChainJobError(
                "chain_job: the file asks for `pacing: {}` and {}'s arm "
                "client does not confirm it with its trajectory_manager: {}. "
                "An older planner would plan every arm step at the "
                "request's fallback timeout instead.".format(
                    mode, robot_name or "the tree", said),
                task=spec.get("task"), steps=len(spec["steps"]))
        self._node.get_logger().info(
            "chain_job: pacing {} confirmed by the arm client: {}".format(
                mode, said))

    def joints_for(self, robot_name):
        """`(chain joints, gripper joint or None)` for this arm, or `(None, None)`.

        The names the mixer composes, in the mixer's order -- the same source
        the joint limits come from. Needed to read the arm at all: a pose
        assembled out of `/joint_states` by position would be whichever arm the
        publisher happened to list first.
        """
        joints = self._read_optional_config(robot_name, "chain_joints")
        gripper = self._read_optional_config(robot_name, "gripper_joint")
        if not joints:
            return None, None
        return [str(j) for j in joints], (str(gripper) if gripper else None)

    def build_trace(self, robot_name):
        """This arm's `ArmTrace`, or None when it declares no joint names.

        The commanded gripper comes from the arm's own mixer, whose node name
        this tree already spells out to push its threshold
        (`multi_dynamic_behavior_tree`), and the measured one from the robot.
        An arm with no `chain_joints` gets none, and the run then answers
        `unknown` rather than a verdict nobody recorded.
        """
        joints, gripper_joint = self.joints_for(robot_name)
        if not joints:
            return None
        namespace = "/{}".format(robot_name) if robot_name else ""
        return ArmTrace(
            self._node, joints, gripper_joint,
            command_topic="{}/overlap_mixer/command_state".format(namespace))

    def mixer_composition(self):
        """Read the configured mixer composition, or None if it is unavailable."""
        try:
            value = self._node.get_parameter(COMPOSITION_PARAM).value
        except Exception:
            return None
        return None if value in (None, "") else str(value)

    def dispatch_on_start(self):
        """Read the run's chain_dispatch_on_start parameter. Default to true."""
        try:
            value = self._node.get_parameter(DISPATCH_PARAM).value
        except Exception:
            return True
        if value is None:
            return True
        if isinstance(value, str):
            return value.strip().lower() not in ("0", "false", "no", "off", "")
        return bool(value)

    def require_retreat_threshold(self, robot_name):
        """Whether this arm refuses a retreat that names no threshold. False
        unless its config says so (`REQUIRE_RETREAT_PARAM`).

        A string is read the way `dispatch_on_start` reads one, since a value
        set from a shell can arrive as one and `bool("false")` is True.
        """
        value = self._read_optional_config(robot_name, REQUIRE_RETREAT_PARAM)
        if value is None:
            return False
        if isinstance(value, str):
            return value.strip().lower() in ("1", "true", "yes", "on")
        return bool(value)

    def check_composition(self, spec):
        """Reject a chain whose composition differs from the configured mixer."""
        wanted = (spec.get("defaults") or {}).get("composition")
        if wanted is None:
            return
        running = self.mixer_composition()
        if running is None:
            # Use the file's composition if the deployment provides no mixer setting.
            self._node.get_logger().warning(
                "chain_job: the file asks for composition '{}' and this tree "
                "cannot see the mixer's ({} unset); running anyway"
                .format(wanted, COMPOSITION_PARAM))
            return
        if str(wanted) != running:
            raise ChainJobError(
                "chain_job: the file asks for composition '{}' and the mixer "
                "is running '{}'. The composition decides what a seam is, so "
                "this run would measure neither. Set the mixer's composition, "
                "or change the file.".format(wanted, running))

    # ------------------------------------------------------------------
    # Build

    def load_chain(self, path, robot_name, side="r"):
        """Load and validate a chain against the robot and policy configuration.

        Args:
            path (:obj:`str`): Path to the chain YAML.
            robot_name (:obj:`str` or None): Robot namespace to read limits and pacing settings from.
            side (:obj:`str`): Side used to resolve poses in the chain.

        Returns:
            A tuple with the parsed specification, resolved steps, and facts keyed by skill ID.
        """
        limits, width = self.limits_for(robot_name)
        # Read v2 skill facts from the configured policy registry.
        skill_registry_utils.configure_from_node(self._node)
        spec = chain_spec.load(
            path, side, limits, width,
            require_retreat_threshold=self.require_retreat_threshold(
                robot_name),
            v2_skills=skill_registry_utils.v2_skill_ids())
        if "dispatch_on_start" in (spec.get("defaults") or {}):
            # Read the run's dispatch rule and reject overrides in the chain file.
            raise ChainJobError(
                "chain_job: `defaults.dispatch_on_start` is not a chain file's "
                "to set. A chain is dispatched early, always -- what the file "
                "decides is each step's threshold, which is the seam.")
        self.check_composition(spec)
        self.check_pacing(spec, robot_name)

        facts, init_poses = {}, {}
        for skill_id in chain_spec.skill_ids(spec):
            entry = skill_facts(skill_id)
            facts[skill_id] = entry if isinstance(entry, dict) else None
            if _is_v2(entry) and entry.get("error"):
                raise ChainJobError(
                    "chain_job: [{}] is a v2 skill whose manifest does not "
                    "load: {}".format(skill_id, entry["error"]),
                    task=spec.get("task"), steps=len(spec["steps"]))
            pose = skill_init_pose(skill_id, arm_dof=len(limits))
            if pose is not None:
                init_poses[skill_id] = pose
        self.check_v2_steps(spec, facts)
        try:
            resolved = chain_spec.resolve(spec, init_poses)
        except chain_spec.ChainSpecError as err:
            # Attach the parsed task and step count to resolution errors for reporting.
            err.task = spec.get("task")
            err.steps = len(spec["steps"])
            raise
        return spec, resolved, facts

    def check_v2_steps(self, spec, facts):
        """Check that v2 switches stay within the episode and permit early retreat.

        A v2 switch supplies the seam instead of the following step's threshold.
        Only v2 skills can override the switch time.
        """
        steps = spec["steps"]
        for index, step in enumerate(steps):
            if step["type"] != "policy":
                continue
            entry = facts.get(step["skill_id"])
            if not _is_v2(entry):
                if step.get("switch_at_s") is not None:
                    raise ChainJobError(
                        "chain_job: step '{}' sets switch_at_s, and [{}] is a "
                        "v1 skill with no manifest to override".format(
                            step["name"], step["skill_id"]),
                        task=spec.get("task"), steps=len(steps))
                continue
            try:
                switch = _v2_switch(entry, step)
            except Exception as err:
                raise ChainJobError(
                    "chain_job: step '{}': {}".format(step["name"], err),
                    task=spec.get("task"), steps=len(steps))
            if step.get("early_retreat") and not switch["early_retreat"]:
                raise ChainJobError(
                    "chain_job: step '{}' runs [{}] with early_retreat: true, and "
                    "its manifest says switch.early_retreat: false -- its "
                    "switch at {:.2f} s is declared, not measured. Run it with "
                    "early_retreat: false until it is.".format(
                        step["name"], step["skill_id"], switch["at_s"]),
                    task=spec.get("task"), steps=len(steps))
            following = steps[index + 1] if index + 1 < len(steps) else None
            if (step.get("early_retreat") and following is not None
                    and following.get("threshold_explicit")):
                self._node.get_logger().warning(
                    "chain_job: step '{}' follows the early-retreating v2 policy "
                    "'{}' and writes threshold: {}. The switch is the manifest's "
                    "at_s ({:.2f} s = {:.3f} of the episode{}); drop threshold: "
                    "{} (chain-migrate). Not read now, refused from C5.".format(
                        following["name"], step["name"],
                        following.get("threshold"), switch["at_s"],
                        switch["progress"],
                        ", the chain's switch_at_s" if switch["source"] == "chain"
                        else "", following.get("threshold")))

    def create_root(self, action_client, idx="1", goal=std_msgs.Empty(),
                    robot_name=None, **kwargs):
        """Build the MoveBlend subtree for one chain request.

        Validate the file, robot limits, and policy skills before dispatching a motion.

        Args:
            action_client (:class:`~rclpy.client.Client`): Arm command client.
            idx (:obj:`str`): Key of the step in goal.
            goal (:obj:`dict`): Grounding plan keyed by step index.
            robot_name (:obj:`str` or None): Robot namespace for commands and blackboard keys.
            kwargs: policy_action_client is required if the chain contains a policy step.

        Returns:
            :class:`~py_trees.behaviour.Behaviour` or None if this job does not build the step.
        """
        step = goal[idx]
        if not self.acceptable_step(step):
            return None
        policy_action_client = kwargs.get("policy_action_client")
        path = step.get("chain_file")
        side = step.get("side") or ("l" if "left" in (robot_name or "") else "r")
        try:
            spec, resolved, facts = self.load_chain(path, robot_name, side)
        except (chain_spec.ChainSpecError, ChainJobError) as err:
            # Report invalid input before dispatching any step.
            self.refuse_chain(
                "### the chain file cannot be run as written:\n###   {}"
                .format(err),
                task=getattr(err, "task", None) or _task_of(path),
                steps=getattr(err, "steps", 0))
            return None
        undescribed = [s["skill_id"] for s in resolved
                       if s["kind"] == "policy" and not facts.get(s["skill_id"])]
        if undescribed or (any(s["kind"] == "policy" for s in resolved)
                           and policy_action_client is None):
            # Refuse a policy step without skill facts before planning arm motions.
            self.refuse_chain(
                "### the chain file cannot be run as written:\n"
                "###   {}: no container describes {} -- this deployment serves "
                "no such skill. A stack launched with `with_policy:=false` "
                "brings up no policy_manager and no container, so the goal "
                "would be sent and never answered, and the step's episode "
                "length and `end_handover` are unknown. Bring up the policy "
                "side for this skill, or take the policy step out."
                .format(path, ", ".join(undescribed) or "its policy step"),
                task=spec.get("task"), steps=len(resolved))
            return None

        # Print the chain description before inserting the subtree.
        dispatch_on_start = self.dispatch_on_start()
        # Include the resolved pacing parameters for a hybrid chain.
        self._pacing = chain_spec.pacing_of(spec)
        profile = None
        if self._pacing == chain_spec.PACING_HYBRID:
            args, scale = self.pacing_for(robot_name)
            try:
                profile = self.hybrid_for(robot_name, args)
            except ChainJobError as err:
                self.refuse_chain(
                    "### the chain file cannot be run as written:\n###   {}"
                    .format(err), task=spec.get("task"), steps=len(resolved))
                return None
            table = chain_spec.describe(spec, resolved, profile)
        else:
            table = chain_spec.describe(spec, resolved)
        if not dispatch_on_start:
            head, _, rest = table.partition("\n")
            table = "{}   dispatch after the terminal (sequential baseline)\n{}" \
                .format(head, rest)
            # Log the dispatch rule used by this chain.
            self._node.get_logger().info(
                "chain_job: dispatch after the terminal "
                "(chain_dispatch_on_start=false): step N+1 is dispatched only "
                "after step N's terminal, so every seam pays its planning "
                "dwell -- the sequential baseline")
        print(table)
        sys.stdout.flush()
        # Report the resolved handover threshold for the retreat.
        for index, step in enumerate(resolved):
            previous = resolved[index - 1] if index else None
            if (previous is None or previous["kind"] != "policy"
                    or not previous.get("early_retreat")
                    or step.get("threshold_explicit")
                    or _is_v2(facts.get(previous["skill_id"]))):
                continue
            handover = (facts.get(previous["skill_id"]) or {}).get(
                "end_handover") or {}
            if handover.get("progress_threshold") is None:
                continue
            self._node.get_logger().warning(
                "chain_job: '{}' follows the early-retreating policy '{}' and "
                "states no threshold of its own; its seam opens at {:.2f} of "
                "'{}' (the container's end_handover.progress_threshold), "
                "however early it is dispatched. Write `threshold:` on the "
                "step to choose it.".format(
                    step["label"], previous["label"],
                    float(handover["progress_threshold"]), previous["label"]))

        self._task = spec["task"]
        self._steps = len(resolved)
        self._started_at = time.time()
        self._reported = False
        self._gripper_in_file = any(s.get("gripper") is not None
                                    for s in resolved)
        gripper_open = (spec.get("defaults") or {}).get("gripper_open")
        self._gripper_open = (None if gripper_open is None
                              else float(gripper_open))

        # Use the shared pacing calculation for the chain's timeouts.
        trace = self._traces.get(robot_name)
        if profile is None:
            args, scale = self.pacing_for(robot_name)
        origin = None if trace is None else trace.current_config()
        # Reject a pose of the wrong width before measuring joint travel.
        width = next((len(s["target"]) for s in resolved
                      if s.get("target") is not None), None)
        if origin is not None and width is not None and len(origin) != width:
            self._node.get_logger().warning(
                "chain_job: this arm reports {} joints and this file's steps "
                "name {}; pacing the first step from the file instead"
                .format(len(origin), width))
            origin = None
        if origin is None:
            # Measure the first step from the arm's current pose when available.
            first = next((s["target"] for s in resolved
                          if s.get("target") is not None), None)
            origin = list(first) if first is not None else []
            self._node.get_logger().warning(
                "chain_job: nothing has reported this arm's joints yet, so "
                "the first step is paced from its own target. Every later "
                "step chains off the one before it and is unaffected.")
        paces = None
        if profile is not None:
            # Send the fallback timeout and let the planner apply the pace fields.
            try:
                self._timeouts, paces = chain_hybrid(
                    resolved, profile, scale, origin,
                    None if trace is None else trace.current_gripper(),
                    trace=trace, fixed=args.timeout)
            except ValueError as err:
                # A step that asks for more cap than the profile's.
                self.refuse_chain(
                    "### the chain file cannot be run as written:\n###   {}"
                    .format(err), task=spec.get("task"), steps=len(resolved))
                return None
        else:
            self._timeouts = chain_timeouts(
                resolved, args, scale, origin,
                None if trace is None else trace.current_gripper(),
                trace=trace)
        self._trace = trace
        self._resolved = resolved

        self._root = build_chain_root(
            resolved, action_client, policy_action_client,
            robot_name=robot_name, facts=facts, name=spec["task"],
            timeouts=self._timeouts, dispatch_on_start=dispatch_on_start,
            paces=paces)
        return self._root

    # ------------------------------------------------------------------
    # Result

    def jaw_window(self, root):
        """Return the transport start, end, and release step for result reporting.

        Start at the final policy's completion. Use the commanded jaw trace to
        find the opening time, or use the release step's dispatch time if needed.
        Identify the release from the grip and open positions when they are known.
        """
        last = next((i for i in range(len(self._resolved) - 1, -1, -1)
                     if self._resolved[i]["kind"] == "policy"), None)
        if last is None:
            # No policy, so no transport: nothing carried anything anywhere.
            return None, None, None
        policy = root.children[last]
        start = _last_stamp(policy, "finished_at") \
            or _first_stamp(policy, "dispatched_at")
        if start is None:
            return None, None, None
        commanded = ([] if self._trace is None
                     else self._trace.commanded_gripper())
        open_value = self._gripper_open
        if open_value is None:
            began = _first_stamp(policy, "dispatched_at")
            if began is not None:
                open_value = chain_spec.command_at(commanded, began)
        later = list(range(last + 1, len(self._resolved)))
        which = chain_spec.releasing_step(
            [self._resolved[i].get("gripper") for i in later],
            chain_spec.command_at(commanded, start), open_value)
        end = chain_spec.release_start(commanded, start, open_value)
        released_at = None
        if which is not None:
            release = later[which]
            sent = _first_stamp(root.children[release], "dispatched_at")
            if sent is not None:
                # Dispatched, so it is what let go -- whenever it was sent.
                released_at = self._resolved[release]["label"]
                if end is None and sent > start:
                    end = sent
            return start, end, released_at
        for index in later:
            if self._resolved[index].get("gripper") is None:
                continue
            sent = _first_stamp(root.children[index], "dispatched_at")
            if sent is not None and sent > start:
                released_at = self._resolved[index]["label"]
                if end is None:
                    end = sent
                break
        return start, end, released_at

    def jaw_verdict(self, root):
        """Return the held verdict, jaw gap, and release step for the result line.

        Report n/a without a gripper command and unknown without a usable trace.
        """
        if not self._gripper_in_file:
            return "n/a", None, None
        if self._trace is None:
            return None, None, None
        start, end, released_at = self.jaw_window(root)
        if start is None:
            return None, None, None
        held, gap = chain_spec.jaws_held(
            self._trace.commanded_gripper(), self._trace.measured_gripper(),
            (start, end if end is not None else self._trace.now()))
        return held, gap, released_at

    def refuse_chain(self, message, task=None, steps=0):
        """Log the refusal and emit one result line for a chain that cannot run."""
        self._node.get_logger().error(message)
        # Report a refused chain only once.
        self._reported = True
        self._root = None
        line = chain_spec.run_result(task or "unknown", 0, int(steps or 0),
                                     None, None, None, 0.0)
        print(line)
        sys.stdout.flush()
        return line

    def post_tick(self):
        """Print the result once after the chain succeeds or fails.

        Returns:
            The formatted result line, or None while the chain is running or already reported.
        """
        root = self._root
        if root is None or self._reported:
            return None
        if root.status not in (py_trees.common.Status.SUCCESS,
                               py_trees.common.Status.FAILURE):
            return None
        self._reported = True
        done = sum(1 for child in root.children
                   if child.status == py_trees.common.Status.SUCCESS)
        try:
            held, gap, released_at = self.jaw_verdict(root)
        except Exception as exc:
            # Report the chain result even when the gripper verdict is unknown.
            self._node.get_logger().warning(
                "chain_job: the jaw verdict could not be taken [{}]".format(exc))
            held, gap, released_at = None, None, None
        switch_s, switch_at = self.switch_fields(root)
        line = chain_spec.run_result(
            self._task, done, self._steps, held, gap, released_at,
            time.time() - (self._started_at or time.time()),
            switch_s=switch_s, switch_at=switch_at,
            pacing=getattr(self, "_pacing", None))
        print(line)
        sys.stdout.flush()
        return line
