import typing
import json
import time

import rclpy
from action_msgs.msg import GoalStatus
from riro_srvs.srv import StringGoalStatus

import py_trees
from py_trees_ros import exceptions, utilities
import py_trees.console as console

from behavior_tree.subtrees import Terminals2Blackboard
## from rclpy.callback_groups import ReentrantCallbackGroup

#: Set the status watchdog timeout in seconds. Non-positive values disable it.
STATUS_TIMEOUT_PARAM = "status_timeout"
STATUS_TIMEOUT_DEFAULT = 30.0


class MOVE(py_trees.behaviour.Behaviour):
    """
    Note that this behaviour will return with
    :attr:`~py_trees.common.Status.SUCCESS`. It will also send a clearing
    command to the robot if it is cancelled or interrupted by a higher
    priority behaviour.
    """

    def __init__(self, name, action_client, action_goal=None, timeout=1,
                 robot_name=None, goal_channel="arm", claim=None, wait_until_done=False):
        """Set up one motion command and its status sources.

        Args:
            name (:obj:`str`): Behavior name.
            action_client (:class:`~rclpy.client.Client`): Robot command client.
            action_goal: Target or payload for the motion.
            timeout (:obj:`float` or callable): Command timeout in seconds. Resolve callables at dispatch.
            robot_name (:obj:`str` or None): Optional robot namespace for commands and blackboard keys.
            goal_channel (:obj:`str` or None): Status channel. None looks for the goal on both arm and gripper.
            claim (:obj:`dict` or None): Mixer fields that override command defaults.
            wait_until_done (:obj:`bool`): Disable the elapsed-time watchdog when true.
        """
        super(MOVE, self).__init__(name=name)

        self.arm           = None
        self.robot_name    = robot_name
        self.goal_channel  = goal_channel
        self.action_goal   = action_goal
        self.claim         = dict(claim) if claim else None
        # Record dispatch and completion times for chain result reporting.
        self._sent_goal    = False
        self.dispatched_at = None
        self.finished_at   = None
        self.sent_goal     = False
        self.cmd_req       = action_client
        self.future        = None
        self.goal_uuid_des = None
        ## self.goal_id       = None
        ## self.goal_status   = None
        self.timeout       = timeout
        # Optionally await a terminal result without the subtree's elapsed-time watchdog.
        self.wait_until_done = wait_until_done
        # The ROS node is available after setup.
        self._node         = None

        # Without an explicit goal channel, look for the goal ID on arm and gripper.
        self.status_channels = ((self.goal_channel,) if self.goal_channel
                                else ("arm", "gripper"))

        # Streamed arm motions report status on mixer slot a or b.
        self.slot_channel = "arm" if "arm" in self.status_channels else None
        self.stream_slots = ("a", "b") if self.slot_channel else ()

        # Namespacing lets multi-robot trees keep goal state isolated per arm.
        self.blackboard = self.attach_blackboard_client(
            name=self.name,
            namespace=self.robot_name,
        )
        ## self.blackboard = py_trees.blackboard.Client()
        ## self.callback_group = ReentrantCallbackGroup()
        # Keep separate blackboard status keys for each command channel.
        self.channel_keys = {}
        for channel in self.status_channels:
            keys = {
                "goal_id": f"{channel}/goal_id",
                "goal_status": f"{channel}/goal_status",
            }
            self.channel_keys[channel] = keys
            for key in keys.values():
                self.blackboard.register_key(
                    key=key, access=py_trees.common.Access.READ)
        # Use the first channel as the fallback status source.
        first = self.status_channels[0]
        self.goal_id_key = self.channel_keys[first]["goal_id"]
        self.goal_status_key = self.channel_keys[first]["goal_status"]

        # Slot channels: goal_id, goal_status, and progress per slot.
        self.slot_keys = {}
        for slot in self.stream_slots:
            keys = {
                "goal_id": f"{self.slot_channel}/{slot}/goal_id",
                "goal_status": f"{self.slot_channel}/{slot}/goal_status",
                "progress": f"{self.slot_channel}/{slot}/progress",
                "handover": f"{self.slot_channel}/{slot}/handover",  # Optional producer flag.
            }
            self.slot_keys[slot] = keys
            for key in keys.values():
                self.blackboard.register_key(
                    key=key, access=py_trees.common.Access.READ)

        # Read terminal results by goal ID after a motion leaves its slot.
        self.terminals_key = "terminals"
        self.blackboard.register_key(key=self.terminals_key,
                                     access=py_trees.common.Access.READ)

        # Only motions eligible for overlap may start before their predecessor finishes.
        self.overlappable = bool(self.stream_slots)

    @property
    def sent_goal(self):
        """Whether this behaviour's request has gone out."""
        return self._sent_goal

    @sent_goal.setter
    def sent_goal(self, value):
        value = bool(value)
        if value and not self._sent_goal:
            self.dispatched_at = self.now()
            # Record the timeout resolved for this request for the watchdog budget.
            resolved = getattr(self, "_requested_timeout", None)
            if resolved is None and not callable(self.timeout):
                resolved = self.timeout
            try:
                self._timeout_at_dispatch = max(float(resolved), 0.0)
            except (TypeError, ValueError):
                self._timeout_at_dispatch = 0.0
            self._overdue_said = False
            # Start the silence timer when this goal ID first appears.
            self._matched = False
            self._heard = None
            self._heard_at = None
        self._sent_goal = value

    def now(self):
        """Return the ROS node's clock, or wall time before setup."""
        if self._node is None:
            return time.time()
        return self._node.get_clock().now().nanoseconds * 1e-9

    def requested_timeout(self):
        """Resolve the request timeout at dispatch and record it for the watchdog."""
        timeout = self.timeout
        value = timeout() if callable(timeout) else timeout
        self._requested_timeout = value
        return value

    def _make_command(self, action_type, goal, uuid=None, enable_wait=False, **kwargs):
        """Build the command dictionary for the complex action client.

        Args:
            action_type (:obj:`str`): Action client command name.
            goal: Goal payload in the format expected by the action.
            uuid: Optional goal ID for matching status messages.
            enable_wait (:obj:`bool`): Whether to request a blocking service response.
            kwargs: Extra command fields to apply before the mixer claim.

        Returns:
            :obj:`dict`: Command with its timeout, routing fields, and resolved claim.
        """
        # Preserve the routing fields needed by complex action client and trajectory_manager.
        command = {
            "action_type": action_type,
            "goal": goal,
            "timeout": self.requested_timeout(),
            "enable_wait": enable_wait,
        }
        # An omitted goal channel lets the action client select the route.
        if self.goal_channel is not None:
            command["goal_channel"] = self.goal_channel
        if uuid is not None:
            command["uuid"] = uuid
        if self.robot_name is not None:
            command["robot_name"] = self.robot_name
        command.update(kwargs)
        # Apply the step's claim after subclass defaults.
        if self.claim:
            # Resolve callable claim fields at dispatch. Omit fields that resolve to None.
            for key, value in self.claim.items():
                if callable(value):
                    value = value()
                    if value is None:
                        continue
                command[key] = value
        return command
        
    def setup(self, node):
        """ """
        # Read live motion parameters from the same node as MoveBlend.
        self._node = node
        # Declare the watchdog parameter once for all motion behaviors on the node.
        try:
            if not node.has_parameter(STATUS_TIMEOUT_PARAM):
                node.declare_parameter(STATUS_TIMEOUT_PARAM,
                                       STATUS_TIMEOUT_DEFAULT)
        except Exception:
            pass
        self.feedback_message = f"{self.name}: setup"
        ## self.node = node
        ## self.node.create_subscription(GoalStatus, 'arm_client/goal_status',
        ##                              self.goal_status_callback,
        ##                              10,
        ##                              callback_group=self.callback_group)


    def initialise(self):
        """ """
        self.logger.debug(f"{self.__class__.__name__}.initialise()")
        self.dispatched_at = None
        self.finished_at = None
        self._requested_timeout = None
        self._sent_goal = False
        self.sent_goal = False


    def update(self):
        """ """
        self.logger.debug("%s.update()" % self.__class__.__name__)
        self.sent_goal = True
        return py_trees.common.Status.SUCCESS

    def _read(self, key):
        try:
            return self.blackboard.get(key)
        except KeyError:
            return None

    # Check for a missing terminal result.

    def status_timeout(self):
        """`status_timeout` off the tree node, read live; the default without one."""
        # Use the default timeout before node setup.
        node = getattr(self, "_node", None)
        if node is None:
            return STATUS_TIMEOUT_DEFAULT
        try:
            return float(node.get_parameter(STATUS_TIMEOUT_PARAM).value)
        except Exception:
            return STATUS_TIMEOUT_DEFAULT

    def status_overdue(self):
        """Return the watchdog failure reason, or None while the goal can wait.

        Use the dispatch time until the goal ID appears. Then measure silence
        on the arm, so an armed goal can wait while its predecessor makes progress.
        """
        # Failure, cancellation, and external guards still use their normal status paths.
        if getattr(self, "wait_until_done", False):
            return None
        dispatched_at = getattr(self, "dispatched_at", None)
        if not self.sent_goal or dispatched_at is None:
            return None
        limit = self.status_timeout()
        if limit <= 0.0:
            return None
        now = self.now()
        if not getattr(self, "_matched", False) and self.goal_matches_blackboard():
            self._matched = True
        if getattr(self, "_matched", False):
            heard = self._activity()
            if getattr(self, "_heard_at", None) is None or \
                    heard != getattr(self, "_heard", None):
                self._heard, self._heard_at = heard, now
            silent = now - self._heard_at
            if silent <= limit:
                return None
            return ("no status or progress change for {:.1f} s since this goal "
                    "was last heard (status_timeout {:.1f} s); its last status "
                    "was {}".format(silent, limit, self.current_goal_status()))
        stated = getattr(self, "_timeout_at_dispatch", 0.0)
        waited = now - dispatched_at
        if waited <= limit + 2.0 * stated:
            return None
        return ("no terminal status {:.1f} s after the request "
                "(status_timeout {:.1f} s + 2 x its timeout {:.2f} s); no "
                "status carrying its goal id ever reached the tree"
                .format(waited, limit, stated))

    def _activity(self):
        """Read activity from this goal and all watched slots and channels."""
        def key(value):
            if value is None:
                return None
            try:
                return tuple(int(b) for b in value)
            except TypeError:
                return value
        slots = tuple(
            (key(self._read(keys["goal_id"])), self._read(keys["goal_status"]),
             self._read(keys["progress"]))
            for _slot, keys in sorted(self.slot_keys.items()))
        channels = tuple(
            (key(self._read(keys["goal_id"])), self._read(keys["goal_status"]))
            for _channel, keys in sorted(self.channel_keys.items()))
        return (self.current_goal_status(), self.current_progress(), slots,
                channels)

    def still_waiting(self):
        """Return RUNNING while waiting, or cancel once and return FAILURE on timeout."""
        reason = self.status_overdue()
        if reason is None:
            return py_trees.common.Status.RUNNING
        if not getattr(self, "_overdue_said", False):
            self._overdue_said = True
            message = "{}: {}".format(self.name, reason)
            self.logger.error(message)
            node = getattr(self, "_node", None)
            if node is not None:
                try:
                    node.get_logger().error(message)
                except Exception:
                    pass
            if self.cmd_req is not None:
                req = StringGoalStatus.Request()
                req.data = json.dumps({
                    "action_type": "cancel_goal",
                    "goal_channel": self.cancel_channel() or "arm",
                    "enable_wait": True})
                self.future = self.cmd_req.call_async(req)
        self.feedback_message = "FAILURE: " + reason
        return py_trees.common.Status.FAILURE

    def _uuid_matches(self, goal_id):
        if goal_id is None or self.goal_uuid_des is None:
            return False
        match = self.goal_uuid_des == goal_id
        return match.all() if hasattr(match, "all") else bool(match)

    def _owning_slot(self):
        """Find the mixer slot that carries this goal ID."""
        for slot in self.stream_slots:
            if self._uuid_matches(self._read(self.slot_keys[slot]["goal_id"])):
                return slot
        return None

    def _owning_channel(self):
        """Find the command channel that carries this goal ID."""
        for channel in self.status_channels:
            if self._uuid_matches(self._read(self.channel_keys[channel]["goal_id"])):
                return channel
        return None

    def terminal_status(self):
        """Read this goal's terminal from the ledger by UUID."""
        ledger = self._read(self.terminals_key)
        if not ledger:
            return None
        key = Terminals2Blackboard.uuid_hex(self.goal_uuid_des)
        return None if key is None else ledger.get(key)

    def current_goal_id(self):
        """Goal id for this behaviour: its own once the ledger has its
        terminal, else from its slot if streamed, else from whichever watched
        channel reports it, else whatever the first one holds."""
        if self.terminal_status() is not None:
            return self.goal_uuid_des
        slot = self._owning_slot()
        if slot is not None:
            return self._read(self.slot_keys[slot]["goal_id"])
        channel = self._owning_channel()
        if channel is not None:
            return self._read(self.channel_keys[channel]["goal_id"])
        return self._read(self.goal_id_key)

    def current_goal_status(self):
        """Read the goal status from the ledger, slot, or command channel.

        Check the ledger first. A released slot can retain an EXECUTING sample.

        Use the first channel's status when no goal ID matches.

        Returns:
            :obj:`int` or None: The reported goal status.
        """
        terminal = self.terminal_status()
        if terminal is not None:
            return terminal
        slot = self._owning_slot()
        if slot is not None:
            return self._read(self.slot_keys[slot]["goal_status"])
        channel = self._owning_channel()
        if channel is not None:
            return self._read(self.channel_keys[channel]["goal_status"])
        return self._read(self.goal_status_key)

    def cancel_channel(self):
        """Return the matched cancel channel, or the declared channel as fallback."""
        if self._owning_slot() is not None:
            return self.slot_channel
        channel = self._owning_channel()
        return channel if channel is not None else self.goal_channel

    def current_progress(self):
        """Read the streamed motion's progress, or None if no slot reports it."""
        slot = self._owning_slot()
        if slot is None:
            return None
        return self._read(self.slot_keys[slot]["progress"])

    def handover_ready(self):
        """Read the producer's handover flag, or None if it sends no flag."""
        slot = self._owning_slot()
        if slot is None:
            return None
        return self._read(self.slot_keys[slot]["handover"])

    def ready_for_successor(self, threshold, dispatch_on_start=False):
        """May the NEXT motion be dispatched now?

        The composite chaining motions asks this of the one that is running,
        instead of testing its progress itself. Two behaviours answer it
        differently and the difference is not a threshold:

          * a planned trajectory ends where it said it would, so its successor
            can be planned from its target at any time -- which is what
            `dispatch_on_start` buys, paying the plan's 0.2-0.44 s while this
            motion still runs.
          * a policy ends where it ends. A successor dispatched at progress > 0
            of a policy is planned from an arm nobody knows, so MOVEBYPOLICY
            overrides this and refuses until its container says the arm has
            stopped (`Policy.MOVEBYPOLICY.ready_for_successor`).

        The default is the test this replaced, unchanged: progress at or past
        the threshold, with a SUCCESS counting as 1.0 whatever the topics say.
        """
        if self.status == py_trees.common.Status.SUCCESS:
            return True
        progress = self.current_progress()
        if progress is None:
            return False
        if dispatch_on_start:
            return progress > 0.0
        return progress >= threshold

    def goal_matches_blackboard(self):
        """
        Check whether the sent goal id matches the blackboard goal id.

        Returns:
            :obj:`bool`: whether the current status belongs to this behaviour.
        """
        return self._uuid_matches(self.current_goal_id())

    def command_response_status(self):
        """
        Convert immediate complex action client failures into a behavior result.

        Returns:
            :class:`py_trees.common.Status` or :obj:`None` when status topics
            should continue deciding the command result.
        """
        # Wait until complex action client has replied.
        if self.future is None or not self.future.done():
            return None

        # Treat complex action client exceptions as behavior failures.
        try:
            response = self.future.result()
        except Exception as exc:
            self.feedback_message = f"command service failed: {exc}"
            return py_trees.common.Status.FAILURE

        # Ignore empty or non-terminal responses; goal status topics finish normal goals.
        goal_status = getattr(response, "goal_status", None)
        if goal_status is None:
            return None
        status = getattr(goal_status, "status", GoalStatus.STATUS_UNKNOWN)
        failure_statuses = [
            GoalStatus.STATUS_ABORTED,
            GoalStatus.STATUS_UNKNOWN,
            GoalStatus.STATUS_CANCELING,
            GoalStatus.STATUS_CANCELED,
        ]
        if status not in failure_statuses:
            return None

        # Match service response UUID to this behavior's requested goal.
        response_uuid = list(getattr(goal_status.goal_info.goal_id, "uuid", []))
        if self.goal_uuid_des is not None and response_uuid:
            if response_uuid != list(self.goal_uuid_des):
                return None
        elif self.goal_uuid_des is not None:
            return None

        # Fail immediately when complex action client rejected the controller goal.
        self.feedback_message = "FAILURE"
        return py_trees.common.Status.FAILURE

    
    def terminate(self, new_status):
        """Record terminal time and cancel a matching goal that is still active.

        Args:
            new_status (:class:`~py_trees.common.Status`): Status that ends this behavior's current run.
        """
        self.logger.debug("%s.terminate()" % self.__class__.__name__)
        # Record terminal time for the chain's transport window.
        if self.finished_at is None and new_status in (
                py_trees.common.Status.SUCCESS,
                py_trees.common.Status.FAILURE):
            self.finished_at = self.now()
        if self.current_goal_id() is None:
            self.feedback_message = "goal_id is not available"
            return py_trees.common.Status.SUCCESS
        
        status = self.current_goal_status()
        self.logger.debug(f"self.goal_status")
        # Skip cancellation when the watchdog has already sent it.
        if self.goal_matches_blackboard() and \
          not getattr(self, "_overdue_said", False) and \
          status in [
              GoalStatus.STATUS_ACCEPTED,
              GoalStatus.STATUS_EXECUTING,
          ]:
            req = StringGoalStatus.Request()
            # Cancel only the matched channel so other channels can finish.
            req.data = json.dumps({'action_type': 'cancel_goal',
                                   'goal_channel': self.cancel_channel(),
                                   'enable_wait': True})
            self.future = self.cmd_req.call_async( req )
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))            
        return py_trees.common.Status.SUCCESS

    ## def goal_status_callback(self, msg):
    ##     console.loginfo(f"{str(msg)}")
    ##     self.goal_id     = msg.goal_info.goal_id
    ##     self.goal_status = msg.status
