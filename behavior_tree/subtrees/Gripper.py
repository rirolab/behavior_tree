import numpy as np
import json
import rclpy

import py_trees
from action_msgs.msg import GoalStatus
from . import Move

from riro_srvs.srv import StringGoalStatus

class GOTO(Move.MOVE):
    """
    Move a gripper to the desired configuration

    Note that this behaviour will return with
    :attr:`~py_trees.common.Status.SUCCESS`. It will also send a clearing
    command to the robot if it is cancelled or interrupted by a higher
    priority behaviour.
    """
    def __init__(self, name, action_client, action_goal=None, force=1., check_contact=False, timeout=5, robot_name=None,
                 claim=None, enable_wait=True, wait_until_done=False):
        """Configure the gripper command and its optional mixer claim.

        A non-blocking service response lets the tree plan the next motion while the gripper runs.

        Args:
            name (:obj:`str`): Behavior name.
            action_client (:class:`~rclpy.client.Client`): Robot command client.
            action_goal: Requested gripper position.
            force (:obj:`float`): Force setting passed to the gripper.
            check_contact (:obj:`bool`): Request contact checking from the action client.
            timeout (:obj:`float` or callable): Command timeout in seconds.
            robot_name (:obj:`str` or None): Optional robot namespace for commands and blackboard keys.
            claim (:obj:`dict` or None): Optional mixer fields for the gripper step.
            enable_wait (:obj:`bool`): Request a service response after the motion finishes.
            wait_until_done (:obj:`bool`): Disable the elapsed-time watchdog when true.
        """
        super(GOTO, self).__init__(name=name,
                                   action_client=action_client,
                                   action_goal=action_goal,
                                   robot_name=robot_name,
                                   goal_channel=None,
                                   claim=claim, wait_until_done=wait_until_done)

        self.force         = force
        self.check_contact = check_contact
        self.timeout       = timeout
        self.enable_wait   = bool(enable_wait)

        # A release claim below 1.0 lets the gripper start before its predecessor finishes.
        claimed = (self.claim or {}).get('claim_progress_threshold')
        self.overlappable = claimed is not None and float(claimed) < 1.0

    def make_command(self, uuid=None, enable_wait=None):
        """Build the gripper command with its wait and claim fields."""
        command = {'action_type': 'gripperGotoPos',
                   'goal': self.action_goal,
                   'force': self.force,
                   'check_contact': self.check_contact,
                   'timeout': self.requested_timeout(),
                   'enable_wait': (self.enable_wait if enable_wait is None
                                   else bool(enable_wait))}
        if uuid is not None:
            command['uuid'] = uuid
        # Apply the step's claim after the default command fields.
        if self.claim:
            command.update(self.claim)
        return command

    def ready_for_successor(self, threshold, dispatch_on_start=False):
        """Allow early planning after the gripper goal reaches a mixer slot.

        With early dispatch off, use the normal progress rule. An unstreamed
        gripper must finish before the successor starts.
        """
        if self.status == py_trees.common.Status.SUCCESS:
            return True
        if not dispatch_on_start:
            return super(GOTO, self).ready_for_successor(
                threshold, dispatch_on_start)
        return self._owning_slot() is not None

    def update(self):
        self.logger.debug("%s.update()" % self.__class__.__name__)

        if self.cmd_req is None:
            self.feedback_message = \
              "no action client, did you call setup() on your tree?"
            return py_trees.common.Status.FAILURE

        if not self.sent_goal:
            self.goal_uuid_des = np.random.randint(0, 255, size=16,
                                            dtype=np.uint8)            
            cmd_str = json.dumps(
                self.make_command(uuid=self.goal_uuid_des.tolist()))
            req = StringGoalStatus.Request(data=cmd_str)
            self.future = self.cmd_req.call_async(req)
            
            self.sent_goal = True
            self.feedback_message = "Sending a gripper goal"
            return py_trees.common.Status.RUNNING

        # Handle complex action client rejection before waiting for a goal-status topic.
        command_status = self.command_response_status()
        if command_status is not None:
            return command_status

        if self.current_goal_id() is None:
            return self.still_waiting()
            
        if self.goal_matches_blackboard() and \
           self.current_goal_status() in [
                                GoalStatus.STATUS_UNKNOWN,
                                ]:
            self.feedback_message = "FAILURE"
            self.logger.debug("%s.update()[%s->%s][%s]" % \
                                  (self.__class__.__name__, \
                                   self.status, \
                                   py_trees.common.Status.FAILURE, \
                                  self.feedback_message))
            return py_trees.common.Status.FAILURE

        if self.goal_matches_blackboard() and \
           self.current_goal_status() in [GoalStatus.STATUS_ABORTED,
                                               GoalStatus.STATUS_SUCCEEDED,
                                               GoalStatus.STATUS_CANCELING,
                                               GoalStatus.STATUS_CANCELED]:
            self.feedback_message = "SUCCESSFUL"
            self.logger.debug("%s.update()[%s->%s][%s]" % \
                                  (self.__class__.__name__, \
                                       self.status, \
                                  py_trees.common.Status.SUCCESS, \
                                  self.feedback_message))
            return py_trees.common.Status.SUCCESS
        else:
            return self.still_waiting()
