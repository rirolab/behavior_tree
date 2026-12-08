"""Merge terminal goal statuses from all producers into the blackboard.

Store the first terminal per goal ID. Keep it after the producer releases
its slot, so a later tree tick can still read the result.
"""

import time

import py_trees
import rclpy.qos

from action_msgs.msg import GoalStatusArray

from py_trees_ros import subscribers


#: Retain entries for this many seconds after arrival, measured at the previous tick.
DEFAULT_TTL = 30.0

#: Give each producer's terminal array room in the subscriber queue.
QUEUE_DEPTH = 20

_STATUS_NAMES = {0: 'UNKNOWN', 1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING',
                 4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}


def uuid_hex(goal_uuid):
    """Format the goal UUID bytes as hexadecimal, or return None for invalid input."""
    if goal_uuid is None:
        return None
    raw = getattr(goal_uuid, 'uuid', goal_uuid)
    try:
        return ''.join('{:02x}'.format(int(byte)) for byte in raw)
    except (TypeError, ValueError):
        return None


class ToBlackboard(subscribers.Handler):
    """Merge <robot>/stream/terminals into <robot>/terminals by goal ID."""

    def __init__(self, name, topic_name, blackboard_variable, ttl=DEFAULT_TTL):
        """Subscribe to terminal results and publish an indexed blackboard snapshot.

        Args:
            name (:obj:`str`): Behavior name.
            topic_name (:obj:`str`): Topic receiving terminal status arrays.
            blackboard_variable (:obj:`str`): Key for the goal-ID to status dictionary.
            ttl (:obj:`float`): Retention time in seconds. Non-positive values disable pruning.
        """
        super(ToBlackboard, self).__init__(
            name=name,
            topic_name=topic_name,
            topic_type=GoalStatusArray,
            # Retain terminals across ticks so the owning behavior can read them later.
            clearing_policy=py_trees.common.ClearingPolicy.NEVER,
            # Use reliable, volatile delivery. Late readers receive producer retries.
            qos_profile=rclpy.qos.QoSProfile(
                history=rclpy.qos.QoSHistoryPolicy.KEEP_LAST,
                depth=QUEUE_DEPTH,
                durability=rclpy.qos.QoSDurabilityPolicy.VOLATILE,
                reliability=rclpy.qos.QoSReliabilityPolicy.RELIABLE),
        )
        self.blackboard_variable = blackboard_variable
        self.ttl = float(ttl)
        # Store status, source stamp, and arrival time under the subscriber lock.
        self.terminals = {}
        # Remember pruned goal IDs for one TTL so retries cannot restore them.
        self.pruned = {}
        # Goal ids a second terminal has already been reported for.
        self.conflicts = set()
        # When `update` last ran, on `_now`'s clock; None before the first.
        self.last_tick = None
        self.blackboard = self.attach_blackboard_client(name=self.name)
        self.blackboard.register_key(key=blackboard_variable,
                                     access=py_trees.common.Access.WRITE)
        self.blackboard.set(blackboard_variable, {})

    def _now(self):
        """Use the clock shared by the node's arrivals and ticks, or monotonic time."""
        node = self.node
        if node is not None:
            return node.get_clock().now().nanoseconds * 1e-9
        return time.monotonic()

    def _callback(self, msg):
        """Merge one producer's array in. First write wins; never replaces."""
        now = self._now()
        conflicts = []
        with self.data_guard:
            self.msg = msg
            for item in msg.status_list:
                key = uuid_hex(item.goal_info.goal_id.uuid)
                if key is None:
                    continue
                stamp = (int(item.goal_info.stamp.sec),
                         int(item.goal_info.stamp.nanosec))
                status = int(item.status)
                held = self.terminals.get(key)
                if held is None:
                    if key in self.pruned:
                        # Ignore retries for a recently pruned goal.
                        continue
                    self.terminals[key] = (status, stamp, now)
                    continue
                if (status, stamp) == held[:2]:
                    # Ignore an identical producer retry.
                    continue
                if key not in self.conflicts:
                    self.conflicts.add(key)
                    conflicts.append((key, held, status, stamp))
        for key, held, status, stamp in conflicts:
            self._say_conflict(key, held, status, stamp)

    def _say_conflict(self, key, held, status, stamp):
        """One error line for a goal id that got a second terminal."""
        message = (
            '{}: a second terminal for goal {} -- {} (producer stamp {}.{:09d}) '
            'after {} (stamp {}.{:09d}); the first stands. One goal id has one '
            'terminal, from the producer that ran it, so one of the two '
            'producers broke the contract'.format(
                self.name, key[:16],
                _STATUS_NAMES.get(status, status), stamp[0], stamp[1],
                _STATUS_NAMES.get(held[0], held[0]), held[1][0], held[1][1]))
        node = self.node
        if node is not None:
            try:
                node.get_logger().error(message)
                return
            except Exception:
                pass
        self.logger.error(message)

    def update(self):
        """Prune expired entries and write a snapshot to the blackboard.

        Returns:
            :class:`~py_trees.common.Status`: SUCCESS, including when the snapshot is empty.
        """
        self.logger.debug("%s.update()" % self.__class__.__name__)
        now = self._now()
        with self.data_guard:
            previous, self.last_tick = self.last_tick, now
            if previous is not None and self.ttl > 0.0:
                for key in [key for key, entry in self.terminals.items()
                            if previous - entry[2] > self.ttl]:
                    del self.terminals[key]
                    self.conflicts.discard(key)
                    self.pruned[key] = now
                for key in [key for key, when in self.pruned.items()
                            if now - when > self.ttl]:
                    del self.pruned[key]
            # Publish a snapshot so later callbacks cannot change a reader's result.
            snapshot = {key: entry[0] for key, entry in self.terminals.items()}
        self.blackboard.set(self.blackboard_variable, snapshot)
        self.feedback_message = '{} terminal(s)'.format(len(snapshot))
        return py_trees.common.Status.SUCCESS
