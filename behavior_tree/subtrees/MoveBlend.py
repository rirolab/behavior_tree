"""Run compatible arm motions in order with overlap.

With dispatch_on_start enabled, send the next motion while the newest
motion runs. Otherwise, use the progress threshold. The mixer determines
when the trajectories actually blend.

Children without overlap support wait for their predecessor to finish.
A threshold of 1.0 with early dispatch disabled gives sequential execution.
"""

import py_trees
from py_trees import common

# Read the overlap parameters on each tick when their names are supplied.
OVERLAP_THRESHOLD_PARAM = "overlap_progress_threshold"
# Enable early dispatch to plan the next motion during the current one.
OVERLAP_DISPATCH_ON_START_PARAM = "overlap_dispatch_on_start"


def child_progress(child):
    """A child's progress, or None when it does not report one."""
    getter = getattr(child, "current_progress", None)
    if getter is None:
        return None
    try:
        return getter()
    except Exception:
        return None


def default_ready_for_successor(child, threshold, dispatch_on_start=False):
    """Test dispatch readiness for a child with no readiness hook."""
    if child.status == common.Status.SUCCESS:
        return True
    progress = child_progress(child)
    if progress is None:
        return False
    if dispatch_on_start:
        return progress > 0.0
    if threshold >= 1.0:
        return False
    return progress >= threshold


def ask_ready(child, threshold, dispatch_on_start=False):
    """Call the child's readiness hook or use the default progress test."""
    hook = getattr(child, "ready_for_successor", None)
    if callable(hook):
        try:
            return bool(hook(threshold, dispatch_on_start))
        except TypeError:
            # A hook of the older one-argument shape.
            return bool(hook(threshold))
    return default_ready_for_successor(child, threshold, dispatch_on_start)


class MoveBlend(py_trees.composites.Composite):
    """Run a motion sequence with early dispatch for compatible successors."""

    # Composite.__init__ calls add_child before these attributes are assigned.
    robot_name = None
    blend_reject_reason = None

    def __init__(self, name="MoveBlend", children=None,
                 progress_threshold=1.0, threshold_param=None,
                 dispatch_on_start=False, dispatch_param=None,
                 robot_name=None):
        """Configure a sequence that can overlap compatible child motions.

        A threshold of 1.0 with early dispatch disabled waits for completion.

        Args:
            name (:obj:`str`): Composite name.
            children (:obj:`list` or None): Children to run in order.
            progress_threshold (:obj:`float`): Default progress required to dispatch the next child.
            threshold_param (:obj:`str` or None): Live ROS parameter that overrides progress_threshold.
            dispatch_on_start (:obj:`bool`): Allow dispatch when the latest motion starts.
            dispatch_param (:obj:`str` or None): Live ROS parameter that overrides dispatch_on_start.
            robot_name (:obj:`str` or None): Arm associated with this sequence.
        """
        super().__init__(name=name, children=children)
        # Use the arm name to validate chains that mix robot targets.
        self.robot_name = robot_name
        # Record invalid chain configuration for the tree's pre-insertion check.
        self.blend_reject_reason = None
        self._validate(children or [], progress_threshold)
        # With early dispatch disabled, a threshold of 1.0 waits for completion.
        self.progress_threshold = progress_threshold
        # Read the node parameter live rather than the startup blackboard value.
        self.threshold_param = threshold_param
        # Optionally plan the next motion before the mixer reaches its seam.
        self.dispatch_on_start = dispatch_on_start
        self.dispatch_param = dispatch_param
        self._node = None
        # Track the highest dispatched child index.
        self._started = 0
        self._current = 0

    def _validate(self, children, progress_threshold):
        """Check the threshold and robot targets before the subtree is inserted."""
        # Reject thresholds that make the progress gate always open or always closed.
        try:
            threshold = float(progress_threshold)
        except (TypeError, ValueError) as exc:
            self.blend_reject_reason = f"progress_threshold must be numeric: {exc}"
            return
        if not 0.0 <= threshold <= 1.0:
            self.blend_reject_reason = (
                f"progress_threshold must be within [0, 1], got {threshold}")
            return

        self._validate_robots(children)

    def _validate_robots(self, children):
        """Record mixed robot targets when there is no earlier validation error."""
        robots = {child.robot_name for child in children
                  if getattr(child, "robot_name", None) is not None}
        if len(robots) > 1 and self.blend_reject_reason is None:
            self.blend_reject_reason = (
                "children must target the same robot, got "
                + ", ".join(sorted(robots)))

    def add_child(self, child):
        """Recheck robot targets when children are added after construction."""
        child_id = super().add_child(child)
        self._validate_robots(self.children)
        return child_id

    def setup(self, **kwargs):
        # Use the ROS node to read the live threshold.
        self._node = kwargs.get("node", self._node)
        return True

    def _threshold(self):
        if self.threshold_param is not None and self._node is not None:
            try:
                value = self._node.get_parameter(self.threshold_param).value
                if value is not None:
                    return float(value)
            except Exception:
                pass
        return float(self.progress_threshold)

    def _dispatch_on_start(self):
        if self.dispatch_param is not None and self._node is not None:
            try:
                value = self._node.get_parameter(self.dispatch_param).value
                if value is not None:
                    return bool(value)
            except Exception:
                pass
        return bool(self.dispatch_on_start)

    def _child_progress(self, child):
        """Progress in [0,1] for a child, or None if it exposes none."""
        return child_progress(child)

    def _child_ready(self, child):
        """Ask the newest child whether it permits the next motion."""
        return ask_ready(child, self._threshold(), self._dispatch_on_start())

    def ready_for_successor(self, threshold, dispatch_on_start=False):
        """Ask the last child whether the parent can dispatch its successor.

        Args:
            threshold (:obj:`float`): Progress threshold supplied by the parent.
            dispatch_on_start (:obj:`bool`): Early-dispatch rule supplied by the parent.

        Returns:
            :obj:`bool`: Whether the last child has started and permits the next motion.
        """
        if not self.children:
            return False
        newest = min(self._started, len(self.children) - 1)
        if newest < len(self.children) - 1:
            return False
        return ask_ready(self.children[newest], threshold, dispatch_on_start)

    def _child_overlappable(self, child):
        """Report whether the next child can start before its predecessor finishes."""
        flag = getattr(child, "overlappable", None)
        if flag is not None:
            return bool(flag)
        return bool(getattr(child, "stream_slots", ()))

    @property
    def overlappable(self):
        # Before the first tick, use the first child to decide overlap eligibility.
        """Report whether the active child supports overlap.

        Use the first child's eligibility before the sequence starts.
        """
        child = self.current_child
        if child is None and self.children:
            child = self.children[0]
        return child is not None and self._child_overlappable(child)

    def current_progress(self):
        child = self.current_child
        return None if child is None else self._child_progress(child)

    def tick(self):
        self.logger.debug("%s.tick()" % self.__class__.__name__)

        if not self.children:
            self.current_child = None
            self.stop(common.Status.SUCCESS)
            yield self
            return

        # Reset children from the previous run on a fresh entry.
        if self.status != common.Status.RUNNING:
            self._started = 0
            self._current = 0
            self.current_child = self.children[0]
            for child in self.children:
                if child.status != common.Status.INVALID:
                    child.stop(common.Status.INVALID)
            self.initialise()

        # Tick dispatched children and advance the current index after success.
        while True:
            newly_ticked = False
            last = self._started
            for index in range(self._current, last + 1):
                if index >= len(self.children):
                    break
                child = self.children[index]
                # Do not tick a failed child again. Reinitialization can resend its goal.
                if child.status in (common.Status.SUCCESS,
                                    common.Status.FAILURE):
                    continue
                newly_ticked = True
                for node in child.tick():
                    yield node

            # Stop the chain if any dispatched child fails.
            for index in range(self._current,
                               min(self._started, len(self.children) - 1) + 1):
                if self.children[index].status == common.Status.FAILURE:
                    failed = self.children[index]
                    self._stop_from(0, common.Status.INVALID, skip=index)
                    self.current_child = failed
                    self.stop(common.Status.FAILURE)
                    yield self
                    return

            advanced = False
            while self._current < len(self.children):
                child = self.children[self._current]
                if child.status == common.Status.SUCCESS:
                    self._current += 1
                    if self._started < self._current:
                        self._started = self._current
                    advanced = True
                    continue
                break

            # All children done?
            if self._current >= len(self.children):
                self.current_child = self.children[-1]
                self.stop(common.Status.SUCCESS)
                yield self
                return

            # Tick the new current child in the same cycle after the index advances.
            authority = self.children[self._current]
            if advanced and authority.status == common.Status.INVALID:
                continue
            break

        # Start a compatible successor when the newest child permits dispatch.
        if self._started < len(self.children) - 1:
            newest = self.children[self._started]
            nxt = self.children[self._started + 1]

            if self._child_overlappable(nxt):
                # An armed child blocks further dispatch until it starts moving.
                start_next = self._child_ready(newest)
            else:
                # Wait for the newest child to finish before starting a non-overlappable step.
                start_next = newest.status == common.Status.SUCCESS

            if start_next:
                self._started += 1
                # Tick the new child immediately to dispatch it in this cycle.
                child = self.children[self._started]
                if child.status != common.Status.SUCCESS:
                    for node in child.tick():
                        yield node

        # Expose a running child so tip() can find its active leaf.
        self.current_child = self._live_child()

        self.status = common.Status.RUNNING
        yield self

    def _live_child(self):
        """Return a running child, preferring the current one."""
        span = range(self._current, min(self._started + 1, len(self.children)))
        for index in span:
            if self.children[index].status == common.Status.RUNNING:
                return self.children[index]
        return self.children[self._current]

    def _stop_from(self, start, status, skip=None):
        for index in range(start, min(self._started + 1, len(self.children))):
            if index == skip:
                continue
            child = self.children[index]
            if child.status != common.Status.INVALID:
                child.stop(status)

    def stop(self, new_status=common.Status.INVALID):
        # Tear down every dispatched child when the parent interrupts the blend.
        if new_status == common.Status.INVALID:
            self._stop_from(0, common.Status.INVALID)
            self._started = 0
            self._current = 0
        super().stop(new_status)
