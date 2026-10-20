import py_trees


APPROACH_GRASP_STABLE_KEY = "reactive_demo_approach_grasp_stable"
ACTIVE_ACTION_KEY = "reactive_demo_active_action"
ACTION_IDLE = ""
ACTION_A1 = "A1"
ACTION_A2 = "A2"
ACTION_A3 = "A3"
ACTION_A4_5 = "A4_5"
ACTION_A6 = "A6"
DUAL_GRASP_STABLE_KEY = "reactive_demo_dual_grasp_stable"
HOLDING_GRASP_STABLE_KEY = "reactive_demo_holding_grasp_stable"
PICK_PREPARED_KEY = "reactive_demo_pick_prepared"
PLACE_POSE_REACHED_KEY = "reactive_demo_place_pose_reached"
SLIP_LATCHED_KEY = "reactive_demo_slip_latched"
TASK_COMPLETE_KEY = "reactive_demo_task_complete"


class UPDATE(py_trees.behaviour.Behaviour):
    """Apply one action's fake postcondition state."""

    # Register each fake postcondition key owned by this action.
    def __init__(self, name, effects=None):
        super().__init__(name=name)
        self.effects = dict(effects or {})
        self.blackboard = self.attach_blackboard_client(name=self.name)
        for key in self.effects:
            self.blackboard.register_key(key=key, access=py_trees.common.Access.WRITE)

    # Commit the complete fake postcondition in one BT tick.
    def update(self):
        for key, value in self.effects.items():
            self.blackboard.set(key, value)
        self.feedback_message = f"updated {len(self.effects)} fake state values"
        return py_trees.common.Status.SUCCESS


# Apply deterministic fake state without reading simulation geometry.
class SET_STATE(py_trees.behaviour.Behaviour):
    """Apply explicit fake state before the next BT child runs."""

    # Register each fake state key owned by this effect.
    def __init__(self, name, effects):
        super().__init__(name=name)
        self.effects = dict(effects)
        self.blackboard = self.attach_blackboard_client(name=self.name)
        for key in self.effects:
            self.blackboard.register_key(key=key, access=py_trees.common.Access.WRITE)

    # Commit the complete fake state in one BT tick.
    def update(self):
        for key, value in self.effects.items():
            self.blackboard.set(key, value)
        self.feedback_message = f"updated {len(self.effects)} fake state values"
        return py_trees.common.Status.SUCCESS


# Preserve the task-wide observer position for future simulation state input.
class OBSERVER(UPDATE):
    """Keep the observer branch running without changing fake state."""

    # Initialize the future observer without action postconditions.
    def __init__(self, name):
        super().__init__(name=name)

    # Leave Blackboard state under explicit fake-effect ownership.
    def update(self):
        self.feedback_message = "simulation observation disabled"
        return py_trees.common.Status.RUNNING
