import py_trees

from behavior_tree import decorators


class REACTIVE_ACTION_SUBTREE(py_trees.composites.Selector):
    """Build one reactive action subtree from the v5 BT structure."""

    # Assemble conditions, action effect, and recovery effect as one subtree.
    def __init__(
        self,
        name,
        precondition,
        running_condition,
        action,
        action_state_update,
        recovery,
        recovery_state_update,
    ):
        super().__init__(name=name, memory=True)

        # Skip the execution branch when neither action condition is active.
        conditions = py_trees.composites.Selector(
            name=f"{name}Conditions",
            memory=False,
        )
        conditions.add_children([precondition, running_condition])
        inactive = py_trees.decorators.Inverter(
            name=f"{name}ConditionsInactive",
            child=conditions,
        )

        # Update state after the grouped action block succeeds.
        action_effect = decorators.UpdateEffect(
            name=f"{name}ActionEffect",
            child=action,
            state_update=action_state_update,
        )

        # Update state after recovery and force the subtree to report failure.
        recovery_effect = decorators.UpdateEffect(
            name=f"{name}RecoveryEffect",
            child=recovery,
            state_update=recovery_state_update,
        )
        recovery_failure = py_trees.decorators.SuccessIsFailure(
            name=f"{name}RecoveryFailure",
            child=recovery_effect,
        )
        action_or_recovery = py_trees.composites.Selector(
            name=f"{name}ActionOrRecovery",
            memory=True,
        )
        action_or_recovery.add_children([action_effect, recovery_failure])

        # Match one complete Action Subtree block from the v5 diagram.
        self.add_children([inactive, action_or_recovery])
