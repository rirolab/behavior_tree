import py_trees

from behavior_tree import decorators
from behavior_tree.subtrees import UpdateRingState


# Verify an action update writes each explicit fake postcondition.
def test_update_writes_fake_postconditions():
    py_trees.blackboard.Blackboard.clear()
    state_update = UpdateRingState.UPDATE(
        name="update_state",
        effects={
            UpdateRingState.HOLDING_GRASP_STABLE_KEY: True,
            UpdateRingState.DUAL_GRASP_STABLE_KEY: True,
        },
    )

    # Apply the complete fake postcondition in one tick.
    assert state_update.update() == py_trees.common.Status.SUCCESS
    assert py_trees.blackboard.Blackboard.get(
        UpdateRingState.HOLDING_GRASP_STABLE_KEY
    ) is True
    assert py_trees.blackboard.Blackboard.get(
        UpdateRingState.DUAL_GRASP_STABLE_KEY
    ) is True


# Verify the state-update decorator applies fake effects after action success.
def test_update_effect_applies_fake_state_after_action_success():
    py_trees.blackboard.Blackboard.clear()
    update_effect = decorators.UpdateEffect(
        name="update_effect",
        child=py_trees.behaviours.Success(name="action_sequence"),
        state_update=UpdateRingState.UPDATE(
            name="update_state",
            effects={UpdateRingState.PLACE_POSE_REACHED_KEY: True},
        ),
    )

    # Tick the action and its postcondition effect.
    update_effect.tick_once()
    assert update_effect.status == py_trees.common.Status.SUCCESS
    assert py_trees.blackboard.Blackboard.get(
        UpdateRingState.PLACE_POSE_REACHED_KEY
    ) is True


# Verify immediate fake state writes remain available for action sequences.
def test_set_state_writes_explicit_effects():
    py_trees.blackboard.Blackboard.clear()
    state_update = UpdateRingState.SET_STATE(
        name="set_state",
        effects={UpdateRingState.ACTIVE_ACTION_KEY: UpdateRingState.ACTION_A3},
    )

    # Apply and verify the immediate fake state.
    assert state_update.update() == py_trees.common.Status.SUCCESS
    assert py_trees.blackboard.Blackboard.get(
        UpdateRingState.ACTIVE_ACTION_KEY
    ) == UpdateRingState.ACTION_A3


# Verify the observer keeps its root branch alive without changing fake state.
def test_observer_is_running_placeholder():
    py_trees.blackboard.Blackboard.clear()
    UpdateRingState.SET_STATE(
        name="set_slip_state",
        effects={UpdateRingState.SLIP_LATCHED_KEY: True},
    ).tick_once()
    observer = UpdateRingState.OBSERVER(name="observer")

    # Preserve the fake state while the placeholder remains active.
    assert observer.update() == py_trees.common.Status.RUNNING
    assert py_trees.blackboard.Blackboard.get(
        UpdateRingState.SLIP_LATCHED_KEY
    ) is True
