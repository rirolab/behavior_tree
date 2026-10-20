import operator

import py_trees

from behavior_tree import decorators
from behavior_tree.subtrees import ReactiveAction
from behavior_tree.subtrees import UpdateRingState


# Count update calls without requiring ROS state sources.
class CountingUpdate(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super().__init__(name=name)
        self.count = 0

    # Report one successful state update.
    def update(self):
        self.count += 1
        return py_trees.common.Status.SUCCESS


# Count action executions without requiring robot action clients.
class CountingAction(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super().__init__(name=name)
        self.count = 0

    # Complete one deterministic test action.
    def update(self):
        self.count += 1
        return py_trees.common.Status.SUCCESS


# Apply a first-pass slip and a stable second-pass transfer effect.
class TransferStateUpdate(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super().__init__(name=name)
        self.count = 0
        self.blackboard = self.attach_blackboard_client(name=self.name)
        for key in (
            UpdateRingState.ACTIVE_ACTION_KEY,
            UpdateRingState.HOLDING_GRASP_STABLE_KEY,
            UpdateRingState.APPROACH_GRASP_STABLE_KEY,
            UpdateRingState.DUAL_GRASP_STABLE_KEY,
            UpdateRingState.PLACE_POSE_REACHED_KEY,
            UpdateRingState.SLIP_LATCHED_KEY,
        ):
            self.blackboard.register_key(key=key, access=py_trees.common.Access.WRITE)

    # Lose the right grasp only on the first transfer pass.
    def update(self):
        self.count += 1
        self.blackboard.set(UpdateRingState.ACTIVE_ACTION_KEY, UpdateRingState.ACTION_IDLE)
        self.blackboard.set(UpdateRingState.HOLDING_GRASP_STABLE_KEY, True)
        self.blackboard.set(
            UpdateRingState.APPROACH_GRASP_STABLE_KEY,
            self.count > 1,
        )
        self.blackboard.set(UpdateRingState.DUAL_GRASP_STABLE_KEY, self.count > 1)
        self.blackboard.set(UpdateRingState.PLACE_POSE_REACHED_KEY, True)
        self.blackboard.set(UpdateRingState.SLIP_LATCHED_KEY, self.count == 1)
        return py_trees.common.Status.SUCCESS


# Build one test action with its own precondition and active-action condition.
def make_reactive_action(name, action_id, requirements, effects):
    action_counter = CountingAction(name=f"{name}Action")
    action = py_trees.composites.Sequence(name=f"{name}ActionSequence", memory=True)
    action.add_children(
        [
            UpdateRingState.SET_STATE(
                name=f"SetActive{name}",
                effects={UpdateRingState.ACTIVE_ACTION_KEY: action_id},
            ),
            action_counter,
        ]
    )

    # Match all symbolic state requirements owned by this action.
    precondition = py_trees.behaviours.CheckBlackboardVariableValues(
        name=f"{name}Precondition",
        checks=[
            py_trees.common.ComparisonExpression(
                variable=key,
                value=value,
                operator=operator.eq,
            )
            for key, value in requirements.items()
        ],
        operator=operator.and_,
    )
    running_condition = py_trees.behaviours.Failure(
        name=f"{name}RunningConditionDisabled"
    )

    # Use the production reactive subtree with a no-op recovery branch.
    subtree = ReactiveAction.REACTIVE_ACTION_SUBTREE(
        name=name,
        precondition=precondition,
        running_condition=running_condition,
        action=action,
        action_state_update=effects,
        recovery=py_trees.behaviours.Success(name=f"{name}Recovery"),
        recovery_state_update=UpdateRingState.SET_STATE(
            name=f"{name}RecoveryState",
            effects={UpdateRingState.ACTIVE_ACTION_KEY: UpdateRingState.ACTION_IDLE},
        ),
    )
    return subtree, action_counter


# Verify one complete action block succeeds and updates its effect.
def test_action_subtree_updates_after_action_success():
    action_update = CountingUpdate(name="action_state")
    recovery_update = CountingUpdate(name="recovery_state")
    subtree = ReactiveAction.REACTIVE_ACTION_SUBTREE(
        name="A2",
        precondition=py_trees.behaviours.Success(name="C_Pre"),
        running_condition=py_trees.behaviours.Failure(name="C_Run"),
        action=py_trees.behaviours.Success(name="ActionSequence"),
        action_state_update=action_update,
        recovery=py_trees.behaviours.Success(name="RecoverySequence"),
        recovery_state_update=recovery_update,
    )
    subtree.tick_once()

    # Confirm the subtree keeps the v5 condition and action branches.
    assert len(subtree.children) == 2
    assert isinstance(subtree.children[0], py_trees.decorators.Inverter)
    assert isinstance(subtree.children[1], py_trees.composites.Selector)

    # Confirm only the successful action effect updates state.
    assert subtree.status == py_trees.common.Status.SUCCESS
    assert action_update.count == 1
    assert recovery_update.count == 0


# Verify action failure runs recovery and keeps the subtree failed.
def test_action_subtree_recovery_reports_failure():
    action_update = CountingUpdate(name="action_state")
    recovery_update = CountingUpdate(name="recovery_state")
    subtree = ReactiveAction.REACTIVE_ACTION_SUBTREE(
        name="A2",
        precondition=py_trees.behaviours.Success(name="C_Pre"),
        running_condition=py_trees.behaviours.Failure(name="C_Run"),
        action=py_trees.behaviours.Failure(name="ActionSequence"),
        action_state_update=action_update,
        recovery=py_trees.behaviours.Success(name="RecoverySequence"),
        recovery_state_update=recovery_update,
    )
    subtree.tick_once()

    # Confirm recovery updates state and AlwaysFailure ends the subtree.
    assert subtree.status == py_trees.common.Status.FAILURE
    assert action_update.count == 0
    assert recovery_update.count == 1


# Verify the slip loop skips A1/A2 and resumes from A3.
def test_distinct_action_conditions_restart_from_a3_after_slip():
    py_trees.blackboard.Blackboard.clear()

    # Initialize the symbolic state before the first action-plan pass.
    UpdateRingState.SET_STATE(
        name="InitializeState",
        effects={
            UpdateRingState.ACTIVE_ACTION_KEY: UpdateRingState.ACTION_IDLE,
            UpdateRingState.PICK_PREPARED_KEY: False,
            UpdateRingState.HOLDING_GRASP_STABLE_KEY: False,
            UpdateRingState.APPROACH_GRASP_STABLE_KEY: False,
            UpdateRingState.DUAL_GRASP_STABLE_KEY: False,
            UpdateRingState.PLACE_POSE_REACHED_KEY: False,
            UpdateRingState.SLIP_LATCHED_KEY: False,
            UpdateRingState.TASK_COMPLETE_KEY: False,
        },
    ).tick_once()

    # Define A1 with the untouched initial state as its unique precondition.
    a1, a1_counter = make_reactive_action(
        "A1",
        UpdateRingState.ACTION_A1,
        {
            UpdateRingState.PICK_PREPARED_KEY: False,
            UpdateRingState.HOLDING_GRASP_STABLE_KEY: False,
            UpdateRingState.TASK_COMPLETE_KEY: False,
        },
        UpdateRingState.SET_STATE(
            name="A1Effect",
            effects={
                UpdateRingState.ACTIVE_ACTION_KEY: UpdateRingState.ACTION_IDLE,
                UpdateRingState.PICK_PREPARED_KEY: True,
            },
        ),
    )

    # Define A2 with the prepared but ungrasped state.
    a2, a2_counter = make_reactive_action(
        "A2",
        UpdateRingState.ACTION_A2,
        {
            UpdateRingState.PICK_PREPARED_KEY: True,
            UpdateRingState.HOLDING_GRASP_STABLE_KEY: False,
            UpdateRingState.TASK_COMPLETE_KEY: False,
        },
        UpdateRingState.SET_STATE(
            name="A2Effect",
            effects={
                UpdateRingState.ACTIVE_ACTION_KEY: UpdateRingState.ACTION_IDLE,
                UpdateRingState.PICK_PREPARED_KEY: False,
                UpdateRingState.HOLDING_GRASP_STABLE_KEY: True,
            },
        ),
    )

    # Define A3 with the left-only grasp state produced by A2 or the slip.
    a3, a3_counter = make_reactive_action(
        "A3",
        UpdateRingState.ACTION_A3,
        {
            UpdateRingState.HOLDING_GRASP_STABLE_KEY: True,
            UpdateRingState.APPROACH_GRASP_STABLE_KEY: False,
            UpdateRingState.TASK_COMPLETE_KEY: False,
        },
        UpdateRingState.SET_STATE(
            name="A3Effect",
            effects={
                UpdateRingState.ACTIVE_ACTION_KEY: UpdateRingState.ACTION_IDLE,
                UpdateRingState.HOLDING_GRASP_STABLE_KEY: True,
                UpdateRingState.APPROACH_GRASP_STABLE_KEY: True,
                UpdateRingState.DUAL_GRASP_STABLE_KEY: True,
                UpdateRingState.PLACE_POSE_REACHED_KEY: False,
                UpdateRingState.SLIP_LATCHED_KEY: False,
            },
        ),
    )

    # Define merged A4_5 with the dual-grasp transfer state.
    transfer_effect = TransferStateUpdate(name="A4_5Effect")
    a4_5, a4_5_counter = make_reactive_action(
        "A4_5",
        UpdateRingState.ACTION_A4_5,
        {
            UpdateRingState.HOLDING_GRASP_STABLE_KEY: True,
            UpdateRingState.APPROACH_GRASP_STABLE_KEY: True,
            UpdateRingState.DUAL_GRASP_STABLE_KEY: True,
            UpdateRingState.PLACE_POSE_REACHED_KEY: False,
            UpdateRingState.TASK_COMPLETE_KEY: False,
        },
        transfer_effect,
    )

    # Define A6 with the stable dual grasp at the place pose.
    a6, a6_counter = make_reactive_action(
        "A6",
        UpdateRingState.ACTION_A6,
        {
            UpdateRingState.HOLDING_GRASP_STABLE_KEY: True,
            UpdateRingState.APPROACH_GRASP_STABLE_KEY: True,
            UpdateRingState.DUAL_GRASP_STABLE_KEY: True,
            UpdateRingState.PLACE_POSE_REACHED_KEY: True,
            UpdateRingState.TASK_COMPLETE_KEY: False,
        },
        UpdateRingState.SET_STATE(
            name="A6Effect",
            effects={
                UpdateRingState.ACTIVE_ACTION_KEY: UpdateRingState.ACTION_IDLE,
                UpdateRingState.TASK_COMPLETE_KEY: True,
            },
        ),
    )

    # Retry the full ordered plan when the final goal is false.
    final_goal = py_trees.behaviours.CheckBlackboardVariableValue(
        name="FinalGoal",
        check=py_trees.common.ComparisonExpression(
            variable=UpdateRingState.TASK_COMPLETE_KEY,
            value=True,
            operator=operator.eq,
        ),
    )
    action_plan = py_trees.composites.Sequence(name="ActionPlan", memory=True)
    action_plan.add_children([a1, a2, a3, a4_5, a6, final_goal])
    loop = decorators.Loop(
        name="ActionLoop",
        child=action_plan,
        n_loop=0,
        enable_inf_loop=False,
        timeout=-1,
        condition=py_trees.common.Status.SUCCESS,
    )

    # Tick until the second transfer pass reaches the final goal.
    for _ in range(20):
        loop.tick_once()
        if loop.status == py_trees.common.Status.SUCCESS:
            break

    # Confirm A1/A2 stay skipped while A3 and A4_5 run again.
    assert loop.status == py_trees.common.Status.SUCCESS
    assert a1_counter.count == 1
    assert a2_counter.count == 1
    assert a3_counter.count == 2
    assert a4_5_counter.count == 2
    assert transfer_effect.count == 2
    assert a6_counter.count == 1
    assert py_trees.blackboard.Blackboard.get(
        UpdateRingState.SLIP_LATCHED_KEY
    ) is False
