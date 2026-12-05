import unittest

from care_patrol.person_stop_guard import GuardReadinessSnapshot, StopState
from care_patrol.thesis_launcher import (
    LauncherAction,
    LauncherGate,
    LauncherState,
)


def snapshot(generation, ready, state=StopState.MONITORING):
    return GuardReadinessSnapshot(
        generation=generation,
        ready=ready,
        state=state,
    )


class TestLauncherGate(unittest.TestCase):

    def test_readiness_false_never_starts(self):
        gate = LauncherGate()

        decision = gate.evaluate(snapshot(1, False), navigation_ready=True)

        self.assertEqual(decision.action, LauncherAction.NONE)
        self.assertFalse(gate.started)
        self.assertEqual(gate.state, LauncherState.WAITING_FOR_READY)

    def test_current_stable_readiness_starts_exactly_once(self):
        gate = LauncherGate()
        current = snapshot(2, True)

        first = gate.evaluate(current, navigation_ready=True)
        second = gate.evaluate(current, navigation_ready=True)
        gate.mark_started()
        third = gate.evaluate(current, navigation_ready=True)

        self.assertEqual(first.action, LauncherAction.NONE)
        self.assertEqual(second.action, LauncherAction.START)
        self.assertEqual(third.action, LauncherAction.NONE)
        self.assertEqual(gate.start_count, 1)
        with self.assertRaisesRegex(RuntimeError, 'already'):
            gate.mark_started()

    def test_stale_readiness_generation_cannot_start(self):
        gate = LauncherGate()

        gate.evaluate(snapshot(2, True), navigation_ready=True)
        changed = gate.evaluate(snapshot(3, True), navigation_ready=True)

        self.assertEqual(changed.action, LauncherAction.NONE)
        self.assertFalse(gate.started)
        self.assertEqual(gate.state, LauncherState.READY_CANDIDATE)

    def test_abnormal_transition_after_ready_blocks_start(self):
        gate = LauncherGate()
        gate.evaluate(snapshot(2, True), navigation_ready=True)

        decision = gate.evaluate(
            snapshot(3, False, StopState.FAULT),
            navigation_ready=True,
        )

        self.assertEqual(decision.action, LauncherAction.BLOCK_START)
        self.assertFalse(gate.started)
        self.assertEqual(gate.state, LauncherState.START_BLOCKED)

    def test_person_detection_during_startup_blocks_route_start(self):
        gate = LauncherGate()

        decision = gate.evaluate(
            snapshot(2, False, StopState.WAITING_FOR_SERVICE),
            navigation_ready=True,
        )

        self.assertEqual(decision.action, LauncherAction.BLOCK_START)
        self.assertFalse(gate.started)

    def test_nav2_must_be_available_before_start_candidate(self):
        gate = LauncherGate()

        gate.evaluate(snapshot(2, True), navigation_ready=False)
        decision = gate.evaluate(snapshot(2, True), navigation_ready=True)

        self.assertEqual(decision.action, LauncherAction.NONE)
        self.assertEqual(gate.state, LauncherState.READY_CANDIDATE)

    def test_runtime_monitoring_loss_requests_existing_pause_once(self):
        gate = LauncherGate()
        current = snapshot(2, True)
        gate.evaluate(current, navigation_ready=True)
        gate.evaluate(current, navigation_ready=True)
        gate.mark_started()

        first = gate.evaluate(snapshot(3, False), navigation_ready=True)
        second = gate.evaluate(snapshot(3, False), navigation_ready=True)

        self.assertEqual(first.action, LauncherAction.REQUEST_RUNTIME_PAUSE)
        self.assertEqual(second.action, LauncherAction.NONE)

    def test_person_flow_ready_false_is_not_a_launcher_fault(self):
        gate = LauncherGate()
        current = snapshot(2, True)
        gate.evaluate(current, navigation_ready=True)
        gate.evaluate(current, navigation_ready=True)
        gate.mark_started()

        decision = gate.evaluate(
            snapshot(3, False, StopState.REQUEST_SENT),
            navigation_ready=True,
        )

        self.assertEqual(decision.action, LauncherAction.NONE)
        self.assertEqual(gate.state, LauncherState.PERSON_HANDLING)

    def test_rejected_guard_pause_is_reported_without_retry(self):
        gate = LauncherGate()
        current = snapshot(2, True)
        gate.evaluate(current, navigation_ready=True)
        gate.evaluate(current, navigation_ready=True)
        gate.mark_started()

        decision = gate.evaluate(
            snapshot(3, False, StopState.REQUEST_REJECTED),
            navigation_ready=True,
        )

        self.assertEqual(decision.action, LauncherAction.REPORT_GUARD_FAULT)
        self.assertEqual(gate.state, LauncherState.FAULT)


if __name__ == '__main__':
    unittest.main()
