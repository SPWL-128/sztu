from go2_piper_wbc.gait_control import AdaptiveGaitMode, CONTACT_WALK, FAST_POLICY


def test_fast_mode_requires_sustained_straight_command() -> None:
    selector = AdaptiveGaitMode(enter_delay=0.50)
    for _ in range(24):
        assert selector.update(0.35, 0.0, 0.0, False, 0.02) == CONTACT_WALK
    assert selector.update(0.35, 0.0, 0.0, False, 0.02) == FAST_POLICY


def test_turn_immediately_returns_to_contact_walk() -> None:
    selector = AdaptiveGaitMode(enter_delay=0.04, conservative_hold=1.0)
    selector.update(0.35, 0.0, 0.0, False, 0.02)
    assert selector.update(0.35, 0.0, 0.0, False, 0.02) == FAST_POLICY
    assert selector.update(0.35, 0.0, 0.05, False, 0.02) == CONTACT_WALK


def test_fast_turn_stays_on_actor_when_enabled() -> None:
    selector = AdaptiveGaitMode(
        enter_delay=0.04, conservative_hold=0.10, allow_fast_turn=True)
    selector.update(0.0, 0.0, 0.80, False, 0.02)
    assert selector.update(0.0, 0.0, 0.80, False, 0.02) == FAST_POLICY
    assert selector.update(0.35, 0.0, 0.30, False, 0.02) == FAST_POLICY
    assert selector.update(0.0, 0.0, 0.80, True, 0.02) == CONTACT_WALK


def test_task_phase_prevents_fast_mode() -> None:
    selector = AdaptiveGaitMode(enter_delay=0.04)
    for _ in range(10):
        assert selector.update(0.35, 0.0, 0.0, True, 0.02) == CONTACT_WALK


def test_contact_hold_prevents_immediate_reentry() -> None:
    selector = AdaptiveGaitMode(enter_delay=0.04, conservative_hold=0.10)
    selector.update(0.35, 0.0, 0.0, False, 0.02)
    selector.update(0.35, 0.0, 0.0, False, 0.02)
    selector.update(0.35, 0.0, 0.05, False, 0.02)
    for _ in range(5):
        assert selector.update(0.35, 0.0, 0.0, False, 0.02) == CONTACT_WALK
