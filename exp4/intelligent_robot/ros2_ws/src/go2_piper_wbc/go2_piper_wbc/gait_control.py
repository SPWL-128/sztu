from __future__ import annotations


CONTACT_WALK = "CONTACT_WALK"
FAST_POLICY = "FAST_POLICY"


class AdaptiveGaitMode:
    """Hysteretic selector for fast actor cruise and conservative contact gait."""

    def __init__(
        self,
        fast_enter_linear: float = 0.25,
        fast_exit_linear: float = 0.20,
        max_lateral: float = 0.03,
        max_angular: float = 0.04,
        allow_fast_turn: bool = False,
        enter_delay: float = 0.50,
        conservative_hold: float = 1.0,
    ) -> None:
        self.fast_enter_linear = float(fast_enter_linear)
        self.fast_exit_linear = float(fast_exit_linear)
        self.max_lateral = float(max_lateral)
        self.max_angular = float(max_angular)
        self.allow_fast_turn = bool(allow_fast_turn)
        self.enter_delay = float(enter_delay)
        self.conservative_hold = float(conservative_hold)
        self.mode = CONTACT_WALK
        self._candidate_time = 0.0
        self._hold_time = 0.0

    def reset(self) -> None:
        self.mode = CONTACT_WALK
        self._candidate_time = 0.0
        self._hold_time = 0.0

    def update(
        self,
        forward: float,
        lateral: float,
        angular: float,
        task_conservative: bool,
        dt: float,
    ) -> str:
        dt = max(0.0, float(dt))
        if self.allow_fast_turn:
            translational_motion = (
                float(forward) >= self.fast_exit_linear
                or abs(float(lateral)) >= self.max_lateral)
            turning_motion = abs(float(angular)) >= self.max_angular
            unsafe = task_conservative or not (
                translational_motion or turning_motion)
        else:
            unsafe = (
                task_conservative
                or float(forward) < self.fast_exit_linear
                or abs(float(lateral)) >= self.max_lateral
                or abs(float(angular)) >= self.max_angular)
        if self.mode == FAST_POLICY and unsafe:
            self.mode = CONTACT_WALK
            self._candidate_time = 0.0
            self._hold_time = self.conservative_hold
            return self.mode
        if self.mode == FAST_POLICY:
            return self.mode

        self._hold_time = max(0.0, self._hold_time - dt)
        if self.allow_fast_turn:
            candidate = not task_conservative and (
                float(forward) > self.fast_enter_linear
                or abs(float(lateral)) >= self.max_lateral
                or abs(float(angular)) >= self.max_angular)
        else:
            candidate = (
                not task_conservative
                and float(forward) > self.fast_enter_linear
                and abs(float(lateral)) < self.max_lateral
                and abs(float(angular)) < self.max_angular)
        if candidate and self._hold_time <= 0.0:
            self._candidate_time += dt
            if self._candidate_time >= self.enter_delay:
                self.mode = FAST_POLICY
                self._candidate_time = 0.0
        else:
            self._candidate_time = 0.0
        return self.mode
