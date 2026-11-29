"""Placement verification skill.

This is the only runtime skill allowed to read Gazebo truth, and it only
runs after the place skill has released the cube.
"""

from __future__ import annotations

from gazebo_msgs.srv import GetEntityState

from exp6_common import (
    DEFAULT_VERIFY_THRESHOLDS,
    SkillError,
    evaluate_inside_bin,
)
from exp6_common import error_codes as codes

from ..config import bin_model_id
from ..skill_api import SkillContext, wait_future


class VerifySkills:
    def __init__(self, node, config: dict, world_layout: dict, group) -> None:
        self.node = node
        self.config = config
        self.world_layout = world_layout
        self.place_cfg = config.get("place") or {}
        self.verify_cfg = self.place_cfg.get("verify") or {}
        self.truth_client = node.create_client(
            GetEntityState, "/gazebo/get_entity_state", callback_group=group)

    def _get_entity_state(self, ctx: SkillContext, name: str):
        wait = ctx.timeout(2.0)
        if not self.truth_client.service_is_ready():
            if not self.truth_client.wait_for_service(timeout_sec=wait):
                return None
        request = GetEntityState.Request()
        request.name = name
        request.reference_frame = "world"
        future = self.truth_client.call_async(request)
        if not wait_future(ctx, future, ctx.timeout(5.0)):
            return None
        response = future.result()
        if response is None or not response.success:
            return None
        return response.state

    def verify(self, ctx: SkillContext, params: dict) -> dict:
        detection = params.get("detection", params)
        color = str(detection.get("color", "")).strip().lower()
        floor = str(detection.get("floor", params.get("floor", "F1")))
        cube_model = str(detection.get("block_id") or
                         f"cube_{color}_f1_a1")
        bin_model = str(params.get(
            "bin_model", bin_model_id(self.world_layout, floor)))
        settle_s = float(params.get(
            "settle_s", self.place_cfg.get("settle_time", 1.5)))
        ctx.sleep(settle_s)
        cube = self._get_entity_state(ctx, cube_model)
        bin_state = self._get_entity_state(ctx, bin_model)
        if cube is None or bin_state is None:
            ctx.event("place.verified", critical=True,
                      entity_id=cube_model, data={
                          "settle_s": settle_s,
                          "truth": "UNKNOWN",
                          "cube": cube_model,
                          "bin": bin_model,
                      })
            raise SkillError(
                codes.PLACE_VERIFY_UNKNOWN,
                f"truth unavailable: {cube_model}/{bin_model}",
                retryable=True)
        thresholds = {
            key: float(self.verify_cfg.get(key, default))
            for key, default in DEFAULT_VERIFY_THRESHOLDS.items()
        }
        # place.verify z bounds are F1-absolute; shift by the bin floor.
        payload = evaluate_inside_bin(
            cube, bin_state,
            z_offset_m=float(bin_state.pose.position.z) - 0.0605,
            **thresholds)
        payload["settle_s"] = settle_s
        payload["cube"] = cube_model
        payload["bin"] = bin_model
        ctx.event("place.verified", critical=True,
                  entity_id=cube_model, data=payload)
        if not payload["inside_bin"]:
            raise SkillError(
                codes.PLACE_OUTSIDE_BIN,
                f"truth inside_bin=false: {payload}")
        return payload
