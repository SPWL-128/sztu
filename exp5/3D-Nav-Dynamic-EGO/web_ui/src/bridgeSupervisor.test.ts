import { describe, expect, it } from "vitest";
import { getBridgeSupervisorStatusForTest } from "./bridgeSupervisor";

describe("nav3d bridge supervisor", () => {
  it("keeps browser-triggered launch disabled unless explicitly allowed", () => {
    const status = getBridgeSupervisorStatusForTest();

    expect(status.available).toBe(false);
    expect(status.running).toBe(false);
    expect(status.command.join(" ")).toContain("nav3d_bridge.launch.py");
    // 不写死机器绝对路径（换机器必挂）：只校验 pcd_path 前缀与相对后缀。
    expect(status.command.join(" ")).toContain("pcd_path:=");
    expect(status.command.join(" ")).toContain(
      "reference/OctoPlanner3D-ROS2/octomap/pcd_files/building2_9.pcd",
    );
    expect(status.command.join(" ")).not.toContain("rosbridge:=true");
    expect(status.command.join(" ")).toContain("rosbridge_port:=9090");
  });
});
