import { HealthState, SystemHealth } from "../types/mission";
import { Panel } from "./Panel";

interface SystemStatusPanelProps {
  health: SystemHealth;
}

const labelMap: Record<keyof SystemHealth, string> = {
  ros2: "ROS 2",
  gazebo: "Gazebo",
  map: "/map",
  nav2: "Nav2",
  odom: "/odometry/filtered",
  plan: "/plan",
  localPlan: "/local_plan",
  events: "Mission Event Source",
  ekf: "EKF / Localization",
  sensors: "Sensors",
  tf: "TF Health",
  cameras: "Camera Streams",
};

const healthText: Record<HealthState, string> = {
  healthy: "Healthy",
  stale: "Stale",
  unavailable: "Unavailable",
};

export function SystemStatusPanel({ health }: SystemStatusPanelProps) {
  return (
    <Panel title="System Health" subtitle="Runtime readiness of autonomy-critical subsystems">
      <ul className="status-grid">
        {(Object.keys(health) as (keyof SystemHealth)[]).map((key) => (
          <li key={key}>
            <span>{labelMap[key]}</span>
            <strong className={`status-dot ${health[key]}`}>{healthText[health[key]]}</strong>
          </li>
        ))}
      </ul>
    </Panel>
  );
}
