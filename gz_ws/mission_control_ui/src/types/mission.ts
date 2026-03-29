export type HealthState = "healthy" | "stale" | "unavailable";

export type BridgeConnectionState = "connected" | "reconnecting" | "degraded" | "disconnected";

export type MissionState =
  | "INITIALIZING"
  | "READY"
  | "AUTONOMOUS_RUNNING"
  | "RECOVERY"
  | "EMERGENCY_STOP";

export interface CameraFeed {
  id: "front" | "left" | "right" | "rear" | "top";
  label: string;
  streamUrl?: string;
  topic?: string;
  status: HealthState;
  fps?: number;
  latencyMs?: number;
  unavailableReason?: string;
}

export interface SystemHealth {
  ros2: HealthState;
  gazebo: HealthState;
  map: HealthState;
  nav2: HealthState;
  odom: HealthState;
  plan: HealthState;
  localPlan: HealthState;
  events: HealthState;
  ekf: HealthState;
  sensors: HealthState;
  tf: HealthState;
  cameras: HealthState;
}

export interface Telemetry {
  linearSpeed: number;
  angularSpeed: number;
  headingDeg: number;
  pose: {
    x: number;
    y: number;
    z: number;
  };
  localization: "Nominal" | "Converging" | "Uncertain";
  goalStatus: "Idle" | "Planning" | "Executing" | "Reached" | "Failed";
  navigationState: "Exploring" | "Navigating" | "Recovering" | "Waiting";
  recoveryCount: number;
  obstacleWarning: boolean;
}

export interface MissionEvent {
  id: string;
  timestampIso: string;
  level: "info" | "warn" | "error";
  message: string;
}

export interface XYPoint {
  x: number;
  y: number;
}

export interface MapMeta {
  width: number;
  height: number;
  resolution: number;
  originX: number;
  originY: number;
}

export interface MapPanelData {
  status: HealthState;
  sourceLabel: string;
  streamUrl?: string;
  mapImageUrl?: string;
  mapMeta?: MapMeta;
  robotPose?: XYPoint;
  globalPath?: XYPoint[];
  localPath?: XYPoint[];
  goalPose?: XYPoint;
  mapCoveragePct: number;
  globalPathReady: boolean;
  localPathReady: boolean;
  goalVisible: boolean;
}

export interface MissionSnapshot {
  missionName: string;
  missionState: MissionState;
  uptimeSec: number;
  missionClockSec: number;
  lastUpdateIso?: string;
  cameras: CameraFeed[];
  health: SystemHealth;
  telemetry: Telemetry;
  map: MapPanelData;
  events: MissionEvent[];
}

export type MissionCommand =
  | "start_autonomous_mission"
  | "stop_autonomous_mission"
  | "emergency_stop"
  | "reset_navigation";
