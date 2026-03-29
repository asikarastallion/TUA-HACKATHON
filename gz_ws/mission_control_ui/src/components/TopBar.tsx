import { BridgeConnectionState, MissionState } from "../types/mission";

const stateLabel: Record<MissionState, string> = {
  INITIALIZING: "Initializing",
  READY: "Ready",
  AUTONOMOUS_RUNNING: "Autonomous Active",
  RECOVERY: "Recovery",
  EMERGENCY_STOP: "Emergency Stop",
};

const stateClass: Record<MissionState, string> = {
  INITIALIZING: "is-warn",
  READY: "is-ok",
  AUTONOMOUS_RUNNING: "is-ok",
  RECOVERY: "is-warn",
  EMERGENCY_STOP: "is-danger",
};

interface TopBarProps {
  missionName: string;
  missionState: MissionState;
  missionClockSec: number;
  statusSummary: string;
  bridgeState: BridgeConnectionState;
}

const bridgeLabel: Record<BridgeConnectionState, string> = {
  connected: "Bridge Connected",
  reconnecting: "Bridge Reconnecting",
  degraded: "Bridge Degraded",
  disconnected: "Bridge Disconnected",
};

const bridgeClass: Record<BridgeConnectionState, string> = {
  connected: "healthy",
  reconnecting: "stale",
  degraded: "stale",
  disconnected: "unavailable",
};

const formatClock = (totalSec: number): string => {
  const hours = Math.floor(totalSec / 3600)
    .toString()
    .padStart(2, "0");
  const minutes = Math.floor((totalSec % 3600) / 60)
    .toString()
    .padStart(2, "0");
  const seconds = Math.floor(totalSec % 60)
    .toString()
    .padStart(2, "0");
  return `${hours}:${minutes}:${seconds}`;
};

export function TopBar({ missionName, missionState, missionClockSec, statusSummary, bridgeState }: TopBarProps) {
  return (
    <header className="topbar">
      <div>
        <p className="topbar-kicker">Autonomous Rover Mission Control</p>
        <h1>{missionName}</h1>
      </div>

      <div className="topbar-metrics">
        <div>
          <span>Mission Clock</span>
          <strong>{formatClock(missionClockSec)}</strong>
        </div>
        <div>
          <span>System Summary</span>
          <strong>{statusSummary}</strong>
        </div>
        <div>
          <span>Bridge Link</span>
          <strong className={`status-dot ${bridgeClass[bridgeState]}`}>{bridgeLabel[bridgeState]}</strong>
        </div>
        <div className={`state-pill ${stateClass[missionState]}`}>
          <span>State</span>
          <strong>{stateLabel[missionState]}</strong>
        </div>
      </div>
    </header>
  );
}
