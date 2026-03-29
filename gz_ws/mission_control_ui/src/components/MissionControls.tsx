import { AlertTriangle, Play, RotateCcw, Square } from "lucide-react";
import { MissionCommand } from "../types/mission";
import { Panel } from "./Panel";

interface MissionControlsProps {
  onCommand: (command: MissionCommand) => Promise<void>;
  pendingCommand: MissionCommand | null;
}

const buttonLabel = (command: MissionCommand): string => {
  switch (command) {
    case "start_autonomous_mission":
      return "Start Autonomous Mission";
    case "stop_autonomous_mission":
      return "Stop Autonomous Mission";
    case "emergency_stop":
      return "Emergency Stop";
    case "reset_navigation":
      return "Reset Navigation / Clear Mission State";
    default:
      return command;
  }
};

export function MissionControls({ onCommand, pendingCommand }: MissionControlsProps) {
  const disabled = pendingCommand !== null;

  return (
    <Panel title="Autonomous Mission Commands" subtitle="Mission-level actions only. No teleoperation controls.">
      <div className="mission-controls">
        <button
          className={`cmd-btn ${pendingCommand === "start_autonomous_mission" ? "is-pending" : ""}`}
          disabled={disabled}
          onClick={() => void onCommand("start_autonomous_mission")}
        >
          <Play size={16} />
          {pendingCommand === "start_autonomous_mission" ? "Sending..." : buttonLabel("start_autonomous_mission")}
        </button>
        <button
          className={`cmd-btn ${pendingCommand === "stop_autonomous_mission" ? "is-pending" : ""}`}
          disabled={disabled}
          onClick={() => void onCommand("stop_autonomous_mission")}
        >
          <Square size={16} />
          {pendingCommand === "stop_autonomous_mission" ? "Sending..." : buttonLabel("stop_autonomous_mission")}
        </button>
        <button
          className={`cmd-btn danger ${pendingCommand === "emergency_stop" ? "is-pending" : ""}`}
          disabled={disabled}
          onClick={() => void onCommand("emergency_stop")}
        >
          <AlertTriangle size={16} />
          {pendingCommand === "emergency_stop" ? "Sending..." : buttonLabel("emergency_stop")}
        </button>
        <button
          className={`cmd-btn ${pendingCommand === "reset_navigation" ? "is-pending" : ""}`}
          disabled={disabled}
          onClick={() => void onCommand("reset_navigation")}
        >
          <RotateCcw size={16} />
          {pendingCommand === "reset_navigation" ? "Sending..." : buttonLabel("reset_navigation")}
        </button>
      </div>
    </Panel>
  );
}
