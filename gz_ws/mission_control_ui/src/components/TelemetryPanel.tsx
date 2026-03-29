import { PolarAngleAxis, PolarGrid, Radar, RadarChart, ResponsiveContainer } from "recharts";
import { Telemetry } from "../types/mission";
import { Panel } from "./Panel";

interface TelemetryPanelProps {
  telemetry: Telemetry;
}

const precision = (value: number): string => value.toFixed(2);

export function TelemetryPanel({ telemetry }: TelemetryPanelProps) {
  const radarData = [
    { metric: "Speed", value: telemetry.linearSpeed * 100 },
    { metric: "Heading", value: telemetry.headingDeg / 3.6 },
    { metric: "Stability", value: telemetry.localization === "Nominal" ? 92 : telemetry.localization === "Converging" ? 73 : 45 },
    { metric: "Path", value: telemetry.goalStatus === "Executing" ? 88 : telemetry.goalStatus === "Planning" ? 71 : 54 },
    { metric: "Clearance", value: telemetry.obstacleWarning ? 34 : 86 },
  ];

  return (
    <Panel title="Telemetry" subtitle="Vehicle motion, localization quality, navigation state, and recovery metrics">
      <div className="telemetry-layout">
        <div className="telemetry-grid">
          <div>
            <span>Linear Speed</span>
            <strong>{precision(telemetry.linearSpeed)} m/s</strong>
          </div>
          <div>
            <span>Angular Speed</span>
            <strong>{precision(telemetry.angularSpeed)} rad/s</strong>
          </div>
          <div>
            <span>Heading</span>
            <strong>{precision(telemetry.headingDeg)} deg</strong>
          </div>
          <div>
            <span>Pose</span>
            <strong>
              x {precision(telemetry.pose.x)} • y {precision(telemetry.pose.y)} • z {precision(telemetry.pose.z)}
            </strong>
          </div>
          <div>
            <span>Localization</span>
            <strong>{telemetry.localization}</strong>
          </div>
          <div>
            <span>Goal Status</span>
            <strong>{telemetry.goalStatus}</strong>
          </div>
          <div>
            <span>Navigation State</span>
            <strong>{telemetry.navigationState}</strong>
          </div>
          <div>
            <span>Recovery Count</span>
            <strong>{telemetry.recoveryCount}</strong>
          </div>
          <div>
            <span>Obstacle Warning</span>
            <strong className={telemetry.obstacleWarning ? "warn-text" : "ok-text"}>
              {telemetry.obstacleWarning ? "Detected" : "Clear"}
            </strong>
          </div>
        </div>

        <div className="telemetry-radar">
          <ResponsiveContainer width="100%" height={190}>
            <RadarChart data={radarData}>
              <PolarGrid stroke="rgba(255,255,255,0.16)" />
              <PolarAngleAxis dataKey="metric" stroke="rgba(224,231,255,0.82)" tick={{ fontSize: 11 }} />
              <Radar dataKey="value" stroke="#66e0ff" fill="#2d9fd8" fillOpacity={0.26} />
            </RadarChart>
          </ResponsiveContainer>
        </div>
      </div>
    </Panel>
  );
}
