import { CameraGrid } from "./components/CameraGrid";
import { EventLogPanel } from "./components/EventLogPanel";
import { MapPanel } from "./components/MapPanel";
import { MissionControls } from "./components/MissionControls";
import { SystemStatusPanel } from "./components/SystemStatusPanel";
import { TelemetryPanel } from "./components/TelemetryPanel";
import { TopBar } from "./components/TopBar";
import { useMissionData } from "./hooks/useMissionData";

function App() {
  const { snapshot, sendMissionCommand, cameraHealthSummary, bridgeState, pendingCommand } = useMissionData();

  return (
    <div className="dashboard-root">
      <TopBar
        missionName={snapshot.missionName}
        missionState={snapshot.missionState}
        missionClockSec={snapshot.missionClockSec}
        bridgeState={bridgeState}
        statusSummary={`Bridge ${bridgeState.toUpperCase()} • Nav ${snapshot.health.nav2.toUpperCase()} • TF ${snapshot.health.tf.toUpperCase()} • Cam ${cameraHealthSummary}`}
      />

      <main className="dashboard-main">
        <section className="left-column">
          <CameraGrid feeds={snapshot.cameras} />
        </section>

        <section className="right-column">
          <MapPanel data={snapshot.map} />

          <div className="middle-panels">
            <MissionControls onCommand={sendMissionCommand} pendingCommand={pendingCommand} />
            <SystemStatusPanel health={snapshot.health} />
            <TelemetryPanel telemetry={snapshot.telemetry} />
          </div>

          <EventLogPanel events={snapshot.events} />
        </section>
      </main>
    </div>
  );
}

export default App;
