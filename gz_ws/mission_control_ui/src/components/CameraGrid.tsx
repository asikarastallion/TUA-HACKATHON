import { CameraFeed } from "../types/mission";
import { CameraTile } from "./CameraTile";
import { Panel } from "./Panel";

interface CameraGridProps {
  feeds: CameraFeed[];
}

const pickFeed = (feeds: CameraFeed[], id: CameraFeed["id"]): CameraFeed =>
  feeds.find((feed) => feed.id === id) ?? {
    id,
    label: `${id} camera`,
    status: "unavailable",
  };

export function CameraGrid({ feeds }: CameraGridProps) {
  const front = pickFeed(feeds, "front");
  const left = pickFeed(feeds, "left");
  const right = pickFeed(feeds, "right");
  const rear = pickFeed(feeds, "rear");
  const top = pickFeed(feeds, "top");

  return (
    <Panel title="Camera Operations Zone" subtitle="Five-camera awareness for autonomous mission monitoring">
      <div className="camera-grid">
        <CameraTile feed={front} emphasis="hero" />
        <div className="camera-stack">
          <CameraTile feed={left} />
          <CameraTile feed={right} />
          <CameraTile feed={rear} />
          <CameraTile feed={top} emphasis="compact" />
        </div>
      </div>
    </Panel>
  );
}
