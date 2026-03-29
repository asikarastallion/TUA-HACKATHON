import { CameraFeed } from "../types/mission";

interface CameraTileProps {
  feed: CameraFeed;
  emphasis?: "hero" | "standard" | "compact";
}

const statusLabel = {
  healthy: "Online",
  stale: "Stale",
  unavailable: "Unavailable",
};

export function CameraTile({ feed, emphasis = "standard" }: CameraTileProps) {
  return (
    <article className={`camera-tile ${emphasis}`}>
      <header>
        <div>
          <p>{feed.label}</p>
          <small>
            {feed.fps ? `${feed.fps} FPS` : "No fps"}
            {feed.latencyMs ? ` • ${feed.latencyMs} ms` : ""}
          </small>
        </div>
        <span className={`status-dot ${feed.status}`}>{statusLabel[feed.status]}</span>
      </header>

      {feed.streamUrl ? (
        <img src={feed.streamUrl} alt={feed.label} />
      ) : (
        <div className="camera-placeholder">
          <span>{feed.id === "top" ? "Top Feed Unavailable" : "Stream Unavailable"}</span>
          <small>{feed.unavailableReason ?? `No fresh data on ${feed.topic ?? "configured topic"}`}</small>
        </div>
      )}
    </article>
  );
}
