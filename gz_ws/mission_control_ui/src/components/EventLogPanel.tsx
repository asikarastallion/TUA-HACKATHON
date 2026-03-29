import { MissionEvent } from "../types/mission";
import { Panel } from "./Panel";

interface EventLogPanelProps {
  events: MissionEvent[];
}

const levelLabel = {
  info: "INFO",
  warn: "WARN",
  error: "ERROR",
};

export function EventLogPanel({ events }: EventLogPanelProps) {
  return (
    <Panel title="Mission Event Log" subtitle="Live autonomy timeline and recovery traceability">
      <div className="event-log">
        {events.map((event) => (
          <article key={event.id}>
            <span className={`event-level ${event.level}`}>{levelLabel[event.level]}</span>
            <time>{new Date(event.timestampIso).toLocaleTimeString()}</time>
            <p>{event.message}</p>
          </article>
        ))}
      </div>
    </Panel>
  );
}
