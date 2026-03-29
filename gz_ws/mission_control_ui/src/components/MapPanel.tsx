import { Crosshair, MapPinned, Route } from "lucide-react";
import { MapPanelData } from "../types/mission";
import { Panel } from "./Panel";

interface MapPanelProps {
  data: MapPanelData;
}

export function MapPanel({ data }: MapPanelProps) {
  const hasMapImage = Boolean(data.mapImageUrl && data.mapMeta);

  const toPixel = (x: number, y: number): { x: number; y: number } | null => {
    if (!data.mapMeta) {
      return null;
    }

    const px = (x - data.mapMeta.originX) / data.mapMeta.resolution;
    const py = data.mapMeta.height - (y - data.mapMeta.originY) / data.mapMeta.resolution;
    return { x: px, y: py };
  };

  const pathToPolyline = (path?: { x: number; y: number }[]): string => {
    if (!path || path.length === 0) {
      return "";
    }
    return path
      .map((point) => toPixel(point.x, point.y))
      .filter((point): point is { x: number; y: number } => point !== null)
      .map((point) => `${point.x},${point.y}`)
      .join(" ");
  };

  const robotPx = data.robotPose ? toPixel(data.robotPose.x, data.robotPose.y) : null;
  const goalPx = data.goalPose ? toPixel(data.goalPose.x, data.goalPose.y) : null;

  return (
    <Panel title="Navigation & Mapping" subtitle="SLAM map, pose, global path, local path, and goal overlay" rightAction={data.sourceLabel}>
      <div className="map-panel-body">
        {hasMapImage ? (
          <div className="map-live-wrap">
            <img src={data.mapImageUrl} alt="Live SLAM map" className="map-image" />
            {data.mapMeta && (
              <svg className="map-overlay-svg" viewBox={`0 0 ${data.mapMeta.width} ${data.mapMeta.height}`}>
                {data.globalPath && data.globalPath.length > 1 && (
                  <polyline points={pathToPolyline(data.globalPath)} className="overlay-global-path" />
                )}
                {data.localPath && data.localPath.length > 1 && (
                  <polyline points={pathToPolyline(data.localPath)} className="overlay-local-path" />
                )}
                {robotPx && <circle cx={robotPx.x} cy={robotPx.y} r={6} className="overlay-robot" />}
                {goalPx && <circle cx={goalPx.x} cy={goalPx.y} r={6} className="overlay-goal" />}
              </svg>
            )}
          </div>
        ) : (
          <div className="map-placeholder">
            <div className="grid-lines" />
            <div className="path global" />
            <div className="path local" />
            <div className="pose" />
            <div className="goal" />
            <div className="map-overlay-text">RViz bridge source not attached yet</div>
          </div>
        )}

        <div className="map-metrics">
          <div>
            <MapPinned size={14} />
            <span>Coverage</span>
            <strong>{data.mapCoveragePct.toFixed(1)}%</strong>
          </div>
          <div>
            <Route size={14} />
            <span>Global Path</span>
            <strong>{data.globalPathReady ? "Ready" : "Missing"}</strong>
          </div>
          <div>
            <Route size={14} />
            <span>Local Path</span>
            <strong>{data.localPathReady ? "Ready" : "Missing"}</strong>
          </div>
          <div>
            <Crosshair size={14} />
            <span>Goal Marker</span>
            <strong>{data.goalVisible ? "Visible" : "Hidden"}</strong>
          </div>
        </div>
      </div>
    </Panel>
  );
}
