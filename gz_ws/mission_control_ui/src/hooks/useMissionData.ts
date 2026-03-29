import { useEffect, useMemo, useRef, useState } from "react";
import { initialMockSnapshot } from "../data/mockData";
import { GatewayConnectionState, WebSocketMissionGateway } from "../services/missionGateway";
import { BridgeConnectionState, MissionCommand, MissionEvent, MissionSnapshot } from "../types/mission";

const withEvent = (snapshot: MissionSnapshot, event: MissionEvent): MissionSnapshot => {
  const events = [event, ...snapshot.events].slice(0, 140);
  return { ...snapshot, events };
};

const mergeEvents = (incoming: MissionEvent[], existing: MissionEvent[]): MissionEvent[] => {
  const byId = new Map<string, MissionEvent>();
  [...incoming, ...existing].forEach((evt) => {
    byId.set(evt.id, evt);
  });

  return Array.from(byId.values())
    .sort((a, b) => new Date(b.timestampIso).getTime() - new Date(a.timestampIso).getTime())
    .slice(0, 140);
};

const prettyCommand = (command: MissionCommand): string => {
  switch (command) {
    case "start_autonomous_mission":
      return "Start Autonomous Mission";
    case "stop_autonomous_mission":
      return "Stop Autonomous Mission";
    case "emergency_stop":
      return "Emergency Stop";
    case "reset_navigation":
      return "Reset Navigation";
    default:
      return command;
  }
};

const uiEvent = (level: MissionEvent["level"], message: string): MissionEvent => ({
  id: `ui-${crypto.randomUUID()}`,
  timestampIso: new Date().toISOString(),
  level,
  message,
});

const resolveBridgeWsUrl = (): string => {
  const explicit = import.meta.env.VITE_MISSION_BRIDGE_URL;
  if (typeof explicit === "string" && explicit.trim().length > 0) {
    return explicit.trim();
  }

  const protocol = window.location.protocol === "https:" ? "wss" : "ws";
  const hostname = window.location.hostname || "127.0.0.1";
  const bridgePort = import.meta.env.VITE_MISSION_BRIDGE_PORT ?? "8765";
  return `${protocol}://${hostname}:${bridgePort}/ws`;
};

export function useMissionData() {
  const [snapshot, setSnapshot] = useState<MissionSnapshot>(initialMockSnapshot);
  const [gatewayState, setGatewayState] = useState<GatewayConnectionState>("disconnected");
  const [bridgeState, setBridgeState] = useState<BridgeConnectionState>("disconnected");
  const [pendingCommand, setPendingCommand] = useState<MissionCommand | null>(null);
  const gatewayRef = useRef<WebSocketMissionGateway | null>(null);
  const lastSnapshotAtRef = useRef<number>(0);
  const lastBridgeStateRef = useRef<GatewayConnectionState>("disconnected");
  const lastCommandSentAtRef = useRef<number>(0);

  useEffect(() => {
    const id = window.setInterval(() => {
      const ageMs = Date.now() - lastSnapshotAtRef.current;

      if (gatewayState === "connected") {
        setBridgeState(ageMs > 2600 ? "degraded" : "connected");
        return;
      }

      if (gatewayState === "reconnecting") {
        setBridgeState("reconnecting");
        return;
      }

      setBridgeState("disconnected");
    }, 800);

    return () => window.clearInterval(id);
  }, [gatewayState]);

  useEffect(() => {
    const url = resolveBridgeWsUrl();
    const gateway = new WebSocketMissionGateway({ url });
    gatewayRef.current = gateway;

    const unsubs: (() => void)[] = [];

    unsubs.push(
      gateway.subscribeConnectionState((state) => {
        const prev = lastBridgeStateRef.current;
        lastBridgeStateRef.current = state;
        setGatewayState(state);

        if (state === "connected") {
          if (prev === "reconnecting" || prev === "disconnected") {
            setSnapshot((prevSnapshot) => withEvent(prevSnapshot, uiEvent("info", "Bridge reconnected.")));
          }
        } else if (state === "reconnecting") {
          setSnapshot((prevSnapshot) => withEvent(prevSnapshot, uiEvent("warn", "Bridge disconnected. Reconnecting...")));
        } else if (state === "disconnected") {
          setSnapshot((prevSnapshot) => withEvent(prevSnapshot, uiEvent("error", "Bridge disconnected.")));
        }
      }),
    );

    unsubs.push(
      gateway.subscribe((incoming) => {
        lastSnapshotAtRef.current = Date.now();
        setSnapshot((prev) => ({ ...incoming, events: mergeEvents(incoming.events, prev.events) }));
      }),
    );

    gateway
      .connect()
      .catch(() => {
        setSnapshot((prev) =>
          withEvent(prev, {
            id: `ui-${crypto.randomUUID()}`,
            timestampIso: new Date().toISOString(),
            level: "warn",
            message: "Live ROS bridge unavailable. Entering reconnect mode.",
          }),
        );
      });

    return () => {
      unsubs.forEach((fn) => fn());
      gateway.disconnect();
      gatewayRef.current = null;
    };
  }, []);

  const sendMissionCommand = async (command: MissionCommand): Promise<void> => {
    const now = Date.now();

    if (pendingCommand) {
      setSnapshot((prev) => withEvent(prev, uiEvent("warn", `Command ignored (${prettyCommand(command)}): another command is in flight.`)));
      return;
    }

    if (now - lastCommandSentAtRef.current < 700) {
      setSnapshot((prev) => withEvent(prev, uiEvent("warn", `Command throttled (${prettyCommand(command)}): please wait.`)));
      return;
    }

    lastCommandSentAtRef.current = now;
    setPendingCommand(command);
    setSnapshot((prev) => withEvent(prev, uiEvent("info", `Command sent: ${prettyCommand(command)}.`)));

    try {
      const detail = await gatewayRef.current?.sendCommand(command);
      setSnapshot((prev) => withEvent(prev, uiEvent("info", `Command acknowledged (${prettyCommand(command)}): ${detail ?? "ok"}`)));
    } catch (error) {
      setSnapshot((prev) =>
        withEvent(prev, {
          id: `ui-${crypto.randomUUID()}`,
          timestampIso: new Date().toISOString(),
          level: "error",
          message: `Command failed (${prettyCommand(command)}): ${error instanceof Error ? error.message : "unknown error"}`,
        }),
      );
    } finally {
      setPendingCommand(null);
    }
  };

  const cameraHealthSummary = useMemo(() => {
    const up = snapshot.cameras.filter((camera) => camera.status === "healthy").length;
    return `${up}/${snapshot.cameras.length} healthy`;
  }, [snapshot.cameras]);

  return {
    snapshot,
    sendMissionCommand,
    cameraHealthSummary,
    bridgeState,
    pendingCommand,
  };
}
