import { MissionCommand, MissionSnapshot } from "../types/mission";

export interface MissionGateway {
  connect: () => Promise<void>;
  disconnect: () => void;
  subscribe: (listener: (snapshot: MissionSnapshot) => void) => () => void;
  subscribeConnectionState: (listener: (state: GatewayConnectionState) => void) => () => void;
  sendCommand: (command: MissionCommand) => Promise<string>;
}

export type GatewayConnectionState = "connected" | "reconnecting" | "disconnected";

interface CommandMessage {
  type: "command";
  command: MissionCommand;
  requestId: string;
}

interface SnapshotMessage {
  type: "snapshot";
  payload: MissionSnapshot;
}

interface CommandResultMessage {
  type: "command_result";
  ok: boolean;
  command: MissionCommand;
  detail: string;
  requestId?: string;
}

type BridgeMessage = SnapshotMessage | CommandResultMessage;

export interface WebSocketMissionGatewayConfig {
  url: string;
}

export class WebSocketMissionGateway implements MissionGateway {
  private readonly config: WebSocketMissionGatewayConfig;
  private socket: WebSocket | null = null;
  private readonly listeners = new Set<(snapshot: MissionSnapshot) => void>();
  private readonly connectionListeners = new Set<(state: GatewayConnectionState) => void>();
  private readonly pending = new Map<string, { command: MissionCommand; resolve: (detail: string) => void; reject: (error: Error) => void; timeoutId: number }>();
  private shouldReconnect = true;
  private reconnectAttempt = 0;
  private reconnectTimer: number | null = null;
  private currentState: GatewayConnectionState = "disconnected";

  constructor(config: WebSocketMissionGatewayConfig) {
    this.config = config;
  }

  async connect(): Promise<void> {
    if (this.socket && (this.socket.readyState === WebSocket.OPEN || this.socket.readyState === WebSocket.CONNECTING)) {
      return;
    }

    this.shouldReconnect = true;
    await this.openSocket();
  }

  disconnect(): void {
    this.shouldReconnect = false;
    this.setConnectionState("disconnected");
    if (this.reconnectTimer !== null) {
      window.clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
    if (this.socket) {
      this.socket.close();
      this.socket = null;
    }
    this.pending.forEach(({ reject, timeoutId, command }) => {
      window.clearTimeout(timeoutId);
      reject(new Error(`Command cancelled: ${command}`));
    });
    this.pending.clear();
  }

  subscribe(listener: (snapshot: MissionSnapshot) => void): () => void {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }

  subscribeConnectionState(listener: (state: GatewayConnectionState) => void): () => void {
    this.connectionListeners.add(listener);
    listener(this.currentState);
    return () => {
      this.connectionListeners.delete(listener);
    };
  }

  async sendCommand(command: MissionCommand): Promise<string> {
    if (!this.socket || this.socket.readyState !== WebSocket.OPEN) {
      throw new Error("Mission bridge is not connected.");
    }

    const requestId = `${command}-${Date.now()}-${Math.random().toString(16).slice(2, 8)}`;

    return await new Promise<string>((resolve, reject) => {
      const timeoutId = window.setTimeout(() => {
        const pending = this.pending.get(requestId);
        if (!pending) {
          return;
        }
        pending.reject(new Error(`Command timeout: ${command}`));
        this.pending.delete(requestId);
      }, 3000);

      this.pending.set(requestId, { command, resolve, reject, timeoutId });
      const payload: CommandMessage = { type: "command", command, requestId };
      this.socket?.send(JSON.stringify(payload));
    });
  }

  private async openSocket(): Promise<void> {
    await new Promise<void>((resolve, reject) => {
      const socket = new WebSocket(this.config.url);
      this.socket = socket;

      let settled = false;
      socket.onopen = () => {
        settled = true;
        this.reconnectAttempt = 0;
        this.setConnectionState("connected");
        resolve();
      };

      socket.onerror = () => {
        if (!settled) {
          settled = true;
          this.setConnectionState(this.shouldReconnect ? "reconnecting" : "disconnected");
          reject(new Error("Mission bridge connection failed."));
        }
      };

      socket.onclose = () => {
        this.socket = null;
        this.rejectPendingCommands("Bridge connection closed.");
        if (this.shouldReconnect) {
          this.setConnectionState("reconnecting");
          this.scheduleReconnect();
        } else {
          this.setConnectionState("disconnected");
        }
      };

      socket.onmessage = (event) => this.handleMessage(event.data);
    });
  }

  private scheduleReconnect(): void {
    if (!this.shouldReconnect || this.reconnectTimer !== null) {
      return;
    }

    const baseDelayMs = 500;
    const maxDelayMs = 6000;
    const expDelay = Math.min(maxDelayMs, baseDelayMs * 2 ** this.reconnectAttempt);
    const jitteredDelay = Math.round(expDelay * (0.8 + Math.random() * 0.4));

    this.reconnectTimer = window.setTimeout(() => {
      this.reconnectTimer = null;
      this.reconnectAttempt += 1;
      this.openSocket().catch(() => {
        if (this.shouldReconnect) {
          this.scheduleReconnect();
        }
      });
    }, jitteredDelay);
  }

  private rejectPendingCommands(reason: string): void {
    this.pending.forEach(({ reject, timeoutId }) => {
      window.clearTimeout(timeoutId);
      reject(new Error(reason));
    });
    this.pending.clear();
  }

  private setConnectionState(state: GatewayConnectionState): void {
    if (this.currentState === state) {
      return;
    }
    this.currentState = state;
    this.connectionListeners.forEach((listener) => listener(state));
  }

  private handleMessage(rawData: string): void {
    try {
      const message = JSON.parse(rawData) as BridgeMessage;
      if (message.type === "snapshot") {
        this.listeners.forEach((listener) => listener(message.payload));
        return;
      }

      if (message.type === "command_result") {
        const key = message.requestId;
        if (!key) {
          return;
        }

        const pending = this.pending.get(key);
        if (!pending) {
          return;
        }

        window.clearTimeout(pending.timeoutId);
        if (message.ok) {
          pending.resolve(message.detail);
        } else {
          pending.reject(new Error(message.detail));
        }
        this.pending.delete(key);
      }
    } catch {
      // Ignore malformed websocket payloads to keep UI resilient.
    }
  }
}
