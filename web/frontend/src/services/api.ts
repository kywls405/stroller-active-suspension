import { loadSettings } from "../lib/telemetry";
import type { AnalysisSummary, ControlStatus, RecordingSession, TelemetryEnvelope } from "../types/telemetry";

async function request<T>(path: string, init?: RequestInit): Promise<T> {
  const response = await fetch(`${loadSettings().backendUrl}${path}`, {
    ...init,
    headers: { "Content-Type": "application/json", ...(init?.headers || {}) },
  });
  if (!response.ok) {
    const detail = await response.json().catch(() => ({ detail: response.statusText }));
    throw new Error(detail.detail || "요청을 처리하지 못했습니다.");
  }
  return response.json() as Promise<T>;
}

export const api = {
  health: () => request<{ status: string; active_recording_id: number | null }>("/api/health"),
  latest: () => request<TelemetryEnvelope>("/api/live/latest"),
  activeControl: () => request<ControlStatus>("/api/control/active"),
  setActiveControl: (enabled: boolean) =>
    request<ControlStatus>("/api/control/active", {
      method: "POST",
      body: JSON.stringify({ device_id: "stroller-01", enabled }),
    }),
  startRecording: (notes = "") =>
    request<RecordingSession>("/api/recordings/start", {
      method: "POST",
      body: JSON.stringify({ device_id: "stroller-01", notes, configuration: { axis_sign_version: "bench-unverified" } }),
    }),
  stopRecording: () => request<RecordingSession>("/api/recordings/stop", { method: "POST", body: "{}" }),
  sessions: () => request<RecordingSession[]>("/api/recordings"),
  session: (id: number) => request<RecordingSession>(`/api/recordings/${id}`),
  samples: (id: number) => request<{ samples: TelemetryEnvelope[] }>(`/api/recordings/${id}/samples?limit=2000`),
  analysis: (id: number) => request<AnalysisSummary>(`/api/recordings/${id}/analysis`),
  deleteSession: (id: number) => request<{ deleted: boolean }>(`/api/recordings/${id}?confirm=true`, { method: "DELETE" }),
  exportUrl: (id: number) => `${loadSettings().backendUrl}/api/recordings/${id}/export.csv`,
};
