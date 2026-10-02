import type { Number3 } from "../types/telemetry";

export const STATE_NAMES = ["BOOT", "INIT", "DISARMED", "ARMED", "FAULT"] as const;
export const MODE_NAMES = ["MANUAL", "POSITION", "IMU DAMPING"] as const;
export const MOTOR_NAMES = ["FL", "FR", "RL", "RR"] as const;
export const FAULT_NAMES = [
  "IMU_INIT_FAILED",
  "IMU_SPI_ERROR",
  "UART2_ERROR",
  "CONTROL_OVERRUN",
  "INVALID_MOTOR_COMMAND",
  "ENCODER_INVALID",
  "MOTOR_INIT_FAILED",
  "ENCODER_INIT_FAILED",
  "SCHEDULER_INIT_FAILED",
  "INVALID_CONTROL_DT",
  "INVALID_CONTROL_OUTPUT",
  "ENCODER_DELTA_EXCEEDED",
  "POSITION_LIMIT",
  "COMMAND_TIMEOUT",
  "EMERGENCY_STOP",
  "INTERNAL_STATE",
] as const;

export interface DashboardSettings {
  backendUrl: string;
  timeWindow: number;
  refreshRate: number;
  rmsWindow: number;
  rmsNoiseFloor: number;
  decimals: number;
  visibleAxes: [boolean, boolean, boolean];
}

export const DEFAULT_SETTINGS: DashboardSettings = {
  backendUrl: "http://localhost:8000",
  timeWindow: 12,
  refreshRate: 12,
  rmsWindow: 8,
  rmsNoiseFloor: 0.05,
  decimals: 2,
  visibleAxes: [true, true, true],
};

export function loadSettings(): DashboardSettings {
  if (typeof window === "undefined") return DEFAULT_SETTINGS;
  try {
    const stored = JSON.parse(localStorage.getItem("stroller-dashboard-settings") || "{}");
    const settings = { ...DEFAULT_SETTINGS, ...stored };
    // Migrate the previous 4-second default when display stabilization is new.
    if (stored.rmsNoiseFloor === undefined) settings.rmsWindow = Math.max(8, settings.rmsWindow);
    settings.rmsWindow = Math.min(30, Math.max(6, Number(settings.rmsWindow) || 8));
    settings.rmsNoiseFloor = Math.min(1, Math.max(0.001, Number(settings.rmsNoiseFloor) || 0.05));
    return settings;
  } catch {
    return DEFAULT_SETTINGS;
  }
}

export function saveSettings(settings: DashboardSettings) {
  localStorage.setItem("stroller-dashboard-settings", JSON.stringify(settings));
}

export function decodeFaults(code: number | null | undefined): string[] {
  if (code === null || code === undefined) return [];
  return FAULT_NAMES.filter((_, bit) => (code & (1 << bit)) !== 0);
}

// Only the dashboard banner ignores this known encoder-delta issue.
// Keep the original telemetry and STM32 system state unchanged.
export function faultCodeForDisplay(code: number | null | undefined): number {
  return (code ?? 0) & ~(1 << 11);
}

export function dynamicRms(values: Array<number | null>): number | null {
  const clean = values.filter((value): value is number => value !== null && Number.isFinite(value));
  if (!clean.length) return null;
  const mean = clean.reduce((sum, value) => sum + value, 0) / clean.length;
  return Math.sqrt(clean.reduce((sum, value) => sum + (value - mean) ** 2, 0) / clean.length);
}

export function vectorMagnitude(vector: Number3): number | null {
  if (vector.some((value) => value === null)) return null;
  return Math.sqrt(vector.reduce<number>((sum, value) => sum + Number(value) ** 2, 0));
}

export function formatNumber(value: number | null | undefined, decimals = 2) {
  return value === null || value === undefined || !Number.isFinite(value) ? "—" : value.toFixed(decimals);
}

export function formatDuration(milliseconds: number) {
  const totalSeconds = Math.max(0, Math.floor(milliseconds / 1000));
  const minutes = Math.floor(totalSeconds / 60);
  const seconds = totalSeconds % 60;
  return `${minutes}분 ${seconds.toString().padStart(2, "0")}초`;
}

export function toWebSocketUrl(httpUrl: string) {
  return httpUrl.replace(/^http/, "ws");
}
