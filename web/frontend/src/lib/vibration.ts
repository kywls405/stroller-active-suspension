import type { TelemetryEnvelope } from "../types/telemetry";

export const RMS_SMOOTHING_SECONDS = 1.5;
export type VibrationStatus = "waiting" | "missing" | "disconnected" | "low" | "ready";
export interface VibrationDisplay {
  status: VibrationStatus;
  chassis: number | null;
  seat: number | null;
  transmissibility: number | null;
  reduction: number | null;
  timestamp: number | null;
}

export function emptyVibration(status: VibrationStatus = "waiting"): VibrationDisplay {
  return { status, chassis: null, seat: null, transmissibility: null, reduction: null, timestamp: null };
}

function magnitude(vector: Array<number | null>): number | null {
  if (vector.length !== 3 || vector.some((v) => v === null || !Number.isFinite(v))) return null;
  return Math.hypot(...vector as number[]);
}

function rms(values: number[]): number {
  const mean = values.reduce((sum, value) => sum + value, 0) / values.length;
  return Math.sqrt(values.reduce((sum, value) => sum + (value - mean) ** 2, 0) / values.length);
}

// Compare paired, contiguous sensor samples only; do not bridge a dropout.
export function measureVibration(
  history: TelemetryEnvelope[], windowSeconds: number, now: number, connected = true,
): VibrationDisplay {
  const latest = history[history.length - 1];
  if (!connected || (latest && now - latest.server_time_ms > 500)) return emptyVibration("disconnected");
  if (!latest) return emptyVibration();
  const paired: Array<{ time: number; chassis: number; seat: number }> = [];
  for (const sample of history) {
    if (sample.server_time_ms < now - windowSeconds * 1000) continue;
    const chassis = magnitude(sample.data.chassis.accel_mps2);
    const seat = magnitude(sample.data.seat.accel_mps2);
    if (!sample.data.links.stm32_uart_ok || chassis === null || seat === null) {
      paired.length = 0;
      continue;
    }
    const previous = paired[paired.length - 1];
    if (previous && (sample.server_time_ms - previous.time > 500 || sample.server_time_ms < previous.time)) paired.length = 0;
    if (paired[paired.length - 1]?.time === sample.server_time_ms) continue;
    paired.push({ time: sample.server_time_ms, chassis, seat });
  }
  if (!paired.length) return emptyVibration("missing");
  const enough = paired.length >= 8 && paired[paired.length - 1].time - paired[0].time >= windowSeconds * 900;
  return {
    ...emptyVibration(enough ? "ready" : "waiting"),
    chassis: rms(paired.map((sample) => sample.chassis)),
    seat: rms(paired.map((sample) => sample.seat)),
    timestamp: latest.server_time_ms,
  };
}

// Smooth RMS before division. Keep negative reduction (amplification) visible.
export function stabilizeVibration(
  measured: VibrationDisplay, previous: VibrationDisplay | null, noiseFloor: number,
): VibrationDisplay {
  if (measured.status !== "ready" || measured.chassis === null || measured.seat === null || measured.timestamp === null) return measured;
  const reusable = previous && (previous.status === "ready" || previous.status === "low") &&
    previous.timestamp !== null && measured.timestamp >= previous.timestamp && measured.timestamp - previous.timestamp <= 500;
  const dt = reusable ? (measured.timestamp - previous.timestamp!) / 1000 : 0;
  const alpha = reusable ? 1 - Math.exp(-dt / RMS_SMOOTHING_SECONDS) : 1;
  const chassis = reusable ? previous.chassis! + alpha * (measured.chassis - previous.chassis!) : measured.chassis;
  const seat = reusable ? previous.seat! + alpha * (measured.seat - previous.seat!) : measured.seat;
  const floor = Math.max(0.001, noiseFloor);
  const threshold = previous?.status === "ready" ? floor * 0.8 : floor * 1.2;
  const low = measured.chassis < threshold || chassis < threshold;
  const transmissibility = low ? null : seat / chassis;
  return {
    ...measured, status: low ? "low" : "ready", chassis, seat, transmissibility,
    reduction: transmissibility === null ? null : (1 - transmissibility) * 100,
  };
}
