export type Number3 = [number | null, number | null, number | null];
export type Number4 = [number | null, number | null, number | null, number | null];
export type Boolean4 = [boolean | null, boolean | null, boolean | null, boolean | null];

export interface Telemetry {
  type: "stroller_telemetry";
  schema_version: 1;
  device_id: string;
  seq: number;
  arduino_time_us: number;
  stm32_time_us: number | null;
  system: { state: number | null; mode: number | null; fault: number | null };
  chassis: { accel_mps2: Number3; gyro_rads: Number3; rpy_deg: Number3 | null };
  seat: { accel_mps2: Number3; gyro_rads: Number3; rpy_deg: Number3 | null };
  motors: {
    duty: Number4;
    count: Number4;
    speed_cps: Number4;
    target: Number4;
    error: Number4;
    enabled: Boolean4;
    limit_active: Boolean4;
  };
  timing: { control_period_us: number | null; stm32_tx_drop_count: number | null };
  links: {
    stm32_uart_ok: boolean;
    stm32_packet_age_ms: number | null;
    stm32_packet_loss: number | null;
    wifi_rssi_dbm: number | null;
  };
}

export interface TelemetryEnvelope {
  event: "telemetry";
  server_time_ms: number;
  data: Telemetry;
  metrics: {
    packet_event?: string;
    packet_lost?: number;
    packet_loss_total?: number;
    backend_rate_hz?: number;
  };
}

export interface DeviceStatus {
  event: "device_status";
  device_id: string;
  connected: boolean;
  quality: "healthy" | "delayed" | "disconnected";
  last_seen_ms: number | null;
  age_ms: number | null;
  reason: string;
  invalid_message_count: number;
  packet_loss_total: number;
  backend_rate_hz: number;
}

export interface ControlStatus {
  event: "control_status";
  device_id: string;
  active_requested: boolean;
  command_id: number;
  last_command_ms: number | null;
  device_connected: boolean;
}

export interface RecordingSession {
  id: number;
  device_id: string;
  started_at_ms: number;
  ended_at_ms: number | null;
  duration_ms: number;
  sample_count: number;
  schema_version: number;
  notes: string;
  configuration: Record<string, unknown>;
  connection_loss_count: number;
  fault_occurred: boolean;
  active: boolean;
}

export interface AnalysisSummary {
  chassis: Record<string, { mean: number | null; stddev: number | null; rms: number | null; peak_to_peak: number | null }>;
  seat: Record<string, { mean: number | null; stddev: number | null; rms: number | null; peak_to_peak: number | null }>;
  transmissibility: number | null;
  reduction_percent: number | null;
  sample_count: number;
}
