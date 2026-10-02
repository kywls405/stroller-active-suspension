"use client";

import { useState } from "react";
import { useLiveTelemetry } from "../hooks/useLiveTelemetry";
import { useVibrationDisplay } from "../hooks/useVibrationDisplay";
import { decodeFaults, faultCodeForDisplay, formatNumber, MODE_NAMES, MOTOR_NAMES, STATE_NAMES } from "../lib/telemetry";
import { AppShell } from "./AppShell";
import { LineChart, type ChartSeries } from "./LineChart";

const AXIS_COLORS = ["#29b6a6", "#f1a33c", "#8c7cf0"];
const MOTOR_COLORS = ["#2da9f7", "#29b6a6", "#f1a33c", "#ec6f74"];

function StatusDot({ tone = "muted" }: { tone?: "good" | "warn" | "bad" | "muted" }) {
  return <span className={`status-dot ${tone}`} aria-hidden="true" />;
}

function MetricCard({ label, value, detail, tone = "muted" }: { label: string; value: string; detail: string; tone?: "good" | "warn" | "bad" | "muted" }) {
  return <article className="metric-card"><div className="metric-label"><StatusDot tone={tone} />{label}</div><strong>{value}</strong><p>{detail}</p></article>;
}

export function DashboardApp() {
  const {
    latest, history, deviceStatus, backendConnected,
    recording, recordingBusy, toggleRecording,
    activeRequested, activeBusy, setActive,
    settings,
  } = useLiveTelemetry();
  const [recordingError, setRecordingError] = useState("");
  const [activeError, setActiveError] = useState("");
  const data = latest?.data;
  const graphHistory = history.filter((sample) => sample.server_time_ms >= (latest?.server_time_ms ?? 0) - settings.timeWindow * 1000);
  const timestamps = graphHistory.map((sample) => sample.server_time_ms);
  const vibration = useVibrationDisplay(history, settings.rmsWindow, settings.rmsNoiseFloor, backendConnected);
  const vibrationLabel = { ready: "추정 저감률", low: "낮은 진동 · 산출 대기", waiting: "데이터 수집 중", missing: "측정 불가 · IMU 누락", disconnected: "측정 불가 · 수신 단절" }[vibration.status];
  const displayedFaultCode = faultCodeForDisplay(data?.system.fault);
  const faults = decodeFaults(displayedFaultCode);
  const quality = deviceStatus?.quality ?? "disconnected";
  const qualityTone = quality === "healthy" ? "good" : quality === "delayed" ? "warn" : "bad";
  const stale = quality !== "healthy";
  const activeConfirmed = data?.system.state === 3 && data?.system.mode === 2;
  const effectiveActive = activeRequested || activeConfirmed;

  const accelSeries = (source: "chassis" | "seat"): ChartSeries[] => [0, 1, 2]
    .filter((axis) => settings.visibleAxes[axis])
    .map((axis) => ({
      label: `${source === "chassis" ? "차체" : "좌석"} ${["X", "Y", "Z"][axis]}`,
      color: AXIS_COLORS[axis],
      values: graphHistory.map((sample) => sample.data[source].accel_mps2[axis]),
    }));
  const gyroSeries: ChartSeries[] = [
    { label: "차체 Pitch", color: "#2da9f7", values: graphHistory.map((sample) => sample.data.chassis.gyro_rads[1]) },
    { label: "좌석 Pitch", color: "#f1a33c", values: graphHistory.map((sample) => sample.data.seat.gyro_rads[1]) },
  ];
  const motorSeries = (key: "duty" | "count" | "speed_cps"): ChartSeries[] => MOTOR_NAMES.map((name, index) => ({
    label: name,
    color: MOTOR_COLORS[index],
    values: graphHistory.map((sample) => sample.data.motors[key][index]),
  }));

  const record = async () => {
    setRecordingError("");
    try { await toggleRecording(); }
    catch (error) { setRecordingError(error instanceof Error ? error.message : "기록 상태를 바꾸지 못했습니다."); }
  };

  const toggleActive = async () => {
    const next = !effectiveActive;
    if (next && !window.confirm("액티브 서스펜션 제어를 시작할까요?")) return;
    setActiveError("");
    try { await setActive(next); }
    catch (error) { setActiveError(error instanceof Error ? error.message : "제어 명령을 전달하지 못했습니다."); }
  };

  // Explicit OFF is available even when the toggle already looks OFF. v8
  // requires OFF -> ON after boot/protective stop; no page-load auto command.
  const stopActive = async () => {
    setActiveError("");
    try { await setActive(false); }
    catch (error) { setActiveError(error instanceof Error ? error.message : "정지 명령을 전달하지 못했습니다. 물리적으로 전원을 차단하세요."); }
  };

  return (
    <AppShell>
      <header className="topbar">
        <div><span className="eyebrow">LIVE SYSTEM TELEMETRY</span><h1>승차감 모니터</h1></div>
        <div className="top-actions">
          <span className={`connection-chip ${quality}`}><StatusDot tone={qualityTone} />{quality === "healthy" ? "실시간 연결" : quality === "delayed" ? "수신 지연" : "연결 대기"}</span>
          <button className="active-control-button off" onClick={stopActive} disabled={activeBusy || !backendConnected}
            title="v8: 부팅 또는 보호 정지 후 이 OFF 명령을 보낸 뒤 ACTIVE ON으로 시작합니다. 물리 비상정지 장치는 아닙니다.">
            정지 / OFF
          </button>
          <button
            className={`active-control-button ${effectiveActive ? "on" : "off"}`}
            onClick={toggleActive}
            disabled={activeBusy}
          >
            <span className="active-switch"><i /></span>
            {activeBusy ? "명령 전송 중" : effectiveActive ? "ACTIVE ON" : "ACTIVE OFF"}
          </button>
          <button className={`record-button ${recording ? "recording" : ""}`} onClick={record} disabled={recordingBusy || !backendConnected}>
            <span />{recordingBusy ? "처리 중" : recording ? "기록 정지" : "기록 시작"}
          </button>
        </div>
      </header>

      {recordingError && <div className="notice error">{recordingError}</div>}
      {activeError && <div className="notice error">{activeError}</div>}
      {activeRequested && !activeConfirmed && <div className="notice warning">ON 명령을 보냈지만 STM32는 아직 활성 상태가 아닙니다. 준비 또는 보호 정지 상태를 확인하세요. v8은 부팅·보호 정지 후 정지 / OFF → ACTIVE ON이 필요하며 자동 재시작하지 않습니다.</div>}
      {data?.system.state === 4 && displayedFaultCode === 0 && <div className="notice warning">STM32가 제어를 중지했습니다. v8의 구동 빈도·응답 보호 사유는 diag web status 로그에서 확인할 수 있습니다. 원인 확인 없이 재시작하지 마세요.</div>}
      {faults.length > 0 && <div className="fault-banner"><strong>FAULT 0x{displayedFaultCode.toString(16).padStart(4, "0").toUpperCase()}</strong><span>{faults.join(" · ")}</span></div>}

      <section className={`metrics-grid ${stale ? "stale" : ""}`}>
        <MetricCard label="Backend / Arduino" value={backendConnected && deviceStatus?.connected ? "CONNECTED" : "WAITING"} detail={`${formatNumber(latest?.metrics.backend_rate_hz ?? deviceStatus?.backend_rate_hz, 0)} packets/s`} tone={backendConnected && deviceStatus?.connected ? qualityTone : "bad"} />
        <MetricCard label="STM32 UART" value={data?.links.stm32_uart_ok ? "HEALTHY" : "NO DATA"} detail={`packet age ${formatNumber(data?.links.stm32_packet_age_ms, 1)} ms`} tone={data?.links.stm32_uart_ok ? "good" : "bad"} />
        <MetricCard label="SYSTEM STATE" value={data?.system.state === null ? "NO STM32" : STATE_NAMES[data?.system.state ?? 0] ?? "UNKNOWN"} detail={data?.system.mode === null ? "NO CONTROL DATA" : MODE_NAMES[data?.system.mode ?? 0] ?? "UNKNOWN MODE"} tone={data?.system.state === 4 ? "bad" : data?.system.state === 3 ? "good" : "muted"} />
        <MetricCard label="WI-FI SIGNAL" value={`${data?.links.wifi_rssi_dbm ?? "—"} dBm`} detail={data?.links.wifi_rssi_dbm && data.links.wifi_rssi_dbm > -60 ? "신호 양호" : "신호 확인 필요"} tone={data?.links.wifi_rssi_dbm && data.links.wifi_rssi_dbm > -70 ? "good" : "warn"} />
        <MetricCard label="PACKET LOSS" value={`${deviceStatus?.packet_loss_total ?? 0}`} detail={`STM32 drop ${data?.timing.stm32_tx_drop_count ?? "—"}`} tone={(deviceStatus?.packet_loss_total ?? 0) > 0 ? "warn" : "good"} />
      </section>

      <section className="dashboard-grid">
        <article className="panel wide"><div className="panel-head"><div><span className="section-index">01</span><h3>차체 가속도</h3></div><small>m/s²</small></div><LineChart timestamps={timestamps} series={accelSeries("chassis")} unit="m/s²" /></article>
        <article className="panel"><div className="panel-head"><div><span className="section-index">02</span><h3>진동 감쇠</h3></div><small>{settings.rmsWindow} sec RMS</small></div>
          <div className="rms-visual"><div className={`rms-number ${vibration.status !== "ready" ? "rms-muted" : ""}`}><strong>{formatNumber(vibration.reduction, 1)}<small>%</small></strong><span role="status">{vibrationLabel}</span></div><div className="rms-bars"><label>차체 <span>{formatNumber(vibration.chassis, 3)}</span></label><i><b style={{ width: `${Math.min(100, (vibration.chassis ?? 0) * 100)}%` }} /></i><label>좌석 <span>{formatNumber(vibration.seat, 3)}</span></label><i className="seat"><b style={{ width: `${Math.min(100, (vibration.seat ?? 0) * 100)}%` }} /></i></div></div>
          <div className="rms-foot"><span>전달률</span><strong>{formatNumber(vibration.transmissibility, 3)}</strong></div>
        </article>
        <article className="panel"><div className="panel-head"><div><span className="section-index">03</span><h3>좌석 가속도</h3></div><small>m/s²</small></div><LineChart timestamps={timestamps} series={accelSeries("seat")} unit="m/s²" /></article>
        <article className="panel"><div className="panel-head"><div><span className="section-index">04</span><h3>Pitch 각속도</h3></div><small>rad/s</small></div><LineChart timestamps={timestamps} series={gyroSeries} unit="rad/s" /></article>
      </section>

      <section className="motor-output-row">
        <article className="panel"><div className="panel-head"><div><span className="section-index">05</span><h3>STM32 적용 PWM 출력</h3></div><small>applied signed duty · FL / FR / RL / RR</small></div><LineChart timestamps={timestamps} series={motorSeries("duty")} unit="duty" /></article>
        <section className="motor-channel-panel" aria-labelledby="motor-channel-heading">
          <h2 id="motor-channel-heading">모터 채널</h2>
          <div className="motor-grid">
            {MOTOR_NAMES.map((name, index) => <article className={`motor-card ${data?.motors.limit_active[index] ? "limit" : ""}`} key={name}><header><span style={{ background: MOTOR_COLORS[index] }}>{name}</span><b>{data?.motors.enabled[index] === null || data?.motors.enabled[index] === undefined ? "NO DATA" : data.motors.enabled[index] ? "DRIVE" : "COAST"}</b></header><div className="motor-duty"><strong>{formatNumber(data?.motors.duty[index], 3)}</strong><small>APPLIED DUTY</small></div><dl className="motor-state"><div><dt>STATE</dt><dd>{data?.motors.enabled[index] === null || data?.motors.enabled[index] === undefined ? "NO DATA" : data.motors.enabled[index] ? "PWM" : "COAST"}</dd></div></dl>{data?.motors.limit_active[index] && <p className="limit-label">LIMIT ACTIVE</p>}</article>)}
          </div>
        </section>
      </section>

      <footer className="system-footer"><span>SEQ {data?.seq ?? "—"}</span><span>CONTROL {data?.timing.control_period_us ?? "—"} μs</span><span>SCHEMA v{data?.schema_version ?? 1}</span><span>{activeConfirmed ? "ACTIVE CONTROL ENABLED" : "ACTIVE CONTROL DISABLED"}</span></footer>
    </AppShell>
  );
}
