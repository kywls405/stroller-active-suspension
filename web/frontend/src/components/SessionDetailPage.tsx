"use client";

import Link from "next/link";
import { useEffect, useMemo, useState } from "react";
import { formatDuration, formatNumber, MOTOR_NAMES } from "../lib/telemetry";
import { api } from "../services/api";
import type { AnalysisSummary, RecordingSession, TelemetryEnvelope } from "../types/telemetry";
import { AppShell } from "./AppShell";
import { LineChart, type ChartSeries } from "./LineChart";

export function SessionDetailPage({ id }: { id: number }) {
  const [session, setSession] = useState<RecordingSession | null>(null);
  const [samples, setSamples] = useState<TelemetryEnvelope[]>([]);
  const [analysis, setAnalysis] = useState<AnalysisSummary | null>(null);
  const [motor, setMotor] = useState(0);
  const [error, setError] = useState("");

  useEffect(() => {
    Promise.all([api.session(id), api.samples(id), api.analysis(id)])
      .then(([sessionData, sampleData, analysisData]) => { setSession(sessionData); setSamples(sampleData.samples); setAnalysis(analysisData); })
      .catch((reason) => setError(reason.message));
  }, [id]);

  const timestamps = samples.map((sample) => sample.server_time_ms);
  const accelSeries: ChartSeries[] = useMemo(() => [
    { label: "차체 X", color: "#2da9f7", values: samples.map((sample) => sample.data.chassis.accel_mps2[0]) },
    { label: "좌석 X", color: "#f1a33c", values: samples.map((sample) => sample.data.seat.accel_mps2[0]) },
  ], [samples]);
  const motorSeries: ChartSeries[] = useMemo(() => [
    { label: `${MOTOR_NAMES[motor]} applied duty`, color: "#29b6a6", values: samples.map((sample) => sample.data.motors.duty[motor]) },
  ], [samples, motor]);

  return (
    <AppShell>
      <header className="topbar page-heading"><div><Link href="/sessions" className="back-link">← 기록 세션</Link><span className="eyebrow">SESSION REPLAY</span><h1>RUN #{id.toString().padStart(3, "0")}</h1><p>{session ? `${new Date(session.started_at_ms).toLocaleString("ko-KR")} · ${formatDuration(session.duration_ms)}` : "세션을 불러오는 중입니다."}</p></div>{session && <a className="primary-link" href={api.exportUrl(id)} download>CSV 내보내기</a>}</header>
      {error && <div className="notice error">{error}</div>}
      <section className="analysis-grid">
        <article><span>차체 RMS</span><strong>{formatNumber(analysis?.chassis.magnitude?.rms, 4)}</strong><small>m/s²</small></article>
        <article><span>좌석 RMS</span><strong>{formatNumber(analysis?.seat.magnitude?.rms, 4)}</strong><small>m/s²</small></article>
        <article className="accent"><span>추정 저감률</span><strong>{formatNumber(analysis?.reduction_percent, 1)}</strong><small>%</small></article>
        <article><span>전달률</span><strong>{formatNumber(analysis?.transmissibility, 3)}</strong><small>seat / chassis</small></article>
      </section>
      <section className="dashboard-grid detail-grid">
        <article className="panel wide"><div className="panel-head"><div><span className="section-index">A</span><h3>차체 / 좌석 가속도 비교</h3></div><small>{samples.length.toLocaleString()} points</small></div><LineChart timestamps={timestamps} series={accelSeries} unit="m/s²" gapMs={2_000} /></article>
        <article className="panel"><div className="panel-head"><div><span className="section-index">B</span><h3>STM32 적용 PWM 출력</h3></div><select aria-label="모터 선택" value={motor} onChange={(event) => setMotor(Number(event.target.value))}>{MOTOR_NAMES.map((name, index) => <option value={index} key={name}>{name}</option>)}</select></div><LineChart timestamps={timestamps} series={motorSeries} unit="duty" gapMs={2_000} /></article>
      </section>
      {session && <section className="configuration-card"><h3>세션 메타데이터</h3><dl><div><dt>장치</dt><dd>{session.device_id}</dd></div><div><dt>Schema</dt><dd>v{session.schema_version}</dd></div><div><dt>Sample</dt><dd>{session.sample_count.toLocaleString()}</dd></div><div><dt>축/부호 설정</dt><dd>{String(session.configuration.axis_sign_version || "미기록")}</dd></div></dl><p>{session.notes || "메모 없음"}</p></section>}
    </AppShell>
  );
}
