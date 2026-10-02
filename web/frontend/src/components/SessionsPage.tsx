"use client";

import Link from "next/link";
import { useEffect, useState } from "react";
import { formatDuration } from "../lib/telemetry";
import { api } from "../services/api";
import type { RecordingSession } from "../types/telemetry";
import { AppShell } from "./AppShell";

export function SessionsPage() {
  const [sessions, setSessions] = useState<RecordingSession[]>([]);
  const [loading, setLoading] = useState(true);
  const [error, setError] = useState("");

  const load = () => {
    setLoading(true);
    api.sessions().then(setSessions).catch((reason) => setError(reason.message)).finally(() => setLoading(false));
  };
  useEffect(() => {
    let cancelled = false;
    api.sessions()
      .then((items) => { if (!cancelled) setSessions(items); })
      .catch((reason) => { if (!cancelled) setError(reason.message); })
      .finally(() => { if (!cancelled) setLoading(false); });
    return () => { cancelled = true; };
  }, []);

  const remove = async (session: RecordingSession) => {
    if (!window.confirm(`#${session.id} 기록을 영구 삭제할까요? 이 작업은 되돌릴 수 없습니다.`)) return;
    try { await api.deleteSession(session.id); load(); }
    catch (reason) { setError(reason instanceof Error ? reason.message : "삭제하지 못했습니다."); }
  };

  return (
    <AppShell>
      <header className="topbar page-heading"><div><span className="eyebrow">RECORDED RUNS</span><h1>기록 세션</h1><p>완료된 실험을 비교하고 원본 데이터를 내보냅니다.</p></div><button className="ghost-button" onClick={load}>새로고침</button></header>
      {error && <div className="notice error">{error}</div>}
      <section className="session-summary">
        <article><span>전체 세션</span><strong>{sessions.length}</strong></article>
        <article><span>전체 샘플</span><strong>{sessions.reduce((sum, session) => sum + session.sample_count, 0).toLocaleString()}</strong></article>
        <article><span>Fault 포함</span><strong>{sessions.filter((session) => session.fault_occurred).length}</strong></article>
      </section>
      <section className="table-panel">
        {loading ? <div className="empty-state">기록 목록을 불러오는 중입니다.</div> : sessions.length === 0 ? <div className="empty-state"><strong>아직 저장된 세션이 없습니다.</strong><p>실시간 화면에서 기록 시작을 누르면 이곳에 세션이 생깁니다.</p></div> : (
          <div className="table-scroll"><table><thead><tr><th>세션</th><th>시작 시각</th><th>길이</th><th>샘플</th><th>데이터 상태</th><th>메모</th><th aria-label="작업" /></tr></thead><tbody>
            {sessions.map((session) => <tr key={session.id}><td><Link href={`/sessions/${session.id}`} className="session-link">RUN #{session.id.toString().padStart(3, "0")}</Link>{session.active && <span className="live-tag">REC</span>}</td><td>{new Date(session.started_at_ms).toLocaleString("ko-KR")}</td><td>{formatDuration(session.duration_ms)}</td><td>{session.sample_count.toLocaleString()}</td><td><span className={`health-label ${session.fault_occurred ? "bad" : "good"}`}>{session.fault_occurred ? "FAULT 포함" : "정상"}</span>{session.connection_loss_count > 0 && <small>loss {session.connection_loss_count}</small>}</td><td className="notes-cell">{session.notes || "—"}</td><td><div className="row-actions"><a href={api.exportUrl(session.id)} download>CSV</a><button onClick={() => remove(session)} disabled={session.active}>삭제</button></div></td></tr>)}
          </tbody></table></div>
        )}
      </section>
    </AppShell>
  );
}
