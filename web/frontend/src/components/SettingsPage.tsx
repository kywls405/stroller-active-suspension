"use client";

import { useState } from "react";
import { DEFAULT_SETTINGS, loadSettings, saveSettings, type DashboardSettings } from "../lib/telemetry";
import { AppShell } from "./AppShell";

export function SettingsPage() {
  const [settings, setSettings] = useState<DashboardSettings>(loadSettings);
  const [saved, setSaved] = useState(false);
  const update = <K extends keyof DashboardSettings>(key: K, value: DashboardSettings[K]) => { setSettings((current) => ({ ...current, [key]: value })); setSaved(false); };
  const save = () => { saveSettings(settings); setSaved(true); };
  const reset = () => { setSettings(DEFAULT_SETTINGS); setSaved(false); };

  return (
    <AppShell>
      <header className="topbar page-heading"><div><span className="eyebrow">LOCAL PREFERENCES</span><h1>표시 설정</h1><p>그래프와 숫자 표시 방식을 이 브라우저에 저장합니다.</p></div></header>
      <section className="settings-layout">
        <div className="settings-panel">
          <div className="settings-group"><span className="section-index">01</span><div><h2>연결</h2><p>PC에서 실행 중인 대시보드 서버 주소입니다.</p><label>Backend URL<input type="url" value={settings.backendUrl} onChange={(event) => update("backendUrl", event.target.value)} /></label></div></div>
          <div className="settings-group"><span className="section-index">02</span><div><h2>실시간 그래프</h2><p>화면에 보이는 시간과 갱신 빈도를 조절합니다. 저감률은 기본 8초 RMS와 1.5초 평활화로 표시합니다.</p><div className="field-grid"><label>표시 시간 (초)<input type="number" min="3" max="60" value={settings.timeWindow} onChange={(event) => update("timeWindow", Number(event.target.value))} /></label><label>갱신률 (Hz)<input type="number" min="2" max="30" value={settings.refreshRate} onChange={(event) => update("refreshRate", Number(event.target.value))} /></label><label>RMS 구간 (초)<input type="number" min="6" max="30" value={settings.rmsWindow} onChange={(event) => update("rmsWindow", Number(event.target.value))} /></label><label>소수점 자리<input type="number" min="0" max="5" value={settings.decimals} onChange={(event) => update("decimals", Number(event.target.value))} /></label><label>차체 저진동 기준 (m/s²)<input type="number" min="0.001" max="1" step="0.001" value={settings.rmsNoiseFloor} onChange={(event) => update("rmsNoiseFloor", Number(event.target.value))} /></label></div><p>저진동 기준 0.05 m/s²는 초기 표시값입니다. 두 IMU를 정지시켜 측정한 노이즈에 맞춰 조정하세요. 기준 부근에서는 진입·복귀에 여유를 두어 표시 전환을 줄입니다.</p></div></div>
          <div className="settings-group"><span className="section-index">03</span><div><h2>가속도 축</h2><p>실시간 가속도 그래프에 표시할 축을 선택합니다.</p><div className="axis-toggles">{["X", "Y", "Z"].map((axis, index) => <label key={axis}><input type="checkbox" checked={settings.visibleAxes[index]} onChange={(event) => { const axes = [...settings.visibleAxes] as [boolean, boolean, boolean]; axes[index] = event.target.checked; update("visibleAxes", axes); }} /><span>{axis} axis</span></label>)}</div></div></div>
          <div className="settings-actions"><button className="ghost-button" onClick={reset}>기본값 복원</button><button className="record-button save" onClick={save}>설정 저장</button>{saved && <span>저장되었습니다. 실시간 화면을 다시 열면 적용됩니다.</span>}</div>
        </div>
        <aside className="settings-aside"><span className="eyebrow">SAFETY BOUNDARY</span><h3>이 화면은 표시만 바꿉니다.</h3><p>액티브 ON/OFF는 실시간 화면에서만 전송하며, 수동 duty나 위치 target 명령은 제공하지 않습니다.</p><ul><li>Backend 주소</li><li>그래프 표시 범위</li><li>수치 표현 방식</li></ul></aside>
      </section>
    </AppShell>
  );
}
