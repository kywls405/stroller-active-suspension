"use client";

import { useEffect, useRef, useState } from "react";
import { api } from "../services/api";
import { loadSettings, toWebSocketUrl } from "../lib/telemetry";
import type { ControlStatus, DeviceStatus, TelemetryEnvelope } from "../types/telemetry";

export function useLiveTelemetry() {
  const settings = loadSettings();
  const [latest, setLatest] = useState<TelemetryEnvelope | null>(null);
  const [history, setHistory] = useState<TelemetryEnvelope[]>([]);
  const [deviceStatus, setDeviceStatus] = useState<DeviceStatus | null>(null);
  const [backendConnected, setBackendConnected] = useState(false);
  const [recording, setRecording] = useState(false);
  const [recordingBusy, setRecordingBusy] = useState(false);
  const [activeRequested, setActiveRequested] = useState(false);
  const [activeBusy, setActiveBusy] = useState(false);
  const pending = useRef<TelemetryEnvelope[]>([]);

  useEffect(() => {
    let socket: WebSocket | null = null;
    let reconnectTimer: ReturnType<typeof setTimeout> | null = null;
    let stopped = false;
    let retry = 0;

    const connect = () => {
      socket = new WebSocket(`${toWebSocketUrl(settings.backendUrl)}/ws/live`);
      socket.onopen = () => {
        retry = 0;
        setBackendConnected(true);
      };
      socket.onmessage = (event) => {
        const message = JSON.parse(event.data) as TelemetryEnvelope | DeviceStatus | ControlStatus;
        if (message.event === "telemetry") pending.current.push(message);
        if (message.event === "device_status") setDeviceStatus(message);
        if (message.event === "control_status") setActiveRequested(message.active_requested);
      };
      socket.onclose = () => {
        setBackendConnected(false);
        if (!stopped) {
          retry += 1;
          reconnectTimer = setTimeout(connect, Math.min(5_000, 500 * 2 ** retry));
        }
      };
      socket.onerror = () => socket?.close();
    };

    connect();
    api.health().then((health) => setRecording(health.active_recording_id !== null)).catch(() => undefined);
    api.latest().then((sample) => pending.current.push(sample)).catch(() => undefined);
    api.activeControl().then((status) => setActiveRequested(status.active_requested)).catch(() => undefined);

    const refresh = setInterval(() => {
      if (!pending.current.length) return;
      const incoming = pending.current.splice(0);
      const newest = incoming[incoming.length - 1];
      setLatest(newest);
      setHistory((previous) => {
        const cutoff = newest.server_time_ms - Math.max(settings.timeWindow, settings.rmsWindow + 1) * 1000;
        return [...previous, ...incoming].filter((sample) => sample.server_time_ms >= cutoff).slice(-2_000);
      });
    }, 1000 / settings.refreshRate);

    return () => {
      stopped = true;
      socket?.close();
      if (reconnectTimer) clearTimeout(reconnectTimer);
      clearInterval(refresh);
    };
  }, [settings.backendUrl, settings.refreshRate, settings.timeWindow, settings.rmsWindow]);

  const toggleRecording = async () => {
    if (recordingBusy) return;
    setRecordingBusy(true);
    try {
      if (recording) await api.stopRecording();
      else await api.startRecording();
      setRecording((value) => !value);
    } finally {
      setRecordingBusy(false);
    }
  };

  const setActive = async (enabled: boolean) => {
    if (activeBusy) return;
    setActiveBusy(true);
    try {
      const status = await api.setActiveControl(enabled);
      setActiveRequested(status.active_requested);
    } finally {
      setActiveBusy(false);
    }
  };

  return {
    latest, history, deviceStatus, backendConnected,
    recording, recordingBusy, toggleRecording,
    activeRequested, activeBusy, setActive,
    settings,
  };
}
