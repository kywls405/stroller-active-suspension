"use client";

import { useEffect, useRef, useState } from "react";
import { emptyVibration, measureVibration, stabilizeVibration, type VibrationDisplay } from "../lib/vibration";
import type { TelemetryEnvelope } from "../types/telemetry";

export function useVibrationDisplay(history: TelemetryEnvelope[], windowSeconds: number, noiseFloor: number, connected: boolean) {
  const [display, setDisplay] = useState<VibrationDisplay>(emptyVibration);
  const previous = useRef<VibrationDisplay | null>(null);
  useEffect(() => { previous.current = null; }, [windowSeconds, noiseFloor]);
  useEffect(() => {
    const refresh = () => {
      const measured = measureVibration(history, windowSeconds, Date.now(), connected);
      const next = stabilizeVibration(measured, previous.current, noiseFloor);
      previous.current = next;
      setDisplay(next);
    };
    refresh();
    // Expire the display even if no new telemetry triggers a render.
    const timer = setInterval(refresh, 250);
    return () => clearInterval(timer);
  }, [history, windowSeconds, noiseFloor, connected]);
  return display;
}
