"use client";

import { useEffect, useRef } from "react";

export interface ChartSeries {
  label: string;
  color: string;
  values: Array<number | null>;
}

interface LineChartProps {
  timestamps: number[];
  series: ChartSeries[];
  unit: string;
  height?: number;
  emptyLabel?: string;
  gapMs?: number;
}

export function LineChart({ timestamps, series, unit, height = 220, emptyLabel = "데이터를 기다리는 중", gapMs = 350 }: LineChartProps) {
  const canvasRef = useRef<HTMLCanvasElement>(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const context = canvas.getContext("2d");
    if (!context) return;

    const draw = () => {
      const ratio = window.devicePixelRatio || 1;
      const width = Math.max(320, canvas.clientWidth);
      canvas.width = width * ratio;
      canvas.height = height * ratio;
      context.setTransform(ratio, 0, 0, ratio, 0, 0);
      context.clearRect(0, 0, width, height);

      const padding = { left: 50, right: 16, top: 14, bottom: 34 };
      const plotWidth = width - padding.left - padding.right;
      const plotHeight = height - padding.top - padding.bottom;
      context.strokeStyle = "rgba(100, 121, 143, 0.16)";
      context.lineWidth = 1;
      context.font = "10px ui-monospace, SFMono-Regular, Consolas, monospace";
      context.fillStyle = "#8292a5";

      for (let line = 0; line <= 4; line += 1) {
        const y = padding.top + (plotHeight * line) / 4;
        context.beginPath();
        context.moveTo(padding.left, y);
        context.lineTo(width - padding.right, y);
        context.stroke();
      }

      const values = series.flatMap((item) => item.values).filter((value): value is number => value !== null && Number.isFinite(value));
      if (!timestamps.length || !values.length) {
        context.font = "13px Pretendard, sans-serif";
        context.fillStyle = "#8292a5";
        context.textAlign = "center";
        context.fillText(emptyLabel, width / 2, height / 2);
        return;
      }

      let minimum = Math.min(...values);
      let maximum = Math.max(...values);
      const range = maximum - minimum || Math.max(1, Math.abs(maximum) * 0.2);
      minimum -= range * 0.12;
      maximum += range * 0.12;
      const timeMinimum = timestamps[0];
      const timeMaximum = timestamps[timestamps.length - 1] || timeMinimum + 1;
      const xFor = (time: number) => padding.left + ((time - timeMinimum) / Math.max(1, timeMaximum - timeMinimum)) * plotWidth;
      const yFor = (value: number) => padding.top + (1 - (value - minimum) / Math.max(1e-9, maximum - minimum)) * plotHeight;

      context.textAlign = "right";
      context.fillStyle = "#8292a5";
      for (let line = 0; line <= 4; line += 1) {
        const value = maximum - ((maximum - minimum) * line) / 4;
        context.fillText(value.toFixed(Math.abs(value) < 10 ? 2 : 0), padding.left - 8, padding.top + (plotHeight * line) / 4 + 4);
      }

      context.textAlign = "left";
      context.fillText(unit, padding.left, height - 10);
      context.textAlign = "right";
      context.fillText(`${((timeMaximum - timeMinimum) / 1000).toFixed(1)} s`, width - padding.right, height - 10);

      series.forEach((item) => {
        context.strokeStyle = item.color;
        context.lineWidth = 1.75;
        context.lineJoin = "round";
        context.beginPath();
        let drawing = false;
        let lastValidValue: number | null = null;
        item.values.forEach((rawValue, index) => {
          if (index >= timestamps.length) {
            return;
          }

          const hasValue = rawValue !== null && Number.isFinite(rawValue);
          const value = hasValue ? rawValue : lastValidValue;
          if (value === null) return;

          const x = xFor(timestamps[index]);
          const y = yFor(value);
          const previousTime = timestamps[index - 1];
          const hasLongGap = index > 0 && timestamps[index] - previousTime > gapMs;

          if (!drawing) {
            context.moveTo(x, y);
          } else if (hasLongGap && lastValidValue !== null) {
            // Keep the previous measurement across a telemetry gap, then move
            // vertically to a newly received value at the current timestamp.
            context.lineTo(x, yFor(lastValidValue));
            if (hasValue && value !== lastValidValue) context.lineTo(x, y);
          } else {
            context.lineTo(x, y);
          }
          drawing = true;
          lastValidValue = value;
        });
        context.stroke();
      });
    };

    draw();
    const observer = new ResizeObserver(draw);
    observer.observe(canvas);
    return () => observer.disconnect();
  }, [timestamps, series, unit, height, emptyLabel, gapMs]);

  return (
    <div className="chart-wrap">
      <canvas ref={canvasRef} style={{ height }} aria-label={`${unit} 실시간 선 그래프`} />
      <div className="chart-legend" aria-hidden="true">
        {series.map((item) => (
          <span key={item.label}><i style={{ background: item.color }} />{item.label}</span>
        ))}
      </div>
    </div>
  );
}
