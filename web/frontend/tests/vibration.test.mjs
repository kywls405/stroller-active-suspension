import assert from "node:assert/strict";
import test from "node:test";
import { measureVibration, stabilizeVibration } from "../src/lib/vibration.ts";

const now = 10_000;
function samples(chassisAmplitude = 1, seatAmplitude = 0.5) {
  return Array.from({ length: 41 }, (_, i) => ({
    server_time_ms: now - 8000 + i * 200,
    data: {
      chassis: { accel_mps2: [0, 0, 9.81 + (i % 2 ? 1 : -1) * chassisAmplitude] },
      seat: { accel_mps2: [0, 0, 9.81 + (i % 2 ? 1 : -1) * seatAmplitude] },
      links: { stm32_uart_ok: true },
    },
  }));
}
function display(chassis, seat, timestamp = now, previous = null) {
  return stabilizeVibration({ status: "ready", chassis, seat, timestamp }, previous, 0.05);
}

test("paired RMS preserves known attenuation and amplification", () => {
  const result = stabilizeVibration(measureVibration(samples(), 8, now), null, 0.05);
  assert.ok(Math.abs(result.reduction - 50) < 1e-8);
  const amplified = stabilizeVibration(measureVibration(samples(0.5, 1), 8, now), null, 0.05);
  assert.ok(Math.abs(amplified.reduction + 100) < 1e-8);
});

test("stationary noise does not produce unstable percentages", () => {
  const result = stabilizeVibration(measureVibration(samples(0.005, 0.02), 8, now), null, 0.05);
  assert.equal(result.status, "low");
  assert.equal(result.reduction, null);
  assert.equal(result.transmissibility, null);
});

test("missing sensors, stale packets and dropouts invalidate the comparison", () => {
  const history = samples();
  history.at(-1).data.seat.accel_mps2 = [null, null, null];
  assert.equal(measureVibration(history, 8, now).status, "missing");
  assert.equal(measureVibration(samples(), 8, now + 501).status, "disconnected");
  assert.equal(measureVibration(samples(), 8, now, false).status, "disconnected");
  const dropout = samples().filter((s) => s.server_time_ms < 4000 || s.server_time_ms > 5000);
  assert.equal(measureVibration(dropout, 8, now).status, "waiting");
  const nonFinite = samples();
  nonFinite.at(-1).data.seat.accel_mps2[2] = NaN;
  assert.equal(measureVibration(nonFinite, 8, now).status, "missing");
});

test("RMS smoothing uses elapsed time, not the UI refresh count", () => {
  const initial = display(1, 0.5);
  const step = display(1, 0.9, now + 200, initial);
  assert.ok(step.reduction > 10 && step.reduction < 50);
  assert.equal(display(1, 0.9, now + 200, step).reduction, step.reduction);
  const half = display(1, 0.9, now + 100, initial);
  assert.ok(Math.abs(display(1, 0.9, now + 200, half).reduction - step.reduction) < 1e-8);
  assert.equal(display(1, 0.9, now + 1000, initial).reduction, display(1, 0.9, now + 1000).reduction);
});

test("low-vibration hysteresis avoids toggling around the noise floor", () => {
  const low = display(0.05, 0.02);
  assert.equal(low.status, "low");
  assert.equal(display(0.055, 0.02, now + 200, low).status, "low");
  const ready = display(0.07, 0.02);
  assert.equal(ready.status, "ready");
  assert.equal(display(0.05, 0.02, now + 200, ready).status, "ready");
  assert.equal(display(0.03, 0.02, now + 200, ready).status, "low");
});
