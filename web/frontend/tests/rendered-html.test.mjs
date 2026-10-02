import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import { decodeFaults, faultCodeForDisplay } from "../src/lib/telemetry.ts";

test("hides only encoder-delta fault from the dashboard banner", () => {
  assert.equal(faultCodeForDisplay(0x0800), 0);
  assert.equal(faultCodeForDisplay(0x0804), 0x0004);
  assert.deepEqual(decodeFaults(faultCodeForDisplay(0x0804)), ["UART2_ERROR"]);
  assert.equal(faultCodeForDisplay(null), 0);
});

async function render(path = "/") {
  const workerUrl = new URL("../dist/server/index.js", import.meta.url);
  workerUrl.searchParams.set("test", `${process.pid}-${Date.now()}`);
  const { default: worker } = await import(workerUrl.href);
  return worker.fetch(
    new Request(`http://localhost${path}`, { headers: { accept: "text/html" } }),
    { ASSETS: { fetch: async () => new Response("Not found", { status: 404 }) } },
    { waitUntil() {}, passThroughOnException() {} },
  );
}

test("server-renders the RideLab dashboard shell", async () => {
  const response = await render();
  assert.equal(response.status, 200);
  assert.match(response.headers.get("content-type") ?? "", /^text\/html\b/i);
  const html = await response.text();
  assert.match(html, /<title>RideLab \| 유모차 능동 서스펜션 모니터<\/title>/i);
  assert.match(html, /승차감 모니터/);
  assert.match(html, /FAIL-SAFE CONTROL/);
  assert.match(html, /ACTIVE OFF/);
  assert.match(html, /정지 \/ OFF/);
  assert.match(html, /기록 시작/);
  assert.match(html, /STM32 적용 PWM 출력/);
  assert.doesNotMatch(html, /m\/s²\s*·\s*12\s*sec/);
  assert.doesNotMatch(html, /추정기 미구현|ACTUATOR STATUS/);
  assert.doesNotMatch(html, /모터 실제 회전각|엔코더 영점 기준 상대각|<dt>ANGLE<\/dt>|<dt>COUNT<\/dt>|<dt>SPEED<\/dt>/);
  assert.doesNotMatch(html, /codex-preview|react-loading-skeleton|Your site is taking shape/i);
});

test("session replay shows applied duty without unreliable encoder angles", async () => {
  const response = await render("/sessions/1");
  assert.equal(response.status, 200);
  const html = await response.text();
  assert.match(html, /STM32 적용 PWM 출력/);
  assert.doesNotMatch(html, /모터 실제 회전각|엔코더 영점 기준 상대각/);
});

test("keeps active-control safety boundaries and STM32 channel mapping in source", async () => {
  const [dashboard, telemetry, settings, api, packageJson] = await Promise.all([
    readFile(new URL("../src/components/DashboardApp.tsx", import.meta.url), "utf8"),
    readFile(new URL("../src/lib/telemetry.ts", import.meta.url), "utf8"),
    readFile(new URL("../src/components/SettingsPage.tsx", import.meta.url), "utf8"),
    readFile(new URL("../src/services/api.ts", import.meta.url), "utf8"),
    readFile(new URL("../package.json", import.meta.url), "utf8"),
  ]);
  assert.match(dashboard, /ACTIVE ON/);
  assert.match(dashboard, /const stopActive = async \(\) =>/);
  assert.match(dashboard, /await setActive\(false\)/);
  assert.match(dashboard, /onClick=\{stopActive\}/);
  assert.match(dashboard, /window\.confirm\("액티브 서스펜션 제어를 시작할까요\?"\)/);
  assert.doesNotMatch(dashboard, /ON 직후 1초 동안 기준 자세를 보정/);
  assert.match(settings, /수동 duty나 위치 target 명령은 제공하지 않습니다/);
  assert.match(api, /\/api\/control\/active/);
  assert.doesNotMatch(packageJson, /react-loading-skeleton/);
  assert.doesNotMatch(api, /\/api\/(arm|duty|target|command)/i);
  assert.match(telemetry, /MOTOR_NAMES\s*=\s*\["FL",\s*"FR",\s*"RL",\s*"RR"\]/);
  assert.match(dashboard, /sample\.data\.motors\[key\]\[index\]/);
  assert.match(dashboard, /data\?\.motors\.duty\[index\]/);
  assert.match(dashboard, /STM32 적용 PWM 출력/);
  assert.match(dashboard, /APPLIED DUTY/);
});
