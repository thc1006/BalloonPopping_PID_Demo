"use strict";

/* ============================================================
   火箭 Roll 控制實驗室 — Dashboard
   模擬核心沿用原始正確版本；場景還原 BalloonPopping 環境，
   火箭一路向前飛（世界持續往下捲動），按鈕即時調整控制器。
   ============================================================ */

const DEFAULT_CONFIG = Object.freeze({
  dt: 0.01, duration: 15, targetAngleDeg: 0, initialAngleDeg: 12,
  disturbanceTorque: 2, disturbanceStart: 0.5, inertia: 2, passiveDamping: 2,
  gyroNoiseDegS: 0, randomSeed: 42, derivativeFilterTau: 0.05, integralLimit: 3, antiWindup: true,
  torqueLimit: 10, torqueRateNmS: 20, actuatorLagTau: 0,
  gains: { kp: 25, ki: 8, kd: 6 }, mode: "PID",
});
const MODES = ["P", "PD", "PI", "PID"];
const GAINS = Object.freeze({
  P: { kp: 25, ki: 0, kd: 0 }, PD: { kp: 25, ki: 0, kd: 6 },
  PI: { kp: 25, ki: 8, kd: 0 }, PID: { kp: 25, ki: 8, kd: 6 },
});
const SCENARIOS = { calm: 0, wind: 2, strong: 4 };
const MODE_COLOR = { P: "#4a95ff", PD: "#35c9e6", PI: "#b57cff", PID: "#35e08f" };
const modeColor = (m) => MODE_COLOR[m] || "#4a95ff";
const modeOf = (g) => (g.kd > 0 ? (g.ki > 0 ? "PID" : "PD") : (g.ki > 0 ? "PI" : "P"));
const FONT = '"Segoe UI","Noto Sans TC",system-ui,sans-serif';
const MONO = 'ui-monospace,"Cascadia Code","Consolas",monospace';

const $ = (s, r = document) => r.querySelector(s);
const $$ = (s, r = document) => [...r.querySelectorAll(s)];
const clamp = (n, a, b) => Math.min(b, Math.max(a, n));
const degToRad = (d) => (d * Math.PI) / 180;
const radToDeg = (r) => (r * 180) / Math.PI;
const copy = (o) => JSON.parse(JSON.stringify(o));
const signed = (v, d = 2) => { const n = Math.abs(v) < 0.0005 ? 0 : v; return `${n >= 0 ? "+" : ""}${n.toFixed(d)}`; };
const prefersReducedMotion = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
function storageGet(k, f) { try { const v = localStorage.getItem(k); return v == null ? f : JSON.parse(v); } catch { return f; } }
function storageSet(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch { /* no-op */ } }

function mulberry32(seed) {
  let a = seed >>> 0;
  return () => { a |= 0; a = (a + 0x6d2b79f5) | 0; let r = Math.imul(a ^ (a >>> 15), 1 | a); r = (r + Math.imul(r ^ (r >>> 7), 61 | r)) ^ r; return ((r ^ (r >>> 14)) >>> 0) / 4294967296; };
}
function gaussian(random) { const u = Math.max(1e-12, random()); const v = Math.max(1e-12, random()); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); }

/* ── simulation core (unchanged, correct) ───────────────── */
function normalizedConfig(input = {}) {
  const base = copy(DEFAULT_CONFIG);
  const m = { ...base, ...input, gains: { ...base.gains, ...(input.gains || {}) } };
  m.dt = 0.01;
  m.duration = clamp(Number(m.duration) || 15, 3, 30);
  m.targetAngleDeg = clamp(Number(m.targetAngleDeg) || 0, -30, 30);
  m.initialAngleDeg = clamp(Number(m.initialAngleDeg) || 0, -45, 45);
  m.disturbanceTorque = clamp(Number(m.disturbanceTorque) || 0, -10, 10);
  m.disturbanceStart = clamp(Number(m.disturbanceStart) || 0, 0, m.duration);
  m.inertia = clamp(Number(m.inertia) || 2, 0.1, 30);
  m.passiveDamping = clamp(Number(m.passiveDamping) || 0, 0, 20);
  m.gyroNoiseDegS = clamp(Number(m.gyroNoiseDegS) || 0, 0, 2);
  m.randomSeed = Math.max(0, Math.floor(Number(m.randomSeed) || 0));
  m.derivativeFilterTau = clamp(Number(m.derivativeFilterTau) || 0, 0, 1);
  m.integralLimit = clamp(Number(m.integralLimit) || 3, 0.1, 20);
  m.torqueLimit = clamp(Number(m.torqueLimit) || 10, 1, 50);
  m.torqueRateNmS = clamp(Number(m.torqueRateNmS) || 20, 1, 200);
  m.actuatorLagTau = clamp(Number(m.actuatorLagTau) || 0, 0, 1);
  m.gains.kp = clamp(Number(m.gains.kp) || 0, 0, 80);
  m.gains.ki = clamp(Number(m.gains.ki) || 0, 0, 25);
  m.gains.kd = clamp(Number(m.gains.kd) || 0, 0, 20);
  m.antiWindup = Boolean(m.antiWindup);
  return m;
}
function simulate(configInput) {
  const c = normalizedConfig(configInput);
  const steps = Math.round(c.duration / c.dt);
  const time = new Float64Array(steps + 1), angle = new Float64Array(steps + 1), rate = new Float64Array(steps + 1);
  const command = new Float64Array(steps + 1), pTerm = new Float64Array(steps + 1), iTerm = new Float64Array(steps + 1), dTerm = new Float64Array(steps + 1);
  const saturated = new Uint8Array(steps + 1);
  const random = mulberry32(c.randomSeed);
  const target = degToRad(c.targetAngleDeg);
  angle[0] = degToRad(c.initialAngleDeg);
  let integral = 0, filteredRate = 0, slewOutput = 0, actualOutput = 0;
  const maxStep = c.torqueRateNmS * c.dt;
  const dAlpha = c.derivativeFilterTau <= 0 ? 1 : c.dt / (c.derivativeFilterTau + c.dt);
  const actuatorAlpha = c.actuatorLagTau <= 0 ? 1 : c.dt / (c.actuatorLagTau + c.dt);
  for (let k = 0; k < steps; k += 1) {
    const now = k * c.dt; time[k] = now;
    const noisyRate = rate[k] + degToRad(c.gyroNoiseDegS * gaussian(random));
    filteredRate += dAlpha * (noisyRate - filteredRate);
    const error = target - angle[k];
    const proposedIntegral = clamp(integral + error * c.dt, -c.integralLimit, c.integralLimit);
    let p = c.gains.kp * error, i = c.gains.ki * proposedIntegral, d = -c.gains.kd * filteredRate, raw = p + i + d;
    if (c.gains.ki !== 0) {
      if (!c.antiWindup) integral = proposedIntegral;
      else {
        const within = Math.abs(raw) <= c.torqueLimit;
        const helpsUpper = raw > c.torqueLimit && error < 0;
        const helpsLower = raw < -c.torqueLimit && error > 0;
        if (within || helpsUpper || helpsLower) integral = proposedIntegral;
      }
    }
    p = c.gains.kp * error; i = c.gains.ki * integral; d = -c.gains.kd * filteredRate; raw = p + i + d;
    const limited = clamp(raw, -c.torqueLimit, c.torqueLimit);
    slewOutput = clamp(limited, slewOutput - maxStep, slewOutput + maxStep);
    actualOutput += actuatorAlpha * (slewOutput - actualOutput);
    pTerm[k] = p; iTerm[k] = i; dTerm[k] = d; command[k] = actualOutput;
    saturated[k] = Math.abs(raw) >= c.torqueLimit - 1e-8 ? 1 : 0;
    const disturbance = now >= c.disturbanceStart ? c.disturbanceTorque : 0;
    const acc = (actualOutput + disturbance - c.passiveDamping * rate[k]) / c.inertia;
    rate[k + 1] = rate[k] + acc * c.dt; angle[k + 1] = angle[k] + rate[k + 1] * c.dt;
  }
  time[steps] = c.duration;
  command[steps] = command[steps - 1] || 0;
  pTerm[steps] = pTerm[steps - 1] || 0; iTerm[steps] = iTerm[steps - 1] || 0; dTerm[steps] = dTerm[steps - 1] || 0;
  saturated[steps] = saturated[steps - 1] || 0;
  const angleDeg = Float64Array.from(angle, radToDeg), rateDeg = Float64Array.from(rate, radToDeg);
  const metrics = calculateMetrics(c, angleDeg, rateDeg, saturated, command);
  return { config: c, time, angle, angleDeg, rate, rateDeg, command, pTerm, iTerm, dTerm, saturated, metrics };
}
function calculateMetrics(c, angleDeg, rateDeg, saturated, command) {
  const target = c.targetAngleDeg;
  const initialSign = Math.sign(c.initialAngleDeg - target) || 1;
  const finalError = Math.abs(angleDeg.at(-1) - target);
  let overshoot = 0;
  for (let k = 0; k < angleDeg.length; k += 1) {
    const rel = angleDeg[k] - target;
    overshoot = Math.max(overshoot, initialSign > 0 ? -rel : rel);
  }
  let settlingTime = null;
  for (let k = 0; k < angleDeg.length; k += 1) {
    let stable = true;
    for (let j = k; j < angleDeg.length; j += 1) { if (Math.abs(angleDeg[j] - target) > 0.5 || Math.abs(rateDeg[j]) > 1.0) { stable = false; break; } }
    if (stable) { settlingTime = k * c.dt; break; }
  }
  return { finalError, overshoot: Math.max(0, overshoot), settlingTime };
}

/* ── i18n ────────────────────────────────────────────────── */
const I18N = {
  "zh-TW": {
    brand_title: "Roll 控制實驗室", brand_sub: "火箭一路向前飛，只換控制器",
    mode_p_sub: "只看現在", mode_pd_sub: "＋D 煞車", mode_pi_sub: "＋I 記憶", mode_pid_sub: "三個都有",
    teaching_model: "教學模型",
    tel_angle: "Roll 角度", tel_rate: "Roll 角速度", tel_cmd: "Roll 命令",
    chart_title: "Roll 角度對時間", lg_active: "目前", lg_other: "其他",
    cg_gains: "控制器增益", kp_sub: "現在偏多少 → 出多大力", ki_sub: "累積多久 → 補多少", kd_sub: "接近多快 → 先煞多少",
    cg_scenario: "飛行情境", calm: "無風", wind: "側風", strong: "強風",
    scn_initial: "初始", scn_wind: "側風", scn_target: "目標",
    cg_result: "本次結果", metric_final: "最終誤差", metric_overshoot: "越過目標", metric_settle: "安定時間", not_settled: "未回到目標",
    advanced: "進階參數", adv_initial: "初始角度", adv_wind: "側風力矩", adv_inertia: "轉動慣量", adv_damping: "被動阻尼", adv_noise: "Gyro 雜訊", adv_antiwindup: "積分抗飽和",
    note_title: "P · I · D 各做什麼？", note_p_t: "P 看現在", note_p_c: "偏差一小力氣就小，遇到側風會卡在半路回不去。",
    note_i_t: "I 記過去", note_i_c: "累積偏差補回來、回到 0°，但可能衝過頭。", note_d_t: "D 看趨勢", note_d_c: "接近太快先煞車，壓下過衝與震盪。",
    play: "播放", pause: "暫停", restart: "重播", status: "狀態", st_normal: "正常", st_saturated: "力矩飽和", loop: "循環", reset_done: "已恢復預設值。",
    verdict_P: "只有 P：偏差一小力氣就小，卡在 +4.6° 回不到目標。",
    verdict_PD: "PD：D 讓它不亂晃，但少了 I，一樣卡在 +4.6°。",
    verdict_PI: "PI：I 補回目標、回到 0°，但會先衝過頭。",
    verdict_PID: "PID：又快又穩，剛好停在 0°。",
    scene_target: "目標", scene_wind: "側風",
  },
  en: {
    brand_title: "Roll Control Lab", brand_sub: "Rocket flies on; only the controller changes",
    mode_p_sub: "present", mode_pd_sub: "+D brake", mode_pi_sub: "+I memory", mode_pid_sub: "all three",
    teaching_model: "Teaching model",
    tel_angle: "Roll angle", tel_rate: "Roll rate", tel_cmd: "Roll command",
    chart_title: "Roll angle vs. time", lg_active: "selected", lg_other: "others",
    cg_gains: "Controller gains", kp_sub: "how far off now → force", ki_sub: "how long wrong → recover", kd_sub: "how fast approaching → brake",
    cg_scenario: "Flight scenario", calm: "No wind", wind: "Side wind", strong: "Strong",
    scn_initial: "Start", scn_wind: "Wind", scn_target: "Target",
    cg_result: "This run", metric_final: "Final error", metric_overshoot: "Overshoot", metric_settle: "Settling time", not_settled: "Never reached",
    advanced: "Advanced", adv_initial: "Initial angle", adv_wind: "Wind torque", adv_inertia: "Inertia", adv_damping: "Damping", adv_noise: "Gyro noise", adv_antiwindup: "Anti-windup",
    note_title: "What does P · I · D each do?", note_p_t: "P — present", note_p_c: "A small error means small force; under wind it stalls short of the target.",
    note_i_t: "I — past", note_i_c: "Accumulates the error and returns to 0°, but may overshoot.", note_d_t: "D — trend", note_d_c: "Brakes early when approaching fast, damping overshoot.",
    play: "Play", pause: "Pause", restart: "Replay", status: "Status", st_normal: "Normal", st_saturated: "Torque saturated", loop: "Loop", reset_done: "Reset to defaults.",
    verdict_P: "P only: small error, small force — stuck at +4.6°, never reaches target.",
    verdict_PD: "PD: D stops the wobble, but without I it still sticks at +4.6°.",
    verdict_PI: "PI: I recovers to 0°, but overshoots first.",
    verdict_PID: "PID: fast and steady, stops right at 0°.",
    scene_target: "target", scene_wind: "wind",
  },
};
let lang = storageGet("bpc-pid-lang", "zh-TW");
if (!I18N[lang]) lang = "zh-TW";
const t = (k) => I18N[lang][k] ?? k;
const langHooks = [];
function applyLanguage() {
  document.documentElement.lang = lang === "zh-TW" ? "zh-Hant" : "en";
  $$("[data-i18n]").forEach((el) => { const v = I18N[lang][el.dataset.i18n]; if (v != null) el.textContent = v; });
  const b = $("#btn-language"); if (b) b.textContent = lang === "zh-TW" ? "EN" : "中文";
  langHooks.forEach((fn) => fn());
}

function toast(msg, isError = false) {
  const el = $("#toast"); if (!el) return;
  el.textContent = msg; el.classList.toggle("is-error", isError); el.classList.add("is-visible");
  clearTimeout(toast.t); toast.t = setTimeout(() => el.classList.remove("is-visible"), 2200);
}
async function toggleFullscreen() { try { if (!document.fullscreenElement) await document.documentElement.requestFullscreen(); else await document.exitFullscreen(); } catch { /* ignored */ } }

/* ── canvas ──────────────────────────────────────────────── */
function prep(canvas) {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (w < 2 || h < 2) return null;
  const bw = Math.round(w * dpr), bh = Math.round(h * dpr);
  if (canvas.width !== bw || canvas.height !== bh) { canvas.width = bw; canvas.height = bh; }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h };
}

/* ── scene: rocket flying forward ────────────────────────── */
function drawScene(canvas, result, index, opts = {}) {
  const pr = prep(canvas); if (!pr) return;
  const { ctx, w, h } = pr;
  const i = clamp(index, 0, result.time.length - 1);
  const rollRad = result.angle[i];
  const mode = opts.mode || "PID";
  const reduced = prefersReducedMotion;
  const c = result.config;
  const move = reduced ? 0 : (opts.clock || 0);

  const bg = ctx.createLinearGradient(0, 0, 0, h);
  bg.addColorStop(0, "#0a0f18"); bg.addColorStop(0.55, "#0e1a29"); bg.addColorStop(1, "#122236");
  ctx.fillStyle = bg; ctx.fillRect(0, 0, w, h);

  // star streaks moving down = forward flight
  const rs = mulberry32(101);
  for (let k = 0; k < 74; k += 1) {
    const x = rs() * w, sp = 0.3 + rs() * 1.5, len = 2 + sp * 7;
    const y = ((rs() * h + move * 62 * sp) % (h + len));
    ctx.strokeStyle = `rgba(184,208,240,${0.05 + sp * 0.09})`; ctx.lineWidth = sp > 1 ? 1.4 : 1;
    ctx.beginPath(); ctx.moveTo(x, y - len); ctx.lineTo(x, y); ctx.stroke();
  }

  drawFloor(ctx, w, h, move);
  drawBalloons(ctx, w, h, move, c.randomSeed);

  const cx = w * 0.42, cy = h * 0.5, reach = h * 0.5;
  const shown = clamp(rollRad * 2.8, -degToRad(42), degToRad(42)); // visual exaggeration; number stays true
  drawReference(ctx, cx, cy, reach, shown, mode);
  drawWind(ctx, cx, cy, reach, c, result.time[i]);
  ctx.save(); ctx.translate(cx, cy); ctx.rotate(shown); drawRocket(ctx, reach / 165, opts.clock || 0, reduced); ctx.restore();
}

function drawFloor(ctx, w, h, move) {
  ctx.save();
  const horizon = h * 0.84, vpx = w * 0.42;
  ctx.strokeStyle = "rgba(74,120,170,.26)"; ctx.lineWidth = 1;
  for (let k = -8; k <= 8; k += 1) { ctx.beginPath(); ctx.moveTo(vpx + k * (w * 0.15), h); ctx.lineTo(vpx + k * (w * 0.02), horizon); ctx.stroke(); }
  for (let j = 0; j < 16; j += 1) {
    const p = ((j + (move * 0.8) % 1) / 16);
    const y = horizon + p * p * (h - horizon);
    if (y <= horizon || y > h) continue;
    ctx.globalAlpha = 0.5 * (1 - p * 0.4); ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke();
  }
  ctx.restore();
}
function drawBalloons(ctx, w, h, move, seed) {
  const rand = mulberry32((seed >>> 0) + 9); ctx.save();
  for (let k = 0; k < 12; k += 1) {
    const x = w * (0.08 + rand() * 0.84), sp = 0.7 + rand() * 0.9, span = h * 1.15;
    const y = ((rand() * span + move * 74 * sp) % span) - h * 0.08;
    const r = 7 + rand() * 8, hue = rand();
    if (y < -r || y > h + r) continue;
    const col = hue < 0.5 ? "#d946ef" : hue < 0.82 ? "#eef3fb" : "#7a8698";
    ctx.globalAlpha = 0.6; ctx.fillStyle = col;
    ctx.beginPath(); ctx.ellipse(x, y, r * 0.9, r, 0, 0, Math.PI * 2); ctx.fill();
    ctx.globalAlpha = 0.85; ctx.fillStyle = "rgba(255,255,255,.6)";
    ctx.beginPath(); ctx.arc(x - r * 0.3, y - r * 0.35, r * 0.22, 0, Math.PI * 2); ctx.fill();
    ctx.globalAlpha = 0.4; ctx.strokeStyle = "rgba(220,225,240,.6)"; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(x, y + r); ctx.quadraticCurveTo(x + 4, y + r + 9, x, y + r + 16); ctx.stroke();
  }
  ctx.restore();
}
function drawReference(ctx, cx, cy, reach, shownRad, mode) {
  const L = reach * 0.7, col = "#4a95ff";
  ctx.save();
  ctx.strokeStyle = "rgba(159,176,198,.6)"; ctx.setLineDash([6, 6]); ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx, cy - L - 12); ctx.stroke(); ctx.setLineDash([]);
  ctx.fillStyle = "rgba(190,205,225,.95)"; ctx.font = `600 12px ${FONT}`; ctx.textAlign = "center";
  ctx.fillText(`0° · ${t("scene_target")}`, cx, cy - L - 20);
  if (Math.abs(shownRad) > 0.01) { ctx.strokeStyle = col; ctx.lineWidth = 3; ctx.beginPath(); ctx.arc(cx, cy, L * 0.5, -Math.PI / 2, -Math.PI / 2 + shownRad, shownRad < 0); ctx.stroke(); }
  ctx.restore();
}
function drawWind(ctx, cx, cy, reach, c, time) {
  if (time < c.disturbanceStart || Math.abs(c.disturbanceTorque) < 0.05) return;
  const dir = Math.sign(c.disturbanceTorque) || 1, y = cy - reach * 0.1;
  const x1 = cx - dir * (reach * 0.6), x2 = cx - dir * (reach * 0.32);
  ctx.save();
  ctx.strokeStyle = "#f07178"; ctx.fillStyle = "#f07178"; ctx.lineWidth = 3; ctx.lineCap = "round";
  ctx.beginPath(); ctx.moveTo(x1, y); ctx.lineTo(x2, y); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(x2, y); ctx.lineTo(x2 - dir * 9, y - 6); ctx.lineTo(x2 - dir * 9, y + 6); ctx.closePath(); ctx.fill();
  ctx.font = `600 11px ${FONT}`; ctx.textAlign = dir > 0 ? "left" : "right";
  ctx.fillText(`${t("scene_wind")} ${signed(c.disturbanceTorque, 1)} N·m`, x1, y - 9);
  ctx.restore();
}
function drawRocket(ctx, s, time, reduced) {
  ctx.save(); ctx.scale(s, s);
  const flick = reduced ? 0 : Math.sin(time * 16);
  const glow = ctx.createRadialGradient(0, 56, 3, 0, 56, 48);
  glow.addColorStop(0, "rgba(255,190,90,.5)"); glow.addColorStop(1, "rgba(255,120,60,0)");
  ctx.fillStyle = glow; ctx.beginPath(); ctx.arc(0, 56, 48, 0, Math.PI * 2); ctx.fill();
  const fl = 32 + 8 * flick;
  const fg = ctx.createLinearGradient(0, 48, 0, 48 + fl);
  fg.addColorStop(0, "#fff3b0"); fg.addColorStop(0.45, "#ff9f43"); fg.addColorStop(1, "rgba(240,90,55,0)");
  ctx.fillStyle = fg; ctx.beginPath(); ctx.moveTo(-8, 50); ctx.quadraticCurveTo(0, 50 + fl, 8, 50); ctx.closePath(); ctx.fill();
  ctx.fillStyle = "#94a3b8";
  ctx.beginPath(); ctx.moveTo(-12, 12); ctx.lineTo(-31, 47); ctx.lineTo(-12, 42); ctx.closePath(); ctx.fill();
  ctx.beginPath(); ctx.moveTo(12, 12); ctx.lineTo(31, 47); ctx.lineTo(12, 42); ctx.closePath(); ctx.fill();
  ctx.fillStyle = "#6c7c92";
  ctx.beginPath(); ctx.moveTo(-12, 12); ctx.lineTo(-31, 47); ctx.lineTo(-23, 47); ctx.closePath(); ctx.fill();
  ctx.beginPath(); ctx.moveTo(12, 12); ctx.lineTo(31, 47); ctx.lineTo(23, 47); ctx.closePath(); ctx.fill();
  ctx.fillStyle = "#7c8ba1"; ctx.beginPath(); ctx.moveTo(-9, 38); ctx.lineTo(9, 38); ctx.lineTo(7, 50); ctx.lineTo(-7, 50); ctx.closePath(); ctx.fill();
  const body = ctx.createLinearGradient(-15, 0, 15, 0);
  body.addColorStop(0, "#7f8ea3"); body.addColorStop(0.4, "#ffffff"); body.addColorStop(0.6, "#e7edf5"); body.addColorStop(1, "#6c7a8f");
  ctx.fillStyle = body; ctx.beginPath();
  ctx.moveTo(-13, -40); ctx.lineTo(-15, 32); ctx.quadraticCurveTo(-15, 40, -9, 40);
  ctx.lineTo(9, 40); ctx.quadraticCurveTo(15, 40, 15, 32); ctx.lineTo(13, -40); ctx.closePath(); ctx.fill();
  ctx.fillStyle = "#3d8bfd"; ctx.fillRect(-14, -4, 28, 7);
  ctx.fillStyle = "#0f1723"; ctx.beginPath(); ctx.arc(0, -18, 5, 0, Math.PI * 2); ctx.fill();
  ctx.strokeStyle = "#5ca0ff"; ctx.lineWidth = 1.6; ctx.stroke();
  const nose = ctx.createLinearGradient(-12, 0, 12, 0);
  nose.addColorStop(0, "#2a63c4"); nose.addColorStop(0.5, "#5ca0ff"); nose.addColorStop(1, "#255ab0");
  ctx.fillStyle = nose; ctx.beginPath(); ctx.moveTo(-13, -40); ctx.quadraticCurveTo(-4, -66, 0, -76); ctx.quadraticCurveTo(4, -66, 13, -40); ctx.closePath(); ctx.fill();
  ctx.strokeStyle = "rgba(200,222,255,.55)"; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(-12.5, -38); ctx.lineTo(-14.4, 30); ctx.stroke();
  ctx.restore();
}

function drawChart(canvas, series, opts) {
  const pr = prep(canvas); if (!pr) return;
  const { ctx, w, h } = pr;
  const m = { l: 40, r: 12, t: 10, b: 22 }, pw = w - m.l - m.r, ph = h - m.t - m.b;
  const { yMin, yMax, duration } = opts;
  ctx.fillStyle = "#0a0f16"; ctx.fillRect(0, 0, w, h);
  ctx.strokeStyle = "rgba(74,104,140,.22)"; ctx.lineWidth = 1; ctx.fillStyle = "#8091a6"; ctx.font = `10px ${MONO}`;
  for (let x = 0; x <= 5; x += 1) { const px = m.l + (x / 5) * pw; ctx.beginPath(); ctx.moveTo(px, m.t); ctx.lineTo(px, m.t + ph); ctx.stroke(); ctx.textAlign = "center"; ctx.fillText(((duration * x) / 5).toFixed(1), px, h - 7); }
  for (let y = 0; y <= 4; y += 1) { const val = yMax - (y / 4) * (yMax - yMin); const py = m.t + (y / 4) * ph; ctx.beginPath(); ctx.moveTo(m.l, py); ctx.lineTo(m.l + pw, py); ctx.stroke(); ctx.textAlign = "right"; ctx.fillText(val.toFixed(0), m.l - 5, py + 3); }
  const X = (idx, len) => m.l + (idx / (len - 1)) * pw, Y = (v) => m.t + ((yMax - v) / (yMax - yMin)) * ph;
  if (opts.target != null) {
    ctx.strokeStyle = "rgba(159,176,198,.7)"; ctx.setLineDash([6, 5]); ctx.lineWidth = 1.4;
    ctx.beginPath(); ctx.moveTo(m.l, Y(opts.target)); ctx.lineTo(m.l + pw, Y(opts.target)); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = "rgba(159,176,198,.9)"; ctx.textAlign = "left"; ctx.fillText(`${opts.target}°`, m.l + 3, Y(opts.target) - 3);
  }
  for (const s of series) {
    ctx.globalAlpha = s.alpha ?? 1; ctx.strokeStyle = s.color; ctx.lineWidth = s.width || 2; ctx.beginPath();
    const stride = Math.max(1, Math.floor(s.values.length / 460));
    for (let idx = 0; idx < s.values.length; idx += stride) { const x = X(idx, s.values.length), y = Y(s.values[idx]); if (idx === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); }
    ctx.stroke();
  }
  ctx.globalAlpha = 1;
  if (opts.index != null && opts.marker) {
    const vals = opts.marker.values, ii = clamp(opts.index, 0, vals.length - 1), x = X(ii, vals.length);
    ctx.strokeStyle = "#f4b860"; ctx.lineWidth = 1.4; ctx.beginPath(); ctx.moveTo(x, m.t); ctx.lineTo(x, m.t + ph); ctx.stroke();
    ctx.fillStyle = "#f4b860"; ctx.beginPath(); ctx.arc(x, Y(vals[ii]), 3.4, 0, Math.PI * 2); ctx.fill();
  }
}

/* ── animation loop ──────────────────────────────────────── */
const tickers = [];
let lastT = 0, clock = 0, looping = false;
function frame(now) {
  const dt = lastT ? Math.min(0.05, (now - lastT) / 1000) : 0; lastT = now; clock += dt;
  for (const fn of tickers) fn(dt, clock);
  requestAnimationFrame(frame);
}
function startLoop() { if (!looping) { looping = true; requestAnimationFrame(frame); } }

/* ── dashboard controller ────────────────────────────────── */
function initDashboard() {
  const scene = $("#scene-main"), chart = $("#chart-main"), dt = DEFAULT_CONFIG.dt;
  let scenarioD = 2;
  let gains = { ...GAINS.PID };
  let extra = { initialAngleDeg: 12, inertia: 2, passiveDamping: 2, gyroNoiseDegS: 0, antiWindup: true };
  let presetSims = {}, activeSim = null;
  let index = 0, playing = true, speed = 1, loopPlay = false, mode = "PID";

  const buildCfg = (g) => normalizedConfig({ ...DEFAULT_CONFIG, ...extra, disturbanceTorque: scenarioD, gains: g });
  const rebuildPresets = () => MODES.forEach((mo) => (presetSims[mo] = simulate(buildCfg(GAINS[mo]))));
  const len = () => activeSim.time.length;

  function drawChartNow() {
    const series = MODES.filter((mo) => mo !== mode).map((mo) => ({ values: presetSims[mo].angleDeg, color: "rgba(159,176,198,.32)", width: 1.4, alpha: 1 }));
    series.push({ values: activeSim.angleDeg, color: "#4a95ff", width: 3, alpha: 1 });
    drawChart(chart, series, { yMin: -14, yMax: 14, duration: activeSim.config.duration, target: 0, index, marker: { values: activeSim.angleDeg } });
  }
  function updatePlayBtn() {
    $("#btn-play .play-icon").textContent = playing ? "❚❚" : "▶";
    $("#btn-play span:last-child").textContent = t(playing ? "pause" : "play");
  }
  function syncControls() {
    $("#k-kp").value = gains.kp; $("#k-kp-out").textContent = gains.kp;
    $("#k-ki").value = gains.ki; $("#k-ki-out").textContent = gains.ki;
    $("#k-kd").value = gains.kd; $("#k-kd-out").textContent = gains.kd;
    $("#adv-initial").value = extra.initialAngleDeg; $("#adv-wind").value = scenarioD;
    $("#adv-inertia").value = extra.inertia; $("#adv-damping").value = extra.passiveDamping; $("#adv-noise").value = extra.gyroNoiseDegS;
    $$(".mode-btn").forEach((b) => { const on = b.dataset.mode === mode; b.classList.toggle("is-active", on); b.setAttribute("aria-pressed", String(on)); });
    $$(".scenario-row .chip").forEach((c) => c.classList.toggle("is-active", SCENARIOS[c.dataset.scenario] === scenarioD));
    $("#scn-wind-val").textContent = `${signed(scenarioD, 0)} N·m`;
  }
  function updateResult() {
    const met = activeSim.metrics;
    $("#viewer-mode").textContent = mode;
    $("#verdict-badge").textContent = mode;
    $("#verdict-text").textContent = t("verdict_" + mode);
    $("#m-final").textContent = `${met.finalError.toFixed(1)}°`;
    $("#m-over").textContent = `${met.overshoot.toFixed(1)}°`;
    $("#m-settle").textContent = met.settlingTime == null ? t("not_settled") : `${met.settlingTime.toFixed(1)} s`;
  }
  function recompute({ replay = false, ghosts = false } = {}) {
    if (ghosts) rebuildPresets();
    mode = modeOf(gains); activeSim = simulate(buildCfg(gains));
    if (replay) { index = 0; playing = true; }
    else index = clamp(index, 0, len() - 1);
    $("#time-total").textContent = activeSim.config.duration.toFixed(1);
    syncControls(); updateResult(); drawChartNow(); updatePlayBtn();
  }

  // mode buttons
  $$(".mode-btn").forEach((b) => b.addEventListener("click", () => { gains = { ...GAINS[b.dataset.mode] }; recompute({ replay: true }); }));
  // gain sliders
  [["#k-kp", "kp"], ["#k-ki", "ki"], ["#k-kd", "kd"]].forEach(([sel, key]) => {
    $(sel).addEventListener("input", () => { gains[key] = Number($(sel).value); $(sel + "-out").textContent = $(sel).value; recompute({ replay: false }); });
  });
  // scenario chips
  $$(".scenario-row .chip").forEach((b) => b.addEventListener("click", () => { scenarioD = SCENARIOS[b.dataset.scenario]; recompute({ replay: true, ghosts: true }); }));
  // advanced
  const advMap = { "#adv-initial": "initialAngleDeg", "#adv-inertia": "inertia", "#adv-damping": "passiveDamping", "#adv-noise": "gyroNoiseDegS" };
  Object.entries(advMap).forEach(([sel, key]) => $(sel).addEventListener("input", () => { extra[key] = Number($(sel).value); recompute({ replay: false, ghosts: true }); }));
  $("#adv-wind").addEventListener("input", () => { scenarioD = Number($("#adv-wind").value); recompute({ replay: false, ghosts: true }); });
  $("#adv-antiwindup").addEventListener("change", (e) => { extra.antiWindup = e.target.checked; recompute({ replay: false, ghosts: true }); });
  // transport
  function togglePlay() { if (index >= len() - 1) index = 0; playing = !playing; updatePlayBtn(); }
  $("#btn-play").addEventListener("click", togglePlay);
  $("#btn-restart").addEventListener("click", () => { index = 0; playing = true; updatePlayBtn(); });
  $("#timeline").addEventListener("input", (e) => { playing = false; index = Math.round((Number(e.target.value) / 1000) * (len() - 1)); updatePlayBtn(); drawChartNow(); });
  $("#loop-toggle").addEventListener("change", (e) => { loopPlay = e.target.checked; });

  document.addEventListener("keydown", (e) => {
    const tag = document.activeElement?.tagName;
    if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA") return;
    if (e.code === "Space") { e.preventDefault(); togglePlay(); }
    else if (e.key === "1") { gains = { ...GAINS.P }; recompute({ replay: true }); }
    else if (e.key === "2") { gains = { ...GAINS.PD }; recompute({ replay: true }); }
    else if (e.key === "3") { gains = { ...GAINS.PI }; recompute({ replay: true }); }
    else if (e.key === "4") { gains = { ...GAINS.PID }; recompute({ replay: true }); }
    else if (e.key.toLowerCase() === "r") { index = 0; playing = true; updatePlayBtn(); }
    else if (e.key.toLowerCase() === "f") toggleFullscreen();
  });

  tickers.push(() => {
    if (playing) {
      index += Math.max(1, Math.round((1 / 60) * speed / dt));
      if (index >= len() - 1) { if (loopPlay) index = 0; else { index = len() - 1; playing = false; updatePlayBtn(); } }
      drawChartNow();
    }
    drawScene(scene, activeSim, index, { mode, clock });
    const i = clamp(index, 0, len() - 1);
    $("#tel-angle").textContent = `${signed(activeSim.angleDeg[i])}°`;
    $("#tel-rate").textContent = `${signed(activeSim.rateDeg[i])}°/s`;
    $("#tel-cmd").textContent = `${signed(activeSim.command[i])} N·m`;
    $("#tel-pid").textContent = `${signed(activeSim.pTerm[i], 1)} / ${signed(activeSim.iTerm[i], 1)} / ${signed(activeSim.dTerm[i], 1)}`;
    $("#time-now").textContent = (i * dt).toFixed(2);
    $("#timeline").value = String(Math.round((i / (len() - 1)) * 1000));
    const sat = Boolean(activeSim.saturated[i]);
    const st = $("#status-text"); st.textContent = t(sat ? "st_saturated" : "st_normal"); st.className = sat ? "sat" : "ok";
  });

  langHooks.push(() => { updateResult(); updatePlayBtn(); $("#status-text").textContent = t($("#status-text").className === "sat" ? "st_saturated" : "st_normal"); });
  recompute({ ghosts: true }); playing = true; updatePlayBtn();
}

function init() {
  applyLanguage();
  $("#btn-language")?.addEventListener("click", () => { lang = lang === "zh-TW" ? "en" : "zh-TW"; storageSet("bpc-pid-lang", lang); applyLanguage(); });
  $("#btn-fullscreen")?.addEventListener("click", toggleFullscreen);
  initDashboard();
  startLoop();
}
if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", init);
else init();
