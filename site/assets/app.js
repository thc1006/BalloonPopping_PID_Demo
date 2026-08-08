"use strict";

const DEFAULT_CONFIG = Object.freeze({
  dt: 0.01,
  duration: 15,
  targetAngleDeg: 0,
  initialAngleDeg: 12,
  disturbanceTorque: 2,
  disturbanceStart: 0.5,
  inertia: 2,
  passiveDamping: 2,
  gyroNoiseDegS: 0,
  randomSeed: 42,
  derivativeFilterTau: 0.05,
  integralLimit: 3,
  antiWindup: true,
  tvcLimitDeg: 15,
  tvcRateDegS: 60,
  torqueLimit: 10,
  torqueRateNmS: 20,
  actuatorLagTau: 0,
  lockLimits: true,
  gains: { kp: 25, ki: 8, kd: 0 },
  mode: "PI",
});

const PRESETS = Object.freeze({
  P: { mode: "P", gains: { kp: 25, ki: 0, kd: 0 }, antiWindup: true, gyroNoiseDegS: 0 },
  PI: { mode: "PI", gains: { kp: 25, ki: 8, kd: 0 }, antiWindup: true, gyroNoiseDegS: 0 },
  PID: { mode: "PID", gains: { kp: 25, ki: 8, kd: 6 }, antiWindup: true, gyroNoiseDegS: 0 },
  HIGH_P: { mode: "P↑", gains: { kp: 55, ki: 0, kd: 0 }, antiWindup: true, gyroNoiseDegS: 0 },
  WINDUP: { mode: "I↑", gains: { kp: 25, ki: 16, kd: 0 }, antiWindup: false, gyroNoiseDegS: 0, disturbanceTorque: 4 },
  NOISY_D: { mode: "D~", gains: { kp: 25, ki: 8, kd: 8 }, antiWindup: true, gyroNoiseDegS: 0.8, derivativeFilterTau: 0.02 },
});

const I18N = {
  "zh-TW": {
    brand_subtitle: "PI / PID 火箭控制示範工作台",
    nav_lab: "控制實驗室", nav_compare: "PI / PID 比較", nav_guide: "Demo 指南",
    offline_ready: "離線可用", same_rocket: "同一支火箭，只改控制器",
    restart: "重新開始", play: "播放", pause: "暫停", speed: "速度", record: "錄製",
    teaching_model: "教學模型", roll_angle: "Roll 角度", roll_rate: "Roll 角速度", roll_command: "Roll 命令",
    angle_chart: "Roll 角度對時間", command_chart: "Roll 命令對時間", target_zero: "目標 0°",
    run_metrics: "本次數據", final_error: "最終誤差", overshoot: "越過目標", settling_time: "安定時間", saturation_ratio: "碰到輸出上限", teaching_score: "教學穩定度",
    config_title: "控制器與情境", saved: "已套用", unsaved: "尚未套用", controller: "控制器", scenario: "情境", limits: "限制", presets: "範例",
    pi_summary: "消除固定偏差，但可能衝過目標。", p_summary: "立即修正，但固定擾動會留下偏差。", pid_summary: "D 提前煞車，降低過衝與震盪。", custom_summary: "使用目前欄位中的自訂參數。",
    kp_help: "現在偏多少", ki_help: "過去累積多久", kd_help: "接近目標多快", target_roll: "目標 Roll", d_filter: "D 濾波時間", integral_limit: "積分值限制", anti_windup: "積分抗飽和", anti_windup_help: "輸出已滿時停止錯誤累積",
    fair_demo: "公平比較方式", fair_demo_copy: "先跑 PI，再只把 Kd 從 0 改成 6。Kp、Ki、情境與限制都不變。",
    calm: "無擾動", constant_wind: "持續側風", strong_disturbance: "強擾動", sensor_noise: "感測雜訊", initial_roll: "初始 Roll", duration: "模擬長度", disturbance: "持續擾動", disturbance_start: "擾動開始", inertia: "轉動慣量", passive_damping: "被動阻尼", gyro_noise: "Gyro 雜訊", random_seed: "隨機種子",
    model_scope: "模型範圍", model_scope_copy: "這是用來解釋 P、I、D 差異的一軸 Roll 教學模型，不是正式競賽的六自由度分數。",
    lock_limits: "鎖定競賽預設限制", lock_limits_help: "避免 Demo 中意外改掉基準", reference_only: "本 Roll Demo 僅顯示參考", max_gimbal: "最大偏轉", gimbal_rate: "變化速度", used_by_demo: "本 Demo 實際使用", max_roll_torque: "最大力矩", roll_slew: "力矩變化率", actuator_lag: "致動器一階延遲", slew_rate: "變化率",
    preset_p_title: "P：留下固定偏差", preset_pi_title: "PI：消除偏差但過衝", preset_pid_title: "PID：D 提前煞車", preset_highp_title: "P 太大：快速但震盪", preset_windup_title: "積分飽和：卡在上限", preset_noisyd_title: "D 對雜訊敏感", backup_video: "現場備援影片",
    reset_config: "恢復預設", export_config: "匯出 JSON", import_config: "匯入 JSON", apply_run: "套用並執行", status: "狀態", official_notice: "Teaching model · not an official competition score",
    compare_page_title: "PI 與 PID 同步比較", compare_page_copy: "同一支火箭、同一個擾動、同一組 Kp 與 Ki；右側只加入 Kd = 6。", pi_compare_caption: "I 消除固定偏差，但記憶可能讓火箭衝過 0°", pid_compare_caption: "D 看見接近速度，在越過目標以前先煞車", only_d_changes: "只改 D", p_now: "看現在", p_now_copy: "誤差越大，立即修正越大。", i_past: "記過去", i_past_copy: "累積固定偏差，建立持續反向力矩。", d_trend: "看趨勢", d_trend_copy: "接近太快就提前收力，增加阻尼。", back_to_lab: "返回控制實驗室",
    guide_title: "現場 Demo 操作腳本", guide_copy: "先用 PI 建立問題，再只加入 D；最後用同步比較頁收斂重點。", open_lab: "開啟控制實驗室", step1_title: "先跑 PI", step1_copy: "按 PI → 播放。指出 I 能把固定偏差消除，但角度會越過 0°。", step2_title: "只加入 D", step2_copy: "切到 PID；Kp、Ki、側風與限制完全不變，只讓 Kd = 6。", step3_title: "看兩種證據", step3_copy: "動畫看火箭的動態直覺；角度曲線看越過量與安定時間。", step4_title: "用比較頁收尾", step4_copy: "同步播放 PI 與 PID，講出一句話：D 不是推得更大，而是更早知道何時該收手。", open_compare: "開啟同步比較", speaker_line_title: "台上可直接說", speaker_line: "P 看現在，I 記過去，D 看趨勢。I 把長期偏差消掉；D 則在火箭還沒越過目標以前，從角速度看出它接近得太快，因此提早煞車。",
    shortcuts: "快捷鍵", play_pause: "播放／暫停", fullscreen: "全螢幕", backup_title: "備援錄影", backup_copy: "現場互動為主；瀏覽器或環境出問題時，直接播放下列內建 MP4。", download: "下載", limits_title: "Demo 中顯示的限制", limits_note: "TVC 是角度；Roll 是力矩，兩者不能用同一組單位解讀。", guide_footer: "建議流程：Live Demo → 同步比較 → 備援影片只在需要時使用",
    not_settled: "未進入", normal: "Normal", saturated: "Saturated", recording: "錄製中…", record_done: "錄影完成並開始下載。", record_unsupported: "瀏覽器不支援 Canvas 錄影，請使用內建 MP4。", config_exported: "設定已匯出。", config_imported: "設定已匯入並套用。", invalid_config: "設定檔格式無法讀取。", screenshot_saved: "畫面已下載。", applied: "設定已套用。", limits_locked: "已恢復競賽預設限制。"
  },
  en: {
    brand_subtitle: "PI / PID rocket control demonstration workstation",
    nav_lab: "Control Lab", nav_compare: "PI / PID Compare", nav_guide: "Demo Guide",
    offline_ready: "Offline ready", same_rocket: "Same rocket; only the controller changes",
    restart: "Restart", play: "Play", pause: "Pause", speed: "Speed", record: "Record",
    teaching_model: "Teaching model", roll_angle: "Roll angle", roll_rate: "Roll rate", roll_command: "Roll command",
    angle_chart: "Roll angle vs. time", command_chart: "Roll command vs. time", target_zero: "Target 0°",
    run_metrics: "Run metrics", final_error: "Final error", overshoot: "Overshoot", settling_time: "Settling time", saturation_ratio: "Output at limit", teaching_score: "Teaching stability",
    config_title: "Controller & scenario", saved: "Applied", unsaved: "Not applied", controller: "Controller", scenario: "Scenario", limits: "Limits", presets: "Presets",
    pi_summary: "Removes persistent error, but may cross the target.", p_summary: "Responds immediately, but leaves an offset under constant disturbance.", pid_summary: "D brakes early and reduces overshoot and oscillation.", custom_summary: "Using the custom parameters in the fields.",
    kp_help: "How far away now", ki_help: "How long it has been wrong", kd_help: "How fast it approaches", target_roll: "Target roll", d_filter: "D filter time", integral_limit: "Integral limit", anti_windup: "Integral anti-windup", anti_windup_help: "Stop harmful accumulation while output is saturated",
    fair_demo: "Fair comparison", fair_demo_copy: "Run PI first, then change only Kd from 0 to 6. Keep Kp, Ki, scenario, and limits unchanged.",
    calm: "No disturbance", constant_wind: "Constant side torque", strong_disturbance: "Strong disturbance", sensor_noise: "Sensor noise", initial_roll: "Initial roll", duration: "Duration", disturbance: "Disturbance torque", disturbance_start: "Disturbance starts", inertia: "Moment of inertia", passive_damping: "Passive damping", gyro_noise: "Gyro noise", random_seed: "Random seed",
    model_scope: "Model scope", model_scope_copy: "This is a one-axis Roll teaching model for explaining P, I, and D—not an official six-degree-of-freedom score.",
    lock_limits: "Lock competition defaults", lock_limits_help: "Prevent accidental changes during the demo", reference_only: "Reference only in this Roll demo", max_gimbal: "Max gimbal", gimbal_rate: "Gimbal slew", used_by_demo: "Used by this demo", max_roll_torque: "Max torque", roll_slew: "Torque slew", actuator_lag: "First-order actuator lag", slew_rate: "Slew rate",
    preset_p_title: "P: steady-state offset", preset_pi_title: "PI: removes offset, overshoots", preset_pid_title: "PID: D brakes early", preset_highp_title: "High P: fast but oscillatory", preset_windup_title: "Integral windup: stuck at limit", preset_noisyd_title: "D is sensitive to noise", backup_video: "Presentation backup videos",
    reset_config: "Reset defaults", export_config: "Export JSON", import_config: "Import JSON", apply_run: "Apply & run", status: "Status", official_notice: "Teaching model · not an official competition score",
    compare_page_title: "Synchronized PI vs. PID", compare_page_copy: "Same rocket, disturbance, Kp, and Ki; only the right side adds Kd = 6.", pi_compare_caption: "I removes persistent error, but its memory can carry the rocket past 0°", pid_compare_caption: "D sees the approach rate and brakes before crossing the target", only_d_changes: "Only D changes", p_now: "Present", p_now_copy: "More error produces more immediate correction.", i_past: "Past", i_past_copy: "Persistent error builds the counter-torque.", d_trend: "Trend", d_trend_copy: "A fast approach reduces the command early and adds damping.", back_to_lab: "Back to Control Lab",
    guide_title: "Live demo runbook", guide_copy: "Establish the problem with PI, add only D, then close with synchronized comparison.", open_lab: "Open Control Lab", step1_title: "Run PI first", step1_copy: "Select PI and play. Point out that I removes the persistent offset but crosses 0°.", step2_title: "Add only D", step2_copy: "Switch to PID. Keep Kp, Ki, disturbance, and limits unchanged; set only Kd = 6.", step3_title: "Show two kinds of evidence", step3_copy: "Use animation for intuition, and the angle curve for overshoot and settling time.", step4_title: "Close on the compare page", step4_copy: "Play PI and PID together: D does not push harder; it knows earlier when to back off.", open_compare: "Open synchronized comparison", speaker_line_title: "Speaker line", speaker_line: "P sees the present, I remembers the past, and D sees the trend. I removes the persistent offset; D sees that the rocket is approaching too fast and brakes before it crosses the target.",
    shortcuts: "Shortcuts", play_pause: "Play / pause", fullscreen: "Fullscreen", backup_title: "Backup recordings", backup_copy: "Use the interactive demo first. If the browser or environment fails, play the included MP4 files.", download: "Download", limits_title: "Limits shown in the demo", limits_note: "TVC is an angle; Roll is a torque. Do not interpret them as the same unit.", guide_footer: "Recommended flow: Live Demo → Synchronized Comparison → Backup video only when needed",
    not_settled: "Not settled", normal: "Normal", saturated: "Saturated", recording: "Recording…", record_done: "Recording complete; download started.", record_unsupported: "Canvas recording is not supported. Use the included MP4.", config_exported: "Configuration exported.", config_imported: "Configuration imported and applied.", invalid_config: "The configuration file could not be read.", screenshot_saved: "Screenshot downloaded.", applied: "Configuration applied.", limits_locked: "Competition default limits restored."
  }
};

const $ = (selector, root = document) => root.querySelector(selector);
const $$ = (selector, root = document) => [...root.querySelectorAll(selector)];
const clamp = (n, min, max) => Math.min(max, Math.max(min, n));
const degToRad = (deg) => deg * Math.PI / 180;
const radToDeg = (rad) => rad * 180 / Math.PI;
const copy = (obj) => JSON.parse(JSON.stringify(obj));

function storageGet(key, fallback) { try { const v = localStorage.getItem(key); return v == null ? fallback : JSON.parse(v); } catch { return fallback; } }
function storageSet(key, value) { try { localStorage.setItem(key, JSON.stringify(value)); } catch { /* no-op */ } }

let lang = storageGet("bpc-pid-language", "zh-TW");
if (!I18N[lang]) lang = "zh-TW";
function t(key) { return I18N[lang][key] ?? key; }
function applyLanguage() {
  document.documentElement.lang = lang;
  $$('[data-i18n]').forEach((node) => { const key = node.dataset.i18n; if (I18N[lang][key] != null) node.textContent = I18N[lang][key]; });
  const button = $("#btn-language"); if (button) button.textContent = lang === "zh-TW" ? "EN" : "中文";
}
function initCommon() {
  applyLanguage();
  $("#btn-language")?.addEventListener("click", () => { lang = lang === "zh-TW" ? "en" : "zh-TW"; storageSet("bpc-pid-language", lang); applyLanguage(); refreshPageText?.(); });
  $("#btn-fullscreen")?.addEventListener("click", toggleFullscreen);
}
async function toggleFullscreen() { try { if (!document.fullscreenElement) await document.documentElement.requestFullscreen(); else await document.exitFullscreen(); } catch { /* ignored */ } }
function toast(message, isError = false) { const el = $("#toast"); if (!el) return; el.textContent = message; el.classList.toggle("is-error", isError); el.classList.add("is-visible"); clearTimeout(toast.timer); toast.timer = setTimeout(() => el.classList.remove("is-visible"), 2600); }
function signed(value, digits = 2) { const n = Math.abs(value) < 0.0005 ? 0 : value; return `${n >= 0 ? "+" : ""}${n.toFixed(digits)}`; }

function mulberry32(seed) {
  let a = seed >>> 0;
  return () => { a |= 0; a = a + 0x6D2B79F5 | 0; let r = Math.imul(a ^ a >>> 15, 1 | a); r = r + Math.imul(r ^ r >>> 7, 61 | r) ^ r; return ((r ^ r >>> 14) >>> 0) / 4294967296; };
}
function gaussian(random) { const u = Math.max(1e-12, random()); const v = Math.max(1e-12, random()); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); }

function normalizedConfig(input = {}) {
  const base = copy(DEFAULT_CONFIG);
  const merged = { ...base, ...input, gains: { ...base.gains, ...(input.gains || {}) } };
  merged.dt = 0.01;
  merged.duration = clamp(Number(merged.duration) || 15, 3, 30);
  merged.targetAngleDeg = clamp(Number(merged.targetAngleDeg) || 0, -30, 30);
  merged.initialAngleDeg = clamp(Number(merged.initialAngleDeg) || 0, -45, 45);
  merged.disturbanceTorque = clamp(Number(merged.disturbanceTorque) || 0, -10, 10);
  merged.disturbanceStart = clamp(Number(merged.disturbanceStart) || 0, 0, merged.duration);
  merged.inertia = clamp(Number(merged.inertia) || 2, 0.1, 30);
  merged.passiveDamping = clamp(Number(merged.passiveDamping) || 0, 0, 20);
  merged.gyroNoiseDegS = clamp(Number(merged.gyroNoiseDegS) || 0, 0, 2);
  merged.randomSeed = Math.max(0, Math.floor(Number(merged.randomSeed) || 0));
  merged.derivativeFilterTau = clamp(Number(merged.derivativeFilterTau) || 0, 0, 1);
  merged.integralLimit = clamp(Number(merged.integralLimit) || 3, 0.1, 20);
  merged.tvcLimitDeg = clamp(Number(merged.tvcLimitDeg) || 15, 1, 45);
  merged.tvcRateDegS = clamp(Number(merged.tvcRateDegS) || 60, 1, 360);
  merged.torqueLimit = clamp(Number(merged.torqueLimit) || 10, 1, 50);
  merged.torqueRateNmS = clamp(Number(merged.torqueRateNmS) || 20, 1, 200);
  merged.actuatorLagTau = clamp(Number(merged.actuatorLagTau) || 0, 0, 1);
  merged.gains.kp = clamp(Number(merged.gains.kp) || 0, 0, 80);
  merged.gains.ki = clamp(Number(merged.gains.ki) || 0, 0, 25);
  merged.gains.kd = clamp(Number(merged.gains.kd) || 0, 0, 20);
  merged.antiWindup = Boolean(merged.antiWindup);
  merged.lockLimits = Boolean(merged.lockLimits);
  return merged;
}

function simulate(configInput) {
  const c = normalizedConfig(configInput);
  const steps = Math.round(c.duration / c.dt);
  const time = new Float64Array(steps + 1);
  const angle = new Float64Array(steps + 1);
  const rate = new Float64Array(steps + 1);
  const measuredRate = new Float64Array(steps + 1);
  const command = new Float64Array(steps + 1);
  const pTerm = new Float64Array(steps + 1);
  const iTerm = new Float64Array(steps + 1);
  const dTerm = new Float64Array(steps + 1);
  const saturated = new Uint8Array(steps + 1);
  const random = mulberry32(c.randomSeed);
  const target = degToRad(c.targetAngleDeg);
  angle[0] = degToRad(c.initialAngleDeg);
  let integral = 0;
  let filteredRate = 0;
  let slewOutput = 0;
  let actualOutput = 0;
  const maxStep = c.torqueRateNmS * c.dt;
  const dAlpha = c.derivativeFilterTau <= 0 ? 1 : c.dt / (c.derivativeFilterTau + c.dt);
  const actuatorAlpha = c.actuatorLagTau <= 0 ? 1 : c.dt / (c.actuatorLagTau + c.dt);

  for (let k = 0; k < steps; k += 1) {
    const now = k * c.dt;
    time[k] = now;
    const noisyRate = rate[k] + degToRad(c.gyroNoiseDegS * gaussian(random));
    measuredRate[k] = noisyRate;
    filteredRate += dAlpha * (noisyRate - filteredRate);
    const error = target - angle[k];
    const proposedIntegral = clamp(integral + error * c.dt, -c.integralLimit, c.integralLimit);
    let p = c.gains.kp * error;
    let i = c.gains.ki * proposedIntegral;
    let d = -c.gains.kd * filteredRate;
    let raw = p + i + d;

    if (c.gains.ki !== 0) {
      if (!c.antiWindup) integral = proposedIntegral;
      else {
        const within = Math.abs(raw) <= c.torqueLimit;
        const helpsUpper = raw > c.torqueLimit && error < 0;
        const helpsLower = raw < -c.torqueLimit && error > 0;
        if (within || helpsUpper || helpsLower) integral = proposedIntegral;
      }
    }

    p = c.gains.kp * error;
    i = c.gains.ki * integral;
    d = -c.gains.kd * filteredRate;
    raw = p + i + d;
    const limited = clamp(raw, -c.torqueLimit, c.torqueLimit);
    slewOutput = clamp(limited, slewOutput - maxStep, slewOutput + maxStep);
    actualOutput += actuatorAlpha * (slewOutput - actualOutput);

    pTerm[k] = p; iTerm[k] = i; dTerm[k] = d; command[k] = actualOutput;
    saturated[k] = Math.abs(raw) >= c.torqueLimit - 1e-8 ? 1 : 0;
    const disturbance = now >= c.disturbanceStart ? c.disturbanceTorque : 0;
    const angularAcceleration = (actualOutput + disturbance - c.passiveDamping * rate[k]) / c.inertia;
    rate[k + 1] = rate[k] + angularAcceleration * c.dt;
    angle[k + 1] = angle[k] + rate[k + 1] * c.dt;
  }

  time[steps] = c.duration;
  measuredRate[steps] = rate[steps];
  command[steps] = command[steps - 1] || 0;
  pTerm[steps] = pTerm[steps - 1] || 0; iTerm[steps] = iTerm[steps - 1] || 0; dTerm[steps] = dTerm[steps - 1] || 0; saturated[steps] = saturated[steps - 1] || 0;
  const angleDeg = Float64Array.from(angle, radToDeg);
  const rateDeg = Float64Array.from(rate, radToDeg);
  const measuredRateDeg = Float64Array.from(measuredRate, radToDeg);
  const metrics = calculateMetrics(c, angleDeg, rateDeg, saturated, command);
  return { config: c, time, angle, angleDeg, rate, rateDeg, measuredRateDeg, command, pTerm, iTerm, dTerm, saturated, metrics };
}

function calculateMetrics(c, angleDeg, rateDeg, saturated, command) {
  const target = c.targetAngleDeg;
  const initialSign = Math.sign(c.initialAngleDeg - target) || 1;
  const finalError = Math.abs(angleDeg.at(-1) - target);
  let overshoot = 0, saturationCount = 0, peakCommand = 0;
  for (let k = 0; k < angleDeg.length; k += 1) {
    const relative = angleDeg[k] - target;
    if (initialSign > 0) overshoot = Math.max(overshoot, -relative);
    else overshoot = Math.max(overshoot, relative);
    saturationCount += saturated[k]; peakCommand = Math.max(peakCommand, Math.abs(command[k]));
  }
  let settlingTime = null;
  const angleBand = 0.5, rateBand = 1.0;
  for (let k = 0; k < angleDeg.length; k += 1) {
    let stable = true;
    for (let j = k; j < angleDeg.length; j += 1) {
      if (Math.abs(angleDeg[j] - target) > angleBand || Math.abs(rateDeg[j]) > rateBand) { stable = false; break; }
    }
    if (stable) { settlingTime = k * c.dt; break; }
  }
  const saturationPercent = 100 * saturationCount / saturated.length;
  const score = Math.round(clamp(100 - finalError * 5 - overshoot * 3 - (settlingTime == null ? 25 : settlingTime * 1.35) - saturationPercent * .18, 0, 100));
  return { finalError, overshoot, settlingTime, saturationPercent, peakCommand, score };
}

function roundRect(ctx, x, y, w, h, r) { const rr = Math.min(r, w / 2, h / 2); ctx.beginPath(); ctx.moveTo(x + rr, y); ctx.arcTo(x + w, y, x + w, y + h, rr); ctx.arcTo(x + w, y + h, x, y + h, rr); ctx.arcTo(x, y + h, x, y, rr); ctx.arcTo(x, y, x + w, y, rr); ctx.closePath(); }
function drawGrid(ctx, w, h) {
  ctx.save();
  const horizon = h * .58;
  ctx.strokeStyle = "rgba(75,104,140,.25)"; ctx.lineWidth = 1;
  for (let i = -8; i <= 8; i += 1) { const x0 = w * .45 + i * w * .035; ctx.beginPath(); ctx.moveTo(x0, horizon); ctx.lineTo(w * .45 + i * w * .105, h); ctx.stroke(); }
  for (let j = 0; j < 12; j += 1) { const p = j / 11; const y = horizon + (p * p) * (h - horizon); const half = w * (.11 + p * .5); ctx.beginPath(); ctx.moveTo(w * .45 - half, y); ctx.lineTo(w * .45 + half, y); ctx.stroke(); }
  ctx.restore();
}
function drawBalloons(ctx, w, h, time, seed = 7) {
  const random = mulberry32(seed);
  ctx.save();
  for (let i = 0; i < 18; i += 1) {
    const x = w * (.08 + random() * .74);
    const baseY = h * (.52 + random() * .36);
    const drift = Math.sin(time * .35 + i) * 5;
    const y = baseY - Math.min(time, 12) * (1.2 + random() * 1.7);
    const radius = 3.5 + random() * 4.5;
    ctx.globalAlpha = .32 + random() * .45;
    ctx.fillStyle = i % 4 === 0 ? "#8b9cb3" : "#cf4fff";
    ctx.beginPath(); ctx.arc(x + drift, y, radius, 0, Math.PI * 2); ctx.fill();
    ctx.strokeStyle = "rgba(230,220,255,.35)"; ctx.beginPath(); ctx.moveTo(x + drift, y + radius); ctx.quadraticCurveTo(x + drift + 5, y + radius + 7, x + drift + 1, y + radius + 14); ctx.stroke();
  }
  ctx.restore();
}
function drawRocket(ctx, x, y, scale, time) {
  ctx.save(); ctx.translate(x, y); ctx.scale(scale, scale);
  const flame = 22 + 7 * Math.sin(time * 12);
  const glow = ctx.createRadialGradient(0, 39, 2, 0, 39, 34); glow.addColorStop(0, "rgba(255,222,125,.75)"); glow.addColorStop(1, "rgba(255,90,40,0)"); ctx.fillStyle = glow; ctx.beginPath(); ctx.arc(0, 39, 34, 0, Math.PI * 2); ctx.fill();
  const flameGrad = ctx.createLinearGradient(0, 20, 0, 20 + flame); flameGrad.addColorStop(0, "#fff6b0"); flameGrad.addColorStop(.5, "#ff9f43"); flameGrad.addColorStop(1, "rgba(240,80,70,0)"); ctx.fillStyle = flameGrad; ctx.beginPath(); ctx.moveTo(-6, 21); ctx.quadraticCurveTo(0, 24 + flame, 6, 21); ctx.closePath(); ctx.fill();
  const body = ctx.createLinearGradient(-14, 0, 14, 0); body.addColorStop(0, "#b9c8d9"); body.addColorStop(.48, "#ffffff"); body.addColorStop(1, "#6d7f95"); ctx.fillStyle = body; ctx.beginPath(); ctx.moveTo(0, -42); ctx.quadraticCurveTo(14, -26, 13, 2); ctx.lineTo(10, 24); ctx.lineTo(-10, 24); ctx.lineTo(-13, 2); ctx.quadraticCurveTo(-14, -26, 0, -42); ctx.fill();
  ctx.fillStyle = "#e04a4f"; ctx.fillRect(-11, 7, 22, 9); ctx.fillStyle = "#3d8bfd"; ctx.fillRect(-8, -2, 16, 5);
  ctx.fillStyle = "#d0dbe8"; ctx.beginPath(); ctx.moveTo(-10, 13); ctx.lineTo(-25, 29); ctx.lineTo(-8, 24); ctx.closePath(); ctx.fill(); ctx.beginPath(); ctx.moveTo(10, 13); ctx.lineTo(25, 29); ctx.lineTo(8, 24); ctx.closePath(); ctx.fill();
  ctx.restore();
}
function drawAftDial(ctx, x, y, r, angleRad, angleDeg, rateDeg, mode) {
  ctx.save();
  ctx.fillStyle = "rgba(10,15,23,.8)"; ctx.strokeStyle = "rgba(74,104,140,.85)"; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
  for (let i = 0; i < 12; i += 1) { const a = i * Math.PI / 6; const inner = i % 3 === 0 ? r * .78 : r * .85; ctx.strokeStyle = i % 3 === 0 ? "rgba(180,203,230,.65)" : "rgba(95,122,155,.5)"; ctx.lineWidth = i % 3 === 0 ? 2 : 1; ctx.beginPath(); ctx.moveTo(x + Math.cos(a) * inner, y + Math.sin(a) * inner); ctx.lineTo(x + Math.cos(a) * r * .93, y + Math.sin(a) * r * .93); ctx.stroke(); }
  ctx.strokeStyle = "rgba(139,156,179,.55)"; ctx.setLineDash([7,6]); ctx.beginPath(); ctx.moveTo(x - r * .74, y); ctx.lineTo(x + r * .74, y); ctx.moveTo(x, y - r * .74); ctx.lineTo(x, y + r * .74); ctx.stroke(); ctx.setLineDash([]);
  ctx.translate(x, y); ctx.rotate(angleRad); const color = mode === "PID" ? "#3dd68c" : mode === "PI" ? "#a66cff" : "#3d8bfd"; ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = r * .08; ctx.lineCap = "round"; ctx.beginPath(); ctx.moveTo(-r * .57, 0); ctx.lineTo(r * .57, 0); ctx.stroke(); ctx.beginPath(); ctx.moveTo(0, -r * .57); ctx.lineTo(0, r * .57); ctx.stroke(); for (const [fx, fy] of [[-.62,-.62],[.62,-.62],[-.62,.62],[.62,.62]]) { ctx.save(); ctx.translate(fx * r, fy * r); ctx.rotate(Math.atan2(fy, fx)); ctx.beginPath(); ctx.moveTo(-r*.12,-r*.1); ctx.lineTo(r*.15,0); ctx.lineTo(-r*.12,r*.1); ctx.closePath(); ctx.fill(); ctx.restore(); } ctx.fillStyle = "#dfe8f3"; ctx.beginPath(); ctx.arc(0,0,r*.1,0,Math.PI*2); ctx.fill(); ctx.restore();
  ctx.save(); ctx.textAlign = "center"; ctx.fillStyle = "#8b9cb3"; ctx.font = `${Math.max(11,r*.09)}px Segoe UI`; ctx.fillText("AFT VIEW · ROLL", x, y - r - 16); ctx.fillStyle = mode === "PID" ? "#3dd68c" : "#e7ecf3"; ctx.font = `800 ${Math.max(16,r*.14)}px ui-monospace`; ctx.fillText(`${signed(angleDeg)}°`, x, y + r + 25); ctx.fillStyle = "#8b9cb3"; ctx.font = `${Math.max(10,r*.08)}px ui-monospace`; ctx.fillText(`${signed(rateDeg)}°/s`, x, y + r + 43); ctx.restore();
}
function drawScene(canvas, result, index, modeLabel, compact = false) {
  const ctx = canvas.getContext("2d", { alpha: false }); const w = canvas.width, h = canvas.height; const i = clamp(index,0,result.time.length-1); const time = result.time[i];
  const bg = ctx.createLinearGradient(0,0,0,h); bg.addColorStop(0,"#070b11"); bg.addColorStop(.58,"#0b111a"); bg.addColorStop(1,"#111b29"); ctx.fillStyle = bg; ctx.fillRect(0,0,w,h);
  ctx.save(); for (let s=0;s<34;s+=1){const x=(s*193+51)%w, y=40+((s*97+31)%Math.max(80,Math.floor(h*.36))); ctx.fillStyle=`rgba(170,198,230,${.12+(s%5)*.06})`; ctx.fillRect(x,y,1.5,1.5);} ctx.restore();
  drawGrid(ctx,w,h); drawBalloons(ctx,w,h,time,result.config.randomSeed+17);
  const launchX=w*.4, launchY=h*.81; const rocketX=launchX + Math.sin(time*.22)*w*.008; const rocketY=launchY-Math.min(time,12)*h*.035;
  ctx.strokeStyle="rgba(61,139,253,.52)"; ctx.lineWidth=2; ctx.beginPath(); for(let k=0;k<=i;k+=Math.max(1,Math.floor(result.time.length/180))){const tt=result.time[k]; const xx=launchX+Math.sin(tt*.22)*w*.008; const yy=launchY-Math.min(tt,12)*h*.035; if(k===0)ctx.moveTo(xx,yy);else ctx.lineTo(xx,yy);} ctx.stroke();
  drawRocket(ctx,rocketX,rocketY,compact?.72:1,time);
  if(time>=result.config.disturbanceStart && Math.abs(result.config.disturbanceTorque)>.01){ctx.save();ctx.strokeStyle="#f07178";ctx.fillStyle="#f07178";ctx.lineWidth=3;const dir=Math.sign(result.config.disturbanceTorque)||1;const y=rocketY-10;ctx.beginPath();ctx.moveTo(rocketX-dir*75,y);ctx.lineTo(rocketX-dir*22,y);ctx.stroke();ctx.beginPath();ctx.moveTo(rocketX-dir*22,y);ctx.lineTo(rocketX-dir*35,y-8);ctx.lineTo(rocketX-dir*35,y+8);ctx.closePath();ctx.fill();ctx.font="700 12px Segoe UI";ctx.textAlign=dir>0?"right":"left";ctx.fillText(`${signed(result.config.disturbanceTorque,1)} N·m`,rocketX-dir*78,y+4);ctx.restore();}
  const dialR=Math.min(w,h)*(compact?.19:.18); drawAftDial(ctx,w*.78,h*.47,dialR,result.angle[i],result.angleDeg[i],result.rateDeg[i],modeLabel.startsWith("PID")?"PID":modeLabel.startsWith("PI")?"PI":"P");
  ctx.save(); ctx.fillStyle="rgba(10,15,23,.82)"; ctx.strokeStyle="rgba(65,91,124,.85)"; roundRect(ctx,18,18,compact?260:330,compact?78:98,10); ctx.fill(); ctx.stroke(); ctx.fillStyle="#e7ecf3"; ctx.font=`800 ${compact?16:20}px Segoe UI`; ctx.fillText("Balloon Popping · Roll Control",34,compact?44:49); ctx.fillStyle="#6eb5ff"; ctx.font=`800 ${compact?13:15}px ui-monospace`; ctx.fillText(modeLabel,34,compact?66:76); ctx.fillStyle="#8b9cb3"; ctx.font=`${compact?11:13}px ui-monospace`; ctx.fillText(`t = ${time.toFixed(2)} s`,compact?170:200,compact?66:76); if(!compact){ctx.fillText(`command = ${signed(result.command[i],2)} N·m`,34,98);} ctx.restore();
  if(!compact){const barX=w*.58,barY=h*.85,barW=w*.34,barH=14;ctx.fillStyle="rgba(10,15,23,.86)";roundRect(ctx,barX-15,barY-27,barW+30,58,10);ctx.fill();ctx.fillStyle="#26364c";roundRect(ctx,barX,barY,barW,barH,7);ctx.fill();const zero=barX+barW/2;const width=Math.abs(result.command[i])/result.config.torqueLimit*barW/2;ctx.fillStyle=result.saturated[i]?"#f07178":"#3d8bfd";roundRect(ctx,result.command[i]>=0?zero:zero-width,barY,width,barH,7);ctx.fill();ctx.strokeStyle="#9aabc0";ctx.beginPath();ctx.moveTo(zero,barY-3);ctx.lineTo(zero,barY+barH+3);ctx.stroke();ctx.fillStyle="#8b9cb3";ctx.font="11px ui-monospace";ctx.textAlign="center";ctx.fillText(`Roll command · ±${result.config.torqueLimit} N·m`,barX+barW/2,barY-8);}
}

function drawLineChart(canvas, series, options = {}) {
  const ctx = canvas.getContext("2d", { alpha: false }); const w=canvas.width,h=canvas.height; const margin={l:48,r:16,t:14,b:30}; const pw=w-margin.l-margin.r, ph=h-margin.t-margin.b; const duration=options.duration; const yMin=options.yMin, yMax=options.yMax;
  ctx.fillStyle="#0a0f17";ctx.fillRect(0,0,w,h);ctx.strokeStyle="rgba(74,104,140,.28)";ctx.lineWidth=1;ctx.fillStyle="#8b9cb3";ctx.font="10px ui-monospace";
  for(let x=0;x<=6;x++){const px=margin.l+x/6*pw;ctx.beginPath();ctx.moveTo(px,margin.t);ctx.lineTo(px,margin.t+ph);ctx.stroke();ctx.textAlign="center";ctx.fillText((duration*x/6).toFixed(1),px,h-9);}
  for(let y=0;y<=4;y++){const value=yMax-y/4*(yMax-yMin);const py=margin.t+y/4*ph;ctx.beginPath();ctx.moveTo(margin.l,py);ctx.lineTo(margin.l+pw,py);ctx.stroke();ctx.textAlign="right";ctx.fillText(value.toFixed(options.decimals??0),margin.l-7,py+3);}
  const xFor=(i,len)=>margin.l+i/(len-1)*pw;const yFor=v=>margin.t+(yMax-v)/(yMax-yMin)*ph;
  (options.guides||[]).forEach(g=>{ctx.strokeStyle=g.color;ctx.setLineDash(g.dash||[5,5]);ctx.beginPath();ctx.moveTo(margin.l,yFor(g.value));ctx.lineTo(margin.l+pw,yFor(g.value));ctx.stroke();});ctx.setLineDash([]);
  for(const s of series){ctx.strokeStyle=s.color;ctx.lineWidth=s.width||2;ctx.globalAlpha=s.alpha??1;ctx.beginPath();const stride=Math.max(1,Math.floor(s.values.length/500));for(let i=0;i<s.values.length;i+=stride){const x=xFor(i,s.values.length),y=yFor(s.values[i]);if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);}ctx.stroke();ctx.globalAlpha=1;}
  if(options.index!=null&&series[0]){const i=clamp(options.index,0,series[0].values.length-1);const x=xFor(i,series[0].values.length);ctx.strokeStyle="#f4b860";ctx.lineWidth=1.5;ctx.beginPath();ctx.moveTo(x,margin.t);ctx.lineTo(x,margin.t+ph);ctx.stroke();ctx.fillStyle="#f4b860";ctx.beginPath();ctx.arc(x,yFor(series[0].values[i]),3.5,0,Math.PI*2);ctx.fill();}
  ctx.fillStyle="#8b9cb3";ctx.font="10px Segoe UI";ctx.textAlign="center";ctx.fillText("time (s)",margin.l+pw/2,h-1);
}

let refreshPageText = () => {};

function initLab() {
  let config = normalizedConfig(storageGet("bpc-pid-config", DEFAULT_CONFIG));
  let result = simulate(config);
  let index = 0, playing = false, speed = 1, lastFrame = performance.now(), recording = null;
  const scene = $("#scene-canvas"), angleChart=$("#angle-chart"), commandChart=$("#command-chart");
  const fieldIds = ["input-kp","input-ki","input-kd","input-target-angle","input-filter-tau","input-integral-limit","toggle-anti-windup","input-initial-angle","input-duration","input-disturbance","input-disturbance-start","input-inertia","input-damping","input-noise","input-seed","toggle-lock-limits","input-tvc-limit","input-tvc-rate","input-torque-limit","input-torque-rate","input-actuator-lag"];

  function writeFields(c) {
    $("#input-kp").value=c.gains.kp; $("#range-kp").value=c.gains.kp; $("#input-ki").value=c.gains.ki; $("#range-ki").value=c.gains.ki; $("#input-kd").value=c.gains.kd; $("#range-kd").value=c.gains.kd;
    $("#input-target-angle").value=c.targetAngleDeg; $("#input-filter-tau").value=c.derivativeFilterTau; $("#input-integral-limit").value=c.integralLimit; $("#toggle-anti-windup").checked=c.antiWindup;
    $("#input-initial-angle").value=c.initialAngleDeg; $("#input-duration").value=c.duration; $("#input-disturbance").value=c.disturbanceTorque; $("#input-disturbance-start").value=c.disturbanceStart; $("#input-inertia").value=c.inertia; $("#input-damping").value=c.passiveDamping; $("#input-noise").value=c.gyroNoiseDegS; $("#input-seed").value=c.randomSeed;
    $("#toggle-lock-limits").checked=c.lockLimits; $("#input-tvc-limit").value=c.tvcLimitDeg; $("#input-tvc-rate").value=c.tvcRateDegS; $("#input-torque-limit").value=c.torqueLimit; $("#input-torque-rate").value=c.torqueRateNmS; $("#input-actuator-lag").value=c.actuatorLagTau;
    toggleLimitFields(c.lockLimits); syncSummary(c); markDirty(false);
  }
  function readFields() {
    return normalizedConfig({
      ...config,
      mode: config.mode,
      gains:{kp:Number($("#input-kp").value),ki:Number($("#input-ki").value),kd:Number($("#input-kd").value)},
      targetAngleDeg:Number($("#input-target-angle").value), derivativeFilterTau:Number($("#input-filter-tau").value), integralLimit:Number($("#input-integral-limit").value), antiWindup:$("#toggle-anti-windup").checked,
      initialAngleDeg:Number($("#input-initial-angle").value), duration:Number($("#input-duration").value), disturbanceTorque:Number($("#input-disturbance").value), disturbanceStart:Number($("#input-disturbance-start").value), inertia:Number($("#input-inertia").value), passiveDamping:Number($("#input-damping").value), gyroNoiseDegS:Number($("#input-noise").value), randomSeed:Number($("#input-seed").value),
      lockLimits:$("#toggle-lock-limits").checked, tvcLimitDeg:Number($("#input-tvc-limit").value), tvcRateDegS:Number($("#input-tvc-rate").value), torqueLimit:Number($("#input-torque-limit").value), torqueRateNmS:Number($("#input-torque-rate").value), actuatorLagTau:Number($("#input-actuator-lag").value)
    });
  }
  function markDirty(dirty=true){const badge=$("#dirty-badge");badge.classList.toggle("is-dirty",dirty);badge.dataset.i18n=dirty?"unsaved":"saved";badge.textContent=t(dirty?"unsaved":"saved");}
  function toggleLimitFields(locked){["#input-tvc-limit","#input-tvc-rate","#input-torque-limit","#input-torque-rate"].forEach(sel=>$(sel).disabled=locked);if(locked){$("#input-tvc-limit").value=15;$("#input-tvc-rate").value=60;$("#input-torque-limit").value=10;$("#input-torque-rate").value=20;}}
  function syncSummary(c){$("#summary-tvc").textContent=`±${c.tvcLimitDeg}°`;$("#summary-tvc-rate").textContent=`${c.tvcRateDegS}°/s`;$("#summary-roll").textContent=`±${c.torqueLimit} N·m`;$("#summary-roll-rate").textContent=`${c.torqueRateNmS} N·m/s`;$("#canvas-tvc-limit").textContent=c.tvcLimitDeg;$("#canvas-roll-limit").textContent=c.torqueLimit;$("#command-limit-label").textContent=`±${c.torqueLimit} N·m`;}
  function modeText(){const m=config.mode;let copyKey="custom_summary";if(m==="P")copyKey="p_summary";else if(m==="PI")copyKey="pi_summary";else if(m==="PID")copyKey="pid_summary";$("#config-mode-icon").textContent=m;$("#config-mode-title").textContent=m==="P"?"P · Proportional":m==="PI"?"PI · Proportional + Integral":m==="PID"?"PID · Proportional + Integral + Derivative":`${m} · Custom`;$("#config-mode-copy").dataset.i18n=copyKey;$("#config-mode-copy").textContent=t(copyKey);}
  function selectMode(mode, autoplay=false){const preset=PRESETS[mode];if(!preset)return;config=normalizedConfig({...config,...preset,gains:{...preset.gains},mode});writeFields(config);applyConfig(autoplay);}
  function applyConfig(autoplay=true){config=normalizedConfig(readFields());config.mode=config.gains.kd>0?"PID":config.gains.ki>0?"PI":"P";result=simulate(config);storageSet("bpc-pid-config",config);index=0;playing=autoplay;lastFrame=performance.now();$("#timeline").max=result.time.length-1;$("#time-total").textContent=`${config.duration.toFixed(2)} s`;syncSummary(config);modeText();markDirty(false);updateAll();toast(t("applied"));}
  function applyPreset(name){const p=PRESETS[name];if(!p)return;config=normalizedConfig({...config,...p,gains:{...p.gains},mode:p.mode,disturbanceTorque:p.disturbanceTorque??config.disturbanceTorque,gyroNoiseDegS:p.gyroNoiseDegS??0,derivativeFilterTau:p.derivativeFilterTau??config.derivativeFilterTau,antiWindup:p.antiWindup});writeFields(config);applyConfig(true);}
  function updateAll(){const i=clamp(index,0,result.time.length-1);drawScene(scene,result,i,config.mode);drawLineChart(angleChart,[{values:result.angleDeg,color:"#3d8bfd",width:2.7}],{duration:config.duration,yMin:-14,yMax:14,guides:[{value:config.targetAngleDeg,color:"rgba(139,156,179,.75)",dash:[6,5]}],index:i});drawLineChart(commandChart,[{values:result.command,color:"#3dd68c",width:2.7}],{duration:config.duration,yMin:-config.torqueLimit*1.1,yMax:config.torqueLimit*1.1,guides:[{value:-config.torqueLimit,color:"rgba(240,113,120,.62)",dash:[4,5]},{value:config.torqueLimit,color:"rgba(240,113,120,.62)",dash:[4,5]},{value:0,color:"rgba(139,156,179,.5)",dash:[6,5]}],index:i});
    $("#telemetry-angle").textContent=`${signed(result.angleDeg[i])}°`;$("#telemetry-rate").textContent=`${signed(result.rateDeg[i])}°/s`;$("#telemetry-command").textContent=`${signed(result.command[i])} N·m`;$("#telemetry-pid").textContent=`${signed(result.pTerm[i],1)} / ${signed(result.iTerm[i],1)} / ${signed(result.dTerm[i],1)}`;
    $("#canvas-controller").textContent=config.mode;$("#run-label b").textContent=config.mode;$("#angle-chart-label").textContent=config.mode;$("#metric-final").textContent=`${result.metrics.finalError.toFixed(3)}°`;$("#metric-overshoot").textContent=`${result.metrics.overshoot.toFixed(3)}°`;$("#metric-settle").textContent=result.metrics.settlingTime==null?t("not_settled"):`${result.metrics.settlingTime.toFixed(2)} s`;$("#metric-saturation").textContent=`${result.metrics.saturationPercent.toFixed(1)}%`;$("#metric-score").textContent=result.metrics.score;
    $("#time-current").textContent=`${result.time[i].toFixed(2)} s`;$("#timeline").value=i;const sat=Boolean(result.saturated[i]);$("#status-text").textContent=t(sat?"saturated":"normal");$("#status-text").className=sat?"status-saturated":"status-normal";$("#btn-play span:last-child").textContent=t(playing?"pause":"play");$("#btn-play .play-symbol").textContent=playing?"Ⅱ":"▶";
    $$(".mode-button").forEach(btn=>btn.classList.toggle("is-active",btn.dataset.mode===config.mode));
  }
  function togglePlay(){if(index>=result.time.length-1)index=0;playing=!playing;lastFrame=performance.now();updateAll();}
  function restart(play=true){index=0;playing=play;lastFrame=performance.now();updateAll();}
  function step(delta){playing=false;index=clamp(index+delta,0,result.time.length-1);updateAll();}
  function frame(now){if(playing){const elapsed=Math.max(0,(now-lastFrame)/1000);lastFrame=now;index=Math.min(result.time.length-1,index+Math.max(1,Math.round(elapsed*speed/config.dt)));if(index>=result.time.length-1){playing=false;if(recording)stopRecording();}updateAll();}else lastFrame=now;requestAnimationFrame(frame);}
  function exportConfig(){const blob=new Blob([JSON.stringify(config,null,2)],{type:"application/json"});downloadBlob(blob,"balloon-popping-pid-demo-config.json");toast(t("config_exported"));}
  async function importConfig(file){try{const parsed=JSON.parse(await file.text());config=normalizedConfig(parsed);writeFields(config);applyConfig(false);toast(t("config_imported"));}catch{toast(t("invalid_config"),true);}}
  function screenshot(){scene.toBlob(blob=>{if(blob)downloadBlob(blob,`bpc-${config.mode.toLowerCase()}-demo.png`);toast(t("screenshot_saved"));},"image/png");}
  function record(){if(recording)return;if(!scene.captureStream||!window.MediaRecorder){toast(t("record_unsupported"),true);return;}const stream=scene.captureStream(30);const types=["video/webm;codecs=vp9","video/webm;codecs=vp8","video/webm"];const mime=types.find(x=>MediaRecorder.isTypeSupported(x))||"";const rec=new MediaRecorder(stream,mime?{mimeType:mime,videoBitsPerSecond:5000000}:{videoBitsPerSecond:5000000});const chunks=[];rec.ondataavailable=e=>{if(e.data.size)chunks.push(e.data);};rec.onstop=()=>{downloadBlob(new Blob(chunks,{type:rec.mimeType||"video/webm"}),`bpc-${config.mode.toLowerCase()}-roll-demo.webm`);stream.getTracks().forEach(x=>x.stop());recording=null;$("#btn-record").classList.remove("is-recording");toast(t("record_done"));};recording=rec;$("#btn-record").classList.add("is-recording");toast(t("recording"));rec.start(250);restart(true);}
  function stopRecording(){if(recording&&recording.state!=="inactive")recording.stop();}

  $$(".mode-button").forEach(btn=>btn.addEventListener("click",()=>selectMode(btn.dataset.mode,true)));
  $("#btn-play").addEventListener("click",togglePlay);$("#btn-restart").addEventListener("click",()=>restart(true));$("#btn-step-back").addEventListener("click",()=>step(-10));$("#btn-step-forward").addEventListener("click",()=>step(10));$("#timeline").addEventListener("input",e=>{playing=false;index=Number(e.target.value);updateAll();});$("#playback-speed").addEventListener("change",e=>speed=Number(e.target.value));$("#btn-apply").addEventListener("click",()=>applyConfig(true));$("#btn-reset-config").addEventListener("click",()=>{config=normalizedConfig(DEFAULT_CONFIG);writeFields(config);applyConfig(false);});$("#btn-export-config").addEventListener("click",exportConfig);$("#btn-import-config").addEventListener("click",()=>$("#config-file").click());$("#config-file").addEventListener("change",e=>{const file=e.target.files?.[0];if(file)importConfig(file);e.target.value="";});$("#btn-screenshot").addEventListener("click",screenshot);$("#btn-record").addEventListener("click",record);
  $$(".config-tab").forEach(btn=>btn.addEventListener("click",()=>{$$(".config-tab").forEach(x=>x.classList.toggle("is-active",x===btn));$$(".config-pane").forEach(x=>x.classList.toggle("is-active",x.dataset.configPane===btn.dataset.configTab));}));
  [["#range-kp","#input-kp"],["#range-ki","#input-ki"],["#range-kd","#input-kd"]].forEach(([range,num])=>{$(range).addEventListener("input",()=>{$(num).value=$(range).value;markDirty();});$(num).addEventListener("input",()=>{$(range).value=$(num).value;markDirty();});});
  fieldIds.forEach(id=>$("#"+id)?.addEventListener("change",()=>markDirty()));
  $("#toggle-lock-limits").addEventListener("change",e=>{toggleLimitFields(e.target.checked);markDirty();if(e.target.checked){toast(t("limits_locked"));syncSummary(readFields());}});
  $$(".scenario-button").forEach(btn=>btn.addEventListener("click",()=>{$$(".scenario-button").forEach(x=>x.classList.toggle("is-active",x===btn));const map={calm:{disturbanceTorque:0,gyroNoiseDegS:0},wind:{disturbanceTorque:2,gyroNoiseDegS:0},strong:{disturbanceTorque:4,gyroNoiseDegS:0},noise:{disturbanceTorque:2,gyroNoiseDegS:.12}};const p=map[btn.dataset.scenario];$("#input-disturbance").value=p.disturbanceTorque;$("#input-noise").value=p.gyroNoiseDegS;markDirty();}));
  $$(".preset-card").forEach(btn=>btn.addEventListener("click",()=>applyPreset(btn.dataset.demoPreset)));
  document.addEventListener("keydown",e=>{if(["INPUT","SELECT"].includes(document.activeElement?.tagName))return;if(e.code==="Space"){e.preventDefault();togglePlay();}else if(e.key.toLowerCase()==="r")restart(true);else if(e.key==="ArrowLeft")step(-10);else if(e.key==="ArrowRight")step(10);else if(e.key==="1")selectMode("P",true);else if(e.key==="2")selectMode("PI",true);else if(e.key==="3")selectMode("PID",true);else if(e.key.toLowerCase()==="f")toggleFullscreen();});
  refreshPageText=()=>{modeText();updateAll();};
  writeFields(config);$("#timeline").max=result.time.length-1;$("#time-total").textContent=`${config.duration.toFixed(2)} s`;modeText();updateAll();requestAnimationFrame(frame);
}

function initCompare() {
  const base=normalizedConfig(storageGet("bpc-pid-config",DEFAULT_CONFIG));
  const pi=simulate({...base,mode:"PI",gains:{kp:25,ki:8,kd:0},gyroNoiseDegS:0});
  const pid=simulate({...base,mode:"PID",gains:{kp:25,ki:8,kd:6},gyroNoiseDegS:0});
  let index=0,playing=false,speed=1,lastFrame=performance.now();
  const piCanvas=$("#pi-canvas"),pidCanvas=$("#pid-canvas"),chart=$("#compare-angle-chart");
  function update(){const i=clamp(index,0,pi.time.length-1);drawScene(piCanvas,pi,i,"PI",true);drawScene(pidCanvas,pid,i,"PID",true);drawLineChart(chart,[{values:pi.angleDeg,color:"#a66cff",width:2.4},{values:pid.angleDeg,color:"#3dd68c",width:2.4}],{duration:base.duration,yMin:-14,yMax:14,guides:[{value:base.targetAngleDeg,color:"rgba(139,156,179,.75)",dash:[6,5]}],index:i});$("#pi-live-angle").textContent=`${signed(pi.angleDeg[i])}°`;$("#pid-live-angle").textContent=`${signed(pid.angleDeg[i])}°`;for(const [prefix,r] of [["pi",pi],["pid",pid]]){$(`#${prefix}-final`).textContent=`${r.metrics.finalError.toFixed(3)}°`;$(`#${prefix}-over`).textContent=`${r.metrics.overshoot.toFixed(3)}°`;$(`#${prefix}-settle`).textContent=r.metrics.settlingTime==null?t("not_settled"):`${r.metrics.settlingTime.toFixed(2)} s`;$(`#${prefix}-sat`).textContent=`${r.metrics.saturationPercent.toFixed(1)}%`;}$ ("#compare-time-current" in window);$("#compare-time-current").textContent=`${pi.time[i].toFixed(2)} s`;$("#compare-time-total").textContent=`${base.duration.toFixed(2)} s`;$("#compare-timeline").value=i;$("#compare-play span:last-child").textContent=t(playing?"pause":"play");$("#compare-play span:first-child").textContent=playing?"Ⅱ":"▶";}
  function toggle(){if(index>=pi.time.length-1)index=0;playing=!playing;lastFrame=performance.now();update();}function restart(){index=0;playing=true;lastFrame=performance.now();update();}function step(d){playing=false;index=clamp(index+d,0,pi.time.length-1);update();}function frame(now){if(playing){const elapsed=Math.max(0,(now-lastFrame)/1000);lastFrame=now;index=Math.min(pi.time.length-1,index+Math.max(1,Math.round(elapsed*speed/base.dt)));if(index>=pi.time.length-1)playing=false;update();}else lastFrame=now;requestAnimationFrame(frame);}
  $("#compare-timeline").max=pi.time.length-1;$("#compare-play").addEventListener("click",toggle);$("#compare-restart").addEventListener("click",restart);$("#compare-speed").addEventListener("change",e=>speed=Number(e.target.value));$("#compare-timeline").addEventListener("input",e=>{playing=false;index=Number(e.target.value);update();});$("#compare-step-back").addEventListener("click",()=>step(-10));$("#compare-step-forward").addEventListener("click",()=>step(10));document.addEventListener("keydown",e=>{if(e.code==="Space"){e.preventDefault();toggle();}else if(e.key.toLowerCase()==="r")restart();else if(e.key==="ArrowLeft")step(-10);else if(e.key==="ArrowRight")step(10);else if(e.key.toLowerCase()==="f")toggleFullscreen();});refreshPageText=update;update();requestAnimationFrame(frame);
}

function downloadBlob(blob,name){const url=URL.createObjectURL(blob);const a=document.createElement("a");a.href=url;a.download=name;document.body.appendChild(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(url),3000);}

initCommon();
const page=document.body.dataset.page;
if(page==="lab")initLab(); else if(page==="compare")initCompare(); else refreshPageText=applyLanguage;
