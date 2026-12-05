// 印承千年 · 网页无头自检 + 渲染图 + 录制
// 用法：node tools/selfcheck.mjs [check|renders|record|frames]   （默认全部）
// 断网条件：拦截所有非 file:// 请求；以 file:// 直接打开 viewer/index.html。
import { createRequire } from "module";
const require = createRequire(import.meta.url);
const { chromium } = require("playwright");
import fs from "fs";
import path from "path";
import { fileURLToPath } from "url";

const HERE = path.dirname(fileURLToPath(import.meta.url));
const CAD = path.resolve(HERE, "..");
const URL_ = "file://" + path.join(CAD, "viewer", "index.html");
const OUT = path.join(CAD, "renders");
const SC = path.join(OUT, "selfcheck");
fs.mkdirSync(SC, { recursive: true });
const mode = process.argv[2] || "all";
const log = [];
const say = (...a) => { const s = a.join(" "); console.log(s); log.push(s); };

async function open(w, h) {
  const browser = await chromium.launch({ args: ["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist", "--autoplay-policy=no-user-gesture-required"] });
  const ctx = await browser.newContext({ viewport: { width: w, height: h }, deviceScaleFactor: 1, acceptDownloads: true });
  const page = await ctx.newPage();
  const ext = [];
  await page.route("**/*", r => { const u = r.request().url(); if (u.startsWith("file:") || u.startsWith("blob:") || u.startsWith("data:")) r.continue(); else { ext.push(u); r.abort(); } });
  const errs = [];
  page.on("pageerror", e => errs.push(String(e)));
  page.on("console", m => { if (m.type() === "error") errs.push(m.text()); });
  const t0 = Date.now();
  await page.goto(URL_);
  await page.waitForFunction(() => window.__demo && window.__demo.ready, null, { timeout: 600000 });
  say(`页面加载完成 ${((Date.now() - t0) / 1000).toFixed(1)} s（${w}×${h}）`);
  return { browser, page, errs, ext };
}

async function shot(page, file, opts = {}) {
  await page.evaluate(o => { const d = window.__demo; if (o.h) d.setH(o.h); d.cam(o.cam || "overview"); d.explode(o.explode || 0); d.section(!!o.section);
    d.labels(o.labels !== false); d.ao(o.ao !== false); d.ui(o.ui !== false); if (o.key) d.show(o.key, o.u || 0); if (o.camPos) { } d.frameNow(); d.frameNow(); }, opts);
  if (opts.custom) await page.evaluate(c => window.__setCam && window.__setCam(c), opts.custom);
  await page.evaluate(() => window.__demo.frameNow());
  await page.screenshot({ path: file });
}

async function check() {
  const { browser, page, errs, ext } = await open(1600, 900);
  const worst = await page.evaluate(() => window.__demo.checkMatrices());
  say(`JS 变换与 kinematics.py 关键帧矩阵最大偏差：${worst.toExponential(2)}`);
  const data = JSON.parse(fs.readFileSync(path.join(CAD, "viewer", "data", "states.json"), "utf8"));
  // 纸张与钳口一致性（夹持状态：钳口接触点 P 必须落在纸剖面上）
  for (const h of ["4", "6", "12"]) {
    const run = data.runs[h];
    for (const k of ["S2", "S3", "S4p", "S4", "S5"]) {
      const s = run.keyframes[k];
      let best = 1e9;
      for (let i = 0; i < s.paper.length - 1; i++) {
        const [ax, az] = s.paper[i], [bx, bz] = s.paper[i + 1];
        const vx = bx - ax, vz = bz - az, t = Math.max(0, Math.min(1, ((s.Px - ax) * vx + (s.Pz - az) * vz) / (vx * vx + vz * vz)));
        best = Math.min(best, Math.hypot(ax + t * vx - s.Px, az + t * vz - s.Pz));
      }
      const end = s.paper[s.paper.length - 1];
      say(`  h=${h} ${k}: 钳口接触点 P=(${s.Px.toFixed(2)}, ${s.Pz.toFixed(2)}) 到纸剖面距离 ${best.toFixed(3)} mm；纸端 (${end[0].toFixed(2)}, ${end[1].toFixed(2)})  ${best < 0.05 ? "✔" : "✘"}`);
    }
    const s4 = run.keyframes.S4.paper, zs = s4.map(p => p[1]);
    say(`  h=${h} S4 纸平贴：Z ∈ [${Math.min(...zs).toFixed(3)}, ${Math.max(...zs).toFixed(3)}]，X ${s4[0][0].toFixed(2)}–${s4[s4.length - 1][0].toFixed(2)}`);
  }
  // 字幕同步：每个状态与过渡段中点，读取页面当前字幕键
  const keys = await page.evaluate(() => { const d = window.__demo, out = [];
    for (const k of d.ORDER) { d.show(k); out.push([k, d.state().key, d.state().sub.slice(0, 18)]); }
    for (const sg of ["S0-S2","S2-S3","S3-S4p","S4p-S4","S4-S5","S5-S6","S6-S7","S7-S8"]) { d.show(sg, 0.5); out.push([sg, d.state().key, d.state().sub.slice(0, 18)]); }
    return out; });
  for (const [want, got, sub] of keys) say(`  字幕 ${want.padEnd(7)} → ${got.padEnd(7)} ${want === got ? "✔" : "✘"} 「${sub}…」`);
  // 每个状态截图（h=6 总览 + 侧视）
  for (const k of ["S0", "S2", "S3", "S4p", "S4", "S5", "S6", "S7", "S8"]) {
    await shot(page, path.join(SC, `state_${k}_overview.png`), { key: k, cam: "overview", h: "6" });
    await shot(page, path.join(SC, `state_${k}_side.png`), { key: k, cam: "side", h: "6", labels: false });
  }
  for (const h of ["4", "12"]) await shot(page, path.join(SC, `state_S3_side_h${h}.png`), { key: "S3", cam: "side", h, labels: false });
  await shot(page, path.join(SC, `state_S3_unit_h6.png`), { key: "S3", cam: "unit", h: "6" });
  await shot(page, path.join(SC, `transition_S7-S8_mid.png`), { key: "S7-S8", u: 0.35, cam: "overview", h: "6" });
  say(`外部网络请求：${ext.length}；脚本错误：${errs.length}`); errs.slice(0, 5).forEach(e => say("   ", e));
  await browser.close();
}

async function renders() {
  const { browser, page, errs } = await open(1920, 1080);
  await page.evaluate(() => { window.__setCam = c => { const d = window.__demo; d.cam("overview");
    const cam = window.__cam, ctl = window.__ctl; cam.position.set(...c.pos); ctl.target.set(...c.tgt); cam.fov = c.fov; cam.updateProjectionMatrix(); ctl.update(); }; });
  const R = (f) => path.join(OUT, f);
  const U = { ui: false, labels: false };
  await shot(page, R("01_overview_3-4_S3.png"), { ...U, key: "S3", custom: { pos: [610, -300, 520], tgt: [195, 228, 50], fov: 30 } });
  await shot(page, R("01b_overview_3-4_S3_labels.png"), { ...U, labels: true, key: "S3", custom: { pos: [610, -300, 520], tgt: [195, 228, 50], fov: 30 } });
  await shot(page, R("02_pull_unit_closeup_S3.png"), { ...U, key: "S3", cam: "unit" });
  await shot(page, R("03_limiter_section_S3.png"), { ...U, key: "S3", section: true });
  await shot(page, R("04_exploded.png"), { ...U, key: "S4", explode: 1, custom: { pos: [760, -420, 700], tgt: [200, 225, 110], fov: 34 } });
  for (const k of ["S0", "S3", "S4", "S7"])
    await shot(page, R(`05_side_${k}.png`), { ...U, key: k, cam: "side" });
  await page.evaluate(() => window.__demo.ui(true));
  say(`渲染完成；脚本错误 ${errs.length}`);
  await browser.close();
}

async function record() {
  const { browser, page, errs } = await open(1280, 720);
  await page.evaluate(() => { const d = window.__demo; d.cam("overview"); d.ao(false); d.labels(true); });
  const total = await page.evaluate(() => window.__demo.total);
  const dl = page.waitForEvent("download", { timeout: (total + 240) * 1000 });
  await page.evaluate(() => window.__demo.startRecording());
  const d = await dl;
  const f = path.join(OUT, "demo_S0-S8_h6_inpage.webm");
  await d.saveAs(f);
  say(`页内 MediaRecorder 录制完成：${f}（时间轴 ${total.toFixed(1)} s）；脚本错误 ${errs.length}`);
  await browser.close();
}

// 逐帧确定性渲染（每帧固定步长），再用 ffmpeg 编码为 webm —— 无 GPU 时也能得到流畅视频
async function frames() {
  const dir = path.join(SC, "frames"); fs.rmSync(dir, { recursive: true, force: true }); fs.mkdirSync(dir, { recursive: true });
  const fps = 15, W = 4;          // 4 个浏览器实例并行（软件渲染单线程），各渲染 i ≡ w (mod 4) 的帧
  let n = 0;
  await Promise.all([...Array(W).keys()].map(async w => {
    const { browser, page } = await open(1280, 720);
    const total = await page.evaluate(() => { const d = window.__demo; d.ui(false); d.cam("overview"); d.labels(false); d.ao(true); return d.total; });
    n = Math.ceil(total * fps);
    for (let i = w; i < n; i += W) {
      await page.evaluate(t => { window.__demo.seekTo(t); window.__demo.frameNow(); }, i / fps);
      await page.screenshot({ path: path.join(dir, `f${String(i).padStart(5, "0")}.png`) });
      if (w === 0 && i % 60 === 0) console.log(`frame ${i}/${n}`);
    }
    await browser.close();
  }));
  say(`逐帧渲染 ${n} 帧 @${fps} fps（${W} 个浏览器并行）`);
  const out = path.join(OUT, "demo_S0-S8_h6.webm");
  const { execFileSync } = await import("child_process");
  execFileSync("ffmpeg", ["-y", "-loglevel", "error", "-framerate", String(fps), "-i", path.join(dir, "f%05d.png"),
    "-c:v", "libvpx-vp9", "-b:v", "2500k", "-pix_fmt", "yuv420p", "-row-mt", "1", out]);
  say(`ffmpeg 编码完成：${out}`);
}

if (mode === "all" || mode === "check") await check();
if (mode === "all" || mode === "renders") await renders();
if (mode === "all" || mode === "record") await record();
if (mode === "frames") await frames();
fs.writeFileSync(path.join(SC, `selfcheck_${mode}.log`), log.join("\n") + "\n");
