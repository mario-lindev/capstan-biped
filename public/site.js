const $ = (s, root = document) => root.querySelector(s), $$ = (s, root = document) => [...root.querySelectorAll(s)];
const calm = matchMedia("(prefers-reduced-motion: reduce)").matches, narrow = innerWidth <= 900;
const svg = (name, attrs, parent) => {
  const el = document.createElementNS("http://www.w3.org/2000/svg", name);
  for (const k in attrs) el.setAttribute(k, attrs[k]);
  parent?.append(el);
  return el;
};
const source = (video, name) => { if (!video.src) video.src = `/media/${name}${narrow ? "-small" : ""}.mp4`; };
gsap.registerPlugin(ScrollTrigger, SplitText);

/* Navigation: hides on the way down, returns on the way up */
const nav = $(".nav");
let lastY = 0;
addEventListener("scroll", () => {
  const y = scrollY;
  nav.classList.toggle("solid", y > innerHeight * .7);
  if (Math.abs(y - lastY) > 6) { nav.classList.toggle("away", y > lastY && y > 300); lastY = y; }
}, { passive: true });

/* Hero: the headline rises once while the robot walks in, then the film rests on its last frame */
const hero = $("#hero-video");
const walk = () => { source(hero, "fast_walk"); hero.currentTime = 0; hero.play().catch(() => {}); };
$("#replay").addEventListener("click", walk);
if (!calm) {
  walk();
  document.fonts.ready.then(() => {
    const split = SplitText.create(".hero h1", { type: "lines", mask: "lines" });
    gsap.timeline({ defaults: { ease: "expo.out" }, onComplete: () => split.revert() })
      .from(split.lines, { yPercent: 105, duration: 1.1, stagger: .07 })
      .from(".hero p, .hero .actions", { y: 18, opacity: 0, duration: .8, stagger: .08 }, .35);
  });
}

/* Joint: scrolling pulls the actuator apart. Frames come from Blender with a transparent ground. */
(() => {
  const canvas = $("#explode"), ctx = canvas.getContext("2d"), count = 37;
  const folder = narrow ? "explode-small" : "explode", frames = [];
  let wanted = 0, drawn = -1;
  if (narrow) { canvas.width = 800; canvas.height = 600; }
  const draw = () => {
    let i = wanted;                                  // nearest frame that has arrived
    while (i > 0 && !frames[i]?.ready) i--;
    if (i === drawn || !frames[i]?.ready) return;
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.drawImage(frames[i], 0, 0, canvas.width, canvas.height);
    drawn = i;
  };
  const load = i => {
    if (frames[i]) return;
    const img = frames[i] = new Image();
    img.onload = () => { img.ready = true; if (i <= wanted) { drawn = -1; draw(); } };
    img.src = `/media/${folder}/${String(i).padStart(2, "0")}.webp`;
  };
  if (calm) { wanted = count - 1; new IntersectionObserver((e, o) => { if (e[0].isIntersecting) { load(wanted); o.disconnect(); } }, { rootMargin: "800px" }).observe(canvas); return; }
  document.documentElement.classList.add("moving");
  new IntersectionObserver((e, o) => {
    if (!e[0].isIntersecting) return;
    o.disconnect();
    for (let i = 0; i < count; i += 6) load(i);      // a coarse set first, then the rest
    for (let i = 0; i < count; i++) load(i);
  }, { rootMargin: "1200px" }).observe($(".joint"));
  const state = { f: 0 }, steps = $$(".steps li");
  const tl = gsap.timeline({ scrollTrigger: { trigger: ".joint", start: "top top", end: "bottom bottom", scrub: .5 } });
  tl.to(state, { f: count - 1, duration: 3, ease: "none", onUpdate: () => { wanted = Math.round(state.f); draw(); } }, 0);
  steps.forEach((li, i) => {
    tl.fromTo(li, { autoAlpha: i ? 0 : 1, y: i ? 26 : 0 }, { autoAlpha: 1, y: 0, duration: .18, ease: "power2.out" }, i * .95);
    if (i < steps.length - 1) tl.to(li, { autoAlpha: 0, y: -26, duration: .16, ease: "power2.in" }, (i + 1) * .95 - .16);
  });
  tl.to({}, { duration: .5 });
})();

/* Plots share one drawing routine */
const path = (xs, ys) => "M" + xs.map((x, i) => `${x.toFixed(1)} ${ys[i].toFixed(1)}`).join("L");
function frame(plot, w, h, top, marks) {
  plot.replaceChildren();
  $$("span", plot.parentElement).forEach(t => t.remove());
  const y = v => h - v / top * h;
  for (const m of marks) {
    svg("line", { class: "axis", x1: 0, x2: w, y1: y(m), y2: y(m) }, plot);
    const tag = document.createElement("span");          // HTML text keeps its shape when the plot stretches
    tag.textContent = m === marks.at(-1) ? `${m} N` : m;
    tag.style.top = `${y(m) / h * 100}%`;
    plot.before(tag);
  }
  return y;
}

/* Hop: the film and the tension trace share one clock */
fetch("/media/hop.json").then(r => r.json()).then(data => {
  const plot = $("#hop-plot"), video = $("#hop-video"), now = $("#hop-now"), button = $("#hop-toggle"), W = 640, H = 400;
  const y = frame(plot, W, H, 340, [0, 100, 200, 300]), x = t => t / data.seconds * W;
  const xs = data.rows.map(r => x(r[0]));
  const clip = svg("clipPath", { id: "hop-clip" }, plot), window_ = svg("rect", { x: 0, y: -10, width: W, height: H + 20 }, clip);
  for (const [k, c] of [[2, "curve"], [1, "curve b"]]) {
    svg("path", { class: c, d: path(xs, data.rows.map(r => y(r[k]))), opacity: .28 }, plot);
    svg("path", { class: c, d: path(xs, data.rows.map(r => y(r[k]))), "clip-path": "url(#hop-clip)" }, plot);
  }
  const head = svg("line", { class: "head-line", y1: 0, y2: H }, plot);
  const tick = () => {
    const t = Math.min(data.seconds, video.currentTime * data.video_rate), row = data.rows[Math.min(data.rows.length - 1, Math.floor(t / .01))];
    head.setAttribute("transform", `translate(${x(t)} 0)`);
    window_.setAttribute("width", x(t));
    now.textContent = Math.round(row[1]);
  };
  let stopped = calm;
  const label = () => { button.textContent = stopped ? "Play" : "Pause"; };
  button.addEventListener("click", () => { stopped = !stopped; source(video, "hop"); stopped ? video.pause() : video.play(); label(); });
  label();
  if (calm) { now.textContent = "10"; window_.setAttribute("width", W); }
  new IntersectionObserver(([e]) => {
    if (e.isIntersecting) { source(video, "hop"); if (!stopped) { video.play().catch(() => {}); gsap.ticker.add(tick); } else gsap.ticker.add(tick); }
    else { video.pause(); gsap.ticker.remove(tick); }
  }, { threshold: .25 }).observe(video);
});

/* Electronics: the lid lifts, then the boards get names and pulses run along the real CAN wires.
   bay.json holds where each part lands in the last frame, projected through the render camera. */
fetch("/media/bay.json").then(r => r.json()).then(({ can, parts }) => {
  const bay = $("#bay"), video = $("#bay-video"), art = $("svg", bay), list = $(".callouts", bay);
  const marks = [["can", "CAN board, two channels", 84], ["pi", "Raspberry Pi 5", 178], innerWidth > 900 && innerWidth <= 1180 ? ["knee", "Six ODrive S1 controllers", 84, "low"] : ["ankle", narrow ? "Six ODrive S1" : "Six ODrive S1 controllers", 130], ["motor_leads", "Motor leads", 60, "low"], ["imu", "IMU", 64, "low"], ["converter", "5 V supply", 92]];
  const items = marks.filter(m => !narrow || !["pi", "converter"].includes(m[0])).map(([key, text, rise, low]) => {
    const li = document.createElement("li");
    li.innerHTML = "<u></u><i></i><b></b>"; li.lastChild.textContent = text;
    li.style.setProperty("--rise", `${narrow ? rise * .55 : rise}px`); if (low) li.className = low;
    list.append(li);
    return [li, parts[key]];
  });
  const place = () => {                                // same arithmetic as object-fit: cover
    const { clientWidth: w, clientHeight: h } = bay, k = Math.max(w / 1920, h / 1080), { left } = bay.getBoundingClientRect();
    for (const [li, [x, y]] of items) {
      const at = (x - 960) * k + w / 2, half = li.lastChild.offsetWidth / 2 + 10;
      li.style.transform = `translate(${at}px, ${(y - 540) * k + h / 2}px)`;
      li.style.setProperty("--nudge", `${gsap.utils.clamp(half - left, innerWidth - half - left, at) - at}px`);       // keep labels on screen
    }
  };
  place(); addEventListener("resize", place);
  const legs = [can.slice(0, 3).flat(), can.slice(3).flat()].map((wires, k) => wires.map(points => {
    const d = "M" + points.map(p => p.join(" ")).join("L"), c = k ? " b" : "";
    const run = svg("path", { d, class: "run" + c }, art), pulse = svg("path", { d, class: "pulse" + c }, art), n = run.getTotalLength();
    run.setAttribute("stroke-dasharray", n); pulse.setAttribute("stroke-dasharray", `26 ${n + 60}`); pulse.setAttribute("stroke-dashoffset", 26);
    return { run, pulse, n };
  }));
  const beat = gsap.timeline({ repeat: -1, paused: true, repeatDelay: .5 });
  legs.forEach((wires, k) => wires.reduce((t, { pulse, n }) => {
    beat.set(pulse, { opacity: 1 }, t).fromTo(pulse, { attr: { "stroke-dashoffset": 26 } }, { attr: { "stroke-dashoffset": -n }, duration: n / 620, ease: "none" }, t).set(pulse, { opacity: 0 }, t + n / 620);
    return t + n / 620 + .05;
  }, k * .35));
  const all = [...art.children], reveal = gsap.timeline({ paused: true, onComplete: () => beat.play(0) });
  legs.forEach((wires, k) => wires.forEach(({ run, n }, i) => reveal.set(run, { opacity: 1 }, k * .12 + i * .3 + .001).fromTo(run, { attr: { "stroke-dashoffset": n } }, { attr: { "stroke-dashoffset": 0 }, duration: .45, ease: "power2.inOut" }, k * .12 + i * .3)));
  items.forEach(([li], i) => reveal.set(li, { visibility: "visible" }, .2 + i * .09)
    .from(li.children[1], { scale: .4, opacity: 0, duration: .25, ease: "power3.out" }, .2 + i * .09)
    .from(li.children[0], { scaleY: 0, duration: .35, ease: "expo.out" }, .25 + i * .09)
    .from(li.children[2], { opacity: 0, filter: "blur(4px)", duration: .3, ease: "power2.out" }, .36 + i * .09));
  const lift = () => {
    beat.pause(0); reveal.pause(0);
    gsap.set(all, { opacity: 0 }); items.forEach(([li]) => { li.style.visibility = "hidden"; });
    source(video, "bay"); video.currentTime = 0; video.play().catch(() => {});
  };
  video.addEventListener("ended", () => reveal.play(0));
  $("#bay-replay").addEventListener("click", lift);
  if (calm) { video.poster = "/media/bay-end.webp"; reveal.progress(1); beat.pause(); return; }
  new IntersectionObserver(([e], o) => { if (e.isIntersecting) { o.disconnect(); lift(); } }, { threshold: .45 }).observe(bay);
  new IntersectionObserver(([e]) => { if (reveal.progress() === 1) e.isIntersecting ? beat.play() : beat.pause(); }).observe(bay);
});

/* Simulator: real results from /api/simulate, played back on the CAD leg */
(() => {
  const form = $("#controls"), stage = $(".scene"), canvas = $("#leg"), plot = $("#plot"), verdict = $("#verdict"), toggle = $("#sim-toggle");
  const tags = $$(".tag"), W = 520, H = 260, keys = ["joint", "motor", "tight", "slack"];
  let leg, data, shown, at = 0, playing = !calm, seen = false, held = false, top = 200, parts;

  const build = () => {                                // axes once per scale, curves on every blend
    const y = frame(plot, W, H, top, [0, top / 2, top]);
    const curves = ["curve", "curve b"].map(c => svg("path", { class: c }, plot));
    const head = svg("line", { class: "head-line", y1: 0, y2: H }, plot);
    parts = { y, curves, head };
  };
  const curve = () => {
    const xs = shown.tight.map((_, i) => i / (shown.tight.length - 1) * W);
    ["tight", "slack"].forEach((k, n) => parts.curves[n].setAttribute("d", path(xs, shown[k].map(parts.y))));
  };
  const sample = (k, t) => { const f = t / 4 * (shown[k].length - 1), i = Math.floor(f), a = shown[k][i], b = shown[k][Math.min(i + 1, shown[k].length - 1)]; return a + (b - a) * (f - i); };
  const show = () => {
    if (!shown) return;
    const now = { tight: sample("tight", at), slack: sample("slack", at) };
    parts.head.setAttribute("transform", `translate(${at / 4 * W} 0)`);
    if (!leg) return;
    leg.draw(sample("joint", at), sample("motor", at), [now.tight, now.slack]);
    [now.tight, now.slack].forEach((n, k) => {
      const [x, y] = leg.tag(k), tag = tags[k], text = String(Math.round(n));
      if (tag.firstElementChild.textContent !== text) tag.firstElementChild.textContent = text;
      tag.classList.toggle("out", n < 1);
      const right = x > leg.tag(1 - k)[0];
      tag.classList.toggle("right", right);
      tag.style.transform = right ? `translate(${x + 30}px, ${y}px) translateY(-50%)` : `translate(${x - 30}px, ${y}px) translate(-100%, -50%)`;
    });
  };
  const say = text => {
    if (verdict.textContent === text) return;
    verdict.classList.add("changing");
    setTimeout(() => { verdict.textContent = text; verdict.classList.remove("changing"); }, calm ? 0 : 140);
  };
  const render = () => {
    const before = shown, blend = { u: 0 }, scale = Math.max(200, Math.ceil(data.highest_tension_n / 100) * 100);
    if (!parts || scale !== top) { top = scale; build(); }
    say({ taut: "Both sides stay tight", slack: "One side goes slack", slips: "The rope slips on the drum", overloaded: "The motor runs out of torque" }[data.state]);
    $("#r-low").textContent = `${data.lowest_tension_n} N`;
    $("#r-torque").textContent = `${data.peak_torque_nm} N·m`;
    $("#r-slip").textContent = data.mismatch_deg < 720 ? `${data.mismatch_deg}°` : `${(data.mismatch_deg / 360).toFixed(1)} turns`;
    gsap.killTweensOf(render.blend ?? {});
    if (!before || calm) { shown = data; curve(); show(); return; }
    render.blend = blend;
    const next = data, from = Object.fromEntries(keys.map(k => [k, before[k].slice()]));
    gsap.to(blend, { u: 1, duration: .42, ease: "power3.out", onUpdate: () => {       // the old run melts into the new one
      shown = Object.fromEntries(keys.map(k => [k, next[k].map((v, i) => from[k][i] + (v - from[k][i]) * blend.u)]));
      curve(); if (!playing) show();
    } });
  };
  let timer, request = 0;
  const run = async () => {
    const id = ++request;
    try {
      const res = await fetch("/api/simulate?" + new URLSearchParams(new FormData(form))), body = await res.json();
      if (id !== request) return;
      if (!res.ok) { say(body.error); return; }
      data = body; render();
    } catch { if (id === request) say("The model did not answer. Move a slider to try again."); }
  };
  const paint = input => {
    const text = `${+(+input.value).toFixed(2)} ${input.dataset.unit}`;
    $("output", input.parentElement).textContent = text;
    input.setAttribute("aria-valuetext", text);
    input.style.setProperty("--fill", `${(input.value - input.min) / (input.max - input.min) * 100}%`);
  };
  const ranges = $$("input[type=range]", form);
  ranges.forEach(paint);
  form.addEventListener("submit", e => e.preventDefault());
  form.addEventListener("input", e => { if (e.target.type === "range") paint(e.target); clearTimeout(timer); timer = setTimeout(run, 60); });
  const presets = { slip: { pretension: 60, load: 6, amplitude: .6, frequency: .8, ends: "free" }, slack: { pretension: 60, load: 12, amplitude: .6, frequency: .8, ends: "anchored" } };
  $$("[data-preset]", form).forEach(b => b.addEventListener("click", () => {
    const want = presets[b.dataset.preset], moving = ranges.filter(i => i.name in want);
    const from = Object.fromEntries(moving.map(i => [i.name, +i.value])), glide = { u: 0 };
    form.elements.ends.value = want.ends;
    clearTimeout(timer);
    gsap.to(glide, {
      u: 1, duration: calm ? 0 : .28, ease: "power3.out",
      onUpdate: () => moving.forEach(i => { i.value = from[i.name] + (want[i.name] - from[i.name]) * glide.u; paint(i); }),
      onComplete: () => { moving.forEach(i => { i.value = want[i.name]; paint(i); }); run(); },
    });
  }));
  const label = () => { toggle.textContent = playing ? "Pause" : "Play"; };
  toggle.addEventListener("click", () => { playing = !playing; label(); });
  label();
  const scrub = e => { const box = plot.getBoundingClientRect(); at = gsap.utils.clamp(0, 3.999, (e.clientX - box.left) / box.width * 4); };
  plot.addEventListener("pointerdown", e => { held = true; plot.setPointerCapture(e.pointerId); scrub(e); });
  plot.addEventListener("pointermove", e => { if (held) scrub(e); });
  for (const end of ["pointerup", "pointercancel"]) plot.addEventListener(end, () => { held = false; });
  gsap.ticker.add((_, ms) => { if (!seen || !shown) return; if (playing && !held) at = (at + ms / 1000) % 4; show(); });
  new IntersectionObserver(([e]) => { seen = e.isIntersecting; }).observe(stage);
  new IntersectionObserver(async ([e], o) => {
    if (!e.isIntersecting) return;
    o.disconnect(); run();
    try {
      const { createLeg } = await import("/leg3d.js");
      leg = await createLeg(canvas, { calm, small: narrow });
      stage.classList.add("live");
    } catch (error) { console.warn("3D view unavailable, showing the still", error); }
  }, { rootMargin: "1200px" }).observe(stage);
  if (location.hash === "#leg-debug") window.leg = () => leg;
})();

/* Plan: the weeks draw in order, once */
if (!calm) gsap.from(".weeks i", { scaleX: 0, duration: .7, ease: "expo.out", stagger: .12, scrollTrigger: { trigger: ".weeks", start: "top 80%", once: true } });

document.fonts.ready.then(() => ScrollTrigger.refresh());
addEventListener("load", () => ScrollTrigger.refresh());
