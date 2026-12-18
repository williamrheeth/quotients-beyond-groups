/* Page-level behaviour: math, nav, reveal, lightbox, galleries. */
(function () {
  "use strict";
  const $ = (s, r = document) => r.querySelector(s);
  const $$ = (s, r = document) => Array.from(r.querySelectorAll(s));
  const reduceMotion = window.matchMedia("(prefers-reduced-motion: reduce)").matches;

  /* ---------- KaTeX ---------- */
  function renderMath(el) {
    if (window.renderMathInElement) {
      window.renderMathInElement(el || document.body, {
        delimiters: [
          { left: "\\[", right: "\\]", display: true },
          { left: "\\(", right: "\\)", display: false },
        ],
        throwOnError: false,
      });
    }
  }
  window.QG = window.QG || {};
  window.QG.renderMath = renderMath;
  renderMath();

  /* ---------- sticky nav + active section ---------- */
  const nav = $("#topnav");
  const hero = $(".hero");
  function onScroll() {
    const lim = hero ? hero.offsetHeight * 0.35 : 300;
    nav.classList.toggle("show", window.scrollY > lim);
  }
  window.addEventListener("scroll", onScroll, { passive: true });
  onScroll();
  const navLinks = $$("#topnav nav a");
  const sections = navLinks.map((a) => $(a.getAttribute("href"))).filter(Boolean);
  const secObs = new IntersectionObserver(
    (entries) => {
      entries.forEach((e) => {
        if (e.isIntersecting) {
          navLinks.forEach((a) => a.classList.toggle("active", a.getAttribute("href") === "#" + e.target.id));
        }
      });
    },
    { rootMargin: "-45% 0px -50% 0px" }
  );
  sections.forEach((s) => secObs.observe(s));

  /* ---------- reveal on scroll ---------- */
  const revObs = new IntersectionObserver(
    (entries) => entries.forEach((e) => { if (e.isIntersecting) { e.target.classList.add("in"); revObs.unobserve(e.target); } }),
    { rootMargin: "0px 0px -8% 0px" }
  );
  $$(".reveal").forEach((el) => revObs.observe(el));

  /* ---------- lightbox ---------- */
  const lb = $("#lightbox");
  const lbImg = $("img", lb);
  document.addEventListener("click", (e) => {
    const t = e.target.closest(".zoomable");
    if (t) { lbImg.src = t.currentSrc || t.src; lbImg.alt = t.alt; lb.classList.add("open"); }
  });
  lb.addEventListener("click", () => lb.classList.remove("open"));
  document.addEventListener("keydown", (e) => { if (e.key === "Escape") lb.classList.remove("open"); });

  /* ---------- copy BibTeX ---------- */
  const copyBtn = $("#copy-bib");
  copyBtn.addEventListener("click", async () => {
    const txt = $("#bib-text").textContent;
    try {
      await navigator.clipboard.writeText(txt);
      copyBtn.textContent = "Copied ✓";
    } catch (err) {
      const r = document.createRange();
      r.selectNodeContents($("#bib-text"));
      const sel = window.getSelection(); sel.removeAllRanges(); sel.addRange(r);
      copyBtn.textContent = "Press Ctrl+C";
    }
    setTimeout(() => (copyBtn.textContent = "Copy"), 1800);
  });

  /* ---------- MNIST generation gallery ---------- */
  (function genGallery() {
    const sets = {
      "347": { img: "static/img/gen_347.png", head: ["3", "·", "4", "·", "7"] },
      "83": { img: "static/img/gen_83.png", head: ["8", "", "", "", "3"] },
      "06": { img: "static/img/gen_06.png", head: ["0", "", "", "", "6"] },
    };
    const grid = $("#gen-grid"), head = $("#gen-head"), big = $("#gen-big"), marks = $("#gen-marks");
    const slider = $("#gen-s"), hoverTxt = $("#gen-hover"), playBtn = $("#gen-play"), playIco = $("#gen-play-ico");
    let cur = "347", playing = false, dir = 1, raf = 0, last = 0;
    const pos = (r, c) => `${c * 25}% ${r * 25}%`;
    Object.values(sets).forEach((s) => { const im = new Image(); im.src = s.img; });

    function build() {
      const s = sets[cur];
      grid.innerHTML = ""; head.innerHTML = ""; big.innerHTML = ""; marks.innerHTML = "";
      s.head.forEach((h) => { const e = document.createElement("span"); e.textContent = h; head.appendChild(e); });
      for (let r = 0; r < 5; r++) {
        for (let c = 0; c < 5; c++) {
          const t = document.createElement("div");
          t.className = "tile"; t.dataset.r = r; t.dataset.c = c;
          t.style.backgroundImage = `url(${s.img})`;
          t.style.backgroundPosition = pos(r, c);
          t.setAttribute("role", "img");
          t.setAttribute("aria-label", `sample row ${r + 1}, column ${c + 1}`);
          grid.appendChild(t);
        }
      }
      for (let r = 0; r < 5; r++) {
        const b = document.createElement("div"); b.className = "bigtile";
        const a = document.createElement("div"), z = document.createElement("div");
        [a, z].forEach((d) => (d.style.backgroundImage = `url(${s.img})`));
        b.append(a, z); big.appendChild(b);
      }
      const labels = s.head.map((h, i) => (h && h !== "·" ? h : i === 0 || i === 4 ? h : "·"));
      labels.forEach((h) => { const e = document.createElement("span"); e.textContent = h || "·"; marks.appendChild(e); });
      update();
    }
    function update() {
      const v = parseFloat(slider.value);
      const c0 = Math.min(Math.floor(v), 4), c1 = Math.min(c0 + 1, 4), f = v - c0;
      $$(".bigtile", big).forEach((b, r) => {
        const [a, z] = b.children;
        a.style.backgroundPosition = pos(r, c0);
        z.style.backgroundPosition = pos(r, c1);
        z.style.opacity = f;
      });
      $$("span", marks).forEach((m, i) => m.classList.toggle("on", Math.round(v) === i));
    }
    grid.addEventListener("mouseover", (e) => {
      const t = e.target.closest(".tile"); if (!t) return;
      const r = +t.dataset.r, c = +t.dataset.c;
      grid.classList.add("hovering");
      $$(".tile", grid).forEach((x) => {
        x.classList.toggle("inrow", +x.dataset.r === r);
        x.classList.toggle("incol", +x.dataset.c === c);
      });
      hoverTxt.innerHTML = `<span class="c-blue">Column ${c + 1}</span>: one fiber, same quotient coordinate. <span class="c-red">Row ${r + 1}</span>: one quotient trajectory.`;
      if (!playing) { slider.value = c; update(); }
    });
    grid.addEventListener("mouseleave", () => {
      grid.classList.remove("hovering");
      $$(".tile", grid).forEach((x) => x.classList.remove("inrow", "incol"));
      hoverTxt.textContent = "";
    });
    slider.addEventListener("input", () => { stop(); update(); });
    function tick(ts) {
      if (!last) last = ts;
      const dt = Math.min((ts - last) / 1000, 0.05); last = ts;
      let v = parseFloat(slider.value) + dir * dt * 1.1;
      if (v >= 4) { v = 4; dir = -1; }
      if (v <= 0) { v = 0; dir = 1; }
      slider.value = v; update();
      if (playing) raf = requestAnimationFrame(tick);
    }
    function start() { playing = true; last = 0; playIco.innerHTML = '<path d="M6 4h4v16H6zM14 4h4v16h-4z"/>'; raf = requestAnimationFrame(tick); }
    function stop() { playing = false; cancelAnimationFrame(raf); playIco.innerHTML = '<path d="M7 4v16l13-8z"/>'; }
    playBtn.addEventListener("click", () => (playing ? stop() : start()));
    $$("#gen-tabs .tab").forEach((tab) => {
      tab.addEventListener("click", () => {
        $$("#gen-tabs .tab").forEach((t) => t.setAttribute("aria-selected", t === tab));
        cur = tab.dataset.g; slider.value = 0; build();
      });
    });
    build();
    // autoplay once when first seen
    if (!reduceMotion) {
      const o = new IntersectionObserver((es) => { if (es[0].isIntersecting) { start(); o.disconnect(); } }, { threshold: 0.5 });
      o.observe(big);
    }
  })();

  /* ---------- Panda motion frames ---------- */
  (function pandaFrames() {
    const frames = $$("#pd-frames img"), dotsEl = $("#pd-dots");
    let i = 0, timer = 0;
    const dots = frames.map((_, k) => {
      const b = document.createElement("button");
      b.setAttribute("aria-label", `frame ${k + 1}`);
      b.addEventListener("click", () => { show(k); restart(); });
      dotsEl.appendChild(b); return b;
    });
    function show(k) {
      i = k;
      frames.forEach((f, j) => f.classList.toggle("on", j === k));
      dots.forEach((d, j) => d.classList.toggle("on", j === k));
    }
    function restart() { clearInterval(timer); if (!reduceMotion) timer = setInterval(() => show((i + 1) % frames.length), 1900); }
    show(0);
    new IntersectionObserver((es) => { es[0].isIntersecting ? restart() : clearInterval(timer); }).observe($("#pd-frames"));
  })();
})();
