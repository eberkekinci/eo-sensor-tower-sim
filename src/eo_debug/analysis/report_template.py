"""HTML, CSS and JavaScript of report.html, as string constants.

Kept in a Python module (not package data) so editable and packaged installs
both find it. report.py fills the {{MARKERS}} in one pass: the page title, the
vendored ECharts code, the run data as JSON and this module's CSS and script.
The page draws everything from the JSON at load time; it references nothing
outside the file.
"""

CSS = r"""
:root {
  color-scheme: light;
  --page: #f9f9f7; --surface: #fcfcfb; --surface-2: #f3f2ee; --ink: #0b0b0b; --ink-2: #52514e;
  --muted: #898781; --grid: #e1e0d9; --axis: #c3c2b7; --border: rgba(11,11,11,0.10);
  --band: rgba(42,120,214,0.07); --window: rgba(227,73,72,0.14);
  --s1: #2a78d6; --s2: #eb6834; --s3: #1baf7a; --s4: #eda100; --s5: #e87ba4; --s6: #008300;
  --s7: #6250d6; --s8: #e34948;
  --good: #0ca30c; --warning: #fab219; --serious: #ec835a; --critical: #d03b3b;
  --good-ink: #006300; --on-warning: #0b0b0b;
}
@media (prefers-color-scheme: dark) {
  :root:not([data-theme="light"]) {
    color-scheme: dark;
    --page: #0d0d0d; --surface: #1a1a19; --surface-2: #232321; --ink: #f0efec; --ink-2: #c3c2b7;
    --muted: #898781; --grid: #2c2c2a; --axis: #383835; --border: rgba(255,255,255,0.10);
    --band: rgba(57,135,229,0.12); --window: rgba(230,103,103,0.20);
    --s1: #3987e5; --s2: #d95926; --s3: #199e70; --s4: #c98500; --s5: #d55181; --s6: #0ca30c;
    --s7: #9085e9; --s8: #e66767; --good-ink: #0ca30c;
  }
}
:root[data-theme="dark"] {
  color-scheme: dark;
  --page: #0d0d0d; --surface: #1a1a19; --surface-2: #232321; --ink: #f0efec; --ink-2: #c3c2b7;
  --muted: #898781; --grid: #2c2c2a; --axis: #383835; --border: rgba(255,255,255,0.10);
  --band: rgba(57,135,229,0.12); --window: rgba(230,103,103,0.20);
  --s1: #3987e5; --s2: #d95926; --s3: #199e70; --s4: #c98500; --s5: #d55181; --s6: #0ca30c;
  --s7: #9085e9; --s8: #e66767; --good-ink: #0ca30c;
}
* { box-sizing: border-box; }
html { scroll-behavior: smooth; }
body { margin: 0; background: var(--page); color: var(--ink);
  font: 14px/1.5 system-ui, -apple-system, "Segoe UI", Roboto, "Helvetica Neue", Arial, sans-serif; }
main { max-width: 1280px; margin: 0 auto; padding: 16px 16px 96px; }
h1 { font-size: 20px; margin: 0; font-weight: 650; }
h2 { font-size: 17px; margin: 28px 0 10px; font-weight: 650; }
h3 { font-size: 14px; margin: 0; font-weight: 600; }
code, .mono { font-family: ui-monospace, "SF Mono", Menlo, Consolas, monospace; font-size: 12.5px; }
.muted { color: var(--muted); }
.ink2 { color: var(--ink-2); }
header.top { display: flex; gap: 16px; align-items: flex-start; justify-content: space-between; flex-wrap: wrap; }
.meta { display: grid; grid-template-columns: repeat(auto-fill, minmax(190px, 1fr)); gap: 4px 18px;
  margin-top: 10px; color: var(--ink-2); font-size: 13px; }
.meta b { color: var(--ink); font-weight: 600; }
button { font: inherit; color: var(--ink); background: var(--surface); border: 1px solid var(--border);
  border-radius: 6px; padding: 4px 10px; cursor: pointer; }
button:hover { background: var(--surface-2); }
button:focus-visible, a:focus-visible { outline: 2px solid var(--s1); outline-offset: 2px; }
.card { background: var(--surface); border: 1px solid var(--border); border-radius: 10px; padding: 14px 16px; }
.verdict { margin-top: 16px; border-left: 6px solid var(--muted); display: flex; gap: 14px; align-items: flex-start; }
.verdict .icon { flex: none; width: 34px; height: 34px; border-radius: 50%; display: grid; place-items: center;
  font-weight: 800; font-size: 18px; color: #fff; background: var(--muted); }
.verdict.problem { border-left-color: var(--critical); } .verdict.problem .icon { background: var(--critical); }
.verdict.warning { border-left-color: var(--warning); } .verdict.warning .icon { background: var(--warning); color: var(--on-warning); }
.verdict.ok { border-left-color: var(--good); } .verdict.ok .icon { background: var(--good); }
.verdict .status { font-size: 12px; font-weight: 700; letter-spacing: .04em; text-transform: uppercase; color: var(--ink-2); }
.verdict .sentence { font-size: 16px; font-weight: 600; margin: 2px 0 8px; }
.comparison-verdict { font-size: 15px; font-weight: 600; margin: 4px 0 8px; }
.chips { display: flex; flex-wrap: wrap; gap: 6px; }
.chip { background: var(--surface-2); border-radius: 999px; padding: 2px 10px; font-size: 12.5px; color: var(--ink-2); }
.chip b { color: var(--ink); font-weight: 600; }
.findings { display: grid; gap: 10px; }
.finding .head { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }
.finding .rank { color: var(--muted); font-weight: 600; }
.badge { display: inline-flex; gap: 4px; align-items: center; border-radius: 4px; padding: 1px 7px; font-size: 12px;
  font-weight: 650; border: 1px solid var(--border); }
.badge.sev-problem { background: var(--critical); color: #fff; border-color: transparent; }
.badge.sev-warning { background: var(--warning); color: var(--on-warning); border-color: transparent; }
.badge.sev-info { background: var(--surface-2); color: var(--ink-2); }
.badge.conf { background: transparent; color: var(--ink-2); }
.finding .claim { margin: 8px 0; font-size: 14.5px; }
table.kv { border-collapse: collapse; width: 100%; font-size: 13px; }
table.kv td, table.kv th { border-top: 1px solid var(--grid); padding: 3px 8px 3px 0; vertical-align: top; text-align: left; }
table.kv th { font-weight: 600; color: var(--ink-2); white-space: nowrap; width: 1%; padding-right: 18px; }
table.kv td.num { font-variant-numeric: tabular-nums; }
details summary { cursor: pointer; color: var(--ink-2); font-size: 13px; margin-top: 6px; }
.links { display: flex; flex-wrap: wrap; gap: 6px; margin-top: 8px; }
.links button { font-size: 12.5px; padding: 2px 8px; }
.charts { display: grid; grid-template-columns: repeat(auto-fit, minmax(min(100%, 540px), 1fr)); gap: 12px; }
.chart-card.wide { grid-column: 1 / -1; }
.chart-card .desc { color: var(--ink-2); font-size: 12.5px; margin: 2px 0 6px; }
.chart-card .note { color: var(--ink-2); font-size: 12.5px; margin-top: 4px; }
.chart-card .id { color: var(--muted); font-size: 11.5px; }
.chart-card.flash { box-shadow: 0 0 0 3px var(--s1); transition: box-shadow .2s; }
.chart { width: 100%; }
.unavailable { color: var(--muted); font-style: italic; padding: 18px 0; }
table.grid { border-collapse: collapse; font-size: 13px; width: 100%; }
table.grid th, table.grid td { border-bottom: 1px solid var(--grid); padding: 4px 10px 4px 0; text-align: left; }
table.grid td.num, table.grid th.num { text-align: right; font-variant-numeric: tabular-nums; }
.timebar { position: fixed; left: 0; right: 0; bottom: 0; background: var(--surface); border-top: 1px solid var(--border);
  z-index: 10; }
.timebar .inner { max-width: 1280px; margin: 0 auto; padding: 0 16px; display: flex; gap: 10px; align-items: center; }
.timebar .label { font-size: 12px; color: var(--ink-2); white-space: nowrap; }
#timebar-chart { flex: 1; height: 46px; min-width: 0; }
footer { margin-top: 36px; color: var(--ink-2); font-size: 13px; }
.notice { font-size: 12.5px; color: var(--ink-2); margin-top: 8px; }
@media (max-width: 640px) { .verdict .sentence { font-size: 15px; } .timebar .label { display: none; } }
"""

APP = r"""
(function () {
  "use strict";
  var DATA = JSON.parse(document.getElementById("report-data").textContent);
  var DOC = DATA.findings, CH = DATA.charts, BASES = CH.time_bases;
  var SECTIONS = [["comparison", "Comparison with run B"], ["outcome", "Outcome"], ["tracker", "Tracker"],
                  ["simulator", "Simulator sensors"], ["controller", "Controller"], ["motors", "Motors"],
                  ["loop", "Loop model"]];
  var COMPARE_ROWS = [["controller", "Track controller", ""], ["tracker", "Tracker", ""],
    ["true_error_rms_px", "True error RMS x, y", "px"], ["true_error_peak_px", "True error peak x, y", "px"],
    ["settled_rms_px", "Settled true error RMS x, y", "px"], ["oscillation_hz", "Oscillation frequency", "Hz"],
    ["oscillation_amplitude_px", "Oscillation amplitude", "px"], ["tracker_fov_used_deg", "FOV the tracker used", "deg"],
    ["camera_fov_deg", "Camera FOV", "deg"], ["latency_p95_s", "Latency p95", "s"],
    ["controller_saturated_fraction", "Controller saturated (share of calls)", ""],
    ["motor_saturation_fraction", "Motors at their limit (share of steps)", ""], ["verdict", "Verdict", ""]];
  var THEME_KEY = "eo-tracking-report-theme";
  var charts = {};          // chart id -> ECharts instance (initialised lazily)
  var zoom = {start: 0, end: CH.duration_s || 1};
  var windows = {};         // chart id -> highlighted finding window [from, to]
  var syncing = false;

  // ------------------------------------------------------------ small helpers
  function el(tag, attrs, children) {
    var e = document.createElement(tag);
    if (attrs) Object.keys(attrs).forEach(function (k) {
      if (k === "text") e.textContent = attrs[k];
      else if (k === "cls") e.className = attrs[k];
      else e.setAttribute(k, attrs[k]);
    });
    (children || []).forEach(function (c) { if (c) e.appendChild(typeof c === "string" ? document.createTextNode(c) : c); });
    return e;
  }
  function axisFmt(v) {
    if (typeof v !== "number" || !isFinite(v)) return "";
    var a = Math.abs(v);
    if (a !== 0 && (a >= 1e5 || a < 1e-3)) return v.toExponential(1);
    return String(parseFloat(v.toPrecision(4)));
  }
  function css(name) { return getComputedStyle(document.documentElement).getPropertyValue(name).trim(); }
  function fmt(v) {
    if (v === null || v === undefined) return "—";
    if (typeof v === "number") {
      if (!isFinite(v)) return "—";
      if (v !== 0 && (Math.abs(v) >= 1e5 || Math.abs(v) < 1e-3)) return v.toExponential(3);
      return String(Math.round(v * 1e4) / 1e4);
    }
    if (typeof v === "boolean") return v ? "yes" : "no";
    return String(v);
  }
  var UNITS = [["_rad_s", "rad/s"], ["_deg_s", "deg/s"], ["_per_s", "/s"], ["_px", "px"], ["_deg", "deg"],
               ["_mrad", "mrad"], ["_hz", "Hz"], ["_ms", "ms"], ["_us", "µs"], ["_m", "m"], ["_s", "s"]];
  function unitOf(key) {
    for (var i = 0; i < UNITS.length; i++) if (key.slice(-UNITS[i][0].length) === UNITS[i][0]) return UNITS[i][1];
    return "";
  }
  function label(key) {
    var k = key;
    UNITS.forEach(function (u) { if (k.slice(-u[0].length) === u[0]) k = k.slice(0, -u[0].length); });
    k = k.replace(/_ci$/, " (interval)").replace(/_/g, " ").replace(/\bfov\b/gi, "FOV").replace(/\brms\b/gi, "RMS")
         .replace(/\bp(\d\d)\b/g, "p$1");
    return k.charAt(0).toUpperCase() + k.slice(1);
  }
  function valueText(v, unit) {
    if (Array.isArray(v) && v.length === 2 && v.every(function (x) { return typeof x === "number" || x === null; }))
      return "[" + fmt(v[0]) + ", " + fmt(v[1]) + "]" + (unit ? " " + unit : "");
    if (Array.isArray(v) || (v && typeof v === "object")) return JSON.stringify(v);
    return fmt(v) + (unit && v !== null && v !== undefined ? " " + unit : "");
  }
  function kvTable(obj) {
    var t = el("table", {cls: "kv"});
    Object.keys(obj).forEach(function (k) {
      var v = obj[k], u = unitOf(k);
      var td = el("td", {cls: typeof v === "number" ? "num" : ""});
      if (v && typeof v === "object" && !Array.isArray(v)) td.appendChild(el("span", {cls: "mono", text: JSON.stringify(v)}));
      else td.textContent = valueText(v, u);
      t.appendChild(el("tr", null, [el("th", {text: label(k)}), td]));
    });
    return t;
  }

  // ------------------------------------------------------------ theme
  function storedTheme() { try { return localStorage.getItem(THEME_KEY); } catch (e) { return null; } }
  function effectiveTheme() {
    var t = document.documentElement.getAttribute("data-theme");
    if (t) return t;
    return window.matchMedia && window.matchMedia("(prefers-color-scheme: dark)").matches ? "dark" : "light";
  }
  function registerThemes() {
    ["light", "dark"].forEach(function (mode) {
      var saved = document.documentElement.getAttribute("data-theme");
      document.documentElement.setAttribute("data-theme", mode);
      var ink = css("--ink"), ink2 = css("--ink-2"), muted = css("--muted"), grid = css("--grid"), axis = css("--axis");
      var palette = [1, 2, 3, 4, 5, 6, 7, 8].map(function (i) { return css("--s" + i); });
      var axisStyle = {axisLine: {lineStyle: {color: axis}}, axisTick: {lineStyle: {color: axis}},
                       axisLabel: {color: muted}, splitLine: {lineStyle: {color: grid}},
                       nameTextStyle: {color: ink2}};
      echarts.registerTheme("eo-" + mode, {
        color: palette, backgroundColor: "transparent", textStyle: {color: ink},
        legend: {textStyle: {color: ink2}}, title: {textStyle: {color: ink}},
        valueAxis: axisStyle, logAxis: axisStyle, categoryAxis: axisStyle, timeAxis: axisStyle,
        tooltip: {backgroundColor: css("--surface"), borderColor: css("--border"), textStyle: {color: ink}},
        dataZoom: {textStyle: {color: muted}, borderColor: axis}
      });
      if (saved) document.documentElement.setAttribute("data-theme", saved);
      else document.documentElement.removeAttribute("data-theme");
    });
  }
  function setTheme(mode) {
    if (mode) document.documentElement.setAttribute("data-theme", mode);
    else document.documentElement.removeAttribute("data-theme");
    try { if (mode) localStorage.setItem(THEME_KEY, mode); else localStorage.removeItem(THEME_KEY); } catch (e) {}
    document.getElementById("theme-toggle").textContent = effectiveTheme() === "dark" ? "Light mode" : "Dark mode";
    reinitAll();
  }

  // ------------------------------------------------------------ header, verdict, findings
  function renderHeader(root) {
    var run = DOC.run, rec = run.recording || {};
    var name = (run.run_dir || "").split(/[\\/]/).filter(Boolean).pop() || run.run_dir;
    var toggle = el("button", {id: "theme-toggle", type: "button", "aria-label": "Toggle dark mode"});
    toggle.addEventListener("click", function () { setTheme(effectiveTheme() === "dark" ? "light" : "dark"); });
    var dropped = rec.dropped;
    var health = rec.complete === undefined ? "unknown" :
      (rec.complete ? "complete" : "INCOMPLETE") + ", " + (dropped === undefined ? "?" : dropped) + " rows dropped";
    var items = [["World", run.example], ["Tower", run.tower_option ? run.tower : null], ["Duration", run.duration_s !== undefined ? fmt(run.duration_s) + " s" : null],
                 ["Timing profile", run.timing_profile], ["Controller", run.controller],
                 ["Loop model", run.loop_model], ["Tracked target", (run.tracked_target || "none") + (run.target_forced ? " (forced)" : "")],
                 ["Recording", health], ["Analysis", run.analysis_version]];
    var meta = el("div", {cls: "meta"}, items.filter(function (i) { return i[1] !== null && i[1] !== undefined; })
      .map(function (i) { return el("div", null, [i[0] + ": ", el("b", {text: String(i[1])})]); }));
    root.appendChild(el("header", {cls: "top"}, [
      el("div", null, [el("h1", {text: "Tracking report: " + name}),
                       el("div", {cls: "muted mono", text: run.run_dir || ""})]),
      toggle]));
    root.appendChild(meta);
  }
  var STATUS = {problem: ["✕", "Problem"], warning: ["!", "Warnings only"], ok: ["✓", "No problem found"],
                not_tracked: ["?", "Not tracked"]};
  function renderVerdict(root) {
    var v = DOC.verdict, s = STATUS[v.status] || ["?", v.status];
    var chips = el("div", {cls: "chips"});
    Object.keys(v.key_metrics || {}).forEach(function (k) {
      var val = v.key_metrics[k];
      if (val === null || (Array.isArray(val) && val.every(function (x) { return x === null; }))) return;
      var text = (val && typeof val === "object" && !Array.isArray(val)) ?
        Object.keys(val).map(function (a) { return a + " " + fmt(val[a]); }).join(", ") : valueText(val, unitOf(k));
      chips.appendChild(el("span", {cls: "chip"}, [label(k) + ": ", el("b", {text: text})]));
    });
    var box = el("section", {cls: "card verdict " + v.status, role: "status"}, [
      el("div", {cls: "icon", "aria-hidden": "true", text: s[0]}),
      el("div", null, [el("div", {cls: "status", text: s[1]}), el("div", {cls: "sentence", text: v.sentence}), chips])]);
    root.appendChild(box);
  }
  function renderFindings(root) {
    root.appendChild(el("h2", {text: "Findings (" + DOC.findings.length + ")"}));
    if (!DOC.findings.length) { root.appendChild(el("p", {cls: "ink2", text: "No finding: every check that ran was within tolerance."})); }
    var list = el("div", {cls: "findings"});
    DOC.findings.forEach(function (f, i) {
      var icon = f.severity === "problem" ? "✕" : f.severity === "warning" ? "!" : "i";
      var evidence = Object.assign({}, f.evidence);
      var win = evidence.time_window_s;
      var links = el("div", {cls: "links"});
      (f.charts || []).forEach(function (id) {
        var b = el("button", {type: "button", text: "Show in chart: " + ((CH.charts[id] || {}).title || id) +
                              (win && (CH.charts[id] || {}).kind === "time" ? " (zoom " + fmt(win[0]) + "–" + fmt(win[1]) + " s)" : "")});
        b.addEventListener("click", function () { showInChart(id, win); });
        links.appendChild(b);
      });
      list.appendChild(el("article", {cls: "card finding", id: "finding-" + f.id}, [
        el("div", {cls: "head"}, [el("span", {cls: "rank", text: "#" + (i + 1)}),
          el("span", {cls: "badge sev-" + f.severity}, [el("span", {"aria-hidden": "true", text: icon}), f.severity]),
          el("span", {cls: "badge conf", text: f.confidence + " confidence"}),
          el("code", {text: f.id})]),
        el("div", {cls: "claim", text: f.claim}),
        el("details", null, [el("summary", {text: "Evidence"}), kvTable(evidence)]),
        links]));
    });
    root.appendChild(list);
    if (DOC.skipped_checks.length || DOC.notes.length) {
      root.appendChild(el("h2", {text: "Skipped checks and notes"}));
      var t = el("table", {cls: "grid"}, [el("tr", null, [el("th", {text: "Check"}), el("th", {text: "Reason"})])]);
      DOC.skipped_checks.forEach(function (s) { t.appendChild(el("tr", null, [el("td", null, [el("code", {text: s.check})]), el("td", {text: s.reason})])); });
      DOC.notes.forEach(function (n) { t.appendChild(el("tr", null, [el("td", {text: "note"}), el("td", {text: n})])); });
      root.appendChild(el("div", {cls: "card"}, [t]));
    }
  }

  // ------------------------------------------------------------ tables
  function honestyTable() {
    var m = DOC.metrics, th = m.timing_honesty || {}, fh = m.fov_honesty || {}, lat = m.latency_s || {};
    var rows = [["Valid measurements", th.valid], ["Claimed capture time is not the frame's", th.capture_mismatch],
                ["Frame unknown", th.unknown_frame], ["Measurements with a known frame", fh.known],
                ["Claimed FOV differs from the frame's", fh.claim_differs_from_actual],
                ["… equal to the (stale) metadata FOV (simulator)", fh.claim_equals_stale_metadata],
                ["… neither (tracker)", fh.tracker_mismatch],
                ["Latency p50 / p95 / max", lat.p50 !== undefined ? fmt(lat.p50 * 1e3) + " / " + fmt(lat.p95 * 1e3) + " / " + fmt(lat.max * 1e3) + " ms" : null]];
    var t = el("table", {cls: "grid"}, [el("tr", null, [el("th", {text: "Capture time and FOV honesty"}), el("th", {cls: "num", text: "Count"})])]);
    rows.forEach(function (r) { t.appendChild(el("tr", null, [el("td", {text: r[0]}), el("td", {cls: "num", text: fmt(r[1])})])); });
    return el("div", {cls: "card chart-card"}, [el("h3", {text: "Capture time and FOV honesty"}), t]);
  }
  function loopTable() {
    var loop = DOC.metrics.loop;
    if (!loop) return null;
    var cases = ["ideal", "measured", "ideal_low_delay", "ideal_high_delay", "measured_low_delay", "measured_high_delay"];
    var t = el("table", {cls: "grid"}, [el("tr", null, ["Axis", "Case", "Tracker k", "Crossover (Hz)", "Phase margin (deg)", "Stable", "Least-damped mode (Hz)"]
      .map(function (h, i) { return el("th", {cls: i > 1 ? "num" : "", text: h}); }))]);
    ["pan", "tilt"].forEach(function (axis) {
      var a = loop[axis]; if (!a) return;
      cases.forEach(function (c) {
        var r = a[c]; if (!r) return;
        t.appendChild(el("tr", null, [el("td", {text: axis}), el("td", {text: c.replace(/_/g, " ")}),
          el("td", {cls: "num", text: c.indexOf("ideal") === 0 ? "1" : fmt(a.k_tracker)}),
          el("td", {cls: "num", text: fmt(r.crossover_hz)}), el("td", {cls: "num", text: fmt(r.phase_margin_deg)}),
          el("td", {cls: "num", text: r.stable ? "yes" : "NO"}), el("td", {cls: "num", text: fmt(r.dominant_pole_hz)})]));
      });
    });
    var d = loop.delay_steps || {};
    var notes = ["Model: " + loop.model_source, "measurement delay " + fmt(d.estimate) + " step(s) (bracket " + fmt(d.low) + "–" + fmt(d.high) + ")",
                 "median measurement age " + fmt(loop.measurement_age_s) + " s"].concat(loop.notes || []);
    return el("div", {cls: "card chart-card wide"}, [el("h3", {text: "Loop model"}), t, el("div", {cls: "note", text: notes.join("; ")})]);
  }

  function compareTable() {
    var c = DOC.comparison;
    var cell = function (v, unit) {
      if (v === null || v === undefined) return "—";
      if (Array.isArray(v)) return v.map(function (x) { return fmt(x); }).join(", ") + (unit ? " " + unit : "");
      return (typeof v === "number" ? fmt(v) : String(v)) + (unit && typeof v === "number" ? " " + unit : "");
    };
    var t = el("table", {cls: "grid"}, [el("tr", null, [el("th", {text: "Quantity"}), el("th", {text: "A (this run)"}),
                                                         el("th", {text: "B"})])]);
    COMPARE_ROWS.forEach(function (r) {
      t.appendChild(el("tr", null, [el("td", {text: r[1]}), el("td", {text: cell(c.a[r[0]], r[2])}),
                                    el("td", {text: cell(c.b[r[0]], r[2])})]));
    });
    var children = [el("h3", {text: "A against B (" + c.kind + " swap)"}),
                    el("p", {cls: "comparison-verdict", text: c.verdict})];
    c.warnings.forEach(function (w) { children.push(el("div", {cls: "note", text: "Warning: " + w})); });
    children.push(t, el("div", {cls: "note", text: "B: " + c.run_b + " (analysed with the same configuration; nothing was written there)."}));
    return el("div", {cls: "card chart-card wide", id: "comparison"}, children);
  }

  // ------------------------------------------------------------ charts
  function seriesData(s) {
    var xs = typeof s.x === "string" ? BASES[s.x] : s.x, ys = s.y, out = new Array(ys.length);
    for (var i = 0; i < ys.length; i++) out[i] = [xs[i], ys[i]];
    if (s.type === "scatter") out = out.filter(function (p) { return p[1] !== null && p[0] !== null; });
    return out;
  }
  function unitText(axis) { return axis.unit ? " (" + axis.unit + ")" : ""; }
  function buildOption(spec) {
    var panels = spec.panels, n = panels.length, isTime = spec.kind === "time";
    var top = 34, gap = 34, bottom = 36, height = (spec._height - top - bottom - gap * (n - 1)) / n;
    var grids = [], xAxes = [], yAxes = [], series = [], legend = [];
    var muted = css("--muted"), ink = css("--ink");
    var catWidth = 0;
    panels.forEach(function (p) {
      if (p.y.type === "category") p.y.categories.forEach(function (c) { catWidth = Math.max(catWidth, Math.min(200, 7 * c.length + 16)); });
    });
    var left = Math.max(72, catWidth);
    panels.forEach(function (p, i) {
      grids.push({left: left, right: 22, top: top + i * (height + gap), height: height, containLabel: false});
      var xa = {type: spec.x.type === "log" ? "log" : "value", gridIndex: i, scale: !isTime,
                name: i === n - 1 ? spec.x.name + unitText(spec.x) : "", nameLocation: "middle", nameGap: 24,
                axisLabel: {show: i === n - 1, formatter: axisFmt, hideOverlap: true}, splitLine: {show: true}};
      if (spec.x.max !== undefined) xa.max = spec.x.max;
      if (spec.x.min !== undefined) xa.min = spec.x.min;
      if (isTime) { xa.min = 0; xa.max = CH.duration_s; }
      xAxes.push(xa);
      var ya = {gridIndex: i, name: p.y.name + unitText(p.y), nameLocation: "middle", nameGap: 48,
                type: p.y.type === "category" ? "category" : (p.y.type === "log" ? "log" : "value"), scale: p.y.type !== "log"};
      if (p.y.type === "category") { ya.data = p.y.categories; ya.name = ""; ya.axisLabel = {width: catWidth - 12, overflow: "truncate"}; }
      else ya.axisLabel = {formatter: axisFmt};
      yAxes.push(ya);
      p.series.forEach(function (s) {
        var color = s.ink === "muted" ? muted : s.ink === "primary" ? ink : css("--s" + (s.slot || 1));
        var o = {name: s.name, type: s.type === "bar" ? "bar" : s.type, xAxisIndex: i, yAxisIndex: i, data: seriesData(s),
                 color: color, animation: false, _unit: p.y.unit, _cat: p.y.categories};
        if (s.type === "line") {
          o.showSymbol = false; o.sampling = "lttb"; o.lineStyle = {width: s.area ? 0.5 : 2, type: s.dash ? "dashed" : "solid"};
          if (s.step) o.step = "end";
          if (s.stack) { o.stack = s.stack; o.areaStyle = {opacity: 0.55}; o.lineStyle.width = 0.5; }
          o.emphasis = {disabled: true};
        } else if (s.type === "scatter") {
          o.symbolSize = 5; o.symbol = s.dash ? "diamond" : "circle"; o.large = o.data.length > 2000;
          o.itemStyle = {opacity: 0.7};
        } else if (s.type === "bar") {
          o.barMaxWidth = 18; o.barGap = "8%"; o.itemStyle = {borderRadius: [3, 3, 0, 0]};
        }
        series.push(o);
        if (legend.indexOf(s.name) < 0) legend.push(s.name);
      });
      var marks = {name: "__marks", type: "line", xAxisIndex: i, yAxisIndex: i, data: [], silent: false,
                   markArea: {silent: true, data: []}, markLine: {symbol: "none", silent: false, data: []}};
      (spec.areas || []).forEach(function (a) {
        marks.markArea.data.push([{xAxis: a.from, itemStyle: {color: css("--band")}}, {xAxis: a.to}]);
      });
      var win = windows[spec.id];
      if (win) marks.markArea.data.push([{xAxis: win[0], itemStyle: {color: css("--window")}, label: {show: i === 0, formatter: "finding", color: ink, position: "insideTopLeft"}}, {xAxis: win[1]}]);
      (spec.lines || []).forEach(function (l) {
        marks.markLine.data.push({xAxis: l.at, name: l.label, lineStyle: {color: l.muted ? muted : css("--s7"), type: l.muted ? "dotted" : "dashed", width: 1},
                                  label: {show: false, formatter: l.label}, emphasis: {label: {show: true, color: ink, backgroundColor: css("--surface")}}});
      });
      (spec.vlines || []).forEach(function (l) {
        marks.markLine.data.push({xAxis: l.at, name: l.label, lineStyle: {color: l.muted ? muted : css("--s8"), type: "dashed", width: 1.5},
                                  label: {show: false, formatter: l.label},
                                  emphasis: {label: {show: true, color: ink, backgroundColor: css("--surface"), padding: 3}}});
      });
      (p.hlines || []).forEach(function (l) {
        marks.markLine.data.push({yAxis: l.at, name: l.label, lineStyle: {color: muted, type: "solid", width: 1},
                                  label: {show: true, formatter: l.label, color: muted, fontSize: 11, position: "insideEndTop"}});
      });
      series.push(marks);
    });
    var allX = grids.map(function (_, i) { return i; });
    var option = {
      animation: false, grid: grids, xAxis: xAxes, yAxis: yAxes, series: series,
      legend: {data: legend, top: 4, type: "scroll", itemWidth: 22, itemHeight: 10},
      tooltip: {trigger: spec.kind === "time" && !panels.some(function (p) { return p.y.type === "category"; }) ? "axis" : "item",
                confine: true, axisPointer: {type: "line"}, formatter: tooltip(spec)},
      axisPointer: {link: [{xAxisIndex: "all"}]}
    };
    if (isTime) option.dataZoom = [{type: "inside", xAxisIndex: allX, filterMode: "none", startValue: zoom.start, endValue: zoom.end}];
    return option;
  }
  function tooltip(spec) {
    return function (params) {
      var list = Array.isArray(params) ? params : [params];
      list = list.filter(function (p) { return p.seriesName !== "__marks" && p.componentType === "series"; });
      if (!list.length) return "";
      var x = list[0].value ? list[0].value[0] : null;
      var head = spec.x.name + ": " + fmt(x) + (spec.x.unit ? " " + spec.x.unit : "");
      var rows = list.map(function (p) {
        var s = p.series || {}, o = optionSeries(spec, p.seriesIndex), unit = o ? o._unit : "", cats = o ? o._cat : null;
        var y = p.value ? p.value[1] : null;
        var text = cats && y !== null ? cats[y] : fmt(y) + (unit ? " " + unit : "");
        return p.marker + " " + escapeHtml(p.seriesName) + ": <b>" + escapeHtml(text) + "</b>";
      });
      return escapeHtml(head) + "<br>" + rows.join("<br>");
    };
  }
  function optionSeries(spec, index) { var c = charts[spec.id]; return c && c.__eoSeries ? c.__eoSeries[index] : null; }
  function escapeHtml(s) { return String(s).replace(/[&<>"']/g, function (c) { return {"&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;"}[c]; }); }

  function initChart(id) {
    var spec = CH.charts[id], node = document.getElementById("chart-" + id);
    if (!node || spec.unavailable || charts[id]) return;
    var chart = echarts.init(node, "eo-" + effectiveTheme(), {renderer: "canvas"});
    spec._height = node.clientHeight;
    var option = buildOption(spec);
    chart.__eoSeries = option.series;
    chart.setOption(option);
    charts[id] = chart;
    if (spec.kind === "time") chart.on("datazoom", function () { onZoom(chart); });
  }
  function onZoom(source) {
    if (syncing) return;
    var dz = source.getOption().dataZoom; if (!dz || !dz.length) return;
    var start = dz[0].startValue, end = dz[0].endValue;
    if (start === undefined || end === undefined) return;
    applyZoom(start, end, source);
  }
  function applyZoom(start, end, source) {
    zoom = {start: start, end: end};
    syncing = true;
    try {
      Object.keys(charts).forEach(function (id) {
        if (charts[id] === source || CH.charts[id].kind !== "time") return;
        charts[id].dispatchAction({type: "dataZoom", dataZoomIndex: 0, startValue: start, endValue: end});
      });
      if (timebar && timebar !== source) timebar.dispatchAction({type: "dataZoom", dataZoomIndex: 0, startValue: start, endValue: end});
    } finally { syncing = false; }
    updateZoomLabel();
  }
  function updateZoomLabel() {
    var l = document.getElementById("zoom-label");
    if (l) l.textContent = "Time " + fmt(zoom.start) + "–" + fmt(zoom.end) + " s";
  }
  function reinitAll() {
    var drawn = Object.keys(charts);
    drawn.forEach(function (id) { charts[id].dispose(); delete charts[id]; });
    if (timebar) { timebar.dispose(); timebar = null; }
    registerThemes();
    initTimebar();
    drawn.forEach(initChart);      // redraw what was on screen at once; the rest stays lazy
    observeCharts();
  }
  var observer = null;
  function observeCharts() {
    var ids = Object.keys(CH.charts);
    if (!("IntersectionObserver" in window)) { ids.forEach(initChart); return; }
    if (observer) observer.disconnect();
    observer = new IntersectionObserver(function (entries) {
      entries.forEach(function (e) { if (e.isIntersecting) { initChart(e.target.getAttribute("data-chart")); observer.unobserve(e.target); } });
    }, {rootMargin: "600px 0px"});
    ids.forEach(function (id) { var n = document.getElementById("chart-" + id); if (n && !charts[id]) observer.observe(n); });
  }
  var timebar = null;
  function initTimebar() {
    var node = document.getElementById("timebar-chart");
    timebar = echarts.init(node, "eo-" + effectiveTheme());
    var steps = BASES.steps, n = steps.length, stride = Math.max(1, Math.floor(n / 1500)), data = [];
    var te = CH.charts.true_error_timeseries, y = te && !te.unavailable ? te.panels[0].series[0] : null;
    for (var i = 0; i < n; i += stride) data.push([steps[i], y && typeof y.x === "string" ? y.y[i] : 0]);
    timebar.setOption({
      animation: false, grid: {left: 52, right: 52, top: 8, bottom: 14}, xAxis: {type: "value", min: 0, max: CH.duration_s, show: false},
      yAxis: {type: "value", show: false, scale: true},
      series: [{type: "line", data: data, showSymbol: false, lineStyle: {width: 1, color: css("--muted")}, silent: true}],
      dataZoom: [{type: "slider", xAxisIndex: 0, filterMode: "none", startValue: zoom.start, endValue: zoom.end, top: 8,
                  left: 52, right: 52, height: 30, showDetail: true, labelFormatter: function (v) { return fmt(v) + " s"; },
                  borderColor: css("--axis"), fillerColor: "rgba(127,127,127,0.18)", handleStyle: {color: css("--s1")},
                  textStyle: {color: css("--ink-2")}, dataBackground: {lineStyle: {color: css("--muted")}, areaStyle: {opacity: 0}}}]
    });
    timebar.on("datazoom", function () { onZoom(timebar); });
  }
  function showInChart(id, win) {
    var card = document.getElementById("card-" + id);
    if (!card) return;
    initChart(id);
    var spec = CH.charts[id];
    if (win && spec.kind === "time" && !spec.unavailable) {
      windows[id] = win;
      if (charts[id]) { charts[id].dispose(); delete charts[id]; initChart(id); }
      var span = Math.max(win[1] - win[0], 0.5), pad = span * 0.25;
      applyZoom(Math.max(0, win[0] - pad), Math.min(CH.duration_s, win[1] + pad), null);
      if (charts[id]) charts[id].dispatchAction({type: "dataZoom", dataZoomIndex: 0, startValue: zoom.start, endValue: zoom.end});
    }
    card.scrollIntoView({behavior: "smooth", block: "center"});
    card.classList.add("flash");
    setTimeout(function () { card.classList.remove("flash"); }, 1400);
  }
  function chartCard(id) {
    var spec = CH.charts[id];
    var wide = spec.kind === "time" || (spec.panels && spec.panels.length > 1);
    var card = el("div", {cls: "card chart-card" + (wide ? " wide" : ""), id: "card-" + id});
    card.appendChild(el("div", {cls: "head"}, [el("h3", {text: spec.title}), el("span", {cls: "id", text: " · " + id})]));
    if (spec.description) card.appendChild(el("div", {cls: "desc", text: spec.description}));
    if (spec.unavailable) {
      card.appendChild(el("div", {cls: "unavailable", text: "Not available: " + spec.unavailable}));
    } else {
      var n = spec.panels.length, h = 70 + (spec.kind === "bar" ? 220 : 190) * n;
      card.appendChild(el("div", {cls: "chart", id: "chart-" + id, "data-chart": id, style: "height:" + h + "px",
                                  role: "img", "aria-label": spec.title}));
      if (spec.vlines && spec.vlines.length)
        card.appendChild(el("div", {cls: "note", text: "Dashed markers: " + spec.vlines.map(function (l) { return l.label; }).join(" · ")}));
      if (spec.note) card.appendChild(el("div", {cls: "note", text: spec.note}));
      if (DATA.charts.decimated.indexOf(id) >= 0)
        card.appendChild(el("div", {cls: "note", text: "Thinned for display (LTTB, about " + DATA.charts.point_cap + " points per series; peaks kept)."}));
    }
    return card;
  }
  function renderSections(root) {
    SECTIONS.forEach(function (sec) {
      if (sec[0] === "comparison" && !DOC.comparison) return;   // only with --compare RUN_B
      var ids = Object.keys(CH.charts).filter(function (id) { return CH.charts[id].section === sec[0]; });
      root.appendChild(el("h2", {id: "section-" + sec[0], text: sec[1]}));
      var grid = el("div", {cls: "charts"});
      if (sec[0] === "comparison") grid.appendChild(compareTable());
      ids.forEach(function (id) {
        grid.appendChild(chartCard(id));
        if (id === "refusals_timeline") grid.appendChild(honestyTable());
      });
      if (sec[0] === "loop") { var t = loopTable(); if (t) grid.appendChild(t); }
      root.appendChild(grid);
    });
  }
  function renderFooter(root) {
    var run = DOC.run;
    var text = [el("div", null, ["Regenerate: ", el("code", {text: "python scripts/analyze_tracking.py " + run.run_dir +
                      (run.tower_option ? " --tower " + run.tower_option : "") + " --force"})]),
                el("div", null, ["Reading this report: ", el("code", {text: "docs/how-to/debug-tracking.md"}), " · checks, finding and chart ids: ",
                                 el("code", {text: "docs/reference/tracking-debug.md"})]),
                el("div", {cls: "notice", text: "Time charts share one time axis: drag or scroll in any of them, or use the bar at the bottom. " +
                  "Click legend entries to hide series. Charts by Apache ECharts 6.1.0 (Apache-2.0), embedded in this file."})];
    if (DATA.charts.decimated.length)
      text.push(el("div", {cls: "notice", text: "Thinned for display: " + DATA.charts.decimated.join(", ") + "."}));
    root.appendChild(el("footer", null, text));
  }

  // Small hook for automation and the console (zoom, jump to a chart, theme).
  window.eoReport = {applyZoom: function (a, b) { applyZoom(a, b, null); }, showInChart: showInChart, setTheme: setTheme,
                     zoom: function () { return {start: zoom.start, end: zoom.end}; },
                     charts: function () { return Object.keys(charts); }};

  // ------------------------------------------------------------ start
  var t = storedTheme();
  if (t === "light" || t === "dark") document.documentElement.setAttribute("data-theme", t);
  var main = document.getElementById("app");
  renderHeader(main); renderVerdict(main); renderFindings(main); renderSections(main); renderFooter(main);
  document.getElementById("theme-toggle").textContent = effectiveTheme() === "dark" ? "Light mode" : "Dark mode";
  document.getElementById("zoom-reset").addEventListener("click", function () { applyZoom(0, CH.duration_s, null); });
  registerThemes();
  initTimebar();
  observeCharts();
  updateZoomLabel();
  window.addEventListener("resize", function () {
    Object.keys(charts).forEach(function (id) { charts[id].resize(); });
    if (timebar) timebar.resize();
  });
  if (window.matchMedia) {
    var mq = window.matchMedia("(prefers-color-scheme: dark)");
    var onChange = function () { if (!document.documentElement.getAttribute("data-theme")) reinitAll(); };
    if (mq.addEventListener) mq.addEventListener("change", onChange); else if (mq.addListener) mq.addListener(onChange);
  }
})();
"""

PAGE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="generator" content="eo-sensor-tower-sim tracking analysis">
<title>{{TITLE}}</title>
<style>{{CSS}}</style>
</head>
<body>
<main id="app"></main>
<div class="timebar" role="region" aria-label="Shared time range">
  <div class="inner"><span class="label" id="zoom-label"></span><div id="timebar-chart"></div>
  <button type="button" id="zoom-reset">Reset zoom</button></div>
</div>
<noscript>This report needs JavaScript to draw its content; findings.json and summary.txt next to it hold the same results.</noscript>
<script type="application/json" id="report-data">{{DATA}}</script>
<script>{{ECHARTS}}</script>
<script>{{APP}}</script>
</body>
</html>
"""
