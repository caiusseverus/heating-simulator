// Sidebar page for the heating simulator: set up a comparison, follow it, read it.
// All text goes in through textContent, because names come from the user's settings.

const DOMAIN = "heating_simulator";
const SERIES = {
  light: ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17"],
  dark: ["#338ced", "#e76624", "#00a888", "#d28e05", "#e24d8b", "#0aac23"],
};
const ROLES = {
  room: "Simulated room temperature",
  outdoor: "Simulated outdoor temperature",
  water: "Simulated flow temperature",
  switch: "Simulated heater, on or off",
  valve: "Simulated valve or heater level",
  trv: "Simulated TRV",
  trv_opening: "Simulated TRV, opening degree",
  trv_closing: "Simulated TRV, closing degree",
  remove: "Leave out",
};
const SCORES = [
  ["mean_abs_error_c", "Mean error", "°C", 2],
  ["within_band_percent", "Within 0.5 °C", "%", 1],
  ["overshoot_c", "Overshoot", "°C", 2],
  ["energy_kwh", "Heat used", "kWh", 1],
  ["actuator_changes", "Valve or switch changes", "", 0],
];
const STATUS = { running: "Running", done: "Finished", failed: "Failed", cancelled: "Stopped" };

const h = (tag, props = {}, ...children) => {
  const element = document.createElement(tag);
  for (const [key, value] of Object.entries(props)) {
    if (value === undefined || value === null || value === false) continue;
    if (key.startsWith("on")) element.addEventListener(key.slice(2), value);
    else if (key in element && key !== "list") element[key] = value;
    else element.setAttribute(key, value === true ? "" : value);
  }
  element.append(...children.flat().filter((child) => child !== null && child !== undefined && child !== false));
  return element;
};
const fill = (element, ...children) => element.replaceChildren(...children.filter((child) => child !== null));
const svg = (tag, props = {}, text) => {
  const element = document.createElementNS("http://www.w3.org/2000/svg", tag);
  for (const [key, value] of Object.entries(props)) element.setAttribute(key, value);
  if (text !== undefined) element.textContent = text;
  return element;
};
const field = (label, input, hint) =>
  h("label", { className: "field" }, h("span", {}, label), input, hint ? h("small", {}, hint) : null);
const select = (options, value, onchange) => {
  const element = h("select", { onchange }, options.map(([id, name]) => h("option", { value: id }, name)));
  element.value = value;
  return element;
};
const number = (value, min, max, step = 1) => h("input", { type: "number", value, min, max, step, required: true });
const hourLabel = (hours) => {
  const minutes = Math.round(hours * 60);
  const clock = `${String(Math.floor(minutes / 60) % 24).padStart(2, "0")}:${String(minutes % 60).padStart(2, "0")}`;
  return `Day ${Math.floor(minutes / 1440) + 1}, ${clock}`;
};

const STYLE = `
:host { display: block; min-height: 100vh; background: var(--primary-background-color); color: var(--primary-text-color); }
* { box-sizing: border-box; }
header { display: flex; align-items: center; height: 56px; padding: 0 12px; background: var(--app-header-background-color, var(--primary-color)); color: var(--app-header-text-color, #fff); }
header h1 { font-size: 20px; font-weight: 400; margin: 0 12px; }
main { max-width: 1100px; margin: 0 auto; padding: 16px; display: grid; gap: 16px; }
section { min-width: 0; background: var(--card-background-color); border: 1px solid var(--divider-color); border-radius: var(--ha-card-border-radius, 12px); padding: 16px; }
h2 { font-size: 18px; font-weight: 500; margin: 0 0 12px; }
h3 { font-size: 15px; font-weight: 500; margin: 20px 0 8px; }
p { margin: 0 0 12px; line-height: 1.5; }
.quiet, small { color: var(--secondary-text-color); }
small { font-size: 12px; line-height: 1.4; }
.fields { display: grid; grid-template-columns: repeat(auto-fill, minmax(230px, 1fr)); gap: 12px 16px; align-items: start; }
.field { display: grid; gap: 4px; font-size: 14px; }
input, select, textarea { width: 100%; font: inherit; color: inherit; background: var(--primary-background-color); border: 1px solid var(--divider-color); border-radius: 6px; padding: 8px; }
textarea { min-height: 84px; font-family: var(--code-font-family, monospace); font-size: 13px; }
:focus-visible { outline: 2px solid var(--primary-color); outline-offset: 1px; }
button { font: inherit; cursor: pointer; border-radius: 6px; padding: 8px 16px; border: 1px solid var(--divider-color); background: none; color: inherit; }
button.main { background: var(--primary-color); border-color: var(--primary-color); color: var(--text-primary-color, #fff); }
button:disabled { opacity: .5; cursor: default; }
.thermostat { border: 1px solid var(--divider-color); border-radius: 8px; padding: 12px; margin-bottom: 8px; }
.check { display: flex; gap: 8px; margin-top: 16px; font-size: 14px; } .check input { width: auto; margin: 2px 0 0; } .check small { display: block; }
.row { display: flex; gap: 8px; align-items: center; flex-wrap: wrap; }
.row > .grow { flex: 1; min-width: 160px; }
details { margin-top: 8px; } summary { cursor: pointer; font-size: 14px; }
details > *:not(summary) { margin-top: 8px; }
.message { border-left: 4px solid var(--warning-color, #ffa600); padding: 8px 12px; margin: 12px 0; font-size: 14px; }
.message.error { border-color: var(--error-color, #db4437); }
progress { width: 100%; height: 8px; accent-color: var(--primary-color); }
.scroll { overflow-x: auto; }
table { border-collapse: collapse; width: 100%; font-size: 14px; }
th, td { text-align: right; padding: 8px; border-bottom: 1px solid var(--divider-color); white-space: nowrap; font-variant-numeric: tabular-nums; }
th { font-weight: 500; color: var(--secondary-text-color); }
th:first-child, td:first-child { text-align: left; white-space: normal; min-width: 140px; }
td small { display: block; }
.key { display: inline-block; width: 16px; height: 3px; border-radius: 2px; vertical-align: middle; margin-right: 8px; }
.key.target { height: 0; border-top: 2px dashed var(--secondary-text-color); }
.legend { display: flex; flex-wrap: wrap; gap: 4px 16px; font-size: 13px; margin-bottom: 4px; }
.run { display: flex; gap: 8px; align-items: center; border-bottom: 1px solid var(--divider-color); }
.run button.open { flex: 1; min-width: 0; text-align: left; border: 0; padding: 12px 4px; }
.run button.open[aria-current=true] { font-weight: 500; }
.chart { position: relative; touch-action: pan-y; }
.chart svg { display: block; width: 100%; }
.chart text { fill: var(--secondary-text-color); font-size: 12px; }
.tip { position: absolute; top: 4px; pointer-events: none; background: var(--card-background-color); border: 1px solid var(--divider-color); border-radius: 6px; padding: 8px; font-size: 13px; box-shadow: 0 2px 8px rgba(0,0,0,.2); max-width: 280px; }
.tip[hidden] { display: none; }
`;

/** Draw one line per variant, with a crosshair that reads all of them. */
class Chart {
  constructor({ series, column, colors, target, unit, places, label, height, from, to }) {
    this.root = h("div", { className: "chart" });
    Object.assign(this, { series, column, colors, target, unit, places, label, height, from, to });
    this.tip = h("div", { className: "tip", hidden: true });
    this.observer = new ResizeObserver(() => this.draw());
    this.observer.observe(this.root);
  }

  draw() {
    const width = this.root.clientWidth;
    if (!width) return;
    const { series, column, from, to, height } = this;
    const lines = Object.entries(series).map(([name, points]) => [name, points.filter((p) => p[0] >= from && p[0] <= to)]);
    const values = lines.flatMap(([, points]) => points.flatMap((p) => (this.target ? [p[column], p[1]] : [p[column]])))
      .filter((value) => value !== null);
    if (!values.length) return;
    let low = this.target ? Math.min(...values) : 0;
    let high = Math.max(...values);
    const rough = (high - low || 1) / 4;
    const power = 10 ** Math.floor(Math.log10(rough));
    const step = [1, 2, 5, 10].map((n) => n * power).find((n) => n >= rough);
    low = Math.floor(low / step) * step;
    high = Math.ceil(high / step) * step || step;
    const left = 48, right = 8, top = 8, bottom = 24;
    const x = (hours) => left + ((hours - from) / (to - from)) * (width - left - right);
    const y = (value) => height - bottom - ((value - low) / (high - low)) * (height - top - bottom);
    const drawing = svg("svg", { height, viewBox: `0 0 ${width} ${height}`, role: "img", "aria-label": this.label });
    for (let value = low; value <= high + step / 2; value += step) {
      drawing.append(
        svg("line", { x1: left, x2: width - right, y1: y(value), y2: y(value), stroke: "var(--divider-color)" }),
        svg("text", { x: left - 6, y: y(value) + 4, "text-anchor": "end" }, value.toFixed(step < 1 ? 1 : 0)),
      );
    }
    const span = to - from;
    const gap = [1, 2, 3, 6, 12, 24, 48, 96, 168].find((n) => (span / n) * 56 <= width - left) || 336;
    for (let hour = Math.ceil(from / gap) * gap; hour <= to; hour += gap) {
      const text = gap >= 24 ? `Day ${hour / 24 + 1}` : `${String(hour % 24).padStart(2, "0")}:00`;
      drawing.append(svg("text", { x: Math.min(x(hour), width - 20), y: height - 6, "text-anchor": hour === from ? "start" : "middle" }, text));
    }
    const path = (points, index, stepped) => {
      let result = "", previous = null;
      for (const point of points) {
        if (point[index] === null) { previous = null; continue; }
        if (previous === null) result += `M${x(point[0])},${y(point[index])}`;
        else result += `${stepped ? `H${x(point[0])}` : ""}L${x(point[0])},${y(point[index])}`;
        previous = point;
      }
      return result;
    };
    if (this.target) {
      drawing.append(svg("path", { d: path(lines[0][1], 1, true), fill: "none", stroke: "var(--secondary-text-color)", "stroke-width": 1.5, "stroke-dasharray": "6 4" }));
    }
    lines.forEach(([name, points]) => drawing.append(
      svg("path", { d: path(points, column), fill: "none", stroke: this.colors[name], "stroke-width": 2, "stroke-linejoin": "round", "stroke-linecap": "round" }),
    ));
    const hair = svg("line", { y1: top, y2: height - bottom, stroke: "var(--secondary-text-color)", visibility: "hidden" });
    drawing.append(hair);
    const show = (event) => {
      const at = from + ((event.clientX - this.root.getBoundingClientRect().left - left) / (width - left - right)) * span;
      const points = lines[0][1];
      const nearest = points.reduce((best, p, i) => (Math.abs(p[0] - at) < Math.abs(points[best][0] - at) ? i : best), 0);
      const position = x(points[nearest][0]);
      hair.setAttribute("x1", position); hair.setAttribute("x2", position); hair.setAttribute("visibility", "visible");
      const reading = (value) => (value === null || value === undefined ? "–" : `${value.toFixed(this.places)} ${this.unit}`);
      this.tip.replaceChildren(
        h("div", { className: "quiet" }, hourLabel(points[nearest][0])),
        ...lines.map(([name, p]) => h("div", {}, h("span", { className: "key", style: `background:${this.colors[name]}` }), h("strong", {}, reading(p[nearest]?.[column])), ` ${name}`)),
        ...(this.target ? [h("div", {}, h("span", { className: "key target" }), h("strong", {}, reading(points[nearest][1])), " Target")] : []),
      );
      this.tip.hidden = false;
      const beyond = position > width / 2;
      this.tip.style.left = beyond ? "" : `${position + 12}px`;
      this.tip.style.right = beyond ? `${width - position + 12}px` : "";
    };
    drawing.addEventListener("pointermove", show);
    drawing.addEventListener("pointerdown", show);
    drawing.addEventListener("pointerleave", () => { this.tip.hidden = true; hair.setAttribute("visibility", "hidden"); });
    this.root.replaceChildren(drawing, this.tip);
  }
}

class HeatingSimulatorPanel extends HTMLElement {
  constructor() {
    super();
    this.attachShadow({ mode: "open" });
    this.chosen = [];
    this.runs = [];
    this.charts = [];
  }

  set hass(hass) {
    const dark = Boolean(hass.themes?.darkMode);
    const first = !this._hass;
    this._hass = hass;
    if (this.menu) this.menu.hass = hass;
    if (first) this.start();
    else if (dark !== this.dark && this.selected) { this.dark = dark; this.showResult(); }
    this.dark = dark;
  }

  set narrow(narrow) { this._narrow = narrow; if (this.menu) this.menu.narrow = narrow; }

  connectedCallback() { if (this._hass && !this.unsubscribe) this.subscribe(); }

  disconnectedCallback() {
    this.unsubscribe?.then((stop) => stop()).catch(() => {});
    this.unsubscribe = null;
  }

  call(type, data = {}) { return this._hass.callWS({ type: `${DOMAIN}/runs/${type}`, ...data }); }

  async start() {
    this.menu = document.createElement("ha-menu-button");
    Object.assign(this.menu, { hass: this._hass, narrow: this._narrow });
    this.form = h("section");
    this.progress = h("section", { hidden: true, "aria-live": "polite" });
    this.result = h("section", { hidden: true });
    this.list = h("section");
    this.shadowRoot.append(
      h("style", {}, STYLE),
      h("header", {}, this.menu, h("h1", {}, "Heating Simulator")),
      h("main", {}, this.progress, this.result, this.form, this.list),
    );
    this.form.append(h("p", { className: "quiet" }, "Loading…"));
    this.subscribe();
    try {
      this.options = await this.call("options");
    } catch (error) {
      this.form.replaceChildren(h("div", { className: "message error" }, `The page could not load: ${error.message}`));
      return;
    }
    this.showForm();
  }

  subscribe() {
    this.unsubscribe = this._hass.connection.subscribeMessage(({ runs }) => this.receive(runs), { type: `${DOMAIN}/runs/subscribe` });
    this.unsubscribe.catch(() => {});
  }

  receive(runs) {
    const finished = this.runs.find((run) => run.status === "running" && runs.find((r) => r.id === run.id)?.status !== "running");
    this.runs = runs;
    this.showProgress();
    this.showList();
    if (finished && runs.some((run) => run.id === finished.id)) this.open(finished.id);
    else if (this.selected && !runs.some((run) => run.id === this.selected)) { this.selected = null; this.result.hidden = true; }
  }

  // ---- Setting up ----

  showForm() {
    const { options } = this;
    const i = (this.inputs = {});
    i.room = select([["", "Building and heating type"], ...options.rooms.map((room) => [room.id, `Copy of ${room.name}`])], "", () => update());
    i.building = select(options.buildings.map((b) => [b.id, b.name]), "filled_cavity_semi", () => update());
    i.heating = select([], "", () => update());
    i.outdoorMean = number(5, -30, 25, 0.5);
    i.outdoorSwing = number(6, 0.5, 30, 0.5);
    i.comfort = number(21, 5, 30, 0.1);
    i.setback = number(18, 5, 30, 0.1);
    i.from = h("input", { type: "time", value: "06:30", required: true });
    i.until = h("input", { type: "time", value: "22:00", required: true });
    i.days = number(3, 1, 31);
    i.learning = number(1, 0, 30);
    i.repeats = number(3, 1, 10);
    i.jobs = number(Math.max(1, Math.min(2, Math.floor(options.processors / 2))), 1, options.processors);
    i.debug = h("input", { type: "checkbox" });
    i.name = h("input", { type: "text", maxLength: 250, placeholder: "Named after the thermostats if left empty" });
    const buildingField = field("Building", i.building, " ");
    const heatingField = field("Heating", i.heating, " ");
    const update = () => {
      const own = i.room.value !== "";
      buildingField.hidden = heatingField.hidden = own;
      buildingField.style.display = heatingField.style.display = own ? "none" : "";
      const allowed = options.combinations.filter(([b]) => b === i.building.value).map(([, heating]) => heating);
      const heating = i.heating.value || "boiler_radiator";
      i.heating.replaceChildren(...options.heating.filter((item) => allowed.includes(item.id)).map((item) => h("option", { value: item.id }, item.name)));
      i.heating.value = allowed.includes(heating) ? heating : allowed[0];
      buildingField.lastChild.textContent = options.buildings.find((b) => b.id === i.building.value).description;
      heatingField.lastChild.textContent = options.heating.find((item) => item.id === i.heating.value).description;
    };
    this.thermostats = h("div");
    this.formError = h("div", { className: "message error", hidden: true, role: "alert" });
    this.startButton = h("button", { className: "main", type: "submit" }, "Start comparison");
    const copied = options.existing.map((item) => [`existing:${item.id}`, item.problem ? `${item.name} (cannot be copied)` : item.name]);
    const adder = select([["", "Add a thermostat…"]], "", () => { if (adder.value) this.addThermostat(adder.value); adder.value = ""; });
    adder.setAttribute("aria-label", "Add a thermostat");
    adder.append(h("optgroup", { label: "Default settings" }, options.templates.map((item) => h("option", { value: `template:${item.id}` }, item.name))));
    if (copied.length) adder.append(h("optgroup", { label: "Copy one of yours" }, copied.map(([id, name]) => h("option", { value: id }, name))));
    this.adder = adder;
    this.form.replaceChildren(
      h("h2", {}, "New comparison"),
      h("p", { className: "quiet" }, "Each thermostat runs in its own temporary Home Assistant with a simulated room, much faster than real time. Your own thermostats and heating are not touched."),
      h("form", { onsubmit: (event) => { event.preventDefault(); this.submit(); } },
        h("h3", {}, "Room"),
        h("div", { className: "fields" }, field("Room", i.room), buildingField, heatingField,
          field("Average outdoor temperature (°C)", i.outdoorMean), field("Day to night difference (°C)", i.outdoorSwing)),
        h("h3", {}, "Target temperature"),
        h("div", { className: "fields" }, field("Warm (°C)", i.comfort), field("Reduced (°C)", i.setback), field("Warm from", i.from), field("Warm until", i.until)),
        h("h3", {}, "Thermostats"),
        this.thermostats, adder,
        h("h3", {}, "Length"),
        h("div", { className: "fields" }, field("Days", i.days), field("Learning days", i.learning, "Left out of the scores. A learning thermostat needs about 5 with underfloor heating."),
          field("Repeats", i.repeats, "Shows how much results vary by chance"),
          field("Runs at once", i.jobs, `Each needs about 250 MB of memory. This computer has ${options.processors} processor threads.`),
          field("Name", i.name)),
        h("label", { className: "check" }, i.debug, h("span", {}, "Record debug output",
          h("small", {}, "Everything each thermostat published and logged, including SmartPI's diagnostics. Allow about 4 MB for each simulated day of each run."))),
        this.formError,
        h("p", { style: "margin:16px 0 0" }, this.startButton)),
    );
    update();
    this.addThermostat("template:generic");
    const best = options.templates.at(-1);
    if (best.id !== "generic") this.addThermostat(`template:${best.id}`);
    this.showProgress();
  }

  addThermostat(key) {
    const [source, id] = [key.slice(0, key.indexOf(":")), key.slice(key.indexOf(":") + 1)];
    const item = this.options[source === "template" ? "templates" : "existing"].find((other) => other.id === id);
    if (item.problem) {
      this.showError(`${item.name} cannot be copied. ${item.problem}`);
      return;
    }
    if (this.chosen.length >= this.options.max_thermostats) {
      this.showError(`At most ${this.options.max_thermostats} thermostats can be compared at once.`);
      return;
    }
    this.showError();
    const names = this.chosen.map((other) => other.name.value);
    let name = item.name, copy = 2;
    while (names.includes(name)) name = `${item.name} (${copy++})`;
    const chosen = { source, id, name: h("input", { type: "text", value: name, maxLength: 60, required: true, "aria-label": "Name in the results" }), roles: {} };
    chosen.changes = h("textarea", { placeholder: "cold_tolerance: 0.1", spellcheck: false, "aria-label": "Changed settings" });
    chosen.element = h("div", { className: "thermostat" },
      h("div", { className: "row" }, h("div", { className: "grow" }, chosen.name),
        h("button", { type: "button", onclick: () => { chosen.element.remove(); this.chosen = this.chosen.filter((other) => other !== chosen); } }, "Remove")),
      item.entities ? h("details", {}, h("summary", {}, "Entities"),
        h("small", {}, "What each of its entities stands for in the simulated room. Learned values are not copied, so it starts fresh."),
        h("div", { className: "fields" }, item.entities.map((entity) => {
          const role = select(Object.entries(ROLES), entity.role, () => { chosen.roles[entity.entity_id] = role.value; });
          return field(entity.entity_id, role, entity.setting);
        }))) : null,
      h("details", {}, h("summary", {}, "Change settings"),
        h("small", {}, "One setting on each line, as name: value. Add the same thermostat twice to compare settings."),
        chosen.changes,
        item.settings ? h("details", {}, h("summary", {}, "Current settings"), h("small", { style: "white-space:pre-wrap" }, Object.entries(item.settings).map(([k, v]) => `${k}: ${v}`).join("\n"))) : null),
    );
    this.chosen.push(chosen);
    this.thermostats.append(chosen.element);
  }

  showError(text) { this.formError.hidden = !text; this.formError.textContent = text || ""; }

  async submit() {
    const i = this.inputs;
    if (!this.chosen.length) { this.showError("Add at least one thermostat."); return; }
    const names = this.chosen.map((item) => item.name.value.trim());
    const place = i.room.value ? i.room.selectedOptions[0].textContent : i.building.selectedOptions[0].textContent;
    const request = {
      name: i.name.value.trim() || `${names.join(" / ")}, ${place}`.slice(0, 250),
      room: i.room.value ? { entry_id: i.room.value } : { building: i.building.value, heating: i.heating.value },
      thermostats: this.chosen.map((item, index) => ({ name: names[index], source: item.source, id: item.id, roles: item.roles, changes: item.changes.value })),
      comfort: Number(i.comfort.value), setback: Number(i.setback.value), warm_from: i.from.value, warm_until: i.until.value,
      outdoor_mean: Number(i.outdoorMean.value), outdoor_swing: Number(i.outdoorSwing.value),
      days: Number(i.days.value), learning_days: Number(i.learning.value), repeats: Number(i.repeats.value), jobs: Number(i.jobs.value), debug: i.debug.checked,
    };
    this.showError();
    this.startButton.disabled = true;
    try {
      await this.call("start", { request });
      this.progress.scrollIntoView({ behavior: "smooth", block: "start" });
    } catch (error) {
      this.showError(error.message);
      this.showProgress();
    }
  }

  // ---- Following and reading ----

  showProgress() {
    const run = this.runs.find((item) => item.status === "running");
    this.progress.hidden = !run;
    if (this.startButton) this.startButton.disabled = Boolean(run);
    if (!run) return;
    this.progress.replaceChildren(
      h("h2", {}, run.name),
      h("p", {}, run.done ? `${run.done} of ${run.total} runs finished` : `Starting ${run.total} ${run.total === 1 ? "run" : "runs"}`),
      h("progress", { max: run.total, value: run.done, "aria-label": "Runs finished" }),
      h("p", { style: "margin:12px 0 0" }, h("button", { onclick: () => this.call("cancel") }, "Stop")),
    );
  }

  showList() {
    const past = this.runs.filter((run) => run.status !== "running");
    fill(this.list,
      h("h2", {}, "Results"),
      past.length ? null : h("p", { className: "quiet" }, "Finished comparisons appear here."),
      ...past.map((run) => h("div", { className: "run" },
        h("button", { className: "open", "aria-current": String(run.id === this.selected), onclick: () => this.open(run.id) },
          run.name, h("br"), h("small", {}, `${new Date(run.created).toLocaleString(this._hass.locale?.language)} · ${STATUS[run.status]}`)),
        h("button", { "aria-label": `Delete ${run.name}`, onclick: () => { if (confirm(`Delete “${run.name}”?`)) this.call("delete", { run_id: run.id }); } }, "Delete"))),
    );
  }

  async open(id) {
    this.selected = id;
    this.series = null;
    this.day = "";
    this.showList();
    if (this.runs.find((run) => run.id === id).status === "done") {
      let series = null;
      try { series = await this.call("series", { run_id: id }); } catch { /* shown without charts */ }
      if (this.selected !== id) return; // another result was opened meanwhile
      this.series = series;
    }
    this.showResult();
    this.result.scrollIntoView({ behavior: "smooth", block: "start" });
  }

  showResult() {
    const run = this.runs.find((item) => item.id === this.selected);
    if (!run) return;
    this.charts.forEach((chart) => chart.observer.disconnect());
    this.charts = [];
    this.result.hidden = false;
    const palette = SERIES[this.dark ? "dark" : "light"];
    const colors = Object.fromEntries(run.request.thermostats.map((item, index) => [item.name.trim(), palette[index]]));
    fill(this.result,
      h("h2", {}, run.name),
      run.error ? h("div", { className: "message error" }, run.error) : null,
      run.status === "cancelled" ? h("p", {}, "This comparison was stopped before it finished.") : null,
      run.debug_bytes ? h("p", {}, h("button", { onclick: () => this.download(run) }, `Download debug output (${(run.debug_bytes / 1e6).toFixed(1)} MB)`)) : null,
      ...run.warnings.map((text) => h("div", { className: "message" }, text)),
      ...(run.summary ? [this.scoreTable(run, colors), h("p", { className: "quiet", style: "margin-top:12px" }, this.explain(run))] : []),
      ...(this.series ? this.chartParts(run, colors) : []),
    );
  }

  async download(run) {
    const { path } = await this._hass.callWS({ type: "auth/sign_path", path: `/api/${DOMAIN}/runs/${run.id}/debug` });
    const link = h("a", { href: path, download: "" });
    this.result.append(link);
    link.click();
    link.remove();
  }

  explain(run) {
    const { days, learning_days: learning, repeats } = run.request;
    const scored = learning ? `Scored after ${learning} of ${days} days.` : `Scored over ${days} ${days === 1 ? "day" : "days"}.`;
    return repeats > 1
      ? `${scored} Averages of ${repeats} repeats, with the lowest and highest below. If two ranges overlap, the difference may be chance.`
      : `${scored} With one run each, small differences may be chance.`;
  }

  scoreTable(run, colors) {
    return h("div", { className: "scroll" }, h("table", {},
      h("thead", {}, h("tr", {}, h("th", { scope: "col" }, "Thermostat"), SCORES.map(([, title, unit]) => h("th", { scope: "col" }, unit ? `${title} (${unit})` : title)))),
      h("tbody", {}, Object.entries(run.summary).map(([name, scores]) => h("tr", {},
        h("td", {}, h("span", { className: "key", style: `background:${colors[name]}` }), name),
        SCORES.map(([key, , , places]) => {
          const value = scores[key];
          if (!value) return h("td", {}, "–");
          return h("td", {}, value.mean.toFixed(places), scores.runs > 1 ? h("small", {}, `${value.min.toFixed(places)} to ${value.max.toFixed(places)}`) : null);
        }))))));
  }

  chartParts(run, colors) {
    const total = run.request.days * 24;
    const [from, to] = this.day === "" ? [0, total] : [Number(this.day) * 24, Number(this.day) * 24 + 24];
    const common = { series: this.series, colors, from, to };
    const room = new Chart({ ...common, column: 2, target: true, unit: "°C", places: 1, height: 280, label: "Room temperature over time" });
    const heat = new Chart({ ...common, column: 3, unit: "W", places: 0, height: 180, label: "Heat to the room over time" });
    this.charts.push(room, heat);
    const legend = h("div", { className: "legend" },
      Object.keys(this.series).map((name) => h("span", {}, h("span", { className: "key", style: `background:${colors[name]}` }), name)),
      h("span", {}, h("span", { className: "key target" }), "Target"));
    const period = select([["", "All days"], ...Array.from({ length: run.request.days }, (_, day) => [String(day), `Day ${day + 1}`])], this.day, () => { this.day = period.value; this.showResult(); });
    return [
      run.request.days > 1 ? h("div", { style: "max-width:200px" }, field("Show", period)) : null,
      h("h3", {}, "Room temperature (°C)"), legend, room.root,
      h("h3", {}, "Heat to the room (W)"), heat.root,
      h("p", { className: "quiet", style: "margin:8px 0 0" }, "The charts show the first repeat."),
    ].filter(Boolean);
  }
}

if (!customElements.get("heating-simulator-panel")) customElements.define("heating-simulator-panel", HeatingSimulatorPanel);
