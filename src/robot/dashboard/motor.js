import {
	constraints,
	currentTrip,
	historyPoint,
	motorChart,
	responseBlock,
} from "./motor-chart.js";
import { sharedSettings } from "./motor-settings.js";
import { stopRecorder } from "./motor-trace.js";

const el = (id) => document.getElementById(id);
// Some mobile browsers shrink only the visual viewport for the keyboard.
const viewport = window.visualViewport;
if (viewport) {
	const main = document.querySelector("main");
	const fitControls = () => {
		if (viewport.scale !== 1 || viewport.height >= window.innerHeight) {
			main.style.removeProperty("--viewport-height");
			main.style.removeProperty("--viewport-top");
			return;
		}
		main.style.setProperty("--viewport-height", `${viewport.height}px`);
		main.style.setProperty("--viewport-top", `${viewport.offsetTop}px`);
	};
	viewport.addEventListener("resize", fitControls);
	viewport.addEventListener("scroll", fitControls);
	fitControls();
}
const hold = el("hold");
const recorder = stopRecorder();
const modes = [...document.querySelectorAll("[data-mode]")];
const motionPid = ["vp", "vi", "vd", "pp"];
let ladrc = true,
	governed = true;
const goals = [100, 0.25, 1];
let loading = true;
let mode = 1,
	token = "",
	seq = 0,
	connection,
	watchdog,
	last,
	historyRows = [];
let runCommand,
	holdWarning = "",
	previousRun,
	heldBy = null,
	pending = "",
	ackTimer,
	lastKeep,
	confirmed = false;
const labels = {
	idle: "Gates off",
	test: "Checking · gates off",
	offsets: "Measuring offsets",
	drive: "Driving",
	stopping: "Stopping",
	fault: "Fault",
};
function message(text, error = false) {
	el("notice").textContent = text;
	el("notice").className = error ? "error" : "";
}
function update() {
	const state = last?.state;
	const held = heldBy !== null;
	const idle = state === "idle" && !pending && !held;
	el("state").textContent = token
		? labels[state] || "Waiting for USB"
		: "Disconnected";
	el("state").dataset.tone = !state
		? ""
		: state === "fault"
			? "bad"
			: state === "idle"
				? "good"
				: "hot";
	el("connect").textContent = token ? "Disconnect" : "Connect server USB";
	el("config").disabled = loading || (!!token && !idle);
	el("test").disabled = !(idle && last.ready);
	el("test").textContent = last?.checked ? "Recheck" : "Check";
	el("test").title = `${el("test").textContent} with gates off`;
	el("test").setAttribute("aria-label", el("test").title);
	hold.disabled =
		!held && !(idle && last.checked && last.ready && motionReady());
	hold.toggleAttribute("data-held", held);
	el("hold-label").textContent = held ? "Release to stop" : "Hold to run";
	el("stop").disabled = !token || state === "fault";
	const physical = state === "drive" || state === "stopping";
	el("envelope").hidden = !(last?.version >= 7);
	if (!el("envelope").hidden) {
		el("envelope").textContent =
			`Excess I²t · ${(last.exposure_permille / 10).toFixed(1)}%` +
			(physical
				? `   ·   q headroom ${last.headroom_mv} mV   ·   ${constraints(last.constraints)}`
				: "");
	}
	el("disturbance").hidden = !ladrc || state !== "drive" || !mode;
	if (!el("disturbance").hidden)
		el("disturbance").textContent =
			`Estimated disturbance · ${(last.disturbance_mrad_s2 / 1000).toFixed(3)} rad/s² at output`;
	el("axis-report").hidden = !(last?.version >= 3) || !physical;
	if (!el("axis-report").hidden) {
		el("axis-report").textContent =
			`PI output · q ${(last.vq_mv / 1000).toFixed(3)} V · d ${(last.vd_mv / 1000).toFixed(3)} V · ${last.version >= 5 ? "warning thresholds" : "tracking limits"} q ${last.qe} / d ${last.de} mA`;
	}
	voltageBudget(idle);
	for (const [id, value] of Object.entries({
		pos: last && (last.position / 1000).toFixed(2),
		speed: last && (last.speed / 1000).toFixed(2),
		amps: physical && last.q,
		direct: physical && `${last.d} mA`,
		rotor: last && `${((last.rotor * 360) / 16384).toFixed(2)}°`,
		volts: last && busVoltage(last.bus),
		work: last && `${(last.work / 168).toFixed(1)} / 50 µs`,
	}))
		el(id).textContent = value === false || value == null ? "—" : value;
}
// Warning rows follow the firmware bit order, including hidden newer bits.
const warningRows = [...document.querySelectorAll("#advisories dl div")];
const trips = new Map();
function indexTrips() {
	trips.clear();
	for (const term of document.querySelectorAll("#protections dt")) {
		if (term.closest("[hidden]") || term.closest("#advisories")) continue;
		for (const code of term.textContent.split(" · ")) {
			if (/^[A-Z0-9_]+$/.test(code)) trips.set(code, term.parentElement);
		}
	}
}
function warnings(bits) {
	const box = el("warning");
	if (+box.dataset.bits === bits) return;
	box.dataset.bits = bits;
	const active = warningRows.filter((row, i) =>
		row.classList.toggle("warn", !!(bits & (1 << i))),
	);
	box.hidden = !bits;
	box.textContent = bits
		? `Warning · ${active.map((row) => row.firstElementChild.textContent).join(" · ")}`
		: "";
}
function busVoltage(counts) {
	return `${((counts * 3.3 * 19) / 4095).toFixed(2)} V`;
}
function clearFault() {
	chart.closest("article").classList.remove("no-history");
	document.querySelector("#protections .trip")?.classList.remove("trip");
	el("snapshot").hidden = true;
	el("live").hidden = false;
	el("telemetry").textContent = "Live telemetry";
}
function showFault(sample) {
	chart.closest("article").classList.toggle("no-history", !historyRows.length);
	const row = trips.get(sample.fault);
	if (row) {
		row.classList.add("trip");
		row.closest("details").open = true;
	}
	el("telemetry").textContent = "Telemetry at fault";
	// Tracking and decay are evaluated after computing d/q for the
	// failing cycle. Other faults can precede the current calculation.
	if (!currentTrip(sample)) return;
	if (sample.version >= 3 && sample.version < 5)
		el("tracking-rule").textContent =
			`Absolute q error above ${sample.qe} mA or absolute d current above ${sample.de} mA`;
	const error = sample.target - sample.q;
	el("live").hidden = true;
	el("trip-name").textContent =
		`${sample.fault} · q error ${error > 0 ? "+" : ""}${error} mA · Trip details`;
	const decay = sample.fault === "DECAY";
	const sum = Math.abs(sample.q) + Math.abs(sample.d);
	el("trip-sum").textContent = `${sum} mA`;
	el("trip-gate").textContent = sample.gate_off
		? "Off marker received"
		: "Off unconfirmed";
	el("trip-clipped").textContent =
		sample.version < 3
			? "Unavailable"
			: sample.warnings & 64
				? "Seen during run"
				: "None reported";
	el("trip-axis").textContent =
		sample.version >= 3
			? `PI output · q ${sample.vq_mv} mV / d ${sample.vd_mv} mV · ${sample.version >= 5 ? "Warning thresholds" : "Tracking limits"} q ${sample.qe} / d ${sample.de} mA`
			: "";
	el("trip-rule").textContent = decay
		? "Stop needed zero demand and |d| + |q| below 150 mA for 40 consecutive cycles within 30 ms. The final reading alone cannot show the streak."
		: "q error = requested − measured. Both axes share a 200-cycle timer. The code identifies the axes outside tolerance on the final sample.";
	if (sample.version >= 5) {
		el("trip-rule").textContent =
			`The readings are from the final cycle. ${row?.lastElementChild.textContent ?? ""}`;
		el("trip-name").textContent = `${sample.fault} · Final cycle`;
	} else if (decay)
		el("trip-name").textContent = `DECAY · ${sum} mA combined at shutdown`;
	el("snapshot").open = true;
	el("trip-window").textContent = responseBlock(sample);
	el("trip-window").hidden = !el("trip-window").textContent;
	el("trip-target").textContent = `${sample.target} mA`;
	el("trip-q").textContent = `${sample.q} mA`;
	el("q-error").textContent = `${error > 0 ? "+" : ""}${error} mA`;
	el("trip-d").textContent = `${sample.d} mA`;
	el("trip-speed").textContent = `${(sample.speed / 1000).toFixed(3)} rpm`;
	el("trip-bus").textContent = busVoltage(sample.bus);
	el("snapshot").hidden = false;
}
let adjustable = true;
const percentVoltages = new Set();
function selectFirmware({ version, recorder: recording }) {
	ladrc = version >= 6;
	governed = version >= 7;
	const rust = version === 8;
	el("observer").readOnly = rust;
	if (rust) el("observer").value = "10";
	for (const row of document.querySelectorAll("[data-rust]"))
		row.hidden = !rust;
	for (const row of document.querySelectorAll("[data-servo]"))
		row.hidden = rust;
	for (const group of document.querySelectorAll("[data-v7]"))
		group.hidden = !governed;
	adjustable = version >= 3;
	el("threshold-label").textContent =
		version >= 5 ? "Warnings · mA" : "Tolerance · mA";
	el("firmware").textContent = rust
		? "Rust · 20 kHz / 1 kHz"
		: `SERVO${version}`;
	el("firmware").title = adjustable
		? `${el("firmware").textContent} · ${recording ? "20 kHz recorder" : "50 Hz reports only"}`
		: "SERVO2 · Install SERVO3 for adjustable limits";
	el("vp").max = version >= 4 ? "10" : "0.5";
	el("p-range").textContent =
		version >= 4
			? "Velocity P range 0.01–10. High gains can oscillate even at low speed."
			: "Velocity P range 0.01–0.5. Higher gains require SERVO4.";
	el("power-method").textContent = rust
		? "Estimated from sampled d/q current and PI voltage."
		: version >= 4
			? "From PWM duty and measured phase currents averaged over each report interval."
			: version === 3
				? "Approximation from sampled d/q voltage and current. SERVO4 averages every PWM cycle."
				: "DC input estimates require SERVO3 or later.";
	for (const group of document.querySelectorAll("[data-v3]")) {
		group.hidden = !adjustable;
		for (const input of group.querySelectorAll("input"))
			input.disabled = !adjustable;
	}
	for (const group of document.querySelectorAll("[data-v5]"))
		group.hidden = version < 5;
	for (const group of document.querySelectorAll("[data-legacy]"))
		group.hidden = version >= 5;
	el("legacy-tracking").hidden = !adjustable || version >= 5;
	indexTrips();
	el("q-label").textContent = adjustable ? "q voltage · V" : "Axis voltage · V";
	el("mv").max = adjustable ? "5.56" : "3";
	el("tracking-rule").textContent = adjustable
		? "Absolute q error or d current above the selected tolerance"
		: "Absolute q error above 160 mA or absolute d current above 180 mA";
	el("voltage-rule").textContent = adjustable
		? "Either axis exceeds its effective limit. The controller scales the selected voltages together to keep the shunt sampling window clear."
		: "Either axis exceeds the selected limit (0.10–3 V).";
	el("swing-rule").textContent = adjustable
		? "780/4,200 of the measured bus voltage from midpoint."
		: "3.75 V from midpoint.";
	el("position-rule").textContent = adjustable
		? "reaches the selected travel stop (0.1–360°)."
		: "exceeds 3,640 rotor counts (about 10° at the output).";
	el("position-command").textContent = adjustable
		? "inside the travel stop."
		: "within ±6°.";
	limits();
}
// A slider and its exact field edit one setting. Only physical units go on the wire.
const maxCurrent = +el("ma").max;
const motionSliders = ["mrpm", "accel", "travel"];
function showBounds(id, extra = "", slider) {
	const field = el(id);
	const host = field.closest(".control") || field.labels[0];
	let hint = host.querySelector(".bounds");
	if (!hint) {
		hint = document.createElement("span");
		hint.className = "bounds";
		hint.id = `${id}-bounds`;
		host.append(hint);
		field.setAttribute("aria-describedby", hint.id);
	}
	const text = `${+field.min} to ${+field.max}${extra}`;
	if (hint.textContent !== text) hint.textContent = text;
	if (slider) {
		slider.setAttribute("aria-describedby", hint.id);
		const level =
			(slider.valueAsNumber - +slider.min) / (+slider.max - +slider.min);
		slider.parentElement.style.setProperty(
			"--level",
			`${100 * (Number.isFinite(level) ? level : 0.5)}%`,
		);
	}
}
function physicalSlider(id, slider) {
	const field = el(id);
	slider.min = field.min;
	slider.max = field.max;
	slider.step = field.step;
	slider.value = field.value;
	if (id === "target")
		slider.setAttribute("aria-label", field.labels[0].textContent);
	const suffix =
		id === "target" && mode === 0 ? percentHint(field, maxCurrent) : "";
	slider.setAttribute("aria-valuetext", `${slider.value}${suffix}`);
	showBounds(id, suffix, slider);
}
function percentHint(field, full) {
	return Number.isFinite(field.valueAsNumber)
		? ` · ${Number(((100 * field.valueAsNumber) / full).toFixed(2))}%`
		: "";
}
function percentSlider(id, full, follow = false) {
	const field = el(id);
	const slider = el(`${id}-pct`);
	slider.min = (100 * Number(field.min)) / full;
	if (follow) {
		const units = id === "ma" ? 1 : 1000;
		field.value =
			Math.round((slider.valueAsNumber * full * units) / 100) / units;
	} else {
		slider.value = (100 * field.valueAsNumber) / full;
	}
	const suffix = percentHint(field, full);
	slider.setAttribute(
		"aria-valuetext",
		`${Number(slider.valueAsNumber.toFixed(2))}%`,
	);
	showBounds(id, slider.disabled ? "" : suffix, slider);
}
function voltageBudget(idle) {
	if (!last || !Number.isFinite(last.bus) || last.bus <= 0) {
		el("budget").textContent = "Connect to read the voltage range.";
		el("scaled").hidden = true;
		for (const id of ["mv", "md"]) percentSlider(id, +el(id).max);
		return;
	}
	const volts = (last.bus * 3.3 * 19) / 4095;
	// SERVO3 and later reserve one timer count for rounding. SERVO2 instead
	// enforces the same fixed 3 V limit independently on both axes.
	const radius = (volts * 779 * 2) / (4200 * Math.sqrt(3));
	const cap = +el("mv").max;
	const full = adjustable ? Math.min(cap, radius) : cap;
	if (idle) {
		for (const id of adjustable ? ["mv", "md"] : ["mv"]) {
			el(`${id}-pct`).disabled = false;
			percentSlider(id, full, percentVoltages.has(id));
		}
	}
	const label = `100% = ${full.toFixed(2)} V ${adjustable ? "combined" : "per axis"} · ${volts.toFixed(2)} V bus`;
	const q = el("mv").valueAsNumber;
	const d = el("md").valueAsNumber;
	if (!adjustable || !Number.isFinite(q + d)) {
		el("scaled").hidden = true;
		el("budget").textContent = label;
		return;
	}
	const scale = Math.min(1, radius / Math.hypot(q, d));
	el("scaled").hidden = scale >= 1;
	if (scale < 1) {
		el("scaled").textContent =
			`Scaled · q ${(q * scale).toFixed(2)} / d ${(d * scale).toFixed(2)} V`;
	}
	el("budget").textContent =
		`${label}. Effective q ${(q * scale).toFixed(3)} V / d ${(d * scale).toFixed(3)} V${scale < 1 ? " (scaled together)" : ""}. Percentage edits follow the bus until Run.`;
}
function previewP() {
	const box = el("p-preview");
	box.hidden = ladrc || mode !== 1;
	const gain = el("vp").valueAsNumber;
	const rpm = el("target").valueAsNumber;
	const limit = el("ma").valueAsNumber;
	if (
		mode !== 1 ||
		![gain, rpm, limit].every(Number.isFinite) ||
		gain <= 0 ||
		limit <= 0
	) {
		box.textContent = "";
		return;
	}
	// SimpleFOC uses rotor rad/s, while the UI commands gearbox output rpm.
	const maPerRpm = gain * ((2 * Math.PI * 8) / 60) * 1000;
	const demand = Math.abs(rpm) * maPerRpm;
	const limited = demand >= limit;
	box.dataset.limited = String(limited);
	box.textContent = limited
		? `P alone reaches the ${limit} mA limit at ${Number((limit / maPerRpm).toPrecision(3))} rpm error.`
		: `At rest with the full target, P alone requests ${Math.round(demand)} mA in magnitude.`;
}
function motionReady() {
	return (
		!ladrc ||
		!mode ||
		(el("b0").value !== "" &&
			["b0", "response", "observer"].every((id) => el(id).validity.valid))
	);
}
function motionFields() {
	el("sustained-limit").hidden =
		el("sustain-help").hidden =
		el("sustain").disabled =
			!governed;
	el("sustain").max = el("ma").value;
	if (+el("sustain").value > +el("ma").value && el("ma").validity.valid)
		el("sustain").value = el("ma").value;
	el("peak-baseline").hidden =
		el("sustain").valueAsNumber !== el("ma").valueAsNumber;
	showBounds("sustain");
	const active = ladrc && mode !== 0;
	if (el("observer").readOnly) el("observer").value = "10";
	el("response").min =
		el("observer").readOnly && active ? (mode === 2 ? 186 : 125) : 100;
	el("gain-title").textContent = active
		? "Mechanical LADRC · current PI"
		: ladrc
			? "Current PI"
			: "PID gains";
	el("p-range").hidden = ladrc;
	for (const id of [...motionPid, "response", "observer", "b0"]) {
		const field = el(id);
		field.disabled = motionPid.includes(id) ? ladrc : !active;
		field.labels[0].hidden = field.disabled;
	}
	const help = el("ladrc-help");
	help.hidden = !active;
	if (!active) return;
	const min = Math.ceil(
		(mode === 2 ? 1858 : 1246) / (+el("response").value || 2000),
	);
	el("observer").min = Math.max(2, min);
	help.textContent = el("observer").readOnly
		? `Rust uses a 10 Hz observer. Set response to at least ${el("response").min} ms. Enter output acceleration per amp for this connection only.`
		: `Response is the ideal 2% settling time. Use at least ${el("observer").min} Hz. Enter output acceleration per amp for this connection only.`;
}
function limits() {
	motionFields();
	el("speed-limit").hidden = mode === 1;
	el("mrpm").disabled = mode === 1;
	el("ramp-limit").hidden = !adjustable || mode !== 1;
	el("travel-limit").hidden = !adjustable || mode !== 2;
	el("accel").disabled = el("ramp-limit").hidden;
	el("travel").disabled = el("travel-limit").hidden;
	el("motion-help").hidden = !adjustable || mode === 0;
	el("motion-help").textContent =
		mode === 1
			? "Velocity ramp · 0.1–60 output rpm/s."
			: "Travel stop · 0.1–360° from start. Leave room for overshoot beyond the target.";
	const position = adjustable
		? Math.max(0, Math.round(+el("travel").value * 100) - 1) / 100
		: 6;
	const range = [+el("ma").value, +el("mrpm").max, position][mode];
	el("target").max = range;
	el("target").min = -range;
	el("target").step = mode === 0 ? 1 : 0.01;
	el("unit").textContent = [
		"q current · mA",
		"Target · rpm",
		"Relative move · °",
	][mode];
	physicalSlider("target", el("slider"));
	for (const id of motionSliders) physicalSlider(id, el(`${id}-slider`));
	for (const id of [
		"qe",
		"de",
		"cp",
		"ci",
		...motionPid,
		"response",
		"observer",
		"b0",
	])
		showBounds(id);
	previewP();
}
el("vp").oninput = previewP;
el("sustain").oninput = motionFields;
for (const id of ["response", "observer", "b0"])
	el(id).oninput = () => {
		limits();
		update();
	};
function setMode(value) {
	mode = value;
	for (const btn of modes)
		btn.setAttribute("aria-pressed", String(+btn.dataset.mode === mode));
	el("target").value = goals[mode];
	limits();
	update();
}
for (const b of modes)
	b.onclick = () => {
		if (el("target").validity.valid) goals[mode] = el("target").valueAsNumber;
		setMode(+b.dataset.mode);
		preferences.edit();
	};
for (const id of ["target", ...motionSliders]) {
	const slider = el(id === "target" ? "slider" : `${id}-slider`);
	slider.oninput = () => {
		el(id).value = slider.value;
		limits();
	};
	el(id).oninput = limits;
}
el("ma-pct").oninput = () => {
	percentSlider("ma", maxCurrent, true);
	limits();
};
el("ma").oninput = () => {
	percentSlider("ma", maxCurrent);
	limits();
};
for (const id of ["mv", "md"]) {
	el(id).oninput = () => {
		percentVoltages.delete(id);
		voltageBudget(true);
	};
	el(`${id}-pct`).oninput = () => {
		percentVoltages.add(id);
		voltageBudget(true);
	};
}
percentSlider("ma", maxCurrent);
limits();
const scales = {
	ma: 1,
	sustain: 1,
	mrpm: 1000,
	mv: 1000,
	cp: 1000,
	ci: 1,
	vp: 1000,
	vi: 1000,
	vd: 1000000,
	pp: 1,
	observer: 1,
	response: 1,
	md: 1000,
	qe: 1,
	de: 1,
	travel: 1000,
	accel: 1000,
};
function fields() {
	return Object.fromEntries(
		Object.entries(scales).map(([key, scale]) => [
			key,
			Math.round(el(key).valueAsNumber * scale),
		]),
	);
}
function config() {
	const values = {
		...fields(),
		mode,
		ms: 0,
		goal: Math.round(+el("target").value * (mode ? 1000 : 1)),
	};
	if (!governed) delete values.sustain;
	if (mode === 1) values.mrpm = Math.round(+el("mrpm").max * 1000);
	if (mode !== 2) values.travel = 10000;
	if (mode !== 1) values.accel = 5968;
	if (ladrc) {
		for (const key of motionPid) delete values[key];
		values.b0 = mode ? Math.round(el("b0").valueAsNumber * 100) : 0;
		if (!mode) {
			values.response = 500;
			values.observer = 10;
		}
	} else {
		delete values.response;
		delete values.observer;
	}
	if (!adjustable)
		for (const key of ["md", "qe", "de", "travel", "accel"]) delete values[key];
	return values;
}
function preferencesSnapshot() {
	const idle = el("idle-ma");
	if (!idle.validity.valid || el("config").querySelector("input:invalid"))
		return null;
	const values = fields();
	if (!Object.values(values).every(Number.isFinite)) return null;
	const targets = goals.map((goal, i) => Math.round(goal * (i ? 1000 : 1)));
	targets[mode] = config().goal;
	// A lowered limit can invalidate a target remembered in an inactive tab.
	if (mode !== 0 && Math.abs(targets[0]) > values.ma) targets[0] = goals[0] = 0;
	if (mode !== 2 && Math.abs(targets[2]) >= values.travel)
		targets[2] = goals[2] = 0;
	return {
		...values,
		mode,
		goals: targets,
		idle_ma: idle.value === "" ? null : idle.valueAsNumber,
	};
}
function restorePreferences(data) {
	for (const [name, scale] of Object.entries(scales))
		if (name in data) el(name).value = data[name] / scale;
	for (const [i, value] of data.goals.entries())
		goals[i] = value / (i ? 1000 : 1);
	el("idle-ma").value = data.idle_ma ?? "";
	percentSlider("ma", maxCurrent);
	setMode(data.mode);
}
const preferences = sharedSettings(
	preferencesSnapshot,
	restorePreferences,
	(text, error) => {
		el("saved").textContent = error ? "" : text;
		el("save-error").textContent = error ? text : "";
	},
);
el("config").addEventListener("input", (event) => {
	if (event.target.id !== "b0") preferences.edit();
});
el("idle-ma").addEventListener("input", preferences.edit);
window.addEventListener("pagehide", preferences.flush);
const chart = el("chart");
const plot = motorChart(chart);
function post(action, more = {}) {
	return fetch("/motor/session", {
		method: "POST",
		headers: { "Content-Type": "application/json" },
		body: JSON.stringify({
			action,
			seq: ++seq,
			token,
			tick: last?.tick,
			stream: true,
			...more,
		}),
		keepalive: action === "disconnect" || action === "stop",
		signal: action === "connect" ? connection.signal : AbortSignal.timeout(500),
	});
}
function closeLink(note) {
	clearTimeout(watchdog);
	clearTimeout(ackTimer);
	if (token) post("disconnect").catch(() => {});
	connection?.abort();
	connection = null;
	token = "";
	pending = "";
	last = null;
	el("b0").value = "";
	percentVoltages.clear();
	el("firmware").textContent = "";
	for (const id of ["mv-pct", "md-pct"]) el(id).disabled = true;
	heldBy = null;
	confirmed = false;
	warnings(0);
	el("connect").disabled = false;
	message(note || "Disconnected. Connect server USB to resume.", !!note);
	update();
}
function lost(reason) {
	closeLink(
		"Connection lost · " +
			reason +
			". Use the cutoff if shutdown is unconfirmed.",
	);
}
function consume(samples, notice) {
	// A latched controller repeats the fault until reset. Freeze its first report.
	if (last?.state === "fault") return;
	if (!last) {
		clearFault();
		selectFirmware(samples[0]);
	}
	for (const s of samples) {
		const dt = last ? ((s.tick - last.tick) >>> 0) / 20000 : 0;
		if (last && (!dt || dt > 10) && s.state !== "fault") continue;
		s.time = (last?.time || 0) + dt;
		if (s.state === "fault") {
			showFault(s);
			// Tracking and decay retain the current from the failing cycle.
			// Reconnecting to a latch cannot recover the run's time history.
			if (currentTrip(s) && last && dt > 0 && dt <= 10 && last.run === s.run)
				historyRows.push(historyPoint(s, last, runCommand));
			last = s;
			break;
		}
		historyRows.push(historyPoint(s, last, runCommand));
		last = s;
		if (
			(pending && s.state === "idle" && s.run !== previousRun) ||
			(pending === "test" && s.state === "test") ||
			(pending === "start" && ["offsets", "drive"].includes(s.state))
		)
			confirmed = true;
	}
	historyRows = historyRows.slice(-1550);
	if (!last) return;
	warnings(last.warnings);
	if (notice) holdWarning = notice;
	if (confirmed || last.state === "fault" || notice) clearTimeout(ackTimer);
	if (
		last.state === "fault" ||
		notice ||
		(confirmed && last.state === "idle")
	) {
		heldBy = null;
		pending = "";
		confirmed = false;
	}
	if (last.state === "fault") {
		message(
			`${last.fault} · Use the cutoff and inspect before resetting. ${trips.get(last.fault)?.lastElementChild.textContent || "Controller fault."}`,
			true,
		);
	} else if (holdWarning) {
		message(holdWarning + (last.state === "idle" ? " Gates off." : ""), true);
	} else if (last.state !== "idle") {
		message(
			last.state === "test"
				? "Checking loop timing with gates off."
				: heldBy !== null
					? `${labels[last.state]} · release to stop.`
					: "Stop requested. Check for gates off.",
		);
	} else if (!pending) {
		message(
			!last.ready
				? "Keep the shaft still until the controller is ready."
				: last.checked
					? motionReady()
						? "Hold the Run button or Space to move. Release to stop."
						: "Enter a valid output acceleration per amp and check LADRC settings."
					: "Keep the shaft still, then run the gate-off check.",
		);
	}
	// Send from fresh device reports, independent of rendering and POST
	// replies. Never renew from a timer, a cached frame or an idle poll.
	if (
		heldBy !== null &&
		confirmed &&
		["offsets", "drive"].includes(last.state) &&
		(lastKeep == null || (last.tick - lastKeep) >>> 0 >= 800)
	) {
		lastKeep = last.tick;
		send("keep", { run: last.run });
	}
	update();
	plot.update(historyRows, last.state === "fault");
}
async function send(action, more) {
	const owner = connection;
	const id = seq + 1;
	try {
		const res = await post(action, more);
		const data = await res.json();
		if (!res.ok || data.error) throw Error(data.error || "Command failed");
	} catch (e) {
		if (connection === owner && id === seq) lost(e.message);
	}
}
function heartbeat(owner, ms) {
	clearTimeout(watchdog);
	watchdog = setTimeout(() => {
		if (owner === connection) lost("No telemetry from the server");
	}, ms);
}
el("connect").onclick = async () => {
	if (connection) {
		closeLink();
		return;
	}
	const owner = new AbortController();
	connection = owner;
	el("connect").disabled = true;
	message("Connecting to server USB…");
	heartbeat(owner, 3000);
	try {
		const res = await post("connect");
		if (!res.ok)
			throw Error((await res.json()).error || "USB connection failed");
		const reader = res.body.getReader();
		const decoder = new TextDecoder();
		let buffer = "";
		while (owner === connection) {
			const { value, done } = await reader.read();
			if (owner !== connection) return;
			if (done) throw Error("Telemetry stream ended");
			buffer += decoder.decode(value, { stream: true });
			const frames = buffer.split("\n\n");
			buffer = frames.pop();
			const samples = [];
			let notice, capture;
			for (const frame of frames) {
				if (!frame.startsWith("data: ")) continue;
				const data = JSON.parse(frame.slice(6));
				if (data.error) throw Error(data.error);
				if (data.token) {
					holdWarning = "";
					token = data.token;
					runCommand = null;
					historyRows = [];
					recorder.clear();
					el("connect").blur();
					el("connect").disabled = false;
					message("Waiting for paired XDrive…");
					update();
					plot.reset();
				} else {
					samples.push(...data.samples);
					if (data.logWarning) el("log-warning").textContent = data.logWarning;
					notice ||= data.notice;
					capture = data.trace ?? capture;
				}
			}
			if (samples.length) {
				heartbeat(owner, 1000);
				consume(samples, notice);
				if (last && capture && capture.run === last.run && last.gate_off)
					recorder.show(capture, holdWarning);
				else if (last && !["idle", "fault"].includes(last.state))
					recorder.clear();
			}
		}
	} catch (e) {
		if (owner !== connection) return;
		if (token) lost(e.message);
		else closeLink(e.message);
	}
};
function begin(action, more) {
	recorder.clear();
	holdWarning = "";
	previousRun = last.run;
	pending = action;
	confirmed = false;
	lastKeep = null;
	message("Waiting for controller acknowledgement…");
	ackTimer = setTimeout(
		() => lost(`Controller did not acknowledge ${action}`),
		350,
	);
	update();
	send(action, more);
}
el("test").onclick = () => begin("test");
function run(source) {
	if (heldBy !== null || hold.disabled || document.hidden || !motionReady())
		return;
	for (const input of el("config").querySelectorAll("input")) {
		if (!input.checkValidity()) {
			input.reportValidity();
			return;
		}
	}
	plot.resume();
	heldBy = source;
	const settings = config();
	runCommand =
		adjustable && (settings.mode === 1 || governed) ? { ...settings } : null;
	begin("start", { settings });
}
function stop() {
	if (!token) return;
	clearTimeout(ackTimer);
	heldBy = null;
	pending = "";
	confirmed = false;
	message("Stop requested. Check for gates off.");
	update();
	send("stop");
}
el("stop").onclick = stop;
// Only the input that started a hold can sustain it. Switching inputs
// requires a fresh press after release, even if the other is still down.
function release() {
	if (heldBy !== null) stop();
}
hold.onpointerdown = (e) => {
	if (e.button !== 0 || !e.isPrimary || heldBy !== null) return;
	hold.setPointerCapture(e.pointerId);
	run(e.pointerId);
};
function releasePointer(e) {
	if (heldBy === e.pointerId) release();
}
hold.onpointerup =
	hold.onpointercancel =
	hold.onlostpointercapture =
		releasePointer;
hold.onpointermove = (e) => {
	if (!(e.buttons & 1)) releasePointer(e);
};
hold.onblur = release;
window.addEventListener("keydown", (e) => {
	if (
		e.defaultPrevented ||
		e.isComposing ||
		e.altKey ||
		e.ctrlKey ||
		e.metaKey ||
		e.shiftKey
	)
		return;
	const space = e.code === "Space" || e.key === " ";
	if (e.target === hold) {
		if (!space && e.key !== "Enter") return;
	} else if (!space || e.target !== document.body) return;
	// Disabling Run during shutdown moves focus back to the page. Consume
	// Space there even while unavailable, without queuing a future run.
	e.preventDefault();
	if (hold.disabled || e.repeat || heldBy !== null) return;
	hold.focus({ preventScroll: true });
	run(space ? "Space" : "Enter");
});
window.addEventListener("keyup", (e) => {
	const key = e.code === "Space" || e.key === " " ? "Space" : e.key;
	if (heldBy === key) release();
});
window.addEventListener("blur", release);
document.addEventListener("visibilitychange", () => {
	if (document.hidden) release();
});
window.addEventListener("pagehide", () => {
	if (connection) closeLink();
});
el("connect").disabled = el("idle-ma").disabled = true;
update();
preferences.load().finally(() => {
	loading = false;
	el("connect").disabled = el("idle-ma").disabled = false;
	update();
});
