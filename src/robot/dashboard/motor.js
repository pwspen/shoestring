import {
	constraints,
	currentTrip,
	historyPoint,
	motorChart,
} from "./motor-chart.js";
import { sharedSettings } from "./motor-settings.js";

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
const modes = [...document.querySelectorAll("[data-mode]")];
const goals = [100, 0.25, 1];
// Torque and position share a limit. Keep the old velocity ceiling on upgrade.
const speeds = [el("mrpm").valueAsNumber, +el("mrpm").max];
const idleDraw = el("idle-ma");
const meterRow = idleDraw.closest("label");
meterRow.className = "control";
el("meter").querySelector("h3").after(meterRow);
let sweeping = false;
let upright = null;
let gravity = null;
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
function sweepIssue() {
	if (!sweeping) return "";
	const rpm = Math.abs(el("target").valueAsNumber);
	if (!(rpm >= 2 && rpm <= 15)) return "Choose 2–15 rpm in either direction.";
	if (rpm > +el("mrpm").value) return "Target exceeds the sweep speed limit.";
	if (!el("response").validity.valid)
		return "Upright needs a response of 186–2000 ms.";
	if (!el("up-speed").validity.valid || !el("travel").validity.valid)
		return "Check upright speed and travel limits.";
	return "";
}
function gravityInfo() {
	const info = el("gravity-info");
	info.hidden = !sweeping;
	if (!sweeping) return;
	const g = gravity;
	let text;
	if (upright) {
		text = `Heavy end up at ${(upright.up / 1000).toFixed(2)}° from start. Iq ±${upright.iq_ma} mA · LADRC ±${upright.adrc} rad/s² at ${upright.adrc_up}° · max deviation ${upright.spread}°.`;
		if (heldBy !== null)
			text += " Moving to upright and holding. Release removes torque.";
	} else if (g?.error) text = g.error;
	else if (heldBy !== null) {
		text = g?.waiting
			? "Stopping and settling. Motor will restart toward upright when still. Release to cancel."
			: `Steady turns · ${g?.progress ?? 0} / 3. Keep holding through the pause for upright.`;
	} else {
		text =
			sweepIssue() ||
			"Clear the full vertical circle. Hold for three turns, a gates-off pause of about 1 s, then an automatic move to upright. Release removes torque.";
	}
	if (info.textContent !== text) info.textContent = text;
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
	const paused =
		held && sweeping && state === "idle" && (gravity?.waiting || upright);
	if (paused) {
		el("state").textContent = "Gates off · upright next";
		el("state").dataset.tone = "hot";
	} else if (held && upright && state === "drive") {
		el("state").textContent = "Upright control";
	}
	el("connect").textContent = token ? "Disconnect" : "Connect server USB";
	gravityInfo();
	el("config").disabled = loading || (!!token && !idle);
	el("spring").disabled = loading || mode !== 3 || (!!token && !idle && !held);
	for (const input of el("spring").querySelectorAll("input[type=number]"))
		input.disabled = held;
	el("test").disabled = !(idle && last.ready);
	el("test").textContent = last?.checked ? "Recheck" : "Check";
	el("test").title = `${el("test").textContent} with gates off`;
	el("test").setAttribute("aria-label", el("test").title);
	hold.disabled =
		!held && !(idle && last.checked && last.ready && motionReady());
	hold.toggleAttribute("data-held", held);
	el("hold-label").textContent = held
		? paused
			? "Release to cancel"
			: "Release to stop"
		: sweeping
			? "Hold to sweep"
			: "Hold to run";
	el("stop").disabled = !token || state === "fault";
	const physical = state === "drive" || state === "stopping";
	el("envelope").hidden = !last;
	if (!el("envelope").hidden) {
		el("envelope").textContent =
			`Excess I²t · ${(last.exposure_permille / 10).toFixed(1)}%` +
			(physical
				? `   ·   q headroom ${last.headroom_mv} mV   ·   ${constraints(last.constraints)}`
				: "");
	}
	el("disturbance").hidden = state !== "drive" || !mode || mode >= 3;
	if (!el("disturbance").hidden)
		el("disturbance").textContent =
			`Estimated disturbance · ${(last.disturbance_mrad_s2 / 1000).toFixed(3)} rad/s² at output`;
	el("axis-report").hidden = !physical;
	if (!el("axis-report").hidden) {
		el("axis-report").textContent =
			`PI output · q ${(last.vq_mv / 1000).toFixed(3)} V · d ${(last.vd_mv / 1000).toFixed(3)} V`;
	}
	voltageBudget(idle);
	for (const [id, value] of Object.entries({
		pos: last && (last.position / 1000).toFixed(2),
		speed: last && (last.speed / 1000).toFixed(2),
		amps: physical && last.q,
		direct: physical && `${last.d} mA`,
		rotor: last && `${((last.rotor * 360) / 16384).toFixed(2)}°`,
		volts: last && busVoltage(last.bus),
		work: last && `${(last.work / 168).toFixed(1)} µs`,
	}))
		el(id).textContent = value === false || value == null ? "—" : value;
}
const warningRows = [...document.querySelectorAll("#advisories dl div")];
const trips = new Map();
function indexTrips() {
	trips.clear();
	for (const term of document.querySelectorAll("#protections dt")) {
		if (term.closest("[hidden]") || term.closest("#advisories")) continue;
		for (const code of term.textContent.split(" · ")) {
			if (/^[A-Z0-9_]+$/.test(code)) {
				term.parentElement.id ||= `rule-${code}`;
				trips.set(code, term.parentElement);
			}
		}
	}
}
function warnings(bits) {
	const box = el("warning");
	if (+box.dataset.bits === bits) return;
	box.dataset.bits = bits;
	const active = warningRows.filter((row) =>
		row.classList.toggle("warn", !!(bits & (1 << row.dataset.bit))),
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
	el("fault-link").hidden = true;
	el("snapshot").hidden = true;
	el("live").hidden = false;
	el("telemetry").textContent = "Live telemetry";
}
function showFault(sample) {
	chart.closest("article").classList.toggle("no-history", !historyRows.length);
	const row = trips.get(sample.fault);
	if (row) {
		row.classList.add("trip");
		el("fault-link").href = `#${row.id}`;
		el("fault-link").hidden = false;
		row.closest("details").open = true;
	}
	el("telemetry").textContent = "Telemetry at fault";
	// Tracking and decay are evaluated after computing d/q for the
	// failing cycle. Other faults can precede the current calculation.
	if (!currentTrip(sample)) return;
	const error = sample.target - sample.q;
	el("live").hidden = true;
	el("trip-name").textContent = `${sample.fault} · Final cycle`;
	const sum = Math.abs(sample.q) + Math.abs(sample.d);
	el("trip-sum").textContent = `${sum} mA`;
	el("trip-gate").textContent = sample.gate_off
		? "Off marker received"
		: "Off unconfirmed";
	el("trip-clipped").textContent =
		sample.warnings & 64 ? "Seen during run" : "None reported";
	el("trip-axis").textContent =
		`PI output · q ${sample.vq_mv} mV / d ${sample.vd_mv} mV · Warning thresholds q ${sample.qe} / d ${sample.de} mA`;
	el("snapshot").open = true;
	el("trip-target").textContent = `${sample.target} mA`;
	el("trip-q").textContent = `${sample.q} mA`;
	el("q-error").textContent = `${error > 0 ? "+" : ""}${error} mA`;
	el("trip-d").textContent = `${sample.d} mA`;
	el("trip-speed").textContent = `${(sample.speed / 1000).toFixed(3)} rpm`;
	el("trip-bus").textContent = busVoltage(sample.bus);
	el("snapshot").hidden = false;
}
indexTrips();
// Keep the selected mode unchanged when looking up a position-only limit.
document.addEventListener("click", (event) => {
	const link = event.target.closest("a[href^='#']");
	if (!link) return;
	const target = el(link.hash.slice(1));
	if (target === el("travel") && mode !== 2 && mode !== 3) {
		event.preventDefault();
		modes[2].scrollIntoView({ block: "center" });
		modes[2].focus();
		return;
	}
	if (target?.closest("details")) target.closest("details").open = true;
});
const percentVoltages = new Set();
// A slider and its exact field edit one setting. Only physical units go on the wire.
const maxCurrent = +el("ma").max;
const motionSliders = ["mrpm", "accel", "travel"];
function showBounds(id, extra = "", slider) {
	const field = el(id);
	const host = field.closest(".control");
	let hint = host.querySelector(".bounds");
	if (!hint) {
		hint = document.createElement("span");
		hint.className = "bounds";
		hint.id = `${id}-bounds`;
		host.append(hint);
		field.setAttribute("aria-describedby", hint.id);
	}
	const text = field.readOnly
		? "Fixed"
		: `${+field.min} to ${+field.max}${extra}`;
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
		id === "target" && sweeping
			? " · |rpm| ≥ 2"
			: id === "target" && mode === 0
				? percentHint(field, maxCurrent)
				: "";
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
		el("budget").textContent = "Combined voltage · connect to read";
		el("scaled").hidden = true;
		for (const id of ["mv", "md"]) percentSlider(id, +el(id).max);
		return;
	}
	const volts = (last.bus * 3.3 * 19) / 4095;
	// Match the firmware compare window, reserving one tick at each end.
	const radius = (volts * (2880 - 168 - 2)) / (4200 * Math.sqrt(3));
	const cap = +el("mv").max;
	const full = Math.min(cap, radius);
	if (idle) {
		for (const id of ["mv", "md"]) {
			el(`${id}-pct`).disabled = false;
			percentSlider(id, full, percentVoltages.has(id));
		}
	}
	const label = `Combined voltage · ${full.toFixed(3)} V`;
	el("budget").textContent = label;
	const magnitude = Math.hypot(el("mv").valueAsNumber, el("md").valueAsNumber);
	const scale = radius / magnitude;
	el("scaled").hidden = !(scale < 1);
	if (scale < 1) {
		const effective = (id) => (el(id).valueAsNumber * scale).toFixed(3);
		el("scaled").textContent =
			`Effective after scaling · q ${effective("mv")} / d ${effective("md")} V`;
	}
}
function liveTarget() {
	const value = (id) => el(id).valueAsNumber;
	return Object.fromEntries(
		["angle", "velocity", "stiffness", "damping", "feed"].map((id) => [
			id,
			Math.round(value(id) * (id === "feed" ? 1 : 1000)),
		]),
	);
}
function liveLimits() {
	const range = {
		angle: Math.max(0.01, +el("travel").value - 0.01),
		feed: +el("ma").value,
		velocity: +el("mrpm").value,
	};
	for (const [id, max] of Object.entries(range)) {
		const field = el(id);
		if (!Number.isFinite(max) || max <= 0) continue;
		field.max = max.toFixed(3);
		field.min = -field.max;
		if (id !== "velocity") {
			el(`${id}-now`).textContent = field.value;
			field.parentElement.style.setProperty(
				"--level",
				`${50 + (50 * field.valueAsNumber) / max}%`,
			);
		}
	}
}
for (const id of ["angle", "feed"]) {
	el(id).oninput = liveLimits;
}
function motionReady() {
	if (sweepIssue()) return false;
	if (mode >= 3) return true;
	return (
		!mode ||
		(el("b0").value !== "" &&
			["b0", "response", "observer"].every((id) => el(id).validity.valid))
	);
}
function motionFields() {
	el("sustain").max = el("ma").value;
	if (+el("sustain").value > +el("ma").value && el("ma").validity.valid)
		el("sustain").value = el("ma").value;
	el("peak-baseline").hidden =
		el("sustain").valueAsNumber !== el("ma").valueAsNumber;
	showBounds("sustain");
	const active = mode === 1 || mode === 2;
	el("response").min = sweeping ? 186 : [100, 125, 186, 100, 100][mode];
	el("gain-title").textContent = active
		? "Mechanical LADRC · current PI"
		: "Current PI";
	for (const id of ["response", "observer", "b0"]) {
		const field = el(id);
		field.disabled = !active;
		field.closest(".control").hidden = field.disabled;
	}
	el("ladrc-help").hidden = !active;
}
function limits() {
	motionFields();
	el("spring").hidden = mode !== 3;
	el("probe-info").hidden = mode !== 4;
	el("target").closest(".control").hidden = mode >= 3;
	el("target").disabled = mode >= 3;
	el("limits").hidden = mode === 4;
	el("drive-time").hidden = mode === 4;
	el("time-note").hidden = mode === 4 || sweeping;
	el("sweep-time").hidden = !sweeping;
	el("ms").disabled = mode === 4;
	el("cp").max = mode === 4 ? 1 : 100;
	el("ci").max = mode === 4 ? 2000 : 10000;
	if (mode === 3) {
		liveLimits();
		for (const id of ["stiffness", "damping", "velocity"]) showBounds(id);
	}
	el("speed-limit").hidden = el("speed-note").hidden = mode === 4;
	el("mrpm").disabled = mode === 4;
	el("ramp-limit").hidden = mode !== 1;
	el("up-limit").hidden = el("up-speed").disabled = !sweeping;
	if (sweeping) showBounds("up-speed");
	el("travel-limit").hidden = !sweeping && mode !== 2 && mode !== 3;
	el("accel").disabled = el("ramp-limit").hidden;
	el("travel").disabled = el("travel-limit").hidden;
	const position = Math.max(0, Math.round(+el("travel").value * 100) - 1) / 100;
	const range = sweeping
		? Math.min(15, +el("mrpm").value)
		: [+el("ma").value, +el("mrpm").value, position, 1, 1][mode];
	el("target").max = range;
	el("target").min = -range;
	el("target").step = mode === 0 ? 1 : 0.01;
	el("unit").textContent = [
		"q current · mA",
		"Target · rpm",
		"Relative move · °",
		"Rest angle",
		"Test",
	][mode];
	physicalSlider("target", el("slider"));
	for (const id of motionSliders) physicalSlider(id, el(`${id}-slider`));
	for (const id of ["ms", "qe", "de", "cp", "ci", "response", "observer", "b0"])
		showBounds(id);
}
el("sustain").oninput = motionFields;
for (const id of ["response", "observer", "b0"])
	el(id).oninput = () => {
		limits();
		update();
	};
function setMode(value, sweep = false) {
	sweeping = sweep;
	upright = null;
	el("sweep").setAttribute("aria-pressed", String(sweeping));
	if (sweeping) el("up-speed").value = speeds[0];
	mode = value;
	el("mrpm").value = speeds[mode === 1 ? 1 : 0];
	el("speed-note").textContent = [
		"Trips on overspeed. Shared with Position and Impedance.",
		"Velocity only. Reduces accelerating current. Overshoot is possible.",
		"Shared with Torque and Impedance. Reduces accelerating current. Allow for overshoot.",
		"Trips on overspeed. Shared with Torque and Position.",
		"",
	][mode];
	for (const btn of modes)
		btn.setAttribute(
			"aria-pressed",
			String(!sweeping && +btn.dataset.mode === mode),
		);
	el("target").value = goals[mode] ?? 0;
	limits();
	update();
}
function rememberMode() {
	if (!sweeping && mode < 3 && el("target").validity.valid)
		goals[mode] = el("target").valueAsNumber;
	if (mode !== 4 && el("mrpm").validity.valid)
		speeds[mode === 1 ? 1 : 0] = el("mrpm").valueAsNumber;
}
el("sweep").onclick = () => {
	rememberMode();
	setMode(1, true);
	document.activeElement?.blur();
};
for (const b of modes)
	b.onclick = () => {
		rememberMode();
		setMode(+b.dataset.mode);
		if (mode === 3) b.blur();
		if (mode < 3) preferences.edit();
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
const scales = {
	ma: 1,
	sustain: 1,
	mrpm: 1000,
	mv: 1000,
	cp: 1000,
	ci: 1,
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
		ms: Number(el("ms").value),
		goal: Math.round(+el("target").value * (mode ? 1000 : 1)),
	};
	if (!sweeping && mode !== 2 && mode !== 3) values.travel = 10000;
	if (mode !== 1) values.accel = 5968;
	values.b0 = mode ? Math.round(el("b0").valueAsNumber * 100) : 0;
	if (!mode || mode >= 3) {
		values.response = 500;
		values.b0 = 0;
	}
	if (mode === 4)
		Object.assign(values, {
			ma: 200,
			ms: 0,
			sustain: 100,
			mrpm: 3000,
			mv: 1000,
			md: 1000,
			travel: 349,
		});
	return values;
}
function preferencesSnapshot() {
	if (sweeping || mode >= 3) return null;
	const idle = el("idle-ma");
	if (!idle.validity.valid || el("config").querySelector("input:invalid"))
		return null;
	const values = fields();
	if (!Object.values(values).every(Number.isFinite)) return null;
	const velocity = mode === 1 ? values.mrpm : Math.round(speeds[1] * 1000);
	if (mode === 1) values.mrpm = Math.round(speeds[0] * 1000);
	const targets = goals.map((goal, i) => Math.round(goal * (i ? 1000 : 1)));
	targets[mode] = config().goal;
	// A lowered limit can invalidate a target remembered in an inactive tab.
	if (mode !== 0 && Math.abs(targets[0]) > values.ma) targets[0] = goals[0] = 0;
	if (mode !== 1 && Math.abs(targets[1]) > velocity) targets[1] = goals[1] = 0;
	if (mode !== 2 && Math.abs(targets[2]) >= values.travel)
		targets[2] = goals[2] = 0;
	return {
		...values,
		mode,
		goals: targets,
		velocity_mrpm: velocity,
		ms: Number(el("ms").value),
		idle_ma: idle.value === "" ? null : idle.valueAsNumber,
	};
}
function restorePreferences(data) {
	for (const [name, scale] of Object.entries(scales))
		if (name in data) el(name).value = data[name] / scale;
	for (const [i, value] of data.goals.entries())
		goals[i] = value / (i ? 1000 : 1);
	el("ms").value = data.ms || "";
	speeds[0] = data.mrpm / 1000;
	if (data.velocity_mrpm != null) speeds[1] = data.velocity_mrpm / 1000;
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
	if (sweeping) update();
	else if (mode < 3 && event.target.id !== "b0") preferences.edit();
});
el("idle-ma").addEventListener("input", () => {
	if (!sweeping && mode < 3) preferences.edit();
});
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
	upright = null;
	gravity = null;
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
	// Keep the same input held through the planned STOP only. The server
	// requires fresh echoes even with the gates off, and derives the target.
	const settling =
		sweeping &&
		!upright &&
		heldBy !== null &&
		confirmed &&
		gravity?.waiting &&
		gravity.run === last.run &&
		!notice &&
		last.state !== "fault";
	if (
		settling &&
		last.state === "idle" &&
		last.gate_off &&
		last.ready &&
		Number.isFinite(gravity.move) &&
		!document.hidden
	) {
		upright = gravity;
		runCommand = { ...runCommand, mode: 2, goal: upright.move };
		begin("start", { gravity: "up", reference: upright.run });
	}
	if (
		last.state === "fault" ||
		notice ||
		(confirmed && last.state === "idle" && !settling)
	) {
		heldBy = null;
		pending = "";
		confirmed = false;
	}
	if (last.state === "fault") {
		message(
			`${last.fault} · Use the cutoff and inspect before resetting. See Protections.`,
			true,
		);
	} else if (holdWarning) {
		message(
			holdWarning + (last.state === "idle" ? " Gates off." : ""),
			!holdWarning.startsWith("Probe saved"),
		);
	} else if (settling && !upright) {
		message(
			"Waiting for a stationary shaft before moving upright. Release to cancel.",
		);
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
						: sweepIssue() ||
							"Enter a valid output acceleration per amp and check LADRC settings."
					: "Keep the shaft still, then run the gate-off check.",
		);
	}
	// Send from fresh device reports, independent of rendering and POST
	// replies. Never renew from a timer, a cached frame or an idle poll.
	if (
		heldBy !== null &&
		confirmed &&
		(settling || ["offsets", "drive"].includes(last.state)) &&
		(lastKeep == null || (last.tick - lastKeep) >>> 0 >= (mode === 3 ? 1 : 800))
	) {
		lastKeep = last.tick;
		send("keep", {
			run: last.run,
			target: mode === 3 ? liveTarget() : undefined,
		});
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
			let notice;
			for (const frame of frames) {
				if (!frame.startsWith("data: ")) continue;
				const data = JSON.parse(frame.slice(6));
				if (data.error) throw Error(data.error);
				gravity = data.gravity ?? null;
				if (data.token) {
					holdWarning = "";
					token = data.token;
					runCommand = null;
					historyRows = [];
					el("connect").blur();
					el("connect").disabled = false;
					message("Waiting for paired XDrive…");
					update();
					plot.reset();
				} else {
					samples.push(...data.samples);
					if (data.logWarning) el("log-warning").textContent = data.logWarning;
					notice ||= data.notice;
				}
			}
			if (samples.length) {
				heartbeat(owner, 1000);
				consume(samples, notice);
			}
		}
	} catch (e) {
		if (owner !== connection) return;
		if (token) lost(e.message);
		else closeLink(e.message);
	}
};
function begin(action, more) {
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
el("test").onclick = () => {
	upright = null;
	begin("test");
};
function run(source) {
	if (heldBy !== null || hold.disabled || document.hidden || !motionReady())
		return;
	for (const input of document.querySelectorAll(
		"#config input, #spring input",
	)) {
		if (!input.checkValidity()) {
			input.reportValidity();
			return;
		}
	}
	plot.resume();
	heldBy = source;
	const settings = config();
	runCommand = settings;
	upright = null;
	gravity = null;
	begin(
		"start",
		sweeping
			? {
					settings,
					gravity: "sweep",
					up_mrpm: Math.round(+el("up-speed").value * 1000),
				}
			: { settings },
	);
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
hold.onblur = (event) => {
	if (heldBy === "Space" && el("spring").contains(event.relatedTarget)) return;
	release();
};
el("spring").onfocusout = (event) => {
	if (
		event.relatedTarget !== hold &&
		!el("spring").contains(event.relatedTarget)
	)
		release();
};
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
	} else if (
		!space ||
		(e.target !== document.body &&
			![el("angle"), el("feed")].includes(e.target))
	)
		return;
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
setMode(mode);
preferences.load().finally(() => {
	loading = false;
	el("connect").disabled = el("idle-ma").disabled = false;
	update();
});
