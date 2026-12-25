import { showMechanism, turn } from "./mechanism-view.js";
import {
	apertureDetail,
	constraints,
	currentTrip,
	historyPoint,
	motorChart,
	restartDetail,
	rodModel,
} from "./motor-chart.js";
import { experiment } from "./motor-experiment.js";
import { fieldLabel, formFields, renderForm } from "./motor-form.js";
import { formulaEditor } from "./motor-formula.js";
import { hardwarePanel } from "./motor-hardware.js";
import { learningEditor } from "./motor-learning.js";
import { workspace } from "./motor-pendulum.js";
import { betweenMarks, Profiles, sharedSettings } from "./motor-settings.js";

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
const schema = JSON.parse(el("motor-schema").textContent);
const modes = renderForm(schema);
const formKeys = formFields(schema);
const { supervision, telemetry, display } = schema;
let encoderFrame, measuredDown;
function readDown() {
	try {
		measuredDown = JSON.parse(localStorage.getItem("shaft-down"));
	} catch {
		measuredDown = null;
	}
}
readDown();
window.addEventListener("storage", readDown);
// A down angle fitted from this encoder session, relative to the shaft now.
function fittedDown() {
	if (
		measuredDown?.frame !== `${encoderFrame}.${last?.epoch}` ||
		measuredDown.version !== schema.hardware.version ||
		!Number.isFinite(measuredDown.angle) ||
		last?.teach == null ||
		!last.gate_off
	)
		return null;
	return turn((last.teach * 360_000) / 131072 - measuredDown.angle * 1000);
}
// The last pose stays on screen, greyed, while USB is closed.
let resting = null;
try {
	const saved = JSON.parse(localStorage.getItem("last-pose"));
	if (saved?.version === schema.hardware.version) resting = saved.sample;
} catch {}
function mechanismPanel(idle) {
	const kind = schema.hardware.kind;
	const note = !last
		? resting
			? "Disconnected · last pose"
			: "Disconnected"
		: last.pose_marked
			? ""
			: kind === "motor"
				? "Zero is where USB connected"
				: "Assumes it hung still when USB connected";
	showMechanism(schema.hardware, last ?? resting, { note, stale: !last });
	const button = el("mark-pose");
	const label = kind === "motor" ? "Mark zero" : "Mark hanging";
	if (button.textContent !== label) button.textContent = label;
	button.hidden = !last;
	button.disabled = !(idle && last?.gate_off);
	const down = fittedDown();
	el("use-down").hidden = down == null;
	el("use-down").disabled = button.disabled;
	if (down != null)
		el("use-down").textContent =
			`Use fitted down · shaft at ${down.toFixed(1)}°`;
}
async function markPose(degrees) {
	try {
		const res = await post("mark", { degrees });
		if (!res.ok) throw Error((await res.json()).error);
	} catch (err) {
		message(err.message, true);
	}
}
el("mark-pose").onclick = () => {
	el("mark-pose").blur();
	// The pendulum controllers measure from this same mark.
	if (balancing() && pendulumReady()) {
		marks.zero = last.teach;
		marks.run = last.run;
	}
	markPose(0);
	update();
};
el("use-down").onclick = () => markPose(fittedDown());
const lab = experiment(schema, update);
let profiles = new Profiles(schema);
const spec = (key) => schema.fields[key];
const idleDraw = el("idle_current");
const meterLabel = idleDraw.closest("label");
meterLabel.htmlFor = idleDraw.id;
meterLabel.replaceChildren(...fieldLabel(idleDraw.id, spec(idleDraw.id)));
el("meter").querySelector(".control").append(meterLabel, idleDraw);
showBounds(idleDraw.id);
let loading = true;
let token = "",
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
const learning = () => profiles.data.mode === "learn";
const balancing = () => profiles.data.mode === "balance" || learning();
let rehearsedVersion;
const editor = learningEditor(
	schema.modes.learn,
	schema.layout,
	display,
	() => {
		delete marks.zero;
		rehearsedVersion = null;
		update();
	},
);
const formula = formulaEditor(schema, {
	changed(edited = true) {
		if (edited && learning()) {
			delete marks.zero;
			rehearsedVersion = null;
		}
		update();
	},
	save(name, draft) {
		profiles.data.formulas[name] = draft;
		preferences.edit();
	},
	learn(on) {
		setMode(on ? "learn" : "torque");
	},
});
const calibration = workspace(schema, update, () =>
	editor.dirty ? null : schema.modes.learn.version,
);
const hardware = hardwarePanel(schema, update);
function learnIssue() {
	if (!learning()) return "";
	if (formula.issue(last)) return formula.issue(last);
	if (editor.dirty) return "Save valid sweep settings before rehearsal.";
	if (last?.learning && !last.tunable)
		return "Update the XDrive for configurable sweeps.";
	if (rehearsedVersion !== profiles.spec.version)
		return "Rehearse the saved sweep.";
	return "";
}
function balanceIssue() {
	if (!balancing())
		return last?.balance_design != null ? "Run Check for this mode." : "";
	if (!schema.hardware.matches || calibration.updateNeeded)
		return "Firmware update required. Disconnect USB and use Prepare under Pendulum firmware before rehearsing.";
	if (learnIssue()) return learnIssue();
	if (
		last?.balance_design !== profiles.spec.design ||
		!!last.learning !== learning()
	)
		return "Rehearse on matching firmware with gates off.";
	if (marks.zero == null || last.teach == null)
		return "Press Mark hanging once both links hang still.";
	const near = schema.firmware.pendulum.zero_counts;
	if (Math.abs(last.teach - marks.zero) > near)
		return `Return to zero within ${((near * 360) / 131072).toFixed(1)}°.`;
	return "";
}
function pendulumReady() {
	return (
		last?.ready &&
		last.gate_off &&
		schema.hardware.matches &&
		!learnIssue() &&
		last.teach != null &&
		last.balance_design === profiles.spec.design &&
		!!last.learning === learning()
	);
}
function balancePanel() {
	const panel = el("balance");
	const active = balancing();
	el("rod-model").hidden = schema.hardware.kind === "pendulum";
	el("learn-editor").hidden = el("learn-editor").disabled = !learning();
	panel.hidden = !active;
	el("evidence").hidden = !active;
	calibration.lock(!!connection, last?.balance_design);
	hardware.lock(!!connection, calibration.busy);
	if (panel.hidden) return;
	const { fixed: v } = profiles.spec;
	el("swing-warning").hidden = learning();
	el("swing-results").hidden = learning();
	el("balance-heading").textContent = learning()
		? "Hanging down"
		: "Swing up from hanging → Balance · motor encoder only";
	el("balance-limits").textContent =
		`Drive · peak ${v.peak} mA / sustained ${v.sustained} mA · ${v.q_voltage / 1000} V per axis · speed ${v.speed / 1000} rpm · ${learning() ? "travel" : "tracking error"} ±${v.travel / 1000}° · duration ${v.duration / 1000} s`;
	el("balance-status").textContent =
		last?.state === "test"
			? "Rehearsing with gates off…"
			: last?.state === "offsets"
				? "Measuring current offsets"
				: balanceIssue() || "Ready";
}
function update() {
	const state = last?.state;
	const held = heldBy !== null;
	lab.update(held, state, profiles.command());
	formula.update(profiles, lab.selected() !== undefined, editor.dirty);
	const idle = state === "idle" && !pending && !held;
	mechanismPanel(idle);
	marking(idle);
	balancePanel();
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
	if (!token && !connection)
		el("connect").disabled = loading || calibration.deploying || hardware.dirty;
	el("config").disabled = loading || (!!token && !idle);
	const ready = idle && last.ready && last.gate_off;
	el("test").disabled =
		!ready ||
		(learning() && editor.dirty) ||
		(balancing() &&
			!learning() &&
			(!schema.hardware.matches || calibration.updateNeeded)) ||
		(formula.active && !formula.identity);
	const check = profiles.spec.check;
	el("test").textContent =
		check === "Check" && last?.checked ? "Recheck" : check;
	el("test").title = `${el("test").textContent} with gates off`;
	el("test").setAttribute("aria-label", el("test").title);
	hold.disabled = !held && !(ready && last.checked && !motionIssue());
	hold.toggleAttribute("data-held", held);
	el("hold-label").textContent = held ? "Release to stop" : profiles.spec.hold;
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
	el("axis-report").hidden = !physical;
	if (!el("axis-report").hidden) {
		el("axis-report").textContent =
			`PI output · q ${(last.vq_mv / 1000).toFixed(3)} V · d ${(last.vd_mv / 1000).toFixed(3)} V`;
	}
	voltageBudget(idle);
	for (const [id, value] of Object.entries({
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
	el("pin-fault").hidden = true;
	chart.closest("article").classList.remove("no-history");
	document.querySelector("#protections .trip")?.classList.remove("trip");
	el("fault-link").hidden = true;
	el("snapshot").hidden = true;
	el("telemetry").textContent = "Live telemetry";
}
function showFault(sample) {
	const detail = apertureDetail(sample);
	el("pin-fault").textContent = detail;
	el("pin-fault").hidden = !detail;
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
document.addEventListener("click", (event) => {
	const link = event.target.closest("a[href^='#']");
	if (!link) return;
	const target = el(link.hash.slice(1));
	if (target === el("travel") && !profiles.spec.active.includes("travel")) {
		event.preventDefault();
		modes.find((b) => b.dataset.mode === "position").focus();
		return;
	}
	if (target?.closest("details")) target.closest("details").open = true;
});
const percentVoltages = new Set();
// A slider and its exact field edit one setting. Only physical units go on the wire.
const maxCurrent = schema.rated_current; // 100% of rated motor current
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
	const text =
		field.max === ""
			? `≥ ${+field.min}${extra}`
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
function percentHint(field, full) {
	return Number.isFinite(field.valueAsNumber)
		? ` · ${Number(((100 * field.valueAsNumber) / full).toFixed(2))}%`
		: "";
}
function percentSlider(id, full, follow = false) {
	const field = el(id);
	const slider = el(`${id}-pct`);
	slider.min = (100 * Number(field.min)) / full;
	const top = field.max === "" ? full : Number(field.max);
	slider.max = Math.min(100, (100 * top) / full); // unit: percent
	if (follow) {
		const units = spec(id).scale;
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
		for (const id of ["q_voltage", "d_voltage"]) percentSlider(id, +el(id).max);
		return;
	}
	const volts = (last.bus * 3.3 * 19) / 4095;
	// Match the firmware compare window, reserving one tick at each end.
	const full = (volts * (2880 - 168 - 2)) / (4200 * Math.sqrt(3));
	if (idle) {
		for (const id of ["q_voltage", "d_voltage"]) {
			el(`${id}-pct`).disabled = false;
			const follow = !el("limits").disabled && percentVoltages.has(id);
			percentSlider(id, full, follow);
		}
	}
	const label = `Combined voltage · ${full.toFixed(3)} V`;
	el("budget").textContent = label;
	const magnitude = Math.hypot(
		el("q_voltage").valueAsNumber,
		el("d_voltage").valueAsNumber,
	);
	const scale = full / magnitude;
	el("scaled").hidden = !(scale < 1);
	if (scale < 1) {
		const effective = (id) => (el(id).valueAsNumber * scale).toFixed(3);
		el("scaled").textContent =
			`Effective after scaling · q ${effective("q_voltage")} / d ${effective("d_voltage")} V`;
	}
}
// Counts belong to one uninterrupted checked, gate-off interval.
let marks = {};
for (const key of ["a", "b"]) {
	el(`mark-${key}`).onclick = () => {
		if (!last?.ready || last.teach == null || !last.gate_off) return;
		marks[key] = last.teach;
		marks.run = last.run;
		el(`mark-${key}`).blur();
		update();
	};
}
el("use-marks").onclick = () => formula.write(betweenMarks(marks, last.teach));
function marking(idle) {
	const panel = el("marks");
	panel.hidden = profiles.data.mode !== "position" || last?.teach == null;
	if (panel.hidden) return;
	for (const key of ["a", "b"]) {
		el(`mark-${key}`).disabled = !(idle && last.ready && last.gate_off);
		el(`mark-${key}`).textContent =
			`Mark ${key.toUpperCase()}${marks[key] == null ? "" : " ✓"}`;
	}
	el("use-marks").disabled =
		!idle || marks.a == null || marks.b == null || marks.a === marks.b;
}
function motionIssue() {
	const interlock = formula.issue(last) || balanceIssue();
	if (interlock) return interlock;
	const invalid = profiles.spec.active.find((key) => !el(key).validity.valid);
	if (invalid)
		return `Check ${invalid} (${spec(invalid).label}) for ${profiles.spec.label}.`;
	return "";
}
function limits() {
	const { active } = profiles.spec;
	const peak = el("peak");
	const sustained = el("sustained");
	sustained.max = Math.min(spec("sustained").max, +peak.value);
	if (
		active.includes("peak") &&
		+sustained.value > +sustained.max &&
		peak.validity.valid
	)
		sustained.value = sustained.max;
	percentSlider("peak", maxCurrent);
	for (const key of formKeys) {
		if (
			spec(key).slider ||
			!(key in profiles.data.shared || key in profiles.local)
		)
			continue;
		showBounds(key);
	}
}
function setMode(name) {
	const entering = !balancing() || el("evidence").hidden;
	if (name !== profiles.data.mode) delete marks.zero;
	lab.mode(name);
	profiles.data.mode = name;
	const { active, groups } = profiles.spec;
	for (const btn of modes)
		btn.setAttribute(
			"aria-pressed",
			String(btn.dataset.mode === (learning() ? "torque" : name)),
		);
	el("probe").setAttribute("aria-pressed", String(name === "probe"));
	if (balancing() && entering) calibration.refresh();
	if (name === "balance") calibration.score();
	for (const section of document.querySelectorAll("#config [data-group]"))
		section.disabled = !groups.includes(section.dataset.group);
	for (const key of formKeys) {
		const def = spec(key);
		const field = el(key);
		const visible = key in profiles.data.shared || active.includes(key);
		field.closest(".control").hidden = field.disabled = !visible;
		field.min = def.min ?? "";
		field.max = def.max ?? "";
		field.step = def.step;
		if (visible) field.value = profiles.get(key);
	}
	el("motion").hidden = !active.some((key) => !(key in profiles.data.shared));
	limits();
	update();
}
function choose(button, name) {
	button.onclick = () => {
		setMode(name);
		button.blur();
		// A shared gain may be valid to save but too high for a probe.
		preferences.edit(profiles.data);
	};
}
for (const b of modes) choose(b, b.dataset.mode);
choose(el("probe"), "probe");
choose(el("leave-learn"), "torque");
el("peak-pct").oninput = () => {
	percentSlider("peak", maxCurrent, true);
};
for (const id of ["q_voltage", "d_voltage"]) {
	el(id).oninput = () => {
		percentVoltages.delete(id);
		voltageBudget(true);
	};
	el(`${id}-pct`).oninput = () => {
		percentVoltages.add(id);
		voltageBudget(true);
	};
}
function readForm() {
	if (
		!el("idle_current").validity.valid ||
		!profiles.keys.every(
			(key) =>
				el(key).validity.valid ||
				(key in profiles.data.shared &&
					el(key).valueAsNumber === profiles.get(key)),
		)
	)
		return null;
	for (const key of profiles.keys) profiles.set(key, el(key).value);
	profiles.data.shared.idle_current =
		el("idle_current").value === "" ? null : el("idle_current").valueAsNumber;
	return profiles.data;
}
function restorePreferences(data, review = "") {
	profiles = new Profiles(schema, data);
	el("settings-review").textContent = review;
	el("idle_current").value = data.shared.idle_current ?? "";
	formula.reload();
	setMode(data.mode);
}
const preferences = sharedSettings(
	display,
	readForm,
	restorePreferences,
	(text, error) => {
		el("saved").textContent = error ? "" : text;
		el("save-error").textContent = error ? text : "";
	},
);
el("config").addEventListener("input", (event) => {
	if (event.target.id === "lab-select" || event.target.closest("#formula"))
		return;
	limits();
	preferences.edit();
	update();
});
window.addEventListener("pagehide", preferences.flush);
const chart = el("chart");
const plot = motorChart(chart, display.floors);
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
		signal:
			action === "connect"
				? connection.signal
				: AbortSignal.timeout(
						action === "upload"
							? display.settings_request_ms
							: supervision.request_ms,
					),
	});
}
function closeLink(note) {
	formula.mark(null);
	rehearsedVersion = null;
	marks = {};
	rodModel(null);
	clearTimeout(watchdog);
	clearTimeout(ackTimer);
	if (token) post("disconnect").catch(() => {});
	connection?.abort();
	connection = null;
	encoderFrame = undefined;
	token = "";
	pending = "";
	if (last?.shaft_mdeg != null) {
		resting = last;
		localStorage.setItem(
			"last-pose",
			JSON.stringify({ version: schema.hardware.version, sample: last }),
		);
	}
	last = null;
	percentVoltages.clear();
	for (const id of ["q_voltage-pct", "d_voltage-pct"]) el(id).disabled = true;
	heldBy = null;
	confirmed = false;
	warnings(0);
	el("connect").disabled = false;
	message(note, !!note);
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
		if (s.teach == null || marks.run !== s.run) marks = {};
		const ticks = last ? (s.tick - last.tick) >>> 0 : 0;
		const dt = ticks / 20000;
		if (last && (!ticks || ticks >= 2 ** 31) && s.state !== "fault") continue;
		s.time = (last?.time || 0) + dt;
		if (s.state === "fault") {
			showFault(s);
			// Tracking and decay retain the current from the failing cycle.
			// Reconnecting to a latch cannot recover the run's time history.
			if (
				currentTrip(s) &&
				last &&
				ticks > 0 &&
				ticks < 2 ** 31 &&
				last.run === s.run
			)
				historyRows.push(
					historyPoint(s, last, runCommand, telemetry.gap_ticks),
				);
			last = s;
			break;
		}
		lab.sample(s);
		historyRows.push(historyPoint(s, last, runCommand, telemetry.gap_ticks));
		last = s;
		if (
			(pending && s.state === "idle" && s.run !== previousRun) ||
			(pending === "test" && s.state === "test") ||
			(pending === "start" && ["offsets", "drive"].includes(s.state))
		)
			confirmed = true;
	}
	historyRows = historyRows.slice(
		-Math.ceil(telemetry.poll_hz * display.buffer_s),
	);
	if (!last) return;
	el("restart").hidden = !last.restart;
	el("restart-data").textContent = restartDetail(last);
	warnings(last.warnings);
	if (notice && (!holdWarning || !notice.startsWith("Trace received")))
		holdWarning = notice;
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
			`${last.fault} · Use the cutoff and inspect before resetting. See Protections.`,
			true,
		);
	} else if (holdWarning) {
		message(
			holdWarning + (last.state === "idle" ? " Gates off." : ""),
			!holdWarning.startsWith("Probe saved") &&
				!holdWarning.startsWith("Trace received"),
		);
	} else if (last.state !== "idle") {
		message(
			last.state === "test"
				? "Checking loop timing and PWM restart with gates off."
				: heldBy !== null
					? `${labels[last.state]} · release to stop.`
					: "Stop requested. Check for gates off.",
		);
	} else if (!pending) {
		message(
			!last.ready
				? "Waiting for valid encoder feedback."
				: last.checked
					? motionIssue() ||
						"Hold the Run button or Space to move. Release to stop."
					: "Run the gate-off check.",
		);
	}
	// Send from fresh device reports, independent of rendering and POST
	// replies. Never renew from a timer, a cached frame or an idle poll.
	if (
		heldBy !== null &&
		confirmed &&
		["offsets", "drive"].includes(last.state) &&
		(lastKeep == null ||
			(last.tick - lastKeep) >>> 0 >=
				(profiles.data.mode === "impedance" || lab.selected() !== undefined
					? 1
					: supervision.keep_ms * telemetry.ticks_ms))
	) {
		lastKeep = last.tick;
		send("keep", {
			run: last.run,
			push: lab.payload(),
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
	heartbeat(owner, supervision.browser_connect_ms);
	try {
		const res = await post("connect", { revision: schema.revision });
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
				if ("rod" in data) rodModel(data.rod, schema.hardware.values.nm_a);
				if (data.token) {
					holdWarning = "";
					token = data.token;
					encoderFrame = data.frame;
					calibration.board(data.board);
					runCommand = null;
					historyRows = [];
					el("connect").blur();
					el("connect").disabled = false;
					message("Waiting for paired XDrive…");
					update();
					plot.reset();
				} else {
					samples.push(...data.samples);
					if (data.traceSaved && balancing()) calibration.refresh();
					if (data.logWarning) el("log-warning").textContent = data.logWarning;
					notice ||= data.notice;
				}
			}
			if (samples.length) {
				heartbeat(owner, supervision.browser_stream_ms);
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
	rodModel(null);
	holdWarning = "";
	previousRun = last.run;
	pending = action;
	confirmed = false;
	lastKeep = null;
	message("Waiting for controller acknowledgement…");
	ackTimer = setTimeout(
		() => lost(`Controller did not acknowledge ${action}`),
		supervision.browser_ack_ms,
	);
	update();
	if (learning()) more.learn_version = profiles.spec.version;
	if (formula.active) more.identity = formula.identity;
	send(action, more);
}
el("test").onclick = async () => {
	if (el("test").disabled) return;
	if (formula.active) {
		const owner = connection,
			id = seq + 1,
			identity = formula.identity;
		pending = "upload";
		formula.mark(null);
		update();
		message("Loading formula with gates off…");
		try {
			const response = await post("upload", {
				formula: formula.request,
				identity,
			});
			const data = await response.json();
			if (connection !== owner || seq !== id) return;
			if (
				!response.ok ||
				data.loaded !== identity ||
				identity !== formula.identity
			)
				throw Error(data.error || "Formula changed. Check again.");
			formula.mark(identity);
		} catch (error) {
			if (connection === owner && seq === id) {
				pending = "";
				holdWarning = error.message;
				update();
			}
			return;
		}
	}
	rehearsedVersion = learning() ? profiles.spec.version : null;
	begin("test", { balance: balancing(), learn: learning() });
};
function run(source) {
	if (heldBy !== null || hold.disabled || document.hidden || motionIssue())
		return;
	// Only the fields this mode shows. A hidden field must never block a run.
	for (const input of document.querySelectorAll("#config input")) {
		if (input.disabled || input.closest("[hidden]")) continue;
		if (!input.checkValidity()) {
			const group = input.closest("details");
			if (group) group.open = true;
			message(`Check ${input.id}: ${input.validationMessage}`, true);
			input.reportValidity();
			return;
		}
	}
	plot.resume();
	if (!readForm()) {
		message("Settings could not be read. Check the fields.", true);
		return;
	}
	heldBy = source;
	const settings = formula.apply(lab.settings(profiles.command()));
	lab.reset();
	runCommand = { ...settings, nm_a: schema.hardware.values.nm_a };
	if (formula.active) runCommand.formula = { unit: formula.request.unit };
	begin("start", {
		settings,
		experiment: lab.selected(),
		balance: balancing() ? { zero: marks.zero, run: marks.run } : undefined,
		spring:
			profiles.data.mode === "impedance"
				? {
						stiffness: profiles.local.stiffness,
						damping: profiles.local.damping,
					}
				: undefined,
	});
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
el("connect").disabled = el("idle_current").disabled = true;
setMode(profiles.data.mode);
preferences.load().finally(() => {
	loading = false;
	el("connect").disabled = el("idle_current").disabled = false;
	update();
});
