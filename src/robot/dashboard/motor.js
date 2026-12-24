import {
	constraints,
	currentTrip,
	historyPoint,
	motorChart,
	rodModel,
} from "./motor-chart.js";
import { experiment } from "./motor-experiment.js";
import { fieldLabel, formFields, renderForm } from "./motor-form.js";
import { formulaEditor } from "./motor-formula.js";
import { learningEditor } from "./motor-learning.js";
import { workspace } from "./motor-pendulum.js";
import { cyclePreview, Profiles, sharedSettings } from "./motor-settings.js";
import { showPose } from "./pendulum-view.js";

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
const sweep = schema.gravity.sweep;
const guide = schema.gravity.calibration;
const leg = el("leg");
let encoderFrame, measuredDown;
for (let n = 1; n <= guide.levels; n++) {
	for (const sign of [1, -1]) {
		const rpm = n * sign * sweep.min_speed;
		leg.add(
			new Option(
				`${leg.options.length} · Full turn at ${rpm} rpm`,
				String(n * sign),
			),
		);
	}
}
function readDown() {
	try {
		measuredDown = JSON.parse(localStorage.getItem("shaft-down"));
	} catch {
		measuredDown = null;
	}
}
readDown();
window.addEventListener("storage", readDown);
function calibrationPlan() {
	const rpm = Number(leg.value) * sweep.min_speed;
	const duration = rpm
		? Math.ceil(
				(Math.abs(rpm) * 1000) / el("ramp").valueAsNumber +
					sweep.settle_ms +
					((360 + sweep.overrun_deg) * 1000) / (6 * Math.abs(rpm)),
			)
		: guide.arc_ms;
	return { rpm, duration };
}
function calibrationIssue() {
	if (!leg.value) return "";
	if (last?.epoch == null)
		return "Run Check. If the reference is missing, update firmware from Double pendulum.";
	if (!el("leg-clear").value)
		return "Confirm clearance for this calibration step.";
	const { rpm, duration } = calibrationPlan();
	if (!Number.isFinite(duration) || duration > sweep.timeout_ms)
		return "Check calibration ramp and timing.";
	if (Math.abs(rpm) > +el("speed").value)
		return "Step exceeds the selected speed limit.";
	if (+el("duration").value && +el("duration").value < duration)
		return "Drive timer is shorter than this step.";
	return "";
}
function showCalibration() {
	let label = "";
	if (
		measuredDown?.frame === `${encoderFrame}.${last?.epoch}` &&
		measuredDown.version === schema.rig.version &&
		Number.isFinite(measuredDown.angle) &&
		last?.teach != null &&
		last.gate_off
	) {
		const offset = (last.teach * 360) / 131072 - measuredDown.angle;
		label = `Shaft relative to fitted down · ${(offset - 360 * Math.round(offset / 360)).toFixed(2)}°. Verify both links before manually setting zero.`;
	}
	for (const key of ["down-guide", "down-offset"])
		if (el(key).textContent !== label) el(key).textContent = label;
	if (!leg.value) return;
	const { rpm, duration } = calibrationPlan();
	const text =
		(rpm
			? `Velocity ${rpm} rpm · ramp, settle and one turn plus overrun`
			: "One sine cycle between A and B") +
		` · ${duration} ms. No upright move.`;
	if (el("leg-plan").textContent !== text) el("leg-plan").textContent = text;
}
const lab = experiment(schema, update);
let profiles = new Profiles(schema);
const spec = (key) => schema.fields[key];
const input = (key) => el(key === profiles.spec.target ? "target" : key);
const idleDraw = el("idle_current");
const meterLabel = idleDraw.closest("label");
meterLabel.htmlFor = idleDraw.id;
meterLabel.replaceChildren(...fieldLabel(idleDraw.id, spec(idleDraw.id)));
el("meter").querySelector(".control").append(meterLabel, idleDraw);
showBounds(idleDraw.id);
let upright = null;
let snaps = null;
const points = ["Up", "Left", "Down", "Right"];
let gravity = null;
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
function sweepIssue() {
	if (!profiles.sweeping) return "";
	const rpm = Math.abs(el("target").valueAsNumber);
	const { min_abs } = spec(profiles.spec.target);
	if (!(rpm >= min_abs))
		return `Choose at least ${min_abs} rpm of sweep_speed in either direction.`;
	if (rpm > +el("speed").value) return "sweep_speed exceeds speed.";
	return "";
}
function snapIssue() {
	if (!profiles.sweeping) return "";
	if (+el("travel").value <= schema.snap_margin)
		return `Set travel above ${schema.snap_margin}° for repeating turns. Check clearance before increasing it.`;
	const speed = el("snap_speed").valueAsNumber;
	const minimum = (schema.snap_step * 1000) / (6 * speed);
	if (speed > 0 && el("snap_period").valueAsNumber <= minimum)
		return `A ${schema.snap_step}° step at ${speed} rpm needs more than ${Math.floor(minimum)} ms. Increase snap_period and allow time to accelerate and brake.`;
	return "";
}
function gravityInfo() {
	const info = el("gravity-info");
	info.hidden = !profiles.sweeping;
	if (!profiles.sweeping) return;
	const g = gravity;
	let text;
	if (upright) {
		const repeatability =
			upright.spread == null
				? "one turn, repeatability unverified"
				: `max deviation ${upright.spread}°`;
		text = `Heavy end up at ${(upright.up / 1000).toFixed(2)}° from start. Iq ±${upright.iq_ma} mA · LADRC ±${upright.adrc} rad/s² at ${upright.adrc_up}° · ${repeatability}.`;
		if (heldBy !== null)
			text += ` ${points[snaps?.index ?? 0]} · ${snaps?.period_ms ?? profiles.local.snap_period} ms per step. Release removes torque.`;
	} else if (g?.error) text = g.error;
	else if (heldBy !== null) {
		text = g?.waiting
			? "Motor will restart toward upright after gate-off, even while moving. Release to cancel."
			: `Steady turns · ${g?.progress ?? 0} / ${g?.target_turns ?? sweep.turns}. Keep holding for repeating snaps.`;
	} else {
		text =
			sweepIssue() ||
			snapIssue() ||
			`Clear the full vertical circle for continuous turns. After ${sweep.turns} steady ${sweep.turns === 1 ? "turn" : "turns"}, the motor switches off, then moves up without waiting for rest and repeats 90° steps in the sweep direction. Release removes torque.`;
	}
	if (info.textContent !== text) info.textContent = text;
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
const formula = formulaEditor(schema, (edited = true) => {
	if (edited && learning()) {
		delete marks.zero;
		rehearsedVersion = null;
	}
	update();
});
const calibration = workspace(
	schema,
	(reset = true) => {
		if (reset) {
			delete marks.zero;
			rehearsedVersion = null;
		}
		update();
	},
	() => (editor.dirty ? null : schema.modes.learn.version),
);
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
	if (calibration.dirty) return "Save or cancel the rig edits.";
	if (!schema.rig.matches)
		return "Rig differs from the controller design. Powered pendulum modes blocked.";
	if (learnIssue()) return learnIssue();
	if (
		last?.balance_design !== profiles.spec.design ||
		!!last.learning !== learning()
	)
		return "Rehearse on matching firmware with gates off.";
	if (marks.zero == null || last.teach == null)
		return learning()
			? "Set hanging zero with gates off."
			: "Set upright zero with gates off.";
	const near = schema.firmware.pendulum.zero_counts;
	if (Math.abs(last.teach - marks.zero) > near)
		return `Return to zero within ${((near * 360) / 131072).toFixed(1)}°.`;
	return "";
}
function balancePanel(idle) {
	const panel = el("balance");
	const active = balancing();
	showPose(
		active ? { mode: profiles.spec.wire, ...schema.rig.values } : null,
		last?.state === "drive" ? historyRows.at(-1) : null,
	);
	el("rod-model").hidden = active;
	el("learn-editor").hidden = el("learn-editor").disabled = !learning();
	panel.hidden = !active;
	el("pendulum").hidden = !active;
	calibration.lock(!!connection, last?.balance_design);
	if (panel.hidden) return;
	const { fixed: v } = profiles.spec;
	el("balance-heading").textContent = learning()
		? "Learn links · hanging down"
		: "Near upright · motor encoder only";
	el("mark-zero").textContent = learning()
		? "Set hanging zero"
		: "Set upright zero";
	el("balance-guide").hidden = learning();
	el("learning-guide").hidden = !learning();
	if (learning())
		el("learning-guide").textContent = formula.active
			? "Rehearse the formula, let the links settle and set hanging zero. Clear both arcs before holding Run."
			: `After gate-off rehearsal, let both links hang still. Set zero and clear both arcs. Hold to sweep from ${profiles.spec.values.start_frequency} to ${profiles.spec.values.end_frequency} Hz. Calibration updates here after download. No automatic gain changes.`;
	el("balance-limits").textContent =
		`Drive · peak ${v.peak} mA / sustained ${v.sustained} mA · ${v.q_voltage / 1000} V per axis · speed ${v.speed / 1000} rpm · travel ±${v.travel / 1000}° · duration ${v.duration / 1000} s`;
	el("mark-zero").disabled = !(
		idle &&
		last.ready &&
		last.gate_off &&
		!calibration.dirty &&
		schema.rig.matches &&
		!learnIssue() &&
		last.teach != null &&
		last.balance_design === profiles.spec.design &&
		!!last.learning === learning()
	);
	el("balance-status").textContent =
		last?.state === "drive" && last?.upper_mdeg != null
			? `Lower ${(last.position / 1000).toFixed(2)}° · upper estimate ${(last.upper_mdeg / 1000).toFixed(2)}°`
			: last?.state === "test"
				? "Rehearsing with gates off…"
				: last?.state === "offsets"
					? "Measuring current offsets"
					: balanceIssue() || "Zero set. Clear the sweep before holding.";
}
function update() {
	const state = last?.state;
	const held = heldBy !== null;
	lab.update(held, state, profiles.command());
	formula.update(
		profiles,
		!!leg.value || lab.selected() !== undefined,
		editor.dirty,
	);
	const idle = state === "idle" && !pending && !held;
	showCalibration();
	teaching(idle);
	balancePanel(idle);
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
		held &&
		profiles.sweeping &&
		state === "idle" &&
		(gravity?.waiting || upright);
	if (paused) {
		el("state").textContent = "Gates off · upright next";
		el("state").dataset.tone = "hot";
	} else if (held && upright && state === "drive") {
		el("state").textContent = `Snap · ${points[snaps?.index ?? 0]}`;
	}
	el("connect").textContent = token ? "Disconnect" : "Connect server USB";
	gravityInfo();
	if (!token && !connection)
		el("connect").disabled =
			loading || calibration.deploying || (balancing() && calibration.dirty);
	el("config").disabled = loading || (!!token && !idle);
	el("spring").disabled =
		loading || el("spring").hidden || (!!token && !idle && !held);
	for (const input of el("spring").querySelectorAll("input[type=number]"))
		input.disabled = held || !profiles.spec.active.includes(input.id);
	const ready = idle && last.ready && last.gate_off;
	el("test").disabled =
		!ready ||
		(learning() && editor.dirty) ||
		(formula.active && !formula.identity);
	const check = profiles.spec.check;
	el("test").textContent =
		check === "Check" && last?.checked ? "Recheck" : check;
	el("test").title = `${el("test").textContent} with gates off`;
	el("test").setAttribute("aria-label", el("test").title);
	hold.disabled = !held && !(ready && last.checked && !motionIssue());
	hold.toggleAttribute("data-held", held);
	el("hold-label").textContent = held
		? paused
			? "Release to cancel"
			: "Release to stop"
		: leg.value
			? "Hold to calibrate"
			: profiles.spec.hold;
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
	el("disturbance").hidden =
		state !== "drive" || !profiles.spec.groups.includes("ladrc");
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
		"live-speed": last && (last.speed / 1000).toFixed(2),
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
	if (target === el("travel") && !profiles.spec.active.includes("travel")) {
		event.preventDefault();
		const position = modes.find((b) => b.dataset.mode === "position");
		position.scrollIntoView({ block: "center" });
		position.focus();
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
function physicalSlider(id, slider) {
	const field = el(id);
	slider.min = field.min;
	slider.max = field.max;
	slider.step = field.step;
	slider.value = field.value;
	if (id === "target")
		slider.setAttribute("aria-label", field.labels[0].textContent);
	const suffix =
		id === "target" && profiles.sweeping
			? ` · |rpm| ≥ ${spec(profiles.spec.target).min_abs}`
			: id === "target" && profiles.spec.target === "torque"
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
function liveTarget() {
	return Object.fromEntries(
		schema.stream.map((key) => [
			key,
			Math.round(el(key).valueAsNumber * spec(key).scale),
		]),
	);
}
// Counts belong to one uninterrupted checked, gate-off interval.
let marks = {};
for (const key of ["a", "b", "zero"]) {
	el(`mark-${key}`).onclick = () => {
		if (!last?.ready || last.teach == null || !last.gate_off) return;
		marks[key] = last.teach;
		marks.run = last.run;
		el(`mark-${key}`).blur();
		update();
	};
}
function cyclePlan() {
	const plan = {
		...marks,
		profile: el("profile").value,
		period: +el("period").value,
		second_period: +el("second_period").value,
	};
	if (leg.value === "0")
		Object.assign(plan, {
			profile: "sine",
			period: guide.arc_ms,
			second_period: 0,
		});
	return cyclePreview(
		plan,
		last,
		{
			travel: +el("travel").value,
			speed: +el("speed").value,
			ramp: +el("ramp").value,
			b0: +el("b0").value,
			peak: +el("peak").value,
		},
		schema.firmware,
	);
}
function teaching(idle) {
	const panel = el("teach");
	panel.hidden = profiles.data.mode !== "oscillate";
	if (panel.hidden) return;
	for (const key of ["a", "b"]) {
		const button = el(`mark-${key}`);
		button.disabled = !(
			idle &&
			last.ready &&
			last.gate_off &&
			last.teach != null
		);
		button.textContent = `Set ${key.toUpperCase()}${marks[key] != null ? " ✓" : ""}`;
	}
	const { preview, issue } = cyclePlan();
	const offset =
		marks.a != null && last?.teach != null
			? "From A " +
				(((last.teach - marks.a) * 360) / 131072).toFixed(2) +
				"° · "
			: "";
	el("mark-status").textContent =
		idle || !token
			? offset + (issue || "Ready at endpoint")
			: "Marks locked during motion";
	el("cycle-preview").textContent = preview || "";
}
function used(key) {
	return (
		(!leg.value ||
			!["target_speed", "period", "second_period"].includes(key)) &&
		(!formula.active || (key !== profiles.spec.target && key !== "duration"))
	);
}
function motionIssue() {
	const interlock = formula.issue(last) || balanceIssue() || calibrationIssue();
	if (interlock) return interlock;
	const issue =
		sweepIssue() ||
		snapIssue() ||
		(profiles.data.mode === "oscillate" && cyclePlan().issue);
	if (issue) return issue;
	const invalid = profiles.spec.active.find(
		(key) => used(key) && !input(key).validity.valid,
	);
	if (invalid)
		return `Check ${invalid} (${spec(invalid).label}) for ${profiles.spec.label}.`;
	if (profiles.spec.active.includes("b0") && el("b0").value === "")
		return "Enter the output acceleration per amp for this setup.";
	return "";
}
function signedLimits(key) {
	const field = input(key);
	const def = spec(key);
	const cap = +el(def.limit).value - (def.limit === "travel" ? def.step : 0);
	const max = Math.max(0, cap);
	field.min = -max.toFixed(6);
	field.max = max.toFixed(6);
	field.step = def.step;
}
function liveLimits() {
	for (const key of profiles.spec.live ?? []) {
		signedLimits(key);
		const field = el(key);
		if (field.type === "range") {
			el(`${key}-now`).textContent = field.value;
			field.parentElement.style.setProperty(
				"--level",
				`${50 + (50 * field.valueAsNumber) / (+field.max || 1)}%`,
			);
		} else showBounds(key);
	}
}
function limits() {
	const { active, target } = profiles.spec;
	const peak = el("peak");
	const sustained = el("sustained");
	sustained.max = Math.min(spec("sustained").max, +peak.value);
	if (
		active.includes("peak") &&
		+sustained.value > +sustained.max &&
		peak.validity.valid
	)
		sustained.value = sustained.max;
	el("peak-baseline").hidden = sustained.valueAsNumber !== peak.valueAsNumber;
	percentSlider("peak", maxCurrent);
	if (target) {
		signedLimits(target);
		physicalSlider("target", el("slider"));
	}
	for (const key of formKeys) {
		if (
			spec(key).slider ||
			!(key in profiles.data.shared || key in profiles.local)
		)
			continue;
		showBounds(key);
	}
	liveLimits();
}
function setMode(name, calibrating = false) {
	if (!calibrating) leg.value = "";
	el("leg-info").hidden = !calibrating;
	el("leg-clear").value = "";
	el("clear-label").textContent =
		leg.value === "0"
			? "Verify both arcs and clearance."
			: "Verify full rotation, cable routing and coast-down clearance.";

	const entering = !balancing() || el("pendulum").hidden;
	if (name !== profiles.data.mode) delete marks.zero;
	lab.mode(name);
	profiles.data.mode = name;
	upright = null;
	const { active, target, groups, live = [] } = profiles.spec;
	for (const btn of modes)
		btn.setAttribute("aria-pressed", String(btn.dataset.mode === name));
	el("mode-title").textContent = profiles.spec.label;
	el("pendulum-button").setAttribute("aria-pressed", String(balancing()));
	if (balancing() && entering) calibration.refresh();
	for (const [id, defaultLabel, stage, label] of [
		["limits", "Limits", "evidence", "Evidence"],
		["ladrc", "LADRC", "balance", "Zero"],
		["motion", "Motion ↓", "formula", "Excitation ↓"],
	]) {
		const link = el(`nav-${id}`);
		link.hidden = id === "motion" && name === "balance";
		link.href = `#${balancing() ? stage : id}`;
		link.textContent = balancing() ? label : defaultLabel;
	}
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
		if (visible) field.value = live.includes(key) ? 0 : profiles.get(key);
	}
	el("target").closest(".control").hidden = el("target").disabled = !target;
	if (target) {
		el("unit").replaceChildren(...fieldLabel(target, spec(target)));
		el("target").value = profiles.get(target);
	}
	el("spring").hidden = !live.length;
	el("probe-info").hidden = name !== "probe";
	el("sweep-time").hidden = !profiles.sweeping;
	el("speed-note").hidden = !active.includes("speed");
	el("speed-note").textContent = groups.includes("ladrc")
		? "Limits accelerating current. Overshoot is possible."
		: "Trips on overspeed.";
	if (calibrating) {
		el("lab-mode").hidden = true;
		el("target").closest(".control").hidden = true;
	}
	el("period-note").hidden =
		el("fields-teach").hidden =
		el("profile").hidden =
		el("profile").labels[0].hidden =
			calibrating;
	limits();
	update();
}
leg.oninput = (event) => {
	event.stopPropagation();
	setMode(
		leg.value
			? leg.value === "0"
				? "oscillate"
				: "velocity"
			: profiles.data.mode,
		!!leg.value,
	);
};
el("leg-clear").oninput = (event) => {
	event.stopPropagation();
	update();
};
for (const b of modes)
	b.onclick = () => {
		setMode(b.dataset.mode);
		b.blur();
		// A shared gain may be valid to save but too high for a probe.
		preferences.edit(profiles.data);
	};
el("slider").oninput = () => {
	el("target").value = el("slider").value;
};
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
		sweepIssue() ||
		!profiles.keys
			.filter(used)
			.every(
				(key) =>
					input(key).validity.valid ||
					(key in profiles.data.shared &&
						input(key).valueAsNumber === profiles.get(key)),
			)
	)
		return null;
	for (const key of profiles.keys.filter(used))
		profiles.set(key, input(key).value);
	profiles.data.shared.idle_current =
		el("idle_current").value === "" ? null : el("idle_current").valueAsNumber;
	return profiles.data;
}
function restorePreferences(data, review = "") {
	profiles = new Profiles(schema, data);
	el("settings-review").textContent = review;
	el("idle_current").value = data.shared.idle_current ?? "";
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
for (const container of ["config", "spring"]) {
	el(container).addEventListener("input", (event) => {
		if (event.target.id === "lab-select" || event.target.closest("#formula"))
			return;
		if (profiles.spec.live?.includes(event.target.id)) {
			liveLimits();
			return;
		}
		limits();
		preferences.edit();
		update();
	});
}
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
	upright = null;
	gravity = null;
	snaps = null;
	clearTimeout(watchdog);
	clearTimeout(ackTimer);
	if (token) post("disconnect").catch(() => {});
	connection?.abort();
	connection = null;
	encoderFrame = undefined;
	el("leg-clear").value = "";
	token = "";
	pending = "";
	last = null;
	percentVoltages.clear();
	for (const id of ["q_voltage-pct", "d_voltage-pct"]) el(id).disabled = true;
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
	warnings(last.warnings);
	if (notice && (!holdWarning || !notice.startsWith("Trace received")))
		holdWarning = notice;
	if (confirmed || last.state === "fault" || notice) clearTimeout(ackTimer);
	// Keep the same input held through the planned STOP only. The server
	// requires fresh echoes even with the gates off, and derives the target.
	const restarting =
		profiles.sweeping &&
		!upright &&
		heldBy !== null &&
		confirmed &&
		gravity?.waiting &&
		gravity.run === last.run &&
		!notice &&
		last.state !== "fault";
	if (
		restarting &&
		last.state === "idle" &&
		last.gate_off &&
		last.ready &&
		Number.isFinite(gravity.move) &&
		!document.hidden
	) {
		upright = gravity;
		runCommand = { ...runCommand, mode: 5, goal: upright.move };
		begin("start", { gravity: "up", reference: upright.run });
	}
	if (
		last.state === "fault" ||
		notice ||
		(confirmed && last.state === "idle" && !restarting)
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
	} else if (restarting && !upright) {
		message("Moving upright after gate-off. Release to cancel.");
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
		(restarting || ["offsets", "drive"].includes(last.state)) &&
		(lastKeep == null ||
			(last.tick - lastKeep) >>> 0 >=
				(profiles.spec.live || snaps || lab.selected() !== undefined
					? 1
					: supervision.keep_ms * telemetry.ticks_ms))
	) {
		lastKeep = last.tick;
		send("keep", {
			run: last.run,
			push: lab.payload(),
			target: profiles.spec.live ? liveTarget() : undefined,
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
				if ("rod" in data) rodModel(data.rod);
				gravity = data.gravity ?? null;
				snaps = data.snaps ?? null;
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
	if (balancing()) more.rig_version = schema.rig.version;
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
	upright = null;
	rehearsedVersion = learning() ? profiles.spec.version : null;
	begin("test", { balance: balancing(), learn: learning() });
};
function run(source) {
	if (heldBy !== null || hold.disabled || document.hidden || motionIssue())
		return;
	// Only the fields this mode shows. A hidden field must never block a run.
	for (const input of document.querySelectorAll(
		"#config input, #spring input",
	)) {
		if (input.disabled || input.closest("[hidden]")) continue;
		if (!input.checkValidity()) {
			message(`Check ${input.id}: ${input.validationMessage}`, true);
			input.reportValidity();
			return;
		}
	}
	plot.resume();
	if (!readForm()) {
		message(
			sweepIssue() || "Settings could not be read. Check the fields.",
			true,
		);
		return;
	}
	heldBy = source;
	const settings = formula.apply(lab.settings(profiles.command()));
	if (leg.value) {
		const { rpm, duration } = calibrationPlan();
		settings.duration = duration;
		settings.goal = Math.round(rpm * spec("target_speed").scale);
	}
	lab.reset();
	runCommand = settings;
	upright = null;
	gravity = null;
	snaps = null;
	begin(
		"start",
		leg.value
			? {
					settings,
					calibration: Number(leg.value),
					clearance: el("leg-clear").value === "yes",
					...(leg.value === "0" ? { oscillation: cyclePlan().plan } : {}),
				}
			: profiles.sweeping
				? {
						settings,
						gravity: "sweep",
						snap_speed: profiles.local.snap_speed,
						snap_period: profiles.local.snap_period,
					}
				: balancing()
					? { settings, balance: { zero: marks.zero, run: marks.run } }
					: profiles.data.mode === "oscillate"
						? { settings, oscillation: cyclePlan().plan }
						: { settings, experiment: lab.selected() },
	);
	el("leg-clear").value = "";
}
function stop() {
	if (!token) return;
	el("leg-clear").value = "";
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
			![el("angle"), el("bias")].includes(e.target))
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
el("connect").disabled = el("idle_current").disabled = true;
setMode(profiles.data.mode);
preferences.load().finally(() => {
	loading = false;
	el("connect").disabled = el("idle_current").disabled = false;
	update();
});
