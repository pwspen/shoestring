import { currentTrip, historyPoint, motorChart } from "./motor-chart.js";
import { sharedSettings } from "./motor-settings.js";
import { stopRecorder } from "./motor-trace.js";

const el = (id) => document.getElementById(id);
const hold = el("hold");
const recorder = stopRecorder();
const modes = [...document.querySelectorAll("[data-mode]")];
const goals = [100, 0.25, 1];
let loading = true;
let mode = 1,
	token = "",
	seq = 0,
	connection,
	watchdog,
	last,
	historyRows = [];
let velocityCommand,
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
	el("test").textContent = last?.checked
		? "Recheck with gates off"
		: "Check with gates off";
	hold.disabled = !held && !(idle && last.checked && last.ready);
	hold.toggleAttribute("data-held", held);
	el("hold-label").textContent = held ? "Release to stop" : "Hold to run";
	el("stop").disabled = !token || state === "fault";
	const physical = state === "drive" || state === "stopping";
	el("axis-report").hidden = !(last?.version >= 3) || !physical;
	if (!el("axis-report").hidden) {
		el("axis-report").textContent =
			`PI output · q ${(last.vq_mv / 1000).toFixed(3)} V · d ${(last.vd_mv / 1000).toFixed(3)} V · ${last.version === 5 ? "warning thresholds" : "tracking limits"} q ${last.qe} / d ${last.de} mA`;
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
			if (/^[A-Z_]+$/.test(code)) trips.set(code, term.parentElement);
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
			? `PI output · q ${sample.vq_mv} mV / d ${sample.vd_mv} mV · ${sample.version === 5 ? "Warning thresholds" : "Tracking limits"} q ${sample.qe} / d ${sample.de} mA`
			: "";
	el("trip-rule").textContent = decay
		? "Stop needed zero demand and |d| + |q| below 150 mA for 40 consecutive cycles within 30 ms. The final reading alone cannot show the streak."
		: "q error = requested − measured. Both axes share a 200-cycle timer. The code identifies the axes outside tolerance on the final sample.";
	if (sample.version === 5) {
		el("trip-rule").textContent =
			`The readings are from the final cycle. ${row?.lastElementChild.textContent ?? ""}`;
		el("trip-name").textContent = `${sample.fault} · Final cycle`;
	} else if (decay)
		el("trip-name").textContent = `DECAY · ${sum} mA combined at shutdown`;
	el("snapshot").open = true;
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
	adjustable = version >= 3;
	el("firmware").textContent = adjustable
		? `SERVO${version} · ${recording ? "20 kHz recorder" : "50 Hz reports only"}`
		: "SERVO2 · Install SERVO3 for adjustable limits";
	el("vp").max = version >= 4 ? "10" : "0.5";
	el("p-range").textContent =
		version >= 4
			? "Velocity P range 0.01–10. High gains can oscillate even at low speed."
			: "Velocity P range 0.01–0.5. Higher gains require SERVO4.";
	el("power-method").textContent =
		version >= 4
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
		group.hidden = version !== 5;
	for (const group of document.querySelectorAll("[data-legacy]"))
		group.hidden = version === 5;
	el("legacy-tracking").hidden = !adjustable || version === 5;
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
// mA and mV are the only values sent to the server. Both current inputs
// use the motor/firmware ceiling, even when a run has a lower q limit.
const maxCurrent = +el("ma").max;
function showPercent(id, full) {
	const absolute = el(id).valueAsNumber;
	const pct = el(`${id}-pct`);
	const above = absolute > full;
	pct.placeholder = above ? ">100" : "";
	pct.value =
		!Number.isFinite(absolute) || above
			? ""
			: String(Number(((absolute / full) * 100).toFixed(2)));
}
function fromPercent(id, full, units) {
	const pct = el(`${id}-pct`);
	pct.placeholder = "";
	const value = pct.valueAsNumber;
	el(id).value =
		!Number.isFinite(value) || !pct.validity.valid
			? ""
			: String(Math.round((value / 100) * full * units) / units);
}
function voltageBudget(idle) {
	if (!last || !Number.isFinite(last.bus) || last.bus <= 0) {
		el("budget").textContent = "Connect to read the voltage range.";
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
			showBounds(id, ` · ${Number((10 / full).toFixed(2))}–100%`);
			if (percentVoltages.has(id)) fromPercent(id, full, 1000);
			else showPercent(id, full);
		}
	}
	const label = `100% = ${full.toFixed(2)} V ${adjustable ? "combined" : "per axis"} · ${volts.toFixed(2)} V bus`;
	const q = el("mv").valueAsNumber;
	const d = el("md").valueAsNumber;
	if (!adjustable || !Number.isFinite(q + d)) {
		el("budget").textContent = label;
		return;
	}
	const scale = Math.min(1, radius / Math.hypot(q, d));
	el("budget").textContent =
		`${label}. Effective q ${(q * scale).toFixed(3)} V / d ${(d * scale).toFixed(3)} V${scale < 1 ? " (scaled together)" : ""}. Percentage edits follow the bus until Run.`;
}
function previewP() {
	const box = el("p-preview");
	box.hidden = mode !== 1;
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
function showBounds(id, extra = "") {
	const field = el(id);
	const label = field.labels[0];
	let hint = label.querySelector(".bounds");
	if (!hint) {
		hint = document.createElement("span");
		hint.className = "bounds";
		hint.id = `${id}-bounds`;
		label.append(hint);
		field.setAttribute("aria-describedby", hint.id);
	}
	const text = `${+field.min} to ${+field.max}${extra}`;
	if (hint.textContent !== text) hint.textContent = text;
}
function limits() {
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
	const step = mode === 0 ? 1 : 0.01;
	for (const name of ["slider", "target"]) {
		const x = el(name);
		x.max = range;
		x.min = -range;
		x.step = step;
	}
	el("slider").value = el("target").value;
	el("min").textContent = `−${range}`;
	el("max").textContent = `+${range}`;
	el("unit").textContent = [
		"q current · mA",
		"Target · rpm",
		"Relative move · °",
	][mode];
	el("torque-percent").hidden = el("target-pct").disabled = mode !== 0;
	if (mode === 0) showPercent("target", maxCurrent);
	const pct =
		mode === 0 ? Number(((range / maxCurrent) * 100).toFixed(2)) : 100;
	el("target-pct").min = -pct;
	el("target-pct").max = pct;
	showBounds("target", mode === 0 ? ` · ±${pct}%` : "");
	showBounds("ma", " · 0.71–100%");
	for (const id of [
		"mv",
		"md",
		"mrpm",
		"accel",
		"travel",
		"qe",
		"de",
		"cp",
		"ci",
		"vp",
		"vi",
		"vd",
		"pp",
	])
		showBounds(id);
	previewP();
}
el("vp").oninput = previewP;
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
el("slider").oninput = () => {
	el("target").value = el("slider").value;
	if (mode === 0) showPercent("target", maxCurrent);
	previewP();
};
el("target").oninput = () => {
	el("slider").value = el("target").value;
	if (mode === 0) showPercent("target", maxCurrent);
	previewP();
};
el("target-pct").oninput = () => {
	fromPercent("target", maxCurrent, 1);
	el("slider").value = el("target").value;
};
el("ma-pct").oninput = () => {
	fromPercent("ma", maxCurrent, 1);
	limits();
};
el("ma").oninput = () => {
	showPercent("ma", maxCurrent);
	limits();
};
el("mrpm").oninput = el("travel").oninput = limits;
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
showPercent("ma", maxCurrent);
limits();
const scales = {
	ma: 1,
	mrpm: 1000,
	mv: 1000,
	cp: 1000,
	ci: 1,
	vp: 1000,
	vi: 1000,
	vd: 1000000,
	pp: 1,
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
	if (mode === 1) values.mrpm = Math.round(+el("mrpm").max * 1000);
	if (mode !== 2) values.travel = 10000;
	if (mode !== 1) values.accel = 5968;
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
		el(name).value = data[name] / scale;
	for (const [i, value] of data.goals.entries())
		goals[i] = value / (i ? 1000 : 1);
	el("idle-ma").value = data.idle_ma ?? "";
	showPercent("ma", maxCurrent);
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
el("config").addEventListener("input", preferences.edit);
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
	percentVoltages.clear();
	for (const id of ["mv-pct", "md-pct"]) {
		el(id).disabled = true;
		el(id).value = "";
		el(id).placeholder = "";
	}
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
				historyRows.push(historyPoint(s, last));
			last = s;
			break;
		}
		historyRows.push(historyPoint(s, last, velocityCommand));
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
					? "Hold the Run button or Space to move. Release to stop."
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
					velocityCommand = null;
					historyRows = [];
					recorder.clear();
					el("connect").blur();
					el("connect").disabled = false;
					message("Waiting for paired XDrive…");
					update();
					plot.reset();
				} else {
					samples.push(...data.samples);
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
	if (heldBy !== null || hold.disabled || document.hidden) return;
	for (const input of el("config").querySelectorAll("input")) {
		if (!input.checkValidity()) {
			const group = input.closest("details");
			if (group) group.open = true;
			input.reportValidity();
			return;
		}
	}
	plot.resume();
	heldBy = source;
	const settings = config();
	velocityCommand =
		settings.mode === 1 && adjustable
			? { goal: settings.goal, accel: settings.accel }
			: null;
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
