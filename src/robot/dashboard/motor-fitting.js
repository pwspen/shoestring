import { describe } from "./motor-hardware.js";

const el = (id) => document.getElementById(id);
const node = (tag, text, cls = "") =>
	Object.assign(document.createElement(tag), {
		textContent: text,
		className: cls,
	});
const fmt = (x) =>
	x == null ? "Unresolved" : Number(x.toPrecision(5)).toString();
const status = el("status");
const initial = new URLSearchParams(location.search).getAll("id");
let pinned;
let spec,
	busy = false,
	revision = 0;
const records = new Map(),
	controls = new Map(),
	models = new Map();
const modes = {
	0: "Torque",
	1: "Velocity",
	2: "Position",
	3: "Impedance",
	6: "Arc",
	8: "Identify links",
};
async function api(path, body) {
	const res = await fetch(
		`/motor/${path}`,
		body
			? {
					method: "POST",
					headers: { "Content-Type": "application/json" },
					body: JSON.stringify(body),
				}
			: {},
	);
	const data = await res.json();
	if (!res.ok) throw Error(data.error);
	return data;
}
function selection() {
	const request = {
		train: [],
		test: [],
		models: [],
		parameters: {},
		version: spec.hardware.version,
	};
	for (const [key, { role }] of records)
		if (role.value) request[role.value].push(key);
	for (const [name, box] of models) if (box.checked) request.models.push(name);
	for (const [name, { method, fields }] of controls) {
		const p = { method: method.value };
		for (const [key, input] of Object.entries(fields))
			if (!input.disabled)
				p[key] =
					input.value === input.defaultValue
						? Number(input.title)
						: input.valueAsNumber;
		request.parameters[name] = p;
	}
	return request;
}
function update() {
	revision++;
	el("results").replaceChildren();
	status.textContent = "";
	const links = [...models].some(
		([key, box]) => box.checked && key !== "rigid",
	);
	for (const [key, { row, method, fields }] of controls) {
		row.hidden = spec.links.includes(key) && !links;
		fields.value.disabled = method.value === "sweep";
		fields.low.disabled = fields.high.disabled = method.value === "fixed";
		fields.steps.disabled = method.value !== "sweep";
	}
	const { models: enabled, parameters, train, test } = selection();
	if (
		pinned &&
		[...train, ...test].some(
			(key) => (records.get(key).frame || key) !== pinned,
		)
	) {
		const down = controls.get("down_deg");
		down.method.value = "fit";
		down.fields.value.value = 0;
		pinned = null;
		update();
		status.textContent =
			"Released the previous down angle because the encoder frame changed.";
		return;
	}
	const cases = enabled.reduce(
		(count, m) =>
			count +
			Object.entries(parameters).reduce(
				(n, [key, p]) =>
					n *
					(p.method === "sweep" && !(m === "rigid" && spec.links.includes(key))
						? p.steps
						: 1),
				1,
			),
		0,
	);
	el("budget").textContent =
		`${cases || 0} of ${spec.max_cases} model and sweep combinations. Selection uses training error only.`;
	el("selection").textContent =
		`${train.length} training · ${test.length} validation · up to ${spec.maximum} runs`;
	el("validation").textContent = test.length
		? "Predicts the validation runs"
		: train.length > 1
			? "Predicts each run from the others"
			: "Predicts the last quarter from the rest";
	el("fit").disabled =
		busy ||
		!train.length ||
		train.length + test.length > spec.maximum ||
		!cases ||
		cases > spec.max_cases;
}
function parameters() {
	pinned = null;
	const table = el("parameters").querySelector("tbody");
	table.replaceChildren();
	for (const [key, [label, value, low, high, choice]] of Object.entries(
		spec.parameters,
	)) {
		const row = table.insertRow();
		row.insertCell().textContent = label;
		const method = document.createElement("select");
		for (const k of ["fixed", "fit", "sweep"])
			method.add(new Option(k[0].toUpperCase() + k.slice(1), k));
		method.value = choice;
		method.setAttribute("aria-label", `${label} method`);
		row.insertCell().append(method);
		const edit = () => {
			if (key === "down_deg") pinned = null;
			update();
		};
		method.onchange = edit;
		const fields = {};
		for (const [name, v] of Object.entries({ value, low, high, steps: 5 })) {
			const field = Object.assign(document.createElement("input"), {
				type: "number",
				step: name === "steps" ? 1 : "any",
				defaultValue: fmt(v),
				title: String(v),
				required: true,
			});
			field.setAttribute("aria-label", `${label} ${name}`);
			field.oninput = edit;
			fields[name] = field;
			row.insertCell().append(field);
		}
		controls.set(key, { row, method, fields });
	}
	update();
}
function list(runs) {
	const roles = new Map([...records].map(([id, r]) => [id, r.role.value]));
	records.clear();
	el("runs").replaceChildren();
	for (const run of runs) {
		const cfg = run.settings;
		if (!spec.modes.includes(cfg.mode) || cfg.experiment != null) continue;
		const line = node("div", "", "record");
		const title = `${new Date(run.started * 1000).toLocaleString()} · ${modes[cfg.mode]}`;
		const label = node("div", title);
		const frame = cfg.encoder_frame;
		const motion =
			cfg.formula?.expression != null
				? `${cfg.formula.expression} ${cfg.formula.unit} · `
				: cfg.mode === 1 && cfg.goal
					? `${cfg.goal / 1000} rpm · `
					: cfg.mode === 6
						? `${cfg.goal / 1000}° · `
						: "";
		label.append(
			node(
				"small",
				motion +
					(frame
						? `Frame ${frame.slice(0, 6)}.${frame.split(".")[1]}`
						: "Legacy · run-relative") +
					" · " +
					run.outcome +
					(run.gaps ? " · gaps" : "") +
					` · ${run.hardware?.name ?? "Unknown hardware"}`,
			),
		);
		const role = document.createElement("select");
		role.setAttribute("aria-label", title);
		for (const [name, key] of [
			["Omit", ""],
			["Train", "train"],
			["Validate", "test"],
		])
			role.add(new Option(name, key));
		role.disabled =
			// The first sweeps name the pendulum design instead.
			(!run.hardware && cfg.mode !== 8) || run.outcome === "Recording";
		if (!role.disabled)
			role.value =
				roles.get(run.id) ?? (initial.includes(run.id) ? "train" : "");
		role.onchange = () => {
			update();
			matchHardware();
		};
		line.append(label, role);
		el("runs").append(line);
		records.set(run.id, {
			role,
			title,
			frame,
			hardware: run.hardware,
			clean: ["Idle", "Time limit"].includes(run.outcome),
		});
	}
	if (!records.size)
		el("runs").append(
			node(
				"p",
				"No motion recordings yet. Start with a supervised arc, then refresh here.",
			),
		);
	update();
}
// Estimates can change between runs of one load. Its dimensions cannot.
const loadOf = ({ kind, values }) =>
	JSON.stringify([kind, ...spec.dimensions.map((key) => values[key])]);
function selectLoad() {
	const [first] = selection().train;
	const wanted = loadOf(records.get(first)?.hardware ?? spec.hardware);
	let room = spec.maximum - selection().test.length;
	for (const { role, hardware, clean } of records.values()) {
		if (role.disabled || role.value === "test") continue;
		const match = clean && hardware && loadOf(hardware) === wanted;
		role.value = match && room-- > 0 ? "train" : "";
	}
	update();
	matchHardware();
}
el("select-load").onclick = selectLoad;
el("clear").onclick = () => {
	for (const { role } of records.values()) role.value = "";
	update();
};
// Parameters start from the hardware of the first training run.
async function matchHardware() {
	const [key] = selection().train;
	const version = key && records.get(key).hardware?.version;
	if (!key || version === spec.hardware.version) return;
	try {
		const config = await api(`fitting/config?run=${encodeURIComponent(key)}`);
		if (selection().train[0] !== key) return;
		configure(config);
	} catch (err) {
		status.textContent = err.message;
	}
}
function configure(config) {
	const chosen = [...models].filter(([, box]) => box.checked).map(([id]) => id);
	spec = config;
	el("geometry").textContent =
		`${spec.hardware.name} · ${describe(spec.hardware)}`;
	el("models").replaceChildren();
	models.clear();
	controls.clear();
	const usable = chosen.filter((id) => id in spec.models);
	if (!usable.length)
		usable.push("nonlinear" in spec.models ? "nonlinear" : "rigid");
	for (const [id, name] of Object.entries(spec.models)) {
		const label = node("label", ""),
			box = Object.assign(document.createElement("input"), {
				type: "checkbox",
				checked: usable.includes(id),
			});
		label.append(box, name);
		el("models").append(label);
		models.set(id, box);
		box.onchange = update;
	}
	parameters();
}
function table(columns, rows) {
	const wrap = node("div", "", "scroll"),
		t = node("table", "");
	const header = t.createTHead().insertRow();
	for (const text of columns) header.append(node("th", text));
	const body = t.createTBody();
	for (const values of rows) {
		const row = body.insertRow();
		for (const value of values) row.insertCell().textContent = value;
	}
	wrap.append(t);
	return wrap;
}
function plot(title, points, [ix, iy], unit, curve = []) {
	const make = (tag, attrs, text = "") => {
		const obj = document.createElementNS("http://www.w3.org/2000/svg", tag);
		for (const [k, v] of Object.entries(attrs)) obj.setAttribute(k, v);
		obj.textContent = text;
		svg.append(obj);
	};
	const box = node("div", "");
	const svg = document.createElementNS("http://www.w3.org/2000/svg", "svg");
	svg.setAttribute("viewBox", "0 0 440 154");
	svg.setAttribute("role", "img");
	svg.setAttribute("aria-label", title);
	const extent = Math.max(
		1,
		...points.map((p) => Math.abs(p[iy])),
		...curve.map((p) => Math.abs(p[1])),
	);
	const reach = Math.max(1, ...points.map((p) => Math.abs(p[ix])));
	const [lo, hi] = ix ? [-reach, reach] : [0, 360];
	const x = (v) => 43 + (383 * (v - lo)) / (hi - lo);
	const y = (v) => 67 - (55 * v) / extent;
	make("path", { d: "M 43 67 H 426", stroke: "#99adbc" });
	for (const p of points)
		make("circle", {
			cx: x(p[ix]),
			cy: y(p[iy]),
			r: 1.6,
			opacity: 0.35,
			fill: "#05796d",
		});
	if (curve.length)
		make("polyline", {
			points: curve.map((p) => `${x(p[0])},${y(p[1])}`).join(" "),
			fill: "none",
			stroke: "#bc501d",
			"stroke-width": 2,
		});
	for (const [a, b, anchor, text] of [
		[40, 16, "end", extent.toFixed(0)],
		[40, 71, "end", "0"],
		[40, 126, "end", (-extent).toFixed(0)],
		[43, 146, "start", `${lo.toFixed(0)} ${unit}`],
		[426, 146, "end", `${hi.toFixed(0)} ${unit}`],
	])
		make(
			"text",
			{ x: a, y: b, fill: "#405970", "font-size": 10, "text-anchor": anchor },
			text,
		);
	box.append(node("h3", title), svg);
	return box;
}
function zeros(result, box) {
	if (!result.zeros.length) return;
	const reported = new Map([...records].map(([id, r]) => [r.frame || id, id]));
	const label = (frame) => {
		const run = records.get(reported.get(frame));
		return run?.frame
			? `${frame.slice(0, 6)}.${frame.split(".")[1]}`
			: run.title;
	};
	box.append(
		node("h3", "Down by encoder session"),
		table(
			["Session", "Down · °", "Std. error"],
			result.zeros.map((z) => [label(z.frame), fmt(z.down), fmt(z.stderr)]),
		),
	);
	if (result.zeros.length === 1) {
		const [{ frame, down: angle }] = result.zeros;
		const down = controls.get("down_deg");
		const pin = node("button", "Fix down for next fit");
		pin.onclick = () => {
			pinned = frame;
			down.method.value = "fixed";
			down.fields.value.value = angle;
			down.fields.value.defaultValue = down.fields.value.title = String(angle);
			update();
		};
		box.append(pin);
	}
	// The newest session is the only one the shaft can still be in.
	const newest = [...records.values()].find((r) => r.frame)?.frame;
	const live = result.zeros.find((z) => z.frame === newest);
	const complete =
		result.model ===
		(spec.hardware.kind === "pendulum" ? "nonlinear" : "rigid");
	if (!live?.resolved || !complete || !spec.installed) return;
	const send = node("button", "Show down on motor page");
	send.onclick = () => {
		localStorage.setItem(
			"shaft-down",
			JSON.stringify({
				frame: live.frame,
				version: spec.hardware.version,
				angle: live.down,
			}),
		);
		send.textContent = "Shared with this encoder session";
	};
	box.append(send);
}
function adoption(result, box) {
	if (!result.adopt.length) return;
	box.append(node("h3", "Save to hardware"));
	if (!spec.installed) {
		box.append(
			node("p", "Install this load on the motor page to save estimates to it."),
		);
		return;
	}
	const area = node("div", "", "options");
	const selected = new Map();
	for (const key of result.adopt) {
		const checkbox = Object.assign(document.createElement("input"), {
			type: "checkbox",
			checked: true,
		});
		const label = node("label", "");
		const [name, before] = spec.parameters[key];
		label.append(
			checkbox,
			` ${name} · ${fmt(before)} → ${fmt(result.values[key])}`,
		);
		area.append(label);
		selected.set(key, checkbox);
	}
	const apply = node("button", "Save selected");
	const message = node("p", "");
	apply.onclick = async () => {
		const rig = spec.hardware;
		const keys = [...selected].filter(([, c]) => c.checked).map(([k]) => k);
		if (!keys.length) {
			message.textContent = "Select at least one estimate.";
			return;
		}
		if (!confirm(`Save these estimates to ${rig.name}?`)) return;
		const values = { ...rig.values };
		const fitted = { ...rig.fitted };
		for (const k of keys)
			(spec.fitted.includes(k) ? fitted : values)[k] = Number(
				fmt(result.values[k]),
			);
		apply.disabled = true;
		try {
			await api("hardware", {
				action: "save",
				id: rig.id,
				name: rig.name,
				kind: rig.kind,
				version: rig.version,
				values,
				fitted,
				measured: rig.measured.filter((k) => !keys.includes(k)),
			});
			message.textContent = "Saved. Reload the motor page to use them.";
			spec = await api("fitting/config");
		} catch (err) {
			apply.disabled = false;
			message.textContent = err.message;
		}
	};
	box.append(
		node(
			"p",
			`Disconnect USB first. Terms fitted together belong together. Inertia, gravity, bias and viscous drag are kept beside the dimensions and feed the disturbance split, not the controller gain.${spec.hardware.kind === "pendulum" ? " Changing motor drag or torque per amp means the pendulum firmware must be deployed again before Balance." : ""}`,
		),
		area,
		apply,
		message,
	);
}
function starts({ forward, reverse, notes, runs }, box) {
	box.append(node("h3", "Breakaway from rest · mA"));
	if (!runs.length) {
		box.append(
			node(
				"p",
				"No clean start in these runs. It needs a 1 kHz trace that begins with the shaft still.",
			),
		);
		return;
	}
	const ma = (v) => (v == null ? "—" : v.toFixed(0));
	box.append(
		table(
			["Direction", "Starts", "Median", "Middle 50%", "Held-out error"],
			[
				["Forward", forward],
				["Reverse", reverse],
			].map(([name, s]) => [
				name,
				s.count,
				ma(s.median),
				s.count ? `${ma(s.q1)} to ${ma(s.q3)}` : "—",
				ma(s.error),
			]),
		),
		node(
			"p",
			`Peak 5 ms current before rotor motion, less the fitted gravity and bias. ${notes.join(" ")}`,
		),
	);
}
function show(data) {
	const root = el("results");
	root.replaceChildren();
	const summary = node("section", "");
	summary.append(
		node("h2", "Prediction of unseen motion"),
		table(
			["Model", "Fit · mA", "Saved hardware · mA", "R²", "Training · mA"],
			data.results.map((r) => [
				spec.models[r.model],
				fmt(r.test),
				fmt(r.before),
				r.r2.toFixed(3),
				fmt(r.train),
			]),
		),
	);
	const volts = data.back_emf;
	if (volts)
		summary.append(
			node(
				"p",
				`Voltage against speed gives ${fmt(volts.nm_a)} N·m/A before gear losses (R² ${volts.r2.toFixed(3)}). Current alone cannot tell torque per amp from the other terms.`,
			),
		);
	for (const { key, reason } of data.skipped)
		summary.append(
			node("p", `Left out ${records.get(key).title}: ${reason}`, "warning"),
		);
	root.append(summary);
	for (const result of data.results) {
		const box = node("article", "");
		box.append(node("h2", spec.models[result.model]));
		if (result.warnings.length)
			box.append(node("p", result.warnings.join("\n"), "warning"));
		const rows = Object.keys(spec.parameters)
			.filter((key) => key in result.values)
			.filter((key) => key !== "down_deg" || !result.zeros.length)
			.map((key) => [
				spec.parameters[key][0],
				controls.get(key).method.value,
				fmt(result.values[key]),
				key in result.stderr ? fmt(result.stderr[key]) : "—",
			]);
		box.append(table(["Parameter", "Method", "Estimate", "Std. error"], rows));
		zeros(result, box);
		const charts = node("div", "", "charts");
		charts.append(
			plot("Drag · mA vs speed", result.points, [1, 3], "rpm", result.curve),
			plot("Error · mA vs angle from down", result.points, [0, 2], "°"),
		);
		box.append(charts);
		starts(result.breakaway, box);
		adoption(result, box);
		const detail = node("details", "");
		detail.append(
			node("summary", "Prediction by run"),
			table(
				["Run", "Fit · mA", "Saved · mA", "Signal · mA", "Used", "Notes"],
				result.runs.map((r) => [
					records.get(r.key).title,
					fmt(r.rms),
					fmt(r.before),
					fmt(r.spread),
					`${Math.round(100 * r.used)}%`,
					[...r.notes, ...(r.own_zero ? ["Zero from this run."] : [])].join(
						" ",
					),
				]),
			),
		);
		box.append(detail);
		if (result.cases.length > 1) {
			const detail = node("details", "");
			const keys = Object.keys(result.cases[0].choice);
			detail.append(
				node("summary", `Review ${result.cases.length} sweep results`),
				table(
					[...keys.map((k) => spec.parameters[k][0]), "Training RMS · mA"],
					result.cases.map((c) => [
						...keys.map((k) => fmt(c.choice[k])),
						fmt(c.train),
					]),
				),
			);
			box.append(detail);
		}
		root.append(box);
	}
	summary.scrollIntoView({ block: "nearest" });
}
el("fit").onclick = async () => {
	const current = revision;
	busy = true;
	el("fit").disabled = true;
	status.textContent = "Fitting recorded motion…";
	try {
		const data = await api("fitting", selection());
		if (current === revision) {
			status.textContent = "";
			show(data);
		}
	} catch (err) {
		status.textContent = err.message;
	} finally {
		busy = false;
		if (current === revision) el("fit").disabled = false;
		else update();
	}
};
async function load() {
	try {
		const [config, log] = await Promise.all([
			api("fitting/config"),
			api("runs"),
		]);
		configure(config);
		list(log.runs);
		matchHardware();
		el("refresh").onclick = async () => {
			try {
				list((await api("runs")).runs);
			} catch (err) {
				status.textContent = err.message;
			}
		};
		el("reset").onclick = parameters;
	} catch (err) {
		status.textContent = err.message;
	}
}
load();
