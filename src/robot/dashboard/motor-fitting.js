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
const modes = { 1: "Velocity", 2: "Position", 6: "Arc", 8: "Identify links" };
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
		? "Hold out entire validation runs"
		: "Hold out the last quarter of each run";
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
		if (!modes[cfg.mode] || cfg.experiment != null) continue;
		const line = node("div", "", "record");
		const title = `${new Date(run.started * 1000).toLocaleString()} · ${modes[cfg.mode]}`;
		const label = node("div", title);
		const frame = cfg.encoder_frame;
		const motion =
			cfg.mode === 1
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
			(!run.hardware && cfg.mode !== 8) ||
			run.gaps ||
			!["Idle", "Time limit"].includes(run.outcome);
		if (!role.disabled)
			role.value =
				roles.get(run.id) ?? (initial.includes(run.id) ? "train" : "");
		role.onchange = () => {
			update();
			matchHardware();
		};
		line.append(label, role);
		el("runs").append(line);
		records.set(run.id, { role, title, frame, hardware: run.hardware });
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
function plot(points, index) {
	const make = (tag, attrs) => {
		const obj = document.createElementNS("http://www.w3.org/2000/svg", tag);
		for (const [k, v] of Object.entries(attrs)) obj.setAttribute(k, v);
		return obj;
	};
	const box = node("div", ""),
		x = points.map((p) => p[index]);
	const extent = Math.max(1, ...points.map((p) => Math.abs(p[2])));
	const lo = index ? Math.min(...x) : 0,
		hi = index ? Math.max(...x) : 360;
	const svg = make("svg", {
		viewBox: "0 0 440 154",
		role: "img",
		"aria-label": "Validation current residuals",
	});
	svg.append(make("path", { d: "M 43 67 H 426", stroke: "#99adbc" }));
	for (const p of points)
		svg.append(
			make("circle", {
				cx: 43 + (383 * (p[index] - lo)) / (hi - lo || 1),
				cy: 67 - (55 * p[2]) / extent,
				r: 1.8,
				opacity: 0.6,
				fill: "#05796d",
			}),
		);
	for (const [a, b, t] of [
		[1, 14, fmt(extent)],
		[1, 71, "0"],
		[1, 124, fmt(-extent)],
		[43, 146, fmt(lo)],
		[380, 146, fmt(hi)],
	]) {
		const text = make("text", { x: a, y: b, fill: "#405970", "font-size": 10 });
		text.textContent = t;
		svg.append(text);
	}
	box.append(
		node("h3", `Error · mA vs ${index ? "speed · rpm" : "shaft angle · °"}`),
		svg,
	);
	return box;
}
function useDown(result, frame, box) {
	const down = controls.get("down_deg");
	const pin = node("button", "Fix down for next fit");
	pin.onclick = () => {
		pinned = frame || selection().train[0];
		down.method.value = "fixed";
		down.fields.value.value = result.values.down_deg;
		down.fields.value.defaultValue = String(result.values.down_deg);
		down.fields.value.title = String(result.values.down_deg);
		update();
	};
	box.append(pin);
	if (
		frame &&
		result.model === "nonlinear" &&
		!result.warnings.length &&
		result.stderr.down_deg != null
	) {
		const send = node("button", "Show down on motor page");
		send.onclick = () => {
			localStorage.setItem(
				"shaft-down",
				JSON.stringify({
					frame,
					version: spec.hardware.version,
					angle: result.values.down_deg,
				}),
			);
			send.textContent = "Shared with this encoder session";
		};
		box.append(send);
	}
}
function adoption(result, box) {
	if (!result.adopt.length || !spec.installed) return;
	const area = node("div", "", "options");
	const selected = new Map();
	for (const key of result.adopt) {
		const checkbox = Object.assign(document.createElement("input"), {
			type: "checkbox",
		});
		const label = node("label", "");
		label.append(
			checkbox,
			` ${spec.parameters[key][0]} · ${fmt(spec.hardware.values[key])} → ${fmt(result.values[key])}`,
		);
		area.append(label);
		selected.set(key, checkbox);
	}
	const apply = node("button", "Save selected to hardware");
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
		for (const k of keys) values[k] = result.values[k];
		apply.disabled = true;
		try {
			await api("hardware", {
				action: "save",
				id: rig.id,
				name: rig.name,
				kind: rig.kind,
				version: rig.version,
				values,
				measured: rig.measured.filter((k) => !keys.includes(k)),
			});
			message.textContent =
				"Saved. Reload Motor control and this page before more fits.";
		} catch (err) {
			apply.disabled = false;
			message.textContent = err.message;
		}
	};
	box.append(
		node("h3", "Adopt estimates"),
		node(
			"p",
			"Disconnect USB first. Effective inertia and gravity terms cannot determine physical dimensions.",
		),
		area,
		apply,
		message,
	);
}
function show(data) {
	const root = el("results");
	root.replaceChildren();
	const summary = node("section", "");
	summary.append(
		node("h2", "Prediction error"),
		node(
			"p",
			data.frame
				? "Shared encoder frame. Keep the load and mount unchanged."
				: "Legacy recording. Down is relative to this recording only.",
		),
		table(
			["Model", "Training RMS · mA", "Validation RMS · mA", "Down · °"],
			data.results.map((r) => [
				spec.models[r.model],
				fmt(r.train),
				fmt(r.test),
				r.warnings.length ? "Review" : fmt(r.values.down_deg),
			]),
		),
	);
	root.append(summary);
	for (const result of data.results) {
		const box = node("article", "");
		box.append(
			node("h2", spec.models[result.model]),
			node(
				"p",
				`Training coverage ${fmt(result.span)}°. Local standard errors assume independent samples and can be optimistic after smoothing. Swept and fixed values have no fitted uncertainty.`,
			),
		);
		if (result.warnings.length)
			box.append(node("p", result.warnings.join("\n"), "warning"));
		const charts = node("div", "", "charts");
		charts.append(plot(result.points, 0), plot(result.points, 1));
		box.append(charts);
		box.append(
			table(
				["Validation run", "RMS · mA", "R²"],
				result.runs.map((r) => [
					records.get(r.key).title,
					fmt(r.rms),
					fmt(r.r2),
				]),
			),
		);
		const rows = Object.entries(result.values).map(([key, value]) => [
			spec.parameters[key][0],
			controls.get(key).method.value,
			fmt(value),
			key in result.stderr ? fmt(result.stderr[key]) : "—",
		]);
		box.append(table(["Parameter", "Method", "Estimate", "Std. error"], rows));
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
		if (!result.warnings.length) useDown(result, data.frame, box);
		adoption(result, box);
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
