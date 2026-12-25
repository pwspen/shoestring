import { showMechanism } from "./mechanism-view.js";
import { historyPoint, motorChart, rodModel } from "./motor-chart.js";
import { frictionPanel } from "./motor-friction.js";
import { describe } from "./motor-hardware.js";

const el = (id) => document.getElementById(id);
const units = ["mA", "rpm", "°"];

function target({
	mode,
	goal,
	profile,
	period,
	second_period,
	formula,
	duration,
}) {
	if (formula) {
		const { unit, loop_ms } = formula;
		return `Formula · ${unit} · ${loop_ms ? `${loop_ms / 1000} s loop` : `${duration / 1000} s`}`;
	}
	if (mode === 8) return "Hanging sweep · dashed upper estimate";
	if (mode === 7) return "Upright · dashed upper estimate";
	if (mode === 6)
		return (
			profile +
			" · " +
			goal / 1000 +
			"° · " +
			period +
			(second_period ? ` / ${second_period}` : "") +
			" ms"
		);
	if (mode === 3) return "Live";
	if (mode === 4) return "205 ms";
	if (mode === 5) return `Up ${goal / 1000}° · repeating 90°`;
	return `${mode ? goal / 1000 : goal} ${units[mode]}`;
}

function cell(value) {
	if (value == null) return "";
	// Fault names originate on USB. Keep exported strings literal in spreadsheets.
	if (typeof value === "string" && /^\s*[=+@-]/.test(value))
		value = `'${value}`;
	return `"${String(value).replaceAll('"', '""')}"`;
}

function flatten(obj, prefix = "") {
	const row = {};
	for (const [key, value] of Object.entries(obj)) {
		if (value !== null && typeof value === "object")
			Object.assign(row, flatten(value, `${prefix}${key}_`));
		else row[prefix + key] = value;
	}
	return row;
}

function controller(settings) {
	return [
		`ESO ${settings.observer} Hz`,
		`ESO ${settings.observers?.alternate_hz} Hz`,
		"Steady KF",
		"Dynamic KF",
		"Adaptive KF",
	][settings.experiment];
}
export function runCsv(run) {
	const meta = {
		start_utc: new Date(run.started * 1000).toISOString(),
		outcome: run.outcome,
		stop_source: run.stop?.reason,
		stop_server_s: run.stop?.elapsed,
		gaps: run.gaps,
		...flatten(run.settings, "set_"),
		hardware: run.hardware?.name ?? "Unknown",
		...flatten(run.hardware?.values ?? {}, "hw_"),
	};
	const samples = run.samples.map((s) => (s.lab ? flatten(s) : s));
	const fields = [...new Set(samples.flatMap((s) => Object.keys(s)))];
	const lines = [[...Object.keys(meta), ...fields].join(",")];
	const prefix = Object.values(meta).map(cell).join(",");
	for (const s of samples)
		lines.push([prefix, ...fields.map((k) => cell(s[k]))].join(","));
	if (!run.samples.length) lines.push(prefix);
	return `${lines.join("\r\n")}\r\n`;
}

export function events(run) {
	const summaries = new Map();
	for (const s of run.samples) {
		const lab = s.lab;
		if (!lab?.event) continue;
		const previous = summaries.get(lab.event);
		const kind = s.stream_id === lab.event ? s.stream_kind : previous?.kind;
		summaries.set(lab.event, { kind, peak: lab.peak, recovery: lab.recovery });
	}
	return summaries;
}

export function historyRows(run) {
	const rows = [];
	let time = 0;
	for (const sample of run.samples) {
		const prev = rows.at(-1);
		if (prev) time += ((sample.tick - prev.tick) >>> 0) / 20000;
		rows.push(
			historyPoint(
				{ ...sample, time, labUnit: run.settings.mode === 1 ? "rpm" : "°" },
				prev,
				{ ...run.settings, nm_a: run.hardware?.values.nm_a },
				run.gap_ticks,
			),
		);
	}
	return rows;
}

const settingLabels = {
	mode: "Mode",
	period: "Snap period · ms",
	cycle: "Round trip · ms",
	alternate: "Second period · ms",
	profile: "Profile",
	tracking_mdeg: "Snap tracking limit · m°",
	goal: "Target",
	formula_expression: "Formula",
	formula_unit: "Formula units",
	formula_nm_a: "Output N·m/A",
	formula_measured: "Measured N·m/A",
	formula_loop_ms: "Loop · ms",
	formula_quantum: "Wire units per step",
	formula_checksum: "Profile CRC",
	duration: "Duration · ms",
	ma: "Current · mA",
	sustain: "Sustained · mA",
	response: "Response · ms",
	observer: "Observer · Hz",
	b0: "Output rad/s²/A × 100",
	mrpm: "Speed · mRPM",
	mv: "q limit · mV",
	md: "d limit · mV",
	ms: "Duration · ms",
	cp: "Current P",
	ci: "Current I",
	qe: "q tolerance · mA",
	de: "d tolerance · mA",
	travel: "Travel · m°",
	accel: "Ramp · mRPM/s",
};

function review() {
	const schema = JSON.parse(el("motor-schema").textContent);
	const { history, display } = schema;
	const modes = Object.fromEntries(
		Object.values(schema.modes).map((spec) => [spec.wire, spec.label]),
	);
	// Recordings from before the formula became the only target.
	Object.assign(modes, { 5: "Gravity snaps", 6: "Oscillate" });
	function goal(settings) {
		return `${modes[settings.mode]} · ${controller(settings) ?? target(settings)}`;
	}

	const maxRuns = history.max_fit_runs;
	const friction = frictionPanel(maxRuns, goal);
	const nav = document.querySelector("nav");
	const article = document.querySelector("article");
	const seek = el("seek");
	let setupOf;
	const plot = motorChart(el("chart"), display.floors, (s) => {
		showMechanism(setupOf, s, {
			note: s?.pose_marked ? "" : "Assumes it hung still at the start",
		});
		el("sample").textContent = s
			? `${s.state} · ${s.time.toFixed(3)} s · ${(s.speed / 1000).toFixed(3)} rpm · ${((s.bus * 3.3 * 19) / 4095).toFixed(2)} V · d ${s.q == null ? "—" : s.d} mA · q ${s.q ?? "—"} mA · warnings ${s.warnings} · server +${s.elapsed?.toFixed(3) ?? "—"} s`
			: "No sample";
		if (s?.upper_mdeg != null)
			el("sample").textContent +=
				` · lower ${s.angle.toFixed(2)}° · upper estimate ${s.upper.toFixed(2)}°`;
		if (s?.lab) {
			const l = s.lab;
			el("sample").textContent +=
				` · Event ${l.event} · masked ${l.masked / 1000} mA · estimates ${l.estimates.map((x) => x / 1000).join(" / ")} mA · peak ${l.peak / 1000} ${s.labUnit} · recovery ${l.recovery < 0 ? "—" : `${l.recovery} ms`}`;
		}
	});
	const setup = el("hardware");
	for (const { id, name } of schema.hardware.choices)
		setup.add(new Option(name, id));
	setup.value = schema.hardware.id;
	async function assign(runs) {
		const res = await fetch("/motor/runs", {
			method: "POST",
			headers: { "Content-Type": "application/json" },
			body: JSON.stringify({ hardware: setup.value, runs }),
		});
		if (!res.ok) {
			el("status").textContent = (await res.json()).error;
			return;
		}
		load(null, runs?.[0]);
	}
	let rows = [],
		request;
	seek.oninput = () => {
		const i = Number(seek.value);
		el("end").textContent =
			`Window end · ${rows[i].time.toFixed(3)} of ${rows.at(-1).time.toFixed(3)} s`;
		let start = i;
		while (start > 0 && rows[i].time - rows[start - 1].time <= display.buffer_s)
			start--;
		plot.update(rows.slice(start, i + 1), false);
	};
	const selected = new Set();
	let fitRequest;
	function fitting(run) {
		fitRequest?.abort();
		const learn = run.settings.mode === 8;
		el("fit-title").textContent = learn
			? "Two-link model · hanging sweep"
			: "Installed motor estimates";
		el("fit-guide").parentElement.hidden = run.settings.mode === 7;
		const probe = run.settings.mode === 4;
		const single = probe || learn;
		const linkToFit = el("workspace");
		linkToFit.hidden = ![1, 2, 6].includes(run.settings.mode);

		el("fit-output").replaceChildren();
		el("fit-guide").textContent = probe
			? "Uses the measured q response as a torque proxy. Trial PI gains require a new test. No automatic changes."
			: "Select unloaded runs with the same installation, varied speeds, acceleration and braking in both directions. Estimates assume constant inertia and load. Kt excludes gearbox losses.";
		if (learn)
			el("fit-guide").textContent =
				"Open the fit workspace to compare gravity, drag and hinge models using this recording. The hardware recorded with it supplies the starting values.";
		el("include").hidden = el("clear").hidden = single;
		el("fit").textContent = learn
			? "Fit links ↗"
			: probe
				? "Fit current loop"
				: "Quick motor estimates";
		const link = el("raw");
		if (link.href) URL.revokeObjectURL(link.href);
		link.hidden = !probe || !run.trace;
		if (probe && run.trace) {
			const lines = run.trace.map((x, i) =>
				[
					i * 50,
					[80, 180, -80, -180][Math.floor(i / 128) % 4],
					(x << 20) >> 20,
					(x << 8) >> 20,
					x >> 24,
				].join(","),
			);
			link.href = URL.createObjectURL(
				new Blob(
					[["us,command_ma,raw_q_ma,applied_q_mv,counts", ...lines].join("\n")],
					{ type: "text/csv" },
				),
			);
			link.download = `current-${run.id}.csv`;
		}
		function refresh() {
			const query = new URLSearchParams();
			for (const id of single || !selected.size ? [run.id] : selected)
				query.append("id", id);
			linkToFit.href = `/motor/fitting?${query}`;
			el("fit-output").replaceChildren();
			el("include").textContent = selected.has(run.id)
				? "Remove run"
				: "Include run";
			el("fit-status").textContent = single
				? ""
				: `${selected.size} of ${maxRuns} motion runs selected`;
			el("fit").disabled = !single && !selected.size;
			el("include").disabled =
				!selected.has(run.id) && selected.size >= maxRuns;
		}
		refresh();
		el("include").onclick = () => {
			fitRequest?.abort();
			if (selected.has(run.id)) selected.delete(run.id);
			else selected.add(run.id);
			refresh();
		};
		el("clear").onclick = () => {
			fitRequest?.abort();
			selected.clear();
			refresh();
		};
		async function analyze(vertical = false) {
			fitRequest?.abort();
			fitRequest = new AbortController();
			const query = new URLSearchParams();
			if (vertical) query.set("gravity", "1");
			for (const id of single || vertical ? [run.id] : selected)
				query.append("id", id);
			refresh();
			el("fit-status").textContent = "Estimating…";
			try {
				const response = await fetch(`/motor/fit?${query}`, {
					signal: fitRequest.signal,
				});
				const result = await response.json();
				if (!response.ok) throw Error(result.error);
				el("fit-status").textContent = vertical
					? "Heavy end up · relative to this run only"
					: probe
						? "Current test · estimates only"
						: learn
							? "Hanging sweep · estimates only"
							: `${selected.size} runs · estimates only`;
				for (const [k, v] of Object.entries(result)) {
					const box = document.createElement("div");
					box.append(
						document.createElement("dt"),
						document.createElement("dd"),
					);
					box.firstChild.textContent = k;
					box.lastChild.textContent =
						typeof v === "number" ? Number(v.toPrecision(4)) : v;
					el("fit-output").append(box);
				}
			} catch (e) {
				if (e.name !== "AbortError") el("fit-status").textContent = e.message;
			}
		}
		el("fit").onclick = () =>
			learn ? location.assign(linkToFit.href) : analyze();
		el("fit-gravity").hidden = run.settings.mode !== 1;
		el("fit-gravity").onclick = () => analyze(true);
		if (probe) analyze();
	}
	function show(run) {
		const { hardware } = run;
		setupOf = hardware;
		el("setup").textContent = hardware
			? `${hardware.name} · ${describe(hardware)}${hardware.assigned ? " · assigned by hand" : ""}`
			: "Unknown hardware";
		el("assign").hidden = !!hardware && !hardware.assigned;
		el("assign-one").onclick = () => assign([run.id]);
		showMechanism(setupOf, null, {});
		el("rod-model").hidden = !run.rod;
		rodModel(run.rod, hardware?.values.nm_a);
		fitting(run);
		article.hidden = false;
		el("title").textContent = goal(run.settings);
		el("outcome").textContent = run.outcome;
		el("outcome").classList.toggle(
			"issue",
			!["Idle", "Time limit"].includes(run.outcome),
		);
		el("counts").textContent =
			`Rust · ${run.poll_hz} Hz · Run ${run.run} · ${run.samples.length.toLocaleString()} reports`;
		el("stop-info").textContent = run.stop
			? `Stop sent · ${run.stop.reason} · ${run.stop.elapsed.toFixed(3)} s after RUN on server`
			: "No server Stop recorded";
		el("gaps").textContent = [
			run.count > run.samples.length
				? `${run.count - run.samples.length} reports omitted.`
				: "",
			run.gaps
				? `Partial history. Some reports are missing or spaced over ${run.gap_ticks / schema.telemetry.ticks_ms} ms apart.`
				: "",
		].join(" ");
		const results = el("event-results");
		results.replaceChildren();
		for (const [id, trial] of events(run)) {
			const row = document.createElement("p");
			const kind =
				["Clear", "Tap", "Drag", "Sweep", "Random", "Pair"][trial.kind] ??
				"Stimulus";
			row.textContent = `#${id} ${kind} · peak ${trial.peak / 1000} ${run.settings.mode === 1 ? "rpm" : "°"} · ${trial.recovery < 0 ? "settling unconfirmed" : `recovery ${trial.recovery} ms`}`;
			results.append(row);
		}
		el("events").hidden = !results.childElementCount;
		el("settings").replaceChildren();
		for (const [key, value] of Object.entries(flatten(run.settings))) {
			const box = document.createElement("div");
			box.append(document.createElement("dt"), document.createElement("dd"));
			if (key === "formula_expression") box.className = "expression";
			box.firstChild.textContent = settingLabels[key] ?? key;
			box.lastChild.textContent =
				key === "experiment"
					? controller(run.settings)
					: key === "mode"
						? modes[value]
						: key === "goal"
							? target(run.settings)
							: key === "cp"
								? value / 1000
								: value;
			el("settings").append(box);
		}
		const link = el("download");
		if (link.href) URL.revokeObjectURL(link.href);
		link.download = `motor-${run.id}.csv`;
		link.href = URL.createObjectURL(
			new Blob([runCsv(run)], { type: "text/csv" }),
		);
		rows = historyRows(run);
		plot.reset();
		el("review").hidden = !rows.length;
		if (rows.length) {
			seek.max = rows.length - 1;
			const driveEnd = rows.findLastIndex(
				(s) => s.state === "drive" && s.upper_mdeg != null,
			);
			seek.value = driveEnd >= 0 ? driveEnd : seek.max;
			seek.disabled = rows.length === 1;
			seek.oninput();
		}
	}
	el("assign-all").onclick = () => assign(null);
	async function load(button, reopen) {
		request?.abort();
		request = new AbortController();
		article.hidden = true;
		el("status").textContent = "Loading…";
		try {
			const res = await fetch(
				`/motor/runs${button ? `?id=${button.value}` : ""}`,
				{ signal: request.signal },
			);
			if (!res.ok) throw Error();
			const { runs, warning } = await res.json();
			el("log-warning").textContent = warning;
			el("status").textContent = "";
			if (button) {
				for (const item of nav.children)
					item.setAttribute("aria-current", String(item === button));
				if (!runs.length)
					el("status").textContent = "Run expired. Refresh the list.";
				else show(runs[0]);
				return;
			}
			nav.replaceChildren();
			friction(runs);
			nav.hidden = !runs.length;
			if (!runs.length)
				el("status").textContent =
					"No saved runs yet. Runs are saved automatically from Motor control.";
			for (const run of runs) {
				const item = document.createElement("button");
				item.value = run.id;
				item.append(
					document.createElement("small"),
					document.createElement("strong"),
					document.createElement("small"),
				);
				item.firstChild.textContent = new Date(
					run.started * 1000,
				).toLocaleString();
				item.children[1].textContent = goal(run.settings);
				item.lastChild.textContent =
					run.outcome +
					(run.gaps ? " · Partial" : "") +
					` · ${run.hardware?.name ?? "Unknown hardware"}`;
				if (!["Idle", "Time limit"].includes(run.outcome))
					item.lastChild.className = "issue";
				item.onclick = () => load(item);
				nav.append(item);
			}
			const unknown = runs.filter((run) => !run.hardware).length;
			el("assign-all").hidden = !unknown;
			el("assign-all").textContent = `Assign all ${unknown} unknown`;
			const items = [...nav.children];
			(items.find((item) => item.value === reopen) ?? items[0])?.click();
		} catch (e) {
			if (e.name !== "AbortError")
				el("status").textContent =
					"Could not load saved runs. Refresh to retry.";
		}
	}
	el("refresh").onclick = () => load();
	load();
}

if (typeof document !== "undefined") review();
