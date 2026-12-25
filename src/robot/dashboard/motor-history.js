import { showMechanism } from "./mechanism-view.js";
import {
	apertureDetail,
	historyPoint,
	motorChart,
	restartDetail,
} from "./motor-chart.js";
import { describe, fitSummary } from "./motor-hardware.js";

const el = (id) => document.getElementById(id);

function target({ formula, duration }) {
	if (!formula) return "";
	const { unit, loop_ms } = formula;
	return ` · ${unit} · ${loop_ms ? `${loop_ms / 1000} s loop` : `${duration / 1000} s`}`;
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

export function runCsv(run) {
	const meta = {
		start_utc: new Date(run.started * 1000).toISOString(),
		outcome: run.outcome,
		stop_source: run.stop?.reason,
		stop_server_s: run.stop?.elapsed,
		gaps: run.gaps,
		...flatten(run.settings, "set_"),
		hardware: run.hardware.name,
		...flatten(run.hardware.values, "hw_"),
	};
	const samples = run.samples.map((s) => (s.aperture ? flatten(s) : s));
	const fields = [...new Set(samples.flatMap((s) => Object.keys(s)))];
	const lines = [[...Object.keys(meta), ...fields].join(",")];
	const prefix = Object.values(meta).map(cell).join(",");
	for (const s of samples)
		lines.push([prefix, ...fields.map((k) => cell(s[k]))].join(","));
	if (!run.samples.length) lines.push(prefix);
	return `${lines.join("\r\n")}\r\n`;
}

export function historyRows(run) {
	const rows = [];
	let time = 0;
	for (const sample of run.samples) {
		const prev = rows.at(-1);
		if (prev) time += ((sample.tick - prev.tick) >>> 0) / 20000;
		rows.push(
			historyPoint(
				{ ...sample, time },
				prev,
				{ ...run.settings, nm_a: run.hardware.values.nm_a },
				run.gap_ticks,
			),
		);
	}
	return rows;
}

const settingLabels = {
	mode: "Mode",
	marked_down: "Down reference · counts",
	formula_expression: "Formula",
	formula_unit: "Formula units",
	formula_nm_a: "Output N·m/A",
	formula_measured: "Measured N·m/A",
	formula_loop_ms: "Loop · ms",
	formula_quantum: "Wire units per step",
	formula_checksum: "Profile CRC",
};

function review() {
	const schema = JSON.parse(el("motor-schema").textContent);
	const { history, display } = schema;
	const modes = Object.fromEntries(
		Object.values(schema.modes).map((spec) => [spec.wire, spec.label]),
	);
	const modeOf = ({ mode }) => modes[mode] ?? `Retired mode ${mode}`;
	const title = (settings) => modeOf(settings) + target(settings);

	const maxRuns = history.max_runs;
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
	});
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
	function fitting({ id, settings }) {
		el("fit").hidden = !(settings.mode in modes);
		const workspace = el("workspace");
		function refresh() {
			const ids = selected.size ? [...selected] : [id];
			workspace.href = `/motor/fitting?${new URLSearchParams(ids.map((k) => ["id", k]))}`;
			workspace.textContent = selected.size
				? `Fit these ${selected.size} runs ↗`
				: "Fit this run ↗";
			el("include").textContent = selected.has(id) ? "Remove run" : "Add run";
			el("include").disabled = !selected.has(id) && selected.size >= maxRuns;
			el("clear").disabled = !selected.size;
		}
		el("include").onclick = () => {
			if (!selected.delete(id)) selected.add(id);
			refresh();
		};
		el("clear").onclick = () => {
			selected.clear();
			refresh();
		};
		refresh();
	}
	function show(run) {
		const { hardware } = run;
		setupOf = hardware;
		el("fit-result").textContent = fitSummary(
			run.lesson,
			schema.hardware.fitted_fields,
		);
		el("setup").textContent = `${hardware.name} · ${describe(hardware)}`;
		showMechanism(setupOf, null, {});
		fitting(run);
		article.hidden = false;
		el("title").textContent = title(run.settings);
		el("outcome").textContent = [
			run.outcome,
			apertureDetail(run.samples.at(-1)),
			restartDetail(run.samples.at(-1)),
		]
			.filter(Boolean)
			.join(" · ");
		el("outcome").classList.toggle("issue", run.outcome !== "Idle");
		el("counts").textContent =
			`Rust · ${run.poll_hz} Hz · Run ${run.run} · ${run.samples.length.toLocaleString()} reports` +
			(run.records
				? ` · ${run.records.toLocaleString()} records at 1 kHz`
				: "");
		el("records").hidden = !run.records;
		el("records").href = `/motor/records.csv?id=${run.id}`;
		el("records").download = `motor-${run.id}-1khz.csv`;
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
			run.lost
				? `${run.lost.toLocaleString()} ms missing from the 1 kHz records.`
				: "",
		].join(" ");
		el("settings").replaceChildren();
		for (const [key, value] of Object.entries(flatten(run.settings))) {
			const box = document.createElement("div");
			box.append(document.createElement("dt"), document.createElement("dd"));
			if (key === "formula_expression") box.className = "expression";
			const { label, unit, scale = 1 } = schema.fields[key] ?? {};
			box.firstChild.textContent =
				settingLabels[key] ??
				(label ? [label, unit].filter(Boolean).join(" · ") : key);
			box.lastChild.textContent =
				key === "mode"
					? modeOf(run.settings)
					: typeof value === "number"
						? value / scale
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
			seek.value = seek.max;
			seek.disabled = rows.length === 1;
			seek.oninput();
		}
	}
	async function load(button) {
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
				item.children[1].textContent = title(run.settings);
				item.lastChild.textContent =
					run.outcome +
					(run.gaps ? " · Partial" : "") +
					` · ${run.hardware.name}`;
				if (run.outcome !== "Idle") item.lastChild.className = "issue";
				item.onclick = () => load(item);
				nav.append(item);
			}
			nav.firstElementChild?.click();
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
