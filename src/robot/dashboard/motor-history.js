import { historyPoint, motorChart } from "./motor-chart.js";

const el = (id) => document.getElementById(id);
const modes = ["Torque", "Velocity", "Position"];
const units = ["mA", "rpm", "°"];

function target({ mode, goal }) {
	return `${mode ? goal / 1000 : goal} ${units[mode]}`;
}

function goal(settings) {
	return `${modes[settings.mode]} · ${target(settings)}`;
}

function cell(value) {
	if (value == null) return "";
	// Fault names originate on USB. Keep exported strings literal in spreadsheets.
	if (typeof value === "string" && /^\s*[=+@-]/.test(value))
		value = `'${value}`;
	return `"${String(value).replaceAll('"', '""')}"`;
}

export function runCsv(run) {
	const meta = {
		start_utc: new Date(run.started * 1000).toISOString(),
		outcome: run.outcome,
		stop_source: run.stop?.reason,
		stop_server_s: run.stop?.elapsed,
		gaps: run.gaps,
		...Object.fromEntries(
			Object.entries(run.settings).map(([k, v]) => [`set_${k}`, v]),
		),
	};
	const fields = Object.keys(run.samples[0] ?? {});
	const lines = [[...Object.keys(meta), ...fields].join(",")];
	const prefix = Object.values(meta).map(cell).join(",");
	for (const s of run.samples)
		lines.push([prefix, ...fields.map((k) => cell(s[k]))].join(","));
	if (!run.samples.length) lines.push(prefix);
	return `${lines.join("\r\n")}\r\n`;
}

export function historyRows(run) {
	const command =
		run.version >= 7 || (run.settings.mode === 1 && run.version >= 3)
			? { ...run.settings }
			: null;
	const rows = [];
	let time = 0;
	for (const sample of run.samples) {
		const prev = rows.at(-1);
		if (prev) time += ((sample.tick - prev.tick) >>> 0) / 20000;
		rows.push(historyPoint({ ...sample, time }, prev, command));
	}
	return rows;
}

const settingLabels = {
	mode: "Mode",
	goal: "Target",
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
	vp: "Velocity P",
	vi: "Velocity I",
	vd: "Velocity D",
	pp: "Position P",
	qe: "q tolerance · mA",
	de: "d tolerance · mA",
	travel: "Travel · m°",
	accel: "Ramp · mRPM/s",
};

function review() {
	const nav = document.querySelector("nav");
	const article = document.querySelector("article");
	const seek = el("seek");
	const plot = motorChart(el("chart"), (s) => {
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
		plot.update(rows.slice(Math.max(0, i - 1550), i + 1), false);
	};
	function show(run) {
		article.hidden = false;
		el("title").textContent = goal(run.settings);
		el("outcome").textContent = run.outcome;
		el("outcome").classList.toggle("issue", run.outcome !== "Idle");
		el("counts").textContent =
			`${run.version === 8 ? "Rust" : `SERVO${run.version}`} · Run ${run.run} · ${run.samples.length.toLocaleString()} reports`;
		el("stop-info").textContent = run.stop
			? `Stop sent · ${run.stop.reason} · ${run.stop.elapsed.toFixed(3)} s after RUN on server`
			: "No server Stop recorded";
		el("gaps").textContent = [
			run.count > run.samples.length
				? `${run.count - run.samples.length} reports omitted.`
				: "",
			run.gaps
				? "Partial history. Some reports are missing or spaced over 30 ms apart."
				: "",
		].join(" ");
		el("settings").replaceChildren();
		for (const [key, value] of Object.entries(run.settings)) {
			const box = document.createElement("div");
			box.append(document.createElement("dt"), document.createElement("dd"));
			box.firstChild.textContent = settingLabels[key] ?? key;
			box.lastChild.textContent =
				key === "mode"
					? modes[value]
					: key === "goal"
						? target(run.settings)
						: value / ({ cp: 1000, vp: 1000, vi: 1000, vd: 1000000 }[key] ?? 1);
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
				item.children[1].textContent = goal(run.settings);
				item.lastChild.textContent =
					run.outcome + (run.gaps ? " · Partial" : "");
				if (run.outcome !== "Idle") item.lastChild.className = "issue";
				item.onclick = () => load(item);
				nav.append(item);
			}
			nav.firstChild?.click();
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
