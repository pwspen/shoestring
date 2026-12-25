import {
	disturbancePanel,
	PARTS,
	power,
	residualValue,
	split,
} from "./motor-disturbance.js";
import { hold } from "./motor-scale.js";
import { spectrumPlot } from "./motor-spectrum-plot.js";
import { digits, tickers } from "./motor-ticker.js";

// Positive current flows from the supply to the bridge.
function dcInput(sample, idle) {
	if (!sample || !(sample.bus > 0)) return;
	const volts = (sample.bus * 3.3 * 19) / 4095;
	let bridge;
	if (sample.state === "idle" && idle != null) bridge = 0;
	else if (sample.state === "drive" || sample.state === "stopping") {
		bridge =
			(1.5 * (sample.vd_mv * sample.d + sample.vq_mv * sample.q)) /
			(1000 * volts);
	}
	if (!Number.isFinite(bridge)) return;
	const amps = (bridge + (idle ?? 0)) / 1000;
	return { amps, watts: amps * volts };
}

function reading(value, unit) {
	if (value == null) return "—";
	return Math.abs(value) < 1
		? `${Math.round(value * 1000)} m${unit}`
		: `${value.toFixed(2)} ${unit}`;
}

export function restartDetail(sample) {
	if (!sample?.restart) return "";
	const { handoff, stages, pending } = sample.restart;
	const title =
		stages.length === 3
			? "Gate-off restart sampled"
			: "Gate-off restart incomplete";
	const registers = ({ compare, ccer, bdtr }) =>
		`CCR ${compare.join("/")} · CCER 0x${ccer.toString(16)} · BDTR 0x${bdtr.toString(16)}`;
	return [
		title,
		handoff && `handoff at TIM1 ${handoff} rising`,
		...stages.map((stage) => {
			const high = Object.keys(stage.actual).filter((pin) => stage.actual[pin]);
			return `${stage.phase} · TIM1 ${stage.count} ${stage.direction} · ${registers(stage)} · high pins ${high.join(", ") || "none"}`;
		}),
		pending && `At restart · ${registers(pending)}`,
	]
		.filter(Boolean)
		.join("\n");
}

export function apertureDetail(sample) {
	if (sample?.fault !== "APERTURE") return "";
	if (!sample.aperture) return "No pin snapshot recorded by this firmware.";
	const { phase, count, direction, actual, expected } = sample.aperture;
	const levels = ["low", "high"];
	const mismatches = Object.keys(actual)
		.filter((pin) => actual[pin] !== expected[pin])
		.map(
			(pin) =>
				`${pin === "PB12" ? "PB12 (gate)" : pin} read ${levels[actual[pin]]}, expected ${levels[expected[pin]]}`,
		);
	return [
		`Before shutdown · ${phase} · TIM1 ${count} counting ${direction}`,
		...mismatches,
	].join(" · ");
}

export function constraints(flags) {
	const names = [
		"Current limit",
		"q voltage limit",
		null,
		"I²t derating",
		"Speed limit",
		"Current slew",
	];
	return (
		names.filter((name, bit) => name && flags & (1 << bit)).join(" · ") ||
		"No active constraint"
	);
}

export function currentTrip(sample) {
	return (
		sample.state === "fault" &&
		["TRACK_D", "DECAY", "Q_RESPONSE", "Q_EXCESS", "I2T"].includes(sample.fault)
	);
}

const degreesPerSecond = 6 / 1000; // per output milli-rpm
function showFormulaKey(rows) {
	const key = document.getElementById("formula-key");
	// Keeps its space, so that starting a run does not move the plots.
	if (key)
		key.style.visibility = rows.some((p) => p?.formula_target != null)
			? "visible"
			: "hidden";
}
function gap(point, previous) {
	return (point.tick - previous.tick) >>> 0 > point.gapTicks;
}

// Rust reports output speed in milli-rpm. Only differentiate adjacent
// reports, never a session reset, a repeated fault or a missing sample.
export function historyPoint(
	sample,
	previous,
	command,
	gapTicks = sample.gapTicks,
) {
	const p = {
		...sample,
		gapTicks,
		angle: sample.position / 1000,
		upper: sample.upper_mdeg == null ? null : sample.upper_mdeg / 1000,
		velocity: sample.speed * degreesPerSecond,
		accel: null,
		accelError: null,
	};
	if (sample.formula_target != null) {
		const ref = sample.formula_target;
		if (command?.mode === 1) p.pathVelocity = ref * degreesPerSecond;
		else if (command?.mode === 2) p.pathAngle = ref / 1000;
		else if (command?.mode === 3 && command.formula?.unit === "°")
			p.pathAngle = ref / 1000;
		else p.pathCurrent = ref;
	}
	if (!["drive", "stopping"].includes(p.state) && !currentTrip(p)) {
		p.q = p.target = null;
	}
	if (p.q != null) {
		p.headroom = p.headroom_mv;
		if (p.state === "drive" && command?.b0 > 0) {
			p.nmA = command.nm_a ?? 1;
			const scale = p.nmA / (10 * command.b0);
			p.torque = p.disturbance_mrad_s2 * scale;
			split(p, scale);
		}
	}
	p.error = p.q == null ? null : p.target - p.q;
	p.low = p.q == null ? null : -p.qe;
	p.high = p.q == null ? null : p.qe;
	if (!previous || previous.run !== p.run || p.state === "fault") return p;
	const dt = ((p.tick - previous.tick) >>> 0) / 20000;
	if (!dt || gap(p, previous)) return p;
	p.accel = ((p.speed - previous.speed) * degreesPerSecond) / dt;
	if (p.state === "drive" && previous.state === "drive" && command?.mode === 1)
		p.accelError =
			((p.reference_mrpm - previous.reference_mrpm) * degreesPerSecond) / dt -
			p.accel;
	return p;
}

const averaged = new Set([
	"accel",
	"accelError",
	"q",
	"target",
	"error",
	"pathCurrent",
]);

// Keep the history intact for Raw, power estimates and the frozen trip.
// Use device time so batching reports in the browser doesn't change the mean.
export function plotSeries(rows, key, averageMs, start = 0) {
	if (!averageMs || !averaged.has(key))
		return { values: rows.slice(start).map((p) => p?.[key] ?? null) };
	return rolling(rows, (p) => p?.[key], averageMs, start);
}

function rolling(rows, read, averageMs, start) {
	const ticks = averageMs * 20;
	const sigma = Array(rows.length).fill(null);
	let first = 0,
		sum = 0,
		squares = 0;
	const values = rows.map((p, i) => {
		const prev = rows[i - 1];
		const value = read(p);
		if (value == null || p.state === "fault") {
			first = i + 1;
			return value ?? null;
		}
		if (prev && (prev.run !== p.run || prev.state !== p.state || gap(p, prev)))
			first = i;
		while (first < i && (p.tick - rows[first].tick) >>> 0 >= ticks) {
			const old = read(rows[first++]);
			sum -= old;
			squares -= old * old;
		}
		if (first === i) {
			sum = value;
			squares = value * value;
			return value;
		}
		sum += value;
		squares += value * value;
		const count = i - first + 1;
		const mean = sum / count;
		// Population deviation of the reports in this exact window.
		sigma[i] = Math.sqrt(Math.max(0, squares / count - mean * mean));
		return mean;
	});
	return { values: values.slice(start), sigma: sigma.slice(start) };
}

const RESIDUAL_MS = 2000;

export function residualSeries(rows, amps, start = 0) {
	const { values: mean, sigma } = rolling(
		rows,
		(p) => residualValue(p, amps),
		RESIDUAL_MS,
		start,
	);
	// A single report has zero population deviation. RMS² = mean² + variance.
	const values = mean.map((value, i) => {
		if (value == null) return null;
		sigma[i] ??= 0;
		return Math.hypot(value, sigma[i]);
	});
	return { values, mean, sigma };
}

// Mean of the latest reports in one run and state, for the large readouts.
export function latest(rows, key, averageMs) {
	const last = rows.at(-1);
	if (last?.[key] == null) return { value: null };
	const values = [];
	for (let i = rows.length - 1; i >= 0; i--) {
		const p = rows[i];
		if (p?.[key] == null || p.run !== last.run || p.state !== last.state) break;
		if (values.length && (last.tick - p.tick) >>> 0 >= averageMs * 20) break;
		values.push(p[key]);
	}
	const value = values.reduce((sum, v) => sum + v, 0) / values.length;
	const sigma =
		values.length > 1
			? Math.sqrt(
					values.reduce((sum, v) => sum + (v - value) ** 2, 0) / values.length,
				)
			: null;
	return { value, sigma };
}

// One time scale and cursor for independently scaled plots.
// Only the view freezes. The USB reader and hold signals keep running.
export function motorChart(chart, floors, review, channels) {
	const el = (id) => document.getElementById(id);
	const windowSize = el("window");
	const average = el("average");
	const spread = el("spread");
	const freeze = el("freeze");
	const plots = [];
	let displayed = [];
	let series = {};
	let history = [],
		frozen = null,
		fault = false,
		frame = 0;
	let cursor = null,
		seconds = +windowSize.value;
	const grid = { stroke: "#e1e9ef", width: 1 };
	const axis = {
		font: "11px system-ui",
		stroke: "#526c81",
		ticks: { show: false },
		grid,
	};
	const timeRows = [...chart.querySelectorAll(".trace:not(#spectrum-row)")];
	const panels = timeRows.map((row) => row.querySelector(".plot"));
	const tags = timeRows.map((row) => tickers(row.querySelector(".now")));
	const dashed = { stroke: "#64788d", width: 1.5, dash: [6, 4] };
	const bound = { stroke: "#a67883", width: 1, dash: [4, 4] };
	const pathLine = { ...dashed, stroke: "#6247b3", dash: [3, 3] };
	const traces = channels?.map(({ key, digits }) => ({
		keys: [key],
		local: true,
		places: digits,
	})) ?? [
		{
			local: true,
			places: 2,
			keys: ["pathAngle", "upper", "angle"],
			refs: [pathLine, { ...dashed, stroke: "#bb5717" }],
		},
		{ keys: ["pathVelocity", "velocity"], refs: [pathLine], places: 1 },
		{ keys: ["accel"], places: 0 },
		{ keys: ["accelError"], places: 0 },
		{
			keys: ["pathCurrent", "target", "q"],
			refs: [pathLine, dashed],
			places: 0,
		},
		{ keys: ["low", "high", "error"], refs: [bound, bound], places: 0 },
		{ keys: ["headroom"], places: 0 },
		{
			divided: true,
			// The estimate comes last to draw over its parts.
			keys: PARTS.map(([key]) => key).reverse(),
			refs: PARTS.slice(1)
				.map(([, , stroke]) => ({ stroke, width: 1.3 }))
				.reverse(),
		},
		{ keys: ["residual"], residual: true, places: 1 },
	];
	// Kept through resets, so runs opened one after another stay comparable.
	const ranges = [];
	let settled = false;
	const parts = channels
		? null
		: disturbancePanel(schedule, () => {
				delete ranges[traces.findIndex((t) => t.divided)];
				delete ranges[traces.findIndex((t) => t.residual)];
				spectrum.rescale();
			});
	const spectrum =
		parts &&
		spectrumPlot(el("spectrum-row"), axis, parts, floors.torque, schedule);
	// Two consecutive runs may meet in one pixel. Leave a visible break
	// instead of drawing a vertical jump when the relative position resets.
	function gaps(_, _series, _first, _last, ranges) {
		return ranges.map(([a, b]) => [a - 2, b + 2]);
	}

	function create(i, size, data) {
		const { keys, refs = [], divided, residual, local } = traces[i];
		const floor = residual ? floors.torque * 1000 : floors[keys.at(-1)];
		const row = panels[i].parentElement;
		const stroke = row.style.getPropertyValue("--line");
		const bottom = row.classList.contains("axis");
		const band = averaged.has(keys.at(-1));
		const edge = { width: 0, gaps, points: { show: false } };
		return new window.uPlot(
			{
				...size,
				padding: [10, 18, 10, 0],
				legend: { show: false },
				cursor: {
					y: false,
					drag: { x: false, y: false },
					points: { size: (_, index) => (index > keys.length ? 0 : 7) },
				},
				bands: band
					? [
							{
								series: [keys.length + 1, keys.length + 2],
								fill: `${stroke}24`,
							},
						]
					: [],
				scales: {
					x: { time: false, range: () => [-seconds, 0] },
					y: {
						range: (_, low, high) => {
							const marks = divided && parts.decades();
							if (marks) return [marks[0], marks.at(-1)];
							ranges[i] = hold(
								ranges[i],
								low,
								high,
								divided ? parts.floor(floor) : floor,
								{ local, settled },
							);
							return residual ? [0, ranges[i][1]] : ranges[i];
						},
					},
				},
				axes: [
					{
						...axis,
						size: bottom ? 22 : 0,
						splits: () => [
							-seconds,
							-seconds * 0.75,
							-seconds * 0.5,
							-seconds * 0.25,
							0,
						],
						values: (_, ticks) => ticks.map((t) => (bottom ? `${t}s` : "")),
					},
					{
						...axis,
						size: 59,
						stroke,
						splits: (_, __, lo, hi) =>
							(divided && parts.decades()) || [lo, (lo + hi) / 2, hi],
						values: (_, ticks) =>
							ticks.map((v) =>
								divided && parts.decades()
									? power(v)
									: Number(v.toPrecision(6)),
							),
					},
				],
				series: [
					{},
					...refs.map((line) => ({
						...line,
						gaps,
						points: { show: false },
					})),
					{
						stroke,
						width: 1.7,
						gaps,
						points: {
							show: (u, series) =>
								displayed.at(-1)?.state === "fault" &&
								u.data[series].at(-1) != null,
							filter: () => [displayed.length - 1],
							size: 7,
						},
					},
					...(band ? [{ ...edge }, { ...edge }] : []),
				],
			},
			data,
			panels[i],
		);
	}

	function inspect() {
		const [position] = plots;
		const x = position?.data[0] ?? [];
		const index = cursor === null ? x.length - 1 : position?.valToIdx(cursor);
		const t = x[index];
		const found =
			t != null &&
			displayed[index] != null &&
			(cursor === null || Math.abs(cursor - t) <= (channels ? 0.06 : 0.04));
		for (const plot of plots)
			plot.setCursor({
				left: cursor === null ? -10 : plot.valToPos(found ? t : cursor, "x"),
				top: 1,
			});
		const sample = found ? displayed[index] : null;
		review?.(sample);
		// Hovering reads the line. Otherwise show the latest filtered value.
		const averageMs = Number(average?.value ?? 0);
		const read = (key) =>
			cursor === null
				? latest(displayed, key, key === "angle" ? 0 : averageMs)
				: {
						value: found ? series[key].values[index] : null,
						sigma: found ? series[key].sigma?.[index] : null,
					};
		const write = (id, text) => {
			el(id).textContent = text;
		};
		if (!channels) {
			const request = sample?.formula_target;
			el("formula-value").textContent =
				request == null
					? "—"
					: sample.pathVelocity != null
						? `Requested ${request / 1000} rpm · ${Number(sample.pathVelocity.toFixed(3))} °/s`
						: sample.pathAngle != null
							? `Requested ${request / 1000}°`
							: `Excitation ${request} mA`;
			for (const key of ["accel", "accelError", "q", "target", "error"]) {
				const { sigma } = series[key] ? read(key) : {};
				write(`sigma-${key}`, sigma == null ? "" : ` ± ${sigma.toFixed(0)}`);
			}
			const target = series.target && read("target").value;
			write("plot-target", target == null ? "—" : digits(target, 0));
			write("plot-limit", sample?.high ?? "—");
			for (const key of ["mean", "sigma"]) {
				const value = found ? series.residual[key][index] : null;
				write(`residual-${key}`, value == null ? "—" : digits(value, 1));
			}
			write(
				"constraint-label",
				sample?.q == null ? "" : constraints(sample.constraints),
			);
			write(
				"model-note",
				sample
					? `Excess I²t · ${(sample.exposure_permille / 10).toFixed(1)}%`
					: "—",
			);
			const input = el("idle_current");
			const idle =
				input.validity.valid && input.value !== "" ? input.valueAsNumber : null;
			const power = dcInput(sample, idle);
			const label = idle == null ? "Est. bridge input" : "Est. total DC input";
			el("power-label").textContent =
				cursor === null ? label : `${label} · cursor`;
			el("supply-current").textContent = reading(power?.amps, "A");
			el("supply-power").textContent = reading(power?.watts, "W");
		}
		traces.forEach((trace, i) => {
			const plot = plots[i];
			if (!plot) {
				tags[i]([]);
				return;
			}
			const key = trace.keys.at(-1);
			let items;
			if (trace.divided)
				items = parts.show(sample, (part) =>
					cursor === null ? read(part).value : sample?.[part],
				);
			else {
				const value = trace.residual
					? found
						? series[key].values[index]
						: null
					: read(key).value;
				const row = panels[i].parentElement;
				items =
					value == null
						? []
						: [
								{
									key,
									stroke: row.style.getPropertyValue("--line"),
									value,
									text: digits(value, trace.places),
								},
							];
			}
			for (const item of items) {
				const at = trace.divided ? parts.plotted(item.value) : item.value;
				const y = plot.valToPos(at, "y");
				const inside = Math.max(0, Math.min(plot.over.clientHeight, y));
				item.y = plot.over.offsetTop + inside;
			}
			tags[i](items, panels[i].clientHeight);
		});
		const status = review
			? "Saved run"
			: fault
				? displayed.at(-1)?.state === "fault"
					? "History through trip"
					: "Before fault"
				: frozen
					? "Plot frozen"
					: "";
		const time =
			cursor === null
				? "Hover or drag to inspect"
				: found
					? `${t.toFixed(3)} s`
					: "No sample";
		el("cursor-time").textContent = [status, time].filter(Boolean).join(" · ");
	}

	function draw() {
		frame = 0;
		const rows = frozen || history;
		const width = panels[0].clientWidth;
		if (!width || !rows.length) return;
		const end = rows.at(-1).time;
		// Include the lead-in so changing the time scale doesn't change
		// the average at the left edge of the plot.
		const averageMs = Number(average?.value ?? 0);
		const points = [];
		const time = [];
		let prev;
		for (const p of rows) {
			if (end - p.time > seconds + Math.max(averageMs, RESIDUAL_MS) / 1000)
				continue;
			if (prev && (gap(p, prev) || prev.run !== p.run)) {
				points.push(null);
				time.push((prev.time + p.time) / 2 - end);
			}
			time.push(p.time - end);
			points.push(p);
			prev = p;
		}
		const start = time.findIndex((t) => t >= -seconds);
		time.splice(0, start);
		displayed = points.slice(start);
		if (!channels) showFormulaKey(displayed);
		const driven = displayed.filter(
			(p) => p && (channels || p.state === "drive"),
		);
		settled = driven.length > 1 && driven.at(-1).time - driven[0].time > 2;
		series = {};
		for (const { keys, divided, residual } of traces) {
			if (divided) {
				parts.summarize(displayed);
				const lines = {};
				for (const key of keys) {
					lines[key] = parts.linear(displayed, key);
					series[key] = { values: lines[key].map(parts.plotted) };
				}
				spectrum.draw(displayed, lines);
				continue;
			}
			if (residual) {
				series.residual = residualSeries(points, parts.unit() === "mA", start);
				continue;
			}
			for (const key of keys)
				series[key] = plotSeries(points, key, averageMs, start);
		}
		traces.forEach((trace, i) => {
			const { keys } = trace;
			const data = [time, ...keys.map((k) => series[k].values)];
			const primary = keys.at(-1);
			if (averaged.has(primary)) {
				const { values, sigma } = series[primary];
				if (sigma && spread.getAttribute("aria-pressed") === "true") {
					for (const sign of [1, -1])
						data.push(
							sigma.map((s, j) => (s == null ? null : values[j] + sign * s)),
						);
				} else {
					const empty = Array(time.length).fill(null);
					data.push(empty, empty);
				}
			}
			const size = { width, height: panels[i].clientHeight };
			const plot = plots[i];
			if (!plot) plots.push(create(i, size, data));
			else {
				if (plot.width !== width || plot.height !== size.height)
					plot.setSize(size);
				plot.setData(data);
			}
		});
		queueMicrotask(inspect);
	}
	function schedule() {
		if (!frame) frame = requestAnimationFrame(draw);
	}
	function pin(enabled) {
		frozen = enabled ? history.slice() : null;
		freeze.textContent = enabled ? "Resume plot" : "Freeze plot";
		freeze.setAttribute("aria-pressed", String(enabled));
		if (!enabled) cursor = null;
		schedule();
	}
	freeze.onclick = () => pin(!frozen);
	if (el("refit"))
		el("refit").onclick = () => {
			ranges.length = 0;
			spectrum?.rescale();
			schedule();
		};
	function labelAverage() {
		const mode = average.selectedOptions[0].text;
		spread.disabled = !Number(average?.value ?? 0);
		el("motion-average").textContent = `A & A err · ${mode}`;
		el("current-average").textContent = mode;
	}
	if (!channels) {
		spread.onclick = () => {
			spread.setAttribute(
				"aria-pressed",
				String(spread.getAttribute("aria-pressed") !== "true"),
			);
			schedule();
		};
		labelAverage();
		average.onchange = () => {
			labelAverage();
			schedule();
		};
		el("idle_current").oninput = inspect;
	}
	windowSize.onchange = () => {
		seconds = +windowSize.value;
		cursor = null;
		schedule();
	};
	new ResizeObserver(schedule).observe(chart);
	function scrub(event) {
		if (!plots.length) return;
		if (event.target.closest("#spectrum-row")) {
			if (cursor != null) {
				cursor = null;
				inspect();
			}
			return;
		}
		const plot = plots[0];
		const x = event.clientX - plot.over.getBoundingClientRect().left;
		cursor = Math.max(-seconds, Math.min(0, plot.posToVal(x, "x")));
		inspect();
	}
	chart.onpointermove = scrub;
	const control = (event) =>
		event.target.closest("button, select, input, label");
	chart.onpointerdown = (event) => {
		if (control(event)) return;
		if (!plots.length || event.button !== 0) return;
		if (!review && !fault && !frozen) pin(true);
		if (event.target.closest("#spectrum-row")) return;
		chart.setPointerCapture(event.pointerId);
		scrub(event);
	};
	chart.onpointerleave = () => {
		if (!review && !frozen && !fault) {
			cursor = null;
			inspect();
		}
	};
	chart.onkeydown = (event) => {
		if (!plots.length) return;
		if (event.key === "Escape") return pin(false);
		if (control(event) || !["ArrowLeft", "ArrowRight"].includes(event.key))
			return;
		event.preventDefault();
		if (!review && !fault && !frozen) pin(true);
		const plot = plots[0],
			x = plot.data[0];
		const step = event.key === "ArrowLeft" ? -1 : 1;
		let i = plot.valToIdx(cursor ?? 0) + step;
		if (displayed[i] == null) i += step;
		cursor = x[Math.max(0, Math.min(x.length - 1, i))];
		inspect();
	};
	return {
		update(rows, halted) {
			history = rows;
			if (review) cursor = null;
			fault = halted;
			freeze.disabled = fault || !rows.length;
			if (fault) pin(false);
			if (!frozen) schedule();
		},
		resume: () => pin(false),
		reset() {
			history = [];
			displayed = [];
			series = {};
			fault = false;
			pin(false);
			freeze.disabled = true;
			for (const plot of plots.splice(0)) plot.destroy();
			spectrum?.reset();
			parts?.summarize([]);
			if (channels) ranges.length = 0;
			inspect();
		},
	};
}

const rodTerms = [
	["gain", "Acceleration per amp", "Gain", "rad/s²/A"],
	["viscous", "Viscous friction", "Viscous", "mA·s/rad"],
	["coulomb", "Sliding friction", "Sliding", "mA"],
	["gravity", "Gravity amplitude", "Gravity", "mA"],
	["up", "Heavy end up", "Up", "°"],
	["bias", "Constant bias", "Bias", "mA"],
];

function row(table, values, heading = false) {
	const tr = table.insertRow();
	for (const [i, value] of values.entries()) {
		const cell = document.createElement(heading || i === 0 ? "th" : "td");
		cell.textContent = value;
		tr.append(cell);
	}
	return tr;
}

function matrix(cov) {
	const grid = document.getElementById("rod-grid");
	const corr = document.getElementById("rod-scale").value === "corr";
	document.getElementById("rod-matrix-note").textContent =
		(corr
			? "Unitless, from −1 to +1. "
			: "Each entry uses the product of the two parameter units above. ") +
		"Teal indicates positive correlation, amber negative. Dashes mark unresolved values.";
	grid.replaceChildren();
	row(grid, ["", ...rodTerms.map((t) => t[2])], true);
	for (const [i, values] of cov.entries()) {
		const tr = row(grid, [rodTerms[i][2]]);
		for (const [j, v] of values.entries()) {
			const cell = tr.insertCell();
			const scale = Math.sqrt(cov[i][i] * cov[j][j]);
			const r =
				v == null || !scale ? null : Math.max(-1, Math.min(1, v / scale));
			const value = corr ? r : v;
			cell.textContent =
				value == null
					? "—"
					: corr
						? value.toFixed(2)
						: Number(value.toPrecision(3)).toString();
			if (r != null)
				cell.style.backgroundColor = `rgb(${r < 0 ? "222 148 47" : "14 153 130"} / ${Math.abs(r) * 0.24})`;
			cell.title = `${rodTerms[i][1]} × ${rodTerms[j][1]} · ${value ?? "Unresolved"}`;
		}
	}
}

function shadow(plan) {
	const choice = document.getElementById("rod-choice");
	const options = document.getElementById("rod-options");
	options.replaceChildren();
	document.getElementById("rod-ranks").hidden = !plan?.candidates?.length;
	if (!plan?.candidates?.length) {
		choice.textContent = plan?.reason ?? "Waiting for a reliable model.";
		return;
	}
	const span = (c) => `${c.span > 0 ? "+" : ""}${c.span}°`;
	const best = plan.candidates[0];
	choice.textContent = `Highest predicted gain · ${span(best)} over ${Number((2 * (best.slow + best.fast)).toFixed(3))} s total · ${best.bits.toFixed(2)} bits`;
	for (const c of plan.candidates) {
		row(options, [
			span(c),
			`${c.slow} / ${c.fast}`,
			`${c.peak} mA`,
			`${c.volts.toFixed(2)} V`,
			`${c.bits.toFixed(2)} bits`,
		]);
	}
}

// torque is the hardware's N·m per amp. It turns the fitted gain into inertia.
export function rodModel(fit, torque) {
	convergence(fit, torque);
	const summary = document.getElementById("rod-summary");
	const status = document.getElementById("rod-status");
	const values = document.getElementById("rod-values");
	const scale = document.getElementById("rod-scale");
	values.replaceChildren();
	values.hidden = !fit || !!fit.reason;
	document.getElementById("rod-analysis").hidden = values.hidden;
	document.getElementById("rod-matrix").hidden = !fit?.covariance;
	scale.onchange = null;
	shadow(fit?.shadow);
	if (values.hidden) {
		summary.textContent = fit ? "Insufficient evidence" : "Awaiting data";
		status.textContent =
			fit?.reason ?? "Needs varied speed, angle and motion in both directions.";
		return;
	}
	summary.textContent = `${fit.gain} rad/s²/A · ${fit.rms} mA RMS error`;
	status.textContent = `${fit.windows} overlapping windows · ${fit.arc}° of angular coverage · R² ${fit.r2 ?? "—"} · condition ${fit.condition}`;
	for (const [i, [key, label, , unit]] of rodTerms.entries()) {
		const cell = document.createElement("div");
		const term = document.createElement("dt");
		const result = document.createElement("dd");
		const interval = document.createElement("small");
		term.textContent = label;
		result.textContent =
			fit[key] == null
				? "Unresolved"
				: `${fit[key]}${unit === "°" ? "" : " "}${unit}`;
		const delta = fit.half95?.[i];
		interval.textContent =
			delta == null
				? "Interval unresolved"
				: `± ${Number(delta.toPrecision(3))} · 95%`;
		result.append(interval);
		cell.append(term, result);
		values.append(cell);
	}
	if (fit.covariance) {
		scale.onchange = () => matrix(fit.covariance);
		matrix(fit.covariance);
	}
}

// A bounded, full-run view independent of the short scrolling telemetry plots.
function trend(id, points, color) {
	const svg = document.getElementById(id);
	svg.replaceChildren();
	const add = (name, props) => {
		const node = document.createElementNS("http://www.w3.org/2000/svg", name);
		for (const [key, value] of Object.entries(props))
			node.setAttribute(key, value);
		svg.append(node);
		return node;
	};
	const start = points[0][0];
	const end = points.at(-1)[0];
	const low = Math.min(...points.map((p) => p[2]));
	const high = Math.max(...points.map((p) => p[3]));
	const pad = (high - low || 1) * 0.04;
	const x = (t) => 68 + (468 * (t - start)) / (end - start || 1);
	const y = (v) => 6 + (82 * (high + pad - v)) / (high - low + 2 * pad);
	for (const v of new Set([low, high])) {
		add("line", { x1: 68, x2: 536, y1: y(v), y2: y(v), stroke: "#d4e3e3" });
		add("text", { x: 62, y: y(v) + 4, "text-anchor": "end" }).textContent =
			Number(v.toPrecision(3));
	}
	const path = (rows, index) =>
		rows.map((p) => `${x(p[0])},${y(p[index])}`).join(" ");
	add("polygon", {
		points: `${path(points, 2)} ${path(points.toReversed(), 3)}`,
		fill: color,
		opacity: 0.16,
	});
	add("polyline", {
		points: path(points, 1),
		stroke: color,
		"stroke-width": 2,
		fill: "none",
	});
	add("text", { x: 68, y: 106 }).textContent = `${start.toFixed(1)} s`;
	add("text", {
		x: 536,
		y: 106,
		"text-anchor": "end",
	}).textContent = `${points.at(-1)[0].toFixed(1)} s`;
}

function convergence(fit, k) {
	const get = (id) => document.getElementById(id);
	const ekf = fit?.ekf;
	get("identification").hidden = !ekf?.trace.length;
	if (!ekf?.trace.length) return;
	const { trace, warning, windows } = ekf;
	const [, gain, lo] = trace.at(-1);
	const load = ekf.loads.at(-1)[1];
	get("gain-note").textContent = warning;
	get("gain-check").textContent =
		windows +
		" accepted windows · " +
		(fit.gain != null
			? "Rolling fit " +
				fit.gain +
				" rad/s²/A · EKF differs by " +
				(100 * (gain / fit.gain - 1)).toFixed(1) +
				"%"
			: `Rolling fit unavailable. ${fit.reason || ""}`);
	get("load-readout").textContent =
		`LADRC disturbance · ${load.toFixed(2)} rad/s²`;
	trend(
		"load-trace",
		ekf.loads.map(([t, v]) => [t, v, v, v]),
		"#446baa",
	);
	const inertia = k > 0 && Number.isFinite(k / lo);
	const series = inertia
		? trace.map(([t, g, l, h]) => [t, k / g, k / h, k / l])
		: trace;
	const [, value, lower, upper] = series.at(-1);
	const label = inertia
		? "Effective output inertia · kg·m²"
		: "Output gain · rad/s²/A";
	const fmt = (v) => Number(v.toPrecision(4));
	get("gain-readout").textContent =
		label +
		" · " +
		fmt(value) +
		" (" +
		fmt(lower) +
		" – " +
		fmt(upper) +
		")" +
		(windows ? "" : " · prior");
	// Keep the broad initial prior from flattening the converged band.
	const visible =
		series.length > 10 && series[0][3] - series[0][2] > 10 * (upper - lower)
			? series.slice(1)
			: series;
	trend("gain-trace", visible, "#087568");
}
