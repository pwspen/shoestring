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
		velocity: sample.speed * degreesPerSecond,
		accel: null,
		accelError: null,
	};
	if (!["drive", "stopping"].includes(p.state) && !currentTrip(p)) {
		p.q = p.target = null;
	}
	if (p.q != null) {
		p.headroom = p.headroom_mv;
		if (p.state === "drive" && command?.b0 > 0)
			p.torque = p.disturbance_mrad_s2 / (10 * command.b0);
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

const averaged = new Set(["accel", "accelError", "q", "target", "error"]);

// Keep the history intact for Raw, power estimates and the frozen trip.
// Use device time so batching reports in the browser doesn't change the mean.
export function plotSeries(rows, key, averageMs, start = 0) {
	if (!averageMs || !averaged.has(key))
		return { values: rows.slice(start).map((p) => p?.[key] ?? null) };
	const ticks = averageMs * 20;
	const sigma = Array(rows.length).fill(null);
	let first = 0,
		sum = 0,
		squares = 0;
	const values = rows.map((p, i) => {
		const prev = rows[i - 1];
		if (p?.[key] == null || p.state === "fault") {
			first = i + 1;
			return p?.[key] ?? null;
		}
		if (prev && (prev.run !== p.run || prev.state !== p.state || gap(p, prev)))
			first = i;
		while (first < i && (p.tick - rows[first].tick) >>> 0 >= ticks) {
			const old = rows[first++][key];
			sum -= old;
			squares -= old * old;
		}
		const value = p[key];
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

// One time scale and cursor for independently scaled plots.
// Only the view freezes. The USB reader and hold signals keep running.
export function motorChart(chart, floors, review) {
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
	const panels = [...chart.querySelectorAll(".plot")];
	const dashed = { stroke: "#64788d", width: 1.5, dash: [6, 4] };
	const bound = { stroke: "#a67883", width: 1, dash: [4, 4] };
	const traces = [
		{ keys: ["angle"] },
		{ keys: ["velocity"] },
		{ keys: ["accel"] },
		{ keys: ["accelError"] },
		{ keys: ["target", "q"], refs: [dashed] },
		{ keys: ["low", "high", "error"], refs: [bound, bound] },
		{ keys: ["headroom"] },
		{ keys: ["torque"] },
	];
	// Two consecutive runs may meet in one pixel. Leave a visible break
	// instead of drawing a vertical jump when the relative position resets.
	function gaps(_, _series, _first, _last, ranges) {
		return ranges.map(([a, b]) => [a - 2, b + 2]);
	}

	function create(i, size, data) {
		const { keys, refs = [] } = traces[i];
		const floor = floors[keys.at(-1)];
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
							// Fit position to its local span so small moves remain visible.
							if (i === 0 && low != null && high != null) {
								const mid = (high + low) / 2;
								const half = Math.max(floor, (high - low) * 0.56);
								return [mid - half, mid + half];
							}
							const max = Math.max(
								floor,
								Math.abs(low) * 1.1,
								Math.abs(high) * 1.1,
							);
							return [-max, max];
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
						splits: (_, __, lo, hi) => [lo, (lo + hi) / 2, hi],
						values: (_, ticks) =>
							ticks.map((v) =>
								Number(v.toFixed(i >= 4 || Math.abs(v) >= 1000 ? 0 : 2)),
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
			position.data[1][index] != null &&
			(cursor === null || Math.abs(cursor - t) <= 0.04);
		for (const plot of plots)
			plot.setCursor({
				left: cursor === null ? -10 : plot.valToPos(found ? t : cursor, "x"),
				top: 1,
			});
		const sample = found ? displayed[index] : null;
		review?.(sample);
		function show(id, key, digits = 0) {
			const value = found ? series[key].values[index] : null;
			const sigma = found ? series[key].sigma?.[index] : null;
			el(`plot-${id}`).textContent =
				value == null ? "—" : Number(value.toFixed(digits)).toString();
			if (averaged.has(key))
				el(`sigma-${id}`).textContent =
					sigma == null ? "" : ` ± ${Number(sigma.toFixed(1))}`;
		}
		show("position", "angle", 3);
		show("speed", "velocity", 3);
		show("accel", "accel", 1);
		show("accel-error", "accelError", 1);
		show("q", "q");
		show("target", "target");
		show("error", "error");
		show("limit", "high");
		if (series.headroom) {
			for (const key of ["headroom", "torque"])
				if (series[key]) show(key, key, key === "torque" ? 4 : 0);
			el("constraint-label").textContent =
				sample?.q == null ? "" : constraints(sample.constraints);
			el("model-note").textContent = sample
				? `Excess I²t · ${(sample.exposure_permille / 10).toFixed(1)}%`
				: "—";
		}
		const input = el("idle-ma");
		const idle =
			input.validity.valid && input.value !== "" ? input.valueAsNumber : null;
		const power = dcInput(sample, idle);
		const label = idle == null ? "Est. bridge input" : "Est. total DC input";
		el("power-label").textContent =
			cursor === null ? label : `${label} · cursor`;
		el("supply-current").textContent = reading(power?.amps, "A");
		el("supply-power").textContent = reading(power?.watts, "W");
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
		const averageMs = Number(average.value);
		const points = [];
		const time = [];
		let prev;
		for (const p of rows) {
			if (end - p.time > seconds + averageMs / 1000) continue;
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
		series = {};
		for (const { keys } of traces) {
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
	function labelAverage() {
		const mode = average.selectedOptions[0].text;
		spread.disabled = !Number(average.value);
		el("motion-average").textContent = `A & A err · ${mode}`;
		el("current-average").textContent = mode;
	}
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
	el("idle-ma").oninput = inspect;
	windowSize.onchange = () => {
		seconds = +windowSize.value;
		cursor = null;
		schedule();
	};
	new ResizeObserver(schedule).observe(chart);
	function scrub(event) {
		if (!plots.length) return;
		const plot = plots[0];
		const x = event.clientX - plot.over.getBoundingClientRect().left;
		cursor = Math.max(-seconds, Math.min(0, plot.posToVal(x, "x")));
		inspect();
	}
	chart.onpointermove = scrub;
	chart.onpointerdown = (event) => {
		if (!plots.length || event.button !== 0) return;
		if (!review && !fault && !frozen) pin(true);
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
		if (!["ArrowLeft", "ArrowRight"].includes(event.key)) return;
		event.preventDefault();
		if (!review && !fault && !frozen) pin(true);
		const plot = plots[0],
			x = plot.data[0];
		const step = event.key === "ArrowLeft" ? -1 : 1;
		let i = plot.valToIdx(cursor ?? 0) + step;
		if (plot.data[1][i] === null) i += step;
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
			inspect();
		},
	};
}

export function rodModel(fit) {
	const summary = document.getElementById("rod-summary");
	const status = document.getElementById("rod-status");
	const values = document.getElementById("rod-values");
	values.replaceChildren();
	values.hidden = !fit || !!fit.reason;
	if (values.hidden) {
		summary.textContent = fit ? "Insufficient evidence" : "Awaiting data";
		status.textContent =
			fit?.reason ?? "Needs varied speed, angle and motion in both directions.";
		return;
	}
	summary.textContent = `${fit.gain} rad/s²/A · ${fit.rms} mA RMS error`;
	status.textContent = `${fit.windows} overlapping windows · ${fit.arc}° of angular coverage`;
	for (const [label, value] of [
		["Acceleration per amp", `${fit.gain} rad/s²/A`],
		["Gravity amplitude", `${fit.gravity} mA`],
		["Heavy end up", fit.up == null ? "Unresolved" : `${fit.up}°`],
		["Sliding friction", `${fit.coulomb} mA`],
		["Viscous friction", `${fit.viscous} mA·s/rad`],
		["Constant bias", `${fit.bias} mA`],
	]) {
		const cell = document.createElement("div");
		const term = document.createElement("dt");
		const result = document.createElement("dd");
		term.textContent = label;
		result.textContent = value;
		cell.append(term, result);
		values.append(cell);
	}
}
