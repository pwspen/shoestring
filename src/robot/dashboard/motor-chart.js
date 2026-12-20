// Positive current flows from the supply to the bridge. SERVO3 only
// reports point samples of the amplitude-invariant d/q components.
function dcInput(sample, idle) {
	if (!sample || sample.version < 3 || !(sample.bus > 0)) return;
	const volts = (sample.bus * 3.3 * 19) / 4095;
	let bridge;
	if (sample.state === "idle" && idle != null) bridge = 0;
	else if (sample.state === "drive" || sample.state === "stopping") {
		bridge =
			sample.version === 4
				? sample.bridge_ma
				: (1.5 * (sample.vd_mv * sample.d + sample.vq_mv * sample.q)) /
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

// One time scale and cursor for three independently scaled traces.
// Only the view freezes. The USB reader and hold signals keep running.
export function motorChart(chart) {
	const el = (id) => document.getElementById(id);
	const windowSize = el("window");
	const freeze = el("freeze");
	const plots = [];
	let displayed = [];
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
	const lines = [
		[{ stroke: "#11776a", width: 1.7 }],
		[{ stroke: "#376ac6", width: 1.7 }],
		[
			{ stroke: "#64788d", width: 1.5, dash: [6, 4] },
			{ stroke: "#bd5e12", width: 1.7 },
		],
	];
	// Two consecutive runs may meet in one pixel. Leave a visible break
	// instead of drawing a vertical jump when the relative position resets.
	function gaps(_, _series, _first, _last, ranges) {
		return ranges.map(([a, b]) => [a - 2, b + 2]);
	}

	function create(i, size, data) {
		const floor = [0.1, 0.25, 250][i];
		return new window.uPlot(
			{
				...size,
				padding: [10, 18, 10, 0],
				legend: { show: false },
				cursor: { y: false, drag: { x: false, y: false }, points: { size: 7 } },
				scales: {
					x: { time: false, range: () => [-seconds, 0] },
					y: {
						range: (_, low, high) => {
							const max = Math.max(floor, Math.abs(low), Math.abs(high));
							return [-max, max];
						},
					},
				},
				axes: [
					{
						...axis,
						size: i === 2 ? 22 : 0,
						splits: () => [
							-seconds,
							-seconds * 0.75,
							-seconds * 0.5,
							-seconds * 0.25,
							0,
						],
						values: (_, ticks) => ticks.map((t) => (i === 2 ? `${t}s` : "")),
					},
					{
						...axis,
						size: 55,
						stroke: lines[i].at(-1).stroke,
						splits: (_, __, lo, hi) => [lo, 0, hi],
						values: (_, ticks) =>
							ticks.map((v) => Number(v.toFixed(i === 2 ? 0 : 2))),
					},
				],
				series: [
					{},
					...lines[i].map((line) => ({
						...line,
						gaps,
						points: { show: false },
					})),
				],
			},
			data,
			chart,
		);
	}

	function inspect() {
		const [position, speed, amps] = plots;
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
		const show = (name, value, unit) => {
			el(`plot-${name}`).textContent =
				found && value != null
					? `${value.toFixed(unit === "mA" ? 0 : 3)} ${unit}`
					: "—";
		};
		show("position", position?.data[1][index], "°");
		show("speed", speed?.data[1][index], "rpm");
		show("q", amps?.data[2][index], "mA");
		show("target", amps?.data[1][index], "mA");
		const input = el("idle-ma");
		const idle =
			input.validity.valid && input.value !== "" ? input.valueAsNumber : null;
		const power = dcInput(found ? displayed[index] : null, idle);
		const label = idle == null ? "Est. bridge input" : "Est. total DC input";
		el("power-label").textContent =
			cursor === null ? label : `${label} · cursor`;
		el("supply-current").textContent = reading(power?.amps, "A");
		el("supply-power").textContent = reading(power?.watts, "W");
		const status = fault ? "Before fault" : frozen ? "Plot frozen" : "";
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
		const width = chart.clientWidth;
		if (!width || !rows.length) return;
		const end = rows.at(-1).time;
		displayed = [];
		const time = [],
			pos = [],
			speed = [],
			q = [],
			target = [];
		let prev;
		for (const p of rows) {
			if (end - p.time > seconds) continue;
			if (prev && (p.time - prev.time > 0.08 || prev.run !== p.run)) {
				displayed.push(null);
				time.push((prev.time + p.time) / 2 - end);
				for (const series of [pos, speed, q, target]) series.push(null);
			}
			time.push(p.time - end);
			displayed.push(p);
			pos.push(p.position / 1000);
			speed.push(p.speed / 1000);
			q.push(p.q);
			target.push(p.target);
			prev = p;
		}
		const height = Math.floor((chart.clientHeight - 22) / 3);
		[
			[time, pos],
			[time, speed],
			[time, target, q],
		].forEach((data, i) => {
			const size = { width, height: height + (i === 2 ? 22 : 0) };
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
		if (!fault && !frozen) pin(true);
		chart.setPointerCapture(event.pointerId);
		scrub(event);
	};
	chart.onpointerleave = () => {
		if (!frozen && !fault) {
			cursor = null;
			inspect();
		}
	};
	chart.onkeydown = (event) => {
		if (!plots.length) return;
		if (event.key === "Escape") return pin(false);
		if (!["ArrowLeft", "ArrowRight"].includes(event.key)) return;
		event.preventDefault();
		if (!fault && !frozen) pin(true);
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
			fault = halted;
			freeze.disabled = fault || !rows.length;
			if (fault) pin(false);
			if (!frozen) schedule();
		},
		resume: () => pin(false),
		reset() {
			history = [];
			displayed = [];
			fault = false;
			pin(false);
			freeze.disabled = true;
			for (const plot of plots.splice(0)) plot.destroy();
			inspect();
		},
	};
}
