// TRACE4 records evaluated control cycles. No commands or session timers here.
export function cycles(capture) {
	const { rows, last_tick, qe, de } = capture;
	const stop = rows.findIndex((r) => r[12] & 1);
	const origin = stop < 0 ? rows.length - 1 : stop;
	return rows.map(
		(
			[
				target,
				q,
				d,
				vq,
				vd,
				bus,
				b,
				c,
				rotor,
				speed,
				tracking,
				quiet,
				flags,
				warnings,
			],
			i,
		) => {
			const stopping = !!(flags & 1);
			const qLimit = stopping ? Math.min(160, qe) : qe;
			const dLimit = stopping ? Math.min(180, de) : de;
			return {
				tick: (last_tick - rows.length + 1 + i) >>> 0,
				ms: (i - origin) / 20,
				stopping,
				target,
				q,
				d,
				sum: Math.abs(q) + Math.abs(d),
				error: target - q,
				qLimit,
				dLimit,
				tracking,
				quiet,
				exactZero: !!(flags & 2),
				vq,
				vd,
				clipQ: !!(flags & 4),
				clipD: !!(flags & 8),
				bus,
				b,
				c,
				rotor,
				rpm: speed / 100,
				heldAngle: !!(flags & 16),
				warnings,
			};
		},
	);
}

export function overview(points) {
	const stop = points.filter((p) => p.stopping);
	const zero = stop.findIndex((p) => p.exactZero);
	const resets = stop.filter(
		(p, i) => i && !p.quiet && stop[i - 1].quiet && p.tracking < 200,
	);
	return {
		elapsed: stop.length / 20,
		zero: zero < 0 ? null : (zero + 1) / 20,
		resets: resets.length,
		lastReset: resets.at(-1)?.ms,
		longest: Math.max(...points.map((p) => p.quiet)),
		peak: Math.max(...points.map((p) => p.tracking)),
		carry: stop.length
			? points[points.length - stop.length - 1]?.tracking
			: null,
		clipped: points.filter((p) => p.clipD || p.clipQ).length,
	};
}

export function traceCsv(capture, points) {
	const { rows, ...meta } = capture;
	const keys = Object.keys(points[0]);
	const fields = Object.keys(meta);
	return `${[
		[...keys, ...fields].join(","),
		...points.map((p) =>
			[...keys.map((k) => p[k]), ...fields.map((k) => meta[k])].join(","),
		),
	].join("\r\n")}\r\n`;
}

const orange = "#b34b00",
	blue = "#235fc4",
	green = "#096e63",
	red = "#ad303f";
const views = {
	sum: [
		["sum", "|d| + |q|", orange],
		["threshold", "Stop threshold", red],
	],
	axes: [
		["target", "q target", blue],
		["q", "q", orange],
		["d", "d", green],
	],
	errors: [
		["absError", "|q error|", orange],
		["absD", "|d|", green],
		["qLimit", "q limit", red],
		["dLimit", "d limit", blue],
	],
	volts: [
		["vq", "q", orange],
		["vd", "d", green],
	],
	shunts: [
		["b", "B", orange],
		["c", "C", green],
	],
	counts: [
		["tracking", "Tracking", red],
		["quiet", "Quiet", green],
	],
	speed: [["rpm", "Output", blue]],
};
function value(p, key) {
	if (key === "threshold") return p.stopping ? 150 : null;
	if (key === "absD") return Math.abs(p.d);
	if (key === "absError") return Math.abs(p.error);
	return p[key];
}
export function stopRecorder() {
	const el = (id) => document.getElementById(`capture${id ? `-${id}` : ""}`);
	const box = el(),
		host = el("plot"),
		slider = el("index"),
		view = el("view");
	let chart,
		points = [],
		url;
	function inspect(index) {
		const p = points[index];
		if (!p) return;
		slider.value = index;
		const spot = el("point");
		const clips = [p.clipQ ? "q" : "", p.clipD ? "d" : ""]
			.filter(Boolean)
			.join("+");
		spot.textContent =
			p.ms.toFixed(2) +
			" ms · " +
			(p.stopping ? "Stop" : "Drive") +
			" · " +
			(p.exactZero ? "Zero request" : `Target ${p.target} mA`) +
			(clips ? ` · ${clips} clipped` : "") +
			(p.heldAngle ? " · Angle held" : "");
		spot.append(document.createElement("br"));
		for (const [key, label, color] of views[view.value]) {
			const v = value(p, key);
			if (v == null) continue;
			const span = document.createElement("span");
			span.style.color = color;
			span.textContent = `${label} ${v}`;
			spot.append(span);
		}
	}
	function cursor() {
		const index = +slider.value;
		if (!chart || !points[index]) return;
		chart.setCursor({ left: chart.valToPos(points[index].ms, "x"), top: 10 });
		inspect(index);
	}
	function render() {
		if (!box.open || !host.clientWidth || !points.length) return;
		chart?.destroy();
		const series = views[view.value];
		chart = new window.uPlot(
			{
				width: host.clientWidth,
				height: 182,
				padding: [10, 14, 0, 0],
				scales: { x: { time: false } },
				legend: { show: false },
				cursor: { y: false, drag: { x: false, y: false }, points: { size: 6 } },
				axes: [
					{ size: 30, values: (_, ticks) => ticks.map((t) => `${t} ms`) },
					{ size: 48 },
				],
				series: [
					{},
					...series.map(([key, label, stroke]) => ({
						label,
						stroke,
						width: 1.5,
						dash: key === "threshold" || key.endsWith("Limit") ? [5, 4] : [],
						points: { show: false },
					})),
				],
				hooks: {
					setCursor: [
						(u) => {
							if (u.cursor.idx != null) inspect(u.cursor.idx);
						},
					],
				},
			},
			[
				points.map((p) => p.ms),
				...series.map(([key]) => points.map((p) => value(p, key))),
			],
			host,
		);
		cursor();
	}
	box.ontoggle = render;
	slider.oninput = cursor;
	view.onchange = render;
	new ResizeObserver(() => {
		if (
			!box.open ||
			!chart ||
			!host.clientWidth ||
			host.clientWidth === chart.width
		)
			return;
		chart.setSize({ width: host.clientWidth, height: 182 });
		cursor();
	}).observe(host);
	function clear() {
		if (box.hidden) return;
		box.hidden = true;
		box.open = false;
		chart?.destroy();
		chart = null;
		points = [];
		if (url) URL.revokeObjectURL(url);
		url = null;
		el("file").removeAttribute("href");
	}
	function show(capture, notice) {
		clear();
		box.hidden = false;
		el("body").hidden = !!capture.error;
		if (capture.error) {
			el("title").textContent = `${capture.error} · 20 kHz trace unavailable`;
			return;
		}
		points = cycles(capture);
		const last = points.at(-1);
		const stats = overview(points);
		el("title").textContent =
			"20 kHz capture · " +
			(capture.fault === "OK" ? "Normal stop" : capture.fault) +
			" · " +
			points.length +
			" samples";
		const cause =
			capture.source === 0
				? "Trip during drive"
				: capture.source === 2
					? "Duration elapsed"
					: notice
						? "Server requested Stop"
						: "USB Stop";
		el("origin").textContent = `${cause} · Off marker received`;
		el("time").textContent = stats.elapsed
			? `${stats.elapsed.toFixed(2)} ms`
			: "—";
		el("quiet").textContent = stats.elapsed ? `${last.quiet} / 40` : "—";
		el("track").textContent = `${stats.peak} / 200`;
		const notes = [];
		if (stats.elapsed) {
			notes.push(
				stats.zero == null
					? "Demand never reached zero."
					: `Demand reached zero in ${stats.zero.toFixed(2)} ms.`,
			);
			notes.push(`Longest quiet streak ${stats.longest} cycles.`);
			if (stats.resets)
				notes.push(
					"Quiet streak reset " +
						stats.resets +
						(stats.resets === 1 ? " time" : " times") +
						", last at " +
						stats.lastReset.toFixed(2) +
						" ms.",
				);
			if (stats.carry)
				notes.push(`${stats.carry} tracking cycles carried into Stop.`);
		}
		notes.push(`PI clipped on ${stats.clipped} of ${points.length} samples.`);
		if (stats.peak >= 200) {
			const bad = points.slice(-200);
			const badQ = bad.filter((p) => Math.abs(p.error) > p.qLimit).length;
			const badD = bad.filter((p) => Math.abs(p.d) > p.dLimit).length;
			notes.push(
				`Last 200 cycles above tolerance · q ${badQ}, d ${badD}, both ${badQ + badD - 200}.`,
			);
		}
		el("summary").textContent = notes.join(" ");
		el("limits").textContent =
			"Run q/d tolerances " +
			capture.qe +
			"/" +
			capture.de +
			" mA · Stop " +
			Math.min(160, capture.qe) +
			"/" +
			Math.min(180, capture.de) +
			" mA · Demand slew 4 A/s in drive, 400 A/s in Stop. Each step is 50 µs.";
		el("reference").textContent = stats.elapsed
			? "0 ms = first Stop cycle"
			: "0 ms = trip";
		slider.max = points.length - 1;
		slider.value = slider.max;
		view.value = capture.fault.startsWith("TRACK_") ? "errors" : "sum";
		el("file").download = `servo4-${capture.run}-${capture.fault}.csv`;
		el("file").href = url = URL.createObjectURL(
			new Blob([traceCsv(capture, points)], { type: "text/csv" }),
		);
		box.open = capture.fault !== "OK";
	}
	return { show, clear };
}
