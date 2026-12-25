// Saved traces only. This panel never talks to the motor or edits settings.
const el = (id) => document.getElementById(id);
const names = {
	recorded: "Recorded drag",
	sliding: "Sliding",
	low: "Sliding + low speed",
};
const ma = (x) => (x == null ? "—" : x.toFixed(1));
const range = (s) => (s ? `${ma(s.q1)} to ${ma(s.q3)}` : "—");
const date = (run) => new Date(run.started * 1000).toLocaleString();
function node(tag, text) {
	const n = document.createElement(tag);
	n.textContent = text;
	return n;
}

function table(root, headings, rows, highlight = -1) {
	const wrap = node("div", "");
	wrap.className = "scroll";
	const grid = document.createElement("table");
	wrap.append(grid);
	root.append(wrap);
	function append(parent, tag, cells) {
		const tr = parent.insertRow();
		for (const value of cells) tr.append(node(tag, value));
		return tr;
	}
	append(grid.createTHead(), "th", headings);
	const body = grid.createTBody();
	rows.forEach((cells, i) => {
		const tr = append(body, "td", cells);
		if (i === highlight) tr.className = "candidate";
	});
}

// Each dot is one direction and band in one sweep. Leave negative
// residuals visible so a poor load model is apparent.
function curve(root, { points, curves = [] }) {
	if (!points.length) return;
	const svg = document.createElementNS("http://www.w3.org/2000/svg", "svg");
	svg.setAttribute("viewBox", "-34 0 692 204");
	svg.setAttribute("role", "img");
	svg.setAttribute(
		"aria-label",
		"Load-corrected drag in mA against absolute speed in rpm",
	);
	function draw(tag, attrs, text = "") {
		const item = document.createElementNS(svg.namespaceURI, tag);
		for (const [key, value] of Object.entries(attrs))
			item.setAttribute(key, value);
		item.textContent = text;
		svg.append(item);
	}
	const max = Math.ceil(Math.max(...points.map(([speed]) => Math.abs(speed))));
	const values = points
		.map(([, ma]) => ma)
		.concat(curves.flatMap((row) => row.slice(1)));
	const low = Math.min(0, ...values);
	const high = Math.max(1, ...values);
	const x = (v) => 62 + (540 * Math.abs(v)) / max;
	const y = (v) => 166 - (146 * (v - low)) / (high - low);
	for (let i = 0; i <= 4; i++) {
		const v = low + ((high - low) * i) / 4;
		draw("line", {
			x1: x(0),
			x2: x(max),
			y1: y(v),
			y2: y(v),
			stroke: "#d6e1e9",
		});
		draw(
			"text",
			{ x: 54, y: y(v) + 4, "text-anchor": "end" },
			`${v.toFixed(0)} mA`,
		);
		draw(
			"text",
			{ x: x((max * i) / 4), y: 190, "text-anchor": "middle" },
			`${(max * i) / 4} rpm`,
		);
	}
	for (const [i, stroke] of ["#657a90", "#007665"].entries()) {
		if (curves.length)
			draw("polyline", {
				points: curves
					.map((row) => [x(row[0]), y(row[i + 1])].join(","))
					.join(" "),
				fill: "none",
				stroke,
				"stroke-width": 2,
				"stroke-dasharray": i ? "none" : "5 4",
			});
	}
	for (const [speed, value] of points)
		draw("circle", {
			cx: x(speed),
			cy: y(value),
			r: 4,
			fill: speed > 0 ? "#2764b0" : "#bc501d",
			opacity: 0.75,
		});
	const figure = node("figure", "");
	const label = node("figcaption", "");
	for (const [color, name] of [
		["#2764b0", "● Forward"],
		["#bc501d", "● Reverse"],
		...(curves.length
			? [
					["#657a90", "┄ Recorded"],
					["#007665", "━ Candidate"],
				]
			: []),
	]) {
		const span = node("span", name);
		span.style.color = color;
		label.append(span);
	}
	figure.append(label, svg);
	root.append(figure);
}

function render(root, result, runs) {
	const { notes, starts, bands, candidate, coefficients, scores } = result;
	if (notes.length) {
		const box = node("div", "");
		box.className = "notes";
		box.append(node("strong", "Inconclusive"));
		const list = document.createElement("ul");
		for (const note of notes) list.append(node("li", note));
		box.append(list);
		root.append(box);
	}
	root.append(
		node("h3", "Breakaway · mA"),
		node(
			"p",
			"Peak 5 ms mean current just before sustained rotor motion, corrected for gravity and bias. Each start is tested against the median of the other starts in its direction.",
		),
	);
	table(
		root,
		["Direction", "Starts", "Median", "Middle 50%", "Held-out MAE"],
		starts.map((s, i) => [
			i ? "Reverse" : "Forward",
			s?.count ?? 0,
			ma(s?.median),
			range(s),
			ma(s?.error),
		]),
	);
	root.append(
		node("h3", "Sliding drag · mA"),
		node(
			"p",
			"Measured current after subtracting inertia, gravity, bias and modeled upper-link motion. Each run contributes one median per direction and speed band. Predictions use the band midpoint.",
		),
	);
	curve(root, result);
	table(
		root,
		[
			"Speed · rpm",
			"Observations",
			"Median",
			"Middle 50%",
			...(candidate ? ["Recorded", "Candidate"] : []),
		],
		bands.map(({ lo, hi, observed: s, predicted: p }) => [
			`${lo}–${hi}`,
			s?.count ?? 0,
			ma(s?.median),
			range(s),
			...(candidate ? [ma(p?.recorded), ma(p?.[candidate])] : []),
		]),
	);
	if (candidate) {
		root.append(
			node("h3", `Candidate · ${names[candidate]}`),
			node(
				"p",
				`Each test leaves one entire run out of training. Lower RMS prediction error is better. The candidate needs a 10% improvement to justify extra complexity. Transition speed is fixed at ${result.transition} rad/s. Low-speed drag fades with a Gaussian scale of ${result.knee} rpm.`,
			),
		);
		table(
			root,
			[
				"Model",
				"Sliding · mA",
				"Slope · mA/rpm",
				"Low speed · mA",
				"Held-out RMS · mA",
			],
			Object.entries(names).map(([key, name]) => [
				name,
				...coefficients[key].map(ma),
				ma(scores?.[key]),
			]),
			Object.keys(names).indexOf(candidate),
		);
	}
	root.append(
		node("h3", "Evidence by run"),
		node(
			"p",
			"Only the first 4.096 s can be captured. Excluded reports remove nearby data. The encoder measures rotor motion and cannot distinguish gearbox play from shaft motion.",
		),
	);
	table(
		root,
		[
			"Run",
			"Start angle",
			"Breakaway",
			"Onset",
			"Excluded reports",
			"50 ms windows",
			"Candidate RMS",
		],
		result.runs.map(
			({ id, angle, marked, onset, excluded, windows, errors }) => [
				date(runs.get(id)),
				`${angle.toFixed(1)}°${marked ? "" : " assumed"}`,
				onset
					? `${onset.direction > 0 ? "+" : "−"}${ma(onset.ma)} mA`
					: "Unresolved",
				onset ? `${onset.ms} ms` : "—",
				excluded,
				windows,
				errors?.[candidate] != null ? `${ma(errors[candidate])} mA` : "—",
			],
		),
	);
}

export function frictionPanel(maxRuns, goal) {
	const panel = el("friction"),
		list = el("sweeps"),
		fit = el("friction-fit"),
		status = el("friction-status"),
		output = el("friction-output");
	let runs = new Map(),
		request,
		captures;
	const selected = new Set();
	function refresh() {
		request?.abort();
		output.replaceChildren();
		status.textContent =
			"Read only. No changes to the motor, hardware model or controller.";
		el("friction-count").textContent =
			`${selected.size} of ${maxRuns} selected`;
		fit.disabled = selected.size < 2;
		el("friction-clear").disabled = !selected.size;
		const anchor = runs.get(selected.values().next().value);
		for (const input of list.querySelectorAll("input")) {
			input.checked = selected.has(input.value);
			const run = runs.get(input.value);
			const different =
				anchor &&
				(anchor.settings.encoder_frame !== run.settings.encoder_frame ||
					anchor.hardware.kind !== run.hardware.kind);
			input.disabled =
				!input.checked && (different || selected.size >= maxRuns);
			input.parentElement.title = different
				? "Different installation or encoder session"
				: "";
		}
	}
	async function populate() {
		if (!panel.open || captures) return;
		const controller = new AbortController();
		captures = controller;
		list.textContent = "Checking saved traces…";
		try {
			const response = await fetch("/motor/observer/traces", {
				signal: controller.signal,
			});
			if (!response.ok) throw Error();
			const counts = new Map(
				(await response.json()).map((t) => [t.id, t.count]),
			);
			if (captures !== controller) return;
			list.replaceChildren();
			for (const run of runs.values()) {
				const cfg = run.settings;
				const count = counts.get(run.id);
				if (
					!count ||
					count < 1000 ||
					![0, 1, 2, 6].includes(cfg.mode) ||
					cfg.experiment ||
					run.gaps ||
					run.outcome !== "Idle" ||
					!run.hardware ||
					run.hardware.assigned ||
					!cfg.encoder_frame
				)
					continue;
				const label = document.createElement("label");
				const input = document.createElement("input");
				input.type = "checkbox";
				input.value = run.id;
				input.onchange = () => {
					if (input.checked) selected.add(input.value);
					else selected.delete(input.value);
					refresh();
				};
				const title = node("span", `${date(run)} · Run ${run.run}`);
				if (cfg.formula?.expression)
					title.append(node("small", cfg.formula.expression));
				title.append(
					node(
						"small",
						`${goal(cfg)} · ${cfg.response} ms · ${run.hardware.name} · ${count} samples`,
					),
				);
				label.append(input, title);
				list.append(label);
			}
			if (!list.children.length)
				list.textContent =
					"No eligible runs. Use completed, gap-free sweeps with at least 1 s of trace and recorded hardware.";
			refresh();
		} catch (e) {
			if (e.name !== "AbortError") {
				captures = null;
				list.textContent = "Could not read traces. Refresh to retry.";
			}
		}
	}
	panel.ontoggle = populate;
	el("friction-clear").onclick = () => {
		selected.clear();
		refresh();
	};
	fit.onclick = async () => {
		refresh();
		request = new AbortController();
		const { signal } = request;
		fit.disabled = true;
		status.textContent = "Testing each run against the others…";
		const query = new URLSearchParams();
		for (const key of selected) query.append("id", key);
		try {
			const response = await fetch(`/motor/friction?${query}`, { signal });
			const result = await response.json();
			if (signal.aborted) return;
			if (!response.ok) throw Error(result.error);
			render(output, result, runs);
			status.textContent = `${selected.size} recordings analyzed. Estimates only. Nothing applied.`;
		} catch (e) {
			if (!signal.aborted) status.textContent = e.message;
		} finally {
			if (!signal.aborted) fit.disabled = false;
		}
	};
	return (items) => {
		captures?.abort();
		captures = null;
		runs = new Map(items.map((r) => [r.id, r]));
		selected.clear();
		refresh();
		populate();
	};
}
