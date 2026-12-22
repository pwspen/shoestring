const el = (id) => document.getElementById(id);
const colors = ["#18334b", "#d06312", "#1678cd", "#863bb5", "#008472"];
const fmt = (x) => (x == null ? "—" : Number(x.toPrecision(3)).toString());
const active = new Set([0, 1, 2, 3, 4]);
let data;
const mark = (i) => `<i style="--color:${colors[i]}"></i>`;
function render(result, source) {
	data = result;
	const s = data.search;
	el("quiet-ms").textContent = s.quiet_ms;
	el("percent").textContent = `${fmt(100 * s.detection_fraction)}%`;
	el("step-guide").textContent =
		`${s.step_ma} mA hidden for ${s.step_ms} ms. Dotted line marks ${fmt(100 * s.detection_fraction)}% recovery.`;
	el("scrub").min = el("startup").checked ? 0 : s.warmup_ms;
	el("source").textContent = source;
	el("results").hidden = false;
	el("summary").textContent =
		`${data.velocity.length} ms evaluated · ${fmt(data.gain)} rad/s²/A · ${data.quiet == null ? "No quiet window for noise scoring" : `Noise window starts at ${data.quiet} ms`}`;
	el("sensor").textContent =
		`Encoder σ = ${fmt(data.sigma)} rotor counts. ${data.learned ? "Estimated from the first quiet training window with a quantization floor." : "No quiet training window. Using the configured sensor noise."} A quiet window spans at most ${s.quiet_counts} counts in ${s.quiet_ms} ms. The first ${s.warmup_ms} ms are excluded.`;
	el("scores").innerHTML = data.chosen
		.map((j, i) => {
			const p = data.points[j];
			return `<tr><td>${mark(i)}${data.names[i]}</td><td>${p.tuning}</td><td>${fmt(p.noise)}</td><td>${p.delay ?? `>${s.step_ms}`}</td>${[10, 25, 50].map((h) => `<td>${fmt(data.prediction[data.horizons.indexOf(h)][i])}</td>`).join("")}</tr>`;
		})
		.join("");
	const base = data.points[data.chosen[0]];
	const met = data.chosen
		.slice(2)
		.filter(
			(j) =>
				base.noise > 0 &&
				data.points[j].delay != null &&
				data.points[j].delay <= base.delay &&
				data.points[j].noise <= base.noise / 2,
		);
	el("goal").textContent =
		base.noise > 0
			? `Target · ≤ ${fmt(base.noise / 2)} mA noise and ≤ ${base.delay} ms delay (half the 10 Hz ESO noise). ${met.length ? `${met.map((j) => data.names[data.points[j].family]).join(", ")} met both.` : "No selected Kalman setting met both."}`
			: "Target unavailable · Need measurable baseline noise during a quiet window.";
	el("legend").innerHTML = data.names
		.map(
			(name, i) =>
				`<label style="--color:${colors[i]}"><input type="checkbox" value="${i}" ${active.has(i) ? "checked" : ""}>${name}</label>`,
		)
		.join("");
	el("scrub").max = data.velocity.length - 1;
	el("scrub").value = Math.floor(data.velocity.length / 2);
	draw();
}

function chart(
	id,
	rows,
	unit,
	xUnit,
	{ xs, offset = 0, reference, scatter = false, sync = false } = {},
) {
	const canvas = el(id),
		ctx = canvas.getContext("2d");
	const read = canvas.nextElementSibling;
	const w = canvas.clientWidth,
		h = canvas.clientHeight,
		dpr = window.devicePixelRatio;
	canvas.width = w * dpr;
	canvas.height = h * dpr;
	ctx.scale(dpr, dpr);
	const left = 55,
		right = w - 14,
		top = 26,
		bottom = h - 30;
	ctx.font = "12px system-ui";
	const points = [];
	const first = sync ? Number(el("scrub").min) : 0;
	const band = el("band").selectedIndex;
	const banded = id === "disturbance" && active.has(band + 2);
	if (scatter) {
		data.points.forEach((p, j) => {
			if (p.delay && p.noise > 0)
				points.push({
					x: p.delay,
					y: p.noise,
					i: j === data.chosen[0] ? 0 : p.family,
					j,
				});
		});
	} else {
		rows.forEach((row, j) => {
			if (j < first) return;
			row.forEach((y, k) => {
				if (!sync || active.has(k))
					points.push({ x: xs?.[j] ?? j + 1, y, i: k + offset, j });
			});
		});
	}
	ctx.fillStyle = "#50677b";
	if (!points.length) {
		ctx.fillText(
			scatter ? "No measurable quiet window" : "Select an observer",
			left,
			h / 2,
		);
		read.textContent = "";
		return;
	}
	const transform = scatter ? Math.log10 : (x) => x;
	const inverse = scatter ? (x) => 10 ** x : (x) => x;
	const xvals = points.map((p) => transform(p.x)),
		yvals = points.map((p) => transform(p.y));
	if (reference != null) yvals.push(reference);
	const low = Math.min(...xvals),
		high = Math.max(...xvals);
	let min = Math.min(...yvals),
		max = Math.max(...yvals);
	if (banded)
		rows.forEach((row, j) => {
			if (j < first) return;
			const a = row[band + 2],
				delta = 2 * data.bands[j][band];
			min = Math.min(min, a - delta);
			max = Math.max(max, a + delta);
		});
	const pad = (max - min || 1) * 0.06;
	min = id === "prediction" ? 0 : min - pad;
	max += pad;
	const X = (x) =>
		left + ((right - left) * (transform(x) - low)) / (high - low || 1);
	const Y = (y) =>
		bottom - ((bottom - top) * (transform(y) - min)) / (max - min);
	ctx.fillText(unit, left, 13);
	ctx.textAlign = "right";
	ctx.fillText(xUnit, right, 13);
	for (let i = 0; i <= 4; i++) {
		const yy = bottom - ((bottom - top) * i) / 4;
		ctx.textAlign = "right";
		ctx.fillText(fmt(inverse(min + ((max - min) * i) / 4)), left - 7, yy + 4);
		ctx.fillStyle = "#e0e8ee";
		ctx.fillRect(left, yy, right - left, 1);
		ctx.fillStyle = "#50677b";
		ctx.textAlign = "center";
		ctx.fillText(
			fmt(inverse(low + ((high - low) * i) / 4)),
			left + ((right - left) * i) / 4,
			bottom + 20,
		);
	}
	if (reference != null) {
		ctx.setLineDash([4, 4]);
		ctx.strokeStyle = "#8493a1";
		ctx.beginPath();
		ctx.moveTo(left, Y(reference));
		ctx.lineTo(right, Y(reference));
		ctx.stroke();
		ctx.setLineDash([]);
	}
	if (banded) {
		ctx.beginPath();
		for (const sign of [1, -1]) {
			for (let j = first; j < rows.length; j++) {
				const k = sign === 1 ? j : rows.length - 1 - j + first;
				ctx.lineTo(
					X(k + 1),
					Y(rows[k][band + 2] + sign * 2 * data.bands[k][band]),
				);
			}
		}
		ctx.fillStyle = `${colors[band + 2]}30`;
		ctx.fill();
	}
	if (scatter) {
		ctx.beginPath();
		let best = Infinity;
		for (const p of [...points].sort((a, b) => a.x - b.x || a.y - b.y)) {
			if (p.y >= best) continue;
			best = p.y;
			ctx.lineTo(X(p.x), Y(p.y));
		}
		ctx.strokeStyle = "#8fabba";
		ctx.stroke();
	}
	for (const i of [0, 1, 2, 3, 4]) {
		ctx.strokeStyle = colors[i];
		ctx.fillStyle = colors[i];
		ctx.lineWidth = 1.7;
		ctx.beginPath();
		for (const p of points) {
			if (p.i !== i) continue;
			if (scatter) {
				ctx.beginPath();
				ctx.arc(
					X(p.x),
					Y(p.y),
					data.chosen.includes(p.j) ? 5 : 2.6,
					0,
					Math.PI * 2,
				);
				if (data.chosen.includes(p.j)) ctx.stroke();
				else ctx.fill();
			} else {
				ctx.lineTo(X(p.x), Y(p.y));
			}
		}
		if (!scatter) {
			if (i === 3) ctx.setLineDash([5, 5]);
			ctx.stroke();
			ctx.setLineDash([]);
		}
	}
	function describe(j) {
		read.innerHTML =
			`${xs?.[j] ?? j + 1} ms &nbsp; ` +
			rows[j]
				.map((v, k) =>
					!sync || active.has(k)
						? mark(k + offset) +
							fmt(v) +
							(banded && k === band + 2
								? ` ± ${fmt(2 * data.bands[j][band])}`
								: "")
						: "",
				)
				.join(" &nbsp; ");
	}
	if (sync) {
		const j = Number(el("scrub").value);
		ctx.fillStyle = "#415d7b80";
		ctx.fillRect(X(j + 1), top, 1, bottom - top);
		describe(j);
	} else if (scatter)
		read.textContent = "Point to a setting to see its tuning, delay and noise.";
	else
		describe(
			xs
				? xs.indexOf(25)
				: Math.min(
						rows.length - 1,
						(data.points[data.chosen[0]].delay ?? rows.length) - 1,
					),
		);
	canvas.onpointermove = (event) => {
		if (scatter) {
			const dist = (p) =>
				Math.hypot(X(p.x) - event.offsetX, Y(p.y) - event.offsetY);
			const near = points.reduce((a, b) => (dist(a) < dist(b) ? a : b));
			read.innerHTML =
				mark(near.i) +
				data.names[near.i] +
				" · " +
				data.points[near.j].tuning +
				" · " +
				near.x +
				" ms · " +
				fmt(near.y) +
				" mA";
			return;
		}
		const pos = low + ((event.offsetX - left) / (right - left)) * (high - low);
		const j = xs
			? xs.reduce(
					(a, v, k) => (Math.abs(v - pos) < Math.abs(xs[a] - pos) ? k : a),
					0,
				)
			: Math.max(0, Math.min(rows.length - 1, Math.round(pos) - 1));
		if (sync) {
			el("scrub").value = j;
			replay();
		} else describe(j);
	};
}
function replay() {
	chart("velocity", data.velocity, "rpm", "ms", { sync: true });
	chart("disturbance", data.disturbance, "Equivalent mA", "ms", { sync: true });
}
function draw() {
	if (!data) return;
	chart("trade", [], "Noise · mA σ", "Delay · ms", { scatter: true });
	chart("response", data.response, "Recovered mA", "ms", {
		reference: data.search.step_ma * data.search.detection_fraction,
	});
	chart("prediction", data.prediction, "RMSE · °", "Horizon · ms", {
		xs: data.horizons,
	});
	const z = el("level").selectedIndex,
		target = [68.27, 95.45, 99.73][z];
	el("expected").textContent =
		`Dotted line marks expected coverage of ${target}%.`;
	chart(
		"coverage",
		data.coverage.map((row) => row[z].map((x) => 100 * x)),
		"Coverage · %",
		"Horizon · ms",
		{ offset: 2, xs: data.horizons, reference: target },
	);
	replay();
}
el("legend").onchange = (e) => {
	const key = Number(e.target.value);
	if (e.target.checked) active.add(key);
	else active.delete(key);
	replay();
};
el("startup").onchange = () => {
	el("scrub").min = el("startup").checked ? 0 : data.search.warmup_ms;
	replay();
};
el("scrub").oninput = replay;
el("band").onchange = replay;
el("level").onchange = draw;
window.addEventListener("resize", draw);
async function get(path) {
	const response = await fetch(`/motor/observer/${path}`);
	const body = await response.json();
	if (!response.ok) throw new Error(body.error);
	return body;
}
async function compare(query = "") {
	el("status").textContent = "Replaying observers…";
	el("demo").disabled = el("compare").disabled = true;
	try {
		const result = await get(`benchmark${query}`);
		render(result, query ? "Bench recording" : "Simulation · seeds 41 / 73");
		el("status").textContent = "";
	} catch (error) {
		el("status").textContent = error.message;
	} finally {
		el("demo").disabled = false;
		el("compare").disabled = el("train").options.length < 2;
	}
}
el("demo").onclick = () => compare();
document.querySelector("form").onsubmit = (e) => {
	e.preventDefault();
	compare(
		"?" +
			new URLSearchParams(
				["train", "test", "gain"].map((id) => [id, el(id).value]),
			),
	);
};
await compare();
try {
	const traces = (await get("traces")).filter((t) => t.count >= 1000);
	for (const t of traces) {
		for (const id of ["train", "test"]) {
			el(id).add(
				new Option(
					`${new Date(t.started * 1000).toLocaleString()} · ${t.count} ms`,
					t.id,
				),
			);
		}
	}
	el("available").textContent =
		`${traces.length} eligible recordings. Requires two saved 1 kHz captures of at least one second. Older 50 Hz logs and current probes are excluded.`;
	if (traces.length >= 2) {
		el("train").selectedIndex = 1;
		el("train").onchange = () => {
			el("gain").value = traces[el("train").selectedIndex].gain || "";
		};
		el("train").onchange();
		el("compare").disabled = false;
	}
} catch (error) {
	el("available").textContent = error.message;
}
