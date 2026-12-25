import { loadPlan, swingScore } from "./swing-score.js";

const el = (id) => document.getElementById(id);
const play = el("play"),
	time = el("time"),
	optimize = el("optimize"),
	status = el("status");
const url = "/motor/swing/plan",
	degrees = 180 / Math.PI;
let plan,
	start,
	animation,
	generation = 0;
function surface(id) {
	const canvas = el(id);
	const w = canvas.clientWidth,
		h = canvas.clientHeight;
	canvas.width = w * devicePixelRatio;
	canvas.height = h * devicePixelRatio;
	const ctx = canvas.getContext("2d");
	ctx.scale(devicePixelRatio, devicePixelRatio);
	ctx.font = "12px system-ui";
	return [ctx, w, h];
}
function line(ctx, color, width, points) {
	ctx.beginPath();
	for (const [x, y] of points) ctx.lineTo(x, y);
	ctx.lineWidth = width;
	ctx.strokeStyle = color;
	ctx.stroke();
}
function drawRig(index) {
	const [ctx, w, h] = surface("rig");
	const radius = Math.min(w, h) * 0.43;
	ctx.translate(w / 2, h / 2);
	const arm = ([a, b]) => {
		const l = (radius * plan.lower) / (plan.lower + plan.upper);
		const x = l * Math.sin(a),
			y = l * Math.cos(a);
		return [
			[x, y],
			[x + (radius - l) * Math.sin(b), y + (radius - l) * Math.cos(b)],
		];
	};
	const circle = ([x, y], r, color) => {
		ctx.beginPath();
		ctx.arc(x, y, r, 0, Math.PI * 2);
		ctx.fillStyle = color;
		ctx.fill();
	};
	ctx.setLineDash([4, 5]);
	line(ctx, "#567385", 1, [
		[0, -radius],
		[0, radius],
	]);
	ctx.beginPath();
	ctx.arc(0, 0, radius, 0, Math.PI * 2);
	ctx.stroke();
	ctx.setLineDash([]);
	const [joint, tip] = arm(plan.frames[index]);
	line(
		ctx,
		"#547587",
		1.5,
		plan.frames.map((f) => arm(f)[1]),
	);
	line(
		ctx,
		"#ffb080",
		2,
		plan.frames.slice(0, index + 1).map((f) => arm(f)[1]),
	);
	ctx.lineCap = "round";
	line(ctx, "#58ddc5", 10, [[0, 0], joint]);
	line(ctx, "#ffb080", 9, [joint, tip]);
	for (const point of [[0, 0], joint, tip]) {
		circle(point, 9, "#ecf7f9");
		circle(point, 5, "#16364b");
	}
}
function chart(id, index, series, step) {
	const [ctx, w, h] = surface(id);
	const values = series.flatMap(([key, scale]) =>
		plan.frames.map((f) => f[key] * scale),
	);
	const low = Math.floor(Math.min(0, ...values) / step) * step;
	const high = Math.ceil(Math.max(step, ...values) / step) * step;
	const x = (i) => 42 + ((w - 55) * i) / Math.max(plan.frames.length - 1, 1);
	const y = (v) => 12 + ((h - 40) * (high - v)) / (high - low);
	ctx.fillStyle = "#567080";
	ctx.textAlign = "right";
	for (
		let v = low;
		v <= high;
		v += Math.max(1, Math.ceil((high - low) / (step * 4))) * step
	) {
		line(ctx, v === 0 ? "#a0b6c1" : "#e2ebef", 1, [
			[42, y(v)],
			[w - 12, y(v)],
		]);
		ctx.fillText(String(v), 36, y(v) + 4);
	}
	ctx.textAlign = "center";
	for (let sec = 0; sec * 1000 <= (plan.frames.length - 1) * plan.stride; sec++)
		ctx.fillText(`${sec}s`, x((sec * 1000) / plan.stride), h - 6);
	function marker(i, color) {
		line(ctx, color, 1.5, [
			[x(i), 12],
			[x(i), h - 28],
		]);
	}
	ctx.setLineDash([4, 4]);
	if (plan.catch / plan.stride < plan.frames.length)
		marker(plan.catch / plan.stride, "#9b839a");
	ctx.setLineDash([]);
	for (const [key, scale, color] of series)
		line(
			ctx,
			color,
			2,
			plan.frames.map((f, i) => [x(i), y(f[key] * scale)]),
		);
	marker(index, "#192e42");
}
function draw() {
	if (!plan?.frames.length) return;
	const i = Number(time.value),
		ms = i * plan.stride;
	const [a, b, , , q] = plan.frames[i];
	el("clock").textContent = `${(ms / 1000).toFixed(2)} s`;
	el("phase").textContent =
		ms === 0
			? "Hanging"
			: plan.iteration
				? "Candidate"
				: ms < plan.catch
					? "Swing-up"
					: "Balance";
	el("lower").textContent = `Lower ${(degrees * a).toFixed(1)}°`;
	el("upper").textContent = `Upper ${(degrees * b).toFixed(1)}°`;
	el("amps").textContent = `${q.toFixed(3)} A`;
	drawRig(i);
	chart(
		"angles",
		i,
		[
			[0, degrees, "#00786e"],
			[1, degrees, "#b95121"],
		],
		60,
	);
	chart("current", i, [[4, 1, "#315d9b"]], 0.5);
}
function pause() {
	cancelAnimationFrame(animation);
	animation = null;
	play.textContent = "Play";
}
function tick(now) {
	time.value = Math.round((now - start) / plan.stride);
	draw();
	if (time.value === time.max) pause();
	else animation = requestAnimationFrame(tick);
}
function resume() {
	if (time.value === time.max) time.value = 0;
	start = performance.now() - time.value * plan.stride;
	play.textContent = "Pause";
	animation = requestAnimationFrame(tick);
}
play.onclick = () => (animation ? pause() : resume());
time.oninput = () => {
	pause();
	draw();
};
window.addEventListener("resize", draw);
function display(data) {
	plan = data;
	el("method").textContent =
		`Optimize swing tries four catch times within ${data.ceiling / 1000} seconds. Each candidate gets ${data.window / 1000} seconds to balance with motor-only feedback.`;
	el("model").textContent =
		data.name +
		" · " +
		data.lower +
		" / " +
		data.upper +
		` mm · Motor encoder only · Speed limit ${data.speed} rpm`;
	time.max = Math.max(0, data.frames.length - 1);
	time.value = data.iteration ? time.max : 0;
	draw();
}
function candidates(data) {
	const body = el("seeds");
	body.replaceChildren();
	el("attempts").hidden = !data.attempts.length;
	for (const result of data.attempts) {
		const row = body.insertRow();
		const { Matched: matched, Search: score } = result.results;
		const best = data.design != null && result.design === data.design;
		const label = result.baseline ? "Previous" : result.seed;
		if (best) row.className = "best";
		for (const text of [
			best ? `${label} · Saved` : label,
			`${result.catch / 1000} s`,
			`${score.wins}/${score.trials}`,
			`${score.trials - score.lost}/${score.trials}`,
			matched.reason ? `${matched.stop} ms · ${matched.reason}` : "Completed",
		])
			row.insertCell().textContent = text;
	}
}
function breakdown(data) {
	const table = el("cases");
	table.replaceChildren();
	if (!data.attempts.length) return;
	const head = table.createTHead().insertRow();
	for (const label of [
		"Parameter",
		...data.attempts.map((r) => (r.baseline ? "Previous" : `Seed ${r.seed}`)),
	]) {
		const th = document.createElement("th");
		th.textContent = label;
		head.append(th);
	}
	const body = table.createTBody();
	for (const name of Object.keys(data.results.Search.groups)) {
		const row = body.insertRow();
		row.insertCell().textContent = `${name} (n=${data.results.Search.groups[name].trials})`;
		for (const attempt of data.attempts) {
			const result = attempt.results.Search.groups[name];
			const cell = row.insertCell();
			cell.textContent = `${result.wins} / ${result.trials - result.lost}`;
			if (attempt.design === data.design) cell.className = "best";
		}
	}
	el("case-key").textContent =
		`Each cell shows settled / within limits from the shared search trials. Groups overlap and all other parameters vary too.`;
	el("breakdown").hidden = false;
}
function compare(data) {
	if (!data.board)
		return "No matching deployment recorded. Prepare will use this plan.";
	if (data.design === data.board.design)
		return data.board.verified
			? "This plan matches the last verified installation."
			: "This is the reference plan. Board installation unverified.";
	const score = swingScore({
		results: data.board.results,
		trials: data.trials,
	});
	return `${data.board.verified ? "Last installed" : "Reference"} · Catch at ${data.board.catch / 1000} s · Total ${data.board.duration / 1000} s · ${score.text}. Prepare will use the saved winner.`;
}
async function run(search) {
	pause();
	const token = ++generation;
	play.disabled = time.disabled = optimize.disabled = true;
	el("results").replaceChildren();
	status.className = "";
	if (search) {
		el("attempts").hidden = true;
		el("breakdown").hidden = true;
		el("comparison").textContent = "";
		status.textContent = "Checking the previous best…";
		el("summary").textContent = "Testing begins once the search finishes.";
	}
	async function poll() {
		try {
			const data = await (await fetch(url, { cache: "no-store" })).json();
			if (token !== generation) return;
			if (data.checking) {
				candidates(data);
				status.textContent = `Checking the winner on ${data.checkTrials.toLocaleString()} independent trials…`;
			} else if (data.candidate) {
				candidates(data);
				if (data.frames) display(data);
				const stage = data.scoring
					? "Testing randomized rigs…"
					: data.iteration > 50
						? "Refining trajectory…"
						: `Search round ${data.iteration || 0}/50`;
				status.textContent = `Seed ${data.seed} · Catch at ${data.catch / 1000} s · Candidate ${data.candidate} of ${data.total} · ${stage}`;
				el("summary").textContent =
					`Best so far · ${data.best.wins}/${data.trials} settled · ${data.trials - data.best.lost}/${data.trials} within limits`;
			}
		} catch {
			// The main request reports errors. A missed progress read is transient.
		} finally {
			if (token === generation) setTimeout(poll, 500);
		}
	}
	if (search) setTimeout(poll, 500);
	try {
		const data = await loadPlan(search);
		display(data);
		candidates(data);
		breakdown(data);
		el("comparison").textContent = compare(data);
		if (data.changed && "BroadcastChannel" in window) {
			const channel = new BroadcastChannel("pendulum-swing");
			channel.postMessage(data.version);
			channel.close();
		}
		const matched = data.results.Matched;
		const score = swingScore(data);
		status.className = score.warning ? "warn" : "";
		status.textContent = [
			search
				? data.improved
					? "New best saved"
					: data.changed
						? "Previous swing saved with new balance timing"
						: "Previous best retained"
				: "Best swing",
			`Catch at ${data.catch / 1000} s · Total ${data.duration / 1000} s`,
			data.seed == null ? "Original plan" : `Seed ${data.seed}`,
			score.text,
			score.warning,
		]
			.filter(Boolean)
			.join(" · ");
		el("summary").textContent =
			"Balance window " +
			(data.duration - data.catch) / 1000 +
			" s · Nominal peak " +
			matched.rpm +
			" rpm";
		const assumptions = el("assumptions");
		assumptions.replaceChildren();
		for (const [name, value] of Object.entries(data.assumptions)) {
			const row = assumptions.insertRow();
			row.insertCell().textContent = name;
			row.insertCell().textContent = value;
		}
		for (const [name, r] of Object.entries(data.results)) {
			const row = el("results").insertRow();
			for (const value of [
				name === "Matched" ? "Nominal replay" : name,
				`${r.wins}/${r.trials}`,
				`${r.trials - r.lost}/${r.trials}`,
				r.peak.toFixed(3),
			])
				row.insertCell().textContent = value;
		}
		time.disabled = play.disabled = data.frames.length < 2;
		if (
			!play.disabled &&
			!matchMedia("(prefers-reduced-motion: reduce)").matches
		)
			resume();
	} catch (error) {
		status.textContent = error.message;
		status.className = "warn";
	} finally {
		generation++;
		optimize.disabled = false;
	}
}
optimize.onclick = () => run(true);
run(false);
