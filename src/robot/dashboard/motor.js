const el = (id) => document.getElementById(id);
const modes = [...document.querySelectorAll("[data-mode]")];
const goals = [100, 0.25, 1];
let mode = 1,
	token = "",
	seq = 0,
	timer,
	last,
	historyRows = [];
let held = false,
	pending = "",
	started = 0,
	runTick,
	lastKeep,
	confirmed = false;
const labels = {
	idle: "Gates off",
	test: "Checking · gates off",
	offsets: "Measuring offsets",
	drive: "Driving",
	stopping: "Stopping",
	fault: "Fault",
};
function message(text, error = false) {
	el("notice").textContent = text;
	el("notice").className = error ? "error" : "";
}
function update() {
	const state = last?.state;
	const idle = state === "idle" && !pending && !held;
	el("state").textContent = token
		? labels[state] || "Waiting for USB"
		: "Disconnected";
	el("state").dataset.tone = !state
		? ""
		: state === "fault"
			? "bad"
			: state === "idle"
				? "good"
				: "hot";
	el("code").hidden = !!token;
	el("code").required = !token;
	el("connect").textContent = token ? "Disconnect" : "Connect server USB";
	el("config").disabled = !!token && !idle;
	el("test").disabled = !(idle && last.ready);
	el("test").textContent = last?.checked
		? "Recheck with gates off"
		: "Check with gates off";
	el("safe").disabled = !(idle && last.checked && last.ready);
	el("hold").disabled = !held && (el("safe").disabled || !el("safe").checked);
	el("hold").textContent = held ? "Release to stop" : "Hold to run";
	el("stop").disabled = !token;
	const physical = state === "drive" || state === "stopping";
	for (const [id, value] of Object.entries({
		pos: last && (last.position / 1000).toFixed(2),
		speed: last && (last.speed / 1000).toFixed(2),
		amps: physical && last.q,
		direct: physical && `${last.d} mA`,
		rotor: last && `${((last.rotor * 360) / 16384).toFixed(2)}°`,
		volts: last && `${((last.bus * 3.3 * 19) / 4095).toFixed(2)} V`,
		work: last && `${(last.work / 168).toFixed(1)} / 50 µs`,
	}))
		el(id).textContent = value === false || value == null ? "—" : value;
}
function limits() {
	const range = [+el("ma").value, +el("mrpm").value, 6][mode];
	const step = mode === 0 ? 1 : 0.01;
	for (const name of ["slider", "target"]) {
		const x = el(name);
		x.max = range;
		x.min = -range;
		x.step = step;
	}
	el("slider").value = el("target").value;
	el("min").textContent = `−${range}`;
	el("max").textContent = `+${range}`;
	el("unit").textContent = [
		"q current · mA",
		"Target · rpm",
		"Relative move · °",
	][mode];
}
for (const b of modes)
	b.onclick = () => {
		goals[mode] = +el("target").value;
		mode = +b.dataset.mode;
		for (const btn of modes)
			btn.setAttribute("aria-pressed", btn === b ? "true" : "false");
		el("target").value = goals[mode];
		limits();
		el("safe").checked = false;
		update();
	};
el("slider").oninput = () => (el("target").value = el("slider").value);
el("target").oninput = () => (el("slider").value = el("target").value);
el("ma").oninput = el("mrpm").oninput = limits;
el("config").oninput = () => {
	el("safe").checked = false;
	update();
};
el("safe").onchange = update;
function config() {
	const values = {
		mode,
		goal: Math.round(+el("target").value * (mode ? 1000 : 1)),
	};
	for (const [key, scale] of Object.entries({
		ms: 1,
		ma: 1,
		mrpm: 1000,
		mv: 1000,
		cp: 1000,
		ci: 1,
		vp: 1000,
		vi: 1000,
		vd: 1000000,
		pp: 1,
	}))
		values[key] = Math.round(+el(key).value * scale);
	return values;
}
const chart = el("chart");
function draw() {
	const width = chart.clientWidth,
		height = chart.clientHeight,
		ratio = window.devicePixelRatio || 1;
	chart.width = width * ratio;
	chart.height = height * ratio;
	const c = chart.getContext("2d");
	c.scale(ratio, ratio);
	c.font = "12px system-ui";
	c.fillStyle = "#536e86";
	const seconds = +el("window").value,
		now = historyRows.at(-1)?.time || 0;
	const points = historyRows.filter((p) => now - p.time <= seconds);
	const w = width - 52,
		h = (height - 26) / 3;
	const line = (x, y, a, b) => {
		c.beginPath();
		c.moveTo(x, y);
		c.lineTo(a, b);
		c.stroke();
	};
	c.strokeStyle = "#e1e9ef";
	for (let i = 0; i <= 4; i++) {
		const x = 44 + (w * i) / 4;
		line(x, 2, x, h * 3);
		c.textAlign = i === 4 ? "right" : "center";
		c.fillText(i === 4 ? "Now" : `${(i / 4 - 1) * seconds}s`, x, height - 4);
	}
	const curves = [
		["position", 0.1, 1000, "#11776a"],
		["speed", 0.25, 1000, "#376ac6"],
		["q", 250, 1, "#bd5e12"],
	];
	for (const [i, [key, base, scale, color]] of curves.entries()) {
		const mid = h * (i + 0.5),
			span = h / 2 - 11;
		const max = Math.max(
			base,
			...points.map((p) => Math.abs(p[key] / scale)),
			...(i === 2 ? points.map((p) => Math.abs(p.target)) : []),
		);
		c.strokeStyle = "#e1e9ef";
		line(44, mid, width - 8, mid);
		c.fillStyle = color;
		c.textAlign = "right";
		const num = Number(max.toFixed(i === 2 ? 0 : 2));
		c.fillText(num, 38, mid - span + 4);
		c.fillText(`−${num}`, 38, mid + span + 4);
		if (!points.length) {
			c.fillText("0", 38, mid + 4);
			continue;
		}
		for (const series of i === 2 ? ["target", key] : [key]) {
			c.beginPath();
			c.lineWidth = 1.9;
			c.strokeStyle = series === key ? color : "#94a3b3";
			c.setLineDash(series === key ? [] : [4, 3]);
			let prev;
			for (const p of points) {
				if (p[series] == null) {
					prev = undefined;
					continue;
				}
				const x = 44 + w * (1 - (now - p.time) / seconds),
					y = mid - (span * p[series]) / (scale * max);
				if (!prev || p.time - prev.time > 0.08 || prev.run !== p.run)
					c.moveTo(x, y);
				else c.lineTo(x, y);
				prev = p;
			}
			c.stroke();
			c.lineWidth = 1;
			c.setLineDash([]);
		}
	}
	if (!points.length) {
		c.textAlign = "center";
		c.fillStyle = "#526c81";
		c.fillText("Waiting for server USB", width / 2, height / 2 - 30);
	}
}
new ResizeObserver(draw).observe(chart);
el("window").onchange = draw;
async function post(action, more = {}) {
	const id = ++seq;
	const res = await fetch("/motor/session", {
		method: "POST",
		headers: { "Content-Type": "application/json" },
		body: JSON.stringify({ action, seq: id, token, tick: last?.tick, ...more }),
		keepalive: action === "disconnect" || action === "stop",
		signal: AbortSignal.timeout(action === "connect" ? 3000 : 500),
	});
	const body = await res.json();
	if (body.error) throw Error(body.error);
	return body;
}
function closeLink(note) {
	clearTimeout(timer);
	if (token) post("disconnect").catch(() => {});
	token = "";
	pending = "";
	last = null;
	held = false;
	confirmed = false;
	el("safe").checked = false;
	message(
		note || "Disconnected. Use a new operator code to reconnect.",
		!!note,
	);
	update();
}
function consume(samples) {
	for (const s of samples) {
		const dt = last ? ((s.tick - last.tick) >>> 0) / 20000 : 0;
		if (last && (!dt || dt > 10) && s.state !== "fault") continue;
		if (s.state === "fault") {
			last = s;
			break;
		}
		s.time = (last?.time || 0) + dt;
		const active = ["drive", "stopping"].includes(s.state);
		historyRows.push({
			...s,
			speed: s.speed,
			q: active ? s.q : null,
			target: active ? s.target : null,
		});
		last = s;
		if (s.state === "test" || s.state === "offsets" || s.state === "drive")
			confirmed = true;
	}
	historyRows = historyRows.slice(-1550);
	if (last?.state === "fault") {
		held = false;
		pending = "";
		el("safe").checked = false;
		const reason =
			last.fault === "TIMEOUT"
				? "TIMEOUT · No fresh run signal within 200 ms"
				: "Controller fault · " + last.fault;
		message(reason + ". Use the cutoff and inspect before restarting.", true);
	} else if (confirmed && last?.state === "idle") {
		held = false;
		pending = "";
		confirmed = false;
		el("safe").checked = false;
		message("Gates off. Review the trace before another run.");
	} else if (pending && performance.now() - started > 350 && !confirmed) {
		throw Error("No acknowledgement. Check the board before reconnecting.");
	} else if (last && !pending && !confirmed) {
		message(
			last.checked
				? "Check passed. Verify the setup, then hold Run."
				: "Keep the shaft still, then run the gate-off check.",
		);
	} else if (last && confirmed) {
		message(
			last.state === "test"
				? "Checking loop timing with synthetic feedback."
				: `${labels[last.state]} · release to stop.`,
		);
	}
	update();
	requestAnimationFrame(draw);
}
async function send(action, more) {
	clearTimeout(timer);
	const id = seq + 1;
	const sent = performance.now();
	try {
		const data = await post(action, more);
		if (id !== seq) return;
		consume(data.samples);
		// Echo the first acknowledged tick immediately. Count network time
		// toward later intervals instead of sleeping after each round trip.
		let delay = 32;
		if (held) {
			delay = confirmed ? Math.max(0, 25 - (performance.now() - sent)) : 5;
			if (confirmed && lastKeep === runTick) delay = 0;
		}
		timer = setTimeout(() => {
			if (
				held &&
				confirmed &&
				["drive", "offsets"].includes(last?.state) &&
				last.run === runTick &&
				lastKeep !== last.tick
			) {
				lastKeep = last.tick;
				send("keep");
			} else send("poll");
		}, delay);
	} catch (e) {
		if (id === seq) closeLink(e.message);
	}
}
el("link").onsubmit = async (e) => {
	e.preventDefault();
	if (token) {
		closeLink();
		return;
	}
	el("connect").disabled = true;
	try {
		const data = await post("connect", { code: el("code").value.trim() });
		token = data.token;
		historyRows = [];
		el("code").value = "";
		message("Waiting for paired XDrive…");
		update();
		draw();
		send("poll");
	} catch (e) {
		message(e.message, true);
	} finally {
		el("connect").disabled = false;
	}
};
function begin(action, more) {
	pending = action;
	started = performance.now();
	confirmed = false;
	update();
	send(action, more);
}
el("test").onclick = () => begin("test");
function run() {
	if (held || el("hold").disabled || !el("safe").checked) return;
	for (const input of el("config").querySelectorAll("input")) {
		if (!input.checkValidity()) {
			document.querySelector("details").open = true;
			input.reportValidity();
			return;
		}
	}
	held = true;
	runTick = last.tick;
	lastKeep = runTick;
	begin("start", { secured: true, settings: config() });
}
function stop() {
	if (!token) return;
	held = false;
	pending = "";
	el("safe").checked = false;
	message("Stop requested. Check for gates off.");
	update();
	send("stop");
}
el("stop").onclick = stop;
const hold = el("hold");
hold.onpointerdown = (e) => {
	if (e.button === 0 && e.isPrimary) {
		hold.setPointerCapture(e.pointerId);
		run();
	}
};
hold.onkeydown = (e) => {
	if ([" ", "Enter"].includes(e.key)) {
		e.preventDefault();
		if (!e.repeat) run();
	}
};
const release = () => {
	if (held) stop();
};
hold.onpointerup =
	hold.onpointercancel =
	hold.onlostpointercapture =
	hold.onblur =
		release;
window.addEventListener("keyup", (e) => {
	if ([" ", "Enter"].includes(e.key)) release();
});
window.addEventListener("blur", release);
document.addEventListener("visibilitychange", () => {
	if (document.hidden) release();
});
window.addEventListener("pagehide", () => {
	if (token) closeLink();
});
update();
