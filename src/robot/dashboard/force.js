import { motorChart } from "./motor-chart.js";

const el = (id) => document.getElementById(id);
const floors = { angle: 0.1, load: 1, effort: 1 };
const chart = motorChart(el("chart"), floors, null, [
	{ key: "angle", digits: 2 },
	{ key: "effort", digits: 1 },
	{ key: "load", digits: 4 },
]);
let scale = {},
	signature = "",
	fitPlot;
let history = [],
	token = null,
	sequence = 0,
	busy = false,
	pending = null,
	timer;
let held = null,
	movable = false,
	ready = false;
const connected = () => token !== null;
const calibrated = () => scale.newtons_per_count != null;

function curve(points) {
	const panel = el("fit");
	fitPlot?.destroy();
	fitPlot = null;
	if (!points.length) return;
	const sorted = points.slice().sort((a, b) => a[0] - b[0]);
	const x = sorted.map((p) => p[0]);
	const grams = sorted.map((p) => p[1]);
	const slope = scale.newtons_per_count / 0.00980665;
	const prediction = x.map((v) =>
		calibrated() ? (v - scale.zero) * slope : null,
	);
	const axis = {
		font: "11px system-ui",
		stroke: "#526c81",
		grid: { stroke: "#e1e9ef" },
		ticks: { show: false },
	};
	function range(_, lo, hi) {
		const margin = Math.max(1, (hi - lo) * 0.12);
		return [lo - margin, hi + margin];
	}
	fitPlot = new window.uPlot(
		{
			width: panel.clientWidth,
			height: panel.clientHeight,
			padding: [10, 18, 0, 0],
			cursor: { drag: { x: false, y: false } },
			legend: { show: false },
			scales: { x: { time: false, range }, y: { range } },
			axes: [
				{ ...axis, size: 28, space: 76 },
				{ ...axis, size: 52 },
			],
			series: [
				{},
				{ stroke: "#11776a", width: 2, points: { show: false } },
				{
					stroke: "#376ac6",
					width: 0,
					paths: () => null,
					points: { show: true, size: 9, fill: "#376ac6" },
				},
			],
		},
		[x, prediction, grams],
		panel,
	);
}
new ResizeObserver(() => {
	const panel = el("fit");
	fitPlot?.setSize({ width: panel.clientWidth, height: panel.clientHeight });
}).observe(el("fit"));

function applyScale(next) {
	const key = JSON.stringify(next);
	if (key === signature) return;
	signature = key;
	scale = next;
	const points = scale.points ?? [];
	el("points").replaceChildren();
	points.forEach(([counts, grams], index) => {
		const row = el("points").insertRow();
		row.insertCell().textContent = counts;
		row.insertCell().textContent = grams;
		const remove = document.createElement("button");
		remove.textContent = "Remove";
		remove.setAttribute("aria-label", `Remove ${grams} g at ${counts} counts`);
		remove.onclick = () => queue({ action: "remove", index });
		row.insertCell().append(remove);
	});
	el("empty").hidden = points.length > 0;
	el("count").textContent =
		`${points.length} point${points.length === 1 ? "" : "s"}`;
	el("model").textContent = calibrated()
		? `${scale.manual ? "CLI scale · Save a point to refit" : points.length ? "Linear fit" : "Saved scale"} · ${(scale.newtons_per_count / 0.00980665).toPrecision(5)} g/count · Zero at ${scale.zero.toFixed(1)} counts`
		: points.length < 2
			? "Save two different weights to fit a line."
			: "No reliable fit. Check for noisy readings or too little change in weight.";
	el("quantity").textContent = calibrated() ? "Force" : "Load cell";
	el("units").textContent = calibrated() ? "Newtons" : "Counts";
	floors.load = calibrated() ? 0.005 : 1;
	curve(points);
	chart.reset();
	for (const row of history) row.load = load(row.raw);
	draw();
}
function load(raw) {
	if (raw == null || raw === 8388607 || raw === -8388608) return null;
	return calibrated() ? (raw - scale.zero) * scale.newtons_per_count : raw;
}
function draw() {
	const last = history.at(-1);
	el("angle").textContent =
		last?.angle == null ? "—" : `${last.angle.toFixed(2)}°`;
	el("raw").textContent = last?.raw ?? "—";
	el("effort").textContent =
		last?.effort == null ? "—" : `${last.effort.toFixed(1)}%`;
	el("force").textContent =
		calibrated() && last?.load != null ? `${last.load.toFixed(3)} N` : "—";
	const start = history.at(-20) ?? history[0];
	el("rate").textContent =
		history.length < 2
			? "Waiting for samples"
			: `${((Math.min(20, history.length) - 1) / (last.time - start.time)).toFixed(1)} Hz`;
	chart.update(history, false);
}
function notice(text, tone = "") {
	el("notice").textContent = text;
	el("notice").className = tone;
}
function release() {
	held?.button.removeAttribute("data-held");
	held = null;
}
function stopJog() {
	if (!held) return;
	queue({ action: "poll" });
}
let saving = false;
function controls() {
	const online = connected();
	el("connect").textContent = online ? "Disconnect" : "Connect server USB";
	el("connect").disabled = !online && busy;
	el("state").textContent = online ? "Connected" : "Disconnected";
	el("state").dataset.tone = online ? "good" : "";
	el("stop").disabled = !online;
	for (const id of ["left", "right"])
		el(id).disabled = !online || !movable || !!pending;
	el("save").disabled = !online || !ready || !!held || !!pending || saving;
	for (const button of el("points").querySelectorAll("button"))
		button.disabled = !online || !!held || !!pending || saving;
}
let commandWarning = "";
function update(reply, action) {
	token = reply.token;
	sequence = reply.sequence;
	applyScale(reply.scale);
	for (const [tick, raw, ticks, error, effort] of reply.rows) {
		history.push({
			tick,
			time: tick / 1e6,
			gapTicks: 250000,
			angle: ticks == null ? null : (ticks * 360) / 4096,
			raw,
			error,
			effort,
			load: load(raw),
		});
	}
	const last = history.at(-1);
	while (history.length && last.time - history[0].time > 61) history.shift();
	draw();
	ready = reply.ready;
	movable =
		reply.extended && reply.fresh && last?.angle != null && last.error === 0;
	if (!movable || reply.message) release();
	el("torque").textContent =
		"ID 1 · Torque " +
		(reply.torque == null ? "unknown" : reply.torque ? "on" : "off");
	if (reply.message && ["poll", "off"].includes(action))
		commandWarning = reply.message;
	if (commandWarning) notice(commandWarning, "bad");
	else if (!reply.fresh) notice("Waiting for fresh telemetry…");
	else if (!reply.extended)
		notice(
			"Update KB2040 firmware for speed control and torque feedback.",
			"bad",
		);
	else if (!movable)
		notice(
			last.error == null
				? "No reply from servo 1. Check power and jumpers."
				: `Servo error ${last.error}. Jog disabled.`,
			"bad",
		);
	else if (last.load == null)
		notice(
			last.raw == null ? "HX711 not responding." : "Load cell saturated.",
			"bad",
		);
	else
		notice(
			calibrated()
				? "Live · Force calibration applied."
				: "Live · Save calibration points to see newtons.",
			"good",
		);
	if (["add", "remove"].includes(action)) {
		el("save-note").textContent =
			reply.message ??
			(action === "add" ? "Point saved on server." : "Point removed.");
		if (!reply.message) el("weight").value = "";
	}
}
async function request(data, keepalive = false) {
	const response = await fetch("/motor/force/session", {
		method: "POST",
		headers: { "Content-Type": "application/json" },
		body: JSON.stringify(data),
		keepalive,
		signal: AbortSignal.timeout(1800),
	});
	const reply = await response.json();
	if (!response.ok) throw new Error(reply.error || "Bench request failed.");
	return reply;
}
function clear() {
	release();
	clearTimeout(timer);
	token = pending = null;
	ready = movable = false;
	el("torque").textContent = "ID 1";
	history = [];
	chart.reset();
	draw();
}
async function exchange(first) {
	if (busy) return;
	clearTimeout(timer);
	const start = performance.now();
	const data = first ?? pending ?? { action: "poll" };
	pending = null;
	if (data.action === "poll" && held)
		data.speed = held.sign * Number(el("speed").value);
	if (data.speed || data.action === "off" || data.action === "connect")
		commandWarning = "";
	busy = true;
	saving = ["add", "remove"].includes(data.action);
	controls();
	try {
		const reply = await request({ ...data, token, sequence });
		if (data.action === "scale") applyScale(reply.scale);
		else if (data.action === "disconnect") {
			clear();
			notice("Disconnected. The servo retains its last torque setting.");
		} else update(reply, data.action);
	} catch (error) {
		clear();
		notice(error.message, "bad");
	} finally {
		busy = false;
		saving = false;
		controls();
		if (connected())
			timer = setTimeout(
				() => exchange(),
				pending ? 0 : Math.max(0, 100 - performance.now() + start),
			);
	}
}
function queue(data) {
	release();
	pending = data;
	controls();
	if (!busy) exchange();
}
el("connect").onclick = () =>
	connected()
		? queue({ action: "disconnect" })
		: exchange({ action: "connect" });
el("stop").onclick = () => queue({ action: "off" });
el("add").onsubmit = (event) => {
	event.preventDefault();
	if (!el("save").disabled)
		queue({ action: "add", grams: el("weight").valueAsNumber });
};
function speed() {
	const value = ((Number(el("speed").value) * 360) / 4096).toFixed(1);
	el("speed-label").textContent = `≈ ${value}°/s`;
	el("speed").setAttribute("aria-valuetext", `${value} degrees per second`);
}
el("speed").oninput = speed;
speed();
for (const [id, sign] of [
	["left", -1],
	["right", 1],
]) {
	const button = el(id);
	function press() {
		if (held || button.disabled) return;
		held = { sign, button };
		button.dataset.held = "";
		controls();
		if (!busy) exchange();
	}
	button.onpointerdown = (event) => {
		if (event.button !== 0 || !event.isPrimary) return;
		button.setPointerCapture(event.pointerId);
		press();
	};
	button.onpointerup =
		button.onpointercancel =
		button.onlostpointercapture =
			stopJog;
	button.oncontextmenu = (e) => e.preventDefault();
	button.onkeydown = (e) => {
		if (e.code === "Space" || e.code === "Enter") {
			e.preventDefault();
			if (!e.repeat) press();
		}
	};
	button.onkeyup = button.onblur = stopJog;
}
window.addEventListener("blur", stopJog);
document.addEventListener("visibilitychange", stopJog);
window.addEventListener("pagehide", () => {
	release();
	if (token) request({ action: "disconnect", token }, true).catch(() => {});
});
exchange({ action: "scale" });
