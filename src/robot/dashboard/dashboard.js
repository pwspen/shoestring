// Follower dashboard: rerun's viewer of the run on the left (see viewer.md),
// and on the right the controls: start, stop and restart the control loop
// process (supervisor.md), its output, and its settings. The service serves
// this page and relays the controls to whichever run is up (page.py).

/**
 * @typedef {{ t: number, hz: number, errors: number,
 *   joints: Record<string, {position:number,target:number}>, ranges?: Record<string,[number,number]>, settings?: Settings,
 *   manual?: Record<string, number>, bouncing?: string[], hand_demo?: string | null,
 *   zone_legend?: {min:number,max:number,palette:string[]} }} Snapshot
 * @typedef {{ state: "stopped" | "starting" | "running" | "stopping" | "crashed",
 *   pid: number | null, exit_code: number | null, log?: string[] }} Process
 * @typedef {Partial<Snapshot> & { process?: Process | null }} Message
 * @typedef {{ fps: number, load_limit: number,
 *   grip_limit: number | null, stall_time: number, reach_line: boolean,
 *   tip_trail: boolean, leader_arm?: boolean, zone_metric?:string, zone_pose?:string, fade_time: number }} Settings
 * @typedef {{ grpc_port: number, viewer: string }} Config
 */

const ALARM = "#f55";

document.head.insertAdjacentHTML(
	"beforeend",
	`<style>
  body { margin: 0; height: 100vh; display: flex; background: #111; color: #ddd;
         font: 14px system-ui, sans-serif; }
  main { flex: 1; min-width: 0; overflow: hidden; position: relative; }
  main p { margin: 40px auto; max-width: 420px; color: #777; line-height: 1.5; }
  aside { flex: 0 0 340px; overflow-y: auto; padding: 20px; box-sizing: border-box;
          border-left: 1px solid #222; }
  h1 { font-size: 18px; margin: 0 0 4px; }
  .status { color: #888; margin-bottom: 16px; }
  .status b { color: #5c5; }
  .status b.off { color: ${ALARM}; }
  .controls { margin-bottom: 12px; }
  .controls button { margin-right: 6px; }
  button:disabled { opacity: 0.4; cursor: default; }
  .log { margin: 0 0 16px; padding: 8px; max-height: 240px; overflow: auto;
         background: #181818; border-radius: 4px; color: #aaa; font-size: 12px;
         white-space: pre-wrap; }
  .trims { font-variant-numeric:tabular-nums; margin:10px 0; }
  .trims > div { margin:8px 0; }
  .manual button { padding:3px 7px; font-size:12px; background:#262a31; color:#c6cedb;
                  border:1px solid #444c59; }
  .manual button:hover { border-color:#9ebfff; }
  .manual button[aria-pressed=true] { background:#2a5bd7; color:white; border-color:#538cff; }
  .manual #handDemo { padding:5px 10px; margin-right:8px; }
  #handPhase { color:#9ebfff; font-size:12px; }
  .trims small { display:inline; margin-left:8px; color:#999; }
  .trims b { float:right; color:#9ebfff; }
  .track { display:grid; grid-template-columns:36px 1fr 36px auto; align-items:center;
           color:#aaa; font-size:11px; gap:5px; }
  .track span:last-of-type { text-align:right; }
  .rail { position:relative; margin:0 6px; height:22px; }
  .rail::before { content:""; position:absolute; inset:10px 0; background:#505866; }
  .rail i { position:absolute; top:6px; width:10px; height:10px; border-radius:50%;
            background:#9ebfff; transform:translateX(-50%); pointer-events:none; }
  .rail input { appearance:none; background:none; border:0; padding:0; cursor:ew-resize; position:absolute;
                margin:0; inset:0 -6px; width:calc(100% + 12px); height:22px; }
  .rail input::-webkit-slider-thumb { appearance:none; width:12px; height:18px;
                background:linear-gradient(90deg,transparent 5px,#ffc26b 5px 7px,transparent 7px); }
  .rail input::-moz-range-thumb { border:0; width:12px; height:18px;
                background:linear-gradient(90deg,transparent 5px,#ffc26b 5px 7px,transparent 7px); }
  #trimSpeed { width:100%; margin:6px 0; padding:0; accent-color:#538cff; }
  .manual output { float:right; font-variant-numeric:tabular-nums; }
  .log:empty { display: none; }
  .manual .explain { font-size:12px; }
  .explain { color: #999; font-size: 13px; line-height: 1.4; margin-bottom: 6px; }
  h2 { font-size: 15px; margin: 24px 0 10px; }
  label:not([hidden]) { display: block; margin-bottom: 12px; }
  label input { width: 64px; margin: 0 4px 0 8px; background: #1b1b1b; color: #ddd;
                border: 1px solid #333; border-radius: 4px; padding: 3px 6px; }
  .overlays label:not([hidden]) { display: inline-block; margin-right: 8px; }
  .overlays input[type=checkbox] { width: auto; margin: 0 6px 0 0; accent-color: #538cff; }
  .zones select { background:#222; color:inherit; border:1px solid #555;
    border-radius:5px; padding:5px; margin-left:10px; }
  .scale { height:10px; border-radius:5px; margin:8px 0 4px; }
  .ends { display:flex; justify-content:space-between; font-variant-numeric:tabular-nums; }
  .zones small { display:block; color:#bbb; margin-top:6px; }
  .overlays small { display: block; color: #aaa; }
  .overlays output { color: ${ALARM}; }
  label small { display: block; color: #888; font-size: 12px; margin-top: 3px; }
  button { background: #2a5bd7; color: #fff; border: 0; border-radius: 4px;
           padding: 6px 16px; font: inherit; cursor: pointer; }
  .saved { margin-left: 10px; font-size: 13px; color: #888; }
</style>`,
);

document.body.innerHTML = `
<main></main>
<aside>
  <a href="/" style="display:inline-block;color:inherit;margin-bottom:16px">← Home</a>
  <h1>Follower</h1>
  <div class=status></div>
  <div class=controls>
    <button data-action=start>Start</button><button data-action=stop>Stop</button><button
      data-action=restart title="Stop, then start again with the latest code">Restart</button>
  </div>
  <pre class=log></pre>
  <section class=manual hidden>
    <h2>Motor status</h2>
    <div class=explain><span style="color:#9ebfff">● Position</span> · <span style="color:#ffc26b">┃ Target</span> · Drag to set angle.<br>
    Drag or use the keys to take over. Press 0 to reset all.</div>
    <button type="button" id="handDemo" aria-pressed="false">Hand demo</button>
    <span id="handPhase">5 s loop</span>
    <div class=trims></div>
    <label>Keyboard &amp; Bounce speed <output for=trimSpeed>1.00 × max</output>
      <input id=trimSpeed type=range min=0 max=1 step=0.01 value=1>
    </label>
  </section>
  <div class=explain>The view on the left is rerun's: each servo's load, its
    limits and readings are entities you can show, hide and rearrange there.</div>
  <section class=overlays hidden>
    <h2>Overlays</h2>
    <label><input name=reach_line type=checkbox>Reach line</label>
    <label><input name=tip_trail type=checkbox>Tip trail</label>
    <label hidden><input name=leader_arm type=checkbox>Leader arm</label>
    <label>Fade time<input name=fade_time type=number min=0.1 max=10 step=any required>s</label>
    <small>Fade time also sets the window for max speed.</small>
    <output role=status></output>
  </section>
  <section class=zones hidden>
    <h2>Arm colors</h2>
    <label>Compare<select name=zone_metric>
      <option value=materials>Original materials</option>
      <option value=parts>Parts</option>
      <option value=mass>Mass</option>
      <option value=pan>Pan inertia</option>
      <option value=shoulder>Shoulder inertia</option>
      <option value=elbow>Elbow inertia</option>
    </select></label>
    <label hidden>Reference pose<select name=zone_pose>
      <option>Extended</option><option>Bent</option>
    </select></label>
    <div class=legend hidden>
      <div class=scale></div>
      <div class=ends><span></span><span></span></div>
      <small>Hotter means lower. Seven zones from the Standard benchmark with an empty hand. Values stay fixed as the arm moves.</small>
    </div>
  </section>
  <p><a href="/parts.html" target="_blank" rel="noopener" style="color:inherit">Arm mass and inertia ↗</a></p>
  <h2>Settings</h2>
  <form>
    <label>Control loop rate<input name=fps type=number min=1 max=200 step=1>Hz
      <small>How many times a second the follower is sent the leader's position.</small></label>
    <label>Load limit<input name=load_limit type=number min=0 max=100 step=1>%
      <small>A joint stops following the leader before it pushes harder than this
        share of its torque limit, so the servo doesn't overload. 0 turns this off.</small></label>
    <label>Grip limit<input name=grip_limit type=number min=0 max=100 step=1
        placeholder=same>%
      <small>The gripper's own load limit, i.e. how hard it squeezes. Empty uses
        the load limit.</small></label>
    <label>Stall time<input name=stall_time type=number min=0 max=2 step=0.05>s
      <small>How long a joint may push over its limit without moving before it's
        held. Fast free moves never count.</small></label>
    <button>Update</button><span class=saved></span>
  </form>
  <div class=explain>Changes apply on the next control cycle and are kept across
    Restart, until main.py exits; the command line sets the starting values.</div>
</aside>`;
const statusLine = /** @type {HTMLElement} */ (
	document.querySelector(".status")
);
const main = /** @type {HTMLElement} */ (document.querySelector("main"));
const log = /** @type {HTMLElement} */ (document.querySelector(".log"));
/** @type {NodeListOf<HTMLButtonElement>} */
const buttons = document.querySelectorAll(".controls button");

/** @type {Snapshot | null} */
let snapshot = null;
/** @type {Process | null} null while there's no run */
let process = null;
// Whether the service answers; the page loaded from it, so start hopeful.
let connected = true;
let lastMessage = 0;

/**
 * @param {number | null | undefined} value
 * @param {string} unit
 */
function fmt(value, unit = "", digits = 1) {
	return typeof value === "number" && Number.isFinite(value)
		? `${value.toFixed(digits)}${unit}`
		: "–";
}

const manual = /** @type {HTMLElement} */ (document.querySelector(".manual"));
const handDemo = manual.querySelector("#handDemo");
const handPhase = manual.querySelector("#handPhase");
handDemo.addEventListener("click", () => {
	sendKeys(undefined, {
		hand_demo: handDemo.getAttribute("aria-pressed") !== "true",
	});
});
const bindings = [
	["shoulder_pan", "Shoulder pan", "jl"],
	["shoulder_lift", "Shoulder lift", "ki"],
	["elbow_flex", "Elbow flexion", "hu"],
	["forearm_roll", "Forearm roll", "qe"],
	["wrist_flex", "Wrist flexion (up/down)", "yo"],
	["wrist_deviation", "Wrist deviation", "ad"],
	["splay", "Splay", "ws"],
	["thumb", "Thumb curl", "rf"],
	["pair", "Paired finger curl", "tg"],
];
/** @type {Record<string,number>} */
let angles = {};
const rows = bindings.map(([name, label, keys]) => {
	const row = document.createElement("div");
	row.innerHTML = `<b></b>${label}<small>${keys.toUpperCase().split("").join(" / ")}</small>
 <div class="track"><span></span><div class="rail"><i></i><input type="range" step="0.1" aria-label="${label}"></div><span></span>
 <button type="button" aria-label="Bounce ${label}" aria-pressed="false">Bounce</button></div>`;
	const bounce = row.querySelector("button");
	bounce.addEventListener("click", () => {
		sendKeys(undefined, {
			bounce: { [name]: bounce.getAttribute("aria-pressed") !== "true" },
		});
	});
	const slider = row.querySelector("input");
	const dot = row.querySelector("i");
	const value = row.querySelector("b");
	const [min, max] = row.querySelectorAll("span");
	slider.addEventListener("input", () => {
		angles[name] = slider.valueAsNumber;
		if (!pending) sendKeys();
	});
	manual.querySelector(".trims")?.append(row);
	return { row, name, slider, dot, value, min, max, bounce };
});
const trimSpeed = /** @type {HTMLInputElement} */ (
	manual.querySelector("#trimSpeed")
);
const speedLabel = manual.querySelector("output");
trimSpeed.addEventListener("input", () => {
	speedLabel.textContent = `${trimSpeed.valueAsNumber.toFixed(2)} × max`;
	if (!pending) sendKeys();
});
const held = new Set();
let sending = Promise.resolve();
let pending = 0;

// Keep releases behind presses even when a request takes several frames.
function sendKeys(keys = [...held].join(""), changes = {}) {
	const requested = angles;
	angles = {};
	pending++;
	sending = sending.then(async () => {
		const speed = trimSpeed.valueAsNumber;
		try {
			const response = await fetch("/axes", {
				method: "POST",
				headers: { "Content-Type": "application/json" },
				body: JSON.stringify({ keys, speed, angles: requested, ...changes }),
				signal: AbortSignal.timeout(1000),
			});
			if (!response.ok) throw new Error(response.statusText);
		} catch (error) {
			held.clear();
			console.warn("Arm controls disconnected", error);
		} finally {
			pending--;
			if (
				!pending &&
				(Object.keys(angles).length || speed !== trimSpeed.valueAsNumber)
			)
				sendKeys();
		}
	});
}

function releaseKeys() {
	if (!held.size) return;
	held.clear();
	sendKeys();
}

window.addEventListener(
	"keydown",
	(event) => {
		if (
			manual.hidden ||
			event.ctrlKey ||
			event.altKey ||
			event.metaKey ||
			(!manual.contains(event.target) &&
				event.target instanceof HTMLElement &&
				event.target.closest("input, textarea, select, [contenteditable]"))
		)
			return;
		const key = event.key.toLowerCase();
		if (
			key.length !== 1 ||
			(key !== "0" && !bindings.some(([, , keys]) => keys.includes(key)))
		)
			return;
		event.preventDefault();
		event.stopPropagation();
		if (event.repeat || held.has(key)) return;
		if (key === "0") {
			held.clear();
			angles = {};
			sendKeys("0");
		} else {
			held.add(key);
			sendKeys();
		}
	},
	true,
);
window.addEventListener(
	"keyup",
	(event) => {
		if (held.delete(event.key.toLowerCase())) {
			event.stopPropagation();
			sendKeys();
		}
	},
	true,
);
window.addEventListener("blur", releaseKeys);
document.addEventListener("visibilitychange", releaseKeys);
setInterval(() => {
	if (held.size && !pending) sendKeys();
}, 120);

function renderStatus() {
	const state = process?.state;
	const live = state === "running" && Date.now() - lastMessage < 1500;
	manual.hidden = !live || !snapshot?.manual || !snapshot.ranges;
	handDemo.setAttribute("aria-pressed", String(Boolean(snapshot?.hand_demo)));
	handPhase.textContent = snapshot?.hand_demo ?? "5 s loop";
	if (manual.hidden) releaseKeys();
	else
		for (const { row, name, slider, dot, value, min, max, bounce } of rows) {
			row.hidden =
				!(name in snapshot.ranges) ||
				snapshot.ranges[name][0] === snapshot.ranges[name][1];
			if (row.hidden) continue;
			bounce.setAttribute(
				"aria-pressed",
				String(snapshot.bouncing?.includes(name) ?? false),
			);
			const [lo, hi] = snapshot.ranges[name];
			const { position, target } = snapshot.joints[name];
			slider.min = String(lo);
			slider.max = String(hi);
			min.textContent = fmt(lo, "°");
			max.textContent = fmt(hi, "°");
			if (!slider.matches(":active") && !(name in angles))
				slider.valueAsNumber = target;
			slider.setAttribute("aria-valuetext", fmt(slider.valueAsNumber, "°"));
			slider.title = `Target ${fmt(slider.valueAsNumber, "°")}`;
			value.textContent = fmt(position, "°");
			dot.style.left = `${Math.min(100, Math.max(0, (100 * (position - lo)) / (hi - lo)))}%`;
		}
	const errors = snapshot?.errors
		? ` · ${snapshot.errors} failed servo reads`
		: "";
	/** @type {Record<string, string>} */
	const words = {
		starting: "control loop starting…",
		running: "no data from the control loop",
		stopping: "control loop stopping…",
		stopped: "control loop stopped",
		crashed: `control loop crashed (exit code ${process?.exit_code})`,
	};
	const idle = !connected
		? "can't reach the service, retrying…"
		: state
			? words[state]
			: "no run: start one with `uv run main`";
	statusLine.innerHTML = live
		? `<b>●</b> live · ${fmt(snapshot?.hz, " Hz")} control loop${errors}`
		: `<b class=off>●</b> ${idle}`;
	/** @type {Record<string, boolean>} */
	const enabled = {
		start: state === "stopped" || state === "crashed",
		stop: state === "starting" || state === "running",
		restart: !!state && state !== "stopping",
	};
	for (const button of buttons)
		button.disabled = !enabled[button.dataset.action ?? ""];
}

// The process's output, while it isn't running normally.
function renderLog() {
	const lines = process?.log ?? [];
	const scrolled = log.scrollTop + log.clientHeight >= log.scrollHeight - 4;
	log.textContent = lines.join("\n");
	if (scrolled) log.scrollTop = log.scrollHeight;
}

const panel = /** @type {HTMLElement} */ (document.querySelector(".overlays"));
const overlays = panel.querySelectorAll("input");
const overlayError = /** @type {HTMLElement} */ (panel.querySelector("output"));

const zones = document.querySelector(".zones");
const metric = zones.querySelector("[name=zone_metric]");
const pose = zones.querySelector("[name=zone_pose]");
const legend = zones.querySelector(".legend");
let lastScale = "";

function fillZones() {
	const settings = snapshot?.settings;
	zones.hidden = panel.hidden || !settings?.zone_metric;
	if (zones.hidden) return;
	if (!metric.disabled) metric.value = settings.zone_metric;
	if (!pose.disabled) pose.value = settings.zone_pose;
	pose.parentElement.hidden = !["pan", "shoulder", "elbow"].includes(
		settings.zone_metric,
	);
	const scale = snapshot.zone_legend;
	legend.hidden = !scale;
	if (!scale) return;
	const key = [
		settings.zone_metric,
		settings.zone_pose,
		scale.min,
		scale.max,
	].join("/");
	if (key === lastScale) return;
	lastScale = key;
	legend.querySelector(".scale").style.background =
		`linear-gradient(to right,${scale.palette.join(",")})`;
	const unit =
		settings.zone_metric === "parts"
			? "parts"
			: settings.zone_metric === "mass"
				? "g"
				: "kg·m²";
	const format = (value) =>
		value.toLocaleString("en-US", {
			maximumFractionDigits: unit === "g" ? 1 : 6,
		}) +
		" " +
		(unit === "parts" && value === 1 ? "part" : unit);
	legend.querySelector(".ends span:first-child").textContent =
		`Min ${format(scale.min)}`;
	legend.querySelector(".ends span:last-child").textContent =
		`Max ${format(scale.max)}`;
}

for (const field of [metric, pose]) {
	field.addEventListener("change", async () => {
		field.disabled = true;
		const result = await updateSettings({ [field.name]: field.value });
		field.disabled = false;
		overlayError.textContent = result.error ?? "";
		if (result.error) fillZones();
	});
}

function fillOverlays() {
	panel.hidden = !snapshot?.settings || !process;
	fillZones();
	const settings = snapshot?.settings;
	if (panel.hidden || !settings) return;
	for (const field of overlays) {
		if (field.disabled) continue;
		if (field.name === "fade_time") {
			if (field !== document.activeElement)
				field.value = String(settings.fade_time);
		} else {
			const value = settings[/** @type {keyof Settings} */ (field.name)];
			if (field.parentElement) field.parentElement.hidden = value == null;
			field.checked = value === true;
		}
	}
}

// Apply one overlay at a time without submitting unfinished limit edits.
for (const field of overlays) {
	field.addEventListener("keydown", (event) => {
		if (field.type === "number" && event.key === "Enter") field.blur();
	});
	field.addEventListener("change", async () => {
		if (!field.reportValidity()) return;
		const value =
			field.type === "checkbox" ? field.checked : field.valueAsNumber;
		field.disabled = true;
		const result = await updateSettings({ [field.name]: value });
		field.disabled = false;
		overlayError.textContent = result.error ?? "";
	});
}

/** @param {Partial<Settings>} changes */
async function updateSettings(changes) {
	const response = await fetch("/settings", {
		method: "POST",
		body: JSON.stringify(changes),
	}).catch(() => null);
	if (!response) return { error: "no connection" };
	return response.json().catch(() => ({ error: "invalid server response" }));
}

const form = /** @type {HTMLFormElement} */ (document.querySelector("form"));
const saved = /** @type {HTMLElement} */ (document.querySelector(".saved"));
// While the person is editing, incoming snapshots don't overwrite the form.
let editing = false;

/** @param {string} name */
const input = (name) =>
	/** @type {HTMLInputElement} */ (form.elements.namedItem(name));

function fillForm() {
	const settings = snapshot?.settings;
	if (editing || !settings) return;
	input("fps").value = String(settings.fps);
	input("load_limit").value = String(settings.load_limit);
	input("grip_limit").value =
		settings.grip_limit === null ? "" : String(settings.grip_limit);
	input("stall_time").value = String(settings.stall_time);
}

form.addEventListener("input", () => {
	editing = true;
	saved.style.color = "#888";
	saved.textContent = "not applied yet";
});
form.addEventListener("submit", async (event) => {
	event.preventDefault();
	const grip = input("grip_limit").value;
	const result = await updateSettings({
		fps: Number(input("fps").value),
		load_limit: Number(input("load_limit").value),
		grip_limit: grip === "" ? null : Number(grip),
		stall_time: Number(input("stall_time").value),
	});
	if (!result.error) {
		editing = false;
		saved.style.color = "#5c5";
		saved.textContent = "applied";
	} else {
		saved.style.color = ALARM;
		saved.textContent = result.error;
	}
});

for (const button of buttons)
	button.addEventListener("click", async () => {
		for (const b of buttons) b.disabled = true;
		await fetch("/control", {
			method: "POST",
			body: JSON.stringify({ action: button.dataset.action }),
		}).catch(() => null);
		renderStatus(); // the stream brings the new state
	});

// Request the next snapshot only after handing the last one to the viewer.
// A suspended tab has at most one request outstanding. A new service or run
// starts a fresh RRD stream, even if the old cursor still looks valid.
/** @param {any} viewer */
async function follow(viewer) {
	let cursor = "";
	let channel;
	while (true) {
		await new Promise((resolve) => requestAnimationFrame(resolve));
		const start = performance.now();
		try {
			const response = await fetch(
				`/live?after=${encodeURIComponent(cursor)}`,
				{
					signal: AbortSignal.timeout(cursor ? 10000 : 60000),
				},
			);
			if (!response.ok) throw new Error(response.statusText);
			const next = response.headers.get("X-Cursor") ?? "";
			const data = new Uint8Array(await response.arrayBuffer());
			if (data.length) {
				if (!channel || next.split(".")[0] !== cursor.split(".")[0]) {
					if (channel) {
						channel.close();
						await viewer.close("all");
					}
					channel = viewer.openChannel("Robot");
				}
				channel.sendRrd(data);
				cursor = next;
			}
		} catch (error) {
			console.warn("Retrying the live view", error);
			await new Promise((resolve) => setTimeout(resolve, 1000));
		}
		// Limit display traffic independently of physics and recording.
		const delay = 30 - (performance.now() - start);
		if (delay > 0) await new Promise((resolve) => setTimeout(resolve, delay));
	}
}

async function startViewer() {
	try {
		const config = /** @type {Config} */ (
			await (await fetch("/config.json")).json()
		);
		const { WebViewer } = await import(config.viewer);
		const starting = new WebViewer();
		await starting.start(null, main, {
			hideWelcomeScreen: true,
			analytics: "off",
			checkForUpdatesOnStartup: false,
			width: "100%",
			height: "100%",
		});
		await follow(starting);
	} catch (error) {
		main.innerHTML = `<p>rerun's viewer didn't load: ${error}</p>`;
	}
}

const events = new EventSource("/events");
events.onopen = () => {
	connected = true;
	renderStatus();
};
events.onmessage = (/** @type {MessageEvent} */ event) => {
	const message = /** @type {Message} */ (JSON.parse(event.data));
	process = message.process ?? null;
	if (message.joints) {
		snapshot = /** @type {Snapshot} */ (message);
		lastMessage = Date.now();
	}
	renderStatus();
	renderLog();
	fillOverlays();
	fillForm();
};
events.onerror = () => {
	connected = false;
	process = null;
	fillOverlays();
	renderStatus();
};
setInterval(renderStatus, 1000);
renderStatus();
startViewer();
