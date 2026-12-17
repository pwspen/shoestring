// Follower dashboard: rerun's viewer of the run on the left (see viewer.md),
// and on the right the controls: start, stop and restart the control loop
// process (supervisor.md), its output, and its settings. The service serves
// this page and relays the controls to whichever run is up (page.py).

/**
 * @typedef {{ t: number, hz: number, errors: number,
 *   joints: Record<string, unknown>, settings?: Settings }} Snapshot
 * @typedef {{ state: "stopped" | "starting" | "running" | "stopping" | "crashed",
 *   pid: number | null, exit_code: number | null, log?: string[] }} Process
 * @typedef {Partial<Snapshot> & { process?: Process | null }} Message
 * @typedef {{ fps: number, load_limit: number,
 *   grip_limit: number | null, stall_time: number, reach_line: boolean,
 *   tip_trail: boolean, leader_arm?: boolean, fade_time: number }} Settings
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
  .log:empty { display: none; }
  .explain { color: #999; font-size: 13px; line-height: 1.4; margin-bottom: 6px; }
  h2 { font-size: 15px; margin: 24px 0 10px; }
  label:not([hidden]) { display: block; margin-bottom: 12px; }
  label input { width: 64px; margin: 0 4px 0 8px; background: #1b1b1b; color: #ddd;
                border: 1px solid #333; border-radius: 4px; padding: 3px 6px; }
  .overlays label:not([hidden]) { display: inline-block; margin-right: 8px; }
  .overlays input[type=checkbox] { width: auto; margin: 0 6px 0 0; accent-color: #538cff; }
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
  <h1>Follower</h1>
  <div class=status></div>
  <div class=controls>
    <button data-action=start>Start</button><button data-action=stop>Stop</button><button
      data-action=restart title="Stop, then start again with the latest code">Restart</button>
  </div>
  <pre class=log></pre>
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

function renderStatus() {
	const state = process?.state;
	const live = state === "running" && Date.now() - lastMessage < 1500;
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

function fillOverlays() {
	panel.hidden = !snapshot?.settings || !process;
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

// rerun's viewer, pointed at the service's gRPC port on whatever host this
// page came from, so the same page works on localhost and on the tailnet.
const scheme = location.protocol === "https:" ? "rerun+https" : "rerun+http";
/** @type {string | null} */
let stream = null;
/** @type {any} the package ships no types the page can see */
let viewer = null;

async function startViewer() {
	try {
		const config = /** @type {Config} */ (
			await (await fetch("/config.json")).json()
		);
		stream = `${scheme}://${location.hostname}:${config.grpc_port}/proxy`;
		const { WebViewer } = await import(config.viewer);
		const starting = new WebViewer();
		await starting.start(stream, main, {
			hideWelcomeScreen: true,
			analytics: "off",
			checkForUpdatesOnStartup: false,
			width: "100%",
			height: "100%",
		});
		viewer = starting;
	} catch (error) {
		main.innerHTML = `<p>rerun's viewer didn't load: ${error}</p>`;
	}
}

// rerun doesn't report a dropped stream, but this one drops with it: when the
// service comes back, open the stream again.
const events = new EventSource("/events");
events.onopen = async () => {
	if (!connected && viewer) {
		await viewer.close("all");
		await viewer.open(stream);
	}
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
