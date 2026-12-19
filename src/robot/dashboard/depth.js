// Depth camera: the MaixSense A010's live depth map, drawn on a canvas from
// the frames the service streams at /depth/events (page.py, depth/a010.md).
// Colours run warm to cool from near to far over the sensor's range; hovering
// reads the distance of a pixel. The port and the depth unit are chosen here.

/**
 * @typedef {{ id: number, rows: number, cols: number, pixels: string }} Frame
 * @typedef {{ port: string | null, unit: number, fps: number, frames: number,
 *   error: string | null, max_fps: number, range_mm: number }} Status
 * @typedef {{ status?: Status, frame?: Frame, error?: string }} Message
 * @typedef {{ device: string, description: string, serial: string | null,
 *   likely: boolean }} Port
 */

const RESCAN = 2000; // ms between looks for a camera while there is none
const UNITS = [
	"auto: 5.1·√mm, fine close up",
	...[1, 2, 3, 4, 5, 6, 7, 8, 9].map((n) => `${n} mm per step`),
];

document.head.insertAdjacentHTML(
	"beforeend",
	`<style>
  body { margin: 0; min-height: 100vh; display: flex; flex-direction: column; background: #111;
         color: #ddd; font: 14px system-ui, sans-serif; }
  header { display: flex; flex-wrap: wrap; align-items: center; gap: 12px; padding: 12px 20px;
           border-bottom: 1px solid #222; }
  header a { color: #888; text-decoration: none; }
  h1 { font-size: 18px; margin: 0; }
  select { background: #222; color: inherit; border: 1px solid #555; border-radius: 5px; padding: 5px; }
  button { background: #2a5bd7; color: #fff; border: 0; border-radius: 4px; padding: 6px 12px;
           font: inherit; cursor: pointer; }
  .status { color: #888; margin-left: auto; font-variant-numeric: tabular-nums; }
  .status b { color: #5c5; }
  .status b.off { color: #f55; }
  main { flex: 1; display: flex; flex-direction: column; align-items: center; justify-content: center;
         padding: 16px; position: relative; }
  canvas { image-rendering: pixelated; width: min(90vw, calc(100vh - 160px)); aspect-ratio: 1;
           background: #000; border-radius: 4px; cursor: crosshair; }
  .readout { position: absolute; left: 50%; bottom: 24px; transform: translateX(-50%); padding: 4px 10px;
             background: #000c; border-radius: 4px; font-variant-numeric: tabular-nums; pointer-events: none; }
  .readout:empty { display: none; }
  footer { padding: 10px 20px 16px; color: #999; font-size: 13px; }
  .scale { height: 10px; border-radius: 5px; margin: 6px 0 4px; }
  .ends { display: flex; justify-content: space-between; }
  main p { max-width: 420px; color: #777; line-height: 1.5; text-align: center; }
</style>`,
);
document.body.innerHTML = `
  <header>
    <a href="/">← Tools</a><h1>Depth camera</h1>
    <select id="port" title="Serial port"></select>
    <button id="rescan" type="button">Rescan</button>
    <select id="unit" title="Depth unit">${UNITS.map((u, i) => `<option value="${i}">${u}</option>`).join("")}</select>
    <span class="status" id="status"></span>
  </header>
  <main><canvas id="view" width="100" height="100"></canvas><div class="readout" id="readout"></div></main>
  <footer>
    <div class="scale" id="scale"></div>
    <div class="ends"><span>near</span><span id="far"></span></div>
    Sipeed MaixSense A010: 100×100 time-of-flight pixels, 0.2 to 2.5 m, up to 19 frames a second.
    Black is no return. The module's own screen is off while this page watches.
  </footer>`;

const portSelect = /** @type {HTMLSelectElement} */ (
	document.getElementById("port")
);
const unitSelect = /** @type {HTMLSelectElement} */ (
	document.getElementById("unit")
);
const statusLine = /** @type {HTMLElement} */ (
	document.getElementById("status")
);
const canvas = /** @type {HTMLCanvasElement} */ (
	document.getElementById("view")
);
const context = /** @type {CanvasRenderingContext2D} */ (
	canvas.getContext("2d")
);
const readout = /** @type {HTMLElement} */ (document.getElementById("readout"));
const far = /** @type {HTMLElement} */ (document.getElementById("far"));

/** @type {Status | null} */
let status = null;
/** @type {Frame | null} */
let frame = null;
/** @type {Uint8Array | null} */
let pixels = null;
/** @type {EventSource | null} */
let events = null;
let rangeMm = 2500;

/** Google's turbo colormap, as a polynomial fit; x in 0..1 from blue to red. */
function turbo(x) {
	const r =
		0.13572138 +
		x *
			(4.6153926 +
				x *
					(-42.66032258 +
						x * (132.13108234 + x * (-152.94239396 + x * 59.28637943))));
	const g =
		0.09140261 +
		x *
			(2.19418839 +
				x *
					(4.84296658 +
						x * (-14.18503333 + x * (4.27729857 + x * 2.82956604))));
	const b =
		0.1066733 +
		x *
			(12.64194608 +
				x *
					(-60.58204836 +
						x * (110.36276771 + x * (-89.90310912 + x * 27.34824973))));
	return [r, g, b].map((c) => Math.round(255 * Math.min(1, Math.max(0, c))));
}

/** Millimetres a pixel value stands for under the current unit (a010.md). */
function depthMm(pixel, unit) {
	return unit ? pixel * unit : (pixel / 5.1) ** 2;
}

/** 256 colours for the current unit: near is red, the far end of the range blue, 0 black. */
function palette(unit) {
	const table = new Uint8ClampedArray(256 * 4);
	for (let p = 1; p < 256; p++) {
		const x = 1 - Math.min(1, depthMm(p, unit) / rangeMm);
		table.set([...turbo(x), 255], p * 4);
	}
	table[3] = 255;
	return table;
}
let paletteUnit = -1;
let colours = palette(0);

function drawScale(unit) {
	const stops = [];
	for (let i = 0; i <= 10; i++) {
		const [r, g, b] = turbo(1 - i / 10);
		stops.push(`rgb(${r},${g},${b}) ${i * 10}%`);
	}
	/** @type {HTMLElement} */ (
		document.getElementById("scale")
	).style.background = `linear-gradient(90deg, ${stops.join(",")})`;
	far.textContent = `${(Math.min(rangeMm, depthMm(255, unit)) / 1000).toFixed(1)} m`;
}

function draw() {
	if (!frame || !pixels || !status) return;
	if (paletteUnit !== status.unit) {
		paletteUnit = status.unit;
		colours = palette(status.unit);
		drawScale(status.unit);
	}
	if (canvas.width !== frame.cols || canvas.height !== frame.rows) {
		canvas.width = frame.cols;
		canvas.height = frame.rows;
	}
	const image = context.createImageData(frame.cols, frame.rows);
	for (let i = 0; i < pixels.length; i++) {
		image.data.set(colours.subarray(pixels[i] * 4, pixels[i] * 4 + 4), i * 4);
	}
	context.putImageData(image, 0, 0);
}

function renderStatus() {
	if (!status) {
		statusLine.innerHTML = '<b class="off">no camera</b>';
		return;
	}
	if (status.error) {
		statusLine.innerHTML = `<b class="off">error</b> ${status.error}`;
	} else if (status.fps) {
		statusLine.innerHTML = `<b>live</b> ${status.fps.toFixed(1)} fps · ${status.port}`;
	} else {
		statusLine.innerHTML = `<b class="off">waiting</b> for frames on ${status.port}`;
	}
	if (document.activeElement !== unitSelect)
		unitSelect.value = String(status.unit);
}

/** Open the stream for the selected port, replacing any earlier one. */
function connect() {
	events?.close();
	frame = pixels = null;
	const port = portSelect.value;
	if (!port) {
		status = null;
		renderStatus();
		return;
	}
	events = new EventSource(
		`/depth/events?port=${encodeURIComponent(port)}&unit=${unitSelect.value}`,
	);
	events.onmessage = (/** @type {MessageEvent} */ event) => {
		const message = /** @type {Message} */ (JSON.parse(event.data));
		if (message.error) {
			status = {
				...(status ?? {
					port,
					unit: 0,
					fps: 0,
					frames: 0,
					max_fps: 19,
					range_mm: rangeMm,
				}),
				error: message.error,
			};
		}
		if (message.status) {
			status = message.status;
			rangeMm = status.range_mm;
		}
		if (message.frame) {
			frame = message.frame;
			pixels = Uint8Array.from(atob(frame.pixels), (c) => c.charCodeAt(0));
			draw();
		}
		renderStatus();
	};
	events.onerror = () => {
		status = status
			? { ...status, fps: 0, error: "service unreachable" }
			: null;
		renderStatus();
	};
}

/** List the ports; keep the chosen one if still there, else take the first. */
async function scan() {
	/** @type {Port[]} */
	let ports = [];
	try {
		ports = await (await fetch("/depth/ports")).json();
	} catch {
		ports = [];
	}
	const chosen = portSelect.value;
	portSelect.innerHTML = ports
		.map(
			(p) =>
				`<option value="${p.device}">${p.device} · ${p.description}${p.likely ? "" : " (not FTDI)"}</option>`,
		)
		.join("");
	if (ports.some((p) => p.device === chosen)) {
		portSelect.value = chosen;
	} else {
		connect();
	}
	if (!ports.length) {
		document.querySelector("main p")?.remove();
		canvas.insertAdjacentHTML(
			"afterend",
			"<p>No USB serial device found. Plug the A010 in over USB-C; the page looks again every two seconds.</p>",
		);
		setTimeout(scan, RESCAN);
	} else {
		document.querySelector("main p")?.remove();
	}
}

portSelect.addEventListener("change", connect);
document.getElementById("rescan")?.addEventListener("click", scan);
unitSelect.addEventListener("change", async () => {
	await fetch("/depth/settings", {
		method: "POST",
		body: JSON.stringify({ unit: Number(unitSelect.value) }),
	}).catch(() => null);
});

canvas.addEventListener("mousemove", (event) => {
	if (!frame || !pixels || !status) return;
	const box = canvas.getBoundingClientRect();
	const col = Math.floor(((event.clientX - box.left) / box.width) * frame.cols);
	const row = Math.floor(((event.clientY - box.top) / box.height) * frame.rows);
	const p = pixels[row * frame.cols + col];
	readout.textContent = `${col}, ${row}: ${p ? `${Math.round(depthMm(p, status.unit))} mm` : "no return"}`;
});
canvas.addEventListener("mouseleave", () => {
	readout.textContent = "";
});

drawScale(0);
renderStatus();
scan();
