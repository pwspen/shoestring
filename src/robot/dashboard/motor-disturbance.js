// The disturbance estimate beside what the hardware model says it is made of.
import { digits } from "./motor-ticker.js";

const el = (id) => document.getElementById(id);
export const SNR_MS = 2000; // long enough for a cycle at 0.5 Hz
const CEILING = 60; // dB, for a residual of nothing
const DECADES = [-2, -1, 0, 1, 2]; // of N·m
const AMP_DECADES = 3; // from A to mA, at about 1 N·m per amp

export const PARTS = [
	["torque", "Estimate", "#167460", "Est"],
	["gravity", "Gravity", "#376ac6", "Grav"],
	["link", "Upper link", "#bb5717", "Link"],
	["friction", "Friction", "#a43580", "Fric"],
	["motor", "Motor mismatch", "#7c6a12", "Motor"],
	["unexplained", "Unexplained", "#64788d", "Unexp"],
];

// Output N·m, from the same scale as the firmware's own estimate.
export function split(point, scale) {
	if (!point.parts) return;
	let left = point.disturbance_mrad_s2;
	for (const [key, value] of Object.entries(point.parts)) {
		point[key] = value * scale;
		left -= value;
	}
	point.unexplained = left * scale;
}

const known = (p) => p?.parts && p.torque != null;
const decibels = (signal, left) =>
	Math.min(CEILING, 10 * Math.log10(signal / left));
export const explained = (snr) => 1 - 10 ** (-snr / 10);

// RMS of each part, and the estimate's power over what the model leaves.
export function summary(rows) {
	const used = rows.filter(known);
	const rms = {};
	for (const [key] of PARTS) {
		const values = used.map((p) => p[key]).filter((v) => v != null);
		if (values.length)
			rms[key] = Math.sqrt(
				values.reduce((sum, v) => sum + v * v, 0) / values.length,
			);
	}
	return {
		rms,
		snr: rms.torque ? decibels(rms.torque ** 2, rms.unexplained ** 2) : null,
	};
}

// Model SNR over a trailing window. None while too little has been seen, or
// while the disturbance is too small to judge the model by.
export function snrSeries(rows, floor) {
	let first = 0,
		signal = 0,
		left = 0;
	return rows.map((p, i) => {
		const prev = rows[i - 1];
		if (!known(p)) return null;
		if (!known(prev) || prev.run !== p.run) {
			first = i;
			signal = left = 0;
		}
		signal += p.torque ** 2;
		left += p.unexplained ** 2;
		while ((p.tick - rows[first].tick) >>> 0 > SNR_MS * 20) {
			signal -= rows[first].torque ** 2;
			left -= rows[first++].unexplained ** 2;
		}
		const count = i - first + 1;
		if ((p.tick - rows[first].tick) >>> 0 < SNR_MS * 10) return null;
		if (signal < count * floor ** 2) return null;
		return decibels(signal, Math.max(left, 0));
	});
}

function stored() {
	try {
		return JSON.parse(localStorage.getItem("disturbance")) ?? {};
	} catch {
		return {};
	}
}

const SUPERSCRIPT = "⁰¹²³⁴⁵⁶⁷⁸⁹";
export function power(exponent) {
	const raised = String(Math.abs(exponent)).replace(
		/\d/g,
		(d) => SUPERSCRIPT[d],
	);
	return `10${exponent < 0 ? "⁻" : ""}${raised}`;
}

// Size as a power of ten. Zero and anything smaller rest on the bottom line.
export function decade(value, lowest) {
	return Math.max(lowest, Math.log10(Math.abs(value)));
}

// Which lines show, their unit and scale, and the numbers beside each name.
export function disturbancePanel(changed, rescale) {
	const saved = stored();
	const off = new Set(saved.hidden ?? []);
	const units = el("part-unit");
	const logarithm = el("part-log");
	units.value = saved.unit ?? "N·m";
	logarithm.setAttribute("aria-pressed", String(!!saved.log));
	const log = () => logarithm.getAttribute("aria-pressed") === "true";
	const amps = () => units.value === "mA";
	const buttons = new Map();
	function save() {
		localStorage.setItem(
			"disturbance",
			JSON.stringify({ hidden: [...off], unit: units.value, log: log() }),
		);
		changed();
	}
	units.onchange = () => {
		rescale();
		save();
	};
	logarithm.onclick = () => {
		logarithm.setAttribute("aria-pressed", String(!log()));
		rescale();
		save();
	};
	for (const [key, name, color] of PARTS) {
		const button = document.createElement("button");
		button.type = "button";
		button.style.setProperty("--part", color);
		button.append(document.createElement("b"), document.createElement("small"));
		button.firstChild.textContent = name;
		button.setAttribute("aria-pressed", String(!off.has(key)));
		button.onclick = () => {
			if (!off.delete(key)) off.add(key);
			button.setAttribute("aria-pressed", String(!off.has(key)));
			save();
		};
		el("parts").append(button);
		buttons.set(key, button);
	}
	const factor = (point) => (amps() ? 1000 / (point?.nmA || 1) : 1);
	const text = (value) => digits(value, amps() ? 0 : 3);
	const decades = () =>
		log() ? DECADES.map((n) => n + (amps() ? AMP_DECADES : 0)) : undefined;
	const plotted = (value) =>
		value != null && log() ? decade(value, decades()[0]) : value;
	// One value per point, null where hidden or unknown.
	const linear = (points, key) =>
		points.map((p) =>
			off.has(key) || p?.[key] == null ? null : p[key] * factor(p),
		);
	return {
		linear,
		unit: () => units.value,
		decades,
		plotted,
		floor: (value) => (amps() ? value * 1000 : value),
		// value(key) is the number to show for a part, in N·m.
		show(rows, value) {
			const { rms, snr } = summary(rows);
			const at = rows.find((p) => p?.nmA);
			for (const [key, button] of buttons) {
				button.hidden = rms[key] == null && key !== "torque";
				button.lastChild.textContent =
					rms[key] == null ? "" : `RMS ${text(rms[key] * factor(at))}`;
			}
			el("snr-view").textContent =
				snr == null
					? ""
					: `SNR in view ${snr.toFixed(1)} dB · ${share(snr)} explained`;
			return PARTS.flatMap(([key, , stroke, name]) => {
				const now = off.has(key) ? null : value(key);
				if (now == null) return [];
				const shown = now * factor(at);
				return { key, stroke, name, value: shown, text: text(shown) };
			});
		},
	};
}

export function share(snr) {
	return `${Math.round(100 * Math.max(0, explained(snr)))}%`;
}
