// The disturbance estimate beside what the hardware model says it is made of.
import { digits } from "./motor-ticker.js";

const el = (id) => document.getElementById(id);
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

const milliampsPerNm = (point) => 1000 / (point?.nmA || 1);
const factor = (point, amps) => (amps ? milliampsPerNm(point) : 1);

// Convert before aggregating. Runs in one view can have different N·m/A.
export function residualValue(point, amps) {
	if (point?.unexplained == null) return null;
	return point.unexplained * (amps ? milliampsPerNm(point) : 1000);
}

// Part RMS in N·m or mA, residual statistics in mN·m or mA.
export function summary(rows, amps = false) {
	const used = rows.filter((p) => p?.unexplained != null);
	const rms = {};
	for (const [key] of PARTS) {
		let squares = 0,
			count = 0;
		for (const p of used) {
			if (p[key] == null) continue;
			squares += (p[key] * factor(p, amps)) ** 2;
			count++;
		}
		if (count) rms[key] = Math.sqrt(squares / count);
	}
	if (!used.length) return { rms, residual: null };
	const values = used.map((p) => residualValue(p, amps));
	const mean = values.reduce((sum, v) => sum + v, 0) / values.length;
	const sigma = Math.sqrt(
		values.reduce((sum, v) => sum + (v - mean) ** 2, 0) / values.length,
	);
	return {
		rms,
		residual: { rms: rms.unexplained * (amps ? 1 : 1000), mean, sigma },
	};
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
	function labelUnit() {
		el("residual-unit").textContent = amps() ? "mA" : "mN·m";
	}
	labelUnit();
	units.onchange = () => {
		labelUnit();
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
	const text = (value) => digits(value, amps() ? 0 : 3);
	const decades = () =>
		log() ? DECADES.map((n) => n + (amps() ? AMP_DECADES : 0)) : undefined;
	const plotted = (value) =>
		value != null && log() ? decade(value, decades()[0]) : value;
	// One value per point, null where hidden or unknown.
	const linear = (points, key) =>
		points.map((p) =>
			off.has(key) || p?.[key] == null ? null : p[key] * factor(p, amps()),
		);
	return {
		linear,
		unit: () => units.value,
		decades,
		plotted,
		floor: (value) => (amps() ? value * 1000 : value),
		summarize(rows) {
			const { rms, residual } = summary(rows, amps());
			for (const [key, button] of buttons) {
				button.hidden = rms[key] == null && key !== "torque";
				button.lastChild.textContent =
					rms[key] == null ? "" : `RMS ${text(rms[key])}`;
			}
			el("residual-view").textContent = residual
				? `In view · RMS ${digits(residual.rms, 1)} · Mean ${digits(residual.mean, 1)} · SD ${digits(residual.sigma, 1)}`
				: "No residual in view";
		},
		// value(key) is the number to show for a part, in N·m.
		show(point, value) {
			return PARTS.flatMap(([key, , stroke, name]) => {
				const now = off.has(key) ? null : value(key);
				if (now == null) return [];
				const shown = now * factor(point, amps());
				return { key, stroke, name, value: shown, text: text(shown) };
			});
		},
	};
}
