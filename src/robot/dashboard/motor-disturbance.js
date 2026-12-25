// The disturbance estimate beside what the hardware model says it is made of.
import { digits } from "./motor-ticker.js";

const el = (id) => document.getElementById(id);
const DECADES = [1, 2, 3, 4, 5]; // mN·m or mA

export const PARTS = [
	["torque", "Estimate", "#167460", "Est"],
	["gravity", "Gravity", "#376ac6", "Grav"],
	["link", "Upper link", "#bb5717", "Link"],
	["friction", "Friction", "#a43580", "Fric"],
	["bias", "Constant bias", "#7c6a12", "Bias"],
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

const factor = (point, amps) => 1000 / (amps ? point?.nmA || 1 : 1);

// Convert before aggregating. Runs in one view can have different N·m/A.
export function partValue(point, key, amps) {
	return point?.[key] == null ? null : point[key] * factor(point, amps);
}

// All three plots share the same display units, mN·m or mA.
export function summary(rows, amps = false) {
	const used = rows.filter((p) => p?.unexplained != null);
	const rms = {};
	for (const [key] of PARTS) {
		let squares = 0,
			count = 0;
		for (const p of used) {
			const value = partValue(p, key, amps);
			if (value == null) continue;
			squares += value ** 2;
			count++;
		}
		if (count) rms[key] = Math.sqrt(squares / count);
	}
	if (!used.length) return { rms, residual: null };
	const values = used.map((p) => partValue(p, "unexplained", amps));
	const mean = values.reduce((sum, v) => sum + v, 0) / values.length;
	const sigma = Math.sqrt(
		values.reduce((sum, v) => sum + (v - mean) ** 2, 0) / values.length,
	);
	return {
		rms,
		residual: { rms: rms.unexplained, mean, sigma },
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
	units.value = saved.unit === "mA" ? "mA" : "mN·m";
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
		for (const label of document.querySelectorAll(".disturbance-unit"))
			label.textContent = units.value;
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
	const text = (value) => digits(value, 1);
	const decades = () => (log() ? DECADES : undefined);
	const plotted = (value) =>
		value != null && log() ? decade(value, decades()[0]) : value;
	// One value per point, null where hidden or unknown.
	const linear = (points, key) =>
		points.map((p) => (off.has(key) ? null : partValue(p, key, amps())));
	return {
		linear,
		unit: () => units.value,
		decades,
		plotted,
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
