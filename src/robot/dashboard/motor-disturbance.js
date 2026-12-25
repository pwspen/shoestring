// The disturbance estimate beside what the hardware model says it is made of.
const el = (id) => document.getElementById(id);

export const PARTS = [
	["torque", "Estimate", "#167460"],
	["gravity", "Gravity", "#376ac6"],
	["link", "Upper link", "#bb5717"],
	["friction", "Friction", "#a43580"],
	["motor", "Motor mismatch", "#7c6a12"],
	["unexplained", "Unexplained", "#64788d"],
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

// RMS of each part, and how much of the estimate's variation the model covers.
export function summary(rows) {
	const used = rows.filter((p) => p?.parts && p.torque != null);
	const rms = {};
	for (const [key] of PARTS) {
		const values = used.map((p) => p[key]).filter((v) => v != null);
		if (values.length)
			rms[key] = Math.sqrt(
				values.reduce((sum, v) => sum + v * v, 0) / values.length,
			);
	}
	const spread = (key) => {
		const mean = used.reduce((sum, p) => sum + p[key], 0) / used.length;
		return used.reduce((sum, p) => sum + (p[key] - mean) ** 2, 0);
	};
	const total = used.length > 1 ? spread("torque") : 0;
	return { rms, explained: total ? 1 - spread("unexplained") / total : null };
}

function stored() {
	try {
		return JSON.parse(localStorage.getItem("disturbance")) ?? {};
	} catch {
		return {};
	}
}

// Which lines show, their unit and the numbers beside each name.
export function disturbancePanel(changed) {
	const { hidden = [], unit = "N·m" } = stored();
	const off = new Set(hidden);
	const units = el("part-unit");
	units.value = unit;
	const buttons = new Map();
	function save() {
		localStorage.setItem(
			"disturbance",
			JSON.stringify({ hidden: [...off], unit: units.value }),
		);
		changed();
	}
	units.onchange = save;
	for (const [key, name, color] of PARTS) {
		const button = document.createElement("button");
		button.type = "button";
		button.style.setProperty("--part", color);
		button.append(
			document.createElement("b"),
			document.createElement("span"),
			document.createElement("small"),
		);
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
	const amps = () => units.value === "mA";
	const factor = (point) => (amps() ? 1000 / (point?.nmA || 1) : 1);
	const text = (value) =>
		value == null
			? "—"
			: value.toFixed(amps() ? 0 : 3).replace(/^-(0\.?0*)$/, "$1");
	return {
		// One value per point for the plot, null where hidden or unknown.
		line: (points, key) =>
			points.map((p) =>
				off.has(key) || p?.[key] == null ? null : p[key] * factor(p),
			),
		floor: (value) => (amps() ? value * 1000 : value),
		digits: () => (amps() ? 0 : 2),
		show(rows, point) {
			const { rms, explained } = summary(rows);
			const at = rows.find((p) => p?.nmA);
			for (const [key, button] of buttons) {
				button.hidden = rms[key] == null && key !== "torque";
				button.children[1].textContent = text(
					point?.[key] == null ? null : point[key] * factor(point),
				);
				button.lastChild.textContent =
					rms[key] == null ? "" : `RMS ${text(rms[key] * factor(at))}`;
			}
			el("explained").textContent =
				explained == null
					? ""
					: `Model explains ${Math.round(100 * Math.max(0, explained))}% in view`;
		},
	};
}
