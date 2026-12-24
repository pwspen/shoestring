// Build the motor form from the server's schema. Fields and modes are
// declared once in motor_fields.py. Each row shows the setting's key, the
// same name as in the TOML files, protocol.toml and every error.

const make = (tag, props = {}, ...children) => {
	const node = Object.assign(document.createElement(tag), props);
	node.append(...children);
	return node;
};

export function fieldLabel(name, def) {
	const text = def.unit ? `${def.label} · ${def.unit}` : def.label;
	return [text, make("code", { className: "key", textContent: name })];
}

// One labelled control. Sliders follow the declared kind: a percent of the
// hardware ceiling, a share of the bus voltage, or a live signed target.
function row(name, def) {
	const host = make("div", { className: "control" });
	host.dataset.field = name;
	const label = make("label", { htmlFor: name }, ...fieldLabel(name, def));
	host.append(label);
	if (def.slider === "live") {
		const rail = make("div", { className: "rail signed" });
		rail.append(make("input", { type: "range", id: name }));
		host.append(rail, make("output", { id: `${name}-now`, textContent: "0" }));
		return host;
	}
	if (def.slider === "percent" || def.slider === "bus") {
		const rail = make("div", { className: "rail" });
		rail.append(
			make("input", {
				type: "range",
				id: `${name}-pct`,
				min: 0,
				max: 100,
				step: "any",
				disabled: def.slider === "bus",
			}),
		);
		rail.firstChild.setAttribute("aria-label", `${def.label} in percent`);
		host.append(rail);
	}
	const input = make("input", { type: "number", id: name, step: def.step });
	if (def.min != null) input.min = def.min;
	if (def.max != null) input.max = def.max;
	if (def.blank) {
		input.placeholder = def.blank;
		input.autocomplete = "off";
	} else input.required = true;
	host.append(input);
	return host;
}

export function renderForm(schema) {
	for (const [section, names] of Object.entries(schema.layout)) {
		const host = document.getElementById(`fields-${section}`);
		if (!host) continue;
		host.replaceChildren(
			...names.map((name) => row(name, schema.fields[name])),
		);
	}
	const buttons = Object.entries(schema.modes).map(([name, mode]) => {
		const button = make("button", { textContent: mode.label });
		button.dataset.mode = name;
		button.setAttribute("aria-pressed", "false");
		return button;
	});
	const host = document.getElementById("mode-buttons");
	host.replaceChildren();
	for (let i = 0; i < buttons.length; i += 3) {
		const group = make("div", { className: "modes" });
		group.append(...buttons.slice(i, i + 3));
		host.append(group);
	}
	return buttons;
}

// Names of the fields that have a row in the main form.
export function formFields(schema) {
	return Object.entries(schema.layout)
		.filter(([section]) => !section.startsWith("learn"))
		.flatMap(([, names]) => names);
}
