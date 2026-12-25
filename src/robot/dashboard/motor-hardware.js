// What is mounted on the motor. Every model on the page uses these values.
const el = (id) => document.getElementById(id);
const fmt = (x) => Number(x.toPrecision(3)).toString();
const NEW = "";
// What an empty fitted term falls back to.
const FALLBACK = {
	inertia: "From dimensions",
	gravity_nm: "From dimensions",
	drag_nm: "Motor drag",
	bias_nm: "Torque bias",
};

export function fitSummary(result, fields) {
	if (!result) return "";
	const parts = [result.reason ? "Model kept" : "Model updated"];
	if (result.before != null)
		parts.push(
			`Unseen error ${result.before.toFixed(2)} → ${result.after.toFixed(2)} mA RMS`,
		);
	if (result.reason) parts.push(result.reason);
	if (result.terms?.inertia != null)
		parts.push(
			`b0 ${fmt(result.previous_gain)} → ${fmt(result.hardware.gain)} rad/s²/A`,
		);
	for (const [key, value] of Object.entries(result.terms ?? {})) {
		const [label, unit] = fields[key];
		parts.push(`${label} ${fmt(result.from[key])} → ${fmt(value)} ${unit}`);
	}
	if (result.down != null) parts.push("Down located for this encoder session");
	return parts.join(" · ");
}

export function describe({ kind, values: v, gain }) {
	const parts = {
		motor: () => ["Rotor only"],
		rod: () => [
			`${v.rod_length_mm} mm`,
			`${v.rod_mass_g} g`,
			...(v.tip_g ? [`${v.tip_g} g tip`] : []),
		],
		pendulum: () => [
			`${v.lower_mm} / ${v.upper_mm} mm`,
			`${v.joint_g} g hinge`,
			...(v.tip_g ? [`${v.tip_g} g tip`] : []),
		],
	}[kind]();
	return [...parts, `${fmt(gain)} rad/s²/A`].join(" · ");
}

// Edits need the USB session closed and reload the page, since every mode,
// limit and model on it was built from the installed hardware.
export function hardwarePanel(schema, changed) {
	const hardware = schema.hardware;
	const select = el("hardware-select");
	const button = el("edit-hardware");
	const editor = el("hardware-editor");
	const inputs = el("hardware-inputs");
	const name = el("hardware-name");
	const kind = el("hardware-kind");
	const status = el("hardware-status");
	let controls = {},
		estimates = {},
		creating = false,
		dirty = false,
		saving = false;
	for (const { id, name } of hardware.choices) select.add(new Option(name, id));
	select.add(new Option("Add hardware…", NEW));
	select.value = hardware.id;
	for (const [key, { label }] of Object.entries(hardware.kinds))
		kind.add(new Option(label, key));
	el("hardware-summary").textContent = describe(hardware);

	function build(key, values, measured, fitted = {}) {
		controls = {};
		estimates = {};
		inputs.replaceChildren();
		for (const [title, fields] of Object.entries(hardware.kinds[key].fields)) {
			const heading = document.createElement("h4");
			heading.textContent = title;
			inputs.append(heading);
			for (const [field, [label, unit]] of Object.entries(fields)) {
				const row = document.createElement("div");
				row.className = "entry";
				const caption = document.createElement("label");
				caption.textContent = `${label} · ${unit}`;
				const input = Object.assign(document.createElement("input"), {
					id: `hardware-${field}`,
					type: "number",
					step: "any",
					required: true,
					value: values[field],
				});
				caption.htmlFor = input.id;
				const source = document.createElement("select");
				source.setAttribute("aria-label", `${label} source`);
				source.add(new Option("Assumed", "assumed"));
				source.add(new Option("Measured", "measured"));
				source.value = measured.includes(field) ? "measured" : "assumed";
				row.append(caption, input, source);
				controls[field] = { input, source };
				inputs.append(row);
			}
		}
		const heading = document.createElement("h4");
		heading.textContent = "Fitted terms · blank to reset";
		inputs.append(heading);
		for (const [field, [label, unit]] of Object.entries(
			hardware.fitted_fields,
		)) {
			const row = document.createElement("div");
			row.className = "entry";
			const caption = document.createElement("label");
			caption.textContent = `${label} · ${unit}`;
			const input = Object.assign(document.createElement("input"), {
				id: `fitted-${field}`,
				type: "number",
				step: "any",
				min: field === "bias_nm" ? "" : 0,
				value: fitted[field] ?? "",
				placeholder: FALLBACK[field] ?? "None",
			});
			caption.htmlFor = input.id;
			row.append(caption, input);
			estimates[field] = input;
			inputs.append(row);
		}
	}
	function open(add) {
		creating = add;
		dirty = add;
		kind.value = add ? "rod" : hardware.kind;
		kind.closest(".entry").hidden = !add;
		name.value = add ? "" : hardware.name;
		el("delete-hardware").hidden = add || hardware.choices.length < 2;
		build(
			kind.value,
			add ? hardware.kinds.rod.values : hardware.values,
			hardware.measured,
			add ? {} : hardware.fitted,
		);
		status.textContent = "";
		show(true);
		if (add) name.focus();
	}
	function show(visible) {
		editor.hidden = !visible;
		button.setAttribute("aria-expanded", String(visible));
		button.textContent = visible ? "Close" : "Edit";
		changed();
	}
	function close() {
		creating = dirty = false;
		select.value = hardware.id;
		show(false);
	}
	async function send(body) {
		saving = true;
		status.textContent = "Saving…";
		changed();
		try {
			const res = await fetch("/motor/hardware", {
				method: "POST",
				headers: { "Content-Type": "application/json" },
				body: JSON.stringify({ version: hardware.version, ...body }),
			});
			const data = await res.json();
			if (!res.ok) throw Error(data.error);
			location.reload();
		} catch (err) {
			saving = false;
			status.textContent = err.message;
			if (editor.hidden) select.value = hardware.id;
			changed();
		}
	}
	select.onchange = () => {
		if (select.value === NEW) open(true);
		else if (select.value !== hardware.id)
			send({ action: "install", id: select.value });
	};
	kind.onchange = () => {
		const { values } = hardware.kinds[kind.value];
		build(kind.value, values, hardware.measured);
	};
	editor.oninput = () => {
		dirty = true;
		status.textContent = "";
		changed();
	};
	button.onclick = () => (editor.hidden ? open(false) : close());
	el("cancel-hardware").onclick = close;
	el("save-hardware").onclick = () => {
		if (!name.reportValidity()) return;
		const values = {},
			measured = [];
		for (const [key, { input, source }] of Object.entries(controls)) {
			if (!input.reportValidity()) return;
			values[key] = input.valueAsNumber;
			if (source.value === "measured") measured.push(key);
		}
		const fitted = {};
		for (const [key, input] of Object.entries(estimates)) {
			if (!input.reportValidity()) return;
			if (input.value !== "") fitted[key] = input.valueAsNumber;
		}
		send({
			action: "save",
			id: creating ? undefined : hardware.id,
			name: name.value,
			kind: kind.value,
			values,
			measured,
			fitted,
		});
	};
	el("delete-hardware").onclick = () => {
		if (confirm(`Delete ${hardware.name}? Recorded runs keep their copy.`))
			send({ action: "delete", id: hardware.id });
	};
	return {
		refresh(snapshot, result) {
			el("fit-result").textContent = fitSummary(result, hardware.fitted_fields);
			if (!snapshot) return;
			Object.assign(hardware, { fitted: {} }, snapshot);
			el("hardware-summary").textContent = describe(hardware);
			if (!editor.hidden) open(false);
		},
		get dirty() {
			return dirty || saving;
		},
		lock(connected) {
			const blocked = connected || saving;
			select.disabled = blocked || dirty;
			inputs.disabled = name.disabled = kind.disabled = blocked;
			el("save-hardware").disabled = blocked || !dirty;
			el("delete-hardware").disabled = blocked;
			select.title = connected ? "Disconnect USB to change hardware" : "";
			if (connected && !editor.hidden)
				status.textContent = "Disconnect USB to change hardware.";
		},
	};
}
