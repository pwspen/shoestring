// The server previews the same integer samples that will be checked and played.
const el = (id) => document.getElementById(id);
const text = el("formula-text"),
	unit = el("formula-unit"),
	seconds = el("formula-seconds"),
	loop = el("formula-loop");
const looping = () => loop.getAttribute("aria-pressed") === "true";
const preset = el("formula-preset");
const plot = el("formula-preview"),
	status = el("formula-status");
const REST = { rpm: "Speed", "°": "Angle from start" };

const examples = {
	constant: (a) => `${a}`,
	sine: (a) => `${a}*sin(2*pi*0.5*t)`,
	steps: (a) => `${a}*(t%2-t%1)`,
	pair: (a) => `where(t<T/4,0,where(t<T/2,${a},where(t<3*T/4,-${a},0)))`,
	sum: (a) => `${a / 2}*(sin(2*pi*t)+sin(2*pi*2.5*t))`,
};
const amplitude = { A: 0.05, N·m: 0.05, rpm: 8, "°": 5 };

function draw(result, duration) {
	const { points, limited_ms, resolution } = result;
	const extent = Math.max(
		resolution,
		...points.flatMap(([, a, b]) => [Math.abs(a), Math.abs(b)]),
	);
	const line = (index) =>
		[...points, [duration, ...points.at(-1).slice(1)]]
			.map(
				(p) =>
					`${52 + (280 * p[0]) / duration},${62 - (48 * p[index]) / extent}`,
			)
			.join(" ");
	const bound = Number(extent.toPrecision(4));
	el("formula-high").textContent = bound;
	el("formula-low").textContent = -bound;
	el("formula-end").textContent = `${duration / 1000} s`;
	el("formula-request").setAttribute("points", line(1));
	el("formula-ramp").setAttribute("points", limited_ms ? line(2) : "");
	plot.removeAttribute("hidden");
	status.textContent = limited_ms
		? `Orange · rate limited for ${limited_ms} ms`
		: "";
}

// save(name, draft) stores an edit.
export function formulaEditor(schema, { changed, save }) {
	const max = schema.firmware.trajectory.samples;
	seconds.max = max / 1000;
	let rendered, name, key, timer, identity, request, checked;
	function edit() {
		const value = {
			text: text.value,
			unit: unit.value,
			seconds: seconds.valueAsNumber,
			loop: looping(),
		};
		if (seconds.validity.valid) save(name, value);
		checked = null;
		changed();
	}
	el("formula").oninput = (e) => {
		e.stopPropagation();
		if (e.target !== preset) edit();
	};
	loop.onclick = () => {
		loop.setAttribute("aria-pressed", String(!looping()));
		edit();
	};
	function write(value) {
		text.value = value;
		edit();
	}
	preset.onchange = () => {
		const choice = preset.value;
		preset.value = "";
		if (choice) write(examples[choice](amplitude[unit.value]));
	};
	el("formula-help").onclick = () => {
		const guide = el("formula-guide");
		guide.hidden = !guide.hidden;
		el("formula-help").setAttribute("aria-expanded", String(!guide.hidden));
	};
	async function preview(body, expected) {
		try {
			const res = await fetch("/motor/formula", {
				method: "POST",
				headers: { "Content-Type": "application/json" },
				body: JSON.stringify(body),
			});
			const result = await res.json();
			if (key !== expected || body !== request) return;
			if (!res.ok) throw Error(result.error);
			draw(result, body.settings.duration);
			identity = result.identity;
		} catch (error) {
			if (key !== expected || body !== request) return;
			plot.setAttribute("hidden", "");
			status.dataset.error = "true";
			status.textContent = error.message;
		}
		changed();
	}
	function show(profiles) {
		const { units } = profiles.spec;
		const current = profiles.formula;
		name = profiles.data.mode;
		checked = null;
		unit.replaceChildren(...units.map((u) => new Option(u, u)));
		unit.value = current.unit;
		unit.disabled = units.length === 1;
		seconds.value = current.seconds;
		loop.setAttribute("aria-pressed", String(current.loop));
		text.value = current.text;
	}
	function update(profiles) {
		const command = profiles.command();
		if (profiles.data.mode !== name) show(profiles);
		// Leave controls and selection alone during telemetry refreshes.
		const renderKey = JSON.stringify([
			name,
			profiles.formula,
			command,
			schema.hardware.version,
			seconds.validity.valid,
		]);
		if (renderKey === rendered) return;
		rendered = renderKey;
		clearTimeout(timer);
		identity = checked = null;
		el("formula-label").textContent = REST[unit.value] ?? "Torque";
		el("formula-gain").textContent =
			unit.value === "N·m"
				? `${schema.hardware.values.nm_a} N·m/A · ${schema.hardware.measured.includes("nm_a") ? "measured" : "assumed"}`
				: "";
		const invalid = !seconds.validity.valid;
		const duration = Math.round(seconds.valueAsNumber * 1000);
		const { peak, speed, travel, ramp } = command;
		request = {
			mode: name,
			unit: unit.value,
			expression: text.value,
			loop: looping(),
			settings: { duration, peak, speed, travel, ramp },
			nm_a: schema.hardware.values.nm_a,
		};
		key = renderKey;
		status.dataset.error = String(invalid);
		status.textContent = invalid
			? `Enter up to ${max / 1000} s in 0.001 s steps.`
			: "";
		if (!invalid) timer = setTimeout(() => preview(request, renderKey), 180);
	}
	return {
		update,
		write,
		get identity() {
			return identity;
		},
		get request() {
			return request;
		},
		reload() {
			name = rendered = null;
		},
		mark(id) {
			checked = id;
		},
		issue(last) {
			if (!identity) return status.textContent || "Reading the formula…";
			return last?.checked && checked === identity ? "" : "Run Check first.";
		},
		apply(settings) {
			return {
				...settings,
				// No time limit repeats the formula until Stop.
				duration: request.loop ? 0 : request.settings.duration,
			};
		},
	};
}
