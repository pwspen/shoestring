// No requests or clocks here. Only the existing held-run loop can send an input.
export function experiment(schema, changed) {
	const el = (id) => document.getElementById(id);
	const cfg = schema.playground,
		tune = schema.observers;
	const choice = el("lab-select"),
		controls = el("lab-controls"),
		pad = el("lab-pad"),
		strength = el("lab-ma");
	const labels = [
		`ESO ${schema.defaults.shared.observer} Hz`,
		`ESO ${tune.alternate_hz} Hz`,
		"Steady KF",
		"Dynamic KF",
		"Adaptive KF",
	];
	const colors = [
		"#285889",
		"#ac5000",
		"#08765f",
		"#8b47ae",
		"#ae265c",
		"#152232",
	];
	const samples = [];
	let push = { id: 0, kind: 0, strength: 0 },
		pointer = null,
		position = true;
	function selected() {
		return choice.value === "" ? undefined : Number(choice.value);
	}
	function reset() {
		push = { id: 0, kind: 0, strength: 0 };
		pointer = null;
		samples.length = 0;
		el("lab-stats").textContent = "Waiting for a physical run";
		draw();
	}
	function stimulus(kind, ma) {
		push = { id: push.id + 1, kind, strength: ma };
	}
	const toggles = labels.map((name, index) => {
		choice.add(new Option(name, String(index)));
		const label = document.createElement("label"),
			box = document.createElement("input");
		box.type = "checkbox";
		box.checked = true;
		box.onchange = draw;
		box.style.accentColor = label.style.color = colors[index];
		label.append(box, name);
		el("lab-lines").append(label);
		return box;
	});
	function drag(e) {
		if (controls.disabled || pointer !== e.pointerId) return;
		const rect = pad.getBoundingClientRect();
		push.strength = Math.round(
			Number(strength.value) *
				Math.max(
					-1,
					Math.min(1, (2 * (e.clientX - rect.left)) / rect.width - 1),
				),
		);
		pad.textContent = `${push.strength} mA · release to clear`;
	}
	function clear() {
		pointer = null;
		stimulus(0, 0);
		pad.textContent = "← Hold or drag to push →";
	}
	pad.onpointerdown = (e) => {
		if (controls.disabled || e.button !== 0 || pointer !== null) return;
		e.preventDefault();
		pad.setPointerCapture(e.pointerId);
		pointer = e.pointerId;
		stimulus(2, 0);
		drag(e);
	};
	pad.onpointermove = (e) => {
		if (pointer !== e.pointerId) return;
		if (e.buttons & 1) drag(e);
		else clear();
	};
	pad.onpointerup =
		pad.onpointercancel =
		pad.onlostpointercapture =
			(e) => {
				if (pointer === e.pointerId) clear();
			};
	for (const btn of controls.querySelectorAll("button")) {
		btn.onpointerdown = (e) => {
			if (controls.disabled || e.button !== 0) return;
			e.preventDefault();
			const kind = Number(btn.dataset.stim);
			if (kind === 0) clear();
			else if (pointer === null)
				stimulus(kind, Number(btn.dataset.sign ?? 1) * Number(strength.value));
		};
	}
	strength.max = cfg.max_ma;
	strength.value = cfg.amplitude_ma;
	strength.oninput = () => {
		el("lab-level").textContent = `${strength.value} mA`;
	};
	strength.oninput();
	choice.onchange = () => {
		const on = selected() !== undefined;
		el("playground").hidden = !on;
		el("target").closest(".control").hidden = on;
		reset();
		changed();
	};
	el("lab-axis").onchange = draw;
	el("lab-instructions").textContent =
		`Hold Run or Space throughout. Use a second finger on touchscreens. Tap for ${cfg.pulse_ms} ms. Sweep ${cfg.sweep_start_hz}–${cfg.sweep_end_hz} Hz, seeded random and ± pair use a ${cfg.pattern_ms} ms pattern. Clear removes the stimulus. Release Run to stop.`;
	function settings(values) {
		if (selected() === undefined) return values;
		return {
			...values,
			goal: 0,
			peak: Math.min(values.peak, cfg.peak_ma),
			sustained: Math.min(values.sustained, cfg.sustained_ma),
			speed: Math.min(values.speed, cfg.speed_mrpm),
			travel:
				values.mode === 1
					? cfg.travel_mdeg
					: Math.min(values.travel, cfg.travel_mdeg),
			duration: Math.min(values.duration || cfg.duration_ms, cfg.duration_ms),
		};
	}
	function draw() {
		const canvas = el("lab-plot"),
			ctx = canvas.getContext("2d"),
			w = canvas.clientWidth,
			h = canvas.clientHeight;
		if (!w) return;
		canvas.width = w * devicePixelRatio;
		canvas.height = h * devicePixelRatio;
		ctx.scale(devicePixelRatio, devicePixelRatio);
		const speed = el("lab-axis").selectedIndex === 1;
		let max = speed ? 0.1 : cfg.amplitude_ma;
		const rows = samples.map((s) => {
			const row = speed
				? [...s.lab.speeds, s.speed]
				: [...s.lab.estimates, s.lab.masked];
			for (const [i, value] of row.entries())
				if (i === 5 || toggles[i].checked)
					max = Math.max(max, Math.abs(value) / 1000);
			return row;
		});
		ctx.fillStyle = "#546f80";
		ctx.font = "11px system-ui";
		ctx.fillText(
			`±${Number(max.toPrecision(3))} ${speed ? "rpm · black = measured speed" : "mA · black = masked increment"}`,
			4,
			14,
		);
		ctx.fillStyle = "#c8dbdc";
		ctx.fillRect(0, h / 2 + 6, w, 1);
		const end = samples.at(-1)?.lab.ms ?? 0;
		const span = cfg.pattern_ms * 2;
		for (const [i, color] of colors.entries()) {
			if (i !== 5 && !toggles[i].checked) continue;
			ctx.strokeStyle = color;
			ctx.lineWidth = i === selected() ? 2.6 : 1.3;
			ctx.setLineDash(i === 5 ? [4, 3] : []);
			ctx.beginPath();
			rows.forEach((row, j) => {
				const x = w * (1 - (end - samples[j].lab.ms) / span);
				const y = h / 2 + 6 - ((h / 2 - 17) * row[i]) / (max * 1000);
				ctx.lineTo(x, y);
			});
			ctx.stroke();
		}
	}
	return {
		selected,
		settings,
		reset,
		mode(name) {
			choice.value = "";
			el("lab-mode").hidden = !["velocity", "position"].includes(name);
			el("playground").hidden = true;
			el("lab-limits").textContent = "";
			position = name === "position";
		},
		update(held, state, values) {
			if (selected() === undefined) return;
			const v = settings(values);
			controls.disabled = !held || state !== "drive" || !samples.length;
			if (controls.disabled && (pointer !== null || push.kind)) clear();
			strength.disabled = held;
			if (!held) {
				strength.max = Math.min(cfg.max_ma, v.sustained);
				strength.oninput();
				el("lab-limits").textContent =
					`Zero target · effective limits override larger entries below · peak ${v.peak} / sustained ${v.sustained} mA · speed ${v.speed / 1000} rpm · travel ±${v.travel / 1000}° · duration ${v.duration} ms max. KF walk σ ${tune.walk_ma} mA per step · encoder σ ${tune.encoder_sigma_counts} counts. Use playground firmware with the unloaded bench.`;
			}
		},
		payload() {
			return selected() === undefined ? undefined : { ...push };
		},
		sample(s) {
			if (selected() === undefined || !s.lab) return;
			samples.push(s);
			while (samples[0].lab.ms < s.lab.ms - 2 * cfg.pattern_ms) samples.shift();
			const lab = s.lab;
			el("lab-stats").textContent =
				`${labels[selected()]} active · ${lab.ms} ms · requested ${lab.requested / 1000} mA · masked ${lab.masked / 1000} mA · peak ${lab.peak / 1000} ${position ? "°" : "rpm"} · recovery ${lab.recovery < 0 ? "—" : `${lab.recovery} ms`}`;
			draw();
		},
	};
}
