// Pendulum evidence, local rig inputs and supervised firmware updates.
const el = (id) => document.getElementById(id);
const fmt = (x) => Number(x.toPrecision(4)).toString();
const date = (s) => new Date(s * 1000).toLocaleString();
function node(tag, text) {
	const item = document.createElement(tag);
	item.textContent = text;
	return item;
}
function table(headers, rows) {
	const t = document.createElement("table");
	for (const [index, row] of [headers, ...rows].entries()) {
		const tr = t.insertRow();
		for (const value of row) tr.append(node(index ? "td" : "th", value));
	}
	return t;
}
function plot(fit) {
	const { motion, duration, holdout } = fit;
	const split = 400 * (1 - holdout / duration);
	const scale = Math.max(...motion.map(Math.abs));
	const svg = document.createElementNS("http://www.w3.org/2000/svg", "svg");
	svg.setAttribute("viewBox", "0 0 400 70");
	svg.setAttribute("preserveAspectRatio", "none");
	svg.setAttribute(
		"aria-label",
		"Measured shaft angle with reserved validation interval",
	);
	function draw(tag, attrs) {
		const n = document.createElementNS(svg.namespaceURI, tag);
		for (const [k, v] of Object.entries(attrs)) n.setAttribute(k, v);
		svg.append(n);
	}
	draw("rect", { width: split, height: 70, fill: "#edf7f5" });
	draw("rect", { x: split, width: 400 - split, height: 70, fill: "#fff0df" });
	draw("path", { d: "M0 35 H400", stroke: "#a7bdc3" });
	draw("polyline", {
		points: motion
			.map((x, i) =>
				[(400 * i) / (motion.length - 1), 35 - (31 * x) / (scale || 1)].join(
					",",
				),
			)
			.join(" "),
		stroke: "#14506a",
		fill: "none",
		"stroke-width": 1.5,
	});
	const labels = node("div", "");
	labels.className = "split";
	labels.append(
		node("span", `Fit · ${duration - holdout} ms`),
		node("span", `Test · ${holdout} ms`),
	);
	return [svg, labels];
}
const quantities = [
	["inertia_kg_m2", "Lower inertia", "kg·m²", 1],
	["drag_nm", "Motor drag", "N·m", 1],
	["hinge_damping_nm_s", "Hinge damping", "mN·m·s/rad", 1000],
	["bias_nm", "Bias", "mN·m", 1000],
];
function showFit(box, fit) {
	box.replaceChildren(
		node(
			"small",
			`Measured shaft span ${fmt(fit.span)}° · Current error on test interval ${fmt(fit.before)} → ${fmt(fit.after)} mA RMS · R² ${fit.r2 == null ? "—" : fmt(fit.r2)}`,
		),
		...plot(fit),
	);
	if (fit.issues.length) {
		const warning = node("small", fit.issues.join(" · "));
		warning.className = "caution";
		box.append(warning);
	}
}
function progression(data) {
	const rows = [];
	for (const [key, label, unit, scale] of quantities) {
		const current = data.estimates[key];
		if (!current) continue;
		const prior = data.prior[key];
		rows.push([
			`${label}\n${unit}`,
			prior ? fmt(prior.value * scale) : "—",
			fmt(current.value * scale),
			`${fmt(current.low * scale)} – ${fmt(current.high * scale)}`,
		]);
	}
	return rows.length
		? table(["Estimate", "Earlier", "Now", "Range"], rows)
		: node("small", "No resolved estimates from eligible sweeps.");
}
function estimates(fit, running) {
	return table(
		["Inferred", "Model", "Sweep", ...(running ? ["Median"] : [])],
		quantities.map(([key, label, unit, scale]) => {
			const e = fit.estimates[key],
				r = running?.[key];
			return [
				`${label}\n${unit}`,
				fmt(fit.nominal[key] * scale),
				e
					? `${fmt(e.value * scale)}\n± ${Number((e.sensitivity * scale).toPrecision(2))}`
					: "Unresolved",
				...(running
					? [
							r
								? `${fmt(r.value * scale)}${r.disagree ? " *" : ""}\nn = ${r.sources.length}`
								: "—",
						]
					: []),
			];
		}),
	);
}
function render(data) {
	const { runs, latest, latest_id, model, history } = data;
	const stamp = (id) => date(runs.find((r) => r.id === id).started);
	el("evidence-body").hidden = false;
	el("derived").textContent =
		`Calculated inertia · lower ${fmt(model.inertia_kg_m2)} / upper ${fmt(model.upper_kg_m2)} kg·m²`;
	el("evidence-status").textContent = latest
		? `Latest matching sweep · ${stamp(latest_id)}`
		: "No complete matching sweep.";
	if (runs.length && runs[0].id !== latest_id)
		el("evidence-status").textContent +=
			` Newest recording · ${runs[0].same ? runs[0].outcome : "different setup"}.`;
	el("next-step").textContent = data.next;
	el("latest-fit").replaceChildren();
	el("estimate-table").replaceChildren();
	el("comparison").textContent = "";
	if (latest) {
		showFit(el("latest-fit"), latest);
		el("estimate-table").append(
			estimates(latest, data.estimates),
			node(
				"small",
				`± shows sensitivity to dropping 250 ms. Median uses resolved values from clean sweeps among the last ${data.window} matching completions.${Object.values(data.estimates).some((v) => v.disagree) ? " * Sensitivity ranges disagree." : ""}`,
			),
		);
		const c = latest.comparison;
		el("comparison").textContent = c
			? `Independent check · On this whole sweep the design predicts current to ${fmt(c.nominal_ma)} mA RMS and earlier estimates to ${fmt(c.prior_ma)} mA RMS. Lower is better. Missing estimates use model values.`
			: "Waiting for an earlier usable fit to test on a fresh recording.";
	}
	for (const s of data.skipped)
		el("latest-fit").append(node("small", `${stamp(s.id)} · ${s.reason}`));
	el("recordings").hidden = !runs.length;
	const selector = el("replay-run");
	const selected = selector.value;
	selector.replaceChildren(
		...runs.map(
			(r) =>
				new Option(
					`${date(r.started)} · ${r.same ? "same rig" : "different rig"} · ${r.outcome}`,
					r.id,
				),
		),
	);
	if (runs.some((r) => r.id === selected)) selector.value = selected;
	el("replay-models").href =
		`/motor/fitting?id=${encodeURIComponent(selector.value)}`;
	el("fit-history").replaceChildren();
	if (history.length)
		el("fit-history").append(
			node(
				"small",
				"Earlier medians exclude the latest fit. Range covers all contributing sweeps.",
			),
			progression(data),
			table(
				["Sweep", "Test RMS · mA", "Damping · mN·m·s/rad", "Use"],
				history.map((f) => {
					const h = f.estimates.hinge_damping_nm_s;
					return [
						stamp(f.id),
						`${fmt(f.before)} → ${fmt(f.after)}`,
						h ? fmt(h.value * 1000) : "—",
						f.issues.length ? "Excluded" : "Resolved terms",
					];
				}),
			),
		);
	el("replay-fit").replaceChildren();
	if (data.replay) {
		const box = el("replay-fit");
		showFit(box, data.replay);
		box.append(estimates(data.replay));
	}
}

export function workspace(schema, changed, sweepVersion) {
	const rig = schema.rig;
	let dirty = false,
		saving = false,
		request;
	const controls = {};
	const status = el("rig-status");
	const inputs = el("rig-inputs");
	const editor = el("rig-editor");
	for (const [title, fields] of Object.entries(rig.fields)) {
		inputs.append(node("h4", title));
		for (const [key, [label, unit]] of Object.entries(fields)) {
			const row = node("div", "");
			row.className = "entry";
			const name = node("label", `${label} · ${unit}`);
			const input = Object.assign(document.createElement("input"), {
				id: `rig-${key}`,
				type: "number",
				step: "any",
				required: true,
			});
			name.htmlFor = input.id;
			const source = document.createElement("select");
			source.setAttribute("aria-label", `${label} source`);
			source.add(new Option("Assumed", "assumed"));
			source.add(new Option("Measured", "measured"));
			row.append(name, input, source);
			controls[key] = { input, source, name };
			inputs.append(row);
		}
	}
	function load(design = false) {
		for (const [k, { input, source }] of Object.entries(controls)) {
			input.value = (design ? rig.design : rig.values)[k];
			source.value =
				!design && rig.measured.includes(k) ? "measured" : "assumed";
		}
	}
	function summary() {
		const a = rig.values;
		el("balance-geometry").textContent =
			`Base to hinge ${a.lower_mm} mm · Hinge to tip ${a.upper_mm} mm · Hinge ${a.joint_g} g · Ballast ${a.tip_g} g`;
		el("rig-match").className = rig.matches ? "" : "caution";
		const note = rig.matches
			? "Rehearse on matching firmware before powered use."
			: "Saved locally. Powered modes blocked until matching firmware is verified.";
		el("rig-match").textContent =
			`${rig.measured.length} measured · ${Object.keys(a).length - rig.measured.length} assumed · ${note}`;
	}
	function edit(open) {
		editor.hidden = !open;
		el("edit-rig").setAttribute("aria-expanded", String(open));
		el("edit-rig").textContent = open ? "Close" : "Edit rig";
	}
	function mark() {
		dirty = true;
		el("edit-rig").textContent = "Review edits ↓";
		status.textContent = "Unsaved rig. Evidence below uses saved values.";
		changed();
	}
	inputs.oninput = (event) => {
		event.stopPropagation();
		mark();
	};
	el("edit-rig").onclick = () => {
		if (dirty && !editor.hidden) status.scrollIntoView({ block: "center" });
		else edit(editor.hidden);
	};
	el("cancel-rig").onclick = () => {
		load();
		dirty = false;
		status.textContent = "";
		edit(false);
		changed();
	};
	el("reset-rig").onclick = () => {
		load(true);
		mark();
	};
	el("save-rig").onclick = async () => {
		const values = {},
			measured = [];
		for (const [k, { input, source }] of Object.entries(controls)) {
			if (!input.reportValidity()) return;
			values[k] = input.valueAsNumber;
			if (source.value === "measured") measured.push(k);
		}
		saving = true;
		changed();
		try {
			const res = await fetch("/motor/rig", {
				method: "POST",
				headers: { "Content-Type": "application/json" },
				body: JSON.stringify({ version: rig.version, values, measured }),
			});
			const data = await res.json();
			if (!res.ok) throw Error(data.error);
			Object.assign(rig, data);
			schema.modes.learn.design = schema.modes.balance.design = rig.controller;
			poll();
			dirty = false;
			status.textContent = "";
			summary();
			edit(false);
			refresh();
		} catch (err) {
			status.textContent = err.message;
		} finally {
			saving = false;
			changed();
		}
	};
	async function refresh(replay = false) {
		request?.abort();
		request = new AbortController();
		const status = el("evidence-status");
		status.textContent = "Reading recordings…";
		if (!replay) el("evidence-body").hidden = true;
		else el("replay-fit").textContent = "Reanalyzing…";
		try {
			const query = replay
				? `?replay=${encodeURIComponent(el("replay-run").value)}`
				: "";
			const res = await fetch(`/motor/evidence${query}`, {
				signal: request.signal,
			});
			const data = await res.json();
			if (!res.ok) throw Error(data.error);
			if (data.version !== rig.version)
				throw Error("Rig changed elsewhere. Reload the page.");
			if (replay && data.learning_version !== sweepVersion())
				throw Error("Fit settings changed. Refresh before replay.");
			render(data);
		} catch (err) {
			if (err.name !== "AbortError") {
				if (replay) {
					el("evidence-body").hidden = false;
					el("replay-fit").textContent = err.message;
				}
				status.textContent = err.message;
			}
		}
	}
	el("review-runs").onclick = () => {
		const panel = el("replay-panel");
		panel.hidden = !panel.hidden;
		el("review-runs").setAttribute("aria-expanded", String(!panel.hidden));
	};
	el("replay-run").oninput = (e) => {
		el("replay-models").href =
			`/motor/fitting?id=${encodeURIComponent(e.target.value)}`;
		e.stopPropagation();
		el("replay-fit").replaceChildren();
	};
	el("refresh-fit").onclick = () => refresh();
	el("replay").onclick = () => {
		if (dirty || !sweepVersion())
			el("replay-fit").textContent =
				"Save or cancel pending edits before replay.";
		else refresh(true);
	};
	let job = {},
		board,
		timer,
		epoch = 0,
		pending = false;
	const deploy = el("deploy-controller");
	const prepare = el("prepare-controller");
	const progress = el("controller-status");
	const results = el("controller-results");
	function showJob(data) {
		job = data;
		const stale = data.version && data.version !== rig.version;
		progress.className = stale || job.phase === "failed" ? "caution" : "";
		progress.textContent = stale
			? "Rig changed. Reload this page."
			: job.message ||
				"Save edits or prepare the saved rig to run simulations and build firmware.";
		results.replaceChildren();
		if (!stale && job.results) {
			const rows = Object.entries(job.results).map(([name, r]) => [
				name,
				r.lost,
				r.wins,
				r.peak,
			]);
			const note = node(
				"small",
				`Each case uses ${job.trials} releases. The matched case must have zero losses and at least one settled release. Simulation cannot establish hardware safety.`,
			);
			if (rows.some((row) => row[1])) note.className = "caution";
			results.append(
				table(["Case", "Lost", "Settled", "Peak A¹"], rows),
				node("small", "¹ Median peak current"),
				note,
			);
		}
		deploy.hidden = stale || job.phase !== "ready";
		if (!stale && (job.phase === "deploying" || job.unverified)) {
			rig.matches = false;
			summary();
		}
		if (
			job.phase === "verified" &&
			!stale &&
			(!rig.matches || rig.controller !== job.design)
		) {
			rig.matches = true;
			rig.controller =
				schema.modes.learn.design =
				schema.modes.balance.design =
					job.design;
			summary();
			refresh();
		}
		changed(false);
	}
	async function poll(action) {
		clearTimeout(timer);
		const requestId = ++epoch;
		pending = true;
		if (action) prepare.disabled = deploy.disabled = true;
		try {
			const res = await fetch(
				"/motor/controller",
				action
					? {
							method: "POST",
							headers: { "Content-Type": "application/json" },
							body: JSON.stringify({
								action,
								version: rig.version,
								ticket: job.ticket,
								unloaded: action === "deploy",
							}),
						}
					: {},
			);
			const data = await res.json();
			if (requestId !== epoch) return;
			if (!res.ok) throw Error(data.error);
			pending = false;
			showJob(data);
			if (["preparing", "deploying"].includes(job.phase))
				timer = setTimeout(() => poll(), 800);
		} catch (err) {
			if (requestId !== epoch) return;
			pending = false;
			showJob({
				phase: "failed",
				message: `${err.message} Reload to check status.`,
			});
		}
	}
	prepare.onclick = () => poll("prepare");
	deploy.onclick = () => {
		if (
			confirm(`Install firmware for ${rig.values.lower_mm} / ${rig.values.upper_mm} mm?

I reviewed the simulation results. The paired bare motor is unloaded, secured and stationary, with stable power and the cutoff in reach. I will keep clear throughout reset.`)
		)
			poll("deploy");
	};
	summary();
	load();
	poll();
	return {
		refresh,
		get dirty() {
			return dirty || saving;
		},
		board(report) {
			board = report;
		},
		get deploying() {
			return job.phase === "deploying";
		},
		lock(connected, design) {
			if (!connected) board = null;
			const blocked =
				connected ||
				saving ||
				dirty ||
				pending ||
				["preparing", "deploying"].includes(job.phase);
			prepare.disabled = deploy.disabled = blocked;
			const busy = ["preparing", "deploying"].includes(job.phase);
			const id = board?.design ?? design;
			const geometry =
				board?.lower_um != null && board?.upper_um != null
					? [board.lower_um / 1000, board.upper_um / 1000]
					: id === rig.default_design
						? [rig.design.lower_mm, rig.design.upper_mm]
						: id != null && id === rig.controller && rig.matches
							? [rig.values.lower_mm, rig.values.upper_mm]
							: null;
			const label = !connected
				? "USB session closed. Leave the cable attached for deployment."
				: geometry
					? `Board · ${geometry[0]} / ${geometry[1]} mm · ${rig.matches && id === rig.controller ? "matches" : "different design"}`
					: "Board geometry unknown. Older firmware may need gate-off rehearsal to identify it.";
			if (el("board-rig").textContent !== label)
				el("board-rig").textContent = label;
			inputs.disabled = connected || saving;
			el("save-rig").disabled = connected || saving || !dirty || busy;
			el("reset-rig").disabled = connected || saving;
			el("cancel-rig").disabled = saving;
			if (connected)
				status.textContent = "End the dashboard USB session to edit the rig.";
			else if (!dirty && !saving) status.textContent = "";
		},
	};
}
