// Pendulum evidence and supervised firmware updates.
import { loadPlan, swingScore } from "./swing-score.js";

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
					`${date(r.started)} · ${r.same ? "same links" : "other links"} · ${r.outcome}`,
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
	const rig = schema.hardware;
	if (rig.kind !== "pendulum")
		return {
			refresh() {},
			board() {},
			lock() {},
			busy: false,
			deploying: false,
		};
	const panel = el("controller");
	let scoreId = 0,
		savedDesign,
		newerPlan = false;
	function displayScore(data) {
		savedDesign = data.design;
		const installed = data.board;
		const current = installed || data;
		const score = swingScore({ ...data, results: current.results });
		const label = installed
			? installed.verified
				? "Last installed"
				: "Reference"
			: "Next build";
		const seed = current.seed == null ? "original" : `seed ${current.seed}`;
		el("swing-score").textContent =
			`${label} · ${seed} · Adaptive observer · Catch at ${current.catch / 1000} s · ${score.text}`;
		el("swing-caution").textContent = score.warning;
		newerPlan = installed != null && installed.design !== savedDesign;
		el("saved-swing").hidden = !newerPlan;
		el("saved-swing").textContent = newerPlan
			? `Saved plan · ${data.seed == null ? "original" : `seed ${data.seed}`} · Adaptive observer · Catch at ${data.catch / 1000} s · Total ${data.duration / 1000} s · ${swingScore(data).text}. Prepare uses this plan. The board is unchanged.`
			: "";
		if (job.phase === "ready" && job.design !== savedDesign) {
			deploy.hidden = true;
			progress.textContent =
				"The saved swing changed. Prepare again to use it.";
		}
		changed(false);
	}
	async function score() {
		const id = ++scoreId;
		if (!el("swing-score").textContent)
			el("swing-score").textContent = "Simulating swing-up…";
		try {
			const data = await loadPlan(false);
			if (id !== scoreId) return;
			if (data.version !== rig.version)
				throw Error("Hardware changed. Reload the page.");
			displayScore(data);
		} catch (err) {
			if (id === scoreId) {
				el("swing-score").textContent =
					`Simulation unavailable. ${err.message}`;
				el("swing-caution").textContent = "";
				el("saved-swing").hidden = true;
			}
		}
	}
	if ("BroadcastChannel" in window) {
		const channel = new BroadcastChannel("pendulum-swing");
		channel.onmessage = (event) => {
			if (event.data === rig.version) score();
		};
	}
	let request;
	function summary() {
		el("hardware-match").hidden = rig.matches;
	}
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
				throw Error("Hardware changed elsewhere. Reload the page.");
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
		if (!sweepVersion())
			el("replay-fit").textContent = "Save the sweep edits before replay.";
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
			? "Hardware changed. Reload this page."
			: job.message || "";
		results.replaceChildren();
		if (!stale && job.swing) {
			results.append(
				node(
					"strong",
					`${job.seed == null ? "Original swing" : `Prepared swing · Seed ${job.seed}`} · Adaptive observer · Catch at ${job.catch / 1000} s · Total ${job.duration / 1000} s`,
				),
				table(
					["Simulation", "Trials", "Lost", "Settled", "Peak A¹"],
					Object.entries(job.swing).map(([name, r]) => [
						name === "Matched" ? "Nominal replay" : name,
						r.trials,
						r.lost,
						r.wins,
						r.peak,
					]),
				),
				node("strong", "Upright catch only"),
			);
		}
		if (!stale && job.results) {
			const rows = Object.entries(job.results).map(([name, r]) => [
				name,
				r.lost,
				r.wins,
				r.peak,
			]);
			const note = node(
				"small",
				`Each upright-only case uses ${job.trials} releases. Simulation scores are advisory. They cannot establish hardware safety.`,
			);
			if (rows.some((row) => row[1])) note.className = "caution";
			results.append(
				table(["Case", "Lost", "Settled", "Peak A¹"], rows),
				node("small", "¹ Median peak current"),
				note,
			);
		}
		deploy.hidden = stale || job.phase !== "ready";
		if (!deploy.hidden && savedDesign != null && job.design !== savedDesign)
			score();
		if (!stale && !["idle", "verified"].includes(job.phase)) panel.open = true;
		if (!stale && (job.phase === "deploying" || job.unverified)) {
			rig.matches = false;
			summary();
		}
		if (
			job.phase === "verified" &&
			!stale &&
			(!rig.matches || rig.controller !== job.design)
		) {
			board = null;
			rig.matches = true;
			schema.modes.balance.fixed.duration = job.duration;
			rig.controller =
				schema.modes.learn.design =
				schema.modes.balance.design =
					job.design;
			summary();
			refresh();
			score();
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
	const busy = () => ["preparing", "deploying"].includes(job.phase);
	summary();
	poll();
	return {
		refresh,
		score,
		get updateNeeded() {
			return board?.design != null && board.design !== rig.controller;
		},
		board(report) {
			board = report;
		},
		get busy() {
			return pending || busy();
		},
		get deploying() {
			return job.phase === "deploying";
		},
		lock(connected, design) {
			// Only worth space while editing, building or on a mismatch.
			panel.hidden =
				rig.matches &&
				!newerPlan &&
				!this.updateNeeded &&
				el("hardware-editor").hidden &&
				[undefined, "idle", "verified"].includes(job.phase);
			prepare.disabled = deploy.disabled = connected || pending || busy();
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
				? "Disconnected"
				: geometry
					? `Board · ${geometry[0]} / ${geometry[1]} mm · ${rig.matches && id === rig.controller ? "matches" : "firmware update required"}`
					: "Board · links unknown until rehearsed";
			if (el("board-links").textContent !== label)
				el("board-links").textContent = label;
		},
	};
}
