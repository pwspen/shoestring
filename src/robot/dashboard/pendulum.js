const $ = (id) => document.getElementById(id);
const put = (id, value) => {
	$(id).textContent = value;
};
const colors = [
	[246, 226, 204],
	[243, 195, 130],
	[152, 208, 191],
	[52, 152, 141],
	[8, 80, 88],
];
function shade(rate) {
	const i = Math.min(3, Math.floor(rate * 4));
	return `rgb(${colors[i].map((v, j) => Math.round(v + (rate * 4 - i) * (colors[i + 1][j] - v))).join(",")})`;
}
function start({ config: c, results, validation }) {
	const { tube: t, simulation: s, noise: n, motor: m } = c;
	const cols = t.lower_mm.length,
		rows = t.upper_mm.length;
	const labels = ["Motor · measured", "Motor · blended", "Motor + hinge"];
	let selected = cols * rows - 1;
	for (const v of t.tip_g) $("mass").add(new Option(`${v} g`));
	for (const v of c.conditions) $("condition").add(new Option(v.name));
	put(
		"intro",
		`Two intact ${t.length_mm / 25.4}″ × ${t.mass_g} g tubes, ${(t.od_mm / 25.4).toFixed(1)}″ OD. Move the pivots along the tubes. Each cell repeats the same ${s.trials} releases within ±${s.release_deg}° of vertical.`,
	);
	put("survival", `Stayed upright for ${s.duration_ms / 1000} s`);
	put(
		"limit",
		`Both tilts within ±${s.fall_deg}° and motor output within ${m.speed_limit_rpm} rpm.`,
	);
	put(
		"rule",
		`Also within ±${s.settle_deg}° and ±${s.settle_deg_s}°/s for the last ${s.settle_ms} ms.`,
	);
	put(
		"note",
		`Counts out of ${s.trials}. Median peak current before ripple. Upper tilt estimation RMSE over the last ${s.settle_ms} ms of surviving trials only. A dash means none survived.`,
	);
	put(
		"noise",
		`${n.runs} saved runs · ${n.reports.toLocaleString()} reports · median spacing ${n.period_ms} ms. Across ${n.quiet} quiet windows of ${c.history.window} samples, median standard deviations were ${n.rotor_counts} rotor counts and ${n.quiet_ma} mA. The study uses the moving current residual of ${n.moving_ma} mA from ${n.moving} windows. Measured minus target includes tracking error. Independent noise every ${s.dt_ms} ms is an extrapolation from slower telemetry.`,
	);
	put(
		"plant",
		`Assumed hinge assembly ${t.joint_g} g. Motor model uses ${m.nm_a} Nm/A, ${m.current_limit_a} A command cap and ${m.ripple_ma} mA RMS ripple. Blended feedback corrects ${100 * c.observer.current_correction}% of each current prediction error. The optional hinge encoder has ${c.observer.hinge_counts} counts/rev and σ of ${c.observer.hinge_sigma_counts} count.`,
	);
	function table() {
		const method = $("method").selectedIndex,
			ballast = $("mass").selectedIndex,
			scenario = $("condition").selectedIndex;
		const base = ballast * rows * cols;
		const lower = t.lower_mm[selected % cols],
			upper = t.upper_mm[Math.floor(selected / cols)];
		const a = c.conditions[scenario];
		put(
			"scenario",
			`Selected test · ${a.hinge_nm * 1000} mN·m hinge drag, ${Math.round(a.drag_scale * m.drag_nm * 1000)} mN·m motor drag, ${a.noise_scale}× sensor noise, ${a.torque_scale * m.nm_a} Nm/A and ${a.lag_scale * m.lag_ms} ms current lag.`,
		);
		for (const [id, metric] of [
			["held", (r) => s.trials - r.lost],
			["settled", (r) => r.wins],
		]) {
			const grid = $(id);
			grid.replaceChildren();
			grid.style.gridTemplateColumns = `32px repeat(${cols},minmax(0,1fr))`;
			const axis = document.createElement("span");
			axis.textContent = "↑ Hinge to upper tip (mm)";
			axis.style.gridColumn = "1 / -1";
			grid.append(axis);
			for (let y = rows - 1; y >= 0; y--) {
				const label = document.createElement("span");
				label.textContent = Math.round(t.upper_mm[y]);
				grid.append(label);
				for (let x = 0; x < cols; x++) {
					const j = y * cols + x;
					const score = metric(results[scenario * 3 + method][base + j]);
					const button = document.createElement("button");
					const rate = score / s.trials;
					button.style.background = shade(rate);
					button.style.color = rate > 0.69 ? "white" : "#142c40";
					button.textContent = `${Math.round(100 * rate)}%`;
					button.title = `${t.lower_mm[x]} mm lower, ${t.upper_mm[y]} mm upper · ${score}/${s.trials}`;
					button.setAttribute("aria-label", button.title);
					button.setAttribute("aria-pressed", j === selected);
					button.onclick = () => {
						selected = j;
						table();
						grid
							.querySelector('[aria-pressed="true"]')
							.focus({ preventScroll: true });
					};
					grid.append(button);
				}
			}
			grid.append(document.createElement("span"));
			for (const x of t.lower_mm) {
				const label = document.createElement("span");
				label.textContent = Math.round(x);
				grid.append(label);
			}
		}
		put(
			"selection",
			`${lower} mm lower · ${upper} mm upper · ${t.tip_g[ballast]} g ballast`,
		);
		put(
			"description",
			`Lower tube extends ${(t.length_mm - lower).toFixed(1)} mm below the motor. Upper tube extends ${(t.length_mm - upper).toFixed(1)} mm below the hinge.`,
		);
		const body = $("comparison");
		body.replaceChildren();
		labels.forEach((label, i) => {
			const r = results[scenario * 3 + i][base + selected];
			const row = body.insertRow();
			if (i === method) row.className = "active";
			for (const v of [
				label,
				s.trials - r.lost,
				r.wins,
				`${r.peak.toFixed(2)} A`,
				r.rmse === null ? "—" : `${r.rmse.toFixed(3)}°`,
			])
				row.insertCell().textContent = v;
		});
		const check = validation[scenario * 3 + method];
		const trials = c.validation.trials;
		put(
			"check",
			`Independent check · ${labels[method]} · ${a.name} · Both pivots at full reach and 0 g ballast. Of ${trials} new releases, ${trials - check.lost} stayed upright and ${check.wins} settled.`,
		);
		const size = 86,
			hinge = 106,
			motor = hinge + (size * lower) / t.length_mm,
			tip = hinge - (size * upper) / t.length_mm;
		$("drawing").innerHTML =
			`<g fill="#284961"><rect x="70" y="${hinge}" width="13" height="${size}" rx="4"/><rect x="89" y="${tip}" width="13" height="${size}" rx="4" fill="#148073"/>
    <path d="M75 ${hinge}h21" stroke="#152c40" stroke-width="7"/><circle cx="86" cy="${hinge}" r="7" fill="white" stroke="#152c40" stroke-width="3"/>
    <circle cx="76" cy="${motor}" r="11"/><circle cx="76" cy="${motor}" r="4" fill="white"/>
    ${ballast ? `<rect x="82" y="${tip - 6}" width="27" height="12" rx="2" fill="#e58a37"/>` : ""}
    <text x="116" y="${tip + 5}">Tip</text><text x="116" y="111">Hinge</text><text x="5" y="${motor + 5}">Motor</text></g>`;
	}
	for (const id of ["method", "mass", "condition"]) $(id).onchange = table;
	table();
}
fetch("/pendulum.json")
	.then((r) => r.json())
	.then(start)
	.catch(() =>
		put(
			"intro",
			"Could not load the balance maps. Rebuild with mise run pendulum.",
		),
	);
