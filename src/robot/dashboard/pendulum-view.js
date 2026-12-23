// Absolute output angles in degrees. Positive rotation is clockwise on screen.
export function pose({ lower_mm, upper_mm }, lower, upper, down) {
	const sign = down ? -1 : 1;
	const link = (mm, angle) => [
		sign * mm * Math.sin((angle * Math.PI) / 180),
		-sign * mm * Math.cos((angle * Math.PI) / 180),
	];
	const joint = link(lower_mm, lower);
	const tip = link(upper_mm, upper).map((v, i) => joint[i] + v);
	return { joint, tip, bend: upper - lower };
}

export function showPose(settings, sample, replay = false) {
	const el = (id) => document.getElementById(id);
	const box = el("link-state");
	box.hidden = ![7, 8].includes(settings?.mode);
	if (box.hidden) return;
	const down = settings.mode === 8;
	const measured =
		sample?.upper_mdeg != null &&
		sample.state === "drive" &&
		!!sample.learning === down;
	const lower = measured ? sample.position / 1000 : 0;
	const upper = measured ? sample.upper_mdeg / 1000 : 0;
	const { joint, tip, bend } = pose(settings, lower, upper, down);
	const scale = 182 / (settings.lower_mm + settings.upper_mm);
	const origin = down ? 19 : 201;
	const at = ([x, y]) => [120 + x * scale, origin + y * scale];
	const [jx, jy] = at(joint);
	const [tx, ty] = at(tip);
	el("link-base").setAttribute("cy", origin);
	el("link-leg").setAttribute("d", `M120 ${origin} L${jx} ${jy}`);
	el("link-arm").setAttribute("d", `M${jx} ${jy} L${tx} ${ty}`);
	el("link-hinge").setAttribute("transform", `translate(${jx} ${jy})`);
	el("link-tip").setAttribute("transform", `translate(${tx} ${ty})`);
	box.dataset.measured = String(measured);
	const angle = (v) => (measured ? `${v.toFixed(2)}°` : "—");
	const status = measured ? (replay ? "Replay" : "Live") : "Reference only";
	el("link-origin").textContent =
		`${status} · from ${down ? "down" : "upright"}`;
	el("link-lower").textContent = angle(lower);
	el("link-upper").textContent = angle(upper);
	const rate = (v) =>
		measured && Number.isFinite(v) ? `${v.toFixed(1)}°/s` : "—";
	el("link-v").textContent = rate(sample?.velocity);
	el("link-w").textContent = rate(sample?.upperRate);
	el("link-bend").textContent = angle(bend);
	el("link-tip-x").textContent = measured ? `${Math.round(tip[0])} mm` : "—";
	el("link-note").textContent = measured
		? "Upper state and tip position are inferred. Positive angles turn clockwise."
		: "Waiting for a drive sample. The diagram shows the zero position.";
}
