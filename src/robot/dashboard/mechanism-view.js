// The mounted hardware as it is now, live or at the inspected sample.
const el = (id) => document.getElementById(id);

// Millidegrees from hanging down. Positive rotation is clockwise on screen.
export function pose({ kind, values: v }, shaft, link) {
	const at = (mm, angle) => [
		-mm * Math.sin((angle * Math.PI) / 180_000),
		mm * Math.cos((angle * Math.PI) / 180_000),
	];
	if (kind === "pendulum") {
		const joint = at(v.lower_mm, shaft);
		const tip = at(v.upper_mm, link ?? shaft).map((x, i) => joint[i] + x);
		return { tail: [0, 0], joint, tip, reach: v.lower_mm + v.upper_mm };
	}
	if (kind === "rod") {
		const tip = at(v.rod_length_mm - v.rod_offset_mm, shaft);
		const tail = at(-v.rod_offset_mm, shaft);
		return { tail, joint: tip, tip, reach: v.rod_length_mm - v.rod_offset_mm };
	}
	const tip = at(1, shaft);
	return { tail: [0, 0], joint: tip, tip, reach: 1.6 };
}
// Within half a turn, since the drawing repeats every turn.
export function turn(mdeg) {
	const degrees = mdeg / 1000;
	return degrees - 360 * Math.round(degrees / 360);
}

let shown = "";
function write(id, text) {
	if (el(id).textContent !== text) el(id).textContent = text;
}
export function showMechanism(hardware, sample, { note, stale = false }) {
	const box = el("mechanism");
	box.hidden = !hardware;
	if (!hardware) return;
	const key = `${hardware.version}`;
	if (shown !== key) {
		shown = key;
		box.dataset.kind = hardware.kind;
		write("mechanism-name", hardware.name);
		el("mechanism-link").hidden = hardware.kind !== "pendulum";
	}
	const known = sample?.shaft_mdeg != null;
	const shaft = known ? sample.shaft_mdeg : 0;
	const link = sample?.link_mdeg;
	const { tail, joint, tip, reach } = pose(hardware, shaft, link);
	const xy = ([x, y]) =>
		`${(110 + (x * 98) / reach).toFixed(1)} ${(110 + (y * 98) / reach).toFixed(1)}`;
	el("link-lower").setAttribute("d", `M${xy(tail)} L${xy(joint)}`);
	el("link-upper").setAttribute("d", `M${xy(joint)} L${xy(tip)}`);
	el("link-hinge").setAttribute("transform", `translate(${xy(joint)})`);
	el("link-tip").setAttribute("transform", `translate(${xy(tip)})`);
	box.dataset.live = String(known && !stale);
	const angle = (v) => (known && v != null ? `${turn(v).toFixed(2)}°` : "—");
	write("pos", angle(shaft));
	write("link-angle", angle(link));
	write("live-speed", known ? `${(sample.speed / 1000).toFixed(2)} rpm` : "—");
	const driven = known && ["drive", "stopping"].includes(sample.state);
	write("amps", driven && sample.q != null ? `${sample.q} mA` : "—");
	write("mechanism-note", note);
}
