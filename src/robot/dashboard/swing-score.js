// Each model case contributes the same number of releases.
export function swingScore({ results, trials, speed, requestedSpeed }) {
	const cases = Object.values(results);
	const total = cases.length * trials;
	const lost = cases.reduce((sum, r) => sum + r.lost, 0);
	const wins = cases.reduce((sum, r) => sum + r.wins, 0);
	function rate(count) {
		const pct = Number(((100 * count) / total).toFixed(1));
		return `${count}/${total} (${pct}%)`;
	}
	const notes = [];
	if (requestedSpeed > speed)
		notes.push(
			`Configured speed ${requestedSpeed} rpm exceeds the firmware limit. Replays use ${speed} rpm.`,
		);
	const { stop, reason } = results.Matched;
	if (reason) notes.push(`Nominal replay stopped at ${stop} ms. ${reason}.`);
	if (lost) notes.push(`${lost} missed the catch or exceeded a limit.`);
	if (wins === 0) notes.push("No trials settled.");
	else if (wins < total - lost)
		notes.push(`${total - lost - wins} stayed within limits without settling.`);
	return {
		text: `${cases.length} simulation cases · Settled ${rate(wins)} · Within limits ${rate(total - lost)}`,
		warning: notes.join(" "),
	};
}

export async function loadPlan(optimize) {
	const res = await fetch("/motor/swing/plan", {
		method: "POST",
		headers: { "Content-Type": "application/json" },
		body: JSON.stringify({ optimize }),
	});
	const data = await res.json();
	if (!res.ok) throw Error(data.error);
	return data;
}
