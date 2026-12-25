// Matched trials include the nominal replay. A lost run never counts as settled.
export function swingScore({ results, trials, speed, requestedSpeed }) {
	const { lost, wins } = results.Matched;
	function rate(count) {
		const pct = Number(((100 * count) / trials).toFixed(1));
		return `${count}/${trials} (${pct}%)`;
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
	else if (wins < trials - lost)
		notes.push(
			`${trials - lost - wins} stayed within limits without settling.`,
		);
	return {
		text: `Matched simulation · Within limits ${rate(trials - lost)} · Settled ${rate(wins)}`,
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
