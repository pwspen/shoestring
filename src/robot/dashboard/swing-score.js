// Matched trials include the nominal replay. A lost run never counts as settled.
export function swingScore({ results, trials }) {
	const { lost, wins } = results.Matched;
	function rate(count) {
		const pct = Number(((100 * count) / trials).toFixed(1));
		return `${count}/${trials} (${pct}%)`;
	}
	const notes = [];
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
