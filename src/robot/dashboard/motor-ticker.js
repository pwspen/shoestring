// Colored tags beside a plot, each at the height of the value it shows.

// Heights for tags that must not overlap, keeping their order.
export function place(heights, gap, height) {
	const order = heights
		.map((y, i) => [y, i])
		.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
	const out = [];
	let edge = gap / 2;
	for (const [y, i] of order) {
		out[i] = Math.max(y, edge);
		edge = out[i] + gap;
	}
	edge = height - gap / 2;
	for (const [, i] of order.toReversed()) {
		out[i] = Math.min(out[i], edge);
		edge = out[i] - gap;
	}
	return out;
}

// "-0.00" reads as a direction that is not there.
export function digits(value, count) {
	return value.toFixed(count).replace(/^-(0\.?0*)$/, "$1");
}

export function tickers(box) {
	const tags = new Map();
	return (items, height) => {
		const shown = new Set(items.map((item) => item.key));
		for (const [key, tag] of tags) tag.hidden = !shown.has(key);
		if (!items.length) return;
		const make = ({ key, stroke, name }) => {
			const tag = document.createElement("span");
			tag.className = name ? "tick named" : "tick";
			tag.style.setProperty("--tick", stroke);
			tag.append(document.createElement("i"), document.createElement("b"));
			tag.firstChild.textContent = name ?? "";
			box.append(tag);
			tags.set(key, tag);
			return tag;
		};
		const nodes = items.map((item) => tags.get(item.key) ?? make(item));
		// Text first: an empty tag is shorter than the one it becomes.
		items.forEach(({ text }, i) => {
			nodes[i].lastChild.textContent = text;
		});
		const gap = Math.max(...nodes.map((node) => node.offsetHeight)) + 1;
		const tops = place(
			items.map((item) => item.y),
			gap,
			height,
		);
		nodes.forEach((node, i) => {
			node.style.top = `${tops[i].toFixed(1)}px`;
		});
	};
}
