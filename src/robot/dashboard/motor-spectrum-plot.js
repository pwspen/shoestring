import { decade, PARTS, power } from "./motor-disturbance.js";
import { hold } from "./motor-scale.js";
import { spectrum } from "./motor-spectrum.js";
import { tickers } from "./motor-ticker.js";

// This row has its own frequency cursor, independent of the shared time axis.
export function spectrumPlot(row, axis, parts, floor, schedule) {
	const panel = row.querySelector(".plot");
	const tags = tickers(row.querySelector(".now"));
	const frequency = row.querySelector("#frequency");
	const limit = row.querySelector("#spectrum-limit");
	const maximum = row.querySelector("#spectrum-max");
	const order = PARTS.toReversed();
	let plot, result, range, peak, cursor, marks;
	let maxHz = maximum.valueAsNumber || Infinity;
	maximum.oninput = () => {
		maximum.setCustomValidity(
			maximum.valueAsNumber <= 0
				? "Enter a positive frequency or clear for Auto."
				: "",
		);
		if (!maximum.validity.valid) return;
		maxHz = maximum.valueAsNumber || Infinity;
		range = cursor = null;
		schedule();
	};
	const plotted = (value) => (marks ? decade(value, marks[0]) : value);
	function create(size, data) {
		return new window.uPlot(
			{
				...size,
				padding: [10, 18, 10, 0],
				legend: { show: false },
				cursor: { y: false, drag: { x: false, y: false } },
				scales: {
					x: { time: false, range: () => [0, result.endHz] },
					y: {
						range: (_, low, high) => {
							if (marks) return [marks[0], marks.at(-1)];
							range = hold(range, low, high, parts.floor(floor), {
								settled: true,
							});
							return [0, range[1]];
						},
					},
				},
				axes: [
					{
						...axis,
						size: 22,
						space: 52,
						values: (_, ticks) => ticks.map((v) => `${v} Hz`),
					},
					{
						...axis,
						size: 59,
						splits: (_, __, lo, hi) => marks ?? [lo, (lo + hi) / 2, hi],
						values: (_, ticks) =>
							ticks.map((v) => (marks ? power(v) : Number(v.toPrecision(6)))),
					},
				],
				series: [
					{},
					...order.map(([key, , stroke]) => ({
						stroke,
						width: key === "torque" ? 1.7 : 1.3,
						points: { show: () => result.hz.length === 1 },
					})),
				],
			},
			data,
			panel,
		);
	}
	function inspect() {
		if (!plot) return;
		const index = cursor == null ? peak : plot.valToIdx(cursor);
		if (index == null) {
			frequency.textContent = "No peak";
			plot.setCursor({ left: -10, top: 1 });
			tags([]);
			return;
		}
		const hz = result.hz[index];
		frequency.textContent = `${cursor == null ? "Peak " : ""}${hz.toFixed(2)} Hz`;
		plot.setCursor({ left: plot.valToPos(hz, "x"), top: 1 });
		const items = PARTS.flatMap(([key, , stroke, name]) => {
			const value = result.amplitude[key]?.[index];
			if (value == null) return [];
			const y = plot.over.offsetTop + plot.valToPos(plotted(value), "y");
			const text =
				value > 0 && value < 0.001
					? value.toExponential(1)
					: String(Number(value.toPrecision(3)));
			return [{ key, stroke, name, y, text }];
		});
		tags(items, panel.clientHeight);
	}
	panel.onpointermove = (event) => {
		if (!plot) return;
		const x = event.clientX - plot.over.getBoundingClientRect().left;
		cursor = plot.posToVal(
			Math.max(0, Math.min(plot.over.clientWidth, x)),
			"x",
		);
		inspect();
	};
	panel.onpointerleave = () => {
		cursor = null;
		inspect();
	};
	function reset() {
		plot?.destroy();
		plot = cursor = null;
		tags([]);
		frequency.textContent = "";
		limit.textContent = "";
	}
	return {
		reset,
		rescale() {
			range = null;
		},
		draw(rows, lines) {
			result = spectrum(rows, lines, maxHz);
			row.querySelector("#spectrum-unit").textContent =
				`Amplitude · ${parts.unit()}`;
			if (!result?.hz.length) {
				reset();
				limit.textContent = result
					? "Increase Max Hz or time window"
					: "No spectrum in view";
				return;
			}
			limit.textContent = `Sample limit ${result.limit.toFixed(1)} Hz`;
			// Individual frequency bins are often much smaller than the torque.
			const scale = parts.decades();
			marks = scale && [scale[0] - 3, scale[0] - 2, scale[0] - 1, ...scale];
			peak = null;
			let max = 0;
			const data = [
				result.hz,
				...order.map(([key]) => {
					const values = result.amplitude[key];
					if (!values) return Array(result.hz.length).fill(null);
					return values.map((v, i) => {
						if (v > max) {
							max = v;
							peak = i;
						}
						return plotted(v);
					});
				}),
			];
			const size = { width: panel.clientWidth, height: panel.clientHeight };
			if (!plot) plot = create(size, data);
			else {
				if (plot.width !== size.width || plot.height !== size.height)
					plot.setSize(size);
				plot.setData(data);
			}
			queueMicrotask(inspect);
		},
	};
}
