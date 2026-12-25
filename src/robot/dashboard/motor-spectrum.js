// In-place radix-2 FFT. Only the nonnegative frequencies of a real input
// are needed. Normalize by the Hann window's sum for peak amplitude.
function amplitudes(samples, size, count) {
	const re = new Float64Array(size);
	const im = new Float64Array(size);
	const n = samples.length;
	// Subtract a baseline first so a flat signal has exactly zero spectrum.
	const mean =
		samples[0] + samples.reduce((sum, v) => sum + (v - samples[0]), 0) / n;
	for (let i = 0, j = 0; i < n; i++) {
		// Load in bit-reversed order, leaving the remaining inputs zero.
		re[j] = ((samples[i] - mean) * (1 - Math.cos((2 * Math.PI * i) / n))) / n;
		let bit = size >> 1;
		while (j & bit) {
			j ^= bit;
			bit >>= 1;
		}
		j |= bit;
	}
	for (let step = 1; step < size; step *= 2) {
		for (let k = 0; k < step; k++) {
			const angle = (-Math.PI * k) / step;
			const c = Math.cos(angle);
			const s = Math.sin(angle);
			for (let i = k; i < size; i += 2 * step) {
				const j = i + step;
				const x = c * re[j] - s * im[j];
				const y = s * re[j] + c * im[j];
				re[j] = re[i] - x;
				im[j] = im[i] - y;
				re[i] += x;
				im[i] += y;
			}
		}
	}
	// Skip DC. Only Nyquist has no matching negative-frequency bin.
	const half = size / 2;
	return Array.from(
		{ length: count },
		(_, i) => Math.hypot(re[i + 1], im[i + 1]) * (i + 1 === half ? 1 : 2),
	);
}

// Device timestamps jitter slightly. Interpolate onto a regular grid
// inside each uninterrupted stretch, never across a gap or run boundary.
function uniform(rows, values, start, end, dt) {
	const first = rows[start].time;
	const count = 1 + Math.floor((rows[end - 1].time - first) / dt + 1e-8);
	let j = start + 1;
	return Array.from({ length: count }, (_, i) => {
		const t = first + i * dt;
		while (j < end - 1 && rows[j].time < t) j++;
		const f = (t - rows[j - 1].time) / (rows[j].time - rows[j - 1].time);
		return values[j - 1] + f * (values[j] - values[j - 1]);
	});
}

export function spectrum(rows, lines, maxHz = Infinity) {
	const spans = [];
	let dt = 0;
	for (const [key, values] of Object.entries(lines)) {
		let start = 0;
		for (let i = 0; i <= rows.length; i++) {
			const valid = rows[i] && Number.isFinite(values[i]);
			if (
				valid &&
				(i === start ||
					(rows[i].run === rows[i - 1].run && rows[i].time > rows[i - 1].time))
			)
				continue;
			if (i - start >= 8) {
				// Use the lowest observed sample rate for the shared axis.
				dt = Math.max(
					dt,
					(rows[i - 1].time - rows[start].time) / (i - start - 1),
				);
				spans.push({ key, values, start, end: i });
			}
			start = valid ? i : i + 1;
		}
	}
	if (!spans.length) return null;
	const longest = Math.max(...spans.map(({ start, end }) => end - start));
	const size = 2 ** Math.ceil(Math.log2(longest));
	// Keep the FFT resolution independent of the display range. The axis
	// can end between bins, but only visible bins contribute to the plot.
	const limit = 0.5 / dt;
	const endHz = Math.min(maxHz, limit);
	const hz = [];
	for (let k = 1; k <= size / 2; k++) {
		const frequency = k / (dt * size);
		if (frequency > endHz) break;
		hz.push(frequency);
	}
	const power = {};
	const weights = {};
	for (const { key, values, start, end } of spans) {
		const samples = uniform(rows, values, start, end, dt);
		if (samples.length < 8) continue;
		const bins = amplitudes(samples, size, hz.length);
		power[key] ??= Array(hz.length).fill(0);
		const sum = power[key];
		for (let k = 0; k < bins.length; k++)
			sum[k] += samples.length * bins[k] ** 2;
		weights[key] = (weights[key] ?? 0) + samples.length;
	}
	// Average power by duration so opposite phases cannot cancel across runs.
	const amplitude = {};
	for (const [key, sum] of Object.entries(power))
		amplitude[key] = sum.map((v) => Math.sqrt(v / weights[key]));
	return { hz, amplitude, endHz, limit };
}
