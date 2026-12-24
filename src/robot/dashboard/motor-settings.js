// Persist only explicitly edited form values, never live telemetry or holds.
export function sharedSettings(display, read, restore, notify) {
	let timer,
		toast,
		latest,
		saving = false;
	const endpoint = "/motor/settings";
	async function flush() {
		if (saving || !latest) return;
		saving = true;
		const body = latest;
		try {
			const res = await fetch(endpoint, {
				method: "POST",
				headers: { "Content-Type": "application/json" },
				body,
				keepalive: true,
				signal: AbortSignal.timeout(display.settings_request_ms),
			});
			const result = await res.json();
			if (!res.ok || result.saved !== true) {
				if (body === latest)
					notify(
						`Settings not saved. ${result.error || "Check the server and edit to retry."}`,
						true,
					);
				return;
			}
			if (body === latest) {
				notify("Saved");
				toast = setTimeout(() => notify(""), display.saved_notice_ms);
			}
		} catch {
			if (body === latest)
				notify("Settings not saved. Check the server and edit to retry.", true);
		} finally {
			saving = false;
			if (latest === body) latest = null;
			else if (latest) flush();
		}
	}
	return {
		async load() {
			try {
				const res = await fetch(endpoint, {
					signal: AbortSignal.timeout(display.settings_request_ms),
				});
				if (!res.ok) throw Error();
				const data = await res.json();
				if (data?.review) {
					restore(data.settings);
					notify(data.review, true);
				} else if (data) restore(data);
			} catch {
				notify(
					"Could not load saved settings. Review defaults before running.",
					true,
				);
			}
		},
		edit(data = read()) {
			clearTimeout(timer);
			clearTimeout(toast);
			latest = data && JSON.stringify(data);
			notify(
				latest ? "" : "Settings not saved. Check the field ranges.",
				!latest,
			);
			if (latest) timer = setTimeout(flush, display.save_delay_ms);
		},
		flush,
	};
}

// Saved profiles use USB integers. Only the form uses display units.
export class Profiles {
	constructor(schema, data = schema.defaults) {
		this.schema = schema;
		this.data = structuredClone(data);
	}
	get sweeping() {
		return this.data.mode === "gravity";
	}
	get spec() {
		return this.schema.modes[this.data.mode];
	}
	get local() {
		return this.data.modes[this.data.mode];
	}
	get keys() {
		return this.spec.active.filter((key) => !this.spec.live?.includes(key));
	}
	group(key) {
		return key in this.local ? this.local : this.data.shared;
	}
	get(key) {
		const value = this.group(key)[key];
		return value == null || (key === "duration" && value === 0)
			? ""
			: value / this.schema.fields[key].scale;
	}
	set(key, display) {
		const group = this.group(key);
		group[key] =
			display === ""
				? key === "duration"
					? 0
					: null
				: Math.round(display * this.schema.fields[key].scale);
		// Never restore a torque request above a subsequently lowered peak.
		if (key === "peak" && Math.abs(this.data.modes.torque.torque) > group.peak)
			this.data.modes.torque.torque = 0;
	}
	command() {
		const { wire, target, fixed } = this.spec;
		const result = {
			...this.schema.packet,
			mode: wire,
			goal: target ? this.local[target] : 0,
		};
		for (const key of this.keys) {
			if (key in result) result[key] = this.group(key)[key];
		}
		return Object.assign(result, fixed);
	}
}

// Display units. The server derives the signed command independently.
// Output counts to degrees. limits.toml [oscillate] sets the start tolerance.
const DEG_PER_COUNT = 360 / 131072;
export function cyclePreview(
	plan,
	sample,
	{ travel, speed, ramp: rampLimit, b0, peak },
	{ oscillate },
) {
	const { a, b, period, second_period, profile } = plan;
	if (sample?.teach == null)
		return {
			issue: sample?.checked
				? "Update the board for teaching."
				: "Connect and run Check to teach.",
		};
	if (a == null || b == null) return { issue: "Set both endpoints." };
	const arc = Math.round((Math.abs(a - b) * 360000) / 131072) / 1000;
	if (!arc) return { issue: "Teach two different endpoints." };
	const t = Math.min(period, second_period || period) / 1000;
	if (!(t > 0)) return { issue: "Set both periods." };
	const sine = profile === "sine";
	const rpm = (arc * (sine ? Math.PI : 4)) / (6 * t);
	const ramp = (arc * (sine ? 2 * Math.PI ** 2 : 16)) / (6 * t * t);
	const preview =
		arc.toFixed(2) +
		"° span · peaks " +
		rpm.toFixed(3) +
		" rpm and " +
		ramp.toFixed(3) +
		" rpm/s";
	let issue = "";
	const near = oscillate.start_counts;
	if (Math.min(Math.abs(sample.teach - a), Math.abs(sample.teach - b)) > near)
		issue = `Return to A or B within ${(near * DEG_PER_COUNT).toFixed(1)}°.`;
	else if (arc >= travel) issue = "Span must be below travel.";
	else if (rpm >= speed || ramp >= rampLimit)
		issue = "Increase period to stay below speed and ramp.";
	const rampRad = (ramp * Math.PI) / 30;
	if (issue) return { plan, preview, issue };
	if (b0 && rampRad >= (peak / 1000) * b0)
		issue = "Lengthen period for the estimated peak current.";
	return { plan, preview, issue };
}
