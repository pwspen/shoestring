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
				if (data?.review) restore(data.settings, data.review);
				else if (data) restore(data);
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
	get spec() {
		return this.schema.modes[this.data.mode];
	}
	get local() {
		return this.data.modes[this.data.mode] ?? {};
	}
	get keys() {
		return this.spec.active;
	}
	get formula() {
		return this.data.formulas[this.data.mode];
	}
	group(key) {
		return key in this.local ? this.local : this.data.shared;
	}
	get(key) {
		const value = this.group(key)[key];
		return value == null ? "" : value / this.schema.fields[key].scale;
	}
	set(key, display) {
		const group = this.group(key);
		group[key] =
			display === ""
				? null
				: Math.round(display * this.schema.fields[key].scale);
	}
	command() {
		const { wire, fixed } = this.spec;
		const result = {
			...this.schema.packet,
			mode: wire,
			goal: 0,
		};
		for (const key of this.keys) {
			if (key in result) result[key] = this.group(key)[key];
		}
		return Object.assign(result, fixed);
	}
}

// A cosine between two hand-marked shaft positions, starting where it is now.
const DEG_PER_COUNT = 360 / 131072;
export function betweenMarks({ a, b }, now) {
	const nearA = Math.abs(now - a) <= Math.abs(now - b);
	const [from, to] = nearA ? [a, b] : [b, a];
	const round = (counts) => Number((counts * DEG_PER_COUNT).toFixed(2));
	const start = round(from - now);
	const half = round((to - from) / 2);
	return `${start ? `${start} + ` : ""}${half}*(1-cos(2*pi*t/T))`;
}
