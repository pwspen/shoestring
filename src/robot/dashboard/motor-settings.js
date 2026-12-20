// Persist only explicitly edited form values, never live telemetry or holds.
export function sharedSettings(read, restore, notify) {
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
				signal: AbortSignal.timeout(5000),
			});
			if (!res.ok || (await res.json()).saved !== true) throw Error();
			if (body === latest) {
				notify("Saved");
				toast = setTimeout(() => notify(""), 1800);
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
					signal: AbortSignal.timeout(5000),
				});
				if (!res.ok) throw Error();
				const data = await res.json();
				if (data) restore(data);
			} catch {
				notify(
					"Could not load saved settings. Review defaults before running.",
					true,
				);
			}
		},
		edit() {
			clearTimeout(timer);
			clearTimeout(toast);
			const data = read();
			latest = data && JSON.stringify(data);
			notify(
				latest ? "" : "Settings not saved. Check the field ranges.",
				!latest,
			);
			if (latest) timer = setTimeout(flush, 350);
		},
		flush,
	};
}
