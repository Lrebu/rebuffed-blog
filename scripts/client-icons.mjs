import { createRequire } from "node:module";
import { readFileSync, readdirSync } from "node:fs";
import { join } from "node:path";

const require = createRequire(import.meta.url);

export function clientIcons() {
	const icons = {};
	const root = "src/components";
	for (const file of readdirSync(root, { recursive: true })) {
		if (!file.endsWith(".svelte")) continue;
		const source = readFileSync(join(root, file), "utf8");
		for (const [, set, name] of source.matchAll(/["'](material-symbols|fa7-solid|mdi):([\w-]+)["']/g)) {
			const collection = require("@iconify-json/" + set + "/icons.json");
			const data = collection.icons[name];
			if (!data) throw new Error("Missing local icon " + set + ":" + name);
			icons[set + ":" + name] = { width: collection.width, height: collection.height, ...data };
		}
	}
	return icons;
}
