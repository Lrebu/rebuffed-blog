import { rmSync, realpathSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { join, resolve } from "node:path";

export function publishedAssets({ siteConfig, musicPlayerConfig, pioConfig }) {
	return {
		name: "published-assets",
		hooks: {
			"astro:build:done": ({ dir }) => {
				const output = realpathSync(fileURLToPath(dir));
				if (output !== resolve("dist")) throw new Error("Unexpected build directory " + output);

				const unused = [];
				if (!siteConfig.featurePages.albums) {
					unused.push("images/albums/AcgExample", "images/albums/ExternalExample", "images/albums/HiddenExample");
				}
				if (!pioConfig.enable) unused.push("pio");
				if (!musicPlayerConfig.enable || musicPlayerConfig.mode !== "local") {
					for (const name of ["hitori", "xryx", "cl"]) {
						unused.push("assets/music/cover/" + name + ".jpg", "assets/music/url/" + name + ".mp3");
					}
				}
				for (const file of unused) rmSync(join(output, file), { force: true, recursive: true });
			},
		},
	};
}
