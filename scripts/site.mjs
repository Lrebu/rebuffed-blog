import { spawnSync } from "node:child_process";
import { cpSync, existsSync, mkdtempSync, readFileSync, renameSync, rmSync, symlinkSync } from "node:fs";
import { join, resolve } from "node:path";
import { contentDir, external, root, syncContent } from "./content-repo.mjs";

const [task, ...args] = process.argv.slice(2);
if (!["build", "check", "dev"].includes(task)) throw new Error("Unknown site task");
syncContent();

// 仅在独立内容模式下隔离源码。构建全程不移动或覆盖工作区里的文章。
const work = external ? mkdtempSync(join(root, ".content-stage-")) : root;
const previous = join(work, "previous-dist");

function prepare() {
	for (const file of [
		"astro.config.mjs", "tsconfig.json", "package.json", "svelte.config.js",
		"postcss.config.mjs", "pagefind.yml", "scripts", "src", "public",
	]) {
		cpSync(join(root, file), join(work, file), {
			recursive: true,
			filter: (path) => path !== join(root, "src/content/posts"),
		});
	}
	const posts = join(contentDir, "posts");
	const destination = join(work, "src/content/posts");
	if (task === "dev") {
		symlinkSync(posts, destination, process.platform === "win32" ? "junction" : "dir");
	} else {
		cpSync(posts, destination, { recursive: true });
	}
	for (const [source, target] of [
		["spec", "src/content/spec"], ["data", "src/data"], ["images", "public/images"],
	]) {
		if (existsSync(join(contentDir, source))) {
			cpSync(join(contentDir, source), join(work, target), { recursive: true });
		}
	}
}

function bin(name) {
	const folder = join(root, "node_modules", name);
	const { bin } = JSON.parse(readFileSync(join(folder, "package.json"), "utf8"));
	return resolve(folder, typeof bin === "string" ? bin : bin[name]);
}

function run(script, ...args) {
	const child = spawnSync(process.execPath, [script, ...args], { cwd: work, stdio: "inherit" });
	if (child.error) throw child.error;
	if (child.status !== 0) throw new Error("Site task failed: " + task);
}

try {
	if (external) prepare();
	if (task === "build") run("scripts/update-anime.mjs");
	run(bin("astro"), task, ...args);
	if (task === "build") {
		run(bin("pagefind"), "--site", "dist");
		run("scripts/compress-fonts.js");
		if (external) {
			// 只有全部成功后才替换构建产物。
			const dist = join(root, "dist");
			if (existsSync(dist)) renameSync(dist, previous);
			try {
				renameSync(join(work, "dist"), dist);
			} catch (error) {
				if (existsSync(previous)) renameSync(previous, dist);
				throw error;
			}
		}
	}
} finally {
	if (external && (!existsSync(previous) || existsSync(join(root, "dist")))) {
		rmSync(work, { recursive: true, force: true, maxRetries: 3 });
	}
}
