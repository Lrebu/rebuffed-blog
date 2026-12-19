import { execFileSync } from "node:child_process";
import { existsSync, statSync } from "node:fs";
import { join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { loadEnv } from "./load-env.js";

loadEnv();
export const root = fileURLToPath(new URL("../", import.meta.url));
export const external = process.env.ENABLE_CONTENT_SYNC === "true";
export const contentDir = resolve(root, process.env.CONTENT_DIR || "content");

export function syncContent() {
	if (!external) {
		console.log("Using local content in src/content.");
		return;
	}
	const repo = process.env.CONTENT_REPO_URL?.trim();
	if (!existsSync(contentDir)) {
		if (!repo) throw new Error("Missing CONTENT_DIR or CONTENT_REPO_URL.");
		execFileSync("git", ["clone", "--depth", "1", "--", repo, contentDir], { stdio: "inherit" });
	} else if (repo) {
		if (!existsSync(join(contentDir, ".git"))) {
			throw new Error("CONTENT_DIR is not a Git checkout. Unset CONTENT_REPO_URL to use a local directory.");
		}
		const options = { cwd: contentDir, encoding: "utf8" };
		const origin = execFileSync("git", ["remote", "get-url", "origin"], options).trim();
		if (origin !== repo) throw new Error("CONTENT_DIR origin does not match CONTENT_REPO_URL.");
		execFileSync("git", ["pull", "--ff-only"], { cwd: contentDir, stdio: "inherit" });
	}
	if (!statSync(join(contentDir, "posts"), { throwIfNoEntry: false })?.isDirectory()) {
		throw new Error("External content must contain a posts/ directory.");
	}
	console.log("External content ready:", contentDir);
}
