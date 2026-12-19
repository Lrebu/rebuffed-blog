#!/usr/bin/env node

/**
 * Mizuki 内容仓库初始化脚本
 * 帮助用户快速设置代码内容分离
 */

import { execFileSync } from "node:child_process";
import fs from "fs";
import path from "path";
import readline from "readline";
import { fileURLToPath } from "url";
import { loadEnv } from "./load-env.js";

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const rootDir = path.resolve(__dirname, "..");

loadEnv();
console.log("Loaded .env configuration file\n");

const rl = readline.createInterface({
	input: process.stdin,
	output: process.stdout,
});

function question(query) {
	return new Promise((resolve) => rl.question(query, resolve));
}

async function main() {
	console.log("Mizuki Content Repository Initialization\n");

	console.log("Using independent repository mode to manage content\n");

	// 询问内容仓库 URL
	const repoUrl = await question("Content repository URL: ");

	if (!repoUrl.trim()) {
		console.error("Error: Content repository URL cannot be empty!");
		rl.close();
		return;
	}

	// 确认信息
	console.log("\nConfiguration:");
	console.log("  Mode: Independent Repository");


	const confirm = await question("\nConfirm initialization? (y/n): ");

	if (confirm.toLowerCase() !== "y") {
		console.log("Initialization cancelled");
		rl.close();
		return;
	}

	console.log("\nStarting initialization...\n");

	// 先确认同步成功，避免初始化失败后影响现有的本地写作配置。
	execFileSync(process.execPath, ["scripts/sync-content.js"], {
		cwd: rootDir,
		stdio: "inherit",
		env: { ...process.env, ENABLE_CONTENT_SYNC: "true", CONTENT_DIR: "./content", CONTENT_REPO_URL: repoUrl.trim() },
	});

	const envPath = path.join(rootDir, ".env");
	const existing = fs.existsSync(envPath) ? fs.readFileSync(envPath, "utf8") : "";
	const other = existing.split(/\r?\n/).filter(
		(line) => !/^\s*(ENABLE_CONTENT_SYNC|CONTENT_REPO_URL|CONTENT_DIR)\s*=/.test(line),
	);
	other.push("ENABLE_CONTENT_SYNC=true", "CONTENT_REPO_URL=" + repoUrl.trim(), "CONTENT_DIR=./content");
	fs.writeFileSync(envPath, other.join("\n") + "\n");

	// 提示后续步骤
	console.log("\nInitialization completed\n");
	console.log("\nDocumentation:");
	console.log("- Content repository: docs/CONTENT_REPOSITORY.md");
	console.log("- Migration guide: docs/MIGRATION_GUIDE.md");

	rl.close();
}

main().catch((error) => {
	console.error("Initialization failed:", error);
	rl.close();
	process.exit(1);
});
