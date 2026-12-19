/* This is a script to create a new post markdown file with front-matter */

import fs from "fs";
import { contentDir, external, root } from "./content-repo.mjs";
import path from "path";

function getDate() {
	const today = new Date();
	const year = today.getFullYear();
	const month = String(today.getMonth() + 1).padStart(2, "0");
	const day = String(today.getDate()).padStart(2, "0");

	return `${year}-${month}-${day}`;
}

const args = process.argv.slice(2);

if (args.length === 0) {
	console.error(`Error: No filename argument provided
Usage: npm run new-post -- <filename>`);
	process.exit(1); // Terminate the script and return error code 1
}

let fileName = args[0];

// Add .md extension if not present
const fileExtensionRegex = /\.(md|mdx)$/i;
if (!fileExtensionRegex.test(fileName)) {
	fileName += ".md";
}

const targetDir = external ? path.join(contentDir, "posts") : path.join(root, "src/content/posts");
if (external && !fs.existsSync(targetDir)) throw new Error("Run pnpm sync-content first.");
const fullPath = path.resolve(targetDir, fileName);
if (!fullPath.startsWith(targetDir + path.sep)) throw new Error("Expected a path inside posts/");

if (fs.existsSync(fullPath)) {
	console.error(`Error: File ${fullPath} already exists `);
	process.exit(1);
}

// recursive mode creates multi-level directories
const dirPath = path.dirname(fullPath);
if (!fs.existsSync(dirPath)) {
	fs.mkdirSync(dirPath, { recursive: true });
}

const content = `---
title: ${args[0]}
published: ${getDate()}
description: ''
image: ''
tags: []
category: ''
draft: false 
lang: ''
---
`;

fs.writeFileSync(fullPath, content, { flag: "wx" });

console.log(`Post ${fullPath} created`);
