import assert from "node:assert/strict";
import { existsSync, readdirSync, readFileSync } from "node:fs";
import { join } from "node:path";
import { parse } from "node-html-parser";

const read = (file) => readFileSync(join("dist", file), "utf8");
const pathOf = (href) => decodeURIComponent(new URL(href, "https://local.invalid").pathname);
const fileAt = (path) => path.endsWith("/") ? path + "index.html" : path;
const exists = (path) => existsSync(join("dist", fileAt(path)));
const sitemap = new Set();
for (const name of readdirSync("dist").filter((file) => /^sitemap-\d+\.xml$/.test(file))) {
	for (const match of read(name).matchAll(/<loc>([^<]+)<\/loc>/g)) sitemap.add(pathOf(match[1]));
}
for (const required of ["/", "/archive/", "/about/", "/rss.xml", "/atom.xml", "/404.html",
	"/sitemap-index.xml", "/pagefind/pagefind.js", "/pagefind/pagefind-entry.json"]) {
	assert(exists(required), "Missing " + required);
}
for (const [, file] of read("index.html").matchAll(/url\("(\/assets\/font\/[^"]+)"\)/g)) {
	assert(exists(pathOf(file)), "Missing font: " + file);
}
const posts = JSON.parse(read("api/calendar-data.json"));
const postPaths = new Set(posts.map((post) => pathOf(post.url)));
assert.equal(postPaths.size, posts.length, "Duplicate post URLs");
const errors = new Set();
const check = (valid, error) => { if (!valid) errors.add(error); };
const articles = new Set();
let redirects = 0;
for (const file of readdirSync("dist", { recursive: true })) {
	if (!file.endsWith("index.html")) continue;
	const path = "/" + file.replaceAll("\\", "/").slice(0, -"index.html".length);
	const dom = parse(read(file));
	const canonical = dom.querySelector('link[rel="canonical"]')?.getAttribute("href");
	if (dom.querySelector('meta[name="robots"][content="noindex"]')) {
		check(!sitemap.has(path), "Redirect in sitemap: " + path);
		check(canonical && exists(pathOf(canonical)), "Invalid redirect target: " + path);
		if (path.startsWith("/posts/")) {
			redirects++;
			check(canonical && postPaths.has(pathOf(canonical)), "Invalid redirect: " + path);
			check(!dom.querySelector("[data-pagefind-body]"), "Redirect indexed: " + path);
		}
		continue;
	}
	check(canonical && pathOf(canonical) === path, "Incorrect canonical: " + path);
	if (dom.querySelector("#post-container")) {
		articles.add(path);
		check(sitemap.has(path), "Missing article in sitemap: " + path);
	}
	for (const el of dom.querySelectorAll("a[href], img[src], script[src], link[href]")) {
		const url = el.getAttribute("href") ?? el.getAttribute("src");
		if (!url?.startsWith("/") || url.startsWith("//")) continue;
		check(exists(pathOf(url)), "Missing local link: " + url);
	}
	for (const banner of dom.querySelectorAll("[data-slides]")) {
		for (const key of ["data-desktop", "data-mobile"]) {
			for (const url of JSON.parse(banner.getAttribute(key))) {
				if (url.startsWith("/")) check(exists(pathOf(url)), "Missing banner: " + url);
			}
		}
	}
}
for (const path of sitemap) check(exists(path), "Sitemap target missing: " + path);
for (const path of postPaths) check(articles.has(path), "Missing post: " + path);
for (const path of articles) check(postPaths.has(path), "Unexpected article: " + path);
assert.deepEqual([...errors], []);
console.log("Verified " + articles.size + " articles, " + redirects + " legacy links, " + sitemap.size + " sitemap entries.");
