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
for (const required of ["/", "/archive/", "/about/", "/skills/", "/widget-data/calendar.json", "/rss.xml", "/atom.xml", "/404.html",
	"/sitemap-index.xml", "/pagefind/pagefind.js", "/pagefind/pagefind-entry.json"]) {
	assert(exists(required), "Missing " + required);
}
const home = parse(read("index.html"));
assert.equal(home.querySelector("html")?.getAttribute("lang"), "zh-CN");
assert(home.querySelector('a[href="/skills/"]'), "Missing skills navigation");
assert(sitemap.has("/skills/"), "Missing skills sitemap entry");
const search = JSON.parse(read("pagefind/pagefind-entry.json"));
assert(search.languages["zh-cn"]?.page_count > 0, "Missing Chinese index");
for (const [, file] of read("index.html").matchAll(/(\/assets\/(?:mobile|desktop)-banner\/\d+\.webp)/g)) {
	assert(exists(file), "Missing banner: " + file);
}
const posts = JSON.parse(read("api/calendar-data.json"));
const atomPaths = [...read("atom.xml").matchAll(/<entry>[^]*?<link href="([^"]+)"/g)].map(([, href]) => pathOf(href));
const postPaths = new Set(posts.map((post) => pathOf(post.url)));
assert.equal(postPaths.size, posts.length, "Duplicate post URLs");
assert.equal(atomPaths.length, posts.length, "Atom article count");
assert.deepEqual(new Set(atomPaths), postPaths, "Incorrect Atom URLs");
const feedPaths = [...read("rss.xml").matchAll(/<item>[^]*?<link>([^<]+)<\/link>/g)].map(([, href]) => pathOf(href));
assert.equal(feedPaths.length, posts.length, "RSS article count");
assert.deepEqual(new Set(feedPaths), postPaths, "Incorrect RSS URLs");
assert.equal(posts.every((post) => post.id && post.url && post.date), true, "Invalid calendar data");
const errors = new Set();
const check = (valid, error) => { if (!valid) errors.add(error); };
const articles = new Set();
let redirects = 0;
for (const file of readdirSync("dist", { recursive: true })) {
	if (!file.endsWith("index.html")) continue;
	const path = "/" + file.replaceAll("\\", "/").slice(0, -"index.html".length);
	const dom = parse(read(file));
	for (const island of dom.querySelectorAll("astro-island[props]")) {
		check(!/"password"\s*:/.test(island.getAttribute("props")), "Private frontmatter in client data: " + path);
	}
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
	if (dom.querySelector('meta[property="og:type"][content="article"]')) {
		check(dom.querySelector("[data-pagefind-body]"), "Missing search body: " + path);
		articles.add(path);
		check(sitemap.has(path), "Missing article in sitemap: " + path);
	}
	for (const el of dom.querySelectorAll("a[href], img[src], script[src], link[href]")) {
		const url = el.getAttribute("href") ?? el.getAttribute("src");
		if (!url?.startsWith("/") || url.startsWith("//")) continue;
		check(exists(pathOf(url)), "Missing local link: " + url);
	}
}
for (const path of sitemap) check(exists(path), "Sitemap target missing: " + path);
for (const path of postPaths) check(articles.has(path), "Missing post: " + path);
for (const path of articles) check(postPaths.has(path), "Unexpected article: " + path);
assert.deepEqual([...errors], []);
console.log("Verified " + articles.size + " articles, " + redirects + " legacy links, " + sitemap.size + " sitemap entries.");
