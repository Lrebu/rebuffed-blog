<script lang="ts">
import IconButton from "@components/atoms/action/IconButton.svelte";
import SearchPanel from "@components/atoms/blog/SearchPanel.svelte";
import SearchBar from "@components/molecules/SearchBar.svelte";
import I18nKey from "@i18n/i18nKey";
import { i18n } from "@i18n/translation";
import { url } from "@utils/url-utils.ts";
import { onMount } from "svelte";
import type { SearchResult } from "@/global";

let keywordDesktop = "";
let keywordMobile = "";
let desktopResults: SearchResult[] = [];
let mobileResults: SearchResult[] = [];
let desktopPanel = false;
const searchTokens = { desktop: 0, mobile: 0 };
let initialized = false;

$: panelResults = (desktopPanel ? desktopResults : mobileResults).map((r) => ({
	url: r.url,
	title: r.meta.title,
	excerpt: r.excerpt,
}));

const fakeResult: SearchResult[] = [
	{
		url: url("/"),
		meta: {
			title: "开发环境搜索示例",
		},
		excerpt: "全文搜索需要先生成生产环境索引。",
	},
	{
		url: url("/"),
		meta: {
			title: "如何测试搜索",
		},
		excerpt:
			"请运行 <mark>pnpm build</mark>，再运行 <mark>pnpm preview</mark>。",
	},
];

const togglePanel = () => {
	desktopPanel = false;
	const panel = document.getElementById("search-panel");
	panel?.classList.toggle("float-panel-closed");
};

const setPanelVisibility = (show: boolean, isDesktop: boolean): void => {
	const panel = document.getElementById("search-panel");
	if (!panel || !isDesktop) return;

	if (show) {
		desktopPanel = true;
		panel.classList.remove("float-panel-closed");
	} else {
		panel.classList.add("float-panel-closed");
	}
};

const search = async (keyword: string, isDesktop: boolean): Promise<void> => {
	const surface = isDesktop ? "desktop" : "mobile";
	const token = ++searchTokens[surface];
	if (!keyword) {
		setPanelVisibility(false, isDesktop);
		if (isDesktop) desktopResults = [];
		else mobileResults = [];
		return;
	}

	if (!initialized) {
		return;
	}

	try {
		let searchResults: SearchResult[] = [];

		if (import.meta.env.PROD) {
			// 首次输入等待同一次索引加载，避免就绪事件和输入同时重复发起搜索。
			const pagefind = window.pagefind ?? (await window.__loadPagefind?.());
			if (token !== searchTokens[surface]) return;
			if (pagefind) {
				const response = await pagefind.search(keyword);
				searchResults = await Promise.all(
					response.results.map((item) => item.data()),
				);
			} else {
				searchResults = [];
				console.error("Pagefind is not available in production environment.");
			}
		} else if (import.meta.env.DEV) {
			searchResults = fakeResult;
		}

		if (token !== searchTokens[surface]) return;
		if (isDesktop) desktopResults = searchResults;
		else mobileResults = searchResults;
		setPanelVisibility(searchResults.length > 0, isDesktop);
	} catch (error) {
		if (token !== searchTokens[surface]) return;
		console.error("Search error:", error);
		if (isDesktop) desktopResults = [];
		else mobileResults = [];
		setPanelVisibility(false, isDesktop);
	}
};

onMount(() => {
	const dismiss = () => {
		searchTokens.desktop++;
		searchTokens.mobile++;
		document
			.getElementById("search-panel")
			?.classList.add("float-panel-closed");
	};
	initialized = true;
	document.addEventListener("swup:visit:start", dismiss);
	return () => {
		document.removeEventListener("swup:visit:start", dismiss);
		dismiss();
	};
});

$: if (initialized) void search(keywordDesktop, true);
$: if (initialized) void search(keywordMobile, false);
</script>

<!-- 桌面搜索：SearchBar 分子（40px 图标按钮，hover/点击展开成胶囊搜索条） -->
<SearchBar
    bind:value={keywordDesktop}
    id="search-input-desktop"
    name="search-desktop"
    placeholder={i18n(I18nKey.search)}
    onfocus={() => search(keywordDesktop, true)}
    oncollapse={() => setPanelVisibility(false, true)}
/>

<!-- toggle btn for phone/tablet view -->
<IconButton
    icon="material-symbols:search"
    label={i18n(I18nKey.searchPanel)}
    id="search-switch"
    size="small"
    shape="round"
    onclick={togglePanel}
    class="lg:!hidden !w-10 !h-10 !text-[1.25rem]"
/>

<!-- search panel（blog/SearchPanel 原子；开合由调用方 classList 控制，与 DisplaySettings 同款） -->
<SearchPanel
    id="search-panel"
    class="float-panel float-panel-closed absolute md:w-[30rem] top-20 left-4 md:left-[unset] right-4"
    bind:query={keywordMobile}
    results={panelResults}
    placeholder={i18n(I18nKey.search)}
    hideInputOnDesktop
/>
