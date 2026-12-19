import type { SkillsConfig } from "@/types/skillsConfig";
import { withUserConfig } from "../utils/config-overlay.ts";

/**
 * 技能页行为与展示配置。
 *
 * 遵循「配置管行为，数据管内容」原则：
 * - enable：页面总开关；false 时导航入口同步隐藏，访问 /skills/ 跳转 404；
 * - categories：筛选分类清单（数组顺序即页面顶部 Chips 顺序）；
 * - disabledNames：可选被禁用的技能名称列表（例如 ["PHP"]）；
 *
 * 注：技能的具体内容数据（技能名称、熟练度等级、图标、描述等）请在 `src/data/skills.ts` 中维护。
 */
export const skillsConfig: SkillsConfig = withUserConfig("skills", {
	enable: true,
	title: "$t:skills",
	description:
		"记录我在嵌入式开发、电机控制、编程、机器视觉、Linux 和工程设计方面的学习进度。",
	categories: [
		{
			key: "embedded",
			label: "嵌入式开发",
			icon: "material-symbols:memory-rounded",
		},
		{
			key: "motor-control",
			label: "电机控制",
			icon: "local:motor-control",
		},
		{
			key: "Programming",
			label: "编程语言",
			icon: "material-symbols:code-rounded",
		},
		{
			key: "视觉",
			label: "机器视觉",
			icon: "material-symbols:visibility-rounded",
		},
		{
			key: "os",
			label: "操作系统",
			icon: "simple-icons:linux",
		},
		{
			key: "design",
			label: "工程设计",
			icon: "material-symbols:architecture-rounded",
		},
		{
			key: "tools",
			label: "开发工具",
			icon: "material-symbols:construction-rounded",
		},
		{ key: "other", label: "其他技能", icon: "material-symbols:apps-rounded" },
	],
	// disabledNames: [],
});
