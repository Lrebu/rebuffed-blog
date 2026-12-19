import type { SkillItem } from "@/types/skillsConfig";

export interface Skill extends SkillItem {
	id: string;
	projects?: string[]; // Related project IDs
	certifications?: string[];
	color?: string; // Skill card theme color
}

export const skillsData: Skill[] = [
	{
		id: "STM32",
		name: "STM32",
		description:
			"STM32是意法半导体推出的一系列基于ARM Cortex-M内核的微控制器,广泛应用于嵌入式系统开发中。",
		icon: "simple-icons:stmicroelectronics",
		category: "embedded",
		level: "beginner",
		experience: { years: 0, months: 5 },
		projects: ["system-design"],
		color: "#03234B",
	},
	{
		id: "C/C++",
		name: "C/C++",
		description:
			"C/C++ 是嵌入式系统开发中最常用的编程语言,具有高性能和对底层硬件的直接访问能力。",
		icon: "simple-icons:cplusplus",
		category: "Programming",
		level: "beginner",
		experience: { years: 0, months: 5 },
		projects: ["system-design"],
		color: "#00599C",
	},
	{
		id: "视觉",
		name: "视觉",
		description: "视觉处理和图像识别技术，用于嵌入式系统中的图像分析和处理。",
		icon: "simple-icons:opencv",
		category: "视觉",
		level: "beginner",
		experience: { years: 0, months: 1 },
		projects: ["system-design"],
		color: "#0f9069",
	},
	{
		id: "cypress",
		name: "Cypress",
		description: "用于 Web 应用的端到端测试框架。",
		icon: "simple-icons:cypress",
		category: "other",
		level: "beginner",
		experience: { years: 0, months: 8 },
		projects: ["e2e-testing"],
		color: "#17202C",
	},
];
