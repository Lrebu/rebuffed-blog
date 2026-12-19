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
		level: "intermediate",
		experience: { years: 1 },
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
		level: "intermediate",
		experience: { years: 1 },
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
		id: "foc",
		name: "FOC",
		description:
			"磁场定向控制（FOC），通过分别调节励磁电流和转矩电流来控制电机。",
		icon: "material-symbols:speed-rounded",
		category: "embedded",
		level: "intermediate",
		experience: { months: 2 },
	},
	{
		id: "linux",
		name: "Linux",
		description: "使用命令行管理文件、进程和软件包，搭建开发环境。",
		icon: "simple-icons:linux",
		category: "os",
		level: "beginner",
		experience: { hours: 5 },
	},
	{
		id: "3d-modeling",
		name: "3D建模",
		description: "绘制零件草图，建立三维模型，检查尺寸和装配关系。",
		icon: "material-symbols:view-in-ar-rounded",
		category: "design",
		level: "intermediate",
		experience: { months: 2 },
	},
	{
		id: "hardware-design",
		name: "硬件设计",
		description: "根据电路需求选择元器件，绘制原理图并进行 PCB 布局布线。",
		icon: "material-symbols:developer-board-rounded",
		category: "design",
		level: "intermediate",
		experience: { months: 2 },
	},
];
