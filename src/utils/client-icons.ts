import Icon, { addIcon, type IconifyIcon } from "@iconify/svelte";

declare const __LOCAL_ICONS__: Record<string, IconifyIcon>;
for (const [name, data] of Object.entries(__LOCAL_ICONS__)) addIcon(name, data);

export default Icon;
