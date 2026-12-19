import sharp from "sharp";
import { join } from "node:path";

await sharp("public/assets/home/home.png")
	.resize(84, 84, { fit: "inside" })
	.webp({ quality: 85 })
	.toFile("public/assets/home/nav.webp");

for (const device of ["desktop", "mobile"]) {
	const files = device === "desktop"
		? ["1.jpg", "1.png", "2.png", "3.png", "4.png"]
		: ["1.jpg", "2.jpg", "3.jpg", "4.jpg", "5.jpg", "6.jpg"];
	const folder = device + "-banner";
	for (const [i, file] of files.entries()) {
		await sharp(join("originals", folder, file))
			.rotate()
			.resize({ width: device === "desktop" ? 1920 : 960, withoutEnlargement: true })
			.webp({ quality: 82 })
			.toFile(join("public/assets", folder, (i + 1) + ".webp"));
	}
}
