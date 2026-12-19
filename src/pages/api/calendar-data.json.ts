import { getListedPostsList } from "@utils/content-utils";
import { formatDateToYYYYMMDD } from "@utils/date-utils";

// 兼容先前版本的日历订阅地址。
export async function GET(): Promise<Response> {
	const posts = await getListedPostsList();
	return Response.json(
		posts.map((post) => ({
			id: post.slug,
			url: post.url,
			title: post.data.title,
			date: formatDateToYYYYMMDD(post.data.published),
		})),
	);
}
