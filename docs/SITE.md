# rebuffed blog 维护说明

## 写作与预览

使用 Node.js 26.13.0 和 pnpm 11.28.2。首次安装运行 `pnpm install --frozen-lockfile`。
用 `pnpm new-post my-note` 建立 Markdown 文件，`pnpm dev` 开发预览。未准备公开的文章请设置 `draft: true`。
开发环境显示草稿，搜索使用示例数据。实际全文搜索和字体子集需在生产构建后检查。

```sh
pnpm check
pnpm build
pnpm verify-site
pnpm preview
```

构建输出位于 `dist/`。检查脚本会核对文章路径、旧链接、站点地图、搜索索引、横幅和站内资源。
GitHub Actions 使用同一套命令。Vercel 项目选 Node.js 26.x，安装和构建命令见 `vercel.json`。
保留文章文件名可以让旧网址继续跳转到新 `alias`。若修改已对外发布的别名，记得另行保留旧别名的跳转规则。

## Shirone 设置

本站使用 [Shirone 源码模式](https://docs.shirone.mysqil.com/guide/get-started/)。默认语言为简体中文，时区为上海。文章仍在 `src/content/posts/`，保留原来的文件名、别名和相对图片路径。

| 修改内容 | 文件 |
| --- | --- |
| 域名、语言、建站日期、横幅和轮播文字 | `src/config/siteConfig.ts` |
| 头像、个人简介和外部链接 | `src/config/profileConfig.ts`、`src/config/navBarConfig.ts` |
| 公告、关于页 | `src/config/announcementConfig.ts`、`src/content/spec/about.md` |
| 技能分类、评级和经验 | `src/config/skillsConfig.ts`、`src/data/skills.ts` |
| 侧栏、按需加载的网易云歌单 | `src/config/sidebarConfig.ts`、`src/config/musicConfig.ts` |
| 评论与统计开关 | `src/config/commentConfig.ts`、`src/config/umamiConfig.ts` |

- 技能等级可用 `beginner`、`intermediate`、`advanced`、`expert`。使用经验可按年、月、小时分别填写，例如 `experience: { months: 5, hours: 30 }`。未填或为零的单位会自动隐藏。
- 横幅原图在 `originals/`，替换后运行 `pnpm optimize-banners`。启用其他页面前先将对应示例数据和图片替换为自己的内容。
- 音乐播放器仅在交互后请求网易云歌单。使用 Shirone 默认的 Meting 服务（api.injahow.cn），可在 `src/config/musicConfig.ts` 中改用其他服务或关闭播放器。
- 文章设置 `encrypted: true` 时必须提供密码。源文件包含正文和密码，保密内容应放在私有仓库。公开发布的目录仅限 `dist/`。
- 继续使用原站的内容仓库变量及同步命令。独立内容仓中的 `data/` 文件需符合 Shirone 的类型定义。

## 独立内容仓库

默认使用 `src/content/`。可在项目根目录的 `.env` 中设置以下变量。

```dotenv
ENABLE_CONTENT_SYNC=true
CONTENT_DIR=./content
# CONTENT_REPO_URL=https://github.com/owner/blog-content.git
```

- 使用已有本地目录时只填前两项。配置仓库地址后，首次同步会克隆，后续只允许快进更新。可用 `pnpm sync-content` 单独执行同步和检查。
- 目录必须包含 `posts/`。构建仅使用该目录的文章。`spec/`、`data/`、`images/` 为可选项，同名文件会覆盖临时副本中的默认内容。请只使用可信的内容仓库，`data/` 可以包含构建时运行的代码。
- `pnpm new-post` 会写入当前模式的文章目录。独立模式下开发服务器通过目录链接读取文章，修改主题或其他数据后请重启开发服务器。
- `pnpm check`、`pnpm dev` 和 `pnpm build` 会在独立模式下创建临时工作目录。同步失败时停止，原始文章不会被替换。设置 `ENABLE_CONTENT_SYNC=false` 后重启可恢复本地模式。
- 在 GitHub 仓库设置同名 Actions 变量 `ENABLE_CONTENT_SYNC=true` 和 Secret `CONTENT_REPO_URL` 后，主分支构建使用独立内容。工作流已支持 `content-updated` 事件。
