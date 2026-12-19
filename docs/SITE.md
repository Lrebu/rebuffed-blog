# rebuffed blog 维护说明

## 写作与预览

使用 Node.js 24 和 pnpm 10.22.0。首次安装运行 `pnpm install --frozen-lockfile`。
用 `pnpm new-post my-note` 建立 Markdown 文件，`pnpm dev` 开发预览。未准备公开的文章请设置 `draft: true`。
开发环境显示草稿，搜索使用示例数据。实际全文搜索和字体子集需在生产构建后检查。

```sh
pnpm check
pnpm build
pnpm verify-site
pnpm preview
```

构建输出位于 `dist/`。检查脚本会核对文章路径、旧链接、站点地图、搜索索引、横幅和站内资源。
GitHub Actions 使用同一套命令。Vercel 的安装和构建命令见 `vercel.json`。
保留文章文件名可以让旧网址继续跳转到新 `alias`。若修改已对外发布的别名，记得另行保留旧别名的跳转规则。

## 图片与外部服务

- 在 `src/config.ts` 的 `bannerImages` 中设置横幅和全屏壁纸。原图位于 `originals/`，替换同名原图后运行 `pnpm optimize-banners`，将生成的 WebP 和原图一起提交。新增图片时同步更新转换脚本和配置。
- `services` 管理 Google Tag Manager、Clarity、Umami 和远程图标，默认关闭。常用交互图标随站点打包。启用包含额外图标的可选页面时，可以开启 `remoteIcons`。
- `musicPlayerConfig.enable` 控制音乐。在线模式在用户首次展开播放器时才请求歌单。切到 `local` 后重新构建可发布本地音乐。
- `featurePages` 管理可选页面，导航会隐藏已关闭页面和空菜单。关闭相册、本地音乐或看板娘时，仅从生产产物剔除相应的内置示例资源。项目里的源文件保留。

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
