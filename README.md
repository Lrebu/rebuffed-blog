# rebuffed blog

简体中文静态博客，记录电控、嵌入式开发、机器视觉与 Linux 的学习过程。

- 站点 https://blog.rebuffed.cloud/
- 主题 [Shirone 2.0.5](https://github.com/LyraVoid/Shirone/tree/fd376dc634e273bdd52f5953f62a77c0cd1aa967)，采用源码模式，使用 Astro 7 和 Svelte 5。
- [维护、写作与部署](docs/SITE.md) · [Shirone 官方文档](https://docs.shirone.mysqil.com/)

使用 Node.js 26.13.0、pnpm 11.28.2。首次运行如下。

```sh
pnpm install --frozen-lockfile
pnpm dev
```

提交前运行 `pnpm check`、`pnpm build` 和 `pnpm verify-site`。构建结果在 `dist/`，可用 `pnpm preview` 测试全文检索。

主题源码许可见 [LICENSE.Shirone](LICENSE.Shirone)。原项目许可保留在 [LICENSE](LICENSE) 和 [LICENSE.MIT](LICENSE.MIT)。文章默认使用 CC BY-NC-SA 4.0，另行标注的内容除外。
