# 本地任务管理

任务与规格使用中文 Markdown，存放于 `docs/tasks/`。

- 每项功能一个目录：`docs/tasks/<feature>/`。
- 规格：`spec.md`。
- 任务：`issues/<NN>-<slug>.md`，从 01 编号，每项任务独立成文件。
- 创建前检查已有规格和任务；同一事项更新原文件。
- 任务顶部记录 `Status:`，分诊标签见 `triage-labels.md`。
- 讨论记录追加至 `## Comments`。
- 发布任务表示创建或更新本地文件。
- 获取任务时按路径读取；仅提供编号且存在歧义时，先确定所属功能。

## Wayfinder 探索任务

- 探索地图：`docs/tasks/<effort>/map.md`，记录笔记、已作决策和待解问题。
- 子任务：`issues/<NN>-<slug>.md`。
- `Type:` 使用 research、prototype、grilling 或 task。
- 探索状态使用 open、claimed、resolved，与分诊标签区分。
- `Blocked by:` 列出依赖编号；所有依赖 resolved 后解除阻塞。
- 按编号选择 open 且无阻塞的任务，开始前保存为 claimed。
- 完成后在 `## Answer` 追加答案，设为 resolved，并将摘要及链接补入地图。
