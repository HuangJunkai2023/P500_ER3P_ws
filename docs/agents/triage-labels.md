# 任务分诊标签

| 标准角色 | 本地标签 | 含义 |
| --- | --- | --- |
| needs-triage | needs-triage | 等待评估 |
| needs-info | needs-info | 等待补充信息 |
| ready-for-agent | ready-for-agent | 规格充分，可由代理实施 |
| ready-for-human | ready-for-human | 需要人工实施 |
| wontfix | wontfix | 不予处理 |

分诊时，将对应标签写入任务的 `Status:` 字段。
任务完成后使用 `Status: resolved`，并记录完成结果与验证情况。
