# evidence/

验收证据目录。由 `scripts/acceptance/*` 自动生成，**不要手工编辑**。

```
evidence/
└── m<N>_<name>/
    └── <YYYYmmdd-HHMM>/
        ├── summary.json
        ├── raw/
        ├── logs/
        └── figures/
```

规则：

- 每个 `summary.json` 必须包含 `result`、`metrics`、`thresholds`、`git_commit`。
- 报告与 `docs/05-status.md` 引用证据时必须写相对路径。
- 失败运行的证据同样保留，不得删除。
- 大日志只保留摘要与关键片段，完整日志放 `logs/`（不入库）。
