# evidence

本目录保存验收证据。当前版本证据在 `evidence/v<version>/`；历史证据在 `evidence/archive/`。

## 结构

```text
evidence/
├── v<version>/
│   └── <case>/
│       └── <YYYYmmdd-HHMM>/
│           ├── summary.json
│           ├── mission.json
│           ├── README.md
│           ├── truth_vs_loc.csv
│           └── params/
└── archive/
```

## 规则

- `summary.json` 至少包含 `result`、`metrics`、`thresholds`、`git_commit`。
- 失败运行也保留；不得手改证据。
- 只提交关键证据文件；大体积 raw 日志放 `logs/`，不入库。
- 证据路径在当前版本 `plan.md` 或 `docs/project/STATUS.md` 中引用。
- `evidence/archive/` 只作历史参考，不作为当前验收。
