# 追加边界回放语料

这三个场景是在冻结基线之后新增的边界验收，不属于
`baseline_20261202_1114` 的 19 个冻结场景。

- `invalid_period_hold`
- `endpoint_wait_timeout`
- `second_goal_after_cancel`

每个目录保存两次独立进程的 `run1.jsonl` / `run2.jsonl`。比较命令：

```bash
python3 tools/compare_replay.py .artifacts/replay/process1 \
  .artifacts/replay/process2 \
  --scenario invalid_period_hold \
  --scenario endpoint_wait_timeout \
  --scenario second_goal_after_cancel
```

冻结基线对照仍使用 `tools/compare_replay.py ... --require-all --baseline-only`，
只比较原 19 个场景；不得用追加语料覆盖旧基线。
