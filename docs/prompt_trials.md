# 提示词包长度实测

还没有实测，做法见文末。

| 类别 | 模型（版本） | 日期 | 上限 | 实际字符数 | 收下全文 | 取出 TOML | 格式类错误 | 全部错误 | TODO | 结论 |
|---|---|---|---|---|---|---|---|---|---|---|

## 做法

每个模型：新开对话，把提示词包全文贴进去发送，不加别的话；完整回复存成文件，再评估。三条命令（`<工作文件夹>` 是已经导出过网格的工作文件夹）：

```sh
python3 tools/prompt_trial.py fixed
python3 tools/prompt_trial.py make --work <工作文件夹> --limit 60000 --out prompt_60000.md
python3 tools/prompt_trial.py eval 回复.txt --work <工作文件夹> [--rejected]
```
