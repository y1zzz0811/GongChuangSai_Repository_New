# 树莓派视觉 · 2026-11-29

在树莓派的 Thonny Shell 中按需选择一个入口。

| 命令 | 用途 |
| --- | --- |
| `%Run /home/string/Documents/old.py` | 无轨迹版，按 C6.59 格式与主控通信。 |
| `%Run /home/string/Documents/c666.py` | C6.66 无轨迹版，支持按颜色请求 TOP。 |
| `%Run /home/string/Documents/ground.py` | 使用相机 2（`/dev/video2`）预览地面顶面识别。 |

相机 2 使用 11 月 29 日的标定，分辨率为 800×600，夹爪零点为 `(424, 282)`。

`old.py` 的 TOP 单帧上限为 2500 ms，TOP 和 RAW 的整组帧龄上限均为 6000 ms。静态 RAW 采样单帧上限为 1000 ms，回包时最新帧上限为 900 ms。若主控仍使用 C6.59 原有上限，TOP 超过 3000 ms 或 RAW 超过 1500 ms 的回包仍会被拒收。
