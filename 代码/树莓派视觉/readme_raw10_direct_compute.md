# raw10 直接计算优化版

2026-12-16。由原始 c667_a52_blue_raw10.py 及其 vision_a52_blue_raw10 完整目录直接派生。

## 启动

在树莓派退出正在运行的视觉程序，然后在 Thonny Shell 输入：

```text
%Run /home/string/Documents/c667_raw10_direct_compute.py
```

部署时将启动文件和 backups/vision_raw10_direct_compute 完整目录一起复制到 /home/string/Documents。

## 计算改动

raw_pickup_axis_vision.py 将各候选的圆边评分合并为批处理，每批最多1500个微调候选。微调网格只生成一次，以减少重复数组分配与评分函数调用。

构建时逐文件比较原始raw10，活动模块目录中仅上述文件不同。route2_vision.py 与原始raw10逐字节一致。

## RAW回传

静态RAW使用两帧有效新图像。指定颜色时每轴两帧坐标差上限10 mm，无颜色时上限2 mm。请求、回包、标定、颜色规则及其他判定条件继承原始raw10。

本版已经通过语法检查。此前同类批处理在三张均未检出候选的保存图片上测得约14%的单帧耗时下降；该结果不代表本版现场抓取速度，仍需成功目标及实机回包对照验证。
