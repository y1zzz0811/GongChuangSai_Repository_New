# RAW compute 停稳版（2026-12-16）

Thonny Shell 启动：

```text
%Run /home/string/Documents/c667_compute_stop.py
```

入口依赖同级的 backups/vision_raw_compute_stop 完整目录。此版本从 A52 备份派生，包含蓝色/浅蓝色区分、候选评分批处理和静态 RAW 停稳检查，使用 VQ/VR 协议。

静态 RAW 回包前要求至少三帧、首末跨度至少250 ms、任意两帧位置差不超过1 mm、拟合速度不超过3 mm/s。不通过时打印 RAW WAIT 并继续等待。新请求替换旧请求，成功后仅回包一次。

停稳阈值为试验初值，已通过语法检查，尚待真实转盘联调。候选评分优化在三张均未检出候选的历史照片上测得约14%的耗时下降，不能据此承诺实际回包提速。

部署时退出旧视觉实例，再将入口和依赖目录一起复制到 /home/string/Documents。
