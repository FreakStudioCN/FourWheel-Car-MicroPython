# MicroPython 四驱小车

2026 年 12 月 16 日，四驱小车完成整机装配。ESP32-C3 搭配 V2.0 电机驱动板，在 6 V 供电下完成了前进、后退、向左和向右行进转弯，每个成功动作持续约 2 秒。原地转向尚未跑通。

## 实机演示

- [前进、后退和左转，约 17 秒](https://raw.githubusercontent.com/FreakStudioCN/FourWheel-Car-MicroPython/main/videos/car-drive.mp4) · 直行时四轮目标均为 60 RPM。左转时左侧 45 RPM、右侧 80 RPM。片尾首次右转时右侧两轮几乎没有计数，程序提前停机。
- [右转单独补测，约 7 秒](https://raw.githubusercontent.com/FreakStudioCN/FourWheel-Car-MicroPython/main/videos/car-right-turn.mp4) · 左右目标轮速从 80、45 RPM 调至 90、60 RPM 后，四轮都有反馈，完成右转并停机。

两段录像均为静音版。[car_demo.py](car_demo.py) 使用补测成功的右转参数。四项动作分次完成，整理后的程序尚未在实车上从头到尾连跑。

## 编码器与调速

ESP32-C3 使用软件中断计数。实测计数与逻辑分析仪采集结果存在偏差，四轮同时运行时可能漏计，影响速度反馈。低速起步时也出现过个别车轮没有有效反馈的情况，原因尚未确认。

另一次四轮悬空测试沿用原 PID 参数，在 6 V、120 RPM 下，XIAO ESP32-S3 配合四路 PCNT 硬件计数，相比 C3 的稳态轮速差降低约 82%，转速波动降低约 74%。这两项数据衡量轮速表现。S3 的实际漏计率尚未独立测量，起步先后和转速超调仍需改善。
