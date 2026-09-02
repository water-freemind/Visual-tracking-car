# K230 视觉子项目

本目录保存比赛用 K230 视觉程序。程序使用 Maix/K230 Python API 采集摄像头图像，完成赛道循迹、环岛识别、圈数/卡片识别，并通过串口向 STM32 电控端发送状态和误差。

## 文件说明

- `three_scanning_lines.py`：三线扫描版本，原仓库说明中标记为正式比赛版本候选。
- `5.01.py`、`circle*.py`：多线、环岛及参数调试版本。
- `mean_weight.py`、`ruduce_the_num_of_scan_lines2.0.py`：算法实验版本。
- `DETECT.py`、`1.0.py`、`main .py`：早期或辅助程序，使用前需确认入口和硬件 API。
- `995.bmp`：视觉调试图片。

## 使用前确认

1. 确认 K230 固件、摄像头、显示屏和 UART 引脚配置。
2. 在实际赛道光照下重新确认二值化阈值、ROI 和扫描线位置。
3. 只选择一个稳定版本作为比赛入口，并在总 README 中记录文件名。
4. 用串口抓包确认发送字段与 [`../docs/communication_protocol.md`](../docs/communication_protocol.md) 一致。

## 注意事项

该目录保留了多个历史实验版本，文件名中的版本号不等于经过完整实车验证。不要同时运行多个入口，也不要在未确认输出协议的情况下更改 `protocol.send(...)` 参数顺序。
