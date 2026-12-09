# STM32 V8.31D 可恢复诊断版本

[诊断补丁](firmware-v831d.patch) 源自 2026-11-26 的实车诊断构建，基于正式源码提交 `785e1d8`。诊断版强制电机 PWM 为零，同时在车屏显示 D6、D7 的解析结果与车端回中累计 `N`、`MS`。它适合拆下 STM32 烧录后装回车上观察。

在独立工作树的仓库根目录执行以下命令，再用 Keil 打开其中的 `project/Gimbal_STLink.uvprojx`，编译 Gimbal STLink。

```powershell
git apply --ignore-space-change --check diagnostics/v831d/firmware-v831d.patch
git apply --ignore-space-change diagnostics/v831d/firmware-v831d.patch
```

[实车照片](../../assets/hardware/reference/tft-v831d-held.jpg) 显示 `D6:1 D7:1`、`N:000 MS:000`、`CAR:LEVEL`。正常松开为 `0/0`，单独按住 D6 为 `1/0`，单独按住 D7 为 `0/1`。核对 GND 与信号线分别接到开关的两组触点，先断电用万用表验证松开断开、按下导通，并检查焊锡桥。诊断通过后，用正式 V8.31 的干净工作树生成恢复固件，确认 BOOT0 为低电平并按原流程验证车轮方向与停车。
