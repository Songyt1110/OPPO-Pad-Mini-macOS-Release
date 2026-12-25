# 本分支说明（个人 fork，开发中）

基线：`GuangYiDing/OPPO-Pad-Mini-macOS-Release` 的 `main` @ `a801d57`。设备：OPD2515，ColorOS `16.0.8.310(CN01)`，Android `_b` 槽，
macOS 跑在 ESP 的 `next` 测试槽。作者的稳定版请用上游仓库；这里的改动会拆成单一主题的 PR 再提交给上游。

**不含**：固件、内核成品、Apple 或 OPPO 的文件、签名密钥。GPU 驱动（NativeMetal）在另一个仓库，不在这里。

## 改了什么

| 方面 | 内容 | 状态 |
|---|---|---|
| 深度睡眠 | 关 GPU、PCIe、显示、UFS、Wi-Fi、蓝牙并在唤醒时恢复；电源键、闹钟、插充电器唤醒；`opd-sleepd` 自动睡眠 | 真机多次睡眠唤醒通过；整夜未测；翻盖唤醒未测 |
| 自动恢复 | 看门狗在内核停住时重启；Boot Guard 清醒满 180 秒才算启动成功，连续两次失败回稳定槽 | 真机通过 |
| 存储 | 免拷贝传输、并行读写、写加速、控制器复位后重发 | 真机校验通过；长时间压力未测 |
| CPU 和散热 | 省电 / 原厂 / 满血三种模式，跟随 macOS 的能耗模式；温度墙和自有过热关机可调。130 °C 硬件断电和电池 70 °C 关机保留 | 模式已测；部分可调项未测 |
| 充电 | 按原厂规则选曲线，支持 UFCS，插入后马上显示充电，接口温度保护 | 部分真机通过；PD 9 V / PPS 未测，第一次用请看着 |
| 内存 | 释放 Android 保留但 macOS 用得上的区域（启动参数 `memory-outside=2`），macOS 可用 11.39 GiB | 真机通过；长时间未测 |
| GPU 内核侧 | 任务卡死后自动恢复，只影响出错的程序 | 恢复已测；新的部分只有主机测试 |
| 显示 | 静止画面降到 60 Hz、夜览、色温、额外调暗 | 夜览已测；闪烁需要人眼确认 |
| 视频 | 编码器修复、HEVC Main10 / HDR10、隔行片源改走软件解码 | 常见格式真机通过；新内核上未复测 |
| 音频、蓝牙、Wi-Fi | 左右声道、锁屏时 `audiomxd` 空转、蓝牙卡死复位、Wi-Fi 省电延迟 | 部分真机通过 |
| 控制中心 | 页面「性能与硬件」、菜单栏快速切换、`opd-tuned` 保存设置 | 真机可用 |
| 相机对焦、手写笔、密钥库新调用 | 相机对焦和密钥库新调用默认关 | 只有主机测试 |
| [`android-switch/`](android-switch/README.md) | Android 与 macOS 一键互切 | 真机通过 |
| [`linux-build/`](linux-build/README.md) | 在 Linux / WSL 上编译内核所需的子仓补丁 | 本分支的内核就是这样编的 |

`tools/tablet/` 里的小工具各有自己的 `install.sh`。新内核先放测试槽，不要直接换掉稳定槽。

## 来源

基于 GuangYiDing 和 UniXNU 的项目。合入了 Kogeki（上游 PR #46、#55）、459217974（#119、#121）和 Miaojj（#123）的提交，并参考了
`yzddmr6/onepluspad-2pro-macos` 等移植；各处来源写在提交说明、源码注释和 `NOTICE`、`THIRD_PARTY_NOTICES.md` 里。
