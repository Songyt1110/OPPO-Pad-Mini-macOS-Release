# Android 与 macOS 一键互切

- **Android → macOS**：点「切到 macOS」App 或快捷设置磁贴，倒数 3 秒后重启进 macOS，不用按音量键。
- **macOS → Android**：用上游控制中心里的重启按钮，或执行 `sudo sysctl -w kern.opd2515_reboot_gbl=2`。
- **普通开机**进 macOS；在 Android 里普通重启仍回 Android。

## 原理

GBL 按 `ENTRIES.CFG` 的顺序启动。第一项 `SWITCH.EFI` 读上次的重启原因，再决定启动 macOS 还是直接返回；返回后 GBL 启动 Android。

| 重启原因 | 谁写的 | 结果 |
|---|---|---|
| `0x03` | App 执行的 `reboot rtc` | macOS |
| `0x3e` | Android 普通重启、macOS 的「切换系统」 | Android |
| `0x3d` | macOS 的「GBL Fastboot」 | Android |
| 无 | 普通开机 | macOS；关机充电时进 Android |
| 其他或读不到 | recovery、bootloader 等 | Android |

它不写存储，任何异常都回到 Android。

## 前提

已按上游 `docs/DUALBOOT_GUIDE.md` 装好双系统（有 `unixnu_esp` 分区），Android 有 root（KernelSU）。
只在 ColorOS `16.0.8.310(CN01)` 上试过；其他版本的重启原因可能不同。

## 编译

```bash
LLVM_MINGW=/path/to/llvm-mingw/bin bash efi/build.sh
ANDROID_SDK=/path/to/sdk JAVA_HOME=/path/to/jdk bash app/build.sh
# 可选：在模拟器里检查每一种判断
cd efi && EDK2=/path/to/edk2 python3 test_switch.py
```

## 安装

先备份启动分区，并把备份拷到电脑上：

```bash
adb shell "su -c 'dd if=/dev/block/by-name/unixnu_esp of=/sdcard/unixnu_esp.img bs=4M'"
adb pull /sdcard/unixnu_esp.img
```

再安装：

```bash
adb shell mkdir -p /data/local/tmp/sw
adb push efi/out/SWITCH.EFI efi/out/ENTRIES.CFG efi/out/SHA256SUMS install_switch.sh /data/local/tmp/sw/
adb shell "su -c 'sh /data/local/tmp/sw/install_switch.sh check'"
adb shell "su -c 'sh /data/local/tmp/sw/install_switch.sh install'"
adb install app/build/SwitchToMacOS.apk
```

`ENTRIES.CFG` 会被整个换掉；如果你的启动列表里有别的项目，先把它们加进 `efi/ENTRIES.CFG`。第一次点 App 时在 KernelSU 里允许 root。

撤销：把 `/data/local/tmp/sw/ENTRIES.before` 放回启动分区根目录的 `ENTRIES.CFG`，再删掉 `EFI/SWITCH`。

`SWITCH.EFI` 和 App 已在真机上用过多次。`install_switch.sh` 是整理过的版本，只在启动分区的副本上跑过；真机上用的是写死校验值的旧版。

## `test_slot.sh`

从 Android 写入或撤销测试槽 `kernel-next.macho*`，不动稳定槽。macOS 起不来时用它换测试内核。
需要的文件写在脚本开头；这一版同样只在分区副本上跑过。
