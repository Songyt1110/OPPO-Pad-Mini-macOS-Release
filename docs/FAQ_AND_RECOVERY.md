# 🛡️ 安全红线、已知限制、路线图与紧急恢复手册

---

## 一、绝对不可触碰的安全红线

1. **绝不盲刷底层引导分区**：严禁对 `boot_a`、`abl_*`、`xbl_*`、`efisp`（`sde88`）、`persist` 执行 `fastboot flash` / `erase` / `format`。日常测试一律使用 `fastboot boot`（纯内存临时启动）。
2. **双系统 `unixnu_esp` 严禁设为 `EF00`**：在 LUN0（`sda`）上新建的 `p17 unixnu_esp` 必须为 **`0700` Microsoft Basic Data**，绝不可使用 `EF00`，否则会劫持 LUN4 原厂 `efisp`。
3. **保留原厂救砖通道**：永远保持 `/mnt/vendor/persist/efisp/ABL_normal.efi` 与按键进 GBL Fastboot 完整可用。

---

## 二、已知限制与后续进化路线图

虽然这台 8.8 寸掌上 macOS 已经具备极高的日常移动生产力可用度，但以下硬件能力仍在持续打磨推进中（按优先级排序）：

| 模块 | 当前状态 | 说明与规划 |
|---|---|---|
| **USB-C Host (xHCI)、DisplayPort 外接屏与有线音频** | ✅ 已完备 | 冷启默认保持 USB-C 串口 + `en1` 高速直连网卡并自动监听只读 UCSI 2.1 / AltMode PAN：插**有源 PD-IN / DP 扩展坞**时**免开 OTG 自动即插即用**拉起外接双屏（扩展/镜像、正反插自适应、息屏唤醒恢复）+ 扩展坞键鼠/U 盘 + DP 音频（ADSP `DISPLAY_PORT-RX-0`）+ PD 边充边用（零 5V 升压、无 10 分钟超时）；插**无源外设 / Type-C 耳机**（原生 `AppleUSBAudio`）时在 **OPPO Pad 控制中心** 开启 **USB-C OTG** 提供 5V 反向供电；拔线自动干净回退单屏、内置扬声器与串口/`en1` |
| **真深度休眠（`CL5/SS3` `< 800 mW`）与 DDR 动态调频** | 🟡 持续调优中 | `v0.2.5` 已默认开启 OLED 面板真休眠（`0x28/0x10` + 5-lane DSI ULPS，短时最低 `539 mW`）与锁屏节流；`v0.3.0` 已落盘 CPU/DDR 解耦调频（含 UFS 4.0 DDR QoS 护栏）、Wi-Fi STA PS 与 `CL5` 深睡底座，断充持续息屏已由早期 `2028 mW` 降至 **`1291–1550 mW`**；后续将继续推进完整 `s2idle/SS3` 压至 `< 800 mW` |
| **SuperVOOC v5 & 第三方 USB-PD/PPS 快充** | ✅ 已完备 | `v0.2.0` 已打通原厂 **SuperVOOC v5 67W 快充**（`WAS4783` + 双并联 `SC8547D`，默认 `opd-fastchg=61`），`v0.2.5`（PR #14）已补齐**第三方标准 USB-PD PPS 双电荷泵直充 + Fixed 9V/12V 降压回退**，均带 USB Host/OTG fail-closed 互锁与 **80% 充电上限滞回护电池** |
| **主动手写笔与磁吸无线笔充** | ✅ 已完备 | `v0.2.1` 已打通 **OPPO Pencil 3** 原生 Stylus HID（Goodix GT9966 压感/倾斜/手掌防误触 + 150 ms 笔优先 + 16× 亚像素 + 双模式单击镜像）与 **`MT5806@0x2b` 磁吸无线笔充**（100% 停充 / 80% 回充），配套 `OPDPenBridge-kit.tar.zst`（液态玻璃灵动岛 HUD + BLE 电量/双击侧键） |
| **前后摄像头（13MP + 8MP）与后置手电筒** | ✅ 已完备 | `v0.4.0` 已打通后置 4 档手电筒（`PM8550` SPMI + 五重安全护栏）与前置 8MP（`SC820CS`）/后置 13MP（`SC1320CS`）原生 `CMIOExtension` 30 fps 视频流（QuickTime / Chrome WebRTC 实测通过，配套 `OPDCamera-kit.tar.zst`） |
| **原生 AirPods 深度弹窗 / 企业级 802.1X Wi-Fi** | 🚧 持续完善 | 通用蓝牙耳机（A2DP AAC + HFP 16 kHz mSBC 通话麦）已完备；WPA2/WPA3-Personal 与 Tier-1「所有人」AirDrop 已完备 |
| **Xcode iOS Simulator（Cryptex 运行时）** | 暂不支持 | 当前 XNU 默认 `deny-exec` 列表包含 `/usr/libexec/cryptexd`（见 `0015-opd2515-awdl-allow-wifip2pd.patch`），因此依赖 Cryptex 挂载的 iOS Simulator 运行时（如 iOS 27.3 Simulator）会在 `simctl` 注册阶段卡住，请避免重复下载大体积 Simulator 镜像 |

> 注：经实机设备树与拆机核验，OPPO Pad Mini 硬件本体**不配备**振动马达、蜂窝基带、TF 卡槽、指纹传感器或 NFC，因此不在适配范围内。

---

## 三、常见问答（FAQ）

### Q0：为什么仓库不直接提供 `opd2515-macos-27.3-boot.img` 下载？单靠本地编出来的 `184 MiB` `boot.img` 就能启动 macOS 吗？
- **不分发预编译 `boot.img`**：为遵守开源许可证（`BSD-2-Clause-Patent`、`GPL-2.0-only`）与第三方版权合规规范，本仓库与 GitHub Releases 仅分发纯开源源码、EFI 与随行套件，请按 **[docs/BUILD_FROM_SOURCE.md](BUILD_FROM_SOURCE.md)** 在 Apple Silicon Mac（或个人私有 GitHub Actions `macos-26` Runner）本地构建 `out/opd2515-stage6b.img`。
- **单靠 `184 MiB` `boot.img` 也不能直接启动全新平板！** 它只包含 `UniXNU.efi`、`DarwinBoot.efi`、XNU 内核、OPD2515 硬件驱动、GPU 插件与 `19 MiB` 空白 Data 稀疏种子，**不含** Apple 版权所有的 `16.395 GiB` macOS 27.3 操作系统本体。
- 新机器必须按 **[docs/FIRST_TIME_INSTALL.md](FIRST_TIME_INSTALL.md)** 用 `scripts/build_shngroot.py` 从 Apple 官方 `26C5035r` IPSW 构建并校验 `16.395 GiB SHNGROOT v2` 写入 `p16 unixnu`，用 `scripts/extract_vendor_fw.sh --for-build` 提取本机固件，用 `scripts/prepare_runtime_inputs.py build-data-seed --gib <306|128|96>` 与 `build-gpu-and-trust` 准备好本地 `runtime/` 并编译 `out/opd2515-stage6b.img`，再执行首次 `bash scripts/boot_macos.sh --init-data` 初始化 `SHNGDATA` 持久层；已有旧版的存量用户则按 **[docs/UPGRADE_GUIDE.md](UPGRADE_GUIDE.md)** 3 秒导入旧 `p17` `runtime/` 或启用平板本机免电脑双槽 OTA（严禁 `--init-data`）。

### Q0.5：我没有物理 Mac（只有 Windows / Linux），怎么下载苹果 IPSW 并完成首次安装？
- **下载苹果 IPSW 与生成 `16.395 GiB SHNGROOT v2` 完全不需要 Mac**：
  - 确切文件名：`UniversalMac_27.3_26C5035r_Restore.ipsw`
  - Apple 官方公开直链：`https://updates.cdn-apple.com/2026FallSeed/53df7654-4865-4259-8dae-30177b76f104/UniversalMac_27.3_26C5035r_Restore.ipsw`
  - 在 Windows / Linux 安装 Python 3.11+ 与跨平台 `blacktop/ipsw` 后，直接运行 `python3 scripts/build_shngroot.py --out ./shngroot-opd2515-26C5035r.img --delete-aea` 即可本地下载、解密、校验并写入平板 `unixnu` 分区（无需云端中转 16.4 GiB 大文件）。
- **只有约 `184 MiB` 的 `out/opd2515-stage6b.img` 构建需要 macOS（一次性）**：
  - 将本仓库导入你自己的 **GitHub Private（私有）仓库**，上传从自己平板提取的 5 个构建期固件（约 `150 KiB`），手动运行内置工作流 **`.github/workflows/private-personal-build.yml`** 即可在 `macos-26` Runner 上自动产出约 `90–110 MiB` 的压缩启动镜像供自己下载（或按小时租用云 Mac / 借用朋友的 Mac）；详见 **[docs/FIRST_TIME_INSTALL.md · 没有物理 Mac 的 0→1 装机方案](FIRST_TIME_INSTALL.md#没有物理-mac-的-01-装机方案windows--linux-用户必读)**。
  - 一旦首次进入平板 macOS 27.3 并配置双系统与 `sudo opd-updater init-builder`，后续所有升级均可直接在平板本机完成，再也不需要 Mac！

### Q1：执行 `fastboot boot` 时一直卡在 `< waiting for any device >` 或报不支持？
- 本项目**仅支持 GBL Fastboot**，**不支持** Android 原厂 Fastboot（不要用 `adb reboot bootloader` 或「电源键 + 音量下键」）。
- 正确进入 GBL Fastboot 步骤：① 先关机；② **先按住「音量上键（Vol+）」不放，再按「电源键」开机**，看到 **`Entering Boot Menu`** 立刻松手等待 3 秒；③ 在 **`Boot Menu`** 中用音量键选 **`Enter Fastboot`** 按电源键确认；④ 待屏幕显示 **`FASTBOOT MODE`** 后再连接电脑。
- 更换一根支持数据的 USB-C 线（避免纯充电线），并先执行 `fastboot devices` 与 `fastboot getvar product`（必须输出 `canoe`）。

### Q2：屏幕卡死或需要强制重启进入 GBL Fastboot 怎么办？
- **优先软重启（如果串口或 SSH 在线）**：
  - USB-C 串口输入 `reboot gbl`（写入 `0x3d`，约 7 秒 0 按键直进 GBL Fastboot）、`reboot android`（写入 `0x3e`，0 按键直切原厂 Android 且不改写 BDS 默认项），或 `reboot`（重启至当前 BDS 默认系统）。
  - SSH 下可执行 `sysctl -w kern.opd2515_reboot_gbl=1`（直进 GBL `0x3d`）、`=2`（0 按键直切原厂 Android `0x3e`）或 `=3`（PSCI 普通重启至 BDS 默认项）。
- **物理按键兜底**：长按 **电源键 10 秒**强制断电，然后按住 **音量上键（Vol+）不放 + 按电源键开机** → 看到 **`Entering Boot Menu`** 松手等 3 秒 → 选 **`Enter Fastboot`** 按电源键进入 **`FASTBOOT MODE`**。

### Q3：如何切换显示缩放倍率或强制恢复 144 Hz / 横竖屏？
- 在原生 **系统设置 → 显示器** 中可直接选择 **`144 / 120 / 90 / 60 Hertz`** 与分辨率、`0°/90°/180°/270°` 旋转。
- 也可在菜单栏点击 `OPDTouchControl.app` 一键切换自动旋转、方向锁定与手动旋转。

### Q4：如果 `OPDUnlock` 触控锁屏遇到异常无法解锁怎么办？
- 在锁屏界面底部始终保留 **「使用系统密码」** 按钮，可一键退回 macOS 原生密码输入。
- 若需彻底恢复系统默认登录机制，通过 USB-C `en1` 或 Wi-Fi SSH 登录平板后执行：
  ```bash
  sudo bash /path/to/restore_authdb.sh
  ```
  1 秒内即可恢复 macOS 原生 `authorizationdb`。

### Q5：如何确认系统所有硬件均处于零错误健康态？
- 通过 USB-C 串口运行 `sys snap`，检查末尾 **`smmu_err=0`**、`cb3_fsr=0x400`、`cb0_fsr=0x0` 即代表全系统 SMMU 与显示/存储/GPU 零异常运行。

### Q6：安全更新路径与系统安全机制（SIP / AMFI / Sandbox / Secure Boot / FileVault / Keychain）现状如何？

本项目定位为面向非 Apple Silicon 硬件的开源实验性移植，**不具备原厂 Mac 的硬件级信任根（Apple SEP / CTRR / Secure Boot）**，安全边界如下表所示（建议据此评估设备适合存放的数据级别）：

| 安全维度 | 当前状态 | 事实依据与限制说明 |
|---|---|---|
| **Bootloader / 物理信任链** | 已解锁（非 Apple Secure Boot） | 需解锁 Android Bootloader 并配合 Root/GBL 引导，不存在 Apple iBoot/SEP 硬件签名链；物理接触设备可直接读写未加密分区。 |
| **内核只读保护（CTRR / KTRR）** | 不支持 | SM8845P 无 Apple CTRR 硬件，`board.toml` 显式设置 `kernel-ctrr-to-be-enabled = 0`；内核为开源自编译 `UniXNU` + OPD2515 驱动。 |
| **SIP（System Integrity Protection）** | 部分生效（ROSV 保护启用，无硬件信任根） | 系统卷受 `VerifiedRoot` 签名窗口只读映射（`wr=0`），`Sandbox rootless.conf` 规则有效（见 `L-16`）；但因引导链已解锁且支持自定义内核/boot-args，无法抵御具有底层/Root 权限的篡改。 |
| **AMFI / 代码签名** | 放宽（`cs-lazy=1` + 必要运行时 `text_fixups`） | 启用 `cs-lazy=1` 延迟校验，且通过 `DarwinBoot` `text_fixups` 对少量用户态系统库做了透明指令修补（如显示/Continuity 兼容）；`vmm-present = 1` 用于避免无 Apple PMGR/SEP 导致 AMFI panic。 |
| **macOS App Sandbox** | 基础机制运行 | 内核 Sandbox 策略正常加载，但受上述底层信任链与已解锁引导边界制约。 |
| **FileVault（全盘加密）** | 不支持 | 依赖 Apple SEP/硬件密钥与原生 Preboot 引导链，当前 `SHNGDATA` 持久层为未加密 APFS 卷。 |
| **Keychain / SEP 凭据** | 软件模拟（无硬件 SEP） | 通过 `AppleKeyStoreState` + `SoftwareAES` 提供基础会话/钥匙串兼容，无每用户硬件 SEP keybag（部分需要创建首个 SEP 凭据的流程受限，见 `#97`）。 |
| **macOS 安全更新路径** | 项目双槽 OTA / 源码重编 | 不支持直接走 Apple 系统设置「软件更新」在线升级；Apple 发布新版本后需等待上游 `UniXNU` 与本仓完成内核/offset/IPSW 适配，再通过双槽 OTA 或本地重编升级（无固定 SLA）。 |
| **高通 / OPPO 底层固件 CVE** | 随本机 ColorOS 版本固定 | 底层子系统固件（WPSS/ADSP/GPU/VPU 等）来自用户本机 ColorOS（如 `.310`/`.500`/`.501`）提取，且为保留解锁/引导链需关闭 Android 自动 OTA，因此底层固件安全补丁停留在所驻留的 ColorOS 版本。 |
| **源码可审计性与可复现性** | 内核/驱动/脚本全开源 + `.pins` 校验 | 本仓驱动、7 个配套 Fork 与随行工具均开源可审计；固件与苹果基线镜像通过精确 `(sha256, size)` `.pins` 白名单校验，用户可在本地独立复现构建。 |
