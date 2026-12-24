# OPD2515 分层验证架构与全场景路由手册（Verification Architecture）

> 本文档定义 OPPO Pad Mini (OPD2515) macOS 项目的 **L0 → L4 五层验证漏斗** 与 **A–J 十大研发场景标准验证路由**，旨在把 80%+ 的高频试错留在 Apple Silicon Mac 宿主机秒级完成，同时将不可替代的物理真机验证全面零重启化、复合化与无人值守化。

---

## 1. 五层验证漏斗总览（L0 → L4）

| 层级 | 运行位置 | 单次耗时 | 核心工具 | 拦截目标 |
|---|---|---|---|---|
| **L0 宿主机秒级真值层** | Mac 宿主机 | **< 2 秒** | `preflight_audit.py --public --gate-c-only`、`run_fw_replay_matrix.py`、`calibrate_thermal_model.py`、`audit_oppo_dts_specs.py`、`power_thermal_sim_host_test` | 协议/算法、生产 `Opd2515Firmware.c` + `.310`/`.500` 真固件加载、12ms RC 热-功-频闭环仿真、DTS/生产/L0 硬件规格与 GPL 边界校验 |
| **L1 宿主机双沙箱层** | Mac（`tart` VM + HVF/QEMU） | **15–60 秒** | `scripts/vm_sandbox.py`、`scripts/test_xnu_hvf.py` | 锁屏/AuthDB/随行 App/OTA（2 秒 APFS 快照回滚）；XNU 4K/DarwinBoot/Prelink/Root（HVF+GDB） |
| **L2 真机零重启热层** | 平板（USB-C SSH / 串口） | **5–30 秒** | `scripts/hot_deploy.py`、`scripts/sweep_power_matrix.py` | 随行 App `L-21` 原子热更+`lsof`+读屏；单次开机带热平衡门控的调频/温控参数矩阵 |
| **L3 真机无人值守 HIL 队列** | 平板（0 按键后台） | **2–5 分钟** | `scripts/probe_suite.py`、`scripts/dev_cycle.sh --suite --autoreset`、`scripts/hil_queue.py` | 单次开机复合探针套件、多 Worktree/AI 分支自动排队、看门狗 `opd-autoreset` 死锁自愈 |
| **L4 夜间物理回归层** | 平板（夜间自动） | **30–180 分钟** | `scripts/nightly_thermal_battery.py`、`scripts/bench_stage7.sh`、`scripts/daily_workload.py` | `chg_suspend` 不断线净放电、30–50 轮深睡/唤醒、3 项烤机对齐原厂 ColorOS、劣化自动 E2 归因 |

---

## 2. 一键场景自动路由（`scripts/verify_scenario.py`）

开工或提交 PR 前，先自动识别改动命中的场景并运行全部 L0 离线验证：

```bash
# 查看全部 A-J 十大场景与 L0-L4 路由
python3 scripts/verify_scenario.py list

# 根据当前 git diff 自动判定需要跑哪些场景与 L3 复合套件
python3 scripts/verify_scenario.py detect --base main

# 一键执行指定场景（或全部 all-l0）的 L0 离线真值检查
python3 scripts/verify_scenario.py run A C D
python3 scripts/verify_scenario.py run all-l0
```

### 十大研发场景（A–J）标准路由表

| 编号 | 场景 | 主验证引擎（90% 迭代） | 真机收口（最后 10%） | 对应 L3 复合套件 |
|---|---|---|---|---|
| **A** | 驱动状态机 & `.310`/`.500` 多固件兼容 | **L0**：`run_fw_replay_matrix.py`（编译生产 `Opd2515Firmware.c` + 喂真 `.500` 分区 & 双槽故障注入） | **L3**：`hil_queue enqueue --suite net` | `net` |
| **B** | 通用 XNU 4K / DarwinBoot / Prelink / Root / ABI | **L1**：`test_xnu_hvf.py audit` + `run-hvf`（Apple Silicon HVF + GDB） | **L3**：`hil_queue enqueue --suite kernel_smoke --autoreset 300` | `kernel_smoke` |
| **C** | 随行 App / UI / 锁屏 AuthDB / OTA | **L1**：`vm_sandbox.py`（`tart` 2 秒快照回滚 + `OPD_UNLOCK_MOCK_HID_PATH`） | **L2**：`hot_deploy.py <App> --bundle <path> --shot` | `display_ui` |
| **D** | 性能释放 & 温控权衡（对齐原厂 ColorOS） | **L0**：`calibrate_thermal_model.py` + `power_thermal_sim_host_test`（1 秒跑 180s/210s 工况） | **L2** `sweep_power_matrix.py` + **L4** `nightly_thermal_battery.py` | `power` |
| **E** | 待机续航 / 深度睡眠（C4/CL5/SS3/真息屏） | **L0**：LPM/Power 协议单测 + **L2** 热开关验证 | **L4**：`nightly_thermal_battery.py --sleep-cycles 30`（`chg_suspend` 净放电 + 自动 E2） | `power` |
| **F** | 新硬件 Bring-Up / SMMU / 闭源固件 RCA | 优先查本地 `capture/oppo-kernel/`（OPPO 官方 SM8845P DTS & 外设驱动源码，见 `DEV_WORKFLOW.md §5.1`）+ `audit_oppo_dts_specs.py`，辅以 `fw_cache.py` / `ko_decompile_cache.py` / `diff_runtime_trace.py` | **L3** 探针二分 + 严格 `opd2515-rca` E2/E3 门禁 | `smoke` |
| **G** | 多分支/多 Agent 并行回归 & 发版总门禁 | 各分支各自过 **L0 + L1** | **L3**：`hil_queue enqueue --suite full --autoreset 600` | `full` |
| **H** | 媒体子系统：Iris VPU 视频 / Camera ISP / Audio | **L0**：Gate C（`iris_session_host_test`、`iris_media_host_test`、`video`/`camera`/`flash`） | **L3**：`media` 套件（严格遵守 `L-19` 不中断活跃音频流） | `media` |
| **I** | 外设连接：USB-C / DP Alt Mode / FastChg / Pen | **L0**：Gate C（`usb`/`dp`/`aux`/`fastchg`/`penchg`/`stylus`） | **L3**：`peripherals` 套件 | `peripherals` |
| **J** | 构建链路 / OTA 自建 / `.pins` / 许可证与卫生门禁 | **L0**：`check_pr_hygiene.py` + `check_pr_policy.py` + 全部 Python 单测 | **L3**：`smoke` | `smoke` |

---

## 3. 各层高频命令速查

### L0：宿主机真固件回放 & 2 阶 RC 热-功仿真
```bash
# 1) 编译生产 Opd2515Firmware.c + FatVolume.c + QcomMdt.c，跑合成双槽故障注入 + 本地 .500 真分区镜像
python3 scripts/run_fw_replay_matrix.py --require-local

# 2) 用 capture/android-bench/ 拟合真实 2 阶 RC 热模型，并用 Gate C 跑 12ms 闭环数字孪生仿真
python3 scripts/calibrate_thermal_model.py
python3 scripts/audit_oppo_dts_specs.py          # 核验生产/L0 GPU OPP 规格一致性，并可选对照本地 live.dts / capture/oppo-kernel/
python3 scripts/preflight_audit.py --public --gate-c-only --no-cache
```

### L1：Apple Silicon macOS VM 快照沙箱 & HVF 内核验证
```bash
# 1) 查看本机 tart 与已缓存 macOS 基础镜像
python3 scripts/vm_sandbox.py status
python3 scripts/vm_sandbox.py init --name opd2515-sandbox --snap clean
python3 scripts/vm_sandbox.py unlock-plan               # 锁屏 AuthDB + OPD_UNLOCK_MOCK_HID_PATH 测试步骤
python3 scripts/vm_sandbox.py restore opd2515-sandbox clean   # 2 秒回滚干净快照

# 2) XNU 4K 离线补丁与 HVF+GDB 状态检查
python3 scripts/test_xnu_hvf.py status
python3 scripts/test_xnu_hvf.py audit
```

### L2：零重启随行 App 热部署 & 热平衡参数矩阵
```bash
# 1) 5 秒 L-21 原子热更 + lsof 防 .app.old 幽灵 inode + 读屏留证（只读体检用 --verify-only）
python3 scripts/hot_deploy.py OPDTouchControl --verify-only --shot
python3 scripts/hot_deploy.py OPDTouchControl --bundle /path/to/OPDTouchControl.app --shot

# 2) 单次开机扫多组运行时功耗/温控配置（每组前自动等 tsens<=38C & shell<=34C）
python3 scripts/sweep_power_matrix.py --cool-tsens-c 38 --cool-shell-c 34 --duration 20
```

### L3：单次开机复合套件 + 后台无人值守 HIL 队列
```bash
# 1) 查看 8 套内置复合探针套件
python3 scripts/probe_suite.py list

# 2) 单次开机跑复合套件（并可选注入测试专用看门狗兜底 opd-autoreset，默认 OFF）
bash scripts/dev_cycle.sh --suite smoke --autoreset 300 --dry-run

# 3) 多 worktree 无人值守投递到后台 HIL 队列（自动抢 device_lease.py 并产出 REPORT.md）
python3 scripts/hil_queue.py enqueue --kind dev_cycle --suite smoke --autoreset 300 --tag my-pr
python3 scripts/hil_queue.py enqueue --kind hot_deploy --app OPDTouchControl --verify-only --priority 10
python3 scripts/hil_queue.py worker --drain
python3 scripts/hil_queue.py list
```

### L4：夜间续航 / 深睡 / 原厂对标回归
```bash
# 夜间自动跑 30 轮 chg_suspend 净放电深睡唤醒 + Stage 7 基线采集 + 原厂基线表输出 + 劣化自动 E2 采集
python3 scripts/nightly_thermal_battery.py --sleep-cycles 30 --sleep-dur 20
```

---

## 4. 防“假绿”五条硬红线

1. **绝不测抄写副本**：L0 回放与热仿真必须直接编译/包含生产源码（ASan+UBSan）。
2. **输入必须来自真值且严守 GPL 隔离**：固件回放吃真实 `.310`/`.500` 分区；热模型拟合自 `capture/android-bench/` 实测曲线；硬件规格向量可用本地 `capture/live.dts` / `capture/oppo-kernel/` 经 `audit_oppo_dts_specs.py` 只读交叉核对，同时由 `check_pr_hygiene.py` 与 `test_license_compliance.py` 强制拦截原厂仓误入库或 GPL 代码污染非 GPL 源码树。
3. **Act vs Assert 严格分离**：L1 VM 与 L2/L3 UI 测试动作走真实系统入口，调试后门仅用于只读断言。
4. **物理测试锁死前置条件**：性能/功耗/温控对比必过热平衡冷却门控 + `daily_workload.py diff --strict`。
5. **Opt-in 安全默认**：`opd-autoreset` 永远默认 OFF（严禁写入 `board/opd2515/board.toml`），`OPD_UNLOCK_MOCK_HID_PATH` 未设置时对实机零影响。
