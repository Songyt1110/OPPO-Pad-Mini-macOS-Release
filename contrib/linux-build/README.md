# 在 Linux / WSL 上编译内核

上游在 Mac 上编译。用 Linux 时，下面几处子仓源码要先改。本分支的内核用这些补丁编译：

| 补丁 | 打在哪 | 版本 | 作用 |
|---|---|---|---|
| `UniXNU-scripts.patch` | `GuangYiDing/UniXNU` | `15ed6ae` | arm64e 目标、128 位除法 |
| `ArmCpu.patch` | `UniXNU/ArmCpu` | `7620b65` | 深度睡眠要用的轮询和等待接口（Mac 上编译也需要） |
| `RamBlock.patch` | `GuangYiDing/RamBlock` | `401f6ec` | 1 MB 分段（Mac 上编译也需要） |
| `XnuPrelink.patch` | `GuangYiDing/XnuPrelink` | `13de59f` | Linux 链接器漏掉的内核 ABI 位 |
| `clang.patch` | `llvm/llvm-project` | `58c46bae` | `__ptrauth` 的 `authenticates-null-values`；先打 UniXNU 自带的 `llvm-xnu-builtin-type.patch` |

`iig-wrap.py`：把工具链里的 `iig` 改名为 `iig.real`，再用它顶替，成员函数指针会重新签名。

```bash
git -C work/UniXNU apply "$PWD/contrib/linux-build/patches/UniXNU-scripts.patch"
git -C work/UniXNU/drivers/ArmCpu apply "$PWD/contrib/linux-build/patches/ArmCpu.patch"
git -C work/UniXNU/drivers/RamBlock apply "$PWD/contrib/linux-build/patches/RamBlock.patch"
git -C work/UniXNU/kits/XnuPrelink apply "$PWD/contrib/linux-build/patches/XnuPrelink.patch"
```

`scripts/setup_build.sh` 现在写的 UniXNU 版本是 `c7797ce`；本分支只在 `15ed6ae` 上编译和测试过。各补丁沿用所在仓库的许可证。
