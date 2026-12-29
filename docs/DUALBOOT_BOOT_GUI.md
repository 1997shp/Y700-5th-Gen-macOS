# Y700 五代 Android / macOS 双系统图形启动菜单（`BaldurBootGui.efi` + KernelSU 自动预置）

> 社区排查、脚本与补丁来源：[`fxxx23333/y700-gen5-macos-bugfixes`](https://github.com/fxxx23333/y700-gen5-macos-bugfixes)

适用设备：**联想拯救者 Y700 五代（`TB323FU` / `baldur`，高通 SM8850）**，已按 `MiaM1ku/Y700-5th-Gen-macOS` 配置好双系统与 `/data/adb/baldur-set-tries1`。

在 Android 开机完成后，KernelSU 模块为下一次开机预置一次菜单。要从 macOS 正常重启也能回到菜单，请在安装菜单后按下文启用 `baldur-menu=1`。

![BaldurBootGui 界面预览](../assets/screenshots/baldur-boot-gui-preview.png)

---

## 一、核心特性

1. **纯独立 AArch64 UEFI 图形界面（`BaldurBootGui.efi` v1.2，仅 12.8 KB）**：
   - 适配 Y700 五代 1904×3040 竖屏原生 GOP，自动按 `sm8750-rotate=3`（270° 顺时针）渲染 **3040×1904 横屏**界面；
   - **默认选中 Android**，带 **8 秒可视化倒计时进度条**，超时自动无感重启回安卓；任意方向键/音量键操作后暂停倒计时；
   - **按键操作**（通过 `BaldurButtonsDxe.efi` 实体按键驱动 + 任意 USB 键盘）：
     - `音量+` / `音量-`（或方向键）：切换选项（Android / macOS 27.3 / Shutdown），同时暂停倒计时；
     - `电源键`短按（或回车/空格）：确认进入选中项；
     - `音量+` 与 `音量-` 同时按（或 `Esc`）：**界面 180° 翻转**（方便平板反拿时观看）；
   - **内置 SM8850 USB30 OTG 冷启动修复**：选中 macOS 后自动通过 `EFI_DXE_SERVICES` / `EFI_CPU_ARCH_PROTOCOL` 安全映射 `0x00139000` 并校验 `AT S1E1R` / `PAR_EL1`，解除 `GCC_USB30_PRIM_GDSC` 折叠并开启 5 路 USB30 时钟，解决冷启动进 macOS 外接键鼠无响应的问题。
2. **KernelSU 自动预置模块（`dualboot_bootmenu`）**：
   - 每次进入安卓（ColorOS / ZUXOS）且 `sys.boot_completed=1` 稳定 8 秒后，自动以 `--dry` 安全门控检查 GPT 属性，并将 Slot B（`boot_b`）预置为 `tries=1, succ=0`；
   - **单次尝试与回退**：
     - 仅在 `ro.boot.slot_suffix == _a` 时预置。切槽会更新 GPT 属性，`boot_a` 分区内容保持原样；
     - 预置前必跑 `/data/adb/baldur-set-tries1 /dev/block/sde --dry`，校验失败立刻回滚活跃槽位到 Slot A；
     - 支持随时熔断关闭：在安卓端创建 `/data/adb/dualboot_bootmenu_disable` 即可停用自动预置；
     - B 槽的单次机会耗尽后，若尚未重新预置，下一次启动由固件回退到 Android。

---

## 二、目录结构

```text
tools/baldur-boot-gui/
├── BaldurBootGui.efi                  # 已编译并实机验证的 v1.2 二进制 (SHA-256: fffd6c77...)
├── deploy_dualboot_gui.sh             # 一键安装 / 卸载脚本（ADB，含 SHA-256 校验）
├── ksu_module/
│   └── dualboot_bootmenu/
│       ├── module.prop                # KernelSU 模块元数据
│       └── service.sh                 # 安卓开机自动预置 Slot B (tries=1) 守护脚本
└── src/
    ├── baldur_boot_gui.c              # 纯 C 零依赖 AArch64 UEFI 图形菜单 + USB30 冷启动源码
    └── coff2efi.py                    # 自定义 AArch64 COFF → PE32+ UEFI 链接器（零 DIR64 重定位）
```

---

## 三、一键安装与卸载

### 前置条件
- 平板已按 `MiaM1ku/Y700-5th-Gen-macOS` 刷好双系统（存在 `macos_esp` 分区且安卓端存在 `/data/adb/baldur-set-tries1`）；
- 平板当前处于**已 Root 的安卓系统（Slot A）**，已开启 USB 调试，并通过**长边 USB-C 口**连接电脑。

### 1. 一键安装（同时部署 `BaldurBootGui.efi` + 修改 `unixnu.toml` + 安装 KernelSU 模块并立即预置）
```bash
chmod +x tools/baldur-boot-gui/deploy_dualboot_gui.sh
./tools/baldur-boot-gui/deploy_dualboot_gui.sh install
```
安装完成后直接重启平板，即可看到双系统图形启动菜单！

### 可选：macOS 正常重启时再次显示菜单

使用包含此功能的配套内核和 Project（含 `baldur-osk` 及重启助手），先确认从 Android 重启能看到菜单。默认安装只启用 Android 端的自动预置。

1. 在 `macos_esp` 的 `EFI/UniXNU/unixnu.toml` 中找到 `id = "macos"` 的 `[[entry]]`。确认 `args` 包含 `data-persist=2`，在原字符串结束引号前追加一个空格和 `baldur-menu=1`，保留其余参数。按本项目打包器的限制，整串参数应短于 250 字节。
2. 从菜单进入 macOS。在终端运行 `ioreg -r -c NativeRamBlock -l | grep baldur-restart-menu`，显示 `enabled` 表示已注册重启通知。
3. 从苹果菜单选择「重新启动」，可以再次选择 Android 或 macOS。要直接进入 Android，使用控制中心的「重启到安卓」。

正常重启时，驱动等待 Data 同步成功，确认 B 槽仍在使用且 A 槽可回退，然后把 LUN 4 主、备 GPT 中 `boot_b` 的剩余尝试次数恢复为 1，核对写入结果。关机、强制重启、同步失败或写入前槽位检查失败时跳过续期。若在续期写入期间断电，下一次启动取决于固件读到的分区表状态。

要恢复 macOS 默认重启行为，从上述 `args` 中移除 `baldur-menu=1`，下次进入 macOS 生效。卸载菜单前也请移除此参数。下文的 Android 停用文件只控制 KernelSU 模块。

### 2. 查看 KernelSU 模块自动预置日志（可选）
```bash
adb shell "su -c 'cat /data/adb/dualboot_bootmenu.log'"
```
正常输出末尾为：`ARMED_OK: Next reboot/power-on will launch BaldurBootGui.efi (Android / macOS).`

### 3. 临时停用 Android 端自动预置（不卸载）
在安卓端执行：
```bash
adb shell "su -c 'touch /data/adb/dualboot_bootmenu_disable'"
```
恢复启用只需删除该文件：`rm -f /data/adb/dualboot_bootmenu_disable`。

### 4. 一键彻底卸载
```bash
./tools/baldur-boot-gui/deploy_dualboot_gui.sh uninstall
```
卸载后会删除 KernelSU 模块、将活跃槽位切回 Slot A、恢复原始 `unixnu.toml` 并移除 `BaldurBootGui.efi`。

---

## 四、从源码自行编译（macOS / Linux + Clang）

无需安装庞大的 EDK2 环境，直接使用系统 `clang` + `python3` 即可在 1 秒内编出纯位置无关（PIC，0 DIR64 重定位）的 `BaldurBootGui.efi`：

```bash
cd tools/baldur-boot-gui/src
clang -target aarch64-unknown-windows-msvc -ffreestanding -fno-stack-protector \
      -fno-builtin -mno-stack-arg-probe -mno-outline-atomics -fshort-wchar -O2 \
      -Wall -Wextra -c baldur_boot_gui.c -o baldur_boot_gui.obj
python3 coff2efi.py baldur_boot_gui.obj ../BaldurBootGui.efi
```

如需在电脑上直接渲染 UI 预览图（`3040×1904`）：
```bash
clang -DHOST_PREVIEW -O2 baldur_boot_gui.c -o host_preview
./host_preview preview.ppm
```
