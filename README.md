# MaxUVEditor

面向 **Autodesk 3ds Max 2020（64-bit）** 的独立常驻 UV 编辑器插件。

脱离 `Unwrap UVW` 修改器堆栈，直接读写 `Editable Poly` / `Editable Mesh` 的 UV 数据，提供 OpenGL 3.3 硬件加速视口、高面数流畅编辑、双套右键热盒（含 Maya 2020 风格复现）、实时 3D 视口联动以及完整的 3ds Max 原生撤销栈集成。

> **当前版本**：`v0.3.1` · **支持平台**：Windows 64-bit / Autodesk 3ds Max 2020 · **开源协议**：[MIT](LICENSE)

---

## 界面预览

![MaxUVEditor 主界面](docs/images/overview.png)

![右键径向热盒](docs/images/hotbox.png)

![面积拉伸热力图](docs/images/heatmap.png)

---

## 核心功能亮点

- **独立常驻浮窗，直改 Editable Poly / Mesh UV**：不依赖 `Unwrap UVW` 修改器，仅在 3ds Max 主窗口内置顶（切换其他软件时不遮挡），窗口尺寸自动记忆。
- **OpenGL 3.3 高性能 UV 视口**：支持高面数模型实时平移缩放、面填充/线框/壳边界加粗、UDIM 象限显示、棋盘格无损预览（可还原 3D 原始材质）与模型贴图拾取背景。
- **完整撤销栈与实时联动**：拖拽移动/旋转/缩放 UV 时 3D 视口实时跟随预览，松手后合并为 1 条原生 `Ctrl+Z` 撤销记录；支持 3D 面亮与 3D 接缝线联动显示。
- **丰富的 UV 编辑工具**：
  - 投影：平面（自动 / X / Y / Z）、柱面、球面、自动 6 向（Box）。
  - 切缝与缝合：切开（支持 3ds Max 主视口直接切开）、原地缝合（Sew）、移动并缝合（自动等比匹配密度）、批量缝合（Multi-Stitch）、智能切缝（按角度/平滑组/材质 ID）。
  - 展开与约束：自动展开 / 优化松弛（SLIM 优先，防翻面自动回退 ARAP / LSCM）、拉直 UV 边/壳、一键摆正、水平/垂直约束边（RizomUV 风格）、钉住（Pin）。
  - 打包与检查：自动打包（支持独立 Padding / Margin）、堆叠 UV 壳、归一化 0-1、纹素密度（TD）偏差热力图、选翻转面/重叠面/边界边、锁定 UV 与通道管理。
- **双套右键热盒自由切换**：支持「原版单层 8 方向」与「Maya 2020 风格（含二级径向子菜单）」一键切换。
- **高度可自定义快捷键**：核心操作接入 3ds Max CUI（共 127 个动作），可在 `Customize User Interface` 中自由绑定。

---

## 支持版本与运行环境

| 项目 | 要求 |
| :--- | :--- |
| 宿主软件 | **Autodesk 3ds Max 2020（64-bit）** |
| 操作系统 | Windows 10 / 11（64-bit） |
| 图形支持 | 支持 OpenGL 3.3 Core 的显卡驱动 |
| 网络要求 | 无需联网，本地双击即装即用 |

> **说明**：参数化对象（如 Box / Cylinder）执行编辑命令时会提示是否转换为 `Editable Poly`（支持 `Ctrl+Z` 撤销）；带修改器堆栈的对象不会自动塌陷，请先手动塌陷后再使用本编辑器。

---

## 下载方式

请前往本仓库的 **Releases** 页面下载最新纯净安装包（推荐格式：`MaxUVEditor_v0.3.1_Max2020_Pure.zip`）：

- Releases 页面：https://github.com/Alba-SuChen/MaxUVEditor/releases

安装包内仅包含 6 个运行与安装必需文件，无开发缓存、无调试符号：

- `MaxUVEditor.gup` — 3ds Max 2020 插件主体
- `MaxUVEditor_icon.png` / `MaxUVEditor_icon.ico` — 工具栏与窗口图标
- `安装_MaxUVEditor.bat` — 安装向导启动入口
- `MaxUVEditor_Installer.ps1` — 图形化/静默安装与卸载脚本
- `MaxUVEditor_使用说明.html` — 离线中文完整使用说明

---

## 安装与部署步骤

### 方式一：图形化安装向导（推荐）

1. **完全关闭**正在运行的 3ds Max 2020。
2. 解压下载的 `MaxUVEditor_vX.Y.Z_Max2020_Pure.zip`。
3. 双击运行 **`安装_MaxUVEditor.bat`** 打开安装向导。
4. 核对或浏览选择 3ds Max 2020 的插件目录（通常为 `...\3ds Max 2020\plugins`）。
5. 点击 **「安装 / 更新」** 完成部署（向导会自动清理旧版残留）。
6. 如需卸载，重新运行向导并点击 **「卸载」** 即可。

### 方式二：静默命令行部署

```bat
:: 安装 / 更新
安装_MaxUVEditor.bat -SilentInstall -TargetDir "D:\Program Files\Autodesk\3ds Max 2020\plugins"

:: 卸载
安装_MaxUVEditor.bat -SilentUninstall -TargetDir "D:\Program Files\Autodesk\3ds Max 2020\plugins"
```

### 启动插件

重启 3ds Max 2020 后，可通过以下任一方式呼出编辑器：

- 点击主窗口顶部工具栏自动挂载的 **MaxUVEditor 图标按钮**（26×26，可拖动停靠）。
- 点击顶部菜单栏 **`MaxUVEditor → 打开 UV 编辑器`**。

> 偏好设置保存在 `%APPDATA%\MaxUVDock\prefs.json`；如需重置界面偏好，删除该文件后重新打开插件即可。

---

## 常用快捷键与右键热盒

### 常用快捷键

| 类别 | 快捷键 | 功能 |
| :--- | :--- | :--- |
| 子对象层级 | `1` / `2` / `3` / `4` | 顶点 / 边 / 面 / UV 壳 |
| 变换工具 | `Q` / `W` / `E` / `R` | 选择 / 移动 / 旋转 / 缩放 |
| 视图操作 | 中键 / 滚轮 / `Z` 或 `F` | 平移 / 以光标为中心缩放 / 聚焦选中 |
| 撤回 / 前进 | `Ctrl+Z` / `Ctrl+Y`（或 `Ctrl+Shift+Z`） | 接入 3ds Max 原生撤销栈 |
| 投影 | `Shift+A` | 平面（自动）投影 |
| 切开 | `C` | 切开（Cut） |
| 移动并缝合 | `S` 或 `Shift+C` | 移动并缝合（Move & Sew） |
| 展开 / 优化 / 打包 | `U` / `O` / `P` | 自动展开 / 优化松弛 / 自动打包 |
| 钉住 | `Shift+P` / `Alt+P` | 钉住选中 UV / 取消钉住 |
| 循环边 | 边模式下左键双击 | 选中 UV 循环边（配合 `Shift` 加选 / `Ctrl` 减选） |
| 临时吸附 | 拖拽中按住 `Ctrl` | 临时反转当前拖拽吸附开关 |

### 双套右键热盒

点击顶部工具栏 **「热盒」按钮** 可在两套方案间一键切换：

| 方案 | 纯右键 | `Shift+右键` | `Ctrl+右键` | `Alt+右键` |
| :--- | :--- | :--- | :--- | :--- |
| **`热盒:原版`**（单层 8 方向） | 层级切换与视图（点/边/面/壳/聚焦/棋盘格等） | UV 编辑（展开/优化/切开/缝合/打包等） | 选择转换（扩选/缩选/边界边/翻转面等） | 摆正与朝向（摆正/翻转/±90° 等） |
| **`热盒:Maya`**（复现 Maya 2020） | 组件模式切换（边/面/顶点/UV/UV 壳） | 按当前子对象模式动态切换 8 方向菜单（支持二级径向子菜单） | 选择转换菜单 | — |

---

## 从源码构建（开发者）

仓库使用 CMake 构建（`src/uvcore` 核心层、`src/uvui` Qt UI 层、`src/viewer` 独立预览宿主、`src/maxplugin` 3ds Max 插件）。构建 `.gup` 插件需要：

- Visual Studio（需安装 **MSVC v141** 工具集以匹配 3ds Max 2020 ABI）
- Qt **5.11.2**（`msvc2017_64`）
- Autodesk **3ds Max 2020 SDK**

```bat
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -T v141 ^
  -DMUVD_QT_DIR="C:/Qt/Qt5.11.2/5.11.2/msvc2017_64" ^
  -DMUVD_MAX_SDK_DIR="C:/path/to/3ds Max 2020 SDK/maxsdk"
cmake --build build --config Release --parallel
```

> 注：本仓库 `scripts/build.bat`、`scripts/deploy_max_plugin.bat` 和 `scripts/run_viewer.bat` 为本地开发脚本，内含默认盘符路径，请按你本机环境修改后再运行。

---

## 反馈问题与建议

使用中遇到 Bug、崩溃或功能建议，欢迎前往 GitHub **Issues** 页面反馈：

- Issues 页面：https://github.com/Alba-SuChen/MaxUVEditor/issues

提交 Issue 时建议附上：
1. 插件版本号（如 `v0.3.1`）与 3ds Max 版本；
2. 问题复现步骤；
3. 截图或最小复现模型说明（如有）。

---

## 开源协议

本项目基于 **[MIT License](LICENSE)** 开源发布。第三方依赖（`third_party/` 下的 Eigen、libigl、xatlas 等）各自遵循其原始开源协议。
