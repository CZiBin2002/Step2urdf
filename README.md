# Step2URDF

Step2URDF 是本地或局域网运行的机器人 CAD 工作台。导入 STEP 装配后，可以在 3D 视图中把零件分成刚体（Link），配置关节、零位和整机朝向，再导出 URDF、MJCF、USD 或强化学习工程。AI 通过 MCP 操作同一份工程，已打开的页面会显示这些修改。

## Windows 桌面版

从 [GitHub Releases](https://github.com/ceoifung/Step2urdf/releases) 下载 Windows x64 的 `Step2URDF_*_x64-setup.exe`。安装包包含 Tauri 2 工作台、Python 运行环境、命令行和可选的 MCP 服务。安装后无需单独配置 Python、Node.js 或 WSL。如果系统缺少 WebView2，安装时需要联网获取运行时。

1. 启动 Step2URDF。初始工作区为空，不会自动创建示例或打开旧工程。
2. 拖入模型，或点 **打开工程与示例** 选择本地缓存、Atlas R6 或 Scout 4WD。
3. 新开一个 PowerShell 窗口运行 `step2urdf --help`。如果终端还没刷新 PATH，可直接使用安装目录下的 `bin\step2urdf.exe`。

桌面版把工程放在 `%LOCALAPPDATA%\Step2URDF\projects`。本地引擎使用动态端口，关闭窗口后自动退出。桌面版和单独运行的 Web 服务各自维护缓存，使用 **保存工程** 导出的 `.cad2urdf.json` 可以在两者之间迁移。

## 命令行

### 让窗口跟随命令操作

保持桌面窗口打开，在 PowerShell 进入一个可写目录后运行下列命令。第一条命令会创建一个新的示例工程。要操作已打开的机器人，跳过第一条，并把 `base_yaw` 换成自己的关节名或 ID。

```powershell
step2urdf demo arm
step2urdf project current
step2urdf joint list
step2urdf joint set base_yaw --angle 30deg
step2urdf pose get
step2urdf view fit
step2urdf view screenshot -o .\preview.png
step2urdf pose reset
step2urdf project set --name Atlas_Test
step2urdf undo
step2urdf redo
step2urdf validate --format urdf mjcf usd
step2urdf save -o .\Atlas_Test.cad2urdf.json
step2urdf export --format urdf --merge --simplify -o .\Atlas_Test.zip
```

**试转只改变当前预览。** `joint set` 不会写入零位。需要保留姿态时，在检查器里选择 **将当前姿态设为零位**。角度默认使用弧度，试转也接受 `30deg`。滑动关节使用米。截图保存 3D 视口，试转、截图、视角调整、撤销和重做需要目标工程在窗口中打开。

点桌面窗口左下角的 **控制台** 或按 Ctrl + 反引号。在窗口内直接输入 `joint list`、`pose get`、`view top` 或 `help`，无需加 `step2urdf`。上下方向键浏览历史，`clear` 清屏。读写本地文件、运行脚本和管理 MCP 使用外部终端。

### 导入和编辑自己的模型

```powershell
step2urdf import "D:\CAD\机械臂.step"
step2urdf parts list --json
step2urdf link suggest
step2urdf project list
```

用 `parts list` 返回的实际 ID 替换下例中的 `p1`、`p2`、`p3`。下面的锚点和轴向只用于说明命令格式，实际数值需按模型确认。

```powershell
step2urdf link create base_link --parts p1 p2
step2urdf link create arm_link --parts p3
step2urdf link update arm_link --density 1200 --collision box
step2urdf joint create shoulder --parent base_link --child arm_link --type revolute --anchor 0 0 0.1 --axis 0 0 1
step2urdf joint update shoulder --lower -1.2 --upper 1.2
step2urdf mass
step2urdf validate --format urdf
step2urdf export --format urdf mjcf usd -o .\robot.zip
```

- `project use <工程ID>` 切换工作台打开的工程。名称唯一时也可以用名称。指定单次操作的工程可用 `step2urdf --job <工程ID> joint list`。
- `link assign <Link> --parts <零件ID> ...` 会把零件从原 Link 转移到指定 Link。`link delete <Link>` 会一并删除引用它的关节和闭链约束。
- `step2urdf grasp check --height 100 --angle 20 --lift 55 --distance 300 --json` 用于已配置的 XR 五轴机械臂。这里的距离参数使用毫米，前倾角使用度。
- `--json` 输出单行 JSON。命令成功时退出码为 0，运行或校验失败时返回非零值。输出文件已存在时会拒绝覆盖，请改用新文件名。

### 无界面运行和 Python 脚本

`-b` 在独立临时工作区处理文件，无需打开窗口或启动 Web/MCP。输入文件保持不变，进程结束后临时编辑会清除。要保留修改，在脚本中显式保存或导出。可用 `:demo:` 代替路径来测试内置机械臂。

```powershell
step2urdf -b .\Atlas_Test.cad2urdf.json validate --format urdf
step2urdf -b .\Atlas_Test.cad2urdf.json --export urdf -o .\offline.zip
step2urdf -b :demo: -P .\examples\robot.py
```

最后一条在仓库根目录运行，会创建 `Atlas_Test.zip`，请先确认目标文件名可用。安装包内也包含 [robot.py](examples/robot.py)，位于安装目录的 `engine\examples`。单独运行 `step2urdf -P .\edit.py` 会操作正在使用的工程。脚本以当前用户权限执行，只运行你信任的脚本。

```python
from step2urdf import current_project

robot = current_project()
print(robot.run("joint", "list"))
robot.call("update_project", name="Robot_A")
robot.run("save", "-o", "Robot_A.cad2urdf.json")
```

`run` 按参数调用 CLI，`call` 使用与 MCP 同名的 Python 操作。两者都返回 Python 数据。可以在脚本名后用 `--` 传递自定义参数。

### 连接 Web 或启用桌面 MCP

- 连接独立运行的 Web 服务时显式指定地址，例如 `step2urdf --url http://127.0.0.1:18765 project list`。未指定地址时，CLI 自动连接当前用户的桌面实例。多个页面共用 Web 服务时，建议用 `--job` 明确指定工程。
- 桌面 MCP 默认关闭。点 **MCP 接入 → 启动 MCP**，或运行 `step2urdf mcp start`。桌面 MCP 使用 `http://127.0.0.1:18768/mcp` 和 Bearer Token。`mcp status` 可查看连接信息，`mcp stop` 停止服务。连接信息包含密钥，请勿发到公开日志。桌面 MCP 导出目录为 `%LOCALAPPDATA%\Step2URDF\data\exports`。
- 桌面窗口与 CLI 同时编辑时会检查工程版本。如果收到 409 冲突提示，请重新读取最新工程后再提交。

## 从源码运行 Web 版

以下命令适用于 Windows PowerShell。先安装 Git、64 位 Python 3.13 和 Node.js 22.12 或更新的受支持版本。安装后可用 `python --version` 和 `node --version` 检查环境。

```powershell
git clone https://github.com/ceoifung/Step2urdf.git
cd Step2urdf
.\start.cmd
```

也可以在资源管理器中双击 `start.cmd`。脚本会准备 `.venv`、安装依赖、构建前端并启动服务。前端依赖清单未变时，脚本会复用已安装的包。如果现有 `.venv` 无法运行，脚本会将它备份为 `venv.bak` 后重建。

服务启动后，在浏览器打开 [本地工作台](http://127.0.0.1:18765/)。默认显示空工作区。按 Ctrl+C 可停止服务。修改前端后，重启 `start.cmd` 即可重新构建。

用 Docker 部署到本机或 NAS 时，按 [DEPLOY.md](DEPLOY.md) 构建。网页在 `18765`，MCP 在 `18766`。

## 使用教程

### 先用示例试转

在 **导入模型 → 内置示例** 中选择 Atlas R6 机械臂。

1. 打开右侧 **检查器 → 试转**，拖动一个关节的滑杆。3D 视图会显示该关节带动的 Link。
2. 点击 **回到零位**，再打开 **测试与导出**。
3. 勾选 **URDF**，点击 **检查模型 → 下载模型 ZIP**。解压后应看到 `.urdf` 文件和 `meshes/` 文件夹。移动模型时请保留两者的相对位置。

还可以从 **导入模型 → 内置示例** 切换到 Scout 4WD 小车。

### 将自己的 STEP 转成 URDF

1. **导入装配。** 点击 **导入模型 → 选择文件**，或拖入 `.step` / `.stp`。已有 URDF、MJCF 和 USD 的模型也可导入。若模型引用外部网格，请用 **选择文件夹** 选入模型与资源，或提供包含它们的 ZIP。缺少资源时可补选文件夹。
2. **分组创建 Link。** 在左侧 **零件** 或 3D 视图中选择零件，按 Shift 或 Ctrl 多选，再点击 **用所选零件创建 Link**。把始终一起运动的零件归到同一个 Link。例如，可把底座板和固定在它上面的紧固件归入 `base_link`，把能绕底座转动的结构归入另一个 Link。也可在右侧零件属性中修改 **所属 Link**。
3. **添加关节。** 在左侧 **关节 → 创建关节** 中选择父 Link、子 Link 和关节类型。在检查器里调整锚点、轴向、限位和动力学参数。**识别转轴** 可根据父子 Link 上的圆柱面提出候选。应用候选后，在 **试转** 中确认轴向和正转方向。位置用米，转角用弧度，例如 30° 约为 `0.524 rad`。
4. **配置碰撞和物理参数。** 在左侧选中 Link，用检查器设置碰撞网格或包围盒，再用 **质量与惯量 → 计算** 根据几何和密度估算。已有实测值时可用 **手动设置**。视图右上角的 **显示碰撞体** 可以预览碰撞几何。
5. **保存与导出。** 点击 **保存工程** 下载 `.cad2urdf.json`。可在 **导入模型 → 本地工程缓存** 重新打开缓存，或导入备份继续编辑。在 **测试与导出** 选择格式，先校验模型，再下载 ZIP。校验会检查关节树及所选格式的模型资源。启用合并 STL 时，视觉网格与碰撞网格会按 Link 分别合并。

URDF 的关节树需要一个根 Link，每个子 Link 只能有一个父关节。STEP 的几何和装配关系可用来推断 Link 和转轴。运动范围、舵机零点、传动关系等参数需要结合实际机构确认。

### 调整整机朝向

模型平放的装配在视图里侧躺时，打开检查器的 **整机朝向**，绕 X、Y 或 Z 转 90 度。旋转以装配包围盒中心为轴，模型会留在视野中。CAD 常见 Y 轴向上，工作台使用 Z 轴向上，这时通常绕 X 轴转 90 度。也可以在模型基准里填写 `world_rpy`，单位是弧度，`π/2` 约为 `1.5708`。

该姿态会作用到预览。固定基座导出 URDF 时，若姿态不是单位阵，会增加一个名为 `world` 的固定关节。浮动基座的 URDF 仍使用模型自身的根连杆姿态。MJCF 和 USD 导出已包含这一整机姿态。

### 导出精简 URDF

1. 在 **测试与导出** 勾选 **URDF** 和 **精简 URDF 网格**。此选项默认关闭，可与 **每个 Link 合并导出的 STL 网格** 一起使用。
2. 点击 **检查模型 → 下载模型 ZIP**。精简导出包的文件名以 `-simplified.zip` 结尾。解压后保留 URDF 和 `meshes/` 的相对位置。

精简模式会减少视觉与碰撞 STL 的三角面，并复用两者共有的网格。关节、质量、惯量和包围盒碰撞体沿用原工程的数据。网格细节和碰撞轮廓可能随减面略有变化。

将一个含 605 个零件的 STEP 测试装配分到同一个 Link，在关闭 STL 合并时得到以下结果。

| 指标 | 普通导出 | 精简导出 | 降幅 |
| --- | ---: | ---: | ---: |
| 视觉或碰撞网格三角面数（各自） | 1,891,205 | 1,108,735 | 41.4% |
| ZIP 大小 | 58.9 MB | 17.7 MB | 70.0% |

### 设置关节零位

1. 在 **检查器 → 试转** 中拖动滑杆或输入精确数值，将机器人调到希望的起始姿态。例如，先让机械臂竖直，再把夹爪调到开合行程的中点。
2. 点击 **将当前姿态设为零位**。3D 姿态会保留，关节读数会归零。之后试转的数值都相对于这个零位。
3. 导出时，关节原点、轴向及限位会转换到新零位。点击 **回到零位** 可取消临时试转，点击 **恢复 CAD 零位** 可清除自定义零位。

### 导出训练工程

在 **测试与导出 → 生成训练工程** 选择 Isaac Lab 或 MJLab，然后点击 **下载训练工程 ZIP**。解压后按 `TRAINING.md` 安装或启动对应仿真环境，并运行训练脚本。生成的 PPO 示例用于关节姿态跟踪。步态、抓取等任务需要按目标重新定义观测、奖励和终止条件。

## 格式与限制

| 导出格式 | 包内文件 | 约束 |
| --- | --- | --- |
| URDF | `.urdf`、STL 资源 | 支持树结构和线性 mimic。球铰、闭链需选择其他格式。 |
| MJCF | `.xml`、STL 资源 | 支持球铰、闭链和线性关节耦合。 |
| USD | 自包含 `.usda` | 支持球铰及连接或焊接约束。含线性耦合时请选择 URDF 或 MJCF。 |
| Isaac Lab | USDA、`train_isaac.py` | 面向 Isaac Lab 2.3.2、Isaac Sim 5.1 和 Stable-Baselines3。 |
| MJLab | MJCF、`train_mjlab.py` | 面向使用 actor / critic 配置的 MJLab、MuJoCo Warp 和 RSL-RL。 |

格式转换覆盖工作台可编辑的 Link、关节、几何与物理属性。材质纹理、仿真器专用传感器和复杂传动的转换有限。关节滑杆用于运动学预览，闭链约束需要在对应仿真器中验证。

## 常见问题

- **浏览器打不开工作台。** 检查启动终端是否在运行，以及终端显示的端口是否为 18765。修改前端源码后，重新执行 `npm.cmd run build` 并重启服务。
- **3D 区域显示 WebGL 错误。** 用支持 WebGL 的浏览器打开，检查浏览器的图形加速设置。
- **导入 URDF 时提示缺少网格。** 选择包含主文件与网格的目录或 ZIP，保留原来的资源相对路径。
- **导出提示有未分配零件。** 在 **零件 → 仅显示未分配零件** 中检查遗漏，并把希望导出的零件分配到 Link。

CAD、工程缓存和生成文件默认保存在本机。从源码启动的 Web 工作台默认缓存目录为 `.projects/`，可用 **保存工程** 将项目备份到其他位置。

缓存中的同名文件属于一个工程。原始 `.json` 保存完整精度的导入数据，`.edit` 保存最新编辑配置，请一起保留。复制整个缓存目录或通过界面下载的 `.cad2urdf.json` 都能保留编辑结果。派生的 `.index`、`.meta` 和 `.mesh` 可在服务停止时清理，下次访问会自动生成。旧工程初次访问需要生成缓存，之后打开时浏览器只读取元数据和二进制显示网格。

## Web 版接入 AI

点击顶部 **MCP 接入**。对话框里是当前网站的接入说明，点 **复制给 AI** 即可。默认不设置 Token。

工作台是 `18765`，MCP 是 `18766`。本机配置如下，局域网或 NAS 上把主机名换成那台机器的地址：

```json
{
  "mcpServers": {
    "step2urdf": {
      "type": "http",
      "url": "http://127.0.0.1:18766/mcp"
    }
  }
}
```

配置完成后，用日常说法告诉 AI 要做什么，例如导入某个模型、调整朝向、划分 Link 或导出 URDF。AI 接到的是工具列表，按你的要求调用。已打开的工作台会显示导入进度，并跟着更新名称、Link、关节和朝向。Docker、目录约定和对外暴露时的 Token 见 [DEPLOY.md](DEPLOY.md)。

### 上传技能

MCP 只能读到部署机器上的路径，读不到你电脑里的 `D:\模型.stp`。把本地文件交给 AI 时，先下载上传技能。页面里有 **下载上传技能**，地址是工作台的 `/skill/step2urdf-upload.zip`。解压到当前 AI 客户端的 skills 目录，文件夹名保持 `step2urdf-upload`。这是通用 Agent Skill，不限定某一种编辑器。

技能把文件 POST 到同一台工作台的 `/api/import`，表单字段名是 `files`。文件已经在部署目录的 `data/in/` 里时，AI 调用 `import_model`，路径写成 `in/文件名`。

### 自定义 Link 建议

检查器的「AI 建议」默认使用本地几何规则。可导出带版本的结构 JSON，或用 `POST /api/projects/{id}/structure` 获取包含装配路径、质心、包围盒及圆柱特征的结构数据。请求体是当前的 Project，API schema 可在本地 `/docs` 查看。

实现一个 Python 函数后，将 `STEP2URDF_ADVISOR` 设为 `模块名:函数名` 并重启服务。函数接收同一份结构 JSON 对应的字典，返回候选列表。建议由用户选择后才应用。

```python
def suggest_links(structure: dict) -> list[dict]:
    assigned = {part_id for link in structure["project"]["links"] for part_id in link["parts"]}
    part = next((item for item in structure["parts"] if item["id"] not in assigned), None)
    if part is None:
        return []
    return [{
        "name": "candidate_link",
        "parts": [part["id"]],
        "origin": part["center"],
        "reason": "将一个未分配零件作为候选刚体",
        "confidence": 0.5,
    }]
```

将上例存为仓库根目录的 `advisor.py`，在启动后端之前执行 `$env:STEP2URDF_ADVISOR = "advisor:suggest_links"` 即可测试接口。若插件调用远程模型，实际发送的结构字段由插件决定。

## 开发

前端位于 `frontend/`，转换与导出服务位于 `workbench/`。启动后端后，在另一个终端执行 `npm.cmd run dev`，打开 Vite 打印的地址。后端运行时，可访问 [本地 API 文档](http://127.0.0.1:18765/docs)。

交互流程参考 [StackForce CAD2URDF](https://cad2urdf.stackforce.cc/upload?workbenchEmbed=1)。Step2URDF 的工程文件独立保存。训练配置参考 [Isaac Lab](https://github.com/isaac-sim/IsaacLab) 和 [MJLab](https://github.com/mujocolab/mjlab) 的公开接口。

## 在 WSL 中验证 XR 机械臂抓取

首次运行时，在启用 systemd 的 WSL 中准备 Python 虚拟环境和前端。已有环境只需更新依赖并重新构建前端。

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt -r mcp/requirements.txt
npm ci
npm run build
bash start-local.sh
```

WSL 重启后运行 `bash start-local.sh`。工作台位于 http://127.0.0.1:18765/ ，MCP 位于 http://127.0.0.1:18766/mcp ，工具名为 `check_grasp`。两个进程都只监听本机。停止时运行 `systemctl --user stop step2urdf-mcp-local step2urdf-local`。

在“配置 Link / 关节”中打开“抓取验证”。用已配置的 XR 五轴竖直零位工程测算一次，展开“验证条件与装配模板”可指定下次导入使用的模板。新 STEP 尚未分组时点“匹配装配”，核对 CAD 坐标下的平移量再应用。模板适用于车身改形或机械臂整体平移，要求零件清单、装配方向和轴系一致。更换连杆、增加零件或调整轴向后请重新核对分组和转轴。输入地址 `/?project=<本地工程ID>&reach=1` 可以直接打开验证。

蓝色点云来自无台面时的静态姿态采样。红绿点显示车体正前方 40 mm 方块的完整路径检查，每 5 mm 一点。距离从车体原点量到方块中心，前倾角从竖直向下量起。对比台面时保持方块与台边的距离不变，台面随目标位置移动。计算使用当前关节限位和 STEP 三角网格，固定腕滚转，采用单一肘部构型。按离散姿态检查接近、下降、夹持、提升和转运，按原路返回。排除相邻连杆与联动两指之间的碰撞，并假定闭合后可靠夹持。没有通过点只表示此路径与采样条件下未通过。该结果不能代替实测行程、接触力、连续碰撞检查或动力学验证。

运行 `.venv/bin/python -m unittest discover -s tests` 检查逆解、腕关节限位与装配模板匹配。

金色标尺表示停车时沿车体 X 轴的水平净距。地面场景量到方块近面，台面场景量到台边。车头取 base_link 最前端。输入实测净距可估算到当前选点还差多少，正向接近会减小净距。选点前后余量来自同一段连续通过的采样点，假定横向与航向对正，并允许机械臂根据目标位置重新求解。它不代表固定轨迹能容忍同等的定位误差。比较不同台面时统一显示车头到方块近面的距离。

## 构建 Windows 安装包

需要 Windows x64、PowerShell 7.3 或更新版本、Node.js 22.12+、Python 3.13、Rust stable MSVC 和 Visual Studio 2022 或更新版本的 C++ 桌面开发工具。请一并安装 x64 MSVC 运行库文件和 Windows SDK。

在仓库根目录运行以下命令。构建脚本会在临时目录组装内置 Python、锁定依赖、前端资源、独立 CLI 和 Tauri 主程序。生成的 NSIS 安装包和 SHA-256 校验文件保存在 `release/`。

```powershell
./packaging/windows/build.ps1
Get-FileHash .\release\*.exe -Algorithm SHA256
```

Windows 依赖由 [requirements.lock](packaging/windows/requirements.lock) 锁定。修改后端或 MCP 依赖后，需要在 Python 3.13 Windows x64 环境同步更新锁文件及哈希。开发时可用 `python -m step2urdf --url http://127.0.0.1:18765 project list` 调试 CLI。

### 验证桌面构建

先运行 `python -m unittest discover -s tests` 检查模型、存储、关节与 CLI 操作。要复测空启动、拖放导入和双向同步，请在装有 Playwright 的开发环境中运行以下命令。将路径替换成实际安装目录。测试会自动启动独立的后端和临时工程缓存。

```powershell
python -m playwright install chromium --only-shell
python tests/web_import_smoke.py --stage "$env:LOCALAPPDATA\Step2URDF"
```

### 手动测试 Windows 安装包

在 GitHub 的 **Actions → Windows installer** 中选择 **Run workflow**。手动运行会读取 `src-tauri/tauri.conf.json` 的版本号，构建安装包并执行测试。通过后可在该次运行的 **Artifacts** 中下载 `Step2URDF-Windows-x64`，保留 7 天。手动测试不会创建标签或 Release。

### 通过 Git 标签发布

先把包含 [Windows 发布工作流](.github/workflows/windows-release.yml) 的提交推到 GitHub。确认仓库已启用 Actions，并允许工作流使用 `contents: write` 创建 Release。以下以 `v0.3.0` 为例，选择尚未使用的正式版本号。

```bash
git tag -a v0.3.0 -m "Step2URDF 0.3.0"
git push origin v0.3.0
```

推送 `v主版本.次版本.修订号` 标签后，Windows 工作流会用标签中的版本号构建安装包、运行单元测试、拖放导入回归测试和后台 Python 导出示例。全部通过后会自动创建 GitHub Release，附带 `Step2URDF_0.3.0_x64-setup.exe` 和对应的 `.sha256` 文件。普通分支推送不会发布。当前工作流未配置 Windows 代码签名。
