# Axeva 标定工作台

## 获取机器人模型

在 `axeva_tool` 仓库根目录运行：

```bash
git submodule update --init --recursive
```

首次克隆可使用 `git clone --recurse-submodules <axeva_tool 仓库地址>`。更新工具版本后，再运行上面的初始化命令，使模型与工具记录的提交一致。需要采用 Axeva `main` 的新 CAD 时，从工具仓库根目录执行：

```bash
git submodule update --remote axeva-workbench/third_party/axeva
```

工作台启动时从 `third_party/axeva/cad` 读取机器人装配清单、零件 STL 和背包布局，显示机器人本体。标定关节、坐标系和导出记录使用同一子模块的 `robot.xml`。普通启动只需 Python 标准库。上传开发板时请带上已初始化的 `third_party/axeva` 目录。

## 打开工作台

1. 在 Windows 打开工作台目录，通过 MobaXterm 的 SFTP 将仓库的 `axeva-workbench/` 和 `calibration/` 两个目录并列上传到开发板 `/root/`。更新旧版前，先导出当前记录，断开连接并结束旧服务。
2. 确认板端已安装 Python 3.10 或更高版本，且 `/root/axeva_fw/bin/` 下的 `imu-probe` 和 `servo-probe` 可执行。连续标定保持需要支持 `--hold-supervised --hold-encoder-review` 的 `servo-probe`。也可以仅将新版放在探针目录的 `workbench/servo-probe`，工作台会优先用它执行保持。
3. 在 Windows PowerShell 运行下方命令。按提示输入板端密码，保持窗口打开。

```powershell
ssh.exe -t -o ExitOnForwardFailure=yes -L 127.0.0.1:19120:127.0.0.1:19120 root@10.126.8.126 'cd /root/axeva-workbench/axera-tools && python3 -X utf8 server.py --port 19120'
```

在 Windows 浏览器打开 `http://127.0.0.1:19120/`，选择 **本机 Linux i2c-dev**。填写这台机器的设备标签（例如 `axeva-01-imu`），并核对 I²C 总线和地址（本例为 `/dev/i2c-0`、`0x6a`）。点击 **连接此 AX650N 的 IMU**。确认页面显示 `WHO_AM_I 0x5` 且六轴读数持续更新后，开始采集。若端口已被占用，统一更换命令和网址中的端口号。使用 MobaXterm 时，同一本地端口只启动一条转发。

**19120 已被占用时**，可选用 Windows 和板端都空闲的端口，例如 `19121`。在 **Windows PowerShell** 直接执行下面这一行：

```powershell
ssh.exe -t -o ExitOnForwardFailure=yes -L 127.0.0.1:19121:127.0.0.1:19121 root@10.126.8.126 'cd /root/axeva-workbench/axera-tools && python3 -X utf8 server.py --port 19121'
```

输入密码，保持窗口打开，在浏览器访问 `http://127.0.0.1:19121/`。若 19121 也被占用，可将命令中的三处 `19121`（Windows 本地端口、板端转发目标、工作台监听端口）和浏览器网址中的端口一起改为另一个空闲端口。SSH 登录端口仍为 22。

**Windows 本地仿真。** 在已安装 MuJoCo 3.10.0 的 Python 环境中，进入`axeva-workbench` 目录，执行下方命令。打开同一网址，选择 **MuJoCo 仿真** 并连接。

```powershell
python -X utf8 .\axera-tools\server.py --mujoco --port 19120
```

## 三姿态舵机标定

实机重标零位和行程时，用 `python3 axera-tools/server.py --port 19120 --servo-calibration` 启动，或在现有服务启动命令后追加 `--servo-calibration`。舵机面板显示当前模式。带此参数时，保持、单轴手调和回位支持有符号多圈位置，IMU 继续采样，移动、倾斜或转动机身可以继续保持。省略参数时使用舵机单圈限位，单次回位每轴最多 1536 计数，机身运动保护启用。两种模式都检查舵机跟踪、故障、温度、电压及控制连接。

在 **自定零位与活动范围** 面板操作。A、B、C 各采一次整机的 14 轴编码器，关节方向逐轴指定。[工作台使用手册，第 3 页](工具台配置及使用说明.pdf#page=3)

1. **采 A 零位**。手摆整机到你定义的零位，放稳后采集。每个关节在 A 自动记为 0°。
2. **采 B 端点**。各轴摆到各自一侧的可用端点。逐轴选 B 相对 A 的正侧或负侧，点 **保存 B 方向**。旧记录已有 B 实测角时，页面自动采用其符号。展开 **用 B 实测角核对幅度（选填）** 可另存量角器读数。
3. **采 C 端点**。各轴摆到相对 A 的另一侧并采集编码器，C 无需填写角度或方向。单侧关节可以把有行程的一端作为 B，另一端在 A 时采 C。
4. **导出当前会话编码器 JSON**。查看各轴的编码器角度、端点范围和待核对项，再导出结果。若 B、C 在 A 的同一侧、端点重合或 B 相对 A 不足 8 个计数，该轴的范围留空。其他合格关节独立保留结果。

### 角度计算与手量核对

对每个关节，用 A、B、C 的**连续有符号计数**计算。若 B 的计数相对 A 有变化，记 `s = B 所选正负号 × sign(B 计数 − A 计数)`。任一位姿相对 A 的角度为 `s × (当前计数 − A 计数) × 360° / 4096`。C 预期在 B 的另一侧，两端幅度各取自己的读数。手量 B 用于比较幅度，页面的差值为“编码器角度 − 手量角度”。

例如 ID 11 在 A、B、C 的计数分别为 **167、−15、453**，操作者选 B 为负。B 和 C 的计数差分别是 −182、+286，算得 B **−16.00°**、C **+25.14°**，可用范围为 **[−16.00°, +25.14°]**。若 B 手量为 −20°，核对差值为 **+4.00°**。

导出文件的 schema 为 `axeva_tool.three_pose_encoder_ranges`。每轴的 `expected_c_direction` 记录预期侧，`c_deg` 保存按计数得到的角度，`status` 说明该轴端点是否有效。`lower_deg`、`upper_deg` 以度为单位，`range_rad` 以弧度为单位。结果采用操作者定义的零位和正方向，接入训练模型或固件前需要对齐关节坐标。

### 手调与保持

需要扶住某个关节调节时，可先 **持续保持当前整机姿态**，在 **调节关节** 选 ID，点 **卸力 ID …**。等状态栏确认该 ID 已卸力再手摆。停稳后点 **确定并保持 ID … 当前位置**，扶住该关节直到板端确认在新位置保持。其余关节维持各自的状态；若有多个已卸力的 ID，可从列表逐个选择并重新保持。**全部卸力** 随时可用，点击后结束本次保持。采 A/B/C 只读编码器，可在全机卸力、整机保持或部分关节卸力并停稳后采集。重采 B 或 C 会清空对应列并使上次计算失效，重采 A 会重新开始这组三姿态记录。

若部分关节已卸力，可在 **返回已采集姿态** 选择 A、B 或 C，点击慢速回位。核对页面列出的卸力 ID 和目标，支撑机身并让双脚悬空，点 **确认加力并整机回位**。这些 ID 先按各自当前实测位置重新加力，再与其余关节一起慢速返回。等状态栏显示到位后再量角。回位期间仍可点击 **全部卸力**。

开启 `--servo-calibration` 后，保持和回位使用带圈数的编码器读数。工作台会临时启用多圈位置控制，卸力后回读并恢复各轴原来的限位。舵机断电后圈数会丢失。若采集过程中断电、重置圈数或更改编码器偏移，请从 A 重新采集，再计算角度或使用回位。

## 查看归档和保存会话

进入 **06 记录与参数**。**实机归档** 显示仓库中 ax650n-qmi8658a 的 14 轴结果与 IMU 参数，可在断开设备时下载。每轴显示 A 零位计数、角度方向和端点范围。ID 33 的单轴重测结果可在表中查看。归档文件和测量来源见 [实机标定目录](../calibration/ax650n-qmi8658a/)。

**查看本地编码器 JSON** 在浏览器中预览另一份导出文件，独立于当前会话。**当前会话** 提供原始调查 JSON、IMU 参数和最近最多 50,000 个六轴样本。在线导出忠实保留采集时的整机快照，单轴重测后的合并结果应从实机归档下载。**以 IMU 参数新建会话** 需先断开设备，导入前请保存当前会话的采集记录。

使用上面的板端目录布局时，归档位于 `/root/calibration/ax650n-qmi8658a/`。

## 本地测试

从工作台目录进入 `axera-tools`，在装有 MuJoCo 的 Python 环境中运行：

```bash
cd axera-tools
python -m unittest discover -s . -p 'test_*.py'
python mujoco_verify.py
```

[软件许可](axera-tools/LICENSE) · [第三方署名与模型许可](axera-tools/NOTICE)
