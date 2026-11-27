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

1. 在 Windows 打开工作台目录，通过 MobaXterm 的 SFTP 将整个 `axeva-workbench` 目录上传到开发板 `/root/`。更新旧版前，先导出当前记录，断开连接并结束旧服务。
2. 确认板端已安装 Python 3.10 或更高版本，且 `/root/axeva_fw/bin/` 下的 `imu-probe` 和 `servo-probe` 可执行。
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

## 本地测试

从工作台目录进入 `axera-tools`，在装有 MuJoCo 的 Python 环境中运行：

```bash
cd axera-tools
python -m unittest discover -s . -p 'test_*.py'
python mujoco_verify.py
```

[软件许可](axera-tools/LICENSE) · [第三方署名与模型许可](axera-tools/NOTICE)
