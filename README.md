# Axeva 标定工作台

工作台读取 QMI8658A 和 14 个 HD-1910 舵机，记录 IMU 偏置、加速度计六面参数、舵机编码器零位、方向及实测行程。

| 我要做什么 | 从哪里开始 |
| --- | --- |
| 查看已完成的标定 | [ax650n-qmi8658a 实机数据与坐标说明](calibration/ax650n-qmi8658a/) |
| 连接设备、采集 IMU | [工作台启动与连接](axeva-workbench/README.md#打开工作台) |
| 手摆 A、B 定零位与方向，可选 C 测行程 | [舵机标定步骤](axeva-workbench/README.md#三姿态舵机标定) |
| 对照图示操作 | [工作台使用手册](axeva-workbench/工具台配置及使用说明.pdf) · [IMU 标定说明](axeva-workbench/IMU标定说明.pdf) |

首次克隆后，在仓库根目录运行 `git submodule update --init --recursive`，加载工作台使用的 Axeva 模型。实机标定的零位由操作者定义；仿真和固件使用的模型坐标及其转换见实机数据说明。
