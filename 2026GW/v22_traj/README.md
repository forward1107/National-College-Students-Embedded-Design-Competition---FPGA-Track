# v22：实机参数 + 连续 EC11 转臂平衡位置控制版

本版从 V21 独立创建，修复**倒下后再次起摆，原点或旋钮指定的平衡位置改变**的问题。一次 D11 运行保留同一个平衡原点；起摆单独使用实际转臂位置的局部参考，避免旋钮多圈目标进入能量起摆的位置项。保留用户 2026-10-25 14:12:00 实机验收参数作为上电默认，继续使用原 LQR。EC11 每格 5.00°，方向保持反转，目标连续累加，不设人工行程限幅，按压返回本次 D11 原点。

EC11 输入经过两级同步和 A/B 联合相位去抖，默认稳定时间约 0.4 ms。上电时捕获实际相位，避免旋钮不在 `11` 时出现首步误触发；非法双位跳变会自动重同步，机械抖动不会累积成错误位置。

| 参数 | 原默认 | 固化默认 |
|---|---:|---:|
| KV | 1821 | **2700** |
| UPTRIM | -220 | **-3** |
| DZPWM | 1% | **0%** |
| PWM | 50% | **60%** |

其余参数沿用上一版固化组（KP=46000、KD=2441、LKP=4000、ECOEF=50000、ABBETA=24、EBSHIFT=8 等），共 53 个名称、48 个共享存储地址。用户原始记录见 [user_tuned_parameters.json](tools/user_tuned_parameters.json)。

## EC11 接线与操作

EC11 的 A/B/D 接口采用 `D:\OLED (1)\OLED\src\OLED.cst` 中的引脚：A=`J13`、B=`F14`、按键 D=`E16`，公共端接 GND，A/B/D 使用 3.3 V 上拉。原有转臂反馈编码器仍接 `enc_a=G14`、`enc_b=G15`。D11 仍是整机启动/停止键。

启动后转臂当前位置被记录为本轮零点。旋转 EC11 每个卡点产生 ±500 cdeg（±5.00°）的目标偏移，目标值可持续累加，直到 32 位有符号数值边界；不存在 ±180°人工限幅。该偏移进入 `ph_motion_reference` 的位置参考，LQR 的位置项继续闭环控制。按下 EC11 清零偏移，不改写 UART 参数和固化默认值。顶层参数已固化为 `ENC_TRIM_STEP_CDEG=500`、`ENC_TRIM_LIMIT_CDEG=0`、`ENC_REVERSE=1`。

## 下载和使用

打开 `test_lqr_AI_v22.gprj`，下载本目录新生成的 `test_lqr_AI_v22.fs`。F10 复位和重新加载本版程序后，默认就是上述参数，无需再通过串口恢复。若要求断电后自动加载本版，请将位流烧写到板载配置 Flash；仅下载到 FPGA SRAM 的程序断电会丢失。

上电自然下垂并保持转臂静止，完成 DOWN 标定后，首次按 D11 启动。运行中倒下立即恢复，不等待静止，不重置平衡原点。起摆用局部位置反馈，捕获后逐步恢复 LQR 对原目标的位置反馈。按 D11 停止并取消自动恢复，下一次仍须手动 D11，并建立新的运行原点。串口为 115200/8N1，A11 为 RX，C9 为 TX，3.3 V TTL。

下载后可用串口回读确认（COM7 换为实际端口）：

```powershell
python tools/tune.py --port COM7 --read KP KD KV LKP UPTRIM ECOEF ABALPHA ABBETA EFILT EASHIFT EBSHIFT
```

预期 KP=46000、KD=2441、KV=2700、LKP=4000、UPTRIM=-3、DZPWM=0、PWM=60、ECOEF=50000、ABALPHA=256、ABBETA=24、EFILT=1、EASHIFT=3、EBSHIFT=8。串口临时改参仍只影响 RAM；F10 恢复本次固化默认，EC11 位置偏移也在复位后清零。

## 本次验证范围

OLED 字库保持 BSRAM 同步 ROM 实现。最终布局布线资源为 Logic 17775/20736（86%）、Register 8619/16173（54%）、CLS 9672/10368（94%）、BSRAM 2/46（5%）。22 个顶层端口，没有 PA2024；50 MHz 时序通过，Fmax 53.114 MHz，建立/保持违例均为零，位流生成成功。

- 检查用户参数、源码默认、主机参数表和共享速度别名一致；本版四个参数槽按最新记录更新。
- 新增 `tb_user_encoder`、`tb_user_position`，验证 EC11 正交方向、按压清零、连续累加和反向回退；`tb_user_encoder` 还覆盖四种上电相位、快速旋转、接点抖动和非法跳变恢复；`tb_motion_reference` 同时验证正负位置偏移。
- 新增实际 UART 启动/复位测试，逐项 READ 存储值及生效值，并验证临时改参后 F10/上电复位恢复。
- 28 项 RTL 回归通过。新增顶层位置保持测试覆盖连续 12 次倒摆、原点、正负十圈目标、传感器中断、起摆中调旋钮和新 D11 会话；16 项主机工具测试通过。
- 最终非线性参考模型回归通过，捕获 615–630 ms，再捕获 620 ms。使用明确固定的原模型参考参数，时间仅用于实现回归。
- 本次实机参数在继承模型起摆场景中失败，扩大线性网格有 58/1296 个不稳定极端组合；未重新辨识的模型不能据此改变用户指定参数。旧默认的 512 组性能和起摆时间不属于本次参数的验证结论。
- 本任务没有连接串口、下载或实机测试新位流；用户提交的实测数据保留为用户记录。已修复参考原点被重置造成的目标移动；静摩擦跟踪误差和编码器漏计仍需实机核查。

本次 FPGA 资源、22 个 I/O、50 MHz 时序、回归和位流 SHA256 见 [validation.json](docs/validation.json)；EC11 专项记录见 [validation_encoder.json](docs/validation_encoder.json)。

[V22 修复与验证](docs/V22_倒摆位置保持修复与验证.md) · [固化参数](docs/v22_实机参数固化说明.md) · [串口说明](docs/V20_控制检查与调参.md)

## 复现

```powershell
./scripts/simulate.ps1
./scripts/simulate.ps1 -Only tb_l20_plant
./scripts/build.ps1 -ProjectSettings
python scripts/verify_project.py --export
python scripts/package_project.py
```

研究目录和历史 V20 审计用于追溯，不能作为本版实机或鲁棒稳定证明。初版增益搜索会重新选择原模型参数，不应覆盖本次用户实机配置。

