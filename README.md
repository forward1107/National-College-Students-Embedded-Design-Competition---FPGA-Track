# 2026 嵌入式芯片与系统设计竞赛 FPGA 赛道

2026 年 第九届全国大学生嵌入式芯片与系统设计竞赛 FPGA 创新设计赛道（高云 GW2A）项目记录。

- 项目：基于国产 FPGA 的旋转倒立摆实时姿态控制系统
- 平台：高云 GW2A
- 获奖：全国三等奖
- 技术报告：`2026GW/技术文档-基于国产FPGA的旋转倒立摆实时姿态控制系统.pdf`
- 工程与源码：`2026GW/v22_traj/`

## 目录

```text
2026GW/
├─ 技术文档-基于国产FPGA的旋转倒立摆实时姿态控制系统.pdf
└─ v22_traj/
   ├─ README.md          # 版本说明、参数、引脚、复现步骤
   ├─ test_lqr_AI_v22.gprj
   ├─ test_lqr_AI_v22.fs
   ├─ src/               # Verilog / SystemVerilog 源码
   ├─ sim/               # testbench、仿真
   ├─ tools/             # 上位机与调参工具
   ├─ scripts/           # 构建与仿真脚本
   ├─ docs/              # 验证与参数记录
   ├─ research/          # 建模与研究脚本
   └─ backup/            # 历史备份
```

## 这是什么

这是一个基于高云 GW2A FPGA 的旋转倒立摆控制器：使用编码器反馈、LQR 控制、串口调参和 OLED 显示，完成倒立摆的起摆、平衡与位置保持。具体版本说明、参数、引脚定义与复现步骤见 `2026GW/v22_traj/README.md`。

## 重新生成与仿真

在 `2026GW/v22_traj/` 目录下：

```powershell
./scripts/simulate.ps1
./scripts/build.ps1 -ProjectSettings
```

构建所需的 Gowin 工具链需自行安装；仓库中不包含 `impl/` 与 `sim/build/` 等构建生成目录，打开工程后重新综合/布局布线即可。
