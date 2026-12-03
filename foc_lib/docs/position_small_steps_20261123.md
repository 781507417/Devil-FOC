# 小角度位置残差：核心命令路径探针（2026-11-23）

用户反馈级联位置模式在停止后发出小角度目标时也可能留下几度残差，
上位机数值/曲线与实体指示针均能看到。因此不能把现象全部归因于
Ki=0 控制器经过限幅后保留反算积分的问题，也不能只解释成显示精度。

本探针未访问设备，未改动生产代码。它检查实际 `foc_step()` 的
位置→速度→电流给定、目标更新及 STOP/START 状态路径；**没有建立电气或机械对象**。

## 方法和覆盖范围

源码：[`tests/probe_small_position.c`](../tests/probe_small_position.c)。
探针通过正常接口初始化电机，夹具直接提供已校准/已对齐标志；随后：

- 编码器固定为 0 rad、0 rad/s，每个电流拍提供新数据。
- 两路 ADC 固定为校准零偏，测得电流为零；PWM/使能回调不连接任何设备。
- 电流环按 20 kHz 执行，位置/速度环按 1 kHz 执行，每个场景运行 12 s。
- 两组外环：默认速度 PI `.02/.2`、位置 P `5`；历史实测 RAM 配置速度
  PI `.4/2`、位置 P `10`。其余条件统一为电流 PI `.6/25`、Iq 给定限幅 1 A、
  速度限幅 5 rad/s，方便单独比较外环。`default` 行**不代表全部板级出厂参数**。
- 每组测试 1°、3°、5°；每个角度测试 STOP 后启动、每 100 ms 重发同一目标、
  运行中的位置目标更新、速度→位置切换、STOP 后再次启动，共 30 个场景。
- 速度→位置场景先保持 `.1 rad/s` 目标 0.5 s，以建立非零速度积分；
  位置→位置场景先运行零目标 0.1 s；STOP 重启场景先运行非零目标 0.1 s。

每个场景记录 9 个时间点及一行摘要，并断言未故障、请求电流不下降、
小信号段符合 P×PI 公式、最终超过 0.1 A 请求值，以及 STOP 清除速度积分并关闭输出。
公式比较范围为预计请求电流小于 0.9 A，避免将限幅后的反算状态与未限幅解析式混用。

## 实际结果

全部 30 个场景通过。下表是 STOP 后启动的**电流给定**，不是测得或实际流过电机的电流。
时间以第一次 `foc_step()` 为 0；控制器第一次执行已经包含一个 1 ms 的积分增量。

| 外环参数 | 目标步长 | 首拍 Iq 给定/A | 到 0.1 A 所需时间/s | 到 0.2 A 所需时间/s |
|---|---:|---:|---:|---:|
| 默认 | 1° | 0.001762782 | 5.629 | 11.359 |
| 默认 | 3° | 0.005288348 | 1.809 | 3.719 |
| 默认 | 5° | 0.008813912 | 1.045 | 2.191 |
| 历史实测 | 1° | 0.070162237 | 0.086 | 0.372 |
| 历史实测 | 3° | 0.210486710 | 0 | 0 |
| 历史实测 | 5° | 0.350811154 | 0 | 0 |

无运动、无饱和时，电流给定符合：

```text
Iq[n] = 已保留的速度积分
      + Kposition × 角度误差 × (Kspeed_P + Kspeed_I × 0.001 × (n + 1))
```

其中 `n` 是从零开始的外环更新序号。实测最大公式偏差小于 `4.9e-5 A`。
重复发送同一位置目标、运行中从零位置目标改成小目标，以及 STOP 重启的曲线一致。
速度→位置保留速度积分；STOP 则清零，重启后重新累积。所覆盖路径中没有数度位置死区，
也没有每次目标更新或每个控制周期清掉速度积分的现象。

## 修改前后对照证据

另用此次改动前的本地快照分别编译 `foc.c`、`foc_ctrl.c` 及对应头文件，
其余观察器/无感源文件使用相同当前源码。两版探针均通过，**302 行输出逐行完全一致**。
这是所覆盖的小角、未经过位置输出饱和的路径对照，不是对其他状态或所有 PID 行为的等价证明。

快照位置：`../../.offline_algorithms_baseline_20261123/core/`。

| 文件/产物 | SHA-256 |
|---|---|
| 快照 `src/foc.c` | `6CA631EBAF88155F3357837EB08122B37C9F55671CF7A947750A9A0EB303BD79` |
| 快照 `src/foc_ctrl.c` | `E231C30784CFA1F851B9B4B0976DE5693171073E2B7186F7A8304C1CD492306D` |
| 永久路径探针源码 | `BA89E7D0833029F9404043D53794DB62B6A78F33D43E04B9487FA7F5126ABBFE` |
| 当前/快照/永久路径三份 CSV | `FDA00F470AB964D6B640494EBAB7AB6B21E8B3D531E2BDAA9FB21A30A2A0218F` |

本次输出分别为 `.build/probe_small_position.csv`、
`.build/probe_small_position_baseline.csv`、`.build/probe_small_position_permanent.csv`。
永久路径版本已重新编译运行，结果与前两份均一致。CSV 字节哈希会受到输出编码及换行方式影响，
跨平台比较应优先比较解码后的行内容。

## 复现

在 `foc_lib` 根目录的 PowerShell 中运行，需要可用的本机 GCC：

```powershell
New-Item -ItemType Directory -Path .build -Force | Out-Null
gcc -std=c99 -O2 -Wall -Wextra -Werror -pedantic -I include `
    src/foc.c src/foc_ctrl.c src/foc_observer.c src/foc_sensorless.c `
    tests/probe_small_position.c -lm -o .build/probe_small_position.exe
if ($LASTEXITCODE -ne 0) { throw 'probe compilation failed' }
& .build/probe_small_position.exe | Set-Content -LiteralPath .build/probe_small_position.csv
if ($LASTEXITCODE -ne 0) { throw 'probe assertions failed' }
Select-String -LiteralPath .build/probe_small_position.csv -Pattern '^summary'
```

若本地改动前快照仍在，可重建对照。该快照不随 Git 仓库提供：

```powershell
$baselineRoot = '../../.offline_algorithms_baseline_20261123/core'
gcc -std=c99 -O2 -Wall -Wextra -Werror -pedantic `
    -I "$baselineRoot/include" -I include `
    "$baselineRoot/src/foc.c" "$baselineRoot/src/foc_ctrl.c" `
    src/foc_observer.c src/foc_sensorless.c tests/probe_small_position.c `
    -lm -o .build/probe_small_position_baseline.exe
if ($LASTEXITCODE -ne 0) { throw 'baseline compilation failed' }
& .build/probe_small_position_baseline.exe |
    Set-Content -LiteralPath .build/probe_small_position_baseline.csv
if ($LASTEXITCODE -ne 0) { throw 'baseline assertions failed' }
Compare-Object (Get-Content -LiteralPath .build/probe_small_position.csv) `
    (Get-Content -LiteralPath .build/probe_small_position_baseline.csv)
```

最后一条命令无输出表示行内容相同。探针没有集成主回归 runner，可单独执行。

## 结论边界与后续核对

探针未发现所覆盖条件下的核心目标/积分路径错误，不能确定实机几度残差的原因。
ADC 始终等于零偏且无电气对象，内环可能达到电压限幅；这里的 Iq 给定不代表实际电流，
更不能据此推导实际力矩、静摩擦、位置精度或闭环稳定性。0.1 A/0.2 A 只是诊断阈值，
不是从电机资料或实测辨识得到的摩擦值。

默认外环的初始位置等效刚度是 `5 × .02 = .1 A/rad`，明显低于电流柔顺模式
常用的 `3 A/rad`；历史实测外环则为 `10 × .4 = 4 A/rad`。
这说明比较模式时必须同时核对实际生效增益。最后一次保存的实机证据显示配置仅在 RAM、
Flash 参数区为空，因此重启恢复默认是一个需要排查的可能性，不能断言用户发生过这种情况。

若历史实测增益确已生效，在持续 3°误差且速度反馈为零时，应立即请求约 0.2105 A，
之后以约 1.047 A/s 增长，约 0.754 s 达到 1 A 给定限幅。后续实机应同时记录位置目标/误差、
速度反馈、Iq 目标和 Iq 实际值，以区分目标/实际参数/状态链路，与电流跟踪/换相/负载侧因素。
静摩擦或完整电气机械模型的结果属于独立实验，不能由本探针替代。
