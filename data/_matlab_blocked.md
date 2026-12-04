# MATLAB 会话无法启动：证据与处置（2026-11-18 01:00–01:50）

> 目的：把"为什么 50 种子主表只跑到 16/600"钉在事实上，避免被读成"跑不完"。
> 结论先行：**不是代码问题、不是内存不够、不是磁盘满、不是种子口径问题**；
> 是 MATLAB 的 `MathWorksServiceHost` 起不来，`matlab.exe` 在 connector 握手处挂死。
> 另一个 agent（lead 侧）独立得到同一结论，并给出同样的处置顺序。

## 1. 现象

| 观察 | 数值 |
|---|---|
| 新起 `matlab.exe -batch "disp(1)"` | 进程出现、CPU 停在 **7–11 s** 不再增长，无任何输出 |
| 同样的命令，等到 90 s / 150 s / 180 s | 仍然无输出（不是慢，是卡死） |
| `-nojvm` | 同样卡死 ⇒ 不是 JVM 初始化 |
| 干净 env（cmd 里 `set no_proxy=` 后启动） | 同样卡死 |
| `cmd /c ... > file 2>&1` 重定向 | 同样卡死 |
| `-prefdir C:\temp\mpfx`（全新 prefdir） | 同样卡死，prefdir 都没被创建 |
| 直接调 `bin\win64\MATLAB.exe -batch ...` | 立刻 exit 0 但不执行命令（引擎二进制不认 `-batch`） |
| `MathWorksServiceHost` 日志末尾 | 反复 `Connector status: STILL_RUNNING (Connector process ID = …)`，以及 `STOPPED #2 (configuration_admin …)` |

## 2. 排除项（都测过）

| 假设 | 证据 | 判定 |
|---|---|---|
| 内存不足 | 可用物理内存 3.5–4.9 GB；提交 32.5/39.7 GB；页面文件仅用 18.6% | 否 |
| 提交上限 | 距 commit limit 还有 7 GB | 否 |
| 磁盘满 | C: 剩 22.9 GB、D: 剩 120 GB | 否 |
| prefdir 损坏 | 换全新 `-prefdir` 仍卡死 | 否 |
| pref 缓存被锁 | `epfwk_cache-*.json` 可独占打开（未被占用） | 否 |
| 环境变量重复键 | `Get-ChildItem env:` 抛"已添加了具有相同键的项"，但清理后仍卡死 | 否（是问题，但不是本问题的原因）|
| 网络/许可证服务器 | `www.mathworks.com:443` 连通 | 否 |
| 并发会话数 | 卡死发生在只有 3 个 MATLAB 会话（属另一路 agent）时 | 否 |

## 3. 时间线

| 时间 | 事件 |
|---|---|
| 00:40–00:46 | MATLAB 正常：`disp(version)`、`collect_ref30`、50 种子分段启动都成功 |
| 00:52–00:56 | `run_cmp_tables50` 跑完（92.6 s，exit 0）——**50 种子的表 VII 截断口径 + 表 IX 等级口径在这里落盘** |
| ~00:57 | 两路分段同时 `OOM`：`th_astar_grid_exact` 里 `Hheap = zeros(cap,3)` 分配失败，MATLAB 报「内存不足」退出 |
| 00:57 之后 | **任何**新 MATLAB 会话都卡死在 connector 握手；期间起过 4 路 watchdog，每次探测都会再拉起一组卡住的 `MathWorksServiceHost` |

## 4. 处置（按 lead 给的顺序，**等 TARI 三个会话退出后**才做）

1. 现在起**完全不要探测 MATLAB**（每探一次多一组卡住的 ServiceHost）。
2. TARI 的 `run_tari_zero` 三个会话（PID 4640 / 9384 / 52488）退出后：
   - `Get-Process MathWorksServiceHost* | Stop-Process -Force`
   - 删除 `%LOCALAPPDATA%\MathWorks\ServiceHost\v2026.11.0.3\`（MATLAB 会重建）
   - 用**一条**命令验证：`matlab -batch "disp(1)"` —— 成功才继续，失败就停手回报
3. 验证通过后起 **3 路**（不是 4 路，避免再 OOM），按 `runs/_dir50_assign.json` 的
   均衡分配跑满 600 次：
   - `v1`：19 个种子，估计 7271 s
   - `v2`：16 个种子，估计 7346 s
   - `v3`：15 个种子，估计 7394 s
   （按既有 30 种子的逐种子实测耗时做 LPT 均衡，新增 20 个种子按 440 s/种子估）

## 5. 已经落盘、不受影响的东西

| 文件 | 内容 |
|---|---|
| `runs/ref30_dir.mat` | 既有 30 种子 360 条记录（表 A 12 格逐格相同、`dir_ref.csv` 360 条逐条一致） |
| `runs/stats50_pending.md` | 30 种子完整统计 + 检验力分析（Python 生成，已与 MATLAB 结果交叉校验） |
| `runs/cmp50_t7t9.mat/.log` | 50 种子表 VII（截断口径）+ 表 IX（等级口径）原始数据（**按 lead 指示不进交付表**） |
| `runs/dir50_w1..w4.mat` | 50 种子主表的 16 条已完成记录（续跑时按 key 跳过） |
