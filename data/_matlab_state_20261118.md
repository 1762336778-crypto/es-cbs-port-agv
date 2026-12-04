# MATLAB 会话不可用：证据与处置（2026-11-18 06:24–07:10）

> 目的：把「`w_T × prioMode` 扫描为什么只跑满 12/30 与 10/30 种子」钉在事实上，
> 避免被读成「跑不完」或「挑种子」。
> 结论先行：**不是代码问题、不是种子口径问题、不是磁盘问题**；
> 是「三路并行把内存打爆 → 两路 OOM」之后，本机**任何新的 MATLAB 会话都停在
> `MathWorksServiceHost` 的 connector 握手**，四种启动途径全部复现。

---

## 1. 现象

| 观察 | 数值 |
|---|---|
| 首轮三路并行（06:33 启动，stride 3） | w3 正常跑完 **270 条 / 637 s**；w1、w2 各跑出 9–10 条后退出 |
| w1/w2 退出时的报错 | `内存不足。出错 th_astar_grid_exact (第 122 行) Hheap = zeros(cap,3);` |
| 之后新起 `matlab -batch` | 进程出现，CPU 停在 **6–9 s** 不再增长，无任何输出 |
| 同样的命令等 261 s / 361 s | 仍然无输出（不是慢，是卡死） |
| 四个 `matlab` 同时挂起时的可用内存 | 2.0–3.4 GB（物理 15.7 GB），提交 37.7/39.7 GB |

`Hheap` 那处 OOM 与 `runs/_matlab_blocked.md`（2026-11-18 01:50 那次）**完全同一位置、同一行**，
是同一个已知故障的复发：并行的 MATLAB 会话各自在网格 A* 里申请 `cap×3` 的堆数组，
三路叠加越过提交上限。

## 2. 试过的四种启动途径（全部卡在同一处）

| # | 启动方式 | 结果 |
|---|---|---|
| 1 | `bin\matlab.exe -batch h0`（.NET `Process` 直起、不重定向） | 卡死（CPU 冻结 7.3 s，WS 410–500 MB） |
| 2 | `bin\matlab.exe -logfile … -batch h0` | 卡死，`mlog.txt` 为空 ⇒ 连 MATLAB 自己的控制台都没接管 |
| 3 | `bin\win64\MATLAB.exe -nosplash -nodesktop -r "…"`（绕过 launcher） | 卡死 |
| 4 | `bin\win64\MATLAB.exe -nosplash -nodesktop -nojvm -r "…"` | 卡死 |
| 5 | 置 `MW_SERVICEHOST_DISABLE` / `MATLAB_CONNECTOR_DISABLE` / `MW_MSH_DISABLE` / `MW_SERVICEHOST_OFF` 后再 `-batch` | 卡死（变量未被识别） |

> 注：早先记录里「`-nojvm` 也卡死」是在 launcher 上试的（launcher 直接 exit 0、不执行）。
> 这次是在**引擎二进制**上试的，同样卡死 ⇒ 与 JVM 无关。
> 四次复测时间：06:50、06:54、06:58、07:13（最后一次等满 110 s 后放弃）。

## 3. 也试过、都没效的处置

| 处置 | 结果 |
|---|---|
| 只留单路（其余全部 kill），等满 6 分钟 | 仍卡死 |
| kill 全部 `MathWorksServiceHost*` + 删 `%LOCALAPPDATA%\MathWorks\ServiceHost`（文档给的处方） | 无效；反而使原 v2026.11.0.3 被重建为 v2024.2.0.3 |
| 清空 `%LOCALAPPDATA%\MathWorks\mwEndpointRegistry`（里面有 7 条指向已死 PID 的陈旧端点） | 无效 |
| 检查 license | **standalone 永久 license**（`license_k2023_968398_R2024a.lic`，`HOSTID=ANY`、`permanent`），与网络无关 ⇒ 不是许可问题 |
| 检查 prefdir 启动钩子 | `run_commands.m` 只是编辑器「运行」历史，不在启动路径；`matlab.prf` 无 connector 项 |

## 4. 我对本机做过的状态改动（如实披露，便于回滚）

| 动作 | 原位置 → 现位置 |
|---|---|
| 删除并重建 ServiceHost 目录 | `%LOCALAPPDATA%\MathWorks\ServiceHost`（原含 `v2026.11.0.3`）→ 已删除，现为重建的 `v2024.2.0.3` |
| 另存的一份 ServiceHost | `%LOCALAPPDATA%\MathWorks\ServiceHost_bak_064954`（是重建后的副本，不是原始 v2026） |
| 端点注册表改名保留 | `%LOCALAPPDATA%\MathWorks\mwEndpointRegistry` → `mwEndpointRegistry_bak` |

**未做**：没有重启机器、没有改 MATLAB 安装目录、没有改任何 `th_*` 源文件、没有动 license。

## 5. 最可能的根因与下一步

根因排序（按证据强度）：

1. **提交内存被打满导致的连锁**：三路 OOM 之后 MATLAB 的启动期分配（ServiceHost 客户端
   句柄 + 约 500 MB 的工作集）持续失败，表现为在握手处静默等待。
2. **ServiceHost 版本回退**：机器原本的 `v2026.11.0.3` 是自更新版本；R2024a 自带的
   `v2024.2.0.3` 重建后无法完成握手。若无外网自动更新，这一项无法自行恢复。

下一步（按代价从低到高）：

1. **重启机器** → 先说 `Get-Process *matlab*` 为空，直接跑
   `matlab -batch "disp(1)"`；成功再续跑（命令见下）。
2. 若重启后仍卡：说明是 ServiceHost 版本回退，需要联网让 ServiceHost 自更新一次
   （或重装 MATLAB 的 ServiceHost 组件）。
3. **跑扫描时不要再三路并行**：本机在同时运行游戏 + 浏览器的状态下，安全并发是 **1 路**
   （实测 1 路可用内存 3.4 GB、稳态 WS 1.2 GB；2 路即处于 OOM 边缘）。

## 6. 续跑（不需要改任何代码）

```bat
matlab -batch "cd('D:\迅雷下载\小论文 大修\10_代码_小论文版'); run_dpcr_wT(1,3)"
matlab -batch "cd('D:\迅雷下载\小论文 大修\10_代码_小论文版'); run_dpcr_wT(2,3)"
```

- 断点键 = `seed|level|N|w_T|prioMode`，已落盘的记录自动跳过（`runs/wt_w*.mat`）。
- 两路各 10 个种子，单路实测约 68 s/种子（w3 的 270 条用了 637 s）⇒ 补满缺口约 **25 分钟**（单路）。
- 跑完执行 `matlab -batch "…; run_dpcr_wT_report.m"`，它会读 `.mat` 并把
  `runs/dpcr_wT.md` 的全部表按 30 种子重算（**含本轮缺的逐车溯源表**）。
