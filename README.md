# 激光方窗 · 对焦与快门联锁台（Focus & Shutter Interlock）

激光方窗 Ω=[-0.5,0.5]² 的辐射冷却边值问题求解库 + 对焦/快门联锁状态机 +
HTTP 联锁页面。求解核心为**直链 C++ 共享库**，被 CLI 与 HTTP 服务共同链接，
无外部运行时依赖（仅 POSIX socket 与 C++17 标准库）。

## 1. 物理模型

稳态非线性边值问题

```
−∇²u + ((1+u)^4 − 1)/2 = q                     在 Ω 内
−∂u/∂n = h_side · u                            左/右/下/上四边
```

- 功率 P>0 在孔径 A=[-1/4,1/4]²（面积 1/4）内**均摊**：孔径内 q=4P，孔外 q=0。
- 四边 Robin 换热系数 h∈[0,10]，初值四边 h=8（顺序：左、右、下、上）。
- 辐射项 ((1+u)^4−1)/2 始终存在；h=0 时退化为纯辐射。
- 光学量：孔径内 w = u + c(x²+y²)。畸变 σ 为孔径内 w 减去其均值的均方根。
  最小 σ 的对焦量有闭式解

```
c*   = − Σ(du·ds) / Σ(ds²)
σ*   = sqrt( mean( (du + c*·ds)² ) )
```

  其中 du=u−mean(u)、ds=(x²+y²)−mean(s)，求和遍历孔径内格点。

## 2. 离散化与数值方法

- **单元中心有限体积（默认 `CellCentred`）**：n 阶格 = n×n 个内控体，
  内控体边长 Δ=1/n；内部面通量权重 1/Δ，边界 Robin 面距离半格，对角项加 h。
  另内置两种可切换格式用于交叉验证：虚节点五点差分 `FdGhost`、
  顶点中心有限体积 `FiniteVolume`（`--scheme fd|fv|cc`）。
- Newton 法（解析 Jacobian，带回退线搜索并保持 1+u>0）。
- 每个 Newton 步用 **Jacobi 预条件共轭梯度（无矩阵 matvec）** 求解对称正定
  Jacobian，工作内存 O(n²)。
- 收敛判据用缩放到 PDE 量纲的残差，并含双精度舍入停滞检测。

### 参考场景复现（细格 n=128，容差峰温 ±3e-3、c ±0.03）

| 场景 | 计算值 | 规格参考值 | 结论 |
|---|---|---|---|
| 开光 P=14, h=8 | peak 1.7546 / c 7.636 / σ 0.0185 | 1.756 / 7.62 / 0.019 | 达标锁 c 出光 |
| 左、下改 h=0（保 c） | σ 0.0726 | σ 0.072 | 闭锁，复归仍拒 |
| 四边改 h=0.5（保 c） | σ 0.0473 | σ 0.047 | 闭锁 |
| 同上后复归重选 c | c 5.948 / σ 0.0161 | c 5.95 | 出光 |
| 四边 h=0（纯辐射） | peak 1.9299 | 1.93 | 峰温超限闭锁 |

上限：峰温 1.92、σ 0.035。64 与 128 阶双格都计算，**联锁判定一律以 128 细格为准**。

### 能量平衡

离散积分给出 `输入 P = 边界水冷损失 ∮h u + 体积辐射损失 ∫((1+u)^4−1)/2`，
两阶格相对闭合差均约 5e-14（规格要求 ≤1e-8）。见 `thermal_cli balance`。

### 性能 / 内存（128 阶，单线程）

- 求解墙钟约 0.19 s（HTTP 命令往返 <0.31 s），满足 2 s 返回。
- 求解器工作集约 0.9 MiB，进程实测峰值 RSS ≈ 3.8 MiB，远低于 32 MiB。

## 3. 联锁状态机

三态：`STANDBY`（待机，快门关，c=0）、`LASING`（出光，锁定合规 c）、
`LOCKOUT`（闭锁，快门关，**不自解**）。

- **开光 `light_on`**（仅 STANDBY）：细格取最小 σ 的 c*，峰温/σ 双达标才锁 c
  并开快门；非法或超限**拒收并保持原态**。
- **停光 `stop`**：任意态可回到 STANDBY，c 清零。
- **复归 `reset`**（仅 LOCKOUT）：重新最小化 σ 再判定；达标则恢复出光，
  否则维持闭锁（状态不被清空）。
- **在用改 P / 四边 h / 上限**：非法输入（P≤0、h∉[0,10]、上限非正等）拒收、
  原态保持；合法变更在出光态**保留锁定 c 重算**，一旦超限立即闭锁且不自解；
  闭锁态下的合法变更也会重算刷新指标，但不会自行解除闭锁。
- **重启可读**：每次有效状态/配置变更以 tmp+rename 原子写状态文件；重启时
  确定性重算并重新判定，LASING 焦距与 LOCKOUT 闭锁均可恢复（闭锁不会自解）。

## 4. 目录结构

```
src/solver.hpp/.cpp    共享求解库（三种离散格式、Newton-PCG、能量平衡、σ/c*）
src/interlock.hpp/.cpp 联锁状态机（含快照/恢复）
src/server.cpp         零依赖 HTTP 服务 + 嵌入式联锁页面 + JSON 解析
src/cli.cpp            命令台架（solve / scenario / balance / bench）
web/index.html         联锁控制台（构建时嵌入单一二进制）
scripts/selftest.sh    端到端自测（数值、平衡、状态机、持久化、性能/内存）
Dockerfile, docker-compose.yml   容器化启动（32 MiB 内存上限）
```

## 5. 本地构建与运行

```bash
make            # 产出 build/libthermal_interlock.a、thermal_cli、thermal_interlockd
make test       # 四参考场景（64/128 双格，细格判定）
./build/thermal_cli balance           # 能量平衡（gap < 1e-8）
./build/thermal_cli bench             # 耗时 / 内存自检
./build/thermal_cli solve --P 14 --h 8,8,8,8 --n 128 --scheme cc
./build/thermal_interlockd --port 8080 --state ./state.json   # 起服务
# 浏览器打开 http://localhost:8080
bash scripts/selftest.sh             # 44 项端到端断言
```

HTTP 接口：

- `GET  /api/status`：当前状态与细格指标。
- `POST /api/command`：`{"cmd":"light_on"|"stop"|"reset"}`。
- `POST /api/config`：部分更新 `{"P":..,"h":[l,r,b,t],"limits":{"peak":..,"sigma":..}}`。
  拒收返回 HTTP 400，且不改变运行态。

## 6. Docker Compose

```bash
docker compose up --build      # 打开 http://localhost:8080
```

Compose 同时以 `mem_limit: 32m`（与 swarm `deploy.resources.limits.memory: 32M`）
约束内存；状态写入命名卷 `interlock-state`，容器重启后联锁状态可读。
