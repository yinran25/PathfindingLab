# Pathfinding Lab

本项目为北京大学2026年春季数据结构与算法（B）课程的课程作业

Pathfinding Lab 是一个使用 Python 与 Pygame 开发的二维寻路算法可视化工具。程序在相同地图、起终点和寻路物体半径下，同时运行规则网格 A* 与基于约束 Delaunay 三角剖分的 TA*，动态展示两种地图表示对搜索空间、扩展状态数、运行时间和最终路径质量的影响。

![项目主界面](docs/images/main-interface.png)

## 1. 项目背景

规则网格是游戏寻路中常见的地图表示：结构简单、邻接关系明确，但表示精度受网格尺寸限制，面积较大的空旷区域也会产生大量节点。导航网格直接描述连续可行走空间，通常需要更少的状态，却需要额外解决三角剖分、点定位、通道搜索和路径恢复问题。

本项目希望回答以下问题：

- 同一多边形地图使用网格和导航网格表示时，状态数量有何差异？
- 普通 A* 能否直接应用于三角形导航网格？
- 物体半径、网格精度和障碍几何会如何影响搜索结果？


## 2. 核心功能

- 左右同屏运行 Grid A* 和 TA*，使用相同输入进行公平比较；
- 支持在任一画布中依次点击起点和终点；
- 支持快速动画、慢速动画、暂停、单步、重置和切换地图；
- 快速动画在 5 秒内展示完整搜索结果；
- 单步后，本轮扩展状态和新加入前沿的状态会闪烁；
- 支持调整圆形寻路物体半径，并同步重建两种地图表示；
- 展示状态空间规模、扩展数、生成数、最大前沿、纯搜索时间和路径长度；
- 提供 7 张预设地图，包括矩形障碍、非矩形障碍、狭窄通道、多路径场景、密集障碍和复杂迷宫；
- 搜索逻辑与 Pygame 界面解耦，算法通过生成器逐步输出状态。

### 可视化颜色

| 颜色 | 含义 |
|---|---|
| 黑色 | 原始障碍 |
| 灰色 | 物体半径导致的额外禁区 |
| 蓝色 | 已扩展状态 |
| 橙色 | 开放集合中的待搜索状态 |
| 红色 | 当前扩展状态 |
| 紫色 | 最终路径 |
| 绿色/红色圆点 | 起点/终点 |

## 3. 课程知识点与核心算法

### 3.1 图与邻接关系

项目构造了两种不同的隐式图：

- Grid A*：节点为可通行网格，边为最多 8 个相邻网格；
- TA*：基础区域为导航三角形，可跨越的非约束公共边构成三角形之间的 portal。

网格使用坐标二元组作为节点；导航网格使用三角形 ID，并保存邻接三角形与公共边。邻接关系均按需遍历，不额外构造稠密邻接矩阵。

### 3.2 优先队列

两种搜索都使用 Python `heapq` 实现最小优先队列，按照：

```text
f(n) = g(n) + h(n)
```

选择下一状态。队列项额外保存插入序号，在优先级相同时保持稳定顺序。

### 3.3 Grid A*

规则网格支持 8 方向移动：

- 水平或垂直代价为 `cell_size`；
- 对角移动代价为 `sqrt(2) × cell_size`；
- 如果对角方向两侧的正交网格存在阻塞，则禁止切角。

启发函数采用与八邻接代价匹配的 Octile Distance：

```text
h = D × max(dx, dy) + (sqrt(2) - 1) × D × min(dx, dy)
```

其中 `D` 为网格边长。

网格栅格化使用面积占用率：障碍和半径禁区占网格有效面积超过 75% 时，该格才被判定为不可通行。每个网格的占用比例保存在 `blocked_ratio` 中。

### 3.4 配置空间与物体半径

程序将圆形物体转换为点状物体进行搜索：

1. 障碍向外膨胀一个物体半径；
2. 地图边界向内收缩一个物体半径；
3. 剩余区域作为物体圆心的可行走空间。

该过程使用 Shapely 完成多边形 buffer、union 和 difference。Grid A* 与 TA* 共享同一配置空间。

### 3.5 约束 Delaunay 三角剖分

项目使用开源 `tri` 库构建 CDT。该库不包含在本仓库中，需要使用者按运行指南自行 clone：

1. 将自由空间外环和障碍内环转换为点与约束线段；
2. 增量插入顶点并通过边翻转维护 Delaunay 性质；
3. 插入约束线段，对其穿过的 cavity 重新三角剖分；
4. 过滤无限三角形和非自由空间三角形；
5. 提取三角形邻接关系和可通行 portal。

项目还提供了几何谓词兼容层：一般情况使用双精度浮点运算，接近共线或共圆时使用 `Decimal` 高精度重新计算方向和外接圆测试。

### 3.6 Sector 点定位

地图被划分为 `10 × 8` 个 sector。每个 sector 保存中心点所在三角形作为种子。查询起终点时：

1. 根据坐标常数时间找到对应 sector；
2. 从种子三角形向目标点附近的邻接三角形行走；
3. 使用集合记录已访问三角形，避免循环；
4. 行走失败时回退到遍历所有三角形。

回退策略保证启发式优化失效时仍可完成定位。

### 3.7 Triangulation A*

普通 A* 不能简单地把“一个三角形”视为一个唯一状态，因为进入同一三角形的入口边和父通道不同，最终真实路径长度也可能不同。

TA* 状态包含：

```text
当前三角形、入口 portal、父状态、g 下界、h 下界、祖先三角形集合
```

同一三角形允许对应多个搜索状态；祖先集合禁止单条通道重复经过同一个三角形，防止无限环路。

对子状态，启发值为目标点到入口 portal 的最短欧氏距离。累积代价使用多个安全下界的最大值：

```text
g(child) = max(
    起点到 child 入口边的距离,
    g(parent) + parent 入口边到 child 入口边的距离,
    g(parent) + h(parent) - h(child)
)
```

TA* 首次到达目标三角形时不会立即结束，而是构建三角形通道并运行漏斗算法，得到该通道的真实路径长度。搜索继续进行，直到开放队列中最小的 `f` 下界不可能产生更短路径。

### 3.8 漏斗算法

TA* 得到的是三角形序列，而不是最终折线路径。相邻三角形的公共边组成 portal 序列，漏斗算法维护：

- 漏斗顶点 `apex`；
- 左边界；
- 右边界；
- 已确定的路径拐点。

新 portal 会逐步收紧漏斗；当左右边界交叉时，对侧端点成为必须经过的路径拐点，并重新建立漏斗。算法结束后删除重复点和共线冗余点。

漏斗算法在给定通道中的时间复杂度为 `O(k)`，其中 `k` 是 portal 数量。

## 4. 主要数据结构

| 数据结构 | 用途 |
|---|---|
| `heapq` 最小堆 | A* 与 TA* 的开放集合 |
| `set` | Grid A* 关闭集合、TA* 祖先环检测、动画状态集合 |
| `dict` | `g_score`、父节点、三角形索引、邻接关系和 portal |
| 不可变 `frozenset` | TA* 状态的祖先三角形集合 |


## 5. 复杂度分析

设：

- `V`、`E` 为搜索图节点数和边数；
- `R × C` 为网格规模；
- `n` 为 CDT 约束顶点数；
- `T` 为导航三角形数；
- `k` 为最终通道 portal 数；
- `S` 为 sector 数。

| 模块 | 时间复杂度 | 空间复杂度 |
|---|---:|---:|
| 网格构建 | `O(RC × 几何判定代价)` | `O(RC)` |
| Grid A* | `O((V+E) log V)` | `O(V)` |
| CDT 构建 | 典型约 `O(n log n)`，约束插入依赖几何分布 | `O(n+T)` |
| Sector 预处理 | 当前实现约 `O(S×T)` | `O(S)` |
| 点定位 | 平均为局部 walk；最坏回退 `O(T)` | `O(T)` |
| 漏斗算法 | `O(k)` | `O(k)` |
| TA* | 取决于生成的通道状态数；最坏可能高于 `O(T)` | 同状态数 |

TA* 允许同一三角形以不同入口和父链重复出现，因此其理论状态空间可能较大；项目通过祖先环排除、距离下界和当前最佳路径进行剪枝。

## 6. 工程结构

```text
PathfindingLab/
├── app.py                         # 程序入口
├── geompreds.py                   # tri 使用的高精度几何谓词兼容层
├── pathfinding_demo/
│   ├── config.py                  # 窗口与动画参数
│   ├── geometry/
│   │   └── primitives.py          # 基础计算几何
│   ├── maps/
│   │   ├── schema.py              # 地图和配置空间
│   │   └── presets.py             # 预设地图
│   ├── grid/
│   │   ├── model.py               # 网格构建与邻接
│   │   └── astar.py               # Grid A*
│   ├── navmesh/
│   │   ├── builder.py             # CDT 导航网格适配
│   │   ├── point_location.py      # Sector 点定位
│   │   ├── ta_star.py             # TA*
│   │   └── funnel.py              # 漏斗算法
│   ├── search/
│   │   └── events.py              # 统一搜索事件
│   └── ui/
│       └── application.py         # Pygame 界面
├── third_party/                   # 本地第三方依赖目录（不提交 Git）
│   ├── README.md                  # 外部依赖下载说明
│   └── tri/                       # 用户自行 clone 的 CDT 库
├── docs/images/                   # README 截图
├── requirements.txt               # Python 依赖
├── LICENSE                        
└── README.md
```


## 7. 运行环境

推荐环境：

- Windows 10/11；
- Python 3.12；
- Pygame CE 2.5.7；
- Shapely 2.1.2；

### Windows PowerShell

```powershell
git clone https://github.com/bmmeijers/tri.git third_party/tri
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe app.py
```

### macOS / Linux

```bash
git clone https://github.com/bmmeijers/tri.git third_party/tri
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python app.py
```

程序默认从 `third_party/tri/src` 加载 `tri`。
如果希望把 `tri` clone 到其他位置，可设置 `TRI_SRC` 环境变量，使其指向 `tri` 仓库中的 `src` 目录：

```powershell
$env:TRI_SRC = "D:\libraries\tri\src"
.\.venv\Scripts\python.exe app.py
```

```bash
export TRI_SRC=/path/to/tri/src
python app.py
```


## 8. 使用方法

1. 在左侧或右侧地图中点击起点；
2. 再次点击选择终点，另一侧自动使用相同坐标；
3. 选择“快速动画”“慢速动画”或“下一步”；
4. 使用“暂停”停止自动播放；
5. 使用“重置”清除搜索状态；
6. 使用“切换地图”浏览不同场景；
7. 拖动半径滑块，观察障碍膨胀及通道关闭。

快速动画会在 5 秒内展示结果；慢速动画默认每 `0.16 s` 推进一步。

## 9. 项目亮点

- 直观展示了TA\*在搜索状态数，路径真实性，运行效率上的优势
- 将图搜索与计算几何结合，完成 CDT、点定位和漏斗路径恢复；
- 同一输入下同屏展示两种表示，结果具有可比性；
- 通过生成器实现算法与界面解耦；；
- 对共线、共圆、空自由空间和非法起终点等边界情况进行了处理。

## 10. 参考资料与开源声明

### 论文

1. Douglas Jon Demyen, *Efficient Triangulation-Based Pathfinding*, University of Alberta, 2007。
2. Andreas Koefoed-Hansen, *Representations for Path Finding in Planar Environments*, Aarhus University, 2012。

### 开源代码与依赖

- `tri`：Martijn Meijers，约束 Delaunay 三角剖分纯 Python 库 <https://github.com/bmmeijers/tri> 
- Pygame CE：用于窗口、输入和二维绘制。
- Shapely：用于多边形缓冲、布尔运算和面积计算。

本项目通过 `pathfinding_demo/navmesh/builder.py` 适配外部 `tri` 库，并在仓库根目录的 `geompreds.py` 中提供近退化几何谓词兼容层。Grid A*、TA* 状态搜索、点定位、漏斗路径恢复、事件模型和界面逻辑位于 `pathfinding_demo/`。

## 11. AI 工具使用声明

本项目开发过程中使用了 **OpenAI Codex（基于 ChatGPT 模型）** 作为辅助工具，主要用于：

- 使用pygame构建GUI
- 文档润色
- 对核心算法代码进行模块化封装

以下核心算法部分由本人独立完成

- 基于网格的A*算法
- 点定位算法，TA*算法和漏斗算法

所有AI生成的代码均经过人工Review
## 12. 开源许可证

本项目采用 [MIT License](LICENSE) 开源。

