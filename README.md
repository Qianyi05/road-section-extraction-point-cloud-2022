# 基于点云数据的道路纵横断面提取

本仓库为 2022 年中国大学生创新创业训练计划项目“基于点云数据道路纵横断面的自动提取”的代码整理版本。

这个项目用于从道路点云数据中提取道路纵断面和横断面。程序会从 SQLite 数据库读取点云点，通过 Open3D 交互窗口选择两个点作为道路纵断面方向线，然后按设定间距计算纵断面点和对应位置的横断面点，并导出结果数据。

## 仓库文件

```text
.
├── road.py              # 主程序：读取数据库、选择纵断面线、计算并导出纵横断面
├── open3d_notes.py      # Open3D 学习/实验脚本，也包含早期点云入库逻辑
└── requirements.txt     # Python 依赖
```

## 数据说明

本仓库只保存代码，不保存点云数据和数据库文件。运行前需要另外准备点云数据库文件：

```text
db_road.db
```

并将它放在项目根目录，也就是和 `road.py` 同一级目录。`road.py` 默认读取项目根目录下的 `db_road.db`。

数据库中核心表为 `tbl_Points`，字段包括：

```text
ID_pnt, X, Y, Z, R, G, B
```

其中：

- `ID_pnt` 是点号
- `X, Y, Z` 是点坐标
- `R, G, B` 是点颜色，数据库中为 Open3D 使用的 0 到 1 归一化颜色值

如果需要重新生成数据库，可以参考 `open3d_notes.py` 中的早期入库逻辑。原始点云文本数据格式大致为：

```text
X Y Z R G B
```

## 环境要求

建议使用 Python 3.10 到 3.12。安装依赖：

```bash
python3 -m pip install -r requirements.txt
```

依赖主要包括：

- `open3d`
- `numpy`
- `matplotlib`

## 运行方法

在项目根目录执行：

```bash
python3 road.py
```

程序会打开 Open3D 窗口。选择两个点作为道路纵断面线后，程序会计算纵断面和横断面，并将横断面结果保存到：

```text
output/sectionData.txt
```

如果想读取数据库中的全部点，可以运行：

```bash
python3 road.py --max-points 0
```

如果想指定输出文件：

```bash
python3 road.py --output output/my_section.txt
```

## 常用参数

```bash
python3 road.py \
  --direction-dist 20 \
  --cross-dist 3 \
  --cross-length 8 \
  --nearest-count 5
```

参数含义：

- `--direction-dist`：纵断面取点间距，默认 `20`
- `--cross-dist`：横断面取点间距，默认 `3`
- `--cross-length`：横断面单侧长度，默认 `8`
- `--nearest-count`：计算平均高程时使用的最近邻点数，默认 `5`
- `--max-points`：最多读取的点数，默认 `900000`，设为 `0` 表示读取全部
