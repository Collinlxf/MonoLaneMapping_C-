# Catmull-Rom Spline C++ Implementation

本项目实现了 Catmull-Rom 样条曲线的 C++ 版本,用于车道线拟合和可视化。

## 功能特性

- **CatmullRomSplineList**: 标准 Catmull-Rom 样条插值,支持张力参数 (tau)
- **CentripetalCatmullRomSpline**: 向心 Catmull-Rom 样条插值,避免自相交 (alpha 参数化)
- 支持读取 `.pcd` 点云文件
- 生成可视化结果对比图

## 依赖项

- **PCL (Point Cloud Library)** >= 1.8
- **Eigen3** >= 3.0
- **CMake** >= 3.10
- **Python3** (用于绘图)
  - pandas
  - matplotlib

## 项目结构

```
MonoLaneMapping_C++/
├── CMakeLists.txt          # CMake 构建配置
├── README.md               # 本文件
├── include/                # 头文件目录
│   └── catmull_rom_spline.h
├── src/                    # 源文件目录
│   ├── catmull_rom_spline.cpp
│   └── main.cpp
└── build/                  # 构建目录
```

## 编译与运行

### 在 Docker 环境中编译

```bash
# 进入项目目录
cd /data/work/github/MonoLaneMapping_C++

# 创建并进入构建目录
mkdir -p build && cd build

# 配置 CMake
cmake ..

# 编译
make -j$(nproc)
```

### 运行程序

```bash
# 在 build 目录下运行,指定数据路径
./CatmullRomSpline /data/work/github/MonoLaneMapping

# 或者使用默认路径 (相对路径 ../examples/data/)
./CatmullRomSpline
```

### 生成可视化图片

程序会自动生成 Python 脚本和数据文件,运行以下命令生成图片:

```bash
# 在 build 目录下
python3 plot_results.py
```

生成的图片保存为 `catmull_rom_comparison.png`

## 算法说明

### Catmull-Rom Spline (tau 参数化)

- **tau = 0.5**: 标准 Catmull-Rom 样条
- **tau = 0.1**: 更松弛的曲线
- **tau = 1.0**: 更紧密的曲线

公式:
```
P(t) = tau * [(-t³ + 2t² - t)P₀ + ((2-tau)t³ + (tau-3)t² + 1)P₁ 
       + ((tau-2)t³ + (3-2tau)t² + tau*t)P₂ + (tau*t³ - tau*t²)P₃]
```

### Centripetal Catmull-Rom Spline (alpha 参数化)

- **alpha = 0.0**: 均匀参数化
- **alpha = 0.5**: 向心参数化 (推荐,避免循环和尖角)
- **alpha = 1.0**: 弦长参数化

使用 Barry-Goldman 金字塔算法进行插值。

## 输出文件

- `catmull_rom_data.csv`: 包含所有点云数据和样条曲线点
- `plot_results.py`: 自动生成的 Python 绘图脚本
- `catmull_rom_comparison.png`: 可视化对比图

## API 使用示例

```cpp
#include "catmull_rom_spline.h"

// 准备控制点
std::vector<Eigen::Vector3d> control_points = {
    {0.0, 0.0, 0.0},
    {1.0, 2.0, 0.0},
    {3.0, 2.0, 0.0},
    {4.0, 0.0, 0.0}
};

// 创建标准 Catmull-Rom 样条
CatmullRomSplineList cr_spline(control_points, 0.5);
std::vector<Eigen::Vector3d> points = cr_spline.getPoints(20);

// 创建向心 Catmull-Rom 样条
CentripetalCatmullRomSpline ccr_spline(control_points, 0.5);
std::vector<Eigen::Vector3d> centripetal_points = ccr_spline.getPoints(20);
```

## 扩展开发

项目采用头文件和源文件分离的设计,便于后续扩展:

1. 在 `include/` 目录添加新的头文件
2. 在 `src/` 目录添加对应的实现文件
3. 在 `CMakeLists.txt` 的 `SOURCES` 中添加新文件

### 可能的扩展方向

- 添加 B-Spline 实现
- 添加 Bezier 曲线
- 实现曲线优化算法
- 添加更多的可视化选项
- 支持实时曲线编辑

## 参考文献

- Catmull, E., & Rom, R. (1974). "A class of local interpolating splines"
- Yuksel, C., Schaefer, S., & Keyser, J. (2011). "Parameterization and applications of Catmull-Rom curves"

## 许可证

与 MonoLaneMapping 项目保持一致

## 作者

基于 MonoLaneMapping Python 版本改编为 C++ 实现
