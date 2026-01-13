# Docker环境配置记录

## 环境信息
- 容器名称: monolane
- 操作系统: Ubuntu 20.04.6 LTS (Focal Fossa)
- 项目路径: /workspace/MonoLaneMapping_C++

## 问题描述
编译时遇到CMake错误：找不到PCL库（Point Cloud Library）
```
CMake Error at CMakeLists.txt:13 (find_package):
By not providing "FindPCL.cmake" in CMAKE_MODULE_PATH this project has
asked CMake to find a package configuration file provided by "PCL", but
CMake did not find one.
```

## 依赖需求
根据CMakeLists.txt分析，项目需要：
- PCL (Point Cloud Library) >= 1.8
- Eigen3

## 解决步骤

### 1. 更新包管理器
```bash
docker exec -it monolane bash -c "apt-get update"
```

### 2. 安装PCL开发库
```bash
docker exec -it monolane bash -c "apt-get install -y libpcl-dev"
```
安装结果：
- 成功安装 libpcl-dev (1.10.0+dfsg-5ubuntu1)
- 自动安装相关依赖，包括 libeigen3-dev (3.3.7-2)
- 总共安装了约827个包及其依赖项

### 3. 验证依赖安装
```bash
# 检查Eigen3库
docker exec -it monolane bash -c "dpkg -l | grep eigen"
```
确认已安装：
- libeigen3-dev (3.3.7-2)
- ros-noetic-eigen-conversions

### 4. 重新配置CMake
```bash
docker exec -it monolane bash -c "cd /workspace/MonoLaneMapping_C++/build && rm -rf * && cmake .."
```
配置成功！检测到：
- PCL version: 1.10.0
- Eigen3 version: 3.3.7
- Build type: Release

### 5. 编译项目
```bash
docker exec -it monolane bash -c "cd /workspace/MonoLaneMapping_C++/build && make -j\$(nproc)"
```
编译成功！生成可执行文件 CatmullRomSpline

## 最终结果

✅ **编译成功！**

安装的关键库版本：
- PCL: 1.10.0
- Eigen3: 3.3.7
- 编译器: GCC 9.4.0

编译产物：
- 可执行文件: `/workspace/MonoLaneMapping_C++/build/CatmullRomSpline`

## 注意事项

1. **可选警告**：在配置过程中会出现一些关于libusb-1.0、pcap、png等的警告，这些是可选的I/O功能，不影响核心编译。

2. **VTK警告**：部分VTK目标文件缺失的警告不影响当前项目编译。

3. **后续使用**：如需进入docker容器进行开发：
   ```bash
   docker exec -it monolane bash
   cd /workspace/MonoLaneMapping_C++
   ```

## 快速命令参考

```bash
# 进入容器
docker exec -it monolane bash

# 重新编译（在容器内）
cd /workspace/MonoLaneMapping_C++/build
make clean
make -j$(nproc)

# 运行程序（在容器内）
cd /workspace/MonoLaneMapping_C++/build
./CatmullRomSpline
```
