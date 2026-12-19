# 新项目接入

## 先验证公开 CMake 目标

在 MRLib 根目录执行，选择尚不存在的目标文件夹：

```powershell
$libraryRoot = (Get-Location).Path
$projectRoot = Join-Path $env:TEMP 'mr-consumer'
Copy-Item -LiteralPath 'examples/host_project' -Destination $projectRoot -Recurse
cmake -S $projectRoot -B "$projectRoot/build" -G Ninja "-DMR_LIBRARY_ROOT=$libraryRoot"
cmake --build "$projectRoot/build"
ctest --test-dir "$projectRoot/build" --output-on-failure
```

[主机项目](../examples/host_project/CMakeLists.txt) 只链接公开 target，验证底盘运动学、旋转库、云台生命周期、姿态估计器配置、一阶系统的阶跃响应与监控、MRLink 初始化，不需要 HAL。

## 再接板级工程

先用 CubeMX 生成可编译的 `firmware/<board>` 工程。将 MRLib 作为子模块固定在 `libraries/MRLib`，按[模板说明](../examples/project_template/README.md)复制所需的 `app`、`board`、`cmake/mr_sources.cmake`。保留本板 HAL、启动文件、链接脚本和工具链。逐项核对定时器、DMA RAM、端点名和任务启动，避免重复加入 BSP 源码。

先验证只读反馈和任务心跳，再按机构验证授权、失联和输出。固件链接成功不能代替板上验收。详见[板级接入](BOARD_INTEGRATION.md)。
