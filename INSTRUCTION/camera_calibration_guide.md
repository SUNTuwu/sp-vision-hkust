# 相机标定说明

## 1. 按现场经验的推荐运行逻辑

专门调这个仓库的人给出的操作顺序可以概括成：

1. 先采图
2. 直接跑 `calibration/calibrate_camera.cpp`
3. 把输出的 `camera_matrix` 和 `distort_coeffs` 填回 `configs/calibration.yaml`
4. 再跑 `calibration/calibrate_robotworld_handeye.cpp`
5. 看输出的外参和注释信息是否合理
6. 最后再把结果写入目标机器人实际使用的配置文件

也就是说，他们更推荐的链路不是：

- `capture -> calibrate_camera -> calibrate_handeye`

而是：

- `capture -> calibrate_camera -> 回填 calibration.yaml -> calibrate_robotworld_handeye`

这个顺序和当前代码完全对得上，因为：

- [calibrate_camera.cpp](file:///home/somo/dev/TEST-RV/calibration/calibrate_camera.cpp) 只负责输出内参与畸变
- [calibrate_robotworld_handeye.cpp](file:///home/somo/dev/TEST-RV/calibration/calibrate_robotworld_handeye.cpp) 启动时会主动从 `configs/calibration.yaml` 读取：
  - `pattern_cols`
  - `pattern_rows`
  - `center_distance_mm`
  - `R_gimbal2imubody`
  - `camera_matrix`
  - `distort_coeffs`

所以如果不先把内参回填进去，`calibrate_robotworld_handeye` 就没法按他们的方式正常跑。

## 2. 当前仓库已经改成棋盘格检测

现在这套标定程序已经统一改成：

- `cv::findChessboardCorners(...)`
- `cv::cornerSubPix(...)`

也就是说，**当前仓库默认使用的是棋盘格内角点标定板**，不再是圆点板。

相关程序：

- `calibration/capture.cpp`
- `calibration/calibrate_camera.cpp`
- `calibration/calibrate_handeye.cpp`
- `calibration/calibrate_robotworld_handeye.cpp`

因此你现在准备按现场说法来做时，板型应按下面理解：

- 使用**棋盘格**
- `pattern_cols` 和 `pattern_rows` 表示**内角点数量**
- `center_distance_mm` 表示**相邻内角点之间的实际距离**，也就是常说的方格边长

例如：

- `pattern_cols: 10`
- `pattern_rows: 7`

表示的是：

- 棋盘格内角点为 `10 x 7`
- 不是棋盘黑白格数量为 `10 x 7`
- 实际打印出来的方格数通常是 `11 x 8`

## 3. 这套工程里的标定程序

相关程序都在 `calibration/` 目录下：

- `capture.cpp`：采集标定图片和对应姿态四元数
- `calibrate_camera.cpp`：计算相机内参和畸变系数
- `calibrate_handeye.cpp`：计算手眼外参
- `calibrate_robotworld_handeye.cpp`：联合计算手眼外参，并估计标定板相对世界坐标系的位置

这些可执行程序在 `CMakeLists.txt` 中已经注册：

- `capture`
- `calibrate_camera`
- `calibrate_handeye`
- `calibrate_robotworld_handeye`

## 4. 标定板与输入数据

当前代码默认棋盘格参数在 `configs/calibration.yaml`：

- `pattern_cols: 10`
- `pattern_rows: 7`
- `center_distance_mm: 40`

其中字段含义是：

- `pattern_cols`：棋盘格内角点列数
- `pattern_rows`：棋盘格内角点行数
- `center_distance_mm`：相邻内角点距离，单位 mm

如果你打印的是常规棋盘格，那么这也等价于：

- 方格边长是 `40 mm`

采集程序 `capture` 会在输出目录中保存：

- `1.jpg`、`2.jpg`、`3.jpg` ...：标定图片
- `1.txt`、`2.txt`、`3.txt` ...：和每张图对应的四元数

其中四元数保存顺序是：

- `w x y z`

## 5. 采集流程

先编译工程，再运行采集程序。典型流程如下：

```bash
cmake -B build
make -C build/ -j`nproc`
./build/capture configs/calibration.yaml --output-folder assets/img_with_q
```

运行后：

- 程序会实时显示图像
- 会尝试检测棋盘格内角点
- 会叠加 IMU 欧拉角，便于检查姿态是否正常
- 按 `s` 保存当前图片和四元数
- 按 `q` 退出

采集建议：

- 标定板尽量覆盖图像中心、边缘、四角
- 要有近距离和远距离样本
- 要有不同偏航、俯仰姿态
- 避免所有图片都只在一个位置
- 删除检测失败和明显虚焦样本
- 棋盘格不要太反光，尽量避免过曝
- 最好保证完整棋盘格都在画面中，避免角点缺失

## 6. 内参标定

内参标定程序会读取采集到的图片，检测棋盘格角点，然后调用 OpenCV 的 `cv::calibrateCamera`。

运行命令：

```bash
./build/calibrate_camera assets/img_with_q --config-path configs/calibration.yaml
```

程序输出主要是：

- `camera_matrix`
- `distort_coeffs`
- 重投影误差注释

输出格式类似：

```yaml
# 重投影误差: 0.1944px
camera_matrix: [...]
distort_coeffs: [...]
```

这里现场经验里提到一个很实用的判断：

- 如果是 **6mm 镜头**
- 标定正常时，`camera_matrix` 里的第一个主值通常会在 **1800 左右**
- 常见会看到 `1790+` 这样的数

这不是死规则，但可以作为快速 sanity check：

- 如果你是 6mm 镜头，结果却只跑到 1200 或 2600 这种离谱范围，就要优先怀疑样本、板型、焦距配置或检测是否出了问题

## 7. 必须做的一步：先把内参回填到 `configs/calibration.yaml`

按这套仓库常用的实际操作，`calibrate_camera` 跑完后，不是立刻去写最终机器人配置，而是先把结果补回：

- `configs/calibration.yaml`

也就是把：

- `camera_matrix`
- `distort_coeffs`

补到这个文件里。

原因是：

- `calibrate_robotworld_handeye.cpp` 运行时就是从这个 YAML 读取内参与畸变

所以按现场说法，“先跑内参，再填回 `configs/calibration.yaml`，再跑联合手眼”是完全合理的，而且和当前源码实现一致。

## 8. 联合外参标定

在已经把内参和畸变回填到 `configs/calibration.yaml` 后，运行：

```bash
./build/calibrate_robotworld_handeye assets/img_with_q --config-path configs/calibration.yaml
```

这个程序会：

- 读取 `pattern_cols / pattern_rows / center_distance_mm`
- 读取 `R_gimbal2imubody`
- 读取 `camera_matrix`
- 读取 `distort_coeffs`
- 读取每张图对应的四元数
- 对每张图的棋盘格角点做 `solvePnP`
- 再调用 `cv::calibrateRobotWorldHandEye`
- 最后输出 `R_camera2gimbal` 和 `t_camera2gimbal`

同时会打印一些很有用的注释信息，例如：

- 相机同理想情况的偏角 `yaw / pitch / roll`
- 标定板到世界坐标系原点的水平距离
- 标定板同竖直摆放时的偏角

## 9. 如何理解“标得好不好”

现场经验里提到：

- 如果标得比较好
- 输出注释里的角度偏差通常应该是**零点几度**

这个判断和当前程序输出内容是能对上的，因为 `calibrate_robotworld_handeye.cpp` 会输出：

- `相机同理想情况的偏角: yaw... pitch... roll... degree`

可以这样理解：

- `yaw / pitch / roll` 都在 `0.x°` 量级：通常说明安装外参比较顺、结果比较干净
- 如果某一项偏到好几度：先检查板型、样本覆盖、图片质量、`R_gimbal2imubody` 是否正确

至于平移：

- `t_camera2gimbal` 的数值是否合理，通常要结合你的真实安装位置来看
- 它不一定很小，但应该和相机相对云台的真实机械安装位置在同一个量级

## 10. 相机内参和外参最终放在哪儿

### 10.1 标定阶段

标定阶段先放在：

- `configs/calibration.yaml`

这里主要放：

- 标定板规格
- `R_gimbal2imubody`
- 标定阶段用的 `camera_matrix`
- 标定阶段用的 `distort_coeffs`

### 10.2 运行阶段

最终真正给算法读取的内外参，通常还是要写回各机器人自己的 YAML，例如：

- `configs/standard3.yaml`
- `configs/standard4.yaml`
- `configs/sentry.yaml`
- `configs/uav.yaml`
- `configs/example.yaml`
- `configs/demo.yaml`

这些文件里常见字段有：

- `R_gimbal2imubody`
- `camera_matrix`
- `distort_coeffs`
- `R_camera2gimbal`
- `t_camera2gimbal`

## 11. 这些参数被谁读取

自瞄模块和打符模块都会读取这些字段。

主要读取位置：

- `tasks/auto_aim/solver.cpp`
- `tasks/auto_buff/buff_solver.cpp`

读取关系可以概括为：

- `camera_matrix` + `distort_coeffs`：用于 `solvePnP`
- `R_camera2gimbal` + `t_camera2gimbal`：把目标点从相机坐标系变换到云台坐标系
- `R_gimbal2imubody`：结合 IMU 四元数，把云台坐标系继续变换到世界坐标系

## 12. 推荐按这套仓库实际落地

如果你准备按现场那个人说的方式来，现在可以直接按棋盘格流程执行：

1. 确认 `configs/calibration.yaml` 中的板参数和相机采集参数
2. 按棋盘格内角点参数准备标定板并采集数据
3. 运行 `calibrate_camera`
4. 检查 `camera_matrix` 第一个值是否合理，6mm 镜头通常约 1800 左右
5. 把 `camera_matrix` 和 `distort_coeffs` 回填到 `configs/calibration.yaml`
6. 运行 `calibrate_robotworld_handeye`
7. 看输出的 `yaw / pitch / roll` 是否在零点几度量级
8. 看 `t_camera2gimbal` 是否和机械安装位置量级一致
9. 把最终结果写入目标机器人实际使用的 `configs/*.yaml`

## 13. 最简结论

如果只记这几句：

- 他们推荐的实际流程是：`calibrate_camera -> 回填 calibration.yaml -> calibrate_robotworld_handeye`
- 当前源码已经支持的是**棋盘格内角点**
- `pattern_cols / pattern_rows` 表示的是**内角点数**，不是黑白格子数
- 6mm 镜头时，`camera_matrix` 第一个值通常在 1800 左右
- 标得比较好时，输出的安装偏角通常在 `0.x°` 量级
