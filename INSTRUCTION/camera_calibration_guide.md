# 相机标定说明

## 1. 这套工程里如何做相机标定

本仓库的标定分成三步：

1. 采集标定数据
2. 计算相机内参
3. 计算相机外参（相机到云台）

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

## 2. 标定板与输入数据

代码里使用的是**对称圆点阵列**，不是普通棋盘格。

默认标定板参数在 `configs/calibration.yaml`：

- `pattern_cols: 10`
- `pattern_rows: 7`
- `center_distance_mm: 40`

采集程序 `capture` 会在输出目录中保存：

- `1.jpg`、`2.jpg`、`3.jpg` ...：标定图片
- `1.txt`、`2.txt`、`3.txt` ...：和每张图对应的四元数

其中四元数保存顺序是 `w x y z`。

## 3. 采集流程

先编译工程，然后运行采集程序。典型流程如下：

```bash
cmake -S . -B build
cmake --build build -j
./build/capture configs/calibration.yaml --output-folder assets/img_with_q
```

运行后：

- 程序会实时显示图像
- 会尝试检测圆点板
- 会叠加 IMU 欧拉角，便于检查姿态是否正常
- 按 `s` 保存当前图片和四元数
- 按 `q` 退出

采集建议：

- 让标定板覆盖图像中心、边缘、四角
- 保证有近距离和远距离样本
- 保证有不同俯仰、偏航姿态
- 避免所有图片都只在一个位置和角度
- 删除检测失败或明显模糊的样本

## 4. 内参标定

内参标定程序会读取采集到的图片，检测圆点板，然后调用 OpenCV 的 `cv::calibrateCamera`。

运行示例：

```bash
./build/calibrate_camera assets/img_with_q --config-path configs/calibration.yaml
```

输出内容主要是两项：

- `camera_matrix`
- `distort_coeffs`

同时程序会打印重投影误差注释，格式类似：

```yaml
# 重投影误差: 0.1944px
camera_matrix: [...]
distort_coeffs: [...]
```

说明：

- `camera_matrix` 是相机内参矩阵
- `distort_coeffs` 是畸变系数
- 重投影误差越小通常越好，一般先重点关注采集质量和样本覆盖是否充分

## 5. 外参标定

### 5.1 手眼标定

在已经有内参和畸变参数后，运行：

```bash
./build/calibrate_handeye assets/img_with_q --config-path configs/calibration.yaml
```

这个程序会：

- 读取 `configs/calibration.yaml` 中的标定板参数
- 读取 `R_gimbal2imubody`
- 读取刚得到的 `camera_matrix`
- 读取刚得到的 `distort_coeffs`
- 读取每张图对应的四元数
- 通过 `solvePnP` 求出标定板相对相机的位姿
- 通过 `cv::calibrateHandEye` 计算相机到云台的外参

输出字段主要是：

- `R_gimbal2imubody`
- `R_camera2gimbal`
- `t_camera2gimbal`

其中：

- `R_camera2gimbal`：相机坐标系到云台坐标系的旋转
- `t_camera2gimbal`：相机坐标系原点在云台坐标系中的平移，单位是米

### 5.2 联合标定

如果你还想同时估计标定板相对世界坐标系的位置，可以运行：

```bash
./build/calibrate_robotworld_handeye assets/img_with_q --config-path configs/calibration.yaml
```

它也会输出：

- `R_camera2gimbal`
- `t_camera2gimbal`

并额外打印注释信息，例如：

- 相机相对理想安装姿态的偏角
- 标定板到世界坐标系原点的水平距离
- 标定板相对竖直摆放时的偏角

如果你的目标只是让自瞄/打符正常使用，通常 `calibrate_handeye` 的结果已经够用。

## 6. 相机内参和外参放在哪儿

### 6.1 标定输入配置

标定程序默认使用的输入配置文件是：

- `configs/calibration.yaml`

这个文件主要放：

- 标定板规格
- `R_gimbal2imubody`
- 相机采集参数
- CAN 相关参数

它是**标定过程使用的配置**，不是最终运行机器人时唯一使用的配置。

### 6.2 运行时配置

真正给算法模块读取的内外参，通常放在各机器人自己的 YAML 里，例如：

- `configs/standard3.yaml`
- `configs/standard4.yaml`
- `configs/sentry.yaml`
- `configs/uav.yaml`
- `configs/example.yaml`
- `configs/demo.yaml`

这些文件里常见的标定字段有：

- `R_gimbal2imubody`
- `camera_matrix`
- `distort_coeffs`
- `R_camera2gimbal`
- `t_camera2gimbal`

也就是说，**标定程序跑完后，通常需要把结果拷贝到目标机器人对应的 YAML 配置文件中**。

## 7. 这些参数被谁读取

自瞄模块和打符模块都会读取这些字段。

主要读取位置：

- `tasks/auto_aim/solver.cpp`
- `tasks/auto_buff/buff_solver.cpp`

读取关系可以概括为：

- `camera_matrix` + `distort_coeffs`：用于 `solvePnP`
- `R_camera2gimbal` + `t_camera2gimbal`：把目标点从相机坐标系变换到云台坐标系
- `R_gimbal2imubody`：结合 IMU 四元数，把云台坐标系继续变换到世界坐标系

## 8. 推荐落地方式

建议按下面顺序操作：

1. 在 `configs/calibration.yaml` 中确认标定板尺寸和采集硬件参数
2. 用 `capture` 采集一组质量足够的图片和四元数
3. 运行 `calibrate_camera` 得到 `camera_matrix` 和 `distort_coeffs`
4. 把内参结果先补到 `configs/calibration.yaml`
5. 再运行 `calibrate_handeye` 或 `calibrate_robotworld_handeye`
6. 把最终的 `camera_matrix`、`distort_coeffs`、`R_camera2gimbal`、`t_camera2gimbal` 写入目标机器人配置文件
7. 用实际运行入口对应的 YAML 启动程序验证效果

## 9. 最简结论

如果只回答“内参和外参放在哪儿”，可以直接记成：

- 标定时先放在 `configs/calibration.yaml`
- 最终运行时放在各机器人自己的 `configs/*.yaml`
- 关键字段是 `camera_matrix`、`distort_coeffs`、`R_camera2gimbal`、`t_camera2gimbal`

