/**
 * @file auto_aim_debug_mpc.cpp
 * @brief 自瞄调试程序（带 MPC 轨迹规划）
 *
 * 这个程序是自瞄系统的调试版本，包含可视化功能。
 * 主要功能：相机采集图像 → YOLO检测装甲板 → 跟踪预测 → MPC规划 → 控制云台
 *
 * 程序结构：
 *   - 主线程：负责图像采集、目标检测、跟踪、可视化
 *   - Plan线程：负责轨迹规划、云台控制、数据记录
 */

// ==================== 第三方库头文件 ====================
#include <fmt/core.h>    // fmt 格式化库，比 printf 更安全更快
#include <fmt/format.h>  // fmt 格式化功能

#include <atomic>                 // 原子变量，用于线程间安全通信
#include <chrono>                 // 时间库，用于计时和延时
#include <nlohmann/json.hpp>      // JSON 库，用于数据记录
#include <opencv2/opencv.hpp>     // OpenCV，用于图像处理和显示
#include <thread>                 // 线程库，用于多线程

// ==================== 项目自定义头文件 ====================
#include "io/camera.hpp"                      // 相机驱动，读取图像
#include "io/gimbal/gimbal.hpp"               // 云台通信，收发控制指令
#ifdef USE_ROS2
#include "io/ros2/ros2.hpp"                   // ROS2通信，发布装甲板状态
#endif
#include "tasks/auto_aim/planner/planner.hpp" // MPC 轨迹规划器
#include "tasks/auto_aim/solver.hpp"          // 坐标解算器（相机→云台→世界坐标系）
#include "tasks/auto_aim/tracker.hpp"         // 目标跟踪器（EKF 滤波）
#include "tasks/auto_aim/yolo.hpp"            // YOLO 神经网络检测器
#include "tools/exiter.hpp"                   // 退出信号处理（Ctrl+C）
#include "tools/img_tools.hpp"                // 图像绘制工具
#include "tools/logger.hpp"                   // 日志工具
#include "tools/math_tools.hpp"               // 数学工具函数
#include "tools/plotter.hpp"                  // 数据绘图工具（用于调参）
#include "tools/thread_safe_queue.hpp"        // 线程安全队列
#include "tools/visualizer_3d.hpp"            // 3D 可视化工具

// 让我们可以写 10ms 而不是 std::chrono::milliseconds(10)
using namespace std::chrono_literals;

/**
 * 命令行参数定义
 * 格式："{参数名 | 默认值 | 说明}"
 *
 * 用法示例：
 *   ./auto_aim_debug_mpc                      # 使用默认配置 configs/sentry.yaml
 *   ./auto_aim_debug_mpc configs/standard.yaml  # 使用指定配置
 *   ./auto_aim_debug_mpc --help               # 显示帮助
 */
const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/sentry.yaml | 位置参数，yaml配置文件路径 }";

/**
 * @brief 主函数
 * @param argc 命令行参数个数
 * @param argv 命令行参数数组
 */
int main(int argc, char * argv[])
{
  // ==================== 1. 初始化工具类 ====================

  // Exiter: 监听 Ctrl+C 信号，让程序可以优雅退出
  // 当用户按 Ctrl+C 时，exiter.exit() 返回 true
  tools::Exiter exiter;

  // Plotter: 实时数据绘图工具，用于调参时观察曲线
  // 会把数据发送到一个 Python 绑图程序显示
  tools::Plotter plotter;

  // Visualizer3D: 3D 坐标系可视化，显示相机、云台、目标的空间关系
  // 参数是窗口大小：1200x800 像素
  tools::Visualizer3D visualizer(1200, 800);

  // ==================== 2. 解析命令行参数 ====================

  // OpenCV 提供的命令行解析器
  cv::CommandLineParser cli(argc, argv, keys);

  // 获取第一个位置参数（配置文件路径）
  auto config_path = cli.get<std::string>(0);

  // 如果用户请求帮助或没有提供配置路径，打印帮助信息并退出
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  // ==================== 3. 初始化硬件接口 ====================

  // Gimbal: 云台通信类
  // 功能：
  //   - 接收云台状态（yaw/pitch 角度、角速度、弹速、弹量）
  //   - 发送控制指令（目标角度、是否开火）
  // 通信方式：串口 → 电控板 → 云台电机
  io::Gimbal gimbal(config_path);

  // Camera: 相机驱动类
  // 功能：
  //   - 打开工业相机
  //   - 读取图像帧
  //   - 获取时间戳（用于同步）
  io::Camera camera(config_path);

#ifdef USE_ROS2
  // ROS2: ROS2通信类
  // 功能：
  //   - 发布装甲板检测状态到 /armor_detected_count 话题
  //   - 供导航等其他节点订阅
  io::ROS2 ros2;
#endif

  // ==================== 4. 初始化自瞄算法模块 ====================

  // YOLO: 神经网络检测器
  // 功能：输入图像 → 输出检测到的装甲板列表
  // 参数2 (true): 是否打印详细信息
  // 内部使用 OpenVINO 加速推理
  auto_aim::YOLO yolo(config_path, true);

  // Solver: 坐标解算器
  // 功能：
  //   - 相机坐标系 ↔ 云台坐标系 ↔ 世界坐标系 转换
  //   - 计算装甲板在 3D 空间中的位置
  //   - 重投影（3D 点投影回图像）
  auto_aim::Solver solver(config_path);

  // Tracker: 目标跟踪器
  // 功能：
  //   - 使用扩展卡尔曼滤波 (EKF) 跟踪目标
  //   - 预测目标未来位置（考虑运动模型）
  //   - 处理目标丢失、重新识别等情况
  auto_aim::Tracker tracker(config_path, solver);

  // Planner: MPC 轨迹规划器
  // 功能：
  //   - 根据目标位置，规划云台运动轨迹
  //   - 输出：yaw/pitch 的角度、角速度、角加速度
  //   - 判断是否开火（目标在瞄准范围内）
  // MPC = Model Predictive Control（模型预测控制）
  auto_aim::Planner planner(config_path);

  // ==================== 5. 创建线程间通信队列 ====================

  // ThreadSafeQueue: 线程安全队列
  // 用于主线程（检测）和 Plan 线程（控制）之间传递目标信息
  //
  // 模板参数：
  //   - std::optional<auto_aim::Target>: 存储的数据类型
  //     - 有目标时：包含 Target 对象
  //     - 没目标时：std::nullopt
  //   - true: 使用阻塞模式（队列为空时 front() 会等待）
  //
  // 构造参数 (1): 队列最大长度为 1（只保留最新目标）
  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);

  // 初始化队列：先放一个 nullopt（表示还没检测到目标）
  target_queue.push(std::nullopt);

  // ==================== 6. 启动 Plan 线程 ====================

  // 原子变量：用于通知 Plan 线程退出
  // std::atomic 保证多线程读写安全，不需要加锁
  std::atomic<bool> quit = false;

  // 创建 Plan 线程
  // [&] 表示 lambda 捕获外部所有变量的引用
  auto plan_thread = std::thread([&]() {
    // 记录线程启动时间，用于计算相对时间
    auto t0 = std::chrono::steady_clock::now();

    // 记录上一次的弹量，用于检测是否发射了子弹
    uint16_t last_bullet_count = 0;

    // ========== Plan 线程主循环 ==========
    // 循环频率约 100Hz（每 10ms 执行一次）
    while (!quit) {
      // ----- 6.1 获取目标和云台状态 -----

      // 从队列获取最新的目标（由主线程放入）
      // front() 返回队列头部元素，不移除
      auto target = target_queue.front();

      // 获取云台当前状态
      // gs (gimbal state) 包含：
      //   - yaw, pitch: 当前角度（弧度）
      //   - yaw_vel, pitch_vel: 当前角速度（弧度/秒）
      //   - bullet_speed: 弹速（米/秒）
      //   - bullet_count: 已发射弹量
      auto gs = gimbal.state();

      // ----- 6.2 MPC 规划 -----

      // 调用规划器，计算控制指令
      // 输入：目标信息、弹速
      // 输出 plan 包含：
      //   - control: 是否控制云台（有目标时为 true）
      //   - fire: 是否开火
      //   - yaw, yaw_vel, yaw_acc: yaw 轴的角度、角速度、角加速度
      //   - pitch, pitch_vel, pitch_acc: pitch 轴同理
      //   - target_yaw, target_pitch: 目标角度（供调试）
      auto plan = planner.plan(target, gs.bullet_speed);

#ifdef USE_ROS2
      // 获取当前速度指令（来自 ROS2 的 /cmd_vel 话题）
      auto [vx, vy] = ros2.get_cmd_vel();
#else
      float vx = 0.0f, vy = 0.0f;
#endif

      // ----- 6.3 发送控制指令到云台 -----

      // 发送指令：控制标志、开火标志、yaw/pitch 的角度/速度/加速度
      gimbal.send(
        plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
        plan.pitch_acc, vx, vy);

      // ----- 6.4 检测是否发射了子弹 -----

      // 如果弹量增加了，说明刚刚发射了一发子弹
      auto fired = gs.bullet_count > last_bullet_count;
      last_bullet_count = gs.bullet_count;

      // ----- 6.5 记录数据用于调参 -----

      // 创建 JSON 对象存储本帧数据
      nlohmann::json data;

      // 记录时间（秒）
      data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);

      // 记录云台实际状态
      data["gimbal_yaw"] = gs.yaw;
      data["gimbal_yaw_vel"] = gs.yaw_vel;
      data["gimbal_pitch"] = gs.pitch;
      data["gimbal_pitch_vel"] = gs.pitch_vel;

      // 记录目标角度（期望云台转到这个角度）
      data["target_yaw"] = plan.target_yaw;
      data["target_pitch"] = plan.target_pitch;

      // 记录规划输出（发送给云台的指令）
      data["plan_yaw"] = plan.yaw;
      data["plan_yaw_vel"] = plan.yaw_vel;
      data["plan_yaw_acc"] = plan.yaw_acc;

      data["plan_pitch"] = plan.pitch;
      data["plan_pitch_vel"] = plan.pitch_vel;
      data["plan_pitch_acc"] = plan.pitch_acc;

      // 记录开火状态
      data["fire"] = plan.fire ? 1 : 0;    // 是否请求开火
      data["fired"] = fired ? 1 : 0;       // 是否实际发射

      // ----- 6.6 打印日志 -----

      // 弧度转角度的系数：180/π ≈ 57.296
      const double rad2deg = 57.29577951308232;

      // 格式化目标角度字符串（有目标时显示角度，无目标时显示 N/A）
      auto target_pitch_str = plan.control && target.has_value()
                                ? fmt::format("{:.3f} rad/{:.3f} deg", plan.target_pitch,//弧度
                                               plan.target_pitch * rad2deg)//角度
                                : "N/A";
      auto target_yaw_str = plan.control && target.has_value()
                               ? fmt::format("{:.3f} rad/{:.3f} deg", plan.target_yaw,
                                              plan.target_yaw * rad2deg)
                               : "N/A";

      // 打印角度信息到日志
      tools::logger()->info(
        "[Angles] gimbal yaw {:.3f} rad/{:.3f} deg pitch {:.3f} rad/{:.3f} deg | target yaw {} "
        "pitch {} | plan yaw {:.3f} rad/{:.3f} deg pitch {:.3f} rad/{:.3f} deg",
        gs.yaw, gs.yaw * rad2deg, gs.pitch, gs.pitch * rad2deg, target_yaw_str, target_pitch_str,
        plan.yaw, plan.yaw * rad2deg, plan.pitch, plan.pitch * rad2deg);

      // ----- 6.7 记录 EKF 状态（用于分析跟踪效果）-----

      if (target.has_value()) {
        // ekf_x() 返回 EKF 状态向量：[x, vx, y, vy, z, vz, theta, omega]
        // 索引 4, 5: z 坐标和 z 方向速度
        data["target_z"] = target->ekf_x()[4];   // 目标高度
        data["target_vz"] = target->ekf_x()[5];  // 目标垂直速度
      }

      if (target.has_value()) {
        // 索引 7: omega (角速度)，表示目标旋转速度
        data["w"] = target->ekf_x()[7];
      } else {
        data["w"] = 0.0;
      }

      // 发送数据到绘图工具
      plotter.plot(data);

      // ----- 6.8 控制循环频率 -----

      // 休眠 10ms，使循环频率约为 100Hz
      std::this_thread::sleep_for(10ms);
    }
  });
  // Plan 线程启动完成，现在有两个线程在并行运行

  // ==================== 7. 主线程：视觉处理循环 ====================

  // 存储相机图像
  cv::Mat img;

  // 存储图像时间戳
  std::chrono::steady_clock::time_point t;

  // ========== 主循环 ==========
  // 当 exiter.exit() 返回 true（用户按 Ctrl+C）时退出
  while (!exiter.exit()) {
    // ----- 7.1 读取相机图像 -----

    // 从相机读取一帧图像和对应的时间戳
    camera.read(img, t);

    // ----- 7.2 获取云台姿态 -----

    // 获取时间戳 t 时刻的云台姿态四元数
    // 由于通信延迟，需要用时间戳做插值/外推
    auto q = gimbal.q(t);

    // 获取云台当前状态（用于可视化）
    auto gs = gimbal.state();

    // ----- 7.3 更新坐标变换 -----

    // 设置云台到世界坐标系的旋转矩阵
    // 这样后续解算就知道相机当前朝向哪里
    solver.set_R_gimbal2world(q);

    // ----- 7.4 YOLO 检测 -----

    // 输入图像，输出检测到的装甲板列表
    // 每个 Armor 包含：
    //   - 四个角点的像素坐标
    //   - 装甲板类型（大/小）
    //   - 数字标签（1-5 英雄/工程/步兵...）
    //   - 颜色（红/蓝）
    auto armors = yolo.detect(img);

#ifdef USE_ROS2
    // ----- 7.4.1 发布装甲板检测状态到ROS2 -----
    // 发布检测到的装甲板数量，0表示未检测到
    ros2.publish_armor_count(static_cast<int>(armors.size()));
#endif

    // ----- 7.5 目标跟踪 -----

    // 输入检测到的装甲板和时间戳，输出跟踪的目标列表
    // Tracker 会：
    //   - 使用 EKF 滤波平滑位置
    //   - 预测目标运动
    //   - 处理遮挡、丢失等情况
    auto targets = tracker.track(armors, t);

    // ----- 7.6 更新目标队列 -----

    // 把目标放入队列，供 Plan 线程读取
    if (!targets.empty())
      target_queue.push(targets.front());  // 有目标：放入第一个目标
    else
      target_queue.push(std::nullopt);     // 无目标：放入 nullopt

    // ----- 7.7 可视化（仅当有目标时）-----

    if (!targets.empty()) {
      auto target = targets.front();

      // --- 绘制所有装甲板位置（绿色）---
      // armor_xyza_list() 返回目标所有装甲板的位置
      // 对于步兵：4 块装甲板围绕中心旋转
      // xyza = [x, y, z, angle]
      std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
      for (const Eigen::Vector4d & xyza : armor_xyza_list) {
        // 把 3D 装甲板重投影回图像平面
        auto image_points =
          solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
        // 绘制装甲板四个角点（绿色）
        tools::draw_points(img, image_points, {0, 255, 0});
      }

      // --- 绘制瞄准点（红色）---
      // debug_xyza 是规划器选择要瞄准的装甲板位置
      Eigen::Vector4d aim_xyza = planner.debug_xyza;
      auto image_points =
        solver.reproject_armor(aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
      // 绘制瞄准装甲板（红色）
      tools::draw_points(img, image_points, {0, 0, 255});

      // --- 更新 3D 可视化 ---
      auto plan = planner.plan(std::make_optional(target), gs.bullet_speed);

      // 目标在世界坐标系中的位置
      Eigen::Vector3d target_xyz_in_world = aim_xyza.head(3);

      // 转换到云台坐标系（用于显示相对位置）
      // R.transpose() 是旋转矩阵的逆
      Eigen::Vector3d target_xyz_in_gimbal = solver.R_gimbal2world().transpose() * target_xyz_in_world;

      // 更新 3D 可视化器
      visualizer.update(
        solver.R_camera2gimbal(),   // 相机到云台的旋转
        solver.t_camera2gimbal(),   // 相机到云台的平移
        solver.R_gimbal2world(),    // 云台到世界的旋转
        target_xyz_in_gimbal,       // 目标在云台坐标系的位置
        target_xyz_in_world,        // 目标在世界坐标系的位置
        gs.yaw,                     // 云台当前 yaw
        gs.pitch,                   // 云台当前 pitch
        plan.target_yaw,            // 目标 yaw
        plan.target_pitch           // 目标 pitch
      );

      // 显示 3D 可视化窗口
      visualizer.show("3D Coordinate System");
    }

    // ----- 7.8 显示图像 -----

    // 缩小图像到 50%（减少显示开销）
    cv::resize(img, img, {}, 0.5, 0.5);

    // 显示重投影结果窗口
    cv::imshow("reprojection", img);

    // 等待 1ms，处理窗口事件
    // waitKey 返回按下的键值
    auto key = cv::waitKey(1);

    // 按 'q' 键退出
    if (key == 'q') break;
  }

  // ==================== 8. 清理和退出 ====================

  // 通知 Plan 线程退出
  quit = true;

  // 等待 Plan 线程结束
  // joinable() 检查线程是否可以 join
  // join() 阻塞直到线程执行完毕
  if (plan_thread.joinable()) plan_thread.join();

  // 发送停止指令给云台
  // 所有参数为 0/false：停止控制、停止开火、角度归零,导航速度也归零
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0, 0.0, 0.0);

  return 0;
}
