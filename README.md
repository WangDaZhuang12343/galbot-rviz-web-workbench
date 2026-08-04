# Galbot RViz Web Workbench

Galbot One Golf 的本地网页关节仿真工作台。页面提供标准三维模型、21 个关节目标控制、腿部三关节升降联动、整机身高预览、版本冲突保护和 CSV 导出。

## 安全边界

- 默认只监听 `127.0.0.1:9000`。
- 状态只保存在本机内存，不连接 ROS 控制话题或真实硬件。
- 页面中的目标值不是编码器反馈，也不代表碰撞、负载、力矩或稳定性安全。
- 整机身高根据标准视觉模型估算，范围约为 `1.039~1.688 m`，不是实机标定值。

## 运行

环境要求：Python 3.10+，以及可导入 `rclpy` 和 ROS 2 消息包的 ROS 2 Humble 环境。

```bash
source /opt/ros/humble/setup.bash
python3 scripts/web_joint_workbench.py
```

浏览器访问：<http://127.0.0.1:9000>

三维渲染依赖浏览器从 CDN 加载 Three.js、URDFLoader 和 Lucide；标准 GLB 模型已经包含在仓库中。

## 测试

```bash
python3 -m unittest discover -s test -p 'test_*.py' -v
node --check web/app.js
```

## 目录

```text
galbot_one_golf.urdf       关节与腿部运动学合同
scripts/                   本地 HTTP 服务、运动学和输入校验
web/                       前端与标准 GLB 模型
test/                      运动学和标准模型回归测试
```

该发布快照不包含原工程中体积较大的精细 OBJ、Isaac USD、MuJoCo 和重复 ROS 模型导出物。

## 许可与来源

标准网页模型的来源版本和每个网格的 SHA256 记录在 `web/standard/manifest.json`。项目随附 Apache License 2.0，使用和再分发时请保留来源、许可及修改说明。
