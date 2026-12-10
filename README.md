# Rizon 4s + 两轴 wrist：9-DoF 的 MuJoCo 模型（0° 和 90° mount）

> **末端工具默认不装。** 线阵探头的 body `linear_probe` 在两个 XML 里都被注释掉了（在 body `probe_roll_output` 里），因为不同项目装的末端不同。要用探头，把那段注释去掉即可，`acoustic_tcp` 也会回来。工具的安装点是 site `tool_flange`（roll 输出件远端面的中心，z 沿 roll 轴朝外）。下面带「探头」的描述都是指去掉注释以后。

Flexiv Rizon 4s（J1–J7）加两轴 wrist（J8 pitch、J9 roll）和线阵探头，一共 9 个转动关节。两种安装方式各一个模型：

| mount | 机器人 | 带地面和灯光的场景 |
|---|---|---|
| 0°（wrist 与法兰同轴） | `rizon4s_wrist_9dof_mount0.xml` | `scene_mount0.xml` |
| 90°（L 形支架） | `rizon4s_wrist_9dof_mount90.xml` | `scene_mount90.xml` |

两个模型共用 `meshes/`（二进制 STL，单位米）。两者的手臂、wrist、探头完全相同，只差法兰到 wrist 底座的固定变换和 wrist 底座的外观网格。

## 用法

```bash
pip install mujoco
python -m mujoco.viewer --mjcf scene_mount0.xml
```

不加控制时手臂会在重力下落下去。下面这段把手臂放到 Home（探头竖直朝下）并用重力补偿停住：

```python
import mujoco
import mujoco.viewer

model = mujoco.MjModel.from_xml_path("scene_mount0.xml")
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        data.ctrl[:] = data.qfrc_bias      # 9 个力矩电机，单位 N·m
        mujoco.mj_step(model, data)
        viewer.sync()

print(data.site("tool_flange").xpos)        # 工具安装面中心（去掉探头注释后还有 acoustic_tcp）
```

## 模型里有什么

| # | 关节 / 电机 | 轴 | 范围（rad） | 力矩电机的控制范围（N·m） |
|---|---|---|---|---|
| 1 | `joint1` | z | ±2.8798 | ±123 |
| 2 | `joint2` | y | ±2.3562 | ±123 |
| 3 | `joint3` | z | ±3.0543 | ±64 |
| 4 | `joint4` | y | −1.9548 … 2.7751 | ±64 |
| 5 | `joint5` | z | ±3.0543 | ±39 |
| 6 | `joint6` | y | −1.4835 … 4.6251 | ±39 |
| 7 | `joint7` | z | ±3.0543 | ±39 |
| 8 | `wrist_pitch_joint`（J8） | y | ±1.5708 | ±12 |
| 9 | `wrist_roll_joint`（J9） | z | ±3.1416 | ±12 |

- **连杆**：`base_link`、`link1`–`link7`、`flange`、`wrist_base`、`wrist_pitch_link`、`probe_roll_output`、`linear_probe`。总质量 21.922 kg，法兰以外 1.204 kg（都含探头；探头注释掉以后法兰以外是 0.871 kg）。
- **电机**：每个关节一个力矩电机，名字和关节相同，`data.ctrl` 的顺序就是上表的顺序。没有位置控制器。
- **site `tool_flange`**：在 `probe_roll_output` 上，位置 (0, 0, 0.197) m，是 roll 输出件远端面的中心，z 沿 roll 轴朝外。末端工具装在这里。
- **site `acoustic_tcp`**（只有去掉探头注释后才有）：探头声学面的中心，朝向和 `linear_probe` 相同；探头沿它的 −z 方向指向被扫描的表面。
- **keyframe `home`**：探头竖直朝下、J8 = J9 = 0。两个 mount 的 Home 关节角不同，但探头位姿相同，声学面中心在基座坐标系的 (0.6780, 0.0506, 0.2231) m。
- **基座**：`base_link` 固定在世界坐标原点，z 向上。

## 用之前要知道的

1. **机器人自己的碰撞体互不碰撞**（`contype="2" conaffinity="1"`），只和环境碰撞。环境里的 geom 用默认的 `contype="1"` 就会和机器人相碰。
   wrist 上相邻零件的碰撞体本来就是重叠的，所以不要把机器人的 `contype` 改回 1。
2. **碰撞体在 geom group 3，默认不显示**；在 viewer 左侧的 Group enable 里打开 Geom 3 可以看到。外观网格在 group 2。
3. **碰撞体的形状**：手臂 8 个连杆各一个凸包；wrist 底座和 pitch 连杆是盒子，roll 输出是圆柱；探头只有声学面一片薄盒子（`acoustic_face`），探头本体没有碰撞体。
4. **声学面的接触参数**是 `friction="0.01 0.005 0.0001" solref="0.02 0.5"`，其余碰撞体用 MuJoCo 的默认值。
5. **求解设置**：时间步 1 ms、`implicitfast` 积分器、椭圆摩擦锥，写在机器人文件的 `<option>` 里。
6. **关节没有阻尼、摩擦和转子惯量**（`damping`、`frictionloss`、`armature` 都是 0）。真实的手臂有，需要的话自己加。
7. **质量和惯量是名义值，不是辨识结果。** wrist 和探头是把 1.204 kg 按名义比例分给 4 个连杆，惯量是各向同性的。
8. **手臂的运动学是名义值。** 和从实机导出的手臂模型相比，这里的法兰沿 J7 轴要近约 39 mm；哪一个对应真实的手臂没有查证。要和实机对照时先确认这一点。
9. **wrist 底座的外观网格减过面**（139 万个三角形减到 15 万个），只影响外观。0° mount 的转接盘只有外观，没有质量和碰撞体。
10. **要 7-DoF 或 8-DoF**：把 `wrist_pitch_joint` 和 `wrist_roll_joint` 两个 `<joint>`（以及对应的 `<motor>`、keyframe 里的后两个数）删掉是 wrist 锁住的 7-DoF；只删 `wrist_roll_joint` 是只有 pitch 的 8-DoF。质量不变。

## 核对

用 MuJoCo 3.8.0 检查过（更早的版本没有测）：

| | 0° | 90° |
|---|---:|---:|
| 和原仿真的编译模型在 500 个随机姿态上比，连杆位置最大差（微米） | 0.49 | 0.46 |
| 质量矩阵最大相对差 | 3.4×10⁻⁷ | 3.3×10⁻⁷ |
| 重力力矩最大差（N·m） | 7.6×10⁻⁶ | 7.4×10⁻⁶ |
| Home 时的接触数 | 0 | 0 |
| 用上面的重力补偿在 Home 保持 5 s 后的关节漂移（rad） | 0 | 0 |
| 不加力矩自由下落 3 s，数值保持有限 | 是 | 是 |

viewer 窗口本身没有打开测试过；上面例子里其余的代码都跑过。
