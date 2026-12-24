# 检查报告：so101

生成于 2026-12-24T01:47:26，furdf 0.6.1。结论：通过。

## 1. 问题汇总

共 0 个错误、3 个警告、90 个提示。
- [警告 W101] joint[elbow_flex].zero_offset_deg：零位读数 180.2° 在这个关节的限位 [-10, 180]° 之外
  - 改法：核对读数和限位哪个写错了；读数本来就有测量误差、略超一点的可以不管这条
- [警告 W802] 1 个实体质量为 0，没算进质量
  - 改法：给它们写 [[mass]]（mass_g）
  - 候选：Bus Servo Adapter (A) v3:1+LED1:1+User_Library-LED_0603_R:1+User_Library-LED_0603_R_Pocket002:1:实体1
- [警告 W803] robot：133 个有质量的实体（按实例计，同一个组件放几处就数几次）用的是文档默认材料「钢」，质量可能不对
  - 改法：称一下整机写 total_mass_kg，或给这些零件写 [[mass]]；报告「质量」一节按体积列出
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:1 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 0-48 x 0.1875 Type AB Steel Grade 2 Plain v1:1 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:1 没有规则认领，按位置归到 link gripper（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Hexagon Nut DIN 555 - M3 Steel 6 Plain v1:1 没有规则认领，按位置归到 link gripper（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Hexagon Nut DIN 934 - M3 x 0.5 Steel 6 Plain v1:1 没有规则认领，按位置归到 link gripper（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：050375033 v3:1[实体1] 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：050375033 v3:1[实体2] 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：050375033 v3:1[实体3] 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Component1:1 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Component2:1 没有规则认领，按位置归到 link upper_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Component3:1 没有规则认领，按位置归到 link lower_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Component4:1 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Component6:1 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Component7:1 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:2 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:3 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:4 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 0-48 x 0.1875 Type AB Steel Grade 2 Plain v1:2 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:5 没有规则认领，按位置归到 link shoulder（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:6 没有规则认领，按位置归到 link shoulder（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:7 没有规则认领，按位置归到 link shoulder（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:8 没有规则认领，按位置归到 link shoulder（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:9 没有规则认领，按位置归到 link upper_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:10 没有规则认领，按位置归到 link upper_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:11 没有规则认领，按位置归到 link upper_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:12 没有规则认领，按位置归到 link upper_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:13 没有规则认领，按位置归到 link lower_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:14 没有规则认领，按位置归到 link lower_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:15 没有规则认领，按位置归到 link lower_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:16 没有规则认领，按位置归到 link lower_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:17 没有规则认领，按位置归到 link gripper（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:18 没有规则认领，按位置归到 link gripper（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:19 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:20 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:21 没有规则认领，按位置归到 link gripper（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:22 没有规则认领，按位置归到 link gripper（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:2 没有规则认领，按位置归到 link gripper（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:3 没有规则认领，按位置归到 link gripper（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:4 没有规则认领，按位置归到 link gripper（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:5 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:6 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:7 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:8 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:9 没有规则认领，按位置归到 link gripper（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:10 没有规则认领，按位置归到 link gripper（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:11 没有规则认领，按位置归到 link gripper（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:12 没有规则认领，按位置归到 link gripper（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:13 没有规则认领，按位置归到 link lower_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:14 没有规则认领，按位置归到 link lower_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:15 没有规则认领，按位置归到 link lower_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:16 没有规则认领，按位置归到 link lower_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:17 没有规则认领，按位置归到 link upper_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:18 没有规则认领，按位置归到 link upper_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:19 没有规则认领，按位置归到 link upper_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:20 没有规则认领，按位置归到 link upper_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:21 没有规则认领，按位置归到 link lower_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:22 没有规则认领，按位置归到 link lower_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:23 没有规则认领，按位置归到 link lower_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:24 没有规则认领，按位置归到 link lower_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:25 没有规则认领，按位置归到 link upper_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:26 没有规则认领，按位置归到 link upper_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:27 没有规则认领，按位置归到 link upper_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:28 没有规则认领，按位置归到 link upper_arm（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:29 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:30 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:31 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:32 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:33 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:34 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:35 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:36 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:37 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:38 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:39 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:40 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:41 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:42 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:43 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:44 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：050375033 v3:2[实体1] 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：050375033 v3:2[实体2] 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：050375033 v3:2[实体3] 没有规则认领，按位置归到 link base（间隙 0.0 mm）
- [提示 I202] robot.unclaimed：Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:45 没有规则认领，按位置归到 link wrist（间隙 0.0 mm）
- [提示 I702] 有 6 个活动关节，需要有人发布关节状态
  - 改法：运行时需要有程序给这些关节发送关节值
  - 候选：shoulder_pan
  - 候选：shoulder_lift
  - 候选：elbow_flex
  - 候选：wrist_flex
  - 候选：wrist_roll
  - 候选：gripper
- [提示 I803] CAD 姿态下 base 和 shoulder 的网格互相穿插（3128 对三角形）
  - 改法：它们由关节直接相连，多半是装配本来就贴着；运动规划软件里可以把这一对设成不查碰撞
- [提示 I803] CAD 姿态下 gripper 和 jaw 的网格互相穿插（2108 对三角形）
  - 改法：它们由关节直接相连，多半是装配本来就贴着；运动规划软件里可以把这一对设成不查碰撞
- [提示 I803] CAD 姿态下 gripper 和 wrist 的网格互相穿插（1390 对三角形）
  - 改法：它们由关节直接相连，多半是装配本来就贴着；运动规划软件里可以把这一对设成不查碰撞
- [提示 I803] CAD 姿态下 lower_arm 和 upper_arm 的网格互相穿插（1675 对三角形）
  - 改法：它们由关节直接相连，多半是装配本来就贴着；运动规划软件里可以把这一对设成不查碰撞
- [提示 I803] CAD 姿态下 lower_arm 和 wrist 的网格互相穿插（1606 对三角形）
  - 改法：它们由关节直接相连，多半是装配本来就贴着；运动规划软件里可以把这一对设成不查碰撞
- [提示 I803] CAD 姿态下 shoulder 和 upper_arm 的网格互相穿插（1506 对三角形）
  - 改法：它们由关节直接相连，多半是装配本来就贴着；运动规划软件里可以把这一对设成不查碰撞

## 2. FK 自查

结论：通过（阈值 0.01，mm 和度共用）。
网格位置最大差 0.0023 mm；CAD 姿态下 0.0023 mm。
- 姿态 zero：位置最大差 0.0015 mm，角度最大差 0.0000°
- 姿态 cad：位置最大差 0.0020 mm，角度最大差 0.0000°
- 姿态 a：位置最大差 0.0021 mm，角度最大差 0.0001°
- 姿态 b：位置最大差 0.0015 mm，角度最大差 0.0000°

## 3. 零件分配

每个 link 的零件数和三角形数：
- base：159 个零件，60547 个三角形
- shoulder：14 个零件，24350 个三角形
- upper_arm：22 个零件，25954 个三角形
- lower_arm：23 个零件，31564 个三角形
- wrist：25 个零件，33758 个三角形
- gripper：23 个零件，21422 个三角形
- jaw：1 个零件，2758 个三角形

就近归并的零件：
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:1 → base（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 0-48 x 0.1875 Type AB Steel Grade 2 Plain v1:1 → base（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:1 → gripper（距离 0.0 mm）
- Hexagon Nut DIN 555 - M3 Steel 6 Plain v1:1 → gripper（距离 0.0 mm）
- Hexagon Nut DIN 934 - M3 x 0.5 Steel 6 Plain v1:1 → gripper（距离 0.0 mm）
- 050375033 v3:1 → base（距离 0.0 mm）
- 050375033 v3:1 → base（距离 0.0 mm）
- 050375033 v3:1 → base（距离 0.0 mm）
- Component1:1 → base（距离 0.0 mm）
- Component2:1 → upper_arm（距离 0.0 mm）
- Component3:1 → lower_arm（距离 0.0 mm）
- Component4:1 → wrist（距离 0.0 mm）
- Component6:1 → wrist（距离 0.0 mm）
- Component7:1 → base（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:2 → base（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:3 → base（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:4 → base（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 0-48 x 0.1875 Type AB Steel Grade 2 Plain v1:2 → base（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:5 → shoulder（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:6 → shoulder（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:7 → shoulder（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:8 → shoulder（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:9 → upper_arm（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:10 → upper_arm（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:11 → upper_arm（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:12 → upper_arm（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:13 → lower_arm（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:14 → lower_arm（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:15 → lower_arm（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:16 → lower_arm（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:17 → gripper（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:18 → gripper（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:19 → wrist（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:20 → wrist（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:21 → gripper（距离 0.0 mm）
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:22 → gripper（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:2 → gripper（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:3 → gripper（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:4 → gripper（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:5 → wrist（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:6 → wrist（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:7 → wrist（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:8 → wrist（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:9 → gripper（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:10 → gripper（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:11 → gripper（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:12 → gripper（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:13 → lower_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:14 → lower_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:15 → lower_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:16 → lower_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:17 → upper_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:18 → upper_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:19 → upper_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:20 → upper_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:21 → lower_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:22 → lower_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:23 → lower_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:24 → lower_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:25 → upper_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:26 → upper_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:27 → upper_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:28 → upper_arm（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:29 → wrist（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:30 → wrist（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:31 → wrist（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:32 → wrist（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:33 → base（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:34 → base（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:35 → base（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:36 → base（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:37 → base（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:38 → base（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:39 → base（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:40 → base（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:41 → wrist（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:42 → wrist（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:43 → wrist（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:44 → wrist（距离 0.0 mm）
- 050375033 v3:2 → base（距离 0.0 mm）
- 050375033 v3:2 → base（距离 0.0 mm）
- 050375033 v3:2 → base（距离 0.0 mm）
- Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1:45 → wrist（距离 0.0 mm）

## 4. 关节

- shoulder_pan（revolute）：base → shoulder
  - 轴 [0.0, 0.008727, -0.999962]；正方向：从轴正方向看，逆时针为正
  - 零位偏移 -1.4 deg
  - 限位 -110 … 110，最大力 2.94，最大速度 270
  - 电机 sts3215_12v：最大力矩 2.94 N·m（型号），最高转速 270 °/s（型号）
  - 轴的依据：cylinder r=12.8 mm @ ST3215 Servo v2:1；原点的依据：default
- shoulder_lift（revolute）：shoulder → upper_arm
  - 轴 [0.999877, -0.015707, -0.000137]；正方向：从轴正方向看，逆时针为正
  - 零位偏移 -179.7 deg
  - 限位 -190 … 10，最大力 2.94，最大速度 270
  - 电机 sts3215_12v：最大力矩 2.94 N·m（型号），最高转速 270 °/s（型号）
  - 轴的依据：cylinder r=12.8 mm @ ST3215 Servo v2 (1):1；原点的依据：default
- elbow_flex（revolute）：upper_arm → lower_arm
  - 轴 [0.999838, -0.015676, -0.008864]；正方向：从轴正方向看，逆时针为正
  - 零位偏移 180.2 deg
  - 限位 -10 … 180，最大力 2.94，最大速度 270
  - 电机 sts3215_12v：最大力矩 2.94 N·m（型号），最高转速 270 °/s（型号）
  - 轴的依据：cylinder r=12.8 mm @ ST3215 Servo v2 (2):1；原点的依据：default
- wrist_flex（revolute）：lower_arm → wrist
  - 轴 [0.999702, -0.0244, -0.000137]；正方向：从轴正方向看，逆时针为正
  - 零位偏移 0 deg
  - 限位 -95 … 95，最大力 2.94，最大速度 270
  - 电机 sts3215_12v：最大力矩 2.94 N·m（型号），最高转速 270 °/s（型号）
  - 轴的依据：cylinder r=12.8 mm @ ST3215 Servo v2 (3):1；原点的依据：default
- wrist_roll（revolute）：wrist → gripper
  - 轴 [0.0244, 0.999702, -7.8e-05]；正方向：从轴正方向看，逆时针为正
  - 零位偏移 0 deg
  - 限位 -160 … 160，最大力 2.94，最大速度 270
  - 电机 sts3215_12v：最大力矩 2.94 N·m（型号），最高转速 270 °/s（型号）
  - 轴的依据：cylinder r=12.8 mm @ ST3215 Servo v2 (4):1；原点的依据：default
- gripper（revolute）：gripper → jaw
  - 轴 [-0.999663, 0.0244, 0.008863]；正方向：从轴正方向看，逆时针为正
  - 零位偏移 90 deg
  - 限位 -10 … 100，最大力 2.94，最大速度 270
  - 电机 sts3215_12v：最大力矩 2.94 N·m（型号），最高转速 270 °/s（型号）
  - 轴的依据：cylinder r=12.8 mm @ ST3215 Servo v2 (5):1；原点的依据：default

用到的电机型号：
- sts3215_12v（已核实）：转子惯量 0.028 kg·m²；力矩和转速的出处：飞特 ST-3215-C018 产品规格书 A/0（2023-7-20）第 3 页，PDF 在产品页下载：https://www.feetechrc.com/525603；转子惯量的出处：MuJoCo Menagerie 的 robotstudio_so101 仿真模型（Apache-2.0，第三方调出来的值，不是厂家数据）

## 5. 传感器

没有传感器。

用了标定值的坐标系及差值：
没有用标定值。

## 6. 网格

三角形：减面前 316886，减面后 100325；最大偏差 0.0800 mm。
偏差最大的零件：
- Bus Servo Adapter (A) v3:1/Type_C1:1/698b116-264-211:1/SOLID (21):1：最大 0.07999 mm，99% 分位 0.0435 mm，容差 0.08000 mm
- Hexagon Nut DIN 555 - M3 Steel 6 Plain v1:1：最大 0.0794 mm，99% 分位 0.0794 mm，容差 0.0800 mm
- Hexagon Nut DIN 934 - M3 x 0.5 Steel 6 Plain v1:1：最大 0.0794 mm，99% 分位 0.0794 mm，容差 0.0800 mm
- Moving_Jaw_SO101 v3:1：最大 0.0783 mm，99% 分位 0.0445 mm，容差 0.0800 mm
- Wrist_Roll_Follower_SO101 v10:1：最大 0.0760 mm，99% 分位 0.0480 mm，容差 0.0800 mm
- Base_08p v18:1：最大 0.0756 mm，99% 分位 0.0451 mm，容差 0.0800 mm
- ST3215 Servo v2:1/SCS215 v6_7:1/GE_27:1：最大 0.0641 mm，99% 分位 0.0461 mm，容差 0.0800 mm
- Component2:1：最大 0.0602 mm，99% 分位 0.0304 mm，容差 0.0800 mm
- Type I Cross Recessed Fillister Head Tapping Screw ANSI B18.6.4 1-42 x 0.1875 Type AB Steel Grade 2 Plain v1:1：最大 0.0594 mm，99% 分位 0.0560 mm，容差 0.0800 mm
- Bus Servo Adapter (A) v3:1/Type_C1:1/698b116-264-211:1/SOLID (19):1：最大 0.0581 mm，99% 分位 0.0578 mm，容差 0.0800 mm

## 7. 地面

不着地，或这次没有地面高度。

## 8. 镜像与闭环

没有镜像零件。

- URDF 只能表达树，闭环机构要自己断开一个关节

## 9. 质量

整机 1.1433 kg（Fusion 算的整机 3.4521 kg）

| link | 质量 kg | 质心 mm（link 坐标系） | 规则 kg | 传感器库 kg | 材料 kg | 按包围盒估算 |
|---|---|---|---|---|---|---|
| base | 0.3074 | [21.50, 11.50, 65.59] | 0.2478 | 0 | 0.0595 | 0 |
| shoulder | 0.1574 | [-0.34, -31.22, 3.99] | 0.1568 | 0 | 0.0006 | 0 |
| upper_arm | 0.2119 | [-1.73, -72.22, -4.03] | 0.2006 | 0 | 0.0114 | 0 |
| lower_arm | 0.1979 | [-2.49, -77.27, 1.54] | 0.1875 | 0 | 0.0104 | 0 |
| wrist | 0.1111 | [-3.14, -34.98, 0.31] | 0.095 | 0 | 0.0161 | 0 |
| gripper | 0.1319 | [1.16, 25.50, -3.53] | 0.1252 | 0 | 0.0066 | 0 |
| jaw | 0.0257 | [-1.12, -30.01, -1.57] | 0.0257 | 0 | 0 | 0 |

规则：
- mass[#1]（飞特 ST-3215-C001（7.4V 19kg·cm）和 ST-3215-C018（12V）两份产品规格书的重量都是 55±1 g；C001 https://www.feetechrc.com/74v-19-kgcm-plastic-case-metal-tooth-magnetic-code-double-axis-ttl-series-steering-gear.html ，C018 https://www.feetechrc.com/525603）：命中 6 个，共 0.33 kg
- mass[#2]（PLA 实心，常用值 1.24 g/cm³）：命中 11 个，共 0.7087 kg

用默认材料「钢」的实体（按体积从大到小）：
- Bus Servo Adapter (A) v3:1/Board:1/实体1（base）：2.1 cm³
- Component1:1/实体1（base）：1.0 cm³
- Bus Servo Adapter (A) v3:1/DC1:1/dc-005-5a-20:1/实体1（base）：1.0 cm³
- Component2:1/实体1（upper_arm）：0.7 cm³
- Component7:1/实体1（base）：0.7 cm³
- Component3:1/实体1（lower_arm）：0.6 cm³
- Component4:1/实体1（wrist）：0.5 cm³
- Component6:1/实体1（wrist）：0.4 cm³
- Bus Servo Adapter (A) v3:1/H1:1/User_Library-DG350-3,5-02P:1/实体5（base）：0.3 cm³
- 050375033 v3:1/实体1（base）：0.2 cm³
- 050375033 v3:2/实体1（base）：0.2 cm³
- Bus Servo Adapter (A) v3:1/H3:1/X2564WV-03-N0SN:1/实体1（base）：0.2 cm³
- Bus Servo Adapter (A) v3:1/H5:1/X2564WV-03-N0SN:2/实体1（base）：0.2 cm³
- Bus Servo Adapter (A) v3:1/hexagonal_spacer_FF_M2.5_H06_HEX5_pass_through v1:1/实体1（base）：0.1 cm³
- Bus Servo Adapter (A) v3:1/hexagonal_spacer_FF_M2.5_H06_HEX5_pass_through v1:2/实体1（base）：0.1 cm³
- 还有 118 个

质量为 0、没算进去的实体：
- Bus Servo Adapter (A) v3:1/LED1:1/User_Library-LED_0603_R:1/User_Library-LED_0603_R_Pocket002:1/实体1（base）：面实体

自查：通过。

## 10. 碰撞

7 个 link 带碰撞体，和显示用同一个网格。CAD 姿态下的穿插检查用了 0.23 秒。

相邻 link 的穿插（运动规划软件里可以把这些对设成不查碰撞）：
- base — shoulder：3128 对三角形
- gripper — jaw：2108 对三角形
- gripper — wrist：1390 对三角形
- lower_arm — upper_arm：1675 对三角形
- lower_arm — wrist：1606 对三角形
- shoulder — upper_arm：1506 对三角形

不相邻 link 的穿插（请核对）：
没有。

MuJoCo 里的情况见第 11 节。

## 11. MuJoCo

输出的文件（在输出目录里）：
- so101.xml
- scene.xml
- meshes/base.stl
- meshes/gripper.stl
- meshes/jaw.stl
- meshes/lower_arm.stl
- meshes/shoulder.stl
- meshes/upper_arm.stl
- meshes/wrist.stl
- meshes/collision/（409 个碰撞块，每个 link 几块见下面的表）

底座：固定底座。原因：没有 footprint，按机械臂当固定底座。
地面高度：30.09 mm（来源：网格最低点（ground = "none"，没有地面高度））。

执行器：

| 关节 | 类型 | kp | kv | 来源 |
|---|---|---|---|---|
| shoulder_pan | 位置 | 97.68 | 5.641 | 按重力算 |
| shoulder_lift | 位置 | 83.12 | 4.871 | 按重力算 |
| elbow_flex | 位置 | 44.74 | 2.848 | 按惯量算 |
| wrist_flex | 位置 | 31.25 | 1.989 | 按惯量算 |
| wrist_roll | 位置 | 27.78 | 1.768 | 按惯量算 |
| gripper | 位置 | 27.67 | 1.761 | 按惯量算 |

补了最小质量的 link（质量为 0 的关节 body，补 0.001 kg）：没有需要补最小质量的 link。

凸分解：CoACD 1.0.14（Python：~/.cache/furdf-coacd-venv/bin/python3），coacd_threshold = 0.05。

胖度 = 碰撞块体积 / 网格体积，超过 2 的标「⚠」。

| link | 块数 | 胖度 | | 丢掉的薄片 | 来源 |
|---|---|---|---|---|---|
| lower_arm | 32 | 1.23 |  | 0 | 重新算 |
| upper_arm | 45 | 1.18 |  | 0 | 重新算 |
| wrist | 77 | 1.15 |  | 0 | 重新算 |
| shoulder | 39 | 1.13 |  | 0 | 重新算 |
| gripper | 46 | 1.12 |  | 0 | 重新算 |
| jaw | 37 | 1.06 |  | 0 | 重新算 |
| base | 133 | 量不出 |  | 0 | 重新算 |

合计 409 块，凸分解用了 61.2 秒。

加载检查：
通过（MuJoCo 4.2.0，用的 Python：~/.cache/furdf-coacd-venv/bin/python3）。网格位置和 URDF 一致（最大差 0.002 mm），2 秒仿真稳定（从 CAD 姿态和从加载状态各跑一次）。

## 12. 提醒

- 有 6 个活动关节，需要有人发布关节状态（I702）
