# 来源登记：SO-101 机械臂参考数据

- 名称：SO-101（上游仓库 SO-ARM100）
- 来源：https://github.com/TheRobotStudio/SO-ARM100
- 版本：分支 `main`，无标签；下载日期 2026-12-09
- 许可证：Apache-2.0，原文链接 https://github.com/TheRobotStudio/SO-ARM100/blob/main/LICENSE ，原文存为 `UPSTREAM_LICENSE`
- 再分发：Apache-2.0 允许再分发，所以 `reference.urdf` 和 `assets/*.stl` 入库（`.gitignore` 白名单已加）；原始 STEP（约 20 MB）只放本机 `download/`，不入库
- 下载内容未做任何修改，也没有运行其中的任何脚本

## 文件对应

| 上游路径（本机 `download/` 下） | 本仓库用途 | sha256 |
|---|---|---|
| `STEP/SO101/SO101 Assembly.step` | Fusion 里打开的模型，只在本机，不入库 | `f754be35708382b05ce65768ae33c612f91dca11ad19d14807dc637eb944ba3d` |
| `Simulation/SO101/so101_old_calib.urdf` | 复制为 `reference.urdf`（纯 XML，无 DOCTYPE） | `a8151e4f7e5818d066680671d372ce49e7d30c4d068edb1666ab1bab2d5a8afc` |
| `LICENSE` | 复制为 `UPSTREAM_LICENSE` | `c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4` |
| `Simulation/SO101/assets/base_motor_holder_so101_v1.stl` | 复制为 `assets/base_motor_holder_so101_v1.stl`（与 URDF 里的相对路径一致） | `8cd2f241037ea377af1191fffe0dd9d9006beea6dcc48543660ed41647072424` |
| `Simulation/SO101/assets/base_so101_v2.stl` | 复制为 `assets/base_so101_v2.stl`（与 URDF 里的相对路径一致） | `bb12b7026575e1f70ccc7240051f9d943553bf34e5128537de6cd86fae33924d` |
| `Simulation/SO101/assets/motor_holder_so101_base_v1.stl` | 复制为 `assets/motor_holder_so101_base_v1.stl`（与 URDF 里的相对路径一致） | `31242ae6fb59d8b15c66617b88ad8e9bded62d57c35d11c0c43a70d2f4caa95b` |
| `Simulation/SO101/assets/motor_holder_so101_wrist_v1.stl` | 复制为 `assets/motor_holder_so101_wrist_v1.stl`（与 URDF 里的相对路径一致） | `887f92e6013cb64ea3a1ab8675e92da1e0beacfd5e001f972523540545e08011` |
| `Simulation/SO101/assets/moving_jaw_so101_v1.stl` | 复制为 `assets/moving_jaw_so101_v1.stl`（与 URDF 里的相对路径一致） | `785a9dded2f474bc1d869e0d3dae398a3dcd9c0c345640040472210d2861fa9d` |
| `Simulation/SO101/assets/rotation_pitch_so101_v1.stl` | 复制为 `assets/rotation_pitch_so101_v1.stl`（与 URDF 里的相对路径一致） | `9be900cc2a2bf718102841ef82ef8d2873842427648092c8ed2ca1e2ef4ffa34` |
| `Simulation/SO101/assets/sts3215_03a_no_horn_v1.stl` | 复制为 `assets/sts3215_03a_no_horn_v1.stl`（与 URDF 里的相对路径一致） | `75ef3781b752e4065891aea855e34dc161a38a549549cd0970cedd07eae6f887` |
| `Simulation/SO101/assets/sts3215_03a_v1.stl` | 复制为 `assets/sts3215_03a_v1.stl`（与 URDF 里的相对路径一致） | `a37c871fb502483ab96c256baf457d36f2e97afc9205313d9c5ab275ef941cd0` |
| `Simulation/SO101/assets/under_arm_so101_v1.stl` | 复制为 `assets/under_arm_so101_v1.stl`（与 URDF 里的相对路径一致） | `d01d1f2de365651dcad9d6669e94ff87ff7652b5bb2d10752a66a456a86dbc71` |
| `Simulation/SO101/assets/upper_arm_so101_v1.stl` | 复制为 `assets/upper_arm_so101_v1.stl`（与 URDF 里的相对路径一致） | `475056e03a17e71919b82fd88ab9a0b898ab50164f2a7943652a6b2941bb2d4f` |
| `Simulation/SO101/assets/waveshare_mounting_plate_so101_v2.stl` | 复制为 `assets/waveshare_mounting_plate_so101_v2.stl`（与 URDF 里的相对路径一致） | `e197e24005a07d01bbc06a8c42311664eaeda415bf859f68fa247884d0f1a6e9` |
| `Simulation/SO101/assets/wrist_roll_follower_so101_v1.stl` | 复制为 `assets/wrist_roll_follower_so101_v1.stl`（与 URDF 里的相对路径一致） | `4b17b410a12d64ec39554abc3e8054d8a97384b2dc4a8d95a5ecb2a93670f5f4` |
| `Simulation/SO101/assets/wrist_roll_pitch_so101_v2.stl` | 复制为 `assets/wrist_roll_pitch_so101_v2.stl`（与 URDF 里的相对路径一致） | `6c7ec5525b4d8b9e397a30ab4bb0037156a5d5f38a4adf2c7d943d6c56eda5ae` |

- `structure.json`、`structure.txt`、`report.md`、`renders/`，以及示例包 `so101-example.zip` 里的网格和结构清单，由 Furdf 从上游 STEP（Apache-2.0）生成，按同一许可证再分发。
