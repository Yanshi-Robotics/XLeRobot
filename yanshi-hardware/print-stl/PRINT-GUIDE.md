# XLeRobot 3D 打印指南（11 盘纯二进制 STL · 256×256 通用）

这里全部提供**纯二进制 `.stl` 文件**，不包含绑定特定切片器版本的 `.3mf` 或 `.gcode`。每一盘零件都已经平贴 `Z = 0` 热床、摆正推荐打印朝向，并收束在 `242 × 242 × 242 mm` 安全包络内，导入 Bambu Studio、OrcaSlicer 或 PrusaSlicer 后居中落盘即可在 256 × 256 mm 热床四边留出 7 mm 以上安全边距。

## 第一步：30 分钟公差测试卡（务必先打）

批量打印耗时超过 100 小时，不同品牌 PETG 的收缩率和打印机挤出流量差异会导致螺孔偏紧或卡规套不进宜家钢管。开打大件前，先单独切片打印这份约 25–30 分钟的小卡：

- 文件：`00-first-print-30min-tolerance-coupon/xlerobot_tolerance_coupon.stl`（78 × 48 × 8 mm，PETG，0.20 mm 层高，4 墙，25% 螺旋填充，**关闭支撑与 Brim**）

打完自然冷却后逐项实测：

1. **宜家 RÅSKOG 钢管 C 型卡规（底边从左到右 Ø19.0 / 19.2 / 19.4 mm）**：直接套到底层横向钢管上，确认哪一档能顺滑贴合，同时核对你的打印机 XY 尺寸精度。
2. **公制螺孔（中排从左到右 M3 / M4 / M5 / M6）**：对应规格 304 螺丝应当能手推顺滑穿过且无明显晃动。如果偏紧，在切片器里把「XY 孔洞尺寸补偿」调正 `+0.05 ~ +0.10 mm` 再打后续盘。
3. **销轴配合与 6.00 mm 卡尺基准柱（顶排从左到右 0.15 / 0.20 / 0.25 mm 单边间隙 + 右侧 6.00 mm 方柱）**：用游标卡尺量右侧方柱应落在 `5.90 ~ 6.10 mm` 之间，并用 6 mm 销轴或 M6 光杆试插三档孔确认装配件公差。

## 11 盘打印总表（按打印顺序）

整机刚性件统一使用 **PETG**（推荐 0.4 mm 喷嘴、0.20 mm 层高、纹理 PEI 热床），柔性指片单独用 **TPU 95A**（外挂料架直喂，不要经过 AMS Lite，也不要与 PETG 混盘）。

| 盘号 | 文件名（位于 `plate/`） | 核心零件 | 耗材 | 墙数 / 填充 | 支撑与 Brim 设置 | 适用版本 |
| :-: | --- | --- | :---: | :---: | --- | :---: |
| **01** | `plate_01_calibration_and_gauges.stl` | S3 公差测试卡 ×1 + SO-101 舵机测试块 ×1 + HF867 试配块 ×1 + 推车多管径量规 ×1（4 件） | **PETG** | 4 墙 / 25% gyroid | **无支撑、无 Brim** | 全系必打 |
| **02** | `plate_02_armbase_rails.stl` | 0.4.0 后置臂座左/右导轨（2 件） | **PETG** | 4 墙 / 25% gyroid | 45° 自动支撑；建议屏蔽水平螺孔支撑 | 全系必打 |
| **03** | `plate_03_armbase_spine_and_discs.stl` | 0.4.0 中心脊柱 ×1 + 双臂旋转盘 ×2（3 件） | **PETG** | 4 墙 / 25% gyroid | 45° 自动支撑（仅脊柱悬空位需要） | 全系必打 |
| **04** | `plate_04_head_neck_pillar.stl` | 0.4.0 斜颈立柱 ×1（已锁定原生 45° 对角姿态） | **PETG** | 4 墙 / 25% gyroid | 45° 自动支撑 + **6 mm 外 Brim**，导入后切勿自动旋转 | 全系必打 |
| **05** | `plate_05_head_gimbal_and_rgbd_mounts.stl` | 0.4.0 云台底座与 Yaw 叉 ×2 + **Gemini 335 支架** ×1 + **D435i 支架** ×1 + HF867 腕摄架 ×2 + HF867 头摄架 ×1（7 件） | **PETG** | 4 墙 / 25% gyroid | 45° 自动支撑；按所购头摄型号在切片器中拆分删去多余的另外两个头摄架即可 | 全系必打 |
| **06** | `plate_06_follower_arm_left.stl` | 左 SO-101 从动臂 8 件连杆 + Fin-ray 固定/活动爪刚性基座 ×2（10 件） | **PETG** | 4 墙 / 25% gyroid | 45° 自动支撑；建议屏蔽水平 M2/M3 小螺孔支撑 | 全系必打 |
| **07** | `plate_07_follower_arm_right.stl` | 右 SO-101 从动臂 8 件连杆 + Fin-ray 固定/活动爪刚性基座 ×2（10 件） | **PETG** | 4 墙 / 25% gyroid | 同 Plate 06，建议换色区分左右臂 | 全系必打 |
| **08** | `plate_08_tpu95a_finray_fingers.stl` | Fin-ray 柔性指片 ×4（左臂 2 + 右臂 2，件间净距 15.8 mm） | **TPU 95A** | 3 墙 / 15% gyroid | **独立换料盘：无支撑、显式关闭 Brim**，外挂料架直喂 | 全系必打 |
| **09** | `plate_09_leader_arm_second.stl` | 完整 SO-101 主动遥操臂 11 件连杆（11 件） | **PETG** | 4 墙 / 25% gyroid | 45° 自动支撑（已有 1 条主臂打 1 盘，新装双主臂打 2 盘） | Ultra 标配 / Lite·Max 选配 |
| **10** | `plate_10_compute_power_and_estop.stl` | **RDK X5 8GB 托架** ×1 + **20A 急停支架** ×1 + DDSM HAT 绝缘座 ×1 + 3× 总线板座 + 4× 2040 走线卡扣（10 件） | **PETG** | 4 墙 / 25% gyroid | **无支撑、无 Brim**（所有件平贴热床免支撑） | 全系必打 |
| **11** | `plate_11_hri_screen_and_audio.stl` | **正面 +15° 4"C / 背面 5"H 对称颈环** ×1 + **XVF3800 中层托架** ×1 + **XVF3800 颈后备选平台** ×1（3 件） | **PETG** | 4 墙 / 25% gyroid | **无支撑、无 Brim**（+15° 倾角自支撑；备选平台如暂不迁移可先删去单打） | Ultra 标配 |

> **耗材备料参考**：整套 PETG 刚性件按版本不同约需 **3 卷（Lite/Max）至 4 卷（Ultra 含双主臂）** 1 kg 耗材；TPU 95A 约需 50 g（1 卷可备多组替换指片）。

## 8 件新增原创建模单件索引

如果需要单独补打或按机型挑选某一个支架，直接取 `original/` 与 `00-first-print-30min-tolerance-coupon/` 下的单件 `.stl`（对应的参数化 `.step` 源文件保存在 `step/`）：

| 单件文件 | 尺寸 (mm) | 用途与装机要点 |
| --- | :---: | --- |
| `00-first-print-30min-tolerance-coupon/xlerobot_tolerance_coupon.stl` | 78 × 48 × 8 | 30 分钟首打公差与宜家 Ø19 钢管卡规 |
| `original/gemini335_head_mount.stl` | 76 × 49 × 39 | 奥比中光 Orbbec Gemini 335 头部俯仰支架（背部 30 mm 2× M3 + 居中 1/4"-20 孔，直连 0.4.0 云台舵盘） |
| `original/d435i_head_mount.stl` | 82 × 49 × 39 | Intel RealSense D435i 头部俯仰支架（背部 45 mm 2× M3 + 居中 1/4"-20 孔，直连 0.4.0 云台舵盘） |
| `original/neck_collar_symmetric_front15_4c_rear_5h.stl` | 72 × 89 × 40 | 0.4.0 颈柱 4× M3 对称抱环：正面自带 +15° 上仰面装微雪 4inch HDMI LCD (C)（Z_c = 955 mm），背面同孔距凸台支持 60 秒翻装微雪 5inch HDMI LCD (H) |
| `original/xvf3800_tray_mount.stl` | 116.5 × 122.3 × 16 | Seeed ReSpeaker XVF3800（Ø102 mm 声学壳）中层网篮前缘减振托架（3× M3 固定耳） |
| `original/xvf3800_neck_fallback_mount.stl` | 111 × 119 × 42 | XVF3800 颈后上沿备选开放平台（Z ≈ 1030 mm），中层拾音若出现后向衰减时 10 分钟迁移 |
| `original/estop_20a_bracket.stl` | 60 × 87 × 28 | Ø22 mm 20A 工业急停蘑菇头侧挂支架，夹紧推车右侧 Ø19 立柱（X = +225..+260, Y = -145, Z = 690..750），带端子防触侧挡板 |
| `original/rdk_x5_tray_cradle.stl` | 98 × 68 × 10 | 地瓜 RDK X5 8GB（兼容树莓派 5）中层网篮镂空散热托架（58 × 49 mm 孔距、6 mm 立柱与 4× 扎带槽） |

## 复现构建与几何自检

```bash
python3 build_upper_stl_pack.py
python3 ../verify_cad.py
```
