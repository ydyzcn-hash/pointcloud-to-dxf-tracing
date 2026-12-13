# 点云转 CAD 描图（PointCloud → DXF Tracing）

把真实建筑三维点云，一套命令自动切成 **天正 / AutoCAD 可直接打开的平立剖 DXF 描图辅助线**，并为每个视图附上一张 **1:1 透明正射 PNG 底图**。工程师在 CAD 里对着底图描线成图，大幅缩短现状测绘 / 古建修缮 / 竣工图的绘制时间。

> 这是**描图辅助工具**，不是成品施工图生成器。输出是「可追溯辅助线 + 可对位底图」，最终成图必须由人工校核、补线、加标注。

## 效果预览

1F 平面图底图（点云 RGB 正射投影，房间分隔 / 楼梯 / 陈设清晰可辨）：

![1F 平面底图](images/plan-1f.png)

剖面底图（两层楼板 / 门窗 / 楼梯段完整）：

![剖面底图](images/section.png)

## 核心能力

- **一键出全套平立剖**：各层平面 + 屋面平面 + 四向立面 + 两个剖面，一次生成。
- **1:1 底图可对位**：每个视图一张透明 PNG，嵌入 DXF 最底层（`IMG_*` 图层），可逐张开关、调透明度。
- **亚度级主轴自动摆正**：环形加权主轴估计 + 4θ 倍角均角，偏差 <0.15° 不旋转，平 / 立 / 剖严格对齐。
- **立面极简提取**：只出结构线，不跑砖瓦纹理的 Canny，杜绝杂乱线团。
- **剖面联合优化**：平面墙体求交 + 点云支撑校核 + 屋面 3D 包络补坡线 + 立面门窗投影辅助对窗台 / 过梁。
- **层数自适应**：Z 密度直方图 + find_peaks，最小层高间距 2100mm。
- **多格式 / 多单位兼容**：`.pts` `.xyz` `.e57` `.las` `.laz` `.ply` `.csv`，米 / 毫米自动判定。

## 实测数据

在一份真实室内扫描点云上完整跑通并逐项核验：

| 项目 | 结果 |
|---|---|
| 输入点云 | `1.pts`，664 万点，412 MB，格式 `X Y Z Intensity R G B Nx Ny Nz`（10 列）|
| 运行耗时 | **28 秒**完成全套出图 |
| 单位判定 | auto 自动识别为米 → ×1000（建筑 13725 × 11265 × 8032 mm）|
| 主轴摆正 | 自动旋转 +5.39° |
| 层数识别 | 2 层（标高 0 / 2940 / 5730 mm）|
| DXF 成果 | 414 KB，35 图层，1534 条线 + 60 多段线 + 27 标注 + **9 张嵌入底图** |
| PNG 底图 | 9 张共 13 MB（1F / 2F / 屋面平面、四立面、两剖面）|
| 独立校验 | ezdxf 打开正常：AC1024，INSUNITS=4（毫米），9 个 `IMG_*` 底图图层就位 |

## 安装

### 1. 作为 Skill 安装（推荐）

把这个仓库放到 WorkBuddy 的技能目录，重启后即可用自然语言触发：

```bash
git clone https://github.com/ydyzcn-hash/pointcloud-to-dxf-tracing.git \
  ~/.workbuddy/skills/pointcloud-to-dxf-tracing
```

触发词：`点云转CAD`、`把扫描点云描成图`、`点云出平立剖`、`点云生成DXF`、`给点云切片描图`、`三维激光扫描图纸重建`。

### 2. 直接跑脚本

```bash
pip install numpy scipy opencv-python ezdxf -i https://pypi.tuna.tsinghua.edu.cn/simple
# 按格式另加：.e57 → pye57；.las/.laz → laspy

python scripts/slice_pointcloud_to_dxf.py "D:/项目/实测点云.pts"
```

四种用法：

```bash
# 指定点云，其余默认
python scripts/slice_pointcloud_to_dxf.py "D:/项目/实测点云.pts"

# 指定输出目录 + 强制单位 + 底图分辨率
python scripts/slice_pointcloud_to_dxf.py "D:/项目/实测点云.e57" -o "D:/项目/描图成果" --unit m --png-pixel 6

# 只要矢量线，不出底图
python scripts/slice_pointcloud_to_dxf.py "D:/项目/实测点云.xyz" --no-png

# 脚本与点云放同一目录，不带参数直接运行
python scripts/slice_pointcloud_to_dxf.py
```

Windows 上 `python` 不可用就改用 `py`。运行会打印识别的层数、主轴旋转角、各视图线段数——先看这些数字对不对。

## 关键参数

| 参数 | 默认 | 含义 / 何时改 |
|---|---|---|
| `--unit` | auto | 点云单位。auto 按 Z 跨度判 m/mm；已知是米用 `m`、毫米用 `mm` |
| `--pixel` | 12 mm | 平面 / 剖面栅格精度，越小越细但越慢 |
| `--png-pixel` | 平面 8 / 立面 10 / 剖面 10 mm/px | 底图分辨率，越小越清晰 |
| `--no-png` | 关 | 只出矢量线时用 |
| `--png-relative` | 关 | 底图改相对路径；整体搬移目录时用，但部分 CAD 解析中文 / 子目录会失败 |
| `-o/--output` | 点云同目录下 `切片成果/` | 输出目录 |

完整参数见 [`references/parameters.md`](references/parameters.md)，算法见 [`references/algorithm.md`](references/algorithm.md)。

## 输出产物

| 文件 | 说明 |
|---|---|
| `slices_全套平立剖辅助线.dxf` | 全套辅助线 + 底图（R2010，毫米，INSUNITS=4）|
| `ortho/*.png` | 逐视图 1:1 透明正射底图 |
| `slices_manifest.csv` | 各视图图层名、点数、线数、排版偏移 |
| `PNG底图清单.csv` | 每张底图的视图、图层、精度、插入点、图幅 |

在 CAD 里按 `slices_manifest.csv` 找图层（`PLAN_1F_*` / `ELEV_SOUTH` / `SEC_Y0000`…），打开 `IMG_*` 图层比对底图，人工补线成图。

## 使用提醒

1. **单位是第一坑**：默认 auto 按 Z 跨度判断，若打印的开间 / 层高数值离谱（住宅开间 3000–6000mm、层高 2800–3300mm），手动加 `--unit m` 或 `--unit mm`。
2. **输入不能是 ReCap 工程**：`.rcp/.rcs` 先在 ReCap 或 CloudCompare 导出为 `.e57` / `.pts`。
3. **点云先粗裁剪**：植被、车辆、电线会干扰主轴识别和轮廓。
4. **辅助线不是施工图**：门窗、梁、屋脊位置必须人工复核后才能交付。
5. **注意脱敏**：点云可能带绝对坐标、业主与项目信息，交付前请清除。

更多实作经验见 [`references/pitfalls.md`](references/pitfalls.md)，交付前自检见 [`references/quality_checklist.md`](references/quality_checklist.md)。

## 作者

邱衍锋（锋芒设计）— 专注闽西乡土建筑与工程图纸实践，把一线反复验证的工作流沉淀为可复用工具。

## 许可证

[MIT](LICENSE) © 2026 邱衍锋
