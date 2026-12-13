# 算法说明（供二次开发 / 调参理解）

脚本约 1800 行，主入口 `run_pipeline()`。整体流程：读取点云 → 单位归一 → 主体裁剪 → 楼层检测 → 主轴摆正 → 构造多视图任务 → 逐视图提取 → 写入 DXF/CSV/PNG。

## 1. 读取与单位

- `resolve_input_point_cloud()`：命令行 > 同目录自动搜寻 > 默认路径。
- `load_point_cloud()`：按扩展名分派；剔除非有限值（NaN/Inf）；RGB 统一到 0–255 uint8。
- `detect_unit_scale()`：0.5%–99.5% 分位跨度判单位，Z<150 且 XY<500 判为米（×1000 转 mm）。

## 2. 楼层检测 `detect_building_floors()`

- Z 轴 30mm 分箱直方图，3-bin 平滑 `[0.25,0.5,0.25]` 防厚楼板双峰。
- `scipy.signal.find_peaks`，`distance=2100mm`（最小层高），prominence 取最大峰 4% 与总数 0.3% 的较大者。
- 1F 补峰：最低峰距底部 >1800mm 时在底部区间再找局部峰。
- 楼层 vs 屋面判定：某峰上方 [+700,+2000] 有足够墙体点云且距顶 ≥1900mm 才算可住人楼层，否则归为屋面候选。
- `force_floors` 指定层数时，不足则按平均层高外推。

## 3. 主轴摆正 `estimate_dominant_angle_deg()`

- 先用 15mm 栅格、长度≥500mm 的 Hough 线段做 0.5° 环形直方图找主峰；
- 再对主峰 ±2.5° 内线段以长度加权、4θ 倍角向量求环形均角（天然满足 90° 周期）；
- 返回 mod 90° 的角度（[-45°,45°)），`run_pipeline` 中旋转 `-dom_deg`。
- 墙体取样带：1F 的 +900~+1300mm；1F 点不足时联合所有楼层同高度带。偏差 <0.15° 不旋转。

## 4. 平面提取

- 每层两条带：`Z+1000` 厚160mm（墙体）、`Z+2100` 厚120mm（门窗过梁）；梁带取 `max(f_h+2300, 上层-550)`。
- 屋面平面取全屋顶露天表面点（`_extract_roof_surface_points`：150mm 网格每格最高点下 600mm 带内保留点）。
- `extract_lines_from_2d_points()`：栅格化 → 形态学 → `HoughLinesP` → 世界坐标线段。

## 5. 屋面 `extract_roof_plan_polylines()`

- 外轮廓：`connectedComponents` + 面积过滤 + `approxPolyDP(1000mm)` 化简为闭合多段线。
- 屋脊线/高低屋面分界：由屋面高程图 `Z=-depth`，高斯+中值平滑后取单像素局部极大脊峰，避免宽条带多重影线。
- 结构线用 `merge_collinear_segments()` 合并共线、`filter_section_structural_lines()` 过滤短斜线。

## 6. 立面 `extract_facade_structural_polylines()`

- 外轮廓：`RETR_EXTERNAL` 只取最外圈，`approxPolyDP(80mm)` 化简。
- 墙面/屋面结构线：深度图 `Sobel` 梯度 >450mm 的单像素峰（形态学非极大抑制）+ 内部大镂空边界。
- 门窗：三路候选合并——① 横向外墙基准凹进（`recess_thresh_mm`，默认50mm）；② 激光穿透空洞；③ Lab 色彩局部对比（剔除顶部220mm 檐影/底部650mm 勒脚带）。面积 0.16–12 m²、宽300–4500mm、高360–4200mm、凸包占比≥0.52，IOU 去重，输出正交矩形。
- 无 RGB 点云也能出灰度底图与几何门窗。

## 7. 剖面 `optimize_section_with_plan_and_elev()`

沿剖切带（Y=0 或 X=0，厚 200mm）联合优化：

1. 平面墙体求交：各层平面墙线与剖切平面求交，得到横坐标，再以剖切带 ±140mm、层中部高度的点云支撑（≥12点）确认实体墙，生成竖向墙线；跳过与剖面近平行纵墙。
2. 屋面包络：剖切带顶部的 Z 分箱取 95 分位上缘，识别双层屋顶下缘，`approxPolyDP(55mm)` 简化坡线，断段>450mm 拆开；剖切带稀疏时补立面顶部轮廓。
3. 楼板线：楼层标高 ±160mm 的点云，100mm 分箱占位，桥接≤600mm 遮挡间隙，≥800mm 的生成水平线。
4. 门窗投影：取剖切面后方 0–3.5m 视野做立面提取，只保留落在建筑跨度内、高≤屋面、宽≤3.2m、高≤3.0m 的洞口，辅助对齐窗台/过梁。
5. `merge_collinear_segments(perp_tol=40mm, gap_tol=150mm)` 收尾。
6. 投影方向固定右手系（SEC_Y: u=X 切Y；SEC_X: u=-Y 切X），不镜像。

## 8. 输出与图层顺序

- DXF：`ezdxf.new("R2010")`，单位 MM，`$INSUNITS=4`，`ANNO_CN` 用 simhei.ttf。
- 版式：`step_x = max(宽,深)+5000mm`，平面行 y=0、立面行、剖面行依次下移，标题与标高线独立图层。
- 先写所有 PNG `add_image`（透明标志 USE_TRANSPARENCY），再写线段/多段线/文字，`set_redraw_order` 把底图压到最底。
- 底图路径：默认绝对（`add_image_def(filename=绝对路径)`），`--png-relative` 改相对输出目录。

## 关键函数索引

| 行段（原脚本） | 函数 | 职责 |
|---|---|---|
| 92 | resolve_input_point_cloud | 输入定位 |
| 135 | load_point_cloud | 多格式读取 |
| 283 | detect_unit_scale | 单位判定 |
| 296 | detect_building_floors | 楼层/屋面检测 |
| 368 | estimate_dominant_angle_deg | 主轴角 |
| 427 | extract_lines_from_2d_points | 二维线提取 |
| 503/544 | _save_rgba_ortho_png / _rasterize_uvd | 底图与栅格化 |
| 632 | _extract_roof_surface_points | 屋顶表面点 |
| 694 | extract_roof_plan_polylines | 屋面平面 |
| 788 | extract_facade_structural_polylines | 立面 |
| 1008 | merge_collinear_segments | 共线合并 |
| 1125 | optimize_section_with_plan_and_elev | 剖面联合优化 |
| 1297 | run_pipeline | 全流程编排 |
