# 参数速查与调参指南

脚本所有可调项集中在文件头部"可直接修改的默认参数区"（约第 51–70 行）与命令行 `argparse`（约第 1750 行）。命令行参数优先级高于默认区。

## 命令行参数

| 参数 | 类型/默认 | 说明 |
|---|---|---|
| `input`（位置参数，可选） | 无 | 输入点云路径；不填则自动用同目录点云或 `DEFAULT_INPUT_PC` |
| `-o`, `--output` | 点云同目录/`切片成果` | 输出目录，不存在会自动创建 |
| `--unit` | auto | `auto`/`m`/`mm`。auto 用 Z 跨度判定：Z<150 且 XY<500 判为米 |
| `--pixel` | 12.0 (mm) | 平面/剖面栅格投影精度，影响矢量线细度与耗时 |
| `--no-png` | 关 | 不生成/不嵌入正射底图，只出矢量线 |
| `--png-pixel` | 无 | 统一覆盖底图分辨率(mm/px)；不填则分别用平面8/立面10/剖面10 |
| `--png-dir` | ortho | 底图输出子目录名（保持 ASCII，避免 CAD 中文路径解析失败） |
| `--png-relative` | 关 | 底图改相对路径引用（便于整体搬移；部分 CAD 解析中文/子目录会失败） |

## 默认参数区常量

| 常量 | 默认 | 作用 / 调整场景 |
|---|---|---|
| `DEFAULT_INPUT_PC` | None | 固定输入路径；None=优先同目录自动搜寻 |
| `DEFAULT_OUTPUT_FOLDER_NAME` | 切片成果 | 自动输出子目录名 |
| `DEFAULT_UNIT` | auto | 见上 |
| `DEFAULT_AUTO_ALIGN` | True | 自动摆正主轴；建筑本就正交也可关掉省时 |
| `DEFAULT_PIXEL_MM` | 12.0 | 平/剖栅格精度 |
| `DEFAULT_ELEV_PIXEL_MM` | 20.0 | 立面结构提取栅格精度 |
| `DEFAULT_OPENING_RECESS_MM` | 50.0 | 门窗相对外墙凹进阈值，推荐 45–100 |
| `DEFAULT_SAVE_XYZ` | False | 是否额外输出各切片 .xyz（默认关，避免冗余文件） |
| `DEFAULT_EMBED_ELEV_PNG` | True | 是否导出并嵌入正射底图 |
| `DEFAULT_PNG_DIR_NAME` | ortho | 底图子目录 |
| `DEFAULT_PNG_ABS_PATH` | True | 底图写绝对路径（兼容性最好） |
| `DEFAULT_PNG_PIXEL_PLAN` | 8.0 | 平面/屋面底图 mm/px |
| `DEFAULT_PNG_PIXEL_ELEV` | 10.0 | 立面底图 mm/px |
| `DEFAULT_PNG_PIXEL_SEC` | 10.0 | 剖面底图 mm/px |
| `DEFAULT_NUM_FLOORS` | None | 层数；None=自动检测，识别错时手动填数字（如 3） |
| `DEFAULT_SEC_THICK_MM` | 200.0 | 剖面切片厚度 |

## 调参决策表

| 现象 | 优先调整 |
|---|---|
| 层数识别错（少一层/多一层） | 设 `DEFAULT_NUM_FLOORS` 为实际层数 |
| 单位不对（尺寸差 1000 倍） | `--unit m` 或 `--unit mm` 强制 |
| 辅助线太粗糙 | 减小 `--pixel`（如 8）；立面改 `DEFAULT_ELEV_PIXEL_MM` |
| 门窗漏提/误提过多 | 调 `DEFAULT_OPENING_RECESS_MM`（45–100 之间试） |
| 底图模糊 | 减小 `--png-pixel`（如 5–6），注意文件变大 |
| 底图在 CAD 不显示 | 绝对路径失效→改 `--png-relative`；或检查 ortho/ 是否被移动 |
| 剖面线稀疏 | 减小 `DEFAULT_SEC_THICK_MM` 让剖切带更贴合，或增大 `--pixel` 反而不利；优先保证剖切带落在墙体上 |
| 运行慢/点云过大 | 先在 CloudCompare 降采样、裁掉植被地面，再输入 |
| 主轴旋错（斜着摆正） | 检查是否有大斜墙/连廊干扰；必要时 `DEFAULT_AUTO_ALIGN=False` 手动在 CAD 摆正 |

## 输入格式细节

- `.e57`：逐站读取，自动合并 RGB（0–1 归一化会 ×255）；需 `pye57`。
- `.las/.laz`：`laspy` 读取，颜色按 16 位 (÷257) 或 8 位自适应；需 `laspy`。
- `.ply`：仅 ASCII；按 header 属性名定位 x/y/z/red/green/blue。
- `.pts/.xyz/.csv/.txt`：扫描前 15 行推断列数——≥7 列按 `X Y Z Intensity R G B`，=6 列按 `X Y Z R G B`，否则仅 `X Y Z`；rgb 值需在 0–255 才认作颜色。
- `.rcp/.rcs` 不支持：先在 ReCap/CloudCompare 导出为上述格式。

## 输出图层命名规则

- 平面：`PLAN_{n}F_Z+1000_WALL`、`PLAN_{n}F_Z+2100_HEAD`、`PLAN_{n}F_BEAM`
- 屋面：`PLAN_ROOF_OUTLINE`、`PLAN_ROOF_STRUCT`
- 立面：`ELEV_SOUTH`、`ELEV_NORTH`、`ELEV_EAST`、`ELEV_WEST`
- 剖面：`SEC_Y0000`、`SEC_X0000`
- 底图：`IMG_PLAN_{n}F`、`IMG_PLAN_ROOF`、`IMG_ELEV_{方向}`、`IMG_SEC_*`
- 标注/标高：`ANNO_TITLE`、`ANNO_CN`（字体 simhei.ttf）、`REF_LEVEL`
