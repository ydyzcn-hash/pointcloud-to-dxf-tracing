#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""
建筑点云自动切片与 DXF 描图辅助线生成脚本（适配天正建筑 / AutoCAD，毫米单位）
支持任意层数（1~N 层）建筑的平面、四向立面、剖面及屋面自动提取：
1. 自动摆正建筑主轴: 亚度级环形加权主轴估计并旋转至正交，确保平/立/剖严格正交对齐。
2. 立面极简结构化提取（告别砖缝/杂物线团）:
   - 采用【局部外墙 Z-Buffer 基准 + 物理凹进/穿透洞口掩膜 + 局部色彩补充 + 矩形规整】；
   - 仅提取代表性的【外墙轮廓、屋面坡线、门窗洞口多段线】与【±0.000/各层/屋面标高线】；
   - 不再对砖瓦纹理跑 Canny 边缘提取，彻底消除杂乱线团；
   - 同步输出 1:1 透明背景高清正射 RGBA 底图（绝对路径嵌入，CAD 内可随时开关）。
3. 平面与剖面: 各层墙体/门窗过梁/梁/屋面分图层清晰输出，剖面自动轮廓化防糊块且保证右手系方向不镜像。
4. 平/立/剖 PNG 底图附着（每个视图独立）:
   - 每个楼层平面、屋面平面、四个立面、两个剖面各生成一张 1:1 正射底图，
     统一输出到 `ortho/` 子目录，DXF 内默认用绝对路径引用（加 --png-relative 可改相对路径）；
   - 每个视图使用独立图层（IMG_PLAN_1F / IMG_ELEV_SOUTH / IMG_SEC_Y0000…），
     CAD 图层面板可逐张开关、单独调整透明度；
   - 点云无 RGB 时自动生成灰度轮廓底图（不再整块跳过），保证任何点云都有底可对；
   - 底图精度独立可调（--png-pixel），并输出「PNG底图清单.csv」记录每张图的层级/插入点/尺寸。
"""

import argparse
import csv
import math
import os
import sys
import traceback
from dataclasses import dataclass
from typing import List, Optional, Tuple

try:
    import cv2
    import ezdxf
    from ezdxf.entities.image import Image as DxfImage
    import numpy as np
except ImportError as _imp_err:
    _log_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "切片运行日志.txt")
    _msg = (
        f"[缺少依赖库] {_imp_err}\n"
        "请在命令行运行以下命令安装所需库后再重试:\n"
        "    py -m pip install -U numpy scipy opencv-python ezdxf -i https://pypi.tuna.tsinghua.edu.cn/simple\n"
    )
    print(_msg)
    with open(_log_path, "w", encoding="utf-8") as _lf:
        _lf.write(_msg)
    if sys.stdin and sys.stdin.isatty():
        try:
            input("按回车键退出...")
        except (EOFError, OSError):
            pass
    sys.exit(1)


# ==============================================================================
# 可直接修改的默认参数区（不传命令行参数直接运行时生效）
# ==============================================================================
DEFAULT_INPUT_PC = None  # 设为 None 表示优先自动读取“脚本所在当前文件夹”的点云文件
DEFAULT_OUTPUT_FOLDER_NAME = "切片成果"  # 自动在点云所在文件夹内新建此子文件夹
DEFAULT_UNIT = "auto"                    # "auto" 自动识别 | "m" 强制米 | "mm" 强制毫米
DEFAULT_AUTO_ALIGN = True                # True=自动把建筑主墙方向摆正为正交
DEFAULT_PIXEL_MM = 12.0                  # 平面/剖面栅格精度 (mm)
DEFAULT_ELEV_PIXEL_MM = 20.0             # 立面结构提取栅格精度 (mm)
DEFAULT_OPENING_RECESS_MM = 50.0         # 门窗相对外墙凹进判定阈值 (mm)，推荐 45~100
DEFAULT_SAVE_XYZ = False                 # False=只输出CAD描图成果，不生成多余.xyz
DEFAULT_EMBED_ELEV_PNG = True            # True=导出各平/立/剖正射RGB图并1:1嵌入(IMG_*图层)
DEFAULT_PNG_DIR_NAME = "ortho"           # 底图 PNG 输出子目录（纯 ASCII，避免 CAD 解析中文路径失败）
DEFAULT_PNG_ABS_PATH = True              # True=IMAGEDEF 写绝对路径（兼容性最好）；False=写相对路径（便于整体搬移）
DEFAULT_PNG_PIXEL_PLAN = 8.0             # 平面/屋面底图分辨率 (mm/px)，越小越清晰
DEFAULT_PNG_PIXEL_ELEV = 10.0             # 立面底图分辨率 (mm/px)
DEFAULT_PNG_PIXEL_SEC = 10.0              # 剖面底图分辨率 (mm/px)
DEFAULT_NUM_FLOORS: Optional[int] = None     # 建筑层数，None=自动检测(支持1~N层)；可手动指定如 3
DEFAULT_SEC_THICK_MM = 200.0             # 剖面切片厚度(mm)
# ==============================================================================

SUPPORTED_EXTS = (".pts", ".xyz", ".e57", ".las", ".laz", ".ply", ".csv")


@dataclass
class ViewJob:
    view_group: str
    view_title: str
    layer_name: str
    aci_color: int
    pts_data: np.ndarray
    pts_rgb: Optional[np.ndarray]
    row_idx: int
    col_idx: int
    mode: str = "slice"      # "slice" | "facade_poly" | "roof_edge"
    pixel_mm: float = DEFAULT_PIXEL_MM
    min_pts: int = 2
    hough_thresh: int = 18
    min_len_mm: float = 150.0


def resolve_input_point_cloud(cli_input: Optional[str]) -> str:
    """优先顺序: 1) 命令行指定文件 -> 2) 脚本所在当前文件夹内的点云 -> 3) DEFAULT_INPUT_PC。"""
    if cli_input:
        path = os.path.abspath(cli_input)
        if not os.path.isfile(path):
            raise FileNotFoundError(f"找不到指定的点云文件: {path}")
        return path

    script_dir = os.path.dirname(os.path.abspath(__file__))
    # 按扩展名优先级在脚本当前文件夹内自动搜寻点云文件
    for ext in SUPPORTED_EXTS:
        for fname in sorted(os.listdir(script_dir)):
            if fname.lower().endswith(ext):
                cand = os.path.join(script_dir, fname)
                if os.path.isfile(cand):
                    print(f"[信息] 自动定位当前文件夹点云: {cand}")
                    return cand

    if DEFAULT_INPUT_PC and os.path.isfile(DEFAULT_INPUT_PC):
        return os.path.abspath(DEFAULT_INPUT_PC)

    raise FileNotFoundError(
        f"在脚本当前文件夹 ({script_dir}) 中未找到支持的点云文件 {SUPPORTED_EXTS}。\n"
        "提示: 如果文件夹里是 .rcp/.rcs，请使用 .e57 或在 ReCap/CloudCompare 中导出为 .pts/.xyz。"
    )


def _filter_finite_points(
    pts: np.ndarray, rgb: Optional[np.ndarray]
) -> Tuple[np.ndarray, Optional[np.ndarray]]:
    """剔除含 NaN/Inf 的异常点坐标。"""
    finite_mask = np.isfinite(pts).all(axis=1)
    if not np.all(finite_mask):
        removed = int(len(pts) - np.sum(finite_mask))
        print(f"[提示] 已自动剔除 {removed:,} 个无效(NaN/Inf)点")
        pts = pts[finite_mask]
        if rgb is not None:
            rgb = rgb[finite_mask]
    if len(pts) == 0:
        raise ValueError("点云中无有效三维坐标点。")
    return pts, rgb


def load_point_cloud(path: str) -> Tuple[np.ndarray, Optional[np.ndarray]]:
    print("[信息] 正在读取点云文件（含RGB颜色信息），请稍候...")
    ext = os.path.splitext(path)[1].lower()
    if ext == ".e57":
        try:
            import pye57
        except ImportError as exc:
            raise ImportError(
                "检测到 .e57 点云文件，需要先安装 pye57 库。请在命令行运行:\n"
                "    py -m pip install pye57 -i https://pypi.tuna.tsinghua.edu.cn/simple"
            ) from exc
        e57 = pye57.E57(path)
        all_pts, all_rgb = [], []
        has_rgb = True
        for scan_idx in range(e57.scan_count):
            data = e57.read_scan(scan_idx, colors=True, ignore_missing_fields=True)
            pts_i = np.column_stack([data["cartesianX"], data["cartesianY"], data["cartesianZ"]]).astype(np.float64)
            all_pts.append(pts_i)
            if has_rgb and ("colorRed" in data and "colorGreen" in data and "colorBlue" in data):
                rgb_i = np.column_stack([data["colorRed"], data["colorGreen"], data["colorBlue"]]).astype(np.float64)
                if np.max(rgb_i) <= 1.05:
                    rgb_i = rgb_i * 255.0
                all_rgb.append(np.clip(rgb_i, 0, 255).astype(np.uint8))
            else:
                has_rgb = False
        pts_merged = np.vstack(all_pts)
        rgb_merged = np.vstack(all_rgb) if (has_rgb and all_rgb) else None
        if rgb_merged is not None:
            print(f"[信息] 成功读取 .e57 点云及 RGB 颜色通道 ({len(pts_merged):,} 点, {e57.scan_count} 站)")
        return _filter_finite_points(pts_merged, rgb_merged)

    if ext in (".las", ".laz"):
        import laspy
        las = laspy.read(path)
        pts = np.vstack((las.x, las.y, las.z)).T.astype(np.float64)
        rgb = None
        if hasattr(las, "red") and hasattr(las, "green") and hasattr(las, "blue"):
            r, g, b = np.asarray(las.red), np.asarray(las.green), np.asarray(las.blue)
            max_c = max(float(np.max(r)), float(np.max(g)), float(np.max(b)))
            scale_c = 257.0 if max_c > 255.0 else 1.0
            rgb = np.vstack((r / scale_c, g / scale_c, b / scale_c)).T.clip(0, 255).astype(np.uint8)
        return _filter_finite_points(pts, rgb)

    if ext == ".ply":
        with open(path, "rb") as f:
            header_lines = []
            while True:
                raw_line = f.readline()
                if not raw_line:
                    break
                line = raw_line.decode("utf-8", errors="ignore").strip()
                header_lines.append(line)
                if line == "end_header":
                    break
            if not any("format ascii" in h.lower() for h in header_lines):
                raise ValueError("暂不支持二进制 PLY，请在 CloudCompare 中另存为 ASCII .xyz 或 .ply")

            vertex_count = None
            in_vertex = False
            vertex_props: List[str] = []
            for h in header_lines:
                toks = h.split()
                if not toks:
                    continue
                if toks[0] == "element":
                    in_vertex = (len(toks) >= 2 and toks[1] == "vertex")
                    if in_vertex and len(toks) >= 3:
                        vertex_count = int(toks[2])
                elif toks[0] == "property" and in_vertex:
                    vertex_props.append(toks[-1].lower())

            ix = vertex_props.index("x") if "x" in vertex_props else 0
            iy = vertex_props.index("y") if "y" in vertex_props else 1
            iz = vertex_props.index("z") if "z" in vertex_props else 2
            has_ply_rgb = all(k in vertex_props for k in ("red", "green", "blue"))
            if has_ply_rgb:
                usecols = (ix, iy, iz, vertex_props.index("red"), vertex_props.index("green"), vertex_props.index("blue"))
            else:
                usecols = (ix, iy, iz)

            data = np.loadtxt(f, dtype=np.float64, usecols=usecols, max_rows=vertex_count)
            if data.ndim == 1:
                data = data.reshape(1, -1)
            pts = data[:, :3]
            rgb = None
            if has_ply_rgb and data.shape[1] >= 6:
                c = data[:, 3:6]
                if np.min(c) >= -1e-6 and np.max(c) <= 1.0001:
                    c = c * 255.0
                rgb = np.clip(c, 0, 255).astype(np.uint8)
            return _filter_finite_points(pts, rgb)

    skip = 0
    sample_rows: List[List[str]] = []
    delimiter = "," if ext == ".csv" else None
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for line_idx in range(15):
            raw = f.readline()
            if not raw:
                break
            s = raw.strip()
            if not s or s.startswith("#") or s.startswith("//"):
                if not sample_rows:
                    skip = line_idx + 1
                continue
            parts = [p for p in s.replace(",", " ").split() if p]
            if len(parts) < 3:
                if not sample_rows:
                    skip = line_idx + 1
                continue
            try:
                [float(p) for p in parts[:3]]
                sample_rows.append(parts)
                if len(sample_rows) >= 5:
                    break
            except ValueError:
                if not sample_rows:
                    skip = line_idx + 1

    if not sample_rows:
        raise ValueError(f"点云文件未包含有效坐标行: {path}")

    sample_cols = min(len(r) for r in sample_rows)
    if sample_cols >= 7:
        # 标准 .pts/.txt 多列格式: X Y Z Intensity R G B ...
        usecols = (0, 1, 2, 4, 5, 6)
    elif sample_cols == 6:
        usecols = (0, 1, 2, 3, 4, 5)
    else:
        usecols = (0, 1, 2)

    data = np.loadtxt(path, delimiter=delimiter, skiprows=skip, dtype=np.float64, usecols=usecols)
    if data.ndim == 1:
        data = data.reshape(1, -1)
    pts = data[:, :3]
    rgb = None
    if data.shape[1] >= 6:
        c = data[:, 3:6]
        c_min, c_max = float(np.min(c)), float(np.max(c))
        # 仅当数值处于合法 RGB 区间且非带负值的法线向量时才作为颜色通道
        if c_min >= -1e-6 and c_max <= 255.0 + 1e-6:
            if c_max <= 1.0001:
                c = c * 255.0
            rgb = np.clip(c, 0, 255).astype(np.uint8)
            print(f"[信息] 成功读取点云 RGB 颜色通道 ({len(pts):,} 点)")
    return _filter_finite_points(pts, rgb)


def detect_unit_scale(pts: np.ndarray, force_unit: str = "auto") -> float:
    if force_unit == "m":
        return 1000.0
    if force_unit == "mm":
        return 1.0
    q_low = np.percentile(pts, 0.5, axis=0)
    q_high = np.percentile(pts, 99.5, axis=0)
    span = q_high - q_low
    if span[2] < 150.0 and max(span[0], span[1]) < 500.0:
        return 1000.0
    return 1.0


def detect_building_floors(z_mm: np.ndarray, force_floors: Optional[int] = None) -> Tuple[List[float], float]:
    """
    自动检测任意层数建筑的各层楼地面标高及屋面标高 (mm):
    利用 Z 轴点云密度直方图 + scipy.signal.find_peaks 识别所有水平楼板峰（最小层高间距 2100mm）。
    返回: (floor_z_list, z_roof)
    """
    from scipy.signal import find_peaks

    z_min, z_max = np.percentile(z_mm, [0.5, 99.5])
    bin_w = 30.0
    bins = np.arange(z_min, z_max + bin_w, bin_w)
    if len(bins) < 4:
        z_1f = float(np.percentile(z_mm, 5))
        return [z_1f], max(z_1f + 2800.0, float(z_max))
    hist, edges = np.histogram(z_mm, bins=bins)
    centers = (edges[:-1] + edges[1:]) * 0.5

    # 3-bin 平滑避免厚楼板分裂成双峰
    kernel = np.array([0.25, 0.5, 0.25])
    hist_smooth = np.convolve(hist, kernel, mode="same")

    min_dist_bins = max(10, int(round(2100.0 / bin_w)))
    min_prom = max(float(np.max(hist_smooth)) * 0.04, len(z_mm) * 0.003)
    peaks, _ = find_peaks(hist_smooth, distance=min_dist_bins, prominence=min_prom)

    peak_zs = [float(centers[idx]) for idx in peaks]

    # 确保有 1F 地面标高（用平滑后局部峰值与合理点数占比防止室外零星路缘石误判）
    if not peak_zs:
        z_1f = float(np.percentile(z_mm, 5))
        peak_zs = [z_1f]
    elif peak_zs[0] - z_min > 1800.0:
        sub1 = z_mm[(z_mm >= z_min) & (z_mm <= z_min + 1800.0)]
        if len(sub1) >= max(200, int(len(z_mm) * 0.005)):
            h1, e1 = np.histogram(sub1, bins=np.arange(z_min, z_min + 1800.0 + bin_w, bin_w))
            h1_s = np.convolve(h1, kernel, mode="same")
            idx1 = int(np.argmax(h1_s))
            peak_zs.insert(0, float((e1[idx1] + e1[idx1 + 1]) * 0.5))

    # 区分各可住人楼层与屋面：距离顶部不足 1900mm 的峰、或上方缺乏足够墙体空间/点云支撑的顶板不作为楼层
    if force_floors is not None and force_floors >= 1:
        if len(peak_zs) >= force_floors:
            floors = peak_zs[:force_floors]
            z_roof = peak_zs[force_floors] if len(peak_zs) > force_floors else max(floors[-1] + 2800.0, float(z_max) - 500.0)
        else:
            floors = list(peak_zs)
            avg_h = (floors[-1] - floors[0]) / max(1, len(floors) - 1) if len(floors) > 1 else 3200.0
            while len(floors) < force_floors:
                floors.append(floors[-1] + avg_h)
            z_roof = max(floors[-1] + 2800.0, float(z_max) - 500.0)
    else:
        floors = []
        roof_candidates = []
        for idx, pz in enumerate(peak_zs):
            # 判断该标高上方 [pz+700, pz+2000] 是否有足够墙体点云，且距顶部 >= 1900mm
            has_wall_above = int(np.sum((z_mm >= pz + 700.0) & (z_mm <= pz + 2000.0))) >= max(200, int(len(z_mm) * 0.004))
            has_next_level = (idx + 1 < len(peak_zs)) or ((z_max - pz) >= 1900.0)
            if (z_max - pz) >= 1900.0 and has_wall_above and has_next_level:
                floors.append(pz)
            else:
                roof_candidates.append(pz)
        if not floors:
            floors = [peak_zs[0]]
            roof_candidates = peak_zs[1:]
        if roof_candidates:
            z_roof = roof_candidates[0]
        else:
            z_roof = max(floors[-1] + 2800.0, float(z_max) - 600.0)

    return floors, float(z_roof)


def estimate_dominant_angle_deg(pts_xy: np.ndarray) -> float:
    """
    亚度级建筑主轴角度估计 (mod 90°, 返回 [-45°, +45°) 范围的角度):
    先用 0.5° 环形直方图定位主峰，再对主峰 ±2.5° 邻域线段按长度加权求环形均角。
    """
    segs = extract_lines_from_2d_points(
        pts_xy, pixel_size_mm=15.0, min_pts_per_pixel=2, hough_threshold=20, min_line_len_mm=500.0
    )
    if not segs:
        return 0.0

    angles = []
    lengths = []
    step_deg = 0.5
    n_bins = int(round(90.0 / step_deg))
    bins = np.zeros(n_bins, dtype=np.float64)

    for x1, y1, x2, y2 in segs:
        length = math.hypot(x2 - x1, y2 - y1)
        if length < 1e-3:
            continue
        ang = ((math.degrees(math.atan2(y2 - y1, x2 - x1)) + 45.0) % 90.0) - 45.0
        idx = int(round((ang + 45.0) / step_deg)) % n_bins
        bins[idx] += length
        angles.append(ang)
        lengths.append(length)

    if not angles:
        return 0.0

    # 环形平滑防止 ±45° 边界分裂
    smooth = 0.25 * np.roll(bins, 1) + 0.5 * bins + 0.25 * np.roll(bins, -1)
    peak_deg = float(np.argmax(smooth)) * step_deg - 45.0

    # 对主峰邻域 ±2.5° 内线段采用 4θ 倍角向量求长度加权均角（天然满足 90° 周期性）
    sin_sum = 0.0
    cos_sum = 0.0
    for ang, length in zip(angles, lengths):
        diff = ((ang - peak_deg + 45.0) % 90.0) - 45.0
        if abs(diff) <= 2.5:
            rad4 = math.radians(4.0 * ang)
            sin_sum += length * math.sin(rad4)
            cos_sum += length * math.cos(rad4)

    if abs(sin_sum) < 1e-9 and abs(cos_sum) < 1e-9:
        return peak_deg
    return 0.25 * math.degrees(math.atan2(sin_sum, cos_sum))


def _clip_outliers_mask(pts: np.ndarray) -> np.ndarray:
    q_low = np.percentile(pts[:, :2], 0.2, axis=0)
    q_high = np.percentile(pts[:, :2], 99.8, axis=0)
    margin = 2000.0
    return (
        (pts[:, 0] >= q_low[0] - margin) & (pts[:, 0] <= q_high[0] + margin) &
        (pts[:, 1] >= q_low[1] - margin) & (pts[:, 1] <= q_high[1] + margin)
    )


def extract_lines_from_2d_points(
    pts_2d: np.ndarray,
    pixel_size_mm: float = 12.0,
    min_pts_per_pixel: int = 2,
    hough_threshold: int = 18,
    min_line_len_mm: float = 150.0,
    max_line_gap_mm: float = 120.0,
    outline_solid_blobs: bool = False,
) -> List[Tuple[float, float, float, float]]:
    if len(pts_2d) < 10:
        return []
    m = _clip_outliers_mask(pts_2d)
    pts_2d = pts_2d[m]
    if len(pts_2d) < 10:
        return []

    x_min, y_min = np.min(pts_2d, axis=0)
    x_max, y_max = np.max(pts_2d, axis=0)
    pad = 200.0
    x0, y0 = x_min - pad, y_min - pad

    max_dim = 10000
    span_x = x_max - x_min + 2 * pad
    span_y = y_max - y_min + 2 * pad
    if max(span_x, span_y) / pixel_size_mm > max_dim:
        pixel_size_mm = max(pixel_size_mm, max(span_x, span_y) / max_dim)

    w = int(math.ceil(span_x / pixel_size_mm)) + 1
    h = int(math.ceil(span_y / pixel_size_mm)) + 1

    gx = np.clip(np.floor((pts_2d[:, 0] - x0) / pixel_size_mm).astype(np.int32), 0, w - 1)
    gy = np.clip(np.floor((pts_2d[:, 1] - y0) / pixel_size_mm).astype(np.int32), 0, h - 1)

    grid = np.zeros((h, w), dtype=np.int32)
    np.add.at(grid, (gy, gx), 1)

    binary = (grid >= min_pts_per_pixel).astype(np.uint8) * 255
    k3 = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    closed = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, k3, iterations=1)

    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(closed, connectivity=8)
    clean = np.zeros_like(closed)
    min_area_px = max(6, int(150.0 / pixel_size_mm))
    for lbl in range(1, num_labels):
        if stats[lbl, cv2.CC_STAT_AREA] >= min_area_px:
            clean[labels == lbl] = 255

    if outline_solid_blobs:
        eroded = cv2.erode(clean, k3, iterations=2)
        interior = cv2.dilate(eroded, k3, iterations=1)
        clean = cv2.bitwise_xor(clean, interior)

    min_len_px = max(3, int(round(min_line_len_mm / pixel_size_mm)))
    max_gap_px = max(2, int(round(max_line_gap_mm / pixel_size_mm)))
    raw_lines = cv2.HoughLinesP(
        clean,
        rho=1,
        theta=np.pi / 180.0,
        threshold=hough_threshold,
        minLineLength=min_len_px,
        maxLineGap=max_gap_px,
    )
    if raw_lines is None:
        return []

    segments: List[Tuple[float, float, float, float]] = []
    for px1, py1, px2, py2 in np.asarray(raw_lines).reshape(-1, 4):
        segments.append((
            x0 + (px1 + 0.5) * pixel_size_mm,
            y0 + (py1 + 0.5) * pixel_size_mm,
            x0 + (px2 + 0.5) * pixel_size_mm,
            y0 + (py2 + 0.5) * pixel_size_mm,
        ))
    return segments


def _save_rgba_ortho_png(
    rgb_grid: Optional[np.ndarray],
    valid_mask: np.ndarray,
    png_out_path: str,
    depth_grid: Optional[np.ndarray] = None,
) -> None:
    """
    将正射栅格（无点云区域自动透明）编码并保存为 PNG 文件。
    rgb_grid 为 None 时（点云无颜色通道）自动退化为灰度晕渲底图，
    保证任何点云都能得到一张可用于对位的 1:1 底图。
    """
    os.makedirs(os.path.dirname(png_out_path) or ".", exist_ok=True)
    k3 = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    alpha_src = cv2.morphologyEx(valid_mask.astype(np.uint8) * 255, cv2.MORPH_CLOSE, k3, iterations=1)

    if rgb_grid is not None:
        rgb_src = cv2.morphologyEx(rgb_grid, cv2.MORPH_CLOSE, k3, iterations=1)
    else:
        # 灰度兜底：深度做轻微明暗（近处略亮），并叠加轮廓加深，避免整片死灰
        gray = np.full(valid_mask.shape, 232, dtype=np.uint8)
        if depth_grid is not None and np.any(valid_mask):
            d = np.where(valid_mask, depth_grid, np.nan)
            d_min, d_max = float(np.nanmin(d)), float(np.nanmax(d))
            if d_max - d_min > 1.0:
                t = (d - d_min) / (d_max - d_min)
                gray = np.nan_to_num(
                    np.clip(232.0 - 34.0 * (1.0 - t), 190.0, 246.0), nan=232.0
                ).astype(np.uint8)
                gray[~valid_mask] = 232
        edge = cv2.dilate(valid_mask.astype(np.uint8), k3, iterations=1) - valid_mask.astype(np.uint8)
        gray[edge > 0] = 168
        rgb_src = cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB)

    bgra = cv2.cvtColor(np.flipud(rgb_src), cv2.COLOR_RGB2BGRA)
    bgra[:, :, 3] = np.flipud(alpha_src)
    ok, buf = cv2.imencode(".png", bgra)
    if not ok:
        raise RuntimeError(f"正射底图 PNG 编码失败: {png_out_path}")
    buf.tofile(png_out_path)


def _rasterize_uvd(
    pts_uvd: np.ndarray,
    pts_rgb: Optional[np.ndarray],
    pixel_size_mm: float,
    max_dim: int = 5000,
) -> Optional[Tuple[float, float, float, int, int, np.ndarray, Optional[np.ndarray]]]:
    """将 (u, v, depth) 点云投影为前景优先 Z-Buffer 深度图及可选 RGB 栅格。"""
    if len(pts_uvd) < 50:
        return None
    m = _clip_outliers_mask(pts_uvd)
    pts_uvd = pts_uvd[m]
    if pts_rgb is not None:
        pts_rgb = pts_rgb[m]
    if len(pts_uvd) < 50:
        return None

    u_min, v_min = np.min(pts_uvd[:, :2], axis=0)
    u_max, v_max = np.max(pts_uvd[:, :2], axis=0)
    pad = 250.0
    u0, v0 = u_min - pad, v_min - pad
    span_u = u_max - u_min + 2 * pad
    span_v = v_max - v_min + 2 * pad
    if max(span_u, span_v) / pixel_size_mm > max_dim:
        pixel_size_mm = max(pixel_size_mm, max(span_u, span_v) / float(max_dim))

    w = int(math.ceil(span_u / pixel_size_mm)) + 1
    h = int(math.ceil(span_v / pixel_size_mm)) + 1
    gu = np.clip(np.floor((pts_uvd[:, 0] - u0) / pixel_size_mm).astype(np.int32), 0, w - 1)
    gv = np.clip(np.floor((pts_uvd[:, 1] - v0) / pixel_size_mm).astype(np.int32), 0, h - 1)

    # 降序排列后赋值，确保最小 depth（最前景）覆盖后方像素
    order = np.argsort(pts_uvd[:, 2])[::-1]
    gu_s, gv_s = gu[order], gv[order]
    d_s = pts_uvd[order, 2].astype(np.float32)

    depth_grid = np.full((h, w), np.nan, dtype=np.float32)
    depth_grid[gv_s, gu_s] = d_s

    rgb_grid = None
    if pts_rgb is not None:
        rgb_grid = np.zeros((h, w, 3), dtype=np.uint8)
        rgb_grid[gv_s, gu_s] = pts_rgb[order]

    return float(u0), float(v0), float(pixel_size_mm), w, h, depth_grid, rgb_grid


def _extract_outer_polylines(
    occ_body: np.ndarray, u0: float, v0: float, pixel_size_mm: float, min_body_px: int
) -> List[List[Tuple[float, float]]]:
    """从主体掩膜提取简化后的闭合外轮廓多段线。"""
    polylines: List[List[Tuple[float, float]]] = []
    outer_cnts, _ = cv2.findContours(occ_body, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    eps_outer = max(2.0, 80.0 / pixel_size_mm)
    for cnt in outer_cnts:
        if cv2.contourArea(cnt) < min_body_px:
            continue
        approx = cv2.approxPolyDP(cnt, epsilon=eps_outer, closed=True)
        if len(approx) >= 3:
            polylines.append([
                (u0 + (float(pt[0]) + 0.5) * pixel_size_mm, v0 + (float(pt[1]) + 0.5) * pixel_size_mm)
                for pt in approx.reshape(-1, 2)
            ])
    return polylines


def _dedup_boxes_iou(
    boxes: List[Tuple[int, int, int, int, float]], iou_thresh: float = 0.40
) -> List[Tuple[int, int, int, int]]:
    """按面积降序对候选门窗矩形做非极大值抑制去重。"""
    boxes_sorted = sorted(boxes, key=lambda b: b[4], reverse=True)
    kept: List[Tuple[int, int, int, int]] = []
    for x, y, w, h, _ in boxes_sorted:
        x2, y2 = x + w, y + h
        overlap = False
        for kx, ky, kw, kh in kept:
            ix1, iy1 = max(x, kx), max(y, ky)
            ix2, iy2 = min(x2, kx + kw), min(y2, ky + kh)
            if ix2 > ix1 and iy2 > iy1:
                inter = float((ix2 - ix1) * (iy2 - iy1))
                union = float(w * h + kw * kh - inter)
                if inter / max(1.0, union) > iou_thresh or inter / float(min(w * h, kw * kh)) > 0.55:
                    overlap = True
                    break
        if not overlap:
            kept.append((x, y, w, h))
    return kept


def _extract_roof_surface_points(
    pts_local: np.ndarray,
    rgb: Optional[np.ndarray],
    z_floor_min: float,
    cell_mm: float = 150.0,
    band_mm: float = 600.0,
) -> Tuple[np.ndarray, Optional[np.ndarray]]:
    """
    提取全建筑露天屋顶表面点云（兼容多层主屋顶与外伸附房/棚顶等不同高度的屋面）:
    在平面网格中保留每个栅格最高点下方 band_mm 范围内的点，并剔除室内地面低点。
    """
    m_z = pts_local[:, 2] >= z_floor_min
    if not np.any(m_z):
        return pts_local[:0], (rgb[:0] if rgb is not None else None)
    p = pts_local[m_z]
    r = rgb[m_z] if rgb is not None else None

    x0, y0 = float(np.min(p[:, 0])), float(np.min(p[:, 1]))
    w = int(math.ceil((float(np.max(p[:, 0])) - x0) / cell_mm)) + 1
    h = int(math.ceil((float(np.max(p[:, 1])) - y0) / cell_mm)) + 1
    gx = np.clip(np.floor((p[:, 0] - x0) / cell_mm).astype(np.int32), 0, w - 1)
    gy = np.clip(np.floor((p[:, 1] - y0) / cell_mm).astype(np.int32), 0, h - 1)

    max_z = np.full((h, w), -np.inf, dtype=np.float32)
    np.maximum.at(max_z, (gy, gx), p[:, 2].astype(np.float32))
    keep = p[:, 2] >= (max_z[gy, gx] - band_mm)
    return p[keep], (r[keep] if r is not None else None)


def _extract_lines_from_binary_mask(
    mask: np.ndarray,
    u0: float,
    v0: float,
    pixel_size_mm: float,
    hough_threshold: int = 18,
    min_line_len_mm: float = 400.0,
    max_line_gap_mm: float = 160.0,
) -> List[Tuple[float, float, float, float]]:
    """从二值结构掩膜提取 Hough 直线段并映射到世界坐标。"""
    min_len_px = max(3, int(round(min_line_len_mm / pixel_size_mm)))
    max_gap_px = max(2, int(round(max_line_gap_mm / pixel_size_mm)))
    raw = cv2.HoughLinesP(
        mask,
        rho=1,
        theta=np.pi / 180.0,
        threshold=hough_threshold,
        minLineLength=min_len_px,
        maxLineGap=max_gap_px,
    )
    if raw is None:
        return []
    segs: List[Tuple[float, float, float, float]] = []
    for px1, py1, px2, py2 in np.asarray(raw).reshape(-1, 4):
        segs.append((
            u0 + (px1 + 0.5) * pixel_size_mm,
            v0 + (py1 + 0.5) * pixel_size_mm,
            u0 + (px2 + 0.5) * pixel_size_mm,
            v0 + (py2 + 0.5) * pixel_size_mm,
        ))
    return segs


def extract_roof_plan_polylines(
    pts_uvd: np.ndarray,
    pts_rgb: Optional[np.ndarray],
    pixel_size_mm: float = 20.0,
    png_out_path: Optional[str] = None,
) -> Tuple[
    List[List[Tuple[float, float]]],
    List[Tuple[float, float, float, float]],
    Optional[Tuple[float, float, float, float, int, int]],
]:
    """
    提取屋面外轮廓闭合多段线、屋脊线、高低屋面分界/檐口线，并导出 1:1 透明背景正射底图。
    """
    rast = _rasterize_uvd(pts_uvd, pts_rgb, pixel_size_mm)
    if rast is None:
        return [], [], None
    u0, v0, px, w, h, depth_grid, rgb_grid = rast
    valid = np.isfinite(depth_grid)

    img_box = None
    if png_out_path and (rgb_grid is not None or np.any(valid)):
        _save_rgba_ortho_png(rgb_grid, valid, png_out_path, depth_grid=depth_grid)
        img_box = (u0, v0, w * px, h * px, w, h)

    k3 = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    k5 = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    occ_solid = cv2.morphologyEx(valid.astype(np.uint8) * 255, cv2.MORPH_CLOSE, k5, iterations=2)
    occ_solid = cv2.morphologyEx(occ_solid, cv2.MORPH_OPEN, k3, iterations=1)
    n_lbl, lbls, st, _ = cv2.connectedComponentsWithStats(occ_solid, connectivity=8)
    occ_body = np.zeros_like(occ_solid)
    min_body_px = max(50, int((1000.0 / px) ** 2))
    for i in range(1, n_lbl):
        if st[i, cv2.CC_STAT_AREA] >= min_body_px:
            occ_body[lbls == i] = 255

    outer_polys = _extract_outer_polylines(occ_body, u0, v0, px, min_body_px)

    # 基于屋面高程图 Z = -depth 提取单像素级屋脊中心线与高低屋面分界线（防粗带产生多条乱线）
    struct_lines: List[Tuple[float, float, float, float]] = []
    if np.any(valid):
        z_raw = -depth_grid
        z_med_fill = float(np.nanmedian(z_raw))
        z_fill = np.where(valid, z_raw, z_med_fill).astype(np.float32)
        z_smooth = cv2.GaussianBlur(cv2.medianBlur(z_fill, 5), (11, 11), 2.5)
        occ_inner = cv2.erode(occ_body, k5, iterations=2) > 0

        # 1) 屋脊中心线：沿坡面横向/纵向取单像素局部极大脊峰，防止宽条带产生多条重影线
        d_px = max(10, int(round(400.0 / px)))
        ridge_mask = np.zeros((h, w), dtype=np.uint8)
        if h > 2 * d_px + 2 and w > 2 * d_px + 2:
            # 东西向主脊：在每列中仅标记一阶导数由正变负的局部高点（左右各 d_px 均低 >= 45mm）
            dz_y = np.gradient(z_smooth, axis=0)
            crest_ew = (
                (dz_y >= 0.0) & (np.roll(dz_y, -1, axis=0) <= 0.0) &
                ((z_smooth - np.roll(z_smooth, -d_px, axis=0)) > 45.0) &
                ((z_smooth - np.roll(z_smooth, d_px, axis=0)) > 45.0)
            )
            dz_x = np.gradient(z_smooth, axis=1)
            crest_ns = (
                (dz_x >= 0.0) & (np.roll(dz_x, -1, axis=1) <= 0.0) &
                ((z_smooth - np.roll(z_smooth, -d_px, axis=1)) > 45.0) &
                ((z_smooth - np.roll(z_smooth, d_px, axis=1)) > 45.0)
            )
            ridge_mask[(crest_ew | crest_ns) & occ_inner & valid] = 255
            ridge_mask = cv2.dilate(ridge_mask, k3, iterations=1)
            ridge_segs = _extract_lines_from_binary_mask(
                ridge_mask, u0, v0, px, hough_threshold=22, min_line_len_mm=1800.0, max_line_gap_mm=500.0
            )
            struct_lines.extend(
                merge_collinear_segments(ridge_segs, angle_tol_deg=3.0, perp_tol_mm=160.0, gap_tol_mm=500.0)
            )

        # 2) 高低屋面阶梯分界线 / 附房檐口线：用强高度突变阈值 + 单像素非极大抑制边缘（避免粗带糊线）
        z_med5 = cv2.medianBlur(z_fill, 5)
        gx = cv2.Sobel(z_med5, cv2.CV_32F, 1, 0, ksize=3) * 0.25
        gy = cv2.Sobel(z_med5, cv2.CV_32F, 0, 1, ksize=3) * 0.25
        grad_z = np.hypot(gx, gy)
        # 仅保留梯度局部极大值脊线，保证边缘宽度为 1px
        is_edge_peak = (
            (grad_z > 350.0) &
            (grad_z >= cv2.dilate(grad_z, k3) - 1e-3) &
            occ_inner & valid
        )
        step_mask = is_edge_peak.astype(np.uint8) * 255
        step_segs = _extract_lines_from_binary_mask(
            step_mask, u0, v0, px, hough_threshold=16, min_line_len_mm=1000.0, max_line_gap_mm=300.0
        )
        struct_lines.extend(
            merge_collinear_segments(step_segs, angle_tol_deg=3.0, perp_tol_mm=120.0, gap_tol_mm=300.0)
        )

    return outer_polys, struct_lines, img_box


def extract_facade_structural_polylines(
    pts_uvd: np.ndarray,
    pts_rgb: Optional[np.ndarray],
    pixel_size_mm: float = 20.0,
    recess_thresh_mm: float = 50.0,
    png_out_path: Optional[str] = None,
) -> Tuple[
    List[List[Tuple[float, float]]],
    List[Tuple[float, float, float, float]],
    List[Tuple[float, float, float, float]],
    Optional[Tuple[float, float, float, float, int, int]],
]:
    """
    工程级立面极简轮廓 + 墙面/屋面分界线 + 矩形门窗提取:
    1. 导出 1:1 透明背景高清正射 RGBA 底图 (.png)；
    2. 建筑外轮廓: 提取主建筑外边界并用 approxPolyDP(80mm) 简化为干净的外墙+屋面轮廓；
    3. 墙面/屋面结构线 (struct_lines): 提取屋面斜坡/内孔边界、附房接缝与墙体进退折线；
    4. 门窗矩形框: 结合【局部横向外墙深度基准凹进 (recess_thresh_mm)】+【激光穿透空洞】+【孤立Lab色彩对比窗框】，
       避开底部勒脚湿痕与顶部屋檐阴影，输出干净的 4 顶点正交矩形及矩形坐标列表。
    """
    rast = _rasterize_uvd(pts_uvd, pts_rgb, pixel_size_mm)
    if rast is None:
        return [], [], [], None
    u0, v0, pixel_size_mm, w, h, depth_grid, rgb_grid = rast

    valid = np.isfinite(depth_grid)
    k3 = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    k5 = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))

    rgb_png = None
    img_box = None
    if rgb_grid is not None:
        rgb_png = cv2.morphologyEx(rgb_grid, cv2.MORPH_CLOSE, k3, iterations=1)
    if png_out_path and (rgb_grid is not None or np.any(valid)):
        _save_rgba_ortho_png(rgb_grid, valid, png_out_path, depth_grid=depth_grid)
        img_box = (u0, v0, w * pixel_size_mm, h * pixel_size_mm, w, h)

    # 1. 提取干净的建筑外轮廓（只用 RETR_EXTERNAL 拿最外圈，避免内部杂线）
    occ = valid.astype(np.uint8) * 255
    occ_solid = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, k5, iterations=2)
    occ_solid = cv2.morphologyEx(occ_solid, cv2.MORPH_OPEN, k3, iterations=1)

    n_lbl, lbls, st, _ = cv2.connectedComponentsWithStats(occ_solid, connectivity=8)
    occ_body = np.zeros_like(occ_solid)
    min_body_px = max(50, int((1000.0 / pixel_size_mm) ** 2))
    for i in range(1, n_lbl):
        if st[i, cv2.CC_STAT_AREA] >= min_body_px:
            occ_body[lbls == i] = 255

    polylines = _extract_outer_polylines(occ_body, u0, v0, pixel_size_mm, min_body_px)

    # 2. 墙面进退转折线与屋面坡线（仅提取大阶梯深度突变单像素边缘 + 内部大型镂空边界）
    struct_lines: List[Tuple[float, float, float, float]] = []
    occ_inner = cv2.erode(occ_body, k5, iterations=2)
    big_d = float(np.nanmax(depth_grid)) + 5000.0 if np.any(valid) else 10000.0
    dg_fill = np.where(valid, depth_grid, big_d).astype(np.float32)
    med5 = cv2.medianBlur(dg_fill, 5)
    dg_clean = np.where(valid & (np.abs(dg_fill - med5) < 400.0), dg_fill, med5)

    # 2a. 提取大镂空边界（如附房棚顶与主屋面之间的三角形空隙轮廓）
    cnts_all, hier = cv2.findContours(occ_body, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hier is not None:
        eps_hole = max(2.0, 70.0 / pixel_size_mm)
        min_hole_px = max(30, int(250000.0 / (pixel_size_mm ** 2)))
        for ci, cnt in enumerate(cnts_all):
            # hier[0][ci][3] >= 0 表示内孔边界
            if hier[0][ci][3] >= 0 and cv2.contourArea(cnt) >= min_hole_px:
                approx_h = cv2.approxPolyDP(cnt, epsilon=eps_hole, closed=True).reshape(-1, 2)
                for k in range(len(approx_h)):
                    p1 = approx_h[k]
                    p2 = approx_h[(k + 1) % len(approx_h)]
                    x1 = u0 + (float(p1[0]) + 0.5) * pixel_size_mm
                    y1 = v0 + (float(p1[1]) + 0.5) * pixel_size_mm
                    x2 = u0 + (float(p2[0]) + 0.5) * pixel_size_mm
                    y2 = v0 + (float(p2[1]) + 0.5) * pixel_size_mm
                    if math.hypot(x2 - x1, y2 - y1) >= 400.0:
                        struct_lines.append((x1, y1, x2, y2))

    # 2b. 仅提取 > 450mm 的显著建筑形体退台/坡屋顶单像素阶梯边缘，避免墙面砖石微起伏产生密密麻麻杂线
    gx_d = cv2.Sobel(med5, cv2.CV_32F, 1, 0, ksize=3) * 0.25
    gy_d = cv2.Sobel(med5, cv2.CV_32F, 0, 1, ksize=3) * 0.25
    grad_d = np.hypot(gx_d, gy_d)
    is_d_peak = (grad_d > 450.0) & (grad_d >= cv2.dilate(grad_d, k3) - 1e-3) & (occ_inner > 0)
    step_d_mask = is_d_peak.astype(np.uint8) * 255
    raw_struct_segs = _extract_lines_from_binary_mask(
        step_d_mask, u0, v0, pixel_size_mm, hough_threshold=18, min_line_len_mm=850.0, max_line_gap_mm=240.0
    )
    struct_lines.extend(raw_struct_segs)
    struct_lines = filter_section_structural_lines(
        merge_collinear_segments(struct_lines, perp_tol_mm=80.0, gap_tol_mm=240.0),
        min_ortho_len_mm=700.0,
        min_slope_len_mm=700.0,
    )

    # 3. 门窗矩形框提取（局部横向墙面基准凹进 + 穿透空洞 + 局部Lab色彩对比，防勒脚与屋檐误合并）
    dg_nowire = cv2.morphologyEx(dg_clean, cv2.MORPH_CLOSE, k5)
    win_u = max(21, int(round(1800.0 / pixel_size_mm)) | 1)
    k_horiz = cv2.getStructuringElement(cv2.MORPH_RECT, (win_u, 3))
    wall_base = cv2.morphologyEx(dg_nowire, cv2.MORPH_OPEN, k_horiz)

    recess_mask = (valid & ((depth_grid - wall_base) > recess_thresh_mm) & (occ_inner > 0)).astype(np.uint8) * 255
    recess_mask = cv2.morphologyEx(recess_mask, cv2.MORPH_OPEN, k3, iterations=1)

    raw_holes = ((occ_inner > 0) & (~valid)).astype(np.uint8) * 255
    raw_holes = cv2.morphologyEx(raw_holes, cv2.MORPH_OPEN, k3, iterations=1)

    geom_candidates = cv2.bitwise_or(recess_mask, raw_holes)
    geom_candidates = cv2.morphologyEx(geom_candidates, cv2.MORPH_CLOSE, k3, iterations=1)
    geom_candidates = cv2.morphologyEx(geom_candidates, cv2.MORPH_OPEN, k3, iterations=1)

    rgb_filtered = np.zeros((h, w), dtype=np.uint8)
    if rgb_png is not None:
        lab = cv2.cvtColor(rgb_png, cv2.COLOR_RGB2Lab).astype(np.float32)
        lab_smooth = cv2.medianBlur(lab.astype(np.uint8), 5).astype(np.float32)
        win_bg = min(95, max(25, int(round(1600.0 / pixel_size_mm)) | 1))
        wall_bg = cv2.medianBlur(lab_smooth.astype(np.uint8), win_bg).astype(np.float32)
        delta_e = np.linalg.norm(lab_smooth - wall_bg, axis=2)

        # 剥离顶部 220mm 屋檐阴影带与底部 650mm 墙脚勒脚/杂物带对 Lab 检测的干扰
        occ_rows = np.where(np.any(occ_body > 0, axis=1))[0]
        v_bot_px = int(occ_rows[0]) if len(occ_rows) > 0 else 0
        bottom_guard_px = max(3, int(round(650.0 / pixel_size_mm)))
        eave_erode = cv2.erode(occ_inner, cv2.getStructuringElement(cv2.MORPH_RECT, (3, max(5, int(round(220.0 / pixel_size_mm))))))

        rgb_raw = ((delta_e > 22.0) & valid & (eave_erode > 0)).astype(np.uint8) * 255
        rgb_raw = cv2.morphologyEx(rgb_raw, cv2.MORPH_OPEN, k3, iterations=1)
        n_r, lbl_r, st_r, _ = cv2.connectedComponentsWithStats(rgb_raw, connectivity=8)
        for i in range(1, n_r):
            by_r = st_r[i, cv2.CC_STAT_TOP]
            rw = st_r[i, cv2.CC_STAT_WIDTH] * pixel_size_mm
            rh = st_r[i, cv2.CC_STAT_HEIGHT] * pixel_size_mm
            ra = st_r[i, cv2.CC_STAT_AREA] * (pixel_size_mm ** 2)
            # 贴近最底边勒脚区域的宽扁色块通常为墙脚污渍/地面杂物
            if by_r <= v_bot_px + bottom_guard_px and rw > rh * 1.4:
                continue
            if 300.0 <= rw <= 3500.0 and 360.0 <= rh <= 3500.0 and ra >= 150000.0:
                rgb_filtered[lbl_r == i] = 255

    px_area_mm2 = pixel_size_mm * pixel_size_mm
    min_win_area = 160000.0 / px_area_mm2    # 0.16 m^2 (兼容小方窗)
    max_win_area = 12000000.0 / px_area_mm2  # 12.0 m^2

    raw_boxes: List[Tuple[int, int, int, int, float]] = []
    for mask_src in (geom_candidates, rgb_filtered):
        cnts_open, _ = cv2.findContours(mask_src, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for cnt in cnts_open:
            area = cv2.contourArea(cnt)
            if area < min_win_area or area > max_win_area:
                continue
            bx, by, bw, bh = cv2.boundingRect(cnt)
            w_mm, h_mm = bw * pixel_size_mm, bh * pixel_size_mm
            if w_mm < 300.0 or h_mm < 360.0 or w_mm > 4500.0 or h_mm > 4200.0:
                continue
            hull_area = cv2.contourArea(cv2.convexHull(cnt))
            if hull_area / float(max(1, bw * bh)) < 0.52:
                continue
            raw_boxes.append((bx, by, bw, bh, float(bw * bh)))

    opening_boxes: List[Tuple[float, float, float, float]] = []
    for bx, by, bw, bh in _dedup_boxes_iou(raw_boxes):
        x1 = u0 + bx * pixel_size_mm
        x2 = u0 + (bx + bw) * pixel_size_mm
        y1 = v0 + by * pixel_size_mm
        y2 = v0 + (by + bh) * pixel_size_mm
        polylines.append([(x1, y1), (x2, y1), (x2, y2), (x1, y2)])
        opening_boxes.append((x1, y1, x2, y2))

    return polylines, struct_lines, opening_boxes, img_box


def _seg_angle_deg(seg: Tuple[float, float, float, float]) -> float:
    return math.degrees(math.atan2(seg[3] - seg[1], seg[2] - seg[0])) % 180.0


def _point_to_line_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    dx, dy = x2 - x1, y2 - y1
    norm = math.hypot(dx, dy)
    if norm < 1e-9:
        return math.hypot(px - x1, py - y1)
    return abs(dy * px - dx * py + x2 * y1 - y2 * x1) / norm


def export_section_ortho_png(
    pts_uvd: np.ndarray,
    pts_rgb: Optional[np.ndarray],
    pixel_size_mm: float = 15.0,
    png_out_path: Optional[str] = None,
) -> Optional[Tuple[float, float, float, float, int, int]]:
    """导出剖面/平面 1:1 透明背景正射 RGBA 底图（无 RGB 时自动灰度兜底）。"""
    if png_out_path is None:
        return None
    rast = _rasterize_uvd(pts_uvd, pts_rgb, pixel_size_mm)
    if rast is None:
        return None
    u0, v0, px, w, h, depth_grid, rgb_grid = rast
    _save_rgba_ortho_png(rgb_grid, np.isfinite(depth_grid), png_out_path, depth_grid=depth_grid)
    return (u0, v0, w * px, h * px, w, h)


def filter_section_structural_lines(
    segments: List[Tuple[float, float, float, float]],
    min_ortho_len_mm: float = 280.0,
    min_slope_len_mm: float = 700.0,
    ortho_tol_deg: float = 5.0,
) -> List[Tuple[float, float, float, float]]:
    """剖面线过滤：保留横平竖直的楼板/梁/墙线，以及长坡屋面/楼梯斜线，剔除房间内杂物短斜线。"""
    kept: List[Tuple[float, float, float, float]] = []
    for seg in segments:
        length = math.hypot(seg[2] - seg[0], seg[3] - seg[1])
        ang = _seg_angle_deg(seg)
        is_ortho = (ang <= ortho_tol_deg) or (ang >= 180.0 - ortho_tol_deg) or (abs(ang - 90.0) <= ortho_tol_deg)
        if is_ortho:
            if length >= min_ortho_len_mm:
                kept.append(seg)
        else:
            if length >= min_slope_len_mm:
                kept.append(seg)
    return kept


def merge_collinear_segments(
    segments: List[Tuple[float, float, float, float]],
    angle_tol_deg: float = 3.0,
    perp_tol_mm: float = 40.0,
    gap_tol_mm: float = 150.0,
    snap_ortho_deg: float = 2.0,
) -> List[Tuple[float, float, float, float]]:
    if not segments:
        return []

    segs = sorted(
        segments,
        key=lambda s: math.hypot(s[2] - s[0], s[3] - s[1]),
        reverse=True,
    )
    used = [False] * len(segs)
    merged: List[Tuple[float, float, float, float]] = []

    for i in range(len(segs)):
        if used[i]:
            continue
        used[i] = True
        group = [segs[i]]
        cur = segs[i]
        changed = True
        while changed:
            changed = False
            ang_c = _seg_angle_deg(cur)
            cx1, cy1, cx2, cy2 = cur
            dx, dy = cx2 - cx1, cy2 - cy1
            clen = math.hypot(dx, dy)
            if clen < 1e-6:
                break
            ux, uy = dx / clen, dy / clen

            for j in range(len(segs)):
                if used[j]:
                    continue
                cand = segs[j]
                ang_j = _seg_angle_deg(cand)
                diff = abs(ang_c - ang_j)
                diff = min(diff, 180.0 - diff)
                if diff > angle_tol_deg:
                    continue

                d1 = _point_to_line_dist(cand[0], cand[1], cx1, cy1, cx2, cy2)
                d2 = _point_to_line_dist(cand[2], cand[3], cx1, cy1, cx2, cy2)
                if max(d1, d2) > perp_tol_mm:
                    continue

                t_c1, t_c2 = 0.0, clen
                t_j1 = (cand[0] - cx1) * ux + (cand[1] - cy1) * uy
                t_j2 = (cand[2] - cx1) * ux + (cand[3] - cy1) * uy
                j_min, j_max = min(t_j1, t_j2), max(t_j1, t_j2)

                if j_max < t_c1 - gap_tol_mm or j_min > t_c2 + gap_tol_mm:
                    continue

                used[j] = True
                group.append(cand)
                changed = True

            # 按组内所有线段长度加权重新拟合主方向和质心，避免首条线段微偏引起整条直线偏移
            if changed:
                w_sum = 0.0
                mx_sum, my_sum = 0.0, 0.0
                sin2_sum, cos2_sum = 0.0, 0.0
                for gx1, gy1, gx2, gy2 in group:
                    gl = math.hypot(gx2 - gx1, gy2 - gy1)
                    if gl < 1e-6:
                        continue
                    w_sum += gl
                    mx_sum += gl * 0.5 * (gx1 + gx2)
                    my_sum += gl * 0.5 * (gy1 + gy2)
                    rad2 = 2.0 * math.atan2(gy2 - gy1, gx2 - gx1)
                    sin2_sum += gl * math.sin(rad2)
                    cos2_sum += gl * math.cos(rad2)
                if w_sum > 1e-6:
                    mx_g, my_g = mx_sum / w_sum, my_sum / w_sum
                    theta = 0.5 * math.atan2(sin2_sum, cos2_sum)
                    fux, fuy = math.cos(theta), math.sin(theta)
                    ts = []
                    for gx1, gy1, gx2, gy2 in group:
                        ts.append((gx1 - mx_g) * fux + (gy1 - my_g) * fuy)
                        ts.append((gx2 - mx_g) * fux + (gy2 - my_g) * fuy)
                    t_min, t_max = min(ts), max(ts)
                    cur = (mx_g + t_min * fux, my_g + t_min * fuy, mx_g + t_max * fux, my_g + t_max * fuy)

        if snap_ortho_deg > 0:
            ang = _seg_angle_deg(cur)
            mx = (cur[0] + cur[2]) * 0.5
            my = (cur[1] + cur[3]) * 0.5
            half_len = math.hypot(cur[2] - cur[0], cur[3] - cur[1]) * 0.5
            if ang <= snap_ortho_deg or ang >= 180.0 - snap_ortho_deg:
                cur = (mx - half_len, my, mx + half_len, my)
            elif abs(ang - 90.0) <= snap_ortho_deg:
                cur = (mx, my - half_len, mx, my + half_len)

        merged.append(cur)

    return merged


def _cluster_1d(vals: List[float], tol: float = 120.0) -> List[float]:
    """将相近的 1D 墙体坐标聚类为代表位置，避免双皮墙线产生重复剖切竖线。"""
    if not vals:
        return []
    vals_s = sorted(vals)
    clusters: List[List[float]] = [[vals_s[0]]]
    for v in vals_s[1:]:
        if v - clusters[-1][-1] <= tol:
            clusters[-1].append(v)
        else:
            clusters.append([v])
    return [sum(c) / len(c) for c in clusters]


def optimize_section_with_plan_and_elev(
    axis: str,
    cut_coord: float,
    pts_local: np.ndarray,
    floor_rels: List[float],
    h_roof: float,
    plan_walls_by_floor: dict,
    elev_openings: List[Tuple[float, float, float, float]],
    elev_outer_polys: List[List[Tuple[float, float]]],
) -> Tuple[List[Tuple[float, float, float, float]], List[Tuple[float, float, float, float]]]:
    """
    结合平面图墙体交点、立面外轮廓/门窗与屋面 3D 包络联合优化剖面图:
    1. 平面交墙补全: 将穿过剖切面且存在点云支撑的各层平面墙体转化为规整竖向剖切墙线；
    2. 屋面轮廓补全: 沿剖切带提取顶部屋面（含附房棚顶与下层坡屋顶）连续折线，并受立面总包络约束；
    3. 楼板线规整: 按剖切带楼层点云支撑范围生成连续水平楼板辅助线；
    4. 立面门窗参考投影: 投影落入建筑跨度内的立面门窗高度框到剖面，辅助对齐窗台/过梁高度。
    返回: (struct_segments, projected_opening_boxes)
    """
    struct_segs: List[Tuple[float, float, float, float]] = []
    num_floors = len(floor_rels)

    # 剖切带坐标映射: SEC_Y (u = X, 切 Y), SEC_X (u = -Y, 切 X)
    if axis == "y":
        dist_to_cut = np.abs(pts_local[:, 1] - cut_coord)
        u_all = pts_local[:, 0]
    else:
        dist_to_cut = np.abs(pts_local[:, 0] - cut_coord)
        u_all = -pts_local[:, 1]
    z_all = pts_local[:, 2]

    band_tight = dist_to_cut <= 250.0
    band_roof = dist_to_cut <= 450.0

    # 1. 平面墙体与剖切线求交 -> 校核点云支撑后生成精准竖向剖切墙线
    for idx, f_h in enumerate(floor_rels):
        top_z = floor_rels[idx + 1] if (idx + 1 < num_floors) else h_roof
        raw_hits: List[float] = []
        for x1, y1, x2, y2 in plan_walls_by_floor.get(idx, []):
            if axis == "y":
                c1, c2, u1, u2 = y1, y2, x1, x2
            else:
                c1, c2, u1, u2 = x1, x2, -y1, -y2
            dc = c2 - c1
            # 跳过与剖切面几乎平行的纵墙，避免误把墙面沿线当成横穿柱墙
            if abs(dc) < 60.0 and min(c1, c2) <= cut_coord + 160.0 and max(c1, c2) >= cut_coord - 160.0:
                continue
            if min(c1, c2) - 120.0 <= cut_coord <= max(c1, c2) + 120.0 and abs(dc) >= 60.0:
                t = max(0.0, min(1.0, (cut_coord - c1) / dc))
                raw_hits.append(u1 + t * (u2 - u1))

        for u_hit in _cluster_1d(raw_hits, tol=110.0):
            # 在该层墙体中段校核剖切带点云是否真有实体墙（排除门洞/过道空位）
            m_check = band_tight & (np.abs(u_all - u_hit) <= 140.0) & (z_all >= f_h + 400.0) & (z_all <= top_z - 350.0)
            if int(np.sum(m_check)) >= 12:
                struct_segs.append((u_hit, f_h, u_hit, top_z))

    # 2. 屋面剖切包络线（解决单薄剖切面屋顶稀疏漏线问题）
    z_roof_min = max(floor_rels[-1] + 2200.0, h_roof - 600.0)
    m_roof_band = band_roof & (z_all >= z_roof_min)
    u_sec_min, u_sec_max = None, None
    if np.any(band_tight):
        u_sec_min = float(np.percentile(u_all[band_tight], 0.5))
        u_sec_max = float(np.percentile(u_all[band_tight], 99.5))

    if np.sum(m_roof_band) >= 30:
        ur = u_all[m_roof_band]
        zr = z_all[m_roof_band]
        u0_r, u1_r = float(np.min(ur)), float(np.max(ur))
        bin_u = 80.0
        n_bins = max(3, int(math.ceil((u1_r - u0_r) / bin_u)) + 1)
        top_pts: List[Tuple[float, float]] = []
        low_pts: List[Tuple[float, float]] = []
        b_idx = np.clip(np.floor((ur - u0_r) / bin_u).astype(np.int32), 0, n_bins - 1)
        for bi in range(n_bins):
            mb = b_idx == bi
            if not np.any(mb):
                continue
            uc = u0_r + (bi + 0.5) * bin_u
            z_bin = zr[mb]
            z_top = float(np.percentile(z_bin, 95))
            top_pts.append((uc, z_top))
            # 若下方存在明显双层屋顶（如棚顶下的原坡屋面），记录下层屋面点
            z_sub = z_bin[(z_bin < z_top - 300.0) & (z_bin >= z_roof_min)]
            if len(z_sub) >= 3:
                low_pts.append((uc, float(np.median(z_sub))))

        for curve_pts in (top_pts, low_pts):
            if len(curve_pts) < 3:
                continue
            # 按间隙拆分成连续段并用 approxPolyDP 简化坡线
            runs: List[List[Tuple[float, float]]] = [[curve_pts[0]]]
            for pt in curve_pts[1:]:
                if pt[0] - runs[-1][-1][0] <= 450.0:
                    runs[-1].append(pt)
                else:
                    runs.append([pt])
            for run in runs:
                if len(run) < 3 or (run[-1][0] - run[0][0]) < 500.0:
                    continue
                arr = np.array(run, dtype=np.float32).reshape(-1, 1, 2)
                approx = cv2.approxPolyDP(arr, epsilon=55.0, closed=False).reshape(-1, 2)
                for k in range(len(approx) - 1):
                    struct_segs.append((
                        float(approx[k][0]), float(approx[k][1]),
                        float(approx[k + 1][0]), float(approx[k + 1][1]),
                    ))

    # 若剖切带屋面稀疏，补充对应立面顶部轮廓线段作为宏观参考
    if not any(s[1] >= z_roof_min or s[3] >= z_roof_min for s in struct_segs) and elev_outer_polys:
        for poly in elev_outer_polys:
            for k in range(len(poly)):
                x1, y1 = poly[k]
                x2, y2 = poly[(k + 1) % len(poly)]
                if max(y1, y2) >= z_roof_min:
                    struct_segs.append((x1, y1, x2, y2))

    # 3. 楼层板水平结构线规整
    if u_sec_min is not None and u_sec_max is not None:
        bin_u = 100.0
        n_b = max(3, int(math.ceil((u_sec_max - u_sec_min) / bin_u)) + 1)
        for f_h in floor_rels:
            m_slab = band_tight & (np.abs(z_all - f_h) <= 160.0) & (u_all >= u_sec_min) & (u_all <= u_sec_max)
            if int(np.sum(m_slab)) < 20:
                continue
            occ_b = np.zeros(n_b, dtype=bool)
            bi = np.clip(np.floor((u_all[m_slab] - u_sec_min) / bin_u).astype(np.int32), 0, n_b - 1)
            occ_b[bi] = True
            # 桥接 <= 600mm 局部遮挡间隙
            gap_run = 0
            last_true = -1
            for k in range(n_b):
                if occ_b[k]:
                    if last_true >= 0 and 0 < gap_run <= 6:
                        occ_b[last_true + 1:k] = True
                    last_true = k
                    gap_run = 0
                elif last_true >= 0:
                    gap_run += 1
            start_k = None
            for k in range(n_b + 1):
                active = (k < n_b) and occ_b[k]
                if active and start_k is None:
                    start_k = k
                elif not active and start_k is not None:
                    x_s = u_sec_min + start_k * bin_u
                    x_e = u_sec_min + k * bin_u
                    if x_e - x_s >= 800.0:
                        struct_segs.append((x_s, f_h, x_e, f_h))
                    start_k = None

    # 4. 基于剖切面自身后方视野（0 ~ +3.5m）提取真实可见门窗洞口，并限定在建筑楼层与跨度内
    proj_boxes: List[Tuple[float, float, float, float]] = []
    m_bg = (dist_to_cut <= 3500.0) & (
        (pts_local[:, 1] >= cut_coord - 100.0) if axis == "y" else (pts_local[:, 0] >= cut_coord - 100.0)
    )
    if np.sum(m_bg) >= 100:
        d_bg = (pts_local[m_bg, 1] - (cut_coord - 100.0)) if axis == "y" else (pts_local[m_bg, 0] - (cut_coord - 100.0))
        uvd_sec = np.column_stack([u_all[m_bg], z_all[m_bg], d_bg])
        sec_polys, _, sec_openings, _ = extract_facade_structural_polylines(
            uvd_sec, None, pixel_size_mm=20.0, recess_thresh_mm=70.0, png_out_path=None
        )
        max_open_z = h_roof + 200.0
        for bx1, by1, bx2, by2 in sec_openings:
            bw, bh = bx2 - bx1, by2 - by1
            # 排除超出屋面标高或超过 3.2m 的剖切空房间大框，保留真实室内外门窗
            if by2 <= max_open_z and by1 >= -100.0 and bw <= 3200.0 and bh <= 3000.0:
                if u_sec_min is None or (bx1 >= u_sec_min - 200.0 and bx2 <= u_sec_max + 200.0):
                    proj_boxes.append((bx1, by1, bx2, by2))

    return merge_collinear_segments(struct_segs, perp_tol_mm=40.0, gap_tol_mm=150.0), proj_boxes


def run_pipeline(
    input_pc: str,
    output_dir: Optional[str] = None,
    force_unit: str = DEFAULT_UNIT,
    pixel_size_mm: float = DEFAULT_PIXEL_MM,
    save_xyz_slices: bool = DEFAULT_SAVE_XYZ,
    embed_png: bool = DEFAULT_EMBED_ELEV_PNG,
    png_pixel: Optional[float] = None,
    png_dir_name: str = DEFAULT_PNG_DIR_NAME,
    png_abs_path: bool = DEFAULT_PNG_ABS_PATH,
) -> Tuple[str, str]:
    input_abs = os.path.abspath(input_pc)
    if not output_dir:
        output_dir = os.path.join(os.path.dirname(input_abs), DEFAULT_OUTPUT_FOLDER_NAME)
    os.makedirs(output_dir, exist_ok=True)

    png_dir = os.path.join(output_dir, png_dir_name)
    if embed_png:
        os.makedirs(png_dir, exist_ok=True)
    png_px_plan = float(png_pixel) if png_pixel else DEFAULT_PNG_PIXEL_PLAN
    png_px_elev = float(png_pixel) if png_pixel else DEFAULT_PNG_PIXEL_ELEV
    png_px_sec = float(png_pixel) if png_pixel else DEFAULT_PNG_PIXEL_SEC
    png_records: List[dict] = []

    def png_path_for(name: str) -> str:
        return os.path.join(png_dir, name)

    print(f"[信息] 输入点云: {input_abs}")
    print(f"[信息] 输出目录: {output_dir}")

    pts_raw, rgb_raw = load_point_cloud(input_abs)
    scale = detect_unit_scale(pts_raw, force_unit)
    pts = pts_raw * scale

    q_low = np.percentile(pts, 0.2, axis=0)
    q_high = np.percentile(pts, 99.8, axis=0)
    in_main = (
        (pts[:, 0] >= q_low[0] - 2000.0) & (pts[:, 0] <= q_high[0] + 2000.0) &
        (pts[:, 1] >= q_low[1] - 2000.0) & (pts[:, 1] <= q_high[1] + 2000.0) &
        (pts[:, 2] >= q_low[2] - 2000.0) & (pts[:, 2] <= q_high[2] + 2000.0)
    )
    pts = pts[in_main]
    rgb = rgb_raw[in_main] if rgb_raw is not None else None

    x_mid = float(np.median(pts[:, 0]))
    y_mid = float(np.median(pts[:, 1]))
    floor_zs, z_roof = detect_building_floors(pts[:, 2], DEFAULT_NUM_FLOORS)
    z_1f = floor_zs[0]

    pts_local = pts.copy()
    pts_local[:, 0] -= x_mid
    pts_local[:, 1] -= y_mid
    pts_local[:, 2] -= z_1f

    floor_rels = [fz - z_1f for fz in floor_zs]
    h_roof = z_roof - z_1f
    num_floors = len(floor_rels)

    if DEFAULT_AUTO_ALIGN:
        m_wall = (pts_local[:, 2] >= 900.0) & (pts_local[:, 2] <= 1300.0)
        if np.sum(m_wall) < 200:
            # 1F 墙体稀疏时联合各楼层 +900~+1300mm 切片共同求主轴
            m_wall = np.zeros(len(pts_local), dtype=bool)
            for f_h in floor_rels:
                m_wall |= (pts_local[:, 2] >= f_h + 900.0) & (pts_local[:, 2] <= f_h + 1300.0)
        dom_deg = estimate_dominant_angle_deg(pts_local[m_wall][:, :2])
        if abs(dom_deg) >= 0.15:
            rad = math.radians(-dom_deg)
            c_a, s_a = math.cos(rad), math.sin(rad)
            rx = pts_local[:, 0] * c_a - pts_local[:, 1] * s_a
            ry = pts_local[:, 0] * s_a + pts_local[:, 1] * c_a
            pts_local[:, 0] = rx
            pts_local[:, 1] = ry
            print(f"[信息] 已自动摆正建筑主轴: 旋转 {-dom_deg:+.2f}°")

    lx_min, ly_min, lz_min = np.min(pts_local, axis=0)
    lx_max, ly_max, lz_max = np.max(pts_local, axis=0)
    bldg_w = float(lx_max - lx_min)
    bldg_d = float(ly_max - ly_min)
    bldg_h = float(lz_max - lz_min)

    print(f"[信息] 主体点数: {len(pts_local):,}, 单位缩放: x{scale:g} (已统一为 mm)")
    print(f"[信息] 建筑尺寸: 宽 {bldg_w:.0f} x 深 {bldg_d:.0f} x 高 {bldg_h:.0f} mm")
    lvl_str = ", ".join([f"{i+1}F=+{h:.0f}mm" for i, h in enumerate(floor_rels)])
    print(f"[信息] 自动识别建筑层数: {num_floors} 层 | 标高(相对1F): {lvl_str}, 屋面=+{h_roof:.0f}mm")

    jobs: List[ViewJob] = []

    def add_z_slice(group: str, title: str, layer: str, color: int, z_rel: float, thick: float, col: int):
        half_t = thick * 0.5
        m = (pts_local[:, 2] >= z_rel - half_t) & (pts_local[:, 2] <= z_rel + half_t)
        if save_xyz_slices and np.any(m):
            np.savetxt(os.path.join(output_dir, f"{layer}.xyz"), pts_local[m], fmt="%.2f")
        jobs.append(ViewJob(group, title, layer, color, pts_local[m][:, :2], None, 0, col, "slice", pixel_size_mm))

    # Row 0: 按自动识别的层数动态生成 1F ~ NF 平面图 + 屋面平面图
    floor_colors = [3, 4, 3, 4, 3, 4]
    for idx, f_h in enumerate(floor_rels):
        f_num = idx + 1
        col_c = floor_colors[idx % len(floor_colors)]
        add_z_slice(f"PLAN_{f_num}F", f"{f_num}F PLAN {f_num}层平面图", f"PLAN_{f_num}F_Z+1000_WALL", col_c, f_h + 1000.0, 160.0, idx)
        add_z_slice(f"PLAN_{f_num}F", f"{f_num}F PLAN {f_num}层平面图", f"PLAN_{f_num}F_Z+2100_HEAD", 2, f_h + 2100.0, 120.0, idx)
        if idx + 1 < num_floors:
            beam_z = max(f_h + 2300.0, floor_rels[idx + 1] - 550.0)
            add_z_slice(f"PLAN_{f_num}F", f"{f_num}F PLAN {f_num}层平面图", f"PLAN_{f_num}F_BEAM", 1, beam_z, 120.0, idx)
        elif h_roof - f_h >= 2400.0:
            beam_z = max(f_h + 2300.0, h_roof - 450.0)
            add_z_slice(f"PLAN_{f_num}F", f"{f_num}F PLAN {f_num}层平面图", f"PLAN_{f_num}F_BEAM", 1, beam_z, 120.0, idx)

    # 屋面平面放在最后一列（提取全屋顶露天表面点云：涵盖二层主屋顶/彩钢棚 + 一层外伸附房坡屋顶）
    p_roof, r_roof = _extract_roof_surface_points(pts_local, rgb, z_floor_min=floor_rels[0] + 2400.0)
    jobs.append(ViewJob(
        "PLAN_ROOF", "ROOF PLAN 屋面平面图", "PLAN_ROOF_OUTLINE", 6,
        np.column_stack([p_roof[:, 0], p_roof[:, 1], -p_roof[:, 2]]), r_roof,
        0, num_floors, "roof_poly", DEFAULT_ELEV_PIXEL_MM
    ))

    # Row 1: 立面图区（外墙/屋面轮廓 + 分层深度结构线 + 门窗洞口多段线 + 1:1透明正射底图）
    jobs.append(ViewJob(
        "ELEV_SOUTH", "SOUTH ELEV 南立面图", "ELEV_SOUTH", 5,
        np.column_stack([pts_local[:, 0], pts_local[:, 2], pts_local[:, 1] - ly_min]), rgb,
        1, 0, "facade_poly", DEFAULT_ELEV_PIXEL_MM
    ))
    jobs.append(ViewJob(
        "ELEV_NORTH", "NORTH ELEV 北立面图", "ELEV_NORTH", 5,
        np.column_stack([-pts_local[:, 0], pts_local[:, 2], ly_max - pts_local[:, 1]]), rgb,
        1, 1, "facade_poly", DEFAULT_ELEV_PIXEL_MM
    ))
    jobs.append(ViewJob(
        "ELEV_EAST", "EAST ELEV 东立面图", "ELEV_EAST", 5,
        np.column_stack([pts_local[:, 1], pts_local[:, 2], lx_max - pts_local[:, 0]]), rgb,
        1, 2, "facade_poly", DEFAULT_ELEV_PIXEL_MM
    ))
    jobs.append(ViewJob(
        "ELEV_WEST", "WEST ELEV 西立面图", "ELEV_WEST", 5,
        np.column_stack([-pts_local[:, 1], pts_local[:, 2], pts_local[:, 0] - lx_min]), rgb,
        1, 3, "facade_poly", DEFAULT_ELEV_PIXEL_MM
    ))

    # Row 2: 剖面图区（保证右手系投影方向一致、绝不镜像，并将结合平面+立面数据联合优化）
    half_sec = DEFAULT_SEC_THICK_MM * 0.5
    m_sec_y = (pts_local[:, 1] >= -half_sec) & (pts_local[:, 1] <= half_sec)
    jobs.append(ViewJob(
        "SEC_Y", "SEC 1-1 (Y=0 朝北看) 剖面图", "SEC_Y0000", 1,
        pts_local[m_sec_y][:, [0, 2]], None, 2, 0, "slice", 15.0, min_pts=2, hough_thresh=18, min_len_mm=220.0
    ))

    m_sec_x = (pts_local[:, 0] >= -half_sec) & (pts_local[:, 0] <= half_sec)
    jobs.append(ViewJob(
        "SEC_X", "SEC 2-2 (X=0 朝东看) 剖面图", "SEC_X0000", 1,
        np.column_stack([-pts_local[m_sec_x, 1], pts_local[m_sec_x, 2]]), None, 2, 1, "slice", 15.0, min_pts=2, hough_thresh=18, min_len_mm=220.0
    ))

    # 精确计算行列排版步距，保证平面/立面/剖面及其标题绝不重叠
    step_x = max(bldg_w, bldg_d) + 5000.0
    row_oy = {
        0: 0.0,
        1: float(ly_min) - float(lz_max) - 5500.0,
        2: float(ly_min) - 2.0 * float(lz_max) + float(lz_min) - 11000.0,
    }

    doc = ezdxf.new("R2010")
    doc.units = ezdxf.units.MM
    doc.header["$INSUNITS"] = 4
    doc.header["$SORTENTS"] = 127
    msp = doc.modelspace()

    if "ANNO_CN" not in doc.styles:
        doc.styles.add("ANNO_CN", font="simhei.ttf")

    doc.layers.add("ANNO_TITLE", color=7)
    doc.layers.add("REF_LEVEL", color=8)
    doc.layers.add("PLAN_ROOF_STRUCT", color=2)
    # 底图图层按视图动态创建：IMG_PLAN_1F / IMG_PLAN_ROOF / IMG_ELEV_SOUTH / IMG_SEC_Y0000 …

    drawn_headers = set()
    manifest_rows = []
    level_items = [(f"{i+1}F", f_h) for i, f_h in enumerate(floor_rels)] + [("ROOF", h_roof)]

    # 先缓存待写入的图片与矢量图元，保证最终 DXF 中所有 PNG 底图均位于矢量线条下方
    pending_images: List[Tuple[str, Tuple[float, float], Tuple[float, float], Tuple[int, int], str]] = []
    pending_lines: List[Tuple[Tuple[float, float], Tuple[float, float], str]] = []
    pending_polys: List[Tuple[List[Tuple[float, float]], str]] = []
    pending_texts: List[Tuple[str, Tuple[float, float], float, str]] = []

    plan_walls_by_floor = {}
    elev_openings_by_group = {}
    elev_outer_by_group = {}

    def ensure_layer(name: str, color: int):
        if name not in doc.layers:
            doc.layers.add(name, color=color)

    for job in jobs:
        ensure_layer(job.layer_name, job.aci_color)

        ox = job.col_idx * step_x
        oy = row_oy[job.row_idx]

        header_key = (job.row_idx, job.col_idx)
        if header_key not in drawn_headers:
            drawn_headers.add(header_key)
            is_vert_view = (job.row_idx in (1, 2))
            title_y = oy + (float(lz_min) - 1600.0 if is_vert_view else float(ly_min) - 1600.0)
            pending_texts.append((job.view_title, (ox - max(bldg_w, bldg_d) * 0.35, title_y), 450.0, "ANNO_TITLE"))

            if is_vert_view:
                half_span = max(bldg_w, bldg_d) * 0.55
                for lvl_name, lvl_z in level_items:
                    pending_lines.append(((ox - half_span, oy + lvl_z), (ox + half_span, oy + lvl_z), "REF_LEVEL"))
                    lbl_txt = f"{lvl_name} ±0.000" if abs(lvl_z) < 1.0 else f"{lvl_name} +{lvl_z/1000.0:.3f}"
                    pending_texts.append((lbl_txt, (ox - half_span, oy + lvl_z + 60.0), 220.0, "REF_LEVEL"))
            else:
                pending_lines.append(((ox - 500, oy), (ox + 500, oy), "REF_LEVEL"))
                pending_lines.append(((ox, oy - 500), (ox, oy + 500), "REF_LEVEL"))

        pt_count = int(len(job.pts_data))
        if job.mode == "roof_poly":
            png_path = png_path_for("PLAN_ROOF_ortho.png") if embed_png else None
            polylines, struct_lines, img_box = extract_roof_plan_polylines(
                job.pts_data, job.pts_rgb, pixel_size_mm=png_px_plan, png_out_path=png_path
            )
            if img_box is not None and png_path is not None:
                u0, v0, w_mm, h_mm, w_px, h_px = img_box
                img_layer = "IMG_PLAN_ROOF"
                ensure_layer(img_layer, 7)
                pending_images.append((png_path, (ox + u0, oy + v0), (w_mm, h_mm), (w_px, h_px), img_layer))
                png_records.append({
                    "view": job.view_title, "png": os.path.basename(png_path), "layer": img_layer,
                    "pixel_mm": f"{png_px_plan:g}", "insert_x": f"{ox + u0:.1f}",
                    "insert_y": f"{oy + v0:.1f}", "width_mm": f"{w_mm:.1f}", "height_mm": f"{h_mm:.1f}",
                    "size_px": f"{w_px}x{h_px}",
                })
            for poly in polylines:
                pending_polys.append(([(ox + x, oy + y) for x, y in poly], job.layer_name))
            for x1, y1, x2, y2 in struct_lines:
                pending_lines.append(((ox + x1, oy + y1), (ox + x2, oy + y2), "PLAN_ROOF_STRUCT"))
            out_count = len(polylines) + len(struct_lines)
            print(f"  - {job.layer_name:22s} | 点数: {pt_count:8,d} | 屋面外框: {len(polylines):2d} + 屋脊/分界线: {len(struct_lines):3d}")
            raw_n, merged_n = out_count, out_count

        elif job.mode == "facade_poly":
            png_path = png_path_for(f"{job.layer_name}_ortho.png") if embed_png else None
            polylines, struct_lines, opening_boxes, img_box = extract_facade_structural_polylines(
                job.pts_data,
                job.pts_rgb,
                pixel_size_mm=png_px_elev,
                recess_thresh_mm=DEFAULT_OPENING_RECESS_MM,
                png_out_path=png_path,
            )
            if img_box is not None and png_path is not None:
                u0, v0, w_mm, h_mm, w_px, h_px = img_box
                img_layer = f"IMG_{job.view_group}"
                ensure_layer(img_layer, 7)
                pending_images.append((png_path, (ox + u0, oy + v0), (w_mm, h_mm), (w_px, h_px), img_layer))
                png_records.append({
                    "view": job.view_title, "png": os.path.basename(png_path), "layer": img_layer,
                    "pixel_mm": f"{png_px_elev:g}", "insert_x": f"{ox + u0:.1f}",
                    "insert_y": f"{oy + v0:.1f}", "width_mm": f"{w_mm:.1f}", "height_mm": f"{h_mm:.1f}",
                    "size_px": f"{w_px}x{h_px}",
                })
            for poly in polylines:
                pending_polys.append(([(ox + x, oy + y) for x, y in poly], job.layer_name))
            struct_layer = f"{job.layer_name}_STRUCT"
            ensure_layer(struct_layer, 2)
            for x1, y1, x2, y2 in struct_lines:
                pending_lines.append(((ox + x1, oy + y1), (ox + x2, oy + y2), struct_layer))

            elev_openings_by_group[job.view_group] = opening_boxes
            elev_outer_by_group[job.view_group] = [p for p in polylines if len(p) != 4]
            out_count = len(polylines) + len(struct_lines)
            print(f"  - {job.layer_name:22s} | 点数: {pt_count:8,d} | 外框+门窗: {len(polylines):3d} + 墙面/坡线: {len(struct_lines):3d}")
            raw_n, merged_n = out_count, out_count

        else:
            # 平面与剖面均启用轮廓化提取，消除厚砖墙内部交叉斜线糊块
            min_len = 220.0 if ("_WALL" in job.layer_name) else job.min_len_mm
            raw_segs = extract_lines_from_2d_points(
                job.pts_data,
                pixel_size_mm=job.pixel_mm,
                min_pts_per_pixel=job.min_pts,
                hough_threshold=job.hough_thresh,
                min_line_len_mm=min_len,
                outline_solid_blobs=True,
            )
            merged_segs = merge_collinear_segments(raw_segs)
            if job.row_idx == 0 and "_WALL" in job.layer_name:
                plan_walls_by_floor[job.col_idx] = merged_segs

            extra_struct_n = 0
            extra_open_n = 0
            if job.row_idx == 2:
                merged_segs = filter_section_structural_lines(merged_segs)
                # 结合平面切墙交点 + 立面/屋面3D轮廓联合优化剖面
                axis = "y" if job.view_group == "SEC_Y" else "x"
                ref_elev_key = "ELEV_SOUTH" if axis == "y" else "ELEV_WEST"
                sec_struct_segs, sec_open_boxes = optimize_section_with_plan_and_elev(
                    axis=axis,
                    cut_coord=0.0,
                    pts_local=pts_local,
                    floor_rels=floor_rels,
                    h_roof=h_roof,
                    plan_walls_by_floor=plan_walls_by_floor,
                    elev_openings=elev_openings_by_group.get(ref_elev_key, []),
                    elev_outer_polys=elev_outer_by_group.get(ref_elev_key, []),
                )
                sec_struct_layer = f"{job.layer_name}_STRUCT"
                sec_open_layer = f"{job.layer_name}_OPENING"
                ensure_layer(sec_struct_layer, 3)
                ensure_layer(sec_open_layer, 4)
                for x1, y1, x2, y2 in sec_struct_segs:
                    pending_lines.append(((ox + x1, oy + y1), (ox + x2, oy + y2), sec_struct_layer))
                for bx1, by1, bx2, by2 in sec_open_boxes:
                    pending_polys.append((
                        [(ox + bx1, oy + by1), (ox + bx2, oy + by1), (ox + bx2, oy + by2), (ox + bx1, oy + by2)],
                        sec_open_layer,
                    ))
                extra_struct_n = len(sec_struct_segs)
                extra_open_n = len(sec_open_boxes)

                if embed_png:
                    # 剖切面往后看 3.5m 生成 1:1 剖面正射透明底图（涵盖屋面大坡面与后方门窗）
                    if job.view_group == "SEC_Y":
                        m_bg = (pts_local[:, 1] >= -100.0) & (pts_local[:, 1] <= 3500.0)
                        uvd_bg = np.column_stack([pts_local[m_bg, 0], pts_local[m_bg, 2], pts_local[m_bg, 1] + 100.0])
                    else:
                        m_bg = (pts_local[:, 0] >= -100.0) & (pts_local[:, 0] <= 3500.0)
                        uvd_bg = np.column_stack([-pts_local[m_bg, 1], pts_local[m_bg, 2], pts_local[m_bg, 0] + 100.0])
                    sec_png = png_path_for(f"{job.layer_name}_ortho.png")
                    sec_box = export_section_ortho_png(
                        uvd_bg, (rgb[m_bg] if rgb is not None else None),
                        pixel_size_mm=png_px_sec, png_out_path=sec_png,
                    )
                    if sec_box is not None:
                        u0, v0, w_mm, h_mm, w_px, h_px = sec_box
                        img_layer = f"IMG_{job.view_group}"
                        ensure_layer(img_layer, 7)
                        pending_images.append((sec_png, (ox + u0, oy + v0), (w_mm, h_mm), (w_px, h_px), img_layer))
                        png_records.append({
                            "view": job.view_title, "png": os.path.basename(sec_png), "layer": img_layer,
                            "pixel_mm": f"{png_px_sec:g}", "insert_x": f"{ox + u0:.1f}",
                            "insert_y": f"{oy + v0:.1f}", "width_mm": f"{w_mm:.1f}", "height_mm": f"{h_mm:.1f}",
                            "size_px": f"{w_px}x{h_px}",
                        })

            for x1, y1, x2, y2 in merged_segs:
                pending_lines.append(((ox + x1, oy + y1), (ox + x2, oy + y2), job.layer_name))
            raw_n, merged_n = len(raw_segs), len(merged_segs) + extra_struct_n
            if job.row_idx == 2:
                print(
                    f"  - {job.layer_name:22s} | 点数: {pt_count:8,d} | "
                    f"切片线: {len(merged_segs):3d} + 平立面融合结构线: {extra_struct_n:3d} + 门窗投影: {extra_open_n:2d}"
                )
            else:
                print(f"  - {job.layer_name:22s} | 点数: {pt_count:8,d} | 原始线段: {raw_n:4d} -> 合并后: {merged_n:4d}")

        manifest_rows.append({
            "view_group": job.view_group,
            "view_title": job.view_title,
            "dxf_layer": job.layer_name,
            "point_count": pt_count,
            "line_count_raw": raw_n,
            "line_count_merged": merged_n,
            "offset_x_mm": f"{ox:.1f}",
            "offset_y_mm": f"{oy:.1f}",
        })

    # 为 1F ~ NF 各楼层平面导出 1:1 俯视正射底图，每个楼层独立图层 IMG_PLAN_nF
    if embed_png:
        for idx, f_h in enumerate(floor_rels):
            f_num = idx + 1
            top_z = (floor_rels[idx + 1] - 300.0) if (idx + 1 < num_floors) else min(h_roof - 200.0, f_h + 2600.0)
            m_fp = (pts_local[:, 2] >= f_h - 100.0) & (pts_local[:, 2] <= top_z)
            if np.sum(m_fp) < 50:
                continue
            uvd_fp = np.column_stack([pts_local[m_fp, 0], pts_local[m_fp, 1], -pts_local[m_fp, 2]])
            fp_png = png_path_for(f"PLAN_{f_num}F_ortho.png")
            fp_box = export_section_ortho_png(
                uvd_fp, (rgb[m_fp] if rgb is not None else None),
                pixel_size_mm=png_px_plan, png_out_path=fp_png,
            )
            if fp_box is not None:
                u0, v0, w_mm, h_mm, w_px, h_px = fp_box
                ox_fp = idx * step_x
                oy_fp = row_oy[0]
                img_layer = f"IMG_PLAN_{f_num}F"
                ensure_layer(img_layer, 7)
                pending_images.append((fp_png, (ox_fp + u0, oy_fp + v0), (w_mm, h_mm), (w_px, h_px), img_layer))
                png_records.append({
                    "view": f"{f_num}F PLAN {f_num}层平面图", "png": os.path.basename(fp_png), "layer": img_layer,
                    "pixel_mm": f"{png_px_plan:g}", "insert_x": f"{ox_fp + u0:.1f}",
                    "insert_y": f"{oy_fp + v0:.1f}", "width_mm": f"{w_mm:.1f}", "height_mm": f"{h_mm:.1f}",
                    "size_px": f"{w_px}x{h_px}",
                })

    # 先写入全部正射 PNG 底图（启用透明通道），再写入全部矢量线段与多段线，确保底图位于最底层不遮挡辅助线
    img_flags = DxfImage.SHOW_IMAGE | DxfImage.SHOW_IMAGE_WHEN_NOT_ALIGNED | DxfImage.USE_TRANSPARENCY
    img_handles: List[str] = []
    for png_path, insert_xy, size_mm, size_px, img_layer in pending_images:
        if png_abs_path:
            # 绝对路径：CAD 无需搜索额外目录，兼容性最好（代价：整体搬移目录后需重新附着）
            ref_name = os.path.abspath(png_path).replace(os.sep, "/")
        else:
            ref_name = os.path.relpath(png_path, output_dir).replace(os.sep, "/")
        img_def = doc.add_image_def(filename=ref_name, size_in_pixel=size_px)
        img_ent = msp.add_image(
            insert=insert_xy,
            size_in_units=size_mm,
            image_def=img_def,
            dxfattribs={"layer": img_layer, "flags": img_flags},
        )
        img_handles.append(img_ent.dxf.handle)

    vec_handles: List[str] = []
    for p1, p2, layer_n in pending_lines:
        vec_handles.append(msp.add_line(p1, p2, dxfattribs={"layer": layer_n}).dxf.handle)
    for pts_poly, layer_n in pending_polys:
        vec_handles.append(msp.add_lwpolyline(pts_poly, close=True, dxfattribs={"layer": layer_n}).dxf.handle)
    for txt, pos, h_txt, layer_n in pending_texts:
        t_ent = msp.add_text(
            txt, dxfattribs={"layer": layer_n, "style": "ANNO_CN", "height": h_txt}
        ).set_placement(pos)
        vec_handles.append(t_ent.dxf.handle)

    if img_handles and vec_handles:
        sort_pairs = [(h, img_handles[0]) for h in img_handles] + [(h, vec_handles[0]) for h in vec_handles]
        msp.set_redraw_order(sort_pairs)

    _path_mode = "绝对路径" if png_abs_path else "相对路径"
    print(f"[信息] 已将 {len(img_handles)} 张 1:1 透明正射 PNG 底图附着至 DXF 最底层（{_path_mode} {png_dir_name}/ 关联）")

    dxf_out = os.path.join(output_dir, "slices_全套平立剖辅助线.dxf")
    doc.saveas(dxf_out)

    csv_out = os.path.join(output_dir, "slices_manifest.csv")
    if manifest_rows:
        with open(csv_out, "w", newline="", encoding="utf-8-sig") as f:
            writer = csv.DictWriter(f, fieldnames=list(manifest_rows[0].keys()))
            writer.writeheader()
            writer.writerows(manifest_rows)

    # 底图清单：记录每张 PNG 的图层 / 插入点 / 图幅尺寸，便于在 CAD 里核对或重新附着
    if png_records:
        png_csv = os.path.join(output_dir, "PNG底图清单.csv")
        with open(png_csv, "w", newline="", encoding="utf-8-sig") as f:
            writer = csv.DictWriter(f, fieldnames=list(png_records[0].keys()))
            writer.writeheader()
            writer.writerows(png_records)
        print(f"[信息] 底图清单: {png_csv}（{len(png_records)} 张，目录 {png_dir_name}/）")

    return dxf_out, csv_out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="建筑点云自动切片并生成全套平立剖 DXF 辅助线（天正毫米单位）")
    parser.add_argument("input", nargs="?", default=None, help="输入点云路径（不填则自动使用 DEFAULT_INPUT_PC 或同目录点云）")
    parser.add_argument("-o", "--output", default=None, help=f"输出目录（不填则自动在点云所在文件夹新建“{DEFAULT_OUTPUT_FOLDER_NAME}”）")
    parser.add_argument("--unit", choices=["auto", "m", "mm"], default=DEFAULT_UNIT, help="输入点云单位")
    parser.add_argument("--pixel", type=float, default=DEFAULT_PIXEL_MM, help="栅格投影精度 (mm)")
    parser.add_argument("--no-png", action="store_true", help="不生成/不嵌入平立剖 PNG 底图")
    parser.add_argument("--png-pixel", type=float, default=None,
                        help=f"底图分辨率 mm/px（默认 平面{DEFAULT_PNG_PIXEL_PLAN:g}/立面{DEFAULT_PNG_PIXEL_ELEV:g}/剖面{DEFAULT_PNG_PIXEL_SEC:g}，数值越小越清晰）")
    parser.add_argument("--png-dir", default=DEFAULT_PNG_DIR_NAME, help=f"底图输出子目录名（默认 {DEFAULT_PNG_DIR_NAME}）")
    parser.add_argument("--png-relative", action="store_true",
                        help="DXF 内底图改用相对路径引用（默认绝对路径；相对路径便于整体搬移，但部分 CAD 解析中文/子目录会失败）")
    args = parser.parse_args()

    _log_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "切片运行日志.txt")
    try:
        print("[启动] 正在初始化建筑全套平立剖切片任务，请勿关闭窗口...")
        resolved_input = resolve_input_point_cloud(args.input)
        dxf_path, csv_path = run_pipeline(
            input_pc=resolved_input,
            output_dir=args.output,
            force_unit=args.unit,
            pixel_size_mm=args.pixel,
            embed_png=not args.no_png,
            png_pixel=args.png_pixel,
            png_dir_name=args.png_dir,
            png_abs_path=not args.png_relative,
        )
        done_msg = (
            f"\n[完成] 全套平立剖 DXF 已保存至: {dxf_path}\n"
            f"[完成] 清单已保存至: {csv_path}\n"
            + (f"[完成] 平/立/剖 PNG 底图已附着（每视图独立图层 IMG_*，文件在同目录 {args.png_dir}/ 内）\n"
               if not args.no_png else "[提示] 本次已禁用 PNG 底图（--no-png）\n")
        )
        print(done_msg)
        with open(_log_path, "w", encoding="utf-8") as _lf:
            _lf.write(done_msg)
    except Exception as exc:
        err_detail = traceback.format_exc()
        print(f"\n[错误] {exc}\n{err_detail}", file=sys.stderr)
        with open(_log_path, "w", encoding="utf-8") as _lf:
            _lf.write(f"[错误] {exc}\n{err_detail}")
    finally:
        if sys.stdin and sys.stdin.isatty():
            try:
                input("\n运行结束，按回车键退出...")
            except (EOFError, OSError):
                pass