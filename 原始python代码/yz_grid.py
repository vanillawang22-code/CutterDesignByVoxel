# -*- coding: utf-8 -*-
# @Time    : 2025/6/13 17:37
# Last Time Modified: 2026/03/22 11:06
# @Author  : Dipl.-Ing. Gefei Ren
# @Email   : gefeiren@hotmail.com
# @File    : yz_grid.py
# @Description: 

import pandas as pd
from scipy.spatial import cKDTree
import matlab.engine
import gc
import numpy as np
import psutil
from typing import Optional
from threading import Lock
from concurrent.futures import ThreadPoolExecutor, as_completed, wait
from tqdm import tqdm
from src.facegear.face_gear_solver import face_gear_solver
from src.facegear.measurement_grid import MeasurementGrid
from src.utils.cache_manager import CacheManager, CacheType, FacegearCacheType
from src.utils.ini_reader import GenerationConfig
from src.utils.involute_class import Involute
from loguru import logger
import multiprocessing as mp

class FaceGearYZGrid:
    def __init__(self, raw_data: pd.DataFrame, data_info: dict, inv: Involute,
                 generation_config: GenerationConfig, cache_manager: CacheManager,
                 measurement_grid: MeasurementGrid = None,
                 grid_spacing: Optional[float] = None):
        self.area_size = None
        self.center_point = None
        self.grid_index = None  # (row, col) 索引
        self.df = raw_data
        self.data_info = data_info
        self.grid_spacing = float(grid_spacing) if grid_spacing is not None else float(generation_config.grid_precision)
        self.inv = inv
        self.generation_config = generation_config
        self.yz_tree = None
        self.grid_df = None
        self.cache_manager = cache_manager
        self.measurement_grid = measurement_grid

    def build_yz_tree(self):
        self.yz_tree = cKDTree(self.df[['y', 'z']].values)
        logger.info(f'Build yz tree with {len(self.df)} points')

    # region 网格生成功能
    def generate_grid(self, grid_index: (int, int) = None, center_point: (float, float) = None,
                      yz_tree: cKDTree = None, area_size: (float, float) = (1.5, 1.5),
                      if_cache: bool = False, override=False):
            """
            生成网格点 - 线程池优化版本

            Args:
                grid_index: (row, col) 网格索引，优先使用
                center_point: (y, z) 中心坐标，当 grid_index 为 None 时使用
                yz_tree: cKDTree 对象
                area_size: (y_size, z_size) 区域大小
                if_cache: 是否缓存
                override: 是否覆盖已有缓存
            """
            # 根据 grid_index 或 center_point 确定中心点
            if grid_index is not None:
                if self.measurement_grid is None:
                    raise ValueError("measurement_grid 未初始化，无法使用 grid_index")
                row, col = grid_index
                center_point = self.measurement_grid.get_grid_position(row, col)
                if center_point is None:
                    raise ValueError(f"无效的 grid_index: ({row}, {col})")
                self.grid_index = grid_index
            elif center_point is not None:
                # 通过 center_point 指定时，尝试反向查找 grid_index
                if self.measurement_grid is not None:
                    y, z = center_point
                    self.grid_index = self.measurement_grid.find_position_indices(y, z)
                else:
                    self.grid_index = None
            else:
                raise ValueError("必须提供 grid_index 或 center_point")

            def _generate_grid_points_vectorized(_y_min, _y_max, _z_min, _z_max, _y_count, _z_count):
                """使用NumPy向量化操作生成网格点"""
                # 创建索引网格
                i_indices, j_indices = np.meshgrid(np.arange(_y_count), np.arange(_z_count), indexing='ij')

                # 向量化计算所有坐标
                y_starts = _y_min + i_indices * self.grid_spacing
                z_starts = _z_min + j_indices * self.grid_spacing
                y_centers = y_starts + self.grid_spacing / 2
                z_centers = z_starts + self.grid_spacing / 2
                y_ends = y_starts + self.grid_spacing
                z_ends = z_starts + self.grid_spacing

                # 边界检查（向量化）
                valid_mask = ((y_centers >= _y_min) & (y_centers <= _y_max) &
                              (z_centers >= _z_min) & (z_centers <= _z_max))

                # 提取有效点的索引
                valid_i, valid_j = np.where(valid_mask)

                # 批量创建网格点字典
                all_grid_points = []
                for idx in range(len(valid_i)):
                    i, j = valid_i[idx], valid_j[idx]
                    all_grid_points.append({
                        'y': y_centers[i, j],
                        'z': z_centers[i, j],
                        'cell_id': f'cell_{i}_{j}',
                        'y_index': i,
                        'z_index': j,
                        'y_start': y_starts[i, j],
                        'z_start': z_starts[i, j],
                        'y_end': y_ends[i, j],
                        'z_end': z_ends[i, j]
                    })

                return all_grid_points

            def _calculate_optimal_thread_count():
                """计算最优线程数"""
                cpu_count = mp.cpu_count()
                # I/O密集型任务，线程数可以是CPU核心数的2-4倍
                return min(cpu_count * 3, 32)  # 最多32个线程

            def _calculate_optimal_batch_size(total_points, thread_count):
                """动态计算最优批量大小"""
                # 每个线程处理的基础批量大小
                base_batch = max(total_points // (thread_count * 8), 50)
                # 根据内存使用情况调整
                memory_percent = psutil.virtual_memory().percent
                if memory_percent > 80:
                    batch = max(base_batch // 2, 25)
                elif memory_percent < 50:
                    batch = min(base_batch * 2, 500)
                else:
                    batch = base_batch
                return int(min(batch, 2000))

            def _process_batch_optimized(batch_points):
                """高效率批量处理函数"""
                results = []
                batch_stats = {
                    "total": 0,
                    "ok": 0,
                    "transition": 0,
                    "solver_none": 0,
                    "bisection_fail": 0,
                    "exceptions": 0,
                }
                if yz_tree is not None:
                    local_tree = yz_tree
                else:
                    local_tree = self.yz_tree  # 直接使用共享的tree对象

                for grid_point in batch_points:
                    batch_stats["total"] += 1
                    try:
                        y, z = grid_point['y'], grid_point['z']
                        distance, closest_idx = local_tree.query([y, z])
                        closest_point = self.df.iloc[int(closest_idx)]
                        if closest_point.get('zone') != 'Zone 1':
                            batch_stats["transition"] += 1
                            results.append((None, False))
                            continue

                        target_y, target_z = float(y), float(z)
                        us_near = float(closest_point['us'])
                        initial_delta_us = float(distance)

                        precision = 0.0001
                        new_point_dict = face_gear_solver(
                            u_s=us_near,
                            z_coord=target_z,
                            generation_config=self.generation_config,
                            inv=self.inv,
                        )
                        if new_point_dict is None:
                            batch_stats["solver_none"] += 1
                            results.append((None, False))
                            continue

                        y2_new = float(new_point_dict['y'])
                        if abs(y2_new - target_y) <= precision:
                            solver_result = new_point_dict
                        else:
                            if y2_new >= target_y:
                                us_left = us_near
                                us_right = us_near + initial_delta_us * 2.0
                            else:
                                us_left = us_near - initial_delta_us * 2.0
                                us_right = us_near

                            solver_result = None
                            max_iterations = 100
                            for _it in range(max_iterations):
                                us_mid = (us_left + us_right) / 2.0
                                mid_dict = face_gear_solver(
                                    u_s=us_mid,
                                    z_coord=target_z,
                                    generation_config=self.generation_config,
                                    inv=self.inv,
                                )
                                if mid_dict is None:
                                    batch_stats["bisection_fail"] += 1
                                    break
                                y_mid = float(mid_dict['y'])
                                if abs(y_mid - target_y) <= precision:
                                    solver_result = mid_dict
                                    break
                                if y_mid > target_y:
                                    us_left = us_mid
                                else:
                                    us_right = us_mid

                            if solver_result is None:
                                batch_stats["bisection_fail"] += 1
                                results.append((None, False))
                                continue

                        for key, value in solver_result.items():
                            if key not in grid_point:
                                grid_point[key] = value
                        batch_stats["ok"] += 1
                        results.append((grid_point, True))
                    except Exception:
                        batch_stats["exceptions"] += 1
                        results.append((None, False))

                return results, batch_stats

            # 检查缓存是否存在
            self.center_point = center_point
            self.area_size = area_size
            cache_info = self.data_info
            cache_info['center_point'] = self.center_point
            cache_info['area_size'] = self.area_size
            cache_info['grid_spacing'] = self.grid_spacing
            cache_info['grid_index'] = self.grid_index  # 添加索引信息

            # 缓存命名：优先使用 grid_index，否则使用 center_point
            if self.grid_index is not None:
                row, col = self.grid_index
                cache_name_legacy = f'grid_{row}_{col}'
            else:
                y, z = self.center_point
                cache_name_legacy = f'grid_{int(y)}_{int(z)}'

            import hashlib
            import json

            sig_payload = {
                "grid_index": list(self.grid_index) if self.grid_index is not None else None,
                "center_point": [float(center_point[0]), float(center_point[1])],
                "area_size": [float(area_size[0]), float(area_size[1])],
                "grid_spacing": float(self.grid_spacing),
            }
            sig_str = json.dumps(sig_payload, sort_keys=True, ensure_ascii=False)
            sig = hashlib.sha1(sig_str.encode("utf-8")).hexdigest()[:10]
            cache_name = f"{cache_name_legacy}_gs{float(self.grid_spacing):.6f}_{sig}"

            selection_dir = self.cache_manager.cache_dir / CacheType.FACEGEAR.value / FacegearCacheType.GRID.value
            if self.grid_index is not None:
                row, col = self.grid_index
                selection_path = selection_dir / f"selection_grid_{row}_{col}.json"
            else:
                selection_path = selection_dir / f"selection_{cache_name_legacy}.json"
            if selection_path.exists() and (not override):
                try:
                    with open(selection_path, "r", encoding="utf-8") as f:
                        sel = json.load(f)
                    if isinstance(sel, dict):
                        selected_basename = str(sel.get("selected_cache_basename", "")).strip()
                        force = bool(sel.get("force", True))
                        if selected_basename:
                            if force:
                                out = self.cache_manager.load_cache_entry(
                                    cache_type=CacheType.FACEGEAR,
                                    secondary_cache_type=FacegearCacheType.GRID,
                                    cache_basename=selected_basename,
                                )
                                if out is not None:
                                    self.grid_df, _ = out
                                    logger.info(f"已按默认选择加载网格缓存(强制): {selected_basename}")
                                    return
                            else:
                                existing_sel = self.cache_manager.load_cache_with_validation(
                                    cache_type=CacheType.FACEGEAR,
                                    secondary_cache_type=FacegearCacheType.GRID,
                                    cache_basename=selected_basename,
                                    expected_cache_info=cache_info,
                                )
                                if existing_sel is not None:
                                    self.grid_df = existing_sel
                                    logger.info(f"已按默认选择加载网格缓存: {selected_basename}")
                                    return
                except Exception as e:
                    logger.warning(f"读取默认网格缓存选择失败: {e}")

            if not override:
                try:
                    import sys
                    from pathlib import Path

                    def _as_float_list(v):
                        try:
                            return [float(v[0]), float(v[1])]
                        except Exception:
                            return None

                    entries = self.cache_manager.list_cache_entries(
                        cache_type=CacheType.FACEGEAR,
                        secondary_cache_type=FacegearCacheType.GRID,
                    )
                    candidates = []
                    missing_info = []
                    expected_gs = float(self.grid_spacing)
                    expected_area = _as_float_list(area_size)
                    expected_center = _as_float_list(center_point)
                    for e in entries:
                        if not str(e.cache_basename).startswith(str(cache_name_legacy)):
                            continue
                        if not getattr(e, "has_info", False):
                            missing_info.append(e)
                            continue
                        info = {}
                        try:
                            info = json.loads((Path(e.path) / "info.json").read_text(encoding="utf-8"))
                            if not isinstance(info, dict):
                                info = {}
                        except Exception:
                            info = {}

                        gs = info.get("grid_spacing", None)
                        area = info.get("area_size", None)
                        center = info.get("center_point", None)
                        if gs is None or area is None or center is None:
                            missing_info.append(e)
                            continue
                        area_f = _as_float_list(area)
                        center_f = _as_float_list(center)
                        if area_f is None or center_f is None:
                            missing_info.append(e)
                            continue
                        if (
                            abs(float(gs) - expected_gs) <= 1e-12
                            and expected_area is not None
                            and expected_center is not None
                            and abs(area_f[0] - expected_area[0]) <= 1e-12
                            and abs(area_f[1] - expected_area[1]) <= 1e-12
                            and abs(center_f[0] - expected_center[0]) <= 1e-12
                            and abs(center_f[1] - expected_center[1]) <= 1e-12
                        ):
                            candidates.append(e)

                    if candidates:
                        candidates.sort(key=lambda x: float(getattr(x, "modified_ts", 0.0)), reverse=True)
                        selected_basename = str(candidates[0].cache_basename)
                        out = self.cache_manager.load_cache_entry(
                            cache_type=CacheType.FACEGEAR,
                            secondary_cache_type=FacegearCacheType.GRID,
                            cache_basename=selected_basename,
                        )
                        if out is not None:
                            self.grid_df, _ = out
                            logger.info(f"已按缓存info自动匹配加载网格缓存: {selected_basename}")
                            return

                    if missing_info and sys.stdin.isatty() and sys.stderr.isatty():
                        logger.warning(f"检测到 {len(missing_info)} 条网格缓存缺少关键info，无法自动匹配，将进入选择")
                        for i, e in enumerate(sorted(missing_info, key=lambda x: str(x.cache_basename))):
                            logger.info(f"[{i}] {e.cache_basename}")
                        sys.stderr.write("请输入要加载的缓存序号（直接回车跳过）: ")
                        sys.stderr.flush()
                        ans = sys.stdin.readline().strip()
                        if ans:
                            try:
                                idx_pick = int(ans)
                            except Exception:
                                idx_pick = -1
                            if 0 <= idx_pick < len(missing_info):
                                selected_basename = str(sorted(missing_info, key=lambda x: str(x.cache_basename))[idx_pick].cache_basename)
                                out = self.cache_manager.load_cache_entry(
                                    cache_type=CacheType.FACEGEAR,
                                    secondary_cache_type=FacegearCacheType.GRID,
                                    cache_basename=selected_basename,
                                )
                                if out is not None:
                                    self.grid_df, _ = out
                                    logger.info(f"已按选择加载网格缓存: {selected_basename}")
                                    return
                except Exception as e:
                    logger.warning(f"网格缓存自动匹配/选择失败: {e}")

            existing = self.cache_manager.load_cache_with_validation(cache_type=CacheType.FACEGEAR,
                                                                     secondary_cache_type=FacegearCacheType.GRID,
                                                                     cache_basename=cache_name,
                                                                     expected_cache_info=cache_info)
            if existing is None and (not override):
                existing = self.cache_manager.load_cache_with_validation(
                    cache_type=CacheType.FACEGEAR,
                    secondary_cache_type=FacegearCacheType.GRID,
                    cache_basename=cache_name_legacy,
                    expected_cache_info=cache_info,
                )
                if existing is not None:
                    cache_name = cache_name_legacy
            if (existing is not None) and (not override):
                try:
                    self.grid_df = existing
                    logger.info(f"缓存条目已加载: {cache_name}，直接返回")
                    if if_cache:
                        # 触发一次确认写入（可选），保持目录结构一致
                        self.cache_manager.stash_cache(cache_type=CacheType.FACEGEAR,
                                                       secondary_cache_type=FacegearCacheType.GRID,
                                                       cache_info=cache_info,
                                                       cache_basename=cache_name,
                                                       cache_data=self.grid_df,
                                                       override=False)
                except Exception:
                    logger.info(f"缓存条目加载失败，重新计算: {cache_name}")
                else:
                    return
            else:

                # 主函数逻辑开始
                self.center_point = center_point
                self.area_size = area_size
                y_center, z_center = center_point
                y_size, z_size = area_size

                # 计算网格区域范围（矩形边界）
                y_min = y_center - y_size / 2
                y_max = y_center + y_size / 2
                z_min = z_center - z_size / 2
                z_max = z_center + z_size / 2

                # 计算网格数量
                y_count = int(y_size / self.grid_spacing) + 1
                z_count = int(z_size / self.grid_spacing) + 1

                logger.info(f"网格生成参数: 中心({y_center:.4f}, {z_center:.4f}), 大小({y_size:.4f}, {z_size:.4f})")
                logger.info(f"网格范围: Y[{y_min:.4f}, {y_max:.4f}], Z[{z_min:.4f}, {z_max:.4f}]")
                logger.info(f"网格间距: {self.grid_spacing}, 网格数量: {y_count} × {z_count}")

                if yz_tree is None:
                    if self.yz_tree is None:
                        logger.info("yz_tree未初始化，调用build_yz_tree()")
                        self.build_yz_tree()
                    yz_tree = self.yz_tree

                # 生成所有网格点
                all_grid_points = _generate_grid_points_vectorized(y_min, y_max, z_min, z_max, y_count, z_count)

                total_points = len(all_grid_points)
                logger.info(f"总共需要处理 {total_points} 个网格点")

                # 计算最优参数
                max_workers = _calculate_optimal_thread_count()
                base_batch_size = _calculate_optimal_batch_size(total_points, max_workers)
                
                # 高效率模式：使用最优批次大小
                batch_size = base_batch_size

                logger.info(f"使用线程池优化: {max_workers} 个线程，批量大小 {batch_size} (原始: {base_batch_size})")

                # 分批处理
                batches = []
                for i in range(0, total_points, batch_size):
                    batch = all_grid_points[i:i + batch_size]
                    batches.append(batch)
                logger.info(f"分成了 {len(batches)} 个批次，每个批次包含 {batch_size} 个点")
                successful_points = []
                failed_count = 0

                # 使用线程池并行处理 - 高效率模式
                with ThreadPoolExecutor(max_workers=max_workers) as executor:
                    with tqdm(total=len(batches), desc="处理网格批次", unit="批次", smoothing=0.3, miniters=1, maxinterval=1.0) as pbar:
                        # 提交所有批次
                        future_to_batch = {}
                        for batch in batches:
                            future = executor.submit(_process_batch_optimized, batch)
                            future_to_batch[future] = len(batch)
                        
                        # 收集结果 - 高效率模式
                        processed_count = 0
                        update_counter = 0
                        stats_total = 0
                        stats_ok = 0
                        stats_transition = 0
                        stats_solver_none = 0
                        stats_bisection_fail = 0
                        stats_exceptions = 0
                        pending = set(future_to_batch.keys())
                        while pending:
                            done, pending = wait(pending, timeout=1.0)
                            if not done:
                                try:
                                    pbar.set_postfix({"点": f"{processed_count}/{total_points}", "待处理批次": len(pending)})
                                    pbar.refresh()
                                except Exception:
                                    pass
                                continue
                            for future in done:
                                try:
                                    batch_results, batch_stats = future.result()
                                    stats_total += int(batch_stats.get("total", 0))
                                    stats_ok += int(batch_stats.get("ok", 0))
                                    stats_transition += int(batch_stats.get("transition", 0))
                                    stats_solver_none += int(batch_stats.get("solver_none", 0))
                                    stats_bisection_fail += int(batch_stats.get("bisection_fail", 0))
                                    stats_exceptions += int(batch_stats.get("exceptions", 0))
                                    batch_size_actual = future_to_batch[future]

                                    for result_point, success in batch_results:
                                        if success and result_point is not None:
                                            successful_points.append(result_point)
                                        else:
                                            failed_count += 1

                                    processed_count += batch_size_actual
                                    update_counter += 1
                                    pbar.update(1)

                                    if update_counter % 10 == 0:
                                        success_rate = len(successful_points) / processed_count * 100 if processed_count > 0 else 0
                                        pbar.set_postfix(
                                            {
                                                "点": f"{processed_count}/{total_points}",
                                                "成功": len(successful_points),
                                                "失败": failed_count,
                                                "成功率": f"{success_rate:.1f}%",
                                            }
                                        )

                                    if len(successful_points) % 10000 == 0:
                                        gc.collect()
                                except Exception as e:
                                    batch_size_actual = future_to_batch[future]
                                    failed_count += batch_size_actual
                                    processed_count += batch_size_actual
                                    pbar.update(1)
                                    logger.error(f"批次处理失败: {e}")
                                    pbar.set_postfix(
                                        {
                                            "点": f"{processed_count}/{total_points}",
                                            "成功": len(successful_points),
                                            "失败": failed_count,
                                            "成功率": f"{len(successful_points)/total_points*100:.1f}%",
                                        }
                                    )

                logger.info(f"网格点处理完成：成功 {len(successful_points)} 个，失败 {failed_count} 个")
                if processed_count > 0:
                    def _ratio(v: int) -> float:
                        return float(v) / float(processed_count)

                    logger.info(
                        "点位求解统计: "
                        f"总计={processed_count}, "
                        f"成功率={_ratio(stats_ok)*100:.2f}%, "
                        f"过渡区占比={_ratio(stats_transition)*100:.2f}%, "
                        f"初始求解失败占比={_ratio(stats_solver_none)*100:.2f}%, "
                        f"二分失败占比={_ratio(stats_bisection_fail)*100:.2f}%, "
                        f"异常占比={_ratio(stats_exceptions)*100:.2f}%"
                    )

                # 创建DataFrame
                if successful_points:
                    grid_df = pd.DataFrame(successful_points)
                else:
                    logger.warning("没有成功处理的网格点，返回空DataFrame")
                    grid_df = pd.DataFrame()
                if (not grid_df.empty) and ('y_index' in grid_df.columns) and ('z_index' in grid_df.columns):
                    base_map = {(int(p['y_index']), int(p['z_index'])): p for p in all_grid_points}
                    y_count_i = int(y_count)
                    z_count_i = int(z_count)
                    numeric_cols = []
                    for col in grid_df.columns:
                        if col in {'cell_id', 'y_index', 'z_index', 'y_start', 'z_start', 'y_end', 'z_end'}:
                            continue
                        if pd.api.types.is_numeric_dtype(grid_df[col]):
                            numeric_cols.append(col)

                    filled_rows = []
                    if numeric_cols:
                        grids = {col: np.full((y_count_i, z_count_i), np.nan, dtype=float) for col in numeric_cols}
                        for _, row in grid_df.iterrows():
                            i = int(row['y_index'])
                            j = int(row['z_index'])
                            if not (0 <= i < y_count_i and 0 <= j < z_count_i):
                                continue
                            for col in numeric_cols:
                                v = row.get(col)
                                try:
                                    fv = float(v)
                                except Exception:
                                    continue
                                if np.isfinite(fv):
                                    grids[col][i, j] = fv

                        for i in range(1, y_count_i - 1):
                            for j in range(1, z_count_i - 1):
                                key = (i, j)
                                if key not in base_map:
                                    continue
                                needs_fill = False
                                for col in numeric_cols:
                                    if np.isfinite(grids[col][i, j]):
                                        continue
                                    up = grids[col][i - 1, j]
                                    dn = grids[col][i + 1, j]
                                    lf = grids[col][i, j - 1]
                                    rt = grids[col][i, j + 1]
                                    if np.isfinite(up) and np.isfinite(dn) and np.isfinite(lf) and np.isfinite(rt):
                                        grids[col][i, j] = 0.25 * (up + dn + lf + rt)
                                        needs_fill = True
                                if needs_fill:
                                    base = dict(base_map[key])
                                    for col in numeric_cols:
                                        v = grids[col][i, j]
                                        if np.isfinite(v):
                                            base[col] = float(v)
                                    filled_rows.append(base)

                    if filled_rows:
                        grid_df = pd.concat([grid_df, pd.DataFrame(filled_rows)], ignore_index=True)

                # 定义列的分组和顺序
                coordinate_columns = ['x', 'y', 'z']  # 坐标列
                parameter_columns = ['us', 'phi', 'theta']  # 参数列
                grid_attribute_columns = ['cell_id', 'y_index', 'z_index',
                                        'y_start', 'z_start', 'y_end', 'z_end']  # 网格属性列

                # 按组收集实际存在的列
                existing_coords = [col for col in coordinate_columns if col in grid_df.columns]
                existing_params = [col for col in parameter_columns if col in grid_df.columns]
                existing_grid_attrs = [col for col in grid_attribute_columns if col in grid_df.columns]

                # 收集其他未分类的列
                all_specified = coordinate_columns + parameter_columns + grid_attribute_columns
                other_columns = [col for col in grid_df.columns if col not in all_specified]

                # 最终列顺序：坐标 + 参数 + 网格属性 + 其他
                final_column_order = existing_coords + existing_params + existing_grid_attrs + other_columns

                # 重新排列DataFrame
                if not grid_df.empty:
                    grid_df = grid_df[final_column_order]

                logger.info(f"生成DataFrame，列顺序: {list(grid_df.columns)}")
                logger.info(f"坐标列: {existing_coords}")
                logger.info(f"参数列: {existing_params}")
                logger.info(f"网格属性列: {existing_grid_attrs}")
                if other_columns:
                    logger.info(f"其他列: {other_columns}")
                logger.info(f"矩形中心: ({y_center:.4f}, {z_center:.4f})")
                logger.info(f"矩形大小: {y_size:.4f} × {z_size:.4f}")
                logger.info(f"矩形边界: Y[{y_min:.4f}, {y_max:.4f}], Z[{z_min:.4f}, {z_max:.4f}]")
                logger.info(f"网格间距: {self.grid_spacing}")
                logger.info(f"网格数量: {y_count} × {z_count} = {len(successful_points)} 个单元体")

                self.grid_df = grid_df
                logger.info(f"生成网格点DataFrame，包含 {len(successful_points)} 个单元体")
                if if_cache:
                    try:
                        self.cache_manager.stash_cache(cache_type=CacheType.FACEGEAR,
                                                       secondary_cache_type=FacegearCacheType.GRID,
                                                       cache_info=cache_info,
                                                       cache_basename=cache_name,
                                                       cache_data=self.grid_df,
                                                       override=override)
                        logger.info(f"网格缓存已写入: {cache_name}")
                    except Exception as e:
                        logger.warning(f"网格缓存写入失败: {e}")

    def _solve_single_point(self, y, z, yz_tree, generation_config, inv_data):
        """单点求解的静态方法版本"""
        try:
            # 查询最近点
            distance, closest_idx = yz_tree.query([y, z])
            closest_point = self.df.iloc[closest_idx]
            
            if not closest_point['zone'] == 'Zone 1':
                return None
            
            us_near = closest_point['us']
            initial_delta_us = distance
            
            # 调用face_gear_solver
            new_point_dict = face_gear_solver(u_s=us_near, z_coord=z, 
                                            generation_config=generation_config, inv=inv_data)
            if new_point_dict is None:
                return None
            
            x2_new, y2_new = new_point_dict['x'], new_point_dict['y']
            delta_y = abs(y2_new - y)
            
            # 如果精度足够，直接返回
            if delta_y <= 0.0001:
                return new_point_dict
            
            # 二分查找优化
            if y2_new >= y:
                us_left = us_near
                us_right = us_near + initial_delta_us * 2
            else:
                us_left = us_near - initial_delta_us * 2
                us_right = us_near
            
            # 二分查找
            for iteration in range(50):  # 减少最大迭代次数
                us_mid = (us_left + us_right) / 2.0
                mid_dict = face_gear_solver(u_s=us_mid, z_coord=z, 
                                          generation_config=generation_config, inv=inv_data)
                if mid_dict is None:
                    break
                
                y_mid = mid_dict['y']
                y_error = abs(y_mid - y)
                
                if y_error <= 0.0001:
                    return mid_dict
                
                if y_mid > y:
                    us_left = us_mid
                else:
                    us_right = us_mid
            
            return None
            
        except Exception as e:
            return None


    def grid_point_solver(self, yz_coord: (float, float), yz_tree: cKDTree=None,
                          point_cloud: pd.DataFrame = None, precision: float = 0.0001):
        """
        根据给定的yz坐标，求解精确面齿轮坐标

        Args:
            yz_coord: (y, z) 坐标元组
            point_cloud: 包含点云数据的DataFrame
            precision: 收敛精度，默认0.0001
            yz_tree: 基于(y, z)坐标构建的cKDTree，用于快速最近邻查询

        Returns:
            dict: 如果找到Zone 1的最近点，返回 {'x': x, 'y': y, 'z': z, 'us': us}
                  否则返回 None
        """
        if point_cloud is None:
            point_cloud = self.df

        target_y, target_z = yz_coord

        # 使用cKDTree进行快速最近邻查询
        try:
            # 查询最近的点
            distance, closest_idx = yz_tree.query([target_y, target_z])

            # 获取最近点的信息
            closest_point = point_cloud.iloc[closest_idx]
        except Exception as e:
            raise ValueError(f"查询最近点时出错: {e}")

        # 检查是否在Zone 1内
        if not closest_point['zone'] == 'Zone 1':
            logger.warning("查找点位在过渡区，请检查")

        us_near = closest_point['us']
        initial_delta_us = distance  # 使用cKDTree返回的距离

        new_point_dict = face_gear_solver(u_s=us_near, z_coord=target_z, generation_config=self.generation_config,
                                          inv=self.inv)
        if new_point_dict is None:
            raise ValueError("求解点位失败，请检查")

        x2_new, y2_new = new_point_dict['x'], new_point_dict['y']
        delta_y = abs(y2_new - target_y)

        # 如果初始点已经足够精确，直接返回
        if delta_y <= precision:
            return new_point_dict

        # 确定二分查找的初始边界
        if y2_new >= target_y:
            us_left = us_near  # 扩大搜索范围
            us_right = us_near + initial_delta_us * 2
        else:
            us_left = us_near - initial_delta_us * 2
            us_right = us_near  # 扩大搜索范围

        # 二分查找迭代过程
        max_iterations = 100
        iteration = 0

        while iteration < max_iterations:
            # 计算中点
            us_mid = (us_left + us_right) / 2.0

            # 计算中点对应的y值
            mid_dict = face_gear_solver(u_s=us_mid, z_coord=target_z, generation_config=self.generation_config,
                                        inv=self.inv)
            if mid_dict is None:
                logger.warning(f"face_gear_solver在us={us_mid}处返回None")
                break

            y_mid = mid_dict['y']

            # 检查收敛条件
            y_error = abs(y_mid - target_y)
            if y_error <= precision:
                # 达到精度要求，计算最终结果
                # logger.info(f"精确点已查找到，误差为{y_error}")
                return mid_dict

            # 更新搜索边界
            if y_mid > target_y:
                us_left = us_mid
            else:
                us_right = us_mid

            iteration += 1

            # 二分查找失败的详细日志
        logger.error(f"二分查找失败，迭代{iteration}次后无法找到精确解")
        logger.error(f"最终搜索范围: us_left={us_left}, us_right={us_right}")
        logger.error(f"目标精度: {precision}, 当前误差: {abs(y_mid - target_y) if 'y_mid' in locals() else 'N/A'}")
        return None
    # endregion

    def visualize_grid_matlab(self, grid_df=None, title="YZ网格可视化", save_path=None, 
                             show_grid_lines=True, show_points=True, matlab_engine=None,
                             compression_ratio=1):
        """
        使用MATLAB API可视化YZ网格
        
        Args:
            grid_df: pd.DataFrame, 网格数据，如果为None则使用self.grid_df
            title: str, 图形标题
            save_path: str, 保存路径，如果提供则保存图形
            show_grid_lines: bool, 是否显示网格线
            show_points: bool, 是否显示网格点
            matlab_engine: matlab.engine, MATLAB引擎实例，如果未提供则自动启动
            compression_ratio: int, 压缩比例，将多个小网格合并为大网格（默认为1，不压缩）

        Example:
            # 4倍压缩（将16个点合并为1个点）
            grid.visualize_grid_matlab(compression_ratio=4)
        """
        
        def _validate_and_prepare_data():
            """验证和准备网格数据"""
            nonlocal grid_df
            if grid_df is None:
                if self.grid_df is None:
                    raise ValueError("没有可用的网格数据，请先调用 generate_grid 或 rebuild_from_cache")
                grid_df = self.grid_df
            
            if grid_df.empty:
                logger.warning("网格数据为空，无法进行可视化")
                return False
            return True
        
        def _compress_grid_data():
            """压缩网格数据"""
            nonlocal grid_df
            if compression_ratio <= 1:
                return
            
            logger.info(f"应用压缩比例 {compression_ratio}，对网格进行降采样...")
            
            # 检查必要的列是否存在
            required_cols = ['y', 'z']
            if not all(col in grid_df.columns for col in required_cols):
                logger.warning("网格数据缺少必要的坐标列，跳过压缩")
                return
            
            # 使用基于索引的压缩（如果有索引列）或基于坐标的简化压缩
            if 'y_index' in grid_df.columns and 'z_index' in grid_df.columns:
                compressed_data = []
                y_indices = sorted(grid_df['y_index'].unique())
                z_indices = sorted(grid_df['z_index'].unique())
                
                # 按压缩比例分组处理
                for y_start in range(0, len(y_indices), compression_ratio):
                    for z_start in range(0, len(z_indices), compression_ratio):
                        y_end = min(y_start + compression_ratio, len(y_indices))
                        z_end = min(z_start + compression_ratio, len(z_indices))
                        
                        y_block_indices = y_indices[y_start:y_end]
                        z_block_indices = z_indices[z_start:z_end]
                        
                        block_mask = (grid_df['y_index'].isin(y_block_indices) & 
                                     grid_df['z_index'].isin(z_block_indices))
                        block_points = grid_df[block_mask]
                        
                        if not block_points.empty:
                            compressed_point = {
                                'y': block_points['y'].mean(),
                                'z': block_points['z'].mean(),
                                'y_index': y_block_indices[len(y_block_indices)//2],
                                'z_index': z_block_indices[len(z_block_indices)//2]
                            }
                            
                            # 处理其他数值列
                            for col in block_points.columns:
                                if col not in compressed_point and pd.api.types.is_numeric_dtype(block_points[col]):
                                    compressed_point[col] = block_points[col].mean()
                            
                            compressed_data.append(compressed_point)
                
                grid_df = pd.DataFrame(compressed_data)
            else:
                # 简化的基于采样的压缩
                grid_df = grid_df.iloc[::compression_ratio].copy()
            
            logger.info(f"降采样后网格点数量: {len(grid_df)}")
        
        def _initialize_matlab_engine():
            """初始化MATLAB引擎"""
            try:
                if matlab_engine is None:
                    logger.info("启动MATLAB引擎...")
                    return matlab.engine.start_matlab()
                else:
                    return matlab_engine
            except Exception as e:
                logger.error(f"启动MATLAB引擎失败: {e}")
                logger.error("请确保MATLAB已正确安装并配置了Python引擎。")
                return None
        
        def _setup_matlab_figure(eng):
            """设置MATLAB图形"""
            eng.figure(nargout=0)
            eng.clf(nargout=0)
            eng.hold('on', nargout=0)
        
        def _plot_3d_visualization(eng, grid_df):
            """绘制3D可视化"""
            x_coords = grid_df['x'].values
            y_coords = grid_df['y'].values
            z_coords = grid_df['z'].values
            
            # 转换为MATLAB格式
            x_matlab = matlab.double(x_coords.tolist())
            y_matlab = matlab.double(y_coords.tolist())
            z_matlab = matlab.double(z_coords.tolist())
            
            if show_points:
                eng.scatter3(x_matlab, y_matlab, z_matlab, 50, 'b', 'filled', 
                           'DisplayName', '网格点', nargout=0)
            
            # 设置3D视角和标签
            eng.view(matlab.double([45.0, 30.0]), nargout=0)
            eng.xlabel('X', nargout=0)
            eng.ylabel('Y', nargout=0)
            eng.zlabel('Z', nargout=0)
        
        def _plot_2d_visualization(eng, grid_df):
            """绘制2D可视化"""
            y_coords = grid_df['y'].values
            z_coords = grid_df['z'].values
            
            y_matlab = matlab.double(y_coords.tolist())
            z_matlab = matlab.double(z_coords.tolist())
            
            if show_points:
                eng.scatter(y_matlab, z_matlab, 50, 'b', 'filled', 
                           'DisplayName', '网格点', nargout=0)
            
            eng.xlabel('Y', nargout=0)
            eng.ylabel('Z', nargout=0)
        
        def _draw_grid_lines(eng, grid_df):
            """绘制网格线"""
            if not (show_grid_lines and 'y_index' in grid_df.columns and 'z_index' in grid_df.columns):
                return
            
            try:
                y_indices = sorted(grid_df['y_index'].unique())
                z_indices = sorted(grid_df['z_index'].unique())
                
                # 绘制垂直网格线（固定Y索引）
                for y_idx in y_indices:
                    subset = grid_df[grid_df['y_index'] == y_idx].sort_values('z_index')
                    if len(subset) > 1:
                        y_line = subset['y'].values
                        z_line = subset['z'].values
                        
                        if 'x' in subset.columns:
                            x_line = subset['x'].values
                            x_matlab = matlab.double(x_line.tolist())
                            y_matlab = matlab.double(y_line.tolist())
                            z_matlab = matlab.double(z_line.tolist())
                            eng.plot3(x_matlab, y_matlab, z_matlab, 'k-', 'LineWidth', 0.5, nargout=0)
                        else:
                            y_matlab = matlab.double(y_line.tolist())
                            z_matlab = matlab.double(z_line.tolist())
                            eng.plot(y_matlab, z_matlab, 'k-', 'LineWidth', 0.5, nargout=0)
                
                # 绘制水平网格线（固定Z索引）
                for z_idx in z_indices:
                    subset = grid_df[grid_df['z_index'] == z_idx].sort_values('y_index')
                    if len(subset) > 1:
                        y_line = subset['y'].values
                        z_line = subset['z'].values
                        
                        if 'x' in subset.columns:
                            x_line = subset['x'].values
                            x_matlab = matlab.double(x_line.tolist())
                            y_matlab = matlab.double(y_line.tolist())
                            z_matlab = matlab.double(z_line.tolist())
                            eng.plot3(x_matlab, y_matlab, z_matlab, 'k-', 'LineWidth', 0.5, nargout=0)
                        else:
                            y_matlab = matlab.double(y_line.tolist())
                            z_matlab = matlab.double(z_line.tolist())
                            eng.plot(y_matlab, z_matlab, 'k-', 'LineWidth', 0.5, nargout=0)
                            
            except Exception as e:
                logger.warning(f"绘制网格线时出错: {e}")
        
        def _finalize_plot(eng):
            """完成绘图设置"""
            eng.title(title, nargout=0)
            eng.grid('on', nargout=0)
            eng.axis('equal', nargout=0)
            
            # 添加图例
            try:
                eng.legend('show', nargout=0)
            except:
                pass
            
            # 保存图形
            if save_path:
                try:
                    eng.saveas(eng.gcf(), save_path, nargout=0)
                    logger.info(f"图形已保存到: {save_path}")
                except Exception as e:
                    logger.warning(f"保存图形失败: {e}")
        
        def _handle_user_interaction(eng):
            """处理用户交互"""
            while True:
                close_fig = input('是否关闭MATLAB图形窗口？(y/n): ')
                if close_fig.lower() == 'y':
                    break
            logger.info("YZ网格MATLAB可视化完成。请检查MATLAB图形窗口。")
            eng.quit()
        
        # 主执行流程
        eng = None
        try:
            # 验证和准备数据
            if not _validate_and_prepare_data():
                return
            
            # 压缩网格数据
            _compress_grid_data()
            
            # 初始化MATLAB引擎
            eng = _initialize_matlab_engine()
            if eng is None:
                return
            
            logger.info(f"开始MATLAB可视化YZ网格，包含 {len(grid_df)} 个网格点...")
            
            # 设置MATLAB图形
            _setup_matlab_figure(eng)
            
            # 根据数据类型选择可视化方式
            if 'x' in grid_df.columns:
                _plot_3d_visualization(eng, grid_df)
            else:
                _plot_2d_visualization(eng, grid_df)
            
            # 绘制网格线
            _draw_grid_lines(eng, grid_df)
            
            # 完成绘图设置
            _finalize_plot(eng)
            
            # 处理用户交互
            _handle_user_interaction(eng)
            
        except Exception as e:
            logger.error(f"MATLAB可视化过程中发生错误: {e}")
        
        finally:
            # 关闭MATLAB引擎（如果是自动启动的）
            if matlab_engine is None:
                try:
                    if eng is not None:
                        eng.quit()
                        logger.info("MATLAB引擎已关闭。")
                except Exception as e:
                    logger.error(f"关闭MATLAB引擎时出错: {e}")

    def cache_grid(self):
        if self.grid_df is None:
            raise ValueError("grid_df is None, please run grid_solver first.")
        cache_info = self.data_info
        cache_info['center_point'] = self.center_point
        cache_info['area_size'] = self.area_size
        cache_info['grid_spacing'] = self.grid_spacing
        cache_info['grid_index'] = self.grid_index

        # 缓存命名：优先使用 grid_index
        if self.grid_index is not None:
            row, col = self.grid_index
            cache_name = f'grid_{row}_{col}'
        else:
            y, z = self.center_point
            cache_name = f'grid_{int(y)}_{int(z)}'

        self.cache_manager.stash_cache(cache_type=CacheType.FACEGEAR, secondary_cache_type=FacegearCacheType.GRID,
                                       cache_info=cache_info, cache_basename=cache_name, cache_data=self.grid_df,
                                       override=True)

    def rebuild_from_cache(self, grid_index: (int, int) = None, center_point: tuple[float, float] = None):
        """
        从缓存重建网格数据

        Args:
            grid_index: (row, col) 网格索引，优先使用
            center_point: (y, z) 中心坐标，当 grid_index 为 None 时使用
        """
        # 确定缓存名称
        if grid_index is not None:
            row, col = grid_index
            cache_basename = f'grid_{row}_{col}'
            self.grid_index = grid_index
        elif center_point is not None:
            y, z = center_point
            cache_basename = f'grid_{int(y)}_{int(z)}'
            # 尝试反向查找 grid_index
            if self.measurement_grid is not None:
                self.grid_index = self.measurement_grid.find_position_indices(y, z)
        else:
            raise ValueError("必须提供 grid_index 或 center_point")

        cache_data, cache_info = self.cache_manager.load_cache(cache_type=CacheType.FACEGEAR,
                                                               secondary_cache_type=FacegearCacheType.GRID,
                                                               cache_basename=cache_basename)
        self.grid_df = cache_data
        self.center_point = cache_info.get('center_point')
        self.area_size = cache_info.get('area_size')
        self.grid_spacing = cache_info.get('grid_spacing')
        logger.info(f"从缓存中重建网格数据成功，缓存信息: {cache_info}")



if __name__ == '__main__':
    pass
