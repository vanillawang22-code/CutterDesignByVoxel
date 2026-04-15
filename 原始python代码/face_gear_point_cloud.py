# -*- coding: utf-8 -*-
# @Time    : 2025/6/10 18:51
# Last Time Modified: 2026/03/22 11:06
# @Author  : Dipl.-Ing. Gefei Ren
# @Email   : gefeiren@hotmail.com
# @File    : face_gear_point_cloud.py
# @Description: 面齿轮点云生成器

import time
from concurrent.futures import ProcessPoolExecutor, as_completed

import numpy as np
import pandas as pd
from loguru import logger
from tqdm import tqdm
import multiprocessing as mp
from scipy.spatial import cKDTree
import matplotlib.pyplot as plt

from src.facegear.face_gear_solver import face_gear_solver
from src.utils.cache_manager import CacheManager, CacheType, FacegearCacheType
from src.utils.ini_reader import GenerationConfig
from src.utils.involute_class import Involute
from src.utils.coordinate_transformer import Transformer

class MultipleTeethModel:
    # 多齿模型
    def __init__(self, generation_config: GenerationConfig):
        # 初始化
        pass

    def generate_point_cloud(self):
        # 生成点云
        pass

    def save_point_cloud(self):
        # 保存点云
        pass

    def load_point_cloud(self):
        # 加载点云
        pass

    def visualize_point_cloud(self):
        # 可视化点云
        pass

class FaceGearPointCloudManager:
    # 面齿轮点云管理器
    def __init__(self, generation_config: GenerationConfig, inv: Involute, cache_manager: CacheManager):
        # 初始化
        self.generation_config = generation_config
        self.inv = inv
        self.cache_manager = cache_manager
        self.point_cloud_df:pd.DataFrame | None = None
        self.info: dict| None = None
        self.cache_basename = 'single_flank_point_cloud'
        self.yz_mesh_data = None


    def generate_point_cloud_single_flank(self, if_cache=False):
        # 生成面齿轮点云



        cache_override = False
        logger.info("已启动面齿轮点云生成功能...")
        if if_cache:
            # 则默认覆写
            cache_override = True
        logger.info(f"缓存设置：建立缓存：{if_cache}，覆写缓存：{cache_override}")
        # STEP 1: 生成关键参数字典
        z_min = float(self.generation_config.z2_min)
        z_max = float(self.generation_config.z2_max)
        cache_keywords = {'r_min': self.generation_config.r_min, 'r_max': self.generation_config.r_max,
                          'z_min': z_min, 'z_max': z_max,
                          'us_increment': self.generation_config.step_1,
                          'z2_increment': self.generation_config.step_2,
                          'phi_increment': self.generation_config.step_3,
                          'face_gear_width': float(getattr(self.generation_config, "b", 10.0)),
                          'module': self.inv.m,
                          'shaper_teeth_num': self.generation_config.z_s,
                          'i': self.generation_config.i}
        self.info = cache_keywords
        cache_data_basename = self.cache_basename
        # STEP 2: 检查缓存
        # 已经集成到CacheManager中，无需实现

        # STEP 3: 生成点云
        us_arr = np.linspace(cache_keywords['r_min'] - 2, cache_keywords['r_max'] + 2,
                             int((cache_keywords['face_gear_width'] + 4) / cache_keywords['us_increment']))
        z2_arr = np.linspace(cache_keywords['z_min'], cache_keywords['z_max'],
                             int((cache_keywords['z_max'] - cache_keywords['z_min']) / cache_keywords['z2_increment']))

        # region 工作区齿面生成
        # 创建所有us和z2的组合
        us_z2_pairs = [(us, z2) for us in us_arr for z2 in z2_arr]

        # 设置工作进程数
        n_workers = min(mp.cpu_count()-2, len(us_z2_pairs))

        # 准备工作区任务
        working_zone_tasks = [(us, z2) for us in us_arr for z2 in z2_arr]
        logger.info(f"工作区点位计算任务数: {len(working_zone_tasks)}")
        
        # 准备过渡区任务
        transition_zone_tasks = []
        # 计算每个us对应的临界角phi_critical
        arccos_arg = np.clip(self.inv.rbs * self.generation_config.i / us_arr, -1.0, 1.0)
        phi_critical_arr = np.arccos(arccos_arg) - self.inv.theta0 - self.inv.theta_ras
        
        # 计算终止角phi_end
        phi_end = np.tan(self.inv.alpha_top) - self.inv.alpha_top + self.inv.theta0
        
        # 为每个us生成一系列phi值
        for i, us in enumerate(us_arr):
            phi_critical = phi_critical_arr[i]
            if np.isnan(phi_critical) or phi_critical >= -phi_end:
                logger.warning("存在无效临界角！请检查")
                continue  # 跳过无效的临界角
                
            n_3 = max(3, int((phi_end - phi_critical) / self.generation_config.step_3))
            phi_values = np.linspace(phi_critical, -phi_end, n_3)
            
            for phi in phi_values:
                transition_zone_tasks.append((us, phi))
        
        logger.info(f"过渡区点位计算任务数: {len(transition_zone_tasks)}")

        # 合并所有任务
        all_tasks = working_zone_tasks + transition_zone_tasks
        task_types = [0] * len(working_zone_tasks) + [1] * len(transition_zone_tasks)  # 0表示工作区，1表示过渡区
        logger.info(f"开始并行计算，使用 {n_workers} 个进程处理 {len(all_tasks)} 个点...")
        
        # 添加计时功能
        import time
        start_time = time.time()
        
        # 并行处理所有点 - 流式处理版本
        results = []
        with ProcessPoolExecutor(max_workers=n_workers) as executor:
            # 使用生成器避免一次性创建所有futures
            def submit_tasks():
                for task, task_type in zip(all_tasks, task_types):
                    if task_type == 0:  # 工作区
                        yield executor.submit(self._process_working_zone_point, task)
                    else:  # 过渡区
                        yield executor.submit(self._process_transition_zone_point, task)
            
            logger.info(f"开始流式处理 {len(all_tasks)} 个任务，使用 {n_workers} 个工作进程")
            
            completed_count = 0
            submitted_count = 0
            max_pending = n_workers * 2  # 限制待处理任务数量
            pending_futures = set()
            task_generator = submit_tasks()
            
            # 进度条
            with tqdm(total=len(all_tasks), 
                     desc="计算齿面点云", 
                     unit="点", 
                     disable=False,
                     leave=True, 
                     dynamic_ncols=True) as pbar:
                
                while submitted_count < len(all_tasks) or pending_futures:
                    # 提交新任务（如果待处理队列未满）
                    while len(pending_futures) < max_pending and submitted_count < len(all_tasks):
                        try:
                            future = next(task_generator)
                            pending_futures.add(future)
                            submitted_count += 1
                            
                            # 每提交1000个任务输出一次日志
                            # if submitted_count % 1000 == 0:
                            #     logger.info(f"已提交 {submitted_count}/{len(all_tasks)} 个任务")
                                
                        except StopIteration:
                            break
                    
                    # 收集完成的任务
                    if pending_futures:
                        # 等待至少一个任务完成
                        done_futures = set()
                        for future in list(pending_futures):
                            if future.done():
                                done_futures.add(future)
                        
                        # 如果没有完成的任务，等待一小段时间
                        if not done_futures:
                            time.sleep(0.01)
                            continue
                        
                        # 处理完成的任务
                        for future in done_futures:
                            pending_futures.remove(future)
                            try:
                                result = future.result()
                                if result is not None:
                                    results.append(result)
                                completed_count += 1
                                pbar.update(1)
                                
                                # 定期输出详细日志
                                if completed_count % 1000 == 0:
                                    elapsed_time = time.time() - start_time
                                    avg_time = elapsed_time / completed_count
                                    remaining = len(all_tasks) - completed_count
                                    eta = avg_time * remaining
                                    
                                    # logger.info(f"进度: {completed_count}/{len(all_tasks)} "
                                    #           f"({completed_count/len(all_tasks)*100:.1f}%) - "
                                    #           f"有效点: {len(results)} - "
                                    #           f"预计剩余: {eta:.1f}s")
                                    
                            except Exception as e:
                                completed_count += 1
                                pbar.update(1)
                                logger.error(f"处理点位时发生错误: {e}")
        
        # 计算总耗时
        total_time = time.time() - start_time
        logger.info(f"并行计算完成！总耗时: {total_time:.2f}秒, "
                   f"平均每点耗时: {total_time/len(all_tasks):.4f}秒, "
                   f"有效点数: {len(results)}/{len(all_tasks)} ({len(results)/len(all_tasks)*100:.1f}%)")
        
        # 将结果转换为DataFrame
        if results:
            df = pd.DataFrame(results)
            
            # 按us从小到大，同一个us下按theta从小到大排序
            df = df.sort_values(['us', 'theta', 'phi'], ascending=[True, True, True]).reset_index(drop=True)
            
            # 统计各区域点数
            zone1_count = len(df[df['zone'] == 'Zone 1'])
            zone2_count = len(df[df['zone'] == 'Zone 2'])
            
            logger.info(f'点云生成完成，共 {len(df)} 个点 (工作区: {zone1_count}, 过渡区: {zone2_count})')
        else:
            df = None
            logger.warning('没有生成任何点，请检查输入参数和计算逻辑。')
        # STEP 4: 缓存操作
        if if_cache:
            self.cache_manager.stash_cache(cache_type=CacheType.FACEGEAR,
                                           secondary_cache_type=FacegearCacheType.POINT_CLOUD,
                                           cache_info=cache_keywords, cache_basename=cache_data_basename,
                                           cache_data=df, override=cache_override)
        self.point_cloud_df = df
        return cache_keywords, df

    # region 点位计算函数
    def _process_working_zone_point(self, us_z2_pair):
        """处理单个点的计算"""
        us, z2 = us_z2_pair
        try:
            point_dict = face_gear_solver(
                u_s=us,
                z_coord=z2,
                generation_config=self.generation_config, inv=self.inv)
            if point_dict is not None:
                # 添加us和z2信息到结果中
                return point_dict
            return None
        except Exception as e:
            print(f"Error processing point (us={us}, z2={z2}): {e}")
            return None

    def _process_transition_zone_point(self, us_phi_pair):
        """处理过渡区单个点的计算"""
        us, phi = us_phi_pair
        try:
            x_c, y_c = self.inv.coordinate_calculator(theta_ks=self.inv.theta_ras)
            transformer = Transformer(generation_config=self.generation_config)
            transformer.generate_transformer_s_to_f(phi_s=phi)
            coord_in_2 = transformer.transform_point(point=np.array([x_c, y_c, us]))

            r_squared = coord_in_2[0] ** 2 + coord_in_2[1] ** 2
            if self.generation_config.r_min ** 2 < r_squared < self.generation_config.r_max ** 2:
                return {
                    "x": coord_in_2[0],
                    "y": coord_in_2[1],
                    "z": coord_in_2[2],
                    'us': us,
                    'phi': phi,
                    'theta': self.inv.theta_ras,
                    'zone': 'Zone 2'
                }
            return None
        except Exception as e:
            print(f"处理过渡区点 (us={us}, phi={phi}) 时发生错误: {e}")
            return None
    # endregion

    def get_yz_kdtree(self, rebuild_cache=False):
        """
        返回基于point_cloud_df中y和z坐标构建的cKDTree

        Parameters
        ----------
        rebuild_cache : bool, optional
            是否强制重建kdtree缓存，默认为False

        Returns
        -------
        scipy.spatial.cKDTree or None
            构建的kdtree对象，如果point_cloud_df为空则返回None

        Notes
        -----
        - 该方法会缓存构建的kdtree以避免重复计算
        - kdtree基于(y, z)坐标构建，适用于快速最近邻查询
        - 如果point_cloud_df发生变化，建议设置rebuild_cache=True
        """
        # 检查数据是否存在
        if self.point_cloud_df is None or self.point_cloud_df.empty:
            logger.warning("point_cloud_df为空，无法构建kdtree")
            return None

        # 检查必要的列是否存在
        if 'y' not in self.point_cloud_df.columns or 'z' not in self.point_cloud_df.columns:
            logger.error("point_cloud_df缺少'y'或'z'列，无法构建kdtree")
            return None

        # 检查是否需要重建缓存
        if not rebuild_cache and hasattr(self, '_yz_kdtree_cache') and self._yz_kdtree_cache is not None:
            logger.debug("使用缓存的kdtree")
            return self._yz_kdtree_cache

        try:
            # 提取y和z坐标数据
            yz_coords = self.point_cloud_df[['y', 'z']].values

            # 检查数据有效性
            if len(yz_coords) == 0:
                logger.warning("yz坐标数据为空")
                return None

            # 检查是否存在NaN值
            if np.any(np.isnan(yz_coords)):
                logger.warning("检测到NaN值，将被过滤")
                valid_mask = ~np.any(np.isnan(yz_coords), axis=1)
                yz_coords = yz_coords[valid_mask]

                if len(yz_coords) == 0:
                    logger.error("过滤NaN值后无有效数据")
                    return None

            # 构建kdtree
            logger.info(f"正在构建kdtree，数据点数量: {len(yz_coords)}")
            start_time = time.time()

            kdtree = cKDTree(yz_coords)

            build_time = time.time() - start_time
            logger.info(f"kdtree构建完成，耗时: {build_time:.3f}秒")

            # 缓存结果
            self._yz_kdtree_cache = kdtree

            return kdtree

        except Exception as e:
            logger.error(f"构建kdtree时发生错误: {e}")
            return None

    def rebuild_from_cache(self, cache_type=CacheType.FACEGEAR, secondary_cache_type=FacegearCacheType.POINT_CLOUD,
                           cache_basename=None):
        if cache_basename is None:
            cache_basename = self.cache_basename
        else:
            self.cache_basename = cache_basename

        out = self.cache_manager.load_cache_entry(cache_type=cache_type,
                                                  secondary_cache_type=secondary_cache_type,
                                                  cache_basename=cache_basename)
        if out is None:
            logger.info("未找到面齿轮点云缓存条目")
            return
        cache_data, cache_info = out
        self.point_cloud_df = cache_data
        self.info = cache_info
        logger.info(f"从缓存中重建面齿轮点云成功！")

    def visualize_point_cloud(self, compression_factor=None, matlab_engine=None):
        """
        使用MATLAB API绘制三维点云散点图

        Parameters
        ----------
        compression_factor : float, optional
            压缩系数，用于重采样数据以便于绘图。
            - 当值在 0-1 之间时：随机采样该比例的数据点（如 0.001 表示采样0.1%的数据）
            - 当值 >= 1 时：按步长采样（如 2 表示每2个点取1个点）
            - 如果为 None，则不压缩
        matlab_engine : matlab.engine, optional
            MATLAB引擎实例，如果未提供则自动启动
        """
        try:
            import matlab.engine
            import numpy as np
        except ImportError:
            logger.error("未安装MATLAB Engine API for Python，请先安装：pip install matlabengine")
            return

        if self.point_cloud_df is None or self.point_cloud_df.empty:
            logger.error("点云数据为空，无法进行可视化")
            return

        # 启动MATLAB引擎
        eng_started_here = False
        if matlab_engine is None:
            logger.info("启动MATLAB引擎...")
            try:
                eng = matlab.engine.start_matlab()
                eng_started_here = True
            except Exception as e:
                logger.error(f"启动MATLAB引擎失败: {e}")
                logger.error("请确保MATLAB已正确安装并配置了Python引擎。")
                return
        else:
            eng = matlab_engine

        try:
            # 复制数据框以避免修改原始数据
            df = self.point_cloud_df.copy()
            original_count = len(df)

            # 修正的数据压缩处理
            if compression_factor is not None:
                if 0 < compression_factor < 1:
                    # 随机采样指定比例的数据点
                    logger.info(f"应用随机采样压缩系数: {compression_factor}")
                    sample_size = max(1, int(len(df) * compression_factor))
                    df = df.sample(n=sample_size, random_state=42).reset_index(drop=True)
                    logger.info(
                        f"压缩后数据点数量: {len(df)} (原始: {original_count}, 采样率: {compression_factor * 100:.2f}%)")
                elif compression_factor >= 1:
                    # 步长采样
                    logger.info(f"应用步长采样压缩系数: {compression_factor}")
                    step = int(compression_factor)
                    df = df.iloc[::step, :].reset_index(drop=True)
                    logger.info(f"压缩后数据点数量: {len(df)} (原始: {original_count}, 步长: {step})")
                else:
                    logger.warning(f"无效的压缩系数: {compression_factor}，将使用原始数据")

            # 检查必要的列是否存在
            required_cols = ['x', 'y', 'z']
            missing_cols = [col for col in required_cols if col not in df.columns]
            if missing_cols:
                logger.error(f"缺少必要的列: {missing_cols}")
                return

            # 按区域分组绘制（如果存在zone列）
            if 'zone' in df.columns and df['zone'].nunique() > 1:
                zones = sorted(df['zone'].unique())
                logger.info(f"发现 {len(zones)} 个区域: {zones}")
            else:
                zones = ['All Data']
                df['zone'] = 'All Data'

            # 创建MATLAB图形
            eng.figure(nargout=0)
            eng.hold('on', nargout=0)

            colors = ['b', 'r', 'g', 'c', 'm', 'y', 'k']  # 不同区域使用不同颜色
            plotted_something = False
            total_plotted_points = 0

            for i, zone_name in enumerate(zones):
                zone_data = df[df['zone'] == zone_name]

                if zone_data.empty:
                    logger.info(f"区域 {zone_name} 数据为空，跳过。")
                    continue

                logger.info(f"处理区域 {zone_name}，数据点数量: {len(zone_data)}")

                # 提取坐标数据
                x_points = zone_data['x'].values
                y_points = zone_data['y'].values
                z_points = zone_data['z'].values

                # 过滤无效点（NaN或无穷大）
                valid_mask = (
                        np.isfinite(x_points) &
                        np.isfinite(y_points) &
                        np.isfinite(z_points)
                )

                x_points = x_points[valid_mask]
                y_points = y_points[valid_mask]
                z_points = z_points[valid_mask]

                if len(x_points) == 0:
                    logger.warning(f"区域 {zone_name} 没有有效数据点")
                    continue

                logger.info(f"区域 {zone_name} 有效数据点: {len(x_points)}")

                # 转换为MATLAB数组
                x_matlab = matlab.double(x_points.tolist())
                y_matlab = matlab.double(y_points.tolist())
                z_matlab = matlab.double(z_points.tolist())

                current_color = colors[i % len(colors)]

                # 直接使用scatter3绘制三维点云
                try:
                    eng.scatter3(x_matlab, y_matlab, z_matlab, 20, current_color, 'filled', nargout=0)
                    plotted_something = True
                    total_plotted_points += len(x_points)
                    logger.info(f"区域 {zone_name}: 三维点云绘制完成 ({len(x_points)} 个点)")
                except Exception as e:
                    logger.error(f"绘制区域 {zone_name} 时出错: {e}")
                    continue

            if not plotted_something:
                logger.warning("没有数据被绘制到MATLAB图形上。")
                return

            logger.info(f"总共绘制了 {total_plotted_points} 个数据点")

            # 设置图形属性
            eng.xlabel('X (mm)', nargout=0)
            eng.ylabel('Y (mm)', nargout=0)
            eng.zlabel('Z (mm)', nargout=0)
            eng.title('Face Gear Point Cloud Visualization', nargout=0)
            eng.grid('on', nargout=0)

            # 设置坐标轴等比例（可选，根据数据范围调整）
            try:
                eng.axis('equal', nargout=0)
            except Exception as e:
                logger.warning(f"设置等比例坐标轴失败: {e}，使用默认设置")

            # 添加图例（仅当有多个区域时）
            if len(zones) > 1 and 'All Data' not in zones:
                try:
                    legend_labels_cell = eng.cell([str(z) for z in zones])
                    eng.legend(legend_labels_cell, 'Location', 'best', nargout=0)
                except Exception as e:
                    logger.warning(f"添加图例失败: {e}")

            # 设置视角
            try:
                eng.view(matlab.double([45.0, 30.0]), nargout=0)  # 45度方位角，30度仰角
            except Exception as view_error:
                logger.warning(f"设置自定义视角失败: {view_error}")
                try:
                    eng.eval("view(45, 30)", nargout=0)
                    logger.info("通过eval命令设置视角成功")
                except Exception as eval_error:
                    logger.warning(f"备用视角设置也失败: {eval_error}")

            # 设置背景和显示效果
            try:
                eng.set(eng.gca(), 'Color', matlab.double([0.95, 0.95, 0.95]), nargout=0)  # 浅灰色背景
            except Exception as e:
                logger.warning(f"设置背景颜色失败: {e}")

            eng.hold('off', nargout=0)
            eng.drawnow(nargout=0)  # 强制刷新图形窗口

            logger.info("面齿轮点云可视化完成。请检查MATLAB图形窗口。")

            if eng_started_here:
                input("MATLAB图形已显示。按 Enter键 关闭MATLAB引擎并继续...")

        except Exception as e:
            logger.error(f"MATLAB可视化过程中发生未知错误: {e}", exc_info=True)

        finally:
            if eng_started_here and 'eng' in locals():
                try:
                    eng.quit()
                    logger.info("MATLAB引擎已关闭。")
                except Exception as e:
                    logger.error(f"关闭MATLAB引擎时出错: {e}")

    def generate_yz_delaunay_mesh(self, *args, **kwargs):
        logger.error("该项目不再使用Delaunay三角化网格逻辑")
        return None
    
    def visualize_yz_delaunay_mesh_matlab(self, title="面齿轮YZ投影三角网格", save_path=None, show_edges=True):
        """使用MATLAB可视化yz投影三角网格"""
        if self.yz_mesh_data is None:
            logger.warning("yz投影网格数据为空，尝试生成...")
            self.generate_yz_delaunay_mesh()
            
        if self.yz_mesh_data is None:
            logger.error("无法生成yz投影网格数据")
            return
        
        logger.info("开始MATLAB可视化yz投影三角网格...")
        
        try:
            self.mesh_manager.visualize_delaunay_mesh_matlab(
                mesh_data=self.yz_mesh_data,
                title=title,
                save_path=save_path,
                show_edges=show_edges
            )
            logger.info("yz投影三角网格可视化完成")
            
        except Exception as e:
            logger.error(f"yz投影三角网格可视化失败: {e}")
    
    def export_yz_delaunay_mesh(self, filename, format='obj'):
        """导出yz投影三角网格"""
        if self.yz_mesh_data is None:
            logger.warning("yz投影网格数据为空，尝试生成...")
            self.generate_yz_delaunay_mesh()
            
        if self.yz_mesh_data is None:
            logger.error("无法生成yz投影网格数据")
            return
        
        try:
            self.mesh_manager.export_delaunay_mesh(
                mesh_data=self.yz_mesh_data,
                filename=filename,
                format=format
            )
            logger.info(f"yz投影三角网格已导出到: {filename}")
            
        except Exception as e:
            logger.error(f"yz投影三角网格导出失败: {e}")
    
    def validate_yz_mesh(self, max_edge_length=1.0):
        """验证yz投影网格质量"""
        if self.yz_mesh_data is None:
            logger.error("yz投影网格数据为空")
            return False
        
        return self.mesh_manager.validate_mesh(self.yz_mesh_data, max_edge_length)

    def generate_optimized_delaunay_mesh(self):
        """生成优化的三角网格（保持向后兼容）"""
        return self.generate_yz_delaunay_mesh()



def main():
    # 主要逻辑
    pass


if __name__ == '__main__':
    main()
