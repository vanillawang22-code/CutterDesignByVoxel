# -*- coding: utf-8 -*-
# @Time    : 2025/6/18 16:04
# Last Time Modified: 2026/03/22 11:06
# @Author  : Dipl.-Ing. Gefei Ren
# @Email   : gefeiren@hotmail.com
# @File    : measurement_grid.py
# @Description: 45点法测量网格

import numpy as np
import pandas as pd
from pathlib import Path
from typing import Tuple, Optional, Union
from loguru import logger

from src.utils.ini_reader import GenerationConfig
from src.utils.path_manager import ProjectPathManager
from src.utils.ini_reader import ConfigManager

class MeasurementGrid:
    """
    测量网格类
    
    基于measurement_grid.txt文件中的yz坐标数据形成测量网格，
    支持通过行列索引访问网格位置。
    """
    
    def __init__(self, generation_config: GenerationConfig, project_manager: ProjectPathManager, grid_data=None):
        """
        初始化测量网格
        
        Parameters
        ----------
        generation_config : GenerationConfig
            生成配置对象
        project_manager : ProjectPathManager
            项目路径管理器
        grid_data : pandas.DataFrame, optional
            预加载的网格数据，如果为None则从文件加载
        """
        self.generation_config = generation_config
        self.project_manager = project_manager
        self.rows = 0
        self.cols = 0
        self._grid_array = None
        
        if grid_data is not None:
            # 使用传入的网格数据
            self.grid_data = grid_data
            # 分析网格结构
            self._analyze_grid_structure()
        else:
            # 未传入数据，初始化为None并调用load_from_file
            self.grid_data = None
            self.load_from_file()

    def load_from_file(self, filepath: str = None) -> bool:
        """
        从文件加载测量网格数据
        
        Parameters
        ----------
        filepath : str, optional
            文件路径，如果为None则使用默认路径 resources/measurement_grid.txt
            
        Returns
        -------
        bool
            加载是否成功
        """
        try:
            if filepath is None:
                # 使用默认路径
                resources_dir = self.project_manager.resources_dir
                filepath = resources_dir / "measurement_grid.txt"
            else:
                filepath = Path(filepath)
                
            if not filepath.exists():
                logger.error(f"测量网格文件不存在: {filepath}")
                return False
                
            # 读取数据文件
            logger.info(f"正在加载测量网格文件: {filepath}")
            
            # 读取两列数据（y, z 坐标）
            self.grid_data = pd.read_csv(
                filepath, 
                sep='\t',  # 制表符分隔
                header=None, 
                names=['y', 'z'],  # 修正为yz坐标
                dtype=float
            )
            
            logger.info(f"成功加载 {len(self.grid_data)} 个测量点")
            
            # 分析网格结构
            self._analyze_grid_structure()
            
            return True
            
        except Exception as e:
            logger.error(f"加载测量网格文件失败: {e}")
            return False
    
    def _analyze_grid_structure(self) -> None:
        """
        分析网格结构，确定行列数
        """
        if self.grid_data is None or self.grid_data.empty:
            logger.error("没有可分析的网格数据")
            return
            
        # 获取唯一的y值
        unique_y = sorted(self.grid_data['y'].unique())
        
        # 计算每个Y值对应的Z坐标数量
        z_counts_per_y = self.grid_data.groupby('y')['z'].count()
        
        # 假设所有Y值对应相同数量的Z坐标（规则网格）
        self.rows = z_counts_per_y.iloc[0]  # 每个Y值对应的Z坐标数量作为行数
        self.cols = len(unique_y)  # Y值的数量作为列数
        
        # 验证网格规则性
        if not all(count == self.rows for count in z_counts_per_y):
            logger.warning("检测到不规则网格，某些Y值对应的Z坐标数量不一致")
            
        logger.info(f"检测到网格结构: {self.rows} 行 × {self.cols} 列")
        logger.info(f"Y坐标范围: {min(unique_y):.3f} ~ {max(unique_y):.3f}")
        
        # 获取所有Z坐标的范围
        all_z = sorted(self.grid_data['z'].unique())
        logger.info(f"Z坐标范围: {min(all_z):.3f} ~ {max(all_z):.3f}")
        
        # 创建网格数组
        self._create_grid_array(unique_y)
        
    def _create_grid_array(self, unique_y: list) -> None:
        """
        创建二维网格数组
        
        Parameters
        ----------
        unique_y : list
            唯一的y坐标值
        """
        # 初始化网格数组 (rows, cols, 2) -> (z_per_y, y_count, [y,z])
        self._grid_array = np.full((self.rows, self.cols, 2), np.nan)
        
        # 按Y值分组处理
        for col_idx, y_val in enumerate(unique_y):
            # 获取该Y值对应的所有Z坐标，并排序
            z_values = sorted(self.grid_data[self.grid_data['y'] == y_val]['z'].values)
            
            # 填充该列的所有行
            for row_idx, z_val in enumerate(z_values):
                if row_idx < self.rows:  # 确保不超出行数
                    self._grid_array[row_idx, col_idx] = [y_val, z_val]
                    
        logger.info(f"网格数组创建完成，形状: {self._grid_array.shape}")
        
    def _find_closest_index(self, value: float, unique_values: list, tolerance: float = 1e-6) -> Optional[int]:
        """
        找到最接近的值的索引
        
        Parameters
        ----------
        value : float
            目标值
        unique_values : list
            唯一值列表
        tolerance : float
            容差
            
        Returns
        -------
        Optional[int]
            最接近值的索引，如果没有找到则返回None
        """
        distances = [abs(value - v) for v in unique_values]
        min_distance = min(distances)
        
        if min_distance <= tolerance:
            return distances.index(min_distance)
        else:
            logger.warning(f"未找到与 {value} 匹配的网格点（最小距离: {min_distance})")
            return None
    
    def get_grid_position(self, row: int, col: int) -> Optional[Tuple[float, float]]:
        """
        根据行列索引获取网格位置
        
        Parameters
        ----------
        row : int
            行索引（从0开始，对应y方向）
        col : int
            列索引（从0开始，对应z方向）
            
        Returns
        -------
        Optional[Tuple[float, float]]
            网格位置坐标 (y, z)，如果索引无效或位置不存在则返回None
        """
        if self._grid_array is None:
            logger.error("网格数据未加载，请先调用 load_from_file()")
            return None
            
        # 检查索引有效性
        if not (0 <= row < self.rows):
            logger.error(f"行索引 {row} 超出范围 [0, {self.rows-1}]")
            return None
            
        if not (0 <= col < self.cols):
            logger.error(f"列索引 {col} 超出范围 [0, {self.cols-1}]")
            return None
            
        # 获取位置
        position = self._grid_array[row, col]
        
        # 检查位置是否有效（不是NaN）
        if np.isnan(position).any():
            logger.warning(f"位置 ({row}, {col}) 没有有效的测量点")
            return None
            
        return tuple(position)  # (y, z)
    
    def get_all_positions(self) -> Optional[np.ndarray]:
        """
        获取所有网格位置
        
        Returns
        -------
        Optional[np.ndarray]
            所有网格位置的数组，形状为 (rows, cols, 2)，最后一维为 [y, z]
        """
        if self._grid_array is None:
            logger.error("网格数据未加载，请先调用 load_from_file()")
            return None
            
        return self._grid_array.copy()
    
    def get_valid_positions(self) -> list:
        """
        获取所有有效的网格位置
        
        Returns
        -------
        list
            有效位置的列表，每个元素为 (row, col, y, z)
        """
        if self._grid_array is None:
            logger.error("网格数据未加载，请先调用 load_from_file()")
            return []
            
        valid_positions = []
        
        for row in range(self.rows):
            for col in range(self.cols):
                position = self._grid_array[row, col]
                if not np.isnan(position).any():
                    valid_positions.append((row, col, position[0], position[1]))  # (row, col, y, z)
                    
        return valid_positions
    
    def find_position_indices(self, y: float, z: float, tolerance: float = 1e-6) -> Optional[Tuple[int, int]]:
        """
        根据yz坐标查找对应的行列索引
        
        Parameters
        ----------
        y : float
            y坐标
        z : float
            z坐标
        tolerance : float
            容差
            
        Returns
        -------
        Optional[Tuple[int, int]]
            对应的 (row, col) 索引，如果未找到则返回None
        """
        if self._grid_array is None:
            logger.error("网格数据未加载，请先调用 load_from_file()")
            return None
            
        for row in range(self.rows):
            for col in range(self.cols):
                position = self._grid_array[row, col]
                if not np.isnan(position).any():
                    if (abs(position[0] - y) <= tolerance and 
                        abs(position[1] - z) <= tolerance):
                        return (row, col)
                        
        logger.warning(f"未找到坐标 ({y}, {z}) 对应的网格索引")
        return None
    
    def get_yz_ranges(self) -> Optional[dict]:
        """
        获取yz坐标的范围信息
        
        Returns
        -------
        Optional[dict]
            包含y和z坐标范围的字典
        """
        if self.grid_data is None:
            return None
            
        return {
            'y_min': self.grid_data['y'].min(),
            'y_max': self.grid_data['y'].max(),
            'z_min': self.grid_data['z'].min(),
            'z_max': self.grid_data['z'].max(),
            'y_unique_count': self.grid_data['y'].nunique(),
            'z_unique_count': self.grid_data['z'].nunique()
        }
    
    def get_grid_info(self) -> dict:
        """
        获取网格信息
        
        Returns
        -------
        dict
            网格信息字典
        """
        if self._grid_array is None:
            return {
                'loaded': False,
                'rows': 0,
                'cols': 0,
                'total_points': 0,
                'valid_points': 0
            }
            
        valid_count = len(self.get_valid_positions())
        ranges = self.get_yz_ranges()
        
        info = {
            'loaded': True,
            'rows': self.rows,
            'cols': self.cols,
            'total_points': len(self.grid_data) if self.grid_data is not None else 0,
            'valid_points': valid_count,
            'grid_shape': self._grid_array.shape
        }
        
        if ranges:
            info.update(ranges)
            
        return info
    
    def __str__(self) -> str:
        """
        字符串表示
        """
        info = self.get_grid_info()
        if info['loaded']:
            return (f"TestGrid({info['rows']}×{info['cols']}, "
                   f"{info['valid_points']}/{info['total_points']} valid points, "
                   f"YZ-coordinates)")
        else:
            return "TestGrid(not loaded)"
    
    def __repr__(self) -> str:
        return self.__str__()


if __name__ == '__main__':

    
    # 初始化配置
    project_manager = ProjectPathManager()
    config_manager = ConfigManager(_config_dir=project_manager.config_dir)
    
    # 创建测量网格
    test_grid = MeasurementGrid(project_manager=project_manager,
                                generation_config=config_manager.generation_config)
    
    # 加载网格数据
    if test_grid.load_from_file():
        print(f"网格信息: {test_grid}")
        print(f"详细信息: {test_grid.get_grid_info()}")
        
        # 测试获取位置
        position = test_grid.get_grid_position(0, 0)
        if position:
            print(f"位置 (0,0): Y={position[0]:.3f}, Z={position[1]:.3f}")
            
        # 显示前几个有效位置
        valid_positions = test_grid.get_valid_positions()[:5]
        print("前5个有效位置:")
        for row, col, y, z in valid_positions:
            print(f"  [{row},{col}]: Y={y:.3f}, Z={z:.3f}")
            
        # 显示坐标范围
        ranges = test_grid.get_yz_ranges()
        if ranges:
            print(f"Y坐标范围: {ranges['y_min']:.3f} ~ {ranges['y_max']:.3f}")
            print(f"Z坐标范围: {ranges['z_min']:.3f} ~ {ranges['z_max']:.3f}")
    else:
        print("加载网格数据失败")
