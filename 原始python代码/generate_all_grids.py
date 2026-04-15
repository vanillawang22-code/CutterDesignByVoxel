# -*- coding: utf-8 -*-
# @Time    : 2025/6/18 18:14
# Last Time Modified: 2026/03/22 11:06
# @Author  : Dipl.-Ing. Gefei Ren
# @Email   : gefeiren@hotmail.com
# @File    : generate_all_grids.py
# @Description: 循环生成所有网格区

import sys

import numpy as np

from src.facegear.face_gear_point_cloud import FaceGearPointCloudManager
from src.facegear.yz_grid import FaceGearYZGrid
from src.utils.cache_manager import CacheManager
from src.utils.ini_reader import ConfigManager
from src.utils.involute_class import Involute
from src.utils.path_manager import ProjectPathManager
from src.facegear.measurement_grid import MeasurementGrid


if __name__ == '__main__':
    project_manager = ProjectPathManager()
    # 将项目根目录加入目录列表
    sys.path.append(str(project_manager.root_dir))
    config_manager = ConfigManager(_config_dir=project_manager.config_dir)
    inv = Involute(_config_manager=config_manager)
    config_manager.generation_config.parameters_completion(involute_params=inv.export_properties_dict())
    cache_manager = CacheManager(project_manager=project_manager)
    facegear_point_cloud_manager = FaceGearPointCloudManager(generation_config=config_manager.generation_config,
                                                             inv=inv, cache_manager=cache_manager)
    # facegear_point_cloud_manager.generate_point_cloud_single_flank(if_cache=True)
    facegear_point_cloud_manager.rebuild_from_cache()

    # 创建测量网格
    test_grid = MeasurementGrid(project_manager=project_manager,
                                generation_config=config_manager.generation_config)

    # x_arr = np.linspace(0, 8, 3)
    # y_arr = np.linspace(0, 4, 3)
    for x in [0]:
        for y in [0]:
            # 将浮点数转换为整数索引
            row_idx = int(x)
            col_idx = int(y)
            target_point = test_grid.get_grid_position(row_idx, col_idx)
            grid = FaceGearYZGrid(raw_data=facegear_point_cloud_manager.point_cloud_df,
                                  data_info=facegear_point_cloud_manager.info,
                                  generation_config=config_manager.generation_config, inv=inv,
                                  cache_manager=cache_manager, grid_spacing=0.0005)
            grid.generate_grid(center_point=target_point, if_cache=True)
