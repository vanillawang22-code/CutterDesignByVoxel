# -*- coding: utf-8 -*-
# @Time    : 2024/10/30-下午2:09
# Last Time Modified: 2026/03/22 11:06
# @Author  : Dipl.-Ing. Gefei Ren
# @Email   : gefeiren@hotmail.com
# @File    : face_gear_solver.py
# @Description: 面齿轮齿面点位求解器

from math import acos, sin, cos, sqrt
from typing import Optional, Dict, Any
import numpy as np

from src.utils.coordinate_transformer import Transformer
from src.utils.ini_reader import GenerationConfig
from src.utils.involute_class import Involute


def face_gear_solver(
    *, 
    u_s: float, 
    z_coord: float, 
    generation_config: GenerationConfig, 
    inv: Involute
) -> Optional[Dict[str, Any]]:
    """
    Calculate face gear surface points based on shaper cutter geometry, excluding transition zone.

    Parameters
    ----------
    u_s : float
        Coordinate in shaper cutter system (us).
    z_coord : float
        Z-coordinate in face gear system.
    generation_config : GenerationConfig
        Configuration object containing generation parameters.
    inv : Involute
        Involute geometry object.

    Returns
    -------
    dict or None
        Dictionary containing point data {'x', 'y', 'z', 'us', 'phi', 'theta', 'zone'} 
        if valid, else None.
    """
    # Read critical parameters
    # Note: Ensure generation_config has these attributes. 
    # If not present in GenerationConfig class definition, they might be injected dynamically.
    r_min = getattr(generation_config, 'r_min', 0.0)
    r_max = getattr(generation_config, 'r_max', float('inf'))
    i = getattr(generation_config, 'i', 1.0)
    rbs = getattr(generation_config, 'rbs', 1.0)
    theta_ras = getattr(generation_config, 'theta_ras', 0.0)
    theta0 = getattr(generation_config, 'theta0', 0.0)
    
    # Calculation
    try:
        # Avoid math domain error for acos
        val = rbs * i / u_s
        if not (-1 <= val <= 1):
            return None
            
        phi_sum = acos(val)
        
        # Check for division by zero
        denom = sin(phi_sum) * rbs
        if abs(denom) < 1e-9:
            return None
            
        theta_k = -(z_coord + rbs * cos(phi_sum)) / denom
        
        if theta_k <= theta_ras:
            phi = phi_sum - theta_k - theta0
            x_s, y_s = inv.coordinate_calculator(theta_ks=theta_k)
            
            transformer_s_to_2 = Transformer(generation_config=generation_config)
            transformer_s_to_2.generate_transformer_s_to_f(phi_s=phi)
            
            coord_in_2 = transformer_s_to_2.transform_point(point=np.array([x_s, y_s, u_s]))
            
            radius = sqrt(coord_in_2[0] ** 2 + coord_in_2[1] ** 2)
            
            if r_min < radius < r_max:
                return {
                    "x": coord_in_2[0], 
                    "y": coord_in_2[1], 
                    "z": coord_in_2[2], 
                    'us': u_s, 
                    'phi': phi, 
                    'theta': theta_k,
                    'zone': 'Zone 1'
                }
            else:
                return None
        else:
            return None
    except Exception:
        return None


if __name__ == "__main__":
    pass
