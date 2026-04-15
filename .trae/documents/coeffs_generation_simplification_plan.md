# `CoeffsGeneration.m` 精简计划

## 摘要
用户希望对 `CoeffsGeneration.m` 脚本进行精简，仅保留与“系数生成”模块（Phase 4）直接相关的逻辑及其必需的依赖参量，并删除所有多余的代码（如点云生成、多余的几何运动学参数、仿真离散化设置等）。

## 现状分析
当前的 `CoeffsGeneration.m` 包含四个阶段，其中包含了大量为后续面齿轮磨削和点云仿真准备的代码。经过分析，Phase 4（修形函数知识库生成）仅依赖于以下数据和参数：
1. **输入数据**：`worm.json` 配置文件、`theta_s` 工作面数据（`thta_s_set`）。
2. **几何参数**：基圆半径 `P.gear.rbs`（用于 `theta_s` 的非均匀离散化可视化，依赖于 `module`, `Ns`, `alphas`）。
3. **离散化参数**：`P.sim.m_theta`, `ratio`, `plot_flag` 以及生成的 `P.sim.theta_s_star_array`。
4. **输出路径**：系数保存目录 `P.Coeffs_save_folder` 和文件前缀 `P.Coeffs_BaseFileName`。
其余的齿面数据（`toothface`）、展成角数据（`phi_s`）、面齿轮及砂轮的冗余参数、时间离散、插值函数以及数据重采样设置均为多余内容，可被安全删除。

## 提议的更改
对 `d:\DayDayUp\Projects\CutterDesignByVoxel\CoeffsGeneration.m` 进行如下修改：

1. **阶段 1 (配置与数据加载)**：
   - **保留**：`worm.json` 和 `theta_s_workface` 数据的加载。
   - **保留**：`run_id` 及系数文件相关的保存路径（`P.save_folder`, `P.PythonData_save_folder`, `P.Coeffs_save_folder`, `P.Coeffs_BaseFileName`）。
   - **删除**：`toothface` 和 `phi_s` 数据的加载逻辑及相关变量（包括 `fg_y_max`, `fg_y_min`, `P.d1`, `P.d2`）。
   - **删除**：点云数据存储相关的文件夹路径（`P.PointCloud_save_folder`, `P.PointCloud_BaseFileName`）。

2. **阶段 2 (核心参数计算)**：
   - **保留**：仅保留 `P.gear.module`, `P.gear.Ns`, `P.gear.alphas`，以及基圆半径的计算 `P.gear.rbs`。
   - **删除**：其他所有的齿轮/面齿轮几何参数（`N2`, `Nw`, `ha`, `c`, `Ews`, `R_min`, `R_max`, `vd_root`, `vd_top` 等）。
   - **删除**：所有的运动学参数（`P.kin.*`）。
   - **删除**：与工艺过程相关的参数（`omega_w`, `v_lw` 等，仅保留在 Phase 4 中定义的 `k_normal_max`）。

3. **阶段 3 (仿真离散化设置)**：
   - **保留**：渐开线角 `theta_s` 离散化逻辑（`m_theta`, `ratio`, `plot_flag`, `theta_s_star_array`）。
   - **删除**：时间离散化、齿面插值函数 `Fz`、法向修形量离散化 `n_t`、砂轮径向位置离散化 `m_us`、砂轮展成角离散化 `m_phi`、面齿轮齿体生成角度离散化 `alpha_t`。
   - **删除**：所有的后处理与分析参数（`P.analysis.*` 及 `resample`）。
   - **删除**：被注释掉的 Creo/SolidWorks 模型生成代码。

4. **阶段 4 (修形函数知识库生成)**：
   - **保留**：全盘保留。该部分为核心生成逻辑，其所依赖的所有参数已在前三个阶段的精简后被完好保留。文件末尾对 `k_set` 的循环验证部分也一同保留以维持模块完整性。

## 假设与决策
- **决策**：原脚本中 `P.process.k_normal_max` 分别在 Phase 2（第108行）和 Phase 4（第189行）被定义了两次。精简时将只保留 Phase 4 中的定义，使其更加内聚。
- **决策**：末尾处通过 `cheb_model.evaluate` 计算 `k_set` 的循环虽然没有直接落盘保存 `k_set`，但它是系数验证的重要过程，视为“系数生成模块”的一部分并予以保留。
