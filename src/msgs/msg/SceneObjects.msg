# 场景物体位姿快照
# 用于 RL 观测：充电头、线缆、关键 site 的位姿
string[] names          # 物体/站点名称列表
float32[] positions     # 展平的位置数组 [x0,y0,z0, x1,y1,z1, ...]
float32[] orientations  # 展平的四元数数组 [x0,y0,z0,w0, x1,y1,z1,w1, ...]
