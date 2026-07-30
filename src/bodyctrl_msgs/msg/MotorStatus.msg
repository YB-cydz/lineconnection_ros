# 单个电机状态 — 对应真实机器人固件上报的电机数据
uint16 name        # 电机编号 (MotorName 枚举值)
float32 pos        # 当前位置 (rad)
float32 speed      # 当前速度 (rad/s)
float32 current    # 当前电流 (A)
float32 temperature # 温度 (°C)
uint32 error       # 错误码 (0=正常)
