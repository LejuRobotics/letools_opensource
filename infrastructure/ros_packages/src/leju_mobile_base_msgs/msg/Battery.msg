# Robot battery information

Header header

# Battery voltage (V)
float32 voltage

# Battery current (A)
float32 current

# Battery charge percentage (0-100)
float32 percentage

# Battery temperature (Celsius)
float32 temperature

# Battery status（过程态）：优先级 2 > 1 > 3；无可用输入为 0
# 联合判定：PSE charge_task_state==2 退出窗；==1 或硬件充电为 1；否则 3
# 电量充裕请看 percentage，勿再依赖 STATUS_FULL
uint8 STATUS_UNKNOWN = 0
uint8 STATUS_CHARGING = 1    # 充电
uint8 STATUS_DISCHARGING = 2 # 退出充电过程
uint8 STATUS_NOT_CHARGING = 3 # 完成退出充电 / 未充电
uint8 STATUS_FULL = 4         # 废弃：勿再发布；电量看 percentage
uint8 status

# Estimated remaining time (seconds)
# -1 if unknown
int32 time_remaining

# Battery health (0-100)
uint8 health
