uint8 MOVE=0
uint8 ZERO=1
uint8 ENABLE=2
uint8 DISABLE=3
uint8 CLEAR=4
uint8 SET_CURRENT_THRESHOLD=5
uint8 TORQUE_GRIP=6
uint8 TORQUE_EXPAND=7
# TORQUE_GRIP/TORQUE_EXPAND: allow unconfirmed completion while retaining holding torque until release.
bool allow_empty
uint8 action
# MOVE uses a position target. Torque commands retain this as diagnostic metadata only.
float64 position_m
# SET_CURRENT_THRESHOLD: finite positive amperes.
float64 current_threshold_a
