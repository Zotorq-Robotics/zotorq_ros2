Header header

float32[4] quaternion    # 四元数数据（0->w，1->x，2->y，3->z）。
float32[3] gyroscope     # 角速度数据（0->x，1->y，2->z）。
float32[3] accelerometer # 加速度数据（0->x，1->y，2->z）。
float32[3] rpy           # 欧拉角数据（0->roll，1->pitch，2->yaw）。
int16 temperature        # 温度数据