#ifndef PROJECT_ANGLE_H
#define PROJECT_ANGLE_H

#include "zf_common_headfile.h"

/* 预瞄点 -> 目标舵机角度的纯跟踪换算。放在 IMAGE 层是因为它只吃鸟瞰坐标，
 * control 只负责把这里算好的角度交给舵机。 */

/* —— 下面是标定页实测出来的，不用改 —— */

/* 前轮摆正时的舵机角度 */
#define SERVO_ANGLE_MID       (97.5f)

/* 前轮打到机械死点时的舵机角度。实测向右 70 度、向左 125 度，相对中值左右各
 * 27.5 度。目标角夹在这两个数之间，顶不死舵机。
 * 注意这里是从小到大写的，clamp 靠的就是这个顺序。 */
#define SERVO_ANGLE_MIN_STEER (70.0f)     /* 向右打到底 */
#define SERVO_ANGLE_MAX_STEER (125.0f)    /* 向左打到底 */

/* 轴距：后轴中心到前轴中心 */
#define SERVO_WHEELBASE       (0.205f)

/* 舵机角度变化 / 前轮转角变化。实测舵机转 20 度时前轮转 30 度，左右两侧一致 */
#define SERVO_LINK_RATIO      (0.6667f)

/* 转向极性。前轮转角为正表示右转，而这台舵机右转是角度变小（97.5 -> 70），
 * 所以填 -1。上车轻轻点一下方向，转反了就改成 +1 */
#define SERVO_STEER_SIGN      (-1)

/* —— 下面是实测量 —— */

/* 纯跟踪输出增益。1.0 是理论值（圆弧恰好穿预瞄点），车已经在弯里时刚好够。
 * 实际车要"尽快进弯"而不只是"走完这条弧"，来不及转时往上加。
 * 1.2 时最大前轮转角从 22.9 度提到 27.5 度，仍在 41.25 度的机械行程内 */
#define STEER_GAIN            (1.2f)

/* 摄像头视野最底端那个地面点，到后轴中心的水平距离。纯跟踪的参考点是后轴中心，
 * 而 car_x/car_y 取的是视野最底端，所以纵向偏移要加上这一段。
 * 实测视野底端在前轴前方 18cm，前轴到后轴 20.5cm（镜头正下方就在前轴上），
 * 合计 38.5cm */
#define VIEW_BOTTOM_TO_REAR_AXLE (0.385f)

/* 主循环在 center_update() 之后调用一次 */
void angle_update(void);

/* 纯跟踪的中间量，调试显示用。x、y 单位米，wheel、target 单位度 */
float angle_get_aim_x(void);
float angle_get_aim_y(void);
float angle_get_wheel_angle(void);
float angle_get_target_angle(void);

#endif
