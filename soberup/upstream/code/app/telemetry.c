#include "zf_common_headfile.h"
extern int left_speed, right_speed, actual_left_speed, actual_right_speed;
void send_speed_to_pc(void)
{
    // 格式: 三叉编号,目标速度左,目标速度右,实际速度左,实际速度右,路径偏差\r\n
    char send_buf[80];

    sprintf(send_buf, "%d,%d,%d,%d,%d,%d\r\n",
            car_state == normal ? 0 : fork_num,
            left_speed, right_speed,
            actual_left_speed, actual_right_speed,
            return_error()
          );

    wireless_uart_send_string(send_buf);
}
