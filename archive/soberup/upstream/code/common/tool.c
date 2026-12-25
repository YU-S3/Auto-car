/**************************************************************
 * 文件名:  tool.c
 * 创建时间: 2026年2月19日  下午9:55:57
 * 说明: 通用工具函数、PID算法、滤波、图像显示等
 * 2026.4.7 适配IPS114屏幕
 **************************************************************/
//#include "zf_common_headfile.h"
#include "tool.h"


#include "zf_device_ips114.h"   // 包含 IPS114 屏幕

extern float GZ;  // MahonyAHRS 中已低通滤波的 Z 轴角速度 (DPS)

// 全局时间步进，用于PID运算周期


/**************************************************************
 * 函数: 显示红色像素点
 * 参数: x/y - 像素坐标
 * 说明: 自动裁剪范围防止越界
 **************************************************************/
void show_point_red(int x, int y)
{
    if (x > 0 && x < MT9V03X_W && y > 0 && y < MT9V03X_H)
    {
        ips114_draw_point((uint16)x, (uint16)y, RGB565_RED);
    }
}

/**************************************************************
 * 函数: 显示蓝色像素点
 * 参数: x/y - 像素坐标
 **************************************************************/
void show_point_blue(int x, int y)
{
    if (x > 0 && x < MT9V03X_W && y > 0 && y < MT9V03X_H)
    {
        ips114_draw_point((uint16)x, (uint16)y, RGB565_BLUE);
    }
}

/**************************************************************
 * 函数: 显示黄色像素点
 * 参数: x/y - 像素坐标
 **************************************************************/
void show_point_yellow(int x, int y)
{
    if (x > 0 && x < MT9V03X_W && y > 0 && y < MT9V03X_H)
    {
        ips114_draw_point((uint16)x, (uint16)y, RGB565_YELLOW);
    }
}

/**************************************************************
 * 函数: 绘制十字准星
 * 参数: x/y - 像素坐标
 **************************************************************/
void show_point(int x, int y)
{
    // 入参已缩放至显示区 (135×86), 非相机尺寸, 用显示区做边界检查
    if (x > 10 && x < 135 - 10 && y > 10 && y < 86 - 10)
    {
        for(int i=-1;i<2;i++){
        ips114_draw_line((uint16)x-10, (uint16)y+i,(uint16)x+10, (uint16)y+i,RGB565_RED);
        ips114_draw_line((uint16)x+i, (uint16)y-10,(uint16)x+i, (uint16)y+10,RGB565_RED);
        }
    }
}

float angle_difference(float angle1, float angle2) {
    // 计算直接差值
    float diff = fabs(angle1 - angle2);

    // 如果差值超过180度，取360-差值为最小角度差
    if (diff > 180.0) {
        diff = 360.0 - diff;
    }

    return diff;
}
const char* int_to_str(int value) {

    static char buffer[12];

    int len = snprintf(buffer, sizeof(buffer), "%d", value);

    if (len < 0 || len >= sizeof(buffer)) {
        return "ERR";
    }

    return buffer;
}
//-------------------------------------------------------------------------------------------------------------------
//  函数名称      发送两个整数到无线串口
//  返回值       void
//  参数说明      a 第一个整数值
//              b 第二个整数值
//  使用示例      sent_two_int(current_error, pwm_output);
//  发送格式      "a,b\n"
//-------------------------------------------------------------------------------------------------------------------
void sent_two_int(int a,int b){
    wireless_uart_send_string(int_to_str(a));
    wireless_uart_send_string(",");
    wireless_uart_send_string(int_to_str(b));
    wireless_uart_send_string("\n");
}
