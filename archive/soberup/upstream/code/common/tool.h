#ifndef CODE_TOOL_H_
#define CODE_TOOL_H_

#include "zf_common_headfile.h"
void show_point_red(int x,int y);
void show_point_blue(int x,int y);
void show_point_yellow(int x,int y);
void show_point(int x,int y);

#include "controllers.h"

float angle_difference(float angle1, float angle2);

#define constrain(value, min, max) ((value) < (min) ? (min) : ((value) > (max) ? (max) : (value)))
#define max(a,b) a>b?a:b
#define min(a,b) a>b?b:a

// 整数转字符串
const char* int_to_str(int value);

// 无线发送两个整数
void sent_two_int(int a, int b);

#endif /* CODE_TOOL_H_ */
