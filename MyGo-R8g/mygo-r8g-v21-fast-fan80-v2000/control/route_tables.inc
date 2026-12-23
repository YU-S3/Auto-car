/* ==================== 默认外圈 4 弯路线表 ==================== */
/* 外圈无场地里程先验 (dist_mm = 0)，依次执行 4 次左直角拐弯并在第 5 步停车。 */
const RouteStep MYGO_OUTER_LAP_PLAN[5] = {
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0,  90000, 0, 0 },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0, 270000, 0, 0 },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0,      0, 0, 0 },
    { ROUTE_STOP, 0,                     SEG_NONE, 0, 0, 0,      0, 0, 0 }
};

/* Six-corner survey. v15 uses distance windows on turns and through junctions. */
const RouteStep MYGO_SURVEY_6CORNER_PLAN[MYGO_SURVEY_6CORNER_STEP_COUNT] = {
       /* 01 右转·朝北：底边首个向上支路（起点距左下角实测 ~170 cm） */
       { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,           SEG_NONE,  820, 0, 0, 270000, 0, PORT_LEFT },
       /* 02 右转·朝东：左内框上角 */
       { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,           SEG_NONE,  840, 0, 0, 180000, 0, PORT_UP   },
       /* 03 直穿·朝东：内框右侧有支路三岔（保留参考距防漏检卡步） */
       { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_RIGHT, SEG_NONE,  430, 0, 0, 180000, 0, PORT_LEFT },
       /* 04 左转·朝北：横线尽头丁字口（弯前有电源符号） */
       { ROUTE_LEFT,     PORT_DOWN | PORT_LEFT,            SEG_NONE,  750, 0, 0, 270000, 0, PORT_UP   },
       /* 05 右转·朝东：上边线中央丁字口 */
       { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,           SEG_NONE, 1025, 0, 0, 180000, 0, PORT_UP   },
       /* 06 直穿·朝东：上边线中段向右支路三岔（参考距 ~1480 mm） */
       { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_RIGHT, SEG_NONE, 1480, 0, 0, 180000, 0, PORT_LEFT },
       /* 07 右转·朝南：右上外角（弯前有电感） */
       { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,           SEG_NONE,  890, 0, 0,  90000, 0, PORT_UP   },
       /* 08 直穿·朝南：右边线中段向右支路三岔（参考距 ~835 mm，防提前右转进内圈） */
       { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_RIGHT, SEG_NONE,  835, 0, 0,  90000, 0, PORT_LEFT },
       /* 09 右转·朝西：右下外角（弯前有灯泡） */
       { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,           SEG_NONE,  990, 0, 0,      0, 0, PORT_UP   },
       /* 10 停车·朝西：回到轴心起点（按实测起点 170 cm 修正兜底距为 2790 mm） */
       { ROUTE_STOP,     0,                                SEG_NONE, 2790, 0, 0,      0, 0, 0         }
   };

/* 蓝底外圈逆时针，按 R6/R8 实测板端里程校准（标准起点向西，四次左转回起点）。 */
const RouteStep MYGO_OUTER_CCW_PLAN[5] = {
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 1740, 0, 0,  90000, 0, PORT_UP },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 1940, 0, 0, 180000, 0, PORT_UP },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 4545, 0, 0, 270000, 0, PORT_UP },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 1920, 0, 0,      0, 0, PORT_UP },
    { ROUTE_STOP, 0,                     SEG_NONE, 2760, 0, 0,      0, 0, 0 }
};

/* 蓝底外圈顺时针，按 R7/R8 实测板端里程校准（同一起点向东，四次右转回起点）。 */
const RouteStep MYGO_OUTER_CW_PLAN[5] = {
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 2770, 0, 0, 270000, 0, PORT_UP },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 1900, 0, 0, 180000, 0, PORT_UP },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 4550, 0, 0,  90000, 0, PORT_UP },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 1900, 0, 0,      0, 0, PORT_UP },
    { ROUTE_STOP,  0,                      SEG_NONE, 1740, 0, 0,      0, 0, 0 }
};

/* 24 路标照片路线表：22 次转向、1 次显式直穿和 1 次终点停车。 */
const RouteStep MYGO_NUMBERED_PHOTO_PLAN[MYGO_NUMBERED_PHOTO_STEP_COUNT] = {
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 1633, 0, 0,  90000, 0, PORT_UP },
    /* 左上弯后直穿第一个左侧三岔，保持向南航向。 */
    { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_LEFT, SEG_NONE, 640, 0, 0, 90000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 1225, 0, 0, 180000, 0, PORT_UP },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 830, 0, 0, 270000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 800, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 1210, 0, 0, 270000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 476, 0, 0,      0, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 1592, 0, 0,  90000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 1065, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 904, 0, 0, 270000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 589, 0, 0, 180000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 689, 0, 0,  90000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 800, 0, 0, 180000, 0, PORT_UP },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 461, 0, 0, 270000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 545, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 426, 0, 0, 270000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 540, 0, 0, 180000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 880, 0, 0,  90000, 0, PORT_UP },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 540, 0, 0,      0, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 795, 0, 0,  90000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 545, 0, 0, 180000, 0, PORT_UP },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 1177, 0, 0, 270000, 0, PORT_UP },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 1865, 0, 0,      0, 0, PORT_UP },
    /* 实测末弯弯心 (4189, 0) 至终点中心 (1633, 0) 直距 2556 mm；
     * 照片控制器自观测弯心沿出弯方向投影计量末段停车距离。 */
    { ROUTE_STOP,  0,                      SEG_NONE, 2556, 0, 0,   0, 0, 0 }
};

/* Mode 4: V21 segment estimates in mm, starting north 1500 mm before T01.
 * Comments show cumulative reference distances, not absolute coordinates. */
const RouteStep MYGO_FINAL_28CORNER_PLAN[MYGO_FINAL_28CORNER_STEP_COUNT] = {
    /* 01 T01         N>E  1500 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 1500, 0, 0, 270000, 0, PORT_LEFT | PORT_UP },
    /* 02 T-R 1-2     E>E  2553 mm */ { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_RIGHT,                SEG_NONE, 1053, 0, 0, 270000, 0, PORT_LEFT },
    /* 03 T02         E>S  4041 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 1488, 0, 0, 180000, 0, PORT_LEFT },
    /* 04 T03         S>W  5941 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 1900, 0, 0,  90000, 0, PORT_UP },
    /* 05 T04         W>S  7411 mm */ { ROUTE_LEFT,     PORT_DOWN | PORT_LEFT,                           SEG_NONE, 1470, 0, 0, 180000, 0, 0 },
    /* 06 T05         S>E  8655 mm */ { ROUTE_LEFT,     PORT_DOWN | PORT_LEFT,                           SEG_NONE, 1244, 0, 0, 270000, 0, PORT_UP | PORT_RIGHT },
    /* 07 T-R 5-6     E>E  9347 mm */ { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_RIGHT,                SEG_NONE,  692, 0, 0, 270000, 0, PORT_LEFT },
    /* 08 T06         E>N 10605 mm */ { ROUTE_LEFT,     PORT_DOWN | PORT_LEFT,                           SEG_NONE, 1258, 0, 0,      0, 0, PORT_UP | PORT_RIGHT },
    /* 09 T07         N>E 11847 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 1242, 0, 0, 270000, 0, PORT_UP },
    /* 10 T08         E>N 12635 mm */ { ROUTE_LEFT,     PORT_DOWN | PORT_LEFT,                           SEG_NONE,  788, 0, 0,      0, 0, PORT_RIGHT },
    /* 11 T09         N>E 14450 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 1815, 0, 0, 270000, 0, PORT_UP },
    /* 12 T-R 09-10a  E>E 15560 mm */ { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_RIGHT,                SEG_NONE, 1110, 0, 0, 270000, 0, PORT_LEFT },
    /* 13 T-R 09-10b  E>E 17870 mm */ { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_RIGHT,                SEG_NONE, 2310, 0, 0, 270000, 0, PORT_LEFT },
    /* 14 T10         E>S 19578 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 1708, 0, 0, 180000, 0, PORT_LEFT | PORT_UP },
    /* 15 T-R 10-11   S>S 23754 mm */ { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_RIGHT,                SEG_NONE, 4176, 0, 0, 180000, 0, PORT_LEFT },
    /* 16 T11         S>W 24521 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE,  767, 0, 0,  90000, 0, PORT_LEFT | PORT_UP },
    /* 17 T12         W>N 28440 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 3919, 0, 0,      0, 0, PORT_LEFT },
    /* 18 T-R 12-13   N>N 29178 mm */ { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_RIGHT,                SEG_NONE,  738, 0, 0,      0, 0, PORT_LEFT },
    /* 19 T13         N>E 30810 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 1632, 0, 0, 270000, 0, PORT_LEFT },
    /* 20 T-L 13-14   E>E 32138 mm */ { ROUTE_STRAIGHT, PORT_DOWN | PORT_LEFT | PORT_UP,                 SEG_NONE, 1328, 0, 0, 270000, 0, PORT_RIGHT },
    /* 21 T14         E>N 33078 mm */ { ROUTE_LEFT,     PORT_DOWN | PORT_LEFT,                           SEG_NONE,  940, 0, 0,      0, 0, PORT_UP | PORT_RIGHT },
    /* 22 X 14-15     N>N 35249 mm */ { ROUTE_STRAIGHT, PORT_DOWN | PORT_LEFT | PORT_UP | PORT_RIGHT,    SEG_NONE, 2171, 0, 0,      0, 0, 0 },
    /* 23 T15         N>W 35683 mm */ { ROUTE_LEFT,     PORT_DOWN | PORT_LEFT,                           SEG_NONE,  434, 0, 0,  90000, 0, PORT_UP },
    /* 24 T16         W>S 37887 mm */ { ROUTE_LEFT,     PORT_DOWN | PORT_LEFT,                           SEG_NONE, 2204, 0, 0, 180000, 0, PORT_RIGHT },
    /* 25 T-R 16-17   S>S 39718 mm */ { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_RIGHT,                SEG_NONE, 1831, 0, 0, 180000, 0, PORT_LEFT },
    /* 26 T17         S>E 40491 mm */ { ROUTE_LEFT,     PORT_DOWN | PORT_LEFT,                           SEG_NONE,  773, 0, 0, 270000, 0, PORT_RIGHT },
    /* 27 T18         E>N 41781 mm */ { ROUTE_LEFT,     PORT_DOWN | PORT_LEFT,                           SEG_NONE, 1290, 0, 0,      0, 0, PORT_RIGHT },
    /* 28 T19         N>E 43953 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 2172, 0, 0, 270000, 0, PORT_LEFT | PORT_UP },
    /* 29 X 19-20     E>E 44912 mm */ { ROUTE_STRAIGHT, PORT_DOWN | PORT_LEFT | PORT_UP | PORT_RIGHT,    SEG_NONE,  959, 0, 0, 270000, 0, 0 },
    /* 30 T20         E>S 45699 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE,  787, 0, 0, 180000, 0, PORT_LEFT | PORT_UP },
    /* 31 T21         S>W 49483 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 3784, 0, 0,  90000, 0, PORT_UP },
    /* 32 T22         W>S 52553 mm */ { ROUTE_LEFT,     PORT_DOWN | PORT_LEFT,                           SEG_NONE, 3070, 0, 0, 180000, 0, PORT_UP },
    /* 33 T23         S>W 53289 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE,  736, 0, 0,  90000, 0, PORT_UP },
    /* 34 T-R 23-24   W>W 56413 mm */ { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_RIGHT,                SEG_NONE, 3124, 0, 0,  90000, 0, PORT_LEFT },
    /* 35 T24         W>N 58177 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 1764, 0, 0,      0, 0, PORT_LEFT | PORT_UP },
    /* 36 T25         N>E 59377 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 1200, 0, 0, 270000, 0, PORT_LEFT },
    /* 37 T26         E>S 61142 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 1765, 0, 0, 180000, 0, PORT_UP },
    /* 38 T27         S>W 62329 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 1187, 0, 0,  90000, 0, PORT_UP },
    /* 39 T28         W>N 64095 mm */ { ROUTE_RIGHT,    PORT_DOWN | PORT_RIGHT,                          SEG_NONE, 1766, 0, 0,      0, 0, PORT_LEFT | PORT_UP },
    /* 40 T-R 28-Sa   N>N 65293 mm */ { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_RIGHT,                SEG_NONE, 1198, 0, 0,      0, 0, PORT_LEFT },
    /* 41 T-R 28-Sb   N>N 67164 mm */ { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_RIGHT,                SEG_NONE, 1871, 0, 0,      0, 0, PORT_LEFT },
    /* 42 S           N>N 68364 mm */ { ROUTE_STOP,     0,                                               SEG_NONE, 1200, 0, 0,      0, 0, 0 },
};
