/* ==================== 默认外圈 4 弯路线表 ==================== */
/* 外圈无场地里程先验 (dist_mm = 0)，依次执行 4 次左直角拐弯并在第 5 步停车。 */
const RouteStep MYGO_OUTER_LAP_PLAN[5] = {
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0,  90000, 0, 0 },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0, 270000, 0, 0 },
    { ROUTE_LEFT, PORT_DOWN | PORT_LEFT, SEG_NONE, 0, 0, 0,      0, 0, 0 },
    { ROUTE_STOP, 0,                     SEG_NONE, 0, 0, 0,      0, 0, 0 }
};

/* 24 路标照片路线表：22 次转向、1 次显式直穿和 1 次终点停车。 */
const RouteStep MYGO_NUMBERED_PHOTO_PLAN[MYGO_NUMBERED_PHOTO_STEP_COUNT] = {
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,  90000, 0, 0 },
    /* 左上弯后直穿第一个左侧三岔，保持向南航向。 */
    { ROUTE_STRAIGHT, PORT_DOWN | PORT_UP | PORT_LEFT, SEG_NONE, 0, 0, 0, 90000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 180000, 0, PORT_UP },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,      0, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,  90000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0,  90000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0,  90000, 0, 0 },
    { ROUTE_RIGHT, PORT_DOWN | PORT_RIGHT, SEG_NONE, 0, 0, 0,      0, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,  90000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 180000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0, 270000, 0, 0 },
    { ROUTE_LEFT,  PORT_DOWN | PORT_LEFT,  SEG_NONE, 0, 0, 0,      0, 0, PORT_UP },
    /* 实测末弯弯心 (4189, 0) 至终点中心 (1633, 0) 直距 2556 mm；
     * 照片控制器自观测弯心沿出弯方向投影计量末段停车距离。 */
    { ROUTE_STOP,  0,                      SEG_NONE, 2556, 0, 0,   0, 0, 0 }
};
