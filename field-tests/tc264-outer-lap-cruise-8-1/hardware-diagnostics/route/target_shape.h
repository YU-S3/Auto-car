/* Ordinary drive commands are forward mrps. Advance both setpoints by the
   same fraction of their requested changes, so both start steering in this
   tick even if the inside wheel needs substantially more braking. */
static void shape_wheel_targets(int goal[2],const int last[2],int dt,int follow,
                               RouteView v,int yaw,int *settle_ms){
    if(!(goal[0] || goal[1]))return; /* stop and stale-sensor gates bypass shaping */
    int offset=magnitude_i(v.near_x-STRAIGHT_CENTRE_X),ahead=magnitude_i(v.far_x-STRAIGHT_CENTRE_X);
    if(!follow)*settle_ms=180;
    else if(cruise_stripe(v) && offset<=14 && ahead<=14){
        /* Fresh measured through-line. Do not re-latch the 3 rev/s cap on
           every gyro correction. The common slew below still applies. */
        *settle_ms=0;
    }else if(v.valid!=1 || v.support<35 || offset>=18 || ahead>=18 || magnitude_i(yaw)>=9000)*settle_ms=300;
    else if(*settle_ms){
        if(offset<=10 && ahead<=10 && v.support>=45 && magnitude_i(yaw)<=4000)
            *settle_ms=bound(*settle_ms-bound(dt,1,12),0,300);
        else *settle_ms=300;
    }
    int pair_limit=(offset>=18 || ahead>=18)?4200:6000;
    if(follow && *settle_ms && goal[0]+goal[1]>pair_limit){
        /* Preserve the requested wheel difference up to the forward-only
           limit. A far off-centre handoff keeps the mean at 2.1 wheel rev/s. */
        goal[0]=bound((pair_limit+goal[0]-goal[1])/2,0,pair_limit);
        goal[1]=pair_limit-goal[0];
    }
    int left=goal[0]-last[0],right=goal[1]-last[1];
    /* Common time-to-target in ms. Ceiling division keeps each wheel within
       +6/-16 rev/s^2. A late update cannot spend a backlog in one step. */
    int rise=left>right?left:right,fall=left<right?-left:-right;
    int up_ms=(rise+5)/6,down_ms=(fall+15)/16;
    int span=up_ms>down_ms?up_ms:down_ms;
    int elapsed=bound(dt,1,12);
    if(span>elapsed){
        goal[0]=last[0]+left*elapsed/span;
        goal[1]=last[1]+right*elapsed/span;
    }
}
