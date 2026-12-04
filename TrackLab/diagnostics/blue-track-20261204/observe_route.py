"""Observe frame-time pose and corner lock in temporary C build copies."""
def observe_sources(original,tmp,project):
    tree,default,guard=original(tmp,project)
    p=tree/'app/vehicle_app.c'
    code=p.read_text(encoding='utf8')
    anchor='    route_plan_submit_photo(&v->plan, &obs);'
    add=r'''    static FILE *f;
    if(!f){f=fopen("truth-vision.csv","w");if(!f)exit(2);
      fputs("ms,obs_ms,exit_ms,seq,step,phase,lock_seq,lock_x,lock_y,x,y,h,cy,cx,ports,strong,jx,jy,range,view_valid,view_rows,near_left,near_range,far_left,far_range,near_rows,far_rows,axis,far_ok,near_ok,expose_unc\n",f);}
    fprintf(f,"%u,%u,%u,%u,%d,%d,%u,%.5f,%.5f,%.5f,%.5f,%d,%d,%d,%d,%d,%.5f,%.5f,%d,%d,%d,%.4f,%d,%.4f,%d,%u,%u,%u,%d,%d,%u\n",
      now,pkt->observed_ms,pkt->exit_observed_ms,obs.frame_seq,v->plan.step_idx,v->photo_phase,
      v->photo_corner_sequence,v->photo_corner_x,v->photo_corner_y,pose.x_mm,pose.y_mm,pose.heading_mdeg,
      obs.junction.cy,obs.junction.cx,obs.junction.ports,obs.junction_strong,obs.junction_x_mm,obs.junction_y_mm,obs.junction_range_mm,
      pkt->view.valid,pkt->view.support,photo_left_mm(98,pkt->view.near_x),vision_ground_range_mm(98),
      photo_left_mm(58,pkt->exit_stripe.far_x),vision_ground_range_mm(58),pkt->exit_stripe.near_support,pkt->exit_stripe.far_support,
      pkt->exit_stripe.global_axis,obs.exit_far,obs.exit_near,obs.uncertainty_ms);
'''
    assert code.count(anchor)==1
    p.write_text(code.replace(anchor,add+anchor),encoding='utf8')
    f=tree/'track_lab_board.c';s=f.read_text(encoding='utf8')
    a='    if (vehicle.frame_sequence != last_frame || r->phase != last_drive_phase ||'
    ins=r'''    static FILE *pf;static unsigned tick;
    if(!pf){pf=fopen("truth-pose.csv","w");if(!pf)exit(2);fputs("ms,step,phase,lock_seq,lock_x,lock_y,x,y,h\n",pf);}
    if(vehicle.last_tick!=tick){tick=vehicle.last_tick;fprintf(pf,"%u,%d,%d,%u,%.5f,%.5f,%.5f,%.5f,%d\n",
       tick,vehicle.plan.step_idx,photo->phase,vehicle.photo_corner_sequence,vehicle.photo_corner_x,vehicle.photo_corner_y,vehicle.photo_poses.x_mm,vehicle.photo_poses.y_mm,r->heading_mdeg);}
'''
    assert s.count(a)==1
    f.write_text(s.replace(a,ins+a),encoding='utf8')
    return tree,default,guard
