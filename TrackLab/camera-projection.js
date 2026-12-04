"use strict";

// Same ground plane, principal point and row rays as plant.py's FloorCamera.
// The embedded grayscale PNG permits pixel sampling even when opened via file://.
function replayCamera(cfg, floorURI, onReady) {
  const width=96, height=120;
  const [ox,oy]=cfg.origin_px||[32,32],[sx,sy]=cfg.span_px||[1300,470];
  const output=document.createElement("canvas");
  output.width=width; output.height=height;
  const target=output.getContext("2d"), pixels=target.createImageData(width,height);
  const forward=new Float64Array(height), scale=new Float64Array(height);
  const cameraHeight=cfg.camera_height_m;
  const nearAngle=Math.atan2(cameraHeight,cfg.camera_near_m);
  const tilt=(nearAngle+Math.atan2(cameraHeight,cfg.camera_far_m))/2;
  const offset=cfg.camera_forward_offset_m || 0;
  const knots=cfg.camera_row_calibration;
  let interval=0;
  for(let row=0;row<height;row++){
    let rayRow=row;
    if(knots) {
      while(interval<knots.length-2 && row>knots[interval+1][0]) interval++;
      const [a,da]=knots[interval], [b,db]=knots[interval+1];
      const t=Math.max(0,Math.min(1,(row-a)/(b-a)));
      rayRow+=da+(db-da)*t;
    }
    const v=Math.tan(nearAngle-tilt)*(2*rayRow/(height-1)-1);
    const z=cameraHeight/(Math.sin(tilt)+v*Math.cos(tilt));
    forward[row]=offset+z*(Math.cos(tilt)-v*Math.sin(tilt));
    scale[row]=z*cfg.camera_half_fov_tan/48;
  }
  let terrain=null,previousX,previousY,previousHeading;
  const texture=new Image();
  texture.onload=()=>{
    const buffer=document.createElement("canvas");
    buffer.width=texture.naturalWidth;buffer.height=texture.naturalHeight;
    const ctx=buffer.getContext("2d");
    ctx.drawImage(texture,0,0);
    terrain=ctx.getImageData(0,0,buffer.width,buffer.height);
    onReady();
  };
  if(floorURI)texture.src=floorURI;
  return function render(pose){
    if(!terrain||!pose||![pose.x,pose.y,pose.h].every(Number.isFinite))return null;
    if(previousX===pose.x&&previousY===pose.y&&previousHeading===pose.h)return output;
    const co=Math.cos(pose.h),si=Math.sin(pose.h);
    for(let y=0;y<height;y++){
      const groundX=pose.x+co*forward[y],groundY=pose.y+si*forward[y];
      for(let x=0;x<width;x++){
        const side=(x-cfg.camera_centre)*scale[y];
        const u=Math.round(ox+(groundX-si*side)*sx/cfg.span_x_m);
        const v=Math.round(oy+(groundY+co*side)*sy/cfg.span_y_m);
        const value=u>=0&&u<terrain.width&&v>=0&&v<terrain.height
          ?terrain.data[4*(v*terrain.width+u)]:24;
        const i=4*(y*width+x);
        pixels.data[i]=pixels.data[i+1]=pixels.data[i+2]=value;
        pixels.data[i+3]=255;
      }
    }
    previousX=pose.x;previousY=pose.y;previousHeading=pose.h;
    target.putImageData(pixels,0,0);
    return output;
  };
}
