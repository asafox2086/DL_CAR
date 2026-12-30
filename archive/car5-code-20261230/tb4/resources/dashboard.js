const el=id=>document.getElementById(id);
el('address').textContent=location.host;
let camera=null,map=null;
let mapMeta=null, corners=[];
el('clearMapPoints').addEventListener('click',()=>{
 corners=[];
 el('mapPoints').textContent='';
});
el('map').addEventListener('click',event=>{
 if(!mapMeta)return;
 const rect=event.currentTarget.getBoundingClientRect();
 if(!rect.width||!rect.height)return;
 const {x,y,width,height,scale,yaw}=mapMeta;
 const u=(event.clientX-rect.left)/rect.width*width*scale;
 const v=(1-(event.clientY-rect.top)/rect.height)*height*scale;
 const c=Math.cos(yaw),s=Math.sin(yaw);
 if(corners.length===4)corners=[];
 corners.push((x+c*u-s*v).toFixed(3),(y+s*u+c*v).toFixed(3));
 el('mapPoints').textContent=corners.join(' ');
});
function draw(scan){
 const c=el('scan'),ctx=c.getContext('2d'),x=c.width/2,y=c.height/2,scale=42;
 ctx.clearRect(0,0,c.width,c.height);
 ctx.strokeStyle='#517079'; ctx.fillStyle='#a4c8c9';ctx.font='12px sans-serif';
 for(let m=1;m<=3;m++){ctx.beginPath();ctx.arc(x,y,m*scale,0,2*Math.PI);ctx.stroke();ctx.fillText(m+'m',x+4,y-scale*m+14);}
 ctx.fillStyle='#ddf1f1';ctx.fillRect(x-3,y-4,6,8);
 if(!scan)return;
 ctx.fillStyle='#63e6b9';
 for(const [a,b] of scan.points){ctx.fillRect(x-b*scale,y-a*scale,2,2);}
}
function update(s){
 el('connection').textContent='已连接车载网页';
 el('battery').textContent=s.battery?.percent==null?'电量未更新':s.battery.percent+'% · '+s.battery.charge+(s.battery.voltage==null?'':' · '+s.battery.voltage+' V');
 el('dock').textContent=s.dock?(s.dock.docked?'在充电座':'已离座'):'状态未更新';
 el('odom').textContent=s.odom?s.odom.linear+' m/s · '+s.odom.angular+' rad/s':'里程计未更新';
 const atlas=s.atlas;
 el('atlas').textContent=atlas?(atlas.status==='atlas_offline'?'Atlas 无响应':atlas.count==null?'识别状态未知':atlas.count+' 个目标 · '+(atlas.bottles??0)+' 个瓶子'+(atlas.latency_ms==null?'':' · NPU '+atlas.latency_ms+' ms')):'未收到识别消息';
 const annotated=atlas?.status==='ok'&&s.yolo_camera!=null;
 const frame=annotated?s.yolo_camera:s.camera;
 const key=frame==null?null:(annotated?'yolo:':'raw:')+frame;
 el('cameraNote').textContent=annotated?'YOLO 实时检测 · 黄色框为瓶子':frame==null?(s.dock?.docked?'在座期间相机可能休眠':'等待实时图像'):'实时相机画面 · 等待 YOLO 标注';
 el('camera').hidden=frame==null;
 if(key!=null&&camera!==key)el('camera').src=(annotated?'/api/yolo.jpg':'/api/camera.jpg')+'?v='+frame;
 camera=key;
 draw(s.scan);
 el('scanNote').textContent=s.scan?s.scan.points.length+' 个回波 · 最近 '+(s.scan.nearest??'—')+' m · '+(s.scan.frame==='base_link'?'车头朝上':s.scan.frame):'暂无新扫描';
 const revision=s.map?.revision??s.saved_map??null;
 mapMeta=s.map?.fresh?s.map.meta:null;
 const im=el('map');im.hidden=revision==null;
 if(revision!=null&&revision!==map)im.src=(s.map?'/api/map.png':'/api/saved.png')+'?v='+revision;
 map=revision;
 el('mapNote').textContent=s.map?(s.map.fresh?'SLAM 实时地图':'上次收到的地图 · 暂无更新'):(s.saved_map?'已保存地图 '+s.saved_map:'等待建图或保存地图');
 const dot=el('pose');dot.hidden=true;
 if(s.pose&&s.map){
  const m=s.map.meta,dx=s.pose.x-m.x,dy=s.pose.y-m.y,c=Math.cos(m.yaw),f=Math.sin(m.yaw);
  const x=(c*dx+f*dy)/m.scale/m.width,y=1-(-f*dx+c*dy)/m.scale/m.height;
  if(x>=0&&x<=1&&y>=0&&y<=1){dot.style.left=100*x+'%';dot.style.top=100*y+'%';dot.style.rotate=-(s.pose.yaw-m.yaw)+'rad';dot.hidden=false;}
 }
}
async function tick(){
 try{const r=await fetch('/api/status',{signal:AbortSignal.timeout(2750)});if(!r.ok)throw Error(r.status);update(await r.json());}
 catch{el('connection').textContent='连接中断，下面保留最后显示';}
 finally{setTimeout(tick,500);}
}
tick();

