'use strict';
const $ = id => document.getElementById(id);
const put = (id,text) => { $(id).textContent = text; };
const fmt = (n,d=2) => Number.isFinite(n) ? n.toFixed(d) : '—';
const tips = text => put('message',text);
const modes = {idle:'待机', lidar:'雷达', mapping:'建图中', navigation:'导航'};
const task = {tablet:'行驶',navigation:'导航',up:'上升',down:'下降',target:'定位升降'};
let key='', lease='', op='', seq=0, state={}, last=0, held=null, generation=0, online=false;
let polling=false, beating=false, starting=false, lastReason='';
function headers(){
  return {Authorization:'Bearer '+key,'X-Lease':lease,'Content-Type':'application/json'};
}
async function request(path,body,timeout=1800){
  const controller=new AbortController();
  const timer=setTimeout(()=>controller.abort(),timeout);
  try{
    const res=await fetch('/api/'+path,{method:body?'POST':'GET',headers:headers(),cache:'no-store',
      body:body?JSON.stringify(body):undefined,signal:controller.signal,keepalive:path==='release'||path==='stop'});
    const result=await res.json();
    if(!res.ok) throw Error(result.message||'接口异常');
    return result;
  }finally{clearTimeout(timer);}
}
function send(action,args={}){
  return request(action,{...args,lease,seq:++seq,at:state.clock+(performance.now()-last)/1000,
    session:state.lift?.session_id,epoch:state.epoch},['finish','discard','close'].includes(action)?21000:2300);
}
function clearMotion(){
  generation++;
  held?.button.classList.remove('held');
  $('knob').style.transform='';
  held=null;
  op='';
}
function stop(release=false){
  clearMotion();
  if(!lease){tips('此页面未接管，无法停止其他控制端');return;}
  send(release?'release':'stop').then(r=>tips(r.message||'停车请求已发出，请核对速度'))
    .catch(()=>tips('未收到停车回执，请检查实机并使用现场急停'));
  if(release) lease='';
}
function lost(reason){
  clearMotion();
  online=false; lease=''; state={};
  image=null; selection=null;
  render(); tips(reason);
}
async function poll(){
  if(!key||polling||document.hidden)return;
  polling=true;
  const before=lease, start=performance.now();
  try{
    const r=await request('state',null,1000);
    if(performance.now()-start>650) throw Error('状态延时过大');
    if(before!==lease)return;
    last=performance.now(); state=r; online=true;
    if(lease&&!r.mine){clearMotion();lease='';}
    if(op&&!starting&&r.op!==op&&start>issued)clearMotion();
    if(r.reason!==lastReason && r.reason)tips(r.reason);
    lastReason=r.reason;
    render(); loadMap();
  }catch(e){lost('状态中断 · '+e.message);}
  finally{polling=false;}
}
let issued=0;
async function heartbeat(){
  if(!lease||beating||document.hidden)return;
  if(!online||performance.now()-last>700){stop(true);return;}
  if(starting&&!op&&!state.pending)return;
  const owner=lease;
  beating=true;
  const axes=held?.axes;
  try{await send('beat',axes?{op,...axes}:{op});}
  catch(e){if(owner===lease){stop(true); tips(e.message);}}
  finally{beating=false;}
}
async function act(action,args={}){
  if(!lease||!online)throw Error('请先连接设备并接管控制');
  if(starting||op)throw Error('请先停止当前任务');
  const gen=generation;
  starting=true;
  try{
    const r=await send(action,args);
    if(gen===generation){
      op=r.op||'';
      issued=performance.now();
      tips(r.message||'请求已提交');
      if(op)heartbeat();
    }
    return r;
  }finally{starting=false;}
}
function render(){
  const s=state, l=s.lift||{}, p=s.params||{};
  put('connection',online?'已连接':'连接设备');
  $('wifi').classList.toggle('ok',online);
  const blocked=s.control_block||'';
  put('owner',!online?'未连接':blocked||(lease?'本机平板':s.occupied?'其他平板':'尚未接管'));
  $('owner').classList.toggle('blocked',!!blocked);
  $('claim').disabled=online&&!lease&&!!(blocked||s.occupied);
  put('claim',lease?'释放控制':blocked?'仅查看':s.occupied?'其他端控制':'接管控制');
  $('stick').setAttribute('aria-disabled',String(!lease||!!blocked));
  for(const el of document.querySelectorAll('#mappingBtn,#navBtn,#lidar,#initial,#goal,#send,#cancel,#power,[data-lift],#go')){
    el.disabled=!lease||!!blocked;
  }
  put('mode',modes[s.mode]||'待机');
  put('scan',online?(s.scan?'在线':'无新帧'):'—');
  put('tf',online?(s.robot?'已定位':'等待 TF'):'—');
  put('can',l.connected&&l.feedback_valid?'在线':online?'待检查':'—');
  const limit=k=>l[k]==null?'—':l[k]?'触发':'未触发';
  put('limits',limit('upper_limit')+' / '+limit('lower_limit'));
  put('v',fmt(s.speed?.[0])); put('w',fmt(s.speed?.[1]));
  put('height',fmt(l.position_mm,1)); put('top',fmt(l.top_height_m,3)); put('rpm',fmt(l.velocity_rpm,0));
  $('meter').value=100*(l.position_mm||0)/(p.travel||1);
  put('enabled',!l.session_id?'无反馈':l.stop_latched?'停机锁定':l.enabled?(l.control_mode===3?'手动已使能':'定位已使能'):'未使能');
  put('power',l.enabled?'失能':'使能');
  put('liftInfo',l.stop_latched||l.error_status||l.error_status2?('故障 · '+l.message):
    l.target_mm!=null&&l.busy?'目标伸出 '+fmt(l.target_mm,1)+' mm':
    l.home_interlock||'手动模式按住升降，定位模式输入目标高度');
  put('lidar',s.mode==='lidar'?'关闭雷达':'开启雷达');
  $('lidar').hidden=['mapping','navigation'].includes(s.mode);
  const external=s.mode==='idle'&&s.map;
  if(external){put('mode','外部地图');$('lidar').hidden=true;}
  put('mappingBtn',external?'保存当前地图':s.mode==='mapping'?'结束并保存':'开始建图');
  $('mappingBtn').hidden=s.mode==='navigation';
  $('navBtn').hidden=s.mode==='mapping';
  put('navBtn',s.mode==='navigation'?'结束导航':'导航');
  $('navTools').hidden=s.mode!=='navigation';
  put('hint',s.mode==='mapping'?'等待 /map，检查雷达与里程计':s.mode==='navigation'?'等待地图服务器':'连接机器人后，开始建图或载入已有地图');
  put('detail',[s.pending?'正在切换节点':task[s.active],s.guard,s.name||s.note].filter(Boolean).join('  ·  '));
  put('pose',s.robot?'X '+fmt(s.robot[0])+'   Y '+fmt(s.robot[1])+'   '+fmt(s.robot[2]*180/Math.PI,0)+'°':'');
  draw();
}
const dialog=$('dialog');
function form(title,html,submit,handler){
  if(op||held||state.active&&lease){tips('请先停止当前任务');return false;}
  put('title',title);put('error','');put('submit',submit);
  $('fields').innerHTML=html;
  $('form').onsubmit=async e=>{
    e.preventDefault();$('submit').disabled=true;
    try{await handler();dialog.close();}
    catch(err){put('error',err.message);}
    finally{$('submit').disabled=false;}
  };
  dialog.showModal();return true;
}
$('exit').onclick=()=>dialog.close();
function pair(){
  if(lease)return tips('请先释放控制');
  form('连接机器人','<label>机器人配对密钥<input id="secret" type="password" autocomplete="off" required></label><p>在机器人终端查看 <code>cat ~/.ros/phm_tablet.key</code>。仅在受信任的局域网使用。</p>','连接',async()=>{
    key=$('secret').value.trim();
    try{await request('state');}catch(e){key='';throw e;}
    tips('已连接 · 接管后可操作');await poll();
  });
}
$('pair').onclick=pair;
$('claim').onclick=async()=>{
  if(lease)return stop(true);
  if(!online)return pair();
  try{
    const r=await send('claim');
    if(document.hidden)return;
    lease=r.lease;tips(state.scan?'已接管 · 请核对定位与现场环境':'已接管 · 行驶前请开启雷达或建图');render();
  }catch(e){tips(e.message);}
};
for(const id of ['stop','padStop','cancel'])$(id).onclick=()=>stop();
function leave(){if(lease)stop(true);}
window.addEventListener('blur',leave);
window.addEventListener('pagehide',leave);
document.addEventListener('visibilitychange',()=>{if(document.hidden)leave();else poll();});
document.addEventListener('keydown',e=>{if(e.key==='Escape'&&lease)stop();});
// Start only from the thumb pad. Keep one pointer and one operation until release.
const stick=$('stick');
stick.oncontextmenu=e=>e.preventDefault();
stick.onpointerdown=e=>{
  e.preventDefault();
  if(!e.isPrimary||e.button!==0||held||op||starting)return;
  if(!lease||state.control_block)return tips(state.control_block||'请先接管控制');
  const box=stick.getBoundingClientRect();
  const cx=box.left+box.width/2,cy=box.top+box.height/2;
  if(Math.hypot(e.clientX-cx,e.clientY-cy)>box.width*.2)return tips('请从摇杆中心按住拖动');
  stick.setPointerCapture(e.pointerId);
  held={button:stick,id:e.pointerId,cx,cy,radius:box.width*.33,axes:{forward:0,turn:0}};
  stick.classList.add('held');
};
stick.onpointermove=e=>{
  const press=held;
  if(press?.button!==stick||e.pointerId!==press.id)return;
  const dx=e.clientX-press.cx,dy=e.clientY-press.cy;
  const length=Math.hypot(dx,dy);
  if(length>press.radius*1.65)return stop();
  const radius=Math.max(length,press.radius);
  const axis=v=>Math.sign(v)*Math.max(0,(Math.abs(v)-.12)/.88);
  const forward=axis(-dy/radius),turn=axis(-dx/radius);
  const centered=!forward&&!turn;
  const wasMoving=press.axes.forward||press.axes.turn;
  press.axes={forward,turn};
  $('knob').style.transform=centered?'':'translate('+dx*press.radius/radius+'px,'+dy*press.radius/radius+'px)';
  if(!op&&!starting&&!centered){
    act('drive',press.axes).catch(err=>{
      if(held===press){clearMotion();tips(err.message);}
    });
  }else if(op&&centered&&wasMoving)heartbeat();
};
stick.onpointerup=stick.onpointercancel=stick.onlostpointercapture=e=>{
  if(held?.button===stick&&held.id===e.pointerId)stop();
};
window.addEventListener('resize',()=>{if(held)stop();});
for(const button of document.querySelectorAll('[data-lift]')){
  button.oncontextmenu=e=>e.preventDefault();
  button.onpointerdown=e=>{
    e.preventDefault();
    if(!e.isPrimary||e.button!==0||held||starting||op)return;
    if(!lease)return tips('请先接管控制');
    button.setPointerCapture(e.pointerId);
    held={button,id:e.pointerId};button.classList.add('held');
    act(button.dataset.lift).catch(err=>{clearMotion();tips(err.message);});
  };
  button.onpointerup=button.onpointercancel=button.onlostpointercapture=e=>{
    if(held?.id===e.pointerId)stop();
  };
  button.onpointermove=e=>{
    if(held?.id===e.pointerId&&document.elementFromPoint(e.clientX,e.clientY)!==button)stop();
  };
}
function simple(action){act(action).catch(e=>tips(e.message));}
$('lidar').onclick=()=>simple(state.mode==='lidar'?'close':'lidar');
$('mappingBtn').onclick=()=>{
  if(state.mode==='idle'&&state.map){
    return form('保存当前地图','<label>地图名称<input id="name" maxlength="48" placeholder="留空自动命名"></label><p>保留外部节点运行。如需切换到导航，请从原终端结束建图。</p>','保存副本',()=>act('archive',{name:$('name').value.trim()}));
  }
  if(state.mode!=='mapping')return simple('mapping');
  form('结束并保存地图','<label>地图名称<input id="name" maxlength="48" placeholder="留空按日期和时间命名"></label><p>保存成功后停止建图与雷达。</p><button type="button" id="discard">放弃本次建图</button>','保存并结束',()=>act('finish',{name:$('name').value.trim()}));
  if($('discard'))$('discard').onclick=()=>{
    dialog.close();form('放弃当前地图','<p>未保存的地图将丢失。</p>','确认放弃',()=>act('discard'));
  };
};
$('navBtn').onclick=()=>{
  if(state.mode==='navigation')return simple('close');
  if(!state.maps?.length)return tips('请先建图并保存');
  if(form('载入导航地图','<label>已保存的地图<select id="mapName"></select></label><label>局部规划器<select id="planner"><option value="teb">TEB</option><option value="dwa">DWA</option></select></label>','启动导航节点',()=>act('navigation',{name:$('mapName').value,planner:$('planner').value}))){
    for(const name of state.maps)$('mapName').add(new Option(name,name));
  }
};
$('power').onclick=()=>{
  if(state.lift?.enabled)return form('确认失能','<p>先确认柱体已停稳、有可靠支撑。失能后驱动器不再提供主动保持力。</p>','确认失能',()=>act('disable'));
  form('升降使能','<label>控制模式<select id="control"><option value="manual">手动 · 按住升降</option><option value="position">定位 · 目标高度</option></select></label><p>自动核验本次会话坐标与停车条件。切换模式需先停稳并单独失能。</p>','核验并使能',()=>act($('control').value));
};
$('units').onchange=()=>{$('target').value='';$('target').step=$('units').value==='m'?'.001':'.1';};
$('go').onclick=()=>{
  const top=$('units').value==='m',reference=state.lift?.initial_top_height_m;
  if(top&&!Number.isFinite(reference))return tips('缺少已标定的初始顶部高度');
  const input=$('target').valueAsNumber,speed=$('speed').valueAsNumber;
  const height=top?Math.round((input-reference)*10000)/10:input;
  if(!Number.isFinite(height)||height<0||!(speed>0))return tips('请输入有效的目标伸出量和速度');
  const session=state.lift?.session_id;
  const total=Number.isFinite(reference)?'，顶部约 '+fmt(reference+height/1000,3)+' m':'';
  form('确认定位升降','<p>目标伸出 '+height+' mm'+total+'，速度 '+speed+' mm/s。请保持页面在前台。</p>','开始定位',()=>{
    if(session!==state.lift?.session_id)throw Error('升降会话已改变，请重新输入');
    return act('target',{height,speed});
  });
};
function field(id,label,value){
  return '<label>'+label+'<input id="'+id+'" type="number" min="0" step="any" required value="'+Number(value)+'"></label>';
}
function settings(zone=false){
  const p=state.params;
  if(!p||p.error)return tips(p?.error||'等待设备参数');
  const row=(a,b)=>'<div class="row">'+a+b+'</div>';
  const html=zone?row(field('fast','巡航 rpm',p.fast),field('slow','接近 rpm',p.slow))+
    row(field('up_mm','距上端减速 mm',p.up_mm),field('down_mm','距下端减速 mm',p.down_mm))+
    field('margin','两端停车余量 mm',p.margin)+'<p>按距各自端点的剩余距离设置。升降停稳并失能后可写入。</p>':
    row(field('linear','线速度 m/s',p.base_linear),field('angular','角速度 rad/s',p.base_angular))+
    '<p>平板与键盘共用。平板保持室外上限 0.15 m/s、0.25 rad/s，手柄倍率单独生效。</p>';
  if(form('在线调参','<div class="row"><button id="baseTab" type="button">底盘速度</button><button id="zoneTab" type="button">升降速度与分区</button></div>'+html,'应用并保存',async()=>{
    const args={};for(const input of $('fields').querySelectorAll('input'))args[input.id]=input.valueAsNumber;
    await act(zone?'lift':'base',args);
  })){
    $('baseTab').onclick=()=>{dialog.close();settings();};
    $('zoneTab').onclick=()=>{dialog.close();settings(true);};
    $(zone?'zoneTab':'baseTab').classList.add('selected');
    if(zone&&p.locked)put('error','升降设置已锁定 · '+p.lock_reason);
  }
}
$('settings').onclick=()=>settings();
const canvas=$('map'),ctx=canvas.getContext('2d');
let image=null,loading=false,zoom=1,dx=0,dy=0,scale=1,cx=0,cy=0,drag=null,selection=null,tool='';
async function loadMap(){
  const id=state.map?.revision;
  if(!id){image=null;selection=null;draw();return;}
  if(loading||image?.id===id)return;
  loading=true;
  try{
    const res=await fetch('/api/map/'+id,{headers:headers()});
    if(!res.ok)return;
    const bitmap=await createImageBitmap(await res.blob());
    if(state.map?.revision!==id){bitmap.close();return;}
    if(!image||image.geometry!==JSON.stringify([state.map.width,state.map.height,state.map.origin,state.map.resolution]))fit();
    image?.bitmap.close();
    image={bitmap,id,geometry:JSON.stringify([state.map.width,state.map.height,state.map.origin,state.map.resolution])};selection=null;draw();
  }catch(e){tips('地图加载失败，正在重试');}
  finally{loading=false;}
}
function fit(){dx=dy=0;zoom=1;draw();}
function changeZoom(factor){
  const next=Math.max(.4,Math.min(25,zoom*factor));dx*=next/zoom;dy*=next/zoom;zoom=next;draw();
}
$('fit').onclick=fit;
$('plus').onclick=()=>changeZoom(1.35);
$('minus').onclick=()=>changeZoom(1/1.35);
function project([x,y]){
  const {origin:[ox,oy,a],resolution:r,height}=state.map,c=Math.cos(a),s=Math.sin(a);
  return [cx+((x-ox)*c+(y-oy)*s)*scale/r,cy+(height-(-(x-ox)*s+(y-oy)*c)/r)*scale];
}
function world(x,y){
  const {origin:[ox,oy,a],resolution:r,height}=state.map,c=Math.cos(a),s=Math.sin(a);
  const i=(x-cx)*r/scale,j=(height-(y-cy)/scale)*r;
  return [ox+i*c-j*s,oy+i*s+j*c];
}
function arrow(pos,color){
  const [x,y]=project(pos);
  ctx.save();ctx.translate(x,y);ctx.rotate(state.map.origin[2]-pos[2]);
  ctx.fillStyle=color;ctx.strokeStyle='white';ctx.lineWidth=2;
  ctx.beginPath();ctx.moveTo(17,0);ctx.lineTo(-10,-10);ctx.lineTo(-6,0);ctx.lineTo(-10,10);ctx.closePath();
  ctx.fill();ctx.stroke();ctx.restore();
}
function draw(){
  const {clientWidth:w,clientHeight:h}=canvas,r=Math.min(devicePixelRatio||1,2);
  if(!w||!h)return;
  if(canvas.width!==Math.round(w*r)||canvas.height!==Math.round(h*r)){canvas.width=w*r;canvas.height=h*r;}
  ctx.setTransform(r,0,0,r,0,0);ctx.clearRect(0,0,w,h);
  const m=state.map;
  $('empty').hidden=!!(image&&m);
  if(!image||!m||image.id!==m.revision&&image.geometry!==JSON.stringify([m.width,m.height,m.origin,m.resolution])){put('scale','');return;}
  scale=Math.min(w/m.width,h/m.height)*zoom;
  cx=(w-m.width*scale)/2+dx;cy=(h-m.height*scale)/2+dy;
  ctx.imageSmoothingEnabled=false;
  ctx.drawImage(image.bitmap,cx,cy,m.width*scale,m.height*scale);
  ctx.fillStyle='#00a78a';
  for(const point of state.laser){const [x,y]=project(point);ctx.fillRect(x-1.5,y-1.5,3,3);}
  ctx.beginPath();ctx.strokeStyle='#ef8127';ctx.lineWidth=3;
  for(const point of state.path)ctx.lineTo(...project(point));
  ctx.stroke();
  if(state.robot)arrow(state.robot,'#1769d9');
  if(selection)arrow(selection,tool==='initial'?'#8651d9':'#e4561c');
  const distance=[.01,.02,.05,.1,.2,.5,1,2,5,10,20,50,100,200].find(n=>n*scale/m.resolution>=44);
  put('scale',distance?distance+' m':'');
  if(distance)$('scale').style.width=(distance*scale/m.resolution)+'px';
}
for(const name of ['initial','goal'])$(name).onclick=()=>{
  tool=tool===name?'':name;selection=null;
  for(const n of ['initial','goal'])$(n).classList.toggle('selected',n===tool);
  put('guide',tool?'按住起点，朝希望的车头方向拖动，再确认发送':'拖动浏览地图');draw();
};
canvas.onpointerdown=e=>{
  if(!e.isPrimary||!image||image.id!==state.map?.revision)return;
  canvas.setPointerCapture(e.pointerId);
  drag={x:e.offsetX,y:e.offsetY,dx,dy,id:e.pointerId,rev:image.id};
};
canvas.onpointermove=e=>{
  if(!drag||drag.id!==e.pointerId||drag.rev!==state.map?.revision)return;
  if(tool&&state.mode==='navigation'){
    const [x,y]=world(drag.x,drag.y),[a,b]=world(e.offsetX,e.offsetY);
    selection=[x,y,Math.atan2(b-y,a-x)];
    put('guide','X '+fmt(x)+' m  ·  Y '+fmt(y)+' m  ·  朝向 '+fmt(selection[2]*180/Math.PI,0)+'°');
  }else{dx=drag.dx+e.offsetX-drag.x;dy=drag.dy+e.offsetY-drag.y;}
  draw();
};
canvas.onpointerup=canvas.onpointercancel=()=>{drag=null;};
$('send').onclick=async()=>{
  if(image?.id!==state.map?.revision)return tips('等待当前地图加载');
  if(!selection||!tool)return tips('请先在图上拖出方向箭头');
  const [x,y,yaw]=selection;
  try{await act(tool,{x,y,yaw,revision:state.map.revision});if(tool==='initial')$('initial').click();}
  catch(e){tips(e.message);}
};
new ResizeObserver(draw).observe(canvas);
setInterval(poll,220);
setInterval(heartbeat,90);
render();
