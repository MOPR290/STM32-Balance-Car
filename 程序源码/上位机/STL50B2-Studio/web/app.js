'use strict';
const $ = id => document.getElementById(id);
const icons = {
  route:'M7 6a2.5 2.5 0 1 1-5 0 2.5 2.5 0 0 1 5 0M22 18a2.5 2.5 0 1 1-5 0 2.5 2.5 0 0 1 5 0M7 6h10a3 3 0 1 1 0 6H7a3 3 0 1 0 0 6h10',
  help:'M22 12a10 10 0 1 1-20 0 10 10 0 0 1 20 0M9 9a3 3 0 1 1 5 2.2Q12 12 12 14M12 17v.1',
  upload:'M4 15v5h16v-5M12 15V3m-5 5 5-5 5 5', download:'M4 15v5h16v-5M12 3v12m-5-5 5 5 5-5',
  replay:'M3 11a9 9 0 1 1 2 7M3 5v6h6M12 7v5l3 2',
  live:'M5 5Q-1 12 5 19M19 5Q25 12 19 19M8 8Q5 12 8 16M16 8Q19 12 16 16M13 12a1 1 0 1 1-2 0 1 1 0 0 1 2 0',
  camera:'M2 7h5l2-3h6l2 3h5v13H2ZM16 13a4 4 0 1 1-8 0 4 4 0 0 1 8 0',
  expand:'M4 9V4h5m6 0h5v5m0 6v5h-5m-6 0H4v-5', plus:'M4 12h16M12 4v16', minus:'M4 12h16',
  center:'M20 12a8 8 0 1 1-16 0 8 8 0 0 1 16 0M12 2v5m0 10v5M2 12h5m10 0h5',
  prev:'M5 5v14M18 5 8 12l10 7z', next:'M19 5v14M6 5l10 7-10 7z', play:'M7 4v16l12-8z',
  pause:'M7 5h3v14H7zM14 5h3v14h-3z',loop:'M2 11V9q0-3 3-3h16m-4-4 4 4-4 4M22 13v2q0 3-3 3H3m4 4-4-4 4-4',
  pulse:'M2 13h5l3-10 4 18 3-10h5', sliders:'M3 7h4m4 0h10M3 17h10m4 0h4M7 5h4v4H7zM13 15h4v4h-4z',
  reset:'M4 10a8.5 8.5 0 1 1 1 7M4 4v6h6',close:'M5 5l14 14m0-14L5 19',
  link:'M10 13a5 5 0 0 0 7.54.54l3-3a5 5 0 0 0-7.07-7.07l-1.72 1.71M14 11a5 5 0 0 0-7.54-.54l-3 3a5 5 0 0 0 7.07 7.07l1.71-1.71',
  mouse:'M5 9a7 7 0 1 1 14 0v6a7 7 0 1 1-14 0zM12 6v4', record:'M18 12a6 6 0 1 1-12 0 6 6 0 0 1 12 0'
};
function icon(name) {
  const fill = ['play','pause','prev','next','record'].includes(name) ? 'currentColor' : 'none';
  return '<svg viewBox="0 0 24 24" fill="'+fill+'" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="'+icons[name]+'"/></svg>';
}
document.querySelectorAll('[data-icon]').forEach(e => {
  e.insertAdjacentHTML('afterbegin',icon(e.dataset.icon));
  if(e.title) e.setAttribute('aria-label', e.title);
});
const set = (id, value) => {
  const el = $(id), text = String(value);
  if (el.textContent !== text) el.textContent = text;
};
const clamp = (n,min,max) => Math.min(max,Math.max(min,n));
const tau = 2*Math.PI;
let meta, playing=true, live=false, index=0, trail=4, scans=[], history=[], trace=[], telemetry={};
let dx=0, dy=0, drag, toastTimer, request=0, timer, liveIndex=0, capture=null, bytes=0;
let lastRecorded=null, gaps=0;
function notify(msg) {
  set('toast',msg); $('toast').hidden=false;
  clearTimeout(toastTimer);
  toastTimer=setTimeout(()=>$('toast').hidden=true,3600);
}
function fit(canvas) {
  const w=canvas.clientWidth, h=canvas.clientHeight, dpr=Math.min(devicePixelRatio,2);
  if(canvas.width!==Math.round(w*dpr)||canvas.height!==Math.round(h*dpr)) {
    canvas.width=Math.round(w*dpr); canvas.height=Math.round(h*dpr);
  }
  const ctx=canvas.getContext('2d');
  ctx.setTransform(dpr,0,0,dpr,0,0);
  ctx.clearRect(0,0,w,h);
  return [ctx,w,h];
}
function spark(id,values,color) {
  const [g,w,h]=fit($(id));
  if(values.length<2)return;
  const min=Math.min(...values),max=Math.max(...values);
  g.beginPath();
  values.forEach((v,i)=>g.lineTo(i*w/(values.length-1),max===min?h/2:3+(max-v)*(h-7)/(max-min)));
  g.strokeStyle=color; g.lineWidth=1.6; g.lineJoin='round';g.stroke();
  g.lineTo(w,h);g.lineTo(0,h);g.closePath();
  const grad=g.createLinearGradient(0,0,0,h);
  grad.addColorStop(0,color+'40');grad.addColorStop(1,color+'03');
  g.fillStyle=grad;g.fill();
}
const colors=['#52afff','#41f5e1','#9bff94','#ffe373','#ff8753'];
function shade(value) {
  const x=clamp(value,0,.99999)*4, lo=Math.floor(x);
  const channel=(i,k)=>parseInt(colors[i].slice(k,k+2),16);
  return 'rgb('+[1,3,5].map(k=>Math.round(channel(lo,k)*(1-x+lo)+channel(lo+1,k)*(x-lo))).join(',')+')';
}
const palette=Array.from({length:256},(_,i)=>shade(i/255));
const canvas=$('radar');
function draw() {
  const [g,w,h]=fit(canvas);
  const r=Math.max(10, Math.min(w,h)/2-(w<570?39:38));
  const radius=+$('range').value, mode=$('color').value;
  const cx=w/2+dx,cy=h/2+dy;
  const bg=g.createRadialGradient(cx,cy,0,cx,cy,Math.max(w,h)*.69);
  bg.addColorStop(0,'#142d41');bg.addColorStop(.58,'#101d33');bg.addColorStop(1,'#0c1326');
  g.fillStyle=bg;g.fillRect(0,0,w,h);
  g.save();g.translate(cx,cy);
  function circle(x,y,rad,fill) {
    g.beginPath();g.arc(x,y,rad,0,tau);
    if(fill){g.fillStyle=fill;g.fill()}else g.stroke();
  }
  function line(a,b,c,d,stroke) {
    g.beginPath();g.moveTo(a,b);g.lineTo(c,d);g.strokeStyle=stroke;g.stroke();
  }
  if($('grid').checked) {
    g.fillStyle='#6187a436';
    for(let x=-Math.ceil((cx)/26)*26;x<w-cx;x+=26)
      for(let y=-Math.ceil(cy/26)*26;y<h-cy;y+=26) g.fillRect(x,y,1.3,1.3);
    for(let i=1;i<=8;i++){
      g.strokeStyle=i===8?'#4c728f':i%2?'#253f56':'#36566e';
      circle(0,0,r*i/8);
    }
    g.textAlign='center';g.textBaseline='middle';g.font='12px "Segoe UI",sans-serif';
    for(let i=0;i<360;i+=2){
      const a=i*tau/360,x=Math.sin(a),y=-Math.cos(a);
      if(i%30===0) {
        g.setLineDash(i%90?[3,5]:[]);
        line(0,0,x*r,y*r,i%90?'#354e66':'#446580');
        g.setLineDash([]);
        g.fillStyle=i%90?'#859db6':'#c6daef';
        if(w>=570||i%90===0) g.fillText(i+'°',x*(r+21),y*(r+19));
      }
      const len=i%10?3:7;
      line(x*(r-len),y*(r-len),x*r,y*r,i%10?'#4b6980':'#86abc3');
    }
    g.textAlign='left'; g.font='11px "Segoe UI",sans-serif';g.fillStyle='#85a6bf';
    for(let i=1;i<=4;i++)g.fillText(+((radius*i/4).toFixed(2))+' m',6,-r*i/4+10);
  }
  trace=[];
  const last=scans.at(-1);
  if(last){
    g.save();
    const a=last.index*.105-1.08;
    g.rotate(a);
    const sweep=g.createConicGradient(-.84,0,0);
    sweep.addColorStop(0,'#32dfda00');sweep.addColorStop(.1336,'#24d9d628');sweep.addColorStop(.134,'#24d9d600');
    circle(0,0,r,sweep);
    line(0,0,r,0,'#3dd7d386');g.restore();
  }
  const threshold=+$('threshold').value;
  for(const s of scans.slice(-trail)){
    const current=s===last;
    for(const p of s.points){
      const [a,d,c]=p;
      if(c<threshold||d>radius*1000)continue;
      const rad=a*tau/360,scale=r*d/(radius*1000);
      const x=Math.sin(rad)*scale,y=-Math.cos(rad)*scale;
      const color=mode==='mono'?'#4cf5e3':palette[mode==='distance'?Math.round(255*d/(radius*1000)):c];
      if(current){
        g.globalAlpha=.13;circle(x,y,4.2,color);
        trace.push([cx+x,cy+y,p]);
      }
      g.globalAlpha=current?1:.21;circle(x,y,current?1.75:1.55,color);
    }
  }
  g.globalAlpha=1;
  circle(0,0,16,'#58d8ff22');g.strokeStyle='#89bce78c';circle(0,0,12);
  g.fillStyle='#cff9ff';g.beginPath();g.moveTo(0,-9);g.lineTo(6,6);g.lineTo(0,3);g.lineTo(-6,6);g.closePath();g.fill();
  g.restore();
}
function progress(id){
  const el=$(id);
  el.style.setProperty('--progress',100*(el.value-el.min)/Math.max(1,el.max-el.min)+'%');
}
function settings(){
  progress('range');progress('threshold');
  set('radius',$('range').value+' m');set('cutoff',$('threshold').value);
  const mode=$('color').value;
  set('key',$('color').selectedOptions[0].textContent);
  set('high',mode==='distance'?$('range').value+' m':'255');
  document.querySelector('.legend').hidden=mode==='mono';
  document.querySelector('.colorbox i').style.background=mode==='mono'?'#4cf5e3':'';
  for(const btn of $('trail').children)btn.setAttribute('aria-pressed',+btn.textContent===trail);
  draw();
}
function zoom(delta){$('range').value=+$('range').value+delta;settings()}
$('plus').onclick=()=>zoom(-1);
$('minus').onclick=()=>zoom(1);
$('center').onclick=()=>{dx=dy=0;$('range').value=8;settings()};
$('reset').onclick=()=>{trail=4;$('threshold').value=0;$('grid').checked=true;$('color').value='confidence';$('center').click()};
$('trail').onclick=e=>{if(e.target.tagName==='BUTTON'){trail=+e.target.textContent;settings()}};
for(const id of ['range','threshold','color','grid'])$(id).oninput=settings;
canvas.onwheel=e=>{e.preventDefault();zoom(Math.sign(e.deltaY)*.5)};
canvas.onpointerdown=e=>{drag=[e.offsetX-dx,e.offsetY-dy];canvas.setPointerCapture(e.pointerId)};
canvas.onlostpointercapture=()=>drag=null;
canvas.onpointerleave=()=>$('tip').hidden=true;
canvas.onpointermove=e=>{
  $('tip').hidden=true;
  const x=e.offsetX,y=e.offsetY;
  if(drag){
    dx=clamp(x-drag[0],-canvas.clientWidth/2,canvas.clientWidth/2);
    dy=clamp(y-drag[1],-canvas.clientHeight/2,canvas.clientHeight/2);
    draw();return;
  }
  let best=110, point;
  for(const [a,b,p] of trace){const d=(a-x)**2+(b-y)**2;if(d<best){best=d;point=p}}
  if(point){
    set('tip',point[0].toFixed(1)+'°  ·  '+(point[1]/1000).toFixed(3)+' m  ·  置信度 '+point[2]);
    Object.assign($('tip').style,{left:Math.max(5,Math.min(x+12,canvas.clientWidth-220))+'px',top:Math.max(2,y-43)+'px'});
    $('tip').hidden=false;
  }
};
function metrics(){
  document.dispatchEvent(new Event('scanupdate'));
  if($('cloud').hidden)return;
  const s=scans.at(-1), ds=s?.points.map(p=>p[1])||[];
  set('points',s?ds.length:'—');set('rpm',s?.rpm==null?'—':s.rpm.toFixed(1));
  set('near',ds.length?(Math.min(...ds)/1000).toFixed(2):'—');
  set('far',ds.length?(Math.max(...ds)/1000).toFixed(2):'—');
  spark('curve1',history.map(x=>x[0]),'#7054ee');
  spark('curve2',history.map(x=>x[1]).filter(x=>x!=null),'#11ac9c');
  $('export').disabled=$('snapshot').disabled=!s;
  draw();
}
new ResizeObserver(metrics).observe($('stage'));
function append(list){
  for(const s of list)history.push([s.points.length,s.rpm]);
  history=history.slice(-32);scans=scans.concat(list).slice(-8);metrics();
}
function badge(text,off){
  set('status',text);$('badge').classList.toggle('off',off);
}
function format(t){return [Math.floor(t/60),Math.floor(t%60)].map(n=>String(n).padStart(2,'0')).join(':')}
function playback(){
  $('play').innerHTML=icon(playing?'pause':'play');
  badge(playing?'回放中':'已暂停',!playing);
}
async function api(url, options){
  const res=await fetch(url,options);
  const data=await res.json();
  if(!res.ok)throw Error(data.error||'请求失败');
  return data;
}
function stopCapture(){
  if(!capture)return;
  if(capture.length)save(new Blob(capture,{type:'application/x-ndjson'}),'jsonl');
  capture=null;bytes=0;$('record').innerHTML=icon('record')+'开始录制';
}
$('record').onclick=()=>{
  if(capture)stopCapture();
  else{capture=[];bytes=0;lastRecorded=null;gaps=0;$('record').innerHTML=icon('record')+'停止并保存'}
};
window.onbeforeunload=e=>{if(capture?.length){e.preventDefault();e.returnValue=true}};
function record(list){
  for(const s of list){
    if(lastRecorded!=null && s.n>lastRecorded+1)gaps+=s.n-lastRecorded-1;
    lastRecorded=s.n;
    const row=JSON.stringify(s)+'\n';
    if(bytes+row.length>16*1024*1024||capture.length>=4000){
      stopCapture();notify('已达到单次录制上限，已自动保存');break;
    }
    bytes+=row.length;capture.push(row);
  }
}
async function tick(){
  clearTimeout(timer);
  // 导航面板在前台时点云工作台不可见，暂停额外的实时轮询，避免与导航刷新抢主线程和带宽
  if(live&&$('cloud').hidden){timer=setTimeout(tick,250);return}
  const token=++request, started=performance.now();
  try{
    if(live){
      const data=await api('/api/live?after='+liveIndex);
      if(token!==request)return;
      telemetry=data.telemetry;
      if(data.count<liveIndex)liveIndex=0;
      $('empty').hidden=!data.error;
      set('reason',data.error);
      badge(data.error?'待连接':'接收中',!!data.error);
      $('record').disabled=!!data.error&&!capture;
      if(data.error){
        scans=[];history=[];metrics();
      }else if(data.scans.length){
        if(capture)record(data.scans);
        append(data.scans);liveIndex=data.count;
      }
      set('received',capture?'已录制 '+capture.length+' 圈'+(gaps?' · 缺 '+gaps+' 圈':''):'本地已接收 '+data.count+' 圈');
      set('counter',data.error||('实时数据 · 只读'+(telemetry.fps!=null?' · '+telemetry.fps.toFixed(1)+' fps':'')));
      timer=setTimeout(tick,data.error?900:75);
      return;
    }
    const sequential=scans.at(-1)?.index===index-1;
    const list=await api('/api/scan?id='+meta.id+'&i='+index+'&n='+(sequential?1:8));
    if(token!==request)return;
    if(!sequential){scans=[];history=[]}
    append(list);
    $('timeline').value=index;progress('timeline');set('now',format(index/meta.hz));
    set('counter','第 '+(index+1)+' / '+meta.count+' 圈');
    playback();
    if(playing){
      timer=setTimeout(()=>{
        if(index+1===meta.count&&$('loop').getAttribute('aria-pressed')==='false'){
          playing=false;playback();return;
        }
        index=(index+1)%meta.count;tick();
      },Math.max(1,1000/(meta.hz*+$('rate').value)-(performance.now()-started)));
    }
  }catch(err){
    if(token!==request)return;
    if(live){scans=[];history=[];metrics();badge('已断开',true);$('record').disabled=!capture;$('empty').hidden=false;set('reason','本地服务连接中断');timer=setTimeout(tick,1800)}
    else{playing=false;playback();notify(err.message)}
  }
}
function mode(isLive){
  if(!isLive&&!meta)return;
  stopCapture();live=isLive;liveIndex=0;scans=[];history=[];metrics();
  $('replay').setAttribute('aria-pressed',!live);$('live').setAttribute('aria-pressed',live);
  $('stream').hidden=!live;$('player').hidden=live;$('empty').hidden=true;
  set('name',live?'远端点云服务':meta.name);
  badge('加载中',true);tick();
}
function load(data){
  meta=data;index=0;playing=meta.count>1;
  $('timeline').max=meta.count-1;set('duration',format(Math.round(meta.count/meta.hz)));
  mode(false);
}
$('replay').onclick=()=>{if(live)mode(false)};
$('live').onclick=()=>{if(!live)mode(true)};
$('play').onclick=()=>{
  if(!meta||live)return;
  playing=!playing;
  if(playing&&index===meta.count-1)index=0;
  if(playing)tick();else clearTimeout(timer);
  playback();
};
function seek(i){
  if(!meta||live)return;
  playing=false;index=clamp(i,0,meta.count-1);tick();
}
$('prev').onclick=()=>seek(index-1);$('next').onclick=()=>seek(index+1);
$('timeline').oninput=e=>seek(+e.target.value);
$('loop').onclick=()=> $('loop').setAttribute('aria-pressed',$('loop').getAttribute('aria-pressed')==='false');
document.addEventListener('keydown',e=>{
  if(live||!$('autonomy').hidden||$('modal').open||/INPUT|SELECT/.test(e.target.tagName))return;
  const id={Space:'play',ArrowLeft:'prev',ArrowRight:'next'}[e.code];
  if(id){e.preventDefault();$(id).click()}
});
$('import').onclick=()=>$('file').click();
$('file').onchange=async e=>{
  const file=e.target.files[0];if(!file)return;
  e.target.value='';
  if(!/\.(bin|jsonl?)$/i.test(file.name)||!file.size||file.size>16777216)return notify('请选择 16 MiB 以内的 BIN、JSON 或 JSONL');
  $('import').disabled=true;notify('正在解析文件…');
  try{
    load(await api('/api/import?name='+encodeURIComponent(file.name),{method:'POST',headers:{'X-Lidar-Import':'1'},body:file}));
    notify('已导入 '+meta.count+' 圈');
  }catch(err){notify(err.message)}
  finally{$('import').disabled=false}
};
function save(blob,ext){
  const a=document.createElement('a');a.href=URL.createObjectURL(blob);
  a.download='STL-50B2-'+Date.now()+'.'+ext;a.click();
  setTimeout(()=>URL.revokeObjectURL(a.href),10000);
}
$('snapshot').onclick=()=>canvas.toBlob(blob=>save(blob,'png'));
$('fullscreen').onclick=async()=>{
  try{if(document.fullscreenElement)await document.exitFullscreen();else await $('viewer').requestFullscreen()}
  catch{notify('当前浏览器不支持全屏')}
};
function modal(title,html){
  set('modalTitle',title);$('body').innerHTML=html;$('modal').showModal();
}
$('close').onclick=()=>$('modal').close();
$('help').onclick=$('guide').onclick=()=>modal('使用指南',
  '<p><b>回放</b>　导入原始 BIN、SSE 快照 JSON 或本应用录制的 JSONL，单文件不超过 16 MiB。空格暂停，方向键逐圈查看。回放按平均圈频计时。</p>'+
  '<p><b>读图</b>　正前方为 0°，顺时针递增。扇形是更新提示，不表示雷达实时相位。概况统计当前圈所有非零回波。显示半径与阈值只影响视图。</p>'+
  '<p><b>实时监测</b>　使用 source.json 中的 SSE 或 JSON 地址。请确认运行 WSL2 的电脑能访问该服务。修改配置后重新启动。停止录制会下载 JSONL。</p>'+
  '<button id="restore">返回默认回放</button>');
$('body').onclick=async e=>{
  if(e.target.id==='restore'){
    $('modal').close();try{load(await api('/api/meta'))}catch(err){notify(err.message)}
  }
};
$('details').onclick=()=>{
  const s=scans.at(-1);
  const rows=[['数据模式',live?'实时监测':'离线回放'],['单圈采样数',s?.samples],['单圈有效点数',s?.points.length],
    ['通过显示筛选',trace.length],['转速折算圈频',s?.rpm!=null?(s.rpm/60).toFixed(2)+' Hz':null]];
  if(!live&&meta)rows.push(['可回放圈数',meta.count],['有效原始帧',meta.frames],['CRC 校验失败',meta.crc],['重同步跳过字节',meta.discarded],['识别的 LC 回执',meta.replies]);
  if(live)rows.push(['远端圈号',s?.n],['接收帧率 (fps)',telemetry.fps],['累计有效帧',telemetry.frames],['CRC 校验失败',telemetry.crc_errors],['重同步跳过字节',telemetry.discarded_bytes],['下一圈已收帧',telemetry.partial_frames]);
  modal('扫描详情',rows.filter(r=>r[1]!=null).map(([k,v])=>'<div class="control"><span>'+k+'</span><b>'+v+'</b></div>').join(''));
};
$('export').onclick=()=>{
  const exportScan=scans.at(-1), points=exportScan.points;
  modal('导出当前圈','<p>共 '+points.length+' 个非零回波，包含显示范围外的点。坐标单位为米，X 朝前、Y 朝左、Z 为零。</p><button id="csv">CSV · 坐标、角度、距离、置信度</button><button id="ply">PLY · 平面点云与置信度</button><button id="jsonl">JSONL · 可重新导入的单圈</button>');
  for(const ext of ['csv','ply','jsonl'])$(ext).onclick=()=>{
    const csv=ext==='csv';
    const rows=points.map(([a,d,c])=>{
      const x=(d*Math.cos(a*tau/360)/1000).toFixed(6),y=(-d*Math.sin(a*tau/360)/1000).toFixed(6);
      return csv?[x,y,0,a,d,c].join(','):[x,y,0,c].join(' ');
    });
    const header=csv?'x_m,y_m,z_m,angle_deg,distance_mm,confidence':'ply\nformat ascii 1.0\nelement vertex '+rows.length+'\nproperty float x\nproperty float y\nproperty float z\nproperty uchar confidence\nend_header';
    const data=ext==='jsonl'?JSON.stringify(exportScan):[header,...rows].join('\n');
    save(new Blob([data+'\n'],{type:'text/plain'}),ext);$('modal').close();
  };
};
settings();
api('/api/meta').then(data=>{
  load(data);
  if(data.restore||data.board){
    const boot=()=>window.dispatchEvent(new CustomEvent('atlasBoot',{detail:data}));
    if(document.readyState==='complete')boot();
    else window.addEventListener('load',boot,{once:true});
  }
}).catch(err=>notify(err.message));
