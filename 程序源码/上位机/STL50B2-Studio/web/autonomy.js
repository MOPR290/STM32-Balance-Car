'use strict';
(() => {
  const panel=$('autonomy'), canvas=$('scene');
  let sim=true, blind=false, running=false, box=false, overlay=true, generation=0, state=null;
  let transform, busy=false, timer, cursor=0, scanMeta=null, isLive=false;
  let viewRadius=8;   // 地图显示半径（米），以车辆当前位置为中心
  let append=false;
  let lease=null,command='stop',pulse=0,waiting=false,controlRev=0;
  // 地图栅格缓存：按单元 1 像素离屏绘制，每次刷新只放大贴图，避免逐格 fillRect 卡住主线程
  let mapLayer=null,mapKey='',drawQueued=false;
  const jogButtons=document.querySelectorAll('[data-jog]');
  function scheduleDraw(){
    if(drawQueued)return;
    drawQueued=true;
    requestAnimationFrame(()=>{drawQueued=false;drawScene()});
  }
  function mapImage(s,n,grid){
    const key=n+'|'+(s.frames||0)+'|'+(s.map_info?.frames||0)+'|'+(s.map_info?.loops||0)+'|'+(overlay?1:0);
    if(mapLayer&&mapLayer.width===n&&mapKey===key)return mapLayer;
    const base={'#':[156,174,201],'?':[11,21,40],'+':[105,71,74],'.':[28,50,72]};
    const data=new Uint8ClampedArray(n*n*4);
    for(let i=0;i<n;i++){
      const row=grid[i]||'',occ=s.occupancy[i]||'';
      for(let j=0;j<n;j++){
        let c=base[row[j]]||base['?'],r=c[0],gg=c[1],b=c[2];
        if(overlay){
          const o=occ[j];
          if(o==='#'){r=101;gg=218;b=250}
          else if(o&&o!=='?'){   // 与原先 #428ba32c 叠加在地图色上的效果一致
            const a=0x2c/255;
            r=Math.round(0x42*a+r*(1-a));gg=Math.round(0x8b*a+gg*(1-a));b=Math.round(0xa3*a+b*(1-a));
          }
        }
        const k=(i*n+j)*4;data[k]=r;data[k+1]=gg;data[k+2]=b;data[k+3]=255;
      }
    }
    const c=mapLayer||document.createElement('canvas');
    c.width=n;c.height=n;
    c.getContext('2d').putImageData(new ImageData(data,n,n),0,0);
    mapLayer=c;mapKey=key;
    return c;
  }
  const active=()=>!panel.hidden;
  const pressed=(id,b)=>$(id).setAttribute('aria-pressed',String(b));
  const number=(x,d=2)=>x==null?'—':Number(x.toFixed(d)).toFixed(d);
  const names={
    waiting:'等待完整扫描',choose:'定位中 · 点击已观测空地设置目标',goal:'目标在障碍或未观测区',start:'车体周围空间不足',
    unreachable:'无可用路线',lost:'匹配失败 · 停止更新地图',sparse:'有效点不足 · 暂停建图',
    blocked:'没有可行速度 · 已停止',collision:'仿真碰撞 · 已停止',arrived:'已到达目标 · 速度归零',
    sequence:'圈号回退 · 请重置地图',preview:'已规划 · 跟踪指令预览',stale:'等待雷达数据 · 速度归零',
    unlocalized:'等待重定位 · 未找到唯一匹配',explored:'当前没有可达的探索点 · 已停止'
  };
  const aiActions={escape:'主动脱困',replan:'重规划',relax:'放宽余量',via_left:'左侧绕行',via_right:'右侧绕行',
    turn_away:'转向脱离',wait:'原地等待',reverse:'倒车脱困',abort:'放弃当前目标'};
  function message(text,warn=false){
    set('loopStatus',text);$('loopStatus').classList.toggle('warn',warn);
  }
  function show(){
    if(!state)return;
    const s=state,c=s.control;
    const m=s.map_info;
    const policy=s.strategy,task=s.mission;
    set('algorithmName','SLAM · '+(policy.planner==='astar'?'A*':'D* Lite')+' · '+policy.controller.toUpperCase());
    $('searchMethod').value=policy.planner;$('driveMethod').value=policy.controller;
    $('recoverRoute').checked=policy.recovery;
    $('aiSupervise').checked=!!policy.ai;
    const ai=s.ai||{};
    const aiLast=ai.action?aiActions[ai.action]||ai.action:'';
    set('aiInfo',ai.enabled?
      ('AI 监督：'+(ai.model==='mlp'?'本地模型（'+(ai.model_info||'mlp')+'）':'规则回退')+
        (aiLast?' · 最近 '+(ai.fallback?'回退→':'')+aiLast+
          (ai.source==='model'&&ai.confidence?'（置信度 '+number(ai.confidence)+'）':'（规则）'):' · 就绪')+
        (ai.attempts?' · 本目标已试错 '+ai.attempts+'/'+ai.max_attempts+' 次':'')+
        (ai.alt_goal?' · 原目标被占，先停最近可达处':'')+(policy.relaxed?' · 已临时放宽余量':'')+
        (policy.escaping?' · 主动脱困中':(policy.reversing?' · 倒车脱困中':''))):
      'AI 监督已关闭：受阻后立即停车');
    $('frontier').disabled=s.mode==='sim'||!m.localized;
    $('saveZone').disabled=!m.localized||!s.frames;
    set('plannerInfo',(policy.planner==='dstar'?'增量修复 '+policy.repairs+' 次 · ':'')+'动态目标 '+s.moving.length+' 个 · 绕行 '+task.recoveries+' 次'+
      (c.peak_pitch!=null?' · 预测俯仰峰值 '+number(c.peak_pitch,1)+'°':''));
    set('taskInfo',append?'点击地图空地依次追加，再按一次结束选点':task.explore?'探索中 · 已访问 '+task.completed+' 个观察点':
      '当前目标 '+(s.goal?s.goal.join(', ')+' m':'未设置')+' · 后续 '+task.queue.length+' 个');
    set('feedbackInfo',(policy.particles?'AMCL '+policy.particles+' 粒子 · ':'')+
      (policy.fused?'EKF 融合':'雷达定位')+(policy.deskew?' · 运动补偿':'')+
      (s.odom?' · 实测 '+number(s.odom[0],3)+' m/s，'+number(s.odom[1])+' rad/s，俯仰 '+number(s.odom[2],1)+'°':''));
    set('atlasStatus',m.localized?(m.restored?'已加载 · 定位成功':'当前地图'):'等待定位');
    set('graphInfo',m.frames+' 关键帧 · '+m.loops+' 次回环 · '+number(m.distance,1)+' m'+(m.loops?' · 校正 '+number(m.correction,3)+' m':''));
    $('persist').disabled=!m.localized||!s.frames;
    boardView(s.board);
    const ended=sim&&s.status!=='running';
    set('runLoop',running?'暂停':sim?(s.steps?'继续导航':'开始导航'):'连续建图');
    $('runLoop').disabled=ended;
    $('single').disabled=running||ended;
    set('loopGate',s.closed?'打开通道':'关闭通道');
    set('boxMode',s.box?'移除障碍':box?'点击地图':'放置障碍');
    set('simTime',sim?'仿真 '+(s.steps*.1).toFixed(1)+' s · '+s.traveled.toFixed(1)+' m':
      (isLive?'实时':'回放')+' · '+s.frames+' 圈');
    set('remaining',number(s.goal_distance));set('offtrack',number(c.error));
    // 实时链路已启用控制时，显示下发给 STM32 的真实指令（由 axes 反算，与 duplex.py 的满轴 400rpm / MAX_W=1.0 一致）；
    // 未启用时显示规划器预览速度（m/s 换算成 rpm）。满轴 ±100 → ±400rpm，点动前进/后退 ±25 → ±100rpm
    const cmdBoard=s.board,liveCmd=isLive&&cmdBoard&&cmdBoard.enabled&&cmdBoard.armed;
    const MS_TO_RPM=60/(Math.PI*0.065);
    set('linear',number(liveCmd?cmdBoard.axes[0]*4:s.velocity[0]*MS_TO_RPM,0));
    set('angular',number(liveCmd?-cmdBoard.axes[1]*1.0/100:s.velocity[1]));
    set('location',s.pose.slice(0,2).map(x=>number(x)).join(', ')+' m');
    set('yaw',number(s.pose[2]*180/Math.PI,1)+'°');
    set('headingPd',s.heading?number(s.heading.target*180/Math.PI,1)+'° / '+number(s.heading.error*180/Math.PI,1)+'° / '+number(s.heading.w,2)+' rad/s':'—');
    set('alignment',s.rms==null?'—':s.inliers+' / '+number(s.rms*1000,1)+' mm');
    set('replans',s.plans);set('feasible',c.candidates?c.accepted+' / '+c.candidates:'—');
    set('scoreLabel',sim?'仿真定位偏差':'处理圈数');
    set('positionError',sim?number(s.position_error*1000,1)+' mm':s.frames);
    const aiTried=ai.enabled&&ai.attempts>0&&['blocked','unreachable','goal','start'].includes(s.status);
    message(command==='auto'&&lease?'自主移动已启用':s.status==='running'?
      (policy.escaping?'主动脱困中 · 驶向附近开阔空地':(policy.reversing?'倒车脱困中 · 向后退出换取规划空间':(ai.reason==='tight'&&ai.attempts>0?'空间不足 · 尝试驶向附近空地':(running?'导航中 · 跟踪固定目标':s.steps?'已暂停 · 保留当前位姿':'已规划 · 等待启动')))):
      (names[s.status]||s.status)+(aiTried?' · AI 已试错 '+ai.attempts+' 次仍未通过':''),
      !['running','choose','arrived','preview','waiting'].includes(s.status));
    scheduleDraw();
  }
  function drawScene(){
    if(!active())return;
    const [g,w,h]=fit(canvas);
    if(!state||w<=16||h<=96)return;
    const s=state, n=s.occupancy.length, side=Math.min(w-16,h-(w<800?96:32));
    const cx=w/2,cy=h/2+2;
    const [ox,oy]=s.pose||[0,0];
    const scale=side/(2*viewRadius), px=s.resolution*scale;
    const left=cx-(Math.floor(n/2)*s.resolution-oy)*scale;
    const top=cy-(Math.floor(n/2)*s.resolution-ox)*scale;
    const xy=([x,y])=>[cx-(y-oy)*scale,cy-(x-ox)*scale];
    transform={cx,cy,scale,ox,oy};
    const grid=s.grid.length?s.grid:s.occupancy;
    g.imageSmoothingEnabled=false;
    g.drawImage(mapImage(s,n,grid),left,top,n*px,n*px);
    g.imageSmoothingEnabled=true;
    const extent=Math.floor(n/2)*s.resolution;
    const stride=Math.ceil(extent/8);
    for(let i=-Math.floor(extent/stride)*stride;i<=extent;i+=stride){
      const vx=cx-(i-oy)*scale, hy=cy-(i-ox)*scale;
      g.lineWidth=1;g.strokeStyle=i===0?'#99b3ce60':'#bbd9fb19';
      g.beginPath();g.moveTo(vx,top);g.lineTo(vx,top+n*px);
      g.moveTo(left,hy);g.lineTo(left+n*px,hy);g.stroke();
      if(i%(2*stride)===0&&Math.abs(i)<extent&&hy>top+6&&hy<h-10){
        g.fillStyle='#9fb7d2';g.font='12px Segoe UI';g.textAlign=left>56?'right':'left';
        g.fillText(i+' m',left>56?left-8:12,hy+4);
      }
    }
    if(s.box){
      const [x,y]=xy(s.box),size=.64*scale;
      g.fillStyle='#f69661';g.fillRect(x-size/2,y-size/2,size,size);
    }
    function line(path,color,width){
      g.strokeStyle=color;g.lineWidth=width;g.lineJoin='round';g.lineCap='round';
      g.beginPath();for(const p of path)g.lineTo(cx-(p[1]-oy)*scale,cy-(p[0]-ox)*scale);g.stroke();
    }
    function dot(point,color,radius){
      g.beginPath();g.arc(cx-(point[1]-oy)*scale,cy-(point[0]-ox)*scale,radius,0,tau);g.fillStyle=color;g.fill();
      g.lineWidth=1.5;g.strokeStyle='#e7f2ff';g.stroke();
    }
    line(s.path,'#092922',5);line(s.path,'#68efc1',2.7);
    line(s.history,'#ae91ff',3.5);
    if(s.control.prediction?.length)line([s.pose,...s.control.prediction],'#ffc370',3);
    if(s.control.target)dot(s.control.target,'#ffc370',3.5);
    if(s.goal)dot(s.goal,'#f39940',7);
    if(s.mission.via)dot(s.mission.via,'#e765bc',5);
    s.mission.queue.forEach((p,i)=>{
      dot(p,'#6146c7',9);const [x,y]=xy(p);g.fillStyle='white';g.textAlign='center';g.font='bold 11px Segoe UI';g.fillText(i+1,x,y+4);
    });
    for(const [x,y,r,v,w] of s.moving){
      line([[x,y],[x+v,y+w]],'#ff6c7b',2.5);
      g.beginPath();g.arc(...xy([x,y]),r*scale,0,tau);g.strokeStyle='#ff6c7b';g.stroke();
    }
    dot([0,0],'#7253ee',4);
    if(!s.map_info.localized||!s.frames)return;
    const [x,y]=xy(s.pose);
    g.save();g.translate(x,y);g.rotate(-s.pose[2]);
    g.beginPath();g.arc(0,0,(s.radius+s.margin)*scale,0,tau);g.strokeStyle='#c9dcf5aa';g.stroke();
    g.beginPath();g.moveTo(0,-11);g.lineTo(7,8);g.lineTo(0,5);g.lineTo(-7,8);
    g.closePath();g.fillStyle='#fff';g.fill();g.strokeStyle='#4b3b99';g.stroke();g.restore();
  }
  function pause(){
    running=false;clearTimeout(timer);
    show();
  }
  async function send(action,fields={}){
    const token=generation;
    busy=true;
    try{
      const data=await api('/api/navigation',{method:'POST',
        headers:{'X-Lidar-Plan':'1','Content-Type':'application/json'},
        body:JSON.stringify({session:state?.session,action,...fields})});
      if(generation!==token)return false;
      state=data;
      if(lease&&command==='auto'&&state.status!=='preview')lock();
      if(sim&&state.status!=='running')running=false;
      if(!sim&&state.status==='sequence')running=false;
      show();return true;
    }catch(err){
      if(generation===token){pause();message(err.message,true)}
      return false;
    }finally{if(generation===token)busy=false}
  }
  async function step(){
    if(!active()||!state||busy)return;
    const token=generation;
    if(sim){
      await send('step',{count:running?+$('loopRate').value:1});
      return;
    }
    let scan;
    if(isLive){
      await send('sensor');
      return;
    }else{
      if(cursor>=scanMeta.count){pause();message('回放结束 · 地图已保留');return}
      busy=true;
      try{
        const list=await api('/api/scan?id='+scanMeta.id+'&i='+cursor);
        if(token!==generation)return;
        scan=list[0];
      }catch(err){
        if(token===generation){pause();message(err.message,true)}
        return;
      }finally{if(token===generation)busy=false}
    }
    if(await send('scan',{index:scan.index,points:scan.points,dt:1/scanMeta.hz}))cursor=scan.index+1;
  }
  async function tick(){
    const token=generation;
    const t=performance.now();
    await step();
    if(token===generation&&active()&&running){
      clearTimeout(timer);
      const dt=sim?100:isLive?65:1000/scanMeta.hz;
      timer=setTimeout(tick,Math.max(1,dt-(performance.now()-t)));
    }
  }
  async function reset(simulation,noPrior=false,restore=false,previous=false,zone=null){
    append=false;pressed('appendGoal',false);
    if(lease)lock();
    generation++;clearTimeout(timer);running=busy=box=false;state=null;sim=simulation;
    overlay=true;cursor=0;scanMeta=meta;isLive=live;
    blind=noPrior;
    pressed('simMode',sim&&!blind);pressed('blindMode',blind);pressed('slamMode',!sim);pressed('boxMode',false);pressed('mapView',true);
    for(const id of ['loopGate','boxMode'])$(id).hidden=!sim||blind;
    $('loopRate').hidden=!sim;
    set('loopHint',blind?'仅用模拟雷达估计位姿与建图，不输入底图或里程计。点击已观测空地设置目标，逐圈更新路线。':sim?'点击空地设置固定目标。行驶时可关闭通道，或放置障碍观察绕行。浅蓝色为扫描命中，紫色为估计轨迹。':
      (isLive?'实时建图中，点击已观测空地选择目标。双向串口需另行启用移动控制。':'从当前文件第一圈开始。点击连续建图，再点击已观测空地。速度仅供预览。'));
    if(!sim&&!live&&playing)$('play').click();
    message('正在初始化');
    if(await send(restore?'restore':'new',{previous,zone,source:isLive?'live':scanMeta?.id==='default'?'default':'file',
      mode:blind?'blind':sim?'sim':'scan',radius:+$('foot').value/100,margin:+$('padding').value/100})){
      if(restore){
        sim=state.mode!=='scan';blind=state.mode==='blind';isLive=state.source==='live';
        pressed('simMode',sim&&!blind);pressed('blindMode',blind);pressed('slamMode',!sim);
        for(const id of ['loopGate','boxMode'])$(id).hidden=!sim||blind;
        $('loopRate').hidden=!sim;
        $('foot').value=Math.round(state.radius*100);$('padding').value=Math.round(state.margin*100);
        bodySettings();
        if(!sim&&!isLive){
          scanMeta=state.recording||await api('/api/meta');
          load(scanMeta);if(playing)$('play').click();
        }
        if(isLive&&!live)mode(true);
        set('loopHint','已载入保存的地图与目标。新扫描匹配后自动规划，移动输出保持锁定。');
        show();
      }
      if(!sim)await step();
      if(!sim&&isLive&&!running){running=true;tick()}
    }
  }
  function enter(){
    if(active())return;
    document.body.classList.add('planning');$('cloud').hidden=true;panel.hidden=false;
    pressed('cloudTab',false);pressed('loopTab',true);
    refreshLink();
  }
  $('loopTab').onclick=()=>{
    if(active())return;
    enter();reset(true);
  };
  window.addEventListener('atlasBoot',e=>{
    enter();
    if(e.detail.board){mode(true);$('motion').hidden=false}
    reset(!e.detail.board,false,e.detail.restore);
  });
  function exit(){
    if(!active())return;
    if(lease)lock();
    generation++;clearTimeout(timer);running=busy=false;panel.hidden=true;
    $('cloud').hidden=false;document.body.classList.remove('planning');
    pressed('loopTab',false);pressed('cloudTab',true);metrics();
  }
  $('cloudTab').addEventListener('click',exit,true);
  $('simMode').onclick=()=>reset(true);$('slamMode').onclick=()=>reset(false);
  $('blindMode').onclick=()=>reset(true,true);
  $('restart').onclick=()=>reset(sim,blind);
  $('single').onclick=()=>step();
  $('runLoop').onclick=()=>{
    if(!state)return;
    if(running){if(lease)lock();pause();return}
    if(!sim&&!isLive&&cursor>=scanMeta.count){message('已到文件末尾，请重置后再运行');return}
    running=true;show();tick();
  };
  async function change(action,value){
    if(!state)return;
    if(lease)lock();
    const token=generation;
    const resume=running;
    pause();
    while(busy&&generation===token)await new Promise(resolve=>setTimeout(resolve,12));
    if(generation!==token)return;
    if(await send(action,{value})&&resume&&(!sim||state.status==='running')){
      running=true;tick();
    }
  }
  function zones(names){
    $('zoneList').replaceChildren(...names.map(name=>new Option(name,name)));
    if(!names.length)$('zoneList').add(new Option('暂无分区',''));
    $('loadZone').disabled=!names.length;
  }
  $('openTools').onclick=async()=>{
    $('advanced').hidden=!$('advanced').hidden;
    $('openTools').setAttribute('aria-expanded',String(!$('advanced').hidden));
    if(!$('advanced').hidden)zones((await api('/api/meta')).zones);
    else {append=false;pressed('appendGoal',false);show()}
  };
  for(const id of ['searchMethod','driveMethod','recoverRoute','aiSupervise']){
    $(id).onchange=()=>change('strategy',{planner:$('searchMethod').value,controller:$('driveMethod').value,
      recovery:$('recoverRoute').checked,ai:$('aiSupervise').checked});
  }
  $('appendGoal').onclick=()=>{if(lease)lock();box=false;pressed('boxMode',false);append=!append;pressed('appendGoal',append);show()};
  for(const [id,cmd] of [['frontier','explore'],['homeGoal','home'],['clearGoals','clear']]){
    $(id).onclick=()=>{append=false;pressed('appendGoal',false);change(cmd,null)};
  }
  $('loadZone').onclick=()=>reset(false,false,true,false,$('zoneList').value);
  $('loopGate').onclick=()=>change('gate');
  $('mapView').onclick=()=>{overlay=!overlay;pressed('mapView',overlay);drawScene()};
  function viewSettings(){
    viewRadius=+$('viewRadius').value;
    progress('viewRadius');
    set('viewRadiusValue',viewRadius+' m');
    scheduleDraw();
  }
  $('viewRadius').oninput=viewSettings;
  progress('viewRadius');set('viewRadiusValue',viewRadius+' m');
  function bodySettings(){
    for(const [slider,label] of [['foot','footValue'],['padding','padValue']]){
      progress(slider);set(label,$(slider).value+' cm');
    }
  }
  $('foot').oninput=$('padding').oninput=bodySettings;
  bodySettings();
  $('boxMode').onclick=()=>{
    append=false;pressed('appendGoal',false);
    if(state?.box){change('box',null);return}
    box=!box;pressed('boxMode',box);show();
  };
  canvas.onclick=e=>{
    if(!transform||!state)return;
    const {cx,cy,scale,ox,oy}=transform;
    const p=[ox+(cy-e.offsetY)/scale,oy+(cx-e.offsetX)/scale];
    if(p.some(v=>Math.abs(v)>state.resolution*Math.floor(state.occupancy.length/2)))return;
    if(lease)lock();
    const action=box?'box':append?'append':'goal';
    box=false;pressed('boxMode',false);change(action,p);
  };
  $('saveMap').onclick=()=>{
    if(!state)return;
    const {session,...snapshot}=state;
    save(new Blob([JSON.stringify({schema:'lidar-navigation-v1',...snapshot})],{type:'application/json'}),'json');
  };
  async function persist(zone){
    if(!state)return;
    if(lease)lock();
    pause();
    while(busy)await new Promise(r=>setTimeout(r,20));
    if(await send('save',{id:scanMeta?.id,zone})){
      zones(state.zones);
      if(zone)$('zoneList').value=zone;
      notify(zone?'已保存 '+zone+' · '+state.tiles+' 块地图瓦片':'已保存，下次启动自动加载地图与目标');
    }
  }
  $('persist').onclick=()=>persist(null);
  $('saveZone').onclick=()=>{
    const name=$('zoneName').value.trim();
    if(!name)return notify('请先输入分区名称');
    if([...$('zoneList').options].some(o=>o.value===name)&&!confirm('更新同名分区 '+name+'？'))return;
    persist(name);
  };
  $('restoreMap').onclick=()=>reset(false,false,true);
  $('previousMap').onclick=()=>reset(false,false,true,true);
  $('howLoop').onclick=()=>modal('闭环导航的每一步',
    '<p><b>定位与建图</b>　点到线 ICP 将新扫描与地图匹配。新鲜轮速与陀螺仪遥测可用于 EKF 融合。恢复地图时以 AMCL 辅助跟踪。</p>'+
    '<p><b>全局规划</b>　目标固定在首圈坐标系。仿真使用已知底图叠加观测，雷达建图只在累计观测的区域规划。车体半径与余量在右侧「仿真与显示」中设置，重置后生效。</p>'+
    '<p><b>路径跟踪与避障</b>　可选择 A* 或 D* Lite。Pure Pursuit 求参考转向，DWA 或 MPC 对照地图和动态目标预测筛选速度。MPC 还估计俯仰响应。</p>'+
    '<p><b>回环与恢复</b>　重访时匹配历史关键帧并优化位姿图。加载地图后，先用新扫描寻找唯一匹配，再按保存的目标规划。</p>'+
    '<p><b>反馈</b>　每次扫描重新定位。无路径或定位失效时停止自主跟踪。文件和 SSE 仅预览，实车命令需双向串口与手动启用。</p>');
  function boardView(b){
    const usable=b?.enabled&&isLive&&!sim&&state?.source==='live';
    const armed=!!lease&&usable;
    set('linkName',!b?'只读模式 · 未连接 B 板':b.virtual?'虚拟串口 · 启用码 000000':b.connected?'B 板串口已接入':'等待 B 板串口网关');
    set('ackState',b?'A 板 '+(b.a?'✓':'—')+'　STM32 '+(b.mcu?'✓':'—')+'　速度 / 转向 '+b.axes.join(' / '):'使用 Start-Board.cmd 和 Relay.cmd 接入双向链路');
    const tm=b?.telemetry;
    set('telemetry',tm?`实测车速 ${tm.rpm>=0?'+':''}${tm.rpm.toFixed(1)} rpm（${(tm.rpm*0.01225).toFixed(2)} km/h）　偏航 ${tm.yaw>=0?'+':''}${tm.yaw.toFixed(1)}°/s　俯仰 ${tm.pitch>=0?'+':''}${tm.pitch.toFixed(1)}°`:'实测车速 —（等待 STM32 遥测）');
    set('wireState',armed?(b?.degraded?'已启用 · 蓝牙回执中断，按地图继续导航':'已启用 · 前后按住点动，左右每次调整航向 ±45°'):!usable?'仅实时串口模式可启用控制':b?.degraded?'蓝牙回执中断 · 地图跟踪中，可继续启用':b.ready?'零速回执就绪 · 输出锁定':b.reason||'等待回执');
    set('outputMode',b?.virtual?'虚拟串口 · 无实车输出':armed?'实车控制已启用':'移动输出已锁定');
    $('pin').hidden=!!b?.free;
    $('pin').disabled=armed||!usable;
    $('arm').disabled=armed||!usable||!(b?.ready||b?.degraded)||!running;
    $('follow').disabled=!armed||state.status!=='preview'||!running;
    pressed('follow',command==='auto');set('follow',command==='auto'?'停止自主移动':'启动自主移动');
    for(const button of jogButtons)button.disabled=!armed;
  }
  async function drive(cmd,extra={}){
    return api('/api/navigation',{method:'POST',headers:{'X-Lidar-Plan':'1','Content-Type':'application/json'},
      body:JSON.stringify({session:state.session,action:'drive',command:cmd,lease,...extra})});
  }
  function lock(){
    ++controlRev;lease=null;command='stop';clearInterval(pulse);
    if(state)show();
    fetch('/api/halt',{method:'POST',headers:{'X-Lidar-Plan':'1'},keepalive:true}).catch(()=>{});
  }
  async function heartbeat(){
    if(waiting||!lease)return;
    if(!active()||!running){lock();return}
    waiting=true;
    const rev=controlRev;
    try{
      const reply=await drive(command);
      if(rev===controlRev)boardView(reply.board);
    }catch(err){
      if(rev===controlRev){lock();message(err.message,true)}
    }finally{waiting=false}
  }
  $('arm').onclick=async()=>{
    const rev=++controlRev;
    try{
      const data=await drive('arm',{pin:$('pin').value});
      if(rev!==controlRev||!active()||!running){lock();return}
      lease=data.lease;command='stop';boardView(data.board);
      clearInterval(pulse);pulse=setInterval(heartbeat,90);
    }catch(err){message(err.message,true);notify(err.message)}
    finally{$('pin').value=''}
  };
  $('halt').onclick=lock;
  $('follow').onclick=()=>{command=command==='auto'?'stop':'auto';heartbeat();show()};
  $('boardPanel').onclick=()=>{
    if(lease)lock();
    $('motion').hidden=!$('motion').hidden;
    if(!$('motion').hidden&&state)boardView(state.board);
  };
  function release(){
    if(!lease||command==='auto'||command==='stop')return;
    command='stop';heartbeat();
  }
  for(const b of jogButtons){
    b.onpointerdown=e=>{
      if(!lease||!e.isPrimary||e.button!==0)return;
      b.setPointerCapture(e.pointerId);command=b.dataset.jog;heartbeat();show();
    };
    b.onpointerup=b.onpointercancel=b.onlostpointercapture=release;
    b.oncontextmenu=e=>e.preventDefault();
  }
  // 键盘方向键与屏上点动按钮共用同一套 jog：按住发指令、松开归零（需已启用控制）
  const KEYS={ArrowUp:'F',ArrowDown:'B',ArrowLeft:'L',ArrowRight:'R'};
  window.addEventListener('keydown',e=>{
    if(!lease)return;
    if(e.key==='Escape'||e.code==='Space'){e.preventDefault();lock();return}
    if(!active()||document.hidden||/INPUT|TEXTAREA|SELECT/.test(e.target?.tagName||''))return;
    const k=KEYS[e.code];
    if(k){e.preventDefault();if(command!==k){command=k;heartbeat();show()}}
  });
  window.addEventListener('keyup',e=>{const k=KEYS[e.code];if(k&&lease&&command===k)release()});
  // 切到后台/失焦：自主移动由服务端续期继续（浏览器会节流后台定时器），
  // 点动与待机仍立即锁定；关闭或刷新页面则一律停机（手动停止、Esc、空格随时可用）
  const background=()=>{if(lease&&command!=='auto')lock()};
  window.addEventListener('blur',background);
  document.addEventListener('visibilitychange',()=>{if(document.hidden)background()});
  window.addEventListener('pagehide',()=>{if(lease)lock()});
  const esc=v=>String(v??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
  const preference=(key,fallback)=>{try{return localStorage.getItem(key)||fallback}catch{return fallback}};
  const remember=(key,value)=>{try{localStorage.setItem(key,value)}catch{}};
  function linkView(info){
    let text='未连接',state='off';
    if(info?.board){
      if(info.relay?.error){text='连接异常';state='warn'}
      else if(info.connected&&info.mode==='bt'&&!info.bt_connected){text='蓝牙连接中';state='wait'}
      else if(info.connected){text=info.mode==='bt'?'已连接 · 蓝牙':'已连接 · 串口';state='on'}
      else {text='等待雷达';state='wait'}
    }
    set('linkBadge',text);
    $('linkBadge').dataset.state=state;
  }
  async function refreshLink(){
    try{const info=await api('/api/connect');linkView(info);return info}
    catch{return null}
  }
  async function attachLive(result){
    if(!live)mode(true);
    enter();
    $('motion').hidden=false;
    await reset(false,false,!!result.restore);
    notify(result.message||'设备已连接');
    refreshLink();
  }
  $('connect').onclick=async()=>{
    if(lease)lock();
    const info=await refreshLink();
    if(!info)return notify('无法读取连接状态');
    const connected=!!(info.board&&info.connected);
    let html='';
    if(connected){
      html+='<p>已连接'+(info.relay?.port?' · B 板串口 '+esc(info.relay.port):'')+
        (info.mode==='bt'?' · 蓝牙 STM32':' · B 板 ESP-NOW')+'。</p>'+
        (info.mode==='bt'&&!info.bt_connected?'<p class="linkHint">蓝牙仍在连接，请稍候。</p>':'')+
        (info.pin_required?'<p class="linkHint">当前启动方式仍需在「移动控制」输入启动终端中的启用码。</p>':
          '<p class="linkHint">可在「移动控制」中启用控制。断开后连接状态和移动输出都会锁住。</p>')+
        '<button id="linkOff">断开连接</button><button id="linkClose">关闭</button>';
    }else{
      const mode=info.mode||preference('linkMode','bt');
      const port=info.relay?.port||preference('linkPort',info.ports?.[0]?.device||'');
      const address=info.bt_address||preference('linkBt','');
      html+='<p>激光雷达与 STM32 共用 B 板串口，也可以选择蓝牙直连 STM32。连接会开启实时建图并重置当前导航会话，建议先点「保存地图与目标」。</p>'+
        '<div class="linkField"><label for="linkPort">雷达串口（B 板）</label><input id="linkPort" list="linkPorts" value="'+esc(port)+'" placeholder="COM5" autocomplete="off"></div>'+
        '<datalist id="linkPorts">'+(info.ports||[]).map(p=>'<option value="'+esc(p.device)+'">'+esc(p.description||p.device)+'</option>').join('')+'</datalist>'+
        '<div class="linkField"><label for="linkMode">STM32 链路</label><select id="linkMode">'+
        '<option value="bt"'+(mode==='bt'?' selected':'')+'>蓝牙直连（HC-04BLE）</option>'+
        '<option value="espnow"'+(mode!=='bt'?' selected':'')+'>经 B 板 ESP-NOW</option></select></div>'+
        '<div class="linkField" id="linkBtRow"><label for="linkBt">蓝牙地址</label><input id="linkBt" value="'+esc(address)+'" placeholder="XX:XX:XX:XX:XX:XX" autocomplete="off"></div>'+
        '<p class="linkHint" id="linkHint">'+(info.ports?.length?'已发现 '+(info.ports.length)+' 个串口。':'未发现串口，可手动填写，例如 COM5。')+
        ' B 板与电脑的串口为 460800 8N1。</p>'+
        '<p class="linkHint linkError" id="linkNote" hidden></p>'+
        '<button id="linkGo" class="primary">连接</button><button id="linkClose">取消</button>';
    }
    modal('连接 STM32 与激光雷达',html);
    $('linkClose').onclick=()=>$('modal').close();
    if(connected){
      $('linkOff').onclick=async()=>{
        $('linkOff').disabled=true;
        if(lease)lock();
        try{
          await api('/api/disconnect',{method:'POST',headers:{'X-Lidar-Plan':'1','Content-Type':'application/json'},body:'{}'});
          $('modal').close();
          location.reload();
        }catch(err){$('linkOff').disabled=false;notify(err.message)}
      };
      return;
    }
    const modeEl=$('linkMode'),btRow=$('linkBtRow');
    const syncMode=()=>{btRow.hidden=modeEl.value!=='bt'};
    modeEl.onchange=syncMode;syncMode();
    $('linkGo').onclick=async()=>{
      const portEl=$('linkPort'),btEl=$('linkBt'),note=$('linkNote');
      $('linkGo').disabled=true;
      note.hidden=false;note.classList.remove('linkError');note.textContent='正在连接…';
      if(lease)lock();
      try{
        const result=await api('/api/connect',{method:'POST',
          headers:{'X-Lidar-Plan':'1','Content-Type':'application/json'},
          body:JSON.stringify({port:portEl.value,mode:modeEl.value,bt:modeEl.value==='bt'?btEl.value:''})});
        remember('linkPort',portEl.value.trim().toUpperCase());
        remember('linkMode',modeEl.value);
        if(modeEl.value==='bt')remember('linkBt',btEl.value.trim());
        $('modal').close();
        await attachLive(result);
      }catch(err){
        $('linkGo').disabled=false;
        note.classList.add('linkError');note.textContent=err.message;
      }
    };
  };
  setInterval(()=>{if(active())refreshLink()},1500);
  new ResizeObserver(scheduleDraw).observe($('world'));
})();
