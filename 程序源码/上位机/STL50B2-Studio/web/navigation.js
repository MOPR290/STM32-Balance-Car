'use strict';
(() => {
  const map=$('map');
  let example=true, closed=false, choosingStart=false, start=[0,0], goal=[5.7,-5.7];
  let result=null, input=null, lastScan=null, rev=0, busy=false, pending=false;
  let transform, moving=false, traveller=null, journey=0, lastTime=0;
  let autoPair=false, resume=false;
  const visible=()=>!$('nav').hidden;
  const fmt=p=>p.map(x=>x.toFixed(1)).join(', ');
  const press=(id,value)=>$(id).setAttribute('aria-pressed',String(value));
  const msg=(text,warn=false)=>{
    set('planStatus',text);
    $('planStatus').classList.toggle('warn',warn);
  };
  function choose(isStart){
    choosingStart=isStart;
    press('pickStart',isStart);press('pickGoal',!isStart);
  }
  function display(){
    const valid=!!result?.path.length;
    $('routeSave').disabled=!valid;
    $('autoPair').disabled=!scans.length;
    $('drive').disabled=example?!valid:(!scans.length||live);
    set('drive',example?(moving?'暂停模拟':traveller&&journey>=result?.length-.001?'重新模拟':'模拟行驶'):
      live?'正在实时重算':playing?'暂停回放':'继续回放');
    set('coords',goal?'目标 ('+fmt(goal)+')':'请选择目标');
    set('mapTag',example?'已知地图 · '+(closed?'通道关闭':'通道开放'):
        (live?'实时重算':'回放重算')+(lastScan?' · 第 '+(lastScan.n??lastScan.index+1)+' 圈':''));
    set('length',valid?result.length.toFixed(2):'—');
    set('clearance',valid?result.clearance.toFixed(2):'—');
    set('elapsed',result?.ms??'—');
    set('expanded',result?.expanded.length??'—');
    if(result)msg(result.message||(result.path.length===1?'已到达目标格':'路线可达 · '+(result.path.length-1)+' 段'),!valid);
    drawMap();
  }
  function drawMap(){
    if(!visible())return;
    const [g,w,h]=fit(map);
    if(!result||w<=16||h<=94)return;
    const n=result.grid.length, mid=(n-1)/2;
    const px=Math.min(w-16,h-(w<700?94:35))/n;
    const cx=w/2,cy=h/2+(w<700?4:0), unit=px/result.step;
    transform={cx,cy,unit};
    const xy=([x,y])=>[cx-y*unit,cy-x*unit];
    const left=cx-px*n/2,top=cy-px*n/2;
    const colors={'?':'#0b1528','#':'#a6b8d5','+':'#864f47','.':'#20354b'};
    for(let i=0;i<n;i++){
      const row=result.grid[i];
      for(let j=0,k;j<n;j=k){
        k=j+1;
        while(k<n&&row[k]===row[j])k++;
        g.fillStyle=colors[row[j]];g.fillRect(left+j*px,top+i*px,(k-j)*px+.5,px+.6);
      }
    }
    if($('showSearch').checked){
      g.fillStyle='#8570ff54';
      for(const v of result.expanded)g.fillRect(left+v%n*px,top+Math.floor(v/n)*px,px,px);
    }
    for(let i=-8;i<=8;i++){
      g.lineWidth=1;g.strokeStyle=i===0?'#99b3ce60':'#bbd9fb19';
      g.beginPath();g.moveTo(cx+unit*i,top);g.lineTo(cx+unit*i,h-top+(cy-h/2)*2);
      g.moveTo(left,cy+unit*i);g.lineTo(w-left,cy+unit*i);g.stroke();
    }
    function line(path,color,width){
      g.strokeStyle=color;g.lineWidth=width;g.lineJoin='round';g.lineCap='round';
      g.beginPath();for(const p of path)g.lineTo(...xy(p));g.stroke();
    }
    line(result.path,'#092922',6);line(result.path,'#68efc1',3);
    if($('showRaw').checked)line(result.raw,'#ffe293',1.7);
    function dot(point,color,radius){
      const [x,y]=xy(point);
      g.beginPath();g.arc(x,y,radius,0,Math.PI*2);g.fillStyle=color;g.fill();
      g.lineWidth=1.5;g.strokeStyle='#e7f2ff';g.stroke();
    }
    for(const p of result.path.slice(1,-1))dot(p,'#1ea987',3);
    function mark(p,color,text){
      if(!p)return;
      dot(p,color,w<550?5:7);
      const [x,y]=xy(p);g.font='600 12px "Microsoft YaHei",sans-serif';
      g.textAlign='center';g.fillStyle='#0c152ce8';
      const py=y<top+40?y+24:y-19;
      g.fillRect(clamp(x-19,0,w-38),py-13,38,19);
      g.fillStyle='white';g.fillText(text,clamp(x,19,w-19),py+1);
    }
    mark(result.start,'#6653ef','起点');mark(result.goal,'#f39940','终点');
    const vehicle=traveller||result.start;
    const [vx,vy]=xy(vehicle);
    g.strokeStyle='#c9d5ff';g.lineWidth=1.3;
    g.beginPath();g.arc(vx,vy,input.radius*unit,0,tau);g.stroke();
    g.setLineDash([3,3]);g.beginPath();g.arc(vx,vy,(input.radius+input.margin)*unit,0,tau);g.stroke();g.setLineDash([]);
    if(traveller)dot(vehicle,'#23bcf2',5);
    if(w>690&&left>75){
      g.fillStyle='#8faac9';g.font='12px Segoe UI';g.textAlign='right';
      for(let i=-6;i<=6;i+=2)g.fillText(i+' m',left-9,cy-i*unit+4);
    }
  }
  function halt(){
    moving=false;traveller=null;journey=0;
  }
  async function replan(changed=true){
    if(!visible())return;
    if(changed){
      rev++;halt();result=null;display();msg('正在计算…');
    }
    if(busy){pending=true;return}
    const scan=scans.at(-1);
    if(!example&&!scan){
      lastScan=null;result=null;display();msg('暂无完整圈，等待点云更新',true);return;
    }
    const args={source:example?'example':'scan',start,goal,closed,auto:autoPair,
      radius:+$('foot').value/100,margin:+$('padding').value/100};
    if(!example)args.points=scan.points;
    const token=rev;
    busy=true;
    try{
      const answer=await api('/api/plan',{method:'POST',headers:{'X-Lidar-Plan':'1','Content-Type':'application/json'},body:JSON.stringify(args)});
      if(token!==rev||!visible())return;
      if(args.auto){start=answer.start;goal=answer.goal;autoPair=false}
      result=answer;lastScan=example?null:scan;input=args;display();
      if(resume&&example&&result.path.length>1)$('drive').click();
      resume=false;
    }catch(err){
      if(token===rev){result=null;display();msg('计算失败 · '+err.message,true)}
    }finally{
      busy=false;
      if(pending){pending=false;replan(false)}
    }
  }
  function source(demo){
    autoPair=resume=false;$('autoPair').hidden=demo;
    example=demo;closed=false;start=[0,0];goal=demo?[5.7,-5.7]:null;lastScan=null;
    press('example',example);press('fromScan',!example);
    $('gate').hidden=!example;set('gate','关闭通道');choose(false);
    set('planHint',example?'点击地图更换终点。试试关闭通道，比较绕行距离。模拟时切换通道，会从当前位置所在格重新规划。':
      '每圈独立建图，目标相对雷达固定。「自动选点」在最大连通空地选取两个模拟点，离线时会暂停。深色未知区禁止通行。');
    replan();
  }
  function parameters(){
    for(const [slider,label] of [['foot','footValue'],['padding','padValue']]){
      progress(slider);set(label,$(slider).value+' cm');
    }
    if(traveller)start=traveller;
    replan();
  }
  $('foot').oninput=$('padding').oninput=parameters;
  $('planTab').onclick=()=>{
    if(visible())return;
    document.body.classList.add('planning');$('cloud').hidden=true;$('nav').hidden=false;
    press('cloudTab',false);press('planTab',true);parameters();
  };
  $('cloudTab').onclick=()=>{
    if(!visible())return;
    rev++;halt();$('cloud').hidden=false;$('nav').hidden=true;document.body.classList.remove('planning');
    press('cloudTab',true);press('planTab',false);metrics();
  };
  $('example').onclick=()=>source(true);$('fromScan').onclick=()=>source(false);
  $('pickStart').onclick=()=>choose(true);$('pickGoal').onclick=()=>choose(false);
  $('showSearch').onchange=$('showRaw').onchange=drawMap;
  $('resetPlan').onclick=()=>{
    $('foot').value=20;$('padding').value=10;
    $('showSearch').checked=true;$('showRaw').checked=false;
    source(example);parameters();
  };
  $('gate').onclick=()=>{
    resume=moving;
    if(traveller)start=traveller;
    closed=!closed;set('gate',closed?'打开通道':'关闭通道');replan();
  };
  $('autoPair').onclick=()=>{
    if(!live && playing)$('play').click();
    autoPair=true;choose(false);replan();
  };
  map.onclick=e=>{
    if(!result||!transform)return;
    const {cx,cy,unit}=transform;
    const p=[(cy-e.offsetY)/unit,(cx-e.offsetX)/unit].map(x=>Math.round(x*10)/10);
    if(p.some(v=>Math.abs(v)>8))return;
    if(choosingStart){start=p;choose(false)}
    else{if(traveller)start=traveller;goal=p}
    replan();
  };
  document.addEventListener('scanupdate',()=>{
    if(visible()&&!example&&scans.at(-1)!==lastScan)replan(!scans.length);
  });
  function animate(now){
    if(!moving||!result)return;
    journey+=Math.min(.1,(now-lastTime)/1000)*1.3;lastTime=now;
    let left=journey;
    const path=result.path;
    for(let i=1;i<path.length;i++){
      const a=path[i-1],b=path[i],dist=Math.hypot(b[0]-a[0],b[1]-a[1]);
      if(left<dist){
        traveller=a.map((v,k)=>v+(b[k]-v)*left/dist);drawMap();
        requestAnimationFrame(animate);return;
      }
      left-=dist;
    }
    moving=false;traveller=path.at(-1);display();msg('模拟已到达终点');
  }
  $('drive').onclick=()=>{
    if(!example){$('play').click();display();return}
    if(!result?.path.length)return;
    if(!moving&&journey>=result.length-.001)halt();
    moving=!moving;lastTime=performance.now();display();
    if(moving)requestAnimationFrame(animate);
  };
  $('routeSave').onclick=()=>{
    if(!result?.path.length)return;
    const {points,...config}=input;
    config.start=result.start;config.goal=result.goal;
    const data={axes:'metres, x forward, y left',config,scan:lastScan?.n??lastScan?.index,
      start:result.start,goal:result.goal,path:result.path,length:result.length,clearance:result.clearance};
    save(new Blob([JSON.stringify(data,null,2)],{type:'application/json'}),'json');
  };
  $('explain').onclick=()=>modal('A* 如何找到路线',
    '<p><b>1　建图</b>　每格 10 厘米。雷达到回波之间估计为空地，白色标记障碍。深色为未知区。示例直接使用已知地图。</p>'+
    '<p><b>2　预留车身空间</b>　按圆形车体半径、额外余量和栅格误差扩张障碍与未知区。红棕区不能进入。</p>'+
    '<p><b>3　搜索</b>　A* 每次取已走距离与预计剩余距离之和最小的格子。紫色表示已搜索，斜走时不允许穿过墙角。</p>'+
    '<p><b>4　简化</b>　仅当直线触及的格子全部可通行时才删除拐点。绿线为最终路线，黄线为简化前路径。净距为栅格模型内的保守下界。</p>'+
    '<p>模拟只沿折线移动。真实移动需要定位、底盘反馈与运动控制。详见项目内《自动寻路算法》。 </p>');
  new ResizeObserver(drawMap).observe($('mapStage'));
  set('planHint','先点「关闭通道」看路线变化，再点「模拟行驶」。也可以直接在地图上更换目标。');
})();
