const $=id=>document.getElementById(id), txt=(id,t)=>$(id).textContent=t, num=v=>Number.isFinite(v)?v.toFixed(2):'—'
if(location.hash){sessionStorage.setItem('key',location.hash.slice(1));history.replaceState(null,'','/')}
let live={},archive=false,records,at=0,rate=4,playing=false,trail=[],job,plan,planSegments=[],link,busy=false,auth=false,now=0
async function api(path,data){
 const requestedAt=performance.now()
 const res=await fetch('/'+path,{method:data?'POST':'GET',headers:{'X-Solar':'1','Authorization':'Bearer '+(sessionStorage.getItem('key')||''),'Content-Type':'application/json'},body:data?JSON.stringify(data):undefined,signal:AbortSignal.timeout(data?13000:8500)})
 auth=res.status===401
 const obj=await res.json()
 if(!res.ok)throw Error(obj.msg||'관제 PC의 기기 연결 QR을 이용하세요.')
 if(path==='status'&&obj.attitude){
  const age=obj.attitude.age_s
  obj.attitudeExpires=Number.isFinite(age)&&age>=0?requestedAt+2500-age*1000:0
 }
 return obj
}
function add(el,cls,content,tag='div'){
 let v=document.createElement(tag);el.append(v);v.className=cls;v.textContent=content;return v
}
const phases={scan:'행 청소',lane_turn:'방향 전환',lane_shift:'행 이동',return:'복귀',return_turn:'복귀 회전',side_recovery:'측면 경계 대응',exit_dock:'도크 이탈',turn_uphill:'상향 회전',uphill:'업힐 청소',turn_across:'차선 회전',shift_lane:'차선 이동',turn_into_lane:'진입 회전',downhill:'다운힐 청소',turn_for_reverse:'후진 정렬',reverse_to_dock:'직선 후진 복귀',IDLE:'대기',RUNNING:'주행 중',PREPARING:'준비 중',COMPLETED:'완료',STOPPED:'정지',STOPPED_FAULT:'오류 정지',DRIVE:'주행 중'}
function draw(path,pos){
 const valid=p=>p&&Number.isFinite(p[0])&&Number.isFinite(p[1])
 const segs=archive?[]:(planSegments.length?planSegments:(live.plan_segments||[]))
 const points=path.filter(valid)
 if(archive){
  const xs=points.map(p=>p[0]),ys=points.map(p=>p[1])
  let l=Math.min(-.5,...xs),r=Math.max(3.75,...xs),b=Math.min(-.35,...ys),t=Math.max(1.95,...ys)
  const x=v=>42+568*(r-v)/(r-l),y=v=>22+267*(t-v)/(t-b)
  let s='<defs><pattern id="mesh" width="16" height="16" patternUnits="userSpaceOnUse"><path d="M16 0H0V16" fill="none" stroke="#466577" stroke-opacity=".36"/></pattern></defs><rect x="42" y="22" width="568" height="267" rx="5" fill="#163749"/><rect x="42" y="22" width="568" height="267" fill="url(#mesh)"/>'
  for(let i=0;i<=3;i++)s+='<text x="'+x(i)+'" y="312" fill="#91b4be" text-anchor="middle" font-size="13">'+i+' m</text>'
  for(let i=0;i<=1.5;i+=.5)s+='<text x="10" y="'+(y(i)+4)+'" fill="#91b4be" font-size="13">'+i.toFixed(1)+'</text>'
  for(let i=0;i<4;i++)s+='<path d="M'+x(0)+' '+y(i*1.4/3)+'H'+x(3)+'" stroke="#98c4d8" stroke-width="2" stroke-dasharray="7 6"/>'
  if(valid(pos)){
   s+='<polyline points="'+points.map(p=>x(p[0])+','+y(p[1])).join(' ')+'" fill="none" stroke="#4fe4ba" stroke-width="3.6" stroke-linejoin="round"/><g transform="translate('+x(pos[0])+' '+y(pos[1])+') rotate('+(-Number(pos[2]||0)*180/Math.PI)+')"><circle r="18" fill="#00d098" opacity=".26"/><path d="M-12 0L9 -9 5 0 9 9Z" fill="#ffc361" stroke="#fff" stroke-width="2"/></g>'
  }
  $('plot').innerHTML=s
  txt('coord',valid(pos)?'진행 '+num(pos[0])+' m　횡 '+num(pos[1])+' m':'좌표 미수신')
  return
 }
 const segPts=[]
 for(const sg of segs){if(sg?.a)segPts.push([sg.a.x,sg.a.y]);if(sg?.b)segPts.push([sg.b.x,sg.b.y])}
 const all=[...points,...segPts,...(valid(pos)?[[pos[0],pos[1]]]:[])]
 if(segs.length||valid(pos)){
  const xs=all.map(p=>p[0]),ys=all.map(p=>p[1])
  const minX=Math.min(-3.2,...xs)-0.25,maxX=Math.max(0.25,...xs)+0.25
  const minY=Math.min(-0.2,...ys)-0.2,maxY=Math.max(2.1,...ys)+0.2
  const spanX=Math.max(0.5,maxX-minX),spanY=Math.max(0.5,maxY-minY)
  const sc=Math.min(548/spanX,250/spanY)
  const cx=46+558/2,cy=22+264/2,midX=(minX+maxX)/2,midY=(minY+maxY)/2
  const x=v=>cx+(v-midX)*sc,y=v=>cy-(v-midY)*sc
  let s='<defs><pattern id="mesh" width="16" height="16" patternUnits="userSpaceOnUse"><path d="M16 0H0V16" fill="none" stroke="#466577" stroke-opacity=".36"/></pattern></defs><rect x="42" y="22" width="568" height="267" rx="5" fill="#163749"/><rect x="42" y="22" width="568" height="267" fill="url(#mesh)"/>'
  const tickStep=spanX>5?2:1
  for(let v=Math.ceil(minX);v<=Math.floor(maxX);v+=tickStep)s+='<text x="'+x(v)+'" y="312" fill="#91b4be" text-anchor="middle" font-size="12">'+v+' m</text>'
  for(let v=0;v<=Math.ceil(maxY);v+=1)s+='<text x="12" y="'+(y(v)+4)+'" fill="#91b4be" font-size="12">'+v.toFixed(0)+'m</text>'
  for(const sg of segs){
   if(!sg?.a||!sg?.b)continue
   const isRet=sg.kind==='reverse_to_dock'
   s+='<line x1="'+x(sg.a.x)+'" y1="'+y(sg.a.y)+'" x2="'+x(sg.b.x)+'" y2="'+y(sg.b.y)+'" stroke="'+(isRet?'#ffb347':'#98c4d8')+'" stroke-width="'+(isRet?'2.6':'2')+'"'+(isRet?'':' stroke-dasharray="7 5"')+'/>'
   if(isRet){
    const mx=(x(sg.a.x)+x(sg.b.x))/2,my=y(sg.b.y)+14
    s+='<text x="'+mx+'" y="'+my+'" fill="#ffb347" text-anchor="middle" font-size="11" font-weight="bold">R 직선 후진 복귀</text>'
   }
  }
  s+='<rect x="'+(x(0)-7)+'" y="'+(y(0)-7)+'" width="14" height="14" rx="3" fill="#00d098" stroke="#fff" stroke-width="1.5"/><text x="'+(x(0)-10)+'" y="'+(y(0)-10)+'" fill="#7ee3d3" text-anchor="end" font-size="11">DOCK</text>'
  if(points.length>1)s+='<polyline points="'+points.map(p=>x(p[0])+','+y(p[1])).join(' ')+'" fill="none" stroke="#4fe4ba" stroke-width="3.4" stroke-linejoin="round"/>'
  if(valid(pos)){
   s+='<g transform="translate('+x(pos[0])+' '+y(pos[1])+') rotate('+(-Number(pos[2]||0)*180/Math.PI)+')"><circle r="16" fill="#00d098" opacity=".28"/><path d="M12 0L-9 -8 -5 0 -9 8Z" fill="#ffc361" stroke="#fff" stroke-width="2"/></g>'
  }
  $('plot').innerHTML=s
  txt('coord',valid(pos)?'X '+num(pos[0])+' m　Y '+num(pos[1])+' m':'계획 경로 미리보기')
  return
 }
 let s='<defs><pattern id="mesh" width="16" height="16" patternUnits="userSpaceOnUse"><path d="M16 0H0V16" fill="none" stroke="#466577" stroke-opacity=".36"/></pattern></defs><rect x="42" y="22" width="568" height="267" rx="5" fill="#163749"/><rect x="42" y="22" width="568" height="267" fill="url(#mesh)"/>'
 s+='<g transform="translate(320 132)" fill="#b1d7dd"><rect x="-40" y="-28" width="80" height="56" rx="9" fill="#254b5c" stroke="#87b3be"/><rect x="-34" y="-36" width="68" height="12" rx="5"/><rect x="-34" y="24" width="68" height="12" rx="5"/><rect x="-55" y="-34" width="10" height="68" rx="3" fill="#46d5b1"/><circle r="6" fill="#4edbb9"/></g><text x="320" y="213" text-anchor="middle" font-size="18" fill="white">'+(!live.online?'장치 연결 대기':live.active?'위치 수신 대기':'진행 중인 작업이 없습니다')+'</text><text x="320" y="240" text-anchor="middle" font-size="14" fill="#b1cbd6">청소 계획 확인을 누르면 세로 N자 경로가 표시됩니다</text>'
 $('plot').innerHTML=s
 txt('coord','좌표 미수신')
}
let deadline=0,expired=false
function warnings(){
 return [...new Set([...(live.issues||[]),...(live.diag==='FAULT'?['FAULT']:[])])].sort()
}
function describe(k){return k==='FAULT'?'장치 진단 FAULT':issues[k]||k}
function buttons(){
 if(plan&&Date.now()>=deadline){plan=null;expired=true;txt('msg','')}
 const ok=live.online&&!archive, enable=ok&&live.enabled&&!busy
 $('plan').disabled=!enable||live.active||live.pending
 const why=[]
 if(!ok)why.push('로봇 연결 확인 필요')
 else{
  if(live.active)why.push('현재 작업 진행 중')
  if(live.pending&&!live.active)why.push('로봇에서 시작 접수 여부 확인 중 · 중복 요청 차단')
  if(!live.encoder)why.push('엔코더 준비 미확인')
  if(!live.ros)why.push('ROS 통신 확인 필요')
  if(!live.ready&&!why.length)why.push('구동 잠금·안전 상태 또는 최신 진단 확인 필요')
  if(!live.enabled)why.push('관제 PC에서 제어 허용 필요')
 }
 $('start').disabled=!enable||!live.ready||live.active||why.length>0
 const reason=$('startWhy')
 reason.replaceChildren()
 if(why.length){
  add(reason,'','청소 시작 잠금','strong')
  for(const item of why)add(reason,'','· '+item)
 }else add(reason,'',plan?'시작 요청 가능 · 확인 후 전송':(expired?'계획 만료 · ':'')+'청소 시작을 누르면 계획을 계산하고 확인을 요청합니다.')
 const faults=warnings()
 if(faults.length){
  add(reason,'','진단 경고 · 시작 전 확인 필요','strong')
  for(const k of faults)add(reason,'','· '+describe(k))
 }
 if(plan)add(reason,'','계획 유효시간 '+Math.ceil((deadline-Date.now())/1000)+'초')
 reason.className=why.length||faults.length?'blocked':'clear'
 $('home').disabled=!enable||!live.active||!live.own
 $('stop').disabled=!ok||!(live.active&&live.own||live.pending)
 $('arm').hidden=!live.local||archive
 txt('arm',live.enabled?'제어 잠금':'제어 허용')
 txt('notice',!ok?'실시간 연결 필요':!live.enabled?'관제 PC에서 10분간 제어를 허용할 수 있습니다.':live.active?'진행 중인 작업을 확인하세요.':'청소 계획만 확인해도 로봇은 움직이지 않습니다.')
 for(const id of ['length','width','uphillScale','downhillScale','xRatio','dockExit'])if($(id))$(id).disabled=busy||!!live.active
}
let attitudeTimer
function renderInstruments(d){
 clearTimeout(attitudeTimer)
 const remaining=(d.attitudeExpires||0)-performance.now()
 if(!archive&&remaining>0)attitudeTimer=setTimeout(()=>renderInstruments(live),Math.ceil(remaining))

 for(const axis of ['roll','pitch']){
  const value=d.attitude?.[axis+'_deg']
  const valid=!archive&&d.online&&remaining>0&&Number.isFinite(value)
  const card=document.querySelector('.tilt.'+axis)
  card.classList.toggle('available',valid)
  card.style.setProperty('--angle',(valid?-value:0)+'deg')
  txt(axis+'Value',valid?value.toFixed(1)+'°':'—')
  txt(axis+'Source',valid?'IMU 추정':archive?'기록 없음':'측정 대기')
 }
 const coverage=d.coverage
 const pct=coverage?.percent
 const valid=!archive&&d.online&&Number.isFinite(pct)&&pct>=0&&pct<=100
 const meter=$('coverageMeter')
 if(valid)meter.setAttribute('aria-valuenow',pct)
 else meter.removeAttribute('aria-valuenow')
 meter.firstElementChild.style.width=(valid?pct:0)+'%'
 txt('progressValue',valid?Number(pct.toFixed(1))+'%':'—')
 txt('progressInfo',valid&&Number.isInteger(coverage.done)&&Number.isInteger(coverage.total)?
  '완료 '+coverage.done+' / '+coverage.total+'행':archive?'기록에 완료 행 정보 없음':valid?'완료 행 기준':d.online&&!d.job?'작업 대기':'작업 정보 대기')
}
function render(){
 renderSafety()
 let d=live,path=trail
 if(archive){
  let i=records.findIndex(r=>r[0]>=at);if(i<0)i=records.length-1
  const q=records[i];path=records.slice(0,i+1).map(r=>r.slice(3,6))
  d={kind:q[1],row:q[2],rows:4,pos:q.slice(3,6),sensors:q.slice(6,9),heading:q[9],edges:{right:q[10]},patch:'v63r4_custom_area_20261216',state:i===records.length-1?'STOPPED_FAULT':'DRIVE'}
  $('seek').value=at;txt('time',fmt(at)+' / '+fmt(records.at(-1)[0]))
 }
 txt('conn',auth?'접속 키 필요':live.online?'● 연결됨 · '+(live.via==='USB'?'USB':'Wi-Fi'):'○ 연결 끊김')
 $('pair').hidden=!live.local||!live.lan
 $('vendor').hidden=archive||!live.online||live.via==='USB'
 if(!$('vendor').hidden)$('vendor').href='http://'+live.via+':8090/v63r3/flat-5m5-return-precision.html'
 txt('dest',archive?'보관 기록 · c138b9e4':live.online?'SC-01　·　'+live.via+':8091　/　'+(live.lan||'로컬 전용'):'SC-01')
 let alert=auth?'관제 PC에서 모바일 연결을 누른 뒤 QR을 스캔하세요.':!live.online?'실시간 통신 끊김 · 네트워크와 로봇 전원을 확인하세요.':[live.active?'실제 작업 진행 중 · '+(phases[live.kind]||live.state):'',warnings().length?'진단 경고 · 상세 내용 확인 필요':'',!live.encoder?'엔코더 준비 미확인':'',live.error].filter(Boolean).join('　/　')||'실시간 상태 수신 중'
 if(archive)alert='기록 재생 중 · 상단 비상정지는 실장치에 전송됩니다.'+(live.active?'　|　실제 장치 작업 진행 중':'')
 txt('alert',alert);$('alert').className=(!archive&&live.ready&&!warnings().length)?'good':''
 txt('mode',archive?'기록　12.16':live.online?'실시간':'오프라인')
 txt('legend',archive?'━ 추정 경로　┄ 계획선':planSegments.length||live.plan_segments?.length?'● 현재 위치　┄ N자 경로　━ R 후진복귀':'● 장치 추정 위치')
 renderInstruments(d)
 draw(path,d.pos)
 $('stats').replaceChildren()
 const fields=[['작업 상태',phases[d.state]||d.state],['진행 단계',phases[d.kind]||d.kind],['현재 행',d.row?d.row+' / '+(d.rows||'—'):'—'],['방향 오차',d.heading==null?'—':num(d.heading)+'°']]
 if(!archive)fields.push(['구동부',d.base==='LOCKED'?'잠김':d.base],['엔코더',!d.online?'—':d.encoder?'준비':'미확인'],['진단',d.diag],['ROS',!d.online?'—':d.ros?'연결됨':'미연결'])
 else fields.push(['우측 경계',d.edges.right],['기록 종료','정렬 오류'])
 for(const [k,v] of fields){const row=add($('stats'),'line',k);add(row,['미확인','FAULT','EDGE','오류 정지','정렬 오류'].includes(v)?'warn':'',v||'—','b')}
 txt('build',d.patch||'버전 미확인');txt('clock',archive?'기록':live.online?new Date(now).toLocaleTimeString('ko-KR'):'—')
 $('ranges').replaceChildren()
 ;['전방','좌측','우측','후방'].forEach((label,j)=>{
  const i=[2,0,1,3][j],edge=d.edges?.[['left','right','front','rear'][i]]==='EDGE'
  const box=add($('ranges'),edge?'edge':'',label+' · TOF'+[4,2,3,1][j]);add(box,'',d.sensors?.[i]??'—','b');if(edge)add(box,'','경계 감지','span')
 })
 buttons()
}
async function poll(){
 try{live=await api('status');now=Date.now()}catch{live={}}
 if(!live.online||live.job!==job){trail=[];plan=null;job=live.job}
 if(live.active&&live.pos?.[0]!=null){trail.push(live.pos);if(trail.length>3600)trail.shift()}
 render();setTimeout(poll,2000)
}
const fmt=v=>Math.floor(v/60)+':'+String(Math.floor(v%60)).padStart(2,'0')
function pause(){playing=false;txt('play','재생')}
function switchMode(on){
 stopCameras()
 $('driveActions').hidden=on
 for(const side of ['front','rear'])$(side+'Panel').hidden=on
 archive=on;pause();plan=null;txt('msg','')
 updateTabs($('overviewTab'))
 for(const id of ['events','playback'])$(id).hidden=!on
 $('controls').hidden=on;$('live').className=on?'':'sel';$('log').className=on?'sel':''
 render()
}
$('live').onclick=()=>switchMode(false)
$('log').onclick=async()=>{
 try{records??=await api('replay')}catch(e){txt('alert',e.message);return}
 at=records.at(-1)[0];$('seek').max=at;$('seek').step=.01;switchMode(true)
}
$('seek').oninput=e=>{at=+$('seek').value;render()}
$('rate').onclick=()=>{rate=({1:2,2:4,4:8,8:1})[rate];txt('rate',rate+'×')}
$('play').onclick=()=>{if(playing)return pause();if(at>=records.at(-1)[0])at=0;playing=true;txt('play','일시정지')}
setInterval(()=>{if(archive&&playing){at=Math.min(at+.1*rate,records.at(-1)[0]);if(at>=records.at(-1)[0])pause();render()}},100)
for(const [s,t] of [[0,'1행 시작'],[67.23,'2행 시작'],[132.82,'3행 시작'],[200.48,'4행 시작'],[223.91,'복귀 회전'],[301.9,'우측 경계 감지'],[318.92,'우측 경계 재감지']]){
 add($('jumps'),'',fmt(s)+'　'+t,'button').onclick=()=>{
  pause();at=s;render()
  if(mobileLayout.matches){
   openTab($('overviewTab'))
   $('overviewTab').focus()
  }
 }
}
$('pair').onclick=async()=>{const p=await api('pair');link=p.url;$('qr').src='data:image/png;base64,'+p.qr;txt('cert','자체 인증서 SHA-256　'+p.sha);$('modal').showModal()}
$('copy').onclick=async()=>{await navigator.clipboard.writeText(link);txt('copy','복사 완료')}
for(const id of ['length','width','uphillScale','downhillScale','xRatio','dockExit'])if($(id))$(id).oninput=()=>{plan=null;planSegments=[];expired=false;txt('msg','');buttons()}
async function command(act,body){
 if(archive)return
 if(act!=='stop')busy=true
 buttons();txt('msg','요청 확인 중…')
 try{
  const d=await api(act,body);txt('msg',d.msg);plan=d.key||null;expired=false
  if(d.segments)planSegments=d.segments
  if(plan)deadline=Date.now()+90000
  live=await api('status');render()
 }
 catch(e){plan=null;txt('msg',e.message);try{live=await api('status');render()}catch{}}
 finally{busy=false;buttons()}
}
$('arm').onclick=()=>{if(live.enabled||confirm('연결 키를 가진 기기에 10분간 작업 제어를 허용합니까?'))command('enable',{on:!live.enabled})}
$('plan').onclick=()=>{
 const p={length_m:+$('length').value,width_m:+$('width').value}
 if($('uphillScale'))p.uphill_scale=+$('uphillScale').value
 if($('downhillScale'))p.downhill_scale=+$('downhillScale').value
 if($('xRatio'))p.x_uphill_wheel_ratio=+$('xRatio').value
 if($('dockExit'))p.dock_exit_m=+$('dockExit').value
 return command('plan',p)
}
$('start').onclick=async()=>{
 buttons()
 if($('start').disabled)return
 if(!plan)await $('plan').onclick()
 buttons()
 if(!plan||$('start').disabled)return
 const ack=warnings()
 const warning='청소 계획 '+$('msg').textContent+'\n\n'+(ack.length?ack.map(describe).join('\n')+'\n\n오류가 해소되지 않았습니다. ':'')
 if(confirm(warning+'실제 로봇이 움직일 수 있습니다. 현장 안전을 확인하고 세로 N자 제어기에 시작 요청을 보낼까요?')&&Date.now()<deadline)
   command('start',{key:plan,confirm:'start',ack})
}
$('home').onclick=()=>{if(confirm('실제 로봇을 정지·복귀시키겠습니까?'))command('return',{job:live.job,confirm:'return'})}
$('stop').onclick=()=>command('stop',{})
let sendingStop=false,resetBusy=false
const issues={EDGE_OR_FALL_RISK:'경계 또는 추락 위험',BATTERY_OR_BMS_UNAVAILABLE:'배터리 또는 BMS 데이터 미수신',TOPIC_TIMEOUT_loc:'위치 정보 시간 초과',TOPIC_TIMEOUT_base:'구동부 정보 시간 초과',TOPIC_TIMEOUT_edge:'경계 정보 시간 초과',TOPIC_TIMEOUT_act:'구동 장치 정보 시간 초과',TOPIC_TIMEOUT_vbase:'가상 구동부 정보 시간 초과',TOPIC_TIMEOUT_safety:'안전 정보 시간 초과',ESTOP_LATCHED:'비상정지 잠금됨'}
function renderSafety(){
 const d=live
 txt('pair','모바일 연결')
 txt('safeState',d.online?'실장치 · '+(d.safety||'상태 미확인')+' / '+(d.base||'—'):'실장치 연결 미확인')
 $('estop').disabled=!d.online||sendingStop
 $('reset').disabled=!d.online||!d.local||!d.resettable||archive||sendingStop||resetBusy
 txt('safeHint',!d.online?'통신 미확인 · 현장 비상정지 장치를 사용하세요.':!d.local?'리셋은 관제 PC에서만 가능합니다.':archive?'기록 재생 중에도 비상정지는 실제 로봇에 적용됩니다.':d.resettable?'위험이 해소된 후에만 리셋하세요.':'비상정지 잠금과 구동 차단 확인 시 리셋 가능')
 const arr=d.issues||[]
 $('faults').hidden=archive||!arr.length
 txt('issueTitle','진단 상세 · '+arr.length+'건　'+(issues[arr[0]]||arr[0]||''))
 $('issueList').replaceChildren()
 for(const v of arr)add($('issueList'),'',(issues[v]||'진단 항목')+'　'+v)
}
async function safetyRequest(reset){
 if(reset&&(!live.local||!live.resettable||archive||!confirm('기체의 안전과 주변을 직접 확인했습니까? 소프트웨어 비상정지 잠금을 해제합니다. 일반 FAULT는 해제되지 않습니다.')))return
 if(reset)resetBusy=true
 else sendingStop=true
 plan=null;live.enabled=false;buttons();renderSafety()
 $('safetyMsg').hidden=false
 txt('safetyMsg',reset?'리셋 요청 중':'실장치 비상정지 요청 중 · 현장에서 정지를 확인하세요.')
 try{
   const r=await api(reset?'reset':'estop',reset?{confirm:'reset'}:{})
   if(!reset||!sendingStop)txt('safetyMsg',r.msg)
   live=await api('status');now=Date.now()
 }catch{txt('safetyMsg','응답 미확인 · 현장 비상정지 장치를 사용하고 실장치 상태를 확인하세요.')}
 finally{if(reset)resetBusy=false;else sendingStop=false;render()}
}
$('estop').onclick=()=>{stopCameras();safetyRequest(false)}
$('reset').onclick=()=>safetyRequest(true)
setInterval(()=>{if(plan&&!archive)buttons()},1000)
function cameraChannel(side){
 const preview=$(side+'Preview'),toggle=$(side)
 const info=message=>txt(side+'Info',message)
 const name=side==='front'?'전방':'후방'
 const recentFrames=new Map()
 let enabled=false,generationId=0,videoRequest,videoTimer,staleTimer
 function hideFrame(message){
  preview.hidden=true
  preview.width=1
  info(message)
 }
 function setEnabled(on){
  enabled=on
  const generation=++generationId
  videoRequest?.abort()
  clearTimeout(videoTimer);clearTimeout(staleTimer)
  toggle.setAttribute('aria-pressed',String(on))
  toggle.setAttribute('aria-label',name+' 영상 '+(on?'끄기':'켜기'))
  toggle.textContent=on?'끄기':'켜기'
  hideFrame(on?'영상 수신 중…':'영상 꺼짐')
  if(!on)return
 const updates=[]
 let failures=0
 const current=()=>generation===generationId&&enabled&&!archive&&!document.hidden
 async function receive(){
  if(!current())return
  const start=performance.now(), controller=new AbortController()
  videoRequest=controller
  const deadline=setTimeout(()=>controller.abort(),2000)
  let bitmap,delay=550
  try{
   const r=await fetch('/camera/'+side,{cache:'no-store',signal:controller.signal,headers:{'X-Solar':'1',Authorization:'Bearer '+(sessionStorage.getItem('key')||'')}})
   if(r.status===404){
    if(current()){
     setEnabled(false)
     info('카메라 연결에는 관제 서버 업데이트가 필요합니다.')
     if(live.local)info('기존 서버 사용 중 · dashboard 폴더의 Camera.cmd를 실행하세요.')
    }
    return
   }
   if(r.status===204){
    delay=230
    if(current()&&preview.hidden)info('영상 갱신 지연 · 최신 화면 대기 중')
    return
   }
   if(!r.ok||!r.headers.get('Content-Type')?.startsWith('image/jpeg'))throw Error()
   const path=r.headers.get('X-Video-Path')||'LAN'
   const upstream=Number(r.headers.get('X-Video-Age-Ms')||0)
   const blob=await r.blob()
   const hash=Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',await blob.arrayBuffer()))).join(',')
   if(!current())return
   for(const [key,when] of recentFrames)if(performance.now()-when>20000)recentFrames.delete(key)
   const id=side+':'+hash
   if(recentFrames.has(id)){
    delay=preview.hidden?450:160
    if(preview.hidden)info('영상 갱신 지연 · 새 화면 대기 중')
    return
   }
   bitmap=await createImageBitmap(blob)
   if(!current())return
   const ms=performance.now()-start
   const age=Math.max(ms,upstream)
   if(controller.signal.aborted||!Number.isFinite(age)||age>=2000)throw Error()
   const now=performance.now()
   recentFrames.set(id,now)
   if(recentFrames.size>200)recentFrames.delete(recentFrames.keys().next().value)
   updates.push(now)
   while(updates.length&&now-updates[0]>4000)updates.shift()
   const rate=updates.length>1?' · '+(1000*(updates.length-1)/(now-updates[0])).toFixed(1)+' fps':''
   failures=0
   preview.width=bitmap.width;preview.height=bitmap.height
   preview.getContext('2d').drawImage(bitmap,0,0)
   preview.hidden=false
   info((side==='front'?'전방':'후방')+' · '+path+' · 수신 '+Math.round(ms)+' ms'+rate+' · 촬영 시각 미제공')
   clearTimeout(staleTimer)
   staleTimer=setTimeout(()=>{if(current())hideFrame('영상 갱신 지연 · 이전 화면 숨김')},2200-age)
   delay=Math.max(45,180-ms)
  }catch{
   delay=Math.min(2000,300*++failures)
   updates.length=0
   if(current())hideFrame('영상 수신 지연 또는 연결 끊김 · 다시 연결 중')
  }finally{
   clearTimeout(deadline);bitmap?.close()
   if(current())videoTimer=setTimeout(receive,delay)
  }
 }
 receive()
}
 toggle.onclick=()=>setEnabled(!enabled)
 preview.onclick=()=>{if(!document.fullscreenElement)preview.requestFullscreen?.().catch(()=>{});else document.exitFullscreen()}
 return ()=>setEnabled(false)
}
const cameraStops=['front','rear'].map(cameraChannel)
function stopCameras(){for(const stop of cameraStops)stop()}
const mobileLayout=matchMedia('(max-width: 760px), (max-width: 950px) and (max-height: 480px)')
const mobileTabs=[...$('mobileTabs').querySelectorAll('[role="tab"]')]
let selectedTab=$('overviewTab')

function updateTabs(tab){
 selectedTab=tab
 const mobile=mobileLayout.matches
 $('mobileTabs').hidden=!mobile
 $('camerasTab').hidden=archive
 txt('settingsTab',archive?'기록 구간':'작업 설정')
 for(const button of mobileTabs){
  const active=button===tab
  const panel=$(button.getAttribute('aria-controls'))
  button.setAttribute('aria-selected',String(active))
  button.tabIndex=active?0:-1
  panel.hidden=mobile&&!active
  if(mobile){
   panel.setAttribute('role','tabpanel')
   panel.setAttribute('aria-labelledby',button.id)
   panel.tabIndex=0
  }else{
   panel.removeAttribute('role')
   panel.removeAttribute('aria-labelledby')
   panel.removeAttribute('tabindex')
  }
 }
 if(mobile&&tab!==$('camerasTab'))stopCameras()
}

function openTab(tab){
 if(tab===selectedTab)return
 updateTabs(tab)
 if(window.scrollY>0)window.scrollTo(0,0)
}

for(const tab of mobileTabs){
 tab.onclick=()=>openTab(tab)
 tab.onkeydown=event=>{
  const visible=mobileTabs.filter(button=>!button.hidden)
  const index=visible.indexOf(tab)
  let next
  switch(event.key){
   case 'ArrowRight': next=visible[(index+1)%visible.length];break
   case 'ArrowLeft': next=visible[(index+visible.length-1)%visible.length];break
   case 'Home': next=visible[0];break
   case 'End': next=visible[visible.length-1];break
   default:return
  }
  event.preventDefault()
  openTab(next)
  next.focus()
 }
}
mobileLayout.addEventListener('change',()=>updateTabs(selectedTab))
updateTabs(selectedTab)
document.addEventListener('visibilitychange',()=>{if(document.hidden)stopCameras()})
window.addEventListener('pagehide',stopCameras)
poll()
