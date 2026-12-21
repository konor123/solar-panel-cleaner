const $=id=>document.getElementById(id), txt=(id,t)=>$(id).textContent=t, num=v=>Number.isFinite(v)?v.toFixed(2):'—'
const companyCi=$('companyCi')
companyCi.addEventListener('load',()=>{companyCi.hidden=false})
if(companyCi.naturalWidth>0)companyCi.hidden=false
const themeQuery=matchMedia('(prefers-color-scheme: dark)')
const themeBtn=$('theme')
let themePref=null
try{
 const saved=localStorage.getItem('theme')
 if(saved==='dark'||saved==='light')themePref=saved
}catch{}
function activeDark(){return themePref?themePref==='dark':themeQuery.matches}
function applyTheme(){
 const dark=activeDark()
 if(themePref)document.documentElement.dataset.theme=themePref
 else delete document.documentElement.dataset.theme
 if(themeBtn){
  themeBtn.setAttribute('aria-pressed',String(dark))
  themeBtn.title=dark?'라이트 모드로 전환':'다크 모드로 전환'
 }
 if(themePref)for(const m of document.querySelectorAll('meta[name="theme-color"]'))m.content=dark?'#11262f':'#ffffff'
 try{window.SolarixNative?.onThemeChanged?.(dark)}catch{}
}
applyTheme()
themeQuery.addEventListener('change',()=>{if(!themePref)applyTheme()})
if(themeBtn)themeBtn.onclick=()=>{
 themePref=activeDark()?'light':'dark'
 try{localStorage.setItem('theme',themePref)}catch{}
 applyTheme()
}
if(location.hash){sessionStorage.setItem('key',location.hash.slice(1));history.replaceState(null,'','/')}
let live={},trail=[],job,plan,planSegments=[],link,busy=false,auth=false,now=0
function makeTimeout(ms){
 if(typeof AbortSignal!=='undefined'&&typeof AbortSignal.timeout==='function'){
  return {signal:AbortSignal.timeout(ms),done(){}}
 }
 const controller=new AbortController()
 const timer=setTimeout(()=>controller.abort(),ms)
 return {signal:controller.signal,done(){clearTimeout(timer)}}
}
async function frameHash(blob){
 const buf=await blob.arrayBuffer()
 if(typeof crypto!=='undefined'&&crypto.subtle&&typeof crypto.subtle.digest==='function'){
  return Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',buf))).join(',')
 }
 const bytes=new Uint8Array(buf)
 let h1=0x811c9dc5,h2=0x01000193
 for(let i=0;i<bytes.length;i++){
  const b=bytes[i]
  h1=Math.imul(h1^b,0x01000193)>>>0
  h2=Math.imul(h2^((b+i)&255),0x85ebca6b)>>>0
 }
 return bytes.length+':'+h1.toString(16)+':'+h2.toString(16)
}
async function api(path,data,timeoutMs){
 const requestedAt=performance.now()
 const timeout=makeTimeout(timeoutMs||(data?13000:8500))
 try{
  const res=await fetch('/'+path,{method:data?'POST':'GET',headers:{'X-Solar':'1','Authorization':'Bearer '+(sessionStorage.getItem('key')||''),'Content-Type':'application/json'},body:data?JSON.stringify(data):undefined,signal:timeout.signal})
  auth=res.status===401
  const obj=await res.json()
  if(!res.ok)throw Error(obj.msg||(live.app_mode?'앱 연결 상태를 다시 확인하세요.':'관제 PC의 기기 연결 QR을 이용하세요.'))
  if(path==='status'&&obj.attitude){
   const age=obj.attitude.age_s
   obj.attitudeExpires=Number.isFinite(age)&&age>=0?requestedAt+2500-age*1000:0
  }
  return obj
 }finally{timeout.done()}
}
function add(el,cls,content,tag='div'){
 let v=document.createElement(tag);el.append(v);v.className=cls;v.textContent=content;return v
}
const phases={scan:'행 청소',lane_turn:'방향 전환',lane_shift:'행 이동',return:'복귀',return_turn:'복귀 회전',side_recovery:'측면 경계 대응',exit_dock:'도크 이탈',turn_uphill:'상향 회전',uphill:'업힐 청소',turn_across:'차선 회전',shift_lane:'차선 이동',turn_into_lane:'진입 회전',downhill:'다운힐 청소',turn_for_reverse:'후진 정렬',reverse_to_dock:'직선 후진 복귀',IDLE:'대기',RUNNING:'주행 중',PREPARING:'준비 중',COMPLETED:'완료',STOPPED:'정지',STOPPED_FAULT:'오류 정지',DRIVE:'주행 중'}
function draw(path,pos){
 const valid=p=>p&&Number.isFinite(p[0])&&Number.isFinite(p[1])
 const segs=planSegments.length?planSegments:(live.plan_segments||[])
 const points=path.filter(valid)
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
 const ok=live.online, enable=ok&&live.enabled&&!busy
 $('plan').disabled=!enable||live.active||live.pending
 const why=[]
 if(!ok)why.push('로봇 연결 확인 필요')
 else{
  if(live.active)why.push('현재 작업 진행 중')
  if(live.pending&&!live.active)why.push('로봇에서 시작 접수 여부 확인 중 · 중복 요청 차단')
  if(!live.encoder)why.push('엔코더 준비 미확인')
  if(!live.ros)why.push('ROS 통신 확인 필요')
  if(!live.ready&&!why.length)why.push('구동 잠금·안전 상태 또는 최신 진단 확인 필요')
  if(!live.enabled)why.push(live.app_mode?'상단에서 제어 허용 필요':'관제 PC에서 제어 허용 필요')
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
 $('arm').hidden=!live.local
 txt('arm',live.enabled?'제어 잠금':'제어 허용')
 txt('notice',!ok?'실시간 연결 필요':!live.enabled?(live.app_mode?'상단에서 10분간 작업 제어를 허용할 수 있습니다.':'관제 PC에서 10분간 제어를 허용할 수 있습니다.'):live.active?'진행 중인 작업을 확인하세요.':'청소 계획만 확인해도 로봇은 움직이지 않습니다.')
 for(const id of ['length','width','xRatio','dockExit'])if($(id))$(id).disabled=busy||!!live.active
}
const lastTilt={}
let attitudeTimer
function renderInstruments(d){
 clearTimeout(attitudeTimer)
 const remaining=(d.attitudeExpires||0)-performance.now()
 if(remaining>0)attitudeTimer=setTimeout(()=>renderInstruments(live),Math.ceil(remaining))

 for(const axis of ['roll','pitch']){
  const value=d.attitude?.[axis+'_deg']
  const valid=d.online&&remaining>0&&Number.isFinite(value)
  if(valid)lastTilt[axis]=value
  const reading=lastTilt[axis],available=Number.isFinite(reading)
  const card=document.querySelector('.tilt.'+axis)
  card.classList.toggle('available',available)
  card.style.setProperty('--angle',(available?-reading:0)+'deg')
  txt(axis+'Value',available?reading.toFixed(1)+'°':'—')
  txt(axis+'Source',valid?'IMU 추정':available?'이전값':'측정 대기')
 }
 const coverage=d.coverage
 const pct=coverage?.percent
 const valid=d.online&&Number.isFinite(pct)&&pct>=0&&pct<=100
 const meter=$('coverageMeter')
 if(valid)meter.setAttribute('aria-valuenow',pct)
 else meter.removeAttribute('aria-valuenow')
 meter.firstElementChild.style.width=(valid?pct:0)+'%'
 txt('progressValue',valid?Number(pct.toFixed(1))+'%':'—')
 txt('progressInfo',valid&&Number.isInteger(coverage.done)&&Number.isInteger(coverage.total)?
  '완료 '+coverage.done+' / '+coverage.total+'행':valid?'완료 행 기준':d.online&&!d.job?'작업 대기':'작업 정보 대기')
}
function render(){
 renderSafety()
 const d=live
 const appMode=Boolean(live.app_mode)
 txt('conn',auth?'접속 키 필요':live.online?'● 연결됨 · '+(live.via==='USB'?'USB':'Wi-Fi'):appMode&&!live.robot_host?(live.discovering?'○ 검색 중':'○ IP 미설정'):'○ 연결 끊김')
 $('conn').classList.toggle('interactive',appMode)
 if(appMode){$('conn').setAttribute('role','button');$('conn').tabIndex=0}
 else{$('conn').removeAttribute('role');$('conn').removeAttribute('tabindex')}
 $('pair').hidden=!live.local||!live.lan||appMode
 if($('connect'))$('connect').hidden=!appMode
 txt('dest',appMode?(live.online?'SC-01　·　'+live.via+':'+(live.robot_port||8091)+'　/　SOLARIX LAN':'SC-01　·　'+(live.robot_host?live.robot_host+':'+(live.robot_port||8091):'IP 미설정')):(live.online?'SC-01　·　'+live.via+':8091　/　'+(live.lan||'로컬 전용'):'SC-01'))
 const offlineMsg=appMode&&!live.robot_host?(live.discovering?'Wi-Fi에서 로봇을 자동 검색하고 있습니다…':'로봇 IP 미설정 · 상단 로봇 연결에서 IP를 입력하거나 자동 검색을 실행하세요.'):'실시간 통신 끊김 · 네트워크와 로봇 전원을 확인하세요.'
 const alert=auth?(appMode?'앱 연결 토큰 오류 · 앱을 다시 실행하세요.':'관제 PC에서 모바일 연결을 누른 뒤 QR을 스캔하세요.'):!live.online?offlineMsg:[live.active?'실제 작업 진행 중 · '+(phases[live.kind]||live.state):'',warnings().length?'진단 경고 · 상세 내용 확인 필요':'',!live.encoder?'엔코더 준비 미확인':'',live.error].filter(Boolean).join('　/　')||'실시간 상태 수신 중'
 txt('alert',alert);$('alert').className=(live.ready&&!warnings().length)?'good':''
 txt('mode',live.online?'실시간':'오프라인')
 txt('legend',planSegments.length||live.plan_segments?.length?'● 현재 위치　┄ N자 경로　━ R 후진복귀':'● 장치 추정 위치')
 renderInstruments(d)
 draw(trail,d.pos)
 $('stats').replaceChildren()
 const fields=[['작업 상태',phases[d.state]||d.state],['진행 단계',phases[d.kind]||d.kind],['현재 행',d.row?d.row+' / '+(d.rows||'—'):'—'],['방향 오차',d.heading==null?'—':num(d.heading)+'°']]
 fields.push(['구동부',d.base==='LOCKED'?'잠김':d.base],['엔코더',!d.online?'—':d.encoder?'준비':'미확인'],['진단',d.diag],['ROS',!d.online?'—':d.ros?'연결됨':'미연결'])
 for(const [k,v] of fields){const row=add($('stats'),'line',k);add(row,['미확인','FAULT','EDGE','오류 정지','정렬 오류'].includes(v)?'warn':'',v||'—','b')}
 txt('build',d.patch||'버전 미확인');txt('clock',live.online?new Date(now).toLocaleTimeString('ko-KR'):'—')
 $('ranges').replaceChildren()
 ;['전방','좌측','우측','후방'].forEach((label,j)=>{
  const i=[2,0,1,3][j],state=d.edges?.[['left','right','front','rear'][i]]
  const fault=state==='EDGE'||state==='INVALID'
  const box=add($('ranges'),fault?'edge':'',label+' · TOF'+[4,2,3,1][j])
  add(box,'',state==='DISABLED'?'꺼짐':state==='INVALID'?'—':d.sensors?.[i]??'—','b')
  if(fault)add(box,'',state==='EDGE'?'경계 감지':'측정 실패','span')
 })
 buttons()
}
async function poll(){
 try{live=await api('status');now=Date.now()}catch{live={}}
 if(!live.online||live.job!==job){trail=[];plan=null;job=live.job}
 if(live.active&&live.pos?.[0]!=null){trail.push(live.pos);if(trail.length>3600)trail.shift()}
 render();setTimeout(poll,2000)
}
$('pair').onclick=async()=>{const p=await api('pair');link=p.url;$('qr').src='data:image/png;base64,'+p.qr;txt('cert','자체 인증서 SHA-256　'+p.sha);$('modal').showModal()}
$('copy').onclick=async()=>{await navigator.clipboard.writeText(link);txt('copy','복사 완료')}
function setConnectStatus(message,cls=''){
 if(!$('connectStatus'))return
 txt('connectStatus',message)
 $('connectStatus').className=cls
}
function openConnectModal(){
 if(!$('connectModal'))return
 $('robotHost').value=live.robot_host||''
 $('robotPort').value=String(live.robot_port||8091)
 $('foundRobots').replaceChildren()
 const locked=Boolean(live.active||live.pending)
 $('saveRobot').disabled=locked
 $('scanRobot').disabled=locked
 setConnectStatus(locked?'작업 진행 또는 시작 확인 중에는 로봇 주소를 변경할 수 없습니다.':live.online?'현재 연결됨 · '+live.via+':'+(live.robot_port||8091):(live.robot_host?'저장된 주소 · '+live.robot_host+':'+(live.robot_port||8091):'로봇과 같은 Wi-Fi에서 IP를 입력하거나 자동 검색하세요.'),locked?'error':live.online?'ok':'')
 if(!$('connectModal').open)$('connectModal').showModal()
}
async function saveRobotConfig(host,port){
 const saveBtn=$('saveRobot'),scanBtn=$('scanRobot')
 if(!saveBtn||!scanBtn)return
 if(live.active||live.pending){
  setConnectStatus('작업 진행 또는 시작 확인 중에는 로봇 주소를 변경할 수 없습니다.','error')
  return
 }
 saveBtn.disabled=true;scanBtn.disabled=true
 setConnectStatus('로봇 연결 확인 중…')
 try{
  const r=await api('app/config',{host:host.trim(),port:Number(port)},10000)
  try{live=await api('status');now=Date.now()}catch{live={...live,online:false,active:false,ready:false}}
  render()
  setConnectStatus(r.msg||'저장 완료',live.online?'ok':'error')
  if(live.online&&$('connectModal').open)$('connectModal').close()
 }catch(e){
  setConnectStatus(e.message||'연결 설정 저장 실패','error')
 }finally{
  const locked=Boolean(live.active||live.pending)
  saveBtn.disabled=locked;scanBtn.disabled=locked
 }
}
if($('connect'))$('connect').onclick=openConnectModal
$('conn').onclick=()=>{if(live.app_mode)openConnectModal()}
$('conn').onkeydown=event=>{if(live.app_mode&&(event.key==='Enter'||event.key===' ')){event.preventDefault();openConnectModal()}}
if($('saveRobot'))$('saveRobot').onclick=()=>saveRobotConfig($('robotHost').value,$('robotPort').value)
if($('scanRobot'))$('scanRobot').onclick=async()=>{
 const saveBtn=$('saveRobot'),scanBtn=$('scanRobot'),list=$('foundRobots')
 if(live.active||live.pending){
  setConnectStatus('작업 진행 또는 시작 확인 중에는 로봇 주소를 변경할 수 없습니다.','error')
  return
 }
 saveBtn.disabled=true;scanBtn.disabled=true
 list.replaceChildren()
 setConnectStatus('Wi-Fi 내부망에서 로봇을 검색하고 있습니다…')
 try{
  const port=Number($('robotPort').value)||8091
  const r=await api('app/discover',{port},15000)
  const items=Array.isArray(r.robots)?r.robots:[]
  if(items.length){
   for(const item of items){
    const btn=document.createElement('button')
    btn.type='button'
    btn.textContent=item.host+':'+item.port+' · 연결 가능'
    btn.onclick=()=>{$('robotHost').value=item.host;$('robotPort').value=String(item.port);saveRobotConfig(item.host,item.port)}
    list.append(btn)
   }
   $('robotHost').value=items[0].host
   $('robotPort').value=String(items[0].port)
  }
  try{live=await api('status');now=Date.now()}catch{live={...live,online:false,active:false,ready:false}}
  render()
  setConnectStatus(r.msg||(items.length?items.length+'대 발견':'로봇을 찾지 못했습니다.'),items.length?'ok':'error')
 }catch(e){
  setConnectStatus(e.message||'자동 검색 실패','error')
 }finally{
  const locked=Boolean(live.active||live.pending)
  saveBtn.disabled=locked;scanBtn.disabled=locked
 }
}
for(const id of ['length','width','xRatio','dockExit'])if($(id))$(id).oninput=()=>{plan=null;planSegments=[];expired=false;txt('msg','');buttons()}
async function command(act,body){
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
$('arm').onclick=()=>{if(live.enabled||confirm(live.app_mode?'10분간 작업 제어를 허용합니까?':'연결 키를 가진 기기에 10분간 작업 제어를 허용합니까?'))command('enable',{on:!live.enabled})}
$('plan').onclick=()=>{
 const p={length_m:+$('length').value,width_m:+$('width').value}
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
 $('reset').disabled=!d.online||!d.local||!d.resettable||sendingStop||resetBusy
 txt('safeHint',!d.online?'통신 미확인 · 현장 비상정지 장치를 사용하세요.':!d.local?'리셋은 관제 PC에서만 가능합니다.':d.resettable?'위험이 해소된 후에만 리셋하세요.':'비상정지 잠금과 구동 차단 확인 시 리셋 가능')
 const arr=d.issues||[]
 $('faults').hidden=!arr.length
 txt('issueTitle','진단 상세 · '+arr.length+'건　'+(issues[arr[0]]||arr[0]||''))
 $('issueList').replaceChildren()
 for(const v of arr)add($('issueList'),'',(issues[v]||'진단 항목')+'　'+v)
}
async function safetyRequest(reset){
 if(reset&&(!live.local||!live.resettable||!confirm('기체의 안전과 주변을 직접 확인했습니까? 소프트웨어 비상정지 잠금을 해제합니다. 일반 FAULT는 해제되지 않습니다.')))return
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
setInterval(()=>{if(plan)buttons()},1000)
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
 const current=()=>generation===generationId&&enabled&&!document.hidden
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
     info(live.app_mode?'카메라 미리보기 연결을 사용할 수 없습니다.':'카메라 연결에는 관제 서버 업데이트가 필요합니다.')
     if(live.local&&!live.app_mode)info('기존 서버 사용 중 · dashboard 폴더의 Camera.cmd를 실행하세요.')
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
   const hash=await frameHash(blob)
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
function stopCameras(){for(const stop of cameraStops)stop();if(document.fullscreenElement)document.exitFullscreen?.().catch(()=>{})}
const mobileLayout=matchMedia('(max-width: 760px), (max-width: 950px) and (max-height: 480px)')
const mobileTabs=[...$('mobileTabs').querySelectorAll('[role="tab"]')]
let selectedTab=$('overviewTab')

function updateTabs(tab){
 selectedTab=tab
 const mobile=mobileLayout.matches
 $('mobileTabs').hidden=!mobile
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
