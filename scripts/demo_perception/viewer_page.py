"""Browser layout; contains no ROS or robot logic."""

# /all: three images at full screen height, no scrolling. Turned 90 deg CCW like the web panel
# (the text drawn in them reads upright, the robot is at the bottom). Text opens on click.
# Live cells come from dynamixel_port's default 8767; a plan without an image dims the last one.
ALL_HTML = """<!doctype html><html lang="ko"><meta charset="utf-8">
<title>Demo viewers</title>
<style>html,body{height:100%;margin:0;overflow:hidden}
body{background:#0b0f15;color:#e6edf3;font:16px system-ui;display:grid;gap:4px;justify-content:center;
grid-template:100%/repeat(3,min((100% - 8px)/3,56.7vh))}
section{position:relative;overflow:hidden;container-type:size}
img{position:absolute;top:50%;left:50%;width:100cqh;height:100cqw;object-fit:contain;
transform:translate(-50%,-50%) rotate(-90deg)}
details{position:absolute;left:8px;right:8px;bottom:8px}
summary{width:max-content;max-width:100%;box-sizing:border-box;padding:4px 12px;border-radius:16px;
background:#0b0f15cc;cursor:pointer;font-weight:600}
details[open]{background:#0b0f15e6;border-radius:12px;max-height:70%;overflow:auto}
.text{padding:4px 14px 12px;line-height:1.5}.ok{color:#4ade80}.bad{color:#f87171}.old{color:#fbbf24}
#rows{display:grid;grid-template-columns:max-content 1fr;gap:2px 14px}
#rows b,.note{color:#a9bacb;font-weight:400}</style>
<section><img id="cell" alt=""><details><summary>셀 인식</summary>
<div class="text">실시간 영상입니다. 사진 1장마다 계산해서 네모가 흔들릴 수 있습니다.</div></details></section>
<section><img id="grasp" alt=""><details><summary>집기 계획 <span id="result">대기</span></summary>
<div class="text"><div id="rows">메뉴 2를 실행하면 나옵니다.</div>
<div class="note"><span id="grasp_age"></span>초록 셀 · 하늘 손가락 · 빨강 막힌 자리</div></div></details></section>
<section><img id="init" alt=""><details><summary>컵 <span id="init_old" class="old"></span></summary>
<div class="text" id="init_info">연결 중…</div></details></section>
<script>
const $=id=>document.getElementById(id);
const KIND={empty:'셀이 보이지 않음',unsure:'셀은 보이지만 쓸 수 없음',view:'카메라·입력 문제',
 skipped:'팔 경로가 없던 셀만 남음',objects:'잡을 수 있는 셀 없음'};
const WHY=[['angles disagree','사진마다 방향이 다름'],['frames agree','셀이 움직였거나 높이가 불안정'],
 ['skipped at','팔 경로 없음'],['detected cell overlaps','옆 셀과 겹침'],
 ['insufficient grip','가려진 쪽 때문에 깊이 부족'],['too wide','벌림 폭 부족'],
 ['body blocked','그리퍼 몸통이 걸림'],['A blocked','손가락 자리가 막힘'],['B blocked','손가락 자리가 막힘']];
const POSE={lying:'누움',standing:'세움'}, SIDE={A:'짧은 변 (A)',B:'긴 변 (B)'};
function rows(p){
 const g=p.grasp;
 if(p.ok && g) return [['셀',`${POSE[g.pose]||g.pose} · ${g.size_mm.join('×')} mm · 높이 ${g.height_mm} mm`],
  ['잡는 쪽',(SIDE[g.side]||g.side)+(g.forced?' · 옆 셀에 닿을 수 있음':'')],
  ['벌림 / 기울기',`${g.open_mm} mm / ${g.tilt_deg}°`+(g.roll_deg?` · 옆 ${g.roll_deg}°`:'')],
  ['손목 회전',`${g.turn_deg}°`],['위치 x y z',g.xyz.map(v=>v.toFixed(3)).join('  ')+' m'],
  ['사용한 사진',g.frames]];
 const cells=p.message.split(/(?=#\\d+ (?:lying|standing|only|angles|skipped))/).slice(1);
 if(!cells.length) return [['내용',p.message.slice(0,160)]];
 return cells.slice(0,6).map(c=>{const t=c.split(' neighbors ')[0], n=t.match(/^#\\d+/)[0],
  w=WHY.filter(x=>t.includes(x[0])).map(x=>x[1]);
  return [`셀 ${n} ${t.includes(' standing ')?'세움':t.includes(' lying ')?'누움':''}`,
   [...new Set(w)].join(', ')||t.slice(0,80)];});}
function show(p){
 $('result').textContent=p.ok?'성공':'실패';
 $('result').className=p.ok?'ok':'bad';
 const why=p.ok?[]:[['결과',KIND[p.message.split(':')[0]]||'실패']];
 $('rows').replaceChildren(...why.concat(rows(p)).flatMap(([k,v])=>{
  const a=document.createElement('b'), b=document.createElement('span');a.textContent=k;b.textContent=v;return [a,b];}));}
function live(img,url,wait){  // next frame only after the last one arrived
 img.onload=()=>{img.style.visibility='visible';setTimeout(next,wait);};
 img.onerror=()=>{img.style.visibility='hidden';setTimeout(next,1000);};
 const next=()=>{img.src=url+'?t='+Date.now();};next();}
live($('cell'),'http://'+location.hostname+':8767/frame',150);
live($('init'),'/depth/left_init.jpg',500);live($('grasp'),'/depth/right_grasp.jpg',500);
async function update(){try{
 const all=await (await fetch('/status',{cache:'no-store'})).json(), s=all.init, g=all.grasp;
 $('init_info').textContent=s.detail;$('init_old').textContent=s.age!==null && s.age>2?'이전 영상':'';
 if(g.plan){show(g.plan);$('grasp_age').textContent=g.plan.time+' ('+g.plan_age.toFixed(0)+'초 전) · ';
  $('grasp').style.opacity=g.age===null||g.age>g.plan_age+1?0.3:1;}
 }catch(e){$('init_old').textContent='연결 끊김';}
 setTimeout(update,500);}update();</script></html>"""

HTML ="""<!doctype html><html lang="ko"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Cup perception test</title>
<style>body{background:#151b25;color:#e6edf3;font:18px system-ui;margin:24px}
img{max-width:100%;border:1px solid #526071}pre{white-space:pre-wrap}
.note{color:#a9bacb;font-size:15px}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,360px),1fr));gap:16px}
article{min-width:0}article img{width:100%;object-fit:contain}h2{font-size:19px}small{color:#a9bacb}</style>
<h1>컵 인식 테스트</h1><p class="note">영상·인식 결과만 표시합니다. 로봇 동작 명령은 없습니다.</p>
<pre id="status">연결 중…</pre>
<div class="grid"><article><h2>초기 자세 왼손 컵 위치 (FIND_CUP 입력)</h2><small id="init_info">대기 중</small>
<img id="init" alt="초기 자세 컵 위치 대기"><p class="note">왼팔이 초기 자세일 때만 계산 · 초록/빨강 윤곽: 탁자 위 컵 높이 영역 ·
파랑 점: 입구 띠 · 자홍 원/십자: 입구 중심. VALID_INIT 값을 컵 접근에 사용합니다.</p></article>
<article><h2>헤드 depth</h2><small id="depth_head_info">대기 중</small><img id="depth_head" alt="헤드 depth 입력 대기"></article>
<article><h2>왼손 depth</h2><small id="depth_left_info">대기 중</small><img id="depth_left" alt="왼손 depth 입력 대기"></article>
<article><h2>왼손 depth — 거리 필터</h2>
<p><label>최소(cm) <input id="near" type="number" value="22" min="1" max="499" step="1" style="width:65px"></label>
<label>최대(cm) <input id="far" type="number" value="38" min="2" max="500" step="1" style="width:65px"></label>
<button onclick="setFilter()">적용</button></p><small id="filter_info">대기 중</small>
<img id="depth_filtered" alt="원본 숫자 depth 입력 대기"><p class="note">검정: 범위 밖 또는 깊이 없음. 남은 영역은 컵 확정 결과가 아닙니다.</p></article>
<article><h2>왼손 depth — 컵 후보</h2><small id="candidate_info">대기 중</small>
<img id="candidate" alt="컵 후보 입력 대기"><p class="note">빨간 사각형: 그리퍼 사이 제외 영역 · 노랑: 크기 조건을 통과한 후보 · 초록: 연속 관측된 선택 후보.
십자와 XYZ는 보이는 표면 점들의 중앙값입니다. 입구 중심이나 이동 목표가 아닙니다.</p></article>
<article><h2>왼손 입구 중심 추정</h2><small id="rim_info">대기 중</small><img id="rim" alt="입구 추정 대기">
<p class="note">파랑 점: 사용한 테두리 · 자홍 원/십자: 입구 추정. VALID일 때만 보정 액션에서 사용합니다.</p></article>
<article><h2>오른손 depth</h2><small id="depth_right_info">대기 중</small><img id="depth_right" alt="오른손 depth 입력 대기"></article></div>
<p class="note">원본 숫자 depth를 흑백으로 표시합니다. 가까울수록 밝고, 검정은 깊이 없음입니다.
필터 화면은 선택한 거리 범위만 남기며, 처리 결과의 거리 숫자는 그대로 유지합니다.
필터 전 화면의 표시 범위는 0.1~2.0m입니다.<br>
각 depth는 해당 카메라 좌표계의 영상이며 RGB와 픽셀 정렬이 보장되지 않습니다.<br>
초록 십자는 depth로 계산한 몸체 표면점입니다. 입구나 중심을 측정한 값은 아닙니다.</p>
<script>
async function setFilter(){try{
 const r=await fetch('/filter',{method:'POST',headers:{'Content-Type':'application/json'},
 body:JSON.stringify({min_m:Number(document.getElementById('near').value)/100,max_m:Number(document.getElementById('far').value)/100})});
 const s=await r.json();if(!r.ok) throw new Error(s.error);
 document.getElementById('filter_info').textContent='적용됨';
 }catch(e){document.getElementById('filter_info').textContent=e.message;}}
async function update(){try{
 const s=await (await fetch('/status',{cache:'no-store'})).json();
 document.getElementById('status').textContent='연결됨';
 for(const name of ['head','left','right']){
   const d=s.depth[name], age=d.age===null?'없음':d.age.toFixed(1)+'초';
   document.getElementById('depth_'+name+'_info').textContent=
     d.has_image?(d.encoding+' · 수신 '+age+(d.age>2?' ⚠ 오래됨':'')):'수신 대기 · '+d.topic;
   if(d.has_image) document.getElementById('depth_'+name).src='/depth/'+name+'.jpg?t='+Date.now();
 }
 const ini=s.init;
 document.getElementById('init_info').textContent=ini.detail+(ini.age!==null && ini.age>2?' ⚠ 오래됨':'');
 if(ini.has_image) document.getElementById('init').src='/depth/left_init.jpg?t='+Date.now();
 const rim=s.rim;
 document.getElementById('rim_info').textContent=rim.detail+(rim.age!==null && rim.age>2?' ⚠ 오래됨':'');
 if(rim.has_image) document.getElementById('rim').src='/depth/left_rim.jpg?t='+Date.now();
 const c=s.candidate;
 document.getElementById('candidate_info').textContent=c.detail+
   (c.age!==null && c.age>2?' ⚠ 오래된 영상':'');
 if(c.has_image) document.getElementById('candidate').src='/depth/left_candidate.jpg?t='+Date.now();
 const f=s.filter;
 document.getElementById('filter_info').textContent=
   (f.min_m*100).toFixed(0)+'~'+(f.max_m*100).toFixed(0)+'cm · '+f.detail+
   (f.age!==null && f.age>2?' ⚠ 오래된 영상':'');
 if(f.has_image) document.getElementById('depth_filtered').src='/depth/left_filtered.jpg?t='+Date.now();
 }catch(e){document.getElementById('status').textContent='뷰어 연결 끊김';}
 setTimeout(update,500);}update();</script></html>"""
