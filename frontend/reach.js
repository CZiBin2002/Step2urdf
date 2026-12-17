import * as THREE from 'three';

const templateKey = 'step2urdf.xrTemplate';
const format = n => Number(n.toFixed(1));
const fields = [
  ['height', '台面高度', 'mm', 0, 250], ['angle', '前倾角', '°', 0, 35],
  ['lift', '提升距离', 'mm', 10, 120], ['inset', '方块中心距台边', 'mm', 20, 175],
  ['distance', '车体原点至方块中心', 'mm', 120, 400],
];

function passes(rows) {
  const groups = [];
  for (const {x, reason} of rows) {
    if (reason || x % 5) continue;
    const last = groups.at(-1);
    if (last && last[1] + 5 === x) last[1] = x;
    else groups.push([x,x]);
  }
  return groups;
}

function intervals(rows, offset=0) {
  return passes(rows).map(([a,b]) => a === b ? format(a-offset) :
    format(a-offset) + '–' + format(b-offset)).join(' / ');
}

function parking(res, opt) {
  const {nose} = res.metrics;
  const x = res.selected;
  const ref = opt.height ? '台边' : '方块近面';
  const offset = nose + (opt.height ? opt.inset : 20);
  const span = intervals(res.tested,offset);
  const range = passes(res.tested).find(([a,b]) => x >= a && x <= b);
  const mm = v => format(v) + ' mm';
  const row = (title,value) => '<div class="reach-row"><span>'+title+'</span><b>'+value+'</b></div>';
  let html = '<section class="parking"><div class="reach-row"><b>车头 → '+ref+'</b><strong>'+
    (x == null ? '—' : mm(x-offset))+'</strong></div>';
  if (span) html += row('净距通过区间',span+' mm');
  if (x != null) {
    if (opt.height) html += row('车头 → 方块近面',mm(x-nose-20));
    html += row('车头 → 方块中心',mm(x-nose));
    if (x-offset < 0) html += '<small>负值表示水平投影重叠</small>';
  }
  if (res.route && range) {
    const [a,b] = range;
    html += row('选点前后余量','前进 '+mm(x-a)+' · 后退 '+mm(b-x));
    html += '<small>按 5 mm 采样，假设横向及航向对正</small>';
  }
  if (res.route) {
    html += '<label>实测车头到'+ref+' · mm<input id="actual-gap" type="number" min="0" step="0.1" placeholder="估算停车偏差"></label>' +
      '<output id="adjust" aria-live="polite"></output>';
  }
  return html + '</section>';
}

function drawGap(group,res,opt) {
  const from = res.metrics.nose / 1000;
  const to = (res.selected - (opt.height ? opt.inset : 20)) / 1000;
  const y = -.143, z = .007;
  const vertices = [];
  const line = (a,b) => vertices.push(new THREE.Vector3(...a), new THREE.Vector3(...b));
  line([from,y,z],[to,y,z]);
  for (const x of [from,to]) {
    line([x,y-.009,z],[x,y+.009,z]);
    line([x,y,z],[x,x===from ? -.052 : opt.height ? -.12 : -.02,z]);
  }
  const ruler = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(vertices),
    new THREE.LineBasicMaterial({color:0xffce7b,depthTest:false,transparent:true,depthWrite:false}));
  ruler.renderOrder = 20;
  group.add(ruler);
  const canvas = document.createElement('canvas');
  canvas.width=448; canvas.height=92;
  const ctx=canvas.getContext('2d');
  ctx.fillStyle='#101b25';
  ctx.beginPath(); ctx.roundRect(1,1,446,90,20); ctx.fill();
  ctx.font='bold 42px sans-serif'; ctx.fillStyle='#ffce7b'; ctx.textAlign='center';
  ctx.fillText((opt.height ? '台边 ' : '近面 ') + format((to-from)*1000)+' mm',224,61);
  const map=new THREE.CanvasTexture(canvas);
  map.colorSpace=THREE.SRGBColorSpace;
  const label=new THREE.Sprite(new THREE.SpriteMaterial({map,depthTest:false,depthWrite:false}));
  label.renderOrder=21;
  label.position.set((from+to)/2,y-.031,z);
  label.scale.set(.119,.0245,1);
  group.add(label);
}
// Keep validation graphics out of the editable model, pose and exported meshes.
function overlay(viewer, result, opt) {
  if (!viewer) return {};
  const group = new THREE.Group();
  group.applyMatrix4(new THREE.Matrix4().set(...result.world.flat()));
  viewer.scene.add(group);
  const box = (width, depth, height, color, x, y, z) => {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(width,depth,height),
      new THREE.MeshStandardMaterial({ color, roughness: .65 }));
    mesh.position.set(x,y,z);
    group.add(mesh);
    return mesh;
  };
  function dots(values, color, size, opacity) {
    const geo = new THREE.BufferGeometry().setFromPoints(values.map(p => new THREE.Vector3(...p)));
    const points = new THREE.Points(geo, new THREE.PointsMaterial({
      size, color, transparent: true, opacity, depthWrite: false, sizeAttenuation: false,
    }));
    group.add(points);
    return points;
  }
  const cloud = dots(result.cloud, '#68bef8', 3, .6);
  for (const ok of [false, true]) {
    dots(result.tested.filter(s => !s.reason === ok).map(s => [s.x/1000,-.224,.004]),
      ok ? '#35efbe' : '#ad6264', ok ? 6 : 3, ok ? 1 : .76);
  }
  const h = opt.height/1000, x = result.selected/1000;
  let block;
  if (result.selected) {
    drawGap(group,result,opt);
    if (h) box(.2,.24,h,'#425d75',x-opt.inset/1000+.1,0,h/2);
    block = box(.04,.04,.04,'#ff7325',x,0,h+.02);
    if (result.route) {
      const path = result.route.stages.slice(3,5).flatMap(step => step.frames.map(f => new THREE.Vector3(...f.slice(6,9))));
      group.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(path),
        new THREE.LineBasicMaterial({color:'#6df5d2'})));
    }
  }
  return {
    cloud,
    show(frame, carried) {
      if (!block) return;
      if (carried) block.position.fromArray(frame, 6);
      else block.position.set(x,0,h+.02);
      block.rotation.z = frame[9];
    },
    dispose() {
      viewer.scene.remove(group);
      group.traverse(o => { if (!o.isSprite) o.geometry?.dispose(); o.material?.map?.dispose(); o.material?.dispose(); });
    },
  };
}

export function reachPanel(ctx) {
  const { target, project, id, viewer, request, show, restore, adopt } = ctx;
  let active = true, graphics, frameId, run = 0, fitted = false;
  let opt = {height:0, angle:20, lift:55, inset:45, distance:null};
  const el = selector => target.querySelector(selector);
  const stop = () => {
    cancelAnimationFrame(frameId);
    graphics?.dispose();
    graphics = null;
    restore();
  };
  function cleanup() { active = false; stop(); }
  function frameView(result) {
    if (fitted || !viewer) return;
    const basis = new THREE.Matrix4().set(...result.world.flat());
    const focus = new THREE.Vector3(.098, 0, result.metrics.tip / 2400).applyMatrix4(basis);
    const direction = new THREE.Vector3(.38,-1,.34).transformDirection(basis);
    viewer.controls.target.copy(focus);
    viewer.camera.position.copy(focus).addScaledVector(direction, 1.17 / Math.min(1,viewer.camera.aspect));
    viewer.controls.update();
    fitted = true;
  }
  if (!project.links.length) {
    target.innerHTML = '<div class="reach"><h3>复用 XR 装配</h3><p>导入同系列 STEP 后，从已验证的工程继承关节、零位和分组。支持车身改形和机械臂整体平移。零件清单或转轴改变时请手动核对。</p>' +
      '<label>模板工程 ID<input id="reference" placeholder="32 位工程 ID"></label><button id="apply" class="button primary wide">匹配装配</button><p id="note"></p></div>';
    el('#reference').value = localStorage.getItem(templateKey) || '';
    el('#apply').onclick = async () => {
      const value = el('#reference').value.trim();
      if (!/^[0-9a-f]{32}$/.test(value)) { el('#note').textContent='请输入已配置 XR 关节的本地工程 ID。'; return; }
      el('#apply').disabled = true;
      el('#note').textContent = '正在匹配几何和装配位置…';
      try {
        const data = await request('template/' + value, {});
        if (active && confirm('已匹配 ' + data.project.links.length + ' 个 Link。机械臂在 CAD 坐标中平移 [' + data.offset.join(', ') + '] mm。应用到当前工程并重算质量？可撤销。')) adopt(data.project);
      } catch (e) { if (active) el('#note').textContent=e.message; }
      finally { if (active) el('#apply').disabled = false; }
    };
    return cleanup;
  }
  target.innerHTML = '<div class="reach"><div class="reach-head"><h3>正前方抓取</h3><span>XR · 40 mm 方块</span></div>' +
    '<div class="reach-quick"><button>地面直抓</button><button>地面斜抓</button><button>40 mm 台面</button></div>' +
    '<form id="scan"><div class="reach-fields">' + fields.map(([name,label,unit,min,max]) =>
      '<label>' + label + ' · ' + unit + '<input type="number" min="'+min+'" max="'+max+'" step="1" name="'+name+'" ' +
      (name==='distance' ? 'placeholder="自动选点"' : 'required')+'></label>').join('') +
    '</div><button class="button primary wide" id="measure">测算抓取范围</button></form>' +
    '<div id="out" aria-live="polite"></div><details><summary>验证条件与装配模板</summary>' +
    '<p>金色标尺表示初始水平净距，从车头前缘量到方块近面，有台面时量到台边。车头取 base_link 最前端。按车体 X 轴每 5 mm 测一点，范围 150–350 mm。蓝点为夹爪中心无台面采样，绿色为通过点，红色为未通过点。台面为 200 × 240 mm，离车头至少 10 mm。</p>' +
    '<p>使用 CAD 网格、当前零位和模型限位。夹爪闭合到 0.39 rad 后假定夹住方块，底座转动约 31° 再返回。未验证摩擦、扭矩和真机行程。</p>' +
    '<button id="remember" class="button secondary wide">用作下次导入的装配模板</button><p id="saved"></p></details></div>';
  const form = el('#scan');
  const out = el('#out');
  function fill() {
    for (const [key] of fields) form.elements[key].value = opt[key] ?? '';
    form.elements.inset.disabled = false;
  }
  function playback(res) {
    const stages = res.route.stages;
    const total = stages.reduce((a,b) => a+b.seconds,0);
    const play = el('#play'), slider = el('#timeline'), stage = el('#stage');
    const toggle = el('#cloud');
    let time=0, start, playing=false;
    const draw = () => {
      let t=time;
      let current=stages[0];
      for (const s of stages) {
        current=s;
        if (t<=s.seconds || s===stages.at(-1)) break;
        t-=s.seconds;
      }
      const progress = Math.min(1,t/current.seconds);
      const frames=current.frames;
      const u=progress*progress*(3-2*progress)*(frames.length-1);
      const i=Math.min(Math.floor(u),frames.length-2);
      const f=frames[i].map((v,j)=>v+(frames[i+1][j]-v)*(u-i));
      show(Object.fromEntries(res.joints.map((id,k)=>[id,f[k]])));
      graphics.show?.(f,current.attached);
      stage.textContent=current.label + ' · TCP 高 ' + Math.round(1000*f[8]) + ' mm';
      slider.value=time;
    };
    const pause = () => { cancelAnimationFrame(frameId); playing=false; play.textContent=time>=total?'重播':'播放'; };
    const update = now => {
      time=Math.min(total, (now-start)/1000);
      draw();
      if (time>=total) { pause(); return; }
      frameId=requestAnimationFrame(update);
    };
    slider.max=total;
    slider.oninput=()=>{pause();time=+slider.value;draw();};
    play.onclick=()=>{
      if (playing) return pause();
      if (time>=total) time=0;
      playing=true; play.textContent='暂停';
      toggle.checked=false;
      if (graphics.cloud) graphics.cloud.visible=false;
      start=performance.now()-time*1000;
      frameId=requestAnimationFrame(update);
    };
    draw();
  }
  function result(res) {
    frameView(res);
    if (!localStorage.getItem(templateKey)) localStorage.setItem(templateKey,id);
    const {shoulder,tip}=res.metrics;
    const span=intervals(res.tested);
    const reason=res.tested.find(p=>p.x===res.selected)?.reason;
    out.innerHTML='<div class="reach-result"><small>车体原点至方块中心 · 通过区间 / mm</small><strong>'+(span || '未找到通过点')+'</strong>' +
      '<div class="reach-bars"></div><div class="reach-scale"><span>150</span><span>250</span><span>350</span></div></div>' +
      parking(res,opt) +
      (res.route ? '<div class="reach-row"><b>选点 '+res.selected+' mm</b><span>关节余量 '+res.route.margin+'°</span></div>' +
      '<div class="reach-row"><button id="play" class="button secondary">播放</button><span id="stage"></span></div>' +
      '<input id="timeline" type="range" aria-label="抓取回放进度" min="0" step=".01" value="0">' : '<p class="reach-error"></p>') +
      '<div class="reach-row"><span>肩轴高 '+format(shoulder)+' mm</span><span>指尖高 '+format(tip)+' mm</span></div>' +
      '<label class="reach-row"><span>显示可达点云</span><input id="cloud" type="checkbox" checked></label>' +
      '<details><summary>查看未通过原因</summary><div id="failed"></div></details>';
    if (res.route) {
      const input=el('#actual-gap');
      const goal=res.selected-res.metrics.nose-(opt.height ? opt.inset : 20);
      input.oninput=()=>{
        const delta=format(input.valueAsNumber-goal);
        const valid=Number.isFinite(delta) && input.valueAsNumber>=0;
        el('#adjust').textContent=!valid ? '' : delta===0 ? '与选点一致' :
          '对准选点需'+(delta>0 ? '前进 ' : '后退 ')+Math.abs(delta)+' mm';
      };
    }
    if (!res.route) el('.reach-error').textContent=reason || '请调整台面高度、前倾角或提升距离。';
    for (const s of res.tested) {
      if (s.reason) {
        const row=document.createElement('p');row.textContent=s.x+' mm · '+s.reason;el('#failed').append(row);
      }
      if (s.x%5) continue;
      const b=document.createElement('button');
      b.title=s.x+' mm · 车头到方块近面 '+format(s.x-res.metrics.nose-20)+' mm · '+(s.reason || '通过，点击回放');
      b.className=(s.reason?'':'ok ')+(s.x===res.selected?'current':'');
      b.ariaLabel=b.title;
      b.onclick=()=>{form.elements.distance.value=s.x;form.requestSubmit();};
      el('.reach-bars').append(b);
    }
    const compare = document.createElement('button');
    compare.type = 'button';
    compare.className = 'button secondary wide';
    compare.textContent = '对比 6 种台面高度';
    const chart = document.createElement('div');
    compare.onclick = async () => {
      const ticket = run;
      compare.disabled = true;
      chart.innerHTML = '<p>台高　　车头到方块近面通过区间 / mm</p>';
      try {
        for (const height of [0,20,40,60,80,100]) {
          if (!active || ticket !== run) return;
          const data = height === opt.height ? res : await request('reach', {
            project, ...opt, height, distance:null,
          });
          if (!active || ticket !== run) return;
          const row=document.createElement('button');
          row.className='reach-compare';
          row.innerHTML='<span>'+ (height || '地面') +'</span><b>'+ (intervals(data.tested,data.metrics.nose+20) || '无通过点') +'</b>';
          row.onclick=()=>{opt={...opt,height,distance:null};fill();form.requestSubmit();};
          chart.append(row);
        }
      } catch (e) { chart.textContent=e.message; }
      finally { compare.disabled=false; }
    };
    out.querySelector('details').before(compare, chart);
    graphics=overlay(viewer,res,opt);
    el('#cloud').onchange=e=>{if(graphics.cloud)graphics.cloud.visible=e.target.checked;};
    if (res.route) playback(res);
    if (!viewer) out.prepend('WebGL 不可用，仅显示测算结果。');
  }
  function invalidate() {
    ++run; stop(); out.replaceChildren(); el('#measure').disabled=false;
  }
  form.oninput=invalidate;
  form.onsubmit=async e=>{
    e.preventDefault();invalidate();const ticket=run;
    for (const [key] of fields) opt[key]=form.elements[key].value==='' ? null : +form.elements[key].value;

    el('#measure').disabled=true;
    out.textContent='正在检查装配、碰撞与转运路径…';
    try {
      const data=await request('reach',{project,...opt});
      if (active && run===ticket) result(data);
    } catch (e) { if (active && run===ticket) out.textContent=e.message; }
    finally { if (active && run===ticket) el('#measure').disabled=false; }
  };
  target.querySelectorAll('.reach-quick button').forEach((btn,i)=>{
    btn.onclick=()=>{opt={height:i===2?40:0,angle:i?20:0,lift:55,inset:45,distance:null};fill();form.requestSubmit();};
  });
  el('#remember').onclick=()=>{localStorage.setItem(templateKey,id);el('#saved').textContent='已记录模板 '+id;};
  fill();
  form.requestSubmit();
  return cleanup;
}
