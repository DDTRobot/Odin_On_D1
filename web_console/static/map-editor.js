// Saved planning grids use PGM row order (top-down); no world/ROS transform here.
(() => {
  const $ = id => document.getElementById(id), c = $('edCanvas'), vp = $('edViewport');
  const ctx = c.getContext('2d'), picker = $('edPicker');
  let map, pixels, image, dirty = false, busy = false, history = [], stroke, scale = 1;
  let tool = 'pointer', toolLabel = '指针', message = '';
  let saveLocked = false;
  document.addEventListener('grid-editor-lock', e => {
    if (saveLocked !== e.detail) { saveLocked = e.detail; status(); }
  });
  function status() {
    $('edStatus').textContent = [map ? `${map.name} · ${map.resolution} m/格 · ${toolLabel} · ${dirty ? '未保存' : '已保存'}` : '请点击「加载地图」选择已保存的二维规划地图。', saveLocked ? '导航、建图或连接状态未就绪，暂不能保存' : '', message].filter(Boolean).join(' ｜ ');
    $('edSave').disabled = !map || busy || saveLocked; $('edUndo').disabled = !history.length || busy;
    $('edLoad').disabled = busy;
  }
  async function run(fn) {
    if (busy || stroke) return;
    busy = true; status();
    try { await fn(); } catch (err) { message = '失败：' + err.message; }
    finally { busy = false; status(); }
  }
  async function request(url, data) {
    const r = await fetch(url, data ? {method:'POST', headers:{'Content-Type':'application/json'},body:JSON.stringify(data)} : {});
    const v = await r.json(); if (!r.ok || v.ok === false) throw Error(v.error || `HTTP ${r.status}`); return v;
  }
  function redraw() {
    for (let i=0; i<pixels.length; ++i) {
      const j=i*4; image.data[j]=image.data[j+1]=image.data[j+2]=pixels[i]; image.data[j+3]=255;
    }
    ctx.putImageData(image,0,0);
  }
  function zoom(n) { if (!map) return; scale = Math.min(32,Math.max(.02,n)); c.style.width=c.width*scale+'px'; c.style.height=c.height*scale+'px'; }
  function fit() { if (map) zoom(Math.min(vp.clientWidth/c.width,vp.clientHeight/c.height)); }
  $('edFit').onclick=fit; $('edZoomIn').onclick=()=>zoom(scale*1.5); $('edZoomOut').onclick=()=>zoom(scale/1.5);
  $('edLoad').onclick = () => run(async () => {
    const {maps} = await request('/api/stack/state'); const select=$('edMaps'); select.replaceChildren();
    for (const m of maps) if (m.name !== 'empty') select.add(new Option(m.label,m.name));
    if (!select.length) throw Error('没有可编辑的已保存地图');
    picker.returnValue='cancel'; picker.showModal();
  });
  picker.onclose = () => { if (picker.returnValue !== 'load' || (dirty && !confirm('放弃未保存的编辑并加载地图？'))) return;
    loadGrid($('edMaps').value);
  };
  document.addEventListener('edit-converted-grid', e => {
    if (!dirty || confirm('放弃当前未保存的编辑？')) loadGrid(e.detail);
  });
  function loadGrid(name) {
    run(async () => {
      message='正在加载…'; status();
      const v=await request('/api/map/editor/load',{name});
      const binary=atob(v.pixels), raw=new Uint8Array(binary.length); delete v.pixels;
      for(let i=0;i<raw.length;i++) raw[i]=binary.charCodeAt(i);
      c.width=v.width; c.height=v.height; image=ctx.createImageData(c.width,c.height);
      map=v; pixels=raw; history=[]; dirty=false; message=''; $('edTargetName').value=''; c.hidden=false; redraw(); fit();
    });
  };
  const saveAs = $('edSaveAs'), targetName = $('edTargetName');
  $('edSave').onclick = () => {
    if (!map || saveLocked || busy || stroke) return;
    targetName.value = targetName.value && targetName.value !== map.name.replace(/^pair:/, '')
      ? targetName.value : map.name.replace(/^pair:/, '').slice(0, 57) + '_edited';
    saveAs.returnValue = 'cancel'; saveAs.showModal(); targetName.select();
  };
  $('edSaveCancel').onclick = () => saveAs.close('cancel');
  saveAs.onclose = () => {
    if (saveAs.returnValue !== 'save' || !map || saveLocked || busy || stroke) return;
    const name = targetName.value;
    run(async () => {
      message='正在另存…'; status(); const chunks=[];
      for(let i=0;i<pixels.length;i+=32768) chunks.push(String.fromCharCode(...pixels.subarray(i,i+32768)));
      const v=await request('/api/map/editor/save',{name:map.name,target_name:name,revision:map.revision,pixels:btoa(chunks.join(''))});
      map.name=v.name; map.revision=v.revision; dirty=false; history=[];
      message=`已另存为「${name}」，原地图未修改`;
    });
  };
  document.querySelectorAll('[data-ed-tool]').forEach(btn=>{ btn.onclick=()=>{
    if (stroke) return;
    tool=btn.dataset.edTool; toolLabel=btn.textContent; c.style.cursor=tool==='pointer'?'grab':'crosshair'; message=''; status();
  }; });
  document.querySelectorAll('[data-editor-menu] button').forEach(btn=>btn.addEventListener('click',()=>btn.closest('details').open=false));
  $('edBrush').onclick=()=>$('edSizes').showModal();
  function point(e) {
    const r=c.getBoundingClientRect(); return [Math.max(0,Math.min(c.width-1,Math.floor((e.clientX-r.left)*c.width/r.width))),Math.max(0,Math.min(c.height-1,Math.floor((e.clientY-r.top)*c.height/r.height)))];
  }
  function segment(a,b) {
    const erase=tool==='erase', value=erase?254:0, size=stroke.size;
    const steps=Math.max(1,Math.abs(b[0]-a[0]),Math.abs(b[1]-a[1]));
    const lo=-Math.floor(size/2), hi=lo+size-1, mid=(hi+lo)/2;
    for(let k=0;k<=steps;k++) {
      const x=Math.round(a[0]+(b[0]-a[0])*k/steps), y=Math.round(a[1]+(b[1]-a[1])*k/steps);
      for(let dy=lo;dy<=hi;dy++) for(let dx=lo;dx<=hi;dx++) {
        if ((dx-mid)**2+(dy-mid)**2>(size/2)**2 || x+dx<0 || x+dx>=c.width || y+dy<0 || y+dy>=c.height) continue;
        const i=(y+dy)*c.width+x+dx, old=pixels[i];
        if(old===value || (erase && (255-old)/255<=map.occupied_thresh)) continue; // preserve unknown space
        pixels[i]=value; image.data.fill(value,i*4,i*4+3); stroke.changed=true;
      }
    }
    const x=Math.min(a[0],b[0])+lo,y=Math.min(a[1],b[1])+lo;
    ctx.putImageData(image,0,0,x,y,Math.abs(a[0]-b[0])+size,Math.abs(a[1]-b[1])+size);
  }
  c.onpointerdown=e=>{
    if (!map || busy || stroke || e.button!==0) return;
    c.setPointerCapture(e.pointerId); stroke={id:e.pointerId,start:point(e),last:point(e),client:[e.clientX,e.clientY],scroll:[vp.scrollLeft,vp.scrollTop]};
    if(tool==='pointer') return;
    stroke.before=pixels.slice(); stroke.size=Math.max(1,Math.min(64,parseInt($(tool==='erase'?'edEraseSize':'edPenSize').value)||1));
    if(tool!=='line') segment(stroke.start,stroke.start);
  };
  c.onpointermove=e=>{
    if(!stroke || stroke.id!==e.pointerId) return;
    const p=point(e);
    if(tool==='pointer'){vp.scrollLeft=stroke.scroll[0]+stroke.client[0]-e.clientX; vp.scrollTop=stroke.scroll[1]+stroke.client[1]-e.clientY;}
    else if(tool==='line') { ctx.putImageData(image,0,0); ctx.strokeStyle='#008bff'; ctx.lineWidth=stroke.size; ctx.beginPath();ctx.moveTo(stroke.start[0]+.5,stroke.start[1]+.5);ctx.lineTo(p[0]+.5,p[1]+.5);ctx.stroke(); }
    else segment(stroke.last,p);
    stroke.last=p;
  };
  c.onpointerup=e=>{
    if(!stroke || stroke.id!==e.pointerId) return;
    if(tool!=='pointer') {
      if(tool==='line') ctx.putImageData(image,0,0);
      segment(tool==='line'?stroke.start:stroke.last,point(e));
      if(stroke.changed){history.push({pixels:stroke.before,dirty}); if(history.length>Math.min(20,Math.max(1,Math.floor(24e6/pixels.length)))) history.shift(); dirty=true;message='';}
    }
    stroke=null; status();
  };
  c.onlostpointercapture=()=>{ if(stroke?.before){pixels=stroke.before;redraw();} stroke=null; };
  $('edUndo').onclick=()=>{if (busy || stroke) return; const prev=history.pop(); if(prev){ pixels=prev.pixels;dirty=prev.dirty;message='';redraw();status(); }};
  window.addEventListener('beforeunload',e=>{if(dirty){e.preventDefault();e.returnValue='';}});
})();
