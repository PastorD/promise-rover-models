import * as T from 'three';

const $ = id => document.getElementById(id);

// Project world-space vectors onto the main view only. This also works
// with the Canvas renderer and leaves the stereo feed and lidar untouched.
export function wheelForces(scene, drive) {
  const toggle = $('wheel-forces'), canvas = $('force-overlay'), panel = $('force-panel');
  const ctx = canvas.getContext('2d');
  const values = drive.hubs.map(() => document.createElement('span'));
  $('force-values').replaceChildren(...values);
  const origin = new T.Vector3(), tip = new T.Vector3();
  const ink = '#101c26', mint = '#64ffe0';
  toggle.onchange = () => {
    canvas.hidden = panel.hidden = !toggle.checked;
    scene.redraw();
  };
  toggle.onchange();
  scene.onOverlay(camera => {
    if (!toggle.checked) return;
    const w = canvas.clientWidth, h = canvas.clientHeight;
    const scale = Math.min(devicePixelRatio,2);
    if (canvas.width !== Math.round(w*scale) || canvas.height !== Math.round(h*scale)) {
      canvas.width = Math.round(w*scale);
      canvas.height = Math.round(h*scale);
    }
    ctx.setTransform(scale,0,0,scale,0,0);
    ctx.clearRect(0,0,w,h);
    // About 90 cm at the nominal static load. Clip impact lengths only,
    // retaining the direction and full magnitude in the readout.
    const nominal = 150*Number($('gravity').value);
    const placed = [];
    ctx.font = 'bold 12px monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    for (const [i,{center,force,label}] of drive.hubs.entries()) {
      const n = Math.hypot(...force);
      const text = label+'  '+(drive.data.time ? Math.round(n)+' N' : '—');
      values[i].textContent = text;
      if (!drive.data.time) continue;
      origin.fromArray(center);
      tip.fromArray(force).multiplyScalar(.9/nominal).clampLength(0,1.7).add(origin);
      origin.project(camera);
      tip.project(camera);
      if (Math.abs(origin.z)>1 || Math.abs(tip.z)>1) continue;
      const x = (1+origin.x)*w/2, y = (1-origin.y)*h/2;
      const dx = (tip.x-origin.x)*w/2, dy = (origin.y-tip.y)*h/2;
      const length = Math.hypot(dx,dy);
      ctx.save();
      ctx.translate(x,y);
      ctx.rotate(Math.atan2(dy,dx));
      ctx.fillStyle = n >= .5 ? mint : '#d4dde4';
      ctx.strokeStyle = ink;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.arc(0,0,4,0,Math.PI*2);
      ctx.fill();
      ctx.stroke();
      if (length>6) {
        const head = Math.min(length*.6,12);
        ctx.beginPath();
        ctx.moveTo(0,-2);
        ctx.lineTo(length-head,-2);
        ctx.lineTo(length-head,-head/2);
        ctx.lineTo(length,0);
        ctx.lineTo(length-head,head/2);
        ctx.lineTo(length-head,2);
        ctx.lineTo(0,2);
        ctx.fill();
        ctx.stroke();
      }
      ctx.restore();

      // Use initials in narrow views. The panel always lists all six
      // values, even when wheel projections coincide or leave the view.
      const caption = w<620 ? label : text;
      const width = ctx.measureText(caption).width+12;
      const v = y+dy+(dy>0 ? 14 : -14);
      let u = x+dx;
      if (u<0 || u>w || v<11 || v>h-11) continue;
      // Leave room for the view controls in the top right corner.
      u = T.MathUtils.clamp(u,width/2+3,w-width/2-(v<160 ? 65 : 3));
      if (placed.some(p => Math.abs(p.u-u)<width+3 && Math.abs(p.v-v)<22)) continue;
      placed.push({u,v});
      ctx.fillStyle = '#101c26ed';
      ctx.beginPath();
      ctx.roundRect(u-width/2,v-10,width,20,4);
      ctx.fill();
      ctx.fillStyle = mint;
      ctx.fillText(caption,u,v);
    }
  });
}
