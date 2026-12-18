import { MathUtils, Vector3 } from 'three';

// The two horizontal/vertical vectors span half the image at unit axial depth.
// ROS optical frames look along +Z with +Y down. MuJoCo looks down -Z with +Y up.
export function opticalLens({frame,tanX,tanY}) {
  frame.updateWorldMatrix(true,false);
  const column = i => new Vector3().setFromMatrixColumn(frame.matrixWorld,i);
  return {origin:column(3), forward:column(2), right:column(0).multiplyScalar(tanX),
          up:column(1).multiplyScalar(-tanY)};
}

export function mujocoLens({position,rotation:r,fov,aspect}) {
  const tanY = Math.tan(MathUtils.degToRad(fov/2));
  const column = i => new Vector3(r[i],r[i+3],r[i+6]);
  return {origin:new Vector3().fromArray(position), forward:column(2).negate(),
          right:column(0).multiplyScalar(tanY*aspect), up:column(1).multiplyScalar(tanY)};
}

function floorRay(origin,direction) {
  return direction[2]<0 ? -origin[2]/direction[2] : Infinity;
}

export function frustum({origin,forward,right,up}, depth, ray = floorRay) {
  const center = origin.clone().addScaledVector(forward,depth);
  const at = (u,v) => center.clone().addScaledVector(right,u*depth).addScaledVector(up,v*depth);
  const edges = [], contacts = [];
  function trace(start,end) {
    const dir = end.clone().sub(start), limit = dir.length();
    dir.divideScalar(limit);
    const t = ray(start.toArray(),dir.toArray(),limit);
    const hit = t >= 0 && t <= limit;
    return {point:hit ? start.clone().addScaledVector(dir,t) : end, hit};
  }
  // Trace the four image borders from the pinhole. Where rays strike
  // something before the far plane, the highlighted line follows that
  // surface. Refine transitions to avoid cutting corners on a shallow view.
  function border(sample, count, contactsOnly=false) {
    function join(a,b,left,right,remaining) {
      if (left.hit !== right.hit && remaining) {
        const mid = (a+b)/2, split = sample(mid);
        join(a,mid,left,split,remaining-1);
        join(mid,b,split,right,remaining-1);
      } else if (left.hit && right.hit) {
        // Don't bridge a sudden depth jump, e.g. across the gap between planks.
        if (left.point.distanceTo(right.point)<Math.max(.25,depth*.14)) {
          contacts.push([left.point,right.point]);
        }
      } else if (!contactsOnly && !left.hit && !right.hit) {
        edges.push([left.point,right.point]);
      }
    }
    let prev = sample(-1);
    if (!contactsOnly) edges.push([origin,prev.point]);
    for (let i=1; i<=count; i++) {
      const t = 2*i/count-1, next = sample(t);
      join(t-2/count,t,prev,next,6);
      prev = next;
    }
  }
  for (const s of [-1,1]) {
    border(u => trace(origin,at(s*u,s)),48);
    border(v => trace(origin,at(s,-s*v)),48);
  }
  // Close the ground footprint where the adjustable far plane cuts the world.
  if (contacts.length) border(u => trace(at(u,1),at(u,-1)),48,true);
  return {origin, edges, contacts, axis:[origin,trace(origin,center).point]};
}

// Project after rendering the external view, independent of the stereo
// inset, lidar, shadows and wheel force overlay. Clip against the observer's
// near plane before division so zooming through a frustum can't mirror it.
function paint(ctx,camera,shape,color,w,h) {
  const a = new Vector3(), b = new Vector3(), near = -camera.near;
  function line([p,q]) {
    a.copy(p).applyMatrix4(camera.matrixWorldInverse);
    b.copy(q).applyMatrix4(camera.matrixWorldInverse);
    if (a.z>near && b.z>near) return;
    if (a.z>near) a.lerp(b,(near-a.z)/(b.z-a.z));
    if (b.z>near) b.lerp(a,(near-b.z)/(a.z-b.z));
    a.applyMatrix4(camera.projectionMatrix);
    b.applyMatrix4(camera.projectionMatrix);
    ctx.moveTo((a.x+1)*w/2,(1-a.y)*h/2);
    ctx.lineTo((b.x+1)*w/2,(1-b.y)*h/2);
  }
  function stroke(segments,width) {
    ctx.beginPath();
    segments.forEach(line);
    ctx.strokeStyle = '#0b1524a8';
    ctx.lineWidth = width+1.8;
    ctx.stroke();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.stroke();
  }
  ctx.lineCap = 'round';
  ctx.setLineDash([4,6]);
  stroke([shape.axis],1);
  ctx.setLineDash([]);
  stroke(shape.edges,1.45);
  stroke(shape.contacts,3.5);
}

export function frustumControls(scene, getLenses, ray) {
  const $ = id => document.getElementById(id);
  const toggle = $('frustums'), range = $('frustum-depth'), fit = $('fit-frustums');
  const canvas = $('frustum-overlay'), ctx = canvas.getContext('2d');
  const colors = ['#42daff','#ff9950'];
  // Panning, orbiting and zooming only need to reproject the world lines.
  let shapes;
  function invalidate() { shapes = undefined; }
  toggle.onchange = () => {
    fit.hidden = canvas.hidden = $('frustum-settings').hidden = !toggle.checked;
    invalidate();
    scene.redraw();
  };
  range.oninput = () => {
    $('frustum-value').textContent = range.valueAsNumber.toFixed(2)+' m';
    invalidate();
    scene.redraw();
  };
  range.onpointerup = () => range.blur();
  fit.onclick = () => {
    const lenses = getLenses(), points = [];
    for (const lens of lenses) {
      points.push(lens.origin);
      for (const x of [-1,1]) for (const y of [-1,1]) {
        const dir = lens.forward.clone().addScaledVector(lens.right,x).addScaledVector(lens.up,y);
        points.push(lens.origin.clone().addScaledVector(dir,range.valueAsNumber));
      }
    }
    scene.fitFrustums(points,lenses[0].forward);
  };
  toggle.onchange();
  range.oninput();
  scene.onOverlay(camera => {
    if (!toggle.checked) return;
    const w = canvas.clientWidth, h = canvas.clientHeight, scale = Math.min(devicePixelRatio,2);
    if (canvas.width!==Math.round(w*scale) || canvas.height!==Math.round(h*scale)) {
      canvas.width = Math.round(w*scale);
      canvas.height = Math.round(h*scale);
    }
    ctx.setTransform(scale,0,0,scale,0,0);
    ctx.clearRect(0,0,w,h);
    shapes ??= getLenses().map(lens => frustum(lens,range.valueAsNumber,ray));
    shapes.forEach((shape,i) => paint(ctx,camera,shape,colors[i],w,h));
  });
  return invalidate;
}
