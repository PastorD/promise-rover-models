import * as T from 'three';
import { beachSand, lunarSoil } from './soil.js';
import { trackSurface } from './tracks.js';

const $ = id => document.getElementById(id);

// A plan-view coating keeps the lane markings flush with the terrain,
// including after the rover has driven through them. All distances in m.
function laneMap({half, lanes, sections, run, deck}) {
  const canvas = document.createElement('canvas'), n = 2048;
  canvas.width = canvas.height = n;
  const ctx = canvas.getContext('2d');
  // Seeded multiscale grain so switching material preserves the same details.
  let seed = 71;
  const noise = () => (seed = (1664525*seed+1013904223) >>> 0) / 4294967296;
  const layer = document.createElement('canvas');
  for (const size of [n, 512, 128, 32]) {
    layer.width = layer.height = size;
    const brush = layer.getContext('2d'), pixels = brush.createImageData(size,size);
    for (let k=0; k<pixels.data.length; k+=4) {
      pixels.data[k] = pixels.data[k+1] = pixels.data[k+2] = 173 + 54*noise();
      pixels.data[k+3] = 255;
    }
    brush.putImageData(pixels,0,0);
    ctx.globalAlpha = size === n ? 1 : .16;
    ctx.drawImage(layer,0,0,n,n);
  }
  ctx.globalAlpha = 1;
  ctx.translate(n/2,n/2);
  ctx.scale(n/(2*half),n/(2*half));
  ctx.textAlign = 'center';
  ctx.fillStyle = '#393836';
  ctx.font = 'bold .34px sans-serif';
  ctx.lineWidth = .065;
  for (const lane of lanes) {
    const spans = lane.angle ? [sections[0]] : sections;
    ctx.save();
    ctx.font = 'bold .55px sans-serif';
    ctx.fillText(lane.angle ? lane.angle+'°' : lane.id.toUpperCase(), 13.5, -lane.y+.2);
    ctx.restore();
    for (const section of spans) {
      const distance = lane.angle ? 2*run+deck : section.end-section.toe;
      ctx.save();
      ctx.translate(section.toe,-lane.y);
      ctx.rotate(Math.PI/2);
      ctx.strokeStyle = '#fffcf1';
      ctx.setLineDash([.46,.30]);
      for (const side of [-1,1]) {
        ctx.beginPath();
        ctx.moveTo(side*1.85,0);
        ctx.lineTo(side*1.85,-distance);
        ctx.stroke();
        ctx.fillRect(side*1.85-.32,0,.64,.085);
        ctx.fillRect(side*1.85-.32,-distance,.64,.085);
      }
      ctx.fillText(lane.angle ? lane.angle+'°' : section.wavelength.toFixed(2)+' m', 0, .45);
      ctx.restore();
    }
  }
  return canvas;
}

function bed(scene, config, heights, soil) {
  const {n, half, low, span} = config, step = 2*half/(n-1);
  const g = new T.BufferGeometry();
  const position = new T.BufferAttribute(new Float32Array(3*n*n),3);
  const indices = new Uint32Array(6*(n-1)**2);
  for (let j=0; j<n; j++) for (let i=0; i<n; i++) {
    const k = j*n+i;
    position.setXYZ(k,i*step-half,j*step-half,low+span*heights[k]);
    if (i<n-1 && j<n-1) indices.set([k,k+1,k+n+1,k,k+n+1,k+n],6*(j*(n-1)+i));
  }
  g.setAttribute('position',position);
  g.setIndex(new T.BufferAttribute(indices,1));
  g.computeVertexNormals();
  const map = new T.CanvasTexture(laneMap(config));
  map.colorSpace = T.SRGBColorSpace;
  map.anisotropy = 4;
  const material = new T.MeshStandardMaterial({map, vertexColors:true, roughness:1});
  if (scene.lite) {
    const canvas = map.image;
    material.userData.bed = canvas.getContext('2d').getImageData(0,0,canvas.width,canvas.height);
  }
  function surface(geometry) {
    const {position:p, rut} = geometry.attributes;
    const uv = new T.BufferAttribute(new Float32Array(2*p.count),2);
    const tint = new T.BufferAttribute(new Float32Array(3*p.count).fill(1),3);
    for (let i=0; i<p.count; i++) uv.setXY(i,.5+p.getX(i)/(2*half),.5+p.getY(i)/(2*half));
    geometry.setAttribute('uv',uv);
    geometry.setAttribute('color',tint);
    function refresh() {
      for (let i=0; i<p.count; i++) {
        const light = 1-.52*T.MathUtils.smoothstep(rut.getZ(i),0,.015);
        tint.setXYZ(i,light,light,light);
      }
      tint.needsUpdate = true;
    }
    return {mesh:new T.Mesh(geometry,material), refresh};
  }
  const ground = surface(g).mesh;
  scene.show(ground);
  const cull = trackSurface(soil,ground,config,null,surface);
  if (scene.lite) scene.onView(camera => cull(camera));
  const tray = new T.Mesh(new T.BoxGeometry(2*half,2*half,.35),
                         new T.MeshStandardMaterial({color:0x414c57,roughness:.9}));
  // Only draw the four sides. A solid lid would cover ruts below z = 0.
  tray.geometry.setDrawRange(0,24);
  tray.position.z = -.175;
  scene.show(tray);
  return material;
}

export function playgroundWorld(scene, config, heights, soil) {
  const {lanes,sections,run,deck} = config;
  const ground = bed(scene,config,heights,soil);
  const map = document.createElement('button');
  map.className = 'text';
  map.textContent = 'Course map';
  map.onclick = () => scene.home($('angle').value === 'map' ? 'iso' : 'map');
  $('course-note').replaceChildren('32 × 32 m · Five lanes · ',map);
  $('field-controls').hidden = false;
  $('field-controls').prepend($('gravity').parentElement);
  $('objects').hidden = true;
  $('soil-label').textContent = 'Soil preset';
  $('soil').replaceChildren(new Option('Beach sand','sand'), new Option('Lunar regolith','lunar'));
  $('soil-note').textContent = 'Changing the soil or start resets the rover and clears tracks.';
  for (const lane of lanes) $('lane').add(new Option(lane.name,lane.id));
  let section = sections[0];
  const buttons = sections.map(s => {
    const button = document.createElement('button');
    const value = document.createElement('span');
    value.textContent = s.wavelength.toFixed(2)+' m';
    button.append(s.name,value);
    button.onclick = () => { section = s; $('restart').click(); };
    $('wavelengths').append(button);
    return button;
  });
  $('lane').onchange = () => $('restart').click();
  return () => {
    const lane = lanes[$('lane').selectedIndex];
    const sand = $('soil').value === 'sand';
    ground.color.setHex(sand ? 0xf1ca94 : 0xbec2cc);
    $('wave-start').hidden = Boolean(lane.angle);
    buttons.forEach((b,i) => b.setAttribute('aria-pressed', String(sections[i]===section)));
    $('profile').textContent = lane.angle
      ? run+' m run · '+lane.height.toFixed(2)+' m rise · '+deck+' m deck' +
        (lane.angle === 25 ? ' · Traction test' : '')
      : section.cycles+' cycles · '+Math.round(100*section.height)+' cm high · Level base';
    const x = (lane.angle ? sections[0] : section).spawn;
    return {x, y:lane.y, properties:sand ? beachSand : lunarSoil};
  };
}
