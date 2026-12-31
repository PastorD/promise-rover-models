import * as T from 'three';
import { beachSand, lunarSoil, looseSand } from './soil.js';
import { basaltMaterial } from './rocks.js';
import { gridIndices, trackSurface } from './tracks.js';

const $ = id => document.getElementById(id);

// A plan-view coating keeps the lane markings flush with the terrain,
// including after the rover has driven through them. All distances in m.
function laneMap({half, lanes, sections, run, deck, pile}) {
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
  ctx.fillText('ROCKS', pile.x, -1.88);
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
  for (let j=0; j<n; j++) for (let i=0; i<n; i++) {
    const k = j*n+i;
    position.setXYZ(k,i*step-half,j*step-half,low+span*heights[k]);
  }
  g.setAttribute('position',position);
  g.setIndex(new T.BufferAttribute(gridIndices(n-1),1));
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
        const d = rut.getZ(i);
        const light = 1-.52*T.MathUtils.smoothstep(d,0,.015)+.20*T.MathUtils.smoothstep(-d,0,.04);
        tint.setXYZ(i,light,light,light);
      }
      tint.needsUpdate = true;
    }
    return {mesh:new T.Mesh(geometry,material), refresh};
  }
  // Cull 4 m blocks independently in the orbit, stereo and shadow passes.
  // Copy normals from the full grid so adjacent blocks share the exact same
  // boundary lighting. Each block contains an integer number of SCM tiles.
  const block = (n-1)%64 === 0 && 64%config.tileCells === 0 ? 64 : n-1;
  const width = block+1;
  const ground = new T.Group();
  const local = gridIndices(block);
  for (let y=0; y<n-1; y+=block) for (let x=0; x<n-1; x+=block) {
    const part = new T.BufferGeometry();
    part.setIndex(new T.BufferAttribute(local.slice(),1));
    for (const name of ['position','normal']) {
      const src = g.attributes[name].array, dest = new Float32Array(3*width*width);
      for (let j=0; j<width; j++) {
        const k = 3*((y+j)*n+x);
        dest.set(src.subarray(k,k+3*width),3*j*width);
      }
      part.setAttribute(name,new T.BufferAttribute(dest,3));
    }
    ground.add(surface(part).mesh);
  }
  scene.show(ground);
  const cull = trackSurface(soil,ground,config,null,surface,block);
  if (scene.lite) scene.onView(camera => cull(camera));
  const tray = new T.Mesh(new T.BoxGeometry(2*half,2*half,.35),
                         new T.MeshStandardMaterial({color:0x414c57,roughness:.9}));
  // Only draw the four sides. A solid lid would cover ruts below z = 0.
  tray.geometry.setDrawRange(0,24);
  tray.position.z = -.175;
  scene.show(tray);
  return material;
}

function rockPile(scene, pile, drive, basalt) {
  const material = basaltMaterial(basalt);
  material.displacementMap = null;
  material.map.colorSpace = T.NoColorSpace;
  const palette = [0xce9473,0xc5ab91,0x9d9892,0xdfc9a4,0x996859,0x79787a].map(color => {
    const m = material.clone();
    m.color.setHex(color);
    return m;
  });
  const loose = [];
  pile.stones.forEach(({vertices,position,radius,tint},i) => {
    const g = new T.BufferGeometry();
    const p = new T.Float32BufferAttribute(vertices,3);
    g.setAttribute('position',p);
    g.setIndex(pile.faces);
    g.computeVertexNormals();
    const uv = new T.BufferAttribute(new Float32Array(2*p.count),2);
    for (let k=0; k<p.count; k++) {
      uv.setXY(k, i*.38+p.getX(k)+.42*p.getZ(k),.5+1.6*p.getY(k)-.7*p.getZ(k));
    }
    g.setAttribute('uv',uv);
    const mesh = new T.Mesh(g,palette[tint]);
    mesh.position.fromArray(position);
    scene.show(mesh);
    if (radius) loose.push({mesh,adr:drive.address('cobble_'+i)});
  });
  return q => {
    for (const {mesh,adr} of loose) {
      mesh.position.fromArray(q,adr);
      mesh.quaternion.set(q[adr+4],q[adr+5],q[adr+6],q[adr+3]);
    }
  };
}

export function playgroundWorld(scene, config, heights, soil, drive, basalt) {
  const {lanes,sections,run,deck,pile} = config;
  const ground = bed(scene,config,heights,soil);
  const update = rockPile(scene,pile,drive,basalt);
  const map = document.createElement('button');
  map.className = 'text';
  map.textContent = 'Course map';
  map.onclick = () => scene.home($('angle').value === 'map' ? 'iso' : 'map');
  $('course-note').replaceChildren('32 × 32 m · Five lanes · ',map);
  $('field-controls').hidden = false;
  $('field-controls').prepend($('gravity').parentElement);
  $('objects').textContent = 'Rocks';
  $('soil-label').textContent = 'Soil preset';
  const presets = {
    sand: ['Beach sand', beachSand, 0xf1ca94],
    loose: ['Very loose sand', looseSand, 0xffdcad],
    lunar: ['Lunar regolith', lunarSoil, 0xbec2cc]
  };
  $('soil').replaceChildren(...Object.entries(presets).map(([key,[name]]) => new Option(name,key)));
  for (const lane of lanes) $('lane').add(new Option(lane.name,lane.id));
  $('lane').add(new Option('Rock pile','rocks'));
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
  function start() {
    const [,properties,color] = presets[$('soil').value];
    ground.color.setHex(color);
    $('soil-moved').hidden = properties !== looseSand;
    $('soil-note').textContent = properties === looseSand
      ? 'Try Wheel tracks to see sand pushed ahead and to the sides. Reset clears the ridges.'
      : 'Changing the soil or start resets the rover and clears tracks.';
    const rocks = $('lane').value === 'rocks';
    const lane = lanes.find(l => l.id === $('lane').value);
    $('wave-start').hidden = rocks || Boolean(lane.angle);
    if (rocks) {
      $('profile').textContent = 'Loose stones in front of an embedded rock pile';
      return {x:pile.spawn, y:0, properties};
    }
    buttons.forEach((b,i) => b.setAttribute('aria-pressed', String(sections[i]===section)));
    $('profile').textContent = lane.angle
      ? run+' m run · '+lane.height.toFixed(2)+' m rise · '+deck+' m deck' +
        (lane.angle === 25 ? ' · Traction test' : '')
      : section.cycles+' cycles · '+Math.round(100*section.height)+' cm high · Level base';
    const x = (lane.angle ? sections[0] : section).spawn;
    return {x, y:lane.y, properties};
  }
  return {start,update};
}
