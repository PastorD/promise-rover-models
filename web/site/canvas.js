// Canvas 2D fallback for browsers without WebGL 2. Use the same Three.js scene,
// camera and link transforms with the lower-detail meshes produced by gltfpack.
import * as T from 'three';
import { terrainLight } from './solar.js';

// Both views reuse projected vertices across differently shaded meshes.
// Keep their shape fixed so the rasterizer always reads the same fields.
class Vertex extends T.Vector3 {
  light = 0; beam = 0; reflectance = 0;
  q = 0; u = 0; v = 0;
  wx = 0; wy = 0; wz = 0;
  tx = 0; ty = 0;
}

export function canvasRenderer(canvas, axes, colors, sensor = false) {
  const ctx = canvas.getContext('2d');
  let image, depth, width, height;
  function setSize(w, h) {
    const scale = sensor ? 1 : Math.min(1.5, Math.sqrt(1600000 / (w*h)));
    width = canvas.width = Math.max(1, Math.round(w*scale));
    height = canvas.height = Math.max(1, Math.round(h*scale));
    image = ctx.createImageData(width, height);
    depth = new Float32Array(width * height);
  }

  function visibility(field, x, y) {
    const {data, width:n} = field.map.image;
    const fx = (x*.01 + field.half)*field.scale, fy = (y*.01 + field.half)*field.scale;
    if (fx<0 || fy<0 || fx>=n-1 || fy>=n-1) return lunar.daylight;
    const i = Math.floor(fx), j = Math.floor(fy), k = j*n+i;
    const u = fx-i, v = fy-j;
    const a = data[k]*(1-u) + data[k+1]*u;
    const b = data[k+n]*(1-u) + data[k+n+1]*u;
    const t = Math.max(0, Math.min(1, (((1-v)*a+v*b)/255-.15)/.7));
    return lunar.daylight*t*t*(3-2*t);
  }

  // Rocks use the same packed material as WebGL. Project the Sun into the
  // local tangent frame at each vertex and sample the normal per pixel.
  function basalt(rock, offset, a, b, c, w, u, v, sunlight) {
    const n = rock.normalMap.image.data;
    const dx = (n[offset]-128)/127, dy = (n[offset+1]-128)/127, dz = (n[offset+2]-128)/127;
    const direct = dx*(a.tx*w+b.tx*u+c.tx*v) + dy*(a.ty*w+b.ty*u+c.ty*v) +
                   dz*(a.light*w+b.light*u+c.light*v);
    return .19*lunar.fill + .94*Math.sqrt(Math.max(0, direct)*sunlight);
  }

  function channel(light, albedo, beam) {
    return Math.sqrt(light*light + 255*albedo*beam/(1+beam));
  }

  // Interpolate depth and lighting in screen space. A depth buffer keeps
  // overlapping suspension parts correct even as the camera or joints move.
  function triangle(a, b, c, color, grain, soil, rock, terrain, bed) {
    if (a.z < -1 || b.z < -1 || c.z < -1 || a.z > 1 || b.z > 1 || c.z > 1) return;
    const left = Math.max(0, Math.ceil(Math.min(a.x, b.x, c.x)));
    const right = Math.min(width - 1, Math.floor(Math.max(a.x, b.x, c.x)));
    const top = Math.max(0, Math.ceil(Math.min(a.y, b.y, c.y)));
    const bottom = Math.min(height - 1, Math.floor(Math.max(a.y, b.y, c.y)));
    if (left > right || top > bottom) return;
    const bx = b.x-a.x, by = b.y-a.y, cx = c.x-a.x, cy = c.y-a.y;
    const det = bx*cy - by*cx;
    if (Math.abs(det) < .001) return;
    const pixels = image.data;
    // At grazing angles long, thin faces can cover only a few pixels of a
    // screen-sized bounding box. Bound each scanline by the two active edges.
    const trim = right-left > 12 && (right-left)*(bottom-top) > Math.abs(det)*2;
    let lo = a, mid = b, hi = c;
    if (trim) {
      if (lo.y > mid.y) { const t = lo; lo = mid; mid = t; }
      if (mid.y > hi.y) { const t = mid; mid = hi; hi = t; }
      if (lo.y > mid.y) { const t = lo; lo = mid; mid = t; }
    }
    for (let y = top; y <= bottom; y++) {
      let start = left, end = right;
      if (trim) {
        const edge = y < mid.y ? lo : hi;
        const x0 = lo.x + (hi.x-lo.x)*(y-lo.y)/(hi.y-lo.y);
        const x1 = y === mid.y ? mid.x : mid.x + (edge.x-mid.x)*(y-mid.y)/(edge.y-mid.y);
        // Round outward and leave exact pixel coverage to the original test.
        start = Math.max(left, Math.floor(Math.min(x0,x1)));
        end = Math.min(right, Math.ceil(Math.max(x0,x1)));
      }
      for (let x = start; x <= end; x++) {
        const u = ((x-a.x)*cy - (y-a.y)*cx) / det;
        const v = ((y-a.y)*bx - (x-a.x)*by) / det;
        if (u < 0 || v < 0 || u + v > 1) continue;
        const w = 1 - u - v, offset = y*width + x;
        const z = a.z*w + b.z*u + c.z*v;
        if (z >= depth[offset]) continue;
        depth[offset] = z;
        let light = 255 * (a.light*w + b.light*u + c.light*v);
        let beam = 0, albedo = 255;
        if (bed) {
          const q = w*a.q+u*b.q+v*c.q;
          const tx = Math.max(0,Math.min(bed.width-1,Math.floor((w*a.u+u*b.u+v*c.u)/q)));
          const ty = Math.max(0,Math.min(bed.height-1,Math.floor((w*a.v+u*b.v+v*c.v)/q)));
          light *= bed.data[4*(ty*bed.width+tx)]/255;
        } else if (soil || terrain) {
          const divisor = w*a.q + u*b.q + v*c.q;
          beam = (w*a.beam+u*b.beam+v*c.beam)/divisor;
          let sunlight = lunar.daylight;
          if (terrain && sunlight) {
            sunlight *= terrainLight(terrain, (w*a.wx+u*b.wx+v*c.wx)/divisor,
              (w*a.wy+u*b.wy+v*c.wy)/divisor, (w*a.wz+u*b.wz+v*c.wz)/divisor);
          }
          if (soil || rock) {
            const tx = (w*a.u + u*b.u + v*c.u)/divisor;
            const ty = (w*a.v + u*b.v + v*c.v)/divisor;
            if (soil) {
              const index = ((Math.floor(ty)&511)*512+(Math.floor(tx)&511))*4;
              albedo = grain[index]*(w*a.reflectance+u*b.reflectance+v*c.reflectance)/divisor;
              light = 255*Math.sqrt((.007*lunar.fill+light/255*visibility(soil,tx,ty))*albedo/255);
            } else {
              const {width, height, data} = rock.map.image;
              const i = (Math.min(height-1, Math.max(0, Math.floor(ty*height)))*width +
                         (Math.floor(tx*width) & (width-1)))*4;
              albedo = data[i];
              light = albedo*basalt(rock, i, a, b, c, w, u, v, sunlight);
            }
          } else light = 255*.23*lunar.fill + light*Math.sqrt(sunlight);
        }
        pixels[offset*4] = color.r*(beam>0 ? channel(light,albedo,.025*beam) : light);
        pixels[offset*4+1] = color.g*(beam>0 ? channel(light,albedo,.10*beam) : light);
        pixels[offset*4+2] = color.b*(beam>0 ? channel(light,albedo,beam) : light);
        pixels[offset*4+3] = 255;
      }
    }
  }

  const projection = new T.Matrix4(), mvp = new T.Matrix4(), normals = new T.Matrix3();
  const frustum = new T.Frustum();
  const sun = new T.Vector3(4, -3, 6).normalize(), normal = new T.Vector3();
  const color = new T.Color(), points = [];
  const tangent = new T.Vector3(), bitangent = new T.Vector3(), world = new T.Vector3();
  let lunar, farFactor;
  function screen(p, matrix) {
    p.applyMatrix4(matrix);
    p.x = (1 + p.x) * width/2 - .5;
    p.y = (1 - p.y) * height/2 - .5;
    return p;
  }

  function drawMesh(mesh) {
    const soil = mesh.userData.surface;
    if (!mesh.isMesh) return;
    const emitter = mesh.material.userData.emitter;
    if (!soil && !emitter && !mesh.material.isMeshStandardMaterial) return;
    if (mesh.frustumCulled && !frustum.intersectsObject(mesh)) return;
    const {attributes, index} = mesh.geometry;
    const grain = soil && mesh.material.map.image.data;
    const terrain = mesh.material.userData.terrain;
    const bed = mesh.material.userData.bed;
    const rock = lunar && mesh.material.displacementMap && mesh.material;
    const count = attributes.position.count;
    mvp.multiplyMatrices(projection, mesh.matrixWorld);
    normals.getNormalMatrix(mesh.matrixWorld);
    if (soil) color.setRGB(1, .99, .97);
    else color.copyLinearToSRGB(mesh.material.color);
    for (let i = 0; i < count; i++) {
      const p = points[i] ??= new Vertex();
      p.fromBufferAttribute(attributes.position, i);
      if (terrain) world.copy(p).applyMatrix4(mesh.matrixWorld);
      screen(p, mvp);
      if (emitter) {
        p.light = 1;
        continue;
      }
      if (soil || terrain || bed) p.q = farFactor - p.z;
      if (bed) {
        p.u = attributes.uv.getX(i)*bed.width*p.q;
        p.v = (1-attributes.uv.getY(i))*bed.height*p.q;
        normal.fromBufferAttribute(attributes.normal,i);
        const light = Math.max(0, (3*normal.x-normal.y+normal.z)/Math.sqrt(11));
        const distance = (attributes.position.getX(i)-focus.x)**2 + (attributes.position.getY(i)-focus.y)**2;
        p.light = (.49+1.18*light)*Math.sqrt(attributes.color.getX(i))*(1-.62*Math.max(0,1-distance/2.9));
        continue;
      }
      if (terrain) {
        // Match the GPU's perspective-correct world position interpolation.
        p.wx = world.x*p.q;
        p.wy = world.y*p.q;
        p.wz = world.z*p.q;
      }
      if (soil || rock) {
        const size = soil ? 512 : 1;
        p.u = attributes.uv.getX(i)*size*p.q;
        p.v = attributes.uv.getY(i)*size*p.q;
      }
      if (soil) {
        p.light = attributes.color.getX(i);
        p.beam = attributes.color.getY(i)*p.q;
        const depth = attributes.rut?.getZ(i) ?? 0;
        p.reflectance = (1-.46*T.MathUtils.smoothstep(depth,0,.012))*p.q;
      } else {
        normal.fromBufferAttribute(attributes.normal, i).applyNormalMatrix(normals);
        if (terrain) {
          p.beam = lunar.lamps.sample(world.x,world.y,world.z,normal.x,normal.y,normal.z)*p.q;
        }
        if (rock) {
          tangent.fromBufferAttribute(attributes.tangent, i).applyNormalMatrix(normals);
          bitangent.crossVectors(normal,tangent).multiplyScalar(attributes.tangent.getW(i));
          p.tx = tangent.dot(sun);
          p.ty = bitangent.dot(sun);
          p.light = normal.dot(sun);
          continue;
        }
        const direct = Math.max(0, normal.dot(sun));
        p.light = terrain ? .92*Math.sqrt(direct) : .57 + .17*normal.z + .49*direct;
      }
    }
    const {start,count:drawCount} = mesh.geometry.drawRange;
    const end = Math.min(start+drawCount,index?.count ?? count);
    for (let i = start; i < end; i += 3) {
      const a = index ? index.getX(i) : i;
      const b = index ? index.getX(i+1) : i+1;
      const c = index ? index.getX(i+2) : i+2;
      triangle(points[a], points[b], points[c], color, grain, soil, rock, terrain, bed);
    }
  }

  // Project the live lidar layers after the solid meshes for depth testing.
  function drawPoints(layer) {
    if (!layer.isPoints) return;
    const {attributes, drawRange} = layer.geometry;
    mvp.multiplyMatrices(projection, layer.matrixWorld);
    color.copyLinearToSRGB(layer.material.color);
    const size = Math.max(1, Math.round(layer.material.size * width / canvas.clientWidth));
    const point = new T.Vector3();
    for (let i = 0; i < drawRange.count; i++) {
      screen(point.fromBufferAttribute(attributes.position, i), mvp);
      if (Math.abs(point.z) > 1) continue;
      const x = Math.round(point.x), y = Math.round(point.y);
      if (x < 0 || x + size > width || y < 0 || y + size > height) continue;
      if (point.z > depth[y*width + x]) continue;
      for (let dy = 0; dy < size; dy++) {
        for (let dx = 0; dx < size; dx++) {
          const j = ((y+dy)*width + x+dx)*4;
          image.data[j] = 255 * color.r;
          image.data[j+1] = 255 * color.g;
          image.data[j+2] = 255 * color.b;
          image.data[j+3] = 255;
        }
      }
    }
  }

  function segment(a, b, arrow = false) {
    if (Math.abs(a.z) > 1 || Math.abs(b.z) > 1) return;
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    if (!arrow) return;
    const angle = Math.atan2(b.y-a.y, b.x-a.x);
    for (const d of [angle-.42, angle+.42]) {
      ctx.moveTo(b.x, b.y);
      ctx.lineTo(b.x - 8*Math.cos(d), b.y - 8*Math.sin(d));
    }
  }

  let focus;
  function render(scene, camera, grid, markers, origin) {
    focus = origin;
    lunar = scene.userData.sun;
    farFactor = -camera.projectionMatrix.elements[10];
    if (lunar) sun.set(lunar.east, lunar.north, lunar.up);
    scene.updateMatrixWorld();
    camera.updateMatrixWorld();
    projection.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
    frustum.setFromProjectionMatrix(projection);
    image.data.fill(0);
    depth.fill(Infinity);
    if (lunar) scene.traverseVisible(object => { if (object.isLOD) object.update(camera); });
    scene.traverseVisible(drawMesh);
    if (!sensor) scene.traverseVisible(drawPoints);
    ctx.putImageData(image, 0, 0);
    ctx.globalCompositeOperation = 'destination-over';

    if (lunar) {
      if (lunar.daylight) {
        const disc = screen(new T.Vector3(lunar.east, lunar.north, lunar.up).multiplyScalar(6000), projection);
        if (Math.abs(disc.z) < 1) {
          ctx.fillStyle = '#fff9ee';
          ctx.beginPath();
          ctx.arc(disc.x, disc.y, height*.00231*camera.projectionMatrix.elements[5], 0, Math.PI*2);
          ctx.fill();
        }
      }
      ctx.fillStyle = lunar.fill ? '#020306' : '#000';
      ctx.fillRect(0, 0, width, height);
      ctx.globalCompositeOperation = 'source-over';
      return;
    }
    const ground = (x, y) => screen(new T.Vector3(x, y, 0), projection);
    const center = ground(origin.x, origin.y);
    const radius = height / camera.position.distanceTo(origin) * 2.6;
    if (!sensor && Math.abs(center.z) < 1 && camera.position.z > 0) {
      ctx.save();
      ctx.translate(center.x, center.y);
      ctx.scale(1, Math.max(.1, Math.abs(camera.getWorldDirection(normal).z)));
      const shadow = ctx.createRadialGradient(0,0,0,0,0,radius);
      shadow.addColorStop(0, '#000a');
      shadow.addColorStop(1, '#0000');
      ctx.fillStyle = shadow;
      ctx.fillRect(-radius, -radius, 2*radius, 2*radius);
      ctx.restore();
    }
    if (grid.visible) {
      const x = Math.round(origin.x), y = Math.round(origin.y);
      ctx.strokeStyle = '#9fb9d327';
      ctx.lineWidth = 1.3;
      ctx.beginPath();
      for (let i = -10; i <= 10; i += .5) {
        for (let j = -10; j < 10; j++) {
          segment(ground(x+i, y+j), ground(x+i, y+j+1));
          segment(ground(x+j, y+i), ground(x+j+1, y+i));
        }
      }
      ctx.stroke();
    }
    ctx.globalCompositeOperation = 'source-over';
    ctx.lineWidth = 2;
    for (const {triad} of markers) {
      if (!triad.visible) continue;
      mvp.multiplyMatrices(projection, triad.matrixWorld);
      const start = screen(new T.Vector3(), mvp);
      axes.forEach((axis, i) => {
        ctx.strokeStyle = colors[i];
        ctx.beginPath();
        segment(start, screen(axis.clone().multiplyScalar(.28), mvp), true);
        ctx.stroke();
      });
    }
  }
  return {setSize, render};
}
