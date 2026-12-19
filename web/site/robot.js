import * as T from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { MeshoptDecoder } from './vendor/meshopt_decoder.js';

const version = document.body.dataset.version;
export const asset = path => path + '?v=' + version;

export async function read(path) {
  const response = await fetch(asset(path));
  if (!response.ok) throw new Error(path + ' · HTTP ' + response.status);
  return response.text();
}

export function glb(path, lite) {
  if (lite) path = 'lite-' + path;
  return new GLTFLoader().setMeshoptDecoder(MeshoptDecoder).loadAsync(asset(path), event => {
    if (event.lengthComputable) {
      document.querySelector('#loading').textContent =
        'Loading geometry · ' + Math.round(100 * event.loaded / event.total) + '%';
    }
  });
}

function vector(node, attr, fallback = '0 0 0') {
  return (node?.getAttribute(attr) || fallback).trim().split(/\s+/).map(Number);
}

function atOrigin(xml) {
  const group = new T.Group();
  const origin = xml.querySelector('origin');
  group.position.fromArray(vector(origin, 'xyz'));
  // URDF roll, pitch, yaw are rotations about fixed axes, Rz Ry Rx.
  group.rotation.set(...vector(origin, 'rpy'), 'ZYX');
  return group;
}

function visual(xml, meshes, parts) {
  const group = atOrigin(xml);
  const shape = xml.querySelector('geometry').firstElementChild;
  const attr = key => Number(shape.getAttribute(key));
  let geometry;
  switch (shape.localName) {
    case 'mesh':
      group.scale.fromArray(vector(shape, 'scale', '1 1 1'));
      for (const name of meshes[shape.getAttribute('filename')]) {
        group.add(parts.getObjectByName(name).clone());
      }
      return group;
    case 'box': geometry = new T.BoxGeometry(...vector(shape, 'size')); break;
    case 'cylinder':
      geometry = new T.CylinderGeometry(attr('radius'), attr('radius'), attr('length'), 40);
      geometry.rotateX(Math.PI / 2);
      break;
    case 'sphere': geometry = new T.SphereGeometry(attr('radius')); break;
    default: throw new Error('Unsupported visual ' + shape.localName);
  }
  const rgba = vector(xml.querySelector('color'), 'rgba', '0.7 0.7 0.7 1');
  group.add(new T.Mesh(geometry, new T.MeshStandardMaterial({color: new T.Color().fromArray(rgba)})));
  return group;
}

export async function robot(lite) {
  const [xml, json, parts] = await Promise.all([read('promise.urdf'), read('model.json'), glb('parts.glb', lite)]);
  const {meshes, presets, revision, courses, lidar} = JSON.parse(json);
  if (revision !== version) throw new Error('The model was updated. Please refresh.');
  const doc = new DOMParser().parseFromString(xml, 'application/xml');
  const links = new Map(), joints = new Map();
  for (const link of doc.querySelectorAll('robot > link')) {
    const group = new T.Group();
    group.name = link.getAttribute('name');
    for (const element of link.querySelectorAll('visual')) group.add(visual(element, meshes, parts.scene));
    links.set(group.name, group);
  }
  // Keep the joint origin fixed and rotate its child about the local axis.
  // Direct children only: ros2_control declares joints with the same names.
  for (const joint of doc.querySelectorAll('robot > joint')) {
    const pivot = atOrigin(joint);
    const parent = links.get(joint.querySelector('parent').getAttribute('link'));
    const child = links.get(joint.querySelector('child').getAttribute('link'));
    parent.add(pivot);
    pivot.add(child);
    const type = joint.getAttribute('type');
    if (type === 'fixed') continue;
    const name = joint.getAttribute('name');
    const axis = new T.Vector3(...vector(joint.querySelector('axis'), 'xyz', '1 0 0')).normalize();
    const limit = joint.querySelector('limit');
    const mimic = joint.querySelector('mimic');
    const min = type === 'continuous' ? -Math.PI : Number(limit.getAttribute('lower'));
    const max = type === 'continuous' ? Math.PI : Number(limit.getAttribute('upper'));
    joints.set(name, {
      name, type, min, max, value: 0, child,
      source: mimic?.getAttribute('joint'),
      gain: Number(mimic?.getAttribute('multiplier') ?? 1),
      offset: Number(mimic?.getAttribute('offset') ?? 0),
      move(value) {
        this.value = value;
        if (type === 'prismatic') child.position.copy(axis).multiplyScalar(value);
        else child.quaternion.setFromAxisAngle(axis, value);
      }
    });
  }
  const roots = [...links.values()].filter(link => !link.parent);
  if (roots.length !== 1) throw new Error('Expected a single URDF root');
  const base = roots[0];
  const footprint = links.get('base_footprint');
  if (footprint) base.position.z = -footprint.getWorldPosition(new T.Vector3()).z;
  // Keep the Explorer tied to the expanded xacro, including optical frames,
  // image aspect and horizontal field of view.
  const stereo = ['stereo_left','stereo_right'].map(name => {
    const sensor = doc.querySelector('sensor[type="camera"][name="'+name+'"]');
    const frame = links.get(sensor.querySelector('gz_frame_id').textContent.trim());
    const read = selector => Number(sensor.querySelector(selector).textContent);
    const aspect = read('image width')/read('image height');
    const tanX = Math.tan(read('horizontal_fov')/2);
    return {frame,tanX,tanY:tanX/aspect};
  });
  return {base, links, joints, presets, courses, lidar, stereo};
}
