import { Euler, Matrix4, Vector3 } from 'three';

export const groundThickness = 0.1;
export const groundColor = '#596571';
export const sceneShapes = {
  box: { label: '箱体', dimensions: ['长度', '宽度', '高度'], size: [0.6, 0.4, 0.45], color: '#b8965e' },
  cylinder: { label: '圆柱', dimensions: ['半径', '高度'], size: [0.2, 0.5], color: '#6395ae' },
  sphere: { label: '球体', dimensions: ['半径'], size: [0.2], color: '#9c7bb2' },
};

export const createScene = () => ({ ground: true, ground_size: [12, 12], objects: [], spawn: null });
export const sceneObjectKey = id => 'object:' + id;

export function transform(position, rotation) {
  return new Matrix4().makeRotationFromEuler(new Euler(...rotation, 'ZYX')).setPosition(...position);
}

function rootFrame(project) {
  const children = new Set(project.joints.map(joint => joint.child));
  const root = project.links.find(link => !children.has(link.id));
  return root ? transform(root.origin, root.rpy) : new Matrix4();
}

export function robotWorldTransform(project, scene) {
  if (!scene?.spawn) return transform(project.world_origin, project.world_rpy);
  const { origin, rpy } = scene.spawn;
  return transform(origin, rpy).multiply(rootFrame(project).invert());
}

export function robotSpawn(project, scene) {
  if (scene.spawn) return scene.spawn;
  const world = robotWorldTransform(project).multiply(rootFrame(project));
  return {
    origin: new Vector3().setFromMatrixPosition(world).toArray(),
    rpy: new Euler().setFromRotationMatrix(world, 'ZYX').toArray().slice(0, 3),
  };
}

export function newSceneObject(id, shape, name, spawn, objects) {
  const { size, color } = sceneShapes[shape];
  const height = shape === 'box' ? size[2] : shape === 'cylinder' ? size[1] : 2 * size[0];
  let origin;
  for (let slot = 0; slot <= objects.length; slot++) {
    origin = [spawn.origin[0] + 0.9 * (1 + Math.floor(slot / 3)), spawn.origin[1] + [0, -0.9, 0.9][slot % 3], height / 2];
    if (!objects.some(({ origin: other }) => Math.hypot(origin[0] - other[0], origin[1] - other[1]) < 0.45)) break;
  }
  return { id, shape, name, color, size: [...size], origin, rpy: [0, 0, 0] };
}
