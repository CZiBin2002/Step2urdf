"""Direct STEP assembly checks for the XR five-axis arm. No ROS or URDF required."""
from __future__ import annotations

import math
from itertools import combinations

import numpy as np
from pydantic import Field
from trimesh.transformations import rotation_matrix

from .model import Model, Project, configuration_at_zero, frame, hierarchy, points_in, validate

ARM = ('link1', 'link2', 'link3', 'link4', 'link5')
FINGERS = ('left_finger_link', 'right_finger_link')
DRIVES = tuple(f'joint{i}' for i in range(1, 7))
GRIP = .39  # XR 40 mm cube, estimated contact position in CAD
TURN = .54
MM = .001


class Scan(Model):
    project: Project
    height: int = Field(0, ge=0, le=250)
    angle: float = Field(20, ge=0, le=35)
    lift: int = Field(55, ge=10, le=120)
    inset: int = Field(45, ge=20, le=175)
    distance: int | None = Field(None, ge=120, le=400)


def xyz(matrix, point):
    return matrix[:3, :3] @ point + matrix[:3, 3]


def mm(value):
    return round(float(value) * 1000, 2)


def kinematic_path(centers, x, z, tilt):
    """Elbow-forward planar IK. Keep wrist roll zero and target on the base X axis."""
    yaw, shoulder, elbow, wrist, tcp = centers
    radius = x - yaw[0]
    if radius <= abs(tcp[1]):
        return None
    phi = math.radians(180 - tilt)
    f, g = math.sin(phi), math.cos(phi)
    offset = tcp - wrist
    dx = math.sqrt(radius**2 - tcp[1]**2) + yaw[0] - shoulder[0] - f*offset[2] - g*offset[0]
    dz = z - shoulder[2] - g*offset[2] + f*offset[0]
    l1, l2 = elbow[2] - shoulder[2], wrist[2] - elbow[2]
    cosine = (dx*dx + dz*dz - l1*l1 - l2*l2) / (2*l1*l2)
    if abs(cosine) > 1:
        return None
    b = math.acos(cosine)
    a = math.atan2(dx, dz) - math.atan2(l2 * math.sin(b), l1 + l2*math.cos(b))
    return [math.asin(-tcp[1] / radius), -a, -b, a + b - phi, 0.]


class Assembly:
    def __init__(self, project, parts):
        import fcl
        self.fcl = fcl
        errors, _ = validate(project, parts)
        if errors:
            raise ValueError(errors[0])
        if project.loops or sum(len(link.parts) for link in project.links) != len(parts):
            raise ValueError('请完成全部零件分组。抓取验证仅支持开链装配。')
        root, _, raw = hierarchy(project)
        zero = configuration_at_zero(project)
        _, _, at_zero = hierarchy(zero)
        links = {l.name: l for l in zero.links}
        joints = {j.name: j for j in zero.joints}
        required = (*DRIVES, 'joint6_mimic', 'tcp_joint')
        if root.name != 'base_link' or not set(required) <= joints.keys():
            raise ValueError('需要 XR 五轴机械臂、联动夹爪和 tcp_joint。请先套用装配模板或配置关节。')
        names = {l.id: l.name for l in zero.links}
        self.ids = [joints[n].id for n in DRIVES]
        self.limits = [(joints[n].lower, joints[n].upper) for n in DRIVES]
        self.axes, self.centers = {}, {}
        basis = np.linalg.inv(raw[root.id])
        fixed = {'base_link'}
        for j in zero.joints:
            if j.parent == root.id and j.name != 'joint1':
                fixed.add(names[j.child])
        wheels = [l for l in fixed if l.endswith('_wheel')]
        if not wheels:
            raise ValueError('请确认车轮 Link 名称以 _wheel 结尾。')
        floor = min(points_in(parts[key]['vertices'], basis)[:, 2].min()
                    for w in wheels for key in links[w].parts)
        basis[2, 3] -= floor
        self.world = (frame(project.world_origin, project.world_rpy) @ np.linalg.inv(basis)).tolist()
        expected = list(zip(('base_link', *ARM[:4], 'link5', 'link5', 'link5'),
                            (*ARM, *FINGERS, 'tcp_link')))
        for n, pair in zip(required, expected):
            j = joints[n]
            if (names[j.parent], names[j.child]) != pair or j.type != ('fixed' if n == 'tcp_joint' else 'revolute'):
                raise ValueError(f'请核对 {n} 的类型与父子 Link。')
            axis = basis[:3, :3] @ j.axis
            self.axes[n] = axis / max(np.linalg.norm(axis), 1e-12)
            self.centers[n] = xyz(basis, j.anchor)
        mimic = joints['joint6_mimic'].mimic
        if (not mimic or mimic.joint != self.ids[-1] or mimic.multiplier != -1 or mimic.offset != 0
                or any(joints[n].mimic for n in DRIVES)):
            raise ValueError('需要 joint6_mimic 与 joint6 对称联动。')
        if 'camera_link' in links and not any(j.child == links['camera_link'].id and
                j.type == 'fixed' and j.parent == links['link4'].id for j in zero.joints):
            raise ValueError('当前验证要求相机固定于 link4。')
        self.chain = [self.centers[n] for n in (*DRIVES[:4], 'tcp_joint')]
        a, b, c, d, tcp = self.chain
        axes = [self.axes[n] for n in required[:7]]
        if (not np.allclose(axes, [(0,0,1), (0,-1,0), (0,-1,0), (0,-1,0), (0,0,1),
                                    (-1,0,0), (-1,0,0)], atol=1e-5)
                or abs(a[1]) > 1e-6 or not np.allclose([b[0], c[0]], d[0], atol=1e-6)
                or not b[2] < c[2] < d[2] < tcp[2]):
            raise ValueError('请核对竖直零位和轴向，当前求解器支持 XR 平行俯仰轴结构。')
        self.open = min(.5, self.limits[-1][1], -joints['joint6_mimic'].lower)
        if self.open <= GRIP or self.limits[-1][0] > GRIP or joints['joint6_mimic'].upper < -GRIP:
            raise ValueError('夹爪限位不足以按当前 40 mm 方块模型开合。')
        # Use the triangulated solids directly. Fixed wheel and camera meshes follow their parents.
        self.bodies = {}
        self.extents = {}
        for name, link in links.items():
            if not link.parts:
                if name != 'tcp_link':
                    raise ValueError(f'{name} 缺少网格。')
                continue
            if name not in fixed | set(ARM + FINGERS) | {'camera_link'}:
                raise ValueError(f'{name} 尚未映射到 XR 关节树。')
            transform = basis @ at_zero[link.id] @ np.linalg.inv(raw[link.id])
            vertices, faces, count = [], [], 0
            for key in link.parts:
                part = parts[key]
                vertices.append(points_in(part['vertices'], transform))
                faces.append(np.asarray(part['faces'], dtype=np.int32) + count)
                count += len(vertices[-1])
            v, f = np.vstack(vertices), np.vstack(faces)
            mesh = fcl.BVHModel()
            mesh.beginModel(len(f), len(v))
            mesh.addSubModel(v, f)
            mesh.endModel()
            self.bodies[name] = fcl.CollisionObject(mesh)
            self.extents[name] = (v.min(axis=0), v.max(axis=0))
        self.fixed = fixed
        self.moving = set(self.bodies) - fixed
        self.metrics = dict(shoulder=mm(b[2]), tcp=mm(tcp[2]), nose=mm(self.extents['base_link'][1][0]),
                            tip=max(mm(self.extents[n][1][2]) for n in FINGERS))
        adjacent = {frozenset((names[j.parent], names[j.child])) for j in zero.joints}
        adjacent.add(frozenset(FINGERS))  # geared finger pair
        self.pairs = [(i, j) for i, j in combinations(self.bodies, 2)
                      if (i in self.moving or j in self.moving) and frozenset((i,j)) not in adjacent]
        self.block = fcl.CollisionObject(fcl.Box(.04,.04,.04))
        self.ground = fcl.CollisionObject(fcl.Box(2., 2., .02), fcl.Transform(np.array([0.,0.,-.01001])))
        self.table = None
        self.req = fcl.CollisionRequest(num_max_contacts=1)

    def transforms(self, q):
        t = np.eye(4)
        out = {}
        for link, name, value in zip(ARM, DRIVES, q[:5]):
            t = t @ rotation_matrix(value, self.axes[name], self.centers[name])
            out[link] = t
        for link, n, value in zip(FINGERS, ('joint6', 'joint6_mimic'), (q[5], -q[5])):
            out[link] = t @ rotation_matrix(value, self.axes[n], self.centers[n])
        out['camera_link'] = out['link4']
        return out

    def hit(self, a, b):
        return self.fcl.collide(a, b, self.req, self.fcl.CollisionResult()) > 0

    def check(self, q, cube=None, held=False):
        if any(not lo-1e-8 <= v <= hi+1e-8 for v, (lo,hi) in zip(q, self.limits)):
            return '关节限位'
        transforms = self.transforms(q)
        for n in self.moving:
            m = transforms[n]
            obj = self.bodies[n]
            obj.setTransform(self.fcl.Transform(m[:3,:3], m[:3,3]))
            if self.hit(obj, self.ground):
                return '碰地'
            if self.table and self.hit(obj, self.table):
                return '碰台面'
        for i,j in self.pairs:
            if self.hit(self.bodies[i], self.bodies[j]):
                return '碰车身' if i in self.fixed or j in self.fixed else f'{i} 与 {j} 干涉'
        if cube is not None:
            if held:
                center = xyz(transforms['link5'], self.chain[-1])
                rot = transforms['link5'][:3,:3] @ self.grasp_rotation.T
                self.block.setTransform(self.fcl.Transform(rot,center))
                if self.hit(self.block,self.ground) or self.table and self.hit(self.block,self.table):
                    return '方块碰台面'
            else:
                self.block.setTransform(self.fcl.Transform(cube))
            for n, obj in self.bodies.items():
                if held and n in FINGERS:
                    continue
                if self.hit(self.block, obj):
                    return '方块碰车身' if n in self.fixed else f'方块碰 {n}'
        return ''

    def attempt(self, opt, x):
        """Check a deterministic approach, descent, lift and yaw sweep, then retrace them."""
        h = opt.height
        self.table = None
        if h:
            edge = x - opt.inset
            if edge < self.metrics['nose'] + 10:
                return '台边距车头不足 10 mm', None
            self.table = self.fcl.CollisionObject(
                self.fcl.Box(.2, .24, h*MM),
                self.fcl.Transform(np.array([(edge+100)*MM, 0., h*.5*MM])))
            if any(self.hit(self.table, self.bodies[n]) for n in self.fixed):
                return '台面碰车身', None
        cube = np.array([x*MM, 0., (h+20)*MM])
        up = [kinematic_path(self.chain, x*MM, (h+20+i)*MM, opt.angle) for i in range(opt.lift+1)]
        if any(q is None for q in up):
            return '超出臂长', None
        if any(not lo <= v <= hi for q in up for v,(lo,hi) in zip(q,self.limits)):
            return '关节限位', None
        approach = [q.tolist() + [self.open] for q in np.linspace(np.zeros(5), up[-1], 51)]
        down = [q+[self.open] for q in reversed(up)]
        close = [up[0]+[float(g)] for g in np.linspace(self.open, GRIP, 9)]
        lift = [q+[GRIP] for q in up]
        turn = [[up[-1][0]+float(t), *up[-1][1:], GRIP] for t in np.linspace(0., TURN, 46)]
        self.grasp_rotation = self.transforms(lift[0])['link5'][:3,:3]
        for stage, track, carried in [('接近',approach,False), ('下降',down,False),
                                      ('闭合',close,False), ('提升',lift[1:],True), ('转运',turn,True)]:
            for q in track:
                # The fingers may touch the target while closing. All other contact remains checked.
                reason = self.check(q, None if stage == '闭合' else cube, carried)
                if reason:
                    return stage+' · '+reason, None
        margin = min(min(v-lo, hi-v) for q in up for v,(lo,hi) in zip(q[:4],self.limits))
        stages = []
        for label, track, seconds, attached in [
            ('接近',approach,2.5,False), ('下降',down,1.3,False), ('夹持',close,.65,False),
            ('提升',lift,1.3,True), ('转运',turn,1.35,True), ('返回',turn[::-1],1.35,True),
            ('放下',lift[::-1],1.3,True), ('松开',close[::-1],.65,False),
            ('撤回',down[::-1],1.3,False), ('复位',approach[::-1],2.5,False)]:
            frames = []
            for q in track:
                p = xyz(self.transforms(q)['link5'], self.chain[-1])
                frames.append([*q, *p, q[0]-up[0][0] if attached else 0.])
            stages.append(dict(label=label, frames=frames, seconds=seconds, attached=attached))
        return '', dict(stages=stages, margin=round(math.degrees(margin), 1))

    def cloud(self):
        self.table = None
        rng = np.random.default_rng(51)
        lo, hi = np.transpose(self.limits[:5])
        points = []
        for q in rng.uniform(lo, hi, (900,5)):
            values = [*q, self.open]
            if not self.check(values):
                points.append(xyz(self.transforms(values)['link5'],self.chain[-1]).round(5).tolist())
            if len(points) == 420:
                break
        return points

    def scan(self, opt):
        if not hasattr(self,'samples'):
            self.samples = self.cloud()
        tested, good = [], {}
        for x in sorted(set(range(150, 351, 5)) | ({opt.distance} if opt.distance else set())):
            reason, route = self.attempt(opt, x)
            tested.append(dict(x=x, reason=reason))
            if route:
                good[x] = route
        selected = opt.distance
        if selected is None and good:
            selected = list(good)[(len(good)-1)//2]
        return dict(tested=tested, selected=selected, route=good.get(selected), metrics=self.metrics,
                    cloud=self.samples, joints=self.ids, world=self.world)


def fit_template(source, target):
    """Match a revised chassis to a previous XR assembly. Accept only rigid translation of the arm."""
    from collections import defaultdict
    from scipy.optimize import linear_sum_assignment
    from scipy.spatial.distance import cdist

    project = Project.model_validate(source['project'])
    if target['project']['links'] or target['project']['joints']:
        raise ValueError('模板仅用于尚未分组的新装配。')
    by_name = {l.name: l for l in project.links}
    if not set(('base_link','tcp_link',*ARM,*FINGERS)) <= by_name.keys():
        raise ValueError('请选择已配置的 XR 机械臂模板。')
    owner = {key:l.name for l in project.links for key in l.parts}
    moving = set(ARM + FINGERS) | {'camera_link'}

    def groups(data):
        result = defaultdict(list)
        for part in data['parts'].values():
            result[part['name']].append(part)
        return result
    before, after = groups(source), groups(target)
    # The common displacement of unique arm parts disambiguates repeated fasteners.
    shifts = [np.subtract(after[n][0]['center'], items[0]['center']) for n,items in before.items()
              if len(items)==len(after[n])==1 and owner.get(items[0]['id']) in moving]
    if not shifts:
        raise ValueError('未找到可匹配的机械臂零件，请检查装配版本。')
    offset = np.median(shifts,axis=0)
    mapping = {}
    for n, items in before.items():
        candidates = after[n]
        if not candidates:
            continue
        predicted = [np.asarray(p['center']) + (offset if owner.get(p['id']) in moving else 0) for p in items]
        cost = cdist(predicted, [p['center'] for p in candidates])
        rows, cols = linear_sum_assignment(cost)
        for i,j in zip(rows,cols):
            old, new = items[i],candidates[j]
            if owner.get(old['id']) != 'base_link':
                span = lambda part: np.subtract(*reversed(part['bounds']))
                if cost[i,j] > .0002 or not np.allclose(span(old),span(new),atol=.0002):
                    raise ValueError(f'{n} 位置或尺寸改变，请重新核对转轴。')
            mapping[old['id']] = new['id']
    if len(mapping)!=len(target['parts']) or len(mapping)!=len(source['parts']):
        raise ValueError('零件清单已变动，无法自动匹配，请人工分组。')
    for l in project.links:
        l.parts = [mapping[k] for k in l.parts]
        l.mass = l.inertia = l.center = None
        if l.name in moving | {'tcp_link'}:
            l.origin = tuple(np.add(l.origin,offset))
    for j in project.joints:
        if j.child in {l.id for l in project.links if l.name in moving | {'tcp_link'}}:
            j.anchor = tuple(np.add(j.anchor,offset))
    project.name = target['project']['name'] + '_2048'
    return dict(project=project, offset=[mm(x) for x in offset])
