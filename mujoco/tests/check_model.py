"""モデルの動作確認。MuJoCoだけで動く。実行方法はmujoco/GUIDE.mdを参照。"""
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def masses(model):
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    for name in ('ev3', 'bumper', 'left', 'right'):
        print(f'{name}: {model.body(name).mass[0]*1000:.2f} g')
    x, y, z = data.subtree_com[model.body('ev3').id] * 1000
    print(f'Total: {model.body_subtreemass[model.body("ev3").id]*1000:.1f} g, '
          f'centre of mass x {x:.1f}, y {y:.1f}, z {z:.1f} mm')


def rest(model):
    data = mj.MjData(model)
    mj.mj_step(model, data, nstep=2000)
    contacts = [model.geom(c.geom[1]).name for c in data.contact]
    pitch = np.degrees(np.arcsin(-data.body('ev3').xmat[6]))
    speed = np.linalg.norm(data.qvel[:3])
    warnings = data.warning.number.sum()
    print(f'2 s: {contacts} / 3, pitch {pitch:.6f} / < 1 deg, speed {speed:.3g} / < 1e-4 m/s')
    print(f'Warnings {warnings} / 0, colour height {data.site("colour").xpos[2]*1000:.4f} mm')
    assert sorted(contacts) == ['caster', 'left_tyre', 'right_tyre']
    assert abs(pitch) < 1 and speed < 1e-4 and warnings == 0
    assert next(c for c in data.contact if model.geom(c.geom[1]).name == 'caster').dim == 1
    return data


def balance(path):
    # Move the centre of mass to the middle. Equal torques must then drive straight.
    model = mj.MjModel.from_xml_path(path)
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    body = model.body('ev3').id
    model.body_ipos[body, 1] -= data.subtree_com[1, 1]*model.body_subtreemass[1] / model.body_mass[body]
    return model


def drive(model, radius, track, turn, balanced=False):
    data = rest(model)
    start = data.qpos[:2].copy()
    names = ['motor_a', 'motor_c']
    initial = np.array([data.joint(name).qpos[0] for name in names])
    data.ctrl[:] = [-.08 if turn else .08, .08]
    yaw = 0
    wheel_path = np.zeros(2)
    for _ in range(10000):
        mj.mj_step(model, data)
        rotation = data.body('ev3').xmat.reshape(3, 3)
        velocity = rotation[:, 0] @ data.qvel[:3]
        yaw_rate = data.qvel[5]
        wheel_path += (velocity + np.array([-1, 1])*yaw_rate*track/2) * model.opt.timestep
        yaw += yaw_rate * model.opt.timestep
        delta = data.qpos[:2] - start
        if (yaw >= 2*np.pi if turn else delta[0] >= 1):
            break
    else:
        raise AssertionError('Motion did not reach its target in 10 s')
    angles = np.array([data.joint(name).qpos[0] for name in names]) - initial
    travel = abs(angles) * radius
    distance = yaw * track/2 if turn else np.linalg.norm(delta)
    error = np.abs(travel / abs(wheel_path) - 1)
    if turn:
        drift = np.linalg.norm(delta) * 1000
        print(f'Turn: {yaw/(2*np.pi):.5f} revolutions, drift {drift:.3f} / < 10 mm')
        assert drift < 10 and angles[0] < 0 < angles[1]
    else:
        sideways = abs(delta[1]) * 1000 / distance
        # Off the middle, the centre of mass pulls the robot aside: shown, not judged.
        print(f'Straight{", balanced" if balanced else ""}: {distance:.6f} m, '
              f'sideways {sideways:.3f}{" / < 0.5" if balanced else ""} mm/m')
        assert (sideways < .5 or not balanced) and np.all(angles > 0)
    print(f'Wheel travel {travel} / {abs(wheel_path)} m, errors {error*100} / < 1%')
    assert np.all(error < .01) and not data.warning.number.any()


def wall():
    spec = mj.MjSpec.from_file(str(ROOT/'transporter.xml'))
    spec.worldbody.add_geom(name='wall', type=mj.mjtGeom.mjGEOM_BOX, pos=[.14, 0, .08],
                            size=[.01, .2, .08], contype=1, conaffinity=1)
    model = spec.compile()
    data = rest(model)
    data.ctrl[:] = .023
    first, maximum = set(), 0
    for _ in range(2000):
        mj.mj_step(model, data)
        if not first:
            for contact in data.contact:
                pair = {model.geom(i).name for i in contact.geom}
                if 'wall' in pair:
                    first.update(pair - {'wall'})
        maximum = max(maximum, data.joint('bumper_slide').qpos[0])
    print(f'Wall: first {first} / bumper_front, slide {maximum*1000:.4f} / 1–3.1 mm')
    assert first == {'bumper_front'} and .001 < maximum < .0031
    assert not data.warning.number.any()


def course():
    model = mj.MjModel.from_xml_path(str(ROOT/'a1_course.xml'))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    texture = model.texture('a1')
    height, width = texture.height[0], texture.width[0]
    start = texture.adr[0]
    pixels = model.tex_data[start:start + height*width*texture.nchannel[0]].reshape(height, width, -1)[:, :, 0]
    assert pixels.shape == (1188, 1682)
    rows = np.flatnonzero(pixels[:, 841] == 0)
    lower = rows[rows > 594]
    width = len(lower) * .5
    middle = 297 - (lower[0] + lower[-1] + 1) * .25
    sheet = data.body('course')
    turn = sheet.xmat.reshape(3, 3).T
    spot = (turn @ (data.site('colour').xpos - sheet.xpos))[:2] * 1000
    # MuJoCo's viewer hides group 3 at start.
    assert all(model.geom(name).group[0] < 3 for name in ('floor', 'delivery', 'garage'))
    print(f'Course: {width:.3f} / 26 mm, colour {spot} / (0, {middle}) mm')
    assert abs(width - 26) <= .5 and np.linalg.norm(spot - [0, middle]) <= .25
    assert np.allclose(turn @ data.body('ev3').xmat.reshape(3, 3)[:, 0], [-1, 0, 0])
    assert np.allclose(turn @ data.site('ultrasonic').xmat.reshape(3, 3)[:, 0], [0, 1, 0])


def main():
    model = mj.MjModel.from_xml_path(str(ROOT/'transporter.xml'))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    radius = model.geom('left_tyre').size[0]
    track = data.body('left').xpos[1] - data.body('right').xpos[1]
    masses(model)
    drive(balance(str(ROOT/'transporter.xml')), radius, track, False, balanced=True)
    drive(model, radius, track, False)
    drive(model, radius, track, True)
    wall()
    course()
    print('OK')


if __name__ == '__main__':
    main()
