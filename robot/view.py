"""Look at the T-rex moving. Needs: pip install mujoco numpy

  python view.py clips/walk.npz      also clips/roar.npz, clips/ball.npz and ../v1-preview/walk.npz

Each clip is a recording of a physics simulation, played back as it happened."""
import os, sys, time
import mujoco, mujoco.viewer, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))


def model(ball=0.0, xml='trex_beta.xml'):
    s = mujoco.MjSpec.from_file(os.path.normpath(f'{HERE}/{xml}')); w = s.worldbody; T = mujoco.mjtTexture
    s.add_texture(name='sky_v', type=T.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT, rgb1=[.93, .95, .97], rgb2=[.70, .76, .82], width=512, height=3072)
    s.add_texture(name='check_v', type=T.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER, rgb1=[.74, .76, .78], rgb2=[.62, .65, .68], width=1024, height=1024)
    f = s.add_material(name='floor_v'); f.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'check_v'; f.texrepeat = [10, 10]; f.texuniform = True; f.specular = 0; f.reflectance = 0
    w.add_geom(name='floor_v', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[12, 12, .1], material='floor_v', contype=0, conaffinity=0)
    for k, v in enumerate((.60, .22, .16)): w.add_light(type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, name=f'l{k}', pos=[0, 0, 2], dir=[(-.5, .6, .1)[k], (.4, .3, -.7)[k], -1], diffuse=[v] * 3, specular=[.15] * 3, castshadow=k == 0)
    if ball:
        s.add_texture(name='ball_v', type=T.mjTEXTURE_CUBE, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER, rgb1=[.86, .12, .10], rgb2=[.98, .80, .16], width=512, height=3072); b = s.add_material(name='ball_v'); b.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'ball_v'; b.texrepeat = [1, 1]
        w.add_body(name='ball', mocap=True).add_geom(name='ball', type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[ball] * 3, material='ball_v', contype=0, conaffinity=0)
    V = s.visual; s.stat.extent = .5; V.map.znear = .02; V.map.zfar = 60; V.map.shadowclip = 1.2; V.headlight.ambient[:] = [.36] * 3; V.headlight.diffuse[:] = [.12] * 3; V.headlight.specular[:] = [0.] * 3; V.quality.offsamples = 8; V.quality.shadowsize = 8192; V.global_.offwidth, V.global_.offheight = 1920, 1080
    return s.compile()


def pose(m, d, z, k, front=None):
    d.qpos[:7] = z['qpos'][k, :7]; d.qpos[[m.joint(str(n)).qposadr[0] for n in z['joints']]] = z['qpos'][k, 7:]
    if 'ball' in z.files: d.mocap_pos[0], d.mocap_quat[0] = z['ball'][k, :3], z['ball'][k, 3:]
    mujoco.mj_kinematics(m, d); mujoco.mj_camlight(m, d)
    x, y, w, i, j, n = (*d.qpos[:2], *d.qpos[3:7]); front = np.arctan2(2 * (w * n + i * j), 1 - 2 * (j * j + n * n)) if front is None else front
    for k, (turn, up) in enumerate(((-80, 1.5), (10, .8), (125, 1.))):      # the lights go with the robot: main, fill and back
        p = np.array([x + np.cos(front + np.radians(turn)), y + np.sin(front + np.radians(turn)), up]); u = np.array([x, y, .12]) - p; l = m.light(f'l{k}').id; d.light_xpos[l] = p; d.light_xdir[l] = u / np.linalg.norm(u)


if __name__ == '__main__':
    z = np.load(sys.argv[1]); m = model(float(z['radius']) if 'ball' in z.files else 0, str(z['xml']) if 'xml' in z.files else 'trex_beta.xml'); d = mujoco.MjData(m)
    with mujoco.viewer.launch_passive(m, d) as v:
        v.opt.geomgroup[:] = 0; v.opt.geomgroup[[0, 2]] = 1; v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING; v.cam.trackbodyid = m.body('trunk_base').id; v.cam.distance = .7; v.cam.elevation = -18; k = 0
        while v.is_running(): pose(m, d, z, k); v.sync(); time.sleep(float(z['dt'])); k = (k + 1) % len(z['qpos'])
