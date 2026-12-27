"""Export actual MuJoCo geometry, then render the snapshot in Blender."""
from pathlib import Path
import json
import sys

ROOT = Path(__file__).resolve().parents[2]/'assets'/'workstation'
DATA = ROOT / 'snapshot.json'


def export():
    from workstation import build, step
    import mujoco as mj
    from PIL import Image
    m,d = build(seed=7)
    for _ in range(1400):
        step(m,d,.125)
    mj.mj_forward(m,d)
    with mj.Renderer(m, height=720, width=1280) as renderer:
        option = mj.MjvOption()
        option.geomgroup[3] = 0
        for cam in ('main','top'):
            renderer.update_scene(d,camera=cam,scene_option=option)
            Image.fromarray(renderer.render()).save(ROOT / (cam+'.png'))
    objects = []
    for i in range(m.ngeom):
        g = m.geom(i)
        if g.group[0] == 3 or g.rgba[3] == 0:
            continue
        mat = g.matid[0]
        rgb = m.mat_rgba[mat,:3] if mat >= 0 else g.rgba[:3]
        mesh = None
        if g.type[0] == mj.mjtGeom.mjGEOM_MESH:
            idx = g.dataid[0]
            v,f = m.mesh_vertadr[idx],m.mesh_faceadr[idx]
            mesh = (m.mesh_vert[v:v+m.mesh_vertnum[idx]].tolist(),
                    m.mesh_face[f:f+m.mesh_facenum[idx]].tolist())
        elif g.type[0] != mj.mjtGeom.mjGEOM_BOX:
            continue
        objects.append((g.name or m.body(g.bodyid[0]).name, d.geom_xpos[i].tolist(),
                        d.geom_xmat[i].reshape(3,3).tolist(),g.size.tolist(),rgb.tolist(),mesh))
    DATA.write_text(json.dumps(objects), encoding='utf8')


def render():
    import bpy
    from mathutils import Matrix, Vector
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.preferences.filepaths.save_version = 0
    scene = bpy.context.scene
    scene.render.engine = 'CYCLES'
    scene.cycles.samples = 12
    scene.cycles.use_denoising = True
    scene.render.resolution_x, scene.render.resolution_y = 1440,900
    scene.render.resolution_percentage = 100
    scene.world = bpy.data.worlds.new('Studio')
    scene.world.color = (.3,.35,.42)
    for name,p,r,half,rgb,mesh in json.loads(DATA.read_text(encoding='utf8')):
        if mesh:
            data = bpy.data.meshes.new(name)
            data.from_pydata(mesh[0],[],mesh[1])
            obj = bpy.data.objects.new(name,data)
            scene.collection.objects.link(obj)
        else:
            bpy.ops.mesh.primitive_cube_add(size=2)
            obj = bpy.context.object
            obj.name = name
            obj.scale = half
            bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
            if min(half)>.001:
                bevel = obj.modifiers.new('Edge radius','BEVEL')
                bevel.width = min(.002,min(half)*.3)
                bevel.segments = 3
        obj.location = p
        obj.rotation_euler = Matrix(r).to_euler()
        mat = bpy.data.materials.new(name)
        mat.diffuse_color = [c**2.2 for c in rgb]+[1.]
        mat.roughness = .42
        mat.use_nodes = True
        shader = mat.node_tree.nodes.get('Principled BSDF')
        shader.inputs['Base Color'].default_value = mat.diffuse_color
        shader.inputs['Roughness'].default_value = .42
        obj.data.materials.append(mat)
    for pos,power in [((-1,-1,2.4),95),((1,.7,2),70)]:
        bpy.ops.object.light_add(type='AREA',location=pos)
        lamp = bpy.context.object
        lamp.data.energy, lamp.data.size = power, 2.
        lamp.rotation_euler = (-Vector(pos)).to_track_quat('-Z','Y').to_euler()
    bpy.ops.object.camera_add(location=(.28,-2.15,2.48))
    cam = scene.camera = bpy.context.object
    cam.rotation_euler = (Vector((0,0,.07))-cam.location).to_track_quat('-Z','Y').to_euler()
    cam.data.type = 'ORTHO'
    cam.data.ortho_scale = 1.94
    scene.render.filepath = str(ROOT / 'workstation.png')
    bpy.ops.wm.save_as_mainfile(filepath=str(ROOT / 'workstation.blend'))
    bpy.ops.render.render(write_still=True)


if __name__ == '__main__':
    render() if 'bpy' in sys.modules else export()
