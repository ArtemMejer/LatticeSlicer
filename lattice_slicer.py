bl_info = {
    "name": "Lattice Slicer",
    "author": "Your Name",
    "version": (1, 0),
    "blender": (3, 0, 0),
    "location": "View3D > Sidebar > Lattice Slicer",
    "description": "Slice mesh object using Lattice as cutting guide",
    "category": "Object",
}

import bpy
import bmesh
from mathutils import Vector


# ------------------------------------------------------------------ #
#  Вспомогательные функции                                            #
# ------------------------------------------------------------------ #

def get_planes_by_axis(lattice_obj):
    """Читаем плоскости разреза из рядов точек Lattice."""
    lat = lattice_obj.data
    mw = lattice_obj.matrix_world
    ru = lat.points_u
    rv = lat.points_v
    rw = lat.points_w
    pts = [mw @ p.co for p in lat.points]

    def idx(u, v, w):
        return u + v * ru + w * ru * rv

    planes_u, planes_v, planes_w = [], [], []

    for u in range(1, ru - 1):
        row      = [pts[idx(u,   v, w)] for v in range(rv) for w in range(rw)]
        row_prev = [pts[idx(u-1, v, w)] for v in range(rv) for w in range(rw)]
        row_next = [pts[idx(u+1, v, w)] for v in range(rv) for w in range(rw)]
        co = sum(row, Vector()) / len(row)
        no = (sum(row_next, Vector()) / len(row_next) - sum(row_prev, Vector()) / len(row_prev)).normalized()
        planes_u.append((co, no))

    for v in range(1, rv - 1):
        row      = [pts[idx(u, v,   w)] for u in range(ru) for w in range(rw)]
        row_prev = [pts[idx(u, v-1, w)] for u in range(ru) for w in range(rw)]
        row_next = [pts[idx(u, v+1, w)] for u in range(ru) for w in range(rw)]
        co = sum(row, Vector()) / len(row)
        no = (sum(row_next, Vector()) / len(row_next) - sum(row_prev, Vector()) / len(row_prev)).normalized()
        planes_v.append((co, no))

    for w in range(1, rw - 1):
        row      = [pts[idx(u, v, w  )] for u in range(ru) for v in range(rv)]
        row_prev = [pts[idx(u, v, w-1)] for u in range(ru) for v in range(rv)]
        row_next = [pts[idx(u, v, w+1)] for u in range(ru) for v in range(rv)]
        co = sum(row, Vector()) / len(row)
        no = (sum(row_next, Vector()) / len(row_next) - sum(row_prev, Vector()) / len(row_prev)).normalized()
        planes_w.append((co, no))

    return planes_u, planes_v, planes_w


def get_cell_index(point, planes_u, planes_v, planes_w):
    """Определяем в какую ячейку Lattice попадает точка."""
    cu = sum(1 for co, no in planes_u if (point - co).dot(no) > 0)
    cv = sum(1 for co, no in planes_v if (point - co).dot(no) > 0)
    cw = sum(1 for co, no in planes_w if (point - co).dot(no) > 0)
    return (cu, cv, cw)


def slice_by_lattice(mesh_obj, lattice_obj):
    """Основная функция разрезки."""

    planes_u, planes_v, planes_w = get_planes_by_axis(lattice_obj)
    all_planes = planes_u + planes_v + planes_w

    # Подготовка объекта
    bpy.ops.object.select_all(action='DESELECT')
    mesh_obj.select_set(True)
    bpy.context.view_layer.objects.active = mesh_obj
    bpy.ops.object.convert(target='MESH')

    # Сохраняем материалы оригинала
    original_materials = list(mesh_obj.data.materials)

    # Входим в Edit Mode и делаем разрезку через bisect_plane
    bpy.ops.object.mode_set(mode='EDIT')
    bm = bmesh.from_edit_mesh(mesh_obj.data)
    mw_inv = mesh_obj.matrix_world.inverted()
    mw = mesh_obj.matrix_world

    for co_world, no_world in all_planes:
        # Переводим плоскость в локальные координаты меша
        co_local = mw_inv @ co_world
        no_local = (mw_inv.to_3x3() @ no_world).normalized()

        geom = bm.verts[:] + bm.edges[:] + bm.faces[:]
        ret = bmesh.ops.bisect_plane(
            bm,
            geom=geom,
            plane_co=co_local,
            plane_no=no_local,
            clear_inner=False,
            clear_outer=False,
            use_snap_center=False,
        )
        # Разрываем рёбра на линии разреза чтобы острова стали независимыми
        bmesh.ops.split_edges(
            bm,
            edges=[e for e in ret['geom_cut'] if isinstance(e, bmesh.types.BMEdge)]
        )
        bm.verts.ensure_lookup_table()

    bm.faces.ensure_lookup_table()

    # Обходим острова граней и группируем по ячейкам Lattice
    # Сохраняем индексы и material_index пока bmesh ещё активен
    visited_faces = set()
    cell_face_indices = {}
    face_material_indices = {}

    for face in bm.faces:
        face_material_indices[face.index] = face.material_index
        if face.index in visited_faces:
            continue

        island_indices = []
        island_center = Vector()
        stack = [face]
        while stack:
            f = stack.pop()
            if f.index in visited_faces:
                continue
            visited_faces.add(f.index)
            island_indices.append(f.index)
            island_center += f.calc_center_median()
            for edge in f.edges:
                for linked_face in edge.link_faces:
                    if linked_face.index not in visited_faces:
                        stack.append(linked_face)

        island_center /= len(island_indices)
        center_world = mw @ island_center
        cell = get_cell_index(center_world, planes_u, planes_v, planes_w)

        if cell not in cell_face_indices:
            cell_face_indices[cell] = []
        cell_face_indices[cell].extend(island_indices)

    print(f"Ячеек найдено: {len(cell_face_indices)}")

    bmesh.update_edit_mesh(mesh_obj.data)
    bpy.ops.object.mode_set(mode='OBJECT')

    # Создаём отдельный объект для каждой ячейки
    result_objects = []

    for cell, face_indices in cell_face_indices.items():
        face_index_set = set(face_indices)

        bm_cell = bmesh.new()
        bm_src = bmesh.new()
        bm_src.from_mesh(mesh_obj.data)
        bm_src.faces.ensure_lookup_table()

        verts_map = {}
        for fi in face_index_set:
            f = bm_src.faces[fi]
            new_verts = []
            for v in f.verts:
                if v.index not in verts_map:
                    nv = bm_cell.verts.new(v.co)
                    verts_map[v.index] = nv
                new_verts.append(verts_map[v.index])
            try:
                new_face = bm_cell.faces.new(new_verts)
                new_face.material_index = face_material_indices[fi]
            except:
                pass

        bm_src.free()

        new_mesh = bpy.data.meshes.new(f"{mesh_obj.name}_cell_{cell}")
        bm_cell.to_mesh(new_mesh)
        bm_cell.free()

        # Копируем материалы в новый меш
        for mat in original_materials:
            new_mesh.materials.append(mat)

        new_obj = bpy.data.objects.new(f"{mesh_obj.name}_cell_{cell}", new_mesh)
        new_obj.matrix_world = mesh_obj.matrix_world.copy()
        bpy.context.collection.objects.link(new_obj)
        result_objects.append(new_obj)

    # Удаляем оригинал
    bpy.data.objects.remove(mesh_obj, do_unlink=True)

    # Origin на центр каждого объекта
    bpy.ops.object.select_all(action='DESELECT')
    for o in result_objects:
        o.select_set(True)
    bpy.ops.object.origin_set(type='ORIGIN_GEOMETRY', center='BOUNDS')

    print(f"Done. Objects created: {len(result_objects)}")


# ------------------------------------------------------------------ #
#  Оператор                                                           #
# ------------------------------------------------------------------ #

class OBJECT_OT_lattice_slicer(bpy.types.Operator):
    bl_idname = "object.lattice_slicer"
    bl_label = "Slice by Lattice"
    bl_description = "Slice selected mesh using active Lattice as cutting guide"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        selected = context.selected_objects
        active = context.active_object

        if not active or active.type != 'LATTICE':
            self.report({'ERROR'}, "Активным должен быть Lattice!")
            return {'CANCELLED'}

        mesh_objs = [o for o in selected if o.type == 'MESH']
        if not mesh_objs:
            self.report({'ERROR'}, "Выбери меш-объект вместе с Lattice!")
            return {'CANCELLED'}

        slice_by_lattice(mesh_objs[0], active)
        return {'FINISHED'}


# ------------------------------------------------------------------ #
#  Панель в N-panel (Sidebar)                                         #
# ------------------------------------------------------------------ #

class VIEW3D_PT_lattice_slicer(bpy.types.Panel):
    bl_label = "Lattice Slicer"
    bl_idname = "VIEW3D_PT_lattice_slicer"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Lattice Slicer"

    def draw(self, context):
        layout = self.layout
        col = layout.column()
        col.label(text="1. Добавь Lattice (Add > Lattice)")
        col.label(text="2. Настрой resolution")
        col.label(text="3. Выдели меш + Lattice")
        col.label(text="4. Сделай Lattice активным")
        col.separator()
        col.operator("object.lattice_slicer", icon='MOD_LATTICE')


# ------------------------------------------------------------------ #
#  Регистрация                                                        #
# ------------------------------------------------------------------ #

classes = [
    OBJECT_OT_lattice_slicer,
    VIEW3D_PT_lattice_slicer,
]

def register():
    for cls in classes:
        bpy.utils.register_class(cls)

def unregister():
    for cls in classes:
        bpy.utils.unregister_class(cls)

if __name__ == "__main__":
    register()
