extends Node3D

var lines := MeshInstance3D.new()
var skin := MeshInstance3D.new()
var wire := ImmediateMesh.new()
var hull := ImmediateMesh.new()
var line_material := StandardMaterial3D.new()
var surface_material := StandardMaterial3D.new()
var previous_points := PackedVector3Array()

func _ready() -> void:
	line_material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	line_material.vertex_color_use_as_albedo = true
	lines.mesh = wire
	lines.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(lines)

	surface_material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	surface_material.cull_mode = BaseMaterial3D.CULL_DISABLED
	surface_material.albedo_color = Color(.25, .44, .57, .19)
	surface_material.roughness = .55
	skin.mesh = hull
	skin.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(skin)

func redraw(points: PackedVector3Array, beams: PackedFloat32Array, faces: PackedInt32Array) -> void:
	if lines.visible:
		wire.clear_surfaces()
	if lines.visible and not beams.is_empty():
		wire.surface_begin(Mesh.PRIMITIVE_LINES, line_material)
		for i in range(0, beams.size(), 4):
			if beams[i + 3] > .5:
				continue
			var stress := clampf(absf(beams[i + 2]) / 125000.0, 0, 1)
			var color := Color("#b5c9d5").lerp(Color("#ff8e41"), sqrt(stress))
			wire.surface_set_color(color)
			wire.surface_add_vertex(points[int(beams[i])])
			wire.surface_set_color(color)
			wire.surface_add_vertex(points[int(beams[i + 1])])
		wire.surface_end()
	if not skin.visible or faces.is_empty() or points == previous_points:
		return
	previous_points = points
	hull.clear_surfaces()
	hull.surface_begin(Mesh.PRIMITIVE_TRIANGLES, surface_material)
	for i in range(0, faces.size(), 3):
		var a := points[faces[i]]
		var b := points[faces[i + 1]]
		var c := points[faces[i + 2]]
		hull.surface_set_normal((a - b).cross(c - b).normalized())
		hull.surface_add_vertex(a)
		hull.surface_add_vertex(b)
		hull.surface_add_vertex(c)
	hull.surface_end()
