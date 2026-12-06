extends Node3D

var road := MeshInstance3D.new()
var pool := MeshInstance3D.new()
var wheels: Array[MeshInstance3D] = []

func _ready() -> void:
	add_child(road)
	var surface := PlaneMesh.new()
	surface.size = Vector2(20, 32)
	var water := StandardMaterial3D.new()
	water.albedo_color = Color(.10, .32, .44, .50)
	water.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	water.roughness = .22
	water.cull_mode = BaseMaterial3D.CULL_DISABLED
	surface.material = water
	pool.mesh = surface
	pool.position = Vector3(18, .031, 0)
	pool.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	pool.hide()
	add_child(pool)
	var tire := CylinderMesh.new()
	tire.top_radius = .318
	tire.bottom_radius = .318
	tire.height = .19
	tire.radial_segments = 20
	var material := StandardMaterial3D.new()
	material.albedo_color = Color("#2a3034")
	material.roughness = .93
	tire.material = material
	for i in range(4):
		var wheel := MeshInstance3D.new()
		wheel.mesh = tire
		wheel.hide()
		wheels.append(wheel)
		add_child(wheel)

func set_road(profile: PackedVector3Array, show_ramp: bool) -> void:
	if not show_ramp:
		profile = PackedVector3Array([Vector3(-1200, 0, 0), Vector3(6200, 0, 0)])
	var surface := SurfaceTool.new()
	surface.begin(Mesh.PRIMITIVE_TRIANGLES)
	var material := ShaderMaterial.new()
	material.shader = preload("res://sandbox/road.gdshader")
	material.set_shader_parameter("ride_course", show_ramp)
	surface.set_material(material)
	# Packed third coordinate is the road material identifier.
	var colors := [Color("#535b5e"), Color("#47555c"), Color("#7e6c57"), Color("#76634e")]
	for i in range(1, profile.size()):
		var a := profile[i - 1]
		var b := profile[i]
		var half_width := 16.0 if show_ramp else 500.0
		var left_a := Vector3(a.x, a.y, -half_width)
		var right_a := Vector3(a.x, a.y, half_width)
		var left_b := Vector3(b.x, b.y, -half_width)
		var right_b := Vector3(b.x, b.y, half_width)
		var normal := Vector3(a.y - b.y, b.x - a.x, 0).normalized()
		for point in [left_a, left_b, right_a, left_b, right_b, right_a]:
			surface.set_color(colors[int(a.z)])
			surface.set_normal(normal)
			surface.add_vertex(point)
	road.mesh = surface.commit()
	road.show()

func update_wheels(data: Dictionary) -> void:
	var enabled := data.has("wheels")
	for i in range(wheels.size()):
		var wheel := wheels[i]
		wheel.visible = enabled
		if enabled:
			var state: Dictionary = data.wheels[i]
			var heading: Vector3 = data.heading
			var heading_yaw := -atan2(heading.z, heading.x) - float(state.steer)
			wheel.transform = Transform3D(
				Basis(Vector3.UP, heading_yaw) * Basis(Vector3.RIGHT, PI * .5), state.hub)
