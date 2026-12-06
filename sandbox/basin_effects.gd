extends Node3D

const WATER_LEVEL := .042

var splash: CPUParticles3D
var bubbles: CPUParticles3D
var ripples: Array[MeshInstance3D] = []
var ripple_age := PackedFloat32Array([-1.0, -1.0, -1.0, -1.0, -1.0])
var ripple_timer := 0.0
var last_wet := 0.0

func _ready() -> void:
	splash = _particles(110, .85, Color(.67, .91, .97, .67), .026)
	splash.one_shot = true
	splash.explosiveness = .9
	splash.initial_velocity_min = .95
	splash.initial_velocity_max = 3.8
	splash.gravity = Vector3.DOWN * 8.4
	splash.spread = 67

	bubbles = _particles(54, 1.25, Color(.59, .88, .97, .44), .026)
	bubbles.emission_shape = CPUParticles3D.EMISSION_SHAPE_BOX
	bubbles.emission_box_extents = Vector3(1, .08, .46)
	bubbles.initial_velocity_min = .14
	bubbles.initial_velocity_max = .43
	bubbles.gravity = Vector3.UP * .70
	bubbles.spread = 21

	var mesh := TorusMesh.new()
	mesh.inner_radius = .97
	mesh.outer_radius = 1
	mesh.rings = 28
	mesh.ring_segments = 7
	for i in range(ripple_age.size()):
		var item := MeshInstance3D.new()
		item.mesh = mesh
		var material := StandardMaterial3D.new()
		material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		item.material_override = material
		item.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		add_child(item)
		item.hide()
		ripples.append(item)

func _particles(quantity: int, lifetime: float, color: Color, radius: float) -> CPUParticles3D:
	var emitter := CPUParticles3D.new()
	emitter.emitting = false
	emitter.amount = quantity
	emitter.lifetime = lifetime
	emitter.local_coords = false
	emitter.direction = Vector3.UP
	var mesh := SphereMesh.new()
	mesh.radius = radius
	mesh.height = radius * 2
	mesh.radial_segments = 5
	mesh.rings = 3
	var material := StandardMaterial3D.new()
	material.albedo_color = color
	material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	mesh.material = material
	emitter.mesh = mesh
	add_child(emitter)
	return emitter

func reset() -> void:
	for i in range(ripple_age.size()):
		ripple_age[i] = -1
		ripples[i].hide()
	splash.emitting = false
	bubbles.emitting = false
	ripple_timer = 0
	last_wet = 0

func step(data: Dictionary, dt: float) -> void:
	if not data.has("submersion"):
		return
	var wet := float(data.submersion)
	var center: Vector3 = data.center
	var surface := Vector3(clampf(center.x, 8.1, 27.9), WATER_LEVEL, clampf(center.z, -15.8, 15.8))
	if wet > .08 and last_wet <= .08 and data.speed_mph > 3:
		splash.position = surface
		splash.restart()
		splash.emitting = true
	bubbles.position = center + Vector3.UP * .45
	bubbles.emitting = wet > .42 and data.flooding < .99 and not (center.y > -.4)
	ripple_timer = maxf(0, ripple_timer - dt)
	if wet > .03 and wet < .92 and ripple_timer <= 0:
		var slot := ripple_age.find(-1.0)
		if slot >= 0:
			ripple_age[slot] = 0
			ripples[slot].position = surface
			ripples[slot].show()
		ripple_timer = .235
	for i in range(ripple_age.size()):
		if ripple_age[i] < 0:
			continue
		ripple_age[i] += dt
		var age := ripple_age[i]
		ripples[i].scale = Vector3(1, .035, 1) * (.33 + 2.25 * age)
		ripples[i].material_override.albedo_color = Color(.58, .76, .86, maxf(0, .43 - .34 * age))
		if age > 1.24:
			ripple_age[i] = -1
			ripples[i].hide()
	last_wet = wet
