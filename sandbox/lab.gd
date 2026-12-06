extends Node3D

const HUD := preload("res://ui/lab_hud.gd")
const StructureView := preload("res://debug/structure_view.gd")
const DriveView := preload("res://sandbox/drive_view.gd")
const MeridianSkin := preload("res://vehicles/meridian_skin.gd")
const VehicleAudio := preload("res://audio/vehicle_audio.gd")
const BasinEffects := preload("res://sandbox/basin_effects.gd")

var hud := HUD.new()
var structure := StructureView.new()
var camera := Camera3D.new()
var wall := Node3D.new()
var steel_post: MeshInstance3D
var angled_wall: MeshInstance3D
var camera_blockers: Array[MeshInstance3D] = []
var range_props := Node3D.new()
var driving_view := DriveView.new()
var bodywork := MeridianSkin.new()
var target_bodywork := MeridianSkin.new()
var sound := VehicleAudio.new()
var water_fx := BasinEffects.new()
var show_bodywork := true
var show_structure := true
var driving := false
var automatic := true
var gear_request := 0
var last_wheel_frame := -1
var follow := Vector3.ZERO
var heading := Vector3.RIGHT
var specimen: Object
var running := false
var free_camera := false
var slow := false
var divisor := 0
var frame := 0
var yaw := -.24
var pitch := .32
var distance := 11.8
var grab_index := -1
var grab_depth := 0.0
var points := PackedVector3Array()

func _ready() -> void:
	add_child(range_props)
	_build_range()
	add_child(driving_view)
	add_child(bodywork)
	add_child(target_bodywork)
	add_child(sound)
	add_child(water_fx)
	add_child(structure)
	add_child(camera)
	RenderingServer.viewport_set_measure_render_time(get_viewport().get_viewport_rid(), true)
	camera.current = true
	camera.near = .15
	camera.far = 130
	_update_camera()
	add_child(hud)
	hud.reset_requested.connect(_reset)
	hud.scenario_changed.connect(_reset)
	hud.run_requested.connect(_toggle_running)
	hud.step_requested.connect(_single_step)
	hud.drive_requested.connect(_take_control)
	if not ClassDB.class_exists("RoadframeLab"):
		hud.warning.text = "Native solver unavailable. Run make native."
		hud.warning.show()
		return
	specimen = ClassDB.instantiate("RoadframeLab")
	_reset()

func _box(parent: Node3D, size: Vector3, point: Vector3, color: Color, roughness := .86) -> MeshInstance3D:
	var instance := MeshInstance3D.new()
	var box := BoxMesh.new()
	box.size = size
	var material := StandardMaterial3D.new()
	material.albedo_color = color
	material.roughness = roughness
	box.material = material
	instance.mesh = box
	instance.position = point
	parent.add_child(instance)
	return instance

func _build_range() -> void:
	var lighting := WorldEnvironment.new()
	var environment := Environment.new()
	environment.background_mode = Environment.BG_COLOR
	environment.background_color = Color("#94a6b4")
	environment.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	environment.ambient_light_color = Color("#bed5ea")
	environment.ambient_light_energy = .38
	environment.tonemap_mode = Environment.TONE_MAPPER_FILMIC
	lighting.environment = environment
	add_child(lighting)

	var sun := DirectionalLight3D.new()
	sun.rotation_degrees = Vector3(-49, -35, 0)
	sun.light_color = Color("#fff2dd")
	sun.light_energy = .8
	sun.shadow_enabled = true
	add_child(sun)

	_box(range_props, Vector3(130, .4, 80), Vector3(0, -.20, 0), Color("#46525b"))
	for x in range(-15, 16):
		var tone := Color("#66757c") if x % 5 == 0 else Color("#515e65")
		_box(range_props, Vector3(.034, .005, 16), Vector3(x, .002, 0), tone)
	for z in range(-8, 9):
		_box(range_props, Vector3(30, .005, .032), Vector3(0, .003, z), Color("#515e65"))
	for z in [-2.8, 2.8]:
		for x in range(-14, 15, 2):
			_box(range_props, Vector3(1.1, .006, .045), Vector3(x, .007, z), Color("#c9b686"))
	for x in [-10, -5, 0, 5, 10]:
		var distance_label := Label3D.new()
		distance_label.text = "%+d m" % x
		distance_label.font_size = 88
		distance_label.outline_size = 0
		distance_label.pixel_size = .004
		distance_label.modulate = Color("#c0cbd1")
		distance_label.rotation_degrees.x = -90
		distance_label.position = Vector3(x, .012, 3.3)
		range_props.add_child(distance_label)

	add_child(wall)
	camera_blockers.append(_box(wall, Vector3(.75, 2.6, 4.8), Vector3(.375, 1.3, 0), Color("#78858b")))
	for z in [-2.26, 2.26]:
		for y in range(5):
			var stripe := Color("#242c34") if y % 2 == 0 else Color("#d39a4a")
			_box(wall, Vector3(.006, .36, .22), Vector3(-.005, .40 + y * .37, z), stripe)
	_box(range_props, Vector3(80, 5, .35), Vector3(0, 2.5, -11.7), Color("#6d7c86"))
	steel_post = _box(range_props, Vector3(.32, 1.6, .32), Vector3(.16, .8, -.62), Color("#606d75"), .43)
	angled_wall = _box(range_props, Vector3(.5, 1.6, 1.5), Vector3(.23, .8, -.70), Color("#78858b"))
	angled_wall.rotation.y = .20
	camera_blockers.append_array([steel_post, angled_wall])

func _reset() -> void:
	if specimen == null:
		return
	Input.mouse_mode = Input.MOUSE_MODE_VISIBLE
	running = false
	free_camera = false
	frame = 0
	last_wheel_frame = -1
	divisor = 0
	grab_index = -1
	wall.visible = hud.scenario.selected in [0, 3]
	steel_post.visible = hud.scenario.selected == 8
	angled_wall.visible = hud.scenario.selected == 9
	driving = hud.scenario.selected in [4, 5, 7]
	hud.velocity.editable = not driving and hud.scenario.selected != 2
	hud.driving_mode(driving)
	hud.details.visible = not driving
	range_props.visible = not driving
	driving_view.road.visible = false
	driving_view.pool.visible = hud.scenario.selected == 7
	if driving:
		driving_view.set_road(specimen.road_profile(), hud.scenario.selected in [5, 7])
	follow = Vector3.ZERO
	heading = Vector3.RIGHT
	distance = 9.5 if driving else 11.8
	specimen.reset(hud.scenario.selected, hud.velocity.value)
	show_bodywork = true
	sound.reset_mix()
	water_fx.reset()
	var real_vehicle := hud.scenario.selected >= 3
	hud.take_control.visible = real_vehicle and not driving
	var has_bodywork := real_vehicle and bodywork.setup(specimen.rest_geometry())
	bodywork.visible = has_bodywork
	target_bodywork.visible = hud.scenario.selected == 6 and target_bodywork.setup(specimen.rest_geometry())
	show_structure = not has_bodywork
	structure.lines.visible = show_structure
	structure.skin.visible = not has_bodywork
	_refresh()

func _refresh() -> void:
	points = specimen.positions()
	structure.redraw(points, specimen.structure(), specimen.surface_indices())
	var data: Dictionary = specimen.telemetry()
	hud.update_readout(data, running, slow, frame)
	var engine_load := Input.get_action_strength("lab_throttle") if driving else 0.0
	sound.update_mix(data, engine_load, running)
	if bodywork.available and hud.scenario.selected >= 3:
		bodywork.deform(specimen.frame_geometry(), data, driving and frame > 0 and frame != last_wheel_frame)
		last_wheel_frame = frame
		if hud.scenario.selected == 6:
			target_bodywork.deform(specimen.second_geometry(), {}, false)
		driving_view.update_wheels({})
	else:
		driving_view.update_wheels(data)
	_update_camera()

func _take_control() -> void:
	if specimen == null or not specimen.take_control():
		return
	driving = true
	hud.take_control.hide()
	hud.driving_mode(true)
	hud.details.hide()
	var pose: Dictionary = specimen.telemetry()
	follow = pose.center
	heading = pose.heading
	_refresh()

func _toggle_running() -> void:
	if specimen == null:
		return
	running = not running
	hud.update_readout(specimen.telemetry(), running, slow, frame)

func _single_step() -> void:
	if specimen == null:
		return
	running = false
	_advance()

func _advance() -> void:
	if driving:
		_update_drive_input()
	specimen.step()
	if hud.scenario.selected == 7:
		water_fx.step(specimen.telemetry(), 1.0 / 120.0)
	frame += 1
	_refresh()

func _physics_process(_dt: float) -> void:
	if not running:
		return
	divisor += 1
	if not slow or divisor % 4 == 0:
		_advance()

func _process(dt: float) -> void:
	if not free_camera or Input.mouse_mode != Input.MOUSE_MODE_CAPTURED:
		return
	var lateral := Input.get_axis("lab_left", "lab_right")
	var forward_speed := Input.get_axis("lab_brake", "lab_throttle")
	var motion := camera.global_basis.x * lateral - camera.global_basis.z * forward_speed
	camera.position += motion.limit_length(1.0) * 14.0 * dt

func _update_drive_input() -> void:
	var typing := free_camera or get_viewport().gui_get_focus_owner() is LineEdit
	var accelerator := Input.get_action_strength("lab_throttle") if not typing else 0.0
	var brake := Input.get_action_strength("lab_brake") if not typing else 0.0
	var steer := Input.get_axis("lab_left", "lab_right") if not typing else 0.0
	specimen.drive(accelerator, brake, steer, not typing and Input.is_action_pressed("lab_handbrake"), gear_request, automatic)
	gear_request = 0

func _update_camera() -> void:
	if free_camera:
		return
	if driving and specimen != null:
		var data: Dictionary = specimen.telemetry()
		follow = follow.lerp(data.center, .18)
		heading = heading.lerp(data.heading, .075).normalized()
		var side := heading.cross(Vector3.UP).normalized()
		var target := follow + Vector3.UP * .8
		var horizontal := -heading * cos(yaw) + side * sin(yaw)
		var desired := target + horizontal * cos(pitch) * distance + Vector3.UP * sin(pitch) * distance
		camera.position = _camera_position(target, desired)
		camera.look_at(target + heading * 1.1)
		return
	var center := Vector3(-2.65, .65, .0)
	var desired := center + Vector3(sin(yaw) * cos(pitch), sin(pitch), cos(yaw) * cos(pitch)) * distance
	camera.position = _camera_position(center, desired)
	camera.look_at(center)

func _camera_position(target: Vector3, desired: Vector3) -> Vector3:
	var direction := (desired - target).normalized()
	var clearance := target.distance_to(desired)
	for blocker in camera_blockers:
		if not blocker.is_visible_in_tree():
			continue
		var inverse := blocker.global_transform.affine_inverse()
		var point: Variant = blocker.get_aabb().grow(.14).intersects_segment(inverse * target, inverse * desired)
		if point != null:
			var hit: Vector3 = blocker.global_transform * Vector3(point)
			clearance = minf(clearance, maxf(.55, target.distance_to(hit) - .1))
	return target + direction * clearance

func _toggle_pause() -> void:
	if specimen == null:
		return
	running = false
	Input.mouse_mode = Input.MOUSE_MODE_VISIBLE
	grab_index = -1
	specimen.release()
	hud.update_readout(specimen.telemetry(), running, slow, frame)

func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("lab_pause"):
		_toggle_pause()
	if specimen == null or event.is_echo():
		return
	if event.is_action_pressed("lab_free_camera"):
		free_camera = not free_camera
		Input.mouse_mode = Input.MOUSE_MODE_CAPTURED if free_camera else Input.MOUSE_MODE_VISIBLE
		_update_camera()
	elif driving and not running and not free_camera and event.is_action_pressed("lab_throttle"):
		_toggle_running()
	elif driving and event.is_action_pressed("lab_transmission"):
		automatic = not automatic
	elif driving and (event.is_action_pressed("lab_upshift") or event.is_action_pressed("lab_downshift")):
		gear_request = 1 if event.is_action_pressed("lab_upshift") else -1
	elif event.is_action_pressed("lab_run"):
		_toggle_running()
	elif event.is_action_pressed("lab_tick"):
		_single_step()
	elif event.is_action_pressed("lab_reset"):
		_reset()
	elif event.is_action_pressed("lab_slow"):
		slow = not slow
		hud.update_readout(specimen.telemetry(), running, slow, frame)
	elif event.is_action_pressed("lab_structure"):
		show_structure = not show_structure
		structure.lines.visible = show_structure
		_refresh()
	elif event.is_action_pressed("lab_skin"):
		show_bodywork = not show_bodywork
		if bodywork.available and hud.scenario.selected >= 3:
			bodywork.visible = show_bodywork
			target_bodywork.visible = hud.scenario.selected == 6 and show_bodywork
		else:
			structure.skin.visible = show_bodywork
			_refresh()
	elif event.is_action_pressed("lab_collision"):
		structure.skin.visible = not structure.skin.visible
		_refresh()
	elif event.is_action_pressed("lab_telemetry"):
		hud.details.visible = not hud.details.visible
	elif event.is_action_pressed("lab_fullscreen"):
		var mode := DisplayServer.window_get_mode()
		DisplayServer.window_set_mode(DisplayServer.WINDOW_MODE_WINDOWED if mode == DisplayServer.WINDOW_MODE_FULLSCREEN else DisplayServer.WINDOW_MODE_FULLSCREEN)
	elif event is InputEventMouseButton:
		_mouse_button(event)
	elif event is InputEventMouseMotion:
		if free_camera and Input.mouse_mode == Input.MOUSE_MODE_CAPTURED:
			camera.rotation.y -= event.relative.x * .003
			camera.rotation.x = clampf(camera.rotation.x - event.relative.y * .003, -1.46, 1.46)
		elif Input.mouse_mode == Input.MOUSE_MODE_CAPTURED:
			yaw -= event.relative.x * .004
			pitch = clampf(pitch + event.relative.y * .004, .075, 1.34)
			_update_camera()
		elif grab_index >= 0:
			specimen.grab(grab_index, camera.project_position(event.position, grab_depth))

func _input(event: InputEvent) -> void:
	# Release even if the pointer moved over a control during the drag.
	if not event is InputEventMouseButton or event.pressed:
		return
	if event.button_index == MOUSE_BUTTON_LEFT and grab_index >= 0:
		grab_index = -1
		specimen.release()
	elif event.button_index == MOUSE_BUTTON_RIGHT:
		Input.mouse_mode = Input.MOUSE_MODE_VISIBLE

func _mouse_button(event: InputEventMouseButton) -> void:
	if not event.pressed:
		return
	match event.button_index:
		MOUSE_BUTTON_RIGHT:
			Input.mouse_mode = Input.MOUSE_MODE_CAPTURED
		MOUSE_BUTTON_WHEEL_UP, MOUSE_BUTTON_WHEEL_DOWN:
			distance = clampf(distance + (-.9 if event.button_index == MOUSE_BUTTON_WHEEL_UP else .9), 4, 29)
			_update_camera()
		MOUSE_BUTTON_LEFT:
			var nearest := 19.0
			for i in range(points.size()):
				if camera.is_position_behind(points[i]):
					continue
				var pixel_distance := event.position.distance_to(camera.unproject_position(points[i]))
				if pixel_distance < nearest:
					nearest = pixel_distance
					grab_index = i
			if grab_index >= 0:
				grab_depth = -(camera.global_transform.affine_inverse() * points[grab_index]).z
				specimen.grab(grab_index, camera.project_position(event.position, grab_depth))
