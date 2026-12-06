extends SceneTree

const Lab := preload("res://sandbox/lab.tscn")

func _initialize() -> void:
	call_deferred("_exercise")

func _expect(condition: bool, description: String) -> bool:
	if not condition:
		push_error(description)
	return condition

func _capture(path: String, label: String) -> bool:
	if path.is_empty():
		return true
	await RenderingServer.frame_post_draw
	var image := root.get_texture().get_image()
	var file := path.path_join(label + ".png")
	return _expect(image != null and not image.is_empty() and image.save_png(file) == OK,
		"Could not save " + file)

func _exercise() -> void:
	var capture_path := ""
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--capture="):
			capture_path = arg.trim_prefix("--capture=")
	if not capture_path.is_empty():
		DirAccess.make_dir_recursive_absolute(capture_path)
	var lab := Lab.instantiate()
	root.add_child(lab)
	await process_frame
	if not _expect(lab.specimen != null, "GDExtension did not initialise"):
		quit(1)
		return
	var ok := true
	var data: Dictionary = lab.specimen.telemetry()
	ok = _expect(data.nodes == 76 and data.beams >= 285, "Meridian frame did not load") and ok
	ok = _expect(lab.bodywork.available and lab.bodywork.rig.get_bone_count() == 80,
		"GLB mesh did not bind to the 76 structural nodes and four wheel mounts") and ok
	if not capture_path.is_empty():
		lab.hud.velocity.value = 80
		lab._reset()
		ok = await _capture(capture_path, "meridian-01-before") and ok
		var first_yield := -1
		for i in range(265):
			lab._single_step()
			var state: Dictionary = lab.specimen.telemetry()
			if first_yield < 0 and state.permanent_pct > 1.0:
				first_yield = i
			if first_yield >= 0 and i == first_yield + 3:
				ok = await _capture(capture_path, "meridian-02-impact") and ok
		ok = _expect(first_yield >= 0, "Meridian capture did not reach yielding") and ok
		var after: Dictionary = lab.specimen.telemetry()
		var focus: Vector3 = after.center + Vector3(0, .24, 0)
		lab.camera.position = focus + Vector3(5.5, 2.85, 5.25)
		lab.camera.look_at(focus)
		ok = await _capture(capture_path, "meridian-03-after") and ok
	lab.hud.scenario.select(0)
	lab.hud.velocity.value = 40
	lab._reset()
	data = lab.specimen.telemetry()
	ok = _expect(data.nodes == 40 and data.beams > 100 and absf(data.speed_mph - 40) < .01,
		"Barrier scene did not load its physical specimen") and ok
	var impact := false
	for i in range(360):
		lab._single_step()
		data = lab.specimen.telemetry()
		if not impact and data.contacts > 20:
			impact = true
	ok = _expect(lab.frame == 360 and impact and data.permanent_pct > .4 and data.penetration_mm < 25,
		"Wall impact did not produce permanent deformation with bounded contact depth") and ok
	var saved_frame: int = lab.frame
	lab._toggle_pause()
	await physics_frame
	await physics_frame
	ok = _expect(lab.frame == saved_frame, "Paused state advanced") and ok

	lab.hud.scenario.select(1)
	lab._reset()
	var start: PackedVector3Array = lab.specimen.positions()
	for i in range(150):
		lab._single_step()
	var end: PackedVector3Array = lab.specimen.positions()
	ok = _expect(end.size() == 80 and end[40].distance_to(start[40]) > .3,
		"Offset collision did not move the second body") and ok

	lab.hud.scenario.select(2)
	lab._reset()
	start = lab.specimen.positions()
	for i in range(100):
		lab.specimen.grab(35, start[35] + Vector3(0, -.45, 0))
		lab._single_step()
	lab.specimen.release()
	end = lab.specimen.positions()
	ok = _expect(end[35].distance_to(start[35]) > .025 and end[0].distance_to(start[0]) < .0001,
		"Structural grab failed to load the cantilever while holding its root") and ok
	lab.hud.scenario.select(4)
	lab._reset()
	Input.action_press("lab_throttle")
	for i in range(240):
		lab._single_step()
	Input.action_release("lab_throttle")
	data = lab.specimen.telemetry()
	ok = _expect(data.has("rpm") and data.speed_mph > 12 and data.wheels.size() == 4,
		"Meridian drive entry point did not accelerate on the pad") and ok
	if not capture_path.is_empty():
		ok = await _capture(capture_path, "meridian-drive") and ok
	lab.hud.scenario.select(6)
	lab._reset()
	var target: PackedVector3Array = lab.specimen.second_geometry()
	for i in range(110):
		lab._single_step()
	var moved: PackedVector3Array = lab.specimen.second_geometry()
	ok = _expect(target.size() == 76 and moved[0].distance_to(target[0]) > .3,
		"Two-Meridian scenario did not transfer motion to the target") and ok
	var damage_before: Dictionary = lab.specimen.telemetry()
	lab._take_control()
	data = lab.specimen.telemetry()
	ok = _expect(lab.driving and data.broken == damage_before.broken and data.permanent_pct == damage_before.permanent_pct,
		"Taking control failed to preserve impact damage") and ok
	lab.hud.scenario.select(7)
	lab._reset()
	data = lab.specimen.telemetry()
	ok = _expect(data.has("flooding") and data.flooding == 0 and lab.driving_view.pool.visible,
		"Deep-water basin did not start dry at the approach") and ok
	if ok:
		print("Roadframe runtime smoke passed: native launch, barrier impact, pause, shared impact, node grab, drive input")
	quit(0 if ok else 1)
