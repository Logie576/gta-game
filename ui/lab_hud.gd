extends CanvasLayer

signal scenario_changed
signal reset_requested
signal run_requested
signal step_requested
signal drive_requested

var scenario: OptionButton
var velocity: SpinBox
var run_button: Button
var take_control: Button
var clock: Label
var speed: Label
var tach: ProgressBar
var telemetry: RichTextLabel
var details: PanelContainer
var warning: Label
var controls_help: Label
var elapsed := 0

const PAPER := Color("#edf1f4")
const MUTED := Color("#9ca8ae")
const ACCENT := Color("#f4ab62")

func _ready() -> void:
	var interface := Control.new()
	add_child(interface)
	interface.set_anchors_and_offsets_preset(Control.PRESET_FULL_RECT)
	interface.mouse_filter = Control.MOUSE_FILTER_IGNORE

	var top := _panel(interface, Vector2(24, 24), Vector2(282, 0))
	var header := _stack(top)
	var title := _label(header, "ROADFRAME", 28, PAPER)
	title.add_theme_color_override("font_color", PAPER)
	_label(header, "Structural test laboratory", 15, MUTED)

	details = _panel(interface, Vector2(24, 130), Vector2(282, 0))
	var readout := _stack(details)
	_label(readout, "SOLVER TELEMETRY", 13, ACCENT)
	telemetry = RichTextLabel.new()
	telemetry.bbcode_enabled = true
	telemetry.fit_content = true
	telemetry.scroll_active = false
	telemetry.mouse_filter = Control.MOUSE_FILTER_IGNORE
	telemetry.add_theme_font_size_override("normal_font_size", 15)
	telemetry.add_theme_color_override("default_color", PAPER)
	readout.add_child(telemetry)

	var display := _panel(interface, Vector2.ZERO, Vector2(190, 0))
	display.set_anchors_and_offsets_preset(Control.PRESET_TOP_RIGHT)
	display.offset_left = -214
	display.offset_top = 24
	display.offset_right = -24
	var timing := _stack(display)
	speed = _label(timing, "00.0", 41, PAPER)
	speed.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
	clock = _label(timing, "MPH   /   0.00 s", 14, MUTED)
	clock.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
	tach = ProgressBar.new()
	tach.max_value = 6780
	tach.show_percentage = false
	tach.custom_minimum_size.y = 4
	var tach_fill := StyleBoxFlat.new()
	tach_fill.bg_color = ACCENT
	tach.add_theme_stylebox_override("fill", tach_fill)
	timing.add_child(tach)
	tach.hide()

	var bottom := _panel(interface, Vector2.ZERO, Vector2.ZERO)
	bottom.set_anchors_and_offsets_preset(Control.PRESET_BOTTOM_WIDE)
	bottom.offset_left = 24
	bottom.offset_top = -118
	bottom.offset_right = -24
	bottom.offset_bottom = -24
	var controls := _stack(bottom)
	var row := HBoxContainer.new()
	row.add_theme_constant_override("separation", 10)
	controls.add_child(row)
	scenario = OptionButton.new()
	for name in ["Rigid barrier", "Offset two-body impact", "Cantilever specimen", "Meridian frame impact", "Meridian handling pad", "Meridian ride course", "Two-Meridian impact", "Deep-water basin", "Narrow steel post", "Angled offset barrier"]:
		scenario.add_item(name)
	scenario.custom_minimum_size.x = 214
	scenario.select(3)
	row.add_child(scenario)
	scenario.item_selected.connect(func(_id): scenario_changed.emit())
	velocity = SpinBox.new()
	velocity.min_value = 0
	velocity.max_value = 100
	velocity.step = 1
	velocity.value = 40
	velocity.suffix = "mph"
	velocity.custom_minimum_size.x = 115
	row.add_child(velocity)
	_button(row, "Reset", func(): reset_requested.emit())
	run_button = _button(row, "Run", func(): run_requested.emit())
	_button(row, "Single tick", func(): step_requested.emit())
	take_control = _button(row, "Take control", func(): drive_requested.emit())
	controls_help = _label(controls, "P  Run / pause     .  Tick     T  Slow motion     B  Beams     M  Body     X  Collision mesh     F1  Telemetry     F  Free cam     RMB  Orbit     LMB  Grab", 14, MUTED)
	warning = _label(header, "", 14, ACCENT)
	warning.hide()

func _panel(parent: Control, location: Vector2, minimum: Vector2) -> PanelContainer:
	var panel := PanelContainer.new()
	var style := StyleBoxFlat.new()
	style.bg_color = Color("#141a20f0")
	style.border_color = Color("#414b52")
	style.set_border_width_all(1)
	style.content_margin_left = 14
	style.content_margin_right = 14
	style.content_margin_top = 10
	style.content_margin_bottom = 10
	panel.add_theme_stylebox_override("panel", style)
	panel.custom_minimum_size = minimum
	panel.position = location
	parent.add_child(panel)
	return panel

func _stack(parent: Container) -> VBoxContainer:
	var box := VBoxContainer.new()
	box.add_theme_constant_override("separation", 5)
	parent.add_child(box)
	return box

func _label(parent: Container, value: String, size: int, color: Color) -> Label:
	var label := Label.new()
	label.text = value
	label.add_theme_font_size_override("font_size", size)
	label.add_theme_color_override("font_color", color)
	parent.add_child(label)
	return label

func _button(parent: Container, caption: String, callback: Callable) -> Button:
	var button := Button.new()
	button.text = caption
	button.custom_minimum_size = Vector2(116, 33)
	button.focus_mode = Control.FOCUS_NONE
	button.pressed.connect(callback)
	parent.add_child(button)
	return button

func driving_mode(enabled: bool) -> void:
	controls_help.text = "WASD  Drive     Space  Handbrake     G  Auto / manual     Q / E  Shift     RMB  Orbit     F  Free cam     P  Pause     R  Reset" if enabled else "P  Run / pause     .  Tick     T  Slow motion     B  Beams     M  Body     X  Collision mesh     F1  Telemetry     F  Free cam     RMB  Orbit     LMB  Grab"

func update_readout(data: Dictionary, running: bool, slow: bool, frame: int) -> void:
	elapsed = frame
	run_button.text = "Pause" if running else "Run"
	speed.text = "%05.1f" % data.speed_mph
	clock.text = "MPH    /    %.2f s%s" % [frame / 120.0, "    ¼×" if slow else ""]
	tach.visible = data.has("rpm")
	if tach.visible:
		tach.value = data.rpm
		clock.text = "MPH    /    %s    %04d RPM" % ["R" if data.gear < 0 else str(data.gear), data.rpm]
	telemetry.text = (
		"Nodes / beams       %d / %d\nFractured beams     %d\n"
		+ "Contacts                 %d\nPeak depth              %.3f mm\n"
		+ "Peak beam load        %.1f kN\nPermanent strain    %.2f %%\n"
		+ "Kinetic energy          %.2f kJ\nYield work                %.2f kJ\n"
		+ "Friction work            %.2f kJ\nSubsteps / iterations   %d / %d\n"
		+ "Physics tick             %.2f ms\nFrame rate                %d FPS"
	) % [data.nodes, data.beams, data.broken, data.contacts, data.penetration_mm,
		data.peak_force_kn, data.permanent_pct, data.kinetic_kj, data.plastic_kj,
		data.friction_kj, data.substeps, data.iterations, data.solve_ms, Engine.get_frames_per_second()]
	var center: Vector3 = data.center
	var viewport := get_viewport().get_viewport_rid()
	var gpu_ms := RenderingServer.viewport_get_measured_render_time_gpu(viewport)
	var cpu_ms := Performance.get_monitor(Performance.TIME_PROCESS) * 1000
	telemetry.text += "\nCenter    %.2f / %.2f / %.2f m" % [center.x, center.y, center.z]
	telemetry.text += "\nCPU frame %.2f ms   GPU %s" % [cpu_ms, "%.2f ms" % gpu_ms if gpu_ms > .001 else "—"]

	if data.has("wheels"):
		telemetry.text += "\nCoolant    %.0f °C    Power %.0f%%" % [data.coolant_c, data.engine_output * 100]
		if data.has("flooding"):
			telemetry.text += "\nFlooding    %.0f%%    %s" % [data.flooding * 100, "HYDROLOCK" if data.hydrolocked else "RUNNING"]
		telemetry.text += "\nSteer / yaw      %.1f° / %.1f°/s\n" % [data.steering_deg, data.yaw_deg]
		telemetry.text += "\nWHEEL   LOAD    TRAVEL   SLIP / ANG\n"
		for i in range(4):
			var wheel: Dictionary = data.wheels[i]
			telemetry.text += "%s  %4.0f N  %3.0f mm  %+.2f/%+.1f° %s\n" % [
				["FL", "FR", "RL", "RR"][i], wheel.load_n, wheel.travel_mm, wheel.slip_ratio, rad_to_deg(wheel.slip_angle),
				"" if wheel.grounded else "AIR"]
