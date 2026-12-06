extends Node3D
## Plays licensed recordings placed in audio/recordings. Simulation drives the mix.

const LAYERS := {
	"idle": 820.0, "low_load": 1900.0, "mid_load": 3600.0,
	"high_load": 5600.0, "overrun": 2900.0,
	"rolling": 0.0, "squeal": 0.0, "scrape": 0.0,
}
const EVENTS := ["start", "shift", "bump", "impact", "crunch", "snap", "splash"]

var layers := {}
var clips := {}
var voices: Array[AudioStreamPlayer3D] = []
var engine_running := false
var previous_gear := 0
var previous_broken := 0
var previous_yield := 0.0
var last_immersion := 0.0
var last_load := 0.0
var cooldown := 0.0

func _ready() -> void:
	for key in LAYERS:
		var sample := _sample(key)
		if sample == null:
			continue
		if sample is AudioStreamOggVorbis:
			sample.loop = true
		elif sample is AudioStreamWAV:
			sample.loop_mode = AudioStreamWAV.LOOP_FORWARD
		var player := AudioStreamPlayer3D.new()
		player.stream = sample
		player.volume_db = -60
		player.max_distance = 55
		add_child(player)
		player.play()
		layers[key] = player
	for key in EVENTS:
		var sample := _sample(key)
		if sample != null:
			clips[key] = sample
	if not clips.is_empty():
		for i in range(4):
			var player := AudioStreamPlayer3D.new()
			player.max_distance = 90
			add_child(player)
			voices.append(player)

func _sample(key: String) -> AudioStream:
	for extension in ["ogg", "wav"]:
		var path := "res://audio/recordings/" + key + "." + String(extension)
		if ResourceLoader.exists(path):
			return load(path) as AudioStream
	return null

func reset_mix() -> void:
	engine_running = false
	previous_gear = 0
	previous_broken = 0
	previous_yield = 0
	last_immersion = 0
	last_load = 0
	cooldown = 0
	for player in voices:
		player.stop()
	for player in layers.values():
		player.volume_db = -60

func update_mix(data: Dictionary, throttle: float, active: bool) -> void:
	if layers.is_empty() and clips.is_empty():
		return
	position = data.center
	if not active:
		for player in layers.values():
			player.volume_db = lerpf(player.volume_db, -60.0, .3)
		return
	cooldown = maxf(0, cooldown - 1.0 / 120)
	var speed: float = data.speed_mph
	var rpm := float(data.get("rpm", 0))
	var enabled := rpm > 300.0
	if enabled and not engine_running:
		_event("start", .65)
	engine_running = enabled
	var load_total := 0.0
	var slip := 0.0
	for wheel in data.get("wheels", []):
		load_total += float(wheel.load_n)
		if wheel.grounded:
			slip = maxf(slip, maxf(absf(wheel.slip_ratio) * 1.4, absf(wheel.slip_angle) * 3))
	for key in LAYERS:
		if not layers.has(key):
			continue
		var player: AudioStreamPlayer3D = layers[key]
		var gain := 0.0
		var rate: float = float(LAYERS[key])
		if rate > 0.0 and enabled:
			var bandwidth := 950.0 if key == "idle" else 2200.0
			var blend := clampf(1 - absf(rpm - rate) / bandwidth, 0, 1)
			var load_gain := 1.0 - throttle if key == "overrun" else lerpf(.29, 1, throttle)
			gain = .48 * blend * load_gain
			player.pitch_scale = clampf(rpm / rate, .64, 1.66)
		elif key == "rolling":
			gain = clampf(speed / 100.0, 0, .56) * clampf(load_total / 14000, 0, 1)
		elif key == "squeal":
			gain = clampf((slip - .18) * .45, 0, .48) * clampf(speed / 12, 0, 1)
		elif key == "scrape":
			gain = clampf(float(data.contacts) / 28, 0, .6) * clampf(speed / 30, 0, .65) if load_total < 1000 else 0
		player.volume_db = lerpf(player.volume_db, linear_to_db(maxf(.001, gain)), .13)

	var gear := int(data.get("gear", 0))
	var wet := float(data.get("submersion", 0))
	if enabled and previous_gear != 0 and gear != previous_gear:
		_event("shift", .26)
	if wet > .10 and last_immersion <= .10:
		_event("splash", clampf(speed / 22.0, .10, .88))
	if cooldown == 0:
		if data.broken > previous_broken:
			_event("snap", .70)
		elif data.permanent_pct > previous_yield + 1.8 and data.contacts > 0:
			_event("crunch", clampf(data.peak_force_kn / 420.0, .17, .88))
		elif data.contacts > 0 and data.peak_force_kn > 95:
			_event("impact", clampf(data.peak_force_kn / 740.0, .13, .95))
		elif load_total - last_load > 11000:
			_event("bump", .42)
	previous_gear = gear
	previous_broken = data.broken
	previous_yield = data.permanent_pct
	last_immersion = wet
	last_load = load_total

func _event(key: String, gain: float) -> void:
	if not clips.has(key):
		return
	for player in voices:
		if not player.playing:
			player.stream = clips[key]
			player.volume_db = linear_to_db(maxf(.001, gain))
			player.play()
			cooldown = .115
			return
