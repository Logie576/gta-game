extends Node3D
## Cached skinned render embedding driven by native structural anchor frames.

const WHEEL_CENTERS := [
	Vector3(1.36, .318, -.785), Vector3(1.36, .318, .785),
	Vector3(-1.36, .318, -.785), Vector3(-1.36, .318, .785),
]
const MODEL_PATH := "res://assets/meridian.glb"

var rest := PackedVector3Array()
var rig := Skeleton3D.new()
var embedded := MeshInstance3D.new()
var neighbors: Array[Vector2i] = []
var original_bases: Array[Basis] = []
var frames: Array[Basis] = []
var wheel_anchors := PackedInt32Array()
var wheels := PackedFloat32Array([0.0, 0.0, 0.0, 0.0])
var available := false

func _ready() -> void:
	rig.name = "StructuralAnchors"
	add_child(rig)
	add_child(embedded)

func setup(points: PackedVector3Array) -> bool:
	if available:
		wheels.fill(0)
		return true
	if points.is_empty() or not ResourceLoader.exists(MODEL_PATH):
		return false
	var model: PackedScene = load(MODEL_PATH)
	var root := model.instantiate()
	var batches := {}
	rest = points
	var skin := Skin.new()
	for i in range(rest.size() + 4):
		var center: Vector3 = rest[i] if i < rest.size() else WHEEL_CENTERS[i - rest.size()]
		rig.add_bone("Anchor%d" % i)
		var transform := Transform3D(Basis.IDENTITY, center)
		rig.set_bone_rest(i, transform)
		rig.set_bone_pose_position(i, center)
		skin.add_bind(i, transform.affine_inverse())
		if i < rest.size():
			var pair := _neighbor_pair(i)
			neighbors.append(pair)
			var start := _basis(rest[pair.x] - center, rest[pair.y] - center, Basis.IDENTITY)
			original_bases.append(start.transposed())
			frames.append(Basis.IDENTITY)
	for center in WHEEL_CENTERS:
		wheel_anchors.append(_nearest(center, -1, 1)[0])
	_collect(root, Transform3D.IDENTITY, batches)
	root.free()
	var model_mesh := ArrayMesh.new()
	for batch in batches.values():
		var arrays := []
		arrays.resize(Mesh.ARRAY_MAX)
		arrays[Mesh.ARRAY_VERTEX] = batch.positions
		arrays[Mesh.ARRAY_NORMAL] = batch.normals
		arrays[Mesh.ARRAY_BONES] = batch.bones
		arrays[Mesh.ARRAY_WEIGHTS] = batch.weights
		arrays[Mesh.ARRAY_INDEX] = batch.indices
		model_mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
		model_mesh.surface_set_material(model_mesh.get_surface_count() - 1, batch.material)
	embedded.mesh = model_mesh
	embedded.skin = skin
	embedded.skeleton = embedded.get_path_to(rig)
	available = model_mesh.get_surface_count() > 0
	return available

func deform(current: PackedVector3Array, data: Dictionary, advance_wheels: bool) -> void:
	if not available or current.size() != rest.size():
		return
	for i in range(current.size()):
		var pair := neighbors[i]
		var x := current[pair.x] - current[i]
		var y := current[pair.y] - current[i]
		var fallback := frames[i] * original_bases[i].transposed()
		frames[i] = _basis(x, y, fallback) * original_bases[i]
		rig.set_bone_pose_rotation(i, frames[i].get_rotation_quaternion())
		rig.set_bone_pose_position(i, current[i])
	# The wheel groups are rigid visual components. Rim and tyre share one wheel anchor.
	for i in range(4):
		var wheel_center: Vector3 = WHEEL_CENTERS[i]
		var anchor := wheel_anchors[i]
		var basis := frames[anchor]
		var hub := current[anchor] + basis * (wheel_center - rest[anchor])
		if data.has("wheels"):
			var driver_wheel: Dictionary = data.wheels[i]
			if advance_wheels:
				wheels[i] = fposmod(wheels[i] + float(driver_wheel.omega) / 120.0, TAU)
			var forward: Vector3 = data.heading
			var up: Vector3 = data.up
			var across := forward.cross(up).normalized()
			basis = Basis(forward, up, across) * Basis(Vector3.UP, -float(driver_wheel.steer))
			basis *= Basis(Vector3.BACK, -wheels[i])
			hub = driver_wheel.hub
		rig.set_bone_pose_rotation(rest.size() + i, basis.get_rotation_quaternion())
		rig.set_bone_pose_position(rest.size() + i, hub)

func _basis(a: Vector3, b: Vector3, fallback: Basis) -> Basis:
	var x := a.normalized()
	var z := x.cross(b).normalized()
	if x.length_squared() < .5 or z.length_squared() < .5:
		return fallback
	return Basis(x, z.cross(x), z)

func _neighbor_pair(index: int) -> Vector2i:
	var nearest := _nearest(rest[index], index, 9)
	var best := Vector2i(nearest[0], nearest[1])
	var score := -1.0
	for a in nearest:
		for b in nearest:
			if a == b:
				continue
			var x := rest[a] - rest[index]
			var y := rest[b] - rest[index]
			var quality := x.normalized().cross(y.normalized()).length() / maxf(.3, x.length() + y.length())
			if quality > score:
				score = quality
				best = Vector2i(a, b)
	return best

func _nearest(point: Vector3, ignored := -1, count := 4) -> PackedInt32Array:
	var found := PackedInt32Array()
	var candidates := PackedFloat32Array()
	for i in range(rest.size()):
		if i == ignored:
			continue
		var value := rest[i].distance_squared_to(point)
		var at := candidates.bsearch(value)
		if at < count:
			found.insert(at, i)
			candidates.insert(at, value)
			if found.size() > count:
				found.resize(count)
				candidates.resize(count)
	return found

func _collect(node: Node, parent: Transform3D, batches: Dictionary) -> void:
	var transform := parent
	if node is Node3D:
		transform *= node.transform
	if node is MeshInstance3D and node.mesh:
		var name := String(node.name).to_lower()
		for i in range(node.mesh.get_surface_count()):
			var arrays: Array = node.mesh.surface_get_arrays(i)
			var material: Material = node.mesh.surface_get_material(i)
			if material != null and arrays[Mesh.ARRAY_VERTEX] != null:
				_bind_surface(name, arrays, material, transform, batches)
	for child in node.get_children():
		_collect(child, transform, batches)

func _bind_surface(name: String, arrays: Array, material: Material, transform: Transform3D, batches: Dictionary) -> void:
	var key := material.get_instance_id()
	if not batches.has(key):
		batches[key] = {
			"positions": PackedVector3Array(), "normals": PackedVector3Array(),
			"bones": PackedInt32Array(), "weights": PackedFloat32Array(),
			"indices": PackedInt32Array(), "material": material,
		}
	var batch: Dictionary = batches[key]
	var vertices: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
	var normals: PackedVector3Array = arrays[Mesh.ARRAY_NORMAL]
	var start: int = batch.positions.size()
	var center := Vector3.ZERO
	for vertex in vertices:
		center += transform * vertex
	center /= vertices.size()
	var sheet := name.begins_with("bonnet") or name.begins_with("boot") or name.begins_with("rear quarter") 		or name.begins_with("front wing") or name.begins_with("front door") or name.begins_with("rear door") 		or name.begins_with("crowned") or name.contains("bumper fascia")
	var fallback := _nearest(center)[0]
	if name.begins_with("wheel"):
		fallback = rest.size() + (0 if center.x > 0 else 2) + (0 if center.z < 0 else 1)

	var positions: PackedVector3Array = batch.positions
	var normal_output: PackedVector3Array = batch.normals
	var bones: PackedInt32Array = batch.bones
	var weights: PackedFloat32Array = batch.weights
	var indices: PackedInt32Array = batch.indices
	var normals_transform := transform.basis.inverse().transposed()
	for i in range(vertices.size()):
		var point := transform * vertices[i]
		positions.append(point)
		normal_output.append((normals_transform * normals[i]).normalized())
		if not sheet:
			bones.append_array(PackedInt32Array([fallback, fallback, fallback, fallback]))
			weights.append_array(PackedFloat32Array([1.0, 0.0, 0.0, 0.0]))
			continue
		var ids := _nearest(point)
		var local_weights := PackedFloat32Array()
		var total := 0.0
		for id in ids:
			var d := point.distance_squared_to(rest[id]) + .032
			var influence := 1.0 / (d * d)
			local_weights.append(influence)
			total += influence
		for j in range(4):
			bones.append(ids[j])
			weights.append(local_weights[j] / total)
	if arrays[Mesh.ARRAY_INDEX] != null:
		for index in arrays[Mesh.ARRAY_INDEX]:
			indices.append(start + index)
	else:
		for index in range(vertices.size()):
			indices.append(start + index)
	batch.positions = positions
	batch.normals = normal_output
	batch.bones = bones
	batch.weights = weights
	batch.indices = indices
