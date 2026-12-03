# 02: Object hypotheses reach the shared world

Status: resolved
Type: task
Blocked by: 01

**What to build:** each pass of both synthetic engines, aircraft and tetris, ends
with one perception belief per part in the shared world: of the part's class, shown
and colliding with its own mesh in metres, at the pose the scenario scripted, seen
from a camera the scenario places in the world. Another process serving the shared
world finds the parts there. See the spec.

- [x] Each concrete aircraft part and tetris block class names its mesh file through a path enumeration in `semantic_digital_twin_acrambly`; the two tetris STL files are rewritten in metres.
- [x] `AircraftPart` and `TetrisBlock` are perceivable.
- [x] The scenario has a camera pose in the world, defaulting to the identity below the world root; the synthetic interface adds its camera frame there and stores that pose as the camera pose of each pass.
- [x] The synthetic observation engine has a clock field, defaulting to the system clock, handed to its interface.
- [x] The synthetic observation engine runs the collection reader, then the annotator of ticket 01 configured with one object class mesh per part class of its scenario, then the world-updating annotator; its docstring says so.
- [x] Main test, for both engines: a RoboKudo on a stepped clock joins a world another process serves, and in the serving process's copy:
  - [x] the camera frame is at the scenario's camera pose;
  - [x] there is exactly one perceivable object per part, still after a later pass;
  - [x] aircraft parts are of their exact class; tetris blocks are tetris blocks whose class label is their exact block name;
  - [x] each body's visual and collision shape is its class's mesh;
  - [x] after the first pass, each body's pose is the camera pose composed with the scripted pose, orientation included;
  - [x] after a later pass, each body's position follows the scripted path (orientation is not asserted).
- [x] The mesh tests check that every concrete class names an existing mesh and that every mesh's extent is in metres.
- [x] The interface tests that asserted no world pose and nothing added to the world, and the engine test that asserted a reader-only pipeline, are rewritten for the new behaviour.

## Comments

2026-11-27, decided by the developer before implementation:

- **Tetris meshes re-centred.** `ObjectMatcher` measures from a belief's centre, which is
  its mesh origin, to the visual centre of the body already in the world. It matches
  only within 0.2 m. The tetris STL origins lie 0.21 m (straight) and 0.26 m (corner)
  from the block centres, so a new body would appear every pass. The two tetris STLs
  are rewritten in metres and re-centred on their bounding-box centre. Nothing changes
  in `robokudo`.
- **Later-pass position.** After a later pass, `PerceptionBelief` moves the body so
  that its visual centre lies at the seen position. The aircraft mesh origins lie
  0.4–3.3 cm off their centres. So after a later pass, the main test asserts that
  `ObjectMatcher.visual_center` of each body equals the camera pose composed with the
  scripted position. It does not assert the body origin.
- **Mesh class property on the bases.** With `IsPerceivable` mixed in, a tetris label
  resolves to `TetrisBlock` itself, and the world update instantiates that class. So
  the mesh class property must not be abstract. `AircraftPart` and `TetrisBlock` each
  declare it without making it abstract. On a base it raises a custom
  `DataclassException`, and every concrete class overrides it.

2026-12-03, the developer revised the mesh class property decision:

- **Mesh class property on a mixin, not the bases.** A base property that raises breaks
  every class diagram, because krrood's `DescriptorAwareIntrospector.discover` reads
  every public class attribute. So `semantic_digital_twin_acrambly` gets a mixin
  `HasMeshFile` with an abstract `mesh_file` class property. Its body returns, never
  raises. Only the concrete aircraft part and tetris block classes mix it in.
  `AircraftPart` and `TetrisBlock` do not declare `mesh_file`, so both stay
  instantiable. Code that needs a mesh is typed against `HasMeshFile`. The custom
  exception for a base class is dropped. This replaces the earlier "Mesh class
  property on the bases" decision.

## Answer

Built in `9aaafeb1f5`. The code review fixes are in `4004b179c8`.

- `semantic_digital_twin_acrambly/.../meshes.py`:
  - `MeshFile` is a `PathEnumeration` of every mesh file.
  - `HasMeshFile` is mixed into the 14 concrete aircraft part and tetris block
    classes, each of which names its `mesh_file`.
- `AircraftPart` and `TetrisBlock` are `IsPerceivable`. The two tetris STLs are now in
  metres and centred on their bounding box.
- `Scenario.world_T_camera` defaults to the identity. The interface hangs its camera
  below the world root at that pose. A world without a root gets one, named after
  RoboKudo's default `StaticCameraTransformComponent.static_world_frame`.
- `ScenarioPart` has a `part_type`, its `label` is that class's name, and it builds its
  own `ObjectClassMesh`.
- `SyntheticObservationEngine` takes a `clock`. Its pipeline runs the reader, then
  `MeshShapeAnnotator`, then `WorldUpdatingAnnotator`.
- Main test: `test/robokudo_acrambly_test/test_synthetic_hypotheses_in_shared_world.py`.
  It runs both engines against a served world.

Test results on the integration branch:
- `test/robokudo_acrambly_test` and `test/semantic_digital_twin_acrambly_test`: 109
  passed.
- `test_mesh_shape.py`, `test_world_updating.py`, `test_process.py` and
  `test_foundation_pose.py` under `test/robokudo_test`: 76 passed.
